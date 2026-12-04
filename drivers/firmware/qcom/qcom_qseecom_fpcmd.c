// SPDX-License-Identifier: GPL-2.0
/*
 * Gaokun3 fingerprint transport over QSEE (FocalTech FTE7001, Goodix GDIX5125).
 * The misc device exposes a narrow ioctl ABI; insertion alone does not call TA.
 * Explicit load/wake/probe/capture operations enter secure firmware and may
 * access SPI or trigger a secure-storage listener.
 * Listener fallback cannot guarantee that a firmware call will not hang.
 *
 * TA ABI: fingerpr.mbn b081543c7b6ae4360969007836747601e8c48ec48a8335a5479e45ec0e34355a
 * sub_ADFC uses the SMC buffer sizes (not just header.rlen) for SPI lengths,
 * writes read data at rsp + 12, and acknowledges in the REQUEST header.
 */
#include <linux/module.h>
#include <linux/miscdevice.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/dma-mapping.h>
#include <linux/kernel_read_file.h>
#include <linux/vmalloc.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/fs.h>
#include <linux/delay.h>
#include <linux/ctype.h>
#include <linux/hex.h>
#include <linux/uaccess.h>
#include <linux/string.h>
#include <linux/crc32.h>
#include <linux/ktime.h>
#include <linux/unaligned.h>
#include "gaokun3_fpcmd.h"
#include "gaokun3_fpcmd_goodix.h"

#define FP_IMG_ALIGN (4 * 1024 * 1024)
/* This diagnostic path supports the known <4 MiB monolithic sec ELF only. */
#define FP_IMG_MAX FP_IMG_ALIGN
#define FP_IO_SZ (32 * 1024)
#define FP_CAPTURE_MAX (FP_IO_SZ - 12 - 5)
/* The Goodix image as the UAPI describes it fits the capture buffer. */
static_assert(GDX_IMG_WIDTH == GAOKUN3_FPCMD_GOODIX_WIDTH);
static_assert(GDX_IMG_HEIGHT == GAOKUN3_FPCMD_GOODIX_HEIGHT);
static_assert(GDX_IMG_PIXELS * sizeof(u16) <= FP_CAPTURE_MAX);
#define FP_QSEE_SPI_READ 0x8020
#define FP_QSEE_SPI_WRITE 0x8021
#define FP_TA_ACK 0x5aa5
#define FP_SENSOR_MARKER 0x02
#define FP_SENSOR_OK 0x04

static char *fp_img_path = "/lib/firmware/qcom/sc8280xp/HUAWEI/gaokun3/fingerpr.mbn";
module_param(fp_img_path, charp, 0400);
MODULE_PARM_DESC(fp_img_path, "path to the vendor-supplied fingerprint TA image");

static char *gdx_cfg_path = "/lib/firmware/qcom/sc8280xp/HUAWEI/gaokun3/gaokun3-goodix-cfg.bin";
module_param(gdx_cfg_path, charp, 0400);
MODULE_PARM_DESC(gdx_cfg_path,
		 "Goodix sensor type 14 configuration template from gfspi.dll");

#ifdef GAOKUN3_FPCMD_DEBUG
#define fp_dbg(fmt, ...) pr_info("fpcmd: " fmt, ##__VA_ARGS__)
#define fp_dbg_dump(prefix, data, len) \
	print_hex_dump(KERN_INFO, prefix, DUMP_PREFIX_OFFSET, 16, 1, data, len, false)
#else
#define fp_dbg(fmt, ...) do { } while (0)
#define fp_dbg_dump(prefix, data, len) do { } while (0)
#endif

static DEFINE_MUTEX(fp_lock);
static struct qcom_tzmem_pool *fp_io_pool;
static void *fp_req, *fp_rsp;
static u32 fp_app_id;
static bool fp_loaded;
static bool fp_opened;
static bool fp_shutdown_failed;
static size_t fp_rsp_len;
static u8 *fp_capture_data;
static size_t fp_capture_len;
static u32 fp_sensor = GAOKUN3_FPCMD_SENSOR_FOCALTECH;
static bool fp_inited;

static void gdx_reset_state(void);

struct fp_qsee_header {
	__le32 command;
	__le32 data_len;
	__le32 response_len;
};

static void fp_free_io(void)
{
	if (fp_req)
		qcom_tzmem_free(fp_req);
	if (fp_rsp)
		qcom_tzmem_free(fp_rsp);
	if (fp_io_pool)
		qcom_tzmem_pool_free(fp_io_pool);
	fp_req = NULL;
	fp_rsp = NULL;
	fp_io_pool = NULL;
	fp_rsp_len = 0;
}

static int fp_load(void)
{
	struct qcom_tzmem_pool_config cfg = {
		.initial_size = FP_IMG_ALIGN,
		.max_size = FP_IMG_ALIGN,
		.policy = QCOM_TZMEM_POLICY_STATIC,
	};
	struct qcom_tzmem_pool *img_pool;
	void *stage, *filebuf = NULL;
	phys_addr_t phys;
	size_t img_len = 0, stage_len;
	int ret;

	if (fp_loaded)
		return -EBUSY;
	ret = kernel_read_file_from_path(fp_img_path, 0, &filebuf, FP_IMG_MAX,
					 &img_len, READING_FIRMWARE);
	if (ret < 0)
		return ret;
	if (!img_len) {
		ret = -EINVAL;
		goto out_file;
	}
	stage_len = ALIGN(img_len, FP_IMG_ALIGN);
	img_pool = qcom_tzmem_pool_new(&cfg);
	if (IS_ERR(img_pool)) {
		ret = PTR_ERR(img_pool);
		goto out_file;
	}
	stage = qcom_tzmem_alloc(img_pool, stage_len, GFP_KERNEL);
	if (!stage) {
		ret = -ENOMEM;
		goto out_imgpool;
	}
	phys = qcom_tzmem_to_phys(stage);
	if (!phys || upper_32_bits(phys) || upper_32_bits(phys + img_len - 1)) {
		pr_err("fpcmd: TA buffer %pa must be entirely below 4 GiB\n", &phys);
		ret = -EINVAL;
		goto out_stage;
	}
	fp_dbg("TA buffer %pa selected\n", &phys);
	memset(stage, 0, stage_len);
	memcpy(stage, filebuf, img_len);

	/* Allocate everything before APP_START; no post-load allocation failure. */
	cfg.initial_size = cfg.max_size = 2 * FP_IO_SZ;
	fp_io_pool = qcom_tzmem_pool_new(&cfg);
	if (IS_ERR(fp_io_pool)) {
		ret = PTR_ERR(fp_io_pool);
		fp_io_pool = NULL;
		goto out_stage;
	}
	fp_req = qcom_tzmem_alloc(fp_io_pool, FP_IO_SZ, GFP_KERNEL);
	fp_rsp = qcom_tzmem_alloc(fp_io_pool, FP_IO_SZ, GFP_KERNEL);
	if (!fp_req || !fp_rsp) {
		ret = -ENOMEM;
		goto out_io;
	}
	ret = qcom_scm_qseecom_app_load(stage, 0, img_len, &fp_app_id);
	if (ret)
		goto out_io;
	fp_loaded = true;
	/* Keep code and DMA buffers alive until an explicit successful shutdown. */
	__module_get(THIS_MODULE);
	fp_dbg("LOAD ok, app_id=%u; unload TA before rmmod\n", fp_app_id);
	goto out_stage;
out_io:
	fp_free_io();
out_stage:
	qcom_tzmem_free(stage);
out_imgpool:
	qcom_tzmem_pool_free(img_pool);
out_file:
	vfree(filebuf);
	return ret;
}

static int fp_unload(void)
{
	int ret;

	if (fp_shutdown_failed)
		return -EIO;
	if (!fp_loaded)
		return 0;
	ret = qcom_scm_qseecom_app_shutdown(fp_app_id);
	if (ret) {
		fp_shutdown_failed = true;
		pr_err("fpcmd: shutdown failed: %d; retaining TA buffers\n", ret);
		return ret;
	}
	fp_loaded = false;
	fp_inited = false;
	gdx_reset_state();
	fp_free_io();
	fp_dbg("app_shutdown(%u) ok\n", fp_app_id);
	module_put(THIS_MODULE);
	return 0;
}

static u8 fp_xor8(const u8 *data, size_t len)
{
	u8 value = 0;
	size_t i;

	for (i = 0; i < len; i++)
		value ^= data[i];
	return value;
}

static int fp_send_request(size_t req_len)
{
	struct fp_qsee_header *header = fp_req;
	u32 command, dlen, rlen;
	size_t rsp_len;
	int ret;

	fp_rsp_len = 0;
	if (req_len < sizeof(*header) || req_len > FP_IO_SZ)
		return -EINVAL;
	command = le32_to_cpu(header->command);
	dlen = le32_to_cpu(header->data_len);
	rlen = le32_to_cpu(header->response_len);
	if (dlen != req_len - sizeof(*header) || rlen > FP_IO_SZ - sizeof(*header))
		return -EINVAL;
	if (command == FP_QSEE_SPI_READ) {
		if (dlen || rlen < 5)
			return -EINVAL;
	} else if (command == FP_QSEE_SPI_WRITE) {
		const u8 *frame = (const u8 *)(header + 1);

		if (rlen || dlen < 5 || dlen > 1024)
			return -EINVAL;
		if (frame[0] != FP_SENSOR_MARKER ||
		    (((u32)frame[1] << 8) | frame[2]) != dlen - 4 ||
		    fp_xor8(frame + 1, dlen - 2) != frame[dlen - 1])
			return -EBADMSG;
	} else {
		/* Do not expose unverified template/enrollment commands. */
		return -EOPNOTSUPP;
	}

	/* TA sub_ADFC reads exactly rsp_size - 12 bytes from SPI. */
	rsp_len = sizeof(*header) + rlen;
	memset(fp_rsp, 0, FP_IO_SZ);
	ret = qcom_scm_qseecom_app_send(fp_app_id, fp_req, req_len, fp_rsp, rsp_len);
	msleep(10); /* Windows TA_Commication waits after every exchange. */
	if (ret) {
		pr_err("fpcmd: secure transport failed: %d\n", ret);
		return ret;
	}
	/* The TA mutates the input header; the output's first 12 bytes are unused. */
	if (le32_to_cpu(header->command) != FP_TA_ACK ||
	    le32_to_cpu(header->response_len) != 0) {
		pr_err("fpcmd: TA completion rejected\n");
		return -EPROTO;
	}
	fp_rsp_len = rsp_len;
	return 0;
}

static int fp_build_write(u8 sensor_command, const u8 *payload, size_t payload_len)
{
	struct fp_qsee_header *header = fp_req;
	u8 *frame = (u8 *)(header + 1);
	size_t frame_len = payload_len + 5;

	if (payload_len > 1019 || sizeof(*header) + frame_len > FP_IO_SZ)
		return -E2BIG;
	header->command = cpu_to_le32(FP_QSEE_SPI_WRITE);
	header->data_len = cpu_to_le32(frame_len);
	header->response_len = 0;
	frame[0] = FP_SENSOR_MARKER;
	frame[1] = (payload_len + 1) >> 8;
	frame[2] = (payload_len + 1) & 0xff;
	frame[3] = sensor_command;
	memcpy(&frame[4], payload, payload_len);
	frame[4 + payload_len] = fp_xor8(&frame[1], payload_len + 3);
	return sizeof(*header) + frame_len;
}

static int fp_read_response(size_t data_len, const u8 **data)
{
	struct fp_qsee_header *header = fp_req;
	const u8 *frame = (u8 *)fp_rsp + sizeof(*header);
	size_t frame_len = data_len + 5;
	int ret;

	if (data_len > FP_IO_SZ - sizeof(*header) - 5)
		return -E2BIG;
	header->command = cpu_to_le32(FP_QSEE_SPI_READ);
	header->data_len = 0;
	header->response_len = cpu_to_le32(frame_len);
	ret = fp_send_request(sizeof(*header));
	if (ret)
		return ret;
	if (fp_rsp_len != sizeof(*header) + frame_len ||
	    frame[0] != FP_SENSOR_MARKER ||
	    (((size_t)frame[1] << 8) | frame[2]) != data_len + 1) {
		pr_err("fpcmd: invalid sensor frame header\n");
		return -EPROTO;
	}
	if (fp_xor8(frame + 1, frame_len - 2) != frame[frame_len - 1]) {
		pr_err("fpcmd: sensor XOR mismatch\n");
		return -EBADMSG;
	}
	if (frame[3] != FP_SENSOR_OK) {
		pr_err("fpcmd: sensor status=%#x\n", frame[3]);
		return -EIO;
	}
	*data = frame + 4;
	return 0;
}

static int fp_write_sensor(u8 sensor_command, const u8 *payload,
			   size_t payload_len)
{
	const u8 *response;
	int req_len;
	int ret;

	req_len = fp_build_write(sensor_command, payload, payload_len);
	if (req_len < 0)
		return req_len;
	ret = fp_send_request(req_len);
	if (ret)
		return ret;
	/* The vendor write helper reads and validates a zero-data status frame. */
	return fp_read_response(0, &response);
}

static int fp_write_sensor_no_status(u8 sensor_command, const u8 *payload,
				      size_t payload_len)
{
	int req_len;

	/* ff_sc_ReadSram uses the raw write helper for 0x8b and immediately
	 * follows it with BulkRead; reading a status frame here would consume
	 * the first five bytes of the image response. */
	req_len = fp_build_write(sensor_command, payload, payload_len);
	if (req_len < 0)
		return req_len;
	return fp_send_request(req_len);
}

static int fp_read_after_write(u8 sensor_command, const u8 *payload,
				size_t payload_len, size_t count, u8 *result)
{
	const u8 *data;
	int req_len;
	int ret;

	req_len = fp_build_write(sensor_command, payload, payload_len);
	if (req_len < 0)
		return req_len;
	ret = fp_send_request(req_len);
	if (ret)
		return ret;
	ret = fp_read_response(count, &data);
	if (ret)
		return ret;
	memcpy(result, data, count);
	return 0;
}

static int fp_read_indirect_byte(u8 *result)
{
	struct fp_qsee_header *header = fp_req;
	const u8 *raw = (u8 *)fp_rsp + sizeof(*header);
	const u8 *data;
	int ret;

	/* Windows ReadInfo_Indirectly asks the TA for one byte but accepts the
	 * transport result as an opaque response; this command does not always
	 * return the normal sensor frame used by 0x88. */
	header->command = cpu_to_le32(FP_QSEE_SPI_READ);
	header->data_len = 0;
	header->response_len = cpu_to_le32(6);
	ret = fp_send_request(sizeof(*header));
	if (ret)
		return ret;
	if (fp_rsp_len == sizeof(*header) + 6 && raw[0] == 0xf8 &&
		raw[1] == 0xf8 && raw[2] == 0xf8 && raw[3] == 0xf8 &&
		raw[4] == 0xf8 && raw[5] == 0xf8) {
		*result = raw[0];
		fp_dbg("accepted opaque 0x89 response byte %#x\n", *result);
		return 0;
	}
	/* Also accept a normal framed one-byte response if firmware supplies it. */
	if (fp_rsp_len == sizeof(*header) + 6 && raw[0] == FP_SENSOR_MARKER &&
		(((size_t)raw[1] << 8) | raw[2]) == 2 && raw[3] == FP_SENSOR_OK &&
		fp_xor8(raw + 1, 4) == raw[5]) {
		data = raw + 4;
		*result = data[0];
		return 0;
	}
	fp_dbg_dump("fpcmd: invalid 0x89 response: ", fp_rsp, fp_rsp_len);
	return -EPROTO;
}

static int fp_read_register(u8 reg, size_t count, u8 *result)
{
	u8 payload[] = { reg, count };
	int attempt, ret;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = fp_read_after_write(0x88, payload, sizeof(payload), count, result);
		if (!ret || (ret != -EPROTO && ret != -EBADMSG))
			break;
		msleep(5);
	}
	if (ret)
		return ret;
	if (reg != 0x1d)
		fp_dbg("register %#x = %*phN\n", reg, (int)count, result);
	msleep(1); /* ff_sc_ReadInfo_directly */
	return 0;
}

static int fp_write_info(u8 reg, u8 value)
{
	u8 payload[] = { reg, 1, value };

	/* Windows ff_sc_WriteInfo uses command 0x87 and a three-byte payload. */
	return fp_write_sensor(0x87, payload, sizeof(payload));
}

static int fp_init_sleep_mode(void)
{
	u8 indirect_payload[] = { 0x1d, 1 };
	u8 status[2], ignored;
	int attempt, ret;

	/* ff_sc_init_sleep_mode: WriteInfo(0x1f,1), WriteInfo(0x1e,1). */
	ret = fp_write_info(0x1f, 1);
	if (ret)
		return ret;
	ret = fp_write_info(0x1e, 1);
	if (ret)
		return ret;
	for (attempt = 0; attempt < 50; attempt++) {
		msleep(3);
		ret = fp_read_register(0x20, sizeof(status), status);
		if (!ret && status[0] == 0xa5 && status[1] == 0x5a)
			break;
	}
	if (attempt == 50)
		return ret ? ret : -ETIMEDOUT;

	/* Windows ff_sc_ReadInfo_Indirectly retries the complete 0x89 write/read
	 * transaction up to three times.  The sensor can return a transient raw
	 * 0xf8 byte sequence immediately after the mode writes; do not turn that
	 * first response into a permanent protocol failure. */
	ret = -EIO;
	for (attempt = 0; attempt < 3; attempt++) {
		ret = fp_build_write(0x89, indirect_payload,
				      sizeof(indirect_payload));
		if (ret >= 0)
			ret = fp_send_request(ret);
		if (!ret)
			ret = fp_read_indirect_byte(&ignored);
		if (!ret)
			break;
		fp_dbg("indirect read attempt %d failed: %d\n", attempt + 1, ret);
		msleep(1);
	}
	if (ret)
		return ret;
	msleep(1);
	ret = fp_read_register(0x20, sizeof(status), status);
	if (ret)
		return ret;
	if (status[0] != 0xa5 || status[1] != 0x5a)
		return -EIO;
	return 0;
}

static int fp_vendor_wake(void);

static int fp_vendor_init(void)
{
	u8 width, height;
	int ret;

	/* GPIO reset is a separate user-space GPIO v2 operation. Linux global GPIO
	 * numbers differ from TLMM line offsets on this board. */
	fp_dbg("init assumes the FTE7001 reset line was pulsed externally\n");
	/* ff_sc_fp_chip_init: wake/status, dimensions, 0x01/0x30 writes,
	 * then the sensor-mode sleep initialization. */
	ret = fp_vendor_wake();
	if (ret)
		return ret;
	ret = fp_read_register(0x14, sizeof(width), &width);
	if (ret)
		return ret;
	ret = fp_read_register(0x15, sizeof(height), &height);
	if (ret)
		return ret;
	if (!width || !height)
		return -ENODATA;
	ret = fp_write_info(0x01, 0x01);
	if (ret)
		return ret;
	ret = fp_write_info(0x30, 0xbb);
	if (ret)
		return ret;
	ret = fp_vendor_wake();
	if (ret)
		return ret;
	ret = fp_init_sleep_mode();
	if (ret)
		return ret;
	fp_dbg("Windows init sequence completed: resolution %ux%u\n", width, height);
	return 0;
}

static int fp_vendor_wake(void)
{
	const u8 wake_payload[] = { 0x01, 0x70 };
	u8 status[2];
	int attempt;
	int ret;

	ret = fp_read_register(0x20, sizeof(status), status);
	if (!ret && status[0] == 0xa5 && status[1] == 0x5a) {
		fp_dbg("sensor already awake\n");
		return 0;
	}

	for (attempt = 0; attempt < 10; attempt++) {
		ret = fp_write_sensor(0x8e, wake_payload, sizeof(wake_payload));
		if (ret)
			return ret;
		msleep(5);
		ret = fp_write_sensor(0x8e, wake_payload, sizeof(wake_payload));
		if (ret)
			return ret;
		msleep(10);

		ret = fp_read_register(0x20, sizeof(status), status);
		if (!ret && status[0] == 0xa5 && status[1] == 0x5a) {
			fp_dbg("sensor awake after %d attempt(s)\n", attempt + 1);
			return 0;
		}
		if (ret)
			fp_dbg("wake attempt %d status read failed: %d\n", attempt + 1, ret);
	}

	pr_err("fpcmd: sensor did not become ready after 10 wake attempts\n");
	return ret ? ret : -ETIMEDOUT;
}


/*
 * Windows OnScanImage first selects scan-image mode (0x87/00 01 6c),
 * programs the SRAM window with 0x8b/34 00 <big-endian byte count>, then
 * reads exactly 2*width*height bytes after a 20 ms delay.  The payload is
 * the encrypted 16-bit image buffer; the UMDF path decrypts and converts it
 * after this transport step.  Keep this interface raw and bounded so the
 * first Linux test can be inspected offline.
 */
static int fp_read_raw_response(size_t response_bytes, const u8 **data)
{
	struct fp_qsee_header *header = fp_req;
	int ret;

	if (response_bytes < 5 ||
	    response_bytes > FP_IO_SZ - sizeof(*header))
		return -E2BIG;
	header->command = cpu_to_le32(FP_QSEE_SPI_READ);
	header->data_len = 0;
	header->response_len = cpu_to_le32(response_bytes);
	ret = fp_send_request(sizeof(*header));
	if (ret)
		return ret;
	if (fp_rsp_len != sizeof(*header) + response_bytes)
		return -EPROTO;
	*data = (u8 *)fp_rsp + sizeof(*header);
	fp_dbg_dump("fpcmd: raw response head: ", *data,
		    min_t(size_t, response_bytes, 64));
	if (response_bytes > 64)
		fp_dbg_dump("fpcmd: raw response tail: ",
			    *data + response_bytes - min_t(size_t, response_bytes, 64),
			    min_t(size_t, response_bytes, 64));
	return 0;
}

static int fp_capture_raw(size_t image_bytes)
{
	static const u8 scan_mode[] = { 0x00, 0x01, 0x6c };
	u8 sram_setup[] = { 0x34, 0x00, 0x00, 0x00 };
	u8 status[2];
	const u8 *raw;
	size_t response_bytes = image_bytes + 5;
	int attempt, ret;

	if (!image_bytes || image_bytes > FP_CAPTURE_MAX || (image_bytes & 1))
		return -EINVAL;
	if (image_bytes > U16_MAX)
		return -E2BIG;

	/* OnScanImage wakes the part, switches to scan mode, then waits for the
	 * ready status before asking the SRAM window for the image. */
	ret = fp_vendor_wake();
	if (ret)
		return ret;
	ret = fp_write_sensor(0x87, scan_mode, sizeof(scan_mode));
	if (ret)
		return ret;
	ret = -ETIMEDOUT;
	for (attempt = 0; attempt < 6; attempt++) {
		msleep(10);
		ret = fp_read_register(0x20, sizeof(status), status);
		if (!ret && status[0] == 0xa5 && status[1] == 0x5a)
			break;
	}
	if (ret)
		return ret;

	sram_setup[2] = image_bytes >> 8;
	sram_setup[3] = image_bytes;
	ret = fp_write_sensor_no_status(0x8b, sram_setup, sizeof(sram_setup));
	if (ret)
		return ret;
	msleep(20);

	ret = fp_read_raw_response(response_bytes, &raw);
	if (ret)
		return ret;
	if (raw[0] == FP_SENSOR_MARKER &&
	    (((size_t)raw[1] << 8) | raw[2]) == image_bytes + 1 &&
	    raw[3] == FP_SENSOR_OK &&
	    fp_xor8(raw + 1, response_bytes - 2) == raw[response_bytes - 1]) {
		memcpy(fp_capture_data, raw + 4, image_bytes);
		fp_capture_len = image_bytes;
		fp_dbg("raw capture ok, %zu encrypted bytes; first 16=%*phN\n",
		       image_bytes, 16, fp_capture_data);
		return 0;
	}

	/* Never expose an invalid secure response as biometric image data. */
	fp_capture_len = 0;
	pr_err("fpcmd: sensor returned an invalid image frame\n");
	return -EPROTO;
}

static int fp_vendor_probe(void)
{
	u8 status[2], width, height;
	int ret;

	ret = fp_read_register(0x20, sizeof(status), status);
	if (ret)
		return ret;
	if (status[0] != 0xa5 || status[1] != 0x5a) {
		pr_err("fpcmd: sensor is not awake/ready; no automatic wake attempted\n");
		return -EAGAIN;
	}
	ret = fp_read_register(0x14, sizeof(width), &width);
	if (ret)
		return ret;
	ret = fp_read_register(0x15, sizeof(height), &height);
	if (ret)
		return ret;
	if (!width || !height)
		return -ENODATA;
	fp_dbg("probe ok: resolution %ux%u (no image capture)\n", width, height);
	return 0;
}

/*
 * Goodix GDIX5125. The same TA drives an MCU that speaks Milan frames (see
 * gaokun3_fpcmd_goodix.h). Requests use the Goodix TA envelope: type 1 writes
 * a frame to SPI, type 2 reads the MCU's pending packet, types 3/4 are
 * REQUEST_INIT_FP_DATA1/2. INIT replays the Windows boot order. The TA opens
 * its secure-storage files during INIT_FP_DATA; the in-kernel listener answers
 * those requests with a failure, which the TA treats as a fresh install
 * ("base available 0") and carries on. Image reads with CMD_TO_DEVICE 9 make
 * the TA return the whole image packet instead of keeping it for its own
 * algorithm, which needs the INIT_FP_DATA step to have run.
 */
#define GDX_MAGIC		0x00093418
#define GDX_REQ_HEADER		0x28
#define GDX_REQ_DATA		0x2c
#define GDX_RSP_DATA		0x28
#define GDX_REQ_WRITE		1
#define GDX_REQ_READ		2
#define GDX_REQ_INIT1		3
#define GDX_REQ_INIT2		4
#define GDX_DEV_DEFAULT		0
#define GDX_DEV_CAPTURE_IMAGE	9
#define GDX_RESULT_DONE		2
/* The TA read nothing from the MCU (no packet pending, or the MCU asleep). */
#define GDX_RESULT_NO_DATA	3
#define GDX_READ_CAP		0x60
#define GDX_IMAGE_CAP		0x7000
#define GDX_IMAGE_CMD		0x24
#define GDX_IMG_WAIT_MS		100
#define GDX_IMG_POLLS		15
/* The MCU sleeps after ~30 s idle and drops the command that wakes it. */
#define GDX_IDLE_NOP_MS		5000
#define GDX_TOUCH_AREAS		2
/* zlib CRC32 of the 224-byte type 14 template in gfspi.dll 1.1.143.622. */
#define GDX_CFG_CRC32		0x7aa2ecf5

static struct {
	u32 txn;
	ktime_t last_cmd;
	bool awake;
	bool ready;
	u16 base[GDX_FDT_AREAS];
	u16 threshold;
} gdx;

static void gdx_reset_state(void)
{
	memset(&gdx, 0, sizeof(gdx));
}

static int gdx_call(u32 type, u32 dev_cmd, const u8 *payload, size_t len,
		    u32 rsp_cap, const u8 **data, size_t *data_len)
{
	u8 *req = fp_req, *rsp = fp_rsp;
	/* Sizes as the Windows client passes them to the TA. */
	size_t req_len = (len + GDX_REQ_HEADER + 0x44) & ~0x3f;
	size_t rsp_len = (rsp_cap + 0x68) & ~0x3f;
	u32 total, dlen, llen;
	int ret;

	if (req_len > FP_IO_SZ || rsp_len > FP_IO_SZ)
		return -E2BIG;
	memset(req, 0, req_len);
	put_unaligned_le32(GDX_MAGIC, req);
	put_unaligned_le32(len + GDX_REQ_HEADER, req + 0x04);
	put_unaligned_le32(type, req + 0x08);
	put_unaligned_le32(++gdx.txn, req + 0x10);
	/* +0x14 control and +0x15 log switch stay 0, as do the log sizes. */
	put_unaligned_le32(dev_cmd, req + 0x18);
	put_unaligned_le32(rsp_cap, req + 0x1c);
	put_unaligned_le32(len, req + 0x28);
	if (len)
		memcpy(req + GDX_REQ_DATA, payload, len);
	memset(rsp, 0, rsp_len);
	ret = qcom_scm_qseecom_app_send(fp_app_id, req, req_len, rsp, rsp_len);
	if (ret) {
		pr_err("fpcmd: goodix secure call type %u failed: %d\n", type, ret);
		return ret;
	}
	total = get_unaligned_le32(rsp);
	dlen = get_unaligned_le32(rsp + 0x1c);
	llen = get_unaligned_le32(rsp + 0x24);
	if (dlen > rsp_cap || llen > rsp_len ||
	    total != GDX_RSP_DATA + dlen + llen || total > rsp_len ||
	    get_unaligned_le32(rsp + 0x08) != type ||
	    get_unaligned_le32(rsp + 0x10) != gdx.txn) {
		pr_err("fpcmd: goodix TA response rejected (type %u)\n", type);
		return -EPROTO;
	}
	if (type == GDX_REQ_READ &&
	    get_unaligned_le32(rsp + 0x04) == GDX_RESULT_NO_DATA)
		return -ENODATA;
	if (get_unaligned_le32(rsp + 0x04) != GDX_RESULT_DONE) {
		pr_err("fpcmd: goodix TA result %u (type %u)\n",
		       get_unaligned_le32(rsp + 0x04), type);
		return -EIO;
	}
	*data = rsp + GDX_RSP_DATA;
	*data_len = dlen;
	return 0;
}

static int gdx_write(u8 cmd0, u8 cmd1, const u8 *data, size_t len)
{
	u8 frame[GDX_CFG_LEN + GDX_FRAME_OVERHEAD];
	const u8 *rd;
	size_t rl;
	int n;

	n = gdx_build_frame(frame, sizeof(frame), cmd0, cmd1, data, len);
	if (n < 0)
		return n;
	n = gdx_call(GDX_REQ_WRITE, GDX_DEV_DEFAULT, frame, n, 0, &rd, &rl);
	if (n) {
		gdx.awake = false;
		return n;
	}
	gdx.last_cmd = ktime_get_boottime();
	return 0;
}

static int gdx_nop(void)
{
	static const u8 zero[4];
	int ret;

	ret = gdx_write(0, 0, zero, sizeof(zero));
	if (ret)
		return ret;
	msleep(10);
	gdx.awake = true;
	return 0;
}

/* Boot time includes suspend, so a resumed system sends the NOP too. */
static int gdx_wake(void)
{
	if (gdx.awake &&
	    ktime_ms_delta(ktime_get_boottime(), gdx.last_cmd) < GDX_IDLE_NOP_MS)
		return 0;
	return gdx_nop();
}

static int gdx_read(u32 dev_cmd, u32 cap, struct gdx_packet *pkt)
{
	const u8 *data;
	size_t len;
	int ret;

	ret = gdx_call(GDX_REQ_READ, dev_cmd, NULL, 0, cap, &data, &len);
	if (ret)
		return ret;
	return gdx_parse_packet(data, len, pkt);
}

/* Send a command and wait for its reply; returns the reply length. */
static int gdx_command(u8 cmd0, u8 cmd1, const u8 *data, size_t len,
		       u8 *reply, size_t min_len, size_t cap)
{
	u8 want = cmd0 << 4 | cmd1 << 1;
	struct gdx_packet pkt;
	int attempt, ret;

	ret = gdx_write(cmd0, cmd1, data, len);
	if (ret)
		return ret;
	for (attempt = 0; attempt < 5; attempt++) {
		msleep(20);
		ret = gdx_read(GDX_DEV_DEFAULT, GDX_READ_CAP, &pkt);
		if (ret == -ENODATA || ret == -EPROTO || ret == -EBADMSG)
			continue;
		if (ret)
			break;
		if (pkt.cmd != want) {
			fp_dbg("goodix: packet %#x while waiting for %#x\n",
			       pkt.cmd, want);
			ret = -EPROTO;
			continue;
		}
		if (pkt.len < min_len || pkt.len > cap) {
			ret = -EPROTO;
			break;
		}
		memcpy(reply, pkt.data, pkt.len);
		return pkt.len;
	}
	/*
	 * Next time, wake the MCU first: it may have slept through this one.
	 * A missing or garbled reply is reported as -EPROTO; other errors come
	 * from the secure call itself.
	 */
	gdx.awake = false;
	pr_err("fpcmd: goodix command %u/%u got no valid reply: %d\n",
	       cmd0, cmd1, ret);
	return ret == -ENODATA || ret == -EBADMSG ? -EPROTO : ret;
}

static int gdx_init_data(u32 type, const u8 *payload)
{
	const u8 *data;
	size_t len;
	int ret;

	ret = gdx_call(type, GDX_DEV_DEFAULT, payload, GDX_INIT_LEN,
		       GDX_INIT_LEN, &data, &len);
	if (!ret && len != GDX_INIT_LEN)
		ret = -EPROTO;
	if (ret)
		pr_err("fpcmd: goodix INIT_FP_DATA%u failed: %d\n", type - 2, ret);
	return ret;
}

static int gdx_load_config(u8 **cfg)
{
	void *buf = NULL;
	ssize_t ret;

	/* Without a file size, a larger file fails before anything is read. */
	ret = kernel_read_file_from_path(gdx_cfg_path, 0, &buf, GDX_CFG_LEN,
					 NULL, READING_FIRMWARE);
	if (ret < 0) {
		pr_err("fpcmd: goodix config %s: %zd\n", gdx_cfg_path, ret);
		return ret;
	}
	if (ret != GDX_CFG_LEN ||
	    (crc32_le(~0, buf, GDX_CFG_LEN) ^ ~0) != GDX_CFG_CRC32) {
		pr_err("fpcmd: goodix config %s is not the known template\n",
		       gdx_cfg_path);
		vfree(buf);
		return -EINVAL;
	}
	*cfg = buf;
	return 0;
}

static int gdx_fdt_read(u16 *values)
{
	static const u8 manual[2 + 2 * GDX_FDT_AREAS] = { 0x09, 0x01 };
	u8 reply[GDX_FDT_REPLY_LEN];
	int i, ret;

	ret = gdx_command(3, 3, manual, sizeof(manual), reply,
			  GDX_FDT_REPLY_LEN, GDX_FDT_REPLY_LEN);
	if (ret < 0)
		return ret;
	for (i = 0; i < GDX_FDT_AREAS; i++)
		values[i] = get_unaligned_le16(reply + 4 + 2 * i);
	return 0;
}

static int gdx_init(void)
{
	static const u8 zero2[2], state_req[] = { 0x55, 0x12, 0x34, 0, 0 };
	static const u8 idle[] = { 0x01, 0x14 }, mode_idle[] = { 0x14, 0x00 };
	static const u8 chip_req[] = { 0, 0, 0, 4, 0 };
	u8 reply[64], otp[GDX_OTP_LEN], dac[8], payload[GDX_INIT_LEN];
	char version[64] = "";
	struct gdx_otp_info info;
	u8 *cfg = NULL;
	u32 chip;
	int i, ret;

	gdx_reset_state();
	/* Read the template before touching the MCU. */
	ret = gdx_load_config(&cfg);
	if (ret)
		return ret;

	/* Windows order: NOP + version, NOP + state, NOP + version, idle. */
	ret = gdx_nop();
	if (!ret)
		ret = gdx_command(10, 4, zero2, 2, reply, 1, sizeof(reply) - 1);
	if (ret < 0)
		goto out;
	memcpy(version, reply, ret);
	version[ret] = 0;
	ret = gdx_nop();
	if (!ret)
		ret = gdx_command(10, 7, state_req, sizeof(state_req), reply, 1,
				  sizeof(reply));
	if (ret >= 0)
		ret = gdx_nop();
	if (!ret)
		ret = gdx_command(10, 4, zero2, 2, reply, 1, sizeof(reply));
	if (ret >= 0)
		ret = gdx_command(10, 1, idle, sizeof(idle), reply, 1, sizeof(reply));
	if (ret < 0)
		goto out;
	msleep(2);
	ret = gdx_command(8, 1, chip_req, sizeof(chip_req), reply, 4, 4);
	if (ret < 0)
		goto out;
	chip = get_unaligned_le16(reply + 1);
	if (chip != 0x2507 && chip != 0x2508 && chip != 0x2510) {
		pr_err("fpcmd: goodix chip %#x is not a ChicagoT part\n", chip);
		ret = -ENODEV;
		goto out;
	}

	gdx_init_payload(payload, chip, version, NULL, NULL);
	ret = gdx_init_data(GDX_REQ_INIT1, payload);
	if (ret)
		goto out;
	ret = gdx_command(10, 3, zero2, 2, otp, GDX_OTP_LEN, GDX_OTP_LEN);
	if (ret < 0)
		goto out;
	ret = gdx_parse_otp(otp, &info);
	if (ret) {
		pr_err("fpcmd: goodix OTP has no usable DAC values\n");
		goto out;
	}
	if (!info.cp_ok || !info.ft_ok || !info.mt_ok)
		pr_warn("fpcmd: goodix OTP CRC cp=%d ft=%d mt=%d\n",
			info.cp_ok, info.ft_ok, info.mt_ok);
	ret = gdx_cfg_patch(cfg, &info);
	if (ret) {
		pr_err("fpcmd: goodix config template does not fit: %d\n", ret);
		goto out;
	}
	for (i = 0; i < 4; i++)
		put_unaligned_le16(info.dac[i], dac + 2 * i);
	fp_dbg("goodix chip %#x '%s' dac %#x/%#x/%#x/%#x tcode %#x delta %#x\n",
	       chip, version, info.dac[0], info.dac[1], info.dac[2], info.dac[3],
	       info.tcode, info.fdt_delta);

	ret = gdx_command(10, 1, idle, sizeof(idle), reply, 1, sizeof(reply));
	if (ret < 0)
		goto out;
	/* Mode idle has no reply. */
	ret = gdx_write(7, 0, mode_idle, sizeof(mode_idle));
	if (ret)
		goto out;
	msleep(50);
	ret = gdx_command(9, 4, dac, sizeof(dac), reply, 2, 2);
	if (ret >= 0 && reply[0] != 1)
		ret = -EIO;
	if (ret < 0)
		goto out;
	ret = gdx_command(9, 0, cfg, GDX_CFG_LEN, reply, 2, 2);
	if (ret >= 0 && reply[0] != 1)
		ret = -EIO;
	if (ret < 0) {
		pr_err("fpcmd: goodix config download failed: %d\n", ret);
		goto out;
	}
	ret = gdx_nop();
	if (!ret)
		ret = gdx_command(10, 7, state_req, sizeof(state_req), reply, 1,
				  sizeof(reply));
	if (ret < 0)
		goto out;

	gdx_init_payload(payload, chip, version, otp, &info);
	ret = gdx_init_data(GDX_REQ_INIT2, payload);
	if (ret)
		goto out;

	/* No-finger reference for the finger detect areas. */
	ret = gdx_fdt_read(gdx.base);
	if (ret)
		goto out;
	gdx.threshold = 2 * info.fdt_delta;
	gdx.ready = true;
	fp_dbg("goodix ready, fdt base %u %u %u %u %u %u %u %u %u %u threshold %u\n",
	       gdx.base[0], gdx.base[1], gdx.base[2], gdx.base[3], gdx.base[4],
	       gdx.base[5], gdx.base[6], gdx.base[7], gdx.base[8], gdx.base[9],
	       gdx.threshold);
out:
	vfree(cfg);
	return ret < 0 ? ret : 0;
}

/*
 * Finger presence from the FDT areas. A covered area reads lower than its
 * no-finger reference by more than twice the OTP FDT delta (the MCU's own
 * down/up thresholds sit at (v >> 1) -/+ delta). Areas within the threshold
 * follow slow drift; areas well above it mean the reference was taken with a
 * finger on the key, so they take the new value.
 */
static int gdx_finger_status(u8 *status)
{
	u16 cur[GDX_FDT_AREAS];
	int i, d, down = 0, ret;

	if (!gdx.ready)
		return -ENODEV;
	ret = gdx_wake();
	if (!ret)
		ret = gdx_fdt_read(cur);
	if (ret)
		return ret;
	for (i = 0; i < GDX_FDT_AREAS; i++)
		if (gdx.base[i] - cur[i] > gdx.threshold)
			down++;
	*status = down >= GDX_TOUCH_AREAS;
	if (!*status) {
		for (i = 0; i < GDX_FDT_AREAS; i++) {
			d = cur[i] - gdx.base[i];
			if (d > gdx.threshold)
				gdx.base[i] = cur[i];
			else if (d >= -gdx.threshold)
				gdx.base[i] += d / 4;
		}
	}
	fp_dbg("goodix fdt %u %u %u %u %u %u %u %u %u %u down %d\n",
	       cur[0], cur[1], cur[2], cur[3], cur[4], cur[5], cur[6], cur[7],
	       cur[8], cur[9], down);
	return 0;
}

static int gdx_capture(size_t image_bytes)
{
	static const u8 image_req[] = { 0x01, 0x00 };
	u16 *pixels = (u16 *)fp_capture_data;
	struct gdx_packet pkt;
	int attempt, i, ret;

	fp_capture_len = 0;
	if (image_bytes != GDX_IMG_PIXELS * sizeof(u16))
		return -EINVAL;
	if (!gdx.ready)
		return -ENODEV;
	ret = gdx_wake();
	if (!ret)
		ret = gdx_write(2, 2, image_req, sizeof(image_req));
	if (ret)
		return ret;
	/*
	 * The image is ready 100-130 ms after the request; until then the TA
	 * reads nothing and says so. Without the IRQ line, poll for it. Each
	 * empty poll still clocks the whole capacity over SPI, hence the wait.
	 */
	msleep(GDX_IMG_WAIT_MS);
	for (attempt = 0; attempt < GDX_IMG_POLLS; attempt++) {
		ret = gdx_read(GDX_DEV_CAPTURE_IMAGE, GDX_IMAGE_CAP, &pkt);
		if (!ret && pkt.cmd == GDX_IMAGE_CMD)
			break;
		/* Keep polling past a late reply to an earlier command. */
		if (!ret)
			fp_dbg("goodix: packet %#x while waiting for the image\n",
			       pkt.cmd);
		else if (ret != -ENODATA && ret != -EPROTO && ret != -EBADMSG)
			break;
		msleep(20);
	}
	fp_dbg("goodix image after %d polls: %d\n", attempt + 1, ret);
	if (attempt == GDX_IMG_POLLS)
		ret = -ENODATA;
	if (!ret && pkt.len != GDX_IMG_DATA_LEN)
		ret = -EPROTO;
	if (!ret)
		ret = gdx_decode_image(pkt.data, pkt.len, pixels);
	/* The raw image is plaintext: do not leave it in the shared buffer. */
	memzero_explicit(fp_rsp, FP_IO_SZ);
	if (ret) {
		gdx.awake = false;
		pr_err("fpcmd: goodix image read failed: %d\n", ret);
		/* Like a command without a reply. */
		return ret == -ENODATA || ret == -EBADMSG ? -EPROTO : ret;
	}
	for (i = 0; i < GDX_IMG_PIXELS; i++)
		cpu_to_le16s(&pixels[i]);
	fp_capture_len = image_bytes;
	return 0;
}

static int gdx_probe(void)
{
	static const u8 zero2[2];
	u8 reply[64];
	int ret;

	ret = gdx_wake();
	if (!ret)
		ret = gdx_command(10, 4, zero2, 2, reply, 1, sizeof(reply));
	return ret < 0 ? ret : 0;
}

static bool fp_goodix(void)
{
	return fp_sensor == GAOKUN3_FPCMD_SENSOR_GOODIX;
}

static long fp_ioctl(struct file *file, unsigned int command,
		     unsigned long argument)
{
	void __user *argp = (void __user *)argument;
	struct gaokun3_fpcmd_capture capture;
	u32 sensor;
	u8 status;
	int ret;

	(void)file;
	switch (command) {
	case GAOKUN3_FPCMD_IOC_LOAD:
		mutex_lock(&fp_lock);
		ret = fp_load();
		mutex_unlock(&fp_lock);
		return ret;
	case GAOKUN3_FPCMD_IOC_UNLOAD:
		mutex_lock(&fp_lock);
		ret = fp_unload();
		mutex_unlock(&fp_lock);
		return ret;
	case GAOKUN3_FPCMD_IOC_SET_SENSOR:
		if (copy_from_user(&sensor, argp, sizeof(sensor)))
			return -EFAULT;
		if (sensor != GAOKUN3_FPCMD_SENSOR_FOCALTECH &&
		    sensor != GAOKUN3_FPCMD_SENSOR_GOODIX)
			return -EINVAL;
		mutex_lock(&fp_lock);
		ret = fp_inited ? -EBUSY : 0;
		if (!ret)
			fp_sensor = sensor;
		mutex_unlock(&fp_lock);
		return ret;
	case GAOKUN3_FPCMD_IOC_INIT:
		mutex_lock(&fp_lock);
		if (!fp_loaded)
			ret = -ENODEV;
		else
			ret = fp_goodix() ? gdx_init() : fp_vendor_init();
		fp_inited = !ret;
		mutex_unlock(&fp_lock);
		if (ret)
			pr_err("fpcmd: sensor initialization failed: %d\n", ret);
		return ret;
	case GAOKUN3_FPCMD_IOC_PROBE:
		mutex_lock(&fp_lock);
		if (!fp_loaded)
			ret = -ENODEV;
		else
			ret = fp_goodix() ? gdx_probe() : fp_vendor_probe();
		mutex_unlock(&fp_lock);
		if (ret)
			pr_err("fpcmd: sensor probe failed: %d\n", ret);
		return ret;
	case GAOKUN3_FPCMD_IOC_WAKE:
		mutex_lock(&fp_lock);
		if (!fp_loaded)
			ret = -ENODEV;
		else
			ret = fp_goodix() ? gdx_nop() : fp_vendor_wake();
		mutex_unlock(&fp_lock);
		return ret;
	case GAOKUN3_FPCMD_IOC_CAPTURE:
		if (copy_from_user(&capture, argp, sizeof(capture)))
			return -EFAULT;
		if (capture.reserved || !capture.user_ptr)
			return -EINVAL;
		mutex_lock(&fp_lock);
		if (!fp_loaded)
			ret = -ENODEV;
		else if (fp_goodix())
			ret = gdx_capture(capture.image_bytes);
		else
			ret = fp_capture_raw(capture.image_bytes);
		if (!ret && copy_to_user(u64_to_user_ptr(capture.user_ptr),
					 fp_capture_data, fp_capture_len))
			ret = -EFAULT;
		/* Goodix images are plaintext; keep no copy of the last one. */
		memzero_explicit(fp_capture_data, fp_capture_len);
		fp_capture_len = 0;
		mutex_unlock(&fp_lock);
		return ret;
	case GAOKUN3_FPCMD_IOC_GET_FINGER_STATUS:
		mutex_lock(&fp_lock);
		if (!fp_loaded)
			ret = -ENODEV;
		else if (fp_goodix())
			ret = gdx_finger_status(&status);
		else
			ret = fp_read_register(0x1d, 1, &status);
		mutex_unlock(&fp_lock);
		if (ret)
			return ret;
		status &= 1;
		return copy_to_user(argp, &status, sizeof(status)) ? -EFAULT : 0;
	default:
		return -ENOTTY;
	}
}

/* Single owner across processes and threads; close after a HAL crash must
 * shut down the TA before any subsequent GPIO reset. A failed shutdown keeps
 * this device unavailable until reboot, retaining the secure buffers. */
static int fp_open(struct inode *inode, struct file *file)
{
	int ret = 0;

	mutex_lock(&fp_lock);
	if (fp_opened || fp_loaded)
		ret = -EBUSY;
	else
		fp_opened = true;
	mutex_unlock(&fp_lock);
	return ret;
}

static int fp_release(struct inode *inode, struct file *file)
{
	int ret;

	mutex_lock(&fp_lock);
	ret = fp_unload();
	if (!ret) {
		fp_opened = false;
		fp_sensor = GAOKUN3_FPCMD_SENSOR_FOCALTECH;
	}
	mutex_unlock(&fp_lock);
	return ret;
}

static const struct file_operations fp_fops = {
	.owner = THIS_MODULE,
	.open = fp_open,
	.release = fp_release,
	.unlocked_ioctl = fp_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = compat_ptr_ioctl,
#endif
	.llseek = noop_llseek,
};

static struct miscdevice fp_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "gaokun3_fpcmd",
	.fops = &fp_fops,
	.mode = 0600,
};

static int __init fpcmd_init(void)
{
	int ret;

	fp_capture_data = vzalloc(FP_CAPTURE_MAX);
	if (!fp_capture_data)
		return -ENOMEM;
	ret = misc_register(&fp_miscdev);
	if (ret) {
		vfree(fp_capture_data);
		fp_capture_data = NULL;
		return ret;
	}
	fp_dbg("registered /dev/%s; no TA call until an explicit ioctl\n",
	       fp_miscdev.name);
	return 0;
}

static void __exit fpcmd_exit(void)
{
	/* The load reference prevents exit while the TA is still active. */
	misc_deregister(&fp_miscdev);
	vfree(fp_capture_data);
	fp_capture_data = NULL;
	fp_capture_len = 0;
}
module_init(fpcmd_init);
module_exit(fpcmd_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Gaokun3 FocalTech/Goodix fingerprint QSEE transport");
