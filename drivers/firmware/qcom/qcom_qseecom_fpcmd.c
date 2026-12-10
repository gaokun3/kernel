// SPDX-License-Identifier: GPL-2.0
#include <crypto/sha2.h>
#include <linux/capability.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/fs.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

#include <uapi/linux/gaokun3_fpcmd.h>

#include "gaokun3_fpcmd_focaltech.h"
#include "gaokun3_fpcmd_goodix.h"
#include "gaokun3_fpcmd_scm.h"

#define FP_TA_FIRMWARE	"qcom/gaokun3/fingerpr.mbn"
#define FP_GOODIX_CFG	"qcom/gaokun3/gaokun3-goodix-cfg.bin"
#define FP_TA_SIZE	3669575
#define FP_IO_SZ	SZ_32K

/*
 * The TA requires the APP_START image physical address to be 4 MiB aligned.
 * qcom_tzmem backs a STATIC pool with dma_alloc_coherent(), which on this
 * platform is served by CMA.  cma_alloc_aligned() only guarantees
 * CONFIG_CMA_ALIGNMENT (8 pages = 1 MiB), so a 4 MiB pool can land at a
 * non-4 MiB-aligned address.  Allocate one extra stage of slack and use the
 * aligned subrange inside it; an 8 MiB span always contains a 4 MiB boundary.
 */
#define GAOKUN3_FP_STAGE_ALLOC_SIZE	(2 * GAOKUN3_FP_STAGE_SIZE)

static_assert(GDX_IMG_WIDTH == GAOKUN3_FPCMD_GOODIX_WIDTH);
static_assert(GDX_IMG_HEIGHT == GAOKUN3_FPCMD_GOODIX_HEIGHT);
static_assert(GDX_IMG_PIXELS * sizeof(u16) == 11520);
static_assert(FT_IMG_WIDTH == GAOKUN3_FPCMD_FOCALTECH_WIDTH);
static_assert(FT_IMG_HEIGHT == GAOKUN3_FPCMD_FOCALTECH_HEIGHT);
static_assert(FT_IMG_BYTES == 15680);

#define FP_MAX_IMG_PIXELS	MAX(GDX_IMG_PIXELS, FT_IMG_PIXELS)

static const u8 fp_ta_sha256[SHA256_DIGEST_SIZE] = {
	0xb0, 0x81, 0x54, 0x3c, 0x7b, 0x6a, 0xe4, 0x36,
	0x09, 0x69, 0x00, 0x78, 0x36, 0x74, 0x76, 0x01,
	0xe8, 0xc4, 0x8e, 0xc4, 0x8a, 0x83, 0x35, 0xa5,
	0x47, 0x9e, 0x45, 0xec, 0x0e, 0x34, 0x35, 0x5a,
};

static const u8 fp_cfg_sha256[SHA256_DIGEST_SIZE] = {
	0x27, 0x35, 0x37, 0x37, 0x8e, 0x75, 0x9c, 0xc1,
	0x9b, 0x82, 0x9c, 0x6c, 0x5a, 0x3b, 0x52, 0x26,
	0xda, 0x60, 0x3b, 0x55, 0xf9, 0x6b, 0xe6, 0xbc,
	0xdf, 0x9a, 0x2e, 0x66, 0xc6, 0xc2, 0x67, 0x25,
};

static DEFINE_MUTEX(fp_lock);
static struct qcom_tzmem_pool *fp_stage_pool, *fp_io_pool;
static void *fp_stage, *fp_req, *fp_rsp;
static u32 fp_app_id;
static u32 fp_sensor = GAOKUN3_FPCMD_SENSOR_GOODIX;
static bool fp_opened, fp_loaded, fp_quarantined;
static bool fp_io_failed;
static u16 fp_pixels[FP_MAX_IMG_PIXELS];
static struct miscdevice fp_miscdev;

static void gdx_reset_state(void);
static void ft_reset_state(void);

static int fp_request_firmware(struct device *dev, const char *name, void *buf,
			       size_t capacity, size_t size,
			       const u8 expected[SHA256_DIGEST_SIZE])
{
	const struct firmware *fw;
	u8 digest[SHA256_DIGEST_SIZE];
	int ret;

	ret = request_firmware_into_buf(&fw, name, dev, buf, capacity);
	if (ret)
		return ret;
	if (fw->size != size || fw->data != buf) {
		ret = -EINVAL;
	} else {
		sha256(buf, size, digest);
		if (memcmp(digest, expected, sizeof(digest)))
			ret = -EKEYREJECTED;
	}
	release_firmware(fw);
	return ret;
}

static void fp_free_buffers(void)
{
	if (fp_req) {
		memzero_explicit(fp_req, FP_IO_SZ);
		qcom_tzmem_free(fp_req);
	}
	if (fp_rsp) {
		memzero_explicit(fp_rsp, FP_IO_SZ);
		qcom_tzmem_free(fp_rsp);
	}
	if (fp_stage)
		qcom_tzmem_free(fp_stage);
	qcom_tzmem_pool_free(fp_io_pool);
	qcom_tzmem_pool_free(fp_stage_pool);
	fp_req = NULL;
	fp_rsp = NULL;
	fp_stage = NULL;
	fp_io_pool = NULL;
	fp_stage_pool = NULL;
}

static int fp_load(void)
{
	struct qcom_tzmem_pool_config cfg = {
		.initial_size = GAOKUN3_FP_STAGE_ALLOC_SIZE,
		.max_size = GAOKUN3_FP_STAGE_ALLOC_SIZE,
		.policy = QCOM_TZMEM_POLICY_STATIC,
	};
	struct device *dev = fp_miscdev.parent;
	void *fp_image;
	phys_addr_t phys;
	size_t offset;
	bool uncertain;
	int ret;

	if (fp_loaded)
		return -EBUSY;
	fp_stage_pool = qcom_tzmem_pool_new(&cfg);
	if (IS_ERR(fp_stage_pool)) {
		ret = PTR_ERR(fp_stage_pool);
		fp_stage_pool = NULL;
		return ret;
	}
	fp_stage = qcom_tzmem_alloc(fp_stage_pool, GAOKUN3_FP_STAGE_ALLOC_SIZE,
				   GFP_KERNEL);
	if (!fp_stage) {
		ret = -ENOMEM;
		goto free_buffers;
	}
	phys = qcom_tzmem_to_phys(fp_stage);
	if (!phys) {
		ret = -EINVAL;
		goto free_buffers;
	}
	offset = ALIGN(phys, GAOKUN3_FP_STAGE_SIZE) - phys;
	fp_image = fp_stage + offset;
	memset(fp_image, 0, GAOKUN3_FP_STAGE_SIZE);
	ret = fp_request_firmware(dev, FP_TA_FIRMWARE, fp_image,
				  GAOKUN3_FP_STAGE_SIZE, FP_TA_SIZE, fp_ta_sha256);
	if (ret)
		goto free_buffers;

	cfg.initial_size = cfg.max_size = 2 * FP_IO_SZ;
	fp_io_pool = qcom_tzmem_pool_new(&cfg);
	if (IS_ERR(fp_io_pool)) {
		ret = PTR_ERR(fp_io_pool);
		fp_io_pool = NULL;
		goto free_buffers;
	}
	fp_req = qcom_tzmem_alloc(fp_io_pool, FP_IO_SZ, GFP_KERNEL);
	fp_rsp = qcom_tzmem_alloc(fp_io_pool, FP_IO_SZ, GFP_KERNEL);
	if (!fp_req || !fp_rsp) {
		ret = -ENOMEM;
		goto free_buffers;
	}

	ret = qcom_scm_gaokun3_fp_start(fp_image, FP_TA_SIZE, &fp_app_id, &uncertain);
	if (!ret) {
		fp_loaded = true;
		__module_get(THIS_MODULE);
		return 0;
	}
	if (uncertain) {
		fp_quarantined = true;
		__module_get(THIS_MODULE);
		dev_err(dev, "fingerprint TA state unknown (%d); retaining buffers\n", ret);
		return ret;
	}

free_buffers:
	fp_free_buffers();
	return ret;
}

static int fp_unload(void)
{
	int ret;

	if (fp_quarantined)
		return -EIO;
	if (!fp_loaded)
		return 0;

	ret = qcom_scm_gaokun3_fp_stop(fp_app_id);
	if (ret) {
		fp_quarantined = true;
		dev_err(fp_miscdev.parent, "fingerprint TA shutdown failed (%d); retaining buffers\n",
			ret);
		return ret;
	}

	fp_loaded = false;
	fp_app_id = 0;
	fp_io_failed = false;
	gdx_reset_state();
	ft_reset_state();
	fp_free_buffers();
	module_put(THIS_MODULE);
	return 0;
}

/*
 * Goodix GDIX5125. The same TA drives an MCU that speaks Milan frames (see
 * gaokun3_fpcmd_goodix.h). Requests use the Goodix TA envelope: type 1 writes
 * a frame to SPI, type 2 reads the MCU's pending packet, types 3/4 are
 * REQUEST_INIT_FP_DATA1/2. INIT replays the Windows boot order. The TA opens
 * its secure-storage files during INIT_FP_DATA; SCM answers those requests
 * with a failure, which the TA treats as a fresh install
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

	if (fp_io_failed)
		return -ESHUTDOWN;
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
	ret = qcom_scm_gaokun3_fp_send(fp_app_id, req, req_len, rsp, rsp_len);
	if (ret) {
		fp_io_failed = true;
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
	u8 *cfg __free(kfree) = kmalloc(GDX_CFG_LEN, GFP_KERNEL);
	u32 chip;
	int i, ret;

	gdx_reset_state();
	if (!cfg)
		return -ENOMEM;
	ret = fp_request_firmware(fp_miscdev.parent, FP_GOODIX_CFG, cfg,
				  GDX_CFG_LEN, GDX_CFG_LEN, fp_cfg_sha256);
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
out:
	memzero_explicit(otp, sizeof(otp));
	memzero_explicit(payload, sizeof(payload));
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
	return 0;
}

static int gdx_capture(void)
{
	static const u8 image_req[] = { 0x01, 0x00 };
	struct gdx_packet pkt;
	int attempt, i, ret;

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
		if (ret && ret != -ENODATA && ret != -EPROTO && ret != -EBADMSG)
			break;
		msleep(20);
	}
	if (attempt == GDX_IMG_POLLS)
		ret = -ENODATA;
	if (!ret && pkt.len != GDX_IMG_DATA_LEN)
		ret = -EPROTO;
	if (!ret)
		ret = gdx_decode_image(pkt.data, pkt.len, fp_pixels);
	if (ret) {
		gdx.awake = false;
		pr_err("fpcmd: goodix image read failed: %d\n", ret);
		/* Like a command without a reply. */
		return ret == -ENODATA || ret == -EBADMSG ? -EPROTO : ret;
	}
	for (i = 0; i < GDX_IMG_PIXELS; i++)
		cpu_to_le16s(&fp_pixels[i]);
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

/*
 * FocalTech FTE7001 (FT9769 MCU + FT9391 sensor).
 * Uses the same factory-signed fingerpr.mbn TA with a 12-byte LE32 header
 * (cmd, wlen, rlen): 0x8023 switches QSEE_SPI_DEVICE_22 to SPI mode 1,
 * 0x8021 writes a framed SPI command, and 0x8020 reads the MCU response.
 */
#define FT_TA_HDR_SIZE		12
#define FT_WAKE_RETRIES		5

static struct {
	bool ready;
} ft;

static void ft_reset_state(void)
{
	memset(&ft, 0, sizeof(ft));
}

static int ft_ta_call(u32 cmd, const u8 *tx, size_t tx_len,
		      u8 *rx, size_t rx_len)
{
	u8 *req = fp_req, *rsp = fp_rsp;
	size_t req_len = FT_TA_HDR_SIZE + tx_len;
	size_t rsp_len = FT_TA_HDR_SIZE + rx_len;
	int ret;

	if (fp_io_failed)
		return -ESHUTDOWN;
	if (req_len > FP_IO_SZ || rsp_len > FP_IO_SZ)
		return -E2BIG;

	memset(req, 0, req_len);
	put_unaligned_le32(cmd, req);
	put_unaligned_le32(tx_len, req + 4);
	put_unaligned_le32(rx_len, req + 8);
	if (tx_len)
		memcpy(req + FT_TA_HDR_SIZE, tx, tx_len);

	memset(rsp, 0, rsp_len);
	ret = qcom_scm_gaokun3_fp_send(fp_app_id, req, req_len, rsp, rsp_len);
	if (ret) {
		fp_io_failed = true;
		pr_err("fpcmd: focaltech secure call %#x failed: %d\n", cmd, ret);
		return ret;
	}

	if (rx_len && rx)
		memcpy(rx, rsp + FT_TA_HDR_SIZE, rx_len);
	return 0;
}

static int ft_set_spi_mode1(void)
{
	static const u8 zero3[3];

	return ft_ta_call(FT_TA_CMD_SPI_MODE, zero3, sizeof(zero3), NULL, 0);
}

static int ft_spi_write(const u8 *tx, size_t len)
{
	return ft_ta_call(FT_TA_CMD_SPI_WRITE, tx, len, NULL, 0);
}

static int ft_spi_read(u8 *rx, size_t len)
{
	return ft_ta_call(FT_TA_CMD_SPI_READ, NULL, 0, rx, len);
}

static int ft_wake_mcu(unsigned int retries)
{
	static const u8 wake_byte;
	u8 ping[FT_FRAME_OVERHEAD];
	u8 raw[7];
	const u8 *data;
	size_t data_len;
	u8 status;
	unsigned int i;
	int n, ret;

	n = ft_build_frame(ping, sizeof(ping), FT_CMD_WAKE_PING, NULL, 0);
	if (n < 0)
		return n;

	for (i = 0; i < retries; i++) {
		ret = ft_spi_write(&wake_byte, sizeof(wake_byte));
		if (ret)
			return ret;
		msleep(20);
		ret = ft_spi_write(ping, n);
		if (ret)
			return ret;
		usleep_range(5000, 5500);
		ret = ft_spi_read(raw, sizeof(raw));
		if (ret)
			return ret;
		if (!ft_parse_frame(raw, sizeof(raw), &status, &data, &data_len) &&
		    status == FT_STATUS_OK && data_len == 2 &&
		    data[0] == 0x55 && data[1] == 0xaa)
			return 0;
	}
	return -EPROTO;
}

static int ft_sc_cmd(u8 cmd, const u8 *payload, size_t plen,
		     u8 *reply, size_t max_data, unsigned int delay_ms)
{
	u8 frame[32];
	u8 raw[64];
	const u8 *data;
	size_t data_len;
	size_t rx_len = max_data + FT_FRAME_OVERHEAD;
	u8 status;
	int attempt, poll, n, ret;

	if (rx_len > sizeof(raw))
		return -E2BIG;
	n = ft_build_frame(frame, sizeof(frame), cmd, payload, plen);
	if (n < 0)
		return n;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = ft_spi_write(frame, n);
		if (ret)
			return ret;
		if (delay_ms)
			fsleep(delay_ms * USEC_PER_MSEC);
		for (poll = 0; poll < 3; poll++) {
			ret = ft_spi_read(raw, rx_len);
			if (ret)
				return ret;
			if (!ft_parse_frame(raw, rx_len, &status, &data, &data_len)) {
				if (status != FT_STATUS_OK || data_len > max_data)
					return -EPROTO;
				if (data_len && reply)
					memcpy(reply, data, data_len);
				return data_len;
			}
			usleep_range(10000, 11000);
		}
		if (attempt < 2) {
			ret = ft_set_spi_mode1();
			if (ret)
				return ret;
			ret = ft_wake_mcu(2);
			if (ret && fp_io_failed)
				return ret;
		}
	}
	return -EPROTO;
}

static int ft_clear_finger_status(void)
{
	static const u8 req[] = { FT_INFO_CLEAR_STATUS, 0x01 };
	u8 reply[1];
	int ret;

	ret = ft_sc_cmd(FT_CMD_READ_INFO, req, sizeof(req), reply, sizeof(reply), 1);
	return ret < 0 ? ret : 0;
}

static int ft_probe(void)
{
	int ret;

	ret = ft_set_spi_mode1();
	if (ret)
		return ret;
	return ft_wake_mcu(FT_WAKE_RETRIES);
}

static int ft_init(void)
{
	int ret;

	ret = ft_probe();
	if (ret)
		return ret;
	ret = ft_clear_finger_status();
	if (ret)
		return ret;
	ft.ready = true;
	return 0;
}

static int ft_wake(void)
{
	int ret;

	ret = ft_probe();
	if (ret)
		return ret;
	if (ft.ready)
		ret = ft_clear_finger_status();
	return ret;
}

static int ft_finger_status(u8 *status)
{
	static const u8 req[] = { FT_INFO_FINGER_READY, 0x01 };
	u8 reply[1];
	int ret;

	if (!ft.ready)
		return -ENODEV;
	ret = ft_sc_cmd(FT_CMD_READ_INFO, req, sizeof(req), reply, sizeof(reply), 1);
	if (ret < 0)
		return ret;
	*status = (ret >= 1 && (reply[0] & 0x01)) ? 1 : 0;
	return 0;
}

static int ft_capture(void)
{
	static const u8 sram_req[] = {
		0x34, 0x00,
		(FT_IMG_BYTES >> 8) & 0xff, FT_IMG_BYTES & 0xff,
	};
	u8 frame[16];
	const u8 *raw, *data;
	size_t data_len;
	u8 status;
	int attempt, n, ret;

	if (!ft.ready)
		return -ENODEV;

	n = ft_build_frame(frame, sizeof(frame), FT_CMD_READ_SRAM,
			   sram_req, sizeof(sram_req));
	if (n < 0)
		return n;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = ft_spi_write(frame, n);
		if (ret)
			return ret;
		msleep(20);
		/* Read the 15685-byte framed SRAM response directly into fp_rsp. */
		ret = ft_ta_call(FT_TA_CMD_SPI_READ, NULL, 0, NULL,
				 FT_IMG_FRAME_LEN);
		if (ret)
			return ret;
		raw = (const u8 *)fp_rsp + FT_TA_HDR_SIZE;
		ret = ft_parse_frame(raw, FT_IMG_FRAME_LEN, &status,
				     &data, &data_len);
		if (!ret && status == FT_STATUS_OK && data_len == FT_IMG_BYTES) {
			ret = ft_decrypt_image(data, data_len, fp_pixels);
			if (ret)
				return ret;
			/* Re-arm the MCU for the next finger capture. */
			ret = ft_clear_finger_status();
			return fp_io_failed ? ret : 0;
		}
		if (attempt < 2) {
			ret = ft_wake_mcu(2);
			if (ret && fp_io_failed)
				return ret;
		}
	}

	pr_err("fpcmd: focaltech SRAM image read failed\n");
	return -EPROTO;
}

static int fp_copy_capture(void __user *argp)
{
	struct gaokun3_fpcmd_capture capture;
	size_t expected_bytes;
	void __user *pixels;
	int ret;

	expected_bytes = fp_sensor == GAOKUN3_FPCMD_SENSOR_FOCALTECH ?
			 FT_IMG_BYTES : GDX_IMG_PIXELS * sizeof(u16);

	if (copy_from_user(&capture, argp, sizeof(capture)))
		return -EFAULT;
	if (capture.reserved || capture.image_bytes != expected_bytes ||
	    !capture.user_ptr)
		return -EINVAL;
	pixels = u64_to_user_ptr(capture.user_ptr);
	if (!access_ok(pixels, expected_bytes))
		return -EFAULT;

	ret = fp_sensor == GAOKUN3_FPCMD_SENSOR_FOCALTECH ?
	      ft_capture() : gdx_capture();
	if (!ret && copy_to_user(pixels, fp_pixels, expected_bytes))
		ret = -EFAULT;
	memzero_explicit(fp_pixels, sizeof(fp_pixels));
	return ret;
}

static long fp_ioctl(struct file *file, unsigned int command, unsigned long argument)
{
	void __user *argp = (void __user *)argument;
	u32 sensor;
	u8 status;
	int ret;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;

	guard(mutex)(&fp_lock);
	if (fp_quarantined)
		return -EIO;

	if (command == GAOKUN3_FPCMD_IOC_GET_SENSOR)
		return put_user(fp_sensor, (u32 __user *)argp);
	if (command == GAOKUN3_FPCMD_IOC_SET_SENSOR) {
		if (gdx.ready || ft.ready)
			return -EBUSY;
		if (get_user(sensor, (u32 __user *)argp))
			return -EFAULT;
		if (sensor != GAOKUN3_FPCMD_SENSOR_GOODIX &&
		    sensor != GAOKUN3_FPCMD_SENSOR_FOCALTECH)
			return -EINVAL;
		fp_sensor = sensor;
		return 0;
	}
	if (command == GAOKUN3_FPCMD_IOC_LOAD)
		return fp_load();
	if (command == GAOKUN3_FPCMD_IOC_UNLOAD)
		return fp_unload();

	switch (command) {
	case GAOKUN3_FPCMD_IOC_INIT:
	case GAOKUN3_FPCMD_IOC_PROBE:
	case GAOKUN3_FPCMD_IOC_WAKE:
	case GAOKUN3_FPCMD_IOC_CAPTURE:
	case GAOKUN3_FPCMD_IOC_GET_FINGER_STATUS:
		if (!fp_loaded)
			return -ENODEV;
		if (fp_io_failed)
			return -ESHUTDOWN;
		break;
	default:
		return -ENOTTY;
	}

	switch (command) {
	case GAOKUN3_FPCMD_IOC_INIT:
		if (fp_sensor == GAOKUN3_FPCMD_SENSOR_FOCALTECH)
			ret = ft.ready ? -EBUSY : ft_init();
		else
			ret = gdx.ready ? -EBUSY : gdx_init();
		break;
	case GAOKUN3_FPCMD_IOC_PROBE:
		ret = fp_sensor == GAOKUN3_FPCMD_SENSOR_FOCALTECH ?
		      ft_probe() : gdx_probe();
		break;
	case GAOKUN3_FPCMD_IOC_WAKE:
		ret = fp_sensor == GAOKUN3_FPCMD_SENSOR_FOCALTECH ?
		      ft_wake() : gdx_nop();
		break;
	case GAOKUN3_FPCMD_IOC_CAPTURE:
		ret = fp_copy_capture(argp);
		break;
	case GAOKUN3_FPCMD_IOC_GET_FINGER_STATUS:
		ret = fp_sensor == GAOKUN3_FPCMD_SENSOR_FOCALTECH ?
		      ft_finger_status(&status) : gdx_finger_status(&status);
		if (!ret && put_user(status, (u8 __user *)argp))
			ret = -EFAULT;
		break;
	default:
		return -ENOTTY;
	}
	memzero_explicit(fp_req, FP_IO_SZ);
	memzero_explicit(fp_rsp, FP_IO_SZ);
	return ret;
}

static int fp_open(struct inode *inode, struct file *file)
{
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;

	guard(mutex)(&fp_lock);
	if (fp_quarantined)
		return -EIO;
	if (fp_opened)
		return -EBUSY;

	fp_opened = true;
	return 0;
}

static int fp_release(struct inode *inode, struct file *file)
{
	guard(mutex)(&fp_lock);
	fp_unload();
	fp_sensor = GAOKUN3_FPCMD_SENSOR_GOODIX;
	fp_opened = false;
	return 0;
}

static const struct file_operations fp_fops = {
	.owner		= THIS_MODULE,
	.open		= fp_open,
	.release	= fp_release,
	.unlocked_ioctl	= fp_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

static struct miscdevice fp_miscdev = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= GAOKUN3_FP_DEVICE,
	.fops	= &fp_fops,
	.mode	= 0600,
};

static int fp_probe(struct platform_device *pdev)
{
	if (!of_machine_is_compatible("huawei,gaokun3"))
		return -ENODEV;

	fp_miscdev.parent = &pdev->dev;
	return misc_register(&fp_miscdev);
}

static void fp_remove(struct platform_device *pdev)
{
	misc_deregister(&fp_miscdev);
}

static struct platform_driver fp_driver = {
	.probe	= fp_probe,
	.remove	= fp_remove,
	.driver	= {
		.name			= GAOKUN3_FP_DEVICE,
		.suppress_bind_attrs	= true,
	},
};
module_platform_driver(fp_driver);

MODULE_ALIAS("platform:" GAOKUN3_FP_DEVICE);
MODULE_FIRMWARE(FP_TA_FIRMWARE);
MODULE_FIRMWARE(FP_GOODIX_CFG);
MODULE_DESCRIPTION("Gaokun3 Goodix/FocalTech fingerprint QSEE transport");
MODULE_LICENSE("GPL");
