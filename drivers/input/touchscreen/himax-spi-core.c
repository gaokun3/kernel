// SPDX-License-Identifier: GPL-2.0
/*
 * Himax SPI Driver
 * based on Himax hx83102j
 *
 * Copyright (C) 2019,2024 Himax Corporation.
 * Copyright (C) 2026 Pengyu Luo <mitltlatltl@gmail.com>
 */

/* TODO: DT parse: vdd_dig & avdd_analog */

#include<linux/dev_printk.h>

#include <linux/delay.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/limits.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/unaligned.h>

static bool disable_pressure = true;
module_param(disable_pressure, bool, 0444);
MODULE_PARM_DESC(disable_pressure, "Disable ABS_MT_TOUCH_MAJOR and ABS_MT_PRESSURE axes (default: true)");
static bool fast_idle = true;
module_param(fast_idle, bool, 0644);
MODULE_PARM_DESC(fast_idle, "Skip touch solving after 30 seconds of empty frames (default: true)");
#include <linux/spi/spi.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#include "hx-algo.h"

#define HIMAX_BUS_RETRY					3
/* SPI bus read header length */
#define HIMAX_BUS_R_HLEN				3U
/* SPI bus write header length */
#define HIMAX_BUS_W_HLEN				2U
/* TP SRAM address size and data size */
#define HIMAX_REG_SZ					4U
#define HIMAX_MAX_RX					60U
#define HIMAX_MAX_TX					40U
#define HIMAX_HX83121A_SAFE_MODE_PASSWORD		0x9527
/* FIXME: this is for hx83120j, ~4928 for hx83121a 40 * 60 * 2 + 128 */
#define HIMAX_HX83121A_STACK_SIZE			128U
#define HIMAX_HX83121A_FULL_STACK_SZ \
(HIMAX_HX83121A_STACK_SIZE + \
(2 + HIMAX_MAX_RX * HIMAX_MAX_TX + \
HIMAX_MAX_TX + HIMAX_MAX_RX) * 2)

#define HIMAX_FRAME_HEADER				0xa55a
#define HIMAX_FRAME_CHECK_OFFSET			2
#define HIMAX_FRAME_GRID_OFFSET				4
#define HIMAX_FRAME_STATUS_OFFSET			(HIMAX_FRAME_GRID_OFFSET + HX_PIXELS * 2)
#define HIMAX_FRAME_CHECK_SIZE				(HIMAX_FRAME_STATUS_OFFSET + 128 * 2)
#define HIMAX_STATUS_IDLE				0
#define HIMAX_STATUS_FW_RESET				6
#define HIMAX_BAD_FRAME_LIMIT				5
#define HIMAX_CHECK_RECOVERY_LIMIT			3

static_assert(HIMAX_FRAME_CHECK_SIZE <= HIMAX_HX83121A_FULL_STACK_SZ);

/* Clear 4 bytes data */
#define HIMAX_DATA_CLEAR				0x00000000
/* AHB register addresses */
#define HIMAX_AHB_ADDR_BYTE_0				0x00
#define HIMAX_AHB_ADDR_RDATA_BYTE_0			0x08
#define HIMAX_AHB_ADDR_ACCESS_DIRECTION			0x0c
#define HIMAX_AHB_ADDR_INCR4				0x0d
#define HIMAX_AHB_ADDR_CONTI				0x13
#define HIMAX_AHB_ADDR_EVENT_STACK			0x30
#define HIMAX_AHB_ADDR_PSW_LB				0x31

/* AHB register values/commands */
#define HIMAX_AHB_CMD_ACCESS_DIRECTION_READ		0x00
#define HIMAX_AHB_CMD_CONTI				0x31
#define HIMAX_AHB_CMD_INCR4				0x10
#define HIMAX_AHB_CMD_INCR4_ADD_4_BYTE			0x01
#define HIMAX_AHB_CMD_LEAVE_SAFE_MODE			0x0000

/* DSRAM flag addresses */
#define HIMAX_DSRAM_ADDR_2ND_FLASH_RELOAD		0x100072c0
#define HIMAX_DSRAM_ADDR_FLASH_RELOAD			0x10007f00
#define HIMAX_DSRAM_ADDR_SORTING_MODE_EN		0x10007f04
#define HIMAX_DSRAM_ADDR_SET_NFRAME			0x10007294

/* dsram flag data */
#define HIMAX_DSRAM_DATA_FW_RELOAD_DONE			0x000072c0
/* hx83121a-specific register/dsram flags/data */
#define HIMAX_HX83121A_DSRAM_ADDR_RAW_OUT_SEL		0x100072ec
#define HIMAX_HX83121A_FLASH_SIZE			(255 * 1024)

/* hardware register addresses */
#define HIMAX_REG_ADDR_RELOAD_STATUS			0x80050000
#define HIMAX_REG_ADDR_RELOAD_CRC32_RESULT		0x80050018
#define HIMAX_REG_ADDR_RELOAD_ADDR_FROM			0x80050020
#define HIMAX_REG_ADDR_RELOAD_ADDR_CMD_BEAT		0x80050028
#define HIMAX_REG_ADDR_CTRL_FW				0x9000005c
#define HIMAX_REG_ADDR_FW_STATUS			0x900000a8
#define HIMAX_REG_ADDR_ICID				0x900000d0

/* hardware reg data/flags */
#define HIMAX_REG_DATA_FW_STATE_RUNNING			0x05
#define HIMAX_REG_DATA_FW_STATE_SAFE_MODE		0x0c
#define HIMAX_REG_DATA_FW_RE_INIT			0x00
#define HIMAX_REG_DATA_FW_GO_SAFEMODE			0xa5
#define HIMAX_REG_DATA_FW_IN_SAFEMODE			0x87
#define HIMAX_REG_DATA_RELOAD_DONE			0x01
#define HIMAX_REG_DATA_RELOAD_PASSWORD			0x99

/* SPI CS setup time */
#define HIMAX_SPI_CS_SETUP_TIME				300
#define HIMAX_PANEL_REINIT_RETRIES			3
#define HIMAX_PANEL_REINIT_DELAY_MS			50
/* Let the panel and display pipeline settle before TDDI touch recovery. */
#define HIMAX_PANEL_ENABLE_SETTLE_MS			300
/* The controller normally delivers 120 frames per second. */
#define HIMAX_FAST_IDLE_ENTER_FRAMES			(30U * 120U)
#define HIMAX_FAST_IDLE_PROBE_FRAMES			120U
#define HIMAX_FAST_IDLE_WAKE_MAX			200
#define HIMAX_RAW_BASELINE				0x7ffe
/* HIMAX SPI function select, 1st byte of any SPI command sequence */
#define HIMAX_SPI_FUNCTION_READ				0xf3
#define HIMAX_SPI_FUNCTION_WRITE			0xf2
/* TODO: f4 for huawei? */

union himax_dword_data {
	u32 dword;
	u16 word[2];
	u8 byte[4];
};

struct himax_ts_data {
	u8 *xfer_buf;
	u8 *event_buf;
	u32 spi_xfer_max_sz;
	u32 xfer_buf_sz;
	u32 event_buf_sz;
	/* lock for irq_save */
	spinlock_t irq_lock;
	struct mutex op_lock;
	bool irq_enabled;
	bool panel_prepared;
	bool panel_enabled;
	bool shutting_down;
	bool awaiting_empty_frame;
	bool gaokun3;
	bool frame_checks;
	bool frame_format_seen;
	bool firmware_idle;
	u8 bad_frames;
	u8 checksum_recoveries;
	u8 restart_recoveries;
	u32 frames_read_err;
	u32 frames_bad;
	u32 fw_resets;
	u32 recoveries;
	u32 firmware_idle_frames;
	u16 empty_frames;
	u64 fast_idle_skipped;
	u64 fast_idle_wakeups;
	u64 fast_idle_probes;
	struct gpio_desc *gpiod_rst;
	struct device *dev;
	struct spi_device *spi;
	struct input_dev *input_dev;
	struct touchscreen_properties props;
	struct drm_panel_follower panel_follower;
	struct delayed_work panel_reinit_work;
	struct hx_algo *algo;
};

static void himax_report_tracked_state(struct himax_ts_data *ts, bool report_on);
static int himax_disable_fw_reload(struct himax_ts_data *ts);
static int himax_mcu_power_on_init(struct himax_ts_data *ts);
static int himax_mcu_check_crc(struct himax_ts_data *ts, u32 start_addr,
			       int reload_length, u32 *crc_result);

/*
 * 1st byte is the spi function select, 2nd byte is the command belong to the
 * spi function and 3rd byte is the dummy byte for IC to process the command.
 */
static int himax_spi_read(struct himax_ts_data *ts, u8 cmd, u8 *buf, u32 len)
{
	int ret = -EIO;
	int retry_cnt;
	struct spi_message msg;

	struct spi_transfer xfer = {
		.len = HIMAX_BUS_R_HLEN + len,
		.tx_buf = ts->xfer_buf,
		.rx_buf = ts->xfer_buf,
		.cs_change = 0,
	};

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);

	for (retry_cnt = 0; retry_cnt < HIMAX_BUS_RETRY; retry_cnt++) {
		/*
		 * TX and RX intentionally share xfer_buf, so every transfer
		 * overwrites the command header.  Rebuild it before retrying.
		 */
		memset(ts->xfer_buf, 0, HIMAX_BUS_R_HLEN + len);
		ts->xfer_buf[0] = HIMAX_SPI_FUNCTION_READ;
		ts->xfer_buf[1] = cmd;
		ts->xfer_buf[2] = 0x00;

		ret = spi_sync(ts->spi, &msg);
		if (ret < 0)
			dev_err(&ts->spi->dev,
				"spi transfer error, %d, retry: %d\n",
				ret, retry_cnt);
		else
			break;
	}

	if (ret < 0)
		return ret;

	/* Destination may alias xfer_buf when caller reuses driver buffers. */
	memmove(buf, ts->xfer_buf + HIMAX_BUS_R_HLEN, len);
	return 0;
}

/*
 * 1st byte is the spi function select and 2nd byte is the command belong to the
 * spi function. Else is the data to write.
 */
static int himax_spi_write(struct himax_ts_data *ts, u8 *tx_buf, u32 len)
{
	int ret;
	struct spi_message msg;
	struct spi_transfer xfer = {
		.tx_buf = tx_buf,
		.len = len,
		.cs_change = 0,
	};

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);

	ret = spi_sync(ts->spi, &msg);
	if (ret < 0) {
		dev_err(&ts->spi->dev, "spi transfer error, %d", ret);
		return ret;
	}

	return 0;
}

/* TODO: merge into spi_write, fix len (=len(data)) */
static int himax_write(struct himax_ts_data *ts, u8 cmd, u8 *addr, const u8 *data, u32 len)
{
	/** @len: len(data) + len(addr) */
	u8 *ptr = ts->xfer_buf;

	memset(ts->xfer_buf, 0, len + HIMAX_BUS_W_HLEN);
	ts->xfer_buf[0] = HIMAX_SPI_FUNCTION_WRITE;
	ts->xfer_buf[1] = cmd;
	ptr += HIMAX_BUS_W_HLEN;
	len += HIMAX_BUS_W_HLEN;

	if (addr) {
		memcpy(ptr, addr, 4);
		ptr += 4;
	}

	if (data)
		memcpy(ptr, data, len - (ptr - ts->xfer_buf));

	return himax_spi_write(ts, ts->xfer_buf, len);
}

/**
 * himax_mcu_set_burst_mode() - Set burst mode for MCU
 * @ts: Himax touch screen data
 * @auto_add_4_byte: Enable auto add 4 byte mode
 *
 * Set burst mode for MCU, which is used for read/write data from/to MCU.
 * HIMAX_AHB_ADDR_CONTI config the IC to take data continuously,
 * HIMAX_AHB_ADDR_INCR4 config the IC to auto increment the address by 4 byte when
 * each 4 bytes read/write.
 *
 * Return: 0 on success, negative error code on failure
 */
static int himax_mcu_set_burst_mode(struct himax_ts_data *ts, bool auto_add_4_byte)
{
	int ret;
	u8 tmp;

	tmp = HIMAX_AHB_CMD_CONTI;
	ret = himax_write(ts, HIMAX_AHB_ADDR_CONTI, NULL, &tmp, 1);
	if (ret < 0) {
		dev_err(ts->dev, "%s: write ahb_addr_conti failed\n", __func__);
		return ret;
	}

	tmp = HIMAX_AHB_CMD_INCR4;
	if (auto_add_4_byte)
		tmp |= HIMAX_AHB_CMD_INCR4_ADD_4_BYTE;

	ret = himax_write(ts, HIMAX_AHB_ADDR_INCR4, NULL, &tmp, 1);
	if (ret < 0)
		dev_err(ts->dev, "%s: write ahb_addr_incr4 failed\n", __func__);

	return ret;
}

/*
 * Read data from himax internal registers and SRAM
 *
 * We write the (SRAM)address to AHB register to tell where to read. Then set
 * the access direction to read, and read the data from AHB register.
 */
static int himax_mcu_register_read(struct himax_ts_data *ts, u32 addr, u8 *buf, u32 len)
{
	int ret;
	u8 direction_switch = HIMAX_AHB_CMD_ACCESS_DIRECTION_READ;
	union himax_dword_data target_addr;

	ret = himax_mcu_set_burst_mode(ts, len > HIMAX_REG_SZ);
	if (ret)
		return ret;

	target_addr.dword = cpu_to_le32(addr);
	ret = himax_write(ts, HIMAX_AHB_ADDR_BYTE_0, target_addr.byte, NULL, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: write ahb_addr_byte_0 failed\n", __func__);
		return ret;
	}

	ret = himax_write(ts, HIMAX_AHB_ADDR_ACCESS_DIRECTION, NULL,
				  &direction_switch, 1);
	if (ret < 0) {
		dev_err(ts->dev, "%s: write ahb_addr_access_direction failed\n", __func__);
		return ret;
	}

	ret = himax_spi_read(ts, HIMAX_AHB_ADDR_RDATA_BYTE_0, buf, len);
	if (ret < 0) {
		dev_err(ts->dev, "%s: read ahb_addr_rdata_byte_0 failed\n", __func__);
		return ret;
	}

	return himax_mcu_set_burst_mode(ts, !(len > HIMAX_REG_SZ));
}

/* Write the internal (SRAM)address and data to AHB register */
static int himax_mcu_register_write(struct himax_ts_data *ts, u32 addr, const u8 *buf, u32 len)
{
	int ret;
	int restore_ret;

	union himax_dword_data target_addr;

	ret = himax_mcu_set_burst_mode(ts, len > HIMAX_REG_SZ);
	if (ret)
		return ret;

	target_addr.dword = cpu_to_le32(addr);
	ret = himax_write(ts, HIMAX_AHB_ADDR_BYTE_0,
				target_addr.byte, buf, len + HIMAX_REG_SZ);
	if (ret < 0)
		dev_err(ts->dev, "%s: write ahb_addr_byte_0 failed\n", __func__);

	restore_ret = himax_mcu_set_burst_mode(ts, !(len > HIMAX_REG_SZ));
	return ret ? ret : restore_ret;
}

/*
 * Wakeup IC bus interface. The IC may enter sleep mode and need to wakeup
 * before any operation.
 */
static int himax_mcu_interface_on(struct himax_ts_data *ts)
{
	int ret;
	u8 buf[HIMAX_REG_SZ];
	u8 buf2[HIMAX_REG_SZ];
	u32 retry_cnt;
	const u32 burst_retry_limit = 10;

	/* Read a dummy register to wake up BUS. */
	ret = himax_spi_read(ts, HIMAX_AHB_ADDR_RDATA_BYTE_0, buf, 4);
	if (ret < 0)
		goto err;

	for (retry_cnt = 0; retry_cnt < burst_retry_limit; retry_cnt++) {
		ret = himax_mcu_set_burst_mode(ts, false);
		if (ret < 0)
			goto err;

		/* Check cmd */
		ret = himax_spi_read(ts, HIMAX_AHB_ADDR_CONTI, buf, 1);
		if (ret < 0)
			goto err;

		ret = himax_spi_read(ts, HIMAX_AHB_ADDR_INCR4, buf2, 1);
		if (ret < 0)
			goto err;

		if (buf[0] == HIMAX_AHB_CMD_CONTI && buf2[0] == HIMAX_AHB_CMD_INCR4)
			return 0;

		usleep_range(1000, 1100);
	}

err:
	dev_err(ts->dev, "%s: failed!\n", __func__);

	return -EIO;
}

static void himax_pin_reset(struct himax_ts_data *ts)
{
	/* TODO: reduce to 10ms, 20ms? */
	gpiod_set_value_cansleep(ts->gpiod_rst, 1);
	usleep_range(20000, 20100);
	gpiod_set_value_cansleep(ts->gpiod_rst, 0);
	usleep_range(50000, 50100);
}

static void himax_int_enable(struct himax_ts_data *ts, bool enable)
{
	unsigned long flags;

	spin_lock_irqsave(&ts->irq_lock, flags);
	if (enable && ts->irq_enabled == false)
		enable_irq(ts->spi->irq);
	else if (!enable && ts->irq_enabled == true)
		disable_irq_nosync(ts->spi->irq);
	ts->irq_enabled = enable;
	spin_unlock_irqrestore(&ts->irq_lock, flags);
}

static void himax_quiesce_irq(struct himax_ts_data *ts)
{
	himax_int_enable(ts, false);
	synchronize_irq(ts->spi->irq);
}

static void himax_lock(struct himax_ts_data *ts)
{
	himax_quiesce_irq(ts);
	mutex_lock(&ts->op_lock);
}

static void himax_unlock(struct himax_ts_data *ts)
{
	mutex_unlock(&ts->op_lock);
}

/**
 * sense_off: stop MCU
 * 1. request FW to stop
 * 2. enter safe mode (and reset TCON for some ICs).
 *
 * @check_en: confirm if the FW is stopped
 */
static int himax_sense_off(struct himax_ts_data *ts, bool check_en)
{
	int ret;
	u32 retry_cnt;
	const u32 stop_fw_retry_limit = 35;
	const u32 enter_safe_mode_retry_limit = 5;
	const union himax_dword_data safe_mode = {
		.dword = cpu_to_le32(HIMAX_REG_DATA_FW_GO_SAFEMODE)
	};
	union himax_dword_data data;

	dev_info(ts->dev, "%s: check %s\n", __func__, check_en ? "True" : "False");
	if (!check_en)
		goto without_check;

	for (retry_cnt = 0; retry_cnt < stop_fw_retry_limit; retry_cnt++) {
		if (retry_cnt == 0 ||
		    (data.byte[0] != HIMAX_REG_DATA_FW_GO_SAFEMODE &&
		    data.byte[0] != HIMAX_REG_DATA_FW_RE_INIT &&
		    data.byte[0] != HIMAX_REG_DATA_FW_IN_SAFEMODE)) {
			ret = himax_mcu_register_write(ts, HIMAX_REG_ADDR_CTRL_FW,
						       safe_mode.byte, 4);
			if (ret < 0) {
				dev_err(ts->dev, "%s: stop FW failed\n", __func__);
				return ret;
			}
		}
		usleep_range(10000, 11000);

		ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_FW_STATUS, data.byte, 4);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read central state failed\n", __func__);
			return ret;
		}
		if (data.byte[0] != HIMAX_REG_DATA_FW_STATE_RUNNING) {
			dev_info(ts->dev, "%s: Do not need wait FW, Status = 0x%02X!\n", __func__,
			  data.byte[0]);
			break;
		}

		ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_CTRL_FW, data.byte, 4);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read ctrl FW failed\n", __func__);
			return ret;
		}
		if (data.byte[0] == HIMAX_REG_DATA_FW_IN_SAFEMODE)
			break;
	}

	if (data.byte[0] != HIMAX_REG_DATA_FW_IN_SAFEMODE)
		dev_warn(ts->dev, "%s: Failed to stop FW!\n", __func__);

without_check:
	for (retry_cnt = 0; retry_cnt < enter_safe_mode_retry_limit; retry_cnt++) {
		/* set Enter safe mode : 0x31 ==> 0x9527 */
		data.word[0] = cpu_to_le16(HIMAX_HX83121A_SAFE_MODE_PASSWORD);
		ret = himax_write(ts, HIMAX_AHB_ADDR_PSW_LB, NULL, data.byte, 2);
		if (ret < 0) {
			dev_err(ts->dev, "%s: enter safe mode failed\n", __func__);
			return ret;
		}

		/* Check enter_save_mode */
		ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_FW_STATUS, data.byte, 4);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read central state failed\n", __func__);
			return ret;
		}

		if (data.byte[0] == HIMAX_REG_DATA_FW_STATE_SAFE_MODE) {
			dev_info(ts->dev, "%s: Safe mode entered\n", __func__);
			return 0;
		}

		usleep_range(10000, 10100); // TODO: 5ms for HX83121?
		himax_pin_reset(ts);
	}
	dev_err(ts->dev, "%s: failed!\n", __func__);

	return -EIO;
}

static int hx83102j_sense_off(struct himax_ts_data *ts, bool check_en)
{
	return himax_sense_off(ts, check_en);
}

/**
 * @sw_reset: true for software reset, false for hardware reset
 *     true: write IC to leave safe mode
 *     false: pin reset
 *
 * make MCU restart running the FW
 */
static int himax_sense_on(struct himax_ts_data *ts, bool sw_reset)
{
	int ret;
	const union himax_dword_data re_init = {
		.dword = cpu_to_le32(HIMAX_REG_DATA_FW_RE_INIT)
	};
	union himax_dword_data data;

	ret = himax_mcu_interface_on(ts);
	if (ret < 0)
		return ret;

	ret = himax_mcu_register_write(ts, HIMAX_REG_ADDR_CTRL_FW, re_init.byte, 4);
	if (ret < 0)
		return ret;
	usleep_range(10000, 11000);
	if (!sw_reset) {
		himax_pin_reset(ts);
	} else {
		data.word[0] = cpu_to_le16(HIMAX_AHB_CMD_LEAVE_SAFE_MODE);
		ret = himax_write(ts, HIMAX_AHB_ADDR_PSW_LB, NULL, data.byte, 2);
		if (ret < 0)
			return ret;
	}
	/* TODO: more operations for other himax ICs */

	return 0;
}

static int hx83121a_chip_detect(struct himax_ts_data *ts)
{
	int ret;
	u32 retry_cnt;
	const u32 read_icid_retry_limit = 5;
	union himax_dword_data data;

	himax_pin_reset(ts);

	ret = himax_mcu_interface_on(ts);
	if (ret < 0) {
		dev_err(ts->dev, "%s: read ahb_addr_conti failed\n", __func__);
		return ret;
	}

	ret = hx83102j_sense_off(ts, false);
	if (ret)
		return ret;

	for (retry_cnt = 0; retry_cnt < read_icid_retry_limit; retry_cnt++) {
		ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_ICID, data.byte, 4);
		if (ret) {
			dev_err(ts->dev, "%s: Read IC ID Fail\n", __func__);
			return ret;
		}

		/*
		 * For suffix > F, it should be (data.byte[1] & 0xF) + 'A'; // or 'a'
		 * e.g. hx83102j: 0x83102900
		 */
		data.dword = le32_to_cpu(data.dword) >> 8;
		dev_info(ts->dev, "Detected IC HX%06X\n", data.dword);

		if (data.dword == 0x83121a)
			return 0;
	}
	return -ENODEV;
}

/* -------------------------------------------------------------------------- */
/* input 子系统 */
static int himax_input_dev_config(struct himax_ts_data *ts)
{
	struct input_dev *input_dev;
	int ret;

	input_dev = devm_input_allocate_device(ts->dev);
	if (!input_dev)
		return -ENOMEM;

	ts->input_dev = input_dev;
	input_set_drvdata(input_dev, ts);

	input_dev->name = "Himax Capacitive TouchScreen";
	input_dev->phys = "input/ts";
	input_dev->id.bustype = BUS_SPI;

	/* Standard capacitive touchscreen fuzz (8) to absorb static finger deformation
	 * during clicks, preventing libinput from treating 10px drifts as swipes. */
	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_X,
			     0, SZ_64K - 1, 8, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_Y,
			     0, SZ_64K - 1, 8, 0);
	// TODO: 根据触点附近数据集建模得到
	if (!disable_pressure) {
		input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
		input_set_abs_params(ts->input_dev, ABS_MT_PRESSURE, 0, 4095, 0, 0);
		dev_info(ts->dev, "pressure/touch_major axes enabled\n");
	} else {
		dev_info(ts->dev, "pressure/touch_major axes disabled by module parameter\n");
	}
	touchscreen_parse_properties(ts->input_dev, true, &ts->props);

	ret = input_mt_init_slots(ts->input_dev, HIMAX_MAX_TOUCH,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input_dev);
	if (ret)
		return ret;

	return 0;
}

static void himax_release_all_touches(struct himax_ts_data *ts)
{
	ts->empty_frames = 0;

	if (ts->algo) {
		memset(ts->algo->tracks, 0, sizeof(ts->algo->tracks));
		ts->algo->touch_start_frames = 0;
		ts->algo->touch_active = false;
		ts->algo->iir_initialized = false;
	}

	if (ts->input_dev)
		himax_report_tracked_state(ts, false);
}

static int himax_hw_reinit(struct himax_ts_data *ts, bool check_crc)
{
	u32 crc_hw;
	int ret;

	ts->awaiting_empty_frame = true;
	ts->bad_frames = 0;
	ts->firmware_idle = false;
	himax_release_all_touches(ts);

	ret = hx83121a_chip_detect(ts);
	if (ret) {
		dev_err(ts->dev, "%s: IC detect failed\n", __func__);
		goto out_enable_irq;
	}

	if (check_crc) {
		ret = himax_mcu_check_crc(ts, 0, HIMAX_HX83121A_FLASH_SIZE, &crc_hw);
		if (ret || crc_hw) {
			if (!ret && crc_hw)
				ret = -EINVAL;
			dev_err(ts->dev, "hw crc failed, fw broken, fix it on windows\n");
			goto out_enable_irq;
		}
	}

	ret = himax_disable_fw_reload(ts);
	if (ret < 0) {
		dev_err(ts->dev, "%s: disable FW reload fail\n", __func__);
		goto out_enable_irq;
	}

	ret = himax_mcu_power_on_init(ts);
	if (ret < 0)
		dev_err(ts->dev, "%s: power-on init failed\n", __func__);

out_enable_irq:
	if (!ret)
		himax_int_enable(ts, true);
	return ret;
}

static int himax_hw_reinit_retry(struct himax_ts_data *ts, bool check_crc,
				 int retries, unsigned int delay_ms,
				 const char *reason)
{
	int ret;
	int attempt;

	for (attempt = 1; attempt <= retries; attempt++) {
		ret = himax_hw_reinit(ts, check_crc);
		if (!ret)
			return 0;

		if (attempt < retries) {
			dev_warn(ts->dev,
				 "%s reinit attempt %d/%d failed, retrying in %u ms\n",
				 reason, attempt, retries, delay_ms);
			msleep(delay_ms);
		}
	}

	dev_err(ts->dev, "%s reinit failed after %d attempts\n", reason, retries);
	return ret;
}

static void himax_power_down(struct himax_ts_data *ts)
{
	ts->awaiting_empty_frame = true;
	ts->firmware_idle = false;
	himax_release_all_touches(ts);
	gpiod_set_value_cansleep(ts->gpiod_rst, 1);
}

static int himax_panel_prepared(struct drm_panel_follower *follower)
{
	struct himax_ts_data *ts = container_of(follower, struct himax_ts_data,
						panel_follower);

	himax_lock(ts);
	if (ts->shutting_down) {
		himax_unlock(ts);
		return 0;
	}

	ts->panel_prepared = true;
	himax_unlock(ts);

	return 0;
}

static void himax_panel_reinit_work(struct work_struct *work)
{
	struct himax_ts_data *ts = container_of(to_delayed_work(work),
						struct himax_ts_data,
						panel_reinit_work);
	int ret;

	himax_lock(ts);
	if (ts->shutting_down || !ts->panel_prepared || !ts->panel_enabled) {
		himax_unlock(ts);
		return;
	}

	ret = himax_hw_reinit_retry(ts, false,
				    HIMAX_PANEL_REINIT_RETRIES,
				    HIMAX_PANEL_REINIT_DELAY_MS,
				    "panel");
	if (ret)
		himax_power_down(ts);
	himax_unlock(ts);
}

static int himax_panel_enabled(struct drm_panel_follower *follower)
{
	struct himax_ts_data *ts = container_of(follower, struct himax_ts_data,
						panel_follower);

	himax_lock(ts);
	if (ts->shutting_down) {
		himax_unlock(ts);
		return 0;
	}

	ts->panel_enabled = true;
	mod_delayed_work(system_wq, &ts->panel_reinit_work,
			 msecs_to_jiffies(HIMAX_PANEL_ENABLE_SETTLE_MS));
	himax_unlock(ts);
	return 0;
}

static void himax_panel_going_off(struct himax_ts_data *ts)
{
	mutex_lock(&ts->op_lock);
	ts->panel_enabled = false;
	mutex_unlock(&ts->op_lock);
	cancel_delayed_work_sync(&ts->panel_reinit_work);
}

static int himax_panel_disabling(struct drm_panel_follower *follower)
{
	struct himax_ts_data *ts = container_of(follower, struct himax_ts_data,
						panel_follower);

	himax_panel_going_off(ts);

	himax_lock(ts);
	if (ts->panel_prepared)
		himax_power_down(ts);
	himax_unlock(ts);

	return 0;
}

static int himax_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct himax_ts_data *ts = container_of(follower, struct himax_ts_data,
						panel_follower);

	himax_panel_going_off(ts);

	himax_lock(ts);
	ts->panel_prepared = false;
	himax_power_down(ts);
	himax_unlock(ts);

	return 0;
}

static ssize_t inplace_reset_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct himax_ts_data *ts = dev_get_drvdata(dev);
	bool do_reset;
	int ret;

	ret = kstrtobool(buf, &do_reset);
	if (ret)
		return ret;

	if (!do_reset)
		return count;

	cancel_delayed_work_sync(&ts->panel_reinit_work);

	himax_lock(ts);
	if (ts->shutting_down) {
		ret = -ENODEV;
		goto out_unlock;
	}

	if (!ts->panel_prepared || !ts->panel_enabled) {
		ret = -EHOSTDOWN;
		goto out_unlock;
	}

	ret = himax_hw_reinit_retry(ts, false,
				    HIMAX_PANEL_REINIT_RETRIES,
				    HIMAX_PANEL_REINIT_DELAY_MS,
				    "manual");
out_unlock:
	himax_unlock(ts);
	if (ret)
		return ret;

	return count;
}

static DEVICE_ATTR_WO(inplace_reset);

/* ---- sysfs: algo parameter group ---- */

#define HX_ALGO_ATTR_BOOL_RW(_name)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%d\n", ts->algo->_name ? 1 : 0);	\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	bool val;							\
	int ret = kstrtobool(buf, &val);				\
	if (ret)							\
		return ret;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

#define HX_ALGO_ATTR_S16_RW(_name)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%d\n", (int)ts->algo->_name);		\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	s16 val;							\
	int ret = kstrtos16(buf, 0, &val);				\
	if (ret)							\
		return ret;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

#define HX_ALGO_ATTR_U16_RW(_name)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%u\n", (unsigned)ts->algo->_name);	\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	u16 val;							\
	int ret = kstrtou16(buf, 0, &val);				\
	if (ret)							\
		return ret;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

#define HX_ALGO_ATTR_U8_RW(_name)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%u\n", (unsigned)ts->algo->_name);	\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	u8 val;							\
	int ret = kstrtou8(buf, 0, &val);				\
	if (ret)							\
		return ret;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

#define HX_ALGO_ATTR_S32_RW(_name)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%d\n", ts->algo->_name);		\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	s32 val;							\
	int ret = kstrtos32(buf, 0, &val);				\
	if (ret)							\
		return ret;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

/* Preprocessing */
HX_ALGO_ATTR_BOOL_RW(cmf_enabled);
HX_ALGO_ATTR_S16_RW(cmf_exclusion);
HX_ALGO_ATTR_S16_RW(cmf_max_correction);
HX_ALGO_ATTR_BOOL_RW(iir_enabled);
HX_ALGO_ATTR_U16_RW(iir_decay_weight);
HX_ALGO_ATTR_U16_RW(iir_decay_step);
HX_ALGO_ATTR_S16_RW(iir_noise_floor);
HX_ALGO_ATTR_S16_RW(iir_gate_floor);
HX_ALGO_ATTR_U8_RW(iir_gate_ratio_q8);
/* Detection */
HX_ALGO_ATTR_S16_RW(macro_threshold);
HX_ALGO_ATTR_S16_RW(peak_threshold);
HX_ALGO_ATTR_BOOL_RW(palm_enabled);
HX_ALGO_ATTR_U8_RW(palm_area_threshold);
HX_ALGO_ATTR_S32_RW(palm_signal_threshold);
HX_ALGO_ATTR_S16_RW(palm_density_low);
/* Pressure / touch-major reporting */
HX_ALGO_ATTR_BOOL_RW(pressure_enabled);
/* Edge compensation */
HX_ALGO_ATTR_BOOL_RW(edge_comp_enabled);
HX_ALGO_ATTR_S16_RW(edge_boost_pct);
HX_ALGO_ATTR_S16_RW(edge_push_q8);
HX_ALGO_ATTR_S16_RW(edge_blend_q8);
/* Tracking */
HX_ALGO_ATTR_S32_RW(track_dist2_max);
HX_ALGO_ATTR_U8_RW(track_lost_frames);
HX_ALGO_ATTR_U8_RW(debounce_base);
HX_ALGO_ATTR_BOOL_RW(track_smoothing);
HX_ALGO_ATTR_BOOL_RW(track_active_guard);
HX_ALGO_ATTR_U8_RW(track_start_debounce);
HX_ALGO_ATTR_S32_RW(track_jump_dist2);
HX_ALGO_ATTR_BOOL_RW(track_tap_lock);
HX_ALGO_ATTR_S32_RW(track_tap_floor);

static ssize_t fast_idle_stats_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct himax_ts_data *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf,
			  "enabled=%u empty_frames=%u skipped=%llu wakeups=%llu probes=%llu\n",
			  fast_idle, READ_ONCE(ts->empty_frames),
			  (unsigned long long)READ_ONCE(ts->fast_idle_skipped),
			  (unsigned long long)READ_ONCE(ts->fast_idle_wakeups),
			  (unsigned long long)READ_ONCE(ts->fast_idle_probes));
}
static DEVICE_ATTR_RO(fast_idle_stats);

static ssize_t frame_stats_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct himax_ts_data *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "checksum=%u read_errors=%u bad_frames=%u fw_resets=%u recoveries=%u ic_idle=%u idle_frames=%u\n",
			  READ_ONCE(ts->frame_checks), READ_ONCE(ts->frames_read_err),
			  READ_ONCE(ts->frames_bad), READ_ONCE(ts->fw_resets),
			  READ_ONCE(ts->recoveries), READ_ONCE(ts->firmware_idle),
			  READ_ONCE(ts->firmware_idle_frames));
}
static DEVICE_ATTR_RO(frame_stats);

static struct attribute *hx_algo_attrs[] = {
	&dev_attr_cmf_enabled.attr,
	&dev_attr_cmf_exclusion.attr,
	&dev_attr_cmf_max_correction.attr,
	&dev_attr_iir_enabled.attr,
	&dev_attr_iir_decay_weight.attr,
	&dev_attr_iir_decay_step.attr,
	&dev_attr_iir_noise_floor.attr,
	&dev_attr_iir_gate_floor.attr,
	&dev_attr_iir_gate_ratio_q8.attr,
	&dev_attr_macro_threshold.attr,
	&dev_attr_peak_threshold.attr,
	&dev_attr_palm_enabled.attr,
	&dev_attr_palm_area_threshold.attr,
	&dev_attr_palm_signal_threshold.attr,
	&dev_attr_palm_density_low.attr,
	&dev_attr_pressure_enabled.attr,
	&dev_attr_edge_comp_enabled.attr,
	&dev_attr_edge_boost_pct.attr,
	&dev_attr_edge_push_q8.attr,
	&dev_attr_edge_blend_q8.attr,
	&dev_attr_track_dist2_max.attr,
	&dev_attr_track_lost_frames.attr,
	&dev_attr_debounce_base.attr,
	&dev_attr_track_smoothing.attr,
	&dev_attr_track_active_guard.attr,
	&dev_attr_track_start_debounce.attr,
	&dev_attr_track_jump_dist2.attr,
	&dev_attr_track_tap_lock.attr,
	&dev_attr_track_tap_floor.attr,
	&dev_attr_fast_idle_stats.attr,
	&dev_attr_frame_stats.attr,
	NULL,
};

static const struct attribute_group hx_algo_attr_group = {
	.name = "algo",
	.attrs = hx_algo_attrs,
};

static const struct drm_panel_follower_funcs himax_panel_follower_funcs = {
	.panel_prepared = himax_panel_prepared,
	.panel_unpreparing = himax_panel_unpreparing,
	.panel_enabled = himax_panel_enabled,
	.panel_disabling = himax_panel_disabling,
};

/* -------------------------------------------------------------------------- */
/* 中断处理 */

static int hx83121a_gaokun_read_event_stack(struct himax_ts_data *ts)
{
	u32 i;
	int ret;
	const u32 max_trunk_sz = ts->spi_xfer_max_sz - HIMAX_BUS_R_HLEN;
	u8 *buf = ts->event_buf;

	memset(ts->event_buf, 0x00, ts->event_buf_sz);
	size_t length = HIMAX_HX83121A_FULL_STACK_SZ; /* FIXME: use actual size. */

	for (i = 0; i < length; i += max_trunk_sz) {
		ret = himax_spi_read(ts, HIMAX_AHB_ADDR_EVENT_STACK, buf + i,
				 min(length - i, max_trunk_sz));
		if (ret)
			return ret;
	}

	return 0;
}

static bool himax_frame_checksum_valid(const u8 *frame)
{
	u32 sum = 0;
	unsigned int offset;

	for (offset = HIMAX_FRAME_CHECK_OFFSET; offset < HIMAX_FRAME_CHECK_SIZE; offset += 2)
		sum += get_unaligned_le16(frame + offset);

	return sum && !(sum & 0xffff);
}

static u16 himax_frame_status(const u8 *frame, unsigned int word)
{
	return get_unaligned_le16(frame + HIMAX_FRAME_STATUS_OFFSET + word * 2);
}

static void himax_frame_recover(struct himax_ts_data *ts, const char *why)
{
	ts->bad_frames = 0;
	ts->recoveries++;
	ts->awaiting_empty_frame = true;
	ts->firmware_idle = false;
	dev_warn_ratelimited(ts->dev, "%s, reinitializing touch controller\n", why);
	himax_release_all_touches(ts);
	himax_int_enable(ts, false);
	mod_delayed_work(system_wq, &ts->panel_reinit_work, 0);
}

static bool himax_frame_ready(struct himax_ts_data *ts)
{
	const u8 *frame = ts->event_buf;

	if (ts->gaokun3 &&
	    (get_unaligned_le16(frame) != HIMAX_FRAME_HEADER ||
	     (!ts->frame_checks &&
	      !memchr_inv(frame + HIMAX_FRAME_GRID_OFFSET, 0, HX_PIXELS * 2)))) {
		ts->frames_bad++;
		if (++ts->bad_frames >= HIMAX_BAD_FRAME_LIMIT)
			himax_frame_recover(ts, "invalid or empty event stack");
		return false;
	}

	if (ts->frame_checks && !himax_frame_checksum_valid(frame)) {
		ts->frames_bad++;
		if (++ts->bad_frames >= HIMAX_BAD_FRAME_LIMIT) {
			if (!ts->frame_format_seen &&
			    ts->checksum_recoveries == HIMAX_CHECK_RECOVERY_LIMIT) {
				ts->frame_checks = false;
				ts->bad_frames = 0;
				dev_warn(ts->dev, "unknown event stack checksum format, checking header only\n");
			} else {
				if (!ts->frame_format_seen)
					ts->checksum_recoveries++;
				himax_frame_recover(ts, "invalid event stack checksum");
			}
		}
		return false;
	}

	ts->bad_frames = 0;
	if (!ts->frame_checks)
		return true;

	ts->frame_format_seen = true;
	if (himax_frame_status(frame, HIMAX_STATUS_FW_RESET)) {
		ts->fw_resets++;
		if (ts->restart_recoveries < HIMAX_CHECK_RECOVERY_LIMIT) {
			ts->restart_recoveries++;
			himax_frame_recover(ts, "touch firmware restarted");
		}
		return false;
	}
	ts->restart_recoveries = 0;
	return true;
}

static void himax_track_firmware_idle(struct himax_ts_data *ts)
{
	bool idle = ts->frame_checks &&
		    himax_frame_status(ts->event_buf, HIMAX_STATUS_IDLE) == 1;

	if (ts->firmware_idle && !idle)
		ts->empty_frames = 0;
	if (idle)
		ts->firmware_idle_frames++;
	ts->firmware_idle = idle;
}

static void himax_report_tracked_state(struct himax_ts_data *ts, bool report_on)
{
	int i;

	if (!ts->algo || !ts->input_dev)
		return;

	for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
		struct hx_track *trk = &ts->algo->tracks[i];
		struct input_mt_pos pos;
		bool on = report_on && trk->active && trk->debounce == 0;

		input_mt_slot(ts->input_dev, i);
		input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, on);
		if (!on)
			continue;

		hx_track_report_pos(ts->algo, trk, &pos);
		touchscreen_report_pos(ts->input_dev, &ts->props, pos.x, pos.y, true);
		if (!disable_pressure) {
			if (ts->algo->pressure_enabled) {
				input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR,
						 min_t(s32, int_sqrt(trk->signal_sum >> 4) * 4, 255));
				input_report_abs(ts->input_dev, ABS_MT_PRESSURE,
						 clamp_t(s32, trk->signal_sum >> 2, 0, 4095));
			} else {
				input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, 1);
				input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 4095);
			}
		}
	}

	/*
	 * Also emit single-touch pointer emulation so compositors that still
	 * key parts of their touchscreen handling off ABS_X/ABS_Y or BTN_TOUCH
	 * observe a coherent state across suspend/resume.
	 */
	input_mt_report_pointer_emulation(ts->input_dev, true);
	input_mt_sync_frame(ts->input_dev);
	input_sync(ts->input_dev);
}

static bool himax_tracks_active(const struct hx_algo *algo)
{
	int i;

	for (i = 0; i < HIMAX_MAX_TOUCH; i++)
		if (algo->tracks[i].active)
			return true;

	return false;
}

static bool himax_fast_idle_ready(const struct himax_ts_data *ts)
{
	const struct hx_algo *algo = ts->algo;

	return !ts->awaiting_empty_frame &&
	       !algo->zone_count && !algo->peak_count && !algo->contact_count &&
	       !algo->touch_active && !algo->touch_start_frames &&
	       !himax_tracks_active(algo);
}

static bool himax_fast_idle_raw_activity(const struct hx_algo *algo,
					 const u16 *raw)
{
	s32 threshold = clamp_t(s32, algo->iir_gate_floor, 1,
				HIMAX_FAST_IDLE_WAKE_MAX);
	int i;

	/* Pixel zero is invalid on this panel layout. */
	for (i = 1; i < HX_PIXELS; i++) {
		s32 sample = (s32)le16_to_cpup(raw + i) - HIMAX_RAW_BASELINE;

		if (sample >= threshold)
			return true;
	}

	return false;
}

static irqreturn_t himax_ts_thread(int irq, void *data)
{
	struct himax_ts_data *ts = data;
	u16 *ptr = (u16 *)(ts->event_buf + HIMAX_FRAME_GRID_OFFSET);
	struct hx_algo *algo = ts->algo;
	struct input_mt_pos pos[HIMAX_MAX_TOUCH];
	int cnt;
	int stable_cnt;
	bool fast_idle_full_frame = false;
	bool report_on = true;
	irqreturn_t irq_ret = IRQ_HANDLED;

	mutex_lock(&ts->op_lock);
	if (!algo) {
		irq_ret = IRQ_NONE;
		goto out_unlock;
	}

	if (ts->shutting_down || !ts->panel_prepared || !ts->panel_enabled)
		goto out_unlock;

	if (hx83121a_gaokun_read_event_stack(ts)) {
		dev_err_ratelimited(ts->dev, "failed to read event stack\n");
		ts->frames_read_err++;
		if (++ts->bad_frames >= HIMAX_BAD_FRAME_LIMIT)
			himax_frame_recover(ts, "event stack reads keep failing");
		goto out_unlock;
	}

	if (!himax_frame_ready(ts))
		goto out_unlock;

	himax_track_firmware_idle(ts);

	if (!fast_idle) {
		ts->empty_frames = 0;
	} else if (ts->empty_frames >= HIMAX_FAST_IDLE_ENTER_FRAMES &&
		   himax_fast_idle_ready(ts)) {
		fast_idle_full_frame = true;
		if (ts->empty_frames >= HIMAX_FAST_IDLE_ENTER_FRAMES +
					 HIMAX_FAST_IDLE_PROBE_FRAMES) {
			ts->fast_idle_probes++;
		} else if (himax_fast_idle_raw_activity(algo, ptr)) {
			ts->fast_idle_wakeups++;
		} else {
			ts->empty_frames++;
			ts->fast_idle_skipped++;
			goto out_unlock;
		}
	}

	hx_preprocess_frame(algo, ptr);
	/* dump_frame(algo); */

	hx_detect_macro_zones(algo);
	hx_reject_palms(algo);
	hx_detect_peaks(algo);
	hx_expand_and_resolve(algo, pos, &cnt);

	/*
	 * A reset or panel power cycle breaks the controller-side contact
	 * lifetime.  Do not turn a stale event-stack image into fresh touch
	 * downs: first require one complete frame with no contacts, report that
	 * boundary, and only accept contacts from the following frame.
	 *
	 * A finger held across resume therefore has to be lifted once.  That is
	 * preferable to replaying it without a matching release, which leaves
	 * libinput and compositors with duplicate downs and stuck touch state.
	 */
	if (ts->awaiting_empty_frame) {
		himax_release_all_touches(ts);
		if (!cnt)
			ts->awaiting_empty_frame = false;
		goto out_unlock;
	}

	hx_track_contacts(algo, pos, cnt);
	stable_cnt = hx_count_stable_tracks(algo);

	if (!cnt && !stable_cnt && himax_fast_idle_ready(ts)) {
		if (fast_idle_full_frame)
			ts->empty_frames = HIMAX_FAST_IDLE_ENTER_FRAMES;
		else if (ts->empty_frames < HIMAX_FAST_IDLE_ENTER_FRAMES)
			ts->empty_frames++;
	} else {
		ts->empty_frames = 0;
	}

	/* Not final results, touchscreen_report_pos will handle this (x-y swap, y invert) */
	for (int i = 0; i < HIMAX_MAX_TOUCH; ++i) {
		if (!(algo->tracks[i].active && algo->tracks[i].debounce == 0))
			continue;
		dev_dbg(ts->dev, "slot %d x-y: %d, %d\n", i,
			algo->tracks[i].x, algo->tracks[i].y);
	}

	if (stable_cnt > 0 && !algo->touch_active) {
		algo->touch_start_frames++;
		if (algo->touch_start_frames < algo->track_start_debounce)
			report_on = false;
		else
			algo->touch_active = true;
	} else if (stable_cnt == 0) {
		algo->touch_start_frames = 0;
		algo->touch_active = false;
	}

	/* 这里报告给系统的坐标数据可以通过 evtest 查看 */
	himax_report_tracked_state(ts, report_on);

out_unlock:
	mutex_unlock(&ts->op_lock);
	return irq_ret;
}

static int himax_mcu_assign_sorting_mode(struct himax_ts_data *ts, u8 *tmp_data_in)
{
	int ret;
	u8 rdata[4];
	u32 retry_cnt;
	const u32 retry_limit = 3;

	for (retry_cnt = 0; retry_cnt < retry_limit; retry_cnt++) {
		ret = himax_mcu_register_write(ts, HIMAX_DSRAM_ADDR_SORTING_MODE_EN,
					       tmp_data_in, HIMAX_REG_SZ);
		if (ret < 0) {
			dev_err(ts->dev, "%s: write sorting mode fail\n", __func__);
			return ret;
		}
		usleep_range(1000, 1100);
		ret = himax_mcu_register_read(ts, HIMAX_DSRAM_ADDR_SORTING_MODE_EN,
					      rdata, HIMAX_REG_SZ);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read sorting mode fail\n", __func__);
			return ret;
		}

		if (!memcmp(tmp_data_in, rdata, HIMAX_REG_SZ))
			return 0;
	}
	dev_err(ts->dev, "%s: fail to write sorting mode\n", __func__);

	return -EINVAL;
}

/*
 * Tell FW not to reload data from flash. It needs to be
 * set before FW start running.
 */
static int himax_disable_fw_reload(struct himax_ts_data *ts)
{
	union himax_dword_data data = {
		/*
		 * HIMAX_DSRAM_ADDR_FLASH_RELOAD: 0x10007f00
		 * 0x10007f00 <= 0x9aa9, let FW know there's no flash
		 *            <= 0x5aa5, there has flash, but not reload
		 *            <= 0x0000, there has flash, and reload
		 */
		.dword = cpu_to_le32(0x5aa5) // TODO: handle it for zf
	};

	return himax_mcu_register_write(ts, HIMAX_DSRAM_ADDR_FLASH_RELOAD, data.byte, 4);
}

static int himax_mcu_power_on_init(struct himax_ts_data *ts)
{
	int ret;
	u32 retry_cnt;
	const u32 retry_limit = 30;
	union himax_dword_data data;

	data.dword = cpu_to_le32(HIMAX_DATA_CLEAR);
	/* Initial sorting mode password to normal mode */
	ret = himax_mcu_assign_sorting_mode(ts, data.byte); // 不必要的步骤对于 gaokun3
	if (ret < 0) {
		dev_err(ts->dev, "%s: assign sorting mode fail\n", __func__);
		return ret;
	}

	/* N frame initial */ // 不必要的步骤对于 gaokun3
	/* reset N frame back to default value 1 for normal mode */
	data.dword = cpu_to_le32(1);
	ret = himax_mcu_register_write(ts, HIMAX_DSRAM_ADDR_SET_NFRAME, data.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: set N frame fail\n", __func__);
		return ret;
	}

	/* Initial FW reload status */ // 必要的步骤
	data.dword = cpu_to_le32(HIMAX_DATA_CLEAR);
	ret = himax_mcu_register_write(ts, HIMAX_DSRAM_ADDR_2ND_FLASH_RELOAD, data.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: initial FW reload status fail\n", __func__);
		return ret;
	}

	ret = himax_sense_on(ts, false); // 必要的步骤
	if (ret < 0) {
		dev_err(ts->dev, "%s: sense on fail\n", __func__);
		return ret;
	}

	dev_info(ts->dev, "%s: waiting for FW reload data\n", __func__);
	for (retry_cnt = 0; retry_cnt < retry_limit; retry_cnt++) {
		ret = himax_mcu_register_read(ts, HIMAX_DSRAM_ADDR_2ND_FLASH_RELOAD, data.byte, 4);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read FW reload status fail\n", __func__);
			return ret;
		}

		// use all 4 bytes to compare
		if (le32_to_cpu(data.dword) == HIMAX_DSRAM_DATA_FW_RELOAD_DONE) {
			dev_info(ts->dev, "%s: FW reload done\n", __func__);
			break;
		}
		dev_info(ts->dev, "%s: wait FW reload %u times\n", __func__, retry_cnt + 1);

		usleep_range(10000, 11000);
	}

	if (retry_cnt == retry_limit) {
		dev_err(ts->dev, "%s: FW reload fail!\n", __func__);
		return -EINVAL;
	}

	/* RawOut select for this panel configuration. */
	data.dword = cpu_to_le32(0xf6);
	ret = himax_mcu_register_write(ts, HIMAX_HX83121A_DSRAM_ADDR_RAW_OUT_SEL, data.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: set RawOut select fail\n", __func__);
		return ret;
	}

	return 0;
}

static int himax_mcu_check_crc(struct himax_ts_data *ts, u32 start_addr,
			       int reload_length, u32 *crc_result)
{
	int ret;
	int length = reload_length / HIMAX_REG_SZ;
	u32 retry_cnt;
	const u32 retry_limit = 100;
	union himax_dword_data data, addr;

	addr.dword = cpu_to_le32(start_addr);
	ret = himax_mcu_register_write(ts, HIMAX_REG_ADDR_RELOAD_ADDR_FROM, addr.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: write reload start address fail\n", __func__);
		return ret;
	}

	data.word[1] = cpu_to_le16(HIMAX_REG_DATA_RELOAD_PASSWORD);
	data.word[0] = cpu_to_le16(length);
	ret = himax_mcu_register_write(ts, HIMAX_REG_ADDR_RELOAD_ADDR_CMD_BEAT, data.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: write reload length and password fail!\n", __func__);
		return ret;
	}

	ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_RELOAD_ADDR_CMD_BEAT, data.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: read reload length and password fail!\n", __func__);
		return ret;
	}

	if (le16_to_cpu(data.word[0]) != length) {
		dev_err(ts->dev, "%s: length verify failed!\n", __func__);
		return -EINVAL;
	}

	for (retry_cnt = 0; retry_cnt < retry_limit; retry_cnt++) {
		ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_RELOAD_STATUS, data.byte, 4);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read reload status fail!\n", __func__);
			return ret;
		}

		data.dword = le32_to_cpu(data.dword);
		if ((data.byte[0] & HIMAX_REG_DATA_RELOAD_DONE) != HIMAX_REG_DATA_RELOAD_DONE) {
			ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_RELOAD_CRC32_RESULT,
						      data.byte, HIMAX_REG_SZ);
			if (ret < 0) {
				dev_err(ts->dev, "%s: read crc32 result fail!\n", __func__);
				return ret;
			}
			*crc_result = le32_to_cpu(data.dword);
			return 0;
		}

		dev_info(ts->dev, "%s: Waiting for HW ready!\n", __func__);
		usleep_range(1000, 1100);
	}

	dev_err(ts->dev, "%s: read FW status fail\n", __func__);
	return -EINVAL;
}

/* -------------------------------------------------------------------------- */
static int himax_spi_probe(struct spi_device *spi)
{
	int ret;
	struct himax_ts_data *ts;

	ts = devm_kzalloc(&spi->dev, sizeof(struct himax_ts_data), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->dev = &spi->dev;

	ts->gpiod_rst = devm_gpiod_get_optional(ts->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->gpiod_rst)) {
		dev_err(ts->dev, "%s: gpio-rst value is not valid\n", __func__);
		return -EIO;
	}

	spi->bits_per_word = 8;
	spi->mode = SPI_MODE_3;
	spi->cs_setup.value = HIMAX_SPI_CS_SETUP_TIME;

	ts->spi = spi;
	ts->gaokun3 = of_machine_is_compatible("huawei,gaokun3");
	ts->frame_checks = ts->gaokun3;
	/*
	 * spi_xfer_max_sz includes the read header.  Leave room for it so
	 * max_trunk_sz covers one complete event stack in a single transfer.
	 */
	ts->spi_xfer_max_sz =
		HIMAX_HX83121A_FULL_STACK_SZ + HIMAX_BUS_R_HLEN;
	ts->xfer_buf_sz = ts->spi_xfer_max_sz;
	ts->event_buf_sz = HIMAX_HX83121A_FULL_STACK_SZ;
	ts->xfer_buf = devm_kzalloc(ts->dev, ts->xfer_buf_sz, GFP_KERNEL);
	if (!ts->xfer_buf)
		return -ENOMEM;

	ts->event_buf = devm_kzalloc(ts->dev, ts->event_buf_sz, GFP_KERNEL);
	if (!ts->event_buf)
		return -ENOMEM;

	ts->algo = devm_kzalloc(ts->dev, sizeof(*ts->algo), GFP_KERNEL);
	if (!ts->algo)
		return -ENOMEM;
	hx_algo_init_defaults(ts->algo);

	spin_lock_init(&ts->irq_lock);
	mutex_init(&ts->op_lock);
	INIT_DELAYED_WORK(&ts->panel_reinit_work, himax_panel_reinit_work);
	dev_set_drvdata(&spi->dev, ts);
	spi_set_drvdata(spi, ts);

	ret = himax_input_dev_config(ts);
	if (ret) {
		dev_err(ts->dev, "input device set failed\n");
		return ret;
	}

	ret = devm_request_threaded_irq(ts->dev, ts->spi->irq, NULL,
					himax_ts_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"himax-spi-ts", ts);
	if (ret) {
		dev_err(ts->dev, "request irq failed. ret=%d\n", ret);
		return ret;
	}

	ret = device_create_file(ts->dev, &dev_attr_inplace_reset);
	if (ret) {
		dev_err(ts->dev, "failed to create inplace_reset sysfs attribute\n");
		return ret;
	}

	ret = devm_device_add_group(ts->dev, &hx_algo_attr_group);
	if (ret) {
		dev_err(ts->dev, "failed to create algo sysfs group\n");
		device_remove_file(ts->dev, &dev_attr_inplace_reset);
		return ret;
	}

	ts->panel_follower.funcs = &himax_panel_follower_funcs;
	ret = devm_drm_panel_add_follower(ts->dev, &ts->panel_follower);
	if (ret) {
		device_remove_file(ts->dev, &dev_attr_inplace_reset);
		return dev_err_probe(ts->dev, ret,
				     "failed to register panel follower\n");
	}

	return 0;
}

static void himax_spi_remove(struct spi_device *spi)
{
	struct himax_ts_data *ts = spi_get_drvdata(spi);

	mutex_lock(&ts->op_lock);
	ts->shutting_down = true;
	ts->panel_enabled = false;
	mutex_unlock(&ts->op_lock);
	cancel_delayed_work_sync(&ts->panel_reinit_work);
	device_remove_file(ts->dev, &dev_attr_inplace_reset);

	himax_lock(ts);
	ts->panel_prepared = false;
	himax_power_down(ts);
	himax_unlock(ts);
}

static const struct spi_device_id himax_spi_ids[] = {
	{ .name = "hx83121a-ts" },
	{ .name = "hx83121a" },
	{ },
};
MODULE_DEVICE_TABLE(spi, himax_spi_ids);

static const struct of_device_id himax_spi_of_match[] = {
	{ .compatible = "himax,hx83121a-ts" },
	{ .compatible = "himax,hx83121a" },
	{ }
};
MODULE_DEVICE_TABLE(of, himax_spi_of_match);

static struct spi_driver himax_spi_driver = {
	.driver = {
		.name = "himax-spi",
		.of_match_table = himax_spi_of_match,
	},
	.probe = himax_spi_probe,
	.remove = himax_spi_remove,
	.id_table = himax_spi_ids,
};
module_spi_driver(himax_spi_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Pengyu Luo <mitltlatltl@gmail.com>");
MODULE_DESCRIPTION("Himax HX83121A SPI touchscreen driver");
