// SPDX-License-Identifier: GPL-2.0
#include <crypto/sha2.h>
#include <linux/capability.h>
#include <linux/compat.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <uapi/linux/gaokun3_fpcmd.h>
#include "gaokun3_fpcmd_scm.h"

#define FP_TA_FIRMWARE	"qcom/gaokun3/fingerpr.mbn"
#define FP_TA_SIZE	3669575
#define FP_IO_SZ	SZ_32K

static const u8 fp_ta_sha256[SHA256_DIGEST_SIZE] = {
	0xb0, 0x81, 0x54, 0x3c, 0x7b, 0x6a, 0xe4, 0x36,
	0x09, 0x69, 0x00, 0x78, 0x36, 0x74, 0x76, 0x01,
	0xe8, 0xc4, 0x8e, 0xc4, 0x8a, 0x83, 0x35, 0xa5,
	0x47, 0x9e, 0x45, 0xec, 0x0e, 0x34, 0x35, 0x5a,
};

static DEFINE_MUTEX(fp_lock);
static struct qcom_tzmem_pool *fp_stage_pool, *fp_io_pool;
static void *fp_stage, *fp_req, *fp_rsp;
static u32 fp_app_id;
static bool fp_opened, fp_loaded, fp_quarantined;
static struct miscdevice fp_miscdev;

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
		.initial_size = GAOKUN3_FP_STAGE_SIZE,
		.max_size = GAOKUN3_FP_STAGE_SIZE,
		.policy = QCOM_TZMEM_POLICY_STATIC,
	};
	struct device *dev = fp_miscdev.parent;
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
	fp_stage = qcom_tzmem_alloc(fp_stage_pool, GAOKUN3_FP_STAGE_SIZE,
				   GFP_KERNEL);
	if (!fp_stage) {
		ret = -ENOMEM;
		goto free_buffers;
	}
	memset(fp_stage, 0, GAOKUN3_FP_STAGE_SIZE);
	ret = fp_request_firmware(dev, FP_TA_FIRMWARE, fp_stage,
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

	ret = qcom_scm_gaokun3_fp_start(fp_stage, FP_TA_SIZE, &fp_app_id, &uncertain);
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
	fp_free_buffers();
	module_put(THIS_MODULE);
	return 0;
}

static long fp_ioctl(struct file *file, unsigned int command, unsigned long argument)
{
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;

	guard(mutex)(&fp_lock);
	if (fp_quarantined)
		return -EIO;

	switch (command) {
	case GAOKUN3_FPCMD_IOC_LOAD:
		return fp_load();
	case GAOKUN3_FPCMD_IOC_UNLOAD:
		return fp_unload();
	default:
		return -ENOTTY;
	}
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
MODULE_DESCRIPTION("Gaokun3 fingerprint QSEE transport");
MODULE_LICENSE("GPL");
