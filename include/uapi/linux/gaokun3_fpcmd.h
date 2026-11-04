/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef __GAOKUN3_FPCMD_H
#define __GAOKUN3_FPCMD_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define GAOKUN3_FPCMD_IOC_MAGIC	'G'
#define GAOKUN3_FPCMD_IOC_LOAD	_IO(GAOKUN3_FPCMD_IOC_MAGIC, 0x00)
#define GAOKUN3_FPCMD_IOC_UNLOAD	_IO(GAOKUN3_FPCMD_IOC_MAGIC, 0x01)
#define GAOKUN3_FPCMD_IOC_INIT	_IO(GAOKUN3_FPCMD_IOC_MAGIC, 0x02)
#define GAOKUN3_FPCMD_IOC_PROBE	_IO(GAOKUN3_FPCMD_IOC_MAGIC, 0x03)
#define GAOKUN3_FPCMD_IOC_WAKE	_IO(GAOKUN3_FPCMD_IOC_MAGIC, 0x04)
#define GAOKUN3_FPCMD_IOC_CAPTURE \
	_IOWR(GAOKUN3_FPCMD_IOC_MAGIC, 0x05, struct gaokun3_fpcmd_capture)
#define GAOKUN3_FPCMD_IOC_GET_FINGER_STATUS \
	_IOR(GAOKUN3_FPCMD_IOC_MAGIC, 0x06, __u8)

#define GAOKUN3_FPCMD_GOODIX_WIDTH	36
#define GAOKUN3_FPCMD_GOODIX_HEIGHT	160

struct gaokun3_fpcmd_capture {
	__u32 image_bytes;
	__u32 reserved;
	__aligned_u64 user_ptr;
};

#endif
