/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef __GAOKUN3_FPCMD_H
#define __GAOKUN3_FPCMD_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define GAOKUN3_FPCMD_IOC_MAGIC	'G'
#define GAOKUN3_FPCMD_IOC_LOAD	_IO(GAOKUN3_FPCMD_IOC_MAGIC, 0x00)
#define GAOKUN3_FPCMD_IOC_UNLOAD	_IO(GAOKUN3_FPCMD_IOC_MAGIC, 0x01)

#endif
