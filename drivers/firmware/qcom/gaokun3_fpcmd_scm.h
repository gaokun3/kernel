/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __GAOKUN3_FPCMD_SCM_H
#define __GAOKUN3_FPCMD_SCM_H

#include <linux/sizes.h>
#include <linux/types.h>

#define GAOKUN3_FP_STAGE_SIZE	SZ_4M
#define GAOKUN3_FP_DEVICE	"gaokun3_fpcmd"

int qcom_scm_gaokun3_fp_start(void *image, size_t size, u32 *app_id,
			     bool *uncertain);
int qcom_scm_gaokun3_fp_stop(u32 app_id);
int qcom_scm_gaokun3_fp_send(u32 app_id, void *req, size_t req_size,
			   void *rsp, size_t rsp_size);

#endif
