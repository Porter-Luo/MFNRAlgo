/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "isp_interpolation"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <isp_interpolation_comm.h>
#include <isp_interpolation.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <stdlib.h>
#include <math.h>
#include <aaa_types.h>
#include <aaa_log.h>
#include <camera_custom_nvram.h>
#include <isp_interpInfo_db.h>
#include <temporal_smooth_history.h>
#include <isp_feature.h>
#include <utilSystrace.h>
#include <isphalimp/utils/Properties.h>  //  mtk::isphal::GET_PROP
#include <isphal/IspControls.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include "BasicModule/auto/isp/isp_db_Type.h"


// interpolation core
#ifndef SW_ME_USE_META_BUFFER
  #define FOR_SW_ME_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_NOISE_LEVEL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SRH_RNG, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SAD_COR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_VAR_COR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_RTO_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_CNT_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_RTO_TH2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_CNT_TH2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_RTO_TH3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_CNT_TH3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_ZERO_PNLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_GMV_PNLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_TMPR_PNLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_RAND_INT_PNLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_RAND_SUB_PNLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_BG_GMV_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_BG_GMV_PNLTY_CLIP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_FG_GMV_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_FG_GMV_PNLTY_CLIP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_INT_SMTH_PNLTY_VAR_H_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_INT_SMTH_PNLTY_VAR_V_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_INT_SMTH_PNLTY_GAIN_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_INT_SMTH_PNLTY_CLIP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_SUB_SMTH_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_CAND_SUB_SMTH_PNLTY_CLIP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_BLK_WD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_MVBLD_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_MVBLD_ERR_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_CJDET_TH1_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_CJDET_TH2_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_CJDET_MAX_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_CJDET_TH1_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_CJDET_TH2_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_CJDET_MAX_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_CJDET_TH1_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_CJDET_TH2_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_CJDET_MAX_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_TH1_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_TH2_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_MAX_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_MIN_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_TH1_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_TH2_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_MAX_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_MIN_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_TH1_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_TH2_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_MAX_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_RVDET_MIN_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_SKDET_TH1_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_SKDET_TH2_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_SKDET_MAX_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_SKDET_TH1_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_SKDET_TH2_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_SKDET_MAX_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_SKDET_TH1_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_SKDET_TH2_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MVEP_SKDET_MAX_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_DX_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_DY_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_DIV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_COR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_SADIDX_RS, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_SADIDX_COR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_SADIDX_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_VARIDX_RS, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_VARIDX_COR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_VARIDX_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_DCIDX_RS, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_DCIDX_COR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_DCIDX_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_FLT_OUTLIER_IDX_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_FLT_SMTH_DT_MAX1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_FLT_SMTH_DT_MAX2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_ISM_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_ISM_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_ISM_TH2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_DC_COR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_DC_RS, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_DC_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_DC_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_VAR_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_VAR_TH2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_CTIDX_SML_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_CONF_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_VAR_WT_RS, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_VAR_WT_X1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_VAR_WT_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_VAR_WT_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_VAR_WT_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_DC_WT_X1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_DC_WT_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_DC_WT_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_DC_WT_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_LMC_X1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_LMC_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_LMC_X3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_LMC_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_LMC_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_CONF_MVEP_LMC_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_X1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_X3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_X4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_Y4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_EN_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_EN_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_EN_C, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_SDGN_EN_D, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_LCL_DECONF_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_LCL_DECONF_DLTVAR_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_LCL_DECONF_BG_BSS_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_LCL_DECONF_FD_BSS_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_LARGE_MV_TXTR_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_LARGE_MV_THD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_LARGE_MV_SAD_THD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_LARGE_MV_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_LARGE_MV_TXTR_WEI, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_LARGE_MV_TXTR_THD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_HG_M1_CONF_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_HG_M2_CONF_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_TXTLVL_NOISE_TH_H, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_TXTLVL_NOISE_TH_V, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_TOTAL_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_NEW_GMV_PNLTY_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_GAIN_M1_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_CLIP_M1_A, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_MVDF_TH_M1_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_GAIN_M1_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_CLIP_M1_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_MVDF_TH_C1_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_GAIN_C1_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_CLIP_C1_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_MVDF_TH_M2_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_GAIN_M2_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_CLIP_M2_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_MVDF_TH_C2_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_GAIN_C2_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_CLIP_C2_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_NEW_SMTH_PNLTY_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_TXTLVL_TH0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_TXTLVL_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_RAND, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_RAND, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_RAND, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_TEMP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_TEMP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_TEMP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_M1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_M1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_GMV_M1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_C1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_C1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_GMV_C1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_M2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_M2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_GMV_M2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_C2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_C2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_GMV_C2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_CLST_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_CLST_TXTLVL_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_CLST_MVDF_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_CLST_B_RTO_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_CLST_B_CNT_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_CLST_F_RTO_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_MPME_GMV_CLST_F_CNT_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_0_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_0_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_1_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_1_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_2_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_2_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_3_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_3_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_4_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_4_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_5_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_5_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_6_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_6_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_7_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_7_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_8_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_8_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_9_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_9_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_10_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_10_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_11_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_11_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_12_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_12_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_13_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_13_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_14_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_RSV_14_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ME_VERSION, 0) \

#else
  #define FOR_SW_ME_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_MPME_GENERAL, ME_NOISE_LEVEL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GENERAL, ME_MPME_SRH_RNG, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GENERAL, ME_MPME_SAD_COR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GENERAL, ME_MPME_VAR_COR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_1, ME_MPME_GMV_RTO_TH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_1, ME_MPME_GMV_CNT_TH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_1, ME_MPME_GMV_RTO_TH2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_1, ME_MPME_GMV_CNT_TH2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_2, ME_MPME_GMV_RTO_TH3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_2, ME_MPME_GMV_CNT_TH3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_1, ME_MPME_CAND_ZERO_PNLTY, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_1, ME_MPME_CAND_GMV_PNLTY, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_1, ME_MPME_CAND_TMPR_PNLTY, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_2, ME_MPME_CAND_RAND_INT_PNLTY, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_2, ME_MPME_CAND_RAND_SUB_PNLTY, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_3, ME_MPME_CAND_BG_GMV_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_3, ME_MPME_CAND_BG_GMV_PNLTY_CLIP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_3, ME_MPME_CAND_FG_GMV_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_3, ME_MPME_CAND_FG_GMV_PNLTY_CLIP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_4, ME_MPME_CAND_INT_SMTH_PNLTY_VAR_H_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_4, ME_MPME_CAND_INT_SMTH_PNLTY_VAR_V_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_4, ME_MPME_CAND_INT_SMTH_PNLTY_GAIN_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_4, ME_MPME_CAND_INT_SMTH_PNLTY_CLIP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_5, ME_MPME_CAND_SUB_SMTH_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_CAND_5, ME_MPME_CAND_SUB_SMTH_PNLTY_CLIP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_MVEP_GENERAL, ME_MVEP_BLK_WD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_MVBLD, ME_MVEP_MVBLD_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_MVBLD, ME_MVEP_MVBLD_ERR_OFST, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_1, ME_MVEP_CJDET_TH1_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_1, ME_MVEP_CJDET_TH2_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_1, ME_MVEP_CJDET_MAX_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_1, ME_MVEP_CJDET_TH1_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_2, ME_MVEP_CJDET_TH2_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_2, ME_MVEP_CJDET_MAX_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_2, ME_MVEP_CJDET_TH1_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_2, ME_MVEP_CJDET_TH2_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_3, ME_MVEP_CJDET_MAX_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_1, ME_MVEP_RVDET_TH1_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_1, ME_MVEP_RVDET_TH2_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_1, ME_MVEP_RVDET_MAX_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_1, ME_MVEP_RVDET_MIN_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_2, ME_MVEP_RVDET_TH1_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_2, ME_MVEP_RVDET_TH2_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_2, ME_MVEP_RVDET_MAX_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_2, ME_MVEP_RVDET_MIN_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_3, ME_MVEP_RVDET_TH1_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_3, ME_MVEP_RVDET_TH2_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_3, ME_MVEP_RVDET_MAX_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_3, ME_MVEP_RVDET_MIN_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_1, ME_MVEP_SKDET_TH1_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_1, ME_MVEP_SKDET_TH2_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_1, ME_MVEP_SKDET_MAX_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_1, ME_MVEP_SKDET_TH1_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_2, ME_MVEP_SKDET_TH2_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_2, ME_MVEP_SKDET_MAX_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_2, ME_MVEP_SKDET_TH1_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_2, ME_MVEP_SKDET_TH2_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_3, ME_MVEP_SKDET_MAX_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_1, ME_CONF_MVIDX_DX_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_1, ME_CONF_MVIDX_DY_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_1, ME_CONF_MVIDX_DIV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_1, ME_CONF_MVIDX_COR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_2, ME_CONF_MVIDX_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_SADIDX_1, ME_CONF_SADIDX_RS, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_SADIDX_1, ME_CONF_SADIDX_COR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_SADIDX_1, ME_CONF_SADIDX_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_VARIDX_1, ME_CONF_VARIDX_RS, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_VARIDX_1, ME_CONF_VARIDX_COR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_VARIDX_1, ME_CONF_VARIDX_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_DCIDX_1, ME_CONF_DCIDX_RS, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_DCIDX_1, ME_CONF_DCIDX_COR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_DCIDX_1, ME_CONF_DCIDX_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_FLT, ME_CONF_FLT_OUTLIER_IDX_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_FLT, ME_CONF_FLT_SMTH_DT_MAX1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_FLT, ME_CONF_FLT_SMTH_DT_MAX2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_CONF_ISM, ME_CONF_ISM_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_CONF_ISM, ME_CONF_ISM_TH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_CONF_ISM, ME_CONF_ISM_TH2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_1, ME_CONF_MVIDX_SMCTP_DC_COR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_1, ME_CONF_MVIDX_SMCTP_DC_RS, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_1, ME_CONF_MVIDX_SMCTP_DC_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_1, ME_CONF_MVIDX_SMCTP_DC_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_2, ME_CONF_MVIDX_SMCTP_VAR_TH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_2, ME_CONF_MVIDX_SMCTP_VAR_TH2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_CTIDX, ME_CONF_CTIDX_SML_TH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_CONF_MVEP_1, ME_CONF_MVEP_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_1, ME_CONF_MVEP_CONF_OFST, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_1, ME_CONF_MVEP_VAR_WT_RS, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_VAR_1, ME_CONF_MVEP_VAR_WT_X1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_VAR_1, ME_CONF_MVEP_VAR_WT_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_VAR_1, ME_CONF_MVEP_VAR_WT_Y1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_VAR_1, ME_CONF_MVEP_VAR_WT_Y2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_DC_1, ME_CONF_MVEP_DC_WT_X1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_DC_1, ME_CONF_MVEP_DC_WT_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_DC_1, ME_CONF_MVEP_DC_WT_Y1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_DC_1, ME_CONF_MVEP_DC_WT_Y2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_1, ME_CONF_MVEP_LMC_X1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_1, ME_CONF_MVEP_LMC_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_1, ME_CONF_MVEP_LMC_X3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_1, ME_CONF_MVEP_LMC_Y1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_2, ME_CONF_MVEP_LMC_Y2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_2, ME_CONF_MVEP_LMC_Y3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_1, ME_SDGN_X1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_1, ME_SDGN_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_1, ME_SDGN_X3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_1, ME_SDGN_X4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_2, ME_SDGN_Y1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_2, ME_SDGN_Y2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_2, ME_SDGN_Y3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_2, ME_SDGN_Y4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_3, ME_SDGN_EN_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_3, ME_SDGN_EN_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_3, ME_SDGN_EN_C, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_SDGN_3, ME_SDGN_EN_D, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_LCL_DECONF_1, ME_LCL_DECONF_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_LCL_DECONF_1, ME_LCL_DECONF_DLTVAR_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_LCL_DECONF_2, ME_LCL_DECONF_BG_BSS_RATIO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_LCL_DECONF_2, ME_LCL_DECONF_FD_BSS_RATIO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_LARGE_MV_1, ME_LARGE_MV_TXTR_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_LARGE_MV_1, ME_LARGE_MV_THD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_LARGE_MV_2, ME_LARGE_MV_SAD_THD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_LARGE_MV_2, ME_LARGE_MV_RATIO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_LARGE_MV_3, ME_LARGE_MV_TXTR_WEI, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_LARGE_MV_3, ME_LARGE_MV_TXTR_THD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_HG, ME_MPME_HG_M1_CONF_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_HG, ME_MPME_HG_M2_CONF_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_TXTLVL, ME_MPME_TXTLVL_NOISE_TH_H, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_TXTLVL, ME_MPME_TXTLVL_NOISE_TH_V, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_1, ME_MPME_TOTAL_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_1, ME_MPME_NEW_GMV_PNLTY_MODE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_1, ME_MPME_GMV_PNLTY_GAIN_M1_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_1, ME_MPME_GMV_PNLTY_CLIP_M1_A, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_2, ME_MPME_GMV_PNLTY_MVDF_TH_M1_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_2, ME_MPME_GMV_PNLTY_GAIN_M1_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_2, ME_MPME_GMV_PNLTY_CLIP_M1_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_2, ME_MPME_GMV_PNLTY_MVDF_TH_C1_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_3, ME_MPME_GMV_PNLTY_GAIN_C1_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_3, ME_MPME_GMV_PNLTY_CLIP_C1_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_3, ME_MPME_GMV_PNLTY_MVDF_TH_M2_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_3, ME_MPME_GMV_PNLTY_GAIN_M2_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_4, ME_MPME_GMV_PNLTY_CLIP_M2_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_4, ME_MPME_GMV_PNLTY_MVDF_TH_C2_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_4, ME_MPME_GMV_PNLTY_GAIN_C2_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_4, ME_MPME_GMV_PNLTY_CLIP_C2_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_1, ME_MPME_NEW_SMTH_PNLTY_MODE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_1, ME_MPME_SMTH_PNLTY_TXTLVL_TH0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_1, ME_MPME_SMTH_PNLTY_TXTLVL_TH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_2, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_RAND, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_2, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_RAND, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_2, ME_MPME_SMTH_PNLTY_CLIP_RAND, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_2, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_TEMP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_3, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_TEMP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_3, ME_MPME_SMTH_PNLTY_CLIP_TEMP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_3, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_M1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_3, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_M1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_4, ME_MPME_SMTH_PNLTY_CLIP_GMV_M1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_4, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_C1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_4, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_C1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_4, ME_MPME_SMTH_PNLTY_CLIP_GMV_C1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_5, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_M2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_5, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_M2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_5, ME_MPME_SMTH_PNLTY_CLIP_GMV_M2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_5, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_C2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_6, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_C2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_6, ME_MPME_SMTH_PNLTY_CLIP_GMV_C2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_1, ME_MPME_GMV_CLST_MODE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_1, ME_MPME_GMV_CLST_TXTLVL_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_1, ME_MPME_GMV_CLST_MVDF_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_2, ME_MPME_GMV_CLST_B_RTO_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_2, ME_MPME_GMV_CLST_B_CNT_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_2, ME_MPME_GMV_CLST_F_RTO_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_2, ME_MPME_GMV_CLST_F_CNT_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_0, ME_RSV_0_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_0, ME_RSV_0_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_1, ME_RSV_1_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_1, ME_RSV_1_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_2, ME_RSV_2_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_2, ME_RSV_2_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_3, ME_RSV_3_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_3, ME_RSV_3_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_4, ME_RSV_4_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_4, ME_RSV_4_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_5, ME_RSV_5_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_5, ME_RSV_5_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_6, ME_RSV_6_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_6, ME_RSV_6_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_7, ME_RSV_7_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_7, ME_RSV_7_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_8, ME_RSV_8_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_8, ME_RSV_8_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_9, ME_RSV_9_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_9, ME_RSV_9_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_10, ME_RSV_10_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_10, ME_RSV_10_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_11, ME_RSV_11_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_11, ME_RSV_11_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_12, ME_RSV_12_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_12, ME_RSV_12_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_13, ME_RSV_13_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_13, ME_RSV_13_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_14, ME_RSV_14_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_RSV_14, ME_RSV_14_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ME_VERSION, ME_VERSION, 0) \

#endif

// interpolation log
#ifndef SW_ME_USE_META_BUFFER
  #define FOR_SW_ME_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_NOISE_LEVEL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SRH_RNG) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SAD_COR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_VAR_COR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_RTO_TH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_CNT_TH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_RTO_TH2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_CNT_TH2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_RTO_TH3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_CNT_TH3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_ZERO_PNLTY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_GMV_PNLTY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_TMPR_PNLTY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_RAND_INT_PNLTY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_RAND_SUB_PNLTY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_BG_GMV_PNLTY_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_BG_GMV_PNLTY_CLIP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_FG_GMV_PNLTY_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_FG_GMV_PNLTY_CLIP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_INT_SMTH_PNLTY_VAR_H_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_INT_SMTH_PNLTY_VAR_V_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_INT_SMTH_PNLTY_GAIN_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_INT_SMTH_PNLTY_CLIP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_SUB_SMTH_PNLTY_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_CAND_SUB_SMTH_PNLTY_CLIP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_BLK_WD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_MVBLD_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_MVBLD_ERR_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_CJDET_TH1_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_CJDET_TH2_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_CJDET_MAX_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_CJDET_TH1_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_CJDET_TH2_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_CJDET_MAX_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_CJDET_TH1_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_CJDET_TH2_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_CJDET_MAX_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_TH1_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_TH2_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_MAX_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_MIN_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_TH1_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_TH2_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_MAX_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_MIN_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_TH1_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_TH2_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_MAX_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_RVDET_MIN_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_SKDET_TH1_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_SKDET_TH2_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_SKDET_MAX_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_SKDET_TH1_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_SKDET_TH2_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_SKDET_MAX_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_SKDET_TH1_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_SKDET_TH2_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MVEP_SKDET_MAX_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_DX_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_DY_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_DIV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_COR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_SADIDX_RS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_SADIDX_COR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_SADIDX_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_VARIDX_RS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_VARIDX_COR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_VARIDX_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_DCIDX_RS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_DCIDX_COR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_DCIDX_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_FLT_OUTLIER_IDX_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_FLT_SMTH_DT_MAX1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_FLT_SMTH_DT_MAX2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_ISM_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_ISM_TH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_ISM_TH2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_DC_COR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_DC_RS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_DC_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_DC_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_VAR_TH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVIDX_SMCTP_VAR_TH2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_CTIDX_SML_TH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_CONF_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_VAR_WT_RS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_VAR_WT_X1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_VAR_WT_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_VAR_WT_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_VAR_WT_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_DC_WT_X1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_DC_WT_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_DC_WT_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_DC_WT_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_LMC_X1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_LMC_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_LMC_X3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_LMC_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_LMC_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_CONF_MVEP_LMC_Y3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_X1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_X3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_X4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_Y3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_Y4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_EN_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_EN_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_EN_C) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_SDGN_EN_D) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_LCL_DECONF_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_LCL_DECONF_DLTVAR_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_LCL_DECONF_BG_BSS_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_LCL_DECONF_FD_BSS_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_LARGE_MV_TXTR_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_LARGE_MV_THD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_LARGE_MV_SAD_THD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_LARGE_MV_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_LARGE_MV_TXTR_WEI) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_LARGE_MV_TXTR_THD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_HG_M1_CONF_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_HG_M2_CONF_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_TXTLVL_NOISE_TH_H) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_TXTLVL_NOISE_TH_V) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_TOTAL_PNLTY_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_NEW_GMV_PNLTY_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_GAIN_M1_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_CLIP_M1_A) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_MVDF_TH_M1_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_GAIN_M1_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_CLIP_M1_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_MVDF_TH_C1_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_GAIN_C1_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_CLIP_C1_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_MVDF_TH_M2_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_GAIN_M2_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_CLIP_M2_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_MVDF_TH_C2_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_GAIN_C2_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_PNLTY_CLIP_C2_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_NEW_SMTH_PNLTY_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_TXTLVL_TH0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_TXTLVL_TH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_RAND) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_RAND) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_RAND) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_TEMP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_TEMP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_TEMP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_M1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_M1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_GMV_M1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_C1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_C1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_GMV_C1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_M2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_M2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_GMV_M2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_C2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_C2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_SMTH_PNLTY_CLIP_GMV_C2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_CLST_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_CLST_TXTLVL_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_CLST_MVDF_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_CLST_B_RTO_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_CLST_B_CNT_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_CLST_F_RTO_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_MPME_GMV_CLST_F_CNT_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_0_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_0_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_1_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_1_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_2_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_2_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_3_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_3_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_4_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_4_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_5_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_5_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_6_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_6_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_7_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_7_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_8_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_8_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_9_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_9_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_10_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_10_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_11_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_11_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_12_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_12_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_13_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_13_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_14_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_RSV_14_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ME_VERSION) \

#else
  #define FOR_SW_ME_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_GENERAL, ME_NOISE_LEVEL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_GENERAL, ME_MPME_SRH_RNG) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_GENERAL, ME_MPME_SAD_COR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_GENERAL, ME_MPME_VAR_COR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_GMV_1, ME_MPME_GMV_RTO_TH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_GMV_1, ME_MPME_GMV_CNT_TH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_GMV_1, ME_MPME_GMV_RTO_TH2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_GMV_1, ME_MPME_GMV_CNT_TH2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_GMV_2, ME_MPME_GMV_RTO_TH3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_GMV_2, ME_MPME_GMV_CNT_TH3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_1, ME_MPME_CAND_ZERO_PNLTY) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_1, ME_MPME_CAND_GMV_PNLTY) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_1, ME_MPME_CAND_TMPR_PNLTY) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_2, ME_MPME_CAND_RAND_INT_PNLTY) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_2, ME_MPME_CAND_RAND_SUB_PNLTY) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_3, ME_MPME_CAND_BG_GMV_PNLTY_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_3, ME_MPME_CAND_BG_GMV_PNLTY_CLIP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_3, ME_MPME_CAND_FG_GMV_PNLTY_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_3, ME_MPME_CAND_FG_GMV_PNLTY_CLIP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_4, ME_MPME_CAND_INT_SMTH_PNLTY_VAR_H_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_4, ME_MPME_CAND_INT_SMTH_PNLTY_VAR_V_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_4, ME_MPME_CAND_INT_SMTH_PNLTY_GAIN_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_4, ME_MPME_CAND_INT_SMTH_PNLTY_CLIP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_5, ME_MPME_CAND_SUB_SMTH_PNLTY_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_CAND_5, ME_MPME_CAND_SUB_SMTH_PNLTY_CLIP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MVEP_GENERAL, ME_MVEP_BLK_WD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MVEP_MVBLD, ME_MVEP_MVBLD_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_MVBLD, ME_MVEP_MVBLD_ERR_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_1, ME_MVEP_CJDET_TH1_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_1, ME_MVEP_CJDET_TH2_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_1, ME_MVEP_CJDET_MAX_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_1, ME_MVEP_CJDET_TH1_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_2, ME_MVEP_CJDET_TH2_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_2, ME_MVEP_CJDET_MAX_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_2, ME_MVEP_CJDET_TH1_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_2, ME_MVEP_CJDET_TH2_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_CJDET_3, ME_MVEP_CJDET_MAX_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_1, ME_MVEP_RVDET_TH1_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_1, ME_MVEP_RVDET_TH2_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_1, ME_MVEP_RVDET_MAX_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_1, ME_MVEP_RVDET_MIN_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_2, ME_MVEP_RVDET_TH1_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_2, ME_MVEP_RVDET_TH2_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_2, ME_MVEP_RVDET_MAX_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_2, ME_MVEP_RVDET_MIN_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_3, ME_MVEP_RVDET_TH1_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_3, ME_MVEP_RVDET_TH2_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_3, ME_MVEP_RVDET_MAX_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_RVDET_3, ME_MVEP_RVDET_MIN_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_1, ME_MVEP_SKDET_TH1_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_1, ME_MVEP_SKDET_TH2_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_1, ME_MVEP_SKDET_MAX_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_1, ME_MVEP_SKDET_TH1_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_2, ME_MVEP_SKDET_TH2_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_2, ME_MVEP_SKDET_MAX_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_2, ME_MVEP_SKDET_TH1_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_2, ME_MVEP_SKDET_TH2_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MVEP_SKDET_3, ME_MVEP_SKDET_MAX_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_1, ME_CONF_MVIDX_DX_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_1, ME_CONF_MVIDX_DY_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_CONF_MVIDX_1, ME_CONF_MVIDX_DIV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_CONF_MVIDX_1, ME_CONF_MVIDX_COR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_CONF_MVIDX_2, ME_CONF_MVIDX_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_SADIDX_1, ME_CONF_SADIDX_RS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_SADIDX_1, ME_CONF_SADIDX_COR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_SADIDX_1, ME_CONF_SADIDX_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_VARIDX_1, ME_CONF_VARIDX_RS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_VARIDX_1, ME_CONF_VARIDX_COR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_VARIDX_1, ME_CONF_VARIDX_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_CONF_DCIDX_1, ME_CONF_DCIDX_RS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_CONF_DCIDX_1, ME_CONF_DCIDX_COR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_CONF_DCIDX_1, ME_CONF_DCIDX_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_FLT, ME_CONF_FLT_OUTLIER_IDX_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_FLT, ME_CONF_FLT_SMTH_DT_MAX1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_FLT, ME_CONF_FLT_SMTH_DT_MAX2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_CONF_ISM, ME_CONF_ISM_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_CONF_ISM, ME_CONF_ISM_TH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_CONF_ISM, ME_CONF_ISM_TH2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_1, ME_CONF_MVIDX_SMCTP_DC_COR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_1, ME_CONF_MVIDX_SMCTP_DC_RS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_1, ME_CONF_MVIDX_SMCTP_DC_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_1, ME_CONF_MVIDX_SMCTP_DC_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_2, ME_CONF_MVIDX_SMCTP_VAR_TH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVIDX_SMCTP_2, ME_CONF_MVIDX_SMCTP_VAR_TH2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_CTIDX, ME_CONF_CTIDX_SML_TH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_CONF_MVEP_1, ME_CONF_MVEP_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_1, ME_CONF_MVEP_CONF_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_1, ME_CONF_MVEP_VAR_WT_RS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_VAR_1, ME_CONF_MVEP_VAR_WT_X1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_VAR_1, ME_CONF_MVEP_VAR_WT_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_VAR_1, ME_CONF_MVEP_VAR_WT_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_VAR_1, ME_CONF_MVEP_VAR_WT_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_DC_1, ME_CONF_MVEP_DC_WT_X1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_DC_1, ME_CONF_MVEP_DC_WT_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_DC_1, ME_CONF_MVEP_DC_WT_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_DC_1, ME_CONF_MVEP_DC_WT_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_1, ME_CONF_MVEP_LMC_X1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_1, ME_CONF_MVEP_LMC_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_1, ME_CONF_MVEP_LMC_X3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_1, ME_CONF_MVEP_LMC_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_2, ME_CONF_MVEP_LMC_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_CONF_MVEP_LMC_2, ME_CONF_MVEP_LMC_Y3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_1, ME_SDGN_X1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_1, ME_SDGN_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_1, ME_SDGN_X3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_1, ME_SDGN_X4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_2, ME_SDGN_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_2, ME_SDGN_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_2, ME_SDGN_Y3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_2, ME_SDGN_Y4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_3, ME_SDGN_EN_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_3, ME_SDGN_EN_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_3, ME_SDGN_EN_C) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_SDGN_3, ME_SDGN_EN_D) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_LCL_DECONF_1, ME_LCL_DECONF_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_LCL_DECONF_1, ME_LCL_DECONF_DLTVAR_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_LCL_DECONF_2, ME_LCL_DECONF_BG_BSS_RATIO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_LCL_DECONF_2, ME_LCL_DECONF_FD_BSS_RATIO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_LARGE_MV_1, ME_LARGE_MV_TXTR_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_LARGE_MV_1, ME_LARGE_MV_THD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_LARGE_MV_2, ME_LARGE_MV_SAD_THD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_LARGE_MV_2, ME_LARGE_MV_RATIO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_LARGE_MV_3, ME_LARGE_MV_TXTR_WEI) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_LARGE_MV_3, ME_LARGE_MV_TXTR_THD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_HG, ME_MPME_HG_M1_CONF_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_MPME_HG, ME_MPME_HG_M2_CONF_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_TXTLVL, ME_MPME_TXTLVL_NOISE_TH_H) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_TXTLVL, ME_MPME_TXTLVL_NOISE_TH_V) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_1, ME_MPME_TOTAL_PNLTY_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_1, ME_MPME_NEW_GMV_PNLTY_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_1, ME_MPME_GMV_PNLTY_GAIN_M1_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_1, ME_MPME_GMV_PNLTY_CLIP_M1_A) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_2, ME_MPME_GMV_PNLTY_MVDF_TH_M1_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_2, ME_MPME_GMV_PNLTY_GAIN_M1_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_2, ME_MPME_GMV_PNLTY_CLIP_M1_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_2, ME_MPME_GMV_PNLTY_MVDF_TH_C1_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_3, ME_MPME_GMV_PNLTY_GAIN_C1_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_3, ME_MPME_GMV_PNLTY_CLIP_C1_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_3, ME_MPME_GMV_PNLTY_MVDF_TH_M2_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_3, ME_MPME_GMV_PNLTY_GAIN_M2_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_4, ME_MPME_GMV_PNLTY_CLIP_M2_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_4, ME_MPME_GMV_PNLTY_MVDF_TH_C2_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_4, ME_MPME_GMV_PNLTY_GAIN_C2_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_PNLTY_4, ME_MPME_GMV_PNLTY_CLIP_C2_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_1, ME_MPME_NEW_SMTH_PNLTY_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_1, ME_MPME_SMTH_PNLTY_TXTLVL_TH0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_1, ME_MPME_SMTH_PNLTY_TXTLVL_TH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_2, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_RAND) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_2, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_RAND) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_2, ME_MPME_SMTH_PNLTY_CLIP_RAND) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_2, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_TEMP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_3, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_TEMP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_3, ME_MPME_SMTH_PNLTY_CLIP_TEMP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_3, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_M1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_3, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_M1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_4, ME_MPME_SMTH_PNLTY_CLIP_GMV_M1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_4, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_C1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_4, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_C1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_4, ME_MPME_SMTH_PNLTY_CLIP_GMV_C1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_5, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_M2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_5, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_M2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_5, ME_MPME_SMTH_PNLTY_CLIP_GMV_M2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_5, ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_C2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_6, ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_C2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_SMTH_PNLTY_6, ME_MPME_SMTH_PNLTY_CLIP_GMV_C2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_1, ME_MPME_GMV_CLST_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_1, ME_MPME_GMV_CLST_TXTLVL_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_1, ME_MPME_GMV_CLST_MVDF_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_2, ME_MPME_GMV_CLST_B_RTO_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_2, ME_MPME_GMV_CLST_B_CNT_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_2, ME_MPME_GMV_CLST_F_RTO_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    ME_MPME_GMV_CLST_2, ME_MPME_GMV_CLST_F_CNT_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_0, ME_RSV_0_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_0, ME_RSV_0_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_1, ME_RSV_1_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_1, ME_RSV_1_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_2, ME_RSV_2_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_2, ME_RSV_2_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_3, ME_RSV_3_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_3, ME_RSV_3_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_4, ME_RSV_4_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_4, ME_RSV_4_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_5, ME_RSV_5_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_5, ME_RSV_5_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_6, ME_RSV_6_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_6, ME_RSV_6_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_7, ME_RSV_7_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_7, ME_RSV_7_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_8, ME_RSV_8_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_8, ME_RSV_8_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_9, ME_RSV_9_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_9, ME_RSV_9_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_10, ME_RSV_10_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_10, ME_RSV_10_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_11, ME_RSV_11_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_11, ME_RSV_11_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_12, ME_RSV_12_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_12, ME_RSV_12_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_13, ME_RSV_13_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_13, ME_RSV_13_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_14, ME_RSV_14_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_RSV_14, ME_RSV_14_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ME_VERSION, ME_VERSION) \

#endif

template <class T>
MVOID Smooth_SW_ME(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_swme_Param const& rUpperLowerSW_ME,
    isp_swme_Param const& rLowerLowerSW_ME,
    isp_swme_Param const& rUpperUpperSW_ME,
    isp_swme_Param const& rLowerUpperSW_ME,
    T& rSmoothSW_ME) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SW_ME settings for upper ISO, lower Zoom
    // SW_ME settings for lower ISO, lower Zoom
    // SW_ME settings for upper ISO, upper Zoom
    // SW_ME settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SW_ME =
      mtk::isphal::GET_PROP("vendor.debug.smooth_swme.enable", 0);

    INTER_LOG_IF(DB_enable_SW_ME,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;
    double RATIO_Zoom_lo = 1.0;
    double RATIO_Zoom_up = 0.0;

    // protection for out-of-bound
    if (u4RealISO <= u4LowerISO) {
        RATIO_ISO_lo = 1.0;
    } else if (u4RealISO >= u4UpperISO) {
        RATIO_ISO_lo = 0.0;
    } else {
        RATIO_ISO_lo = static_cast<double>(u4UpperISO - u4RealISO) /
          static_cast<double>(u4UpperISO - u4LowerISO);
    }

    RATIO_ISO_up = 1.0 - RATIO_ISO_lo;

    FOR_SW_ME_ELEMENTS_INTPL(rSmoothSW_ME, \
      rLowerLowerSW_ME, rUpperLowerSW_ME, \
      rLowerUpperSW_ME, rUpperUpperSW_ME, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_SW_ME != 0) {
      FOR_SW_ME_ELEMENTS_LOG(rSmoothSW_ME, \
        rLowerLowerSW_ME, rUpperLowerSW_ME, \
        rLowerUpperSW_ME, rUpperUpperSW_ME, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_SW_ME)
    }
}

#ifndef SW_ME_USE_META_BUFFER
template MVOID Smooth_SW_ME<isp_swme_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_swme_Param const& rUpperLowerSW_ME,
    isp_swme_Param const& rLowerLowerSW_ME,
    isp_swme_Param const& rUpperUpperSW_ME,
    isp_swme_Param const& rLowerUpperSW_ME,
    isp_swme_Param& rSmoothSW_ME);
#else
SMOOTH_SW_ME_META_TEMPLATE
#endif
