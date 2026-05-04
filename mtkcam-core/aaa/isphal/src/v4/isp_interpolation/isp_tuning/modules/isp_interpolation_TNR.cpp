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
#ifndef SW_TNR_USE_META_BUFFER
  #define FOR_SW_TNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FUS_SS_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_AIMP_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_SWAP_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LE_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_SE_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GF_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_EG_4DIR_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RA_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DS_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MVP_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MLA_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_AME_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_DET_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LC_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_SLK_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ER_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_AB_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_BLD_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_ONE_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_MAX_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_MIN_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_MAX_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_MIN_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_INK, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_MAP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_IN1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_IN2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_OUT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_FW_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_FW_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_SCALE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_RATIO1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_RATIO2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_RATIO3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_RATIO4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_RATIO5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_THD2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_THD3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_THD4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_THD5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_SCALE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_RATIO0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_RATIO1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_RATIO2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_RATIO3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_RATIO4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GDS_RANGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MDS_RANGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_VAR_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_VAR_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BC_RANGE_DFT_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BC_RATE_INV_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BC_RANGE_DFT_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BC_RATE_INV_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TNR_EG_VAR_SCALE_INDEX_CUR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TNR_EG_VAR_SCALE_VALUE_CUR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TNR_EG_VAR_SCALE_RATE_INV_CUR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TNR_EG_VAR_SCALE_INDEX_PRE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TNR_EG_VAR_SCALE_VALUE_PRE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TNR_EG_VAR_SCALE_RATE_INV_PRE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_EG_TD_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_EG_EDGE_INTE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_EG_EDGE_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_EG_EDGE_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_EC_LIMIT_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_EC_PRE_WEIGHT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_EC_CUR_WEIGHT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_EC_UV_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_EC_DOWN_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_EC_COEF0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_EC_COEF1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_EC_COEF2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GF_LUMA_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GF_LUMA_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GF_EXP_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GF_EXP_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GF_THD_RATE_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GF_ALP_RATE_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GF_SCALE_DEG, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DE_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_SM_DIST_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RG_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RG_STRENGTH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_DEGRA_RATE, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_LFA_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_CONF_FD_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TNR_FD_FILTER_NORMALIZE_INV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_RATE_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_RATE_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLK_WEIGHT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLK_RATE_INV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_DEGRA_RATE, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_UV_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_4DIR_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_CONF_GD_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_EDGE_CENTER_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_UV_R5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_UV_R7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_UV_R9, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_COEF0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_COEF1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_COEF2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_COEF3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_MMM_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_MMM_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_MMM_THDC, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_MMM_ECRT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_RATE_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_RATE_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLK_WEIGHT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLK_RATE_INV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_DEGRA_RATE, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_UV_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_PR_MLA_WT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_PR_MVP_WT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AVG_WT, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AVG_THD, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AVG_MAX, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_DEGRA_RATE, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_XD_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_XD_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_XD_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_XD_DOWN_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_CONF_MD_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_HD_UV_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_HD_SAD_SHT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_FUSE_RATE_M, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_FUSE_RATE_R, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_FUSE_RATE_A, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_FUSE_RATE_H, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_MEMA_TEXT_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_RATE_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_RATE_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLK_WEIGHT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLK_RATE_INV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_SLK_WEIGHT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RD_SLK_RATE_INV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MLA_PR_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MVP_PR_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_CM_ACCU_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_ME_WEIGHT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ER_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ER_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ER_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ER_WT_E, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX8, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_SL_THD_MAX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_SL_THD_MAX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_SL_THD_MAX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_SL_THD_MAX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_SL_THD_MAX4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_AB_THD_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX8, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_DOWN_RATE_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_DOWN_RATE_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_AB_GF_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_AB_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_AB_WT_E, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_AB_WT_T, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CONSTANT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_CM_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_CM_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_STD_EST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_STD_DOWN_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_STD_TARGET, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_STD_PRECISION, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_FORCE_ALPHA_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_FORCE_ALPHA_CLIP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB0_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB1_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB2_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB3_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB4_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB5_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB6_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB7_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB8_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB0_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB1_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB2_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB3_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB4_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB5_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB6_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB7_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB8_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_EDGE_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_EDGE_INV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_EDGE_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_CONF_EDGE_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_CONF_TEXT_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_OPT_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_OPT_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_DMA_OPT_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_WTC_OPT_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_WTC_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_UV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_DOWN_RATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_ALPHA_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_LUMA_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_LUMA_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_LUMA_RATE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_LUMA_RATE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_RATE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_RATE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_MUL_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_MUL_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_00, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_01, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_11, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_02, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_12, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_22, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_SCALE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_CANDIDATE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_SHIFT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_33, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_LUMA_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_INVS, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NOISE_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NOISE_T0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NOISE_V0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_SHIFT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_RATE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_RATE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_SIGN_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_SIGN_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_SIGN_RATE0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_SIGN_RATE1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FB_ROLL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FB_LE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FB_XD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FB_BD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_FB_STNLM, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GUIDE_DE_T_WT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GUIDE_DE_G_WT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_GUIDE_AM_FUSE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_A0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_A1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_A2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_A3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_B0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_B1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_B2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_B3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_C0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_C1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_C2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_C3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_D0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_D1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_D2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_D3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_E0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_E1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_E2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_E3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_F0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_F1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_F2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_F3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_G0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_G1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_G2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_G3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_H0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_H1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_H2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNR_RSV_H3, 4) \

#else
  #define FOR_SW_TNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GENERAL, TNR_FUS_SS_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GENERAL, TNR_AIMP_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GENERAL, TNR_SWAP_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_COMPENSATION, TNR_LE_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_COMPENSATION, TNR_SE_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ESTIMATION, TNR_GF_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ESTIMATION, TNR_EG_4DIR_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_RA_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_DS_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_MVP_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_MLA_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_PR_AME_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_PR_DET_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_LC_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_SLK_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_ER_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_AB_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_DMA_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_PR_BLD_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_ALPHA_ONE_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING, TNR_STNLM_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA0, TNR_ALPHA_MAX_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA0, TNR_ALPHA_MIN_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA1, TNR_ALPHA_MAX_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA1, TNR_ALPHA_MIN_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA2, TNR_ALPHA_RATE_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA2, TNR_ALPHA_RATE_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA2, TNR_ALPHA_RATE_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA3, TNR_ALPHA_RATE_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA3, TNR_ALPHA_RATE_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA3, TNR_ALPHA_RATE_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA4, TNR_ALPHA_RATE_UV0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA4, TNR_ALPHA_RATE_UV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA4, TNR_ALPHA_RATE_UV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA5, TNR_ALPHA_RATE_UV3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA5, TNR_ALPHA_RATE_UV4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA5, TNR_ALPHA_RATE_UV5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_INK, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_MAP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_IN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_IN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_OUT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_FW_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_FW_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING0, TNR_MS_ROLL_SCALE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING0, TNR_MS_ROLL_RATIO1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING1, TNR_MS_ROLL_RATIO2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING1, TNR_MS_ROLL_RATIO3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING2, TNR_MS_ROLL_RATIO4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING2, TNR_MS_ROLL_RATIO5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD0, TNR_MS_ROLL_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD0, TNR_MS_ROLL_THD2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_THD3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_THD4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_THD5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION0, TNR_MS_ACCU_SCALE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION0, TNR_MS_ACCU_RATIO0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION1, TNR_MS_ACCU_RATIO1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION1, TNR_MS_ACCU_RATIO2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION2, TNR_MS_ACCU_RATIO3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION2, TNR_MS_ACCU_RATIO4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD0, TNR_FD_THD0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD0, TNR_FD_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD0, TNR_FD_THD2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD1, TNR_FD_THD3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD1, TNR_FD_THD4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD1, TNR_FD_THD5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD0, TNR_GD_THD0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD0, TNR_GD_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD0, TNR_GD_THD2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD1, TNR_GD_THD3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD1, TNR_GD_THD4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD1, TNR_GD_THD5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD2, TNR_GD_VAR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD2, TNR_GDS_RANGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD0, TNR_MD_THD0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD0, TNR_MD_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD0, TNR_MD_THD2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD1, TNR_MD_THD3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD1, TNR_MD_THD4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD1, TNR_MD_THD5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD2, TNR_MD_VAR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD2, TNR_MDS_RANGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD0, TNR_RD_THD0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD0, TNR_RD_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD0, TNR_RD_THD2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD1, TNR_RD_THD3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD1, TNR_RD_THD4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD1, TNR_RD_THD5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD2, TNR_RD_VAR_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD2, TNR_RD_VAR_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RANGE_DFT_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RATE_INV_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RANGE_DFT_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RATE_INV_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT3, TNR_LE_GAMMA_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT0, TNR_LE_GAMMA0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT0, TNR_LE_GAMMA1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT1, TNR_LE_GAMMA2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT1, TNR_LE_GAMMA3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT2, TNR_LE_GAMMA4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT2, TNR_LE_GAMMA5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT3, TNR_LE_GAMMA_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE2, TNR_EG_VAR_SCALE_INDEX_CUR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE2, TNR_EG_VAR_SCALE_VALUE_CUR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE2, TNR_EG_VAR_SCALE_RATE_INV_CUR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE3, TNR_EG_VAR_SCALE_INDEX_PRE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE3, TNR_EG_VAR_SCALE_VALUE_PRE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE3, TNR_EG_VAR_SCALE_RATE_INV_PRE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE0, TNR_EG_TD_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE1, TNR_EG_EDGE_INTE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE1, TNR_EG_EDGE_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE1, TNR_EG_EDGE_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD0_CUR_SCALE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD1_CUR_SCALE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD2_CUR_SCALE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD3_CUR_SCALE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD0_CUR_SCALE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD1_CUR_SCALE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD2_CUR_SCALE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD3_CUR_SCALE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD0_CUR_SCALE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD1_CUR_SCALE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD2_CUR_SCALE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD3_CUR_SCALE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD0_CUR_SCALE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD1_CUR_SCALE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD2_CUR_SCALE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD3_CUR_SCALE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD0_CUR_SCALE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD1_CUR_SCALE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD2_CUR_SCALE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD3_CUR_SCALE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD0_CUR_SCALE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD1_CUR_SCALE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD2_CUR_SCALE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD3_CUR_SCALE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB0, TNR_VAR_UB_CUR_SCALE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB0, TNR_VAR_UB_CUR_SCALE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB0, TNR_VAR_UB_CUR_SCALE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB1, TNR_VAR_UB_CUR_SCALE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB1, TNR_VAR_UB_CUR_SCALE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB1, TNR_VAR_UB_CUR_SCALE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE0, TNR_VAR_THD0_PRE_SCALE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE0, TNR_VAR_THD1_PRE_SCALE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE0, TNR_VAR_THD2_PRE_SCALE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE0, TNR_VAR_THD3_PRE_SCALE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE1, TNR_VAR_THD0_PRE_SCALE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE1, TNR_VAR_THD1_PRE_SCALE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE1, TNR_VAR_THD2_PRE_SCALE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE1, TNR_VAR_THD3_PRE_SCALE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE2, TNR_VAR_THD0_PRE_SCALE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE2, TNR_VAR_THD1_PRE_SCALE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE2, TNR_VAR_THD2_PRE_SCALE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE2, TNR_VAR_THD3_PRE_SCALE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE3, TNR_VAR_THD0_PRE_SCALE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE3, TNR_VAR_THD1_PRE_SCALE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE3, TNR_VAR_THD2_PRE_SCALE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE3, TNR_VAR_THD3_PRE_SCALE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE4, TNR_VAR_THD0_PRE_SCALE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE4, TNR_VAR_THD1_PRE_SCALE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE4, TNR_VAR_THD2_PRE_SCALE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE4, TNR_VAR_THD3_PRE_SCALE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE5, TNR_VAR_THD0_PRE_SCALE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE5, TNR_VAR_THD1_PRE_SCALE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE5, TNR_VAR_THD2_PRE_SCALE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE5, TNR_VAR_THD3_PRE_SCALE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE0, TNR_VAR_UB_PRE_SCALE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE1, TNR_VAR_UB_PRE_SCALE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE2, TNR_VAR_UB_PRE_SCALE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE3, TNR_VAR_UB_PRE_SCALE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE4, TNR_VAR_UB_PRE_SCALE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE5, TNR_VAR_UB_PRE_SCALE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_LIMIT_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_PRE_WEIGHT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_CUR_WEIGHT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_UV_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_EC_DOWN_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_MR_EC_COEF0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_MR_EC_COEF1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_MR_EC_COEF2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY0, TNR_GF_LUMA_THD0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY0, TNR_GF_LUMA_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY0, TNR_GF_EXP_MAX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY1, TNR_GF_EXP_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY1, TNR_GF_THD_RATE_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY1, TNR_GF_ALP_RATE_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY2, TNR_GF_SCALE_DEG, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_DETECTION0, TNR_DE_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_DETECTION0, TNR_SM_DIST_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_DETECTION0, TNR_RG_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_DETECTION0, TNR_RG_STRENGTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE0, TNR_FD_SLOPE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE0, TNR_FD_SLOPE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE0, TNR_FD_SLOPE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE1, TNR_FD_SLOPE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE1, TNR_FD_SLOPE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE1, TNR_FD_SLOPE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_FD_DEGRA_RATE, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_FD_LFA_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL0, TNR_FD_KERNEL_C0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL0, TNR_FD_KERNEL_C1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL0, TNR_FD_KERNEL_C2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL1, TNR_FD_KERNEL_C3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL1, TNR_FD_KERNEL_C4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL1, TNR_FD_KERNEL_C5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL2, TNR_FD_COEF_SEL0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL3, TNR_FD_COEF_SEL1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL4, TNR_FD_COEF_SEL2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL5, TNR_FD_COEF_SEL3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL6, TNR_FD_COEF_SEL4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL7, TNR_FD_COEF_SEL5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_CONF_FD_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_FD_FILTER_NORMALIZE_INV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE0, TNR_FD_AA_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE0, TNR_FD_AA_RATE_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE0, TNR_FD_AA_RATE_MAX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD1_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD2_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD1_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD2_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD1_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD2_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD1_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD2_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD1_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD2_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD1_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD2_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE4, TNR_FD_SLK_WEIGHT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE4, TNR_FD_SLK_RATE_INV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE0, TNR_GD_SLOPE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE0, TNR_GD_SLOPE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE0, TNR_GD_SLOPE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE1, TNR_GD_SLOPE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE1, TNR_GD_SLOPE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE1, TNR_GD_SLOPE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE2, TNR_GD_DEGRA_RATE, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE2, TNR_GD_UV_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE2, TNR_GD_4DIR_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE0, TNR_GD_VAR0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE0, TNR_GD_VAR1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE1, TNR_GD_VAR2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE1, TNR_GD_VAR3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE2, TNR_GD_VAR4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE2, TNR_GD_VAR5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE3, TNR_CONF_GD_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE4, TNR_GD_EDGE_CENTER_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_UV_R5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_UV_R7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_UV_R9, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_THDC, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_ECRT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE0, TNR_GD_AA_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE0, TNR_GD_AA_RATE_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE0, TNR_GD_AA_RATE_MAX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD1_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD2_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD1_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD2_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD1_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD2_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD1_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD2_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD1_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD2_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD1_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD2_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE4, TNR_GD_SLK_WEIGHT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE4, TNR_GD_SLK_RATE_INV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE0, TNR_MD_SLOPE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE0, TNR_MD_SLOPE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE0, TNR_MD_SLOPE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE1, TNR_MD_SLOPE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE1, TNR_MD_SLOPE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE1, TNR_MD_SLOPE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE2, TNR_MD_DEGRA_RATE, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE2, TNR_MD_UV_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE3, TNR_MD_PR_MLA_WT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE3, TNR_MD_PR_MVP_WT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE3, TNR_MD_AVG_WT, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE4, TNR_MD_AVG_THD, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE4, TNR_MD_AVG_MAX, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE0, TNR_MD_VAR0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE0, TNR_MD_VAR1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE1, TNR_MD_VAR2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE1, TNR_MD_VAR3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE2, TNR_MD_VAR4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE2, TNR_MD_VAR5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE5, TNR_RD_LIMIT_RATE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE5, TNR_RD_LIMIT_RATE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE5, TNR_RD_LIMIT_RATE2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE6, TNR_RD_LIMIT_RATE3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE6, TNR_RD_LIMIT_RATE4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE6, TNR_RD_LIMIT_RATE5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_RD_DEGRA_RATE, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_RD_UV_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE0, TNR_RD_Y_VAR0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE0, TNR_RD_Y_VAR1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE1, TNR_RD_Y_VAR2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE1, TNR_RD_Y_VAR3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE2, TNR_RD_Y_VAR4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE2, TNR_RD_Y_VAR5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE0, TNR_RD_UV_VAR0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE0, TNR_RD_UV_VAR1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE1, TNR_RD_UV_VAR2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE1, TNR_RD_UV_VAR3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE2, TNR_RD_UV_VAR4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE2, TNR_RD_UV_VAR5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_XD_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_XD_THD0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE8, TNR_XD_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE8, TNR_XD_DOWN_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE8, TNR_CONF_MD_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE9, TNR_HD_UV_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE9, TNR_HD_SAD_SHT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_M, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_R, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_A, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_H, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE11, TNR_MD_MEMA_TEXT_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE0, TNR_MD_AA_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE0, TNR_MD_AA_RATE_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE0, TNR_MD_AA_RATE_MAX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD1_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD2_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD1_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD2_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD1_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD2_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD1_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD2_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD1_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD2_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD1_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD2_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_MD_SLK_WEIGHT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_MD_SLK_RATE_INV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_RD_SLK_WEIGHT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_RD_SLK_RATE_INV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA0, TNR_MLA_PR_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA0, TNR_MLA_THD_DFT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA1, TNR_MLA_THD_DFT_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA1, TNR_MLA_THD_DFT_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA1, TNR_MLA_THD_DFT_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA2, TNR_MLA_THD_DFT_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA2, TNR_MLA_THD_DFT_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA2, TNR_MLA_THD_DFT_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP0, TNR_MVP_PR_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP0, TNR_MVP_THD_DFT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP1, TNR_MVP_THD_DFT_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP1, TNR_MVP_THD_DFT_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP1, TNR_MVP_THD_DFT_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP2, TNR_MVP_THD_DFT_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP2, TNR_MVP_THD_DFT_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP2, TNR_MVP_THD_DFT_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION0, TNR_CM_ACCU_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION0, TNR_ACCU_CM_WEIGHT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION1, TNR_ACCU_CM_WEIGHT_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION1, TNR_ACCU_CM_WEIGHT_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION2, TNR_ACCU_CM_WEIGHT_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION2, TNR_ACCU_CM_WEIGHT_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION3, TNR_ACCU_CM_WEIGHT_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION3, TNR_ACCU_CM_WEIGHT_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION, TNR_ACCU_ME_WEIGHT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD0_L_Y_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD0_H_Y_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD1_L_Y_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD1_H_Y_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD0_L_UV_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD0_H_UV_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD1_L_UV_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD1_H_UV_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD0_L_Y_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD0_H_Y_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD1_L_Y_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD1_H_Y_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD0_L_UV_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD0_H_UV_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD1_L_UV_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD1_H_UV_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD0_L_Y_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD0_H_Y_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD1_L_Y_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD1_H_Y_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD0_L_UV_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD0_H_UV_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD1_L_UV_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD1_H_UV_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD0_L_Y_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD0_H_Y_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD1_L_Y_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD1_H_Y_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD0_L_UV_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD0_H_UV_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD1_L_UV_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD1_H_UV_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD0_L_Y_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD0_H_Y_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD1_L_Y_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD1_H_Y_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD0_L_UV_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD0_H_UV_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD1_L_UV_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD1_H_UV_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD0_L_Y_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD0_H_Y_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD1_L_Y_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD1_H_Y_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD0_L_UV_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD0_H_UV_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD1_L_UV_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD1_H_UV_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_MAX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_WT_E, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX8, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING0, TNR_AB_THD_MAX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING1, TNR_PR_THD_MAX0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING1, TNR_PR_THD_MAX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING1, TNR_PR_THD_MAX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING2, TNR_PR_THD_MAX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING2, TNR_PR_THD_MAX4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING2, TNR_PR_THD_MAX5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING3, TNR_PR_THD_MAX6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING3, TNR_PR_THD_MAX7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING3, TNR_PR_THD_MAX8, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING4, TNR_ALPHA_DOWN_RATE_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING4, TNR_ALPHA_DOWN_RATE_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING5, TNR_AB_GF_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING5, TNR_AB_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING5, TNR_AB_WT_E, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING5, TNR_AB_WT_T, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING6, TNR_ACCU_CONSTANT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING6, TNR_ALPHA_CM_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING6, TNR_ALPHA_CM_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_EST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_DOWN_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_TARGET, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_PRECISION, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA1, TNR_DMA_FORCE_ALPHA_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA1, TNR_DMA_FORCE_ALPHA_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA2, TNR_DMA_LB0_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA2, TNR_DMA_LB1_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA3, TNR_DMA_LB2_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA3, TNR_DMA_LB3_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA4, TNR_DMA_LB4_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA4, TNR_DMA_LB5_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA5, TNR_DMA_LB6_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA5, TNR_DMA_LB7_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA6, TNR_DMA_LB8_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA7, TNR_DMA_LB0_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA7, TNR_DMA_LB1_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA8, TNR_DMA_LB2_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA8, TNR_DMA_LB3_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA9, TNR_DMA_LB4_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA9, TNR_DMA_LB5_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA10, TNR_DMA_LB6_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA10, TNR_DMA_LB7_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA11, TNR_DMA_LB8_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA12, TNR_DMA_EDGE_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA12, TNR_DMA_EDGE_INV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA12, TNR_DMA_EDGE_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA13, TNR_DMA_CONF_EDGE_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA13, TNR_DMA_CONF_TEXT_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA14, TNR_DMA_ALPHA_MAX0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA14, TNR_DMA_ALPHA_MAX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA15, TNR_DMA_ALPHA_MAX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA15, TNR_DMA_ALPHA_MAX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA16, TNR_DMA_ALPHA_MAX4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA16, TNR_DMA_ALPHA_MAX5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA17, TNR_DMA_OPT_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA17, TNR_DMA_OPT_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA17, TNR_DMA_OPT_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_WEIGHTING_CONVERSION, TNR_WTC_OPT_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_WEIGHTING_CONVERSION, TNR_WTC_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING0, TNR_STNLM_UV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING0, TNR_STNLM_STD_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING0, TNR_STNLM_STD_MAX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_STD_DOWN_RATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_ALPHA_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_LUMA_THD0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_LUMA_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_LUMA_RATE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_LUMA_RATE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_EDGE_THD0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_EDGE_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_EDGE_RATE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_EDGE_RATE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_STD_THD0_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_STD_THD1_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING4, TNR_STNLM_STD_THD0_C, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING4, TNR_STNLM_STD_THD1_C, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD0_Y_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD1_Y_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD0_C_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD1_C_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD0_Y_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD1_Y_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD0_C_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD1_C_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD0_Y_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD1_Y_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD0_C_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD1_C_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD0_Y_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD1_Y_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD0_C_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD1_C_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD0_Y_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD1_Y_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD0_C_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD1_C_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD0_Y_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD1_Y_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD0_C_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD1_C_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_MUL_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_MUL_MAX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_ARRAY_00, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_ARRAY_01, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_11, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_02, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_12, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_22, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_SCALE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_CANDIDATE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_BM_SHIFT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_33, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_LUMA_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_EDGE_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_EDGE_INVS, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING14, TNR_STNLM_NOISE_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING14, TNR_STNLM_NOISE_T0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING14, TNR_STNLM_NOISE_V0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING15, TNR_STNLM_HIGH_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING15, TNR_STNLM_HIGH_SHIFT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_THD0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_RATE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_RATE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_THD0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_THD1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_RATE0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_RATE1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FALLBACK, TNR_FB_ROLL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FALLBACK, TNR_FB_LE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FALLBACK, TNR_FB_XD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FALLBACK, TNR_FB_BD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FALLBACK, TNR_FB_STNLM, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GUIDE, TNR_GUIDE_DE_T_WT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GUIDE, TNR_GUIDE_DE_G_WT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GUIDE, TNR_GUIDE_AM_FUSE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG1, TNR_UPNR_IMG_Y_BLD_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG1, TNR_UPNR_IMG_Y_BLD_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG1, TNR_UPNR_IMG_Y_BLD_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG2, TNR_UPNR_IMG_Y_BLD_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG2, TNR_UPNR_IMG_Y_BLD_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG2, TNR_UPNR_IMG_Y_BLD_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG3, TNR_UPNR_IMG_C_BLD_S0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG3, TNR_UPNR_IMG_C_BLD_S1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG3, TNR_UPNR_IMG_C_BLD_S2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG4, TNR_UPNR_IMG_C_BLD_S3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG4, TNR_UPNR_IMG_C_BLD_S4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG4, TNR_UPNR_IMG_C_BLD_S5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_A, TNR_RSV_A0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_A, TNR_RSV_A1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_A, TNR_RSV_A2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_A, TNR_RSV_A3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_B, TNR_RSV_B0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_B, TNR_RSV_B1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_B, TNR_RSV_B2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_B, TNR_RSV_B3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_C, TNR_RSV_C0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_C, TNR_RSV_C1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_C, TNR_RSV_C2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_C, TNR_RSV_C3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_D, TNR_RSV_D0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_D, TNR_RSV_D1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_D, TNR_RSV_D2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_D, TNR_RSV_D3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_E, TNR_RSV_E0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_E, TNR_RSV_E1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_E, TNR_RSV_E2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_E, TNR_RSV_E3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_F, TNR_RSV_F0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_F, TNR_RSV_F1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_F, TNR_RSV_F2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_F, TNR_RSV_F3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_G, TNR_RSV_G0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_G, TNR_RSV_G1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_G, TNR_RSV_G2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_G, TNR_RSV_G3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_H, TNR_RSV_H0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_H, TNR_RSV_H1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_H, TNR_RSV_H2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_H, TNR_RSV_H3, 4) \

#endif

// interpolation log
#ifndef SW_TNR_USE_META_BUFFER
  #define FOR_SW_TNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FUS_SS_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_AIMP_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_SWAP_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_SE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EG_4DIR_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RA_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DS_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MVP_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MLA_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_AME_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_DET_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LC_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_SLK_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ER_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_AB_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_BLD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_ONE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_MAX_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_MIN_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_MAX_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_MIN_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_Y5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_RATE_UV5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_INK) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_MAP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_IN1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_IN2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_OUT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_FW_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ITUNE_FW_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_SCALE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_RATIO1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_RATIO2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_RATIO3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_RATIO4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_RATIO5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_THD2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_THD3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_THD4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_THD5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ROLL_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_SCALE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_RATIO0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_RATIO1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_RATIO2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_RATIO3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MS_ACCU_RATIO4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_THD5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_THD5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GDS_RANGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_THD5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MDS_RANGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_THD5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_VAR_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_VAR_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BC_RANGE_DFT_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BC_RATE_INV_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BC_RANGE_DFT_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BC_RATE_INV_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LE_GAMMA_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EG_VAR_SCALE_INDEX_CUR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EG_VAR_SCALE_VALUE_CUR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TNR_EG_VAR_SCALE_RATE_INV_CUR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EG_VAR_SCALE_INDEX_PRE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EG_VAR_SCALE_VALUE_PRE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TNR_EG_VAR_SCALE_RATE_INV_PRE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EG_TD_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EG_EDGE_INTE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EG_EDGE_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EG_EDGE_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_CUR_SCALE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_CUR_SCALE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_CUR_SCALE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_CUR_SCALE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_CUR_SCALE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD0_PRE_SCALE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD1_PRE_SCALE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD2_PRE_SCALE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_THD3_PRE_SCALE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_VAR_UB_PRE_SCALE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EC_LIMIT_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EC_PRE_WEIGHT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EC_CUR_WEIGHT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EC_UV_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_EC_DOWN_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_EC_COEF0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_EC_COEF1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_EC_COEF2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GF_LUMA_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GF_LUMA_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GF_EXP_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GF_EXP_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GF_THD_RATE_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GF_ALP_RATE_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GF_SCALE_DEG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DE_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_SM_DIST_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RG_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RG_STRENGTH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLOPE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_DEGRA_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_LFA_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_KERNEL_C5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_COEF_SEL5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_CONF_FD_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_FILTER_NORMALIZE_INV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_RATE_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_RATE_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD1_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_AA_THD2_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLK_WEIGHT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FD_SLK_RATE_INV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLOPE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_DEGRA_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_UV_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_4DIR_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_VAR5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_CONF_GD_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_EDGE_CENTER_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_UV_R5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_UV_R7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_UV_R9) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_COEF0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_COEF1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_COEF2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MR_GD_COEF3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_MMM_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_MMM_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_MMM_THDC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_MMM_ECRT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_RATE_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_RATE_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD1_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_AA_THD2_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLK_WEIGHT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GD_SLK_RATE_INV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLOPE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_DEGRA_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_UV_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_PR_MLA_WT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_PR_MVP_WT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AVG_WT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AVG_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AVG_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_VAR5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_LIMIT_RATE5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_DEGRA_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_Y_VAR5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_UV_VAR5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_XD_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_XD_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_XD_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_XD_DOWN_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_CONF_MD_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_HD_UV_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_HD_SAD_SHT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_FUSE_RATE_M) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_FUSE_RATE_R) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_FUSE_RATE_A) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_FUSE_RATE_H) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_MEMA_TEXT_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_RATE_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_RATE_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD1_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_AA_THD2_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLK_WEIGHT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MD_SLK_RATE_INV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_SLK_WEIGHT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RD_SLK_RATE_INV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MLA_PR_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MLA_THD_DFT_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MVP_PR_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_MVP_THD_DFT_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_CM_ACCU_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CM_WEIGHT_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_ME_WEIGHT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_Y_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_Y_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_Y_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_Y_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_L_UV_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD0_H_UV_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_L_UV_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_BD_THD1_H_UV_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ER_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ER_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ER_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ER_WT_E) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_LC_THD_MAX8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_SL_THD_MAX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_SL_THD_MAX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_SL_THD_MAX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_SL_THD_MAX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_SL_THD_MAX4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_AB_THD_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_PR_THD_MAX8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_DOWN_RATE_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_DOWN_RATE_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_AB_GF_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_AB_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_AB_WT_E) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_AB_WT_T) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ACCU_CONSTANT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_CM_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_ALPHA_CM_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_STD_EST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_STD_DOWN_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_STD_TARGET) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_STD_PRECISION) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_FORCE_ALPHA_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_FORCE_ALPHA_CLIP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB0_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB1_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB2_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB3_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB4_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB5_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB6_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB7_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB8_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB0_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB1_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB2_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB3_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB4_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB5_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB6_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB7_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_LB8_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_EDGE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_EDGE_INV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_EDGE_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_CONF_EDGE_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_CONF_TEXT_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_ALPHA_MAX5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_OPT_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_OPT_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_DMA_OPT_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_WTC_OPT_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_WTC_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_UV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_DOWN_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_ALPHA_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_LUMA_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_LUMA_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_LUMA_RATE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_LUMA_RATE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_RATE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_RATE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_Y_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_Y_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD0_C_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_STD_THD1_C_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_MUL_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_MUL_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_00) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_01) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_11) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_02) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_12) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_ARRAY_22) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_SCALE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NN_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_CANDIDATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_BM_SHIFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_33) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_LUMA_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_EDGE_INVS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NOISE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NOISE_T0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_NOISE_V0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_SHIFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_RATE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_HIGH_RATE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_SIGN_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_SIGN_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_SIGN_RATE0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_STNLM_SIGN_RATE1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FB_ROLL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FB_LE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FB_XD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FB_BD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_FB_STNLM) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GUIDE_DE_T_WT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GUIDE_DE_G_WT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_GUIDE_AM_FUSE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_Y_BLD_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_UPNR_IMG_C_BLD_S5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_A0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_A1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_A2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_A3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_B0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_B1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_B2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_B3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_C0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_C1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_C2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_C3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_D0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_D1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_D2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_D3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_E0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_E1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_E2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_E3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_F0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_F1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_F2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_F3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_G0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_G1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_G2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_G3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_H0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_H1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_H2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNR_RSV_H3) \

#else
  #define FOR_SW_TNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GENERAL, TNR_FUS_SS_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GENERAL, TNR_AIMP_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GENERAL, TNR_SWAP_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_COMPENSATION, TNR_LE_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_COMPENSATION, TNR_SE_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ESTIMATION, TNR_GF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ESTIMATION, TNR_EG_4DIR_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_RA_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_DS_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_MVP_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_MLA_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_PR_AME_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DETECTION, TNR_PR_DET_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_LC_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_SLK_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_ER_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_AB_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_DMA_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_PR_BLD_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MAPPING, TNR_ALPHA_ONE_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING, TNR_STNLM_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA0, TNR_ALPHA_MAX_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA0, TNR_ALPHA_MIN_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA1, TNR_ALPHA_MAX_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA1, TNR_ALPHA_MIN_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA2, TNR_ALPHA_RATE_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA2, TNR_ALPHA_RATE_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA2, TNR_ALPHA_RATE_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA3, TNR_ALPHA_RATE_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA3, TNR_ALPHA_RATE_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA3, TNR_ALPHA_RATE_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA4, TNR_ALPHA_RATE_UV0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA4, TNR_ALPHA_RATE_UV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA4, TNR_ALPHA_RATE_UV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA5, TNR_ALPHA_RATE_UV3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA5, TNR_ALPHA_RATE_UV4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA5, TNR_ALPHA_RATE_UV5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_INK) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_MAP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_IN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_IN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_OUT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_FW_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ITUNE, TNR_ITUNE_FW_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING0, TNR_MS_ROLL_SCALE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING0, TNR_MS_ROLL_RATIO1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING1, TNR_MS_ROLL_RATIO2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING1, TNR_MS_ROLL_RATIO3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING2, TNR_MS_ROLL_RATIO4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ROLLING2, TNR_MS_ROLL_RATIO5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD0, TNR_MS_ROLL_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD0, TNR_MS_ROLL_THD2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_THD3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_THD4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_THD5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION0, TNR_MS_ACCU_SCALE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION0, TNR_MS_ACCU_RATIO0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION1, TNR_MS_ACCU_RATIO1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION1, TNR_MS_ACCU_RATIO2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION2, TNR_MS_ACCU_RATIO3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MULTISCALE_ACCUMULATION2, TNR_MS_ACCU_RATIO4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD0, TNR_FD_THD0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD0, TNR_FD_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD0, TNR_FD_THD2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD1, TNR_FD_THD3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD1, TNR_FD_THD4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_THRESHOLD1, TNR_FD_THD5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD0, TNR_GD_THD0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD0, TNR_GD_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD0, TNR_GD_THD2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD1, TNR_GD_THD3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD1, TNR_GD_THD4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD1, TNR_GD_THD5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD2, TNR_GD_VAR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_THRESHOLD2, TNR_GDS_RANGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD0, TNR_MD_THD0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD0, TNR_MD_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD0, TNR_MD_THD2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD1, TNR_MD_THD3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD1, TNR_MD_THD4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD1, TNR_MD_THD5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD2, TNR_MD_VAR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_THRESHOLD2, TNR_MDS_RANGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD0, TNR_RD_THD0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD0, TNR_RD_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD0, TNR_RD_THD2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD1, TNR_RD_THD3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD1, TNR_RD_THD4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD1, TNR_RD_THD5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD2, TNR_RD_VAR_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RESIDUE_THRESHOLD2, TNR_RD_VAR_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RANGE_DFT_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RATE_INV_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RANGE_DFT_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RATE_INV_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT3, TNR_LE_GAMMA_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT0, TNR_LE_GAMMA0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT0, TNR_LE_GAMMA1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT1, TNR_LE_GAMMA2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT1, TNR_LE_GAMMA3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT2, TNR_LE_GAMMA4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT2, TNR_LE_GAMMA5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_ENHANCEMENT3, TNR_LE_GAMMA_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE2, TNR_EG_VAR_SCALE_INDEX_CUR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE2, TNR_EG_VAR_SCALE_VALUE_CUR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE2, TNR_EG_VAR_SCALE_RATE_INV_CUR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE3, TNR_EG_VAR_SCALE_INDEX_PRE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE3, TNR_EG_VAR_SCALE_VALUE_PRE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE3, TNR_EG_VAR_SCALE_RATE_INV_PRE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE0, TNR_EG_TD_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE1, TNR_EG_EDGE_INTE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE1, TNR_EG_EDGE_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_TEXTURE_CONFIDENCE1, TNR_EG_EDGE_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD0_CUR_SCALE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD1_CUR_SCALE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD2_CUR_SCALE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD3_CUR_SCALE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD0_CUR_SCALE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD1_CUR_SCALE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD2_CUR_SCALE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD3_CUR_SCALE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD0_CUR_SCALE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD1_CUR_SCALE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD2_CUR_SCALE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD3_CUR_SCALE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD0_CUR_SCALE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD1_CUR_SCALE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD2_CUR_SCALE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD3_CUR_SCALE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD0_CUR_SCALE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD1_CUR_SCALE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD2_CUR_SCALE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD3_CUR_SCALE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD0_CUR_SCALE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD1_CUR_SCALE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD2_CUR_SCALE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD3_CUR_SCALE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB0, TNR_VAR_UB_CUR_SCALE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB0, TNR_VAR_UB_CUR_SCALE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB0, TNR_VAR_UB_CUR_SCALE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB1, TNR_VAR_UB_CUR_SCALE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB1, TNR_VAR_UB_CUR_SCALE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_CUR_UB1, TNR_VAR_UB_CUR_SCALE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE0, TNR_VAR_THD0_PRE_SCALE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE0, TNR_VAR_THD1_PRE_SCALE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE0, TNR_VAR_THD2_PRE_SCALE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE0, TNR_VAR_THD3_PRE_SCALE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE1, TNR_VAR_THD0_PRE_SCALE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE1, TNR_VAR_THD1_PRE_SCALE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE1, TNR_VAR_THD2_PRE_SCALE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE1, TNR_VAR_THD3_PRE_SCALE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE2, TNR_VAR_THD0_PRE_SCALE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE2, TNR_VAR_THD1_PRE_SCALE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE2, TNR_VAR_THD2_PRE_SCALE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE2, TNR_VAR_THD3_PRE_SCALE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE3, TNR_VAR_THD0_PRE_SCALE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE3, TNR_VAR_THD1_PRE_SCALE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE3, TNR_VAR_THD2_PRE_SCALE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE3, TNR_VAR_THD3_PRE_SCALE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE4, TNR_VAR_THD0_PRE_SCALE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE4, TNR_VAR_THD1_PRE_SCALE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE4, TNR_VAR_THD2_PRE_SCALE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE4, TNR_VAR_THD3_PRE_SCALE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD0_PRE_SCALE5, TNR_VAR_THD0_PRE_SCALE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD1_PRE_SCALE5, TNR_VAR_THD1_PRE_SCALE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD2_PRE_SCALE5, TNR_VAR_THD2_PRE_SCALE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_THD3_PRE_SCALE5, TNR_VAR_THD3_PRE_SCALE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE0, TNR_VAR_UB_PRE_SCALE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE1, TNR_VAR_UB_PRE_SCALE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE2, TNR_VAR_UB_PRE_SCALE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE3, TNR_VAR_UB_PRE_SCALE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE4, TNR_VAR_UB_PRE_SCALE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_VAR_UB_PRE_SCALE5, TNR_VAR_UB_PRE_SCALE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_LIMIT_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_PRE_WEIGHT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_CUR_WEIGHT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_UV_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_EC_DOWN_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_MR_EC_COEF0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_MR_EC_COEF1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_MR_EC_COEF2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY0, TNR_GF_LUMA_THD0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY0, TNR_GF_LUMA_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY0, TNR_GF_EXP_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY1, TNR_GF_EXP_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY1, TNR_GF_THD_RATE_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY1, TNR_GF_ALP_RATE_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GLOBAL_FREQUENCY2, TNR_GF_SCALE_DEG) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_DETECTION0, TNR_DE_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_DETECTION0, TNR_SM_DIST_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_DETECTION0, TNR_RG_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_DETECTION0, TNR_RG_STRENGTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE0, TNR_FD_SLOPE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE0, TNR_FD_SLOPE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE0, TNR_FD_SLOPE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE1, TNR_FD_SLOPE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE1, TNR_FD_SLOPE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE1, TNR_FD_SLOPE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_FD_DEGRA_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_FD_LFA_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL0, TNR_FD_KERNEL_C0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL0, TNR_FD_KERNEL_C1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL0, TNR_FD_KERNEL_C2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL1, TNR_FD_KERNEL_C3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL1, TNR_FD_KERNEL_C4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL1, TNR_FD_KERNEL_C5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL2, TNR_FD_COEF_SEL0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL3, TNR_FD_COEF_SEL1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL4, TNR_FD_COEF_SEL2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL5, TNR_FD_COEF_SEL3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL6, TNR_FD_COEF_SEL4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FD_KERNEL7, TNR_FD_COEF_SEL5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_CONF_FD_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_FD_FILTER_NORMALIZE_INV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE0, TNR_FD_AA_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE0, TNR_FD_AA_RATE_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE0, TNR_FD_AA_RATE_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD1_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD2_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD1_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD2_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD1_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD2_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD1_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD2_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD1_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD2_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD1_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD2_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE4, TNR_FD_SLK_WEIGHT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FREQUENCY_ADAPTIVE4, TNR_FD_SLK_RATE_INV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE0, TNR_GD_SLOPE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE0, TNR_GD_SLOPE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE0, TNR_GD_SLOPE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE1, TNR_GD_SLOPE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE1, TNR_GD_SLOPE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE1, TNR_GD_SLOPE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE2, TNR_GD_DEGRA_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE2, TNR_GD_UV_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE2, TNR_GD_4DIR_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE0, TNR_GD_VAR0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE0, TNR_GD_VAR1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE1, TNR_GD_VAR2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE1, TNR_GD_VAR3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE2, TNR_GD_VAR4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GD_VARIANCE2, TNR_GD_VAR5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE3, TNR_CONF_GD_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE4, TNR_GD_EDGE_CENTER_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_UV_R5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_UV_R7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_UV_R9) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_THDC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_ECRT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE0, TNR_GD_AA_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE0, TNR_GD_AA_RATE_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE0, TNR_GD_AA_RATE_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD1_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD2_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD1_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD2_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD1_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD2_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD1_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD2_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD1_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD2_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD1_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD2_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE4, TNR_GD_SLK_WEIGHT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GRADIENT_ADAPTIVE4, TNR_GD_SLK_RATE_INV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE0, TNR_MD_SLOPE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE0, TNR_MD_SLOPE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE0, TNR_MD_SLOPE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE1, TNR_MD_SLOPE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE1, TNR_MD_SLOPE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE1, TNR_MD_SLOPE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE2, TNR_MD_DEGRA_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE2, TNR_MD_UV_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE3, TNR_MD_PR_MLA_WT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE3, TNR_MD_PR_MVP_WT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE3, TNR_MD_AVG_WT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE4, TNR_MD_AVG_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE4, TNR_MD_AVG_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE0, TNR_MD_VAR0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE0, TNR_MD_VAR1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE1, TNR_MD_VAR2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE1, TNR_MD_VAR3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE2, TNR_MD_VAR4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MD_VARIANCE2, TNR_MD_VAR5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE5, TNR_RD_LIMIT_RATE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE5, TNR_RD_LIMIT_RATE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE5, TNR_RD_LIMIT_RATE2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE6, TNR_RD_LIMIT_RATE3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE6, TNR_RD_LIMIT_RATE4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE6, TNR_RD_LIMIT_RATE5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_RD_DEGRA_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_RD_UV_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE0, TNR_RD_Y_VAR0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE0, TNR_RD_Y_VAR1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE1, TNR_RD_Y_VAR2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE1, TNR_RD_Y_VAR3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE2, TNR_RD_Y_VAR4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_Y_VARIANCE2, TNR_RD_Y_VAR5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE0, TNR_RD_UV_VAR0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE0, TNR_RD_UV_VAR1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE1, TNR_RD_UV_VAR2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE1, TNR_RD_UV_VAR3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE2, TNR_RD_UV_VAR4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RD_UV_VARIANCE2, TNR_RD_UV_VAR5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_XD_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_XD_THD0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE8, TNR_XD_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE8, TNR_XD_DOWN_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE8, TNR_CONF_MD_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE9, TNR_HD_UV_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE9, TNR_HD_SAD_SHT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_M) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_R) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_A) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_H) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_DIFFERENCE11, TNR_MD_MEMA_TEXT_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE0, TNR_MD_AA_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE0, TNR_MD_AA_RATE_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE0, TNR_MD_AA_RATE_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD1_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD2_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD1_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD2_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD1_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD2_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD1_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD2_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD1_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD2_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD1_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD2_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_MD_SLK_WEIGHT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_MD_SLK_RATE_INV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_RD_SLK_WEIGHT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_RD_SLK_RATE_INV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA0, TNR_MLA_PR_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA0, TNR_MLA_THD_DFT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA1, TNR_MLA_THD_DFT_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA1, TNR_MLA_THD_DFT_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA1, TNR_MLA_THD_DFT_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA2, TNR_MLA_THD_DFT_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA2, TNR_MLA_THD_DFT_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MLA2, TNR_MLA_THD_DFT_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP0, TNR_MVP_PR_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP0, TNR_MVP_THD_DFT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP1, TNR_MVP_THD_DFT_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP1, TNR_MVP_THD_DFT_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP1, TNR_MVP_THD_DFT_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP2, TNR_MVP_THD_DFT_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP2, TNR_MVP_THD_DFT_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MVP2, TNR_MVP_THD_DFT_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION0, TNR_CM_ACCU_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION0, TNR_ACCU_CM_WEIGHT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION1, TNR_ACCU_CM_WEIGHT_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION1, TNR_ACCU_CM_WEIGHT_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION2, TNR_ACCU_CM_WEIGHT_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION2, TNR_ACCU_CM_WEIGHT_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION3, TNR_ACCU_CM_WEIGHT_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION3, TNR_ACCU_CM_WEIGHT_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_MOTION_ACCUMULATION, TNR_ACCU_ME_WEIGHT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD0_L_Y_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD0_H_Y_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD1_L_Y_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD1_H_Y_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD0_L_UV_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD0_H_UV_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD1_L_UV_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD1_H_UV_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD0_L_Y_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD0_H_Y_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD1_L_Y_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD1_H_Y_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD0_L_UV_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD0_H_UV_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD1_L_UV_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD1_H_UV_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD0_L_Y_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD0_H_Y_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD1_L_Y_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD1_H_Y_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD0_L_UV_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD0_H_UV_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD1_L_UV_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD1_H_UV_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD0_L_Y_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD0_H_Y_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD1_L_Y_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD1_H_Y_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD0_L_UV_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD0_H_UV_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD1_L_UV_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD1_H_UV_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD0_L_Y_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD0_H_Y_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD1_L_Y_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD1_H_Y_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD0_L_UV_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD0_H_UV_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD1_L_UV_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD1_H_UV_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD0_L_Y_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD0_H_Y_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD1_L_Y_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD1_H_Y_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD0_L_UV_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD0_H_UV_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD1_L_UV_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD1_H_UV_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_WT_E) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING0, TNR_AB_THD_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING1, TNR_PR_THD_MAX0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING1, TNR_PR_THD_MAX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING1, TNR_PR_THD_MAX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING2, TNR_PR_THD_MAX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING2, TNR_PR_THD_MAX4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING2, TNR_PR_THD_MAX5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING3, TNR_PR_THD_MAX6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING3, TNR_PR_THD_MAX7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING3, TNR_PR_THD_MAX8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING4, TNR_ALPHA_DOWN_RATE_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING4, TNR_ALPHA_DOWN_RATE_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING5, TNR_AB_GF_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING5, TNR_AB_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING5, TNR_AB_WT_E) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING5, TNR_AB_WT_T) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING6, TNR_ACCU_CONSTANT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING6, TNR_ALPHA_CM_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_ALPHA_MAPPING6, TNR_ALPHA_CM_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_EST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_DOWN_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_TARGET) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_PRECISION) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA1, TNR_DMA_FORCE_ALPHA_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA1, TNR_DMA_FORCE_ALPHA_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA2, TNR_DMA_LB0_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA2, TNR_DMA_LB1_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA3, TNR_DMA_LB2_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA3, TNR_DMA_LB3_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA4, TNR_DMA_LB4_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA4, TNR_DMA_LB5_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA5, TNR_DMA_LB6_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA5, TNR_DMA_LB7_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA6, TNR_DMA_LB8_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA7, TNR_DMA_LB0_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA7, TNR_DMA_LB1_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA8, TNR_DMA_LB2_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA8, TNR_DMA_LB3_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA9, TNR_DMA_LB4_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA9, TNR_DMA_LB5_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA10, TNR_DMA_LB6_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA10, TNR_DMA_LB7_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA11, TNR_DMA_LB8_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA12, TNR_DMA_EDGE_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA12, TNR_DMA_EDGE_INV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA12, TNR_DMA_EDGE_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA13, TNR_DMA_CONF_EDGE_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA13, TNR_DMA_CONF_TEXT_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA14, TNR_DMA_ALPHA_MAX0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA14, TNR_DMA_ALPHA_MAX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA15, TNR_DMA_ALPHA_MAX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA15, TNR_DMA_ALPHA_MAX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA16, TNR_DMA_ALPHA_MAX4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA16, TNR_DMA_ALPHA_MAX5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA17, TNR_DMA_OPT_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA17, TNR_DMA_OPT_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_DYNAMIC_ALPHA17, TNR_DMA_OPT_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_WEIGHTING_CONVERSION, TNR_WTC_OPT_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_WEIGHTING_CONVERSION, TNR_WTC_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING0, TNR_STNLM_UV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING0, TNR_STNLM_STD_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING0, TNR_STNLM_STD_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_STD_DOWN_RATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_ALPHA_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_LUMA_THD0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_LUMA_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_LUMA_RATE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_LUMA_RATE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_EDGE_THD0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_EDGE_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_EDGE_RATE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_EDGE_RATE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_STD_THD0_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_STD_THD1_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING4, TNR_STNLM_STD_THD0_C) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING4, TNR_STNLM_STD_THD1_C) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD0_Y_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD1_Y_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD0_C_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD1_C_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD0_Y_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD1_Y_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD0_C_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD1_C_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD0_Y_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD1_Y_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD0_C_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD1_C_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD0_Y_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD1_Y_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD0_C_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD1_C_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD0_Y_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD1_Y_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD0_C_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD1_C_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD0_Y_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD1_Y_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD0_C_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD1_C_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_MUL_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_MUL_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_ARRAY_00) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_ARRAY_01) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_11) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_02) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_12) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_22) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_SCALE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_CANDIDATE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_BM_SHIFT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_33) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_LUMA_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_EDGE_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_EDGE_INVS) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING14, TNR_STNLM_NOISE_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING14, TNR_STNLM_NOISE_T0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING14, TNR_STNLM_NOISE_V0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING15, TNR_STNLM_HIGH_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING15, TNR_STNLM_HIGH_SHIFT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_THD0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_RATE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_RATE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_THD0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_THD1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_RATE0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_RATE1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FALLBACK, TNR_FB_ROLL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FALLBACK, TNR_FB_LE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FALLBACK, TNR_FB_XD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FALLBACK, TNR_FB_BD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_FALLBACK, TNR_FB_STNLM) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GUIDE, TNR_GUIDE_DE_T_WT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GUIDE, TNR_GUIDE_DE_G_WT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_GUIDE, TNR_GUIDE_AM_FUSE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG1, TNR_UPNR_IMG_Y_BLD_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG1, TNR_UPNR_IMG_Y_BLD_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG1, TNR_UPNR_IMG_Y_BLD_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG2, TNR_UPNR_IMG_Y_BLD_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG2, TNR_UPNR_IMG_Y_BLD_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG2, TNR_UPNR_IMG_Y_BLD_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG3, TNR_UPNR_IMG_C_BLD_S0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG3, TNR_UPNR_IMG_C_BLD_S1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG3, TNR_UPNR_IMG_C_BLD_S2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG4, TNR_UPNR_IMG_C_BLD_S3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG4, TNR_UPNR_IMG_C_BLD_S4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_UPNR_IMG4, TNR_UPNR_IMG_C_BLD_S5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_A, TNR_RSV_A0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_A, TNR_RSV_A1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_A, TNR_RSV_A2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_A, TNR_RSV_A3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_B, TNR_RSV_B0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_B, TNR_RSV_B1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_B, TNR_RSV_B2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_B, TNR_RSV_B3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_C, TNR_RSV_C0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_C, TNR_RSV_C1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_C, TNR_RSV_C2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_C, TNR_RSV_C3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_D, TNR_RSV_D0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_D, TNR_RSV_D1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_D, TNR_RSV_D2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_D, TNR_RSV_D3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_E, TNR_RSV_E0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_E, TNR_RSV_E1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_E, TNR_RSV_E2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_E, TNR_RSV_E3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_F, TNR_RSV_F0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_F, TNR_RSV_F1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_F, TNR_RSV_F2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_F, TNR_RSV_F3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_G, TNR_RSV_G0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_G, TNR_RSV_G1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_G, TNR_RSV_G2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_G, TNR_RSV_G3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_H, TNR_RSV_H0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_H, TNR_RSV_H1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_H, TNR_RSV_H2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_TNR_RSV_H, TNR_RSV_H3) \

#endif

template <class T>
MVOID Smooth_SW_TNR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_swtnr_Param const& rUpperLowerSW_TNR,
    isp_swtnr_Param const& rLowerLowerSW_TNR,
    isp_swtnr_Param const& rUpperUpperSW_TNR,
    isp_swtnr_Param const& rLowerUpperSW_TNR,
    T& rSmoothSW_TNR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SW_TNR settings for upper ISO, lower Zoom
    // SW_TNR settings for lower ISO, lower Zoom
    // SW_TNR settings for upper ISO, upper Zoom
    // SW_TNR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SW_TNR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_swtnr.enable", 0);

    INTER_LOG_IF(DB_enable_SW_TNR,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_SW_TNR, \
        "[%s()] u4RealZoom: %d, u4UpperZoom = %d, u4LowerZoom = %d\n", \
        __FUNCTION__, \
        u4RealZoom, \
        u4UpperZoom, \
        u4LowerZoom);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;
    double RATIO_Zoom_lo = 0.0;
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

    if (u4RealZoom <= u4LowerZoom) {
        RATIO_Zoom_lo = 1.0;
    } else if (u4RealZoom >= u4UpperZoom) {
        RATIO_Zoom_lo = 0.0;
    } else {
        RATIO_Zoom_lo = static_cast<double>(u4UpperZoom - u4RealZoom) /
          static_cast<double>(u4UpperZoom - u4LowerZoom);
    }

    RATIO_Zoom_up = 1.0 - RATIO_Zoom_lo;

    FOR_SW_TNR_ELEMENTS_INTPL(rSmoothSW_TNR, \
      rLowerLowerSW_TNR, rUpperLowerSW_TNR, \
      rLowerUpperSW_TNR, rUpperUpperSW_TNR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_SW_TNR != 0) {
      FOR_SW_TNR_ELEMENTS_LOG(rSmoothSW_TNR, \
        rLowerLowerSW_TNR, rUpperLowerSW_TNR, \
        rLowerUpperSW_TNR, rUpperUpperSW_TNR, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_SW_TNR)
    }
}

#ifndef SW_TNR_USE_META_BUFFER
template MVOID Smooth_SW_TNR<isp_swtnr_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_swtnr_Param const& rUpperLowerSW_TNR,
    isp_swtnr_Param const& rLowerLowerSW_TNR,
    isp_swtnr_Param const& rUpperUpperSW_TNR,
    isp_swtnr_Param const& rLowerUpperSW_TNR,
    isp_swtnr_Param& rSmoothSW_TNR);
#else
SMOOTH_SW_TNR_META_TEMPLATE
#endif
