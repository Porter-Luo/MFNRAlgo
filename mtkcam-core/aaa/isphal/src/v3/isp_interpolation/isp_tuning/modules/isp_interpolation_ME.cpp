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
#define FOR_FW_MM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_GYRO_MV_TO_HMGF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_INL_VAR_NONCONF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_GYRO_MODE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_FMB_BLK_LVL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_X0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_MEAN_MV_VAR_MULTI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_RANSAC_ITER_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_RANSAC_ITER_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_RANSAC_STOP_INL_RTO_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_STILL_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_RANSAC_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_REPEC_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_CNT_LX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_CNT_LX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_CNT_HX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_CNT_HX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_RTO_LX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_RTO_LX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_RTO_HX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_RTO_HX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_MM_INL_VAR_X0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_MM_INL_VAR_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_GYRO_STILL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_GYRO_MATCH_CLUSTER_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_MM_RSV0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_MM_RSV1, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_EIS_STILL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_EIS_MATCH_CLUSTER_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_EIS_MV_TO_HMGF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_MM_EIS_MODE_EN, 5) \


// interpolation log
#define FOR_FW_MM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_GYRO_MV_TO_HMGF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_INL_VAR_NONCONF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_GYRO_MODE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_FMB_BLK_LVL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_X0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_ROUGH_MV_DIFF_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_OR_MEAN_MV_VAR_MULTI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_RANSAC_ITER_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_RANSAC_ITER_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_RANSAC_STOP_INL_RTO_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_STILL_HMGF_INL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_RANSAC_HMGF_INL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_REPEC_HMGF_INL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_CNT_LX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_CNT_LX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_CNT_HX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_CNT_HX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_RTO_LX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_RTO_LX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_RTO_HX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_CONF_INLIER_RTO_HX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_MM_INL_VAR_X0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_MM_INL_VAR_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_GYRO_STILL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_GYRO_MATCH_CLUSTER_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_MM_RSV0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_MM_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_EIS_STILL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_EIS_MATCH_CLUSTER_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_MM_EIS_MV_TO_HMGF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_MM_EIS_MODE_EN) \


MVOID Smooth_FW_MM(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwmm_Param const& rUpperLowerFW_MM,
    isp_fwmm_Param const& rLowerLowerFW_MM,
    isp_fwmm_Param const& rUpperUpperFW_MM,
    isp_fwmm_Param const& rLowerUpperFW_MM,
    isp_fwmm_Param& rSmoothFW_MM) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_MM settings for upper ISO, lower Zoom
    // FW_MM settings for lower ISO, lower Zoom
    // FW_MM settings for upper ISO, upper Zoom
    // FW_MM settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_MM =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwmm.enable", 0);

    INTER_LOG_IF(DB_enable_FW_MM,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_FW_MM, \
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

    FOR_FW_MM_ELEMENTS_INTPL(rSmoothFW_MM, \
      rLowerLowerFW_MM, rUpperLowerFW_MM, \
      rLowerUpperFW_MM, rUpperUpperFW_MM, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_MM != 0) {
    FOR_FW_MM_ELEMENTS_LOG(rSmoothFW_MM, \
      rLowerLowerFW_MM, rUpperLowerFW_MM, \
      rLowerUpperFW_MM, rUpperUpperFW_MM, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_MM)
    }
}

// interpolation core
#define FOR_FW_ME_CFG_BI_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SLK_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_FNL_MV_FLT_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_SAD_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_MV_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_HARRIS_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_MV_EDGE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_MV_FLT_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_RM_OTL_BYPASS, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_DLT_BYPASS, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_LPF_BYPASS, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_LPF_STC_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_FORCE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_FORCE_VAL, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_ZERO_CANDIDATE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_AVGE_CANDIDATE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_HIER_CANDIDATE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MV_PNLTY_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_ADAPTIVE_ZERO_PNLTY_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_ADAPTIVE_AVGE_PNLTY_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_ADAPTIVE_TEMP_PNLTY_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_ADAPTIVE_RAND_PNLTY_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_ADAPTIVE_HIER_PNLTY_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_COST_VAR_THL_SHIFT, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_COST_VAR_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_COST_VAR_STP, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_VAR_COR_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_EDGE_PENLTY_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_SAD_COR_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_AC_SAD_COR_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_CENSUS_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_RAND_SAD_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_RND_GAIN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_RND_PENLTY_HARRIS_WT, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_AVG_PENLTY_CTRL_DIST, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_AVG_PENLTY_CTRL_FLAT, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_AVG_1ST_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_AVG_2ND_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_TMPR_SAD_GAIN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_TMPR_SAD_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_TMPR_2ND_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_HIER_SAD_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_HIER_GAIN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_MVPNLTY_SEL, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_MVPNLTY_CLIP_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_MVPNLTY_CLIP_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_COST_VAR_THL_SHIFT, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_COST_VAR_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_COST_VAR_STP, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_VAR_COR_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_EDGE_PENLTY_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_SAD_COR_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_AC_SAD_COR_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_CENSUS_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_RAND_SAD_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_RND_GAIN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_RND_PENLTY_HARRIS_WT, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_AVG_PENLTY_CTRL_DIST, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_AVG_PENLTY_CTRL_FLAT, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_AVG_1ST_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_AVG_2ND_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_TMPR_SAD_GAIN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_TMPR_SAD_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_TMPR_2ND_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_MVPNLTY_SEL, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_MVPNLTY_CLIP_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_MVPNLTY_CLIP_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_MV_AVGCAND_DIFF_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_MV_RAND_X_GAIN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_MV_RAND_Y_GAIN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_VER_SRCH_RNG, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_HOR_SRCH_RNG, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_VER_SRCH_RNG, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_HOR_SRCH_RNG, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MVP_MMG_VER_SRCH_RNG, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MVP_MMG_HOR_SRCH_RNG, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_FMB_HIER_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MV_CLUSTER_THD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_FLAT_SCORE, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_OUTLIER_VAL, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_OUTLIER_SCOREX0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_OUTLIER_SCOREY0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_INLIER_SCOREX0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_INLIER_SCOREY0, 5) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_B, 5, 1024) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_B_X0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_B_Y0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_C1_X0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_C2_X0, 5) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_C1, 5, 1024) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_C1_Y0, 5) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_C2, 5, 1024) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_C2_Y0, 5) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_CSCORE, 5, 1024) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_D, 5, 1024) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_D_Y0, 5) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_DSCORE, 5, 1024) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_WD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_TH, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD1, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD2, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD3, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD4, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD5, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_COP_THD0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_COP_THD1, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_COP_THD2, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_MV_TH, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_MV_STEP, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_OLT_CNT_TH, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_OLT_IDX_TH, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_DIL_CNT_TH, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_DIL_DST2ADJ_TH, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_DIL_DST1ADJ_TH, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_IDX2VAL_OFS, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_IDX2VAL_SLP, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_FRM_LEV_HAR_THD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_FRM_LEV_FMB_THD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_FRM_LEV_MV_VAR_THD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_HARRIS_OFS, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MVIDX_BLD_WEIGHT, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_1, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_2, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_3, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_4, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_5, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_6, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_7, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_8, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_9, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_10, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_11, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_12, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_13, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_14, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_15, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_16, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_SAD_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_SAD_STEP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_SAD_MVVAR_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CONF_SAD_DOG, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SAD_STEP_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SAD_STEP_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SAD_STEP_THD2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SAD_STEP_THD3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SAD_STEP_THD4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SAD_THD0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SAD_THD1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SAD_THD2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SAD_THD3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_SAD_THD4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MV_BLD_HAR_TH0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MV_BLD_HAR_TH1, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MV_MIN_MVFLT_WT, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_00, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_01, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_02, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_03, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_04, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_05, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_06, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_07, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_08, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_PNLTY_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L0_HARRIS_K, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_ZERO_SAD_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_TCY_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_LOG2, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_64, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_128, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_192, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_256, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_32, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_64, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_96, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_128, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_160, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_192, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_224, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_STILL_RGN_DENOISE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_EDGE_MATCH_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_PNLTY_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_L1_HARRIS_K, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_ZERO_SAD_PENLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_TCY_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_LOG2, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_64, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_128, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_192, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_256, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_32, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_64, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_96, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_128, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_160, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_192, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_224, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_STILL_RGN_DENOISE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_EDGE_MATCH_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_CLUSTER_FMB_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MV_PNLTY_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MMG_CAND_PNLTY, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_GLB_CONF_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_PNLTY_CLIP_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MMG_SLK_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_MMG_SLK_X0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_MV_THD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV8, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV9, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV10, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV11, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV12, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV13, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CFG_RSV0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CFG_RSV1, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CFG_RSV2, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CFG_RSV3, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_CFG_RSV4, 5) \


// interpolation log
#define FOR_FW_ME_CFG_BI_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SLK_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_FNL_MV_FLT_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_SAD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_MV_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_HARRIS_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_MV_EDGE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_MV_FLT_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_RM_OTL_BYPASS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_DLT_BYPASS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_LPF_BYPASS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_LPF_STC_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_FORCE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_FORCE_VAL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_ZERO_CANDIDATE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_AVGE_CANDIDATE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_HIER_CANDIDATE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MV_PNLTY_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_ADAPTIVE_ZERO_PNLTY_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_ADAPTIVE_AVGE_PNLTY_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_ADAPTIVE_TEMP_PNLTY_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_ADAPTIVE_RAND_PNLTY_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_ADAPTIVE_HIER_PNLTY_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_COST_VAR_THL_SHIFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_COST_VAR_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_COST_VAR_STP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_VAR_COR_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_EDGE_PENLTY_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_SAD_COR_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_AC_SAD_COR_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_CENSUS_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_RAND_SAD_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_RND_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_RND_PENLTY_HARRIS_WT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_AVG_PENLTY_CTRL_DIST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_AVG_PENLTY_CTRL_FLAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_AVG_1ST_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_AVG_2ND_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_TMPR_SAD_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_TMPR_SAD_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_TMPR_2ND_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_HIER_SAD_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_HIER_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_MVPNLTY_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_MVPNLTY_CLIP_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_MVPNLTY_CLIP_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_COST_VAR_THL_SHIFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_COST_VAR_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_COST_VAR_STP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_VAR_COR_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_EDGE_PENLTY_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_SAD_COR_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_AC_SAD_COR_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_CENSUS_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_RAND_SAD_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_RND_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_RND_PENLTY_HARRIS_WT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_AVG_PENLTY_CTRL_DIST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_AVG_PENLTY_CTRL_FLAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_AVG_1ST_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_AVG_2ND_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_TMPR_SAD_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_TMPR_SAD_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_TMPR_2ND_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_MVPNLTY_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_MVPNLTY_CLIP_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_MVPNLTY_CLIP_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_MV_AVGCAND_DIFF_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_MV_RAND_X_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_MV_RAND_Y_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_VER_SRCH_RNG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_HOR_SRCH_RNG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_VER_SRCH_RNG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_HOR_SRCH_RNG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MVP_MMG_VER_SRCH_RNG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MVP_MMG_HOR_SRCH_RNG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_FMB_HIER_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MV_CLUSTER_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_FLAT_SCORE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_OUTLIER_VAL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_OUTLIER_SCOREX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_OUTLIER_SCOREY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_INLIER_SCOREX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_INLIER_SCOREY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_B) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_B_X0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_B_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_C1_X0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_C2_X0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_C1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_C1_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_C2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_C2_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_CSCORE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_D) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MMG_LCNF_D_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_LCNF_SLOPE_DSCORE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_WD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_EXT_THD5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_COP_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_COP_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MV_BLK_EDGE_COP_THD2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_MV_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_MV_STEP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_OLT_CNT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_OLT_IDX_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_DIL_CNT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_DIL_DST2ADJ_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_DIL_DST1ADJ_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_IDX2VAL_OFS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_IDX2VAL_SLP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_FRM_LEV_HAR_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_FRM_LEV_FMB_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_FRM_LEV_MV_VAR_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_HARRIS_OFS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_MVIDX_BLD_WEIGHT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_9) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_10) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_11) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_12) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_13) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_14) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_15) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_HARRIS_LUT_16) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_SAD_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_SAD_STEP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_CONF_SAD_MVVAR_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CONF_SAD_DOG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SAD_STEP_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SAD_STEP_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SAD_STEP_THD2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SAD_STEP_THD3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SAD_STEP_THD4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SAD_THD0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SAD_THD1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SAD_THD2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SAD_THD3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_SAD_THD4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MV_BLD_HAR_TH0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MV_BLD_HAR_TH1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MV_MIN_MVFLT_WT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_00) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_01) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_02) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_03) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_04) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_05) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_06) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_07) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_BLD_SLF_WT_08) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_PNLTY_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L0_HARRIS_K) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_ZERO_SAD_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_TCY_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_LOG2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_64) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_128) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_192) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_VAR_SLK_256) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_32) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_64) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_96) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_128) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_160) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_192) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_224) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_RESP_SLK_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_STILL_RGN_DENOISE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L0_BLK_DENOISE_EDGE_MATCH_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_PNLTY_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_L1_HARRIS_K) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_ZERO_SAD_PENLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_TCY_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_LOG2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_64) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_128) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_192) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_VAR_SLK_256) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_32) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_64) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_96) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_128) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_160) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_192) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_224) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_RESP_SLK_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_STILL_RGN_DENOISE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_L1_BLK_DENOISE_EDGE_MATCH_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MV_CLUSTER_FMB_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MV_PNLTY_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MMG_CAND_PNLTY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_GLB_CONF_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_PNLTY_CLIP_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MMG_SLK_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_MMG_SLK_X0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_MV_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV9) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV10) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV11) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV12) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_MMG_MATCH_SAD_THD_LV13) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CFG_RSV0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CFG_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CFG_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CFG_RSV3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_CFG_RSV4) \


MVOID Smooth_FW_ME_CFG_BI(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwmecfgbi_Param const& rUpperLowerFW_ME_CFG_BI,
    isp_fwmecfgbi_Param const& rLowerLowerFW_ME_CFG_BI,
    isp_fwmecfgbi_Param const& rUpperUpperFW_ME_CFG_BI,
    isp_fwmecfgbi_Param const& rLowerUpperFW_ME_CFG_BI,
    isp_fwmecfgbi_Param& rSmoothFW_ME_CFG_BI) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_ME_CFG_BI settings for upper ISO, lower Zoom
    // FW_ME_CFG_BI settings for lower ISO, lower Zoom
    // FW_ME_CFG_BI settings for upper ISO, upper Zoom
    // FW_ME_CFG_BI settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_ME_CFG_BI =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwmecfgbi.enable", 0);

    INTER_LOG_IF(DB_enable_FW_ME_CFG_BI,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_FW_ME_CFG_BI, \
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

    FOR_FW_ME_CFG_BI_ELEMENTS_INTPL(rSmoothFW_ME_CFG_BI, \
      rLowerLowerFW_ME_CFG_BI, rUpperLowerFW_ME_CFG_BI, \
      rLowerUpperFW_ME_CFG_BI, rUpperUpperFW_ME_CFG_BI, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_ME_CFG_BI != 0) {
    FOR_FW_ME_CFG_BI_ELEMENTS_LOG(rSmoothFW_ME_CFG_BI, \
      rLowerLowerFW_ME_CFG_BI, rUpperLowerFW_ME_CFG_BI, \
      rLowerUpperFW_ME_CFG_BI, rUpperUpperFW_ME_CFG_BI, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_ME_CFG_BI)
    }
}

// interpolation core
#define FOR_FW_ME_CFG_BS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_RESP_THL_1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_RESP_THL_2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_DS16_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_BLK_LVL_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_RESP_SHIFT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_RESP_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_CENSUS_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_CENSUS_OFST, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_RESP_THL_1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_RESP_THL_2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_DS16_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_BLK_LVL_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_RESP_SHIFT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_RESP_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_CENSUS_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_CENSUS_OFST, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_RESP_THL_1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_RESP_THL_2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_DS16_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_BLK_LVL_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_RESP_SHIFT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_RESP_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_CENSUS_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_CENSUS_OFST, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_RESP_THL_1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_RESP_THL_2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_DS16_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_BLK_LVL_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_RESP_SHIFT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_RESP_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_CENSUS_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_CENSUS_OFST, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_RESP_THL_1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_RESP_THL_2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_DS16_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_BLK_LVL_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_RESP_SHIFT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_RESP_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_CENSUS_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_CENSUS_OFST, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_LUMA_CMPS_FUNC, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_LUMA_CMPS_COR_QUARTER, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_LUMA_CMPS_WT_BIN_TH1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_LUMA_CMPS_WT_BIN_TH2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_MV_SORT_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_MV_CAND_NUM_UP, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_MV_MED_NZBLK_SEL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_SAD2MVP_ANTINOISE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_HARRIS_CORN_FORCE, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_FORCE_HARRIS_RESP_VALUE, 2, 131072) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_VARIANCE_FORCE, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_FORCE_VARIANCE_VALUE, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CORNER_LEVEL_FORCE, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_FORCE_CORNER_LEVEL_VALUE, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_STILL_REGION_FORCE, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_FORCE_STILRGN_FCTR_VALUE, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_COST_APL_THL_APPLY, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_COST_APL_STP_APPLY, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_COST_APL_THL_NAPPLY, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_COST_APL_STP_NAPPLY, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_COST_APL_APPLY_WT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_SAD_BLENDING_FORCE_MODE, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_SAD_BLENDING_FORCE_WT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L0_RNDTBL_H1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L0_RNDTBL_H2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L0_RNDTBL_H3, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L0_RNDTBL_H4, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L0_RNDTBL_H5, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L0_RNDTBL_V1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L0_RNDTBL_V2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L0_RNDTBL_V3, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L0_RNDTBL_V4, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L0_RNDTBL_V5, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_L0_MV_AVGCAND_DIFF_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_L0_MV_RAND_X_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_L0_MV_RAND_Y_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L1_RNDTBL_H1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L1_RNDTBL_H2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L1_RNDTBL_H3, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L1_RNDTBL_H4, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L1_RNDTBL_H5, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L1_RNDTBL_V1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L1_RNDTBL_V2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L1_RNDTBL_V3, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L1_RNDTBL_V4, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_L1_RNDTBL_V5, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_L0_SAD_SUM_DENOISE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_L0_AC_SAD_SUM_DENOISE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_L1_SAD_SUM_DENOISE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_L1_AC_SAD_SUM_DENOISE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_GMM_NORMAL_TRANSLATION_BLEND_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_GMM_NORMAL_EN, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_GMM_NORMAL_TRANSLATION_MVX, 2, 2048) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_GMM_NORMAL_TRANSLATION_MVY, 2, 512) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_GMM_NORMAL_TRANSLATION_BLEND_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_GMM_NORMAL_BLENDING_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_NORMAL_MV_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_NORMAL_MV_BLK_EDGE_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_NORMAL_MV_FIL_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_NORMAL_SAD_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_GMM_FORCE0_TRANSLATION_BLEND_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_GMM_FORCE0_EN, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_GMM_FORCE0_TRANSLATION_MVX, 2, 2048) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_GMM_FORCE0_TRANSLATION_MVY, 2, 512) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_GMM_FORCE0_TRANSLATION_BLEND_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_GMM_FORCE0_BLENDING_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_FORCE0_MV_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_FORCE0_MV_BLK_EDGE_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_FORCE0_MV_FIL_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_FORCE0_SAD_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_GMM_MMGMV_TRANSLATION_BLEND_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_GMM_MMGMV_EN, 2) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_GMM_MMGMV_TRANSLATION_MVX, 2, 2048) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, \
    FWME_GMM_MMGMV_TRANSLATION_MVY, 2, 512) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_GMM_MMGMV_TRANSLATION_BLEND_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_GMM_MMGMV_BLENDING_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_MMGMV_MV_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_MMGMV_MV_BLK_EDGE_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_MMGMV_MV_FIL_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_MMGMV_SAD_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FWME_CONF_MV_FIL_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FWME_CONF_MV_FIL_STEP, 2) \


// interpolation log
#define FOR_FW_ME_CFG_BS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_RESP_THL_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_RESP_THL_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_DS16_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_BLK_LVL_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_RESP_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_RESP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_CENSUS_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_FMB_CENSUS_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L0_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV1_L1_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_RESP_THL_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_RESP_THL_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_DS16_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_BLK_LVL_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_RESP_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_RESP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_CENSUS_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_FMB_CENSUS_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L0_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV2_L1_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_RESP_THL_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_RESP_THL_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_DS16_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_BLK_LVL_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_RESP_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_RESP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_CENSUS_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_FMB_CENSUS_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L0_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV3_L1_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_RESP_THL_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_RESP_THL_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_DS16_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_BLK_LVL_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_RESP_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_RESP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_CENSUS_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_FMB_CENSUS_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L0_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV4_L1_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_RESP_THL_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_RESP_THL_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_DS16_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_BLK_LVL_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_RESP_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_RESP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_CENSUS_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_FMB_CENSUS_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L0_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_TCY_LV5_L1_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_LUMA_CMPS_FUNC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_LUMA_CMPS_COR_QUARTER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_LUMA_CMPS_WT_BIN_TH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_LUMA_CMPS_WT_BIN_TH2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_MV_SORT_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_MV_CAND_NUM_UP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_MV_MED_NZBLK_SEL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_SAD2MVP_ANTINOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_HARRIS_CORN_FORCE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_FORCE_HARRIS_RESP_VALUE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_VARIANCE_FORCE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_FORCE_VARIANCE_VALUE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CORNER_LEVEL_FORCE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_FORCE_CORNER_LEVEL_VALUE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_STILL_REGION_FORCE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_FORCE_STILRGN_FCTR_VALUE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_COST_APL_THL_APPLY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_COST_APL_STP_APPLY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_COST_APL_THL_NAPPLY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_COST_APL_STP_NAPPLY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_COST_APL_APPLY_WT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_SAD_BLENDING_FORCE_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_SAD_BLENDING_FORCE_WT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L0_RNDTBL_H1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L0_RNDTBL_H2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L0_RNDTBL_H3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L0_RNDTBL_H4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L0_RNDTBL_H5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L0_RNDTBL_V1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L0_RNDTBL_V2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L0_RNDTBL_V3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L0_RNDTBL_V4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L0_RNDTBL_V5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_L0_MV_AVGCAND_DIFF_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_L0_MV_RAND_X_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_L0_MV_RAND_Y_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L1_RNDTBL_H1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L1_RNDTBL_H2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L1_RNDTBL_H3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L1_RNDTBL_H4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L1_RNDTBL_H5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L1_RNDTBL_V1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L1_RNDTBL_V2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L1_RNDTBL_V3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L1_RNDTBL_V4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_L1_RNDTBL_V5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_L0_SAD_SUM_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_L0_AC_SAD_SUM_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_L1_SAD_SUM_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_L1_AC_SAD_SUM_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_NORMAL_TRANSLATION_BLEND_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_GMM_NORMAL_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_NORMAL_TRANSLATION_MVX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_NORMAL_TRANSLATION_MVY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_NORMAL_TRANSLATION_BLEND_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_NORMAL_BLENDING_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_NORMAL_MV_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_NORMAL_MV_BLK_EDGE_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_NORMAL_MV_FIL_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_NORMAL_SAD_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_FORCE0_TRANSLATION_BLEND_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_GMM_FORCE0_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_FORCE0_TRANSLATION_MVX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_FORCE0_TRANSLATION_MVY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_FORCE0_TRANSLATION_BLEND_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_FORCE0_BLENDING_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_FORCE0_MV_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_FORCE0_MV_BLK_EDGE_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_FORCE0_MV_FIL_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_FORCE0_SAD_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_MMGMV_TRANSLATION_BLEND_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_GMM_MMGMV_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_MMGMV_TRANSLATION_MVX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_MMGMV_TRANSLATION_MVY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_MMGMV_TRANSLATION_BLEND_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_GMM_MMGMV_BLENDING_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_MMGMV_MV_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_MMGMV_MV_BLK_EDGE_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_MMGMV_MV_FIL_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_MMGMV_SAD_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FWME_CONF_MV_FIL_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FWME_CONF_MV_FIL_STEP) \


MVOID Smooth_FW_ME_CFG_BS(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwmecfgbs_Param const& rUpperLowerFW_ME_CFG_BS,
    isp_fwmecfgbs_Param const& rLowerLowerFW_ME_CFG_BS,
    isp_fwmecfgbs_Param const& rUpperUpperFW_ME_CFG_BS,
    isp_fwmecfgbs_Param const& rLowerUpperFW_ME_CFG_BS,
    isp_fwmecfgbs_Param& rSmoothFW_ME_CFG_BS) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_ME_CFG_BS settings for upper ISO, lower Zoom
    // FW_ME_CFG_BS settings for lower ISO, lower Zoom
    // FW_ME_CFG_BS settings for upper ISO, upper Zoom
    // FW_ME_CFG_BS settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_ME_CFG_BS =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwmecfgbs.enable", 0);

    INTER_LOG_IF(DB_enable_FW_ME_CFG_BS,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_FW_ME_CFG_BS, \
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

    FOR_FW_ME_CFG_BS_ELEMENTS_INTPL(rSmoothFW_ME_CFG_BS, \
      rLowerLowerFW_ME_CFG_BS, rUpperLowerFW_ME_CFG_BS, \
      rLowerUpperFW_ME_CFG_BS, rUpperUpperFW_ME_CFG_BS, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_ME_CFG_BS != 0) {
    FOR_FW_ME_CFG_BS_ELEMENTS_LOG(rSmoothFW_ME_CFG_BS, \
      rLowerLowerFW_ME_CFG_BS, rUpperLowerFW_ME_CFG_BS, \
      rLowerUpperFW_ME_CFG_BS, rUpperUpperFW_ME_CFG_BS, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_ME_CFG_BS)
    }
}

// interpolation core
#define FOR_FW_ME_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_FB_MODE, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_FB_HANDHELD_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_FB_GMM_MAPPING_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_AVG_SAD_OFFSET, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_DURATION_THD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_DEGRADE_RATE, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_HIGH_MVVAR_THD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_BG_MVVAR_L_THD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_BG_MVVAR_M_THD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_BG_MVVAR_H_THD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FWME_BG_MVVAR_THD_PLUS, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_DECT_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_RSV0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_RSV1, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_RSV2, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_RSV3, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_RSV4, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_RSV0, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_RSV1, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_RSV2, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_RSV3, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FWME_RSV4, 5) \


// interpolation log
#define FOR_FW_ME_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_FB_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_FB_HANDHELD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_FB_GMM_MAPPING_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_AVG_SAD_OFFSET) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_DURATION_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_DEGRADE_RATE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_HIGH_MVVAR_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_BG_MVVAR_L_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_BG_MVVAR_M_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_BG_MVVAR_H_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FWME_BG_MVVAR_THD_PLUS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_DECT_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_RSV0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_RSV3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_WPE_BW_RSV4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_RSV0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_RSV3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FWME_RSV4) \


MVOID Smooth_FW_ME(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwme_Param const& rUpperLowerFW_ME,
    isp_fwme_Param const& rLowerLowerFW_ME,
    isp_fwme_Param const& rUpperUpperFW_ME,
    isp_fwme_Param const& rLowerUpperFW_ME,
    isp_fwme_Param& rSmoothFW_ME) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_ME settings for upper ISO, lower Zoom
    // FW_ME settings for lower ISO, lower Zoom
    // FW_ME settings for upper ISO, upper Zoom
    // FW_ME settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_ME =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwme.enable", 0);

    INTER_LOG_IF(DB_enable_FW_ME,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_FW_ME, \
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

    FOR_FW_ME_ELEMENTS_INTPL(rSmoothFW_ME, \
      rLowerLowerFW_ME, rUpperLowerFW_ME, \
      rLowerUpperFW_ME, rUpperUpperFW_ME, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_ME != 0) {
    FOR_FW_ME_ELEMENTS_LOG(rSmoothFW_ME, \
      rLowerLowerFW_ME, rUpperLowerFW_ME, \
      rLowerUpperFW_ME, rUpperUpperFW_ME, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_ME)
    }
}
