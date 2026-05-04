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
#ifndef ISZ_INFO_USE_META_BUFFER
  #define FOR_ISZ_INFO_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, CRM_ISO_UPPER_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, CRM_ISO_LOWER_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, CRM_RSV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, CRM_RSV1, 0) \

#else
  #define FOR_ISZ_INFO_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, CRM_THRES, CRM_ISO_UPPER_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, CRM_THRES, CRM_ISO_LOWER_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, CRM_THRES, CRM_RSV0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, CRM_THRES, CRM_RSV1, 0) \

#endif

// interpolation log
#ifndef ISZ_INFO_USE_META_BUFFER
  #define FOR_ISZ_INFO_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, CRM_ISO_UPPER_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, CRM_ISO_LOWER_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, CRM_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, CRM_RSV1) \

#else
  #define FOR_ISZ_INFO_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, CRM_THRES, CRM_ISO_UPPER_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, CRM_THRES, CRM_ISO_LOWER_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, CRM_THRES, CRM_RSV0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, CRM_THRES, CRM_RSV1) \

#endif

template <class T>
MVOID Smooth_ISZ_INFO(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_iszinfo_Param const& rUpperLowerISZ_INFO,
    isp_iszinfo_Param const& rLowerLowerISZ_INFO,
    isp_iszinfo_Param const& rUpperUpperISZ_INFO,
    isp_iszinfo_Param const& rLowerUpperISZ_INFO,
    T& rSmoothISZ_INFO) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // ISZ_INFO settings for upper ISO, lower Zoom
    // ISZ_INFO settings for lower ISO, lower Zoom
    // ISZ_INFO settings for upper ISO, upper Zoom
    // ISZ_INFO settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_ISZ_INFO =
      mtk::isphal::GET_PROP("vendor.debug.smooth_iszinfo.enable", 0);

    INTER_LOG_IF(DB_enable_ISZ_INFO,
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

    FOR_ISZ_INFO_ELEMENTS_INTPL(rSmoothISZ_INFO, \
      rLowerLowerISZ_INFO, rUpperLowerISZ_INFO, \
      rLowerUpperISZ_INFO, rUpperUpperISZ_INFO, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_ISZ_INFO != 0) {
      FOR_ISZ_INFO_ELEMENTS_LOG(rSmoothISZ_INFO, \
        rLowerLowerISZ_INFO, rUpperLowerISZ_INFO, \
        rLowerUpperISZ_INFO, rUpperUpperISZ_INFO, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_ISZ_INFO)
    }
}

// interpolation core
#ifndef QRM_USE_META_BUFFER
  #define FOR_QRM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_XTC_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_XTC_HV_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_XTC_DA_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_HV_HFG, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_HV_CDG_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_HV_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_HV_ADJ, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_HV_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_DA_CDG_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_DA_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_DA_ADJ, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_DA_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_MRG_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_MRG_HV_ADJ, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_MRG_DA_ADJ, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_MRG_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_LMT_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_LMT_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_LMT_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_LMT_HLT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QRM_SPARE, 0) \

#else
  #define FOR_QRM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GEN_CTL, QRM_XTC_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GEN_CTL, QRM_XTC_HV_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GEN_CTL, QRM_XTC_DA_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL1, QRM_HV_HFG, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL1, QRM_HV_CDG_RAT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL1, QRM_HV_OFST, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL1, QRM_HV_ADJ, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL1, QRM_HV_SL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL2, QRM_DA_CDG_RAT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL2, QRM_DA_OFST, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL2, QRM_DA_ADJ, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL2, QRM_DA_SL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL3, QRM_MRG_OFST, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL3, QRM_MRG_HV_ADJ, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL3, QRM_MRG_DA_ADJ, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_GPE_CTL3, QRM_MRG_SL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_CDI_CTL1, QRM_LMT_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_CDI_CTL1, QRM_LMT_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_CDI_CTL1, QRM_LMT_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_CDI_CTL2, QRM_LMT_HLT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QRM_SPARE, QRM_SPARE, 0) \

#endif

// interpolation log
#ifndef QRM_USE_META_BUFFER
  #define FOR_QRM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_XTC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_XTC_HV_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_XTC_DA_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_HV_HFG) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_HV_CDG_RAT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_HV_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_HV_ADJ) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_HV_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_DA_CDG_RAT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_DA_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_DA_ADJ) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_DA_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_MRG_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_MRG_HV_ADJ) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_MRG_DA_ADJ) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_MRG_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_LMT_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_LMT_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_LMT_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_LMT_HLT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QRM_SPARE) \

#else
  #define FOR_QRM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GEN_CTL, QRM_XTC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GEN_CTL, QRM_XTC_HV_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GEN_CTL, QRM_XTC_DA_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL1, QRM_HV_HFG) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL1, QRM_HV_CDG_RAT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL1, QRM_HV_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL1, QRM_HV_ADJ) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL1, QRM_HV_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL2, QRM_DA_CDG_RAT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL2, QRM_DA_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL2, QRM_DA_ADJ) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL2, QRM_DA_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL3, QRM_MRG_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL3, QRM_MRG_HV_ADJ) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL3, QRM_MRG_DA_ADJ) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_GPE_CTL3, QRM_MRG_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_CDI_CTL1, QRM_LMT_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_CDI_CTL1, QRM_LMT_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_CDI_CTL1, QRM_LMT_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_CDI_CTL2, QRM_LMT_HLT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QRM_SPARE, QRM_SPARE) \

#endif

template <class T>
MVOID Smooth_QRM(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_qrm_Param const& rUpperLowerQRM,
    isp_qrm_Param const& rLowerLowerQRM,
    isp_qrm_Param const& rUpperUpperQRM,
    isp_qrm_Param const& rLowerUpperQRM,
    T& rSmoothQRM) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // QRM settings for upper ISO, lower Zoom
    // QRM settings for lower ISO, lower Zoom
    // QRM settings for upper ISO, upper Zoom
    // QRM settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_QRM =
      mtk::isphal::GET_PROP("vendor.debug.smooth_qrm.enable", 0);

    INTER_LOG_IF(DB_enable_QRM,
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

    FOR_QRM_ELEMENTS_INTPL(rSmoothQRM, \
      rLowerLowerQRM, rUpperLowerQRM, \
      rLowerUpperQRM, rUpperUpperQRM, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_QRM != 0) {
      FOR_QRM_ELEMENTS_LOG(rSmoothQRM, \
        rLowerLowerQRM, rUpperLowerQRM, \
        rLowerUpperQRM, rUpperUpperQRM, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_QRM)
    }
}

#ifndef ISZ_INFO_USE_META_BUFFER
template MVOID Smooth_ISZ_INFO<isp_iszinfo_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_iszinfo_Param const& rUpperLowerISZ_INFO,
    isp_iszinfo_Param const& rLowerLowerISZ_INFO,
    isp_iszinfo_Param const& rUpperUpperISZ_INFO,
    isp_iszinfo_Param const& rLowerUpperISZ_INFO,
    isp_iszinfo_Param& rSmoothISZ_INFO);
#else
SMOOTH_ISZ_INFO_META_TEMPLATE
#endif

#if EN_QRM_R1 || EN_QRM_T1
#ifndef QRM_USE_META_BUFFER
template MVOID Smooth_QRM<isp_qrm_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_qrm_Param const& rUpperLowerQRM,
    isp_qrm_Param const& rLowerLowerQRM,
    isp_qrm_Param const& rUpperUpperQRM,
    isp_qrm_Param const& rLowerUpperQRM,
    isp_qrm_Param& rSmoothQRM);
#else
SMOOTH_QRM_META_TEMPLATE
#endif
#endif
