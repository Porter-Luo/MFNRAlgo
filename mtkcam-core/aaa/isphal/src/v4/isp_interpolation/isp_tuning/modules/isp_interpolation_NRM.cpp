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
#ifndef NRM_USE_META_BUFFER
  #define FOR_NRM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_HV_CDG_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_HV_ADJ, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_HV_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_HV_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_HV_HFG, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_DA_CDG_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_DA_ADJ, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_DA_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_DA_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_MRG_HV_ADJ, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_MRG_DA_ADJ, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_MRG_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_MRG_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_LMT_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_LMT_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_LMT_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NRM_SPARE, 0) \

#else
  #define FOR_NRM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL1, NRM_HV_CDG_RAT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL1, NRM_HV_ADJ, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL1, NRM_HV_OFST, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL1, NRM_HV_SL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL1, NRM_HV_HFG, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL2, NRM_DA_CDG_RAT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL2, NRM_DA_ADJ, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL2, NRM_DA_OFST, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL2, NRM_DA_SL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL3, NRM_MRG_HV_ADJ, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL3, NRM_MRG_DA_ADJ, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL3, NRM_MRG_OFST, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_GPE_CTL3, NRM_MRG_SL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_CDI_CTL1, NRM_LMT_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_CDI_CTL1, NRM_LMT_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_CDI_CTL1, NRM_LMT_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NRM_SPARE, NRM_SPARE, 0) \

#endif

// interpolation log
#ifndef NRM_USE_META_BUFFER
  #define FOR_NRM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_HV_CDG_RAT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_HV_ADJ) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_HV_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_HV_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_HV_HFG) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_DA_CDG_RAT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_DA_ADJ) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_DA_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_DA_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_MRG_HV_ADJ) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_MRG_DA_ADJ) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_MRG_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_MRG_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_LMT_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_LMT_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_LMT_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NRM_SPARE) \

#else
  #define FOR_NRM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL1, NRM_HV_CDG_RAT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL1, NRM_HV_ADJ) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL1, NRM_HV_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL1, NRM_HV_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL1, NRM_HV_HFG) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL2, NRM_DA_CDG_RAT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL2, NRM_DA_ADJ) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL2, NRM_DA_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL2, NRM_DA_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL3, NRM_MRG_HV_ADJ) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL3, NRM_MRG_DA_ADJ) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL3, NRM_MRG_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_GPE_CTL3, NRM_MRG_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_CDI_CTL1, NRM_LMT_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_CDI_CTL1, NRM_LMT_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_CDI_CTL1, NRM_LMT_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NRM_SPARE, NRM_SPARE) \

#endif

template <class T>
MVOID Smooth_NRM(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_nrm_Param const& rUpperLowerNRM,
    isp_nrm_Param const& rLowerLowerNRM,
    isp_nrm_Param const& rUpperUpperNRM,
    isp_nrm_Param const& rLowerUpperNRM,
    T& rSmoothNRM) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // NRM settings for upper ISO, lower Zoom
    // NRM settings for lower ISO, lower Zoom
    // NRM settings for upper ISO, upper Zoom
    // NRM settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_NRM =
      mtk::isphal::GET_PROP("vendor.debug.smooth_nrm.enable", 0);

    INTER_LOG_IF(DB_enable_NRM,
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

    FOR_NRM_ELEMENTS_INTPL(rSmoothNRM, \
      rLowerLowerNRM, rUpperLowerNRM, \
      rLowerUpperNRM, rUpperUpperNRM, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_NRM != 0) {
      FOR_NRM_ELEMENTS_LOG(rSmoothNRM, \
        rLowerLowerNRM, rUpperLowerNRM, \
        rLowerUpperNRM, rUpperUpperNRM, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_NRM)
    }
}

#ifndef NRM_USE_META_BUFFER
template MVOID Smooth_NRM<isp_nrm_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_nrm_Param const& rUpperLowerNRM,
    isp_nrm_Param const& rLowerLowerNRM,
    isp_nrm_Param const& rUpperUpperNRM,
    isp_nrm_Param const& rLowerUpperNRM,
    isp_nrm_Param& rSmoothNRM);
#else
SMOOTH_NRM_META_TEMPLATE
#endif
