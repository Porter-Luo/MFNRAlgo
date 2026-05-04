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

#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPINFO_DB_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPINFO_DB_H_

#include <temporal_smooth_history.h>
#include <isp_interpolation/fw_tripod_detection/fw_tripod_detect.h>

#include <isphal/IspControls.h>
#include "BasicModule/auto/isp/isp_db_Type.h"

struct ISO_Zoom_interpInfo_T {
  MUINT32 u4RealISO;
  MUINT32 u4RealZoom;
  MUINT32 u4UpperISO;
  MUINT32 u4LowerISO;
  MUINT32 u4UpperZoom;
  MUINT32 u4LowerZoom;
  void* Upper_Iso_Lower_zoom;
  void* Lower_Iso_Lower_zoom;
  void* Upper_Iso_Upper_zoom;
  void* Lower_Iso_Upper_zoom;
  FW_TRP_OUTPUT_STA* tripodOutput;
  const bool& skipTemporalSmooth;
  const uint32_t& frameNum;
  void* history;
  bool is_p1;
};

struct ISO_Ratio_interpInfo_T {
  MUINT32 u4RealISO;
  MUINT32 u4RealRatio;
  MUINT32 u4UpperISO;
  MUINT32 u4LowerISO;
  MUINT32 u4UpperRatio;
  MUINT32 u4LowerRatio;
  void* Upper_Iso_Lower_Ratio;
  void* Lower_Iso_Lower_Ratio;
  void* Upper_Iso_Upper_Ratio;
  void* Lower_Iso_Upper_Ratio;
  FW_TRP_OUTPUT_STA* tripodOutput;
  const bool& skipTemporalSmooth;
  const uint32_t& frameNum;
  void* history;
  bool is_p1;
};

struct ISO_Zoom_LV_interpInfo_T {
  MINT32 u4RealISO;
  MUINT32 u4RealZoom;
  MINT32 u4UpperISO;
  MINT32 u4LowerISO;
  MUINT32 u4UpperZoom;
  MUINT32 u4LowerZoom;
  void* Upper_Iso_Lower_zoom;
  void* Lower_Iso_Lower_zoom;
  void* Upper_Iso_Upper_zoom;
  void* Lower_Iso_Upper_zoom;
  bool isLvInterp;
  FW_TRP_OUTPUT_STA* tripodOutput;
  const bool& skipTemporalSmooth;
  const uint32_t& frameNum;
  void* history;
  bool is_p1;
};

struct ISO_Zoom_SgId_interpInfo_T {
  MUINT32 u4RealISO;
  MUINT32 u4RealZoom;
  MUINT32 u4UpperISO;
  MUINT32 u4LowerISO;
  MUINT32 u4UpperZoom;
  MUINT32 u4LowerZoom;
  void* Upper_Iso_Lower_zoom;
  void* Lower_Iso_Lower_zoom;
  void* Upper_Iso_Upper_zoom;
  void* Lower_Iso_Upper_zoom;
  MUINT32 uSgid;
  FW_TRP_OUTPUT_STA* tripodOutput;
  const bool& skipTemporalSmooth;
  const uint32_t& frameNum;
  void* history;
  bool is_p1;
};

struct ISO_Zoom_Gain_interpInfo_T {
  MUINT32 u4RealISO;
  MUINT32 u4RealZoom;
  MUINT32 u4RealGain;
  MUINT32 u4UpperISO;
  MUINT32 u4LowerISO;
  MUINT32 u4UpperZoom;
  MUINT32 u4LowerZoom;
  MUINT32 u4UpperGain;
  MUINT32 u4LowerGain;
  void* Upper_Iso_Lower_zoom_Lower_gain;
  void* Lower_Iso_Lower_zoom_Lower_gain;
  void* Upper_Iso_Upper_zoom_Lower_gain;
  void* Lower_Iso_Upper_zoom_Lower_gain;
  void* Upper_Iso_Lower_zoom_Upper_gain;
  void* Lower_Iso_Lower_zoom_Upper_gain;
  void* Upper_Iso_Upper_zoom_Upper_gain;
  void* Lower_Iso_Upper_zoom_Upper_gain;
  FW_TRP_OUTPUT_STA* tripodOutput;
  const bool& skipTemporalSmooth;
  const uint32_t& frameNum;
  void* history;
  bool is_p1;
};

typedef ISO_Zoom_interpInfo_T AIISP_EV_interpInfo_T;
typedef ISO_Zoom_interpInfo_T AIISP_ISO_APU_Part1_interpInfo_T;
typedef ISO_Zoom_interpInfo_T AIISP_ISO_APU_Part2_interpInfo_T;
typedef ISO_Zoom_interpInfo_T AIISP_ISO_APU_Part3_interpInfo_T;
typedef ISO_Zoom_interpInfo_T AIISP_ISO_PostSW_interpInfo_T;
typedef ISO_Zoom_interpInfo_T AIISP_LV_Pre_interpInfo_T;
typedef ISO_Zoom_interpInfo_T AKS_interpInfo_T;
typedef ISO_Zoom_interpInfo_T BPC_BPC_interpInfo_T;
typedef ISO_Zoom_interpInfo_T BPC_CT_interpInfo_T;
typedef ISO_Zoom_interpInfo_T BPC_PDC_interpInfo_T;
typedef ISO_Zoom_interpInfo_T BSS_interpInfo_T;
typedef ISO_Zoom_interpInfo_T CNR_ABF_interpInfo_T;
typedef ISO_Zoom_interpInfo_T CNR_CNR_interpInfo_T;
typedef ISO_Zoom_interpInfo_T DM_interpInfo_T;
typedef ISO_Zoom_interpInfo_T DRZ8T_interpInfo_T;
typedef ISO_Zoom_interpInfo_T DRZF2N_interpInfo_T;
typedef ISO_Zoom_interpInfo_T SW_DRZH2N_interpInfo_T;
typedef ISO_Zoom_interpInfo_T DRZS4N_interpInfo_T;
typedef ISO_Zoom_interpInfo_T DRZS8T_interpInfo_T;
typedef ISO_Zoom_interpInfo_T EE_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_CSEE_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_FUS_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_FUS_NM_interpInfo_T;
typedef ISO_Zoom_interpInfo_T HDBPC_interpInfo_T;
typedef ISO_Zoom_interpInfo_T HDQMLS_interpInfo_T;
typedef ISO_Zoom_interpInfo_T HDRM_interpInfo_T;
typedef ISO_Zoom_interpInfo_T HG_interpInfo_T;
typedef ISO_Zoom_interpInfo_T HG_interpInfo_T;
typedef ISO_Zoom_interpInfo_T LSC_interpInfo_T;
typedef ISO_Zoom_interpInfo_T LSC_CONFIG_interpInfo_T;
typedef ISO_Zoom_interpInfo_T LSC_OTP_CONFIG_interpInfo_T;
typedef ISO_Zoom_interpInfo_T LSC_ZOOM_interpInfo_T;
typedef ISO_Zoom_interpInfo_T MEMM_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_ICGYRO_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_ME_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_ME_CFG_BI_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_ME_CFG_BS_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_MM_interpInfo_T;
typedef ISO_Zoom_interpInfo_T LPNR_THRES_interpInfo_T;
typedef ISO_Zoom_interpInfo_T MSYUV_MSABF_interpInfo_T;
typedef ISO_Zoom_interpInfo_T MSYUV_MSCNR_interpInfo_T;
typedef ISO_Zoom_interpInfo_T MSYUV_MSCNT_interpInfo_T;
typedef ISO_Zoom_interpInfo_T MSYUV_MSEE_interpInfo_T;
typedef ISO_Zoom_interpInfo_T MSYUV_MSSNR_interpInfo_T;
typedef ISO_Zoom_interpInfo_T MSYUV_MSSNRS_interpInfo_T;
typedef ISO_Zoom_interpInfo_T NBPC_interpInfo_T;
typedef ISO_Zoom_interpInfo_T NRM_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_OBC_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_OBC_PN1_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_OBC_PN2_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_OBC_PN3_interpInfo_T;
typedef ISO_Zoom_interpInfo_T OBC_interpInfo_T;
typedef ISO_Zoom_interpInfo_T QBPC_interpInfo_T;
typedef ISO_Zoom_interpInfo_T QMLS_interpInfo_T;
typedef ISO_Zoom_interpInfo_T ISZ_INFO_interpInfo_T;
typedef ISO_Zoom_interpInfo_T QRM_interpInfo_T;
typedef ISO_Zoom_interpInfo_T REC_interpInfo_T;
typedef ISO_Zoom_interpInfo_T RGBWM_interpInfo_T;
typedef ISO_Zoom_interpInfo_T SNRS_interpInfo_T;
typedef ISO_Zoom_interpInfo_T SNRS_TBL_interpInfo_T;
typedef ISO_Zoom_interpInfo_T SNR_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_CSSNR_interpInfo_T;
typedef ISO_Zoom_interpInfo_T SNR_CNT_interpInfo_T;
typedef ISO_Zoom_interpInfo_T SNR_TBL_interpInfo_T;
typedef ISO_Zoom_interpInfo_T SW_ME_interpInfo_T;
typedef ISO_Zoom_interpInfo_T FW_ME_TCY_interpInfo_T;
typedef ISO_Zoom_interpInfo_T TDSHP_HFG_interpInfo_T;
typedef ISO_Zoom_interpInfo_T TNC_HFE_interpInfo_T;
typedef ISO_Zoom_interpInfo_T TNC_HFR_interpInfo_T;
typedef ISO_Zoom_interpInfo_T SW_TNR_interpInfo_T;
typedef ISO_Zoom_interpInfo_T SW_VHDR_interpInfo_T;
typedef ISO_Zoom_interpInfo_T WPE_interpInfo_T;
typedef ISO_Ratio_interpInfo_T TDSHP_interpInfo_T;
typedef ISO_Ratio_interpInfo_T URZ6T_interpInfo_T;
typedef ISO_Zoom_LV_interpInfo_T FW_RA_interpInfo_T;
typedef ISO_Zoom_Gain_interpInfo_T EE_3DinterpInfo_T;
typedef ISO_Zoom_Gain_interpInfo_T SNR_3DinterpInfo_T;

/*
struct  XXX_interpInfo {
real_iso,
real_zoomRatio,
upper_iso,
lower_iso,
upper_zoomRatio,
lower_zoomRatio,
struct nvram {
    void* Lower_Iso_Lower_zoomRatio
    void* Upper_Iso_Lower_zoomRatio
    void* Lower_Iso_Upper_zoomRatio
    void* Upper_Iso_Upper_zoomRatio
}
*/

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPINFO_DB_H_
