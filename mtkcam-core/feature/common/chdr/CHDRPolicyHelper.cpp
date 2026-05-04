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
/* MediaTek Inc. (C) 2021. All rights reserved.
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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/**
 * @file CHDRPolicyHelper.cpp
 * @parse HDR info from HDRPolicyHelper and do decisions for CHDR
 */

#define LOG_TAG "mtkcam-CHDRPolicyHelper"

#include "mtkcam-interfaces/feature/chdr/CHDRPolicyHelper.h"

#include <memory>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/Log.h"

#include "tuning_mapping/cam_idx_struct_ext.h"

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_CHDR_HAL);

#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("[%s::%s] " fmt, LOG_TAG, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("[%s::%s] " fmt, LOG_TAG, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("[%s::%s] " fmt, LOG_TAG, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s::%s] " fmt, LOG_TAG, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s::%s] " fmt, LOG_TAG, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) \
  CAM_ULOGM_FATAL("[%s::%s] " fmt, LOG_TAG, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) \
  CAM_ULOGM_FATAL("[%s::%s] " fmt, LOG_TAG, __FUNCTION__, ##arg)

#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {
namespace policy {
namespace featuresetting {
/******************************************************************************
 *
 ******************************************************************************/
void
CHDRPolicyHelper::
updateMeta_Rcfg1EXP(IMetadata* dstMeta) {
  IMetadata::setEntry<MUINT8>(dstMeta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_NORMAL);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_1);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(dstMeta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_rcfg_1exp_ne);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  std::ostringstream oss;
  oss << "hdrHalAppMode:X->" << static_cast<int32_t>(HDRMode::VIDEO_ON)
      << " hdrHalMode:X->" << MTK_HDR_FEATURE_HDR_HAL_MODE_OFF
      << " aeTargetMode:X->" << MTK_3A_FEATURE_AE_TARGET_MODE_NORMAL
      << " validExpNum:X->" << MTK_STAGGER_VALID_EXPOSURE_1
      << " ispFusNum:X->" << MTK_3A_ISP_FUS_NUM_1
      << " sensorFeatureMode:X->" << NSIspTuning::ESensorFeature_rcfg_1exp_ne
      << " vhdrResult:X->" << MTK_HDR_FEATURE_HDR_HAL_MODE_OFF << ' ';
  MY_LOGD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
CHDRPolicyHelper::
updateMeta_Stagger2EXP(IMetadata* dstMeta) {
  IMetadata::setEntry<MUINT8>(dstMeta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_2);
  IMetadata::setEntry<MINT64>(dstMeta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_stg_2exp_ne_se);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP);

  std::ostringstream oss;
  oss << "hdrHalAppMode:X->" << static_cast<int32_t>(HDRMode::VIDEO_ON)
      << " hdrHalMode:X->" << MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP
      << " aeTargetMode:X->" << MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP
      << " validExpNum:X->" << MTK_STAGGER_VALID_EXPOSURE_2
      << " ispFusNum:X->" << MTK_3A_ISP_FUS_NUM_2
      << " sensorFeatureMode:X->" << NSIspTuning::ESensorFeature_stg_2exp_ne_se
      << " vhdrResult:X->" << MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP << ' ';
  MY_LOGD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
CHDRPolicyHelper::
updateMeta_Stagger3EXP(IMetadata* dstMeta) {
  IMetadata::setEntry<MUINT8>(dstMeta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_3EXP);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_3);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(dstMeta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_OFF);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_FEATURE_DOL_FUS,
      MTK_FEATURE_DOL_FUS_DISABLE);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP);

  std::ostringstream oss;
  oss << "hdrHalAppMode:X->" << static_cast<int32_t>(HDRMode::VIDEO_ON)
      << " hdrHalMode:X->" << MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP
      << " aeTargetMode:X->" << MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_3EXP
      << " validExpNum:X->" << MTK_STAGGER_VALID_EXPOSURE_3
      << " ispFusNum:X->" << MTK_3A_ISP_FUS_NUM_1
      << " sensorFeatureMode:X->" << NSIspTuning::ESensorFeature_OFF
      << " dolFusDisable:X->" << MTK_FEATURE_DOL_FUS_DISABLE
      << " vhdrResult:X->" << MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP << ' ';
  MY_LOGD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
CHDRPolicyHelper::
updateMeta_MStream30FPS(IMetadata* dstMeta) {
  IMetadata::setEntry<MUINT8>(dstMeta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR_RTO1X);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_1);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(dstMeta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_rcfg_1exp_ne);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  std::ostringstream oss;
  oss << "hdrHalAppMode:X->" << static_cast<int32_t>(HDRMode::VIDEO_ON)
      << " hdrHalMode:X->" << MTK_HDR_FEATURE_HDR_HAL_MODE_OFF
      << " aeTargetMode:X->" << MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR_RTO1X
      << " validExpNum:X->" << MTK_STAGGER_VALID_EXPOSURE_1
      << " ispFusNum:X->" << MTK_3A_ISP_FUS_NUM_1
      << " sensorFeatureMode:X->" << NSIspTuning::ESensorFeature_rcfg_1exp_ne
      << " vhdrResult:X->" << MTK_HDR_FEATURE_HDR_HAL_MODE_OFF << ' ';
  MY_LOGD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
CHDRPolicyHelper::
updateMeta_MStream60FPS(IMetadata* dstMeta) {
  IMetadata::setEntry<MUINT8>(dstMeta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_2);
  IMetadata::setEntry<MINT64>(dstMeta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_ms_2exp_se_ne);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW);

  std::ostringstream oss;
  oss << "hdrHalAppMode:X->" << static_cast<int32_t>(HDRMode::VIDEO_ON)
      << " hdrHalMode:X->"
      << MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW
      << " aeTargetMode:X->" << MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR_RTO1X
      << " validExpNum:X->" << MTK_3A_ISP_FUS_NUM_2
      << " ispFusNum:X->" << MTK_3A_ISP_FUS_NUM_1
      << " sensorFeatureMode:X->" << NSIspTuning::ESensorFeature_ms_2exp_se_ne
      << " vhdrResult:X->"
      << MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW << ' ';
  MY_LOGD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
CHDRPolicyHelper::
updateMeta_LBMF2EXP(IMetadata* dstMeta) {
  IMetadata::setEntry<MUINT8>(dstMeta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_2);
  IMetadata::setEntry<MINT64>(dstMeta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_lbmf_2exp_se_ne);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP);

  std::ostringstream oss;
  oss << "hdrHalAppMode:X->" << static_cast<int32_t>(HDRMode::VIDEO_ON)
      << " hdrHalMode:X->" << MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP
      << " aeTargetMode:X->" << MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP
      << " validExpNum:X->" << MTK_STAGGER_VALID_EXPOSURE_2
      << " ispFusNum:X->" << MTK_3A_ISP_FUS_NUM_2
      << " sensorFeatureMode:X->" << NSIspTuning::ESensorFeature_lbmf_2exp_se_ne
      << " vhdrResult:X->" << MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP << ' ';
  MY_LOGD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
CHDRPolicyHelper::
updateMeta_DCG2EXP(IMetadata* dstMeta) {
  IMetadata::setEntry<MUINT8>(dstMeta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_2);
  IMetadata::setEntry<MINT64>(dstMeta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_dcg_2exp_hcg_lcg);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP);

  std::ostringstream oss;
  oss << "hdrHalAppMode:X->" << static_cast<int32_t>(HDRMode::VIDEO_ON)
      << " hdrHalMode:X->"
      << MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP
      << " aeTargetMode:X->" << MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP
      << " validExpNum:X->" << MTK_STAGGER_VALID_EXPOSURE_2
      << " ispFusNum:X->" << MTK_3A_ISP_FUS_NUM_2
      << " sensorFeatureMode:X->"
      << NSIspTuning::ESensorFeature_dcg_2exp_hcg_lcg
      << " vhdrResult:X->"
      << MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP << ' ';
  MY_LOGD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
CHDRPolicyHelper::
updateMeta_DCG12BIT(IMetadata* dstMeta) {
  IMetadata::setEntry<MUINT8>(dstMeta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(dstMeta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_dcg_2exp_dcg12);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT);

  std::ostringstream oss;
  oss << "hdrHalAppMode:X->" << static_cast<int32_t>(HDRMode::VIDEO_ON)
      << " hdrHalMode:X->"
      << MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT
      << " aeTargetMode:X->" << MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP
      << " validExpNum:X->" << MTK_STAGGER_VALID_EXPOSURE_2
      << " ispFusNum:X->" << MTK_3A_ISP_FUS_NUM_1
      << " sensorFeatureMode:X->" << NSIspTuning::ESensorFeature_dcg_2exp_dcg12
      << " vhdrResult:X->"
      << MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT << ' ';
  MY_LOGD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
CHDRPolicyHelper::
updateMeta_DCG14BIT(IMetadata* dstMeta) {
  IMetadata::setEntry<MUINT8>(dstMeta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(dstMeta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_dcg_2exp_dcg14);

  IMetadata::setEntry<MINT32>(dstMeta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT);

  std::ostringstream oss;
  oss << "hdrHalAppMode:X->" << static_cast<int32_t>(HDRMode::VIDEO_ON)
      << " hdrHalMode:X->"
      << MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT
      << " aeTargetMode:X->" << MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP
      << " validExpNum:X->" << MTK_STAGGER_VALID_EXPOSURE_2
      << " ispFusNum:X->" << MTK_3A_ISP_FUS_NUM_1
      << " sensorFeatureMode:X->" << NSIspTuning::ESensorFeature_dcg_2exp_dcg14
      << " vhdrResult:X->"
      << MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT << ' ';
  MY_LOGD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
CHDRPolicyHelper::
CHDRPolicyHelper(
    const uint32_t& sensorId,
    const IMetadata& staticMeta,
    const int32_t& defaultSensorMode,
    std::shared_ptr<HDRPolicyHelper> hdrPolicyHelper)
    : mSensorId(sensorId)
    , mHDRPolicyHelper(hdrPolicyHelper)
    , mCfgHDRHalMode(MTK_HDR_FEATURE_HDR_HAL_MODE_OFF)
    , mCfgCHDRHalMode(MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
  // get support CHDR Hal Mode
  uint32_t supportCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
  IMetadata::IEntry availCHDR =
      staticMeta.entryFor(MTK_HDR_FEATURE_AVAILABLE_CHDR_MODES);
  for (auto i = 0; i < availCHDR.count(); ++i) {
    supportCHDRHalMode |= availCHDR.itemAt(i, Type2Type<MINT32>());
  }

  // set mCfgHDRHalMode
  {
    auto sp = mHDRPolicyHelper.lock();
    if (sp == nullptr) {
      MY_LOGE("[%d] mHDRPolicyHelper is expired", mSensorId);
      return;
    }
    mCfgHDRHalMode = sp->getCfgHdrHalMode();
  }

  // set mCfgCHDRHalMode
  auto temp = mCfgHDRHalMode;
  if (mCfgHDRHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF) {
    mCfgCHDRHalMode =
        (supportCHDRHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF);
    temp &= ~MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF;
  }
  if (mCfgHDRHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE) {
    mCfgCHDRHalMode |=
        (supportCHDRHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE);
    temp &= ~MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE;
  }
  if (mCfgHDRHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE) {
    mCfgCHDRHalMode =
        (supportCHDRHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE);
    temp &= ~MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE;
  }
  if (mCfgHDRHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER) {
    mCfgCHDRHalMode =
        (supportCHDRHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER);
    temp &= ~MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER;
  }
  if (mCfgHDRHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
    mCfgCHDRHalMode = (supportCHDRHalMode &
        MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW);
    temp &= ~MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW;
  }

  if (temp) {
    mCfgCHDRHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
  }

  char key[256];
  if (snprintf(key, sizeof(key), "vendor.debug.camera.chdr.mode.%d",
      mSensorId) < 0) {
    MY_LOGW("snprintf failed");
  }
  int32_t manualChdrHalMode = NSCam::Utils::Properties::property_get_int32(
    key, MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);
  if (manualChdrHalMode != MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
    mCfgCHDRHalMode = manualChdrHalMode;
  }

  MY_LOGD("[%d] mCfgHDRHalMode:0x%X mCfgCHDRHalMode:0x%X", mSensorId,
      static_cast<int32_t>(mCfgHDRHalMode),
      static_cast<int32_t>(mCfgCHDRHalMode));
}

/******************************************************************************
 *
 ******************************************************************************/
bool
CHDRPolicyHelper::
isCHDRSupport() const {
  return (mCfgCHDRHalMode != MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
CHDRPolicyHelper::
getBatchNum() const {
  if (mCfgCHDRHalMode &
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP) {
    return 3;
  } else if (mCfgCHDRHalMode &
      (MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP|
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP|
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP|
      MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW)) {
    return 2;
  } else if (mCfgCHDRHalMode &
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE) {
    return 1;
  }
  return 1;
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
CHDRPolicyHelper::
getMaxExpNum() const {
  if (mCfgCHDRHalMode &
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP) {
    return 3;
  } else if (mCfgCHDRHalMode &
      (MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP|
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP|
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP|
      MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW)) {
    return 2;
  }
  return 1;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
CHDRPolicyHelper::
isAppHDR() const {
  auto sp = mHDRPolicyHelper.lock();
  if (sp == nullptr) {
    MY_LOGE("[%d] mHDRPolicyHelper is expired", mSensorId);
    return false;
  }

  return sp->isHDRConfig();
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
CHDRPolicyHelper::
getCfgCHDRHalMode() const {
  return mCfgCHDRHalMode;
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
CHDRPolicyHelper::
getHDRHalMode() const {
  auto sp = mHDRPolicyHelper.lock();
  if (sp == nullptr) {
    MY_LOGE("[%d] mHDRPolicyHelper is expired", mSensorId);
    return MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
  }

  return sp->getHDRHalMode();
}

};  // namespace featuresetting
};  // namespace policy
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
