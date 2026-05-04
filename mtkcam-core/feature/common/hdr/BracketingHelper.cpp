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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * @file BracketingHelper.cpp
 * @brief Manage the bracekting
 */

#define LOG_TAG "BracketingHelper"

#include "mtkcam-interfaces/feature/hdr/BracketingHelper.h"

#include <stdio.h>

#include <memory>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_HDR);

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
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
BracketingHelper::BracketingHelper() {}

/******************************************************************************
 *
 ******************************************************************************/
auto BracketingHelper::updateBracektingParam(NSCam::IMetadata* pAppMeta,
                                             NSCam::IMetadata* pHalMeta,
                                             MINT32 const frameIndex,
                                             MINT32 const sensorId) -> bool {
  MINT32 type = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.bracketing.type", -1);
  MY_LOGD("Bracketing type: %d", type);

  if (type == eManualEV) {
    updateBracketingParam_manualEV(pAppMeta, frameIndex);
  } else if (type == eManualIsoExp) {
    updateBracketingParam_manualIsoExp(pAppMeta, frameIndex);
  } else {
    MY_LOGW("Bracketing type(%d) is not valid!", type);
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void BracketingHelper::updateBracketingParam_manualEV(
    NSCam::IMetadata* pAppMeta,
    MINT32 const frameIndex) {
  char get_prop_ev_str[256];
  snprintf(get_prop_ev_str, sizeof(get_prop_ev_str),
           "vendor.debug.camera.bracketing.ev%d", frameIndex);

  MINT32 ev =
      NSCam::Utils::Properties::property_get_int32(get_prop_ev_str, 0);
  MY_LOGD("[ManualEV] frameIndex: %d, ev: %d", frameIndex, ev);

  NSCam::IMetadata::setEntry<MUINT8>(pAppMeta, MTK_CONTROL_AE_LOCK,
                                     MTK_CONTROL_AE_LOCK_ON);
  NSCam::IMetadata::setEntry<MINT32>(pAppMeta,
                                     MTK_CONTROL_AE_EXPOSURE_COMPENSATION, ev);
  NSCam::IMetadata::setEntry<MUINT8>(pAppMeta, MTK_CONTROL_AWB_LOCK, MTRUE);
}

/******************************************************************************
 *
 ******************************************************************************/
void BracketingHelper::updateBracketingParam_manualIsoExp(
    NSCam::IMetadata* pAppMeta,
    MINT32 const frameIndex) {
  char get_prop_iso_str[256];
  char get_prop_exp_str[256];
  snprintf(get_prop_iso_str, sizeof(get_prop_iso_str),
           "vendor.debug.camera.bracketing.iso%d", frameIndex);
  snprintf(get_prop_exp_str, sizeof(get_prop_exp_str),
           "vendor.debug.camera.bracketing.exp%d", frameIndex);

  MINT32 iso =
      NSCam::Utils::Properties::property_get_int32(get_prop_iso_str, 0);
  MINT64 shutterUs =
      NSCam::Utils::Properties::property_get_int32(get_prop_exp_str, 0);
  MY_LOGD("[ManualIsoExp] frameIndex:%d, iso: %d, shutter: %ld", frameIndex,
          iso, shutterUs);

  NSCam::IMetadata::setEntry<MUINT8>(pAppMeta, MTK_CONTROL_AE_MODE,
                                     MTK_CONTROL_AE_MODE_OFF);
  NSCam::IMetadata::setEntry<MINT32>(pAppMeta, MTK_SENSOR_SENSITIVITY, iso);
  NSCam::IMetadata::setEntry<MINT64>(pAppMeta, MTK_SENSOR_EXPOSURE_TIME,
                                     shutterUs);
  NSCam::IMetadata::setEntry<MUINT8>(pAppMeta, MTK_CONTROL_AWB_LOCK, MTRUE);
}
