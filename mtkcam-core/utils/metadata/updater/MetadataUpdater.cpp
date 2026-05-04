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

#define LOG_TAG "mtkcam-MetaUpdater"

#include <utils/metadata/updater/MetadataUpdater.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/mtk_metadata_types.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <memory>
#include <string>

using NSCam::MetadataUpdater;

#define ThisNamespace MetadataUpdater

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_DEVICE);

#define MY_DEBUG(level, fmt, arg...)                                       \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_WARN(level, fmt, arg...)                                        \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_ERROR_ULOG(level, fmt, arg...)                                  \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_ERROR(level, fmt, arg...)                                     \
  do {                                                                   \
    CAM_LOG##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                   ##arg);                                               \
  } while (0)

#define MY_LOGV(...) MY_DEBUG(V, __VA_ARGS__)
#define MY_LOGD(...) MY_DEBUG(D, __VA_ARGS__)
#define MY_LOGI(...) MY_DEBUG(I, __VA_ARGS__)
#define MY_LOGW(...) MY_WARN(W, __VA_ARGS__)
#define MY_LOGE(...) MY_ERROR_ULOG(E, __VA_ARGS__)
#define MY_LOGA(...) MY_ERROR(A, __VA_ARGS__)
#define MY_LOGF(...) MY_ERROR(F, __VA_ARGS__)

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
auto NSCam::IMetadataUpdater::create(const StaticInfo& staticInfo)
    -> std::shared_ptr<IMetadataUpdater> {
  auto pInstance = std::make_shared<MetadataUpdater>(staticInfo);
  return std::static_pointer_cast<IMetadataUpdater>(pInstance);
}

/******************************************************************************
 *
 ******************************************************************************/
ThisNamespace::MetadataUpdater(const StaticInfo& staticInfo)
    : IMetadataUpdater(),
      mInstanceId(staticInfo.mInstanceId),
      mInstanceName(std::to_string(staticInfo.mInstanceId)),
      mLogLevel(NSCam::Utils::Properties::property_get_int32(
          "vendor.camera.debug.metaUpdater",
          0)) {}

/******************************************************************************
 *
 ******************************************************************************/
ThisNamespace::~MetadataUpdater() {
  MY_LOGD("dtor");
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::getValueString(const IMetadata::IEntry entry)
    -> std::string {
  std::string str_val;
  switch (entry.type()) {
    case TYPE_MUINT8: {
      for (size_t i = 0; i < entry.count(); i++) {
        str_val += std::to_string(entry.itemAt(i, Type2Type<MUINT8>())) + " ";
      }
    } break;
    case TYPE_MINT32: {
      for (size_t i = 0; i < entry.count(); i++) {
        str_val += std::to_string(entry.itemAt(i, Type2Type<MINT32>())) + " ";
      }
    } break;
    case TYPE_MFLOAT: {
      for (size_t i = 0; i < entry.count(); i++) {
        str_val += std::to_string(entry.itemAt(i, Type2Type<MFLOAT>())) + " ";
      }
    } break;
    case TYPE_MINT64: {
      for (size_t i = 0; i < entry.count(); i++) {
        str_val += std::to_string(entry.itemAt(i, Type2Type<MINT64>())) + " ";
      }
    } break;
    case TYPE_MDOUBLE: {
      for (size_t i = 0; i < entry.count(); i++) {
        str_val += std::to_string(entry.itemAt(i, Type2Type<MDOUBLE>())) + " ";
      }
    } break;
    case TYPE_MRational: {
      for (size_t i = 0; i < entry.count(); i++) {
        MRational item = entry.itemAt(i, Type2Type<MRational>());
        str_val += "[" + std::to_string(item.numerator) + " / " +
                   std::to_string(item.denominator) + "] ";
      }
    } break;
    case TYPE_MPoint: {
      for (size_t i = 0; i < entry.count(); i++) {
        MPoint item = entry.itemAt(i, Type2Type<MPoint>());
        str_val +=
            "(" + std::to_string(item.x) + ", " + std::to_string(item.y) + ") ";
      }
    } break;
    case TYPE_MSize: {
      for (size_t i = 0; i < entry.count(); i++) {
        MSize item = entry.itemAt(i, Type2Type<MSize>());
        str_val +=
            "(" + std::to_string(item.w) + ", " + std::to_string(item.h) + ") ";
      }
    } break;
    case TYPE_MRect: {
      for (size_t i = 0; i < entry.count(); i++) {
        MRect item = entry.itemAt(i, Type2Type<MRect>());
        str_val += "(" + std::to_string(item.p.x) + ", " +
                   std::to_string(item.p.y) + ", " + std::to_string(item.s.w) +
                   ", " + std::to_string(item.s.h) + ") ";
      }
    } break;
    default:
      break;
  }
  return str_val;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::dumpMeta(const IMetadata* meta) -> void {
  for (size_t i = 0; i < meta->count(); i++) {
    IMetadata::IEntry entry = meta->entryAt(i);
    std::string valueString = getValueString(entry);
    MY_LOGD("%#x => %s", entry.tag(), valueString.c_str());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::appendCustomerMeta(const EAppendStage& appendStage,
                                       IMetadata* appControlMeta,
                                       IMetadata* appResultMeta,
                                       IMetadata* halMeta) -> int {
  MY_LOGD_IF(mLogLevel >= 1, "+ %d", appendStage);
  std::shared_ptr<IMetadata> appendAppControlMeta =
      std::make_shared<IMetadata>();
  std::shared_ptr<IMetadata> appendAppResultMeta =
      std::make_shared<IMetadata>();
  std::shared_ptr<IMetadata> appendHalMeta = std::make_shared<IMetadata>();

  switch (appendStage) {
    case EAppendStage::Device:
      appendMetaAtDevice(appControlMeta, appendAppControlMeta.get());
      break;
    case EAppendStage::Pipeline:
      appendMetaAtPipeline(appControlMeta, appResultMeta, halMeta,
                           appendAppControlMeta.get(),
                           appendAppResultMeta.get(), appendHalMeta.get());
      break;
    default:
      MY_LOGW("Unknown append stage");
      return -1;
  }

  // check appended meta is not nullptr and size is not zero.
  // print debug log if append behavior is implemented.
  //
  if (appendAppControlMeta != nullptr && appendAppControlMeta->count() > 0) {
    // print debug log to dump appended meta ()
    MY_LOGD("appendAppControlMeta count=%d", appendAppControlMeta->count());
    dumpMeta(appendAppControlMeta.get());
    // append
    *appControlMeta += *appendAppControlMeta;
    if (mLogLevel >= 1) {
      MY_LOGD("appControlMeta count=%d", appControlMeta->count());
      dumpMeta(appControlMeta);
    }
  }
  //
  if (appendAppResultMeta != nullptr && appendAppResultMeta->count() > 0) {
    // print debug log to dump appended meta ()
    MY_LOGD("appendAppResultMeta count=%d", appendAppResultMeta->count());
    dumpMeta(appendAppResultMeta.get());
    // append
    *appResultMeta += *appendAppResultMeta;
    if (mLogLevel >= 1) {
      MY_LOGD("appResultMeta count=%d", appResultMeta->count());
      dumpMeta(appResultMeta);
    }
  }
  //
  if (appendHalMeta != nullptr && appendHalMeta->count() > 0) {
    // print debug log to dump appended meta ()
    MY_LOGD("appendHalMeta count=%d", appendHalMeta->count());
    dumpMeta(appendHalMeta.get());
    // append
    *halMeta += *appendHalMeta;
    if (mLogLevel >= 1) {
      MY_LOGD("halMeta count=%d", halMeta->count());
      dumpMeta(halMeta);
    }
  }
  MY_LOGD_IF(mLogLevel >= 1, "-");
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::destroy() -> void {
  MY_LOGW("Not Implement");
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::appendMetaAtDevice(const IMetadata* appControlMeta,
                                       IMetadata* appendAppControlMeta) -> int {
  // This API is for customer to append mtk vendor tag into appControlMeta.
  // Customer can check the control metadata in appControlMeta, and append
  // the metadata that camera hal needs into appendAppControlMeta.
  // Please note that the more metadata appended, the more copied overhead.

  // Reference.
  // 1. add MFNR tag while doing capture.
  if (NSCam::Utils::Properties::property_get_int32(
          "vendor.camera.debug.metaUpdater.appendMFNR", 0)) {
    MUINT8 capture_intent = MTK_CONTROL_CAPTURE_INTENT_PREVIEW;
    if (IMetadata::getEntry<MUINT8>(appControlMeta, MTK_CONTROL_CAPTURE_INTENT,
                                    capture_intent) &&
        capture_intent == MTK_CONTROL_CAPTURE_INTENT_PREVIEW) {
      IMetadata::setEntry<MINT32>(appendAppControlMeta,
                                  MTK_MFNR_FEATURE_MFB_MODE,
                                  MTK_MFNR_FEATURE_MFB_MFLL);
    }
  }
  // 2. set MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING by property
  MINT32 capture_hint = NSCam::Utils::Properties::property_get_int32(
        "vendor.camera.debug.metaUpdater.setHintForCustomTuning", -1);
  if (capture_hint != -1) {
    IMetadata::setEntry<MINT32>(appendAppControlMeta,
                                MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING,
                                capture_hint);
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::appendMetaAtPipeline(const IMetadata* appControlMeta,
                                         const IMetadata* appResultMeta,
                                         const IMetadata* halMetadat,
                                         IMetadata* appendAppControlMeta,
                                         IMetadata* appendAppResultMeta,
                                         IMetadata* appendhalMeta) -> int {
  MY_LOGW("Not Implement");
  return 0;
}
