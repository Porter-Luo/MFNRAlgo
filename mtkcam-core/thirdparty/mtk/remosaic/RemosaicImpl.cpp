/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2018. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "RemosaicProvider"
static const char* __CALLERNAME__ = LOG_TAG;
//
#include <stdlib.h>

#include <memory>
#include <set>
#include <sstream>
#include <vector>
#include <map>
#include <utility>

#include "MTKDngOp.h"
#include "mtkcam-interfaces/feature/sensormodehelper/SensorModeHelper_Utils.h"
#include "mtkcam-interfaces/feature/sensormodehelper/types.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h"
#include "mtkcam-interfaces/pipeline/hwnode/NodeId.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/hw/IPlugProcessing.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Format.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
static MTKDngOp* MyDngop;
static DngOpResultInfo MyDngopResultInfo;
static DngOpImageInfo MyDngopImgInfo;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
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
//
#define FUNCTION_SCOPE                                                       \
  auto __scope_logger__ = [](char const* f) -> std::shared_ptr<const char> { \
    CAM_ULOGMD("(%d)[%s] + ", ::gettid(), f);                                \
    return std::shared_ptr<const char>(                                      \
        f, [](char const* p) { CAM_ULOGMD("(%d)[%s] -", ::gettid(), p); });  \
  }(__FUNCTION__)
//
#define __DEBUG  // enable debug
#ifdef __DEBUG

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_REMOSAIC);
#define FUNCTION_TRACE() CAM_TRACE_CALL()
#define FUNCTION_TRACE_NAME(name) CAM_TRACE_NAME(name)
#define FUNCTION_TRACE_BEGIN(name) CAM_TRACE_BEGIN(name)
#define FUNCTION_TRACE_END() CAM_TRACE_END()
#define FUNCTION_TRACE_ASYNC_BEGIN(name, cookie) \
  CAM_TRACE_ASYNC_BEGIN(name, cookie)
#define FUNCTION_TRACE_ASYNC_END(name, cookie) CAM_TRACE_ASYNC_END(name, cookie)
#else
#define FUNCTION_TRACE()
#define FUNCTION_TRACE_NAME(name)
#define FUNCTION_TRACE_BEGIN(name)
#define FUNCTION_TRACE_END()
#define FUNCTION_TRACE_ASYNC_BEGIN(name, cookie)
#define FUNCTION_TRACE_ASYNC_END(name, cookie)
#endif
//
#define ASSERT(cond, msg)          \
  do {                             \
    if (!(cond)) {                 \
      printf("Failed: %s\n", msg); \
      return;                      \
    }                              \
  } while (0)
#define ISO_THRESHOLD_4CellSENSOR (800)  // ISO threshold
//
using NSCam::MRect;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::Raw;
using NSCam::SensorMap;
using NSCam::utility::ICamsysSensorInfoHelper;
using NSCam::utility::RemosaicSceneParams;
using NSCam::utility::SeamlessSceneParams;
using NSCam::utility::SensorModeType;
/******************************************************************************
 *
 ******************************************************************************/
template <typename T>
inline MBOOL tryGetMetadata(NSCam::IMetadata const* metadata,
                            MUINT32 const tag,
                            T& rVal) {
  if (metadata == NULL) {
    MY_LOGE("InMetadata == NULL");
    return MFALSE;
  }

  NSCam::IMetadata::IEntry entry = metadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, NSCam::Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<mcam::IImageBuffer> createWorkingBuffer(char const* szName,
                                                         MINT32 format,
                                                         NSCam::MSize size) {
  FUNCTION_TRACE();
  // query format
  MUINT const usage =
     (mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
    mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_HW_CAMERA_WRITE);
  // create buffer
  mcam::IImageBufferAllocator::ImgParam imgParam =
      mcam::IImageBufferAllocator::ImgParam((NSCam::EImageFormat)format,
                                                                   size, usage);
  MUINT32 plane = NSCam::Utils::Format::queryPlaneCount(format);
  for (MUINT32 i = 0; i < plane; i++) {
    imgParam.strideInByte[i] =
        NSCam::Utils::Format::queryPlaneWidthInPixels(format, i, size.w) *
        NSCam::Utils::Format::queryPlaneBitsPerPixel(format, i) / 8;
  }

  std::shared_ptr<mcam::IImageBufferHeap> pHeap =
      mcam::IImageBufferHeapFactory::create(LOG_TAG, "WorkingBuf", imgParam);

  if (pHeap == NULL) {
    MY_LOGE("working buffer[%s]: create heap failed", LOG_TAG);
    return NULL;
  }
  std::shared_ptr<mcam::IImageBuffer> pImageBuffer =
      pHeap->createImageBuffer();
  if (pImageBuffer == NULL) {
    MY_LOGE("working buffer[%s]: create image buffer failed", LOG_TAG);
    return NULL;
  }

  // lock buffer
  if (!(pImageBuffer->lockBuf(LOG_TAG, usage))) {
    MY_LOGE("working buffer[%s]: lock image buffer failed", LOG_TAG);
    return NULL;
  }

  return pImageBuffer;
}

/******************************************************************************
 *
 ******************************************************************************/
void dumpBuffer(mcam::IImageBuffer* pBuf, const char* filename,
                                                          const char* fileext) {
#define dumppath "/data/vendor/camera_dump/RemosaicProc"
  char fname[256];
  int ret = 0;
  ret = snprintf(fname, sizeof(fname), "%s/%s_%dx%d.%s", dumppath, filename,
                           pBuf->getImgSize().w, pBuf->getImgSize().h, fileext);
  if (ret < 0) {
    MY_LOGE("snprintf failed!");
  }
  pBuf->saveToFile(fname);
#undef dumppath
}

/******************************************************************************
 *
 ******************************************************************************/
class RemosaicProviderImpl : public NSCam::NSPipelinePlugin::
                                                          RawPlugin::IProvider {
  typedef NSCam::NSPipelinePlugin::RawPlugin::Property Property;
  typedef NSCam::NSPipelinePlugin::RawPlugin::Selection Selection;
  typedef NSCam::NSPipelinePlugin::RawPlugin::SessionParam SessionParam;
  typedef NSCam::NSPipelinePlugin::RawPlugin::SensorConfigParam
                                                              SensorConfigParam;
  typedef NSCam::NSPipelinePlugin::RawPlugin::SensorSelection SensorSelection;
  typedef NSCam::NSPipelinePlugin::RawPlugin::Request::Ptr RequestPtr;
  typedef NSCam::NSPipelinePlugin::RawPlugin::RequestCallback::Ptr
                                                             RequestCallbackPtr;

 public:
  virtual void set(MINT32 iOpenId, MINT32 iOpenId2) {
    MY_LOGD("set openId:%d openId2:%d", iOpenId, iOpenId2);
  }

  virtual const Property& property() {
    FUNCTION_SCOPE;
    if (!minited) {
      mprop.mName = "MTK Remosaic";
      mprop.mFeatures = NSCam::NSPipelinePlugin::MTK_FEATURE_REMOSAIC;
      mprop.mInPlace = MTRUE;
      minited = true;
    }
    return mprop;
  }
  // check sensor output type preference
  virtual void sessionConfig(const SessionParam& param) {
    NSCam::IMetadata const* pAppMeta = param.pAppMetadata;
    // ------------
    // Parsing Config customer define 4 cell preference IDs
    // ------------
    auto const& prefer4CellInCropEntry = pAppMeta->entryFor(
        MTK_SEAMLESS_FEATURE_CONFIG_CELL_CROP_SENSOR_IDS);
    auto const& prefer4CellInFullEntry = pAppMeta->entryFor(
      MTK_SEAMLESS_FEATURE_CONFIG_CELL_FULL_SENSOR_IDS);
    MY_LOGD("Numer of prefer 4 cell Crop=%d, Full=%d",
            prefer4CellInCropEntry.count(), prefer4CellInFullEntry.count());
    mPrefer4CellCrop.clear();
    mPrefer4CellFull.clear();
    for ( size_t i = 0; i < prefer4CellInCropEntry.count(); i++ ) {
      mPrefer4CellCrop.push_back(
          prefer4CellInCropEntry.itemAt(i, NSCam::Type2Type<MINT32>()));
    }
    for ( size_t i = 0; i < prefer4CellInFullEntry.count(); i++ ) {
      mPrefer4CellFull.push_back(
          prefer4CellInFullEntry.itemAt(i, NSCam::Type2Type<MINT32>()));
    }
    // ------------
    // adb for prefer 4 cell sensor
    // ------------
    int32_t adbSetPrefer4Cell =
        NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.seamless.prefer4cell", 0);
    for (auto const& sensorId : param.vSensorId) {
      char key[256];
      if (snprintf(key, sizeof(key),
          "vendor.debug.camera.seamless.prefer4cell.%d"
          , sensorId) < 0) {
        MY_LOGW("snprintf failed");
      }
      uint32_t adbConfigThisCamEn4cell =
          NSCam::Utils::Properties::property_get_int32(key, 0);
      if (adbSetPrefer4Cell == 1 || adbConfigThisCamEn4cell == 1) {
        mPrefer4CellCrop.push_back(sensorId);
        mPrefer4CellFull.push_back(sensorId);
        MY_LOGD("ADB set sensor %d prefer 4 cell", sensorId);
      }
    }
    mForceScenario = false;
  }
  // return supported scenario
  virtual bool configSensorScenario(SensorConfigParam& param) {
    FUNCTION_SCOPE;
    FUNCTION_TRACE();

    // check if the sensor is a 4cell sensor
    int32_t sensorId = param.mSensorId;
    std::shared_ptr<ICamsysSensorInfoHelper> pCamsysSensorInfoHelper =
          ICamsysSensorInfoHelper::getInstance();
    ICamsysSensorInfoHelper::e4CellSensorPattern fcellSensorPattern =
        pCamsysSensorInfoHelper->get4CellSensorPattern(sensorId);
    mSensorType.emplace(std::make_pair(sensorId, fcellSensorPattern));
    if (fcellSensorPattern ==
          ICamsysSensorInfoHelper::e4CellSensorPattern_Unknown) {
      MY_LOGI("Sensor(%d) is not a 4cell sensor", sensorId);
      return false;
    } else if (fcellSensorPattern ==
          ICamsysSensorInfoHelper::e4CellSensorPattern_Unpacked) {
      param.mSensorScenario |= NSCam::SMH::Scenario::kFullMode;
    } else {
      param.mSensorScenario |= NSCam::SMH::Scenario::kFullMode;
      param.mSensorScenario |= NSCam::SMH::Scenario::kCropMode;
    }

    MY_LOGD("Remosaic config sensor(%d) sensorScenario:%s", param.mSensorId,
             NSCam::SMH::toString(static_cast<NSCam::SMH::Scenario>(
                param.mSensorScenario)).c_str());
    return true;
  }

  virtual bool negotiateSensorScenario(SensorSelection& sel) {
    int32_t sensorId = sel.mSensorId;
    bool isSwRMSensor = false;
    auto itr = mSensorType.find(sensorId);
    if (itr == mSensorType.end()) {
      MY_LOGW("Sensor(%d) does not config", sensorId);
      return false;
    }
    if (itr->second == ICamsysSensorInfoHelper::e4CellSensorPattern_Unknown) {
      MY_LOGI("Sensor(%d) is not a 4cell sensor", sensorId);
      return false;
    } else if (itr->second ==
        ICamsysSensorInfoHelper::e4CellSensorPattern_Unpacked) {
      isSwRMSensor = true;
    }
    // check app meta
    if (sel.mIMetadataApp.getControl() == NULL) {
      MY_LOGE("app control meta should not be null");
      return false;
    }
    NSCam::IMetadata* pAppMeta = sel.mIMetadataApp.getControl().get();
    mIsDng = false;

    if (sel.mState.mSensorModeType.first) {
      // MTK SAT or App hints specific sensor mode
      const auto &sensorModeType = sel.mState.mSensorModeType.second;
      if (sensorModeType == SensorModeType::CROP) {
        sel.mDecision.mSensorScenario =
          NSCam::SMH::kCropMode | NSCam::SMH::kBayerPattern;
      } else if (sensorModeType == SensorModeType::FULL) {
        sel.mDecision.mSensorScenario =
          NSCam::SMH::kFullMode | NSCam::SMH::kBayerPattern;
      } else if (sensorModeType == SensorModeType::CROP_4CELL) {
        sel.mDecision.mSensorScenario =
          NSCam::SMH::kCropMode | NSCam::SMH::k4CellPattern;
      } else if (sensorModeType == SensorModeType::FULL_4CELL) {
        sel.mDecision.mSensorScenario =
          NSCam::SMH::kFullMode | NSCam::SMH::k4CellPattern;
      } else {
        MY_LOGD("Not a remosaic scenario");
        return false;
      }
      MY_LOGD("Specific sensor %d scenario %d", sensorId, sensorModeType);
      mForceScenario = true;
    } else {  // original flow (non-scenario control or MTKSAT)
      std::shared_ptr<ICamsysSensorInfoHelper> pCamsysSensorInfoHelper =
          ICamsysSensorInfoHelper::getInstance();
      std::set<uint32_t> fullScenes;
      std::set<uint32_t> cropScenes;
      if (sel.mState.mFnGetSensorMode != nullptr) {
        fullScenes = sel.mState.mFnGetSensorMode(
                        sensorId, NSCam::SMH::Scenario::kFullMode);
        cropScenes = sel.mState.mFnGetSensorMode(
                        sensorId, NSCam::SMH::Scenario::kCropMode);
      }
      auto& params = getScenarioParams(sensorId, fullScenes, cropScenes);

      // check if full raw output
      if (sel.mState.vImage_Output_RAWs.size() > 0) {
        if (params.fullScene < 0) {
          MY_LOGE("no full scene exists");
          return false;
        }
        if (sel.mState.vImage_Output_RAWs.begin()->second.size() > 0) {
          if (!checkRawSize(sensorId, params.fullScene,
            sel.mState.vImage_Output_RAWs.begin()->second[0]->getImgSize())) {
              return false;
          }
        }
      }
      uint32_t scenario = NSCam::SMH::Scenario::kNoN;
      if (isSwRMSensor) {  // current only support sw rm full mode
        if (params.fullScene != -1) {
          scenario = NSCam::SMH::Scenario::kFullMode;
          scenario |= NSCam::SMH::get_cell_type(sensorId, params.fullScene);
        }
      } else {
        bool needISZ = false;
        const auto &sensorModeType = sel.mState.mSensorModeType.second;
        if ((sensorModeType == SensorModeType::CROP) ||
            (sensorModeType == SensorModeType::CROP_4CELL)) {
          needISZ = true;
        }

        if (!mIsDng && needISZ && (params.cropScene != -1)) {
          scenario = NSCam::SMH::Scenario::kCropMode;
          scenario |= NSCam::SMH::get_cell_type(sensorId, params.cropScene);
        } else if (params.fullScene != -1) {
          scenario = NSCam::SMH::Scenario::kFullMode;
          scenario |= NSCam::SMH::get_cell_type(sensorId, params.fullScene);
        }
      }
      if (scenario == NSCam::SMH::Scenario::kNoN) {
        MY_LOGD("Cannot get a remosaic scenario");
        return false;
      } else {
        sel.mDecision.mSensorScenario = scenario;
      }
    }
    if (!sel.mState.mSeamlessEn) {
      if (sel.mSensorId != sel.mConfigMasterSensorId) {
        // check if the requested sensor is the master sensor in configuration
        MY_LOGW("Remosaic request sensor(%d) is not the master sensor(%d) "
                "in configuration, do not support remosaic reconfig",
                sel.mSensorId, sel.mConfigMasterSensorId);
        return false;
      }
      sel.mDecision.mSwitchPolicy =
          NSCam::SMH::SwitchPolicy::kPipelineReconfigure;
    }

    MY_LOGD("Remosaic request sensor(%d) sensorScenario:%s", sensorId,
             NSCam::SMH::toString(static_cast<NSCam::SMH::Scenario>(
                sel.mDecision.mSensorScenario)).c_str());

    return true;
  }

  virtual bool negotiate(Selection& sel) {
    FUNCTION_SCOPE;
    FUNCTION_TRACE();

    mDumpBuffer = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.RemosaicDump", 0);
    mEnable = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.remo.enable", -1);
    int config_proc_raw = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.cfg.ProcRaw", -1);
    int raw_type = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.raw.type", -1);
    int afraw = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.afraw", -1);
    if (mEnable == -1 &&
        (config_proc_raw == 1 || raw_type == 0 || afraw == 1)) {
      mEnable = 0;
    }

    if (sel.mState.mIsPIP) {
      MY_LOGW("cannot get enable remosaic capture due to PIP");
      return false;
    }
    int32_t sensorId = sel.mSensorId;
    std::shared_ptr<ICamsysSensorInfoHelper > pCamsysSensorInfoHelper =
        ICamsysSensorInfoHelper::getInstance();
    auto itr = mSensorType.find(sensorId);
    if (itr == mSensorType.end()) {
      MY_LOGW("Sensor(%d) does not config", sensorId);
      return false;
    }
    if (itr->second == ICamsysSensorInfoHelper::e4CellSensorPattern_Unknown) {
      MY_LOGI("Sensor(%d) is not a 4cell sensor", sensorId);
      return false;
    }
    if (!((sel.mState.mSensorScenario & NSCam::SMH::Scenario::kFullMode) ||
        (sel.mState.mSensorScenario & NSCam::SMH::Scenario::kCropMode))) {
      MY_LOGW("Sensor(%d) scene(%d) scenario(%s) not a remosaic scenario!!",
              sensorId, sel.mState.mSensorMode,
              NSCam::SMH::toString(static_cast<NSCam::SMH::Scenario>(
                sel.mState.mSensorScenario)).c_str());
      return false;
    }

    if (itr->second == ICamsysSensorInfoHelper::e4CellSensorPattern_Unpacked) {
      std::shared_ptr<NSCam::IPlugProcessing> pPlugProcessing =
          NSCam::IPlugProcessing::createInstance(
              (MUINT32)NSCam::IPlugProcessing::PLUG_ID_FCELL,
              (NSCam::IPlugProcessing::DEV_ID)sensorId);

      MBOOL ack = MFALSE;
      pPlugProcessing->sendCommand(NSCam::NSCamPlug::ACK, (MINTPTR)&ack);
      if (!ack) {
        MY_LOGE("FIX ME: have no ACK of SW-remosaic plugin!!");
        return false;
      }
      MY_LOGD("Update InPlace property for sw-remosaic");
      mprop.mInPlace = MFALSE;
    }

    if (sel.mIMetadataApp.getControl() != NULL) {
      NSCam::IMetadata* pAppMeta = sel.mIMetadataApp.getControl().get();
      NSCam::IMetadata::IEntry const eCap_intent =
          pAppMeta->entryFor(MTK_CONTROL_CAPTURE_INTENT);
      if (!eCap_intent.isEmpty() &&
          (eCap_intent.itemAt(0, NSCam::Type2Type<MUINT8>()) ==
               MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD ||
           eCap_intent.itemAt(0, NSCam::Type2Type<MUINT8>()) ==
               MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT ||
           eCap_intent.itemAt(0, NSCam::Type2Type<MUINT8>()) ==
               MTK_CONTROL_CAPTURE_INTENT_PREVIEW)) {
        MY_LOGD("disable remosaic for VSS or preview");
        return false;
      }
      NSCam::IMetadata::IEntry const eDoRemosaic =
          pAppMeta->entryFor(MTK_CONTROL_CAPTURE_REMOSAIC_EN);
      if (!mForceScenario && (eDoRemosaic.isEmpty() ||
           eDoRemosaic.itemAt(0, NSCam::Type2Type<MINT32>()) != 1) &&
          !mIsDng) {
        MY_LOGD("disable remosaic because AP didn't enable and no full rawout");
        return false;
      }
      NSCam::IMetadata::IEntry const eisCshot =
          pAppMeta->entryFor(MTK_CSHOT_FEATURE_CAPTURE);
      if (!eisCshot.isEmpty() &&
                          eisCshot.itemAt(0, NSCam::Type2Type<MINT32>()) == 1) {
        MY_LOGD("disable remosaic for Cshot");
        return false;
      }
      // check if raw output size is acceptable
      if (!mIsDng && (sel.mState.vImage_Output_RAWs.size() > 0)) {
        if (sel.mState.vImage_Output_RAWs.begin()->second.size() > 0) {
          if (!checkRawSize(sensorId, sel.mState.mSensorMode,
            sel.mState.vImage_Output_RAWs.begin()->second[0]->getImgSize())) {
              return false;
          }
        }
      }
      // for cropped zoom capture
      MFLOAT zoomRatio = 1.0;
      if (!tryGetMetadata<MFLOAT>(
           pAppMeta, MTK_CONTROL_HAL_ZOOM_RATIO, zoomRatio)) {
        MY_LOGE("MTK_CONTROL_HAL_ZOOM_RATIO meta not found!");
      }
      if (zoomRatio < 1.0) {
        MY_LOGW("current disable remosaic for UltraWide (zoom ratio < 1x)");
        return false;
      }
    } else {
      MY_LOGE("app control meta should not be null");
      return false;
    }
    // flashOn
    mbFlashOn = sel.mState.mFlashFired;
    mRealIso = sel.mState.mPredictIso;
    if (!IsEnableRemosaic()) {
      MY_LOGW("disable remosaic");
      return false;
    }

    // update MTK_HAL_REQUEST_REMOSAIC_ENABLE for ae_mgr
    {
      NSCam::NSPipelinePlugin::MetadataPtr pHalAddtional =
                                           std::make_shared<NSCam::IMetadata>();
      NSCam::IMetadata* pHalMeta = pHalAddtional.get();
      NSCam::IMetadata::setEntry<MUINT8>(pHalMeta,
                                    MTK_HAL_REQUEST_REMOSAIC_ENABLE, (MUINT8)1);
      sel.mIMetadataHal.setAddtional(pHalAddtional);
    }

    if (sel.mState.mSensorScenario & NSCam::SMH::Scenario::kCropMode) {
      if (sel.mState.mZslRequest && sel.mState.mZslPoolReady) {
        sel.mDecision.mZslEnabled = NSCam::ZslPolicy::eZslFlow_PREFER_ON;
      }
    }

    sel.mIBufferFull
        .setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER10)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER12)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER10_UNPAK)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER12_UNPAK)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER10_MIPI)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER16_APPLY_LSC)
        .addAcceptedFormat(NSCam::eImgFmt_UFBC_BAYER8)
        .addAcceptedFormat(NSCam::eImgFmt_UFBC_BAYER10)
        .addAcceptedFormat(NSCam::eImgFmt_UFBC_BAYER12)
        .addAcceptedFormat(NSCam::eImgFmt_UFBC_BAYER14)
        .addAcceptedSize(NSCam::NSPipelinePlugin::eImgSize_Full);

    sel.mOBufferFull
        .setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER10)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER12)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER10_UNPAK)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER12_UNPAK)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER10_MIPI)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER16_APPLY_LSC)
        .addAcceptedFormat(NSCam::eImgFmt_UFBC_BAYER8)
        .addAcceptedFormat(NSCam::eImgFmt_UFBC_BAYER10)
        .addAcceptedFormat(NSCam::eImgFmt_UFBC_BAYER12)
        .addAcceptedFormat(NSCam::eImgFmt_UFBC_BAYER14)
        .addAcceptedSize(NSCam::NSPipelinePlugin::eImgSize_Full);
    sel.mAlignInputFmt = true;

    sel.mIMetadataDynamic.setRequired(MTRUE);
    sel.mIMetadataApp.setRequired(MTRUE);
    sel.mIMetadataHal.setRequired(MTRUE);
    sel.mOMetadataApp.setRequired(MTRUE);
    sel.mOMetadataHal.setRequired(MTRUE);

    return true;
  }

  virtual void init() {
    FUNCTION_SCOPE;
    FUNCTION_TRACE();
  }

  virtual bool process(RequestPtr pRequest,
                       RequestCallbackPtr pCallback = nullptr) {
    FUNCTION_SCOPE;
    FUNCTION_TRACE();

    std::shared_ptr<ICamsysSensorInfoHelper > pCamsysSensorInfoHelper =
        ICamsysSensorInfoHelper::getInstance();
    ICamsysSensorInfoHelper::e4CellSensorPattern fcellSensorPattern =
        pCamsysSensorInfoHelper->get4CellSensorPattern(pRequest->mSensorId);

    if (fcellSensorPattern ==
        ICamsysSensorInfoHelper::e4CellSensorPattern_Packed) {
      MY_LOGD(" by-pass emplace buffer for HW-remosaic");
      if (pCallback != nullptr) {
        MY_LOGD("callback request");
        pCallback->onCompleted(pRequest, true);
      }
      return true;
    }

    bool checkData = true;
    if (pRequest->mIBufferFull != nullptr) {
      mcam::IImageBuffer* pImgBuffer = pRequest->mIBufferFull->acquire();
      if (pImgBuffer != nullptr) {
        MY_LOGD("[IN] Full image VA: 0x%" PRIxPTR "", pImgBuffer->getBufVA(0));
      } else {
        MY_LOGE("[IN] Full image empty");
        checkData = false;
      }
    } else {
      MY_LOGE("[IN] Buffer handler is nullptr");
      checkData = false;
    }

    if (pRequest->mOBufferFull != nullptr) {
      mcam::IImageBuffer* pImgBuffer = pRequest->mOBufferFull->acquire();
      if (pImgBuffer != nullptr) {
        MY_LOGD("[OUT] Full image VA: 0x%" PRIxPTR "", pImgBuffer->getBufVA(0));
      } else {
        MY_LOGE("[OUT] Full image empty");
        checkData = false;
      }
    } else {
      MY_LOGE("[OUT] Buffer handler is nullptr");
      checkData = false;
    }

    if (pRequest->mIMetadataDynamic != nullptr) {
      NSCam::IMetadata* meta = pRequest->mIMetadataDynamic->acquire();
      if (meta != NULL) {
        MY_LOGD("[IN] Dynamic metadata count: %u", meta->count());
      } else {
        MY_LOGD("[IN] Dynamic metadata empty");
        checkData = false;
      }
    }

    if (!checkData) {
      if (pCallback != nullptr) {
        MY_LOGE("callback failed request with invalid data");
        pCallback->onCompleted(pRequest, false);
      }
      return true;
    }

    mcam::IImageBuffer* pInBuf = pRequest->mIBufferFull->acquire();
    if (mDumpBuffer) {
      dumpBuffer(pInBuf, "4cell-OriginalRawBuf", "raw");
    }
    void* pInVa = reinterpret_cast<void*>(pInBuf->getBufVA(0));
    int nImgWidth = pInBuf->getImgSize().w;
    int nImgHeight = pInBuf->getImgSize().h;
    int nBufSize = pInBuf->getBufSizeInBytes(0);
    int nImgStride = pInBuf->getBufStridesInBytes(0);

#if MTKCAM_REMOSAIC_UNPACK_INOUTPUT_SUPPORT
    mcam::IImageBuffer* pUpkOutBuf = pInBuf;
    void* pUpkOutVa = pInVa;
#else
    auto pShareBuf = createWorkingBuffer("Fcell", NSCam::eImgFmt_BAYER10_UNPAK,
                                         pInBuf->getImgSize());
    mcam::IImageBuffer* pUpkOutBuf = pShareBuf.get();
    if (pUpkOutBuf == nullptr) {
      MY_LOGE("createWorkingBuffer fails, out-of-memory?");
      return false;
    }
    void* pUpkOutVa = reinterpret_cast<void*>(pUpkOutBuf->getBufVA(0));
    // unpack algorithm
    MY_LOGD("Unpack +");
    MyDngop = MyDngop->createInstance(DRV_DNGOP_UNPACK_OBJ_SW);
    MyDngopImgInfo.Width = nImgWidth;
    MyDngopImgInfo.Height = nImgHeight;
    MyDngopImgInfo.Stride_src = nImgStride;
    MyDngopImgInfo.Stride_dst = pUpkOutBuf->getBufStridesInBytes(0);
    MyDngopImgInfo.BIT_NUM = 10;
    MyDngopImgInfo.BIT_NUM_DST = 10;
    MUINT32 buf_size = DNGOP_BUFFER_SIZE(nImgWidth * 2, nImgHeight);
    MyDngopImgInfo.Buff_size = buf_size;
    MyDngopImgInfo.srcAddr = pInVa;
    MyDngopResultInfo.ResultAddr = pUpkOutVa;
    MyDngop->DngOpMain(reinterpret_cast<void*>(&MyDngopImgInfo),
                                   reinterpret_cast<void*>(&MyDngopResultInfo));
    MyDngop->destroyInstance(MyDngop);
    MY_LOGD("Unpack -");
    MY_LOGD("unpack processing. va[in]:%p, va[out]:%p", MyDngopImgInfo.srcAddr,
            MyDngopResultInfo.ResultAddr);
    MY_LOGD(
        "img size(%dx%d) src stride(%d) bufSize(%d) -> dst stride(%d) "
        "bufSize(%zu)",
        nImgWidth, nImgHeight, MyDngopImgInfo.Stride_src, nBufSize,
        MyDngopImgInfo.Stride_dst, pUpkOutBuf->getBufSizeInBytes(0));
    if (mDumpBuffer) {
      dumpBuffer(pUpkOutBuf, "4cell-UnpackedBuf", "raw");
    }
#endif
    // Step 1: Init Fcell Library
    NSCam::PlugInitParam initParam;
    initParam.openId = pRequest->mSensorId;
    initParam.img_w = nImgWidth;
    initParam.img_h = nImgHeight;

    std::shared_ptr<NSCam::IPlugProcessing> pPlugProcessing =
        NSCam::IPlugProcessing::createInstance(
            (MUINT32)NSCam::IPlugProcessing::PLUG_ID_FCELL,
            (NSCam::IPlugProcessing::DEV_ID)pRequest->mSensorId);
    pPlugProcessing->sendCommand(NSCam::NSCamPlug::SET_PARAM,
                                 NSCam::IPlugProcessing::PARAM_INIT,
                                 (MINTPTR)&initParam);

    bool res = true;
    res = pPlugProcessing->init(NSCam::IPlugProcessing::OP_MODE_SYNC);
    if (res == true)
      MY_LOGD("REMOSAIC - Libinit");
    pPlugProcessing->waitInitDone();

    // Step 2: Prepare parameters to call Fcell library
    MINT32 sensor_order;
    pPlugProcessing->sendCommand(NSCam::NSCamPlug::GET_PARAM,
                                 (MINTPTR)&sensor_order);
    MY_LOGD("Sensor order get from lib (%d)", sensor_order);

#if !MTKCAM_REMOSAIC_UNPACK_INOUTPUT_SUPPORT
    auto pShareOutBuf = createWorkingBuffer(
                  "Fcell", NSCam::eImgFmt_BAYER10_UNPAK, pInBuf->getImgSize());
    mcam::IImageBuffer* pFcellUpkOutBuf = pShareOutBuf.get();
    if (pFcellUpkOutBuf == nullptr) {
      MY_LOGE("createWorkingBuffer fails, out-of-memory?");
      pPlugProcessing->uninit();
      return false;
    }
    void* pFcellUpkOutVa =
                          reinterpret_cast<void*>(pFcellUpkOutBuf->getBufVA(0));
    MY_LOGD("fcell processing: src buffer size(%zu) dst buffer size(%zu)",
            pUpkOutBuf->getBufSizeInBytes(0),
            pFcellUpkOutBuf->getBufSizeInBytes(0));
#else
    mcam::IImageBuffer* pFcellUpkOutBuf = pRequest->mOBufferFull->acquire();
    void* pOutVa = reinterpret_cast<void*>(pFcellUpkOutBuf->getBufVA(0));
    void* pFcellUpkOutVa = pOutVa;
#endif
    int16_t* pFcellImage = static_cast<int16_t*>(pUpkOutVa);
    if (pFcellImage == NULL) {
      MY_LOGE("pFcellImage allocate fail.");
    }
    int16_t* pOutImage = static_cast<int16_t*>(pFcellUpkOutVa);
    if (pOutImage == NULL) {
      MY_LOGE("pOutImage allocate fail.");
    }

    // Step 3: Process Fcell.
    struct timeval start, end;
    gettimeofday(&start, NULL);
    MY_LOGD("fcellprocess begin");
    NSCam::PlugProcessingParam ProcessingParam;
    ProcessingParam.src_buf_fd = pUpkOutBuf->getFD(0);
    ProcessingParam.dst_buf_fd = pFcellUpkOutBuf->getFD(0);
    ProcessingParam.img_w = nImgWidth;
    ProcessingParam.img_h = nImgHeight;
    ProcessingParam.src_buf_size = pUpkOutBuf->getBufSizeInBytes(0);
    ProcessingParam.dst_buf_size = pFcellUpkOutBuf->getBufSizeInBytes(0);
    ProcessingParam.src_buf = reinterpret_cast<uint16_t*>(pFcellImage);
    ProcessingParam.dst_buf = reinterpret_cast<uint16_t*>(pOutImage);
    {
      int analog_gain = 0, awb_rgain = 0, awb_ggain = 0, awb_bgain = 0;
      bool ret = 1;
      NSCam::IMetadata* inHalmeta = pRequest->mIMetadataHal->acquire();
      ret &= tryGetMetadata<MINT32>(inHalmeta, MTK_ANALOG_GAIN, analog_gain);
      ret &= tryGetMetadata<MINT32>(inHalmeta, MTK_AWB_RGAIN, awb_rgain);
      ret &= tryGetMetadata<MINT32>(inHalmeta, MTK_AWB_GGAIN, awb_ggain);
      ret &= tryGetMetadata<MINT32>(inHalmeta, MTK_AWB_BGAIN, awb_bgain);
      MY_LOGD(
          "ret = %d, analog_gain = %d, awb_rgain = %d, awb_ggain = %d, "
          "awb_bgain = %d",
          ret, analog_gain, awb_rgain, awb_ggain, awb_bgain);
      ProcessingParam.gain_awb_r = awb_rgain;
      ProcessingParam.gain_awb_gr = awb_ggain;
      ProcessingParam.gain_awb_gb = awb_ggain;
      ProcessingParam.gain_awb_b = awb_bgain;
      ProcessingParam.gain_analog = analog_gain;
    }

    if (pPlugProcessing->sendCommand(NSCam::NSCamPlug::PROCESS,
                                     (MINTPTR)(&ProcessingParam), (MINTPTR)0,
                                     (MINTPTR)0, (MINTPTR)0) != 0) {
      MY_LOGE("fcellprocess fails!!!\n");
      pPlugProcessing->uninit();
      return false;
    }
    gettimeofday(&end, NULL);
    MY_LOGD("fcell process finish, time: %ld ms.\n",
            1000 * (end.tv_sec - start.tv_sec) +
                (end.tv_usec - start.tv_usec) / 1000);
    if (mDumpBuffer) {
      dumpBuffer(pFcellUpkOutBuf, "4cell-RemosaicBuf", "raw");
    }
#if !MTKCAM_REMOSAIC_UNPACK_INOUTPUT_SUPPORT
    // pack algorithm
    mcam::IImageBuffer* pOutBuf = pRequest->mOBufferFull->acquire();
    void* pOutVa = reinterpret_cast<void*>(pOutBuf->getBufVA(0));
    MY_LOGD("Pack +");
    MyDngop = MyDngop->createInstance(DRV_DNGOP_PACK_OBJ_SW);
    MyDngopImgInfo.Width = nImgWidth;
    MyDngopImgInfo.Height = nImgHeight;
    MyDngopImgInfo.Stride_src = nImgWidth * 2;
    MyDngopImgInfo.Stride_dst = pOutBuf->getBufStridesInBytes(0);
    int bit_depth = 10;
    MyDngopImgInfo.BIT_NUM = bit_depth;
    MyDngopImgInfo.Bit_Depth = bit_depth;
    buf_size = DNGOP_BUFFER_SIZE(pOutBuf->getBufStridesInBytes(0), nImgHeight);
    MyDngopImgInfo.Buff_size = buf_size;
    MyDngopImgInfo.srcAddr = pFcellUpkOutVa;
    MyDngopResultInfo.ResultAddr = pOutVa;
    MyDngop->DngOpMain(reinterpret_cast<void*>(&MyDngopImgInfo),
                                   reinterpret_cast<void*>(&MyDngopResultInfo));
    MyDngop->destroyInstance(MyDngop);
    MY_LOGD("Pack -");
    if (mDumpBuffer) {
      dumpBuffer(pOutBuf, "4cell-PackedBuf", "raw");
    }
    MY_LOGD("pack processing. va[in]:%p, va[out]:%p", MyDngopImgInfo.srcAddr,
            MyDngopResultInfo.ResultAddr);
    MY_LOGD(
        "img size(%dx%d) src stride(%d) bufSize(%d) -> dst stride(%d) "
        "bufSize(%zu)",
        nImgWidth, nImgHeight, MyDngopImgInfo.Stride_src,
        MyDngopImgInfo.Buff_size, MyDngopImgInfo.Stride_dst,
        pOutBuf->getBufSizeInBytes(0));
    pUpkOutBuf->unlockBuf(LOG_TAG);
    pFcellUpkOutBuf->unlockBuf(LOG_TAG);
#endif
    mcam::IImageBuffer* pOutImgBuffer = pRequest->mOBufferFull->acquire();
    // need to set sensor order before enque to p2 driver
    pOutImgBuffer->setColorArrangement(sensor_order);
    pOutImgBuffer->syncCache(mcam::eCACHECTRL_FLUSH);

    if (pCallback != nullptr) {
      MY_LOGD("callback request");
      pCallback->onCompleted(pRequest, true);
    }

    pPlugProcessing->uninit();
    return true;
  }

  virtual void abort(std::vector<RequestPtr>& pRequests) { FUNCTION_SCOPE; }

  virtual void uninit() {
    FUNCTION_SCOPE;
    FUNCTION_TRACE();
  }

  virtual ~RemosaicProviderImpl() { FUNCTION_SCOPE; }

 private:
  // functions
  bool checkRawSize(const int32_t sensorId,
                    const int32_t scene,
                    const NSCam::MSize outRawSize) {
    std::shared_ptr<ICamsysSensorInfoHelper> pCamsysSensorInfoHelper =
          ICamsysSensorInfoHelper::getInstance();
    NSCam::MSize tgSize;
    if (!pCamsysSensorInfoHelper->getSensorSize(sensorId, scene, tgSize)) {
      MY_LOGE("cannot get sensor mode %d sensor TG size", scene);
      return false;
    }

    if (outRawSize.w < tgSize.w && outRawSize.h < tgSize.h) {
      MY_LOGW("disable remosaic [Output RawSize(%ux%u) SensorTGSize(%ux%u)]",
        outRawSize.w, outRawSize.h, tgSize.w, tgSize.h);
      return false;
    }
    MY_LOGI("Raw for dng [Output RawSize(%ux%u) SensorTGSize(%ux%u)]",
      outRawSize.w, outRawSize.h, tgSize.w, tgSize.h);
    mIsDng = true;
    return true;
  }

  bool IsEnableRemosaic() {
    FUNCTION_SCOPE;
    int threshold_4Cell = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.threshold_4Cell", -1);
    int iso_threshold =
        (threshold_4Cell >= 0) ? threshold_4Cell : ISO_THRESHOLD_4CellSENSOR;
    // TODO(MTK): <appISOSpeed checking>
    int appISOSpeed = 0;
    MY_LOGD(
        "4cell flow condition: debug:threshold_4Cell(%d), "
        "apply:iso_threshold(%d), def:ISO_THRESHOLD_4CellSENSOR(%d), "
        "mbFlashOn(%d), currentIso(%d), appISOSpeed(%d)",
        threshold_4Cell, iso_threshold, ISO_THRESHOLD_4CellSENSOR, mbFlashOn,
        mRealIso, appISOSpeed);

    switch (__builtin_expect(mEnable, -1)) {
      case 1:
        MY_LOGD("Force enable remosaic processing");
        return true;
      case 0:
        MY_LOGD("Force disable remosaic processing");
        return false;
      default:
        break;
    }

    if ((!mbFlashOn && mRealIso < iso_threshold &&
         appISOSpeed < iso_threshold) || mIsDng) {
      return true;
    }
    MY_LOGD("disable 4cell flow due to: %s%s%s",
      mbFlashOn ? "flash on" : "",
      (mRealIso > iso_threshold) ? "/current iso > threshold" : "",
      (appISOSpeed > iso_threshold) ? "/app iso speed > threshold" : "");
    return false;
  }

  RemosaicSceneParams& getScenarioParams(const int32_t sensorId,
                                         const std::set<uint32_t>& fullScenes,
                                         const std::set<uint32_t>& cropScenes) {
    auto search = mSceneMaps.find(sensorId);
    if (search == mSceneMaps.end()) {
      std::shared_ptr<ICamsysSensorInfoHelper> pCamsysSensorInfoHelper =
          ICamsysSensorInfoHelper::getInstance();
      RemosaicSceneParams params;
      NSCam::MSize fullSize;
      NSCam::MSize cropSize;

      if (!mPrefer4CellFull.empty())
        params.isPreferFull4Cell = (std::count(
            mPrefer4CellFull.begin(), mPrefer4CellFull.end(), sensorId) > 0);
      if (!mPrefer4CellCrop.empty())
        params.isPreferCrop4Cell = (std::count(
            mPrefer4CellCrop.begin(), mPrefer4CellCrop.end(), sensorId) > 0);

      auto calculateZoomRatio = [&]() -> float {
        if (params.fullScene >= 0 && params.cropScene >= 0) {
          return (static_cast<float>(fullSize.w) /
                  static_cast<float>(cropSize.w));
        } else {
          return params.cropZoomRatio;
        }
      };
      for (const auto &scene : fullScenes) {
        if (params.isPreferFull4Cell && !NSCam::SMH::is_ncell(sensorId, scene))
          continue;
        if (!pCamsysSensorInfoHelper->getSensorSize(
              sensorId, scene, fullSize)) {
          MY_LOGE("cannot get full sensor mode %d sensor TG size", scene);
        } else {
          params.fullScene = scene;
          break;
        }
      }
      for (const auto &scene : cropScenes) {
        if (params.isPreferCrop4Cell && !NSCam::SMH::is_ncell(sensorId, scene))
          continue;
        if (!pCamsysSensorInfoHelper->getSensorSize(
              sensorId, scene, cropSize)) {
          MY_LOGE("cannot get crop sensor mode %d sensor TG size", scene);
        } else {
          params.cropScene = scene;
          params.cropZoomRatio = calculateZoomRatio();
          break;
        }
      }
      MY_LOGD("cropScene(%d) prefer 4cell(%d), fullScene(%d) prefer 4cell(%d), "
              "cropZoomRatio(%f)",
              params.cropScene, params.isPreferCrop4Cell,
              params.fullScene, params.isPreferFull4Cell, params.cropZoomRatio);
      mSceneMaps.emplace(std::make_pair(sensorId, params));
    }
    return mSceneMaps[sensorId];
  }

  // variables
  MINT32 mRealIso = 0;
  MBOOL mbFlashOn = 0;
  MINT32 mDumpBuffer = 0;
  MINT32 mEnable = 0;
  Property mprop;
  bool minited = false;
  bool mForceScenario = false;
  bool mIsDng = false;
  SensorMap<ICamsysSensorInfoHelper::e4CellSensorPattern> mSensorType;
  SensorMap<RemosaicSceneParams> mSceneMaps;
  std::vector<int32_t> mPrefer4CellFull;
  std::vector<int32_t> mPrefer4CellCrop;
};

REGISTER_PLUGIN_PROVIDER(Raw, RemosaicProviderImpl);
