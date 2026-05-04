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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#include "pipeline/hwnode/PreProcNode/PreProcNodeImp.h"

#include <optional>
#include <memory>
#include <utility>
#include <tuple>
#include <unordered_set>
#include <sstream>
#include <string>
#include <iomanip>
#include <algorithm>
#include <functional>
#include <cstddef>

#include "Log.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamBuffer.h"
#include "mtkcam-interfaces/pipeline/hwnode/StreamId.h"
#include "mtkcam-interfaces/hw/camsys/P1_dma.h"
#include "mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"
#include "mtkcam-interfaces/feature/utils/FeatureCache.h"
#include "mtkcam-core/pipeline/utils/PreProc/IPreProc.h"
#include "mtkcam-core/pipeline/hwnode/MyUtils.h"
#include "mtkcam-core/feature/aiseg/aiseg_hal.h"
#include "adapter/ExtendRaw/ExtendRaw.h"
#include "adapter/P1Offline/P1Offline.h"

#define likely(exp) (__builtin_expect(!!(exp), true))
#define unlikely(exp) (__builtin_expect(!!(exp), false))

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace PreProc {

int32_t PreProcNodeImp::setNodeCallBack(
    std::shared_ptr<INodeCallbackToPipeline> pCallback) {
  std::lock_guard<std::mutex> l(mPublicMtx);
  mCallback = pCallback;
  return 0;
}

int32_t PreProcNodeImp::startThread() {
  mDeliverThread.start();
  mEnqueueThread.start();
  return 0;
}

int32_t PreProcNodeImp::stopThread() {
  mEnqueueThread.stop();
  mDeliverThread.stop();
  return 0;
}

int32_t PreProcNodeImp::init(const InitParams& init) {
  std::lock_guard<std::mutex> l(mPublicMtx);
  mOpenId = init.openId;
  mNodeId = init.nodeId;
  mNodeName = init.nodeName != nullptr ? init.nodeName : "";

  auto optOss = enableLogD() ?
    std::make_optional<std::ostringstream>() : std::nullopt;
  if (optOss) {
    *optOss << "sensor id:" << init.openId;
  }
  for (auto& id : init.subOpenIdList) {
    if (optOss) {
      *optOss << " " << id;
    }
  }
  if (optOss) {
    auto str = optOss->str();
    MY_LOGD("%s", str.c_str());
  }

  startThread();
  return 0;
}

int32_t PreProcNodeImp::config(const ConfigParams& rParams) {
  std::lock_guard<std::mutex> l(mPublicMtx);
  mCfgAppMeta = rParams.cfgAppMeta;
  mCfgHalMeta = rParams.cfgHalMeta;
  mNeedHistoryStt = rParams.mNeedHistoryStt;

  auto optOss = enableLogD() ?
    std::make_optional<std::ostringstream>() : std::nullopt;

  mSensorIdList.reserve(mImageStreamInfoMap.size());
  mMetaStreamInfoMap = rParams.metaStreamInfoMap;
  for (auto& [sensorId, streamInfoArr] : rParams.metaStreamInfoMap) {
    if (optOss) {
      *optOss << "sensor " << sensorId << " ";
    }
    mSensorIdList.emplace_back(sensorId);
    for (std::size_t i = 0; i < streamInfoArr.size(); ++i) {
      auto& pStreamInfo = streamInfoArr[i];
      if (optOss) {
        *optOss << TO_META_STREAM_STR(static_cast<META_STREAM>(i)) << ":"
          << (pStreamInfo != nullptr) << " ";
      }
      if (pStreamInfo == nullptr) {
        continue;
      }
      mMetaIndexMap.emplace(pStreamInfo->getStreamId(),
          MetaIndex{sensorId, static_cast<META_STREAM>(i)});
    }
    if (optOss) {
      auto str = optOss->str();
      MY_LOGD("%s", str.c_str());
      optOss = std::make_optional<std::ostringstream>();
    }
  }

  mImageStreamInfoMap = rParams.imageStreamInfoMap;
  for (auto& [sensorId, streamInfoArr] : rParams.imageStreamInfoMap) {
    if (optOss) {
      *optOss << "sensor " << sensorId << " ";
    }
    for (std::size_t i = 0; i < streamInfoArr.size(); ++i) {
      auto& pStreamInfo = streamInfoArr[i];
      if (optOss) {
        *optOss << TO_IMAGE_STREAM_STR(static_cast<IMAGE_STREAM>(i)) << ":"
          << (pStreamInfo != nullptr) << " ";
      }
      if (pStreamInfo == nullptr) {
        if (i == IMAGE_STREAM_IN) {
          MY_LOGE("PreProcNode sensorId:%" PRIu32 " no input image stream",
              sensorId);
          return -1;
        }
        continue;
      }
      if (i == IMAGE_STREAM_IN) {
        if (isHalRawFormat(static_cast<EImageFormat>(
                pStreamInfo->getImgFormat()))) {
          mIsRawIn = true;
        }
      }
      mImageIndexMap.emplace(pStreamInfo->getStreamId(),
          ImageIndex{sensorId, static_cast<IMAGE_STREAM>(i)});
    }
    if (optOss) {
      auto str = optOss->str();
      MY_LOGD("%s", str.c_str());
      optOss = std::make_optional<std::ostringstream>();
    }
  }

  std::vector<int32_t> halSensorModeList;
  {
    MINT32 nonProcessedRawHint = 0;
    mCfgAppMeta.burstRead([&halSensorModeList, &nonProcessedRawHint](
          const IMetadata::BurstEntry& entry){
      int err;
      err = entry.readEntry<MINT32>(
          MTK_POSTPROCDEV_VSE_NON_FULL_PROCESSED_RAW_HINT, nonProcessedRawHint);
      if (err != 0) {
        MY_LOGW("Cannot get MTK_POSTPROCDEV_VSE_NON_FULL_PROCESSED_RAW_HINT");
      }
      err = entry.readEntries<MINT32>(
          MTK_HALCORE_CONFIGURE_SENSOR_MODE , halSensorModeList);
      if (err != 0) {
        MY_LOGW("Cannot get MTK_HALCORE_CONFIGURE_SENSOR_MODE");
      }
      return 0;
    });

    MUINT8 forceExtendRaw = 0;
    if (IMetadata::getEntry<MUINT8>(
          &mCfgAppMeta, MTK_POSTPROCDEV_VSE_PREPROC_TILE_RAW_ENABLE,
          forceExtendRaw)) {
      mForceExtendRaw = !!forceExtendRaw;
      MY_LOGD("get MTK_POSTPROCDEV_VSE_PREPROC_TILE_RAW_ENABLE: %" PRIu8,
              forceExtendRaw);
    }

    if (mForceExtendRaw ||
        ExtendRaw::isSupportAPUDC(
          rParams.imageStreamInfoMap.begin()->second[IMAGE_STREAM_IN]
          ->getImgFormat())) {
      mpExtendRaw = IPreProc::createInstance(IPreProc::EXTEND_RAW);
    } else {
      MY_LOGW("ExtendRaw not support");
    }
    if (mpExtendRaw == nullptr || nonProcessedRawHint == 1) {
      mpP1Offline = IPreProc::createInstance(IPreProc::P1_OFFLINE);
      if (mpP1Offline != nullptr) {
        MY_LOGD("Create P1Offline");
      } else {
        MY_LOGE("Fail to create P1Offline");
        return -1;
      }
    }
    auto toSensorScenario = [](auto halSensorMode) -> int32_t {
      switch (halSensorMode) {
        case MTK_HALCORE_SENSOR_MODE_PREVIEW:
          return SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
        case MTK_HALCORE_SENSOR_MODE_VIDEO:
          return SENSOR_SCENARIO_ID_NORMAL_VIDEO;
        case MTK_HALCORE_SENSOR_MODE_CAPTURE:
          return SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
        case MTK_HALCORE_SENSOR_MODE_SLIM_VIDEO1:
          return SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO;
        case MTK_HALCORE_SENSOR_MODE_SLIM_VIDEO2:
          return SENSOR_SCENARIO_ID_SLIM_VIDEO;
        default:
          return halSensorMode + SENSOR_SCENARIO_ID_CUSTOM1 - 0x101;
      }
    };
    for (std::size_t i = 1; i < halSensorModeList.size(); i += 2) {
      auto sensorId = halSensorModeList[i - 1];
      auto halSensorMode = halSensorModeList[i];
      auto sensorMode = toSensorScenario(halSensorMode);
      if (optOss) {
        *optOss << "[SensorId:" << sensorId << " mode:" << halSensorMode
        << '(' << sensorMode << ")]";
      }
      mSensorModeMap.emplace(sensorId, sensorMode);
    }
  }

  // Construct master cam
  SensorDataHelper sensorDataHelper;
  sensorDataHelper.mSensorDataProvider =
          Utils::SensorProvider::createInstance("PreProc-SenData");
  mEnableGyroMV = rParams.bEnableGyroMV;
  mbNeedMultiGyroMV = rParams.bNeedMultiGyroMV;
  if (optOss) {
    *optOss << " bEnableGyroMV:" << rParams.bEnableGyroMV
      << " bNeedMultiGyroMV:" << rParams.bNeedMultiGyroMV;
    auto str = optOss->str();
    MY_LOGD("%s", str.c_str());
  }
  // get ois type map
  setOisSensorType(mOpenId, sensorDataHelper);
  initGyroMV(mOpenId, sensorDataHelper);
  // enable ois & gyro sensor
  enableSensor(mOpenId, sensorDataHelper);


  if (!rParams.metaStreamInfoMap.empty()
      && rParams.metaStreamInfoMap.begin()->second[META_STREAM_OUT_EARLY_HAL]
      != nullptr) {
    mEarlyDispatch = true;
  }

  auto getYuvSize = [this](SensorId sensorId, uint16_t p1dma) {
    if (auto mapIt = mImageStreamInfoMap.find(sensorId);
      mapIt != mImageStreamInfoMap.end()) {
      const auto& infoArr = mapIt->second;
      if (auto it = std::find_if(infoArr.begin(), infoArr.end(),
        [p1dma](const auto& pInfo) {
          return pInfo != nullptr
            && StreamIdUtils::getP1DMAPort(pInfo->getStreamId()) == p1dma;
        }); it != infoArr.end()) {
        return (*it)->getImgSize();
      }
    }
    return MSize{};
  };

  for (auto& [sensorId, paramsMap] : rParams.aisegParamsMap) {
    aiseg_config_setting_t setting;
    for (auto& [p1dma, params] : paramsMap) {
      if (p1dma == NSCam::camsys::p1dma::YUV_R1
        || p1dma == NSCam::camsys::p1dma::YUV_R3) {
        auto yuvSize = getYuvSize(sensorId, p1dma);
        aiseg_p2_setting_t yuvSetting{
          .enable = params.enable,
          .buffer_depth = static_cast<int32_t>(params.bufferDepth),
          .width = static_cast<int32_t>(yuvSize.w),
          .height = static_cast<int32_t>(yuvSize.h),
        };
        if (p1dma == NSCam::camsys::p1dma::YUV_R1) {
          setting.r1 = yuvSetting;
        } else {
          setting.r3 = yuvSetting;
        }
      }
    }
    AisegHal::createInstance(sensorId)->config(setting);
  }

  IPreProc::InitParam param = {
    .appConfig = mCfgAppMeta,
    .halConfig = mCfgHalMeta,
    .imageStreamInfoMap = mImageStreamInfoMap,
    .sensorIdList = mSensorIdList,
    .sensorModeMap = mSensorModeMap,
    .mNeedHistoryStt = mNeedHistoryStt,
    .pPreProcNotify = this,
  };
  if (mpExtendRaw != nullptr && mpExtendRaw->init(param) != 0) {
    MY_LOGE("mpExtendRaw init fail");
    return -1;
  }
  if (mpP1Offline != nullptr && mpP1Offline->init(param) != 0) {
    MY_LOGE("mpP1Offline init fail");
    return -1;
  }

  if (mpExtendRaw != nullptr && mpExtendRaw->start() != 0) {
    MY_LOGE("mpExtendRaw start fail");
    return -1;
  }
  if (mpP1Offline != nullptr && mpP1Offline->start() != 0) {
    MY_LOGE("mpP1Offline start fail");
    return -1;
  }

  setActive(true);

  return 0;
}
  // static
bool PreProcNodeImp::isGyroMVDma(uint16_t dma) {
  return dma == camsys::p1dma::YUV_R1 || dma == camsys::p1dma::YUV_R3;
}

void PreProcNodeImp::initGyroMV(MINT32 openId,
    SensorDataHelper& sensorDataHelper) {
  if (mEnableGyroMV) {
    auto pCamsysSensorInfoHelper
      = utility::ICamsysSensorInfoHelper::getInstance();
    MSize sensorSize;
    if (auto it = mSensorModeMap.find(openId);
        it != mSensorModeMap.end() && pCamsysSensorInfoHelper != nullptr
        && pCamsysSensorInfoHelper->
           getSensorSize(openId, it->second, sensorSize)) {
      if (!initGyroMV(openId, it->second, sensorSize, sensorDataHelper)) {
        MY_LOGE("initGyroMV fail");
      }
    } else {
      MY_LOGE("getSensorSize fail");
    }
  }
}

bool PreProcNodeImp::initGyroMV(MINT32 openId, int sensorMode,
    const MSize& sensorSize, SensorDataHelper& sensorDataHelper) {
  // create gyromv/sensorData Provider for YUVO_R1 & YUVO_R3 data
  bool result = true;
  for (std::size_t i = IMAGE_STREAM_OUT_FIRST; i < IMAGE_STREAM_OUT_LAST; ++i) {
    if (auto& pStreamInfo = mImageStreamInfoMap.at(openId)[i]) {
      auto streamId = pStreamInfo->getStreamId();
      auto dma = P1Offline::stream2P1DMA(streamId,
          static_cast<IMAGE_STREAM>(i), pStreamInfo->getImgFormat());
      if (isGyroMVDma(dma)) {
        result &= initGyroMV(openId, sensorMode, sensorSize,
            dma, pStreamInfo->getImgSize(), streamId, sensorDataHelper);
      }
    }
  }
  return result;
}

bool PreProcNodeImp::initGyroMV(MINT32 openId, int sensorMode,
    const MSize& sensorSize, uint16_t dma, const MSize& dmaSize,
    StreamId_T streamId, SensorDataHelper& sensorDataHelper) {
  auto nodeIdString = camsys::p1dma::getNodeIdName(dma);
  std::string name;
  name += "GyroMVCalculator-";
  if (nodeIdString != nullptr) {
    name += nodeIdString;
  }
  const auto [it, success] = sensorDataHelper.mGyroMVProviderMap.emplace(
      streamId, NSCam::Utils::GyroMVProvider::createInstance(name.c_str()));
  return success && it->second != nullptr && it->second->initGyroMV(
      NSCam::Utils::GyroMVInitData{
        .sensorIdx = openId,
        .sensorMode = sensorMode,
        .sensor_Width = sensorSize.w,
        .sensor_Height = sensorSize.h,
        .rrz_crop = MRect(MPoint(0, 0), sensorSize),
        .rrz_scale = dmaSize,
        .crz_crop_Width = dmaSize.w,
        .crz_crop_Height = dmaSize.h,
        .crz_crop_X = 0,
        .crz_crop_Y = 0,
        .p1Port = dma,
      });
}

void PreProcNodeImp::unInitGyroMV() {
  MY_LOGD("+++");
  for (auto& it : mSensorDataHelperMap) {
    auto& pSensorDataHelper = it.second;
    for (auto& [streamId, pProvider] : pSensorDataHelper.mGyroMVProviderMap) {
      if (!pProvider) {
        MY_LOGE("pSensorProvider is null");
        continue;
      }
      FUNCTION_TRACE_F_BEGIN("Cam::%#" PRIx32 "@PreProc-UninitGyroMVSensor",
          it.first);
      pProvider->unInitGyroMV(it.first);
      pProvider = nullptr;
      FUNCTION_TRACE_F_END();
    }
  }
  MY_LOGD("---");
}

void PreProcNodeImp::setOisSensorType(MINT32 &openId,
    SensorDataHelper &sensorDataHelper) {
  // get ois type map
  sensorDataHelper.mbEnableOis = false;
  sensorDataHelper.mOisType = Utils::SENSOR_TYPE_SOIS_WIDE_DATA;
  const auto& mpOisTypeMap =
      NSCam::Feature::EISCache::getInstance()->getOisMode();
  if (mpOisTypeMap.count(openId)) {
    auto& pOisSensorType = mpOisTypeMap.find(openId)->second;
    if (pOisSensorType != MTK_EIS_FEATURE_OIS_OFF) {
      switch (mpOisTypeMap.find(openId)->second) {
        case MTK_EIS_FEATURE_SOIS_WIDE:
        {
          sensorDataHelper.mOisType = Utils::SENSOR_TYPE_SOIS_WIDE_DATA;
          sensorDataHelper.mbEnableOis = true;
          break;
        }
        case MTK_EIS_FEATURE_SOIS_ULTRA_WIDE:
        {
          sensorDataHelper.mOisType = Utils::SENSOR_TYPE_SOIS_ULTRA_WIDE_DATA;
          sensorDataHelper.mbEnableOis = true;
          break;
        }
        case MTK_EIS_FEATURE_SOIS_TELE:
        {
          sensorDataHelper.mOisType = Utils::SENSOR_TYPE_SOIS_TELE_DATA;
          sensorDataHelper.mbEnableOis = true;
          break;
        }
        case MTK_EIS_FEATURE_SOIS_ULTRA_TELE:
        {
          sensorDataHelper.mOisType = Utils::SENSOR_TYPE_SOIS_ULTRA_TELE_DATA;
          sensorDataHelper.mbEnableOis = true;
          break;
        }
        default:
        {
          sensorDataHelper.mbEnableOis = false;
          break;
        }
      }
    }
  }
}

void PreProcNodeImp::enableSensor(MINT32 openId,
    SensorDataHelper& sensorDataHelper) {
  if (!sensorDataHelper.mSensorDataProvider) {
    MY_LOGE("Cam::%#" PRIx32 "-pSensorProvider is null", openId);
    return;
  }
  FUNCTION_TRACE_F_BEGIN("Cam::%#" PRIx32 "@PreProc-enableSensor",
      openId);
  if (sensorDataHelper.mbEnableOis) {
    MUINT32 interval = 1;
    if (sensorDataHelper.mSensorDataProvider->enableSensor(
          sensorDataHelper.mOisType, interval)) {
      MY_LOGD("Enable ois Cam::%#" PRIx32 " success",
          openId);
    } else {
      MY_LOGE("Enable ois Cam::%#" PRIx32 " failed",
          openId);
    }
  }
  {
    MUINT32 interval = 2;
    if (sensorDataHelper.mSensorDataProvider->enableSensor(
          Utils::SENSOR_TYPE_GYRO, interval)) {
      MY_LOGD("Enable gyro Cam::%#" PRIx32 " success", openId);
    } else {
      MY_LOGE("Enable gyro Cam::%#" PRIx32 " failed", openId);
    }
  }
  FUNCTION_TRACE_F_END();
  mSensorDataHelperMap.emplace(openId, sensorDataHelper);
}

void PreProcNodeImp::disableSensor() {
  MY_LOGD("+++");
  for (auto& it : mSensorDataHelperMap) {
    auto& pSensorDataHelper = it.second;
    if (!pSensorDataHelper.mSensorDataProvider) {
      MY_LOGE("pSensorProvider is null");
      continue;
    }
    FUNCTION_TRACE_F_BEGIN("Cam::%#" PRIx32 "@PreProc-DisableSensor",
        it.first);
    pSensorDataHelper.mSensorDataProvider->disableSensor(
        pSensorDataHelper.mOisType);
    pSensorDataHelper.mSensorDataProvider->disableSensor(
        Utils::SENSOR_TYPE_GYRO);
    FUNCTION_TRACE_F_END();
  }
  MY_LOGD("---");
}

int32_t PreProcNodeImp::acquireImg(
    const IPipelineFrame& frame,
    const IPipelineFrame::StreamInfoSet& streamInfoSet,
    const IImageStreamInfo* pStreamInfo,
    bool isWriteUsage,
    bool bypass,
    ImageBufferData& image) {
  if (pStreamInfo == nullptr) {
    return 0;
  }
  auto streamId = pStreamInfo->getStreamId();
  auto& [pInfo, pImageStreamBuffer, pImageBufferHeap,
         pImgBuffer, writeUsage, lock] = image;
  pInfo = pStreamInfo;
  writeUsage = isWriteUsage;
  auto& rStreamBufferSet = frame.getStreamBufferSet();
  auto err = ensureImageBufferAvailable_(
      frame.getFrameNo(), streamId, rStreamBufferSet, pImageStreamBuffer);
  if (unlikely(err != 0 || pImageStreamBuffer == nullptr)) {
    MY_LOGE("acquire image streamBuffer(%#" PRIx64 ") failed", streamId);
    return -1;
  }
  if (bypass) {
    return 0;
  }
  pImageBufferHeap = isWriteUsage ?
    pImageStreamBuffer->tryWriteLock(getNodeName())
    : pImageStreamBuffer->tryReadLock(getNodeName());
  if (unlikely(pImageBufferHeap == nullptr)) {
    MY_LOGE("acquire imagebuffer heap(%#" PRIx64 ") failed", streamId);
    return -1;
  }
  auto pFrameStreamInfo = [&streamInfoSet, streamId]() {
    auto it = streamInfoSet.image.find(streamId);
    return (it != streamInfoSet.image.end()) ? it->second.get() : nullptr;
  }();
  if (pFrameStreamInfo == nullptr) {
    MY_LOGE("no image streamInfo(%#" PRIx64 ")", streamId);
    return -1;
  }
  if (pImageBufferHeap->getImgFormat() == eImgFmt_BLOB) {
    auto& bufferInfo = pFrameStreamInfo->getImageBufferInfo();
    auto imageBuffers = pImageBufferHeap->createImageBuffers_FromBlobHeap(
        bufferInfo, LOG_TAG, true);
    if (!imageBuffers.empty()) {
      pImgBuffer = std::move(imageBuffers.front());
    }
  } else {
    mcam::ImgBufCreator creator(pFrameStreamInfo->getImgFormat());
    pImgBuffer = pImageBufferHeap->createImageBuffer(&creator);
  }
  if (unlikely(pImgBuffer == nullptr)) {
    MY_LOGE("create image buffer(%#" PRIx64 ") failed!", streamId);
    return -1;
  }
  if (pImgBuffer->lockBuf(getNodeName(),
      pImageStreamBuffer->queryGroupUsage(getNodeId()))) {
    lock = true;
  } else {
    MY_LOGE("lock buffer fail");
    return -1;
  }
  return 0;
}

int32_t PreProcNodeImp::acquireMeta(
    const IPipelineFrame& frame,
    const IPipelineFrame::StreamInfoSet& streamInfoSet,
    const IMetaStreamInfo* pStreamInfo,
    bool isWriteUsage,
    bool bypass,
    MetaBufferData& meta) {
  if (pStreamInfo == nullptr) {
    return 0;
  }
  auto streamId = pStreamInfo->getStreamId();
  auto& [pInfo, pMetaStreamBuffer, pMeta, writeUsage] = meta;
  pInfo = pStreamInfo;
  writeUsage = isWriteUsage;

  auto& rStreamBufferSet = frame.getStreamBufferSet();
  auto err = ensureMetaBufferAvailable_(
      frame.getFrameNo(), streamId, rStreamBufferSet, pMetaStreamBuffer);
  if (unlikely(err != 0 || pMetaStreamBuffer == nullptr)) {
    MY_LOGE("acquire metadata streamBuffer(%#" PRIx64 ") failed", streamId);
    return -1;
  }
  if (bypass) {
    return 0;
  }
  pMeta = isWriteUsage ?
    pMetaStreamBuffer->tryWriteLock(getNodeName())
    : pMetaStreamBuffer->tryReadLock(getNodeName());
  if (pMeta == nullptr) {
    MY_LOGE("acquire meta(%#" PRIx64 ") fail", streamId);
    return -1;
  }
  if (streamInfoSet.meta.find(streamId) == streamInfoSet.meta.end()) {
    MY_LOGE("no meta streamInfo(%#" PRIx64 ")", streamId);
    return -1;
  }
  return 0;
}

void PreProcNodeImp::setupData(Data& data) {
  auto& frame = *data.pFrame;

  IPipelineFrame::IOMaps rIOMapSet;
  if (unlikely(0 != frame.queryNodeIOMaps(getNodeId(), &rIOMapSet))) {
    MY_LOGE("queryNodeIOMaps failed");
    return;
  }

  auto pStreamInfoSet = frame.getStreamInfoSets();
  if (unlikely(pStreamInfoSet == nullptr)) {
    MY_LOGE("getStreamInfoSets failed");
    return;
  }
  auto& streamInfoSet = *pStreamInfoSet;

  int32_t res = 0;
  SensorId masterSensorId = 0;
  // meta
  {
    auto toStreamIndex = [this](auto streamId) -> std::optional<MetaIndex> {
      if (auto it = mMetaIndexMap.find(streamId); it != mMetaIndexMap.end()) {
        return it->second;
      } else {
        MY_LOGE("get mismatch meta streamId: (%#" PRIx64 ")", streamId);
        triggerdb(IPipelineNode::TriggerDB{
          .msg = "MW config/request mismatch \nCRDISPATCH_KEY:Pipeline",
          .err = -EINVAL,
          .needDumpCallstack = true,
          .needTerminateCurrentProcess = true,
        });
        return std::nullopt;
      }
    };
    for (auto& IOMap : rIOMapSet.meta) {
      for (auto streamId : IOMap.in) {
        if (auto optIndex = toStreamIndex(streamId)) {
          auto& [sensorId, index] = *optIndex;
          if (index == META_STREAM_IN_HAL) {
            masterSensorId = sensorId;
          }
          res |= acquireMeta(frame, streamInfoSet,
              mMetaStreamInfoMap.at(sensorId)[index].get(),
              false, false, data.metaDataArr[index]);
        }
      }
    }
    if (mMetaStreamInfoMap.size() > 1) {
      data.bypassMetaDataVec.reserve((mMetaStreamInfoMap.size() - 1)
          * META_STREAM_NUM);
    }
    for (auto& IOMap : rIOMapSet.meta) {
      for (auto streamId : IOMap.out) {
        if (auto optIndex = toStreamIndex(streamId)) {
          auto& [sensorId, index] = *optIndex;
          auto bypass = sensorId != masterSensorId;
          res |= acquireMeta(frame, streamInfoSet,
              mMetaStreamInfoMap.at(sensorId)[index].get(),
              true, bypass,
              bypass ? data.bypassMetaDataVec.emplace_back()
              : data.metaDataArr[index]);
        }
      }
    }
  }
  // image
  {
    auto toStreamIndex = [this](auto streamId) -> std::optional<ImageIndex> {
      if (auto it = mImageIndexMap.find(streamId); it != mImageIndexMap.end()) {
        return it->second;
      } else {
        MY_LOGE("get mismatch image streamId: (%#" PRIx64 ")", streamId);
        triggerdb(IPipelineNode::TriggerDB{
          .msg = "MW config/request mismatch \nCRDISPATCH_KEY:Pipeline",
          .err = -EINVAL,
          .needDumpCallstack = true,
          .needTerminateCurrentProcess = true,
        });
        return std::nullopt;
      }
    };
    if (mImageStreamInfoMap.size() > 1) {
      data.bypassImageDataVec.reserve((mImageStreamInfoMap.size() - 1)
          * IMAGE_STREAM_NUM);
    }
    for (auto& IOMap : rIOMapSet.image) {
      for (auto streamId : IOMap.in) {
        if (auto optIndex = toStreamIndex(streamId)) {
          auto& [sensorId, index] = *optIndex;
          res |= acquireImg(frame, streamInfoSet,
              mImageStreamInfoMap.at(sensorId)[index].get(), false,
              false, data.imageDataArr[index]);
        }
      }
      for (auto streamId : IOMap.out) {
        if (auto optIndex = toStreamIndex(streamId)) {
          auto& [sensorId, index] = *optIndex;
          auto bypass = sensorId != masterSensorId;
          res |= acquireImg(frame, streamInfoSet,
              mImageStreamInfoMap.at(sensorId)[index].get(), true,
              bypass,
              bypass ? data.bypassImageDataVec.emplace_back()
              : data.imageDataArr[index]);
        }
      }
    }
  }
  data.isOk = res == 0;
}

int32_t PreProcNodeImp::releaseImg(const IPipelineFrame& frame,
  const ImageBufferData& image, STREAM_BUFFER_STATUS::E status) {
  auto& [pStreamInfo, pStreamBuffer, pBufferHeap,
         pBuffer, writeUsage, lock] = image;
  if (pStreamInfo == nullptr) {
    return 0;
  }
  if (pBuffer != nullptr && lock) {
    pBuffer->unlockBuf(getNodeName());
  }
  if (pStreamBuffer != nullptr) {
    if (writeUsage) {
      pStreamBuffer->markStatus(status);
    }
    if (pBufferHeap != nullptr) {
      pStreamBuffer->unlock(getNodeName(), pBufferHeap);
    }
  }
  auto& rStreamBufferSet = frame.getStreamBufferSet();
  MUINT32 uStatus =
      (IUsersManager::UserStatus::RELEASE | IUsersManager::UserStatus::USED);
  rStreamBufferSet.markUserStatus(
    pStreamInfo->getStreamId(), getNodeId(), uStatus);
  return 0;
}

int32_t PreProcNodeImp::releaseMeta(const IPipelineFrame& frame,
  const MetaBufferData& meta, STREAM_BUFFER_STATUS::E status) {
  auto& [pStreamInfo, pStreamBuffer, pMeta, writeUsage] = meta;
  if (pStreamInfo == nullptr) {
    return 0;
  }
  if (pStreamBuffer != nullptr) {
    if (writeUsage) {
      pStreamBuffer->markStatus(status);
    }
    if (pMeta != nullptr) {
      pStreamBuffer->unlock(getNodeName(), pMeta);
    }
  }
  auto& rStreamBufferSet = frame.getStreamBufferSet();
  MUINT32 uStatus =
      (IUsersManager::UserStatus::RELEASE | IUsersManager::UserStatus::USED);
  rStreamBufferSet.markUserStatus(
      pStreamInfo->getStreamId(), getNodeId(), uStatus);
  return 0;
}

int32_t PreProcNodeImp::enqueueTask(
    std::pair<const uint32_t, Data>& dataPair) {
  auto& [frameNo, data] = dataPair;
  setupData(data);

  const auto pInHalMeta = data.metaDataArr[META_STREAM_IN_HAL].pMeta;
  if (pInHalMeta == nullptr) {
    MY_LOGW("No in hal meta");
  }
  const auto pInAppMeta = data.metaDataArr[META_STREAM_IN_APP].pMeta;
  if (pInAppMeta == nullptr) {
    MY_LOGW("No in app meta");
  }
  const auto pOutHalMeta = data.metaDataArr[META_STREAM_OUT_HAL].pMeta;
  if (pOutHalMeta == nullptr) {
    MY_LOGW("No out hal meta");
  }
  const auto pOutEarlyHalMeta =
        data.metaDataArr[META_STREAM_OUT_EARLY_HAL].pMeta;
  if (pOutEarlyHalMeta == nullptr && mEarlyDispatch) {
    MY_LOGW("No out early hal meta");
  }
  const auto pOutAppMeta = data.metaDataArr[META_STREAM_OUT_APP].pMeta;
  if (pOutAppMeta == nullptr) {
    MY_LOGW("No out app meta");
  }
  IPreProc* const pPreProc = pInHalMeta != nullptr ?
    choosePreProc(*pInHalMeta) : mpExtendRaw.get();
  if (!isActive()) {
    MY_LOGW("Flush before ENQ");
    data.isOk = false;
  }
  if (pOutEarlyHalMeta != nullptr && pInHalMeta != nullptr) {
    *pOutEarlyHalMeta += *pInHalMeta;
  }
  if (!data.isOk || pPreProc == nullptr) {
    data.isOk = false;
    MY_LOGW("Mark error and dispatch:%zu", static_cast<std::size_t>(frameNo));
    mDeliverThread.submit(this, std::ref(dataPair), false);
    return -1;
  }
  if (MUINT8 isBypass = 0;
      pInAppMeta != nullptr && IMetadata::getEntry<MUINT8>(pInAppMeta,
                                   MTK_POSTPROCDEV_VSE_BYPASS_PREPROC,
                                   isBypass) && isBypass != 0) {
    MY_LOGD("Bypass and dispatch:%zu", static_cast<std::size_t>(frameNo));
    if (pOutHalMeta != nullptr && pInHalMeta != nullptr) {
      *pOutHalMeta += *pInHalMeta;
    }
    mDeliverThread.submit(this, std::ref(dataPair), false);
    return 0;
  }

  if (pInHalMeta == nullptr || !IMetadata::getEntry<MINT32>(pInHalMeta,
                                   MTK_DUALZOOM_REAL_MASTER,
                                   data.sensorId)) {
    if (!mSensorIdList.empty()) {
      data.sensorId = mSensorIdList[0];
      MY_LOGD("cannot get MTK_DUALZOOM_REAL_MASTER, use config id");
    } else {
      MY_LOGE("mSensorIdList is empty");
    }
  }

  if (pInHalMeta != nullptr) {
    Meta2Crop(pInHalMeta, data.cropMap);
  }

  IPreProc::Request request{
    .appControl = pInAppMeta,
    .halControl = pInHalMeta,
    .sensorId = data.sensorId,
    .cropMap = data.cropMap
  };
  for (std::size_t i = 0; i < IMAGE_STREAM_NUM; ++i) {
    request.imageBufferArr[i] = data.imageDataArr[i].pBuffer.get();
  }

  auto logStr = createEnqLogStr(data, request.cropMap);
  MY_LOGD("[ENQ] F:%zu to %s%s", static_cast<std::size_t>(frameNo),
      (pPreProc == mpExtendRaw.get() ? "ExtendRaw" : "P1Offline"),
      logStr.c_str());

  if (pPreProc->enque(frameNo, request) != 0) {
    data.isOk = false;
    MY_LOGW("pPreProc enque fail, mark error and dispatch:%zu",
        static_cast<std::size_t>(frameNo));
    mDeliverThread.submit(this, std::ref(dataPair), false);
    return -1;
  }
  mDeliverThread.submit(this, std::ref(dataPair), true);
  return 0;
}

void PreProcNodeImp::convertCropMap(
    std::pair<const uint32_t, Data>& dataPair, IMetadata* pMeta) {
  auto& [frameNo, data] = dataPair;
  const auto pInHalMeta = data.metaDataArr[META_STREAM_IN_HAL].pMeta;

  auto& cropSizeMap = data.cropSizeMap;
  cropSizeMap.reserve(data.cropMap.size());
  for (std::size_t i = 0; i < IMAGE_STREAM_NUM; ++i) {
    if (i == IMAGE_STREAM_IN) continue;
    auto pBufferInfo = data.imageDataArr[i].pBuffer.get();
    auto pStreamInfo = data.imageDataArr[i].pStreamInfo;
    if (pBufferInfo != nullptr && pStreamInfo != nullptr) {
      auto streamId = pStreamInfo->getStreamId();
      if (auto it = data.cropMap.find(streamId); it != data.cropMap.end()) {
        cropSizeMap.try_emplace(streamId, it->second,
                                pBufferInfo->getImgSize());
      }
    }
  }

  if (!mIsRawIn) {
    if (pInHalMeta != nullptr) {
      std::unordered_map<StreamId_T, std::pair<MRect, MSize>>
        prevCropSizeMap;
      Meta2CropAndDstSize(pInHalMeta,
          prevCropSizeMap);
      auto it = std::find_if(prevCropSizeMap.begin(),
          prevCropSizeMap.end(), [](auto& p) {
            return StreamIdUtils::getP1DMAPort(p.first)
              == camsys::p1dma::YUV_R1;
          });
      if (it != prevCropSizeMap.end()) {
        auto& prevCrop = it->second.first;
        MY_LOGD("Prev crop(%d,%d,%d,%d)",
            prevCrop.p.x,
            prevCrop.p.y,
            prevCrop.s.w,
            prevCrop.s.h);
        for (auto& [streamId, cropSize] : cropSizeMap) {
          cropSize.first = prevCrop;
        }
      } else {
        MY_LOGW("No YUV_R1 in crop info");
      }
    } else {
      MY_LOGW("No input hal meta");
    }
  }
  if (pMeta != nullptr) {
    CropAndDstSize2Meta(cropSizeMap, pMeta);
  }
}

// static
std::string PreProcNodeImp::createEnqLogStr(const Data& data,
    const std::unordered_map<StreamId_T, MRect>& cropMap) {
  if (!enableLogD()) {
    return {};
  }
  std::ostringstream oss;
  auto setupImage = [&cropMap, &oss](auto pStreamInfo) {
    if (pStreamInfo == nullptr) {
      return;
    }
    auto streamId = pStreamInfo->getStreamId();
    oss << " |" << std::hex << std::showbase << streamId
        << ' ' << pStreamInfo->getStreamName();
    if (auto it = cropMap.find(streamId); it != cropMap.end()) {
      auto& rect = it->second;
      oss << std::dec << " crop(" << rect.p.x << ',' << rect.p.y << ','
          << rect.s.w << ',' << rect.s.h << ')';
    }
  };
  auto setupMeta = [&oss](auto pStreamInfo) {
    if (pStreamInfo == nullptr) {
      return;
    }
    auto streamId = pStreamInfo->getStreamId();
    oss << " |" << std::hex << std::showbase << streamId
        << ' ' << pStreamInfo->getStreamName();
  };
  for (const auto& imageData : data.imageDataArr) {
    setupImage(imageData.pStreamInfo);
  }
  for (const auto& metaData : data.metaDataArr) {
    setupMeta(metaData.pStreamInfo);
  }
  return oss.str();
}

// static
std::string PreProcNodeImp::createDeqLogStr(const Data& data,
    const std::unordered_map<StreamId_T, std::pair<MRect, MSize>>&
      cropSizeMap) {
  if (!enableLogD()) {
    return {};
  }
  std::ostringstream oss;
  auto setupImage = [&cropSizeMap, &oss](auto pStreamInfo) {
    if (pStreamInfo == nullptr) {
      return;
    }
    auto streamId = pStreamInfo->getStreamId();
    oss << " |" << std::hex << std::showbase << streamId
        << ' ' << pStreamInfo->getStreamName();
    if (auto it = cropSizeMap.find(streamId); it != cropSizeMap.end()) {
      auto& [rect, size] = it->second;
      oss << std::dec << " crop(" << rect.p.x << ',' << rect.p.y << ','
          << rect.s.w << ',' << rect.s.h << ')'
          << " size(" << size.w << ',' << size.h << ')';
    }
  };
  auto setupMeta = [&oss](auto pStreamInfo) {
    if (pStreamInfo == nullptr) {
      return;
    }
    auto streamId = pStreamInfo->getStreamId();
    oss << " |" << std::hex << std::showbase << streamId
        << ' ' << pStreamInfo->getStreamName();
  };
  for (const auto& imageData : data.imageDataArr) {
    setupImage(imageData.pStreamInfo);
  }
  for (const auto& metaData : data.metaDataArr) {
    setupMeta(metaData.pStreamInfo);
  }
  return oss.str();
}

IPreProc* PreProcNodeImp::choosePreProc(const IMetadata& meta) {
  if (mpExtendRaw != nullptr && (mpP1Offline == nullptr || mForceExtendRaw)) {
    return mpExtendRaw.get();
  }
  if (mpP1Offline != nullptr && mpExtendRaw == nullptr) {
    return mpP1Offline.get();
  }

  MBOOL fullProcessRaw = MFALSE;
  int32_t err = const_cast<IMetadata&>(meta).burstRead([&fullProcessRaw](
        const IMetadata::BurstEntry& entry){
    return entry.readEntry<MBOOL>(
        MTK_3A_ISP_FULL_PROCESS_RAW, fullProcessRaw);
  });
  if (err != 0) {
    MY_LOGW("Cannot get MTK_3A_ISP_FULL_PROCESS_RAW");
  }
  if (!fullProcessRaw) {
    if (mpP1Offline != nullptr) {
      return mpP1Offline.get();
    } else {
      MY_LOGW("MTK_3A_ISP_FULL_PROCESS_RAW is MFALSE but "
          "MTK_POSTPROCDEV_VSE_NON_FULL_PROCESSED_RAW_HINT is 0");
    }
  }
  return mpExtendRaw.get();
}

int32_t PreProcNodeImp::deliverTask(
    std::pair<const uint32_t, Data>& dataPair, bool enqueSuccess) {
  auto& [frameNo, data] = dataPair;
  // release meta
  auto& frame = *data.pFrame;
  auto status = data.isOk ? STREAM_BUFFER_STATUS::WRITE_OK
                          : STREAM_BUFFER_STATUS::WRITE_ERROR;

  if (enqueSuccess) {
    const auto pOutEarlyHalMeta =
          data.metaDataArr[META_STREAM_OUT_EARLY_HAL].pMeta;

    if (pOutEarlyHalMeta != nullptr) {
      convertCropMap(dataPair, pOutEarlyHalMeta);
      {
        std::lock_guard<std::mutex> l(data.mDataMtx);
        data.mOptEarlyHalMeta = *pOutEarlyHalMeta;
      }
      data.mCV_early.notify_one();
    }
    // in
    for (std::size_t i = META_STREAM_IN_FIRST; i < META_STREAM_IN_LAST; ++i) {
      releaseMeta(frame, data.metaDataArr[i], status);
    }
    releaseMeta(frame, data.metaDataArr[META_STREAM_OUT_EARLY_HAL], status);

  } else {
    for (const auto& metaData : data.metaDataArr) {
      releaseMeta(frame, metaData, status);
    }

    for (const auto& imageData : data.imageDataArr) {
      releaseImg(frame, imageData, status);
    }
  }
  for (const auto& metaData : data.bypassMetaDataVec) {
    releaseMeta(frame, metaData, status);
  }
  for (const auto& imageData : data.bypassImageDataVec) {
    releaseImg(frame, imageData, status);
  }
  // unlock streamBuffer
  auto& rStreamBufferSet = frame.getStreamBufferSet();
  rStreamBufferSet.applyRelease(getNodeId());

  MY_LOGD("[OUT] F:%zu R:%zu",
          static_cast<std::size_t>(data.pFrame->getFrameNo()),
          static_cast<std::size_t>(data.pFrame->getRequestNo()));
  onDispatchFrame(data.pFrame);
  {
    if (data.isReadyErase.test_and_set()
        || !enqueSuccess) {
      {
        std::lock_guard<std::mutex> lock(mReqMtx);
        mReqMap.erase(frameNo);
      }
      mReqCV.notify_one();
    }
  }
  return 0;
}

void PreProcNodeImp::releaseTask(std::pair<const uint32_t, Data>& dataPair,
                                 STREAM_BUFFER_STATUS::E status) {
  auto&data = dataPair.second;
  auto& frame = *data.pFrame;
  // out
  for (std::size_t i = META_STREAM_OUT_FIRST; i < META_STREAM_OUT_LAST; ++i) {
    if (i == META_STREAM_OUT_EARLY_HAL) {
      continue;
    }
    releaseMeta(frame, data.metaDataArr[i], status);
  }

  for (const auto& imageData : data.imageDataArr) {
    releaseImg(frame, imageData, status);
  }

  auto& rStreamBufferSet = frame.getStreamBufferSet();
  rStreamBufferSet.applyRelease(getNodeId());

  if (data.isReadyErase.test_and_set()) {
    {
      std::lock_guard<std::mutex> lock(mReqMtx);
      mReqMap.erase(dataPair.first);
    }
    mReqCV.notify_one();
  }
}

void PreProcNodeImp::dropTask(std::uint32_t frameNo) {
  auto pDataPair = [frameNo, this]() {
    std::lock_guard<std::mutex> lock(mReqMtx);
    auto it = mReqMap.find(frameNo);
    return it != mReqMap.end() ? &*it : nullptr;
  }();
  if (pDataPair == nullptr) {
    MY_LOGF("FrameNo:%" PRIu32 "not found", frameNo);
    return;
  }
  auto& dataPair = *pDataPair;
  MY_LOGD("[DROP] Release meta/image");
  releaseTask(dataPair, STREAM_BUFFER_STATUS::WRITE_ERROR);
  return;
}

void PreProcNodeImp::dequeTask(std::uint32_t frameNo,
                               IPreProc::Result& result) {
  auto pDataPair = [frameNo, this]() {
    std::lock_guard<std::mutex> lock(mReqMtx);
    auto it = mReqMap.find(frameNo);
    return it != mReqMap.end() ? &*it : nullptr;
  }();
  if (pDataPair == nullptr) {
    MY_LOGF("FrameNo:%" PRIu32 "not found", frameNo);
    return;
  }
  auto& dataPair = *pDataPair;
  auto& data = dataPair.second;
  const auto pInHalMeta =
    data.metaDataArr[META_STREAM_IN_HAL].pMeta;
  const auto pInAppMeta =
    data.metaDataArr[META_STREAM_IN_APP].pMeta;
  const auto pOutHalMeta =
    data.metaDataArr[META_STREAM_OUT_HAL].pMeta;
  const auto pOutEarlyHalMeta =
    data.metaDataArr[META_STREAM_OUT_EARLY_HAL].pMeta;
  const auto pOutAppMeta =
    data.metaDataArr[META_STREAM_OUT_APP].pMeta;
  if (pOutAppMeta != nullptr && pInAppMeta != nullptr) {
    *pOutAppMeta += *pInAppMeta;
  }
  if (pOutHalMeta != nullptr && pInHalMeta != nullptr) {
    *pOutHalMeta += *pInHalMeta;
  }
  if (pOutAppMeta != nullptr && result.pAppRes != nullptr) {
    *pOutAppMeta += *result.pAppRes;
  }
  if (pOutHalMeta != nullptr && result.pHalRes != nullptr) {
    *pOutHalMeta += *result.pHalRes;
  }
  {
    if (pOutEarlyHalMeta != nullptr) {
      std::unique_lock<std::mutex> l(data.mDataMtx);
      const auto &meta = data.mOptEarlyHalMeta;
      data.mCV_early.wait(l, [&] { return meta.has_value(); });
      if (pOutHalMeta != nullptr) {
        *pOutHalMeta += *meta;
      }
    } else {
      convertCropMap(*pDataPair, pOutHalMeta);
    }
  }
  // update GyroMV
  {
    // Check GyroMV/SensorProvider Map exist or not
    // get masterId from PInHalMeta
    MINT32 masterId = -1;
    if (!NSCam::IMetadata::getEntry<MINT32>(pInHalMeta,
         MTK_DUALZOOM_REAL_MASTER, masterId)) {
      MY_LOGW("MTK_DUALZOOM_REAL_MASTER not found, use init masterId");
      masterId = mOpenId;
    }

    MINT32 openId = 0;
    if (!NSCam::IMetadata::getEntry<MINT32>(pInHalMeta,
         MTK_HAL_REQUEST_SENSOR_ID, openId)) {
      MY_LOGE("MTK_HAL_REQUEST_SENSOR_ID is empty");
    }
    if (mEnableGyroMV && (mbNeedMultiGyroMV || (openId == masterId))) {
      IMetadata postprocAppResult;
      if (!tryGetMetadata(pInHalMeta, MTK_POSTPROC_APP_RESULT,
            postprocAppResult)) {
        MY_LOGE("No MTK_POSTPROC_APP_RESULT");
      }
      MINT64 exposure = 0;
      if (!tryGetMetadata(&postprocAppResult, MTK_SENSOR_EXPOSURE_TIME,
                          exposure)) {
        MY_LOGW("Cannot get MTK_SENSOR_EXPOSURE_TIME");
      }
      MINT32 sensorMode = 0;
      if (!tryGetMetadata(pInHalMeta, MTK_P1NODE_SENSOR_MODE,
                          sensorMode)) {
        MY_LOGW("Cannot get MTK_P1NODE_SENSOR_MODE");
      }
      MINT64 timestamp_boot = 0;
      if (!tryGetMetadata(pInHalMeta, MTK_P1NODE_FRAME_START_TIMESTAMP_BOOT,
                          timestamp_boot)) {
        MY_LOGW("Cannot get MTK_P1NODE_FRAME_START_TIMESTAMP_BOOT");
      }
      MINT32 uniqueKey = 0;
      if (!tryGetMetadata(pInHalMeta, MTK_PIPELINE_UNIQUE_KEY,
                          uniqueKey)) {
        MY_LOGW("Cannot get MTK_PIPELINE_UNIQUE_KEY");
      }

      if (mSensorDataHelperMap.find(openId) == mSensorDataHelperMap.end()) {
        // Create sensorDataHelper
        SensorDataHelper sensorDataHelper;
        sensorDataHelper.mSensorDataProvider =
          Utils::SensorProvider::createInstance("PreProc-SenData");
        // get ois type map
        setOisSensorType(openId, sensorDataHelper);
        initGyroMV(openId, sensorDataHelper);
        // enable ois & gyro sensor
        enableSensor(openId, sensorDataHelper);
      }
      auto& pSensorDataHelper = mSensorDataHelperMap.at(openId);
      vector<NSCam::Utils::SensorData> oisData;
      vector<NSCam::Utils::SensorData> gyroData;
      if (!pSensorDataHelper.mSensorDataProvider) {
        MY_LOGE("pSensorProvider is null");
      } else {
        // set gyro sensor data
        if (mEnableGyroMV) {
          pSensorDataHelper.mSensorDataProvider->getAllSensorData(
              NSCam::Utils::SENSOR_TYPE_GYRO,
              gyroData);
        }
        // set ois sensor data
        if (pSensorDataHelper.mbEnableOis) {
        pSensorDataHelper.mSensorDataProvider->getAllSensorData(
            pSensorDataHelper.mOisType,
            oisData);
        }
      }

      for (const auto& [streamId, pProvider] :
          pSensorDataHelper.mGyroMVProviderMap) {
        if (auto it = data.cropSizeMap.find(streamId);
            it != data.cropSizeMap.end()) {
          const auto& [crop, dstSize] = it->second;

          pProvider->calcGyroMV(
              data.sensorId,
              exposure,
              timestamp_boot,
              NSCam::Utils::GyroMVReqData{
                .rrz_crop = crop,
                .rrz_scale = dstSize,
                .p1Port =
                  static_cast<uint16_t>(StreamIdUtils::getP1DMAPort(streamId)),
                .sensorMode = static_cast<MUINT32>(sensorMode),
                .ukey = uniqueKey,
                .mwReqNo = static_cast<int32_t>(data.pFrame->getRequestNo()),
                .mwFrameNo = static_cast<int32_t>(frameNo),
              }, gyroData, oisData);
        }
      }
    }
  }
  auto status = data.isOk ? STREAM_BUFFER_STATUS::WRITE_OK
                          : STREAM_BUFFER_STATUS::WRITE_ERROR;
  MY_LOGD("[DEQ] Release meta/image");
  releaseTask(dataPair, status);
}

int32_t PreProcNodeImp::queue(std::shared_ptr<IPipelineFrame> pFrame) {
  std::lock_guard<std::mutex> l(mPublicMtx);
  if (pFrame == nullptr) {
    MY_LOGE("pFrame == nullptr");
    return -1;
  }
  auto frameNo = pFrame->getFrameNo();
  MY_LOGD("[IN] F:%zu R:%zu",
          static_cast<std::size_t>(frameNo),
          static_cast<std::size_t>(pFrame->getRequestNo()));
  auto pDataPair = [this, frameNo, &pFrame]() {
    std::lock_guard<std::mutex> lock(mReqMtx);
    auto [it, success] =
      mReqMap.emplace(frameNo, std::move(pFrame));
    return success ? &*it : nullptr;
  }();
  if (pDataPair == nullptr) {
    return -EBUSY;
  }
  mEnqueueThread.submit(this, std::ref(*pDataPair));
  return 0;
}

int32_t PreProcNodeImp::waitDrain() {
  {
    std::unique_lock<std::mutex> lock(mReqMtx);
    mReqCV.wait(lock, [this]()-> bool { return mReqMap.empty(); });
  }
  return 0;
}

void PreProcNodeImp::handleFlush() {
  if (!isActive()) {
    return;
  }
  MY_LOGD("+");
  setActive(false);
  if (mpP1Offline != nullptr && mpP1Offline->stop() != 0) {
    MY_LOGE("mpP1Offline stop fail");
  }
  if (mpExtendRaw != nullptr && mpExtendRaw->stop() != 0) {
    MY_LOGE("mpExtendRaw stop fail");
  }
  waitDrain();
  disableSensor();
  unInitGyroMV();
  MY_LOGD("-");
}

int32_t PreProcNodeImp::flush() {
  std::lock_guard<std::mutex> l(mPublicMtx);
  handleFlush();
  return 0;
}

int32_t PreProcNodeImp::flush(const std::shared_ptr<IPipelineFrame>& pFrame) {
  std::lock_guard<std::mutex> l(mPublicMtx);
  if (pFrame == nullptr) {
    MY_LOGE("pFrame == nullptr");
    return -1;
  }
  MY_LOGD("F:%zu R:%zu",
          static_cast<std::size_t>(pFrame->getFrameNo()),
          static_cast<std::size_t>(pFrame->getRequestNo()));
  BaseNode::flush(pFrame);
  return 0;
}

int32_t PreProcNodeImp::uninit() {
  std::lock_guard<std::mutex> l(mPublicMtx);
  handleFlush();
  MY_LOGD("+");
  if (mpP1Offline != nullptr && mpP1Offline->uninit() != 0) {
    MY_LOGE("mpP1Offline uninit fail");
  }
  if (mpExtendRaw != nullptr && mpExtendRaw->uninit() != 0) {
    MY_LOGE("mpExtendRaw uninit fail");
  }
  stopThread();
  MY_LOGD("-");
  return 0;
}


}  // namespace PreProc

std::shared_ptr<PreProcNode> PreProcNode::createInstance() {
  return std::make_shared<PreProc::PreProcNodeImp>();
}

}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam

