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
/******************************************************************************

                              Online C++ Compiler.
               Code, Compile, Run and Debug C++ program online.
Write your code in this editor and press "Run" button to compile and execute it.

*******************************************************************************/

#define LOG_TAG "MtkCam/CoreDeviceCap"
#include <coredev/CoreDeviceCapImpl.h>
#include <mtkcam-interfaces/pipeline/hwnode/StreamId.h>
#include <mtkcam-interfaces/pipeline/utils/stream/Factory.h>
#include <mtkcam-interfaces/coredev/types.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-android/main/hal/core/device/3.x/utils/streaminfo/AppImageStreamInfo.h>
#include <mtkcam-core/feature/AIColor/utils/AisegMapInfoHelper.h>
#include <algorithm>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_POSTPROC_CAP);

// using namespace NSCam::v3::PackUtilV2;
using std::shared_ptr;
using std::vector;
using UserConfigurationParams =
    NSCam::v3::coredev::model::UserConfigurationParams;
using UserRequestParams = NSCam::v3::coredev::model::UserRequestParams;
using IISPPipelineModel = NSCam::v3::coredev::model::IISPPipelineModel;
using IISPPipelineModelCallback =
    NSCam::v3::coredev::model::IISPPipelineModelCallback;
using UserOnFrameUpdated = NSCam::v3::coredev::model::UserOnFrameUpdated;
using mcam::core::Utils::Camera3ImageStreamInfo;
using NSCam::v3::CoreDev::ResultStream;

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)

#define Core_OK 0
#define Core_Not_OK -1

struct CaptureRawInfo {
  int32_t format;
  int32_t stride = 0;
  int32_t width = 0;
  int32_t height = 0;
};

static auto rebuildStreamInfoIfNeeded(
  const std::shared_ptr<IImageStreamInfo> pconfiguredStreamInfo,
  const std::shared_ptr<IImageBufferHeap> pHeap)
  -> std::shared_ptr<IImageStreamInfo> {
  if ((pconfiguredStreamInfo->getImgFormat() != pHeap->getImgFormat())
    || (pconfiguredStreamInfo->getImgSize().w != pHeap->getImgSize().w)
    || (pconfiguredStreamInfo->getImgSize().h != pHeap->getImgSize().h)) {
    MY_LOGD("need rebuild streaminfo");
    auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder(
          pconfiguredStreamInfo.get());
    IImageStreamInfo::BufPlanes_t bufPlanes;
    bufPlanes.count = pHeap->getPlaneCount();
    for (int idx = 0; idx < bufPlanes.count; idx++) {
      bufPlanes.planes[idx].sizeInBytes      = pHeap->getBufSizeInBytes(idx);
      bufPlanes.planes[idx].rowStrideInBytes = pHeap->getBufStridesInBytes(idx);
    }
    builder->setAllocImgFormat(pHeap->getImgFormat());
    builder->setImgFormat(pHeap->getImgFormat());
    builder->setImgSize(pHeap->getImgSize());
    builder->setBufStep({0});
    builder->setBufStartOffset(0);
    builder->setAllocBufPlanes(bufPlanes);
    builder->setBufPlanes(bufPlanes);
    return builder->build();
  }
  return pconfiguredStreamInfo;
}

CoreDeviceCapImpl::~CoreDeviceCapImpl() {
  MY_LOGI("destroy CoreDeviceCapImpl");
}

CoreDeviceCapImpl::CoreDeviceCapImpl(int32_t id) : mId(id) {
  MY_LOGI("create CoreDeviceCapImpl: %d", id);
}

auto CoreDeviceCapImpl::convertMetaToUserConfig(
    InternalStreamConfig const& config,
    std::shared_ptr<UserConfigurationParams>& param) -> int32_t {
  if (config.pCameraInfoMap == nullptr) {
    MY_LOGE("pCameraInfoMap is nullptr");
    return Core_Not_OK;
  }
  auto inputStr = config.vInputInfo;
  auto outputStr = config.vOutputInfo;
  auto inputMeta = config.vTuningMetaInfo;

  param->sessionParams  = *(config.pConfigureParam);
  param->pCameraInfoMap = config.pCameraInfoMap;
  param->vImageStreams.insert(inputStr.begin(), inputStr.end());
  param->vImageStreams.insert(outputStr.begin(), outputStr.end());
  param->vMetaStreams.insert(inputMeta.begin(), inputMeta.end());

  MY_LOGD(
      "convertMetaToUserConfig() success, inputStr size: (%zu), "
      "outputStr size: (%zu), tuningMeta size: (%zu)",
      inputStr.size(), outputStr.size(), inputMeta.size());

  return Core_OK;
}

auto CoreDeviceCapImpl::convertReqsToUserReqs(
    vector<std::shared_ptr<RequestData>>& reqs,
    vector<std::shared_ptr<UserRequestParams>>& ppl_requests) -> int32_t {
#define ADD_METASTREAMBUF(_id_, _metadata_, _request_)                   \
  {                                                                      \
    auto metaConfigMap = mConfigParams->vMetaStreams;                    \
    auto search = metaConfigMap.find(_id_);                              \
    if (_metadata_.get() == nullptr) {                                   \
      MY_LOGE("metadata is nullptr");                                    \
      return -1;                                                         \
    }                                                                    \
    if (search == metaConfigMap.end()) {                                 \
      MY_LOGE("Cannot find meta streamID (%" PRId64 ")"                  \
              " from mMetaConfigMap", _id_);                             \
      return Core_Not_OK;                                                \
    } else {                                                             \
      const std::shared_ptr<IMetaStreamInfo>& pMetaInfo =                \
          metaConfigMap.at(search->first);                               \
      auto meta = *(_metadata_);                                         \
      std::shared_ptr<ISPMetaStreamBuffer> pMetaStreamBuffer =           \
          ISPMetaStreamBuffer::Allocator(pMetaInfo)(meta);               \
      _request_->vIMetaBuffers.insert(                                   \
          {pMetaStreamBuffer->getStreamInfo()->getStreamId(),            \
           pMetaStreamBuffer});                                          \
    }                                                                    \
  }

  if (reqs.size() == 0) {
    MY_LOGE("empty requests list");
    return Core_Not_OK;
  }

  for (size_t req = 0; req < reqs.size(); ++req) {
    const auto& request = reqs[req];
    auto pItem = std::make_shared<UserRequestParams>();
    pItem->requestNo = request->mRequestNo;
    pItem->pFDData = nullptr;
    pItem->FDDataTimestamp = 0;
    CaptureRawInfo rawInfo;
    rawInfo.format = 0;

    MY_LOGD("convertReqsToUserReqs: requestNo:%d, total requests:(%zu)",
            request->mRequestNo, reqs.size());
    // MetaStreamBuffer

    {
      // P1 App Result
      auto p1AppMeta =
          request->mvAppCameraResult
              .begin();  // for single cam case  // TO-DO: Multicam case
      // P1 HAL Result
      auto p1HalMeta =
          request->mvPrivateMeta
              .begin();  // for single cam case  // TO-DO: Multicam case
      {
        IMetadata::IEntry const& e1 =
          request->mpAppControl->entryFor(
            MTK_CONTROL_CAPTURE_RAW_IMAGE_INFO);
        if (!e1.isEmpty()) {
          rawInfo.format = e1.itemAt(0, Type2Type<MINT32>());
          rawInfo.stride = e1.itemAt(1, Type2Type<MINT32>());
          rawInfo.width = e1.itemAt(2, Type2Type<MINT32>());
          rawInfo.height = e1.itemAt(3, Type2Type<MINT32>());
          MY_LOGD("AppControl rawInfo - format: 0x%X, stride : %d, wxh : %dx%d",
            rawInfo.format, rawInfo.stride, rawInfo.width, rawInfo.height);
        }
        if (p1HalMeta->second != nullptr) {
          auto pMeta = p1HalMeta->second;
          IMetadata::IEntry const& e2 =
              pMeta->entryFor(MTK_HAL_REQUEST_RAW_IMAGE_INFO);
          if (!e2.isEmpty()) {
            if (rawInfo.format == 0)
              rawInfo.format = e2.itemAt(0, Type2Type<MINT32>());
            if (rawInfo.stride == 0)
              rawInfo.stride = e2.itemAt(1, Type2Type<MINT32>());
            if (rawInfo.width == 0 && rawInfo.height == 0) {
              rawInfo.width = e2.itemAt(2, Type2Type<MINT32>());
              rawInfo.height = e2.itemAt(3, Type2Type<MINT32>());
            }
            MY_LOGD("format: 0x%X, stride : %d, wxh : %dx%d", rawInfo.format,
                    rawInfo.stride, rawInfo.width, rawInfo.height);
          }
        }
      }

      auto updateRawInfo = [&](std::shared_ptr<IImageStreamInfo>
                                            streamInfo) {
        MSize imgSize;
        auto format = streamInfo->getImgFormat();
        auto stride =
          streamInfo->getBufPlanes().planes[0].rowStrideInBytes;
        imgSize.w = streamInfo->getImgSize().w;
        imgSize.h = streamInfo->getImgSize().h;
        IMetadata::IEntry rawInfoEntry(MTK_HAL_REQUEST_RAW_IMAGE_INFO);
        rawInfoEntry.push_back(format, Type2Type<MINT32>());
        rawInfoEntry.push_back(stride, Type2Type<MINT32>());
        rawInfoEntry.push_back(imgSize.w, Type2Type<MINT32>());
        rawInfoEntry.push_back(imgSize.h, Type2Type<MINT32>());
        auto& metadata = p1HalMeta->second;
        metadata->update(rawInfoEntry.tag(), rawInfoEntry);
      };

      // Out ImageStreamBuffer
      for (auto& OutBuffer : request->mOutBufs) {
        auto streamID = OutBuffer.first;
        auto streamConfigMap = mConfigParams->vImageStreams;
        auto pStreamInfo = streamConfigMap.at(streamID);
        pStreamInfo = rebuildStreamInfoIfNeeded(
          pStreamInfo, OutBuffer.second);
        if (pStreamInfo == nullptr) {
          MY_LOGE("get output streaminfo failed");
          return -1;
        }
        auto pStreamBuffer =
            ISPImageStreamBuffer::Allocator(pStreamInfo)(OutBuffer.second);
        if (!pStreamBuffer) {
          MY_LOGE("Allocate output ImageStreamBuffer Fail, streamID: "
                  "(%" PRIu64 ")", streamID);
          return Core_Not_OK;
        }
        if (NSCam::isHalRawFormat((EImageFormat)pStreamInfo->getImgFormat())) {
            updateRawInfo(pStreamInfo);
        }
        pItem->vOImageBuffers.insert(
            {pStreamBuffer->getStreamInfo()->getStreamId(), pStreamBuffer});
      }

      // APP control
      ADD_METASTREAMBUF(eSTREAMID_META_APP_CONTROL, request->mpAppControl,
                        pItem);

      ADD_METASTREAMBUF(eSTREAMID_META_APP_DYNAMIC_01, p1AppMeta->second,
                        pItem);

      ADD_METASTREAMBUF(eSTREAMID_META_PIPE_DYNAMIC_01, p1HalMeta->second,
                          pItem);
    }

    // In ImageStreamBuffer
    for (auto& InBuffer : request->mInBufs) {
      auto streamID = InBuffer.first;
      auto streamConfigMap = mConfigParams->vImageStreams;
      auto pStreamInfo = streamConfigMap.at(streamID);
      if (rawInfo.format != 0 && rawInfo.stride != 0 &&
          NSCam::isHalRawFormat((EImageFormat)pStreamInfo->getImgFormat())
       && pStreamInfo->getStreamId() < eSTREAMID_BEGIN_OF_INTERNAL) {
        MY_LOGD("modify raw stream buffer +");
        IImageStreamInfo::BufPlanes_t bufPlanes;
        bufPlanes.count = 1;  // currently, only support raw image
        bufPlanes.planes[0].rowStrideInBytes
          = rawInfo.stride;
        bufPlanes.planes[0].sizeInBytes
          = rawInfo.stride * rawInfo.height;
        auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder(
          pStreamInfo.get());
        if (builder == nullptr) {
          MY_LOGE("create builder failed");
          return -1;
        }
        builder->setAllocImgFormat(rawInfo.format);
        builder->setImgFormat(rawInfo.format);
        builder->setImgSize(MSize(rawInfo.width, rawInfo.height));
        builder->setBufStep({0});
        builder->setBufStartOffset(0);
        builder->setAllocBufPlanes(bufPlanes);
        builder->setBufPlanes(bufPlanes);
        pStreamInfo = builder->build();
        MY_LOGD("modify raw stream buffer -");
      } else {
        MY_LOGD("rebuildStreamInfoIfNeeded-in +");
        pStreamInfo = rebuildStreamInfoIfNeeded(
          pStreamInfo, InBuffer.second);
        MY_LOGD("rebuildStreamInfoIfNeeded-in -");
      }
      if (pStreamInfo == nullptr) {
        MY_LOGE("get output streaminfo failed");
        return -1;
      }
      auto pStreamBuffer =
          ISPImageStreamBuffer::Allocator(pStreamInfo)(InBuffer.second);
      if (!pStreamBuffer) {
        MY_LOGE("Allocate input ImageStreamBuffer Fail, streamID:(%" PRIu64 ")",
                streamID);
        return Core_Not_OK;
      }
      pItem->vIImageBuffers.insert(
          {pStreamBuffer->getStreamInfo()->getStreamId(), pStreamBuffer});
    }

    ppl_requests.push_back(pItem);
  }

  MY_LOGD("convertReqsToUserReqs() success total requests: (%zu)",
          ppl_requests.size());
  return Core_OK;
}

// My defined wrapper ==> .cpp
auto CoreDeviceCapImpl::configureCore(
InternalStreamConfig const& config,
ConfigResult& result)
    -> int {
  std::lock_guard<std::timed_mutex> _l(mLock);
  MY_LOGD("CoreDeviceCapImpl configure + ");
  mConfigParams = std::make_shared<UserConfigurationParams>();
  if (mConfigParams == nullptr) {
    MY_LOGE("mConfigParams make shard Fail");
    return Core_Not_OK;
  }

  MY_LOGD("convertMetaToUserConfig Start");
  if (CoreDeviceCapImpl::convertMetaToUserConfig(config, mConfigParams) ==
      Core_Not_OK) {
    MY_LOGE("convertMetaToUserConfig Fail");
    return Core_Not_OK;
  }

  // Override Stream Info
  CoreDeviceCapImpl::overrideStreamConfig(mConfigParams, result);

  std::ostringstream SensorIdList;
  std::copy(mSensorIds.begin(), mSensorIds.end(),
            std::ostream_iterator<int>(SensorIdList, " "));
  string SensorIdStr(SensorIdList.str());
  MY_LOGD("create PipelineModelISP, mSensorIds[0]: %s", SensorIdStr.c_str());
  int Id = 0;
  auto CamId = mSensorIds[0];
  mPipelineModel = IISPPipelineModel::createInstance(Id, CamId, mSensorIds);
  if (mPipelineModel == nullptr) {
    MY_LOGE("mPipelineModel create Fail");
    return Core_Not_OK;
  }

  mPipelineCallback = make_shared<CoreDeviceCallback>(shared_from_this());
  if (!(mPipelineModel->open("ISPDevice", mPipelineCallback) == Core_OK)) {
    MY_LOGE("PipelineModelISP::open Fail");
    return Core_Not_OK;
  }

  MY_LOGD("PipelineModelISP::configure Start");
  if (!(mPipelineModel->configure(mConfigParams) == Core_OK)) {
    MY_LOGE("PipelineModelISP::configure Fail");
    return Core_Not_OK;
  }

  MY_LOGD("CoreDeviceCapImpl configure - ");
  return Core_OK;
}

auto CoreDeviceCapImpl::overrideStreamConfig(
    shared_ptr<UserConfigurationParams>& params,
    ConfigResult& result) -> void {
  IMetadata::IEntry const& entryUsageMap =
    params->sessionParams.entryFor(MTK_POSTPROCDEV_CAPTURE_STREAM_USAGE_MAP);
  if (entryUsageMap.isEmpty()) {
    MY_LOGD("Didn't set capture usage map");
    return;
  }

  for (int i = 0; i < entryUsageMap.count(); i += 2) {
    auto usage = entryUsageMap.itemAt(i+1, Type2Type<MINT64>());
    if (usage == MTK_POSTPROCDEV_CAPTURE_STREAM_USAGE_AISEGMAP_OUTPUT) {
      auto streamID = entryUsageMap.itemAt(i, Type2Type<MINT64>());
      auto it = params->vImageStreams.find(streamID);
      if (it != params->vImageStreams.end()) {
        AisegMapInfoHelper::queryInfo info;
        AisegMapInfoHelper::queryAisegMap(info);
        MY_LOGD("Override AisegMap Output Stream: mapWidth(%d), mapHeight(%d),"
          " mapSize(%d), streamFormat(%d)", info.mapWidth, info.mapHeight,
          info.mapSize, info.streamFormat);
        Camera3ImageStreamInfo* pInfo = Camera3ImageStreamInfo::castFrom(
          it->second.get());
        if (pInfo != nullptr) {
          pInfo->setImgFormat(info.streamFormat);
          pInfo->setImgSize(MSize(info.mapSize, 1));
        }
        ResultStream aisegResultStream;
        aisegResultStream.id = streamID;
        aisegResultStream.overrideFormat = info.streamFormat;
        aisegResultStream.overrideSize = MSize(info.mapSize, 1);
        result.resultStreams.emplace_back(std::move(aisegResultStream));
      }
    }
  }
}

auto CoreDeviceCapImpl::processReqCore(
    int32_t reqNo,
    vector<std::shared_ptr<RequestData>> reqs) -> int {
  std::lock_guard<std::timed_mutex> _l(mLock);
  MY_LOGD("CoreDeviceCapImpl processReqCore + ");
  int err = Core_OK;

  std::vector<std::shared_ptr<UserRequestParams>> ppl_requests;

  MY_LOGD("convertReqsToUserReqs Start, reqs num: (%zu)", reqs.size());
  if (CoreDeviceCapImpl::convertReqsToUserReqs(reqs, ppl_requests) ==
      Core_Not_OK) {
    MY_LOGE("convertReqsToUserReqs Fail");
    return Core_Not_OK;
  }

  // Partial callback not implement
  /*for (auto &req : reqs)
  {
      mPipelineCallback->registerReq(req);
  }*/

  MY_LOGD("PipelineModelISP::submitRequest Start");
  uint32_t reqNum;
  if (!(mPipelineModel->submitRequest(ppl_requests, reqNum) == Core_OK)) {
    MY_LOGE("PipelineModelISP::submitRequest Fail");
    return Core_Not_OK;
  }

  MY_LOGD("CoreDeviceCapImpl processReqCore - ");
  return err;
}

auto CoreDeviceCapImpl::closeCore() -> int32_t {
  std::lock_guard<std::timed_mutex> _l(mLock);

  if (mPipelineModel != nullptr) {
    // flush pipeline
    mPipelineModel->beginFlush();
    mPipelineModel->endFlush();
    // close pipeine
    mPipelineModel->close();
  }

  mPipelineModel = nullptr;
  mPipelineCallback = nullptr;
  mConfigParams = nullptr;

  return Core_OK;
}

auto CoreDeviceCapImpl::flushCore() -> int32_t {
  std::lock_guard<std::timed_mutex> _l(mLock);

  if (mPipelineModel != nullptr) {
    // flush pipeline
    mPipelineModel->beginFlush();
    mPipelineModel->endFlush();
  }

  return Core_OK;
}


CoreDeviceCallback::~CoreDeviceCallback() {
  MY_LOGI("destroy CoreDeviceCallback");
}

CoreDeviceCallback::CoreDeviceCallback(
    shared_ptr<CoreDeviceBase> pDevice) {
  mwpDevice = pDevice;
  MY_LOGI("create CoreDeviceCallback");
}

auto CoreDeviceCallback::convertUserUpdateToResultData(
    UserOnFrameUpdated const& params,
    ResultData& result) -> int32_t {
  MY_LOGD("convertUserUpdateToResultData(), requestNo: %d, FEnd : %d",
          params.requestNo, params.bFrameEnd);
  result.requestNo = params.requestNo;
  result.bCompleted = params.bFrameEnd;

  auto metaRet = std::make_shared<IMetadata>();
  auto metaRethal = std::make_shared<IMetadata>();

  for (auto const& OutMetaBuf : params.vOutMeta) {
    if (OutMetaBuf->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
      continue;
    }
    auto OutMeta = OutMetaBuf->tryReadLock(LOG_TAG);
    if (OutMeta != nullptr) {
      *(metaRet.get()) += *OutMeta;
      OutMetaBuf->unlock(LOG_TAG, OutMeta);
    }
  }
  for (auto const& OutMetaBufHal : params.vOutMetahal) {
    if (OutMetaBufHal->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
      continue;
    }
    auto OutMetaHal = OutMetaBufHal->tryReadLock(LOG_TAG);
    if (OutMetaHal != nullptr) {
      *(metaRethal.get()) += *OutMetaHal;
      OutMetaBufHal->unlock(LOG_TAG, OutMetaHal);
    }
  }

  result.pMetaHal = metaRethal;
  result.pMetaRet = metaRet;
  result.completedBufs = params.vBufs;
  result.status = params.bufStatus;

  // partial callback not implement
  MY_LOGD("convertUserUpdateToResultData() success");
  return Core_OK;
}

auto CoreDeviceCallback::onFrameUpdated(UserOnFrameUpdated const& params)
    -> void {
  MY_LOGD("onFrameUpdated() +");
  ResultData result;
  if (!CoreDeviceCallback::convertUserUpdateToResultData(params, result) ==
      Core_OK) {
    MY_LOGE("convertUserUpdateToResultData Fail");
  }

  auto pDevice = mwpDevice.lock();
  MY_LOGD("performCallback() start");
  if (pDevice == nullptr || !pDevice->performCallback(result) == Core_OK) {
    MY_LOGE("performCallback Fail");
  }
  MY_LOGD("onFrameUpdated() -");
}

auto CoreDeviceCallback::registerReq(uint32_t const& req) -> void {
  MY_LOGD("registerReq");
}

auto CoreDeviceCallback::waitForReqDrained(int32_t const& operation) -> void {
  MY_LOGD("waitForReqDrained");
}

};  // namespace model
};  // namespace CoreDev
};  // namespace v3
};  // namespace NSCam
