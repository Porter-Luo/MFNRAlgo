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
 * MediaTek Inc. (C) 2023. All rights reserved.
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
#define LOG_TAG "MtkCam/AIMemcEngine"

#include "coredev/ai/memc/CoreDeviceAiMemcImpl.h"
#include <coredev/ai/memc/GlobalConstants.h>

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

/******************************************************************************
 *
 ******************************************************************************/

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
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

CAM_ULOG_DECLARE_MODULE_ID(MOD_POSTPROC_AIMEMC);

#define Core_OK 0
#define Core_Fail -1

/******************************************************************************
 *
 ******************************************************************************/
CoreDeviceAiMemcImpl::CoreDeviceAiMemcImpl(int32_t id) {
  MY_LOGI("Create CoreDeviceAiImpl with id: %d", id);
  int32_t mode = NSCam::Utils::Properties::property_get_int32(
      kPropAiMemcMode, kAiMemcNormalMode);
  if (mode == kAiMemcByPassMode) {
    DevName = "AiMemcBaseEng";
    mAiMemc = std::make_shared<AiMemcBase>(this, DevName);
  } else if (mode == kAiMemcGpuFallback) {
    DevName = "AiMemcFallbackEng";
    mAiMemc = std::make_shared<AiMemc>(this, DevName, MemcExeMode::Fallback);
  } else {
    DevName = "AiMemcEng";
    mAiMemc = std::make_shared<AiMemc>(this, DevName);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
CoreDeviceAiMemcImpl::~CoreDeviceAiMemcImpl() {
  CAM_ULOGM_APILIFE();
  if (mAiMemc) {
    mAiMemc = nullptr;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceAiMemcImpl::closeCore() {
  CAM_ULOGM_APILIFE();
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceAiMemcImpl::flushCore() {
  CAM_ULOGM_APILIFE();
  MY_LOGI("flushCore");
  if (mAiMemc) {
    return std::static_pointer_cast<AiMemcBase>(mAiMemc)->Flush();
  }
  return Core_Fail;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceAiMemcImpl::configureCore(InternalStreamConfig const& config __unused,
                                    ConfigResult& result __unused) {
  CAM_ULOGM_APILIFE();
  for (auto&& it : config.vInputInfo) {
    const auto& imgSize = it.second->getImgSize();
    uint32_t width = imgSize.w;
    uint32_t height = imgSize.h;
    uint32_t format = it.second->getImgFormat();
    CoreDeviceAiMemcImpl::setWidth(width);
    CoreDeviceAiMemcImpl::setHeight(height);
    CoreDeviceAiMemcImpl::setFormat(format);
    MY_LOGI("configureCore width=%d, height=%d, format=%d", width, height,
            format);
  }
  if (mAiMemc) {
    std::static_pointer_cast<AiMemcBase>(mAiMemc)->CreateApuHandler();
  }
  return 0;
}

/******************************************************************************
 * Overrided function
 ******************************************************************************/
int32_t CoreDeviceAiMemcImpl::processReqCore(
    int32_t reqNo __unused,
    std::vector<std::shared_ptr<RequestData>> reqs) {
  CAM_ULOGM_APILIFE();
  MY_LOGI("processReqCore");
  if (mAiMemc) {
    std::static_pointer_cast<AiMemcBase>(mAiMemc)->ApplyMemc(reqs);
  }
  return Core_OK;
}

/******************************************************************************
 * Used to do callback.
 ******************************************************************************/
void CoreDeviceAiMemcImpl::DoCallback(ResultData& result) {
  performCallback(result);
}

/******************************************************************************
 * AI Memc Base Class
 ******************************************************************************/
AiMemcBase::AiMemcBase(CoreDeviceAiMemcImpl* device, std::string name)
    : mDevice(device), mName(name) {
  CAM_ULOGM_APILIFE();
  MY_LOGI("Init AI MEMC Engine: %s", name.c_str());
  MY_LOGI("Init AI MEMC Engine: %s", name.c_str());
  MY_LOGI("AiMemcBase INIT getWidth=%d, getHeight=%d, getFormat=%d",
          mDevice->getWidth(), mDevice->getHeight(), mDevice->getFormat());

  AiMemcBase::mWidth = device->getWidth();
  AiMemcBase::mHeight = device->getHeight();
  AiMemcBase::mFormat = device->getFormat();
  MY_LOGI("AiMemcBase INIT mWidth=%d, mHeight=%d, mFormat=%d",
          AiMemcBase::mWidth, AiMemcBase::mHeight, AiMemcBase::mFormat);

  if (!mWorkingThread) {
    mWorkingThread = std::make_unique<std::thread>(&AiMemcBase::Process, this);
  }
  if (!mResultThread) {
    mResultThread =
        std::make_unique<std::thread>(&AiMemcBase::ProcessResult, this);
  }

  // Make sure every queue is clean.
  mRequests.Clear();
  mRequestQueue.Clear();
  mProcessQueue.Clear();
}

/******************************************************************************
 *
 ******************************************************************************/
AiMemcBase::~AiMemcBase() {
  CAM_ULOGM_APILIFE();
  if (mAiMemcLibrary) {
    mAiMemcLibrary->Release(mAiMemcHandler);
    mAiMemcLibrary = nullptr;
  }

  std::shared_ptr<RequestMsg> msg(nullptr);

  // Working thread
  mRequestQueue.Push(msg);
  mWorkingThread->join();
  mWorkingThread = nullptr;

  // Result thread
  mProcessQueue.Push(msg);
  mResultThread->join();
  mResultThread = nullptr;
}

/******************************************************************************
 * AI Memc base function: Callback directly
 ******************************************************************************/
int32_t AiMemcBase::ApplyMemc(std::vector<std::shared_ptr<RequestData>> reqs) {
  CAM_ULOGM_APILIFE();
  MY_LOGI("ApplyMemc");
  auto data = std::make_shared<MetaData>(reqs);
  auto msg =
      std::make_shared<RequestMsg>(RequestType::TYPE_PROCESS_REQUEST, data);
  mRequestQueue.Push(msg);

  // track timestamp
  for (size_t i = 0; i < reqs.size(); ++i) {
    auto& req = reqs[i];
    MINT64 sensorTimestamp = GetSensorTimestamp(req);
    MINT64 readoutTimestamp = GetReadoutTimestamp(req);
    mSensorTimestampMap[req->mRequestNo] = sensorTimestamp;
    mReadoutTimestampMap[req->mRequestNo] = readoutTimestamp;
  }

  return Core_OK;
}

/******************************************************************************
 * Flush: Stop and return all requests
 ******************************************************************************/
int32_t AiMemcBase::Flush() {
  CAM_ULOGM_APILIFE();
  MY_LOGI("Flush");

  std::vector<std::shared_ptr<RequestData>> emptyReqs = {};
  auto data = std::make_shared<MetaData>(emptyReqs);
  auto msg = std::make_shared<RequestMsg>(RequestType::TYPE_FLUSH, data);
  mRequestQueue.Push(msg);
  return Core_OK;
}

/******************************************************************************
 * CreateApuHandler
 ******************************************************************************/
void AiMemcBase::CreateApuHandler() {
  if (!mAiMemcLibrary) {
    mAiMemcLibrary = std::make_shared<AiMemcLibrary>();
    mAiMemcLibrary->Create(&mAiMemcHandler, mDevice->getWidth(),
                           mDevice->getHeight(), mDevice->getFormat());
  }
}

/******************************************************************************
 * Get sensor timestamp from request data
 ******************************************************************************/
MINT64 AiMemcBase::GetSensorTimestamp(std::shared_ptr<RequestData> req) {
  IMetadata* pAppMeta = req->mpAppControl.get();
  MINT64 sensorTimeStamp = 0;
  if (IMetadata::getEntry<MINT64>(pAppMeta, MTK_SENSOR_TIMESTAMP,
                                  sensorTimeStamp) == true) {
    MY_LOGD("get MTK_SENSOR_TIMESTAMP:%" PRIi64 " ", sensorTimeStamp);
  } else {
    MY_LOGW("cannot get MTK_SENSOR_TIMESTAMP");
  }
  return sensorTimeStamp;
}

/******************************************************************************
 * Get readout timestamp from request data
 ******************************************************************************/
MINT64 AiMemcBase::GetReadoutTimestamp(std::shared_ptr<RequestData> req) {
  IMetadata* pHalMeta = req->mvPrivateMeta.begin()->second.get();
  MINT64 readoutTimeStamp = 0;
  if (IMetadata::getEntry<MINT64>(pHalMeta, MTK_P1NODE_FRAME_START_TIMESTAMP,
                                  readoutTimeStamp) == true) {
    MY_LOGD("get MTK_P1NODE_FRAME_START_TIMESTAMP :%" PRIi64 " ",
            readoutTimeStamp);
  } else {
    MY_LOGW("cannot get MTK_P1NODE_FRAME_START_TIMESTAMP");
  }
  return readoutTimeStamp;
}

/******************************************************************************
 * AI Memc common function: Do Callback
 ******************************************************************************/
void AiMemcBase::DoCallback(std::shared_ptr<MetaData>& data) {
  CAM_ULOGM_APILIFE();

  auto& reqs = data->mRequests;

  // Wait response from GPU Helper
  MemcOutputParams output = {0, false, 0};
  if (mAiMemcLibrary) {
    mAiMemcLibrary->GetResult(mAiMemcHandler, &output);
  }

  // Make request size is the same;
  MY_LOGF_IF((output.aiMemcReqId != data->mAiMemcReqId), "%d vs %d",
             output.aiMemcReqId, data->mAiMemcReqId);
  MY_LOGD("AiMemc Output Request Id: %d", output.aiMemcReqId);

  for (size_t i = 0; i < reqs.size(); i++) {
    auto& req = reqs[i];
    size_t bufIdx = 0;
    size_t totalSize = req->mInBufs.size() + req->mOutBufs.size();

    ResultData result;
    std::shared_ptr<IMetadata> pRetAppMeta = std::make_shared<IMetadata>();
    std::shared_ptr<IMetadata> pRetHalMeta = std::make_shared<IMetadata>();
    result.bCompleted = true;
    result.status = data->mSuccess ? Core_OK : Core_Fail;
    result.requestNo = req->mRequestNo;
    result.completedBufs.resize(totalSize);

    for (const auto& buf : req->mInBufs) {
      MY_LOGD("Input index %ld", buf.first);
      result.completedBufs[bufIdx] = buf.second;
      bufIdx++;
    }

    for (const auto& buf : req->mOutBufs) {
      MY_LOGD("Output index %ld", buf.first);
      result.completedBufs[bufIdx] = buf.second;
      bufIdx++;
    }

    // Make sure buf is same as total size;
    MY_LOGF_IF((bufIdx != totalSize), "%zu vs %zu", bufIdx, totalSize);

    // report if it's an error frame
    MY_LOGE_IF((result.status == Core_Fail), "RequestNo: %d is an error frame!",
               result.requestNo);

    MY_LOGI(
        "RequestNo: %d, Status: %d, input size: %zu , output size: %zu, "
        "total result size: %zu",
        result.requestNo, result.status, req->mInBufs.size(),
        req->mOutBufs.size(), result.completedBufs.size());

    // update timestamp
    MINT64 SensorTimeStamp = 0;
    MINT64 ReadoutTimeStamp = 0;
    MemcState state = req->mInBufs.size() == 0 ? MemcState::STATE_EVEN_FRAME
                                               : MemcState::STATE_ODD_FRAME;
    if (state == MemcState::STATE_ODD_FRAME) {
      // t0
      auto it_sensor = mSensorTimestampMap.find(result.requestNo);
      auto it_readout = mReadoutTimestampMap.find(result.requestNo);
      SensorTimeStamp = it_sensor->second;
      ReadoutTimeStamp = it_readout->second;
    } else {
      // (t0 + t1) / 2
      auto it_sensor_0 = mSensorTimestampMap.find(result.requestNo - 2);
      auto it_sensor_1 = mSensorTimestampMap.find(result.requestNo + 2);
      auto it_readout_0 = mReadoutTimestampMap.find(result.requestNo - 2);
      auto it_readout_1 = mReadoutTimestampMap.find(result.requestNo + 2);
      SensorTimeStamp = it_sensor_0->second / 2 + it_sensor_1->second / 2;
      ReadoutTimeStamp = it_readout_0->second / 2 + it_readout_1->second / 2;
    }

    IMetadata::setEntry<MINT64>(pRetAppMeta.get(), MTK_SENSOR_TIMESTAMP,
                                SensorTimeStamp);
    IMetadata::setEntry<MINT64>(
        pRetHalMeta.get(), MTK_P1NODE_FRAME_START_TIMESTAMP, ReadoutTimeStamp);
    MY_LOGD("SensorTimeStamp :%" PRIi64 " ", SensorTimeStamp);
    MY_LOGD("ReadoutTimestamp :%" PRIi64 " ", ReadoutTimeStamp);

    result.pMetaRet = pRetAppMeta;
    result.pMetaHal = pRetHalMeta;

    mDevice->performCallback(result);
  }
}

/******************************************************************************
 * Message Queue
 ******************************************************************************/
void AiMemcBase::Process() {
  while (true) {
    auto msg = mRequestQueue.Pop();
    if (!msg) {
      break;
    }

    MY_LOGD("Process message type: %d, ", static_cast<int>(msg->mType));

    // if (msg->mType == RequestType::TYPE_CALLBACK_DIRECTLY) {
    //  ByPassing(msg->mData->mRequests, /* success */ true);
    if (msg->mType == RequestType::TYPE_FLUSH) {
      TransitionTo(MemcState::STATE_INIT, msg->mData->mRequests);
    } else if (msg->mType == RequestType::TYPE_PROCESS_REQUEST) {
      MY_LOGD("Receive request: %d, input size: %zu, output size: %zu",
              msg->mData->mRequests[0]->mRequestNo,
              msg->mData->mRequests[0]->mInBufs.size(),
              msg->mData->mRequests[0]->mOutBufs.size());

      MemcState newState = msg->mData->mRequests[0]->mInBufs.size() == 0
                               ? MemcState::STATE_EVEN_FRAME
                               : MemcState::STATE_ODD_FRAME;
      TransitionTo(newState, msg->mData->mRequests);
    }
  }
}

/******************************************************************************
 * AI Memc Base function: No do inference
 ******************************************************************************/
void AiMemcBase::DoInference(
    std::vector<std::shared_ptr<RequestData>>& newReqs) {
  CAM_ULOGM_APILIFE();
  UNUSED(newReqs);
  auto prevReqs1 = mRequests.Pop();
  auto prevReqs2 = mRequests.Pop();
  Bypassing(prevReqs1, /* success */ true);
  Bypassing(prevReqs2, /* success */ true);
}

/******************************************************************************
 * AI Memc common function: ByPassing (No inference)
 ******************************************************************************/
void AiMemcBase::Bypassing(std::vector<std::shared_ptr<RequestData>>& reqs,
                           bool success) {
  CAM_ULOGM_APILIFE();
  MY_LOGI("Bypassing");
  MemcBufParams param = {0, -1, 0, 0, 0, 0, 0, 0};
  uint32_t aiMemcReqId = 0;
  if (mAiMemcLibrary) {
    mAiMemcLibrary->ApplyApu(mAiMemcHandler, MemcExeMode::Bypass, &param,
                             &param, &param, &aiMemcReqId);
  }

  auto data = std::make_shared<MetaData>(reqs, aiMemcReqId, success);
  auto msg =
      std::make_shared<RequestMsg>(RequestType::TYPE_WAIT_RESPONSE, data);
  mProcessQueue.Push(msg);
}

/******************************************************************************
 * Message Queue: Handle Result
 ******************************************************************************/
void AiMemcBase::ProcessResult() {
  while (true) {
    auto msg = mProcessQueue.Pop();
    if (!msg) {
      break;
    }

    DoCallback(msg->mData);
  }
}

/******************************************************************************
 * State Mechanism
 ******************************************************************************/
void AiMemcBase::TransitionTo(
    MemcState newState,
    std::vector<std::shared_ptr<RequestData>>& newReqs) {
  CAM_ULOGM_APILIFE();
  MY_LOGI("%s -> %s", ToString(mState).c_str(), ToString(newState).c_str());

  switch (mState) {
    case MemcState::STATE_INIT:
      if (newState == MemcState::STATE_INIT) {
        // Do Nothing
      } else if (newState == MemcState::STATE_ODD_FRAME) {
        // Correct State (0 -> 1), first frame, keep it.
        mRequests.Push(newReqs);
        mState = newState;
      } else if (newState == MemcState::STATE_EVEN_FRAME) {
        // Wrong State: callback error directly.
        // No need to update new state.
        Bypassing(newReqs, /* success */ false);
      } else {
        MY_LOGF("TransitionTo unkown state");
      }
      break;
    case MemcState::STATE_ODD_FRAME:
      if (newState == MemcState::STATE_INIT) {
        // Correct State(1 -> 0): Flush happened, return all unhandled frames.
        // Only 1 frame is expected
        auto prevReqs = mRequests.Pop();
        Bypassing(prevReqs, /* success */ true);
        mState = newState;
      } else if (newState == MemcState::STATE_ODD_FRAME) {
        // Wrong State: (1 -> 1): Callback previous ODD frame with fail.
        // Only 1 frame is expected
        auto prevReqs = mRequests.Pop();
        Bypassing(prevReqs, /* error */ false);
        mRequests.Push(newReqs);
      } else if (newState == MemcState::STATE_EVEN_FRAME) {
        // Correct State(1 -> 2): Receive inserted output buffer.
        mRequests.Push(newReqs);
        mState = newState;
      } else {
        MY_LOGF("TransitionTo unkown state");
      }
      break;
    case MemcState::STATE_EVEN_FRAME:
      if (newState == MemcState::STATE_INIT) {
        // Correct State(2 -> 0): Flush happened, return all unhandled frames.
        // Two frames are expected
        auto prevReqs1 = mRequests.Pop();
        Bypassing(prevReqs1, /* success */ true);
        auto prevReqs2 = mRequests.Pop();
        Bypassing(prevReqs2, /* success */ false);
        mState = newState;
      } else if (newState == MemcState::STATE_ODD_FRAME) {
        // Correct State(2 -> 1): Flush happened, return all unhandled frames.
        // Two frames are expected
        if (mRequests.Size() != 2) {
          // Should not happened.
          MY_LOGF("Must be two frames in queue");
        }
        // Do inference.
        DoInference(newReqs);

        mRequests.Push(newReqs);
        mState = newState;
      } else if (newState == MemcState::STATE_EVEN_FRAME) {
        // Wrong State(2 -> 2): Return pervious ODD(OK) and EVEN(fail)
        // Change state back to init;
        auto prevReqs1 = mRequests.Pop();
        auto prevReqs2 = mRequests.Pop();
        Bypassing(prevReqs1, /* success */ true);
        Bypassing(prevReqs2, /* success */ false);
        Bypassing(newReqs, /* success */ false);
        mState = MemcState::STATE_INIT;
      } else {
        MY_LOGF("TransitionTo unkown state");
      }
      break;
  }
}

/******************************************************************************
 * Util function
 ******************************************************************************/
const std::string AiMemcBase::ToString(MemcState state) {
  std::string ret = "UNKNOWN";
  switch (state) {
    case MemcState::STATE_INIT:
      ret = "INITIAL";
      break;
    case MemcState::STATE_ODD_FRAME:
      ret = "ODD";
      break;
    case MemcState::STATE_EVEN_FRAME:
      ret = "EVEN";
      break;
  }
  return ret;
}

/******************************************************************************
 * AI Memc By Passing Mode: Pss event and do nothing
 ******************************************************************************/
AiMemc::AiMemc(CoreDeviceAiMemcImpl* device, std::string name, MemcExeMode mode)
    : AiMemcBase(device, name), mExeMode(mode) {
  CAM_ULOGM_APILIFE();
}

/******************************************************************************
 *
 ******************************************************************************/
AiMemc::~AiMemc() {
  CAM_ULOGM_APILIFE();
}

/******************************************************************************
 * AI Memc function: Do inference
 ******************************************************************************/
void AiMemc::DoInference(std::vector<std::shared_ptr<RequestData>>& newReqs) {
  CAM_ULOGM_APILIFE();
  auto prevReqs1 = mRequests.Pop();
  auto prevReqs2 = mRequests.Pop();

  MemcBufParams iT0 = {0, -1, 0, 0, 0, 0, 0, 0};
  iT0.bufferId = prevReqs1[0]->mRequestNo;

  MemcBufParams iT1 = {0, -1, 0, 0, 0, 0, 0, 0};
  iT1.bufferId = newReqs[0]->mRequestNo;

  MemcBufParams out = {0, -1, 0, 0, 0, 0, 0, 0};
  out.bufferId = prevReqs2[0]->mRequestNo;

  auto fillParam = [&](auto& bufs, MemcBufParams* params) {
    for (const auto& buf : bufs) {
      auto image = buf.second;
      image->lockBuf(LOG_TAG, mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                                  mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);
      params->fd = image->getHeapID();
      size_t planeCount = image->getPlaneCount();
      size_t bufSizeByte = 0;
      for (size_t i = 0; i < planeCount; ++i) {
        bufSizeByte += image->getBufSizeInBytes(i);
      }
      params->bufSizeByte = bufSizeByte;
      params->bufOffsetByte = 0;
      params->bufHandle = image->getBufferHandle();
      params->width = mDevice->getWidth();
      params->height = mDevice->getHeight();
      params->format = mDevice->getFormat();
      MY_LOGI("DoInference width=%d, height=%d, format=%d", params->width,
              params->height, params->format);
      CAM_ULOGME("coredevice params handle=%p, image handle=%p",
                 params->bufHandle, image->getBufferHandle());
      CAM_ULOGME("coredevice params fd=%d, image fd=%d", params->fd,
                 image->getHeapID());
      image->unlockBuf(LOG_TAG);
    }
    MY_LOGI("Buffer[%d]: FD: %d, Size(Byte): %zu", params->bufferId, params->fd,
            params->bufSizeByte);
    MY_LOGF_IF((bufs.size() != 1),
               "Buffer from RequestNo[%d] should be 1 but: %zu",
               params->bufferId, bufs.size());
  };

  fillParam(prevReqs1[0]->mInBufs, &iT0);
  fillParam(newReqs[0]->mInBufs, &iT1);
  fillParam(prevReqs2[0]->mOutBufs, &out);

  uint32_t aiMemcReqId = 0;
  if (mAiMemcLibrary) {
    mAiMemcLibrary->ApplyApu(mAiMemcHandler, mExeMode, &iT0, &iT1, &out,
                             &aiMemcReqId);
  }

  std::vector<std::shared_ptr<RequestData>> reqs = {prevReqs1[0], prevReqs2[0]};
  auto data = std::make_shared<MetaData>(reqs, aiMemcReqId, true);
  auto msg =
      std::make_shared<RequestMsg>(RequestType::TYPE_WAIT_RESPONSE, data);
  mProcessQueue.Push(msg);
}

};  // namespace model
};  // namespace CoreDev
};  // namespace v3
};  // namespace NSCam
