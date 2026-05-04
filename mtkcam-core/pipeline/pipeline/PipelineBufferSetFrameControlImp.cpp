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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "mtkcam-pipeline"
//
#include "pipeline/pipeline/PipelineBufferSetFrameControlImp.h"

#include <errno.h>
//
#include <cstring>
#include <iomanip>
#include <list>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
//
#include "MyUtils.h"
#include "mtkcam-interfaces/pipeline/hwnode/NodeId.h"
// [Bg service]
#include "mtkcam-interfaces/pipeline/prerelease/IPreReleaseRequest.h"

#define ULOG_MOD NSCam::Utils::ULog::MOD_PIPELINE_CONTEXT
CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);

using LogTool = NSCam::Utils::LogTool;
using CamProfile = NSCam::Utils::CamProfile;

namespace ULog = NSCam::Utils::ULog;
using ULogPrinter = ULog::ULogPrinter;
using DetailsType = ULog::DetailsType;
//
// [Bg service]
using IPreReleaseRequestMgr =
    NSCam::v3::pipeline::prerelease::IPreReleaseRequestMgr;

#define MAIN_CLASS_NAME PipelineBufferSetFrameControlImp
using PipelineBufferSetFrameControlImp =
    NSCam::v3::pipeline::NSPipelineBufferSetFrameControlImp::
        PipelineBufferSetFrameControlImp;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) do { if (cond) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...) do { if (cond) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...) do { if (cond) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...) do { if (cond) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...) do { if (cond) { MY_LOGE(__VA_ARGS__); } }while(0)
#define MY_LOGF_IF(cond, ...) do { if (cond) { MY_LOGF(__VA_ARGS__); } }while(0)
//
#define LOGLEVEL 0
#define MY_LOG1(...) MY_LOGD_IF((1 <= LOGLEVEL), __VA_ARGS__)
#define MY_LOG2(...) MY_LOGD_IF((2 <= LOGLEVEL), __VA_ARGS__)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {

/******************************************************************************
 *
 ******************************************************************************/
/**
 * The log level
 *
 * == 0:
 *  Do nothing.
 *
 * >= 1:
 *  TBD
 *
 * >= 2:
 *  Dump the configuration and topology of every pipeline frame (on
 * finishConfiguration()).
 *
 * >= 3:
 *  Print the log for the abnormal status of buffer and UserManager
 * (in getBufferLocked()).
 *
 */
static int32_t gLogLevel = NSCam::Utils::Properties::property_get_int32(
    "persist.vendor.debug.camera.pipelineframe",
    0);

/******************************************************************************
 *
 ******************************************************************************/
static uint64_t getDurationInUS(struct timespec const& t1,
                                struct timespec const& t2) {
  struct timespec diff;
  if (t2.tv_nsec - t1.tv_nsec < 0) {
    diff.tv_sec = t2.tv_sec - t1.tv_sec - 1;
    diff.tv_nsec = t2.tv_nsec - t1.tv_nsec + 1000000000;
  } else {
    diff.tv_sec = t2.tv_sec - t1.tv_sec;
    diff.tv_nsec = t2.tv_nsec - t1.tv_nsec;
  }
  return (diff.tv_sec * 1000000.0 + diff.tv_nsec / 1000.0);
}

/******************************************************************************
 *
 ******************************************************************************/
static std::string getFrameLifetimeLog(struct timespec const& start,
                                       struct timespec const& end) {
  std::string os;
  auto pLogTool = LogTool::get();
  if ((pLogTool)) {
    os += "{";
    os += pLogTool->convertToFormattedLogTime(&start);
    if (0 != end.tv_sec || 0 != end.tv_nsec) {
      os += " -> ";
      os += pLogTool->convertToFormattedLogTime(&end);
      os += " (";
      os += std::to_string(getDurationInUS(start, end));
      os += "us)";
    }
    os += "}";
  }
  return os;
}

/******************************************************************************
 *
 ******************************************************************************/
static std::string toString(const std::vector<IPipelineFrame::Timestamp>& o) {
  std::ostringstream oss;
  oss << '[' << o.size() << "]{";
  for (auto const& v : o) {
    oss << "{.sensor=" << v.sensor << " .sof=" << v.startOfFrame << '}';
  }
  oss << '}';
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
struct ToTitleMsg {
  IPipelineFrame const* pFrame = nullptr;
  StreamId_T streamId = -1;
  NodeId_T nodeId = eNODEID_UNKNOWN;
};
static std::string toTitleMsg(ToTitleMsg const& arg) {
  std::ostringstream oss;
  oss << "[";

  if (auto pFrame = arg.pFrame) {
    oss << " requestNo:" << pFrame->getRequestNo();
    oss << " frameNo:" << pFrame->getFrameNo();
  }

  if (arg.streamId >= 0) {
    oss << " streamId:" << toHexString(arg.streamId);
  }

  if (arg.nodeId != eNODEID_UNKNOWN) {
    oss << " nodeId:" << toHexString(arg.nodeId);
  }

  oss << " ]";
  return oss.str();
}

static std::string toTitleMsg(IPipelineFrame const* pFrame,
                              StreamId_T streamId = -1L) {
  return toTitleMsg(ToTitleMsg{.pFrame = pFrame, .streamId = streamId});
}

/******************************************************************************
 *
 ******************************************************************************/
struct ReturnResult {
  std::weak_ptr<IPipelineFrameHalResultProcessor> pHalResultProcessor;
  uint32_t requestNo = -1;
  uint32_t frameNo = -1;
  int64_t sensorTimestamp = 0;
  bool isFrameDestroyed = false;
  HalImageSetT* pHalImageSet = nullptr;  // all users released
  HalImageSetT* pHalImageSetO = nullptr;  // producers released
  HalMetaSetT* pHalMetaSet = nullptr;
  AppMetaSetT* pAppMetaSet = nullptr;
  HalMetaSetT* pHalPrivateMetaSet = nullptr;
};
static void handleReturnResult(ReturnResult const& arg) {
  auto pResultProcessor = arg.pHalResultProcessor.lock();
  if (pResultProcessor == nullptr) {
    return;
  }

  auto convert = [](auto& psrc, auto& dst) {
    if (psrc != nullptr) {
      auto& src = *psrc;
      for (auto const& b : src) {
        if (b != nullptr)
          dst.push_back(b);
      }
      src.clear();
    }
  };

  std::list<std::shared_ptr<IImageStreamBuffer>> aHalImageBuffers;
  if (auto p = arg.pHalImageSet) {
    aHalImageBuffers.splice(aHalImageBuffers.end(), *p);
  }

  std::list<std::shared_ptr<IImageStreamBuffer>> aHalImageBuffersO;
  if (auto p = arg.pHalImageSetO) {
    aHalImageBuffersO.splice(aHalImageBuffersO.end(), *p);
  }

  std::list<std::shared_ptr<IMetaStreamBuffer>> aHalMetaBuffers;
  convert(arg.pHalMetaSet, aHalMetaBuffers);

  std::list<std::shared_ptr<IMetaStreamBuffer>> aHalPrivateMetaBuffers;
  convert(arg.pHalPrivateMetaSet, aHalPrivateMetaBuffers);

  std::list<std::shared_ptr<IMetaStreamBuffer>> aAppMetaBuffers;
  convert(arg.pAppMetaSet, aAppMetaBuffers);

  pResultProcessor->returnResult(IPipelineFrameHalResultProcessor::ReturnResult{
      .requestNo = arg.requestNo,
      .frameNo = arg.frameNo,
      .sensorTimestamp = arg.sensorTimestamp,
      .isFrameDestroyed = arg.isFrameDestroyed,
      .pHalImageStreamBuffers =
          (aHalImageBuffers.empty() ? nullptr : &aHalImageBuffers),
      .pHalImageStreamBuffersO =
          (aHalImageBuffersO.empty() ? nullptr : &aHalImageBuffersO),
      .pHalMetaStreamBuffers =
          (aHalMetaBuffers.empty() ? nullptr : &aHalMetaBuffers),
      .pAppMetaStreamBuffers =
          (aAppMetaBuffers.empty() ? nullptr : &aAppMetaBuffers),
      .pHalPrivateMetaStreamBuffers =
          (aHalPrivateMetaBuffers.empty() ? nullptr : &aHalPrivateMetaBuffers),
  });
}

/******************************************************************************
 *
 ******************************************************************************/
auto IPipelineBufferSetFrameControl::castFrom(IPipelineFrame* pPipelineFrame)
    -> IPipelineBufferSetFrameControl* {
  if (pPipelineFrame == nullptr) {
    return nullptr;
  }

  auto name = pPipelineFrame->getMagicName();
  if (name == nullptr) {
    return nullptr;
  }

  if (0 != ::strcmp(name, IPipelineBufferSetFrameControl::magicName())) {
    return nullptr;
  }

  return reinterpret_cast<PipelineBufferSetFrameControlImp*>(
      pPipelineFrame->getMagicInstance());
}

/******************************************************************************
 *
 ******************************************************************************/
auto IPipelineBufferSetFrameControl::castFrom(
    std::shared_ptr<IPipelineFrame> const& pPipelineFrame)
    -> std::shared_ptr<IPipelineBufferSetFrameControl> {
  if (pPipelineFrame == nullptr) {
    return nullptr;
  }

  auto name = pPipelineFrame->getMagicName();
  if (name == nullptr) {
    return nullptr;
  }

  if (0 != ::strcmp(name, IPipelineBufferSetFrameControl::magicName())) {
    return nullptr;
  }

  auto p = reinterpret_cast<PipelineBufferSetFrameControlImp*>(
      pPipelineFrame->getMagicInstance());
  std::shared_ptr<IPipelineBufferSetFrameControl> temp(pPipelineFrame, p);
  return temp;
}

/******************************************************************************
 *
 ******************************************************************************/
namespace NSPipelineBufferSetFrameControlImp {

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::create(CreationParams const& arg)
    -> std::shared_ptr<MAIN_CLASS_NAME> {
  using T = MAIN_CLASS_NAME;
  auto raw_ptr = new T(arg);
  MY_LOGF_IF(raw_ptr == nullptr, "new operator failed");

  std::shared_ptr<T> temp(raw_ptr, [](auto p) {
    if (p != nullptr) {
      p->onLastStrongRef(nullptr);
    }
    delete p;
  });
  return temp;
}

/******************************************************************************
 *
 ******************************************************************************/
MAIN_CLASS_NAME::MAIN_CLASS_NAME(CreationParams const& arg)
    : mUserData(arg.pUserData),
      mFrameNo(arg.frameNo),
      mRequestNo(arg.requestNo),
      mRepeatingType(arg.repeatingType),
      mReqSensorIdInfo(arg.sensorIdInfo),
      mIsReprocessFrame(arg.isReprocessFrame),
      mGroupFrameType{arg.groupFrameType},
      mBatchInfo(arg.batchInfo),
      mCtrlLock(),
      mUserCallback(arg.pPipelineCallback),
      mListeners()
      //
      ,
      mStreamBufferProvider(arg.pStreamBufferProvider),
      mHalResultProcessor(arg.pHalResultProcessor),
      mPipelineNodeCallback(arg.pNodeCallback)
      //
      ,
      mItemMapLock(),
      mNodeStatusMap(),
      mpReleasedCollector(std::make_shared<ReleasedCollector>()),
      mpItemMap_AppImage(
        std::make_shared<ItemMap_AppImageT>(mpReleasedCollector.get())),
      mpItemMap_AppMeta(
        std::make_shared<ItemMap_AppMetaT>(mpReleasedCollector.get())),
      mpItemMap_HalImage(
        std::make_shared<ItemMap_HalImageT>(mpReleasedCollector.get())),
      mpItemMap_HalMeta(
        std::make_shared<ItemMap_HalMetaT>(mpReleasedCollector.get())),
      mpItemMap_HalPrivateMeta(
        std::make_shared<ItemMap_HalPrivateMetaT>(mpReleasedCollector.get())) {
  LogTool::get()->getCurrentLogTime(&mTimestampFrameCreated);
  ::memset(&mTimestampFrameDone, 0, sizeof(mTimestampFrameDone));
}

/******************************************************************************
 *
 ******************************************************************************/
void MAIN_CLASS_NAME::onLastStrongRef(const void* /*id*/) {
  if ((0 != mpItemMap_AppImage->mNonReleasedNum) ||
      (0 != mpItemMap_AppMeta->mNonReleasedNum) ||
      (0 != mpItemMap_HalImage->mNonReleasedNum) ||
      (0 != mpItemMap_HalMeta->mNonReleasedNum) ||
      (0 != mpItemMap_HalPrivateMeta->mNonReleasedNum)) {
    MY_LOGW(
        "%s buffers are not completely released: "
        "#(AppImage, AppMeta, HalImage, HalMeta, HalPrivateMeta)="
        "(%zd %zd %zd %zd, %zd)",
        toTitleMsg(this).c_str(), mpItemMap_AppImage->mNonReleasedNum,
        mpItemMap_AppMeta->mNonReleasedNum, mpItemMap_HalImage->mNonReleasedNum,
        mpItemMap_HalMeta->mNonReleasedNum,
        mpItemMap_HalPrivateMeta->mNonReleasedNum);

    auto printMap = [](IPrinter* printer, auto const& map) {
      for (auto& iter : map.mMap) {
        auto const& pItem = iter.second;
        if (pItem != nullptr) {
          if (pItem->getUsersManager() != nullptr) {
            pItem->getUsersManager()->dumpState(printer);
          }
        }
      }
    };

    ULogPrinter logPrinter(ULOG_MOD, LOG_TAG, DetailsType::DETAILS_WARNING,
                           "[onLastStrongRef] ");
    printMap(&logPrinter, *mpItemMap_AppMeta);
    printMap(&logPrinter, *mpItemMap_HalMeta);
    printMap(&logPrinter, *mpItemMap_HalPrivateMeta);
    printMap(&logPrinter, *mpItemMap_AppImage);
    printMap(&logPrinter, *mpItemMap_HalImage);
  }

  {
    auto pUserCallback = mUserCallback.lock();
    if (pUserCallback == nullptr) {
      MY_LOGW("%s Can't promote pUserCallback", toTitleMsg(this).c_str());
    } else {
      MY_LOGD("%s frame being destroyed", toTitleMsg(this).c_str());
      pUserCallback->onPipelineFrameDestroy(
          IPipelineCallback::PipelineFrameDestroy{
              .requestNo = getRequestNo(),
              .frameNo = getFrameNo(),
              .groupFrameType = getGroupFrameType(),
              .frame = this,
          });
    }
  }

  handleReturnResult(ReturnResult{
      .pHalResultProcessor = mHalResultProcessor,
      .requestNo = getRequestNo(),
      .frameNo = getFrameNo(),
      .sensorTimestamp =
          [ts = getTimestamps()]() { return ts.empty() ? 0 : ts[0].sensor; }(),
      .isFrameDestroyed = true,
  });

  for (auto const& listener : mListeners) {
    std::shared_ptr<MyListener::IListener> p = listener.mpListener.lock();
    if (p == 0) {
      continue;
    }
    MY_LOG2("%s destroyed, remove it from listners", toTitleMsg(this).c_str());
    p->onPipelineFrame(getFrameNo(),
                       IPipelineFrameListener::eMSG_FRAME_RELEASED,
                       listener.mpCookie);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
int MAIN_CLASS_NAME::attachListener(
    std::weak_ptr<IPipelineFrameListener> const& pListener,
    void* pCookie) {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  //
  mListeners.push_back(MyListener(pListener, pCookie));
  //
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::tryGetPipelineNode(NodeId_T nodeId) const
    -> std::shared_ptr<IPipelineNode> {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  //
  auto pNodeMap = mNodeConfig.lock();
  if (pNodeMap == nullptr) {
    MY_LOGE("%s Bad mNodeConfig: expired:%s - %s", toTitleMsg(this).c_str(),
            std::to_string(mNodeConfig.expired()).c_str(),
            getFrameLifetimeLog(mTimestampFrameCreated, mTimestampFrameDone)
                .c_str());
    return nullptr;
  }
  //
  auto it = pNodeMap->find(nodeId);
  if (it == pNodeMap->end()) {
    MY_LOGE("%s Cannot find nodeId:%s - %s", toTitleMsg(this).c_str(),
            toHexString(nodeId).c_str(),
            getFrameLifetimeLog(mTimestampFrameCreated, mTimestampFrameDone)
                .c_str());
    return nullptr;
  }
  //
  auto pContextNode = it->second;
  MY_LOGF_IF(
      pContextNode == nullptr, "%s Bad ContextNode - %s",
      toTitleMsg(this).c_str(),
      getFrameLifetimeLog(mTimestampFrameCreated, mTimestampFrameDone).c_str());
  return pContextNode->getNode();
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::getPipelineDAG() const -> IPipelineDAG const& {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  //
  MY_LOGF_IF(
      mpPipelineDAG == nullptr, "%s NULL PipelineDAG - %s",
      toTitleMsg(this).c_str(),
      getFrameLifetimeLog(mTimestampFrameCreated, mTimestampFrameDone).c_str());
  return *mpPipelineDAG;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::setStreamInfoSets(std::shared_ptr<StreamInfoSet>&& arg)
    -> void {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  mStreamInfoSet = std::move(arg);
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::getStreamInfoSets() const
    -> std::shared_ptr<const StreamInfoSet> {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  return mStreamInfoSet;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::setNodeIOStreams(NodeIOStreamsT&& arg) -> void {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  mNodeIOStreams = std::move(arg);
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::queryNodeIOStreams(NodeId_T nodeId,
                                         StreamIdSets* in,
                                         StreamIdSets* out) const -> int {
  auto toTitle = [this, nodeId]() {
    return toTitleMsg(ToTitleMsg{.pFrame = this, .nodeId = nodeId});
  };

  std::unique_lock<std::mutex> _l(mCtrlLock);

  auto it = mNodeIOStreams.find(nodeId);
  if (it == mNodeIOStreams.end()) {
    MY_LOGE("%s not found", toTitle().c_str());
    return -ENOENT;
  }

  if (in) {
    *in = *(it->second[0]);
  }
  if (out) {
    *out = *(it->second[1]);
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::setNodeIOMaps(std::map<NodeId_T, IOMaps>&& arg) -> void {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  mNodeIOMaps = std::move(arg);
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::queryNodeIOMaps(NodeId_T nodeId, IOMaps* iomaps) const
    -> int {
  auto toTitle = [this, nodeId]() {
    return toTitleMsg(ToTitleMsg{.pFrame = this, .nodeId = nodeId});
  };

  std::unique_lock<std::mutex> _l(mCtrlLock);

  auto it = mNodeIOMaps.find(nodeId);
  if (it == mNodeIOMaps.end()) {
    MY_LOGE("%s not found", toTitle().c_str());
    return -ENOENT;
  }

  if (iomaps != nullptr) {
    *iomaps = it->second;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
IStreamBufferSet& MAIN_CLASS_NAME::getStreamBufferSet() const {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  return *const_cast<MAIN_CLASS_NAME*>(this);
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::getPipelineNodeCallback() const
    -> std::shared_ptr<IPipelineNodeCallback> {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  //
  auto p = mPipelineNodeCallback.lock();
  //
  MY_LOGE_IF(
      p == 0, "%s Bad PipelineNodeCallback: expired:%s - %s",
      toTitleMsg(this).c_str(),
      std::to_string(mPipelineNodeCallback.expired()).c_str(),
      getFrameLifetimeLog(mTimestampFrameCreated, mTimestampFrameDone).c_str());
  return p;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::setPipelineNodeConfig(
    std::shared_ptr<const NodeActorMapT> const& arg) -> int {
  if (arg == nullptr) {
    MY_LOGE("%s - NULL value", toTitleMsg(this).c_str());
    return -EINVAL;
  }
  //
  if (arg->empty()) {
    MY_LOGE("%s - Empty value", toTitleMsg(this).c_str());
    return -EINVAL;
  }
  //
  std::unique_lock<std::mutex> _l(mCtrlLock);
  mNodeConfig = arg;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::setPipelineDAG(std::shared_ptr<IPipelineDAG> value)
    -> int {
  if (value == nullptr) {
    MY_LOGE("%s - NULL value", toTitleMsg(this).c_str());
    return -EINVAL;
  }
  //
  std::unique_lock<std::mutex> _l(mCtrlLock);
  mpPipelineDAG = std::move(value);
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::getTimestamps(int32_t sensorId) const
    -> std::vector<Timestamp> {
  auto id = sensorId;
  //
  std::unique_lock<std::mutex> _l(mTimestampsLock);
  if (id == -1) {
    if (mTimestamps.size() == 1) {
      return mTimestamps.begin()->second;
    }

    id = mActivePhysicalID;
  }
  //
  auto it = mTimestamps.find(id);
  if (it != mTimestamps.end()) {
    return it->second;
  }
  //
  MY_LOGD("%s The timestamp doesn't exist for sensorId:%d",
          toTitleMsg(this).c_str(), sensorId);
  return {};
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::setTimestamps(std::vector<Timestamp> const& timestamps,
                                    int32_t sensorId,
                                    char const* callerName) -> int {
  if (timestamps.empty()) {
    MY_LOGE("%s Caller:%s sets empty timestamps", toTitleMsg(this).c_str(),
            callerName);
    return -EINVAL;
  }

  std::unique_lock<std::mutex> _l(mTimestampsLock);
  auto ret = mTimestamps.emplace(sensorId, timestamps);
  if (!ret.second) {  // already existing and no insertion
    auto& oldTimestamps = ret.first->second;
    if (oldTimestamps.empty()) {
      MY_LOGE("%s Empty existing timestamps", toTitleMsg(this).c_str());
      return -1;
    }

    bool mismatch = /* oldTimestamp != timestamp */
        (oldTimestamps.size() != timestamps.size()) ||
        (0 != std::memcmp(oldTimestamps.data(), timestamps.data(),
                          (sizeof(timestamps[0]) * timestamps.size())));
    if (mismatch) {
      MY_LOGE(
          "%s Caller:%s is not allowed to overwrite existed timestamps: "
          "%s -> %s",
          toTitleMsg(this).c_str(), callerName, toString(oldTimestamps).c_str(),
          toString(timestamps).c_str());
      return -EEXIST;
    }
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::setActiveSensorID(int32_t physicalID) -> int {
  int err = 0;

  if (physicalID >= 0) {
    mActivePhysicalID = physicalID;
  }

  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::setTrackFrameResultParams(
    std::shared_ptr<TrackFrameResultParamsT const> const& arg) -> void {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  mTrackFrameResultParams = arg;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::getTrackFrameResultParams() const
    -> std::shared_ptr<TrackFrameResultParamsT const> {
  std::unique_lock<std::mutex> _l(mCtrlLock);
  return mTrackFrameResultParams;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::configureBuffer(char who, ConfigureImageBuffer const& arg)
    -> void {
  auto doIt = [&arg, this](auto pItemMap, auto actor) {
    pItemMap->add(arg.pBuffer, arg.pStreamInfo, arg.pUsersManager);
    mStreamActors[arg.pStreamInfo->getStreamId()] = actor;
  };

  switch (who) {
    case 'A':
      doIt(mpItemMap_AppImage, APP_IMAGE);
      break;
    case 'H':
      doIt(mpItemMap_HalImage, HAL_IMAGE);
      break;
    default:
      MY_LOGF("unknown kind:%c while using image map", who);
      break;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::configureBuffer(char who, ConfigureMetaBuffer const& arg)
    -> void {
  auto doIt = [&arg, this](auto pItemMap, auto actor) {
    pItemMap->add(arg.pBuffer, arg.pStreamInfo, arg.pUsersManager);
    mStreamActors[arg.pStreamInfo->getStreamId()] = actor;
  };

  switch (who) {
    case 'A':
      doIt(mpItemMap_AppMeta, APP_META);
      break;
    case 'H':
      doIt(mpItemMap_HalMeta, HAL_META);
      break;
    case 'P':
      doIt(mpItemMap_HalPrivateMeta, HAL_PRIVATE_META);
      break;
    default:
      MY_LOGF("unknown kind:%c while using meta map", who);
      break;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
int MAIN_CLASS_NAME::startConfiguration() {
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int MAIN_CLASS_NAME::finishConfigurationLocked() {
  if (mpPipelineDAG == nullptr || mNodeConfig.expired()) {
    MY_LOGE("PipelineDAG:%p mNodeConfig.expired:%s", mpPipelineDAG.get(),
            std::to_string(mNodeConfig.expired()).c_str());
    return -ENODEV;
  }
  //
  mpReleasedCollector->finishConfiguration(
      *mpItemMap_AppImage, *mpItemMap_AppMeta, *mpItemMap_HalImage,
      *mpItemMap_HalMeta, *mpItemMap_HalPrivateMeta);
  //

  for (auto v : mNodeIOStreams) {
    auto pNodeStatus = std::make_shared<NodeStatus>();
    //
    auto const nodeId = v.first;
    auto const& in = *(v.second[0]);
    auto const& out = *(v.second[1]);
    //
    {
      // I:Meta
      for (auto streamId : in.meta) {
        auto pIO = std::make_shared<NodeStatus::IO>();
        pNodeStatus->mISetMeta.push_back(pIO);
        pIO->mMapItem = getMapItemLocked(streamId);
        MY_LOGF_IF(pIO->mMapItem == 0, "No I meta item for streamId:%s",
                   toHexString(streamId).c_str());
      }
      // I:Image
      for (auto streamId : in.image) {
        auto pIO = std::make_shared<NodeStatus::IO>();
        pNodeStatus->mISetImage.push_back(pIO);
        pIO->mMapItem = getMapItemLocked(streamId);
        MY_LOGF_IF(pIO->mMapItem == 0, "No I image item for streamId:%s",
                   toHexString(streamId).c_str());
      }
    }
    {
      // O:Meta
      for (auto streamId : out.meta) {
        auto pIO = std::make_shared<NodeStatus::IO>();
        pNodeStatus->mOSetMeta.push_back(pIO);
        pIO->mMapItem = getMapItemLocked(streamId);
        MY_LOGF_IF(pIO->mMapItem == 0, "No O meta item for streamId:%s",
                   toHexString(streamId).c_str());
      }
      // O:Image
      for (auto streamId : out.image) {
        auto pIO = std::make_shared<NodeStatus::IO>();
        pNodeStatus->mOSetImage.push_back(pIO);
        pIO->mMapItem = getMapItemLocked(streamId);
        MY_LOGF_IF(pIO->mMapItem == 0, "No O image item for streamId:%s",
                   toHexString(streamId).c_str());
      }
    }
    //
    if (!pNodeStatus->mISetMeta.empty() || !pNodeStatus->mOSetMeta.empty() ||
        !pNodeStatus->mISetImage.empty() || !pNodeStatus->mOSetImage.empty()) {
      mNodeStatusMap.emplace(nodeId, pNodeStatus);
      mNodeStatusMap.mInFlightNodeCount++;
      //
      MY_LOG1("nodeId:%s Image:I/O#=%zu/%zu Meta:I/O#=%zu/%zu",
              toHexString(nodeId).c_str(), pNodeStatus->mISetImage.size(),
              pNodeStatus->mOSetImage.size(), pNodeStatus->mISetMeta.size(),
              pNodeStatus->mOSetMeta.size());
    }
  }
  //
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int MAIN_CLASS_NAME::finishConfiguration() {
  int err = 0;
  {
    std::unique_lock<std::mutex> _lLock(mCtrlLock);
    std::unique_lock<std::timed_mutex> _lItemMapLock(mItemMapLock);
    err = finishConfigurationLocked();
  }
  //
  if (gLogLevel >= 2) {
    ULogPrinter logPrinter(ULOG_MOD, LOG_TAG, DetailsType::DETAILS_INFO,
                           "[finishConfiguration] ");
    dumpState(&logPrinter, {});
  }
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IUsersManager> MAIN_CLASS_NAME::findSubjectUsersLocked(
    StreamId_T streamId) const {
  auto doIt = [](auto streamId, auto const& map) {
    auto item = map->getItemFor(streamId);
    return item.get() ? item->mUsersManager : nullptr;
  };

  switch (whatStream(mStreamActors, streamId)) {
    case APP_META:
      return doIt(streamId, mpItemMap_AppMeta);
    case HAL_META:
      return doIt(streamId, mpItemMap_HalMeta);
    case APP_IMAGE:
      return doIt(streamId, mpItemMap_AppImage);
    case HAL_IMAGE:
      return doIt(streamId, mpItemMap_HalImage);
    case HAL_PRIVATE_META:
      return doIt(streamId, mpItemMap_HalPrivateMeta);
    default:
      break;
  }

  MY_LOGW("%s not found", toTitleMsg(this, streamId).c_str());
  return nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
template <class ItemMapT>
auto MAIN_CLASS_NAME::getBufferLockedImp(StreamId_T streamId,
                                         UserId_T userId,
                                         ItemMapT const& rMap) const
    -> std::shared_ptr<typename ItemMapT::IStreamBufferT> {
  if (0 == rMap.mNonReleasedNum) {
    MY_LOGW_IF(1, "%s mNonReleasedNum==0", toTitleMsg(this, streamId).c_str());
    return NULL;
  }
  //
  std::shared_ptr<typename ItemMapT::ItemT> pItem = rMap.getItemFor(streamId);
  if (pItem == 0) {
    MY_LOGW_IF(1, "%s cannot find from map",
               toTitleMsg(this, streamId).c_str());
    return NULL;
  }
  //
  if (!pItem->mBitStatus.test(eBUF_STATUS_ACQUIRE) &&
      !pItem->mBitStatus.test(eBUF_STATUS_DETACHED) &&
      !pItem->mBitStatus.test(eBUF_STATUS_ATTACHED)) {
    if (pItem->mBitStatus.test(eBUF_STATUS_ACQUIRE_FAILED)) {
      pItem->mUsersManager->markUserStatus(userId,
                                           IUsersManager::UserStatus::RELEASE);
      MY_LOGW("%s Failure in previous acquiring buffer",
              toTitleMsg(this, streamId).c_str());
      return NULL;
    }
    MY_LOGF_IF(
        pItem->mBuffer != 0, "%s Non-null buffer but non-acquired status:%#lx",
        toTitleMsg(this, streamId).c_str(), pItem->mBitStatus.to_ulong());
    //
    if constexpr (std::is_same<ItemMapT, ItemMap_HalImageT>::value ||
                  std::is_same<ItemMapT, ItemMap_AppImageT>::value) {
      int err = [&, this]() -> int {
        int err = 0;

        auto pStreamBufferProvider = mStreamBufferProvider.lock();
        if (pStreamBufferProvider == nullptr) {
          MY_LOGE("%s Failed on mStreamBufferProvider.lock()- expired:%d",
                  toTitleMsg(this, streamId).c_str(),
                  mStreamBufferProvider.expired());
          return -ENODEV;
        }
        CamProfile profile(__FUNCTION__, "requestStreamBuffer");
        std::shared_ptr<typename ItemMapT::IStreamBufferT> pBuffer;
        mItemMapLock.unlock();
        err = pStreamBufferProvider->requestStreamBuffer(
            [&](auto const& sb) {
              if (sb != nullptr) {
                pBuffer = sb;
                pBuffer->setUsersManager(pItem->mUsersManager);
              }
            },
            IPipelineFrameStreamBufferProvider::RequestStreamBuffer{
                .requestNo = getRequestNo(),
                .frameNo = getFrameNo(),
                .streamInfo = pItem->mStreamInfo,
            });
        mItemMapLock.lock();
        pItem->mBuffer = pBuffer;
        profile.print_overtime_with_func(10,
            [&]() {
              return toTitleMsg(this, streamId);
            });
        if (0 == err && pItem->mBuffer != 0) {
          pItem->mBuffer->setUsersManager(pItem->mUsersManager);
          pItem->mBitStatus.set(eBUF_STATUS_ACQUIRE);
        } else {
          if (pItem->mBuffer != 0) {
            MY_LOGW("%s acquire buffer error! mark buffer status:ERROR",
              toTitleMsg(this, streamId).c_str());
            pItem->mBuffer->markStatus(STREAM_BUFFER_STATUS::ERROR);
          }
          pItem->mBitStatus.set(eBUF_STATUS_ACQUIRE_FAILED);
          pItem->mUsersManager->markUserStatus(
              userId, IUsersManager::UserStatus::RELEASE);
        }
        return err;
      }();

      if (0 != err || pItem->mBuffer == 0) {
#if 0
                MY_LOGE(
                    "%s mBuffer:%p err:%d(%s)",
                    toTitleMsg(this, streamId).c_str(),
                    pItem->mBuffer.get(),
                    err, ::strerror(-err));
#endif
        return NULL;
      }
    }
  }
  //
  if (pItem->mBuffer == nullptr) {
    if (pItem->mBitStatus.test(eBUF_STATUS_DETACHED) &&
       !pItem->mBitStatus.test(eBUF_STATUS_ATTACHED)) {
      MY_LOGD("[Detached]%s mBitStatus(%#lx) pValue->mBuffer == 0",
            toTitleMsg(this, streamId).c_str(), pItem->mBitStatus.to_ulong());
    } else {
      MY_LOGW("%s mBitStatus(%#lx) pValue->mBuffer == 0",
            toTitleMsg(this, streamId).c_str(), pItem->mBitStatus.to_ulong());
    }
    return NULL;
  }
  //
  return pItem->mBuffer;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t MAIN_CLASS_NAME::detachHalStreamBuffer(
    const StreamId_T streamId,
    const UserId_T userId,
    std::shared_ptr<IImageStreamBuffer>* phalBuffer) {
  (void)userId;
  std::unique_lock<std::timed_mutex> _lItemMapLock(mItemMapLock);
  auto pItem = mpItemMap_HalImage->getItemFor(streamId);
  if (pItem == nullptr) {
    MY_LOGW_IF(1, "%s cannot find from map",
               toTitleMsg(this, streamId).c_str());
    return -1;
  }
  if (!pItem->mBitStatus.test(eBUF_STATUS_ACQUIRE)) {
    MY_LOGD("%s: buffer is not acquired and force detach it",
            toTitleMsg(this, streamId).c_str());
  }
  pItem->mBitStatus.set(eBUF_STATUS_DETACHED);
  if (pItem->mBuffer != nullptr) {
    pItem->mBuffer->setUsersManager(nullptr);
    if (phalBuffer != nullptr) {
      *phalBuffer = pItem->mBuffer;
    }
    pItem->mBuffer = nullptr;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t MAIN_CLASS_NAME::attachHalStreamBuffer(
    StreamId_T streamId,
    UserId_T userId,
    std::shared_ptr<IImageStreamBuffer> halBuffer) {
  (void)userId;
  std::unique_lock<std::timed_mutex> _lItemMapLock(mItemMapLock);
  if (halBuffer == nullptr) {
    MY_LOGW("could not attach a null buffer");
    return -1;
  }
  auto pItem = mpItemMap_HalImage->getItemFor(streamId);
  if (pItem == nullptr) {
    MY_LOGW_IF(1, "%s cannot find from map",
               toTitleMsg(this, streamId).c_str());
    return -1;
  }
  if (pItem->mBuffer != nullptr) {
    MY_LOGW("%s: this stream already has buffer",
            toTitleMsg(this, streamId).c_str());
    return -1;
  }
  pItem->mBitStatus.set(eBUF_STATUS_ATTACHED);
  pItem->mBuffer = halBuffer;
  pItem->mBuffer->setUsersManager(pItem->mUsersManager);
  return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
template <class ItemMapT>
auto MAIN_CLASS_NAME::getBufferLocked(StreamId_T streamId,
                                      UserId_T userId,
                                      ItemMapT const& rMap) const
    -> std::shared_ptr<typename ItemMapT::IStreamBufferT> {
  auto toTitle = [this, streamId, nodeId = userId]() {
    return toTitleMsg(
        ToTitleMsg{.pFrame = this, .streamId = streamId, .nodeId = nodeId});
  };

  auto pBuffer = getBufferLockedImp(streamId, userId, rMap);

  //
  if (!pBuffer.get()) {
    MY_LOGW_IF(1, "%s NULL buffer", toTitle().c_str());
    return nullptr;
  }
  if (gLogLevel >= 3) {
    auto pUsersManager = pBuffer->getUsersManager();
    MY_LOGF_IF(!pUsersManager.get(), "%s Bad UsersManager", toTitle().c_str());

    /**
    * The buffer is NOT available if all users have released this buffer
    * (so as to be marked as released).
    */
    if (0 == pUsersManager->haveAllUsersReleased()) {
      MY_LOGW_IF(1, "%s all users released this buffer", toTitle().c_str());
      return nullptr;
    }
  }

  return pBuffer;
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IMetaStreamBuffer> MAIN_CLASS_NAME::getMetaBuffer(
    StreamId_T streamId,
    UserId_T userId) const {
  mItemMapLock.lock();
  //
  std::shared_ptr<IMetaStreamBuffer> pBuffer = nullptr;
  switch (whatStream(mStreamActors, streamId)) {
    case APP_META:
      pBuffer = getBufferLocked(streamId, userId, *mpItemMap_AppMeta);
      break;
    case HAL_META:
      pBuffer = getBufferLocked(streamId, userId, *mpItemMap_HalMeta);
      break;
    case HAL_PRIVATE_META:
      pBuffer = getBufferLocked(streamId, userId, *mpItemMap_HalPrivateMeta);
      break;
    default:
      break;
  }
  mItemMapLock.unlock();
  return pBuffer;
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IImageStreamBuffer> MAIN_CLASS_NAME::getImageBuffer(
    StreamId_T streamId,
    UserId_T userId) const {
  mItemMapLock.lock();
  //
  std::shared_ptr<IImageStreamBuffer> pBuffer = nullptr;
  switch (whatStream(mStreamActors, streamId)) {
    case APP_IMAGE:
      pBuffer = getBufferLocked(streamId, userId, *mpItemMap_AppImage);
      break;
    case HAL_IMAGE:
      pBuffer = getBufferLocked(streamId, userId, *mpItemMap_HalImage);
      break;
    default:
      break;
  }
  mItemMapLock.unlock();
  return pBuffer;
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t MAIN_CLASS_NAME::markUserStatus(StreamId_T const streamId,
                                         UserId_T userId,
                                         uint32_t eStatus) {
  std::unique_lock<std::timed_mutex> _l(mItemMapLock);
  //
  auto pSubjectUsers = findSubjectUsersLocked(streamId);
  if (pSubjectUsers == 0) {
    return -ENOENT;
  }
  //
  return pSubjectUsers->markUserStatus(userId, eStatus);
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IMyMap::IItem> MAIN_CLASS_NAME::getMapItemLocked(
    StreamId_T streamId) const {
  switch (whatStream(mStreamActors, streamId)) {
    case APP_META:
      return (*mpItemMap_AppMeta).getItemFor(streamId);
    case HAL_META:
      return (*mpItemMap_HalMeta).getItemFor(streamId);
    case APP_IMAGE:
      return (*mpItemMap_AppImage).getItemFor(streamId);
    case HAL_IMAGE:
      return (*mpItemMap_HalImage).getItemFor(streamId);
    case HAL_PRIVATE_META:
      return (*mpItemMap_HalPrivateMeta).getItemFor(streamId);
    default:
      break;
  }
  return nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
bool MAIN_CLASS_NAME::updaterRun(NodeId_T const nodeId,
          NodeStatusMap& rNodeStatusMap,
          std::bitset<8>& rNodeStatusUpdated,
          uint32_t& bufferStatus) {
  auto toTitleMsg = [this, nodeId]() {
    std::string os;
    os += "[";
    os += " frameNo:" + std::to_string(getFrameNo());
    os += " nodeId:" + toHexString(nodeId);
    os += " ]";
    return os;
  };

  bool isAnyUpdate = false;

  // buffer status check
  bool bufStatusCheck = false;
  if (nodeId == eNODEID_JpegNode &&
      rNodeStatusMap.find(eNODEID_JpegNode) != rNodeStatusMap.end()) {
    bufStatusCheck = true;
  }
  //
  auto iter = rNodeStatusMap.find(nodeId);
  if (iter == rNodeStatusMap.end()) {
    MY_LOGE("%s not found", toTitleMsg().c_str());
    return false;
  }
  //
  std::shared_ptr<NodeStatus> pNodeStatus = iter->second;
  if (pNodeStatus == 0) {
    MY_LOGE("%s NULL buffer", toTitleMsg().c_str());
    return false;
  }
  //
  // O Image
  if (updateNodeStatus(nodeId, pNodeStatus->mOSetImage, bufStatusCheck,
    bufferStatus)) {
    isAnyUpdate = true;
    rNodeStatusUpdated.set(
        IPipelineFrameListener::eMSG_ALL_OUT_IMAGE_BUFFERS_RELEASED);
    MY_LOG2("%s O Image Buffers Released", toTitleMsg().c_str());
  }
  // I Image
  if (updateNodeStatus(nodeId, pNodeStatus->mISetImage, false, bufferStatus)) {
    isAnyUpdate = true;
    MY_LOG2("%s I Image Buffers Released", toTitleMsg().c_str());
  }
  // O Meta
  if (updateNodeStatus(nodeId, pNodeStatus->mOSetMeta, false, bufferStatus)) {
    isAnyUpdate = true;
    rNodeStatusUpdated.set(
        IPipelineFrameListener::eMSG_ALL_OUT_META_BUFFERS_RELEASED);
    MY_LOG2("%s O Meta Buffers Released", toTitleMsg().c_str());
  }
  // I Meta
  if (updateNodeStatus(nodeId, pNodeStatus->mISetMeta, false, bufferStatus)) {
    isAnyUpdate = true;
    MY_LOG2("%s I Meta Buffers Released", toTitleMsg().c_str());
  }

  //
  // Is it a new node with all buffers released?
  if (isAnyUpdate && pNodeStatus->mOSetImage.empty() &&
      pNodeStatus->mISetImage.empty() && pNodeStatus->mOSetMeta.empty() &&
      pNodeStatus->mISetMeta.empty()) {
    rNodeStatusMap.mInFlightNodeCount--;
  }
  //
  return isAnyUpdate;
  }

bool MAIN_CLASS_NAME::updateNodeStatus(NodeId_T const nodeId,
                      IOSet& rIOSet,
                      bool bufStatusCheck,
                      uint32_t& bufferStatus) {
  if (rIOSet.mNotified) {
    return false;
  }
  //
  IOSet::iterator it = rIOSet.begin();
  for (; it != rIOSet.end();) {
    if ((*it) == NULL) {
      MY_LOGW("(*it) is NULL! rIOSet.size:%zu", rIOSet.size());
      ++it;
      continue;
    }
    //
    std::shared_ptr<IMyMap::IItem> pMapItem = (*it)->mMapItem;
    auto pUsersManager = pMapItem->getUsersManager();
    MY_LOGF_IF(pUsersManager == nullptr, "Bad pUsersManager");
    //
    if (!pUsersManager->isActive()) {
      /**
       * Remove if it's not active.
       * We can remove this item from this user since an inactive item
       * must be associated with no users.
       *
       * It happens if this item has been reset before (since all users have
       * released it).
       */
      it = rIOSet.erase(it);
      continue;
    }
    //
    MY_LOG1(
        "haveAllProducerUsersReleased:%d "
        "haveAllProducerUsersReleasedOrPreReleased:%d",
        (pUsersManager->haveAllProducerUsersReleased()),
        (pUsersManager->haveAllProducerUsersReleasedOrPreReleased()));
    bool needHandleProducersReleased =
        (0 == pUsersManager->haveAllProducerUsersReleased()) ||
        (0 == pUsersManager->haveAllProducerUsersReleasedOrPreReleased());
    if (needHandleProducersReleased) {
      pMapItem->handleProducersReleased();
    }
    //
    //  Check to see if this user "nodeId" has released.
    uint32_t const status =
      pMapItem->getUsersManager() != nullptr ?
      pMapItem->getUsersManager()->getUserStatus(nodeId) :
      0;
    MY_LOG1("nodeId:%s status:%x", toHexString(nodeId).c_str(), status);
    if ((status & IUsersManager::UserStatus::RELEASE) ||
        (status & IUsersManager::UserStatus::PRE_RELEASE)) {
      //
      it = rIOSet.erase(it);  // remove if released
      //
      if ((0 == pUsersManager->haveAllUsersReleased()) ||
          (0 == pUsersManager->haveAllUsersReleasedOrPreReleased())) {
        if (bufStatusCheck) {
          auto pStreamInfo = pMapItem->getStreamInfo();
          if (pStreamInfo == nullptr) {
            MY_LOGE("Bad pStreamInfo");
          } else {
            if (pMapItem->hasBufferStatus(STREAM_BUFFER_STATUS::ERROR)) {
              MY_LOGI(
                  "pMapItem buffer status error, "
                  "streamId:%s bufStatusCheck=%d "
                  "bufferstatus=%d",
                  toHexString(pStreamInfo->getStreamId()).c_str(),
                  bufStatusCheck, bufferStatus);
              bufferStatus = STREAM_BUFFER_STATUS::ERROR;
            }
            MY_LOG1(
                "pMapItem will be released, "
                "streamId:%s bufStatusCheck=%d "
                "bufferstatus=%d",
                toHexString(pStreamInfo->getStreamId()).c_str(),
                bufStatusCheck, bufferStatus);
          }
        }
        pMapItem->handleAllUsersReleased();
      }
    } else {
      ++it;
      continue;
    }
  }
  //
  if (rIOSet.empty()) {
    rIOSet.mNotified = true;
    return true;
  }
  //
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
void MAIN_CLASS_NAME::handleReleasedBuffers(
    UserId_T userId,
    std::shared_ptr<IPipelineCallback> pUserCallback,
    bool isRealTime) {
  auto toTitle = [this, nodeId = userId]() {
    return toTitleMsg(ToTitleMsg{.pFrame = this, .nodeId = nodeId});
  };

  AppImageSetT aAppImageSet;
  AppStreamIdSetT aAppImageStreamIdSet;
  HalImageSetT aHalImageSet;  // note: all users released
  HalImageSetT aHalImageSetO;  // note: producers released
  HalMetaSetT aHalMetaSet;
  HalMetaSetT aHalPrivateMetaSetO;
  AppMetaSetT aAppMetaSetO;
  AppMetaSetT aHalMetaSetO;  // note: use AppMetaSetT in purpose.
  ssize_t aAppMetaNumO;
  ssize_t aHalMetaNumO;
  ssize_t aHalPrivateMetaNumO;
  AppMetaMapT aAppMetaSetOByNodeId;
  AppMetaMapT aHalMetaSetOByNodeId;
  NodeSet rootNodeSet;
  if (mpPipelineDAG != nullptr) {
    rootNodeSet = mpPipelineDAG->getRootNodeSet();
  }
  {
    std::unique_lock<std::mutex> _l(mpReleasedCollector->mLock);
    //
    aAppImageSet.swap(mpReleasedCollector->mAppImageSet_AllUsersReleased);
    aAppImageStreamIdSet.swap(
      mpReleasedCollector->mAppImageStreamIdSet_AllUsersReleased);
    aHalImageSet.splice(aHalImageSet.end(),
                        mpReleasedCollector->mHalImageSet_AllUsersReleased);
    mpReleasedCollector->mHalImageSet_AllUsersReleased.clear();
    //
    aHalImageSetO.splice(aHalImageSetO.end(),
                         mpReleasedCollector->mHalImageSetO_ProducersReleased);
    mpReleasedCollector->mHalImageSetO_ProducersReleased.clear();
    //
    aHalMetaSet = mpReleasedCollector->mHalMetaSet_AllUsersReleased;
    mpReleasedCollector->mHalMetaSet_AllUsersReleased.clear();
    //
    aAppMetaSetO = mpReleasedCollector->mAppMetaSetO_ProducersReleased;
    mpReleasedCollector->mAppMetaSetO_ProducersReleased.clear();
    aAppMetaNumO = mpReleasedCollector->mAppMetaNumO_ProducersInFlight;
    //
    aHalMetaSetO = mpReleasedCollector->mHalMetaSetO_ProducersReleased;
    mpReleasedCollector->mHalMetaSetO_ProducersReleased.clear();
    aHalMetaNumO = mpReleasedCollector->mHalMetaNumO_ProducersInFlight;
    //
    aHalPrivateMetaSetO =
      mpReleasedCollector->mHalPrivateMetaSetO_ProducersReleased;
    mpReleasedCollector->mHalPrivateMetaSetO_ProducersReleased.clear();
    aHalPrivateMetaNumO =
      mpReleasedCollector->mHalPrivateMetaNumO_ProducersInFlight;
  }
  //
  //  Callback to App.
  {
    if (pUserCallback == nullptr) {
      MY_LOGW("%s Cannot promote pUserCallback", toTitle().c_str());
    } else {
      if (!mIsFrameStarted && !mTimestamps.empty() &&
          (mActivePhysicalID >= 0 || mIsReprocessFrame == true) &&
          !mIsFrameStarted.exchange(true) /*false->true*/) {
        pUserCallback->onPipelineFrameStarted(
            IPipelineCallback::PipelineFrameStarted{
                .frame = shared_from_this(),
            });
      }

      if (!aAppImageSet.empty()) {
        pUserCallback->onImageBufferReleased(
            IPipelineCallback::ImageBufferReleased{
                .groupFrameType = getGroupFrameType(),
                .buffers = std::move(aAppImageSet),
                .frame = shared_from_this(),
            });
      }

      if (!aAppImageStreamIdSet.empty()) {
        pUserCallback->onNotifyReleased(
            IPipelineCallback::NotifyReleased{
                .groupFrameType = getGroupFrameType(),
                .streamIDs = std::move(aAppImageStreamIdSet),
                .frame = shared_from_this(),
            });
      }
      MY_LOG1("%s OAppMeta#(left:%zd this:%zu)", toTitle().c_str(),
              aAppMetaNumO, aAppMetaSetO.size());
      if (!aAppMetaSetO.empty() || !aHalMetaSetO.empty()) {
        IPipelineCallback::Result result{
            .requestNo = getRequestNo(),
            .frameNo = getFrameNo(),
            .userId = userId,
            .groupFrameType = getGroupFrameType(),
            .hasLastAppOutMeta = (aAppMetaNumO <= 0),
            .vAppOutMeta = aAppMetaSetO,
            .hasLastHalOutMeta = (aHalMetaNumO <= 0),
            .vHalOutMeta = aHalMetaSetO,
            .bisRealTime = isRealTime,
            .frame = shared_from_this(),
        };
        pUserCallback->onResult(std::move(result));
      }
    }

    // aAppMetaSetO.clear();
    // aHalMetaSetO.clear();
  }

  handleReturnResult(ReturnResult{
      .pHalResultProcessor = mHalResultProcessor,
      .requestNo = getRequestNo(),
      .frameNo = getFrameNo(),
      .sensorTimestamp =
          [ts = getTimestamps()]() { return ts.empty() ? 0 : ts[0].sensor; }(),
      .isFrameDestroyed = false,
      .pHalImageSet = &aHalImageSet,
      .pHalImageSetO = &aHalImageSetO,
      .pHalMetaSet = &aHalMetaSetO,
      .pAppMetaSet = &aAppMetaSetO,
      .pHalPrivateMetaSet = &aHalPrivateMetaSetO,
  });
}

/******************************************************************************
 *
 ******************************************************************************/
void MAIN_CLASS_NAME::applyRelease(UserId_T userId, bool isRealTime) {
  auto toTitle = [this, nodeId = userId]() {
    return toTitleMsg(ToTitleMsg{.pFrame = this, .nodeId = nodeId});
  };

  NodeId_T const nodeId = userId;
  std::shared_ptr<IPipelineCallback> pUserCallback;
  std::list<MyListener> listeners;
  std::bitset<8> nodeStatusUpdated;
  NodeSet rootNodeSet;
  if (mpPipelineDAG != nullptr) {
    rootNodeSet = mpPipelineDAG->getRootNodeSet();
  }
  uint32_t bufferStatus = 0;
  //
  {
    std::unique_lock<std::mutex> _l(mApplyReleaseLock);
    MY_LOG1("%s +", toTitle().c_str());
    //
    {
      std::unique_lock<std::mutex> _lLock(mCtrlLock);
      std::unique_lock<std::timed_mutex> _lMapLock(mItemMapLock);
      //
      //  Update
      bool isAnyUpdate = updaterRun(nodeId, mNodeStatusMap, nodeStatusUpdated,
                                    bufferStatus);
      mNodeStatusMap.mBufferStatus |= bufferStatus;
      //
      // Is the entire frame released?
      if (isAnyUpdate && 0 == mNodeStatusMap.mInFlightNodeCount) {
        nodeStatusUpdated.set(IPipelineFrameListener::eMSG_FRAME_RELEASED);
        //
        LogTool::get()->getCurrentLogTime(&mTimestampFrameDone);
        //
        MY_LOG1("%s Done - %s", toTitle().c_str(),
                getFrameLifetimeLog(mTimestampFrameCreated, mTimestampFrameDone)
                    .c_str());
        // [Bg service] send to PreRleaseRequestMgr to
        // notify this request is end to AP.
        // check frame has jpegNode
        auto jpeg_iter = mNodeStatusMap.find(eNODEID_JpegNode);
        if (jpeg_iter != mNodeStatusMap.end()) {
          IPreReleaseRequestMgr::getInstance()->notifyCaptureCompleted(
              shared_from_this(), mNodeStatusMap.mBufferStatus);
        }
      }
      //
      if (nodeStatusUpdated.any()) {
        listeners = mListeners;
      }
      //
      pUserCallback = mUserCallback.lock();
    }
    //
    //
    handleReleasedBuffers(userId, pUserCallback, isRealTime);
  }
  //
  //  Callback to listeners if needed.
  if (nodeStatusUpdated.any()) {
    CamProfile profile(__FUNCTION__, "IPipelineBufferSetFrameControl");
    //
    auto it = listeners.begin();
    for (; it != listeners.end(); ++it) {
      std::shared_ptr<MyListener::IListener> p = it->mpListener.lock();
      if (p == 0) {
        continue;
      }
      //
      if (nodeStatusUpdated.test(
              IPipelineFrameListener::eMSG_ALL_OUT_META_BUFFERS_RELEASED)) {
        MY_LOG2("%s O Meta Buffers Released", toTitle().c_str());
        p->onPipelineFrame(
            getFrameNo(), nodeId,
            IPipelineFrameListener::eMSG_ALL_OUT_META_BUFFERS_RELEASED,
            it->mpCookie);
      }
      //
      if (nodeStatusUpdated.test(
              IPipelineFrameListener::eMSG_ALL_OUT_IMAGE_BUFFERS_RELEASED)) {
        MY_LOG2("%s O Image Buffers Released", toTitle().c_str());
        p->onPipelineFrame(
            getFrameNo(), nodeId,
            IPipelineFrameListener::eMSG_ALL_OUT_IMAGE_BUFFERS_RELEASED,
            it->mpCookie);
      }
      //
      if (nodeStatusUpdated.test(IPipelineFrameListener::eMSG_FRAME_RELEASED)) {
        MY_LOG2("%s Frame Done", toTitle().c_str());
        MY_LOG2(
            "Remove this from listener "
            "while pipeline frame destroyed");
      }
    }
    //
    profile.print_overtime(3, "notify listeners (nodeStatusUpdated:%#lx)",
                           nodeStatusUpdated.to_ulong());
  }
  //
  MY_LOG1("%s -", toTitle().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void MAIN_CLASS_NAME::applyPreRelease(UserId_T userId) {
  auto toTitle = [this, nodeId = userId]() {
    return toTitleMsg(ToTitleMsg{.pFrame = this, .nodeId = nodeId});
  };

  NodeId_T const nodeId = userId;
  std::shared_ptr<IPipelineCallback> pUserCallback;
  std::list<MyListener> listeners;
  std::bitset<8> nodeStatusUpdated;
  uint32_t bufferStatus = 0;
  MY_LOGD("%s +", toTitle().c_str());
  {
    std::unique_lock<std::mutex> _lLock(mCtrlLock);
    std::unique_lock<std::timed_mutex> _lMapLock(mItemMapLock);
    //
    //  Update
    bool isAnyUpdate = updaterRun(nodeId, mNodeStatusMap, nodeStatusUpdated,
                                  bufferStatus);
    MY_LOGD("isAnyUpdate:%d mInFlightNodeCount:%zu", isAnyUpdate,
            mNodeStatusMap.mInFlightNodeCount);

    if (isAnyUpdate && 0 == mNodeStatusMap.mInFlightNodeCount) {
      nodeStatusUpdated.set(IPipelineFrameListener::eMSG_FRAME_RELEASED);
      //
      LogTool::get()->getCurrentLogTime(&mTimestampFrameDone);
      //
      MY_LOG1("%s Done - %s", toTitle().c_str(),
              getFrameLifetimeLog(mTimestampFrameCreated, mTimestampFrameDone)
                  .c_str());
    }

    //
    if (nodeStatusUpdated.any()) {
      listeners = mListeners;
    }
    //
    pUserCallback = mUserCallback.lock();
  }

  AppImageSetT aAppImageSet;
  HalImageSetT aHalImageSet;
  HalMetaSetT aHalMetaSet;
  HalMetaSetT aHalPrivateMetaSetO;
  AppMetaSetT aAppMetaSetO;
  AppMetaSetT aHalMetaSetO;  // note: use AppMetaSetT in purpose.
  ssize_t aAppMetaNumO;
  ssize_t aHalMetaNumO;
  ssize_t aHalPrivateMetaNumO;
  AppMetaMapT aAppMetaSetOByNodeId;
  AppMetaMapT aHalMetaSetOByNodeId;
  {
    std::unique_lock<std::mutex> _l(mpReleasedCollector->mLock);
    //
    aAppImageSet.swap(mpReleasedCollector->mAppImageSet_AllUsersReleased);
    aHalImageSet.splice(aHalImageSet.end(),
                        mpReleasedCollector->mHalImageSet_AllUsersReleased);
    mpReleasedCollector->mHalImageSet_AllUsersReleased.clear();
    //
    aHalMetaSet = mpReleasedCollector->mHalMetaSet_AllUsersReleased;
    mpReleasedCollector->mHalMetaSet_AllUsersReleased.clear();
    //
    aAppMetaSetO = mpReleasedCollector->mAppMetaSetO_ProducersReleased;
    mpReleasedCollector->mAppMetaSetO_ProducersReleased.clear();
    aAppMetaNumO = mpReleasedCollector->mAppMetaNumO_ProducersInFlight;
    //
    aHalMetaSetO = mpReleasedCollector->mHalMetaSetO_ProducersReleased;
    mpReleasedCollector->mHalMetaSetO_ProducersReleased.clear();
    aHalMetaNumO = mpReleasedCollector->mHalMetaNumO_ProducersInFlight;
    //
    aHalPrivateMetaSetO =
      mpReleasedCollector->mHalPrivateMetaSetO_ProducersReleased;
    mpReleasedCollector->mHalPrivateMetaSetO_ProducersReleased.clear();
    aHalPrivateMetaNumO =
      mpReleasedCollector->mHalPrivateMetaNumO_ProducersInFlight;
  }
  //  Callback to App.
  {
    if (pUserCallback == nullptr) {
      MY_LOGW("%s Cannot promote pUserCallback", toTitle().c_str());
    } else {
      if (!mIsFrameStarted && !mTimestamps.empty() &&
          (mActivePhysicalID >= 0 || mIsReprocessFrame == true) &&
          !mIsFrameStarted.exchange(true) /*false->true*/) {
        pUserCallback->onPipelineFrameStarted(
            IPipelineCallback::PipelineFrameStarted{
                .frame = shared_from_this(),
            });
      }

      if (!aAppImageSet.empty()) {
        pUserCallback->onImageBufferReleased(
            IPipelineCallback::ImageBufferReleased{
                .groupFrameType = getGroupFrameType(),
                .buffers = std::move(aAppImageSet),
                .frame = shared_from_this(),
            });
      }
      MY_LOG1("%s OAppMeta#(left:%zd this:%zu)", toTitle().c_str(),
              aAppMetaNumO, aAppMetaSetO.size());
      IPipelineCallback::Result result{
          .requestNo = getRequestNo(),
          .frameNo = getFrameNo(),
          .userId = userId,
          .groupFrameType = getGroupFrameType(),
          .hasLastAppOutMeta = (aAppMetaNumO <= 0),
          .vAppOutMeta = aAppMetaSetO,
          .hasLastHalOutMeta = (aHalMetaNumO <= 0),
          .vHalOutMeta = aHalMetaSetO,
          .bisRealTime = false,
          .frame = shared_from_this(),
      };
      pUserCallback->onResult(std::move(result));
    }
    aAppMetaSetO.clear();
    aHalMetaSetO.clear();
    aHalPrivateMetaSetO.clear();
  }
  //  Callback to listeners if needed.
  if (nodeStatusUpdated.any()) {
    CamProfile profile(__FUNCTION__, "IPipelineBufferSetFrameControl");
    //
    auto it = listeners.begin();
    for (; it != listeners.end(); ++it) {
      std::shared_ptr<MyListener::IListener> p = it->mpListener.lock();
      if (p == 0) {
        continue;
      }
      //
      if (nodeStatusUpdated.test(
              IPipelineFrameListener::eMSG_ALL_OUT_META_BUFFERS_RELEASED)) {
        MY_LOG1("%s O Meta Buffers Released", toTitle().c_str());
        p->onPipelineFrame(
            getFrameNo(), nodeId,
            IPipelineFrameListener::eMSG_ALL_OUT_META_BUFFERS_RELEASED,
            it->mpCookie);
      }
      //
      if (nodeStatusUpdated.test(
              IPipelineFrameListener::eMSG_ALL_OUT_IMAGE_BUFFERS_RELEASED)) {
        MY_LOG1("%s O Image Buffers Released", toTitle().c_str());
        p->onPipelineFrame(
            getFrameNo(), nodeId,
            IPipelineFrameListener::eMSG_ALL_OUT_IMAGE_BUFFERS_RELEASED,
            it->mpCookie);
      }
      //
      if (nodeStatusUpdated.test(IPipelineFrameListener::eMSG_FRAME_RELEASED)) {
        MY_LOG1("%s Frame Done", toTitle().c_str());
        p->onPipelineFrame(getFrameNo(),
                           IPipelineFrameListener::eMSG_FRAME_RELEASED,
                           it->mpCookie);
      }
    }
    //
    profile.print_overtime(3, "notify listeners (nodeStatusUpdated:%#lx)",
                           nodeStatusUpdated.to_ulong());
  }
  //
  MY_LOGD("%s -", toTitle().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::updateDispatch(NodeId_T from, NodeId_T to) -> void {
  std::lock_guard<std::mutex> _l(mDispatchInfoLock);
  mDispatchInfo.emplace(to, from);
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::getCountOfNodesDispatchedTo(NodeId_T id) const -> size_t {
  std::lock_guard<std::mutex> _l(mDispatchInfoLock);
  return mDispatchInfo.count(id);  // return from
}

/******************************************************************************
 *
 ******************************************************************************/
void MAIN_CLASS_NAME::logDebugInfo(std::string&& str) {
  DebugLog x;
  x.str = std::move(str);
  LogTool::get()->getCurrentLogTime(&x.timestamp);

  std::unique_lock<std::mutex> _l(mDebugLogListRWLock);
  mDebugLogList.push_back(std::move(x));
}

/******************************************************************************
 *
 ******************************************************************************/
auto MAIN_CLASS_NAME::dumpState(IPrinter* printer,
                                const std::vector<std::string>& options
                                    __unused) const -> void {
  auto pLogTool = LogTool::get();
  {
    /**
     *  frame:2208(r2446) 08-03 05:49:16.659 -> 08-03 05:49:16.700 (33ms)
     * reprocess
     */

    std::ostringstream oss;

    oss << "frame:" << mFrameNo;
    oss << "(r" << mRequestNo << ") ";

    if (pLogTool) {
      oss << pLogTool->convertToFormattedLogTime(&mTimestampFrameCreated);

      if (mCtrlLock.try_lock() == true) {
        if (0 != mTimestampFrameDone.tv_sec ||
            0 != mTimestampFrameDone.tv_nsec) {
          oss << " -> ";
          oss << pLogTool->convertToFormattedLogTime(&mTimestampFrameDone);
          oss << " (";
          oss << getDurationInUS(mTimestampFrameCreated, mTimestampFrameDone);
          oss << "us)";
        }
        mCtrlLock.unlock();
      }
    }

    {
      std::unique_lock<std::mutex> _l(mTimestampsLock);
      if (!mTimestamps.empty()) {
        oss << " ";
        for (auto const& ts : mTimestamps) {
          oss << "<" << ts.first << ">" << toString(ts.second);
        }
      }
    }

    if (mIsReprocessFrame) {
      oss << " reprocess";
    }

    oss << " ";
    oss << toString(mGroupFrameType);

    if (mIsAborted.load()) {
      oss << " aborted";
    }

    if (isUnexpectedToAbort()) {
      oss << " unexpected-to-abort";
    }

    if (mUserData) {
      oss << mUserData.get();
    }

    printer->printLine(oss.str().c_str());
  }
  const std::string prefix{"    "};
  // PrefixPrinter prefixPrinter(printer, prefix.c_str());
  auto& prefixPrinter(printer);
  {
    /**
     * .root={ 0x1 } .edges={ 0x1->0x4 0x1->0x5 0x4->0x13 0x5->0x6 }
     */
    std::string os;

    auto pPipelineDAG = mpPipelineDAG;
    {
      auto roots = pPipelineDAG->getRootNodeSet();
      os += ".root={ ";
      for (auto const& v : roots) {
        os += toHexString(v) + " ";
      }
      os += "}";
    }
    {
      auto edges = pPipelineDAG->getEdges();
      os += " .edges={ ";
      for (auto const& v : edges) {
        os += toHexString(v.src) + "->" + toHexString(v.dst) + " ";
      }
      os += "}";
    }

    prefixPrinter->printLine(os.c_str());
  }
  {
    /**
     * .iomap=
     *   <nodeId 0x1>= { ( -> 0xc0000001 0xc0000002 0xc0000003 0xc0000004
     * 0xc0000011 ) } { ( 0x80000000 0xc0000013 -> 0xc0000016 0xc000001d ) }
     *   <nodeId 0x15>= { ( 0xc0000002 0xc0000003 0xc0000004 -> 0 ) } { (
     * 0x80000000 0xc0000016 0xc000001d -> 0xc0000019 0xc0000020 ) } <nodeId
     * 0x16>= { ( 0xc0000011 -> ) } { ( 0x80000000 0xc0000016 -> 0xc0000022 ) }
     */
    prefixPrinter->printLine(".iomap=");
    for (auto const& n : mNodeIOMaps) {
      auto nodeId = n.first;
      auto const& iomaps = n.second;
      std::ostringstream oss;
      oss << "  <nodeId 0x" << std::setbase(16) << nodeId << ">=" << ' '
          << toString(iomaps.image) << ' ' << toString(iomaps.meta);
      prefixPrinter->printLine(oss.str().c_str());
    }
  }
  {
    /**
     * { 09-04 13:30:19.190 (X) -> 0x1 }
     * { 09-04 13:30:19.192 0x1 -> 0x4 }
     * { 09-04 13:30:19.201 0x1 -> 0x5 }
     * { 09-04 13:30:19.252 0x5 -> 0x6 }
     * { 09-04 13:30:19.260 0x6 -> (X) }
     */
    std::unique_lock<std::mutex> _l(mDebugLogListRWLock);
    for (auto&& v : mDebugLogList) {
      std::string os;
      os += "{ ";
      if (pLogTool) {
        os += pLogTool->convertToFormattedLogTime(&v.timestamp);
        os += " ";
      }
      os += v.str;
      os += " }";
      prefixPrinter->printLine(os.c_str());
    }
  }

  if (mItemMapLock.try_lock_for(std::chrono::milliseconds(100)) == true) {
    auto printMap = [](IPrinter* printer, auto const& map) {
      for (auto& iter : map.mMap) {
        auto const& pItem = iter.second;
        if (pItem != nullptr) {
          std::ostringstream oss;
          oss << "<buf-bit-status>: " << std::setbase(16) << std::showbase
              << pItem->mBitStatus;
          printer->printLine(oss.str().c_str());
          if (pItem->mBuffer != nullptr) {
            pItem->mBuffer->dumpState(printer, {});
          } else if (pItem->getUsersManager() != nullptr) {
            pItem->getUsersManager()->dumpState(printer);
          }
        }
      }
    };

    printMap(prefixPrinter, *mpItemMap_AppMeta);
    printMap(prefixPrinter, *mpItemMap_HalMeta);
    printMap(prefixPrinter, *mpItemMap_HalPrivateMeta);
    printMap(prefixPrinter, *mpItemMap_AppImage);
    printMap(prefixPrinter, *mpItemMap_HalImage);

    mItemMapLock.unlock();
  }
}

};  // namespace NSPipelineBufferSetFrameControlImp
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
