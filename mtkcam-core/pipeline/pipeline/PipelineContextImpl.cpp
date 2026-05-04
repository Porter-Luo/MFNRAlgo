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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#define LOG_TAG "MtkCam/ppl_context"
//
#include "pipeline/pipeline/PipelineContextImpl.h"
//
#include <errno.h>
//
#include <chrono>
#include <functional>
#include <iomanip>
#include <list>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>
//
#include "mtkcam-interfaces/pipeline/hwnode/NodeId.h"
#include "mtkcam-interfaces/pipeline/stream/StreamId.h"
#include "mtkcam-interfaces/pipeline/utils/stream/Factory.h"
#include "Dispatcher.h"
#include "InitFrameHandler.h"
#include "MyUtils.h"
#include "PipelineBufferSetFrameControlImp.h"
#include "PipelineContextBuilderImpl.h"

#define ULOG_MOD NSCam::Utils::ULog::MOD_PIPELINE_CONTEXT
CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);

namespace ULog = NSCam::Utils::ULog;
using ULogPrinter = ULog::ULogPrinter;
using DetailsType = ULog::DetailsType;

using NSCam::v3::Utils::MakeHalMetaStreamBuffer;
using NSCam::v3::Utils::makeHalMetaStreamBuffer;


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


#if 1
#define FUNC_START     MY_LOGD("+")
#define FUNC_END       MY_LOGD("-")
#else
#define FUNC_START
#define FUNC_END
#endif


namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
*
******************************************************************************/
static inline void print(IPrinter* printer, const StreamConfig& o) {
    auto _toString = [](auto const& o) {
        std::string os("");

        os += toString(static_cast<StreamAttribute>(o.type));
        if ( o.pInfo != nullptr ) {
            os += o.pInfo->toString();
        }

        return os;
    };


    printer->printLine("<image streams>");
    for (auto const& v : o.imageMap) {
        printer->printFormatLine("    %s", _toString(v.second).c_str());
    }
    printer->printLine("<meta streams>");
    for (auto const& v : o.metaMap) {
        printer->printFormatLine("    %s", _toString(v.second).c_str());
    }
}


/******************************************************************************
 *
 ******************************************************************************/
static inline void dump(const StreamConfig& o) {
    ULogPrinter logPrinter(ULOG_MOD, LOG_TAG,
                    DetailsType::DETAILS_INFO, "[dump] ");
    print(&logPrinter, o);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
cast(IPipelineContext* pContext) -> std::shared_ptr<PipelineContextImpl> {
    if ( pContext == nullptr ) {
        MY_LOGE("pContext == nullptr");
        return nullptr;
    }

    if ( magicName() != pContext->getNativeName() ) {
        MY_LOGE("the given native name:\"%s\" != magic name:\"%s\"",
            pContext->getNativeName().c_str(), magicName().c_str());
        return nullptr;
    }

    auto pNativeHandle = pContext->getNativeHandle();
    MY_LOGF_IF(pNativeHandle == nullptr, "Bad getNativeHandle");

    return reinterpret_cast<PipelineContextImpl*>(pNativeHandle)
            ->shared_from_this();
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
make(const std::string& name) -> std::shared_ptr<PipelineContextImpl> {
    auto raw_ptr = new PipelineContextImpl(name);
    MY_LOGF_IF(raw_ptr == nullptr, "new operator failed");

    std::shared_ptr<PipelineContextImpl> pContext(raw_ptr, [](auto p){
        if (p != nullptr) {
            p->onLastStrongRef(nullptr);
        }
        delete p;
    });

    return pContext;
}


/******************************************************************************
 *
 ******************************************************************************/
PipelineContextImpl::
PipelineContextImpl(const std::string& name)
    : PipelineContext(name)
    //
    , mTraceLevel(NSCam::Utils::Properties::property_get_int32(
          "vendor.systrace.camera.PipelineContext",
          0))
    , mBGModeProp(NSCam::Utils::Properties::property_get_int32(
          "persist.vendor.camera.bgservice.mode",
          0))
    , mConfigNodeActor(std::make_shared<NodeActorMapT>())
    , mNodeConfig(std::make_shared<ContextNodeMapT>())
    , mpPipelineConfig(std::make_shared<PipelineConfig>()) {
    MY_LOGI("<%s> (%p)", name.c_str(), this);
    MY_LOGF_IF(!mConfigNodeActor, "Bad mConfigNodeActor");
    MY_LOGF_IF(mNodeConfig == nullptr, "Bad mNodeConfig");
}


/******************************************************************************
 *
 ******************************************************************************/
void
PipelineContextImpl::
onLastStrongRef(const void* id) {
    waitUntilInitFrameDrainedAndDestroyInitFrameHandler();
    //
    MY_LOGD("wait drained before destroy +");
    waitUntilDrained();
    MY_LOGD("wait drained before destroy -");
    //
    mpPipelineDAG = nullptr;
    mpDispatcher_Default = nullptr;
    mpInFlightRequest = nullptr;
    //
    mpPipelineConfig = nullptr;
    mConfigNodeActor = nullptr;
    mNodeConfig = nullptr;

    PipelineContext::onLastStrongRef(id);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
waitUntilConfigDone(const char* szCallName) -> int {
    int err = 0;

    if ( !mAsyncConfigFutures.empty() ) {
        MY_LOGI("%s: wait for pipeline config done", szCallName);
        std::unique_lock<std::mutex> _l(mAsyncConfigLock);
        if ( !mAsyncConfigFutures.empty() ) {
            for (auto& f : mAsyncConfigFutures) {
                int result = f.get();
                if ( 0 != result ) {
                    MY_LOGE("fail to configure - err:%d", err);
                    err = result;
                }
            }
            mAsyncConfigFutures.clear();
        }
        MY_LOGI("%s: pipeline config done - err:%d", szCallName, err);
    }

    return err;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
updateNodeConfig(NodeBuilderImpl const* pBuilder) -> int {
    std::unique_lock<std::shared_timed_mutex> _l(mRWLock);
    //
    auto const& pNode = pBuilder->mContextNode;
    //
    // update to NodeConfig
    NodeId_T const nodeId = pNode->getNodeId();
    mConfigNodeActor->emplace(nodeId, pNode->getNodeActor());
    mNodeConfig->emplace(nodeId, pNode);
    //
    auto setupImageUsage = [&](auto const& streams, auto defaultUsage){
        for (auto streamId : streams) {
            auto it = pBuilder->mOverrideUsages.find(streamId);
            if (it != pBuilder->mOverrideUsages.end()) {
                defaultUsage = it->second;
            }

            auto pContextNode = queryContextNode_unsafe(nodeId);
            MY_LOGF_IF(pContextNode == nullptr,
                "cannot find nodeId:%#" PRIxPTR "", nodeId);
            pContextNode->setImageUsage(streamId, defaultUsage);
        }
    };
    setupImageUsage(
      pBuilder->mContextNode->getIImageStreams(),
      // default input image stream usage if upper layer doesn't specify it.
      (mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_SW_READ_OFTEN));
    setupImageUsage(
      pBuilder->mContextNode->getOImageStreams(),
      // default output image stream usage if upper layer doesn't specify it.
      (mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_SW_READ_OFTEN |
       mcam::eBUFFER_USAGE_HW_CAMERA_WRITE |
       mcam::eBUFFER_USAGE_SW_WRITE_OFTEN));
    //
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
updateStreamConfig(PipelineContextBuilderImpl const* pBuilder) -> int {
    if ( pBuilder == nullptr ) {
        return -EINVAL;
    }

    // set and config FBM
    if (pBuilder->mFrameBufferManager) {
        mFrameBufferManager = pBuilder->mFrameBufferManager;
        mFrameBufferManager->beginConfigure();

        IFrameBufferManager::ConfigureStreams temp;
        temp.configPoolSharedStreams = pBuilder->mPoolSharedStreams;
        for (auto const& item : pBuilder->mImageStreams) {
            temp.configImageStreams.push_back(
                IFrameBufferManager::AddImageStream{
                    .pStreamInfo = item.pStreamInfo,
                    .attribute = static_cast<StreamAttribute>(item.attribute),
                    .pProvider = item.pProvider,
                });
        }
        for (auto const& item : pBuilder->mMetaStreams) {
            temp.configMetaStreams.push_back(
                IFrameBufferManager::AddMetaStream{
                    .pStreamInfo = item.pStreamInfo,
                    .attribute = static_cast<StreamAttribute>(item.attribute),
                });
        }

        int err = mFrameBufferManager->configureStreams(temp);
        if (err != 0) {
            MY_LOGE("Failed on IFrameBufferManager::configureStreams()");
            return err;
        }
    }


    {
        std::unique_lock<std::shared_timed_mutex> _l(mRWLock);

        for (auto const& item : pBuilder->mImageStreams) {
            using T = StreamConfig::ImageMapItemT;
            mStreamConfig.imageMap.emplace(
                item.pStreamInfo->getStreamId(),
                T{.pInfo = item.pStreamInfo, .type = item.attribute});
        }

        for (auto const& item : pBuilder->mMetaStreams) {
            using T = StreamConfig::MetaMapItemT;
            mStreamConfig.metaMap.emplace(
                item.pStreamInfo->getStreamId(),
                T{.pInfo = item.pStreamInfo, .type = item.attribute});
        }
    }


    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
updateTopologyConfig(TopologyBuilderImpl const* pBuilder) -> int {
    std::unique_lock<std::shared_timed_mutex> _l(mRWLock);
    //
    NodeSet const& rootNodes = pBuilder->mRootNodes;
    NodeEdgeSet const& edges = pBuilder->mNodeEdges;
    //
    MY_LOGD("[%s] #roots:%zu #edges:%zu",
            getName().c_str(), rootNodes.size(), edges.size());
    //
    // check if nodes exist
    for (auto const& edge : edges) {
        if ( queryContextNode_unsafe(edge.src) == nullptr ) {
            MY_LOGE("cannot find src node %#" PRIxPTR " from config", edge.src);
            return -ENOENT;
        }
        if ( queryContextNode_unsafe(edge.dst) == nullptr ) {
            MY_LOGE("cannot find dst node %#" PRIxPTR " from config", edge.dst);
            return -ENOENT;
        }
    }
    // update to context
    mpPipelineConfig->setRootNode(rootNodes);
    mpPipelineConfig->setNodeEdges(edges);
    //
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
buildFrame(std::vector<FrameBuilderImpl*>const& builders)
  -> std::vector<std::shared_ptr<IPipelineFrame>> {
    std::vector<std::shared_ptr<IPipelineFrame>> out;
    out.reserve(builders.size());

    std::lock_guard<std::mutex> _l(mBuildFrameLock);

    for (auto& builder : builders) {
        auto pFrame = constructRequest(builder);
        if ( pFrame == nullptr ) {
            MY_LOGE("Failed to build %zu frames", builders.size());
            out.clear();
            break;
        }
        out.push_back(pFrame);
    }
    return out;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
buildFrame(FrameBuilderImpl* builder)
  -> std::shared_ptr<IPipelineFrame> {
    std::lock_guard<std::mutex> _l(mBuildFrameLock);

    return constructRequest(builder);
}


/******************************************************************************
 *
 ******************************************************************************/
namespace {
struct OverrideImageStreams {
    int logLevel;

    // To override
    ImageStreamInfoMapT const&  aStreamInfosToOverride;

    // To be overridden (Hal)
    ImageStreamInfoMapT&        rStreamInfos_HalImage;

    // To be overridden (App)
    ImageStreamInfoMapT&        rStreamInfos_AppImage;
    AppImageStreamBufferMapsT&  rStreamBuffers_AppImage;
};
bool overrideImageStreams(OverrideImageStreams&& arg) {
    auto overrideImageStreamInfo = [](auto& asIs, auto const& toBe){
            auto const& newStreamInfo = toBe;
            auto const streamId = newStreamInfo->getStreamId();
            auto it = asIs.find(streamId);
            if (it == asIs.end()) {
                return false;
            }
            it->second = newStreamInfo;  // override
            return true;
        };

    auto overrideHalImageStream =
            [=, &rStreamInfoMap = arg.rStreamInfos_HalImage]
            (auto const& newStreamInfo) {
            bool ret = overrideImageStreamInfo(rStreamInfoMap, newStreamInfo);
            return ret;
        };

    auto overrideAppImageStream =
            [=, &rStreamInfoMap = arg.rStreamInfos_AppImage,
                &rBufferMap = arg.rStreamBuffers_AppImage]
            (auto const& newStreamInfo) {
            bool ret = overrideImageStreamInfo(rStreamInfoMap, newStreamInfo);

            if ( ret ) {  // Override pBuilder->mStreamBuffers_AppImage
                auto found = rBufferMap.find(newStreamInfo->getStreamId());
                if ( found != rBufferMap.end() ) {
                    found->second.first = newStreamInfo;
                    if (found->second.second != nullptr) {
                      found->second.second->replaceStreamInfo(newStreamInfo);
                    }
                }
            }
            return ret;
        };


    auto const& aStreamInfosToOverride = arg.aStreamInfosToOverride;
    for (auto const& s : aStreamInfosToOverride) {
        auto const& newStreamInfo = s.second;
        auto const streamId = newStreamInfo->getStreamId();

        bool ret = false;
        if ( streamId >= eSTREAMID_BEGIN_OF_INTERNAL ) {
            // Should most likely be HalImage streams;
            // could still be AppImage streams.
            ret = overrideHalImageStream(newStreamInfo);
        }
        if ( !ret /* If not HalImage, then try AppImage */ ) {
            // Must be AppImage streams
            // if streamId is within [0, eSTREAMID_END_OF_APP)
            ret = overrideAppImageStream(newStreamInfo);
        }

        if ( !ret ) {
            MY_LOGE("Cannot find stream %s when trying to override it",
                newStreamInfo->getStreamName());
            return false;
        }

        MY_LOGD_IF(arg.logLevel > 0,
            "Override image stream %#" PRIx64 "(%p) due to new stream info",
            streamId, newStreamInfo.get());
    }

    return true;
}
};  // namespace


/******************************************************************************
 *
 ******************************************************************************/
using PipelineFrameT =
        NSPipelineBufferSetFrameControlImp::PipelineBufferSetFrameControlImp;

struct evaluate_buffer_users {
  using f_queryMinimalUsage =
          std::function<uint64_t(NodeId_T nodeId, StreamId_T streamId)>;

  struct Imp;
  // to evaluate the userGraph of each StreamBuffer
  struct Params {
      f_queryMinimalUsage   queryMinimalUsage;
      IPipelineDAG const*   pPipelineDAG;
      NodeIOStreamsT const* pNodeIOStreams;
      int32_t const traceLevel;
  };
  static void setupImageUsersManager(
                IUsersManager* pUsersManager,
                IImageStreamInfo const* pStreamInfo,
                Params const& rParams);
  static void setupMetaUsersManager(
                IUsersManager* pUsersManager,
                IMetaStreamInfo const* pStreamInfo,
                Params const& rParams);
};

struct update_streambuffers_to_frame {
  enum { FRAMEE_STREAMBUFFER_DEBUG_ENABLE = 0 };

  PipelineFrameT*           mpFrame = nullptr;

  std::function<void(IUsersManager* pUsersManager,
      IImageStreamInfo const* pStreamInfo)>
                            mfSetupImageUsersManager;

  std::function<void(IUsersManager* pUsersManager,
      IMetaStreamInfo const* pStreamInfo)>
                            mfSetupMetaUsersManager;

  int updateAppMetaSB(
        MetaStreamInfoMapT const& vStreamInfo,
        MetaStreamBufferMapsT const& vSBuffers) const;
  int updateHalMetaSB(
        MetaStreamInfoMapT const& vStreamInfo,
        MetaStreamBufferMapsT const& vSBuffers) const;
  int updateHalPrivateMetaSB(
        MetaStreamInfoMapT const& vStreamInfo,
        MetaStreamBufferMapsT const& vSBuffers) const;
  int updateAppImageSB(
        ImageStreamInfoMapT const& vStreamInfo,
        AppImageStreamBufferMapsT const& vSBuffers) const;
  int updateHalImageSB(
        ImageStreamInfoMapT const& vStreamInfo,
        ImageStreamBufferMapsT const& vSBuffers) const;
};


/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IPipelineFrame>
PipelineContextImpl::
constructRequest(FrameBuilderImpl* pBuilder) {
  std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
  //
  auto isRepeat = [this, &pBuilder] {
    if (!mPreNodeEdges.empty() && !mPreRootNodes.empty() &&
      mpPreReqDAG != nullptr) {
      if (mPreNodeEdges.size() != pBuilder->mNodeEdges.size()) {
        goto lEXIT;
      }
      auto pit = mPreNodeEdges.begin();
      auto it = pBuilder->mNodeEdges.begin();
      while (pit != mPreNodeEdges.end()) {
          if (pit->src != it->src || pit->dst != it->dst) {
            goto lEXIT;
          }
          pit++;
          it++;
      }
      if (mPreRootNodes == pBuilder->mRootNodes) {
              return true;
      }
    }
    lEXIT:
      mPreNodeEdges = pBuilder->mNodeEdges;
      mPreRootNodes = pBuilder->mRootNodes;
      return false;
  };
  MakePipelineFrame temp{
    .pFrameBuilder = pBuilder,
    .pPipelineCallback = mPipelineCallback,
    .pDispatcher = mpDispatcher,
    .pFrameStreamBufferProvider = mFrameStreamBufferProvider,
    .pFrameHalResultProcessor = mFrameHalResultProcessor,
    .pConfigNodeActor = mConfigNodeActor,
    .fFindImageStream = [&map = mStreamConfig.imageMap](StreamId_T streamId)
        -> std::tuple<std::shared_ptr<IImageStreamInfo>, uint32_t> {
      auto it = map.find(streamId);
      if (it != map.end()) {
        auto const& item = it->second;
        return std::make_tuple(item.pInfo, item.type);
      }
      CAM_ULOGME("cannot find image streamId:%#" PRIx64, streamId);
      return {};
    },
    .fFindMetaStream  = [&map = mStreamConfig.metaMap](StreamId_T streamId)
        -> std::tuple<std::shared_ptr<IMetaStreamInfo>, uint32_t> {
      auto it = map.find(streamId);
      if (it != map.end()) {
        auto const& item = it->second;
        return std::make_tuple(item.pInfo, item.type);
      }
      CAM_ULOGME("cannot find meta streamId:%#" PRIx64, streamId);
      return {};
    },
    .fQueryMinimalUsage = [this](NodeId_T nodeId, StreamId_T streamId) {
      auto pContextNode = queryContextNode_unsafe(nodeId);
      MY_LOGF_IF(!pContextNode, "cannot find nodeId:%#" PRIxPTR "", nodeId);
      return pContextNode->getImageUsage(streamId);
    },
  };
  if (mpFrameNumberGenerator) {
    temp.fFrameNumberGenerator = [this]() {
      return mpFrameNumberGenerator->generateFrameNo();
    };
  }

  return makePipelineFrame(temp, mpPreReqDAG, isRepeat());
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
makePipelineFrame(MakePipelineFrame const& arg,
                  std::shared_ptr<IPipelineDAG>& pPreReqDAG,
                  bool const& bIsRepeat) -> std::shared_ptr<IPipelineFrame> {
  auto const& pBuilder = static_cast<FrameBuilderImpl*>(arg.pFrameBuilder);
  auto const& pPipelineCallback = arg.pPipelineCallback;
  auto const& pDispatcher = arg.pDispatcher;
  auto const& pFrameStreamBufferProvider = arg.pFrameStreamBufferProvider;
  auto const& pFrameHalResultProcessor = arg.pFrameHalResultProcessor;
  auto const& pConfigNodeActor = arg.pConfigNodeActor;
  auto const& fFrameNumberGenerator = arg.fFrameNumberGenerator;

    // to make sure onRequestConstructed() can be called when this function
    // returns
    class scopedVar {
     public:
      explicit scopedVar(FrameBuilderImpl* rpBuilder) : mpBuilder(rpBuilder) {}
              ~scopedVar() { mpBuilder->onRequestConstructed(); }
     private:
            FrameBuilderImpl* const   mpBuilder;
    } _localVar(pBuilder);
    //
    uint32_t const requestNo        = pBuilder->mRequestNo;
    auto nodeIOMaps                 = pBuilder->mNodeIOMaps;
    auto nodeIOStreams              = pBuilder->mNodeIOStreams;
    NodeEdgeSet const& aEdges       = pBuilder->mNodeEdges;
    NodeSet const& aRoots           = pBuilder->mRootNodes;
    //
    uint32_t const frameNo = [pBuilder, &fFrameNumberGenerator]() {
        if (fFrameNumberGenerator) {
            return fFrameNumberGenerator();
        } else {
            uint32_t customizeFrameNo = pBuilder->mFrameNo;
            MY_LOGF_IF(customizeFrameNo == -1, "customize frameNo is invalid!");
            return customizeFrameNo;
        }
    }();
    //
    std::shared_ptr<PipelineFrameT> pFrame =
        PipelineFrameT::create(
        PipelineFrameT::CreationParams{
            .requestNo = requestNo,
            .frameNo = frameNo,
            .repeatingType = pBuilder->mRepeatingType,
            .sensorIdInfo = pBuilder->mSensorIdInfo,
            .pUserData = pBuilder->mUserData,
            .isReprocessFrame = static_cast<bool>(pBuilder->mbReprocessFrame),
            .groupFrameType = pBuilder->mGroupFrameType,
            .batchInfo = pBuilder->mBatchInfo,
            .pPipelineCallback = pPipelineCallback,
            .pNodeCallback = pDispatcher,
            .pStreamBufferProvider = pFrameStreamBufferProvider,
            .pHalResultProcessor = pFrameHalResultProcessor,
        });
    //
    if ( !pFrame.get() ) {
        MY_LOGE("cannot create PipelineFrame");
        return NULL;
    }
    //
    pFrame->startConfiguration();
    //
    std::set<StreamId_T> reqImgStreams;
    std::set<StreamId_T> reqMetaStreams;

    // nodeIOMaps --> reqImgStreams, reqMetaStreams
    // collect all used nodes/streams from NodeIOMaps
    {
        auto addTo_ = [](auto const& src, auto& dst){
            for (auto streamId : src) {
                dst.emplace(streamId);
            }
        };
        for (auto const& _s : nodeIOStreams) {
            auto const& s = _s.second;
            addTo_(s[0]->image, reqImgStreams);  // in
            addTo_(s[1]->image, reqImgStreams);  // out
            addTo_(s[0]->meta, reqMetaStreams);  // in
            addTo_(s[1]->meta, reqMetaStreams);  // out
        }
    }
    //
    // get StreamId <-> type & (IImageStreamInfo or IMetaStreamInfo)
    struct {
        ImageStreamInfoMapT     vAppImageStreamInfo;
        ImageStreamInfoMapT     vHalImageStreamInfo;
        MetaStreamInfoMapT      vAppMetaStreamInfo;
        MetaStreamInfoMapT      vHalMetaStreamInfo;
        MetaStreamInfoMapT      vHalPrivateMetaStreamInfo;
    } aRequestData;
    //
    {
        collect_from_stream_config::Params params = {
        .fFindImageStream     = arg.fFindImageStream,
        .fFindMetaStream      = arg.fFindMetaStream,
        .pvImageStreamSet     = &reqImgStreams,
        .pvMetaStreamSet      = &reqMetaStreams,
        .pvAppImageStreamInfo = &aRequestData.vAppImageStreamInfo,
        .pvHalImageStreamInfo = &aRequestData.vHalImageStreamInfo,
        .pvAppMetaStreamInfo  = &aRequestData.vAppMetaStreamInfo,
        .pvHalMetaStreamInfo  = &aRequestData.vHalMetaStreamInfo,
        .pvHalPrivateMetaStreamInfo  = &aRequestData.vHalPrivateMetaStreamInfo,
        };
        if (0 != collect_from_stream_config()(params)) {
          return nullptr;
        }
    }

    // Override App image stream(s) based on App image stream buffers.
    //
    //    pBuilder->mStreamBuffers_AppImage --> aRequestData.vAppImageStreamInfo
    //
    for (auto const& v : pBuilder->mStreamBuffers_AppImage) {
        std::shared_ptr<IImageStreamInfo> pInfo = v.second.first;
        auto it = aRequestData.vAppImageStreamInfo.find(pInfo->getStreamId());
        if (it == aRequestData.vAppImageStreamInfo.end()) {
            MY_LOGE("cannot replace APP IImageStreamInfo for stream %#" PRIx64,
                pInfo->getStreamId());
            return nullptr;
        }
        MY_LOGD_IF(0, "replace APP stream %#" PRIx64, pInfo->getStreamId() );
        it->second = pInfo;  // override
    }

    // Override App / Hal image stream(s) based on new stream info(s) if needed.
    //
    //    pBuilder->mReplacingInfos --> aRequestData.vHalImageStreamInfo
    // or pBuilder->mReplacingInfos --> aRequestData.vAppImageStreamInfo,
    //    pBuilder->mStreamBuffers_AppImage
    //
    {
        bool ret =
            overrideImageStreams(OverrideImageStreams{
                .logLevel = 1,

                // To override
                .aStreamInfosToOverride = pBuilder->mReplacingInfos,

                // To be overridden
                .rStreamInfos_HalImage   = aRequestData.vHalImageStreamInfo,
                .rStreamInfos_AppImage   = aRequestData.vAppImageStreamInfo,
                .rStreamBuffers_AppImage = pBuilder->mStreamBuffers_AppImage,
            });
        if (!ret) {
            return nullptr;
        }
    }
    //
    std::shared_ptr<IPipelineDAG> pReqDAG;
    if (bIsRepeat) {
        pReqDAG = pPreReqDAG;
    } else {
        pReqDAG = constructDAG(aRoots, aEdges);
        pPreReqDAG = pReqDAG;
    }
    if ( pReqDAG == nullptr ) {
        return nullptr;
    }
    //
    //
    MetaStreamInfoMapT  mapMetaStreamInfo;   // App + Hal
    ImageStreamInfoMapT mapImageStreamInfo;  // App + Hal
    {
        auto addStream = [](auto& dst, auto const& src){
            for (auto const& v : src) {
                auto pStreamInfo = v.second;
                if ( pStreamInfo != nullptr ) {
                    dst[pStreamInfo->getStreamId()] = pStreamInfo;
                }
            }
        };
        addStream(mapMetaStreamInfo,  aRequestData.vAppMetaStreamInfo);
        addStream(mapMetaStreamInfo,  aRequestData.vHalMetaStreamInfo);
        addStream(mapMetaStreamInfo,  aRequestData.vHalPrivateMetaStreamInfo);
        addStream(mapImageStreamInfo, aRequestData.vAppImageStreamInfo);
        addStream(mapImageStreamInfo, aRequestData.vHalImageStreamInfo);
    }
    //
    {   // add stream buffer to frame
        evaluate_buffer_users::Params params = {
          .queryMinimalUsage = arg.fQueryMinimalUsage,
          .pPipelineDAG = pReqDAG.get(),
          .pNodeIOStreams = &nodeIOStreams,
          .traceLevel = mTraceLevel
        };
        update_streambuffers_to_frame helper{
          .mpFrame = pFrame.get(),
          .mfSetupImageUsersManager = std::bind(
              &evaluate_buffer_users::setupImageUsersManager,
              std::placeholders::_1, std::placeholders::_2, params),
          .mfSetupMetaUsersManager = std::bind(
              &evaluate_buffer_users::setupMetaUsersManager,
              std::placeholders::_1, std::placeholders::_2, params)
        };
        helper.updateAppMetaSB(
                aRequestData.vAppMetaStreamInfo,
                pBuilder->mStreamBuffers_AppMeta);
        helper.updateHalMetaSB(
                aRequestData.vHalMetaStreamInfo,
                pBuilder->mStreamBuffers_HalMeta);
        helper.updateHalPrivateMetaSB(
                aRequestData.vHalPrivateMetaStreamInfo,
                pBuilder->mStreamBuffers_HalMeta);
        helper.updateAppImageSB(
                aRequestData.vAppImageStreamInfo,
                pBuilder->mStreamBuffers_AppImage);
        helper.updateHalImageSB(
                aRequestData.vHalImageStreamInfo,
                pBuilder->mStreamBuffers_HalImage);
    }
    //
    pFrame->setPipelineNodeConfig(pConfigNodeActor);
    pFrame->setPipelineDAG(pReqDAG);
    pFrame->setStreamInfoSets(
        std::make_shared
           <IPipelineFrame::StreamInfoSet>(
            IPipelineFrame::StreamInfoSet{
                .meta  = std::move(mapMetaStreamInfo),
                .image = std::move(mapImageStreamInfo),
        }));
    pFrame->setNodeIOMaps(std::move(nodeIOMaps));
    pFrame->setNodeIOStreams(std::move(nodeIOStreams));

    for (auto const& ts : pBuilder->mReprocessTimestamps) {
        MY_LOGV("[requestNo:%u frameNo:%u] reprocess timestamp - sensorId:%d",
                requestNo, frameNo, ts.first);
        pFrame->setTimestamps(ts.second, ts.first, LOG_TAG);
    }
    //
    pFrame->setTrackFrameResultParams(pBuilder->mTrackFrameResultParams);
    pFrame->setUnexpectedToAbort(
        pBuilder->getEnabled(IFrameBuilder::ENABLED_FLAG_UNEXPECTED_TO_ABORT));
    //
    pFrame->finishConfiguration();
    //
    // TODO(MTK): performance optimization
    //
    return pFrame;
}


/******************************************************************************
 *
 ******************************************************************************/
namespace {
struct LaunchOneNode {
    using TimeoutHandlerT = std::function<void(std::shared_ptr<INodeActor>)>;

    std::shared_ptr<INodeActor>
                            pNodeActor;
    TimeoutHandlerT         pTimeoutHandler;
    std::future<int>        future;
};
};  // namespace


/******************************************************************************
 *
 ******************************************************************************/
static void handleLaunchNodeTimeout(std::shared_ptr<INodeActor> pNodeActor) {
    std::string nodeName = pNodeActor->getNodeName() != nullptr ?
                             pNodeActor->getNodeName() :
                             "UNKNOWN_NODE";
    std::string msg =
        nodeName + "::init()/config() didn't return and timed out"
      + "(" + std::to_string(pNodeActor->getInitTimeout()) + "ns)!"
      + " Please firstly check the callstack of launchOneNode().";

    MY_LOGE("%s", msg.c_str());

    if ( auto pNode = pNodeActor->getNode() ) {
        // For example:
        // "P1Node::init()/config() didn't return and timed out(10000000000ns)!"
        // " Please firstly check the callstack of launchOneNode()."
        // "\nCRDISPATCH_KEY:PipelineNode=P1Node"
        std::string crkey{"\nCRDISPATCH_KEY:PipelineNode=" + nodeName};
        pNode->triggerdb(IPipelineNode::TriggerDB{
            .msg = (msg + crkey).c_str(),
            .err = -ETIMEDOUT,
            .needDumpCallstack = true,
            .needTerminateCurrentProcess = true});
    }
}


/******************************************************************************
 *
 ******************************************************************************/
static
auto
waitForNodesLaunched(std::list<LaunchOneNode>* list) -> int {
    auto waitOneNodeDone = [](auto& x){
        if ( x.future.valid() ) {
            int64_t timeout = x.pNodeActor->getInitTimeout();
            if ( timeout >= 0 ) {
                auto status =
                    x.future.wait_for(std::chrono::nanoseconds(timeout));
                if ( status == std::future_status::timeout ) {
                    if ( x.pTimeoutHandler ) {
                        x.pTimeoutHandler(x.pNodeActor);
                    }
                }
            }

            int result = x.future.get();
            return result;
        }

        return 0;
    };


    int err = 0;
    while ( !list->empty() ) {
        {
            int result = waitOneNodeDone(list->front());
            if (result != 0) {
                err = result;
            }
        }
        list->pop_front();
    }
    return err;
}


/******************************************************************************
 *
 ******************************************************************************/
static
auto
launchOneNode(
    std::shared_ptr<INodeActor> pIActor,
    std::shared_ptr<INodeCallbackToPipeline> pNodeCallback) -> int {
    CAM_TRACE_NAME(
        (std::string("launchOneNode: ") +
         std::string(pIActor->getNodeName() != nullptr ?
                     pIActor->getNodeName() :
                     "UNKNOWN_NODE")).c_str());
    auto const startTime = std::chrono::steady_clock::now();

    auto triggerAEE = [=](char const* opsName, int err) {
        std::string msg =
            std::string("::") + opsName +
            "() failed (called by PipelineContext)";

        if ( pIActor != nullptr && pIActor->getNode() != nullptr ) {
            auto pNode = pIActor->getNode();
            std::string nodeName = pIActor->getNodeName() != nullptr ?
                                     pIActor->getNodeName() :
                                     "UNKNOWN_NODE";
            // For example:
            // "P1Node::config() failed (called by PipelineContext)"
            // "\nCRDISPATCH_KEY:PipelineNode=P1Node"
            std::string crkey{"\nCRDISPATCH_KEY:PipelineNode=" + nodeName};
            if (pNode != nullptr) {
                pNode->triggerdb(IPipelineNode::TriggerDB{
                    .msg = (nodeName + msg + crkey).c_str(),
                    .err = err,
                });
            }
        } else {
            NSCam::Utils::Aee::triggerAeeWarning(
                LOG_TAG, NULL,
                msg.c_str());
        }
    };

    int err;

    if (!pIActor->getLaterConfig()) {
      err = pIActor->init();
      if ( 0 != err ) {
          triggerAEE("init", err);
          return err;
      }
      err = pIActor->config();
      if ( 0 != err ) {
          triggerAEE("config", err);
          return err;
      }
    }

    auto pNode = pIActor->getNode();
    if ( pNode == nullptr ) {
        err = -ENODEV;
        triggerAEE("bad pIActor->getNode", err);
        return err;
    }
    err = pNode->setNodeCallBack(pNodeCallback);
    if ( 0 != err ) {
        triggerAEE("setNodeCallBack", err);
        return err;
    }
    auto const endTime = std::chrono::steady_clock::now();
    auto const elapsedTime =
        std::chrono::duration_cast<std::chrono::nanoseconds>(endTime-startTime);
    pIActor->setInitElapsedTime(elapsedTime.count());
    MY_LOGD("%3" PRId64 "ms: %s",
        NSCam::Utils::ns2ms(elapsedTime.count()), pIActor->getNodeName());
    return 0;
};


/******************************************************************************
 *
 ******************************************************************************/
static
auto
launchNodes(
    std::list<LaunchOneNode>* list/*in/out*/,
    std::shared_ptr<INodeCallbackToPipeline> pNodeCallback,
    bool isAsync) -> void {
    for (auto& v : *list) {
        v.future =
            std::async(
                isAsync ? std::launch::async : std::launch::deferred,
                launchOneNode,
                v.pNodeActor,
                pNodeCallback);
    }
}


/******************************************************************************
 *
 ******************************************************************************/
static
auto
configureNodes(
    std::shared_ptr<IPipelineDAG> pPipelineDAG,
    std::shared_ptr<ContextNodeMapT> pNodeConfig,
    std::shared_ptr<INodeCallbackToPipeline> pNodeCallback,
    bool isAsync,
    std::function<void(int)> notifyConfigDone) -> int {
    using LaunchOneNodeSetT = std::list<LaunchOneNode>;
    auto toString = [](const LaunchOneNodeSetT& o){
        std::string os;
        os += "{ ";
        for (auto const& v : o) {
            os += v.pNodeActor->getNodeName() != nullptr ?
                  v.pNodeActor->getNodeName() :
                  "UNKNOWN";
            os += " ";
        }
        os += "}";
        return os;
    };

    MY_LOGD("+");
    int err = 0;

    // init-order = -1
    LaunchOneNodeSetT aLaunchNodes_freeRunOrder;
    // init-order >= 0
    std::map<int32_t/*init order*/, LaunchOneNodeSetT> aLaunchNodesMap;
    /**
     *  The nodes with init-order = -1 will be launched concurrently
     *  (without any dependency).
     *  The nodes with init-order >= 0 will be launched in order
     *  (The smaller value, the higher priority order).
     *
     *  Take the following case for example, the init/config order will be
     *  {A,B} -> {C} -> {D,E,F},
     *  where
     *      A and B will be launched concurrently, and
     *      D, E, and F will be launched concurrently.
     *  ____________________________________________________________________
     *  init order | nodes which can be launched concurrently
     *      0      |     A B
     *      1      |     C
     *      2      |     D E F
     *     ...     |     ...
     */

    auto const& rToposort = pPipelineDAG->getToposort();
    for (auto const& node : rToposort) {
        auto nodeId = node;
        auto pIActor = [&]() {
            auto it = pNodeConfig->find(nodeId);
            MY_LOGF_IF(it == pNodeConfig->end(),
                "cannot find nodeId:%#" PRIxPTR "", nodeId);
            auto pContextNode = it->second;
            MY_LOGF_IF(pContextNode == nullptr,
                "Bad ContextNode - nodeId:%#" PRIxPTR "", nodeId);
            auto pIActor = pContextNode->getNodeActor();
            MY_LOGF_IF(pIActor == nullptr,
                "Bad INodeActor - nodeId:%#" PRIxPTR "", nodeId);
            return pIActor;
        }();
        //
        int32_t order = pIActor->getInitOrder();
        if ( isAsync && order >= 0 ) {
            // Returns a pair consisting of an iterator to the inserted element,
            // or the already-existing element if no insertion happened,
            // and a bool denoting whether the insertion took place.
            auto ret = aLaunchNodesMap.emplace(order, LaunchOneNodeSetT());
            LaunchOneNodeSetT& aNodes = (*ret.first).second;
            aNodes.push_back(
                LaunchOneNode{
                    .pNodeActor = pIActor,
                    .pTimeoutHandler = handleLaunchNodeTimeout,
                });
        } else {
            aLaunchNodes_freeRunOrder.push_back(
                LaunchOneNode{
                    .pNodeActor = pIActor,
                    .pTimeoutHandler = handleLaunchNodeTimeout,
                });
        }
    }

    // [Debug] Dump the init/config order of
    // aLaunchNodes_freeRunOrder & aLaunchNodesMap
    MY_LOGD("init-order:-1 %s", toString(aLaunchNodes_freeRunOrder).c_str());
    for (auto const& v : aLaunchNodesMap) {
        MY_LOGD("init-order:%2d %s", v.first, toString(v.second).c_str());
    }


    // Launch the nodes with free-run order (init-order = -1).
    launchNodes(&aLaunchNodes_freeRunOrder, pNodeCallback, isAsync);

    // Launch the nodes in order (init-order >= 0; The smaller value,
    // the higher priority order).
    for (auto& v : aLaunchNodesMap) {
        // The nodes with the same init-order are launched concurrently.
        // The nodes with lower priority order cannot be launched
        // until all higher priority nodes finish.
        launchNodes(&v.second, pNodeCallback, isAsync);
        auto e = waitForNodesLaunched(&v.second);
        if ( e != 0 ) {
            err = e;
        }
    }

    // Wait for the finish of launching the nodes with free-run order.
    err = waitForNodesLaunched(&aLaunchNodes_freeRunOrder);

    // Notify the completion of configuration.
    if ( notifyConfigDone ) {
        notifyConfigDone(err);
    }

    MY_LOGD("- err:%d", err);
    return err;
}


/******************************************************************************
 *
 ******************************************************************************/
int
PipelineContextImpl::
config(bool const isAsync, bool const isMultiThread,
       bool const needCustomizeFrameNo) {
    MY_LOGI("isAsync(%d) isMultiThread(%d) needCustomizeFrameNo(%d)",
            isAsync, isMultiThread, needCustomizeFrameNo);
    {
        auto tmp = getFrameBufferManager();
        if ( tmp != nullptr ) {
            if ( 0 != tmp->endConfigure() ) {
                MY_LOGE("[%s] Failed on IFrameBufferManager::endConfigure()",
                    mName.c_str());
                return -1;
            }
            mFrameStreamBufferProvider = tmp->getPipelineFrameBufferProvider();
            mFrameHalResultProcessor   = tmp->getPipelineFrameResultProcessor();
        }
    }

    std::shared_ptr<InitFrameHandler> pInitFrameHandler;
    if ( mConfigInitFrameCount.load() > 0 ) {
        std::lock_guard<std::timed_mutex> _lg(mInitFrameHandlerLock);
        mInitFrameHandler = InitFrameHandler::make(
                                mConfigInitFrameCount.load(),
                                shared_from_this());
        pInitFrameHandler = mInitFrameHandler;
    }

    std::unique_lock<std::shared_timed_mutex> _l(mRWLock);
    //
    int err = 0;
    // get FrameNumberGenerator only in node reuse case
    if (!needCustomizeFrameNo && !mpFrameNumberGenerator)
        mpFrameNumberGenerator = IPipelineFrameNumberGenerator::create();
    //
    {
        auto pDAG = IPipelineDAG::create();
        //
        config_pipeline::Params param = {
        .pNodeConfig     = mNodeConfig.get(),
        .pPipelineConfig = mpPipelineConfig.get(),
        .pDAG            = pDAG.get(),
        };
        if ( 0 != (err = config_pipeline()(param)) ) {
            MY_LOGE("config_pipeline err:%d(%s)", err, ::strerror(-err));
            return err;
        }
        //
        mpPipelineDAG     = pDAG;
    }
    // in-flight
    if (mpDispatcher_Default == nullptr) {
        MY_LOGD("Dispatcher is created internally");
        mpDispatcher_Default = DefaultDispatcher::create();
        mpDispatcher = mpDispatcher_Default;
        mpDispatcher_Default->setPipelineCallback(mPipelineCallback);
    } else {
        MY_LOGD("Dispatcher is set externally");
    }
    //
    mpInFlightRequest = std::make_shared<InFlightRequest>();
    //
    // config each node
    {
        {
            std::unique_lock<std::mutex> _l(mAsyncConfigLock);
            mAsyncConfigFutures.push_back(
                std::async(
                    isMultiThread ? std::launch::async : std::launch::deferred,
                    configureNodes,
                    mpPipelineDAG,
                    mNodeConfig,
                    shared_from_this(),
                    isAsync,
                    [pInitFrameHandler, this](int err){
                        if ( pInitFrameHandler != nullptr ) {
                            pInitFrameHandler->setConfigDone(err);
                        }
                        if (auto cb = mPipelineCallback.lock()) {
                          cb->onConfigured((err == 0), shared_from_this());
                        }
                    }));
        }
        //
        if ( !isMultiThread ) {
            err = waitUntilConfigDone(__FUNCTION__);
        }
    }
    //
    // TODO(MTK): should keep error status to avoid requesting.
    //
    return err;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
beginConfigure() -> int {
    FUNC_START;

    waitUntilDrained();

    FUNC_END;
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
endConfigure(bool parallelConfig, bool isMultiThread,
             bool needCustomizeFrameNo) -> int {
  int err = config(parallelConfig, isMultiThread, needCustomizeFrameNo);
  if (1) {
    CAM_TRACE_NAME("endConfigure dump");
    dump();
  }
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
submitFrame(std::vector<std::shared_ptr<IPipelineFrame>> const& frames,
  const std::vector<NodeId_T>* rootsOrder) -> int {
    int err = 0;

    {
        std::lock_guard<std::timed_mutex> _l(mSubmitFrameLock);

        for (auto const& f : frames) {
            int e = submitOneFrame(f, rootsOrder);

            if ( e != 0 ) {
                MY_LOGE("[requestNo:%u frameNo:%u] err:%d(%s)",
                    f->getRequestNo(), f->getFrameNo(),
                    e, ::strerror(-e));
                err = e;
            }
        }
    }

    return err;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
submitOneFrame(std::shared_ptr<IPipelineFrame>const& pFrame,
  const std::vector<NodeId_T>* rootsOrder) -> int {
    mFrameCountQueued++;

    ///////////////////////////////////////////////////////
    // [1] Not use init. frames
    if ( mConfigInitFrameCount.load() == 0 ) {
        // Send it to the pipeline root node(s).
        return sendFrame(pFrame, rootsOrder);
    }

    ///////////////////////////////////////////////////////
    // [2] Use init. frames

    // [2.1]
    // We don't have enough init. frames.
    // Put it into the queue of init. frame handler. (non-blocking call)
    if ( mConfigInitFrameCount.load() > mFrameCountQueued.load() ) {
        {
            std::lock_guard<std::timed_mutex> _lg(mInitFrameHandlerLock);
            if ( mInitFrameHandler != nullptr ) {
                // Do enqueue inside the lock to avoid that a frame is enqueued
                // "after" waitUntilInitFrameDrainedAndDestroyInitFrameHandler()
                return mInitFrameHandler->enqueue(pFrame);  // non-blocking call
            }
        }
        MY_LOGW(
            "Bad InitFrameHandler! It might be destroyed (due to flush?) "
            "before all init frames were received "
            "- mConfigInitFrameCount:%u mFrameCountQueued:%u",
            mConfigInitFrameCount.load(), mFrameCountQueued.load());
    }

    // [2.1]
    // We had received enough init. frames already.
    {
        // Wait until all init. frames are sent to the pipeline root node(s).
        // Then destory the handler.
        waitUntilInitFrameDrainedAndDestroyInitFrameHandler();

        // Send it to the pipeline root node(s).
        return sendFrame(pFrame, rootsOrder);
    }

    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
waitUntilInitFrameDrained() -> void {
    {
        std::lock_guard<std::timed_mutex> _lg(mInitFrameHandlerLock);

        if ( mInitFrameHandler != nullptr ) {
            MY_LOGI("+");
            mInitFrameHandler->waitUntilDrained();
            MY_LOGI("-");
        }
    }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
waitUntilInitFrameDrainedAndDestroyInitFrameHandler() -> void {
    {
        std::lock_guard<std::timed_mutex> _lg(mInitFrameHandlerLock);

        if ( mInitFrameHandler != nullptr ) {
            MY_LOGI("+");
            mInitFrameHandler->deactivateAndWaitUntilDrained();
            mInitFrameHandler = nullptr;
            MY_LOGI("-");
        }
    }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
waitEnqueReady(size_t NotEnqueSize) -> bool {
    if (NotEnqueSize != 0) {
        std::unique_lock<std::mutex> _l(mEnqueLock);
        if ( !mEnqueReady ) {
            mCondEnque.wait_for(_l, std::chrono::nanoseconds(300000000));
        }
        mEnqueReady = false;
    } else {
        return false;
    }
    return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
sendFrameToRootNodes(
    std::shared_ptr<IPipelineFrame>const& pFrame,
    std::vector<std::shared_ptr<IPipelineNode>>* nodes) -> int {
    #define FRAME_SENDING (1)
    #define FRAME_FLUSHING (2)
    int32_t sendStatus = 0;
    int32_t tempStatus = 0;
    int err = 0;
    auto& vspPipelineNode = *nodes;
    auto pPipelineBufferSetFrameControl =
        IPipelineBufferSetFrameControl::castFrom(pFrame.get());
    MY_LOGF_IF(pPipelineBufferSetFrameControl == nullptr,
        "pPipelineBufferSetFrameControl is nullptr!");
    auto rootNum = vspPipelineNode.size();
    NSCam::Utils::ULog::ULogTimeBombHandle bomb = nullptr;
    int inprogressCount = 0;
    std::unique_lock<std::timed_mutex> _l(mWaitLock);
    do {
        /**
         * If we do CAM_ULOG_ENTER "after" queue() a frame, the order of ulog
         * may reverse. Thus, what we can do is to do CAM_ULOG_ENTER "before"
         * queue() a frame, no matter whether queue() succeed or not. However,
         * the timestamp of ulog may happen much earlier than queue().
         * In addition, do not CAM_ULOG_ENTER the same frame more than once.
         */
        // wake up and enque to root node which can not be enqued last time
        std::unique_lock<std::mutex> _flushl(mFlushLock);
        auto it = vspPipelineNode.begin();
        while (it != vspPipelineNode.end() && (*it) != nullptr) {
            auto needFlush = isNeededToFlush(pFrame);
            if (needFlush && bomb == nullptr) {
                std::string nodeName = (*it)->getNodeName() != nullptr ?
                             (*it)->getNodeName() :
                             "UNKNOWN_NODE";
                std::string crKeyNode{"PipelineNode=" + nodeName};
                bomb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
                        __ULOG_MODULE_ID, crKeyNode.c_str(), 1000, 2500,
                        4000, "flush and sending to root");
            }
            if (needFlush) {
                AutoLogDispatch(pPipelineBufferSetFrameControl, eNODEID_UNKNOWN,
                    (*it)->getNodeId(), "flush");
                pPipelineBufferSetFrameControl->abort();
                err = (*it)->flush(pFrame);
                tempStatus = FRAME_FLUSHING;
            } else {
                err = (*it)->queue(pFrame);
                tempStatus = FRAME_SENDING;
            }
            switch (err) {
            case 0:
                {
                    MY_LOGD("r%d frameNo:%d (X) -> 0x%" PRIxPTR
                        " success; erase record",
                        pFrame->getRequestNo(), pFrame->getFrameNo(),
                        (*it)->getNodeId());
                    logDispatch(pPipelineBufferSetFrameControl, eNODEID_UNKNOWN,
                        (*it)->getNodeId());
                    it = vspPipelineNode.erase(it);
                    if (sendStatus == 0) {
                        sendStatus = tempStatus;
                    }
                }
                break;
            case -EBUSY:
                {
                    std::string str = (std::ostringstream()
                        << "(X) -> 0x" << std::hex << (*it)->getNodeId()
                        << " BUSY").str();
                    MY_LOGD("r%d frameNo:%d %s",
                        pFrame->getRequestNo(),
                        pFrame->getFrameNo(), str.c_str());
                    pPipelineBufferSetFrameControl
                        ->logDebugInfo(std::move(str));
                    it++;
                }
                break;
            case -EINPROGRESS:
                {
                    inprogressCount++;
                    {
                    MY_LOGD("r%d frameNo:%d (X) -> 0x%" PRIxPTR
                        " inprogress success; erase record;"
                        " inprogress wait: %d;",
                        pFrame->getRequestNo(), pFrame->getFrameNo(),
                        (*it)->getNodeId(), rootNum == inprogressCount);
                    logDispatch(pPipelineBufferSetFrameControl, eNODEID_UNKNOWN,
                        (*it)->getNodeId());
                    it = vspPipelineNode.erase(it);
                    if (sendStatus == 0) {
                        sendStatus = tempStatus;
                    }
                }
                break;
                }
            default:
                {
                    std::string str = (std::ostringstream()
                        << "(X) -> 0x" << std::hex << (*it)->getNodeId()
                        << " error:" << std::dec << err).str();
                    MY_LOGE("r%d frameNo:%d %s",
                        pFrame->getRequestNo(),
                        pFrame->getFrameNo(), str.c_str());
                    pPipelineBufferSetFrameControl
                        ->logDebugInfo(std::move(str));
                    return err;
                }
                break;
            }
        }
    } while ( sendStatus != 0 && waitEnqueReady(vspPipelineNode.size()) );
    _l.unlock();
    if (inprogressCount == rootNum && !isNeededToFlush(pFrame)) {
            std::unique_lock<std::mutex> _enquel(mEnqueLock);
            mEnqueReady = false;
            auto exitCond = [&pFrame, this]() -> bool {
                return mEnqueReady || isNeededToFlush(pFrame);
            };
            auto status = mCondEnque.wait_for(
                _enquel, std::chrono::nanoseconds(300000000), exitCond);
            MY_LOGD_IF(status == false,
                "wait p1 call back timeout: 300ms");
    }
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
sendFrame(std::shared_ptr<IPipelineFrame>const& pFrame,
  const std::vector<NodeId_T>* rootsOrder) -> int {
    CAM_TRACE_NAME(!CAM_TRACE_ENABLED()?"":(
        std::string("queue|") +
        "requestNo:" + std::to_string(pFrame->getRequestNo()) +
        " frameNo:" + std::to_string(pFrame->getFrameNo())).c_str());

    auto pPipelineBufferSetFrameControl =
            IPipelineBufferSetFrameControl::castFrom(pFrame.get());
    if ( pPipelineBufferSetFrameControl != nullptr ) {
        auto tmp = getFrameBufferManager();
        if ( tmp != nullptr ) {
            tmp->trackFrameResult(
                IFrameBufferManager::TrackFrameResult{
                    .frameNo = pFrame->getFrameNo(),
                    .requestNo = pFrame->getRequestNo(),
                    .trackParams = pPipelineBufferSetFrameControl
                                    ->getTrackFrameResultParams(),
                });
        }
    }

    mLastRequestNo = pFrame->getRequestNo();
    if ( m1stRequestNo == BAD_REQUEST_NO ) {
        m1stRequestNo = pFrame->getRequestNo();
    }
    //
    std::shared_lock<std::shared_timed_mutex> _l(mRWLock);

    int errConfig = waitUntilConfigDone(__FUNCTION__);
    MY_LOGE_IF(0 != errConfig, "fail to configure - err:%d", errConfig);
    MY_LOGD_IF(0, "regist inflight request(%p) %d", this, pFrame->getFrameNo());
    mpInFlightRequest->registerRequest(pFrame);
    //
    {
        std::unique_lock<std::mutex> _lastframe(mLastFrameLock);
        mpLastFrame = pFrame;
    }
    //
    int err = 0;
    auto roots = pFrame->getPipelineDAG().getRootNodeSet();
    std::vector<std::shared_ptr<IPipelineNode>> vspPipelineNode;
    auto addRootNode = [&](auto const& nodeId) {
      auto pNode = pFrame->tryGetPipelineNode(nodeId);
      if ( pNode == 0 ) {
        MY_LOGE("[frameNo:%d] Bad root node", pFrame->getFrameNo());
        return -EPIPE;
      }
      vspPipelineNode.push_back(pNode);
      CAM_ULOG_ENTER(
          NodeIdUtils::getULogMOD(pNode->getNodeId()),
          ULog::REQ_PIPELINE_FRAME, pFrame->getFrameNo());
      return 0;
    };
    if (rootsOrder != nullptr) {
      for (auto& root : *rootsOrder) {
        if (roots.count(root)) {
          addRootNode(root);
          roots.erase(root);
        }
      }
    }
    for (auto const& root : roots) {
      addRootNode(root);
    }

    do {
        if ( (err = sendFrameToRootNodes(pFrame, &vspPipelineNode)) != 0 ) {
            return err;
        }
    } while ( waitEnqueReady(vspPipelineNode.size()) );

    //
    return err;
}


/******************************************************************************
 *
 ******************************************************************************/
int
PipelineContextImpl::
kick(std::shared_ptr<IPipelineFrame> const& pFrame __unused) {
    /*
    std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
    //
    auto const roots = pFrame->getPipelineDAG().getRootNodeSet();
    //
    int err = 0;
    {
        std::unique_lock<std::mutex> _l(mWaitLock);
        {
            std::unique_lock<std::mutex> _flushl(mFlushLock);
            if ( isNeededToFlush(pFrame) ) {
                // do-nothing
                MY_LOGI("[requestNo:%u frameNo:%u] kick but flushing",
                    pFrame->getRequestNo(), pFrame->getFrameNo());
            } else {
                for (auto const& root : roots) {
                    auto pNode = pFrame->tryGetPipelineNode(root);
                    if ( pNode == 0 ) {
                        MY_LOGE("[requestNo:%u frameNo:%u] Bad root node",
                            pFrame->getRequestNo(), pFrame->getFrameNo());
                        return -EPIPE;
                    }

                    MY_LOGI("[requestNo:%u frameNo:%u] kick begin",
                        pFrame->getRequestNo(), pFrame->getFrameNo());
                    err = pNode->kick();
                    MY_LOGI("[requestNo:%u frameNo:%u] kick end. err:%d",
                        pFrame->getRequestNo(), pFrame->getFrameNo(), err);
                }
            }
        }

    }
    */
    //
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
int
PipelineContextImpl::
waitUntilDrained() {
    FUNC_START;

    waitUntilInitFrameDrained();

    std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
    if ( mpInFlightRequest.get() ) {
        mpInFlightRequest->waitUntilDrained();
    } else {
        MY_LOGD("may not configured yet");
    }

    FUNC_END;
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
waitUntilRootNodeDrained() -> int {
    FUNC_START;

    int err = 0;

    auto roots = [this]() {
        std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
        return mpPipelineConfig->getRootNode();
    }();

    for (auto nodeId : roots) {
        int e = waitUntilNodeDrained(nodeId);
        if ( e != 0 ) {
            MY_LOGE("nodeId:%#" PRIxPTR " err:%d", nodeId, e);
            err = e;
        }
    }

    FUNC_END;
    return err;
}


/******************************************************************************
 *
 ******************************************************************************/
int
PipelineContextImpl::
waitUntilNodeDrained(NodeId_T const nodeId) {
    FUNC_START;

    int errConfig = waitUntilConfigDone(__FUNCTION__);
    MY_LOGE_IF(0 != errConfig, "fail to configure - err:%d", errConfig);

    waitUntilInitFrameDrained();

    std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
    if ( mpInFlightRequest.get() ) {
        mpInFlightRequest->waitUntilNodeDrained(nodeId);
    } else {
        MY_LOGD("may not configured yet");
    }

    FUNC_END;
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
int
PipelineContextImpl::
flushNode(NodeId_T const nodeId) {
    FUNC_START;

    int errConfig = waitUntilConfigDone(__FUNCTION__);
    MY_LOGE_IF(0 != errConfig, "fail to configure - err:%d", errConfig);

    waitUntilInitFrameDrained();

    auto pINodeActor = queryINodeActor(
        nodeId);
    if ( pINodeActor == nullptr ) {
        MY_LOGE("Bad nodeId:%#" PRIxPTR "", nodeId);
        return -1;
    } else if ( !pINodeActor->isNodeInitialized() ) {
        MY_LOGD("NodeId:%#" PRIxPTR " not initialized", nodeId);
        return 0;
    }
    //
    auto pNode = queryPipelineNode_unsafe(nodeId);
    if ( pNode == nullptr ) {
        MY_LOGE("NULL node (id:%" PRIxPTR ")", nodeId);
        return -1;
    }
    //
    if ( pNode->flush() != 0 ) {
        MY_LOGE("Fail to flush node (id:%" PRIxPTR ")", nodeId);
        return -1;
    }

    FUNC_END;
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
isNeededToFlush(std::shared_ptr<IPipelineFrame> const& pFrame) const -> bool {
    if ( mIsFlushing.load() /*atomic*/ ) {
        return true;
    }

    if ( mFlushRequestNo != BAD_REQUEST_NO ) {
        auto requestNo = pFrame->getRequestNo();

        bool ret = false;
        if ( mFlushRequestNo - m1stRequestNo >= 0 ) {
            ret = requestNo <= mFlushRequestNo && m1stRequestNo <= requestNo;
            MY_LOGD("ret:%d requestNo:%d in [%d %d]",
                ret, requestNo, m1stRequestNo.load(), mFlushRequestNo.load());
        } else {
            ret = requestNo <= mFlushRequestNo || m1stRequestNo <= requestNo;
            MY_LOGD("ret:%d requestNo:%d in [%d %d]",
                ret, requestNo, mFlushRequestNo.load(), m1stRequestNo.load());
        }
        return ret;
    }

    return false;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
kickRootNodes() -> void {
    /*{
        std::unique_lock<std::mutex> _lastframe(mLastFrameLock);
        std::shared_ptr<IPipelineFrame> pLastFrame = mpLastFrame.lock();
        if (pLastFrame != nullptr) {
            MY_LOGI("[requestNo:%u frameNo:%u] last frame",
                pLastFrame->getRequestNo(), pLastFrame->getFrameNo());
        }
    }

    {
        std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
        auto roots = mpPipelineConfig->getRootNode();
        {
            std::unique_lock<std::mutex> _kicklock(mWaitLock);
            for (auto nodeId : roots) {
                auto pNode = queryPipelineNode_unsafe(nodeId);
                if ( pNode != nullptr ) {
                    MY_LOGI("kick %#" PRIxPTR " +", nodeId);
                    int err = pNode->kick();
                    MY_LOGI("kick %#" PRIxPTR " - err:%d", nodeId, err);
                }
            }
        }
    }*/
}


/******************************************************************************
 *
 ******************************************************************************/
int
PipelineContextImpl::
beginFlush() {
    std::string name(getName());
    MY_LOGI("+ <%s>", name.c_str());
    //
    int errConfig = waitUntilConfigDone(__FUNCTION__);
    MY_LOGE_IF(0 != errConfig, "fail to configure - err:%d", errConfig);

    // Mark every frame aborted in a decrementing order of frame number
    {
        {
            std::unique_lock<std::mutex> _flushl(mFlushLock);
            mIsFlushing = true;
        }
        {
            auto pDispatcher = mpDispatcher.lock();
            if ( pDispatcher != nullptr ) {
                pDispatcher->beginFlush();
            } else {
                MY_LOGW("cannot promote dispatcher");
            }
        }
        {
            std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
            mpInFlightRequest->abort();
        }
    }
    // Trigger the last pipeline frame sending.
    mCondEnque.notify_one();

    // Kick root nodes.
    // kickRootNodes();
    {
        std::unique_lock<std::timed_mutex> _waitlock(mWaitLock,
         std::defer_lock);
        if (!_waitlock.try_lock_for(std::chrono::seconds(1))) {
            MY_LOGW("get wait lock time out");
        }
    }

    // Flush every nodes in toposort order.
    {
        std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
        std::vector<std::future<int32_t>> vfutures;
        //
        auto const& rToposort = mpPipelineDAG->getToposort();
        for (auto const& node : rToposort) {
          auto pINodeActor = queryINodeActor(
            node);
          if ( pINodeActor == nullptr ) {
            MY_LOGE("Bad nodeId:%#" PRIxPTR "", node);
            continue;
          } else if ( !pINodeActor->isNodeInitialized() ) {
            MY_LOGD("NodeId:%#" PRIxPTR " not initialized", node);
            continue;
          }
          //
          auto pNode = queryPipelineNode_unsafe(node);
          if ( pNode == nullptr ) {
            MY_LOGE("NULL node (id:%" PRIxPTR ")", node);
            continue;
          }
          //
          if (mBGModeProp == 2) {
            vfutures.emplace_back(std::async(
                std::launch::async,
                [](std::shared_ptr<IPipelineNode> spNode) {
                spNode->lockNode();
                spNode->unlockNode();
                if ( spNode->flush() != 0 ) {
                    MY_LOGE("Fail to flush node (id:%" PRIxPTR ")",
                    spNode->getNodeId());
                }
                return 0;
                },
                pNode));
          } else if (pNode->flush() != 0) {
                MY_LOGE("Fail to flush node (id:%" PRIxPTR ")", node);
          }
        }
        for (auto& fut : vfutures) {
          fut.get();
        }
        vfutures.clear();
    }
    // Trigger the last pipeline frame sending.
    mCondEnque.notify_one();
    //
    MY_LOGI("- <%s>", name.c_str());
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
int
PipelineContextImpl::
endFlush() {
    std::string name(getName());
    MY_LOGI("+ <%s>", name.c_str());
    //
    {
        waitUntilDrained();
    }
    {
        auto pDispatcher = mpDispatcher.lock();
        if ( pDispatcher != nullptr ) {
            pDispatcher->endFlush();
        } else {
            MY_LOGW("cannot promote dispatcher");
        }
    }
    //
    {
        std::unique_lock<std::mutex> _flushl(mFlushLock);
        mFlushRequestNo.store(mLastRequestNo.load());
        mIsFlushing = false;
    }
    //
    MY_LOGI("- <%s>", name.c_str());
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
getDispatcher() const -> std::shared_ptr<IDispatcher> {
  return mpDispatcher_Default;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
setDispatcher(std::shared_ptr<IDispatcher> arg) -> void {
  mpDispatcher_Default = arg;
  mpDispatcher = arg;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
getNodeCallback() -> std::weak_ptr<INodeCallbackToPipeline> {
  return weak_from_this();
}




/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
setPipelineCallback(std::shared_ptr<IPipelineCallback> cb) -> int {
    MY_LOGE_IF(cb == nullptr, "Bad IPipelineCallback");
    auto pDispatcher = mpDispatcher.lock();
    if ( pDispatcher != nullptr ) {
        pDispatcher->setPipelineCallback(cb);
    }
    mPipelineCallback = cb;
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
setInitFrameCount(uint32_t count) -> void {
    std::unique_lock<std::shared_timed_mutex> _l(mRWLock);
    if (mConfigInitFrameCount < count) {
        mConfigInitFrameCount = count;
        MY_LOGD("%u set", count);
    } else {
        MY_LOGD("set %u fail, mConfigInitFrameCount set to %u before",
         count, mConfigInitFrameCount.load());
    }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
getFrameBufferManager() const
  -> std::shared_ptr<IFrameBufferManager> {
    std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
    return mFrameBufferManager;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
queryContextNode_unsafe(NodeId_T const nodeId) const
  -> std::shared_ptr<ContextNode> {
    auto it = mNodeConfig->find(nodeId);
    return (it != mNodeConfig->end()) ? it->second : nullptr;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
queryINodeActor(NodeId_T const nodeId) const
  -> std::shared_ptr<INodeActor> {
    std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
    auto pContextNode = queryContextNode_unsafe(nodeId);
    return pContextNode.get() ? pContextNode->getNodeActor() : nullptr;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
queryPipelineNode_unsafe(NodeId_T const nodeId) const
  -> std::shared_ptr<IPipelineNode> {
    auto pContextNode = queryContextNode_unsafe(nodeId);
    auto pINodeActor = pContextNode.get()
                     ? pContextNode->getNodeActor() : nullptr;
    if (pINodeActor == nullptr) {
        MY_LOGE("Bad nodeId:%#" PRIxPTR "", nodeId);
        return nullptr;
    }
    return pINodeActor->getNode();
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
dumpState(
    IPrinter* printer __unused,
    const std::vector<std::string>& options __unused)
  -> void {
    printer->printFormatLine("<%s> (%p)", getName().c_str(), this);

    std::shared_ptr<InFlightRequest> pInFlightRequest;
    {
        std::shared_lock<std::shared_timed_mutex> _l(mRWLock);
        //
        mpPipelineConfig->dumpState(printer);
        for (auto const& v : *mNodeConfig) {
            v.second->dumpState(*printer);
        }
        print(printer, mStreamConfig);

        pInFlightRequest = mpInFlightRequest;
    }
    printer->printLine("");
    printer->printFormatLine("mConfigInitFrameCount=%u",
        mConfigInitFrameCount.load());
    {
        auto pInitFrameHandler = [&, this]() {
            std::unique_lock<std::timed_mutex>
              _l(mInitFrameHandlerLock, std::defer_lock);
            if ( _l.try_lock_for(std::chrono::milliseconds(50)) == false ) {
                printer->printFormatLine(
                    "Timed out on lock. "
                    "Try to unsafely dump mInitFrameHandler:%p",
                    mInitFrameHandler.get());
            }
            return mInitFrameHandler;
        }();
        if ( pInitFrameHandler != nullptr ) {
            // PrefixPrinter prefixPrinter(printer, " ");
            auto& prefixPrinter(printer);
            pInitFrameHandler->dumpState(*prefixPrinter);
            printer->printLine("");
        }
    }

    printer->printFormatLine("mFrameCountQueued=%u", mFrameCountQueued.load());
    printer->printFormatLine("RequestNo:[%d,%d] (being) queued!",
        m1stRequestNo.load(), mLastRequestNo.load());
    printer->printFormatLine("RequestNo<=%d (being) flushed! %s",
        mFlushRequestNo.load(), (mIsFlushing.load() ? "Flushing" : "No flush"));
    if ( pInFlightRequest != nullptr ) {
        printer->printLine("");
        // PrefixPrinter prefixPrinter(printer, " ");
        auto& prefixPrinter(printer);
        pInFlightRequest->dumpState(*prefixPrinter, options);
    }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
onCallback(CallBackParams const& arg) -> void {
    //
    MY_LOGD_IF(0,
      "param: (id:%" PRIxPTR "), (lastFrameNum = %d), (eNoticeType = %d)",
      arg.nodeId, arg.lastFrameNum, arg.noticeType);
    if (arg.noticeType == eNotice_ReadyToEnque) {
      std::unique_lock<std::mutex> _l(mEnqueLock);
      mCondEnque.notify_one();
      mEnqueReady = true;
    } else if (arg.noticeType == eNotice_ReturnUnusedBuffers) {
      auto pfbm = getFrameBufferManager();
      if (pfbm != nullptr) {
        pfbm->getPipelineFrameResultProcessor()
            ->returnResult(IPipelineFrameHalResultProcessor::ReturnResult{
          .requestNo = 0,
          .frameNo = 0,
          .sensorTimestamp = 0,
          .isFrameDestroyed = false,
          .isReturnToPool = true,
          .pHalImageStreamBuffers = arg.phalImageBuffers,
          .pHalImageStreamBuffersO = nullptr,
          .pHalMetaStreamBuffers = nullptr,
          .pAppMetaStreamBuffers = nullptr,
        });
      }
    }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextImpl::
onBeginConfigure() -> void {
    if (auto cb = mPipelineCallback.lock()) {
      cb->onBeginConfigure();
    }
}


int
config_pipeline::
operator()(Params const& rParams) {
    int err = 0;
    //
    auto const* pNodeConfig               = rParams.pNodeConfig;
    PipelineConfig const* pPipelineConfig = rParams.pPipelineConfig;
    IPipelineDAG* pDAG                    = rParams.pDAG;
    //
    if ( !pNodeConfig || !pPipelineConfig || !pDAG ) {
        MY_LOGE("NULL in params");
        return -1;
    }
    //
    auto const& configNodeMap = *pNodeConfig;
    //
    // nodes
    for (auto const& n : configNodeMap) {
        auto pNode = n.second;
        pDAG->addNode(pNode->getNodeId());
    }
    {
        NodeSet const& roots = pPipelineConfig->getRootNode();
        NodeEdgeSet const& nodeEdges = pPipelineConfig->getNodeEdges();
        // edge
        for (auto const& e : nodeEdges) {
            pDAG->addEdge(e.src, e.dst);
        }
        // root
        if  ( roots.size() ) {
            pDAG->setRootNode(roots);
        } else {
            MY_LOGE("No RootNode!");
            return -EINVAL;
        }
    }
    //
    if ( pDAG->getToposort().empty() ) {
        MY_LOGE("It seems that the connection of nodes cannot from a DAG...");
        err = -1;
    }
    //
    //  dump nodes.
    if (0) {
        pDAG->dump();
    }
    //
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
constructDAG(
    NodeSet const& rootNodes,
    NodeEdgeSet const& edges)
  -> std::shared_ptr<IPipelineDAG> {
    NodeSet requestNodeSet;
    {
        for (auto const& edge : edges) {
            requestNodeSet.emplace(edge.src);
            requestNodeSet.emplace(edge.dst);
        }
        //
        for (auto node : rootNodes) {
            requestNodeSet.emplace(node);
        }
    }
    //
    auto pDAG = IPipelineDAG::create();
    for (auto nodeId : requestNodeSet) {
        pDAG->addNode(nodeId);
    }
    // set root
    if ( 0 != pDAG->setRootNode(rootNodes) ) {
        MY_LOGE("set root node failed");
        return NULL;
    }
    // set edges
    {
        for (auto const& e : edges) {
            pDAG->addEdge(e.src, e.dst);
        }
    }
    //
    if ( pDAG->getToposort().empty() ) {
        MY_LOGE("It seems that the connection of nodes cannot from a DAG...");
        return NULL;
    }
    //
    // dump
    if (0) {
        pDAG->dump();
    }
    return pDAG;
}


/******************************************************************************
 *
 ******************************************************************************/
int
collect_from_stream_config::
operator()(Params const& rParams) {
    auto classifyStreams = [](
        char const* typeName,       // "image" / "meta"
        auto findStream,            // given: a set of config stream info
        auto pStreams,              // given: a set of stream id
        auto pvAppInfos,            // result: a set of app streams
        auto pvHalInfos,             // result: a set of hal streams
        auto pvPrivateHalInfos = nullptr  // result: a set of private hal stream
    ) {
      for (auto streamId : *pStreams) {
        MY_LOGF_IF(!findStream, "Bad findStream");
        auto const& [streamInfo, attribute] = findStream(streamId);
        if (!streamInfo) {
          CAM_ULOGME("cannot find %s streamId:%#" PRIx64, typeName, streamId);
          return -EINVAL;
        }

        uint32_t behavior = ((uint32_t)(attribute)
                           & (uint32_t)(StreamAttribute::BEHAVIOR_MASK));
        switch (behavior) {
        case (uint32_t)(StreamAttribute::BEHAVIOR_APP): {
          pvAppInfos->emplace(streamId, streamInfo);
          }break;
        case (uint32_t)(StreamAttribute::BEHAVIOR_HAL): {
          uint32_t authority = ((uint32_t)(attribute)
                           & (uint32_t)(StreamAttribute::AUTHORITY_MASK));
          if (pvPrivateHalInfos != nullptr &&
            authority == (uint32_t)(StreamAttribute::AUTHORITY_PRIVATE)) {
            pvPrivateHalInfos->emplace(streamId, streamInfo);
          } else {
            pvHalInfos->emplace(streamId, streamInfo);
          }
          }break;
        default:
          CAM_ULOGME("unknown app or hal %s streamId:%#" PRIx64,
              typeName, streamId);
          return -1;
        }
      }
      return 0;
    };

    int err = 0;
    err = classifyStreams(
            "image",
            rParams.fFindImageStream,
            rParams.pvImageStreamSet,
            rParams.pvAppImageStreamInfo, rParams.pvHalImageStreamInfo,
            rParams.pvHalPrivateImageStreamInfo);
    if ( err != 0 ) return err;
    //
    err = classifyStreams(
            "meta",
            rParams.fFindMetaStream,
            rParams.pvMetaStreamSet,
            rParams.pvAppMetaStreamInfo, rParams.pvHalMetaStreamInfo,
            rParams.pvHalPrivateMetaStreamInfo);

    return err;
}


/******************************************************************************
 *
 ******************************************************************************/
int
update_streambuffers_to_frame::
updateAppMetaSB(
    MetaStreamInfoMapT const& rvStreamInfo,
    MetaStreamBufferMapsT const& rvSBuffers) const {
    for (auto const& s : rvStreamInfo) {
        auto const& pStreamInfo = s.second;
        MY_LOGF_IF(pStreamInfo == nullptr, "Bad stream info");
        auto streamId = pStreamInfo->getStreamId();
        auto pStreamBuffer = [&]() {
                auto it = rvSBuffers.find(streamId);
                return (it != rvSBuffers.end()) ? it->second : nullptr;
            }();
        if ( !pStreamBuffer.get() ) {  // allocate here
            pStreamBuffer =
                makeHalMetaStreamBuffer(
                MakeHalMetaStreamBuffer{.pStreamInfo = pStreamInfo});
        }
        std::shared_ptr<IUsersManager> pUsersManager;
        if ( pStreamBuffer.get() ) {
            pUsersManager = pStreamBuffer->getUsersManager();
        } else {
            auto pStreamName = pStreamInfo->getStreamName();
            pUsersManager =
                    NSCam::v3::Utils::makeUsersManager(
                    NSCam::v3::Utils::MakeUsersManager{
                      .name = pStreamName != nullptr ?
                              pStreamName :
                              "UNKNOWN_STREAM",
                      .subject = streamId});
        }
        mfSetupMetaUsersManager(pUsersManager.get(), pStreamInfo.get());
        mpFrame->configureBuffer('A',
          PipelineFrameT::ConfigureMetaBuffer{
            .pBuffer = pStreamBuffer,
            .pStreamInfo = pStreamInfo,
            .pUsersManager = pUsersManager});

        MY_LOGD_IF(FRAMEE_STREAMBUFFER_DEBUG_ENABLE,
            "stream %#" PRIx64, streamId);
    }
    //
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
int
update_streambuffers_to_frame::
updateHalMetaSB(
    MetaStreamInfoMapT const& rvStreamInfo,
    MetaStreamBufferMapsT const& rvSBuffers) const {
    for (auto const& s : rvStreamInfo) {
        auto const& pStreamInfo = s.second;
        MY_LOGF_IF(pStreamInfo == nullptr, "Bad stream info");
        auto streamId = pStreamInfo->getStreamId();
        auto pStreamBuffer = [&]() {
                auto it = rvSBuffers.find(streamId);
                return (it != rvSBuffers.end()) ? it->second : nullptr;
            }();
        if ( !pStreamBuffer.get() ) {  // allocate here
            pStreamBuffer =
                makeHalMetaStreamBuffer(
                MakeHalMetaStreamBuffer{.pStreamInfo = pStreamInfo});
        }
        std::shared_ptr<IUsersManager> pUsersManager;
        if ( pStreamBuffer.get() ) {
            pUsersManager = pStreamBuffer->getUsersManager();
        } else {
            auto pStreamName = pStreamInfo->getStreamName();
            pUsersManager =
                    NSCam::v3::Utils::makeUsersManager(
                    NSCam::v3::Utils::MakeUsersManager{
                      .name = pStreamName != nullptr ?
                              pStreamName :
                              "UNKNOWN_STREAM",
                      .subject = streamId});
        }
        mfSetupMetaUsersManager(pUsersManager.get(), pStreamInfo.get());
        mpFrame->configureBuffer('H',
          PipelineFrameT::ConfigureMetaBuffer{
            .pBuffer = pStreamBuffer,
            .pStreamInfo = pStreamInfo,
            .pUsersManager = pUsersManager});

        MY_LOGD_IF(FRAMEE_STREAMBUFFER_DEBUG_ENABLE,
            "stream %#" PRIx64, streamId);
    }
    //
    return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
update_streambuffers_to_frame::
updateHalPrivateMetaSB(
    MetaStreamInfoMapT const& rvStreamInfo,
    MetaStreamBufferMapsT const& rvSBuffers) const {
    for (auto const& s : rvStreamInfo) {
        auto const& pStreamInfo = s.second;
        MY_LOGF_IF(pStreamInfo == nullptr, "Bad stream info");
        auto streamId = pStreamInfo->getStreamId();
        auto pStreamBuffer = [&]() {
                auto it = rvSBuffers.find(streamId);
                return (it != rvSBuffers.end()) ? it->second : nullptr;
            }();
        if ( !pStreamBuffer.get() ) {  // allocate here
            pStreamBuffer =
                makeHalMetaStreamBuffer(
                MakeHalMetaStreamBuffer{.pStreamInfo = pStreamInfo});
        }
        std::shared_ptr<IUsersManager> pUsersManager;
        if ( pStreamBuffer.get() ) {
            pUsersManager = pStreamBuffer->getUsersManager();
        } else {
            auto pStreamName = pStreamInfo->getStreamName();
            pUsersManager =
                    NSCam::v3::Utils::makeUsersManager(
                    NSCam::v3::Utils::MakeUsersManager{
                      .name = pStreamName != nullptr ?
                              pStreamName :
                              "UNKNOWN_STREAM",
                      .subject = streamId});
        }
        mfSetupMetaUsersManager(pUsersManager.get(), pStreamInfo.get());
        mpFrame->configureBuffer('P',
          PipelineFrameT::ConfigureMetaBuffer{
            .pBuffer = pStreamBuffer,
            .pStreamInfo = pStreamInfo,
            .pUsersManager = pUsersManager});

        MY_LOGD_IF(FRAMEE_STREAMBUFFER_DEBUG_ENABLE,
            "stream %#" PRIx64, streamId);
    }
    //
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
int
update_streambuffers_to_frame::
updateAppImageSB(
    ImageStreamInfoMapT const& rvStreamInfo,
    AppImageStreamBufferMapsT const& rvSBuffers) const {
    if ( rvStreamInfo.size() != rvSBuffers.size() ) {
        MY_LOGE("Inconsistent streams from IOMap and IFrameBuilder");
        MY_LOGW("<Streams from IOMap> #%zu", rvStreamInfo.size());
        for (auto const& s : rvStreamInfo) {
            if ( auto p = s.second.get() ) {
                MY_LOGW("    %s", p->toString().c_str());
            }
        }
        MY_LOGW("<Streams from IFrameBuilder> #%zu", rvSBuffers.size());
        for (auto const& v : rvSBuffers) {
            if ( auto p = v.second.first.get() ) {
                MY_LOGW("    %s%s",
                    p->toString().c_str(),
                    (v.second.second == nullptr ? "(NO BUFFER)" : ""));
            }
        }
        return -EINVAL;
    }
    //
    for (auto const& v : rvSBuffers) {
        auto const  streamId = v.first;
        auto const& pStreamInfo = v.second.first;
        MY_LOGF_IF(pStreamInfo == nullptr, "Bad stream info");
        auto const& pStreamBuffer = v.second.second;

        std::shared_ptr<IUsersManager> pUsersManager;
        if ( pStreamBuffer.get() ) {
            pUsersManager = pStreamBuffer->getUsersManager();
        } else {
            auto pStreamName = pStreamInfo->getStreamName();
            pUsersManager =
                    NSCam::v3::Utils::makeUsersManager(
                    NSCam::v3::Utils::MakeUsersManager{
                      .name = pStreamName != nullptr ?
                              pStreamName :
                              "UNKNOWN_STREAM",
                      .subject = pStreamInfo->getStreamId()});
        }
        mfSetupImageUsersManager(pUsersManager.get(), pStreamInfo.get());
        mpFrame->configureBuffer('A',
          PipelineFrameT::ConfigureImageBuffer{
            .pBuffer = pStreamBuffer,
            .pStreamInfo = pStreamInfo,
            .pUsersManager = pUsersManager});

        MY_LOGD_IF(FRAMEE_STREAMBUFFER_DEBUG_ENABLE, "%s%s",
            pStreamInfo->toString().c_str(),
            (!pStreamBuffer.get() ? "(NO BUFFER)" : ""));
    }
    //
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
int
update_streambuffers_to_frame::
updateHalImageSB(
    ImageStreamInfoMapT const& rvStreamInfo,
    ImageStreamBufferMapsT const& rvSBuffers) const {
    for (auto const& s : rvStreamInfo) {
        auto const& pStreamInfo = s.second;
        MY_LOGF_IF(pStreamInfo == nullptr, "Bad stream info");
        auto streamId = pStreamInfo->getStreamId();
        auto pStreamBuffer = [&]() {
                auto it = rvSBuffers.find(streamId);
                return (it != rvSBuffers.end()) ? it->second : nullptr;
            }();
        std::shared_ptr<IUsersManager> pUsersManager;
        if ( pStreamBuffer.get() ) {
            pUsersManager = pStreamBuffer->getUsersManager();
        } else {
            auto pStreamName = pStreamInfo->getStreamName();
            pUsersManager =
                    NSCam::v3::Utils::makeUsersManager(
                    NSCam::v3::Utils::MakeUsersManager{
                      .name = pStreamName != nullptr ?
                              pStreamName :
                              "UNKNOWN_STREAM",
                      .subject = streamId});
        }
        mfSetupImageUsersManager(pUsersManager.get(), pStreamInfo.get());
        mpFrame->configureBuffer('H',
          PipelineFrameT::ConfigureImageBuffer{
            .pBuffer = pStreamBuffer,
            .pStreamInfo = pStreamInfo,
            .pUsersManager = pUsersManager});

        MY_LOGD_IF(FRAMEE_STREAMBUFFER_DEBUG_ENABLE, "%s%s",
            pStreamInfo->toString().c_str(),
            (!pStreamBuffer.get() ? "(NO BUFFER)" : ""));
    }
    //
    return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
struct evaluate_buffer_users::Imp {
    Params  mParams;

    template <class IStreamInfoT>
    void
    setupUsersManager(
        IUsersManager* pUsersManager,
        IStreamInfoT const* pStreamInfo) {
        if (mParams.traceLevel) {
            CAM_TRACE_NAME("setupUsersManager");
        }
        //
        auto const& pPipelineDAG = mParams.pPipelineDAG;
        MY_LOGE_IF(pUsersManager == nullptr, "Bad pUsersManager");
        MY_LOGE_IF(pStreamInfo == nullptr, "Bad pStreamInfo");

        // Add users
        auto const& rToposort = pPipelineDAG->getToposort();
        for (auto const& user : rToposort) {
            auto it = mParams.pNodeIOStreams->find(user/*nodeId*/);
            if ( it != mParams.pNodeIOStreams->end() ) {
                pUsersManager->addUser(
                    makeUser(
                        user,
                        *it->second[0],
                        *it->second[1],
                        pStreamInfo));
            }
        }

        pUsersManager->finishUserSetup();
    }

    IUsersManager::User
    makeUser(
        NodeId_T const nodeId,
        StreamIdSets const& istreams,
        StreamIdSets const& ostreams,
        IImageStreamInfo const* pStreamInfo) const {
        StreamId_T const streamId = pStreamInfo->getStreamId();
        //
        IUsersManager::User user;
        user.mUserId = nodeId;
        //
        refineUser(&user, streamId, istreams.image, ostreams.image);
        if ( IUsersManager::Category::NONE != user.mCategory ) {
            user.mUsage = mParams.queryMinimalUsage(nodeId, streamId);
        }
        //
        return user;
    }

    IUsersManager::User
    makeUser(
        NodeId_T const nodeId,
        StreamIdSets const& istreams,
        StreamIdSets const& ostreams,
        IMetaStreamInfo const* pStreamInfo) const {
        StreamId_T const streamId = pStreamInfo->getStreamId();
        //
        IUsersManager::User user;
        user.mUserId = nodeId;
        //
        refineUser(&user, streamId, istreams.meta, ostreams.meta);
        //
        return user;
    }

    void
    refineUser(
        IUsersManager::User* user,
        StreamId_T const streamId,
        std::set<StreamId_T> const& istreams,
        std::set<StreamId_T> const& ostreams) const {
        if ( ostreams.find(streamId) != ostreams.end() ) {
            user->mCategory = IUsersManager::Category::PRODUCER;
            return;
        }
        //
        if ( istreams.find(streamId) != istreams.end() ) {
            user->mCategory = IUsersManager::Category::CONSUMER;
            return;
        }
        //
        MY_LOGD_IF(
            0,
            "streamId:%#" PRIx64 " nodeId:%#" PRIxPTR
            ": not found in IO streams",
            streamId, user->mUserId);
        //
        user->mCategory = IUsersManager::Category::NONE;
    }
};

/******************************************************************************
 *
 ******************************************************************************/
void evaluate_buffer_users::setupImageUsersManager(
  IUsersManager* pUsersManager,
  IImageStreamInfo const* pStreamInfo,
  Params const& rParams) {
  return Imp{rParams}.setupUsersManager(pUsersManager, pStreamInfo);
}

void evaluate_buffer_users::setupMetaUsersManager(
  IUsersManager* pUsersManager,
  IMetaStreamInfo const* pStreamInfo,
  Params const& rParams) {
  return Imp{rParams}.setupUsersManager(pUsersManager, pStreamInfo);
}

/******************************************************************************
 *
 ******************************************************************************/
void
PipelineConfig::
dumpState(IPrinter* printer) const {
    std::ostringstream oss;
    oss << ".root={";
    for ( auto const& n : mRootNodes ) {
        oss << ' ' << std::hex << std::showbase << n << ' ';
    }
    oss << '}';
    oss << ", .edges={";
    for ( auto const& e : mNodeEdges ) {
        oss << "(" << std::hex << std::showbase
            << e.src << " -> " << e.dst << ")";
    }
    oss << '}';
    printer->printLine(oss.str().c_str());
}


};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

