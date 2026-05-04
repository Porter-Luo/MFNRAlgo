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

#ifndef PIPELINE_PIPELINE_PIPELINECONTEXTIMPL_H_
#define PIPELINE_PIPELINE_PIPELINECONTEXTIMPL_H_
//
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContext.h>

#include <atomic>
#include <condition_variable>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <shared_mutex>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"
#include "MyUtils.h"
#include "IPipelineFrameNumberGenerator.h"
#include "IPipelineNodeMapControl.h"
#include "InFlightRequest.h"
#include "PipelineContext.h"
#include "RequestBuilderImpl.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {
/******************************************************************************
 *  Definitions.
 ******************************************************************************/
class PipelineContextBuilderImpl;
using AppImageStreamBufferMapsT =
        FrameBuilderImpl::AppImageStreamBufferMapsT;
using ImageStreamBufferMapsT =
        std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamBuffer>>;
using MetaStreamBufferMapsT =
        std::unordered_map<StreamId_T, std::shared_ptr<IMetaStreamBuffer>>;
using ImageStreamInfoMapT =
        std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamInfo>>;
using MetaStreamInfoMapT =
        std::unordered_map<StreamId_T, std::shared_ptr<IMetaStreamInfo>>;

using NodeIOMaps = std::map<NodeId_T, IOMapSet>;
using NodeIOStreamsT = FrameBuilderImpl::NodeIOStreamsT;


/******************************************************************************
 *
 ******************************************************************************/
struct StreamConfig {
    struct ImageMapItemT {
        std::shared_ptr<IImageStreamInfo>
                    pInfo;
        uint32_t    type = 0;
    };

    struct MetaMapItemT {
        std::shared_ptr<IMetaStreamInfo>
                    pInfo;
        uint32_t    type = 0;
    };

    using ImageMapT = std::map<StreamId_T, ImageMapItemT>;
    using MetaMapT  = std::map<StreamId_T, MetaMapItemT>;

    ImageMapT   imageMap;
    MetaMapT    metaMap;
};


/******************************************************************************
 *
 ******************************************************************************/
class PipelineConfig {
 public:
    void    setRootNode(NodeSet const& roots) { mRootNodes = roots; }
    void    setNodeEdges(NodeEdgeSet const& edges) { mNodeEdges = edges; }
    auto    getRootNode() const -> NodeSet const& { return mRootNodes; }
    auto    getNodeEdges() const -> NodeEdgeSet const& { return mNodeEdges; }
    void    dumpState(IPrinter* printer) const;
 private:
    NodeEdgeSet         mNodeEdges;
    NodeSet             mRootNodes;
};


/******************************************************************************
 *
 ******************************************************************************/
class NodeBuilderImpl;
class TopologyBuilderImpl;
class PipelineContextImpl
    : public PipelineContext
    , public INodeCallbackToPipeline
    , public std::enable_shared_from_this<PipelineContextImpl> {
 public:
    class InitFrameHandler;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
    mutable std::shared_timed_mutex         mRWLock;

 private:                                   // Configuration
    StreamConfig                            mStreamConfig;
    int32_t                                 mTraceLevel = 0;
    MINT32                                  mBGModeProp;
    std::shared_ptr<NodeActorMapT>          mConfigNodeActor;
    std::shared_ptr<ContextNodeMapT>        mNodeConfig;
    std::shared_ptr<PipelineConfig>         mpPipelineConfig;
    //
    std::shared_ptr<IPipelineFrameNumberGenerator>
                                            mpFrameNumberGenerator;
    std::shared_ptr<IPipelineDAG>           mpPipelineDAG;
    std::weak_ptr<IDispatcher>              mpDispatcher;
    std::shared_ptr<IDispatcher>            mpDispatcher_Default;
    std::weak_ptr<IPipelineCallback>        mPipelineCallback;
    std::shared_ptr<InFlightRequest>        mpInFlightRequest;
    //
    std::shared_ptr<IFrameBufferManager>    mFrameBufferManager;
    std::shared_ptr<IPipelineFrameStreamBufferProvider>
                                            mFrameStreamBufferProvider;
    std::shared_ptr<IPipelineFrameHalResultProcessor>
                                            mFrameHalResultProcessor;

 private:                                   // Async. Configuration
    mutable std::mutex                      mAsyncConfigLock;
    std::vector<std::future<int>>           mAsyncConfigFutures;

 private:                                   // Build Frames
    std::mutex                              mBuildFrameLock;

 private:                                  // Init. Frames
    std::atomic_uint32_t                    mConfigInitFrameCount{0};

    std::timed_mutex                        mInitFrameHandlerLock;
    std::shared_ptr<InitFrameHandler>       mInitFrameHandler;

 private:                                   // Frames
    std::timed_mutex                        mSubmitFrameLock;

    /**
     * Count up when every IPipelineContext::queue() is called.
     */
    std::atomic_uint32_t                    mFrameCountQueued{0};

    mutable std::mutex                      mEnqueLock;
    std::condition_variable                 mCondEnque;
    bool                                    mEnqueReady = false;

    mutable std::timed_mutex                mWaitLock;

    mutable std::mutex                      mLastFrameLock;
    std::weak_ptr<IPipelineFrame>           mpLastFrame;

 private:                                   // Request
    static constexpr uint32_t               BAD_REQUEST_NO =
                                                static_cast<uint32_t>(-1);

    std::atomic_uint32_t                    m1stRequestNo{BAD_REQUEST_NO};
    std::atomic_uint32_t                    mLastRequestNo{BAD_REQUEST_NO};
    std::shared_ptr<IPipelineDAG>           mpPreReqDAG;
    NodeEdgeSet                             mPreNodeEdges;
    NodeSet                                 mPreRootNodes;

 private:                                   // Flush
    /**
     *                     beginFlush           endFlush
     *                         |                   |
     *                         v                   v
     * requestNo: 0  1  2 | 3  3  3 | 4  4  4 | 5  5  5 |  6  7
     *   frameNo: 0  1  2 | 3  4  5 | 6  7  8 | 9 10 11 | 12 13
     *
     *            All requestNo <= 5 must be flushed.
     */
    mutable std::mutex                      mFlushLock;  // useless?
    std::atomic_uint32_t                    mFlushRequestNo{BAD_REQUEST_NO};
    std::atomic_bool                        mIsFlushing{false};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
    auto    waitUntilConfigDone(const char* szCallName) -> int;

 protected:
    auto    constructRequest(FrameBuilderImpl* pBuilder)
              -> std::shared_ptr<IPipelineFrame>;

 protected:
    auto    waitUntilInitFrameDrained() -> void;
    auto    waitUntilInitFrameDrainedAndDestroyInitFrameHandler() -> void;

 protected:
    auto    isNeededToFlush(
                std::shared_ptr<IPipelineFrame>const& frame) const -> bool;

    auto    kickRootNodes() -> void;

    auto    getFrameBufferManager() const
              -> std::shared_ptr<IFrameBufferManager>;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    static auto magicName() -> std::string { return std::string("PPLCTX"); }
    static auto cast(IPipelineContext* pContext)
                  -> std::shared_ptr<PipelineContextImpl>;

 public:        // Instanciaion.
    static auto make(const std::string& name)
                  -> std::shared_ptr<PipelineContextImpl>;
    virtual     ~PipelineContextImpl() = default;
    explicit    PipelineContextImpl(const std::string& name);

 public:    // Attributes
    auto    queryContextNode_unsafe(NodeId_T const nodeId) const
              -> std::shared_ptr<ContextNode>;
    auto    queryPipelineNode_unsafe(NodeId_T const nodeId) const
              -> std::shared_ptr<IPipelineNode>;

 public:    // Configuration Stage
    auto    updateStreamConfig(
                PipelineContextBuilderImpl const* pBuilder) -> int;
    auto    updateNodeConfig(NodeBuilderImpl const* pBuilder) -> int;
    auto    updateTopologyConfig(TopologyBuilderImpl const* pBuilder) -> int;
    auto    config(bool const isAsync, bool const isMultiThread,
                   bool const needCustomizeFrameNo) -> int;

 public:    // Request Stage
    auto    buildFrame(
                std::vector<FrameBuilderImpl*>const& builders)
              -> std::vector<std::shared_ptr<IPipelineFrame>>;

    auto    buildFrame(
                FrameBuilderImpl* builder)
              -> std::shared_ptr<IPipelineFrame>;

    auto    submitOneFrame(std::shared_ptr<IPipelineFrame>const& arg,
                const std::vector<NodeId_T>* rootsOrder) -> int;
    auto    sendFrame(std::shared_ptr<IPipelineFrame>const& frame,
                const std::vector<NodeId_T>* rootsOrder = nullptr) -> int;
    auto    sendFrameToRootNodes(
                std::shared_ptr<IPipelineFrame>const& frame,
                std::vector<std::shared_ptr<IPipelineNode>>* nodes)
              -> int;
    auto    waitEnqueReady(size_t NotEnqueSize) -> bool;
    auto    makePipelineFrame(
                     MakePipelineFrame const& arg,
                     std::shared_ptr<IPipelineDAG>& pPreReqDAG,
                     bool const& bIsRepeat) -> std::shared_ptr<IPipelineFrame>;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  INodeCallbackToPipeline Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    auto    onCallback(CallBackParams const& arg) -> void override;
    auto    onBeginConfigure() -> void override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  PipelineContext Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Instanciaion
    void    onLastStrongRef(const void* id) override;

 public:    // Request Stage
    auto    submitFrame(
                std::vector<std::shared_ptr<IPipelineFrame>> const& arg,
                const std::vector<NodeId_T>* rootsOrder)
              -> int override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPipelineContext Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Debugging
    auto    dumpState(
                IPrinter* printer,
                const std::vector<std::string>& options)
              -> void override;

 public:    // Attributes
    auto    getNativeName() const -> std::string override {
                return magicName();
            }
    auto    getNativeHandle() -> void* override { return this; }
    auto    queryINodeActor(NodeId_T const nodeId) const
              -> std::shared_ptr<INodeActor> override;

 public:    // Configuration Stage
    auto    setPipelineCallback(std::shared_ptr<IPipelineCallback> cb)
              -> int override;

    auto    setInitFrameCount(uint32_t count) -> void override;

    auto    beginConfigure() -> int override;
    auto    endConfigure(
                bool asyncConfig,
                bool isMultiThread,
                bool needCustomizeFrameNo)
              -> int override;

    auto    getDispatcher() const -> std::shared_ptr<IDispatcher> override;
    auto    setDispatcher(std::shared_ptr<IDispatcher> arg) -> void override;
    auto    getNodeCallback() ->
              std::weak_ptr<INodeCallbackToPipeline> override;

 public:    // Request Stage
    auto    kick(
                std::shared_ptr<IPipelineFrame>const& arg)
              -> int override;

    auto    beginFlush() -> int override;
    auto    endFlush() -> int override;

    auto    waitUntilDrained() -> int override;
    auto    waitUntilRootNodeDrained() -> int override;
    auto    waitUntilNodeDrained(NodeId_T const nodeId) -> int override;
    auto    flushNode(NodeId_T const nodeId) -> int override;
};


/******************************************************************************
 *
 ******************************************************************************/
struct config_pipeline {
    struct Params {
        // In
        ContextNodeMapT const*          pNodeConfig;
        PipelineConfig const*           pPipelineConfig;
        // Out
        IPipelineDAG*                   pDAG;
    };

    int operator()(Params const& rParams);
};


/******************************************************************************
 *
 ******************************************************************************/
auto
constructDAG(
    NodeSet const& rootNodes,
    NodeEdgeSet const& edges)
  -> std::shared_ptr<IPipelineDAG>;


struct collect_from_stream_config {
    struct Params {
        /********** in *********/
        FindImageStreamAttributeFunc    fFindImageStream;
        FindMetaStreamAttributeFunc     fFindMetaStream;
        std::set<StreamId_T> const*     pvImageStreamSet;
        std::set<StreamId_T> const*     pvMetaStreamSet;

        /********** out *********/
        ImageStreamInfoMapT*            pvAppImageStreamInfo;
        ImageStreamInfoMapT*            pvHalImageStreamInfo;
        MetaStreamInfoMapT*             pvAppMetaStreamInfo;
        MetaStreamInfoMapT*             pvHalMetaStreamInfo;
        MetaStreamInfoMapT*             pvHalPrivateMetaStreamInfo;
        ImageStreamInfoMapT*            pvHalPrivateImageStreamInfo;
    };
    //
    int operator()(Params const& rParams);
};


};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
#endif  // PIPELINE_PIPELINE_PIPELINECONTEXTIMPL_H_

