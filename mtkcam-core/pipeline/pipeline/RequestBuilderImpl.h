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

#ifndef PIPELINE_PIPELINE_REQUESTBUILDERIMPL_H_
#define PIPELINE_PIPELINE_REQUESTBUILDERIMPL_H_
//
#include <array>
#include <bitset>
#include <map>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/pipeline/pipeline/IPipelineContextBuilder.h"
#include "mtkcam-interfaces/pipeline/pipeline/IPipelineNode.h"
#include "mtkcam-interfaces/pipeline/pipeline/Types.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
 *
 ******************************************************************************/
class FrameBuilderImpl
    : public IFrameBuilder {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definition
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    using IOMaps = IPipelineFrame::IOMaps;
    using NodeIOMapsT = std::map<NodeId_T, IOMaps>;
    using NodeIOStreamsT =
            std::map<NodeId_T, std::array<std::shared_ptr<StreamIdSets>, 2>>;
    using ImageStreamInfoMapT =
            std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamInfo>>;
    using ImageStreamBufferMapsT =
            std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamBuffer>>;
    using MetaStreamBufferMapsT =
            std::unordered_map<StreamId_T, std::shared_ptr<IMetaStreamBuffer>>;
    using AppImageStreamBufferMapsT =
            std::unordered_map<
                StreamId_T,
                std::pair<std::shared_ptr<IImageStreamInfo>,
                          std::shared_ptr<IImageStreamBuffer>>>;

 public:
    enum {
        // TODO(MTK): optimization
        FLAG_NO_CHANGE          = 0x0,
        FLAG_FIRSTTIME          = 0x1,
        FLAG_IOMAP_CHANGED      = 0x2,
        FLAG_NODEEDGE_CHANGED   = 0x4,
        FLAG_CALLBACK_CHANGED   = 0x8,
        FLAG_REPLACE_STREAMINFO = 0x16,
    };

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    uint32_t                    mFlag{FLAG_FIRSTTIME};
    //
    std::shared_ptr<void>       mUserData;
    uint32_t                    mRequestNo = 0;
    uint32_t                    mFrameNo = -1;  // -1 = uninit
    int32_t                     mRepeatingType = eRepeatingNone;
    RequestSensorIdInfo         mSensorIdInfo;
    //
    NodeIOMapsT                 mNodeIOMaps;
    NodeIOStreamsT              mNodeIOStreams;
    //
    NodeEdgeSet                 mNodeEdges;
    NodeSet                     mRootNodes;
    bool                        mbReprocessFrame{false};
    std::map<int32_t, std::vector<TimestampT>>
                                mReprocessTimestamps;
    //
    ImageStreamInfoMapT         mReplacingInfos;
    //
    // one-shot, should be cleared after build a request.
    AppImageStreamBufferMapsT   mStreamBuffers_AppImage;
    ImageStreamBufferMapsT      mStreamBuffers_HalImage;
    MetaStreamBufferMapsT       mStreamBuffers_AppMeta;
    MetaStreamBufferMapsT       mStreamBuffers_HalMeta;

    // physical camera setting
    std::vector<int32_t>        mvPhysicalCameraSetting;

    std::shared_ptr<TrackFrameResultParams const>
                                mTrackFrameResultParams;

    std::bitset<ENABLED_FLAG_END>   mEnabledFlags{0};

    GroupFrameTypeT             mGroupFrameType{GroupFrameTypeT::MAIN};

    BatchInfoT                  mBatchInfo;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Operations
    auto    setFlag(uint32_t flag) -> void { mFlag |= flag; }
    auto    clearFlag() -> void { mFlag = 0; }
    auto    getFlag(uint32_t flag) const -> bool { return mFlag & flag; }

 public:    // Operations
    auto    onRequestConstructed() -> void;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IFrameBuilder Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Operations
    auto    dumpState(IPrinter* printer) -> void override;

 public:    // Access
    auto    getRequestNo() const -> uint32_t override { return mRequestNo; }
    auto    setRequestNo(uint32_t requestNo) -> void override;
    auto    setRepeatingType(int32_t type) -> void override;
    auto    setSensorIdInfo(RequestSensorIdInfo info) -> void override;

    auto    getFrameNo() const -> uint32_t override { return mFrameNo; }
    auto    setFrameNo(uint32_t frameNo) -> void override;

    auto    getReprocessFrame() const -> bool override {
                return mbReprocessFrame;
            }
    auto    setReprocessFrame(bool const isReprocessFrame) -> void override;

    auto    setReprocessTimestamps(
                std::vector<TimestampT>&& timestamps,
                int32_t sensorId) -> void override;

    auto    setIOMap(
                NodeId_T const nodeId,
                IOMapSet const& imageIOMap,
                IOMapSet const& metaIOMap)
              -> void override;

    auto    getRootNode() const -> NodeSet const& override {
                return mRootNodes;
            }
    auto    setRootNode(NodeSet const& roots) -> void override;

    auto    getNodeEdges() const -> NodeEdgeSet const& override {
                return mNodeEdges;
            }
    auto    setNodeEdges(NodeEdgeSet const& edges) -> void override;

    auto    replaceStreamInfo(
                StreamId_T const streamId,
                std::shared_ptr<IImageStreamInfo> pStreamInfo)
              -> void override;

    /* provide stream buffer if existed */
    auto    setAppImageStreamBuffer(
                StreamId_T const streamId,
                std::shared_ptr<IImageStreamInfo> pStreamInfo,
                std::shared_ptr<IImageStreamBuffer> buffer)
              -> void override;

    auto    setAppImageStreamBuffer(
                StreamId_T const streamId,
                std::shared_ptr<IImageStreamBuffer> buffer)
              -> void override;

    auto    setHalImageStreamBuffer(
                StreamId_T const streamId,
                std::shared_ptr<IImageStreamBuffer> buffer)
              -> void override;

    auto    getAppMetaStreamBuffers(MetaStreamBufferSetT* out) const
              -> void override;
    auto    setAppMetaStreamBuffer(
                StreamId_T const streamId,
                std::shared_ptr<IMetaStreamBuffer> buffer) -> void override;

    auto    getHalMetaStreamBuffers(MetaStreamBufferSetT* out) const
              -> void override;
    auto    setHalMetaStreamBuffer(
                StreamId_T const streamId,
                std::shared_ptr<IMetaStreamBuffer> buffer) -> void override;

    auto    getEnabled(uint32_t which) const -> bool override {
                return mEnabledFlags.test(which);
            }
    auto    setEnabled(uint32_t which, bool enabled) -> void override {
                mEnabledFlags.set(which, enabled);
            }

    auto    getGroupFrameType() const -> GroupFrameTypeT override {
                return mGroupFrameType;
            }
    auto    setGroupFrameType(GroupFrameTypeT type) -> void override {
                mGroupFrameType = type;
            }

    auto    getBatchInfo() const -> BatchInfoT  override { return mBatchInfo; }
    auto    setBatchInfo(BatchInfoT const& arg) -> void override {
                mBatchInfo = arg;
            }

    auto    setUserData(std::shared_ptr<void> arg)
              -> void override {
              mUserData = arg;
            }

    auto    setTrackFrameResultParams(
                std::shared_ptr<TrackFrameResultParams const>const& arg)
              -> void override;
};


/******************************************************************************
 *
 ******************************************************************************/
class RequestBuilderImpl : public IRequestBuilder {
 public:    // Operations
    auto    build(
                std::shared_ptr<IPipelineContext> pPipelineContext,
                std::vector<FrameBuilderT>const& builders)
              -> std::vector<PipelineFrameT> override;

    auto    build(
                std::shared_ptr<IPipelineContext> pPipelineContext,
                FrameBuilderT const& builder)
              -> PipelineFrameT override;
};


/******************************************************************************
 *
 ******************************************************************************/
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
#endif  // PIPELINE_PIPELINE_REQUESTBUILDERIMPL_H_

