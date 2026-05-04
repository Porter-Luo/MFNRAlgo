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

#define LOG_TAG "mtkcam-ppl_builder"
//
#include <memory>
#include <set>
#include <string>
#include <vector>
#include <utility>
//
#include "PipelineContextBuilderImpl.h"
#include "MyUtils.h"
//
CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);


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


namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
 *
 ******************************************************************************/
auto
IPipelineContextBuilder::
make() -> std::shared_ptr<IPipelineContextBuilder> {
    return std::make_shared<PipelineContextBuilderImpl>();
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextBuilderImpl::
makePipelineContext(const std::string& name) -> IPipelineContextT {
    auto manager = IPipelineContextManager::get();
    MY_LOGF_IF(manager == nullptr, "Bad IPipelineContextManager");
    return manager->create(name);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextBuilderImpl::
setPipelineContext(IPipelineContextT pContext) -> bool {
    auto pPipelineContext = PipelineContextImpl::cast(pContext.get());
    if ( pPipelineContext == nullptr ) {
        MY_LOGE("Bad PipelineContextImpl::cast(%p)", pContext.get());
        return false;
    }

    mPipelineContextImpl = pPipelineContext;
    return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextBuilderImpl::
setFrameBufferManager(
    std::shared_ptr<IFrameBufferManager> const& pFbm) -> void {
    mFrameBufferManager = pFbm;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextBuilderImpl::
setPoolSharedStreams(
    std::shared_ptr<std::vector<std::set<StreamId_T>>> const& arg) -> void {
    mPoolSharedStreams = arg;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextBuilderImpl::
addStream(ImageStream const& s) -> void {
    mImageStreams.push_back(s);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextBuilderImpl::
addStream(MetaStream const& s) -> void {
    mMetaStreams.push_back(s);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextBuilderImpl::
buildStreams() -> bool {
    if ( mPipelineContextImpl != nullptr ) {
        int err = mPipelineContextImpl->updateStreamConfig(this);
        return (err == 0);
    }

    return false;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextBuilderImpl::
makeNodeBuilder() -> std::unique_ptr<NodeBuilder> {
    if ( mPipelineContextImpl == nullptr ) {
        MY_LOGE("Bad PipelineContext");
        return nullptr;
    }

    return std::make_unique<NodeBuilderImpl>(mPipelineContextImpl);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextBuilderImpl::
makeTopologyBuilder() -> std::unique_ptr<TopologyBuilder> {
    if ( mPipelineContextImpl == nullptr ) {
        MY_LOGE("Bad PipelineContext");
        return nullptr;
    }

    return std::make_unique<TopologyBuilderImpl>(mPipelineContextImpl);
}


/******************************************************************************
 *
 ******************************************************************************/
NodeBuilderImpl::
NodeBuilderImpl(PipelineContextImplPtrT const& pPipelineContext)
    : mPipelineContextImpl(pPipelineContext)
    , mContextNode(std::make_shared<ContextNode>()) {
    MY_LOGF_IF(mContextNode == nullptr, "Bad ContextNode");
}


/******************************************************************************
 *
 ******************************************************************************/
auto
NodeBuilderImpl::
build() const -> bool {
    if (mContextNode == nullptr) {
        MY_LOGE("Bad ContextNode");
        return false;
    }

    if (mContextNode->getIMetaStreams().empty()
     && mContextNode->getIImageStreams().empty()) {
        MY_LOGE("Empty input streams");
        return false;
    }

    if (mContextNode->getOMetaStreams().empty()
     && mContextNode->getOImageStreams().empty()) {
        MY_LOGE("Empty output streams");
        return false;
    }

    if ( mPipelineContextImpl != nullptr ) {
        int err = mPipelineContextImpl->updateNodeConfig(this);
        return (err == 0);
    }

    return false;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
NodeBuilderImpl::
setNode(std::shared_ptr<INodeActor> pNodeActor) -> void {
    mContextNode->setNodeActor(pNodeActor);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
NodeBuilderImpl::
setStream(
    EStreamType type,
    std::set<StreamId_T>&& streams) -> void {
    switch (type) {
    case eSTREAMTYPE_IMAGE_OUT:
        mContextNode->setOImageStreams(std::move(streams));
        break;

    case eSTREAMTYPE_IMAGE_IN:
        mContextNode->setIImageStreams(std::move(streams));
        break;

    case eSTREAMTYPE_META_OUT:
        mContextNode->setOMetaStreams(std::move(streams));
        break;

    case eSTREAMTYPE_META_IN:
        mContextNode->setIMetaStreams(std::move(streams));
        break;

    default:
        MY_LOGF("Bad type:%#x", type);
        break;
    }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
NodeBuilderImpl::
overrideImageStreamUsage(
    StreamId_T streamId,
    uint64_t bufUsage) -> void {
    mOverrideUsages[streamId] = bufUsage;
}


/******************************************************************************
 *
 ******************************************************************************/
TopologyBuilderImpl::
TopologyBuilderImpl(PipelineContextImplPtrT const& pPipelineContext)
    : mPipelineContextImpl(pPipelineContext) {
}


/******************************************************************************
 *
 ******************************************************************************/
auto
TopologyBuilderImpl::
build() const -> bool {
    if (mRootNodes.empty()) {
        MY_LOGE("No root nodes");
        return false;
    }

    if (mNodeEdges.empty()) {
        MY_LOGW("No edges");
    }

    if ( mPipelineContextImpl != nullptr ) {
        int err = mPipelineContextImpl->updateTopologyConfig(this);
        return (err == 0);
    }

    return false;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
TopologyBuilderImpl::
setRoots(NodeSet const& roots) -> void {
    mRootNodes = roots;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
TopologyBuilderImpl::
setEdges(NodeEdgeSet const& edges) -> void {
    mNodeEdges = edges;
}


};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

