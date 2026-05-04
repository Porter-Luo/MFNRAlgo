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

#ifndef PIPELINE_PIPELINE_PIPELINECONTEXTBUILDERIMPL_H_
#define PIPELINE_PIPELINE_PIPELINECONTEXTBUILDERIMPL_H_
//
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContextBuilder.h>

#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "PipelineContextImpl.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
 *
 ******************************************************************************/
class NodeBuilderImpl;
class PipelineContextBuilderImpl : public IPipelineContextBuilder {
 public:
  using PipelineContextImplT = PipelineContextImpl;
  using PipelineContextImplPtrT = std::shared_ptr<PipelineContextImplT>;

 protected:
  PipelineContextImplPtrT           mPipelineContextImpl;

 public:            // Data Members (accessible by PipelineContextImplT)
  std::shared_ptr<IFrameBufferManager> mFrameBufferManager;
  std::shared_ptr<std::vector<std::set<StreamId_T>>>
                                    mPoolSharedStreams;
  std::vector<ImageStream>          mImageStreams;
  std::vector<MetaStream>           mMetaStreams;

 public:
  auto  makePipelineContext(const std::string& name)
          -> IPipelineContextT override;

  auto  setPipelineContext(IPipelineContextT pContext) -> bool override;

  auto  setFrameBufferManager(
          std::shared_ptr<IFrameBufferManager> const& pFbm) -> void override;

  auto  setPoolSharedStreams(
          std::shared_ptr<std::vector<std::set<StreamId_T>>> const& arg)
          -> void override;
  auto  addStream(ImageStream const& s) -> void override;
  auto  addStream(MetaStream const& s) -> void override;
  auto  buildStreams() -> bool override;

  auto  makeNodeBuilder() -> std::unique_ptr<NodeBuilder> override;
  auto  makeTopologyBuilder() -> std::unique_ptr<TopologyBuilder> override;
};


/******************************************************************************
 *
 ******************************************************************************/
class NodeBuilderImpl : public IPipelineContextBuilder::NodeBuilder {
 public:
  using PipelineContextImplPtrT
          = PipelineContextBuilderImpl::PipelineContextImplPtrT;
 protected:
  PipelineContextImplPtrT           mPipelineContextImpl;

 public:        // Data Members (accessible by PipelineContextImplT)
  std::shared_ptr<ContextNode>      mContextNode;

  std::map<StreamId_T, uint64_t>    mOverrideUsages;

 public:
  explicit NodeBuilderImpl(PipelineContextImplPtrT const& pPipelineContext);

  auto  build() const -> bool override;
  auto  setNode(std::shared_ptr<INodeActor> pNode) -> void override;
  auto  setStream(
          EStreamType type,
          std::set<StreamId_T>&& streams) -> void override;
  auto  overrideImageStreamUsage(
          StreamId_T streamId,
          uint64_t bufUsage) -> void override;
};


/******************************************************************************
 *
 ******************************************************************************/
class TopologyBuilderImpl : public IPipelineContextBuilder::TopologyBuilder {
 public:
  using PipelineContextImplPtrT
          = PipelineContextBuilderImpl::PipelineContextImplPtrT;
 protected:
  PipelineContextImplPtrT           mPipelineContextImpl;

 public:        // Data Members (accessible by PipelineContextImplT)
  NodeSet       mRootNodes;
  NodeEdgeSet   mNodeEdges;

 public:
  explicit TopologyBuilderImpl(PipelineContextImplPtrT const& pPipelineContext);

  auto  build() const -> bool override;
  auto  setRoots(NodeSet const& roots) -> void override;
  auto  setEdges(NodeEdgeSet const& edges) -> void override;
};


};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
#endif  // PIPELINE_PIPELINE_PIPELINECONTEXTBUILDERIMPL_H_

