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
#ifndef PIPELINE_HWNODE_BASENODE_H_
#define PIPELINE_HWNODE_BASENODE_H_

#include <errno.h>

#include <memory>
#include <mutex>
#include <string>

#include "mtkcam-interfaces/pipeline/hwnode/NodeId.h"
#include "mtkcam-interfaces/pipeline/pipeline/IPipelineNode.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {

/******************************************************************************
 *
 ******************************************************************************/
class BaseNode : public virtual IPipelineNode {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:  ////                 Data Members.
  MINT32 mOpenId;
  IPipelineNode::NodeId_T mNodeId;
  std::string mNodeName;
  mutable std::mutex msyncLock;
  typedef unsigned int ModuleId;

 private:
  MINT32 mLogLevel;

 protected:  ////                 Operations.
  virtual MERROR ensureMetaBufferAvailable_(
      MUINT32 const frameNo,
      StreamId_T const streamId,
      IStreamBufferSet& rStreamBufferSet,
      std::shared_ptr<IMetaStreamBuffer>& rpStreamBuffer,
      MBOOL acquire = MTRUE);

  virtual MERROR ensureImageBufferAvailable_(
      MUINT32 const frameNo,
      StreamId_T const streamId,
      IStreamBufferSet& rStreamBufferSet,
      std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
      MBOOL acquire = MTRUE);

  virtual MVOID onDispatchFrame(std::shared_ptr<IPipelineFrame> const& pFrame);

  virtual MERROR setNodeCallBack(
      std::shared_ptr<INodeCallbackToPipeline> pCallback);

  virtual MERROR kick();

  virtual MERROR flush(std::shared_ptr<IPipelineFrame> const& pFrame);

  virtual MERROR triggerdb(TriggerDB const& arg);

  virtual std::string getStatus();

  virtual auto    lockNode() -> void { msyncLock.lock(); }

  virtual auto    unlockNode() -> void { msyncLock.unlock(); }

 public:  ////                    Operations.
  BaseNode();
  virtual ~BaseNode() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IPipelineNode Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                    Attributes.
  virtual MINT32 getOpenId() const;

  virtual IPipelineNode::NodeId_T getNodeId() const;

  virtual char const* getNodeName() const;
};

};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_BASENODE_H_
