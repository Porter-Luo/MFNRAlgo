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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_DEPTHMAPPIPENODE_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_DEPTHMAPPIPENODE_H_

#include <condition_variable>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"

#include "CamNodeULog.h"
#include "CamThreadNode.h"

#include "5.5/DataStorage.h"
#include "5.5/DepthMapRequest.h"
#include "5.5/DepthMapPipeUsage.h"
#include "5.5/DepthMapPipeUtils.h"
#include "5.5/flowOption/DepthMapFlowOption.h"

#include "mtkcam-core/feature/featurePipe/DataExchangeMgr.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class DepthMapFlowOption;
class CookieStore;

struct PipeNodeConfigs {
  PipeNodeConfigs(const std::shared_ptr<DepthMapFlowOption>& flowOption,
                  const DepthMapPipeUsage& pipeUsage)
      : m_flow_option(flowOption),
        m_pipe_usage(pipeUsage) {}

  PipeNodeConfigs() = delete;

  const std::shared_ptr<DepthMapFlowOption>& m_flow_option;
  const DepthMapPipeUsage& m_pipe_usage;
};

// Use this to notify the status
class NodeSignal {
 public:
  NodeSignal();
  virtual ~NodeSignal();

 public:
  enum Signal {};

  enum Status {
    STATUS_IN_FLUSH = 0x01 << 0,
    STATUS_IN_ERROR = 0x01 << 1,
  };

  MVOID setStatus(Status status);
  MVOID clearStatus(Status status);
  MBOOL getStatus(Status status);

 private:
  std::mutex mMutex;
  std::condition_variable mCondition;
  MUINT32 mSignal;
  MUINT32 mStatus;
};

// Data handler for depthmap pipe node
class DepthMapDataHandler : virtual public NSFeaturePipe::CamNodeULogHandler {
 public:
  using DataID = DepthMapPipeDataID;
  DepthMapDataHandler() {}
  virtual ~DepthMapDataHandler() {}

 public:
  virtual MBOOL onData(DataID, const RequestPtr&) { return MFALSE; }
  // virtual MBOOL onDump(DataID, const RequestPtr&) { return MFALSE; }

  static const char* ID2Name(DataID);
};

// nodes inside the depthmap pipe
class DepthMapPipeNode
    : public DepthMapDataHandler,
      public NSFeaturePipe::CamThreadNode<DepthMapDataHandler> {
 public:
  using Graph_T = NSFeaturePipe::CamGraph<DepthMapPipeNode>;
  using Handler_T = DepthMapDataHandler;

 public:
  DepthMapPipeNode() = delete;
  DepthMapPipeNode(const char* name,
                   const NodeID_T& nodeID,
                   const PipeNodeConfigs& config);

  virtual ~DepthMapPipeNode();

 protected:
  virtual MBOOL onInit() { return MTRUE; }
  virtual MBOOL onUninit() { return MTRUE; }
  virtual MBOOL onThreadStart() { return MTRUE; }
  virtual MBOOL onThreadStop() { return MTRUE; }
  virtual MBOOL onThreadLoop() = 0;

 protected:
  // dump buffer
  bool onDump(DataID id, const RequestPtr& data);
  bool onNddDump(DataID id, const RequestPtr& data);
  // system trace for request enter/exit module
  void markNodeEnter(const RequestPtr& data) const;
  void markNodeExit(const RequestPtr& data) const;

 public:
  bool handleData(DataID id, const RequestPtr& data);
  bool handleDump(DataID id, const RequestPtr& data);
  bool handleNddDump(DataID id, const RequestPtr& data);
  bool handleDataAndDump(DataID id, const RequestPtr& data);

  NodeID_T getNodeId() const { return m_node_id; }

  void setNodeSignal(const std::shared_ptr<NodeSignal>& pSignal) {
    mpNodeSignal = pSignal;
  }
  void setDepthStorage(const std::shared_ptr<DepthInfoStorage>& pStorage) {
    m_depth_storage = pStorage;
  }

  void setDataExchangeMgr(
      const std::shared_ptr<TrackingDepthDataExMgr>& pDataExMgr) {
    mpDataExMgr = pDataExMgr;
  }

 protected:
  bool copyToExtBuffer(mcam::IImageBuffer* pSrcBuffer,
                       const RequestPtr& data,
                       const BufferID_T& bufferID);

  bool onHandle3rdPartyFlowDone(const RequestPtr& data);

  bool __rotateBuffer(mcam::IImageBuffer* pSrcBuffer,
                      mcam::IImageBuffer* pDstBuffer,
                      const ENUM_ROTATION& rotation);
  bool __mapOutputOnFlowType(const RequestPtr& data,
                             DataID& directDataID,
                             DataID& queuedDataID,
                             BufferID_T& bufferID) const;
  BufferID_T __queryDepthBID(const RequestPtr& data) const;

 protected:
  // check NodeID and DataID are allowed to dump
  virtual bool checkToDump(const DataID id);
  // check if the node should be bypassed or not
  // only work with power-mearsuring purpose
  virtual void initBypassMode();
  virtual bool isBypassMode() const;

 protected:
  // pipe usage
  const DepthMapPipeUsage& m_pipe_usage;
  // power measuring to bypass node's hw/sw stage
  bool m_is_bypassed = false;
  // flow option instance
  std::shared_ptr<DepthMapFlowOption> m_flow_option = nullptr;
  // node signal
  std::shared_ptr<NodeSignal> mpNodeSignal = nullptr;
  // data storage
  std::shared_ptr<DepthInfoStorage> m_depth_storage = nullptr;
  // data exchange manager
  std::shared_ptr<TrackingDepthDataExMgr> mpDataExMgr = nullptr;
  // node id
  const NodeID_T m_node_id;
  // Dump hint, for generating dump path
  TuningUtils::FILE_DUMP_NAMING_HINT m_dump_hint;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_DEPTHMAPPIPENODE_H_
