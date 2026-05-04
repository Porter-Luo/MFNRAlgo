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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPREQUEST_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPREQUEST_H_

#include <memory>
#include <list>
#include <unordered_map>
#include <mutex>
#include <utility>
#include <vector>
#include <string>

#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"
#include "CamNodeULog.h"
#include "WaitQueue.h"

#include "6.0/DepthMapPipeType.h"
#include "6.0/DepthMapPipeTimer.h"
#include "6.0/DepthMapPipeUsage.h"
#include "6.0/bufferPoolMgr/BaseBufferHandler.h"
#include "6.0/sensorData/SensorDataMgr.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

// forward declaration to save compile time
class BufferConfig;
class BaseBufferHandler;
class LoopBufferMgr;
class SensorDataMgr;

class DepthMapRequest : public std::enable_shared_from_this<DepthMapRequest> {
 private:
  // must allocate extParam before everything else
  const std::shared_ptr<FeaturePipeParam> m_ext_param;
  // pipe usage (alias member)
  const DepthMapPipeUsage& m_pipe_usage;

 public:
  // Define per-frame callback type
  enum eCBControl {
    WAIT_FG_FLOW,
    WAIT_BG_FLOW,
    WAIT_EXT_BUF_REL_DEPTH,
    WAIT_EXT_BUF_REL_FE,
    WAIT_TOTAL
  };
  class CBInfo {
   public:
    CBInfo() {}
    CBInfo(const FeaturePipeParam::eResultMsg& msg,
           const std::bitset<WAIT_TOTAL>& rule)
        : m_cb_msg(msg),
          m_cb_rule(rule) {}
    virtual ~CBInfo() {}

    bool isFGFlow() const { return m_cb_rule.test(WAIT_FG_FLOW); }
    bool isBGFlow() const { return m_cb_rule.test(WAIT_BG_FLOW); }
    bool isExtBufRelFlow() const {
                            return m_cb_rule.test(WAIT_EXT_BUF_REL_DEPTH) &&
                                   m_cb_rule.test(WAIT_EXT_BUF_REL_FE); }
    auto getCBMsg() const { return m_cb_msg; }

   private:
    FeaturePipeParam::eResultMsg m_cb_msg = FeaturePipeParam::RESULT_INVALID;
    std::bitset<WAIT_TOTAL> m_cb_rule;
  };

  // Define per-frame flow type
  enum eFlowControl {
    FLOW_NORMAL,
    FLOW_SLANT,
    FLOW_INVALID
  };
  // Define per-frame request path
  class PathAttribute {
   public:
    PathAttribute(const eFlowControl& flowControl,
                  const float& groupKey,
                  const bool& isQueuedDepth,
                  const bool& isSkipDepth,
                  const bool& isFEFMTrigger,
                  const bool& isSmoothDepth,
                  const bool& isMEAIDepth,
                  const bool& isDpeP4,
                  const bool& isMasterOIS,
                  const bool& isSlaveOIS,
                  const CBInfo& cbInfo)
        : m_flow_control(flowControl),
          m_group_key(groupKey),
          m_is_queued_depth(isQueuedDepth),
          m_is_skip_depth(isSkipDepth),
          m_is_fefm_trigger(isFEFMTrigger),
          m_is_smooth_depth(isSmoothDepth),
          m_is_me_aidepth(isMEAIDepth),
          m_is_dpe_p4(isDpeP4),
          m_is_master_ois(isMasterOIS),
          m_is_slave_ois(isSlaveOIS),
          m_cb_info(cbInfo) {}

    PathAttribute() = default;

   public:
    bool __isNormal() const { return m_flow_control == FLOW_NORMAL; }
    bool __isSlant() const { return m_flow_control == FLOW_SLANT; }
    bool __isQueuedDepth() const { return m_is_queued_depth; }
    float __getGroupKey() const { return m_group_key; }
    bool __isSkipDepth() const { return m_is_skip_depth; }
    bool __isFEFMTrigger() const { return m_is_fefm_trigger; }
    bool __isSmoothDepth() const { return m_is_smooth_depth; }
    bool __isMEAIDepth() const { return m_is_me_aidepth; }
    bool __isDpeP4() const { return m_is_dpe_p4; }
    bool __isMasterOIS() const { return m_is_master_ois; }
    bool __isSlaveOIS() const { return m_is_slave_ois; }

    bool __isFGFlow() const { return m_cb_info.isFGFlow(); }
    bool __isBGFlow() const { return m_cb_info.isBGFlow(); }
    bool __isExtBufRelFlow() const { return m_cb_info.isExtBufRelFlow(); }
    auto __getCBMsg() const { return m_cb_info.getCBMsg(); }

   private:
    eFlowControl m_flow_control = FLOW_NORMAL;
    float m_group_key = 1.0f;
    bool m_is_queued_depth = false;
    bool m_is_skip_depth = false;
    bool m_is_fefm_trigger = false;
    bool m_is_smooth_depth = false;
    bool m_is_me_aidepth = false;
    bool m_is_dpe_p4 = false;
    bool m_is_master_ois = false;
    bool m_is_slave_ois = false;
    CBInfo m_cb_info;
  };
  // Copy hal metadata to prevent timeing issue
  struct InternalMetadata {
    std::shared_ptr<IMetadata> m_in_app = nullptr;
    std::shared_ptr<IMetadata> m_in_hal1 = nullptr;
    std::shared_ptr<IMetadata> m_in_hal2 = nullptr;
    std::shared_ptr<IMetadata> m_in_p1_ret = nullptr;
    std::shared_ptr<IMetadata> m_out_app = nullptr;
    std::shared_ptr<IMetadata> m_out_hal = nullptr;
  };

  DepthMapRequest(const std::shared_ptr<FeaturePipeParam>& extParam,
                  const DepthMapPipeUsage& pipeUsage,
                  const std::shared_ptr<BaseBufferHandler>& handler,
                  const std::shared_ptr<BufferConfig>& bufferConfig,
                  const std::shared_ptr<LoopBufferMgr>& loopMgr,
                  const std::shared_ptr<SensorDataMgr>& dataMgr,
                  const bool& isPowerSaving);

  DepthMapRequest() = delete;

  virtual ~DepthMapRequest();

 public:
  // decide per-frame request path
  bool calculatePath();

  bool unRegisterExtBufferUser(DepthMapPipeNode* const user);
  bool launchExtCallback(const FeaturePipeParam::eResultMsg& msg) const;

  // check buffer is in extParam or not
  bool getExtBuffer(const BufferID_T& id,
                    mcam::IImageBuffer*& buffer, MRect& crop) const;
  bool getExtMeta(const BufferID_T& id, IMetadata*& meta) const;

  bool isExtBuffer(const BufferID_T& id) const;

  // getter for requestNo/frameNo/masterID/slaveID
  uint32_t getRequestNo() const { return m_req_no; }
  uint32_t getFrameNo() const { return m_frame_no; }
  uint32_t getMasterID() const { return m_master_id; }
  uint32_t getSlaveID() const { return m_slave_id; }
  int64_t getFrameTS(const uint32_t sensorID) const;

  // set dump/odt property
  void setDumpProperty(const uint32_t& start,
                       const uint32_t& count,
                       const bool& needNdd,
                       const bool& allowDump);
  bool needDump() const;
  bool needNddDump() const;
  bool dump(const DataID_T& dataID,
            const char* dataName,
            const NodeID_T& nodeID,
            const char* nodeName,
            TuningUtils::FILE_DUMP_NAMING_HINT* const dumpHint,
            const uint32_t& depthdelay);
  bool dumpNdd(const DataID_T& dataID,
               const char* dataName,
               const NodeID_T& nodeID,
               const char* nodeName);

  // path ( path hint is legal only after calculatePath() )
  bool isSlant() const { return m_path_hint.__isSlant(); }
  int32_t getModuleRot() const { return m_ext_param->m_module_rot; }
  float getGroupKey() const { return m_path_hint.__getGroupKey(); }
  float getPvCropRatio() const { return 1.0f/m_zoom_ratio; }
  bool isQueuedDepth() const { return m_path_hint.__isQueuedDepth(); }
  bool isSkipDepth() const { return m_path_hint.__isSkipDepth(); }
  bool isFEFMTrigger() const { return m_path_hint.__isFEFMTrigger(); }
  bool isSmoothDepth() const { return m_path_hint.__isSmoothDepth(); }
  bool isMEAIDepth() const { return m_path_hint.__isMEAIDepth(); }
  bool isDpeP4() const { return m_path_hint.__isDpeP4(); }
  bool isMasterOIS() const { return m_path_hint.__isMasterOIS(); }
  bool isSlaveOIS() const { return m_path_hint.__isSlaveOIS(); }
  bool isOISReady(const uint32_t sensorID) const;
  eOisSyncStatus getOISStatus(const uint32_t sensorID) const;
  bool isFullPack() const { return m_ext_param->m_is_full_pack; }
  bool isPowerSaving() const { return m_power_saving_flag; }
  bool isFGFlow() const { return m_path_hint.__isFGFlow(); }
  bool isBGFlow() const { return m_path_hint.__isBGFlow(); }
  bool isExtBufRelFlow() const { return m_path_hint.__isExtBufRelFlow(); }
  auto getCBMsg() const { return m_path_hint.__getCBMsg(); }

  // release resource
  bool onProcessDone(DepthMapPipeNode* const user) const;
  bool flush() const;

  // get BufferHandler
  std::shared_ptr<BaseBufferHandler> getBufferHandler() const;

  // request enque order
  uint64_t getRequestOrder() const { return s_serial_num; }

  // ULog
  static NSCam::Utils::ULog::RequestTypeId getULogRequestTypeId() {
    return NSCam::Utils::ULog::REQ_DEPTH_REQUEST;
  }
  NSCam::Utils::ULog::RequestSerial getULogRequestSerial() const {
    return getRequestNo();
  }

  std::shared_ptr<DepthMapRequest> getPtr() { return shared_from_this(); }

 private:
  eFlowControl __decideFlowControl() const;
  float __decideGroupKey() const;
  bool __decideQueueDepth() const;
  bool __decideSkipDepth() const;
  bool __decideTriggerFEFM() const;
  bool __decideSmoothDepth() const;
  bool __decideMEAIDepth() const;
  bool __decideDpeP4() const;
  bool __decideMasterOIS() const;
  bool __decideSlaveOIS() const;
  bool __decideOISStatus(const uint32_t sensorID) const;
  CBInfo __decideRequestCBRule() const;

  bool __registerExtBufferUser();

  // copy external meta data
  bool __copyExtMetaData();
  // copy zoom ratio from meta
  bool __copyExtZoomRatio();
  // copy p1Info from imagebuffer
  bool __copyExtP1Info();

 public:
  // timer to record the entire process
  DepthMapPipeTimer m_timer;
  // N3D stage
  eN3D_Stage m_n3d_stage = N3D_STAGE_GPU_WARPING;
  // Internal Meta Buffer
  InternalMetadata m_internal_meta;
  // Zoom Ratio meta
  float m_zoom_ratio = 1.0f;
  // F0 P1 Crop
  MRect m_master_p1_crop = MRect();
  MSize m_master_p1_out_size = MSize();
  MRect m_slave_p1_crop = MRect();
  MSize m_slave_p1_out_size = MSize();
  // OIS status. Key->sensor id
  mutable std::mutex m_ois_status_lock;
  mutable std::unordered_map<uint32_t, eOisSyncStatus> m_ois_status_map;
  //
  std::vector<uint32_t> m_hwgf_reg;

 private:
  const uint32_t m_req_no;
  const uint32_t m_frame_no;
  const uint32_t m_master_id;
  const uint32_t m_slave_id;

  // path attribute
  PathAttribute m_path_hint;

  // power saving flag
  const bool m_power_saving_flag;

  // buffer handler
  std::shared_ptr<BaseBufferHandler> m_buffer_handler = nullptr;

  // sensor data manager
  std::shared_ptr<SensorDataMgr> m_sensor_data_mgr = nullptr;

  // serial number
  static uint64_t s_serial_num;

  // external buffer registry
  enum eExtBufferType {
    EXT_BUF_TYPE_DEPTH,
    EXT_BUF_TYPE_FE,
    EXT_BUF_TYPE_INVALID
  };
  struct hash_pair {
    template <class T1, class T2>
    size_t operator()(const std::pair<T1, T2>& p) const {
      auto hash1 = std::hash<T1>{}(p.first);
      auto hash2 = std::hash<T2>{}(p.second);
      return (hash1 << 16) | hash2;
    }
  };
  std::mutex m_ext_buf_lock;
  typedef std::unordered_map<std::pair<NodeID_T, BufferID_T>, eExtBufferType,
                             hash_pair> NodeBufMap;
  typedef NodeBufMap::value_type MapEntry;
  NodeBufMap m_ext_buffer_registry;

  bool m_ext_buf_depth_released = false;
  bool m_ext_buf_fe_released = false;
  // dump
  bool m_need_dump = false;
  bool m_need_ndd_dump = false;
};
using RequestPtr = std::shared_ptr<DepthMapRequest>;

// RequestNo getter
uint32_t reqNoGetter(const RequestPtr& pRequest);
// Request order getter - invariant to reversed req id
uint32_t reqOrderGetter(const RequestPtr& pRequest);

// DepthRequest priority indexer for PriorityWaitQueue
class DepthRequestOrderConverter {
 public:
  NSFeaturePipe::IWaitQueue::Index operator()(
      const RequestPtr& request) const {
    return NSFeaturePipe::IWaitQueue::Index(getID(request),
                                            getPriority(request));
  }
  static unsigned getID(const RequestPtr& request) {
    return request->getRequestOrder();
  }
  static unsigned getPriority(const RequestPtr& request) {
    return request->getRequestOrder();
  }
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPREQUEST_H_
