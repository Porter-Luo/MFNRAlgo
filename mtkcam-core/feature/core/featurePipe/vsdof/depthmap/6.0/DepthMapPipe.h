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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPPIPE_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPPIPE_H_

#include <bitset>
#include <memory>
#include <unordered_map>

#include "CamPipe.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"

#include "6.0/DataStorage.h"
#include "6.0/DepthMapPipeNode.h"
#include "6.0/powerSaving/PSMgr.h"
#include "6.0/bufferConfig/BaseBufferConfig.h"
#include "6.0/bufferPoolMgr/BaseBufferHandler.h"
#include "6.0/bufferPoolMgr/BaseBufferPoolMgr.h"
#include "6.0/bufferPoolMgr/LoopBufferMgr.h"
#include "6.0/bufferSizeMgr/NodeBufferSizeMgr.h"
#include "6.0/imageSizeMgr/NodeImageSizeMgr.h"
#include "6.0/flowOption/DepthMapFlowOption.h"
#include "6.0/policy/BufferCountPolicy.h"

#include "6.0/nodes/RootNode.h"
#include "6.0/nodes/FEFMNode.h"
#include "6.0/nodes/N3DNode.h"
#include "6.0/nodes/MENode.h"
#include "6.0/nodes/WPENode.h"
#include "6.0/nodes/DVSNode.h"
#include "6.0/nodes/DVPNode.h"
#include "6.0/nodes/DLDepthNode.h"
#include "6.0/nodes/SlantNode.h"
#include "6.0/nodes/GFAFNode.h"
#include "6.0/nodes/GFNode.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class DepthMapPipe : public NSFeaturePipe::CamPipe<DepthMapPipeNode>,
                     public DepthMapPipeNode::Handler_T,
                     public IDepthMapPipe {
 public:
  explicit DepthMapPipe(const UsageHint& hint);
  virtual ~DepthMapPipe();

 public:
  // IDepthMapPipe Members
  MBOOL init() override;
  MBOOL uninit() override;
  MVOID sync() override;
  MVOID flush() override;
  MBOOL enque(const std::shared_ptr<FeaturePipeParam>& param) override;

 protected:
  MBOOL onInit() override;
  MVOID onUninit() override;

 protected:
  MBOOL onData(DataID id, const RequestPtr& data) override;

 private:
  enum eExtBufferType {
    BUF_TYPE_DEPTH,
    BUF_TYPE_FE
  };

 private:
  bool onHandleFGDepthReady(const RequestPtr& data, const bool& isDepthReady);
  bool onHandleBGDepthReady(const RequestPtr& data);
  bool onHandleExtBufReleased(const RequestPtr& data,
                              const eExtBufferType& bufType);
  bool onHandlePowerSavingEvent(const RequestPtr& data);
  bool onHandleEarlyNotifyP2A(const RequestPtr& data);

 private:
  enum eRequestStatus {
    REQ_STATUS_WAIT_FG_FLOW,
    REQ_STATUS_WAIT_BG_FLOW,
    REQ_STATUS_WAIT_EXT_BUF_REL_DEPTH,
    REQ_STATUS_WAIT_EXT_BUF_REL_FE,
    REQ_STATUS_TOTAL
  };
  struct Payload {
    explicit Payload(const RequestPtr& data) : m_data(data) {
      m_req_status[REQ_STATUS_WAIT_FG_FLOW] = m_data->isFGFlow();
      m_req_status[REQ_STATUS_WAIT_BG_FLOW] = m_data->isBGFlow();
      m_req_status[REQ_STATUS_WAIT_EXT_BUF_REL_DEPTH] =
                                                    m_data->isExtBufRelFlow();
      m_req_status[REQ_STATUS_WAIT_EXT_BUF_REL_FE] = m_data->isExtBufRelFlow();
    }
    RequestPtr m_data = nullptr;
    std::bitset<REQ_STATUS_TOTAL> m_req_status;
  };

 private:
  DepthMapPipeUsage m_pipe_usage;

  // buffer dump
  const bool m_allow_dump;
  const uint32_t m_dump_start_idx;
  const uint32_t m_dump_buf_size;
  const bool m_need_ndd_dump;

  // data delay
  const uint32_t m_data_delay;

  // mutex for request map
  std::mutex m_req_map_lock;
  std::unordered_map<uint32_t, Payload> m_request_map;

  // depth fps counter
  FPSCounter m_depth_fps_counter;

  // power saving manager
  std::shared_ptr<PSMgr> m_ps_mgr;

  // feature pipe node map
  NodeMap_T m_node_map;

  // buffer config
  std::shared_ptr<BufferConfig> m_buffer_config;

  // buffer size manager
  std::shared_ptr<NodeBufferSizeMgr> m_buffer_size_mgr;

  // image size manager
  std::shared_ptr<NodeImageSizeMgr> m_img_size_mgr;

  // flow option
  std::shared_ptr<DepthMapFlowOption> m_flow_option;

  // hold buffer pool mgr's lifecycle
  std::shared_ptr<BaseBufferPoolMgr> m_buffer_pool_mgr;

  // loop in/out buffer manager
  std::shared_ptr<LoopBufferMgr> m_loop_buffer_mgr;

  // node signal
  std::shared_ptr<NodeSignal> m_node_signal;

  // buffer pool size policy
  std::shared_ptr<BufferCountPolicy> m_buf_count_policy;

  // sensor data manager
  std::shared_ptr<SensorDataMgr> m_sensor_data_mgr;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPPIPE_H_
