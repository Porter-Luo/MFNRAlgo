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

#define LOG_TAG "DepthMapPipe/Pipe"

#include "6.0/DepthMapPipe.h"

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

#include "6.0/utils/Log.h"
#include "6.0/DepthMapPipeUsage.h"
#include "6.0/DepthMapRequest.h"
#include "6.0/bufferPoolMgr/NodeBufferPoolMgr.h"
#include "6.0/flowOption/DepthMapFlowOption.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

DepthMapPipe::DepthMapPipe(const UsageHint& hint)
    : CamPipe<DepthMapPipeNode>("DepthMapPipe"),
      m_pipe_usage(hint),
      m_allow_dump(GETPROP("vendor.dualfeature.dump.allowed")),
      m_dump_start_idx(GETPROP("vendor.dualfeature.dump.start")),
      m_dump_buf_size(GETPROP("vendor.dualfeature.dump.size")),
      m_need_ndd_dump(GETPROP("vendor.dualfeature.dump.ndd")),
      m_data_delay(GETPROP("vendor.depthmap.pipe.enableWaitDepth")) {
  CAM_ULOGM_TAGLIFE("DepthMapPipe::ctor");
  // init signal
  m_node_signal = std::make_shared<NodeSignal>();

  // output string
  std::ostringstream oss;
  oss << hint.toStr() << ", "
      << "Dump={"
      << ".Allow=" << m_allow_dump     << " "
      << ".Idx="   << m_dump_start_idx << " "
      << ".Range=" << m_dump_buf_size  << " "
      << ".Ndd="   << m_need_ndd_dump
      << "}";

  VSDOF_LOGI("ctor, this:%p Usagehint: %s", this, oss.str().c_str());
}

DepthMapPipe::~DepthMapPipe() {
  CAM_ULOGM_TAGLIFE("DepthMapPipe::dtor");
  // must call dispose to free CamGraph
  this->dispose();
  // free all nodes
  for (auto& item : m_node_map) {
    DepthMapPipeNode* pNode = item.second;
    delete pNode;
  }
  m_node_map.clear();
  VSDOF_LOGI("dtor, this:%p", this);
}

MBOOL DepthMapPipe::init() {
  CAM_ULOGM_TAGLIFE("DepthMapPipe::init");
  MBOOL bRet = CamPipe<DepthMapPipeNode>::init();
  // Use flush on stop by default
  CamPipe<DepthMapPipeNode>::setFlushOnStop(MTRUE);
  return bRet;
}

MBOOL DepthMapPipe::uninit() {
  CAM_ULOGM_TAGLIFE("DepthMapPipe::uninit");
  return CamPipe<DepthMapPipeNode>::uninit();
}

MVOID DepthMapPipe::sync() {
  CAM_ULOGM_TAGLIFE("DepthMapPipe::sync");
  return CamPipe<DepthMapPipeNode>::sync();
}

MVOID DepthMapPipe::flush() {
  CAM_ULOGM_TAGLIFE("DepthMapPipe::flush");
  VSDOF_LOGI("+");
  // set flush status
  m_node_signal->setStatus(NodeSignal::STATUS_IN_FLUSH);
  VSDOF_LOGI("flush depthmap storage!!");

  // wait for all requests to finish
  CamPipe::sync();

  {
    std::lock_guard<std::mutex> __l(m_req_map_lock);
    for (auto& it : m_request_map) {
      Payload& payload = it.second;
      RequestPtr data = payload.m_data;
      VSDOF_LOGI("flush REQ#%u STATUS:%lx",
                  it.first, payload.m_req_status.to_ulong());
      // flush buffer handler
      data->flush();
      // TODO(MTK): consider to callback with flush msg
    }
    // clear all request map
    m_request_map.clear();
  }
  // clear flush status
  m_node_signal->clearStatus(NodeSignal::STATUS_IN_FLUSH);
  VSDOF_LOGI("-");
}

MBOOL DepthMapPipe::enque(const std::shared_ptr<FeaturePipeParam>& param) {
  CAM_ULOGM_TAGLIFE("DepthMapPipe::enque");
  if (m_node_signal->getStatus(NodeSignal::STATUS_IN_FLUSH)) {
    VSDOF_LOGE("reqID=%u CANNOT Enque when flush!", param->m_req_no);
    return MFALSE;
  }
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  std::shared_ptr<BaseBufferHandler> pBufferPoolHandler =
      m_buffer_pool_mgr->createBufferPoolHandler();

  RequestPtr data = std::make_shared<DepthMapRequest>(
      param, m_pipe_usage, pBufferPoolHandler,
      m_buffer_config, m_loop_buffer_mgr, m_sensor_data_mgr,
      m_ps_mgr->isPSTrigger());

  data->m_timer.setDepthFPSCounter(&m_depth_fps_counter);
  data->setDumpProperty(m_dump_start_idx, m_dump_buf_size,
                        m_need_ndd_dump, m_allow_dump);
  const uint32_t reqID = data->getRequestNo();
  {
    std::lock_guard<std::mutex> __l(m_req_map_lock);
    if (m_request_map.count(reqID) <= 0) {
      Payload __payload(data);
      m_request_map.emplace(std::make_pair(reqID, __payload));
      VSDOF_LOGD("ENQ REQ#%u REQ_MAP_SIZE:%zu", reqID, m_request_map.size());
    } else {
      VSDOF_LOGE("REQ#%u already existed, Something Wrong!!!", reqID);
      ret = MFALSE;
    }
  }
  // call parent class:FeaturePipe enque function
  if (ret && !CamPipe::enque(ROOT_ENQUE, data)) {
    VSDOF_LOGE("CamPipe enque failed");
    ret = MFALSE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL DepthMapPipe::onInit() {
  VSDOF_LOGI("+");
  // init ps manager
  m_ps_mgr = std::make_shared<PSMgr>();

  // init buffer config
  m_buffer_config = std::make_shared<BufferConfig>();

  // BufferSizeMgr must be constructed before FlowOption&BufferPoolMgr
  // init buffer size manager
  m_buffer_size_mgr = std::make_shared<NodeBufferSizeMgr>(m_pipe_usage);

  // init image size manager
  m_img_size_mgr = std::make_shared<NodeImageSizeMgr>(
                     m_pipe_usage.getStereoScenario());

  // init sensor data manager
  m_sensor_data_mgr = std::make_shared<SensorDataMgr>(m_pipe_usage);

  // init flow option
  PipeNodeBitSet activeNodeBit;

  m_flow_option = std::make_shared<DepthMapFlowOption>(
      m_pipe_usage, m_buffer_size_mgr, m_img_size_mgr, m_sensor_data_mgr);
  m_flow_option->queryPipeNodeBitSet(activeNodeBit);

  // init buffer pool size policy
  m_buf_count_policy = std::make_shared<BufferCountPolicy>(
      m_pipe_usage);

  // init buffer pool manager
  m_buffer_pool_mgr = std::make_shared<NodeBufferPoolMgr>(
      activeNodeBit, m_pipe_usage, m_buffer_size_mgr, m_buf_count_policy);

  // init loop buffer manager
  m_loop_buffer_mgr = std::make_shared<LoopBufferMgr>();

#define TEST_AND_CREATE_NODE(nodeIDEnum, nodeClass)                         \
  if (activeNodeBit.test(nodeIDEnum)) {                                     \
    DepthMapPipeNode* pPipeNode;                                            \
    PipeNodeConfigs config(m_flow_option, m_pipe_usage);                    \
    pPipeNode = new nodeClass("DepthPipe." #nodeClass, nodeIDEnum, config); \
    m_node_map.emplace(std::make_pair(nodeIDEnum, pPipeNode));              \
    pPipeNode->setNodeSignal(m_node_signal);                                \
    pPipeNode->setSensorDataMgr(m_sensor_data_mgr);                         \
    pPipeNode->setBufBufferCountPolicy(m_buf_count_policy);                 \
  }

  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_ROOT, RootNode);
  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_FEFM, FEFMNode);
  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_N3D, N3DNode);
  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_ME, MENode);
  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_WPE, WPENode);
  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_DVS, DVSNode);
  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_DVP, DVPNode);
  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_DLDEPTH, DLDepthNode);
  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_GF, GFNode);
  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_GFAF, GFAFNode);
  TEST_AND_CREATE_NODE(eDPETHMAP_PIPE_NODEID_SLANT, SlantNode);
#undef TEST_AND_CREATE_NODE

  // build nodes into graph
  m_flow_option->buildPipeGraph(this, m_node_map);

  VSDOF_LOGI("-");
  return MTRUE;
}

MVOID DepthMapPipe::onUninit() {
  VSDOF_LOGI("+");
  m_flow_option = nullptr;
  m_buffer_size_mgr = nullptr;
  m_img_size_mgr = nullptr;
  m_buffer_pool_mgr = nullptr;
  m_buffer_config = nullptr;
  m_loop_buffer_mgr = nullptr;
  m_buf_count_policy = nullptr;
  VSDOF_LOGI("-");
}

MBOOL DepthMapPipe::onData(DataID id, const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  switch (id) {
    case DVS_OUT_DEPTHMAP:
    case DVP_OUT_DEPTHMAP:
    case DLDEPTH_OUT_DEPTHMAP:
    case GF_OUT_DEPTHMAP:
    case GF_OUT_DMBG:
    case SLANT_OUT_DEPTHMAP: {
      ret = onHandleBGDepthReady(data);
      break;
    }
    case DEPTHPIPE_BUF_RELEASED_DEPTH: {
      ret = onHandleExtBufReleased(data, BUF_TYPE_DEPTH);
      break;
    }
    case DEPTHPIPE_BUF_RELEASED_FE: {
      ret = onHandleExtBufReleased(data, BUF_TYPE_FE);
      break;
    }
    case ROOT_FRAME_DONE: {
      ret = onHandleFGDepthReady(data, true);
      break;
    }
    case REQUEST_DEPTH_NOT_READY: {
      ret = onHandleFGDepthReady(data, false);
      break;
    }
    case NOTIFY_PS_EVENT: {
      ret = onHandlePowerSavingEvent(data);
      break;
    }
    case GF_EARLY_NOTIFY_P2A: {
      ret = onHandleEarlyNotifyP2A(data);
      break;
    }
    default:
      VSDOF_LOGE("ERROR id:%s", ID2Name(id));
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapPipe::onHandleFGDepthReady(const RequestPtr& data,
                                        const bool& isDepthReady) {
  TRACE_FUNC_ENTER();
  const uint32_t reqID = data->getRequestNo();
  // when SKIPDEPTH or QUEUEDEPTH flow, it is possible to have
  // 1st, 2nd, DEPTH BUFFER to be black, therefore we need to tell
  // parent that DEPTH IS NOT READY as we expected
  auto msg = isDepthReady ? data->getCBMsg()
                          : FeaturePipeParam::RESULT_DEPTH_NOT_READY;
  {
    std::lock_guard<std::mutex> __l(m_req_map_lock);
    const auto search = m_request_map.find(reqID);
    if (search != m_request_map.end()) {
      Payload& payload = search->second;
      // mark foreground depth ready
      payload.m_req_status[REQ_STATUS_WAIT_FG_FLOW] = false;
      // callback to parent if BG is still running
      if (!data->isBGFlow() ||
          payload.m_req_status.test(REQ_STATUS_WAIT_BG_FLOW)) {
        data->launchExtCallback(msg);
      }
      // remove request if all bitset are set to false
      if (payload.m_req_status.none()) {
        m_request_map.erase(search);
        VSDOF_LOGD("DEQ REQ#%u REQ_MAP_SIZE:%zu", reqID, m_request_map.size());
      }
    } else {
      VSDOF_LOGE("REQ#%u does not exist, Something Wrong!!!", reqID);
      return false;
    }
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool DepthMapPipe::onHandleBGDepthReady(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  const uint32_t reqID = data->getRequestNo();
  {
    std::lock_guard<std::mutex> __l(m_req_map_lock);
    const auto search = m_request_map.find(reqID);
    if (search != m_request_map.end()) {
      Payload& payload = search->second;
      // mark timer depth done
      data->m_timer.markDepthDone();
      // mark background depth ready
      payload.m_req_status[REQ_STATUS_WAIT_BG_FLOW] = false;
      // callback to parent if FG is still running
      if (!data->isFGFlow() ||
          payload.m_req_status.test(REQ_STATUS_WAIT_FG_FLOW)) {
        data->launchExtCallback(data->getCBMsg());
      }
      // remove request if all bitset are set to false
      if (payload.m_req_status.none()) {
        m_request_map.erase(search);
        VSDOF_LOGD("DEQ REQ#%u REQ_MAP_SIZE:%zu", reqID, m_request_map.size());
      }
    } else {
      VSDOF_LOGE("REQ#%u does not exist, Something Wrong!!!", reqID);
      return false;
    }
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool DepthMapPipe::onHandleExtBufReleased(const RequestPtr& data,
                                          const eExtBufferType& bufType) {
  const auto reqID = data->getRequestNo();
  TRACE_FUNC_ENTER();
  {
    std::lock_guard<std::mutex> __l(m_req_map_lock);
    const auto search = m_request_map.find(reqID);
    if (search != m_request_map.end()) {
      Payload& payload = search->second;
      if (bufType == BUF_TYPE_DEPTH) {
        // mark external buffer released
        payload.m_req_status[REQ_STATUS_WAIT_EXT_BUF_REL_DEPTH] = false;
        // callback to parent
        data->launchExtCallback(FeaturePipeParam::RESULT_BUF_RELEASED_DEPTH);
      } else if (bufType == BUF_TYPE_FE) {
        // mark external buffer released
        payload.m_req_status[REQ_STATUS_WAIT_EXT_BUF_REL_FE] = false;
        // callback to parent
        data->launchExtCallback(FeaturePipeParam::RESULT_BUF_RELEASED_FE);
      }
      // remove request if all bitset are set to false
      if (payload.m_req_status.none()) {
        m_request_map.erase(search);
        VSDOF_LOGD("DEQ REQ#%u REQ_MAP_SIZE:%zu", reqID, m_request_map.size());
      }
    } else {
      VSDOF_LOGE("REQ#%u does not exist, Something Wrong!!!", reqID);
      return false;
    }
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool DepthMapPipe::onHandlePowerSavingEvent(const RequestPtr& data) {
  const auto reqID = data->getRequestNo();
  TRACE_FUNC_ENTER();
  m_ps_mgr->handlePSEvent();
  VSDOF_LOGD("REQ#%u", reqID);
  TRACE_FUNC_EXIT();
  return true;
}

bool DepthMapPipe::onHandleEarlyNotifyP2A(const RequestPtr& data) {
  const auto reqID = data->getRequestNo();
  TRACE_FUNC_ENTER();
  {
    std::lock_guard<std::mutex> __l(m_req_map_lock);
    const auto search = m_request_map.find(reqID);
    if (search != m_request_map.end()) {
      // callback to parent
      data->launchExtCallback(FeaturePipeParam::RESULT_EARLY_NOTIFY_P2A);
    } else {
      VSDOF_LOGE("REQ#%u does not exist, Something Wrong!!!", reqID);
      return false;
    }
  }
  TRACE_FUNC_EXIT();
  return true;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
