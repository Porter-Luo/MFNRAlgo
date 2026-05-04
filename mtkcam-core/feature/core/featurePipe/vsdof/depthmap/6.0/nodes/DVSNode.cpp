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

#define LOG_TAG "DepthMapPipe/D_DVS"

#include "6.0/nodes/DVSNode.h"

#include <memory>

#include "./camera_custom_stereo.h"

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

#define PIPE_CLASS_TAG "D_DVS"

DVSNode::DVSNode(const char* name,
                 const NodeID_T& nodeID,
                 const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config) {
  CAM_ULOGM_TAGLIFE("DVSNode::ctor");
  this->addWaitQueue(&m_request_queue);
  VSDOF_LOGI("ctor, this:%p", this);
}

DVSNode::~DVSNode() {
  CAM_ULOGM_TAGLIFE("DVSNode::dtor");
  VSDOF_LOGI("dtor, this:%p", this);
}

MBOOL DVSNode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DVSNode::onData");
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    case WPE_TO_DVS_WARP_IMG:
      m_request_queue.enque(data);
      break;
    default:
      ret = MFALSE;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL DVSNode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DVSNode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DVSNode::onThreadStart() {
  CAM_ULOGM_TAGLIFE("DVSNode::onThreadStart");
  VSDOF_LOGI("+");
  // apply idle prefer for DVS enque
  setThreadSetting();

  {
    CAM_ULOGM_TAGLIFE("DVSNode::init DPEStream");
    m_dpe_stream = DPEV4L2Stream::createInstance();
    if (m_dpe_stream == nullptr || !m_dpe_stream->init()) {
      VSDOF_LOGE("DPE Stream create instance failed!");
      AEE_ASSERT("\nCRDISPATCH_KEY:DPE-Driver");
      return MFALSE;
    }
  }
  m_semaphore = std::make_shared<CountingSemaphore>(m_concurrent_users);
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DVSNode::onThreadStop() {
  CAM_ULOGM_TAGLIFE("DVSNode::onThreadStop");
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DVSNode::onThreadLoop() {
  RequestPtr data;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_request_queue.deque(data)) {
    VSDOF_LOGE("request deque out of sync");
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  data->m_timer.startDVS();
  markNodeEnter(data);
  processDVS(data);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID DVSNode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_request_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

bool DVSNode::processDVS(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DVSNode::processDVS");
  TRACE_FUNC_ENTER();
  if (m_pipe_usage.needOdt() || data->needNddDump()) {
    m_semaphore->acquire();
  }
  auto param = std::make_shared<DPEParamV4L2>();
  bool ret = m_flow_option->buildDPEParam(this->getNodeId(), data, *param);
  if (!this->isBypassMode() && !data->isPowerSaving()) {
    CookieStore* cookie = nullptr;
    cookie = new CookieStore(data, *this);
    debugDVSParams(*param);
    ret &= enqueFeatureStream(param, cookie);
  } else {
    handleResultData(data);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool DVSNode::enqueFeatureStream(std::shared_ptr<DPEParamV4L2>& param,
                                 CookieStore* cookie) {
  TRACE_FUNC_ENTER();
  RequestPtr data = cookie->mReq;
  const auto requestNo = data->getRequestNo();
  bool ret = true;
  // enque
  param->request_FN = requestNo;
  // callback
  param->mpfnCallback = &onDPEStreamCB;
  param->mpCookie = reinterpret_cast<void*>(cookie);
  // enque
  {
    CAM_ULOGM_TAGLIFE("DVSNode::enqueFeatureStream");
    std::ostringstream oss;
    oss << "ReqNo(" << requestNo << ")"
        << " Param(" << param.get() << ")"
        << " enque start";
    {
      std::lock_guard<std::mutex> __l(m_map_lock);
      m_map.emplace(requestNo, param);
      oss << " Size(" << m_map.size() << ")";
    }
    VSDOF_LOGD("%s", oss.str().c_str());

    data->m_timer.startDVSDrv();
    this->incExtThreadDependency();
    ret = m_dpe_stream->EGNenque(*param);
    // user must hold DPEParamV4L2 lifecycle
  }
  // error handling
  if (!ret) {
    AEE_ASSERT("[DVSNode] DPEStream enque failed");
    return ret;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void DVSNode::onDPEStreamCB(DPEParamV4L2& rParams) {
  TRACE_FUNC_ENTER();
  CookieStore* cookie = reinterpret_cast<CookieStore*>(rParams.mpCookie);
  class DVSNode& user = reinterpret_cast<class DVSNode&>(cookie->mNode);
  RequestPtr data = cookie->mReq;
  const auto requestNo = data->getRequestNo();
  delete cookie;
  data->m_timer.stopDVSDrv();
  // release lifecycle of DPEParamV4L2
  {
    std::lock_guard<std::mutex> __l(user.m_map_lock);
    auto search = user.m_map.find(requestNo);
    if (search != user.m_map.end()) {
      user.m_map.erase(search);
    }
  }
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms",
              requestNo, data->m_timer.getElapsedDVSDrv());
  user.handleResultData(data);
  user.decExtThreadDependency();
  // lifecycel of DPEParamV4L2 ends here!!!
  TRACE_FUNC_EXIT();
}

void DVSNode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DVSNode::handleResultData");
  TRACE_FUNC_ENTER();
  data->m_timer.stopDVS();
  markNodeExit(data);
  if (!mpNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH)) {
    configureToNext(data);
  }
  data->onProcessDone(this);
  TRACE_FUNC_EXIT();
}

void DVSNode::configureToNext(const RequestPtr& data) {
  // NDD dump before handleData to avoid timing issue
  handleNddDump(TO_DUMP_NDD_DVS, data);
  if (m_pipe_usage.needOdt() || data->needNddDump()) {
    m_semaphore->release();
  }
  const auto handler = data->getBufferHandler();
  const auto src = this->getNodeId();

  mcam::IImageBuffer* pOut = nullptr;
  if (handler->getEnqueBuffer(src, BID_OCC_OUT_NOC_M, pOut)) {
    pOut->syncCache(mcam::eCACHECTRL_INVALID);
    NodeID_T __dst = eDPETHMAP_PIPE_NODE_SIZE;
    // DVS -> Slant
    if (m_flow_option->checkConnected(DVS_TO_SLANT_NOC_CFM)) {
      __dst = eDPETHMAP_PIPE_NODEID_SLANT;
      handler->configOutBuffer(src, BID_OCC_OUT_NOC_M, __dst);
      handler->configOutBuffer(src, BID_OCC_OUT_CFM_M, __dst);
      handler->configOutBuffer(src, BID_WPE_OUT_MV_Y, __dst);
      handleDataAndDump(DVS_TO_SLANT_NOC_CFM, data);
    // DVS -> DVP
    } else if (m_flow_option->checkConnected(DVS_TO_DVP_NOC_CFM)) {
      __dst = eDPETHMAP_PIPE_NODEID_DVP;
      handler->configOutBuffer(src, BID_OCC_OUT_NOC_M, __dst);
      handler->configOutBuffer(src, BID_OCC_OUT_CFM_M, __dst);
      handler->configOutBuffer(src, BID_WPE_OUT_MV_Y, __dst);
      handleDataAndDump(DVS_TO_DVP_NOC_CFM, data);
    // DVS -> DLDepth
    } else if (m_flow_option->checkConnected(DVS_TO_DLDEPTH_MVSV_NOC)) {
      __dst = eDPETHMAP_PIPE_NODEID_DLDEPTH;
      handler->configOutBuffer(src, BID_OCC_OUT_NOC_M, __dst);
      handler->configOutBuffer(src, BID_OCC_OUT_CFM_M, __dst);
      handler->configOutBuffer(src, BID_WPE_OUT_MV_Y, __dst);
      handler->configOutBuffer(src, BID_WPE_OUT_SV_Y, __dst);
      handleDataAndDump(DVS_TO_DLDEPTH_MVSV_NOC, data);
    // DVS output
    } else if (m_pipe_usage.isUnprocessedDepthMode()) {
      onHandle3rdPartyFlowDone(data);
    } else {
      VSDOF_LOGE("Please check SW!!!");
      return;
    }
    // DVS -> GFAF
    if (m_flow_option->checkConnected(DVS_TO_GFAF_NOC_CFM)) {
      __dst = eDPETHMAP_PIPE_NODEID_GFAF;
      handler->configOutBuffer(src, BID_OCC_OUT_NOC_M, __dst);
      handler->configOutBuffer(src, BID_OCC_OUT_CFM_M, __dst);
      handler->configOutBuffer(src, BID_DVS_OUT_HIST, __dst);
      handler->configOutBuffer(src, BID_WPE_OUT_MV_Y, __dst);
      handleDataAndDump(DVS_TO_GFAF_NOC_CFM, data);
    }
  } else {
    VSDOF_LOGE("Failed to get DVS output buffers");
    return;
  }
}

void DVSNode::debugDVSParams(const DPEParamV4L2& param) const {
  TRACE_FUNC_ENTER();
  std::ostringstream oss;
  {
    oss << "In["
        << "EngineSelect:" << param.mDpeConfig.Dpe_engineSelect
        << " 16BitMode:" << param.mDpeConfig.Dpe_is16BitMode
        << " SrcImg_Y_L:" << param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L
        << " SrcImg_Y_R:" << param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R
        << " ValidMap_L:" << param.ConfigBuffer.Dpe_InBuf_ValidMap_L
        << " ValidMap_R:" << param.ConfigBuffer.Dpe_InBuf_ValidMap_R
        << " DV_L:" << param.ConfigBuffer.Dpe_InBuf_P4_L_DV
        << " DV_R:" << param.ConfigBuffer.Dpe_InBuf_P4_R_DV
        << " Config_Meta:" << param.ConfigBuffer.Dpe_Config_Meta
        << "] ";
  }
  {
    oss << "Out["
        << "NOC:" << param.ConfigBuffer.Dpe_OutBuf_OCC
        << " CFM:" << param.ConfigBuffer.Dpe_OutBuf_OCC_Ext
        << " HIST:" << param.ConfigBuffer.Dpe_OutBuf_OCC_Hist
        << "]";
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

void DVSNode::cleanUp() {
  VSDOF_LOGI("+");
  if (m_dpe_stream != nullptr) {
    {
      CAM_ULOGM_TAGLIFE("DVSNode::uninit DPEStream");
      m_dpe_stream->uninit();
    }
    {
      CAM_ULOGM_TAGLIFE("DVSNode::destroy DPEStream");
      m_dpe_stream->destroyInstance();
      m_dpe_stream = nullptr;
    }
  }
  m_request_queue.clear();
  m_map.clear();
  m_semaphore = nullptr;
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
