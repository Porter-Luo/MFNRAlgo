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

#define LOG_TAG "DepthMapPipe/D_DVP"

#include "5.5/nodes/DVPNode.h"

#include <memory>

#include "./camera_custom_stereo.h"

#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_provider.h"

#include "5.5/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

#define PIPE_CLASS_TAG "D_DVP"

DVPNode::DVPNode(const char* name,
                 const NodeID_T& nodeID,
                 const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config) {
  VSDOF_LOGI("+");
  this->addWaitQueue(&m_request_y8_queue);
  VSDOF_LOGI("-");
}

DVPNode::~DVPNode() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
}

MBOOL DVPNode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DVPNode::onData");
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    case DVS_TO_DVP_NOC_CFM:
    case SLANT_TO_DVP_NOC_CFM:
      m_request_y8_queue.enque(data);
      break;
    default:
      ret = MFALSE;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL DVPNode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DVPNode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DVPNode::onThreadStart() {
  CAM_ULOGM_TAGLIFE("DVPNode::onThreadStart");
  VSDOF_LOGI("+");
  m_dpe_stream = DPEV4L2Stream::createInstance();
  if (m_dpe_stream == nullptr || !m_dpe_stream->init()) {
    VSDOF_LOGE("DPE Stream create instance failed!");
    AEE_ASSERT("\nCRDISPATCH_KEY:DPE-Driver");
    return MFALSE;
  }
  prepareTuningData();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DVPNode::onThreadStop() {
  CAM_ULOGM_TAGLIFE("DVPNode::onThreadStop");
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DVPNode::onThreadLoop() {
  RequestPtr y8Data;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_request_y8_queue.deque(y8Data)) {
    VSDOF_LOGE("Y8 request deque failed");
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  y8Data->m_timer.startDVP();
  markNodeEnter(y8Data);
  processDVP(y8Data);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID DVPNode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_request_y8_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

void DVPNode::prepareTuningData() {
  CAM_ULOGM_TAGLIFE("DVPNode::prepareTuningData");
  VSDOF_LOGI("+");
  if (!m_tuning_data.m_is_ready) {
    StereoHAL::StereoTuningProvider::getDPETuningInfo(
      &(m_tuning_data.m_raw), m_pipe_usage.getStereoScenario());
    m_tuning_data.m_is_ready = true;
    VSDOF_LOGI("isReady(%d)", m_tuning_data.m_is_ready);
  }
  VSDOF_LOGI("-");
}

bool DVPNode::processDVP(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DVPNode::processDVP");
  TRACE_FUNC_ENTER();
  auto param = std::make_shared<DPEParamV4L2>();
  bool ret = buildDVPParam(data, *param);
  if (!this->isBypassMode()) {
    CookieStore* cookie = nullptr;
    cookie = new CookieStore(data, *this);
    debugDVPParams(*param);
    ret &= enqueFeatureStream(param, cookie);
  } else {
    handleResultData(data);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool DVPNode::buildDVPParam(const RequestPtr& data, DPEParamV4L2& param) {
  CAM_ULOGM_TAGLIFE("DVPNode::buildDVPParam");
  TRACE_FUNC_ENTER();
  const auto handler = data->getBufferHandler();
  const auto user = this->getNodeId();
  // set dvs tuning data
  param.mDpeConfig = m_tuning_data.m_raw;
  // set DPE engine mode
  param.mDpeConfig.Dpe_engineSelect = MODE_DVP_ONLY;
  // set not 16bit mode for vsdof
  param.mDpeConfig.Dpe_is16BitMode = 0;
  // In/Out buffer
  mcam::IImageBuffer *pNOC_M = nullptr, *pMain1Depth = nullptr;

  BufferID_T nocBID = m_pipe_usage.isSlantCamera()
                        ? BID_OCC_OUT_NOC_M_NONSLANT
                        : BID_OCC_OUT_NOC_M;
  mcam::IImageBuffer *pCRM = nullptr, *pRD = nullptr;
  mcam::IImageBuffer *pHF = nullptr, *pWMF = nullptr;

  MRect tgCrop;
  handler->requestBuffer(user, BID_ROOT_IN_DEPTH1, pMain1Depth, tgCrop);
  // when ODT flow, create another buffer to break buffer dependency
  bool ret = false;
  if (m_pipe_usage.needOdt()) {
    handler->requestBuffer(user, nocBID, pNOC_M);
  } else {
    ret = handler->getEnqueBuffer(user, nocBID, pNOC_M);
  }
  handler->requestBuffer(user, BID_ASF_OUT_CRM, pCRM);
  handler->requestBuffer(user, BID_ASF_OUT_RD, pRD);
  handler->requestBuffer(user, BID_ASF_OUT_HF, pHF);
  handler->requestBuffer(user, BID_WMF_OUT_DMW, pWMF);
  if (pMain1Depth == nullptr | pNOC_M == nullptr |
      pCRM == nullptr | pRD == nullptr |
      pHF == nullptr | pWMF == nullptr) {
    VSDOF_LOGE("Cannot get buffers!!! "
               "Depth1(%p), NOC(%p), CRM(%p), RD(%p), HF(%p), WMF(%p)",
               static_cast<void*>(pMain1Depth),
               static_cast<void*>(pNOC_M),
               static_cast<void*>(pCRM),
               static_cast<void*>(pRD),
               static_cast<void*>(pHF),
               static_cast<void*>(pWMF));
    return false;
  }
  pNOC_M->syncCache(mcam::eCACHECTRL_FLUSH);

  // DPE register dump
  {
    setDpeRegDump(data, param, NSIspTuning::EStage_DPE, data->getMasterID());
  }

  param.ConfigBuffer.Dpe_InBuf_SrcImg_C = pMain1Depth;
  param.ConfigBuffer.Dpe_InBuf_SrcImg_Y = pMain1Depth;
  param.ConfigBuffer.Dpe_InBuf_OCC = pNOC_M;
  param.ConfigBuffer.Dpe_OutBuf_CRM = pCRM;
  param.ConfigBuffer.Dpe_OutBuf_ASF_RD = pRD;
  param.ConfigBuffer.Dpe_OutBuf_ASF_HF = pHF;
  if (m_pipe_usage.isWMFOn()) {
    param.ConfigBuffer.Dpe_OutBuf_WMF_FILT = pWMF;
  }
  TRACE_FUNC_EXIT();
  return true;
}

void DVPNode::setDpeRegDump(const RequestPtr& data, DPEParamV4L2& param,
                            const uint32_t stage, const uint32_t sensorID) {
  CAM_ULOGM_TAGLIFE("DVPNode::setDpeRegDump");
  TRACE_FUNC_ENTER();
  if (data->needNddDump()) {
    dpe_ctrl_meta& ctrl_meta = param.ctrl_meta;
    // get ndd instance
    TuningUtils::INdd* instance = TuningUtils::INdd::getInstance();
    TuningUtils::eCategory category = TuningUtils::eCategory::kSTREAMING;
    TuningUtils::NddData nddData;
    // query metadata by mainCam or subCam
    auto const pHandler = data->getBufferHandler();
    auto const bufferID = BID_META_IN_HAL_MAIN1;
    IMetadata* pInHalMeta = nullptr;
    pHandler->requestMetadata(m_node_id, bufferID, pInHalMeta);
    // query ndd info
    if (instance != nullptr && pInHalMeta != nullptr) {
      instance->query_ndd_info(*pInHalMeta, category, nddData);
    }
    nddData.stage = stage;
    nddData.sensorId = static_cast<TuningUtils::eSensorId>(sensorID);
    // set info to frame
    ctrl_meta.nddData = nddData;
    ctrl_meta.category = category;
    VSDOF_DEBUG("user(%d), category(%d), stage(%u) sensorID(%u)",
                m_node_id, ctrl_meta.category, ctrl_meta.nddData.stage,
                sensorID);
  }
  TRACE_FUNC_EXIT();
}

bool DVPNode::enqueFeatureStream(std::shared_ptr<DPEParamV4L2>& param,
                                 CookieStore* cookie) {
  TRACE_FUNC_ENTER();
  RequestPtr data = cookie->mReq;
  const auto requestNo = data->getRequestNo();
  bool ret = true;
  // callback
  param->mpfnCallback = &onDPEStreamCB;
  param->mpCookie = reinterpret_cast<void*>(cookie);
  // enque
  {
    CAM_ULOGM_TAGLIFE("DVPNode::enqueFeatureStream");
    std::ostringstream oss;
    oss << "ReqNo(" << requestNo << ")"
        << " Param(" << param.get() << ")"
        << " enque start";
    data->m_timer.startDVPDrv();
    this->incExtThreadDependency();
    ret = m_dpe_stream->EGNenque(*param);
    // user must hold DPEParamV4L2 lifecycle
    {
      std::lock_guard<std::mutex> __l(m_map_lock);
      m_map.emplace(requestNo, param);
      oss << " Size(" << m_map.size() << ")";
    }
    VSDOF_LOGD("%s", oss.str().c_str());
  }
  // error handling
  if (!ret) {
    AEE_ASSERT("[DVPNode] DPEStream enque failed");
    return ret;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void DVPNode::onDPEStreamCB(DPEParamV4L2& rParams) {
  TRACE_FUNC_ENTER();
  CookieStore* cookie = reinterpret_cast<CookieStore*>(rParams.mpCookie);
  class DVPNode& user = reinterpret_cast<class DVPNode&>(cookie->mNode);
  RequestPtr data = cookie->mReq;
  const auto requestNo = data->getRequestNo();
  delete cookie;
  data->m_timer.stopDVPDrv();
  // release lifecycle of DPEParamV4L2
  {
    std::lock_guard<std::mutex> __l(user.m_map_lock);
    auto search = user.m_map.find(requestNo);
    if (search != user.m_map.end()) {
      user.m_map.erase(search);
    }
  }
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms",
              requestNo, data->m_timer.getElapsedDVPDrv());
  user.handleResultData(data);
  user.decExtThreadDependency();
  // lifecycel of DPEParamV4L2 ends here!!!
  TRACE_FUNC_EXIT();
}

void DVPNode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DVPNode::handleResultData");
  TRACE_FUNC_ENTER();
  data->m_timer.stopDVP();
  markNodeExit(data);
  if (!mpNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH)) {
    configureToNext(data);
  }
  data->onProcessDone(this);
  TRACE_FUNC_EXIT();
}

void DVPNode::configureToNext(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  const auto handler = data->getBufferHandler();
  const auto src = this->getNodeId();
  const auto dst = eDPETHMAP_PIPE_NODEID_GF;
  mcam::IImageBuffer* pOut = nullptr;
  const auto depthBID = m_pipe_usage.isWMFOn() ? BID_WMF_OUT_DMW
                                               : BID_ASF_OUT_HF;
  const auto cfmBID = m_pipe_usage.isSlantCamera() ? BID_OCC_OUT_CFM_M_NONSLANT
                                                   : BID_OCC_OUT_CFM_M;
  if (handler->getEnqueBuffer(src, depthBID, pOut)) {
    pOut->syncCache(mcam::eCACHECTRL_INVALID);
    // DVP -> GF
    if (m_flow_option->checkConnected(DVP_TO_GF_DMW_N_DEPTH)) {
      handler->configOutBuffer(src, depthBID, dst);
      handler->configOutBuffer(src, cfmBID, dst);
      // deliver to GF if debugInk need only
      if (m_pipe_usage.getDebugInk() == IDepthMapPipe::DEBUG_IMG_NOC) {
        const auto nocBID = m_pipe_usage.isSlantCamera()
                              ? BID_OCC_OUT_NOC_M_NONSLANT
                              : BID_OCC_OUT_NOC_M;
        handler->configOutBuffer(src, nocBID, dst);
      }
      handleDataAndDump(DVP_TO_GF_DMW_N_DEPTH, data);
    // DVP output
    } else if (m_flow_option->checkConnected(DVP_OUT_DEPTHMAP)) {
      onHandle3rdPartyFlowDone(data);
    } else {
      VSDOF_LOGE("Please check SW Flow!!!");
      return;
    }
    handleNddDump(TO_DUMP_NDD_DVP, data);
  } else {
    VSDOF_LOGE("Failed to get DVP output buffer");
    return;
  }
  TRACE_FUNC_EXIT();
}

void DVPNode::debugDVPParams(const DPEParamV4L2& param) const {
  TRACE_FUNC_ENTER();
  std::ostringstream oss;
  {
    oss << "In["
        << "EngineSelect:" << param.mDpeConfig.Dpe_engineSelect
        << " 16BitMode:" << param.mDpeConfig.Dpe_is16BitMode
        << " SrcImg_C:" << param.ConfigBuffer.Dpe_InBuf_SrcImg_C
        << " SrcImg_Y:" << param.ConfigBuffer.Dpe_InBuf_SrcImg_Y
        << " OCC:" << param.ConfigBuffer.Dpe_InBuf_OCC
        << "] ";
  }
  {
    oss << "Out["
        << "CRM:" << param.ConfigBuffer.Dpe_OutBuf_CRM
        << " RD:" << param.ConfigBuffer.Dpe_OutBuf_ASF_RD
        << " HF:" << param.ConfigBuffer.Dpe_OutBuf_ASF_HF
        << " WMF:" << param.ConfigBuffer.Dpe_OutBuf_WMF_FILT
        << "]";
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

void DVPNode::cleanUp() {
  VSDOF_LOGI("+");
  if (m_dpe_stream != nullptr) {
    m_dpe_stream->uninit();
    m_dpe_stream->destroyInstance();
    m_dpe_stream = nullptr;
  }
  m_request_y8_queue.clear();
  m_map.clear();
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
