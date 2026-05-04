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

#include "5.5/nodes/DVSNode.h"

#include <memory>

#include "./camera_custom_stereo.h"

#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_provider.h"

#include "5.5/utils/Log.h"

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
  VSDOF_LOGI("+");
  this->addWaitQueue(&m_request_queue);
  VSDOF_LOGI("-");
}

DVSNode::~DVSNode() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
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

void DVSNode::prepareTuningData() {
  CAM_ULOGM_TAGLIFE("DVSNode::prepareTuningData");
  VSDOF_LOGI("+");
  if (!m_tuning_data.m_is_ready) {
    StereoHAL::StereoTuningProvider::getDPETuningInfo(
      &(m_tuning_data.m_raw), m_pipe_usage.getStereoScenario());
    m_tuning_data.m_is_ready = true;
    VSDOF_LOGI("isReady(%d)", m_tuning_data.m_is_ready);
  }
  VSDOF_LOGI("-");
}

bool DVSNode::processDVS(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DVSNode::processDVS");
  TRACE_FUNC_ENTER();
  auto param = std::make_shared<DPEParamV4L2>();
  bool ret = buildDVSParam(data, *param);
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

bool DVSNode::buildDVSParam(const RequestPtr& data, DPEParamV4L2& param) {
  CAM_ULOGM_TAGLIFE("DVSNode::buildDVSParam");
  TRACE_FUNC_ENTER();
  const auto reqNo = data->getRequestNo();
  const auto handler = data->getBufferHandler();
  const auto user = this->getNodeId();
  const bool bIsP4On = data->isDpeP4();
  // set dvs tuning data
  param.mDpeConfig = m_tuning_data.m_raw;
  // set DPE engine mode to DVS only
  param.mDpeConfig.Dpe_engineSelect = MODE_DVS_ONLY;
  // set not 16bit mode for vsdof
  param.mDpeConfig.Dpe_is16BitMode = 0;
  // In/Out buffer
  mcam::IImageBuffer *pMV_Y = nullptr, *pSV_Y = nullptr;
  mcam::IImageBuffer *pMASK_M = nullptr, *pMASK_S = nullptr;
  mcam::IImageBuffer *pNOC = nullptr, *pCFM = nullptr;
  // DPE P4 Input/Output
  mcam::IImageBuffer *pPreMV_Y = nullptr, *pPreSV_Y = nullptr;
  mcam::IImageBuffer *pDV_L = nullptr, *pDV_R = nullptr;
  // when ODT flow, create another buffer to break buffer dependency
  if (m_pipe_usage.needOdt()) {
    handler->requestBuffer(user, BID_WPE_OUT_MV_Y, pMV_Y);
    handler->requestBuffer(user, BID_WPE_OUT_SV_Y, pSV_Y);
    handler->requestBuffer(user, BID_WPE_OUT_MASK_M_STATIC, pMASK_M);
    handler->requestBuffer(user, BID_WPE_OUT_MASK_S, pMASK_S);
    if (bIsP4On) {
      handler->requestBuffer(user, BID_DVS_OUT_DV_L_STATIC, pDV_L);
      handler->requestBuffer(user, BID_DVS_OUT_DV_R_STATIC, pDV_R);
    }
  } else {
    const bool ret =
      handler->getEnqueBuffer(user, BID_WPE_OUT_MV_Y, pMV_Y) &&
      handler->getEnqueBuffer(user, BID_WPE_OUT_SV_Y, pSV_Y) &&
      handler->getEnqueBuffer(user, BID_WPE_OUT_MASK_S, pMASK_S) &&
      handler->getEnqueBuffer(user, BID_WPE_OUT_MASK_M_STATIC, pMASK_M);
      if (bIsP4On) {
        handler->getEnqueBuffer(user, BID_DVS_OUT_DV_L_STATIC, pDV_L);
        handler->getEnqueBuffer(user, BID_DVS_OUT_DV_R_STATIC, pDV_R);
      }
  }

  if (bIsP4On) {
    auto AcquireLoopBuffer = [&](const BufferID_T& id,
                                 mcam::IImageBuffer*& preBufferPtr) {
      bool bRet = true;
      const auto bufferName = onDumpBIDToName(id);
      uint32_t loopInReqNo = 0;

      if (!handler->isLoopBufferReady(id)) {
        VSDOF_LOGD("REQ#%u %s Not Ready!", reqNo, bufferName);
        bRet = false;
      } else {
        if (!handler->acquireLoopBuffer(user, id, loopInReqNo,
                                          preBufferPtr, false)) {
          VSDOF_LOGE("REQ#%u acquire %s failed", reqNo, bufferName);
          bRet = false;
        } else {
          VSDOF_LOGD("REQ#%u use REQ#%u's %s, delay is %u frames!",
                          reqNo, loopInReqNo, bufferName,
                          reqNo - loopInReqNo);
        }
      }
      return bRet;
    };

    AcquireLoopBuffer(BID_WPE_OUT_MV_Y, pPreMV_Y);
    AcquireLoopBuffer(BID_WPE_OUT_SV_Y, pPreSV_Y);
  }

  handler->requestBuffer(user, BID_OCC_OUT_NOC_M, pNOC);
  handler->requestBuffer(user, BID_OCC_OUT_CFM_M, pCFM);
  if (pMV_Y == nullptr | pSV_Y == nullptr |
      pMASK_M == nullptr | pMASK_S == nullptr |
      pNOC == nullptr | pCFM == nullptr) {
    VSDOF_LOGE("Cannot get buffers!!! "
               "MV_Y(%p), SV_Y(%p), MASK_M(%p), MASK_S(%p), NOC(%p), CFM(%p)",
               static_cast<void*>(pMV_Y),
               static_cast<void*>(pSV_Y),
               static_cast<void*>(pMASK_M),
               static_cast<void*>(pMASK_S),
               static_cast<void*>(pNOC),
               static_cast<void*>(pCFM));
    return false;
  }

  pSV_Y->syncCache(mcam::eCACHECTRL_FLUSH);
  pMV_Y->syncCache(mcam::eCACHECTRL_FLUSH);
  pMASK_M->syncCache(mcam::eCACHECTRL_FLUSH);
  pMASK_S->syncCache(mcam::eCACHECTRL_FLUSH);

  // DPE register dump
  {
    setDpeRegDump(data, param, NSIspTuning::EStage_DPE, data->getMasterID());
  }

  // check main eye location
  if (STEREO_SENSOR_REAR_MAIN_TOP ==
      StereoSettingProvider::getSensorRelativePosition()) {
    // Main1/2 is L/R
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L = pMV_Y;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R = pSV_Y;
    param.ConfigBuffer.Dpe_InBuf_ValidMap_L = pMASK_M;
    param.ConfigBuffer.Dpe_InBuf_ValidMap_R = pMASK_S;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L_Pre = pPreMV_Y;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R_Pre = pPreSV_Y;
  } else {
    // Main1/2 is R/L
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L = pSV_Y;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R = pMV_Y;
    param.ConfigBuffer.Dpe_InBuf_ValidMap_L = pMASK_S;
    param.ConfigBuffer.Dpe_InBuf_ValidMap_R = pMASK_M;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L_Pre = pPreSV_Y;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R_Pre = pPreMV_Y;
  }
  param.ConfigBuffer.Dpe_OutBuf_OCC_Ext = pCFM;
  param.ConfigBuffer.Dpe_OutBuf_OCC = pNOC;
  if (bIsP4On) {
    param.ConfigBuffer.Dpe_InBuf_P4_L_DV = pDV_L;
    param.ConfigBuffer.Dpe_InBuf_P4_R_DV = pDV_R;
  }
  TRACE_FUNC_EXIT();
  return true;
}

void DVSNode::setDpeRegDump(const RequestPtr& data, DPEParamV4L2& param,
                            const uint32_t stage, const uint32_t sensorID) {
  CAM_ULOGM_TAGLIFE("DVSNode::setDpeRegDump");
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

bool DVSNode::enqueFeatureStream(std::shared_ptr<DPEParamV4L2>& param,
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
    CAM_ULOGM_TAGLIFE("DVSNode::enqueFeatureStream");
    std::ostringstream oss;
    oss << "ReqNo(" << requestNo << ")"
        << " Param(" << param.get() << ")"
        << " enque start";
    data->m_timer.startDVSDrv();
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
  const auto handler = data->getBufferHandler();
  const auto src = this->getNodeId();

  auto toNextIO = [&](const BufferID_T& id, const NodeID_T& dst) {
    handler->configOutBuffer(src, id, dst);
  };

  mcam::IImageBuffer* pOut = nullptr;
  if (handler->getEnqueBuffer(src, BID_OCC_OUT_NOC_M, pOut)) {
    pOut->syncCache(mcam::eCACHECTRL_INVALID);
    NodeID_T __dst = eDPETHMAP_PIPE_NODE_SIZE;
    // DVS -> Slant
    if (m_flow_option->checkConnected(DVS_TO_SLANT_NOC_CFM)) {
      __dst = eDPETHMAP_PIPE_NODEID_SLANT;
      toNextIO(BID_OCC_OUT_NOC_M, __dst);
      toNextIO(BID_OCC_OUT_CFM_M, __dst);
      toNextIO(BID_WPE_OUT_MV_Y, __dst);
      handleDataAndDump(DVS_TO_SLANT_NOC_CFM, data);
    // DVS -> DVP
    } else if (m_flow_option->checkConnected(DVS_TO_DVP_NOC_CFM)) {
      __dst = eDPETHMAP_PIPE_NODEID_DVP;
      toNextIO(BID_OCC_OUT_NOC_M, __dst);
      toNextIO(BID_OCC_OUT_CFM_M, __dst);
      toNextIO(BID_WPE_OUT_MV_Y, __dst);
      handleDataAndDump(DVS_TO_DVP_NOC_CFM, data);
    // DVS -> DLDepth
    } else if (m_flow_option->checkConnected(DVS_TO_DLDEPTH_MVSV_NOC)) {
      __dst = eDPETHMAP_PIPE_NODEID_DLDEPTH;
      toNextIO(BID_OCC_OUT_NOC_M, __dst);
      toNextIO(BID_OCC_OUT_CFM_M, __dst);
      toNextIO(BID_WPE_OUT_MV_Y, __dst);
      toNextIO(BID_WPE_OUT_SV_Y, __dst);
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
      toNextIO(BID_OCC_OUT_NOC_M, __dst);
      toNextIO(BID_OCC_OUT_CFM_M, __dst);
      toNextIO(BID_WPE_OUT_MV_Y, __dst);
      handleDataAndDump(DVS_TO_GFAF_NOC_CFM, data);
    }
    handleNddDump(TO_DUMP_NDD_DVS, data);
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
        << "] ";
  }
  {
    oss << "Out["
        << "NOC:" << param.ConfigBuffer.Dpe_OutBuf_OCC
        << " CFM:" << param.ConfigBuffer.Dpe_OutBuf_OCC_Ext
        << "]";
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

void DVSNode::cleanUp() {
  VSDOF_LOGI("+");
  if (m_dpe_stream != nullptr) {
    m_dpe_stream->uninit();
    m_dpe_stream->destroyInstance();
    m_dpe_stream = nullptr;
  }
  m_request_queue.clear();
  m_map.clear();
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
