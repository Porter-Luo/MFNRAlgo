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

#define LOG_TAG "DepthMapPipe/D_GF"

#include "6.0/nodes/GFNode.h"

#include <memory>

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

GFNode::GFNode(const char* name,
               const NodeID_T& nodeID,
               const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config) {
  CAM_ULOGM_TAGLIFE("GFNode::ctor");
  this->addWaitQueue(&m_request_depth_queue);
  this->addWaitQueue(&m_request_dvgf_queue);
  VSDOF_LOGI("ctor, this(%p)", this);
}

GFNode::~GFNode() {
  CAM_ULOGM_TAGLIFE("GFNode::dtor");
  VSDOF_LOGI("dtor, this(%p)", this);
}

MBOOL GFNode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("GFNode::onData");
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  const uint32_t reqNo = data->getRequestNo();
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    case DVP_TO_GF_DMW_N_DEPTH:
    case DLDEPTH_TO_GF_DEPTHMAP:
    case SLANT_TO_GF_DEPTH_CFM:
      m_request_depth_queue.enque(data);
      break;
    case GFAF_TO_GF:
      m_request_dvgf_queue.enque(data);
      break;
    default:
      ret = MFALSE;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL GFNode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL GFNode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL GFNode::onThreadStart() {
  CAM_ULOGM_TAGLIFE("GFNode::onThreadStart");
  VSDOF_LOGI("+");
  // apply idle prefer for GF enque
  setThreadSetting();

  MBOOL ret = MTRUE;
  {
    CAM_ULOGM_TAGLIFE("GFNode::init DPEStream");
    if (m_pipe_usage.isHwGFOn()) {
      m_dpe_stream = DPEV4L2Stream::createInstance();
      if (m_dpe_stream == nullptr || !m_dpe_stream->init()) {
        VSDOF_LOGE("DPE Stream create instance failed!");
        AEE_ASSERT("\nCRDISPATCH_KEY:DPE-Driver");
        return MFALSE;
      }
    }
  }
  {
    CAM_ULOGM_TAGLIFE("GFNode::init GFHal");
    StereoHAL::GF_HAL_INIT_DATA in;
    const auto gfStage = m_pipe_usage.isHwGFOn() ?
                  StereoHAL::E_GF_STAGE_DPP :
                  StereoHAL::E_GF_STAGE_2;
    m_gf_hal = StereoHAL::GF_HAL::createInstance(gfStage);
    if (!m_gf_hal) {
      VSDOF_LOGE("Create GF_HAL Failed");
      cleanUp();
      ret = MFALSE;
    } else {
      in.stage = gfStage;
      in.eScenario = m_pipe_usage.getStereoScenario();
      in.outputDepthmap = m_pipe_usage.isSwOptimizedMode() ||
                          m_pipe_usage.isHwOptimizedMode();
      prepareBufCountList(in);
      m_gf_hal->init(in);
      debugGFHalInParam(in);
    }
  }
  m_semaphore = std::make_shared<CountingSemaphore>(m_concurrent_users);
  VSDOF_LOGI("-");
  return ret;
}

MBOOL GFNode::onThreadStop() {
  CAM_ULOGM_TAGLIFE("GFNode::onThreadStop");
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL GFNode::onThreadLoop() {
  RequestPtr depthData;
  RequestPtr gfafData;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_request_depth_queue.deque(depthData)) {
    VSDOF_LOGE("Depth request deque failed");
    return MFALSE;
  }
  if (!m_request_dvgf_queue.deque(gfafData)) {
    VSDOF_LOGE("DVGF request deque failed");
    return MFALSE;
  }
  // sync frame
  if (depthData->getRequestNo() != gfafData->getRequestNo()) {
    CAM_ULOGME("Request number not consistent! Depth reqID=%u GFAF reqID=%u",
                depthData->getRequestNo(), gfafData->getRequestNo());
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  if (m_pipe_usage.isHwGFOn()) {
    // early notify P2A
    if (m_pipe_usage.isTKVSDoFMode()) {
      handleData(GF_EARLY_NOTIFY_P2A, depthData);
    }
    depthData->m_timer.startDVGF();
    markNodeEnter(depthData);
    this->incExtThreadDependency();
    if (m_pipe_usage.needOdt() || depthData->needNddDump()) {
      m_semaphore->acquire();
    }
    processPreProcGF(depthData);
    processDVGF(depthData);
  } else {
    depthData->m_timer.startGF();
    markNodeEnter(depthData);
    this->incExtThreadDependency();
    processGF(depthData);
    depthData->m_timer.stopGF();
    markNodeExit(depthData);
    this->decExtThreadDependency();
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID GFNode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_request_depth_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

BufferID_T GFNode::queryGFInputDepthBID() const {
  BufferID_T bid = BID_INVALID;
  if (m_pipe_usage.isStereoRecord()) {
    if (m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn()) {
      bid = BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT;
    } else {
      bid = BID_DLDEPTH_INTERNAL_DEPTHMAP;
    }
  } else {
    if (m_pipe_usage.isWMFOn()) {
      bid = BID_WMF_OUT_DMW;
    } else {
      bid = BID_ASF_OUT_HF;
    }
  }
  return bid;
}

BufferID_T GFNode::queryGFInputCFMBID() const {
  BufferID_T bid = BID_INVALID;
  bool isSlant = m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn();
  if (m_pipe_usage.isStereoRecord()) {
    if (isSlant) {
      bid = BID_DLDEPTH_OUT_CFM_M_NONSLANT;
    } else {
      bid = BID_DLDEPTH_OUT_CFM_M;
    }
  } else {
    if (isSlant) {
      bid = BID_OCC_OUT_CFM_M_NONSLANT;
    } else {
      bid = BID_OCC_OUT_CFM_M;
    }
  }
  return bid;
}

bool GFNode::processGF(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("GFNode::processGF");
  TRACE_FUNC_ENTER();
  const uint32_t reqNo = data->getRequestNo();
  const auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();
  // query depth buffer
  const BufferID_T inDepthBID = queryGFInputDepthBID();
  if (inDepthBID == BID_INVALID) {
    VSDOF_LOGE("failed to acquire Depth BID");
    return false;
  }
  // query cfm buffer
  const BufferID_T inCfmBID = queryGFInputCFMBID();
  if (inCfmBID == BID_INVALID) {
    VSDOF_LOGE("failed to acquire CFM BID");
    return false;
  }
  StereoHAL::GF2_IN_DATA in;
  StereoHAL::GF2_OUT_DATA out;
  // input buffer
  mcam::IImageBuffer* pImgDepth = nullptr;
  mcam::IImageBuffer* pImgCFM = nullptr;
  mcam::IImageBuffer* pRectIN_M = nullptr;
  mcam::IImageBuffer* pGFAFOut = nullptr;
  MRect tgCrop;
  bool ret = true;
  auto AcquireLoopBuffer = [&](const BufferID_T& id,
                               mcam::IImageBuffer*& preBufferPtr,
                               std::ostringstream& o) {
    const auto bufferName = onDumpBIDToName(id);
    uint32_t loopInReqNo = 0;

    if (!handler->isLoopBufferReady(id) ||
        !handler->acquireLoopBuffer(srcNodeID, id, loopInReqNo,
                                    preBufferPtr, true)) {
      AEE_ASSERT("[GF] Failed to acquireLoopBuffer: %s", bufferName);
    }
    o << "\n[REQ#"     << reqNo
      << " use REQ#"   << loopInReqNo
      << "'s "         << bufferName
      << ", delay is " << reqNo - loopInReqNo
      << " frame!]";
  };
  {
    ret = handler->requestBuffer(srcNodeID, BID_ROOT_IN_DEPTH1,
                                 pRectIN_M, tgCrop);
    if (!data->isPowerSaving()) {
      ret &= handler->getEnqueBuffer(srcNodeID, inDepthBID, pImgDepth) &&
             handler->getEnqueBuffer(srcNodeID, inCfmBID, pImgCFM) &&
             handler->getEnqueBuffer(srcNodeID, BID_GFAF_OUT_IMG, pGFAFOut);
    } else {
      std::ostringstream oss;
      AcquireLoopBuffer(inDepthBID, pImgDepth, oss);
      AcquireLoopBuffer(inCfmBID, pImgCFM, oss);
      AcquireLoopBuffer(BID_GFAF_OUT_IMG, pGFAFOut, oss);
      VSDOF_LOGD("%s", oss.str().c_str());
    }
  }
  if (ret) {
    in.gf1Output = pGFAFOut;
    in.guidedImage = pRectIN_M;
    in.confidenceMap = pImgCFM;
    in.dmwMap = pImgDepth;
  } else {
    VSDOF_LOGE("Failed to get GF Input Buffer "
               "[DmwMap:%p CFM:%p Guide:%p DVGF:%p]",
               static_cast<void*>(in.dmwMap),
               static_cast<void*>(in.confidenceMap),
               static_cast<void*>(in.guidedImage),
               static_cast<void*>(in.gf1Output));
    return false;
  }
  // only trigger featurehal dump when legacy dump flow or ndd dump flow
  if (data->needDump() || data->needNddDump()) {
    IMetadata* inHal1 = nullptr;
    handler->requestMetadata(srcNodeID, BID_META_IN_HAL_MAIN1, inHal1);
    in.dumpHint = &m_dump_hint;
    in.pHalMeta = inHal1;
  }
  // output
  mcam::IImageBuffer* pOut = nullptr;
  if (m_pipe_usage.isSwOptimizedMode()) {
    handler->requestBuffer(srcNodeID, BID_GF_INTERNAL_DEPTHMAP, pOut);
    out.depthMap = pOut;
  } else {
    handler->requestBuffer(srcNodeID, BID_GF_INTERNAL_DMBG, pOut);
    out.dmbg = pOut;
  }
  // early notify P2A
  if (m_pipe_usage.isTKVSDoFMode()) {
    handleData(GF_EARLY_NOTIFY_P2A, data);
  }
  int32_t executeTime = 0;
  VSDOF_LOGD("ReqNo(%u) enque start", reqNo);
  if (!this->isBypassMode()) {
    debugEnqueParams(in, out);
    CAM_ULOGM_TAGLIFE("GFNode::GF2Run");
    data->m_timer.startGFALGO();
    if (!m_gf_hal->GF2Run(in, out)) {
      VSDOF_LOGE("reqID=%u, GFRun Failed", reqNo);
      ret = false;
    }
    data->m_timer.stopGFALGO();
    executeTime = data->m_timer.getElapsedGFALGO();
  }
  // make loop buffers for PS flow
  {
    if (data->isMEAIDepth() && !data->isPowerSaving()) {
      handler->makeLoopBuffer(srcNodeID, inDepthBID);
      handler->makeLoopBuffer(srcNodeID, inCfmBID);
      handler->makeLoopBuffer(srcNodeID, BID_GFAF_OUT_IMG);
    }
  }
  handleResultData(data);
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms", reqNo, executeTime);
  TRACE_FUNC_EXIT();
  return ret;
}

bool GFNode::processDVGF(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("GFNode::processDVGF");
  TRACE_FUNC_ENTER();
  auto param = std::make_shared<DPEParamV4L2>();
  bool ret = m_flow_option->buildDPEParam(this->getNodeId(), data, *param);
  if (!this->isBypassMode() && !data->isPowerSaving()) {
    CookieStore* cookie = nullptr;
    cookie = new CookieStore(data, *this);
    debugDVGFParams(*param);
    ret &= enqueFeatureStream(param, cookie);
  } else {
    processPostProcGF(data);
    handleResultData(data);
    this->decExtThreadDependency();
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool GFNode::processPreProcGF(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("GFNode::processPreProcGF");
  TRACE_FUNC_ENTER();
  const uint32_t reqNo = data->getRequestNo();
  const auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();
  // query depth buffer
  const BufferID_T inDepthBID = queryGFInputDepthBID();
  if (inDepthBID == BID_INVALID) {
    VSDOF_LOGE("failed to acquire Depth BID");
    return false;
  }
  StereoHAL::GF2_PRE_PROC_IN_DATA in;
  StereoHAL::GF2_PRE_PROC_OUT_DATA out;
  // input buffer
  mcam::IImageBuffer* pGFAFOut = nullptr, *pImgDepth = nullptr;
  bool ret = true;
  ret &= getInputBuffer(data, inDepthBID, pImgDepth) &&
         getInputBuffer(data, BID_GFAF_OUT_IMG, pGFAFOut);
  if (ret) {
    in.gf1Output = pGFAFOut;
    in.dmwMap = pImgDepth;
  } else {
    VSDOF_LOGE("Failed to get GF Input Buffer "
               "[DmwMap:%p DVGF:%p]",
               static_cast<void*>(in.dmwMap),
               static_cast<void*>(in.gf1Output));
    return false;
  }
  // only trigger featurehal dump when legacy dump flow or ndd dump flow
  if (data->needDump() || data->needNddDump()) {
    IMetadata* inHal1 = nullptr;
    handler->requestMetadata(srcNodeID, BID_META_IN_HAL_MAIN1, inHal1);
    in.dumpHint = &m_dump_hint;
    in.pHalMeta = inHal1;
  }
  // output
  mcam::IImageBuffer* pOut = nullptr;
  handler->requestBuffer(srcNodeID, BID_GF_PREPROC_OUT_IMG, pOut);
  out.dmwMap = pOut;

  int32_t executeTime = 0;
  VSDOF_LOGD("ReqNo(%u) enque start", reqNo);
  if (!this->isBypassMode()) {
    debugPreProcEnqueParams(in, out);
    CAM_ULOGM_TAGLIFE("GFNode::GF2PreProcRun");
    data->m_timer.startDVGFPreProcALGO();
    if (!m_gf_hal->GF2PreProcRun(in, out)) {
      VSDOF_LOGE("reqID=%u, GFPreProcRun Failed", reqNo);
      ret = false;
    }
    data->m_timer.stopDVGFPreProcALGO();
    executeTime = data->m_timer.getElapsedDVGFPreProcALGO();
  }
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms", reqNo, executeTime);
  TRACE_FUNC_EXIT();
  return ret;
}

bool GFNode::processPostProcGF(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("GFNode::processPostProcGF");
  TRACE_FUNC_ENTER();
  const uint32_t reqNo = data->getRequestNo();
  const auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();
  StereoHAL::GF2_POST_PROC_IN_DATA in;
  StereoHAL::GF2_POST_PROC_OUT_DATA out;
  // input buffer
  const BufferID_T inDepthBID = m_pipe_usage.needOdt() ?
                                BID_GF_DVGF_OUT_IMG_ODT :
                                BID_GF_DVGF_OUT_IMG;
  mcam::IImageBuffer* pGFAFOut = nullptr, *pImgDepth = nullptr;
  bool ret = true;
  ret &= getInputBuffer(data, inDepthBID, pImgDepth) &&
         getInputBuffer(data, BID_GFAF_OUT_IMG, pGFAFOut);
  if (ret) {
    in.gf1Output = pGFAFOut;
    in.blurMap = pImgDepth;
  } else {
    VSDOF_LOGE("Failed to get GF Input Buffer "
               "[BlurMap:%p DVGF:%p]",
               static_cast<void*>(in.blurMap),
               static_cast<void*>(in.gf1Output));
    return false;
  }
  // only trigger featurehal dump when legacy dump flow or ndd dump flow
  if (data->needDump() || data->needNddDump()) {
    IMetadata* inHal1 = nullptr;
    handler->requestMetadata(srcNodeID, BID_META_IN_HAL_MAIN1, inHal1);
    in.dumpHint = &m_dump_hint;
    in.pHalMeta = inHal1;
  }
  // output
  mcam::IImageBuffer* pOut = nullptr;
  if (m_pipe_usage.isHwOptimizedMode()) {
    handler->requestBuffer(srcNodeID, BID_GF_INTERNAL_DEPTHMAP, pOut);
  } else {
    handler->requestBuffer(srcNodeID, BID_GF_INTERNAL_DMBG, pOut);
  }
  out.blurMap = pOut;

  int32_t executeTime = 0;
  VSDOF_LOGD("ReqNo(%u) enque start", reqNo);
  if (!this->isBypassMode()) {
    debugPostProcEnqueParams(in, out);
    CAM_ULOGM_TAGLIFE("GFNode::GF2PostProcRun");
    data->m_timer.startDVGFPostProcALGO();
    if (!m_gf_hal->GF2PostProcRun(in, out)) {
      VSDOF_LOGE("reqID=%u, GFPostProcRun Failed", reqNo);
      ret = false;
    }
    data->m_timer.stopDVGFPostProcALGO();
    executeTime = data->m_timer.getElapsedDVGFPostProcALGO();
  }
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms", reqNo, executeTime);
  TRACE_FUNC_EXIT();
  return ret;
}

void GFNode::prepareBufCountList(StereoHAL::GF_HAL_INIT_DATA& in) {
  const STAGE inDepthStageID = queryGFInputDepthStageID();
  const STAGE inCFMStageID = queryGFInputCFMStageID();
  auto SET = [&] (
     StereoHAL::ENUM_GF_BUFFER_TYPE BufType,
     StageExecutionTime::eEnumeratorStageType stageId) {
    in.ringBufCountList[BufType] =
      this->m_buf_count_policy->getStageBufCount(stageId);
  };
  // external P1 Depth ring buffer should be set to 1
  in.ringBufCountList[StereoHAL::E_BUFFER_GUIDE_IMG] = 1;
  SET(StereoHAL::E_BUFFER_DVP_DEPTH, inDepthStageID);
  SET(StereoHAL::E_BUFFER_DVP_CFM, inCFMStageID);
  SET(StereoHAL::E_BUFFER_BLURMAP, StageExecutionTime::STAGE_TYPE_GF_TOTAL);
}

GFNode::STAGE GFNode::queryGFInputDepthStageID() const {
  STAGE stageId = STAGE::STAGE_TYPE_MAX_HW_RUN;
  if (m_pipe_usage.isStereoRecord()) {
    if (m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn()) {
      stageId = STAGE::STAGE_TYPE_SLANT_DLDEPTH_LOOP;
    } else {
      stageId = STAGE::STAGE_TYPE_DLDEPTH_LOOP;
    }
  } else {
    if (m_pipe_usage.isHwHoleFilledMode()) {
      stageId = STAGE::STAGE_TYPE_DVP_LOOP;
    } else {
      stageId = STAGE::STAGE_TYPE_DVP;
    }
  }
  return stageId;
}

GFNode::STAGE GFNode::queryGFInputCFMStageID() const {
  STAGE stageId = STAGE::STAGE_TYPE_MAX_HW_RUN;
  bool isSlant = m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn();
  if (m_pipe_usage.isStereoRecord()) {
    if (isSlant) {
      stageId = STAGE::STAGE_TYPE_SLANT_DLDEPTH;
    } else {
      stageId = STAGE::STAGE_TYPE_DLDEPTH;
    }
  } else {
    if (isSlant) {
      stageId = STAGE::STAGE_TYPE_SLANT_NOC;
    } else {
      stageId = STAGE::STAGE_TYPE_DVS;
    }
  }
  return stageId;
}

bool GFNode::enqueFeatureStream(std::shared_ptr<DPEParamV4L2>& param,
                                CookieStore* cookie) {
  TRACE_FUNC_ENTER();
  RequestPtr data = cookie->mReq;
  const auto requestNo = data->getRequestNo();
  bool ret;
  // enque
  param->request_FN = requestNo;
  // callback
  param->mpfnCallback = &onDPEStreamCB;
  param->mpCookie = reinterpret_cast<void*>(cookie);
  // enque
  {
    CAM_ULOGM_TAGLIFE("GFNode::enqueFeatureStream");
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

    data->m_timer.startDVGFDrv();
    ret = m_dpe_stream->EGNenque(*param);
    // user must hold DPEParamV4L2 lifecycle
  }
  // error handling
  if (!ret) {
    AEE_ASSERT("[GFNode] DPEStream enque failed");
    return ret;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void GFNode::onDPEStreamCB(DPEParamV4L2& rParams) {
  TRACE_FUNC_ENTER();
  CookieStore* cookie = reinterpret_cast<CookieStore*>(rParams.mpCookie);
  class GFNode& user = reinterpret_cast<class GFNode&>(cookie->mNode);
  user.debugDVGFParams(rParams);
  RequestPtr data = cookie->mReq;
  const auto requestNo = data->getRequestNo();
  delete cookie;
  data->m_timer.stopDVGFDrv();
  // release lifecycle of DPEParamV4L2
  {
    std::lock_guard<std::mutex> __l(user.m_map_lock);
    auto search = user.m_map.find(requestNo);
    if (search != user.m_map.end()) {
      user.m_map.erase(search);
    }
  }
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms",
              requestNo, data->m_timer.getElapsedDVGFDrv());
  user.processPostProcGF(data);
  user.handleResultData(data);
  user.decExtThreadDependency();
  // lifecycel of DPEParamV4L2 ends here!!!
  TRACE_FUNC_EXIT();
}

bool GFNode::processSmoothGF(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("GFNode::processSmoothGF");
  TRACE_FUNC_ENTER();
  bool ret = true;
  TRACE_FUNC_EXIT();
  return ret;
}

void GFNode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("GFNode::handleResultData");
  TRACE_FUNC_ENTER();
  if (m_pipe_usage.isHwGFOn()) {
    data->m_timer.stopDVGF();
    markNodeExit(data);
  }
  configureToNext(data);
  data->onProcessDone(this);
  TRACE_FUNC_EXIT();
}

void GFNode::configureToNext(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  // NDD dump before handleData to avoid timing issue
  handleNddDump(TO_DUMP_NDD_GF, data);
  if (m_pipe_usage.needOdt() || data->needNddDump()) {
    m_semaphore->release();
  }
  if (m_pipe_usage.isSwOptimizedMode() ||
      m_pipe_usage.isHwOptimizedMode()) {
    onHandle3rdPartyFlowDone(data);
  } else {
    onHandleTKFlowDone(data);
  }
  TRACE_FUNC_EXIT();
}

bool GFNode::onHandleTKFlowDone(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  const auto handler = data->getBufferHandler();
  const auto reqNo = data->getRequestNo();
  const auto user = this->getNodeId();
  const auto userName = onNodeIDToName(user);
  bool ret = true;

  // decide debugInk bufferID
  if (data->isExtBuffer(BID_GF_IN_DEBUG)) {
    BufferID_T debugBID = BID_INVALID;
    auto debugInk = m_pipe_usage.getDebugInk();
    if (debugInk == IDepthMapPipe::DEBUG_IMG_DISPARITY) {
      debugBID = queryGFInputDepthBID();
    } else if (debugInk == IDepthMapPipe::DEBUG_IMG_CONFIDENCE) {
      debugBID = queryGFInputCFMBID();
    } else if (debugInk == IDepthMapPipe::DEBUG_IMG_NOC) {
      debugBID = (m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn())
                                             ? BID_OCC_OUT_NOC_M_NONSLANT
                                             : BID_OCC_OUT_NOC_M;
    } else {
      VSDOF_LOGE("InValid DebugInk:%d", debugInk);
      ret = false;
    }
    // Debug Ink
    mcam::IImageBuffer* pBuffer = nullptr;
    if (handler->makeLoopBuffer(user, debugBID) &&
        handler->getEnqueBuffer(user, debugBID, pBuffer)) {
      // copy internal buffer to external buffer
      if (!copyToExtBuffer(pBuffer, data, BID_GF_IN_DEBUG)) {
        AEE_ASSERT("[%s] Failed to copy GF_IN_DEBUG", userName);
        return false;
      }
    } else {
      VSDOF_LOGE("Failed to use LoopOutBuffer [User:%s, BufferID:%s %p]",
                  userName, onDumpBIDToName(debugBID),
                  static_cast<void*>(pBuffer));
      ret = false;
    }
  }
  // Depth
  {
    mcam::IImageBuffer* pBuffer = nullptr;
    const auto bufferID = BID_GF_INTERNAL_DMBG;
    if (handler->makeLoopBuffer(user, bufferID) &&
        handler->getEnqueBuffer(user, bufferID, pBuffer)) {
      if (!data->isQueuedDepth()) {
        // copy internal buffer to external buffer
        if (!copyToExtBuffer(pBuffer, data, BID_GF_OUT_DMBG)) {
          AEE_ASSERT("[%s] Failed to copy GF_OUT_DMBG", userName);
          return false;
        }
      }
      // dump and callback
      handleDataAndDump(GF_OUT_DMBG, data);
    } else {
      VSDOF_LOGE("Failed to use LoopOutBuffer [User:%s, BufferID:%s %p]",
                  userName, onDumpBIDToName(bufferID),
                  static_cast<void*>(pBuffer));
      ret = false;
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void GFNode::debugEnqueParams(const StereoHAL::GF2_IN_DATA& in,
                              const StereoHAL::GF2_OUT_DATA& out) {
  TRACE_FUNC_ENTER();
  std::ostringstream oss;
  {
    oss << "In["
        << "DmwMap:" << in.dmwMap
        << " CFM:" << in.confidenceMap
        << " Guide:" << in.guidedImage
        << " DVGF:" << in.gf1Output
        << " dumpHint:" << in.dumpHint
        << " pHalMeta:" << in.pHalMeta;
  }
  {
    oss << " Out["
        << "DepthMap:" << out.depthMap
        << " DMBG:" << out.dmbg << "]";
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

void GFNode::debugPreProcEnqueParams(const StereoHAL::GF2_PRE_PROC_IN_DATA& in,
                                const StereoHAL::GF2_PRE_PROC_OUT_DATA& out) {
  TRACE_FUNC_ENTER();
  std::ostringstream oss;
  {
    oss << "In["
        << "DmwMap:" << in.dmwMap
        << " DVGF:" << in.gf1Output
        << " dumpHint:" << in.dumpHint
        << " pHalMeta:" << in.pHalMeta;
  }
  {
    oss << " Out["
        << "DmwMap:" << out.dmwMap << "]";
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

void GFNode::debugPostProcEnqueParams(
                                const StereoHAL::GF2_POST_PROC_IN_DATA& in,
                                const StereoHAL::GF2_POST_PROC_OUT_DATA& out) {
  TRACE_FUNC_ENTER();
  std::ostringstream oss;
  {
    oss << "In["
        << "BlurMap:" << in.blurMap
        << " DVGF:" << in.gf1Output
        << " dumpHint:" << in.dumpHint
        << " pHalMeta:" << in.pHalMeta;
  }
  {
    oss << " Out["
        << "BlurMap:" << out.blurMap << "]";
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

void GFNode::debugDVGFParams(const DPEParamV4L2& param) const {
  TRACE_FUNC_ENTER();
  std::ostringstream oss;
  {
    oss << "In["
        << "EngineSelect:" << param.mDpeConfig.Dpe_engineSelect
        << " 16BitMode:" << param.mDpeConfig.Dpe_is16BitMode
        << " SrcImg_C:" << param.ConfigBuffer.Dpe_InBuf_SrcImg_C
        << " SrcImg_Y:" << param.ConfigBuffer.Dpe_InBuf_SrcImg_Y
        << " SrcImg_C_Pre:" << param.ConfigBuffer.Dpe_InBuf_SrcImg_C_Pre
        << " SrcImg_Y_Pre:" << param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_Pre
        << " NOC:" << param.ConfigBuffer.Dpe_OutBuf_WMF_FILT
        << " CFM:" << param.ConfigBuffer.Dpe_OutBuf_OCC_Ext
        << " Config_Meta:" << param.ConfigBuffer.Dpe_Config_Meta
        << " IIR:" << param.ConfigBuffer.Dpe_OutBuf_RW_IIR
        << "] ";
  }
  {
    oss << "Out["
        << "Blurmap:" << param.ConfigBuffer.Dpe_OutBuf_WT_Fnl
        << " IIR:" << param.ConfigBuffer.Dpe_OutBuf_RW_IIR
        << "]";
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

void GFNode::debugGFHalInParam(const StereoHAL::GF_HAL_INIT_DATA& in) const {
  std::ostringstream oss;
  oss << "InitData["
      << "stage:" << in.stage
      << " eScenario:" << in.eScenario
      << "inputBufCount: [";
  oss << "E_BUFFER_GUIDE_IMG"
      << in.ringBufCountList[StereoHAL::E_BUFFER_GUIDE_IMG] << ","
      << "E_BUFFER_DVP_DEPTH"
      << in.ringBufCountList[StereoHAL::E_BUFFER_DVP_DEPTH] << ","
      << "E_BUFFER_DVP_CFM"
      << in.ringBufCountList[StereoHAL::E_BUFFER_DVP_CFM] << ","
      << "E_BUFFER_BLURMAP"
      << in.ringBufCountList[StereoHAL::E_BUFFER_BLURMAP];
  oss << "]"
      << " outputDepthmap:" << in.outputDepthmap << "]";
  VSDOF_LOGI("%s", oss.str().c_str());
}

void GFNode::cleanUp() {
  VSDOF_LOGI("+");
  if (m_dpe_stream != nullptr) {
    {
      CAM_ULOGM_TAGLIFE("GFNode::uninit DPEStream");
      m_dpe_stream->uninit();
    }
    {
      CAM_ULOGM_TAGLIFE("GFNode::destroy DPEStream");
      m_dpe_stream->destroyInstance();
      m_dpe_stream = nullptr;
    }
  }
  m_request_depth_queue.clear();
  m_request_dvgf_queue.clear();
  m_map.clear();
  {
    CAM_ULOGM_TAGLIFE("GFNode::delete GFHal");
    m_gf_hal = nullptr;
  }
  m_semaphore = nullptr;
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
