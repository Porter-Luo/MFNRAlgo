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

#define LOG_TAG "DepthMapPipe/D_AIDEPTH"

#include "6.0/nodes/DLDepthNode.h"

#include <memory>

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

DLDepthNode::DLDepthNode(const char* name,
                         const NodeID_T& nodeID,
                         const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config),
      m_is_me_aidepth(m_pipe_usage.isMEOn()) {
  CAM_ULOGM_TAGLIFE("DLDepthNode::ctor");
  this->addWaitQueue(&m_request_y8_queue);
  if (m_is_me_aidepth) {
    this->addWaitQueue(&m_request_me_queue);
  }
  VSDOF_LOGI("ctor, this(%p)", this);
}

DLDepthNode::~DLDepthNode() {
  CAM_ULOGM_TAGLIFE("DLDepthNode::dtor");
  VSDOF_LOGI("dtor, this(%p)", this);
}

MBOOL DLDepthNode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DLDepthNode::onData");
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    case DVS_TO_DLDEPTH_MVSV_NOC:
      m_request_y8_queue.enque(data);
      break;
    case ME_TO_DLDEPTH_WARP_PRE:
      m_request_me_queue.enque(data);
      break;
    default:
      ret = MFALSE;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL DLDepthNode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DLDepthNode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DLDepthNode::onThreadStart() {
  CAM_ULOGM_TAGLIFE("DLDepthNode::onThreadStart");
  VSDOF_LOGI("+");
  // apply idle prefer on DLDepth
  setThreadSetting();

  StereoHAL::VIDEO_AIDEPTH_HAL_INIT_PARAMS param;
  param.isMEEnabled = m_is_me_aidepth;
  {
    CAM_ULOGM_TAGLIFE("DLDepthNode::create AiDepthHal");
    m_aidepth_hal = StereoHAL::VIDEO_AIDEPTH_HAL::createInstance(param);
  }
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DLDepthNode::onThreadStop() {
  CAM_ULOGM_TAGLIFE("DLDepthNode::onThreadStop");
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL DLDepthNode::onThreadLoop() {
  RequestPtr y8Data;
  RequestPtr meData;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_request_y8_queue.deque(y8Data)) {
    VSDOF_LOGE("Y8 request deque failed");
    return MFALSE;
  }
  if (m_is_me_aidepth && !m_request_me_queue.deque(meData)) {
    VSDOF_LOGE("ME request deque failed");
    return MFALSE;
  }
  // sync frame
  if (m_is_me_aidepth && y8Data->getRequestNo() != meData->getRequestNo()) {
    VSDOF_LOGE("Request number not consistent! DVS reqID=%u, ME reqID=%u",
                y8Data->getRequestNo(), meData->getRequestNo());
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  y8Data->m_timer.startDLDepth();
  markNodeEnter(y8Data);
  this->incExtThreadDependency();
  processDLDepth(y8Data);
  y8Data->m_timer.stopDLDepth();
  markNodeExit(y8Data);
  this->decExtThreadDependency();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

void DLDepthNode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_request_y8_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

bool DLDepthNode::processDLDepth(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DLDepthNode::processDLDepth");
  TRACE_FUNC_ENTER();
  const uint32_t reqNo = data->getRequestNo();
  const auto handler = data->getBufferHandler();
  const auto srcNode = this->getNodeId();
  // input param
  bool ret = true;
  StereoHAL::VIDEO_AIDEPTH_HAL_PARAMS inParam;
  ret &= getInputBuffer(data, BID_WPE_OUT_MV_Y, inParam.imageMain1) &&
         getInputBuffer(data, BID_WPE_OUT_SV_Y, inParam.imageMain2) &&
         getInputBuffer(data, BID_OCC_OUT_NOC_M, inParam.disparityMap) &&
         getInputBuffer(data, BID_OCC_OUT_CFM_M, inParam.confidenceMap);
  if (!ret) {
    VSDOF_LOGE("Failed to get ALDepth Input Buffer "
               "[Main1:%p Main2:%p NOC:%p CFM:%p]",
               static_cast<void*>(inParam.imageMain1),
               static_cast<void*>(inParam.imageMain2),
               static_cast<void*>(inParam.disparityMap),
               static_cast<void*>(inParam.confidenceMap));
    return ret;
  }
  // ME+AIDepth
  if (data->isMEAIDepth()) {
    ret &= getInputBuffer(data, BID_ME_OUT_MV_Y_PRE,
                          inParam.preImageMain1) &&
           getInputBuffer(data, BID_ME_OUT_DLDEPTH_DEPTHMAP_PRE,
                          inParam.preDepthMap);
  }
  if (!ret) {
    VSDOF_LOGE("Failed to get ALDepth Input Buffer "
               "[PreMain1:%p PreDepth:%p]",
               static_cast<void*>(inParam.preImageMain1),
               static_cast<void*>(inParam.preDepthMap));
    return ret;
  }

  // noWarpPreBuffer
  // TODO(MTK): consider powerSaving and abnormal case
  inParam.noPreBuffer = false;
  auto AcquireLoopBuffer = [&](const BufferID_T& id,
                                 mcam::IImageBuffer*& preBufferPtr) {
    bool bRet = true;
    const auto bufferName = onDumpBIDToName(id);
    uint32_t loopInReqNo = 0;
    if (!handler->isLoopBufferReady(id)) {
      VSDOF_LOGD("REQ#%u %s Not Ready!", reqNo, bufferName);
      bRet = false;
    } else {
      if (!handler->acquireLoopBuffer(srcNode, id, loopInReqNo,
                                        preBufferPtr, false)) {
        VSDOF_LOGE("REQ#%u acquire %s failed", reqNo, bufferName);
        bRet = false;
        inParam.noPreBuffer = true;
      } else {
        VSDOF_LOGD("REQ#%u use REQ#%u's %s, delay is %u frames!",
                        reqNo, loopInReqNo, bufferName,
                        reqNo - loopInReqNo);
      }
    }
    return bRet;
  };

  mcam::IImageBuffer *pPreMV_Y = nullptr, *pPreDLDepth = nullptr;
  uint32_t loopInReqNo = 0;
  AcquireLoopBuffer(BID_WPE_OUT_MV_Y, inParam.preImageMain1);

  if (!handler->isLoopBufferReady(BID_DLDEPTH_INTERNAL_DEPTHMAP)) {
    inParam.noPreBuffer = true;
    handler->requestBuffer(srcNode, BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE,
                           inParam.preDepthMap);
  } else {
    handler->acquireLoopBuffer(srcNode, BID_DLDEPTH_INTERNAL_DEPTHMAP,
                               loopInReqNo, inParam.preDepthMap, false);
  }

  IMetadata* p1App = nullptr;
  IMetadata* inApp = nullptr;
  IMetadata* inHal1 = nullptr;
  //
  handler->requestMetadata(srcNode, BID_META_IN_P1_RETURN, p1App);
  handler->requestMetadata(srcNode, BID_META_IN_APP, inApp);
  handler->requestMetadata(srcNode, BID_META_IN_HAL_MAIN1, inHal1);
  //
  inParam.mainCamPos = StereoSettingProvider::getSensorRelativePosition();
  // ISO
  if (!tryGetMetadata<MINT32>(p1App, MTK_SENSOR_SENSITIVITY, inParam.iso)) {
    AEE_ASSERT("Failed to get ISO value.");
    return false;
  }
  // Exposure value
  if (!tryGetMetadata<MINT64>(inApp, MTK_SENSOR_EXPOSURE_TIME,
                              inParam.exposureTime)) {
    AEE_ASSERT("Failed to get exposure value.");
    return false;
  }

  if (!data->needDump()) {
    inParam.dumpHint = nullptr;
  } else {
    extract(&m_dump_hint, inHal1);
    inParam.dumpHint = &m_dump_hint;
  }
  // output param
  mcam::IImageBuffer* pDepth = nullptr;
  mcam::IImageBuffer* pCFM = nullptr;
  handler->requestBuffer(srcNode, BID_DLDEPTH_INTERNAL_DEPTHMAP, pDepth);
  handler->requestBuffer(srcNode, BID_DLDEPTH_OUT_CFM_M, pCFM);
  StereoHAL::VIDEO_AIDEPTH_HAL_OUTPUT outParam {
    .depthMap = pDepth,
    .confidenceMap = pCFM
  };
  if (outParam.depthMap == nullptr || outParam.confidenceMap == nullptr) {
    VSDOF_LOGE("Failed to get AIDepth Output Buffer [Depth:%p CFM:%p]",
               static_cast<void*>(outParam.depthMap),
               static_cast<void*>(outParam.confidenceMap));
    return false;
  }
  int32_t executeTime = 0;
  VSDOF_LOGD("ReqNo(%u) enque start", reqNo);
  if (!this->isBypassMode() && !data->isPowerSaving()) {
    debugEnqueParams(inParam, outParam);
    CAM_ULOGM_TAGLIFE("DLDepthNode::VideoAIDepthHALRun");
    data->m_timer.startDLDepthAlgo();
    if (!m_aidepth_hal->VideoAIDepthHALRun(inParam, outParam)) {
      VSDOF_LOGE("reqID=%u, VideoAIDepthHALRun Failed", reqNo);
      ret = false;
    }
    data->m_timer.stopDLDepthAlgo();
    executeTime = data->m_timer.getElapsedDLDepthAlgo();
  }
  handleResultData(data);
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms", reqNo, executeTime);
  TRACE_FUNC_EXIT();
  return ret;
}

void DLDepthNode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DLDepthNode::handleResultData");
  TRACE_FUNC_ENTER();
  configureToNext(data);
  data->onProcessDone(this);
  TRACE_FUNC_EXIT();
}

void DLDepthNode::configureToNext(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  // NDD dump before handleData to avoid timing issue
  handleNddDump(TO_DUMP_NDD_DLDEPTH, data);

  const auto handler = data->getBufferHandler();
  auto debugInk = m_pipe_usage.getDebugInk();
  const auto srcID = this->getNodeId();
  if (m_flow_option->checkConnected(DLDEPTH_TO_SLANT_DEPTH)) {
    // DLDEPTH to SLANT
    const auto dstID = eDPETHMAP_PIPE_NODEID_SLANT;
    handler->configOutBuffer(srcID, BID_DLDEPTH_INTERNAL_DEPTHMAP, dstID);
    handler->configOutBuffer(srcID, BID_DLDEPTH_OUT_CFM_M, dstID);
    // deliver to GF if debugInk need only
    if (debugInk == IDepthMapPipe::DEBUG_IMG_NOC)
      handler->configOutBuffer(srcID, BID_OCC_OUT_NOC_M, dstID);

    handleDataAndDump(DLDEPTH_TO_SLANT_DEPTH, data);
  } else if (m_flow_option->checkConnected(DLDEPTH_TO_GF_DEPTHMAP)) {
    // config buffers to GF
    const auto dstID = eDPETHMAP_PIPE_NODEID_GF;
    handler->configOutBuffer(srcID, BID_DLDEPTH_INTERNAL_DEPTHMAP, dstID);
    handler->configOutBuffer(srcID, BID_DLDEPTH_OUT_CFM_M, dstID);
    // deliver to GF if debugInk need only
    if (debugInk == IDepthMapPipe::DEBUG_IMG_NOC)
      handler->configOutBuffer(srcID, BID_OCC_OUT_NOC_M, dstID);

    handleDataAndDump(DLDEPTH_TO_GF_DEPTHMAP, data);
  } else if (m_pipe_usage.isAIDepthHoleFilledMode()) {
    onHandle3rdPartyFlowDone(data);
  } else {
    VSDOF_LOGE("undefined handle DLDEPTH done");
  }
  // make Depth loop buffer if AIDepth is not last node
  if (!data->isPowerSaving() && !m_pipe_usage.isAIDepthHoleFilledMode()) {
    handler->makeLoopBuffer(srcID, BID_DLDEPTH_INTERNAL_DEPTHMAP);
  }
  TRACE_FUNC_EXIT();
}

void DLDepthNode::debugEnqueParams(
        const StereoHAL::VIDEO_AIDEPTH_HAL_PARAMS& in,
        const StereoHAL::VIDEO_AIDEPTH_HAL_OUTPUT& out) {
  TRACE_FUNC_ENTER();
  std::ostringstream oss;
  {
    oss << "In["
        << "mainCamPos:" << in.mainCamPos
        << " ISO:" << in.iso
        << " exposureTime:" << in.exposureTime
        << " noPreBuffer:" << in.noPreBuffer
        << " dumpHint:" << in.dumpHint
        << " Main1:" << in.imageMain1
        << " Main2:" << in.imageMain2
        << " NOC:" << in.disparityMap
        << " CFM:" << in.confidenceMap
        << " PreMain1:" << in.preImageMain1
        << " PreDepth:" << in.preDepthMap
        << "] ";
  }
  {
    oss << "Out["
        << "Depth:" << out.depthMap
        << " CFM: " << out.confidenceMap << "]";
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

void DLDepthNode::cleanUp() {
  VSDOF_LOGI("+");
  if (m_aidepth_hal != nullptr) {
    {
      CAM_ULOGM_TAGLIFE("DLDepthNode::delete AiDepthHal");
      delete m_aidepth_hal;
      m_aidepth_hal = nullptr;
    }
  }
  m_request_y8_queue.clear();
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
