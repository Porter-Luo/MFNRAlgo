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

#define LOG_TAG "DepthMapPipe/D_N3D"

#include "5.5/nodes/N3DNode.h"

#include <memory>
#include <utility>

#include "5.5/utils/Log.h"
#include "5.5/StageExecutionTime.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

const char* N3DStage2Name(const eN3D_Stage e) {
#define MAKE_NAME_CASE(name) \
  case name:                 \
    return #name;

  switch (e) {
    MAKE_NAME_CASE(N3D_STAGE_GPU_WARPING);
    MAKE_NAME_CASE(N3D_STAGE_LEARNING);
  }
  return "ERROR";
#undef MAKE_NAME_CASE
}

N3DNode::N3DNode(const char* name,
                 const NodeID_T& nodeID,
                 const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config) {
  VSDOF_LOGI("+, this(%p)", this);
  this->addWaitQueue(&m_priority_queue);
  // // set request order allow not-in-order ready
  // DataSequential::allowNotInOrderReady(MTRUE);
  VSDOF_LOGI("-");
}

N3DNode::~N3DNode() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
}

MBOOL N3DNode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("N3DNode::onData");
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    // root enque
    case N3D_ENQUE:
    // learning
    case FEFM_TO_N3D_FEOFMO:
      m_priority_queue.enque(data);
      break;
    default:
      ret = MFALSE;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL N3DNode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL N3DNode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL N3DNode::onThreadStart() {
  CAM_ULOGM_TAGLIFE("N3DNode::onThreadStart");
  VSDOF_LOGI("+");
  MBOOL bRet = MTRUE;

  std::ostringstream oss;

  // create N3DHAL instance - Preview/Record
  StereoHAL::N3D_HAL_INIT_PARAM initParam_VRPV;
  initParam_VRPV.eScenario = m_pipe_usage.getStereoScenario();
  m_n3d_hal = StereoHAL::N3D_HAL::createInstance(initParam_VRPV);

  oss << "-, eScenario: " << initParam_VRPV.eScenario;
  VSDOF_LOGI("%s", oss.str().c_str());
  return MTRUE;
}

MBOOL N3DNode::onThreadStop() {
  CAM_ULOGM_TAGLIFE("N3DNode::onThreadStop");
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL N3DNode::onThreadLoop() {
  RequestPtr data;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_priority_queue.deque(data)) {
    VSDOF_LOGE("request deque out of sync");
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  data->m_timer.startN3D();
  markNodeEnter(data);
  this->incExtThreadDependency();
  processN3D(data);
  data->m_timer.stopN3D();
  markNodeExit(data);
  this->decExtThreadDependency();

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID N3DNode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_priority_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

bool N3DNode::processN3D(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("N3DNode::processN3D");
  TRACE_FUNC_ENTER();
  // TODO(MTK): move this logic to calculatePath
  // for a frame skip depth but need calibration(FEFM)
  // refine N3D phase to learning phase since it do not need
  if (data->isFEFMTrigger() && data->isSkipDepth()) {
    data->m_n3d_stage = N3D_STAGE_LEARNING;
  }
  bool ret = true;
  const auto reqNo = data->getRequestNo();

  VSDOF_LOGD("ReqNo(%u) phase(%s) enque start",
              reqNo, N3DStage2Name(data->m_n3d_stage));
  if (data->m_n3d_stage == N3D_STAGE_GPU_WARPING) {
    ret = processRectInS(data);
  } else if (data->m_n3d_stage == N3D_STAGE_LEARNING) {
    ret = processLearning(data);
  } else {
    AEE_ASSERT("[N3DNode] ERROR phase!");
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool N3DNode::processRectInS(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("N3DNode::processRectInS");
  TRACE_FUNC_ENTER();
  bool ret = true;
  // request Main1Padding buffer
  const auto srcNodeID = this->getNodeId();
  const auto handler = data->getBufferHandler();
  // request Main2Warping buffer
  mcam::IImageBuffer* pMain2WMap = nullptr;
  handler->requestBuffer(srcNodeID, BID_N3D_OUT_WARPMAP_MAIN2, pMain2WMap);
  //
  std::ostringstream oss;
  oss << "ReqNo(" << data->getRequestNo() << ") callback done in ";
  if (this->isBypassMode() || data->isPowerSaving()) {
    oss << "0 ms";
  } else {
    ret = processMain2Warping(data, pMain2WMap);
    oss << data->m_timer.getElapsedN3DWarping() << " ms";
  }
  handleResultData(data);
  VSDOF_LOGD("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
  return ret;
}

bool N3DNode::processMain2Warping(const RequestPtr& data,
                                  mcam::IImageBuffer* const pMain2WarpMap) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  const uint32_t reqNo = data->getRequestNo();
  const auto frameNo = data->getFrameNo();
  const auto srcNodeID = this->getNodeId();
  const auto handler = data->getBufferHandler();
  IMetadata* pHalIn1 = nullptr;
  IMetadata* pAppIn = nullptr;
  handler->requestMetadata(srcNodeID, BID_META_IN_HAL_MAIN1, pHalIn1);
  handler->requestMetadata(srcNodeID, BID_META_IN_APP, pAppIn);
  //
  StereoHAL::N3D_HAL_IN_PARAM_WARPING inParam;
  StereoHAL::N3D_HAL_OUT_PARAM_WARPING outParam;
  //
  float zoomRatio = 1;
  if (!tryGetMetadata<MFLOAT>(pAppIn, MTK_CONTROL_HAL_ZOOM_RATIO, zoomRatio)) {
    AEE_ASSERT("[N3DNode] Cannot find MTK_CONTROL_HAL_ZOOM_RATIO meta!");
  }
  // prepare input param
  inParam.frameNumber[0] = frameNo;
  inParam.frameNumber[1] = frameNo;
  inParam.requestNumber = reqNo;
  inParam.previewCropRatio = 1 / zoomRatio;
  // only trigger featurehal dump when legacy dump flow or ndd dump flow
  if (data->needDump() || data->needNddDump()) {
    extract(&m_dump_hint, pHalIn1);
    inParam.dumpHint = &m_dump_hint;
    inParam.pHalMeta = pHalIn1;
  }
  // Output: Main2 WarpMap
  outParam.warpMapMain2 = pMain2WarpMap;
  debugEnqueParams(inParam, outParam);
  {
    CAM_ULOGM_TAGLIFE("N3DNode::processMain2Warping");
    data->m_timer.startN3DWarping();
    if (!m_n3d_hal->getWarpMapMain2(inParam, outParam)) {
      VSDOF_LOGE("reqID=%u, Generate Main2 WarpMap failed", reqNo);
      ret = false;
    }
    data->m_timer.stopN3DWarping();
  }
  writeN3DResultToMeta(outParam, data);
  TRACE_FUNC_EXIT();
  return ret;
}

bool N3DNode::processLearning(const RequestPtr& data) {
  StereoHAL::N3D_HAL_IN_PARAM_LEARNING fefmData;
  if (!prepareFEFMData(data, fefmData))
    return false;

  TRACE_FUNC_ENTER();
  bool ret = true;
  const auto reqNo = data->getRequestNo();
  std::ostringstream oss;
  oss << "ReqNo(" << reqNo << ") callback done in ";
  if (this->isBypassMode()) {
    oss << "0 ms";
  } else {
    CAM_ULOGM_TAGLIFE("N3DNode::runN3DLearning");
    data->m_timer.startN3DLearning();
    if (!m_n3d_hal->runN3DLearning(fefmData)) {
      VSDOF_LOGE("reqID=%u, Run Learning failed", reqNo);
      ret = false;
    }
    data->m_timer.stopN3DLearning();
    oss << data->m_timer.getElapsedN3DLearning() << " ms";
  }
  handleResultData(data);
  VSDOF_LOGD("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
  return ret;
}

bool N3DNode::prepareFEFMData(const RequestPtr& pRequest,
                              StereoHAL::N3D_HAL_IN_PARAM_LEARNING& data) {
  CAM_ULOGM_TAGLIFE("N3DNode::prepareFEFMData");
  TRACE_FUNC_ENTER();
  const uint32_t frameNo = pRequest->getFrameNo();
  const auto handler = pRequest->getBufferHandler();

  IMetadata* pAppIn = nullptr;
  handler->requestMetadata(getNodeId(), BID_META_IN_APP, pAppIn);
  float zoomRatio = 1;
  if (!tryGetMetadata<MFLOAT>(pAppIn, MTK_CONTROL_HAL_ZOOM_RATIO, zoomRatio)) {
    AEE_ASSERT("[N3DNode] Cannot find MTK_CONTROL_HAL_ZOOM_RATIO meta!");
  }
  data.frameNumber[0] = frameNo;
  data.frameNumber[1] = frameNo;
  data.previewCropRatio = 1 / zoomRatio;

  // N3D input FEO/FMO data
  mcam::IImageBuffer *pFE1BO = nullptr, *pFE2BO = nullptr;
  mcam::IImageBuffer *pFE1CO = nullptr, *pFE2CO = nullptr;
  mcam::IImageBuffer *pFMBOLR = nullptr, *pFMBORL = nullptr;
  mcam::IImageBuffer *pFMCOLR = nullptr, *pFMCORL = nullptr;

  bool bRet = true;
  // Get FEO
  bRet &= handler->getEnqueBuffer(getNodeId(), BID_FEFM_OUT_FE1BO, pFE1BO) &&
          handler->getEnqueBuffer(getNodeId(), BID_FEFM_OUT_FE2BO, pFE2BO) &&
          handler->getEnqueBuffer(getNodeId(), BID_FEFM_OUT_FE1CO, pFE1CO) &&
          handler->getEnqueBuffer(getNodeId(), BID_FEFM_OUT_FE2CO, pFE2CO);
  // syncCache
  if (!bRet) {
    VSDOF_LOGE("pFE1BO(%p), pFE2BO(%p), pFE1CO(%p), pFE2CO(%p)",
    static_cast<void*>(pFE1BO), static_cast<void*>(pFE2BO),
    static_cast<void*>(pFE1CO), static_cast<void*>(pFE2CO));
    return MFALSE;
  }
  pFE1BO->syncCache(mcam::eCACHECTRL_INVALID);
  pFE2BO->syncCache(mcam::eCACHECTRL_INVALID);
  pFE1CO->syncCache(mcam::eCACHECTRL_INVALID);
  pFE2CO->syncCache(mcam::eCACHECTRL_INVALID);

  // insert params
  data.geoDataMain1[0] = pFE1BO;
  data.geoDataMain1[1] = pFE1CO;
  data.geoDataMain1[2] = NULL;
  data.geoDataMain2[0] = pFE2BO;
  data.geoDataMain2[1] = pFE2CO;
  data.geoDataMain2[2] = NULL;

  // Get FMO
  bRet &= handler->getEnqueBuffer(getNodeId(), BID_FEFM_OUT_FMBO_LR, pFMBOLR) &&
          handler->getEnqueBuffer(getNodeId(), BID_FEFM_OUT_FMBO_RL, pFMBORL) &&
          handler->getEnqueBuffer(getNodeId(), BID_FEFM_OUT_FMCO_LR, pFMCOLR) &&
          handler->getEnqueBuffer(getNodeId(), BID_FEFM_OUT_FMCO_RL, pFMCORL);
  // sync cache
  if (!bRet) {
    VSDOF_LOGE("pFMBOLR(%p), pFMBORL(%p), pFMCOLR(%p), pFMCORL(%p)",
    static_cast<void*>(pFMBOLR), static_cast<void*>(pFMBORL),
    static_cast<void*>(pFMCOLR), static_cast<void*>(pFMCORL));
    return MFALSE;
  }
  pFMBOLR->syncCache(mcam::eCACHECTRL_INVALID);
  pFMBORL->syncCache(mcam::eCACHECTRL_INVALID);
  pFMCOLR->syncCache(mcam::eCACHECTRL_INVALID);
  pFMCORL->syncCache(mcam::eCACHECTRL_INVALID);

  // insert params
  data.geoDataLeftToRight[0] = pFMBOLR;
  data.geoDataLeftToRight[1] = pFMCOLR;
  data.geoDataLeftToRight[2] = NULL;
  data.geoDataRightToLeft[0] = pFMBORL;
  data.geoDataRightToLeft[1] = pFMCORL;
  data.geoDataRightToLeft[2] = NULL;

  if (!bRet)
    VSDOF_LOGE("Failed to get FEFM buffers: %p %p %p %p %p %p %p %p",
                static_cast<void*>(pFE1BO),
                static_cast<void*>(pFE1CO),
                static_cast<void*>(pFE2BO),
                static_cast<void*>(pFE2CO),
                static_cast<void*>(pFMBOLR),
                static_cast<void*>(pFMCOLR),
                static_cast<void*>(pFMBORL),
                static_cast<void*>(pFMCORL));
  TRACE_FUNC_EXIT();
  return bRet;
}

bool N3DNode::writeN3DResultToMeta(
    const StereoHAL::N3D_HAL_OUT_PARAM_COMMON& n3dOutput,
    const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  const auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();
  const auto reqNo = data->getRequestNo();
  IMetadata* pAppOut = nullptr;
  IMetadata* pHalMeta = nullptr;
  handler->requestMetadata(srcNodeID, BID_META_OUT_APP, pAppOut);
  handler->requestMetadata(srcNodeID, BID_META_OUT_HAL, pHalMeta);
  //
  trySetMetadata<MFLOAT>(pAppOut, MTK_STEREO_FEATURE_RESULT_DISTANCE,
                         n3dOutput.distance);
  trySetMetadata<MFLOAT>(pHalMeta, MTK_CONVERGENCE_DEPTH_OFFSET,
                         n3dOutput.convOffset);

  VSDOF_DEBUG("reqID(%u) output[convOffset:%f distance:%f]",
               reqNo, n3dOutput.convOffset, n3dOutput.distance);
  TRACE_FUNC_EXIT();
  return true;
}

void N3DNode::debugEnqueParams(
    const StereoHAL::N3D_HAL_IN_PARAM_WARPING& in,
    const StereoHAL::N3D_HAL_OUT_PARAM_WARPING& out) {
  TRACE_FUNC_ENTER();
  std::ostringstream oss;
  {
    oss << "In["
        << "frameNo[0]:" << in.frameNumber[0]
        << " frameNo[1]:" << in.frameNumber[1]
        << " reqNo:" << in.requestNumber
        << " pvCropRatio:" << in.previewCropRatio
        << " dumpHint:" << in.dumpHint
        << " pHalMeta:" << in.pHalMeta
        << "] ";
  }
  {
    oss << "Out[";
    oss << "WMAP:" << out.warpMapMain2 << " ";
    oss << "]";
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

void N3DNode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("N3DNode::handleResultData");
  TRACE_FUNC_ENTER();
  const auto phase = data->m_n3d_stage;
  const auto reqNo = data->getRequestNo();
  if (phase == N3D_STAGE_GPU_WARPING) {
    // config buffer to next node
    configureToNext(data);
    if (!data->isFEFMTrigger()) {
      data->onProcessDone(this);
    } else {
      data->m_n3d_stage = N3D_STAGE_LEARNING;
    }
  } else if (phase == N3D_STAGE_LEARNING) {
    data->onProcessDone(this);
  }
  TRACE_FUNC_EXIT();
}

void N3DNode::configureToNext(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  const auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();
  const auto wpeNode = eDPETHMAP_PIPE_NODEID_WPE;
  // output Main2 WarpMap to WPE
  handler->configOutBuffer(srcNodeID, BID_N3D_OUT_WARPMAP_MAIN2, wpeNode);
  // Pass to WPE
  handleDataAndDump(N3D_TO_WPE_WARPMTX, data);
  handleNddDump(TO_DUMP_NDD_N3D, data);
  TRACE_FUNC_EXIT();
}

void N3DNode::cleanUp() {
  VSDOF_LOGI("+");
  m_n3d_hal = nullptr;
  m_priority_queue.clear();
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
