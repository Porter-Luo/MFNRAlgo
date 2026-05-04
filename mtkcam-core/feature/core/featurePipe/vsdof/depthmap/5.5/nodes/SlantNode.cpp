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

#define LOG_TAG "DepthMapPipe/D_Slant"

#include "5.5/nodes/SlantNode.h"

#include <memory>

#include "5.5/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

SlantNode::SlantNode(const char* name,
                     const NodeID_T& nodeID,
                     const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config) {
  VSDOF_LOGI("+, this(%p)", this);
  this->addWaitQueue(&m_request_queue);
  VSDOF_LOGI("-");
}

SlantNode::~SlantNode() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
}

MBOOL SlantNode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL SlantNode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL SlantNode::onThreadStart() {
  CAM_ULOGM_TAGLIFE("SlantNode::onThreadStart");
  VSDOF_LOGI("+");
  queryImgSizeInfo();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL SlantNode::onThreadStop() {
  CAM_ULOGM_TAGLIFE("SlantNode::onThreadStop");
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL SlantNode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("SlantNode::onData");
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  const uint32_t reqNo = data->getRequestNo();
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    case DVS_TO_SLANT_NOC_CFM:
    case DLDEPTH_TO_SLANT_DEPTH:
      m_request_queue.enque(data);
      break;
    default:
      ret = MFALSE;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL SlantNode::onThreadLoop() {
  RequestPtr data;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_request_queue.deque(data)) {
    VSDOF_LOGE("request deque failed");
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  data->m_timer.startSlant();
  markNodeEnter(data);
  this->incExtThreadDependency();
  processSlant(data);
  data->m_timer.stopSlant();
  markNodeExit(data);
  this->decExtThreadDependency();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

void SlantNode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_request_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

bool SlantNode::processSlant(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("SlantNode::processSlant");
  TRACE_FUNC_ENTER();
  bool ret = true;
  const auto srcNodeID = this->getNodeId();
  const auto reqNo = data->getRequestNo();
  const bool isDVS2Slant = m_flow_option->checkConnected(DVS_TO_SLANT_NOC_CFM);
  const bool isDL2Slant = m_flow_option->checkConnected(DLDEPTH_TO_SLANT_DEPTH);
  // request buffer
  const auto handler = data->getBufferHandler();
  mcam::IImageBuffer* pNOC = nullptr;
  mcam::IImageBuffer* pNOC_NonSlant = nullptr;
  mcam::IImageBuffer* pCFM = nullptr;
  mcam::IImageBuffer* pCFM_NonSlant = nullptr;
  mcam::IImageBuffer* pDEPTH = nullptr;
  mcam::IImageBuffer* pDEPTH_NonSlant = nullptr;
  mcam::IImageBuffer* pDLCFM = nullptr;
  mcam::IImageBuffer* pDLCFM_NonSlant = nullptr;

  if (isDVS2Slant) {
    const auto NOC = BID_OCC_OUT_NOC_M;
    const auto NOC_NONSLANT = BID_OCC_OUT_NOC_M_NONSLANT;
    const auto CFM = BID_OCC_OUT_CFM_M;
    const auto CFM_NONSLANT = BID_OCC_OUT_CFM_M_NONSLANT;
    // NOC&CFM
    ret &= handler->getEnqueBuffer(srcNodeID, NOC, pNOC) &&
           handler->getEnqueBuffer(srcNodeID, CFM, pCFM);
    handler->requestBuffer(srcNodeID, NOC_NONSLANT, pNOC_NonSlant);
    handler->requestBuffer(srcNodeID, CFM_NONSLANT, pCFM_NonSlant);
    if (!ret) {
      VSDOF_LOGE("Failed to get Slant Input Buffer "
                 "[NOC:%p CFM:%p NOC_NonSlant:%p CFM_NonSlant:%p]",
                 static_cast<void*>(pNOC),
                 static_cast<void*>(pCFM),
                 static_cast<void*>(pNOC_NonSlant),
                 static_cast<void*>(pCFM_NonSlant));
      return false;
    }
  } else if (isDL2Slant) {
    const auto DLDEPTH = BID_DLDEPTH_INTERNAL_DEPTHMAP;
    const auto DLDEPTH_NON_SLANT = BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT;
    const auto DLCFM = BID_DLDEPTH_OUT_CFM_M;
    const auto DLCFM_NONSLANT = BID_DLDEPTH_OUT_CFM_M_NONSLANT;
    // DLDepth&CFM
    ret &= handler->getEnqueBuffer(srcNodeID, DLDEPTH, pDEPTH) &&
           handler->getEnqueBuffer(srcNodeID, DLCFM, pDLCFM);
    handler->requestBuffer(srcNodeID, DLDEPTH_NON_SLANT, pDEPTH_NonSlant);
    handler->requestBuffer(srcNodeID, DLCFM_NONSLANT, pDLCFM_NonSlant);
    if (!ret) {
      VSDOF_LOGE("Failed to get Slant Input Buffer "
                 "[DLDEPTH:%p DLCFM:%p DLDEPTH_NonSlant:%p DLCFM_NonSlant:%p]",
                 static_cast<void*>(pDEPTH),
                 static_cast<void*>(pDLCFM),
                 static_cast<void*>(pDEPTH_NonSlant),
                 static_cast<void*>(pDLCFM_NonSlant));
      return false;
    }
  }
  int32_t executeTime = 0;
  VSDOF_LOGD("ReqNo(%u) enque start", reqNo);
  if (!this->isBypassMode() && !data->isPowerSaving()) {
    const auto rotAngle = 360 - StereoSettingProvider::getModuleRotation();
    data->m_timer.startSlantAlgo();
    if (isDVS2Slant) {
      {
        CAM_ULOGM_TAGLIFE("SlantNode::rotateNOC");
        ret &= runSwRotate(pNOC, pNOC_NonSlant,
                           m_noc_size, m_noc_nonslant_size,
                           rotAngle, 255);
      }
      {
        CAM_ULOGM_TAGLIFE("SlantNode::rotateCFM");
        ret &= runSwRotate(pCFM, pCFM_NonSlant,
                           m_cfm_size, m_cfm_nonslant_size,
                           rotAngle, 0);
      }
    } else if (isDL2Slant) {
      {
        CAM_ULOGM_TAGLIFE("SlantNode::rotateDepth");
        ret &= runSwRotate(pDEPTH, pDEPTH_NonSlant,
                           m_dldepth_size, m_dldepth_nonslant_size,
                           rotAngle, 255);
      }
      {
        CAM_ULOGM_TAGLIFE("SlantNode::rotateDLCFM");
        ret &= runSwRotate(pDLCFM, pDLCFM_NonSlant,
                           m_dlcfm_size, m_dlcfm_nonslant_size,
                           rotAngle, 0);
      }
      if (m_pipe_usage.getDebugInk() == IDepthMapPipe::DEBUG_IMG_NOC) {
        {
          CAM_ULOGM_TAGLIFE("SlantNode::rotateNOC");
          bool debugInkRet = true;
          const auto NOC = BID_OCC_OUT_NOC_M;
          const auto NOC_NONSLANT = BID_OCC_OUT_NOC_M_NONSLANT;
          debugInkRet &= handler->getEnqueBuffer(srcNodeID, NOC, pNOC);
          debugInkRet &= handler->requestBuffer(srcNodeID,
                                                NOC_NONSLANT, pNOC_NonSlant);
          if (!debugInkRet) {
            VSDOF_LOGE("Failed to get DebugInk Buffer "
                       "[NOC:%p NOC_NonSlant:%p]",
                        static_cast<void*>(pNOC),
                        static_cast<void*>(pNOC_NonSlant));
            return false;
          }
          ret &= runSwRotate(pNOC, pNOC_NonSlant,
                             m_noc_size, m_noc_nonslant_size,
                             rotAngle, 255);
        }
      }
    } else {
      VSDOF_LOGE("undefined flow in slant node");
      ret = false;
    }
    data->m_timer.stopSlantAlgo();
    executeTime = data->m_timer.getElapsedSlantAlgo();
  }
  handleResultData(data);
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms", reqNo, executeTime);
  TRACE_FUNC_EXIT();
  return ret;
}

void SlantNode::queryImgSizeInfo() {
  TRACE_FUNC_ENTER();
  auto const pSizePrvder = IStereoSizeProvider::getInstance();
  auto scenario = m_pipe_usage.getStereoScenario();
  // NOC
  m_noc_size = pSizePrvder->getBufferSize(E_NOC, scenario);
  m_noc_nonslant_size = pSizePrvder->getBufferSize(E_NOC, scenario, false);
  // CFM
  m_cfm_size = pSizePrvder->getBufferSize(E_CFM_M, scenario);
  m_cfm_nonslant_size = pSizePrvder->getBufferSize(E_CFM_M, scenario, false);
  // DLDepth
  m_dldepth_size = pSizePrvder->getBufferSize(E_VAIDEPTH_DEPTHMAP, scenario);
  m_dldepth_nonslant_size =
    pSizePrvder->getBufferSize(E_VAIDEPTH_DEPTHMAP, scenario, false);
  // DLDepth CFM
  m_dlcfm_size = pSizePrvder->getBufferSize(E_VAIDEPTH_DEPTHMAP, scenario);
  m_dlcfm_nonslant_size =
    pSizePrvder->getBufferSize(E_VAIDEPTH_DEPTHMAP, scenario, false);
  TRACE_FUNC_EXIT();
}

bool SlantNode::runSwRotate(mcam::IImageBuffer* const pIn,
                            mcam::IImageBuffer* const pOut,
                            const StereoHAL::StereoArea& inArea,
                            const StereoHAL::StereoArea& outArea,
                            const int32_t& rotAngle,
                            const uint32_t& boundValue) const {
  TRACE_FUNC_ENTER();
  bool ret = true;
  pIn->syncCache(mcam::eCACHECTRL_INVALID);
  AlgoSWUtil::NNRotInfo info(pIn, pOut, inArea, outArea, rotAngle, boundValue);
  ret = AlgoSWUtil::runNNRotate(info);
  if (!ret) {
    AEE_ASSERT("runSwRotate Failed");
    return false;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void SlantNode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("SlantNode::handleResultData");
  TRACE_FUNC_ENTER();
  configureToNext(data);
  data->onProcessDone(this);
  TRACE_FUNC_EXIT();
}

bool SlantNode::configureToNext(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  const auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();
  bool ret = true;
  if (m_flow_option->checkConnected(SLANT_TO_DVP_NOC_CFM)) {
    const auto dstNodeID = eDPETHMAP_PIPE_NODEID_DVP;
    handler->configOutBuffer(srcNodeID, BID_OCC_OUT_NOC_M_NONSLANT, dstNodeID);
    handler->configOutBuffer(srcNodeID, BID_OCC_OUT_CFM_M_NONSLANT, dstNodeID);
    handler->configOutBuffer(srcNodeID, BID_WPE_OUT_MV_Y, dstNodeID);

    this->handleDataAndDump(SLANT_TO_DVP_NOC_CFM, data);
  } else if (m_flow_option->checkConnected(SLANT_TO_GF_DEPTH_CFM)) {
    const auto dstNodeID = eDPETHMAP_PIPE_NODEID_GF;
    handler->configOutBuffer(srcNodeID,
                             BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT, dstNodeID);
    handler->configOutBuffer(srcNodeID,
                             BID_DLDEPTH_OUT_CFM_M_NONSLANT, dstNodeID);

    this->handleDataAndDump(SLANT_TO_GF_DEPTH_CFM, data);
  } else if (m_flow_option->checkConnected(SLANT_OUT_DEPTHMAP)) {
    ret &= onHandle3rdPartyFlowDone(data);
  } else {
    VSDOF_LOGE("undefined handle Slant done");
    ret = false;
  }
  this->handleNddDump(TO_DUMP_NDD_SLANT, data);
  TRACE_FUNC_EXIT();
  return ret;
}

void SlantNode::cleanUp() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
