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

#include "6.0/nodes/DVPNode.h"

#include <memory>

#include "./camera_custom_stereo.h"

#include "6.0/utils/Log.h"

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
  CAM_ULOGM_TAGLIFE("DVPNode::ctor");
  this->addWaitQueue(&m_request_y8_queue);
  VSDOF_LOGI("ctor, this:%p", this);
}

DVPNode::~DVPNode() {
  CAM_ULOGM_TAGLIFE("DVPNode::dtor");
  VSDOF_LOGI("dtor, this:%p", this);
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
  // apply idle prefer for DVP enque
  setThreadSetting();

  {
    CAM_ULOGM_TAGLIFE("DVPNode::init DPEStream");
    m_dpe_stream = DPEV4L2Stream::createInstance();
    if (m_dpe_stream == nullptr || !m_dpe_stream->init()) {
      VSDOF_LOGE("DPE Stream create instance failed!");
      AEE_ASSERT("\nCRDISPATCH_KEY:DPE-Driver");
      return MFALSE;
    }
  }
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

bool DVPNode::processDVP(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DVPNode::processDVP");
  TRACE_FUNC_ENTER();
  auto param = std::make_shared<DPEParamV4L2>();
  bool ret = m_flow_option->buildDPEParam(this->getNodeId(), data, *param);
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

bool DVPNode::enqueFeatureStream(std::shared_ptr<DPEParamV4L2>& param,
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
    CAM_ULOGM_TAGLIFE("DVPNode::enqueFeatureStream");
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

    data->m_timer.startDVPDrv();
    this->incExtThreadDependency();
    ret = m_dpe_stream->EGNenque(*param);
    // user must hold DPEParamV4L2 lifecycle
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
  // NDD dump before handleData to avoid timing issue
  handleNddDump(TO_DUMP_NDD_DVP, data);

  const auto handler = data->getBufferHandler();
  const auto src = this->getNodeId();
  const auto dst = eDPETHMAP_PIPE_NODEID_GF;
  mcam::IImageBuffer* pOut = nullptr;
  const auto depthBID = m_pipe_usage.isWMFOn() ? BID_WMF_OUT_DMW
                                               : BID_ASF_OUT_HF;
  const auto cfmBID = (m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn())
                                                ? BID_OCC_OUT_CFM_M_NONSLANT
                                                : BID_OCC_OUT_CFM_M;
  if (handler->getEnqueBuffer(src, depthBID, pOut)) {
    pOut->syncCache(mcam::eCACHECTRL_INVALID);
    // DVP -> GF
    if (m_flow_option->checkConnected(DVP_TO_GF_DMW_N_DEPTH)) {
      handler->configOutBuffer(src, depthBID, dst);
      handler->configOutBuffer(src, cfmBID, dst);
      // deliver to GF if debugInk need only
      if (m_pipe_usage.getDebugInk() == IDepthMapPipe::DEBUG_IMG_NOC) {
        const auto nocBID = (m_pipe_usage.isSlantCamera() ||
                             m_pipe_usage.isOISOn())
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
        << " Config_Meta:" << param.ConfigBuffer.Dpe_Config_Meta
        << "] ";
  }
  {
    oss << "Out["
        << "CRM:" << param.ConfigBuffer.Dpe_OutBuf_CRM
        << " RD:" << param.ConfigBuffer.Dpe_OutBuf_WMF_RD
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
    {
      CAM_ULOGM_TAGLIFE("DVPNode::uninit DPEStream");
      m_dpe_stream->uninit();
    }
    {
      CAM_ULOGM_TAGLIFE("DVPNode::destroy DPEStream");
      m_dpe_stream->destroyInstance();
      m_dpe_stream = nullptr;
    }
  }
  m_request_y8_queue.clear();
  m_map.clear();
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
