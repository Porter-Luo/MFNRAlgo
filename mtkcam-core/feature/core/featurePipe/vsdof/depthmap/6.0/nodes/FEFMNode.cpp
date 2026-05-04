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

#define LOG_TAG "DepthMapPipe/D_FEFM"

#include "6.0/nodes/FEFMNode.h"

#include <memory>
#include <utility>
#include <vector>

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

#define PIPE_CLASS_TAG "D_FEFM"

FEFMNode::FEFMNode(const char* name,
                   const NodeID_T& nodeID,
                   const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config, DEFAULT_CAMTHREAD_PRIORITY) {
  CAM_ULOGM_TAGLIFE("FEFMNode::ctor");
  this->addWaitQueue(&m_request_queue);
  VSDOF_LOGI("ctor, this(%p)", this);
}

FEFMNode::~FEFMNode() {
  CAM_ULOGM_TAGLIFE("FEFMNode::dtor");
  VSDOF_LOGI("dtor, this(%p)", this);
}

MBOOL FEFMNode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("FEFMNode::onData");
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    case FEFM_ENQUE:
      m_request_queue.enque(data);
      break;
    default:
      ret = MFALSE;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL FEFMNode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL FEFMNode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL FEFMNode::onThreadStart() {
  CAM_ULOGM_TAGLIFE("FEFMNode::onThreadStart");
  VSDOF_LOGI("+");
  // apply idle prefer for FEFM enque
  setThreadSetting();

  {
    CAM_ULOGM_TAGLIFE("FEFMNode::init ImgStream");
    m_imgstream = NSImgStream::IImgStream::createInstance(
      EIGHTCC(PIPE_CLASS_TAG));
    NSImgStream::ImgInitParam imgInitParam;
    imgInitParam.mMaxFps = m_pipe_usage.getReqFPS();
    imgInitParam.mPriority = m_pipe_usage.isStereoRecord()
                             ? NSImgStream::IMG_PRIORITY_RECORD
                             : NSImgStream::IMG_PRIORITY_PREVIEW;
    imgInitParam.mMaxNumOfInflightRequests =
      m_pipe_usage.getImgStreamMaxInflightReqNum();
    if (m_imgstream == nullptr || !m_imgstream->init(imgInitParam)) {
      VSDOF_LOGE("ImgStream create instance failed!");
      cleanUp();
      return MFALSE;
    }
  }
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL FEFMNode::onThreadStop() {
  CAM_ULOGM_TAGLIFE("FEFMNode::onThreadStop");
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL FEFMNode::onThreadLoop() {
  RequestPtr data;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_request_queue.deque(data)) {
    VSDOF_LOGE("request deque out of sync");
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  data->m_timer.startFEFM();
  markNodeEnter(data);
  processFEFM(data);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

void FEFMNode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_request_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

bool FEFMNode::processFEFM(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("FEFMNode::processFEFM");
  TRACE_FUNC_ENTER();
  std::shared_ptr<T_Param> param = std::make_shared<T_Param>();
  bool ret = m_flow_option->buildImgParam(this->getNodeId(), data, *param);
  if (!this->isBypassMode()) {
    CookieStore* cookie = nullptr;
    cookie = new CookieStore(data, *this);
    debugImgParams(*param);
    ret &= enqueFeatureStream(param, cookie);
  } else {
    handleResultData(data);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool FEFMNode::enqueFeatureStream(std::shared_ptr<T_Param>& param,
                                  CookieStore* cookie) {
  TRACE_FUNC_ENTER();
  RequestPtr data = cookie->mReq;
  bool ret = true;
  // callback
  param->mpfnCB = &onImgStreamCB;
  param->mpCookie = reinterpret_cast<void*>(cookie);
  // enque
  {
    CAM_ULOGM_TAGLIFE("FEFMNode::enqueFeatureStream");
    VSDOF_LOGD("ReqNo(%u) enque start", data->getRequestNo());
    data->m_timer.startFEFMDrv();
    this->incExtThreadDependency();
    // handles ImgParam lifecycle to ImgStream
    ret = m_imgstream->enque(std::move(param));
  }
  // error handling
  if (!ret) {
    AEE_ASSERT("[FEFMNode] ImgStream enque failed");
    return ret;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void FEFMNode::onImgStreamCB(const std::shared_ptr<const T_Param> param) {
  TRACE_FUNC_ENTER();
  CookieStore* cookie = reinterpret_cast<CookieStore*>(param->mpCookie);
  class FEFMNode& user = reinterpret_cast<class FEFMNode&>(cookie->mNode);
  RequestPtr data = cookie->mReq;
  delete cookie;
  data->m_timer.stopFEFMDrv();
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms, T_Param ref count=%ld",
             data->getRequestNo(), data->m_timer.getElapsedFEFMDrv(),
             param.use_count());
  user.handleResultData(data);
  user.decExtThreadDependency();
  // lifecycel of T_Param ends here!!!
  TRACE_FUNC_EXIT();
}

void FEFMNode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("FEFMNode::handleResultData");
  TRACE_FUNC_ENTER();
  // stop overall timer
  data->m_timer.stopFEFM();
  markNodeExit(data);
  // check flush status
  if (!mpNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH)) {
    // config buffer to next node
    configureToNext(data);
  }
  // request done section
  data->onProcessDone(this);
  TRACE_FUNC_EXIT();
}

void FEFMNode::configureToNext(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  // NDD dump before handleData to avoid timing issue
  this->handleNddDump(TO_DUMP_NDD_FEFM, data);

  auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();
  const auto dstNodeID = eDPETHMAP_PIPE_NODEID_N3D;
  // configure FEFM buffers for N3D
  handler->configOutBuffer(srcNodeID, BID_FEFM_OUT_FE2BO, dstNodeID);
  handler->configOutBuffer(srcNodeID, BID_FEFM_OUT_FE2CO, dstNodeID);
  handler->configOutBuffer(srcNodeID, BID_FEFM_OUT_FE1BO, dstNodeID);
  handler->configOutBuffer(srcNodeID, BID_FEFM_OUT_FE1CO, dstNodeID);
  handler->configOutBuffer(srcNodeID, BID_FEFM_OUT_FMBO_LR, dstNodeID);
  handler->configOutBuffer(srcNodeID, BID_FEFM_OUT_FMBO_RL, dstNodeID);
  handler->configOutBuffer(srcNodeID, BID_FEFM_OUT_FMCO_LR, dstNodeID);
  handler->configOutBuffer(srcNodeID, BID_FEFM_OUT_FMCO_RL, dstNodeID);
  // handle data
  this->handleDataAndDump(FEFM_TO_N3D_FEOFMO, data);
  TRACE_FUNC_EXIT();
}

void FEFMNode::cleanUp() {
  VSDOF_LOGI("+");
  if (m_imgstream != nullptr) {
    CAM_ULOGM_TAGLIFE("FEFMNode::uninit ImgStream");
    m_imgstream->uninit();
    m_imgstream = nullptr;
  }
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
