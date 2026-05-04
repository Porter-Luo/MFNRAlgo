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

#define LOG_TAG "DepthMapPipe/D_WPE"

#include "6.0/nodes/WPENode.h"

#include <memory>
#include <utility>

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

#define PIPE_CLASS_TAG "D_WPE"

WPENode::WPENode(const char* name,
                 const NodeID_T& nodeID,
                 const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config) {
  CAM_ULOGM_TAGLIFE("WPENode::ctor");
  this->addWaitQueue(&m_request_queue);
  VSDOF_LOGI("ctor, this(%p)", this);
}

WPENode::~WPENode() {
  CAM_ULOGM_TAGLIFE("WPENode::dtor");
  VSDOF_LOGI("dtor, this(%p)", this);
}

MBOOL WPENode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("WPENode::onData");
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    case N3D_TO_WPE_WARPMTX:
      m_request_queue.enque(data);
      break;
    default:
      ret = MFALSE;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL WPENode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL WPENode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL WPENode::onThreadStart() {
  CAM_ULOGM_TAGLIFE("WPENode::onThreadStart");
  VSDOF_LOGI("+");
  // apply idle prefer for WPE enque
  setThreadSetting();
  // Create ImgStream instance
  {
    CAM_ULOGM_TAGLIFE("WPENode::init ImgStream");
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

MBOOL WPENode::onThreadStop() {
  CAM_ULOGM_TAGLIFE("WPENode::onThreadStop");
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL WPENode::onThreadLoop() {
  RequestPtr data;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_request_queue.deque(data)) {
    VSDOF_LOGE("request deque out of sync");
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  data->m_timer.startWPE();
  markNodeEnter(data);
  processWPE(data);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID WPENode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_request_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

bool WPENode::processWPE(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("WPENode::processWPE");
  TRACE_FUNC_ENTER();
  std::shared_ptr<T_Param> param = std::make_shared<T_Param>();
  bool ret = m_flow_option->buildImgParam(this->getNodeId(), data, *param);
  if (!this->isBypassMode() && !data->isPowerSaving()) {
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

bool WPENode::enqueFeatureStream(std::shared_ptr<T_Param>& param,
                                 CookieStore* cookie) {
  TRACE_FUNC_ENTER();
  RequestPtr data = cookie->mReq;
  bool ret = true;
  // callback
  param->mpfnCB = &onImgStreamCB;
  param->mpCookie = reinterpret_cast<void*>(cookie);
  // enque
  {
    CAM_ULOGM_TAGLIFE("WPENode::enqueFeatureStream");
    VSDOF_LOGD("ReqNo(%u) enque start", data->getRequestNo());
    data->m_timer.startWPEDrv();
    this->incExtThreadDependency();
    // handles ImgParam lifecycle to ImgStream
    ret = m_imgstream->enque(std::move(param));
  }
  // error handling
  if (!ret) {
    AEE_ASSERT("[WPENode] ImgStream enque failed");
    return ret;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void WPENode::onImgStreamCB(const std::shared_ptr<const T_Param> param) {
  TRACE_FUNC_ENTER();
  CookieStore* cookie = reinterpret_cast<CookieStore*>(param->mpCookie);
  class WPENode& user = reinterpret_cast<class WPENode&>(cookie->mNode);
  RequestPtr data = cookie->mReq;
  delete cookie;
  data->m_timer.stopWPEDrv();
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms, T_Param ref count=%ld",
             data->getRequestNo(), data->m_timer.getElapsedWPEDrv(),
             param.use_count());
  user.handleResultData(data);
  user.decExtThreadDependency();
  // lifecycel of T_Param ends here!!!
  TRACE_FUNC_EXIT();
}

void WPENode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("WPENode::handleResultData");
  TRACE_FUNC_ENTER();
  // stop overall timer
  data->m_timer.stopWPE();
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

void WPENode::configureToNext(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  // NDD dump before handleData to avoid timing issue
  this->handleNddDump(TO_DUMP_NDD_WPE, data);

  const auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();
  const auto dstNodeID = eDPETHMAP_PIPE_NODEID_DVS;

  auto ToNext = [&](const NodeID_T dstNodeID, const BufferID_T bufferID) {
    handler->configOutBuffer(srcNodeID, bufferID, dstNodeID);
  };

  mcam::IImageBuffer* pMV_Y = nullptr;
  mcam::IImageBuffer* pSV_Y = nullptr;
  mcam::IImageBuffer* pGrid  = nullptr;

  if (handler->getEnqueBuffer(srcNodeID, BID_WPE_OUT_MV_Y, pMV_Y)) {
    pMV_Y->syncCache(mcam::eCACHECTRL_INVALID);
  }
  if (handler->getEnqueBuffer(srcNodeID, BID_WPE_OUT_SV_Y, pSV_Y)) {
    pSV_Y->syncCache(mcam::eCACHECTRL_INVALID);
  }
  // make MV_Y loop buffer if ME or P4 is enabled
  if (!data->isPowerSaving() && (data->isMEAIDepth() || data->isDpeP4())) {
    handler->makeLoopBuffer(srcNodeID, BID_WPE_OUT_MV_Y);
  }
  // make SV_Y loop buffer if P4 is enabled
  if (!data->isPowerSaving() && data->isDpeP4()) {
    handler->makeLoopBuffer(srcNodeID, BID_WPE_OUT_SV_Y);
  }
  //
  if (handler->getEnqueBuffer(srcNodeID, BID_WPE_IN_WARPMAP_MAIN1, pGrid)) {
    if (m_pipe_usage.isGFMode()) {
      pGrid->syncCache(mcam::eCACHECTRL_INVALID);
      ToNext(eDPETHMAP_PIPE_NODEID_GFAF, BID_WPE_IN_WARPMAP_MAIN1);
    }
  }

  ToNext(eDPETHMAP_PIPE_NODEID_DVS, BID_WPE_OUT_MV_Y);
  ToNext(eDPETHMAP_PIPE_NODEID_DVS, BID_WPE_OUT_SV_Y);

  this->handleDataAndDump(WPE_TO_DVS_WARP_IMG, data);
  TRACE_FUNC_EXIT();
}

void WPENode::cleanUp() {
  VSDOF_LOGI("+");
  if (m_imgstream != nullptr) {
    CAM_ULOGM_TAGLIFE("WPENode::uninit ImgStream");
    m_imgstream->uninit();
    m_imgstream = nullptr;
  }
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
