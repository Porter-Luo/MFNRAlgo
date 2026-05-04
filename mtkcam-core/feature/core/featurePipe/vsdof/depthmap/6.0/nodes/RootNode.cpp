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

#define LOG_TAG "DepthMapPipe/D_ROOT"

#include "6.0/nodes/RootNode.h"

#include <sstream>
#include <memory>

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

#define PIPE_CLASS_TAG "D_ROOT"

RootNode::RootNode(const char* name,
                   const NodeID_T& nodeID,
                   const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config) {
  CAM_ULOGM_TAGLIFE("RootNode::ctor");
  this->addWaitQueue(&m_request_queue);
  VSDOF_LOGI("ctor, this(%p)", this);
}

RootNode::~RootNode() {
  CAM_ULOGM_TAGLIFE("RootNode::dtor");
  VSDOF_LOGI("dtor, this(%p)", this);
}

MBOOL RootNode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL RootNode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL RootNode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("RootNode::onData");
  TRACE_FUNC_ENTER();
  bool ret = true;
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    case ROOT_ENQUE:
      m_request_queue.enque(data);
      break;
    default:
      ret = false;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MVOID RootNode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_request_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

MBOOL RootNode::onThreadStop() {
  CAM_ULOGM_TAGLIFE("RootNode::onThreadStop");
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL RootNode::onThreadLoop() {
  RequestPtr data;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_request_queue.deque(data)) {
    VSDOF_LOGE("m_request_queue.deque() failed");
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  data->m_timer.startRoot();
  markNodeEnter(data);
  this->incExtThreadDependency();
  processRoot(data);
  data->m_timer.stopRoot();
  markNodeExit(data);
  this->decExtThreadDependency();

  TRACE_FUNC_EXIT();
  return MTRUE;
}

bool RootNode::processRoot(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("RootNode::processRoot");
  TRACE_FUNC_ENTER();
  // NDD dump before handleData to avoid timing issue
  this->handleNddDump(TO_DUMP_NDD_ROOT, data);

  bool ret = true;
  const auto handler = data->getBufferHandler();

  const bool bNeedFEFM = data->isFEFMTrigger();
  const bool bSkipDepth = data->isSkipDepth();
  const bool bQueuedDepth = data->isQueuedDepth();
  const bool bMEAIDepth = data->isMEAIDepth();

  prepareOIS(data);
  configureToNext(data);

  // There are 3 parallel data paths
  // 1. FEFM -> Calibration path
  // 2. N3D  -> Depth Calculation path
  // 3. ROOT -> Queued Depth path
  if (bNeedFEFM) this->handleData(FEFM_ENQUE, data);
  if (!bSkipDepth) this->handleData(N3D_ENQUE, data);
  if (bMEAIDepth) this->handleData(ME_ENQUE, data);
  if (bQueuedDepth || bSkipDepth) {
    handleResultData(data);
  }
  // handle dump
  {
    this->handleDump(TO_DUMP_YUVS, data);
  }

  data->onProcessDone(this);

  TRACE_FUNC_EXIT();
  return true;
}

bool RootNode::prepareOIS(const RequestPtr& data) {
  bool ret = true;
  VSDOF_LOGD("ReqNo(%u) process start", data->getRequestNo());
  data->m_timer.startRoot();
  auto Get = [&](const uint32_t sensorID,
                 const BufferID_T bufferID) {
    if (m_pipe_usage.isOISOn(sensorID) &&
        data->isOISReady(sensorID)) {
      const auto handler = data->getBufferHandler();
      mcam::IImageBuffer* ptr = nullptr;
      handler->requestBuffer(this->getNodeId(), bufferID, ptr);
      int64_t frameTS = data->getFrameTS(sensorID);
      m_sensor_data_mgr->getOisDisplacement(sensorID, frameTS, ptr);
    }
  };
  if (data->isMasterOIS()) {
    Get(data->getMasterID(), BID_ROOT_IN_OIS_MAIN1);
  }
  if (data->isSlaveOIS()) {
    Get(data->getSlaveID(),  BID_ROOT_IN_OIS_MAIN2);
  }
  data->m_timer.stopRoot();
  VSDOF_LOGD("ReqNo(%u) process done in %d ms",
             data->getRequestNo(), data->m_timer.getElapsedRoot());
  return ret;
}

bool RootNode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("RootNode::handleResultData");
  TRACE_FUNC_ENTER();

  auto markOutBufferAndStatus = [&](const BufferID_T& bufferID,
                                    const int& val) {
    mcam::IImageBuffer* pBuffer = nullptr;
    MRect crop;
    if (data->isExtBuffer(bufferID) &&
        data->getExtBuffer(bufferID, pBuffer, crop)) {
      ::memset(reinterpret_cast<void*>(pBuffer->getBufVA(0)),
               val, pBuffer->getBufSizeInBytes(0));
      pBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
    }
  };

  bool ret = true;
  const auto user = this->getNodeId();
  const uint32_t reqNo = data->getRequestNo();
  const auto handler = data->getBufferHandler();
  // default value
  const int DMBG_DEFAULT_VAL = 0;
  const int DEPTH_DEFAULT_VAL = 255;

  mcam::IImageBuffer* pBuffer = nullptr;
  BufferID_T depthBufferID = __queryDepthBID(data);
  const auto depthBufferName = onDumpBIDToName(depthBufferID);
  uint32_t loopInReqNo = 0;
  BufferID_T GFOutBid = BID_GF_OUT_DMBG;

  if (!handler->isLoopBufferReady(depthBufferID)) {
    // clear all
    markOutBufferAndStatus(GFOutBid, DMBG_DEFAULT_VAL);
    markOutBufferAndStatus(BID_DVS_OUT_UNPROCESS_DEPTH, DEPTH_DEFAULT_VAL);

    handleDataAndDump(REQUEST_DEPTH_NOT_READY, data);

    VSDOF_LOGD("REQ#%u Depth:%s Not Ready!", reqNo, depthBufferName);
  } else {
    // copy queued DMBG into request
    if (data->isExtBuffer(GFOutBid) && (
        !handler->acquireLoopBuffer(user, depthBufferID,
                                    loopInReqNo, pBuffer) ||
        !copyToExtBuffer(pBuffer, data, GFOutBid))) {
      AEE_ASSERT("[Root] Failed to copy %s", onDumpBIDToName(GFOutBid));
      return false;
    }
    // copy queued DepthMap into request
    if (data->isExtBuffer(BID_DVS_OUT_UNPROCESS_DEPTH) && (
        !handler->acquireLoopBuffer(user, depthBufferID,
                                    loopInReqNo, pBuffer) ||
        !copyToExtBuffer(pBuffer, data, BID_DVS_OUT_UNPROCESS_DEPTH))) {
      AEE_ASSERT("[Root] Failed to copy DVS_OUT_UNPROCESS_DEPTH");
      return false;
    }
    // notify pipe
    handleDataAndDump(ROOT_FRAME_DONE, data);

    VSDOF_LOGD("REQ#%u use REQ#%u's %s, depth delay is %u frames!",
                reqNo, loopInReqNo, depthBufferName, reqNo - loopInReqNo);
  }

  // Must not move this line
  if (m_pipe_usage.isTKVSDoFMode()) {
    handleData(GF_EARLY_NOTIFY_P2A, data);
  }

  TRACE_FUNC_EXIT();
  return ret;
}

void RootNode::configureToNext(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  const bool bSkipDepth = data->isSkipDepth();
  const bool bNeedFEFM = data->isFEFMTrigger();
  const auto srcNodeID = this->getNodeId();

  auto ToNext = [&](const NodeID_T dstNodeID) {
    const auto handler = data->getBufferHandler();
    if (data->isMasterOIS()) {
      handler->configOutBuffer(srcNodeID, BID_ROOT_IN_OIS_MAIN1, dstNodeID);
    }
    if (data->isSlaveOIS()) {
      handler->configOutBuffer(srcNodeID, BID_ROOT_IN_OIS_MAIN2, dstNodeID);
    }
  };

  if (!bSkipDepth) {
    ToNext(eDPETHMAP_PIPE_NODEID_N3D);
    ToNext(eDPETHMAP_PIPE_NODEID_WPE);
    ToNext(eDPETHMAP_PIPE_NODEID_SLANT);
  }
  if (bNeedFEFM) {
    ToNext(eDPETHMAP_PIPE_NODEID_FEFM);
  }
  TRACE_FUNC_EXIT();
}

void RootNode::cleanUp() {
  VSDOF_LOGI("+");
  m_request_queue.clear();
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
