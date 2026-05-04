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

#define LOG_TAG "DepthMapPipe/DepthMapPipeNode"

#include "6.0/DepthMapPipeNode.h"

#include <sys/resource.h>
#include <time.h>
#include <fstream>
#include <string>
#include <memory>
#include <vector>
#include <utility>

#include "DebugUtil.h"

#include "6.0/utils/Log.h"
#include "6.0/bufferPoolMgr/NodeBufferHandler.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

NodeSignal::NodeSignal() : mSignal(0), mStatus(0) {}

NodeSignal::~NodeSignal() {}

MVOID NodeSignal::setStatus(Status status) {
  std::unique_lock<std::mutex> lock(mMutex);
  mStatus |= status;
}

MVOID NodeSignal::clearStatus(Status status) {
  std::unique_lock<std::mutex> lock(mMutex);
  mStatus &= ~status;
}

MBOOL NodeSignal::getStatus(Status status) {
  std::unique_lock<std::mutex> lock(mMutex);
  return (mStatus & status);
}

const char* DepthMapDataHandler::ID2Name(DataID id) {
#define MAKE_NAME_CASE(name) \
  case name:                 \
    return #name;

  switch (id) {
    MAKE_NAME_CASE(ID_INVALID);

    MAKE_NAME_CASE(ROOT_ENQUE);

    MAKE_NAME_CASE(FEFM_ENQUE);
    MAKE_NAME_CASE(N3D_ENQUE);
    MAKE_NAME_CASE(ME_ENQUE);

    MAKE_NAME_CASE(FEFM_TO_N3D_FEOFMO);

    MAKE_NAME_CASE(N3D_TO_WPE_WARPMTX);

    MAKE_NAME_CASE(WPE_TO_DVS_WARP_IMG);

    MAKE_NAME_CASE(DVS_TO_DLDEPTH_MVSV_NOC);
    MAKE_NAME_CASE(DVS_TO_DVP_NOC_CFM);
    MAKE_NAME_CASE(DVS_TO_GFAF_NOC_CFM);
    MAKE_NAME_CASE(DVS_TO_SLANT_NOC_CFM);

    MAKE_NAME_CASE(DVP_TO_GF_DMW_N_DEPTH);

    MAKE_NAME_CASE(ME_TO_DLDEPTH_WARP_PRE);

    MAKE_NAME_CASE(DLDEPTH_TO_GF_DEPTHMAP);
    MAKE_NAME_CASE(DLDEPTH_TO_SLANT_DEPTH);

    MAKE_NAME_CASE(SLANT_TO_DVP_NOC_CFM);
    MAKE_NAME_CASE(SLANT_TO_GF_DEPTH_CFM);

    MAKE_NAME_CASE(GFAF_TO_GF);
    // DepthMap output
    MAKE_NAME_CASE(GF_OUT_DMBG);
    MAKE_NAME_CASE(GF_OUT_INTERNAL_DMBG);
    MAKE_NAME_CASE(DEPTHMAP_META_OUT);

    MAKE_NAME_CASE(DVS_OUT_DEPTHMAP);
    MAKE_NAME_CASE(DVS_OUT_INTERNAL_DEPTH);

    MAKE_NAME_CASE(DVP_OUT_DEPTHMAP);
    MAKE_NAME_CASE(DVP_OUT_INTERNAL_DEPTH);

    MAKE_NAME_CASE(DLDEPTH_OUT_DEPTHMAP);
    MAKE_NAME_CASE(DLDEPTH_OUT_INTERNAL_DEPTH);

    MAKE_NAME_CASE(GF_OUT_DEPTHMAP);
    MAKE_NAME_CASE(GF_OUT_INTERNAL_DEPTH);

    MAKE_NAME_CASE(SLANT_OUT_INTERNAL_DEPTH);
    MAKE_NAME_CASE(SLANT_OUT_DEPTHMAP);

    MAKE_NAME_CASE(DEPTHPIPE_BUF_RELEASED_DEPTH);
    MAKE_NAME_CASE(DEPTHPIPE_BUF_RELEASED_FE);
    MAKE_NAME_CASE(ROOT_FRAME_DONE);
    MAKE_NAME_CASE(NOTIFY_PS_EVENT);
    MAKE_NAME_CASE(ERROR_OCCUR_NOTIFY);
    MAKE_NAME_CASE(QUEUED_FLOW_DONE);
    MAKE_NAME_CASE(REQUEST_DEPTH_NOT_READY);
    MAKE_NAME_CASE(GF_EARLY_NOTIFY_P2A);

    MAKE_NAME_CASE(TO_DUMP_MAPPINGS);
    MAKE_NAME_CASE(TO_DUMP_YUVS);

    // NDD
    MAKE_NAME_CASE(TO_DUMP_NDD_ROOT);
    MAKE_NAME_CASE(TO_DUMP_NDD_FEFM);
    MAKE_NAME_CASE(TO_DUMP_NDD_N3D);
    MAKE_NAME_CASE(TO_DUMP_NDD_ME);
    MAKE_NAME_CASE(TO_DUMP_NDD_WPE);
    MAKE_NAME_CASE(TO_DUMP_NDD_SLANT);
    MAKE_NAME_CASE(TO_DUMP_NDD_DVS);
    MAKE_NAME_CASE(TO_DUMP_NDD_DVP);
    MAKE_NAME_CASE(TO_DUMP_NDD_DLDEPTH);
    MAKE_NAME_CASE(TO_DUMP_NDD_GFAF);
    MAKE_NAME_CASE(TO_DUMP_NDD_GF);
  }
  VSDOF_LOGW(" unknown id:%d", id);
  return "UNKNOWN";
#undef MAKE_NAME_CASE
}

DepthMapPipeNode::DepthMapPipeNode(const char* name,
                                   const NodeID_T& nodeID,
                                   const PipeNodeConfigs& config,
                                   const int32_t priority)
    : CamThreadNode(name, SCHED_OTHER, priority),
      m_flow_option(config.m_flow_option),
      m_pipe_usage(config.m_pipe_usage),
      m_node_id(nodeID) {
  VSDOF_LOGI("+, this(%p)", this);
  // set if node is bypassed or not
  initBypassMode(name);
  // 3A operation may cost time, so we only extract by sensor id once
  extract_by_SensorOpenId(&m_dump_hint, m_pipe_usage.getFakeMasterSensorID());
  VSDOF_LOGI("-, %s isBypass(%d)", name, m_is_bypassed);
}

DepthMapPipeNode::~DepthMapPipeNode() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
}

bool DepthMapPipeNode::onDump(DataID id, const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  const char* nodeName = getName();
  const char* dataName = ID2Name(id);
  const NodeID_T nodeID = getNodeId();
  if (!checkToDump(id)) {
    ret = false;
  } else {
    ret = data->dump(id, dataName, nodeID, nodeName, &m_dump_hint, 0);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapPipeNode::onNddDump(DataID dataID, const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  bool ret = data->dumpNdd(dataID, ID2Name(dataID), getNodeId(), getName());
  TRACE_FUNC_EXIT();
  return ret;
}

void DepthMapPipeNode::markNodeEnter(const RequestPtr& data) const {
  CAM_ULOG_ENTER(this, Utils::ULog::REQ_DEPTH_REQUEST, data->getRequestNo());
}

void DepthMapPipeNode::markNodeExit(const RequestPtr& data) const {
  CAM_ULOG_EXIT(this, Utils::ULog::REQ_DEPTH_REQUEST, data->getRequestNo());
}

bool DepthMapPipeNode::handleData(DataID id, const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  bool bConnect = m_flow_option->checkConnected(id);
  if (bConnect) {
    CamThreadNode<DepthMapDataHandler>::handleData(id, data);
    return true;
  }
  TRACE_FUNC_EXIT();
  return false;
}

bool DepthMapPipeNode::handleDump(DataID id, const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  if (!data->needNddDump() && data->needDump()) {
    ret = this->onDump(id, data);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapPipeNode::handleNddDump(DataID id, const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  if (data->needNddDump())
    ret = this->onNddDump(id, data);
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapPipeNode::handleDataAndDump(DataID id, const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  bool ret = this->handleDump(id, data) &
             this->handleData(id, data);
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapPipeNode::onHandle3rdPartyFlowDone(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DepthMapPipeNode::onHandle3rdPartyFlowDone");
  TRACE_FUNC_ENTER();
  bool ret = true;
  const auto user = this->getNodeId();
  const auto userName = onNodeIDToName(user);
  const auto reqNo = data->getRequestNo();
  const auto handler = data->getBufferHandler();

  // cache latest depth info
  DataID directDataID = ID_INVALID, queuedDataID = ID_INVALID;
  BufferID_T bufferID = BID_INVALID;
  {
    __mapOutputOnFlowType(data, directDataID, queuedDataID, bufferID);

    mcam::IImageBuffer* pBuffer = nullptr;
    if (handler->makeLoopBuffer(user, bufferID) &&
        handler->getEnqueBuffer(user, bufferID, pBuffer)) {
      // sync cache
      pBuffer->syncCache(mcam::eCACHECTRL_INVALID);
      // copy internal buffer to external buffer
      if (!copyToExtBuffer(pBuffer, data, BID_DVS_OUT_UNPROCESS_DEPTH)) {
        AEE_ASSERT("User:%s Failed to copy DVS_OUT_UNPROCESS_DEPTH", userName);
        return false;
      }
      // dump and callback
      handleDataAndDump(directDataID, data);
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

bool DepthMapPipeNode::__rotateBuffer(mcam::IImageBuffer* pSrcBuffer,
                                      mcam::IImageBuffer* pDstBuffer,
                                      const ENUM_ROTATION& rotation) {
  CAM_ULOGM_TAGLIFE("DepthMapPipeNode::__rotateBuffer");
  TRACE_FUNC_ENTER();
  MUINT8* pSrc = reinterpret_cast<MUINT8*>(pSrcBuffer->getBufVA(0));
  MSize srcSize = pSrcBuffer->getImgSize();
  MUINT8* pDst = reinterpret_cast<MUINT8*>(pDstBuffer->getBufVA(0));
  MSize dstSize = pDstBuffer->getImgSize();

  MUINT8 padding = 0;
  MINT32 writeRow = 0;
  MINT32 writeCol = 0;
  MINT32 writePos = 0;
  const MINT32 BUFFER_LEN = srcSize.w * srcSize.h;

  if (eRotate_180 == rotation) {
    padding = srcSize.w - dstSize.w;
    writeRow = 0;
    writeCol = 0;
    writePos = 0;
    for (int i = BUFFER_LEN - 1; i >= 0; --i) {
      if (srcSize.w - (i % srcSize.w) <= padding) {  // crop
        continue;
      }
      *(pDst + writePos) = *(pSrc + i);

      ++writePos;
      ++writeCol;
      if (writeCol >= dstSize.w) {
        ++writeRow;
        writeCol = 0;
        writePos = dstSize.w * writeRow;
      }
    }
  } else if (eRotate_270 == rotation) {  // 270
    if (srcSize.w > dstSize.h)
      padding = srcSize.w - dstSize.h;
    else
      padding = srcSize.h - dstSize.w;
    writeRow = 0;
    writeCol = dstSize.w - 1;
    writePos = writeCol;
    for (int i = BUFFER_LEN - 1; i >= 0; --i) {
      if (srcSize.w - (i % srcSize.w) <= padding) {  // crop
        continue;
      }
      *(pDst + writePos) = *(pSrc + i);

      writePos += dstSize.w;
      ++writeRow;
      if (writeRow >= dstSize.h) {
        writeRow = 0;
        --writeCol;
        writePos = writeCol;
      }
    }
  } else if (eRotate_90 == rotation) {  // 90
    if (srcSize.w > dstSize.h)
      padding = srcSize.w - dstSize.h;
    else
      padding = srcSize.h - dstSize.w;
    writeRow = dstSize.h - 1;
    writeCol = 0;
    writePos = dstSize.h * dstSize.w - dstSize.w;
    for (int i = BUFFER_LEN - 1; i >= 0; --i) {
      if (srcSize.w - (i % srcSize.w) <= padding) {  // crop
        continue;
      }
      *(pDst + writePos) = *(pSrc + i);

      writePos -= dstSize.w;
      --writeRow;
      if (writeRow < 0) {
        writeRow = dstSize.h - 1;
        ++writeCol;
        writePos = dstSize.h * dstSize.w - (dstSize.w - writeCol);
      }
    }
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool DepthMapPipeNode::__mapOutputOnFlowType(const RequestPtr& data,
                                             DataID& directDataID,
                                             DataID& queuedDataID,
                                             BufferID_T& bufferID) const {
  TRACE_FUNC_ENTER();
  bool ret = true;
  const auto user = this->getNodeId();
  bufferID = __queryDepthBID(data);
  // DVS
  if (user == eDPETHMAP_PIPE_NODEID_DVS) {
    directDataID = DVS_OUT_DEPTHMAP;
    queuedDataID = DVS_OUT_INTERNAL_DEPTH;
  // DVP
  } else if (user == eDPETHMAP_PIPE_NODEID_DVP) {
    directDataID = DVP_OUT_DEPTHMAP;
    queuedDataID = DVP_OUT_INTERNAL_DEPTH;
  // DLDEPTH
  } else if (user == eDPETHMAP_PIPE_NODEID_DLDEPTH) {
    directDataID = DLDEPTH_OUT_DEPTHMAP;
    queuedDataID = DLDEPTH_OUT_INTERNAL_DEPTH;
  // GF
  } else if (user == eDPETHMAP_PIPE_NODEID_GF) {
    directDataID = GF_OUT_DEPTHMAP;
    queuedDataID = GF_OUT_INTERNAL_DEPTH;
  // SLANT
  } else if (user == eDPETHMAP_PIPE_NODEID_SLANT) {
    directDataID = SLANT_OUT_DEPTHMAP;
    queuedDataID = SLANT_OUT_INTERNAL_DEPTH;
  } else {
    VSDOF_LOGE("User:%s does not support flow done", onNodeIDToName(user));
    ret = false;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

BufferID_T DepthMapPipeNode::__queryDepthBID(const RequestPtr& data) const {
  const auto isSlant = data->isSlant();

  BufferID_T id = BID_INVALID;
  if (m_pipe_usage.isTKVSDoFMode()) {
    id = BID_GF_INTERNAL_DMBG;
  } else if (m_pipe_usage.isSwOptimizedMode() ||
             m_pipe_usage.isHwOptimizedMode()) {
    id = BID_GF_INTERNAL_DEPTHMAP;
  } else if (m_pipe_usage.isHwHoleFilledMode()) {
    if (m_pipe_usage.isWMFOn()) {
      id = BID_WMF_OUT_DMW;
    } else {
      id = BID_ASF_OUT_HF;
    }
  } else if (m_pipe_usage.isAIDepthHoleFilledMode()) {
    if (isSlant) {
      id = BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT;
    } else {
      id = BID_DLDEPTH_INTERNAL_DEPTHMAP;
    }
  } else if (m_pipe_usage.isUnprocessedDepthMode()) {
    if (isSlant) {
      id = BID_OCC_OUT_NOC_M_NONSLANT;
    } else {
      id = BID_OCC_OUT_NOC_M;
    }
  }
  return id;
}

bool DepthMapPipeNode::copyToExtBuffer(mcam::IImageBuffer* pSrcBuffer,
                                       const RequestPtr& data,
                                       const BufferID_T& bufferID) {
  CAM_ULOGM_TAGLIFE("DepthMapPipeNode::copyToExtBuffer");
  TRACE_FUNC_ENTER();
  const auto reqNo = data->getRequestNo();
  const auto user = this->getNodeId();
  const auto bufferName = onDumpBIDToName(bufferID);
  const auto handler = data->getBufferHandler();

  // output string
  std::ostringstream oss;

  // request external buffer
  mcam::IImageBuffer* pDstBuffer = nullptr;
  MRect tgCrop;
  handler->requestBuffer(user, bufferID, pDstBuffer, tgCrop);

  // buffer pointer and size
  const MSize srcSize = pSrcBuffer->getImgSize();
  const MSize dstSize = pDstBuffer->getImgSize();
  MUINT8* pSrc = reinterpret_cast<MUINT8*>(pSrcBuffer->getBufVA(0));
  MUINT8* pDst = reinterpret_cast<MUINT8*>(pDstBuffer->getBufVA(0));

  oss << "Buffer Info[REQ:#" << reqNo
      << ", User:" << onNodeIDToName(user)
      << ", Name:" << bufferName
      << ", Src:" << pSrcBuffer << " " << srcSize.w << "x" << srcSize.h
      << ", Dst:" << pDstBuffer << " " << dstSize.w << "x" << dstSize.h
      << ", Mode:";
  if (srcSize.w == dstSize.w && srcSize.h == dstSize.h) {
    oss << "One-One";
    void* res = ::memcpy(pDst, pSrc, dstSize.w * dstSize.h);
  } else if (srcSize.w >= dstSize.w && srcSize.h >= dstSize.h) {
    oss << "Crop";
    for (int row = 0; row < dstSize.h; ++row) {
      void* res = ::memcpy(pDst, pSrc, dstSize.w);
      pDst += dstSize.w;
      pSrc += srcSize.w;
    }
  } else if (srcSize.w == dstSize.h && srcSize.h == dstSize.w) {
    oss << "Rotate";
    const int32_t rot = 360 - data->getModuleRot();
    ENUM_ROTATION __rotEnum = eRotate_0;
    if (rot == 90)
      __rotEnum = eRotate_90;
    else if (rot == 180)
      __rotEnum = eRotate_180;
    else if (rot == 270)
      __rotEnum = eRotate_270;
    __rotateBuffer(pSrcBuffer, pDstBuffer, __rotEnum);
  } else {
    CAM_ULOGM_TAGLIFE("DepthMapPipeNode::resizedDepthMap");
    AlgoSWUtil::NNRzInfo info(pSrcBuffer, pDstBuffer, srcSize, dstSize);
    data->m_timer.startNNRz();
    if (!AlgoSWUtil::runNNResize(info)) {
      VSDOF_LOGE("Resize Failed!!! Src(%p, %dx%d) Dst(%p, %dx%d)",
                  static_cast<void*>(pSrcBuffer), srcSize.w, srcSize.h,
                  static_cast<void*>(pDstBuffer), dstSize.w, dstSize.h);
    }
    data->m_timer.stopNNRz();
    oss << "Resize in " << data->m_timer.getElapsedNNRz() << " ms";
  }
  pDstBuffer->syncCache(mcam::eCACHECTRL_FLUSH);

  VSDOF_LOGD("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
  return true;
}

bool DepthMapPipeNode::getInputBuffer(const RequestPtr& data,
                                      const BufferID_T& bufferID,
                                      mcam::IImageBuffer*& pBuf) {
  const auto handler = data->getBufferHandler();
  const auto srcNode = getNodeId();
  bool ret;
  if (m_pipe_usage.needOdt()) {
    ret = handler->requestBuffer(srcNode, bufferID, pBuf);
  } else {
    ret = handler->getEnqueBuffer(srcNode, bufferID, pBuf);
  }
  return ret;
}

void DepthMapPipeNode::setThreadSetting() {
  // set thread to idle preference
    mIdlePerf = Cam3PerfCtrl::getInstance()->enablePerTaskEASControl(
      gettid(), EEAS_PER_TASK_CTL::EEAS_PER_TASK_IDLEPREFER);
}

bool DepthMapPipeNode::checkToDump(const DataID id) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  if (getPropValue() == 0) {
    VSDOF_LOGE("Node Check Failed! Node(%s)", getName());
    ret = false;
  } else if (getPropValue(id) == 0) {
    VSDOF_LOGE("DataID Check Failed! DataID(%s)", ID2Name(id));
    ret = false;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void DepthMapPipeNode::initBypassMode(const char* name) {
  TRACE_FUNC_ENTER();
  // only the launched nodes will check if it
  // has been set to bypass
  if (name) {
    std::string prefix = "vendor.debug.";
    std::string postfix = ".Bypassed";
    std::string key = prefix + name + postfix;
    m_is_bypassed =
      NSCam::Utils::Properties::property_get_int32(key.c_str(), 0);
  }
  TRACE_FUNC_EXIT();
}

bool DepthMapPipeNode::isBypassMode() const {
  return m_is_bypassed;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
