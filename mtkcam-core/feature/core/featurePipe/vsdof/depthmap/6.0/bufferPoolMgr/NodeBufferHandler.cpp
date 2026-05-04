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

#define LOG_TAG "DepthMapPipe/NodeBufferHandler"

#include "6.0/bufferPoolMgr/NodeBufferHandler.h"

#include <utility>

#include "6.0/utils/Log.h"
#include "6.0/DepthMapPipeNode.h"
#include "6.0/bufferConfig/BaseBufferConfig.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

#define BID2Name onDumpBIDToName
#define NID2Name onNodeIDToName

NodeBufferHandler::NodeBufferHandler(
    const std::shared_ptr<BaseBufferPoolMgr>& poolMgr,
    const DepthMapPipeUsage& usage)
        : BaseBufferHandler(poolMgr),
          m_pipe_usage(usage) {
  TRACE_FUNC_ENTER();
  resetEnqueBufferMap();
  TRACE_FUNC_EXIT();
}

NodeBufferHandler::~NodeBufferHandler() {
  TRACE_FUNC_ENTER();
  for (auto& item : m_enque_buffer_map) {
    BIDToSBufMap& map = item.second;
    map.clear();
  }
  for (auto& item : m_enque_gbuffer_map) {
    BIDToGBufMap& map = item.second;
    map.clear();
  }
  for (auto& item : m_enque_tbuffer_map) {
    SBufVec& vec = item.second;
    vec.clear();
  }
  m_enque_buffer_map.clear();
  m_enque_gbuffer_map.clear();
  m_enque_tbuffer_map.clear();

  m_request = nullptr;
  m_buffer_pool_mgr = nullptr;
  m_buffer_config = nullptr;
  m_loop_buffer_mgr = nullptr;
  TRACE_FUNC_EXIT();
}

bool NodeBufferHandler::configRequest(DepthMapRequest* const request) {
  m_request = request;
  return true;
}

bool NodeBufferHandler::configBaseBuffer(
    const std::shared_ptr<BufferConfig>& config) {
  m_buffer_config = config;
  return true;
}

bool NodeBufferHandler::configLoopBufferMgr(
    const std::shared_ptr<LoopBufferMgr>& mgr) {
  m_loop_buffer_mgr = mgr;
  return true;
}

bool NodeBufferHandler::requestBuffer(const NodeID_T& nodeID,
                                      const BufferID_T& bufferID,
                                      mcam::IImageBuffer*& buffer) {
  TRACE_FUNC_ENTER();
  const auto reqNo = m_request->getRequestNo();
  const char* nIDname = NID2Name(nodeID);
  const char* bIDname = BID2Name(bufferID);

  std::ostringstream oss;  // output string

  // basic flow
  oss << "BufferInfo[Src:Int, Type:";
  BaseBufferPoolMgr::BufType __type;  // buffer type
  bool __success = m_buffer_pool_mgr->queryBufferType(bufferID, __type);
  if (__success && __type == BaseBufferPoolMgr::eBUFFER_IMAGE) {
    oss << "Image";
    auto __buffer = m_buffer_pool_mgr->request(bufferID);
    if (__buffer.get() != nullptr) {
      addEnquedBuffer(nodeID, bufferID, __buffer);
      buffer = __buffer->mImageBuffer.get();
    }
  } else if (__success && __type == BaseBufferPoolMgr::eBUFFER_GRAPHIC) {
    oss << "Graphic";
    auto __buffer = m_buffer_pool_mgr->requestGB(bufferID);
    if (__buffer.get() != nullptr) {
      addEnquedBuffer(nodeID, bufferID, __buffer);
      buffer = __buffer->mImageBuffer.get();
    }
  } else if (__success && __type == BaseBufferPoolMgr::eBUFFER_TUNING) {
    oss << "Tuning";
    auto __buffer = m_buffer_pool_mgr->requestTB(bufferID);
    if (__buffer.get() != nullptr) {
      addEnquedTBuffer(nodeID, bufferID, __buffer);
      buffer = __buffer->mImageBuffer.get();
    }
  } else if (__success && __type == BaseBufferPoolMgr::eBUFFER_STATIC) {
    oss << "Static";
    auto __buffer = m_buffer_pool_mgr->requestStaticBuffer(bufferID);
    if (__buffer != nullptr) {
      buffer = __buffer;
    }
  } else {
    oss << "ERROR";
    buffer = nullptr;
  }
  oss << ", User:" << nIDname
      << ", reqNo:" << reqNo
      << ", Name:" << bIDname
      << ", Ptr:" << buffer << "]";

  // on device tuning flow
  onDeviceTuning(nodeID, bufferID, buffer, false);

  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
  return buffer != nullptr;
}

bool NodeBufferHandler::requestBuffer(const NodeID_T& nodeID,
                                      const BufferID_T& bufferID,
                                      mcam::IImageBuffer*& buffer,
                                      MRect& crop) {
  TRACE_FUNC_ENTER();
  const auto reqNo = m_request->getRequestNo();
  const char* nIDname = NID2Name(nodeID);
  const char* bIDname = BID2Name(bufferID);

  std::ostringstream oss;  // output string

  // basic flow
  oss << "BufferInfo[Src:Ext";
  if (m_request->getExtBuffer(bufferID, buffer, crop)) {
    oss << ", Crop:" << crop.p.x << " "
                     << crop.p.y << " "
                     << crop.s.w << " "
                     << crop.s.h;
    oss << ", User:" << nIDname
        << ", reqNo:" << reqNo
        << ", Name:" << bIDname
        << ", Ptr:" << buffer << "]";
    // on device tuning flow
    onDeviceTuning(nodeID, bufferID, buffer, false);
  } else {
    oss << ", ERROR";
    buffer = nullptr;
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
  return buffer != nullptr;
}

bool NodeBufferHandler::requestMetadata(const NodeID_T& nodeID,
                                        const BufferID_T& bufferID,
                                        IMetadata*& meta,
                                        const METADATA_SOURCE dataSource) {
  TRACE_FUNC_ENTER();
  bool bUseInternalMeta = false;
  // DepthMapPipe nodes ALWAYS use copied meta data to prevent timing issue
  if (dataSource == METADATA_SOURCE::USE_FLOW_DEFINED ||
      dataSource == METADATA_SOURCE::USE_INTERNAL) {
    bUseInternalMeta = true;
  // Copy external meta data to internal meta data
  // which is called by copyExtMetaData()
  } else {
    bUseInternalMeta = false;
  }

  if (bUseInternalMeta) {
    meta = getInternalMeta(bufferID);
  } else {
    if (!m_request->getExtMeta(bufferID, meta)) {
      meta = nullptr;
      VSDOF_LOGE("Failed to get external meta");
    }
  }
  VSDOF_DEBUG("User:%s Buffer:%s Meta:%p Source:%s",
               NID2Name(nodeID), BID2Name(bufferID),
               static_cast<void*>(meta), onMetaSourceToName(dataSource));
  TRACE_FUNC_EXIT();
  return meta != nullptr;
}

bool NodeBufferHandler::configOutBuffer(const NodeID_T& srcNodeID,
                                        const BufferID_T& bufferID,
                                        const NodeID_T& outNodeID) {
  TRACE_FUNC_ENTER();

  std::ostringstream oss;

  BaseBufferPoolMgr::BufType __type;
  oss << "BufferInfo[Type: ";
  const auto __success = m_buffer_pool_mgr->queryBufferType(bufferID, __type);
  if (__type == BaseBufferPoolMgr::eBUFFER_IMAGE) {
    oss << "Image";
    std::unique_lock<std::shared_mutex> _l(
          m_lock[BaseBufferPoolMgr::eBUFFER_IMAGE]);
    auto& queuedBufferMap = m_enque_buffer_map.at(srcNodeID);
    if (queuedBufferMap.count(bufferID) > 0) {
      // hold the sp buffer
      SFBuf smBuf = queuedBufferMap.at(bufferID);
      // emplace into output buffer
      this->addOutputBuffer(outNodeID, bufferID, smBuf);
    }
  } else if (__type == BaseBufferPoolMgr::eBUFFER_GRAPHIC) {
    oss << "Graphic";
    std::unique_lock<std::shared_mutex> _l(
          m_lock[BaseBufferPoolMgr::eBUFFER_GRAPHIC]);
    auto& queuedBufferMap = m_enque_gbuffer_map.at(srcNodeID);
    if (queuedBufferMap.count(bufferID) > 0) {
      // hold the sp buffer
      SGBuf smBuf = queuedBufferMap.at(bufferID);
      // emplace into output buffer
      this->addOutputBuffer(outNodeID, bufferID, smBuf);
    }
  }
  oss << ", SrcUser:" << NID2Name(srcNodeID)
      << ", DstUser:" << NID2Name(outNodeID)
      << ", ID: " << BID2Name(bufferID) << "]";
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
  return false;
}

bool NodeBufferHandler::onProcessDone(DepthMapPipeNode* const user) {
  TRACE_FUNC_ENTER();

  m_request->unRegisterExtBufferUser(user);

  const auto nodeID = user->getNodeId();
  // release enqued buffer
  {
    // local all buffer map
    std::unique_lock<std::shared_mutex> _lI(
        m_lock[BaseBufferPoolMgr::eBUFFER_IMAGE]);
    std::unique_lock<std::shared_mutex> _lG(
        m_lock[BaseBufferPoolMgr::eBUFFER_GRAPHIC]);
    std::unique_lock<std::shared_mutex> _lT(
        m_lock[BaseBufferPoolMgr::eBUFFER_TUNING]);
    // release the enque buffer
    m_enque_buffer_map.at(nodeID).clear();
    m_enque_gbuffer_map.at(nodeID).clear();
    m_enque_tbuffer_map.at(nodeID).clear();
  }
  VSDOF_DEBUG("User:%s release all buffers!!!", NID2Name(nodeID));
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferHandler::getEnqueBuffer(const NodeID_T& nodeID,
                                       const BufferID_T& bufferID,
                                       mcam::IImageBuffer*& buffer,
                                       const bool dumpFlag) {
  TRACE_FUNC_ENTER();
  const auto reqNo = m_request->getRequestNo();
  const char* nIDname = NID2Name(nodeID);
  const char* bIDname = BID2Name(bufferID);

  BaseBufferPoolMgr::BufType __type;  // buffer type
  const auto __success = m_buffer_pool_mgr->queryBufferType(bufferID, __type);

  std::ostringstream oss;  // output string
  oss << "BufferInfo[Src:";

  MRect crop;  // not used
  if (m_request->getExtBuffer(bufferID, buffer, crop)) {
    oss << "Ext, Type:Image";
  } else if (__success && __type == BaseBufferPoolMgr::eBUFFER_IMAGE) {
    oss << "Int, Type:Image";
    std::shared_lock<std::shared_mutex> _l(
        m_lock[BaseBufferPoolMgr::eBUFFER_IMAGE]);
    // read buffer maps out
    const auto& bidToBufMap = m_enque_buffer_map.at(nodeID);
    oss << ", BufMap:";
    if (bidToBufMap.count(bufferID) > 0) {
      oss << "SB";
      auto __buffer = bidToBufMap.at(bufferID);
      if (__buffer != nullptr) {
        buffer = __buffer->mImageBuffer.get();
      }
    } else {
      oss << "ERROR";
      buffer = nullptr;
    }
  } else if (__success && __type == BaseBufferPoolMgr::eBUFFER_GRAPHIC) {
    oss << "Int, Type:GB";
    std::shared_lock<std::shared_mutex> _l(
          m_lock[BaseBufferPoolMgr::eBUFFER_GRAPHIC]);
    const auto& bidToGraBufMap = m_enque_gbuffer_map.at(nodeID);
    if (bidToGraBufMap.count(bufferID) > 0) {
      auto __buffer = bidToGraBufMap.at(bufferID);
      if (__buffer != nullptr) {
        buffer = __buffer->mImageBuffer.get();
      }
    } else {
      oss << "ERROR";
      buffer = nullptr;
    }
  } else if (__success && __type == BaseBufferPoolMgr::eBUFFER_TUNING) {
    oss << "Int, Type:Tuning";
    std::shared_lock<std::shared_mutex> _l(
          m_lock[BaseBufferPoolMgr::eBUFFER_TUNING]);
    const auto& bidToTunBufVec = m_enque_tbuffer_map.at(nodeID);
    if (bidToTunBufVec.size() == 1) {
      auto __buffer = bidToTunBufVec.at(0);
      if (__buffer != nullptr) {
        buffer = __buffer->mImageBuffer.get();
      }
    } else {
      oss << "ERROR";
      buffer = nullptr;
    }
  } else {
    oss << "Int, Type:Static";
    auto __buffer = m_buffer_pool_mgr->requestStaticBuffer(bufferID);
    if (__buffer != nullptr) {
      buffer = __buffer;
    }
  }
  oss << ", Dump:" << dumpFlag
      << ", User:" << nIDname
      << ", reqNo:" << reqNo
      << ", Name:" << bIDname
      << ", Ptr:" << buffer << "]";

  // on device tuning flow
  onDeviceTuning(nodeID, bufferID, buffer, dumpFlag);

  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
  return buffer != nullptr;
}

bool NodeBufferHandler::getEnquedSmartBuffer(const NodeID_T& srcNodeID,
                                             const BufferID_T& bufferID,
                                             SFBuf& buffer) {
  TRACE_FUNC_ENTER();
  std::shared_lock<std::shared_mutex> _l(
            m_lock[BaseBufferPoolMgr::eBUFFER_IMAGE]);
  const auto& bidToBufMap = m_enque_buffer_map.at(srcNodeID);
  if (bidToBufMap.count(bufferID) > 0) {
    buffer = bidToBufMap.at(bufferID);
  }
  TRACE_FUNC_EXIT();
  return buffer != nullptr;
}

bool NodeBufferHandler::makeLoopBuffer(const NodeID_T& nodeID,
                                       const BufferID_T& bufferID) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  const auto reqNo = m_request->getRequestNo();
  const auto preBufferID = m_loop_buffer_mgr->map2LoopBufferID(bufferID);
  SFBuf smartBuffer;
  if (getEnquedSmartBuffer(nodeID, bufferID, smartBuffer)) {
    ret = m_loop_buffer_mgr->setLoopBuffer(reqNo, bufferID, smartBuffer) &&
          addEnquedBuffer(nodeID, preBufferID, smartBuffer);
  } else {
    VSDOF_LOGE("User:%s cannot get Enqued Buffer:%s",
                NID2Name(nodeID), BID2Name(bufferID));
    ret = false;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool NodeBufferHandler::acquireLoopBuffer(const NodeID_T& nodeID,
                                          const BufferID_T& bufferID,
                                          uint32_t& reqNo,
                                          mcam::IImageBuffer*& buffer,
                                          const bool bLatest) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  SFBuf smartBuffer;
  const auto preBufferID = m_loop_buffer_mgr->map2LoopBufferID(bufferID);
  if (m_loop_buffer_mgr->getLoopBuffer(bufferID, reqNo, smartBuffer, bLatest)) {
    buffer = smartBuffer->mImageBuffer.get();
    // use preBufferID to hold pre's lifecycle
    ret = addEnquedBuffer(nodeID, preBufferID, smartBuffer);

    onDeviceTuning(nodeID, preBufferID, buffer, false);
  } else {
    VSDOF_LOGE("Cannot loopIn Buffer:%s", BID2Name(bufferID));
    ret = false;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool NodeBufferHandler::isLoopBufferReady(const BufferID_T& bufferID) const {
  TRACE_FUNC_ENTER();
  bool ret = m_loop_buffer_mgr->isLoopBufferReady(bufferID);
  TRACE_FUNC_EXIT();
  return ret;
}

bool NodeBufferHandler::dumpBuffer(
          const uint32_t& reqNo,
          const DataID_T& dataID,
          const char* dataName,
          const NodeID_T& nodeID,
          const char* nodeName,
          TuningUtils::FILE_DUMP_NAMING_HINT* const dumpHint,
          const uint32_t& depthDelay) {
  return m_buffer_config->dumpBufferBase(this, reqNo,
                                         dataID, dataName,
                                         nodeID, nodeName,
                                         dumpHint, depthDelay);
}

bool NodeBufferHandler::dumpNddBuffer(
          const uint32_t& reqNo,
          const DataID_T& dataID,
          const char* dataName,
          const NodeID_T& nodeID,
          const char* nodeName,
          const uint32_t& masterID,
          const uint32_t& slaveID) {
  return m_buffer_config->dumpNddBufferBase(this, reqNo,
                                            dataID, dataName,
                                            nodeID, nodeName,
                                            masterID, slaveID,
                                            m_pipe_usage.isStereoPreview());
}

bool NodeBufferHandler::flush() {
  VSDOF_LOGI("+ reqID=%u", m_request->getRequestNo());
  resetEnqueBufferMap();
  VSDOF_LOGI("-");
  return true;
}

void NodeBufferHandler::resetEnqueBufferMap() {
  TRACE_FUNC_ENTER();
  // init enque buffer map
  {
    // lock all buffer map
    std::unique_lock<std::shared_mutex> _lI(
        m_lock[BaseBufferPoolMgr::eBUFFER_IMAGE]);
    std::unique_lock<std::shared_mutex> _lG(
        m_lock[BaseBufferPoolMgr::eBUFFER_GRAPHIC]);
    std::unique_lock<std::shared_mutex> _lT(
        m_lock[BaseBufferPoolMgr::eBUFFER_TUNING]);
    // clear all buffer map
    m_enque_buffer_map.clear();
    m_enque_gbuffer_map.clear();
    m_enque_tbuffer_map.clear();
    // init maps
    for (int i = 0; i < eDPETHMAP_PIPE_NODE_SIZE; ++i) {
      NodeID_T id = static_cast<NodeID_T>(i);
      // init the enque buffer map
      m_enque_buffer_map.emplace(std::make_pair(id, BIDToSBufMap()));
      m_enque_gbuffer_map.emplace(std::make_pair(id, BIDToGBufMap()));
      m_enque_tbuffer_map.emplace(std::make_pair(id, SBufVec()));
    }
  }
  TRACE_FUNC_EXIT();
}

bool NodeBufferHandler::addEnquedBuffer(const NodeID_T& srcNodeID,
                                        const BufferID_T& bufferID,
                                        const SFBuf& smImgBuf) {
  TRACE_FUNC_ENTER();
  std::unique_lock<std::shared_mutex> _l(
      m_lock[BaseBufferPoolMgr::eBUFFER_IMAGE]);
  BIDToSBufMap& bidBufMap = m_enque_buffer_map.at(srcNodeID);
  if (bidBufMap.count(bufferID) > 0) {
    VSDOF_LOGW("[srcNode:%s BufferID:%s] existed in the buffer map",
                NID2Name(srcNodeID), BID2Name(bufferID));
    // replace buffer
    auto it = bidBufMap.find(bufferID);
    if (it != bidBufMap.end()) {
      it->second = smImgBuf;
    } else {
      VSDOF_LOGE("Error adding enqued buffer: [srcNode:%s BufferID:%s]",
                NID2Name(srcNodeID), BID2Name(bufferID));
      return false;
    }
  } else {
    bidBufMap.emplace(std::make_pair(bufferID, smImgBuf));
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferHandler::addEnquedBuffer(const NodeID_T& srcNodeID,
                                        const BufferID_T& bufferID,
                                        const SGBuf& smGraBuf) {
  TRACE_FUNC_ENTER();
  std::unique_lock<std::shared_mutex> _l(
      m_lock[BaseBufferPoolMgr::eBUFFER_GRAPHIC]);
  BIDToGBufMap& bidGraBufMap = m_enque_gbuffer_map.at(srcNodeID);
  if (bidGraBufMap.count(bufferID) > 0) {
    VSDOF_LOGE("[srcNode:%s BufferID:%s] existed in the buffer map",
                NID2Name(srcNodeID), BID2Name(bufferID));
    return false;
  }
  bidGraBufMap.emplace(std::make_pair(bufferID, smGraBuf));
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferHandler::addEnquedTBuffer(const NodeID_T& srcNodeID,
                                         const BufferID_T& bufferID,
                                         const SFBuf& buffer) {
  TRACE_FUNC_ENTER();
  std::unique_lock<std::shared_mutex> _l(
      m_lock[BaseBufferPoolMgr::eBUFFER_TUNING]);
  SBufVec& vec = m_enque_tbuffer_map.at(srcNodeID);
  vec.emplace_back(buffer);
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferHandler::addOutputBuffer(const NodeID_T& outNodeID,
                                        const BufferID_T& bufferID,
                                        const SFBuf& smImgBuf) {
  TRACE_FUNC_ENTER();
  auto& bidBufMap = m_enque_buffer_map.at(outNodeID);
  bidBufMap.emplace(std::make_pair(bufferID, smImgBuf));
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferHandler::addOutputBuffer(const NodeID_T& outNodeID,
                                        const BufferID_T& bufferID,
                                        const SGBuf& smGraBuf) {
  TRACE_FUNC_ENTER();
  auto& bidGraBufMap = m_enque_gbuffer_map.at(outNodeID);
  bidGraBufMap.emplace(std::make_pair(bufferID, smGraBuf));
  TRACE_FUNC_EXIT();
  return true;
}

IMetadata* NodeBufferHandler::getInternalMeta(const BufferID_T& bufferID) {
  TRACE_FUNC_ENTER();
  IMetadata* pMeta = nullptr;
  switch (bufferID) {
    case BID_META_IN_APP:
      pMeta = m_request->m_internal_meta.m_in_app.get();
      break;
    case BID_META_IN_HAL_MAIN1:
      pMeta = m_request->m_internal_meta.m_in_hal1.get();
      break;
    case BID_META_IN_HAL_MAIN2:
      pMeta = m_request->m_internal_meta.m_in_hal2.get();
      break;
    case BID_META_OUT_APP:
      pMeta = m_request->m_internal_meta.m_out_app.get();
      break;
    case BID_META_OUT_HAL:
      pMeta = m_request->m_internal_meta.m_out_hal.get();
      break;
    case BID_META_IN_P1_RETURN:
      pMeta = m_request->m_internal_meta.m_in_p1_ret.get();
      break;
    default:
      break;
  }
  TRACE_FUNC_EXIT();
  return pMeta;
}

void NodeBufferHandler::onDeviceTuning(const NodeID_T& nodeID,
                                       const BufferID_T& bufferID,
                                       mcam::IImageBuffer* const buffer,
                                       const bool dumpFlag) const {
  TRACE_FUNC_ENTER();
  if (m_pipe_usage.needOdt() && buffer != nullptr && !dumpFlag) {
    m_buffer_config->onDeviceTuning(m_request->getFrameNo(),
                                    nodeID,
                                    m_request->getMasterID(),
                                    m_request->getSlaveID(),
                                    m_pipe_usage.isStereoPreview(),
                                    bufferID,
                                    buffer);
  }
  TRACE_FUNC_EXIT();
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
