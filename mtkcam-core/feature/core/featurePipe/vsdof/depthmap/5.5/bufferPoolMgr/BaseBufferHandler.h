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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_BUFFERPOOLMGR_BASEBUFFERHANDLER_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_BUFFERPOOLMGR_BASEBUFFERHANDLER_H_

#include <memory>
#include <string>

#include "5.5/DepthMapPipeType.h"
#include "5.5/bufferPoolMgr/BaseBufferPoolMgr.h"
#include "5.5/bufferPoolMgr/LoopBufferMgr.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class DepthMapPipeNode;
class DepthMapRequest;
class BufferConfig;

class BaseBufferHandler {
 public:
  using SFBuf = BaseBufferPoolMgr::SFBuf;
  using SGBuf = BaseBufferPoolMgr::SGBuf;
  using STBuf = BaseBufferPoolMgr::STBuf;

  explicit BaseBufferHandler(const std::shared_ptr<BaseBufferPoolMgr>& mgr)
      : m_buffer_pool_mgr(mgr) {}
  virtual ~BaseBufferHandler() {}

 public:
  // config request for handler
  virtual bool configRequest(DepthMapRequest* const request) {
    return false;
  }

  // config bufferConfig for handler
  virtual bool configBaseBuffer(const std::shared_ptr<BufferConfig>&) {
    return false;
  }

  // config loopBufferMgr for handler
  virtual bool configLoopBufferMgr(const std::shared_ptr<LoopBufferMgr>&) {
    return false;
  }

  // request buffer from the buffer handler
  virtual bool requestBuffer(const NodeID_T& nodeID,
                             const BufferID_T& bufferID,
                             mcam::IImageBuffer*& buffer) {
    return false;
  }
  virtual bool requestBuffer(const NodeID_T& nodeID,
                             const BufferID_T& bufferID,
                             mcam::IImageBuffer*& buffer,
                             MRect& crop) {
    return false;
  }

  // request metadata from the buffer handler
  virtual bool requestMetadata(
          const NodeID_T& nodeID,
          const BufferID_T& bufferID,
          IMetadata*& meta,
          const METADATA_SOURCE dataSource = USE_FLOW_DEFINED) {
    return false;
  }

  // config the buffer as output from src node to dst node
  virtual bool configOutBuffer(const NodeID_T& srcNodeID,
                               const BufferID_T& bufferID,
                               const NodeID_T& dstNodeID) {
    return false;
  }

  // release all buffers requested from user
  virtual bool onProcessDone(DepthMapPipeNode* const user) { return false; }

  // get enqued buffer which is allocated by requestBuffer API
  virtual bool getEnqueBuffer(const NodeID_T& nodeID,
                              const BufferID_T& bufferID,
                              mcam::IImageBuffer*& buffer,
                              const bool dumpFlag = false) {
    return false;
  }

  // get enqued smart buffer which can prevent releasing from onProcessDone
  virtual bool getEnquedSmartBuffer(const NodeID_T& nodeID,
                                    const BufferID_T& bufferID,
                                    SFBuf& buffer) {
    return false;
  }

  // make bufferID to be a loop buffer
  virtual bool makeLoopBuffer(const NodeID_T& nodeID,
                              const BufferID_T& bufferID) {
    return false;
  }
  // acquire bufferID's loop buffer to use
  virtual bool acquireLoopBuffer(const NodeID_T& nodeID,
                                 const BufferID_T& bufferID,
                                 uint32_t& reqNo,
                                 mcam::IImageBuffer*& buffer,
                                 const bool bLatest = true) {
    return false;
  }
  // check if bufferID is already ready to use
  virtual bool isLoopBufferReady(const BufferID_T& bufferID) const {
    return false;
  }

  // [Legacy] dump the specified buffer
  virtual bool dumpBuffer(const uint32_t& reqNo,
                          const DataID_T& dataID, const char* dataName,
                          const NodeID_T& nodeID, const char* nodeName,
                          TuningUtils::FILE_DUMP_NAMING_HINT* const dumpHint,
                          const uint32_t& depthDelay) {
    return false;
  }

  // [NDD] dump the specified buffer
  virtual bool dumpNddBuffer(const uint32_t& reqNo,
                             const DataID_T& dataID, const char* dataName,
                             const NodeID_T& nodeID, const char* nodeName,
                             const uint32_t& masterID,
                             const uint32_t& slaveID) {
    return false;
  }

  // TODO(MTK): consider N3D user for special casee in config-level
  std::shared_ptr<BaseBufferPoolMgr> getBufferPoolMgr() {
    return m_buffer_pool_mgr;
  }

  // clear all buffers
  virtual bool flush() { return false; }

 protected:
  std::shared_ptr<BaseBufferPoolMgr> m_buffer_pool_mgr = nullptr;
  std::shared_ptr<BufferConfig> m_buffer_config = nullptr;
};

using BufferPoolHandlerPtr = std::shared_ptr<BaseBufferHandler>;

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_BUFFERPOOLMGR_BASEBUFFERHANDLER_H_
