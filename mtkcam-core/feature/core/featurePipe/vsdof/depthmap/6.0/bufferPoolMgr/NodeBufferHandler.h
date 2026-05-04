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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERPOOLMGR_NODEBUFFERHANDLER_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERPOOLMGR_NODEBUFFERHANDLER_H_

#include <memory>
#include <shared_mutex>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"

#include "6.0/DepthMapRequest.h"
#include "6.0/DepthMapPipeUsage.h"
#include "6.0/bufferPoolMgr/BaseBufferHandler.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

static const size_t BUFFER_SIZE_IN_TYPE = BaseBufferPoolMgr::eBUFFER_SIZE;

// in request level, bufferhandler is constructed for each request
class NodeBufferHandler : public BaseBufferHandler {
 public:
  NodeBufferHandler(const std::shared_ptr<BaseBufferPoolMgr>& poolMgr,
                    const DepthMapPipeUsage& usage);
  virtual ~NodeBufferHandler();

 public:
  bool configRequest(DepthMapRequest* const request) override;
  bool configBaseBuffer(const std::shared_ptr<BufferConfig>& config) override;
  bool configLoopBufferMgr(const std::shared_ptr<LoopBufferMgr>& mgr) override;

  bool requestBuffer(const NodeID_T& nodeID,
                     const BufferID_T& bufferID,
                     mcam::IImageBuffer*& buffe) override;
  bool requestBuffer(const NodeID_T& nodeID,
                     const BufferID_T& bufferID,
                     mcam::IImageBuffer*& buffer,
                     MRect& crop) override;
  bool requestMetadata(
          const NodeID_T& nodeID,
          const BufferID_T& bufferID,
          IMetadata*& meta,
          const METADATA_SOURCE dataSource = USE_FLOW_DEFINED) override;

  bool configOutBuffer(const NodeID_T& srcNodeID,
                       const BufferID_T& bufferID,
                       const NodeID_T& dstNodeID) override;

  bool onProcessDone(DepthMapPipeNode* const user) override;

  bool getEnqueBuffer(const NodeID_T& nodeID,
                      const BufferID_T& bufferID,
                      mcam::IImageBuffer*& buffer,
                      const bool dumpFlag = false) override;

  bool getEnquedSmartBuffer(const NodeID_T& nodeID,
                            const BufferID_T& bufferID,
                            SFBuf& buffer) override;

  bool makeLoopBuffer(const NodeID_T& nodeID,
                      const BufferID_T& bufferID) override;

  bool acquireLoopBuffer(const NodeID_T& nodeID,
                         const BufferID_T& bufferID,
                         uint32_t& reqNo,
                         mcam::IImageBuffer*& buffer,
                         const bool bLatest = true) override;

  bool isLoopBufferReady(const BufferID_T& bufferID) const override;

  bool dumpBuffer(const uint32_t& reqNo,
                  const DataID_T& dataID, const char* dataName,
                  const NodeID_T& nodeID, const char* nodeName,
                  TuningUtils::FILE_DUMP_NAMING_HINT* const dumpHint,
                  const uint32_t& depthDelay) override;

  bool dumpNddBuffer(const uint32_t& reqNo,
                     const DataID_T& dataID,
                     const char* dataName,
                     const NodeID_T& nodeID,
                     const char* nodeName,
                     const uint32_t& masterID,
                     const uint32_t& slaveID) override;

  bool flush() override;

 private:
  void resetEnqueBufferMap();

  // record the requested smart buffer into enque buffer map
  bool addEnquedBuffer(const NodeID_T& srcNodeID,
                       const BufferID_T& bufferID,
                       const SFBuf& buffer);
  bool addEnquedBuffer(const NodeID_T& srcNodeID,
                       const BufferID_T& bufferID,
                       const SGBuf& buffer);
  bool addEnquedTBuffer(const NodeID_T& srcNodeID,
                        const BufferID_T& bufferID,
                        const SFBuf& buffer);
  // record the enqued smart buffer into output buffer map of outNodeID
  bool addOutputBuffer(const NodeID_T& outNodeID,
                       const BufferID_T& bufferID,
                       const SFBuf& buffer);
  bool addOutputBuffer(const NodeID_T& outNodeID,
                       const BufferID_T& bufferID,
                       const SGBuf& buffer);

  IMetadata* getInternalMeta(const BufferID_T& bufferID);

  void onDeviceTuning(const NodeID_T& nodeID,
                      const BufferID_T& bufferID,
                      mcam::IImageBuffer* const buffer,
                      const bool dumpFlag = false) const;

 private:
  // alias member
  const DepthMapPipeUsage& m_pipe_usage;
  // DepthMapRequest
  DepthMapRequest* m_request = nullptr;

  // loop buffer manager
  std::shared_ptr<LoopBufferMgr> m_loop_buffer_mgr;

  // use to record the working buffers which are requested from buffer pool
  std::shared_mutex m_lock[BUFFER_SIZE_IN_TYPE];
  using BIDToSBufMap = std::unordered_map<BufferID_T, SFBuf>;
  using BIDToGBufMap = std::unordered_map<BufferID_T, SGBuf>;
  using SBufVec = std::vector<SFBuf>;

  std::unordered_map<NodeID_T, BIDToSBufMap> m_enque_buffer_map;
  std::unordered_map<NodeID_T, BIDToGBufMap> m_enque_gbuffer_map;
  std::unordered_map<NodeID_T, SBufVec>      m_enque_tbuffer_map;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERPOOLMGR_NODEBUFFERHANDLER_H_
