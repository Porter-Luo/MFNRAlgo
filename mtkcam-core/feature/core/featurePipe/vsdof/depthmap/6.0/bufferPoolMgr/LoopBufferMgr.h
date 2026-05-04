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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERPOOLMGR_LOOPBUFFERMGR_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERPOOLMGR_LOOPBUFFERMGR_H_

#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "FatImageBufferPool.h"

#include "6.0/DepthMapPipeType.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class LoopBufferMgr : public std::enable_shared_from_this<LoopBufferMgr> {
 public:
  using SFBuf = NSCam::NSCamFeature::NSFeaturePipe::SmartFatImageBuffer;

  LoopBufferMgr();
  virtual ~LoopBufferMgr();

  enum eLoopBufferIndex {
    LOOPIN = 0,
    LOOPOUT,
    INVALID
  };
  static const std::string toLoopBufferIndexStr(const eLoopBufferIndex& m) {
    switch (m) {
      case LOOPIN:     return "LOOPIN";
      case LOOPOUT:    return "LOOPOUT";
      default:         return "ERROR";
    }
  }

  class LoopBuffer {
   public:
    LoopBuffer(const uint32_t& reqNo, const SFBuf& buffer)
      : m_buffer(buffer),
        m_req_no(reqNo) {}

    LoopBuffer(const LoopBuffer& rhs) {
      m_req_no = rhs.m_req_no;
      m_buffer = rhs.m_buffer;
    }

    LoopBuffer(LoopBuffer&& rhs) {
      m_req_no = std::move(rhs.m_req_no);
      m_buffer = std::move(rhs.m_buffer);
    }

    virtual ~LoopBuffer() {}

   public:
    uint32_t m_req_no;
    SFBuf m_buffer;
  };

 public:
  // set cached buffer
  bool setLoopBuffer(const uint32_t& reqNo,
                     const BufferID_T& bufferID,
                     const SFBuf& buffer);
  // get cached buffer
  bool getLoopBuffer(const BufferID_T& bufferID,
                     uint32_t& reqNo,
                     SFBuf& buffer,
                     const bool& bLatest);
  // check bufferID is loop out or not
  bool isLoopBufferReady(const BufferID_T& bufferID) const;

  // map to loop buffer ID. e.g., MV_Y -> MV_Y_PRE
  BufferID_T map2LoopBufferID(const BufferID_T& bufferID) const;

  std::shared_ptr<LoopBufferMgr> getPtr() { return shared_from_this(); }

 private:
  void __buildLoopBufferMappingTable();
  void __logBufferMap() const;
  void __logMappingMap() const;

 private:
  const bool __ENABLE_DEBUG_LOG;

  mutable std::mutex m_buffer_map_lock;
  mutable std::mutex m_mapping_map_lock;

  using LoopIndexMap = std::unordered_map<eLoopBufferIndex, LoopBuffer>;
  std::unordered_map<BufferID_T, LoopIndexMap> m_loop_buffer_map;

  std::unordered_map<BufferID_T, BufferID_T> m_cur_to_pre_mapping_map;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERPOOLMGR_LOOPBUFFERMGR_H_
