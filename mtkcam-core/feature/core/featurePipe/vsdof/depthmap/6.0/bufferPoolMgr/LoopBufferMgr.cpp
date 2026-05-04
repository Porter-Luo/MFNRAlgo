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

#define LOG_TAG "DepthMapPipe/LoopBufferMgr"

#include "6.0/bufferPoolMgr/LoopBufferMgr.h"

#include <sstream>
#include <utility>

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

#define BID2Name onDumpBIDToName

LoopBufferMgr::LoopBufferMgr()
    : __ENABLE_DEBUG_LOG(LogSetting::logLevel()) {
  CAM_ULOGM_TAGLIFE("LoopBufferMgr::ctor");
  __buildLoopBufferMappingTable();
  VSDOF_LOGI("ctor, this(%p)", this);
}

LoopBufferMgr::~LoopBufferMgr() {
  CAM_ULOGM_TAGLIFE("LoopBufferMgr::dtor");
  for (auto& item : m_loop_buffer_map) {
    LoopIndexMap& map = item.second;
    map.clear();
  }
  m_loop_buffer_map.clear();
  VSDOF_LOGI("dtor, this(%p)", this);
}

bool LoopBufferMgr::setLoopBuffer(const uint32_t& reqNo,
                                  const BufferID_T& bufferID,
                                  const SFBuf& buffer) {
  TRACE_FUNC_ENTER();
  __logBufferMap();
  bool ret = true;
  const auto __bufferID = map2LoopBufferID(bufferID);
  const auto bufferName = BID2Name(__bufferID);
  {
    std::lock_guard<std::mutex> __l(m_buffer_map_lock);
    auto __it_bufferMap = m_loop_buffer_map.find(__bufferID);
    // __bufferID has looped out
    if (__it_bufferMap != m_loop_buffer_map.end()) {
      auto& __indexMap = __it_bufferMap->second;
      // clear loopIn
      __indexMap.erase(LOOPIN);
      auto __it_indexMap = __indexMap.find(LOOPOUT);
      if (__it_indexMap != __indexMap.end()) {
        // move loopOut to loopIn
        LoopBuffer __loopIn(std::move(__it_indexMap->second));
        __indexMap.erase(LOOPOUT);
        // create new loopOut
        LoopBuffer __loopOut(reqNo, buffer);
        // insert to index map
        __indexMap.emplace(LOOPIN, __loopIn);
        __indexMap.emplace(LOOPOUT, __loopOut);
        VSDOF_DEBUG("Buffer:%s LoopIn REQ:%u Ptr:%p "
                    "LoopOut REQ:%u Ptr: %p",
                    bufferName,
                    __loopIn.m_req_no,
                    static_cast<void*>(__loopIn.m_buffer->mImageBuffer.get()),
                    __loopOut.m_req_no,
                    static_cast<void*>(__loopOut.m_buffer->mImageBuffer.get()));
      } else {
        AEE_ASSERT("loopOut:%s is NULL, Check SW Flow!!!", bufferName);
        return false;
      }
    // __bufferID has not looped out (first request)
    } else {
      // create loopOut
      LoopBuffer __loopOut(reqNo, buffer);
      // insert to index map
      LoopIndexMap __indexMap;
      __indexMap.emplace(LOOPIN, __loopOut);
      __indexMap.emplace(LOOPOUT, __loopOut);
      // insert to buffer map
      m_loop_buffer_map.emplace(__bufferID, __indexMap);
      VSDOF_DEBUG("Buffer:%s LoopOut REQ:%u Ptr:%p",
                  bufferName, __loopOut.m_req_no,
                  static_cast<void*>(__loopOut.m_buffer->mImageBuffer.get()));
    }
  }
  __logBufferMap();
  TRACE_FUNC_EXIT();
  return ret;
}

bool LoopBufferMgr::getLoopBuffer(const BufferID_T& bufferID,
                                  uint32_t& reqNo,
                                  SFBuf& buffer,
                                  const bool& bLatest) {
  TRACE_FUNC_ENTER();
  __logBufferMap();
  bool ret = true;
  const auto __bufferID = map2LoopBufferID(bufferID);
  const auto bufferName = BID2Name(__bufferID);
  const auto __key = bLatest ? LOOPOUT : LOOPIN;
  const auto __keyName = toLoopBufferIndexStr(__key);
  {
    std::lock_guard<std::mutex> __l(m_buffer_map_lock);
    auto __it_bufferMap = m_loop_buffer_map.find(__bufferID);
    if (__it_bufferMap != m_loop_buffer_map.end()) {
      auto& __indexMap = __it_bufferMap->second;
      auto __it_indexMap = __indexMap.find(__key);
      if (__it_indexMap != __indexMap.end()) {
        LoopBuffer& __loopValue = __it_indexMap->second;
        buffer = __loopValue.m_buffer;
        reqNo = __loopValue.m_req_no;
      } else {
        AEE_ASSERT("%s:%s is NULL, Check SW Flow!!!",
                    __keyName.c_str(), bufferName);
        return false;
      }
      VSDOF_DEBUG("Buffer:%s %s REQ:%u Ptr:%p", bufferName,  __keyName.c_str(),
                  reqNo, static_cast<void*>(buffer->mImageBuffer.get()));
    } else {
      AEE_ASSERT("Buffer:%s has not registered, Check SW Flow", bufferName);
      return false;
    }
  }
  __logBufferMap();
  TRACE_FUNC_EXIT();
  return ret;
}

bool LoopBufferMgr::isLoopBufferReady(const BufferID_T& bufferID) const {
  TRACE_FUNC_ENTER();
  bool ret = false;
  const auto __bufferID = map2LoopBufferID(bufferID);
  {
    std::lock_guard<std::mutex> __l(m_buffer_map_lock);
    const auto& __it_bufferMap = m_loop_buffer_map.find(__bufferID);
    if (__it_bufferMap != m_loop_buffer_map.end()) {
      const auto& __indexMap = __it_bufferMap->second;
      const auto& __it_indexMap = __indexMap.find(LOOPIN);
      if (__it_indexMap != __indexMap.end()) {
        ret = true;
      }
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void LoopBufferMgr::__buildLoopBufferMappingTable() {
  TRACE_FUNC_ENTER();

  auto add = [&] (const BufferID_T& cur, const BufferID_T& pre) {
    m_cur_to_pre_mapping_map.emplace(cur, pre);
  };

  add(BID_WPE_OUT_MV_Y, BID_WPE_OUT_MV_Y_PRE);
  add(BID_WPE_OUT_SV_Y, BID_WPE_OUT_SV_Y_PRE);

  add(BID_OCC_OUT_NOC_M, BID_OCC_OUT_NOC_M_PRE);
  add(BID_OCC_OUT_NOC_M_NONSLANT, BID_OCC_OUT_NOC_M_NONSLANT_PRE);
  add(BID_OCC_OUT_CFM_M, BID_OCC_OUT_CFM_M_PRE);
  add(BID_OCC_OUT_CFM_M_NONSLANT, BID_OCC_OUT_CFM_M_NONSLANT_PRE);

  add(BID_ASF_OUT_HF, BID_ASF_OUT_HF_PRE);
  add(BID_WMF_OUT_DMW, BID_WMF_OUT_DMW_PRE);

  add(BID_DLDEPTH_OUT_CFM_M, BID_DLDEPTH_OUT_CFM_M_PRE);
  add(BID_DLDEPTH_OUT_CFM_M_NONSLANT, BID_DLDEPTH_OUT_CFM_M_NONSLANT_PRE);

  add(BID_DLDEPTH_INTERNAL_DEPTHMAP, BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE);
  add(BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT,
      BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT_PRE);

  add(BID_GFAF_OUT_IMG, BID_GFAF_OUT_IMG_PRE);

  add(BID_GF_INTERNAL_DMBG, BID_GF_INTERNAL_DMBG_PRE);
  add(BID_GF_INTERNAL_DEPTHMAP, BID_GF_INTERNAL_DEPTHMAP_PRE);

  __logMappingMap();

  TRACE_FUNC_EXIT();
}

BufferID_T LoopBufferMgr::map2LoopBufferID(const BufferID_T& bufferID) const {
  BufferID_T __bufferID = BID_INVALID;
  {
    std::lock_guard<std::mutex> __l(m_mapping_map_lock);
    auto it = m_cur_to_pre_mapping_map.find(bufferID);
    if (it != m_cur_to_pre_mapping_map.end()) {
      __bufferID = it->second;
    }
  }
  return __bufferID;
}

void LoopBufferMgr::__logBufferMap() const {
  TRACE_FUNC_ENTER();
  if (!__ENABLE_DEBUG_LOG) {
    return;
  }
  std::ostringstream oss;
  oss << "LoopBufferMap:";
  {
    std::lock_guard<std::mutex> __l(m_buffer_map_lock);
    for (const auto& bufferMapItem : m_loop_buffer_map) {
      const auto& __bufferID = bufferMapItem.first;
      const auto& __indexMap = bufferMapItem.second;
      oss << "\n[ID:" << BID2Name(__bufferID) << "]";
      for (const auto& indexMapItem : __indexMap) {
        const auto& __index = indexMapItem.first;
        const auto& __loopBuffer = indexMapItem.second;
        oss << "\n[Index:" << toLoopBufferIndexStr(__index)
            << ", Ptr:" << __loopBuffer.m_buffer->mImageBuffer.get()
            << ", REQ:" << __loopBuffer.m_req_no << "]";
      }
    }
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

void LoopBufferMgr::__logMappingMap() const {
  TRACE_FUNC_ENTER();
  std::ostringstream oss;
  oss << "CurToPreMappingMap:";
  {
    for (const auto& it : m_cur_to_pre_mapping_map) {
      oss << "\n[Cur:" << BID2Name(it.first)
          << "->Pre:" << BID2Name(it.second) << "]";
    }
  }
  VSDOF_LOGD("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
