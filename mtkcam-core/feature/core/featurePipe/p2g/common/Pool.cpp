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
 * MediaTek Inc. (C) 2019. All rights reserved.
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

#include <p2g/common/Pool.h>
#include <p2g/p2gMgr/SkipMgr.h>  // Cluster

#include <memory>
#include <algorithm>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "POOL"
#define PIPE_TRACE TRACE_P2G_POOL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

template<typename _Tp>
Pool<_Tp>::Pool(size_t size, const char* name)
    : mPoolSize(size)
    , mQueue(size)
    , mCtrl(size)
    , mName(name) {
  if (mPoolSize == 0) {
    MY_LOGE("empty queue");
  }
  mDebugLevel =
    PPUtil::property_get_int32("vendor.debug.p2g.pool.log", 0);
  for (size_t i = 0; i < mPoolSize; i++) {
    uintptr_t address = addr(mQueue[i]);
    mPos[address] = i;
    mCtrl[i].state_ = elem_state::valid;
    MY_LOGD_IF(mDebugLevel,
        "%s syncId = %zu, elem = 0x%" PRIxPTR "",
        mName ? mName : "unknown", i, address);
  }
}

template<typename _Tp>
size_t Pool<_Tp>::get_pos(pointer& elem) const {
  uintptr_t address = addr(elem);
  if (mPos.count(address) > 0) {
    return mPos.at(address);
  } else {
    MY_LOGF("failed to get pos, addr = %lx", address);
    return 0;
  }
}

template<typename _Tp>
typename Pool<_Tp>::elem_ctrl&
Pool<_Tp>::get_ctrl(pointer& elem) {
  return mCtrl.at(get_pos(elem));
}

template<typename _Tp>
_Tp* Pool<_Tp>::acquire(size_t syncID) {
  if (syncID >= mPoolSize) {
    MY_LOGF("invalid acquire id:%zu, pool size:%zu", syncID, mPoolSize);
    return nullptr;
  }
  auto& elem = mQueue.at(syncID);
  auto& ctrl = mCtrl.at(syncID);
  elem_state old_state = ctrl.state();
  // valid, return
  if (old_state == elem_state::valid) {
    if (ctrl.clear_state(elem_state::valid)) {
      return &elem;
    }
  }
  // waiting
  {
    std::unique_lock<std::mutex> _l(ctrl.mutex_);
    while (ctrl.state() == elem_state::waiting) {
      std::cv_status status =
          ctrl.cond_.wait_for(_l, std::chrono::milliseconds(30));
      if (status == std::cv_status::timeout) {
        MY_LOGW("acquire item %zu timeout %s", syncID, getName());
      }
    }
    ctrl.clear_state(elem_state::valid);
  }
  MY_LOGD_IF(mDebugLevel,
    "%s syncId = %zu, elem = 0x%" PRIxPTR "", getName(), syncID, addr(elem));
  return &elem;
}

template<typename _Tp>
const _Tp* Pool<_Tp>::get(size_t syncID) {
  return &(mQueue.at(syncID));
}

template<typename _Tp>
void Pool<_Tp>::recycle(pointer elem) {
  auto& ctrl = get_ctrl(elem);
  elem_state old_state = ctrl.state();
  ctrl.set_state(elem_state::valid);
  MY_LOGD_IF(mDebugLevel,
    "elem = 0x%" PRIxPTR "", addr(elem));
}

template<typename _Tp>
void Pool<_Tp>::recycle(size_t id) {
  auto& ctrl = mCtrl.at(id);
  elem_state old_state = ctrl.state();
  ctrl.set_state(elem_state::valid);
  MY_LOGD_IF(mDebugLevel, "%s id = %zu", getName(), id);
}

template<typename _Tp>
bool Pool<_Tp>::elem_ctrl::set_state(elem_state new_value) {
  elem_state old_value = elem_state::waiting;
  if (!state_.compare_exchange_weak(old_value, new_value,
                                    std::memory_order_release)) {
    MY_LOGW("status exchanged failed due to busy");
    return false;
  }
  return true;
}

template<typename _Tp>
bool Pool<_Tp>::elem_ctrl::clear_state(elem_state old_value) {
  if (!state_.compare_exchange_weak(old_value, elem_state::waiting,
                                    std::memory_order_release)) {
    MY_LOGE("status exchanged failed due to busy");
    return false;
  }
  return true;
}

// explicit instantiations
template class Pool<Cluster>;

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
