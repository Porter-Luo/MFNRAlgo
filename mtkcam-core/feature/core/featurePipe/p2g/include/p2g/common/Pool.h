/* Copyright statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_POOL_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_POOL_H_

#include <stdint.h>

// #include <array>
#include <chrono>
#include <memory>
#include <utility>
#include <unordered_map>
#include <algorithm>
#include <mutex>
#include <condition_variable>
#include <vector>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

enum class pool_op_status {
  success = 0,
  busy,
  empty,
  full,
};

template<typename _Tp>
static uintptr_t addr(_Tp& v) {
  return reinterpret_cast<uintptr_t>(&v);
}
template<typename _Tp>
static uintptr_t addr(_Tp* v) {
  return reinterpret_cast<uintptr_t>(&(*v));
}
template<typename _Tp>
static uintptr_t addr(std::shared_ptr<_Tp> v) {
  return reinterpret_cast<uintptr_t>(&(*v));
}
template<typename _Tp>
static uintptr_t addr(std::unique_ptr<_Tp> v) {
  return reinterpret_cast<uintptr_t>(&(*v));
}

template<typename _Tp>
class Pool {
 public:
  typedef _Tp                 value_type;
  typedef value_type&         reference;
  typedef const value_type&   const_reference;
  typedef value_type*         pointer;
  typedef const value_type*   const_pointer;

 public:
  explicit Pool(size_t size, const char* name);
  ~Pool() = default;
  Pool(const Pool&) = delete;
  Pool& operator=(const Pool&) = delete;
  /**
   * @brief acquire specific item from the pool w/ read/write capability.
   *        Blocking if the item is not avaible.
   *
   * @param id represents which item user acquire.
   * @return _Tp* gives user ownership by pointer, which means pool holds
   *              the object lifetime.
   */
  _Tp* acquire(size_t id);
  /**
   * @brief get specific item from the pool w/ read capability only.
   *        The function is non-blocking.
   *
   * @param id represents which item user acquire.
   * @return const _Tp* gives user read capability.
   */
  const _Tp* get(size_t id);
  /**
   * @brief recycle the item to the pool by pointer from calling acquire().
   *        This function use std::map the change corresponding object status.
   *        MIPS is higher. not recommended.
   *
   * @param ptr represents the pointer to the recycled item.
   */
  void recycle(pointer ptr);
  /**
   * @brief recycle the item to the pool by index when calling acquire().
   *        This function is MIPS-friendly.
   *
   * @param id represents the index to the recycled item.
   */
  void recycle(size_t id);
  /**
   * @brief user is able to do something on all items in the pool, such as
   *        mark id
   *
   * @tparam FUNC function declaration type
   * @param f call for each elements
   */
  template<typename FUNC>
  void for_each_element(const FUNC& f) {
    for_each(mQueue.begin(), mQueue.end(), f);
  }
  const char* getName() const {
    return mName;
  }

 private:
  enum class elem_state {
    valid = 0,  /* The data can safely be read. */
    waiting,    /* The data is coming but not ready yet. */
    invalid,    /* The data is invalid and will never exist. */
  };

  struct elem_ctrl {
    std::atomic<elem_state> state_ = elem_state::valid;

    /* member for blocking case */
    std::mutex mutex_;
    std::condition_variable cond_;

    elem_ctrl() : state_(elem_state::invalid) {}
    // helper function
    elem_state state() { return state_.load(std::memory_order_relaxed); }
    bool clear_state(elem_state old_state);
    bool set_state(elem_state new_state);
  };

 private:
  // Helper functions.
  size_t get_pos(pointer &elem) const;
  elem_ctrl& get_ctrl(pointer& elem);

 private:
  const size_t mPoolSize;
  std::vector<_Tp> mQueue;
  std::vector<elem_ctrl> mCtrl;
  std::unordered_map<uintptr_t, size_t> mPos;  /* fixed after ctor */
  int32_t mDebugLevel;
  const char* mName;
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_POOL_H_
