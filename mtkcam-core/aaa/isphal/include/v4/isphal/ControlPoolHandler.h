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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef AAA_ISPHAL_INCLUDE_V4_ISPHAL_CONTROLPOOLHANDLER_H_
#define AAA_ISPHAL_INCLUDE_V4_ISPHAL_CONTROLPOOLHANDLER_H_

#include <deque>
#include <vector>
#include <cstdint>  // uint32_t, int32_t
#include <mutex>


namespace mtk {
namespace isphal {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//        Declaraion of Control Pool Handler amd Description of Allocation
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template<typename T>
struct PreAllocDescriptor {
  T* control;
  uint32_t index;
};

template<typename T, uint32_t kSize>
class ControlPoolHandler {
 private:
  T control_storage[kSize];
  std::deque<uint32_t> available_control;
  std::mutex control_mutex;

 public:
  ControlPoolHandler();

  void lock() { control_mutex.lock(); }

  void unlock() { control_mutex.unlock(); }

  uint32_t getDataSize() { return available_control.size(); }

  bool getControlList(
    uint32_t request_size,
    std::vector<PreAllocDescriptor<T>>& desc_list);

  bool releaseControlList(
    std::vector<PreAllocDescriptor<T>>& desc_list);
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//        Definition of Control Pool Handler
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template<typename T, uint32_t kSize>
ControlPoolHandler<T, kSize>::ControlPoolHandler() {
  std::lock_guard<std::mutex> lock(control_mutex);

  for (uint32_t i = 0; i < kSize; i++)
    available_control.push_back(i);
}

template<typename T, uint32_t kSize>
bool ControlPoolHandler<T, kSize>::getControlList(
  uint32_t request_size,
  std::vector<PreAllocDescriptor<T>>& desc_list) {
  if (available_control.size() < request_size)
    return false;

  desc_list.reserve(request_size);

  std::lock_guard<std::mutex> lock(control_mutex);

  for (uint32_t i = 0; i < request_size; i++) {
    PreAllocDescriptor<T> desc;

    desc.index = available_control.front();

    desc.control = &control_storage[desc.index];

    available_control.pop_front();

    desc_list.emplace_back(desc);
  }

  return true;
}

template<typename T, uint32_t kSize>
bool ControlPoolHandler<T, kSize>::releaseControlList(
    std::vector<PreAllocDescriptor<T>>& desc_list) {
  std::lock_guard<std::mutex> lock(control_mutex);

  for (auto desc : desc_list) {
    available_control.push_back(desc.index);
  }

  return true;
}

};  // namespace isphal
};  // namespace mtk
// #endif  // LOG_TAG
#endif  // AAA_ISPHAL_INCLUDE_V4_ISPHAL_CONTROLPOOLHANDLER_H_
