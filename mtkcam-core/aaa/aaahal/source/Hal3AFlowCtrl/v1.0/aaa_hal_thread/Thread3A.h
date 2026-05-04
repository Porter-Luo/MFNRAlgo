/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_THREAD_THREAD3A_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_THREAD_THREAD3A_H_

#include "ThreadBase.h"
// trace
#include <aaa_trace.h>

#include <memory>
#include <list>

namespace mtk {
namespace hal3a {

class Thread3A : public ThreadBase {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  // priority : NICE_CAMERA_3A_MAIN, NICE_CAMERA_AF
  bool start(const char* p_name,
             int32_t priority);

 protected:
  void* onThreadLoop();
  /**
   * @brief Add statistics number into stt_done_list of 3a key result
   * @param [in] thread_request: thread request
   * @return
   */
  void addSttToDoneList(const mtk_thread_request& thread_request);

 public:  //    Ctor/Dtor.
  Thread3A(unsigned sensor_index, IHal3ACb* p_hal3a_cb)
      : ThreadBase(sensor_index, p_hal3a_cb) {}
  Thread3A()
      : ThreadBase() {}
  virtual ~Thread3A() {}

  Thread3A(const Thread3A&);
  Thread3A& operator=(const Thread3A&);
};

class ThreadAF : public ThreadBase {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  // priority : NICE_CAMERA_3A_MAIN, NICE_CAMERA_AF
  bool start(const char* p_name,
             int32_t priority);

 protected:
  void* onThreadLoop();

 public:  //    Ctor/Dtor.
  ThreadAF(uint32_t sensor_index, IHal3ACb* p_hal3a_cb)
      : ThreadBase(sensor_index, p_hal3a_cb) {}
  ThreadAF()
      : ThreadBase() {}
  virtual ~ThreadAF() {}

  ThreadAF(const ThreadAF&);
  ThreadAF& operator=(const ThreadAF&);
};
};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_THREAD_THREAD3A_H_
