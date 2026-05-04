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

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_THREAD_THREADBASE_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_THREAD_THREADBASE_H_

#include <aaa_hal_private.h>
#include <mtkcam-interfaces/def/PriorityDefs.h>

// std lib
#include <pthread.h>
#include <unistd.h>
#include <semaphore.h>
#include <list>
#include <memory>
#include <mutex>
#include <thread>
#include <condition_variable>

#include "IHal3ACb.h"

namespace mtk {
namespace hal3a {

using v1_0::mtk_thread_request;
class ThreadBase {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
 public:
  // priority : NICE_CAMERA_3A_MAIN, NICE_CAMERA_AF
  bool start(const char* p_name,
             int32_t priority);
  bool stop();
  int postRequest(const mtk_thread_request& r_request);
  int getRequestCount();
  int attachCb(IHal3ACb* pCb);
  int detachCb(IHal3ACb* pCb);
  int pause();
  int resume();

 protected:
  void* onThreadLoop();

 protected:
  uint32_t m_sensor_index;
  IHal3ACb* m_p_hal3a_cb;
  std::thread m_std_thread;
  std::mutex m_request_mutex;
  std::condition_variable m_request_cond;
  std::condition_variable m_pause_done;
  std::condition_variable m_sem_Pause;
  std::list<mtk_thread_request> m_request_list;
  bool m_b_thread_exist;
  bool m_b_thread_runing;
  pthread_attr_t m_pthread_attr;
  bool m_b_pause;
  int32_t m_log_en;

 public:  //    Ctor/Dtor.
  ThreadBase(uint32_t sensor_index, IHal3ACb* p_hal3a_cb);
  ThreadBase()
      : m_sensor_index(255),
        m_p_hal3a_cb(nullptr),
        m_std_thread(),
        m_request_mutex(),
        m_request_cond(),
        m_pause_done(),
        m_sem_Pause(),
        m_request_list(),
        m_b_thread_exist(false),
        m_b_thread_runing(false),
        m_pthread_attr(),
        m_b_pause(false),
        m_log_en(0) {}
  virtual ~ThreadBase() {}

  ThreadBase(const ThreadBase&);
  ThreadBase& operator=(const ThreadBase&);
};
};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_THREAD_THREADBASE_H_
