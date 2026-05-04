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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

/**
 * @file IPeripheralController.h
 * @brief Declarations of Abstraction of control lens and flash driver
 */
#ifndef AAA_PERIPHERALCONTROLLER_SOURCE_PERIPHERALCONTROLLER_H_
#define AAA_PERIPHERALCONTROLLER_SOURCE_PERIPHERALCONTROLLER_H_

#include <IPeripheralController.h>
#include <iccu_mgr.h>
#include <ircut_drv.h>
#include <mtkcam-interfaces/def/BuiltinTypes.h>
#include <mtkcam-interfaces/def/UITypes.h>
#include <mtkcam-interfaces/hw/mem/cam_cal_drv.h>
#include <mtkcam-interfaces/utils/sys/SensorProvider.h>
#include <mtkcam-interfaces/utils/sys/GyroMVProvider.h>
#include <nvbuf_util.h>
#include <ois_drv.h>
#include <ozoom_drv.h>
#include <strobe_hal.h>
#include <tof_drv.h>
#include <vcm_drv.h>

#include <condition_variable>
#include <list>
#include <memory>
#include <mutex>
#include <thread>

namespace mtk {
namespace hal3a {

class ThreadHelper {
 public:
  typedef std::function<void()> job_t;

  ThreadHelper() {}
  ~ThreadHelper() {}

  void Start(const char* p_name, int32_t priority) {
    std::lock_guard<std::mutex> lock(m_life_mutex);
    if (!m_thrd_en) {
      m_want_exit = false;
      {
        std::lock_guard<std::mutex> lock(m_job_mutex);
        m_job_queue.clear();
      }
      // Create thread
      m_thrd = std::thread(&ThreadHelper::ThreadLoop, this);
      pthread_setname_np(m_thrd.native_handle(), p_name);
      sched_param thread_param;
      int32_t policy;
      pthread_getschedparam(pthread_self(), &policy, &thread_param);
      thread_param.sched_priority = priority;
      pthread_setschedparam(m_thrd.native_handle(), SCHED_OTHER, &thread_param);
      m_thrd_en = true;
      m_thrd_loop_status = true;
    }
  }

  void Stop() {
    std::lock_guard<std::mutex> _lk1(m_life_mutex);
    if (m_thrd_en && m_thrd_loop_status) {
      std::lock_guard<std::mutex> _lk2(m_job_mutex);
      m_want_exit = true;
      m_job_start.notify_all();
      m_job_done.notify_all();
    }
    if (m_thrd.joinable())
      m_thrd.join();
    m_thrd_en = false;
  }

  void AddJob(job_t job) {
    std::lock_guard<std::mutex> lock(m_job_mutex);
    m_job_queue.push_back(job);
    m_job_start.notify_all();
  }

  void WaitJobDone() {
    while (true) {
      std::unique_lock<std::mutex> lock(m_job_mutex);
      m_job_done.wait(lock, [&]() { return m_job_queue.empty(); });
      if (m_job_queue.empty())
        break;
    }
  }

 private:
  void* ThreadLoop() {
    while (true) {
      // if job not exist, wait for job

      std::unique_lock<std::mutex> lock(m_job_mutex);
      // true is not waiting, false is waiting
      m_job_start.wait(lock,
                       [&]() { return (m_want_exit || !m_job_queue.empty()); });

      // check thread stop
      if (m_want_exit)
        break;
      // Do job

      if (!m_job_queue.empty()) {
        auto job = m_job_queue.front();
        m_job_queue.pop_front();
        job();
      }

      m_job_done.notify_all();
    }

    m_thrd_loop_status = false;
    return NULL;
  }

 private:
  std::thread m_thrd;
  std::condition_variable m_job_start;
  std::condition_variable m_job_done;
  std::mutex m_life_mutex;
  std::mutex m_job_mutex;
  std::list<job_t> m_job_queue;
  bool m_thrd_en = false;
  bool m_want_exit = false;
  bool m_thrd_loop_status = false;

  ThreadHelper(const ThreadHelper&);             // no copying!
  ThreadHelper& operator=(const ThreadHelper&);  // no copying!
};

enum MtkPeripheralStage {
  kStageNone = 0,
  kStageNotifyPwrOn,
  kStageStart,
  kStageNotifyPwrOff,
};
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class PeripheralController : public IPeripheralController {
 public:
  virtual int32_t notifyPowerOn();
  virtual int32_t notifyPowerOff();

  /**
   * @brief notify callback
   * @param [in] eId Notification message type
   * @param [in] i4Arg0 is one parameter
   * @param [in] i4Arg1 is one parameter
   * @param [in] i4Arg2 is second parameter
   * @param [in] i4Arg3 is third parameter
   */
  virtual void NotifyEvent(MtkNotifyEventId notify_event_id,
                           intptr_t arg0,
                           intptr_t arg1,
                           intptr_t arg2,
                           intptr_t arg3);
  virtual void NotifyEvent_2(MtkNotifyEventId notify_event_id,
                           intptr_t arg0,
                           intptr_t arg1,
                           intptr_t arg2,
                           intptr_t arg3);

 public:
  explicit PeripheralController(uint32_t sensor_idx);
  virtual ~PeripheralController();

 private:
  /**
   * @brief init 3A
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t Init();

  /**
   * @brief uninit 3A
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t Uninit();

  /**
   * @brief start 3A
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t Start();

  /**
   * @brief stop 3A
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t Stop();

  virtual void NotifyEvent_Part1(MtkNotifyEventId notify_event_id,
                           intptr_t arg0,
                           intptr_t arg1,
                           intptr_t arg2,
                           intptr_t arg3);

  virtual void NotifyEvent_Part2(MtkNotifyEventId notify_event_id,
                           intptr_t arg0,
                           intptr_t arg1,
                           intptr_t arg2,
                           intptr_t arg3);

  struct SensorProviderHandle {
    std::mutex lock;
    std::shared_ptr<NSCam::Utils::SensorProvider> inst = nullptr;
  };

 private:
  uint32_t m_sensor_index;
  uint32_t m_sensor_dev;
  uint32_t m_sensor_id;
  uint32_t m_module_id;
  VCMDrv* m_vcm_drv;  // VCM driver
  OISDrv* m_ois_drv;  // OIS driver
  OzoomDrv* m_ozoom_drv;
  TOFDrv* m_tof_drv;  // TOF driver
  IRCUTDrv* m_ircut_drv;
  StrobeHal* m_strobe_hal;
  CamCalDrvBase* m_cal_drv;
  NvBufUtil* m_nvram_drv;
  SensorProviderHandle m_sensor_provider;
  NSCcuIf::ICcuMgrExt* m_cculog_drv;
  std::mutex m_lock;
  MtkPeripheralStage m_stage;
  ThreadHelper m_thread;
  bool m_ois_enable;
  NSCam::Utils::eSensorType m_ois_type;
  std::shared_ptr<NSCam::Utils::GyroMVProvider> m_GyroMVProvider;
};

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_PERIPHERALCONTROLLER_SOURCE_PERIPHERALCONTROLLER_H_
