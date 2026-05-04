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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "OzoomDrv"

#include <camera_custom_lens.h> /* custom */
#include <ozoom_drv.h>

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/prctl.h>
#include <time.h>
#include <unistd.h>

#include <array>
#include <condition_variable>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "linux/media.h"
#include "linux/v4l2-subdev.h"
#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/std/ULog.h" /* Log */

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_AF_BASIC);
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

// trace
// multiton

struct mtk_ozoom_motor_info {
  int32_t group_id;
  struct StepperMotorInformation* p_zoom_info;
  struct StepperMotorInformation* p_focus_info;
};

#define GETTIMESTAMP(time)                                      \
  {                                                             \
    struct timespec t;                                          \
    int64_t timestamp;                                          \
                                                                \
    t.tv_sec = t.tv_nsec = 0;                                   \
    timestamp = 0;                                              \
    clock_gettime(CLOCK_MONOTONIC, &t);                         \
    timestamp = ((t.tv_sec) * 1000000000LL + t.tv_nsec) / 1000; \
    time = timestamp;                                           \
  }

#define OZ_MAGIC 'S'
#define VIDIOC_MTK_S_MOTOR_INIT \
  _IOW(OZ_MAGIC, BASE_VIDIOC_PRIVATE + 2, struct StepperMotorInit)
#define VIDIOC_MTK_S_MOTOR_PARAM \
  _IOW(OZ_MAGIC, BASE_VIDIOC_PRIVATE + 4, struct StepperMotorParameter)
#define VIDIOC_MTK_G_MOTOR_STATUS \
  _IOWR(OZ_MAGIC, BASE_VIDIOC_PRIVATE + 6, struct mtk_ozoom_motor_info)

/* Log */
// #define MTKAAA_LOGD(...)
// #define MTKAAA_LOGW(...)

#define MEDIA_DEVPATH_MAXSIZE 32
#define MEDIA_DEVPATH_MAXCNT 32
#define SUB_DEVPATH_MAXCNT 32
#define MEDIA_DRVNAME "mtk_camera_af"

#define OPTICAL_WIDE_POSITION 2048
#define OPTICAL_FAR_POSITION 2048

enum {
  LENS_GROUP_FOCUS = (1 << 0),
  LENS_GROUP_ZOOM = (1 << 1),
};

enum {
  LENS_MOTOR_DIR_FAR,
  LENS_MOTOR_DIR_NEAR,
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define OZOOM_SENSOR_IDX_MAX 8
#define MY_INST_OZOOM INST_T<OzoomDrv>
static std::array<MY_INST_OZOOM, OZOOM_SENSOR_IDX_MAX> g_Multiton;

class ThreadHelper {
 public:
  typedef std::function<void()> job_t;

  ThreadHelper() {}
  ~ThreadHelper() {}

  void Start(char* p_name, int32_t priority) {
    std::lock_guard<std::mutex> lock(m_life_mutex);
    if (!m_thrd_en) {
      m_want_exit = false;
      m_job_queue.clear();
      // Create thread
      m_thrd = std::thread(&ThreadHelper::ThreadLoop, this);
      pthread_setname_np(m_thrd.native_handle(), p_name);
      sched_param thread_param;
      int32_t policy;
      pthread_getschedparam(pthread_self(), &policy, &thread_param);
      thread_param.sched_priority = priority;
      pthread_setschedparam(m_thrd.native_handle(), SCHED_OTHER, &thread_param);
      m_thrd_en = true;
    }
  }

  void Stop() {
    std::lock_guard<std::mutex> lock(m_life_mutex);
    if (m_thrd_en) {
      m_want_exit = true;
      m_job_start.notify_all();
      m_job_done.notify_all();
      if (m_thrd.joinable())
        m_thrd.join();
      m_thrd_en = false;
    }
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
      {
        std::unique_lock<std::mutex> lock(m_job_mutex);
        m_job_start.wait(
            lock, [&]() { return (m_want_exit || !m_job_queue.empty()); });
      }
      // check thread stop
      if (m_want_exit)
        break;
      // Do job
      {
        std::lock_guard<std::mutex> lock(m_job_mutex);
        if (!m_job_queue.empty()) {
          auto job = m_job_queue.front();
          m_job_queue.pop_front();
          job();
        }
        m_job_done.notify_all();
      }
    }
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

  ThreadHelper(const ThreadHelper&);             // no copying!
  ThreadHelper& operator=(const ThreadHelper&);  // no copying!
};

static ThreadHelper ozoom_init_thrd;

inline int clipValue(int input, int min, int max) {
  if (input < min)
    return min;
  if (input > max)
    return max;
  return input;
}

OzoomDrv* OzoomDrv::GetInstance(int32_t sensor_index) {
  if (sensor_index >= OZOOM_SENSOR_IDX_MAX || sensor_index < 0) {
    MY_LOGE("Unsupport sensor Index: %d\n", sensor_index);
    return nullptr;
  }

  MY_INST_OZOOM& rSingleton = g_Multiton[sensor_index];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<OzoomDrv>(sensor_index);
  });

  return rSingleton.instance.get();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
OzoomDrv::OzoomDrv(int32_t sensor_index) {
  m_sensor_dev = sensor_index;
  m_sensor_index = sensor_index;

  m_user_count = 0;
  m_fd_driver = -1;

  m_ozoom_id = 0;
  memset(m_ozoom_drv_name, 0, sizeof(uint8_t) * OZOOM_FILE_NAME_SIZE);

  m_moving_timestamp = 0;
  m_previous_moving_timestamp = 0;
  m_entry_timestamp = 0;
  ozoom_init_done = 0;
  ozoom_thread_en = 0;

  memset(&focus_profile, 0, sizeof(OpticalZoomProfile));
  memset(&zoom_profile, 0, sizeof(OpticalZoomProfile));
  ResetOzoomInformation();
}

// O-Zoom +++ impletment reset function
void OzoomDrv::ResetOzoomInformation(void) {
  focus_position = 0;
  previous_focus_position = 0;
  focus_status = 0;
  focus_target = 0;
  focus_excitation = 0;
  focus_speed = 0;
  zoom_position = 0;
  previous_zoom_position = 0;
  zoom_status = 0;
  zoom_target = 0;
  zoom_excitation = 0;
  zoom_speed = 0;
  m_moving_timestamp = 0;
  m_previous_moving_timestamp = 0;

  memset(&stm_param, 0, sizeof(StepperMotorParameter));

  return;
}

// O-Zoom +++ impletment load lens profile function
void OzoomDrv::LoadOzoomLensProfile(void) {
  memset(&focus_profile, 0, sizeof(OpticalZoomProfile));
  memset(&zoom_profile, 0, sizeof(OpticalZoomProfile));

  focus_profile.driving_type =
      focus_profile_buf[0]; /* Manual/Screw/Motorized/ICS */
  focus_profile.phase_type =
      focus_profile_buf[1]; /* (0):2-2phase, (1):1-2phase */
  focus_profile.cw_to_near_tele =
      focus_profile_buf[2]; /* motor cw(forward) for NEAR/TELE side */
  focus_profile.pi_pos = focus_profile_buf[3]; /* step position of PI */
  focus_profile.init_pos =
      focus_profile_buf[4]; /* default pos while focus/zoom initial done */
  focus_profile.far_wide_opt =
      focus_profile_buf[5]; /* optical position @ far/wide */
  focus_profile.near_tele_opt =
      focus_profile_buf[6]; /* optical position @ near/tele */
  focus_profile.far_wide_limit =
      focus_profile_buf[7]; /* mechanical limit pos @ far/wide */
  focus_profile.near_tele_limit =
      focus_profile_buf[8]; /* mechanical limit pos @ near/tele */
  focus_profile.defpps = focus_profile_buf[9];  /* default driving PPS */
  focus_profile.minpps = focus_profile_buf[10]; /* min driving PPS */
  focus_profile.maxpps = focus_profile_buf[11]; /* max driving PPS */
  focus_profile.stroke_limit =
      focus_profile_buf[12]; /* stroke between zoom and focus */
  focus_profile.pi_home_level =
      focus_profile_buf[13]; /* IO level of PI while at home/close */
  focus_profile.pi_far_wide_level =
      focus_profile_buf[14]; /* IO level of PI while @ WIDE/FAR STOP position */
  focus_profile.reset_to_home =
      focus_profile_buf[15]; /* Force reset to home when lunch camera */
  focus_profile.algo_pos_offset =
      (OPTICAL_FAR_POSITION -
       focus_profile.far_wide_opt); /* Optical wide/far offset */
  MY_LOGD("focus type %d phase %d opt %d-%d,limit %d-%d, pps %d-%d offset %d",
          focus_profile.driving_type, focus_profile.phase_type,
          focus_profile.far_wide_opt, focus_profile.near_tele_opt,
          focus_profile.far_wide_limit, focus_profile.near_tele_limit,
          focus_profile.minpps, focus_profile.maxpps,
          focus_profile.algo_pos_offset);

  zoom_profile.driving_type =
      zoom_profile_buf[0]; /* Manual/Screw/Motorized/ICS */
  zoom_profile.phase_type =
      zoom_profile_buf[1]; /* (0):2-2phase, (1):1-2phase */
  zoom_profile.cw_to_near_tele =
      zoom_profile_buf[2]; /* motor cw(forward) for NEAR/TELE side */
  zoom_profile.pi_pos = zoom_profile_buf[3]; /* step position of PI */
  zoom_profile.init_pos =
      zoom_profile_buf[4]; /* default pos while focus/zoom initial done */
  zoom_profile.far_wide_opt =
      zoom_profile_buf[5]; /* optical position @ far/wide */
  zoom_profile.near_tele_opt =
      zoom_profile_buf[6]; /* optical position @ near/tele */
  zoom_profile.far_wide_limit =
      zoom_profile_buf[7]; /* mechanical limit pos @ far/wide */
  zoom_profile.near_tele_limit =
      zoom_profile_buf[8]; /* mechanical limit pos @ near/tele */
  zoom_profile.defpps = zoom_profile_buf[9];  /* default driving PPS */
  zoom_profile.minpps = zoom_profile_buf[10]; /* min driving PPS */
  zoom_profile.maxpps = zoom_profile_buf[11]; /* max driving PPS */
  zoom_profile.stroke_limit =
      zoom_profile_buf[12]; /* stroke between zoom and focus */
  zoom_profile.pi_home_level =
      zoom_profile_buf[13]; /* IO level of PI while at home/close */
  zoom_profile.pi_far_wide_level =
      zoom_profile_buf[14]; /* IO level of PI while @ WIDE/FAR STOP position */
  zoom_profile.reset_to_home =
      zoom_profile_buf[15]; /* Force reset to home when lunch camera */
  zoom_profile.algo_pos_offset =
      (OPTICAL_WIDE_POSITION -
       zoom_profile.far_wide_opt); /* Optical wide/far offset */
  MY_LOGD("zoom type %d phase %d opt %d-%d, limit %d-%d, pps %d-%d %d",
          zoom_profile.driving_type, zoom_profile.phase_type,
          zoom_profile.far_wide_opt, zoom_profile.near_tele_opt,
          zoom_profile.far_wide_limit, zoom_profile.near_tele_limit,
          zoom_profile.minpps, zoom_profile.maxpps,
          zoom_profile.algo_pos_offset);

  return;
}

int32_t OzoomDrv::ConvertLensMotorStep(int32_t src,
                                       int32_t dest,
                                       OpticalZoomProfile* profile) {
  int32_t step = 0;

  if (profile) {
    if (ENUM_LENS_DRV_ICS == profile->driving_type) {
      step = abs(dest) - profile->algo_pos_offset;
    } else if (ENUM_LENS_DRV_MOTORIZED == profile->driving_type ||
               ENUM_LENS_DRV_SCREW == profile->driving_type) {
      step = abs(dest - src);
    } else {
      MY_LOGD("not support type (%d) ", profile->driving_type);
    }
  }

  return step;
}

int32_t OzoomDrv::ConvertLensMotorDirection(int32_t src,
                                            int32_t dest,
                                            OpticalZoomProfile* profile) {
  int32_t dir = 0;

  if (profile) {
    if ((ENUM_LENS_DRV_ICS == profile->driving_type) ||
        (ENUM_LENS_DRV_MOTORIZED == profile->driving_type) ||
        (ENUM_LENS_DRV_SCREW == profile->driving_type)) {
      dir = (dest > src) ? ((profile->cw_to_near_tele) ? (LENS_MOTOR_DIR_NEAR)
                                                       : (LENS_MOTOR_DIR_FAR))
                         : ((profile->cw_to_near_tele) ? (LENS_MOTOR_DIR_FAR)
                                                       : (LENS_MOTOR_DIR_NEAR));
    } else {
      MY_LOGD("not support type (%d) ", profile->driving_type);
    }
  }

  return dir;
}

int32_t OzoomDrv::GetLensPosition(int32_t target_position,
                                  OpticalZoomProfile* profile,
                                  StepperMotorInformation* motor_info) {
  int32_t pos = 0;

  if (profile) {
    if (ENUM_LENS_DRV_ICS == profile->driving_type) {
      pos = motor_info->exc_step;
      pos += profile->algo_pos_offset;
      if (target_position != pos) {
        MY_LOGD("invalid result = Set %d Get %d\n", target_position, pos);
      }
    } else if (ENUM_LENS_DRV_MOTORIZED == profile->driving_type ||
               ENUM_LENS_DRV_SCREW == profile->driving_type) {
      pos = target_position;
    } else {
      MY_LOGD("not support type (%d) ", profile->driving_type);
    }
  }

  return pos;
}

// O-Zoom +++ impletment initial function
int32_t OzoomDrv::LunchOzoomThread(void) {
  int32_t focus_init = 0, zoom_init = 0;
  ResetOzoomInformation();
  LoadOzoomLensProfile();

  MY_LOGD(
      "Dev(%d), [user_count] %d "
      "[ozoom_init_done] %d [ozoom_thread_en] %d +"
      "[m_fd_driver] %d ",
      m_sensor_dev, m_user_count, ozoom_init_done, ozoom_thread_en,
      m_fd_driver);

  if (m_fd_driver < 0) {
    if (m_ozoom_id == 0) {
      MY_LOGD("Dev(%d) , dummy lens", m_sensor_dev);
      return 0;
    } else {
      MY_LOGD("Dev(%d) , Lens error opening (%s)", m_sensor_dev,
              strerror(errno));
      return 0;
    }
  }

  if ((0 == ozoom_init_done) && (0 == ozoom_thread_en)) {
    if (m_user_count == 0) {
      int err;
      int errno;

      MY_LOGD("m_fd_driver(%d) ", m_fd_driver);

      if (m_fd_driver == -1) {
        MY_LOGE("Dev(%d) , Lens error opening (%s)", m_sensor_dev,
                strerror(errno));
      } else {
        // reset focus group and go to init position
        if (ENUM_LENS_DRV_ICS == focus_profile.driving_type) {
          StepperMotorInit motor_init;
          motor_init.group_id = LENS_GROUP_FOCUS;
          motor_init.reset_to_home = focus_profile.reset_to_home;
          errno = ioctl(m_fd_driver, VIDIOC_MTK_S_MOTOR_INIT, &motor_init);
          if (errno < 0) {
            MY_LOGE("Dev(%d), FOCUS_INIT, error %s\n", m_sensor_dev,
                    strerror(errno));
          } else {
            // sleep and poling init state? or blocking wait at kernel driver?
            memset(&stm_param, 0, sizeof(StepperMotorParameter));
            stm_param.group_id = LENS_GROUP_FOCUS;
            stm_param.focus.blocking_wait = 1;
            stm_param.focus.steps = focus_profile.init_pos;
            stm_param.focus.pps = focus_profile.defpps;
            stm_param.focus.direction = 0;
            stm_param.focus.excitation = 1;
            errno = ioctl(m_fd_driver, VIDIOC_MTK_S_MOTOR_PARAM, &stm_param);
            focus_target = focus_position =
                (focus_profile.init_pos + focus_profile.algo_pos_offset);
          }
          focus_init = errno;
        } else if (ENUM_LENS_DRV_SCREW == focus_profile.driving_type) {
          // 1. Go to PI position
          // sleep and poling init state? or blocking wait at kernel driver?
          // 2. Go to focus_profile.init_pos and blocking wait
        } else if (ENUM_LENS_DRV_MOTORIZED == focus_profile.driving_type) {
          // 1. Go to near limit position
          // sleep and poling init state? or blocking wait at kernel driver?
          // 2. Go to focus_profile.init_pos and blocking wait
        } else {
          // non-support lens type
        }

        // reset zoom group and go to init position
        if (ENUM_LENS_DRV_ICS == zoom_profile.driving_type) {
          StepperMotorInit motor_init;
          motor_init.group_id = LENS_GROUP_ZOOM;
          motor_init.reset_to_home = zoom_profile.reset_to_home;
          errno = ioctl(m_fd_driver, VIDIOC_MTK_S_MOTOR_INIT, &motor_init);
          if (errno < 0) {
            MY_LOGE("Dev(%d), ZOOM_INIT, error %s\n", m_sensor_dev,
                    strerror(errno));
          } else {
            // sleep and poling init state? or blocking wait at kernel driver?
            memset(&stm_param, 0, sizeof(StepperMotorParameter));
            stm_param.group_id = LENS_GROUP_ZOOM;
            stm_param.zoom.blocking_wait = 1;
            stm_param.zoom.steps = zoom_profile.init_pos;
            stm_param.zoom.pps = zoom_profile.defpps;
            stm_param.zoom.direction = 0;
            stm_param.zoom.excitation = 1;
            errno = ioctl(m_fd_driver, VIDIOC_MTK_S_MOTOR_PARAM, stm_param);
            zoom_target = zoom_position =
                (zoom_profile.init_pos + zoom_profile.algo_pos_offset);
          }
          zoom_init = errno;
        } else if (ENUM_LENS_DRV_SCREW == zoom_profile.driving_type) {
          // 1. Go to PI position
          // sleep and poling init state? or blocking wait at kernel driver?
          // 2. Go to zoom_profile.init_pos and blocking wait
        } else if (ENUM_LENS_DRV_MOTORIZED == zoom_profile.driving_type) {
          // 1. Go to near limit position
          // sleep and poling init state? or blocking wait at kernel driver?
          // 2. Go to zoom_profile.init_pos and blocking wait
        } else {
          // non-support lens type
        }
      }
    }

    m_user_count++;
    ozoom_init_done = ( (focus_init < 0) || (zoom_init < 0) )? (0) : (1);

    MY_LOGD(
        "Dev(%d) , [m_InitDone] %d [m_userCnt] %d [thread_en] %d Motor "
        "type %d %d-",
        m_sensor_dev, ozoom_init_done, m_user_count, ozoom_thread_en,
        focus_profile.driving_type, zoom_profile.driving_type);
    ozoom_thread_en = 1;
  }

  return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OzoomDrv::Init(int32_t sensor_id, int32_t module_id) {
  int is_auto_focus_supported = 0;
  // temp to mark custom API
  is_auto_focus_supported = GetOzoomProfile(
      m_sensor_index, sensor_id, module_id, &m_ozoom_id, m_ozoom_drv_name,
      &(zoom_profile_buf[0]), &(focus_profile_buf[0]), OZOOM_PROFILE_BUF_NUM);

  std::lock_guard<std::mutex> autoLock(ozoom_lock);
  MY_LOGD(
      "Dev(%d), [Ozoom Driver] %s [user_count] %d "
      "[is_auto_focus_supported] %d [ID] %d,%d +"
      "[m_fd_driver] %d ",
      m_sensor_dev, m_ozoom_drv_name, m_user_count, is_auto_focus_supported,
      sensor_id, module_id, m_fd_driver);

  if (is_auto_focus_supported == 0) {
    MY_LOGD("Dev(%d), the current module isn't support auto focus",
            m_sensor_dev);
    return 0;
  }

  if (m_user_count == 0) {
    if (m_fd_driver == -1) {
      m_fd_driver = GetV4l2SubDevice(m_ozoom_drv_name);
      // thread here
      ozoom_init_thrd.Start("OZoom_Init_Thread", NICE_CAMERA_3A_MAIN);
      ozoom_init_thrd.AddJob([&]() { LunchOzoomThread(); });
    }
  }

  MY_LOGW("Dev(%d) , [m_user_count] %d -", m_sensor_dev, m_user_count);

  return 1;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OzoomDrv::Uninit() {
  MY_LOGD("Dev(%d) , [m_user_count]%d [fdOzoom_main]%d +", m_sensor_dev,
          m_user_count, m_fd_driver);

  if (m_user_count == 1 || m_fd_driver > 0) {
    if (m_fd_driver > 0)
      close(m_fd_driver);
    ozoom_init_done = 0;
    ozoom_thread_en = 0;
    m_fd_driver = -1;
    ResetOzoomInformation();
  }

  ozoom_init_thrd.Stop();

  if (m_user_count > 0)
    m_user_count--;

  MY_LOGD("Dev(%d) , [m_user_count]%d [fdOzoom_main]%d -", m_sensor_dev,
          m_user_count, m_fd_driver);

  return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OzoomDrv::SetOzoomParameter(OpticalZoomParameter* set_param) {
  int32_t error_io;
  int32_t zoom_max, zoom_min;
  int32_t focus_max, focus_min, update_focus_timestamp;

  if (m_fd_driver < 0) {
    if (m_ozoom_id == 0) {  // no error log for dummy lens
      return 0;
    } else {
      MY_LOGE("Dev(%d) , invalid m_fd_driver = %d\n", m_sensor_dev,
              m_fd_driver);
      return 0;
    }
  }

  if (0 == ozoom_init_done) {
    MY_LOGD("Dev(%d) , driver initial (%d:%d)", m_sensor_dev, ozoom_thread_en,
            ozoom_init_done);
    return 0;
  }

  if (NULL == set_param) {
    MY_LOGE("Dev(%d) , null ptr (en:%d, init:%d)", m_sensor_dev,
            ozoom_thread_en, ozoom_init_done);
    return 0;
  }

  std::lock_guard<std::mutex> autoLock(ozoom_lock);
  memset(&stm_param, 0, sizeof(StepperMotorParameter));
  update_focus_timestamp = 0;
  GETTIMESTAMP(m_entry_timestamp);

  if (false == zoom_status) {
    // 1-1. Receive the focus target parameter
    zoom_target = set_param->zoom_target;
    zoom_excitation = set_param->zoom_exc;
    zoom_speed = set_param->zoom_speed;

    // 2-1. Zoom group from abs to relative
    if (zoom_profile.near_tele_limit > zoom_profile.far_wide_limit) {
      zoom_max = zoom_profile.near_tele_limit + zoom_profile.algo_pos_offset;
      zoom_min = zoom_profile.far_wide_limit + zoom_profile.algo_pos_offset;
    } else {
      zoom_max = zoom_profile.far_wide_limit + zoom_profile.algo_pos_offset;
      zoom_min = zoom_profile.near_tele_limit + zoom_profile.algo_pos_offset;
    }

    if (zoom_target > zoom_max || zoom_target < zoom_min) {
      MY_LOGD("Dev(%d) , invalid zoom target (%d) valid range as %d~%d\n",
              m_sensor_dev, zoom_target, zoom_min, zoom_max);
    }
    zoom_target = clipValue(zoom_target, zoom_min, zoom_max);
    zoom_speed =
        clipValue(zoom_speed, zoom_profile.minpps, zoom_profile.maxpps);

    // 3-1. Set relative position to motor driver
    stm_param.group_id |= LENS_GROUP_ZOOM;
    stm_param.zoom.direction =
        ConvertLensMotorDirection(zoom_position, zoom_target, &zoom_profile);
    stm_param.zoom.steps =
        ConvertLensMotorStep(zoom_position, zoom_target, &zoom_profile);
    stm_param.zoom.pps = zoom_speed;
    stm_param.zoom.excitation = zoom_excitation;
  }

  if (false == focus_status) {
    // 1-2. Receive the focus target parameter
    focus_target = set_param->focus_target;
    focus_excitation = set_param->focus_exc;
    focus_speed = set_param->focus_speed;
    // 2-2. Focus group from abs to relative
    if (focus_profile.near_tele_limit > focus_profile.far_wide_limit) {
      focus_max = focus_profile.near_tele_limit + focus_profile.algo_pos_offset;
      focus_min = focus_profile.far_wide_limit + focus_profile.algo_pos_offset;
    } else {
      focus_max = focus_profile.far_wide_limit + focus_profile.algo_pos_offset;
      focus_min = focus_profile.near_tele_limit + focus_profile.algo_pos_offset;
    }
    if (focus_target > focus_max || focus_target < focus_min) {
      MY_LOGD("Dev(%d) , invalid focus target (%d) valid range as %d~%d\n",
              m_sensor_dev, focus_target, focus_min, focus_max);
    }

    if ((focus_profile.stroke_limit > 0) &&
        ((focus_target + zoom_target) >
         (focus_profile.stroke_limit + focus_profile.algo_pos_offset))) {
      MY_LOGD(
          "Dev(%d) , invalid target (%d/%d) this lens with limit between "
          "focus and zoom as %d\n",
          m_sensor_dev, focus_target, zoom_target, focus_profile.stroke_limit);
      focus_target = abs(zoom_target - focus_target);
    }

    focus_target = clipValue(focus_target, focus_min, focus_max);
    focus_speed =
        clipValue(focus_speed, focus_profile.minpps, focus_profile.maxpps);

    // 3-2. Set relative position to motor driver
    stm_param.group_id |= LENS_GROUP_FOCUS;
    stm_param.focus.direction =
        ConvertLensMotorDirection(focus_position, focus_target, &focus_profile);
    stm_param.focus.steps =
        ConvertLensMotorStep(focus_position, focus_target, &focus_profile);
    stm_param.focus.pps = focus_speed;
    stm_param.focus.excitation = focus_excitation;
    update_focus_timestamp = true;
  }
  error_io = ioctl(m_fd_driver, VIDIOC_MTK_S_MOTOR_PARAM, stm_param);

  if (update_focus_timestamp) {
    m_previous_moving_timestamp = m_moving_timestamp;
    GETTIMESTAMP(m_moving_timestamp);
  }
  MY_LOGD(
      "[%s] Dev(%d), target/pps/exec focus (%d/%d/%d) zoom (%d/%d/%d)"
      "entrystamp(%" PRId64 ") movstamp(%" PRId64 ") busy Focus %d,Zoom %d\n",
      __FUNCTION__, m_sensor_dev, focus_target, focus_speed, focus_excitation,
      zoom_target, zoom_speed, zoom_excitation, m_entry_timestamp,
      m_moving_timestamp, focus_status, zoom_status);

  if (error_io < 0) {
    MY_LOGD("Dev(%d) , ioctl - SET_PARAM ID:%d F:%d Z:%d, error %s\n",
              m_sensor_dev, stm_param.group_id, stm_param.focus.steps,
              stm_param.zoom.steps, strerror(error_io));
    return 0;
  }

  return 1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OzoomDrv::GetOzoomInformation(struct OpticalZoomInformation* get_info) {
  int32_t error_io = 0;

  if (m_fd_driver < 0) {
    if (m_ozoom_id == 0) {  // no error log for dummy lens
      return 0;
    } else {
      MY_LOGD("Dev(%d) , invalid m_fd_driver = %d\n", m_sensor_dev,
              m_fd_driver);
      return 0;
    }
  }

  if (NULL == get_info) {
    MY_LOGE("Dev(%d) , null ptr (en:%d, init:%d)", m_sensor_dev,
            ozoom_thread_en, ozoom_init_done);
    return 0;
  }

  std::lock_guard<std::mutex> autoLock(ozoom_lock);
  if (0 == ozoom_init_done || 0 == ozoom_thread_en) {
    memset(get_info, 0, sizeof(OpticalZoomInformation));
    get_info->zoom_status = get_info->focus_status = -1;
    MY_LOGD("Dev(%d) , driver initial (en:%d, init:%d)", m_sensor_dev,
            ozoom_thread_en, ozoom_init_done);
    focus_status = -1;
    zoom_status = -1;
  } else {
    struct mtk_ozoom_motor_info stm;
    StepperMotorInformation stm_focus_info;
    StepperMotorInformation stm_zoom_info;

    memset(&stm_focus_info, 0, sizeof(StepperMotorInformation));
    memset(&stm_zoom_info, 0, sizeof(StepperMotorInformation));
    stm.group_id = LENS_GROUP_FOCUS | LENS_GROUP_ZOOM;
    stm.p_focus_info = &stm_focus_info;
    stm.p_zoom_info = &stm_zoom_info;
    error_io = ioctl(m_fd_driver, VIDIOC_MTK_G_MOTOR_STATUS, &stm);

    if (error_io < 0) {
      ResetOzoomInformation();
      zoom_status = focus_status = true;
      MY_LOGD("Dev(%d) , ioctl - FOCUS_ZOOM_STATUS %d %d, error %s\n",
              m_sensor_dev, focus_status, zoom_status, strerror(error_io));
    } else {
      zoom_status = stm_zoom_info.exc_status;
      focus_status = stm_focus_info.exc_status;
    }

    // motor idle, update target to current position
    if (false == zoom_status) {
      previous_zoom_position = zoom_position;
      zoom_position =
          GetLensPosition(zoom_target, &zoom_profile, &stm_zoom_info);
    }

    if (false == focus_status) {
      previous_focus_position = focus_position;
      focus_position =
          GetLensPosition(focus_target, &focus_profile, &stm_focus_info);
    }
    MY_LOGD("Dev(%d), pos(%d/%d) status(%d/%d) ts(%" PRId64 ") Range %d-%d\n",
            m_sensor_dev, focus_position, zoom_position, focus_status,
            zoom_status, m_moving_timestamp,
            focus_profile.far_wide_limit + focus_profile.algo_pos_offset,
            focus_profile.near_tele_limit + focus_profile.algo_pos_offset);
  }
  get_info->focus_position = focus_position;
  get_info->previous_focus_position = previous_focus_position;
  get_info->focus_status = focus_status;
  get_info->focus_near_stop =
      focus_profile.near_tele_limit + focus_profile.algo_pos_offset;
  get_info->focus_far_stop =
      focus_profile.far_wide_limit + focus_profile.algo_pos_offset;
  get_info->zoom_position = zoom_position;
  get_info->zoom_status = zoom_status;
  get_info->previous_zoom_position = previous_zoom_position;
  get_info->moving_timestamp = m_moving_timestamp;
  get_info->previous_moving_timestamp = m_previous_moving_timestamp;

  return 0;
}

int32_t OzoomDrv::IsOpticalZoomSupported(int32_t sensor_id, int32_t module_id) {
  int32_t is_zoom_focus_supported = 0;

  is_zoom_focus_supported =
      GetOzoomProfile(m_sensor_index, sensor_id, module_id, &m_ozoom_id,
                      m_ozoom_drv_name, NULL, NULL, 0);

  return is_zoom_focus_supported;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int OzoomDrv::GetV4l2MediaDevice(char* mdev_model_name) {
  int i = 0, mdev_fd = -1;

  if (!mdev_model_name)
    return -1;

  for (i = 0; i < MEDIA_DEVPATH_MAXCNT; i++) {
    struct media_device_info mdev_info;
    char mdev_name[MEDIA_DEVPATH_MAXSIZE];
    int ret = 0;

    memset(&mdev_info, 0, sizeof(struct media_device_info));

    ret = snprintf(mdev_name, sizeof(mdev_name), "/dev/media%d", i);

    if (ret < 0) {
      MY_LOGD("snprintf failed error(%s).", strerror(errno));
      continue;
    }

    mdev_fd = open(mdev_name, O_RDWR | O_NONBLOCK);

    if (mdev_fd < 0) {
      MY_LOGD("Cannot open '%s': %d, %s", mdev_name, errno, strerror(errno));
      continue;
    }

    ret = ioctl(mdev_fd, MEDIA_IOC_DEVICE_INFO, &mdev_info);

    if (ret < 0) {
      MY_LOGD("Failed to get device info for %s", mdev_name);
      close(mdev_fd);
      mdev_fd = -1;
      continue;
    }

    if (strncmp(mdev_model_name, mdev_info.model, strlen(mdev_model_name)) ==
        0) {
      MY_LOGD("Found media device (%s)", mdev_model_name);
      break;
    }

    close(mdev_fd);
    mdev_fd = -1;
  }

  return mdev_fd;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OzoomDrv::GetV4l2SubDevice(char* driver_name) {
  int i = 0, mdev_fd = -1, sdev_fd = -1, ret = 0;
  char mdev_name[MEDIA_DEVPATH_MAXSIZE];

  ret = snprintf(mdev_name, sizeof(mdev_name), MEDIA_DRVNAME);

  if (ret < 0)
    return -1;

  mdev_fd = GetV4l2MediaDevice(mdev_name);

  if (mdev_fd < 0)
    return -1;

  for (i = 0; i < SUB_DEVPATH_MAXCNT; i++) {
    struct media_entity_desc entity;
    char sdev_name[MEDIA_DEVPATH_MAXSIZE] = {0};

    memset(&entity, 0, sizeof(struct media_entity_desc));

    entity.id = i | MEDIA_ENT_ID_FLAG_NEXT;
    ret = ioctl(mdev_fd, MEDIA_IOC_ENUM_ENTITIES, &entity);

    if (ret < 0) {
      MY_LOGD("Done enumerating media entities, %s\n", strerror(errno));
      break;
    }

    MY_LOGD("entity name %s, type 0x%x, group id %d, major %d minor %d\n",
            entity.name, entity.type, entity.group_id, entity.dev.major,
            entity.dev.minor);

    if (entity.type == MEDIA_ENT_T_V4L2_SUBDEV_LENS) {
      MY_LOGD("driver name:%s entity name:%s", driver_name, entity.name);
      if (strncmp(driver_name, entity.name, strlen(driver_name)) == 0) {
        if (GetV4l2SubDevName(entity.dev.major, entity.dev.minor, sdev_name)) {
          sdev_fd = open(sdev_name, O_RDWR);
          MY_LOGD("Open subdev : %d (%s)\n", sdev_fd, sdev_name);
          break;
        }
      }
    }
  }

  if (mdev_fd >= 0) {
    close(mdev_fd);
    mdev_fd = -1;
  }

  return sdev_fd;
}

int32_t OzoomDrv::GetV4l2SubDevName(int major, int minor, char* subDevName) {
  char sysname[MEDIA_DEVPATH_MAXSIZE];
  char target[256];
  char* p;
  int ret;

  ret = snprintf(sysname, MEDIA_DEVPATH_MAXSIZE, "/sys/dev/char/%u:%u", major,
                 minor);
  if (ret < 0) {
    MY_LOGE("snprintf failed error(%s).", strerror(errno));
  }

  ret = readlink(sysname, target, sizeof(target) - 1);
  if (ret < 0) {
    MY_LOGE("readlink failed error(%s).", strerror(errno));
    return 0;
  }

  target[ret] = '\0';
  p = strrchr(target, '/');
  ret = snprintf(subDevName, MEDIA_DEVPATH_MAXSIZE, "/dev/%s", p + 1);
  if (ret < 0) {
    MY_LOGE("snprintf failed error(%s).", strerror(errno));
  }

  MY_LOGD("[%s] readlink:%s\n", __FUNCTION__, subDevName);

  return 1;
}
