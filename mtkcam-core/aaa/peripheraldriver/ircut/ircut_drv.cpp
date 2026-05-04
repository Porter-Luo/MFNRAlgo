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
#define LOG_TAG "IrcutDrv"

#include <ircut_drv.h>
#include <camera_custom_lens.h> /* custom */

#include <errno.h>
#include <fcntl.h>
#include <linux/media.h>
#include <linux/v4l2-subdev.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/prctl.h>
#include <time.h>
#include <unistd.h>

// multiton
#include <array>
#include <condition_variable>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include "mtkcam-interfaces/def/PriorityDefs.h"

#include "mtkcam-interfaces/utils/std/ULog.h" /* Log */

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT);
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

/* Log */
// #define MTKAAA_LOGD(...)
// #define MTKAAA_LOGW(...)

#define MEDIA_DEVPATH_MAXSIZE 32
#define MEDIA_DEVPATH_MAXCNT 32
#define SUB_DEVPATH_MAXCNT 32
#define MEDIA_DRVNAME "mtk_camera_af"

/* structure of ircut set para */
struct IrcutPara {
  int32_t direction;
  int32_t on_off;
  int32_t pps;
  int32_t excitation;
  int32_t blocking_wait;
};

/* structure of ircut get info */
struct Info {
  int32_t exc_status;
  int32_t exc_step;
};

struct IrcutInfo {
  int32_t group_id;
  struct Info* p_info;
};

/* Control commnad */
#define OZ_MAGIC 'S'
#define VIDIOC_MTK_S_IRCUT_PARAM \
  _IOW(OZ_MAGIC, BASE_VIDIOC_PRIVATE + 10, struct IrcutPara)
#define VIDIOC_MTK_G_IRCUT_STATUS \
  _IOWR(OZ_MAGIC, BASE_VIDIOC_PRIVATE + 12, struct IrcutInfo)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define IRCUT_SENSOR_IDX_MAX 8
#define MY_INST_IRCUT INST_T<IRCUTDrv>
static std::array<MY_INST_IRCUT, IRCUT_SENSOR_IDX_MAX> g_Multiton;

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

static ThreadHelper ircut_init_thrd;

IRCUTDrv* IRCUTDrv::GetInstance(int32_t sensor_index) {
  if (sensor_index >= IRCUT_SENSOR_IDX_MAX || sensor_index < 0) {
    MY_LOGE("Unsupport sensor Index: %d\n", sensor_index);
    return nullptr;
  }

  MY_INST_IRCUT& rSingleton = g_Multiton[sensor_index];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<IRCUTDrv>(sensor_index);
  });

  return rSingleton.instance.get();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
IRCUTDrv::IRCUTDrv(int32_t sensor_index) {
  m_sensor_dev = sensor_index;
  m_sensor_index = sensor_index;

  m_user_count = 0;
  m_fd_driver = -1;

  m_ircut_id = 0;
  memset(m_ircut_drv_name, 0, sizeof(uint8_t) * 32);

  m_ircut_status = 0;
  m_previous_ircut_status = 0;
  m_moving_timestamp = 0;
  m_previous_moving_timestamp = 0;

  m_ircut_init_done = 0;
  m_ircut_thread_en = 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IRCUTDrv::Init(int32_t sensor_id, int32_t module_id) {
  int is_ircut_supported = GetIrcutDriverName(
      m_sensor_index, sensor_id, module_id, &m_ircut_id, m_ircut_drv_name);
  MY_LOGD("Dev(%d), [IRCUT Driver] %s [user_count] %d [is_ircut_support] %d +",
          m_sensor_dev, m_ircut_drv_name, m_user_count, is_ircut_supported);

  MY_LOGD("[IRCUT Driver] %d [sensor_id] %d [module_id] %d +", m_sensor_index,
          sensor_id, module_id);

  if (is_ircut_supported == 0) {
    MY_LOGD("Dev(%d), the current module isn't support IRCUT", m_sensor_dev);
    return 0;
  }

  std::lock_guard<std::mutex> autoLock(ircut_lock);
  if (m_user_count == 0) {
    if (m_fd_driver == -1) {
      // thread here
      ircut_init_thrd.Start("Ircut_Init_Thread", NICE_CAMERA_3A_MAIN);
      ircut_init_thrd.AddJob([&]() { LunchIrcutThread(); });
    }
  }

  MY_LOGW("Dev(%d) , [m_user_count] %d -", m_sensor_dev, m_user_count);

  return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IRCUTDrv::Uninit() {
  MY_LOGD("Dev(%d) , [m_user_count]%d [m_fd_driver]%d +", m_sensor_dev,
          m_user_count, m_fd_driver);

  if (m_user_count == 1) {
    if (m_fd_driver > 0)
      close(m_fd_driver);

    m_fd_driver = -1;
    m_ircut_status = 0;
    m_previous_ircut_status = 0;
    m_moving_timestamp = 0;
    m_previous_moving_timestamp = 0;
  }

  if (m_user_count > 0)
    m_user_count--;

  MY_LOGD("Dev(%d) , [m_user_count]%d [m_fd_driver]%d -", m_sensor_dev,
          m_user_count, m_fd_driver);

  return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IRCUTDrv::SetIrcutOnOff(int32_t OnOrOff) {
  if (m_fd_driver < 0) {
    if (m_ircut_id == 0) {  // no error log for dummy lens
      return 0;
    } else {
      MY_LOGD("Dev(%d) , invalid m_fd_driver = %d\n", m_sensor_dev,
              m_fd_driver);
      return 0;
    }
  }

  std::lock_guard<std::mutex> autoLock(ircut_lock);

  int32_t error;
  struct IrcutPara ircut_set;

  memset(&ircut_set, 0, sizeof(struct IrcutPara));
  ircut_set.on_off = OnOrOff;
  error = ioctl(m_fd_driver, VIDIOC_MTK_S_IRCUT_PARAM, &ircut_set);
  if (error < 0) {
    MY_LOGD("Dev(%d), V4L2_CID_IRCUT_ABSOLUTE, error %s\n", m_sensor_dev,
            strerror(errno));
    return 0;
  }

  m_previous_ircut_status = m_ircut_status;
  m_previous_moving_timestamp = m_moving_timestamp;
  m_ircut_status = OnOrOff;
  GETTIMESTAMP(m_moving_timestamp);

  MY_LOGD("Dev(%d), ircut status(%d) timestamp(%ld)\n", m_sensor_dev,
          m_ircut_status, m_moving_timestamp);

  return 1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IRCUTDrv::GetIrcutInformation(struct IrcutInformation* p_ircut_info) {
  if (m_fd_driver < 0) {
    if (m_ircut_id == 0) {  // no error log for dummy lens
      return 0;
    } else {
      MY_LOGD("Dev(%d) , invalid m_fd_driver = %d\n", m_sensor_dev,
              m_fd_driver);
      return 0;
    }
  }

  std::lock_guard<std::mutex> autoLock(ircut_lock);

  int32_t error;
  struct IrcutInfo ircut_get;
  struct Info current_info;

  memset(&ircut_get, 0, sizeof(struct IrcutInfo));
  memset(&current_info, 0, sizeof(struct Info));
  ircut_get.group_id = 0;
  ircut_get.p_info = &current_info;
  error = ioctl(m_fd_driver, VIDIOC_MTK_G_IRCUT_STATUS, &ircut_get);
  if (error < 0) {
    MY_LOGD("Dev(%d), VIDIOC_MTK_G_IRCUT_STATUS, error %s\n", m_sensor_dev,
            strerror(errno));

    return 0;
  }

  m_ircut_status = current_info.exc_status;

  GETTIMESTAMP(m_moving_timestamp);
  MY_LOGD("Dev(%d), ircut positon(%d) timestamp(%ld)\n", m_sensor_dev,
          m_ircut_status, m_moving_timestamp);

  if (p_ircut_info) {
    p_ircut_info->ircut_status = m_ircut_status;
    p_ircut_info->previous_ircut_status = m_previous_ircut_status;
    p_ircut_info->moving_timestamp = m_moving_timestamp;
    p_ircut_info->previous_moving_timestamp = m_previous_moving_timestamp;
  }

  MY_LOGD("Dev(%d), ircut status(%d) timestamp(%ld)\n", m_sensor_dev,
          m_ircut_status, m_moving_timestamp);

  return 1;
}

void IRCUTDrv::ResetIrcutInformation(void) {
  m_ircut_status = 0;
  m_previous_ircut_status = 0;
  m_moving_timestamp = 0;
  m_previous_moving_timestamp = 0;

  return;
}

// Ircut +++ impletment initial function
int32_t IRCUTDrv::LunchIrcutThread(void) {
  ResetIrcutInformation();

  if (m_user_count == 0) {
    if (m_fd_driver == -1) {
      m_fd_driver = GetV4l2SubDevice(m_ircut_drv_name);

      if (m_fd_driver < 0) {
        m_ircut_status = 0;
        m_previous_ircut_status = 0;
        m_moving_timestamp = 0;
        m_previous_moving_timestamp = 0;

        if (m_ircut_id == 0) {
          MY_LOGD("Dev(%d) , dummy lens", m_sensor_dev);
          return 0;
        } else {
          MY_LOGD("Dev(%d) , Lens error opening (%s)", m_sensor_dev,
                  strerror(errno));
          return 0;
        }
      }

      int32_t error;
      struct IrcutPara ircut_set;

      memset(&ircut_set, 0, sizeof(struct IrcutPara));
      ircut_set.on_off = 0;
      error = ioctl(m_fd_driver, VIDIOC_MTK_S_IRCUT_PARAM, &ircut_set);
      if (error < 0) {
        m_ircut_status = 0;
        m_previous_ircut_status = 0;
        m_moving_timestamp = 0;
        m_previous_moving_timestamp = 0;
        MY_LOGD("Dev(%d), V4L2_CID_FOCUS_ABSOLUTE, error %s\n", m_sensor_dev,
                strerror(errno));
      } else {
        m_previous_ircut_status = m_ircut_status;
        m_previous_moving_timestamp = m_moving_timestamp;
        m_ircut_status = 0;
        GETTIMESTAMP(m_moving_timestamp);
      }
    }
  }

  m_user_count++;

  MY_LOGW("Dev(%d) , [m_user_count] %d", m_sensor_dev, m_user_count);
  m_ircut_init_done = 1;
  m_ircut_thread_en = 1;

  return 0;
}

int32_t IRCUTDrv::IsIrcutSupported(int32_t sensor_id, int32_t module_id) {
  int32_t is_ircut_supported = GetIrcutDriverName(
      m_sensor_index, sensor_id, module_id, &m_ircut_id, m_ircut_drv_name);

  return is_ircut_supported;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int IRCUTDrv::GetV4l2MediaDevice(char* mdev_model_name) {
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

    MY_LOGD("mdev_name %s, mdev_info.model %s", mdev_name, mdev_info.model);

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
int IRCUTDrv::GetV4l2SubDevice(char* driver_name) {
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

  if (mdev_fd > 0) {
    close(mdev_fd);
    mdev_fd = -1;
  }

  return sdev_fd;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int IRCUTDrv::GetV4l2SubDevName(int major, int minor, char* subDevName) {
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
