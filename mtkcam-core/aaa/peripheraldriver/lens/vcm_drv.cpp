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
#define LOG_TAG "LensDrv"

#include <vcm_drv.h>
#include <camera_custom_lens.h> /* custom */

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <linux/media.h>
#include <linux/v4l2-subdev.h>
#include <sys/ioctl.h>

// Properties
#include <mtkcam-interfaces/utils/debug/Properties.h>

// multiton
#include <array>
#include <memory>
#include <mutex>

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

#if (VCM_EASY_PORTING)
struct mtk_lens_info {
  struct VcmDriverConfig *p_vcm_info;
};
#endif

#define VIDIOC_MTK_S_LENS_INFO \
  _IOWR('V', BASE_VIDIOC_PRIVATE + 3, struct mtk_lens_info)

#define MEDIA_DEVPATH_MAXSIZE 32
#define MEDIA_DEVPATH_MAXCNT 32
#define SUB_DEVPATH_MAXCNT 32
#define MEDIA_DRVNAME "mtk_camera_af"

#define ENABLE_INIT_THREAD 1
#define VCM_IOC_POWER_ON         _IO('V', BASE_VIDIOC_PRIVATE + 3)
#define VCM_IOC_POWER_OFF        _IO('V', BASE_VIDIOC_PRIVATE + 4)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define VCM_SENSOR_IDX_MAX 8
#define MY_INST_VCM INST_T<VCMDrv>
static std::array<MY_INST_VCM, VCM_SENSOR_IDX_MAX> g_Multiton;

VCMDrv* VCMDrv::GetInstance(int32_t sensor_index) {
  if (sensor_index >= VCM_SENSOR_IDX_MAX || sensor_index < 0) {
    MY_LOGE("Unsupport sensor Index: %d\n", sensor_index);
    return nullptr;
  }

  MY_INST_VCM& rSingleton = g_Multiton[sensor_index];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<VCMDrv>(sensor_index);
  });

  return rSingleton.instance.get();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
VCMDrv::VCMDrv(int32_t sensor_index)
    : m_init_pos_sem() {
  m_sensor_dev = sensor_index;
  m_sensor_index = sensor_index;

  m_user_count = 0;
  m_fd_driver = -1;

  m_vcm_id = 0;
  memset(m_vcm_drv_name, 0, sizeof(uint8_t) * 32);

  m_focus_position = 0;
  m_previous_focus_position = 0;
  m_moving_timestamp = 0;
  m_previous_moving_timestamp = 0;

  m_time1 = 0;
  m_time2 = 0;
  m_auto_test_enable = 0;
  m_position_timestamp = 0;

  m_last_end_position = 0;
  m_init_pos = 0;

  m_set_init_pos = 0;
  m_init_done = 0;
  m_uninit_break = 0;

  memset(&m_vcmconfigs, 0, sizeof(struct VcmDriverConfig));
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void* VCMDrv::InitDrv() {
#if (VCM_EASY_PORTING)
  struct mtk_lens_info lens_info;
#endif
  int32_t init_flag = 1;

  MY_LOGD("Dev(%d), [VCM Driver] %s +", m_sensor_dev, m_vcm_drv_name);

  m_fd_driver = GetV4l2SubDevice(m_vcm_drv_name);

  if (m_fd_driver < 0) {
    m_focus_position = 0;
    m_previous_focus_position = 0;
    m_moving_timestamp = 0;
    m_previous_moving_timestamp = 0;

    if (m_vcm_id == 0) {
      MY_LOGD("Dev(%d) , dummy lens", m_sensor_dev);
      return 0;
    } else {
      MY_LOGD("Dev(%d) , Lens error opening (%s)", m_sensor_dev,
              strerror(errno));
      return 0;
    }
  }

#if (VCM_EASY_PORTING)
  if (isCommonDriver(m_vcm_drv_name)) {
    // Pass config data to kernel
    lens_info.p_vcm_info = &m_vcmconfigs;

    if (ioctl(m_fd_driver, VIDIOC_MTK_S_LENS_INFO, &lens_info) < 0) {
      MY_LOGD("Dev(%d), VIDIOC_MTK_S_LENS_INFO, error %s\n", m_sensor_dev,
                strerror(errno));
    }
  }
#endif

  m_init_done = 1;

  MY_LOGD("Dev(%d) -", m_sensor_dev);

  MY_LOGD("Dev(%d) wait Init Pos +", m_sensor_dev);

  while (1) {
    ::sem_wait(&m_init_pos_sem);
    int32_t exit_loop = (m_uninit_break == 1) ? 1 : 0;

    if (exit_loop) {
      m_set_init_pos = 0;
      m_uninit_break = 0;
      break;
    }

    MY_LOGD("Dev(%d) init pos loop, m_init_pos(%d)", m_sensor_dev, m_init_pos);

    if (m_init_pos > 0) {
      struct v4l2_control control;
      int32_t error;
      int32_t position = m_init_pos;

      MY_LOGD("Dev(%d) Pos(%d) +", m_sensor_dev, position);

      if (init_flag == 1 && position == m_last_end_position) {
        init_flag = 0;
        memset(&control, 0, sizeof(control));
        control.id = V4L2_CID_FOCUS_ABSOLUTE;
        if (position == 0)
          control.value = position+1;
        else
          control.value = position-1;
        error = ioctl(m_fd_driver, VIDIOC_S_CTRL, &control);
      }

      memset(&control, 0, sizeof(control));
      control.id = V4L2_CID_FOCUS_ABSOLUTE;
      control.value = position;

      error = ioctl(m_fd_driver, VIDIOC_S_CTRL, &control);

      m_previous_focus_position = m_focus_position;
      m_previous_moving_timestamp = m_moving_timestamp;
      m_focus_position = position;
      GETTIMESTAMP(m_moving_timestamp);

      MY_LOGD("Dev(%d), focus position(%d) timestamp(%lld)\n", m_sensor_dev,
              m_focus_position, m_moving_timestamp);

      if (error < 0) {
        MY_LOGD("Dev(%d), V4L2_CID_FOCUS_ABSOLUTE, error %s\n", m_sensor_dev,
                strerror(errno));
      }

      MY_LOGD("Dev(%d) -", m_sensor_dev);
    }
    m_set_init_pos = 0;
  }
  MY_LOGD("Dev(%d) Init Pos -", m_sensor_dev);

  return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t VCMDrv::Init(int32_t sensor_id, int32_t module_id) {
#if (VCM_EASY_PORTING)
  int is_vcm_supported = GetVcmDriverName(m_sensor_index, sensor_id, module_id,
                          &m_vcm_id, m_vcm_drv_name, &m_vcmconfigs);
#else
  int is_vcm_supported = GetVcmDriverName(m_sensor_index, sensor_id, module_id,
                          &m_vcm_id, m_vcm_drv_name);
#endif

  MY_LOGD("Dev(%d), [VCM Driver] %s [user_count] %d [is_vcm_supported] %d +",
          m_sensor_dev, m_vcm_drv_name, m_user_count, is_vcm_supported);
  MY_LOGD("Dev(%d), [sensor id] 0x%x [module id] 0x%x [vcm id] 0x%x",
          m_sensor_dev, sensor_id, module_id, m_vcm_id);

  if (is_vcm_supported == 0) {
    MY_LOGD("Dev(%d), the current module isn't support VCM", m_sensor_dev);
    return 0;
  }

  m_set_init_pos = 0;
  m_init_done = 0;
  m_init_pos = 0;
  m_uninit_break = 0;
  if (m_user_count == 0) {
    if (m_fd_driver == -1) {
#if ENABLE_INIT_THREAD
      if (sem_init(&m_init_pos_sem, 0, 0) != 0) {
        MY_LOGD("Dev(%d) , Semaphore initialization failed", m_sensor_dev);
        return 0;
      }
      m_thread = std::thread(&VCMDrv::InitDrv, this);
#else
      m_fd_driver = GetV4l2SubDevice(m_vcm_drv_name);

      if (m_fd_driver < 0) {
        m_focus_position = 0;
        m_previous_focus_position = 0;
        m_moving_timestamp = 0;
        m_previous_moving_timestamp = 0;

        if (m_vcm_id == 0) {
          MY_LOGD("Dev(%d) , dummy lens", m_sensor_dev);
          return 0;
        } else {
          MY_LOGD("Dev(%d) , Lens error opening (%s)", m_sensor_dev,
                  strerror(errno));
          return 0;
        }
      }

      struct v4l2_control control;
      int32_t error;
      memset(&control, 0, sizeof(struct v4l2_control));
      control.id = V4L2_CID_FOCUS_ABSOLUTE;
      control.value = 200;
      error = ioctl(m_fd_driver, VIDIOC_S_CTRL, &control);

      if (error < 0) {
        m_focus_position = 0;
        m_previous_focus_position = 0;
        m_moving_timestamp = 0;
        m_previous_moving_timestamp = 0;
        MY_LOGD("Dev(%d), V4L2_CID_FOCUS_ABSOLUTE, error %s\n", m_sensor_dev,
                strerror(errno));
      } else {
        m_previous_focus_position = m_focus_position;
        m_previous_moving_timestamp = m_moving_timestamp;
        m_focus_position = 200;
        GETTIMESTAMP(m_moving_timestamp);
      }
#endif
    }
  }

  m_auto_test_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.autotesttool.enable", 0);
  m_position_timestamp = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.af_mgr.enable", 0);

  m_user_count++;

  MY_LOGW("Dev(%d) , [m_user_count] %d -", m_sensor_dev, m_user_count);

  return 1;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t VCMDrv::Uninit() {
  MY_LOGD("Dev(%d) , [m_user_count]%d [fdMCU_main]%d +", m_sensor_dev,
          m_user_count, m_fd_driver);

  m_uninit_break = 1;
  if (m_user_count == 1) {
#if ENABLE_INIT_THREAD
    while (1) {
      int ret = ::sem_post(&m_init_pos_sem);
      // avoid af timeout, need to do it several times
      if (ret == 0) {
        break;
      }
      MY_LOGD("[%s] sem_post fail", __FUNCTION__);
    }

    if (m_thread.joinable())
      m_thread.join();

    sem_destroy(&m_init_pos_sem);

#endif
    if (m_fd_driver > 0) {
      MY_LOGD("Dev(%d) , close driver +", m_sensor_dev);
      close(m_fd_driver);
      MY_LOGD("Dev(%d) , close driver -", m_sensor_dev);
      m_fd_driver = -1;
    }

    m_last_end_position = m_focus_position;

    m_focus_position = 0;
    m_previous_focus_position = 0;
    m_moving_timestamp = 0;
    m_previous_moving_timestamp = 0;
  }

  if (m_user_count > 0)
    m_user_count--;

  MY_LOGD("Dev(%d) , [m_user_count]%d [fdMCU_main]%d -", m_sensor_dev,
          m_user_count, m_fd_driver);

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t VCMDrv::SetInitFocusPos(int32_t position) {
  MY_LOGD("Dev(%d) Pos(%d) +", m_sensor_dev, position);
  m_init_pos = position;
  m_set_init_pos = 1;
  while (1) {
    int ret = ::sem_post(&m_init_pos_sem);
    if (ret == 0) {
      break;
    }
    MY_LOGD("[%s] sem_post fail", __FUNCTION__);
  }


#if 0
  std::thread([=]() {
    struct v4l2_control control;
    int32_t error;

    MY_LOGD("Dev(%d) Pos(%d) +", m_sensor_dev, position);

    if (m_fd_driver < 0) {
      if (m_vcm_id == 0) {  // no error log for dummy lens
        return;
      } else {
        MY_LOGD("Dev(%d) , invalid m_fd_driver = %d\n", m_sensor_dev,
                m_fd_driver);
        return;
      }
    }

    if (position == m_last_end_position) {
      memset(&control, 0, sizeof(control));
      control.id = V4L2_CID_FOCUS_ABSOLUTE;
      if (position == 0)
        control.value = position+1;
      else
        control.value = position-1;
      error = ioctl(m_fd_driver, VIDIOC_S_CTRL, &control);
    }

    memset(&control, 0, sizeof(control));
    control.id = V4L2_CID_FOCUS_ABSOLUTE;
    control.value = position;

    error = ioctl(m_fd_driver, VIDIOC_S_CTRL, &control);

    m_previous_focus_position = m_focus_position;
    m_previous_moving_timestamp = m_moving_timestamp;
    m_focus_position = position;
    GETTIMESTAMP(m_moving_timestamp);

    MY_LOGD("Dev(%d), focus position(%d) timestamp(%lld)\n", m_sensor_dev,
            m_focus_position, m_moving_timestamp);

    if (error < 0) {
      MY_LOGD("Dev(%d), V4L2_CID_FOCUS_ABSOLUTE, error %s\n", m_sensor_dev,
              strerror(errno));
      return;
    }

    MY_LOGD("Dev(%d) -", m_sensor_dev);
  }).detach();
#endif

  MY_LOGD("Dev(%d) -", m_sensor_dev);
  return 1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t VCMDrv::SetFocusPosition(int32_t position) {
  struct v4l2_control control;
  int32_t error;

  if (m_fd_driver < 0) {
    if (m_vcm_id == 0) {  // no error log for dummy lens
      return 0;
    } else {
      MY_LOGD("Dev(%d) , invalid m_fd_driver = %d\n", m_sensor_dev,
              m_fd_driver);
      return 0;
    }
  }

  if ((m_set_init_pos == 1) || (m_init_done == 0)) {
    MY_LOGD("Dev(%d) , init vcm driver not ready, set_init/init_done(%d/%d)\n",
            m_sensor_dev, m_set_init_pos, m_init_done);
    return 0;
  }

  if (m_focus_position == position)
    return 0;

  memset(&control, 0, sizeof(control));
  control.id = V4L2_CID_FOCUS_ABSOLUTE;
  control.value = position;

  if (m_auto_test_enable) {
    GETTIMESTAMP(m_time1);
    error = ioctl(m_fd_driver, VIDIOC_S_CTRL, &control);
    GETTIMESTAMP(m_time2);
    MY_LOGD("[CAT][AF] control_lens_time:%lld\n", (m_time2 - m_time1));
  } else {
    error = ioctl(m_fd_driver, VIDIOC_S_CTRL, &control);
  }

  m_previous_focus_position = m_focus_position;
  m_previous_moving_timestamp = m_moving_timestamp;
  m_focus_position = position;
  GETTIMESTAMP(m_moving_timestamp);

  MY_LOGD("Dev(%d), focus position(%d) timestamp(%lld)\n", m_sensor_dev,
          m_focus_position, m_moving_timestamp);

  if (error < 0) {
    MY_LOGD("Dev(%d), V4L2_CID_FOCUS_ABSOLUTE, error %s\n", m_sensor_dev,
            strerror(errno));
    return 0;
  }

  return 1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t VCMDrv::GetFocusInformation(struct VcmFocusInformation* p_focus_info) {
  if (m_fd_driver < 0) {
    if (m_vcm_id == 0) {  // no error log for dummy lens
      return 0;
    } else {
      MY_LOGD("Dev(%d) , invalid m_fd_driver = %d\n", m_sensor_dev,
              m_fd_driver);
      return 0;
    }
  }

  if (p_focus_info) {
    p_focus_info->focus_position = m_focus_position;
    p_focus_info->previous_focus_position = m_previous_focus_position;
    p_focus_info->moving_timestamp = m_moving_timestamp;
    p_focus_info->previous_moving_timestamp = m_previous_moving_timestamp;
  }

  if (m_position_timestamp) {
    MY_LOGD("Dev(%d), focus position(%d) timestamp(%lld)\n", m_sensor_dev,
            m_focus_position, m_moving_timestamp);
  }

  return 1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t VCMDrv::GetDriverCapability(struct VcmDriverCapability* p_drv_cap) {
  if (m_fd_driver < 0) {
    if (m_vcm_id == 0) {  // no error log for dummy lens
      return 0;
    } else {
      MY_LOGD("Dev(%d) , invalid m_fd_driver = %d\n", m_sensor_dev,
              m_fd_driver);
      return 0;
    }
  }

  if (p_drv_cap) {
#if (VCM_EASY_PORTING)
    p_drv_cap->vcm_bit_depth = m_vcmconfigs.vcm_bits;
    p_drv_cap->vcm_settling_time = 0;
    p_drv_cap->af_calib_code_bits = m_vcmconfigs.af_calib_bits;
#else
    p_drv_cap->vcm_bit_depth = 10;
    p_drv_cap->vcm_settling_time = 0;
    p_drv_cap->af_calib_code_bits = 10;
#endif
  }

  return 1;
}

int32_t VCMDrv::IsVcmSupported(int32_t sensor_id, int32_t module_id) {
#if (VCM_EASY_PORTING)
  int32_t is_vcm_supported = GetVcmDriverName(
      m_sensor_index, sensor_id, module_id, &m_vcm_id, m_vcm_drv_name,
      &m_vcmconfigs);
#else
  int32_t is_vcm_supported = GetVcmDriverName(
      m_sensor_index, sensor_id, module_id, &m_vcm_id, m_vcm_drv_name);
#endif

  return is_vcm_supported;
}

int32_t VCMDrv::NotifyStreamOn(void) {
  if (m_fd_driver < 0) {
    if (m_vcm_id == 0) {  // no error log for dummy lens
      return 0;
    } else {
      MY_LOGD("Dev(%d) , invalid m_fd_driver = %d\n", m_sensor_dev,
              m_fd_driver);
      return 0;
    }
  }

  MY_LOGD("Dev(%d), vcm power on\n", m_sensor_dev);

  if (ioctl(m_fd_driver, VCM_IOC_POWER_ON) < 0) {
    MY_LOGD("Dev(%d), standby mode vcm power on fail\n", m_sensor_dev);
    return 0;
  }

  return 1;
}

int32_t VCMDrv::NotifyStreamOff(void) {
  if (m_fd_driver < 0) {
    if (m_vcm_id == 0) {  // no error log for dummy lens
      return 0;
    } else {
      MY_LOGD("Dev(%d) , invalid m_fd_driver = %d\n", m_sensor_dev,
              m_fd_driver);
      return 0;
    }
  }

  MY_LOGD("Dev(%d), vcm power off\n", m_sensor_dev);

  if (ioctl(m_fd_driver, VCM_IOC_POWER_OFF) < 0) {
    MY_LOGD("Dev(%d), standby mode vcm power off fail\n", m_sensor_dev);
    return 0;
  }

  return 1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int VCMDrv::GetV4l2MediaDevice(char* mdev_model_name) {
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
int VCMDrv::GetV4l2SubDevice(char* driver_name) {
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

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int VCMDrv::GetV4l2SubDevName(int major, int minor, char* subDevName) {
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

  MY_LOGD("readlink:%s\n", subDevName);

  return 1;
}
