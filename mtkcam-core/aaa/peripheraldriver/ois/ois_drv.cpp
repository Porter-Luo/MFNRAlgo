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
#define LOG_TAG "OisDrv"

#include <camera_custom_lens.h>
#include <ois_drv.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <linux/media.h>
#include <linux/v4l2-subdev.h>
#include <sys/ioctl.h>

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

/* Log */
// #define MTKAAA_LOGD(...)
// #define MTKAAA_LOGW(...)

struct mtk_ois_pos_info {
  struct OisInfo* p_ois_info;
};

#define VIDIOC_MTK_S_OIS_MODE _IOW('V', BASE_VIDIOC_PRIVATE + 2, int32_t)
#define VIDIOC_MTK_G_OIS_POS_INFO \
  _IOWR('V', BASE_VIDIOC_PRIVATE + 3, struct mtk_ois_pos_info)

#define MEDIA_DEVPATH_MAXSIZE 32
#define MEDIA_DEVPATH_MAXCNT 32
#define SUB_DEVPATH_MAXCNT 32
#define MEDIA_DRVNAME "mtk_camera_af"

#define ENABLE_INIT_THREAD 1
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define OIS_SENSOR_IDX_MAX 8
#define MY_INST_OIS INST_T<OISDrv>
static std::array<MY_INST_OIS, OIS_SENSOR_IDX_MAX> g_Multiton;

OISDrv* OISDrv::GetInstance(int32_t sensor_index) {
  if (sensor_index >= OIS_SENSOR_IDX_MAX || sensor_index < 0) {
    MY_LOGE("Unsupport sensor Index: %d\n", sensor_index);
    return nullptr;
  }

  MY_INST_OIS& rSingleton = g_Multiton[sensor_index];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<OISDrv>(sensor_index);
  });

  return rSingleton.instance.get();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
OISDrv::OISDrv(int32_t sensor_index) {
  m_sensor_dev = sensor_index;
  m_sensor_index = sensor_index;

  m_user_count = 0;
  m_fd_driver = -1;

  m_is_ois_support = 0;
  m_ois_onoff = 0;

  memset(m_ois_drv_name, 0, sizeof(uint8_t) * 32);

  memset(&m_ois_params, 0, sizeof(struct OisParams));
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void* OISDrv::InitDrv() {
  MY_LOGD("Dev(%d), [OIS Driver] %s +", m_sensor_dev, m_ois_drv_name);

  m_fd_driver = GetV4l2SubDevice(m_ois_drv_name);

  if (m_fd_driver < 0) {
    MY_LOGD("Dev(%d) , OIS error opening (%s)", m_sensor_dev, strerror(errno));
    return 0;
  }

  EnableOis(1);

  MY_LOGD("Dev(%d) -", m_sensor_dev);

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OISDrv::Init(int32_t sensor_id, int32_t module_id) {
  int32_t ois_id = 0;
  m_is_ois_support = GetOisDriverName(m_sensor_index, sensor_id, module_id,
                                      &ois_id, m_ois_drv_name);

  MY_LOGD("Dev(%d), [OIS Driver] %s [user_count] %d [is_ois_support] %d +",
          m_sensor_dev, m_ois_drv_name, m_user_count, m_is_ois_support);
  MY_LOGD("Dev(%d), [sensor id] 0x%x [module id] 0x%x", m_sensor_dev, sensor_id,
          module_id);

  if (m_is_ois_support == 0) {
    MY_LOGD("Dev(%d), the current module isn't support OIS", m_sensor_dev);
    return 0;
  }

  if (m_user_count == 0) {
    if (m_fd_driver == -1) {
#if ENABLE_INIT_THREAD
      m_thread = std::thread(&OISDrv::InitDrv, this);
#else
      m_fd_driver = GetV4l2SubDevice(m_ois_drv_name);

      if (m_fd_driver < 0) {
        MY_LOGD("Dev(%d) , OIS error opening (%s)", m_sensor_dev,
                strerror(errno));
        return 0;
      }
#endif
    }
  }

  m_user_count++;

  MY_LOGW("Dev(%d) , [m_user_count] %d -", m_sensor_dev, m_user_count);

  return 1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OISDrv::Uninit() {
  MY_LOGD("Dev(%d) , [m_user_count]%d [fd_driver]%d +", m_sensor_dev,
          m_user_count, m_fd_driver);

  if (m_user_count == 1) {
#if ENABLE_INIT_THREAD
    if (m_thread.joinable())
      m_thread.join();
#endif
    if (m_fd_driver > 0) {
      EnableOis(0);
      close(m_fd_driver);
      m_fd_driver = -1;
    }
    m_is_ois_support = 0;
  }

  if (m_user_count > 0)
    m_user_count--;

  MY_LOGD("Dev(%d) , [m_user_count]%d [fd_driver]%d -", m_sensor_dev,
          m_user_count, m_fd_driver);

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OISDrv::SetOisCfgData(struct OisCfgData* p_ois_cfg_data) {
  int32_t ret = 0;

  if (m_is_ois_support == 0)
    return ret;

  if (p_ois_cfg_data) {
    MY_LOGD("Dev(%d) , SensorMode(%d)", m_sensor_dev,
            p_ois_cfg_data->sensor_mode);
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OISDrv::EnableOis(int32_t set_onoff) {
  int32_t ret = 0;

  if (m_is_ois_support == 0)
    return ret;

  if (m_fd_driver > 0) {
    if (m_ois_onoff != set_onoff) {
      int err = ioctl(m_fd_driver, VIDIOC_MTK_S_OIS_MODE, &set_onoff);

      if (err < 0) {
        MY_LOGD("Dev(%d) , EnableOis Fail", m_sensor_dev);
      } else {
        ret = 1;
      }

      m_ois_onoff = set_onoff;
    }
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OISDrv::GetOisInfo(struct OisInfo* p_ois_info) {
  int32_t ret = 0;

  if (p_ois_info) {
    memset(p_ois_info, 0, sizeof(struct OisInfo));

    if (m_is_ois_support == 0)
      return ret;

    if (m_fd_driver > 0) {
      struct mtk_ois_pos_info ois_pos_info;

      ois_pos_info.p_ois_info = p_ois_info;

      int err = ioctl(m_fd_driver, VIDIOC_MTK_G_OIS_POS_INFO, &ois_pos_info);

      ret = (err < 0) ? 0 : 1;

      MY_LOGD("Dev(%d), samples(%d), shift(%d, %d), timestamp(%lld)",
              m_sensor_dev, p_ois_info->samples, p_ois_info->x_shifts[0],
              p_ois_info->y_shifts[0], p_ois_info->timestamps[0]);
    }
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OISDrv::SetOisParams(struct OisParams* p_ois_params) {
  int32_t ret = 0;

  if (m_is_ois_support == 0)
    return ret;

  if (m_fd_driver > 0) {
    if (p_ois_params) {
      memcpy(&m_ois_params, p_ois_params, sizeof(struct OisParams));
    }
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t OISDrv::NotifyStream(int32_t notify_onoff) {
  int32_t ret = 0;

  if (m_is_ois_support == 0)
    return ret;

  if (notify_onoff) {
    MY_LOGD("Dev(%d), StreamOn", m_sensor_dev);
  } else {
    MY_LOGD("Dev(%d), StreamOff", m_sensor_dev);
  }
  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int OISDrv::GetV4l2MediaDevice(char* mdev_model_name) {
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
int OISDrv::GetV4l2SubDevice(char* driver_name) {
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
int OISDrv::GetV4l2SubDevName(int major, int minor, char* subDevName) {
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
