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
#define LOG_TAG "PDADrv"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <linux/media.h>
#include <linux/v4l2-subdev.h>
#include <sys/ioctl.h>

#include <semaphore.h>

// multiton
#include <array>
#include <memory>
#include <mutex>

#include <thread>

#include "mtkcam-interfaces/utils/std/ULog.h" /* Log */

#include "pda/isp70/pda_drv_us.h"

/////////////////////// for test //////////////////////
// #define PDA_UTTEST
///////////////////////////////////////////////////////

/******************************************************************************
 *
 ******************************************************************************/
#ifdef PDA_UTTEST
#define MY_LOGD(fmt, arg...) printf("[%s] " fmt, __FUNCTION__, ##arg)
#else
CAM_ULOG_DECLARE_MODULE_ID(MOD_PDAF_BASIC)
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
#endif

#define PDA_ENQUE_WAITIRQ      _IOWR('P', 1, PDA_Data_t_v2)
#define PDA_ENQUE_WAITIRQ_INIT      _IOWR('P', 1, PDA_Data_t)
#define PDA_GET_KERNEL_VERSION      _IOWR('P', 2, PDA_Init_Data)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define PDA_USER_IDX_MAX 8
#define MY_INST_PDA INST_T<PDADrv>
static std::array<MY_INST_PDA, PDA_USER_IDX_MAX> g_Multiton;

PDADrv* PDADrv::GetInstance(int m_UserID) {
  if (m_UserID >= PDA_USER_IDX_MAX || m_UserID < 0) {
    MY_LOGD("Unsupport user ID\n");
    return nullptr;
  }

  MY_INST_PDA& rSingleton = g_Multiton[m_UserID];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<PDADrv>(m_UserID);
  });

  return rSingleton.instance.get();
}

static int g_pda_driver = -1;
static int g_user_count = 0;
static std::mutex& g_lock = *new std::mutex();

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
PDADrv::PDADrv(int const user_index) {
  m_UserID = user_index;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool PDADrv::Init() {
  std::lock_guard<std::mutex> autoLock(g_lock);

  // only first user can open driver
  if (g_user_count == 0) {
    if (g_pda_driver == -1) {
      g_pda_driver = open("/dev/camera-pda", O_RDWR);

      if (g_pda_driver < 0) {
        MY_LOGD("PDA open fail (%s)\n", strerror(errno));
        return false;
      }
    }
  }

  g_user_count++;

  MY_LOGD("[g_user_count] %d\n", g_user_count);

  return true;
}

bool PDADrv::Init(PDA_Init_Data &pdainitdata) {
  std::lock_guard<std::mutex> autoLock(g_lock);

  int nErr = 0;

  // only first user can open driver
  if (g_user_count == 0) {
    if (g_pda_driver == -1) {
      g_pda_driver = open("/dev/camera-pda", O_RDWR);

      if (g_pda_driver < 0) {
        MY_LOGD("PDA open fail (%s)\n", strerror(errno));
        return false;
      }
    }
  }

  g_user_count++;

  MY_LOGD("[g_user_count] %d\n", g_user_count);

  // get kernel version
  nErr = ioctl(g_pda_driver, PDA_GET_KERNEL_VERSION, &pdainitdata);
  if (nErr < 0) {
    MY_LOGD("PDA_GET_KERNEL_VERSION (%s)\n", strerror(errno));
  } else {
    MY_LOGD("kernel version: %d\n", pdainitdata.Kversion);
  }

  return true;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void PDADrv::Uninit() {
  std::lock_guard<std::mutex> autoLock(g_lock);

  MY_LOGD("[g_user_count]%d [pda_driver]%d +\n", g_user_count, g_pda_driver);

  if (g_user_count == 1) {
    if (g_pda_driver > 0) {
      close(g_pda_driver);
    }
    g_pda_driver = -1;
  }

  if (g_user_count > 0)
    g_user_count--;

  MY_LOGD("[g_user_count]%d [pda_driver]%d -\n", g_user_count, g_pda_driver);

  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int PDADrv::EnqueAndWait(PDA_Data_t &pdadata) {
  std::lock_guard<std::mutex> autoLock(g_lock);

  int nErr = 0;
  int nStatus = 0;

  pdadata.Timeout = 1000;

  nErr = ioctl(g_pda_driver, PDA_ENQUE_WAITIRQ_INIT, &pdadata);
  if (nErr < 0) {
    MY_LOGD("PDA_ENQUE_WAITIRQ (%s)\n", strerror(errno));
    return -25;
  }

  if (pdadata.Status <= 0) {
      if (pdadata.Status == 0) {
        MY_LOGD("PDA no work\n");
      } else if (pdadata.Status == -1) {
        MY_LOGD("PDA HW error\n");
      } else if (pdadata.Status == -2) {
        MY_LOGD("PDA Timeout error\n");
      } else if (pdadata.Status == -3) {
        MY_LOGD("Interrupted by a signal error\n");
      } else if (pdadata.Status == -24) {
        MY_LOGD("Calculate ROI data fail\n");
      } else if (pdadata.Status == -26) {
        MY_LOGD("Get input buffer iova from dma-buf fail\n");
      } else if (pdadata.Status == -27) {
        MY_LOGD("Get output buffer iova from dma-buf fail\n");
      }
      return pdadata.Status;
  }

  return pdadata.Status;
}

int PDADrv::EnqueAndWait(PDA_Data_t_v2 &pdadata) {
  std::lock_guard<std::mutex> autoLock(g_lock);

  int nErr = 0;
  int nStatus = 0;

  pdadata.Timeout = 1000;

  nErr = ioctl(g_pda_driver, PDA_ENQUE_WAITIRQ, &pdadata);
  if (nErr < 0) {
    MY_LOGD("PDA_ENQUE_WAITIRQ (%s)\n", strerror(errno));
    return -25;
  }

  if (pdadata.Status <= 0) {
      if (pdadata.Status == 0) {
        MY_LOGD("PDA no work\n");
      } else if (pdadata.Status == -1) {
        MY_LOGD("PDA HW error\n");
      } else if (pdadata.Status == -2) {
        MY_LOGD("PDA Timeout error\n");
      } else if (pdadata.Status == -3) {
        MY_LOGD("Interrupted by a signal error\n");
      } else if (pdadata.Status == -24) {
        MY_LOGD("Calculate ROI data fail\n");
      } else if (pdadata.Status == -26) {
        MY_LOGD("Get input buffer iova from dma-buf fail\n");
      } else if (pdadata.Status == -27) {
        MY_LOGD("Get output buffer iova from dma-buf fail\n");
      }
      return pdadata.Status;
  }

  return pdadata.Status;
}
