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

#define LOG_TAG "FlashPlatformAdapter"

/* flash headers */
#include <platform/flash_platform_adapter.h>
#include <flash_utils.h>

#include <array>
#include <memory>

#define AFE_GAIN_BASE 1024.0
#define ISP_GAIN_BASE 4096.0
#define MAX_RGB_VALUE 255

/***********************************************************
 * AA statistic
 **********************************************************/
template <class T>
int convertAaSttToY(const void* buf,
                    int w,
                    int h,
                    T* y,
                    int gain,
                    int isSE) {
  aaa_stat_raw_data* aaaStatRawData =
    const_cast<aaa_stat_raw_data*>(reinterpret_cast
    <const aaa_stat_raw_data*>(buf));

  int shift = 4;
  if (aaaStatRawData->aao.avg_bitdepth == 10)
    shift = 2;
  else if (aaaStatRawData->aao.avg_bitdepth == 12)
    shift = 4;
  else if (aaaStatRawData->aao.avg_bitdepth == 14)
    shift = 6;
  else if (aaaStatRawData->aao.avg_bitdepth ==  16)
    shift = 8;

  int index = 0;
  for (int i = 0; i < h; i++)
    for (int j = 0; j < w; j++) {
        y[index] =
          (aaaStatRawData->aao.aao_y_le[index] * gain) >> shift;
        index++;
    }

  return 0;
}
template int convertAaSttToY<int16_t>(const void*,
                                    int,
                                    int,
                                    int16_t*,
                                    int,
                                    int);

template <class T>
int convertAaSttToYrgb(const void* buf,
                       int w,
                       int h,
                       T* y,
                       T* r,
                       T* g,
                       T* b,
                       int linearOutputEn,
                       int isSE) {
  aaa_stat_raw_data* aaaStatRawData =
    const_cast<aaa_stat_raw_data*>(reinterpret_cast
    <const aaa_stat_raw_data*>(buf));

  int shift = 4;
  if (aaaStatRawData->aao.avg_bitdepth == 10)
    shift = 2;
  else if (aaaStatRawData->aao.avg_bitdepth == 12)
    shift = 4;
  else if (aaaStatRawData->aao.avg_bitdepth == 14)
    shift = 6;
  else if (aaaStatRawData->aao.avg_bitdepth ==  16)
    shift = 8;

  int index = 0;
  for (int i = 0; i < h; i++)
    for (int j = 0; j < w; j++) {
        r[index] =
          aaaStatRawData->aao.r_avg_le[index] >> shift;
        g[index] =
          aaaStatRawData->aao.g_avg_le[index] >> shift;
        b[index] =
          aaaStatRawData->aao.b_avg_le[index] >> shift;
        y[index] =
          aaaStatRawData->aao.aao_y_le[index] >> shift;
        index++;
    }

  return 0;
}
template int convertAaSttToYrgb<int16_t>(const void*,
                                       int,
                                       int,
                                       int16_t*,
                                       int16_t*,
                                       int16_t*,
                                       int16_t*,
                                       int,
                                       int);
template int convertAaSttToYrgb<double>(const void*,
                                        int,
                                        int,
                                        double*,
                                        double*,
                                        double*,
                                        double*,
                                        int,
                                        int);

FlashPlatformAdapter::FlashPlatformAdapter(int sensorIdx)
    : mSensorIdx(sensorIdx) {
  /* set debug */
  // setDebug();
  m_FlashOnAAOBuffer = NULL;
  memset(&m_util_list, 0, sizeof(flash_util_ptr));
}

FlashPlatformAdapter::~FlashPlatformAdapter() {}

int FlashPlatformAdapter::init(flash_util_ptr utilPtr) {
  m_util_list = utilPtr;
  return 0;
}

int FlashPlatformAdapter::uninit() {
  return 0;
}

#define MY_INST INST_T<FlashPlatformAdapter>
static std::array<MY_INST, FLASH_SENSOR_IDX_MAX> gMultiton;

FlashPlatformAdapter* FlashPlatformAdapter::getInstance(int sensorIdx) {
  if (sensorIdx >= FLASH_SENSOR_IDX_MAX || sensorIdx < 0) {
    // logE("[%s] Unsupport sensor Index: %d -> %d\n", __FUNCTION__,
    //            sensorIdx, FLASH_SENSOR_IDX_MAX - 1);
    sensorIdx = FLASH_SENSOR_IDX_MAX - 1;
  }

  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<FlashPlatformAdapter>(sensorIdx);
  });

  return rSingleton.instance.get();
}

int FlashPlatformAdapter::getIspGainBase() {
  return ISP_GAIN_BASE;
}

int FlashPlatformAdapter::getAfeGainBase() {
  return AFE_GAIN_BASE;
}

void FlashPlatformAdapter::allocateFlashOnAAOBuffer() {
  if (m_FlashOnAAOBuffer == NULL) {
    m_FlashOnAAOBuffer =
      reinterpret_cast<aaa_stat_raw_data*>(malloc(sizeof(aaa_stat_raw_data)));
    if (m_FlashOnAAOBuffer == NULL) {
      logE("%s: m_FlashOnAAOBuffer malloc fail.",
           __func__);
    }
  }
}

void FlashPlatformAdapter::freeFlashOnAAOBuffer() {
  free(m_FlashOnAAOBuffer);
  m_FlashOnAAOBuffer = NULL;
}

void FlashPlatformAdapter::setFlashOnAAOBuffer(const void *buf) {
  memcpy(m_FlashOnAAOBuffer, buf, sizeof(aaa_stat_raw_data));
}

void* FlashPlatformAdapter::getFlashOnAAOBuffer() {
  return m_FlashOnAAOBuffer;
}

