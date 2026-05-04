/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "ggm_mgr"

#ifndef ENABLE_MY_LOG
    #define ENABLE_MY_LOG       (1)
#endif


#include <ggm_mgr/ggm_mgr.h>

// utils
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG
#include <Log_util.h>
#include <isphal/utils/InstanceTemplate.h>
#include <array>
#include <memory>
#include <utility>
#include <unordered_map>

#define ID_X(idx) (2 * idx)
#define ID_Y(idx) (2 * idx + 1)

#define MY_INST std::weak_ptr<GgmMgr>

typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
    std::size_t operator() (const myIns &ins) const {
        return ins.first ^ ins.second;
    }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultiton;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<GgmMgr>
GgmMgr::createInstance(uint32_t const sensor_idx,
                       uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<GgmMgr> rSingleton =
  gMultiton[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<GgmMgr>(sensor_idx);

    gMultiton[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %u, "
             "user id %lu, addr (%p)",
             sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<GgmMgr>
GgmMgr::getInstance(uint32_t const sensor_idx,
                    uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<GgmMgr> rSingleton =
    gMultiton[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%u, %lu)",
             sensor_idx, user_id);
    return nullptr;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::getTonemapCurve_Red(float* p_in_red) {
  std::lock_guard<std::mutex> lock(mLock);
  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_encBuf[i] = m_ggm[i].bits.TNC_TGGM_R_LUT;
  }
  GMA_to_array(m_encBuf, p_in_red);
  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::getTonemapCurve_Green(float* p_in_green) {
  std::lock_guard<std::mutex> lock(mLock);
  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_encBuf[i] = m_ggm[i].bits.TNC_TGGM_G_LUT;
  }
  GMA_to_array(m_encBuf, p_in_green);
  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::getTonemapCurve_Blue(float* p_in_blue) {
  std::lock_guard<std::mutex> lock(mLock);
  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_encBuf[i] = m_ggm[i].bits.TNC_TGGM_B_LUT;
  }
  GMA_to_array(m_encBuf, p_in_blue);
  return true;
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::setTonemapCurve_Red(float *p_in_red,
                                 int32_t curvePointNum) {
  std::lock_guard<std::mutex> lock(mLock);
  array_to_GMA(p_in_red, curvePointNum, m_encBuf);

  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_ggm[i].bits.TNC_TGGM_R_LUT = m_encBuf[i];
  }

  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::setTonemapCurve_Green(float *p_in_green,
                                   int32_t curvePointNum) {
  std::lock_guard<std::mutex> lock(mLock);
  array_to_GMA(p_in_green, curvePointNum, m_encBuf);

  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_ggm[i].bits.TNC_TGGM_G_LUT = m_encBuf[i];
  }

  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::setTonemapCurve_Blue(float *p_in_blue,
                                  int32_t curvePointNum) {
  std::lock_guard<std::mutex> lock(mLock);
  array_to_GMA(p_in_blue, curvePointNum, m_encBuf);

  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_ggm[i].bits.TNC_TGGM_B_LUT = m_encBuf[i];
  }

  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::GMA_to_array(int32_t* enc_buff,
                          float* request) {
  // #warning "Not a reentrant function, this should be a constant function!"
  int32_t wk1, wk2, wk3;
  int32_t j = 0, p = 0;
  int32_t xvalue[MAX_CURVE_POINT_NUM];

  for (int32_t i = 0; i < MAX_CURVE_POINT_NUM; i++) {
    request[ID_X(i)] = static_cast<float>(i) / 100.0f;
    xvalue[i] = (int32_t) (request[ID_X(i)]*4095 + 0.5);
  }

  // Decode GGM_TABLE_SIZE point
  for (j = 0; j < GGM_TABLE_SIZE; j++) {
    // Start 1-st zone.  1-st zone = 512 point
    if (j < 512) {
      //  Get begin point value of a sub-zone.
      wk1 = enc_buff[j / 8] & 0x03ff;
      wk3 = enc_buff[j / 8 + 1] & 0x03ff;
      wk2 = wk3 - wk1;

      m_gamma[p++] = wk1 + ((wk2 * (j % 8) + 4) >> 3);
    } else if (j < 1024) {  // Start 2-nd zone
      // Get begin point value of a sub-zone.
      wk1 = enc_buff[64 + (j - 512) / 8] & 0x03ff;
      wk3 = enc_buff[64 + (j - 512) / 8 + 1] & 0x03ff;
      wk2 = wk3 - wk1;

      m_gamma[p++] = wk1 + ((wk2 * ((j - 512) % 8) + 4) >> 3);
    } else if (j < 2048) {  // Start 3-rd zone
      //  Get begin point value of a sub-zone.
      wk1 = enc_buff[128 + (j - 1024) / 16] & 0x03ff;
      wk3 = enc_buff[128 + (j - 1024) / 16 + 1] & 0x03ff;
      wk2 = wk3 - wk1;

      m_gamma[p++] = wk1 + ((wk2 * ((j - 1024) % 16) + 8) >> 4);
    } else if (j < 4064) {  //  Start 4-th zone
      //  Get begin point value of a sub-zone.
      wk1 = enc_buff[192 + (j - 2048) / 32] & 0x03ff;
      wk3 = enc_buff[192 + (j - 2048) / 32 + 1] & 0x03ff;
      wk2 = wk3 - wk1;

      m_gamma[p++] = wk1 + ((wk2 * ((j - 2048) % 32) + 16) >> 5);
    } else if (j < GGM_TABLE_SIZE) {
      //  Get begin point value of a sub-zone.
      wk1 = enc_buff[192 + (j - 2048) / 32] & 0x03ff;
      wk3 = 1023;
      wk2 = wk3 - wk1;

      m_gamma[p++] = wk1 + ((wk2 * ((j - 2048) % 32) + 16) >> 5);
    }
  }

  for (int j = 0 ; j < MAX_CURVE_POINT_NUM ; j++)
    request[ID_Y(j)] = static_cast<float>(m_gamma[xvalue[j]]) / 1023;

  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::array_to_GMA(float* in_GMA,
                          int32_t numVal,
                          int32_t* enc_buff) {
  // #warning "Not a reentrant function, this should be a constant function!"
  int wk, wk1, wk2;
  double in_GMA_S[maxCurvePoints] = {0};
  int checkZone[maxCurvePoints] = {0};
  const int maxSlope[4] = {32, 16, 8, 2};
  bool nonSetEnd = 0;
  bool nonSetStart = 0;
  int32_t numPair = numVal / 2;

  // check for valid input
  for (int i = 0 ; i < numPair-1 ; i++) {
    if ((in_GMA[ID_X((i+1))] <= in_GMA[ID_X(i)]) ||
        (in_GMA[ID_Y((i+1))] < in_GMA[ID_Y(i)])) {
      HAL_LLSE0("ERROR: Non-monotonic inputs");
      return false;
    }
  }
  if (in_GMA[ID_X(0)] < 0 || in_GMA[ID_Y(0)] < 0 ||
      in_GMA[ID_X((numPair-1))] > 1 || in_GMA[ID_Y((numPair-1))] > 1) {
    HAL_LLSE0("ERROR: Non-valid range for inputs");
    return false;
  }

  for (int i = 0 ; i < numPair ; i++) {
    in_GMA[ID_X(i)] = in_GMA[ID_X(i)] * 4095;
    in_GMA[ID_Y(i)] = in_GMA[ID_Y(i)] * 4095;
    if (i == 0) {
      if (in_GMA[ID_X(0)] != 0)
        in_GMA_S[0] = in_GMA[ID_Y(0)] / in_GMA[ID_X(0)];
      else
        in_GMA_S[0] = 0;
    } else {
      in_GMA_S[i] = (in_GMA[ID_Y(i)] - in_GMA[ID_Y((i-1))]) /
                    (in_GMA[ID_X(i)] - in_GMA[ID_X((i-1))]);
    }

    if (in_GMA[ID_X(i)] < 512)
      checkZone[i] = 0;
    else if (in_GMA[ID_X(i)] < 1024)
      checkZone[i] = 1;
    else if (in_GMA[ID_X(i)] < 2048)
      checkZone[i] = 2;
    else
      checkZone[i] = 3;
  }
  // not set for end point: assume the end point to 1
  if (in_GMA[ID_X((numPair-1))] != 4095) {
    in_GMA_S[numPair] = (4095 - in_GMA[ID_Y((numPair-1))]) /
                          (4095 - in_GMA[ID_X((numPair-1))]);
    nonSetEnd = 1;
  }

  checkZone[numPair] = 3;

  if (in_GMA[ID_X(0)] != 0)
    nonSetStart = 1;

  // Check valid slope for gamma
  for (int i = 0 ; i < numPair ; i++) {
    if (in_GMA_S[i] >= maxSlope[checkZone[i]]) {
      HAL_LLSE0("ERROR: the slope is too large for gamma can encoded");
      return false;
    }
  }
  if (nonSetEnd && (in_GMA_S[numPair] >= maxSlope[checkZone[numPair]])) {
    HAL_LLSE0("ERROR: the slope is too large for gamma can encoded");
    return false;
  }

  // Linear mode
  for (int i = 0 ; i < GGM_TABLE_SIZE ; i++) {
    if (i <= in_GMA[ID_X(0)]) {
      if (in_GMA[ID_X(0)] != 0)
        m_gamma[i] = 0 + (i-0)*in_GMA_S[0];
      else
        m_gamma[i] = in_GMA[ID_Y(0)];
    } else {
      for (int j = 1 ; j < numPair ; j++) {
        if (i < in_GMA[ID_X(j)]) {
          m_gamma[i] = in_GMA[ID_Y((j-1))] +
                          (i-in_GMA[ID_X((j-1))])*in_GMA_S[j] + 0.5;
          break;
        }
        if (nonSetEnd)
          m_gamma[i] = in_GMA[ID_Y(j)] +
                          (i-in_GMA[ID_X(j)])*in_GMA_S[j+1] + 0.5;
        else
          m_gamma[i] = in_GMA[ID_Y((numPair-1))];
      }
    }
    m_gamma[i] = (m_gamma[i] / 4.0029) + 0.5;
  }

  // Gamma encode
  int idx = 0;
  int ofst = 0;
  int ofst_12b = 0;
  for (int i = 0; i < ENC_BUF_SIZE; i++) {
    // [sampling zone]
    bool zone_1 = (i >= 0) && (i < 64);
    bool zone_2 = (i >= 64) && (i < 128);
    bool zone_3 = (i >= 128) && (i < 192);
    bool zone_4 = (i >= 192) && (i < 256);

    if (zone_1) {
      ofst = 0;
      idx = (i - ofst) << 3;  // step = 8
      ofst_12b = 0;
    } else if (zone_2) {
      ofst = 64;
      idx = (i - ofst) << 3;  // step = 8
      ofst_12b = 512;
    } else if (zone_3) {
      ofst = 128;
      idx = (i - ofst) << 4;  // step = 16
      ofst_12b = 1024;
    } else if (zone_4) {
      ofst = 192;
      idx = (i - ofst) << 5;  // step = 32
      ofst_12b = 2048;
    }
    enc_buff[i] = m_gamma[(ofst_12b + idx)];
  }
  HAL_LLSD0("out_GGM_END_VAR: %d", m_gamma[4095]);
  return true;
}
};  // namespace NSIspTuning
