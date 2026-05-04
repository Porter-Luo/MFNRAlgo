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
#include <isphal/utils/InstanceTemplate.h>
#include <array>
#include <memory>
#include <utility>
#include <unordered_map>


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
                       uint32_t const eSensorDev,
                       uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  if (sensor_idx >= SENSOR_IDX_MAX) {
    MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %u\n",
      __FUNCTION__, sensor_idx);
    return NULL;
  }

  std::shared_ptr<GgmMgr> rSingleton =
  gMultiton[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<GgmMgr>(eSensorDev);

    gMultiton[std::make_pair(sensor_idx, user_id)] = rSingleton;

    MTKISPHAL_LOGD(
        "[%s] allocate instance for idx %u, "
        "user id %llu, addr (%p)",
        __FUNCTION__, sensor_idx, user_id, rSingleton.get());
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
    MTKISPHAL_LOGE("[%s] You must create instance before get !!! (%u, %llu)\n",
                   __FUNCTION__, sensor_idx, user_id);

    return nullptr;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::getTonemapCurve_Red(float*& p_in_red,
                                 float*& p_out_red,
                                 int32_t *pCurvePointNum) {
  std::lock_guard<std::mutex> lock(mLock);
  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_encBuf[i] = m_ggm[i].bits.TNC_TGGM_R_LUT;
  }

  p_in_red = m_pin;
  p_out_red = m_pout;
  *pCurvePointNum = MAX_CURVE_POINT_NUM;

  GMA_to_array(m_encBuf, p_in_red, MAX_CURVE_POINT_NUM, p_out_red);

  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::getTonemapCurve_Green(float*& p_in_green,
                                   float*& p_out_green,
                                   int32_t *pCurvePointNum) {
  std::lock_guard<std::mutex> lock(mLock);
  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_encBuf[i] = m_ggm[i].bits.TNC_TGGM_G_LUT;
  }

  p_in_green = m_pin;
  p_out_green = m_pout;
  *pCurvePointNum = MAX_CURVE_POINT_NUM;

  GMA_to_array(m_encBuf, p_in_green, MAX_CURVE_POINT_NUM, p_out_green);

  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::getTonemapCurve_Blue(float*& p_in_blue,
                                  float*& p_out_blue,
                                  int32_t *pCurvePointNum) {
  std::lock_guard<std::mutex> lock(mLock);
  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_encBuf[i] = m_ggm[i].bits.TNC_TGGM_B_LUT;
  }

  p_in_blue = m_pin;
  p_out_blue = m_pout;
  *pCurvePointNum = MAX_CURVE_POINT_NUM;

  GMA_to_array(m_encBuf, p_in_blue, MAX_CURVE_POINT_NUM, p_out_blue);

  return true;
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::setTonemapCurve_Red(float *p_in_red,
                                 float *p_out_red,
                                 int32_t *pCurvePointNum) {
  std::lock_guard<std::mutex> lock(mLock);
  array_to_GMA(p_in_red, p_out_red, *pCurvePointNum, m_encBuf);

  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_ggm[i].bits.TNC_TGGM_R_LUT = m_encBuf[i];
  }

  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::setTonemapCurve_Green(float *p_in_green,
                                   float *p_out_green,
                                   int32_t *pCurvePointNum) {
  std::lock_guard<std::mutex> lock(mLock);
  array_to_GMA(p_in_green, p_out_green, *pCurvePointNum, m_encBuf);

  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_ggm[i].bits.TNC_TGGM_G_LUT = m_encBuf[i];
  }

  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::setTonemapCurve_Blue(float *p_in_blue,
                                  float *p_out_blue,
                                  int32_t *pCurvePointNum) {
  std::lock_guard<std::mutex> lock(mLock);
  array_to_GMA(p_in_blue, p_out_blue, *pCurvePointNum, m_encBuf);

  for (int32_t i = 0; i < ENC_BUF_SIZE; i++) {
    m_ggm[i].bits.TNC_TGGM_B_LUT = m_encBuf[i];
  }

  return true;
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::GMA_to_array(int32_t* enc_buff,
                          float* request_X,
                          int32_t numRequest,
                          float* mapped_Y) {
  // #warning "Not a reentrant function, this should be a constant function!"
  // int gamma[ GGM_TABLE_SIZE ];// enc_buff[144];
  int32_t wk1, wk2, wk3;
  int32_t j = 0, p = 0;
  int32_t xvalue[MAX_CURVE_POINT_NUM];

  for (int32_t i = 0; i < numRequest; i++)
    xvalue[i] = (int32_t) (request_X[i]*4095 + 0.5);

  for (j = 0; j < GGM_TABLE_SIZE; j++) {  // Decode GGM_TABLE_SIZE point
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
      // wk3 = *in_GGM_END_VAR;
      wk3 = 1023;
      wk2 = wk3 - wk1;

      m_gamma[p++] = wk1 + ((wk2 * ((j - 2048) % 32) + 16) >> 5);
    }
  }

  for (int j = 0 ; j < numRequest ; j++)
    mapped_Y[j] = static_cast<float>(m_gamma[xvalue[j]]) / 1023;

  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::array_to_GMA(float* in_GMA_X,
                          float* in_GMA_Y,
                          int32_t numPair,
                          int32_t* enc_buff) {
  // #warning "Not a reentrant function, this should be a constant function!"
  int wk, wk1, wk2;
  // int gamma[ GGM_TABLE_SIZE ], enc_buff[ ENC_BUF_SIZE ];
  double in_GMA_S[maxCurvePoints] = {0};
  int checkZone[maxCurvePoints] = {0};
  const int maxSlope[4] = {32, 16, 8, 2};
  bool nonSetEnd = 0;
  bool nonSetStart = 0;

  // check for valid input
  for (int i = 0 ; i < numPair-1 ; i++) {
    if ((in_GMA_X[i+1] <= in_GMA_X[i]) || (in_GMA_Y[i+1] < in_GMA_Y[i])) {
      MTKISPHAL_LOGE("ERROR: Non-monotonic inputs\n");
      return false;
    }
  }
  if (in_GMA_X[0] < 0 || in_GMA_Y[0] < 0 ||
    in_GMA_X[numPair-1] > 1 || in_GMA_Y[numPair-1] > 1) {
    MTKISPHAL_LOGE("ERROR: Non-valid range for inputs\n");
    return false;
  }

  for (int i = 0 ; i < numPair ; i++) {
    in_GMA_X[i] = in_GMA_X[i] * 4095;
    in_GMA_Y[i] = in_GMA_Y[i] * 4095;
    if (i == 0) {
      if (in_GMA_X[0] != 0)
        in_GMA_S[0] = in_GMA_Y[0]/in_GMA_X[0];
      else
        in_GMA_S[0] = 0;
    } else {
      in_GMA_S[i] = (in_GMA_Y[i] - in_GMA_Y[i-1]) /
                      (in_GMA_X[i] - in_GMA_X[i-1]);
    }

    if (in_GMA_X[i] < 512)
      checkZone[i] = 0;
    else if (in_GMA_X[i] < 1024)
      checkZone[i] = 1;
    else if (in_GMA_X[i] < 2048)
      checkZone[i] = 2;
    else
      checkZone[i] = 3;
  }
  // not set for end point: assume the end point to 1
  if (in_GMA_X[numPair-1] != 4095) {
    in_GMA_S[numPair] = (4095 - in_GMA_Y[numPair-1]) /
                            (4095 - in_GMA_X[numPair-1]);
    nonSetEnd = 1;
  }

  checkZone[numPair] = 3;

  if (in_GMA_X[0] != 0)
    nonSetStart = 1;

  // Check valid slope for gamma
  for (int i = 0 ; i < numPair ; i++) {
    if (in_GMA_S[i] >= maxSlope[checkZone[i]]) {
      MTKISPHAL_LOGE("ERROR: the slope is too large for gamma can encoded\n");
      return false;
    }
  }
  if (nonSetEnd && (in_GMA_S[numPair] >= maxSlope[checkZone[numPair]])) {
    MTKISPHAL_LOGE("ERROR: the slope is too large for gamma can encoded\n");
    return false;
  }

#ifndef SPLINE_MODE     // Linear mode

  for (int i = 0 ; i < GGM_TABLE_SIZE ; i++) {
    if (i <= in_GMA_X[0]) {
      if (in_GMA_X[0] != 0)
        m_gamma[i] = 0 + (i-0)*in_GMA_S[0];
      else
        m_gamma[i] = in_GMA_Y[0];
    } else {
      for (int j = 1 ; j < numPair ; j++) {
        if (i < in_GMA_X[j]) {
          m_gamma[i] = in_GMA_Y[j-1] +
                          (i-in_GMA_X[j-1])*in_GMA_S[j] + 0.5;
          break;
        }
        if (nonSetEnd)
          m_gamma[i] = in_GMA_Y[j] +
                          (i-in_GMA_X[j])*in_GMA_S[j+1] + 0.5;
        else
          m_gamma[i] = in_GMA_Y[numPair-1];
      }
    }
    m_gamma[i] = (m_gamma[i] / 4.0029) + 0.5;
    // cout<<i<<" : "<<m_gamma[i]<<endl;
  }
#else   // Spline mode

  double inData_X[maxCurvePoints+2], inData_Y[maxCurvePoints+2];
  // add start point & end point in data point array
  if (nonSetStart) {
    inData_X[0] = 0;
    inData_Y[0] = 0;
    for (int i = 1 ; i < numPair+1 ; i++) {
      inData_X[i] = in_GMA_X[i-1];
      inData_Y[i] = in_GMA_Y[i-1];
    }
    numPair = numPair + 1;
  } else {
    for (int i = 0 ; i < numPair ; i++) {
      inData_X[i] = in_GMA_X[i];
      inData_Y[i] = in_GMA_Y[i];
    }
  }
  if (nonSetEnd) {
    inData_X[numPair+1] = 4095;
    inData_Y[numPair+1] = 4095;
    numPair = numPair + 1;
  }

  int spt_Length;
  double spt_X[GGM_TABLE_SIZE], spt_Y[GGM_TABLE_SIZE];

  int check = getSpinePoint(inData_X,
                            inData_Y,
                            numPair,
                            spt_X,
                            spt_Y,
                            spt_Length);

  // Fore monotonic interpolation check.
  // If yes, continue cubic spline interpolation.
  // If no, linear interpolation
  if (check != 1) {
    // Due to sp.SplinePoint may contain
    // duplicated X points or missed X points,
    // need to remove/add those points back
    // to make sure spt has every X point once.
    double sequential_spt_X[GGM_TABLE_SIZE], sequential_spt_Y[GGM_TABLE_SIZE];

    if (inData_X[0] == 0) {
      sequential_spt_X[0] = inData_X[0];
      sequential_spt_Y[0] = inData_Y[0];
    } else {
      sequential_spt_X[0] = 0;
      sequential_spt_Y[0] = 0;
    }
    m_gamma[0] = (sequential_spt_Y[0] / 4.0029) + 0.5;

    int k = 0;  // index of spt
    for (int i = 1; i < GGM_TABLE_SIZE; i++) {
      // i: index of sequential_spt
      // sequential_spt[i]
      for (int j = k; j < spt_Length; j++) {
        if (spt_X[k] < i) {
          // duplicated points with the same X
          k++;
        } else if (static_cast<int>(spt_X[k] + 0.5) == i) {
          // exactly the X
          sequential_spt_X[i] = static_cast<int>(spt_X[k] + 0.5);
          sequential_spt_Y[i] = spt_Y[k];
          k++;
          break;
        } else {  // the X is missing, need to be interpolated
          sequential_spt_X[i] = i;
          if (k != 0) {
            sequential_spt_Y[i] = static_cast<int>((
                                  (spt_Y[k - 1] * (spt_X[k] - i) +
                                   spt_Y[k] * (i - spt_X[k - 1])) /
                                  (spt_X[k] - spt_X[k - 1])) +
                                  0.5);
          } else {
            sequential_spt_Y[i] = static_cast<int>((
                                   (spt_Y[k] * i) /
                                   spt_X[k]) + 0.5);
          }
          break;
        }
      }
      if (k == spt_Length) {
        sequential_spt_X[i] = i;
        sequential_spt_Y[i] = static_cast<int>((
                              (spt_Y[k - 1] * (4095 - i) +
                               4095 * (i - spt_X[k - 1])) /
                              (4095 - spt_X[k - 1])) +
                              0.5);
      }
      m_gamma[i] = (sequential_spt_Y[i] / 4.0029) + 0.5;
    }
  } else {
    MTKISPHAL_LOGD("Not pass monotonic test : Go to linear mode\n");
    // Linear mode
    for (int i = 0 ; i < GGM_TABLE_SIZE ; i++) {
      if (i <= in_GMA_X[0]) {
        if (in_GMA_X[0] != 0)
          m_gamma[i] = 0 + (i-0)*in_GMA_S[0];
        else
          m_gamma[i] = in_GMA_Y[0];
      } else {
        for (int j = 1 ; j < numPair ; j++) {
          if (i < in_GMA_X[j]) {
            m_gamma[i] = in_GMA_Y[j-1] +
                            (i-in_GMA_X[j-1])*in_GMA_S[j] + 0.5;
            break;
          }
          if (nonSetEnd)
            m_gamma[i] = in_GMA_Y[j] +
                            (i-in_GMA_X[j])*in_GMA_S[j+1] + 0.5;
          else
            m_gamma[i] = in_GMA_Y[numPair-1];
        }
      }
      m_gamma[i] = (m_gamma[i] / 4.0029) + 0.5;
      // cout<<i<<" : "<<m_gamma[i]<<endl;
    }
  }

#endif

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
  MTKISPHAL_LOGD("out_GGM_END_VAR: %d", m_gamma[4095]);
  return true;
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Helper functions
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool GgmMgr::getControlPoints(double* dataPoint_X,
                              double* dataPoint_Y,
                              int dataPoint_Length,
                              double* controlPoint_X,
                              double* controlPoint_Y,
                              int &controlPoint_Length) {
  if (dataPoint_Length == 3) {
    controlPoint_X[0] = dataPoint_X[0];
    controlPoint_X[1] = (6 * dataPoint_X[1] -
                             dataPoint_X[0] -
                             dataPoint_X[2]) / 4;
    controlPoint_X[2] = dataPoint_X[2];
    controlPoint_Y[0] = dataPoint_Y[0];
    controlPoint_Y[1] = (6 * dataPoint_Y[1] -
                             dataPoint_Y[0] -
                             dataPoint_Y[2]) / 4;
    controlPoint_Y[2] = dataPoint_Y[2];
    controlPoint_Length = 3;
  }

  if (dataPoint_Length > 3) {
    int n = dataPoint_Length;
    double diag[maxCurvePoints] = {0.0};
    double sub[maxCurvePoints] = {0.0};
    double sup[maxCurvePoints] = {0.0};

    for (int i = 0; i < n; i++) {
      controlPoint_X[i] = dataPoint_X[i];
      controlPoint_Y[i] = dataPoint_Y[i];
      diag[i]         = 4;
      sub[i]          = 1;
      sup[i]          = 1;
    }

    controlPoint_X[1]   = 6 * controlPoint_X[1] - controlPoint_X[0];
    controlPoint_X[n - 2] = 6 * controlPoint_X[n - 2] -
                                controlPoint_X[n - 1];
    controlPoint_Y[1]   = 6 * controlPoint_Y[1] - controlPoint_Y[0];
    controlPoint_Y[n - 2] = 6 * controlPoint_Y[n - 2] -
                                controlPoint_Y[n - 1];

    for (int i = 2; i < n - 2; i++) {
      controlPoint_X[i] = 6 * controlPoint_X[i];
      controlPoint_Y[i] = 6 * controlPoint_Y[i];
    }

    // Gaussian elimination front row 1 to n-2
    for (int i = 2; i < n - 1; i++) {
      sub[i]          = sub[i] / diag[i - 1];
      diag[i]         = diag[i] - sub[i] * sup[i - 1];
      controlPoint_X[i] = controlPoint_X[i] -
                          sub[i] * controlPoint_X[i - 1];
      controlPoint_Y[i] = controlPoint_Y[i] -
                          sub[i] * controlPoint_Y[i - 1];
    }

    controlPoint_X[n - 2] = controlPoint_X[n - 2] / diag[n - 2];
    controlPoint_Y[n - 2] = controlPoint_Y[n - 2] / diag[n - 2];

    for (int i = n - 3; i > 0; i--) {
      controlPoint_X[i] = (controlPoint_X[i] -
                           sup[i] * controlPoint_X[i + 1]) / diag[i];
      controlPoint_Y[i] = (controlPoint_Y[i] -
                           sup[i] * controlPoint_Y[i + 1]) / diag[i];
    }
    controlPoint_Length = n;
  }

  return true;
}

bool GgmMgr::getSpinePoint(double* dataPoint_X,
                           double* dataPoint_Y,
                           int dataPoint_Length,
                           double* splinePoint_X,
                           double* splinePoint_Y,
                           int& spt_Length) {
  double controlPoint_X[maxCurvePoints] = {0.0};
  double controlPoint_Y[maxCurvePoints] = {0.0};
  int controlPoint_Length = 0;

  if (dataPoint_Length == 1) {
    for (int j = 0; j < maxCurvePoints; j++) {
      splinePoint_X[j] = dataPoint_X[0];
      splinePoint_Y[j] = dataPoint_Y[0];
    }
  }

  if (dataPoint_Length == 2) {
    int n = 1;
    if (isXcalibrated)
      n = static_cast<int>((dataPoint_X[1] - dataPoint_X[0]) / precision);
    else
      n = static_cast<int>((dataPoint_Y[1] - dataPoint_Y[0]) / precision);
    if (n == 0)
      n = 1;
    if (n < 0)
      n = -n;
    for (int j = 0; j < n; j++) {
      double t = static_cast<double>(j) / static_cast<double>(n);

      splinePoint_X[j] = ((1 - t) * dataPoint_X[0] + t * dataPoint_X[1]);
      splinePoint_Y[j] = ((1 - t) * dataPoint_Y[0] + t * dataPoint_Y[1]);
    }
  }

  if (dataPoint_Length > 2) {
    getControlPoints(dataPoint_X,
                     dataPoint_Y,
                     dataPoint_Length,
                     controlPoint_X,
                     controlPoint_Y,
                     controlPoint_Length);

/*      for (int i = 0 ; i < controlPoint_Length ; i++)                 // tmp
        cout << controlPoint_X[i] << endl;                          // tmp
    for (int i = 0 ; i < controlPoint_Length ; i++)                 // tmp
        cout << controlPoint_Y[i]/4.0029 <<endl;                    // tmp
*/
    // Monotonic test
    for (int i = 0 ; i < controlPoint_Length-1 ; i++) {
      if ((controlPoint_Y[i+1]-controlPoint_Y[i]) <= -200) {
        MTKISPHAL_LOGE("Not pass monotonic test!\n");
        return false;
      }
    }
    // First spline test (To avoid large gap with first point)
    if (controlPoint_X[1] < (controlPoint_Y[1]/24))
      controlPoint_X[1] = controlPoint_Y[1]/24;

    int count = 0;
    // draw bezier curves using Bernstein Polynomials
    for (int i = 0; i < controlPoint_Length - 1; i++) {
      double b1_X = controlPoint_X[i] * 2.0 / 3.0 +
                    controlPoint_X[i + 1] / 3.0;
      double b1_Y = controlPoint_Y[i] * 2.0 / 3.0 +
                    controlPoint_Y[i + 1] / 3.0;
      double b2_X = controlPoint_X[i] / 3.0 +
                    controlPoint_X[i + 1] * 2.0 / 3.0;
      double b2_Y = controlPoint_Y[i] / 3.0 +
                    controlPoint_Y[i + 1] * 2.0 / 3.0;

      int n = 1;
      if (isXcalibrated)
        n = static_cast<int>((dataPoint_X[i + 1] - dataPoint_X[i]) /
                                precision);
      else
        n = static_cast<int>((dataPoint_Y[i + 1] - dataPoint_Y[i]) /
                                precision);
      if (n == 0)
        n = 1;
      if (n < 0)
        n = -n;
      for (int j = 0; j < n; j++) {
        double t   =  static_cast<double>(j) /  static_cast<double>(n);
        double v_X = (1 - t) * (1 - t) * (1 - t) * dataPoint_X[i] +
                     3 * (1 - t) * (1 - t) * t * b1_X +
                     3 * (1 - t) * t * t * b2_X +
                     t * t * t * dataPoint_X[i + 1];
        double v_Y = (1 - t) * (1 - t) * (1 - t) * dataPoint_Y[i] +
                     3 * (1 - t) * (1 - t) * t * b1_Y +
                     3 * (1 - t) * t * t * b2_Y +
                     t * t * t * dataPoint_Y[i + 1];
        splinePoint_X[count] = v_X;
        splinePoint_Y[count] = v_Y;
        count++;
      }
    }
    spt_Length = count;
  }

  return true;
}

bool GgmMgr::convertPtPairsToGMA(const float* inPtPairs,
                                 uint32_t u4NumOfPts,
                                 int32_t* outGMA) {
  bool ret = false;

  if (u4NumOfPts > MAX_CURVE_POINT_NUM ||
    outGMA == NULL ||
    inPtPairs == NULL) {
    MTKISPHAL_LOGE("#Pts(%d), inPtPairs(%p), outGMA(%p)",
                   u4NumOfPts, inPtPairs, outGMA);
    return false;
  }

  float* pArrayIn  = new float[u4NumOfPts]{0};
  float* pArrayOut = new float[u4NumOfPts]{0};
  const float* pCurve = inPtPairs;

  for (uint32_t i = 0; i < u4NumOfPts; i ++) {
    float x, y;

    x = *pCurve++;
    y = *pCurve++;

    pArrayIn[i] = x;
    pArrayOut[i] = y;
  }

  if (u4NumOfPts < maxCurvePoints) {
    ret = array_to_GMA(pArrayIn, pArrayOut, u4NumOfPts, outGMA);
  }

  delete [] pArrayIn;
  delete [] pArrayOut;

  return ret;
}
};  // namespace NSIspTuning
