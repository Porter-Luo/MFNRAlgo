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
#ifndef AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_GGM_MGR_GGM_MGR_H_
#define AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_GGM_MGR_GGM_MGR_H_

#include <aaa_types.h>
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <isp_tuning_custom.h>

#include <mutex>
#include <string>
#include <memory>

#define MAX_CURVE_POINT_NUM (101)
#define ENC_BUF_SIZE (256)
#define GGM_TABLE_SIZE (4096)
#define maxCurvePoints (MAX_CURVE_POINT_NUM - 1)

namespace NSIspTuning {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// GGM Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class GgmMgr {
 public:
    static std::shared_ptr<GgmMgr> createInstance(
                                  uint32_t const sensor_idx,
                                  uint64_t const user_id);
    static std::shared_ptr<GgmMgr> getInstance(
                               uint32_t const sensor_idx,
                               uint64_t const user_id);
    virtual void destroyInstance() {}


 private:
    uint32_t m_sensor_index;
    REG_R_TNC_TGGM_LUT m_ggm[ENC_BUF_SIZE];
    int32_t m_gamma[GGM_TABLE_SIZE];
    int32_t m_encBuf[ENC_BUF_SIZE];
    float m_pin[MAX_CURVE_POINT_NUM];
    float m_pout[MAX_CURVE_POINT_NUM];
    int isXcalibrated, precision;
    mutable std::mutex mLock;


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Ctor
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:     ////
    explicit GgmMgr(uint32_t const sensor_idx)
        : m_sensor_index(sensor_idx)
        , isXcalibrated(1)
        , precision(4) {
      for (int32_t i = 0; i < MAX_CURVE_POINT_NUM; i++) {
           m_pin[i] = static_cast<float>(i) / 100.0f;
      }
    }

    virtual ~GgmMgr() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    bool getTonemapCurve_Red(float*& p_in_red,
                             float*& p_out_red,
                             int32_t *pCurvePointNum);
    bool getTonemapCurve_Green(float*& p_in_green,
                               float*& p_out_green,
                               int32_t *pCurvePointNum);
    bool getTonemapCurve_Blue(float*& p_in_blue,
                              float*& p_out_blue,
                              int32_t *pCurvePointNum);
    bool setTonemapCurve_Red(float *p_in_red,
                             float *p_out_red,
                             int32_t *pCurvePointNum);
    bool setTonemapCurve_Green(float *p_in_green,
                               float *p_out_green,
                               int32_t *pCurvePointNum);
    bool setTonemapCurve_Blue(float *p_in_blue,
                              float *p_out_blue,
                              int32_t *pCurvePointNum);
    bool GMA_to_array(int32_t* enc_buff,
                      float* request_X,
                      int32_t numRequest,
                      float* mapped_Y);
    bool array_to_GMA(float* request_X,
                      float* request_Y,
                      int32_t numRequest,
                      int32_t* out_hw_GMA);

    bool getControlPoints(double* dataPoint_X,
                          double* dataPoint_Y,
                          int dataPoint_Length,
                          double* controlPoint_X,
                          double* controlPoint_Y,
                          int &controlPoint_Length);
    bool getSpinePoint(double* dataPoint_X,
                       double* dataPoint_Y,
                       int dataPoint_Length,
                       double* splinePoint_X,
                       double* splinePoint_Y,
                       int& spt_Length);

    bool convertPtPairsToGMA(const float* inPtPairs,
                             uint32_t u4NumOfPts,
                             int32_t* outGMA);

    inline void updateGGM(const void* ggm) {
      std::lock_guard<std::mutex> lock(mLock);
      memcpy(m_ggm, ggm, sizeof(int32_t)*ENC_BUF_SIZE);
    }

    inline void updateEndVar(const int32_t& end_var) {
      std::lock_guard<std::mutex> lock(mLock);
      m_gamma[4095] = end_var;
    }

    inline void getGGM(REG_R_TNC_TGGM_LUT* ggm) {
      std::lock_guard<std::mutex> lock(mLock);
      memcpy(ggm, m_ggm, sizeof(int32_t)*ENC_BUF_SIZE);
    }

    inline void getEndVar(int32_t& end_var) {
      std::lock_guard<std::mutex> lock(mLock);
      end_var = m_gamma[4095];
    }
};

};  // namespace NSIspTuning
#endif  // AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_GGM_MGR_GGM_MGR_H_

