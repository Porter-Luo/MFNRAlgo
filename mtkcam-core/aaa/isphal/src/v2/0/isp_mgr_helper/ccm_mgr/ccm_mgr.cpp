/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
#define LOG_TAG "ccm_mgr"

#ifndef ENABLE_MY_LOG
    #define ENABLE_MY_LOG       (1)
#endif

#include <ccm_mgr/ccm_mgr.h>

#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag

// utils
#include <aaa_types.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <isp_tuning_custom.h>

#include <isphal/utils/InstanceTemplate.h>
#include <array>
#include <memory>
#include <utility>
#include <unordered_map>

// using namespace NSIspTuning;

#define CCM_HISTORY_BUF_CNT (2)

struct CCM_BASIC {
  std::weak_ptr<CcmMgr> instance;
  std::once_flag onceFlag;
  ISP_CCM_T smoothCCM_Record[CCM_HISTORY_BUF_CNT];
  ISP_CCM_T rCCMOutput;
};

#define MY_INST CCM_BASIC

typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
    std::size_t operator() (const myIns &ins) const {
        return ins.first ^ ins.second;
    }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonCcmMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<CcmMgr>
CcmMgr::
createInstance(MUINT32 const sensor_idx, uint64_t const user_id,
               IspTuningCustom* pIspTuningCustom) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  if (sensor_idx >= SENSOR_IDX_MAX) {
      MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %d\n",
                      __FUNCTION__, sensor_idx);
      return NULL;
  }

  std::shared_ptr<CcmMgr> rSingleton =
  gMultitonCcmMgr[std::make_pair(sensor_idx, user_id)].instance.lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<CcmMgr>(
      sensor_idx, user_id, pIspTuningCustom);

    gMultitonCcmMgr[std::make_pair(sensor_idx, user_id)].instance
      = rSingleton;

    // init history buffer for ccm
    std::call_once(
    gMultitonCcmMgr[std::make_pair(sensor_idx, user_id)].onceFlag, [&] {
      ISP_CCM_T* ccm_matrix = NULL;
      ISP_CCM_T* ccm_matrix_out = NULL;

      for (int i = 0 ; i < CCM_HISTORY_BUF_CNT ; i++) {
        ccm_matrix =
          &gMultitonCcmMgr[std::make_pair(sensor_idx, user_id)]
            .smoothCCM_Record[i];

        ccm_matrix->M11 = 512;
        ccm_matrix->M12 = 0;
        ccm_matrix->M13 = 0;
        ccm_matrix->M21 = 0;
        ccm_matrix->M22 = 512;
        ccm_matrix->M23 = 0;
        ccm_matrix->M31 = 0;
        ccm_matrix->M32 = 0;
        ccm_matrix->M33 = 512;

        ccm_matrix_out =
          &gMultitonCcmMgr[std::make_pair(sensor_idx, user_id)]
            .rCCMOutput;

        ccm_matrix_out->M11 = 512;
        ccm_matrix_out->M12 = 0;
        ccm_matrix_out->M13 = 0;
        ccm_matrix_out->M21 = 0;
        ccm_matrix_out->M22 = 512;
        ccm_matrix_out->M23 = 0;
        ccm_matrix_out->M31 = 0;
        ccm_matrix_out->M32 = 0;
        ccm_matrix_out->M33 = 512;
      }
    });

    MTKISPHAL_LOGD(
        "[%s] allocate instance for idx %d, "
        "user id %llu, addr (%p)",
        __FUNCTION__, sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<CcmMgr>
CcmMgr::
getInstance(MUINT32 const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<CcmMgr> rSingleton =
    gMultitonCcmMgr[std::make_pair(sensor_idx, user_id)].instance.lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    MTKISPHAL_LOGE("[%s] You must create instance before get !!! (%d, %llu)\n",
                   __FUNCTION__, sensor_idx, user_id);

    return nullptr;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
CcmMgr::
tuningSmooth_CCM(mtk::isphal::v1_0::ccm_matrix_t* pCCM_Matrix, MUINT16& rVer,
             mtk::isphal::v1_0::IspBlockControl const* pCtrl,
             const isp_ccm_Param& rCCMTuningUpper,
             const isp_ccm_Param& rCCMTuningLower,
             MINT32 i4UpperLv, MINT32 i4LowerLv,
             const NSIspTuning::IDXCACHE_STAGE e_stage) {
    ISP_CCM_T rCCMout = {};

    CCM_Info  rColorInfo = {};
    rColorInfo.RealLV = pCtrl->base->ae_info.isp_data.i4RealLightValue_x10;
    rColorInfo.AWB_NoPrefGain[0] = pCtrl->base->awb_info.awbgain_nopref.i4R;
    rColorInfo.AWB_NoPrefGain[1] = pCtrl->base->awb_info.awbgain_nopref.i4G;
    rColorInfo.AWB_NoPrefGain[2] = pCtrl->base->awb_info.awbgain_nopref.i4B;
    rColorInfo.NoPrefCCT = pCtrl->base->awb_info.cct;
    rColorInfo.CCM_ACC   = pCtrl->ccm_aac;

    void* p_exif = NULL;
    if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    p_exif =
      GET_SW_TAG_POINTER(CCM_P1, sizeof(CCM_EXIF_INFO), pCtrl->pIspSwTags);
    } else {
    p_exif =
      GET_SW_TAG_POINTER(CCM_P2, sizeof(CCM_EXIF_INFO), pCtrl->pIspSwTags);
    }

    CCM_EXIF_INFO* pAlgoExif = reinterpret_cast<CCM_EXIF_INFO*>(p_exif);

    // retrive history and call algorithm
    {
      std::lock_guard<std::mutex> lock(g_multiton_lock);

      ISP_CCM_T* _record
        = &(gMultitonCcmMgr[
            std::make_pair(m_sensor_idx, m_user_id)].smoothCCM_Record[0]);

      if (!pCtrl->base->is_switch_cam &&
          !pCtrl->base->is_switch_sensormode &&
          !pCtrl->base->is_switch_standard) {
        ISP_INTERPOLATION_CCM(rCCMout,
                              i4UpperLv,
                              i4LowerLv,
                              pCtrl->base->is_enable_HQC,
                              rColorInfo,
                              rCCMTuningUpper,
                              rCCMTuningLower,
                              _record,
                              pAlgoExif);
      } else {
        isp_ccm_Param _CCMTuningUpper = rCCMTuningUpper;
        isp_ccm_Param _CCMTuningLower = rCCMTuningLower;

        _CCMTuningUpper.CCM_COEF1 = 1;
        _CCMTuningUpper.CCM_COEF2 = 0;
        _CCMTuningUpper.CCM_COEF3 = 0;
        _CCMTuningLower.CCM_COEF1 = 1;
        _CCMTuningLower.CCM_COEF2 = 0;
        _CCMTuningLower.CCM_COEF3 = 0;

        ISP_INTERPOLATION_CCM(rCCMout,
                              i4UpperLv,
                              i4LowerLv,
                              pCtrl->base->is_enable_HQC,
                              rColorInfo,
                              _CCMTuningUpper,
                              _CCMTuningLower,
                              _record,
                              pAlgoExif);
      }
    }

    pCCM_Matrix->element[0] = rCCMout.M11;
    pCCM_Matrix->element[1] = rCCMout.M12;
    pCCM_Matrix->element[2] = rCCMout.M13;
    pCCM_Matrix->element[3] = rCCMout.M21;
    pCCM_Matrix->element[4] = rCCMout.M22;
    pCCM_Matrix->element[5] = rCCMout.M23;
    pCCM_Matrix->element[6] = rCCMout.M31;
    pCCM_Matrix->element[7] = rCCMout.M32;
    pCCM_Matrix->element[8] = rCCMout.M33;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MVOID
CcmMgr::
getPrvCCM(mtk::isphal::v1_0::ccm_matrix_t& rCCM_Matrix) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  ISP_CCM_T* ccm_matrix_out =
    &gMultitonCcmMgr[std::make_pair(m_sensor_idx, m_user_id)]
      .rCCMOutput;

  rCCM_Matrix.element[0] = ccm_matrix_out->M11;
  rCCM_Matrix.element[1] = ccm_matrix_out->M12;
  rCCM_Matrix.element[2] = ccm_matrix_out->M13;
  rCCM_Matrix.element[3] = ccm_matrix_out->M21;
  rCCM_Matrix.element[4] = ccm_matrix_out->M22;
  rCCM_Matrix.element[5] = ccm_matrix_out->M23;
  rCCM_Matrix.element[6] = ccm_matrix_out->M31;
  rCCM_Matrix.element[7] = ccm_matrix_out->M32;
  rCCM_Matrix.element[8] = ccm_matrix_out->M33;
}

MVOID
CcmMgr::
updateCCM(mtk::isphal::v1_0::ccm_matrix_t& rCCM_Matrix) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  ISP_CCM_T* ccm_matrix_out =
    &gMultitonCcmMgr[std::make_pair(m_sensor_idx, m_user_id)]
      .rCCMOutput;

  ccm_matrix_out->M11 = rCCM_Matrix.element[0];
  ccm_matrix_out->M12 = rCCM_Matrix.element[1];
  ccm_matrix_out->M13 = rCCM_Matrix.element[2];
  ccm_matrix_out->M21 = rCCM_Matrix.element[3];
  ccm_matrix_out->M22 = rCCM_Matrix.element[4];
  ccm_matrix_out->M23 = rCCM_Matrix.element[5];
  ccm_matrix_out->M31 = rCCM_Matrix.element[6];
  ccm_matrix_out->M32 = rCCM_Matrix.element[7];
  ccm_matrix_out->M33 = rCCM_Matrix.element[8];
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
static MINT32 Complement2(int32_t value, int32_t digit) {
    MINT32 Result;

    if (((value >> (digit - 1)) & 0x1) == 1) {   // negative
        Result = 0 - (MINT32)((~value + 1) & ((1 << digit) - 1));
    } else {
        Result = (MINT32)(value & ((1 << digit) - 1));
    }

    return Result;
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
CcmMgr::
setManualCCM(mtk::isphal::v1_0::IspBlockControl const* pCtrl) {
    m_rManualCCM.M11 = static_cast<int32_t>(
        (pCtrl->base->color_correction_transform.mat[0] * 512) + 0.5);
    m_rManualCCM.M12 = static_cast<int32_t>(
        (pCtrl->base->color_correction_transform.mat[1] * 512) + 0.5);
    m_rManualCCM.M13 = static_cast<int32_t>(
        (pCtrl->base->color_correction_transform.mat[2] * 512) + 0.5);
    m_rManualCCM.M21 = static_cast<int32_t>(
        (pCtrl->base->color_correction_transform.mat[3] * 512) + 0.5);
    m_rManualCCM.M22 = static_cast<int32_t>(
        (pCtrl->base->color_correction_transform.mat[4] * 512) + 0.5);
    m_rManualCCM.M23 = static_cast<int32_t>(
        (pCtrl->base->color_correction_transform.mat[5] * 512) + 0.5);
    m_rManualCCM.M31 = static_cast<int32_t>(
        (pCtrl->base->color_correction_transform.mat[6] * 512) + 0.5);
    m_rManualCCM.M32 = static_cast<int32_t>(
        (pCtrl->base->color_correction_transform.mat[7] * 512) + 0.5);
    m_rManualCCM.M33 = static_cast<int32_t>(
        (pCtrl->base->color_correction_transform.mat[8] * 512) + 0.5);

    MTKISPHAL_LOGD(
      "[%s] manual ccm matrix is (%.6f, %.6f, %.6f), "
      "(%.6f, %.6f, %.6f), (%.6f %.6f, %.6f)",
      __FUNCTION__,
      pCtrl->base->color_correction_transform.mat[0],
      pCtrl->base->color_correction_transform.mat[1],
      pCtrl->base->color_correction_transform.mat[2],
      pCtrl->base->color_correction_transform.mat[3],
      pCtrl->base->color_correction_transform.mat[4],
      pCtrl->base->color_correction_transform.mat[5],
      pCtrl->base->color_correction_transform.mat[6],
      pCtrl->base->color_correction_transform.mat[7],
      pCtrl->base->color_correction_transform.mat[8]);

    MTKISPHAL_LOGD(
      "[%s] ccm mat is (%d, %d, %d), (%d, %d, %d), (%d, %d, %d)",
      __FUNCTION__,
      m_rManualCCM.M11, m_rManualCCM.M12, m_rManualCCM.M13,
      m_rManualCCM.M21, m_rManualCCM.M22, m_rManualCCM.M23,
      m_rManualCCM.M31, m_rManualCCM.M32, m_rManualCCM.M33);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
CcmMgr::
getManualCCM(mtk::isphal::v1_0::ccm_matrix_t& rCCM_Matrix) {
    rCCM_Matrix.element[0] = m_rManualCCM.M11;
    rCCM_Matrix.element[1] = m_rManualCCM.M12;
    rCCM_Matrix.element[2] = m_rManualCCM.M13;
    rCCM_Matrix.element[3] = m_rManualCCM.M21;
    rCCM_Matrix.element[4] = m_rManualCCM.M22;
    rCCM_Matrix.element[5] = m_rManualCCM.M23;
    rCCM_Matrix.element[6] = m_rManualCCM.M31;
    rCCM_Matrix.element[7] = m_rManualCCM.M32;
    rCCM_Matrix.element[8] = m_rManualCCM.M33;

    MTKISPHAL_LOGD(
      "[%s] ccm mat is (%d, %d, %d), (%d, %d, %d), (%d, %d, %d)",
      __FUNCTION__,
      m_rManualCCM.M11, m_rManualCCM.M12, m_rManualCCM.M13,
      m_rManualCCM.M21, m_rManualCCM.M22, m_rManualCCM.M23,
      m_rManualCCM.M31, m_rManualCCM.M32, m_rManualCCM.M33);
}
};  // namespace NSIspTuning
