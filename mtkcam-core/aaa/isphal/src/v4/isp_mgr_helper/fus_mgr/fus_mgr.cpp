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
#define LOG_TAG "fus_mgr"

#ifndef ENABLE_MY_LOG
    #define ENABLE_MY_LOG       (1)
#endif

#include <fus_mgr/fus_mgr.h>

// utils
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <aaa_types.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag
#include <assert.h>

#include <isphal/utils/InstanceTemplate.h>
#include <math.h>

// custom
#include <isp_tuning.h>
#include <isp_tuning_custom.h>

#include <fus_interpreter.h>
#include <ITuningDataProvider.h>

#include <memory>
#include <unordered_map>
#include <utility>

#define MY_INST std::weak_ptr<FusMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultiton;
static std::mutex g_multiton_lock;

using mtk::isphal::v1_0::IspBlockControl;
using mtk::isphal::v1::ITuningDataProvider;

namespace NSIspTuning {

std::shared_ptr<FusMgr> FusMgr::createInstance(uint32_t const sensor_idx,
                                               uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<FusMgr> rSingleton =
  gMultiton[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<FusMgr>(sensor_idx, user_id);

    gMultiton[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %d, user id %lu, addr (%p)", sensor_idx,
             user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<FusMgr> FusMgr::getInstance(uint32_t const sensor_idx,
                                            uint64_t const user_id) {
  std::shared_ptr<FusMgr> rSingleton =
    gMultiton[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! %d, %lu)", sensor_idx,
             user_id);

    return nullptr;
  }
}

FusMgr::FusMgr(uint32_t const sensor_idx, uint64_t const user_id)
    : m_sensor_index(sensor_idx),
      m_user_id(user_id),
      mLogEn(0),
      mAlgoEn(MTRUE),
      m_lastFusAeinfo{},
      m_lastFusResult{},
      m_pFusAlgo(nullptr) {
    MBOOL bAlgoBypass = MFALSE;
    getPropInt("vendor.debug.fus_algo.disable", &bAlgoBypass, 0);
    getPropInt("vendor.debug.dynamic_fus.log", &mLogEn, 0);
    mAlgoEn = !bAlgoBypass;

    if (mAlgoEn) {
        m_pFusAlgo = MTKFUS::createInstance();
    }

    HAL_LLSUD0("mAlgoEn(%d), m_pFusAlgo(0x%p)", mAlgoEn, m_pFusAlgo);
}


FusMgr::~FusMgr() {
    HAL_LLSUD0("destroyInstance m_pFusAlgo(%p)", m_pFusAlgo);

    if (m_pFusAlgo) m_pFusAlgo->destroyInstance();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
FusMgr::
start() {
    getPropInt("vendor.debug.dynamic_fus.log", &mLogEn, 0);

    HAL_LLSD1("mAlgoEn(%d), m_pFusAlgo(0x%p), sensor_idx(%d)",
              mAlgoEn, m_pFusAlgo, m_sensor_index);

    m_lastFusAeinfo = {};
    m_lastFusResult = {};
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
FusMgr::
stop() {
    HAL_LLSD1("mAlgoEn(%d), m_pFusAlgo(0x%p), sensor_idx(%d)",
              mAlgoEn, m_pFusAlgo, m_sensor_index);
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MVOID
FusMgr::
fwAlgoCalculate_hdrISO(mtk::isphal::v1_0::IspBlockControl* pCtrl,
               isp_swvhdr_Param* pswhdr_data,
               MUINT32& u4HDRISO) {
    setAEInfo(pCtrl);

    FUS_HDRISO_INPUT_STRUCT fus_hdriso_input = {};
    fus_hdriso_input.pAEInfo   = &m_lastFusAeinfo;
    fus_hdriso_input.pVHDRInfo = pswhdr_data;
    fus_hdriso_input.sensorFeatureMode =
      pCtrl->base->rMapping_Info_with_sys_info.mapping_info.eSensorFeature;
    fus_hdriso_input.cam_id = m_sensor_index;
    fus_hdriso_input.sensor_max = pCtrl->base->sensor_info.saturation_level;
    fus_hdriso_input.ratio_sensor_max = pCtrl->base->sensor_info.gain_ratio;

    for (uint32_t i =
         (uint32_t)ITuningDataProvider::IspGroupTypeBase::SubGroupId_R1;
         i <= ITuningDataProvider::IspGroupTypeBase::SubGroupId_R3; i++) {
      size_t group_idx =
        ITuningDataProvider::IspGroupTypeBase::subGroupId2CtrlIdx(
          static_cast<ITuningDataProvider::IspGroupTypeBase::SubGroupId>(i));
      IspBlockControl::VHDR_SETTING& instance_info =
        pCtrl->vhdr_instance_info[group_idx];

      if (instance_info.is_valid &&
          instance_info.operator_info.exp_mode != EExposure_T::EExposure_OFF) {
        unsigned int index = 0;
        if (i == ITuningDataProvider::IspGroupTypeBase::SubGroupId_R1) {
          index = 0;
        } else if (i == ITuningDataProvider::IspGroupTypeBase::SubGroupId_R2) {
          index = 1;
        } else if (i == ITuningDataProvider::IspGroupTypeBase::SubGroupId_R3) {
          index = 2;
        }
        fus_hdriso_input.sensor_bit_depth[index] =
          pCtrl->base->sensor_info.sensor_raw_bit;
        fus_hdriso_input.operator_bit_depth[index] =
          instance_info.operator_info.operator_bit;
      }
    }

    m_pFusAlgo->FUS_SetParam(FUS_FEATURE_SET_HDRISO_INFO, &fus_hdriso_input);

    void* p_exif_vhdr = pCtrl->base->RgbwModeInfo.fgWpath?
      GET_SW_TAG_POINTER(VHDR, sizeof(vhdr_exif_info), pCtrl->pIspSwTagsWpath) :
      GET_SW_TAG_POINTER(VHDR, sizeof(vhdr_exif_info), pCtrl->pIspSwTags);
    vhdr_exif_info* pAlgoExif_vhdr =
      reinterpret_cast<vhdr_exif_info*>(p_exif_vhdr);

    m_pFusAlgo->FUS_SetParam(FUS_FEATURE_SET_VHDR_EXIF_INFO_PTR,
                             pAlgoExif_vhdr);

    HAL_LLD2_IF(mLogEn, "VHDR info: sensor bit[%d/%d/%d] "
                "operator bit[%d/%d/%d] cam_id(%d) sensorFeatureMode(%d) "
                "EXIF[VHDR] [%p]",
                fus_hdriso_input.sensor_bit_depth[0],
                fus_hdriso_input.sensor_bit_depth[1],
                fus_hdriso_input.sensor_bit_depth[2],
                fus_hdriso_input.operator_bit_depth[0],
                fus_hdriso_input.operator_bit_depth[1],
                fus_hdriso_input.operator_bit_depth[2],
                fus_hdriso_input.cam_id, fus_hdriso_input.sensorFeatureMode,
                pAlgoExif_vhdr);

    m_pFusAlgo->FUS_GetHDRISO(&u4HDRISO);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
FusMgr::
fwAlgoCalculate_FUS(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                      FUS_DB_ALL_T fw_db_all,
                      mtk_cam_uapi_regmap_raw_fus* pFUSReg) {
    FUS_INPUT_STRUCT fus_input = {};
    FUS_INPUT_IM_INFO_T fw_info = {};

    for (uint32_t i =
         (uint32_t)ITuningDataProvider::IspGroupTypeBase::SubGroupId_R1;
         i <= ITuningDataProvider::IspGroupTypeBase::SubGroupId_R3; i++) {
      size_t group_idx =
        ITuningDataProvider::IspGroupTypeBase::subGroupId2CtrlIdx(
          static_cast<ITuningDataProvider::IspGroupTypeBase::SubGroupId>(i));
      IspBlockControl::VHDR_SETTING& instance_info =
        pCtrl->vhdr_instance_info[group_idx];

      if (instance_info.is_valid &&
          instance_info.operator_info.exp_mode !=
          EExposure_T::EExposure_OFF) {
        unsigned int index = 0;
        if (pCtrl->base->hwhdr_info.i4fus_num <= 2) {
          if (instance_info.operator_info.exp_mode ==
              EExposure_T::EExposure_NE) {
            index = 0;
          } else if (instance_info.operator_info.exp_mode ==
                     EExposure_T::EExposure_SE) {
            index = 1;
          }
        } else if (pCtrl->base->hwhdr_info.i4fus_num == 3) {
          if (instance_info.operator_info.exp_mode ==
              EExposure_T::EExposure_NE) {
            index = 0;
          } else if (instance_info.operator_info.exp_mode ==
                     EExposure_T::EExposure_ME) {
            index = 1;
          } else if (instance_info.operator_info.exp_mode ==
                     EExposure_T::EExposure_SE) {
            index = 2;
          }
        }

        fus_input.bit_depth[index] = instance_info.operator_info.operator_bit;
        fw_info.max_OBC_Value[index] =
          floor(instance_info.hwblock_obc_info.ofst.max_ofst);
        fw_info.preRNRNoiseRatio[index] = instance_info.rnrNoiseRatioEst;
      }
    }

    fus_input.pAEInfo   = &m_lastFusAeinfo;  // Aeinfo from getHDRISO
    fus_input.pNMInfo  = &(fw_db_all.fw_fus_nm);
    fus_input.pFUSInfo  = &(fw_db_all.fw_fus);
    fus_input.pInterMInfo = &(fw_info);
    fus_input.cam_id = m_sensor_index;
    fus_input.frame_num = pCtrl->base->hwhdr_info.i4fus_num;
    fus_input.sensorFeatureMode =
      pCtrl->base->rMapping_Info_with_sys_info.mapping_info.eSensorFeature;

    m_pFusAlgo->FUS_SetParam(FUS_FEATURE_SET_FUS_INFO, &fus_input);

    void* p_exif_fus = pCtrl->base->RgbwModeInfo.fgWpath?
      GET_SW_TAG_POINTER(FUS, sizeof(fus_exif_info), pCtrl->pIspSwTagsWpath) :
      GET_SW_TAG_POINTER(FUS, sizeof(fus_exif_info), pCtrl->pIspSwTags);
    fus_exif_info* pAlgoExif_fus =
      reinterpret_cast<fus_exif_info*>(p_exif_fus);

    m_pFusAlgo->FUS_SetParam(FUS_FEATURE_SET_FUS_EXIF_INFO_PTR,
                             pAlgoExif_fus);

    HAL_LLD2_IF(mLogEn, "FW FUS info: OBC OFST[%d/%d/%d] RNR noise[%d/%d/%d] "
                "bit_depth[%d/%d/%d] cam_id(%d) frame_num(%d) "
                "sensorFeatureMode(%d) EXIF[FUS] [%p]",
                fw_info.max_OBC_Value[0], fw_info.max_OBC_Value[1],
                fw_info.max_OBC_Value[2], fw_info.preRNRNoiseRatio[0],
                fw_info.preRNRNoiseRatio[1], fw_info.preRNRNoiseRatio[2],
                fus_input.bit_depth[0], fus_input.bit_depth[1],
                fus_input.bit_depth[2], fus_input.cam_id, fus_input.frame_num,
                fus_input.sensorFeatureMode, pAlgoExif_fus);

    m_pFusAlgo->FUS_Main(&m_lastFusResult);

    mtk::isphal::v1_0::pack_fus2reg(&m_lastFusResult, pFUSReg);
}

MVOID
FusMgr::
setAEInfo(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  ae_isp_info_t& rAEInfo = pCtrl->base->ae_info;

  m_lastFusAeinfo.FW_FUS_AE_EXP_NUM = rAEInfo.exp_table.cnt;

  m_lastFusAeinfo.FW_FUS_AE_FLICKER_BASE = 60;

  m_lastFusAeinfo.FW_FUS_AE_FLICKER_DETECTED = rAEInfo.isp_data.i4DeFlicker;

#define SET_FUS_EXP_INFO(FUS_EXP, AE_EXP) \
  if (rAEInfo.exp_table.table[AE_EXP_MODE_##AE_EXP##_T].mode > 0) { \
    m_lastFusAeinfo.FW_FUS_AE_##FUS_EXP##_SHUTTER = \
      rAEInfo.exp_table.table[AE_EXP_MODE_##AE_EXP##_T].exposure_ns; \
    m_lastFusAeinfo.FW_FUS_AE_##FUS_EXP##_SENSOR_GAIN = \
      rAEInfo.exp_table.table[AE_EXP_MODE_##AE_EXP##_T].afe_gain; \
    m_lastFusAeinfo.FW_FUS_AE_##FUS_EXP##_ISP_GAIN = \
      rAEInfo.exp_table.table[AE_EXP_MODE_##AE_EXP##_T].isp_gain; \
    m_lastFusAeinfo.FW_FUS_AE_##FUS_EXP##_ISO = \
      rAEInfo.exp_table.table[AE_EXP_MODE_##AE_EXP##_T].iso; \
  } else { \
    HAL_LLSE1("FUS Error: FUS_NUM(%d), but AE_EXP Info " #AE_EXP " Unvalid", \
              pCtrl->base->hwhdr_info.i4fus_num); \
  } \
  if (rAEInfo.calc_table.table[AE_EXP_MODE_##AE_EXP##_T].mode > 0) { \
    if (rAEInfo.calc_table.table[AE_EXP_MODE_##AE_EXP##_T].dcg_gain == 0) { \
      m_lastFusAeinfo.FW_FUS_AE_##FUS_EXP##_CG_GAIN = 1024; \
    } else { \
      m_lastFusAeinfo.FW_FUS_AE_##FUS_EXP##_CG_GAIN = \
        rAEInfo.calc_table.table[AE_EXP_MODE_##AE_EXP##_T].dcg_gain; \
    } \
  } else { \
    HAL_LLSE1("FUS Error: FUS_NUM(%d), but AE_CALC Info " #AE_EXP " Unvalid", \
              pCtrl->base->hwhdr_info.i4fus_num); \
  } \

  if (pCtrl->base->hwhdr_info.i4fus_num <= 2) {
    SET_FUS_EXP_INFO(E0, NE);
    SET_FUS_EXP_INFO(E1, SE);
    m_lastFusAeinfo.FW_FUS_AE_RATIO_E0_E1 = rAEInfo.calc_table.full_ratio;
  } else if (pCtrl->base->hwhdr_info.i4fus_num == 3) {
    SET_FUS_EXP_INFO(E0, NE);
    SET_FUS_EXP_INFO(E1, ME);
    SET_FUS_EXP_INFO(E2, SE);
    m_lastFusAeinfo.FW_FUS_AE_RATIO_E0_E2 = rAEInfo.calc_table.full_ratio;
    if (rAEInfo.calc_table.table[AE_EXP_MODE_NE_T].mode > 0) {
      m_lastFusAeinfo.FW_FUS_AE_RATIO_E0_E1 =
        rAEInfo.calc_table.table[AE_EXP_MODE_NE_T].ratio;
    } else {
      HAL_LLSE1("FUS Error: FUS_NUM(%d), but AE_CALC Info NE Unvalid",
                  pCtrl->base->hwhdr_info.i4fus_num);
    }
    if (rAEInfo.calc_table.table[AE_EXP_MODE_NE_T].mode > 0) {
      m_lastFusAeinfo.FW_FUS_AE_RATIO_E1_E2 =
        rAEInfo.calc_table.table[AE_EXP_MODE_ME_T].ratio;
    } else {
      HAL_LLSE1("FUS Error: FUS_NUM(%d), but AE_CALC Info ME Unvalid",
                  pCtrl->base->hwhdr_info.i4fus_num);
    }
  }

  if (mLogEn) {
    printInfo();
  }
}


MVOID
FusMgr::
printAEInfo(ae_isp_info_t const & /* rAEInfo */, const char* /* username */) {
}

MVOID
FusMgr::
printInfo() const {
  HAL_LLSD1("exp num(%d) flicker[EN/HZ] [%d/%d] "
            "[EXP][shutter/sensor_gain/isp_gain/iso/cg_gain] "
            "[0][%lu/%d/%d/%d/%d] [1][%lu/%d/%d/%d/%d] "
            "[2][%lu/%d/%d/%d/%d] [3][%lu/%d/%d/%d/%d] "
            "Ratio [0-1/0-2/0-3/1-2/1-3/2-3] [%d/%d/%d/%d/%d/%d]",
            m_lastFusAeinfo.FW_FUS_AE_EXP_NUM,
            m_lastFusAeinfo.FW_FUS_AE_FLICKER_DETECTED,
            m_lastFusAeinfo.FW_FUS_AE_FLICKER_BASE,
            m_lastFusAeinfo.FW_FUS_AE_E0_SHUTTER,
            m_lastFusAeinfo.FW_FUS_AE_E0_SENSOR_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E0_ISP_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E0_ISO,
            m_lastFusAeinfo.FW_FUS_AE_E0_CG_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E1_SHUTTER,
            m_lastFusAeinfo.FW_FUS_AE_E1_SENSOR_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E1_ISP_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E1_ISO,
            m_lastFusAeinfo.FW_FUS_AE_E1_CG_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E2_SHUTTER,
            m_lastFusAeinfo.FW_FUS_AE_E2_SENSOR_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E2_ISP_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E2_ISO,
            m_lastFusAeinfo.FW_FUS_AE_E2_CG_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E3_SHUTTER,
            m_lastFusAeinfo.FW_FUS_AE_E3_SENSOR_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E3_ISP_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_E3_ISO,
            m_lastFusAeinfo.FW_FUS_AE_E3_CG_GAIN,
            m_lastFusAeinfo.FW_FUS_AE_RATIO_E0_E1,
            m_lastFusAeinfo.FW_FUS_AE_RATIO_E0_E2,
            m_lastFusAeinfo.FW_FUS_AE_RATIO_E0_E3,
            m_lastFusAeinfo.FW_FUS_AE_RATIO_E1_E2,
            m_lastFusAeinfo.FW_FUS_AE_RATIO_E1_E3,
            m_lastFusAeinfo.FW_FUS_AE_RATIO_E2_E3);
}

}  // namespace NSIspTuning
