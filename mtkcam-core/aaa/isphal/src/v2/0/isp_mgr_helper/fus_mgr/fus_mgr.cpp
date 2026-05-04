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
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag
#include <assert.h>

#include <isphal/utils/InstanceTemplate.h>
#include <math.h>

// custom
#include <isp_tuning.h>
#include <isp_tuning_custom.h>

#include <fus_interpreter.h>

#include <array>
#include <memory>

#define MY_INST std::weak_ptr<FusMgr>
static std::array<MY_INST, SENSOR_IDX_MAX> gMultiton;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<FusMgr>
FusMgr::
createInstance(MUINT32 const sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);
  if (sensor_idx >= SENSOR_IDX_MAX) {
      MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %d\n",
               __FUNCTION__, sensor_idx);
      return NULL;
  }

  std::shared_ptr<FusMgr> rSingleton =
  gMultiton[sensor_idx].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<FusMgr>(sensor_idx);

    gMultiton[sensor_idx] = rSingleton;

    MTKISPHAL_LOGD(
        "[%s] allocate instance for idx %d, "
        "addr (%p)",
        __FUNCTION__, sensor_idx, rSingleton.get());
  }

  return rSingleton;
}

#if 0
static int fus_log_print(int cond, const char* log_tag,
                         const char* format, ...) {
  int err = 0;
  if (cond) {
      va_list args;
      va_start(args, format);
      err = MTKISPHAL_ALGO_LOG(log_tag, format, args);
      va_end(args);
  }
  return err;
}

MINT32 fus_get_prop(const char* key, MINT32 default_value) {
    return mtk::isphal::GET_PROP(key, default_value);
}
#endif

std::shared_ptr<FusMgr>
FusMgr::
getInstance(MUINT32 const sensor_idx) {
  std::shared_ptr<FusMgr> rSingleton =
    gMultiton[sensor_idx].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    MTKISPHAL_LOGE("[%s] You must create instance before get !!! (%d)\n",
                   __FUNCTION__, sensor_idx);

    return nullptr;
  }
}

FusMgr::FusMgr(MUINT32 const sensor_idx)
    : m_sensor_idx(sensor_idx)
    , mLogEn(0)
    , mAlgoEn(MTRUE)
//    , mOutExif{}
    , m_lastFusAeinfo{}
    , m_lastFusResult{}
    , m_pFusAlgo(nullptr) {
    MBOOL bAlgoBypass = MFALSE;
    getPropInt("vendor.debug.fus_algo.disable", &bAlgoBypass, 0);
    mAlgoEn = !bAlgoBypass;

    if (mAlgoEn) {
        m_pFusAlgo = MTKFUS::createInstance();
    }

    MTKISPHAL_LOGD_IF(1, "[%s()] mAlgoEn(%d), m_pFusAlgo(0x%p), "
                         "sensor_idx(%d)",
                         __FUNCTION__, mAlgoEn, m_pFusAlgo,
                         m_sensor_idx);
}


FusMgr::~FusMgr() {
    MTKISPHAL_LOGD_IF(1, "[%s()] destroyInstance m_pFusAlgo(%p)",
               __FUNCTION__, m_pFusAlgo);

    if (m_pFusAlgo) m_pFusAlgo->destroyInstance();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
FusMgr::
start() {
    getPropInt("vendor.debug.dynamic_fus.log", &mLogEn, 0);

    MTKISPHAL_LOGD_IF(1, "FusMgr[%s()] mAlgoEn(%d), m_pFusAlgo(0x%p), "
                         "sensor_idx(%d)",
                         __FUNCTION__, mAlgoEn, m_pFusAlgo,
                         m_sensor_idx);

    m_lastFusAeinfo = {};
    m_lastFusResult = {};
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
FusMgr::
stop() {
    MTKISPHAL_LOGD_IF(1, "FusMgr[%s()] mAlgoEn(%d), m_pFusAlgo(0x%p), "
                         "sensor_idx(%d)",
                         __FUNCTION__, mAlgoEn, m_pFusAlgo,
                         m_sensor_idx);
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

    m_pFusAlgo->FUS_SetParam(FUS_FEATURE_SET_HDRISO_INFO, &fus_hdriso_input);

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
    FUS_INPUT_STRUCT fus_input ={};

    fus_input.pAEInfo   = &m_lastFusAeinfo;  // Aeinfo from getHDRISO
    fus_input.pNMInfo  = &(fw_db_all.fw_fus_nm);
    fus_input.pNRInfo  = &(fw_db_all.fw_fus_nr);
    fus_input.pMTInfo  = &(fw_db_all.fw_fus);
    fus_input.pCFGInfo = &(fw_db_all.fw_fus_cfg);

int32_t i4max_obc_ofst = 0;

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)

    switch (pCtrl->base->rMapping_Info.eSensorFeature) {
      case ESensorFeature_ms_2exp_se_ne:
        // use R1_obc
        i4max_obc_ofst = pCtrl->hwblock_obc_info[0].ofst.max_ofst;
        break;
      case ESensorFeature_stg_2exp_ne_se:
      case ESensorFeature_ms_2exp_ne_se:
      case ESensorFeature_dcg_2exp_hcg_lcg:
        // use R2_obc
        i4max_obc_ofst = pCtrl->hwblock_obc_info[1].ofst.max_ofst;
        break;
      case ESensorFeature_dcg_3exp_dcg12_sge:
      case ESensorFeature_dcg_3exp_dcg14_sge:
        // use R1_obc
        i4max_obc_ofst = pCtrl->hwblock_obc_info[0].ofst.max_ofst;
        break;
      case ESensorFeature_stg_3exp_ne_me_se:
      case ESensorFeature_dcg_3exp_hcg_lcg_sge:
      case ESensorFeature_dcg_3exp_sge_hcg_lcg:
        // choose the bigger one in R2 & R3
        i4max_obc_ofst =
        (pCtrl->hwblock_obc_info[1].ofst.max_ofst <
            pCtrl->hwblock_obc_info[2].ofst.max_ofst) ?
            pCtrl->hwblock_obc_info[1].ofst.max_ofst :
            pCtrl->hwblock_obc_info[2].ofst.max_ofst;
        break;
      case ESensorFeature_dcg_3exp_sge_dcg12:
      case ESensorFeature_dcg_3exp_sge_dcg14:
        // use R2 obc
        i4max_obc_ofst = pCtrl->hwblock_obc_info[1].ofst.max_ofst;
        break;
      default:
        MTKISPHAL_LOGD_IF((pCtrl->base->u8Id > -1),
           "undefined sensor feature mode (%d)",
           pCtrl->base->rMapping_Info.eSensorFeature);
        break;
    }
#else
    for (int i = 0; i < ctrl->base->hwhdr_info.i4fus_num; i++) {
      if (i4max_obc_ofst > ctrl->hwblock_obc_info[i].ofst.max_ofst) {
        i4max_obc_ofst = ctrl->hwblock_obc_info[i].ofst.max_ofst;
      }
    }
#endif

    fus_input.max_OBC_Value = i4max_obc_ofst;
    fus_input.sensorFeatureMode =
        pCtrl->base->rMapping_Info.eSensorFeature;

    m_pFusAlgo->FUS_SetParam(FUS_FEATURE_SET_FUS_INFO, &fus_input);

    void* p_exif =
        GET_SW_TAG_POINTER(FUS, sizeof(fus_exif_info), pCtrl->pIspSwTags);
    fus_exif_info* pAlgoExif = reinterpret_cast<fus_exif_info*>(p_exif);

    m_pFusAlgo->FUS_SetParam(FUS_FEATURE_SET_FUS_EXIF_INFO_PTR, pAlgoExif);

    m_pFusAlgo->FUS_Main(&m_lastFusResult);

    mtk::isphal::v1_0::pack_fus2reg(&m_lastFusResult, pFUSReg);
}

MVOID
FusMgr::
setAEInfo(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
    m_lastFusAeinfo.FW_FUS_AE_EXP_NUM = pCtrl->base->hwhdr_info.i4fus_num;

    ae_isp_info_t& rAEInfo = pCtrl->base->ae_info;

    m_lastFusAeinfo.FW_FUS_AE_FLICKER_BASE = 60;

    if (m_lastFusAeinfo.FW_FUS_AE_EXP_NUM > 1) {
      if (rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].mode > 0) {
        m_lastFusAeinfo.FW_FUS_AE_NE_SHUTTER =
          rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].exposure_ns;
        m_lastFusAeinfo.FW_FUS_AE_NE_SENSOR_GAIN =
          rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].afe_gain;
        m_lastFusAeinfo.FW_FUS_AE_NE_ISP_GAIN =
          rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].isp_gain;
        m_lastFusAeinfo.FW_FUS_AE_NE_ISO =
          rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].gainRA_x100;
        m_lastFusAeinfo.FW_FUS_AE_NE_CG =
          rAEInfo.calc_table.table[AE_EXP_MODE_NE_T].dcg_gain;
      } else {
        MTKISPHAL_LOGE("FUS Error: FUS_NUM(%d), but AE_EXP Info NE Unvalid",
          pCtrl->base->hwhdr_info.i4fus_num);
      }

      if (rAEInfo.exp_table.table[AE_EXP_MODE_SE_T].mode > 0) {
        m_lastFusAeinfo.FW_FUS_AE_SE_SHUTTER =
          rAEInfo.exp_table.table[AE_EXP_MODE_SE_T].exposure_ns;
        m_lastFusAeinfo.FW_FUS_AE_SE_SENSOR_GAIN =
          rAEInfo.exp_table.table[AE_EXP_MODE_SE_T].afe_gain;
        m_lastFusAeinfo.FW_FUS_AE_SE_ISP_GAIN =
          rAEInfo.exp_table.table[AE_EXP_MODE_SE_T].isp_gain;
        m_lastFusAeinfo.FW_FUS_AE_SE_ISO =
          rAEInfo.exp_table.table[AE_EXP_MODE_SE_T].gainRA_x100;
        m_lastFusAeinfo.FW_FUS_AE_SE_CG =
          rAEInfo.calc_table.table[AE_EXP_MODE_SE_T].dcg_gain;
      } else {
        MTKISPHAL_LOGE("FUS Error: FUS_NUM(%d), but AE_EXP Info SE Unvalid",
          pCtrl->base->hwhdr_info.i4fus_num);
      }

      m_lastFusAeinfo.FW_FUS_AE_RATIO_NE_SE = rAEInfo.calc_table.full_ratio;
    }

    if (m_lastFusAeinfo.FW_FUS_AE_EXP_NUM > 2) {
      if (rAEInfo.exp_table.table[AE_EXP_MODE_ME_T].mode > 0) {
        m_lastFusAeinfo.FW_FUS_AE_ME_SHUTTER =
          rAEInfo.exp_table.table[AE_EXP_MODE_ME_T].exposure_ns;
        m_lastFusAeinfo.FW_FUS_AE_ME_SENSOR_GAIN =
          rAEInfo.exp_table.table[AE_EXP_MODE_ME_T].afe_gain;
        m_lastFusAeinfo.FW_FUS_AE_ME_ISP_GAIN =
          rAEInfo.exp_table.table[AE_EXP_MODE_ME_T].isp_gain;
        m_lastFusAeinfo.FW_FUS_AE_ME_ISO =
          rAEInfo.exp_table.table[AE_EXP_MODE_ME_T].gainRA_x100;
        m_lastFusAeinfo.FW_FUS_AE_ME_CG =
          rAEInfo.calc_table.table[AE_EXP_MODE_ME_T].dcg_gain;
      } else {
        MTKISPHAL_LOGE("FUS Error: FUS_NUM(%d), but AE_EXP Info ME Unvalid",
          pCtrl->base->hwhdr_info.i4fus_num);
      }

      if (rAEInfo.calc_table.table[AE_EXP_MODE_NE_T].mode > 0) {
        m_lastFusAeinfo.FW_FUS_AE_RATIO_NE_ME =
          rAEInfo.calc_table.table[AE_EXP_MODE_NE_T].ratio;
      } else {
        MTKISPHAL_LOGE("FUS Error: FUS_NUM(%d), but AE_CALC Info NE Unvalid",
          pCtrl->base->hwhdr_info.i4fus_num);
      }

      if (rAEInfo.calc_table.table[AE_EXP_MODE_ME_T].mode > 0) {
        m_lastFusAeinfo.FW_FUS_AE_RATIO_ME_SE =
          rAEInfo.calc_table.table[AE_EXP_MODE_ME_T].ratio;
      } else {
        MTKISPHAL_LOGE("FUS Error: FUS_NUM(%d), but AE_CALC Info ME Unvalid",
          pCtrl->base->hwhdr_info.i4fus_num);
      }
    }
}


MVOID
FusMgr::
printAEInfo(ae_isp_info_t const & rAEInfo, const char* username) {
}

MVOID
FusMgr::
printInfo() const {
}

}  // namespace NSIspTuning
