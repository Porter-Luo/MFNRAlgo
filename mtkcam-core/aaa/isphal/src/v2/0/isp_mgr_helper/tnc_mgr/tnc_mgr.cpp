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
#define LOG_TAG "tnc_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <tnc_mgr/tnc_mgr.h>

// utils
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <assert.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag
#include <algo_aosp_util.h>  // algo aosp utils

// CAT Log
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>  // UserSettingTnc

#include <isphal/utils/InstanceTemplate.h>
#include <math.h>

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <isp_tuning_custom.h>
#include <camera_custom_fisheye.h>

#include <tnc_interpreter.h>

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <array>
#include <memory>
#include <utility>
#include <unordered_map>

#include "mtkcam-impl/utils/std/TracePlatform.h"  // CAM_TRACE_NAME

struct TNC_VLD {
  std::mutex valid_lock;
  bool algoValid;
};

#define MY_INST std::weak_ptr<TncMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
    std::size_t operator() (const myIns &ins) const {
        return ins.first ^ ins.second;
    }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonTncMgr;
static std::unordered_map<myIns, TNC_VLD, my_hash> gAlgoValid;

static std::mutex g_multiton_lock;
static std::mutex g_valid_lock;


namespace NSIspTuning {

std::shared_ptr<TncMgr>
TncMgr::createInstance(
  MUINT32 const sensor_idx, uint64_t const user_id,
  std::shared_ptr<NSIspTuning::IspTuningCustom> isp_tuning_custom) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  if (sensor_idx >= SENSOR_IDX_MAX) {
    MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %u\n", __FUNCTION__,
                   sensor_idx);
    return NULL;
  }

  std::shared_ptr<TncMgr> rSingleton =
    gMultitonTncMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<TncMgr>(
      sensor_idx, user_id, isp_tuning_custom);

    gMultitonTncMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    MTKISPHAL_LOGD(
        "[%s] allocate instance for idx %u, "
        "user id %llu, addr (%p)",
        __FUNCTION__, sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<TncMgr>
TncMgr::getInstance(MUINT32 const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<TncMgr> rSingleton =
    gMultitonTncMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    MTKISPHAL_LOGE("[%s] You must create instance before get !!! (%u, %llu)\n",
                   __FUNCTION__, sensor_idx, user_id);

    return nullptr;
  }
}

TncMgr::TncMgr(MUINT32 const sensor_idx,
               uint64_t const user_id,
               std::shared_ptr<NSIspTuning::IspTuningCustom> isp_tuning_custom)
    : m_sensor_idx(sensor_idx),
      m_user_id(user_id),
      mLogEn(0),
      m_PrvIdx(0),
      mEnv{},
      mInit{},
      //    , mLast_TNCInfo{}
      mInputInfo{},
      mAlgoOuput{},
      mTNCGainCurve{},
      mTNCSInput{},
      mTNCSOutput{},
      mOutExif{},
      mLast_AEInfo{},
      mTNC_DumpBuf{},
      m_rToneGain{},
      // Color Part
      mColorVer(0),
      m_bSmoothColor_FirstTimeBoot(MTRUE),
      m_Color_Prv_Swreg{},
      m_bFishEye_Support(MFALSE),
      m_bDebugFishEye_En(MFALSE),
      m_ispTuningCustom(isp_tuning_custom) {
#if 0
    static_assert((sizeof(DUAL_TNC_SYNC_INFO_T) ==
                   sizeof(tnc_multicam_sync_info)),
                  "DUAL_TNC_SYNC_INFO_T size error");
    static_assert((sizeof(NSIspExifDebug::IspTncInfo) ==
                   sizeof(exif_info)),
                  "IspTncInfo size error");
#endif


  static_assert(sizeof(tnc_gain_data_info::gtm_curve_y) ==
    sizeof(mtk::isphal::v1_0::IspPerframeControl::_tnc_info::gtm_curve),
    "algo struct not sync: TNC_GTM_LFTC_Y(Algo) v.s. gtm_curve(Ctrl)");

  static_assert(sizeof(tnc_main_out) ==
    sizeof(TNC_HISTORY_T::algo_out),
    "algo struct not sync: tnc_main_out v.s. TNC_HISTORY_T::algo_out");

  getPropInt("vendor.debug.dynamic_tnc.log", &mLogEn, 0);
#ifdef FISHEYE_SUPPORT
  m_bFishEye_Support = MTRUE;
#endif
  m_bDebugFishEye_En = get_fisheye_enable();

  // Algo Log Pointer
  mInit.print = &algo_log_print;
  mInit.print_logi = &algo_logi_print;
  mInit.get_prop = &GET_PROP_AOSP;
  mInit.set_prop = &SET_PROP_AOSP;

  // plstform digit
  mInit.platform = PLATFORM_NUM;

  // Algo instance
  TNC_VLD* valid_singlton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_valid_lock);

    valid_singlton = &gAlgoValid[std::make_pair(m_sensor_idx, m_user_id)];
  }

  {
    std::lock_guard<std::mutex> lock(valid_singlton->valid_lock);

    valid_singlton->algoValid
      = tnc_init(m_sensor_idx, m_user_id,
          (struct tnc_init_info*)&mInit, sizeof(decltype(mInit)));
  }
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
  memset(&m_SmoothColor_Prv_Reg, 0, sizeof(mtk_img_uapi_regmap_raw_tnc));
#else
  memset(&m_SmoothColor_Prv, 0, sizeof(ISP_NVRAM_TNC_T));
#endif
  memset(&m_Color_Prv_Swreg, 0, sizeof(ISP_COLOR_SWREG_PREV_STRUCT));

  {
    std::lock_guard<std::mutex> lock(valid_singlton->valid_lock);

    MTKISPHAL_LOGD_IF(1,
                      "[%s()] AlgoValid(%d), sensor_idx(%u), user_id(%lu), "
                      "platform(%d)",
                      __FUNCTION__,
                      valid_singlton->algoValid,
                      m_sensor_idx, m_user_id,
                      PLATFORM_NUM);
  }
}

TncMgr::~TncMgr() {
  TNC_VLD* valid_singlton = nullptr;

  {
    std::lock_guard<std::mutex> lock(g_valid_lock);

    valid_singlton = &gAlgoValid[std::make_pair(m_sensor_idx, m_user_id)];
  }

  {
    std::lock_guard<std::mutex> lock(valid_singlton->valid_lock);

    if (valid_singlton->algoValid) {
      valid_singlton->algoValid =
        !tnc_delete(m_sensor_idx, m_user_id);
    }

    MTKISPHAL_LOGD_IF(1,
                    "[%s()]- AlgoValid(%d), sensor_idx(%u), user_id(%lu)",
                    __FUNCTION__,
                    valid_singlton->algoValid,
                    m_sensor_idx, m_user_id);
  }
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MVOID
TncMgr::fwAlgoCalculate_TNCS(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                             bool bRGBbin,
                             mtk_img_uapi_regmap_raw_tncs* pTNCS_Reg,
                             mtk_img_uapi_tncs_param_prot* pTNCS_Param) {
  AAA_TRACE_D("fwAlgoCalculate_TNCS");

  TNC_VLD* valid_singlton = nullptr;

  {
    std::lock_guard<std::mutex> lock(g_valid_lock);

    valid_singlton = &gAlgoValid[std::make_pair(m_sensor_idx, m_user_id)];
  }

  MTKISPHAL_LOGD_IF(mLogEn, "[%s()] SensorIdx(%u), UserId(%llu),"
                            "FrmId(%lu), Feature(%d), Stage(%d)",
    __FUNCTION__,
    m_sensor_idx,
    m_user_id,
    pCtrl->base->u8Id,
    pCtrl->base_imgsys->rMapping_Info.eFeature,
    pCtrl->base_imgsys->rMapping_Info.eStage);

  {
    std::lock_guard<std::mutex> lock(valid_singlton->valid_lock);

    if (valid_singlton->algoValid &&
        (pCtrl->base_imgsys->tncs_info.bValid ||
         pCtrl->base_imgsys->mock_imgsys)) {
        memset(&mTNCSInput, 0, sizeof(tncs_main_in));

        mEnv.db_action = pCtrl->base_imgsys->rMapping_Info.eAction;
        mEnv.db_app = pCtrl->base_imgsys->rMapping_Info.eApp;
        mEnv.db_cameraModule = pCtrl->base_imgsys->rMapping_Info.eCameraModule;
        mEnv.db_custom = pCtrl->base_imgsys->rMapping_Info.eCustom;
        mEnv.db_customFeature =
            pCtrl->base_imgsys->rMapping_Info.eCustomFeature;
        mEnv.db_feature = pCtrl->base_imgsys->rMapping_Info.eFeature;
        mEnv.db_flash = pCtrl->base_imgsys->rMapping_Info.eFlash;
        mEnv.db_flashDevice = 0;
        mEnv.db_project = pCtrl->base_imgsys->rMapping_Info.eProject;
        mEnv.db_sensor = pCtrl->base->i4_sensor_id;
        mEnv.db_sensorFeature =
            pCtrl->base_imgsys->rMapping_Info.eSensorFeature;
        mEnv.db_sensorMode =
            pCtrl->base_imgsys->rMapping_Info.eSensorMode;
        mEnv.db_YUVSize = pCtrl->base_imgsys->rMapping_Info.eYUVSize;
        mEnv.db_zoom = pCtrl->base_imgsys->rMapping_Info.eZoom;
        mEnv.db_standard = pCtrl->base_imgsys->rMapping_Info.eStandard;
        mEnv.db_stage = pCtrl->base_imgsys->rMapping_Info.eStage;

        tnc_ctrl(m_sensor_idx, m_user_id,
                 TNC_SET_ENV_INFO, &mEnv, sizeof(decltype(mEnv)), NULL, 0);

        mTNCSInput.crop_info.crop_window.x_width =
            (pCtrl->base_imgsys->tncs_info.tncs_in_cropinfo.size()).width();
        mTNCSInput.crop_info.crop_window.y_height =
            (pCtrl->base_imgsys->tncs_info.tncs_in_cropinfo.size()).height();
        mTNCSInput.crop_info.crop_window.x_start =
            (pCtrl->base_imgsys->tncs_info.tncs_in_cropinfo.pos()).x();
        mTNCSInput.crop_info.crop_window.y_start =
            (pCtrl->base_imgsys->tncs_info.tncs_in_cropinfo.pos()).y();

        mTNCSInput.crop_info.tnc_width =
            pCtrl->base_imgsys->tncs_info.target_tnc_size.width();
        mTNCSInput.crop_info.tnc_height =
            pCtrl->base_imgsys->tncs_info.target_tnc_size.height();

        mTNCSInput.crop_info.tncs_width =
            pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.width();
        mTNCSInput.crop_info.tncs_height =
            pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.height();

        mTNCSInput.crop_info.tg_width =
            pCtrl->base->rCropRzInfo.sTGout.width();
        mTNCSInput.crop_info.tg_height =
            pCtrl->base->rCropRzInfo.sTGout.height();

        mTNCSInput.tncs_rgbbin_enable = bRGBbin;

        if (m_bFishEye_Support || m_bDebugFishEye_En) {
            m_ispTuningCustom->getFisheyeROI(
                                  mTNCSInput.crop_info.custom_window.x_width,
                                  mTNCSInput.crop_info.custom_window.y_height,
                                  mTNCSInput.crop_info.custom_window.x_start,
                                  mTNCSInput.crop_info.custom_window.y_start,
                                  eFisheye_ROI_for_TR_TNCS);
            MTKISPHAL_LOGD_IF(mLogEn, "[%s()] TNCS Custom ROI (for fisheye): "
                              "OFST(%d, %d), Size(%d, %d)",
                              __FUNCTION__,
                              mTNCSInput.crop_info.custom_window.x_start,
                              mTNCSInput.crop_info.custom_window.y_start,
                              mTNCSInput.crop_info.custom_window.x_width,
                              mTNCSInput.crop_info.custom_window.y_height);
        }

        MTKISPHAL_LOGD_IF(mLogEn,
            "[%s()] TNCS ROI Info OFST(%d, %d), Size(%d, %d), TNCS In(%d, %d), "
            "Guess TNC In(%d, %d), TG Size (%d, %d)",
            __FUNCTION__,
            mTNCSInput.crop_info.crop_window.x_start,
            mTNCSInput.crop_info.crop_window.y_start,
            mTNCSInput.crop_info.crop_window.x_width,
            mTNCSInput.crop_info.crop_window.y_height,
            mTNCSInput.crop_info.tncs_width,
            mTNCSInput.crop_info.tncs_height,
            mTNCSInput.crop_info.tnc_width,
            mTNCSInput.crop_info.tnc_height,
            mTNCSInput.crop_info.tg_width,
            mTNCSInput.crop_info.tg_height);

        mTNCSInput.isp_request_num = pCtrl->base->u8Id;

        setAEInfo(mTNCSInput.ae_info, pCtrl);

        setFDInfo(mTNCSInput.fd_info, pCtrl->base_imgsys->rFdInfo_p2Domain);

        mTNCSInput.mock_mode_enable = pCtrl->base_imgsys->mock_imgsys;

        CAT_LOGD("[CAT][ISP] TNCS_ReqID:%lu AE_ReqID:%d FDInfo_ReqNo:%d "
                 "TNC_Target_W:%lu TNC_Target_H:%lu",
                 pCtrl->base->u8Id,
                 pCtrl->base->ae_info.isp_data.u4RequestNum,
                 pCtrl->base_imgsys->rFdInfo_p2Domain.FD_magicNo,
                 pCtrl->base_imgsys->tncs_info.target_tnc_size.width(),
                 pCtrl->base_imgsys->tncs_info.target_tnc_size.height());

        tncs_main(m_sensor_idx, m_user_id,
                  &mTNCSInput, sizeof(decltype(mTNCSInput)),
                  &mTNCSOutput, sizeof(decltype(mTNCSOutput)));
        // Algo 2 HW Reg
        mtk::isphal::v1_0::pack_tncs2reg(&mTNCSOutput, pTNCS_Reg, pTNCS_Param);

    } else {
        MTKISPHAL_LOGD_IF(mLogEn,
            "[%s()] Bypass Calculate TNCS, AlgoValid(%d),"
            "CropInfo Valid(%d)",
            __FUNCTION__,
            valid_singlton->algoValid,
            pCtrl->base_imgsys->tncs_info.bValid);
    }
  }

  AAA_TRACE_END_D;
}

MVOID
TncMgr::fwAlgoCalculate_TNC(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  AAA_TRACE_D("fwAlgoCalculate_TNC");

  TNC_VLD* valid_singlton = nullptr;

  {
    std::lock_guard<std::mutex> lock(g_valid_lock);

    valid_singlton = &gAlgoValid[std::make_pair(m_sensor_idx, m_user_id)];
  }

  MTKISPHAL_LOGD_IF(mLogEn, "[%s()] SensorIdx(%u), UserId(%llu),"
                            "FrmId(%lu), Feature(%d), Stage(%d)",
    __FUNCTION__,
    m_sensor_idx,
    m_user_id,
    pCtrl->base->u8Id,
    pCtrl->base_imgsys->rMapping_Info.eFeature,
    pCtrl->base_imgsys->rMapping_Info.eStage);

  {
    std::lock_guard<std::mutex> lock(valid_singlton->valid_lock);

  if (valid_singlton->algoValid) {
    memset(&mInputInfo, 0, sizeof(tnc_main_in));

    mEnv.db_action = pCtrl->base_imgsys->rMapping_Info.eAction;
    mEnv.db_app = pCtrl->base_imgsys->rMapping_Info.eApp;
    mEnv.db_cameraModule = pCtrl->base_imgsys->rMapping_Info.eCameraModule;
    mEnv.db_custom = pCtrl->base_imgsys->rMapping_Info.eCustom;
    mEnv.db_customFeature =
        pCtrl->base_imgsys->rMapping_Info.eCustomFeature;
    mEnv.db_feature = pCtrl->base_imgsys->rMapping_Info.eFeature;
    mEnv.db_flash = pCtrl->base_imgsys->rMapping_Info.eFlash;
    mEnv.db_flashDevice = 0;
    mEnv.db_project = pCtrl->base_imgsys->rMapping_Info.eProject;
    mEnv.db_sensor = pCtrl->base->i4_sensor_id;
    mEnv.db_sensorFeature =
        pCtrl->base_imgsys->rMapping_Info.eSensorFeature;
    mEnv.db_sensorMode = pCtrl->base_imgsys->rMapping_Info.eSensorMode;
    mEnv.db_YUVSize = pCtrl->base_imgsys->rMapping_Info.eYUVSize;
    mEnv.db_zoom = pCtrl->base_imgsys->rMapping_Info.eZoom;
    mEnv.db_standard = pCtrl->base_imgsys->rMapping_Info.eStandard;
    mEnv.db_stage = pCtrl->base_imgsys->rMapping_Info.eStage;

    tnc_ctrl(m_sensor_idx, m_user_id,
             TNC_SET_ENV_INFO, &mEnv, sizeof(decltype(mEnv)), NULL, 0);

    // sync info
    if (pCtrl->base->vsdof_enable) {
      struct tnc_sync_info mSync;
      mSync.is_slave = pCtrl->base->rP1SyncInfo.slave_p1;
      mSync.master_cam_id = pCtrl->base->rP1SyncInfo.master_sensor_idx;
      mSync.master_user_id = m_user_id;

      // set tnc sync info
      tnc_ctrl(m_sensor_idx, m_user_id,
               TNC_SET_SYNC_INFO, &mSync, sizeof(decltype(mSync)), NULL, 0);
    }

    mInputInfo.tncso_info.tncsho =
        reinterpret_cast<uint8_t*>(pCtrl->tnc_static_info.buf_tncsho.getVa());
    mInputInfo.tncso_info.tncso =
        reinterpret_cast<uint16_t*>(pCtrl->tnc_static_info.buf_tncso.getVa());
    mInputInfo.tncso_info.tncsbo =
        reinterpret_cast<int32_t*>(pCtrl->tnc_static_info.buf_tncsbo.getVa());

    // Get TNCS Algo Info
    mInputInfo.tncso_info.slm_wd = pCtrl->tnc_static_info.tncso_size.width();
    mInputInfo.tncso_info.slm_ht = pCtrl->tnc_static_info.tncso_size.height();
    mInputInfo.tncso_info.bce_x_blk_num =
      pCtrl->tnc_static_info.bces_block_num.width();
    mInputInfo.tncso_info.bce_y_blk_num =
      pCtrl->tnc_static_info.bces_block_num.height();

    if (pCtrl->base_imgsys->tnc_roi.bValid) {
        mInputInfo.crop_info.crop_window.x_width =
            (pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.size()).width();
        mInputInfo.crop_info.crop_window.y_height =
            (pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.size()).height();
        mInputInfo.crop_info.crop_window.x_start =
            (pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.pos()).x();
        mInputInfo.crop_info.crop_window.y_start =
            (pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.pos()).y();
    }

    if (m_bFishEye_Support || m_bDebugFishEye_En) {
        m_ispTuningCustom->getFisheyeROI(
                                mInputInfo.crop_info.custom_window.x_width,
                                mInputInfo.crop_info.custom_window.y_height,
                                mInputInfo.crop_info.custom_window.x_start,
                                mInputInfo.crop_info.custom_window.y_start,
                                eFisheye_ROI_for_P2_TNC);
        MTKISPHAL_LOGD_IF(mLogEn, "[%s()] TNC Custom ROI (for fisheye): "
                          "OFST(%d, %d), Size(%d, %d)",
                          __FUNCTION__,
                          mInputInfo.crop_info.custom_window.x_start,
                          mInputInfo.crop_info.custom_window.y_start,
                          mInputInfo.crop_info.custom_window.x_width,
                          mInputInfo.crop_info.custom_window.y_height);
    }

    mInputInfo.pipe_info = pCtrl->base->ae_info.pipe_info.data();
    mInputInfo.pipe_info_size = sizeof(pCtrl->base->ae_info.pipe_info);
    MTKISPHAL_LOGD_IF(mLogEn, "[%s()][SensorIdx:%u][Frame:%lu] "
                      "AE PIPE INFO (addr:%p, size:%lu)",
                      __FUNCTION__, m_sensor_idx, pCtrl->base->u8Id,
                      pCtrl->base->ae_info.pipe_info.data(),
                      sizeof(pCtrl->base->ae_info.pipe_info));
    setAEInfo(mInputInfo.ae_info, pCtrl);

    // new ae info request (can't put in tnc_ae_info for foward compatible)
    mInputInfo.ae_face_y = pCtrl->base->ae_info.isp_data.i4Crnt_FDY;
    memcpy(mInputInfo.ae_face_v, pCtrl->base->ae_info.isp_data.u4AE_Face_v,
           sizeof(mInputInfo.ae_face_v));
    memcpy(mInputInfo.ae_face_h_v, pCtrl->base->ae_info.isp_data.u4AE_Face_H_v,
           sizeof(mInputInfo.ae_face_h_v));
    memcpy(mInputInfo.ae_face_l_v, pCtrl->base->ae_info.isp_data.u4AE_Face_L_v,
           sizeof(mInputInfo.ae_face_l_v));

    setFDInfo(mInputInfo.fd_info, pCtrl->base_imgsys->rFdInfo_p2Domain);

    mInputInfo.mock_mode_enable = pCtrl->base_imgsys->mock_imgsys;

    mInputInfo.gma_type = pCtrl->base->ggm_info.gma_type;

    mInputInfo.is_capture =
        (pCtrl->base_imgsys->rMapping_Info.eAction == EAction_Capture);

    // tnr frame idx for checking if is first frame
    mInputInfo.tnr_frame_no =
        pCtrl->base_imgsys->tnr_fw_config.frameIndex;

    CAT_LOGD("[CAT][ISP] TNCS_ReqID:%lu AE_ReqID:%d FDInfo_ReqNo:%d "
             "TNC_Real_W:%lu TNC_Real_H:%lu",
             pCtrl->base->u8Id,
             pCtrl->base->ae_info.isp_data.u4RequestNum,
             pCtrl->base->rFdInfo.FD_magicNo,
             pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.width(),
             pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.height());

    // MSTM (AI-Shutter 2.0) Info
    if (pCtrl->userSettingTnc) {
        mtk::isphal::UserSettingTnc* pUserTnc =
            reinterpret_cast<mtk::isphal::UserSettingTnc*>(
                pCtrl->userSettingTnc);
        tnc_ctrl(m_sensor_idx, m_user_id, TNC_SET_MSTM_INFO,
            pUserTnc->aishutter2_info, pUserTnc->aishutter2_info_size, NULL, 0);
        MTKISPHAL_LOGD_IF(mLogEn,
            "[%s()] Enter AI-Shutter 2.0 MSTM Flow(%p, %d)",
            __FUNCTION__,
            pUserTnc->aishutter2_info,
            pUserTnc->aishutter2_info_size);
    }

    // P2_In = Warpping_Out @ F0 Stage
    int* warpX = reinterpret_cast<int*>(pCtrl->warp_map_x.getVa());
    int* warpY = reinterpret_cast<int*>(pCtrl->warp_map_y.getVa());
    bool flagwarp = (warpX && warpY)  ? true: false;

    mInputInfo.crop_info.tnc_width =
          (pCtrl->base_imgsys->rMapping_Info.eAction == EAction_Capture) ?
          // Capture Case.
          pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.width():
          // Other Case. Use F0 Size in IDI Stage
          ((flagwarp == true) ?
            // inline warping
            pCtrl->base_imgsys->rWarpingInfo.CRT_CROP_WD:
            // non in line, Before warping Size = F0 P2 in Size
            pCtrl->base_imgsys->rCropRzInfo.rP1_OutSize.width());

    mInputInfo.crop_info.tnc_height =
          (pCtrl->base_imgsys->rMapping_Info.eAction == EAction_Capture) ?
          // Capture Case.
          pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.height():
          // Other Case. Use F0 Size in IDI Stage
          ((flagwarp == true) ?
            // inline warping
            pCtrl->base_imgsys->rWarpingInfo.CRT_CROP_HT:
            // non in line, Before warping Size = F0 P2 in Size
            pCtrl->base_imgsys->rCropRzInfo.rP1_OutSize.height());

    MTKISPHAL_LOGD_IF(mLogEn,
        "[%s()] Stage(%d), Action(%d), TNC_IN (%d,%d), ROI VALID (%d), "
        "TNC ROI Info OFST(%d, %d), Size(%d, %d)",
        __FUNCTION__,
        pCtrl->base_imgsys->rMapping_Info.eStage,
        pCtrl->base_imgsys->rMapping_Info.eAction,
        mInputInfo.crop_info.tnc_width,
        mInputInfo.crop_info.tnc_height,
        pCtrl->base_imgsys->tnc_roi.bValid,
        mInputInfo.crop_info.crop_window.x_start,
        mInputInfo.crop_info.crop_window.y_start,
        mInputInfo.crop_info.crop_window.x_width,
        mInputInfo.crop_info.crop_window.y_height);

    tnc_main(m_sensor_idx, m_user_id,
             &mInputInfo, sizeof(decltype(mInputInfo)),
             &mAlgoOuput, sizeof(decltype(mAlgoOuput)));

    tnc_ctrl(m_sensor_idx, m_user_id,
             TNC_GET_TNC_GAIN_DATA, NULL, 0, &mTNCGainCurve,
             sizeof(tnc_gain_data_info));

    Smooth_TONEGAIN(reinterpret_cast<void*>(&mTNCGainCurve), m_rToneGain);

    MTKISPHAL_LOGD_IF(mLogEn,
                     "[%s()]HistoryInfo TNCSO(%d, %d), TNCSBO BLK(%d, %d)"
                     "BCE CURVE BLK(%d, %d)",
        __FUNCTION__,
        mInputInfo.tncso_info.slm_wd,
        mInputInfo.tncso_info.slm_ht,
        mInputInfo.tncso_info.bce_x_blk_num,
        mInputInfo.tncso_info.bce_y_blk_num,
        mAlgoOuput.bces_blk_x_num,
        mAlgoOuput.bces_blk_y_num);

    void* p_exif =
        GET_SW_TAG_POINTER(TNC, sizeof(tnc_exif_info), pCtrl->pIspSwTags);

    tnc_exif_info* pAlgoExif = reinterpret_cast<tnc_exif_info*>(p_exif);

    tnc_ctrl(m_sensor_idx, m_user_id,
             TNC_GET_EXIF_INFO, NULL, 0, pAlgoExif,
             sizeof(tnc_exif_info));

    // dump tncs
    dumpTNC_Statistic((uint32_t)eModule::kTNCSO_T1, pCtrl);
    dumpTNC_Statistic((uint32_t)eModule::kTNCSBO_T1, pCtrl);
    dumpTNC_Statistic((uint32_t)eModule::kTNCSHO_T1, pCtrl);
    dumpTNC_Statistic((uint32_t)eModule::kTNCSYO_T1, pCtrl);

    // dump Algo Data
    dumpTNC_Statistic((uint32_t)eModule::kTNC_OUT, pCtrl);

  } else {
    MTKISPHAL_LOGE("[%s()] Bypass Calculate TNC, AlgoValid(%d)",
          __FUNCTION__,
          valid_singlton->algoValid);
  }
  }

  AAA_TRACE_END_D;
}


MVOID
TncMgr::AlgoTranslation(void* pToneResult,
                              mtk_img_uapi_regmap_raw_tnc* pTNC_Reg) {
    mtk::isphal::v1_0::pack_tnc2reg(
        reinterpret_cast<tnc_main_out*>(pToneResult),
        pTNC_Reg);
}

MVOID
TncMgr::getLatest_ToneResult(void* pToneResult) {
  memcpy(pToneResult, &mAlgoOuput,
         sizeof(tnc_main_out));
}

MVOID
TncMgr::getGTM_Curve(int32_t* pGTM_Curve) {
    memcpy(pGTM_Curve, &(mTNCGainCurve.gtm_curve_y[0]),
          sizeof(tnc_gain_data_info::gtm_curve_y));
}

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
MVOID
TncMgr::fwAlgoCalculateCOLOR(
    mtk::isphal::v1_0::IspBlockControl* pCtrl,
    MUINT32 u4TNC_C3D_EN,    // C3D enable
    MUINT32 u4TNC_LMC_EN,    // LMC enable
    MUINT32 u4TNC_COLOR_EN,  // Color3.0 enable
    ISP_COLOW_FW_FUNCTION_DB_PARAM_T& color_hw_param,
    mtk_img_uapi_regmap_raw_tnc* p_reg) {
    // SmoothCOLOR output: write to TNC HW
  Color_Info rColorInfo = {};
  mtk::isphal::CAMERA_TUNING_FD_INFO_T _fd_info = {};
  memcpy(static_cast<void*>(&_fd_info), &pCtrl->base_imgsys->rFdInfo_p2Domain,
         sizeof(mtk::isphal::CAMERA_TUNING_FD_INFO_T));

  rColorInfo.RealLV = pCtrl->base->ae_info.isp_data.i4RealLightValue_x10;
  rColorInfo.AWB_NoPrefGain[0] = pCtrl->base->awb_info.awbgain_nopref.i4R;
  rColorInfo.AWB_NoPrefGain[1] = pCtrl->base->awb_info.awbgain_nopref.i4G;
  rColorInfo.AWB_NoPrefGain[2] = pCtrl->base->awb_info.awbgain_nopref.i4B;
  rColorInfo.NoPrefCCT = pCtrl->base->awb_info.cct;
  rColorInfo.stat_ratio = pCtrl->base->awb_info.sat_ratio;
  rColorInfo.u4TNC_C3D_EN = u4TNC_C3D_EN;
  rColorInfo.u4TNC_LMC_EN = u4TNC_LMC_EN;
  rColorInfo.u4TNC_COLOR_EN = u4TNC_COLOR_EN;
  rColorInfo.u4frameid = static_cast<uint32_t>(pCtrl->base->u8Id);

  void* p_exif =
      GET_SW_TAG_POINTER(COLOR, sizeof(COLOR_EXIF_INFO), pCtrl->pIspSwTags);

  COLOR_EXIF_INFO* pAlgoExif = reinterpret_cast<COLOR_EXIF_INFO*>(p_exif);

  CAT_LOGD("[CAT][ISP] Color_ReqID:%lu NEED_EXIF:%d",
           pCtrl->base->u8Id,
           pAlgoExif ? 1 : 0);

  SmoothCOLOR_DB_2MODE(
      pCtrl->base_imgsys->is_capture, color_hw_param.u4UpperCT,
      color_hw_param.u4LowerCT,
      color_hw_param.i4UpperLV, color_hw_param.i4LowerLV,
      rColorInfo, _fd_info,
      color_hw_param.PARAM_LL, color_hw_param.PARAM_LU, color_hw_param.PARAM_UL,
      color_hw_param.PARAM_UU,
      reinterpret_cast<const isp_colorparam_Param*>(color_hw_param.Para_Color),
      p_reg,
      m_bSmoothColor_FirstTimeBoot, &m_SmoothColor_Prv_Reg,
      pAlgoExif, &m_Color_Prv_Swreg);
}
#else
MVOID
TncMgr::fwAlgoCalculateCOLOR(
    mtk::isphal::v1_0::IspBlockControl* pCtrl,
    MUINT32 u4TNC_C3D_EN,    // C3D enable
    MUINT32 u4TNC_LMC_EN,    // LMC enable
    MUINT32 u4TNC_COLOR_EN,  // Color3.0 enable
    ISP_COLOW_FW_FUNCTION_DB_PARAM_T& color_hw_param,
    ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL,  // SmoothCOLOR output: write to TNC HW
    MUINT32& rTNC_GGM_BEFORE_C3D) {
  Color_Info rColorInfo = {};
  mtk::isphal::CAMERA_TUNING_FD_INFO_T _fd_info = {};
  memcpy(static_cast<void*>(&_fd_info), &pCtrl->base->rFdInfo,
         sizeof(mtk::isphal::CAMERA_TUNING_FD_INFO_T));

  rColorInfo.RealLV = pCtrl->base->ae_info.isp_data.i4RealLightValue_x10;
  rColorInfo.AWB_NoPrefGain[0] = pCtrl->base->awb_info.awbgain_nopref.i4R;
  rColorInfo.AWB_NoPrefGain[1] = pCtrl->base->awb_info.awbgain_nopref.i4G;
  rColorInfo.AWB_NoPrefGain[2] = pCtrl->base->awb_info.awbgain_nopref.i4B;
  rColorInfo.NoPrefCCT = pCtrl->base->awb_info.cct;
  rColorInfo.stat_ratio = pCtrl->base->awb_info.sat_ratio;
  rColorInfo.u4TNC_C3D_EN = u4TNC_C3D_EN;
  rColorInfo.u4TNC_LMC_EN = u4TNC_LMC_EN;
  rColorInfo.u4TNC_COLOR_EN = u4TNC_COLOR_EN;

  void* p_exif =
      GET_SW_TAG_POINTER(COLOR, sizeof(COLOR_EXIF_INFO), pCtrl->pIspSwTags);

  COLOR_EXIF_INFO* pAlgoExif = reinterpret_cast<COLOR_EXIF_INFO*>(p_exif);

  CAT_LOGD("[CAT][ISP] Color_ReqID:%lu GGM_BEFORE_C3D:%d NEED_EXIF:%d",
           pCtrl->base->u8Id,
           rTNC_GGM_BEFORE_C3D,
           pAlgoExif ? 1 : 0);
  SmoothCOLOR_DB(
      pCtrl->base_imgsys->is_capture, color_hw_param.u4UpperCT,
      color_hw_param.u4LowerCT,
      color_hw_param.i4UpperLV, color_hw_param.i4LowerLV,
      rColorInfo, _fd_info,
      color_hw_param.PARAM_LL, color_hw_param.PARAM_LU, color_hw_param.PARAM_UL,
      color_hw_param.PARAM_UU,
      reinterpret_cast<const isp_colorparam_Param*>(color_hw_param.Para_Color),
      rSmoothCOLOR_TBL,
      rTNC_GGM_BEFORE_C3D, mColorVer,
      m_bSmoothColor_FirstTimeBoot, m_SmoothColor_Prv,
      pAlgoExif);
}
#endif

MVOID TncMgr::setAEInfo(struct tnc_ae_info& ae_info,
                          mtk::isphal::v1_0::IspBlockControl* pCtrl) {
    ae_info.iso =
        pCtrl->base->isp_iso_info[mtk::isphal::v1_0::kAfterFUS].isp_iso_value;

    ae_info.ae_request_num = pCtrl->base->ae_info.isp_data.u4RequestNum;
    ae_info.ae_magic_num = pCtrl->base->ae_info.isp_data.u4MagicNumber;
    ae_info.lv = pCtrl->base->ae_info.isp_data.i4RealLightValue_x10;

    // For face lce
    ae_info.u4FaceAEStable = pCtrl->base->ae_info.isp_data.u4FaceAEStable;
    ae_info.u4MeterFDTarget = pCtrl->base->ae_info.isp_data.u4MeterFDTarget;
    ae_info.u4MeterFDLinkTarget =
        pCtrl->base->ae_info.isp_data.u4MeterFDLinkTarget;
    // ae_info.u4FDProb = pCtrl->base->ae_info.isp_data. ;
    ae_info.face_num = pCtrl->base->ae_info.isp_data.u4FaceNum;
    ae_info.face_max_gain = pCtrl->base->ae_info.isp_data.u4MaxGain;
    ae_info.bFaceAELCELinkEnable =
        pCtrl->base->ae_info.isp_data.bFaceAELCELinkEnable;

    // For face AE-LCE link smooth
    ae_info.bEnableFaceAE = pCtrl->base->ae_info.isp_data.bEnableFaceAE;
    ae_info.u4FaceState = pCtrl->base->ae_info.isp_data.uFaceState;
    ae_info.u4FaceRobustCnt = pCtrl->base->ae_info.isp_data.u4FaceRobustCnt;
    ae_info.u4FaceRobustTrustCnt =
        pCtrl->base->ae_info.isp_data.u4FaceRobustTrustCnt;
    ae_info.u4FD_Lock_MaxCnt = pCtrl->base->ae_info.isp_data.u4FD_Lock_MaxCnt;
    ae_info.u4FDDropTempSmooth =
        pCtrl->base->ae_info.isp_data.u4FDDropTempSmoothCnt;
    ae_info.u4OTFaceCnt = pCtrl->base->ae_info.isp_data.u4OTFaceTrustCnt;
    ae_info.bOTFaceTimeOutLockAE =
        pCtrl->base->ae_info.isp_data.bOTFaceTimeOutLockAE;
    ae_info.u4FaceRobustStable =
        pCtrl->base->ae_info.isp_data.u4FaceRobustStable;

    // for LCE smooth
    ae_info.ae_touch_enable = pCtrl->base->ae_info.isp_data.bAETouchEnable;
    ae_info.bIsPlineMaxIndex = pCtrl->base->ae_info.isp_data.i4AEReachBound;
    ae_info.ae_stable = pCtrl->base->ae_info.isp_data.bAEStable;
    ae_info.u4AEFinerEVIdxBase = 1;
    ae_info.ae_ev_diff_x1000 =
        pCtrl->base->ae_info.isp_data.i4AEEV_Diff_x1000;
    ae_info.ae_subsample_enable = pCtrl->base->ae_info.isp_data.bAESubsample_en;
    ae_info.ae_cache_hit_enable = pCtrl->base->ae_info.isp_data.i4AECacheHit_en;
    ae_info.is_ae_lock = pCtrl->base->ae_info.isp_data.bAELock;

    // for centralized control info
    // struct tnc_centralized_tone_info center_info =
           // pCtrl->base->ae_info.isp_data. ;

    tnc_ctrl(m_sensor_idx, m_user_id, TNC_GET_AE_MANUAL_INFO,
             &pCtrl->base->ae_info.isp_data.bManualAE,
             sizeof(pCtrl->base->ae_info.isp_data.bManualAE), NULL, 0);

    {
      uint32_t size = sizeof(ae_exposure_setting);
      tnc_ctrl(m_sensor_idx, m_user_id, TNC_SET_AE_EXP_SETTING_SIZE,
               &size, sizeof(uint32_t), NULL, 0);
    }

    {
      uint32_t size = sizeof(ae_calculation_setting);
      tnc_ctrl(m_sensor_idx, m_user_id, TNC_SET_AE_CALC_SETTING_SIZE,
               &size, sizeof(uint32_t), NULL, 0);
    }

    tnc_ctrl(m_sensor_idx, m_user_id, TNC_SET_AE_EXP_SETTING,
             &pCtrl->base->ae_info.exp_table,
             sizeof(ae_exposure_setting_table), NULL, 0);

    tnc_ctrl(m_sensor_idx, m_user_id, TNC_SET_AE_CALC_SETTING,
             &pCtrl->base->ae_info.calc_table,
             sizeof(ae_calculation_setting_table), NULL, 0);

    tnc_ctrl(m_sensor_idx, m_user_id, TNC_SET_AE_EV_COMP,
             &pCtrl->base->ae_info.isp_data.i4AEComp,
             sizeof(pCtrl->base->ae_info.isp_data.i4AEComp), NULL, 0);
}

MVOID TncMgr::setFDInfo(struct tnc_fd_info& fd_info,
                 mtk::isphal::CAMERA_TUNING_FD_INFO_T const& rFDIfno) {
    if (rFDIfno.bISPRecalculation == false) {
       MTKISPHAL_LOGE("rFdInfo_p2Domain unvalid cause Size Error");
    }

    int faceNUM = rFDIfno.FaceNum;
    if (faceNUM > 9) faceNUM = 9;

    fd_info.face_num = faceNUM;
    fd_info.isp_request_num = rFDIfno.FD_magicNo;

    for (int i = 0; i < faceNUM; i++) {
      // face Rectangle
      fd_info.face_area[i].i4_left = rFDIfno.rect[i][0];  // X, left
      fd_info.face_area[i].i4_top =  rFDIfno.rect[i][1];  // Y, Top
      fd_info.face_area[i].i4_right = rFDIfno.rect[i][2];  // X, Right
      fd_info.face_area[i].i4_bottom = rFDIfno.rect[i][3];  // Y, Bottom
      // Landmark CN
      fd_info.face_area[i].i4_landmark_cv = rFDIfno.Landmark_CV[i];
      // YUV STS, 5 elements for each face
      memcpy(&(fd_info.face_area[i].face_yuv[0]), &(rFDIfno.YUVsts[i][0]),
          5 * sizeof(int32_t));
    }
}

MVOID
TncMgr::printAEInfo(ae_isp_info_t const& rAEInfo, const char* username) {}

MVOID TncMgr::printInfo() const {}



MVOID
TncMgr::dumpTNC_Statistic(uint32_t u4dump_module,
                                 mtk::isphal::v1_0::IspBlockControl* ctrl) {
  INdd* ndd = INdd::getInstance();

  if (ndd && ndd->is_enable_ndd()) {
    NSCam::TuningUtils::NddData sNDD_TNC =
      ctrl->base_imgsys->rNdd_info.ndd_data;

    // get common info
    NSCam::TuningUtils::eModule e_dump_module =
        (NSCam::TuningUtils::eModule)u4dump_module;

    size_t size = 0;
    void* pstart  = nullptr;

    switch (e_dump_module) {
      case eModule::kTNCSO_T1:
        size = ctrl->tnc_static_info.buf_tncso.getBufferSize();
        pstart =
            reinterpret_cast<void*>(ctrl->tnc_static_info.buf_tncso.getVa());
        sNDD_TNC.width = ctrl->tnc_static_info.tncso_size.width();
        sNDD_TNC.height = ctrl->tnc_static_info.tncso_size.height();
        sNDD_TNC.signedness = 0;
        sNDD_TNC.bitResultion = 12;
        break;
      case eModule::kTNCSBO_T1:
        size = ctrl->tnc_static_info.buf_tncsbo.getBufferSize();
        pstart =
            reinterpret_cast<void*>(ctrl->tnc_static_info.buf_tncsbo.getVa());
        sNDD_TNC.width = ctrl->tnc_static_info.bces_block_num.width();
        sNDD_TNC.height = ctrl->tnc_static_info.bces_block_num.height();
        break;
      case eModule::kTNCSHO_T1:
        size = ctrl->tnc_static_info.buf_tncsho.getBufferSize();
        pstart =
            reinterpret_cast<void*>(ctrl->tnc_static_info.buf_tncsho.getVa());
        sNDD_TNC.width = 386;
        sNDD_TNC.height = 1;
        break;
      case eModule::kTNCSYO_T1:
        size = ctrl->tnc_static_info.buf_tncsyo.getBufferSize();
        pstart =
            reinterpret_cast<void*>(ctrl->tnc_static_info.buf_tncsyo.getVa());
        sNDD_TNC.width = 17;
        sNDD_TNC.height = 1;
        break;
      case eModule::kTNC_OUT:
        tnc_ctrl(m_sensor_idx, m_user_id,
                 TNC_GET_CURRENT_BUF, NULL, 0,
                 &mTNC_DumpBuf, sizeof(mTNC_DumpBuf));

        size = mTNC_DumpBuf.size;
        pstart = mTNC_DumpBuf.buf_ptr;
        sNDD_TNC.width = mTNC_DumpBuf.size;
        sNDD_TNC.height = 1;
      default:
        break;
    }

    if (pstart) {
        // dump meta buffer
        ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                            e_dump_module, sNDD_TNC, pstart, size);
    }
  }
}

}  // namespace NSIspTuning
