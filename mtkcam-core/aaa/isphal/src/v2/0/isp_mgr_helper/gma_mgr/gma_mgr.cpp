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

#define LOG_TAG "gma_mgr"

#include <gma_mgr/gma_mgr.h>

// utils
#include <isphal/utils/InstanceTemplate.h>  // mtk::isphal::INST_T
#include <isphalimp/utils/Log.h>            // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>     // mtk::isphal::GET_PROP
#include <isphalimp/utils/ExifSwTag.h>      // mtk::isphal::setExifSwTag
#include <algo_aosp_util.h>  // algo aosp utils

#include <unordered_map>
#include <memory>
#include <utility>

#include "mtkcam-impl/utils/std/TracePlatform.h"  // CAM_TRACE_NAME

struct GMA_VLD {
  std::mutex valid_lock;
  bool algoValid;
};

#define MY_INST std::weak_ptr<GmaMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonGmaMgr;
static std::unordered_map<myIns, GMA_VLD, my_hash> gAlgoValid;

static std::mutex g_multiton_lock;
static std::mutex g_valid_lock;

namespace NSIspTuning {

std::shared_ptr<GmaMgr>
GmaMgr::createInstance(uint32_t const sensor_idx,
                       uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  if (sensor_idx >= SENSOR_IDX_MAX) {
    MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %u\n", __FUNCTION__,
                   sensor_idx);
    return nullptr;
  }

  std::shared_ptr<GmaMgr> rSingleton =
  gMultitonGmaMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<GmaMgr>(sensor_idx, user_id);

    gMultitonGmaMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    MTKISPHAL_LOGD(
        "[%s] allocate instance for idx %u, "
        "user id %llu, addr (%p)",
        __FUNCTION__, sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<GmaMgr>
GmaMgr::getInstance(uint32_t const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<GmaMgr> rSingleton =
    gMultitonGmaMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    MTKISPHAL_LOGE("[%s] You must create instance before get !!! (%u, %llu)\n",
                   __FUNCTION__, sensor_idx, user_id);

    return nullptr;
  }
}

GmaMgr::GmaMgr(uint32_t const sensor_idx, uint64_t const user_id)
    : m_sensor_idx(sensor_idx)
    , m_user_id(user_id)
    , m_debug_log(0)
    , mEnv{0}
    , mInit{0}
    , mInputInfo{0}
    , mAlgoOuput{0}
    , mOutExif{0} {
  m_debug_log = mtk::isphal::GET_PROP("vendor.debug.isp.gma_mgr.log", 0);

  // Algo Function Pointer
  mInit.func_set.print = &algo_log_print;
  mInit.func_set.get_prop = &GET_PROP_AOSP;
  mInit.func_set.set_prop = &SET_PROP_AOSP;

  MTKISPHAL_LOGD(
    "[%s] sensor idx %u, user id %llu alloc instance (%p)",
    __FUNCTION__, m_sensor_idx, m_user_id, this);

  GMA_VLD* valid_singlton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_valid_lock);

    valid_singlton = &gAlgoValid[std::make_pair(m_sensor_idx, m_user_id)];
  }

  {
    std::lock_guard<std::mutex> lock(valid_singlton->valid_lock);

    gma_init(m_sensor_idx, m_user_id, &mInit, sizeof(mInit));

    valid_singlton->algoValid = true;
  }
}

GmaMgr::~GmaMgr() {
  MTKISPHAL_LOGD(
    "[%s] sensor idx %u, user id %llu destory instance (%p)",
    __FUNCTION__, m_sensor_idx, m_user_id, this);

  GMA_VLD* valid_singlton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_valid_lock);

    valid_singlton = &gAlgoValid[std::make_pair(m_sensor_idx, m_user_id)];
  }

  {
    std::lock_guard<std::mutex> lock(valid_singlton->valid_lock);

    if (valid_singlton->algoValid) {
      gma_delete(m_sensor_idx, m_user_id);
      valid_singlton->algoValid = false;
    }
  }
}

int32_t GmaMgr::fwAlgoCalculateGMA(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                                   bool isImgSys) {
  CAM_TRACE_NAME("fwAlgoCalculateGMA");

  GMA_VLD* valid_singlton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_valid_lock);

    valid_singlton = &gAlgoValid[std::make_pair(m_sensor_idx, m_user_id)];
  }

  {
    std::lock_guard<std::mutex> lock(valid_singlton->valid_lock);

  // Update mapping_key in env_info
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info = (isImgSys) ?
                               pCtrl->base_imgsys->rMapping_Info :
                               pCtrl->base->rMapping_Info;
  mEnv.action = rMapping_Info.eAction;
  mEnv.app = rMapping_Info.eApp;
  mEnv.cameraModule = rMapping_Info.eCameraModule;
  mEnv.custom = rMapping_Info.eCustom;
  mEnv.customFeature = rMapping_Info.eCustomFeature;
  mEnv.feature = rMapping_Info.eFeature;
  mEnv.flash = rMapping_Info.eFlash;
  mEnv.flashDevice = 0;
  mEnv.project = rMapping_Info.eProject;
  mEnv.sensor = pCtrl->base->i4_sensor_id;
  mEnv.sensorFeature = rMapping_Info.eSensorFeature;
  mEnv.sensorMode = rMapping_Info.eSensorMode;
  mEnv.YUVSize = rMapping_Info.eYUVSize;
  mEnv.zoom = rMapping_Info.eZoom;
  mEnv.standard = rMapping_Info.eStandard;
  mEnv.stage = rMapping_Info.eStage;

  if (valid_singlton->algoValid)
    gma_ctrl(m_sensor_idx, m_user_id,
             GMA_SET_ENV_INFO, &mEnv, sizeof(mEnv), NULL, 0);

  MTKISPHAL_LOGD_IF(m_debug_log,
    "[%s][ALG_IN][mapping_key] action(%d) app(%d) cameraModule(%d) custom(%d)"
    " customFeature(%d) feature(%d) flash(%d) flashDevice(%d) project(%d)"
    " sensor(%d) sensorFeature(%d) sensorMode(%d) YUVSize(%d) zoom(%d)"
    " standard(%d) stage(%d)",
    __FUNCTION__,
    mEnv.action,
    mEnv.app,
    mEnv.cameraModule,
    mEnv.custom,
    mEnv.customFeature,
    mEnv.feature,
    mEnv.flash,
    mEnv.flashDevice,
    mEnv.project,
    mEnv.sensor,
    mEnv.sensorFeature,
    mEnv.sensorMode,
    mEnv.YUVSize,
    mEnv.zoom,
    mEnv.standard,
    mEnv.stage);

  // Update AE info
  setAEInfo(mInputInfo.ae_info, pCtrl);

  mInputInfo.is_capture = rMapping_Info.eAction == EAction_Capture;
  mInputInfo.mock_mode_enable = (!isImgSys && pCtrl->base->mock_camsys) ||
                                (isImgSys && pCtrl->base_imgsys->mock_imgsys);

  // Main Function
  {
    CAM_TRACE_NAME("gma_main");

    if (valid_singlton->algoValid)
      gma_main(m_sensor_idx, m_user_id,
               &mInputInfo, sizeof(mInputInfo),
               &mAlgoOuput, sizeof(mAlgoOuput));
  }

  if (m_debug_log) {
    for (int lut_id = 0; lut_id < DB_GMA_TBL_SIZE; lut_id++) {
      MTKISPHAL_LOGD("[%s][ALG_OUT][LUT: %03d]"
        " R1T1_LUT(%d) TGGM_LUT(%d)"
        " TIGGM_LUT(%d) IGGM_LUT(%d)",
        __FUNCTION__, lut_id,
        mAlgoOuput.R1T1_LUT[lut_id],
        mAlgoOuput.TGGM_LUT[lut_id],
        mAlgoOuput.TIGGM_LUT[lut_id],
        mAlgoOuput.IGGM_LUT[lut_id]);
    }
  }

  MTKISPHAL_LOGD_IF(m_debug_log,
    "[%s][ALG_OUT] R1T1_END_VAR(%d) TGGM_END_VAR(%d)"
    " TIGGM_END_VAR(%d) TIGGM_EXTREME_END_VAR(%d)"
    " IGGM_END_VAR(%d) IGGM_EXTREME_END_VAR(%d)",
    __FUNCTION__,
    mAlgoOuput.R1T1_END_VAR,
    mAlgoOuput.TGGM_END_VAR,
    mAlgoOuput.TIGGM_END_VAR,
    mAlgoOuput.TIGGM_EXTREME_END_VAR,
    mAlgoOuput.IGGM_END_VAR,
    mAlgoOuput.IGGM_EXTREME_END_VAR);

  // Store GMA Settings to ctrl
  mtk::isphal::v1_0::IspPerframeControl::_ggm_info& ggm_info =
      pCtrl->base->ggm_info;
  ggm_info.gma_type = mAlgoOuput.gma_type;
  memcpy(ggm_info.ggm_lut, mAlgoOuput.R1T1_LUT, sizeof(ggm_info.ggm_lut));
  ggm_info.ggm_end_var = mAlgoOuput.R1T1_END_VAR;
  memcpy(ggm_info.tiggm_lut, mAlgoOuput.TIGGM_LUT, sizeof(ggm_info.tiggm_lut));
  ggm_info.tiggm_end_var = mAlgoOuput.TIGGM_END_VAR;
  ggm_info.tiggm_extreme_end_var = mAlgoOuput.TIGGM_EXTREME_END_VAR;
  memcpy(ggm_info.iggm_lut, mAlgoOuput.IGGM_LUT, sizeof(ggm_info.iggm_lut));
  ggm_info.iggm_end_var = mAlgoOuput.IGGM_END_VAR;
  ggm_info.iggm_extreme_end_var = mAlgoOuput.IGGM_EXTREME_END_VAR;
  // Pack from 1 channel to 3 channel for TGGM in TNC
  REG_R_TNC_TGGM_LUT tggm[DB_GMA_TBL_SIZE] = {0};
  for (int lut_id = 0; lut_id < DB_GMA_TBL_SIZE; lut_id++) {
    tggm[lut_id].bits.TNC_TGGM_R_LUT = mAlgoOuput.TGGM_LUT[lut_id];
    tggm[lut_id].bits.TNC_TGGM_G_LUT = mAlgoOuput.TGGM_LUT[lut_id];
    tggm[lut_id].bits.TNC_TGGM_B_LUT = mAlgoOuput.TGGM_LUT[lut_id];
  }
  memcpy(ggm_info.tggm_lut, tggm, sizeof(ggm_info.tggm_lut));
  ggm_info.tggm_end_var = mAlgoOuput.TGGM_END_VAR;

  // Get EXIF Result
  void* p_exif =
      GET_SW_TAG_POINTER(GMA, sizeof(gma_exif_info), pCtrl->pIspSwTags);
  gma_exif_info* pAlgoExif = reinterpret_cast<gma_exif_info*>(p_exif);

  if (valid_singlton->algoValid)
    gma_ctrl(m_sensor_idx, m_user_id,
             GMA_GET_EXIF_INFO, NULL, 0, pAlgoExif,
             sizeof(gma_exif_info));

  MTKISPHAL_LOGD_IF(pAlgoExif && m_debug_log,
    "[%s][ALG_OUT][EXIF] ae_magic_num(%d) ae_request_num(%d)"
    " i4ChipVersion(%d) i4MainVersion(%d) i4SubVersion(%d)"
    " i4SystemVersion(%d) i4PatchVersion(%d)"
    " HDR_STD_VR_EN(%d) HDR_STD(%d) Nits_ConfVal_cur(%d)"
    " Nits_ConfVal_upper_limit(%d) Nits_ConfVal_lower_limit(%d)"
    " Nits_AE_input(%d) Nits_Prev(%d) Nits_Out(%d)"
    " OOTF_EN(%d) HDR_STD_VR_RSV(%d)",
    __FUNCTION__,
    pAlgoExif->ae_magic_num,
    pAlgoExif->ae_request_num,
    pAlgoExif->i4ChipVersion,
    pAlgoExif->i4MainVersion,
    pAlgoExif->i4SubVersion,
    pAlgoExif->i4SystemVersion,
    pAlgoExif->i4PatchVersion,
    pAlgoExif->HDR_STD_VR_EN,
    pAlgoExif->HDR_STD,
    pAlgoExif->Nits_ConfVal_cur,
    pAlgoExif->Nits_ConfVal_upper_limit,
    pAlgoExif->Nits_ConfVal_lower_limit,
    pAlgoExif->Nits_AE_input,
    pAlgoExif->Nits_Prev,
    pAlgoExif->Nits_Out,
    pAlgoExif->OOTF_EN,
    pAlgoExif->HDR_STD_VR_RSV);
  }
  return 0;
}

void GmaMgr::setAEInfo(struct gma_ae_info& ae_info,
                       mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  /*
    Only the following parts are must needed:
      ae_magic_num
      ae_request_num
      i4BVvalue_x10
      u4CWValue
      i4AEComp
      i4NitsMappingVal
      i4NitsConfVal
  */
  ae_info.ae_magic_num = pCtrl->base->ae_info.isp_data.u4RequestNum;
  ae_info.ae_request_num = pCtrl->base->ae_info.isp_data.u4MagicNumber;
  ae_info.u4AETarget = pCtrl->base->ae_info.isp_data.rAETargetMode;
  ae_info.u4AECurrentTarget = 0;
  ae_info.i4LightValue_x10 = pCtrl->base->ae_info.isp_data.i4LightValue_x10;
  ae_info.i2FlareOffset = 0;
  ae_info.i4GammaIdx = 0;
  ae_info.i4LESE_Ratio = 0;
  memset(ae_info.u4Histogrm, 0, sizeof(ae_info.u4Histogrm));
  ae_info.bGammaEnable = 0;

  ae_info.bAEStable = pCtrl->base->ae_info.isp_data.bAEStable;
  ae_info.u4EVRatio = 0;
  ae_info.i4deltaIndex = 0;

  // For face lce
  ae_info.u4FDProb = 0;
  ae_info.u4FaceNum = pCtrl->base->ae_info.isp_data.u4FaceNum;

  // [HDR_Standard_VR] usage
  ae_info.i4BVvalue_x10 = pCtrl->base->ae_info.isp_data.i4BVvalue_x10;
  ae_info.u4CWValue = pCtrl->base->ae_info.isp_data.u4CWValue;
  ae_info.i4AEComp = pCtrl->base->ae_info.isp_data.i4AEComp;
  ae_info.i4NitsMappingVal = pCtrl->base->ae_info.isp_data.i4NitsMappingVal;
  ae_info.i4NitsConfVal = pCtrl->base->ae_info.isp_data.i4NitsConfVal;

  ae_info.ae_subsample_enable = pCtrl->base->ae_info.isp_data.bAESubsample_en;
  ae_info.ae_cache_hit_enable = pCtrl->base->ae_info.isp_data.i4AECacheHit_en;
  ae_info.is_ae_lock = pCtrl->base->ae_info.isp_data.bAELock;

  MTKISPHAL_LOGD_IF(m_debug_log,
    "[%s][ALG_IN][ae_info] ae_magic_num(%d) ae_request_num(%d)"
    " i4BVvalue_x10(%d) u4CWValue(%d) i4AEComp(%d)"
    " i4NitsMappingVal(%d) i4NitsConfVal(%d)"
    " subsample_enable(%d) cache_hit_enable(%d) is_ae_lock(%d)",
    __FUNCTION__,
    ae_info.ae_magic_num,
    ae_info.ae_request_num,
    ae_info.i4BVvalue_x10,
    ae_info.u4CWValue,
    ae_info.i4AEComp,
    ae_info.i4NitsMappingVal,
    ae_info.i4NitsConfVal,
    ae_info.ae_subsample_enable,
    ae_info.ae_cache_hit_enable,
    ae_info.is_ae_lock);
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
