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
#define LOG_TAG "me_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <me_mgr/me_mgr.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>

// utils
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#define LOG_TAG "me_mgr"
#include <Log_util.h>
#include <assert.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/ExifSwTag.h>  // mtk::isphal::setExifSwTag
#include <isphalimp/utils/HalIspUtil.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE
// CAT Log
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <isp_tuning_custom.h>

#include <memory>
#include <unordered_map>

#define HW_REG_TO_SW_REG(HW_REG, SW_REG)                 \
  memcpy(&(p_hw_tuning_reg->SW_REG), &(regs.HW_REG.val), \
         sizeof(regs.HW_REG.val))

#define MY_INST std::weak_ptr<MeMgr>
static std::unordered_map<uint32_t, MY_INST> gMultiton;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<MeMgr> MeMgr::createInstance(MUINT32 const sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<MeMgr> rSingleton = gMultiton[sensor_idx].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<MeMgr>(sensor_idx);

    gMultiton[sensor_idx] = rSingleton;

    HAL_LLD0("allocate instance for idx %d, addr (%p)", sensor_idx,
             rSingleton.get());
  } else {
    HAL_LLD0("get idx %d, addr (%p)", sensor_idx, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<MeMgr> MeMgr::getInstance(MUINT32 const sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<MeMgr> rSingleton = gMultiton[sensor_idx].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%d)", sensor_idx);

    return nullptr;
  }
}

MeMgr::MeMgr(uint32_t const sensor_index)
    : mLogEn(MFALSE),
      mForceMock(MFALSE),
      mDisableExif(MFALSE),
      mForceGmmEn(-1),
      m_sensor_index(sensor_index) {
  getPropInt("vendor.debug.me_algo.log", &mLogEn, 0);
  getPropInt("vendor.debug.me_algo.forceMock", &mForceMock, 0);
  getPropInt("vendor.debug.me_algo.disableExif", &mDisableExif, 0);
  getPropInt("vendor.debug.me_algo.forceGmmEn", &mForceGmmEn, -1);
}

MeMgr::~MeMgr() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
MeMgr::fwAlgoCalculateME(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                         isp_fwme_Param* pInNvram,
                         isp_fwmecfgbi_Param* pInNvramCfgBi,
                         isp_fwmecfgbs_Param* pInNvramCfgBs,
                         isp_fwicgyro_Param* pInIcGyro_db,
                         ISP_HW_ME_T* p_hw_tuning_reg,
                         SW_TOP_CONTROL_DATA_FW_ME* p_sw_top_ctrl_fw_me) {
#ifdef FW_ME_DLL_API
  if (pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage ==
      NSIspTuning::EStage_ME_3PASS_MODE1) {
    return;
  }

  // Check TCY FST
  FW_ME_TCY_FST_T* p_fw_me_tcy_fst = nullptr;
  HAL_LLD2_IF(mLogEn, "fw_tcy_en:%d, openme:%d",
    pCtrl->base->fw_me_tcy_info.fw_tcy_en,
    pCtrl->base_imgsys->openme_en);
  if (pCtrl->base->fw_me_tcy_info.fw_tcy_en &&
      !pCtrl->base_imgsys->openme_en) {
    static_assert((sizeof(FW_ME_TCY_FST_T) ==
                   sizeof(pCtrl->base->fw_me_tcy_info.fw_tcy_fst)),
                  "FW_ME_TCY_FST_T size error");
    p_fw_me_tcy_fst = reinterpret_cast<FW_ME_TCY_FST_T*>(
        &(pCtrl->base->fw_me_tcy_info.fw_tcy_fst));
  }

  MUINT32* prv_hwme_fst_0 = NULL;
  MUINT32* prv_hwme_fst_1 = NULL;
  // ME stage: FWME mode 1
  if (pCtrl->base_imgsys->mock_imgsys == 0) {
    if (pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage ==
        NSIspTuning::EStage_ME_3PASS_MODE1) {
      mtk_img_uapi_meta_raw_stats_cfg* mode0_reg =
          reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
              pCtrl->in_hwme_mode0_reg);
      setDefaultSwReg(mode0_reg->prot.me_e1, p_hw_tuning_reg);
    } else {
      prv_hwme_fst_0 = reinterpret_cast<MUINT32*>(pCtrl->me0_fst.getVa());
      prv_hwme_fst_1 = reinterpret_cast<MUINT32*>(pCtrl->me1_fst.getVa());
    }
  }

  CAT_LOGD(
      "[CAT][MCNR] FWME_ReqID:%lu FWME_mode:%d "
      "prv_hwme_fst_0:%d prv_hwme_fst_1:%d "
      "p_fw_me_tcy_fst:%d in_fw_me_fst:%d isphal_ds_info:%d "
      "isphal_inline_warp:%d isphal_total_scale:%d isphal_pft_en:%d "
      "isphal_mmg_mode:%d isphal_vlpnr:%d isphal_idi_off:%d",
      pCtrl->base->u8Id,
      pCtrl->base->rMapping_Info_with_sys_info.mapping_info.eStage,
      ((prv_hwme_fst_0 == nullptr) ? 0 : 1),
      ((prv_hwme_fst_1 == nullptr) ? 0 : 1),
      ((p_fw_me_tcy_fst == nullptr) ? 0 : 1),
      ((pCtrl->in_fw_me_fst == nullptr) ? 0 : 1), pCtrl->base_imgsys->ds_mode,
      pCtrl->base_imgsys->mcnrIspInfo.INLINE_WARP,
      pCtrl->base_imgsys->tnr_fw_config.totalScaleNo,
      pCtrl->base_imgsys->mcnrIspInfo.PFT_EN,
      pCtrl->base_imgsys->mcnrIspInfo.MMG_MODE,
      pCtrl->base_imgsys->mcnrIspInfo.VLPNR_EN,
      pCtrl->base_imgsys->mcnrIspInfo.IDI_OFF);

  void* p_exif = GET_SW_TAG_POINTER(ME, sizeof(FW_ME_EXIF), pCtrl->pIspSwTags);

  FW_ME_EXIF* pAlgoExif = reinterpret_cast<FW_ME_EXIF*>(p_exif);

  fwme_system_info in_fwme_sys_info;
  in_fwme_sys_info.magicNum = pCtrl->base->u8Id;
  in_fwme_sys_info.mock_en = pCtrl->base_imgsys->mock_imgsys;

  if (mForceMock) {
    in_fwme_sys_info.mock_en = 1;
  }
  if (mDisableExif) {
    pAlgoExif = nullptr;
  }

#if EN_DEFAULT_FORCE_GMM
  // Default force enable GMM
  // frame_rate > 90: slow motion, don't force enable GMM
  in_fwme_sys_info.force_gmm_en = (pCtrl->base->frame_rate <= 90);
#else
  in_fwme_sys_info.force_gmm_en = false;
#endif
  if (pCtrl->base->rCropRzInfo.targetSize.width() >= 7680) {  // APP 8k Info
    in_fwme_sys_info.force_gmm_en = true;
  }
  if (mForceGmmEn != -1) {
    if (mForceGmmEn == E_FORCE_GMM_EN_FALSE) {
      in_fwme_sys_info.force_gmm_en = false;
    } else if (mForceGmmEn == E_FORCE_GMM_EN_TRUE) {
      in_fwme_sys_info.force_gmm_en = true;
    }
  }

  HAL_LLD2_IF(mLogEn,
              "fw_me_entry: mock_en:%d, p_hw_tuning_reg:%p/"
              "out_fw_me_fst:%p/nvram:%p/nvram_cfg_bi:%p/"
              "nvram_cfg_bs:%p/icgyro_db:%p/sw_top_ctrl:%p/prv_hwme_fst_0:%p/"
              "prv_hwme_fst_1:%p/"
              "in_memm_mmg_fst:%p/in_fw_me_fst:%p/p_fw_me_tcy_fst:%p/"
              "in_wpe_bw_info:%p/pAlgoExif:%p/mForceMock:%d/mDisableExif:%d/"
              "Final Output Width(%lu), force_gmm_en(%d), frame_rate(%d)",
              pCtrl->base_imgsys->mock_imgsys, p_hw_tuning_reg,
              pCtrl->out_fw_me_fst, pInNvram, pInNvramCfgBi, pInNvramCfgBs,
              pInIcGyro_db, p_sw_top_ctrl_fw_me,
              prv_hwme_fst_0,  // for mode0
              prv_hwme_fst_1,  // for mode0
              pCtrl->in_memm_mmg_fst, pCtrl->in_fw_me_fst, p_fw_me_tcy_fst,
              pCtrl->in_wpe_bw_info, pAlgoExif, mForceMock, mDisableExif,
              pCtrl->base->rCropRzInfo.targetSize.width(),
              in_fwme_sys_info.force_gmm_en, pCtrl->base->frame_rate);

  if (pCtrl->base_imgsys->openme_en) {
    p_sw_top_ctrl_fw_me->FWME_CACHE_PROTECTION_CONF_REFINE_EN = 0;
    p_sw_top_ctrl_fw_me->FWME_CACHE_PROTECTION_FB_MODE = 0;
  }

  fw_me_entry(
      p_hw_tuning_reg, reinterpret_cast<FW_ME_FST*>(pCtrl->out_fw_me_fst),
      pInNvram, pInNvramCfgBi, pInNvramCfgBs, pInIcGyro_db, p_sw_top_ctrl_fw_me,
      prv_hwme_fst_0,  // for mode0
      prv_hwme_fst_1,  // for mode0
      pCtrl->in_memm_mmg_fst, reinterpret_cast<FW_ME_FST*>(pCtrl->in_fw_me_fst),
      p_fw_me_tcy_fst, reinterpret_cast<WPE_FST*>(pCtrl->in_wpe_bw_info),
      &in_fwme_sys_info, pAlgoExif);

  const auto& eStage =
    pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;

  if (eStage == NSIspTuning::EStage_ME_1PASS_MODE2 ||
      eStage == NSIspTuning::EStage_ME_BATCH_MODE2) {
    p_hw_tuning_reg->me_me_mmg_rst1.ME_MMG_CAND_PNLTY = 256;
    p_hw_tuning_reg->me_me_mmg_param0.ME_MMG_PNLTY_CLIP_GAIN = 0;
  }

  HAL_LLD2_IF(mLogEn, "finish FW [fw_me_entry]");

  ODT_FWME(pCtrl, reinterpret_cast<FW_ME_FST*>(pCtrl->out_fw_me_fst),
           prv_hwme_fst_0,  // for mode0
           prv_hwme_fst_1,  // for mode0
           pCtrl->in_memm_mmg_fst,
           reinterpret_cast<FW_ME_FST*>(pCtrl->in_fw_me_fst), p_fw_me_tcy_fst,
           reinterpret_cast<WPE_FST*>(pCtrl->in_wpe_bw_info));

  NDD_FWME(pCtrl, reinterpret_cast<FW_ME_FST*>(pCtrl->out_fw_me_fst),
           prv_hwme_fst_0,  // for mode0
           prv_hwme_fst_1,  // for mode0
           pCtrl->in_memm_mmg_fst,
           reinterpret_cast<FW_ME_FST*>(pCtrl->in_fw_me_fst), p_fw_me_tcy_fst,
           reinterpret_cast<WPE_FST*>(pCtrl->in_wpe_bw_info));
#endif
  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#ifdef FW_ME_DLL_API
void MeMgr::setDefaultSwReg(const mtk_img_uapi_regmap_raw_me& regs,
                            ISP_HW_ME_T* p_hw_tuning_reg) {
  HW_REG_TO_SW_REG(ME_TOP, me_top);
  HW_REG_TO_SW_REG(ME_CONF_CTRL, me_conf_ctrl);
  HW_REG_TO_SW_REG(ME_INK_CTRL, me_ink_ctrl);
  HW_REG_TO_SW_REG(ME_INK_MASK, me_ink_mask);
  HW_REG_TO_SW_REG(ME_INK_COLOR0, me_ink_color0);
  HW_REG_TO_SW_REG(ME_INK_COLOR1, me_ink_color1);
  HW_REG_TO_SW_REG(ME_INK_COLOR2, me_ink_color2);
  HW_REG_TO_SW_REG(ME_INK_COLOR3, me_ink_color3);
  HW_REG_TO_SW_REG(ME_INK_MV_0, me_ink_mv_0);
  HW_REG_TO_SW_REG(ME_INK_MV_1, me_ink_mv_1);
  HW_REG_TO_SW_REG(ME_CONF_MV, me_conf_mv);
  HW_REG_TO_SW_REG(ME_CONF_HARRIS_1, me_conf_harris_1);
  HW_REG_TO_SW_REG(ME_CONF_HARRIS_2, me_conf_harris_2);
  HW_REG_TO_SW_REG(ME_CONF_HARRIS_3, me_conf_harris_3);
  HW_REG_TO_SW_REG(ME_CONF_MV_BLK_EDGE_1, me_conf_mv_blk_edge_1);
  HW_REG_TO_SW_REG(ME_CONF_MV_BLK_EDGE_2, me_conf_mv_blk_edge_2);
  HW_REG_TO_SW_REG(ME_CONF_MV_BLK_EDGE_3, me_conf_mv_blk_edge_3);
  HW_REG_TO_SW_REG(ME_CONF_MV_FIL, me_conf_mv_fil);
  HW_REG_TO_SW_REG(ME_CONF_SAD, me_conf_sad);
  HW_REG_TO_SW_REG(ME_CONF_PARAM1, me_conf_param1);
  HW_REG_TO_SW_REG(ME_CONF_PARAM2, me_conf_param2);
  HW_REG_TO_SW_REG(ME_CONF_SLK_SAD_1, me_conf_slk_sad_1);
  HW_REG_TO_SW_REG(ME_CONF_SLK_SAD_2, me_conf_slk_sad_2);
  HW_REG_TO_SW_REG(ME_CONF_SLK_SAD_3, me_conf_slk_sad_3);
  HW_REG_TO_SW_REG(ME_CONF_FRM_STAT1, me_conf_frm_stat1);
  HW_REG_TO_SW_REG(ME_CONF_FRM_STAT2, me_conf_frm_stat2);
  HW_REG_TO_SW_REG(ME_MV_FIL, me_mv_fil);
  HW_REG_TO_SW_REG(ME_MV_BLD_SLF_WT_0, me_mv_bld_slf_wt_0);
  HW_REG_TO_SW_REG(ME_MV_BLD_SLF_WT_1, me_mv_bld_slf_wt_1);
  HW_REG_TO_SW_REG(ME_MV_BLD_SLF_WT_2, me_mv_bld_slf_wt_2);
  HW_REG_TO_SW_REG(ME_ME_TCY_SLOPE_CTRL1, me_me_tcy_slope_ctrl1);
  HW_REG_TO_SW_REG(ME_ME_TCY_SLOPE_CTRL2, me_me_tcy_slope_ctrl2);
  HW_REG_TO_SW_REG(ME_ME_TCY_SLOPE_CTRL3, me_me_tcy_slope_ctrl3);
  HW_REG_TO_SW_REG(ME_ME_TCY_SLOPE_CTRL4, me_me_tcy_slope_ctrl4);
  // HW_REG_TO_SW_REG(ME_FRAME_DRZ_APL, me_frame_drz_apl); Move to ctrl reg
  HW_REG_TO_SW_REG(ME_ME_LUMA_CMPS_CTRL, me_me_luma_cmps_ctrl);
  HW_REG_TO_SW_REG(ME_ME_CURR_BLK_CTRL_1, me_me_curr_blk_ctrl_1);
  HW_REG_TO_SW_REG(ME_ME_CURR_BLK_CTRL_2, me_me_curr_blk_ctrl_2);
  HW_REG_TO_SW_REG(ME_ME_CURR_BLK_CTRL_3, me_me_curr_blk_ctrl_3);
  HW_REG_TO_SW_REG(ME_ME_CURR_BLK_CTRL_4, me_me_curr_blk_ctrl_4);
  HW_REG_TO_SW_REG(ME_ME_CURR_BLK_CANDIDATE_CTRL,
                   me_me_curr_blk_candidate_ctrl);
  HW_REG_TO_SW_REG(ME_ME_CURR_BLK_COST_CTRL_1, me_me_curr_blk_cost_ctrl_1);
  HW_REG_TO_SW_REG(ME_ME_CURR_BLK_COST_CTRL_2, me_me_curr_blk_cost_ctrl_2);
  HW_REG_TO_SW_REG(ME_ME_L0_CURR_BLK_COST_CTRL, me_me_l0_curr_blk_cost_ctrl);
  HW_REG_TO_SW_REG(ME_ME_L0_CURR_BLK_CTRL_1, me_me_l0_curr_blk_ctrl_1);
  HW_REG_TO_SW_REG(ME_ME_L0_CURR_BLK_CTRL_2, me_me_l0_curr_blk_ctrl_2);
  HW_REG_TO_SW_REG(ME_ME_L0_RAND_PNLTY_CTRL, me_me_l0_rand_pnlty_ctrl);
  HW_REG_TO_SW_REG(ME_ME_L0_AVG_PNLTY_CTRL_1, me_me_l0_avg_pnlty_ctrl_1);
  HW_REG_TO_SW_REG(ME_ME_L0_TMPR_PNLTY_CTRL_1, me_me_l0_tmpr_pnlty_ctrl_1);
  HW_REG_TO_SW_REG(ME_ME_L0_HIER_PNLTY_CTRL, me_me_l0_hier_pnlty_ctrl);
  HW_REG_TO_SW_REG(ME_ME_L0_MV_PNLTY_CTRL, me_me_l0_mv_pnlty_ctrl);
  HW_REG_TO_SW_REG(ME_ME_L0_STILL_STRIP_CTRL_1, me_me_l0_still_strip_ctrl_1);
  HW_REG_TO_SW_REG(ME_ME_L0_STILL_STRIP_CTRL_2, me_me_l0_still_strip_ctrl_2);
  HW_REG_TO_SW_REG(ME_ME_L0_STILL_STRIP_CTRL_3, me_me_l0_still_strip_ctrl_3);
  HW_REG_TO_SW_REG(ME_ME_L0_RAND_HORZ_LUT_1, me_me_l0_rand_horz_lut_1);
  HW_REG_TO_SW_REG(ME_ME_L0_RAND_HORZ_LUT_2, me_me_l0_rand_horz_lut_2);
  HW_REG_TO_SW_REG(ME_ME_L0_RAND_VERT_LUT_1, me_me_l0_rand_vert_lut_1);
  HW_REG_TO_SW_REG(ME_ME_L0_RAND_VERT_LUT_2, me_me_l0_rand_vert_lut_2);
  HW_REG_TO_SW_REG(ME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL1,
                   me_me_l0_var_to_corner_level_ctrl1);
  HW_REG_TO_SW_REG(ME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL2,
                   me_me_l0_var_to_corner_level_ctrl2);
  HW_REG_TO_SW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL1,
                   me_me_l0_harris_to_corner_level_ctrl1);
  HW_REG_TO_SW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL2,
                   me_me_l0_harris_to_corner_level_ctrl2);
  HW_REG_TO_SW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL3,
                   me_me_l0_harris_to_corner_level_ctrl3);
  HW_REG_TO_SW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL4,
                   me_me_l0_harris_to_corner_level_ctrl4);
  HW_REG_TO_SW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL5,
                   me_me_l0_harris_to_corner_level_ctrl5);
  HW_REG_TO_SW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL6,
                   me_me_l0_harris_to_corner_level_ctrl6);
  HW_REG_TO_SW_REG(ME_ME_L0_DENOISE_CTRL1, me_me_l0_denoise_ctrl1);
  HW_REG_TO_SW_REG(ME_ME_L0_DENOISE_CTRL2, me_me_l0_denoise_ctrl2);
  HW_REG_TO_SW_REG(ME_ME_L0_DENOISE_CTRL3, me_me_l0_denoise_ctrl3);
  HW_REG_TO_SW_REG(ME_ME_L0_DENOISE_CTRL4, me_me_l0_denoise_ctrl4);
  HW_REG_TO_SW_REG(ME_ME_L0_DENOISE_CTRL5, me_me_l0_denoise_ctrl5);
  HW_REG_TO_SW_REG(ME_ME_L0_DENOISE_CTRL6, me_me_l0_denoise_ctrl6);
  HW_REG_TO_SW_REG(ME_ME_L0_DENOISE_CTRL7, me_me_l0_denoise_ctrl7);
  HW_REG_TO_SW_REG(ME_ME_L0_DENOISE_CTRL8, me_me_l0_denoise_ctrl8);
  HW_REG_TO_SW_REG(ME_ME_L0_PREPARE_MV_CTRL, me_me_l0_prepare_mv_ctrl);
  HW_REG_TO_SW_REG(ME_ME_L1_CURR_BLK_COST_CTRL, me_me_l1_curr_blk_cost_ctrl);
  HW_REG_TO_SW_REG(ME_ME_L1_CURR_BLK_CTRL_1, me_me_l1_curr_blk_ctrl_1);
  HW_REG_TO_SW_REG(ME_ME_L1_CURR_BLK_CTRL_2, me_me_l1_curr_blk_ctrl_2);
  HW_REG_TO_SW_REG(ME_ME_L1_RAND_PNLTY_CTRL, me_me_l1_rand_pnlty_ctrl);
  HW_REG_TO_SW_REG(ME_ME_L1_AVG_PNLTY_CTRL_1, me_me_l1_avg_pnlty_ctrl_1);
  HW_REG_TO_SW_REG(ME_ME_L1_TMPR_PNLTY_CTRL_1, me_me_l1_tmpr_pnlty_ctrl_1);
  HW_REG_TO_SW_REG(ME_ME_L1_MV_PNLTY_CTRL, me_me_l1_mv_pnlty_ctrl);
  HW_REG_TO_SW_REG(ME_ME_L1_STILL_STRIP_CTRL_1, me_me_l1_still_strip_ctrl_1);
  HW_REG_TO_SW_REG(ME_ME_L1_STILL_STRIP_CTRL_2, me_me_l1_still_strip_ctrl_2);
  HW_REG_TO_SW_REG(ME_ME_L1_STILL_STRIP_CTRL_3, me_me_l1_still_strip_ctrl_3);
  HW_REG_TO_SW_REG(ME_ME_L1_RAND_HORZ_LUT_1, me_me_l1_rand_horz_lut_1);
  HW_REG_TO_SW_REG(ME_ME_L1_RAND_HORZ_LUT_2, me_me_l1_rand_horz_lut_2);
  HW_REG_TO_SW_REG(ME_ME_L1_RAND_VERT_LUT_1, me_me_l1_rand_vert_lut_1);
  HW_REG_TO_SW_REG(ME_ME_L1_RAND_VERT_LUT_2, me_me_l1_rand_vert_lut_2);
  HW_REG_TO_SW_REG(ME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL1,
                   me_me_l1_var_to_corner_level_ctrl1);
  HW_REG_TO_SW_REG(ME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL2,
                   me_me_l1_var_to_corner_level_ctrl2);
  HW_REG_TO_SW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL1,
                   me_me_l1_harris_to_corner_level_ctrl1);
  HW_REG_TO_SW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL2,
                   me_me_l1_harris_to_corner_level_ctrl2);
  HW_REG_TO_SW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL3,
                   me_me_l1_harris_to_corner_level_ctrl3);
  HW_REG_TO_SW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL4,
                   me_me_l1_harris_to_corner_level_ctrl4);
  HW_REG_TO_SW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL5,
                   me_me_l1_harris_to_corner_level_ctrl5);
  HW_REG_TO_SW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL6,
                   me_me_l1_harris_to_corner_level_ctrl6);
  HW_REG_TO_SW_REG(ME_ME_L1_DENOISE_CTRL1, me_me_l1_denoise_ctrl1);
  HW_REG_TO_SW_REG(ME_ME_L1_DENOISE_CTRL2, me_me_l1_denoise_ctrl2);
  HW_REG_TO_SW_REG(ME_ME_L1_DENOISE_CTRL3, me_me_l1_denoise_ctrl3);
  HW_REG_TO_SW_REG(ME_ME_L1_DENOISE_CTRL4, me_me_l1_denoise_ctrl4);
  HW_REG_TO_SW_REG(ME_ME_L1_DENOISE_CTRL5, me_me_l1_denoise_ctrl5);
  HW_REG_TO_SW_REG(ME_ME_L1_DENOISE_CTRL6, me_me_l1_denoise_ctrl6);
  HW_REG_TO_SW_REG(ME_ME_L1_DENOISE_CTRL7, me_me_l1_denoise_ctrl7);
  HW_REG_TO_SW_REG(ME_ME_L1_DENOISE_CTRL8, me_me_l1_denoise_ctrl8);
  HW_REG_TO_SW_REG(ME_ME_L1_PREPARE_MV_CTRL, me_me_l1_prepare_mv_ctrl);
  HW_REG_TO_SW_REG(ME_ME_SEARCH_RANGE, me_me_search_range);
  HW_REG_TO_SW_REG(ME_MVP_SEARCH_RANGE, me_mvp_search_range);
  HW_REG_TO_SW_REG(ME_ME_FORCE_MV_1, me_me_force_mv_1);
  HW_REG_TO_SW_REG(ME_ME_FORCE_MV_2, me_me_force_mv_2);
  HW_REG_TO_SW_REG(ME_ME_FRM_STAT_CTRL, me_me_frm_stat_ctrl);
  HW_REG_TO_SW_REG(ME_HW2_APL_CTRL, me_hw2_apl_ctrl);
  HW_REG_TO_SW_REG(ME_ME_FMB_PARAM0, me_me_fmb_param0);
  HW_REG_TO_SW_REG(ME_ME_FMB_PARAM1, me_me_fmb_param1);
  HW_REG_TO_SW_REG(ME_ME_MMG_MVCLUSTER_PARAM0, me_me_mmg_mvcluster_param0);
  HW_REG_TO_SW_REG(ME_ME_MMG_MVCLUSTER_PARAM1, me_me_mmg_mvcluster_param1);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN00, me_me_mmg_rgn00);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN04, me_me_mmg_rgn04);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN08, me_me_mmg_rgn08);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN0C, me_me_mmg_rgn0c);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN10, me_me_mmg_rgn10);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN14, me_me_mmg_rgn14);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN18, me_me_mmg_rgn18);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN1C, me_me_mmg_rgn1c);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN20, me_me_mmg_rgn20);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN24, me_me_mmg_rgn24);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN28, me_me_mmg_rgn28);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN2C, me_me_mmg_rgn2c);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN30, me_me_mmg_rgn30);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN34, me_me_mmg_rgn34);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN38, me_me_mmg_rgn38);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN3C, me_me_mmg_rgn3c);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN40, me_me_mmg_rgn40);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN44, me_me_mmg_rgn44);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN48, me_me_mmg_rgn48);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN4C, me_me_mmg_rgn4c);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN50, me_me_mmg_rgn50);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN54, me_me_mmg_rgn54);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN58, me_me_mmg_rgn58);
  HW_REG_TO_SW_REG(ME_ME_MMG_RGN5C, me_me_mmg_rgn5c);
  HW_REG_TO_SW_REG(ME_ME_MMG_MODEL0, me_me_mmg_model0);
  HW_REG_TO_SW_REG(ME_ME_MMG_MODEL1, me_me_mmg_model1);
  HW_REG_TO_SW_REG(ME_ME_MMG_MODEL2, me_me_mmg_model2);
  HW_REG_TO_SW_REG(ME_ME_MMG_MODEL3, me_me_mmg_model3);
  HW_REG_TO_SW_REG(ME_ME_MMG_MODEL4, me_me_mmg_model4);
  HW_REG_TO_SW_REG(ME_ME_MMG_MODEL5, me_me_mmg_model5);
  HW_REG_TO_SW_REG(ME_ME_MMG_MODEL6, me_me_mmg_model6);
  HW_REG_TO_SW_REG(ME_ME_MMG_MODEL7, me_me_mmg_model7);
  HW_REG_TO_SW_REG(ME_ME_MMG_RST0, me_me_mmg_rst0);
  HW_REG_TO_SW_REG(ME_ME_MMG_RST1, me_me_mmg_rst1);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM0, me_me_mmg_lcnf_param0);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM1, me_me_mmg_lcnf_param1);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM2, me_me_mmg_lcnf_param2);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM3, me_me_mmg_lcnf_param3);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM4, me_me_mmg_lcnf_param4);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM5, me_me_mmg_lcnf_param5);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM6, me_me_mmg_lcnf_param6);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM7, me_me_mmg_lcnf_param7);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM8, me_me_mmg_lcnf_param8);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM9, me_me_mmg_lcnf_param9);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM10, me_me_mmg_lcnf_param10);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM11, me_me_mmg_lcnf_param11);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM12, me_me_mmg_lcnf_param12);
  HW_REG_TO_SW_REG(ME_ME_MMG_LCNF_PARAM13, me_me_mmg_lcnf_param13);
  HW_REG_TO_SW_REG(ME_ME_MMG_PARAM0, me_me_mmg_param0);
  HW_REG_TO_SW_REG(ME_ME_MMG_PARAM1, me_me_mmg_param1);
  HW_REG_TO_SW_REG(ME_ME_MMG_PARAM2, me_me_mmg_param2);
  HW_REG_TO_SW_REG(ME_ME_MMG_PARAM3, me_me_mmg_param3);
  HW_REG_TO_SW_REG(ME_ME_GMM_PARAM0, me_me_gmm_param0);
  HW_REG_TO_SW_REG(ME_ME_GMM_PARAM1, me_me_gmm_param1);
  HW_REG_TO_SW_REG(ME_ME_GMM_PARAM2, me_me_gmm_param2);
  return;
}

void MeMgr::NDD_FWME(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                     FW_ME_FST* pFWME_FST,
                     MUINT32* prv_hwme_fst_0,
                     MUINT32* prv_hwme_fst_1,
                     int32_t* pMMG_FST,
                     FW_ME_FST* pFWME_FST_T_minus1,
                     FW_ME_TCY_FST_T* pTCY_FST,
                     WPE_FST* pWPE_FST) {
  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    HAL_LLD2_IF(mLogEn, "NDD category(%d), stage(%d), sensorId(%d)",
                pCtrl->base_imgsys->rNdd_info.ndd_category,
                pCtrl->base_imgsys->rNdd_info.ndd_data.stage,
                pCtrl->base_imgsys->rNdd_info.ndd_data.sensorId);
    // update input
    NddData ndd_data = pCtrl->base_imgsys->rNdd_info.ndd_data;
    void* buffer = 0;
    int size = 0;
    ndd_data.stage =
        pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
        pCtrl->base_imgsys->sr_para.decision_param.staticInfo.sensorId);
    HAL_LLD2_IF(mLogEn, "update stage(%d), sensorId(%d)", ndd_data.stage,
                ndd_data.sensorId);

    // NDD dump FWME MODE 0/2[output] FST
    if (pFWME_FST != NULL) {
      buffer = reinterpret_cast<void*>(pFWME_FST);
      // sizeof(FW_ME_FST_T): 100 x 4 byte
      size = sizeof(FW_ME_FST);
      ndd_data.width = 1;
      ndd_data.height = size / sizeof(int32_t);
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWME_FW_FST, ndd_data, buffer, size);
    }

    // NDD dump FWME MODE 0[input] PRE HWME MODE0 FST
    if (prv_hwme_fst_0 != NULL) {
      if (pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage ==
          NSIspTuning::EStage_ME_3PASS_MODE0) {
        buffer = reinterpret_cast<void*>(prv_hwme_fst_0);
        size = pCtrl->me0_fst.getBufferSize();
        ndd_data.width = 1;
        ndd_data.height = size / sizeof(int32_t);
        ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                            eModule::kFWME_HW_FST_MD0_3PASS_0, ndd_data, buffer,
                            size);
      } else {
        // NDD dump FWME MODE 2[input] PRE HWME MODE2 FST
        buffer = reinterpret_cast<void*>(prv_hwme_fst_0);
        size = pCtrl->me0_fst.getBufferSize();
        ndd_data.width = 1;
        ndd_data.height = size / sizeof(int32_t);
        ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                            eModule::kFWME_HW_FST_1PASS, ndd_data, buffer,
                            size);
      }
    }

    // NDD dump FWME MODE 0[input] PRE HWME MODE1 FST
    if ((prv_hwme_fst_1 != NULL) &&
        (pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage ==
         NSIspTuning::EStage_ME_3PASS_MODE0)) {
      buffer = reinterpret_cast<void*>(prv_hwme_fst_1);
      size = pCtrl->me1_fst.getBufferSize();
      ndd_data.width = 1;
      ndd_data.height = size / sizeof(int32_t);
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWME_HW_FST_MD1_3PASS_0, ndd_data, buffer,
                          size);
    }

    // NDD dump FWME MODE 0[input] FBFST
    if (pMMG_FST != NULL) {
      buffer = reinterpret_cast<void*>(pMMG_FST);
      // sizeof(FW_MM_MMG_FST_T): 35 x 4 byte
      size = 140;
      ndd_data.width = 1;
      ndd_data.height = size / sizeof(int32_t);
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWME_MMG_FST, ndd_data, buffer, size);
    }

    // NDD dump FWME MODE 0/2[input] PRE FST
    if (pFWME_FST_T_minus1 != NULL) {
      buffer = reinterpret_cast<void*>(pFWME_FST_T_minus1);
      // sizeof(FW_ME_FST_T): 100 x 4 byte
      size = sizeof(FW_ME_FST);
      ndd_data.width = 1;
      ndd_data.height = size / sizeof(int32_t);
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWME_FW_FST_P, ndd_data, buffer, size);
    }

    // NDD dump FWME MODE 0/2[input] TCY FST
    if (pTCY_FST != NULL) {
      buffer = reinterpret_cast<void*>(pTCY_FST);
      size = sizeof(FW_ME_TCY_FST_T);
      ndd_data.width = size / sizeof(int32_t);
      ndd_data.height = 1;
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWME_TCY_FST, ndd_data, buffer, size);
    }

    // NDD dump FWME MODE 0/2[input] WPE
    if (pWPE_FST != NULL) {
      buffer = reinterpret_cast<void*>(pWPE_FST);
      size = sizeof(WPE_FST);
      ndd_data.width = size / sizeof(int32_t);
      ndd_data.height = 1;
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWME_WPE_FST, ndd_data, buffer, size);
    }
  }
  return;
};

void MeMgr::ODT_FWME(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                     FW_ME_FST* pFWME_FST,
                     MUINT32* prv_hwme_fst_0,
                     MUINT32* prv_hwme_fst_1,
                     int32_t* pMMG_FST,
                     FW_ME_FST* pFWME_FST_T_minus1,
                     FW_ME_TCY_FST_T* pTCY_FST,
                     WPE_FST* pWPE_FST) {
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(m_sensor_index);
  if (odt && odt->is_enable()) {
    // input
    int32_t stage =
        pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    int32_t layer = pCtrl->base_imgsys->rNdd_info.ndd_data.layer;
    uint32_t action =
        pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eAction;
    uint64_t request_id = pCtrl->base->u8Id;
    // output
    NSCam::TuningUtils::mtk_tuning_cfg_info odtFileCfg = {};
    uint32_t size = 0;
    if (pMMG_FST) {
      odtFileCfg = odt->get_cfg_info(request_id, eModule::kFWME_MMG_FST, stage,
                                     layer, action);
      size = 140;
      mtk::isphal::readODT(odtFileCfg, size, static_cast<void*>(pMMG_FST));
    }

    if (prv_hwme_fst_0) {
      size = pCtrl->me0_fst.getBufferSize();
      odtFileCfg = odt->get_cfg_info(request_id, eModule::kFWME_HW_FST_1PASS,
                                     stage, layer, action);
      mtk::isphal::readODT(odtFileCfg, size,
                           static_cast<void*>(prv_hwme_fst_0));
    }

    if (pFWME_FST_T_minus1) {
      // sizeof(FW_ME_FST_T): 100 x 4 byte
      size = sizeof(FW_ME_FST);
      odtFileCfg = odt->get_cfg_info(request_id, eModule::kFWME_FW_FST_P, stage,
                                     layer, action);
      mtk::isphal::readODT(odtFileCfg, size,
                           static_cast<void*>(pFWME_FST_T_minus1));
    }
    if (pMMG_FST) {
      // sizeof(FW_MM_MMG_FST_T): 35 x 4 byte
      size = 140;
      odtFileCfg = odt->get_cfg_info(request_id, eModule::kFWME_MMG_FST, stage,
                                     layer, action);
      mtk::isphal::readODT(odtFileCfg, size, static_cast<void*>(pMMG_FST));
    }

    if (pFWME_FST) {
      // sizeof(FW_ME_FST_T): 100 x 4 byte
      size = sizeof(FW_ME_FST);
      odtFileCfg = odt->get_cfg_info(request_id, eModule::kFWME_FW_FST, stage,
                                     layer, action);
      mtk::isphal::readODT(odtFileCfg, size, static_cast<void*>(pFWME_FST));
    }
  }
}
#endif  // FW_ME_DLL_API
}  // namespace NSIspTuning
