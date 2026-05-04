/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2010. All rights reserved.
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
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "HwBlockTNC"
#include <ispblocks/HwBlockTNC.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

// Dynamic Algo Manager
#include <ggm_mgr/ggm_mgr.h>
#include <tnc_mgr/tnc_mgr.h>

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>
#include <vector>

#define DISABLE_HFE (1 << 0)
#define DISABLE_LME (1 << 1)
#define DISABLE_BCE (1 << 2)
#define DISABLE_GTM (1 << 3)
#define DISABLE_C3D (1 << 4)
#define DISABLE_RSV1 (1 << 5)
#define DISABLE_RSV2 (1 << 6)
#define DISABLE_HFR (1 << 7)
#define DISABLE_TIGGM (1 << 8)
#define DISABLE_TGGM (1 << 9)

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockTNC<T>::HwBlockTNC(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_TNC);

  auto tuning_cache_mgr = TuningCacheMgr::getInstance(BaseClass::getSensorIdx(),
                                                      BaseClass::getUserId());

  int exif_size =
  (NSIspExifDebug::SW_COLOR_END - NSIspExifDebug::SW_COLOR_START-1);

  ModuleInfo module_info = {};
  m_module_enum = module_info.module = kTuningCache_Module_tnc_c3d;
  module_info.dataDepth = 10;
  // C3D Table Num = 17x17x17 = 4913
  module_info.dataSize =
    sizeof(unsigned int)*4913 + sizeof(unsigned int)*exif_size;

  tuning_cache_mgr->config(module_info);

  cache_keys.cache_key_size = 1;
  cache_keys.key_array[0].module = m_module_enum;
  cache_info.modules_for_read.reset();
  cache_info.modules_for_write.reset();
  cache_info.cache_buffer_for_read[m_module_enum] = nullptr;
  cache_info.cache_buffer_for_write[m_module_enum] = nullptr;
}

template <class T>
bool HwBlockTNC<T>::isEnable(const mtk::isphal::v1_0::IspBlockControl* ctrl,
                             int /* sub_module_idx */) const {
  return (BaseClass::isEnable(ctrl) ||
          BaseClass::isEnable(ctrl, kSubModuleTNC_HFE) ||
          BaseClass::isEnable(ctrl, kSubModuleTNC_BCE) ||
          BaseClass::isEnable(ctrl, kSubModuleTNC_GTM) ||
          BaseClass::isEnable(ctrl, kSubModuleTNC_LME) ||
          BaseClass::isEnable(ctrl, kSubModuleTNC_C3D) || ctrl->isTnrNeedGtm);
}

template <class T>
int HwBlockTNC<T>::decision(TuningBuffer* /* tuning_buf */,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  uint32_t myNameIdx = BaseClass::getBlockNameIdx();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  const bool is_enable_profile =
      ctrl->function_control.test(F_TOP_DB_MODULE_TNC_D1);
  const bool is_enable_profile_c3d =
      ctrl->function_control.test(F_TOP_DB_MODULE_TNC_C3D_D1A);
  const bool is_enable_profile_gtm =
      ctrl->function_control.test(F_TOP_DB_MODULE_TNC_GTM_D1A);
  const bool is_enable_profile_bce =
      ctrl->function_control.test(F_TOP_DB_MODULE_TNC_BCE_D1A);
  const bool is_enable_profile_lme =
      ctrl->function_control.test(F_TOP_DB_MODULE_TNC_LME_D1A);
  const bool is_enable_profile_hfe =
      ctrl->function_control.test(F_TOP_DB_MODULE_TNC_HFE_D1A);

  // decistion p1 TNC
  // if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
  // }

  // decistion p2 TNC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // TNC D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTNC_D1;

      if (is_enable_dbg || !is_enable_profile) {
        BaseClass::setEnable(ctrl, false);
      } else {
        BaseClass::setEnable(ctrl, true);
        ctrl->base_imgsys->is_need_use_fd = true;
        ctrl->base_imgsys->is_enable_tnc = true;
      }

      IMG_TOP_CONTROL_LOG_V4("TNC_D1", "adb(%d) profile(%d)", !is_enable_dbg,
                             is_enable_profile);
    }
  }
  const bool is_enable = BaseClass::isEnable(ctrl);
  if (is_enable) {
    const bool is_enable_dbg_c3d = ctrl->debug_ctl_disable.bTNC_C3D_D1;
    const bool is_enable_dbg_gtm = ctrl->debug_ctl_disable.bTNC_GTM_D1;
    const bool is_enable_dbg_bce = ctrl->debug_ctl_disable.bTNC_BCE_D1;
    const bool is_enable_dbg_lme = ctrl->debug_ctl_disable.bTNC_LME_D1;
    const bool is_enable_dbg_hfe = ctrl->debug_ctl_disable.bTNC_HFE_D1;

    const bool is_manual_ccm =
      (ctrl->base->color_correction_mode == kColorCorrectionModeManual ||
      ctrl->base->tone_map_mode == kToneMapModeMaual);

    if (is_enable_dbg_c3d || (!is_enable_profile_c3d) || is_manual_ccm)
      BaseClass::setEnable(ctrl, false, kSubModuleTNC_C3D);
    else
      BaseClass::setEnable(ctrl, true, kSubModuleTNC_C3D);

    IMG_TOP_CONTROL_LOG_SUBMODULE_V4(
      "TNC_C3D_D1", kSubModuleTNC_C3D,
      "adb_disable(%d) profile(%d) "
      "manual_CCM(%d) is_manual_tone(%d)",
      !is_enable_dbg_c3d, is_enable_profile_c3d,
      !is_manual_ccm, ctrl->base->tone_map_mode == kToneMapModeMaual);

    if (is_enable_dbg_gtm || (!is_enable_profile_gtm))
      BaseClass::setEnable(ctrl, false, kSubModuleTNC_GTM);
    else
      BaseClass::setEnable(ctrl, true, kSubModuleTNC_GTM);

    IMG_TOP_CONTROL_LOG_SUBMODULE_V4(
      "TNC_GTM_D1", kSubModuleTNC_GTM, "adb(%d) profile(%d)",
      !is_enable_dbg_gtm, is_enable_profile_gtm);

    if (is_enable_dbg_bce || (!is_enable_profile_bce))
      BaseClass::setEnable(ctrl, false, kSubModuleTNC_BCE);
    else
      BaseClass::setEnable(ctrl, true, kSubModuleTNC_BCE);

    IMG_TOP_CONTROL_LOG_SUBMODULE_V4(
      "TNC_BCE_D1", kSubModuleTNC_BCE, "adb(%d) profile(%d)",
      !is_enable_dbg_bce, is_enable_profile_bce);

    if (is_enable_dbg_lme || (!is_enable_profile_lme))
      BaseClass::setEnable(ctrl, false, kSubModuleTNC_LME);
    else
      BaseClass::setEnable(ctrl, true, kSubModuleTNC_LME);

    IMG_TOP_CONTROL_LOG_SUBMODULE_V4(
      "TNC_LME_D1", kSubModuleTNC_LME, "adb(%d) profile(%d)",
      !is_enable_dbg_lme, is_enable_profile_lme);

    if (is_enable_dbg_hfe || (!is_enable_profile_hfe))
      BaseClass::setEnable(ctrl, false, kSubModuleTNC_HFE);
    else
      BaseClass::setEnable(ctrl, true, kSubModuleTNC_HFE);

    IMG_TOP_CONTROL_LOG_SUBMODULE_V4(
      "TNC_HFE_D1", kSubModuleTNC_HFE, "adb(%d) profile(%d)",
      !is_enable_dbg_hfe, is_enable_profile_hfe);

    // Enable of GTM & BCE Should Match
    if (BaseClass::isEnable(ctrl, kSubModuleTNC_GTM) !=
        BaseClass::isEnable(ctrl, kSubModuleTNC_BCE)) {
      HAL_LLE1(
          "Enable of GTM & BCE Should Match! "
          "[REQ:%lu][SenIdx:%d][UserId:%lu][Feature:%d][Stage:%d]"
          "GTM_EN(final:%d, disable_adb:%d, db_top_control:%d), "
          "BCE_EN(final:%d, disable_adb:%d, db_top_control:%d)",
          ctrl->base->u8Id, BaseClass::getSensorIdx(), BaseClass::getUserId(),
          ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eFeature,
          ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage,
          BaseClass::isEnable(ctrl, kSubModuleTNC_GTM), is_enable_dbg_gtm,
          is_enable_profile_gtm, BaseClass::isEnable(ctrl, kSubModuleTNC_BCE),
          is_enable_dbg_bce, is_enable_profile_bce);
    }
  }
  return 0;
}

template <class T>
int HwBlockTNC<T>::decisionMulti(
    std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
    std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
  bool debug_flag = BaseClass::getDebugFlag();
  HAL_LLD2_IF(debug_flag, "decisionMulti");
  uint32_t batch_size = tuning_buf_list.size();
  for (uint32_t batch_index = 0; batch_index < batch_size; batch_index++) {
    decision(&tuning_buf_list[batch_index], ctrl_list[batch_index]);
  }
  return 0;
}

template <class T>
bool HwBlockTNC<T>::writeCtrl(TuningBuffer* /* tuning_buf */,
                              v1_0::IspBlockControl* ctrl,
                              void* /* param_ptr */) {
  bool debug_flag = BaseClass::getDebugFlag();
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  auto pTncMgr =
      TncMgr::getInstance(BaseClass::getSensorIdx(), BaseClass::getUserId());

  if (pTncMgr == nullptr) {
    HAL_LLE1("tnc mgr is null !");
    return -1;
  }

  if (!ctrl->base->tnc_info.isTNCValid) {
    ctrl->base->tnc_info.isTNCValid = true;
    // Pack GTM Curve to Array for TNR FW
    pTncMgr->getGTM_Curve(&(ctrl->base->tnc_info.gtm_curve[0]));
  }

  HAL_LLD2_IF(
      debug_flag & MTK_ISP_PERFRAME_LOG,
      "TNC GTM Write Control stage(%d), tnc_valid(%d)",
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage,
      ctrl->base->tnc_info.isTNCValid);

  return true;
}

template <class T>
int HwBlockTNC<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  const bool is_enable = BaseClass::isEnable(ctrl) ||
                         BaseClass::isEnable(ctrl, kSubModuleTNC_HFE) ||
                         BaseClass::isEnable(ctrl, kSubModuleTNC_BCE) ||
                         BaseClass::isEnable(ctrl, kSubModuleTNC_GTM) ||
                         BaseClass::isEnable(ctrl, kSubModuleTNC_LME) ||
                         BaseClass::isEnable(ctrl, kSubModuleTNC_C3D);

  if (is_enable) {
    auto pTncMgr =
        TncMgr::getInstance(BaseClass::getSensorIdx(), BaseClass::getUserId());

    if (pTncMgr == nullptr) {
      HAL_LLE1("tnc mgr is null !");
      return -1;
    }

    // decide stage
    constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
        isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                            : NSIspTuning::IDXCACHE_STAGE_P2;

    // decide sub group ID
    constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

    // metabuf struct
    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);

    // (Capture Case)
    // Sync TNC setting which calculated in F1 stage for AI-COLOR.
    if ((ctrl->base_imgsys->is_capture) &&
        (ctrl->tnc_f0_f1_sync_info.valid == true)) {
      HAL_LLD2_IF(
          debug_flag & MTK_ISP_PERFRAME_LOG,
          "[Frame:%lu][feature(%d/%s)][stage(%d/%s)] "
          "Sync TNC setting from imgstato_1 buffer.",
          ctrl->base->u8Id,
          ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eFeature,
          Feature_str[ctrl->base_imgsys->rMapping_Info_with_sys_info
                          .mapping_info.eFeature]
              .c_str(),
          ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage,
          Stage_str[ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info
                        .eStage]
              .c_str());
      memcpy(
          p_regs,
          reinterpret_cast<void*>(ctrl->tnc_f0_f1_sync_info.tnc_f1_reg.getVa()),
          ctrl->tnc_f0_f1_sync_info.tnc_f1_reg.getBufferSize());
      memcpy(p_param,
             reinterpret_cast<void*>(
                 ctrl->tnc_f0_f1_sync_info.tnc_f1_param.getVa()),
             ctrl->tnc_f0_f1_sync_info.tnc_f1_param.getBufferSize());
      return 0;
    }

    // history buffer
    bool bHistoryValid = false;
    ISP_HISTORY_T* pisp_hist =
        reinterpret_cast<ISP_HISTORY_T*>(ctrl->buf_isp_history.getVa());
    if (pisp_hist && pisp_hist->tnc_hist.isHistoryValid) {
      bHistoryValid = true;
    }

    // (Preview Case)
    // Sync TNC setting which calculated in processToneGain F0 stage.
    if (bHistoryValid) {
      HAL_LLD2_IF(
          debug_flag & MTK_ISP_PERFRAME_LOG,
          "[Frame:%lu][feature(%d/%s)][stage(%d/%s)] "
          "Sync TNC setting from history buffer.",
          ctrl->base->u8Id,
          ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eFeature,
          Feature_str[ctrl->base_imgsys->rMapping_Info_with_sys_info
                          .mapping_info.eFeature]
              .c_str(),
          ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage,
          Stage_str[ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info
                        .eStage]
              .c_str());
      memcpy(p_regs, pisp_hist->tnc_hist.hw_reg, sizeof(RegType));
      memcpy(p_param, pisp_hist->tnc_hist.sw_param, sizeof(ParamType));
      return 0;
    }

    // TIGGM, TGGM from ctrl
    IspPerframeControl::_ggm_info& ggm_info = ctrl->base->ggm_info;
    int32_t ggm_info_log_en =
        mtk::isphal::GET_PROP("vendor.debug.isp.ggm.info_log", 0);
    // TIGGM
    p_regs->TNC_TIGGM_CTRL.bits.TNC_TIGGM_LNR =
        (!(ggm_info.is_r1_en || ggm_info.is_t1_en)) ||
        (ctrl->base->tone_map_mode == kToneMapModeMaual);
    if (!p_regs->TNC_TIGGM_CTRL.bits.TNC_TIGGM_LNR) {
      memcpy(p_regs->TNC_TIGGM_LUT, ggm_info.tiggm_lut,
             sizeof(p_regs->TNC_TIGGM_LUT));
      p_regs->TNC_TIGGM_CTRL.bits.TNC_TIGGM_END_VAR = ggm_info.tiggm_end_var;
      p_regs->TNC_TIGGM_CTRL.bits.TNC_TIGGM_EXTREME_VAR_DIFF =
          ggm_info.tiggm_extreme_end_var;
    }
    if (ggm_info_log_en) {
      for (int lut_id = 0; lut_id < 256; lut_id++)
        HAL_LLD1("[TIGGM][LUT ID: %03d] TNC_TIGGM_LUT(0x%08x)", lut_id,
                 p_regs->TNC_TIGGM_LUT[lut_id].val);
    }
    auto pGgmMgr =
        GgmMgr::getInstance(BaseClass::getSensorIdx(), BaseClass::getUserId());
    // TGGM
    if (ctrl->base->tone_map_mode == kToneMapModeMaual) {
      // ITS set manual gamma curve through TGGM
      p_regs->TNC_TGGM_CTRL.bits.TNC_TGGM_LNR = 0;
      int32_t end_var = ISP_STANDARD_GGM_ENDVAR;
      pGgmMgr->getGGM(p_regs->TNC_TGGM_LUT);
      pGgmMgr->getEndVar(end_var);
      p_regs->TNC_TGGM_CTRL.bits.TNC_TGGM_END_VAR = end_var;
      p_regs->TNC_TGGM_CTRL.bits.TNC_TGGM_RMP_VAR = 15;
    } else {
      // check ggm info source
      if (((ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info
                .eAction != EAction_Capture) &&
           (ggm_info.ggm_source == GroupType::SubGroupId_T1)) ||
          ((ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info
                .eAction == EAction_Capture) &&
           (ggm_info.ggm_source != GroupType::SubGroupId_T1))) {
        HAL_LLE1(
            "[SensorIdx:%d][userId:0x%lx][Req:0x%lx] "
            "TGGM source not ok. Capture(%d), TGGM Source(%d)",
            BaseClass::getSensorIdx(), BaseClass::getUserId(), ctrl->base->u8Id,
            (ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info
                 .eAction == EAction_Capture),
            ggm_info.ggm_source);
      }
      p_regs->TNC_TGGM_CTRL.bits.TNC_TGGM_LNR = (ggm_info.ggm_source == -1);
      if (!p_regs->TNC_TGGM_CTRL.bits.TNC_TGGM_LNR) {
        memcpy(p_regs->TNC_TGGM_LUT, ggm_info.tggm_lut,
               sizeof(p_regs->TNC_TGGM_LUT));
        p_regs->TNC_TGGM_CTRL.bits.TNC_TGGM_END_VAR = ggm_info.tggm_end_var;
        p_regs->TNC_TGGM_CTRL.bits.TNC_TGGM_RMP_VAR = 15;
      }
    }
    pGgmMgr->updateGGM(p_regs->TNC_TGGM_LUT);
    pGgmMgr->updateEndVar(p_regs->TNC_TGGM_CTRL.bits.TNC_TGGM_END_VAR);
    if (ggm_info_log_en) {
      HAL_LLD1("[GMA_TGGM] Capture(%d), TGGM Source(%d), TGGM[255](%d)",
               (ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info
                    .eAction == EAction_Capture),
               ggm_info.ggm_source, ggm_info.tggm_lut[255]);
      for (int lut_id = 0; lut_id < 256; lut_id++) {
        HAL_LLD1(
            "[TGGM][LUT ID: %03d] TNC_TGGM_LUT(0x%08x) "
            "(R, G, B) = (%d, %d, %d)",
            lut_id, p_regs->TNC_TGGM_LUT[lut_id].val,
            p_regs->TNC_TGGM_LUT[lut_id].bits.TNC_TGGM_R_LUT,
            p_regs->TNC_TGGM_LUT[lut_id].bits.TNC_TGGM_G_LUT,
            p_regs->TNC_TGGM_LUT[lut_id].bits.TNC_TGGM_B_LUT);
      }
    }
    // G2C
    p_regs->TNC_G2C_CONV_0B.bits.TNC_G2C_Y_OFST = 0;
    p_regs->TNC_G2C_CONV_1B.bits.TNC_G2C_U_OFST = 0;
    p_regs->TNC_G2C_CONV_2B.bits.TNC_G2C_V_OFST = 0;
    p_regs->TNC_G2C_CONV_0A.bits.TNC_G2C_CNV_00 = ISP_STANDARD_G2C_CNV_00;
    p_regs->TNC_G2C_CONV_0A.bits.TNC_G2C_CNV_01 = ISP_STANDARD_G2C_CNV_01;
    p_regs->TNC_G2C_CONV_0B.bits.TNC_G2C_CNV_02 = ISP_STANDARD_G2C_CNV_02;
    p_regs->TNC_G2C_CONV_1A.bits.TNC_G2C_CNV_10 = ISP_STANDARD_G2C_CNV_10;
    p_regs->TNC_G2C_CONV_1A.bits.TNC_G2C_CNV_11 = ISP_STANDARD_G2C_CNV_11;
    p_regs->TNC_G2C_CONV_1B.bits.TNC_G2C_CNV_12 = ISP_STANDARD_G2C_CNV_12;
    p_regs->TNC_G2C_CONV_2A.bits.TNC_G2C_CNV_20 = ISP_STANDARD_G2C_CNV_20;
    p_regs->TNC_G2C_CONV_2A.bits.TNC_G2C_CNV_21 = ISP_STANDARD_G2C_CNV_21;
    p_regs->TNC_G2C_CONV_2B.bits.TNC_G2C_CNV_22 = ISP_STANDARD_G2C_CNV_22;

    // C2G
    p_regs->TNC_C2G_CONV_0B.bits.TNC_C2G_Y_OFST = 0;
    p_regs->TNC_C2G_CONV_1B.bits.TNC_C2G_U_OFST = 0;
    p_regs->TNC_C2G_CONV_2B.bits.TNC_C2G_V_OFST = 0;
    p_regs->TNC_C2G_CONV_0A.bits.TNC_C2G_CNV_00 = ISP_STANDARD_C2G_CNV_00;
    p_regs->TNC_C2G_CONV_0A.bits.TNC_C2G_CNV_01 = ISP_STANDARD_C2G_CNV_01;
    p_regs->TNC_C2G_CONV_0B.bits.TNC_C2G_CNV_02 = ISP_STANDARD_C2G_CNV_02;
    p_regs->TNC_C2G_CONV_1A.bits.TNC_C2G_CNV_10 = ISP_STANDARD_C2G_CNV_10;
    p_regs->TNC_C2G_CONV_1A.bits.TNC_C2G_CNV_11 = ISP_STANDARD_C2G_CNV_11;
    p_regs->TNC_C2G_CONV_1B.bits.TNC_C2G_CNV_12 = ISP_STANDARD_C2G_CNV_12;
    p_regs->TNC_C2G_CONV_2A.bits.TNC_C2G_CNV_20 = ISP_STANDARD_C2G_CNV_20;
    p_regs->TNC_C2G_CONV_2A.bits.TNC_C2G_CNV_21 = ISP_STANDARD_C2G_CNV_21;
    p_regs->TNC_C2G_CONV_2B.bits.TNC_C2G_CNV_22 = ISP_STANDARD_C2G_CNV_22;

    if (ctrl->base->standard_enable) {
      // G2C
      p_regs->TNC_G2C_CONV_0B.bits.TNC_G2C_Y_OFST = 0;
      p_regs->TNC_G2C_CONV_1B.bits.TNC_G2C_U_OFST = 0;
      p_regs->TNC_G2C_CONV_2B.bits.TNC_G2C_V_OFST = 0;
      p_regs->TNC_G2C_CONV_0A.bits.TNC_G2C_CNV_00 = ISP_HDR10P_G2C_CNV_00;
      p_regs->TNC_G2C_CONV_0A.bits.TNC_G2C_CNV_01 = ISP_HDR10P_G2C_CNV_01;
      p_regs->TNC_G2C_CONV_0B.bits.TNC_G2C_CNV_02 = ISP_HDR10P_G2C_CNV_02;
      p_regs->TNC_G2C_CONV_1A.bits.TNC_G2C_CNV_10 = ISP_HDR10P_G2C_CNV_10;
      p_regs->TNC_G2C_CONV_1A.bits.TNC_G2C_CNV_11 = ISP_HDR10P_G2C_CNV_11;
      p_regs->TNC_G2C_CONV_1B.bits.TNC_G2C_CNV_12 = ISP_HDR10P_G2C_CNV_12;
      p_regs->TNC_G2C_CONV_2A.bits.TNC_G2C_CNV_20 = ISP_HDR10P_G2C_CNV_20;
      p_regs->TNC_G2C_CONV_2A.bits.TNC_G2C_CNV_21 = ISP_HDR10P_G2C_CNV_21;
      p_regs->TNC_G2C_CONV_2B.bits.TNC_G2C_CNV_22 = ISP_HDR10P_G2C_CNV_22;

      // C2G
      p_regs->TNC_C2G_CONV_0B.bits.TNC_C2G_Y_OFST = 0;
      p_regs->TNC_C2G_CONV_1B.bits.TNC_C2G_U_OFST = 0;
      p_regs->TNC_C2G_CONV_2B.bits.TNC_C2G_V_OFST = 0;
      p_regs->TNC_C2G_CONV_0A.bits.TNC_C2G_CNV_00 = ISP_HDR10P_C2G_CNV_00;
      p_regs->TNC_C2G_CONV_0A.bits.TNC_C2G_CNV_01 = ISP_HDR10P_C2G_CNV_01;
      p_regs->TNC_C2G_CONV_0B.bits.TNC_C2G_CNV_02 = ISP_HDR10P_C2G_CNV_02;
      p_regs->TNC_C2G_CONV_1A.bits.TNC_C2G_CNV_10 = ISP_HDR10P_C2G_CNV_10;
      p_regs->TNC_C2G_CONV_1A.bits.TNC_C2G_CNV_11 = ISP_HDR10P_C2G_CNV_11;
      p_regs->TNC_C2G_CONV_1B.bits.TNC_C2G_CNV_12 = ISP_HDR10P_C2G_CNV_12;
      p_regs->TNC_C2G_CONV_2A.bits.TNC_C2G_CNV_20 = ISP_HDR10P_C2G_CNV_20;
      p_regs->TNC_C2G_CONV_2A.bits.TNC_C2G_CNV_21 = ISP_HDR10P_C2G_CNV_21;
      p_regs->TNC_C2G_CONV_2B.bits.TNC_C2G_CNV_22 = ISP_HDR10P_C2G_CNV_22;
    }

    // C3D
    if (BaseClass::isEnable(ctrl, kSubModuleTNC_C3D)) {
       cache_info.modules_for_read.reset();
       cache_info.modules_for_write.reset();
       cache_info.cache_buffer_for_read[m_module_enum] = nullptr;
       cache_info.cache_buffer_for_write[m_module_enum] = nullptr;


      if (!ctrl->base_imgsys->is_capture &&
            ctrl->c3d_tbl_custom_enable == 0) {
         cache_keys.key_array[0].nvram_index =
           ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->idxBase[
             EModuleDB_FW_COLOR];

         // search cache
          auto tuning_cache_mgr =
            TuningCacheMgr::getInstance(BaseClass::getSensorIdx(),
                                        BaseClass::getUserId());
          tuning_cache_mgr->searchCacheForRead(
            &cache_keys, &(ctrl->system_info),
            &cache_info);

          ctrl->cache_info.cache_buffer_for_read[m_module_enum] =
            cache_info.cache_buffer_for_read[m_module_enum];
          ctrl->cache_info.modules_for_read.set(m_module_enum,
            cache_info.modules_for_read.test(m_module_enum));
          ctrl->cache_info.cache_buffer_for_write[m_module_enum] =
            cache_info.cache_buffer_for_write[m_module_enum];
          ctrl->cache_info.modules_for_write.set(m_module_enum,
            cache_info.modules_for_write.test(m_module_enum));
      }

      color_DBType db_data = {};
      auto _provider = static_cast<TuningProviderType*>(provider);
      auto err = _provider->readData<GroupType, color_DBType>(&db_data, e_stage,
                                                              sub_gid, ctrl);
      {
        ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(
            NSCam::Utils::ULog::MOD_HALISP_REQUEST, "fwAlgocalculateCOLOR",
            1000, 2000, "HalISP_COLOR", IS_BUILD_USER);
        pTncMgr->fwAlgoCalculateCOLOR(
            ctrl, BaseClass::isEnable(ctrl, kSubModuleTNC_C3D), db_data,
            p_regs);
      }
    }

    // Tone (GTM / BCE / LME / HFE)
    bool bToneEbable = (BaseClass::isEnable(ctrl, kSubModuleTNC_HFE) ||
                        BaseClass::isEnable(ctrl, kSubModuleTNC_BCE) ||
                        BaseClass::isEnable(ctrl, kSubModuleTNC_GTM) ||
                        BaseClass::isEnable(ctrl, kSubModuleTNC_LME));

    if (bToneEbable || ctrl->isTnrNeedGtm) {
      {
        ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(
            NSCam::Utils::ULog::MOD_HALISP_REQUEST, "fwAlgocalculateTNC", 1000,
            2000, "HalISP_TNC", IS_BUILD_USER);
        pTncMgr->fwAlgoCalculate_TNC(ctrl, p_regs);
      }

      // Pack GTM Curve to Array for TNR FW
      writeCtrl(tuning_buf, ctrl, p_regs);

      // HFE
      RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
      auto _provider = static_cast<TuningProviderType*>(provider);
      auto err = _provider->readData<GroupType, tnchfe_DBType>(
        reinterpret_cast<tnchfe_DBType*>(p_regs), e_stage, sub_gid, ctrl);
      // if (storeToLocal(tuning_buf, &db_data_hfe, ctrl, kSubModuleTNC_HFE))
      //   HAL_LLE1("HFE read data fail!");

      // HFR
      _provider = static_cast<TuningProviderType*>(provider);
      err = _provider->readData<GroupType, tnchfr_DBType>(
        reinterpret_cast<tnchfr_DBType*>(p_regs), e_stage, sub_gid, ctrl);
      // if (storeToLocal(tuning_buf, &db_data_hfr, ctrl, kSubModuleTNC_HFR))
      //   HAL_LLE1("HFR read data fail!");

      if (pisp_hist && !pisp_hist->tnc_hist.isHistoryValid) {
        HAL_LLD2_IF(
            debug_flag & MTK_ISP_PERFRAME_LOG,
            "[Frame:%lu][feature(%d/%s)][stage(%d/%s)] "
            "Store TNC setting to history buffer.",
            ctrl->base->u8Id,
            ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info
                .eFeature,
            Feature_str[ctrl->base_imgsys->rMapping_Info_with_sys_info
                            .mapping_info.eFeature]
                .c_str(),
            ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage,
            Stage_str[ctrl->base_imgsys->rMapping_Info_with_sys_info
                          .mapping_info.eStage]
                .c_str());
        pisp_hist->tnc_hist.hw_reg = p_regs;
        pisp_hist->tnc_hist.sw_param = p_param;
        pisp_hist->tnc_hist.isHistoryValid = true;
      }
    }
  }

  return 0;
}

template <class T>
int HwBlockTNC<T>::getNvramMulti(
    std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
    mtk::isphal::v1::ITuningDataProvider* provider,
    std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
  bool debug_flag = BaseClass::getDebugFlag();
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "getNvramMulti");

  uint32_t batch_size = tuning_buf_list.size();
  auto _provider = static_cast<TuningProviderType*>(provider);
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // find stages which enable TNC (the last one should be F0 stage)
  for (int32_t batch_index = batch_size - 1; batch_index >= 0; batch_index--) {
    if (ctrl_list[batch_index]->base_imgsys->is_enable_tnc) {
      HAL_LLD2_IF(
          debug_flag & MTK_ISP_PERFRAME_LOG,
          "[Frame:%lu] TNC is enable in stage(%d/%s)",
          ctrl_list[batch_index]->base->u8Id,
          ctrl_list[batch_index]
              ->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage,
          Stage_str[ctrl_list[batch_index]
                        ->base_imgsys->rMapping_Info_with_sys_info.mapping_info
                        .eStage]
              .c_str());

      _provider->queryTuningIdxAllModuleImgSys(0, ctrl_list[batch_index],
                                               e_stage);

      getNvram(&tuning_buf_list[batch_index], provider, ctrl_list[batch_index]);
    }
  }

  return 0;
}

template <class T>
int HwBlockTNC<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int sub_module_idx) {
  if (db_data == nullptr)
    return -1;

  if (sub_module_idx == kSubModuleTNC_HFE) {
    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    const tnchfe_DBType* _db_data = static_cast<const tnchfe_DBType*>(db_data);
    SET_REG_FROM_DB_PTR(TNC_HFE_V_RNG_A, _db_data, TNC_HFE_V_RNG1);
    SET_REG_FROM_DB_PTR(TNC_HFE_V_RNG_A, _db_data, TNC_HFE_V_RNG2);
    SET_REG_FROM_DB_PTR(TNC_HFE_V_RNG_B, _db_data, TNC_HFE_V_RNG3);
    SET_REG_FROM_DB_PTR(TNC_HFE_V_RNG_B, _db_data, TNC_HFE_V_RNG4);
    SET_REG_FROM_DB_PTR(TNC_HFE_H_RNG_A, _db_data, TNC_HFE_H_RNG1);
    SET_REG_FROM_DB_PTR(TNC_HFE_H_RNG_A, _db_data, TNC_HFE_H_RNG2);
    SET_REG_FROM_DB_PTR(TNC_HFE_H_RNG_B, _db_data, TNC_HFE_H_RNG3);
    SET_REG_FROM_DB_PTR(TNC_HFE_H_RNG_B, _db_data, TNC_HFE_H_RNG4);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_CPX, _db_data, TNC_HFE_Y_CPX1);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_CPX, _db_data, TNC_HFE_Y_CPX2);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_CPX, _db_data, TNC_HFE_Y_CPX3);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_CPY, _db_data, TNC_HFE_Y_CPY0);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_CPY, _db_data, TNC_HFE_Y_CPY1);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_CPY, _db_data, TNC_HFE_Y_CPY2);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_CPY, _db_data, TNC_HFE_Y_CPY3);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_SP, _db_data, TNC_HFE_Y_SP0);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_SP, _db_data, TNC_HFE_Y_SP1);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_SP, _db_data, TNC_HFE_Y_SP2);
    SET_REG_FROM_DB_PTR(TNC_HFE_Y_SP, _db_data, TNC_HFE_Y_SP3);
    SET_REG_FROM_DB_PTR(TNC_HFE_BLD_CPY, _db_data, TNC_HFE_BLD_CPY0);
    SET_REG_FROM_DB_PTR(TNC_HFE_BLD_CPY, _db_data, TNC_HFE_BLD_CPY1);
    SET_REG_FROM_DB_PTR(TNC_HFE_BLD_CPY, _db_data, TNC_HFE_BLD_CPY2);
    SET_REG_FROM_DB_PTR(TNC_HFE_BLD_CPY, _db_data, TNC_HFE_BLD_CPY3);
    SET_REG_FROM_DB_PTR(TNC_HFE_BLD_SP, _db_data, TNC_HFE_BLD_SP0);
    SET_REG_FROM_DB_PTR(TNC_HFE_BLD_SP, _db_data, TNC_HFE_BLD_SP1);
    SET_REG_FROM_DB_PTR(TNC_HFE_BLD_SP, _db_data, TNC_HFE_BLD_SP2);
    SET_REG_FROM_DB_PTR(TNC_HFE_BLD_SP, _db_data, TNC_HFE_BLD_SP3);
    SET_REG_FROM_DB_PTR(TNC_HFE_PARA, _db_data, TNC_HFE_VERT_SIGMA);
  } else if (sub_module_idx == kSubModuleTNC_HFR) {
    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    const tnchfr_DBType* _db_data = static_cast<const tnchfr_DBType*>(db_data);
    SET_REG_FROM_DB_PTR(TNC_HFR_PARA, _db_data, TNC_HFR_A_POS);
    SET_REG_FROM_DB_PTR(TNC_HFR_PARA, _db_data, TNC_HFR_A_NEG);
    SET_REG_FROM_DB_PTR(TNC_HFR_PARA, _db_data, TNC_HFR_B_POS);
    SET_REG_FROM_DB_PTR(TNC_HFR_PARA, _db_data, TNC_HFR_B_NEG);
  }

  return 0;
}

template <class T>
int HwBlockTNC<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl) ||
                         BaseClass::isEnable(ctrl, kSubModuleTNC_HFE) ||
                         BaseClass::isEnable(ctrl, kSubModuleTNC_BCE) ||
                         BaseClass::isEnable(ctrl, kSubModuleTNC_GTM) ||
                         BaseClass::isEnable(ctrl, kSubModuleTNC_LME) ||
                         BaseClass::isEnable(ctrl, kSubModuleTNC_C3D);

  if (BaseClass::isEnable(ctrl, kSubModuleTNC_C3D)) {
    p_regs->TNC_MODULE_EN.bits.TNC_C3D_ENGINE_EN = 1;
  } else {
    p_regs->TNC_MODULE_EN.bits.TNC_C3D_ENGINE_EN = 0;
  }

  // force disable tone sub module if top control is disable
  if (!BaseClass::isEnable(ctrl, kSubModuleTNC_GTM)) {
    p_regs->TNC_MODULE_EN.bits.TNC_GTM_EN = 0;
  }
  if (!BaseClass::isEnable(ctrl, kSubModuleTNC_BCE)) {
    p_regs->TNC_MODULE_EN.bits.TNC_BCE_EN = 0;
  }
  if (!BaseClass::isEnable(ctrl, kSubModuleTNC_LME)) {
    p_regs->TNC_MODULE_EN.bits.TNC_LME_EN = 0;
  }
  if (!BaseClass::isEnable(ctrl, kSubModuleTNC_HFE)) {
    p_regs->TNC_MODULE_EN.bits.TNC_HFE_EN = 0;
  }

  if (ctrl->base->tone_map_mode == kToneMapModeMaual) {
    p_regs->TNC_MODULE_EN.bits.TNC_LME_EN = 0;
    p_regs->TNC_MODULE_EN.bits.TNC_GTM_EN = 0;
    p_regs->TNC_MODULE_EN.bits.TNC_HFE_EN = 0;
    p_regs->TNC_MODULE_EN.bits.TNC_BCE_EN = 0;
    p_regs->TNC_TIGGM_CTRL.bits.TNC_TIGGM_LNR = 1;
    p_regs->TNC_TGGM_CTRL.bits.TNC_TGGM_LNR = 0;
  }

  // Hack Top Control
  uint32_t u4test = mtk::isphal::GET_PROP("vendor.isp.tnc_sub.disable", 0);
  if (u4test & DISABLE_HFE)
    p_regs->TNC_MODULE_EN.bits.TNC_HFE_EN = 0;
  if (u4test & DISABLE_LME)
    p_regs->TNC_MODULE_EN.bits.TNC_LME_EN = 0;
  if (u4test & DISABLE_BCE)
    p_regs->TNC_MODULE_EN.bits.TNC_BCE_EN = 0;
  if (u4test & DISABLE_GTM)
    p_regs->TNC_MODULE_EN.bits.TNC_GTM_EN = 0;
  if (u4test & DISABLE_C3D)
    p_regs->TNC_MODULE_EN.bits.TNC_C3D_ENGINE_EN = 0;
  if (u4test & DISABLE_TIGGM)
    p_regs->TNC_TIGGM_CTRL.bits.TNC_TIGGM_LNR = 1;
  if (u4test & DISABLE_TGGM)
    p_regs->TNC_TGGM_CTRL.bits.TNC_TGGM_LNR = 1;
  if (u4test & DISABLE_HFR)
    p_regs->TNC_HFR_SAT_CTL.bits.TNC_HFR_SAT_EN = 0;

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  BaseClass::getIspTuningCustom()->getLevelTuningResult(
      eSaturation_Level_Tuning, ctrl->base->saturation_level,
      reinterpret_cast<void*>(p_regs), sizeof(RegType));

  return BaseClass::apply(tuning_buf, ctrl);
}

template <class T>
int HwBlockTNC<T>::applyMulti(
    std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
    std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
  bool debug_flag = BaseClass::getDebugFlag();
  HAL_LLD2_IF(debug_flag, "applyMulti");
  uint32_t batch_size = tuning_buf_list.size();
  for (uint32_t batch_index = 0; batch_index < batch_size; batch_index++) {
    apply(&tuning_buf_list[batch_index], ctrl_list[batch_index]);
  }
  return 0;
}

// realize implementations
#if EN_TNC_D1
template class HwBlockTNC<img_tnc_d1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
