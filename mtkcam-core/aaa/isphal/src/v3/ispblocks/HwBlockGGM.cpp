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
#include <ispblocks/HwBlockGGM.h>

// Dynamic Algo Mgr Header
#include <gma_mgr/gma_mgr.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#define LOG_TAG "HwBlockGGM"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockGGM<T>::HwBlockGGM(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_GGM);
}

template <class T>
bool HwBlockGGM<T>::isEnable(const mtk::isphal::v1_0::IspBlockControl* ctrl,
                             int sub_module_idx) const {
  return (BaseClass::isEnable(ctrl) ||
          (ctrl->base->ggm_info.ggm_source == -1));
}

template <class T>
int HwBlockGGM<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  int ispFunctionGGM = F_TOP_DB_MODULE_GGM_R1;

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      ispFunctionGGM = F_TOP_DB_MODULE_GGM_R1;
    } else if (sub_gid == GroupType::SubGroupId_R2) {
      ispFunctionGGM = F_TOP_DB_MODULE_GGM_R2;
    } else if (sub_gid == GroupType::SubGroupId_R3) {
      ispFunctionGGM = F_TOP_DB_MODULE_GGM_R3;
    }
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    ispFunctionGGM = F_TOP_DB_MODULE_GGM_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionGGM);

  if (mtk::isphal::GET_PROP("vendor.debug.isp.ggm.force_enable", 0)) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p1 GGM
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // GGM R1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bGGM_R1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("GGM_R1", "adb(%d) profile(%d)",
                          !is_enable_dbg, is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R2) {
      // GGM R2
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bGGM_R2;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("GGM_R2", "adb(%d) profile(%d)",
                          !is_enable_dbg, is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R3) {
      // GGM R3
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bGGM_R3;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("GGM_R3", "adb(%d) profile(%d)",
                          !is_enable_dbg, is_enable_profile);

      // AI-3A ggm_r3 enable check
      bool is_ai3a_en = false;
      /*
       * AI-3A will enable in two case:
       *   Case1: MTKCAM_AIAWB_SUPPORT == 1
       *   Case2: vendor.debug.ai3a_flow.enable == 1
       */
#if MTKCAM_AIAWB_SUPPORT
      is_ai3a_en = true;
#else
      if (ctrl->base->ggm_info.is_ai3a_en) {
        is_ai3a_en = true;
      }
#endif
      if (is_ai3a_en && !BaseClass::isEnable(ctrl)) {
        HAL_LLW1("[GGM: %d][EN: %d] Enable ai3a but top control is disable. "
                 "ai3a_enable(%d) disable_adb(%d) top_control(%d).",
                 sub_gid, BaseClass::isEnable(ctrl),
                 is_ai3a_en, is_enable_dbg, is_enable_profile);
      }
    }
  }

  // decistion p2 GGM
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // GGM T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bGGM_T1;

      if (is_enable_dbg || !is_enable_profile ||
          (ctrl->base->tone_map_mode == kToneMapModeMaual))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG(
        "GGM_T1", "adb(%d) profile(%d) Auto-ToneMapMode(%d)",
        !is_enable_dbg, is_enable_profile,
        !(ctrl->base->tone_map_mode == kToneMapModeMaual));
    }
  }

  return 0;
}

template <class T>
bool HwBlockGGM<T>::writeCtrl(TuningBuffer* tuning_buf,
                              mtk::isphal::v1_0::IspBlockControl* ctrl,
                              void* param_ptr) {
  return true;
}

template <class T>
int HwBlockGGM<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;
  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  IspPerframeControl::_ggm_info& ggm_info = ctrl->base->ggm_info;

  // GGM_R3 use curve from AI-3A
  if (sub_gid != GroupType::SubGroupId_R3) {
    if ((ggm_info.ggm_source == -1) ||
        (BaseClass::isEnable(ctrl) &&
         (e_stage == NSIspTuning::IDXCACHE_STAGE_P2))) {
      {
        CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "fwAlgoCalculateGMA", 1000, 2000,
                                 "HalISP_GGM");
        auto pGmaMgr = GmaMgr::getInstance(BaseClass::getSensorIdx(),
                                           BaseClass::getUserId());
        int32_t gma_ret = pGmaMgr->fwAlgoCalculateGMA(ctrl,
                              (e_stage == NSIspTuning::IDXCACHE_STAGE_P2));
        if (gma_ret == -1) {
          HAL_LLE1("fwAlgoCalculateGMA fail, disable GMA");
          BaseClass::setEnable(ctrl, false);
        } else {
          ggm_info.ggm_source = sub_gid;
        }
      }
    }
  }

  // Setup ggm_info.
  if (sub_gid == GroupType::SubGroupId_R1) {
    ggm_info.is_r1_en = BaseClass::isEnable(ctrl);
  }
  if (sub_gid == GroupType::SubGroupId_T1) {
    ggm_info.is_t1_en = BaseClass::isEnable(ctrl);
  }

  int ret = storeToLocal(tuning_buf, nullptr, ctrl);

  return ret;
}

template <class T>
int HwBlockGGM<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* /* nvram_data */,
                                const v1_0::IspBlockControl* ctrl,
                                int /*sub_module_idx*/) {
  if (ctrl == nullptr)
    return -1;

  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  IspPerframeControl::_ggm_info& ggm_info = ctrl->base->ggm_info;
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  if (BaseClass::isEnable(ctrl)) {
    // GGM_R3 use curve from AI-3A
    if (sub_gid == GroupType::SubGroupId_R3) {
      memcpy(p_regs->GGM_LUT, ggm_info.ggm_r3_lut, sizeof(p_regs->GGM_LUT));
    } else {
      memcpy(p_regs->GGM_LUT, ggm_info.ggm_lut, sizeof(p_regs->GGM_LUT));
    }
  }
  p_regs->GGM_CTRL.bits.GGM_LNR = !BaseClass::isEnable(ctrl);
  p_regs->GGM_CTRL.bits.GGM_END_VAR = ggm_info.ggm_end_var;
  p_regs->GGM_CTRL.bits.GGM_RMP_VAR = 15;

  if (mtk::isphal::GET_PROP("vendor.debug.isp.ggm.apply_log", 0)) {
    HAL_LLD1("[GGM: %d][EN: %d] LNR(%d) END_VAR(%d) RMP_VAR(%d)",
        sub_gid, BaseClass::isEnable(ctrl), p_regs->GGM_CTRL.bits.GGM_LNR,
        p_regs->GGM_CTRL.bits.GGM_END_VAR, p_regs->GGM_CTRL.bits.GGM_RMP_VAR);
    for (int lut_id = 0; lut_id < DB_GMA_TBL_SIZE; lut_id++)
      HAL_LLD1("[GGM: %d][LUT ID: %03d] GGM_LUT(0x%08x)",
               sub_gid, lut_id, p_regs->GGM_LUT[lut_id]);
  }

  return 0;
}

template <class T>
int HwBlockGGM<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);
  p_regs->GGM_CTRL.bits.GGM_LNR = !is_enable;

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_GGM_R1
template class HwBlockGGM<cam_ggm_r1>;
#endif
#if EN_GGM_R2
template class HwBlockGGM<cam_ggm_r2>;
#endif
#if EN_GGM_R3
template class HwBlockGGM<cam_ggm_r3>;
#endif
#if EN_GGM_T1
template class HwBlockGGM<img_ggm_t1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
