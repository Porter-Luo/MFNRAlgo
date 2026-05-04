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
#include <ispblocks/HwBlockHLR.h>

// Dynamic Algo Manager
#include <hlr_mgr/hlr_mgr.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#define LOG_TAG "HwBlockHLR"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockHLR<T>::HwBlockHLR(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_HLR);
}

template <class T>
int HwBlockHLR<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  int ispFunctionHLR = F_TOP_DB_MODULE_HLR_R1;
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ispFunctionHLR = F_TOP_DB_MODULE_HLR_R1;
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    ispFunctionHLR = F_TOP_DB_MODULE_HLR_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionHLR);

  if (mtk::isphal::GET_PROP("vendor.debug.isp.hlr.force_enable", 0)) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p1 HLR
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // HLR R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bHLR_R1;

      if (is_enable_dbg || !is_enable_profile ||
          (ctrl->base->tone_map_mode == kToneMapModeMaual) ||
          !ctrl->base->ltm_info.ltm_valid || ctrl->base->aov_mode)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("HLR_R1", "adb(%d) profile(%d) Auto-ToneMapMode(%d)",
                          !is_enable_dbg, is_enable_profile,
                          (ctrl->base->tone_map_mode != kToneMapModeMaual));
    }
  }

  // decistion p2 HLR
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // HLR T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bHLR_T1;

      if (is_enable_dbg || !is_enable_profile ||
          (ctrl->base->tone_map_mode == kToneMapModeMaual) ||
          !ctrl->base->ltm_info.ltm_valid)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("HLR_T1", "adb(%d) profile(%d) Auto-tonemapmode(%d)",
                          !is_enable_dbg, is_enable_profile,
                          (ctrl->base->tone_map_mode != kToneMapModeMaual));
    }
  }

  return 0;
}

template <class T>
int HwBlockHLR<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  const auto ver = provider->getVersion();
  if (v1::ITuningDataProvider::V0 != ver) {
    MTKISPHAL_LOGE("TuningDataProvider version is unexpected (v1.%d)", ver);
    return -ENOTSUP;
  }
  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  int ret = 0;

  // get Nvram HLR
  if (BaseClass::isEnable(ctrl)) {
    {
      CAM_TRACE_NAME("fwAlgocalculateHLR");
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "fwAlgocalculateHLR timeout", 5000, 5000,
                                 "HalISP_HLR");
      // prepare calculate result
      hlr_output_t tmpAlgoOut = {0};

      AAA_TRACE_ALG(calculateHLR_Smooth);

      auto pHlrMgr = HlrMgr::getInstance(BaseClass::getSensorIdx(),
                                         BaseClass::getUserId());
      int32_t hlr_ret = pHlrMgr->fwAlgoCalculateHLR(
          ctrl, tmpAlgoOut, (e_stage == NSIspTuning::IDXCACHE_STAGE_P2));

      if (hlr_ret == -1) {
        MTKISPHAL_LOGE("[%s] fwAlgoCalculateHLR fail, disable HLR",
                       __FUNCTION__);
        BaseClass::setEnable(ctrl, false);
      }

      AAA_TRACE_END_ALG;

      ret = storeToLocal(tuning_buf, &tmpAlgoOut, ctrl);
    }
  }

  if (sub_gid == GroupType::SubGroupId_R1) {
    ctrl->base->hlr_info.hlr_en = BaseClass::isEnable(ctrl);
  }

  return ret;
}

template <class T>
int HwBlockHLR<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* nvram_data,
                                const v1_0::IspBlockControl* /* ctrl */,
                                int /* sub_module_idx */) {
  if (nvram_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  const hlr_output_t* _nvram_data =
      static_cast<const hlr_output_t*>(nvram_data);
  p_regs->HLR_EST_Y0.val = _nvram_data->hlr_out_hw_setting.hlr_est_y0;
  p_regs->HLR_EST_Y1.val = _nvram_data->hlr_out_hw_setting.hlr_est_y1;
  p_regs->HLR_EST_Y2.val = _nvram_data->hlr_out_hw_setting.hlr_est_y2;
  p_regs->HLR_EST_Y3.val = _nvram_data->hlr_out_hw_setting.hlr_est_y3;
  p_regs->HLR_EST_X0.val = _nvram_data->hlr_out_hw_setting.hlr_est_x0;
  p_regs->HLR_EST_X1.val = _nvram_data->hlr_out_hw_setting.hlr_est_x1;
  p_regs->HLR_EST_X2.val = _nvram_data->hlr_out_hw_setting.hlr_est_x2;
  p_regs->HLR_EST_X3.val = _nvram_data->hlr_out_hw_setting.hlr_est_x3;
  p_regs->HLR_EST_S0.val = _nvram_data->hlr_out_hw_setting.hlr_est_s0;
  p_regs->HLR_EST_S1.val = _nvram_data->hlr_out_hw_setting.hlr_est_s1;
  p_regs->HLR_EST_S2.val = _nvram_data->hlr_out_hw_setting.hlr_est_s2;
  p_regs->HLR_LMG.val = _nvram_data->hlr_out_hw_setting.hlr_est_lmg;
  p_regs->HLR_PRT.val = _nvram_data->hlr_out_hw_setting.hlr_est_prt;
  p_regs->HLR_CLP.val = _nvram_data->hlr_out_hw_setting.hlr_est_clp;
  p_regs->HLR_EFCT.val = _nvram_data->hlr_out_hw_setting.hlr_est_efct;
  p_regs->HLR_EST_DYN.val = _nvram_data->hlr_out_hw_setting.hlr_est_est_dyn;
  p_regs->HLR_LINK.val = _nvram_data->hlr_out_hw_setting.hlr_est_link;

  MTKISPHAL_LOGD_IF(
      mtk::isphal::GET_PROP("vendor.debug.isp.hlr.apply_log", 0),
      "[%s][HLR REG]"
      " est_y0(0x%08x) est_y1(0x%08x) est_y2(0x%08x) est_y3(0x%08x)"
      " est_x0(0x%08x) est_x1(0x%08x) est_x2(0x%08x) est_x3(0x%08x)"
      " est_s0(0x%08x) est_s1(0x%08x) est_s2(0x%08x) lmg(0x%08x) prt(0x%08x)"
      " clp(0x%08x) efct(0x%08x) est_dyn(0x%08x) link(0x%08x)",
      __FUNCTION__, p_regs->HLR_EST_Y0.val, p_regs->HLR_EST_Y1.val,
      p_regs->HLR_EST_Y2.val, p_regs->HLR_EST_Y3.val, p_regs->HLR_EST_X0.val,
      p_regs->HLR_EST_X1.val, p_regs->HLR_EST_X2.val, p_regs->HLR_EST_X3.val,
      p_regs->HLR_EST_S0.val, p_regs->HLR_EST_S1.val, p_regs->HLR_EST_S2.val,
      p_regs->HLR_LMG.val, p_regs->HLR_PRT.val, p_regs->HLR_CLP.val,
      p_regs->HLR_EFCT.val, p_regs->HLR_EST_DYN.val, p_regs->HLR_LINK.val);

  return 0;
}

template <class T>
int HwBlockHLR<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
template class HwBlockHLR<cam_hlr_r1>;
#ifndef TRAW_WO_RAW_MOD
template class HwBlockHLR<img_hlr_t1>;
#endif
};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
