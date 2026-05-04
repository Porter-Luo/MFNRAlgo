/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 *     TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "HwBlockCSMC"
#include <ispblocks/HwBlockCSMC.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE
#include <ai_color_mgr/ai_color_mgr.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockCSMC<T>::HwBlockCSMC(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_CSMC);
}

template <class T>
int HwBlockCSMC<T>::decision(TuningBuffer* /* tuning_buf */,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
    isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                        : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  if (mtk::isphal::GET_PROP("vendor.debug.isp.csmc.force_enable", 0)) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  const bool is_enable_profile =
    ctrl->function_control.test(F_TOP_DB_MODULE_CSMC_D1);

  // decistion p2 CSMC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // CSMC D1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bCSMC_D1;
      const bool is_manual_ccm =
        (ctrl->base->color_correction_mode == kColorCorrectionModeManual ||
        ctrl->base->tone_map_mode == kToneMapModeMaual);

      if (is_enable_dbg || !is_enable_profile || is_manual_ccm)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4("CSMC_D1", "adb(%d) profile(%d)"
                             "is_manual_tone(%d)",
        !is_enable_dbg, is_enable_profile,
        ctrl->base->tone_map_mode == kToneMapModeMaual);
    }
  }

  return 0;
}

template <class T>
int HwBlockCSMC<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  auto _provider = static_cast<TuningProviderType*>(provider);

  DBType db_data = {};
  auto err =
    _provider->readData<GroupType, DBType>(&db_data, e_stage, sub_gid, ctrl);

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  applyDefaultReg(p_regs);

  std::shared_ptr<AiColorMgr> pAiColorMgr =
    AiColorMgr::getInstance(BaseClass::getSensorIdx(), BaseClass::getUserId());

  {
    ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "fwAlgocalculateAICOLOR", 1000, 2000,
                               "HalISP_AICOLOR", IS_BUILD_USER);
    pAiColorMgr->fwAlgocalculateAICOLOR(ctrl, db_data, p_regs);
  }

  return 0;
}

template<class T>
int HwBlockCSMC<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  if (is_enable) {
    if (mtk::isphal::GET_PROP("vendor.debug.isp.csmc.apply_default", 0)) {
      applyDefaultReg(p_regs);
    }
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

template<class T>
void HwBlockCSMC<T>::applyDefaultReg(RegType* p_regs) {
  // Control
  p_regs->CSMC_CM_CONTROL.bits.CSMC_INK_CH = 0;
  p_regs->CSMC_CM_CONTROL.bits.CSMC_W3_WGT_EN = 0;
  p_regs->CSMC_CM_CONTROL.bits.CSMC_W3_EN = 0;
  p_regs->CSMC_CM_CONTROL.bits.CSMC_W2_WGT_EN = 0;
  p_regs->CSMC_CM_CONTROL.bits.CSMC_W2_EN = 0;
  p_regs->CSMC_CM_CONTROL.bits.CSMC_W1_WGT_EN = 0;
  p_regs->CSMC_CM_CONTROL.bits.CSMC_W1_EN = 0;
  p_regs->CSMC_CM_CONTROL.bits.CSMC_CM_BYPASS = 0;

  // W1
  p_regs->CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_POINT0 = 336;
  p_regs->CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_U = 416;
  p_regs->CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_L = 320;

  p_regs->CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT3 = 384;
  p_regs->CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT2 = 368;
  p_regs->CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT1 = 352;

  p_regs->CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_SLOPE1 = 128;
  p_regs->CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_SLOPE0 = 128;
  p_regs->CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_POINT4 = 400;

  p_regs->CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE5 = 128;
  p_regs->CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE4 = 128;
  p_regs->CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE3 = 128;
  p_regs->CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE2 = 128;

  p_regs->CSMC_CM_W1_HUE_4.bits.CSMC_H_W1_WGT_USLOPE = 21;
  p_regs->CSMC_CM_W1_HUE_4.bits.CSMC_H_W1_WGT_LSLOPE = 21;

  p_regs->CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_POINT0 = 192;
  p_regs->CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_U = 992;
  p_regs->CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_L = 32;

  p_regs->CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT3 = 672;
  p_regs->CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT2 = 512;
  p_regs->CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT1 = 352;

  p_regs->CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_SLOPE1 = 128;
  p_regs->CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_SLOPE0 = 128;
  p_regs->CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_POINT4 = 832;

  p_regs->CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE5 = 128;
  p_regs->CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE4 = 128;
  p_regs->CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE3 = 128;
  p_regs->CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE2 = 128;

  p_regs->CSMC_CM_W1_LUMA_4.bits.CSMC_Y_W1_WGT_USLOPE = 17;
  p_regs->CSMC_CM_W1_LUMA_4.bits.CSMC_Y_W1_WGT_LSLOPE = 17;

  p_regs->CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_POINT0 = 16;
  p_regs->CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_U = 56;
  p_regs->CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_L = 8;

  p_regs->CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT3 = 40;
  p_regs->CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT2 = 32;
  p_regs->CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT1 = 24;

  p_regs->CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_SLOPE1 = 128;
  p_regs->CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_SLOPE0 = 128;
  p_regs->CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_POINT4 = 48;

  p_regs->CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE5 = 128;
  p_regs->CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE4 = 128;
  p_regs->CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE3 = 128;
  p_regs->CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE2 = 128;

  p_regs->CSMC_CM_W1_SAT_4.bits.CSMC_S_W1_WGT_USLOPE = 85;
  p_regs->CSMC_CM_W1_SAT_4.bits.CSMC_S_W1_WGT_LSLOPE = 85;

  // W2
  p_regs->CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_POINT0 = 576;
  p_regs->CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_U = 736;
  p_regs->CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_L = 544;

  p_regs->CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT3 = 672;
  p_regs->CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT2 = 640;
  p_regs->CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT1 = 608;

  p_regs->CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_SLOPE1 = 128;
  p_regs->CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_SLOPE0 = 128;
  p_regs->CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_POINT4 = 704;

  p_regs->CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE5 = 128;
  p_regs->CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE4 = 128;
  p_regs->CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE3 = 128;
  p_regs->CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE2 = 128;

  p_regs->CSMC_CM_W2_HUE_4.bits.CSMC_H_W2_WGT_USLOPE = 11;
  p_regs->CSMC_CM_W2_HUE_4.bits.CSMC_H_W2_WGT_LSLOPE = 11;

  p_regs->CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_POINT0 = 192;
  p_regs->CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_U = 992;
  p_regs->CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_L = 32;

  p_regs->CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT3 = 672;
  p_regs->CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT2 = 512;
  p_regs->CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT1 = 352;

  p_regs->CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_SLOPE1 = 128;
  p_regs->CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_SLOPE0 = 128;
  p_regs->CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_POINT4 = 832;

  p_regs->CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE5 = 128;
  p_regs->CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE4 = 128;
  p_regs->CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE3 = 128;
  p_regs->CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE2 = 128;

  p_regs->CSMC_CM_W2_LUMA_4.bits.CSMC_Y_W2_WGT_USLOPE = 17;
  p_regs->CSMC_CM_W2_LUMA_4.bits.CSMC_Y_W2_WGT_LSLOPE = 17;

  p_regs->CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_POINT0 = 26;
  p_regs->CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_U = 116;
  p_regs->CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_L = 8;

  p_regs->CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT3 = 80;
  p_regs->CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT2 = 62;
  p_regs->CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT1 = 44;

  p_regs->CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_SLOPE1 = 128;
  p_regs->CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_SLOPE0 = 128;
  p_regs->CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_POINT4 = 98;

  p_regs->CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE5 = 128;
  p_regs->CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE4 = 128;
  p_regs->CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE3 = 128;
  p_regs->CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE2 = 128;

  p_regs->CSMC_CM_W2_SAT_4.bits.CSMC_S_W2_WGT_USLOPE = 38;
  p_regs->CSMC_CM_W2_SAT_4.bits.CSMC_S_W2_WGT_LSLOPE = 38;

  // W3
  p_regs->CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_POINT0 = 832;
  p_regs->CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_U = 992;
  p_regs->CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_L = 800;

  // to-do
  p_regs->CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT3 = 928;
  p_regs->CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT2 = 896;
  p_regs->CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT1 = 864;

  p_regs->CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_SLOPE1 = 128;
  p_regs->CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_SLOPE0 = 128;
  p_regs->CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_POINT4 = 960;

  p_regs->CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE5 = 128;
  p_regs->CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE4 = 128;
  p_regs->CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE3 = 128;
  p_regs->CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE2 = 128;

  p_regs->CSMC_CM_W3_HUE_4.bits.CSMC_H_W3_WGT_USLOPE = 11;
  p_regs->CSMC_CM_W3_HUE_4.bits.CSMC_H_W3_WGT_LSLOPE = 11;

  p_regs->CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_POINT0 = 523;
  p_regs->CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_U = 1023;
  p_regs->CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_L = 423;

  p_regs->CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT3 = 823;
  p_regs->CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT2 = 723;
  p_regs->CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT1 = 623;

  p_regs->CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_SLOPE1 = 128;
  p_regs->CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_SLOPE0 = 128;
  p_regs->CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_POINT4 = 923;

  p_regs->CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE5 = 128;
  p_regs->CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE4 = 128;
  p_regs->CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE3 = 128;
  p_regs->CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE2 = 128;

  p_regs->CSMC_CM_W3_LUMA_4.bits.CSMC_Y_W3_WGT_USLOPE = 27;
  p_regs->CSMC_CM_W3_LUMA_4.bits.CSMC_Y_W3_WGT_LSLOPE = 27;

  p_regs->CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_POINT0 = 25;
  p_regs->CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_U = 110;
  p_regs->CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_L = 8;

  p_regs->CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT3 = 76;
  p_regs->CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT2 = 59;
  p_regs->CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT1 = 42;

  p_regs->CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_SLOPE1 = 128;
  p_regs->CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_SLOPE0 = 128;
  p_regs->CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_POINT4 = 93;

  p_regs->CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE5 = 128;
  p_regs->CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE4 = 128;
  p_regs->CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE3 = 128;
  p_regs->CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE2 = 128;

  p_regs->CSMC_CM_W3_SAT_4.bits.CSMC_S_W3_WGT_USLOPE = 40;
  p_regs->CSMC_CM_W3_SAT_4.bits.CSMC_S_W3_WGT_LSLOPE = 40;

  return;
}

// realize implementations
#if EN_CSMC_D1
template class HwBlockCSMC<img_csmc_d1>;
#endif



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
