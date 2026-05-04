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
#define LOG_TAG "HwBlockNDG"
#include <ispblocks/HwBlockNDG.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <isp_feature.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <ctime>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockNDG<T>::HwBlockNDG(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_NDG);
}

template <class T>
int HwBlockNDG<T>::decision(TuningBuffer* /* tuning_buf */,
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

  const bool is_enable_profile_r1 =
    ctrl->function_control.test(F_TOP_DB_MODULE_NDG_R1);

  const bool is_enable_profile_t1 =
    ctrl->function_control.test(F_TOP_DB_MODULE_NDG_T1);

  const bool is_enable_profile_d1 =
    ctrl->function_control.test(F_TOP_DB_MODULE_NDG_D1);

  const bool is_enable_profile_d2 =
    ctrl->function_control.test(F_TOP_DB_MODULE_NDG_D2);

  const bool is_enable_profile_d3 =
    ctrl->function_control.test(F_TOP_DB_MODULE_NDG_D3);

  // decistion p1 NDG
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
      // NDG R1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bNDG_R1;
      if (is_enable_dbg || !is_enable_profile_r1)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4("NDG_R1", "adb(%d) profile(%d)",
                    !is_enable_dbg, is_enable_profile_r1);
  }

  // decistion p2 NDG
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // NDG T1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bNDG_T1;
      if (is_enable_dbg || !is_enable_profile_t1)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4("NDG_T1", "adb(%d) profile(%d)",
                    !is_enable_dbg, is_enable_profile_t1);
    } else if (sub_gid == GroupType::SubGroupId_D1) {
      // NDG D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bNDG_D1;

      if (is_enable_dbg || !is_enable_profile_d1)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4("NDG_D1", "adb(%d) profile(%d)",
                    !is_enable_dbg, is_enable_profile_d1);
    } else if (sub_gid == GroupType::SubGroupId_D2) {
      // NDG D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bNDG_D2;

      if (is_enable_dbg || !is_enable_profile_d2)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4("NDG_D2", "adb(%d) profile(%d)",
                    !is_enable_dbg, is_enable_profile_d2);
    } else if (sub_gid == GroupType::SubGroupId_D3) {
      // NDG D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bNDG_D3;

      if (is_enable_dbg || !is_enable_profile_d3)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4("NDG_D3", "adb(%d) profile(%d)",
                    !is_enable_dbg, is_enable_profile_d3);
    }
  }

  return 0;
}

template <class T>
int HwBlockNDG<T>::getNvram(TuningBuffer* /* tuning_buf */,
                            v1::ITuningDataProvider* /* provider */,
                            v1_0::IspBlockControl* /* ctrl */) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  return 0;
}


template<class T>
int HwBlockNDG<T>::apply(TuningBuffer* tuning_buf,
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
    p_regs->NDG_RAN_0.bits.NDG_NOISE_GSEED =
      fwAlgoCalculateNDG();
    p_regs->NDG_RAN_0.bits.NDG_NOISE_SEED0 = 55552;
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_NDG_R1
template class HwBlockNDG<cam_ndg_r1>;
#endif
#if EN_NDG_R1W
template class HwBlockNDG<cam_ndg_r1w>;
#endif
#if EN_NDG_T1
template class HwBlockNDG<img_ndg_t1>;
#endif
#if EN_NDG_D1
template class HwBlockNDG<img_ndg_d1>;
#endif
#if EN_NDG_D2
template class HwBlockNDG<img_ndg_d2>;
#endif
#if EN_NDG_D3
template class HwBlockNDG<img_ndg_d3>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
