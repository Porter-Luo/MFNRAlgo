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
#include <ispblocks/HwBlockDGN.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockDGN"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockDGN<T>::HwBlockDGN(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_DGN);
}

template <class T>
int HwBlockDGN<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
    isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                        : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  int ispFunctionDGN = F_TOP_DB_MODULE_DGN_R1;
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
      ispFunctionDGN = F_TOP_DB_MODULE_DGN_R1;
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
      ispFunctionDGN = F_TOP_DB_MODULE_DGN_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionDGN);

  // decistion p1 DGN
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // DGN R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDGN_R1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DGN_R1", "adb(%d) profile(%d)",
                    !is_enable_dbg, is_enable_profile);
    }
  }

  // decistion p2 DGN
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // DGN T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDGN_T1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DGN_T1", "adb(%d) profile(%d)",
                    !is_enable_dbg, is_enable_profile);
    }
  }

  return 0;
}

template <class T>
int HwBlockDGN<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  const auto ver = provider->getVersion();
  if (v1::ITuningDataProvider::V0 != ver) {
    HAL_LLE1("TuningDataProvider version is unexpected (v1.%d)", ver);
    return -ENOTSUP;
  }

  ParamType* p_param = BaseClass::getParam(tuning_buf);

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (is_enable) {
      uint32_t gain =
        ctrl->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain;
      int obc_gain = ctrl->base->obc_gain;

      int shift = 0;
      if (ctrl->base->obc_bit_depth - ctrl->base->sensor_raw_bit >= 2) {
        shift = ctrl->base->obc_bit_depth - ctrl->base->sensor_raw_bit - 2;
      }

      gain = (gain * obc_gain / 512 + ((1 << shift) >> 1)) >> shift;

      p_param->gain = gain;
      ctrl->base->dgn_gain = p_param->gain;
    }
  }

  uint32_t fakeTrawDGN =
    mtk::isphal::GET_PROP("vendor.isp.dgn.val", 0);

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (is_enable) {
      uint32_t gain =
        ctrl->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain;
      int obc_gain = ctrl->base->obc_gain;

      int shift = 0;
      if (ctrl->base->obc_bit_depth - ctrl->base->sensor_raw_bit >= 2) {
        shift = ctrl->base->obc_bit_depth - ctrl->base->sensor_raw_bit - 2;
      }

      p_param->gain = (fakeTrawDGN != 0)?
        fakeTrawDGN:
        (gain * obc_gain / 512 + ((1 << shift) >> 1)) >> shift;
      ctrl->base->dgn_gain = p_param->gain;
    }
  }

  return 0;
}

template<class T>
int HwBlockDGN<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_DGN_R1
template class HwBlockDGN<cam_dgn_r1>;
#endif
#if EN_DGN_R1W
template class HwBlockDGN<cam_dgn_r1w>;
#endif
#if EN_DGN_T1
template class HwBlockDGN<img_dgn_t1>;
#endif
};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
