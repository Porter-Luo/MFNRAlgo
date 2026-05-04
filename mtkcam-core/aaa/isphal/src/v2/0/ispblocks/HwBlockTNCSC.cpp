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
#include <ispblocks/HwBlockTNCSC.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#define LOG_TAG "HwBlockTNCSC"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockTNCSC<T>::HwBlockTNCSC(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_TNCSC);
}

template <class T>
int HwBlockTNCSC<T>::decision(TuningBuffer* tuning_buf,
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

  // TODO(MTK): Choo enable after crop info ready
  const bool is_enable_profile = true;

  // decistion p2 TNCSC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // TNCSC D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTNCSC_D1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("TNCSC_D1", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
  }

  return 0;
}

template <class T>
int HwBlockTNCSC<T>::getNvram(TuningBuffer* tuning_buf,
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

  int ret = -1;

  if (BaseClass::isEnable(ctrl)) {
    ret = storeToLocal(tuning_buf, nullptr, ctrl);
  }

  return ret;
}

template <class T>
int HwBlockTNCSC<T>::storeToLocal(TuningBuffer* tuning_buf,
                                  const void* /* nvram_data */,
                                  const v1_0::IspBlockControl* ctrl,
                                  int /* sub_module_idx */) {
  if (ctrl == nullptr)
    return -1;

  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  p_regs->TNCSC_C02_D3_CON1.bits.TNCSC_C02_D3_INTERP_MODE = 0;

  p_regs->TNCSC_C2G_D1_CONV_0B.bits.TNCSC_C2G_D1_Y_OFST = 0;
  p_regs->TNCSC_C2G_D1_CONV_1B.bits.TNCSC_C2G_D1_U_OFST = 0;
  p_regs->TNCSC_C2G_D1_CONV_2B.bits.TNCSC_C2G_D1_V_OFST = 0;
  p_regs->TNCSC_C2G_D1_CONV_0A.bits.TNCSC_C2G_D1_CNV_00 =
      ISP_STANDARD_C2G_CNV_00;
  p_regs->TNCSC_C2G_D1_CONV_0A.bits.TNCSC_C2G_D1_CNV_01 =
      ISP_STANDARD_C2G_CNV_01;
  p_regs->TNCSC_C2G_D1_CONV_0B.bits.TNCSC_C2G_D1_CNV_02 =
      ISP_STANDARD_C2G_CNV_02;
  p_regs->TNCSC_C2G_D1_CONV_1A.bits.TNCSC_C2G_D1_CNV_10 =
      ISP_STANDARD_C2G_CNV_10;
  p_regs->TNCSC_C2G_D1_CONV_1A.bits.TNCSC_C2G_D1_CNV_11 =
      ISP_STANDARD_C2G_CNV_11;
  p_regs->TNCSC_C2G_D1_CONV_1B.bits.TNCSC_C2G_D1_CNV_12 =
      ISP_STANDARD_C2G_CNV_12;
  p_regs->TNCSC_C2G_D1_CONV_2A.bits.TNCSC_C2G_D1_CNV_20 =
      ISP_STANDARD_C2G_CNV_20;
  p_regs->TNCSC_C2G_D1_CONV_2A.bits.TNCSC_C2G_D1_CNV_21 =
      ISP_STANDARD_C2G_CNV_21;
  p_regs->TNCSC_C2G_D1_CONV_2B.bits.TNCSC_C2G_D1_CNV_22 =
      ISP_STANDARD_C2G_CNV_22;

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6895)
  if (ctrl->base->hdr10_enable) {
    p_regs->TNCSC_C2G_D1_CONV_0B.bits.TNCSC_C2G_D1_Y_OFST = 0;
    p_regs->TNCSC_C2G_D1_CONV_1B.bits.TNCSC_C2G_D1_U_OFST = 0;
    p_regs->TNCSC_C2G_D1_CONV_2B.bits.TNCSC_C2G_D1_V_OFST = 0;
    p_regs->TNCSC_C2G_D1_CONV_0A.bits.TNCSC_C2G_D1_CNV_00 =
        ISP_HDR10P_C2G_CNV_00;
    p_regs->TNCSC_C2G_D1_CONV_0A.bits.TNCSC_C2G_D1_CNV_01 =
        ISP_HDR10P_C2G_CNV_01;
    p_regs->TNCSC_C2G_D1_CONV_0B.bits.TNCSC_C2G_D1_CNV_02 =
        ISP_HDR10P_C2G_CNV_02;
    p_regs->TNCSC_C2G_D1_CONV_1A.bits.TNCSC_C2G_D1_CNV_10 =
        ISP_HDR10P_C2G_CNV_10;
    p_regs->TNCSC_C2G_D1_CONV_1A.bits.TNCSC_C2G_D1_CNV_11 =
        ISP_HDR10P_C2G_CNV_11;
    p_regs->TNCSC_C2G_D1_CONV_1B.bits.TNCSC_C2G_D1_CNV_12 =
        ISP_HDR10P_C2G_CNV_12;
    p_regs->TNCSC_C2G_D1_CONV_2A.bits.TNCSC_C2G_D1_CNV_20 =
        ISP_HDR10P_C2G_CNV_20;
    p_regs->TNCSC_C2G_D1_CONV_2A.bits.TNCSC_C2G_D1_CNV_21 =
        ISP_HDR10P_C2G_CNV_21;
    p_regs->TNCSC_C2G_D1_CONV_2B.bits.TNCSC_C2G_D1_CNV_22 =
        ISP_HDR10P_C2G_CNV_22;
  }
#endif

  p_regs->TNCSC_IGGM_D1_CTRL.bits.TNCSC_IGGM_D1_LNR =
      !(ctrl->base->ggm_info.is_r1_en || ctrl->base->ggm_info.is_t1_en);
  if (!p_regs->TNCSC_IGGM_D1_CTRL.bits.TNCSC_IGGM_D1_LNR) {
    memcpy(p_regs->TNCSC_IGGM_D1_LUT, ctrl->base->ggm_info.tiggm_lut,
           sizeof(uint32_t) * 256);
    p_regs->TNCSC_IGGM_D1_CTRL.bits.TNCSC_IGGM_D1_END_VAR = 4095;
    p_regs->TNCSC_IGGM_D1_CTRL.bits.TNCSC_IGGM_D1_EXTREME_VAR_DIFF = 0;
  }

  return 0;
}

template <class T>
int HwBlockTNCSC<T>::apply(TuningBuffer* tuning_buf,
                           v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  // TODO(MTK): add implementation here
  // if (is_enable) {
  // }

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
template class HwBlockTNCSC<img_tncsc_d1>;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
