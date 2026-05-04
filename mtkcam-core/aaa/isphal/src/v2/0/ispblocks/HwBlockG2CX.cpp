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
#include <ispblocks/HwBlockG2CX.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#define LOG_TAG "HwBlockG2CX"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockG2CX<T>::HwBlockG2CX(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_G2CX);
}

template <class T>
int HwBlockG2CX<T>::decision(TuningBuffer* tuning_buf,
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

  const bool is_enable_profile =
    ctrl->function_control.test(F_TOP_DB_MODULE_G2CX_T1);

  // decistion p1 G2CX
  // if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
  // }

  // decistion p2 G2CX
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // G2CX T1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bG2CX_T1;

      // G2CX T1
      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("G2CX_T1", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
  }

  return 0;
}

template <class T>
int HwBlockG2CX<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram G2CX
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    // fetch NVRAM data
    DBType db_data = {};
    auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                      sub_gid, ctrl);

    ret = storeToLocal(tuning_buf, &db_data, ctrl);
  }

  return ret;
}

template <class T>
int HwBlockG2CX<T>::storeToLocal(TuningBuffer* tuning_buf,
                                 const void* nvram_data,
                                 const v1_0::IspBlockControl* ctrl,
                                 int sub_module_idx) {
  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  p_regs->G2CX_CONV_0A.bits.G2CX_CNV_00 = ISP_STANDARD_G2C_CNV_00;
  p_regs->G2CX_CONV_0A.bits.G2CX_CNV_01 = ISP_STANDARD_G2C_CNV_01;
  p_regs->G2CX_CONV_0B.bits.G2CX_CNV_02 = ISP_STANDARD_G2C_CNV_02;
  p_regs->G2CX_CONV_0B.bits.G2CX_Y_OFST = 0;
  p_regs->G2CX_CONV_1A.bits.G2CX_CNV_10 = ISP_STANDARD_G2C_CNV_10;
  p_regs->G2CX_CONV_1A.bits.G2CX_CNV_11 = ISP_STANDARD_G2C_CNV_11;
  p_regs->G2CX_CONV_1B.bits.G2CX_CNV_12 = ISP_STANDARD_G2C_CNV_12;
  p_regs->G2CX_CONV_1B.bits.G2CX_U_OFST = 0;
  p_regs->G2CX_CONV_2A.bits.G2CX_CNV_20 = ISP_STANDARD_G2C_CNV_20;
  p_regs->G2CX_CONV_2A.bits.G2CX_CNV_21 = ISP_STANDARD_G2C_CNV_21;
  p_regs->G2CX_CONV_2B.bits.G2CX_CNV_22 = ISP_STANDARD_G2C_CNV_22;
  p_regs->G2CX_CONV_2B.bits.G2CX_V_OFST = 0;

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6895)
  if (ctrl->base->hdr10_enable) {
    p_regs->G2CX_CONV_0A.bits.G2CX_CNV_00 = ISP_HDR10P_G2C_CNV_00;
    p_regs->G2CX_CONV_0A.bits.G2CX_CNV_01 = ISP_HDR10P_G2C_CNV_01;
    p_regs->G2CX_CONV_0B.bits.G2CX_CNV_02 = ISP_HDR10P_G2C_CNV_02;
    p_regs->G2CX_CONV_0B.bits.G2CX_Y_OFST = 0;
    p_regs->G2CX_CONV_1A.bits.G2CX_CNV_10 = ISP_HDR10P_G2C_CNV_10;
    p_regs->G2CX_CONV_1A.bits.G2CX_CNV_11 = ISP_HDR10P_G2C_CNV_11;
    p_regs->G2CX_CONV_1B.bits.G2CX_CNV_12 = ISP_HDR10P_G2C_CNV_12;
    p_regs->G2CX_CONV_1B.bits.G2CX_U_OFST = 0;
    p_regs->G2CX_CONV_2A.bits.G2CX_CNV_20 = ISP_HDR10P_G2C_CNV_20;
    p_regs->G2CX_CONV_2A.bits.G2CX_CNV_21 = ISP_HDR10P_G2C_CNV_21;
    p_regs->G2CX_CONV_2B.bits.G2CX_CNV_22 = ISP_HDR10P_G2C_CNV_22;
    p_regs->G2CX_CONV_2B.bits.G2CX_V_OFST = 0;
  }
#endif

  p_regs->G2CX_SHADE_CON_1.val = 0;
  p_regs->G2CX_SHADE_CON_2.val = 0;
  p_regs->G2CX_SHADE_CON_3.val = 0;
  p_regs->G2CX_SHADE_TAR.val = 0;

  return 0;
}

template <class T>
int HwBlockG2CX<T>::apply(TuningBuffer* tuning_buf,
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

  // assign to the internal storage
  p_regs->G2CX_CONV_0B.bits.G2CX_Y_OFST = 0;
  p_regs->G2CX_CONV_1B.bits.G2CX_U_OFST = 0;
  p_regs->G2CX_CONV_2B.bits.G2CX_V_OFST = 0;

  BaseClass::getIspTuningCustom()->getLevelTuningResult(
    eContrast_Level_Tuning_P2, ctrl->base->contrast_level,
    reinterpret_cast<void*>(p_regs), sizeof(RegType));

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
template class HwBlockG2CX<img_g2cx_t1>;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
