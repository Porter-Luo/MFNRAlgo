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
#include <ispblocks/HwBlockWPE.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#define LOG_TAG "HwBlockWPE"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

#define MIN(a, b) ((a) < (b) ? (a) : (b))

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockWPE<T>::HwBlockWPE(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  // BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_WPE);
}

template <class T>
int HwBlockWPE<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();
  uint32_t myNameIdx = BaseClass::getBlockNameIdx();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  int32_t forceEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.WPE_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p2 WPE
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_E1A) {
      // WPE E1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bWPE_E1A;
      const bool info_valid = ctrl->all_wpe_info.port_info[0].is_valid;

      if (is_enable_dbg || !info_valid)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("WPE_E1A", "adb(%d) info_valid(%d)",
        !is_enable_dbg, info_valid);
    }

    if (sub_gid == GroupType::SubGroupId_E1B) {
      // WPE E1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bWPE_E1B;
      const bool info_valid = ctrl->all_wpe_info.port_info[1].is_valid;

      if (is_enable_dbg || !info_valid)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("WPE_E1B", "adb(%d) info_valid(%d)",
        !is_enable_dbg, info_valid);
    }

    if (sub_gid == GroupType::SubGroupId_E1C) {
      // WPE E1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bWPE_E1C;
      const bool info_valid = ctrl->all_wpe_info.port_info[2].is_valid;

      if (is_enable_dbg || !info_valid)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("WPE_E1C", "adb(%d) info_valid(%d)",
        !is_enable_dbg, info_valid);
    }
  }

  return 0;
}
template <class T>
bool HwBlockWPE<T>::writeCtrl(TuningBuffer* tuning_buf,
                              v1_0::IspBlockControl* ctrl, void* param_ptr) {
  // no need to write param_ptr
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  return true;
}

template <class T>
int HwBlockWPE<T>::getNvram(TuningBuffer* tuning_buf,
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
  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  int ret = -1;

  // get Nvram WPE
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    // WPE_GRAY
    {
      DBType db_data = {};
      auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                        sub_gid, ctrl);

      ret = storeToLocal(tuning_buf, &db_data,
                              ctrl, kSubModuleCntWPE);
    }
  }

  if (ret != -1) {
    return 0;
  } else {
    return -1;
  }
}

template <class T>
int HwBlockWPE<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int sub_module_idx) {
  if (db_data == NULL)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  const DBType* _db_data = static_cast<const DBType *>(db_data);

  // SET_REG_FROM_DB_PTR(CTL_FMT, _db_data, MSKO_INV);
  if (!ctrl->base_imgsys->is_capture)
    p_regs->CTL_FMT.bits.MSKO_INV = 1;

  SET_REG_FROM_DB_PTR(PSP_BORDER, _db_data, PSP_BORDER_COLOR);
  SET_REG_FROM_DB_PTR(PSP_BORDER, _db_data, PSP_BORDER_COLOR_EN);

  SET_REG_FROM_DB_PTR(PSP_BORDER2, _db_data, PSP_BORDER_COLOR2);
  SET_REG_FROM_DB_PTR(PSP_BORDER2, _db_data, PSP_BORDER_COLOR3);

  SET_REG_FROM_DB_PTR(PSP_BORDER_MAP, _db_data, PSP_BORDER_COLOR_MAP);
  SET_REG_FROM_DB_PTR(PSP_BORDER2_MAP, _db_data, PSP_BORDER_COLOR2_MAP);
  SET_REG_FROM_DB_PTR(PSP_BORDER2_MAP, _db_data, PSP_BORDER_COLOR3_MAP);

  SET_REG_FROM_DB_PTR(PSP_OPT, _db_data, WPE_INT_NN_EN);

  SET_REG_FROM_DB_PTR(PSP_COEF0, _db_data, PSP_COEF0);
  SET_REG_FROM_DB_PTR(PSP_COEF0, _db_data, PSP_COEF1);
  SET_REG_FROM_DB_PTR(PSP_COEF2, _db_data, PSP_COEF2);
  SET_REG_FROM_DB_PTR(PSP_COEF2, _db_data, PSP_COEF3);
  SET_REG_FROM_DB_PTR(PSP_COEF4, _db_data, PSP_COEF4);
  SET_REG_FROM_DB_PTR(PSP_COEF4, _db_data, PSP_COEF5);
  SET_REG_FROM_DB_PTR(PSP_COEF6, _db_data, PSP_COEF6);
  SET_REG_FROM_DB_PTR(PSP_COEF6, _db_data, PSP_COEF7);
  SET_REG_FROM_DB_PTR(PSP_COEF8, _db_data, PSP_COEF8);
  SET_REG_FROM_DB_PTR(PSP_COEF8, _db_data, PSP_COEF9);
  SET_REG_FROM_DB_PTR(PSP_COEF10, _db_data, PSP_COEF10);
  SET_REG_FROM_DB_PTR(PSP_COEF10, _db_data, PSP_COEF11);
  SET_REG_FROM_DB_PTR(PSP_COEF12, _db_data, PSP_COEF12);
  SET_REG_FROM_DB_PTR(PSP_COEF12, _db_data, PSP_COEF13);
  SET_REG_FROM_DB_PTR(PSP_COEF14, _db_data, PSP_COEF14);
  SET_REG_FROM_DB_PTR(PSP_COEF14, _db_data, PSP_COEF15);
  SET_REG_FROM_DB_PTR(PSP_COEF16, _db_data, PSP_COEF16);
  SET_REG_FROM_DB_PTR(PSP_COEF16, _db_data, PSP_COEF17);
  SET_REG_FROM_DB_PTR(PSP_COEF18, _db_data, PSP_COEF18);
  SET_REG_FROM_DB_PTR(PSP_COEF18, _db_data, PSP_COEF19);
  SET_REG_FROM_DB_PTR(PSP_COEF20, _db_data, PSP_COEF20);
  SET_REG_FROM_DB_PTR(PSP_COEF20, _db_data, PSP_COEF21);
  SET_REG_FROM_DB_PTR(PSP_COEF22, _db_data, PSP_COEF22);
  SET_REG_FROM_DB_PTR(PSP_COEF22, _db_data, PSP_COEF23);
  SET_REG_FROM_DB_PTR(PSP_COEF24, _db_data, PSP_COEF24);
  SET_REG_FROM_DB_PTR(PSP_COEF24, _db_data, PSP_COEF25);
  SET_REG_FROM_DB_PTR(PSP_COEF26, _db_data, PSP_COEF26);
  SET_REG_FROM_DB_PTR(PSP_COEF26, _db_data, PSP_COEF27);
  SET_REG_FROM_DB_PTR(PSP_COEF28, _db_data, PSP_COEF28);
  SET_REG_FROM_DB_PTR(PSP_COEF28, _db_data, PSP_COEF29);
  SET_REG_FROM_DB_PTR(PSP_COEF30, _db_data, PSP_COEF30);
  SET_REG_FROM_DB_PTR(PSP_COEF30, _db_data, PSP_COEF31);
  SET_REG_FROM_DB_PTR(PSP_COEF32, _db_data, PSP_COEF32);
  SET_REG_FROM_DB_PTR(PSP_COEF32, _db_data, PSP_COEF33);
  SET_REG_FROM_DB_PTR(PSP_COEF34, _db_data, PSP_COEF34);
  SET_REG_FROM_DB_PTR(PSP_COEF34, _db_data, PSP_COEF35);
  SET_REG_FROM_DB_PTR(PSP_COEF36, _db_data, PSP_COEF36);
  SET_REG_FROM_DB_PTR(PSP_COEF36, _db_data, PSP_COEF37);
  SET_REG_FROM_DB_PTR(PSP_COEF38, _db_data, PSP_COEF38);
  SET_REG_FROM_DB_PTR(PSP_COEF38, _db_data, PSP_COEF39);
  SET_REG_FROM_DB_PTR(PSP_COEF40, _db_data, PSP_COEF40);
  SET_REG_FROM_DB_PTR(PSP_COEF40, _db_data, PSP_COEF41);
  SET_REG_FROM_DB_PTR(PSP_COEF42, _db_data, PSP_COEF42);
  SET_REG_FROM_DB_PTR(PSP_COEF42, _db_data, PSP_COEF43);
  SET_REG_FROM_DB_PTR(PSP_COEF44, _db_data, PSP_COEF44);
  SET_REG_FROM_DB_PTR(PSP_COEF44, _db_data, PSP_COEF45);
  SET_REG_FROM_DB_PTR(PSP_COEF46, _db_data, PSP_COEF46);
  SET_REG_FROM_DB_PTR(PSP_COEF46, _db_data, PSP_COEF47);
  SET_REG_FROM_DB_PTR(PSP_COEF48, _db_data, PSP_COEF48);
  SET_REG_FROM_DB_PTR(PSP_COEF48, _db_data, PSP_COEF49);
  SET_REG_FROM_DB_PTR(PSP_COEF50, _db_data, PSP_COEF50);
  SET_REG_FROM_DB_PTR(PSP_COEF50, _db_data, PSP_COEF51);
  SET_REG_FROM_DB_PTR(PSP_COEF52, _db_data, PSP_COEF52);
  SET_REG_FROM_DB_PTR(PSP_COEF52, _db_data, PSP_COEF53);
  SET_REG_FROM_DB_PTR(PSP_COEF54, _db_data, PSP_COEF54);
  SET_REG_FROM_DB_PTR(PSP_COEF54, _db_data, PSP_COEF55);
  SET_REG_FROM_DB_PTR(PSP_COEF56, _db_data, PSP_COEF56);
  SET_REG_FROM_DB_PTR(PSP_COEF56, _db_data, PSP_COEF57);
  SET_REG_FROM_DB_PTR(PSP_COEF58, _db_data, PSP_COEF58);
  SET_REG_FROM_DB_PTR(PSP_COEF58, _db_data, PSP_COEF59);
  SET_REG_FROM_DB_PTR(PSP_COEF60, _db_data, PSP_COEF60);
  SET_REG_FROM_DB_PTR(PSP_COEF60, _db_data, PSP_COEF61);
  SET_REG_FROM_DB_PTR(PSP_COEF62, _db_data, PSP_COEF62);
  SET_REG_FROM_DB_PTR(PSP_COEF62, _db_data, PSP_COEF63);
  SET_REG_FROM_DB_PTR(PSP_COEF64, _db_data, PSP_COEF64);

  return 0;
}

template <class T>
int HwBlockWPE<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_WPE_E1A
template class HwBlockWPE<img_wpe_e1a>;
#endif
#if EN_WPE_E1B
template class HwBlockWPE<img_wpe_e1b>;
#endif
#if EN_WPE_E1C
template class HwBlockWPE<img_wpe_e1c>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
