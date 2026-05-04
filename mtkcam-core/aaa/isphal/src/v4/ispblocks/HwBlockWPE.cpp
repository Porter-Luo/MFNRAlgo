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
#define LOG_TAG "HwBlockWPE"
#include <ispblocks/HwBlockWPE.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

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
int HwBlockWPE<T>::decision(TuningBuffer* /* tuning_buf */,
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

      IMG_TOP_CONTROL_LOG_V4("WPE_E1A", "adb(%d) info_valid(%d)",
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

      IMG_TOP_CONTROL_LOG_V4("WPE_E1B", "adb(%d) info_valid(%d)",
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

      IMG_TOP_CONTROL_LOG_V4("WPE_E1C", "adb(%d) info_valid(%d)",
        !is_enable_dbg, info_valid);
    }
  }

  return 0;
}
template <class T>
bool HwBlockWPE<T>::writeCtrl(TuningBuffer* tuning_buf,
                              v1_0::IspBlockControl* ctrl,
                              void* /* param_ptr */) {
  // no need to write param_ptr
  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  return true;
}

template <class T>
int HwBlockWPE<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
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

  int ret = -1;

  // get Nvram WPE
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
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
                                int /* sub_module_idx */) {
  if (db_data == NULL)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  const DBType* _db_data = static_cast<const DBType *>(db_data);

  // SET_REG_FROM_DB_PTR(CTL_FMT, _db_data, MSKO_INV);
  if (!ctrl->base_imgsys->is_capture)
    p_regs->WPE_TOP_CTL_FMT_SEL.bits.WPE_TOP_MSK_INV_EN = 1;

  if (ctrl->base_imgsys->is_capture &&
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eFeature ==
        EFeature_Preview) {
    p_regs->WPE_TOP_CTL_FMT_SEL.bits.WPE_TOP_MSK_INV_EN = 1;
  }

  SET_REG_FROM_DB_PTR(WPE_PSP_BORDER, _db_data, WPE_PSP_PAD_VAL_Y);
  SET_REG_FROM_DB_PTR(WPE_PSP_BORDER, _db_data, WPE_PSP_PAD_EN);

  SET_REG_FROM_DB_PTR(WPE_PSP_BORDER2, _db_data, WPE_PSP_PAD_VAL_V);
  SET_REG_FROM_DB_PTR(WPE_PSP_BORDER2, _db_data, WPE_PSP_PAD_VAL_U);

  SET_REG_FROM_DB_PTR(WPE_PSP_BORDER_MAP, _db_data, WPE_PSP_PAD_MAP_Y);
  SET_REG_FROM_DB_PTR(WPE_PSP_BORDER_MAP, _db_data, WPE_PSP_PAD_MAP_U);
  SET_REG_FROM_DB_PTR(WPE_PSP_BORDER_MAP2, _db_data, WPE_PSP_PAD_MAP_V);

  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_00, _db_data, WPE_PSP_INT_4T_0);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_00, _db_data, WPE_PSP_INT_4T_1);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_02, _db_data, WPE_PSP_INT_4T_2);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_02, _db_data, WPE_PSP_INT_4T_3);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_04, _db_data, WPE_PSP_INT_4T_4);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_04, _db_data, WPE_PSP_INT_4T_5);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_06, _db_data, WPE_PSP_INT_4T_6);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_06, _db_data, WPE_PSP_INT_4T_7);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_08, _db_data, WPE_PSP_INT_4T_8);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_08, _db_data, WPE_PSP_INT_4T_9);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_10, _db_data, WPE_PSP_INT_4T_10);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_10, _db_data, WPE_PSP_INT_4T_11);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_12, _db_data, WPE_PSP_INT_4T_12);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_12, _db_data, WPE_PSP_INT_4T_13);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_14, _db_data, WPE_PSP_INT_4T_14);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_14, _db_data, WPE_PSP_INT_4T_15);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_16, _db_data, WPE_PSP_INT_4T_16);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_16, _db_data, WPE_PSP_INT_4T_17);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_18, _db_data, WPE_PSP_INT_4T_18);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_18, _db_data, WPE_PSP_INT_4T_19);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_20, _db_data, WPE_PSP_INT_4T_20);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_20, _db_data, WPE_PSP_INT_4T_21);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_22, _db_data, WPE_PSP_INT_4T_22);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_22, _db_data, WPE_PSP_INT_4T_23);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_24, _db_data, WPE_PSP_INT_4T_24);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_24, _db_data, WPE_PSP_INT_4T_25);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_26, _db_data, WPE_PSP_INT_4T_26);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_26, _db_data, WPE_PSP_INT_4T_27);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_28, _db_data, WPE_PSP_INT_4T_28);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_28, _db_data, WPE_PSP_INT_4T_29);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_30, _db_data, WPE_PSP_INT_4T_30);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_30, _db_data, WPE_PSP_INT_4T_31);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_32, _db_data, WPE_PSP_INT_4T_32);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_32, _db_data, WPE_PSP_INT_4T_33);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_34, _db_data, WPE_PSP_INT_4T_34);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_34, _db_data, WPE_PSP_INT_4T_35);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_36, _db_data, WPE_PSP_INT_4T_36);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_36, _db_data, WPE_PSP_INT_4T_37);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_38, _db_data, WPE_PSP_INT_4T_38);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_38, _db_data, WPE_PSP_INT_4T_39);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_40, _db_data, WPE_PSP_INT_4T_40);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_40, _db_data, WPE_PSP_INT_4T_41);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_42, _db_data, WPE_PSP_INT_4T_42);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_42, _db_data, WPE_PSP_INT_4T_43);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_44, _db_data, WPE_PSP_INT_4T_44);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_44, _db_data, WPE_PSP_INT_4T_45);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_46, _db_data, WPE_PSP_INT_4T_46);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_46, _db_data, WPE_PSP_INT_4T_47);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_48, _db_data, WPE_PSP_INT_4T_48);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_48, _db_data, WPE_PSP_INT_4T_49);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_50, _db_data, WPE_PSP_INT_4T_50);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_50, _db_data, WPE_PSP_INT_4T_51);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_52, _db_data, WPE_PSP_INT_4T_52);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_52, _db_data, WPE_PSP_INT_4T_53);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_54, _db_data, WPE_PSP_INT_4T_54);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_54, _db_data, WPE_PSP_INT_4T_55);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_56, _db_data, WPE_PSP_INT_4T_56);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_56, _db_data, WPE_PSP_INT_4T_57);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_58, _db_data, WPE_PSP_INT_4T_58);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_58, _db_data, WPE_PSP_INT_4T_59);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_60, _db_data, WPE_PSP_INT_4T_60);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_60, _db_data, WPE_PSP_INT_4T_61);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_62, _db_data, WPE_PSP_INT_4T_62);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_62, _db_data, WPE_PSP_INT_4T_63);
  SET_REG_FROM_DB_PTR(WPE_PSP_COEF_64, _db_data, WPE_PSP_INT_4T_64);

  return 0;
}

template <class T>
int HwBlockWPE<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  if (ctrl->base_imgsys->
      rMapping_Info_with_sys_info.mapping_info.eStage == EStage_WPE_AISeg) {
    p_regs->WPE_PSP_OPT.bits.WPE_PSP_INT_NN_EN = 1;
  }

  // set default
  if (is_enable) {
    p_regs->WPE_PSP_OPT.bits.WPE_PSP_INT_NN_EN = 0;
    p_regs->WPE_TOP_CTL_MOD_EN.bits.WPE_TOP_RAW_GINT_EN = 0;
  }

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
