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
#define LOG_TAG "HwBlockHDBPC"
#include <ispblocks/HwBlockHDBPC.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockHDBPC<T>::HwBlockHDBPC(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_HDBPC);
}

inline static int64_t _bit_diff_transfer(int bit_diff, int64_t offset) {
  if (bit_diff >= 0) {
    return -((abs(offset) >> bit_diff) + 500) / 1000;
  } else {
    return -((abs(offset) << (-bit_diff)) + 500) / 1000;
  }
}

template <class T>
int HwBlockHDBPC<T>::decision(TuningBuffer* /* tuning_buf */,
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

  int32_t forceEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.hdbpc_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion HDBPC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // HDBPC R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bHDBPC_R1;

      BaseClass::setEnable(ctrl, false);

      // CAM_TOP_CONTROL_LOG_V4("HDBPC_R1",
      //   "adb(%d) info_valid(%d)",
      //   !is_enable_dbg, info_valid);
    }
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // HDBPC T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bHDBPC_T1;

      BaseClass::setEnable(ctrl, false);

      // IMG_TOP_CONTROL_LOG_V4("HDBPC_T1",
      //   "adb(%d) info_valid(%d)",
      //   !is_enable_dbg, info_valid);
    }
  }

  return 0;
}

template <class T>
int HwBlockHDBPC<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram HDBPC
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    DBType db_data = {};
    auto err = _provider->readData<GroupType, DBType>(
      &db_data, e_stage, sub_gid, ctrl);

    ret = storeToLocal(tuning_buf, &db_data, ctrl);
  }

  return ret;
}

template <class T>
int HwBlockHDBPC<T>::storeToLocal(TuningBuffer* tuning_buf,
                                    const void* db_data,
                                    const v1_0::IspBlockControl* ctrl,
                                    int /* sub_module_idx */) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType *>(db_data);

  SET_REG_FROM_DB_PTR(HDBPC_CTRL, _db_data, HDBPC_BPC_LUT_BIT_EXTEND_EN);
  SET_REG_FROM_DB_PTR(HDBPC_CTRL, _db_data, HDBPC_PDC_EN);
  SET_REG_FROM_DB_PTR(HDBPC_CTRL, _db_data, HDBPC_BPC_EN);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_1, _db_data,
                      HDBPC_BC_FLAT_DIFF_RATIO_R2);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_1, _db_data,
                      HDBPC_BC_FLAT_DIFF_RATIO_R1);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_1, _db_data,
                      HDBPC_BC_FLAT_DIFF_RATIO_R0);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_1, _db_data, HDBPC_BC_NO_LV);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_1, _db_data, HDBPC_DS_BIT);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_2, _db_data, HDBPC_BC_FLAT_DIFF_TH_R2);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_2, _db_data, HDBPC_BC_FLAT_DIFF_TH_R1);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_2, _db_data, HDBPC_BC_FLAT_DIFF_TH_R0);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_3, _db_data, HDBPC_BC_TH_XA);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_3, _db_data, HDBPC_BC_TH_SB);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_3, _db_data, HDBPC_BC_TH_SA);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_4, _db_data, HDBPC_BC_TH_UPB);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_4, _db_data, HDBPC_BC_TH_LWB);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_4, _db_data, HDBPC_BC_TH_XB);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_5, _db_data, HDBPC_BC_TH_GN_C1);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_5, _db_data, HDBPC_BC_TH_GN_C0);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_5, _db_data, HDBPC_BC_TH_MIB);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_6, _db_data, HDBPC_BC_TH_GN_R2);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_6, _db_data, HDBPC_BC_TH_GN_R1);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_6, _db_data, HDBPC_BC_TH_GN_R0);
  SET_REG_FROM_DB_PTR(HDBPC_BC_CTRL_6, _db_data, HDBPC_BC_TH_GN_C2);
  SET_REG_FROM_DB_PTR(HDBPC_DIR_CTRL_1, _db_data, HDBPC_DIR_DIFF_RATIO);
  SET_REG_FROM_DB_PTR(HDBPC_DIR_CTRL_1, _db_data, HDBPC_DIR_DIFF_TH);
  SET_REG_FROM_DB_PTR(HDBPC_DIR_CTRL_1, _db_data, HDBPC_DIR_TH);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_1, _db_data, HDBPC_SI_TH_SA);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_1, _db_data, HDBPC_SI_TSCORE_TH_BS);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_1, _db_data, HDBPC_SI_TSCORE_TH_HV);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_1, _db_data, HDBPC_SI_NO_LV);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_2, _db_data, HDBPC_SI_TH_XB);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_2, _db_data, HDBPC_SI_TH_XA);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_2, _db_data, HDBPC_SI_TH_SB);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_3, _db_data, HDBPC_SI_TH_MIB);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_3, _db_data, HDBPC_SI_TH_UPB);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_3, _db_data, HDBPC_SI_TH_LWB);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_4, _db_data, HDBPC_SI_TH_GN_C2);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_4, _db_data, HDBPC_SI_TH_GN_C1);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_4, _db_data, HDBPC_SI_TH_GN_C0);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_5, _db_data, HDBPC_SI_TH_GN_D2);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_5, _db_data, HDBPC_SI_TH_GN_D1);
  SET_REG_FROM_DB_PTR(HDBPC_SI_CTRL_5, _db_data, HDBPC_SI_TH_GN_D0);
  SET_REG_FROM_DB_PTR(HDBPC_SPEC_CTRL_1, _db_data, HDBPC_SPEC1_TH);
  SET_REG_FROM_DB_PTR(HDBPC_SPEC_CTRL_1, _db_data, HDBPC_SPEC_MODE);

  return 0;
}

template<class T>
int HwBlockHDBPC<T>::apply(TuningBuffer* tuning_buf,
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
    // decide sub group ID
    constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

    // for ctrl obc array idx
    constexpr size_t group_idx =
        GroupType::subGroupId2CtrlIdx(getSubGroupId());
    static_assert(group_idx != SIZE_MAX, "undefined sub group ID");

    IspBlockControl::VHDR_SETTING& instance_info =
        ctrl->vhdr_instance_info[group_idx];

    // OB OFST
    int bit_diff =
      instance_info.operator_info.operator_bit - ctrl->crm_operator_bit;
    int ofst_r =
      static_cast<int>(_bit_diff_transfer(bit_diff,
        instance_info.hwblock_obc_info.OBC_OFST_OP_R));
    int ofst_gr =
      static_cast<int>(_bit_diff_transfer(bit_diff,
        instance_info.hwblock_obc_info.OBC_OFST_OP_GR));
    int ofst_gb =
      static_cast<int>(_bit_diff_transfer(bit_diff,
        instance_info.hwblock_obc_info.OBC_OFST_OP_GB));
    int ofst_b =
      static_cast<int>(_bit_diff_transfer(bit_diff,
        instance_info.hwblock_obc_info.OBC_OFST_OP_B));
    int max_ofst = abs(ofst_r);

    if (max_ofst < abs(ofst_gr)) {
      max_ofst = abs(ofst_gr);
    }
    if (max_ofst < abs(ofst_gb)) {
      max_ofst = abs(ofst_gb);
    }
    if (max_ofst < abs(ofst_b)) {
      max_ofst = abs(ofst_b);
    }

    p_regs->HDBPC_OBC_CTRL_1.bits.HDBPC_OBC_OFST_R = ofst_r;
    p_regs->HDBPC_OBC_CTRL_1.bits.HDBPC_OBC_OFST_GR = ofst_gr;
    p_regs->HDBPC_OBC_CTRL_2.bits.HDBPC_OBC_OFST_GB = ofst_gb;
    p_regs->HDBPC_OBC_CTRL_2.bits.HDBPC_OBC_OFST_B = ofst_b;
    p_regs->HDBPC_OBC_CTRL_3.bits.HDBPC_OBC_ZOFST = max_ofst;

    // RPG
    const int rpg_r = ctrl->base->awb_info.rpg.i4R;
    const int rpg_g = ctrl->base->awb_info.rpg.i4G;
    const int rpg_b = ctrl->base->awb_info.rpg.i4B;

    // WB
    p_regs->HDBPC_WB_CTRL_1.bits.HDBPC_WB_GN_R = rpg_r;
    p_regs->HDBPC_WB_CTRL_1.bits.HDBPC_WB_GN_GR = rpg_g;
    p_regs->HDBPC_WB_CTRL_2.bits.HDBPC_WB_GN_GB = rpg_g;
    p_regs->HDBPC_WB_CTRL_2.bits.HDBPC_WB_GN_B = rpg_b;

    // WB inverse gain
    auto inverseGain = [](int val) -> int {
      if (val == 0)
        return 0;
      return (((1 << 19) / val) + 1) >> 1;
    };
    p_regs->HDBPC_IWB_CTRL_1.bits.HDBPC_WB_IGN_R = inverseGain(rpg_r);
    p_regs->HDBPC_IWB_CTRL_1.bits.HDBPC_WB_IGN_GR = inverseGain(rpg_g);
    p_regs->HDBPC_IWB_CTRL_2.bits.HDBPC_WB_IGN_GB = inverseGain(rpg_g);
    p_regs->HDBPC_IWB_CTRL_2.bits.HDBPC_WB_IGN_B = inverseGain(rpg_b);
  }

  int32_t logEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.hdbpc_apply_log", 0);
  if (logEnable) {
    HAL_LLD1(
      "QBPC_debug is_enable(%d) "
      "HDBPC_CTRL(0x%08x) "
      "HDBPC_BC_CTRL_1(0x%08x) "
      "HDBPC_BC_CTRL_2(0x%08x) "
      "HDBPC_BC_CTRL_3(0x%08x) "
      "HDBPC_BC_CTRL_4(0x%08x) "
      "HDBPC_BC_CTRL_5(0x%08x) "
      "HDBPC_BC_CTRL_6(0x%08x) "
      "HDBPC_DIR_CTRL_1(0x%08x) "
      "HDBPC_SI_CTRL_1(0x%08x) "
      "HDBPC_SI_CTRL_2(0x%08x) "
      "HDBPC_SI_CTRL_3(0x%08x) "
      "HDBPC_SI_CTRL_4(0x%08x) "
      "HDBPC_SI_CTRL_5(0x%08x) "
      "HDBPC_SPEC_CTRL_1(0x%08x) "
      "HDBPC_OBC_CTRL_1(0x%08x) "
      "HDBPC_OBC_CTRL_2(0x%08x) "
      "HDBPC_OBC_CTRL_3(0x%08x) "
      "HDBPC_WB_CTRL_1(0x%08x) "
      "HDBPC_WB_CTRL_2(0x%08x) "
      "HDBPC_IWB_CTRL_1(0x%08x) "
      "HDBPC_IWB_CTRL_2(0x%08x)",
      is_enable,
      p_regs->HDBPC_CTRL.val,
      p_regs->HDBPC_BC_CTRL_1.val,
      p_regs->HDBPC_BC_CTRL_2.val,
      p_regs->HDBPC_BC_CTRL_3.val,
      p_regs->HDBPC_BC_CTRL_4.val,
      p_regs->HDBPC_BC_CTRL_5.val,
      p_regs->HDBPC_BC_CTRL_6.val,
      p_regs->HDBPC_DIR_CTRL_1.val,
      p_regs->HDBPC_SI_CTRL_1.val,
      p_regs->HDBPC_SI_CTRL_2.val,
      p_regs->HDBPC_SI_CTRL_3.val,
      p_regs->HDBPC_SI_CTRL_4.val,
      p_regs->HDBPC_SI_CTRL_5.val,
      p_regs->HDBPC_SPEC_CTRL_1.val,
      p_regs->HDBPC_OBC_CTRL_1.val,
      p_regs->HDBPC_OBC_CTRL_2.val,
      p_regs->HDBPC_OBC_CTRL_3.val,
      p_regs->HDBPC_WB_CTRL_1.val,
      p_regs->HDBPC_WB_CTRL_2.val,
      p_regs->HDBPC_IWB_CTRL_1.val,
      p_regs->HDBPC_IWB_CTRL_2.val);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_HDBPC_R1
template class HwBlockHDBPC<cam_hdbpc_r1>;
#endif
#if EN_HDBPC_T1
template class HwBlockHDBPC<img_hdbpc_t1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
