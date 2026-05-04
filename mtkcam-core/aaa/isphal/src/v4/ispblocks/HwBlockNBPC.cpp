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
#define LOG_TAG "HwBlockNBPC"
#include <ispblocks/HwBlockNBPC.h>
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
HwBlockNBPC<T>::HwBlockNBPC(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_NBPC);
}

inline static int64_t _bit_diff_transfer(int bit_diff, int64_t offset) {
  if (bit_diff >= 0) {
    return -((abs(offset) >> bit_diff) + 500) / 1000;
  } else {
    return -((abs(offset) << (-bit_diff)) + 500) / 1000;
  }
}

template <class T>
int HwBlockNBPC<T>::decision(TuningBuffer* /* tuning_buf */,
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
    mtk::isphal::GET_PROP("vendor.debug.isp.nbpc_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion NBPC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // NBPC R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bNBPC_R1;

      BaseClass::setEnable(ctrl, false);

      // CAM_TOP_CONTROL_LOG_V4("NBPC_R1",
      //   "adb(%d) info_valid(%d)",
      //   !is_enable_dbg, info_valid);
    }
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // NBPC T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bNBPC_T1;
      BaseClass::setEnable(ctrl, false);

      // IMG_TOP_CONTROL_LOG_V4("NBPC_T1",
      //   "adb(%d) info_valid(%d)",
      //   !is_enable_dbg, info_valid);
    }
  }

  return 0;
}

template <class T>
int HwBlockNBPC<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram NBPC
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
int HwBlockNBPC<T>::storeToLocal(TuningBuffer* tuning_buf,
                                    const void* db_data,
                                    const v1_0::IspBlockControl* ctrl,
                                    int /* sub_module_idx */) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType *>(db_data);

  // SET_REG_FROM_DB_PTR(NBPC_CTRL, _db_data, NBPC_TBL_24B_EN);
  SET_REG_FROM_DB_PTR(NBPC_CTRL, _db_data, NBPC_DPC_EN);
  SET_REG_FROM_DB_PTR(NBPC_CTRL, _db_data, NBPC_PDC_EN);
  SET_REG_FROM_DB_PTR(NBPC_CTRL, _db_data, NBPC_BPC_EN);
  SET_REG_FROM_DB_PTR(NBPC_CTRL, _db_data, NBPC_DET_MSB_OFST);
  SET_REG_FROM_DB_PTR(NBPC_CTRL, _db_data, NBPC_IGNR_BP_ASDP);
  SET_REG_FROM_DB_PTR(NBPC_CTRL, _db_data, NBPC_IGNR_BP_ASPD);
  SET_REG_FROM_DB_PTR(NBPC_CTRL, _db_data, NBPC_MAP_PAD_ONES);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_0, _db_data, NBPC_THMAP_NPD_CEN_TH_2);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_0, _db_data, NBPC_THMAP_NPD_CEN_TH_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_0, _db_data, NBPC_THMAP_NPD_CEN_TH_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_1, _db_data, NBPC_THMAP_NPD_CEN_SLP_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_1, _db_data, NBPC_THMAP_NPD_CEN_SLP_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_1, _db_data, NBPC_THMAP_NPD_CEN_VAL_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_1, _db_data, NBPC_THMAP_NPD_CEN_VAL_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_2, _db_data, NBPC_THMAP_NPD_FLT_TH_2);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_2, _db_data, NBPC_THMAP_NPD_FLT_TH_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_2, _db_data, NBPC_THMAP_NPD_FLT_TH_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_3, _db_data, NBPC_THMAP_NPD_FLT_SLP_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_3, _db_data, NBPC_THMAP_NPD_FLT_SLP_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_3, _db_data, NBPC_THMAP_NPD_FLT_VAL_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_NPD_3, _db_data, NBPC_THMAP_NPD_FLT_VAL_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_0, _db_data, NBPC_THMAP_PD_CEN_TH_2);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_0, _db_data, NBPC_THMAP_PD_CEN_TH_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_0, _db_data, NBPC_THMAP_PD_CEN_TH_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_1, _db_data, NBPC_THMAP_PD_CEN_SLP_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_1, _db_data, NBPC_THMAP_PD_CEN_SLP_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_1, _db_data, NBPC_THMAP_PD_CEN_VAL_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_1, _db_data, NBPC_THMAP_PD_CEN_VAL_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_2, _db_data, NBPC_THMAP_PD_FLT_TH_2);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_2, _db_data, NBPC_THMAP_PD_FLT_TH_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_2, _db_data, NBPC_THMAP_PD_FLT_TH_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_3, _db_data, NBPC_THMAP_PD_FLT_SLP_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_3, _db_data, NBPC_THMAP_PD_FLT_SLP_0);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_3, _db_data, NBPC_THMAP_PD_FLT_VAL_1);
  SET_REG_FROM_DB_PTR(NBPC_THMAP_PD_3, _db_data, NBPC_THMAP_PD_FLT_VAL_0);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_NPD, _db_data, NBPC_BPSCR_NPD_RMP_SCR_TH);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_NPD, _db_data, NBPC_BPSCR_NPD_FA_SCR_TH);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_NPD, _db_data, NBPC_BPSCR_NPD_FA_CHK_CNT);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_PD, _db_data, NBPC_BPSCR_PD_RMP_SCR_TH);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_PD, _db_data, NBPC_BPSCR_PD_FA_SCR_TH);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_PD, _db_data, NBPC_BPSCR_PD_FA_CHK_CNT);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_WGT, _db_data, NBPC_BPSCR_CHK_CNT_WGT_8);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_WGT, _db_data, NBPC_BPSCR_CHK_CNT_WGT_7);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_WGT, _db_data, NBPC_BPSCR_CHK_CNT_WGT_6);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_WGT, _db_data, NBPC_BPSCR_CHK_CNT_WGT_5);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_WGT, _db_data, NBPC_BPSCR_CHK_CNT_WGT_4);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_WGT, _db_data, NBPC_BPSCR_CHK_CNT_WGT_3);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_WGT, _db_data, NBPC_BPSCR_CHK_CNT_WGT_2);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_WGT, _db_data, NBPC_BPSCR_CHK_CNT_WGT_1);
  SET_REG_FROM_DB_PTR(NBPC_BPSCR_WGT_BS, _db_data, NBPC_BPSCR_CHK_CNT_WGT_BS);
  SET_REG_FROM_DB_PTR(NBPC_DIRMN, _db_data, NBPC_DIRMN_SUBMIN_RAT);
  SET_REG_FROM_DB_PTR(NBPC_DIRMN, _db_data, NBPC_CORR_WGT_P2);
  SET_REG_FROM_DB_PTR(NBPC_DIRMN, _db_data, NBPC_CORR_WGT_P2_NG);

  return 0;
}

template<class T>
int HwBlockNBPC<T>::apply(TuningBuffer* tuning_buf,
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

    p_regs->NBPC_OBC_0.bits.NBPC_OBC_OFST_R = ofst_r;
    p_regs->NBPC_OBC_0.bits.NBPC_OBC_OFST_GR = ofst_gr;
    p_regs->NBPC_OBC_1.bits.NBPC_OBC_OFST_GB = ofst_gb;
    p_regs->NBPC_OBC_1.bits.NBPC_OBC_OFST_B = ofst_b;
    p_regs->NBPC_OBC_2.bits.NBPC_OBC_ZOFST = max_ofst;

    // RPG
    const int rpg_r = ctrl->base->awb_info.rpg.i4R;
    const int rpg_g = ctrl->base->awb_info.rpg.i4G;
    const int rpg_b = ctrl->base->awb_info.rpg.i4B;

    // WB
    p_regs->NBPC_WB_0.bits.NBPC_WB_GN_R = rpg_r;
    p_regs->NBPC_WB_0.bits.NBPC_WB_GN_GR = rpg_g;
    p_regs->NBPC_WB_1.bits.NBPC_WB_GN_GB = rpg_g;
    p_regs->NBPC_WB_1.bits.NBPC_WB_GN_B = rpg_b;

    // WB inverse gain
    auto inverseGain = [](int val) -> int {
      if (val == 0)
        return 0;
      return (((1 << 19) / val) + 1) >> 1;
    };
    p_regs->NBPC_IWB_0.bits.NBPC_WB_IGN_R = inverseGain(rpg_r);
    p_regs->NBPC_IWB_0.bits.NBPC_WB_IGN_GR = inverseGain(rpg_g);
    p_regs->NBPC_IWB_1.bits.NBPC_WB_IGN_GB = inverseGain(rpg_g);
    p_regs->NBPC_IWB_1.bits.NBPC_WB_IGN_B = inverseGain(rpg_b);
  }

  int32_t logEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.nbpc_apply_log", 0);
  if (logEnable) {
    HAL_LLD1(
      "nbpc_debug is_enable(%d) "
      "NBPC_CTRL(0x%08x) "
      "NBPC_THMAP_NPD_0(0x%08x) "
      "NBPC_THMAP_NPD_1(0x%08x) "
      "NBPC_THMAP_NPD_2(0x%08x) "
      "NBPC_THMAP_NPD_3(0x%08x) "
      "NBPC_THMAP_PD_0(0x%08x) "
      "NBPC_THMAP_PD_1(0x%08x) "
      "NBPC_THMAP_PD_2(0x%08x) "
      "NBPC_THMAP_PD_3(0x%08x) "
      "NBPC_BPSCR_NPD(0x%08x) "
      "NBPC_BPSCR_PD(0x%08x) "
      "NBPC_BPSCR_WGT(0x%08x) "
      "NBPC_BPSCR_WGT_BS(0x%08x) "
      "NBPC_DIRMN(0x%08x) "
      "NBPC_OBC_0(0x%08x) "
      "NBPC_OBC_1(0x%08x) "
      "NBPC_OBC_2(0x%08x) "
      "NBPC_WB_0(0x%08x) "
      "NBPC_WB_1(0x%08x) "
      "NBPC_IWB_0(0x%08x) "
      "NBPC_IWB_1(0x%08x)",
      is_enable,
      p_regs->NBPC_CTRL.val,
      p_regs->NBPC_THMAP_NPD_0.val,
      p_regs->NBPC_THMAP_NPD_1.val,
      p_regs->NBPC_THMAP_NPD_2.val,
      p_regs->NBPC_THMAP_NPD_3.val,
      p_regs->NBPC_THMAP_PD_0.val,
      p_regs->NBPC_THMAP_PD_1.val,
      p_regs->NBPC_THMAP_PD_2.val,
      p_regs->NBPC_THMAP_PD_3.val,
      p_regs->NBPC_BPSCR_NPD.val,
      p_regs->NBPC_BPSCR_PD.val,
      p_regs->NBPC_BPSCR_WGT.val,
      p_regs->NBPC_BPSCR_WGT_BS.val,
      p_regs->NBPC_DIRMN.val,
      p_regs->NBPC_OBC_0.val,
      p_regs->NBPC_OBC_1.val,
      p_regs->NBPC_OBC_2.val,
      p_regs->NBPC_WB_0.val,
      p_regs->NBPC_WB_1.val,
      p_regs->NBPC_IWB_0.val,
      p_regs->NBPC_IWB_1.val);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_NBPC_R1
template class HwBlockNBPC<cam_nbpc_r1>;
#endif
#if EN_NBPC_T1
template class HwBlockNBPC<img_nbpc_t1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
