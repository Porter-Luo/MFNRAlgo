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
#define LOG_TAG "HwBlockHDRM"
#include <ispblocks/HwBlockHDRM.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>
#include <vector>
#include <cmath>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockHDRM<T>::HwBlockHDRM(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_HDRM);
}

inline static int64_t _bit_diff_transfer(int bit_diff, int64_t offset) {
  if (bit_diff >= 0) {
    return -((abs(offset) >> bit_diff) + 500) / 1000;
  } else {
    return -((abs(offset) << (-bit_diff)) + 500) / 1000;
  }
}

template <class T>
int HwBlockHDRM<T>::decision(TuningBuffer* /* tuning_buf */,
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
    (e_stage == NSIspTuning::IDXCACHE_STAGE_P1)?
      mtk::isphal::GET_PROP("vendor.debug.isp.hdrm_r1_force_enable", 0):
      mtk::isphal::GET_PROP("vendor.debug.isp.hdrm_t1_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }
  // decistion p1 HDRM
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // HDRM T1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bHDRM_R1;

      BaseClass::setEnable(ctrl, false);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_HDRM;

      // IMG_TOP_CONTROL_LOG_V4("HDRM_R1", "adb(%d) profile(%d)",
      //               !is_enable_dbg, ctrl->base->hdrm_enable);
    }
  }

  // decistion p2 HDRM
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // HDRM T1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bHDRM_T1;

      BaseClass::setEnable(ctrl, false);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_HDRM;

      // IMG_TOP_CONTROL_LOG_V4("HDRM_T1", "adb(%d) profile(%d)",
      //               !is_enable_dbg, ctrl->base->hdrm_enable);
    }
  }

  return 0;
}

template <class T>
int HwBlockHDRM<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram HDRM
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    DBType db_data = {};
    auto err = _provider->readData<GroupType, DBType>(
      &db_data, e_stage, sub_gid, ctrl);

    int32_t db_hackEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.hdrm_db_hack", 0);

    if (db_hackEnable) {
#if ISP_EP_BYPASS_BEFORE_MMIT
      db_data.HDRM_DXTK_DA_TH = 80;
      db_data.HDRM_DXTK_HV_TH = 20;
      db_data.HDRM_DXTK_EN = 0;
#endif
      db_data.HDRM_HV_SL = 6;
      db_data.HDRM_HV_ADJ = 4;
      db_data.HDRM_HV_OFST = 20;
      db_data.HDRM_HV_CDG_RAT = 28;
      db_data.HDRM_HV_HFG = 3;
      db_data.HDRM_DA_SL = 5;
      db_data.HDRM_DA_ADJ = 4;
      db_data.HDRM_DA_OFST = 15;
      db_data.HDRM_DA_CDG_RAT = 16;
      db_data.HDRM_MRG_SL = 5;
      db_data.HDRM_MRG_OFST = 40;
      db_data.HDRM_MRG_DA_ADJ = 15;
      db_data.HDRM_MRG_HV_ADJ = 5;
//      db_data.HDRM_OBC_ZOFST = 255;
    }

    ret = storeToLocal(tuning_buf, &db_data, ctrl);
  }

  return ret;
}

template <class T>
int HwBlockHDRM<T>::
storeToLocal(TuningBuffer* tuning_buf,
             const void* db_data,
             const v1_0::IspBlockControl* ctrl,
             int /* sub_module_idx */) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  const DBType* _db_data =
    static_cast<const DBType *>(db_data);
#if ISP_EP_BYPASS_BEFORE_MMIT
  SET_REG_FROM_DB_PTR(HDRM_GEN_CTL, _db_data, HDRM_DXTK_DA_TH);
  SET_REG_FROM_DB_PTR(HDRM_GEN_CTL, _db_data, HDRM_DXTK_HV_TH);
  SET_REG_FROM_DB_PTR(HDRM_GEN_CTL, _db_data, HDRM_DXTK_EN);
#endif
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL1, _db_data, HDRM_HV_SL);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL1, _db_data, HDRM_HV_ADJ);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL1, _db_data, HDRM_HV_OFST);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL1, _db_data, HDRM_HV_CDG_RAT);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL1, _db_data, HDRM_HV_HFG);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL2, _db_data, HDRM_DA_SL);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL2, _db_data, HDRM_DA_ADJ);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL2, _db_data, HDRM_DA_OFST);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL2, _db_data, HDRM_DA_CDG_RAT);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL3, _db_data, HDRM_MRG_SL);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL3, _db_data, HDRM_MRG_OFST);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL3, _db_data, HDRM_MRG_DA_ADJ);
  SET_REG_FROM_DB_PTR(HDRM_GPE_CTL3, _db_data, HDRM_MRG_HV_ADJ);
//  SET_REG_FROM_DB_PTR(HDRM_OBC3, _db_data, HDRM_OBC_ZOFST);
  int32_t db_logEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.hdrm_db_log", 0);
#if ISP_EP_BYPASS_BEFORE_MMIT
  HAL_LLD2_IF(db_logEnable,
    "HDRM in DB "
    "HDRM_DXTK_DA_TH(%d) "
    "HDRM_DXTK_HV_TH(%d) "
    "HDRM_DXTK_EN(%d) "
    "HDRM_HV_SL(%d) "
    "HDRM_HV_ADJ(%d) "
    "HDRM_HV_OFST(%d) "
    "HDRM_HV_CDG_RAT(%d) "
    "HDRM_HV_HFG(%d) "
    "HDRM_DA_SL(%d) "
    "HDRM_DA_ADJ(%d) "
    "HDRM_DA_OFST(%d) "
    "HDRM_DA_CDG_RAT(%d) "
    "HDRM_MRG_SL(%d) "
    "HDRM_MRG_OFST(%d) "
    "HDRM_MRG_DA_ADJ(%d) "
    "HDRM_MRG_HV_ADJ(%d) ",
    _db_data->HDRM_DXTK_DA_TH,
    _db_data->HDRM_DXTK_HV_TH,
    _db_data->HDRM_DXTK_EN,
    _db_data->HDRM_HV_SL,
    _db_data->HDRM_HV_ADJ,
    _db_data->HDRM_HV_OFST,
    _db_data->HDRM_HV_CDG_RAT,
    _db_data->HDRM_HV_HFG,
    _db_data->HDRM_DA_SL,
    _db_data->HDRM_DA_ADJ,
    _db_data->HDRM_DA_OFST,
    _db_data->HDRM_DA_CDG_RAT,
    _db_data->HDRM_MRG_SL,
    _db_data->HDRM_MRG_OFST,
    _db_data->HDRM_MRG_DA_ADJ,
    _db_data->HDRM_MRG_HV_ADJ);
//    _db_data->HDRM_OBC_ZOFST);

  HAL_LLD2_IF(db_logEnable,
    "HDRM out reg "
    "HDRM_GEN_CTL(0x%08x) "
    "HDRM_GPE_CTL1(0x%08x) "
    "HDRM_GPE_CTL2(0x%08x) "
    "HDRM_GPE_CTL3(0x%08x) "
    "HDRM_OBC3(0x%08x) ",
    p_regs->HDRM_GEN_CTL.val,
    p_regs->HDRM_GPE_CTL1.val,
    p_regs->HDRM_GPE_CTL2.val,
    p_regs->HDRM_GPE_CTL3.val,
    p_regs->HDRM_OBC3.val);
#endif
  return 0;
}

template<class T>
int HwBlockHDRM<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  int32_t apply_logEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.hdrm_apply_log", 0);

  constexpr size_t group_idx =
        GroupType::subGroupId2CtrlIdx(getSubGroupId());
      static_assert(group_idx != SIZE_MAX, "undefined sub group ID");

    IspBlockControl::VHDR_SETTING& instance_info =
        ctrl->vhdr_instance_info[group_idx];

  if (is_enable) {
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

    // HDRM no stagger, use R1 OBC
    p_regs->HDRM_OBC1.bits.HDRM_OBC_OFST_R = ofst_r;
    p_regs->HDRM_OBC1.bits.HDRM_OBC_OFST_B = ofst_b;
    p_regs->HDRM_OBC2.bits.HDRM_OBC_OFST_GB = ofst_gb;
    p_regs->HDRM_OBC2.bits.HDRM_OBC_OFST_GR = ofst_gr;
    p_regs->HDRM_OBC3.bits.HDRM_OBC_ZOFST = max_ofst;

    HAL_LLD2_IF(apply_logEnable,
    "HDRM "
    "OBC Gain(%d, %d, %d, %d)"
    "max ofst(%d) ",
    ofst_r,
    ofst_b,
    ofst_gb,
    ofst_gr,
    max_ofst);

     // WB
    int rpg_r = ctrl->base->awb_info.rpg.i4R;
    int rpg_g = ctrl->base->awb_info.rpg.i4G;
    int rpg_b = ctrl->base->awb_info.rpg.i4B;

    // Exception handling 1
    if (rpg_r > 2047)
        rpg_r = 2047;
    if (rpg_g > 2047)
        rpg_g = 2047;
    if (rpg_b > 2047)
        rpg_b = 2047;

    // Exception handling 2
    if (rpg_r < 128)
        rpg_r = 128;
    if (rpg_g < 128)
        rpg_g = 128;
    if (rpg_b < 128)
        rpg_b = 128;

    p_regs->HDRM_WBG1.bits.HDRM_WB_GN_R  = rpg_r;
    p_regs->HDRM_WBG1.bits.HDRM_WB_GN_B  = rpg_b;
    p_regs->HDRM_WBG2.bits.HDRM_WB_GN_GB = rpg_g;
    p_regs->HDRM_WBG2.bits.HDRM_WB_GN_GR = rpg_g;

    // WB inverse gain
    auto inverseGain = [](int val) -> int {
      if (val == 0)
        return 0;
      return (((1 << 19) / val) + 1) >> 1;
    };

    p_regs->HDRM_WBG3.bits.HDRM_WB_IGN_B  = inverseGain(rpg_b);
    p_regs->HDRM_WBG3.bits.HDRM_WB_IGN_R  = inverseGain(rpg_r);
    p_regs->HDRM_WBG4.bits.HDRM_WB_IGN_GB = inverseGain(rpg_g);
    p_regs->HDRM_WBG4.bits.HDRM_WB_IGN_GR = inverseGain(rpg_g);
  }

  HAL_LLD2_IF(apply_logEnable,
    "HDRM in "
    "OBC Gain(%d, %d, %d, %d)"
    "AWB Gain(%d, %d, %d) ",
    instance_info.hwblock_obc_info.ofst.r,
    instance_info.hwblock_obc_info.ofst.b,
    instance_info.hwblock_obc_info.ofst.gb,
    instance_info.hwblock_obc_info.ofst.gr,
    ctrl->base->awb_info.rpg.i4R,
    ctrl->base->awb_info.rpg.i4G,
    ctrl->base->awb_info.rpg.i4B);

  HAL_LLD2_IF(apply_logEnable,
    "HDRM out reg "
    "HDRM_GEN_CTL(0x%08x) "
    "HDRM_GPE_CTL1(0x%08x) "
    "HDRM_GPE_CTL2(0x%08x) "
    "HDRM_GPE_CTL3(0x%08x) "
    "HDRM_OBC1(0x%08x) "
    "HDRM_OBC2(0x%08x) "
    "HDRM_OBC3(0x%08x) "
    "HDRM_WBG1(0x%08x) "
    "HDRM_WBG2(0x%08x) "
    "HDRM_WBG3(0x%08x) "
    "HDRM_WBG4(0x%08x) ",
    p_regs->HDRM_GEN_CTL.val,
    p_regs->HDRM_GPE_CTL1.val,
    p_regs->HDRM_GPE_CTL2.val,
    p_regs->HDRM_GPE_CTL3.val,
    p_regs->HDRM_OBC1.val,
    p_regs->HDRM_OBC2.val,
    p_regs->HDRM_OBC3.val,
    p_regs->HDRM_WBG1.val,
    p_regs->HDRM_WBG2.val,
    p_regs->HDRM_WBG3.val,
    p_regs->HDRM_WBG4.val);

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_HDRM_R1
template class HwBlockHDRM<cam_hdrm_r1>;
#endif
#if EN_HDRM_T1
template class HwBlockHDRM<img_hdrm_t1>;
#endif



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
