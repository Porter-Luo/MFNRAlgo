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
#include <ispblocks/HwBlockFRZ.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#define LOG_TAG "HwBlockFRZ"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockFRZ<T>::HwBlockFRZ(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()), m_sw_setting_reg{} {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_FRZ);
}

template <class T>
int HwBlockFRZ<T>::decision(TuningBuffer* tuning_buf,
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

  const bool is_enable_profile = false;

  int32_t forceEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.frz_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p1 FRZ
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // FRZ R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bFRZ_R1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("FRZ_R1", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
  }

  return 0;
}

template <class T>
int HwBlockFRZ<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram FRZ
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    DBType db_data = {};
    auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                      sub_gid, ctrl);

    ret = storeToLocal(tuning_buf, &db_data, ctrl);
  }

  return ret;
}

template <class T>
int HwBlockFRZ<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int sub_module_idx) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);
  const DBType* _db_data = static_cast<const DBType*>(db_data);

  SET_REG_FROM_DB_PTR(FRZ_MODE_TH, _db_data, FRZ_TH_MD);
  SET_REG_FROM_DB_PTR(FRZ_MODE_TH, _db_data, FRZ_TH_HI);
  SET_REG_FROM_DB_PTR(FRZ_MODE_TH, _db_data, FRZ_TH_LO);
  SET_REG_FROM_DB_PTR(FRZ_MODE_TH, _db_data, FRZ_TH_MD2);
  SET_REG_FROM_DB_PTR(FRZ_CL_MODE, _db_data, FRZ_CL);
  SET_REG_FROM_DB_PTR(FRZ_CL_MODE, _db_data, FRZ_CL_HL);
  SET_REG_FROM_DB_PTR(FRZ_CL_MODE, _db_data, FRZ_LBLD_SL);
  SET_REG_FROM_DB_PTR(FRZ_CL_MODE, _db_data, FRZ_LBLD_TH);
  SET_REG_FROM_DB_PTR(FRZ_ZERO_OFST, _db_data, FRZ_ZERO_OFST);
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)
  SET_REG_FROM_DB_PTR(FRZ_HLR_TH, _db_data, FRZ_HLR_TH_L);
  SET_REG_FROM_DB_PTR(FRZ_HLR_TH, _db_data, FRZ_HLR_TH_H);
  SET_REG_FROM_DB_PTR(FRZ_HLR_CTL, _db_data, FRZ_HLR_MODE);
  SET_REG_FROM_DB_PTR(FRZ_HLR_CTL, _db_data, FRZ_HLR_TH_SLP);
#endif

  // SET_PARAM_FROM_DB_PTR(frz_bld_sl, _db_data, FRZ_BLD_SL);
  // SET_PARAM_FROM_DB_PTR(frz_ind_tbl_sel_en, _db_data, FRZ_IND_TBL_SEL_EN);
  // SET_PARAM_FROM_DB_PTR(frz_cr_mode, _db_data, FRZ_CR_MODE);
  // SET_PARAM_FROM_DB_PTR(frz_sw_tbl_min, _db_data, FRZ_SW_TBL_MIN);
  // SET_PARAM_FROM_DB_PTR(frz_sw_tbl_min_rb, _db_data, FRZ_SW_TBL_MIN_RB);
  // SET_PARAM_FROM_DB_PTR(frz_sw_tbl_shift, _db_data, FRZ_SW_TBL_SHIFT);
  // SET_PARAM_FROM_DB_PTR(frz_sw_tbl_shift_rb, _db_data, FRZ_SW_TBL_SHIFT_RB);

  // For SW setting
  // FRZ MODE CTL
  m_sw_setting_reg.frz_bld_sl = _db_data->FRZ_BLD_SL;
  m_sw_setting_reg.frz_ind_tbl_sel_en = _db_data->FRZ_IND_TBL_SEL_EN;
  m_sw_setting_reg.frz_cr_mode = _db_data->FRZ_CR_MODE;

  // FRZ SW CTL
  m_sw_setting_reg.frz_tbl_min = _db_data->FRZ_SW_TBL_MIN;
  m_sw_setting_reg.frz_tbl_min_rb = _db_data->FRZ_SW_TBL_MIN_RB;
  m_sw_setting_reg.frz_tbl_shift = _db_data->FRZ_SW_TBL_SHIFT;
  m_sw_setting_reg.frz_tbl_shift_rb = _db_data->FRZ_SW_TBL_SHIFT_RB;

  return 0;
}

template <class T>
int HwBlockFRZ<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  if (is_enable) {
    // FRZ no stagger, use R1 OBC
    if (ctrl->hwblock_obc_info[0].ofst.is_valid) {
      p_regs->FRZ_OBC_RB.bits.FRZ_OBC_OFST_R =
          ctrl->hwblock_obc_info[0].ofst.r;
      p_regs->FRZ_OBC_RB.bits.FRZ_OBC_OFST_B =
          ctrl->hwblock_obc_info[0].ofst.b;
      p_regs->FRZ_OBC_G.bits.FRZ_OBC_OFST_GR =
          ctrl->hwblock_obc_info[0].ofst.gr;
      p_regs->FRZ_OBC_G.bits.FRZ_OBC_OFST_GB =
          ctrl->hwblock_obc_info[0].ofst.gb;
    } else {
      MTKISPHAL_LOGE("OBC offset hasn't been updated by HwBlockOBC yet");
    }
    // WB
    p_regs->FRZ_WB_RB.bits.FRZ_WB_GAIN_R = ctrl->base->awb_info.rpg.i4R;
    p_regs->FRZ_WB_RB.bits.FRZ_WB_GAIN_B = ctrl->base->awb_info.rpg.i4B;
    p_regs->FRZ_WB_G.bits.FRZ_WB_GAIN_GR = ctrl->base->awb_info.rpg.i4G;
    p_regs->FRZ_WB_G.bits.FRZ_WB_GAIN_GB = ctrl->base->awb_info.rpg.i4G;

    // WB Inverse Gain
    p_regs->FRZ_IWB_RB.bits.FRZ_WB_IGN_R =
        (((1 << 19) / ctrl->base->awb_info.rpg.i4R) + 1) >> 1;
    p_regs->FRZ_IWB_RB.bits.FRZ_WB_IGN_B =
        (((1 << 19) / ctrl->base->awb_info.rpg.i4B) + 1) >> 1;
    p_regs->FRZ_IWB_G.bits.FRZ_WB_IGN_GB =
        (((1 << 19) / ctrl->base->awb_info.rpg.i4G) + 1) >> 1;
    p_regs->FRZ_IWB_G.bits.FRZ_WB_IGN_GB =
        (((1 << 19) / ctrl->base->awb_info.rpg.i4G) + 1) >> 1;
  }

  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.frz_apply_log", 0);
  if (logEnable) {
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895)
    MTKISPHAL_LOGD(
        "[%s] FRZ_debug is_enable(%d) "
        "FRZ_MODE_TH(0x%08x) "
        "FRZ_CL_MODE(0x%08x) "
        "FRZ_OBC_RB(0x%08x) "
        "FRZ_OBC_G(0x%08x) "
        "FRZ_ZERO_OFST(0x%08x) "
        "FRZ_WB_RB(0x%08x) "
        "FRZ_WB_G(0x%08x) "
        "FRZ_IWB_RB(0x%08x) "
        "FRZ_IWB_G(0x%08x) "
        "frz_bld_sl(%d) "
        "frz_ind_tbl_sel_en(%d) "
        "frz_cr_mode(%d) "
        "frz_tbl_min(%d) "
        "frz_tbl_min_rb(%d) "
        "frz_tbl_shift(%d) "
        "frz_tbl_shift_rb(%d)",
        __FUNCTION__, is_enable, p_regs->FRZ_MODE_TH, p_regs->FRZ_CL_MODE,
        p_regs->FRZ_OBC_RB, p_regs->FRZ_OBC_G, p_regs->FRZ_ZERO_OFST,
        p_regs->FRZ_WB_RB, p_regs->FRZ_WB_G, p_regs->FRZ_IWB_RB,
        p_regs->FRZ_IWB_G, m_sw_setting_reg.frz_bld_sl,
        m_sw_setting_reg.frz_ind_tbl_sel_en, m_sw_setting_reg.frz_cr_mode,
        m_sw_setting_reg.frz_tbl_min, m_sw_setting_reg.frz_tbl_min_rb,
        m_sw_setting_reg.frz_tbl_shift, m_sw_setting_reg.frz_tbl_shift_rb);
#else
    MTKISPHAL_LOGD(
        "[%s] FRZ_debug is_enable(%d) "
        "FRZ_MODE_TH(0x%08x) "
        "FRZ_CL_MODE(0x%08x) "
        "FRZ_OBC_RB(0x%08x) "
        "FRZ_OBC_G(0x%08x) "
        "FRZ_ZERO_OFST(0x%08x) "
        "FRZ_WB_RB(0x%08x) "
        "FRZ_WB_G(0x%08x) "
        "FRZ_IWB_RB(0x%08x) "
        "FRZ_IWB_G(0x%08x) "
        "FRZ_HLR_TH(0x%08x)"
        "FRZ_HLR_CTL(0x%08x)"
        "frz_bld_sl(%d) "
        "frz_ind_tbl_sel_en(%d) "
        "frz_cr_mode(%d) "
        "frz_sw_tbl_min(%d) "
        "frz_sw_tbl_min_rb(%d) "
        "frz_sw_tbl_shift(%d) "
        "frz_sw_tbl_shift_rb(%d)",
        __FUNCTION__, is_enable, p_regs->FRZ_MODE_TH, p_regs->FRZ_CL_MODE,
        p_regs->FRZ_OBC_RB, p_regs->FRZ_OBC_G, p_regs->FRZ_ZERO_OFST,
        p_regs->FRZ_WB_RB, p_regs->FRZ_WB_G, p_regs->FRZ_IWB_RB,
        p_regs->FRZ_IWB_G, p_regs->FRZ_HLR_TH, p_regs->FRZ_HLR_CTL,
        m_sw_setting_reg.frz_bld_sl, m_sw_setting_reg.frz_ind_tbl_sel_en,
        m_sw_setting_reg.frz_cr_mode, m_sw_setting_reg.frz_tbl_min,
        m_sw_setting_reg.frz_tbl_min_rb, m_sw_setting_reg.frz_tbl_shift,
        m_sw_setting_reg.frz_tbl_shift_rb);
#endif
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
template class HwBlockFRZ<cam_frz_r1>;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
