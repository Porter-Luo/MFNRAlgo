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
#define LOG_TAG "HwBlockBOK"
#include <ispblocks/HwBlockBOK.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockBOK<T>::HwBlockBOK(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_BOK);
}

template <class T>
int HwBlockBOK<T>::decision(TuningBuffer* /* tuning_buf */,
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

  const bool is_enable_profile =
      ctrl->function_control.test(F_TOP_DB_MODULE_BOK_D1);

  // decistion p2 BOK
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // BOK D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bBOK_D1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_BOK;

      IMG_TOP_CONTROL_LOG_V4("BOK_D1", "adb(%d) profile(%d)", !is_enable_dbg,
                             is_enable_profile);
    }
  }

  return 0;
}

template <class T>
int HwBlockBOK<T>::getNvram(TuningBuffer* tuning_buf,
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
  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  int ret = 0;

  // get Nvram BOK
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);
    DBType db_data = {};
    auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                      sub_gid, ctrl);

    err |= _provider->readData<GroupType, Alphain_DBType>(
        reinterpret_cast<Alphain_DBType*>(p_regs->BOK_ALPHA_IN), e_stage,
        sub_gid, ctrl);

    err |= _provider->readData<GroupType, Alphaup_DBType>(
        reinterpret_cast<Alphaup_DBType*>(p_regs->BOK_ALPHA_UP), e_stage,
        sub_gid, ctrl);

    ret = storeToLocal(tuning_buf, &db_data, ctrl);
  }

  return ret;
}

template <class T>
int HwBlockBOK<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int /* sub_module_idx */) {
  if (db_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType*>(db_data);

  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL0, _db_data, BOK_BM_EN);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL0, _db_data, BOK_BM_FOCUS);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL0, _db_data, BOK_BM_SINGLE_SIDE);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL0, _db_data, BOK_BM_GAIN_BG);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL0, _db_data, BOK_BM_GAIN_FG);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL1, _db_data, BOK_BM_CLEAR_RANGE);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL1, _db_data, BOK_BM_MAX_BLUR_BG);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL1, _db_data, BOK_BM_MAX_BLUR_FG);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL1, _db_data, BOK_JBF_EN);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL1, _db_data, BOK_JBF_TAP);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL1, _db_data, BOK_JBF_C_GAIN);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL1, _db_data, BOK_JBF_GUIDE_EN);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL1, _db_data, BOK_RANK_WEI_BIT);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL2, _db_data, BOK_RENDER_EN);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL2, _db_data, BOK_RANK);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL2, _db_data, BOK_STR_MAX);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL2, _db_data, BOK_BLUR_SHIFT);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL2, _db_data, BOK_BLUR_OFST);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL2, _db_data, BOK_GRAD_TAP);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL2, _db_data, BOK_GRAD_MIN);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL2, _db_data, BOK_FG_MAX);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL3, _db_data, BOK_PLT_G_EN_Y);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL3, _db_data, BOK_PLT_G_LV_Y);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL3, _db_data, BOK_PLT_G_OFST0_Y);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL3, _db_data, BOK_PLT_G_OFST1_Y);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL3, _db_data, BOK_PLT_G_EN_C);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL3, _db_data, BOK_PLT_G_LV_C);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL3, _db_data, BOK_PLT_G_OFST0_C);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL3, _db_data, BOK_PLT_G_OFST1_C);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL3, _db_data, BOK_PLT_E_LV_Y);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL3, _db_data, BOK_PLT_E_LV_C);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL4, _db_data, BOK_PLT_B_EN);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL4, _db_data, BOK_PLT_B_LV);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL4, _db_data, BOK_PLT_A_RANGE_Y);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL4, _db_data, BOK_PLT_A_WEIGHT_Y);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL4, _db_data, BOK_PLT_A_RANGE_C);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL4, _db_data, BOK_PLT_A_WEIGHT_C);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL4, _db_data, BOK_BLEND_IN_EN);
  SET_REG_FROM_DB_PTR(BOK_BOK_CTRL4, _db_data, BOK_BLEND_UP_EN);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT0, _db_data, BOK_JBF_LUT_S0);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT0, _db_data, BOK_JBF_LUT_S1);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT0, _db_data, BOK_JBF_LUT_S2);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT1, _db_data, BOK_JBF_LUT_R00);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT1, _db_data, BOK_JBF_LUT_R01);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT1, _db_data, BOK_JBF_LUT_R02);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT2, _db_data, BOK_JBF_LUT_R03);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT2, _db_data, BOK_JBF_LUT_R04);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT2, _db_data, BOK_JBF_LUT_R05);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT3, _db_data, BOK_JBF_LUT_R06);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT3, _db_data, BOK_JBF_LUT_R07);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT3, _db_data, BOK_JBF_LUT_R08);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT4, _db_data, BOK_JBF_LUT_R09);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT4, _db_data, BOK_JBF_LUT_R10);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT4, _db_data, BOK_JBF_LUT_R11);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT5, _db_data, BOK_JBF_LUT_R12);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT5, _db_data, BOK_JBF_LUT_R13);
  SET_REG_FROM_DB_PTR(BOK_JBF_LUT5, _db_data, BOK_JBF_LUT_R14);

  return 0;
}

template <class T>
int HwBlockBOK<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  int32_t DB_logEnable = mtk::isphal::GET_PROP("vendor.isp.db_apply_log", 0);

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_BOK_D1
template class HwBlockBOK<img_bok_d1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
