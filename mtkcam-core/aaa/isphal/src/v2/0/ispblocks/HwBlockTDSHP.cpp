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
#include <ispblocks/HwBlockTDSHP.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockTDSHP"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockTDSHP<T>::HwBlockTDSHP(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_TDSHP);
}

template <class T>
bool HwBlockTDSHP<T>::isEnable(const mtk::isphal::v1_0::IspBlockControl* ctrl,
                        int sub_module_idx) const {
  return
    (BaseClass::isEnable(ctrl, kSubModuleTDSHP) ||
     BaseClass::isEnable(ctrl, kSubModuleHFG));
}

template <class T>
int HwBlockTDSHP<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();
  uint32_t myNameIdx = BaseClass::getBlockNameIdx();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
    isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                        : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  const bool is_enable_profile =
    ctrl->function_control.test(F_TOP_DB_MODULE_TDSHP_P1);
  const bool is_enable_profile_hfg =
    ctrl->function_control.test(F_TOP_DB_MODULE_TDSHP_P1);

  int32_t forceEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.tdshp_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true, kSubModuleTDSHP);
    BaseClass::setEnable(ctrl, true, kSubModuleHFG);
    return 0;
  }

  // decistion p2 TDSHP
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_P1A) {
      // TDSHP P1A

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTDSHP_TDSHP_P1A;
      const bool info_valid = ctrl->all_pq_info.port_info[0].is_valid;

      if (is_enable_dbg || !is_enable_profile || !info_valid)
        BaseClass::setEnable(ctrl, false, kSubModuleTDSHP);
      else
        BaseClass::setEnable(ctrl, true, kSubModuleTDSHP);

      const bool is_enable_dbg_hfg = ctrl->debug_ctl_disable.bTDSHP_HFG_P1A;

      if (is_enable_dbg_hfg || !is_enable_profile_hfg || !info_valid)
        BaseClass::setEnable(ctrl, false, kSubModuleHFG);
      else
        BaseClass::setEnable(ctrl, true, kSubModuleHFG);

      IMG_TOP_CONTROL_LOG("TDSHP_P1A",
        "adb_tdshp(%d) profile_tdshp(%d) info_valid(%d)"
        "adb_hfg(%d) profile_hfg(%d)",
        !is_enable_dbg, is_enable_profile, info_valid,
        !is_enable_dbg_hfg, is_enable_profile_hfg);
    }
    if (sub_gid == GroupType::SubGroupId_P1B) {
      // TDSHP P1B

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTDSHP_TDSHP_P1B;
      const bool info_valid = ctrl->all_pq_info.port_info[1].is_valid;

      if (is_enable_dbg || !is_enable_profile || !info_valid)
        BaseClass::setEnable(ctrl, false, kSubModuleTDSHP);
      else
        BaseClass::setEnable(ctrl, true, kSubModuleTDSHP);

      const bool is_enable_dbg_hfg = ctrl->debug_ctl_disable.bTDSHP_HFG_P1B;

      if (is_enable_dbg_hfg || !is_enable_profile_hfg || !info_valid)
        BaseClass::setEnable(ctrl, false, kSubModuleHFG);
      else
        BaseClass::setEnable(ctrl, true, kSubModuleHFG);

      IMG_TOP_CONTROL_LOG("TDSHP_P1B",
        "adb_tdshp(%d) profile_tdshp(%d) info_valid(%d)"
        "adb_hfg(%d) profile_hfg(%d)",
        !is_enable_dbg, is_enable_profile, info_valid,
        !is_enable_dbg_hfg, is_enable_profile_hfg);
    }

    MTKISPHAL_LOGD_IF(debug_flag,
        "[%s] is_enable_profile %d, is_enable_profile_hfg %d "
        "port_info[0] %d, port_info[1] %d",
        __FUNCTION__, is_enable_profile, is_enable_profile_hfg,
        ctrl->all_pq_info.port_info[0].is_valid,
        ctrl->all_pq_info.port_info[1].is_valid);
  }

  ctrl->module_nvram_group[myNameIdx] = EModuleDB_TDSHP_HFG;

  return 0;
}

template <class T>
int HwBlockTDSHP<T>::getNvram(TuningBuffer* tuning_buf,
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

  int ret_tdshp, ret_hfg;
  ret_tdshp = ret_hfg = -1;

  // get Nvram TDSHP
  if (BaseClass::isEnable(ctrl, kSubModuleTDSHP)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    DBType db_data = {};
    auto err = _provider->readData<GroupType, DBType>(
      &db_data, e_stage, sub_gid, ctrl);

    ret_tdshp = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleTDSHP);
  }

  // get Nvram HFG
  if (BaseClass::isEnable(ctrl, kSubModuleHFG)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    DBType_HFG db_data = {};
    auto err = _provider->readData<GroupType_HFG, DBType_HFG>(
        &db_data, e_stage, sub_gid, ctrl);

    ret_hfg = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleHFG);
  }

  if (ret_tdshp != -1 && ret_hfg != -1) {
    return 0;
  } else {
    return -1;
  }
}

template <class T>
int HwBlockTDSHP<T>::storeToLocal(TuningBuffer* tuning_buf,
                                  const void* db_data,
                                  const v1_0::IspBlockControl* ctrl,
                                  int sub_module_idx) {
  if (db_data == NULL)
    return -1;

  if (sub_module_idx == kSubModuleTDSHP) {
    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    ParamType* p_param = BaseClass::getParam(tuning_buf);
    const DBType* _db_data = static_cast<const DBType *>(db_data);

    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_00, _db_data,
                        TDSHP_TDSHP_SOFTCORING_GAIN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_00, _db_data,
                        TDSHP_TDSHP_GAIN_HIGH);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_00, _db_data,
                        TDSHP_TDSHP_GAIN_MID);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_00, _db_data,
                        TDSHP_TDSHP_INK_SEL);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_00, _db_data,
                        TDSHP_TDSHP_BYPASS_HIGH);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_00, _db_data,
                        TDSHP_TDSHP_BYPASS_MID);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_00, _db_data,
                        TDSHP_TDSHP_EN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_01, _db_data,
                        TDSHP_TDSHP_SOFTLIMIT_RATIO);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_01, _db_data,
                        TDSHP_TDSHP_GAIN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_01, _db_data,
                        TDSHP_TDSHP_CORING_ZERO);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_01, _db_data,
                        TDSHP_TDSHP_CORING_THR);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_02, _db_data,
                        TDSHP_TDSHP_CORING_VALUE);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_02, _db_data,
                        TDSHP_TDSHP_BOUND);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_02, _db_data,
                        TDSHP_TDSHP_LIMIT);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_03, _db_data,
                        TDSHP_TDSHP_SAT_PROC);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_03, _db_data,
                        TDSHP_TDSHP_LPF_COEF);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_03, _db_data,
                        TDSHP_TDSHP_CLIP_THR);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_03, _db_data,
                        TDSHP_TDSHP_CLIP_RATIO);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_03, _db_data,
                        TDSHP_TDSHP_CLIP_EN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_05, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P48);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_05, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P32);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_05, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P16);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_05, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P0);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_06, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P112);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_06, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P96);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_06, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P80);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_06, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P64);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_07, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P176);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_07, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P160);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_07, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P144);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_07, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P128);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_08, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P240);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_08, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P224);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_08, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P208);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_08, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P192);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_09, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_EN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_09, _db_data,
                        TDSHP_TDSHP_LEVEL_BLENDING_ALPHA);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_09, _db_data,
                        TDSHP_TDSHP_LEVEL_SHP_P256);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_00, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P48);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_00, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P32);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_00, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P16);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_00, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P0);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_01, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P112);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_01, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P96);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_01, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P80);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_01, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P64);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_02, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P176);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_02, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P160);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_02, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P144);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_02, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P128);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_03, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P240);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_03, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P224);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_03, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P208);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_03, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P192);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_04, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_EN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_04, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_BLENDING_ALPHA);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_POST_YLEV_04, _db_data,
                        TDSHP_TDSHP_POST_LEVEL_SHP_P256);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_00, _db_data,
                        TDSHP_C_CDS_D_RADIUS_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_00, _db_data,
                        TDSHP_C_CDS_D_THETA_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_00, _db_data,
                        TDSHP_C_CDS_ALPHA_1_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_00, _db_data,
                        TDSHP_C_CDS_GAIN_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_00, _db_data,
                        TDSHP_C_CDS_LPF_EN_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_00, _db_data,
                        TDSHP_C_CDS_EN_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_01, _db_data,
                        TDSHP_C_CDS_LPF_GAIN_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_01, _db_data,
                        TDSHP_C_CDS_BETA_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_01, _db_data,
                        TDSHP_C_CDS_RADIUS_C_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_01, _db_data,
                        TDSHP_C_CDS_THETA_C_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_02, _db_data,
                        TDSHP_C_CDS_EDGE_SLOPE_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_02, _db_data,
                        TDSHP_C_CDS_EDGE_THRESHOLD_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_02, _db_data,
                        TDSHP_C_CDS_EDGE_EN_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_02, _db_data,
                        TDSHP_C_CDS_CONF_GAIN_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_02, _db_data,
                        TDSHP_C_CDS_ALPHA_1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_03, _db_data,
                        TDSHP_C_CDS_D_RADIUS_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_03, _db_data,
                        TDSHP_C_CDS_D_THETA_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_03, _db_data,
                        TDSHP_C_CDS_ALPHA_1_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_03, _db_data,
                        TDSHP_C_CDS_GAIN_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_03, _db_data,
                        TDSHP_C_CDS_LPF_EN_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_03, _db_data,
                        TDSHP_C_CDS_EN_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_04, _db_data,
                        TDSHP_C_CDS_LPF_GAIN_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_04, _db_data,
                        TDSHP_C_CDS_BETA_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_04, _db_data,
                        TDSHP_C_CDS_RADIUS_C_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_04, _db_data,
                        TDSHP_C_CDS_THETA_C_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_05, _db_data,
                        TDSHP_C_CDS_EDGE_SLOPE_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_05, _db_data,
                        TDSHP_C_CDS_EDGE_THRESHOLD_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_05, _db_data,
                        TDSHP_C_CDS_EDGE_EN_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_05, _db_data,
                        TDSHP_C_CDS_CONF_GAIN_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_05, _db_data,
                        TDSHP_C_CDS_ALPHA_2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_06, _db_data,
                        TDSHP_C_CDS_D_RADIUS_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_06, _db_data,
                        TDSHP_C_CDS_D_THETA_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_06, _db_data,
                        TDSHP_C_CDS_ALPHA_1_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_06, _db_data,
                        TDSHP_C_CDS_GAIN_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_06, _db_data,
                        TDSHP_C_CDS_LPF_EN_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_06, _db_data,
                        TDSHP_C_CDS_EN_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_07, _db_data,
                        TDSHP_C_CDS_LPF_GAIN_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_07, _db_data,
                        TDSHP_C_CDS_BETA_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_07, _db_data,
                        TDSHP_C_CDS_RADIUS_C_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_07, _db_data,
                        TDSHP_C_CDS_THETA_C_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_08, _db_data,
                        TDSHP_C_CDS_EDGE_SLOPE_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_08, _db_data,
                        TDSHP_C_CDS_EDGE_THRESHOLD_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_08, _db_data,
                        TDSHP_C_CDS_EDGE_EN_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_08, _db_data,
                        TDSHP_C_CDS_CONF_GAIN_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_PBC_08, _db_data,
                        TDSHP_C_CDS_ALPHA_3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_C_BOOST_MAIN, _db_data,
                        TDSHP_C_BOOST_GAIN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_C_BOOST_MAIN, _db_data,
                        TDSHP_C_NEW_BOOST_EN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_C_BOOST_MAIN, _db_data,
                        TDSHP_C_NEW_BOOST_LMT_L);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_C_BOOST_MAIN, _db_data,
                        TDSHP_C_NEW_BOOST_LMT_U);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_C_BOOST_MAIN_2, _db_data,
                        TDSHP_COLOR_CBOOST_YOFFSET);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_C_BOOST_MAIN_2, _db_data,
                        TDSHP_COLOR_CBOOST_YOFFSET_SEL);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_C_BOOST_MAIN_2, _db_data,
                        TDSHP_COLOR_CBOOST_YCONST);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_00, _db_data,
                        TDSHP_EDF_CLIP_RATIO_INC);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_00, _db_data,
                        TDSHP_EDF_EDGE_GAIN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_00, _db_data,
                        TDSHP_EDF_DETAIL_GAIN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_00, _db_data,
                        TDSHP_EDF_FLAT_GAIN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_00, _db_data,
                        TDSHP_EDF_GAIN_EN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_01, _db_data,
                        TDSHP_EDF_EDGE_TH);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_01, _db_data,
                        TDSHP_EDF_DETAIL_FALL_TH);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_01, _db_data,
                        TDSHP_EDF_DETAIL_RISE_TH);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_01, _db_data,
                        TDSHP_EDF_FLAT_TH);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_02, _db_data,
                        TDSHP_EDF_EDGE_SLOPE);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_02, _db_data,
                        TDSHP_EDF_DETAIL_FALL_SLOPE);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_02, _db_data,
                        TDSHP_EDF_DETAIL_RISE_SLOPE);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_02, _db_data,
                        TDSHP_EDF_FLAT_SLOPE);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_03, _db_data,
                        TDSHP_EDF_EDGE_MONO_SLOPE);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_03, _db_data,
                        TDSHP_EDF_EDGE_MONO_TH);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_03, _db_data,
                        TDSHP_EDF_EDGE_MAG_SLOPE);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_03, _db_data,
                        TDSHP_EDF_EDGE_MAG_TH);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_05, _db_data,
                        TDSHP_EDF_BLD_WGT_MAG);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_EDF_GAIN_05, _db_data,
                        TDSHP_EDF_BLD_WGT_MONO);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_10, _db_data,
                        TDSHP_TDSHP_MID_SOFTLIMIT_RATIO);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_10, _db_data,
                        TDSHP_TDSHP_MID_CORING_ZERO);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_10, _db_data,
                        TDSHP_TDSHP_MID_CORING_THR);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_11, _db_data,
                        TDSHP_TDSHP_MID_SOFTCORING_GAIN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_11, _db_data,
                        TDSHP_TDSHP_MID_CORING_VALUE);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_11, _db_data,
                        TDSHP_TDSHP_MID_BOUND);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_11, _db_data,
                        TDSHP_TDSHP_MID_LIMIT);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_12, _db_data,
                        TDSHP_TDSHP_HIGH_SOFTLIMIT_RATIO);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_12, _db_data,
                        TDSHP_TDSHP_HIGH_CORING_ZERO);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_12, _db_data,
                        TDSHP_TDSHP_HIGH_CORING_THR);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_13, _db_data,
                        TDSHP_TDSHP_HIGH_SOFTCORING_GAIN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_13, _db_data,
                        TDSHP_TDSHP_HIGH_CORING_VALUE);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_13, _db_data,
                        TDSHP_TDSHP_HIGH_BOUND);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_TDSHP_13, _db_data,
                        TDSHP_TDSHP_HIGH_LIMIT);

    p_param->tdshp_demo_en = 0;
    p_param->tdshp_relay_mode = 0;
  } else if (sub_module_idx == kSubModuleHFG) {
    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    const DBType_HFG* _db_data = static_cast<const DBType_HFG *>(db_data);

    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFG_CTRL, _db_data,
                        TDSHP_HFG_EN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFG_CTRL, _db_data,
                        TDSHP_HFG_SLK_EN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFG_RAN_0, _db_data,
                        TDSHP_HFG_NOISE_GSEED);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFG_RAN_0, _db_data,
                        TDSHP_HFG_NOISE_SEED0);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFG_RAN_1, _db_data,
                        TDSHP_HFG_NOISE_SEED1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFG_RAN_1, _db_data,
                        TDSHP_HFG_NOISE_SEED2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_CON_0, _db_data,
                        TDSHP_HFC_NOISE_STD);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_0, _db_data,
                        TDSHP_HFC_LUMA_CPX1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_0, _db_data,
                        TDSHP_HFC_LUMA_CPX2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_0, _db_data,
                        TDSHP_HFC_LUMA_CPX3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_1, _db_data,
                        TDSHP_HFC_LUMA_CPY0);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_1, _db_data,
                        TDSHP_HFC_LUMA_CPY1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_1, _db_data,
                        TDSHP_HFC_LUMA_CPY2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_1, _db_data,
                        TDSHP_HFC_LUMA_CPY3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_2, _db_data,
                        TDSHP_HFC_LUMA_SP0);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_2, _db_data,
                        TDSHP_HFC_LUMA_SP1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_2, _db_data,
                        TDSHP_HFC_LUMA_SP2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_LUMA_2, _db_data,
                        TDSHP_HFC_LUMA_SP3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_0, _db_data,
                        TDSHP_HFC_SLK_CPX1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_0, _db_data,
                        TDSHP_HFC_SLK_CPX2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_0, _db_data,
                        TDSHP_HFC_SLK_CPX3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_0, _db_data,
                        TDSHP_HFC_SLK_LINK_EN);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_1, _db_data,
                        TDSHP_HFC_SLK_CPY0);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_1, _db_data,
                        TDSHP_HFC_SLK_CPY1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_1, _db_data,
                        TDSHP_HFC_SLK_CPY2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_1, _db_data,
                        TDSHP_HFC_SLK_CPY3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_2, _db_data,
                        TDSHP_HFC_SLK_SP0);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_2, _db_data,
                        TDSHP_HFC_SLK_SP1);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_2, _db_data,
                        TDSHP_HFC_SLK_SP2);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFC_SLK_2, _db_data,
                        TDSHP_HFC_SLK_SP3);
    SET_REG_FROM_DB_PTR(TDSHP_TDSHP_HFG_ROUGHNESS, _db_data,
                        TDSHP_HFG_ROUGHNESS_RATIO);
  }

  return 0;
}

template<class T>
int HwBlockTDSHP<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  // check if the function is customized enable or disable
  const bool is_enable_tdshp = BaseClass::isEnable(ctrl, kSubModuleTDSHP);
  const bool is_enable_hfg = BaseClass::isEnable(ctrl, kSubModuleHFG);

  bool is_enable = isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  if (is_enable_tdshp) {
    // default value
    p_regs->TDSHP_TDSHP_TDSHP_00.bits.TDSHP_TDSHP_EN = 1;
    p_regs->TDSHP_TDSHP_TDSHP_00.bits.TDSHP_TDSHP_BYPASS_MID = 0;
    p_regs->TDSHP_TDSHP_TDSHP_00.bits.TDSHP_TDSHP_BYPASS_HIGH = 0;
    p_regs->TDSHP_TDSHP_TDSHP_00.bits.TDSHP_TDSHP_INK_SEL = 0;
    p_regs->TDSHP_TDSHP_TDSHP_CTRL.bits.TDSHP_TDSHP_PWR_SCL_EN = 0;
    p_regs->TDSHP_TDSHP_TDSHP_CTRL.bits.TDSHP_TDSHP_RESET = 0;
    p_regs->TDSHP_TDSHP_TDSHP_CTRL.bits.TDSHP_TDSHP_CTRL_EN = 1;
  }

  if (is_enable_hfg) {
    HFG_FW_calculate(p_regs);
  }

  int32_t logEnable_tdshp =
    mtk::isphal::GET_PROP("vendor.debug.isp.tdshp_apply_log", 0);
  if (logEnable_tdshp) {
    MTKISPHAL_LOGD(
      "[%s] tdshp_debug is_enable_tdshp(%d) "
      "TDSHP_TDSHP_TDSHP_00(0x%08x) "
      "TDSHP_TDSHP_TDSHP_01(0x%08x) "
      "TDSHP_TDSHP_TDSHP_02(0x%08x) "
      "TDSHP_TDSHP_TDSHP_03(0x%08x) "
      "TDSHP_TDSHP_TDSHP_05(0x%08x) "
      "TDSHP_TDSHP_TDSHP_06(0x%08x) "
      "TDSHP_TDSHP_TDSHP_07(0x%08x) "
      "TDSHP_TDSHP_TDSHP_08(0x%08x) "
      "TDSHP_TDSHP_TDSHP_09(0x%08x) "
      "TDSHP_TDSHP_PBC_00(0x%08x) "
      "TDSHP_TDSHP_PBC_01(0x%08x) "
      "TDSHP_TDSHP_PBC_02(0x%08x) "
      "TDSHP_TDSHP_PBC_03(0x%08x) "
      "TDSHP_TDSHP_PBC_04(0x%08x) "
      "TDSHP_TDSHP_PBC_05(0x%08x) "
      "TDSHP_TDSHP_PBC_06(0x%08x) "
      "TDSHP_TDSHP_PBC_07(0x%08x) "
      "TDSHP_TDSHP_PBC_08(0x%08x) "
      "TDSHP_TDSHP_C_BOOST_MAIN(0x%08x) "
      "TDSHP_TDSHP_C_BOOST_MAIN_2(0x%08x) "
      "TDSHP_TDSHP_TDSHP_CTRL(0x%08x) "
      "TDSHP_TDSHP_EDF_GAIN_00(0x%08x) "
      "TDSHP_TDSHP_EDF_GAIN_01(0x%08x) "
      "TDSHP_TDSHP_EDF_GAIN_02(0x%08x) "
      "TDSHP_TDSHP_EDF_GAIN_03(0x%08x) "
      "TDSHP_TDSHP_EDF_GAIN_05(0x%08x) "
      "TDSHP_TDSHP_POST_YLEV_00(0x%08x) "
      "TDSHP_TDSHP_POST_YLEV_01(0x%08x) "
      "TDSHP_TDSHP_POST_YLEV_02(0x%08x) "
      "TDSHP_TDSHP_POST_YLEV_03(0x%08x) "
      "TDSHP_TDSHP_POST_YLEV_04(0x%08x)",
      __FUNCTION__, is_enable_tdshp,
      p_regs->TDSHP_TDSHP_TDSHP_00.val,
      p_regs->TDSHP_TDSHP_TDSHP_01.val,
      p_regs->TDSHP_TDSHP_TDSHP_02.val,
      p_regs->TDSHP_TDSHP_TDSHP_03.val,
      p_regs->TDSHP_TDSHP_TDSHP_05.val,
      p_regs->TDSHP_TDSHP_TDSHP_06.val,
      p_regs->TDSHP_TDSHP_TDSHP_07.val,
      p_regs->TDSHP_TDSHP_TDSHP_08.val,
      p_regs->TDSHP_TDSHP_TDSHP_09.val,
      p_regs->TDSHP_TDSHP_PBC_00.val,
      p_regs->TDSHP_TDSHP_PBC_01.val,
      p_regs->TDSHP_TDSHP_PBC_02.val,
      p_regs->TDSHP_TDSHP_PBC_03.val,
      p_regs->TDSHP_TDSHP_PBC_04.val,
      p_regs->TDSHP_TDSHP_PBC_05.val,
      p_regs->TDSHP_TDSHP_PBC_06.val,
      p_regs->TDSHP_TDSHP_PBC_07.val,
      p_regs->TDSHP_TDSHP_PBC_08.val,
      p_regs->TDSHP_TDSHP_C_BOOST_MAIN.val,
      p_regs->TDSHP_TDSHP_C_BOOST_MAIN_2.val,
      p_regs->TDSHP_TDSHP_TDSHP_CTRL.val,
      p_regs->TDSHP_TDSHP_EDF_GAIN_00.val,
      p_regs->TDSHP_TDSHP_EDF_GAIN_01.val,
      p_regs->TDSHP_TDSHP_EDF_GAIN_02.val,
      p_regs->TDSHP_TDSHP_EDF_GAIN_03.val,
      p_regs->TDSHP_TDSHP_EDF_GAIN_05.val,
      p_regs->TDSHP_TDSHP_POST_YLEV_00.val,
      p_regs->TDSHP_TDSHP_POST_YLEV_01.val,
      p_regs->TDSHP_TDSHP_POST_YLEV_02.val,
      p_regs->TDSHP_TDSHP_POST_YLEV_03.val,
      p_regs->TDSHP_TDSHP_POST_YLEV_04.val);
  }

  int32_t logEnable_hfg =
    mtk::isphal::GET_PROP("vendor.debug.isp.hfg_apply_log", 0);
  if (logEnable_hfg) {
    MTKISPHAL_LOGD(
      "[%s] hfg_debug is_enable_hfg(%d) "
      "TDSHP_TDSHP_HFG_CTRL(0x%08x) "
      "TDSHP_TDSHP_HFG_RAN_0(0x%08x) "
      "TDSHP_TDSHP_HFG_RAN_1(0x%08x) "
      "TDSHP_TDSHP_HFC_CON_0(0x%08x) "
      "TDSHP_TDSHP_HFC_LUMA_0(0x%08x) "
      "TDSHP_TDSHP_HFC_LUMA_1(0x%08x) "
      "TDSHP_TDSHP_HFC_LUMA_2(0x%08x) "
      "TDSHP_TDSHP_HFC_SLK_0(0x%08x) "
      "TDSHP_TDSHP_HFC_SLK_1(0x%08x) "
      "TDSHP_TDSHP_HFC_SLK_2(0x%08x) "
      "TDSHP_TDSHP_HFG_ROUGHNESS(0x%08x)",
      __FUNCTION__, is_enable_hfg,
      p_regs->TDSHP_TDSHP_HFG_CTRL.val,
      p_regs->TDSHP_TDSHP_HFG_RAN_0.val,
      p_regs->TDSHP_TDSHP_HFG_RAN_1.val,
      p_regs->TDSHP_TDSHP_HFC_CON_0.val,
      p_regs->TDSHP_TDSHP_HFC_LUMA_0.val,
      p_regs->TDSHP_TDSHP_HFC_LUMA_1.val,
      p_regs->TDSHP_TDSHP_HFC_LUMA_2.val,
      p_regs->TDSHP_TDSHP_HFC_SLK_0.val,
      p_regs->TDSHP_TDSHP_HFC_SLK_1.val,
      p_regs->TDSHP_TDSHP_HFC_SLK_2.val,
      p_regs->TDSHP_TDSHP_HFG_ROUGHNESS.val);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

template<class T>
bool HwBlockTDSHP<T>::HFG_FW_calculate(RegType* p_regs) {
  // [HW constraints]: HFC_SL2_CPX1 < HFC_SL2_CPX2 < HFC_SL2_CPX3
  uint32_t HFC_SLK_CPX1 = p_regs->TDSHP_TDSHP_HFC_SLK_0.bits.TDSHP_HFC_SLK_CPX1;
  uint32_t HFC_SLK_CPX2 = p_regs->TDSHP_TDSHP_HFC_SLK_0.bits.TDSHP_HFC_SLK_CPX2;
  uint32_t HFC_SLK_CPX3 = p_regs->TDSHP_TDSHP_HFC_SLK_0.bits.TDSHP_HFC_SLK_CPX3;
  uint32_t HFC_LUMA_CPX1
    = p_regs->TDSHP_TDSHP_HFC_LUMA_0.bits.TDSHP_HFC_LUMA_CPX1;
  uint32_t HFC_LUMA_CPX2
    = p_regs->TDSHP_TDSHP_HFC_LUMA_0.bits.TDSHP_HFC_LUMA_CPX2;
  uint32_t HFC_LUMA_CPX3
    = p_regs->TDSHP_TDSHP_HFC_LUMA_0.bits.TDSHP_HFC_LUMA_CPX3;

  bool HFC_SL2_CPX_normal = (HFC_SLK_CPX1 < HFC_SLK_CPX2) &&
    (HFC_SLK_CPX2 < HFC_SLK_CPX3);
  bool HFC_LUMA_CPX_normal = (HFC_LUMA_CPX1 < HFC_LUMA_CPX2) &&
    (HFC_LUMA_CPX2 < HFC_LUMA_CPX3);

  uint32_t HFG_NOISE_GSEED
    = p_regs->TDSHP_TDSHP_HFG_RAN_0.bits.TDSHP_HFG_NOISE_GSEED;

  if (HFG_NOISE_GSEED == 0) {  // normal FW alg mode
    // generate randon number in range 0~65535
    p_regs->TDSHP_TDSHP_HFG_RAN_0.bits.TDSHP_HFG_NOISE_GSEED
      = ((unsigned int)time(NULL)) & 65535;
  }

  if (HFC_LUMA_CPX_normal == false) {
    // Set default value
    p_regs->TDSHP_TDSHP_HFC_LUMA_0.bits.TDSHP_HFC_LUMA_CPX1 = 64;
    p_regs->TDSHP_TDSHP_HFC_LUMA_0.bits.TDSHP_HFC_LUMA_CPX2 = 128;
    p_regs->TDSHP_TDSHP_HFC_LUMA_0.bits.TDSHP_HFC_LUMA_CPX3 = 192;
  }

  if (HFC_SL2_CPX_normal == false) {
    // Set default value
    p_regs->TDSHP_TDSHP_HFC_SLK_0.bits.TDSHP_HFC_SLK_CPX1 = 64;
    p_regs->TDSHP_TDSHP_HFC_SLK_0.bits.TDSHP_HFC_SLK_CPX2 = 128;
    p_regs->TDSHP_TDSHP_HFC_SLK_0.bits.TDSHP_HFC_SLK_CPX3 = 192;
  }

  return TRUE;
}

// realize implementations
template class HwBlockTDSHP<img_tdshp_p1a>;
template class HwBlockTDSHP<img_tdshp_p1b>;



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
