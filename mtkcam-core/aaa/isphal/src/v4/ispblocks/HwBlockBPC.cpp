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
#define LOG_TAG "HwBlockBPC"
#include <ispblocks/HwBlockBPC.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <math.h>
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockBPC<T>::HwBlockBPC(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_BPC);
}

template <class T>
bool HwBlockBPC<T>::isEnable(const mtk::isphal::v1_0::IspBlockControl* ctrl,
                             int sub_module_idx) const {
  if (sub_module_idx < 0) {
    return (BaseClass::isEnable(ctrl, kSubModuleBPC) ||
            BaseClass::isEnable(ctrl, kSubModuleCT) ||
            BaseClass::isEnable(ctrl, kSubModulePDC));
  } else {
    return BaseClass::isEnable(ctrl, sub_module_idx);
  }
}

template <class T>
int HwBlockBPC<T>::decision(TuningBuffer* /* tuning_buf */,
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

  int ispFunctionBPC = F_TOP_DB_MODULE_BPC_R1;
  int ispFunctionBPC_BPC = F_TOP_DB_MODULE_BPC_BPC_R1A;
  int ispFunctionBPC_PDC = F_TOP_DB_MODULE_BPC_PDC_R1A;
  int ispFunctionBPC_CT = F_TOP_DB_MODULE_BPC_CT_R1A;

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
// Top Control Doesn't Support R2, R3 Series
    if (sub_gid == GroupType::SubGroupId_R1) {
      ispFunctionBPC = F_TOP_DB_MODULE_BPC_R1;
      ispFunctionBPC_BPC = F_TOP_DB_MODULE_BPC_BPC_R1A;
      ispFunctionBPC_PDC = F_TOP_DB_MODULE_BPC_PDC_R1A;
      ispFunctionBPC_CT = F_TOP_DB_MODULE_BPC_CT_R1A;
    } else if (sub_gid == GroupType::SubGroupId_R2) {
      ispFunctionBPC = F_TOP_DB_MODULE_BPC_R2;
      ispFunctionBPC_BPC = F_TOP_DB_MODULE_BPC_BPC_R2A;
      ispFunctionBPC_PDC = F_TOP_DB_MODULE_BPC_PDC_R2A;
      ispFunctionBPC_CT = F_TOP_DB_MODULE_BPC_CT_R2A;
    } else if (sub_gid == GroupType::SubGroupId_R3) {
      ispFunctionBPC = F_TOP_DB_MODULE_BPC_R3;
      ispFunctionBPC_BPC = F_TOP_DB_MODULE_BPC_BPC_R3A;
      ispFunctionBPC_PDC = F_TOP_DB_MODULE_BPC_PDC_R3A;
      ispFunctionBPC_CT = F_TOP_DB_MODULE_BPC_CT_R3A;
    }
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    ispFunctionBPC = F_TOP_DB_MODULE_BPC_T1;
    ispFunctionBPC_BPC = F_TOP_DB_MODULE_BPC_BPC_T1A;
    ispFunctionBPC_PDC = F_TOP_DB_MODULE_BPC_PDC_T1A;
    ispFunctionBPC_CT = F_TOP_DB_MODULE_BPC_CT_T1A;
  }

  const bool is_enable_profile =
    ctrl->function_control.test(ispFunctionBPC);
  const bool is_enable_profile_bpc =
    ctrl->function_control.test(ispFunctionBPC_BPC);
  const bool is_enable_profile_pdc =
    ctrl->function_control.test(ispFunctionBPC_PDC);
  const bool is_enable_profile_ct =
    ctrl->function_control.test(ispFunctionBPC_CT);

  int32_t forceEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.bpc_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true, kSubModuleBPC);
    BaseClass::setEnable(ctrl, true, kSubModuleCT);
    BaseClass::setEnable(ctrl, true, kSubModulePDC);
    return 0;
  }

  // decistion p1 BPC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // BPC R1

      const bool debug_bpc = ctrl->debug_ctl_disable.bBPC_BPC_R1;
      const bool debug_ct = ctrl->debug_ctl_disable.bBPC_CT_R1;
      const bool debug_pdc = ctrl->debug_ctl_disable.bBPC_PDC_R1;

      if (debug_bpc || !is_enable_profile || !is_enable_profile_bpc ||
          ctrl->base->crm_enable) {
        BaseClass::setEnable(ctrl, false, kSubModuleBPC);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModuleBPC);
      }

      if (debug_ct || !is_enable_profile || !is_enable_profile_pdc ||
          ctrl->base->crm_enable) {
        BaseClass::setEnable(ctrl, false, kSubModulePDC);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModulePDC);
      }

      if (debug_pdc || !is_enable_profile || !is_enable_profile_ct ||
          ctrl->base->crm_enable) {
        BaseClass::setEnable(ctrl, false, kSubModuleCT);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModuleCT);
      }

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_BPC_BPC;

      CAM_TOP_CONTROL_LOG_V4("BPC_R1", "adb_bpc(%d) adb_ct(%d) adb_pdc(%d) "
                          "profile(%d) profile_bpc(%d) "
                          "profile_pdc(%d) profile_ct(%d)",
                          !debug_bpc, !debug_ct, !debug_pdc, is_enable_profile,
                          is_enable_profile_bpc, is_enable_profile_pdc,
                          is_enable_profile_ct);
    }
    if (sub_gid == GroupType::SubGroupId_R2) {
      // BPC R2

      const bool debug_bpc = ctrl->debug_ctl_disable.bBPC_BPC_R2;
      const bool debug_ct = ctrl->debug_ctl_disable.bBPC_CT_R2;
      const bool debug_pdc = ctrl->debug_ctl_disable.bBPC_PDC_R2;

      if (debug_bpc || !is_enable_profile || !is_enable_profile_bpc ||
          ctrl->base->crm_enable ||
          (ctrl->base->hwhdr_info.i4fus_num < 2)) {
        BaseClass::setEnable(ctrl, false, kSubModuleBPC);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModuleBPC);
      }

      if (debug_ct || !is_enable_profile || !is_enable_profile_pdc ||
          ctrl->base->crm_enable ||
          (ctrl->base->hwhdr_info.i4fus_num < 2)) {
        BaseClass::setEnable(ctrl, false, kSubModulePDC);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModulePDC);
      }

      if (debug_pdc || !is_enable_profile || !is_enable_profile_ct ||
          ctrl->base->crm_enable ||
          (ctrl->base->hwhdr_info.i4fus_num < 2)) {
        BaseClass::setEnable(ctrl, false, kSubModuleCT);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModuleCT);
      }

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_BPC_BPC_R2;

      CAM_TOP_CONTROL_LOG_V4("BPC_R2", "adb_bpc(%d) adb_ct(%d) adb_pdc(%d) "
                          "profile(%d) profile_bpc(%d) "
                          "profile_pdc(%d) profile_ct(%d)",
                          !debug_bpc, !debug_ct, !debug_pdc, is_enable_profile,
                          is_enable_profile_bpc, is_enable_profile_pdc,
                          is_enable_profile_ct);
    }
    if (sub_gid == GroupType::SubGroupId_R3) {
      // BPC R3

      const bool debug_bpc = ctrl->debug_ctl_disable.bBPC_BPC_R3;
      const bool debug_ct = ctrl->debug_ctl_disable.bBPC_CT_R3;
      const bool debug_pdc = ctrl->debug_ctl_disable.bBPC_PDC_R3;

      if (debug_bpc || !is_enable_profile || !is_enable_profile_bpc ||
          ctrl->base->crm_enable ||
        (ctrl->base->hwhdr_info.i4fus_num < 3)) {
        BaseClass::setEnable(ctrl, false, kSubModuleBPC);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModuleBPC);
      }

      if (debug_ct || !is_enable_profile || !is_enable_profile_pdc ||
          ctrl->base->crm_enable ||
        (ctrl->base->hwhdr_info.i4fus_num < 3)) {
        BaseClass::setEnable(ctrl, false, kSubModulePDC);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModulePDC);
      }

      if (debug_pdc || !is_enable_profile || !is_enable_profile_ct ||
          ctrl->base->crm_enable ||
        (ctrl->base->hwhdr_info.i4fus_num < 3)) {
        BaseClass::setEnable(ctrl, false, kSubModuleCT);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModuleCT);
      }

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_BPC_BPC_R3;

      CAM_TOP_CONTROL_LOG_V4("BPC_R3", "adb_bpc(%d) adb_ct(%d) adb_pdc(%d) "
                          "profile(%d) profile_bpc(%d) "
                          "profile_pdc(%d) profile_ct(%d)",
                          !debug_bpc, !debug_ct, !debug_pdc, is_enable_profile,
                          is_enable_profile_bpc, is_enable_profile_pdc,
                          is_enable_profile_ct);
    }
  }

  // decistion p2 BPC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // BPC T1

      const bool debug_bpc = ctrl->debug_ctl_disable.bBPC_BPC_T1;
      const bool debug_ct = ctrl->debug_ctl_disable.bBPC_CT_T1;
      const bool debug_pdc = ctrl->debug_ctl_disable.bBPC_PDC_T1;

      if (debug_bpc || !is_enable_profile || !is_enable_profile_bpc ||
          ctrl->base_imgsys->crm_enable) {
        BaseClass::setEnable(ctrl, false, kSubModuleBPC);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModuleBPC);
      }

      if (debug_ct || !is_enable_profile || !is_enable_profile_pdc ||
          ctrl->base_imgsys->crm_enable) {
        BaseClass::setEnable(ctrl, false, kSubModulePDC);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModulePDC);
      }

      if (debug_pdc || !is_enable_profile || !is_enable_profile_ct ||
          ctrl->base_imgsys->crm_enable) {
        BaseClass::setEnable(ctrl, false, kSubModuleCT);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModuleCT);
      }

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_BPC_BPC;

      IMG_TOP_CONTROL_LOG_V4("BPC_T1", "adb_bpc(%d) adb_ct(%d) adb_pdc(%d) "
                          "profile(%d) profile_bpc(%d) "
                          "profile_pdc(%d) profile_ct(%d)",
                          !debug_bpc, !debug_ct, !debug_pdc, is_enable_profile,
                          is_enable_profile_bpc, is_enable_profile_pdc,
                          is_enable_profile_ct);
    }
  }

  return 0;
}

template <class T>
int HwBlockBPC<T>::getNvram(TuningBuffer* tuning_buf,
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

  int ret_bpc, ret_ct, ret_pdc;
  ret_bpc = ret_ct = ret_pdc = -1;

  // get Nvram BPC
  if (BaseClass::isEnable(ctrl, kSubModuleBPC)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    auto err = _provider->readData<GroupType, DBType>(
      reinterpret_cast<DBType*>(p_regs), e_stage, sub_gid, ctrl);

    // ret_bpc = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleBPC);
  }

  // get Nvram BPC_CT
  if (BaseClass::isEnable(ctrl, kSubModuleCT)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    auto err = _provider->readData<GroupType_CT, DBType_CT>(
      reinterpret_cast<DBType_CT*>(p_regs), e_stage, sub_gid, ctrl);

    // ret_ct = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleCT);
  }

  // get Nvram BPC_PDC
  if (BaseClass::isEnable(ctrl, kSubModulePDC)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    auto err = _provider->readData<GroupType_PDC, DBType_PDC>(
      reinterpret_cast<DBType_PDC*>(p_regs), e_stage, sub_gid, ctrl);

    // ret_pdc = storeToLocal(tuning_buf, &db_data, ctrl, kSubModulePDC);
  }

  if (ret_bpc != -1 && ret_ct != -1 && ret_pdc != -1) {
    return 0;
  } else {
    return -1;
  }
}

template <class T>
int HwBlockBPC<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int sub_module_idx) {
  if (db_data == NULL)
    return -1;

  if (sub_module_idx == kSubModuleBPC) {
    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    const DBType* _db_data = static_cast<const DBType *>(db_data);

    SET_REG_FROM_DB_PTR(BPC_BPC_FUNC_CON, _db_data, BPC_BPC_TH_FINETUNE_EN);
    SET_REG_FROM_DB_PTR(BPC_BPC_FUNC_CON, _db_data, BPC_BPC_LUT_BIT_EXTEND_EN);
    SET_REG_FROM_DB_PTR(BPC_BPC_FUNC_CON, _db_data, BPC_BPC_STATIC_BP_EN);
    SET_REG_FROM_DB_PTR(BPC_BPC_FUNC_CON, _db_data, BPC_PDC_EN);
    SET_REG_FROM_DB_PTR(BPC_BPC_FUNC_CON, _db_data, BPC_CT_EN);
    SET_REG_FROM_DB_PTR(BPC_BPC_FUNC_CON, _db_data, BPC_BPC_EN);
    SET_REG_FROM_DB_PTR(BPC_BPC_OS_TH_0, _db_data, BPC_BPC_OS_TH_0);
    SET_REG_FROM_DB_PTR(BPC_BPC_OS_TH_1, _db_data, BPC_BPC_OS_TH_1);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_1, _db_data, BPC_BPC_TH_Y);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_1, _db_data, BPC_BPC_TH_LWB);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_2, _db_data, BPC_BPC_TH_Y2);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_2, _db_data, BPC_BPC_TH_UPB);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_3, _db_data, BPC_BPC_TH_Y4);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_3, _db_data, BPC_BPC_TH_Y3);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_4, _db_data, BPC_BPC_TH_Y5);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_5, _db_data, BPC_BPC_TH_Y6);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_6, _db_data, BPC_BPC_TH_Y7);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_7, _db_data, BPC_BPC_TH_XB);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_7, _db_data, BPC_BPC_TH_XA);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_8, _db_data, BPC_BPC_TH_XD);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_8, _db_data, BPC_BPC_TH_XC);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_9, _db_data, BPC_BPC_TH_XE);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_10, _db_data, BPC_BPC_TH_XF);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_11, _db_data, BPC_BPC_TH_SLF);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_11, _db_data, BPC_BPC_TH_SLE);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_11, _db_data, BPC_BPC_TH_SLD);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_11, _db_data, BPC_BPC_TH_SLC);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_11, _db_data, BPC_BPC_TH_SLB);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_11, _db_data, BPC_BPC_TH_SLA);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_12, _db_data, BPC_BPC_DK_TH_XB);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_12, _db_data, BPC_BPC_DK_TH_XA);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_13, _db_data, BPC_BPC_DK_TH_XD);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_13, _db_data, BPC_BPC_DK_TH_XC);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_14, _db_data, BPC_BPC_DK_TH_XE);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_15, _db_data, BPC_BPC_DK_TH_XF);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_16, _db_data, BPC_BPC_DK_TH_SLF);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_16, _db_data, BPC_BPC_DK_TH_SLE);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_16, _db_data, BPC_BPC_DK_TH_SLD);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_16, _db_data, BPC_BPC_DK_TH_SLC);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_16, _db_data, BPC_BPC_DK_TH_SLB);
    SET_REG_FROM_DB_PTR(BPC_BPC_IN_TH_16, _db_data, BPC_BPC_DK_TH_SLA);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_1, _db_data, BPC_BPC_C_TH_Y);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_1, _db_data, BPC_BPC_C_TH_LWB);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_2, _db_data, BPC_BPC_C_TH_Y2);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_2, _db_data, BPC_BPC_C_TH_UPB);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_3, _db_data, BPC_BPC_C_TH_Y4);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_3, _db_data, BPC_BPC_C_TH_Y3);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_4, _db_data, BPC_BPC_C_TH_Y5);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_5, _db_data, BPC_BPC_C_TH_Y6);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_6, _db_data, BPC_BPC_C_TH_Y7);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_7, _db_data, BPC_BPC_C_TH_XB);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_7, _db_data, BPC_BPC_C_TH_XA);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_8, _db_data, BPC_BPC_C_TH_XD);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_8, _db_data, BPC_BPC_C_TH_XC);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_9, _db_data, BPC_BPC_C_TH_XE);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_10, _db_data, BPC_BPC_C_TH_XF);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_11, _db_data, BPC_BPC_C_TH_SLF);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_11, _db_data, BPC_BPC_C_TH_SLE);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_11, _db_data, BPC_BPC_C_TH_SLD);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_11, _db_data, BPC_BPC_C_TH_SLC);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_11, _db_data, BPC_BPC_C_TH_SLB);
    SET_REG_FROM_DB_PTR(BPC_BPC_C_TH_11, _db_data, BPC_BPC_C_TH_SLA);
    SET_REG_FROM_DB_PTR(BPC_BPC_DET, _db_data, BPC_BPC_DET_MODE);
    SET_REG_FROM_DB_PTR(BPC_BPC_DET, _db_data, BPC_BPC_CS_RNG);
    SET_REG_FROM_DB_PTR(BPC_BPC_DET, _db_data, BPC_BPC_RNG);
    SET_REG_FROM_DB_PTR(BPC_BPC_DET, _db_data, BPC_BPC_CS_MODE);
    SET_REG_FROM_DB_PTR(BPC_BPC_DET, _db_data, BPC_BPC_EXC);
    SET_REG_FROM_DB_PTR(BPC_BPC_DET, _db_data, BPC_BPC_CT_LV);
    SET_REG_FROM_DB_PTR(BPC_BPC_DET, _db_data, BPC_BPC_NO_LV);
    SET_REG_FROM_DB_PTR(BPC_BPC_DET, _db_data, BPC_BPC_TH_MUL);
    SET_REG_FROM_DB_PTR(BPC_BPC_DET, _db_data, BPC_BPC_AVG_MODE);
    SET_REG_FROM_DB_PTR(BPC_BPC_COR, _db_data, BPC_BPC_DIR_MAX);
    SET_REG_FROM_DB_PTR(BPC_BPC_COR, _db_data, BPC_BPC_DIR_TH);
    SET_REG_FROM_DB_PTR(BPC_BPC_COR, _db_data, BPC_BPC_DIR_TH2);
    SET_REG_FROM_DB_PTR(BPC_BPC_COR, _db_data, BPC_BPC_CRC_MODE);
    SET_REG_FROM_DB_PTR(BPC_BPC_RANK, _db_data, BPC_BPC_RANK_IDXB);
    SET_REG_FROM_DB_PTR(BPC_BPC_RANK, _db_data, BPC_BPC_RANK_IDXR);
    SET_REG_FROM_DB_PTR(BPC_BPC_RANK, _db_data, BPC_BPC_RANK_IDXG);
    SET_REG_FROM_DB_PTR(BPC_BPC_BLD_1, _db_data, BPC_BPC_BLD_SP);
    SET_REG_FROM_DB_PTR(BPC_BPC_BLD_1, _db_data, BPC_BPC_BLD_LWB);
    SET_REG_FROM_DB_PTR(BPC_BPC_BLD_1, _db_data, BPC_BPC_BLD_MODE);
    SET_REG_FROM_DB_PTR(BPC_BPC_BLD_2, _db_data, BPC_BPC_SEMI_RATIO);
    SET_REG_FROM_DB_PTR(BPC_BPC_BLD_2, _db_data, BPC_BPC_BLD0);
    SET_REG_FROM_DB_PTR(BPC_BPC_BLD_2, _db_data, BPC_BPC_BLD1);
    SET_REG_FROM_DB_PTR(BPC_BPC_LL, _db_data, BPC_BPC_LL_LWB);
    SET_REG_FROM_DB_PTR(BPC_BPC_LL, _db_data, BPC_BPC_LL_LSP);
    SET_REG_FROM_DB_PTR(BPC_BPC_KBP_EXC_CON, _db_data, BPC_BPC_LBL_EXCL_MODE);
    SET_REG_FROM_DB_PTR(BPC_BPC_KBP_EXC_CON, _db_data, BPC_BPC_MEAN_EXCL_MODE);
    SET_REG_FROM_DB_PTR(BPC_BPC_KBP_EXC_CON, _db_data, BPC_BPC_OC_IGNORE_MODE);
  } else if (sub_module_idx == kSubModuleCT) {
    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    const DBType_CT* _db_data = static_cast<const DBType_CT *>(db_data);
    SET_REG_FROM_DB_PTR(BPC_CT_CON1, _db_data, BPC_CT_THRD);
    SET_REG_FROM_DB_PTR(BPC_CT_CON1, _db_data, BPC_CT_MBND);
    SET_REG_FROM_DB_PTR(BPC_CT_CON2, _db_data, BPC_CT_SLOPE);
    SET_REG_FROM_DB_PTR(BPC_CT_CON2, _db_data, BPC_CT_DIV);
    SET_REG_FROM_DB_PTR(BPC_CT_CON2, _db_data, BPC_CT_MD2);
    SET_REG_FROM_DB_PTR(BPC_CT_CON2, _db_data, BPC_CT_MD);
    SET_REG_FROM_DB_PTR(BPC_CT_BLD_1, _db_data, BPC_CT_LWB);
    SET_REG_FROM_DB_PTR(BPC_CT_BLD_2, _db_data, BPC_CT_UPB);
    SET_REG_FROM_DB_PTR(BPC_CT_BLD_3, _db_data, BPC_CT_USP);
    SET_REG_FROM_DB_PTR(BPC_CT_BLD_3, _db_data, BPC_CT_LSP);
  } else if (sub_module_idx == kSubModulePDC) {
    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    const DBType_PDC* _db_data = static_cast<const DBType_PDC *>(db_data);
    SET_REG_FROM_DB_PTR(BPC_PDC_CON, _db_data,
                        BPC_PDC_CT);
    SET_REG_FROM_DB_PTR(BPC_PDC_CON, _db_data,
                        BPC_PDC_MODE);
    SET_REG_FROM_DB_PTR(BPC_PDC_CON, _db_data,
                        BPC_PDC_ORI_EN);
    SET_REG_FROM_DB_PTR(BPC_PDC_CUR_BI, _db_data,
                        BPC_PDC_ISL);
    SET_REG_FROM_DB_PTR(BPC_PDC_CUR_BI, _db_data,
                        BPC_PDC_ITH);
    SET_REG_FROM_DB_PTR(BPC_PDC_CUR_BI, _db_data,
                        BPC_PDC_BSL);
    SET_REG_FROM_DB_PTR(BPC_PDC_CUR_BI, _db_data,
                        BPC_PDC_BTH);
    SET_REG_FROM_DB_PTR(BPC_PDC_TH_N, _db_data,
                        BPC_PDC_NTH);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GR_1, _db_data,
                        BPC_PDC_DIFF_TH_GR_Y1);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GR_2, _db_data,
                        BPC_PDC_DIFF_TH_GR_Y2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GR_3, _db_data,
                        BPC_PDC_DIFF_TH_GR_X2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GR_4, _db_data,
                        BPC_PDC_DIFF_TH_GR_Y3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GR_5, _db_data,
                        BPC_PDC_DIFF_TH_GR_X3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GR_SLP, _db_data,
                        BPC_PDC_DIFF_TH_GR_SLP3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GR_SLP, _db_data,
                        BPC_PDC_DIFF_TH_GR_SLP2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GR_SLP, _db_data,
                        BPC_PDC_DIFF_TH_GR_SLP1);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GB_1, _db_data,
                        BPC_PDC_DIFF_TH_GB_Y1);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GB_2, _db_data,
                        BPC_PDC_DIFF_TH_GB_Y2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GB_3, _db_data,
                        BPC_PDC_DIFF_TH_GB_X2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GB_4, _db_data,
                        BPC_PDC_DIFF_TH_GB_Y3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GB_5, _db_data,
                        BPC_PDC_DIFF_TH_GB_X3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GB_SLP, _db_data,
                        BPC_PDC_DIFF_TH_GB_SLP3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GB_SLP, _db_data,
                        BPC_PDC_DIFF_TH_GB_SLP2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_GB_SLP, _db_data,
                        BPC_PDC_DIFF_TH_GB_SLP1);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_R_1, _db_data,
                        BPC_PDC_DIFF_TH_R_Y1);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_R_2, _db_data,
                        BPC_PDC_DIFF_TH_R_Y2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_R_3, _db_data,
                        BPC_PDC_DIFF_TH_R_X2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_R_4, _db_data,
                        BPC_PDC_DIFF_TH_R_Y3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_R_5, _db_data,
                        BPC_PDC_DIFF_TH_R_X3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_R_SLP, _db_data,
                        BPC_PDC_DIFF_TH_R_SLP3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_R_SLP, _db_data,
                        BPC_PDC_DIFF_TH_R_SLP2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_R_SLP, _db_data,
                        BPC_PDC_DIFF_TH_R_SLP1);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_B_1, _db_data,
                        BPC_PDC_DIFF_TH_B_Y1);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_B_2, _db_data,
                        BPC_PDC_DIFF_TH_B_Y2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_B_3, _db_data,
                        BPC_PDC_DIFF_TH_B_X2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_B_4, _db_data,
                        BPC_PDC_DIFF_TH_B_Y3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_B_5, _db_data,
                        BPC_PDC_DIFF_TH_B_X3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_B_SLP, _db_data,
                        BPC_PDC_DIFF_TH_B_SLP3);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_B_SLP, _db_data,
                        BPC_PDC_DIFF_TH_B_SLP2);
    SET_REG_FROM_DB_PTR(BPC_PDC_DIFF_TH_B_SLP, _db_data,
                        BPC_PDC_DIFF_TH_B_SLP1);
    SET_REG_FROM_DB_PTR(BPC_PDC_BLD_WT, _db_data,
                        BPC_PDC_BLD_WT_SLP);
    SET_REG_FROM_DB_PTR(BPC_PDC_OS_TH, _db_data,
                        BPC_PDC_OS_TH);
    SET_REG_FROM_DB_PTR(BPC_BPC_KBP_EXC_CON, _db_data,
                        BPC_PDC_DIAGO_INTP_MODE);
    SET_REG_FROM_DB_PTR(BPC_BPC_KBP_EXC_CON, _db_data,
                        BPC_PDC_INTP_CC_EN);
    SET_REG_FROM_DB_PTR(BPC_BPC_KBP_EXC_CON, _db_data,
                        BPC_PDC_INTP_PD_MODE);
  }

  return 0;
}

template <class T>
int HwBlockBPC<T>::apply(TuningBuffer* tuning_buf,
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

  int is_enable = false;
  bool debug_bpc = false;
  bool debug_ct = false;
  bool debug_pdc = false;

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      debug_bpc = ctrl->debug_ctl_disable.bBPC_BPC_R1;
      debug_ct = ctrl->debug_ctl_disable.bBPC_CT_R1;
      debug_pdc = ctrl->debug_ctl_disable.bBPC_PDC_R1;
    } else if (sub_gid == GroupType::SubGroupId_R1) {
      debug_bpc = ctrl->debug_ctl_disable.bBPC_BPC_R2;
      debug_ct = ctrl->debug_ctl_disable.bBPC_CT_R2;
      debug_pdc = ctrl->debug_ctl_disable.bBPC_PDC_R2;
    } else if (sub_gid == GroupType::SubGroupId_R1) {
      debug_bpc = ctrl->debug_ctl_disable.bBPC_BPC_R3;
      debug_ct = ctrl->debug_ctl_disable.bBPC_CT_R3;
      debug_pdc = ctrl->debug_ctl_disable.bBPC_PDC_R3;
    }
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      debug_bpc = ctrl->debug_ctl_disable.bBPC_BPC_T1;
      debug_ct = ctrl->debug_ctl_disable.bBPC_CT_T1;
      debug_pdc = ctrl->debug_ctl_disable.bBPC_PDC_T1;
    }
  }

  if (BaseClass::isEnable(ctrl, kSubModuleBPC) ||
      BaseClass::isEnable(ctrl, kSubModulePDC) ||
      BaseClass::isEnable(ctrl, kSubModuleCT)) {
    is_enable = p_regs->BPC_BPC_FUNC_CON.bits.BPC_BPC_EN |
                p_regs->BPC_BPC_FUNC_CON.bits.BPC_CT_EN |
                p_regs->BPC_BPC_FUNC_CON.bits.BPC_PDC_EN;
  }

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
              "top control BPC/PDC/CT(%d/%d/%d) "
              "BPC_BPC_EN/BPC_CT_EN/BPC_PDC_EN(%d/%d/%d) "
              "result->top enable(%d)",
              BaseClass::isEnable(ctrl, kSubModuleBPC),
              BaseClass::isEnable(ctrl, kSubModulePDC),
              BaseClass::isEnable(ctrl, kSubModuleCT),
              p_regs->BPC_BPC_FUNC_CON.bits.BPC_BPC_EN,
              p_regs->BPC_BPC_FUNC_CON.bits.BPC_CT_EN,
              p_regs->BPC_BPC_FUNC_CON.bits.BPC_PDC_EN,
              is_enable);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
#if EN_RGBWM_R1
      auto& bpc_param = ctrl->base->RgbwModeInfo.fgWpath?
        reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
          reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.bpc_param :
        reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
          reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.bpc_param;
#else
      auto& bpc_param =
        reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
          reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.bpc_param;
#endif
      bpc_param.x_size = 0;
      bpc_param.y_size = 0;
    }
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      auto& bpc_param = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
        reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.bpc_param;
      bpc_param.x_size = 0;
      bpc_param.y_size = 0;
    }
  }

  if (is_enable) {
    p_regs->BPC_BPC_FUNC_CON.bits.BPC_BPC_EN &= !debug_bpc;
    p_regs->BPC_BPC_FUNC_CON.bits.BPC_CT_EN &= !debug_ct;
    p_regs->BPC_BPC_FUNC_CON.bits.BPC_PDC_EN &= !debug_pdc;
    p_regs->BPC_BPC_FUNC_CON.bits.BPC_BPC_LUT_BIT_EXTEND_EN &= !debug_pdc;

    int BPC_BPC_BLD0 = p_regs->BPC_BPC_BLD_2.bits.BPC_BPC_BLD0;
    int BPC_BPC_BLD1 = p_regs->BPC_BPC_BLD_2.bits.BPC_BPC_BLD1;
    if (BPC_BPC_BLD1 < BPC_BPC_BLD0) {
      p_regs->BPC_BPC_BLD_2.bits.BPC_BPC_BLD0 = 0;
      p_regs->BPC_BPC_BLD_2.bits.BPC_BPC_BLD1 = 64;
    }

    // decide stage
    constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
        isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                            : NSIspTuning::IDXCACHE_STAGE_P2;

    // update OBC offset
    constexpr size_t group_idx =
        GroupType::subGroupId2CtrlIdx(sub_gid);
    static_assert(group_idx != SIZE_MAX, "undefined sub group ID");
    if (ctrl->vhdr_instance_info[group_idx].is_valid &&
        ctrl->vhdr_instance_info[group_idx].operator_info.exp_mode
          != EExposure_OFF) {
      if (ctrl->vhdr_instance_info[group_idx].hwblock_obc_info.is_valid) {
        int32_t obc_ofst_avg =
          ctrl->vhdr_instance_info[group_idx].hwblock_obc_info.ofst.avg;
        if (obc_ofst_avg < -4096) {
          p_regs->BPC_BPC_OBC_ZOFST.bits.BPC_OBC_ZOFST = -4096;
        } else {
          p_regs->BPC_BPC_OBC_ZOFST.bits.BPC_OBC_ZOFST = obc_ofst_avg;
        }
      } else {
        HAL_LLE1("OBC offset hasn't been updated by HwBlockOBC yet");
      }

      int bit_diff =
        ctrl->vhdr_instance_info[group_idx].operator_info.operator_bit -
        ctrl->base->sensor_info.sensor_raw_bit;

      if (bit_diff == 2) {
        p_regs->BPC_BPC_FUNC_CON.bits.BPC_BPC_BIT_MODE = 0;
      } else if (bit_diff > 2) {
        p_regs->BPC_BPC_FUNC_CON.bits.BPC_BPC_BIT_MODE = 1;
      } else {
        p_regs->BPC_BPC_FUNC_CON.bits.BPC_BPC_BIT_MODE = 0;
        HAL_LLE1("unexpected bit diff gid(%d) gid2Ctrl(%lu) "
          "bit_o(%d) bit_s(%d)",
          getSubGroupId(), group_idx,
          ctrl->vhdr_instance_info[group_idx].operator_info.operator_bit,
          ctrl->base->sensor_info.sensor_raw_bit);
      }
    } else {
      HAL_LLE1("vhdr info is invalid. gid(%d) gid2Ctrl(%lu) is_valid(%d) "
               "exp_mode(%d)", getSubGroupId(), group_idx,
               ctrl->vhdr_instance_info[group_idx].is_valid,
               ctrl->vhdr_instance_info[group_idx].operator_info.exp_mode);
    }
  } else {
    p_regs->BPC_BPC_FUNC_CON.val = 0;
  }

  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.bpc_apply_log", 0);

  if (logEnable) {
    HAL_LLD1(
        "bpc_debug "
        "is_enable(%d) debug_bpc(%d) debug_ct(%d) debug_pdc(%d) "
        "BPC_BPC_FUNC_CON(0x%08x) "
        "BPC_BPC_OS_TH_0(0x%08x) "
        "BPC_BPC_OS_TH_0(0x%08x) "
        "BPC_BPC_IN_TH_1(0x%08x) "
        "BPC_BPC_IN_TH_2(0x%08x) "
        "BPC_BPC_IN_TH_3(0x%08x) "
        "BPC_BPC_IN_TH_4(0x%08x) "
        "BPC_BPC_IN_TH_5(0x%08x) "
        "BPC_BPC_IN_TH_6(0x%08x) "
        "BPC_BPC_IN_TH_7(0x%08x) "
        "BPC_BPC_IN_TH_8(0x%08x) "
        "BPC_BPC_IN_TH_9(0x%08x) "
        "BPC_BPC_IN_TH_10(0x%08x) "
        "BPC_BPC_IN_TH_11(0x%08x) "
        "BPC_BPC_IN_TH_12(0x%08x) "
        "BPC_BPC_IN_TH_13(0x%08x) "
        "BPC_BPC_IN_TH_14(0x%08x) "
        "BPC_BPC_IN_TH_15(0x%08x) "
        "BPC_BPC_IN_TH_16(0x%08x) "
        "BPC_BPC_C_TH_1(0x%08x) "
        "BPC_BPC_C_TH_2(0x%08x) "
        "BPC_BPC_C_TH_3(0x%08x) "
        "BPC_BPC_C_TH_4(0x%08x) "
        "BPC_BPC_C_TH_5(0x%08x) "
        "BPC_BPC_C_TH_6(0x%08x) "
        "BPC_BPC_C_TH_7(0x%08x) "
        "BPC_BPC_C_TH_8(0x%08x) "
        "BPC_BPC_C_TH_9(0x%08x) "
        "BPC_BPC_C_TH_10(0x%08x) "
        "BPC_BPC_C_TH_11(0x%08x) "
        "BPC_BPC_DET(0x%08x) "
        "BPC_BPC_COR(0x%08x) "
        "BPC_BPC_RANK(0x%08x) "
        "BPC_BPC_BLD_1(0x%08x) "
        "BPC_BPC_BLD_2(0x%08x) "
        "BPC_BPC_LL(0x%08x) "
        "BPC_CT_CON1(0x%08x) "
        "BPC_CT_CON2(0x%08x) "
        "BPC_CT_BLD_1(0x%08x) "
        "BPC_CT_BLD_2(0x%08x) "
        "BPC_CT_BLD_3(0x%08x) "
        "BPC_PDC_CON(0x%08x) "
        "BPC_PDC_CUR_BI(0x%08x) "
        "BPC_PDC_TH_N(0x%08x) "
        "BPC_PDC_DIFF_TH_GR_1(0x%08x) "
        "BPC_PDC_DIFF_TH_GR_2(0x%08x) "
        "BPC_PDC_DIFF_TH_GR_3(0x%08x) "
        "BPC_PDC_DIFF_TH_GR_4(0x%08x) "
        "BPC_PDC_DIFF_TH_GR_5(0x%08x) "
        "BPC_PDC_DIFF_TH_GR_SLP(0x%08x) "
        "BPC_PDC_DIFF_TH_GB_1(0x%08x) "
        "BPC_PDC_DIFF_TH_GB_2(0x%08x) "
        "BPC_PDC_DIFF_TH_GB_3(0x%08x) "
        "BPC_PDC_DIFF_TH_GB_4(0x%08x) "
        "BPC_PDC_DIFF_TH_GB_5(0x%08x) "
        "BPC_PDC_DIFF_TH_GB_SLP(0x%08x) "
        "BPC_PDC_DIFF_TH_R_1(0x%08x) "
        "BPC_PDC_DIFF_TH_R_2(0x%08x) "
        "BPC_PDC_DIFF_TH_R_3(0x%08x) "
        "BPC_PDC_DIFF_TH_R_4(0x%08x) "
        "BPC_PDC_DIFF_TH_R_5(0x%08x) "
        "BPC_PDC_DIFF_TH_R_SLP(0x%08x) "
        "BPC_PDC_DIFF_TH_B_1(0x%08x) "
        "BPC_PDC_DIFF_TH_B_2(0x%08x) "
        "BPC_PDC_DIFF_TH_B_3(0x%08x) "
        "BPC_PDC_DIFF_TH_B_4(0x%08x) "
        "BPC_PDC_DIFF_TH_B_5(0x%08x) "
        "BPC_PDC_DIFF_TH_B_SLP(0x%08x) "
        "BPC_PDC_BLD_WT(0x%08x) "
        "BPC_PDC_OS_TH(0x%08x) "
        "BPC_BPC_OBC_ZOFST(0x%08x) "
        "BPC_BPC_KBP_EXC_CON(0x%08x) ",
        is_enable, debug_bpc, debug_ct, debug_pdc,
        p_regs->BPC_BPC_FUNC_CON.val, p_regs->BPC_BPC_OS_TH_0.val,
        p_regs->BPC_BPC_OS_TH_0.val, p_regs->BPC_BPC_IN_TH_1.val,
        p_regs->BPC_BPC_IN_TH_2.val, p_regs->BPC_BPC_IN_TH_3.val,
        p_regs->BPC_BPC_IN_TH_4.val, p_regs->BPC_BPC_IN_TH_5.val,
        p_regs->BPC_BPC_IN_TH_6.val, p_regs->BPC_BPC_IN_TH_7.val,
        p_regs->BPC_BPC_IN_TH_8.val, p_regs->BPC_BPC_IN_TH_9.val,
        p_regs->BPC_BPC_IN_TH_10.val, p_regs->BPC_BPC_IN_TH_11.val,
        p_regs->BPC_BPC_IN_TH_12.val, p_regs->BPC_BPC_IN_TH_13.val,
        p_regs->BPC_BPC_IN_TH_14.val, p_regs->BPC_BPC_IN_TH_15.val,
        p_regs->BPC_BPC_IN_TH_16.val, p_regs->BPC_BPC_C_TH_1.val,
        p_regs->BPC_BPC_C_TH_2.val, p_regs->BPC_BPC_C_TH_3.val,
        p_regs->BPC_BPC_C_TH_4.val, p_regs->BPC_BPC_C_TH_5.val,
        p_regs->BPC_BPC_C_TH_6.val, p_regs->BPC_BPC_C_TH_7.val,
        p_regs->BPC_BPC_C_TH_8.val, p_regs->BPC_BPC_C_TH_9.val,
        p_regs->BPC_BPC_C_TH_10.val, p_regs->BPC_BPC_C_TH_11.val,
        p_regs->BPC_BPC_DET.val, p_regs->BPC_BPC_COR.val,
        p_regs->BPC_BPC_RANK.val, p_regs->BPC_BPC_BLD_1.val,
        p_regs->BPC_BPC_BLD_2.val, p_regs->BPC_BPC_LL.val,
        p_regs->BPC_CT_CON1.val, p_regs->BPC_CT_CON2.val,
        p_regs->BPC_CT_BLD_1.val, p_regs->BPC_CT_BLD_2.val,
        p_regs->BPC_CT_BLD_3.val, p_regs->BPC_PDC_CON.val,
        p_regs->BPC_PDC_CUR_BI.val, p_regs->BPC_PDC_TH_N.val,
        p_regs->BPC_PDC_DIFF_TH_GR_1.val, p_regs->BPC_PDC_DIFF_TH_GR_2.val,
        p_regs->BPC_PDC_DIFF_TH_GR_3.val, p_regs->BPC_PDC_DIFF_TH_GR_4.val,
        p_regs->BPC_PDC_DIFF_TH_GR_5.val, p_regs->BPC_PDC_DIFF_TH_GR_SLP.val,
        p_regs->BPC_PDC_DIFF_TH_GB_1.val, p_regs->BPC_PDC_DIFF_TH_GB_2.val,
        p_regs->BPC_PDC_DIFF_TH_GB_3.val, p_regs->BPC_PDC_DIFF_TH_GB_4.val,
        p_regs->BPC_PDC_DIFF_TH_GB_5.val, p_regs->BPC_PDC_DIFF_TH_GB_SLP.val,
        p_regs->BPC_PDC_DIFF_TH_R_1.val, p_regs->BPC_PDC_DIFF_TH_R_2.val,
        p_regs->BPC_PDC_DIFF_TH_R_3.val, p_regs->BPC_PDC_DIFF_TH_R_4.val,
        p_regs->BPC_PDC_DIFF_TH_R_5.val, p_regs->BPC_PDC_DIFF_TH_R_SLP.val,
        p_regs->BPC_PDC_DIFF_TH_B_1.val, p_regs->BPC_PDC_DIFF_TH_B_2.val,
        p_regs->BPC_PDC_DIFF_TH_B_3.val, p_regs->BPC_PDC_DIFF_TH_B_4.val,
        p_regs->BPC_PDC_DIFF_TH_B_5.val, p_regs->BPC_PDC_DIFF_TH_B_SLP.val,
        p_regs->BPC_PDC_BLD_WT.val, p_regs->BPC_PDC_OS_TH.val,
        p_regs->BPC_BPC_OBC_ZOFST.val, p_regs->BPC_BPC_KBP_EXC_CON.val);
  }
  return BaseClass::apply(tuning_buf, ctrl);
}

template <class T>
int HwBlockBPC<T>::sendcmd(IspBlockCmd cmd,
                           intptr_t arg1,
                           intptr_t /* arg2 */,
                           size_t /* arg1_size = sizeof(intptr_t) */,
                           size_t /* arg2_size = sizeof(intptr_t) */) {
  switch (cmd) {
    case kCmdGetFactoryModeParam: {
      bool debug_flag = BaseClass::getDebugFlag();

      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                  "%s: cmd kCmdGetFactoryModeParam",
                  BaseClass::getBlockName().c_str());

      TuningBuffer* tbuf = reinterpret_cast<TuningBuffer*>(arg1);

      RegType* p_regs = BaseClass::getRegisters(tbuf, nullptr);

      p_regs->BPC_BPC_FUNC_CON.bits.BPC_BPC_LUT_BIT_EXTEND_EN = 0;

      return BaseClass::apply(tbuf, NULL);
    } break;
    default:
      break;
  }
  return -ENOTSUP;
}

// realize implementations
#if EN_BPC_R1
template class HwBlockBPC<cam_bpc_r1>;
#endif
#if EN_BPC_R2
template class HwBlockBPC<cam_bpc_r2>;
#endif
#if EN_BPC_R3
template class HwBlockBPC<cam_bpc_r3>;
#endif
#if EN_BPC_R1W
template class HwBlockBPC<cam_bpc_r1w>;
#endif
#if EN_BPC_R2W
template class HwBlockBPC<cam_bpc_r2w>;
#endif
#if EN_BPC_R3W
template class HwBlockBPC<cam_bpc_r3w>;
#endif
#if EN_BPC_T1
template class HwBlockBPC<img_bpc_t1>;
#endif
};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
