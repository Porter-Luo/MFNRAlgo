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
#include <ispblocks/HwBlockQBPC.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockQBPC"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockQBPC<T>::HwBlockQBPC(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_QBPC);
}

template <class T>
int HwBlockQBPC<T>::decision(TuningBuffer* tuning_buf,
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
    ctrl->function_control.test(F_TOP_DB_MODULE_QBPC_T1);

  int32_t forceEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.qbpc_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p2 QBPC
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6895)
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // QBPC R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bQBPC_R1;

      if (is_enable_dbg || !ctrl->base->qbpc_enable)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_QBPC;

      IMG_TOP_CONTROL_LOG("QBPC_R1",
        "adb(%d) profile(%d)",
        !is_enable_dbg, ctrl->base->qbpc_enable);
    }
  }
#endif
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // QBPC T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bQBPC_T1;

      if (is_enable_dbg || !ctrl->base_imgsys->qbpc_enable)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_QBPC;

      IMG_TOP_CONTROL_LOG("QBPC_T1",
        "adb(%d) profile(%d)",
        !is_enable_dbg, ctrl->base_imgsys->qbpc_enable);
    }
  }

  return 0;
}

template <class T>
int HwBlockQBPC<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram QBPC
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
int HwBlockQBPC<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int sub_module_idx) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  const DBType* _db_data = static_cast<const DBType *>(db_data);

  SET_REG_FROM_DB_PTR(QBPC_TBL_CTL, _db_data, QBPC_TBL_24B_EN);
  SET_REG_FROM_DB_PTR(QBPC_TBL_CTL, _db_data, QBPC_PDC_EN);
  SET_REG_FROM_DB_PTR(QBPC_TBL_CTL, _db_data, QBPC_BPC_EN);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_1, _db_data, QBPC_HOT_SLV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_1, _db_data, QBPC_HOT_LV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_1, _db_data, QBPC_CLD_SLV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_1, _db_data, QBPC_CLD_LV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_2, _db_data, QBPC_XTM_ULV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_2, _db_data, QBPC_XTM_LLV);
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6895)
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_2, _db_data, QBPC_XTM_EN);
#endif
  SET_REG_FROM_DB_PTR(QBPC_RC_CTL_1, _db_data, QBPC_RC_THD);
  SET_REG_FROM_DB_PTR(QBPC_RC_CTL_1, _db_data, QBPC_RC_UPB);
  SET_REG_FROM_DB_PTR(QBPC_RC_CTL_1, _db_data, QBPC_RC_LWB);
  SET_REG_FROM_DB_PTR(QBPC_RC_CTL_1, _db_data, QBPC_RC_FLV);
  SET_REG_FROM_DB_PTR(QBPC_RC_CTL_2, _db_data, QBPC_RC_SLP);
  SET_REG_FROM_DB_PTR(QBPC_BPD_CTL, _db_data, QBPC_NS_LV_UPB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_CTL, _db_data, QBPC_NS_LV_LWB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_CTL, _db_data, QBPC_NS_LV);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_1, _db_data, QBPC_R1_DS_THB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_1, _db_data, QBPC_R1_DS_THA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_1, _db_data, QBPC_R1_DS_UPB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_1, _db_data, QBPC_R1_DS_LWB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_2, _db_data, QBPC_R1_DS_SLB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_2, _db_data, QBPC_R1_DS_SLA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_3, _db_data, QBPC_R1_ES_THB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_3, _db_data, QBPC_R1_ES_THA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_3, _db_data, QBPC_R1_ES_UPB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_3, _db_data, QBPC_R1_ES_LWB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_4, _db_data, QBPC_R1_ES_SLB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_4, _db_data, QBPC_R1_ES_SLA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_5, _db_data, QBPC_R1_ES1);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_5, _db_data, QBPC_R1_DS2);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_5, _db_data, QBPC_R1_DS1);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R1_CTL_5, _db_data, QBPC_R1_ES_MSK);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_1, _db_data, QBPC_R2_DS_THB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_1, _db_data, QBPC_R2_DS_THA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_1, _db_data, QBPC_R2_DS_UPB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_1, _db_data, QBPC_R2_DS_LWB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_2, _db_data, QBPC_R2_DS_SLB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_2, _db_data, QBPC_R2_DS_SLA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_3, _db_data, QBPC_R2_ES_THB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_3, _db_data, QBPC_R2_ES_THA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_3, _db_data, QBPC_R2_ES_UPB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_3, _db_data, QBPC_R2_ES_LWB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_4, _db_data, QBPC_R2_ES_SLB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_4, _db_data, QBPC_R2_ES_SLA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_5, _db_data, QBPC_R2_ES1);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_5, _db_data, QBPC_R2_DS1);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_5, _db_data, QBPC_R2_ES_MSK2);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R2_CTL_5, _db_data, QBPC_R2_ES_MSK1);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_1, _db_data, QBPC_R3_DS_THB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_1, _db_data, QBPC_R3_DS_THA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_1, _db_data, QBPC_R3_DS_UPB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_1, _db_data, QBPC_R3_DS_LWB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_2, _db_data, QBPC_R3_DS_SLB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_2, _db_data, QBPC_R3_DS_SLA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_3, _db_data, QBPC_R3_ES_THB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_3, _db_data, QBPC_R3_ES_THA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_3, _db_data, QBPC_R3_ES_UPB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_3, _db_data, QBPC_R3_ES_LWB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_4, _db_data, QBPC_R3_ES_SLB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_4, _db_data, QBPC_R3_ES_SLA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_5, _db_data, QBPC_R3_ES1);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_5, _db_data, QBPC_R3_DS1);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R3_CTL_5, _db_data, QBPC_R3_ES_MSK);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_1, _db_data, QBPC_R4_DS_THB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_1, _db_data, QBPC_R4_DS_THA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_1, _db_data, QBPC_R4_DS_UPB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_1, _db_data, QBPC_R4_DS_LWB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_2, _db_data, QBPC_R4_DS_SLB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_2, _db_data, QBPC_R4_DS_SLA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_3, _db_data, QBPC_R4_ES_THB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_3, _db_data, QBPC_R4_ES_THA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_3, _db_data, QBPC_R4_ES_UPB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_3, _db_data, QBPC_R4_ES_LWB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_4, _db_data, QBPC_R4_ES_SLB);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_4, _db_data, QBPC_R4_ES_SLA);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_5, _db_data, QBPC_R4_ES1);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_5, _db_data, QBPC_R4_DS1);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_5, _db_data, QBPC_R4_ES_MSK2);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R4_CTL_5, _db_data, QBPC_R4_ES_MSK1);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R5_CTL_1, _db_data, QBPC_R5_THD_GN2);
  SET_REG_FROM_DB_PTR(QBPC_BPD_R5_CTL_1, _db_data, QBPC_R5_THD_GN1);

  return 0;
}

template<class T>
int HwBlockQBPC<T>::apply(TuningBuffer* tuning_buf,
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

  int32_t logEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.qbpc_apply_log", 0);
  if (logEnable) {
    MTKISPHAL_LOGD(
      "[%s] QBPC_debug is_enable(%d) "
      "QBPC_TBL_CTL(0x%08x) "
      "QBPC_DPD_CTL_1(0x%08x) "
      "QBPC_DPD_CTL_2(0x%08x) "
      "QBPC_RC_CTL_1(0x%08x) "
      "QBPC_RC_CTL_2(0x%08x) "
      "QBPC_BPD_R1_CTL_1(0x%08x) "
      "QBPC_BPD_R1_CTL_2(0x%08x) "
      "QBPC_BPD_R1_CTL_3(0x%08x) "
      "QBPC_BPD_R1_CTL_4(0x%08x) "
      "QBPC_BPD_R1_CTL_5(0x%08x) "
      "QBPC_BPD_R2_CTL_1(0x%08x) "
      "QBPC_BPD_R2_CTL_2(0x%08x) "
      "QBPC_BPD_R2_CTL_3(0x%08x) "
      "QBPC_BPD_R2_CTL_4(0x%08x) "
      "QBPC_BPD_R2_CTL_5(0x%08x) "
      "QBPC_BPD_R3_CTL_1(0x%08x) "
      "QBPC_BPD_R3_CTL_2(0x%08x) "
      "QBPC_BPD_R3_CTL_3(0x%08x) "
      "QBPC_BPD_R3_CTL_4(0x%08x) "
      "QBPC_BPD_R3_CTL_5(0x%08x) "
      "QBPC_BPD_R4_CTL_1(0x%08x) "
      "QBPC_BPD_R4_CTL_2(0x%08x) "
      "QBPC_BPD_R4_CTL_3(0x%08x) "
      "QBPC_BPD_R4_CTL_4(0x%08x) "
      "QBPC_BPD_R4_CTL_5(0x%08x) "
      "QBPC_BPD_R5_CTL_1(0x%08x)",
      __FUNCTION__, is_enable,
      p_regs->QBPC_TBL_CTL,
      p_regs->QBPC_DPD_CTL_1,
      p_regs->QBPC_DPD_CTL_2,
      p_regs->QBPC_RC_CTL_1,
      p_regs->QBPC_RC_CTL_2,
      p_regs->QBPC_BPD_R1_CTL_1,
      p_regs->QBPC_BPD_R1_CTL_2,
      p_regs->QBPC_BPD_R1_CTL_3,
      p_regs->QBPC_BPD_R1_CTL_4,
      p_regs->QBPC_BPD_R1_CTL_5,
      p_regs->QBPC_BPD_R2_CTL_1,
      p_regs->QBPC_BPD_R2_CTL_2,
      p_regs->QBPC_BPD_R2_CTL_3,
      p_regs->QBPC_BPD_R2_CTL_4,
      p_regs->QBPC_BPD_R2_CTL_5,
      p_regs->QBPC_BPD_R3_CTL_1,
      p_regs->QBPC_BPD_R3_CTL_2,
      p_regs->QBPC_BPD_R3_CTL_3,
      p_regs->QBPC_BPD_R3_CTL_4,
      p_regs->QBPC_BPD_R3_CTL_5,
      p_regs->QBPC_BPD_R4_CTL_1,
      p_regs->QBPC_BPD_R4_CTL_2,
      p_regs->QBPC_BPD_R4_CTL_3,
      p_regs->QBPC_BPD_R4_CTL_4,
      p_regs->QBPC_BPD_R4_CTL_5,
      p_regs->QBPC_BPD_R5_CTL_1);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6895)
template class HwBlockQBPC<cam_qbpc_r1>;
#endif
template class HwBlockQBPC<img_qbpc_t1>;



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
