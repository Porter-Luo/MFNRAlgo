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
#define LOG_TAG "HwBlockQBPC"
#include <ispblocks/HwBlockQBPC.h>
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
HwBlockQBPC<T>::HwBlockQBPC(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_QBPC);
}

inline static int64_t _bit_diff_transfer(int bit_diff, int64_t offset) {
  if (bit_diff >= 0) {
    return -((abs(offset) >> bit_diff) + 500) / 1000;
  } else {
    return -((abs(offset) << (-bit_diff)) + 500) / 1000;
  }
}

template <class T>
int HwBlockQBPC<T>::decision(TuningBuffer* /* tuning_buf */,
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
      mtk::isphal::GET_PROP("vendor.debug.isp.qbpc_r1_force_enable", 0):
      mtk::isphal::GET_PROP("vendor.debug.isp.qbpc_t1_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  const bool is_enable_profile = false;

  // decistion p2 QBPC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // QBPC R1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bQBPC_R1;
      // just check adb & MW 4-cell hint
      // sensor BP enable & sw top control will be checked in getNvram
      if (is_enable_dbg || !ctrl->base->crm_enable) {
        BaseClass::setEnable(ctrl, false);
      } else {
        BaseClass::setEnable(ctrl, true);
      }

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_QBPC;

      CAM_TOP_CONTROL_LOG_V4("QBPC_R1", "adb(%d) crm_enable(%d)",
        !is_enable_dbg, ctrl->base->crm_enable);
    }
  }
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // QBPC T1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bQBPC_T1;
      // just check adb & MW 4-cell hint
      // sensor BP enable & sw top control will be checked in getNvram
      if (is_enable_dbg || !ctrl->base_imgsys->crm_enable) {
        BaseClass::setEnable(ctrl, false);
      } else {
        BaseClass::setEnable(ctrl, true);
      }

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_QBPC;

      IMG_TOP_CONTROL_LOG_V4("QBPC_T1", "adb(%d) crm_enable(%d)",
        !is_enable_dbg, ctrl->base_imgsys->crm_enable);
    }
  }

  return 0;
}

template <class T>
int HwBlockQBPC<T>::getNvram(TuningBuffer* tuning_buf,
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
  auto _provider = static_cast<TuningProviderType*>(provider);

  int ret = -1;

  // get sw top control of QRM_PPRC
  SW_TOP_CONTROL_DATA_QRM topControlQRM = {};
  _provider->readDataForFeature(
    reinterpret_cast<void*>(&topControlQRM),
    sizeof(SW_TOP_CONTROL_DATA_QRM),
    NSIspTuning::F_SW_TOP_DB_MODULE_qrm,
    e_stage == NSIspTuning::IDXCACHE_STAGE_P1?
      ctrl->base->rMapping_Info_with_sys_info.mapping_info:
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info);

  bool sw_qrm_pprc_en = (topControlQRM.QRM_PPRC == 1);

  int32_t forceEnable =
    (e_stage == NSIspTuning::IDXCACHE_STAGE_P1)?
      mtk::isphal::GET_PROP("vendor.debug.isp.qbpc_r1_force_enable", 0):
      mtk::isphal::GET_PROP("vendor.debug.isp.qbpc_t1_force_enable", 0);

  if (!forceEnable) {
    //  check sensor BP enable & sw top control
    if (ctrl->base->sensor_info.bp_enable && !sw_qrm_pprc_en) {
      BaseClass::setEnable(ctrl, false);
    }
  }

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
              "bp_enable(%d) QRM_PPRC(%d)",
              ctrl->base->sensor_info.bp_enable, topControlQRM.QRM_PPRC);

  // get Nvram QBPC
  if (BaseClass::isEnable(ctrl)) {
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
                                int /* sub_module_idx */) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType *>(db_data);

  SET_REG_FROM_DB_PTR(QBPC_TBL_CTL, _db_data, QBPC_PDC_TYPE);
  // SET_REG_FROM_DB_PTR(QBPC_TBL_CTL, _db_data, QBPC_TBL_24B_EN);
  SET_REG_FROM_DB_PTR(QBPC_TBL_CTL, _db_data, QBPC_PDC_EN);
  SET_REG_FROM_DB_PTR(QBPC_TBL_CTL, _db_data, QBPC_BPC_EN);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_1, _db_data, QBPC_HOT_SLV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_1, _db_data, QBPC_HOT_LV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_1, _db_data, QBPC_CLD_SLV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_1, _db_data, QBPC_CLD_LV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_2, _db_data, QBPC_XTM_ULV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_2, _db_data, QBPC_XTM_LLV);
  SET_REG_FROM_DB_PTR(QBPC_DPD_CTL_2, _db_data, QBPC_XTM_EN);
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
  SET_REG_FROM_DB_PTR(QBPC_SPARE, _db_data, QBPC_SPARE);
#if EN_QBPC_GNL
  SET_REG_FROM_DB_PTR(QBPC_GNL_CTL, _db_data, QBPC_JNX_TH);
  SET_REG_FROM_DB_PTR(QBPC_GNL_CTL, _db_data, QBPC_JNX_EN);
#endif

  return 0;
}

template<class T>
int HwBlockQBPC<T>::apply(TuningBuffer* tuning_buf,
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

    p_regs->QBPC_OBC1.bits.QBPC_OBC_OFST_R = ofst_r;
    p_regs->QBPC_OBC1.bits.QBPC_OBC_OFST_B = ofst_b;
    p_regs->QBPC_OBC2.bits.QBPC_OBC_OFST_GR = ofst_gr;
    p_regs->QBPC_OBC2.bits.QBPC_OBC_OFST_GB = ofst_gb;
    p_regs->QBPC_OBC3.bits.QBPC_OBC_ZOFST = max_ofst;

    // RPG
    const int rpg_r = ctrl->base->awb_info.rpg.i4R;
    const int rpg_g = ctrl->base->awb_info.rpg.i4G;
    const int rpg_b = ctrl->base->awb_info.rpg.i4B;

    // WB
    p_regs->QBPC_WBG1.bits.QBPC_WB_GN_R = rpg_r;
    p_regs->QBPC_WBG1.bits.QBPC_WB_GN_B = rpg_b;
    p_regs->QBPC_WBG2.bits.QBPC_WB_GN_GR = rpg_g;
    p_regs->QBPC_WBG2.bits.QBPC_WB_GN_GB = rpg_g;

    // WB inverse gain
    auto inverseGain = [](int val) -> int {
      if (val == 0)
        return 0;
      return (((1 << 19) / val) + 1) >> 1;
    };
    p_regs->QBPC_WBG3.bits.QBPC_WB_IGN_R = inverseGain(rpg_r);
    p_regs->QBPC_WBG3.bits.QBPC_WB_IGN_B = inverseGain(rpg_b);
    p_regs->QBPC_WBG4.bits.QBPC_WB_IGN_GR = inverseGain(rpg_g);
    p_regs->QBPC_WBG4.bits.QBPC_WB_IGN_GB = inverseGain(rpg_g);

#if EN_QBPC_GNL
    if (ctrl->crm_operator_bit == 12) {
      p_regs->QBPC_GNL_CTL.bits.QBPC_DS_BIT = 2;
    } else if (ctrl->crm_operator_bit == 14) {
      p_regs->QBPC_GNL_CTL.bits.QBPC_DS_BIT = 4;
    } else {
      HAL_LLE1("unexpected crm bit (%d) for QBPC", ctrl->crm_operator_bit);
    }
#endif
  }

  int32_t logEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.qbpc_apply_log", 0);
  if (logEnable) {
    HAL_LLD1(
      "QBPC_debug is_enable(%d) "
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
      "QBPC_BPD_R5_CTL_1(0x%08x) "
      "QBPC_SPARE(0x%08x) "
      "QBPC_OBC1(0x%08x) "
      "QBPC_OBC2(0x%08x) "
      "QBPC_OBC3(0x%08x) "
      "QBPC_WBG1(0x%08x) "
      "QBPC_WBG2(0x%08x) "
      "QBPC_WBG3(0x%08x) "
      "QBPC_WBG4(0x%08x)",
      is_enable,
      p_regs->QBPC_TBL_CTL.val,
      p_regs->QBPC_DPD_CTL_1.val,
      p_regs->QBPC_DPD_CTL_2.val,
      p_regs->QBPC_RC_CTL_1.val,
      p_regs->QBPC_RC_CTL_2.val,
      p_regs->QBPC_BPD_R1_CTL_1.val,
      p_regs->QBPC_BPD_R1_CTL_2.val,
      p_regs->QBPC_BPD_R1_CTL_3.val,
      p_regs->QBPC_BPD_R1_CTL_4.val,
      p_regs->QBPC_BPD_R1_CTL_5.val,
      p_regs->QBPC_BPD_R2_CTL_1.val,
      p_regs->QBPC_BPD_R2_CTL_2.val,
      p_regs->QBPC_BPD_R2_CTL_3.val,
      p_regs->QBPC_BPD_R2_CTL_4.val,
      p_regs->QBPC_BPD_R2_CTL_5.val,
      p_regs->QBPC_BPD_R3_CTL_1.val,
      p_regs->QBPC_BPD_R3_CTL_2.val,
      p_regs->QBPC_BPD_R3_CTL_3.val,
      p_regs->QBPC_BPD_R3_CTL_4.val,
      p_regs->QBPC_BPD_R3_CTL_5.val,
      p_regs->QBPC_BPD_R4_CTL_1.val,
      p_regs->QBPC_BPD_R4_CTL_2.val,
      p_regs->QBPC_BPD_R4_CTL_3.val,
      p_regs->QBPC_BPD_R4_CTL_4.val,
      p_regs->QBPC_BPD_R4_CTL_5.val,
      p_regs->QBPC_BPD_R5_CTL_1.val,
      p_regs->QBPC_SPARE.val,
      p_regs->QBPC_OBC1.val,
      p_regs->QBPC_OBC2.val,
      p_regs->QBPC_OBC3.val,
      p_regs->QBPC_WBG1.val,
      p_regs->QBPC_WBG2.val,
      p_regs->QBPC_WBG3.val,
      p_regs->QBPC_WBG4.val);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_QBPC_R1
template class HwBlockQBPC<cam_qbpc_r1>;
#endif
#if EN_QBPC_T1
template class HwBlockQBPC<img_qbpc_t1>;
#endif



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
