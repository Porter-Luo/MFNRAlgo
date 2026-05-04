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
#define LOG_TAG "HwBlockOBC"

// Dynamic Algo Manager
#include <dynobc_mgr/dynobc_mgr.h>

#include <ispblocks/HwBlockOBC.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <math.h>
#include <memory>
#include <string>
#include <algorithm>
#include <iostream>

#define MIN(a, b) ((a) < (b) ? (a) : (b))

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockOBC<T>::HwBlockOBC(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_OBC);
  m_auto_test_en = mtk::isphal::FORCE_GET_PROP("vendor.autotesttool.enable", 0);
  m_pDynObcMgr = DynObcMgr::createInstance(BaseClass::getSensorIdx(),
                                           BaseClass::getUserId());
}

inline static int64_t _bit_diff_transfer(int bit_diff, int64_t offset) {
  if (bit_diff >= 0) {
    return -(abs(offset) << bit_diff);
  } else {
    return -((abs(offset) + (1 << (-bit_diff - 1))) >> (-bit_diff));
  }
}

inline static int64_t _bit_diff_transfer_comp(int bit_diff, int64_t comp) {
  if (bit_diff >= 0) {
    if (comp >= 0) {
      return (comp << bit_diff);
    } else {
      return -(abs(comp) << bit_diff);
    }
  } else {
    if (comp >= 0) {
       return ((comp + (1 << (-bit_diff - 1))) >> (-bit_diff));
    } else {
      return -((abs(comp) + (1 << (-bit_diff - 1))) >> (-bit_diff));
    }
  }
}

template <class T>
int HwBlockOBC<T>::decision(TuningBuffer* /* tuning_buf */,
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

  int ispFunctionOBC = F_TOP_DB_MODULE_OBC_R1;

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    // Top Control Doesn't Support R2, R3 Series
    if (sub_gid == GroupType::SubGroupId_R1) {
      ispFunctionOBC = F_TOP_DB_MODULE_OBC_R1;
    } else if (sub_gid == GroupType::SubGroupId_R2) {
      ispFunctionOBC = F_TOP_DB_MODULE_OBC_R2;
    } else if (sub_gid == GroupType::SubGroupId_R3) {
      ispFunctionOBC = F_TOP_DB_MODULE_OBC_R3;
    }
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    ispFunctionOBC = F_TOP_DB_MODULE_OBC_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionOBC);

  int32_t forceEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.obc_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p1 OBC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // OBC R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bOBC_R1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_OBC;

      CAM_TOP_CONTROL_LOG_V4("OBC_R1", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R2) {
      // OBC R2

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bOBC_R2;

      if (is_enable_dbg || (!is_enable_profile) ||
          (ctrl->base->hwhdr_info.i4fus_num < 2))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_OBC_R2;

      CAM_TOP_CONTROL_LOG_V4("OBC_R2", "adb(%d) profile(%d) 2/3-exp(%d)",
                          !is_enable_dbg, is_enable_profile,
                          (ctrl->base->hwhdr_info.i4fus_num > 1));
    }
    if (sub_gid == GroupType::SubGroupId_R3) {
      // OBC R3

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bOBC_R3;

      if (is_enable_dbg || (!is_enable_profile) ||
          (ctrl->base->hwhdr_info.i4fus_num < 3))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_OBC_R3;

      CAM_TOP_CONTROL_LOG_V4("OBC_R3", "adb(%d) profile(%d) 3-exp(%d)",
                          !is_enable_dbg, is_enable_profile,
                          (ctrl->base->hwhdr_info.i4fus_num > 2));
    }
  }

  // decistion p2 OBC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // OBC T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bOBC_T1;
      const bool is_disable_format =
          ((ctrl->base_imgsys->srcimg_descriptor.format ==
            kImageFormatMtkDirectYuv) ||
           (ctrl->base_imgsys->srcimg_descriptor.format ==
            kImageFormatMtkYuvReProc));

      if (is_enable_dbg || !is_enable_profile || is_disable_format)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_OBC;

      IMG_TOP_CONTROL_LOG_V4("OBC_T1", "adb(%d) profile(%d) format(%d)",
                          !is_enable_dbg, is_enable_profile,
                          !is_disable_format);

      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                  "is_enable_profile %d, "
                  "base_imgsys->srcimg_descriptor format %d, "
                  "is disable format %d",
                  is_enable_profile,
                  ctrl->base_imgsys->srcimg_descriptor.format,
                  is_disable_format);
    }
  }

  return 0;
}
template <class T>
bool HwBlockOBC<T>::writeCtrl(TuningBuffer* tuning_buf,
                              v1_0::IspBlockControl* ctrl,
                              void* /* param_ptr */) {
  if (BaseClass::isEnable(ctrl)) {
      // no need to write param_ptr
      RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

      constexpr size_t group_idx =
        GroupType::subGroupId2CtrlIdx(getSubGroupId());
      static_assert(group_idx != SIZE_MAX, "undefined sub group ID");

      IspBlockControl::VHDR_SETTING& instance_info =
        ctrl->vhdr_instance_info[group_idx];

      int32_t& bit_diff = instance_info.hwblock_obc_info.bit_diff;

      instance_info.hwblock_obc_info.is_valid = true;

      // ofst info
      instance_info.hwblock_obc_info.ofst.r =
          p_regs->OBC_OFFSET_R.bits.OBC_OFST_R;
      instance_info.hwblock_obc_info.ofst.b =
          p_regs->OBC_OFFSET_B.bits.OBC_OFST_B;
      instance_info.hwblock_obc_info.ofst.gr =
          p_regs->OBC_OFFSET_GR.bits.OBC_OFST_GR;
      instance_info.hwblock_obc_info.ofst.gb =
          p_regs->OBC_OFFSET_GB.bits.OBC_OFST_GB;

      instance_info.hwblock_obc_info.ofst.avg =
          (instance_info.hwblock_obc_info.ofst.r +
           instance_info.hwblock_obc_info.ofst.b +
           instance_info.hwblock_obc_info.ofst.gr +
           instance_info.hwblock_obc_info.ofst.gb - 2) /
          4;

      if (bit_diff > 2) {
        instance_info.hwblock_obc_info.ofst.avg_with_bit =
            (instance_info.hwblock_obc_info.ofst.r +
             instance_info.hwblock_obc_info.ofst.b +
             instance_info.hwblock_obc_info.ofst.gr +
             instance_info.hwblock_obc_info.ofst.gb -
             2 * (1 << (bit_diff - 2))) / (4 * (1 << (bit_diff - 2)));
      } else {
        instance_info.hwblock_obc_info.ofst.avg_with_bit =
          instance_info.hwblock_obc_info.ofst.avg;
      }

      int64_t max_obc_ofst = 0;
      const int64_t obc_ofst_r =
        instance_info.hwblock_obc_info.dyn_obc_en?
          instance_info.hwblock_obc_info.fw_max_ofst_r :
          instance_info.hwblock_obc_info.OBC_OFST_OP_R;
      const int64_t obc_ofst_gr =
        instance_info.hwblock_obc_info.dyn_obc_en?
          instance_info.hwblock_obc_info.fw_max_ofst_gr :
          instance_info.hwblock_obc_info.OBC_OFST_OP_GR;
      const int64_t obc_ofst_gb =
        instance_info.hwblock_obc_info.dyn_obc_en?
          instance_info.hwblock_obc_info.fw_max_ofst_gb :
          instance_info.hwblock_obc_info.OBC_OFST_OP_GB;
      const int64_t obc_ofst_b =
        instance_info.hwblock_obc_info.dyn_obc_en?
          instance_info.hwblock_obc_info.fw_max_ofst_b :
          instance_info.hwblock_obc_info.OBC_OFST_OP_B;

      if (max_obc_ofst > obc_ofst_r) {
        max_obc_ofst = obc_ofst_r;
      }
      if (max_obc_ofst > obc_ofst_gr) {
        max_obc_ofst = obc_ofst_gr;
      }
      if (max_obc_ofst > obc_ofst_gb) {
        max_obc_ofst = obc_ofst_gb;
      }
      if (max_obc_ofst > obc_ofst_b) {
        max_obc_ofst = obc_ofst_b;
      }

      instance_info.hwblock_obc_info.ofst.max_ofst =
        static_cast<float>(max_obc_ofst) / 1000;

      int32_t min_hw_obc_gain = p_regs->OBC_OBG_RB.bits.OBC_GAIN_B;
      if (p_regs->OBC_OBG_RB.bits.OBC_GAIN_R < min_hw_obc_gain) {
        min_hw_obc_gain = p_regs->OBC_OBG_RB.bits.OBC_GAIN_R;
      }
      if (p_regs->OBC_OBG_G.bits.OBC_GAIN_GB < min_hw_obc_gain) {
        min_hw_obc_gain = p_regs->OBC_OBG_G.bits.OBC_GAIN_GB;
      }
      if (p_regs->OBC_OBG_G.bits.OBC_GAIN_GR < min_hw_obc_gain) {
        min_hw_obc_gain = p_regs->OBC_OBG_G.bits.OBC_GAIN_GR;
      }

      instance_info.hwblock_obc_info.min_hw_obc_gain = min_hw_obc_gain;

      // register, no sync effect
      instance_info.hwblock_obc_info.OBC_BLD_MXRT =
          p_regs->OBC_GRAY_BLD_0.bits.OBC_BLD_MXRT;
      instance_info.hwblock_obc_info.OBC_BLD_LOW =
          p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_LOW;
      instance_info.hwblock_obc_info.OBC_BLD_SLP =
          p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_SLP;

      // update to caminfo for user without hw knowledge (not in sendbox)
      ctrl->base->obc_ofst_valid = true;
      ctrl->base->obc_ofst[0] =
        ctrl->vhdr_instance_info[0].hwblock_obc_info.ofst.r;
      ctrl->base->obc_ofst[1] =
        ctrl->vhdr_instance_info[0].hwblock_obc_info.ofst.gr;
      ctrl->base->obc_ofst[2] =
        ctrl->vhdr_instance_info[0].hwblock_obc_info.ofst.gb;
      ctrl->base->obc_ofst[3] =
        ctrl->vhdr_instance_info[0].hwblock_obc_info.ofst.b;
  }
  return true;
}

template <class T>
int HwBlockOBC<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram OBC
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    constexpr size_t group_idx =
        GroupType::subGroupId2CtrlIdx(getSubGroupId());

    IspBlockControl::VHDR_SETTING& instance_info =
        ctrl->vhdr_instance_info[group_idx];
    int exp_mode = instance_info.operator_info.exp_mode;
    int32_t& bit_diff = instance_info.hwblock_obc_info.bit_diff;
    bit_diff = instance_info.operator_info.operator_bit -
               ctrl->base->sensor_info.sensor_raw_bit;

    HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                "bit diff (%d)", bit_diff);

    DBType db_data = {};
    DBType_FW_OBC db_data_fw_obc = {};

    auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                      sub_gid, ctrl);

    int comp_tune_bit = 0;
    int comp_ofst_r = 0;
    int comp_ofst_gr = 0;
    int comp_ofst_gb = 0;
    int comp_ofst_b = 0;

    if (_provider->get_isTuningFromSensorSelf()) {
      auto err = _provider->readData<IspGroupType_FW_OBC, DBType_FW_OBC>(
          &db_data_fw_obc, e_stage, sub_gid, ctrl);

      if (ctrl->base->hwhdr_info.i4fus_num == 3) {
        if (exp_mode == EExposure_NE) {
          instance_info.hwblock_obc_info.dyn_obc_en =
            db_data_fw_obc.FW_OBC_PN1_EN;
          comp_tune_bit = db_data_fw_obc.FW_OBC_PN1_COMP_BIT;
          comp_ofst_r = db_data_fw_obc.FW_OBC_PN1_COMP_R;
          comp_ofst_gr = db_data_fw_obc.FW_OBC_PN1_COMP_GR;
          comp_ofst_gb = db_data_fw_obc.FW_OBC_PN1_COMP_GB;
          comp_ofst_b = db_data_fw_obc.FW_OBC_PN1_COMP_B;
        } else if (exp_mode == EExposure_ME) {
          instance_info.hwblock_obc_info.dyn_obc_en =
            db_data_fw_obc.FW_OBC_PN2_EN;
          comp_tune_bit = db_data_fw_obc.FW_OBC_PN2_COMP_BIT;
          comp_ofst_r = db_data_fw_obc.FW_OBC_PN2_COMP_R;
          comp_ofst_gr = db_data_fw_obc.FW_OBC_PN2_COMP_GR;
          comp_ofst_gb = db_data_fw_obc.FW_OBC_PN2_COMP_GB;
          comp_ofst_b = db_data_fw_obc.FW_OBC_PN2_COMP_B;
        } else if (exp_mode == EExposure_SE) {
          instance_info.hwblock_obc_info.dyn_obc_en =
            db_data_fw_obc.FW_OBC_PN3_EN;
          comp_tune_bit = db_data_fw_obc.FW_OBC_PN3_COMP_BIT;
          comp_ofst_r = db_data_fw_obc.FW_OBC_PN3_COMP_R;
          comp_ofst_gr = db_data_fw_obc.FW_OBC_PN3_COMP_GR;
          comp_ofst_gb = db_data_fw_obc.FW_OBC_PN3_COMP_GB;
          comp_ofst_b = db_data_fw_obc.FW_OBC_PN3_COMP_B;
        }
      } else if (ctrl->base->hwhdr_info.i4fus_num == 2) {
        if (exp_mode == EExposure_NE) {
          instance_info.hwblock_obc_info.dyn_obc_en =
            db_data_fw_obc.FW_OBC_PN1_EN;
          comp_tune_bit = db_data_fw_obc.FW_OBC_PN1_COMP_BIT;
          comp_ofst_r = db_data_fw_obc.FW_OBC_PN1_COMP_R;
          comp_ofst_gr = db_data_fw_obc.FW_OBC_PN1_COMP_GR;
          comp_ofst_gb = db_data_fw_obc.FW_OBC_PN1_COMP_GB;
          comp_ofst_b = db_data_fw_obc.FW_OBC_PN1_COMP_B;
        } else if (exp_mode == EExposure_SE) {
          instance_info.hwblock_obc_info.dyn_obc_en =
            db_data_fw_obc.FW_OBC_PN2_EN;
          comp_tune_bit = db_data_fw_obc.FW_OBC_PN2_COMP_BIT;
          comp_ofst_r = db_data_fw_obc.FW_OBC_PN2_COMP_R;
          comp_ofst_gr = db_data_fw_obc.FW_OBC_PN2_COMP_GR;
          comp_ofst_gb = db_data_fw_obc.FW_OBC_PN2_COMP_GB;
          comp_ofst_b = db_data_fw_obc.FW_OBC_PN2_COMP_B;
        }
      } else {
        instance_info.hwblock_obc_info.dyn_obc_en =
            db_data_fw_obc.FW_OBC_PN1_EN;
        comp_tune_bit = db_data_fw_obc.FW_OBC_PN1_COMP_BIT;
        comp_ofst_r = db_data_fw_obc.FW_OBC_PN1_COMP_R;
        comp_ofst_gr = db_data_fw_obc.FW_OBC_PN1_COMP_GR;
        comp_ofst_gb = db_data_fw_obc.FW_OBC_PN1_COMP_GB;
        comp_ofst_b = db_data_fw_obc.FW_OBC_PN1_COMP_B;
      }
    } else {
      instance_info.hwblock_obc_info.dyn_obc_en = 0;
    }

    if (instance_info.hwblock_obc_info.dyn_obc_en) {
      DBType_FW_OBC_PN db_data_pn = {};

      auto err = _provider->readData<IspGroupType_FW_OBC, DBType_FW_OBC_PN>(
        &db_data_pn, e_stage, sub_gid, ctrl);

      int tune_bit_diff =
        instance_info.operator_info.operator_bit -
        db_data_pn.FW_OBC_PN1_CALIB_BIT;
      int tune_bit_diff_comp =
        instance_info.operator_info.operator_bit - comp_tune_bit;

      instance_info.hwblock_obc_info.fw_max_ofst_r =
        _bit_diff_transfer(tune_bit_diff,
          static_cast<int64_t>(db_data_pn.FW_OBC_PN1_MAX_OFFSET_R)) +
        _bit_diff_transfer_comp(tune_bit_diff_comp,
          static_cast<int64_t>(comp_ofst_r));
      instance_info.hwblock_obc_info.fw_max_ofst_gr =
        _bit_diff_transfer(tune_bit_diff,
          static_cast<int64_t>(db_data_pn.FW_OBC_PN1_MAX_OFFSET_GR)) +
        _bit_diff_transfer_comp(tune_bit_diff_comp,
          static_cast<int64_t>(comp_ofst_gr));
      instance_info.hwblock_obc_info.fw_max_ofst_gb =
        _bit_diff_transfer(tune_bit_diff,
          static_cast<int64_t>(db_data_pn.FW_OBC_PN1_MAX_OFFSET_GB)) +
        _bit_diff_transfer_comp(tune_bit_diff_comp,
          static_cast<int64_t>(comp_ofst_gb));
      instance_info.hwblock_obc_info.fw_max_ofst_b =
        _bit_diff_transfer(tune_bit_diff,
          static_cast<int64_t>(db_data_pn.FW_OBC_PN1_MAX_OFFSET_B)) +
        _bit_diff_transfer_comp(tune_bit_diff_comp,
          static_cast<int64_t>(comp_ofst_b));

      // fw algo would be modify db_data
      m_pDynObcMgr->fwAlgoCalculate_DynOBC(ctrl, &db_data_fw_obc, &db_data_pn,
                                           &db_data, group_idx);
    }

    ret = storeToLocal(tuning_buf, &db_data, ctrl);

    {
       if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
        int fake_tune_bit =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_p1.fake_tune_bit", 0);
        int fake_ofst_r =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_p1.fake_ofst_r", 0);
        int fake_ofst_gr =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_p1.fake_ofst_gr", 0);
        int fake_ofst_gb =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_p1.fake_ofst_gb", 0);
        int fake_ofst_b =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_p1.fake_ofst_b", 0);

        if (fake_tune_bit != 0) {
          db_data.OBC_TUNE_BIT = fake_tune_bit;
        }

        if (fake_ofst_r != 0) {
          db_data.OBC_OFST_TUNE_R = fake_ofst_r;
          HAL_LLE1("VHDR debug mode: obc ofst r [%d] ", fake_ofst_r);
        }

        if (fake_ofst_gr != 0) {
          db_data.OBC_OFST_TUNE_GR = fake_ofst_gr;
          HAL_LLE1("VHDR debug mode: obc ofst gr [%d] ", fake_ofst_gr);
        }

        if (fake_ofst_gb != 0) {
          db_data.OBC_OFST_TUNE_GB = fake_ofst_gb;
          HAL_LLE1("VHDR debug mode: obc ofst gb [%d] ", fake_ofst_gb);
        }

        if (fake_ofst_b != 0) {
          db_data.OBC_OFST_TUNE_B = fake_ofst_b;
          HAL_LLE1("VHDR debug mode: obc ofst b [%d] ", fake_ofst_b);
        }
      } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
        int fake_tune_bit =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_p2.fake_tune_bit", 0);
        int fake_ofst_r =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_p2.fake_ofst_r", 0);
        int fake_ofst_gr =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_p2.fake_ofst_gr", 0);
        int fake_ofst_gb =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_p2.fake_ofst_gb", 0);
        int fake_ofst_b =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_p2.fake_ofst_b", 0);

        if (fake_tune_bit != 0) {
          db_data.OBC_TUNE_BIT = fake_tune_bit;
        }

        if (fake_ofst_r != 0) {
          db_data.OBC_OFST_TUNE_R = fake_ofst_r;
          HAL_LLE1("VHDR debug mode: obc ofst r [%d] ", fake_ofst_r);
        }

        if (fake_ofst_gr != 0) {
          db_data.OBC_OFST_TUNE_GR = fake_ofst_gr;
          HAL_LLE1("VHDR debug mode: obc ofst gr [%d] ", fake_ofst_gr);
        }

        if (fake_ofst_gb != 0) {
          db_data.OBC_OFST_TUNE_GB = fake_ofst_gb;
          HAL_LLE1("VHDR debug mode: obc ofst gb [%d] ", fake_ofst_gb);
        }

        if (fake_ofst_b != 0) {
          db_data.OBC_OFST_TUNE_B = fake_ofst_b;
          HAL_LLE1("VHDR debug mode: obc ofst b [%d] ", fake_ofst_b);
        }
      }

      // tuning interface
      int tune_bit_diff =
        instance_info.operator_info.operator_bit - db_data.OBC_TUNE_BIT;

      instance_info.hwblock_obc_info.sw_gray_sync = db_data.OBC_SW_GRAY_SYNC;
      instance_info.hwblock_obc_info.OBC_OFST_OP_R =
        _bit_diff_transfer(tune_bit_diff,
                           static_cast<int64_t>(db_data.OBC_OFST_TUNE_R));
      instance_info.hwblock_obc_info.OBC_OFST_OP_GR =
        _bit_diff_transfer(tune_bit_diff,
                           static_cast<int64_t>(db_data.OBC_OFST_TUNE_GR));
      instance_info.hwblock_obc_info.OBC_OFST_OP_GB =
        _bit_diff_transfer(tune_bit_diff,
                           static_cast<int64_t>(db_data.OBC_OFST_TUNE_GB));
      instance_info.hwblock_obc_info.OBC_OFST_OP_B =
        _bit_diff_transfer(tune_bit_diff,
                           static_cast<int64_t>(db_data.OBC_OFST_TUNE_B));

      instance_info.hwblock_obc_info.OBC_OFST_OP_R =
        std::clamp(instance_info.hwblock_obc_info.OBC_OFST_OP_R,
                   static_cast<int64_t>(-2097151000),
                   static_cast<int64_t>(0));
      instance_info.hwblock_obc_info.OBC_OFST_OP_GR =
        std::clamp(instance_info.hwblock_obc_info.OBC_OFST_OP_GR,
                   static_cast<int64_t>(-2097151000),
                   static_cast<int64_t>(0));
      instance_info.hwblock_obc_info.OBC_OFST_OP_GB =
        std::clamp(instance_info.hwblock_obc_info.OBC_OFST_OP_GB,
                   static_cast<int64_t>(-2097151000),
                   static_cast<int64_t>(0));
      instance_info.hwblock_obc_info.OBC_OFST_OP_B =
        std::clamp(instance_info.hwblock_obc_info.OBC_OFST_OP_B,
                   static_cast<int64_t>(-2097151000),
                   static_cast<int64_t>(0));

      p_regs->OBC_OFFSET_R.bits.OBC_OFST_R =
        instance_info.hwblock_obc_info.OBC_OFST_OP_R / 1000;
      p_regs->OBC_OFFSET_GR.bits.OBC_OFST_GR =
        instance_info.hwblock_obc_info.OBC_OFST_OP_GR / 1000;
      p_regs->OBC_OFFSET_GB.bits.OBC_OFST_GB =
        instance_info.hwblock_obc_info.OBC_OFST_OP_GB / 1000;
      p_regs->OBC_OFFSET_B.bits.OBC_OFST_B =
        instance_info.hwblock_obc_info.OBC_OFST_OP_B / 1000;

      p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_R = 10;
      p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_B = 10;
      p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GR = 10;
      p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GB = 10;

      p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_R =
        (abs(instance_info.hwblock_obc_info.OBC_OFST_OP_R % 1000)
            * 1024 + 500) / 1000;
      p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_B =
        (abs(instance_info.hwblock_obc_info.OBC_OFST_OP_B % 1000)
            * 1024 + 500) / 1000;
      p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GR =
        (abs(instance_info.hwblock_obc_info.OBC_OFST_OP_GR % 1000)
            * 1024 + 500) / 1000;
      p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GB =
        (abs(instance_info.hwblock_obc_info.OBC_OFST_OP_GB % 1000)
            * 1024 + 500) / 1000;
    }

    setExif(db_data, ctrl);

    // offset check
    int obc_check =
      mtk::isphal::GET_PROP("vendor.debug.isp.obc_check.enable", 0);

    if (obc_check || m_auto_test_en) {
      int threshold =
        _bit_diff_transfer(bit_diff,
                           (-1) * ctrl->base->sensor_info.ob_pedestal);

      auto ofstInThreshold = [](int threshold, unsigned int val) -> bool {
        struct TEMP {
          int offset: 22;
        };
        TEMP temp = {};
        temp.offset = val;
        float diff = static_cast<float>(threshold - temp.offset) / threshold;
        if (abs(diff) < 0.1) {
          return true;
        } else {
          return false;
        }
      };

      if (!ofstInThreshold(threshold,
                           p_regs->OBC_OFFSET_R.bits.OBC_OFST_R)) {
        HAL_LLE1("offset r (%d) is out of threshold(%d)",
                 p_regs->OBC_OFFSET_R.bits.OBC_OFST_R, threshold);
        CAT_LOGD("[CAT][OBC_THRESHOLD] OBC_OFST_R_CHECK_FAIL:1");
        p_regs->OBC_OFFSET_R.bits.OBC_OFST_R = threshold;
      }

      if (!ofstInThreshold(threshold,
                           p_regs->OBC_OFFSET_GR.bits.OBC_OFST_GR)) {
        HAL_LLE1("offset gr (%d) is out of threshold(%d)",
                 p_regs->OBC_OFFSET_GR.bits.OBC_OFST_GR, threshold);
        CAT_LOGD("[CAT][OBC_THRESHOLD] OBC_OFST_GR_CHECK_FAIL:1");
        p_regs->OBC_OFFSET_GR.bits.OBC_OFST_GR = threshold;
      }

      if (!ofstInThreshold(threshold,
                           p_regs->OBC_OFFSET_GB.bits.OBC_OFST_GB)) {
        HAL_LLE1("offset gb (%d) is out of threshold(%d)",
                 p_regs->OBC_OFFSET_GB.bits.OBC_OFST_GB, threshold);
        CAT_LOGD("[CAT][OBC_THRESHOLD] OBC_OFST_GB_CHECK_FAIL:1");
        p_regs->OBC_OFFSET_GB.bits.OBC_OFST_GB = threshold;
      }

      if (!ofstInThreshold(threshold,
                           p_regs->OBC_OFFSET_B.bits.OBC_OFST_B)) {
        HAL_LLE1("offset b (%d) is out of threshold(%d)",
                 p_regs->OBC_OFFSET_B.bits.OBC_OFST_B, threshold);
        CAT_LOGD("[CAT][OBC_THRESHOLD] OBC_OFST_B_CHECK_FAIL:1");
        p_regs->OBC_OFFSET_B.bits.OBC_OFST_B = threshold;
      }
    }

    // OBC gain
    p_regs->OBC_OBG_RB.bits.OBC_GAIN_R = 512;
    p_regs->OBC_OBG_RB.bits.OBC_GAIN_B = 512;
    p_regs->OBC_OBG_G.bits.OBC_GAIN_GR = 512;
    p_regs->OBC_OBG_G.bits.OBC_GAIN_GB = 512;

    writeCtrl(tuning_buf, ctrl, nullptr);
  }

  return ret;
}

template <class T>
int HwBlockOBC<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int /*sub_module_idx*/) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType*>(db_data);
  SET_REG_FROM_DB_PTR(OBC_DBS, _db_data, OBC_DBS_RATIO);
  SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_POSTTUNE_EN);
  SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_LUMA_MODE);
  SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_GRAY_MODE);
  SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_BLD_MXRT);
  SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_1, _db_data, OBC_BLD_LOW);
  SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_1, _db_data, OBC_BLD_SLP);

  return 0;
}

template <class T>
int HwBlockOBC<T>::apply(TuningBuffer* tuning_buf,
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
    // turn off DBS for debug
    if (!!mtk::isphal::GET_PROP(v1_0::PROP_ISP_BLOCK_DISABLE_OBC_DBS, 0)) {
      p_regs->OBC_DBS.bits.OBC_DBS_RATIO = 0;
      p_regs->OBC_GRAY_BLD_0.bits.OBC_POSTTUNE_EN = 0;
    }
    // RPG
    const int rpg_r = ctrl->base->awb_info.rpg.i4R;
    const int rpg_g = ctrl->base->awb_info.rpg.i4G;
    const int rpg_b = ctrl->base->awb_info.rpg.i4B;
    // WB
    p_regs->OBC_WBG_RB.bits.OBC_PGN_R = rpg_r;
    p_regs->OBC_WBG_RB.bits.OBC_PGN_B = rpg_b;
    p_regs->OBC_WBG_G.bits.OBC_PGN_G = rpg_g;

    // WB inverse gain
    auto inverseGain = [](int val) -> int {
      if (val == 0)
        return 0;
      return (((1 << 19) / val) + 1) >> 1;
    };
    p_regs->OBC_WBIG_RB.bits.OBC_IVGN_R = inverseGain(rpg_r);
    p_regs->OBC_WBIG_RB.bits.OBC_IVGN_B = inverseGain(rpg_b);
    p_regs->OBC_WBIG_G.bits.OBC_IVGN_G = inverseGain(rpg_g);

    // decide sub group ID
    constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

    // for ctrl obc array idx
    constexpr size_t group_idx =
        GroupType::subGroupId2CtrlIdx(getSubGroupId());
    static_assert(group_idx != SIZE_MAX, "undefined sub group ID");

    IspBlockControl::VHDR_SETTING& instance_info =
        ctrl->vhdr_instance_info[group_idx];
    int32_t& bit_diff = instance_info.hwblock_obc_info.bit_diff;

    // decide stage
    constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
        isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                            : NSIspTuning::IDXCACHE_STAGE_P2;

    // set ACT WIN X/Y from ae info (only camsys)
    if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
      p_regs->OBC_ACT_WIN_X.bits.OBC_ACT_WIN_X_START =
          ctrl->base->ae_info.isp_data.u4ActWinXStart;
      p_regs->OBC_ACT_WIN_X.bits.OBC_ACT_WIN_X_END =
          ctrl->base->ae_info.isp_data.u4ActWinXEnd;
      p_regs->OBC_ACT_WIN_Y.bits.OBC_ACT_WIN_Y_START =
          ctrl->base->ae_info.isp_data.u4ActWinYStart;
      p_regs->OBC_ACT_WIN_Y.bits.OBC_ACT_WIN_Y_END =
          ctrl->base->ae_info.isp_data.u4ActWinYEnd;
    }

    p_regs->OBC_GRAY_BLD_0.bits.OBC_BLD_MODE = 1;

    if (instance_info.is_valid &&
        instance_info.operator_info.exp_mode != EExposure_OFF) {
      if (bit_diff >= 2) {
        p_regs->OBC_GRAY_BLD_0.bits.OBC_NORM_BIT = 10 + bit_diff;
      } else {
        p_regs->OBC_GRAY_BLD_0.bits.OBC_NORM_BIT = 12;
        HAL_LLE1("unexpected bit diff gid(%d) gid2Ctrl(%lu) "
                 "bit_o(%d) bit_s(%d)",
          sub_gid, group_idx,
          instance_info.operator_info.operator_bit,
          ctrl->base->sensor_info.sensor_raw_bit);
      }
    } else {
      p_regs->OBC_GRAY_BLD_0.bits.OBC_NORM_BIT = 12;
      HAL_LLE1("vhdr info is invalid. gid(%d) gid2Ctrl(%lu)",
               sub_gid, group_idx);
    }
  }

  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.obc_apply_log", 0);
  if (logEnable) {
    HAL_LLD1(
        "OBC_debug group id (%d), is_enable(%d) "
        "OBC_DBS(0x%08x), OBC_GRAY_BLD_0(0x%08x), OBC_GRAY_BLD_1(0x%08x) "
        "OBC_WBG_RB(0x%08x), OBC_WBG_G(0x%08x), OBC_WBIG_RB(0x%08x) "
        "OBC_WBIG_G(0x%08x), OBC_OBG_RB(0x%08x), OBC_OBG_G(0x%08x) "
        "OBC_OFFSET_R(0x%08x), OBC_OFFSET_GR(0x%08x), OBC_OFFSET_GB(0x%08x) "
        "OBC_OFFSET_B(0x%08x), OBC_FRAC_OFST_RB(0x%08x), "
        "OBC_FRAC_OFST_G(0x%08x), OBC_ACT_WIN_X(0x%08x), OBC_ACT_WIN_Y(0x%08x)",
        getSubGroupId(), is_enable,
        p_regs->OBC_DBS.val, p_regs->OBC_GRAY_BLD_0.val,
        p_regs->OBC_GRAY_BLD_1.val, p_regs->OBC_WBG_RB.val,
        p_regs->OBC_WBG_G.val, p_regs->OBC_WBIG_RB.val, p_regs->OBC_WBIG_G.val,
        p_regs->OBC_OBG_RB.val, p_regs->OBC_OBG_G.val, p_regs->OBC_OFFSET_R.val,
        p_regs->OBC_OFFSET_GR.val, p_regs->OBC_OFFSET_GB.val,
        p_regs->OBC_OFFSET_B.val, p_regs->OBC_FRAC_OFST_RB.val,
        p_regs->OBC_FRAC_OFST_G.val, p_regs->OBC_ACT_WIN_X.val,
        p_regs->OBC_ACT_WIN_Y.val);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

template <class T>
void HwBlockOBC<T>::setIspIdx(NSIspExifDebug::IspDebugTag* rTags,
                              int index, int value) {
  if (index >= 0 && index < NSIspExifDebug::TagID_Total_Num)
    rTags[index].u4Val = value;
}

template <class T>
void HwBlockOBC<T>::setExif(const DBType& db_data,
                            v1_0::IspBlockControl* ctrl) {
  NSIspExifDebug::IspDebugTag* rTags = ctrl->base->RgbwModeInfo.fgWpath?
    reinterpret_cast<NSIspExifDebug::IspDebugTag*>(ctrl->pIspSwTagsWpath) :
    reinterpret_cast<NSIspExifDebug::IspDebugTag*>(ctrl->pIspSwTags);

  if (rTags == NULL) {
    return;
  }

#define SET_INSTANCE_EXIF(instance)                                 \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OFST_TUNE_R_##instance,   \
            db_data.OBC_OFST_TUNE_R);                               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OFST_TUNE_GR_##instance,  \
            db_data.OBC_OFST_TUNE_GR);                              \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OFST_TUNE_GB_##instance,  \
            db_data.OBC_OFST_TUNE_GB);                              \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OFST_TUNE_B_##instance,   \
            db_data.OBC_OFST_TUNE_B);                               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_TUNE_BIT_##instance,      \
            db_data.OBC_TUNE_BIT);                                  \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OFST_OP_R_##instance,     \
            static_cast<int>(                                       \
              instance_info.hwblock_obc_info.OBC_OFST_OP_R));       \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OFST_OP_GR_##instance,    \
            static_cast<int>(                                       \
              instance_info.hwblock_obc_info.OBC_OFST_OP_GR));      \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OFST_OP_GB_##instance,    \
            static_cast<int>(                                       \
              instance_info.hwblock_obc_info.OBC_OFST_OP_GB));      \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OFST_OP_B_##instance,     \
            static_cast<int>(                                       \
              instance_info.hwblock_obc_info.OBC_OFST_OP_B));       \

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;
  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  constexpr size_t group_idx = GroupType::subGroupId2CtrlIdx(sub_gid);

  IspBlockControl::VHDR_SETTING& instance_info =
      ctrl->vhdr_instance_info[group_idx];

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      SET_INSTANCE_EXIF(R1);
    } else if (sub_gid == GroupType::SubGroupId_R2) {
      SET_INSTANCE_EXIF(R2);
    }  else if (sub_gid == GroupType::SubGroupId_R3) {
      SET_INSTANCE_EXIF(R3);
    }
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      SET_INSTANCE_EXIF(T1);
    }
  }
}

// realize implementations
#if EN_OBC_R1
template class HwBlockOBC<cam_obc_r1>;
#endif
#if EN_OBC_R2
template class HwBlockOBC<cam_obc_r2>;
#endif
#if EN_OBC_R3
template class HwBlockOBC<cam_obc_r3>;
#endif
#if EN_OBC_R1W
template class HwBlockOBC<cam_obc_r1w>;
#endif
#if EN_OBC_R2W
template class HwBlockOBC<cam_obc_r2w>;
#endif
#if EN_OBC_R3W
template class HwBlockOBC<cam_obc_r3w>;
#endif
#if EN_OBC_T1
template class HwBlockOBC<img_obc_t1>;
#endif
}  // namespace v1_0
}  // namespace isphal
};  // namespace mtk
