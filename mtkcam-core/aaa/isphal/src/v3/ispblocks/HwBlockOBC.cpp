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
#include <ispblocks/HwBlockOBC.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

#define LOG_TAG "HwBlockOBC"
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
    : BaseClass(config, getSubGroupId()), m_sw_gray_sync(0) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_OBC);
  m_auto_test_en = mtk::isphal::FORCE_GET_PROP("vendor.autotesttool.enable", 0);
}

template <class T>
int HwBlockOBC<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();
  uint32_t myNameIdx = BaseClass::getBlockNameIdx();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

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

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_OBC_GRAY;

      CAM_TOP_CONTROL_LOG("OBC_R1", "adb(%d) profile(%d)", !is_enable_dbg,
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

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_OBC_OFST_R2;

      CAM_TOP_CONTROL_LOG("OBC_R2", "adb(%d) profile(%d) 2/3-exp(%d)",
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

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_OBC_OFST_R3;

      CAM_TOP_CONTROL_LOG("OBC_R3", "adb(%d) profile(%d) 3-exp(%d)",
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

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_OBC_GRAY;

      IMG_TOP_CONTROL_LOG("OBC_T1", "adb(%d) profile(%d) format(%d)",
                          !is_enable_dbg, is_enable_profile,
                          !is_disable_format);

      HAL_LLD2_IF(debug_flag,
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
                              void* param_ptr) {
  if (BaseClass::isEnable(ctrl)) {
      // no need to write param_ptr
      RegType* p_regs = BaseClass::getRegisters(tuning_buf);

      constexpr size_t group_idx =
        GroupType::subGroupId2CtrlIdx(getSubGroupId());
      static_assert(group_idx != SIZE_MAX, "undefined sub group ID");

      IspBlockControl::VHDR_SETTING& instance_info =
        ctrl->vhdr_instance_info[group_idx];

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

      if (m_bit_diff > 2) {
        instance_info.hwblock_obc_info.ofst.avg_with_bit =
            (instance_info.hwblock_obc_info.ofst.r +
             instance_info.hwblock_obc_info.ofst.b +
             instance_info.hwblock_obc_info.ofst.gr +
             instance_info.hwblock_obc_info.ofst.gb - 2 * (1 << m_bit_diff)) /
            (4 * (1 << m_bit_diff - 2));
      } else {
        instance_info.hwblock_obc_info.ofst.avg_with_bit =
          instance_info.hwblock_obc_info.ofst.avg;
      }

      if (m_dyn_obc_en) {
        float max_obc_ofst = 0;
        if (max_obc_ofst > m_fw_max_ofst_r) {
          max_obc_ofst = m_fw_max_ofst_r;
        }
        if (max_obc_ofst > m_fw_max_ofst_gr) {
          max_obc_ofst = m_fw_max_ofst_gr;
        }
        if (max_obc_ofst > m_fw_max_ofst_gb) {
          max_obc_ofst = m_fw_max_ofst_gb;
        }
        if (max_obc_ofst > m_fw_max_ofst_b) {
          max_obc_ofst = m_fw_max_ofst_b;
        }

        instance_info.hwblock_obc_info.ofst.max_ofst =
          max_obc_ofst * (1 << m_bit_diff);
      } else {
        auto calOfst = [](int ofst, unsigned int ofst_fra,
                          unsigned int ofst_sh) -> float {
          return static_cast<float>(ofst) -
                 (static_cast<float>(ofst_fra) / (1 << ofst_sh));
        };

        float obc_ofst_r =
          calOfst(instance_info.hwblock_obc_info.ofst.r,
                  p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_R,
                  p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_R);
        float obc_ofst_gr =
          calOfst(instance_info.hwblock_obc_info.ofst.gr,
                  p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GR,
                  p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GR);
        float obc_ofst_gb =
          calOfst(instance_info.hwblock_obc_info.ofst.gb,
                  p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GB,
                  p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GB);
        float obc_ofst_b =
          calOfst(instance_info.hwblock_obc_info.ofst.b,
                  p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_B,
                  p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_B);

        float max_obc_ofst = 0;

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
        instance_info.hwblock_obc_info.ofst.max_ofst = max_obc_ofst;
      }

      // register, no sync effect
      instance_info.hwblock_obc_info.OBC_BLD_MXRT =
          p_regs->OBC_GRAY_BLD_0.bits.OBC_BLD_MXRT;
      instance_info.hwblock_obc_info.OBC_BLD_LOW =
          p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_LOW;
      instance_info.hwblock_obc_info.OBC_BLD_SLP =
          p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_SLP;

      // update to caminfo for user without hw knowledge (not in sendbox)
      ctrl->base->obc_ofst[0] =
        ctrl->vhdr_instance_info[0].hwblock_obc_info.ofst.r;
      ctrl->base->obc_ofst[1] =
        ctrl->vhdr_instance_info[0].hwblock_obc_info.ofst.gr;
      ctrl->base->obc_ofst[2] =
        ctrl->vhdr_instance_info[0].hwblock_obc_info.ofst.gb;
      ctrl->base->obc_ofst[3] =
        ctrl->vhdr_instance_info[0].hwblock_obc_info.ofst.b;

      instance_info.hwblock_obc_info.sw_gray_sync = m_sw_gray_sync;
  }
  return true;
}

template <class T>
int HwBlockOBC<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  const auto ver = provider->getVersion();
  if (v1::ITuningDataProvider::V0 != ver) {
    HAL_LLE1("TuningDataProvider version is unexpected (v1.%d)", ver);
    return -ENOTSUP;
  }
  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  int ret_gray, ret_ofst;
  ret_gray = ret_ofst = -1;

  // get Nvram OBC
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    constexpr size_t group_idx =
        GroupType::subGroupId2CtrlIdx(getSubGroupId());

    // OBC_GRAY
    {
      DBType db_data = {};
      auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                        sub_gid, ctrl);

      ret_gray =
          storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleCntOBC_GRAY);
    }
    // OBC_OFST
    {
      DBType_OFST db_data = {};
      DBType_PN_R db_data_pn_r = {};
      DBType_PN_GR db_data_pn_gr = {};
      DBType_PN_GB db_data_pn_gb = {};
      DBType_PN_B db_data_pn_b = {};

      auto err = _provider->readData<GroupType_OFST, DBType_OFST>(
          &db_data, e_stage, sub_gid, ctrl);

      if (_provider->get_isTuningFromSensorSelf()) {
        err = _provider->readData<IspGroupType_FW_OBC_PN, DBType_PN_R>(
            &db_data_pn_r, e_stage, sub_gid, ctrl);
        err = _provider->readData<IspGroupType_FW_OBC_PN, DBType_PN_GR>(
            &db_data_pn_gr, e_stage, sub_gid, ctrl);
        err = _provider->readData<IspGroupType_FW_OBC_PN, DBType_PN_GB>(
            &db_data_pn_gb, e_stage, sub_gid, ctrl);
        err = _provider->readData<IspGroupType_FW_OBC_PN, DBType_PN_B>(
            &db_data_pn_b, e_stage, sub_gid, ctrl);

        HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "DynamicOBC enable(%d)",
                    db_data_pn_r.FW_OBC_PN1_EN);
        m_dyn_obc_en = db_data_pn_r.FW_OBC_PN1_EN;
        m_fw_max_ofst_r = db_data_pn_r.FW_OBC_PN1_MAX_OFFSET_R;
        m_fw_max_ofst_gr = db_data_pn_gr.FW_OBC_PN1_MAX_OFFSET_GR;
        m_fw_max_ofst_gb = db_data_pn_gb.FW_OBC_PN1_MAX_OFFSET_GB;
        m_fw_max_ofst_b = db_data_pn_b.FW_OBC_PN1_MAX_OFFSET_B;
        setExif(db_data_pn_r, db_data_pn_gr, db_data_pn_gb, db_data_pn_b, ctrl);
      } else {
        m_dyn_obc_en = 0;
      }

      m_bit_diff =
        ctrl->vhdr_instance_info[group_idx].operator_info.operator_bit -
        ctrl->base->sensor_raw_bit;

      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                  "bit diff (%d)", m_bit_diff);

      if (m_dyn_obc_en) {
        {
          CAM_TRACE_NAME("fwAlgocalculateDynOBC");
          ret_ofst = fwAlgoCalculate_dynamicOBCOfst(tuning_buf, db_data_pn_r,
                      db_data_pn_gr, db_data_pn_gb, db_data_pn_b, ctrl);
        }
      } else {
        ret_ofst =
            storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleCntOBC_OFST);
      }

      // offset check
      int obc_check =
        mtk::isphal::GET_PROP("vendor.debug.isp.obc_check.enable", 0);

      if (obc_check || m_auto_test_en) {
        int threshold = (-1) * ctrl->base->ob_pedestal * (1 << m_bit_diff);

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
    }
    writeCtrl(tuning_buf, ctrl, nullptr);
  }

  if (ret_gray != -1 && ret_ofst != -1) {
    return 0;
  } else {
    return -1;
  }
}

template <class T>
int HwBlockOBC<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int sub_module_idx) {
  if (db_data == NULL)
    return -1;

  if (sub_module_idx == kSubModuleCntOBC_GRAY) {
    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    const DBType* _db_data = static_cast<const DBType*>(db_data);

    SET_REG_FROM_DB_PTR(OBC_DBS, _db_data, OBC_DBS_RATIO);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_POSTTUNE_EN);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_LUMA_MODE);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_GRAY_MODE);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_BLD_MODE);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_BLD_MXRT);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_1, _db_data, OBC_BLD_LOW);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_1, _db_data, OBC_BLD_SLP);
    m_sw_gray_sync = _db_data->OBC_SW_GRAY_SYNC;
  } else if (sub_module_idx == kSubModuleCntOBC_OFST) {
    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    const DBType_OFST* _db_data = static_cast<const DBType_OFST*>(db_data);

    SET_REG_FROM_DB_PTR(OBC_OFFSET_R, _db_data, OBC_OFST_R);
    SET_REG_FROM_DB_PTR(OBC_OFFSET_GR, _db_data, OBC_OFST_GR);
    SET_REG_FROM_DB_PTR(OBC_OFFSET_GB, _db_data, OBC_OFST_GB);
    SET_REG_FROM_DB_PTR(OBC_OFFSET_B, _db_data, OBC_OFST_B);
    SET_REG_FROM_DB_PTR(OBC_FRAC_OFST_RB, _db_data, OBC_OFST_SH_R);
    SET_REG_FROM_DB_PTR(OBC_FRAC_OFST_RB, _db_data, OBC_OFST_FRA_R);
    SET_REG_FROM_DB_PTR(OBC_FRAC_OFST_RB, _db_data, OBC_OFST_SH_B);
    SET_REG_FROM_DB_PTR(OBC_FRAC_OFST_RB, _db_data, OBC_OFST_FRA_B);
    SET_REG_FROM_DB_PTR(OBC_FRAC_OFST_G, _db_data, OBC_OFST_SH_GR);
    SET_REG_FROM_DB_PTR(OBC_FRAC_OFST_G, _db_data, OBC_OFST_FRA_GR);
    SET_REG_FROM_DB_PTR(OBC_FRAC_OFST_G, _db_data, OBC_OFST_SH_GB);
    SET_REG_FROM_DB_PTR(OBC_FRAC_OFST_G, _db_data, OBC_OFST_FRA_GB);
  }

  return 0;
}

template <class T>
int HwBlockOBC<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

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


    // OBC gain
    p_regs->OBC_OBG_RB.bits.OBC_GAIN_R = 512;
    p_regs->OBC_OBG_RB.bits.OBC_GAIN_B = 512;
    p_regs->OBC_OBG_G.bits.OBC_GAIN_GR = 512;
    p_regs->OBC_OBG_G.bits.OBC_GAIN_GB = 512;

    p_regs->OBC_GRAY_BLD_0.bits.OBC_BLD_MODE = 1;

    if (ctrl->vhdr_instance_info[group_idx].is_valid &&
        ctrl->vhdr_instance_info[group_idx].operator_info.exp_mode
          != EExposure_OFF) {
      if (m_bit_diff >= 2) {
        p_regs->OBC_GRAY_BLD_0.bits.OBC_NORM_BIT = 10 + m_bit_diff;
      } else {
        p_regs->OBC_GRAY_BLD_0.bits.OBC_NORM_BIT = 12;
        HAL_LLE1("unexpected bit diff gid(%d) gid2Ctrl(%d) bit_o(%d) bit_s(%d)",
          sub_gid, group_idx,
          ctrl->vhdr_instance_info[group_idx].operator_info.operator_bit,
          ctrl->base->sensor_raw_bit);
      }
    } else {
      p_regs->OBC_GRAY_BLD_0.bits.OBC_NORM_BIT = 12;
      HAL_LLE1("vhdr info is invalid. gid(%d) gid2Ctrl(%d)",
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
        p_regs->OBC_DBS, p_regs->OBC_GRAY_BLD_0, p_regs->OBC_GRAY_BLD_1,
        p_regs->OBC_WBG_RB, p_regs->OBC_WBG_G, p_regs->OBC_WBIG_RB,
        p_regs->OBC_WBIG_G, p_regs->OBC_OBG_RB, p_regs->OBC_OBG_G,
        p_regs->OBC_OFFSET_R, p_regs->OBC_OFFSET_GR, p_regs->OBC_OFFSET_GB,
        p_regs->OBC_OFFSET_B, p_regs->OBC_FRAC_OFST_RB, p_regs->OBC_FRAC_OFST_G,
        p_regs->OBC_ACT_WIN_X, p_regs->OBC_ACT_WIN_Y);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

template <class T>
int HwBlockOBC<T>::fwAlgoCalculate_dynamicOBCOfst(TuningBuffer* tuning_buf,
                                  const DBType_PN_R& db_data_R,
                                  const DBType_PN_GR& db_data_GR,
                                  const DBType_PN_GB& db_data_GB,
                                  const DBType_PN_B& db_data_B,
                                  const v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  constexpr size_t group_idx = GroupType::subGroupId2CtrlIdx(getSubGroupId());
  ae_isp_info_t& rAEInfo = ctrl->base->ae_info;

#define CALCULATE_POLY34(shutter_time, sensor_gain, bit_o, bit_s, domain)   \
  float x =                                                                 \
    std::clamp(static_cast<float>(shutter_time) /                           \
               (db_data_##domain.FW_OBC_PN1_MAX_SHUTTER_##domain * 1000),   \
               0.0f, 1.0f);                                                 \
  float y =                                                                 \
    std::clamp(static_cast<float>(sensor_gain) /                            \
               db_data_##domain.FW_OBC_PN1_MAX_GAIN_##domain,               \
               0.0f, 1.0f);                                                 \
  float x_0 = 1, x_1 = x, x_2 = x_1 * x, x_3 = x_2 * x;                     \
  float y_0 = 1, y_1 = y, y_2 = y_1 * y, y_3 = y_2 * y, y_4 = y_3 * y;      \
                                                                            \
  float offset =                                                            \
    (db_data_##domain.FW_OBC_PN1_##domain##_00 * x_0 * y_0 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_10 * x_1 * y_0 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_20 * x_2 * y_0 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_30 * x_3 * y_0 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_01 * x_0 * y_1 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_11 * x_1 * y_1 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_21 * x_2 * y_1 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_31 * x_3 * y_1 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_02 * x_0 * y_2 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_12 * x_1 * y_2 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_22 * x_2 * y_2 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_32 * x_3 * y_2 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_03 * x_0 * y_3 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_13 * x_1 * y_3 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_23 * x_2 * y_3 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_33 * x_3 * y_3 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_04 * x_0 * y_4 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_14 * x_1 * y_4 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_24 * x_2 * y_4 +                \
     db_data_##domain.FW_OBC_PN1_##domain##_34 * x_3 * y_4) *               \
     (1 << (bit_o - bit_s));                                                \
                                                                            \
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,                            \
              "OBC_" #domain " offset(%f)", offset);

  int shutter_time, sensor_gain, bit_o, bit_s;

  if (ctrl->vhdr_instance_info[group_idx].is_valid) {
    if (ctrl->vhdr_instance_info[group_idx].operator_info.exp_mode ==
        EExposure_NE) {
      shutter_time = rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].exposure_ns;
      sensor_gain = rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].afe_gain;
    } else if (ctrl->vhdr_instance_info[group_idx].operator_info.exp_mode ==
               EExposure_ME) {
      shutter_time = rAEInfo.exp_table.table[AE_EXP_MODE_ME_T].exposure_ns;
      sensor_gain = rAEInfo.exp_table.table[AE_EXP_MODE_ME_T].afe_gain;
    } else if (ctrl->vhdr_instance_info[group_idx].operator_info.exp_mode ==
               EExposure_SE) {
      shutter_time = rAEInfo.exp_table.table[AE_EXP_MODE_SE_T].exposure_ns;
      sensor_gain = rAEInfo.exp_table.table[AE_EXP_MODE_SE_T].afe_gain;
    }
    bit_o = ctrl->vhdr_instance_info[group_idx].operator_info.operator_bit;
    bit_s = ctrl->base->sensor_raw_bit;
  } else {
    shutter_time = rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].exposure_ns;
    sensor_gain = rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].afe_gain;
    bit_o = 12;
    bit_s = 10;

    HAL_LLE1("vhdr info is invalid. gid(%d) gid2Ctrl(%d)",
             getSubGroupId(), group_idx);
  }

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
              "shutter_time(%d) sensor_gain(%d) bit_o(%d) bit_s(%d)",
              shutter_time, sensor_gain, bit_o, bit_s);

  // R
  {
    CALCULATE_POLY34(shutter_time, sensor_gain, bit_o, bit_s, R);

    p_regs->OBC_OFFSET_R.bits.OBC_OFST_R = static_cast<int>(ceil(offset));
    p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_R = 10;
    p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_R =
      round(((-offset) + ceil(offset)) * 1024);
  }

  // GR
  {
    CALCULATE_POLY34(shutter_time, sensor_gain, bit_o, bit_s, GR);

    p_regs->OBC_OFFSET_GR.bits.OBC_OFST_GR = static_cast<int>(ceil(offset));
    p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GR = 10;
    p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GR =
      round(((-offset) + ceil(offset)) * 1024);
  }

  // GB
  {
    CALCULATE_POLY34(shutter_time, sensor_gain, bit_o, bit_s, GB);

    p_regs->OBC_OFFSET_GB.bits.OBC_OFST_GB = static_cast<int>(ceil(offset));
    p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GB = 10;
    p_regs->OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GB =
      round(((-offset) + ceil(offset)) * 1024);
  }

  // B
  {
    CALCULATE_POLY34(shutter_time, sensor_gain, bit_o, bit_s, B);

    p_regs->OBC_OFFSET_B.bits.OBC_OFST_B = static_cast<int>(ceil(offset));
    p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_B = 10;
    p_regs->OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_B =
      round(((-offset) + ceil(offset)) * 1024);
  }

  return 0;
}

template <class T>
void HwBlockOBC<T>::setIspIdx(NSIspExifDebug::IspDebugTag* rTags,
                              int index, int value) {
  if (index >= 0 && index < NSIspExifDebug::TagID_Total_Num)
    rTags[index].u4Val = value;
}

template <class T>
void HwBlockOBC<T>::setExif(const DBType_PN_R& db_data_R,
                           const DBType_PN_GR& db_data_GR,
                           const DBType_PN_GB& db_data_GB,
                           const DBType_PN_B& db_data_B,
                           v1_0::IspBlockControl* ctrl) {
  NSIspExifDebug::IspDebugTag* rTags = ctrl->base->RgbwModeInfo.fgWpath?
    reinterpret_cast<NSIspExifDebug::IspDebugTag*>(ctrl->pIspSwTagsWpath) :
    reinterpret_cast<NSIspExifDebug::IspDebugTag*>(ctrl->pIspSwTags);

  if (rTags == NULL) {
    return;
  }

#define SET_PN_EXIF_WITH_DOMIAN(PN, domain)                               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_00,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_00));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_10,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_10));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_20,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_20));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_30,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_30));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_01,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_01));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_11,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_11));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_21,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_21));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_31,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_31));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_02,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_02));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_12,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_12));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_22,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_22));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_32,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_32));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_03,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_03));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_13,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_13));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_23,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_23));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_33,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_33));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_04,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_04));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_14,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_14));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_24,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_24));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_##domain##_34,           \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_##domain##_34));               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_MAX_SHUTTER_##domain,    \
            db_data_##domain.FW_OBC_PN1_MAX_SHUTTER_##domain);            \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_MAX_GAIN_##domain,       \
            db_data_##domain.FW_OBC_PN1_MAX_GAIN_##domain);               \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_MAX_OFFSET_##domain,     \
            *reinterpret_cast<const int*>(                                \
              &db_data_##domain.FW_OBC_PN1_MAX_OFFSET_##domain));

#define SET_PN_EXIF(PN)                                                        \
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_##PN##_EN, db_data_R.FW_OBC_PN1_EN); \
  SET_PN_EXIF_WITH_DOMIAN(PN, R)                                               \
  SET_PN_EXIF_WITH_DOMIAN(PN, GR)                                              \
  SET_PN_EXIF_WITH_DOMIAN(PN, GB)                                              \
  SET_PN_EXIF_WITH_DOMIAN(PN, B)

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;
  constexpr size_t group_idx = GroupType::subGroupId2CtrlIdx(getSubGroupId());

  IspBlockControl::VHDR_SETTING& instance_info =
      ctrl->vhdr_instance_info[group_idx];

  int exp_mode = instance_info.operator_info.exp_mode;

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    SET_PN_EXIF(PN1);
  } else {
    if (ctrl->base->hwhdr_info.i4fus_num == 3) {
      if (exp_mode == EExposure_NE) {
        SET_PN_EXIF(PN1);
      } else if (exp_mode == EExposure_ME) {
        SET_PN_EXIF(PN2);
      } else if (exp_mode == EExposure_SE) {
        SET_PN_EXIF(PN3);
      }
    } else if (ctrl->base->hwhdr_info.i4fus_num <= 2) {
      if (exp_mode == EExposure_NE) {
        SET_PN_EXIF(PN1);
      } else if (exp_mode == EExposure_SE) {
        SET_PN_EXIF(PN2);
      }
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
