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

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>
#include <iostream>

#define MIN(a, b) ((a) < (b) ? (a) : (b))

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockOBC<T>::HwBlockOBC(
    const struct mtk::isphal::v1::constructHwBlock& config)
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)
    : BaseClass(config, getSubGroupId()), sw_gray_sync(0) {
#else
    : BaseClass(config, getSubGroupId()) {
#endif
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_OBC);
}

template <class T>
int HwBlockOBC<T>::decision(TuningBuffer* tuning_buf,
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
#ifndef ISP_HAL_MT6879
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
#endif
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

      MTKISPHAL_LOGD_IF(debug_flag,
                        "[%s] is_enable_profile %d, "
                        "base_imgsys->srcimg_descriptor format %d, "
                        "is disable format %d",
                        __FUNCTION__, is_enable_profile,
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

      constexpr size_t group_idx = subGroupId2CtrlIdx(getSubGroupId());
      static_assert(group_idx != SIZE_MAX, "undefined sub group ID");

      ctrl->hwblock_obc_info[group_idx].ofst.is_valid = true;

      // ofst info
      ctrl->hwblock_obc_info[group_idx].ofst.r =
          p_regs->OBC_OFFSET_R.bits.OBC_OFST_R;
      ctrl->hwblock_obc_info[group_idx].ofst.b =
          p_regs->OBC_OFFSET_B.bits.OBC_OFST_B;
      ctrl->hwblock_obc_info[group_idx].ofst.gr =
          p_regs->OBC_OFFSET_GR.bits.OBC_OFST_GR;
      ctrl->hwblock_obc_info[group_idx].ofst.gb =
          p_regs->OBC_OFFSET_GB.bits.OBC_OFST_GB;

      ctrl->hwblock_obc_info[group_idx].ofst.avg =
          (ctrl->hwblock_obc_info[group_idx].ofst.r +
           ctrl->hwblock_obc_info[group_idx].ofst.b +
           ctrl->hwblock_obc_info[group_idx].ofst.gr +
           ctrl->hwblock_obc_info[group_idx].ofst.gb - 2) /
          4;

      int32_t i4max_obc_ofst = 0;
      if (i4max_obc_ofst > ctrl->hwblock_obc_info[group_idx].ofst.gr) {
        i4max_obc_ofst = ctrl->hwblock_obc_info[group_idx].ofst.gr;
      }
      if (i4max_obc_ofst > ctrl->hwblock_obc_info[group_idx].ofst.gb) {
        i4max_obc_ofst = ctrl->hwblock_obc_info[group_idx].ofst.gb;
      }
      if (i4max_obc_ofst > ctrl->hwblock_obc_info[group_idx].ofst.r) {
        i4max_obc_ofst = ctrl->hwblock_obc_info[group_idx].ofst.r;
      }
      if (i4max_obc_ofst > ctrl->hwblock_obc_info[group_idx].ofst.b) {
        i4max_obc_ofst = ctrl->hwblock_obc_info[group_idx].ofst.b;
      }
      ctrl->hwblock_obc_info[group_idx].ofst.max_ofst = i4max_obc_ofst;

      // register, no sync effect
      ctrl->hwblock_obc_info[group_idx].OBC_BLD_MXRT =
          p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_MXRT;
      ctrl->hwblock_obc_info[group_idx].OBC_BLD_LOW =
          p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_LOW;
      ctrl->hwblock_obc_info[group_idx].OBC_BLD_SLP =
          p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_SLP;

      // update to caminfo for user without hw knowledge (not in sendbox)
      ctrl->base->obc_ofst[0] = ctrl->hwblock_obc_info[0].ofst.r;
      ctrl->base->obc_ofst[1] = ctrl->hwblock_obc_info[0].ofst.gr;
      ctrl->base->obc_ofst[2] = ctrl->hwblock_obc_info[0].ofst.gb;
      ctrl->base->obc_ofst[3] = ctrl->hwblock_obc_info[0].ofst.b;

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)
      ctrl->hwblock_obc_info[group_idx].sw_gray_sync = sw_gray_sync;
#endif
  }
  return true;
}

template <class T>
int HwBlockOBC<T>::getNvram(TuningBuffer* tuning_buf,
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

  int ret_gray, ret_ofst;
  ret_gray = ret_ofst = -1;

  // get Nvram OBC
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    // OBC_GRAY
    {
      DBType db_data = {};
      auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                        sub_gid, ctrl);

      ret_gray =
          storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleCntOBC_GRAY);
      writeCtrl(tuning_buf, ctrl, reinterpret_cast<void*>(&db_data));
    }
    // OBC_OFST
    {
      DBType_OFST db_data = {};
      auto err = _provider->readData<GroupType_OFST, DBType_OFST>(
          &db_data, e_stage, sub_gid, ctrl);

      ret_ofst =
          storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleCntOBC_OFST);
      writeCtrl(tuning_buf, ctrl, reinterpret_cast<void*>(&db_data));
    }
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
    SET_REG_FROM_DB_PTR(OBC_DBS, _db_data, OBC_POSTTUNE_EN);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_LUMA_MODE);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_GRAY_MODE);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_0, _db_data, OBC_NORM_BIT);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_1, _db_data, OBC_BLD_MXRT);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_1, _db_data, OBC_BLD_LOW);
    SET_REG_FROM_DB_PTR(OBC_GRAY_BLD_1, _db_data, OBC_BLD_SLP);
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)
    sw_gray_sync = _db_data->OBC_SW_GRAY_SYNC;
#endif
  } else if (sub_module_idx == kSubModuleCntOBC_OFST) {
    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    const DBType_OFST* _db_data = static_cast<const DBType_OFST*>(db_data);

    SET_REG_FROM_DB_PTR(OBC_OFFSET_R, _db_data, OBC_OFST_R);
    SET_REG_FROM_DB_PTR(OBC_OFFSET_GR, _db_data, OBC_OFST_GR);
    SET_REG_FROM_DB_PTR(OBC_OFFSET_GB, _db_data, OBC_OFST_GB);
    SET_REG_FROM_DB_PTR(OBC_OFFSET_B, _db_data, OBC_OFST_B);
  }

  return 0;
}

template <class T>
int HwBlockOBC<T>::apply(TuningBuffer* tuning_buf,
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

  if (is_enable) {
    // turn off DBS for debug
    if (!!mtk::isphal::GET_PROP(v1_0::PROP_ISP_BLOCK_DISABLE_OBC_DBS, 0)) {
      p_regs->OBC_DBS.bits.OBC_DBS_RATIO = 0;
      p_regs->OBC_DBS.bits.OBC_POSTTUNE_EN = 0;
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
    constexpr size_t groud_idx = subGroupId2CtrlIdx(getSubGroupId());

    // decide stage
    constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
        isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                            : NSIspTuning::IDXCACHE_STAGE_P2;

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)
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

#endif

    // OBC gain
    if ((ctrl->base->hwhdr_info.i4fus_num < 2) ||
        (e_stage != NSIspTuning::IDXCACHE_STAGE_P1)) {
      p_regs->OBC_OBG_RB.bits.OBC_GAIN_R =
          (512 * 4095.0f) /
              (4095.0f + ctrl->hwblock_obc_info[groud_idx].ofst.r) +
          0.5f;
      p_regs->OBC_OBG_RB.bits.OBC_GAIN_B =
          (512 * 4095.0f) /
              (4095.0f + ctrl->hwblock_obc_info[groud_idx].ofst.b) +
          0.5f;
      p_regs->OBC_OBG_G.bits.OBC_GAIN_GR =
          (512 * 4095.0f) /
              (4095.0f + ctrl->hwblock_obc_info[groud_idx].ofst.gr) +
          0.5f;
      p_regs->OBC_OBG_G.bits.OBC_GAIN_GB =
          (512 * 4095.0f) /
              (4095.0f + ctrl->hwblock_obc_info[groud_idx].ofst.gb) +
          0.5f;
    } else if (ctrl->base->hwhdr_info.i4fus_num == 2) {
      // Stagger 2, mStream NE/SE, mStream SE/NE
      uint32_t gain = 0;
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)
      // ISP 7.1
      gain = 512;
#else
      // ISP 7.0
      if (sub_gid == GroupType::SubGroupId_R1) {
        uint32_t full_rto = ctrl->base->ae_info.calc_table.full_ratio;
        if (full_rto == 0)
          full_rto = 1000;
        gain =
            (512 * full_rto * 16 + 500) / 1000 / ((full_rto * 16 + 999) / 1000);
      } else if (sub_gid == GroupType::SubGroupId_R2) {
        gain = 512;
      }
#endif
      p_regs->OBC_OBG_RB.bits.OBC_GAIN_R = gain;
      p_regs->OBC_OBG_RB.bits.OBC_GAIN_B = gain;
      p_regs->OBC_OBG_G.bits.OBC_GAIN_GR = gain;
      p_regs->OBC_OBG_G.bits.OBC_GAIN_GB = gain;
    } else if (ctrl->base->hwhdr_info.i4fus_num == 3) {
      // Stagger 3
      uint32_t gain = 0;
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)
      // ISP 7.1
      gain = 512;
#else
      // ISP 7.0
      if (sub_gid == GroupType::SubGroupId_R1) {
        uint32_t full_rto = ctrl->base->ae_info.calc_table.full_ratio;
        if (full_rto == 0)
          full_rto = 1000;
        gain =
            (512 * full_rto * 16 + 500) / 1000 / ((full_rto * 16 + 999) / 1000);
      } else if (sub_gid == GroupType::SubGroupId_R2) {
        gain = 512;
      } else if (sub_gid == GroupType::SubGroupId_R3) {
        uint32_t rto =
            ctrl->base->ae_info.calc_table.table[AE_EXP_MODE_NE_T].ratio;
        if (rto == 0)
          rto = 1000;
        gain = (512 * rto * 16 + 500) / 1000 / (rto * 16 / 1000);
      }
#endif
      p_regs->OBC_OBG_RB.bits.OBC_GAIN_R = gain;
      p_regs->OBC_OBG_RB.bits.OBC_GAIN_B = gain;
      p_regs->OBC_OBG_G.bits.OBC_GAIN_GR = gain;
      p_regs->OBC_OBG_G.bits.OBC_GAIN_GB = gain;
    }

    // offset check
    int threshold = (-1) * ctrl->base->ob_pedestal * (1 << 2);

    MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                      "threshold(%d)", threshold);

    auto ofstInThreshold = [](int threshold, int val) -> bool {
      float diff = static_cast<float>(threshold - val) / threshold;
      if (abs(diff) < 0.1) {
        return true;
      } else {
        return false;
      }
    };

    if (!ofstInThreshold(threshold,
        ctrl->hwblock_obc_info[groud_idx].ofst.r)) {
      p_regs->OBC_OFFSET_R.bits.OBC_OFST_R = threshold;
      MTKISPHAL_LOGE("offset r (%d) is out of threshold(%d)",
                     ctrl->hwblock_obc_info[groud_idx].ofst.r, threshold);
      CAT_LOGD("[CAT][OBC_THRESHOLD] OBC_OFST_R is out of threshold");
    }

    if (!ofstInThreshold(threshold,
        ctrl->hwblock_obc_info[groud_idx].ofst.gr)) {
      p_regs->OBC_OFFSET_GR.bits.OBC_OFST_GR = threshold;
      MTKISPHAL_LOGE("offset gr (%d) is out of threshold(%d)",
                     ctrl->hwblock_obc_info[groud_idx].ofst.gr, threshold);
      CAT_LOGD("[CAT][OBC_THRESHOLD] OBC_OFST_GR is out of threshold");
    }

    if (!ofstInThreshold(threshold,
        ctrl->hwblock_obc_info[groud_idx].ofst.gb)) {
      p_regs->OBC_OFFSET_GB.bits.OBC_OFST_GB = threshold;
      MTKISPHAL_LOGE("offset gb (%d) is out of threshold(%d)",
                     ctrl->hwblock_obc_info[groud_idx].ofst.gb, threshold);
      CAT_LOGD("[CAT][OBC_THRESHOLD] OBC_OFST_GB is out of threshold");
    }

    if (!ofstInThreshold(threshold,
        ctrl->hwblock_obc_info[groud_idx].ofst.b)) {
      p_regs->OBC_OFFSET_B.bits.OBC_OFST_B = threshold;
      MTKISPHAL_LOGE("offset b (%d) is out of threshold(%d)",
                     ctrl->hwblock_obc_info[groud_idx].ofst.b, threshold);
      CAT_LOGD("[CAT][OBC_THRESHOLD] OBC_OFST_B is out of threshold");
    }
  }
  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.obc_apply_log", 0);
  if (logEnable) {
    MTKISPHAL_LOGD(
        "[%s] OBC_debug group id (%d), is_enable(%d) "
        "OBC_DBS(0x%08x), OBC_GRAY_BLD_0(0x%08x), OBC_GRAY_BLD_1(0x%08x) "
        "OBC_WBG_RB(0x%08x), OBC_WBG_G(0x%08x), OBC_WBIG_RB(0x%08x) "
        "OBC_WBIG_G(0x%08x), OBC_OBG_RB(0x%08x), OBC_OBG_G(0x%08x) "
        "OBC_OFFSET_R(0x%08x), OBC_OFFSET_GR(0x%08x), OBC_OFFSET_GB(0x%08x) "
        "OBC_OFFSET_B(0x%08x), OBC_ACT_WIN_X(0x%08x), OBC_ACT_WIN_Y(0x%08x)",
        __FUNCTION__, getSubGroupId(), is_enable,
        p_regs->OBC_DBS, p_regs->OBC_GRAY_BLD_0, p_regs->OBC_GRAY_BLD_1,
        p_regs->OBC_WBG_RB, p_regs->OBC_WBG_G, p_regs->OBC_WBIG_RB,
        p_regs->OBC_WBIG_G, p_regs->OBC_OBG_RB, p_regs->OBC_OBG_G,
        p_regs->OBC_OFFSET_R, p_regs->OBC_OFFSET_GR, p_regs->OBC_OFFSET_GB,
        p_regs->OBC_OFFSET_B, p_regs->OBC_ACT_WIN_X, p_regs->OBC_ACT_WIN_Y);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
template class HwBlockOBC<cam_obc_r1>;
template class HwBlockOBC<cam_obc_r2>;
#ifndef ISP_HAL_MT6879
template class HwBlockOBC<cam_obc_r3>;
#endif
#ifndef TRAW_WO_RAW_MOD
template class HwBlockOBC<img_obc_t1>;
#endif
}  // namespace v1_0
}  // namespace isphal
};  // namespace mtk
