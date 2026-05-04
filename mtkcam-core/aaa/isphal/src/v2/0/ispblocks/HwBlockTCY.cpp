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
#include <ispblocks/HwBlockTCY.h>

// Dynamic Algo Manager
#include <ispme_tcy_mgr/ispme_tcy_mgr.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#define LOG_TAG "HwBlockTCY"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE
#include "FW_ME_TCY_FST_struct.h"

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

#define SW_REG_TO_HW_REG(REG) \
    p_regs->REG.val = p_fw_tcy_fst->output_tcy_curve.curve.REG.val

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockTCY<T>::HwBlockTCY(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_TCY);
}

template <class T>
int HwBlockTCY<T>::decision(TuningBuffer* tuning_buf,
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

  int ispFunctionTCY = F_TOP_DB_MODULE_TCY_R1;
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
      if (sub_gid == GroupType::SubGroupId_R1) {
          ispFunctionTCY = F_TOP_DB_MODULE_TCY_R1;
      } else if (sub_gid == GroupType::SubGroupId_R2) {
          ispFunctionTCY = F_TOP_DB_MODULE_TCY_R2;
      }
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
      if (sub_gid == GroupType::SubGroupId_R3) {
          ispFunctionTCY = F_TOP_DB_MODULE_TCY_R3;
      }
#endif
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
      if (sub_gid == GroupType::SubGroupId_T1) {
          ispFunctionTCY = F_TOP_DB_MODULE_TCY_T1;
      } else if (sub_gid == GroupType::SubGroupId_D1) {
          ispFunctionTCY = F_TOP_DB_MODULE_TCY_D1;
      } else if (sub_gid == GroupType::SubGroupId_D2) {
          ispFunctionTCY = F_TOP_DB_MODULE_TCY_D2;
      }
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
      if (sub_gid == GroupType::SubGroupId_T2) {
          ispFunctionTCY = F_TOP_DB_MODULE_TCY_T2;
      } else if (sub_gid == GroupType::SubGroupId_T3) {
          ispFunctionTCY = F_TOP_DB_MODULE_TCY_T3;
      } else if (sub_gid == GroupType::SubGroupId_T4) {
          ispFunctionTCY = F_TOP_DB_MODULE_TCY_T4;
      }
#endif
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionTCY);

  // decistion p1 TCY
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // TCY R1 for FD

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCY_R1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("TCY_R1", "adb(%d) profile(%d)",
                      !is_enable_dbg, is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R2) {
      // TCY R2

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCY_R2;

      if (is_enable_dbg || !is_enable_profile ||
          ctrl->base->aov_mode)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("TCY_R2",
        "adb(%d) profile(%d)",
        !is_enable_dbg,
        is_enable_profile);

      // If TCY_R2 disabled, then disable fw_tcy_en to
      // notify HwBlockME do not reference TCY FST
      ctrl->base->fw_me_tcy_info.fw_tcy_en = BaseClass::isEnable(ctrl);
      MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                        "[%s] fw_tcy_en(%d)", __FUNCTION__,
                        ctrl->base->fw_me_tcy_info.fw_tcy_en);
    }
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
    if (sub_gid == GroupType::SubGroupId_R3) {
      // TCY R3 for FD

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCY_R3;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("TCY_R3", "adb(%d) profile(%d)",
                      !is_enable_dbg, is_enable_profile);
    }
#endif
  }

  // decistion p2 TCY
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // TCY D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCY_D1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("TCY_D1", "adb(%d) profile(%d)",
                      !is_enable_dbg, is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_D2) {
      // TCY D2

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCY_D2;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("TCY_D2", "adb(%d) profile(%d)",
                      !is_enable_dbg, is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T1) {
      // TCY T1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCY_T1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("TCY_T1", "adb(%d) profile(%d)",
        !is_enable_dbg, is_enable_profile);
    }
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
    if (sub_gid == GroupType::SubGroupId_T2) {
      // TCY T2
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCY_T2;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("TCY_T2", "adb(%d) profile(%d)",
        !is_enable_dbg, is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T3) {
      // TCY T3
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCY_T3;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("TCY_T3", "adb(%d) profile(%d)",
        !is_enable_dbg, is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T4) {
      // TCY T4
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCY_T4;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("TCY_T4", "adb(%d) profile(%d)",
        !is_enable_dbg, is_enable_profile);
    }
#endif
  }

  return 0;
}

template <class T>
int HwBlockTCY<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  AAA_TRACE_D("HwBlockTCY_getNvram");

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

  int ret = 0;

  // get Nvram TCY
  if (BaseClass::isEnable(ctrl)) {
    // TRAW TCY used by ME for Pre-ISP or 3rd party YUV in case
    if ((sub_gid == GroupType::SubGroupId_T1) ||
         (sub_gid == GroupType::SubGroupId_T2) ||
         (sub_gid == GroupType::SubGroupId_T3) ||
         (sub_gid == GroupType::SubGroupId_T4)) {
      MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                        "[%s][Frm:%d][%s] TNCSYO(%p) isCalculated(%d)",
                        __FUNCTION__, ctrl->base->u8Id, myName.c_str(),
                        ctrl->tnc_static_info.buf_tncsyo.getVa(),
                        ctrl->base->fw_me_tcy_info.isPreIspCalculated);
      if ((ctrl->tnc_static_info.buf_tncsyo.getVa() != 0) &&
          (ctrl->base->fw_me_tcy_info.isPreIspCalculated != true)) {
        // cast to version based tuning data provider
        auto _provider = static_cast<TuningProviderType*>(provider);
        DBType db_data = {};
        auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                          sub_gid, ctrl);
        auto pIspMeTcyMgr = IspMeTcyMgr::getInstance(BaseClass::getSensorIdx(),
                                                     BaseClass::getUserId());
        pIspMeTcyMgr->fwAlgoCalculateMeTcy(ctrl, &db_data);
        ctrl->base->fw_me_tcy_info.isPreIspCalculated = true;
      }
    }

    // TCY_R2 is calculated at Hal3A, so skip in HalISP
    if (sub_gid != GroupType::SubGroupId_R2) {
      ret = storeToLocal(tuning_buf, nullptr, ctrl);
    }

    if (sub_gid == GroupType::SubGroupId_R2 &&
        ctrl->base->is_camsys_reprocess) {
      ret = storeToLocal(tuning_buf, nullptr, ctrl);
    }
  }

  AAA_TRACE_END_D;

  return ret;
}

template <class T>
int HwBlockTCY<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* /* nvram_data */,
                                const v1_0::IspBlockControl* ctrl,
                                int /* sub_module_idx */) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  if (ctrl == nullptr)
    return -1;

  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  if ((sub_gid == GroupType::SubGroupId_T1) ||
      (sub_gid == GroupType::SubGroupId_T2) ||
      (sub_gid == GroupType::SubGroupId_T3) ||
      (sub_gid == GroupType::SubGroupId_T4) ||
      (sub_gid == GroupType::SubGroupId_D1) ||
      (sub_gid == GroupType::SubGroupId_D2) ||
      (sub_gid == GroupType::SubGroupId_R2 &&
      ctrl->base->is_camsys_reprocess)) {
      static_assert((sizeof(FW_ME_TCY_FST_T) ==
                     sizeof(ctrl->base->fw_me_tcy_info.fw_tcy_fst)),
                    "FW_ME_TCY_FST_T size error");
      FW_ME_TCY_FST_T* p_fw_tcy_fst =
          reinterpret_cast<FW_ME_TCY_FST_T*>(
              ctrl->base->fw_me_tcy_info.fw_tcy_fst);
      SW_REG_TO_HW_REG(TCY_TC_G1);
      SW_REG_TO_HW_REG(TCY_TC_G2);
      SW_REG_TO_HW_REG(TCY_TC_G3);
      SW_REG_TO_HW_REG(TCY_TC_G4);
      SW_REG_TO_HW_REG(TCY_TC_G5);
      SW_REG_TO_HW_REG(TCY_TC_G6);
      SW_REG_TO_HW_REG(TCY_TC_G7);
      SW_REG_TO_HW_REG(TCY_TC_G8);
      SW_REG_TO_HW_REG(TCY_TC_G9);
      SW_REG_TO_HW_REG(TCY_TC_G10);
      SW_REG_TO_HW_REG(TCY_TC_G11);
      SW_REG_TO_HW_REG(TCY_TC_G12);
      SW_REG_TO_HW_REG(TCY_TC_G13);
      SW_REG_TO_HW_REG(TCY_TC_G14);
      SW_REG_TO_HW_REG(TCY_TC_G15);
      SW_REG_TO_HW_REG(TCY_TC_G16);
      SW_REG_TO_HW_REG(TCY_TC_G17);
      SW_REG_TO_HW_REG(TCY_TC_G18);
      SW_REG_TO_HW_REG(TCY_TC_G19);
      SW_REG_TO_HW_REG(TCY_TC_G20);
      SW_REG_TO_HW_REG(TCY_TC_G21);
      SW_REG_TO_HW_REG(TCY_TC_G22);
      SW_REG_TO_HW_REG(TCY_TC_G23);
      SW_REG_TO_HW_REG(TCY_TC_G24);
      SW_REG_TO_HW_REG(TCY_TC_G25);
      SW_REG_TO_HW_REG(TCY_TC_G26);
      SW_REG_TO_HW_REG(TCY_TC_G27);
      SW_REG_TO_HW_REG(TCY_TC_G28);
      SW_REG_TO_HW_REG(TCY_TC_G29);
      SW_REG_TO_HW_REG(TCY_TC_G30);
      SW_REG_TO_HW_REG(TCY_TC_G31);
      SW_REG_TO_HW_REG(TCY_TC_G32);
      SW_REG_TO_HW_REG(TCY_GAIN);
  // cam_tcy_r1 & cam_tcy_r3 are TCY for FD
  } else if ((ctrl->base->rFdInfo.tcy_index != 0) &&
             ((sub_gid == GroupType::SubGroupId_R1) ||
              (sub_gid == GroupType::SubGroupId_R3))) {
    p_regs->TCY_TC_G1.val = ctrl->base->rFdInfo.tcy_y_curve[0];
    p_regs->TCY_TC_G2.val = ctrl->base->rFdInfo.tcy_y_curve[1];
    p_regs->TCY_TC_G3.val = ctrl->base->rFdInfo.tcy_y_curve[2];
    p_regs->TCY_TC_G4.val = ctrl->base->rFdInfo.tcy_y_curve[3];
    p_regs->TCY_TC_G5.val = ctrl->base->rFdInfo.tcy_y_curve[4];
    p_regs->TCY_TC_G6.val = ctrl->base->rFdInfo.tcy_y_curve[5];
    p_regs->TCY_TC_G7.val = ctrl->base->rFdInfo.tcy_y_curve[6];
    p_regs->TCY_TC_G8.val = ctrl->base->rFdInfo.tcy_y_curve[7];
    p_regs->TCY_TC_G9.val = ctrl->base->rFdInfo.tcy_y_curve[8];
    p_regs->TCY_TC_G10.val = ctrl->base->rFdInfo.tcy_y_curve[9];
    p_regs->TCY_TC_G11.val = ctrl->base->rFdInfo.tcy_y_curve[10];
    p_regs->TCY_TC_G12.val = ctrl->base->rFdInfo.tcy_y_curve[11];
    p_regs->TCY_TC_G13.val = ctrl->base->rFdInfo.tcy_y_curve[12];
    p_regs->TCY_TC_G14.val = ctrl->base->rFdInfo.tcy_y_curve[13];
    p_regs->TCY_TC_G15.val = ctrl->base->rFdInfo.tcy_y_curve[14];
    p_regs->TCY_TC_G16.val = ctrl->base->rFdInfo.tcy_y_curve[15];
    p_regs->TCY_TC_G17.val = ctrl->base->rFdInfo.tcy_y_curve[16];
    p_regs->TCY_TC_G18.val = ctrl->base->rFdInfo.tcy_y_curve[17];
    p_regs->TCY_TC_G19.val = ctrl->base->rFdInfo.tcy_y_curve[18];
    p_regs->TCY_TC_G20.val = ctrl->base->rFdInfo.tcy_y_curve[19];
    p_regs->TCY_TC_G21.val = ctrl->base->rFdInfo.tcy_y_curve[20];
    p_regs->TCY_TC_G22.val = ctrl->base->rFdInfo.tcy_y_curve[21];
    p_regs->TCY_TC_G23.val = ctrl->base->rFdInfo.tcy_y_curve[22];
    p_regs->TCY_TC_G24.val = ctrl->base->rFdInfo.tcy_y_curve[23];
    p_regs->TCY_TC_G25.val = ctrl->base->rFdInfo.tcy_y_curve[24];
    p_regs->TCY_TC_G26.val = ctrl->base->rFdInfo.tcy_y_curve[25];
    p_regs->TCY_TC_G27.val = ctrl->base->rFdInfo.tcy_y_curve[26];
    p_regs->TCY_TC_G28.val = ctrl->base->rFdInfo.tcy_y_curve[27];
    p_regs->TCY_TC_G29.val = ctrl->base->rFdInfo.tcy_y_curve[28];
    p_regs->TCY_TC_G30.val = ctrl->base->rFdInfo.tcy_y_curve[29];
    p_regs->TCY_TC_G31.val = ctrl->base->rFdInfo.tcy_y_curve[30];
    p_regs->TCY_TC_G32.val = ctrl->base->rFdInfo.tcy_y_curve[31];
    p_regs->TCY_GAIN.val = ctrl->base->rFdInfo.tcy_uv_gain;
  // otherwise, use default TCY setting
  } else {
    p_regs->TCY_TC_G1.val  = 0x00200010;  // 16,   32
    p_regs->TCY_TC_G2.val  = 0x00400030;  // 48,   64
    p_regs->TCY_TC_G3.val  = 0x00600050;  // 80,   96
    p_regs->TCY_TC_G4.val  = 0x00800070;  // 112,  128
    p_regs->TCY_TC_G5.val  = 0x00A00090;  // 144,  160
    p_regs->TCY_TC_G6.val  = 0x00C000B0;  // 176,  192
    p_regs->TCY_TC_G7.val  = 0x00E000D0;  // 208,  224
    p_regs->TCY_TC_G8.val  = 0x010000F0;  // 240,  256
    p_regs->TCY_TC_G9.val  = 0x01200110;  // 272,  288
    p_regs->TCY_TC_G10.val = 0x01400130;  // 304,  320
    p_regs->TCY_TC_G11.val = 0x01600150;  // 336,  352
    p_regs->TCY_TC_G12.val = 0x01800170;  // 368,  384
    p_regs->TCY_TC_G13.val = 0x01A00190;  // 400,  416
    p_regs->TCY_TC_G14.val = 0x01C001B0;  // 432,  448
    p_regs->TCY_TC_G15.val = 0x01E001D0;  // 464,  480
    p_regs->TCY_TC_G16.val = 0x020001F0;  // 496,  512
    p_regs->TCY_TC_G17.val = 0x02200210;  // 528,  544
    p_regs->TCY_TC_G18.val = 0x02400230;  // 560,  576
    p_regs->TCY_TC_G19.val = 0x02600250;  // 592,  608
    p_regs->TCY_TC_G20.val = 0x02800270;  // 624,  640
    p_regs->TCY_TC_G21.val = 0x02A00290;  // 656,  672
    p_regs->TCY_TC_G22.val = 0x02C002B0;  // 688,  704
    p_regs->TCY_TC_G23.val = 0x02E002D0;  // 720,  736
    p_regs->TCY_TC_G24.val = 0x030002F0;  // 752,  768
    p_regs->TCY_TC_G25.val = 0x03200310;  // 784,  800
    p_regs->TCY_TC_G26.val = 0x03400330;  // 816,  832
    p_regs->TCY_TC_G27.val = 0x03600350;  // 848,  864
    p_regs->TCY_TC_G28.val = 0x03800370;  // 880,  896
    p_regs->TCY_TC_G29.val = 0x03A00390;  // 912,  928
    p_regs->TCY_TC_G30.val = 0x03C003B0;  // 944,  960
    p_regs->TCY_TC_G31.val = 0x03E003D0;  // 976,  992
    p_regs->TCY_TC_G32.val = 0x040003F0;  // 1008, 1024
    p_regs->TCY_GAIN.val   = 0x00001010;  // 16,   16
  }

  return 0;
}

template<class T>
int HwBlockTCY<T>::apply(TuningBuffer* tuning_buf,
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

  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  // TCY_R2 is calculated at Hal3A, so skip apply in HalISP
  if (sub_gid != GroupType::SubGroupId_R2) {
    return BaseClass::apply(tuning_buf, ctrl);
  }

  if (sub_gid == GroupType::SubGroupId_R2 &&
      ctrl->base->is_camsys_reprocess) {
    return BaseClass::apply(tuning_buf, ctrl);
  }
  return 0;
}

// realize implementations
template class HwBlockTCY<cam_tcy_r1>;
template class HwBlockTCY<cam_tcy_r2>;
template class HwBlockTCY<img_tcy_d1>;
template class HwBlockTCY<img_tcy_d2>;
template class HwBlockTCY<img_tcy_t1>;
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
template class HwBlockTCY<cam_tcy_r3>;
template class HwBlockTCY<img_tcy_t2>;
template class HwBlockTCY<img_tcy_t3>;
template class HwBlockTCY<img_tcy_t4>;
#endif


};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
