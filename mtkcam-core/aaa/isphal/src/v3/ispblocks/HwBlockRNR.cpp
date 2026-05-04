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
#include <ispblocks/HwBlockRNR.h>

// Dynamic Algo Manager
#include <rnr_mgr/rnr_mgr.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#define LOG_TAG "HwBlockRNR"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockRNR<T>::HwBlockRNR(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_RNR);
}

template <class T>
int HwBlockRNR<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
              myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  int ispFunctionRNR = F_TOP_DB_MODULE_RNR_R1;

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    // Top Control Doesn't Support R2, R3 Series
    if (sub_gid == GroupType::SubGroupId_R1) {
      ispFunctionRNR = F_TOP_DB_MODULE_RNR_R1;
    } else if (sub_gid == GroupType::SubGroupId_R2) {
      ispFunctionRNR = F_TOP_DB_MODULE_RNR_R2;
    } else if (sub_gid == GroupType::SubGroupId_R3) {
      ispFunctionRNR = F_TOP_DB_MODULE_RNR_R3;
    }
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    ispFunctionRNR = F_TOP_DB_MODULE_RNR_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionRNR);
  // decistion p1 RNR
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // RNR R1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bRNR_R1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("RNR_R1", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R2) {
      // RNR R2

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bRNR_R2;

      if (is_enable_dbg || !is_enable_profile ||
          (ctrl->base->hwhdr_info.i4fus_num < 2))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("RNR_R2", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R3) {
      // RNR R3
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bRNR_R3;

      if (is_enable_dbg || !is_enable_profile ||
          (ctrl->base->hwhdr_info.i4fus_num < 3))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("RNR_R3", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
  }

  // decistion p2 RNR
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // RNR T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bRNR_T1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("RNR_T1", "adb(%d) profile(%d) ", !is_enable_dbg,
                          is_enable_profile);
    }
  }

  return 0;
}

template <class T>
int HwBlockRNR<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
              myName.c_str());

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
  constexpr size_t group_idx = GroupType::subGroupId2CtrlIdx(sub_gid);

  // get Nvram RNR
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    // fetch NVRAM data
    DBType db_data = {};
    auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                      sub_gid, ctrl);

    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    ParamType* p_param = BaseClass::getParam(tuning_buf);
    auto pRnrMgr =
        RnrMgr::getInstance(BaseClass::getSensorIdx(), BaseClass::getUserId());
    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "fwAlgocalculateRNR", 1000, 2000,
                                 "HalISP_RNR");
      (e_stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? pRnrMgr->fwAlgocalculateRNRCamSys(
                ctrl, db_data, reinterpret_cast<void*>(p_regs), group_idx)
          : pRnrMgr->fwAlgocalculateRNRImgSys(ctrl, db_data,
                                              reinterpret_cast<void*>(p_regs));
    }
    HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                "REG0_16(%d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d)",
                p_regs->RNR_VST_PT00.bits.RNR_VST_X0,
                p_regs->RNR_VST_PT00.bits.RNR_VST_Y0,
                p_regs->RNR_VST_PT01.bits.RNR_VST_X1,
                p_regs->RNR_VST_PT01.bits.RNR_VST_Y1,
                p_regs->RNR_VST_PT02.bits.RNR_VST_X2,
                p_regs->RNR_VST_PT02.bits.RNR_VST_Y2,
                p_regs->RNR_VST_PT14.bits.RNR_VST_X14,
                p_regs->RNR_VST_PT14.bits.RNR_VST_Y14,
                p_regs->RNR_VST_PT15.bits.RNR_VST_X15,
                p_regs->RNR_VST_PT15.bits.RNR_VST_Y15,
                p_regs->RNR_VST_PT16.bits.RNR_VST_X16,
                p_regs->RNR_VST_PT16.bits.RNR_VST_Y16);
    p_param->rnr_slk_en = db_data.FW_RNR_SLK_EN;
  }

  return 0;
}

template <class T>
int HwBlockRNR<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
              myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_RNR_R1
template class HwBlockRNR<cam_rnr_r1>;
#endif
#if EN_RNR_R2
template class HwBlockRNR<cam_rnr_r2>;
#endif
#if EN_RNR_R3
template class HwBlockRNR<cam_rnr_r3>;
#endif
#if EN_RNR_R1W
template class HwBlockRNR<cam_rnr_r1w>;
#endif
#if EN_RNR_R2W
template class HwBlockRNR<cam_rnr_r2w>;
#endif
#if EN_RNR_R3W
template class HwBlockRNR<cam_rnr_r3w>;
#endif
#if EN_RNR_T1
template class HwBlockRNR<img_rnr_t1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
