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
#include <ispblocks/HwBlockFUS.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

// Dynamic Algo Manager
#include <fus_mgr/fus_mgr.h>

#define LOG_TAG "HwBlockFUS"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockFUS<T>::HwBlockFUS(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_FUS);
}

template <class T>
int HwBlockFUS<T>::decision(TuningBuffer* tuning_buf,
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

  // TODO(MTK): Choo enable after fw alg ready
  const bool is_enable_profile = true;

  // decistion p1 FUS
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // FUS R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bFUS_R1;
      const bool fake_dol = ctrl->base->vhdr_fake_dol;

      if (is_enable_dbg || !is_enable_profile || fake_dol ||
          (ctrl->base->hwhdr_info.i4fus_num < 2))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("FUS_R1", "adb(%d) profile(%d)",
                      !is_enable_dbg, is_enable_profile);
    }
  }

  // decistion p2 FUS
  // if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
  // }

  ctrl->module_nvram_group[myNameIdx] = EModuleDB_FW_FUS;

  return 0;
}

template <class T>
int HwBlockFUS<T>::getNvram(TuningBuffer* tuning_buf,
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

  auto pFusMgr = FusMgr::getInstance(BaseClass::getSensorIdx());
  if (pFusMgr == nullptr) {
    HAL_LLE1("fus mgr is null !");
    return -1;
  }

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  // get Nvram FUS
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    // fetch NVRAM data
    FUS_DB_ALL_T fus_db_all = {};
    auto err = _provider->readData<GroupType, DBType>(
            &(fus_db_all.fw_fus), e_stage, sub_gid, ctrl);
    err &= _provider->readData<GroupType, NM_DBType>(
            &(fus_db_all.fw_fus_nm), e_stage, sub_gid, ctrl);
    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    ParamType* p_param = BaseClass::getParam(tuning_buf);

    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "fwAlgocalculateFUS", 1000, 2000,
                                 "HalISP_FUS");

      pFusMgr->fwAlgoCalculate_FUS(ctrl, fus_db_all, p_regs, p_param);
    }
  }

  return 0;
}

template<class T>
int HwBlockFUS<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);


  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  if (is_enable) {
    p_regs->FUS_RATIO_01.bits.FUS_HDR_RATIO_01 = 512;
    p_regs->FUS_RATIO_02.bits.FUS_HDR_RATIO_02 = 512;
    p_regs->FUS_RATIO_12.bits.FUS_HDR_RATIO_12 = 512;

    switch (ctrl->base->rMapping_Info.eSensorFeature) {
      case ESensorFeature_ms_2exp_se_ne:
      case ESensorFeature_stg_2exp_ne_se:
      case ESensorFeature_ms_2exp_ne_se:
      case ESensorFeature_dcg_2exp_hcg_lcg:
      case ESensorFeature_fc_2exp_quad:
      case ESensorFeature_fmtfc_2exp_ne_se:
        p_regs->FUS_RATIO_01.bits.FUS_HDR_RATIO_01 =
          (ctrl->base->ae_info.calc_table.full_ratio * 512 + 500) / 1000;
        break;
      case ESensorFeature_stg_3exp_ne_me_se:
      case ESensorFeature_dcg_3exp_hcg_lcg_sge:
      case ESensorFeature_dcg_3exp_sge_hcg_lcg:
      case ESensorFeature_fc_3exp_quad:
      case ESensorFeature_fmtfc_3exp_ne_me_se:
        p_regs->FUS_RATIO_01.bits.FUS_HDR_RATIO_01 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_NE_T].ratio * 512 + 500)/1000;
        p_regs->FUS_RATIO_02.bits.FUS_HDR_RATIO_02 =
          (ctrl->base->ae_info.calc_table.full_ratio * 512 + 500) / 1000;
        p_regs->FUS_RATIO_12.bits.FUS_HDR_RATIO_12 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_ME_T].ratio * 512 + 500)/1000;
        break;
      case ESensorFeature_dcg_3exp_dcg12_sge:
      case ESensorFeature_dcg_3exp_dcg14_sge:
      case ESensorFeature_fc_2exp_mqd12:
      case ESensorFeature_fc_2exp_mqd14:
      case ESensorFeature_qdol4_4exp_mqd12_mqd12:
        p_regs->FUS_RATIO_01.bits.FUS_HDR_RATIO_01 =
          (ctrl->base->ae_info.calc_table.full_ratio * 512 + 500) / 1000;
        break;
      case ESensorFeature_dcg_3exp_sge_dcg12:
      case ESensorFeature_dcg_3exp_sge_dcg14:
      case ESensorFeature_qdol4_3exp_ne_mqd12:
      case ESensorFeature_qdol4_3exp_ne_mqd14:
        p_regs->FUS_RATIO_01.bits.FUS_HDR_RATIO_01 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_NE_T].ratio * 512 + 500)/1000;
        break;
      default:
        HAL_LLD2_IF((ctrl->base->u8Id > -1),
           "undefined sensor feature mode (%d)",
           ctrl->base->rMapping_Info.eSensorFeature);
        break;
    }
  }

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  // TODO(MTK): add implementation here
  // if (is_enable) {
  // }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_FUS_R1
template class HwBlockFUS<cam_fus_r1>;
#endif
#if EN_FUS_R1W
template class HwBlockFUS<cam_fus_r1w>;
#endif


};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
