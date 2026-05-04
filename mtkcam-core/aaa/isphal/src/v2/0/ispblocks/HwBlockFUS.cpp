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

  // TODO(MTK): Choo enable after fw alg ready
  const bool is_enable_profile = true;

  // decistion p1 FUS
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // FUS R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bFUS_R1;

      if (is_enable_dbg || !is_enable_profile ||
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
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  const auto ver = provider->getVersion();
  if (v1::ITuningDataProvider::V0 != ver) {
    MTKISPHAL_LOGE("TuningDataProvider version is unexpected (v1.%d)", ver);
    return -ENOTSUP;
  }

  auto pFusMgr = FusMgr::getInstance(BaseClass::getSensorIdx());
  if (pFusMgr == nullptr) {
    MTKISPHAL_LOGE("fus mgr is null !");    return -1;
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
    SWHDR_DBType swhdr_data = {};
    auto err = _provider->readData<GroupType, SWHDR_DBType>(
      &swhdr_data, e_stage, sub_gid, ctrl);

    FUS_DB_ALL_T fus_db_all = {};
    err &= _provider->readData<GroupType, DBType>(
            &(fus_db_all.fw_fus), e_stage, sub_gid, ctrl);
    err &= _provider->readData<GroupType, NR_DBType>(
            &(fus_db_all.fw_fus_nr), e_stage, sub_gid, ctrl);
    err &= _provider->readData<GroupType, NM_DBType>(
            &(fus_db_all.fw_fus_nm), e_stage, sub_gid, ctrl);
    err &= _provider->readData<GroupType, CFG_DBType>(
            &(fus_db_all.fw_fus_cfg), e_stage, sub_gid, ctrl);

    // assign to the internal storage
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);

    pFusMgr-> fwAlgoCalculate_FUS(ctrl, fus_db_all, p_regs);
  }

  return 0;
}

template<class T>
int HwBlockFUS<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);


  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  if (is_enable) {
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)
    switch (ctrl->base->rMapping_Info.eSensorFeature) {
      case ESensorFeature_ms_2exp_se_ne:
      case ESensorFeature_stg_2exp_ne_se:
      case ESensorFeature_ms_2exp_ne_se:
      case ESensorFeature_dcg_2exp_hcg_lcg:
      case ESensorFeature_fc_2exp_quad:
      case ESensorFeature_fmtfc_2exp_ne_se:
        p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_0 =
          (ctrl->base->ae_info.calc_table.full_ratio * 16 + 500) /1000;
        p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_1 = 16;
        p_regs->FUS_ALIGN.bits.FUS_HDR_ALIGN_1 = 16;
        p_regs->FUS_RATIO_01.bits.FUS_HDR_RATIO_01 =
          (ctrl->base->ae_info.calc_table.full_ratio * 512 + 500) /1000;
        p_regs->FUS_RATIO_02.bits.FUS_HDR_RATIO_02 = 512;
        break;
      case ESensorFeature_stg_3exp_ne_me_se:
      case ESensorFeature_dcg_3exp_hcg_lcg_sge:
      case ESensorFeature_dcg_3exp_sge_hcg_lcg:
      case ESensorFeature_fc_3exp_quad:
      case ESensorFeature_fmtfc_3exp_ne_me_se:
        p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_0 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_NE_T].ratio * 16 + 500)/1000;
        p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_1 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_ME_T].ratio * 16 + 500)/1000;
        p_regs->FUS_ALIGN.bits.FUS_HDR_ALIGN_1 =
          (ctrl->base->ae_info.calc_table.full_ratio * 16 + 500) /1000;
        p_regs->FUS_RATIO_01.bits.FUS_HDR_RATIO_01 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_NE_T].ratio * 512 + 500)/1000;
        p_regs->FUS_RATIO_02.bits.FUS_HDR_RATIO_02 =
          (ctrl->base->ae_info.calc_table.full_ratio * 512 + 500) /1000;
        break;
      case ESensorFeature_dcg_3exp_dcg12_sge:
      case ESensorFeature_dcg_3exp_dcg14_sge:
      case ESensorFeature_fc_2exp_mqd12:
      case ESensorFeature_fc_2exp_mqd14:
      case ESensorFeature_qdol4_4exp_mqd12_mqd12:
        p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_0 = 64;
        p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_1 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_ME_T].ratio * 16 + 500)/1000;
        p_regs->FUS_ALIGN.bits.FUS_HDR_ALIGN_1 =
          (ctrl->base->ae_info.calc_table.full_ratio * 16 / 4 + 500) /1000;;
        p_regs->FUS_RATIO_01.bits.FUS_HDR_RATIO_01 = 2048;
        p_regs->FUS_RATIO_02.bits.FUS_HDR_RATIO_02 =
          (ctrl->base->ae_info.calc_table.full_ratio * 512 + 500) /1000;;
        break;
      case ESensorFeature_dcg_3exp_sge_dcg12:
      case ESensorFeature_dcg_3exp_sge_dcg14:
      case ESensorFeature_qdol4_3exp_ne_mqd12:
      case ESensorFeature_qdol4_3exp_ne_mqd14:
        p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_0 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_NE_T].ratio * 16 + 500)/1000;
         p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_1 = 64;
        p_regs->FUS_ALIGN.bits.FUS_HDR_ALIGN_1 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_NE_T].ratio * 16 * 4 + 500)/1000;
        p_regs->FUS_RATIO_01.bits.FUS_HDR_RATIO_01 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_NE_T].ratio * 512 + 500)/1000;
        p_regs->FUS_RATIO_02.bits.FUS_HDR_RATIO_02 =
          (ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_NE_T].ratio * 512 * 4 + 500)/1000;
        break;
      default:
        MTKISPHAL_LOGD_IF((ctrl->base->u8Id > -1),
           "undefined sensor feature mode (%d)",
           ctrl->base->rMapping_Info.eSensorFeature);
        break;
    }

#else
    uint32_t full_rto =
      (ctrl->base->ae_info.calc_table.full_ratio * 16 + 999) /1000;
    if (full_rto == 0) full_rto = 16;

    if (ctrl->base->hwhdr_info.i4fus_num == 2) {
      p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_0 = full_rto;
    }

    if (ctrl->base->hwhdr_info.i4fus_num == 3) {
      // between 0 & 1
      p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_0 =
        (ctrl->base->ae_info.calc_table.table[AE_EXP_MODE_NE_T].ratio * 16 + 0)
        /1000;
      if (p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_0 == 0)
          p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_0 = 16;
      // between 1 & 2
      p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_1 =
        (ctrl->base->ae_info.calc_table.table[
          AE_EXP_MODE_ME_T].ratio * 16 + 500) / 1000;
      if (p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_1 == 0)
          p_regs->FUS_RATIO_AE.bits.FUS_HDR_RATIO_1 = 16;
      // between 0 & 2
      p_regs->FUS_ALIGN.bits.FUS_HDR_ALIGN_1 = full_rto;
    }

    // no 4 stagger
    // p_regs->FUS_RATIO_AE2.bits.FUS_HDR_RATIO_2 = hdr_rto;
    // p_regs->FUS_ALIGN.bits.FUS_HDR_ALIGN_2 = 512;
#endif
  }

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  // TODO(MTK): add implementation here
  // if (is_enable) {
  // }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
template class HwBlockFUS<cam_fus_r1>;



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
