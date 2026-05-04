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
#include <ispblocks/HwBlockMM.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mm_mgr/mm_mgr.h>

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockMM"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockMM<T>::HwBlockMM(const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_MM);
}

template <class T>
int HwBlockMM<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
    isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                        : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  const bool fw_mm_top = ctrl->function_control.test(F_TOP_DB_MODULE_MM);
  const bool hw_mm_top = ctrl->function_control.test(F_TOP_DB_MODULE_MEMM);

  const bool is_enable_profile = (fw_mm_top || hw_mm_top);

  const bool is_enable_dbg = ctrl->debug_ctl_disable.bMEMM_E1;

  const bool is_fwmm_stage = (ctrl->base_imgsys->rMapping_Info.eStage
                              == NSIspTuning::EStage_ME_3PASS_FWMM);
  const bool is_hwmm_stage = (ctrl->base_imgsys->rMapping_Info.eStage
                              == NSIspTuning::EStage_ME_BATCH_MODE3);
  const bool is_target_stage = (is_fwmm_stage || is_hwmm_stage);

  if (is_enable_dbg || !is_enable_profile || !is_target_stage)
    BaseClass::setEnable(ctrl, false);
  else
    BaseClass::setEnable(ctrl, true);

  IMG_TOP_CONTROL_LOG("MM_E1",
    "adb(%d) profile(%d) StageMapping(%d), fw_mm_top(%d), hw_mm_top(%d), "
    "is_fwmm_stage(%d), is_hwmm_stage(%d)",
    !is_enable_dbg,
    is_enable_profile,
    is_target_stage,
    fw_mm_top, hw_mm_top, is_fwmm_stage, is_hwmm_stage);

  return 0;
}

template <class T>
int HwBlockMM<T>::getNvram(TuningBuffer* tuning_buf,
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

  int ret = 0;

  // get Nvram TNR
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);
    int err = 0;

    auto pMmMgr = MmMgr::getInstance(BaseClass::getSensorIdx(),
                                     BaseClass::getUserId());

    // fetch NVRAM data
    const bool is_fwmm_stage = (ctrl->base_imgsys->rMapping_Info.eStage
                                == NSIspTuning::EStage_ME_3PASS_FWMM);

    if (is_fwmm_stage) {
      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "FWMM use DB");
      fwmm_DBType db_data = {};
      err = _provider->readData<GroupType, fwmm_DBType>(
          &db_data, e_stage, sub_gid, ctrl);
      if (err != 0) {
        HAL_LLE1("read tuning data return error=0x%x", err);
        return err;
      }
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "fwAlgocalculateMM", 1000, 2000,
                                 "HalISP_MM");
      // Call FWMM here
      pMmMgr->fwAlgoCalculateMM(ctrl, &db_data);
    } else {
      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "HWMM use DB");
      hwmm_DBType db_data = {};
      err = _provider->readData<GroupType, hwmm_DBType>(
          &db_data, e_stage, sub_gid, ctrl);
      if (err != 0) {
        HAL_LLE1("read tuning data return error=0x%x", err);
        return err;
      }
      ret = storeToLocal(tuning_buf, &db_data, ctrl);
    }
  }

  return ret;
}

template<class T>
int HwBlockMM<T>::apply(TuningBuffer* tuning_buf,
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
    if (mtk::isphal::GET_PROP("vendor.debug.isp.mm.apply_default", 0)) {
      applyDefaultReg(p_regs);
    }
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

template <class T>
int HwBlockMM<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* /* ctrl */,
                                int /* sub_module_idx */) {
  if (db_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  const hwmm_DBType* _db_data = static_cast<const hwmm_DBType*>(db_data);

  // TOP
  SET_REG_FROM_DB_PTR(MEMM_TOP, _db_data, MEMM_GYRO_MV_VALID);
  SET_REG_FROM_DB_PTR(MEMM_TOP, _db_data, MEMM_GYRO_MV_TO_HMGF_EN);
  SET_REG_FROM_DB_PTR(MEMM_TOP, _db_data, MEMM_INL_VAR_NONCONF_EN);

  // GYRO
  SET_REG_FROM_DB_PTR(MEMM_GYRO_ANA, _db_data, MEMM_GYRO_STILL_THD);
  SET_REG_FROM_DB_PTR(MEMM_GYRO_ANA, _db_data, MEMM_GYRO_MATCH_CLUSTER_THD);

  // PARAM
  SET_REG_FROM_DB_PTR(MEMM_OR_PARAM1, _db_data, MEMM_ROUGH_OR_THD_Y0);
  SET_REG_FROM_DB_PTR(MEMM_OR_PARAM1, _db_data, MEMM_ROUGH_OR_THD_Y4);
  SET_REG_FROM_DB_PTR(MEMM_OR_PARAM1, _db_data, MEMM_ROUGH_OR_THD_Y8);
  SET_REG_FROM_DB_PTR(MEMM_OR_PARAM1, _db_data, MEMM_ROUGH_OR_THD_Y16);
  SET_REG_FROM_DB_PTR(MEMM_OR_PARAM2, _db_data, MEMM_ROUGH_OR_THD_Y32);
  SET_REG_FROM_DB_PTR(MEMM_OR_PARAM2, _db_data, MEMM_ROUGH_OR_THD_Y64);
  SET_REG_FROM_DB_PTR(MEMM_OR_PARAM2, _db_data, MEMM_FMB_BLK_LVL_THD);
  SET_REG_FROM_DB_PTR(MEMM_OR_PARAM2, _db_data, MEMM_OR_MEAN_MV_VAR_MULTI);

  int RANSAC_ITER_MAX =
    mtk::isphal::GET_PROP("vendor.debug.isp.mm.ransac_iter_max", 50);
  p_regs->MEMM_RANSAC_PARAM.bits.MEMM_RANSAC_ITER_MAX = RANSAC_ITER_MAX;

  SET_REG_FROM_DB_PTR(MEMM_EVAL_PARAM1, _db_data, MEMM_STILL_HMGF_INL_THD);
  SET_REG_FROM_DB_PTR(MEMM_EVAL_PARAM1, _db_data, MEMM_RANSAC_HMGF_INL_THD);
  SET_REG_FROM_DB_PTR(MEMM_EVAL_PARAM2, _db_data, MEMM_REPEC_HMGF_INL_THD);

  SET_REG_FROM_DB_PTR(MEMM_CONF_PARAM1, _db_data, MEMM_CONF_INLIER_CNT_X0);
  SET_REG_FROM_DB_PTR(MEMM_CONF_PARAM1, _db_data, MEMM_CONF_INLIER_CNT_Y0);
  SET_REG_FROM_DB_PTR(MEMM_CONF_PARAM2, _db_data, MEMM_CONF_INLIER_CNT_SLOPE);
  SET_REG_FROM_DB_PTR(MEMM_CONF_PARAM3, _db_data, MEMM_CONF_INLIER_RTO_LX0);
  SET_REG_FROM_DB_PTR(MEMM_CONF_PARAM3, _db_data, MEMM_CONF_INLIER_RTO_LY0);
  SET_REG_FROM_DB_PTR(MEMM_CONF_PARAM4, _db_data, MEMM_CONF_INLIER_RTO_LSLOPE);
  SET_REG_FROM_DB_PTR(MEMM_CONF_PARAM5, _db_data, MEMM_CONF_INLIER_RTO_HX0);
  SET_REG_FROM_DB_PTR(MEMM_CONF_PARAM5, _db_data, MEMM_CONF_INLIER_RTO_HY0);
  SET_REG_FROM_DB_PTR(MEMM_CONF_PARAM6, _db_data, MEMM_CONF_INLIER_RTO_HSLOPE);

  SET_REG_FROM_DB_PTR(MEMM_INL_VAR_PARAM1, _db_data, MEMM_INL_VAR_X0);
  SET_REG_FROM_DB_PTR(MEMM_INL_VAR_PARAM1, _db_data, MEMM_INL_VAR_Y0);
  SET_REG_FROM_DB_PTR(MEMM_INL_VAR_PARAM2, _db_data, MEMM_INL_VAR_SLOPE);

  return 0;
}

template<class T>
void HwBlockMM<T>::applyDefaultReg(RegType* p_regs) {
  // TOP
  p_regs->MEMM_TOP.bits.MEMM_GYRO_MV_VALID = 1;
  p_regs->MEMM_TOP.bits.MEMM_GYRO_MV_TO_HMGF_EN = 1;
  p_regs->MEMM_TOP.bits.MEMM_INL_VAR_NONCONF_EN = 0;

  // GYRO
  p_regs->MEMM_GYRO_ANA.bits.MEMM_GYRO_STILL_THD = 2;
  p_regs->MEMM_GYRO_ANA.bits.MEMM_GYRO_MATCH_CLUSTER_THD = 16;

  // PARAM
  p_regs->MEMM_OR_PARAM1.bits.MEMM_ROUGH_OR_THD_Y0 = 1;
  p_regs->MEMM_OR_PARAM1.bits.MEMM_ROUGH_OR_THD_Y4 = 4;
  p_regs->MEMM_OR_PARAM1.bits.MEMM_ROUGH_OR_THD_Y8 = 6;
  p_regs->MEMM_OR_PARAM1.bits.MEMM_ROUGH_OR_THD_Y16 = 10;
  p_regs->MEMM_OR_PARAM2.bits.MEMM_ROUGH_OR_THD_Y32 = 10;
  p_regs->MEMM_OR_PARAM2.bits.MEMM_ROUGH_OR_THD_Y64 = 10;
  p_regs->MEMM_OR_PARAM2.bits.MEMM_FMB_BLK_LVL_THD = 48;
  p_regs->MEMM_OR_PARAM2.bits.MEMM_OR_MEAN_MV_VAR_MULTI = 24;

  p_regs->MEMM_RANSAC_PARAM.bits.MEMM_RANSAC_ITER_MAX = 20;

  p_regs->MEMM_EVAL_PARAM1.bits.MEMM_STILL_HMGF_INL_THD = 8;
  p_regs->MEMM_EVAL_PARAM1.bits.MEMM_RANSAC_HMGF_INL_THD = 8;
  p_regs->MEMM_EVAL_PARAM2.bits.MEMM_REPEC_HMGF_INL_THD = 12;

  p_regs->MEMM_CONF_PARAM1.bits.MEMM_CONF_INLIER_CNT_X0 = 16;
  p_regs->MEMM_CONF_PARAM1.bits.MEMM_CONF_INLIER_CNT_Y0 = 0;
  p_regs->MEMM_CONF_PARAM2.bits.MEMM_CONF_INLIER_CNT_SLOPE = 256;
  p_regs->MEMM_CONF_PARAM3.bits.MEMM_CONF_INLIER_RTO_LX0 = 128;
  p_regs->MEMM_CONF_PARAM3.bits.MEMM_CONF_INLIER_RTO_LY0 = 0;
  p_regs->MEMM_CONF_PARAM4.bits.MEMM_CONF_INLIER_RTO_LSLOPE = 57;
  p_regs->MEMM_CONF_PARAM5.bits.MEMM_CONF_INLIER_RTO_HX0 = 180;
  p_regs->MEMM_CONF_PARAM5.bits.MEMM_CONF_INLIER_RTO_HY0 = 0;
  p_regs->MEMM_CONF_PARAM6.bits.MEMM_CONF_INLIER_RTO_HSLOPE = 205;

  p_regs->MEMM_INL_VAR_PARAM1.bits.MEMM_INL_VAR_X0 = 31;
  p_regs->MEMM_INL_VAR_PARAM1.bits.MEMM_INL_VAR_Y0 = 0;
  p_regs->MEMM_INL_VAR_PARAM2.bits.MEMM_INL_VAR_SLOPE = 171;
  return;
}

// realize implementations
#if EN_MM_E1
template class HwBlockMM<img_mm_e1>;
#endif


};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
