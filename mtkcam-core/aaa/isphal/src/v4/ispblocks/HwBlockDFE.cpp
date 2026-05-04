/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 *
 * MediaTek Inc. (C) 2022. All rights reserved.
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
#define LOG_TAG "HwBlockDFE"
#include <ispblocks/HwBlockDFE.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockDFE<T>::HwBlockDFE(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_DFE);
}

template <class T>
int HwBlockDFE<T>::decision(TuningBuffer* /* tuning_buf */,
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

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // TRAW tuning enable
      const bool is_enable_profile = true;
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDFE_T1;
      if (is_enable_dbg || (!is_enable_profile))
        BaseClass::setEnable(ctrl,  false);
      else
        BaseClass::setEnable(ctrl,  true);
      IMG_TOP_CONTROL_LOG_V4("DFE_T1", "adb(%d) profile(%d)", !is_enable_dbg,
                              is_enable_profile);
    }
  }

  ctrl->module_nvram_group[myNameIdx] = EModuleDB_DFE;
  return 0;
}

template <class T>
int HwBlockDFE<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram DFE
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
int HwBlockDFE<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int /* sub_module_idx */) {
  if (db_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType*>(db_data);

  SET_REG_FROM_DB_PTR(DFE_FE_CTRL1, _db_data, DFE_MODE);
  SET_REG_FROM_DB_PTR(DFE_FE_CTRL1, _db_data, DFE_PARAM);
  SET_REG_FROM_DB_PTR(DFE_FE_CTRL1, _db_data, DFE_FLT_EN);
  SET_REG_FROM_DB_PTR(DFE_FE_CTRL1, _db_data, DFE_TH_G);
  SET_REG_FROM_DB_PTR(DFE_FE_CTRL1, _db_data, DFE_TH_C);
  SET_REG_FROM_DB_PTR(DFE_FE_CTRL1, _db_data, DFE_DSCR_SBIT);

  return 0;
}

template<class T>
int HwBlockDFE<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  const bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  const bool is_enable = BaseClass::isEnable(ctrl);

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO&
    rMapping_Info_with_sys_info =
      (e_stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl->base->rMapping_Info_with_sys_info
          : ctrl->base_imgsys->rMapping_Info_with_sys_info;

  if ((rMapping_Info_with_sys_info.mapping_info.eStage ==
         NSIspTuning::EStage_TR_FE1_M) ||
      (rMapping_Info_with_sys_info.mapping_info.eStage ==
         NSIspTuning::EStage_TR_FE1_S)) {
    p_regs->DFE_FE_CTRL1.bits.DFE_MODE = 1;
  } else if ((rMapping_Info_with_sys_info.mapping_info.eStage ==
                NSIspTuning::EStage_TR_FE2_M) ||
             (rMapping_Info_with_sys_info.mapping_info.eStage ==
                NSIspTuning::EStage_TR_FE2_S)) {
    p_regs->DFE_FE_CTRL1.bits.DFE_MODE = 2;
  }

  BaseClass::setTopEnable(is_enable, tuning_buf);

  int32_t DB_logEnable =
    mtk::isphal::GET_PROP("vendor.isp.db_apply_log", 0);

  if (DB_logEnable) {
    HAL_LLD1(
      "DFE reg "
      "DFE_FE_CTRL1(0x%08x) ",
      p_regs->DFE_FE_CTRL1.val);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_DFE_T1
template class HwBlockDFE<img_dfe_t1>;
#endif


};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
