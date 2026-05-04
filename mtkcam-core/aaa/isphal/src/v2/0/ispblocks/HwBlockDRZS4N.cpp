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
#include <ispblocks/HwBlockDRZS4N.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockDRZS4N"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockDRZS4N<T>::HwBlockDRZS4N(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_DRZS4N);
}

template <class T>
int HwBlockDRZS4N<T>::decision(TuningBuffer* tuning_buf,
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

  const bool is_enable_profile = true;

  int32_t forceEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.drzs4n_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p1 DRZS4N
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // DRZS4N R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZS4N_R1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZS4N_R1",
        "adb(%d) profile(%d)",
        !is_enable_dbg, is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R2) {
      // DRZS4N R2

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZS4N_R2;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZS4N_R2",
        "adb(%d) profile(%d)",
        !is_enable_dbg, is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R3) {
      // DRZS4N R3

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZS4N_R3;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZS4N_R3",
        "adb(%d) profile(%d)",
        !is_enable_dbg, is_enable_profile);
    }
  }

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || defined(ISP_HAL_MT6895)
#if SUPPORT_XTRAW == 1
  // decistion p2 DRZS4N
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // DRZS4N R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZS4N_T1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZS4N_T1",
        "adb(%d) profile(%d)",
        !is_enable_dbg, is_enable_profile);
    }
  }
#endif
#endif

  ctrl->module_nvram_group[myNameIdx] = EModuleDB_DRZS4N;

  return 0;
}

template <class T>
int HwBlockDRZS4N<T>::getNvram(TuningBuffer* tuning_buf,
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

  int ret = -1;

  // get Nvram DRZS4N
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
int HwBlockDRZS4N<T>::storeToLocal(TuningBuffer* tuning_buf,
                                   const void* db_data,
                                   const v1_0::IspBlockControl* ctrl,
                                   int sub_module_idx) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);
  const DBType* _db_data = static_cast<const DBType *>(db_data);

  SET_PARAM_FROM_DB_PTR(drzs4n_vert_tbl_sel, _db_data, DRZS4N_VERT_TBL_SEL);
  SET_PARAM_FROM_DB_PTR(drzs4n_hori_tbl_sel, _db_data, DRZS4N_HORI_TBL_SEL);

  return 0;
}

template<class T>
int HwBlockDRZS4N<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  int32_t logEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.drzs4n_apply_log", 0);
  if (logEnable) {
    MTKISPHAL_LOGD(
      "[%s] drzs4n_debug is_enable(%d) "
      "drzs4n_vert_tbl_sel(%d) "
      "drzs4n_hori_tbl_sel(%d)",
      __FUNCTION__, is_enable,
      p_param->drzs4n_vert_tbl_sel,
      p_param->drzs4n_hori_tbl_sel);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
template class HwBlockDRZS4N<cam_drzs4n_r1>;
template class HwBlockDRZS4N<cam_drzs4n_r2>;
template class HwBlockDRZS4N<cam_drzs4n_r3>;
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || defined(ISP_HAL_MT6895)
#if SUPPORT_XTRAW == 1
template class HwBlockDRZS4N<img_drzs4n_t1>;
#endif
#endif


};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
