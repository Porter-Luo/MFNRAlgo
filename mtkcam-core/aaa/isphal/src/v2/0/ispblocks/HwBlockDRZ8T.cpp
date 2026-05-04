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
#include <ispblocks/HwBlockDRZ8T.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockDRZ8T"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockDRZ8T<T>::HwBlockDRZ8T(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_DRZ8T);
}

template <class T>
int HwBlockDRZ8T<T>::decision(TuningBuffer* tuning_buf,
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

  int32_t forceEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.drz8t_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p2 DRZ8T
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_P1A) {
      // DRZ8T P1A

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZ8T_P1A;
      const bool info_valid = ctrl->all_pq_info.port_info[0].is_valid;

      if (is_enable_dbg || !info_valid)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZ8T_P1A",
        "adb(%d) info_valid(%d)",
        !is_enable_dbg, info_valid);
    }
    if (sub_gid == GroupType::SubGroupId_P1B) {
      // DRZ8T P1B

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZ8T_P1B;
      const bool info_valid = ctrl->all_pq_info.port_info[1].is_valid;

      if (is_enable_dbg || !info_valid)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZ8T_P1B",
        "adb(%d) info_valid(%d)",
        !is_enable_dbg, info_valid);
    }
  }

  return 0;
}

template <class T>
int HwBlockDRZ8T<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram DRZ8T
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
int HwBlockDRZ8T<T>::storeToLocal(TuningBuffer* tuning_buf,
                                    const void* db_data,
                                    const v1_0::IspBlockControl* ctrl,
                                    int sub_module_idx) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);
  const DBType* _db_data = static_cast<const DBType *>(db_data);
  SET_PARAM_FROM_DB_PTR(tbl_min, _db_data, DRZ8T_SW_TBL_MIN);
  SET_PARAM_FROM_DB_PTR(tbl_shift, _db_data, DRZ8T_SW_TBL_SHIFT);

  p_param->drz8t_c42_filt_dis = 1;

  return 0;
}

template<class T>
int HwBlockDRZ8T<T>::apply(TuningBuffer* tuning_buf,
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

  if (is_enable) {
    constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  }

  int32_t logEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.drz8t_apply_log", 0);
  if (logEnable) {
    MTKISPHAL_LOGD(
      "[%s] drz8t_debug is_enable(%d) "
      "tbl_min(%d)"
      "tbl_shift(%d)",
      __FUNCTION__, is_enable,
      p_param->tbl_min,
      p_param->tbl_shift);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
template class HwBlockDRZ8T<img_drz8t_p1a>;
template class HwBlockDRZ8T<img_drz8t_p1b>;



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
