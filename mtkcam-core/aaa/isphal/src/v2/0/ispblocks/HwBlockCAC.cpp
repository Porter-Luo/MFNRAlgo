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
#include <ispblocks/HwBlockCAC.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockCAC"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockCAC<T>::HwBlockCAC(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_CAC);
}

template <class T>
int HwBlockCAC<T>::decision(TuningBuffer* tuning_buf,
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

  int ispFunctionCAC = F_TOP_DB_MODULE_CAC_R1;
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ispFunctionCAC = F_TOP_DB_MODULE_CAC_R1;
#ifndef TRAW_WO_RAW_MOD
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    ispFunctionCAC = F_TOP_DB_MODULE_CAC_T1;
#endif
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionCAC);

  // decistion p1 CAC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // CAC R1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bCAC_R1;

      if (is_enable_dbg || !is_enable_profile ||
        !ctrl->base_3a->cac_info.cac_enable)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("CAC_R1", "adb(%d) profile(%d) cac_ready(%d)",
        !is_enable_dbg, is_enable_profile, ctrl->base_3a->cac_info.cac_enable);
    }
  }

  // decistion p2 CAC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
#ifndef TRAW_WO_RAW_MOD
      // CAC T1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bCAC_T1;

      if (is_enable_dbg || !is_enable_profile ||
        !ctrl->base_3a->cac_info.cac_enable)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("CAC_T1", "adb(%d) profile(%d) cac_ready(%d)",
        !is_enable_dbg, is_enable_profile, ctrl->base_3a->cac_info.cac_enable);
#endif
    }
  }

  return 0;
}

template <class T>
int HwBlockCAC<T>::getNvram(TuningBuffer* tuning_buf,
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

  int ret = 0;

  // Only set metabuf for CAC_T1, CAC_R1 was set in 3A
  if (BaseClass::isEnable(ctrl) && (sub_gid == GroupType::SubGroupId_T1)) {
    ret = storeToLocal(tuning_buf, nullptr, ctrl);
  }

  return ret;
}

template <class T>
int HwBlockCAC<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* /* nvram_data */,
                                const v1_0::IspBlockControl* ctrl,
                                int /* sub_module_idx */) {
  if (ctrl == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_params = BaseClass::getParam(tuning_buf);

  memcpy(p_regs, ctrl->base_3a->cac_info.cac_reg, sizeof(RegType));
  p_params->x_size = ctrl->base_3a->cac_info.x_size;
  p_params->y_size = ctrl->base_3a->cac_info.y_size;
  p_params->stride = ctrl->base_3a->cac_info.stride;
  memcpy(p_params->table, ctrl->base_cac_table, ctrl->cac_table_size);

  return 0;
}

template<class T>
int HwBlockCAC<T>::apply(TuningBuffer* tuning_buf,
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

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  // dump cac data
  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    ParamType* p_params = BaseClass::getParam(tuning_buf);
    NSCam::TuningUtils::eModule e_dump_module =
        NSCam::TuningUtils::eModule::kCAC;
    if (sub_gid == GroupType::SubGroupId_R1) {
      ndd->submit_request(ctrl->base->rNdd_info.ndd_category,
                          e_dump_module,
                          ctrl->base->rNdd_info.ndd_data,
                          reinterpret_cast<void*>(p_params->table),
                          MTK_CAM_CACI_TABLE_SIZE);
    } else if (sub_gid == GroupType::SubGroupId_T1) {
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          e_dump_module,
                          ctrl->base_imgsys->rNdd_info.ndd_data,
                          reinterpret_cast<void*>(p_params->table),
                          MTK_CAM_CACI_TABLE_SIZE);
    }
  }

  // Only set metabuf for CAC_T1, CAC_R1 was set in 3A
  if (sub_gid == GroupType::SubGroupId_T1) {
    return BaseClass::apply(tuning_buf, ctrl);
  } else {
    return 0;
  }
}


// realize implementations
template class HwBlockCAC<cam_cac_r1>;
#ifndef TRAW_WO_RAW_MOD
template class HwBlockCAC<img_cac_t1>;
#endif
};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
