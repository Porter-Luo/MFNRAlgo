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
#include <ispblocks/HwBlockRZH4N6T.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockRZH4N6T"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockRZH4N6T<T>::HwBlockRZH4N6T(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_RZH4N6T);
}

template <class T>
int HwBlockRZH4N6T<T>::decision(TuningBuffer* tuning_buf,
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
    mtk::isphal::GET_PROP("vendor.debug.isp.rzh4n6t_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p2 RZH4N6T
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_P1A) {
      // RZH4N6T P1A

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bRZH4N6T_P1A;
      const bool info_valid = ctrl->all_pq_info.port_info[0].is_valid;

      if (is_enable_dbg || !info_valid)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("RZH4N6T_P1A",
        "adb(%d) info_valid(%d)",
        !is_enable_dbg, info_valid);
    }
    if (sub_gid == GroupType::SubGroupId_P1B) {
      // RZH4N6T P1B

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bRZH4N6T_P1B;
      const bool info_valid = ctrl->all_pq_info.port_info[1].is_valid;

      if (is_enable_dbg || !info_valid)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("RZH4N6T_P1B",
        "adb(%d) info_valid(%d)",
        !is_enable_dbg, info_valid);
    }
  }

  return 0;
}

template <class T>
int HwBlockRZH4N6T<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram RZH4N6T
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
int HwBlockRZH4N6T<T>::storeToLocal(TuningBuffer* tuning_buf,
                                    const void* db_data,
                                    const v1_0::IspBlockControl* ctrl,
                                    int sub_module_idx) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);
  const DBType* _db_data = static_cast<const DBType *>(db_data);

  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_TAP_ADAPT, _db_data,
                      RZH4N6T_RSZ_TAP_ADAPT_SLOPE);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_TAP_ADAPT, _db_data,
                      RZH4N6T_RSZ_TAP_ADAPT_FALLBACK_RATIO);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_TAP_ADAPT, _db_data,
                      RZH4N6T_RSZ_TAP_ADAPT_VAR_CORING);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_TAP_ADAPT, _db_data,
                      RZH4N6T_RSZ_TAP_ADAPT_DC_CORING);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_TAP_ADAPT, _db_data,
                      RZH4N6T_RSZ_TAP_ADAPT_EDGE_THR);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_SOFTCLIP, _db_data,
                      RZH4N6T_RSZ_IBSE_TBL_IDX_MID);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_SOFTCLIP, _db_data,
                      RZH4N6T_RSZ_IBSE_GAIN_MID);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_SOFTCLIP, _db_data,
                      RZH4N6T_RSZ_IBSE_CLIP_THR);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_SOFTCLIP, _db_data,
                      RZH4N6T_RSZ_IBSE_CLIP_RATIO);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_1, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P48);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_1, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P32);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_1, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P16);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_1, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P0);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_2, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P112);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_2, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P96);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_2, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P80);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_2, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P64);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_3, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P176);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_3, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P160);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_3, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P144);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_3, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P128);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_4, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P240);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_4, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P224);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_4, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P208);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_4, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P192);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_5, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_ALPHA);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_YLEVEL_5, _db_data,
                      RZH4N6T_RSZ_IBSE_YLEVEL_P256);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_GAINCONTROL_1, _db_data,
                      RZH4N6T_RSZ_IBSE_GAINCONTROL_GAIN);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_GAINCONTROL_1, _db_data,
                      RZH4N6T_RSZ_IBSE_GAINCONTROL_CORING_VALUE);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_GAINCONTROL_1, _db_data,
                      RZH4N6T_RSZ_IBSE_GAINCONTROL_CORING_THR);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_GAINCONTROL_1, _db_data,
                      RZH4N6T_RSZ_IBSE_GAINCONTROL_CORING_ZERO);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_GAINCONTROL_2, _db_data,
                      RZH4N6T_RSZ_IBSE_GAINCONTROL_SOFTLIMIT_RATIO);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_GAINCONTROL_2, _db_data,
                      RZH4N6T_RSZ_IBSE_GAINCONTROL_BOUND);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_GAINCONTROL_2, _db_data,
                      RZH4N6T_RSZ_IBSE_GAINCONTROL_LIMIT);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_IBSE_GAINCONTROL_2, _db_data,
                      RZH4N6T_RSZ_IBSE_GAINCONTROL_SOFTCORING_GAIN);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_1, _db_data,
                      RZH4N6T_RSZ_ETC_SWITCH_BLEND_W2);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_1, _db_data,
                      RZH4N6T_RSZ_ETC_SWITCH_BLEND_W1);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_1, _db_data,
                      RZH4N6T_RSZ_ETC_SWITCH_SIM_VALUE);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_1, _db_data,
                      RZH4N6T_RSZ_ETC_SWITCH_CURRENT_THR);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_2, _db_data,
                      RZH4N6T_RSZ_ETC_SWITCH_DIFF_BOUND);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_2, _db_data,
                      RZH4N6T_RSZ_ETC_SWITCH_DIFF_THR);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_2, _db_data,
                      RZH4N6T_RSZ_ETC_SWITCH_DIFF_ZERO);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_SHIFT_GAIN);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_SHIFT_MAX);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_BOUND);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_THR);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTCORING_GAIN);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_GAINCONTROL_THR);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BASE);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_GAINCONTROL_ZERO);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_GAINCONTROL_CORING_VALUE);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_GAINCONTROL_GAIN);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTCORING_VALUE);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTRATIO);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BOUND);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3, _db_data,
                      RZH4N6T_RSZ_ETC_RING_CTRL_GAINCONTROL_LIMIT);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1,
                      _db_data,
                      RZH4N6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTCORING_GAIN);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1,
                      _db_data,
                      RZH4N6T_RSZ_ETC_SIM_PROT_GAINCONTROL_THR);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1,
                      _db_data,
                      RZH4N6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BASE);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1,
                      _db_data,
                      RZH4N6T_RSZ_ETC_SIM_PROT_GAINCONTROL_ZERO);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2,
                      _db_data,
                      RZH4N6T_RSZ_ETC_SIM_PROT_GAINCONTROL_CORING_VALUE);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2,
                      _db_data,
                      RZH4N6T_RSZ_ETC_SIM_PROT_GAINCONTROL_GAIN);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2,
                      _db_data,
                      RZH4N6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTCORING_VALUE);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3,
                      _db_data,
                      RZH4N6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTRATIO);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3,
                      _db_data,
                      RZH4N6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BOUND);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3,
                      _db_data,
                      RZH4N6T_RSZ_ETC_SIM_PROT_GAINCONTROL_LIMIT);
  SET_REG_FROM_DB_PTR(RZH4N6T_RSZ_ETC_BLEND,  _db_data,
                      RZH4N6T_RSZ_ETC_BLEND);

  // For SW setting
  // RSZ ETC CONTROL
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_etc_chroma_curve_select, _db_data,
                        RZH4N6T_RSZ_ETC_CHROMA_CURVE_SELECT);
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_etc_luma_curve_select, _db_data,
                        RZH4N6T_RSZ_ETC_LUMA_CURVE_SELECT);
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_etc_sim_prot_blend_mode, _db_data,
                        RZH4N6T_RSZ_ETC_SIM_PROT_BLEND_MODE);
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_etc_sim_prot_en, _db_data,
                        RZH4N6T_RSZ_ETC_SIM_PROT_EN);
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_etc_ring_ctrl_en, _db_data,
                        RZH4N6T_RSZ_ETC_RING_CTRL_EN);
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_etc_switch_max_min_en, _db_data,
                        RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_EN);
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_etc_chroma_en, _db_data,
                        RZH4N6T_RSZ_ETC_CHROMA_EN);
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_signal_enhance_mode, _db_data,
                        RZH4N6T_RSZ_SIGNAL_ENHANCE_MODE);

  // RSZ CONTROL 2
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_tap_adapt_en, _db_data,
                        RZH4N6T_RSZ_TAP_ADAPT_EN);
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_ibse_ylevel_en, _db_data,
                        RZH4N6T_RSZ_IBSE_YLEVEL_EN);
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_ibse_clip_en, _db_data,
                        RZH4N6T_RSZ_IBSE_CLIP_EN);
  SET_PARAM_FROM_DB_PTR(rzh4n6t_rsz_ibse_en, _db_data,
                        RZH4N6T_RSZ_IBSE_EN);

  // default & ITUNE
  p_param->rzh4n6t_rsz_c42_interp_en = 0;
  p_param->rzh4n6t_rsz_c42_odd2even_mode = 0;
  p_param->rzh4n6t_rsz_power_saving = 0;
  p_param->rzh4n6t_rsz_demo_en = 0;
  p_param->rzh4n6t_itune_default_up_table = 9;
  p_param->rzh4n6t_itune_default_down_table = 17;
  p_param->rzh4n6t_itune_switch_ratio_6_4n = 1;
  p_param->rzh4n6t_itune_switch_ratio_4n_n = 24;

  return 0;
}

template<class T>
int HwBlockRZH4N6T<T>::apply(TuningBuffer* tuning_buf,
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

    uint32_t ClearZoom_Ratio = (sub_gid == GroupType::SubGroupId_P1A)?
      ctrl->all_pq_info.port_info[0].ratio:
      ctrl->all_pq_info.port_info[1].ratio;

    if (ClearZoom_Ratio < 100) {  // ratio < 100
      p_param->rzh4n6t_rsz_ibse_en = 0;
      p_param->rzh4n6t_rsz_tap_adapt_en = 0;
      p_param->rzh4n6t_rsz_signal_enhance_mode = 0;
    }
  }

  int32_t logEnable =
    mtk::isphal::GET_PROP("vendor.debug.isp.rzh4n6t_apply_log", 0);
  if (logEnable) {
    MTKISPHAL_LOGD(
      "[%s] rzh4n6t_debug is_enable(%d) "
      "RZH4N6T_RSZ_TAP_ADAPT(0x%08x) "
      "RZH4N6T_RSZ_IBSE_SOFTCLIP(0x%08x) "
      "RZH4N6T_RSZ_IBSE_YLEVEL_1(0x%08x) "
      "RZH4N6T_RSZ_IBSE_YLEVEL_2(0x%08x) "
      "RZH4N6T_RSZ_IBSE_YLEVEL_3(0x%08x) "
      "RZH4N6T_RSZ_IBSE_YLEVEL_4(0x%08x) "
      "RZH4N6T_RSZ_IBSE_YLEVEL_5(0x%08x) "
      "RZH4N6T_RSZ_IBSE_GAINCONTROL_1(0x%08x) "
      "RZH4N6T_RSZ_IBSE_GAINCONTROL_2(0x%08x) "
      "RZH4N6T_RSZ_ETC_CONTROL(0x%08x) "
      "RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_1(0x%08x) "
      "RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_2(0x%08x) "
      "RZH4N6T_RSZ_ETC_RING_CONTROL(0x%08x) "
      "RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1(0x%08x) "
      "RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2(0x%08x) "
      "RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3(0x%08x) "
      "RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1(0x%08x) "
      "RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2(0x%08x) "
      "RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3(0x%08x) "
      "RZH4N6T_RSZ_ETC_BLEND(0x%08x) "
      "rzh4n6t_rsz_etc_chroma_curve_select(%d) "
      "rzh4n6t_rsz_etc_luma_curve_select(%d) "
      "rzh4n6t_rsz_etc_sim_prot_blend_mode(%d) "
      "rzh4n6t_rsz_etc_sim_prot_en(%d) "
      "rzh4n6t_rsz_etc_ring_ctrl_en(%d) "
      "rzh4n6t_rsz_etc_switch_max_min_en(%d) "
      "rzh4n6t_rsz_etc_chroma_en(%d) "
      "rzh4n6t_rsz_signal_enhance_mode(%d) "
      "rzh4n6t_rsz_tap_adapt_en(%d) "
      "rzh4n6t_rsz_ibse_ylevel_en(%d) "
      "rzh4n6t_rsz_ibse_clip_en(%d) "
      "rzh4n6t_rsz_ibse_en(%d)",
      __FUNCTION__, is_enable,
      p_regs->RZH4N6T_RSZ_TAP_ADAPT.val,
      p_regs->RZH4N6T_RSZ_IBSE_SOFTCLIP.val,
      p_regs->RZH4N6T_RSZ_IBSE_YLEVEL_1.val,
      p_regs->RZH4N6T_RSZ_IBSE_YLEVEL_2.val,
      p_regs->RZH4N6T_RSZ_IBSE_YLEVEL_3.val,
      p_regs->RZH4N6T_RSZ_IBSE_YLEVEL_4.val,
      p_regs->RZH4N6T_RSZ_IBSE_YLEVEL_5.val,
      p_regs->RZH4N6T_RSZ_IBSE_GAINCONTROL_1.val,
      p_regs->RZH4N6T_RSZ_IBSE_GAINCONTROL_2.val,
      p_regs->RZH4N6T_RSZ_ETC_CONTROL.val,
      p_regs->RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_1.val,
      p_regs->RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_2.val,
      p_regs->RZH4N6T_RSZ_ETC_RING_CONTROL.val,
      p_regs->RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1.val,
      p_regs->RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2.val,
      p_regs->RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3.val,
      p_regs->RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1.val,
      p_regs->RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2.val,
      p_regs->RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3.val,
      p_regs->RZH4N6T_RSZ_ETC_BLEND.val,
      p_param->rzh4n6t_rsz_etc_chroma_curve_select,
      p_param->rzh4n6t_rsz_etc_luma_curve_select,
      p_param->rzh4n6t_rsz_etc_sim_prot_blend_mode,
      p_param->rzh4n6t_rsz_etc_sim_prot_en,
      p_param->rzh4n6t_rsz_etc_ring_ctrl_en,
      p_param->rzh4n6t_rsz_etc_switch_max_min_en,
      p_param->rzh4n6t_rsz_etc_chroma_en,
      p_param->rzh4n6t_rsz_signal_enhance_mode,
      p_param->rzh4n6t_rsz_tap_adapt_en,
      p_param->rzh4n6t_rsz_ibse_ylevel_en,
      p_param->rzh4n6t_rsz_ibse_clip_en,
      p_param->rzh4n6t_rsz_ibse_en);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
template class HwBlockRZH4N6T<img_rzh4n6t_p1a>;
template class HwBlockRZH4N6T<img_rzh4n6t_p1b>;



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
