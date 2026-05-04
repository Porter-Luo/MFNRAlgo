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
#define LOG_TAG "HwBlockDVP"
#include <ispblocks/HwBlockDVP.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockDVP<T>::HwBlockDVP(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_DVP);
}

template <class T>
int HwBlockDVP<T>::decision(TuningBuffer* /* tuning_buf */,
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

  const bool is_enable_profile =
      ctrl->function_control.test(F_TOP_DB_MODULE_DVP);

  // decistion p2 DVP
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    // DVP E1

    const bool is_enable_dbg = ctrl->debug_ctl_disable.bDVP_E1;

    if (is_enable_dbg || !is_enable_profile)
      BaseClass::setEnable(ctrl, false);
    else
      BaseClass::setEnable(ctrl, true);

    ctrl->module_nvram_group[myNameIdx] = EModuleDB_DVP;

    IMG_TOP_CONTROL_LOG_V4("DVP_E1", "adb(%d) profile(%d)", !is_enable_dbg,
                           is_enable_profile);
  }

  return 0;
}

template <class T>
int HwBlockDVP<T>::getNvram(TuningBuffer* tuning_buf,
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

  int ret = 0;

  // get Nvram DVP
  if (BaseClass::isEnable(ctrl)) {
    auto _provider = static_cast<TuningProviderType*>(provider);
    DBType db_data = {};
    auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                      sub_gid, ctrl);
    ret = storeToLocal(tuning_buf, &db_data, ctrl);
  }

  return ret;
}

template <class T>
int HwBlockDVP<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int /* sub_module_idx */) {
  if (db_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType*>(db_data);

  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL00, _db_data, DVP_c_dvp_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_asf_depth_mode);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_asf_recursive_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_asf_dv16b_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_wmf_f_rounds);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_hf_nb_rounds);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_hf_rounds);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_wmf_f_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_wmf_hf_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_wmf_rmv_dsty_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_asf_hf_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_asf_rmv_dsty_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_asf_rmv_mean_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CTRL04, _db_data, DVP_c_asf_crm_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_SRC_00, _db_data, DVP_c_main_eye_sel);
  SET_REG_FROM_DB_PTR(DVP_DVP_SRC_00, _db_data, DVP_c_y_only);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_00, _db_data, DVP_c_asf_arm_lr);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_00, _db_data, DVP_c_asf_arm_ud);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_00, _db_data, DVP_c_asf_thd_cbcr);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_00, _db_data, DVP_c_asf_thd_y);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_01, _db_data, DVP_c_rmv_mean_lut_3);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_01, _db_data, DVP_c_rmv_mean_lut_2);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_01, _db_data, DVP_c_rmv_mean_lut_1);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_01, _db_data, DVP_c_rmv_mean_lut_0);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_02, _db_data, DVP_c_rmv_mean_lut_7);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_02, _db_data, DVP_c_rmv_mean_lut_6);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_02, _db_data, DVP_c_rmv_mean_lut_5);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_02, _db_data, DVP_c_rmv_mean_lut_4);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_03, _db_data, DVP_c_rmv_dsty_lut_3);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_03, _db_data, DVP_c_rmv_dsty_lut_2);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_03, _db_data, DVP_c_rmv_dsty_lut_1);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_03, _db_data, DVP_c_rmv_dsty_lut_0);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_04, _db_data, DVP_c_rmv_dsty_lut_7);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_04, _db_data, DVP_c_rmv_dsty_lut_6);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_04, _db_data, DVP_c_rmv_dsty_lut_5);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_04, _db_data, DVP_c_rmv_dsty_lut_4);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_05, _db_data, DVP_c_hf_thd_r4);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_05, _db_data, DVP_c_hf_thd_r3);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_05, _db_data, DVP_c_hf_thd_r2);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_05, _db_data, DVP_c_hf_thd_r1);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_06, _db_data, DVP_c_hf_thd_r8);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_06, _db_data, DVP_c_hf_thd_r7);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_06, _db_data, DVP_c_hf_thd_r6);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_06, _db_data, DVP_c_hf_thd_r5);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_07, _db_data, DVP_c_hf_thd_r10);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_07, _db_data, DVP_c_hf_thd_r9);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_07, _db_data, DVP_c_hf_thd_thin);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_07, _db_data, DVP_c_hf_thin_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_08, _db_data, DVP_c_wmf_wgt_lut_3);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_08, _db_data, DVP_c_wmf_wgt_lut_2);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_08, _db_data, DVP_c_wmf_wgt_lut_1);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_08, _db_data, DVP_c_wmf_wgt_lut_0);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_09, _db_data, DVP_c_wmf_wgt_lut_7);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_09, _db_data, DVP_c_wmf_wgt_lut_6);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_09, _db_data, DVP_c_wmf_wgt_lut_5);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_09, _db_data, DVP_c_wmf_wgt_lut_4);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_10, _db_data, DVP_c_wmf_wgt_lut_11);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_10, _db_data, DVP_c_wmf_wgt_lut_10);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_10, _db_data, DVP_c_wmf_wgt_lut_9);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_10, _db_data, DVP_c_wmf_wgt_lut_8);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_11, _db_data, DVP_c_wmf_wgt_lut_15);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_11, _db_data, DVP_c_wmf_wgt_lut_14);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_11, _db_data, DVP_c_wmf_wgt_lut_13);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_11, _db_data, DVP_c_wmf_wgt_lut_12);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_12, _db_data, DVP_c_wmf_wgt_lut_19);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_12, _db_data, DVP_c_wmf_wgt_lut_18);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_12, _db_data, DVP_c_wmf_wgt_lut_17);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_12, _db_data, DVP_c_wmf_wgt_lut_16);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_13, _db_data, DVP_c_wmf_wgt_lut_23);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_13, _db_data, DVP_c_wmf_wgt_lut_22);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_13, _db_data, DVP_c_wmf_wgt_lut_21);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_13, _db_data, DVP_c_wmf_wgt_lut_20);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_14, _db_data, DVP_c_wmf_wgt_lut_24);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_15, _db_data, DVP_c_hf_mode_r10);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_15, _db_data, DVP_c_hf_mode_r9);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_15, _db_data, DVP_c_hf_mode_r8);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_15, _db_data, DVP_c_hf_mode_r7);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_15, _db_data, DVP_c_hf_mode_r6);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_15, _db_data, DVP_c_hf_mode_r5);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_15, _db_data, DVP_c_hf_mode_r4);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_15, _db_data, DVP_c_hf_mode_r3);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_15, _db_data, DVP_c_hf_mode_r2);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_15, _db_data, DVP_c_hf_mode_r1);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_16, _db_data,
                      DVP_c_crm_tpd_luma_mul_for_dy_th);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_16, _db_data,
                      DVP_c_crm_tpd_dy_th_lowerbound);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_16, _db_data,
                      DVP_c_crm_tpd_dx_mul_for_dydx_th);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_16, _db_data,
                      DVP_c_crm_tpd_dx_sft_for_dydx_th);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_16, _db_data, DVP_c_crm_tpd_tolerance_plane);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_16, _db_data, DVP_c_crm_tpd_pass_cnt_line);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_16, _db_data, DVP_c_crm_tpd_en);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_17, _db_data, DVP_c_wmf_rmv_dsty_lut_3);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_17, _db_data, DVP_c_wmf_rmv_dsty_lut_2);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_17, _db_data, DVP_c_wmf_rmv_dsty_lut_1);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_17, _db_data, DVP_c_wmf_rmv_dsty_lut_0);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_18, _db_data, DVP_c_wmf_rmv_dsty_lut_7);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_18, _db_data, DVP_c_wmf_rmv_dsty_lut_6);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_18, _db_data, DVP_c_wmf_rmv_dsty_lut_5);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_18, _db_data, DVP_c_wmf_rmv_dsty_lut_4);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_19, _db_data,
                      DVP_c_wmf_rmv_dsty_thin_ud_len);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_19, _db_data,
                      DVP_c_wmf_rmv_dsty_thin_lr_len);
  SET_REG_FROM_DB_PTR(DVP_DVP_CORE_19, _db_data, DVP_c_wmf_rmv_dsty_thin);
  return 0;
}

template <class T>
int HwBlockDVP<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  int32_t DB_logEnable = mtk::isphal::GET_PROP("vendor.isp.db_apply_log", 0);

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_DVP_E1
template class HwBlockDVP<img_dvp_e1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
