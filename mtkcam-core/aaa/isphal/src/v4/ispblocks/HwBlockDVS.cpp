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
#define LOG_TAG "HwBlockDVS"
#include <ispblocks/HwBlockDVS.h>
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
HwBlockDVS<T>::HwBlockDVS(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_DVS);
}

template <class T>
int HwBlockDVS<T>::decision(TuningBuffer* /* tuning_buf */,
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
      ctrl->function_control.test(F_TOP_DB_MODULE_DVS);

  // decistion p2 DVS
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    // DVS E1

    const bool is_enable_dbg = ctrl->debug_ctl_disable.bDVS_E1;

    if (is_enable_dbg || !is_enable_profile)
      BaseClass::setEnable(ctrl, false);
    else
      BaseClass::setEnable(ctrl, true);

    ctrl->module_nvram_group[myNameIdx] = EModuleDB_DVS;

    IMG_TOP_CONTROL_LOG_V4("DVS_E1", "adb(%d) profile(%d)", !is_enable_dbg,
                           is_enable_profile);
  }

  return 0;
}

template <class T>
int HwBlockDVS<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram DVS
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
int HwBlockDVS<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int /* sub_module_idx */) {
  if (db_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType*>(db_data);
  SET_REG_FROM_DB_PTR(DVS_DVS_CTRL00, _db_data, DVS_c_dvs_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_CTRL00, _db_data, DVS_c_dvs_occ_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_CTRL00, _db_data, DVS_c_sbf_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_00, _db_data, DVS_c_occ_hist_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_00, _db_data, DVS_c_main_eye_sel);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_00, _db_data, DVS_c_dv16b_mode);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_38, _db_data, DVS_c_dram_y_clip254_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_38, _db_data, DVS_c_l_gen_vmap_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_38, _db_data, DVS_c_l_gen_vmap_bnd_r);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_38, _db_data, DVS_c_l_gen_vmap_bnd_l);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_39, _db_data, DVS_c_l_gen_vmap_bnd_u);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_39, _db_data, DVS_c_l_gen_vmap_bnd_d);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_36, _db_data, DVS_c_r_gen_vmap_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_36, _db_data, DVS_c_r_gen_vmap_bnd_r);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_36, _db_data, DVS_c_r_gen_vmap_bnd_l);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_37, _db_data, DVS_c_r_gen_vmap_bnd_u);
  SET_REG_FROM_DB_PTR(DVS_DVS_SRC_37, _db_data, DVS_c_r_gen_vmap_bnd_d);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_00, _db_data, DVS_c_cost_type);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_00, _db_data, DVS_c_dual_brief_idx);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_00, _db_data, DVS_c_cost_slanted_mask_mode);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_00, _db_data, DVS_c_cost_color_thd);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_00, _db_data, DVS_c_dv_start_pos);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_00, _db_data, DVS_c_cand_num);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_01, _db_data, DVS_c_lut_cost_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_01, _db_data, DVS_c_lut_cost_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_01, _db_data, DVS_c_lut_cost_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_01, _db_data, DVS_c_lut_cost_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_02, _db_data, DVS_c_lut_cost_c07);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_02, _db_data, DVS_c_lut_cost_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_02, _db_data, DVS_c_lut_cost_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_02, _db_data, DVS_c_lut_cost_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_03, _db_data, DVS_c_lut_cost_c11);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_03, _db_data, DVS_c_lut_cost_c10);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_03, _db_data, DVS_c_lut_cost_c09);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_03, _db_data, DVS_c_lut_cost_c08);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_04, _db_data, DVS_c_grad_detect_th);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_04, _db_data, DVS_c_lut_cost_scale_d);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_04, _db_data, DVS_c_lut_cost_scale_s);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_05, _db_data, DVS_c_slanted_ft_cmp_wt_c2);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_05, _db_data, DVS_c_slanted_ft_cmp_wt_c1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_05, _db_data, DVS_c_slanted_ft_cmp_wt_c0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_06, _db_data, DVS_c_lut_conf_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_06, _db_data, DVS_c_lut_conf_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_06, _db_data, DVS_c_lut_conf_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_07, _db_data, DVS_c_lut_conf_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_07, _db_data, DVS_c_lut_conf_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_07, _db_data, DVS_c_lut_conf_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_07, _db_data, DVS_c_lut_conf_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_08, _db_data, DVS_c_autotune_conf_th);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_08, _db_data, DVS_c_fpd_damp_range);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_08, _db_data, DVS_c_fpd_th);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_08, _db_data, DVS_c_fpd_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_08, _db_data, DVS_c_rpd_damp_range);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_08, _db_data, DVS_c_rpd_th);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_08, _db_data, DVS_c_rpd_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_09, _db_data, DVS_c_lut_p1_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_09, _db_data, DVS_c_lut_p1_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_09, _db_data, DVS_c_lut_p1_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_10, _db_data, DVS_c_lut_p1_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_10, _db_data, DVS_c_lut_p1_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_10, _db_data, DVS_c_lut_p1_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_11, _db_data, DVS_c_lut_p1_c08);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_11, _db_data, DVS_c_lut_p1_c07);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_11, _db_data, DVS_c_lut_p1_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_12, _db_data, DVS_c_lut_p1_c11);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_12, _db_data, DVS_c_lut_p1_c10);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_12, _db_data, DVS_c_lut_p1_c09);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_13, _db_data, DVS_c_lut_p1_c14);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_13, _db_data, DVS_c_lut_p1_c13);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_13, _db_data, DVS_c_lut_p1_c12);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_14, _db_data, DVS_c_lut_p2_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_14, _db_data, DVS_c_lut_p2_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_14, _db_data, DVS_c_lut_p2_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_15, _db_data, DVS_c_lut_p2_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_15, _db_data, DVS_c_lut_p2_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_15, _db_data, DVS_c_lut_p2_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_16, _db_data, DVS_c_lut_p2_c08);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_16, _db_data, DVS_c_lut_p2_c07);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_16, _db_data, DVS_c_lut_p2_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_17, _db_data, DVS_c_lut_p2_c11);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_17, _db_data, DVS_c_lut_p2_c10);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_17, _db_data, DVS_c_lut_p2_c09);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_18, _db_data, DVS_c_lut_p2_c14);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_18, _db_data, DVS_c_lut_p2_c13);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_18, _db_data, DVS_c_lut_p2_c12);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_19, _db_data, DVS_c_lut_p3_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_19, _db_data, DVS_c_lut_p3_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_19, _db_data, DVS_c_lut_p3_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_20, _db_data, DVS_c_lut_p3_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_20, _db_data, DVS_c_lut_p3_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_20, _db_data, DVS_c_lut_p3_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_21, _db_data, DVS_c_lut_p3_c07);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_21, _db_data, DVS_c_lut_p3_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_22, _db_data, DVS_c_lut_p4_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_22, _db_data, DVS_c_lut_p4_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_22, _db_data, DVS_c_lut_p4_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_23, _db_data, DVS_c_lut_p4_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_23, _db_data, DVS_c_lut_p4_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_23, _db_data, DVS_c_lut_p4_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_24, _db_data, DVS_c_lut_p4_c07);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_24, _db_data, DVS_c_lut_p4_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_25, _db_data, DVS_c_wgt_dir_4);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_25, _db_data, DVS_c_wgt_dir_3);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_25, _db_data, DVS_c_wgt_dir_2);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_25, _db_data, DVS_c_wgt_dir_1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_25, _db_data, DVS_c_wgt_dir_0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_26, _db_data, DVS_c_apd_chk_ratio);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_26, _db_data, DVS_c_apd_th);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_26, _db_data, DVS_c_apd_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_26, _db_data, DVS_c_compress_2x_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_27, _db_data, DVS_c_pattern_for_p3);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_27, _db_data, DVS_c_conf_cost_diff);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_27, _db_data, DVS_c_p3_conf_thd);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_27, _db_data, DVS_c_p3_by_conf_pattern);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_27, _db_data, DVS_c_bypass_p3_thd);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_27, _db_data, DVS_c_conf_dv_diff);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_28, _db_data, DVS_c_blk_diff_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_28, _db_data, DVS_c_blk_diff_thd);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_28, _db_data, DVS_c_p4_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_28, _db_data, DVS_c_p4_clr_sft_bit);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_28, _db_data, DVS_c_p4_max_clr_sft_bit);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_28, _db_data, DVS_c_bypass_p4_thd);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_29, _db_data, DVS_c_lut_s_conf_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_29, _db_data, DVS_c_lut_s_conf_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_29, _db_data, DVS_c_lut_s_conf_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_29, _db_data, DVS_c_lut_s_conf_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_30, _db_data, DVS_c_lut_s_conf_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_30, _db_data, DVS_c_lut_s_conf_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_30, _db_data, DVS_c_lut_s_conf_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_31, _db_data,
                      DVS_c_lut_uq_mode_level_diff_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_31, _db_data,
                      DVS_c_lut_uq_mode_level_diff_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_31, _db_data,
                      DVS_c_lut_uq_mode_level_diff_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_31, _db_data,
                      DVS_c_lut_uq_mode_level_diff_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_31, _db_data,
                      DVS_c_lut_uq_mode_level_diff_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_31, _db_data,
                      DVS_c_lut_uq_mode_level_diff_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_31, _db_data,
                      DVS_c_lut_uq_mode_level_diff_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_32, _db_data,
                      DVS_c_lut_s_uq_mode_level_diff_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_32, _db_data,
                      DVS_c_lut_s_uq_mode_level_diff_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_32, _db_data,
                      DVS_c_lut_s_uq_mode_level_diff_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_32, _db_data,
                      DVS_c_lut_s_uq_mode_level_diff_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_32, _db_data,
                      DVS_c_lut_s_uq_mode_level_diff_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_32, _db_data,
                      DVS_c_lut_s_uq_mode_level_diff_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_32, _db_data,
                      DVS_c_lut_s_uq_mode_level_diff_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_33, _db_data, DVS_c_lut_uq_count_ratio_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_33, _db_data, DVS_c_lut_uq_count_ratio_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_33, _db_data, DVS_c_lut_uq_count_ratio_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_33, _db_data, DVS_c_lut_uq_count_ratio_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_34, _db_data, DVS_c_lut_uq_count_ratio_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_34, _db_data, DVS_c_lut_uq_count_ratio_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_34, _db_data, DVS_c_lut_uq_count_ratio_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_35, _db_data, DVS_c_lut_s_uq_count_ratio_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_35, _db_data, DVS_c_lut_s_uq_count_ratio_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_35, _db_data, DVS_c_lut_s_uq_count_ratio_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_35, _db_data, DVS_c_lut_s_uq_count_ratio_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_36, _db_data, DVS_c_lut_s_uq_count_ratio_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_36, _db_data, DVS_c_lut_s_uq_count_ratio_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_36, _db_data, DVS_c_lut_s_uq_count_ratio_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_37, _db_data, DVS_c_l_propagate_right_bound);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_37, _db_data, DVS_c_l_propagate_left_bound);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_37, _db_data, DVS_c_r_propagate_right_bound);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_37, _db_data, DVS_c_r_propagate_left_bound);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_38, _db_data, DVS_c_lut_blk_diff_c07);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_38, _db_data, DVS_c_lut_blk_diff_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_38, _db_data, DVS_c_lut_blk_diff_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_38, _db_data, DVS_c_lut_blk_diff_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_39, _db_data, DVS_c_lut_blk_diff_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_39, _db_data, DVS_c_lut_blk_diff_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_39, _db_data, DVS_c_lut_blk_diff_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_39, _db_data, DVS_c_lut_blk_diff_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_40, _db_data,
                      DVS_c_tpd_luma_mul_for_ada_dy_th_c1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_40, _db_data,
                      DVS_c_tpd_luma_mul_for_ada_dy_th_c0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_40, _db_data,
                      DVS_c_tpd_ada_dy_th_lowerbound_c1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_40, _db_data,
                      DVS_c_tpd_ada_dy_th_lowerbound_c0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_40, _db_data, DVS_c_tpd_dx_mul_for_dydx_th_c1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_40, _db_data, DVS_c_tpd_dx_mul_for_dydx_th_c0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_40, _db_data, DVS_c_tpd_opt_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_41, _db_data, DVS_c_tpd_tolerance_opt_c1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_41, _db_data, DVS_c_tpd_tolerance_opt_c0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_42, _db_data, DVS_c_lpf_l_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_42, _db_data, DVS_c_lpf_param_l_c4);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_42, _db_data, DVS_c_lpf_param_l_c3);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_42, _db_data, DVS_c_lpf_param_l_c2);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_42, _db_data, DVS_c_lpf_param_l_c1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_42, _db_data, DVS_c_lpf_param_l_c0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_43, _db_data, DVS_c_lpf_r_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_43, _db_data, DVS_c_lpf_param_r_c4);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_43, _db_data, DVS_c_lpf_param_r_c3);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_43, _db_data, DVS_c_lpf_param_r_c2);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_43, _db_data, DVS_c_lpf_param_r_c1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_43, _db_data, DVS_c_lpf_param_r_c0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_44, _db_data, DVS_c_lut_p0_c02);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_44, _db_data, DVS_c_lut_p0_c01);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_44, _db_data, DVS_c_lut_p0_c00);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_45, _db_data, DVS_c_lut_p0_c05);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_45, _db_data, DVS_c_lut_p0_c04);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_45, _db_data, DVS_c_lut_p0_c03);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_46, _db_data, DVS_c_lut_p0_c08);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_46, _db_data, DVS_c_lut_p0_c07);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_46, _db_data, DVS_c_lut_p0_c06);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_47, _db_data, DVS_c_lut_p0_c11);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_47, _db_data, DVS_c_lut_p0_c10);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_47, _db_data, DVS_c_lut_p0_c09);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_48, _db_data, DVS_c_lut_p0_c14);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_48, _db_data, DVS_c_lut_p0_c13);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_48, _db_data, DVS_c_lut_p0_c12);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_49, _db_data, DVS_c_ecc_mag_thre_l_3);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_49, _db_data, DVS_c_ecc_mag_thre_l_2);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_49, _db_data, DVS_c_ecc_mag_thre_l_1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_49, _db_data, DVS_c_ecc_mag_thre_l_0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_50, _db_data, DVS_c_ecc_mag_thre_l_7);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_50, _db_data, DVS_c_ecc_mag_thre_l_6);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_50, _db_data, DVS_c_ecc_mag_thre_l_5);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_50, _db_data, DVS_c_ecc_mag_thre_l_4);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_51, _db_data, DVS_c_ecc_mag_thre_r_3);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_51, _db_data, DVS_c_ecc_mag_thre_r_2);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_51, _db_data, DVS_c_ecc_mag_thre_r_1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_51, _db_data, DVS_c_ecc_mag_thre_r_0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_52, _db_data, DVS_c_ecc_mag_thre_r_7);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_52, _db_data, DVS_c_ecc_mag_thre_r_6);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_52, _db_data, DVS_c_ecc_mag_thre_r_5);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_52, _db_data, DVS_c_ecc_mag_thre_r_4);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_53, _db_data, DVS_c_ecc_txt_thre_l_3);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_53, _db_data, DVS_c_ecc_txt_thre_l_2);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_53, _db_data, DVS_c_ecc_txt_thre_l_1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_53, _db_data, DVS_c_ecc_txt_thre_l_0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_54, _db_data, DVS_c_ecc_txt_thre_l_7);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_54, _db_data, DVS_c_ecc_txt_thre_l_6);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_54, _db_data, DVS_c_ecc_txt_thre_l_5);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_54, _db_data, DVS_c_ecc_txt_thre_l_4);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_55, _db_data, DVS_c_ecc_txt_thre_r_3);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_55, _db_data, DVS_c_ecc_txt_thre_r_2);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_55, _db_data, DVS_c_ecc_txt_thre_r_1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_55, _db_data, DVS_c_ecc_txt_thre_r_0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_56, _db_data, DVS_c_ecc_txt_thre_r_7);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_56, _db_data, DVS_c_ecc_txt_thre_r_6);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_56, _db_data, DVS_c_ecc_txt_thre_r_5);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_56, _db_data, DVS_c_ecc_txt_thre_r_4);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_57, _db_data, DVS_c_ecc_cost_scale_4);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_57, _db_data, DVS_c_ecc_cost_scale_3);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_57, _db_data, DVS_c_ecc_cost_scale_2);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_57, _db_data, DVS_c_ecc_cost_scale_1);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_57, _db_data, DVS_c_ecc_cost_scale_0);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_58, _db_data, DVS_c_ecc_cost_scale_8);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_58, _db_data, DVS_c_ecc_cost_scale_7);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_58, _db_data, DVS_c_ecc_cost_scale_6);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_58, _db_data, DVS_c_ecc_cost_scale_5);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_59, _db_data, DVS_c_ecc_ang_bin_mode);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_59, _db_data, DVS_c_ecc_disp_max);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_59, _db_data, DVS_c_ecc_txt_core_thre);
  SET_REG_FROM_DB_PTR(DVS_DVS_ME_59, _db_data, DVS_c_ecc_cost_bld_wgt);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_0, _db_data, DVS_c_owc_upd_uq_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_0, _db_data, DVS_c_owc_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_0, _db_data, DVS_c_owc_tlr_thr);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_1, _db_data, DVS_c_ohf_upd_uq_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_1, _db_data, DVS_c_ohf_uq_value);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_1, _db_data, DVS_c_ohf_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_1, _db_data, DVS_c_ohf_tlr_thr);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_2, _db_data, DVS_c_lrc_thr);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_2, _db_data, DVS_c_lrc_thr_ng);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_2, _db_data, DVS_c_lrc_upd_uq_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_3, _db_data, DVS_c_depth_before_sbf);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_3, _db_data, DVS_c_occ_dv_remapping);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_3, _db_data, DVS_c_sbf_thr);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_3, _db_data, DVS_c_sbf_v_size_mode);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_3, _db_data, DVS_c_sbf_h_size_mode);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_4, _db_data, DVS_c_occ_flag_debug);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_4, _db_data, DVS_c_occ_dv_offset);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_4, _db_data, DVS_c_occ_dv_lsb_sft);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_4, _db_data, DVS_c_occ_dv_min_uq_thr);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_5, _db_data, DVS_c_dv_conf_google_fmt_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_5, _db_data, DVS_c_dv_conf_fmt);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_5, _db_data, DVS_c_fx_baseline);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_10, _db_data, DVS_c_ohf_small_dif_thr);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_10, _db_data, DVS_c_ohf_thin_det_thr);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_10, _db_data, DVS_c_ohf_thin_det_width);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_11, _db_data, DVS_c_ups_weight_mode);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_11, _db_data, DVS_c_ups_bld_step);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_11, _db_data, DVS_c_ups_bld_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_11, _db_data, DVS_c_ups_dv_thr);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_12, _db_data, DVS_c_edge_thr);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_PQ_12, _db_data, DVS_c_edge_en);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST0, _db_data, DVS_c_dvs_occ_conf_valid_th);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST1, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei00);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST1, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei01);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST1, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei02);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST1, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei03);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST2, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei04);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST2, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei05);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST2, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei06);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST2, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei07);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST3, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei08);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST3, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei09);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST3, _db_data,
                      DVS_c_dvs_occ_lut_hist_wei10);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST18, _db_data,
                      DVS_c_dvs_occ_lut_bin_ctrl_pt0);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST18, _db_data,
                      DVS_c_dvs_occ_lut_bin_ctrl_pt1);
  SET_REG_FROM_DB_PTR(DVS_DVS_OCC_HIST18, _db_data,
                      DVS_c_dvs_occ_lut_bin_ctrl_pt2);

  return 0;
}

template <class T>
int HwBlockDVS<T>::apply(TuningBuffer* tuning_buf,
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
#if EN_DVS_E1
template class HwBlockDVS<img_dvs_e1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
