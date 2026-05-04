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
#define LOG_TAG "HwBlockME"
#include <ispblocks/HwBlockME.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#include <ic_gyro_mgr/ic_gyro_mgr.h>
#include <me_mgr/me_mgr.h>

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockME<T>::HwBlockME(const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_ME);
}

template <class T>
int HwBlockME<T>::decision(TuningBuffer* /* tuning_buf */,
                           v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  const bool is_enable_profile =
      ctrl->function_control.test(F_TOP_DB_MODULE_ME);

  const bool is_enable_dbg = ctrl->debug_ctl_disable.bME_E1;

  if (is_enable_dbg || !is_enable_profile)
    BaseClass::setEnable(ctrl, false);
  else
    BaseClass::setEnable(ctrl, true);

  IMG_TOP_CONTROL_LOG_V4("ME_E1", "adb(%d) profile(%d)", !is_enable_dbg,
                         is_enable_profile);

  return 0;
}

template <class T>
int HwBlockME<T>::getNvram(TuningBuffer* tuning_buf,
                           v1::ITuningDataProvider* provider,
                           v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "e_stage: %d", e_stage);
  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "sub_gid: %d", sub_gid);
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "isEnable: %d",
              BaseClass::isEnable(ctrl));

  int ret = -1;
  // get Nvram ME
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);
    int err = 0;

    auto pMeMgr = MeMgr::getInstance(BaseClass::getSensorIdx());

    // fetch NVRAM data
    HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "ME use DB");
    DBType db_data = {};
    err = _provider->readData<GroupType, DBType>(&db_data, e_stage, sub_gid,
                                                 ctrl);
    if (err != 0) {
      HAL_LLE1("read tuning data return error=0x%x", err);
      return err;
    }
    DBType_CFG_BI db_data_cfg_bi = {};
    err = _provider->readData<GroupType_CFG_BI, DBType_CFG_BI>(
        &db_data_cfg_bi, e_stage, sub_gid, ctrl);
    if (err != 0) {
      HAL_LLE1("read tuning data return error=0x%x", err);
      return err;
    }
    DBType_CFG_BS db_data_cfg_bs = {};
    err = _provider->readData<GroupType_CFG_BS, DBType_CFG_BS>(
        &db_data_cfg_bs, e_stage, sub_gid, ctrl);
    if (err != 0) {
      HAL_LLE1("read tuning data return error=0x%x", err);
      return err;
    }

    DBType_IC_GYRO db_data_ic_gyro = {};
    err = _provider->readData<GroupType_IC_GYRO, DBType_IC_GYRO>(
        &db_data_ic_gyro, e_stage, sub_gid, ctrl);
    if (err != 0) {
      HAL_LLE1("read tuning data return error=0x%x", err);
      return err;
    }

    SW_TOP_CONTROL_DATA_FW_ME swtopControlME = {};
    _provider->readDataForFeature(
        reinterpret_cast<void*>(&swtopControlME),
        sizeof(SW_TOP_CONTROL_DATA_FW_ME),
        NSIspTuning::F_SW_TOP_DB_MODULE_fw_me,
        ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info);
    HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                "F_SW_TOP_DB_num(%d), val(%d)(%d)(%d)(%d)(%d)",
                NSIspTuning::F_SW_TOP_DB_MODULE_fw_tsf,
                swtopControlME.FWME_CACHE_PROTECTION_EN,
                swtopControlME.FWME_CACHE_PROTECTION_TMP_SMT_EN,
                swtopControlME.FWME_MVS_CACHE_COST_L0_THD,
                swtopControlME.FWME_MVS_CACHE_COST_L1_THD,
                swtopControlME.FWME_MVP_CACHE_COST_THD);

    std::shared_ptr<IcGyroMgr> pIcGyroMgr = IcGyroMgr::getInstance(
        BaseClass::getSensorIdx(), BaseClass::getUserId());
    {
      ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                        "fwAlgocalculateICGYRO", 1000, 2000,
                                        "HalISP_ICGYRO", IS_BUILD_USER);
      pIcGyroMgr->fwAlgocalculateICGYRO(ctrl, db_data_ic_gyro);
    }

    {
      ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                        "fwAlgocalculateME", 1000, 2000,
                                        "HalISP_ME", IS_BUILD_USER);
      ISP_HW_ME_T hw_tuning_reg = {};

      pMeMgr->fwAlgoCalculateME(ctrl, &db_data, &db_data_cfg_bi,
                                &db_data_cfg_bs, &db_data_ic_gyro,
                                &hw_tuning_reg, &swtopControlME);

      ret = storeToLocal(tuning_buf, &hw_tuning_reg, ctrl);
    }
  }

  return ret;
}

#define SW_REG_TO_HW_REG(HW_REG, SW_REG)                    \
  memcpy(&(p_regs->HW_REG.val), &(p_hw_tuning_reg->SW_REG), \
         sizeof(p_hw_tuning_reg->SW_REG))
template <class T>
int HwBlockME<T>::storeToLocal(TuningBuffer* tuning_buf,
                               const void* nvram_data,
                               const v1_0::IspBlockControl* ctrl,
                               int /* sub_module_idx */) {
  if (nvram_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);

  const ISP_HW_ME_T* p_hw_tuning_reg =
      reinterpret_cast<const ISP_HW_ME_T*>(nvram_data);

  // set hw reg
  SW_REG_TO_HW_REG(ME_TOP, me_top);
  SW_REG_TO_HW_REG(ME_CONF_CTRL, me_conf_ctrl);
  SW_REG_TO_HW_REG(ME_INK_CTRL, me_ink_ctrl);
  SW_REG_TO_HW_REG(ME_INK_MASK, me_ink_mask);
  SW_REG_TO_HW_REG(ME_INK_COLOR0, me_ink_color0);
  SW_REG_TO_HW_REG(ME_INK_COLOR1, me_ink_color1);
  SW_REG_TO_HW_REG(ME_INK_COLOR2, me_ink_color2);
  SW_REG_TO_HW_REG(ME_INK_COLOR3, me_ink_color3);
  SW_REG_TO_HW_REG(ME_INK_MV_0, me_ink_mv_0);
  SW_REG_TO_HW_REG(ME_INK_MV_1, me_ink_mv_1);
  SW_REG_TO_HW_REG(ME_CONF_MV, me_conf_mv);
  SW_REG_TO_HW_REG(ME_CONF_HARRIS_1, me_conf_harris_1);
  SW_REG_TO_HW_REG(ME_CONF_HARRIS_2, me_conf_harris_2);
  SW_REG_TO_HW_REG(ME_CONF_HARRIS_3, me_conf_harris_3);
  SW_REG_TO_HW_REG(ME_CONF_MV_BLK_EDGE_1, me_conf_mv_blk_edge_1);
  SW_REG_TO_HW_REG(ME_CONF_MV_BLK_EDGE_2, me_conf_mv_blk_edge_2);
  SW_REG_TO_HW_REG(ME_CONF_MV_BLK_EDGE_3, me_conf_mv_blk_edge_3);
  SW_REG_TO_HW_REG(ME_CONF_MV_BLK_EDGE_4, me_conf_mv_blk_edge_4);
  SW_REG_TO_HW_REG(ME_CONF_MV_FIL, me_conf_mv_fil);
  SW_REG_TO_HW_REG(ME_CONF_SAD, me_conf_sad);
  SW_REG_TO_HW_REG(ME_CONF_PARAM1, me_conf_param1);
  SW_REG_TO_HW_REG(ME_CONF_PARAM2, me_conf_param2);
  SW_REG_TO_HW_REG(ME_CONF_SLK_SAD_1, me_conf_slk_sad_1);
  SW_REG_TO_HW_REG(ME_CONF_SLK_SAD_2, me_conf_slk_sad_2);
  SW_REG_TO_HW_REG(ME_CONF_SLK_SAD_3, me_conf_slk_sad_3);
  SW_REG_TO_HW_REG(ME_CONF_FRM_STAT1, me_conf_frm_stat1);
  SW_REG_TO_HW_REG(ME_CONF_FRM_STAT2, me_conf_frm_stat2);
  SW_REG_TO_HW_REG(ME_MV_FIL, me_mv_fil);
  SW_REG_TO_HW_REG(ME_MV_BLD_SLF_WT_0, me_mv_bld_slf_wt_0);
  SW_REG_TO_HW_REG(ME_MV_BLD_SLF_WT_1, me_mv_bld_slf_wt_1);
  SW_REG_TO_HW_REG(ME_MV_BLD_SLF_WT_2, me_mv_bld_slf_wt_2);
  SW_REG_TO_HW_REG(ME_ME_TCY_SLOPE_CTRL1, me_me_tcy_slope_ctrl1);
  SW_REG_TO_HW_REG(ME_ME_TCY_SLOPE_CTRL2, me_me_tcy_slope_ctrl2);
  SW_REG_TO_HW_REG(ME_ME_TCY_SLOPE_CTRL3, me_me_tcy_slope_ctrl3);
  SW_REG_TO_HW_REG(ME_ME_TCY_SLOPE_CTRL4, me_me_tcy_slope_ctrl4);
  // SW_REG_TO_HW_REG(ME_FRAME_DRZ_APL, me_frame_drz_apl); Move to ctrl reg
  SW_REG_TO_HW_REG(ME_ME_LUMA_CMPS_CTRL, me_me_luma_cmps_ctrl);
  SW_REG_TO_HW_REG(ME_ME_CURR_BLK_CTRL_1, me_me_curr_blk_ctrl_1);
  SW_REG_TO_HW_REG(ME_ME_CURR_BLK_CTRL_2, me_me_curr_blk_ctrl_2);
  SW_REG_TO_HW_REG(ME_ME_CURR_BLK_CTRL_3, me_me_curr_blk_ctrl_3);
  SW_REG_TO_HW_REG(ME_ME_CURR_BLK_CTRL_4, me_me_curr_blk_ctrl_4);
  SW_REG_TO_HW_REG(ME_ME_CURR_BLK_CANDIDATE_CTRL,
                   me_me_curr_blk_candidate_ctrl);
  SW_REG_TO_HW_REG(ME_ME_CURR_BLK_COST_CTRL_1, me_me_curr_blk_cost_ctrl_1);
  SW_REG_TO_HW_REG(ME_ME_CURR_BLK_COST_CTRL_2, me_me_curr_blk_cost_ctrl_2);
  SW_REG_TO_HW_REG(ME_ME_L0_CURR_BLK_COST_CTRL, me_me_l0_curr_blk_cost_ctrl);
  SW_REG_TO_HW_REG(ME_ME_L0_CURR_BLK_CTRL_1, me_me_l0_curr_blk_ctrl_1);
  SW_REG_TO_HW_REG(ME_ME_L0_CURR_BLK_CTRL_2, me_me_l0_curr_blk_ctrl_2);
  SW_REG_TO_HW_REG(ME_ME_L0_RAND_PNLTY_CTRL, me_me_l0_rand_pnlty_ctrl);
  SW_REG_TO_HW_REG(ME_ME_L0_AVG_PNLTY_CTRL_1, me_me_l0_avg_pnlty_ctrl_1);
  SW_REG_TO_HW_REG(ME_ME_L0_TMPR_PNLTY_CTRL_1, me_me_l0_tmpr_pnlty_ctrl_1);
  SW_REG_TO_HW_REG(ME_ME_L0_HIER_PNLTY_CTRL, me_me_l0_hier_pnlty_ctrl);
  SW_REG_TO_HW_REG(ME_ME_L0_MV_PNLTY_CTRL, me_me_l0_mv_pnlty_ctrl);
  SW_REG_TO_HW_REG(ME_ME_L0_STILL_STRIP_CTRL_1, me_me_l0_still_strip_ctrl_1);
  SW_REG_TO_HW_REG(ME_ME_L0_STILL_STRIP_CTRL_2, me_me_l0_still_strip_ctrl_2);
  SW_REG_TO_HW_REG(ME_ME_L0_STILL_STRIP_CTRL_3, me_me_l0_still_strip_ctrl_3);
  SW_REG_TO_HW_REG(ME_ME_L0_RAND_HORZ_LUT_1, me_me_l0_rand_horz_lut_1);
  SW_REG_TO_HW_REG(ME_ME_L0_RAND_HORZ_LUT_2, me_me_l0_rand_horz_lut_2);
  SW_REG_TO_HW_REG(ME_ME_L0_RAND_VERT_LUT_1, me_me_l0_rand_vert_lut_1);
  SW_REG_TO_HW_REG(ME_ME_L0_RAND_VERT_LUT_2, me_me_l0_rand_vert_lut_2);
  SW_REG_TO_HW_REG(ME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL1,
                   me_me_l0_var_to_corner_level_ctrl1);
  SW_REG_TO_HW_REG(ME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL2,
                   me_me_l0_var_to_corner_level_ctrl2);
  SW_REG_TO_HW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL1,
                   me_me_l0_harris_to_corner_level_ctrl1);
  SW_REG_TO_HW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL2,
                   me_me_l0_harris_to_corner_level_ctrl2);
  SW_REG_TO_HW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL3,
                   me_me_l0_harris_to_corner_level_ctrl3);
  SW_REG_TO_HW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL4,
                   me_me_l0_harris_to_corner_level_ctrl4);
  SW_REG_TO_HW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL5,
                   me_me_l0_harris_to_corner_level_ctrl5);
  SW_REG_TO_HW_REG(ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL6,
                   me_me_l0_harris_to_corner_level_ctrl6);
  SW_REG_TO_HW_REG(ME_ME_L0_DENOISE_CTRL1, me_me_l0_denoise_ctrl1);
  SW_REG_TO_HW_REG(ME_ME_L0_DENOISE_CTRL2, me_me_l0_denoise_ctrl2);
  SW_REG_TO_HW_REG(ME_ME_L0_DENOISE_CTRL3, me_me_l0_denoise_ctrl3);
  SW_REG_TO_HW_REG(ME_ME_L0_DENOISE_CTRL4, me_me_l0_denoise_ctrl4);
  SW_REG_TO_HW_REG(ME_ME_L0_DENOISE_CTRL5, me_me_l0_denoise_ctrl5);
  SW_REG_TO_HW_REG(ME_ME_L0_DENOISE_CTRL6, me_me_l0_denoise_ctrl6);
  SW_REG_TO_HW_REG(ME_ME_L0_DENOISE_CTRL7, me_me_l0_denoise_ctrl7);
  SW_REG_TO_HW_REG(ME_ME_L0_DENOISE_CTRL8, me_me_l0_denoise_ctrl8);
  SW_REG_TO_HW_REG(ME_ME_L0_PREPARE_MV_CTRL, me_me_l0_prepare_mv_ctrl);
  SW_REG_TO_HW_REG(ME_ME_L1_CURR_BLK_COST_CTRL, me_me_l1_curr_blk_cost_ctrl);
  SW_REG_TO_HW_REG(ME_ME_L1_CURR_BLK_CTRL_1, me_me_l1_curr_blk_ctrl_1);
  SW_REG_TO_HW_REG(ME_ME_L1_CURR_BLK_CTRL_2, me_me_l1_curr_blk_ctrl_2);
  SW_REG_TO_HW_REG(ME_ME_L1_RAND_PNLTY_CTRL, me_me_l1_rand_pnlty_ctrl);
  SW_REG_TO_HW_REG(ME_ME_L1_AVG_PNLTY_CTRL_1, me_me_l1_avg_pnlty_ctrl_1);
  SW_REG_TO_HW_REG(ME_ME_L1_TMPR_PNLTY_CTRL_1, me_me_l1_tmpr_pnlty_ctrl_1);
  SW_REG_TO_HW_REG(ME_ME_L1_MV_PNLTY_CTRL, me_me_l1_mv_pnlty_ctrl);
  SW_REG_TO_HW_REG(ME_ME_L1_STILL_STRIP_CTRL_1, me_me_l1_still_strip_ctrl_1);
  SW_REG_TO_HW_REG(ME_ME_L1_STILL_STRIP_CTRL_2, me_me_l1_still_strip_ctrl_2);
  SW_REG_TO_HW_REG(ME_ME_L1_STILL_STRIP_CTRL_3, me_me_l1_still_strip_ctrl_3);
  SW_REG_TO_HW_REG(ME_ME_L1_RAND_HORZ_LUT_1, me_me_l1_rand_horz_lut_1);
  SW_REG_TO_HW_REG(ME_ME_L1_RAND_HORZ_LUT_2, me_me_l1_rand_horz_lut_2);
  SW_REG_TO_HW_REG(ME_ME_L1_RAND_VERT_LUT_1, me_me_l1_rand_vert_lut_1);
  SW_REG_TO_HW_REG(ME_ME_L1_RAND_VERT_LUT_2, me_me_l1_rand_vert_lut_2);
  SW_REG_TO_HW_REG(ME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL1,
                   me_me_l1_var_to_corner_level_ctrl1);
  SW_REG_TO_HW_REG(ME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL2,
                   me_me_l1_var_to_corner_level_ctrl2);
  SW_REG_TO_HW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL1,
                   me_me_l1_harris_to_corner_level_ctrl1);
  SW_REG_TO_HW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL2,
                   me_me_l1_harris_to_corner_level_ctrl2);
  SW_REG_TO_HW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL3,
                   me_me_l1_harris_to_corner_level_ctrl3);
  SW_REG_TO_HW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL4,
                   me_me_l1_harris_to_corner_level_ctrl4);
  SW_REG_TO_HW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL5,
                   me_me_l1_harris_to_corner_level_ctrl5);
  SW_REG_TO_HW_REG(ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL6,
                   me_me_l1_harris_to_corner_level_ctrl6);
  SW_REG_TO_HW_REG(ME_ME_L1_DENOISE_CTRL1, me_me_l1_denoise_ctrl1);
  SW_REG_TO_HW_REG(ME_ME_L1_DENOISE_CTRL2, me_me_l1_denoise_ctrl2);
  SW_REG_TO_HW_REG(ME_ME_L1_DENOISE_CTRL3, me_me_l1_denoise_ctrl3);
  SW_REG_TO_HW_REG(ME_ME_L1_DENOISE_CTRL4, me_me_l1_denoise_ctrl4);
  SW_REG_TO_HW_REG(ME_ME_L1_DENOISE_CTRL5, me_me_l1_denoise_ctrl5);
  SW_REG_TO_HW_REG(ME_ME_L1_DENOISE_CTRL6, me_me_l1_denoise_ctrl6);
  SW_REG_TO_HW_REG(ME_ME_L1_DENOISE_CTRL7, me_me_l1_denoise_ctrl7);
  SW_REG_TO_HW_REG(ME_ME_L1_DENOISE_CTRL8, me_me_l1_denoise_ctrl8);
  SW_REG_TO_HW_REG(ME_ME_L1_PREPARE_MV_CTRL, me_me_l1_prepare_mv_ctrl);
  SW_REG_TO_HW_REG(ME_ME_SEARCH_RANGE, me_me_search_range);
  SW_REG_TO_HW_REG(ME_MVP_SEARCH_RANGE, me_mvp_search_range);
  SW_REG_TO_HW_REG(ME_ME_FORCE_MV_1, me_me_force_mv_1);
  SW_REG_TO_HW_REG(ME_ME_FORCE_MV_2, me_me_force_mv_2);
  SW_REG_TO_HW_REG(ME_ME_FRM_STAT_CTRL, me_me_frm_stat_ctrl);
  SW_REG_TO_HW_REG(ME_HW2_APL_CTRL, me_hw2_apl_ctrl);
  SW_REG_TO_HW_REG(ME_ME_FMB_PARAM0, me_me_fmb_param0);
  SW_REG_TO_HW_REG(ME_ME_FMB_PARAM1, me_me_fmb_param1);
  SW_REG_TO_HW_REG(ME_ME_MMG_MVCLUSTER_PARAM0, me_me_mmg_mvcluster_param0);
  SW_REG_TO_HW_REG(ME_ME_MMG_MVCLUSTER_PARAM1, me_me_mmg_mvcluster_param1);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN00, me_me_mmg_rgn00);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN04, me_me_mmg_rgn04);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN08, me_me_mmg_rgn08);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN0C, me_me_mmg_rgn0c);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN10, me_me_mmg_rgn10);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN14, me_me_mmg_rgn14);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN18, me_me_mmg_rgn18);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN1C, me_me_mmg_rgn1c);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN20, me_me_mmg_rgn20);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN24, me_me_mmg_rgn24);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN28, me_me_mmg_rgn28);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN2C, me_me_mmg_rgn2c);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN30, me_me_mmg_rgn30);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN34, me_me_mmg_rgn34);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN38, me_me_mmg_rgn38);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN3C, me_me_mmg_rgn3c);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN40, me_me_mmg_rgn40);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN44, me_me_mmg_rgn44);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN48, me_me_mmg_rgn48);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN4C, me_me_mmg_rgn4c);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN50, me_me_mmg_rgn50);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN54, me_me_mmg_rgn54);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN58, me_me_mmg_rgn58);
  SW_REG_TO_HW_REG(ME_ME_MMG_RGN5C, me_me_mmg_rgn5c);
  SW_REG_TO_HW_REG(ME_ME_MMG_MODEL0, me_me_mmg_model0);
  SW_REG_TO_HW_REG(ME_ME_MMG_MODEL1, me_me_mmg_model1);
  SW_REG_TO_HW_REG(ME_ME_MMG_MODEL2, me_me_mmg_model2);
  SW_REG_TO_HW_REG(ME_ME_MMG_MODEL3, me_me_mmg_model3);
  SW_REG_TO_HW_REG(ME_ME_MMG_MODEL4, me_me_mmg_model4);
  SW_REG_TO_HW_REG(ME_ME_MMG_MODEL5, me_me_mmg_model5);
  SW_REG_TO_HW_REG(ME_ME_MMG_MODEL6, me_me_mmg_model6);
  SW_REG_TO_HW_REG(ME_ME_MMG_MODEL7, me_me_mmg_model7);
  SW_REG_TO_HW_REG(ME_ME_MMG_RST0, me_me_mmg_rst0);
  SW_REG_TO_HW_REG(ME_ME_MMG_RST1, me_me_mmg_rst1);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM0, me_me_mmg_lcnf_param0);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM1, me_me_mmg_lcnf_param1);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM2, me_me_mmg_lcnf_param2);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM3, me_me_mmg_lcnf_param3);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM4, me_me_mmg_lcnf_param4);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM5, me_me_mmg_lcnf_param5);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM6, me_me_mmg_lcnf_param6);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM7, me_me_mmg_lcnf_param7);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM8, me_me_mmg_lcnf_param8);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM9, me_me_mmg_lcnf_param9);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM10, me_me_mmg_lcnf_param10);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM11, me_me_mmg_lcnf_param11);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM12, me_me_mmg_lcnf_param12);
  SW_REG_TO_HW_REG(ME_ME_MMG_LCNF_PARAM13, me_me_mmg_lcnf_param13);
  SW_REG_TO_HW_REG(ME_ME_MMG_PARAM0, me_me_mmg_param0);
  SW_REG_TO_HW_REG(ME_ME_MMG_PARAM1, me_me_mmg_param1);
  SW_REG_TO_HW_REG(ME_ME_MMG_PARAM2, me_me_mmg_param2);
  SW_REG_TO_HW_REG(ME_ME_MMG_PARAM3, me_me_mmg_param3);
  SW_REG_TO_HW_REG(ME_ME_GMM_PARAM0, me_me_gmm_param0);
  SW_REG_TO_HW_REG(ME_ME_GMM_PARAM1, me_me_gmm_param1);
  SW_REG_TO_HW_REG(ME_ME_GMM_PARAM2, me_me_gmm_param2);
  SW_REG_TO_HW_REG(ME_ME_BWP_RISK0, me_me_bwp_risk0);
  SW_REG_TO_HW_REG(ME_ME_BWP_RISK1, me_me_bwp_risk1);
  SW_REG_TO_HW_REG(ME_ME_BWP_RISK2, me_me_bwp_risk2);
  SW_REG_TO_HW_REG(ME_ME_BWP_RISK3, me_me_bwp_risk3);
  SW_REG_TO_HW_REG(ME_ME_BWP_FB0, me_me_bwp_fb0);
  SW_REG_TO_HW_REG(ME_ME_BWP_FB1, me_me_bwp_fb1);
  SW_REG_TO_HW_REG(ME_ME_BWP_FB2, me_me_bwp_fb2);
  SW_REG_TO_HW_REG(ME_ME_BWP_FB3, me_me_bwp_fb3);
  SW_REG_TO_HW_REG(ME_ME_BWP_CTRL, me_me_bwp_ctrl);
  SW_REG_TO_HW_REG(ME_ME_BWA_COST, me_me_bwa_cost);

  // set sw param
  if (ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage ==
      NSIspTuning::EStage_ME_3PASS_MODE0)
    p_param->me_mode = 0;
  else if (ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage ==
           NSIspTuning::EStage_ME_3PASS_MODE1)
    p_param->me_mode = 1;
  else
    p_param->me_mode = 2;
#if EN_ME_TNR_TIE
    p_regs->ME_ME_CURR_BLK_CANDIDATE_CTRL.bits.ME_HIER_CANDIDATE_EN = 0;
    p_regs->ME_ME_FMB_PARAM1.bits.ME_FMB_HIER_EN = 0;
    p_regs->ME_ME_BWP_CTRL.bits.ME_CACHE_PROTECTION_EN = 0;
#endif

#if EN_DEFAULT_FORCE_GMM
    // frame_rate > 90: slow motion, set GMM regs to fixed values
    if ((ctrl->base->frame_rate) > 90) {
      p_regs->ME_ME_GMM_PARAM1 = {
        .bits = {
          .ME_GMM_TRANSLATION_MVX = 0,
          .ME_GMM_TRANSLATION_MVY = 0,
      }};
      p_regs->ME_ME_GMM_PARAM2 = {
        .bits = {
          .ME_GMM_TRANSLATION_BLEND_WEIGHT = 256,
          .ME_GMM_BLENDING_WEIGHT = 256,
      }};
    }
#endif
  return 0;
}

template <class T>
int HwBlockME<T>::apply(TuningBuffer* tuning_buf, v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_ME_E1
template class HwBlockME<img_me_e1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
