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
#include <ispblocks/HwBlockSNRS.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockSNRS"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockSNRS<T>::HwBlockSNRS(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_SNRS);
}

template <class T>
int HwBlockSNRS<T>::decision(TuningBuffer* tuning_buf,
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

  // assign msyuv reg
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ctrl->msyuv_snrs_preg = p_regs;

  const bool is_enable_profile =
    ctrl->function_control.test(F_TOP_DB_MODULE_NR3D_SNRS_D1);
  bool nr_mode_disable_control =
    (ctrl->base_imgsys->nr_mode == kNoiseReductionModeOff);

  // decistion p2 SNRS
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // SNRS D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bSNRS_D1;

      if (is_enable_dbg || !is_enable_profile ||
        nr_mode_disable_control)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

    ctrl->module_nvram_group[myNameIdx] = EModuleDB_SNRS;

    IMG_TOP_CONTROL_LOG("SNRS_D1",
        "adb(%d) profile(%d) base_imgsys->nr_mode(%d, %d)",
        !is_enable_dbg,
        is_enable_profile,
        nr_mode_disable_control,
        ctrl->base_imgsys->nr_mode);
    }
  }

  return 0;
}

template <class T>
int HwBlockSNRS<T>::getNvram(TuningBuffer* tuning_buf,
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

  int ret_snrs = 0, ret_tbl = 0;

  // get Nvram SNRS
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    {
      DBType db_data = {};
      auto err = _provider->readData<GroupType, DBType>(
        &db_data, e_stage, sub_gid, ctrl);
      ret_snrs = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleSNRS);
    }

    {
      DBType_TBL db_data = {};
      auto err = _provider->readData<GroupType_TBL, DBType_TBL>(
        &db_data, e_stage, sub_gid, ctrl);
      ret_tbl = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleCntSNRS);
    }
  }

  if ((ret_snrs != -1) && (ret_tbl != -1))
    return 0;
  else
    return -1;
}

template <class T>
int HwBlockSNRS<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* /* ctrl */,
                                int sub_module_idx) {
  if (db_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  if (sub_module_idx == kSubModuleSNRS) {
    const DBType* _db_data = static_cast<const DBType*>(db_data);
    SET_REG_FROM_DB_PTR(SNRS_CON1, _db_data, SNRS_ENC);
    SET_REG_FROM_DB_PTR(SNRS_CON1, _db_data, SNRS_ENY);
    SET_REG_FROM_DB_PTR(SNRS_CON1, _db_data, SNRS_Y_FLT_IDX);
    SET_REG_FROM_DB_PTR(SNRS_CON1, _db_data, SNRS_C_FLT_IDX);
    SET_REG_FROM_DB_PTR(SNRS_CON1, _db_data, SNRS_SLK_LINK);
    SET_REG_FROM_DB_PTR(SNRS_CON1, _db_data, SNRS_TBL_BASE_STD);
    SET_REG_FROM_DB_PTR(SNRS_CON1, _db_data, SNRS_TABLE_EN);
    SET_REG_FROM_DB_PTR(SNRS_CON1, _db_data, SNRS_TBL_PRC);
    SET_REG_FROM_DB_PTR(SNRS_SM_EDGE, _db_data, SNRS_Y_SM_EDGE);
    SET_REG_FROM_DB_PTR(SNRS_SM_EDGE, _db_data, SNRS_C_SM_EDGE);
    SET_REG_FROM_DB_PTR(SNRS_SM_EDGE, _db_data, SNRS_C_SM_EDGE_STR);
    SET_REG_FROM_DB_PTR(SNRS_SM_EDGE, _db_data, SNRS_Y_SM_EDGE_TH);
    SET_REG_FROM_DB_PTR(SNRS_SM_EDGE, _db_data, SNRS_Y_SM_EDGE_SL);
    SET_REG_FROM_DB_PTR(SNRS_SM_EDGE, _db_data, SNRS_Y_SM_EDGE_STR);
    SET_REG_FROM_DB_PTR(SNRS_YNLM, _db_data, SNRS_Y_NLM_ACT_SL);
    SET_REG_FROM_DB_PTR(SNRS_YNLM, _db_data, SNRS_Y_NLM_ACT_TH);
    SET_REG_FROM_DB_PTR(SNRS_YNLM, _db_data, SNRS_Y_NLM_EDGE_SL);
    SET_REG_FROM_DB_PTR(SNRS_YNLM, _db_data, SNRS_Y_NLM_EDGE_TH);
    SET_REG_FROM_DB_PTR(SNRS_YIMP, _db_data, SNRS_Y_IM_TH);
    SET_REG_FROM_DB_PTR(SNRS_YIMP, _db_data, SNRS_Y_IM_ACT_TH);
    SET_REG_FROM_DB_PTR(SNRS_YIMP, _db_data, SNRS_Y_IM_DECT_LV);
    SET_REG_FROM_DB_PTR(SNRS_YAD1, _db_data, SNRS_CEN_GAIN_LO_TH);
    SET_REG_FROM_DB_PTR(SNRS_YAD1, _db_data, SNRS_CEN_GAIN_HI_TH);
    SET_REG_FROM_DB_PTR(SNRS_YAD2, _db_data, SNRS_Y_VERT_ACT_TH);
    SET_REG_FROM_DB_PTR(SNRS_YAD2, _db_data, SNRS_Y_VERT_SIGMA);
    SET_REG_FROM_DB_PTR(SNRS_YAD2, _db_data, SNRS_Y_SLOPE_V_TH);
    SET_REG_FROM_DB_PTR(SNRS_YAD2, _db_data, SNRS_Y_SLOPE_H_TH);
    SET_REG_FROM_DB_PTR(SNRS_IPC_VAR, _db_data, SNRS_IPC_VAR_SL);
    SET_REG_FROM_DB_PTR(SNRS_IPC_VAR, _db_data, SNRS_IPC_VAR_TH1);
    SET_REG_FROM_DB_PTR(SNRS_IPC_VAR, _db_data, SNRS_IPC_VAR_TH0);
    SET_REG_FROM_DB_PTR(SNRS_IPC_EDGE, _db_data, SNRS_IPC_EDGE_SL);
    SET_REG_FROM_DB_PTR(SNRS_IPC_EDGE, _db_data, SNRS_IPC_EDGE_TH1);
    SET_REG_FROM_DB_PTR(SNRS_IPC_EDGE, _db_data, SNRS_IPC_EDGE_TH0);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT1, _db_data, SNRS_Y_CPX1);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT1, _db_data, SNRS_Y_CPX2);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT1, _db_data, SNRS_Y_CPX3);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT1, _db_data, SNRS_Y_CPX4);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT2, _db_data, SNRS_Y_CPX5);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT2, _db_data, SNRS_Y_CPX6);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT2, _db_data, SNRS_Y_CPX7);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT2, _db_data, SNRS_Y_CPX8);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT3, _db_data, SNRS_Y_SCALE_CPY0);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT3, _db_data, SNRS_Y_SCALE_CPY1);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT3, _db_data, SNRS_Y_SCALE_CPY2);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT3, _db_data, SNRS_Y_SCALE_CPY3);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT4, _db_data, SNRS_Y_SCALE_CPY4);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT4, _db_data, SNRS_Y_SCALE_CPY5);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT4, _db_data, SNRS_Y_SCALE_CPY6);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT4, _db_data, SNRS_Y_SCALE_CPY7);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT5, _db_data, SNRS_Y_SCALE_CPY8);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT5, _db_data, SNRS_Y_SCALE_SP0);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT5, _db_data, SNRS_Y_SCALE_SP1);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT5, _db_data, SNRS_Y_SCALE_SP2);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT6, _db_data, SNRS_Y_SCALE_SP3);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT6, _db_data, SNRS_Y_SCALE_SP4);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT6, _db_data, SNRS_Y_SCALE_SP5);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT6, _db_data, SNRS_Y_SCALE_SP6);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT7, _db_data, SNRS_Y_SCALE_SP7);
    SET_REG_FROM_DB_PTR(SNRS_Y4LUT7, _db_data, SNRS_Y_SCALE_SP8);
    SET_REG_FROM_DB_PTR(SNRS_SLK1, _db_data, SNRS_SLK_X1);
    SET_REG_FROM_DB_PTR(SNRS_SLK1, _db_data, SNRS_SLK_X2);
    SET_REG_FROM_DB_PTR(SNRS_SLK1, _db_data, SNRS_SLK_X3);
    SET_REG_FROM_DB_PTR(SNRS_SLK2, _db_data, SNRS_SLK_GAIN0);
    SET_REG_FROM_DB_PTR(SNRS_SLK2, _db_data, SNRS_SLK_GAIN1);
    SET_REG_FROM_DB_PTR(SNRS_SLK2, _db_data, SNRS_SLK_GAIN2);
    SET_REG_FROM_DB_PTR(SNRS_SLK2, _db_data, SNRS_SLK_GAIN3);
    SET_REG_FROM_DB_PTR(SNRS_SLK3, _db_data, SNRS_SLK_SP0);
    SET_REG_FROM_DB_PTR(SNRS_SLK3, _db_data, SNRS_SLK_SP1);
    SET_REG_FROM_DB_PTR(SNRS_SLK3, _db_data, SNRS_SLK_SP2);
    SET_REG_FROM_DB_PTR(SNRS_SLK3, _db_data, SNRS_SLK_SP3);
    SET_REG_FROM_DB_PTR(SNRS_SLK4, _db_data, SNRS_SLK_C_GAIN);
    SET_REG_FROM_DB_PTR(SNRS_STD1, _db_data, SNRS_ACT_TO_STD_RATIO);
    SET_REG_FROM_DB_PTR(SNRS_STD1, _db_data, SNRS_STD_TO_ACT_RATIO);
    SET_REG_FROM_DB_PTR(SNRS_STD1, _db_data, SNRS_STD_ADAPTIVE_L1);
    SET_REG_FROM_DB_PTR(SNRS_STD1, _db_data, SNRS_STD_ADAPTIVE_L0);
    SET_REG_FROM_DB_PTR(SNRS_ACT1, _db_data, SNRS_ACT_DIF_HI_TH);
    SET_REG_FROM_DB_PTR(SNRS_ACT1, _db_data, SNRS_ACT_DIF_GAIN);
    SET_REG_FROM_DB_PTR(SNRS_ACT1, _db_data, SNRS_ACT_DIF_LO_TH);
    SET_REG_FROM_DB_PTR(SNRS_ACT2, _db_data, SNRS_Y_ACT_CEN_OFT);
    SET_REG_FROM_DB_PTR(SNRS_ACT2, _db_data, SNRS_Y_ACT_CEN_GAIN);
    SET_REG_FROM_DB_PTR(SNRS_ACT2, _db_data, SNRS_Y_ACT_CEN_TH);
    SET_REG_FROM_DB_PTR(SNRS_STDCON1, _db_data, SNRS_Y_L1_STD);
    SET_REG_FROM_DB_PTR(SNRS_STDCON1, _db_data, SNRS_Y_L0_STD);
    SET_REG_FROM_DB_PTR(SNRS_STDCON3, _db_data, SNRS_C_REF_Y_STD);
    SET_REG_FROM_DB_PTR(SNRS_STDCON3, _db_data, SNRS_C_STD);
    SET_REG_FROM_DB_PTR(SNRS_STDCON4, _db_data, SNRS_FLT_RNG_ACC);
    SET_REG_FROM_DB_PTR(SNRS_STDCON4, _db_data, SNRS_C_STD_V_GAIN);
    SET_REG_FROM_DB_PTR(SNRS_STDCON4, _db_data, SNRS_Y_STD_V_GAIN);
    SET_REG_FROM_DB_PTR(SNRS_STDCON4, _db_data, SNRS_C_REF_Y_EDGE_STD);
    SET_REG_FROM_DB_PTR(SNRS_STDCON5, _db_data, SNRS_FLT_RNG2);
    SET_REG_FROM_DB_PTR(SNRS_STDCON5, _db_data, SNRS_FLT_RNG1);
    SET_REG_FROM_DB_PTR(SNRS_STDCON6, _db_data, SNRS_FLT_RNG4);
    SET_REG_FROM_DB_PTR(SNRS_STDCON6, _db_data, SNRS_FLT_RNG3);
    SET_REG_FROM_DB_PTR(SNRS_YLVL0, _db_data, SNRS_Y_L1_RNG_RAT_TH);
    SET_REG_FROM_DB_PTR(SNRS_YLVL0, _db_data, SNRS_Y_L1_RNG_RAT_SL);
    SET_REG_FROM_DB_PTR(SNRS_YLVL1, _db_data, SNRS_Y_L0_HF_W);
    SET_REG_FROM_DB_PTR(SNRS_YLVL1, _db_data, SNRS_Y_L1_HF_W);
    SET_REG_FROM_DB_PTR(SNRS_HF_COR, _db_data, SNRS_Y_HF_CORE_TH);
    SET_REG_FROM_DB_PTR(SNRS_HF_COR, _db_data, SNRS_Y_HF_CORE_SL);
    SET_REG_FROM_DB_PTR(SNRS_HF_COR, _db_data, SNRS_Y_HF_CLIP);
    SET_REG_FROM_DB_PTR(SNRS_HF_COR, _db_data, SNRS_Y_HF_BAL_MODE);
    SET_REG_FROM_DB_PTR(SNRS_HF_COR, _db_data, SNRS_Y_HF_BAL_STR);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT4, _db_data, SNRS_Y_HF_ACT_SP3);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT4, _db_data, SNRS_Y_HF_ACT_SP4);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT3, _db_data, SNRS_Y_HF_ACT_Y4);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT3, _db_data, SNRS_Y_HF_ACT_SP0);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT3, _db_data, SNRS_Y_HF_ACT_SP1);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT3, _db_data, SNRS_Y_HF_ACT_SP2);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT2, _db_data, SNRS_Y_HF_ACT_Y0);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT2, _db_data, SNRS_Y_HF_ACT_Y1);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT2, _db_data, SNRS_Y_HF_ACT_Y2);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT2, _db_data, SNRS_Y_HF_ACT_Y3);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT1, _db_data, SNRS_Y_HF_ACT_X1);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT1, _db_data, SNRS_Y_HF_ACT_X2);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT1, _db_data, SNRS_Y_HF_ACT_X3);
    SET_REG_FROM_DB_PTR(SNRS_HF_ACT1, _db_data, SNRS_Y_HF_ACT_X4);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA4, _db_data, SNRS_Y_HF_LUMA_SP3);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA4, _db_data, SNRS_Y_HF_LUMA_SP4);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA3, _db_data, SNRS_Y_HF_LUMA_Y4);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA3, _db_data, SNRS_Y_HF_LUMA_SP0);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA3, _db_data, SNRS_Y_HF_LUMA_SP1);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA3, _db_data, SNRS_Y_HF_LUMA_SP2);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA2, _db_data, SNRS_Y_HF_LUMA_Y0);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA2, _db_data, SNRS_Y_HF_LUMA_Y1);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA2, _db_data, SNRS_Y_HF_LUMA_Y2);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA2, _db_data, SNRS_Y_HF_LUMA_Y3);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA1, _db_data, SNRS_Y_HF_LUMA_X1);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA1, _db_data, SNRS_Y_HF_LUMA_X2);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA1, _db_data, SNRS_Y_HF_LUMA_X3);
    SET_REG_FROM_DB_PTR(SNRS_HF_LUMA1, _db_data, SNRS_Y_HF_LUMA_X4);
    SET_REG_FROM_DB_PTR(SNRS_ACTC, _db_data, SNRS_RSV);
    SET_REG_FROM_DB_PTR(SNRS_ACTC, _db_data, SNRS_C_BLD);
  } else if (sub_module_idx == kSubModuleCntSNRS) {
    const DBType_TBL* _db_data = static_cast<const DBType_TBL*>(db_data);
    memcpy(&(p_regs->SNRS_TBL[0]), _db_data->SNRS_LUT,
           sizeof(p_regs->SNRS_TBL));
  }

  return 0;
}

template<class T>
int HwBlockSNRS<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  int32_t DB_logEnable =
    mtk::isphal::GET_PROP("vendor.isp.db_apply_log", 0);

  if (DB_logEnable) {
    MTKISPHAL_LOGD(
      "[%s] SNRS reg "
      "SNRS_CON1(0x%08x) "
      "SNRS_SM_EDGE(0x%08x) "
      "SNRS_YNLM(0x%08x) "
      "SNRS_YIMP(0x%08x) "
      "SNRS_YAD1(0x%08x) "
      "SNRS_YAD2(0x%08x) "
      "SNRS_IPC_VAR(0x%08x) "
      "SNRS_IPC_EDGE(0x%08x) "
      "SNRS_Y4LUT1(0x%08x) "
      "SNRS_Y4LUT2(0x%08x) "
      "SNRS_Y4LUT3(0x%08x) "
      "SNRS_Y4LUT4(0x%08x) "
      "SNRS_Y4LUT5(0x%08x) "
      "SNRS_Y4LUT6(0x%08x) "
      "SNRS_Y4LUT7(0x%08x) "
      "SNRS_SLK1(0x%08x) "
      "SNRS_SLK2(0x%08x) "
      "SNRS_SLK3(0x%08x) "
      "SNRS_SLK4(0x%08x) "
      "SNRS_STD1(0x%08x) "
      "SNRS_ACT1(0x%08x) "
      "SNRS_ACT2(0x%08x) "
      "SNRS_STDCON1(0x%08x) "
      "SNRS_STDCON3(0x%08x) "
      "SNRS_STDCON4(0x%08x) "
      "SNRS_STDCON5(0x%08x) "
      "SNRS_STDCON6(0x%08x) "
      "SNRS_YLVL0(0x%08x) "
      "SNRS_YLVL1(0x%08x) "
      "SNRS_HF_COR(0x%08x) "
      "SNRS_HF_ACT4(0x%08x) "
      "SNRS_HF_ACT3(0x%08x) "
      "SNRS_HF_ACT2(0x%08x) "
      "SNRS_HF_ACT1(0x%08x) "
      "SNRS_HF_LUMA4(0x%08x) "
      "SNRS_HF_LUMA3(0x%08x) "
      "SNRS_HF_LUMA2(0x%08x) "
      "SNRS_HF_LUMA1(0x%08x) "
      "SNRS_ACTC(0x%08x) ",
      __FUNCTION__,
      p_regs->SNRS_CON1.val,
      p_regs->SNRS_SM_EDGE.val,
      p_regs->SNRS_YNLM.val,
      p_regs->SNRS_YIMP.val,
      p_regs->SNRS_YAD1.val,
      p_regs->SNRS_YAD2.val,
      p_regs->SNRS_IPC_VAR.val,
      p_regs->SNRS_IPC_EDGE.val,
      p_regs->SNRS_Y4LUT1.val,
      p_regs->SNRS_Y4LUT2.val,
      p_regs->SNRS_Y4LUT3.val,
      p_regs->SNRS_Y4LUT4.val,
      p_regs->SNRS_Y4LUT5.val,
      p_regs->SNRS_Y4LUT6.val,
      p_regs->SNRS_Y4LUT7.val,
      p_regs->SNRS_SLK1.val,
      p_regs->SNRS_SLK2.val,
      p_regs->SNRS_SLK3.val,
      p_regs->SNRS_SLK4.val,
      p_regs->SNRS_STD1.val,
      p_regs->SNRS_ACT1.val,
      p_regs->SNRS_ACT2.val,
      p_regs->SNRS_STDCON1.val,
      p_regs->SNRS_STDCON3.val,
      p_regs->SNRS_STDCON4.val,
      p_regs->SNRS_STDCON5.val,
      p_regs->SNRS_STDCON6.val,
      p_regs->SNRS_YLVL0.val,
      p_regs->SNRS_YLVL1.val,
      p_regs->SNRS_HF_COR.val,
      p_regs->SNRS_HF_ACT4.val,
      p_regs->SNRS_HF_ACT3.val,
      p_regs->SNRS_HF_ACT2.val,
      p_regs->SNRS_HF_ACT1.val,
      p_regs->SNRS_HF_LUMA4.val,
      p_regs->SNRS_HF_LUMA3.val,
      p_regs->SNRS_HF_LUMA2.val,
      p_regs->SNRS_HF_LUMA1.val,
      p_regs->SNRS_ACTC.val);

    for (int i = 0; i < 256; ++i) {
      MTKISPHAL_LOGD(
        "SNRS_TBL[%d](0x%08x)",
        i, p_regs->SNRS_TBL[i]);
    }
  }

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);
  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
template class HwBlockSNRS<img_snrs_d1>;



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
