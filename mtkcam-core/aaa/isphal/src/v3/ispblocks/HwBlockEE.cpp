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
#include <ispblocks/HwBlockEE.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockEE"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockEE<T>::HwBlockEE(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_EE);
}

template <class T>
int HwBlockEE<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();
  uint32_t myNameIdx = BaseClass::getBlockNameIdx();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
    isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                        : NSIspTuning::IDXCACHE_STAGE_P2;

  // assign msyuv reg
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ctrl->msyuv_ee_preg = p_regs;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  const bool is_enable_profile =
    ctrl->function_control.test(F_TOP_DB_MODULE_EE_D1);

  // decistion p2 EE
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // EE D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bEE_D1;
      const bool edge_mode_disable =
        (ctrl->base->edge_mode == isphal::v1_0::kEdgeModeOff);

      if (is_enable_dbg || !is_enable_profile || edge_mode_disable)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_EE;

      IMG_TOP_CONTROL_LOG("EE_D1",
          "adb(%d) profile(%d) edge_mode(%d)",
          !is_enable_dbg,
          is_enable_profile,
          !edge_mode_disable);

      HAL_LLD2_IF(debug_flag,
                  "%s en (%d, %d, %d), edge_mode(%d)",
                  myName.c_str(), is_enable_dbg,
                  is_enable_profile, edge_mode_disable,
                  ctrl->base->edge_mode);
    }
  }

  return 0;
}

template <class T>
int HwBlockEE<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram EE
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
int HwBlockEE<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* /* ctrl */,
                                int /* sub_module_idx */) {
  if (db_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  const DBType* _db_data = static_cast<const DBType*>(db_data);

  SET_REG_FROM_DB_PTR(EE_AI_CTRL, _db_data, EE_AI_GAIN_EN);
  SET_REG_FROM_DB_PTR(EE_AI_CTRL, _db_data, EE_AI_GAIN_PBC_LINK);
  SET_REG_FROM_DB_PTR(EE_BLND_CTRL_1, _db_data, EE_H1_DI_BLND_OFST);
  SET_REG_FROM_DB_PTR(EE_BLND_CTRL_1, _db_data, EE_H2_DI_BLND_OFST);
  SET_REG_FROM_DB_PTR(EE_BLND_CTRL_1, _db_data, EE_H3_DI_BLND_OFST);
  SET_REG_FROM_DB_PTR(EE_BLND_CTRL_2, _db_data, EE_H1_DI_BLND_SL);
  SET_REG_FROM_DB_PTR(EE_BLND_CTRL_2, _db_data, EE_H2_DI_BLND_SL);
  SET_REG_FROM_DB_PTR(EE_BLND_CTRL_2, _db_data, EE_H3_DI_BLND_SL);
  SET_REG_FROM_DB_PTR(EE_BLND_CTRL_2, _db_data, EE_HX_ISO_BLND_RAT);
  SET_REG_FROM_DB_PTR(EE_CORE_CTRL, _db_data, EE_H1_FLT_CORE_TH);
  SET_REG_FROM_DB_PTR(EE_CORE_CTRL, _db_data, EE_H2_FLT_CORE_TH);
  SET_REG_FROM_DB_PTR(EE_CORE_CTRL, _db_data, EE_H3_FLT_CORE_TH);
  SET_REG_FROM_DB_PTR(EE_CORE_CTRL, _db_data, EE_FLT_CORE_TH);
  SET_REG_FROM_DB_PTR(EE_GN_CTRL_1, _db_data, EE_H1_GN);
  SET_REG_FROM_DB_PTR(EE_GN_CTRL_1, _db_data, EE_H2_GN);
  SET_REG_FROM_DB_PTR(EE_GN_CTRL_1, _db_data, EE_H3_GN);
  SET_REG_FROM_DB_PTR(EE_GN_CTRL_1, _db_data, EE_LUMA_MOD_Y6);
  SET_REG_FROM_DB_PTR(EE_LUMA_CTRL_1, _db_data, EE_LUMA_MOD_Y0);
  SET_REG_FROM_DB_PTR(EE_LUMA_CTRL_1, _db_data, EE_LUMA_MOD_Y1);
  SET_REG_FROM_DB_PTR(EE_LUMA_CTRL_1, _db_data, EE_LUMA_MOD_Y2);
  SET_REG_FROM_DB_PTR(EE_LUMA_CTRL_1, _db_data, EE_LUMA_MOD_EN);
  SET_REG_FROM_DB_PTR(EE_LUMA_CTRL_2, _db_data, EE_LUMA_MOD_Y3);
  SET_REG_FROM_DB_PTR(EE_LUMA_CTRL_2, _db_data, EE_LUMA_MOD_Y4);
  SET_REG_FROM_DB_PTR(EE_LUMA_CTRL_2, _db_data, EE_LUMA_MOD_Y5);
  SET_REG_FROM_DB_PTR(EE_LUMA_SLNK_CTRL, _db_data, EE_SLNK_GN_Y0);
  SET_REG_FROM_DB_PTR(EE_LUMA_SLNK_CTRL, _db_data, EE_SLNK_GN_Y1);
  SET_REG_FROM_DB_PTR(EE_LUMA_SLNK_CTRL, _db_data, EE_SLNK_GN_Y2);
  SET_REG_FROM_DB_PTR(EE_LUMA_SLNK_CTRL, _db_data, EE_GLUT_LINK_EN);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_1, _db_data, EE_GLUT_S1);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_1, _db_data, EE_GLUT_X1);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_1, _db_data, EE_GLUT_Y1);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_2, _db_data, EE_GLUT_S2);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_2, _db_data, EE_GLUT_X2);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_2, _db_data, EE_GLUT_Y2);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_3, _db_data, EE_GLUT_S3);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_3, _db_data, EE_GLUT_X3);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_3, _db_data, EE_GLUT_Y3);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_4, _db_data, EE_GLUT_S4);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_4, _db_data, EE_GLUT_X4);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_4, _db_data, EE_GLUT_Y4);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_5, _db_data, EE_GLUT_S5);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_5, _db_data, EE_GLUT_SL_DEC_Y);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_6, _db_data, EE_GLUT_TH_OVR);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_6, _db_data, EE_GLUT_TH_UND);
  SET_REG_FROM_DB_PTR(EE_GLUT_CTRL_6, _db_data, EE_GLUT_TH_MIN);
  SET_REG_FROM_DB_PTR(EE_ARTIFACT_CTRL, _db_data, EE_RESP_SMO_STR);
  SET_REG_FROM_DB_PTR(EE_ARTIFACT_CTRL, _db_data, EE_OVRSH_CLIP_STR);
  SET_REG_FROM_DB_PTR(EE_ARTIFACT_CTRL, _db_data, EE_DOT_REDUC_AMNT);
  SET_REG_FROM_DB_PTR(EE_ARTIFACT_CTRL, _db_data, EE_DOT_TH);
  SET_REG_FROM_DB_PTR(EE_CLIP_CTRL, _db_data, EE_RESP_CLIP);
  SET_REG_FROM_DB_PTR(EE_CLIP_CTRL, _db_data, EE_RESP_CLIP_LUMA_SPC_TH);
  SET_REG_FROM_DB_PTR(EE_CLIP_CTRL, _db_data, EE_RESP_CLIP_LUMA_LWB);
  SET_REG_FROM_DB_PTR(EE_CLIP_CTRL, _db_data, EE_RESP_CLIP_LUMA_UPB);
  SET_REG_FROM_DB_PTR(EE_GN_CTRL_2, _db_data, EE_MASTER_GN_NEG);
  SET_REG_FROM_DB_PTR(EE_GN_CTRL_2, _db_data, EE_MASTER_GN_POS);
  SET_REG_FROM_DB_PTR(EE_ST_CTRL_1, _db_data, EE_ST_UB);
  SET_REG_FROM_DB_PTR(EE_ST_CTRL_1, _db_data, EE_ST_LB);
  SET_REG_FROM_DB_PTR(EE_ST_CTRL_2, _db_data, EE_ST_SL_CE);
  SET_REG_FROM_DB_PTR(EE_ST_CTRL_2, _db_data, EE_ST_OFST_CE);
  SET_REG_FROM_DB_PTR(EE_ST_CTRL_2, _db_data, EE_ST_SL_RESP);
  SET_REG_FROM_DB_PTR(EE_ST_CTRL_2, _db_data, EE_ST_OFST_RESP);
  SET_REG_FROM_DB_PTR(EE_CE_CTRL, _db_data, EE_LUMA_LMT_DIFF);
  SET_REG_FROM_DB_PTR(EE_CE_CTRL, _db_data, EE_LUMA_CNTST_LV);
  SET_REG_FROM_DB_PTR(EE_CE_CTRL, _db_data, EE_LUMA_MINI);
  SET_REG_FROM_DB_PTR(EE_CE_CTRL, _db_data, EE_LUMA_MAXI);
  SET_REG_FROM_DB_PTR(EE_CE_CTRL, _db_data, EE_CHR_CNTST_LV);
  SET_REG_FROM_DB_PTR(EE_CE_CTRL, _db_data, EE_CHR_MINI);
  SET_REG_FROM_DB_PTR(EE_CE_CTRL, _db_data, EE_CHR_MAXI);
  SET_REG_FROM_DB_PTR(EE_CE_SL_CTRL, _db_data, EE_CE_SLMOD_EN);
  SET_REG_FROM_DB_PTR(EE_CE_SL_CTRL, _db_data, EE_CE_SLMOD_Y1);
  SET_REG_FROM_DB_PTR(EE_CE_SL_CTRL, _db_data, EE_CE_SLMOD_Y2);
  SET_REG_FROM_DB_PTR(EE_CBOOST_CTRL_1, _db_data, EE_CBOOST_LMT_U);
  SET_REG_FROM_DB_PTR(EE_CBOOST_CTRL_1, _db_data, EE_CBOOST_LMT_L);
  SET_REG_FROM_DB_PTR(EE_CBOOST_CTRL_1, _db_data, EE_CBOOST_GAIN);
  SET_REG_FROM_DB_PTR(EE_CBOOST_CTRL_1, _db_data, EE_CBOOST_EN);
  SET_REG_FROM_DB_PTR(EE_CBOOST_CTRL_2, _db_data, EE_CBOOST_YCONST);
  SET_REG_FROM_DB_PTR(EE_CBOOST_CTRL_2, _db_data, EE_CBOOST_YOFFSET);
  SET_REG_FROM_DB_PTR(EE_CBOOST_CTRL_2, _db_data, EE_CBOOST_YOFFSET_SEL);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_0, _db_data, EE_PBC1_LUMA_THL);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_0, _db_data, EE_PBC1_EDS_EN);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_0, _db_data, EE_PBC1_EN);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_0, _db_data, EE_PBC_EDS_SL);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_0, _db_data, EE_PBC_EDS_TH);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_0, _db_data, EE_PBC_EN);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_1, _db_data, EE_PBC1_HUE_THH);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_1, _db_data, EE_PBC1_HUE_THL);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_1, _db_data, EE_PBC1_LUMA_SL);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_1, _db_data, EE_PBC1_LUMA_THH);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_2, _db_data, EE_PBC1_SAT_SL);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_2, _db_data, EE_PBC1_SAT_THH);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_2, _db_data, EE_PBC1_SAT_THL);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_2, _db_data, EE_PBC1_HUE_SL);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_3, _db_data, EE_PBC1_AI_GAIN_SL);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_3, _db_data, EE_PBC1_AI_GAIN_THH);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_3, _db_data, EE_PBC1_AI_GAIN_THL);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_4, _db_data, EE_PBC1_LPF_GAIN);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_4, _db_data, EE_PBC1_LPF_EN);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_4, _db_data, EE_PBC1_EDGE_EN);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_4, _db_data, EE_PBC1_EDGE_SLOPE);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_4, _db_data, EE_PBC1_EDGE_THR);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_4, _db_data, EE_PBC1_CONF_GAIN);
  SET_REG_FROM_DB_PTR(EE_PBC1_CTRL_4, _db_data, EE_PBC1_GAIN);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_0, _db_data, EE_PBC2_LUMA_THL);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_0, _db_data, EE_PBC2_EDS_EN);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_0, _db_data, EE_PBC2_EN);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_1, _db_data, EE_PBC2_HUE_THH);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_1, _db_data, EE_PBC2_HUE_THL);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_1, _db_data, EE_PBC2_LUMA_SL);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_1, _db_data, EE_PBC2_LUMA_THH);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_2, _db_data, EE_PBC2_SAT_SL);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_2, _db_data, EE_PBC2_SAT_THH);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_2, _db_data, EE_PBC2_SAT_THL);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_2, _db_data, EE_PBC2_HUE_SL);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_3, _db_data, EE_PBC2_AI_GAIN_SL);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_3, _db_data, EE_PBC2_AI_GAIN_THH);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_3, _db_data, EE_PBC2_AI_GAIN_THL);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_4, _db_data, EE_PBC2_LPF_GAIN);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_4, _db_data, EE_PBC2_LPF_EN);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_4, _db_data, EE_PBC2_EDGE_EN);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_4, _db_data, EE_PBC2_EDGE_SLOPE);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_4, _db_data, EE_PBC2_EDGE_THR);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_4, _db_data, EE_PBC2_CONF_GAIN);
  SET_REG_FROM_DB_PTR(EE_PBC2_CTRL_4, _db_data, EE_PBC2_GAIN);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_0, _db_data, EE_PBC3_LUMA_THL);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_0, _db_data, EE_PBC3_EDS_EN);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_0, _db_data, EE_PBC3_EN);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_1, _db_data, EE_PBC3_HUE_THH);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_1, _db_data, EE_PBC3_HUE_THL);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_1, _db_data, EE_PBC3_LUMA_SL);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_1, _db_data, EE_PBC3_LUMA_THH);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_2, _db_data, EE_PBC3_SAT_SL);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_2, _db_data, EE_PBC3_SAT_THH);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_2, _db_data, EE_PBC3_SAT_THL);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_2, _db_data, EE_PBC3_HUE_SL);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_3, _db_data, EE_PBC3_AI_GAIN_SL);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_3, _db_data, EE_PBC3_AI_GAIN_THH);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_3, _db_data, EE_PBC3_AI_GAIN_THL);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_4, _db_data, EE_PBC3_LPF_GAIN);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_4, _db_data, EE_PBC3_LPF_EN);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_4, _db_data, EE_PBC3_EDGE_EN);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_4, _db_data, EE_PBC3_EDGE_SLOPE);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_4, _db_data, EE_PBC3_EDGE_THR);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_4, _db_data, EE_PBC3_CONF_GAIN);
  SET_REG_FROM_DB_PTR(EE_PBC3_CTRL_4, _db_data, EE_PBC3_GAIN);

  return 0;
}

template<class T>
int HwBlockEE<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // update the internal register data
  p_regs->EE_TOP_CTRL.bits.EE_OUT_EDGE_SEL = is_enable;

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  BaseClass::getIspTuningCustom()->getLevelTuningResult(
    eEE_Level_Tuning, ctrl->base->edge_level,
    reinterpret_cast<void*>(p_regs), sizeof(RegType));

  int32_t DB_logEnable =
    mtk::isphal::GET_PROP("vendor.isp.db_apply_log", 0);

#if EN_CONTENT_SMART_INPUT
  const bool is_enable_ai_gain =
    ctrl->function_control.test(F_TOP_DB_MODULE_AI_GAIN);

  p_regs->EE_AI_CTRL.bits.EE_AI_GAIN_EN &= is_enable_ai_gain;
#else
  p_regs->EE_AI_CTRL.bits.EE_AI_GAIN_EN = 0;
#endif
  if (DB_logEnable) {
    HAL_LLD1(
      "EE reg "
      "EE_AI_CTRL(0x%08x) "
      "EE_BLND_CTRL_1(0x%08x) "
      "EE_BLND_CTRL_2(0x%08x) "
      "EE_CORE_CTRL(0x%08x) "
      "EE_GN_CTRL_1(0x%08x) "
      "EE_LUMA_CTRL_1(0x%08x) "
      "EE_LUMA_CTRL_2(0x%08x) "
      "EE_LUMA_SLNK_CTRL(0x%08x) "
      "EE_GLUT_CTRL_1(0x%08x) "
      "EE_GLUT_CTRL_2(0x%08x) "
      "EE_GLUT_CTRL_3(0x%08x) "
      "EE_GLUT_CTRL_4(0x%08x) "
      "EE_GLUT_CTRL_5(0x%08x) "
      "EE_GLUT_CTRL_6(0x%08x) "
      "EE_ARTIFACT_CTRL(0x%08x) "
      "EE_CLIP_CTRL(0x%08x) "
      "EE_GN_CTRL_2(0x%08x) "
      "EE_ST_CTRL_1(0x%08x) "
      "EE_ST_CTRL_2(0x%08x) "
      "EE_CE_CTRL(0x%08x) "
      "EE_CE_SL_CTRL(0x%08x) "
      "EE_CBOOST_CTRL_1(0x%08x) "
      "EE_CBOOST_CTRL_2(0x%08x) "
      "EE_PBC1_CTRL_0(0x%08x) "
      "EE_PBC1_CTRL_1(0x%08x) "
      "EE_PBC1_CTRL_2(0x%08x) "
      "EE_PBC1_CTRL_3(0x%08x) "
      "EE_PBC1_CTRL_4(0x%08x) "
      "EE_PBC2_CTRL_0(0x%08x) "
      "EE_PBC2_CTRL_1(0x%08x) "
      "EE_PBC2_CTRL_2(0x%08x) "
      "EE_PBC2_CTRL_3(0x%08x) "
      "EE_PBC2_CTRL_4(0x%08x) "
      "EE_PBC3_CTRL_0(0x%08x) "
      "EE_PBC3_CTRL_1(0x%08x) "
      "EE_PBC3_CTRL_2(0x%08x) "
      "EE_PBC3_CTRL_3(0x%08x) ",
      "EE_PBC3_CTRL_4(0x%08x) ",
      p_regs->EE_AI_CTRL.val,
      p_regs->EE_BLND_CTRL_1.val,
      p_regs->EE_BLND_CTRL_2.val,
      p_regs->EE_CORE_CTRL.val,
      p_regs->EE_GN_CTRL_1.val,
      p_regs->EE_LUMA_CTRL_1.val,
      p_regs->EE_LUMA_CTRL_2.val,
      p_regs->EE_LUMA_SLNK_CTRL.val,
      p_regs->EE_GLUT_CTRL_1.val,
      p_regs->EE_GLUT_CTRL_2.val,
      p_regs->EE_GLUT_CTRL_3.val,
      p_regs->EE_GLUT_CTRL_4.val,
      p_regs->EE_GLUT_CTRL_5.val,
      p_regs->EE_GLUT_CTRL_6.val,
      p_regs->EE_ARTIFACT_CTRL.val,
      p_regs->EE_CLIP_CTRL.val,
      p_regs->EE_GN_CTRL_2.val,
      p_regs->EE_ST_CTRL_1.val,
      p_regs->EE_ST_CTRL_2.val,
      p_regs->EE_CE_CTRL.val,
      p_regs->EE_CE_SL_CTRL.val,
      p_regs->EE_CBOOST_CTRL_1.val,
      p_regs->EE_CBOOST_CTRL_2.val,
      p_regs->EE_PBC1_CTRL_0.val,
      p_regs->EE_PBC1_CTRL_1.val,
      p_regs->EE_PBC1_CTRL_2.val,
      p_regs->EE_PBC1_CTRL_3.val,
      p_regs->EE_PBC1_CTRL_4.val,
      p_regs->EE_PBC2_CTRL_0.val,
      p_regs->EE_PBC2_CTRL_1.val,
      p_regs->EE_PBC2_CTRL_2.val,
      p_regs->EE_PBC2_CTRL_3.val,
      p_regs->EE_PBC2_CTRL_4.val,
      p_regs->EE_PBC3_CTRL_0.val,
      p_regs->EE_PBC3_CTRL_1.val,
      p_regs->EE_PBC3_CTRL_2.val,
      p_regs->EE_PBC3_CTRL_3.val,
      p_regs->EE_PBC3_CTRL_4.val);
  }
  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_EE_D1
template class HwBlockEE<img_ee_d1>;
#endif


};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
