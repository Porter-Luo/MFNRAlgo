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
#include <ispblocks/HwBlockCNR.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockCNR"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

/*
  struct mtk_img_uapi_cnr_param_prot {
    __u32 cnr_cnr_slk_link;
    __u32 cnr_cnr_ver_c_ref_y;
    __u32 cnr_cnr_scale_mode;
    __u32 cnr_video_mode;
    __u32 cnr_lbit_mode;
    __u32 cnr_mode;
    __u32 cnr_spk_en;
    __u32 cnr_cnr_enc;

  }; */

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockCNR<T>::HwBlockCNR(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()),
    m_debug_cnr(false),
    m_debug_ccr(false),
    m_debug_abf(false),
    m_debug_bok(false) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_CNR);
}

template <class T>
int HwBlockCNR<T>::decision(TuningBuffer* tuning_buf,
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

  // get msyuv pointer
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ctrl->msyuv_cnr_preg = p_regs;

  // decistion p2 CNR
  // cast to version based tuning data provider
  const bool is_enable_profile_cnr =
    ctrl->function_control.test(F_TOP_DB_MODULE_CNR_D1);
  const bool is_enable_profile_bok =
    ctrl->function_control.test(F_TOP_DB_MODULE_CNR_MODE_D1A);

  m_debug_cnr = ctrl->debug_ctl_disable.bCNR_CNR_D1;
  m_debug_ccr = ctrl->debug_ctl_disable.bCNR_CCR_D1;
  m_debug_abf = ctrl->debug_ctl_disable.bCNR_ABF_D1;
  m_debug_bok = ctrl->debug_ctl_disable.bCNR_BOK_D1;

  bool nr_mode_disable_control =
      (ctrl->base_imgsys->nr_mode == kNoiseReductionModeOff);

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    // decision
    if (sub_gid == GroupType::SubGroupId_D1) {
      // CNR D1
      if (m_debug_cnr || (!is_enable_profile_cnr))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_CNR_CNR;

      IMG_TOP_CONTROL_LOG("CNR_CNR_D1",
          "adb disable(%d) profile(%d)",
          m_debug_cnr,
          is_enable_profile_cnr);

      IMG_TOP_CONTROL_LOG("CNR_CCR_D1",
          "adb disable(%d)",
          m_debug_ccr);

      IMG_TOP_CONTROL_LOG("CNR_ABF_D1",
          "adb disable(%d)",
          m_debug_abf);

      IMG_TOP_CONTROL_LOG("CNR_BOK_D1",
          "adb disable(%d) profile(%d)",
          m_debug_bok,
          is_enable_profile_bok);
    }
  }
  return 0;
}

template <class T>
int HwBlockCNR<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  AAA_TRACE_D("HwBlockCNR_getNvram");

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

  int ret_cnr = 0, ret_ccr = 0, ret_abf = 0;

  // get Nvram CNR
  // cast to version based tuning data provider
  auto _provider = static_cast<TuningProviderType*>(provider);
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    // CNR
    {
      DBType db_data = {};
      auto err = _provider->readData<GroupType, DBType>(
        &db_data, e_stage, sub_gid, ctrl);
      ret_cnr = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleCNR);
    }
    // CCR
    {
      DBType_CCR db_data = {};
      auto err = _provider->readData<GroupType_CCR, DBType_CCR>(
        &db_data, e_stage, sub_gid, ctrl);
      ret_cnr = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleCCR);
    }
    // ABF
    {
      DBType_ABF db_data = {};
      auto err = _provider->readData<GroupType_ABF, DBType_ABF>(
        &db_data, e_stage, sub_gid, ctrl);
      ret_cnr = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleABF);
    }
  }

  AAA_TRACE_END_D;

  if ((ret_cnr != -1) && (ret_ccr != -1) && (ret_abf != -1))
    return 0;
  else
    return -1;
}

template <class T>
int HwBlockCNR<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* /* ctrl */,
                                int sub_module_idx) {
  if (db_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  if (sub_module_idx == kSubModuleCNR) {
    const DBType* _db_data = static_cast<const DBType*>(db_data);

    SET_REG_FROM_DB_PTR(CNR_CNR_CTRL, _db_data, CNR_CNR_ENC);
    SET_REG_FROM_DB_PTR(CNR_CNR_CTRL, _db_data, CNR_SPK_EN);
    SET_REG_FROM_DB_PTR(CNR_CNR_CTRL, _db_data, CNR_MODE);
    SET_REG_FROM_DB_PTR(CNR_CNR_CTRL, _db_data, CNR_LBIT_MODE);
    SET_REG_FROM_DB_PTR(CNR_CNR_CTRL, _db_data, CNR_VIDEO_MODE);
    SET_REG_FROM_DB_PTR(CNR_CNR_CTRL, _db_data, CNR_CNR_SCALE_MODE);
    SET_REG_FROM_DB_PTR(CNR_CNR_CTRL, _db_data, CNR_CNR_VER_C_REF_Y);
    SET_REG_FROM_DB_PTR(CNR_CNR_CTRL, _db_data, CNR_CNR_SLK_LINK);
    SET_REG_FROM_DB_PTR(CNR_CNR_CTRL, _db_data, CNR_TILE_EDGE);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT1, _db_data, CNR_CNR_Y_CPX1);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT1, _db_data, CNR_CNR_Y_CPX2);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT1, _db_data, CNR_CNR_Y_CPX3);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT2, _db_data, CNR_CNR_Y_SCALE_CPY0);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT2, _db_data, CNR_CNR_Y_SCALE_CPY1);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT2, _db_data, CNR_CNR_Y_SCALE_CPY2);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT2, _db_data, CNR_CNR_Y_SCALE_CPY3);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT3, _db_data, CNR_CNR_Y_SCALE_SP0);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT3, _db_data, CNR_CNR_Y_SCALE_SP1);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT3, _db_data, CNR_CNR_Y_SCALE_SP2);
    SET_REG_FROM_DB_PTR(CNR_CNR_YLUT3, _db_data, CNR_CNR_Y_SCALE_SP3);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT1, _db_data, CNR_CNR_SLK_X1);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT1, _db_data, CNR_CNR_SLK_X2);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT1, _db_data, CNR_CNR_SLK_X3);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT2, _db_data, CNR_CNR_SLK_GAIN0);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT2, _db_data, CNR_CNR_SLK_GAIN1);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT2, _db_data, CNR_CNR_SLK_GAIN2);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT2, _db_data, CNR_CNR_SLK_GAIN3);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT3, _db_data, CNR_CNR_SLK_SP0);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT3, _db_data, CNR_CNR_SLK_SP1);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT3, _db_data, CNR_CNR_SLK_SP2);
    SET_REG_FROM_DB_PTR(CNR_CNR_SLUT3, _db_data, CNR_CNR_SLK_SP3);
    SET_REG_FROM_DB_PTR(CNR_CNR_RNG1, _db_data, CNR_CNR_FLT_RNG1);
    SET_REG_FROM_DB_PTR(CNR_CNR_RNG1, _db_data, CNR_CNR_FLT_RNG2);
    SET_REG_FROM_DB_PTR(CNR_CNR_RNG2, _db_data, CNR_CNR_FLT_RNG3);
    SET_REG_FROM_DB_PTR(CNR_CNR_RNG2, _db_data, CNR_CNR_FLT_RNG4);
    SET_REG_FROM_DB_PTR(CNR_CNR_RNG2, _db_data, CNR_CNR_FLT_RNG_ACC);
    SET_REG_FROM_DB_PTR(CNR_CNR_STD1, _db_data, CNR_CNR_CB_STD);
    SET_REG_FROM_DB_PTR(CNR_CNR_STD1, _db_data, CNR_CNR_CR_STD);
    SET_REG_FROM_DB_PTR(CNR_CNR_STD2, _db_data, CNR_CNR_C_REF_Y_STD);
    SET_REG_FROM_DB_PTR(CNR_CNR_STD2, _db_data, CNR_CNR_C_REF_Y_EDGE_STD);
    SET_REG_FROM_DB_PTR(CNR_CNR_LLUT1, _db_data, CNR_CNR_C_LDT_GAIN_COV_X1);
    SET_REG_FROM_DB_PTR(CNR_CNR_LLUT1, _db_data, CNR_CNR_C_LDT_GAIN_COV_X2);
    SET_REG_FROM_DB_PTR(CNR_CNR_LLUT1, _db_data, CNR_CNR_C_LDT_GAIN_COV_Y1);
    SET_REG_FROM_DB_PTR(CNR_CNR_LLUT1, _db_data, CNR_CNR_C_LDT_GAIN_COV_Y2);
    SET_REG_FROM_DB_PTR(CNR_CNR_LLUT2, _db_data, CNR_CNR_C_LDT_GAIN_VAR_X1);
    SET_REG_FROM_DB_PTR(CNR_CNR_LLUT2, _db_data, CNR_CNR_C_LDT_GAIN_VAR_X2);
    SET_REG_FROM_DB_PTR(CNR_CNR_LLUT2, _db_data, CNR_CNR_C_LDT_GAIN_VAR_Y1);
    SET_REG_FROM_DB_PTR(CNR_CNR_LLUT2, _db_data, CNR_CNR_C_LDT_GAIN_VAR_Y2);
    SET_REG_FROM_DB_PTR(CNR_CNR_LLUT3, _db_data, CNR_CNR_C_LDT_GAIN_COV_SP);
    SET_REG_FROM_DB_PTR(CNR_CNR_LLUT3, _db_data, CNR_CNR_C_LDT_GAIN_VAR_SP);
    SET_REG_FROM_DB_PTR(CNR_CNR_CBLD, _db_data, CNR_CNR_C_BLD);
    SET_REG_FROM_DB_PTR(CNR_CNR_CBLD, _db_data, CNR_CNR_SLK_C_GAIN);
    SET_REG_FROM_DB_PTR(CNR_CNR_CBLD, _db_data, CNR_CNR_C_DITH_U);
    SET_REG_FROM_DB_PTR(CNR_CNR_CBLD, _db_data, CNR_CNR_C_DITH_V);
    SET_REG_FROM_DB_PTR(CNR_CNR_CBLD, _db_data, CNR_CNR_C_SM_EDGE);
    SET_REG_FROM_DB_PTR(CNR_CNR_CBLD, _db_data, CNR_CNR_C_SM_EDGE_STR);
    SET_REG_FROM_DB_PTR(CNR_CNR_CBLD, _db_data, CNR_CNR_C_STD_V_GAIN);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED1, _db_data, CNR_SPK_COR_TH);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED1, _db_data, CNR_SPK_COR_SL);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED1, _db_data, CNR_SPK_MCD_TH);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED1, _db_data, CNR_SPK_MCD_SL);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED1, _db_data, CNR_SPK_LCL_TH);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED2, _db_data, CNR_SPK_LCL_SL);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED2, _db_data, CNR_SPK_LCL_LV);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED2, _db_data, CNR_SPK_SCL_TH);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED2, _db_data, CNR_SPK_SCL_SL);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED2, _db_data, CNR_SPK_SCL_LV);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED3, _db_data, CNR_SPK_NCL_TH);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED3, _db_data, CNR_SPK_NCL_SL);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED3, _db_data, CNR_SPK_NCL_LV);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED3, _db_data, CNR_SPK_VAR);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED3, _db_data, CNR_SPK_Y0);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED4, _db_data, CNR_SPK_Y1);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED4, _db_data, CNR_SPK_Y2);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED4, _db_data, CNR_SPK_Y3);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED4, _db_data, CNR_SPK_Y4);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED5, _db_data, CNR_SPK_LCL_OFT);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED5, _db_data, CNR_SPK_SCL_OFT);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED5, _db_data, CNR_SPK_NCL_OFT);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED6, _db_data, CNR_SPK_DK_Y1);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED6, _db_data, CNR_SPK_DK_Y2);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED6, _db_data, CNR_SPK_DK_Y3);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED6, _db_data, CNR_SPK_DK_Y4);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED7, _db_data, CNR_SPK_LCL_LV_CEN);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED7, _db_data, CNR_SPK_SCL_LV_CEN);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED7, _db_data, CNR_SPK_NCL_LV_CEN);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED7, _db_data, CNR_SPK_DK_Y0);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED8, _db_data, CNR_SPK_OUT_TH);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED8, _db_data, CNR_SPK_BND_SL);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED8, _db_data, CNR_SPK_BND_TH_LO);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED8, _db_data, CNR_SPK_BND_TH_HI);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED8, _db_data, CNR_SPK_BND_TH_EDGE);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED9, _db_data, CNR_SPK_EDG_TH);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED9, _db_data, CNR_SPK_EDG_SL);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED9, _db_data, CNR_SPK_LINE_X0);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED9, _db_data, CNR_SPK_LINE_TH0);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED9, _db_data, CNR_SPK_LINE_TH1);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED10, _db_data, CNR_SPK_LINE_SL0);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED10, _db_data, CNR_SPK_LINE_TH_SL);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED10, _db_data, CNR_SPK_LM_WT);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED11, _db_data, CNR_SPK_SLK_LINK);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED11, _db_data, CNR_SPK_SLK_X1);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED11, _db_data, CNR_SPK_SLK_X2);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED11, _db_data, CNR_SPK_SLK_X3);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED12, _db_data, CNR_SPK_SLK_GAIN0);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED12, _db_data, CNR_SPK_SLK_GAIN1);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED12, _db_data, CNR_SPK_SLK_GAIN2);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED12, _db_data, CNR_SPK_SLK_GAIN3);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED13, _db_data, CNR_SPK_SLK_SP0);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED13, _db_data, CNR_SPK_SLK_SP1);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED13, _db_data, CNR_SPK_SLK_SP2);
    SET_REG_FROM_DB_PTR(CNR_CNR_MED13, _db_data, CNR_SPK_SLK_SP3);
  } else if (sub_module_idx == kSubModuleCCR) {
    const DBType_CCR* _db_data = static_cast<const DBType_CCR*>(db_data);

    SET_REG_FROM_DB_PTR(CNR_CCR_CON, _db_data, CNR_CCR_EN);
    SET_REG_FROM_DB_PTR(CNR_CCR_CON, _db_data, CNR_CCR_SLK_LINK);
    SET_REG_FROM_DB_PTR(CNR_CCR_CON, _db_data, CNR_CCR_SLK_MODE);
    SET_REG_FROM_DB_PTR(CNR_CCR_CON, _db_data, CNR_CCR_OR_MODE);
    SET_REG_FROM_DB_PTR(CNR_CCR_CON, _db_data, CNR_CCR_UV_GAIN_MODE);
    SET_REG_FROM_DB_PTR(CNR_CCR_CON, _db_data, CNR_CCR_UV_GAIN2);
    SET_REG_FROM_DB_PTR(CNR_CCR_CON, _db_data, CNR_CCR_Y_CPX3);
    SET_REG_FROM_DB_PTR(CNR_CCR_SAT_CTRL, _db_data, CNR_CCR_MODE);
    SET_REG_FROM_DB_PTR(CNR_CCR_SAT_CTRL, _db_data, CNR_CCR_CEN_U);
    SET_REG_FROM_DB_PTR(CNR_CCR_SAT_CTRL, _db_data, CNR_CCR_CEN_V);
    SET_REG_FROM_DB_PTR(CNR_CCR_YLUT, _db_data, CNR_CCR_Y_CPX1);
    SET_REG_FROM_DB_PTR(CNR_CCR_YLUT, _db_data, CNR_CCR_Y_CPX2);
    SET_REG_FROM_DB_PTR(CNR_CCR_YLUT, _db_data, CNR_CCR_Y_SP1);
    SET_REG_FROM_DB_PTR(CNR_CCR_YLUT, _db_data, CNR_CCR_Y_CPY1);
    SET_REG_FROM_DB_PTR(CNR_CCR_UVLUT, _db_data, CNR_CCR_UV_X1);
    SET_REG_FROM_DB_PTR(CNR_CCR_UVLUT, _db_data, CNR_CCR_UV_X2);
    SET_REG_FROM_DB_PTR(CNR_CCR_UVLUT, _db_data, CNR_CCR_UV_X3);
    SET_REG_FROM_DB_PTR(CNR_CCR_UVLUT, _db_data, CNR_CCR_UV_GAIN1);
    SET_REG_FROM_DB_PTR(CNR_CCR_YLUT2, _db_data, CNR_CCR_Y_SP0);
    SET_REG_FROM_DB_PTR(CNR_CCR_YLUT2, _db_data, CNR_CCR_Y_SP2);
    SET_REG_FROM_DB_PTR(CNR_CCR_YLUT2, _db_data, CNR_CCR_Y_CPY0);
    SET_REG_FROM_DB_PTR(CNR_CCR_YLUT2, _db_data, CNR_CCR_Y_CPY2);
    SET_REG_FROM_DB_PTR(CNR_CCR_UVLUT_SP, _db_data, CNR_CCR_UV_GAIN_SP1);
    SET_REG_FROM_DB_PTR(CNR_CCR_UVLUT_SP, _db_data, CNR_CCR_UV_GAIN_SP2);
    SET_REG_FROM_DB_PTR(CNR_CCR_HUE1, _db_data, CNR_CCR_HUE_X1);
    SET_REG_FROM_DB_PTR(CNR_CCR_HUE1, _db_data, CNR_CCR_HUE_X2);
    SET_REG_FROM_DB_PTR(CNR_CCR_HUE2, _db_data, CNR_CCR_HUE_X3);
    SET_REG_FROM_DB_PTR(CNR_CCR_HUE2, _db_data, CNR_CCR_HUE_X4);
    SET_REG_FROM_DB_PTR(CNR_CCR_HUE3, _db_data, CNR_CCR_HUE_SP1);
    SET_REG_FROM_DB_PTR(CNR_CCR_HUE3, _db_data, CNR_CCR_HUE_SP2);
    SET_REG_FROM_DB_PTR(CNR_CCR_HUE3, _db_data, CNR_CCR_HUE_GAIN1);
    SET_REG_FROM_DB_PTR(CNR_CCR_HUE3, _db_data, CNR_CCR_HUE_GAIN2);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT1, _db_data, CNR_CCR_SLK_X1);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT1, _db_data, CNR_CCR_SLK_X2);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT1, _db_data, CNR_CCR_SLK_X3);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT2, _db_data, CNR_CCR_SLK_GAIN0);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT2, _db_data, CNR_CCR_SLK_GAIN1);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT2, _db_data, CNR_CCR_SLK_GAIN2);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT2, _db_data, CNR_CCR_SLK_GAIN3);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT3, _db_data, CNR_CCR_SLK_SP0);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT3, _db_data, CNR_CCR_SLK_SP1);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT3, _db_data, CNR_CCR_SLK_SP2);
    SET_REG_FROM_DB_PTR(CNR_CCR_L4LUT3, _db_data, CNR_CCR_SLK_SP3);
  } else if (sub_module_idx == kSubModuleABF) {
    const DBType_ABF* _db_data = static_cast<const DBType_ABF*>(db_data);

    SET_REG_FROM_DB_PTR(CNR_ABF_CON1, _db_data, CNR_ABF_EN);
    SET_REG_FROM_DB_PTR(CNR_ABF_CON1, _db_data, CNR_ABF_BIL_IDX);
    SET_REG_FROM_DB_PTR(CNR_ABF_CON1, _db_data, CNR_ABF_NSR_IDX);
    SET_REG_FROM_DB_PTR(CNR_ABF_CON2, _db_data, CNR_ABF_BF_U_OFST);
    SET_REG_FROM_DB_PTR(CNR_ABF_CON2, _db_data, CNR_ABF_NSR_R2_GAIN);
    SET_REG_FROM_DB_PTR(CNR_ABF_CON2, _db_data, CNR_ABF_NSR_R1_GAIN);
    SET_REG_FROM_DB_PTR(CNR_ABF_RCON, _db_data, CNR_ABF_R1);
    SET_REG_FROM_DB_PTR(CNR_ABF_RCON, _db_data, CNR_ABF_R2);
    SET_REG_FROM_DB_PTR(CNR_ABF_YLUT, _db_data, CNR_ABF_Y0);
    SET_REG_FROM_DB_PTR(CNR_ABF_YLUT, _db_data, CNR_ABF_Y1);
    SET_REG_FROM_DB_PTR(CNR_ABF_YLUT, _db_data, CNR_ABF_Y2);
    SET_REG_FROM_DB_PTR(CNR_ABF_YLUT, _db_data, CNR_ABF_Y3);
    SET_REG_FROM_DB_PTR(CNR_ABF_CXLUT, _db_data, CNR_ABF_CX0);
    SET_REG_FROM_DB_PTR(CNR_ABF_CXLUT, _db_data, CNR_ABF_CX1);
    SET_REG_FROM_DB_PTR(CNR_ABF_CXLUT, _db_data, CNR_ABF_CX2);
    SET_REG_FROM_DB_PTR(CNR_ABF_CXLUT, _db_data, CNR_ABF_CX3);
    SET_REG_FROM_DB_PTR(CNR_ABF_CYLUT, _db_data, CNR_ABF_CY0);
    SET_REG_FROM_DB_PTR(CNR_ABF_CYLUT, _db_data, CNR_ABF_CY1);
    SET_REG_FROM_DB_PTR(CNR_ABF_CYLUT, _db_data, CNR_ABF_CY2);
    SET_REG_FROM_DB_PTR(CNR_ABF_CYLUT, _db_data, CNR_ABF_CY3);
    SET_REG_FROM_DB_PTR(CNR_ABF_YSP, _db_data, CNR_ABF_Y_SP0);
    SET_REG_FROM_DB_PTR(CNR_ABF_YSP, _db_data, CNR_ABF_Y_SP1);
    SET_REG_FROM_DB_PTR(CNR_ABF_CXSP, _db_data, CNR_ABF_CX_SP0);
    SET_REG_FROM_DB_PTR(CNR_ABF_CXSP, _db_data, CNR_ABF_CX_SP1);
    SET_REG_FROM_DB_PTR(CNR_ABF_CYSP, _db_data, CNR_ABF_CY_SP0);
    SET_REG_FROM_DB_PTR(CNR_ABF_CYSP, _db_data, CNR_ABF_CY_SP1);
    SET_REG_FROM_DB_PTR(CNR_ABF_CLP, _db_data, CNR_ABF_STHRE_R);
    SET_REG_FROM_DB_PTR(CNR_ABF_CLP, _db_data, CNR_ABF_STHRE_G);
    SET_REG_FROM_DB_PTR(CNR_ABF_CLP, _db_data, CNR_ABF_STHRE_B);
  }

  return 0;
}

template<class T>
int HwBlockCNR<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);
/*
  struct mtk_img_uapi_cnr_param_prot {
    __u32 cnr_cnr_slk_link;
    __u32 cnr_cnr_ver_c_ref_y;
    __u32 cnr_cnr_scale_mode;
    __u32 cnr_video_mode;
    __u32 cnr_lbit_mode;
    __u32 cnr_mode;
    __u32 cnr_spk_en;
    __u32 cnr_cnr_enc;
  }; */

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);
  const bool is_enable_profile_bok =
    ctrl->function_control.test(F_TOP_DB_MODULE_CNR_MODE_D1A);

  bool bCNR_ENC =
    p_regs->CNR_CNR_CTRL.bits.CNR_CNR_ENC && BaseClass::isEnable(ctrl);
  bool bCCR_EN =
    p_regs->CNR_CCR_CON.bits.CNR_CCR_EN && !m_debug_ccr;
  bool bABF_EN =
    p_regs->CNR_ABF_CON1.bits.CNR_ABF_EN && !m_debug_abf;
  bool bBOK_EN =
    is_enable_profile_bok && !m_debug_bok;

  MTKISPHAL_LOGD_IF(debug_flag,
     "[%s] all top %d, cnr (%d, ), ccr (%d, %d),"
     " abf (%d, %d), bok (%d)",
        __FUNCTION__,
        is_enable,
        p_regs->CNR_CNR_CTRL.bits.CNR_CNR_ENC,
        BaseClass::isEnable(ctrl),
        p_regs->CNR_CCR_CON.bits.CNR_CCR_EN,
        m_debug_ccr,
        p_regs->CNR_ABF_CON1.bits.CNR_ABF_EN,
        m_debug_abf,
        bBOK_EN);

  if (is_enable) {
      p_regs->CNR_CNR_CTRL.bits.CNR_CNR_ENC = bCNR_ENC;
      p_regs->CNR_CCR_CON.bits.CNR_CCR_EN = bCCR_EN;
      p_regs->CNR_ABF_CON1.bits.CNR_ABF_EN = bABF_EN;
      p_regs->CNR_CNR_CTRL.bits.CNR_MODE = bBOK_EN;
      ctrl->cnr_bok_enable = bBOK_EN;
      p_param->cnr_cnr_slk_link =
        p_regs->CNR_CNR_CTRL.bits.CNR_CNR_SLK_LINK;
      p_param->cnr_cnr_ver_c_ref_y =
        p_regs->CNR_CNR_CTRL.bits.CNR_CNR_VER_C_REF_Y;
      p_param->cnr_cnr_scale_mode =
        p_regs->CNR_CNR_CTRL.bits.CNR_CNR_SCALE_MODE;
      p_param->cnr_video_mode =
        p_regs->CNR_CNR_CTRL.bits.CNR_VIDEO_MODE;
      p_param->cnr_lbit_mode =
        p_regs->CNR_CNR_CTRL.bits.CNR_LBIT_MODE;
      p_param->cnr_mode =
        p_regs->CNR_CNR_CTRL.bits.CNR_MODE;
      p_param->cnr_spk_en =
        p_regs->CNR_CNR_CTRL.bits.CNR_SPK_EN;
      p_param->cnr_cnr_enc =
        p_regs->CNR_CNR_CTRL.bits.CNR_CNR_ENC;
  }

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  // TODO(MTK): add implementation here
  // if (is_enable) {
  // }
  int32_t DB_logEnable =
    mtk::isphal::GET_PROP("vendor.isp.db_apply_log", 0);

  if (DB_logEnable) {
    MTKISPHAL_LOGD(
      "[%s] CNR reg "
      "CNR_CNR_CTRL(0x%08x) "
      "CNR_CNR_YLUT1(0x%08x) "
      "CNR_CNR_YLUT2(0x%08x) "
      "CNR_CNR_YLUT3(0x%08x) "
      "CNR_CNR_SLUT1(0x%08x) "
      "CNR_CNR_SLUT2(0x%08x) "
      "CNR_CNR_SLUT3(0x%08x) "
      "CNR_CNR_RNG1(0x%08x) "
      "CNR_CNR_RNG2(0x%08x) "
      "CNR_CNR_STD1(0x%08x) "
      "CNR_CNR_STD2(0x%08x) "
      "CNR_CNR_LLUT1(0x%08x) "
      "CNR_CNR_LLUT2(0x%08x) "
      "CNR_CNR_LLUT3(0x%08x) "
      "CNR_CNR_CBLD(0x%08x) "
      "CNR_CNR_MED1(0x%08x) "
      "CNR_CNR_MED2(0x%08x) "
      "CNR_CNR_MED3(0x%08x) "
      "CNR_CNR_MED4(0x%08x) "
      "CNR_CNR_MED5(0x%08x) "
      "CNR_CNR_MED6(0x%08x) "
      "CNR_CNR_MED7(0x%08x) "
      "CNR_CNR_MED8(0x%08x) "
      "CNR_CNR_MED9(0x%08x) "
      "CNR_CNR_MED10(0x%08x) "
      "CNR_CNR_MED11(0x%08x) "
      "CNR_CNR_MED12(0x%08x) "
      "CNR_CNR_MED13(0x%08x) "
      "CNR_CCR_CON(0x%08x) "
      "CNR_CCR_SAT_CTRL(0x%08x) "
      "CNR_CCR_YLUT(0x%08x) "
      "CNR_CCR_UVLUT(0x%08x) "
      "CNR_CCR_YLUT2(0x%08x) "
      "CNR_CCR_UVLUT_SP(0x%08x) "
      "CNR_CCR_HUE1(0x%08x) "
      "CNR_CCR_HUE2(0x%08x) "
      "CNR_CCR_HUE3(0x%08x) "
      "CNR_CCR_L4LUT1(0x%08x) "
      "CNR_CCR_L4LUT2(0x%08x) "
      "CNR_CCR_L4LUT3(0x%08x) "
      "CNR_ABF_CON1(0x%08x) "
      "CNR_ABF_CON2(0x%08x) "
      "CNR_ABF_RCON(0x%08x) "
      "CNR_ABF_YLUT(0x%08x) "
      "CNR_ABF_CXLUT(0x%08x) "
      "CNR_ABF_CYLUT(0x%08x) "
      "CNR_ABF_YSP(0x%08x) "
      "CNR_ABF_CXSP(0x%08x) "
      "CNR_ABF_CYSP(0x%08x) "
      "CNR_ABF_CLP(0x%08x) ",
      __FUNCTION__,
      p_regs->CNR_CNR_CTRL.val,
      p_regs->CNR_CNR_YLUT1.val,
      p_regs->CNR_CNR_YLUT2.val,
      p_regs->CNR_CNR_YLUT3.val,
      p_regs->CNR_CNR_SLUT1.val,
      p_regs->CNR_CNR_SLUT2.val,
      p_regs->CNR_CNR_SLUT3.val,
      p_regs->CNR_CNR_RNG1 .val,
      p_regs->CNR_CNR_RNG2 .val,
      p_regs->CNR_CNR_STD1 .val,
      p_regs->CNR_CNR_STD2 .val,
      p_regs->CNR_CNR_LLUT1.val,
      p_regs->CNR_CNR_LLUT2.val,
      p_regs->CNR_CNR_LLUT3.val,
      p_regs->CNR_CNR_CBLD .val,
      p_regs->CNR_CNR_MED1 .val,
      p_regs->CNR_CNR_MED2 .val,
      p_regs->CNR_CNR_MED3 .val,
      p_regs->CNR_CNR_MED4 .val,
      p_regs->CNR_CNR_MED5 .val,
      p_regs->CNR_CNR_MED6 .val,
      p_regs->CNR_CNR_MED7 .val,
      p_regs->CNR_CNR_MED8 .val,
      p_regs->CNR_CNR_MED9 .val,
      p_regs->CNR_CNR_MED10.val,
      p_regs->CNR_CNR_MED11.val,
      p_regs->CNR_CNR_MED12.val,
      p_regs->CNR_CNR_MED13.val,
      p_regs->CNR_CCR_CON.val,
      p_regs->CNR_CCR_SAT_CTRL.val,
      p_regs->CNR_CCR_YLUT.val,
      p_regs->CNR_CCR_UVLUT.val,
      p_regs->CNR_CCR_YLUT2.val,
      p_regs->CNR_CCR_UVLUT_SP.val,
      p_regs->CNR_CCR_HUE1.val,
      p_regs->CNR_CCR_HUE2.val,
      p_regs->CNR_CCR_HUE3.val,
      p_regs->CNR_CCR_L4LUT1.val,
      p_regs->CNR_CCR_L4LUT2.val,
      p_regs->CNR_CCR_L4LUT3.val,
      p_regs->CNR_ABF_CON1.val,
      p_regs->CNR_ABF_CON2.val,
      p_regs->CNR_ABF_RCON.val,
      p_regs->CNR_ABF_YLUT.val,
      p_regs->CNR_ABF_CXLUT.val,
      p_regs->CNR_ABF_CYLUT.val,
      p_regs->CNR_ABF_YSP.val,
      p_regs->CNR_ABF_CXSP.val,
      p_regs->CNR_ABF_CYSP.val,
      p_regs->CNR_ABF_CLP.val);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
template class HwBlockCNR<img_cnr_d1>;



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
