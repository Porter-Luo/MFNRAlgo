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
#define LOG_TAG "HwBlockCSMCS"
#include <ispblocks/HwBlockCSMCS.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE
#include <ai_color_mgr/ai_color_mgr.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockCSMCS<T>::HwBlockCSMCS(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId())
  , m_en_mode(0) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_CSMCS);
  // 0: default, 1: always on, 2: on for FW_AICS IT
  m_en_mode = mtk::isphal::GET_PROP("vendor.debug.isp.csmcs.force_enable", 0);
}

template <class T>
int HwBlockCSMCS<T>::decision(TuningBuffer* /* tuning_buf */,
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

  if (m_en_mode == E_CSMCS_EN_ALWAYS_ON) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  bool is_enable_profile = true;

  if (m_en_mode == E_CSMCS_EN_FW_AICS_IT) {
    is_enable_profile =
      ctrl->function_control.test(F_TOP_DB_MODULE_CSMC_D1);
  } else {
    if (ctrl->base_imgsys->tnr_fw_config.scaleIndex == 0)
        is_enable_profile = false;
  }

  // decistion p2 CSMCS
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // CSMCS D1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bCSMCS_D1;

      if (is_enable_dbg || !is_enable_profile) {
        BaseClass::setEnable(ctrl, false);
      } else {
        BaseClass::setEnable(ctrl, true);
        ctrl->base_imgsys->is_need_use_fd = true;
      }

      IMG_TOP_CONTROL_LOG_V4("CSMCS_D1", "adb(%d) profile(%d)",
        !is_enable_dbg, is_enable_profile);
    }
  }

  return 0;
}

template <class T>
int HwBlockCSMCS<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  auto _provider = static_cast<TuningProviderType*>(provider);

  DBType db_data = {};
  auto err =
    _provider->readData<GroupType, DBType>(&db_data, e_stage, sub_gid, ctrl);

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  applyDefaultReg(p_regs);

#if EN_CSMCS_D1
  std::shared_ptr<AiColorMgr> pAiColorMgr =
    AiColorMgr::getInstance(BaseClass::getSensorIdx(), BaseClass::getUserId());

  if (ctrl->base_imgsys->is_capture) {
    HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "fwAlgocalculateAICS");
    ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "fwAlgocalculateAICS", 1000, 2000,
                               "HalISP_AICS", IS_BUILD_USER);
    if (ctrl->in_ai_capture_info == nullptr) {
      BaseClass::setEnable(ctrl, false);
    } else {
      pAiColorMgr->fwAlgocalculateAICS(ctrl, db_data, p_regs);
    }
  } else {  // streaming
    HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "fwAlgocalculateVAICS");
    ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "fwAlgocalculateVAICS", 1000, 2000,
                               "HalISP_VAICS", IS_BUILD_USER);
    pAiColorMgr->fwAlgocalculateVAICS(ctrl, db_data, p_regs);
    if (ctrl->in_ai_streaming_info == nullptr) {
      BaseClass::setEnable(ctrl, false);
    }
  }

  if (m_en_mode == E_CSMCS_EN_FW_AICS_IT) {
    BaseClass::setEnable(ctrl, false);
  }
#endif

  return 0;
}

template<class T>
int HwBlockCSMCS<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  if (is_enable) {
    if (mtk::isphal::GET_PROP("vendor.debug.isp.csmcs.apply_default", 0)) {
      applyDefaultReg(p_regs);
    }
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

template<class T>
void HwBlockCSMCS<T>::applyDefaultReg(RegType* p_regs) {
  p_regs;
#if EN_CSMCS_D1
  p_regs->CSMCS_LABEL_EN.bits.CSMCS_L3_EN = 1;
  p_regs->CSMCS_LABEL_EN.bits.CSMCS_L2_EN = 1;
  p_regs->CSMCS_LABEL_EN.bits.CSMCS_L1_EN = 1;

  p_regs->CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_UP = 255;
  p_regs->CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_LO = 0;
  p_regs->CSMCS_L1_U_TH.bits.CSMCS_L1_U_UP = 255;
  p_regs->CSMCS_L1_U_TH.bits.CSMCS_L1_U_LO = 0;
  p_regs->CSMCS_L1_V_TH.bits.CSMCS_L1_V_UP = 255;
  p_regs->CSMCS_L1_V_TH.bits.CSMCS_L1_V_LO = 0;

  p_regs->CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_UP = 255;
  p_regs->CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_LO = 0;
  p_regs->CSMCS_L2_U_TH.bits.CSMCS_L2_U_UP = 255;
  p_regs->CSMCS_L2_U_TH.bits.CSMCS_L2_U_LO = 0;
  p_regs->CSMCS_L2_V_TH.bits.CSMCS_L2_V_UP = 255;
  p_regs->CSMCS_L2_V_TH.bits.CSMCS_L2_V_LO = 0;

  p_regs->CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_UP = 255;
  p_regs->CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_LO = 0;
  p_regs->CSMCS_L3_U_TH.bits.CSMCS_L3_U_UP = 255;
  p_regs->CSMCS_L3_U_TH.bits.CSMCS_L3_U_LO = 0;
  p_regs->CSMCS_L3_V_TH.bits.CSMCS_L3_V_UP = 255;
  p_regs->CSMCS_L3_V_TH.bits.CSMCS_L3_V_LO = 0;

  p_regs->CSMCS_FACE_INFO_1.bits.CSMCS_FACE_X0 = 10;
  p_regs->CSMCS_FACE_INFO_1.bits.CSMCS_FACE_Y0 = 10;
  p_regs->CSMCS_FACE_INFO_2.bits.CSMCS_FACE_X1 = 100;
  p_regs->CSMCS_FACE_INFO_2.bits.CSMCS_FACE_Y1 = 100;

  p_regs->CSMCS_MODE_SET.bits.CSMCS_LABEL1 = 3;
  p_regs->CSMCS_MODE_SET.bits.CSMCS_LABEL2 = 2;
  p_regs->CSMCS_MODE_SET.bits.CSMCS_LABEL3 = 1;
  p_regs->CSMCS_MODE_SET.bits.CSMCS_MODE_SETTING = 14;
  p_regs->CSMCS_MODE_SET.bits.CSMCS_MODE = 2;
#endif
  return;
}

// realize implementations
#if EN_CSMCS_D1
template class HwBlockCSMCS<img_csmcs_d1>;
#endif



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
