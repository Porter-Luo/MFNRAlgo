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
#include <ispblocks/HwBlockLTM.h>

// Dynamic Algo Manager
#include <ispltm_mgr/ispltm_mgr.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockLTM"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockLTM<T>::HwBlockLTM(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_LTM);
}

template <class T>
int HwBlockLTM<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
    isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                        : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  int ispFunctionLTM = F_TOP_DB_MODULE_LTM_R1;
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
      ispFunctionLTM = F_TOP_DB_MODULE_LTM_R1;
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
      ispFunctionLTM = F_TOP_DB_MODULE_LTM_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionLTM);

  if (mtk::isphal::GET_PROP("vendor.debug.isp.ltm.force_enable", 0)) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p1 LTM
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // LTM R1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bLTM_R1;

      if (ctrl->base->is_camsys_reprocess == false) {
        if (is_enable_dbg || !is_enable_profile ||
            (ctrl->base->tone_map_mode == kToneMapModeMaual) ||
            (!ctrl->base->ltm_info.ltm_valid) ||
            (ctrl->base->aov_mode))
          BaseClass::setEnable(ctrl, false);
        else
          BaseClass::setEnable(ctrl, true);

        CAM_TOP_CONTROL_LOG("LTM_R1",
          "adb(%d) profile(%d) Auto-ToneMapMode(%d) algo-ready(%d)",
          !is_enable_dbg,
          is_enable_profile,
          (ctrl->base->tone_map_mode != kToneMapModeMaual),
          ctrl->base->ltm_info.ltm_valid);
      } else {
        // reprocessing flow for p1
        auto p_cam_ltm = reinterpret_cast<mtk_cam_uapi_regmap_raw_ltm*>(
          ctrl->base->ltm_info.p1_ltm_data);
        if (is_enable_dbg || !is_enable_profile ||
            (p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_X_NUM == 0) ||
            (p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM == 0) ||
            (ctrl->base->tone_map_mode == kToneMapModeMaual) ||
            (ctrl->base->sensor_test_pattern_mode ==
              kSensorTestPatternModeOn) ||
            !ctrl->base->ltm_info.ltm_valid)
          BaseClass::setEnable(ctrl, false);
        else
          BaseClass::setEnable(ctrl, true);

        IMG_TOP_CONTROL_LOG("LTM_R1",
          "adb(%d) profile(%d) valid-blk_num-x(%d, %d) valid-blk_num-y(%d, %d) "
          "Auto-ToneMapMode(%d) Non-TestPatternMode(%d) algo-ready(%d)",
          !is_enable_dbg, is_enable_profile,
          (p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_X_NUM != 0),
          p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_X_NUM,
          (p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM != 0),
          p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM,
          (ctrl->base->tone_map_mode != kToneMapModeMaual),
          (ctrl->base->sensor_test_pattern_mode != kSensorTestPatternModeOn),
          ctrl->base->ltm_info.ltm_valid);
      }
    }
  }

  // decistion p2 LTM
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // LTM T1
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bLTM_T1;
      auto p_cam_ltm = reinterpret_cast<mtk_cam_uapi_regmap_raw_ltm*>(
        ctrl->base->ltm_info.p2_ltm_data);

      if (is_enable_dbg || !is_enable_profile ||
          (p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_X_NUM == 0) ||
          (p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM == 0) ||
          (ctrl->base->tone_map_mode == kToneMapModeMaual) ||
          (ctrl->base->sensor_test_pattern_mode == kSensorTestPatternModeOn) ||
          !ctrl->base->ltm_info.ltm_valid)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("LTM_T1",
        "adb(%d) profile(%d) valid-blk_num-x(%d, %d) valid-blk_num-y(%d, %d) "
        "Auto-ToneMapMode(%d) Non-TestPatternMode(%d) algo-ready(%d)",
        !is_enable_dbg, is_enable_profile,
        (p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_X_NUM != 0),
        p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_X_NUM,
        (p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM != 0),
        p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM,
        (ctrl->base->tone_map_mode != kToneMapModeMaual),
        (ctrl->base->sensor_test_pattern_mode != kSensorTestPatternModeOn),
        ctrl->base->ltm_info.ltm_valid);
    }
  }

  return 0;
}

template <class T>
int HwBlockLTM<T>::getNvram(TuningBuffer* tuning_buf,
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

  if (BaseClass::isEnable(ctrl)) {
    if (sub_gid == GroupType::SubGroupId_R1 &&
        ctrl->base->is_camsys_reprocess == true) {
      ret = storeToLocal(tuning_buf, nullptr, ctrl);
    }
    if (sub_gid == GroupType::SubGroupId_T1) {
      ret = storeToLocal(tuning_buf, nullptr, ctrl);
    }
  }

  if (sub_gid == GroupType::SubGroupId_R1) {
    ctrl->base->ltm_info.ltm_en = BaseClass::isEnable(ctrl);
  }

  return ret;
}

template <class T>
int HwBlockLTM<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* /* nvram_data */,
                                const v1_0::IspBlockControl* ctrl,
                                int /* sub_module_idx */) {
  if (ctrl == nullptr)
    return -1;

  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  v1_0::IspPerframeControl::_ltm_info& ltm_info = ctrl->base->ltm_info;
  mtk_cam_uapi_regmap_raw_ltm* p_cam_ltm = nullptr;
  uint32_t* p_curve = nullptr;
  uint32_t* p_clp = nullptr;
  if (sub_gid == GroupType::SubGroupId_R1) {
    if (ctrl->base->RgbwModeInfo.fgWpath) {
      p_cam_ltm = reinterpret_cast<mtk_cam_uapi_regmap_raw_ltm*>(
        ltm_info.p1_ltm_data_w);
      p_curve = ltm_info.p1_ltm_curve_w;
      p_clp = ltm_info.p1_ltm_clp_w;
    } else {
      p_cam_ltm = reinterpret_cast<mtk_cam_uapi_regmap_raw_ltm*>(
        ltm_info.p1_ltm_data);
      p_curve = ltm_info.p1_ltm_curve;
      p_clp = ltm_info.p1_ltm_clp;
    }
  } else {
    if (ctrl->base_imgsys->is_capture) {
      if (ctrl->base_imgsys->RgbwModeInfo.fgWpath) {
        p_cam_ltm = reinterpret_cast<mtk_cam_uapi_regmap_raw_ltm*>(
          ltm_info.p2_ltm_data_w);
        p_curve = ltm_info.p2_ltm_curve_w;
        p_clp = ltm_info.p2_ltm_clp_w;
      } else {
        p_cam_ltm = reinterpret_cast<mtk_cam_uapi_regmap_raw_ltm*>(
          ltm_info.p2_ltm_data);
        p_curve = ltm_info.p2_ltm_curve;
        p_clp = ltm_info.p2_ltm_clp;
      }
    } else {
      if (ctrl->base_imgsys->RgbwModeInfo.fgWpath) {
        p_cam_ltm = reinterpret_cast<mtk_cam_uapi_regmap_raw_ltm*>(
          ltm_info.p1_ltm_data_w);
        p_curve = ltm_info.p1_ltm_curve_w;
        p_clp = ltm_info.p1_ltm_clp_w;
      } else {
        p_cam_ltm = reinterpret_cast<mtk_cam_uapi_regmap_raw_ltm*>(
          ltm_info.p1_ltm_data);
        p_curve = ltm_info.p1_ltm_curve;
        p_clp = ltm_info.p1_ltm_clp;
      }
    }
  }
  p_regs->LTM_CTRL.val = p_cam_ltm->LTM_CTRL.val;
  p_regs->LTM_BLK_NUM.val = p_cam_ltm->LTM_BLK_NUM.val;
  p_regs->LTM_MAX_DIV.val = p_cam_ltm->LTM_MAX_DIV.val;
  p_regs->LTM_CLIP.val = p_cam_ltm->LTM_CLIP.val;
  p_regs->LTM_CFG.val = p_cam_ltm->LTM_CFG.val;
  p_regs->LTM_CLIP_TH.val = p_cam_ltm->LTM_CLIP_TH.val;
  p_regs->LTM_GAIN_MAP.val = p_cam_ltm->LTM_GAIN_MAP.val;
  p_regs->LTM_CVNODE_GRP0.val = p_cam_ltm->LTM_CVNODE_GRP0.val;
  p_regs->LTM_CVNODE_GRP1.val = p_cam_ltm->LTM_CVNODE_GRP1.val;
  p_regs->LTM_CVNODE_GRP2.val = p_cam_ltm->LTM_CVNODE_GRP2.val;
  p_regs->LTM_CVNODE_GRP3.val = p_cam_ltm->LTM_CVNODE_GRP3.val;
  p_regs->LTM_CVNODE_GRP4.val = p_cam_ltm->LTM_CVNODE_GRP4.val;
  p_regs->LTM_CVNODE_GRP5.val = p_cam_ltm->LTM_CVNODE_GRP5.val;
  p_regs->LTM_CVNODE_GRP6.val = p_cam_ltm->LTM_CVNODE_GRP6.val;
  p_regs->LTM_CVNODE_GRP7.val = p_cam_ltm->LTM_CVNODE_GRP7.val;
  p_regs->LTM_CVNODE_GRP8.val = p_cam_ltm->LTM_CVNODE_GRP8.val;
  p_regs->LTM_CVNODE_GRP9.val = p_cam_ltm->LTM_CVNODE_GRP9.val;
  p_regs->LTM_CVNODE_GRP10.val = p_cam_ltm->LTM_CVNODE_GRP10.val;
  p_regs->LTM_CVNODE_GRP11.val = p_cam_ltm->LTM_CVNODE_GRP11.val;
  p_regs->LTM_CVNODE_GRP12.val = p_cam_ltm->LTM_CVNODE_GRP12.val;
  p_regs->LTM_CVNODE_GRP13.val = p_cam_ltm->LTM_CVNODE_GRP13.val;
  p_regs->LTM_CVNODE_GRP14.val = p_cam_ltm->LTM_CVNODE_GRP14.val;
  p_regs->LTM_CVNODE_GRP15.val = p_cam_ltm->LTM_CVNODE_GRP15.val;
  p_regs->LTM_CVNODE_GRP16.val = p_cam_ltm->LTM_CVNODE_GRP16.val;
  p_regs->LTM_OUT_STR.val = p_cam_ltm->LTM_OUT_STR.val;
  p_regs->LTM_ACT_WIN_X.val = p_cam_ltm->LTM_ACT_WIN_X.val;
  p_regs->LTM_ACT_WIN_Y.val = p_cam_ltm->LTM_ACT_WIN_Y.val;
  memcpy(p_regs->LTMTC_CURVE, p_curve, sizeof(p_regs->LTMTC_CURVE));
  memcpy(p_regs->LTMTC_CLP, p_clp, sizeof(p_regs->LTMTC_CLP));

  // Special bit flow (eg: AI-NR or Customer flow)
  if (ctrl->bit_info.enable && (ctrl->bit_info.ltm_bit != 12)) {
    auto pIspLtmMgr = IspLtmMgr::getInstance(BaseClass::getSensorIdx(),
                                             BaseClass::getUserId());
    pIspLtmMgr->refineCTbyGain(ctrl,
      reinterpret_cast<mtk_img_uapi_regmap_raw_ltm*>(p_regs));
  }

  // User Setting (eg: AI-HDR)
  if (ctrl->userSettingLtm != nullptr) {
    auto pIspLtmMgr = IspLtmMgr::getInstance(BaseClass::getSensorIdx(),
                                             BaseClass::getUserId());
    pIspLtmMgr->UserSetting(ctrl,
      reinterpret_cast<mtk_img_uapi_regmap_raw_ltm*>(p_regs));
  }

  return 0;
}

template<class T>
int HwBlockLTM<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  // add implementation here
  if (is_enable) {
    // force disable, if block_num is zero
    if ((p_regs->LTM_BLK_NUM.bits.LTM_BLK_X_NUM == 0) ||
        (p_regs->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM == 0)) {
      BaseClass::setTopEnable(false, tuning_buf);
      HAL_LLE1("[%s] Enable LTM with zero BLK_NUM (X:%d/Y:%d), "
               "Please check algo output.", myName.c_str(),
               p_regs->LTM_BLK_NUM.bits.LTM_BLK_X_NUM,
               p_regs->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM);
    }
  }

  int ret = 0;
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1 &&
      ctrl->base->is_camsys_reprocess == true)
    ret = BaseClass::apply(tuning_buf, ctrl);

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2)
    ret = BaseClass::apply(tuning_buf, ctrl);

  return ret;
}


// realize implementations
#if EN_LTM_R1
template class HwBlockLTM<cam_ltm_r1>;
#endif
#if EN_LTM_R1W
template class HwBlockLTM<cam_ltm_r1w>;
#endif
#if EN_LTM_T1
template class HwBlockLTM<img_ltm_t1>;
#endif


};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
