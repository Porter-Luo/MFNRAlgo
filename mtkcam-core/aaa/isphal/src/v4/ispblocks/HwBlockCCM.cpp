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
#define LOG_TAG "HwBlockCCM"
#include <ispblocks/HwBlockCCM.h>

// Dynamic Algo Manager
#include <ccm_mgr/ccm_mgr.h>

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
HwBlockCCM<T>::HwBlockCCM(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_CCM);
  m_pCcmMgr =
      CcmMgr::createInstance(BaseClass::getSensorIdx(), BaseClass::getUserId());
}

template <class T>
int HwBlockCCM<T>::decision(TuningBuffer* /* tuning_buf */,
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
  int ispFunctionCCM = F_TOP_DB_MODULE_CCM_R1;
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1)
      ispFunctionCCM = F_TOP_DB_MODULE_CCM_R1;
    if (sub_gid == GroupType::SubGroupId_R2)
      ispFunctionCCM = F_TOP_DB_MODULE_CCM_R2;
    if (sub_gid == GroupType::SubGroupId_R3)
      ispFunctionCCM = F_TOP_DB_MODULE_CCM_R3;
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    ispFunctionCCM = F_TOP_DB_MODULE_CCM_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionCCM);

  const bool isSensorTestPatternOn =
    (ctrl->base->sensor_test_pattern_mode == kSensorTestPatternModeOn);

  // decistion p1 CCM
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    const bool bPreviewYUV_Path = (ctrl->base->p1_yuv_port & kP1PreviewYuv);
    const bool bStereo_Path = (ctrl->base->p1_yuv_port & kP1DepthPath);
    const bool bFD_Path = (ctrl->base->p1_yuv_port & kP1FdPath);
    const bool bMono =
        (ctrl->base->srcimg_descriptor.format == kImageFormatMtkRawMono);
    const bool is_disable_format =
        (ctrl->base->is_camsys_reprocess) ?
            bMono : (bMono || isSensorTestPatternOn);

    if (sub_gid == GroupType::SubGroupId_R1) {
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bCCM_R1;

      // CCM R1
      if (is_enable_dbg || is_disable_format || (!is_enable_profile) ||
          (!bPreviewYUV_Path))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG_V4("CCM_R1",
                          "adb(%d) non-Mono(%d) "
                          "profile(%d) PreviewYUV_Path(%d) "
                          "isSensorTestPatternOn(%d) is_disable_format(%d)",
                          !is_enable_dbg, !bMono, is_enable_profile,
                          bPreviewYUV_Path, isSensorTestPatternOn,
                          is_disable_format);
    }
    if (sub_gid == GroupType::SubGroupId_R2) {
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bCCM_R2;

      // CCM R2
      if (is_enable_dbg || is_disable_format || (!is_enable_profile) ||
          (!bFD_Path))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG_V4("CCM_R2",
                          "adb(%d) non-Mono(%d) "
                          "profile(%d) FD_Path(%d) "
                          "isSensorTestPatternOn(%d) is_disable_format(%d)",
                          !is_enable_dbg, !bMono, is_enable_profile, bFD_Path,
                          isSensorTestPatternOn, is_disable_format);
    }
    if (sub_gid == GroupType::SubGroupId_R3) {
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bCCM_R3;

      // CCM R3
      if (is_enable_dbg || is_disable_format || (!is_enable_profile) ||
          (!bStereo_Path))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG_V4("CCM_R3",
                          "adb(%d) non-Mono(%d) "
                          "profile(%d) Stereo_Path(%d) "
                          "isSensorTestPatternOn(%d) is_disable_format(%d)",
                          !is_enable_dbg, !bMono, is_enable_profile,
                          bStereo_Path, isSensorTestPatternOn,
                          is_disable_format);
    }
  }

  // decistion p2 CCM
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    const bool bMono =
        (ctrl->base_imgsys->srcimg_descriptor.format == kImageFormatMtkRawMono);

    const bool is_disable_format = (bMono || isSensorTestPatternOn);

    if (sub_gid == GroupType::SubGroupId_T1) {
      const bool is_enable_dbg = ctrl->debug_ctl_disable.bCCM_T1;

      // CCM T1
      if (is_enable_dbg || (!is_enable_profile) || is_disable_format)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4("CCM_T1",
                          "adb(%d) non-Mono(%d)"
                          "profile(%d) format(%d, %d) "
                          "isSensorTestPatternOn(%d)",
                          !is_enable_dbg, !bMono, is_enable_profile,
                          !is_disable_format,
                          ctrl->base_imgsys->srcimg_descriptor.format,
                          isSensorTestPatternOn);
    }
  }

  ctrl->module_nvram_group[myNameIdx] = EModuleDB_CCM;

  return 0;
}

template <class T>
bool HwBlockCCM<T>::writeCtrl(TuningBuffer* /* tuning_buf */,
                              v1_0::IspBlockControl* ctrl,
                              void* param_ptr) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ctrl->base->ccm_info.is_p1_valid = true;

    MatrixType* pCCM_Matrix = static_cast<ccm_matrix_t*>(param_ptr);

    // update to p1 ctrl
    memcpy(&(ctrl->base->ccm_info.matrix.element[0]),
           &(pCCM_Matrix->element[0]), CCM_MATRIX_NUM * sizeof(int32_t));

    // update std the result of color transform matrix
    if (ctrl->base->color_correction_mode == kColorCorrectionModeAuto) {
      for (int i = 0; i < CCM_MATRIX_NUM; i++) {
        ctrl->base->color_correction_transform.mat[i] =
            static_cast<float>(pCCM_Matrix->element[i]) / 512;
      }
    }
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    // update ctrl for other modules to reference CCM setting
    MatrixType* pCCM_Matrix = static_cast<ccm_matrix_t*>(param_ptr);
    memcpy(&(ctrl->base->ccm_info.matrix.element[0]),
           &(pCCM_Matrix->element[0]), CCM_MATRIX_NUM * sizeof(int32_t));
  }
  return true;
}

template <class T>
int HwBlockCCM<T>::getNvram(TuningBuffer* tuning_buf,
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

  // cast to version based tuning data provider
  auto _provider = static_cast<TuningProviderType*>(provider);

  // *************************************
  // **** handling below with hlr mgr ****
  // *************************************

  if (m_pCcmMgr == nullptr) {
    HAL_LLE1("ccm mgr is null !");
    return -1;
  }

  const bool isManualCCM =
    (ctrl->base->color_correction_mode == kColorCorrectionModeManual);

  // Handling manual setting on P1
  if (isManualCCM &&
      e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    m_pCcmMgr->setManualCCM(ctrl);
  }

  ctrl->ccm_aac = ISP_STANDARD_CCM_ACC;

  // prepare result data
  MatrixType CCM_Matrix = {};
  if (BaseClass::isEnable(ctrl) &&
      (e_stage == NSIspTuning::IDXCACHE_STAGE_P1)) {
    if (isManualCCM) {
      // P1 Manual Mode
      m_pCcmMgr->getManualCCM(CCM_Matrix);
    } else if ((ctrl->bDynamicCCM) && (!ctrl->base->awb_info.awb_lock)) {
      // Disable ccm interpolation for ccm_r3
      if (sub_gid == GroupType::SubGroupId_R3 &&
          ctrl->base->RgbwModeInfo.fgWpath == true) {
        ctrl->ccm_interpolation = false;
      } else {
        ctrl->ccm_interpolation = true;
      }

      // P1 Free Run
      // tuningSmooth_CCM (call algo in readData)
      auto err = _provider->readData<GroupType, MatrixType>(
          &CCM_Matrix, e_stage, sub_gid, ctrl);

      HAL_LLD2_IF(
        debug_flag,
        "p1 nvram, "
        "ccm mat is (%d, %d, %d), (%d, %d, %d), (%d, %d, %d)",
        CCM_Matrix.element[0], CCM_Matrix.element[1], CCM_Matrix.element[2],
        CCM_Matrix.element[3], CCM_Matrix.element[4], CCM_Matrix.element[5],
        CCM_Matrix.element[6], CCM_Matrix.element[7], CCM_Matrix.element[8]);

      if (err != 0) {
        HAL_LLE1("read tuning data p1 return error=0x%x", err);
        return err;
      }
    } else {
      // support ccm value from awb
      if (ctrl->base->awb_info.awb_lock &&
        ctrl->base->awb_info.custom_ccm.enable) {
        memcpy(&(CCM_Matrix.element[0]),
          &(ctrl->base->awb_info.custom_ccm.ccm[0]),
          CCM_MATRIX_NUM * sizeof(int32_t));
      } else {
        // get Lastest
        m_pCcmMgr->getPrvCCM(CCM_Matrix);  // take output directly
      }
    }

    m_pCcmMgr->updateCCM(CCM_Matrix);  // for auto ccm result
  } else if (BaseClass::isEnable(ctrl) &&
             (e_stage == NSIspTuning::IDXCACHE_STAGE_P2)) {
    if (!isManualCCM) {
      // P2 Free Run
      // tuningSmooth_CCM (call algo in readData)
      auto err = _provider->readData<GroupType, MatrixType>(
          &CCM_Matrix, e_stage, sub_gid, ctrl);

      HAL_LLD2_IF(
        debug_flag,
        "p2 nvram, "
        "ccm mat is (%d, %d, %d), (%d, %d, %d), (%d, %d, %d)",
        CCM_Matrix.element[0], CCM_Matrix.element[1], CCM_Matrix.element[2],
        CCM_Matrix.element[3], CCM_Matrix.element[4], CCM_Matrix.element[5],
        CCM_Matrix.element[6], CCM_Matrix.element[7], CCM_Matrix.element[8]);

      if (err != 0) {
        HAL_LLE1("read tuning data p2 return error=0x%x", err);
        return err;
      }
    } else {
      memcpy(&(CCM_Matrix.element[0]),
             &(ctrl->base->ccm_info.matrix.element[0]),
             CCM_MATRIX_NUM * sizeof(int32_t));
    }
  }

  HAL_LLD2_IF(
    (isManualCCM || ctrl->base->awb_info.awb_lock ||
     ctrl->base->awb_info.custom_ccm.enable || debug_flag),
    "color_correction_mode(%d), awb_lock(%d), awb_ccm_enable(%d)"
    "ccm mat is (%d, %d, %d), (%d, %d, %d), (%d, %d, %d)",
    ctrl->base->color_correction_mode,
    ctrl->base->awb_info.awb_lock,
    ctrl->base->awb_info.custom_ccm.enable,
    CCM_Matrix.element[0], CCM_Matrix.element[1], CCM_Matrix.element[2],
    CCM_Matrix.element[3], CCM_Matrix.element[4], CCM_Matrix.element[5],
    CCM_Matrix.element[6], CCM_Matrix.element[7], CCM_Matrix.element[8]);

  writeCtrl(tuning_buf, ctrl, reinterpret_cast<void*>(&CCM_Matrix));

  int ret = -1;

  ret = storeToLocal(tuning_buf, &CCM_Matrix, ctrl);

  return ret;
}

template <class T>
int HwBlockCCM<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* ccm_matrix,
                                const v1_0::IspBlockControl* ctrl,
                                int /* sub_module_idx */) {
  if (ccm_matrix == NULL)
    return -1;

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_params = BaseClass::getParam(tuning_buf, ctrl);

  const uint32_t* _ccm_matrix = (!ctrl->user_ccm.valid)
                                    ? static_cast<const uint32_t*>(ccm_matrix)
                                    : ctrl->user_ccm.setting;

  uint32_t _ccm_aac =
      (!ctrl->user_ccm.valid) ? ISP_STANDARD_CCM_ACC : _ccm_matrix[9];

  if (ctrl->base->srcimg_descriptor.format != isphal::kImageFormatMtkRawIR) {
    p_regs->CCM_CNV_1.bits.CCM_CNV_00 = _ccm_matrix[0];
    p_regs->CCM_CNV_1.bits.CCM_CNV_01 = _ccm_matrix[1];
    p_regs->CCM_CNV_2.bits.CCM_CNV_02 = _ccm_matrix[2];
    p_regs->CCM_CNV_3.bits.CCM_CNV_10 = _ccm_matrix[3];
    p_regs->CCM_CNV_3.bits.CCM_CNV_11 = _ccm_matrix[4];
    p_regs->CCM_CNV_4.bits.CCM_CNV_12 = _ccm_matrix[5];
    p_regs->CCM_CNV_5.bits.CCM_CNV_20 = _ccm_matrix[6];
    p_regs->CCM_CNV_5.bits.CCM_CNV_21 = _ccm_matrix[7];
    p_regs->CCM_CNV_6.bits.CCM_CNV_22 = _ccm_matrix[8];
  } else {
    p_regs->CCM_CNV_1.bits.CCM_CNV_00 = 102;
    p_regs->CCM_CNV_1.bits.CCM_CNV_01 = 358;
    p_regs->CCM_CNV_2.bits.CCM_CNV_02 = 52;
    p_regs->CCM_CNV_3.bits.CCM_CNV_10 = 102;
    p_regs->CCM_CNV_3.bits.CCM_CNV_11 = 358;
    p_regs->CCM_CNV_4.bits.CCM_CNV_12 = 52;
    p_regs->CCM_CNV_5.bits.CCM_CNV_20 = 102;
    p_regs->CCM_CNV_5.bits.CCM_CNV_21 = 358;
    p_regs->CCM_CNV_6.bits.CCM_CNV_22 = 52;
  }

  p_regs->CCM_CTRL.bits.CCM_ACC = _ccm_aac;
  p_regs->CCM_CTRL.bits.CCM_CFC_EN = 1;

  if (BaseClass::isEnable(ctrl)) {
    if (ctrl->base->awb_info.awb_lock &&
        ctrl->base->awb_info.custom_ccm.enable &&
        ctrl->base->awb_info.custom_ccm.cfc_valid) {
      p_regs->CCM_CFC_CTRL2.bits.CCM_LB =
                        ctrl->base->awb_info.custom_ccm.cfc_lb;
      p_regs->CCM_CFC_CTRL2.bits.CCM_HB =
                        ctrl->base->awb_info.custom_ccm.cfc_hb;
      p_regs->CCM_CFC_CTRL2.bits.CCM_LG =
                        ctrl->base->awb_info.custom_ccm.cfc_lg;
      p_regs->CCM_CFC_CTRL2.bits.CCM_HG =
                        ctrl->base->awb_info.custom_ccm.cfc_hb;
      p_regs->CCM_CFC_CTRL2.bits.CCM_LR =
                        ctrl->base->awb_info.custom_ccm.cfc_lr;
      p_regs->CCM_CFC_CTRL2.bits.CCM_HR =
                        ctrl->base->awb_info.custom_ccm.cfc_hr;
    } else {
      p_regs->CCM_CFC_CTRL2.bits.CCM_LB = 14;
      p_regs->CCM_CFC_CTRL2.bits.CCM_HB = 14;
      p_regs->CCM_CFC_CTRL2.bits.CCM_LG = 10;
      p_regs->CCM_CFC_CTRL2.bits.CCM_HG = 14;
      p_regs->CCM_CFC_CTRL2.bits.CCM_LR = 14;
      p_regs->CCM_CFC_CTRL2.bits.CCM_HR = 14;
    }
    p_regs->CCM_CFC_CTRL1.bits.CCM_L = 32;
    p_regs->CCM_CFC_CTRL1.bits.CCM_H = 4063;
  }

  return 0;
}

template <class T>
int HwBlockCCM<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);
  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  HAL_LLD2_IF(debug_flag, "[CCM_%d] EN(%d)", sub_gid,
              BaseClass::isEnable(ctrl));

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_CCM_R1
template class HwBlockCCM<cam_ccm_r1>;
#endif
#if EN_CCM_R2
template class HwBlockCCM<cam_ccm_r2>;
#endif
#if EN_CCM_R3
template class HwBlockCCM<cam_ccm_r3>;
#endif
#if EN_CCM_R3W
template class HwBlockCCM<cam_ccm_r3w>;
#endif
#if EN_CCM_T1
template class HwBlockCCM<img_ccm_t1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
