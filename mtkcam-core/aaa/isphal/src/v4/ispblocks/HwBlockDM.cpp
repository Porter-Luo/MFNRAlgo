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
#define LOG_TAG "HwBlockDM"
#include <ispblocks/HwBlockDM.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockDM<T>::HwBlockDM(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_DM);
}

template <class T>
int HwBlockDM<T>::decision(TuningBuffer* /* tuning_buf */,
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

  const bool direct_yuv =
      ((ctrl->base->p1_yuv_port & kP1PreviewYuv) |
       (ctrl->base->p1_yuv_port & kP1DepthPath) |
       (ctrl->base->p1_yuv_port & kP1FdPath));

  int ispFunctionDM = F_TOP_DB_MODULE_DM_R1;
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
      ispFunctionDM = F_TOP_DB_MODULE_DM_R1;
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
      ispFunctionDM = F_TOP_DB_MODULE_DM_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionDM);

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    const bool is_enable_dbg = ctrl->debug_ctl_disable.bDM_R1;
    // decision
    if (sub_gid == GroupType::SubGroupId_R1) {
      if (is_enable_dbg || (!is_enable_profile) || !direct_yuv)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);
    }

    CAM_TOP_CONTROL_LOG_V4("DM_R1",
        "adb(%d) profile(%d) direct_yuv(%d)",
        !is_enable_dbg,
        is_enable_profile,
        direct_yuv);
  }

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    const bool is_enable_dbg = ctrl->debug_ctl_disable.bDM_T1;

    // decision
    if (is_enable_dbg || (!is_enable_profile) ||
        (ctrl->base_imgsys->srcimg_descriptor.format ==
           kImageFormatMtkDirectYuv) ||
        (ctrl->base_imgsys->srcimg_descriptor.format ==
           kImageFormatMtkYuvReProc))
      BaseClass::setEnable(ctrl, false);
    else
      BaseClass::setEnable(ctrl, true);

    IMG_TOP_CONTROL_LOG_V4("DM_T1",
        "adb(%d) profile(%d) format(%d, %d)",
        !is_enable_dbg,
        is_enable_profile,
        !((ctrl->base_imgsys->srcimg_descriptor.format ==
             kImageFormatMtkDirectYuv) ||
          (ctrl->base_imgsys->srcimg_descriptor.format ==
             kImageFormatMtkYuvReProc)),
        ctrl->base_imgsys->srcimg_descriptor.format);
  }

  ctrl->module_nvram_group[myNameIdx] = EModuleDB_DM;

  return 0;
}

template <class T>
int HwBlockDM<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram DM
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    auto err = _provider->readData<GroupType, DBType>(
      reinterpret_cast<DBType*>(p_regs), e_stage, sub_gid, ctrl);

    // ret = storeToLocal(tuning_buf, &db_data, ctrl);
  }

  return ret;
}

template <class T>
int HwBlockDM<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int /* sub_module_idx */) {
  if (db_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType*>(db_data);

  SET_REG_FROM_DB_PTR(DM_INTP_CRS, _db_data, DM_CDG_SL);
  SET_REG_FROM_DB_PTR(DM_INTP_CRS, _db_data, DM_CDG_OFST);
  SET_REG_FROM_DB_PTR(DM_INTP_CRS, _db_data, DM_CDG_RAT);
  SET_REG_FROM_DB_PTR(DM_INTP_CRS, _db_data, DM_CD_KNL);
#if EN_DM_LIGHTWEIGHT
  SET_REG_FROM_DB_PTR(DM_INTP_CRS, _db_data, DM_SCDG_EN);
#endif
#if EN_MEDIAN_FILTER_INPUT
  SET_REG_FROM_DB_PTR(DM_INTP_CRS, _db_data, DM_CD_KNL1);
  SET_REG_FROM_DB_PTR(DM_INTP_CRS, _db_data, DM_CD_SRC_BLD);
#endif
  SET_REG_FROM_DB_PTR(DM_INTP_NAT, _db_data, DM_HL_OFST);
  SET_REG_FROM_DB_PTR(DM_INTP_NAT, _db_data, DM_L0_SL);
  SET_REG_FROM_DB_PTR(DM_INTP_NAT, _db_data, DM_L0_OFST);
  SET_REG_FROM_DB_PTR(DM_INTP_NAT, _db_data, DM_CD_SLL);
  SET_REG_FROM_DB_PTR(DM_INTP_NAT, _db_data, DM_CD_SLC);
  SET_REG_FROM_DB_PTR(DM_INTP_AUG, _db_data, DM_DN_OFST);
  SET_REG_FROM_DB_PTR(DM_INTP_AUG, _db_data, DM_L2_SL);
  SET_REG_FROM_DB_PTR(DM_INTP_AUG, _db_data, DM_L2_OFST);
  SET_REG_FROM_DB_PTR(DM_INTP_AUG, _db_data, DM_L1_SL);
  SET_REG_FROM_DB_PTR(DM_INTP_AUG, _db_data, DM_L1_OFST);
  SET_REG_FROM_DB_PTR(DM_LUMA_LUT1, _db_data, DM_LM_Y2);
  SET_REG_FROM_DB_PTR(DM_LUMA_LUT1, _db_data, DM_LM_Y1);
  SET_REG_FROM_DB_PTR(DM_LUMA_LUT1, _db_data, DM_LM_Y0);
  SET_REG_FROM_DB_PTR(DM_LUMA_LUT2, _db_data, DM_LM_Y5);
  SET_REG_FROM_DB_PTR(DM_LUMA_LUT2, _db_data, DM_LM_Y4);
  SET_REG_FROM_DB_PTR(DM_LUMA_LUT2, _db_data, DM_LM_Y3);
  SET_REG_FROM_DB_PTR(DM_SL_CTL, _db_data, DM_SL_EN);
  SET_REG_FROM_DB_PTR(DM_SL_CTL, _db_data, DM_SL_HR);
  SET_REG_FROM_DB_PTR(DM_SL_CTL, _db_data, DM_SL_Y2);
  SET_REG_FROM_DB_PTR(DM_SL_CTL, _db_data, DM_SL_Y1);
#if EN_DM_LIGHTWEIGHT
  SET_REG_FROM_DB_PTR(DM_HFTD_CTL, _db_data, DM_CORE_TH1);
#endif
  SET_REG_FROM_DB_PTR(DM_HFTD_CTL, _db_data, DM_HD_GN2);
  SET_REG_FROM_DB_PTR(DM_HFTD_CTL, _db_data, DM_HD_GN1);
  SET_REG_FROM_DB_PTR(DM_HFTD_CTL, _db_data, DM_HT_GN2);
  SET_REG_FROM_DB_PTR(DM_HFTD_CTL, _db_data, DM_HT_GN1);
  SET_REG_FROM_DB_PTR(DM_NR_STR, _db_data, DM_N2_STR);
  SET_REG_FROM_DB_PTR(DM_NR_STR, _db_data, DM_N1_STR);
  SET_REG_FROM_DB_PTR(DM_NR_STR, _db_data, DM_N0_STR);
  SET_REG_FROM_DB_PTR(DM_NR_STR, _db_data, DM_XTK_SL);
  SET_REG_FROM_DB_PTR(DM_NR_STR, _db_data, DM_XTK_OFST);
  SET_REG_FROM_DB_PTR(DM_NR_STR, _db_data, DM_XTK_RAT);
  SET_REG_FROM_DB_PTR(DM_NR_ACT, _db_data, DM_NGR);
  SET_REG_FROM_DB_PTR(DM_NR_ACT, _db_data, DM_NSL);
  SET_REG_FROM_DB_PTR(DM_NR_ACT, _db_data, DM_N2_OFST);
  SET_REG_FROM_DB_PTR(DM_NR_ACT, _db_data, DM_N1_OFST);
  SET_REG_FROM_DB_PTR(DM_NR_ACT, _db_data, DM_N0_OFST);
#if EN_DM_LIGHTWEIGHT
  SET_REG_FROM_DB_PTR(DM_HF_STR, _db_data, DM_CORE_TH2);
#endif
  SET_REG_FROM_DB_PTR(DM_HF_STR, _db_data, DM_HI_RAT);
  SET_REG_FROM_DB_PTR(DM_HF_STR, _db_data, DM_H3_GN);
  SET_REG_FROM_DB_PTR(DM_HF_STR, _db_data, DM_H2_GN);
  SET_REG_FROM_DB_PTR(DM_HF_STR, _db_data, DM_H1_GN);
  SET_REG_FROM_DB_PTR(DM_HF_STR, _db_data, DM_HA_STR);
  SET_REG_FROM_DB_PTR(DM_HF_ACT1, _db_data, DM_H2_UPB);
  SET_REG_FROM_DB_PTR(DM_HF_ACT1, _db_data, DM_H2_LWB);
  SET_REG_FROM_DB_PTR(DM_HF_ACT1, _db_data, DM_H1_UPB);
  SET_REG_FROM_DB_PTR(DM_HF_ACT1, _db_data, DM_H1_LWB);
  SET_REG_FROM_DB_PTR(DM_HF_ACT2, _db_data, DM_HSLL);
  SET_REG_FROM_DB_PTR(DM_HF_ACT2, _db_data, DM_HSLR);
  SET_REG_FROM_DB_PTR(DM_HF_ACT2, _db_data, DM_H3_UPB);
  SET_REG_FROM_DB_PTR(DM_HF_ACT2, _db_data, DM_H3_LWB);
  SET_REG_FROM_DB_PTR(DM_CLIP, _db_data, DM_CLIP_TH);
  SET_REG_FROM_DB_PTR(DM_CLIP, _db_data, DM_UN_TH);
  SET_REG_FROM_DB_PTR(DM_CLIP, _db_data, DM_OV_TH);
  SET_REG_FROM_DB_PTR(DM_P1_ACT, _db_data, DM_P1_UPB);
  SET_REG_FROM_DB_PTR(DM_P1_ACT, _db_data, DM_P1_LWB);
#if EN_DM_LIGHTWEIGHT
  SET_REG_FROM_DB_PTR(DM_LR_RAT, _db_data, DM_LR_RAT);
#endif
  SET_REG_FROM_DB_PTR(DM_HFTD_CTL2, _db_data, DM_HD_GN3);
  SET_REG_FROM_DB_PTR(DM_HFTD_CTL2, _db_data, DM_HFRB_GN);
#if EN_DM_LIGHTWEIGHT
  SET_REG_FROM_DB_PTR(DM_EST_CTL, _db_data, DM_P2_CLIP);
#endif
  SET_REG_FROM_DB_PTR(DM_EST_CTL, _db_data, DM_P1_BLD);
  SET_REG_FROM_DB_PTR(DM_INT_CTL, _db_data, DM_INT_LTH);
  SET_REG_FROM_DB_PTR(DM_INT_CTL, _db_data, DM_INT_CDTH);
#if EN_DM_LIGHTWEIGHT
  SET_REG_FROM_DB_PTR(DM_INT_CTL, _db_data, DM_LPG_GTH);
  SET_REG_FROM_DB_PTR(DM_INT_CTL, _db_data, DM_LPG_LTH);
#endif
  SET_REG_FROM_DB_PTR(DM_EE, _db_data, DM_HPOS_GN);
  SET_REG_FROM_DB_PTR(DM_EE, _db_data, DM_HNEG_GN);
  SET_REG_FROM_DB_PTR(DM_LMT, _db_data, DM_LMT_UPB);
  SET_REG_FROM_DB_PTR(DM_LMT, _db_data, DM_LMT_LWB);
  SET_REG_FROM_DB_PTR(DM_LMT, _db_data, DM_LMT_EN);
  SET_REG_FROM_DB_PTR(DM_RCCC, _db_data, DM_RCDM_SL);
  SET_REG_FROM_DB_PTR(DM_RCCC, _db_data, DM_RCCC_EN);
  SET_REG_FROM_DB_PTR(DM_HFD_1, _db_data, DM_HFD_CDG_SL);
  SET_REG_FROM_DB_PTR(DM_HFD_1, _db_data, DM_HFD_CDG_OFST);
  SET_REG_FROM_DB_PTR(DM_HFD_1, _db_data, DM_HFD_DGRD_SL);
  SET_REG_FROM_DB_PTR(DM_HFD_1, _db_data, DM_HFD_DGRD_OFST);
#if EN_DM_LIGHTWEIGHT
  SET_REG_FROM_DB_PTR(DM_HFD_2, _db_data, DM_HFD_CCG_TH);
  SET_REG_FROM_DB_PTR(DM_HFD_2, _db_data, DM_HFD_STR);
#endif

  return 0;
}

template<class T>
int HwBlockDM<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
    isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                        : NSIspTuning::IDXCACHE_STAGE_P2;

  const bool is_enable = BaseClass::isEnable(ctrl);

  const bool is_w_path =
    isBelongedToPass1() ? (ctrl->base->RgbwModeInfo.rgbwMode &&
                           ctrl->base->RgbwModeInfo.fgWpath)
                        : (ctrl->base_imgsys->RgbwModeInfo.rgbwMode &&
                           ctrl->base_imgsys->RgbwModeInfo.fgWpath);

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  if (is_enable == false) {
    p_regs->DM_INTP_CRS.bits.DM_BYP = 1;
  } else {
    if (is_w_path) {
      p_regs->DM_INTP_CRS.bits.DM_MN_MODE = 1;
      p_regs->DM_DSB.bits.DM_FL_MODE = 1;
      p_regs->DM_DSB.bits.DM_SL_RAT = 16;
      p_regs->DM_DSB.bits.DM_SC_RAT = 16;
      p_regs->DM_RCCC.bits.DM_RCCC_EN = 0;
    } else {
      if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
        p_regs->DM_DSB.bits.DM_FL_MODE = 0;
        p_regs->DM_DSB.bits.DM_SL_RAT = 0;
        p_regs->DM_DSB.bits.DM_SC_RAT = 0;
      } else {
        p_regs->DM_DSB.bits.DM_FL_MODE = 0;
        p_regs->DM_DSB.bits.DM_SL_RAT = 0;
        p_regs->DM_DSB.bits.DM_SC_RAT = 0;
      }
      p_regs->DM_INTP_CRS.bits.DM_MN_MODE =
        (ctrl->base_imgsys->srcimg_descriptor.format ==
          kImageFormatMtkRawMono)?
          1 : 0;
    }
    p_regs->DM_INTP_CRS.bits.DM_BYP = 0;
  }

  BaseClass::setTopEnable(is_enable, tuning_buf);

  int32_t DB_logEnable =
    mtk::isphal::GET_PROP("vendor.isp.db_apply_log", 0);

  if (DB_logEnable) {
    HAL_LLD1(
      "DM reg "
      "DM_INTP_CRS(0x%08x) "
      "DM_INTP_NAT(0x%08x) "
      "DM_INTP_AUG(0x%08x) "
      "DM_LUMA_LUT1(0x%08x) "
      "DM_LUMA_LUT2(0x%08x) "
      "DM_SL_CTL(0x%08x) "
      "DM_HFTD_CTL(0x%08x) "
      "DM_NR_STR(0x%08x) "
      "DM_NR_ACT(0x%08x) "
      "DM_HF_STR(0x%08x) "
      "DM_HF_ACT1(0x%08x) "
      "DM_HF_ACT2(0x%08x) "
      "DM_CLIP(0x%08x) "
      "DM_DSB(0x%08x) "
      "DM_P1_ACT(0x%08x) "
#if EN_DM_LIGHTWEIGHT
      "DM_LR_RAT(0x%08x) "
#endif
      "DM_HFTD_CTL2(0x%08x) "
      "DM_EST_CTL(0x%08x) "
      "DM_SPARE_2(0x%08x) "
      "DM_SPARE_3(0x%08x) "
      "DM_INT_CTL(0x%08x) "
      "DM_EE(0x%08x) "
      "DM_LMT(0x%08x) "
      "DM_RCCC(0x%08x) "
#if EN_DM_LIGHTWEIGHT
      "DM_HFD_2(0x%08x) "
#endif
      "DM_HFD_1(0x%08x)",
      p_regs->DM_INTP_CRS.val,
      p_regs->DM_INTP_NAT.val,
      p_regs->DM_INTP_AUG.val,
      p_regs->DM_LUMA_LUT1.val,
      p_regs->DM_LUMA_LUT2.val,
      p_regs->DM_SL_CTL.val,
      p_regs->DM_HFTD_CTL.val,
      p_regs->DM_NR_STR.val,
      p_regs->DM_NR_ACT.val,
      p_regs->DM_HF_STR.val,
      p_regs->DM_HF_ACT1.val,
      p_regs->DM_HF_ACT2.val,
      p_regs->DM_CLIP.val,
      p_regs->DM_DSB.val,
      p_regs->DM_P1_ACT.val,
#if EN_DM_LIGHTWEIGHT
      p_regs->DM_LR_RAT.val,
#endif
      p_regs->DM_HFTD_CTL2.val,
      p_regs->DM_EST_CTL.val,
      p_regs->DM_SPARE_2.val,
      p_regs->DM_SPARE_3.val,
      p_regs->DM_INT_CTL.val,
      p_regs->DM_EE.val,
      p_regs->DM_LMT.val,
      p_regs->DM_RCCC.val,
#if EN_DM_LIGHTWEIGHT
      p_regs->DM_HFD_2.val,
#endif
      p_regs->DM_HFD_1.val);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_DM_R1
template class HwBlockDM<cam_dm_r1>;
#endif
#if EN_DM_R1W
template class HwBlockDM<cam_dm_r1w>;
#endif
#if EN_DM_T1
template class HwBlockDM<img_dm_t1>;
#endif



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
