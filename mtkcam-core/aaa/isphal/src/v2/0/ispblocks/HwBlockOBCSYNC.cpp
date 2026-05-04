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
#include <isphalimp/utils/Properties.h>  // mtk::isphal::property_get_int32
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // CC_UNLIKELY, CC_LIKELY

#define LOG_TAG "HwBlockOBCSYNC"

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <ispblocks/HwBlockOBCSYNC.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockOBCSYNC<T>::HwBlockOBCSYNC(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, 0) {}

template <class T>
int HwBlockOBCSYNC<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  return 0;
}

template <class T>
int HwBlockOBCSYNC<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                              v1_0::IspBlockControl* ctrl) {
  return 0;
}

template <class T>
int HwBlockOBCSYNC<T>::apply(TuningBuffer* tuning_buf,
                           v1_0::IspBlockControl* ctrl) {
  // R1, R2, R3
  bool needSync[3] = {};
  GroupType::SubGroupId align_sub_gid = GroupType::SubGroupId_R1;

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  if ((ctrl->base->hwhdr_info.i4fus_num >= 2) &&
      (e_stage == NSIspTuning::IDXCACHE_STAGE_P1)) {
      // align configuration
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)
    switch (ctrl->base->rMapping_Info.eSensorFeature) {
      case ESensorFeature_ms_2exp_se_ne:
      case ESensorFeature_dcg_3exp_dcg12_sge:
      case ESensorFeature_dcg_3exp_dcg14_sge:
        align_sub_gid = GroupType::SubGroupId_R1;
        if (ctrl->hwblock_obc_info[
            subGroupId2CtrlIdx(GroupType::SubGroupId_R2)].sw_gray_sync) {
          needSync[subGroupId2CtrlIdx(GroupType::SubGroupId_R2)] = true;
        }
        break;
      case ESensorFeature_ms_2exp_ne_se:
      case ESensorFeature_stg_2exp_ne_se:
      case ESensorFeature_stg_3exp_ne_me_se:
      case ESensorFeature_fc_2exp_quad:
      case ESensorFeature_fc_3exp_quad:
      case ESensorFeature_fmtfc_2exp_ne_se:
      case ESensorFeature_fmtfc_3exp_ne_me_se:
      case ESensorFeature_dcg_2exp_hcg_lcg:
      case ESensorFeature_dcg_3exp_hcg_lcg_sge:
      case ESensorFeature_dcg_3exp_sge_hcg_lcg:
        align_sub_gid = GroupType::SubGroupId_R2;
        if (ctrl->hwblock_obc_info[
            subGroupId2CtrlIdx(GroupType::SubGroupId_R1)].sw_gray_sync) {
          needSync[subGroupId2CtrlIdx(GroupType::SubGroupId_R1)] = true;
        }
        if (ctrl->hwblock_obc_info[
            subGroupId2CtrlIdx(GroupType::SubGroupId_R3)].sw_gray_sync) {
          needSync[subGroupId2CtrlIdx(GroupType::SubGroupId_R3)] = true;
        }
        break;
      case ESensorFeature_dcg_3exp_sge_dcg12:
      case ESensorFeature_dcg_3exp_sge_dcg14:
        align_sub_gid = GroupType::SubGroupId_R2;
        if (ctrl->hwblock_obc_info[
            subGroupId2CtrlIdx(GroupType::SubGroupId_R1)].sw_gray_sync) {
          needSync[subGroupId2CtrlIdx(GroupType::SubGroupId_R1)] = true;
        }
        break;
      default:
        MTKISPHAL_LOGD_IF((ctrl->base->u8Id > -1),
           "undefined sensor feature mode (%d)",
           ctrl->base->rMapping_Info.eSensorFeature);
        break;
    }
#else
    // Stagger2 Case: OBC_R1 align OBC_R2
    // Stagger3 Case: OBC_R1/3 align OBC_R2
    // mStream NE/SE Case: OBC_R1(SE) align OBC_R2(NE) same as Stagger2
    // mStream SE/NE Case: OBC_R2(SE) align OBC_R1(NE)
    if ((ctrl->base->hwhdr_info.hdr_type == EISP_HWHDRType_Stagger) ||
        (ctrl->base->hwhdr_info.hdr_type == EISP_HWHDRType_mStreamNESE)) {
      align_sub_gid = GroupType::SubGroupId_R2;
      needSync[subGroupId2CtrlIdx(GroupType::SubGroupId_R1)] = true;
      needSync[subGroupId2CtrlIdx(GroupType::SubGroupId_R3)] = true;
    } else if (ctrl->base->hwhdr_info.hdr_type == EISP_HWHDRType_mStreamSENE) {
      align_sub_gid = GroupType::SubGroupId_R1;
      needSync[subGroupId2CtrlIdx(GroupType::SubGroupId_R3)] = true;
    }
#endif

    for (uint32_t i = (uint32_t)GroupType::SubGroupId_R1;
          i <= GroupType::SubGroupId_R3; i++) {
      size_t source_ctrl_idx = subGroupId2CtrlIdx((GroupType::SubGroupId)i);
      size_t align_ctrl_idx = subGroupId2CtrlIdx(align_sub_gid);

      auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
          reinterpret_cast<uint32_t*>(tuning_buf->getData()));

      mtk_cam_uapi_regmap_raw_obc* p_regs = nullptr;

      switch ((GroupType::SubGroupId)i) {
        case IspGroupType_OBC::SubGroupId_R1:
          p_regs = &(buf->prot.obc_r1);
          break;
        case IspGroupType_OBC::SubGroupId_R2:
          p_regs = &(buf->prot.obc_r2);
          break;
#ifndef ISP_HAL_MT6879
        case IspGroupType_OBC::SubGroupId_R3:
          p_regs = &(buf->prot.obc_r3);
          break;
#endif
        default:
          break;
      }

      if (needSync[source_ctrl_idx]) {
        int32_t i4Align_Rto = ctrl->base->ae_info.calc_table.full_ratio;
        if (i == GroupType::SubGroupId_R3) {
          i4Align_Rto = ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_NE_T].ratio;
        }
        if (i4Align_Rto == 0) { i4Align_Rto = 1000; }

        p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_MXRT =
            ctrl->hwblock_obc_info[align_ctrl_idx].OBC_BLD_MXRT;

        int32_t align_ofst_avg =
            ctrl->hwblock_obc_info[align_ctrl_idx].ofst.is_valid
                ? ctrl->hwblock_obc_info[align_ctrl_idx].ofst.avg
                : 0;

        int32_t ofst_avg =
            ctrl->hwblock_obc_info[source_ctrl_idx].ofst.is_valid
                ? ctrl->hwblock_obc_info[source_ctrl_idx].ofst.avg
                : 0;

        int32_t align_gray_bld_low =
            ctrl->hwblock_obc_info[align_ctrl_idx].OBC_BLD_LOW;
        int32_t gray_bld_low_align =
            ((align_gray_bld_low + align_ofst_avg) * 1000 +
             (i4Align_Rto / 2)) /
                i4Align_Rto -
            ofst_avg;
        p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_LOW = gray_bld_low_align;

        int32_t align_gray_bld_slp =
            ctrl->hwblock_obc_info[align_ctrl_idx].OBC_BLD_SLP;
        int32_t gray_bld_slp =
            (align_gray_bld_slp * i4Align_Rto + 500) / 1000;

        if (gray_bld_slp > 4095.0f) { gray_bld_slp = 4095.0f; }
        p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_SLP = gray_bld_slp;
      }

      int32_t logEnable =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_apply_log", 0);
      if (logEnable) {
        MTKISPHAL_LOGD(
          "[%s] OBC_sync sub group(%d), is_sync(%d), target group idx(%d) "
          "OBC_DBS(0x%08x), OBC_GRAY_BLD_0(0x%08x), OBC_GRAY_BLD_1(0x%08x) "
          "OBC_WBG_RB(0x%08x), OBC_WBG_G(0x%08x), OBC_WBIG_RB(0x%08x) "
          "OBC_WBIG_G(0x%08x), OBC_OBG_RB(0x%08x), OBC_OBG_G(0x%08x) "
          "OBC_OFFSET_R(0x%08x), OBC_OFFSET_GR(0x%08x), OBC_OFFSET_GB(0x%08x) "
          "OBC_OFFSET_B(0x%08x), OBC_ACT_WIN_X(0x%08x), OBC_ACT_WIN_Y(0x%08x)",
          __FUNCTION__, i, needSync[source_ctrl_idx], align_sub_gid,
          p_regs->OBC_DBS, p_regs->OBC_GRAY_BLD_0, p_regs->OBC_GRAY_BLD_1,
          p_regs->OBC_WBG_RB, p_regs->OBC_WBG_G, p_regs->OBC_WBIG_RB,
          p_regs->OBC_WBIG_G, p_regs->OBC_OBG_RB, p_regs->OBC_OBG_G,
          p_regs->OBC_OFFSET_R, p_regs->OBC_OFFSET_GR, p_regs->OBC_OFFSET_GB,
          p_regs->OBC_OFFSET_B, p_regs->OBC_ACT_WIN_X, p_regs->OBC_ACT_WIN_Y);
      }
    }
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
template class HwBlockOBCSYNC<cam_obcsync>;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
