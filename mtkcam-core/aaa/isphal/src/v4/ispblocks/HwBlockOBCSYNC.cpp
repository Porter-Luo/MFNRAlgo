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
#define LOG_TAG "HwBlockOBCSYNC"
#include <isphalimp/utils/Properties.h>  // mtk::isphal::property_get_int32
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // CC_UNLIKELY, CC_LIKELY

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

inline static int64_t _bit_diff_transfer_comp(int bit_diff, int64_t comp) {
  if (bit_diff >= 0) {
    if (comp >= 0) {
      return (comp << bit_diff);
    } else {
      return -(abs(comp) << bit_diff);
    }
  } else {
    if (comp >= 0) {
       return ((comp + (1 << (-bit_diff - 1))) >> (-bit_diff));
    } else {
      return -((abs(comp) + (1 << (-bit_diff - 1))) >> (-bit_diff));
    }
  }
}

template <class T>
int HwBlockOBCSYNC<T>::decision(TuningBuffer* /* tuning_buf */,
                            v1_0::IspBlockControl* ctrl) {
  BaseClass::setEnable(ctrl, true);
  return 0;
}

template <class T>
int HwBlockOBCSYNC<T>::getNvram(TuningBuffer* /* tuning_buf */,
                                v1::ITuningDataProvider* /* provider */,
                                v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    IspBlockControl::VHDR_SETTING& instance_info_r1 =
      ctrl->vhdr_instance_info[
        GroupType::subGroupId2CtrlIdx(GroupType::SubGroupId_R1)];
    IspBlockControl::VHDR_SETTING& instance_info_r2 =
      ctrl->vhdr_instance_info[
        GroupType::subGroupId2CtrlIdx(GroupType::SubGroupId_R2)];
    IspBlockControl::VHDR_SETTING& instance_info_r3 =
      ctrl->vhdr_instance_info[
        GroupType::subGroupId2CtrlIdx(GroupType::SubGroupId_R3)];

    float max_obc_ofst = 0;
    int bit_depth = instance_info_r1.operator_info.operator_bit;
    int max_value =
      _bit_diff_transfer_comp(
        bit_depth - ctrl->base->sensor_info.sensor_raw_bit,
        ctrl->base->sensor_info.saturation_level);

    if (instance_info_r1.hwblock_obc_info.is_valid) {
      max_obc_ofst = instance_info_r1.hwblock_obc_info.ofst.max_ofst;
    } else {
      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                  "invalid OBC ofst for R1");
    }

    if (ctrl->base->hwhdr_info.i4fus_num >= 2) {
      if (instance_info_r2.hwblock_obc_info.is_valid) {
        if (max_obc_ofst > instance_info_r2.hwblock_obc_info.ofst.max_ofst) {
          max_obc_ofst = instance_info_r2.hwblock_obc_info.ofst.max_ofst;
        }
      } else {
        HAL_LLE1("invalid OBC ofst for R2");
      }
    }

    if (ctrl->base->hwhdr_info.i4fus_num >= 3) {
      if (instance_info_r3.hwblock_obc_info.is_valid) {
        if (max_obc_ofst > instance_info_r3.hwblock_obc_info.ofst.max_ofst) {
          max_obc_ofst = instance_info_r3.hwblock_obc_info.ofst.max_ofst;
        }
      } else {
        HAL_LLE1("invalid OBC ofst for R3");
      }
    }
    ctrl->base->obc_bit_depth = bit_depth;
    ctrl->base->obc_gain =
      512 * static_cast<float>(max_value) / (max_value + max_obc_ofst) + 0.5;
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    IspBlockControl::VHDR_SETTING& instance_info_t1 =
      ctrl->vhdr_instance_info[
        GroupType::subGroupId2CtrlIdx(GroupType::SubGroupId_T1)];

    ctrl->base->obc_bit_depth = instance_info_t1.operator_info.operator_bit;

    if (instance_info_t1.hwblock_obc_info.is_valid) {
      float max_obc_ofst = instance_info_t1.hwblock_obc_info.ofst.max_ofst;
      int max_value =
        _bit_diff_transfer_comp(instance_info_t1.hwblock_obc_info.bit_diff,
                                ctrl->base->sensor_info.saturation_level);
      ctrl->base->obc_gain =
        512 * static_cast<float>(max_value) / (max_value + max_obc_ofst) + 0.5;
    } else if (ctrl->base_imgsys->
                 rMapping_Info_with_sys_info.mapping_info.eAction ==
                   EAction_Capture) {
      ctrl->base->obc_gain = 512;
      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                  "Capture & OBC_T1 disable ==> OBC gain force set 512");
    } else {
      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                  "invalid OBC ofst for T1");
    }
  }

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
              "obc_gain(%d) obc_bit_depth(%d)",
              ctrl->base->obc_gain, ctrl->base->obc_bit_depth);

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
    for (uint32_t i = (uint32_t)GroupType::SubGroupId_R1;
          i <= GroupType::SubGroupId_R3; i++) {
      size_t group_idx =
        GroupType::subGroupId2CtrlIdx(static_cast<GroupType::SubGroupId>(i));
      IspBlockControl::VHDR_SETTING& instance_info =
        ctrl->vhdr_instance_info[group_idx];

      if (instance_info.is_valid) {
        if (instance_info.operator_info.exp_mode == EExposure_NE) {
          align_sub_gid = static_cast<GroupType::SubGroupId>(i);
          needSync[group_idx] = false;
        } else if (instance_info.operator_info.exp_mode != EExposure_OFF &&
                   instance_info.hwblock_obc_info.sw_gray_sync) {
          needSync[group_idx] = true;
        } else {
          needSync[group_idx] = false;
        }
      } else {
        needSync[group_idx] = false;
        HAL_LLE1("vhdr info is invalid. gid(%d) gid2Ctrl(%lu)", i, group_idx);
      }
    }

    for (uint32_t i = (uint32_t)GroupType::SubGroupId_R1;
          i <= GroupType::SubGroupId_R3; i++) {
      size_t source_ctrl_idx =
        GroupType::subGroupId2CtrlIdx(static_cast<GroupType::SubGroupId>(i));
      size_t align_ctrl_idx =
        GroupType::subGroupId2CtrlIdx(align_sub_gid);
      IspBlockControl::VHDR_SETTING& source_instance_info =
        ctrl->vhdr_instance_info[source_ctrl_idx];
      IspBlockControl::VHDR_SETTING& align_instance_info =
        ctrl->vhdr_instance_info[align_ctrl_idx];

      mtk_cam_uapi_regmap_raw_obc* p_regs = nullptr;

      switch (static_cast<GroupType::SubGroupId>(i)) {
        case IspGroupType_OBC::SubGroupId_R1:
#if EN_OBC_R1
#if EN_OBC_R1W
          p_regs = ctrl->base->RgbwModeInfo.fgWpath?
            &(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
              reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.obc_r1):
            &(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
              reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.obc_r1);
#else
          p_regs =
            &(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
              reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.obc_r1);
#endif
#endif
          break;
        case IspGroupType_OBC::SubGroupId_R2:
#if EN_OBC_R2
#if EN_OBC_R2W
          p_regs = ctrl->base->RgbwModeInfo.fgWpath?
            &(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
              reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.obc_r2):
            &(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
              reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.obc_r2);
#else
          p_regs =
            &(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
              reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.obc_r2);
#endif
#endif
          break;
        case IspGroupType_OBC::SubGroupId_R3:
#if EN_OBC_R3
#if EN_OBC_R3W
          p_regs = ctrl->base->RgbwModeInfo.fgWpath?
            &(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
              reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.obc_r3):
            &(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
              reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.obc_r3);
#else
          p_regs =
            &(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
              reinterpret_cast<uint32_t*>(tuning_buf->getData()))->prot.obc_r3);
#endif
#endif
          break;
        default:
          break;
      }

      if (needSync[source_ctrl_idx]) {
        int32_t i4Align_Rto = 0;
        if (source_instance_info.operator_info.exp_mode == EExposure_SE) {
          i4Align_Rto = ctrl->base->ae_info.calc_table.full_ratio;
        } else if (source_instance_info.operator_info.exp_mode ==
                   EExposure_ME) {
          i4Align_Rto = ctrl->base->ae_info.calc_table.table[
            AE_EXP_MODE_NE_T].ratio;
        }
        if (i4Align_Rto == 0) { i4Align_Rto = 1000; }

       p_regs->OBC_GRAY_BLD_0.bits.OBC_BLD_MXRT =
           align_instance_info.hwblock_obc_info.OBC_BLD_MXRT;

        int32_t align_ofst_avg =
            align_instance_info.hwblock_obc_info.is_valid
                ? -1 * align_instance_info.hwblock_obc_info.ofst.avg_with_bit
                : 0;

        int32_t ofst_avg =
            source_instance_info.hwblock_obc_info.is_valid
                ? -1 * source_instance_info.hwblock_obc_info.ofst.avg_with_bit
                : 0;

        int32_t align_gray_bld_low =
            align_instance_info.hwblock_obc_info.OBC_BLD_LOW;
        int32_t gray_bld_low_align =
            ((align_gray_bld_low + align_ofst_avg) * 1000 +
             (i4Align_Rto / 2)) /
                i4Align_Rto -
            ofst_avg;
        p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_LOW = gray_bld_low_align;

        int32_t align_gray_bld_slp =
            align_instance_info.hwblock_obc_info.OBC_BLD_SLP;
        int32_t gray_bld_slp =
            (align_gray_bld_slp * i4Align_Rto + 500) / 1000;

        if (gray_bld_slp > 4095.0f) { gray_bld_slp = 4095.0f; }
        p_regs->OBC_GRAY_BLD_1.bits.OBC_BLD_SLP = gray_bld_slp;
      }

      int32_t logEnable =
          mtk::isphal::GET_PROP("vendor.debug.isp.obc_apply_log", 0);
      if (logEnable && p_regs) {
        HAL_LLD1(
          "OBC_sync sub group(%d), is_sync(%d), target group idx(%d) "
          "OBC_DBS(0x%08x), OBC_GRAY_BLD_0(0x%08x), OBC_GRAY_BLD_1(0x%08x) "
          "OBC_WBG_RB(0x%08x), OBC_WBG_G(0x%08x), OBC_WBIG_RB(0x%08x) "
          "OBC_WBIG_G(0x%08x), OBC_OBG_RB(0x%08x), OBC_OBG_G(0x%08x) "
          "OBC_OFFSET_R(0x%08x), OBC_OFFSET_GR(0x%08x), OBC_OFFSET_GB(0x%08x) "
          "OBC_OFFSET_B(0x%08x), OBC_ACT_WIN_X(0x%08x), OBC_ACT_WIN_Y(0x%08x)",
          i, needSync[source_ctrl_idx], align_sub_gid,
          p_regs->OBC_DBS.val, p_regs->OBC_GRAY_BLD_0.val,
          p_regs->OBC_GRAY_BLD_1.val, p_regs->OBC_WBG_RB.val,
          p_regs->OBC_WBG_G.val, p_regs->OBC_WBIG_RB.val,
          p_regs->OBC_WBIG_G.val, p_regs->OBC_OBG_RB.val, p_regs->OBC_OBG_G.val,
          p_regs->OBC_OFFSET_R.val, p_regs->OBC_OFFSET_GR.val,
          p_regs->OBC_OFFSET_GB.val, p_regs->OBC_OFFSET_B.val,
          p_regs->OBC_ACT_WIN_X.val, p_regs->OBC_ACT_WIN_Y.val);
      }
    }
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_OBCSYNC
template class HwBlockOBCSYNC<cam_obcsync>;
template class HwBlockOBCSYNC<img_obcsync>;
#endif
#if EN_OBCSYNCW
template class HwBlockOBCSYNC<cam_obcsyncw>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
