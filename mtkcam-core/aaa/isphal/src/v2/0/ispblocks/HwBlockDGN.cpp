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
#include <ispblocks/HwBlockDGN.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>

#define LOG_TAG "HwBlockDGN"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockDGN<T>::HwBlockDGN(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_DGN);
}

template <class T>
int HwBlockDGN<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
    isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                        : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  int ispFunctionDGN = F_TOP_DB_MODULE_DGN_R1;
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
      ispFunctionDGN = F_TOP_DB_MODULE_DGN_R1;
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
      ispFunctionDGN = F_TOP_DB_MODULE_DGN_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionDGN);

  // decistion p1 DGN
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // DGN R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDGN_R1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DGN_R1", "adb(%d) profile(%d)",
                    !is_enable_dbg, is_enable_profile);
    }
  }

  // decistion p2 DGN
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // DGN T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDGN_T1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DGN_T1", "adb(%d) profile(%d)",
                    !is_enable_dbg, is_enable_profile);
    }
  }

  return 0;
}

template <class T>
int HwBlockDGN<T>::getNvram(TuningBuffer* tuning_buf,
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

  return 0;
}

template<class T>
int HwBlockDGN<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (is_enable) {
      auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tuning_buf->getData()));

      uint32_t gain =
        ctrl->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain;
      if (ctrl->base->hwhdr_info.i4fus_num >= 2) {
        int32_t i4max_obc_ofst = 0;
        int bit_depth = 12;

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) \
    || defined(ISP_HAL_MT6895)
        GroupType::SubGroupId align_sub_gid = getSubGroupId();

        switch (ctrl->base->rMapping_Info.eSensorFeature) {
          case ESensorFeature_ms_2exp_se_ne:
          case ESensorFeature_dcg_3exp_dcg12_sge:
          case ESensorFeature_dcg_3exp_dcg14_sge:
          case ESensorFeature_qdol4_3exp_mqd12_se:
          case ESensorFeature_qdol4_3exp_mqd14_se:
            bit_depth = 12;
            align_sub_gid = GroupType::SubGroupId_R2;
            break;
          case ESensorFeature_stg_2exp_ne_se:
          case ESensorFeature_stg_3exp_ne_me_se:
          case ESensorFeature_rcfg_1exp_ne:
          case ESensorFeature_ms_2exp_ne_se:
          case ESensorFeature_dcg_2exp_hcg_lcg:
          case ESensorFeature_dcg_3exp_hcg_lcg_sge:
          case ESensorFeature_dcg_3exp_sge_hcg_lcg:
          case ESensorFeature_fc_2exp_quad:
          case ESensorFeature_fc_3exp_quad:
          case ESensorFeature_fmtfc_2exp_ne_se:
          case ESensorFeature_fmtfc_3exp_ne_me_se:
            bit_depth = 12;
            align_sub_gid = GroupType::SubGroupId_R1;
            break;
          case ESensorFeature_dcg_2exp_dcg12:
          case ESensorFeature_dcg_2exp_dcg14:
          case ESensorFeature_dcg_3exp_sge_dcg12:
          case ESensorFeature_dcg_3exp_sge_dcg14:
          case ESensorFeature_qdol4_3exp_ne_mqd12:
          case ESensorFeature_qdol4_3exp_ne_mqd14:
          case ESensorFeature_qdol4_4exp_mqd12_mqd12:
          case ESensorFeature_qdol4_4exp_mqd14_mqd14:
          case ESensorFeature_fc_2exp_mqd12:
          case ESensorFeature_fc_2exp_mqd14:
            bit_depth = 14;
            align_sub_gid = GroupType::SubGroupId_R1;
            break;
          default:
            MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                              "undefined eSensorFeature(%d)",
                              ctrl->base->rMapping_Info.eSensorFeature);
            break;
        }

        size_t align_groud_idx = subGroupId2CtrlIdx(align_sub_gid);

        i4max_obc_ofst = ctrl->hwblock_obc_info[align_groud_idx].ofst.max_ofst;
#else
        for (int i = 0; i < ctrl->base->hwhdr_info.i4fus_num; i++) {
          if (i4max_obc_ofst > ctrl->hwblock_obc_info[i].ofst.max_ofst) {
            i4max_obc_ofst = ctrl->hwblock_obc_info[i].ofst.max_ofst;
          }
        }
#endif

        MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                          "bit_depth(%d) i4max_obc_ofst(%d)",
                          bit_depth, i4max_obc_ofst);

        gain = gain * static_cast<float>((1 << bit_depth) - 1) /
          (((1 << bit_depth) - 1) + i4max_obc_ofst) + 0.5;
      }

      buf->dgn_param.gain = gain;
    }
  }

  uint32_t fakeTrawDGN =
    mtk::isphal::GET_PROP("vendor.isp.dgn.val", 0);

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (is_enable) {
      auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tuning_buf->getData()));
      buf->dgn_param.gain = (fakeTrawDGN != 0)?
        fakeTrawDGN:
        ctrl->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain;
    }
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
template class HwBlockDGN<cam_dgn_r1>;
#ifndef TRAW_WO_RAW_MOD
template class HwBlockDGN<img_dgn_t1>;
#endif


};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
