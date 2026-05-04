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
#define LOG_TAG "HwBlockWB"
#include <ispblocks/HwBlockWB.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>
#include <isphal/utils/PropertyStrings.h>

#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockWB<T>::HwBlockWB(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_WB);
}

template <class T>
int HwBlockWB<T>::decision(TuningBuffer* /* tuning_buf */,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
    isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                        : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  int ispFunctionWB = F_TOP_DB_MODULE_WB_R1;
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
      ispFunctionWB = F_TOP_DB_MODULE_WB_R1;
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
      ispFunctionWB = F_TOP_DB_MODULE_WB_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionWB);

  // decistion p1 WB
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // WB R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bWB_R1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG_V4("WB_r1", "adb(%d) profile XXX(%d)",
                    !is_enable_dbg, is_enable_profile);
    }
  }

  // decistion p2 WB
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // WB T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bWB_T1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4("WB_T1", "adb(%d) profile(%d)",
                    !is_enable_dbg, is_enable_profile);
    }
  }

  return 0;
}

template <class T>
int HwBlockWB<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* /* provider */,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  if (sub_gid == GroupType::SubGroupId_R1) {
    mtk_cam_uapi_meta_raw_stats_cfg* _p_reg_cam =
      (reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
          reinterpret_cast<uint32_t*>(tuning_buf->getData())));

    ctrl->base->isp_wb_info.wb_gain_b = ctrl->base->awb_info.rpg.i4B;
    ctrl->base->isp_wb_info.wb_gain_gb = ctrl->base->awb_info.rpg.i4G;
    ctrl->base->isp_wb_info.wb_gain_gr = ctrl->base->awb_info.rpg.i4G;
    ctrl->base->isp_wb_info.wb_gain_r = ctrl->base->awb_info.rpg.i4R;
    memcpy(&(ctrl->base->isp_wb_info.debug_info[0]),
           &(_p_reg_cam->prot.wb_param.debug_info[0]),
           sizeof(_p_reg_cam->prot.wb_param.debug_info[0]) *
              MTK_CAM_WB_DEBUG_INFO_SIZE);
  }

  return 0;
}

template<class T>
int HwBlockWB<T>::apply(TuningBuffer* tuning_buf,
                        v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  // TODO(MTK): add implementation here
  // if (is_enable) {
  // }

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1 &&
      ctrl->base->is_camsys_reprocess == true) {
    if (is_enable) {
      // FAKE data to cover 3a setting
      RegType* p_reg = BaseClass::getRegisters(tuning_buf, ctrl);

      p_reg->gain_r = ctrl->base->awb_info.rpg.i4R;
      p_reg->gain_g = ctrl->base->awb_info.rpg.i4G;
      p_reg->gain_b = ctrl->base->awb_info.rpg.i4B;
      p_reg->clip = 16777215;  // default value

      ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);

      memcpy(p_param->debug_info,
             &ctrl->base->awb_info.debug_info,
             sizeof(p_param->debug_info));
    }
  }

  uint32_t fakeTrawWB_R =
    mtk::isphal::GET_PROP("vendor.isp.wb_r.val", 0);
  uint32_t fakeTrawWB_G =
    mtk::isphal::GET_PROP("vendor.isp.wb_g.val", 0);
  uint32_t fakeTrawWB_B =
    mtk::isphal::GET_PROP("vendor.isp.wb_b.val", 0);

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (is_enable) {
      RegType* p_reg = BaseClass::getRegisters(tuning_buf, ctrl);

      p_reg->gain_r = (fakeTrawWB_R)?
        fakeTrawWB_R: ctrl->base->awb_info.pgn.i4R;
      p_reg->gain_g = (fakeTrawWB_G)?
        fakeTrawWB_G: ctrl->base->awb_info.pgn.i4G;
      p_reg->gain_b = (fakeTrawWB_B)?
        fakeTrawWB_B: ctrl->base->awb_info.pgn.i4B;

      p_reg->clip = 16777215;  // default value

      ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);

      memcpy(p_param->debug_info,
             &ctrl->base->awb_info.debug_info,
             sizeof(p_param->debug_info));

      const bool wPath = ctrl->base_imgsys->RgbwModeInfo.rgbwMode &&
                         ctrl->base_imgsys->RgbwModeInfo.fgWpath;
      if (wPath) {
        p_reg->gain_r = 512;
        p_reg->gain_g = 512;
        p_reg->gain_b = 512;
        memset(p_param->debug_info, 0, sizeof(p_param->debug_info));
      }

      if (ctrl->userSettingAwb) {
        mtk::isphal::UserSettingAwb* pUserAwb =
          reinterpret_cast<mtk::isphal::UserSettingAwb*>(ctrl->userSettingAwb);
        HAL_LLD1("[Frame:%lu] UserSettingAwb(%p): "
          "gain_r(%d), gain_g(%d), gain_b(%d), "
          "debug_info[0](%d), debug_info[19](%d), debug_info[38](%d)",
          ctrl->base->u8Id, pUserAwb, pUserAwb->gain_r, pUserAwb->gain_g,
          pUserAwb->gain_b, pUserAwb->debug_info[0], pUserAwb->debug_info[19],
          pUserAwb->debug_info[38]);

        p_reg->gain_r = (fakeTrawWB_R)?
          fakeTrawWB_R: pUserAwb->gain_r;
        p_reg->gain_g = (fakeTrawWB_G)?
          fakeTrawWB_G: pUserAwb->gain_g;
        p_reg->gain_b = (fakeTrawWB_B)?
          fakeTrawWB_B: pUserAwb->gain_b;
        p_reg->clip = 16777215;  // default value

        memcpy(p_param->debug_info, pUserAwb->debug_info,
               sizeof(p_param->debug_info));
      }
    }
  }

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
#if EN_WB_R1
template class HwBlockWB<cam_wb_r1>;
#endif
#if EN_WB_T1
template class HwBlockWB<img_wb_t1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
