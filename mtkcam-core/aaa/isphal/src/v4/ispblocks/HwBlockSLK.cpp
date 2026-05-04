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
#define LOG_TAG "HwBlockSLK"
#include <ispblocks/HwBlockSLK.h>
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
HwBlockSLK<T>::HwBlockSLK(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {}

template <class T>
bool HwBlockSLK<T>::isEnable(
    const mtk::isphal::v1_0::IspBlockControl* /* ctrl */,
    int /* sub_module_idx */) const {
  // When disable SLK, still need to run apply to close slk_en of other modules.
  return true;
}

template <class T>
int HwBlockSLK<T>::decision(TuningBuffer* /* tuning_buf */,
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

  // const bool is_enable_profile = false;

  // decistion p1 SLK
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    const bool is_enable_dbg = ctrl->debug_ctl_disable.bSLK;
    const bool is_enable_dbg_lsc = ctrl->debug_ctl_disable.bLSC_R1;
    const bool p1_shading_enable = ctrl->base->shd_info.p1_shading_enable;

    if (sub_gid == GroupType::SubGroupId_R1) {
      // SLK R1

      if (is_enable_dbg || is_enable_dbg_lsc || !p1_shading_enable)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);
    }

    CAM_TOP_CONTROL_LOG_V4("SLK_R1",
                        "adb(%d) adb_lsc(%d) "
                        "p1_shading_enable(%d)",
                        !is_enable_dbg, !is_enable_dbg_lsc, p1_shading_enable);
  }

  // decistion p2 SLK
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    const bool is_enable_dbg = ctrl->debug_ctl_disable.bSLK;
    const bool is_enable_dbg_lsc = ctrl->debug_ctl_disable.bLSC_T1;
    const bool p1_shading_enable = ctrl->base->shd_info.p1_shading_enable;

    if (sub_gid == GroupType::SubGroupId_D1) {
      // SLK D1

      if (is_enable_dbg || is_enable_dbg_lsc || !p1_shading_enable)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);
    }

    IMG_TOP_CONTROL_LOG_V4("SLK_D1",
                        "adb(%d) adb_lsc(%d) "
                        "p1_shading_enable(%d)",
                        !is_enable_dbg, !is_enable_dbg_lsc, p1_shading_enable);
  }

  return 0;
}

template <class T>
int HwBlockSLK<T>::getNvram(TuningBuffer* tuning_buf,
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
  int ret = -1;

  // get Nvram SLK
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2 ||
       (e_stage == NSIspTuning::IDXCACHE_STAGE_P1 &&
          ctrl->base->is_camsys_reprocess)) {
      ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);
      if (ctrl->base_imgsys->mock_imgsys) {
        uint32_t u4Wd = ctrl->base->rCropRzInfo.sTGout.width();
        uint32_t u4Ht = ctrl->base->rCropRzInfo.sTGout.height();
        uint32_t u4Rx = 0, u4Ry = 0, u4R = 0;
        u4Rx = u4Wd / 2;
        u4Ry = u4Ht / 2;
        u4R = ((u4Rx + u4Ry) * 1448) >> 11;

        p_param->center_x = u4Rx;
        p_param->center_y = u4Ry;
        p_param->radius_0 = u4R * 3 / 10;
        p_param->radius_1 = u4R * 6 / 10;
        p_param->radius_2 = u4R * 8 / 10;

        // SLK gain default value
        p_param->gain0 = 0;
        p_param->gain1 = 64;
        p_param->gain2 = 128;
        p_param->gain3 = 192;
        p_param->gain4 = 255;
        HAL_LLD2_IF(debug_flag,
                    "mock mode slk_debug: param(%d %d %d %d %d %d "
                    "%d %d %d %d %lu %lu)",
                    p_param->center_x, p_param->center_y,
                    p_param->radius_0, p_param->radius_1,
                    p_param->radius_2, p_param->gain0, p_param->gain1,
                    p_param->gain2, p_param->gain3, p_param->gain4,
                    ctrl->base->rCropRzInfo.sTGout.width(),
                    ctrl->base->rCropRzInfo.sTGout.height());
      } else {
        // sw param
        p_param->center_x = ctrl->base_3a->lsc_info.sl2_info.i4CenterX;
        p_param->center_y = ctrl->base_3a->lsc_info.sl2_info.i4CenterY;
        p_param->radius_0 = ctrl->base_3a->lsc_info.sl2_info.i4R0;
        p_param->radius_1 = ctrl->base_3a->lsc_info.sl2_info.i4R1;
        p_param->radius_2 = ctrl->base_3a->lsc_info.sl2_info.i4R2;
        if (ctrl->base->rReProcSizeInfo.isReProcessResize) {
          HAL_LLD2_IF(debug_flag, "Reset FD size due to raw resized "
                      "(%lu) (%lu) (%lu) (%lu)",
                      ctrl->base->rCropRzInfo.sTGout.width(),
                      ctrl->base->rCropRzInfo.sTGout.height(),
                      ctrl->base->rReProcSizeInfo.sTGoutOrigin.width(),
                      ctrl->base->rReProcSizeInfo.sTGoutOrigin.height());
          uint32_t rto_x = ctrl->base->rReProcSizeInfo.sTGoutOrigin.width() /
                           ctrl->base->rCropRzInfo.sTGout.width();
          uint32_t rto_y = ctrl->base->rReProcSizeInfo.sTGoutOrigin.height() /
                           ctrl->base->rCropRzInfo.sTGout.height();
          p_param->center_x /= rto_x;
          p_param->center_y /= rto_y;
          p_param->radius_0 /= ((rto_x + rto_y) / 2);
          p_param->radius_1 /= ((rto_x + rto_y) / 2);
          p_param->radius_2 /= ((rto_x + rto_y) / 2);
        }
        p_param->gain0 = ctrl->base_3a->lsc_info.sl2_info.i4Gain0;
        p_param->gain1 = ctrl->base_3a->lsc_info.sl2_info.i4Gain1;
        p_param->gain2 = ctrl->base_3a->lsc_info.sl2_info.i4Gain2;
        p_param->gain3 = ctrl->base_3a->lsc_info.sl2_info.i4Gain3;
        p_param->gain4 = ctrl->base_3a->lsc_info.sl2_info.i4Gain4;
        HAL_LLD2_IF(
            debug_flag,
            "slk_debug: param(%d %d %d %d %d %d %d %d %d %d %lu %lu)",
            p_param->center_x, p_param->center_y,
            p_param->radius_0, p_param->radius_1, p_param->radius_2,
            p_param->gain0, p_param->gain1, p_param->gain2, p_param->gain3,
            p_param->gain4, ctrl->base->rCropRzInfo.sTGout.width(),
            ctrl->base->rCropRzInfo.sTGout.height());
      }
    }
  }

  return ret;
}

template <class T>
int HwBlockSLK<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);
  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_SLK_R1
template class HwBlockSLK<cam_slk_r1>;
#endif
#if EN_SLK_R1W
template class HwBlockSLK<cam_slk_r1w>;
#endif
#if EN_SLK_T1
template class HwBlockSLK<img_slk_t1>;
#endif
#if EN_SLK_D1
template class HwBlockSLK<img_slk_d1>;
#endif
#if EN_SLK_P1
template class HwBlockSLK<img_slk_p1>;
#endif
#if EN_SLK_E1
template class HwBlockSLK<img_slk_e1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
