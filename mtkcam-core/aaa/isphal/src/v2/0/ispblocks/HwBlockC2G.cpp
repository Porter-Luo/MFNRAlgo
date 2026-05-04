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
#include <ispblocks/HwBlockC2G.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

#define LOG_TAG "HwBlockC2G"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockC2G<T>::HwBlockC2G(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_C2G);
}

template <class T>
int HwBlockC2G<T>::decision(TuningBuffer* tuning_buf,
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
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  const bool is_enable_profile =
    ctrl->function_control.test(F_TOP_DB_MODULE_C2G_T1);

  // decistion p1 C2G
  // if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
  // }

  // decistion p2 C2G
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // C2G T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bC2G_T1;

      if (is_enable_dbg || (!is_enable_profile))
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("C2G_T1", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
  }

  MTKISPHAL_LOGD_IF(debug_flag,
                    "[%s] is_enable_profile %d,"
                    "base_imgsys->srcimg_descriptor format %d",
                    __FUNCTION__, is_enable_profile,
                    ctrl->base_imgsys->srcimg_descriptor.format);

  return 0;
}

template <class T>
int HwBlockC2G<T>::getNvram(TuningBuffer* tuning_buf,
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
  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  int ret = -1;

  // get Nvram C2G
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    // fetch NVRAM data
    DBType db_data = {};
    auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                      sub_gid, ctrl);

    for (auto& _data_space : ctrl->in_color_space) {
      if (mcam::isBT601(_data_space) || mcam::isBT2020(_data_space)) {
         MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                           "supported color space for c2g in %x", _data_space);
      } else {
        MTKISPHAL_LOGE("unsupported color space for c2g in %x", _data_space);
        CAT_LOGD("[CAT][ISP_COLOR_SPACE] C2G_COLOR_SPACE_CHECK_FAIL:1");
        ctrl->ret_err.push_back(kISPErr_InValidColorSpace);
      }
    }

    MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
      "color space count (in) = (%d)",
      ctrl->in_color_space.size());

    // assign to the internal storage
    ret = storeToLocal(tuning_buf, &db_data, ctrl);
  }

  return ret;
}

template <class T>
int HwBlockC2G<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* nvram_data,
                                const v1_0::IspBlockControl* ctrl,
                                int sub_module_idx) {
  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  p_regs->C2G_CONV_0B.bits.C2G_Y_OFST = 0;
  p_regs->C2G_CONV_1B.bits.C2G_U_OFST = 0;
  p_regs->C2G_CONV_2B.bits.C2G_V_OFST = 0;
  p_regs->C2G_CONV_0A.bits.C2G_CNV_00 = ISP_STANDARD_C2G_CNV_00;
  p_regs->C2G_CONV_0A.bits.C2G_CNV_01 = ISP_STANDARD_C2G_CNV_01;
  p_regs->C2G_CONV_0B.bits.C2G_CNV_02 = ISP_STANDARD_C2G_CNV_02;
  p_regs->C2G_CONV_1A.bits.C2G_CNV_10 = ISP_STANDARD_C2G_CNV_10;
  p_regs->C2G_CONV_1A.bits.C2G_CNV_11 = ISP_STANDARD_C2G_CNV_11;
  p_regs->C2G_CONV_1B.bits.C2G_CNV_12 = ISP_STANDARD_C2G_CNV_12;
  p_regs->C2G_CONV_2A.bits.C2G_CNV_20 = ISP_STANDARD_C2G_CNV_20;
  p_regs->C2G_CONV_2A.bits.C2G_CNV_21 = ISP_STANDARD_C2G_CNV_21;
  p_regs->C2G_CONV_2B.bits.C2G_CNV_22 = ISP_STANDARD_C2G_CNV_22;

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6895)
  if (ctrl->base->hdr10_enable) {
    p_regs->C2G_CONV_0B.bits.C2G_Y_OFST = 0;
    p_regs->C2G_CONV_1B.bits.C2G_U_OFST = 0;
    p_regs->C2G_CONV_2B.bits.C2G_V_OFST = 0;
    p_regs->C2G_CONV_0A.bits.C2G_CNV_00 = ISP_HDR10P_C2G_CNV_00;
    p_regs->C2G_CONV_0A.bits.C2G_CNV_01 = ISP_HDR10P_C2G_CNV_01;
    p_regs->C2G_CONV_0B.bits.C2G_CNV_02 = ISP_HDR10P_C2G_CNV_02;
    p_regs->C2G_CONV_1A.bits.C2G_CNV_10 = ISP_HDR10P_C2G_CNV_10;
    p_regs->C2G_CONV_1A.bits.C2G_CNV_11 = ISP_HDR10P_C2G_CNV_11;
    p_regs->C2G_CONV_1B.bits.C2G_CNV_12 = ISP_HDR10P_C2G_CNV_12;
    p_regs->C2G_CONV_2A.bits.C2G_CNV_20 = ISP_HDR10P_C2G_CNV_20;
    p_regs->C2G_CONV_2A.bits.C2G_CNV_21 = ISP_HDR10P_C2G_CNV_21;
    p_regs->C2G_CONV_2B.bits.C2G_CNV_22 = ISP_HDR10P_C2G_CNV_22;
  }
#endif

  return 0;
}

template <class T>
int HwBlockC2G<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
template class HwBlockC2G<img_c2g_t1>;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
