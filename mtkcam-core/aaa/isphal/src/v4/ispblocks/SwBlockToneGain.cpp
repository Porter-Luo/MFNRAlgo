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
#define LOG_TAG "SwBlockToneGain"
#include <ispblocks/SwBlockToneGain.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

// Dynamic Algo Manager
#include <tnc_mgr/tnc_mgr.h>

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#include <isphalimp/utils/Log.h>

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>
#include <vector>

#define SET_DB_FROM_REG(reg, field) \
  sw_data->field = p_hw_struct->reg.bits.field;

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
SwBlockToneGain<T>::SwBlockToneGain(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {}

template <class T>
bool SwBlockToneGain<T>::isEnable(
    const mtk::isphal::v1_0::IspBlockControl* /* ctrl */,
    int /* sub_module_idx */) const {
  return false;
}

template <class T>
int SwBlockToneGain<T>::getNvram(TuningBuffer* /* tuning_buf */,
                                 v1::ITuningDataProvider* /* provider */,
                                 v1_0::IspBlockControl* /* ctrl */) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  return 0;
}

template <class T>
int SwBlockToneGain<T>::getNvramMulti(
    std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
    mtk::isphal::v1::ITuningDataProvider* provider,
    std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
  bool debug_flag = BaseClass::getDebugFlag();
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "getNvramMulti");
  uint32_t batch_size = tuning_buf_list.size();
  auto _provider = static_cast<TuningProviderType*>(provider);
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  bool need_update_tone_gain = false;
  for (uint32_t tnc_en_idx = 0; tnc_en_idx < batch_size; tnc_en_idx++) {
    // check if disable tone gain flow by debug adb cmd
    if (ctrl_list[tnc_en_idx]->debug_ctl_disable.bTone_Gain) {
      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
        "[Frame:%lu] Disable tone gain flow by debug adb.",
        ctrl_list[tnc_en_idx]->base->u8Id);
      return 0;
    }

    // check if need update tone gain db key
    auto pisp_hist = reinterpret_cast<ISP_HISTORY_T*>(
      ctrl_list[tnc_en_idx]->buf_isp_history.getVa());
    if (pisp_hist && pisp_hist->tnc_hist.isHistoryValid) {
      need_update_tone_gain = true;
      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
        "[Frame:%lu] Need to update tone gain db key.",
        ctrl_list[tnc_en_idx]->base->u8Id);
      break;
    }
  }

  // update tone gain db key of all stage in current batch
  for (uint32_t batch_index = 0; batch_index < batch_size; batch_index++) {
    if (need_update_tone_gain) {
      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
        "[Frame:%lu] Update tone gain db key of stage(%d/%s).",
        ctrl_list[batch_index]->base->u8Id,
        ctrl_list[batch_index]->base_imgsys->
          rMapping_Info_with_sys_info.mapping_info.eStage,
        Stage_str[ctrl_list[batch_index]->base_imgsys->
                  rMapping_Info_with_sys_info.mapping_info.eStage].c_str());
      auto pTncMgr = TncMgr::getInstance(BaseClass::getSensorIdx(),
                                         BaseClass::getUserId());
      tone_gain_output* tnc_gain_output = pTncMgr->getLatest_ToneGain();
      _provider->get_all_ISP_ToneGain_IDX(e_stage,
                                          *ctrl_list[batch_index],
                                          tnc_gain_output->u4ToneGain);
      // set for re-query idx since key change.
      ctrl_list[batch_index]->base_imgsys->batch_query_idx_done = false;
    }
  }

  return 0;
}

// realize implementations
#if EN_TONE_GAIN
template class SwBlockToneGain<img_tonegain>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
