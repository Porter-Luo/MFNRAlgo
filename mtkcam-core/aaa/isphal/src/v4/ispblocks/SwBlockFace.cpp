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
#define LOG_TAG "SwBlockFace"
#include <ispblocks/SwBlockFace.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

// Dynamic Algo Manager
#include <face_mgr/face_mgr.h>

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
SwBlockFace<T>::SwBlockFace(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {}

template <class T>
bool SwBlockFace<T>::isEnable(const mtk::isphal::v1_0::IspBlockControl* ctrl,
                              int /* sub_module_idx */) const {
  bool has_face = ctrl->base->fgFDEnable && (ctrl->base->rFdInfo.FaceNum > 0);
  bool had_done = ctrl->base_imgsys->rFdInfo_p2Domain.bISPRecalculation;
  return has_face && ctrl->base_imgsys->is_need_use_fd && !had_done;
}

template <class T>
int SwBlockFace<T>::getNvram(TuningBuffer* /* tuning_buf */,
                             v1::ITuningDataProvider* /* provider */,
                             v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());
  if (BaseClass::isEnable(ctrl)) {
    auto pFaceMgr =
        FaceMgr::getInstance(BaseClass::getSensorIdx(), BaseClass::getUserId());
    int ret = pFaceMgr->fwAlgoCalculate_FdByWarp(ctrl);
  }
  return 0;
}

template <class T>
int SwBlockFace<T>::getNvramMulti(
    std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
    mtk::isphal::v1::ITuningDataProvider* provider,
    std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
  bool debug_flag = BaseClass::getDebugFlag();
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "getNvramMulti");
  uint32_t batch_size = tuning_buf_list.size();
  for (uint32_t batch_index = 0; batch_index < batch_size; batch_index++) {
    getNvram(&tuning_buf_list[batch_index], provider, ctrl_list[batch_index]);
  }

  return 0;
}

// realize implementations
template class SwBlockFace<img_face>;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
