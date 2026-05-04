/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "IHal3A"

#include <common/include/3a_hal_log.h>

#include <map>
#include <memory>
#include <mutex>

#include "mtkcam-core/aaa/aaahal/source/Hal3A/Hal3AImp.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0/aaa_hal_policy/Ai3aPolicy.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/AeMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/AfAssistMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/AfMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/Ai3aMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/AwbMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/FlashMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/FlickerMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/LscMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/SensorMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/SttMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/ToneMgrAdapt.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

/******************************************************************************
 *
 ******************************************************************************/
#define MY_INST_T std::map<uint32_t, std::unique_ptr<mtk::hal3a::Hal3AImp>>
static MY_INST_T g_multiton;
static std::mutex g_multiton_lock = {};

mtk::hal3a::IHal3A* mtk::hal3a::IHal3A::GetInstance(const uint32_t idx) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);
  auto iter = g_multiton.find(idx);
  if (iter != g_multiton.end()) {
    return iter->second.get();
  } else {
    g_multiton[idx] = std::make_unique<mtk::hal3a::Hal3AImp>(idx);
    return g_multiton[idx].get();
  }
}

// Hal3AStaticInfo static info
struct SingletonInfo {
  std::once_flag flag;
  mtk::hal3a::mtk_hal3a_static_info info;
};
static std::mutex gLock;
static std::map<uint32_t, SingletonInfo> gStaticInfo = {};
int32_t mtk::hal3a::IHal3A::GetStaticInfo(const uint32_t sensor_idx,
                                          mtk_hal3a_static_info& info_out) {
  auto& idx = sensor_idx;
  {  // check key exist or not
    std::lock_guard<std::mutex> autoLock(gLock);
    auto iter = gStaticInfo.find(idx);
    if (iter == gStaticInfo.end()) {
      gStaticInfo[idx];
    }
  }
  call_once(gStaticInfo[idx].flag, [&] {
    mgr3a::mgr_static_info info = {};
    mtk::hal3a::Hal3AImp::GetMgrStaticInfo(idx, info);
    gStaticInfo[idx].info.ai3a_static_info.ai3a_enable =
        info.ai3a_static.ai3a_enable;
    gStaticInfo[idx].info.ai3a_static_info.ai3ao_format =
        info.ai3a_static.ai3ao_format;
    gStaticInfo[idx].info.ai3a_static_info.aiseg_width =
        info.ai3a_static.aiseg_width;
    gStaticInfo[idx].info.ai3a_static_info.aiseg_height =
        info.ai3a_static.aiseg_height;
    gStaticInfo[idx].info.ai3a_static_info.aiseg_stride_size =
        info.ai3a_static.aiseg_stride_size;
    gStaticInfo[idx].info.comm_static_info.ai3a_buf_depth +=
        info.ai3a_static.ai3ao_depth;
  });
  auto policy_t = info_out.policy;
  info_out = gStaticInfo[idx].info;
  info_out.policy = policy_t;
  Ai3aPolicy::ModifyStaticInfoByPolicy(info_out.policy,
      info_out.ai3a_static_info);

  const auto& ai3a = gStaticInfo[idx].info.ai3a_static_info;
  const auto& comm = gStaticInfo[idx].info.comm_static_info;
  HAL_LLI0("idx(%d) PLCY(HSF(%d)), AI3A(E/F/W/H/S/D(%d/%d/%d/%d/%d/%d))", idx,
           info_out.policy.is_hsf, ai3a.ai3a_enable, ai3a.ai3ao_format,
           ai3a.aiseg_width, ai3a.aiseg_height, ai3a.aiseg_stride_size,
           comm.ai3a_buf_depth);
  return 0;
}

int32_t mtk::hal3a::Hal3AImp::GetMgrStaticInfo(const uint32_t idx,
                                               mgr3a::mgr_static_info& info) {
  AeMgrAdapt::GetStaticInfo(idx, info.ae_static);
  AwbMgrAdapt::GetStaticInfo(idx, info.awb_static);
  AfMgrAdapt::GetStaticInfo(idx, info.af_static);
  AfAssistMgrAdapt::GetStaticInfo(idx, info.af_assist_static);
  Ai3aMgrAdapt::GetStaticInfo(idx, info.ai3a_static);
  FlashMgrAdapt::GetStaticInfo(idx, info.flash_static);
  FlickerMgrAdapt::GetStaticInfo(idx, info.flicker_static);
  LscMgrAdapt::GetStaticInfo(idx, info.lsc_static);
  ToneMgrAdapt::GetStaticInfo(idx, info.tone_static);

  return 0;
}
