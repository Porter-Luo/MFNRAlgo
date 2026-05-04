/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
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

/*******************************************************************************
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
 ******************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "StereoFeFmSettingProvider"

#include "internal/stereo_fefm_setting_provider_imp.h"

#include <memory>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "internal/kernel/stereo_fefm_setting_provider_kernel.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __FUNCTION__, __FILE__, __LINE__, ##arg)
#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }

namespace StereoHAL {

IStereoFeFmSettingProvider* IStereoFeFmSettingProvider::getInstance() {
  return StereoFeFmSettingProviderImp::_get();
}

StereoFeFmSettingProviderImp::StereoFeFmSettingProviderImp()
    : __LOG_ENABLED(GETPROP("vendor.STEREO.log", 0)),
      __REGULAR_TRIGGER_COUNT(GETPROP("vendor.STEREO.fefm.rcount", -1)) {
  MY_LOGI("ctor, this:%p regular trigger count:%d",
          this, __REGULAR_TRIGGER_COUNT);
}

StereoFeFmSettingProviderImp::~StereoFeFmSettingProviderImp() {
  _deactivate();
  MY_LOGI("dtor, this:%p", this);
}

void StereoFeFmSettingProviderImp::reset() {
  _deactivate();
  return;
}

bool StereoFeFmSettingProviderImp::isFeFmTrigger(
    const FeFmTriggerQueryParam& query) {
  auto search = __kernelMap.find(query._basePreviewCropRatio);
  if (__p3aInfo == nullptr || search == __kernelMap.end()) {
    MY_LOGW("p3aInfo:%p Query:%s Please activate() beforce calling this API",
             static_cast<void*>(__p3aInfo.get()), query.toStr().c_str());
    return false;
  }

  const __FEFM_SETTING_INTERNAL& setting = search->second;

  auto const pAFInfoMain1 = __p3aInfo->getAFInfo({setting.sensorIndex[0],
                                                  query._mainFrameNo});
  auto const pAFInfoMain2 = __p3aInfo->getAFInfo({setting.sensorIndex[1],
                                                  query._auxiFrameNo});

  const bool isMainStable = (pAFInfoMain1) ? pAFInfoMain1->is_af_stable : true;
  const bool isAuxiStable = (pAFInfoMain2) ? pAFInfoMain2->is_af_stable : true;

  bool needTrigger = setting.pKernel->queryFeFmTrigger(query._mainFrameNo,
                                                       query._auxiFrameNo,
                                                       isMainStable,
                                                       isAuxiStable);

  if (__REGULAR_TRIGGER_COUNT > 0 &&
      (query._mainFrameNo % __REGULAR_TRIGGER_COUNT) == 0) {
    needTrigger = true;
  }

  // check if tolerance is met
  if (query._mainFrameNo < __TOLERANCE) {
    needTrigger = false;
  }

  MY_LOGD_IF(__LOG_ENABLED, "Query:%s, AF stable %d %d, need trigger %d",
             query.toStr().c_str(), isMainStable, isAuxiStable, needTrigger);

  return needTrigger;
}

StereoFeFmSettingProviderImp* StereoFeFmSettingProviderImp::_get() {
  static StereoFeFmSettingProviderImp fefm;
  return &fefm;
}

void StereoFeFmSettingProviderImp::_activate(const FeFmActivateParam& param) {
  const KEY_T key = param.basePreviewCropRatio;
  auto search = __kernelMap.find(key);
  if (search != __kernelMap.end()) {
    MY_LOGW("Invalid activate param:%s", param.toStr().c_str());
    return;
  }
  // copy life-cycle
  if (__p3aInfo == nullptr) {
    __p3aInfo = param.p3aInfoExt;
  }
  // construct private control setting
  __kernelMap.emplace(key, __FEFM_SETTING_INTERNAL());
  auto& setting = __kernelMap[key];
  setting.pKernel.reset(new StereoFeFmSettingProviderKernel());
  setting.sensorIndex[0] = param.mainSensorId;
  setting.sensorIndex[1] = param.auxiSensorId;
  // get new AF info and table
  for (size_t i = 0; i < 2; i++) {
    auto pStaticInfo = __p3aInfo->getAFStaticInfo(setting.sensorIndex[i]);
    if (pStaticInfo) {
      setting.isAF[i] = pStaticInfo->is_af;
    }
  }
  // init kernel
  setting.pKernel->init(setting.isAF[0], setting.isAF[1]);
  MY_LOGI("p3aInfo:%p pKernel:%p "
          "Main[SensorId(%d) IsAF(%d)] Auxi[SensorId(%d) IsAF(%d)]",
           static_cast<void*>(__p3aInfo.get()),
           static_cast<void*>(setting.pKernel.get()),
           setting.sensorIndex[0], setting.isAF[0],
           setting.sensorIndex[1], setting.isAF[1]);
}

void StereoFeFmSettingProviderImp::_deactivate() {
  __p3aInfo = nullptr;
  __kernelMap.clear();

  MY_LOGI("p3aInfo:%p kernelMapSize:%zu",
           static_cast<void*>(__p3aInfo.get()),
           __kernelMap.size());
}

}  // namespace StereoHAL
