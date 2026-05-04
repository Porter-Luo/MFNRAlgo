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
/* MediaTek Inc. (C) 2019. All rights reserved.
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
#define LOG_TAG "N3D_HAL_IMP"

#include "internal/n3d_hal_imp.h"

#include <memory>
#include <vector>

#include "mtkcam-core/feature/vsdof/utils/ProfileUtil.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "internal/stereo_nvram_provider_imp.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __FUNCTION__, __FILE__, __LINE__, ##arg)

namespace StereoHAL {

inline float toValidKey(const float inValid) {
  return StereoSettingProvider::getBasePreviewCropRatio(inValid);
}

std::mutex __instLock;
std::weak_ptr<N3D_HAL> __wpInstance;

std::shared_ptr<N3D_HAL> N3D_HAL::createInstance(
    const N3D_HAL_INIT_PARAM& initParam) {
  std::lock_guard<std::mutex> lock(__instLock);
  std::shared_ptr<N3D_HAL> ptr;
  {
    ptr = __wpInstance.lock();
    if (!ptr) {
      ptr.reset(new N3D_HAL_IMP());
      __wpInstance = ptr;
    }
    ptr->init(initParam);
  }
  return ptr;
}

std::shared_ptr<N3D_HAL> N3D_HAL::createInstance() {
  std::lock_guard<std::mutex> lock(__instLock);
  std::shared_ptr<N3D_HAL> ptr;
  {
    ptr = __wpInstance.lock();
    if (!ptr) {
      ptr.reset(new N3D_HAL_IMP());
      __wpInstance = ptr;
    }
  }
  return ptr;
}

N3D_HAL_IMP::N3D_HAL_IMP()
    : __fastLogger(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG, LOG_PERPERTY),
      __LOG_ENABLED(StereoSettingProvider::isLogEnabled(LOG_PERPERTY)),
      __DUMP_DUAL_NDD(StereoSettingProvider::isDualFeatureNDDEnabled()),
      __p3aInfoProxy(IStereo3AInfoProvider::getInstance()),
      __pNvRamMgr(IStereoNvRamProvider::getInstance()) {
  __fastLogger.setSingleLineMode(false);

  MY_LOGI("this:%p, ctor", this);
}

N3D_HAL_IMP::~N3D_HAL_IMP() {
  __kernelMap.clear();
  __initCBMap.clear();

  MY_LOGI("this:%p, dtor", this);
}

void N3D_HAL_IMP::init(const N3D_HAL_INIT_PARAM& initParam) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "Init N3D Hal");
  // decide active groups
  std::vector<float> activeKeys;
  if (initParam.eGroup == ENUM_N3D_GROUP::E_MULTIPLE) {
    activeKeys = StereoSettingProvider::getStereoGroupKeys();
  } else {
    activeKeys.emplace_back(StereoSettingProvider::getPreviewCropRatio());
  }

  // construct kernel
  for (const auto& key : activeKeys) {
    __kernelMap.emplace(key, std::make_unique<N3D_HAL_KERNEL>(
                              key, __p3aInfoProxy.get(), __pNvRamMgr.get()));
    __initCBMap.emplace(
      key, std::async(std::launch::deferred, [=]() {
             N3D_HAL_INIT_PARAM holder = initParam;
             KEY_T _key = key;
             __kernelMap[_key]->init(N3D_HAL_KERNEL_INIT_PARAM(holder));
             return true;
           }));
  }

  if (initParam.eInitType != ENUM_N3D_INIT_TYPE::E_LAZY_INIT) {
    for (auto& cb : __initCBMap) {
      if (cb.second.valid()) {
        cb.second.get();
      }
    }
  }

  MY_LOGI("%s", toN3dInitParamStr(initParam).c_str());
  return;
}

bool N3D_HAL_IMP::getWarpMapMain2(const N3D_HAL_IN_PARAM_WARPING& in,
                                  N3D_HAL_OUT_PARAM_WARPING& out) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "getWarpMapMain2");
  const auto key = toValidKey(in.previewCropRatio);
  __doLazyInit(key);
  auto search = __kernelMap.find(key);
  if (search == __kernelMap.end()) {
    MY_LOGW("ratio:%.2f key:%.2f do not exist, kernelMapSize:%zu",
             in.previewCropRatio, key, __kernelMap.size());
    return true;
  }
  return search->second->runWarpMapMain2(in, out);
}

bool N3D_HAL_IMP::runN3DLearning(const N3D_HAL_IN_PARAM_LEARNING& in) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "runN3DLearning");
  const auto key = toValidKey(in.previewCropRatio);
  __doLazyInit(key);
  auto search = __kernelMap.find(key);
  if (search == __kernelMap.end()) {
    MY_LOGW("ratio:%.2f key:%.2f do not exist, kernelMapSize:%zu",
             in.previewCropRatio, key, __kernelMap.size());
    return true;
  }
  return search->second->runLearning(in);
}

void N3D_HAL_IMP::setConvergence(const N3D_HAL_IN_PARAM_CONVERGENCE& in) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "setConvergence");
  const auto key = toValidKey(in.previewCropRatio);
  __doLazyInit(key);
  auto search = __kernelMap.find(key);
  if (search == __kernelMap.end()) {
    MY_LOGW("ratio:%.2f key:%.2f do not exist, kernelMapSize:%zu",
             in.previewCropRatio, key, __kernelMap.size());
    return;
  }
  return search->second->setConvergence(in);
}

bool N3D_HAL_IMP::isInfLearningDone(const N3D_HAL_IN_PARAM_COMMON& in) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "isInfLearningDone");
  const auto key = toValidKey(in.previewCropRatio);
  __doLazyInit(key);
  auto search = __kernelMap.find(key);
  if (search == __kernelMap.end()) {
    MY_LOGW("ratio:%.2f key:%.2f do not exist, kernelMapSize:%zu",
             in.previewCropRatio, key, __kernelMap.size());
    return true;
  }
  return search->second->isInfLearningDone();
}

void N3D_HAL_IMP::__doLazyInit(const KEY_T key) {
  auto search = __initCBMap.find(key);
  if (search != __initCBMap.end() && search->second.valid()) {
    search->second.get();
  }
  return;
}

}  // namespace StereoHAL
