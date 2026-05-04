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
#ifndef FEATURE_COMMON_VSDOF_PROVIDERS_FEFM_SETTING_PROVIDER_INCLUDE_INTERNAL_STEREO_FEFM_SETTING_PROVIDER_IMP_H_
#define FEATURE_COMMON_VSDOF_PROVIDERS_FEFM_SETTING_PROVIDER_INCLUDE_INTERNAL_STEREO_FEFM_SETTING_PROVIDER_IMP_H_

#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>

#include "mtkcam-core/feature/vsdof/providers/fefm_setting_provider/stereo_fefm_setting_provider.h"
#include "internal/kernel/stereo_fefm_setting_provider_kernel.h"

namespace StereoHAL {

class StereoFeFmSettingProviderKernel;
class IStereo3AInfoProvider;

using SENSOR_ID_T = int32_t;
struct FeFmActivateParam {
  std::shared_ptr<IStereo3AInfoProvider> p3aInfoExt = nullptr;
  KEY_T basePreviewCropRatio = 1.0f;
  SENSOR_ID_T mainSensorId = -1;
  SENSOR_ID_T auxiSensorId = -1;

  std::string toStr() const {
    std::ostringstream oss;
    oss << "p3aInfoExt("           << p3aInfoExt.get()     << ") "
        << "basePreviewCropRatio(" << basePreviewCropRatio << ") "
        << "mainSensorId("         << mainSensorId         << ") "
        << "auxiSensorId("         << auxiSensorId         << ")";
    return oss.str();
  }
};

class StereoFeFmSettingProviderImp final : public IStereoFeFmSettingProvider {
 public:
  StereoFeFmSettingProviderImp();
  virtual ~StereoFeFmSettingProviderImp();

  void reset() override;
  bool isFeFmTrigger(const FeFmTriggerQueryParam& query) override;

 public:
  static StereoFeFmSettingProviderImp* _get();

  void _activate(const FeFmActivateParam& param);
  void _deactivate();

 private:
  const bool __LOG_ENABLED;
  const uint32_t __TOLERANCE = 10;  // prevent af false-alarm (unit: frame)
  const int32_t __REGULAR_TRIGGER_COUNT;  // e.g., 5 -> 1 0 0 0 0 1 0 ...

  struct __FEFM_SETTING_INTERNAL {
    std::unique_ptr<StereoFeFmSettingProviderKernel> pKernel = nullptr;
    SENSOR_ID_T sensorIndex[2] = {-1, -1};
    bool isAF[2] = {false, false};
  };
  std::unordered_map<KEY_T, __FEFM_SETTING_INTERNAL> __kernelMap;

  std::shared_ptr<IStereo3AInfoProvider> __p3aInfo = nullptr;
};

}  // namespace StereoHAL

#endif  // FEATURE_COMMON_VSDOF_PROVIDERS_FEFM_SETTING_PROVIDER_INCLUDE_INTERNAL_STEREO_FEFM_SETTING_PROVIDER_IMP_H_
