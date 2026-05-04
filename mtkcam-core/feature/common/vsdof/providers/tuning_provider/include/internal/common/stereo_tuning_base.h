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
#ifndef FEATURE_COMMON_VSDOF_PROVIDERS_TUNING_PROVIDER_INCLUDE_INTERNAL_COMMON_STEREO_TUNING_BASE_H_
#define FEATURE_COMMON_VSDOF_PROVIDERS_TUNING_PROVIDER_INCLUDE_INTERNAL_COMMON_STEREO_TUNING_BASE_H_

#include <map>

#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_keys.h"
#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_common.h"
#include "mtkcam-core/feature/vsdof/utils/ProfileUtil.h"
#include "mtkcam-interfaces/feature/stereo/hal/FastLogger.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONData.h"

using StereoHAL::TUNING_PAIR_LIST_T;
using StereoHAL::TuningQuery_T;

#define PROPERTY_ENABLE_TUNING "vendor.STEREO.tuning"
#define PROPERTY_EXPORT_TUNING \
  "vendor.STEREO.tuning.export"  // Generate camera_custom_stereo_tuning.h

#define VALUE_KEY_PARAMETERS "Parameters"
#define VALUE_KEY_VALUES "Values"

typedef MtkcamJSONData _JSON_TYPE;

class StereoTuningBase {
 public:
  StereoTuningBase() {}

  virtual ~StereoTuningBase() {}

  // Return the key of tuning in JSON, such as "HW_DPE", "SW_GF", etc
  virtual const char* getTuningKey() = 0;

  // Assign values to input object
  virtual bool retrieveTuningParams(TuningQuery_T& query) = 0;

  // print tuning params
  virtual void log(FastLogger& logger __unused, bool inJSON __unused = false) {}

 protected:
  virtual void _initDefaultValues() = 0;
  virtual void _loadValuesFromDocument(const _JSON_TYPE& jsonObj) = 0;

  void _init(const _JSON_TYPE& tuningJson) {
    auto key = getTuningKey();
    if (key && tuningJson.hasMember(key)) {
      _loadValuesFromDocument(*tuningJson.at(key));
    } else {
      _initDefaultValues();
    }
  }

  // Return 0 if the key is not found
  inline int _getInt(const _JSON_TYPE& tuningJson, const char* key) {
    int value = 0;
    if (!_getValue(tuningJson, key, value)) {
      if (LOG_ENABLED) {
        CAM_ULOGD_TAG(
            NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, "StereoTuningBase",
            "%s::%s not found in tuning, set to 0", getTuningKey(), key);
      }
    }

    return value;
  }

  // Not to change value if not found and return false is the key is not found
  template <typename T>
  inline bool _getValue(const _JSON_TYPE& tuningJson,
                        const char* key,
                        T& value) {
    if (key) {
      auto v = tuningJson.at(key);
      if (v) {
        value = v->get<T>();
        return true;
      }
    }

    return false;
  }

  // Not to change value if not found and return false is the key is not found
  inline bool _getValue(const _JSON_TYPE& tuningJson,
                        const char* key,
                        int& value) {
    return _getValue<int>(tuningJson, key, value);
  }

  // Not to change value if not found and return false is the key is not found
  inline bool _getValue(const _JSON_TYPE& tuningJson,
                        const char* key,
                        bool& value) {
    return _getValue<bool>(tuningJson, key, value);
  }

  // Not to change value if not found and return false is the key is not found
  inline bool _getValue(const _JSON_TYPE& tuningJson,
                        const char* key,
                        unsigned int& value) {
    return _getValue<unsigned int>(tuningJson, key, value);
  }

  // Not to change value if not found and return false is the key is not found
  inline bool _getValue(const _JSON_TYPE& tuningJson,
                        const char* key,
                        float& value) {
    return _getValue<float>(tuningJson, key, value);
  }

  inline bool _isArray(const _JSON_TYPE& tuningJson, const char* key) {
    if (key != nullptr &&
        tuningJson.hasMember(key) && tuningJson[key].isArray()) {
      return true;
    }

    return false;
  }

  inline bool _checkArrayAndSize(const _JSON_TYPE& tuningJson,
                                 const char* key,
                                 const size_t size) {
    if (_isArray(tuningJson, key) && tuningJson[key].size() == size) {
      return true;
    }

    return false;
  }

 protected:
  _JSON_TYPE _tuningInJson;
  const bool LOG_ENABLED = StereoHAL::GETPROP(PERPERTY_TUNING_PROVIDER_LOG, 0);

  // Align order of StereoHAL::ENUM_STEREO_SCENARIO
  const char* SCENARIO_NAMES[StereoHAL::TOTAL_STEREO_SCENARIO] = {
      "Unknown", "Preview", "Record", "Capture"};
};

#endif  // FEATURE_COMMON_VSDOF_PROVIDERS_TUNING_PROVIDER_INCLUDE_INTERNAL_COMMON_STEREO_TUNING_BASE_H_
