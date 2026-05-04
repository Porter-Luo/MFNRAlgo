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
#define LOG_TAG "StereoTuningProvider_SW_PS"

#include "internal/sw_ps_tuning.h"

#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __FUNCTION__, __FILE__, __LINE__, ##arg)

SW_PSTuning::SW_PSTuning(const _JSON_TYPE& tuningJson) {
  __psMap[StereoHAL::eSTEREO_SCENARIO_PREVIEW] = SW_PS_TUNING_T();
  __psMap[StereoHAL::eSTEREO_SCENARIO_RECORD] = SW_PS_TUNING_T();

  _init(tuningJson);
}

SW_PSTuning::~SW_PSTuning() {}

bool SW_PSTuning::retrieveTuningParams(TuningQuery_T& query) {
  bool ret = true;
  StereoHAL::TUNING_PAIR_LIST_T* params = nullptr;
  const auto& key = query.intParams[QUERY_KEY_SCENARIO];
  const auto& search = __psMap.find(key);
  if (search != __psMap.end()) {
    StereoHAL::TUNING_PAIR_LIST_T* params =
      reinterpret_cast<StereoHAL::TUNING_PAIR_LIST_T*>(
          query.results[QUERY_KEY_TUNING_PARAMS]);
    if (params) {
      *params = search->second.params;
    }
  } else {
    MY_LOGD("Unknown scenario: %d", key);
    ret = false;
  }
  return ret;
}

void SW_PSTuning::_initDefaultValues() {}

void SW_PSTuning::log(FastLogger& logger, bool inJSON) {
  if (inJSON) {
    return StereoTuningBase::log(logger, inJSON);
  }

  logger.FastLogD("%s", "======== PS Parameters ========");
  for (auto it = __psMap.begin(); it != __psMap.end(); ++it) {
    const uint32_t scenario = it->first;
    const auto& psTuning = it->second;
    logger.FastLogD("Scenario:    %s", SCENARIO_NAMES[scenario]);
    for (const auto& param : psTuning.params) {
      logger.FastLogD("\"%s\": %d", param.first.c_str(), param.second);
    }
    logger.FastLogD("%s", "-------------------------------");
  }
  logger.print();
}

void SW_PSTuning::_loadValuesFromDocument(
    const _JSON_TYPE& psValues) {
  const char* TUNING_PREFIX = "ps.";
  const size_t TUNING_PREFIX_SIZE = strlen(TUNING_PREFIX);

  for (const auto& psValue : psValues) {
    int scenario = 1;
    for (size_t s = 1; s < StereoHAL::TOTAL_STEREO_SCENARIO; s++) {
      if (psValue[VALUE_KEY_PARAMETERS][QUERY_KEY_SCENARIO] ==
          SCENARIO_NAMES[s]) {
        scenario = s;
        break;
      }
    }

    SW_PS_TUNING_T& tuning = __psMap[scenario];
    const _JSON_TYPE& tuningValues = psValue[VALUE_KEY_VALUES];

    // Extract tuning params
    tuning.params.clear();
    for (auto it = tuningValues.begin(); it != tuningValues.end(); ++it) {
      if (it->key().length() > TUNING_PREFIX_SIZE &&
          !strncmp(it->key().c_str(), TUNING_PREFIX, TUNING_PREFIX_SIZE)) {
        tuning.params.push_back({it->key(), it->get<int>()});
      }
    }
  }
}
