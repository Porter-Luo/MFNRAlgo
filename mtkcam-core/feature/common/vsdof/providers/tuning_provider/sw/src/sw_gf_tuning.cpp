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
#define LOG_TAG "StereoTuningProvider_SWGF"

#include "internal/sw_gf_tuning.h"

#include <algorithm>
#include <map>
#include <string>
#include <vector>

#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#if defined(__func__)
#undef __func__
#endif
#define __func__ __FUNCTION__

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)

#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }
#define MY_LOGI_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGI(arg);                \
  }
#define MY_LOGW_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGW(arg);                \
  }
#define MY_LOGE_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGE(arg);                \
  }

SW_GFTuning::SW_GFTuning(const _JSON_TYPE& tuningJson) {
  __gfMap[StereoHAL::eSTEREO_SCENARIO_PREVIEW] = SW_GF_TUNING_T();
  __gfMap[StereoHAL::eSTEREO_SCENARIO_RECORD] = SW_GF_TUNING_T();

  _init(tuningJson);
}

SW_GFTuning::~SW_GFTuning() {}

bool SW_GFTuning::retrieveTuningParams(StereoHAL::TuningQuery_T& query) {
  int* coreNumber = NULL;
  if (query.results.find(QUERY_KEY_CORE_NUMBER) != query.results.end()) {
    coreNumber = reinterpret_cast<int*>(query.results[QUERY_KEY_CORE_NUMBER]);
  }

  GF_TUNING_T* clearTable = NULL;
  if (query.results.find(QUERY_KEY_CLEAR_RANGE_TABLE) != query.results.end()) {
    clearTable = reinterpret_cast<GF_TUNING_T*>(
        query.results[QUERY_KEY_CLEAR_RANGE_TABLE]);
  }

  GF_TUNING_T* dispCtrlPoints = NULL;
  if (query.results.find(QUERY_KEY_DISPCTRLPOINTS) != query.results.end()) {
    dispCtrlPoints =
        reinterpret_cast<GF_TUNING_T*>(query.results[QUERY_KEY_DISPCTRLPOINTS]);
  }

  GF_TUNING_T* blurGainTable = NULL;
  if (query.results.find(QUERY_KEY_BLURGAINTABLE) != query.results.end()) {
    blurGainTable =
        reinterpret_cast<GF_TUNING_T*>(query.results[QUERY_KEY_BLURGAINTABLE]);
  }

  StereoHAL::TUNING_PAIR_LIST_T* params = NULL;
  if (query.results.find(QUERY_KEY_TUNING_PARAMS) != query.results.end()) {
    params = reinterpret_cast<StereoHAL::TUNING_PAIR_LIST_T*>(
        query.results[QUERY_KEY_TUNING_PARAMS]);
  }

  MUINT32* dofValue = NULL;
  MUINT32 dofLevel = 0;
  if (query.intParams.find(QUERY_KEY_DOF_LEVEL) != query.intParams.end() &&
      query.results.find(QUERY_KEY_DOF_VALUE) != query.results.end()) {
    dofLevel = query.intParams[QUERY_KEY_DOF_LEVEL];
    dofValue = reinterpret_cast<MUINT32*>(query.results[QUERY_KEY_DOF_VALUE]);
  }

  bool result = true;
  int scenario = query.intParams[QUERY_KEY_SCENARIO];
  auto iter = __gfMap.find(scenario);
  if (iter == __gfMap.end() && scenario == StereoHAL::eSTEREO_SCENARIO_RECORD) {
    iter = __gfMap.find(StereoHAL::eSTEREO_SCENARIO_PREVIEW);
    MY_LOGD_IF(iter != __gfMap.end(),
               "Record is not configured in tuning, use preview instead");
  }

  if (iter != __gfMap.end()) {
    SW_GF_TUNING_T& tuning = iter->second;
    if (coreNumber) {
      *coreNumber = tuning.coreNumber;
    }

    if (clearTable) {
      *clearTable = tuning.clearTable;
    }

    if (dispCtrlPoints) {
      *dispCtrlPoints = tuning.dispCtrlPoints;
    }

    if (blurGainTable) {
      *blurGainTable = tuning.blurGainTable;
    }

    if (params) {
      *params = tuning.params;
    }

    if (dofValue) {
      *dofValue = __getDofValue(dofLevel, tuning.dofTable);
    }
  } else {
    MY_LOGE("Unknown scenario: %d", scenario);
    result = false;
  }

  return result;
}

MUINT32
SW_GFTuning::__getDofValue(MUINT32 dofLevel,
                           const std::vector<MUINT32>& table) {
  if (0 == table.size()) {
    return dofLevel * 2;
  }

  if (dofLevel >= table.size()) {
    return table.back();
  }

  return table[dofLevel];
}

void SW_GFTuning::_initDefaultValues() {
  for (int i = 1; i < StereoHAL::TOTAL_STEREO_SCENARIO; i++) {
    SW_GF_TUNING_T& gfTuning = __gfMap[i];
    gfTuning.coreNumber = 1;
    gfTuning.clearTable = __DEFAULT_CLEAR_TABLE;
    gfTuning.dispCtrlPoints = __DEFAULT_DISP_CTRL_POINTS;
    gfTuning.blurGainTable = __DEFAULT_BLUR_GAIN_TABLE;
    gfTuning.params = {
        {"gf.logLevel", 0},
        {"gf.debugLevel", 0},
        {"gf.DPP_output_resize", 1},
        {"gf.mode_dl", 1},
        {"gf.sigma", 3},
        {"gf.sigmat", 50},
        {"gf.tempbase", 800},
        {"gf.alpha", 100},
        {"gf.wessiter", 1},
        {"gf.dofptl", 6},
        {"gf.dofpth", 8},
        {"gf.max_blur_level", 8},
        {"gf.bk_single_side", 0},
        {"gf.bk_ifocus", 0},
        {"gf.bk_ifocus_touch", 0},
        {"gf.bk_ifocus_ratio", 0},
        {"gf.be_lbound_ratio", 0},
        {"gf.be_tbound_ratio", 0},
        {"gf.be_rbound_ratio", 0},
        {"gf.be_bbound_ratio", 0},
        {"gf.be_hist_ratio", 25},
        {"gf.be_depth_limit", 128},
        {"gf.be_occ_dia_radius", -1},
        {"gf.be_weight_spatial", 1},
        {"gf.be_weight_color", 1},
        {"gf.calibrate_en", 0},
        {"gf.offset_en", 0},
        {"gf.focus_abs_depth_max", 128},
        {"gf.blur_mapping_mode", 1},
        {"gf.disp_offset", 9},
        {"gf.true_min_dac", 407},
        {"gf.dac_scale", 998},
        {"gf.clr_curve_type", 1},
        {"gf.depth_domain_clr", 300},
        {"gf.min_clr", 3},
        {"gf.gain_curve_type", 1},
        {"gf.max_blur_gain", 32},
        {"gf.min_depth_to_gain", 200},
        {"gf.gain_bezier_x", 100},
        {"gf.gain_bezier_y", 100},
    };
  }
}

void SW_GFTuning::log(FastLogger& logger, bool inJSON) {
  if (inJSON) {
    return StereoTuningBase::log(logger, inJSON);
  }

  logger.FastLogD("%s", "======== GF Parameters ========");
  for (GF_MAP_T::iterator it = __gfMap.begin(); it != __gfMap.end(); ++it) {
    MUINT32 scenario = it->first;
    SW_GF_TUNING_T& gfTuning = it->second;

    logger.FastLogD("Scenario: %s", SCENARIO_NAMES[scenario])
        .FastLogD("CoreNumber: %d", gfTuning.coreNumber);

    std::ostringstream oss;
    for (size_t i = 0; i < gfTuning.clearTable.size(); ++i) {
      oss << gfTuning.clearTable[i] << " ";
    }
    logger.FastLogD("Clear Table(%zu): %s", gfTuning.clearTable.size(),
                    oss.str().c_str());

    oss.clear();
    oss.str("");
    for (size_t i = 0; i < gfTuning.dispCtrlPoints.size(); ++i) {
      oss << gfTuning.dispCtrlPoints[i] << " ";
    }
    logger.FastLogD("DispCtrlPoints(%zu): %s", gfTuning.dispCtrlPoints.size(),
                    oss.str().c_str());

    oss.clear();
    oss.str("");
    for (size_t i = 0; i < gfTuning.blurGainTable.size(); ++i) {
      oss << gfTuning.blurGainTable[i] << " ";
    }
    logger.FastLogD("BlurGainTable(%zu): %s", gfTuning.blurGainTable.size(),
                    oss.str().c_str());

    if (gfTuning.dofTable.size() > 0) {
      oss.clear();
      oss.str("");
      for (size_t i = 0; i < gfTuning.dofTable.size(); ++i) {
        oss << gfTuning.dofTable[i] << " ";
      }
      logger.FastLogD("DoF Mapping(%zu): %s", gfTuning.dofTable.size(),
                      oss.str().c_str());
    }

    for (auto& param : gfTuning.params) {
      logger.FastLogD("\"%s\": %d", param.first.c_str(), param.second);
    }

    logger.FastLogD("%s", "-------------------------------");
  }

  logger.print();
}

void SW_GFTuning::_loadValuesFromDocument(const _JSON_TYPE& gfValues) {
  const char* TUNING_PREFIX = "gf.";
  const size_t TUNING_PREFIX_SIZE = strlen(TUNING_PREFIX);

  for (auto& gfValue : gfValues) {
    std::string SCENARIO_NAME =
        gfValue[VALUE_KEY_PARAMETERS][QUERY_KEY_SCENARIO];
    int scenario = 1;
    for (MUINT32 s = 1; s < StereoHAL::TOTAL_STEREO_SCENARIO; s++) {
      if (gfValue[VALUE_KEY_PARAMETERS][QUERY_KEY_SCENARIO] ==
          SCENARIO_NAMES[s]) {
        scenario = s;
        break;
      }
    }

    if (__gfMap.find(scenario) == __gfMap.end()) {
      MY_LOGE("Unkown scenario %s", SCENARIO_NAME.c_str());
      continue;
    }

    SW_GF_TUNING_T& tuning = __gfMap[scenario];
    const _JSON_TYPE& tuningValues = gfValue[VALUE_KEY_VALUES];
    tuning.coreNumber = tuningValues[QUERY_KEY_GF_CORE_NUMBER];
    if (tuning.coreNumber < 1) {
      tuning.coreNumber = 1;
    }

    // Extract tuning params
    bool hasClearTableArray = false;
    bool hasDofTableArray = false;
    bool hasDispCtrlPointsArray = false;
    bool hasBlurGainTableArray = false;
    tuning.clearTable.clear();
    tuning.dofTable.clear();
    tuning.dispCtrlPoints.clear();
    tuning.blurGainTable.clear();

    int v = 0;
    if (_isArray(tuningValues, QUERY_KEY_CLEAR_TABLE_PREFIX)) {
      hasClearTableArray = true;
      tuning.clearTable =
          tuningValues[QUERY_KEY_CLEAR_TABLE_PREFIX];
    } else {
      int clearTableIndex = 0;
      std::string clearTableKey =
          QUERY_KEY_CLEAR_TABLE_PREFIX + std::to_string(clearTableIndex);
      while (MtkcamJSONData::HasMember(tuningValues, clearTableKey)) {
        v = tuningValues[clearTableKey];
        if (v > 0) {
          tuning.clearTable.push_back(v);
        } else {
          MY_LOGW("Ignore invalid clear range(%d) for index %d", v,
                  clearTableIndex);
        }

        clearTableIndex++;
        clearTableKey =
            QUERY_KEY_CLEAR_TABLE_PREFIX + std::to_string(clearTableIndex);
      }
    }

    if (_isArray(tuningValues, QUERY_KEY_DOF_TABLE_PREFIX)) {
      hasDofTableArray = true;
      tuning.dofTable = tuningValues[QUERY_KEY_DOF_TABLE_PREFIX];
    } else {
      int dofTableIndex = 0;
      std::string doFTableKey =
          QUERY_KEY_DOF_TABLE_PREFIX + std::to_string(dofTableIndex);
      while (MtkcamJSONData::HasMember(tuningValues, doFTableKey)) {
        v = tuningValues[doFTableKey];
        if (v >= 0) {
          tuning.dofTable.push_back(v);
        } else {
          MY_LOGW("Ignore invalid DOF Value(%d) for index %d", v,
                  dofTableIndex);
        }

        dofTableIndex++;
        doFTableKey =
            QUERY_KEY_DOF_TABLE_PREFIX + std::to_string(dofTableIndex);
      }
    }

    if (_isArray(tuningValues, QUERY_KEY_DISPCTRLPOINTS)) {
      hasDispCtrlPointsArray = true;
      tuning.dispCtrlPoints =
          tuningValues[QUERY_KEY_DISPCTRLPOINTS];
    } else {
      int dispCtrlPointsIndex = 0;
      std::string dispCtrlPointsKey =
          QUERY_KEY_DISPCTRLPOINTS + std::to_string(dispCtrlPointsIndex);
      while (MtkcamJSONData::HasMember(tuningValues, dispCtrlPointsKey)) {
        v = tuningValues[dispCtrlPointsKey];
        tuning.dispCtrlPoints.push_back(v);

        dispCtrlPointsIndex++;
        dispCtrlPointsKey =
            QUERY_KEY_DISPCTRLPOINTS + std::to_string(dispCtrlPointsIndex);
      }
    }

    if (_isArray(tuningValues, QUERY_KEY_BLURGAINTABLE)) {
      hasBlurGainTableArray = true;
      tuning.blurGainTable = tuningValues[QUERY_KEY_BLURGAINTABLE];
    } else {
      int blurGainTableIndex = 0;
      std::string blurGainTableKey =
          QUERY_KEY_BLURGAINTABLE + std::to_string(blurGainTableIndex);
      while (MtkcamJSONData::HasMember(tuningValues, blurGainTableKey)) {
        v = tuningValues[blurGainTableKey];
        tuning.blurGainTable.push_back(v);

        blurGainTableIndex++;
        blurGainTableKey =
            QUERY_KEY_BLURGAINTABLE + std::to_string(blurGainTableIndex);
      }
    }

    tuning.params.clear();
    for (auto it = tuningValues.begin(); it != tuningValues.end(); ++it) {
      // Extract "gf.xxxx" parameters
      auto key = it->key();
      if (key.length() > TUNING_PREFIX_SIZE &&
          !strncmp(key.c_str(), TUNING_PREFIX, TUNING_PREFIX_SIZE)) {
        auto value = it->get<int>();
        // if (key == "gf.max_blur_level" || key == "gf.max_blur_level_fg" ||
        //     key == "gf.max_blur_gain" || key == "gf.max_blur_gain_fg") {
        //   // aspect ratio
        //   NSCam::MSize pvSize = StereoSettingProvider::getPreviewSize();
        //   value = static_cast<int>(std::roundf(value * pvSize.h / 1080.0f));
        // }

        tuning.params.push_back({key, value});
      }
    }

    if (tuning.clearTable.size() == 0) {
      tuning.clearTable = __DEFAULT_CLEAR_TABLE;
    } else {
      std::sort(tuning.clearTable.begin(), tuning.clearTable.end());
    }

    auto last = std::unique(tuning.dofTable.begin(), tuning.dofTable.end());
    if (last != tuning.dofTable.end()) {
      MY_LOGW("%zu duplicated %s found, please check \"%s\"s in %s",
              tuning.dofTable.end() - last, QUERY_KEY_DOF_TABLE_PREFIX,
              QUERY_KEY_DOF_TABLE_PREFIX, getTuningKey());
      tuning.dofTable.erase(last, tuning.dofTable.end());
    }
    std::sort(tuning.dofTable.begin(), tuning.dofTable.end());
  }
}
