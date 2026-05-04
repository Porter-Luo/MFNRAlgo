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

// For Metadata
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>

// Scenario Recorder
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>

// metadata helper
#include <public/aaa_hal_common.h>

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

// v4l2 header
#define LOG_TAG "HalIspPluginBase"
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <HalIspPluginBase.h>
#include <IPluginNotifier.h>
#include <camera_custom_isp_nvram.h>

// std c++
#include <algorithm>  // std max
#include <memory>     // std make_unique
#include <mutex>      // std mutex
#include <string>     // std string
#include <tuple>      // std tuple
#include <unordered_set>
#include <utility>  // std pair
#include <vector>   // std vector

mtk::ispcf::HalIspPluginBase::HalIspPluginBase(
    MINT32 const i4SensorIdx,
    std::unordered_set<Tup, tuple_hash>* select_method,
    std::string plugin_name)
    : m_sensor_idx(i4SensorIdx)
    , m_select_method(select_method)
    , m_plugin_name(plugin_name) {
  m_recorder_enable = mtk::isphal::FORCE_GET_PROP(
      "vendor.debug.camera.scenarioRecorder.enable", 0);
}

mtk::ispcf::HalIspPluginFactoryBase::HalIspPluginFactoryBase() {
  IPluginNotifier::registerPluginFactory(this);
}

#define PLUGIN_SCENARIO_RECORDER_LOG(p_hal_meta)                               \
  if ((it == m_select_method->end()) && m_recorder_enable) {                   \
    int32_t frame_num = 0;                                                     \
    NSCam::TuningUtils::scenariorecorder::DecisionInput decision_param = {};   \
                                                                               \
    int resultHalMeta =                                                        \
      p_hal_meta->burstRead([&](                                               \
          const NSCam::IMetadata::BurstEntry& entry) {                         \
        int err = 0;                                                           \
        err |= entry.readEntry<int32_t>(MTK_PIPELINE_FRAME_NUMBER, frame_num); \
        return err;                                                            \
      });                                                                      \
    decision_param.magicNum = frame_num;                                       \
    decision_param.staticInfo.sensorId = m_sensor_idx;                         \
    decision_param.staticInfo.moduleId =                                       \
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;                                \
    decision_param.decisionType =                                              \
        NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;                \
                                                                               \
    char buffer[2048] = {};                                                    \
    size_t len = 0;                                                            \
    len = snprintf(buffer, sizeof(buffer), "[SenIdx:%d][%s] Enter %s.",        \
                   m_sensor_idx, __FUNCTION__, m_plugin_name.c_str());         \
    NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()     \
        ->submitDecisionRecord(p_hal_meta, decision_param, buffer);            \
  }                                                                            \

bool
mtk::ispcf::HalIspPluginBase::
isMatchPluginCamSys(
  const std::tuple<int, int>& method,
  const mtk_hal3a_metaset& control_from_camsys) {
  auto it = m_select_method->find(method);
  auto p_halmeta = &control_from_camsys.halMeta;
  PLUGIN_SCENARIO_RECORDER_LOG(p_halmeta);
  return (it == m_select_method->end()) ? 0 : 1;
}

bool
mtk::ispcf::HalIspPluginBase::
isMatchPluginCamSysReproc(
  const std::tuple<int, int>& method,
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control) {
  auto it = m_select_method->find(method);
  PLUGIN_SCENARIO_RECORDER_LOG(control_from_camsys.halMeta);
  return (it == m_select_method->end()) ? 0 : 1;
}

bool
mtk::ispcf::HalIspPluginBase::
isMatchPluginImgSys(
  const std::tuple<int, int>& method,
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control) {
  auto it = m_select_method->find(method);
  PLUGIN_SCENARIO_RECORDER_LOG(control_from_camsys.halMeta);
  return (it == m_select_method->end()) ? 0 : 1;
}

