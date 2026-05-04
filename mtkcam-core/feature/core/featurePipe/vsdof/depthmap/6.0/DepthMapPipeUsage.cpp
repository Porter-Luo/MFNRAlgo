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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#define LOG_TAG "DepthMapPipe/DepthMapPipeUsage"
#define MAX_INFLIGHT_REQUESTS 1

#include "6.0/DepthMapPipeUsage.h"

#include <list>
#include <memory>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

DepthMapPipeUsage::DepthMapPipeUsage(const IDepthMapPipe::UsageHint& hint)
    : m_usage_hint(hint),
      m_module_rot(StereoSettingProvider::getModuleRotation()),
      m_is_dpe_wmf_on(StereoSettingProvider::isDpeWMFEnabled()),
      m_is_dpe_p4_on(StereoSettingProvider::isDpeP4Enabled()),
      m_is_me_on(StereoSettingProvider::isVideoAIDepthMeEnabled()) {
  using NSCam::Utils::Properties::property_get_int32;

  m_need_odt = property_get_int32("vendor.dualfeature.odt.enable", 0);
  m_is_force_n3d_path = property_get_int32(
          "vendor.debug.DepthPipe.forcen3d.enable", 0);
  m_is_force_fefm_path = property_get_int32(
          "vendor.debug.DepthPipe.forcefefm.enable", 0);
  m_is_force_ps_debug = property_get_int32(
          "vendor.debug.DepthPipe.forceps.debug", 0);
  m_is_force_wpe_tile_enable = property_get_int32(
          "vendor.debug.DepthPipe.forcwpetile.debug", 1);
  m_ois_waiting_time_ms = property_get_int32(
          "vendor.debug.DepthPipe.oisWaitingTime", 0);
  m_ois_retry_count = property_get_int32(
          "vendor.debug.DepthPipe.oisRetryCount", 0);
}

CameraInfoMapT DepthMapPipeUsage::getCameraInfos() const {
  return m_usage_hint.m_camera_info_map;
}

std::vector<uint32_t> DepthMapPipeUsage::getAllSensorIDs() const {
  std::vector<uint32_t> sensorIds;
  for (const auto& item : m_usage_hint.m_sensor_id_map) {
    if (sensorIds.empty()) {
      sensorIds = item.second;
      continue;
    }
    for (size_t i = 0; i < item.second.size(); ++i) {
      auto search = std::find(begin(sensorIds), end(sensorIds), item.second[i]);
      if (search == end(sensorIds)) {
        sensorIds.emplace_back(item.second[i]);
      }
    }
  }
  return sensorIds;
}

uint32_t DepthMapPipeUsage::getFeatureMode() const {
  return m_usage_hint.m_feature_mode;
}

uint32_t DepthMapPipeUsage::getFlowType() const {
  return m_usage_hint.m_flow_type;
}

uint32_t DepthMapPipeUsage::getDebugInk() const {
  return m_usage_hint.m_debug_ink;
}

StereoHAL::ENUM_STEREO_SCENARIO DepthMapPipeUsage::getStereoScenario() const {
  return m_usage_hint.m_scenario;
}

bool DepthMapPipeUsage::isStereoPreview() const {
  return m_usage_hint.m_scenario == StereoHAL::eSTEREO_SCENARIO_PREVIEW;
}

bool DepthMapPipeUsage::isStereoRecord() const {
  return m_usage_hint.m_scenario == StereoHAL::eSTEREO_SCENARIO_RECORD;
}

size_t DepthMapPipeUsage::getDepthFrequency() const {
  return m_usage_hint.m_fps_control.m_frame_gap;
}

bool DepthMapPipeUsage::isDepthFreControl() const {
  return m_usage_hint.m_fps_control.m_mode !=
             IDepthMapPipe::FPSControl::CONTROL_DISABLED;
}

std::vector<float> DepthMapPipeUsage::getActiveGroups() const {
  if (m_usage_hint.m_active_groups.empty()) {
    return {1.0f};
  }
  return m_usage_hint.m_active_groups;
}

bool DepthMapPipeUsage::isValidGroup(
    const float cropRatio,
    const uint32_t MASTER, const uint32_t SLAVE) const {
  bool ret = false;
  const auto group = StereoSettingProvider::getBasePreviewCropRatio(cropRatio);
  const auto groups = getActiveGroups();
  auto search = std::find(groups.begin(), groups.end(), group);
  if (search != groups.end()) {
    int32_t _master = -1, _slave = -1;
    StereoSettingProvider::getStereoSensorIndex(_master, _slave, group);
    if (MASTER == _master && SLAVE == _slave) {
      ret = true;
    }
  }
  return ret;
}

uint32_t DepthMapPipeUsage::getFakeMasterSensorID() const {
  auto search = m_usage_hint.m_sensor_id_map.find(getActiveGroups()[0]);
  if (search != m_usage_hint.m_sensor_id_map.end()) {
    return search->second[0];
  }
  return 0;
}

uint32_t DepthMapPipeUsage::getReqFPS() const {
  return m_usage_hint.m_req_fps;
}

bool DepthMapPipeUsage::support60FPS() const {
  return m_usage_hint.m_req_fps == 60;
}

uint32_t DepthMapPipeUsage::getImgStreamMaxInflightReqNum() const {
  return MAX_INFLIGHT_REQUESTS;
}

MSize DepthMapPipeUsage::getMEL0Size() const {
  return m_usage_hint.m_me_l0_size;
}

MSize DepthMapPipeUsage::getF0Size() const {
  if (m_usage_hint.m_f0_size.w > 0 && m_usage_hint.m_f0_size.h > 0) {
    return m_usage_hint.m_f0_size;
  } else if (is4K2K()) {
    return MSize(3840, 2160);
  } else {
    return MSize(1920, 1080);
  }
}

MSize DepthMapPipeUsage::getF0ScaleSize() const {
  const auto f0Size = getF0Size();
  MSize dsSize = MSize();
  if (f0Size.w >= 3840 && f0Size.h >= 2160) {
    dsSize = MSize(f0Size.w / 4, f0Size.h / 4);
  } else {
    dsSize = MSize(f0Size.w / 2, f0Size.h / 2);
  }
  StereoHAL::applyNAlign(64, dsSize.w);
  StereoHAL::applyNAlign(2,  dsSize.h);
  return dsSize;
}

bool DepthMapPipeUsage::isQueuedDepth() const {
  return m_usage_hint.m_flow_type == IDepthMapPipe::FLOW_QUEUED_DEPTH;
}

bool DepthMapPipeUsage::isForceN3DPath() const {
  return m_is_force_n3d_path;
}

bool DepthMapPipeUsage::isForceFEFMPath() const {
  return m_is_force_fefm_path;
}

bool DepthMapPipeUsage::isForcePSDebug() const {
  return m_is_force_ps_debug;
}

bool DepthMapPipeUsage::isSlantCamera() const {
  return StereoHAL::isSlant(m_module_rot);
}

IDepthMapPipe::OISInfoMap DepthMapPipeUsage::getOisInfoMap() const {
  return m_usage_hint.m_ois_info_map;
}

bool DepthMapPipeUsage::isUseSyncOIS() const {
  return m_usage_hint.m_ois_sync_mode == IDepthMapPipe::MODE_SYNC;
}

bool DepthMapPipeUsage::isOISOn() const {
  const auto map = getOisInfoMap();
  for (const auto& item : map) {
    if (item.second.oisEnabled) {
      return true;
    }
  }
  return false;
}

bool DepthMapPipeUsage::isOISOn(const uint32_t _sensorID) const {
  const auto map = getOisInfoMap();
  for (const auto& item : map) {
    if (item.second.sensorID == _sensorID) {
      return item.second.oisEnabled;
    }
  }
  return false;
}

int32_t DepthMapPipeUsage::getOISWaitingTimeMS() const {
  return m_ois_waiting_time_ms;
}

int32_t DepthMapPipeUsage::getOISRetryCount() const {
  return m_ois_retry_count;
}

bool DepthMapPipeUsage::isWMFOn() const {
  return m_is_dpe_wmf_on;
}

bool DepthMapPipeUsage::isDpeP4On() const {
  return m_is_dpe_p4_on;
}

bool DepthMapPipeUsage::isMEOn() const {
  return isStereoRecord() && m_is_me_on && isTKVSDoFMode();
}

bool DepthMapPipeUsage::isAIDepthOn() const {
  return isAIDepthHoleFilledMode() || (isStereoRecord() && isGFMode());
}

bool DepthMapPipeUsage::isSwGFOn() const {
  return !m_usage_hint.m_use_dvgf && (isTKVSDoFMode() || isSwOptimizedMode());
}

bool DepthMapPipeUsage::isHwGFOn() const {
  return m_usage_hint.m_use_dvgf && (isTKVSDoFMode() || isHwOptimizedMode());
}

bool DepthMapPipeUsage::is4K2K() const {
  return m_usage_hint.m_is_4k2k;
}

bool DepthMapPipeUsage::isTileMode(const int32_t rotAngle) const {
  return StereoHAL::isSlant(rotAngle) && m_is_force_wpe_tile_enable;
}

bool DepthMapPipeUsage::isTKVSDoFMode() const {
  return m_usage_hint.m_feature_mode == IDepthMapPipe::FEATURE_VSDOF ||
         isRefineBlurmapMode();
}

bool DepthMapPipeUsage::isUnprocessedDepthMode() const {
  return m_usage_hint.m_feature_mode ==
           IDepthMapPipe::FEATURE_MTK_UNPROCESS_DEPTH;
}

bool DepthMapPipeUsage::isHwHoleFilledMode() const {
  return m_usage_hint.m_feature_mode ==
           IDepthMapPipe::FEATURE_MTK_HW_HOLEFILLED_DEPTH;
}

bool DepthMapPipeUsage::isAIDepthHoleFilledMode() const {
  return m_usage_hint.m_feature_mode ==
           IDepthMapPipe::FEATURE_MTK_AI_DEPTH;
}

bool DepthMapPipeUsage::isGFMode() const {
  return isTKVSDoFMode() || isSwOptimizedMode() || isHwOptimizedMode();
}

bool DepthMapPipeUsage::isSwOptimizedMode() const {
  return m_usage_hint.m_feature_mode ==
           IDepthMapPipe::FEATURE_MTK_SW_OPTIMIZED_DEPTH;
}

bool DepthMapPipeUsage::isHwOptimizedMode() const {
  return m_usage_hint.m_feature_mode ==
           IDepthMapPipe::FEATURE_MTK_HW_OPTIMIZED_DEPTH;
}

bool DepthMapPipeUsage::isRefineBlurmapMode() const {
  return m_usage_hint.m_feature_mode ==
           IDepthMapPipe::FEATURE_MTK_REFINE_BLURMAP;
}

bool DepthMapPipeUsage::isN3DLearningMode() const {
  return m_usage_hint.m_feature_mode ==
           IDepthMapPipe::FEATURE_MTK_N3D_LEARNING;
}

bool DepthMapPipeUsage::needOdt() const {
  return m_need_odt;
}

bool DepthMapPipeUsage::needF0DS2() const {
  return m_usage_hint.m_need_f0_ds2;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
