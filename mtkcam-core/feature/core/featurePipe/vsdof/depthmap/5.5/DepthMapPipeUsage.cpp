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

#include "5.5/DepthMapPipeUsage.h"

#include <list>
#include <memory>
#include <vector>

#include "mtkcam-interfaces/utils/debug/Properties.h"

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
}

CameraInfoMapT DepthMapPipeUsage::getCameraInfos() const {
  return m_usage_hint.m_camera_info_map;
}

std::vector<uint32_t> DepthMapPipeUsage::getAllSensorIDs() const {
  return m_usage_hint.m_sensor_ids;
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

uint32_t DepthMapPipeUsage::getMainSensorID() const {
  auto& IDs = m_usage_hint.m_sensor_ids;
  return IDs.at(MAINCAM);
}

uint32_t DepthMapPipeUsage::getSubSensorID() const {
  auto& IDs = m_usage_hint.m_sensor_ids;
  return IDs.at(SUBCAM);
}

uint32_t DepthMapPipeUsage::getReqFPS() const {
  return m_usage_hint.m_req_fps;
}

bool DepthMapPipeUsage::support60FPS() const {
  return m_usage_hint.m_req_fps == 60;
}

MSize DepthMapPipeUsage::getMEL0Size() const {
  return m_usage_hint.m_me_l0_size;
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

int32_t DepthMapPipeUsage::getModuleRotation() const {
  return m_module_rot;
}

bool DepthMapPipeUsage::isSlantCamera() const {
  return StereoHAL::isSlant(m_module_rot);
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

bool DepthMapPipeUsage::isGFOn() const {
  return isTKVSDoFMode() || isSwOptimizedMode();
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

bool DepthMapPipeUsage::isSwOptimizedMode() const {
  return m_usage_hint.m_feature_mode ==
           IDepthMapPipe::FEATURE_MTK_SW_OPTIMIZED_DEPTH;
}

bool DepthMapPipeUsage::isRefineBlurmapMode() const {
  return m_usage_hint.m_feature_mode ==
           IDepthMapPipe::FEATURE_MTK_REFINE_BLURMAP;
}

bool DepthMapPipeUsage::needOdt() const {
  return m_need_odt;
}

void DepthMapPipeUsage::registerBufPoolUsers(const NodeID_T& id) {
  m_legal_buf_pool_users.emplace_back(id);
}

void DepthMapPipeUsage::setBufferPoolMgr(
    const std::shared_ptr<BaseBufferPoolMgr>& poolmgr) {
  m_buffer_pool_mgr = poolmgr;
}

std::shared_ptr<BaseBufferPoolMgr> DepthMapPipeUsage::getBufferPoolMgr(
    const NodeID_T& id) const {
  for (auto i = m_legal_buf_pool_users.begin();
            i != m_legal_buf_pool_users.end(); i++) {
    if (*i == id) {
      return m_buffer_pool_mgr;
    }
  }
  return nullptr;
}

std::shared_ptr<TrackingDepthDataExMgr>
 DepthMapPipeUsage::getDataExchangeMgr() const {
  return m_usage_hint.m_data_exchange_mgr;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
