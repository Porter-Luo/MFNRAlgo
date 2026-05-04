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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_DEPTHMAPPIPEUSAGE_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_DEPTHMAPPIPEUSAGE_H_

#include <list>
#include <memory>
#include <vector>

#include "mtkcam-interfaces/def/CameraInfo.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"

#include "bufferPoolMgr/BaseBufferPoolMgr.h"
#include "mtkcam-core/feature/featurePipe/DataExchangeMgr.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

// THIS class contains the information passed by DepthNode and
// the information needed by all members of DepthMapPipe
// Use getter to get the private information
// NEVER use setter to set the private information
class DepthMapPipeUsage {
 public:
  enum CameraIdentity { MAINCAM = 0, SUBCAM = 1 };

  explicit DepthMapPipeUsage(const IDepthMapPipe::UsageHint& hint);

  // getter
  CameraInfoMapT getCameraInfos() const;
  std::vector<uint32_t> getAllSensorIDs() const;
  uint32_t getFeatureMode() const;
  uint32_t getFlowType() const;
  uint32_t getDebugInk() const;

  StereoHAL::ENUM_STEREO_SCENARIO getStereoScenario() const;
  bool isStereoPreview() const;
  bool isStereoRecord() const;

  size_t getDepthFrequency() const;
  bool isDepthFreControl() const;

  uint32_t getMainSensorID() const;
  uint32_t getSubSensorID() const;

  uint32_t getReqFPS() const;
  bool support60FPS() const;

  MSize getMEL0Size() const;

  bool isQueuedDepth() const;

  bool isForceN3DPath() const;
  bool isForceFEFMPath() const;
  bool isForcePSDebug() const;

  int32_t getModuleRotation() const;
  bool isSlantCamera() const;

  bool isWMFOn() const;
  bool isDpeP4On() const;
  bool isMEOn() const;
  bool isGFOn() const;

  // DEPTHPIPE does not need to know if the usage cases are:
  //   a. DepthL + BokehL, or
  //   b. DepthL + BokehR
  // All it should know is output BLURMAP
  bool isTKVSDoFMode() const;

  bool isUnprocessedDepthMode() const;
  bool isHwHoleFilledMode() const;
  bool isAIDepthHoleFilledMode() const;
  bool isSwOptimizedMode() const;
  bool isRefineBlurmapMode() const;

  bool needOdt() const;

  // be careful that only PIPE can manipulate it
  void registerBufPoolUsers(const NodeID_T& id);
  void setBufferPoolMgr(const std::shared_ptr<BaseBufferPoolMgr>& mgr);
  // LEGAL users can manipulate it
  std::shared_ptr<BaseBufferPoolMgr> getBufferPoolMgr(const NodeID_T& id) const;
  // Communicate with Depth Node
  std::shared_ptr<TrackingDepthDataExMgr> getDataExchangeMgr() const;

 private:
  const IDepthMapPipe::UsageHint m_usage_hint;

  const int32_t m_module_rot;
  const bool m_is_dpe_wmf_on;
  const bool m_is_dpe_p4_on;
  const bool m_is_me_on;

  bool m_is_force_n3d_path;
  bool m_is_force_fefm_path;
  bool m_is_force_ps_debug;

  // on device tuning on/off
  bool m_need_odt = false;
  // currently, only N3D needs buffer in CONFIG level
  // Pipe will register N3D into legal usage list
  std::list<NodeID_T> m_legal_buf_pool_users;
  std::shared_ptr<BaseBufferPoolMgr> m_buffer_pool_mgr;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_DEPTHMAPPIPEUSAGE_H_
