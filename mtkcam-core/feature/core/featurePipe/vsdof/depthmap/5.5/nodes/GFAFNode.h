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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_NODES_GFAFNODE_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_NODES_GFAFNODE_H_

#include <memory>
#include <vector>

#include "mtkcam-interfaces/def/CameraInfo.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"

#include "mtkcam-core/feature/vsdof/hal/gf_hal.h"

#include "DepthMapPipeNode.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class GFAFNode : public DepthMapPipeNode {
 public:
  class GyroInfo {
   public:
    const uint32_t m_interval = 10;  // ms
    const Utils::eSensorType m_type = Utils::SENSOR_TYPE_GYRO;
    Utils::SensorData m_data;
  };

  GFAFNode() = delete;
  GFAFNode(const char* name,
           const NodeID_T& nodeID,
           const PipeNodeConfigs& config);

  virtual ~GFAFNode();

 public:
  virtual MBOOL onData(DataID id, const RequestPtr& data);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onThreadStart();
  virtual MBOOL onThreadStop();
  virtual MBOOL onThreadLoop();
  virtual MVOID onFlush();

 private:
  bool processGFAF(const RequestPtr& data);

  bool prepareStaticInfo(StereoHAL::GF_HAL_INIT_DATA& initData);
  bool prepareMetaInfo(const RequestPtr& data,
                       StereoHAL::GF1_IN_DATA& in);
  bool prepareGyroInfo(const Utils::eSensorType& sensorType,
                       Utils::SensorData& sensorData);
  bool prepareOTInfo(const RequestPtr& data,
                     TrackingToDepth& otData);

  void handleResultData(const RequestPtr& data);
  void configureToNext(const RequestPtr& data);
  void debugEnqueParams(const StereoHAL::GF1_IN_DATA& in,
                        const StereoHAL::GF1_OUT_DATA& out);
  void cleanUp();

 private:
  WaitQueue<RequestPtr> m_request_y8_queue;

  std::unique_ptr<StereoHAL::GF_HAL> m_gf_hal = nullptr;
  std::shared_ptr<Utils::SensorProvider> m_sensor_provider = nullptr;
  GyroInfo m_gyro_info;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_NODES_GFAFNODE_H_
