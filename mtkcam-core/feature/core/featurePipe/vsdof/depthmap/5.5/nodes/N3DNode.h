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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_NODES_N3DNODE_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_NODES_N3DNODE_H_

#include <map>
#include <memory>
#include <queue>

#include "WaitQueue.h"
#include "mtkcam-core/feature/vsdof/hal/n3d_hal.h"

#include "5.5/DataSequential.h"
#include "5.5/DepthMapPipeNode.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class N3DNode : public DepthMapPipeNode {
 public:
  N3DNode() = delete;
  N3DNode(const char* name,
          const NodeID_T& nodeID,
          const PipeNodeConfigs& config);

  virtual ~N3DNode();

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
  bool processN3D(const RequestPtr& data);

  // main phase
  bool processRectInS(const RequestPtr& data);
  bool processMain2Warping(const RequestPtr& data,
                           mcam::IImageBuffer* const pMain2WarpMap);
  // learning phase
  bool processLearning(const RequestPtr& data);
  bool prepareFEFMData(const RequestPtr& data,
                       StereoHAL::N3D_HAL_IN_PARAM_LEARNING& learningData);

  // write N3D result into metadata
  bool writeN3DResultToMeta(const StereoHAL::N3D_HAL_OUT_PARAM_COMMON& n3dOut,
                            const RequestPtr& data);
  // debug functions
  void debugEnqueParams(const StereoHAL::N3D_HAL_IN_PARAM_WARPING& in,
                        const StereoHAL::N3D_HAL_OUT_PARAM_WARPING& out);

  void handleResultData(const RequestPtr& data);
  void configureToNext(const RequestPtr& data);
  void cleanUp();

 private:
  PriorityWaitQueue<RequestPtr, DepthRequestOrderConverter> m_priority_queue;
  // N3D hal
  std::shared_ptr<StereoHAL::N3D_HAL> m_n3d_hal = nullptr;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_NODES_N3DNODE_H_
