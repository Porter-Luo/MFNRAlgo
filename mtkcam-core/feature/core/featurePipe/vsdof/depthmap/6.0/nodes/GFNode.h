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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_NODES_GFNODE_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_NODES_GFNODE_H_

#include <memory>
#include <vector>
#include <unordered_map>

#include "mtkcam-core/feature/vsdof/hal/gf_hal.h"
#include "./hardware/dpe_drv.h"

#include "6.0/utils/CountingSemaphore.h"
#include "DepthMapPipeNode.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class GFNode : public DepthMapPipeNode {
 public:
  using STAGE = StageExecutionTime::eEnumeratorStageType;
  GFNode() = delete;
  GFNode(const char* name,
         const NodeID_T& nodeID,
         const PipeNodeConfigs& config);

  virtual ~GFNode();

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
  bool processGF(const RequestPtr& data);
  bool processSmoothGF(const RequestPtr& data);

  BufferID_T queryGFInputDepthBID() const;
  BufferID_T queryGFInputCFMBID() const;

  // DPE For DVGF
  bool processPreProcGF(const RequestPtr& data);
  bool processPostProcGF(const RequestPtr& data);
  bool processDVGF(const RequestPtr& data);

  void prepareBufCountList(StereoHAL::GF_HAL_INIT_DATA& in);
  STAGE queryGFInputDepthStageID() const;
  STAGE queryGFInputCFMStageID() const;
  static void onDPEStreamCB(DPEParamV4L2& param);
  bool enqueFeatureStream(std::shared_ptr<DPEParamV4L2>& param,
                          CookieStore* cookie);
  void debugPreProcEnqueParams(const StereoHAL::GF2_PRE_PROC_IN_DATA & in,
                               const StereoHAL::GF2_PRE_PROC_OUT_DATA& out);
  void debugPostProcEnqueParams(const StereoHAL::GF2_POST_PROC_IN_DATA & in,
                                const StereoHAL::GF2_POST_PROC_OUT_DATA & out);
  void debugDVGFParams(const DPEParamV4L2& param) const;
  void debugGFHalInParam(const StereoHAL::GF_HAL_INIT_DATA& in) const;

  void handleResultData(const RequestPtr& data);
  void configureToNext(const RequestPtr& data);
  bool onHandleTKFlowDone(const RequestPtr& data);
  void debugEnqueParams(const StereoHAL::GF2_IN_DATA& in,
                        const StereoHAL::GF2_OUT_DATA& out);
  void cleanUp();

 private:
  WaitQueue<RequestPtr> m_request_depth_queue;
  WaitQueue<RequestPtr> m_request_dvgf_queue;
  std::unique_ptr<StereoHAL::GF_HAL> m_gf_hal = nullptr;

  // DPE For DVGF
  std::mutex m_map_lock;
  std::unordered_map<uint32_t, std::shared_ptr<DPEParamV4L2> > m_map;

  // DPE Stream V4L2
  DPEV4L2Stream* m_dpe_stream = nullptr;

  // Counting semaphore for in-place buffer in NDD/ODT flow
  const uint32_t m_concurrent_users = 1;
  std::shared_ptr<CountingSemaphore> m_semaphore = nullptr;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_NODES_GFNODE_H_
