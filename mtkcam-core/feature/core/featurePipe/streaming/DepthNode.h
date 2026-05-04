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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_DEPTHNODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_DEPTHNODE_H_

#define LOG_TAG "DepthNode"

#include <bitset>
#include <memory>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

#include "StreamingFeatureNode.h"
#include "mtkcam-core/feature/featurePipe/DataExchangeMgr.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

enum eDepthPipeCBMsg {
  eTARGET_DEPTH_READY = 0,
  eTARGET_BUFFER_RELEASE_DEPTH,
  eTARGET_BUFFER_RELEASE_FE,
  eTARGET_TOTAL,
};

class DepthEnqueData {
 public:
  RequestPtr m_sfp_request;
  DepthImg m_depth_out;
  std::bitset<eTARGET_TOTAL> m_target_bit_set;
};

class DepthNode : public StreamingFeatureNode {
 public:
  using EnqueDataPtr = std::shared_ptr<DepthEnqueData>;
  using DepthParamPtr = std::shared_ptr<NSDepthMap::FeaturePipeParam>;

  class DepthPackage {
   public:
    EnqueDataPtr m_streaming_data;
    DepthParamPtr m_depth_param;
  };

  explicit DepthNode(const char* name);
  virtual ~DepthNode();

  void onFlush();

 public:
  virtual MBOOL onData(DataID id, const RequestPtr& data);
  virtual IODemand queryIODemand(const IOReqInfo& reqInfo,
                                 const IODemandHint& hint);
  virtual MBOOL queryHasHWAbility() const;
  // Communicate with Tracking Node
  void setDataExchangeMgr(std::shared_ptr<TrackingDepthDataExMgr> mgr);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onNodeStart();
  virtual MBOOL onNodeStop();
  virtual void processEnque(uint32_t index);
  void _processEnque(uint32_t index);

 private:
  static void onPipeCB(const NSDepthMap::FeaturePipeParam::eResultMsg msg,
                       const NSDepthMap::FeaturePipeParam& param);

 private:
  bool initFeaturePipe();
  void uninitFeaturePipe();

  // config level
  void prepareBufferPool();
  void preparePipeCfgParam();
  void prepareCommonCfgParam();
  void prepareCustomCfgParam();

  // request level
  bool processDepth(const RequestPtr& request);

  // input buffers
  bool validateInputBuffers(const DepthEnqueData& enqueData) const;
  void prepareInputBuffers(DepthEnqueData& enqueData,
                           const DepthParamPtr& param);
  bool setInputData(const uint32_t& sensorID,
                    const DepthParamPtr& param,
                    const SFPIO::SensorIn& data);
  // output buffers
  void prepareOutputBuffers(DepthEnqueData& enqueData,
                            const DepthParamPtr& param);
  bool setOutputData(const DepthParamPtr& param,
                     DepthEnqueData& out);
  // handle request to next node
  void handleResultData(const RequestPtr& request, const DepthEnqueData& data);

  // DepthL + BokehR
  bool supportRefineBlurmap() const;

  void passDataExMgrToFeaturePipe(
                                  std::shared_ptr<TrackingDepthDataExMgr> mgr);

 private:
  DataQueue<RequestPtr> m_request_queue;

  std::shared_ptr<IBufferPool> m_depth_map_pool = nullptr;
  std::shared_ptr<IBufferPool> m_debug_img_pool = nullptr;

  NSDepthMap::IDepthMapPipe* m_feature_pipe = nullptr;

  // create depth map pipe usage
  NSDepthMap::IDepthMapPipe::UsageHint m_hint;

  // current preview crop ratio
  const float m_pv_crop_ratio_cfg;

  // log on/off
  const bool m_log_enabled;

  std::mutex m_pack_lock;
  std::unordered_map<uint32_t, DepthPackage> m_depth_pack_map;

  std::shared_ptr<TrackingDepthDataExMgr> m_data_exchange_mgr = nullptr;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_DEPTHNODE_H_
