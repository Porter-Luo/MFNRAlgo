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
#ifndef COREDEV_COREDEVICESTREAMIMPL_H_
#define COREDEV_COREDEVICESTREAMIMPL_H_

#include "CoreDeviceBase.h"
#include "PipelineModelImpl_Streaming.h"

#include <mtkcam-core/feature/vrp/VideoReprocPipe.h>
#include <mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h>
#include <mtkcam-core/feature/vrp/StreamSettingProvider/StreamSettingProvider.h>
#include <mtkcam-core/feature/utils/BufferPool.h>

#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

using NSCam::Vrp::ConfigYuvMcnr;
using NSCam::Vrp::Request;
using NSCam::Vrp::Response;
using NSCam::Vrp::VideoReprocPipe;
using std::shared_ptr;
using std::vector;
using ResultCallback = NSCam::Vrp::VideoReprocPipe::ResultCallback;
// for offline pipeline
using PipelineModelStream =
      NSCam::v3::coredev::model::PipelineModelStream;
using IISPPipelineModelCallback =
    NSCam::v3::coredev::model::IISPPipelineModelCallback;


namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

class CoreDeviceStreamImpl
    : public CoreDeviceBase,
      public std::enable_shared_from_this<CoreDeviceStreamImpl> {
 public:
  virtual ~CoreDeviceStreamImpl();
  explicit CoreDeviceStreamImpl(int32_t id);

 public:
  int32_t configureCore(
    InternalStreamConfig const& config,
    ConfigResult& result) override;
  int32_t processReqCore(int32_t reqNo,
                                 vector<shared_ptr<RequestData>> reqs) override;
  int32_t closeCore() override;

  int32_t flushCore() override;

  int32_t performCallback(ResultData const& result) override;

 public:
  virtual int32_t convertMetaToConfigYuvMcnr(InternalStreamConfig const& config,
                                             shared_ptr<ConfigYuvMcnr>& param,
                                             ConfigResult& result);
  virtual int32_t convertReqToVrpReq(shared_ptr<RequestData>& req,
                                     shared_ptr<Request>& ppl_request);
 private:  // warp map buffer pool
  auto initWarpMapBufferPool(int32_t maxBufferNum) -> int;
  auto getWarpMapBufferFromPool(int32_t reqNo) ->
    shared_ptr<mcam::IImageBuffer>;
  auto releaseWarpMapBufferToPool(int32_t reqNo) -> int;
  auto destroyWarpMapBufferToPool() -> int;
  auto fillWarpMapContentFromMeta(int32_t reqNo, IMetadata* appMeta)
      -> shared_ptr<mcam::IImageBuffer>;

 private:  // Async. Configuration
    mutable std::mutex                      mAsyncConfigLock;
    std::vector<std::future<int>>           mAsyncConfigFutures;

 private:  // vrp Configuration
    auto configPipelineModel(std::shared_ptr<IMetadata> pConfigureParam) -> int;
    auto waitUntilConfigDone(const char* szCallName) -> int;
    auto getDBSetting(InternalStreamConfig const& config) -> void;
    inline ConfigYuvMcnr::DynamicInput toVrpDynamicInput(int32_t dynamicInput);

 private:
  int32_t mLogLevel = 0;
  bool mOpenLog = false;
  int32_t mId = 0;
  int32_t mCamId = -1;
  shared_ptr<ConfigYuvMcnr> mConfigParams;
  std::timed_mutex mLock;
  shared_ptr<VideoReprocPipe> mPipelineModel = nullptr;
  shared_ptr<ResultCallback> mPipelineCallback = nullptr;
  uint8_t mAutoCropMode = 0;
  std::vector<int64_t> vStreamID_f0;
  std::vector<int64_t> vStreamID_f1;
  std::vector<int64_t> vStreamID_ME;
  std::vector<int64_t> vStreamID_tME;
  std::vector<int64_t> vStreamID_warp;
  std::vector<int64_t> vStreamID_bmp_f0;
  std::vector<int64_t> vStreamID_bmp_f1;
  std::unordered_map<int32_t, int64_t> streamIDMap_f0;
  std::unordered_map<int32_t, int64_t> streamIDMap_f1;
  std::unordered_map<int32_t, int64_t> streamIDMap_ME;
  std::unordered_map<int32_t, int64_t> streamIDMap_tME;
  std::unordered_map<int32_t, int64_t> streamIDMap_warp;
  std::unordered_map<int32_t, int64_t> streamIDMap_bmp_f0;
  std::unordered_map<int32_t, int64_t> streamIDMap_bmp_f1;
  int64_t streamID_tiny = -1;
  int64_t streamID_mmap = -1;
  int64_t streamID_conf = -1;
  int64_t mFeatureId = MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_NONE;
  // for offline pipeline
  shared_ptr<PipelineModelStream> mOfflinePipe = nullptr;
  shared_ptr<IISPPipelineModelCallback> mOfflinePipeCB = nullptr;
  // warp map from tag
  bool mEnableWarpMapTag = false;
  mutable std::mutex mWarpMapPoolLock;
  std::condition_variable mWarpMapPoolCond;
  int32_t mMaxWarpMapBufNum = 0;
  NSCam::MSize mWarpMapSize = NSCam::MSize();
  NSCam::MSize mWarpMapBufSize = NSCam::MSize();
  vector<shared_ptr<mcam::IImageBuffer>> mWarpMapBufferPool;
  std::map<int32_t, shared_ptr<mcam::IImageBuffer>> mWarpBufMap;
  // feature controls
  bool mEnable_inline = false;
  bool mPQ_enable = true;
  int32_t mDS = 4;
  int32_t mLayer = -1;
  int32_t mDynamicInput = 0;
  int32_t mUsePFT = -1;
  int32_t mUseHWMM = -1;
  int32_t mIsoThreshold = -1;
  int32_t mIsoOffset = -1;
  int32_t mUseAIColor = -1;
  int32_t mPreviousTNC = -1;
  int32_t mUseAISeg = -1;
  MSize mWarpmapBasedSize = MSize(0, 0);
};

class CoreDeviceVrpCallback : public ResultCallback {
 public:
  virtual ~CoreDeviceVrpCallback();
  explicit CoreDeviceVrpCallback(shared_ptr<CoreDeviceBase> pDevice);

 public:  ////        Operations.
  void onProcessed(shared_ptr<Response>&& resp) override;

 public:
  virtual int32_t convertVrpResponseToResultData(shared_ptr<Response>&& resp,
                                                 ResultData* result);

 protected:
  std::weak_ptr<CoreDeviceBase> mwpDevice;
};

class OffPipeCallback
    : public NSCam::v3::coredev::model::IISPPipelineModelCallback {
 public:
  using UserOnFrameUpdated = NSCam::v3::coredev::model::UserOnFrameUpdated;

 public:
  virtual ~OffPipeCallback();
  explicit OffPipeCallback(shared_ptr<CoreDeviceBase> pDevice);

 public:  ////        Operations.
  auto onFrameUpdated(UserOnFrameUpdated const& params)
      -> void override;
  auto registerReq(uint32_t const& req) -> void override;
  auto waitForReqDrained(int32_t const& operation) -> void override;

 public:
  virtual int32_t convertUserUpdateToResultData(
      UserOnFrameUpdated const& params,
      ResultData& result);

 private:
  std::weak_ptr<CoreDeviceBase> mwpDevice;
};


};  // namespace model
};  // namespace CoreDev
};  // namespace v3
};  // namespace NSCam

#endif  // COREDEV_COREDEVICESTREAMIMPL_H_
