/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_VIDEOREPROCPIPEYUVMCNR2PASS_H_
#define FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_VIDEOREPROCPIPEYUVMCNR2PASS_H_

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"
#include "mtkcam-core/feature/utils/BufferPool.h"
#include "nodes/vrpP2ANode.h"  // vrpP2ANode
#include "VideoReprocPipeBase.h"

namespace NSCam {
namespace Vrp {
/*
 * Implementation class
 */
class VideoReprocPipeYuvMcnr2Pass
  : public VideoReprocPipeBase,
    public std::enable_shared_from_this<VideoReprocPipeYuvMcnr2Pass> {
  friend class Vrp2PassCallback;

 public:
  VideoReprocPipeYuvMcnr2Pass();
  virtual ~VideoReprocPipeYuvMcnr2Pass();

 public:  // Implementation of VideoReprocPipe interfaces
  using VideoReprocPipeBase::enque;
  using VideoReprocPipeBase::registerResultCallback;

  int config(const std::shared_ptr<Config>& cfg) override;
  int config(std::shared_ptr<Config>&& cfg) override;
  int init() override;
  int start() override;
  int enque(std::shared_ptr<Request>&& req) override;
  int flush() override;
  int stop(bool flushPending /* = false */) override;
  int uninit() override;
  const Config* getCurrentConfig() const override {
    return mConfig.get();
  }

 protected:
  inline ConfigYuvMcnr2Pass* getMyConfig() {
      return static_cast<ConfigYuvMcnr2Pass*>(mConfig.get());
  }

  void make2PassConfigs(std::shared_ptr<Config>& config);

  EImageFormat decidePass2InputFormat(EImageFormat pass1InFormat);

  std::shared_ptr<Request> make2PassRequests(std::shared_ptr<Request>& req);

  bool is2PassModeChanged(std::shared_ptr<Request> req);

  void finishRequest(std::shared_ptr<Request> req,
                     bool isLastRequest = false);

  void initBufferPool(const std::shared_ptr<Vrp::Config>& cfg);

  inline bool isKeepPrevFrame() {
    return mIsKeepME;
  }

  void flushBufferCache();

  void getHistoryBuffer(PerframeYuvMcnr* pf);

  void run(std::shared_ptr<Request>& req);

  void releaseWorkingBuffer(PerframeYuvMcnr2Pass* pf);

 protected:
  std::shared_ptr<VideoReprocPipe> mVrp_pass1;
  std::shared_ptr<VideoReprocPipe> mVrp_pass2;
  std::shared_ptr<ResultCallback> mVrp2PassCallback;
  std::shared_ptr<Config> mConfig;
  std::shared_ptr<ConfigYuvMcnr> mConfig_pass1;
  std::shared_ptr<ConfigYuvMcnr> mConfig_pass2;
  int64_t mLast2PassMode = 0;
  BufferCache mMECache;
  BufferCache mWarpMapCache;
  bool mIsKeepME = false;
  bool mIsKeepWarpMap = false;

  std::mutex mInProcessLock;
  std::shared_ptr<Request> mInProcessdRequest;       // in processed request
  std::shared_ptr<Request> mPrevRequest;

  std::shared_ptr<NSCam::Feature::ImageBufferPool> mPool_f0 = nullptr;
  std::shared_ptr<NSCam::Feature::ImageBufferPool> mPool_f1 = nullptr;
  std::thread mWorkingBufferThread;
};

class Vrp2PassCallback : public VideoReprocPipe::ResultCallback {
 public:
  virtual ~Vrp2PassCallback() {}
  explicit Vrp2PassCallback(
              std::shared_ptr<VideoReprocPipeYuvMcnr2Pass> vrp2Pass);

  // interface of VideoReprocPipe::ResultCallback
  void onProcessed(std::shared_ptr<Response>&& resp) override;

 protected:
  std::mutex mLock;
  std::weak_ptr<VideoReprocPipeYuvMcnr2Pass> mVrp2Pass;
};

};  // namespace Vrp
};  // namespace NSCam

#endif  // FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_VIDEOREPROCPIPEYUVMCNR2PASS_H_
