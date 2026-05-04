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
#ifndef FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_VIDEOREPROCPIPEYUVMCNR_H_
#define FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_VIDEOREPROCPIPEYUVMCNR_H_

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <string>
#include <unordered_map>

#include "features/yuvmcnr/v1/common.h"
#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"
#include "nodes/vrpP2ANode.h"  // vrpP2ANode
#include "VideoReprocPipeBase.h"

namespace NSCam {
namespace Vrp {

inline static const bool isRational4(const MSize& main, const MSize& s) {
  if (main.w != s.w << 1 || main.h != s.h << 1)
    return false;
  return true;
}

inline static const bool isRational16(const MSize& main, const MSize& s) {
  if (main.w != s.w << 2 || main.h != s.h << 2)
    return false;
  return true;
}
/*
 * Implementation class
 */
class VideoReprocPipeYuvMcnr : public VideoReprocPipeBase {
 public:
  using IImageStreamInfo = v3::IImageStreamInfo;
  class ConfigCheckRule {
   public:
    ConfigCheckRule() {}
    virtual ~ConfigCheckRule() = default;
    virtual bool operator()(const Config* cfg);

   protected:
    // check F0/F1/ME input size
    virtual bool checkInputSize(const ConfigYuvMcnr* cfg);
    virtual bool checkInputMainWithDsMode(const ConfigYuvMcnr* cfg);
    virtual bool checkInputScaledWithDsMode(const ConfigYuvMcnr* cfg);
    virtual bool checkInputStatWithDsMode(const ConfigYuvMcnr* cfg);
    virtual bool checkDsModeWithFeature(const ConfigYuvMcnr* cfg);
    // check wrapMap
    virtual bool checkinputWarpMap(const ConfigYuvMcnr* cfg);
    // check Main/Main2 output size
    virtual bool checkOutputSize(const ConfigYuvMcnr* cfg);
    virtual bool checkSensorIds(const ConfigYuvMcnr* cfg);
    virtual bool checkMasterId(const ConfigYuvMcnr* cfg);

   protected:
    std::ostringstream os;
  };

  class PerframeCheckRule {
   public:
    PerframeCheckRule() {}
    virtual ~PerframeCheckRule() = default;
    virtual bool
      operator()(const PerframeYuvMcnr* frame, const ConfigYuvMcnr* config);

   protected:
    virtual bool
      checkROI(const PerframeYuvMcnr* frame, const ConfigYuvMcnr* config);
    // Default is 0 which is no need to check
    virtual bool
      checkOrientOutMain(const PerframeYuvMcnr* frame,
                          const ConfigYuvMcnr* config);
    virtual bool
      checkInput(const PerframeYuvMcnr* frame,
                  const ConfigYuvMcnr* config);
    virtual bool checkInputPrevStat0(const PerframeYuvMcnr* frame);
    virtual bool checkOutputMain(const PerframeYuvMcnr* frame);
    virtual bool checkMeta(const PerframeYuvMcnr* frame);

   protected:
    std::ostringstream os;
  };

 public:
  VideoReprocPipeYuvMcnr();
  virtual ~VideoReprocPipeYuvMcnr();

 public:  // Implementation of VideoReprocPipe interfaces
  using VideoReprocPipeBase::enque;
  using VideoReprocPipeBase::registerResultCallback;

  int config(const std::shared_ptr<Config>& cfg) override;
  int config(std::shared_ptr<Config>&& cfg) override;
  int init() override;
  int start() override;
  int flush() override;
  int stop(bool flushPending /* = false */) override;
  int uninit() override;
  const Config* getCurrentConfig() const override {
    return mConfig.get();
  }

 public:
  using VideoReprocPipeBase::onRequestProcessed;

 protected:
  // main task loop, to execute requests from request queue |mRequestQ|
  void processRequest(std::shared_ptr<Request>&& request) override;

  virtual ConfigCheckRule makeConfigCheckRule() {
    return ConfigCheckRule();
  }
  virtual PerframeCheckRule makePerframeCheckRule() {
    return PerframeCheckRule();
  }
  inline ConfigYuvMcnr* getMyConfig() {
      return static_cast<ConfigYuvMcnr*>(mConfig.get());
  }
  inline bool isKeepPrevFrame() {
    return (mIsKeepME || mIsKeepWarpMap);
  }
  void flushBufferCache();
  void getHistoryBuffer(PerframeYuvMcnr* pf);

 protected:
  std::shared_ptr<Config> mConfig;

  std::mutex mInProcessLock;
  std::shared_ptr<Request> mInProcessdRequest;       // in processed request
  std::shared_ptr<Request> mPrevRequest;

 protected:
  std::shared_ptr<vrpP2ANode> mP2ANode;
  BufferCache mMECache;
  BufferCache mWarpMapCache;
  bool mIsKeepME = false;
  bool mIsKeepWarpMap = false;

 protected:
  // function to handle the result data, after a given Path has been finished
  virtual void finishRequest(std::shared_ptr<Request> request,
                             Response::Status status = Response::OK,
                             bool isLastRequest = false);
};

};  // namespace Vrp
};  // namespace NSCam

#endif  // FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_VIDEOREPROCPIPEYUVMCNR_H_
