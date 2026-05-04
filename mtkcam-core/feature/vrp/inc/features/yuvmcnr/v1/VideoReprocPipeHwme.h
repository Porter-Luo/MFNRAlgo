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
#ifndef FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_VIDEOREPROCPIPEHWME_H_
#define FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_VIDEOREPROCPIPEHWME_H_

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"
#include "features/yuvmcnr/v1/VideoReprocPipeYuvMcnr.h"
#include "nodes/vrpP2ANode.h"  // vrpP2ANode
#include "VideoReprocPipeBase.h"

namespace NSCam {
namespace Vrp {
/*
 * Implementation class
 */
class VideoReprocPipeHwme
  : public VideoReprocPipeYuvMcnr {
 public:
  class ConfigCheckRuleHwme : public ConfigCheckRule {
   public:
    using VideoReprocPipeYuvMcnr::ConfigCheckRule::os;
    ConfigCheckRuleHwme() {}
    virtual ~ConfigCheckRuleHwme() = default;
    bool operator()(const Config* cfg) override;
  };
  class PerframeCheckRuleHwme : public PerframeCheckRule {
   public:
    PerframeCheckRuleHwme() {}
    virtual ~PerframeCheckRuleHwme() = default;
    bool operator()(const PerframeYuvMcnr* frame,
                    const ConfigYuvMcnr* config) override;
   protected:
    bool checkMeta(const PerframeYuvMcnr* frame) override;
    bool checkInput(const PerframeYuvMcnr* frame,
                    const ConfigYuvMcnr* config) override;
  };
 public:
  VideoReprocPipeHwme();
  virtual ~VideoReprocPipeHwme();

 public:  // Implementation of VideoReprocPipe interfaces
  using VideoReprocPipeBase::registerResultCallback;
  int config(std::shared_ptr<Config>&& cfg) override;
  int start() override;
  const Config* getCurrentConfig() const override {
    return mConfig.get();
  }

 public:
  using VideoReprocPipeYuvMcnr::mConfig;
  using VideoReprocPipeYuvMcnr::mP2ANode;
  using VideoReprocPipeBase::mFuncLock;

 protected:
  void processRequest(std::shared_ptr<Request>&& request) override;
  inline ConfigHwme* getMyConfig() {
      return static_cast<ConfigHwme*>(mConfig.get());
  }
};

};  // namespace Vrp
};  // namespace NSCam

#endif  // FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_VIDEOREPROCPIPEHWME_H_
