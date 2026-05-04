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

#ifndef PIPELINE_HWNODE_P2_P2_CAPTURENODE_H_
#define PIPELINE_HWNODE_P2_P2_CAPTURENODE_H_

#include <list>
#include <mutex>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <future>
#include <condition_variable>
//
#include "mtkcam-interfaces/pipeline/hwnode/P2CaptureNode.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-core/feature/featurePipe/CapturePerfCtrler.h"
#include "pipeline/hwnode/BaseNode.h"
#include "P2_CaptureProcessor.h"
#include "P2_Common.h"
#include "P2_DrawIDPlugin.h"
#include "P2_MWFrame.h"
#include "P2_MWFrameRequest.h"

using NSCam::v3::P2Common::Capture::UsageHint;
using NSCam::v3::pipeline::P2CaptureNode;
using CapturePerfCtrler =
    NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CapturePerfCtrler;

/******************************************************************************
 *
 ******************************************************************************/
namespace P2 {

/******************************************************************************
 *
 ******************************************************************************/
class P2CaptureNodeImp : virtual public NSCam::v3::pipeline::BaseNode,
                         public virtual P2CaptureNode {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  P2CaptureNodeImp(ePass2Type const type, UsageHint const& usageHint);

  ~P2CaptureNodeImp();

  virtual NSCam::MERROR config(ConfigParams const& rParams);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IPipelineNode Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual NSCam::MERROR init(InitParams const& rParams);

  virtual NSCam::MERROR uninit();

  virtual NSCam::MERROR flush();

  virtual NSCam::MERROR flush(std::shared_ptr<IPipelineFrame> const& pFrame);

  virtual NSCam::MERROR queue(std::shared_ptr<IPipelineFrame> pFrame);

  virtual std::string getStatus();

  virtual MUINT32 getULogModuleId();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  NSCam::MERROR verifyConfigParams(ConfigParams const& rParams) const;

 private:
  P2Type toP2Type(ePass2Type pass2type) const;

  MBOOL parseInitParam(const ILog& log,
                       const IPipelineNode::InitParams& rParam);
  MBOOL parseConfigParam(const ConfigParams& rParam);
  MVOID updateConfigInfo(const std::shared_ptr<P2InfoObj>& p2Info,
                         const std::shared_ptr<MWInfo>& mwInfo);
  std::shared_ptr<P2FrameRequest> createFrameRequest(
      const ILog& log,
      const std::shared_ptr<MWFrame>& frameHolder);

  MVOID enqueReqLoop();

 private:
  enum P2CaptureNodeStatus { STATUS_IDLE, STATUS_READY };
  P2CaptureNodeStatus mStatus = STATUS_IDLE;

  ILog mLog;
  std::mutex mMutex;
  std::shared_ptr<P2InfoObj> mP2Info;
  std::shared_ptr<MWInfo> mMWInfo;
  std::shared_ptr<P2InIDMap> mInIDMap;
  std::shared_ptr<P2DrawIDPlugin> mDrawIDPlugin;
  std::shared_ptr<CapturePerfCtrler> mPerfCtrler;
  MUINT32 mRequestNo;
  CaptureProcessor mCaptureProcessor;

  std::mutex mRequestQueueLock;
  std::condition_variable mRequestQueueCV;
  std::list<std::shared_ptr<IPipelineFrame>> mRequestQueue;
  std::future<void> mEnqueReqThread;
  MBOOL mbRequestExit;
};

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_CAPTURENODE_H_
