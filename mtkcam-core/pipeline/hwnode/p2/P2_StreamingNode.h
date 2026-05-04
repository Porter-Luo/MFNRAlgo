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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef PIPELINE_HWNODE_P2_P2_STREAMINGNODE_H_
#define PIPELINE_HWNODE_P2_P2_STREAMINGNODE_H_

#include <memory>

#include "mtkcam-interfaces/pipeline/hwnode/P2StreamingNode.h"

#include "pipeline/hwnode/BaseNode.h"
#include "P2_MWFrame.h"
#include "P2_MWFrameRequest.h"
#include "P2_DrawIDPlugin.h"
#include "P2_DumpPlugin.h"
#include "P2_ScanlinePlugin.h"
#include "P2_StreamingProcessor.h"

using NSCam::v3::P2Common::UsageHint;
using NSCam::v3::pipeline::P2StreamingNode;

#define INVALID_OPEN_ID (-1)
#define P2S_MAX_SENSOR_SUPPORT 8

namespace P2 {

class P2StreamingNodeImp : virtual public NSCam::v3::pipeline::BaseNode,
                           virtual public P2StreamingNode {
 public:
  P2StreamingNodeImp(const P2StreamingNode::ePass2Type pass2Type,
                     const UsageHint& usageHint);
  virtual ~P2StreamingNodeImp();
  virtual NSCam::MERROR init(const IPipelineNode::InitParams& initParam);
  virtual NSCam::MERROR uninit();
  virtual NSCam::MERROR config(
      const P2StreamingNode::ConfigParams& configParam);
  virtual NSCam::MERROR queue(std::shared_ptr<IPipelineFrame> frame);
  virtual NSCam::MERROR kick();
  virtual NSCam::MERROR flush();
  virtual NSCam::MERROR flush(const std::shared_ptr<IPipelineFrame>& frame);

  virtual MINT32 getOpenId() const;
  virtual NodeId_T getNodeId() const;
  virtual char const* getNodeName() const;

 private:
  P2Type toP2Type(P2StreamingNode::ePass2Type pass2type,
                  const UsageHint& hint) const;
  P2UsageHint toP2UsageHint(const UsageHint& hint) const;

  MUINT32 generateFrameID();
  MBOOL parseInitParam(const ILog& log,
                       const IPipelineNode::InitParams& initParam);
  MBOOL parseConfigParam(const P2StreamingNode::ConfigParams& configParam);
  MVOID updateConfigInfo(const std::shared_ptr<P2InfoObj>& p2Info,
                         const std::shared_ptr<MWInfo>& mwInfo);
  MBOOL prepareFrameRequest(const ILog& log,
                            std::shared_ptr<P2FrameRequest>& param,
                            const std::shared_ptr<MWFrame>& frameHolder);

 private:
  static std::mutex sMutex;
  static std::condition_variable sCondition;
  static MBOOL sRunning[P2S_MAX_SENSOR_SUPPORT];

  std::mutex mMutex;
  enum P2StreamingNodeStatus { STATUS_IDLE, STATUS_READY };
  P2StreamingNodeStatus mStatus = STATUS_IDLE;
  IPipelineNode::NodeId_T mNodeID = NULL;
  NodeName_T mNodeName = "P2_StreamingNode";

  ILog mLog;
  std::shared_ptr<P2InfoObj> mP2Info;
  std::shared_ptr<MWInfo> mMWInfo;
  std::shared_ptr<P2InIDMap> mInIDMap;
  MUINT32 mFrameCount = 0;
  P2UsageHint mP2UsageHint;
  NSCam::Utils::FPSCounter mFPSCounter;

  std::shared_ptr<P2DumpPlugin> mDumpPlugin;
  std::shared_ptr<P2ScanlinePlugin> mScanlinePlugin;
  std::shared_ptr<P2DrawIDPlugin> mDrawIDPlugin;
  MBOOL mScanDebugEnable = MFALSE;
  MBOOL mDrawDebugEnable = MFALSE;

  StreamingProcessor mStreamingProcessor;
};

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_STREAMINGNODE_H_
