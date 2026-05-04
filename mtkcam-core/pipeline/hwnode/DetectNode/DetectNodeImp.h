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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef PIPELINE_HWNODE_DETECTNODE_DETECTNODEIMP_H_
#define PIPELINE_HWNODE_DETECTNODE_DETECTNODEIMP_H_

#include <mtkcam-interfaces/pipeline/hwnode/DetectNode.h>
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineNode.h>
#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <mtkcam-interfaces/def/CameraInfo.h>

#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>
#include <thread>

#include "mtkcam-core/aaahal/aaa_hal_ctrl/IHal3AFlowCtrl.h"
#include "pipeline/hwnode/DetectNode/processor/IDetectProcessor.h"
#include "pipeline/hwnode/BaseNode.h"

namespace NSCam {
namespace v3 {
namespace pipeline {

class DetectNodeImp : public BaseNode, public DetectNode {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IPipelineNode Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                    Operations.
  virtual MERROR init(InitParams const& rParams);

  virtual MERROR uninit();

  virtual MERROR flush();

  virtual MERROR flush(std::shared_ptr<IPipelineFrame> const& pFrame);

  virtual MERROR queue(std::shared_ptr<IPipelineFrame> pFrame);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Class member functions
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                    Operations.
  DetectNodeImp();

  virtual ~DetectNodeImp();

  virtual MERROR config(ConfigParams const& rParams);

  void earlyCallback(uint32_t frameNo, uint32_t feature);

  void callback(uint32_t frameNo, uint32_t feature);

  void partialCallback(uint32_t frameNo, IMetadata const* partialAppMeta);

 private:
  bool checkCallbackStatus(uint32_t frameNo);

  bool checkEarlyCallbackStatus(uint32_t frameNo);

  void unlockStreamBuffer(
    std::shared_ptr<IDetectFrame>& pDetectFrame, bool success);

  void markUserStatusOfAllStream(
    std::shared_ptr<IPipelineFrame>& pFrame,
    std::shared_ptr<IDetectFrame>& pDetectFrame,
    bool success);

  void markStatus(std::shared_ptr<IMetaStreamBuffer> streamBuffer,
    bool success);

  void markUserStatus(StreamId_T const streamId,
    IStreamBufferSet& rStreamBufferSet,
    std::shared_ptr<IMetaStreamBuffer> pStreamBuffer);

  void markUserStatus(StreamId_T const streamId,
    IStreamBufferSet& rStreamBufferSet,
    std::shared_ptr<IImageStreamBuffer> pStreamBuffer);

  void directDispatch(
    std::shared_ptr<IPipelineFrame>& pFrame,
    std::shared_ptr<IDetectFrame>& pDetectFrame);

  bool tryGetInputMetadata(
    std::shared_ptr<IPipelineFrame> pFrame,
    std::shared_ptr<IDetectFrame> pDetectFrame);

  bool tryGetOutputMetadata(
    std::shared_ptr<IPipelineFrame> pFrame,
    std::shared_ptr<IDetectFrame> pDetectFrame);

  bool tryGetOutputPhysicalMetadata(
    std::shared_ptr<IPipelineFrame> pFrame,
    std::shared_ptr<IDetectFrame> pDetectFrame);

  bool tryGetImage(
    std::shared_ptr<IPipelineFrame> pFrame,
    std::shared_ptr<IDetectFrame> pDetectFrame);

  bool tryGetAITrackingYuv(
    std::shared_ptr<IPipelineFrame> pFrame,
    std::shared_ptr<IDetectFrame> pDetectFrame);

  void prepareFrame(
    std::shared_ptr<IPipelineFrame> pFrame,
    std::shared_ptr<IDetectFrame> detectFrame);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Class member variables.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  bool mInited;
  bool mIsEarlyCallback;
  bool mIsRealTime;
  bool mIsTrackingAF;
  std::thread::id mConstructThreadId;
  //
  uint32_t mFeatures;
  CameraInfoMapT mCameraInfoMap;
  typedef std::pair<std::shared_ptr<IPipelineFrame>,
                    std::shared_ptr<IDetectFrame>> FramePair;
  std::unordered_map<uint32_t, FramePair> mFrameMap;
  mutable std::mutex mFrameMapLock;
  mutable std::mutex mCallbackStatusLock;
  std::unordered_map<int, uint32_t> mCallbackStatus;
  mutable std::mutex mEarlyCallbackStatusLock;
  std::unordered_map<int, uint32_t> mEarlyCallbackStatus;

  // Stream info in config stage
  std::shared_ptr<IMetaStreamInfo> mpOutAppMetaStreamInfo;
  std::shared_ptr<IMetaStreamInfo> mpOutPhysicalMetaStreamInfo;
  std::shared_ptr<IMetaStreamInfo> mpInAppMetaStreamInfo;
  std::shared_ptr<IMetaStreamInfo> mpInHalMetaStreamInfo;
  std::shared_ptr<IImageStreamInfo> mpInImageStreamInfo;
  std::shared_ptr<IImageStreamInfo> mpInAITrackingYuvStreamInfo;

  std::vector<std::shared_ptr<IDetectProcessor>> mDetectProcessors;
};

};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_DETECTNODE_DETECTNODEIMP_H_
