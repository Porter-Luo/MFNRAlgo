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

#ifndef PIPELINE_HWNODE_DETECTNODE_PROCESSOR_BASEDETECTPROCESSOR_H_
#define PIPELINE_HWNODE_DETECTNODE_PROCESSOR_BASEDETECTPROCESSOR_H_

#include <memory>
#include <thread>
#include <list>
#include <atomic>

#include "pipeline/hwnode/DetectNode/processor/IDetectProcessor.h"

namespace NSCam {
namespace v3 {
namespace pipeline {

/**
 * BaseDetectProcessor provides basic functions, such as queue/deque
 * mechanism. We encapsulate requests and working thread management
 * in the base processor. Let the concrete implementation can focus
 * on the realization of the algorithm.
 */
class BaseDetectProcessor : public IDetectProcessor {
 public:
  BaseDetectProcessor();
  virtual ~BaseDetectProcessor();

/*******************************************************************
 *          IDetectProcessor Interface
 *******************************************************************/
 public:
  virtual void init(IDetectInitParams const& params);
  virtual void config(IDetectConfigParams const& params) = 0;
  virtual void flush();
  virtual void uninit();
  virtual void queue(std::shared_ptr<IDetectFrame> pFrame);

 protected:
  virtual void onDequeRequest(std::shared_ptr<IDetectFrame>& rpFrame);
  /**
   * Each concrete processor should implement its own processing function.
   */
  virtual void onProcessFrame(std::shared_ptr<IDetectFrame> pFrame) = 0;

/*******************************************************************
 *          Class Functions
 *******************************************************************/
 public:
  static void mainThreadLoop(BaseDetectProcessor* pProcessor);
  /**
   * Setting thread policy and priority.
   */
  void readyToRun();
  /**
   * Request working thread to exit.
   */
  void requestExit();

  bool isUninit() { return mIsUninit; }

  enum class QueueState {
    BUSY,
    NORMAL,
    EMPTY
  };

/*******************************************************************
 *          Class Members
 *******************************************************************/
 protected:
  // init
  int32_t mOpenId;
  CameraInfoMapT mCameraInfoMap;
  std::thread mWorkingThread;
  // request
  std::list<std::shared_ptr<IDetectFrame>> mRequestQueue;
  std::mutex mRequestQueueLock;
  std::condition_variable mRequestQueueCond;
  QueueState mQueueState = QueueState::EMPTY;
  // uninit
  std::atomic<bool> mIsUninit;
  std::mutex mUninitLock;
  std::condition_variable mUninitCond;
  // log level
  int32_t mLogLevel = 0;
};

}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam

#endif  // PIPELINE_HWNODE_DETECTNODE_PROCESSOR_BASEDETECTPROCESSOR_H_
