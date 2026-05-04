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

#define LOG_TAG "BaseDetectProcessor"

#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <memory>
#include <list>

#include "pipeline/hwnode/DetectNode/processor/BaseDetectProcessor.h"

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGCAT(fmt, arg...) CAM_ULOGMD("[CAT][FD] " fmt, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_NODE);


namespace NSCam {
namespace v3 {
namespace pipeline {

void BaseDetectProcessor::init(IDetectInitParams const& param) {
  mOpenId = param.openId;
  mCameraInfoMap = param.cameraInfoMap;

  mWorkingThread =
    std::thread(&BaseDetectProcessor::mainThreadLoop, this);
}

void BaseDetectProcessor::flush() {
  MY_LOGI("[Sensor: %d] +", mOpenId);
  std::lock_guard<std::mutex> _l(mRequestQueueLock);
  mRequestQueue.clear();
  MY_LOGI("[Sensor: %d] -", mOpenId);
}

void BaseDetectProcessor::uninit() {
  CAM_ULOGM_FUNCLIFE();
  flush();
  // Request working thread to exit
  requestExit();

  MY_LOGI("[Sensor: %d] wait thread exit +", mOpenId);
  if (mWorkingThread.joinable()) {
    mWorkingThread.join();
  }
  MY_LOGI("[Sensor: %d] wait thread exit -", mOpenId);
}

void BaseDetectProcessor::queue(std::shared_ptr<IDetectFrame> pFrame) {
  std::lock_guard<std::mutex> _l(mRequestQueueLock);

  //  Make sure the request with a smaller frame number has a higher priority.
  std::list<std::shared_ptr<IDetectFrame>>::iterator it = mRequestQueue.end();
  for (; it != mRequestQueue.begin();) {
    --it;
    if (0 <= (MINT32)(pFrame->frameNo - (*it)->frameNo)) {
      ++it;  // insert(): insert before the current node
      break;
    }
  }
  mRequestQueue.insert(it, pFrame);
  mRequestQueueCond.notify_all();
}

void BaseDetectProcessor::mainThreadLoop(BaseDetectProcessor* processor) {
  if (processor == nullptr) {
    MY_LOGF("mainThreadLoop cannot get Processor object");
    return;
  }
  processor->readyToRun();
  std::shared_ptr<IDetectFrame> pFrame = nullptr;
  while (!processor->isUninit()) {
    processor->onDequeRequest(pFrame);
    if (pFrame != nullptr) {
      processor->onProcessFrame(pFrame);
    }
    pFrame = nullptr;
  }
  MY_LOGI("Processor exit threadloop");
}

void BaseDetectProcessor::onDequeRequest(
  std::shared_ptr<IDetectFrame>& rpFrame) {
  std::unique_lock<std::mutex> _l(mRequestQueueLock);
  int doFeatureThreshold = 3; /*Control if skipping feature*/

  if (mRequestQueue.size() == 0) {
    mQueueState = QueueState::EMPTY;
  } else if (mRequestQueue.size() > 0 &&
             mRequestQueue.size() <= doFeatureThreshold) {
    mQueueState = QueueState::NORMAL;
  } else {mQueueState = QueueState::BUSY;}

  if (mQueueState == QueueState::EMPTY && !isUninit()) {
    // wait for the new request if not going to uninit
    mRequestQueueCond.wait(_l);
    mQueueState = QueueState::NORMAL;
  }

  if (isUninit()) {
      return;
  }

  MY_LOGD_IF(mLogLevel, "Request queue size: %lu", mRequestQueue.size());
  if (mRequestQueue.size() > 0) {
    rpFrame = *mRequestQueue.begin();
    mRequestQueue.erase(mRequestQueue.begin());
  } else {
    MY_LOGE("Unexpected empty request queue, please check");
  }
}

void BaseDetectProcessor::readyToRun() {
  //
  // mi4ThreadId = ::gettid();
  //  thread policy & priority
  //  Notes:
  //      Even if pthread_create() with SCHED_OTHER policy, a newly-created
  //      thread may inherit the non-SCHED_OTHER policy & priority of the thread
  //      creator. And thus, we must set the expected policy & priority after a
  //      thread creation.
  // MY_LOGW("Not Implement !!! Need set thread priority & policy");

  int policy = SCHED_OTHER;
  int const priority = 0;
  struct sched_param sched_p;

  pthread_getschedparam(mWorkingThread.native_handle(), &policy, &sched_p);
  sched_p.sched_priority = priority;  //  Note: "priority" is nice value
  pthread_setschedparam(mWorkingThread.native_handle(), policy, &sched_p);

  MY_LOGD("Tid: %d, policy: %d, priority: 0x%08x", ::gettid(),
          ::sched_getscheduler(0), sched_p.sched_priority);
}

void BaseDetectProcessor::requestExit() {
  std::lock_guard<std::mutex> _l(mRequestQueueLock);
  mIsUninit = true;
  mRequestQueueCond.notify_all();
}

BaseDetectProcessor::BaseDetectProcessor()
  : mIsUninit(false),
    mQueueState(QueueState::EMPTY),
    mOpenId(0) {
}

BaseDetectProcessor::~BaseDetectProcessor() {}

}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam
