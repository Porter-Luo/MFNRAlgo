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

#include <algorithm>
#include <memory>

#include "DataQueue.h"

#include "DebugControl.h"
#define PIPE_TRACE TRACE_DATAQUEUE_HUB
#define PIPE_CLASS_TAG "DataQueueHub"
#include "../include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_COMMON);


namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

DataQueueHub::DataQueueHub(const char* name, uint32_t depth) {
  auto ret = snprintf(mName, sizeof(mName), "%s",
          (name != nullptr) ? name : "NA");
  MY_LOGE_IF((ret < 0), "wait hub snprintf fail");
  mDepth = depth;
  mDataReadyCnt.resize(mDepth);
}

DataQueueHub::~DataQueueHub() {
}

void DataQueueHub::setDepth(uint32_t depth) {
  mDepth = depth;
  mDataReadyCnt.resize(mDepth);
  TRACE_N_FUNC(mName, "reset dataQueue depth to %u", mDepth);
}

void DataQueueHub::addDataQueue(IDataQueue* queue,
        const enum IDataQueue::DataQueueType type) {
  TRACE_N_FUNC_ENTER(mName);
  std::unique_lock<std::mutex> lock(mLock);
  if (queue) {
    queue->init(this, type);
    if (type == IDataQueue::kExternalDataQueue) {
      mExtDataQueues.push_back(queue);
      mExtQueueNum++;
    } else {
      mWorkDataQueues.push_back(queue);
    }
  }
  TRACE_N_FUNC_EXIT(mName);
}

void DataQueueHub::freeDataQueue(uint32_t index) {
  TRACE_N_FUNC(mName, "free slot:%u", index);
  index %= mDepth;
  {
    std::unique_lock<std::mutex> lock(mLock);
    for (auto&& q : mExtDataQueues) {
      q->free(index);
    }
    for (auto&& q : mWorkDataQueues) {
      q->free(index);
    }
    mDataReadyCnt[index] = 0;
    checkSyncLocked();
  }
  TRACE_N_FUNC_EXIT(mName);
}

void DataQueueHub::notifyEnque(uint32_t index) {
  TRACE_N_FUNC(mName, "enque slot:%u", index);
  bool needProc = false;
  {
    std::unique_lock<std::mutex> lock(mLock);
    ++mDataReadyCnt[index];
    if (mDataReadyCnt[index] == mExtQueueNum) {
      needProc = true;
    }
    checkSyncLocked();
  }
  if (needProc) {
    processEnque(index);
  }
  TRACE_N_FUNC_EXIT(mName);
}

void DataQueueHub::registerSyncCB(const std::shared_ptr<StatusCB>& cb) {
  TRACE_N_FUNC_ENTER(mName);
  std::unique_lock<std::mutex> lock(mLock);
  mSyncCb = cb;
  checkSyncLocked();
  TRACE_N_FUNC_EXIT(mName);
}

void DataQueueHub::checkSyncLocked() {
  TRACE_N_FUNC_ENTER(mName);
  if (!mSyncCb) {
    return;
  }
  bool empty = true;
  for (auto& ready : mDataReadyCnt) {
    if (ready) {
      empty = false;
      break;
    }
  }
  mSyncCb->onUpdate(empty);
  TRACE_N_FUNC_EXIT(mName);
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
