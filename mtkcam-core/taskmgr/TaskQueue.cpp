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

#define LOG_TAG "TaskQueue"

#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>

#include <include/TaskQueue.h>
#include <include/TaskMgr.h>
#include <include/log.h>

#include <memory>
#include <mutex>

// using
using std::lock_guard;
using std::shared_ptr;
using std::function;
using std::mutex;

namespace NSCam {
namespace CTM {  // central task manager

BaseQueue::BaseQueue(const struct CentralTaskMgr::QueueParam &param) {
  name_ = param.name;
  type_ = param.type;
  affinity_ = mtkcam_perfctrl_query_affinity(name_.c_str());
  gid_ = TaskMgr::queryGID(affinity_);

  CTMLogI("%s create %s queue with affinity:0x%02x", name_.c_str(),
          ((type_ == kGlobalSerial) ? "serial" : "concurrent"), affinity_);
}

ConcurrentTaskQueue::ConcurrentTaskQueue(
        const struct CentralTaskMgr::QueueParam &param)
  : BaseQueue(param) {
}

ConcurrentTaskQueue::~ConcurrentTaskQueue() {
}

void ConcurrentTaskQueue::invoke(std::shared_ptr<TaskHandleImpl> &handle) {
  // run function
  {
    auto f = handle->func_.get();
    auto name = name_.c_str();
    CTMLogD("%s concurrent execute task %p", name, f);
    CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
            "%s concurrent execute task %p", name, f);
    (*f)();
    CAM_ULOGM_DTAG_END();
  }

  // free func to release resource
  handle->func_ = nullptr;
}

SerialTaskQueue::SerialTaskQueue(
        const struct CentralTaskMgr::QueueParam &param)
  : BaseQueue(param) {
}

SerialTaskQueue::~SerialTaskQueue() {
}

void SerialTaskQueue::invoke(std::shared_ptr<TaskHandleImpl> &handle) {
  // run function
  {
    auto f = handle->func_.get();
    auto name = name_.c_str();
    CTMLogD("%s serial execute task %p", name, f);
    CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
            "%s serial execute task %p", name, f);
    (*f)();
    CAM_ULOGM_DTAG_END();
  }

  // free func to release resource
  handle->func_ = nullptr;

  // try to postTask into TaskMgr if not empty
  bool need_post = false;
  {
    lock_guard<mutex> l(lock_);

    if (running_->next_task_) {
      // Set running_ to next task. If running_ is equal to tail_, means
      // running_ is the only job in the queue. Set tail_ into nullptr.
      running_ =  running_->next_task_;
      if (running_ == tail_) {
        tail_ = nullptr;
      }
      need_post = true;
    } else {
      running_ = nullptr;
    }
  }

  if (need_post) {
    TaskMgr::postTask(running_, gid_);
  }
}

void SerialTaskQueue::
asyncPost(shared_ptr<TaskHandleImpl> &handle) {
  bool deferred = false;
  bool need_post = false;

  {
    lock_guard<mutex> l(lock_);
    if (!running_) {
      running_ = handle;
      need_post = true;
    } else {
      if (tail_ == nullptr) {
        running_->next_task_ = handle;
      } else {
        tail_->next_task_ = handle;
      }
      tail_ = handle;
      deferred = true;
    }
  }

  if (deferred) {
    CTMLogD("defer post task %p into serial queue %s",
            handle->func_.get(), name_.c_str());
  }

  if (need_post) {
    TaskMgr::postTask(running_, gid_);
  }
}

};  // namespace CTM
};  // namespace NSCam
