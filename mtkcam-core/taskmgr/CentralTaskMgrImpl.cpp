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

#define LOG_TAG "CentralTaskMgr"

#include <mtkcam-core/utils/Compiler.h>

#include <include/TaskHandle.h>
#include <include/TaskQueue.h>
#include <include/TaskMgr.h>
#include <include/log.h>

#include <memory>

// using

namespace NSCam {
namespace CTM {

// factory of CTM::TaskQueue
std::shared_ptr<TaskQueue>
CentralTaskMgr::createQueue(const struct QueueParam &param) {
  if (param.type == kGlobalConcurrent) {
    return std::make_shared<ConcurrentTaskQueue>(param);
  } else if (param.type == kGlobalSerial) {
    return std::make_shared<SerialTaskQueue>(param);
  }

  CTMLogF("no support queue type:%u", param.type);

  return nullptr;
}

// asyncPost
std::shared_ptr<TaskHandle> CentralTaskMgr::
_asyncPost(std::shared_ptr<TaskQueue>& queue, uint32_t priority,
        std::unique_ptr<std::function<void()>> &func) {
  if (UNLIKELY(queue == nullptr)) {
    CTMLogF("invalid queue");
    return nullptr;
  }

  if (UNLIKELY(priority >= kTypePriorityNum)) {
    CTMLogF("invalid priority");
    return nullptr;
  }

  if (UNLIKELY(func == nullptr)) {
    CTMLogF("function is nullptr");
    return nullptr;
  }

  auto handle = std::make_shared<TaskHandleImpl>(queue, func, priority);
  if (UNLIKELY(handle == nullptr)) {
    CTMLogF("fail to allocate memory");
    return nullptr;
  }

  if (queue->type() == kGlobalSerial) {
    auto q = reinterpret_cast<SerialTaskQueue*>(queue.get());
    q->asyncPost(handle);
  } else {
    auto q = reinterpret_cast<ConcurrentTaskQueue*>(queue.get());
    TaskMgr::postTask(handle, q->gid());
  }

  return handle;
}

};  // namespace CTM
};  // namespace NSCam
