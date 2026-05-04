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

#ifndef TASKMGR_INCLUDE_TASKQUEUE_H_
#define TASKMGR_INCLUDE_TASKQUEUE_H_

#include <mtkcam-interfaces/taskmgr/CentralTaskMgr.h>

#include <include/TaskHandle.h>

#include <memory>
#include <string>
#include <utility>
#include <deque>
#include <mutex>

namespace NSCam {
namespace CTM {  // central task manager

class BaseQueue : public TaskQueue {
 public:
  explicit BaseQueue(const struct CentralTaskMgr::QueueParam &param);
  inline const std::string& name() {return name_;}
  inline int32_t affinity() {return affinity_;}
  inline int32_t gid() {return gid_;}

 public:
  virtual void invoke(std::shared_ptr<TaskHandleImpl> &handle) = 0;

 protected:
  std::string name_;
  enum TaskQueueType type_;
  int32_t affinity_;
  uint32_t gid_;
};

class ConcurrentTaskQueue : public BaseQueue {
 public:
  inline enum TaskQueueType type() {return kGlobalConcurrent;}

 public:
  void invoke(std::shared_ptr<TaskHandleImpl> &handle);

 public:
  explicit ConcurrentTaskQueue(
          const struct CentralTaskMgr::QueueParam &param);
  ~ConcurrentTaskQueue();
};

class SerialTaskQueue : public BaseQueue {
 public:
  inline enum TaskQueueType type() {return kGlobalSerial;}

 public:
  void invoke(std::shared_ptr<TaskHandleImpl> &handle);
  void asyncPost(std::shared_ptr<TaskHandleImpl> &handle);

 public:
  explicit SerialTaskQueue(
          const struct CentralTaskMgr::QueueParam &param);
  ~SerialTaskQueue();

 private:
  std::mutex lock_;
  std::shared_ptr<TaskHandleImpl> tail_;
  std::shared_ptr<TaskHandleImpl> running_;
};

};  // namespace CTM
};  // namespace NSCam

#endif  // TASKMGR_INCLUDE_TASKQUEUE_H_
