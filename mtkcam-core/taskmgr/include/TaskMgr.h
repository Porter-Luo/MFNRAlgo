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

#ifndef TASKMGR_INCLUDE_TASKMGR_H_
#define TASKMGR_INCLUDE_TASKMGR_H_

#include <mtkcam-interfaces/taskmgr/CentralTaskMgr.h>
#include <mtkcam-interfaces/perfCtrl/Cam3PerfCtrl.h>

#include <include/TaskHandle.h>

#include <condition_variable>
#include <functional>
#include <utility>
#include <thread>
#include <vector>
#include <atomic>
#include <memory>
#include <mutex>

#define MAX_GROUP_SIZE 5

namespace NSCam {
namespace CTM {  // central task manager

class TaskMgr {
 public:
  static std::shared_ptr<TaskMgr> getInstance();
  static void postTask(std::shared_ptr<TaskHandleImpl> &handle, uint32_t gid);
  static uint32_t queryGID(int affinity);

  TaskMgr();
  ~TaskMgr();

 private:
  static void getGroupConfig(std::vector<std::pair<uint32_t, uint32_t>>& cfg);

 private:
  void threadLoop(uint32_t gid, uint32_t id, int32_t affinity);
  void _postTask(std::shared_ptr<TaskHandleImpl> &handle, uint32_t gid);
  uint32_t _queryGID(int affinity);

 private:
  void setThreadAffinity(int32_t affinity);
  void setThreadPriority();

 private:  // define struct Queue
  struct Queue {
    struct Task {
      Task *next_;
      std::shared_ptr<TaskHandleImpl> handle_;
      explicit Task(std::shared_ptr<TaskHandleImpl> &handle)
       : next_(nullptr)
       , handle_(handle) {}
    };

    uint32_t postTask(std::shared_ptr<TaskHandleImpl> &handle);
    uint32_t drainOneTask(std::shared_ptr<TaskHandleImpl> &handle);
    void release();
    inline uint32_t size() {return size_.load(std::memory_order_relaxed);}
    inline bool empty() {return (size_.load(std::memory_order_relaxed) == 0);}

    std::mutex lock_;
    Task *head_ = nullptr;
    Task *tail_ = nullptr;
    std::atomic<uint32_t> size_ = {0};
  };

 private:
  struct TaskGroup {
    uint32_t gid_ = 0xFFFFFFFF;
    uint32_t thread_cnt_ = 0;
    int32_t affinity_ = -1;

    std::vector<std::thread> threads_;
    std::atomic<int> active_thread_cnt_ = {0};

    struct Queue queue_[kTypePriorityNum] = {};

    std::condition_variable_any mgr_cv_;
    std::mutex mgr_lock_;

    void init(uint32_t gid, uint32_t thread_cnt,
              int32_t affinity, TaskMgr* mgr);

    std::vector<std::unique_ptr<NSCamFeature::NSCamPerfCtrl::PerfOperator>>
      perf_operators;
  };

  friend struct TaskGroup;

 private:
  struct TaskGroup groups_[MAX_GROUP_SIZE];
  uint32_t group_size_ = 0;
  uint32_t thread_cnt_ = 0;
};

};  // namespace CTM
};  // namespace NSCam

#endif  // TASKMGR_INCLUDE_TASKMGR_H_
