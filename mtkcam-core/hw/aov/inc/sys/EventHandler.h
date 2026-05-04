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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef HW_AOV_INC_SYS_EVENTHANDLER_H_
#define HW_AOV_INC_SYS_EVENTHANDLER_H_

#include <unordered_map>
#include <string>
#include <utility>

#include "EventMonitor.h"
#include "ThreadPool.h"
#include "SystemLog.h"

class EventHandler {
 public:
  EventHandler()
    : thread_(ThreadPool::getInstance())  {}

  ~EventHandler() {}

  int initHandler(int64_t ID, EventMonitor& monitor) {
    thread_.initPool();

    lock_.lock();
    if (monitors_.find(ID) == monitors_.end()) {
      std::future<int> result = thread_.addTask(this,
        &EventHandler::processEvent, std::ref(monitor));
      monitors_[ID] = std::make_pair(&monitor, std::move(result));
      lock_.unlock();
    } else {
      lock_.unlock();
      LOG_INF("Invalid redundant user ID: %ld", ID);
    }

    return 0;
  }

  int deInitHandler(int64_t ID) {
    lock_.lock();
    auto itor = monitors_.find(ID);
    if (itor != monitors_.end()) {
      // Notify stop condition
      itor->second.first->notifyEvent(EventMonitor::TERMINATE);

      // Wait task finish
      itor->second.second.get();

      monitors_.erase(itor);
      lock_.unlock();
    } else {
      lock_.unlock();
      LOG_INF("failed to find user ID: %ld", ID);
    }

    thread_.deInitPool();

    return 0;
  }

 private:
  int processEvent(EventMonitor &monitor) {
    do {
      LOG_INF("processEvent(%p)+", &monitor);
      int ret = monitor.waitEvent();
      LOG_INF("processEvent(%p)-", &monitor);
      if (ret && (ret != -ETIME)) {
        break;
      } else if (ret == 0) {
        break;
      }
    } while (true);

    return 0;
  }

  ThreadPool& thread_;
  std::mutex lock_;
  std::unordered_map<int64_t,
    std::pair<EventMonitor*, std::future<int>>> monitors_;
};

#endif  // HW_AOV_INC_SYS_EVENTHANDLER_H_
