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

#ifndef HW_AOV_INC_SYS_EVENTMONITOR_H_
#define HW_AOV_INC_SYS_EVENTMONITOR_H_

#include <string>

#include "UserCookie.h"
#include "SystemCall.h"

class EventMonitor;

class EventObserver {
 public:
  static constexpr int EVENT_EXCEPT = EPOLLPRI | EPOLLERR;
  static constexpr int EVENT_READ = EPOLLIN;
  static constexpr int EVENT_WRITE = EPOLLOUT;

  static constexpr int NOTIFY_COMPLETED = 0;
  static constexpr int NOTIFY_POLL_ERROR = 1;
  static constexpr int NOTIFY_TIMEOUT = 2;

  EventObserver()
    : cookie_(nullptr)  {}

  virtual ~EventObserver() {}

  virtual int setCookie(UserCookie *cookie) {
    cookie_ = cookie;
    return 0;
  }

  virtual UserCookie* getCookie() {
    return cookie_;
  }

  virtual int setMonitor(EventMonitor* monitor) = 0;

  virtual const std::string& getEventName() = 0;

  virtual int getEventFD() = 0;

  virtual int getEventType() = 0;

  virtual void notifyEvent(int status, int trace = 0) = 0;

 protected:
  UserCookie *cookie_;
};

class EventMonitor {
 public:
  enum EventType {
    TERMINATE = 1,
    REQX_DONE = 2
  };

  EventMonitor() {}

  virtual ~EventMonitor() {}

  virtual void attach(EventObserver& observer, int RequestFD = -1) = 0;

  virtual void detach(EventObserver& observer, int RequestFD = -1) = 0;

  virtual int waitEvent() = 0;

  virtual int notifyEvent(EventType event, int param = -1) = 0;
};

#endif  // HW_AOV_INC_SYS_EVENTMONITOR_H_
