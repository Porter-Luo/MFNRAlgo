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

#ifndef HW_IMGSTREAM_SRC_MAIN_1_0_SUBDEVEVENTOBSERVER_H_
#define HW_IMGSTREAM_SRC_MAIN_1_0_SUBDEVEVENTOBSERVER_H_

#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>

#include "IEventObserver.h"
#include "SceneEvent.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
// The type of handler map for VIDIOC_DQEVENT
using DQEventHandlerMapT =
    std::unordered_map<uint32_t, std::function<void(const SceneEvent&)>>;


/******************************************************************************
 *
 ******************************************************************************/
class SubdevEventObserver : public IEventObserver {
 public:
  using DQEventFuncT = std::function<int(SceneEvent&)>;
  struct CtorParams {
    int fd;
    std::shared_ptr<IEventMonitor> eventMonitor;
    const DQEventHandlerMapT* eventHandlerMap;
    DQEventFuncT dequeEvent;
  };

 private:
  const std::string             mName;
  const int                     mEventFD = -1;
  const int                     mEventType = EPOLLIN | EPOLLPRI;
  std::shared_ptr<IEventMonitor>mEventMonitor;
  const DQEventHandlerMapT&     mEventHandlerMap;
  const DQEventFuncT            mDequeEvent;

 public:
  explicit      SubdevEventObserver(const CtorParams& params);
                ~SubdevEventObserver();

 public:
  virtual auto  getEventName() const -> const std::string& { return mName; }
  virtual int   getEventFD() const { return mEventFD; }
  virtual int   getEventType() const { return mEventType; }
  virtual void  onEvent(const OnEvent&);
};

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_MAIN_1_0_SUBDEVEVENTOBSERVER_H_
