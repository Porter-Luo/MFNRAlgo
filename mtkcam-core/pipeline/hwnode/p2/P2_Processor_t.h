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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef PIPELINE_HWNODE_P2_P2_PROCESSOR_T_H_
#define PIPELINE_HWNODE_P2_P2_PROCESSOR_T_H_

#include <memory>
#include <queue>
#include <string>
#include <thread>

#include "P2_Header.h"

namespace P2 {

template <typename Init_T, typename Config_T, typename Enque_T>
class Processor {
 public:
  explicit Processor(const std::string& name);
  Processor(const std::string& name, MINT32 policy, MINT32 priority);
  virtual ~Processor();
  const char* getName() const;
  MBOOL setEnable(MBOOL enable);
  MBOOL isEnabled() const;
  MBOOL setNeedThread(MBOOL isThreadNeed);
  MVOID setThreadPolicy(MINT32 policy);
  MVOID setThreadPriority(MINT32 priority);
  MVOID setIdleWaitMS(MUINT32 msec);
  MBOOL init(const Init_T& param);
  MVOID uninit();
  MBOOL config(const Config_T& param);
  MBOOL enque(const Enque_T& param);
  MBOOL lockFreeEnque(const Enque_T& param);
  MVOID flush();
  MVOID notifyFlush();
  MVOID waitFlush();
  std::string getStatus();

 protected:
  virtual MBOOL onInit(const Init_T& param) = 0;
  virtual MVOID onUninit() = 0;
  virtual MVOID onThreadStart() = 0;
  virtual MVOID onThreadStop() = 0;
  virtual MBOOL onConfig(const Config_T& param) = 0;
  virtual MBOOL onEnque(const Enque_T& param) = 0;
  virtual MVOID onNotifyFlush() = 0;
  virtual MVOID onWaitFlush() = 0;
  virtual MVOID onIdle() {}  // It will NOT be called if mNeedThread is false.
  virtual std::string onGetStatus() { return std::string(); }

 private:
  class ProcessThread {
   public:
    ProcessThread(Processor* parent, MBOOL needThread);
    virtual ~ProcessThread();
    bool readyToRun();
    bool threadLoop();
    void threadEntry();
    void run(const char* name);
    bool join();

    MVOID enque(const Enque_T& param);
    MVOID lockFreeEnque(const Enque_T& param);
    MVOID flush();
    MVOID stop();

   private:
    enum WaitResult { WAIT_OK, WAIT_ERROR, WAIT_IDLE, WAIT_EXIT };
    WaitResult waitEnqueParam(Enque_T& param);

   private:
    Processor* mParent;
    const std::string mName;
    int64_t mIdleWaitTime;
    std::mutex mMutex;
    std::condition_variable mCondition;
    MBOOL mStop;
    MBOOL mIdle;
    MBOOL mNeedThread;
    std::queue<Enque_T> mQueue;
    std::thread mThread;
    std::string mThreadName;
  };

 private:
  mutable std::mutex mThreadMutex;
  std::mutex mProcessorMutex;
  std::shared_ptr<ProcessThread> mThread;
  const std::string mName;
  MINT32 mThreadPolicy;
  MINT32 mThreadPriority;
  MBOOL mEnable;
  MUINT32 mIdleWaitMS;
  MBOOL mNeedThread;
};

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_PROCESSOR_T_H_
