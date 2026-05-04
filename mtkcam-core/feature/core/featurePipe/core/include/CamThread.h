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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_CAMTHREAD_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_CAMTHREAD_H_

#include <mtkcam-interfaces/utils/debug/IPrinter.h>
#include <mtkcam-interfaces/def/PriorityDefs.h>

#include <sched.h>
#include <queue>
#include <thread>
#include <vector>
#include <memory>
#include <string>
#include <deque>

#include "MtkHeader.h"
// #include <mtkcam-interfaces/common.h>
#include "WaitQueue.h"
#define DEFAULT_CAMTHREAD_PRIORITY NICE_PRIORITY_FOREGROUND

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class CamThread : private WaitHub {
 public:
  explicit CamThread(const char* name);
  CamThread(const char* name, MUINT32 policy, MUINT32 priority);
  virtual ~CamThread();
  MBOOL setName(const char* name);
  virtual const char* getName() const = 0;

 public:
  MBOOL startThread();
  MBOOL stopThread();

  MVOID triggerDryRun();
  MBOOL insertCB(const std::shared_ptr<NotifyCB>& cb);
  MBOOL insertIdleCB(const std::shared_ptr<NotifyCB>& cb);
  MBOOL registerStatusCB(const std::shared_ptr<StatusCB>& cb);
  MBOOL waitIdle();

  MVOID incExtThreadDependency();
  MVOID decExtThreadDependency();
  MINT32 getExtThreadDependency();

  MVOID dumpCamThreadInfo(IPrinter& printer) const;
  virtual MVOID dumpAdditionalInfo(IPrinter &printer) const;

 public:
  virtual MBOOL onThreadLoop() = 0;
  virtual MBOOL onThreadStart() = 0;
  virtual MBOOL onThreadStop() = 0;

 public:  // WaitHub member
  using WaitHub::addWaitQueue;
  using WaitHub::dumpWaitQueueInfo;
  using WaitHub::flushQueues;
  using WaitHub::peakAllQueue;
  using WaitHub::peakAnyQueue;
  using WaitHub::peakCondition;
  using WaitHub::registerEnqueCB;
  using WaitHub::setTimeoutMS;
  using WaitHub::signalEnque;
  using WaitHub::waitAllQueue;
  using WaitHub::waitAllQueueSync;
  using WaitHub::waitAnyQueue;
  using WaitHub::waitCondition;

 private:
  MBOOL tryProcessStop(MUINT32 signal);
  MBOOL tryProcessCB(MUINT32 signal);
  MBOOL tryProcessIdleCB(MUINT32 signal);
  MBOOL tryProcessStatusCB(MUINT32 signal);

 private:  // android::Thread member
  class CamThreadHandle {
   public:
    explicit CamThreadHandle(CamThread* parent);
    virtual ~CamThreadHandle();
    bool readyToRun();
    bool threadLoop();
    void threadEntry();
    void run(const char* name);
    bool join();

   private:
    CamThread* mParent;
    MBOOL mIsFirst;
    std::thread mThread;
    std::string mThreadName;
  };

 private:
  mutable std::mutex mThreadMutex;
  std::shared_ptr<CamThreadHandle> mHandle;
  MUINT32 mPolicy;
  MUINT32 mPriority;
  std::deque<std::shared_ptr<NotifyCB> > mCB;
  std::deque<std::shared_ptr<NotifyCB> > mIdleCB;
  std::shared_ptr<StatusCB> mStatusCB;
  MINT32 mExtThreadDependency;
};  // class CamThread

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_CAMTHREAD_H_
