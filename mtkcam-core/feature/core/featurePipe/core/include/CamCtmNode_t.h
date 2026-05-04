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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_CAMCTMNODE_T_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_CAMCTMNODE_T_H_

#include <mtkcam-interfaces/taskmgr/CentralTaskMgr.h>
#include <mtkcam-interfaces/utils/debug/IPrinter.h>

#include "CamNode.h"
#include "DataQueue.h"
#include "SyncUtil.h"

#include <mutex>
#include <memory>
#include <string>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

#define CTM_NODE_SERIAL_POST(FUNC, ARGS...)          \
  do {                                               \
    NSCam::CTM::CentralTaskMgr::asyncPost(           \
      mSerialQ, [=](){                               \
            this->FUNC(ARGS);                        \
      });                                            \
  } while (0)

#define CTM_NODE_SERIAL_POST_WITH_QUEUE(FUNC, QUEUE, ARGS...)          \
  do {                                                                 \
    NSCam::CTM::CentralTaskMgr::asyncPost(                             \
      QUEUE, [=](){                                                    \
            this->FUNC(ARGS);                                          \
      });                                                              \
  } while (0)


#define CTM_NODE_SERIAL_POST_BLOCKING(FUNC, ARGS...)                  \
  do {                                                                \
    auto handle = NSCam::CTM::CentralTaskMgr::asyncPost(              \
      mSerialQ,                                                       \
      NSCam::CTM::kTypePriorityDefault | NSCam::CTM::kTypeNeedFuture, \
      [=](){                                                          \
        this->FUNC(ARGS);                                             \
      });                                                             \
    handle->get_future().wait();                                      \
  } while (0)

template <typename Handler_T>
class CamCtmNode : public CamNode<Handler_T>, public DataQueueHub {
 public:
  explicit CamCtmNode(const char* name);
  virtual ~CamCtmNode();

 public:  // CamNode members for child class
  virtual MBOOL onInit() = 0;
  virtual MBOOL onUninit() = 0;

 public:  // CamCtmNode members for child class
  virtual MBOOL onNodeStart() = 0;
  virtual MBOOL onNodeStop() = 0;
  virtual MVOID onFlush() {}  // TODO(MTK) empty function

 protected:  // DataQueueHub member for child class
  virtual void processEnque(uint32_t index) = 0;

 private:
  virtual MBOOL onStart();
  MBOOL onStop() override;

 public:  // member of CamCtmNode
  MVOID registerSyncCB(const std::shared_ptr<CountDownLatch>& cb);
  // TODO(MTK) empty flush function
  MVOID flush(const std::shared_ptr<NotifyCB>& cb) {}
  virtual MVOID dumpAdditionalInfo(IPrinter &printer) const {}
  virtual MVOID dumpCamThreadInfo(IPrinter &printer) const {}
  virtual MVOID dumpWaitQueueInfo(IPrinter &printer) const {}

 protected:
  MBOOL waitAllQueue() {return 0;}  // TODO(MTK) to be removed
  MBOOL peakAllQueue() {return 0;}  // TODO(MTK) to be removed

 protected:
  class CtmNodeSyncCB : public StatusCB {
   public:
    CtmNodeSyncCB(const char* name,
                  const std::shared_ptr<CountDownLatch>& cb);
    MBOOL onUpdate(int sync);
    MINT32 getStatus();  // return 0 if not sync

   private:
    std::shared_ptr<CountDownLatch> mCB;
    std::mutex mMutex;
    std::string mName;
    MBOOL mSync;
  };

 protected:
  // std::shared_ptr<CTM::TaskQueue> mConcurrentQ;
  std::shared_ptr<CTM::TaskQueue> mSerialQ;
};


};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_CAMCTMNODE_T_H_
