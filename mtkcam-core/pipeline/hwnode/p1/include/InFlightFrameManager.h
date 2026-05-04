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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef PIPELINE_HWNODE_P1_INCLUDE_INFLIGHTFRAMEMANAGER_H_
#define PIPELINE_HWNODE_P1_INCLUDE_INFLIGHTFRAMEMANAGER_H_

#define LOG_TAG "MtkCam/P1NodeImp"

#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#include "Frame.h"
#include "P1Common.h"

using NSCam::TuningUtils::INddCloneListener;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

enum ACTION {
  ACTION_BEGIN = 0,
  QUEUE = ACTION_BEGIN,
  READY,
  ENQUE,
  DEQUE,   // TODO(ya-yu) need to change, after DEL
  DEL,    // dispatch to p2
  FLUSH,  // bad request processing
  DONE,
  ACTION_END
};

// prefix
ACTION& operator++(ACTION&);
// posfix
ACTION operator++(ACTION&, int);
// prefix
ACTION& operator--(ACTION&);
// posfix
ACTION operator--(ACTION&, int);

class Frame;
class P1DeliverMgr;
class P1NodeImp;

class InFlightFrameManager
    : public INddCloneListener,
      public std::enable_shared_from_this<InFlightFrameManager> {
 public:
  friend class P1DeliverMgr;

  explicit InFlightFrameManager(const std::shared_ptr<P1NodeImp>&,
                                MINT32 loglevel = 0);
  ~InFlightFrameManager();
  // need smart pointer to retain Frame lifetime
  int32_t registerFrame(std::shared_ptr<Frame>&&);
  //
  std::shared_ptr<Frame> findFrame(MUINT32 id);
  std::shared_ptr<Frame> getFrame(ACTION act);
  int32_t updateFrame(MUINT32 id);
  // only can kick frames in QUEUE state
  int32_t kickFrame();
  // flush QUEUE/PREQUEUE
  int32_t flushFrame();
  // wait ENQUE/DEQUE
  int32_t waitUntilDrain();
  // reset
  void start();
  // check all in-flight frame state
  MVOID dump(bool bForceDump = false);
  //
  bool checkFlushDispatchable(MUINT32 id, const std::shared_ptr<Frame>& frm);

  void getActionTable(
      ACTION act,
      std::unordered_map<MUINT32, std::shared_ptr<Frame>>& table) {
    std::lock_guard<std::mutex> l(mQueLock);
    table = mQtable[act];
  }

  size_t getActionTableSize(ACTION act) {
    std::lock_guard<std::mutex> l(mQueLock);
    return mQtable[act].size();
  }

  // INddCloneListener
  void notify(eModule module, NddData& data, void* buffer) override;
  bool checkStoreFrameIsMaster(void) {
    std::lock_guard<std::mutex> l(mQueLock);
    if (!mQtable[ACTION::READY].empty()) {
      auto spFrame = mQtable[ACTION::READY].begin()->second;
      if (spFrame)
        return spFrame->mbIsMaster;
      else
        return false;
    }
    return false;
  }

 private:
  const char* getClassName() { return mClassName; }
  void dispatchTriggerWaiting();
  std::mutex mQueLock;
  std::deque<std::pair<MUINT32, ACTION>> mReqQue;
  std::vector<MUINT32> mReqInOrder;
  std::vector<std::unordered_map<MUINT32, std::shared_ptr<Frame>>> mQtable;
  std::condition_variable mCv;
  std::condition_variable mCv_fs;
  MBOOL bIsDrained;
  MINT32 mLogLevel;
  const char* mClassName;
  std::weak_ptr<P1NodeImp> mwp1_helper;
};

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_INCLUDE_INFLIGHTFRAMEMANAGER_H_
