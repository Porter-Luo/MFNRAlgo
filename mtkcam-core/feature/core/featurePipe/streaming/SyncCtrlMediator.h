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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_SYNCCTRLMEDIATOR_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_SYNCCTRLMEDIATOR_H_

#include <memory>
#include <map>

#include "SyncCtrl.h"
#include "NextIO_StreamSet.h"


namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class StreamingFeatureNode;

class SyncCtrlMap {
 public:
  using Stream_T = NextIO_Stream;
  using Node_T = StreamingFeatureNode;
  SyncCtrlMap();
  ~SyncCtrlMap();
  class Entry {
   public:
    Entry();
   public:
   /*
    INIT: create when preparing request
    READY:  already set.
    USED: setting used when popping out.
    NONE: w/o setting
   */
    enum class Status { INIT, READY, USED, NONE};
    volatile Status mStatus = Status::NONE;
    Stream_T mStream;
    SyncCtrlData mSyncCtrlData;
    const Node_T* mSrcNode = NULL;
   public:
    MBOOL isDone() const { return mStatus == Status::USED; }
    MBOOL isReady() const { return mStatus == Status::READY; }
    MBOOL canSet() const { return mStatus == Status::INIT; }
  };
  MVOID initSetting(MBOOL hasRecord);
  // no need lock from initiation
  MVOID initNodeMap(const Node_T* node,
                    const Stream_T& stream);
  // set by node (need lock)
  MVOID setSyncCtrlData(const Node_T* src,
                        const Stream_T& stream,
                        const SyncOrder& syncOrder,
                        MUINT32 frameGap);
  // popped by node (need wait)
  SyncCtrlData popSyncCtrlData(const Node_T* node);
  // set but not being popped
  MBOOL checkAllDone() const;

 private:
  MBOOL isNodeValid(const Node_T* node) const;

 private:
  std::mutex mMutex;
  std::condition_variable mCond;
  std::map<const Node_T*, Entry> mNodeEntryMap;
  MBOOL mIsEarlySetting = MFALSE;
  MBOOL mIsValid = MFALSE;
};

class SyncCtrlMediator {
 public:
  using Stream_T = NextIO_Stream;
  using Node_T = StreamingFeatureNode;
  using NodeStreamMap = std::map<Node_T*, Stream_T>;

 public:
  SyncCtrlMediator();
  ~SyncCtrlMediator();
  MBOOL init();
  MVOID configNodeStreamMap(Node_T* lastNode, const Stream_T& stream);
  MVOID applySyncCtrlSetting();
  // per-frame stage
  MBOOL isReady() const;
  MVOID genSyncCtrlMap(SyncCtrlMap& syncCtrlMap, MBOOL hasRecord);
  MVOID uninit();
  void print() const;

 private:
  enum class State { IDLE, READY, FAILED, NONE};
  template <typename Log>
  void print(Log& log,  const char* prefix = "") const;
  MVOID stateCheck();

 private:
  State mState = State::IDLE;
  NodeStreamMap mNodeStreamMap;
};


}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_SYNCCTRLMEDIATOR_H_
