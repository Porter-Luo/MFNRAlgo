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

#ifndef HW_CAMSYS_REQUEST_REGULATOR_IMAGEREGULATOR_H_
#define HW_CAMSYS_REQUEST_REGULATOR_IMAGEREGULATOR_H_

#include <deque>
#include <mutex>
#include <thread>
#include <memory>

#include "IRequestRegulator.h"

/******************************************************************************
 *
 ******************************************************************************/
class ImageRequestRegulator : public IRequestRegulator {
 public:
  enum class RegulatorStage { idle = 0, config_done, common_on };

  class SofState {
   public:
    int32_t mSofIdx = -1;
    bool mbEnqed = false;
    SofState() : mSofIdx(-1), mbEnqed(false) {}
    virtual ~SofState() = default;
  };

 public:
  explicit ImageRequestRegulator(IRequestRegulator::ID id) : mId(id) {}
  virtual ~ImageRequestRegulator() = default;

 public:
  virtual IRequestRegulator::ID id(void) { return mId; }
  //
  virtual void open(void) {}
  virtual void close(void) {}
  //
  virtual void init(void) {}
  virtual void uninit(void) {}
  //
  virtual bool config(IRequestProcedure* p_proc, intptr_t data = 0);
  virtual bool config(IRequestCondition* p_cond, intptr_t data = 0);
  //
  virtual void start(void);
  virtual void stop(void);
  //
  virtual void resume(void) {return;}
  //
  virtual void enrollRequest(int64_t const& req_id, intptr_t data = 0);
  virtual void informReady(int64_t const& req_id, intptr_t data = 0);
  virtual void informCount(int32_t count);
  /**
   * @brief for CamCtrl to notify regulator of Abandon Mode
   * @param
   * @return
   */
  virtual void notifyAbandon(void);
  //
  virtual bool available(void);
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IEvtListener API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual void signal(std::unique_ptr<IEvtListener::Msg>&& msg) {return;}

 private:
  void changeThreadSetting(const char* thread_name);
  void onThreadLoop();
  void doFrameStart(void);
  void doHintEnQ(void);
  bool availableForEnQ(void);

 private:
  inline void setRegulatorState(RegulatorStage state) {
    mLaunchState.store(state, std::memory_order_release);
  }

  inline RegulatorStage getRegulatorState(void) {
    return mLaunchState.load(std::memory_order_acquire);
  }

  inline void updateCurrentSof(int32_t sof_idx) {
    std::lock_guard<std::mutex> autoLock(mSofLock);
    mCurrSof.mSofIdx = sof_idx;
    mCurrSof.mbEnqed = false;
  }

  inline int32_t getSofIdx(void) {
    std::lock_guard<std::mutex> autoLock(mSofLock);
    return mCurrSof.mSofIdx;
  }

  inline void markSofEnqued(int32_t sof_idx) {
    std::lock_guard<std::mutex> autoLock(mSofLock);
    if (sof_idx == mCurrSof.mSofIdx)
      mCurrSof.mbEnqed = true;
  }

  inline bool isSofEnqued(int32_t sof_idx) {
    std::lock_guard<std::mutex> autoLock(mSofLock);
    if (sof_idx == mCurrSof.mSofIdx)
      return mCurrSof.mbEnqed;
    return true;
  }

  inline size_t getRequestSetSizeWithLock(void) {
    std::lock_guard<std::mutex> autoLock(mReqSetLock);
    return mRequestSet.size();
  }

 private:
  int32_t mlogLv = 0;
  int32_t mOpenId = 0;
  bool mbActive = 0;  // enque request when enroll
  IRequestRegulator::ID mId;
  IRequestProcedure* mpProcedure = nullptr;
  IRequestProcedure::IEvtListener* mpSofListener = nullptr;
  std::atomic<RegulatorStage> mLaunchState = RegulatorStage::idle;
  //
  std::thread mSofEnQThd;
  std::atomic<bool> mbThdEnable = false;  // true after start, false when stop
  std::atomic<bool> mbThdRun = false;     // whether thd is breaked from loop
  pid_t mTid = 0;
  //
  // std::mutex m_public_lk;
  std::mutex mSofLock;
  SofState mCurrSof;
  uint32_t mProcessedCount = 0;
  int32_t mEnqDiff = 0;
  std::mutex mReqSetLock;
  std::deque<int64_t> mRequestSet;
  //
};
#endif  // HW_CAMSYS_REQUEST_REGULATOR_IMAGEREGULATOR_H_
