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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_RUNINFO_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_RUNINFO_H_

#include <mtkcam-core/feature/featurePipe/IStreamingFeaturePipe.h>
#include <p2g/common/DumpInfo.h>
#include <p2g/pathEngine/PathEngine.h>
#include <p2g/wrapper/Wrapper_type.h>

#include <list>
#include <memory>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

// Note: Util function for CallType defined in RunCtrl.cpp
enum class CallType {
  UNKNOWN,
  CTRL,
  IMG_STREAM,
  ISP_HAL,
  ME_GYRO,
  ME_FWMVP,
  WMR,
};

struct EnquePackCount {
  unsigned mImgStrm = 0;
  unsigned mIspHal = 0;
  unsigned mMEGyro = 0;
  unsigned mMeFWMVP = 0;
  unsigned mWMR = 0;
};

class RunResult {
 public:
  RunResult();
  explicit RunResult(bool init);
  operator bool() const;
  void markFail();
  void markAsyncCall();
  bool isSuccess() const;
  bool hasAsyncCall() const;

 public:
  bool mSuccess = true;
  bool mHasAsyncCall = false;
};

class RunCtrl;
class RunInfo : public ILazySyncObserver {
 public:
  RunInfo();
  explicit RunInfo(const FrameSetting& setting,
                   const DumpInfo& dumpInfo);
  static std::shared_ptr<RunInfo> make(
          RunCtrl* runCtrl,
          const FrameSetting& setting,
          const DumpInfo& dumpInfo);

 public:
  void push_back(PEU* peu);
  void reset();
  void notifyEnque() const;
  size_t size() const;
  bool needDump() const;
  DumpPath extractDumpPath() const;

 public:
  bool execute();
  bool GSyncUpdate(bool onRegister);

 public:
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%sfill=%d run=%d block=%d last=%d size=%zu dump=%d ndd=%d",
              prefix ? prefix : "", mNeedFill, mNeedRun, mNeedBlocking,
              mIsLastPack, mSubPath.size(), mDumpInfo.mNeedDump,
              mDumpInfo.mIsNdd);
    if (mFrameSetting.mPassData) mFrameSetting.mPassData->print(log);
  }

 public:
  FrameSetting mFrameSetting;
  DumpInfo mDumpInfo;
  std::list<PEU*> mSubPath;
  LazySyncList mFrameDone;
  LazySyncList mFrameDoneWait;
  EnquePackCount mEnqPackCnt;
  bool mNeedFill = true;
  bool mNeedRun = true;
  bool mNeedBlocking = false;
  bool mIsLastPack = false;

  volatile bool mExecuted = false;
  RunCtrl* mRunCtrl = nullptr;
  RunResult mResult;
  CallType mType = CallType::UNKNOWN;
  std::atomic<uint32_t> mWaitCount = {0};

 private:
  static const bool sDebug;
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_RUNINFO_H_
