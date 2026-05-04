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

#ifndef HW_IMGSTREAM_SRC_MAIN_1_0_IMGSTREAMMGR_H_
#define HW_IMGSTREAM_SRC_MAIN_1_0_IMGSTREAMMGR_H_
//
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <array>
#include <atomic>
#include <future>
#include <iomanip>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/utils/debug/debug.h"
#include "mtkcam-interfaces/utils/diputils/DipUtils.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-interfaces/utils/std/Trace.h"

#include "hw/ITuningHelper.h"
#include "kernel/DescBuf.h"

#include "CtrlMetaBufMgr.h"
#include "FrameCbDataMgr.h"
#include "FrameSyncTokenMgr.h"
#include "IEpollMonitor.h"
#include "ImgSensorUtil.h"
#include "ImgsysDaemonComm.h"
#include "ImgS-LogTool.h"
#include "ImgS-Properties.h"
#include "ImgS-swconfigs.h"
#include "IV4L2SubDevice.h"
#include "RegisteredFdMgr.h"
#include "SceneControl.h"
#include "SceneEvent.h"
#include "SceneManager.h"
#include "SubdevEventObserver.h"
#include "TimeGuard.h"
#include "ThreadLoop.h"
#include "VNDescBufMgr.h"

#include "IApudcUtil.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {


class CacheDescBufList {
 public:
  std::unordered_map<int, VNDescBuf*> mVNDescList;      // Desc Mode Used
};


class ImgStream;

/******************************************************************************
 *
 * @class ImgStreamMgr
 * @brief Manage SceneManager Control Flow
 * @details
 *
 ******************************************************************************/
class ImgStreamMgr {
 private:
  const EIGHTCC                   mEccID{"ImgSMgr"};
  ImgsysDaemonComm                mDaemonComm;
  IGlobalTimeGuard&               mGlobalTimeGuard;

 private:
  mutable std::mutex              mInitOpsLock;
  uint32_t                        mInitCount = 0;

//------------------------------------------------------------------------------
// Init/Uninit State Machine:
// kUninit -> kInitInProgress -> kInit -> kUninitInProgress -> kUninit
 private:
  enum class InitState { kUninit, kInitInProgress, kInit, kUninitInProgress, };
  auto toString(InitState o) -> const char* {
    static const std::unordered_map<InitState, const char*> cstrings{
      {InitState::kUninit,            "kUninit"},
      {InitState::kInitInProgress,    "kInitInProgress"},
      {InitState::kInit,              "kInit"},
      {InitState::kUninitInProgress,  "kUninitInProgress"},
    };
    auto it = cstrings.find(o);
    return (it != cstrings.end()) ? it->second : "?";
  }
  std::atomic<InitState>          mInitState{InitState::kUninit};

//------------------------------------------------------------------------------
// Uninit Async Flow
 private:
  const int32_t                   mUninitAsyncMode = 0;
  mutable std::mutex              mUninitFuturesLock;
  std::vector<std::future<void>>  mUninitFutures;

//------------------------------------------------------------------------------
// Memory Mode
 private:
  /**
   * mMemoryMode:
   * - Changed when users set it anytime.
   * - Users are in charge of setting it before ImgStream::init,
   *   and reseting it at uninit phase.
   */
  std::atomic_uint32_t            mMemoryMode{0};
  struct timespec                 mMemoryMode_LastChangedTS{0, 0};
  auto  toString_MemoryMode() const -> std::string;

//------------------------------------------------------------------------------
// Security Mode
 private:
  /**
   * mSecurityMode:
   * - The security mode which users set to inform driver to allocate
   *   security working buffers.
   * - Users are in charge of setting it before 1st ImgStream::init,
   *   but imgstream driver resets it at uninit phase
   *   since no users reset it at uninit phase (I don't know why).
   */
  std::atomic_uint32_t            mSecurityMode{0};
  struct timespec                 mSecurityModeTS{0, 0};
  auto  toString_SecurityMode() const -> std::string;

//------------------------------------------------------------------------------
 private:
  /**
   * Map:
   *  key   = user id: EIGHTCC
   *  value = map<ImgStream's instance address, ImgStream info>
   *
   * Notes:
   *  A user id may not be unique (e.g. "SFP_WPE").
   */
  using UserMapT = std::unordered_map<
                        EIGHTCC,
                        std::map<void*, std::weak_ptr<ImgStream>>>;
  UserMapT                        mUserMap;
  std::atomic<int32_t>            mUserMapCount{0};
  mutable std::timed_mutex        mUserMapLock;

 private:
  /**
   * When switching from normal mode to smvr mode, some normal capture features
   * may still be alive (for background capture). In order to reduce the peak
   * memory usage during the case, we group users in terms of:
   *  - feature:  streaming, capture
   *  - mem mode: normal, smvr
   */
  struct MemoryUserGroup {
    EIGHTCC                         eccID;
    std::shared_ptr<IV4L2SubDevice> subDev;
    std::atomic<int32_t>            userCount{0};
  };
  // Just like mMemoryUserGroups[streaming or capture][MEMORY_MODE_MAX]
  std::array<std::array<MemoryUserGroup, MEMORY_MODE_MAX>, 2>
                                  mMemoryUserGroups;
  mutable std::timed_mutex        mMemoryUserGroupsLock;

 private:
  const bool                      mDirectSyncIovaFdToKernel{true};
  mutable std::mutex              mNeedSyncIovaFdToKernelLock;
  std::atomic_bool                mNeedSyncIovaFdToKernel{true};
  RegisteredFdMgr                 mRegisteredFdMgr;

//------------------------------------------------------------------------------
// In-flight Requests
 private:
  std::atomic_int32_t             mInFlightRequestsCount{0};
  void  onRequestEnqueued();
  void  onRequestDone();

//------------------------------------------------------------------------------
// In-flight Frames
 private:
  std::array<std::shared_ptr<SubdevEventObserver>, 1>
                                          mSubdevEventObserver;
  DQEventHandlerMapT                      mSubdevEventHandlerMap;

 private:
  void  handleEventForFrameDoneCallback(const SceneEvent& event);
  bool  startMonitorSubdevEvent();
  bool  stopMonitorSubdevEvent();

//------------------------------------------------------------------------------
//
 private:
  std::shared_ptr<ThreadLoopHandler>      mThreadHandler;
  std::shared_ptr<IEpollMonitor>          mEventMonitor;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Members.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  const int                       mV4L2Mode;
  int                             mIsOnDeviceTuningEnabled = 0;

 private:
  std::shared_ptr<ITuningHelper>  mpTuningHelper;  // nullptr since ISP7S
  ImgSensorUtil*                  mpImgSensorUtil = nullptr;

 private:
  SceneManager                    mScenMgr;
  std::shared_ptr<IScene>         mScene;
  std::shared_ptr<IV4L2SubDevice> mSubDev;

 private:
  std::array<std::shared_ptr<IHeaderDescBufOps>, MEMORY_MODE_MAX>
                                  mHeaderDescBufOps;

  std::array<std::shared_ptr<ISinglenodeDescBufOps>, MEMORY_MODE_MAX>
                                  mSinglenodeDescBufOps;

 private:
  IFrameSyncTokenMgr&                     mFrameSyncTokenMgr;
  std::shared_ptr<IFrameCbDataMgr>        mFrameCbDataMgr;
  std::array<std::shared_ptr<IVNDescBufMgr>, MEMORY_MODE_MAX>
                                          mVNDescBufMgr;
  std::array<std::shared_ptr<ICtrlMetaBufMgr>, MEMORY_MODE_MAX>
                                          mCtrlMetaBufMgr;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
        ImgStreamMgr();
        ~ImgStreamMgr();

//------------------------------------------------------------------------------
// Used on init/uninit
 private:
  // initialize at the first time.
  struct Init0Params{
    MEMORY_MODE memMode = MEMORY_MODE_NORMAL;
    MBOOL initDLWKBuf = MFALSE;
    uint32_t securityTag = 0;
  };
  bool  init0(const Init0Params& params);
  bool  init0Main(const Init0Params& params);

  // initialize at the n-th time.
  bool  initN(
            const EIGHTCC& userid,
            uint32_t memMode,
            const ImgInitParam& rUserParam);

  // uninitialize at the last time.
  struct Uninit0Params{
    MEMORY_MODE memMode = MEMORY_MODE_NORMAL;
    MBOOL initDLWKBuf = MFALSE;
  };
  void  uninit0(const Uninit0Params& params);
  bool  uninit0Main(const Uninit0Params& params);
  void  waitUninit0Done();

  // uninitialize at the n-th time.
  bool  uninitN(
            const EIGHTCC& userid,
            uint32_t memMode,
            uint64_t insmgr_value,
            const ImgInitParam& rUserParam);

 private:
  bool  initEverytimeAfterStreamOn(
            const EIGHTCC& userid,
            uint32_t memMode,
            const ImgInitParam& rUserParam);
  void  uninitEverytimeBeforeStreamOff(
            const EIGHTCC& userid,
            uint32_t memMode,
            uint64_t instanceValue,
            const ImgInitParam& rUserParam);

 private:
  void  attachUser(const EIGHTCC& id, const std::shared_ptr<ImgStream>& inst);
  void  detachUser(const EIGHTCC& id, const ImgStream* inst);
  void  attachMemoryUser(uint32_t memMode, const ImgInitParam& initParam);
  void  detachMemoryUser(uint32_t memMode, const ImgInitParam& initParam);

//------------------------------------------------------------------------------
 private:
  int   registerIovaFdLocked(int fd);
  int   deregisterIovaFdLocked(int fd);
  void  registerAllIovaFdToKernelLocked();
  void  deregisterAllIovaFdToKernelLocked();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IDebuggee.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  struct Debuggee : public IDebuggee {
    ImgStreamMgr& mImgStreamMgr;
    std::shared_ptr<IDebuggeeCookie>    mDebuggeeCookie = nullptr;
          explicit Debuggee(ImgStreamMgr& mgr) : mImgStreamMgr(mgr) {}
    auto  debuggeeName() const -> std::string override {
            static const std::string name("NSCam::NSImgStream::ImgStreamMgr");
            return name;
          }
    auto  debug(
              IPrinter* printer,
              const std::vector<std::string>& options) -> void override {
            mImgStreamMgr.debug(printer, options);
          }
  };
  std::shared_ptr<Debuggee> mDebuggee;
  void  debug(IPrinter* printer, const std::vector<std::string>& options);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Private Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  struct HandleIOPort1 {
    uint64_t                singlenodeDescBufVa;  // buffer to be filled
    IHeaderDescBufOps*      pHeaderDescBufOps;
    ISinglenodeDescBufOps*  pSNDescBufOps;
    RequestInfo*            pReqInfo;
    uint32_t                totalFrames;
  };
  struct HandleIOPort2 {
    const FrameParams&      frameParams;
    uint32_t                frameIndex;
    void*                   dl_table;   // direct link table
  };
  bool  handleInputPort(const HandleIOPort1& arg1, const HandleIOPort2& arg2);
  bool  handleOutputPort(const HandleIOPort1& arg1, const HandleIOPort2& arg2);
  bool  handlePDCInput(const HandleIOPort1& arg1,
                       const HandleIOPort2& arg2,
                       CacheDescBufList* pDescBufMap,
                       uint32_t sensorDevice,
                       uint32_t sensorMode);
  bool  handleTuningHelper(const HandleIOPort1& arg1,
                           const HandleIOPort2& arg2,
                           CacheDescBufList* pDescBufMap,
                           void* pTuningMeta);

 private:
  void  dumpImgStreamUsers(IPrinter* printer) const;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static ImgStreamMgr* getInstance();

 public:
  int   getV4L2Mode() const { return mV4L2Mode; }
  int   getStreamingInitCount(uint32_t memMode) const {
          return mMemoryUserGroups[0][memMode].
                    userCount.load(std::memory_order_relaxed);
        }

//------------------------------------------------------------------------------
// Main Operations called after init().
 public:
  /**
   * @param[out] memMode The memory mode that ImgStreamMgr decides and reports
   *  to its caller.
   */
  bool  init(
            const EIGHTCC& userid,
            const std::shared_ptr<ImgStream>& pImgStream,
            const ImgInitParam& rUserParam,
            MEMORY_MODE& memMode);

  bool  uninit(
            const EIGHTCC& userid,
            ImgStream* pImgStream,
            MEMORY_MODE memMode,
            const ImgInitParam& rUserParam,
            uint64_t insmgr_value);

 public:
  struct EnqueParams0 {
    EIGHTCC                 userId;
    uint64_t                instance = 0;
    ImgInitParam*           pInitParam = nullptr;   // TODO(MTK): to be const
    IHeaderDescBufOps*      pHeaderDescBufOps = nullptr;
    ISinglenodeDescBufOps*  pSNDescBufOps = nullptr;
  };
  bool  enque(const EnqueParams0& arg0, RequestInfo* pReqInfo);

  void  notifyTimeout();

 public:
  auto  createRequest() -> std::shared_ptr<IRequest> {
          return mScene->createRequest();
        }

 public:
  auto  getTimeguardEventMonitor() const -> std::shared_ptr<IEventMonitor> {
          return mGlobalTimeGuard.getTimeguardEventMonitor();
        }

//------------------------------------------------------------------------------
// Operations called anytime, regardless of init()/uninit().
 public:
  void  setMemoryMode(uint32_t newMemMode);
  void  setSecurityMode(uint32_t newMode);
  int   registerIovaFd(int fd);
  int   deregisterIovaFd(int fd);

//------------------------------------------------------------------------------
// Operations called on ImgStream::enque() or callbacks.
 public:
  bool  OutputCompressionRate(RequestInfo* pReqInfo);

 public:
  void  releaseVNDescBuf(uint32_t memMode, std::list<VNDescBuf>&);
  auto  acquireVNDescBuf(uint32_t memMode, std::list<VNDescBuf>&)
            -> VNDescBuf*;
  void  releaseCtrlMetaBuf(uint32_t memMode, std::list<CtrlMetaBuf>&);
  auto  acquireCtrlMetaBuf(uint32_t memMode, std::list<CtrlMetaBuf>&)
            -> CtrlMetaBuf*;
};


/******************************************************************************
 *
 ******************************************************************************/
};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_MAIN_1_0_IMGSTREAMMGR_H_
