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

#ifndef HW_CAMSYS_CAM_CTRL_DATACONTEXT_EXECUTIONCONTEXT_H_
#define HW_CAMSYS_CAM_CTRL_DATACONTEXT_EXECUTIONCONTEXT_H_

#include <algorithm>
#include <deque>
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>

#include "../DataContext/PipeData.h"
#include "../DataContext/StreamJob.h"
#include "../HandleModule/HandlePipeDrv.h"
#include "../HandleModule/HandleReqReg.h"
#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class CamDeliver;
}  // namespace camcoordinator
namespace camctrl {

class CamProcess;

/******************************************************************************
 *
 ******************************************************************************/
class ExecutionContext : public std::enable_shared_from_this<ExecutionContext> {
 public:
  class JobQue {
   public:
    JobQue() = default;
    virtual ~JobQue() = default;
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  JobQue API.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    void at(size_t pos, SpJob& rSpJob);
    void get(jobid_t const& iJobId, SpJob& rSpJob);
    void add(SpJob const& rSpJob);
    bool del(jobid_t const& iJobId);
    bool empty(void);
    bool check(jobid_t const& iJobId);
    size_t size(void);
    void dump(void);
    inline void note(LogInfo const& rLog, QueType type) {
      mLog = rLog;
      mType = type;
      // SHOW_LOG_INFO;
    }

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   private:
    LogInfo mLog;
    mutable std::mutex mLock;
    std::deque<SpJob> mQue;
    QueType mType = QueType::Unknown;
  };

 public:
  class StoreBuffer {
   public:
    class MyCustomInfo {
     public:
      uint32_t mWidth = 0;
      uint32_t mHeight = 0;
      uint32_t mFormat = (uint32_t)(eImgFmt_UNKNOWN);
      std::vector<uint32_t> mvChannelId;

      MyCustomInfo() = default;
      explicit MyCustomInfo(MSize size, uint32_t fmt,
        std::vector<uint32_t> vChannelId) {
        mWidth = size.w;
        mHeight = size.h;
        mFormat = fmt;
        mvChannelId = vChannelId;
      }

      bool operator==(const MyCustomInfo& info) const {
        return mWidth == info.mWidth && mHeight == info.mHeight &&
          mFormat == info.mFormat && mvChannelId == info.mvChannelId;
      }

      std::string toStr(void) const {
        char buf[128] = {0};
        std::string str;
        U_if(0 > snprintf(buf, sizeof(buf), " Fmt[x%X] Sz[%dx%d] |",
                mFormat, mWidth, mHeight)) {
          MY_LOGW("snprintf failed");
        }
        str.append(buf);
        for (auto it : mvChannelId) {
          [[maybe_unused]] auto rBuf = memset(buf, 0, sizeof(buf));
          U_if(0 > snprintf(buf, sizeof(buf), " ChanlId[%d] ", it)) {
            MY_LOGW("snprintf failed");
          }
          str.append(buf);
        }
        return str;
      }
    };

    class MyHashFunction {
     public:
      size_t operator()(const MyCustomInfo& info) const {
        auto ret = (info.mWidth << 1) ^ info.mHeight ^ info.mFormat;
        for (const auto& it : info.mvChannelId)
          ret ^= it;
        return ret;
      }
    };

   public:
    explicit StoreBuffer(LogInfo const& rLog) : mLog(rLog) {}
    virtual ~StoreBuffer() = default;

   public:
    int32_t mNodeID = CAM_PIPE_NODE_ID_UNDEF;
    //
    std::shared_ptr<SubBufExport> mspExport = nullptr;
    std::unordered_map<
      MyCustomInfo, std::shared_ptr<StorageBuffer>, MyHashFunction>
      mvStorageBufferMap;
    std::mutex mStorageBufferMapLock;
    // uint16_t for sensor mode
    std::unordered_map<uint16_t, MyCustomInfo> mvBufferInfoMap;
    //
    std::shared_ptr<StorageBuffer> getStorageBuffer(uint16_t);

   private:
    LogInfo mLog;
  };

 public:
  class Locker {
   public:
    Locker() = default;
    virtual ~Locker() = default;
    //
    void wait() {
      std::unique_lock<std::mutex> l(ml);
      mCV.wait(l, [this] { return mFree.load(std::memory_order_acquire); });
      mFree.store(false, std::memory_order_release);
    }
    void notify() {
      {
        std::unique_lock<std::mutex> l(ml);
        mFree.store(true, std::memory_order_release);
      }
      mCV.notify_one();
    }

   private:
    std::condition_variable mCV;
    std::mutex ml;
    std::atomic<bool> mFree = true;
  };

 public:
  class PipeEvtListener final : public pipemgr::isp7::IEventListener {
   public:
    PipeEvtListener(LogInfo const& rLog,
                    std::shared_ptr<ExecutionContext>& rspExeCtx);
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  IEvtListener API.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    void onFrameSync(const pipemgr::isp7::SofEvent& event) override;
    void onRequestDrained(void) override;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    LogInfo mLog;
    //
    std::weak_ptr<ExecutionContext> mwpExeCtx;
  };

 public:
  class SensorPipeJobListener final : public ISensorPipeJobListener_T {
   public:
    SensorPipeJobListener(LogInfo const& rLog,
                          std::shared_ptr<CamProcess>& rspCamProc);
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  ISensorPipeJobListener_T API.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    int32_t deque(pipemgr::isp7::SensorPipeJob& job) override;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    LogInfo mLog;
    //
    std::weak_ptr<CamProcess> mwpCamProc;
  };

 public:
  class RawPipeJobListener final : public IRawPipeJobListener_T {
   public:
    RawPipeJobListener(LogInfo const& rLog,
                       std::shared_ptr<CamProcess>& rspCamProc);
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  IRawPipeJobListener_T API.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    int32_t deque(pipemgr::isp7::RawPipeJob& job) override;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    LogInfo mLog;
    //
    std::weak_ptr<CamProcess> mwpCamProc;
  };

 public:
  explicit ExecutionContext(LogInfo const& rLog) : mLog(rLog) {
    SHOW_LOG_INFO;
    std::shared_ptr<StoreBuffer> spNull = nullptr;
    mvStoreBuf.fill(spNull);
    mPrepareQ.note(mLog, QueType::Prepare);
    mProcessQ.note(mLog, QueType::Process);
    mReadoutQ.note(mLog, QueType::Readout);
    mAbandonQ.note(mLog, QueType::Abandon);
  }
  virtual ~ExecutionContext() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  LogInfo mLog;
  int32_t mSensorID = -1;
  CAM_CTRL_MODE mMode = CAM_CTRL_MODE_MAX;
  CAM_CTRL_TYPE mType = CAM_CTRL_TYPE_MAX;
  CamCtrlInit mCamInit;
  CamCtrlCfg mCamCfg;
  //
  std::string mStrUser;
  std::weak_ptr<ICamCtrlNotify> mwpCamNotify;
  ICamCtrlNotify* mpP1OfflineNotify = nullptr;
  std::vector<CamCtrlCfg::AppointData> mvApptData;
  std::shared_ptr<HandleReqReg_T> mspReqReg = nullptr;
  //
  std::shared_ptr<
    pipemgr::isp7::ISensorPipeProvider> mspSensorPipeProvider = nullptr;
  std::shared_ptr<
    pipemgr::isp7::IRawPipeProvider> mspRawPipeProvider = nullptr;
  std::shared_ptr<HandlePipeDrv_T> mspPipeDrv = nullptr;
  //
  std::shared_ptr<ICamCoordinatorAgent> mspCamAgent = nullptr;
  //
  std::shared_ptr<PipeData> mspPipeData = nullptr;
  //
  std::shared_ptr<JobNumMgr> mspNumMgr = nullptr;
  //
  std::shared_ptr<MetadataDumper> mspMetaDump = nullptr;
  //
  std::shared_ptr<Locker> mspLocker = nullptr;
  //
  JobQue mPrepareQ;  // wait for ready (Setting/Tuning/Buffer)
  JobQue mProcessQ;  // wait for readout
  JobQue mReadoutQ;  // wait for output (after readout done)
  JobQue mAbandonQ;  // wait for cancel
  //
  JobQue mInvalidQ;  // Invalid, DO NOT use it
  //
  std::atomic<int32_t> mReadoutResult = CCRES_DRV_OK;
  //
  std::array<uint32_t, CAM_BUF_NUM> mvCfgBufAtt;  // uint32_t for BufAtt
  std::array<std::shared_ptr<StoreBuffer>, CAM_BUF_NUM> mvStoreBuf;
  std::optional<uint16_t> mopSensorMode = std::nullopt;
  std::optional<uint16_t> mopPrepareNewSensorMode = std::nullopt;
  int32_t mDebounceCnt = 0;
  std::atomic<bool> mHasModeChanged = false;
  //
  bool mbRealVhdrFusEnable = true;
  bool mbPrepVhdrFusEnable = true;
  bool mbRealDolFusEnable = true;
  //
  std::atomic<bool> mInitWithParallel = true;
  //
  std::atomic<bool> mDisableEnQAndSend = false;
  std::atomic<bool> mRequestEnrolled = false;
  std::atomic<bool> mbIsTestPatternMode = false;
  std::atomic<bool> mbIsRawSwitching = false;
  std::atomic<bool> mbRawSwitchEnqDone = false;
  std::atomic<bool> mbRawSwitchDeqDone = false;
  std::mutex mRawSwitchLock;
  std::condition_variable mRawSwitchCv;
  bool mbEarlyReply = false;
  bool mbEarlyDispatch = false;
  bool mIsYuvSensor = false;
  bool mIsExternalIsp = false;
  bool mbPassiveExecution = false;
  uint32_t mMaxVhdrExpNum = 0;
  int32_t mRGBWOutputMode = 0;
  int32_t mbTraceDebug = 0;
  bool mbVhdrFusEnable = true;
  int32_t mLastOdtValidExpNum = 0;
  camsys::camcoordinator::SyncExpBase mExposureBase =
      camsys::camcoordinator::SYNC_EXP_BASE_DEFAULT;
  MSize mSensorSize;
  //
  uint32_t mJobCondReadyToInform = (uint32_t)(JobReadyCondition::All);
  uint32_t mJobCondReadyToQueue = (uint32_t)(JobReadyCondition::All);
  uint32_t mWorkableCamBufSet = 0x0;
  //
  SensorDrvCtrl mSensorCtrl;
  uint64_t mRawSwitchFrameNo = 0;
  // key:sensorMode value:size
  std::unordered_map<uint16_t, uint32_t> mPdiSizeMap;
  // key:sensorMode value:size
  std::unordered_map<uint16_t, uint32_t> mPdoSizeMap;
  // key:sensorMode value:size
  std::unordered_map<uint16_t, uint32_t> mCaciSizeMap;
  //
  // key:sensorMode value:mtk_camsys_info
  std::unordered_map<uint16_t, mtk_camsys_info> vCamsysInfoMap;
  //
  std::shared_ptr<camcoordinator::CamDeliver> mpCamDeliver;
  //
  int prevTimeoutMs = 200;
  int prevPrevTimeoutMs = 200;
  mutable std::mutex mTbMapMtx;
  std::unordered_map<jobid_t, Utils::ULog::ULogTimeBombHandle> mTbMap;
  //
  bool mbEnableAiseg = false;
  bool mbCheckAisegBufStatus = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_ptr_log.enable", 0) != 0;
  std::shared_ptr<PipeEvtListener> mspPipeEvt;
  std::shared_ptr<SensorPipeJobListener> mspSensorPipeJob;
  std::shared_ptr<RawPipeJobListener> mspRawPipeJob;
  bool mForceRAWI = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.vse.force.rawi", 0) != 0;
  // for restreaming pad
  bool mIsRestreamingPad = false;
  std::atomic<bool> mRestreamingPadIsEnq = true;
  //
  bool mbBufUsed = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.camctrl.enable_cam_buf_used_state", 0);
  mutable std::mutex mPrivateDmaMapMtx;
  // key:NodeId value:CAM_BUF
  std::unordered_map<uint32_t, CAM_BUF> mPrivateDmaMap;
  //
  bool mIsLaggingLaunch = false;
  // mPrivateDmaSizeMap includes channels,
  // so not equal to size of mPrivateDmaMap
  // key:sensorMode value:count
  std::unordered_map<uint32_t, uint32_t> mPrivateDmaSizeMap;
  std::condition_variable mProcessQCv;
  // wait to drain
  mutable std::mutex mDrainMtx;
  std::condition_variable mDrainCv;
  //
  int32_t mbEnableStartSensor = 0;
  //
  std::vector<jobid_t> mvReservedPad;
  //
  uint64_t mPublicNodeIds = 0;
  uint64_t mPrivateNodeIds = 0;
  std::atomic<bool> mClearPrivateNode = false;
  //
  bool mbEnableMultiFd = false;
  camcoordinator::ExposureBufferType mExpBufType =
    camcoordinator::ExposureBufferType::NOT_SETTING;
  //
  std::unordered_map<uint16_t, uint32_t> mMaxFrameLengthMap;
  std::unordered_map<uint16_t, int32_t> mFineIntegLineMap;
  bool mbFrameSyncOff = false;
  //
  uint32_t mPreFrameSync = pipemgr::isp7::FRAME_SYNC_OFF;
  //
  bool mbCamctrlDump = (NSCam::Utils::Properties::property_get_int32(
                      CC_CMD_STR_ENABLE_INTERNAL_BUF_DUMP,
                      CC_CMD_VAL_ENABLE_INTERNAL_BUF_DUMP));
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  inline void setName(std::string str) { mStrUser = str; }
  inline std::string getName(void) { return mStrUser; }
  //
  inline void getJob(QueType const& type,
                     jobid_t const& iJobId,
                     SpJob& rSpJob) {
    return useQue(type).get(iJobId, rSpJob);
  }
  inline void addJob(QueType const& type, SpJob const& rSpJob) {
    return useQue(type).add(rSpJob);
  }
  inline bool delJob(QueType const& type, jobid_t const& iJobId) {
    return useQue(type).del(iJobId);
  }
  //
  JobQue& useQue(QueType const& type);
  void clearStoreBuffer(void);
  void clearStorageBuffer(uint16_t);
  int32_t incAndGetDebounceCnt(void);
  void resetDebounceCnt(void);
  //
  inline int64_t incPipeQueCnt(void) {
    U_if(!mspPipeData) return 0;
    return mspPipeData->incPipeQueCnt();
  }
  inline int64_t getPipeQueCnt(void) {
    U_if(!mspPipeData) return 0;
    return mspPipeData->getPipeQueCnt();
  }
  inline void resetPipeQueCnt(void) {
    U_if(!mspPipeData) return;
    return mspPipeData->resetPipeQueCnt();
  }
  //
  inline int32_t getLastSofSn(void) {
    U_if(!mspPipeData) return SOF_IDX_UNDEF;
    return mspPipeData->getLastSofSn();
  }
  inline int32_t getLastReqFd(void) {
    U_if(!mspPipeData) return REQ_FD_UNDEF;
    return mspPipeData->getLastReqFd();
  }
  // flow control for raw switch off camera
  // return true for last deque done
  bool doRawSwitchOff(void) {
    std::lock_guard<std::mutex> _l(mRawSwitchLock);
    // all enq done
    if (useQue(QueType::Prepare).empty()) {
      // only do once, use mbRawSwitchEnqDone for check
      if (!mbRawSwitchEnqDone.load(std::memory_order_acquire)) {
        resetPipeQueCnt();
        if (mspPipeDrv->signalLastEnqueDone() != CCRES_DRV_OK)
          MY_LOGE("PipeDrv SingalLastEnqueDone Fail");
        mbRawSwitchEnqDone.store(true, std::memory_order_release);
      }
      // all enq and deq done
      // only do once, use mbRawSwitchDeqDone for check
      if (useQue(QueType::Process).empty() &&
          !mbRawSwitchDeqDone.load(std::memory_order_acquire)) {
        if (mspPipeDrv->signalLastDequeDone() != CCRES_DRV_OK)
          MY_LOGE("PipeDrv SignalLastDequeDone Fail");
        mbRawSwitchDeqDone.store(true, std::memory_order_release);
        return true;
      }
    } else {
      LL0("Prepare queue not empty yet");
      useQue(QueType::Prepare).dump();
    }
    return false;
  }
};

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_DATACONTEXT_EXECUTIONCONTEXT_H_
