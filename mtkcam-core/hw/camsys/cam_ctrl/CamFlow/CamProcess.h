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

#ifndef HW_CAMSYS_CAM_CTRL_CAMFLOW_CAMPROCESS_H_
#define HW_CAMSYS_CAM_CTRL_CAMFLOW_CAMPROCESS_H_

#include <map>
#include <memory>
#include <vector>
#include <string>

#include "../CamFlow/CamAssist.h"
#include "../CamFlow/CamOperation.h"
#include "../CamFlow/CamResponse.h"
#include "../DataContext/ExecutionContext.h"
#include "../DataContext/StreamJob.h"
#include "../EquipUtility/EventLoop.h"
#include "../EquipUtility/Utilities.h"
#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class CamProcess : public std::enable_shared_from_this<CamProcess>,
                   public IRequestProcedure {
 public:
  friend class ExecutionContext;

 public:
  enum class LaunchType : int32_t {
    common = 0,
    streaming = 1,
  };
  enum class LaunchState : int32_t {
    idle = 0,
    common_on,
    streaming_off,
    sensor_config,
  };

 public:
  class ReadoutLoop : public ProcedureThread {
   public:
    explicit ReadoutLoop(LogInfo const& rLog)
        : ProcedureThread(rLog, "CamCtrl_Readout", CAM_NV_READOUT) {}
    ReadoutLoop() = default;
    virtual ~ReadoutLoop() = default;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Function Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    void config(std::shared_ptr<CamProcess>& rspProcess);

   protected:
    bool execution(void) override;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   private:
    std::weak_ptr<CamProcess> mwpProcess;
  };

 public:
  class CamEvtListener  // EvtMgr
      : public IRequestProcedure::IEvtListener {
   public:
    CamEvtListener(LogInfo const& rLogLv,
                   IRequestProcedure::IEvtListener::ID id,
                   std::shared_ptr<HandlePipeDrv_T>& rspPipeDrv,
                   std::shared_ptr<PipeData> rspPipeData);
    CamEvtListener() = delete;
    virtual ~CamEvtListener();
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  IEvtListener API.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    MsgRes wait(void) override;
    void signal(jobid_t message) override;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Function Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   private:
    MsgRes waitForSOF(void);
    MsgRes waitForDUE(void);

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    LogInfo mLog;
    IRequestProcedure::IEvtListener::ID mEvtID =
        IRequestProcedure::IEvtListener::ID_UNKNOWN;
    //
    std::shared_ptr<HandlePipeDrv_T>  // std::shared_ptr<ISensorPipe>
        mspPipeDrv;
    std::shared_ptr<PipeData> mspPipeData;
    //
    mutable std::mutex mMsgLock;
    bool mIsBySignal = false;
    jobid_t mMsg = SignalMessageReserved_Invalid;
  };

 public:
  CamProcess(LogInfo const& rLog,
             int32_t const& rSensorID,
             CAM_CTRL_MODE const& rMode,
             CAM_CTRL_TYPE const& rType,
             uint32_t const& rExSet,
             std::shared_ptr<ICamCoordinatorAgent> const& rspCamAgent,
             bool isYuvSensor = false,
             bool isExternalIsp = false,
             bool bDisableInflightPad = false);
  CamProcess() = delete;
  virtual ~CamProcess();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamProcess API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  CAM_CTRL_MODE getMode(void) { return mMode; }
  //
  virtual void open(void);
  virtual void close(void);
  //
  virtual int32_t init(CamCtrlInit const& rInit);
  virtual void uninit(void);
  //
  virtual int32_t config(CamCtrlCfg const& rCfg);
  //
  virtual void prestart(CamCtrlPreStart const& rPreStart);
  //
  virtual int32_t start(LaunchType const type, CamCtrlStart const& rStart);
  virtual void stop(LaunchType const type, CamCtrlStop const& rStop);
  virtual void releaseStorageBuffer(LaunchType const type,
                                    bool const isRawSwitch = false);
  //
  virtual bool preEnQ(std::shared_ptr<ICamCtrlJobber>& spJobber);
  virtual void tryEnQ(std::shared_ptr<ICamCtrlJobber>& spJobber);
  //
  virtual bool available(void);
  //
  virtual int32_t doInitPad(bool restreaming_pad = false);
  virtual void resumePeripheral(void);
  virtual void waitPeripheralDone(void);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IRequestProcedure API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual void cueFrameStart(bool isAvailableForNextReq);
  virtual bool hintForEnQ(jobid_t const& jobId,
                          int32_t const& sofIdx,
                          jobid_t const& idWhoGenPad,
                          jobid_t& resId,
                          bool isTryAlt,
                          bool onReady);
  virtual IEvtListener* createEvtListener(
      IRequestProcedure::IEvtListener::ID id);
  virtual void destroyEvtListener(IEvtListener* pEvtListener);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;
  int32_t mSensorID = -1;
  CAM_CTRL_MODE mMode = CAM_CTRL_MODE_MAX;
  CAM_CTRL_TYPE mType = CAM_CTRL_TYPE_MAX;
  uint32_t mExSet = static_cast<uint32_t>(CAM_CTRL_TYPE_EX_DEFAULT);
  std::shared_ptr<ExecutionContext> mspExeCtx = nullptr;
  //
  std::shared_ptr<CamAssist_Configurer> mspCfger = nullptr;
  std::shared_ptr<CamAssist_JobHelper> mspJobAst = nullptr;
  std::shared_ptr<CamAssist_BufMapper> mspBufMap = nullptr;
  std::shared_ptr<CamAssist_Launcher> mspLauncher = nullptr;
  //
  IRequestRegulator::ID mReqRegID = IRequestRegulator::ID_UNKNOWN;
  std::shared_ptr<ReqRegCfg> mspReqRegCfg = nullptr;
  //
  std::shared_ptr<ReadoutLoop> mspReadoutLoop = nullptr;
  //
  EventLoop mEvtLoop;

 private:
  CamOpFactory* mpCamOpFactory = nullptr;
  //
  mutable std::mutex mDeqLock;
  std::condition_variable mDeqCond;
  //
  mutable std::mutex mCamEvtLock;
  std::vector<CamEvtListener*>  // [TODO] use shared_ptr
      mvpCamEvt;
  //
  mutable std::mutex mStoppingLock;
  //
  mutable std::mutex mDropLock;
  //
  std::atomic<LaunchState> mLaunchState = LaunchState::idle;
  std::atomic<LaunchType> mLaunchType = LaunchType::common;
  //
  bool mInflightPadJob = false;
  bool mbBufReleased = true;
  bool mbReleaseBufferWithDebounce = true;
  int32_t mReleaseBufferMaxDebounceCnt = 0;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  virtual void reConfig3A(CamCtrlPreStart const& rPreStart);
  virtual void reConfigISP(CamCtrlPreStart const& rPreStart);
  virtual void reConfigAiseg(CamCtrlPreStart const& rPreStart);
  virtual void setSensorInitialSetting(CamCtrlPreStart const& rPreStart);
  virtual void set3ASyncSetting(CamCtrlPreStart const& rPreStart);
  virtual void notifyRequestDrain(uint64_t const& frameNo);
  virtual void suspend3A(uint64_t const& frameNo);
  virtual void suspendAiseg(void);
  //
  virtual void prepareArrivalJob(std::shared_ptr<ICamCtrlJobber>& spJobber,
                                 SpJob& rSpJob);
  //
  virtual void fillJobSetting(SpJob& rSpJob);
  //
  virtual bool packageFinishJob(std::shared_ptr<ICamCtrlJobber>& spJobber);
  //
  virtual jobid_t runEnQ(jobid_t const jobId,
                         int32_t const sofIdx,
                         bool const onReady,
                         bool& rDone,
                         bool& rDrop,
                         SpJob* pSpJob = nullptr);
  virtual bool goDeQ(const PipeJob_T& pipeJob,
                     std::shared_ptr<ICamCtrlJobber>& jobber);
  virtual void clearQueJobWithDropBack(QueType type, bool abandon = false);
  virtual int32_t getManualPrefix(void);
  virtual void notifyAbnormalFrmID(jobid_t const jobId);
  virtual jobid_t getLatestSettingID(void);

 protected:
  inline void setCamOpFactory(CamOpFactory* pCamOpFactory) {
    mpCamOpFactory = pCamOpFactory;
  }
  inline void resetCamOpFactory(void) { mpCamOpFactory = nullptr; }
  //
  inline void sendEvt(CAM_EVT evt, MINTPTR msg = 0) {
    mEvtLoop.sendEvtMsg(evt, msg);
  }
  //
  inline void triggerFrameStart(void) { sendEvt(CAM_EVT_SOF); }
  //
  inline void setLaunchState(LaunchState state) {
    mLaunchState.store(state, std::memory_order_release);
    LL2("LaunchState:%d", state);
  }
  inline LaunchState getLaunchState(void) {
    return mLaunchState.load(std::memory_order_acquire);
  }
  inline bool isActive(void) {
    return (LaunchState::common_on ==
            mLaunchState.load(std::memory_order_acquire));
  }
  //
  inline int64_t getQueuedCnt(void) {
    U_if(!mspExeCtx) return 0;
    return mspExeCtx->getPipeQueCnt();
  }
  //
  inline void wakeUpDeQ(void) {
    if (mspExeCtx) {
      std::lock_guard<std::mutex> _l(mDeqLock);
      LL3("DEQ Wake [%zu] !!!", (mspExeCtx->useQue(QueType::Readout).size()));
    }
    mDeqCond.notify_all();
  }
  inline void waitForDeQ(void) {
    std::unique_lock<std::mutex> _l(mDeqLock);
    LL3("DEQ Wait +++");
    while (!mDeqCond.wait_for(_l, std::chrono::milliseconds(100), [&] {
      if (mspExeCtx)
        return !(mspExeCtx->useQue(QueType::Readout).empty());
      return true;  // no-need-to-wait
    }))
      LL2("DEQ Wait ...");
    LL3("DEQ Wait ---");
  }
  //
  jobid_t insertPadJob(PadParam const& rParam);
  //
  bool popQueJob(QueType type, SpJob& rSpJob, jobid_t id = JOB_ID_UNDEF);
  bool delQueJob(QueType type, jobid_t id);
  //
  void notifyAgentDrop(void);
};

/******************************************************************************
 *
 ******************************************************************************/
class CamProcess_Simple : public virtual NSCam::camsys::camctrl::CamProcess {
 public:  // ID_IMAGE_ON_DEMAND
  CamProcess_Simple(LogInfo const& rLog,
                    int32_t const& rSensorID,
                    CAM_CTRL_MODE const& rMode,
                    CAM_CTRL_TYPE const& rType,
                    uint32_t const& rExSet,
                    std::shared_ptr<ICamCoordinatorAgent> const& rspCamAgent);
  virtual ~CamProcess_Simple();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamProcess_Simple API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  int32_t init(CamCtrlInit const& rInit) override;
  void uninit(void) override;
  //
  int32_t config(CamCtrlCfg const& rCfg) override;
  void clearQueJobWithDropBack(QueType type, bool abandon = false) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IRequestProcedure API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  CamOpImpFactory<CamOperation_Simple>* mpOpFactory = nullptr;
  CamResponse<CamOperation_Simple, CAM_EVT_SOF, CAM_CASE_DEF> mEvtExeSof;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};

/******************************************************************************
 *
 ******************************************************************************/
class CamProcess_Trivial
    : public virtual NSCam::camsys::camctrl::CamProcess_Simple {
 public:  // ID_IMAGE_ON_DEMAND
  CamProcess_Trivial(LogInfo const& rLog,
                     int32_t const& rSensorID,
                     CAM_CTRL_MODE const& rMode,
                     CAM_CTRL_TYPE const& rType,
                     uint32_t const& rExSet,
                     std::shared_ptr<ICamCoordinatorAgent> const& rspCamAgent);
  virtual ~CamProcess_Trivial();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamProcess_Trivial API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  int32_t init(CamCtrlInit const& rInit) override;
  void uninit(void) override;
  //
  int32_t config(CamCtrlCfg const& rCfg) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IRequestProcedure API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  CamOpImpFactory<CamOperation_Trivial>* mpOpFactory = nullptr;
  CamResponse<CamOperation_Trivial, CAM_EVT_SOF, CAM_CASE_DEF> mEvtExeSof;
  //
  std::shared_ptr<HandleAaa_T> mspHandleAaa = nullptr;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};

/******************************************************************************
 *
 ******************************************************************************/
class CamProcess_Offline : public virtual NSCam::camsys::camctrl::CamProcess {
 public:
  CamProcess_Offline(LogInfo const& rLog,
                     std::vector<int32_t> const& sensorIdList,
                     CAM_CTRL_MODE const& rMode,
                     CAM_CTRL_TYPE const& rType,
                     uint32_t const& rExSet,
                     std::shared_ptr<ICamCoordinatorAgent> const& rspCamAgent);
  virtual ~CamProcess_Offline();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamProcess_Trivial API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  int32_t init(CamCtrlInit const& rInit) override;
  void uninit(void) override;
  //
  int32_t config(CamCtrlCfg const& rCfg) override;
  //
  void tryEnQ(std::shared_ptr<ICamCtrlJobber>& spJobber) override;
  void clearQueJobWithDropBack(QueType type, bool abandon = false) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IRequestProcedure API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  CamOpImpFactory<CamOperation_Offline>* mpOpFactory = nullptr;
  //
  std::shared_ptr<HandleIsp_T> mspHandleIsp = nullptr;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};

/******************************************************************************
 *
 ******************************************************************************/
class CamProcess_Normal  // AAA+ISP
    : public virtual NSCam::camsys::camctrl::CamProcess,
      public NSCam::camsys::camctrl::IHandleAaaListener,
      public NSCam::camsys::camctrl::IHandleAisegListener {
 public:
  class CamAaaCondition : public IRequestCondition {
   public:
    CamAaaCondition() = default;
    virtual ~CamAaaCondition() = default;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  CamAaaCondition API.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    void config(std::shared_ptr<HandleAaa_T> const& rspHandleAaa,
                CamProcess_Normal* pCamProcess) {
      mspHandleAaa = rspHandleAaa;
      mpCamProcess = pCamProcess;
    }
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  IRequestCondition API.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    bool availableForNextRequest(void) override;
    bool isNeedUserPadding(uint64_t request_id) override;
    void notifyEnQRequestId(uint64_t request_id) override;
    void queryScenario(int32_t& scenario,
                       std::vector<uint8_t>* const v_scen_param_buf) override;
    std::string getDebugInfo() override;

   private:
    std::shared_ptr<HandleAaa_T> mspHandleAaa = nullptr;
    CamProcess_Normal* mpCamProcess = nullptr;
  };

 public:  // ID_CONTINUOUS_STT
  CamProcess_Normal(LogInfo const& rLog,
                    int32_t const& rSensorID,
                    CAM_CTRL_MODE const& rMode,
                    CAM_CTRL_TYPE const& rType,
                    uint32_t const& rExSet,
                    std::shared_ptr<ICamCoordinatorAgent> const& rspCamAgent,
                    bool isYuvSensor,
                    bool isExternalIsp,
                    bool bDisableInflightPad);
  virtual ~CamProcess_Normal();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamProcess_Normal API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  int32_t init(CamCtrlInit const& rInit) override;
  void uninit(void) override;
  //
  int32_t config(CamCtrlCfg const& rCfg) override;
  //
  void prestart(CamCtrlPreStart const& rPreStart) override;
  //
  int32_t start(LaunchType const type, CamCtrlStart const& rStart) override;
  void stop(LaunchType const type, CamCtrlStop const& rStop) override;
  //
  bool preEnQ(std::shared_ptr<ICamCtrlJobber>& spJobber) override;
  void tryEnQ(std::shared_ptr<ICamCtrlJobber>& spJobber) override;
  int32_t doInitPad(bool restreaming_pad = false) override;
  void resumePeripheral(void) override;
  void waitPeripheralDone(void) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IHandleAaaListener API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void notifySettingReadyEvent(jobid_t const requestId) override;
  void notifySttBufDoneEvent(
      const std::map<uint64_t, uint32_t>& request_id_map) override;
  void notifyEarlyResultEvent(
    uint64_t requestId, IMetadata& meta) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IHandleAisegListener API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void notifyai3aoBufDoneEvent(int64_t request_id) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
 private:
  CamOpImpFactory<CamOperation_Normal>* mpOpFactory = nullptr;
  //
  std::shared_ptr<HandleAaa_T> mspHandleAaa = nullptr;
  std::shared_ptr<HandleIsp_T> mspHandleIsp = nullptr;
  std::shared_ptr<HandleAiseg_T> mspHandleAiseg = nullptr;
  //
  CamAaaCondition mAaaCondition;
  //
  CamResponse<CamOperation_Normal, CAM_EVT_SOF, CAM_CASE_DEF> mEvtExeSof;
  CamResponse<CamOperation_Normal, CAM_EVT_READY, CAM_CASE_DEF> mEvtExeReady;
  CamResponse<CamOperation_Normal, CAM_EVT_STTRTN, CAM_CASE_DEF>
      mEvtExeSttRtn;  // or recycle STT directly
  CamResponse<CamOperation_Normal, CAM_EVT_READY, CAM_CASE_PASSIVE>
      mEvtExeReadyPassive;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  void reConfig3A(CamCtrlPreStart const& rPreStart) override;
  void reConfigISP(CamCtrlPreStart const& rPreStart) override;
  void reConfigAiseg(CamCtrlPreStart const& rPreStart) override;
  void setSensorInitialSetting(CamCtrlPreStart const& rPreStart) override;
  void set3ASyncSetting(CamCtrlPreStart const& rPreStart) override;
  void notifyRequestDrain(uint64_t const& frameNo) override;
  void suspend3A(uint64_t const& frameNo) override;
  void suspendAiseg(void) override;
  //
  void prepareArrivalJob(std::shared_ptr<ICamCtrlJobber>& spJobber,
                         SpJob& rSpJob) override;
  bool packageFinishJob(std::shared_ptr<ICamCtrlJobber>& spJobber) override;
  //
  jobid_t runEnQ(jobid_t const jobId,
                 int32_t const sofIdx,
                 bool const onReady,
                 bool& rDone,
                 bool& rDrop,
                 SpJob* pSpJob = nullptr) override;
  bool goDeQ(const PipeJob_T& pipeJob,
             std::shared_ptr<ICamCtrlJobber>& jobber) override;
  //
  jobid_t setCtrl(jobid_t jobId = JOB_ID_UNDEF);
  //
  void triggerAaaSettingReady(jobid_t const requestId) {
    sendEvt(CAM_EVT_READY, requestId);
  }
  int32_t getManualPrefix(void) override;
  void notifyAbnormalFrmID(jobid_t const jobId) override;
  jobid_t getLatestSettingID(void) override;
};

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_CAMFLOW_CAMPROCESS_H_
