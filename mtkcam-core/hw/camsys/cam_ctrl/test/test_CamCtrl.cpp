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

#define LOG_TAG "MtkCam/Test_CamCtrl"

#include "../../../../hw/camsys/cam_ctrl/test/test_CamCtrl.h"

#include <algorithm>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {
namespace camctrltest {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class TestCamAgent
    : public virtual camsys::camcoordinator::ICamCoordinatorAgent {
 public:
  TestCamAgent() {
    LL("TestCamAgent CTOR +++");
    mspPipeMgr.reset();
    LL("TestCamAgent camsys::pipemgr::IPipeMgr::getInstance() ...");
    mspPipeMgr = camsys::pipemgr::IPipeMgr::getInstance();
    LL("TestCamAgent camsys::pipemgr::IPipeMgr::getInstance() DONE");
    LL("TestCamAgent CTOR ---");
  }

  virtual ~TestCamAgent() {
    LL("TestCamAgent DTOR +++");
    mspPipeMgr.reset();
    LL("TestCamAgent DTOR ---");
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  ICamCoordinatorAgent API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  // set p1 configure parameters.
  auto setConfigureParams(
      uint32_t const sensorId __attribute__((unused)),
      std::shared_ptr<camcoordinator::P1ConfigureParams> const&
          p1ConfigParamsList __attribute__((unused))) -> void override{};
  auto setLaggingSensorIds(std::set<uint32_t> laggingSensorIds
                           __attribute__((unused))) -> void override{};
  // return SensorPipeProvider.
  auto getSensorPipeProvider(void)
      -> std::shared_ptr<pipemgr::ISensorPipeProvider> override {
    if (mspPipeMgr)
      return mspPipeMgr->getSensorPipeProvider();
    std::shared_ptr<pipemgr::ISensorPipeProvider> sp;
    return sp;
  };
  // trigger cam coordinator to set newest camsysDeployment to PipeMgr.
  auto configNonLaggingP1Drv(void) -> int32_t override;
  auto configP1Drv(int32_t const& sensorId __attribute__((unused)),
                   uint32_t const frameNo __attribute__((unused)),
                   IMetadata const& halMetadata __attribute__((unused)))
      -> int32_t override {
    return 0;
  };
  auto flush(int32_t const& sensorId) -> void override;
  auto configSensor(int32_t const& sensorId) -> int32_t override;
  // get statistic size by specific sensor.
  virtual auto getStatisticSize(
      int32_t const& sensorId __attribute__((unused)),
      camsys::camcoordinator::StatisticSize& statisticSize
      __attribute__((unused))) -> void{};
  // SyncHelper interface
  auto informInflight(int32_t const& sensorId __attribute__((unused)),
                      bool isInflight __attribute__((unused)))
      -> int32_t override {
    return 0;
  };
  virtual auto hintFrameStart(int32_t const& sensorId __attribute__((unused)),
                              int32_t const& rReqFd __attribute__((unused)),
                              int32_t const& rFrameNum __attribute__((unused)))
      -> CamSyncMessage {
    return camsys::camcoordinator::ICamCoordinatorAgent::CamSyncMessage();
  };
  // [Legacy] ISyncHelper functionality
  auto frameUpdated(camcoordinator::SyncResultOutputParams& output
                    __attribute__((unused)),
                    camcoordinator::SyncResultInputParams const& input
                    __attribute__((unused))) -> int32_t override {
    return 0;
  };
  auto getSuggestion(uint32_t const sensorId __attribute__((unused)),
                     uint32_t const frameNo __attribute__((unused)),
                     std::unique_ptr<pipemgr::IRequestLicense> const& license
                     __attribute__((unused)),
                     IMetadata& appMetadata __attribute__((unused)),
                     IMetadata& halMetadata __attribute__((unused)),
                     CamSyncMessage& out __attribute__((unused)))
      -> int32_t override {
    return 0;
  };
  // [Legacy] ISyncHelper functionality
  auto notifyDrop(camcoordinator::SyncResultInputParams const& input
                  __attribute__((unused))) -> int32_t override {
    return 0;
  };
  // utility
  virtual auto getGroupId(void) -> uint64_t { return 0; };
  auto getPrivateNodeInfo(uint32_t sensorId __attribute__((unused)),
                          camcoordinator::PrivateDma nodeId
                          __attribute__((unused)),
                          MSize& size __attribute__((unused)),
                          uint32_t& stride __attribute__((unused)),
                          uint32_t& format __attribute__((unused)),
                          uint32_t& bufferDepth __attribute__((unused)),
                          uint32_t& drvNodeId __attribute__((unused)))
      -> int32_t override {
    return 0;
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  std::shared_ptr<camsys::pipemgr::IPipeMgr> mspPipeMgr;
  int32_t mSensorId = 0;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// TestCamAgent
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
auto TestCamAgent::configNonLaggingP1Drv(void) -> int32_t {
  int32_t const sensorId = mSensorId;
  LL("TestCamAgent::configNonLaggingP1Drv(%d)", sensorId);
  if (mspPipeMgr.get() == nullptr)
    return -1;
//
#if 1  // Reference: the UT of PipeMgr
  int32_t const res_ok = (int32_t)NSCam::camsys::pipemgr::EPipeMgr::NO_ERROR;
  int32_t status = res_ok;
  // uint32_t sensorAmount = 1;
  uint32_t const buffer_depth = 4;
  uint32_t bus_format = 0;

  std::unique_ptr<pipemgr::IRequestLicense> license;
  std::shared_ptr<pipemgr::ICamsysDeployment> camsysDeploy;
  std::shared_ptr<pipemgr::ICamsysDeployment> resultCamsysDeploy;
  std::shared_ptr<pipemgr::IPipelineDeployment> pipelineDeploy;
  std::shared_ptr<pipemgr::ISensorPipe> sensorPipe;

  pipemgr::SensorInfo sensorInfo;
  std::vector<pipemgr::StreamInfo> streamInfos;
  pipemgr::StreamInfo imgoInfo;
  pipemgr::StreamInfo rrzoInfo;
  pipemgr::EngineType engineType;

  std::shared_ptr<pipemgr::ICamsysDeploymentBuilder> camsysDeployBuilder =
      pipemgr::IPipeMgr::getInstance()->getDeploymentBuilder();

  camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

  {
    SensorStaticInfo sensorSttInfo;
    IHalSensorList* const pSensorList = IHalSensorList::get();
    uint32_t sensorDevice = pSensorList->querySensorDevIdx(sensorId);
    pSensorList->querySensorStaticInfo(sensorDevice, &sensorSttInfo);
    bus_format = sensorSttInfo.sensorMBusCode;
  }

  sensorInfo.id = pipemgr::MAIN_CAM;
  sensorInfo.size.w = 4000;
  sensorInfo.size.h = 3000;
  sensorInfo.sensorMode = pipemgr::NORMAL;

  // sensorInfo.busFormat = bus_format;
  sensorInfo.fps = 30;
  uint32_t const sensor_format_order = 0;  // fixed as SENSOR_FORMAT_ORDER_RAW_B

  imgoInfo.nodeId = pipemgr::NODE_ID_MAIN_STREAM;
  imgoInfo.size.w = 2328;
  imgoInfo.size.h = 1748;
  imgoInfo.imageFormat = ((eImgFmt_BAYER10 << 2) | sensor_format_order);
  imgoInfo.rawFormat = pipemgr::PURE_RAW;
  imgoInfo.pool.bufNum = buffer_depth;
  streamInfos.push_back(imgoInfo);

  rrzoInfo.nodeId = pipemgr::NODE_ID_RESIZE_STREAM;
  rrzoInfo.size.w = 2328;
  rrzoInfo.size.h = 1748;
  rrzoInfo.imageFormat = ((eImgFmt_FG_BAYER10 << 2) | sensor_format_order);
  rrzoInfo.rawFormat = pipemgr::PURE_RAW;
  rrzoInfo.pool.bufNum = buffer_depth;
  streamInfos.push_back(rrzoInfo);

  engineType = pipemgr::RAW;

  pipelineDeploy = camsysDeploy->getPipeline();
  pipelineDeploy->setSensor(sensorInfo);
  pipelineDeploy->setStream(streamInfos);
  pipelineDeploy->setEngine(engineType);

  // camsysDeployBuilder->addPipeline(camsysDeploy, pipelineDeploy);

  resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
  std::map<uint32_t, int32_t> buildStatus =
      mspPipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
  status = buildStatus.begin()->second;
  if (status != res_ok) {
    return status;
  }

  // acquire request
  license = mspPipeMgr->acquire();
  if (license == nullptr) {
    status = -1;
    return status;
  }

  std::map<uint32_t, int32_t> configureStatus =
      mspPipeMgr->configure(camsysDeploy, license);
  status = configureStatus.begin()->second;
  if (status != res_ok) {
    return status;
  }

  mspPipeMgr->release(std::move(license));
#endif
  //
  return 0;
};

/******************************************************************************
 *
 ******************************************************************************/
auto TestCamAgent::flush(int32_t const& sensorId) -> void {
  LL("TestCamAgent::flush(%d)", sensorId);
};

/******************************************************************************
 *
 ******************************************************************************/
auto TestCamAgent::configSensor(int32_t const& sensorId) -> int32_t {
  LL("TestCamAgent::configSensor(%d)", sensorId);
  mSensorId = sensorId;
  return 0;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class TestCamCtrl;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
enum class LoopType : int32_t {
  MAIN = 0,  // default
  ENQ,
  DEQ,
  //
  MAX
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// TestExtSet
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class TestExtSet {
 public:
  TestExtSet(int32_t nOpenId, int32_t nLogLevel)
      : mLock(), mOpenId(nOpenId), mLogLevel(nLogLevel) {
    mSensorId = mOpenId;
    MY_LOGI("OpenId(%d) LogLevel(%d)", mOpenId, mLogLevel);
  }
  virtual ~TestExtSet() = default;

 public:
  void init(void) { sensorOpen(); }

  void uninit(void) { sensorClose(); }

 private:
  void sensorOpen(void) {
    std::lock_guard<std::mutex> _l(mLock);
    //
    if (mSensorIns) {
      MY_LOGE("PreviousSensorExist:%p", (void*)mSensorIns);
      return;
    }
    MY_LOGI("get-HalSensorList");
    IHalSensorList* const pHalSensorList = IHalSensorList::get();
    uint32_t sensor_amount = pHalSensorList->searchSensors();
    MY_LOGI("SearchSensor:Amount(%d)", sensor_amount);
    MY_LOGI("User:%s Sensor:createSensor", LOG_TAG);
    mSensorIns = pHalSensorList->createSensor(LOG_TAG, mSensorId);
    if (mSensorIns == nullptr) {
      MY_LOGE("CANNOT create sensor");
      return;
    }
    MY_LOGI("SensorIns->powerOn execute...");
    uint32_t senIds[1] = {static_cast<uint32_t>(mSensorId)};
    bool ret = mSensorIns->powerOn(LOG_TAG, 1, &senIds[0]);
    MY_LOGI("SensorIns->powerOn done(%d)", ret);
  }

  void sensorClose(void) {
    std::lock_guard<std::mutex> _l(mLock);
    //
    MY_LOGI("SensorIns->powerOff execute...");
    uint32_t senIds[1] = {static_cast<uint32_t>(mSensorId)};
    bool ret = mSensorIns->powerOff(LOG_TAG, 1, &senIds[0]);
    MY_LOGI("SensorIns->powerOff done(%d)", ret);
    MY_LOGI("User:%s Sensor:destroyInstance", LOG_TAG);
    mSensorIns->destroyInstance(LOG_TAG);
    mSensorIns = nullptr;
  }

 private:
  mutable std::mutex mLock;
  int32_t mOpenId = 0;
  int32_t mLogLevel = 0;
  //
  IHalSensor* mSensorIns = nullptr;
  int32_t mSensorId = 0;
  //
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// TestCamLoop
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
template <LoopType const _eLoop_>
class TestCamLoop {
 public:
  TestCamLoop(TestCamCtrl* pTest,
              int32_t nOpenId,
              int32_t nLogLevel,
              int32_t nLogLevelI,
              uint32_t ms)
      : mpTestCamCtrl(pTest),
        mOpenId(nOpenId),
        mLogLevel(nLogLevel),
        mLogLevelI(nLogLevelI),
        mExit(false),
        mCnt(0),
        mIntervalMs(ms),
        mThread() {
    MY_LOGI("[P1::TEST][CTR]<%d> BGN ms(%d)", _eLoop_, mIntervalMs);
    mThread = std::thread([this]() mutable { loop(); });
    MY_LOGI("[P1::TEST][CTR]<%d> END ms(%d)", _eLoop_, mIntervalMs);
  }

  virtual ~TestCamLoop() {
    MY_LOGI("[P1::TEST][DTR]<%d> BGN cnt(%d)", _eLoop_, mCnt);
    quit();
    mpTestCamCtrl = nullptr;
    MY_LOGI("[P1::TEST][DTR]<%d> END cnt(%d)", _eLoop_, mCnt);
  }

 public:
  void quit(void) {
    mExit.store(true, std::memory_order_release);
    //
    MY_LOGI("[P1::TEST][DTR]<%d> BGN cnt(%d) join+", _eLoop_, mCnt);
    if (mThread.joinable()) {
      mThread.join();
    }
    MY_LOGI("[P1::TEST][DTR]<%d> BGN cnt(%d) join-", _eLoop_, mCnt);
  }

 private:
  void loop(void) {
    bool run = false;
    mCnt = 0;
    char str[32] = {0};
    do {
      if (isExited())
        break;
      mCnt++;
      run = exe();
      if (isExited())
        break;
      if (run) {
        snprintf(str, sizeof(str), "<%d>(%d)", _eLoop_, mCnt);
        CAMCTRL_TEST_SLEEP(str, mCnt, mIntervalMs);
      }
      if (isExited())
        break;
    } while (run);
    return;
  }

  bool isExited(void) { return mExit.load(std::memory_order_acquire); }

  bool exe(void);

 private:
  TestCamCtrl* mpTestCamCtrl = nullptr;
  int32_t mOpenId = 0;
  int32_t mLogLevel = 0;
  int32_t mLogLevelI = 0;
  std::atomic<bool> mExit = false;
  uint32_t mCnt = 0;
  uint32_t mIntervalMs = 0;
  std::thread mThread;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// TestCamCtrl
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class TestCamCtrl {
  friend class TestCamLoop<LoopType::MAIN>;
  friend class TestCamLoop<LoopType::ENQ>;
  friend class TestCamLoop<LoopType::DEQ>;

 public:
  class Result {
   public:
    int32_t type = 0;
    int32_t done = 0;  // 0: not done, 1: done and success/pass, <0: done but
                       // fail (with error-code)
    int32_t cntENQ = 0;
    int32_t cntDEQ = 0;
  };

  class Notify : public virtual camctrl::ICamCtrlNotify {
   public:
    explicit Notify(TestCamCtrl* pTestCamCtrl) : mpTestCamCtrl(pTestCamCtrl) {}
    Notify() = default;
    virtual ~Notify() = default;

   public:
    virtual void requestSubmission(void);
    virtual void setupSubmission(std::shared_ptr<camctrl::CamCtrlJob>& rspJob);
    virtual void replySubmission(
        std::shared_ptr<camctrl::CamCtrlJob> const& rspJob);
    virtual void dropSubmission(
        std::shared_ptr<camctrl::ICamCtrlJobber>& rspJobber);

   public:
    LogInfo mLog;

   private:
    TestCamCtrl* mpTestCamCtrl = nullptr;
  };

 public:
  TestCamCtrl(int32_t nOpenId,
              int32_t nLogLevel,
              int32_t nLogLevelI,
              uint32_t type,
              uint32_t ms)
      : mOpLock(),
        mOpenId(nOpenId),
        mLogLevel(nLogLevel),
        mLogLevelI(nLogLevelI),
        mType(type),
        mIntervalMs(ms),
        mLoopMain(this, nOpenId, nLogLevel, nLogLevelI, ms),
        mLoopEnQ(this, nOpenId, nLogLevel, nLogLevelI, 10),
        mLoopDeQ(this, nOpenId, nLogLevel, nLogLevelI, 10) {
    MY_LOGI("[P1::TEST][CTR] BGN ms(%d)", mIntervalMs);
    // init();
    MY_LOGI("[P1::TEST][CTR] END ms(%d)", mIntervalMs);
  }

  virtual ~TestCamCtrl() {
    MY_LOGI("[P1::TEST][DTR] BGN ms(%d)", mIntervalMs);
    uninit();
    MY_LOGI("[P1::TEST][DTR] END ms(%d)", mIntervalMs);
  }

 public:
  void init(void);
  void uninit(void);
  //
  void camEnQ(void);
  void camDeQ(void);
  //
  void open(void) { return init(); }
  void close(void) { return uninit(); }
  //
  TestCamCtrl::Result end(void) {
    std::lock_guard<std::mutex> _l(mResLock);
    if (mResult.cntENQ == mResult.cntDEQ)
      mResult.done = 1;
    else
      mResult.done = (mResult.cntENQ > mResult.cntDEQ)
                         ? (mResult.cntDEQ - mResult.cntENQ)
                         : (mResult.cntENQ - mResult.cntDEQ);
    return mResult;
  }
  //
  void setReqBeg(bool req_beg) {
    mReqBeg.store(req_beg, std::memory_order_release);
    LL("ReqBeg:%d", req_beg);
  }
  bool getReqBeg(void) { return mReqBeg.load(std::memory_order_acquire); }

  int32_t queSize(void) {
    std::lock_guard<std::mutex> _l(mQueLock);
    return (int32_t)(mvQueSpCcJobber.size());
  }

 private:
  void incCntENQ(void) {
    std::lock_guard<std::mutex> _l(mResLock);
    mResult.cntENQ++;
  }
  void incCntDEQ(void) {
    std::lock_guard<std::mutex> _l(mResLock);
    mResult.cntDEQ++;
  }

 private:
  // int32_t mLogLv = 0xF;  // always print log
  LogInfo mLog;
  mutable std::mutex mOpLock;
  bool mInited = false;
  int32_t mOpenId = -1;
  int32_t mLogLevel = 0;
  int32_t mLogLevelI = 0;
  //
  uint32_t mType = 0;
  //
  uint32_t mIntervalMs = 0;

 private:
  std::shared_ptr<camctrl::ICamCtrl> spCamCtrl = nullptr;
  std::shared_ptr<TestCamAgent> mspCamAgent;
  std::shared_ptr<Notify> mspNotify;

 private:
  int32_t mQid = 0;

 private:
  TestCamLoop<LoopType::MAIN> mLoopMain;
  TestCamLoop<LoopType::ENQ> mLoopEnQ;
  TestCamLoop<LoopType::DEQ> mLoopDeQ;

 private:
  TestExtSet* mpExt = nullptr;

 private:
  std::atomic<bool> mReqBeg = false;
  //
  mutable std::mutex mQueLock;
  std::vector<std::shared_ptr<camctrl::ICamCtrlJobber>> mvQueSpCcJobber;

 private:
  mutable std::mutex mCtrlLock;
  std::map<int32_t, mtk::hal3a::v1_0::mtk_hal3a_metaset> mvCtrlMetaSet;

 private:
  mutable std::mutex mResLock;
  TestCamCtrl::Result mResult;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// TestCamCtrl
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void TestCamCtrl::init(void) {
  FL_I;
  std::lock_guard<std::mutex> _l(mOpLock);
  if (mInited)
    return;
  mInited = true;
  //
  if (spCamCtrl.get())
    spCamCtrl.reset();
  spCamCtrl = camctrl::ICamCtrl::createInstance();
  mspCamAgent = std::make_shared<TestCamAgent>();
  mspNotify = std::make_shared<TestCamCtrl::Notify>(this);
  if (!spCamCtrl) {
    MY_LOGE("CANNOT ICamCtrl::createInstance");
    return;
  } else {
    mType |= CAM_CTRL_TYPE_INTERNAL_VERIFICATION;
    // [TODO] check TestExtSet execution case,
    mpExt = new TestExtSet(mOpenId, std::max(mLogLevel, mLogLevelI));
    if (mpExt != nullptr)
      mpExt->init();
    //
    if (mspCamAgent.get() != nullptr) {
      auto spCamAgent = std::static_pointer_cast<
          NSCam::camsys::camcoordinator::ICamCoordinatorAgent>(mspCamAgent);
      spCamCtrl->setAgent(spCamAgent);
    }
    camctrl::CamCtrlParam param;
    param.mOpenId = mOpenId;
    param.mMode = camctrl::CAM_CTRL_MODE_NORMAL;
    param.mType = mType;
    spCamCtrl->open(param);
    //
    camctrl::CamCtrlInit init;
    init.mBatchNum = 1;
#if 1  // [TEMP_TEST] hard-code sensor setting
    init.mSensorMode = 0;
    init.mSensorFps = 60;
    init.mSensorSize.w = 4000;
    init.mSensorSize.h = 3000;
#endif
    spCamCtrl->init(init);
    //
    camctrl::CamCtrlCfg cfg;
    cfg.mwpNotify =
        std::static_pointer_cast<camctrl::ICamCtrlNotify>(mspNotify);
    spCamCtrl->config(cfg);
    spCamCtrl->start();
  }
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
void TestCamCtrl::uninit(void) {
  FL_I;
  std::lock_guard<std::mutex> _l(mOpLock);
  if (!mInited) {
    FL_O;
    return;
  }
  mInited = false;
#if 1
  mLoopEnQ.quit();
  // CAMCTRL_TEST_SLEEP("LoopEnQ.quit", 500);
  mLoopDeQ.quit();
// CAMCTRL_TEST_SLEEP("LoopDeQ.quit", 500);
#endif
  //
  if (spCamCtrl) {
    spCamCtrl->stop();
    // CAMCTRL_TEST_SLEEP("stop", 500);
    spCamCtrl->uninit();
    mspCamAgent.reset();
    spCamCtrl.reset();
    mspNotify.reset();
  }
  //
  if (mpExt != nullptr) {
    mpExt->uninit();
    delete mpExt;
  }
  //
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
void TestCamCtrl::camEnQ(void) {
  FL_I;
  ++mQid;
  //
  std::shared_ptr<camctrl::ICamCtrlJobber> spJobber =
      camctrl::ICamCtrlJobber::createJobber();
  {
    std::shared_ptr<camctrl::CamCtrlJob> spJob =
        std::make_shared<camctrl::CamCtrlJob>(mQid);
    U_if(spJob.get() == nullptr) return;
#if 1  // [FIXME][TEMP_TEST] remove it
    {
      spJob->mFrameSet.push_back(mQid);  // the only one frame case, temporarily
                                         // set the Qid as one frame number
      //
      {
        std::lock_guard<std::mutex> _l(mCtrlLock);
        mvCtrlMetaSet.emplace(mQid, mtk::hal3a::v1_0::mtk_hal3a_metaset());
        spJob->mMetaSet.push_back(&(mvCtrlMetaSet[mQid]));
      }
    }
#endif
    spJobber->assign(spJob);
  }
  //
  U_if(spJobber.get() == nullptr) return;
  //
  if (!spJobber->isEmpty()) {
    {
      std::lock_guard<std::mutex> _l(mQueLock);
      mvQueSpCcJobber.push_back(spJobber);
    }
    {
      std::string str_name("TEST_CamCtrl::Job-ENQ");
      std::shared_ptr<camctrl::CamCtrlJob> job =
          spJobber->acquireJobLock(str_name);
      if (job.get())
        LL("%s (%d)", spJobber->getUser().c_str(), job->mQid);
      spJobber->releaseJobUnlock(job);
    }
    if (spCamCtrl) {
      spCamCtrl->tryEnQ(spJobber);
      incCntENQ();
    }
  }
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
void TestCamCtrl::camDeQ(void) {
  FL_I;
  //
  std::shared_ptr<camctrl::ICamCtrlJobber> spJobber =
      camctrl::ICamCtrlJobber::createJobber();
  if (spCamCtrl) {
    // remove tryDeQ temporarily since deque becomes callback flow
    // spCamCtrl->tryDeQ(spJobber);
  }
  LL("camDeQ spJobber->isEmpty(%d) ID(%d)", spJobber->isEmpty(),
     spJobber->id());
  //
  if (!spJobber->isEmpty()) {
    {
      std::string str_name("TEST_CamCtrl::Job-DEQ");
      std::shared_ptr<camctrl::CamCtrlJob> job =
          spJobber->acquireJobLock(str_name);
      if (job.get())
        LL("%s (%d)", spJobber->getUser().c_str(), job->mQid);
      spJobber->releaseJobUnlock(job);
    }
    {
      std::lock_guard<std::mutex> _l(mQueLock);
      for (auto it = mvQueSpCcJobber.begin(); it != mvQueSpCcJobber.end();
           it++) {
        if ((*it)->id() == spJobber->id() && spJobber->id() != REQ_ID_UNDEF) {
          LL("[DEQ] found !!! spJobber:%d", spJobber->id());
          mvQueSpCcJobber.erase(it);
          {
            std::lock_guard<std::mutex> _l(mCtrlLock);
            // LL("[TEST::MAPSET] CtrlMap size(%d) id(%d) at[%p]",
            // mvCtrlMetaSet.size(), spJobber->id(),
            // (&(mvCtrlMetaSet[spJobber->id()])));
            mvCtrlMetaSet.erase(spJobber->id());
          }
          incCntDEQ();
          break;
        }
      }
    }
  }
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
void TestCamCtrl::Notify::requestSubmission(void) {
  FL_I;
  if (mpTestCamCtrl)
    mpTestCamCtrl->setReqBeg(true);
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
void TestCamCtrl::Notify::setupSubmission(
    std::shared_ptr<camctrl::CamCtrlJob>& rspJob __attribute__((unused))) {
  FL_I;
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
void TestCamCtrl::Notify::replySubmission(
    std::shared_ptr<camctrl::CamCtrlJob> const& rspJob
    __attribute__((unused))) {
  FL_I;
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
void TestCamCtrl::Notify::dropSubmission(
    std::shared_ptr<camctrl::ICamCtrlJobber>& rspJobber) {
  FL_I;
  if (mpTestCamCtrl && !rspJobber->isEmpty()) {
    {
      std::string str_name("TEST_CamCtrl::Job-DRP");
      std::shared_ptr<camctrl::CamCtrlJob> job =
          rspJobber->acquireJobLock(str_name);
      if (job.get())
        LL("%s (%d)", rspJobber->getUser().c_str(), job->mQid);
      rspJobber->releaseJobUnlock(job);
    }
    {
      std::lock_guard<std::mutex> _l(mpTestCamCtrl->mQueLock);
      for (auto it = mpTestCamCtrl->mvQueSpCcJobber.begin();
           it != mpTestCamCtrl->mvQueSpCcJobber.end(); it++) {
        if ((*it)->id() == rspJobber->id() && rspJobber->id() != REQ_ID_UNDEF) {
          LL("[DRP] found !!! spJobber:%d", rspJobber->id());
          mpTestCamCtrl->mvQueSpCcJobber.erase(it);
          mpTestCamCtrl->incCntDEQ();
          break;
        }
      }
    }
  }
  FL_O;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// TestCamLoop
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 * TestCamLoop<LoopType::MAIN>
 ******************************************************************************/
template <>
bool TestCamLoop<LoopType::MAIN>::exe(void) {
  U_if(!mpTestCamCtrl) return false;
  TestCamCtrl* pTest = mpTestCamCtrl;
  //
  if (mCnt == 1)
    pTest->init();
  //
  return true;
}

/******************************************************************************
 * TestCamLoop<LoopType::ENQ>
 ******************************************************************************/
template <>
bool TestCamLoop<LoopType::ENQ>::exe(void) {
  U_if(!mpTestCamCtrl) return false;
  TestCamCtrl* pTest = mpTestCamCtrl;
  //
  if (pTest->getReqBeg()) {
    pTest->setReqBeg(false);
    pTest->camEnQ();
  }
  return true;
}

/******************************************************************************
 * TestCamLoop<LoopType::DEQ>
 ******************************************************************************/
template <>
bool TestCamLoop<LoopType::DEQ>::exe(void) {
  U_if(!mpTestCamCtrl) return false;
  TestCamCtrl* pTest = mpTestCamCtrl;
  //
  if (pTest->queSize()) {
    pTest->camDeQ();
  }
  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Test Main
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

enum class TestCase : int32_t {
  NormalStreaming = 0,
  ManualStreaming = 1,
};

enum class Item : uint32_t {
  unknown = 0,
  cas,  // Test_Case
  cfg,  // Config
  p_a,  // ParamA
  p_b,  // ParamB
  // p_c,        // ParamC
  // p_d,        // ParamD
  // p_e,        // ParamE
  // p_f,        // ParamF
  // p_g,        // ParamG
  //...
  total_number
};

/******************************************************************************
 *
 ******************************************************************************/
std::string const& item(uint32_t index) {
  static std::string log_msg_unknown("???");
  static std::string log_msg_cas("[TestCase]");
  static std::string log_msg_cfg("[Config]");
  static std::string log_msg_p_a("[ParamA]");
  static std::string log_msg_p_b("[ParamB]");
  // static std::string log_msg_p_c     ("[ParamC]");
  // static std::string log_msg_p_d     ("[ParamD]");
  // static std::string log_msg_p_e     ("[ParamE]");
  // static std::string log_msg_p_f     ("[ParamF]");
  // static std::string log_msg_p_g     ("[ParamG]");
  //...
  static std::vector<std::string> log_msg;
  if (log_msg.size() < (uint32_t)Item::total_number) {
    log_msg.clear();
    log_msg.reserve((uint32_t)Item::total_number);
    log_msg.push_back(log_msg_unknown);
    log_msg.push_back(log_msg_cas);
    log_msg.push_back(log_msg_cfg);
    log_msg.push_back(log_msg_p_a);
    log_msg.push_back(log_msg_p_b);
    // log_msg.push_back(log_msg_p_c);
    // log_msg.push_back(log_msg_p_d);
    // log_msg.push_back(log_msg_p_e);
    // log_msg.push_back(log_msg_p_f);
    // log_msg.push_back(log_msg_p_g);
    //...
  }
  //
  if (index < log_msg.size())
    return log_msg[index];
  return log_msg_unknown;
}

/******************************************************************************
 *
 ******************************************************************************/
int info(int argc, char** argv) {
  if (argc < 1)
    return -1;
  //
  printf("\t================================================\n");
  printf("\tArgument-Information:\n");
  for (int32_t i = 1; i < argc; i++) {
    printf(
        "\t\targ[%d] = %s"
        "\t// %s\n",
        i, argv[i], item(i).c_str());
  }
  printf("\t================================================\n");
  printf("\n\n");
  //
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int help(int argc, char** argv) {
  if (argc < 1)
    return -1;
  //
  printf("Test_CamCtrl usage:\n");
  printf("\n");
  printf("\t# %s", argv[0]);
  for (uint32_t i = 1; i < (uint32_t)(Item::total_number); i++)
    printf(" %s", item(i).c_str());
  printf("\n\n");
  //
  uint32_t const item_total_number = (uint32_t)Item::total_number;
  //
  std::vector<std::string> log_pos;
  //
  // log_pos store log position strings for Item-Dependency
  // i.e.
  //   std::string log_pos0("");
  //   std::string log_pos1(" |--");
  //   std::string log_pos2("     |--");
  //   ...
  {
    std::string log_pos_new("");
    uint32_t item_num = (item_total_number > 0) ? (item_total_number - 1) : (0);
    uint32_t pad_num = 0;
    for (uint32_t i = 0; i < item_num; i++) {
      log_pos_new.clear();
      pad_num = (i > 1) ? (i - 1) : (0);
      for (uint32_t p = 0; p < pad_num; p++)
        log_pos_new.append("    ");  // length is len_of_pad = 4
      if (i > 0)
        log_pos_new.append(" |--");  // length is len_of_pad = 4
      log_pos.push_back(log_pos_new);
    }
  }
  //
  uint32_t local_log_pos_idx[item_total_number] = {0};
  //
  uint32_t const len_of_tab = 8;
  //
  uint32_t const num_of_pad = (item_total_number - 2);
  uint32_t const len_of_pad = 4;
  uint32_t const len_of_item =
      8;  // e.g. "[Config]", "[ParamA]", ... ; exclude "[TestCase]"
  uint32_t pos_of_item_align = (num_of_pad * len_of_pad) + len_of_item;
  pos_of_item_align = ((pos_of_item_align / len_of_tab) + 1) *
                      len_of_tab;  // pad to the next tab-position
  //
  auto print_msg = [&](Item this_item, Item depend_on_item, const char* c_value,
                       const char* c_description) -> void {
    std::string str_item("");
    std::string str_value(c_value);
    std::string str_description(c_description);
    // edit item
    if ((uint32_t)this_item < item_total_number) {
      uint32_t target_log_pos_idx = 0;
      if (this_item > Item::cas && (uint32_t)depend_on_item < item_total_number)
        target_log_pos_idx =
            local_log_pos_idx[(uint32_t)depend_on_item] +
            1;  // local_log_pos_idx[Item::cas] always be 0 for log_pos0
      if (target_log_pos_idx < log_pos.size())
        local_log_pos_idx[(uint32_t)this_item] = target_log_pos_idx;
      if (local_log_pos_idx[(uint32_t)this_item] < log_pos.size())
        str_item.append(
            log_pos[local_log_pos_idx[(uint32_t)this_item]].c_str());
      if ((uint32_t)this_item < item_total_number)
        str_item.append(item((uint32_t)this_item).c_str());
      if (pos_of_item_align > str_item.length()) {
        uint32_t len_remain = pos_of_item_align - str_item.length();
        uint32_t pad_tab_num =
            (len_remain / len_of_tab) + ((len_remain % len_of_tab > 0) ? 1 : 0);
        for (uint32_t p = 0; p < pad_tab_num; p++)
          str_item.append("\t");
      } else {
        str_item.append("\t");
      }
    }
    // edit value
    {
      if (str_value.length() < len_of_tab)
        str_value.append("\t\t: ");
      else
        str_value.append("\t: ");
    }
    // edit description
    { str_description.append("\n"); }
    //
    printf("\t%s%s%s", str_item.c_str(), str_value.c_str(),
           str_description.c_str());
  };

  //
  //  print item log position :
  //  [TestCase]  always be log_pos0
  //  [Config]    almost be log_pos1 (since it depends on TestCase)
  //  [ParamX]    if depends on TestCase : log_pos1; if depends on Config :
  //  log_pos2 ; ...
  //
  //  e.g. ( Config depend on TestCase & ParamX depend on TestCase )
  //
  //      [TestCase]          ...
  //       |--[Config]        ...
  //       |--[ParamX]         ...
  //
  //  e.g. ( Config depend on TestCase & ParamX depend on Config )
  //
  //      [TestCase]          ...
  //       |--[Config]        ...
  //           |--[ParamX]    ...
  //
  //
  //  Edit Rule of Message :
  //  if Message_B depends on Message_A
  //  execute print_msg(Message_A) before print_msg(Message_B)
  //

  // for 0 : Normal-Streaming
  print_msg(Item::cas, Item::unknown, "0",
            "Normal-Streaming with a timeout setting");
  print_msg(Item::cfg, Item::cas, "NULL", "without type assignment");
  print_msg(Item::cfg, Item::cas, "N", "with type assignment");
  print_msg(Item::p_a, Item::cas, "NULL", "timeout after 1 second");
  print_msg(Item::p_a, Item::cas, "N>0", "timeout after N second(s)");
  printf("\n");

  // for 1 : Manual-Streaming
  print_msg(Item::cas, Item::unknown, "1",
            "Manual-Streaming with a timeout setting");
  print_msg(Item::cfg, Item::cas, "NULL", "without type assignment");
  print_msg(Item::cfg, Item::cas, "N", "with type assignment");
  print_msg(Item::p_a, Item::cas, "NULL", "timeout after 1 second");
  print_msg(Item::p_a, Item::cas, "N>0", "timeout after N second(s)");
  printf("\n");

#if 1  // for example
  // for 88888888 : Example-Only (Crop-Operation)
  print_msg(Item::cas, Item::unknown, "88888888",
            "Example-Only (Crop-Operation)");
  print_msg(Item::cfg, Item::cas, "0", "Center");
  print_msg(Item::p_a, Item::cfg, "N<=100", "precentage, i.e. N%");
  print_msg(Item::cfg, Item::cas, "1", "NON-Center");
  print_msg(Item::p_a, Item::cfg, "0", "Left_Top");
  print_msg(Item::p_a, Item::cfg, "1", "Right_Top");
  print_msg(Item::p_a, Item::cfg, "2", "Left_Bottom");
  print_msg(Item::p_a, Item::cfg, "3", "Right_Bottom");
  print_msg(Item::p_b, Item::cfg, "N>0", "in (N)X, e.g. N=2 means in 2X");
  print_msg(Item::cfg, Item::cas, "2", "Symmetry & fixed-size:WxH=100x100");
  print_msg(Item::p_a, Item::cfg, "0", "flip, aligned center in Horizontal");
  print_msg(Item::p_b, Item::p_a, "N>0", "the first-point of X-axis");
  print_msg(Item::p_a, Item::cfg, "1", "mirror, aligned center in Vertical");
  print_msg(Item::p_b, Item::p_a, "N>0", "the first-point of Y-axis");
  print_msg(Item::cfg, Item::cas, "999999999",
            "Arbitrary with a random assignment");
  printf("\n");
#endif

  //
  printf("\n");
  //
  info(argc, argv);
  //
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int main_test_CamCtrl(int argc, char** argv) {
  if (argc < 2)
    return help(argc, argv);
  else
    info(argc, argv);
  //
  int test_case = atoi(argv[1]);
  //
  int config = -1;
  if (argc >= 3)
    config = atoi(argv[2]);
  //
  int param_a = -1;
  if (argc >= 4)
    param_a = atoi(argv[3]);
  //
  switch ((TestCase)test_case) {
    case TestCase::NormalStreaming:
    case TestCase::ManualStreaming: {
      int32_t exe_sec = 1;        // default execution duration : 1 sec
      int32_t const open_id = 0;  // 22;
      int32_t const log_level = 1;
      int32_t const log_level_i = 1;
      uint32_t type = 0;
      uint32_t inv_ms = 100;
      //
      if (config > 0)
        type = (uint32_t)config;
      TestCamCtrl test_cam_ctrl(open_id, log_level, log_level_i, type, inv_ms);
      //
      printf("TestCamCtrl.open() +++\n");
      test_cam_ctrl.open();
      printf("TestCamCtrl.open() ---\n");
      if (param_a > exe_sec)
        exe_sec = param_a;
      //
      printf("\n");
      printf(
          "++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++\n");
      while (exe_sec) {
        printf("CountingDown:\t%d\t", exe_sec);
#if 0
                    int sub_cnt = 10;
                    while (--sub_cnt) {
                        usleep(100000);
                        printf(".");
                    }
                    printf("\n");
#else
        printf("\n");
        usleep(1000000);
#endif
        --exe_sec;
      }
      printf(
          "----------------------------------------------------------------\n");
      printf("\n");
      //
      printf("TestCamCtrl.close() +++\n");
      test_cam_ctrl.close();
      printf("TestCamCtrl.close() ---\n");
      //
      printf("\n");
      printf("\n");
      TestCamCtrl::Result res = test_cam_ctrl.end();
      printf(
          "################################################################\n");
      printf("Type:[%d]\tDone:(%d)\t-\tENQ:%d\tDEQ:%d\n", res.type, res.done,
             res.cntENQ, res.cntDEQ);
      printf(
          "################################################################\n");
      int32_t times = 3;
      while (times--)
        printf("Result:%s\n", (res.done == 1) ? "PASS" : "FAIL");
      printf(
          "################################################################\n");
      printf("\n");
      printf("\n");
    } break;
    // case 1: break;
    default:
      printf("\n\n\n !!!!!!!! TEST_CASE (%d) NOT DEFINED !!!!!!!! \n\n\n",
             test_case);
      return help(argc, argv);
  }
  //
  return 0;
}

};  // namespace camctrltest
};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
