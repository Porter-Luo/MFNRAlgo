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

#ifndef PIPELINE_HWNODE_P1_INCLUDE_P1NODEIMP_H_
#define PIPELINE_HWNODE_P1_INCLUDE_P1NODEIMP_H_

#define LOG_TAG "MtkCam/P1NodeImp"

#include "P1Common.h"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

using NSCam::camsys::camctrl::CamCtrlJob;
using NSCam::camsys::camctrl::ICamCtrl;
using NSCam::camsys::camctrl::ICamController;
using NSCam::camsys::camctrl::ICamCtrlJobber;
using NSCam::camsys::camctrl::ICamCtrlNotify;

using std::lock_guard;
using std::mutex;
using std::thread;
using std::unique_lock;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

enum DB : int32_t {
  DB_CC_OK,
  DB_CC_CFG_FAIL,
  DB_CC_START_FAIL,
  DB_CC_INVALID_OPERATION,
  //
  DB_MW_INVALID_OPERATION_START,
  DB_MW_INVALID_OPERATION_STREAM = DB_MW_INVALID_OPERATION_START,
  DB_MW_INVALID_OPERATION_CROP,
  DB_MW_INVALID_OPERATION_USE_CASE,
  DB_MW_NO_CONFIG_BEFORE_QUEUE,
  DB_MW_MASTER_WITHOUT_OUT_IMG_STREAM,
  DB_MW_ZSL_WITHOUT_EARLY_HAL_META,
};

enum CC_RES : int32_t {
  CC_RES_OK = ((int32_t)(NSCam::camsys::camctrl::LAUNCH_RESULT_OK)),
  CC_RES_CFG_FAIL = ((int32_t)(NSCam::camsys::camctrl::LAUNCH_RESULT_CFG_FAIL)),
  CC_RES_START_FAIL =
      ((int32_t)(NSCam::camsys::camctrl::LAUNCH_RESULT_START_FAIL)),
  CC_RES_INVALID_OPERATION =
      ((int32_t)(NSCam::camsys::camctrl::LAUNCH_RESULT_INVALID_OPERATION)),
};

class Frame;
class InFlightFrameManager;
class FrameInfo;
class P1DeliverMgr;
struct FrameJob;

class P1NodeImp : public BaseNode,
                  public P1Node,
                  public ICamCtrlNotify,
                  public std::enable_shared_from_this<P1NodeImp> {
 public:
  friend class Stream;
  friend class Meta;
  friend class FrameImageStreamHandler;
  friend class S_Queue;
  friend class S_PreQueue;
  friend class S_Enque;
  friend class S_Deque;
  friend class S_EarlyDispatch_Deque;
  friend class S_EarlyCallback;
  friend class S_Deque_LowLatency;
  friend class S_Drop;
  friend class S_Flush;
  friend class S_Deliver;
  friend class S_Store;
  friend class P1DeliverMgr;
  friend class Frame;
  friend class FrameInfo;
  friend class SubFrame;
  friend class InFlightFrameManager;

  P1NodeImp();
  virtual ~P1NodeImp();

  virtual void* getNativeHandle() { return this; }
  virtual int32_t config(ConfigParams const& rParams);
  virtual int32_t init(InitParams const&);
  camsys::camcoordinator::AgentKey_T getCamAgentKey() const override;
  virtual int32_t uninit();
  virtual int32_t flush();
  virtual int32_t flush(std::shared_ptr<IPipelineFrame> const& pFrame);
  virtual int32_t queue(std::shared_ptr<IPipelineFrame> pFrame);
  virtual int32_t setNodeCallBack(
      std::shared_ptr<INodeCallbackToPipeline> pCallback);

  // ICamCtrl
  void requestSubmission() override;
  void setupSubmission(std::shared_ptr<CamCtrlJob>&) override;
  void enqueSubmission(std::shared_ptr<CamCtrlJob>&) override;
  void replySubmission(const std::shared_ptr<CamCtrlJob>&) override;
  void dropSubmission(std::shared_ptr<ICamCtrlJobber>&) override;
  void dequeSubmission(std::shared_ptr<ICamCtrlJobber>&) override;

 public:
  inline uint32_t getLogSerial(const LOG_TYPE tag) {
    return mLogSerialMgr.getLogSerial(tag);
  }

 private:
  MVOID queueThread();
  int32_t hardwareOps_start(MINT32 frameNo = -1,
                            bool isQueueAfterFlush = false);
  int32_t hardwareOps_request(std::shared_ptr<FrameJob>&, MINT32, Frame&);
  int32_t hardwareOps_stop();
  int32_t hardwareOps_try_enque(std::shared_ptr<FrameJob>& frameJob, Frame&);
  int32_t hardwareOps_enque(std::shared_ptr<FrameInfo>&,
                            std::shared_ptr<FrameJob>& frameJob);
  int32_t hardwareOps_deque(std::shared_ptr<ICamCtrlJobber>&);
  int32_t hardwareOps_suspend(MINT32 frameNo, bool p1Only = false);
  int32_t hardwareOps_resume(const Frame&, bool p1Only = false);
  int32_t parseFrame(std::shared_ptr<IPipelineFrame>&,
                     std::pair<MINT32, bool> = std::pair<MINT32, bool>(-1,
                                                                       false));
  int32_t check_config(ConfigParams const& rParams);
  int32_t validStream(ConfigParams const& rParams);
  int32_t releaseFrame(std::shared_ptr<Frame>&);
  int32_t updateMetadata();
  MVOID dispatch(const std::shared_ptr<IPipelineFrame>& pFrame);
  MVOID config_dump();
  const char* getClassName() { return mClassName; }
  int32_t querySensorStaticInfo();
  MUINT32 querySensorRollingShutter(MUINT32);
  bool initGyroMV();
  bool initGyroMV(uint16_t dma, MSize size);
  void resetGyroMV(bool p1Only = false);
  int32_t handleFlush();
  int32_t setupJobber(std::shared_ptr<FrameJob>&,
                      Frame&,
                      std::shared_ptr<ICamCtrlJobber>&,
                      bool,
                      std::ostringstream*);
  void triggerP1db(int32_t err) {
    const char* crkey = [err]() {
      switch (err) {
        case DB_CC_INVALID_OPERATION:
          return "Operation Err \nCRDISPATCH_KEY:P1Node";
        case DB_CC_START_FAIL:
          return "SensorPipe Start Fail \nCRDISPATCH_KEY:PipeMgr";
        case DB_MW_INVALID_OPERATION_STREAM:
          return "MW config/request mismatch "
                 "\nCRDISPATCH_KEY:Pipeline=Pipeline";
        case DB_MW_INVALID_OPERATION_CROP:
          return "MW crop size less than buffer size "
                 "\nCRDISPATCH_KEY:Pipeline=Pipeline";
        case DB_MW_NO_CONFIG_BEFORE_QUEUE:
          return "MW no config before queue "
                 "\nCRDISPATCH_KEY:Pipeline=Pipeline";
        case DB_MW_MASTER_WITHOUT_OUT_IMG_STREAM:
          return "MW master cam without OutImgStream "
                 "\nCRDISPATCH_KEY:Pipeline=Pipeline";
        case DB_MW_INVALID_OPERATION_USE_CASE:
          return "MW stream with invalid use case"
                 "\nCRDISPATCH_KEY:Pipeline=Pipeline";
        case DB_MW_ZSL_WITHOUT_EARLY_HAL_META:
          return "MW zsl frame no need to pass P2S"
                 "\nCRDISPATCH_KEY:Pipeline=Pipeline";
        default:
          return "CRDISPATCH_KEY:P1Node";
      }
    }();
    triggerdb(IPipelineNode::TriggerDB{.msg = crkey,
                                       .err = -EINVAL,
                                       .needDumpCallstack = true,
                                       .needTerminateCurrentProcess = true});
  }

  void setLaunchState(MUINT8 state) {
    std::lock_guard<std::mutex> l(mLaunchSatateLock);
    P1_DETAIL_LOGD(mLogLevel, "Cam::%d setLaunchState : (%d)->(%d)",
                   getOpenId(), mLaunchState.load(std::memory_order_acquire),
                   state);
    mLaunchState.store(state, std::memory_order_release);
    return;
  }
  MUINT8 getLaunchState(void) {
    std::lock_guard<std::mutex> l(mLaunchSatateLock);
    P1_DETAIL_LOGD(mLogLevel, "Cam::%d getLaunchState : %d", getOpenId(),
                   mLaunchState.load(std::memory_order_acquire));
    return mLaunchState.load(std::memory_order_acquire);
  }
  bool isEnableOdt() {
    return mpOdt != nullptr && mpOdt->is_enable();
  }
  // get gyro/ois sensor data
  MBOOL getGyroSensorData(vector<Utils::SensorData>& gyroSensorData) {
    if (mEnableGyroMV) {
      if (mpSensorDataProvider != nullptr) {
        MBOOL gyroValid = mpSensorDataProvider->getAllSensorData(
          NSCam::Utils::SENSOR_TYPE_GYRO, gyroSensorData);
        return gyroValid;
      }
    }
    return MFALSE;
  }
  MBOOL getOisSensorData(vector<Utils::SensorData>& oisSensorData) {
    if (mEnableOis) {
      if (mpSensorDataProvider != nullptr) {
        MBOOL oisValid = mpSensorDataProvider->getAllSensorData(
          mOisType, oisSensorData);
        return oisValid;
      }
    }
    return MFALSE;
  }
  // Ois Sensor
  void enableAndLockOisSensor(const bool& bNeedLock);
  void disableOisSensor(void);
  //
  void getActive2SensorTransformMatrix(
    uint32_t sensorMode, NSCamHW::HwMatrix& mat);
  void getSensor2ActiveTransformMatrix(
    uint32_t sensorMode, NSCamHW::HwMatrix& mat);
  void notifySensorPowerOn(void);
  void notifyDrop(Frame&);
  void notifyDrop(int frameNo, bool isFlush, bool isBypass);
  //
  int getNCellNum(MUINT sensorMode);

  // member data
  std::atomic<int> mReqCnt = 0;
  std::mutex mPublicLock;
  std::mutex mReadyLock;
  std::mutex mPipelineCbLock;  // need to review
  mutable std::mutex mConfigRWLock;
  std::atomic<bool> mDisablePipelineCb = false;

  std::unique_ptr<std::thread> mQueueThd;
  std::vector<std::shared_ptr<Frame>> mFrameQ;
  std::condition_variable mQuecv;
  std::mutex mQueLock;
  bool mIsQuit = false;

  mutable std::mutex mInflightLock;

  std::shared_ptr<InFlightFrameManager> mInFlightMgr;
  std::shared_ptr<GlobalStreamConfiguration> mStreamCfg;
  std::shared_ptr<ICamController> mpCamCtrl;
  std::shared_ptr<FSC::FSCHal> mpFSC;

  mutable std::mutex mHwLock;

  bool mReadySwitch = true;
  std::mutex mSwitchLock;
  std::condition_variable mSwitchcv;

  bool mReadyNotifyResume = true;
  std::mutex mNotifyResumeLock;
  std::condition_variable mNotifyResumecv;

  //
  SensorParams mSensorParams;
  // RawParams mRawParams;
  MUINT8 mBurstNum = 0;
  MUINT8 mBatchNum = 0;

  std::weak_ptr<INodeCallbackToPipeline> mwpPipelineCb;
  std::atomic<int32_t> mLastFrameNum = -1;

  /**
   * maybe no need to set this DMA flag
   */

  MBOOL mEnableEISO = MFALSE;
  MBOOL mForceSetEIS = MFALSE;
  MUINT64 mPackedEisInfo = 0;
  MBOOL mEnableLCSO = MFALSE;
  MBOOL mEnableRSSO = MFALSE;
  MBOOL mEnableFSC = MFALSE;

  MBOOL mEnableGyroMV = MFALSE;
  MBOOL mbNeedMultiGyroMV = MFALSE;
  MSize mGyroMVCalSize{};
  // 2023.04.27 split gyro/sensor provider
  std::unordered_map<uint16_t, std::shared_ptr<NSCam::Utils::GyroMVProvider>>
      mGyroMVProviderMap;
  // use for ois sensor & query gyro/ois sensor data
  std::shared_ptr<NSCam::Utils::SensorProvider> mpSensorDataProvider;
  bool mEnableOis = false;
  Utils::eSensorType mOisType = Utils::SENSOR_TYPE_SOIS_WIDE_DATA;
  bool mbLockOis = false;
  bool mEnableAOV = false;

  /**
   * mEnableSecure is SecurityCam purpose.
   * It can notify all 3A module
   */
  MBOOL mEnableSecure = MFALSE;

  /**
   * trigger fast capture flow
   */
  MBOOL mEnableCaptureFlow = MFALSE;

  /**
   * mSecType can identify the secure type (TEE/MTEE)
   */
  SecType mSecType = SecType::mem_normal;

  /**
   * mSecStatusHeap is represented as secure handle to notify the secure data
   * source
   */
  std::shared_ptr<mcam::IImageBufferHeap> mSecStatusHeap;

  NSCam::IMetadata mCfgAppMeta{};
  NSCam::IMetadata mCfgHalMeta{};
  NSCam::IMetadata mReCfgAppMeta{};
  NSCam::IMetadata mReCfgHalMeta{};

  MUINT32 mSensorRollingSkewNs = P1_SENSOR_ROLLING_SKEW_UNKNOWN;

  /**
   * mLaunchSatateLock is lock for set/get launchstate
   * mLaunchState is help to record hw state
   */
  std::mutex mLaunchSatateLock;
  std::atomic<MUINT8> mLaunchState = LAUNCH_STATE::INACTIVE;
  std::shared_ptr<IOdtUtils> mpOdt;

 protected:  //// Data Members. (Hardware)
             //    shared_ptr<ICamCtrl> mpCamCtrl;
  MUINT8 mTimestampSrc = MTK_SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME;
  MRect mActiveArray;
  MUINT32 mPixelMode = 0;
  //
 protected:                 ////                    Data Members.
  struct HalSensorDeleter {
    void operator()(IHalSensor* pHalSensor) const {
      pHalSensor->destroyInstance(LOG_TAG);
    }
  };
  std::unique_ptr<IHalSensor, HalSensorDeleter> mpHalSensor;
  IHalSensorList* const mpHalSensorList = IHalSensorList::get();
  MUINT mSensorDev = 0;
  MUINT32 mInitReqSet = 0;  // the request set from user
  MUINT32 mInitReqNum = 0;  // the total number need to receive
  MUINT32 mInitReqCnt = 0;  // the currently received count
  MUINT32 mP1Qdepth = 1;
  MUINT32 mInitReqSetBackUp = 0;

  MINT32 mVirtualOpenId = 0;

  std::mutex mvReqLock;
  std::vector<std::shared_ptr<IPipelineFrame>> mvReq;
  std::unique_ptr<P1DeliverMgr> mpDeliverMgr;
  static constexpr auto mClassName = "P1NodeImp";
  MINT32 mDumpEn = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.feature.forceEnableIMGO",
      0);
  MINT32 mDumpCropEn = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.p1.dumpCrop",
      0);
  MINT32 mDepthCtrl = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.p1.depthCtrl",
      0);
  MINT32 mSuspendKick = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.p1.suspendKick",
      0);
  MINT32 mLogLevel = std::max(
      ::NSCam::Utils::Properties::property_get_int32("vendor.debug.camera.log",
                                                     0),
      ::NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.log.p1node", P1_LOG_LEVEL_DEFAULT));
  MINT32 mFakeTsEn = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.p1.fakeTimestamp", 0);
  bool mbSmvrLogEn = (::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log.p1smvrloglv", 0) > 0);
  bool mLogdEn = NSCam::Utils::ULog::isULogDetailsEnabled(
      NSCam::Utils::ULog::DETAILS_DEBUG);
  bool mLogDecKeyEn = NSCam::Utils::ULog::isULogDetailsEnabled(
    NSCam::Utils::ULog::DETAILS_DECISION_KEY);
  bool mCatLogEn = NSCam::Utils::ULog::isULogDetailsEnabled(
    NSCam::Utils::ULog::getULogModuleId(Utils::ULog::MOD_P1NODE_CAT),
    NSCam::Utils::ULog::DETAILS_DEBUG);
  std::atomic<MBOOL> mbHWconfiged = MFALSE;
  std::atomic<MBOOL> mbHWinited = MFALSE;
  std::shared_ptr<IResourceConcurrency> mspResConCtrl;
  IResourceConcurrency::CLIENT_HANDLER mResConClient =
      IResourceConcurrency::CLIENT_HANDLER_NULL;
  MBOOL mIsResConGot = MFALSE;
  MBOOL mLaggingLaunch = MFALSE;
  LogSerialNumMgr mLogSerialMgr;
  NSCam::SensorStaticInfo mSensorStaticInfo;
  MUINT32 mDebugScanLineMask = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.scanline.p1",
      0);
  DebugScanLine* mpDebugScanLine =
      mDebugScanLineMask != 0 ? DebugScanLine::createInstance() : nullptr;
  /* Record previous "debug.p1.pureraw_dump" prop value.
   * When current prop value is not equal to previous prop value, it will start
   * dump raw. When current prop value is > 0 value, it will dump continuous
   * raw. For example, assume current prop value is 10 ,it will start continuous
   * 10 raw dump.
   */
  MINT32 mPrevDumpProp = 0;
  MUINT32 mContinueDumpCount = 0;
  /* If current "debug.p1.pureraw_dump" prop value < 0, this variable will save
   * it. This variable is used to continuous magic number dump raws. For
   * example, assume current prop value is -20. When pipeline starts, it will
   * dump frames with magic num < 20.
   */
  MUINT32 mIndexRawDump = 0;
  MBOOL mIsLowLatency = MFALSE;
  MUINT8 mMaxVhdrExpNum = 0;
  MINT32 mCfgHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
  MINT32 mCfgValidExpNum = 0;
  bool mbDolFusEnable = true;
  bool mbVhdrFusEnable = true;
  MINT32 mLastHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
  std::unordered_map<MINT32, camsys::camcoordinator::CamsysConfigParams>
      mVhdrOdtCamsysConfigParamsMap;
  MINT32 mRGBWOutputMode = MTK_SENSOR_RGBW_OFF;
  MINT32 mbTraceDebug = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.p1.enable_systrace_log", 0);
  camsys::camcoordinator::SyncExpBase mExposureBase =
      camsys::camcoordinator::SYNC_EXP_BASE_DEFAULT;
  MBOOL mbNormalSeamlessConfig = MFALSE;
  bool mbApuDirectCouple = false;
  bool mIsNeed3ASync = false;
  bool mIsYuvSensor = false;
  bool mIsExternalIsp = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.preISP.yuvSensor", 0) != 0
    || NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.preISP.rawSensor", 0) != 0;
  std::unordered_map<MUINT32, MUINT32> mRollingShutterMap;
  MINT32 mMulticamMode = -1;
  std::unordered_map<uint16_t, AisegParams> mAisegParams;
  std::unordered_map<MUINT32, NSCamHW::HwMatrix> mActive2SensorMatrixMap;
  std::unordered_map<MUINT32, NSCamHW::HwMatrix> mSensor2ActiveMatrixMap;
  bool mbNeedCallbackCustomResult = false;
  bool mbNeedDropFrameDetection = false;
  MINT32 mMinAeTargetFps = 0;
  uint64_t mNodeIds = 0;
  bool mbEarlyDispatch = ::NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.p1.earlydispatch",
    1);
  std::atomic<uint32_t> mStoreState = STORE_STATE::DISABLE;
  bool mCrcResultEnable = false;
  std::atomic<bool> mbNeedFlush = false;
  std::mutex mTryEnQLock;
};

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_INCLUDE_P1NODEIMP_H_
