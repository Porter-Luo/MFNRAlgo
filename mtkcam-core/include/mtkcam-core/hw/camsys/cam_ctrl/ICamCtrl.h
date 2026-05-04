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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_CTRL_ICAMCTRL_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_CTRL_ICAMCTRL_H_

#include <optional>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-core/feature/aiseg/aiseg_hal.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/ICamCoordinatorAgent.h"
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-core/pipeline/utils/P1/Type.h"
#include "mtkcam-interfaces/feature/zoomoverride/IZoomOverrideMgr.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
enum REQ_ID_DEF : int32_t {
  REQ_ID_UNDEF = ((int32_t)(-1)),
};

enum LAUNCH_RESULT : int32_t {
  LAUNCH_RESULT_OK = ((int32_t)(0)),
  LAUNCH_RESULT_CFG_FAIL = ((int32_t)(-1)),
  LAUNCH_RESULT_START_FAIL = ((int32_t)(-2)),
  LAUNCH_RESULT_INVALID_OPERATION = ((int32_t)(0xBAD2FEED)),
};

enum CAM_CTRL_MODE {
  CAM_CTRL_MODE_NORMAL = 0,
  CAM_CTRL_MODE_SIMPLE,   // for simple data receiving
  CAM_CTRL_MODE_TRIVIAL,  // for trivial control/result
  CAM_CTRL_MODE_OFFLINE,  // for raw-in without sensor
  //
  CAM_CTRL_MODE_MAX
};
static_assert(CAM_CTRL_MODE_MAX <= 0xFF, "CAM_CTRL_MODE_MAX > 0xFF");

enum CAM_CTRL_TYPE {
  CAM_CTRL_TYPE_COMMON = 0x0,
  CAM_CTRL_TYPE_ODT,
  CAM_CTRL_TYPE_INTERNAL_VERIFICATION,
  //
  CAM_CTRL_TYPE_MAX
};
static_assert(CAM_CTRL_TYPE_MAX <= 0xFF, "CAM_CTRL_TYPE_MAX > 0xFF");

enum CAM_CTRL_TYPE_EX {
  CAM_CTRL_TYPE_EX_DEFAULT = 0x0,
  CAM_CTRL_TYPE_EX_BIT_FIELD = 0xFFFFFF00,
};

enum CAM_CTRL_REPLY_MODE {
  CAM_CTRL_REPLY_NONE = 0x0,
  CAM_CTRL_EARLY_REPLY,
  CAM_CTRL_PARTIAL_REPLY,
};

/******************************************************************************
 *
 ******************************************************************************/
class CamCtrlJob {
 public:
  enum JobStatus : int32_t {
    JOB_NO_ERROR = 0,
    JOB_ERROR,
    JOB_NO_BUFFER,
  };

 public:
  explicit CamCtrlJob(int32_t qid = REQ_ID_UNDEF) : mQid(qid) {}
  virtual ~CamCtrlJob() = default;

 public:
  int32_t mQid = REQ_ID_UNDEF;
  int32_t mRid = REQ_ID_UNDEF;
  //
  std::vector<int32_t> mFrameSet;
  //
  std::vector<mtk::hal3a::v1_0::mtk_hal3a_metaset*> mMetaSet;
  //
  std::vector<pipemgr::isp7::DataInfo> mInfoSet;
  //
  mtk_halisp_metaset mTuneCtrlMetaSet;
  mtk_halisp_metaset mTuneCtrlMetaSetEx;
  mtk_halisp_metaset mTuneResultMetaSet;
  //
  bool mIsMaster = false;
  //
  CAM_CTRL_REPLY_MODE mReplyMode = CAM_CTRL_REPLY_NONE;
  //
  JobStatus mStatus = JOB_NO_ERROR;
  //
  std::vector<std::string> mvFilePath;
  std::string mRegFilePath = "";
  std::optional<std::vector<unsigned char>> mopP1Reg;
  //
  int64_t mSyncId = -1;
  // vhdr
  int32_t mOdtValidExpNum = 0;
  int32_t mSeamlessSwitchSensorMode = -1;
  // true: prolong, false: disable
  std::optional<bool> mopProlongFrameLength = std::nullopt;
  int32_t mValidExpNum = 0;
  int32_t mMaxVhdrExpNum = 0;
  bool mbVhdrFusEnable = true;
  bool mbDolFusEnable = true;
  NSCam::v3::pipeline::NSP1Node::VHDR_TYPE mVhdrType =
    NSCam::v3::pipeline::NSP1Node::TYPE_NONE;
  std::vector<NSCam::TuningUtils::eSensorExp> mvExp;
  int32_t mVhdrExpOrder = MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE;
  std::vector<int32_t> mvBufferIdx;
  NSCam::TuningUtils::eSensorId mESensorId =
        NSCam::TuningUtils::eSensorId::kMAIN;
  int mCellNum = 0;
  bool mIsRgbwDual = false;
  pipemgr::isp7::MWFormat::mtk_cam_hdr_timestamp_info mHdrTimestamp;
  // normal seamless
  MSize mTargetSensorSize;
  MUINT8 mSensorPattern = 0;
  MBOOL mbAbandonMode = MFALSE;
  MBOOL mbSwStandby = MFALSE;
  //
  int32_t mSelector = -1;
  //
  std::optional<int64_t> mOptApuTokenId;
  int32_t mSensorId = -1;
  //
  bool mbIsTestPatternMode = false;
  bool mbRestreaming = false;
  bool mbSuspend = false;
  bool mbRawSwitchOn = false;
  bool mbRawSwitchOff = false;
  //
  int32_t mPreDummyCount = 0;
  // true: prolong, false: no action
  bool mbPreDummyProlongFrameLength = false;
  //
  bool mFrameSyncMaster = false;
  //
  bool mClearCache = false;
  bool mbEarlyDispatch = false;
  // indicate need private imgo buffer
  std::optional<bool> mIsNeedImgo = std::nullopt;
  //
  std::shared_ptr<Feature::ZoomOverrideP1Need> mpZoomOverrideP1Need;
  float mZoomRatio = 0.0;
  bool mbOverrideP1Crop = false;
  int32_t hwDebugStatus = 0;
  //
  MRect mYuvR1Crop;
  MRect mYuvR3Crop;
};

/******************************************************************************
 *
 ******************************************************************************/
class ICamCtrlJobber {
 public:
  virtual ~ICamCtrlJobber() = default;

 public:
  virtual int32_t id(void) = 0;
  virtual int32_t assign(std::shared_ptr<CamCtrlJob> const& rspJob) = 0;
  //
  // user can get and use this shared_ptr<CamCtrlJob>
  // after call acquireJobLock()
  virtual std::shared_ptr<CamCtrlJob> acquireJobLock(
      std::string const& rUserStr) = 0;
  //
  // user must make sure all reference of shared_ptr<CamCtrlJob> had done
  // before call releaseJobUnlock()
  virtual bool releaseJobUnlock(std::shared_ptr<CamCtrlJob>& rSpJob) = 0;
  virtual bool isEmpty(void) = 0;
  virtual bool isInUse(std::string const& rUserStr) = 0;
  virtual std::string const& getUser(void) = 0;

 public:
  static std::shared_ptr<ICamCtrlJobber> createJobber(void);
  static std::shared_ptr<ICamCtrlJobber> createJobber(
      std::shared_ptr<CamCtrlJob> const& rspJob);
};

/******************************************************************************
 *
 ******************************************************************************/
class ICamCtrlNotify {
 public:
  virtual ~ICamCtrlNotify() = default;

 public:
  virtual void requestSubmission(void) = 0;
  virtual void setupSubmission(std::shared_ptr<CamCtrlJob>& rspJob) = 0;
  virtual void enqueSubmission(std::shared_ptr<CamCtrlJob>& rspJob) = 0;
  virtual void replySubmission(std::shared_ptr<CamCtrlJob> const& rspJob) = 0;
  virtual void dropSubmission(std::shared_ptr<ICamCtrlJobber>& rspJobber) = 0;
  virtual void dequeSubmission(std::shared_ptr<ICamCtrlJobber>& rspJobber) = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
class CamCtrlParam {
 public:
  CamCtrlParam() = default;
  virtual ~CamCtrlParam() = default;

 public:
  int32_t mOpenId = (-1);
  uint32_t mMode = static_cast<uint32_t>(CAM_CTRL_MODE_NORMAL);
  uint32_t mType = static_cast<uint32_t>(CAM_CTRL_TYPE_COMMON);
  bool mBatchLogEn = true;
  std::vector<int32_t> mSensorIdList;
  bool mIsYuvSensor = false;
  bool mIsExternalIsp = false;
  bool mbDisableInflightPad = false;
};

/******************************************************************************
 *
 ******************************************************************************/
class CamCtrlInit {
 public:
  CamCtrlInit() = default;
  virtual ~CamCtrlInit() = default;

 public:
  bool mEnableSecure = false;
  int32_t mbTraceDebug = 0;
  NSCam::SecType mSecType = (SecType::mem_normal);
  uint64_t mSecStatus = 0;  // unsigned long long
  //
  uint32_t mDebugScanLineMask = 0x0;
  //
  uint8_t mBatchNum = 0;
  uint32_t mMaxVhdrExpNum = 0;
  MINT32 mCfgValidExpNum = 0;
  int32_t mRGBWOutputMode = 0;
  bool mbVhdrFusEnable = true;
  camsys::camcoordinator::SyncExpBase mExposureBase =
      camsys::camcoordinator::SYNC_EXP_BASE_DEFAULT;
  //
  uint32_t mTuneCtrlStage = 0;
  uint32_t mTuneCtrlAction = 0;
  //
  NSCam::IMetadata mCfgAppMeta;
  NSCam::IMetadata mCfgHalMeta;
  //
  uint32_t mSensorMode = 0;
  uint32_t mSensorFps = 0;
  MSize mSensorSize;
  bool mbIsOfflineSync = false;
  bool mbIsLaggingLaunch = false;
  //
  bool mbLockOis = false;
  std::shared_ptr<NSCam::Utils::SensorProvider> mpSensorDataProvider;
  //
  aiseg_config_setting_t mAisegConfigSetting;
  //
  uint64_t mPublicNodeIds = 0;
  //
  bool mIsFlushReCfg = false;
  int32_t mFlushReCfgFrameNo = (-1);
};

/******************************************************************************
 *
 ******************************************************************************/
class CamCtrlPreStart {
 public:
  CamCtrlPreStart() = default;
  virtual ~CamCtrlPreStart() = default;

 public:
  int32_t mFrameNo = (-1);
  uint32_t mSensorMode = 0;
  MSize mSensorSize;
  bool mbIsLagging = false;
  bool mbIsRawSwitch = false;
  bool mbIsOfflineSync = false;
  bool mbVhdrFusEnable = true;
  bool mbDolFusEnable = true;
  NSCam::IMetadata mAppMeta;
  NSCam::IMetadata mHalMeta;
};

/******************************************************************************
 *
 ******************************************************************************/
class CamCtrlStart {
 public:
  CamCtrlStart() = default;
  virtual ~CamCtrlStart() = default;

 public:
  bool mIsNeedPad = true;
  bool mbP1Only = false;
};

/******************************************************************************
 *
 ******************************************************************************/
class CamCtrlCfg {
 public:
  class AppointData {
   public:
    enum BufUsage : uint32_t {
      Undefined = 0,
      Reference_DMA,  // reference to PrivateDma eDma
      RawInOverwrite,
    };
    enum BufSrc : uint32_t {
      Unknown = 0,
      UserProvided,
      PrivateNormal,     // mem_normal
      PrivateProtected,  // mem_protected
      PrivateSecure,     // mem_secure
    };
    AppointData()
        : eUsage(BufUsage::Undefined),
          eDma(NSCam::camsys::camcoordinator::PrivateDma::CFG),
          eNode(NSCam::camsys::pipemgr::isp7::NODE_ID_UNKNOWN),
          eSrc(BufSrc::Unknown) {}
    AppointData(
        NSCam::camsys::camctrl::CamCtrlCfg::AppointData::BufUsage const& rUsage,
        NSCam::camsys::camcoordinator::PrivateDma const& rDma,
        NSCam::camsys::pipemgr::isp7::NodeId const& rNode,
        NSCam::camsys::camctrl::CamCtrlCfg::AppointData::BufSrc const& rSrc)
        : eUsage(rUsage), eDma(rDma), eNode(rNode), eSrc(rSrc) {}
    virtual ~AppointData() = default;
    NSCam::camsys::camctrl::CamCtrlCfg::AppointData::BufUsage eUsage;
    NSCam::camsys::camcoordinator::PrivateDma eDma;
    NSCam::camsys::pipemgr::isp7::NodeId eNode;
    NSCam::camsys::camctrl::CamCtrlCfg::AppointData::BufSrc eSrc;
  };

 public:
  CamCtrlCfg() = default;
  virtual ~CamCtrlCfg() = default;

 public:
  std::weak_ptr<ICamCtrlNotify> mwpNotify;
  ICamCtrlNotify* mpP1OfflineNotify;
  std::vector<AppointData> mvAppointData;
  //
  bool mbInitRequest = false;
  bool mIsEarlyReply = false;
  bool mbEarlyDispatch = false;
  //
  NSCam::IMetadata mReCfgHalMeta;
  int32_t mReCfgFrameNo = (-1);
  bool mIsFlushReCfg = false;
  //
  bool mbApuDirectCouple = false;
};

/******************************************************************************
 *
 ******************************************************************************/
class CamCtrlStop {
 public:
  CamCtrlStop() = default;
  virtual ~CamCtrlStop() = default;

 public:
  int32_t mFrameNo = (-1);
  bool mbP1Only = false;
  bool mbIsLowtoHigh = false;
};

/******************************************************************************
 *
 ******************************************************************************/
class ICamCtrl {
 public:
  virtual ~ICamCtrl() = default;

 public:
  virtual void open(CamCtrlParam const& rParam) = 0;
  virtual void close(void) = 0;
  //
  virtual int32_t init(CamCtrlInit const& rInit) = 0;
  virtual void uninit(void) = 0;
  //
  virtual void prestart(CamCtrlPreStart const& rPreStart) = 0;
  //
  virtual int32_t config(CamCtrlCfg const& rCfg) = 0;
  //
  virtual int32_t start(CamCtrlStart const& rStart) = 0;
  virtual void stop(CamCtrlStop const& rStop) = 0;
  virtual int32_t startStream(CamCtrlStart const& rStart) = 0;
  virtual void stopStream(CamCtrlStop const& rStop) = 0;
  //
  virtual bool preEnQ(std::shared_ptr<ICamCtrlJobber>& rspJobber) = 0;
  virtual bool tryEnQ(std::shared_ptr<ICamCtrlJobber>& rspJobber) = 0;
  //
  virtual bool available(void) = 0;
  //
  virtual int32_t doInitPad(void) = 0;
  virtual void resumePeripheral(void) = 0;
  virtual void waitPeripheralDone(void) = 0;
  //
  virtual void setAgent(
      std::shared_ptr<
          NSCam::camsys::camcoordinator::ICamCoordinatorAgent> const&
          rspAgent) = 0;
  virtual int32_t sendFrameInfo(int32_t const sensorId, uint32_t const frameNo,
                              IMetadata& appMeta, IMetadata& halMeta) = 0;
  virtual bool acquireNextRequest(uint32_t const sensorId,
                                  uint32_t const frameNo) = 0;
  virtual void waitResumeOK(uint32_t const sensorId,
                            uint32_t const frameNo) = 0;
  virtual int32_t notifyDrop(
      NSCam::camsys::camcoordinator::SyncResultInputParams const& input) = 0;
  virtual void preFlush(int32_t const sensorId) = 0;

 public:
  static std::shared_ptr<ICamCtrl> createInstance(void);
};

/******************************************************************************
 *
 ******************************************************************************/
class IEvtListener {
 public:
  class Msg {
   public:
    enum ID : int32_t {
      ID_UNKNOWN = 0,
      ID_SOF,
      ID_DUE,
    };
    struct Sof {
      uint32_t SofIdx = 0;
      uint32_t ProcessingNum = 0;      // sensor-view frame_sequence
      uint32_t RealFrameSequence = 0;  // camsys reported frame_sequence
    };

   public:
    explicit Msg(ID const& rId) : mId(rId) {}
    Msg() = delete;
    virtual ~Msg() = default;

   public:
    enum ID mId = ID_UNKNOWN;
    union {
      Sof sof;
    };
  };

 public:
  virtual ~IEvtListener() = default;

 public:
  virtual void signal(std::unique_ptr<Msg>&& msg) = 0;
};

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_CTRL_ICAMCTRL_H_
