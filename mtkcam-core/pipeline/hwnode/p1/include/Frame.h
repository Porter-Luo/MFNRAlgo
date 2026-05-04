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
#ifndef PIPELINE_HWNODE_P1_INCLUDE_FRAME_H_
#define PIPELINE_HWNODE_P1_INCLUDE_FRAME_H_

#define LOG_TAG "MtkCam/P1NodeImp"

#include <optional>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
#include <condition_variable>

#include "FrameState.h"
#include "Meta.h"
#include "P1Common.h"
#include "P1NodeImp.h"
#include "Stream.h"

using NSCam::camsys::camctrl::CamCtrlJob;
using NSCam::Feature::ZoomOverrideP1Need;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

class SubFrame;
class FrameInfo;
class P1NodeImp;

struct FrameJob {
  MINT32 mQid;
  MINT32 mRid;
  std::vector<MINT32> mvFrameSet;
  MBOOL mIsMaster;
  std::vector<std::shared_ptr<FrameInfo>> mpJobInfo;
  std::vector<ImageSetting> mvImgSetting;
  std::unordered_map<StreamId_T, Meta_setting*> mMetaSettingMap;
  std::vector<mtk::hal3a::v1_0::mtk_hal3a_metaset> mvMetaSet;
  // [streamId <-> insert order] for easy access
  std::unordered_map<StreamId_T, camsys::pipemgr::isp7::NodeId> mStreamIdxMap;
  std::multimap<camsys::pipemgr::isp7::NodeId, camsys::pipemgr::isp7::DataInfo>
    mResultImgInfoMap;
  int64_t timestamp_boot = 0;
  int64_t timestamp_mono = 0;
  IMetadata* result_appMeta = nullptr;
  IMetadata* result_halMeta = nullptr;
  std::vector<std::string> mvFilePath;
  std::optional<std::vector<unsigned char>> mopP1Reg;
  MUINT mSensorMode = 0;
  MSize mTargetSensorSize;
  MUINT8 mSensorPattern;
  MBOOL mbAbandonMode = MFALSE;
  camsys::pipemgr::isp7::MWFormat::mtk_cam_hdr_timestamp_info mHdrTimestamp;
  MBOOL mbSwStandby = MFALSE;
  bool mClearCache = false;
  int32_t hwDebugStatus = 0;
};

enum class REQ_TYPE : int32_t {
  TYPE_NORMAL,
  TYPE_OPAQUE_IN,
  TYPE_OPAQUE_OUT,
  TYPE_YUV_IN,
  TYPE_ZSL,
  TYPE_RAWIN  // NDD
};

class Frame : public std::enable_shared_from_this<Frame> {
 public:
  enum STATUS {
    INIT = 0,
    PREQ,
    READY,  // ready to enq or drop
    ENQ,
    OK,    // Naming reviewed
    DEQ,   // for EarlyDispatch usage (TODO -> use OK)
    DONE,  // dispatch to p2 and applyrelease
    DROP,
    KICK,
    END  // remove frame in InFlightFrame list
  };
  struct FrameConfigParam {
    std::shared_ptr<GlobalStreamConfiguration> config = nullptr;
    std::shared_ptr<IPipelineFrame> pFrame;
    std::weak_ptr<P1NodeImp> p1_helper;
    MUINT8 batchNum = 0;
    MUINT8 burstNum = 0;
    MUINT32 id = 0;
    std::pair<MINT32, bool> optPreqCnt = std::pair<MINT32, bool>(-1, false);
    MINT32 dumpCropEn = 0;
    MBOOL isLowLatency = MFALSE;
    MBOOL isEarlyDispatch = MFALSE;
    MUINT sensorMode = 0;
  };

  void parseFrame();
  int32_t evaluateFrame(FrameConfigParam const& param);
  int32_t handleAction(bool update = true, bool init = false);
  void setStatus(STATUS status) {
    mStatus.store(status, std::memory_order_release);
  }
  STATUS getStatus() { return mStatus.load(std::memory_order_acquire); }
  MUINT32 Id() { return mUniqueId.load(std::memory_order_acquire); }
  int32_t setupCamCtrlJob(std::shared_ptr<CamCtrlJob>& pCtrlJob);
  void setupInfoSet(std::shared_ptr<CamCtrlJob>& pJob,
                    std::ostringstream* pOss);
  void updateFrameJob(const std::shared_ptr<CamCtrlJob>& spJob,
                      bool isReply = false);
  bool isReprocessing() const { return mIsReprocessed; }

  void setState(const FrameState* state) { FS = state; }
  void switchToDrop(bool update = true);
  MBOOL evaluateStream(void);
  MBOOL prepareMeta(void);
  int32_t acquireBuffer();
  void onDeviceTuning();
  MINT64 getRollingShutterSkew();

 private:
  void initState();
  const char* getClassName() { return mClassName; }
  int32_t performAction() {
    std::lock_guard<std::mutex> l(frmLock);
    if (FS == nullptr) {
      return -EINVAL;
    }
    auto ret_p = FS->prepare(*this);
    auto ret_e = FS->execute(*this);
    if (ret_p || ret_e) {
      if (FS->isAbleToDrop()) {
        drop();
      }
      MY_LOGE_IF(mConfig != nullptr,
              "[Cam%d] F(%d) %s: ret(prepare)=%d, ret(execute)=%d",
              mConfig->mOpenId, Id(), FS->getClassName(),
              ret_p, ret_e);
      return -EINVAL;
    }
    return 0;
  }
  void drop() {
    setState(&FrameState::instance<S_Drop>);
    FS->prepare(*this);
    FS->execute(*this);
  }
  //
 public:
  std::shared_ptr<GlobalStreamConfiguration> mConfig;
  std::vector<std::shared_ptr<SubFrame>> mvSubFrm;
  std::shared_ptr<IPipelineFrame> mpFrame;
  std::weak_ptr<P1NodeImp> mwp1_helper;
  MINT32 mbTraceDebug = 0;
  MBOOL mIsReprocessed = MFALSE;
  std::shared_ptr<FrameJob> mpFrameJob = std::make_shared<FrameJob>();
  std::pair<MINT32, bool> mOptPreqCnt{-1, false};
  MBOOL mIsLowLatency = MFALSE;
  MBOOL mIsStreamAcquired = MFALSE;
  MINT64 mSyncId = -1;
  MINT32 mSeamlessSwitchSensorMode = -1;
  MINT32 mHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
  MINT64 mSensorFeatureMode = NSIspTuning::ESensorFeature_rcfg_1exp_ne;
  MINT32 mValidExpNum = 0;
  MINT32 mAeTargetMode = 0;
  // true: prolong, false: disable
  std::optional<bool> mopProlongFrameLength = std::nullopt;
  MINT32 mOdtValidExpNum = 0;
  std::vector<TuningUtils::eSensorExp> mvSensorExp;
  std::vector<MINT32> mvSensorBufferIdx;
  int32_t mSensorStatus = MTK_P1_SENSOR_STATUS_NONE;  // suspend/resume
  int32_t mStreamingMode = MTK_MULTICAM_SENSOR_STREAMING_KEEP;  // sensor switch
  int32_t mSelector = -1;
  int64_t mApuTokenId = -1;
  MUINT8 mCaptureIntent = MTK_CONTROL_CAPTURE_INTENT_PREVIEW;
  bool mbIsTestPatternMode = false;
  bool mbIsDropFrame = false;
  bool mbNeedNotifyFrame = false;
  bool mbRawSwitchFrame = false;
  int32_t mPreDummyCount = 0;
  // true: prolong, false: no action
  bool mbPreDummyProlongFrameLength = false;
  bool mbIsStored = false;
  int32_t mLowFpsMode = MTK_MULTICAM_LOW_FPS_OFF;
  bool mbIsMaster = true;
  //
  bool mbEarlyDispatch = true;
  bool mbDispatchDone = false;
  bool mbReleaseDone = false;
  bool mbIsDrop = false;
  bool mbReadyDeque = false;
  std::condition_variable mCv_deq;
  std::mutex mQueLock;
  //
  bool mbVhdrFusEnable = true;
  bool mbDolFusEnable = true;
  MINT32 mNddStreamNum = 0;
  bool mbNotifyErase = false;
  MBOOL mbIsNddDone = true;
  //
  float mZoomRatio = 0.0;
  int32_t mcallbackZOS = MTK_ZOOM_OVERRIDE_MODE_P1_CALLBACK_ALL;
  std::shared_ptr<ZoomOverrideP1Need> mpZoomOverrideP1Need;
  bool mbOverrideP1Crop = false;
  MUINT8 mFlashMode = MTK_FLASH_MODE_OFF;
  //
  vector<Utils::SensorData> gyroSensorData;
  vector<Utils::SensorData> oisSensorData;
  //
  MRect mYuvR1Crop;
  MRect mYuvR3Crop;

 private:
  std::atomic<MUINT32> mUniqueId = 0;  // group Id
  MUINT8 mBatchNum = 1;
  MUINT8 mBurstNum = 1;
  std::atomic<STATUS> mStatus = STATUS::INIT;
  mutable std::mutex frmLock;
  const FrameState* FS = nullptr;
  static constexpr auto mClassName = "Frame";
  mutable std::mutex mActionMtx;
  MINT64 mRollingShutterSkew = P1_SENSOR_ROLLING_SKEW_UNKNOWN;
};

class SubFrame {
 public:
  struct reqStreamSet {
    std::unordered_map<STREAM_IMG,
                       std::vector<std::shared_ptr<P1ImageStreamInfo>>,
                       StreamEnumHash>
        img;
    std::unordered_map<STREAM_META,
                       std::shared_ptr<IMetaStreamInfo>,
                       StreamEnumHash>
        meta;
  };
  SubFrame(std::weak_ptr<P1NodeImp>& p1,
           std::shared_ptr<IPipelineFrame>& pframe,
           MINT32 index,
           const std::weak_ptr<Frame>& wpFrame);

  SubFrame(const SubFrame& s) = delete;
  SubFrame& operator=(const SubFrame& s) = delete;

  ~SubFrame() = default;
  std::shared_ptr<FrameInfo> getFrameInfo() { return mpFrameInfo; }
  int32_t buildFrameInfo(reqStreamSet& set);
  // Because of performance impact, we need to separate ImageBuffer acquire api
  // from buildFrameInfo
  int32_t acquireImageBufferFromFrameInfo();
  int32_t initImageBufferFromFrameInfo();
  // evaluate request type : QPAQUE,YUV reprocessing, normal
  int32_t evaluateReqType(reqStreamSet& set);
  REQ_TYPE getReqType() const { return mReqType; }
  MINT32 Id() { return mIdx; }
  MINT32 getFrameNo() { return mpframe->getFrameNo(); }

 private:
  const char* getClassName() { return mClassName; }
  std::shared_ptr<FrameInfo> mpFrameInfo;
  mutable std::mutex subfrmLock;
  std::weak_ptr<P1NodeImp> mwp1_helper;
  MINT32 mbTraceDebug = 0;
  std::shared_ptr<IPipelineFrame> mpframe;
  MINT32 mIdx;
  REQ_TYPE mReqType;
  std::weak_ptr<Frame> mwpFrame;
  const char* mClassName;
};

class FrameInfo {
 public:
  enum class STATUS {
    OK,  // Naming reviewed
    FAILED
  };
  FrameInfo(std::weak_ptr<P1NodeImp> p1_Helper,
            std::shared_ptr<IPipelineFrame>& pframe,
            MINT32 index,
            const std::weak_ptr<Frame>& wpFrame)
      : mwp1_helper(p1_Helper),
        mpframe(pframe),
        mStatus(STATUS::OK),
        mIdx(index),
        mwpFrame(wpFrame),
        mClassName(__FUNCTION__) {
          auto pP1helper = p1_Helper.lock();
          if (pP1helper) {
            mbTraceDebug = pP1helper->mbTraceDebug;
          }
        }
  ~FrameInfo() = default;
  int32_t parseMetaInfoAndBufferAcquired(
      std::unordered_map<STREAM_META,
                         std::shared_ptr<IMetaStreamInfo>,
                         StreamEnumHash>&);
  int32_t parseImageInfo(
      std::unordered_map<STREAM_IMG,
                         std::vector<std::shared_ptr<P1ImageStreamInfo>>,
                         StreamEnumHash>&);
  int32_t releaseMetaInfo(bool isEarly = false, bool isEarlyDispatch = true);
  int32_t releaseStreamInfo();
  int32_t releaseNddStreamInfo();
  auto getMetaInfo(STREAM_META) -> Meta&;
  auto getMetaPtr(STREAM_META) -> IMetadata*;
  auto getStreamInfo(STREAM_IMG) -> std::vector<Stream>&;
  int32_t updateStatus(STATUS status);
  auto getImgList() -> std::vector<STREAM_IMG>&;
  int32_t acquireImageBufferFromFrameInfo();
  int32_t initImageBufferFromFrameInfo();
  bool getNDDInfo() { return mbIsNDD; }
  void setNDDInfo() { mbIsNDD = true; }

 private:
  int32_t acquireMetaStreamBuffer(STREAM_META,
                                  std::shared_ptr<IMetaStreamInfo>&);
  const char* getClassName() { return mClassName; }
  //
  std::unordered_map<STREAM_IMG, std::vector<Stream>, StreamEnumHash> mImg_tbl;
  std::unordered_map<STREAM_META, Meta, StreamEnumHash> mMeta_tbl;
  std::vector<STREAM_IMG> mImgList;
  std::weak_ptr<P1NodeImp> mwp1_helper;
  MINT32 mbTraceDebug = 0;
  std::shared_ptr<IPipelineFrame> mpframe;
  mutable std::mutex frameInfoLock;
  STATUS mStatus;
  [[maybe_unused]] MINT32 mIdx;
  std::weak_ptr<Frame> mwpFrame;
  const char* mClassName;
  MBOOL mbIsNDD = false;
};

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_INCLUDE_FRAME_H_
