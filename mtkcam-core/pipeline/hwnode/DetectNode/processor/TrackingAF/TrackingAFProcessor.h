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

#ifndef PIPELINE_HWNODE_DETECTNODE_PROCESSOR_TRACKINGAF_TRACKINGAFPROCESSOR_H_
#define PIPELINE_HWNODE_DETECTNODE_PROCESSOR_TRACKINGAF_TRACKINGAFPROCESSOR_H_

#include <ai_trackingaf_mgr.h>

#include <memory>
#include <map>
#include <unordered_map>
#include <thread>
#include <vector>
#include <string>

#include "mtkcam-core/aaahal/aaa_hal_ctrl/IHal3AFlowCtrl.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamBuffer.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"
#include "mtkcam-interfaces/feature/objcetTracking/IObjTrackingInfo.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_ot_info_provider.h"
#include "mtkcam-halif/def/UITypes.h"

#include "pipeline/hwnode/DetectNode/processor/BaseDetectProcessor.h"
#include "pipeline/hwnode/DetectNode/coordinate/CoordinateTransform.h"
#include "pipeline/hwnode/DetectNode/processor/TrackingAF/utils/TrackingAFUtil.h"


namespace NSCam {
namespace v3 {
namespace pipeline {

using NSCam::MERROR;
using mcam::IImageBuffer;
using mcam::IImageBufferHeap;
using NSCam::Utils::SensorProvider;
using NSCam::Utils::SensorData;
using NSCamHW::HwMatrix;
using TrackingAFImage = NSCam::NSPipelinePlugin::TrackingAF::TrackingAFImage;
using TrackingAFResult = NSCam::NSPipelinePlugin::TrackingAF::TrackingAFResult;
using ErrCode = NSCam::NSPipelinePlugin::TrackingAF::ErrCode;
using FeatureFlags = NSCam::NSPipelinePlugin::TrackingAF::FeatureFlags;


class TrackingAFProcessor : public BaseDetectProcessor {
 public:
  using ConstructKey = std::thread::id;
  using Multiton =
    std::unordered_map<ConstructKey,
                       std::vector<std::shared_ptr<TrackingAFProcessor>>>;
  template<typename Value_T>
  using SensorMap = std::unordered_map<int, Value_T>;

  // Singleton instance
  static auto getInstance(ConstructKey threadId)
                  -> std::shared_ptr<TrackingAFProcessor>;
  static void destroyInstance(ConstructKey threadId);

  explicit TrackingAFProcessor(ConstructKey threadId);
  ~TrackingAFProcessor();
  TrackingAFProcessor(const TrackingAFProcessor&) = delete;
  TrackingAFProcessor(const TrackingAFProcessor&&) = delete;
  TrackingAFProcessor& operator=(const TrackingAFProcessor&) = delete;
  TrackingAFProcessor& operator=(const TrackingAFProcessor&&) = delete;

  void init(IDetectInitParams const& params) override;
  void config(IDetectConfigParams const& params) override;
  void uninit() override;
  void flush() override;
  bool isFlushed();

 protected:
  void onProcessFrame(std::shared_ptr<IDetectFrame> pFrame) override;


 private:
  TrackingAFProcessor() = default;
  void exitThreadLoop();

  bool tryGetBuffer(std::shared_ptr<IDetectFrame> pFrame);
  bool tryGetAITrackingYuv(std::shared_ptr<IDetectFrame> pFrame);
  bool tryGetInputMetaBuffer(std::shared_ptr<IDetectFrame> pFrame);
  bool tryGetOutputMetaBuffer(std::shared_ptr<IDetectFrame> pFrame);

  bool preparePerFrameSetting(std::shared_ptr<IDetectFrame> pFrame);
  bool makeTrackingImage(IImageBuffer* inAITrackingYuv,
                          const MetaPack& metaPack);
  void getInitROI(const MetaPack& metaPack,
                  MRectF& initROI);
  bool doTracking(const MetaPack& metaPack,
                  const MRectF& initROI,
                  TrackingAFResult& result);
  void printAFInfo(ObjectTrackingInfo& info);
  void dumpBuffer(IImageBuffer* dumpImage, MUINT32 requestNo);
  int calculateRotateDegree();

  // coordinate related
  bool coordinateTrans(const MetaPack& metaPack,
                       const MRect& touchIn,
                       MRectF& touchOut);
  MRectF getTrackingROIOnTargetDomain(const MRectF& trackingROI,
                                      const MRectF& targetDomain);
  std::vector<MPoint> getWarpInDomainROIPoints(const MRectF& trackingROI);
  void convertTrackingMeta(const MetaPack& metaPack,
                           const TrackingAFResult& result,
                           bool needToUpdateMeta = false);
  std::optional<MRect> getP1AITrackingYuvCrop(
                      IMetadata* pInpMetadataHalResult,
                      StreamId_T streamId);
  void refineOTAFRect(const MRect& aaROI,
                      const MRect& cropRegion,
                      ObjectTrackingInfo& otInfo);

 private:
  enum PreviousTrackingAFStatus {
    INIT,
    NO_OBJECT,
    OBJECT_TRACKING,
  };

  mutable std::mutex mConfigLock;
  inline static std::mutex mMultitonLock;
  inline static Multiton instances;
  std::mutex mFlushLock;

  bool mIsInited = false;
  bool mIsUnInited = false;
  bool mIsFlush = false;

  bool mDebugLog = false;
  bool mEnableDebugTouch = false;
  int mMainSensorId = -1;
  int mFrameNo = -1;
  std::string mCurrThreadIdStr;

  std::shared_ptr<CoordinateTransform> mCoordTransform = nullptr;
  std::map<MINT32, std::shared_ptr<mtk::hal3a::IHal3AFlowCtrl>> mvp3AHal;
  std::shared_ptr<SensorProvider> mpSensorProvider = nullptr;
  FDContainerWrapper::Ptr mFDContainerWrapperPtr = nullptr;

  std::vector<int32_t> mvSensorAll;
  SensorMap<float> mNormalizedModifier;

  TrackingAFImage mTrackingAFImage;
  TrackingAFMgr mTrackingAFCore;
  MRect mAIYuvCrop;
  HwMatrix mSensor2Active;
  PreviousTrackingAFStatus mPreviousTrackingAFStatus = NO_OBJECT;
  MRect mPreviousTrackingAFResult;

  bool mIsTrackingAF = false;
  bool mIsEisOn = false;
  bool mIsDepth = false;
  bool mIsMDPTZ = false;
  bool mIsVideoMode = false;
  bool mIsSensorZoomRatioNormalized = false;
  MBOOL mIsEarlyCallback = false;
  int mReqFps = 30;
  Feature::EISCache* mpEISCache = nullptr;
  std::shared_ptr<StereoHAL::IStereoOTInfoProvider>
    mStereoOTInfoProvider = nullptr;
  int mSensorRot = 0;
  float mAcceX = 0.0;
  float mAcceY = 0.0;
  float mAngle = 0.0;
  MSize mDisplaySize;

  // Stream info in config stage
  SensorMap<std::shared_ptr<IImageStreamInfo>> mInAItrackingYuvInfoMap;
};

};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_DETECTNODE_PROCESSOR_TRACKINGAF_TRACKINGAFPROCESSOR_H_
