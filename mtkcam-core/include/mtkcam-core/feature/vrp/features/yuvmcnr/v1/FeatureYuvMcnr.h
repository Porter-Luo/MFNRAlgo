/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VRP_FEATURES_YUVMCNR_V1_FEATUREYUVMCNR_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VRP_FEATURES_YUVMCNR_V1_FEATUREYUVMCNR_H_

#include <memory>  // std::shared_ptr
#include <vector>  // std::vector
#include <unordered_map>

#include "mtkcam-interfaces/def/UITypes.h"

#include "mtkcam-core/feature/vrp/defs/Constants.h"
#include "mtkcam-core/feature/vrp/defs/IO.h"
#include "mtkcam-core/feature/vrp/platformdata/PlatformData.h"

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"

namespace NSCam {
namespace Vrp {

/**
 * YUV MCNR configuration structure. After VRP has been initialized with the
 * given configurations, caller has set the image buffer smaller than the
 * configured size, or dynamically set the optional buffers to NULL if it's
 * been configured already.
 */
class ConfigYuvMcnr : public Config {
 public:
  /**
   * MCNR was based on pryamid downscale and reconstruct mechanism to denose.
   * This enumeration describes downscale and reconstruct level and scale
   * factor.
   */
  enum DownscaleLevel {
    /**
     * Downscale level 2, 7 pryamid levels, the width/height divisor of each
     * level is 2.
     *  @note The main image resolution (width and height) must be >= 128,
     *  if caller gave the DS_2` with the `Vrp::ConfigYuvMcnr::inputMain`
     *  with width or height < 128 pixel, `Vrp::VideoReprocPipe::config`
     *  will return errors.
     */
    DS_2 = 2,

    /**
     * Downscale level 4, 5 pryamid levels, the width/height divisor of each
     * level is 4.
     *  @note The main image resolution must be >= 4K, if caller gave the
     *  `DS_4` with the `Vrp::ConfigYuvMcnr::inputMain` resolution < 4K,
     *  `Vrp::VideoReprocPipe::config` will return errors.
     */
    DS_4 = 4,

    /**
     * Downscale level mixed by 4 and 2, 6 pryamid levels, only valid for
     * low latency mode YUV MCNR.
     *  @note The given VideoReprocPipe must be `FID_YUV_MCNR_LOW_LATENCY`.
     *  If caller configured `DS_42` with a VideoReprocPipe not created by
     *  `FID_YUV_MCNR_LOW_LATENCY`, `Vrp::VideoReprocPipe::Config` will return
     *  errors.
     *  @sa Vrp::FID_YUV_MCNR_LOW_LATENCY.
     */
    DS_42 = 42,
  };

  enum DynamicInput {
    NONE = 0,
    ME,
    F1_ME
  };

  struct InputStreamYuvMcnr {
    /** Input main YUV image */
    std::shared_ptr<NSCam::v3::IImageStreamInfo> inputMain;

    /**
     * The 1 level scaled YUV image of main input. Width and height must be
     * 1/2 or 1/4 of main input, according to DownscaleLevel.
     *  @note This stream is optional, can be empty.
     */
    std::shared_ptr<NSCam::v3::IImageStreamInfo> inputScaled0;

    /**
     * The scaled statistics of main input. Basically, the source of
     * this statistics stream was provided by Mediatek, 3rd party users may not
     * to provide the source.
     *  @note This stream is optional, can be empty.
     */
    std::shared_ptr<NSCam::v3::IImageStreamInfo> inputStat0;

    /**
     * The scaled statistics of main input of the previous frame.
     *  @note This stream is optional, can be empty.
     */
    std::shared_ptr<NSCam::v3::IImageStreamInfo> inputTStat0;

    /**
     * The scaled scaled statistics of main input.
     *  @note This stream is optional, can be empty.
     */
    std::shared_ptr<NSCam::v3::IImageStreamInfo> inputStat1;

    /**
     * The scaled scaled statistics of main input of the previous frame.
     *  @note This stream is optional, can be empty.
     */
    std::shared_ptr<NSCam::v3::IImageStreamInfo> inputTStat1;

    /**
     * Wrap table for inline wrap. To set `enableInlineWarp` to `true` if
     * configured this stream info.
     *  @sa Vrp::ConfigYuvMcnr::enableInlineWarp.
     */
    std::shared_ptr<NSCam::v3::IImageStreamInfo> warpTable;

    /**
     * Wrap table of previous frame.
     */
    std::shared_ptr<NSCam::v3::IImageStreamInfo> tWarpTable;

    /**
     * blurmap for f0.
     */
    std::shared_ptr<NSCam::v3::IImageStreamInfo> inputBlurMapMain;

    /**
     * blurmap for f1.
     */
    std::shared_ptr<NSCam::v3::IImageStreamInfo> inputBlurMapScaled0;
  };

 public:
  std::unordered_map<int32_t /*sensorId*/, InputStreamYuvMcnr> mInStreamMap;
  /**
   * This is warpMapRatio for F0 warping when enableInlineWarp and
   * vrp should pass this ratio to P2G engine to produce the F1/ME warpMap
   * @note This setting should be given when enableInlineWarp
   */
  MSizeF warpMapRatio;

  MRectF inlineWarpROI;

 public:  // Output image information
  /**
   * The output main image. Support ROI crop from main source image, rotation
   * and scale up/down which was described by PerframeYuvMcnrDesc.
   *  @note Crop, resize, and rotation can be per frame configured.
   */
  std::shared_ptr<NSCam::v3::IImageStreamInfo> outputMain;

  /**
   * The output main image 2 (optional). MCNR supports output 2 YUV images at
   * the same time, supporting different crop/resize/rotation against main
   * output. Crop/resize/roration was described by PerframeYuvMcnrDesc.
   *  @note This stream is optional, can be empty.
   */
  std::shared_ptr<NSCam::v3::IImageStreamInfo> outputMain2;

  /**
   * The output tiny stream image. this image will be output from img2o.
   * Crop/resize/roration was described by PerframeYuvMcnrDesc.
   *  @note This stream is optional, can be empty.
   */
  std::shared_ptr<NSCam::v3::IImageStreamInfo> outputTiny;

  /**
   * The output mmap stream image. this image will be output from me wmapo.
   * Crop/resize/roration was described by PerframeYuvMcnrDesc.
   *  @note This stream is optional, can be empty.
   */
  std::shared_ptr<NSCam::v3::IImageStreamInfo> outputMmap;

  /**
   * The output conf stream image. this image will be output from confo.
   * Crop/resize/roration was described by PerframeYuvMcnrDesc.
   *  @note This stream is optional, can be empty.
   */
  std::shared_ptr<NSCam::v3::IImageStreamInfo> outputConf;

 public:  // sensorId
  /** TBD */
  std::vector<int32_t> sensorIds;

  /** TBD */
  int32_t masterId = 0;

  /**
   * YUV MCNR supports inline wrap (caller has to also configure
   * Vrp::ConfigYuvMcnr::warpTable and give Vrp::PerframeYuvMcnr::warpTable
   * every request).
   *  @note Inline wrap function **CAN NOT** be changed dynamically (perframe).
   */
  bool enableInlineWarp = false;

  /**
   * Downscale level specification.
   *  @sa Vrp::ConfigYuvMcnr::DownscaleLevel
   */
  DownscaleLevel dsLevel = DS_4;

  // priority for ImgStream, 0 = IMG_PRIORITY_DEFAULT
  int priority = -1;

  /**
   * This argument describe if the given output will be applied PQ function,
   * if yes (as `true`), VRP will use MDP port as output DMA.
   */
  bool enablePQ = true;

  /**
   * This is for fps config setting for driver to meet the expected frame rate
   */
  int32_t fps = 30;

  /**
   * The MCNR layer can be controled by user.
   * If user doesn't set this setting, VRP would use default layer
   * for MCNR processing.
   */
  int32_t layer = -1;

  float zoomReserveMargin = 1.01f;

  int32_t customHint = -1;

  MSize warpmapBasedSize = MSize(0, 0);

  int32_t usePFT = -1;

  int32_t useHWMM = -1;

  int32_t isoThreshold = -1;

  int32_t isoOffset = -1;

  int32_t useAIColor = -1;

  int32_t previousTNC = -1;

  int32_t useAISeg = -1;

  DynamicInput dynamicInput = DynamicInput::NONE;

  int32_t enableHdr10Meta = false;

#if (MTKCAM_HAVE_AISHUTTER1_SUPPORT != 0)
  bool supportAISS = true;
#else
  bool supportAISS = false;
#endif

#if (MTKCAM_AISEG_SUPPORT != 0)
  bool supportAISeg = true;
#else
  bool supportAISeg = false;
#endif

 public:
  ConfigYuvMcnr() : Config(FID_YUV_MCNR) {}
  virtual ~ConfigYuvMcnr() = default;

 protected:
  explicit ConfigYuvMcnr(FeatureId fid) : Config(fid) {}
};

/**
 * YUV Low Latency MCNR configuration structure
 */
class ConfigYuvMcnrLT : public ConfigYuvMcnr {
 public:
  ConfigYuvMcnrLT() : ConfigYuvMcnr(FID_YUV_MCNR_LOW_LATENCY) {}
  virtual ~ConfigYuvMcnrLT() = default;
};

/**
 * MCNR HWME configuration structure
 */
class ConfigHwme : public ConfigYuvMcnr {
 public:
  ConfigHwme() : ConfigYuvMcnr(FID_HWME) {}
  virtual ~ConfigHwme() = default;
};

class ConfigYuvMcnr2Pass : public ConfigYuvMcnr {
 public:
  ConfigYuvMcnr2Pass() : ConfigYuvMcnr(FID_YUV_MCNR_2PASS) {}
  virtual ~ConfigYuvMcnr2Pass() = default;
};

/**
 * Pure HWME configuration structure
 */
class ConfigPureHwme : public ConfigYuvMcnr {
 public:
  ConfigPureHwme() : ConfigYuvMcnr(FID_PURE_HWME) {}
  virtual ~ConfigPureHwme() = default;
};

/**
 * Describe the per frame information.
 */
struct PerframeYuvMcnrDesc {
  /**
   * ROI of Vrp::PerframeYuvMcnr::outputMain. The pixel domain was based on
   * Vrp::PerframeYuvMcnr::inputMain. Can be empty, using full ROI of main
   * input as default.
   */
  NSCam::MRectF outputROI;

  /**
   * ROI of Vrp::PerframeYuvMcnr::outputMain2. The pixel domain was based on
   * Vrp::PerframeYuvMcnr::inputMain. Can be empty, using full ROI of main
   * input as default.
   */
  NSCam::MRectF outputROI2;

  NSCam::MRectF outputROI_Tiny;

  NSCam::MRectF inlineWarpROI;

  /** Orientation of main output. Only supports angle value 0, 90, 180, 270. */
  uint32_t orientationOutputMain = 0;

  /** Orientation of main output2. Only supports angle value 0, 90, 180, 270. */
  uint32_t orientationOutputMain2 = 0;

  uint32_t orientationOutputTiny = 0;

  /** Orientation of main output. Only supports angle value 0, 90, 180, 270. */
  uint32_t flipOutputMain = 0;

  /** Orientation of main output2. Only supports angle value 0, 90, 180, 270. */
  uint32_t flipOutputMain2 = 0;

  uint32_t flipOutputTiny = 0;
};

/**
 * Perframe request struct for YUV MCNR.
 */
class PerframeYuvMcnr : public Perframe {
 public:
  enum ResId : int32_t {
    IN_MAIN = 0,
    IN_SCALED0,
    IN_STAT0,
    IN_TSTAT0,
    IN_STAT1,
    IN_TSTAT1,
    IN_WARPMAP,
    IN_TWARPMAP,
    IN_BLURMAP_MAIN,
    IN_BLURMAP_SCALED0,
    OUT_MAIN,
    OUT_MAIN2,
    OUT_TINY,
    OUT_MMAP,
    OUT_CONF,
    IN_META_APP,
    IN_META_HAL,
    OUT_META_APP,
    OUT_META_HAL,
  };

  enum ResStatus : int32_t {
    USING = 0,
    FINISHED,
    RELEASED,
  };

  /**
   * Per frame descriptor, see Vrp::PerframeYuvMcnrDesc for more information.
   */
  struct PerframeYuvMcnrDesc descriptor;

 public:  // inputs
  /** Main input image, must have. */
  std::shared_ptr<mcam::IImageBuffer> inputMain;

  /**
   * 1 level scaled image, see Vrp::ConfigYuvMcnr::inputScaled0 for more
   * information.
   */
  std::shared_ptr<mcam::IImageBuffer> inputScaled0;

  /**
   * The statistics of main input image, see Vrp::ConfigYuvMcnr::inputStat0 for
   * more information.
   *  @note This buffer must have or not have according to the configuration.
   */
  std::shared_ptr<mcam::IImageBuffer> inputStat0;

  /**
   * The temporal statistics of main input image. Caller has responsibility to
   * keep the T-th `inputStat0` for (T+1)-th `inputTStat0` since YUV MCNR needs
   * (T-1)-th `inputStat0` as the temporal statistics.
   *  @note This buffer can be `nullptr`, if `inputStat0` was given, the
   *  temporal noise reduction effect would be reset. Notice that, if
   *  `inputStat0` wasn't given, this field `inputTStat0` can not be given
   *  either.
   */
  std::shared_ptr<mcam::IImageBuffer> inputTStat0;

  /**
   * The scaled statistics of main input image, this buffer currently only for
   * pure hwme mode.
   *  @note This buffer must have or not have according to the configuration.
   */
  std::shared_ptr<mcam::IImageBuffer> inputStat1;

  /**
   * The scaled temporal statistics of main input image, this buffer currently
   * only for pure hwme mode.
   *  @note This buffer must have or not have according to the configuration.
   */
  std::shared_ptr<mcam::IImageBuffer> inputTStat1;

  /**
   * The WarpMap is input of WPE.
   * User must give it when ConfigYuvMcnr::enableInlineWarp is true.
   * The size is fixed in 31x18 and format is eImgFmt_WARP_2PLANE as expected
   */
  std::shared_ptr<mcam::IImageBuffer> inputWarpMap;

  /**
   * The WarpMap of the previous frame.
   * For Inline-Compensated GyroMV
   */
  std::shared_ptr<mcam::IImageBuffer> inputTWarpMap;

  /**
   * blurmap for f0.
   */
  std::shared_ptr<mcam::IImageBuffer> inputBlurMapMain;

  /**
   * blurmap for f1.
   */
  std::shared_ptr<mcam::IImageBuffer> inputBlurMapScaled0;

 public:  // outputs
  /**
   * Main output image, see Vrp::ConfigYuvMcnr::outputMain for more
   * information.
   */
  std::shared_ptr<mcam::IImageBuffer> outputMain;

  /**
   * Main output image 2, see Vrp::ConfigYuvMcnr::outputMain2 for more
   * information.
   */
  std::shared_ptr<mcam::IImageBuffer> outputMain2;

  /**
   * Tiny stream output image, see Vrp::ConfigYuvMcnr::outputTiny for more
   * information.
   */
  std::shared_ptr<mcam::IImageBuffer> outputTiny;

  /**
   * Mmap stream output image, see Vrp::ConfigYuvMcnr::outputTiny for more
   * information.
   */
  std::shared_ptr<mcam::IImageBuffer> outputMmap;

  /**
   * Conf stream output image, see Vrp::ConfigYuvMcnr::outputTiny for more
   * information.
   */
  std::shared_ptr<mcam::IImageBuffer> outputConf;

 public:  // others
  /** Mediatek input APP metadata */
  std::shared_ptr<NSCam::IMetadata> inputAppMeta;

  /** Mediatek input HAL metadata */
  std::shared_ptr<NSCam::IMetadata> inputHalMeta;

  /** Mediatek output APP metadata, some YUV MCNR related info will be added. */
  std::shared_ptr<NSCam::IMetadata> outputAppMeta;

  /** Mediatek output HAL metadata, some YUV MCNR related info will be added. */
  std::shared_ptr<NSCam::IMetadata> outputHalMeta;

  /** sensorId for current request. */
  int32_t sensorId = -1;

  /**
   * control if ndd should be enable
   * 0: disabled
   * 1: dump preview
   * 2: dump analysis
   * 3: dump auxiliary
   */
  int32_t nddControl = 0;

  /**
   * This argument describe if the given output will be applied PQ function,
   * if yes (as `true`), VRP will use MDP port as output DMA.
   */
  bool enablePQ = true;

  bool resetTNR = false;

  bool isInlineWarpCost = false;

  std::unordered_map<int32_t /*Id*/, int32_t /*Status*/> mResourceStatus;

  /**
   * Custom tuning hint for mcnr
   */
  int32_t customHint = -1;

  int32_t tuningAction = 0;

 public:
  PerframeYuvMcnr() : Perframe(FID_YUV_MCNR), descriptor{} {};
  virtual ~PerframeYuvMcnr() = default;

  void markResStatus(ResId id, ResStatus status) {
    mResourceStatus[id] = status;
  }

  void initResStatus();

  void releaseUnusedResource();

  void printResStatus();

 protected:
  explicit PerframeYuvMcnr(FeatureId fid) : Perframe(fid), descriptor{} {};
  inline const char* resIdToName(int32_t resId);
};

/**
 * Perframe request struct for YUV Low Latency MCNR.
 */
class PerframeYuvMcnrLT : public PerframeYuvMcnr {
 public:
  PerframeYuvMcnrLT() : PerframeYuvMcnr(FID_YUV_MCNR_LOW_LATENCY) {}
  virtual ~PerframeYuvMcnrLT() = default;
};

/**
 * Perframe request struct for MCNR HWME.
 */
class PerframeHwme : public PerframeYuvMcnr {
 public:
  PerframeHwme() : PerframeYuvMcnr(FID_HWME) {}
  virtual ~PerframeHwme() = default;
};

/**
 * Perframe request struct for pure HWME.
 */
class PerframePureHwme : public PerframeYuvMcnr {
 public:
  PerframePureHwme() : PerframeYuvMcnr(FID_PURE_HWME) {}
  virtual ~PerframePureHwme() = default;
};

/**
 * Perframe request struct for 2Pass MCNR.
 */
class PerframeYuvMcnr2Pass : public PerframeYuvMcnr {
 public:
  PerframeYuvMcnr2Pass() : PerframeYuvMcnr(FID_YUV_MCNR_2PASS) {}
  virtual ~PerframeYuvMcnr2Pass() = default;

  std::shared_ptr<Request> parent;
  std::shared_ptr<Request> nextRequest;
  std::shared_ptr<mcam::IImageBuffer> mWorkingBuf_f0;
  std::shared_ptr<mcam::IImageBuffer> mWorkingBuf_f1;
  bool is2PassMode = true;  // true: 2pass, false: 1pass
  // notify next enque ready for pass2
  // in order to sync req order when switch from 2pass to 1pass
  std::mutex mNextEnqueLock;
  std::condition_variable mNextEnqueCond;
  bool mNextEnqueReady = false;
};

};  // namespace Vrp
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VRP_FEATURES_YUVMCNR_V1_FEATUREYUVMCNR_H_

