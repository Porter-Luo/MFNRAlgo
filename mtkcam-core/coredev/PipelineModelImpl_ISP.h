/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef COREDEV_PIPELINEMODELIMPL_ISP_H_
#define COREDEV_PIPELINEMODELIMPL_ISP_H_
//
#include <mtkcam-core/coredev/IFeatureSettingPolicy_ISP.h>
#include <mtkcam-core/coredev/IISPPipelineModel.h>
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContext.h>
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContextBuilder.h>
#include <mtkcam-interfaces/utils/debug/IPrinter.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
//

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace coredev {
namespace model {

/******************************************************************************
 *
 ******************************************************************************/
class PipelineModelISP : public IISPPipelineModel,
                         public NSCam::v3::pipeline::IPipelineCallback,
                         public std::enable_shared_from_this<PipelineModelISP> {
 public:
  using IPipelineFrame = NSCam::v3::pipeline::IPipelineFrame;
  using IPipelineContext =
      NSCam::v3::pipeline::IPipelineContext;
  using IPipelineContextBuilder =
      NSCam::v3::pipeline::IPipelineContextBuilder;
  using IFeatureSettingPolicy_ISP = NSCam::v3::pipeline::policy::
      featuresetting_isp::IFeatureSettingPolicy_ISP;
  using ConfigurationOutputParams = NSCam::v3::pipeline::policy::
      featuresetting_isp::ConfigurationOutputParams;
  using RequestParams =
      NSCam::v3::pipeline::policy::featuresetting_isp::RequestParams;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Members.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:  ////    Instantiation data (initialized at the creation stage).
  std::shared_ptr<IPrinter> mErrorPrinter;
  //
  int32_t mLogLevel = 0;

 protected:  ////    Open data (initialized at the open stage).
  std::weak_ptr<IISPPipelineModelCallback> mCallback;
  std::string mModelName;
  int32_t mModel;
  int32_t mCamId = -1;
  std::vector<int32_t> mSensorIds;

 protected:  ////    Configuration data and members
  std::timed_mutex mLock;
  std::shared_ptr<IPipelineContext> mCurrentPipelineContext;
  std::shared_ptr<IFeatureSettingPolicy_ISP> mpFeaturePolicy = nullptr;
  // for early callback
  std::shared_ptr<IMetaStreamInfo> mpMetaStreamInfo;

 protected:  ////    For Multiframe request align meta
  IMetadata* mFirstMeta = nullptr;
  NSCam::TuningUtils::INdd* mNddIns = nullptr;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////    Instantiation.
  /**
   * A structure for creation parameters.
   */
  struct ModelCreationParams {
    /**
     * @param printers with several levels for debugging.
     */
    std::shared_ptr<IPrinter> errorPrinter;
    int32_t id;
    int32_t camId;
    std::vector<int32_t> sensorIds;
  };

  explicit PipelineModelISP(ModelCreationParams const& creationParams);

 public:
  // build pipelinecontext
  struct ConfigureInfo {
    std::shared_ptr<IMetaStreamInfo> pAppMeta_Control =
        nullptr;  // p2c/jpeg/fd input app meta, camera app control
    std::shared_ptr<IMetaStreamInfo> pHalMeta_P2CIn =
        nullptr;  // P2c input hal meta, P1 of camera process produce
    std::shared_ptr<IMetaStreamInfo> pAppMeta_P1Result =
        nullptr;  // P2c input app meta, P1 of camera process produce
    std::shared_ptr<IMetaStreamInfo> pAppMeta_P2COut =
        nullptr;  // p2c app output
    std::shared_ptr<IMetaStreamInfo> pHalMeta_P2COut =
        nullptr;  // p2c hal output, jpeg input

    std::shared_ptr<IMetaStreamInfo> pAppMeta_FDOut = nullptr;  // FD meta out
    std::shared_ptr<IMetaStreamInfo> pAppMeta_JpegOut =
        nullptr;  // jpeg meta out
    std::shared_ptr<IMetaStreamInfo> pAppMeta_P2PackOut =
        nullptr;  // pack meta out

    /******************************************
     *  image stream info
     ******************************************/
    std::shared_ptr<IImageStreamInfo> pHalImage_Jpeg_YUV = nullptr;
    std::shared_ptr<IImageStreamInfo> pHalImage_Thumbnail_YUV = nullptr;
    std::shared_ptr<IImageStreamInfo> pHalImage_Jpeg_Sub_YUV =
        nullptr;  // dual camera feature used
    std::shared_ptr<IImageStreamInfo> pHalImage_Depth_YUV =
        nullptr;  // dual camera feature used

    std::shared_ptr<IImageStreamInfo> pISPImage_FD_YUV_In = nullptr;
    std::shared_ptr<IImageStreamInfo> pISPImage_Imgo_Raw_In =
        nullptr;  // raw16 format, p2c input image data
    std::shared_ptr<IImageStreamInfo> pISPImage_Resized_In =
        nullptr;  // p2c input image data
    std::shared_ptr<IImageStreamInfo> pISPImage_CapYuv_In =
        nullptr;  // p2c input image data
    std::shared_ptr<IImageStreamInfo> pISPImage_QbinRaw_In =
        nullptr;  // p2c input image data
    std::shared_ptr<IImageStreamInfo> pISPImage_Lcso_In =
        nullptr;  // p2c input image data
    std::shared_ptr<IImageStreamInfo> pISPImage_Imgo_Yuv_In =
        nullptr;  // YV12/NV21 formant, p2c input image data
    std::shared_ptr<IImageStreamInfo> pISPImage_Thumbnail_YUV =
        nullptr;  // Input thumbnail image for jpeg node
    // for output
    std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamInfo>>
        pvISPImage_YuvOut;
    std::shared_ptr<IImageStreamInfo> pISPImage_JpegOut = nullptr;
    std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamInfo>>
        pvISPImage_RawOut;  // unpack raw out, p2c output
    std::shared_ptr<IImageStreamInfo> pISPImage_TuningOut =
        nullptr;  // blob, for output tuning data
    std::shared_ptr<IImageStreamInfo> pISPImage_PostviewOut = nullptr;
    std::shared_ptr<IImageStreamInfo> pISPImage_AISegOut = nullptr;

    MSize maxImageSize;

    MBOOL needP2C = false;
    MBOOL needFD = false;
    MBOOL needJpeg = false;
    MBOOL needISPPack = false;
    MBOOL AppYuvDirectJpeg = false;
    MBOOL WithoutThumbnail = false;
    MBOOL OnlyUseJpegNode = false;
    int64_t streamID_thumbnail = -1;
    int64_t streamID_BSSyuv = -1;
    int64_t streamID_CapYuv = -1;
    int64_t streamID_QbinRaw = -1;
    int64_t streamID_Postview = -1;
    int64_t streamID_AISeg = -1;

    MINT32 rootNode = -1;
    ConfigurationOutputParams featureInfo;

    std::shared_ptr<CameraInfoMapT> pCameraInfoMap;
  };
  struct ConfigureInfo mConfigureInfo;

 public:  ////    Operations.
  /**
   * Dump debugging state.
   */
  virtual auto dumpState(IPrinter& printer,
                         const std::vector<std::string>& options) -> void;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IPipelineModel Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////    Interfaces.
  auto open(std::string const& Name,
                    std::weak_ptr<IISPPipelineModelCallback> const& callback)
      -> int override;
  auto close() -> void override;
  auto configure(std::shared_ptr<UserConfigurationParams> const& params)
      -> int override;
  auto submitRequest(
      std::vector<std::shared_ptr<UserRequestParams>> const& requests,
      uint32_t& numRequestProcessed) -> int override;
  auto beginFlush() -> int override;
  auto endFlush() -> void override;
  auto queryFeature(IMetadata const* pInMeta,
                            std::vector<std::shared_ptr<IMetadata>>& outSetting)
      -> void override;
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IPipelineCallback Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  auto onPipelineFrameDestroy(PipelineFrameDestroy&& arg) -> void override;
  auto onResult(Result&& arg) -> void override;
  auto onResultMetadataAvailable(
    ResultMetadataAvailable&& arg) -> void override;

 protected:
  virtual auto parseConfigureParams(
      std::shared_ptr<UserConfigurationParams> const& params) -> int;

  virtual auto buildISPStreams(
      std::shared_ptr<UserConfigurationParams> const& params,
      std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
      std::shared_ptr<IPipelineContext> pContext) -> int;

  virtual auto buildISPNodes(
      std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
      std::shared_ptr<IPipelineContext> pContext) -> int;

  virtual auto buildISPPipeline(
      std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
      std::shared_ptr<IPipelineContext> pContext) -> int;
  virtual auto buildISPPipelineFrame(
      std::shared_ptr<UserRequestParams> const& request,
      std::shared_ptr<IPipelineContext> pContext,
      std::shared_ptr<IPipelineFrame>& pFrame,
      int32_t frameCount,
      int32_t frameIndex) -> int;
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace model
};      // namespace coredev
};      // namespace v3
};      // namespace NSCam
#endif  // COREDEV_PIPELINEMODELIMPL_ISP_H_
