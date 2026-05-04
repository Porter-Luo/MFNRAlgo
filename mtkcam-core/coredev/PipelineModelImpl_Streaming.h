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

#ifndef COREDEV_PIPELINEMODELIMPL_STREAMING_H_
#define COREDEV_PIPELINEMODELIMPL_STREAMING_H_

#include <mtkcam-core/coredev/IISPPipelineModel.h>
#include <mtkcam-interfaces/def/SensorMap.h>
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContext.h>
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContextBuilder.h>
#include <mtkcam-interfaces/utils/debug/IPrinter.h>
#include <mtkcam-interfaces/coredev/ICoreDev.h>
#include <mtkcam-interfaces/coredev/types.h>

// mtkcam android
#include <mtkcam-android/main/hal/core/device/3.x/policy/IFeatureSettingPolicy.h>

#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

using IPipelineFrame = NSCam::v3::pipeline::IPipelineFrame;
using IPipelineContext =
      NSCam::v3::pipeline::IPipelineContext;
using IPipelineContextBuilder =
      NSCam::v3::pipeline::IPipelineContextBuilder;

using IFeatureSettingPolicy =
      mcam::core::device::policy::featuresetting::IFeatureSettingPolicy;
using CreationInfo = mcam::core::device::policy::featuresetting::CreationInfo;
using PolicyUserConfiguration =
  mcam::core::device::policy::PolicyUserConfiguration;
using PolicyParsedAppImageStreamInfo =
  mcam::core::device::policy::PolicyParsedAppImageStreamInfo;
using InternalStreamConfig = NSCam::v3::CoreDev::InternalStreamConfig;
using ConfigResult = NSCam::v3::CoreDev::ConfigResult;
using RequestData = NSCam::v3::CoreDev::RequestData;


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
class PipelineModelStream : public IISPPipelineModel,
        public NSCam::v3::pipeline::IPipelineCallback,
        public std::enable_shared_from_this<PipelineModelStream> {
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
  std::shared_ptr<IFeatureSettingPolicy> mFeatureSettingPolicy = nullptr;
  CreationInfo mCreationInfo;
  int64_t mCurrentMode = 0;  // tk streaming or TRAW mode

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
    std::shared_ptr<IPrinter> errorPrinter = nullptr;
    int32_t id;
    int32_t camId;
    std::vector<int32_t> sensorIds;
  };
  struct OfflineReq {
    uint32_t requestNo = 0;
  };

  explicit PipelineModelStream(ModelCreationParams const& creationParams);

 public:
  // build pipelinecontext
  struct ConfigureInfo {
    struct PhysicalMeta {
      std::shared_ptr<IMetaStreamInfo> pAppMeta_In =
          nullptr;  // preproc/p2s input app meta, camera app control
      std::shared_ptr<IMetaStreamInfo> pHalMeta_In =
          nullptr;  // preproc input hal meta, P1 of camera process produce
      std::shared_ptr<IMetaStreamInfo> pAppMeta_PreProcOut =
          nullptr;  // preproc app output, p2s in
      std::shared_ptr<IMetaStreamInfo> pHalMeta_PreProcOut =
          nullptr;  // preproc hal output, p2s in
      std::shared_ptr<IMetaStreamInfo> pEarlyHalMeta_PreProcOut =
          nullptr;  // preproc hal output, p2s in
    };
    std::shared_ptr<SensorMap<PhysicalMeta>> pPhysicalMeta = nullptr;
    std::shared_ptr<IMetaStreamInfo> pAppMeta_P2SOut =
        nullptr;  // p2c app output
    std::shared_ptr<IMetaStreamInfo> pHalMeta_P2SOut =
        nullptr;  // p2c hal output
    std::shared_ptr<IMetaStreamInfo> pAppMeta_P2PackOut =
        nullptr;  // pack meta out

    /******************************************
     *  image stream info
    ******************************************/
    struct PhysicalImage {
      // high IQ
      std::shared_ptr<IImageStreamInfo> pImage_PreProc_Main1 = nullptr;
      std::shared_ptr<IImageStreamInfo> pImage_PreProc_Scaled1 = nullptr;
      std::shared_ptr<IImageStreamInfo> pImage_PreProc_ME1 = nullptr;
      // low IQ
      std::shared_ptr<IImageStreamInfo> pImage_PreProc_Main2 = nullptr;
      std::shared_ptr<IImageStreamInfo> pImage_PreProc_Scaled2 = nullptr;
      std::shared_ptr<IImageStreamInfo> pImage_PreProc_ME2 = nullptr;
      // user configure in
      std::shared_ptr<IImageStreamInfo> pISPImage_PreProc_In =
          nullptr;  // raw/yuv in for preproc
    };
    // physical image sensor map
    std::shared_ptr<SensorMap<PhysicalImage>> pPhysicalImage = nullptr;
    // user configure out
    std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamInfo>>
        vISPImage_YuvOut;
    std::shared_ptr<IImageStreamInfo> pISPImage_TuningOut =
        nullptr;  // blob, for output tuning data
    std::shared_ptr<IImageStreamInfo> pISPImage_RawOut =
        nullptr;

    MSize maxImageSize;
    MBOOL needP2S = false;
    MBOOL needISPPack = false;
    MBOOL isVideoMode = false;
    MBOOL postConfigure = false;
    SensorMap<MSize> vInputImageSizes;
    MSize videoImageSize;
    StreamId_T previewId = -1;
    StreamId_T videoId = -1;
    IMetadata sessionParams;
    IMetadata halMeta;

    MINT32 rootNode = -1;
    MINT32 mePath = 0;

    std::shared_ptr<CameraInfoMapT> pCameraInfoMap;
  };
  struct ConfigureInfo mConfigureInfo;

  std::timed_mutex mBufLock;
  std::map<int32_t /*req num*/,
    std::unordered_map<StreamId_T, std::shared_ptr<IImageBufferHeap>>>
      mRegisterBufs;

  // for feature workaround
  PolicyUserConfiguration mPolicyConfig;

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
  auto configure(
    std::shared_ptr<UserConfigurationParams> const& params) -> int override;
  auto submitRequest(
      std::vector<std::shared_ptr<UserRequestParams>> const& requests,
      uint32_t& numRequestProcessed) -> int override;
  auto beginFlush() -> int override;
  auto endFlush() -> void override;
  auto queryFeature(IMetadata const* pInMeta,
                            std::vector<std::shared_ptr<IMetadata>>& outSetting)
      -> void override;
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  PipelineModelImpl_Streaming api
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  auto configure(
    std::shared_ptr<UserConfigurationParams> const& params,
    ConfigResult& result) -> int;
  auto configurePipe(InternalStreamConfig const& config, ConfigResult& result)
      -> int;
  auto processReqPipe(
      int32_t reqNo,
      std::vector<std::shared_ptr<RequestData>> reqs) -> int;
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IPipelineCallback Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  auto onPipelineFrameDestroy(PipelineFrameDestroy&& arg) -> void override;
  auto onResult(Result&& arg) -> void override;
  auto onImageBufferReleased(ImageBufferReleased&& arg) -> void override;

 protected:
  virtual auto parseConfigureParams(
      std::shared_ptr<UserConfigurationParams> const& params) -> int;

  virtual auto buildStreams(
      std::shared_ptr<UserConfigurationParams> const& params,
      std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
      std::shared_ptr<IPipelineContext> pContext) -> int;

  virtual auto buildNodes(
      std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
      std::shared_ptr<IPipelineContext> pContext,
      std::shared_ptr<StreamingFeatureSetting> pSetting) -> int;

  virtual auto buildPipeline(
      std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
      std::shared_ptr<IPipelineContext> pContext) -> int;

  virtual auto parseImageBuffers(
      std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamBuffer>>&
        vIImageBuffers,
      std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamBuffer>>&
        vOImageBuffers,
      std::shared_ptr<IImageStreamBuffer>& pRawInputBuffer,
      pipeline::IOMap& PreProcImageMap,
      pipeline::IOMap& P2SImageMap,
      pipeline::IOMap& ISPPackImageMap,
      std::shared_ptr<pipeline::IFrameBuilder>& FrameBuilder,
      bool& hasME1Buffer,
      bool& hasME2Buffer,
      bool& needISPPack,
      bool& needP2S,
      PolicyParsedAppImageStreamInfo& parsedInfo) -> void;

  virtual auto parseMetaBuffers(
      std::unordered_map<StreamId_T, std::shared_ptr<IMetaStreamBuffer>>&
          vIMetaBuffers,
      std::shared_ptr<IImageStreamBuffer>& pRawInputBuffer,
      std::shared_ptr<IMetaStreamBuffer>& pAppMetaBuffer,
      std::shared_ptr<IMetaStreamBuffer>& pHalMetaBuffer,
      std::vector<std::shared_ptr<IMetaStreamBuffer>>& vpSlaveHalMetaBuffer,
      IMetadata*& pAppMetaControl,
      IMetadata*& pHalMetaControl,
      std::vector<IMetadata*>& vpSlaveHalMeta,
      pipeline::IOMap& PreProcMetaMap,
      pipeline::IOMap& P2SMetaMap,
      pipeline::IOMap& ISPPackMetaMap,
      std::shared_ptr<pipeline::IFrameBuilder>& FrameBuilder,
      bool& hasME1Buffer,
      bool& hasME2Buffer,
      bool& needP2SGenExtME,
      MINT64& timestamp,
      uint32_t& reqNo) -> void;

  virtual auto setCrop(
      std::vector<IMetadata *> vpSlaveHalMeta,
      bool hasME1Buffer,
      bool hasME2Buffer,
      IMetadata *pAppMetaControl,
      IMetadata *pHalMetaControl,
      std::shared_ptr<IImageStreamBuffer> pRawInputBuffer,
      int32_t masterSensorId,
      bool isTKStreaming) -> void;

  virtual auto buildPipelineFrame(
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
#endif  // COREDEV_PIPELINEMODELIMPL_STREAMING_H_
