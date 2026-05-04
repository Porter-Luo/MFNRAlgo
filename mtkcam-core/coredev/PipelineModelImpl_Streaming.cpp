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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#include <coredev/PipelineModelImpl_Streaming.h>
#include "EventLog.h"
#include "MyUtils.h"

#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
//
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
//
#include <mtkcam-interfaces/hw/camsys/P1_dma.h>
#include <mtkcam-interfaces/pipeline/hwnode/NodeId.h>
#include <mtkcam-interfaces/pipeline/hwnode/StreamId.h>
#include <mtkcam-interfaces/pipeline/hwnode/P2StreamingNode.h>
#include <mtkcam-interfaces/pipeline/hwnode/IspTuningDataPackNode.h>
#include <mtkcam-interfaces/pipeline/hwnode/PreProcNode.h>

#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContextBuilder.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamInfo.h>
#include <mtkcam-interfaces/pipeline/utils/stream/Factory.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

// android part
#include <mtkcam-android/policy/Types.h>
#include <mtkcam-android/main/hal/core/device/3.x/policy/types.h>
#include <mtkcam-android/policy/IP2StreamingNodeConfigParamsPolicy.h>

// mtkcam part
#include <mtkcam-core/pipeline/utils/portinfo/PortsManager.h>


#include <algorithm>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <set>
#include <utility>
#include <vector>

#include "ISPStreamBuffers.h"
/******************************************************************************
 *
 ******************************************************************************/
using NSCam::v3::coredev::model::IISPPipelineModel;
using NSCam::v3::coredev::model::UserConfigurationParams;
using NSCam::v3::coredev::model::PipelineModelStream;

using NSCam::v3::pipeline::GroupFrameType;
using NSCam::v3::pipeline::IOMap;
using NSCam::v3::pipeline::IOMapSet;
using NSCam::v3::pipeline::IspTuningDataPackNode;
using NSCam::v3::pipeline::NodeEdgeSet;
using NSCam::v3::pipeline::NodeId_T;
using NSCam::v3::pipeline::NodeSet;
using NSCam::v3::pipeline::P2StreamingNode;
using NSCam::v3::pipeline::PreProcNode;
using NSCam::v3::pipeline::toHexString;
using NSCam::v3::STREAM_BUFFER_STATUS;


using NSCam::v3::pipeline::IFrameBuilder;
using NSCam::v3::pipeline::IPipelineContext;
using NSCam::v3::pipeline::IPipelineContextBuilder;
using NSCam::v3::pipeline::IRequestBuilder;
using NSCam::v3::pipeline::makeINodeActor;
using NSCam::v3::pipeline::StreamAttribute;

// android part
using P1PortInfo = NSCam::v3::pipeline::policy::P1PortInfo;
using P1HwSetting = NSCam::v3::pipeline::policy::P1HwSetting;
using HalP1OutputBufferNum = NSCam::v3::pipeline::policy::HalP1OutputBufferNum;
using ConfigurationOutputParams =
  mcam::core::device::policy::featuresetting::ConfigurationOutputParams;
using ConfigurationInputParams =
  mcam::core::device::policy::featuresetting::ConfigurationInputParams;
using RequestInputParams =
  mcam::core::device::policy::featuresetting::RequestInputParams;
using RequestOutputParams =
  mcam::core::device::policy::featuresetting::RequestOutputParams;
using PhysicalImage =
  NSCam::v3::coredev::model::PipelineModelStream::ConfigureInfo::PhysicalImage;
using PhysicalMeta =
  NSCam::v3::coredev::model::PipelineModelStream::ConfigureInfo::PhysicalMeta;
using PolicyStaticInfo = mcam::core::device::policy::PolicyStaticInfo;
using PolicyUserConfiguration =
  mcam::core::device::policy::PolicyUserConfiguration;
using PolicyParsedAppConfiguration =
  mcam::core::device::policy::PolicyParsedAppConfiguration;
using PolicyParsedAppImageStreamInfo =
  mcam::core::device::policy::PolicyParsedAppImageStreamInfo;
// using makePolicy_P2StreamingNodeConfigParams_Default =
//  NSCam::v3::pipeline::policy::makePolicy_P2StreamingNodeConfigParams_Default;
using P2StreamingNodeConfigParamsPolicy_InParams =
  NSCam::v3::pipeline::policy::P2StreamingNodeConfigParamsPolicy_InParams;
using P2StreamingNodeConfigParamsPolicy_OutParams =
  NSCam::v3::pipeline::policy::P2StreamingNodeConfigParamsPolicy_OutParams;
using P2StreamingNodeConfigParamsPolicy_Params =
  NSCam::v3::pipeline::policy::P2StreamingNodeConfigParamsPolicy_Params;

#define Core_OK 0
#define Not_OK -1

static const uint32_t kDefaultUsageForAllocator =
    (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
     mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);

static bool gIsSwapME = false;

namespace NSCam {
namespace v3 {

/******************************************************************************
 *
 ******************************************************************************/
#define likely(exp) (__builtin_expect(!!(exp), true))
#define unlikely(exp) (__builtin_expect(!!(exp), false))

CAM_ULOG_DECLARE_MODULE_ID(MOD_ISP_PIPELINE_MODEL);
#define MY_ERROR(level, fmt, arg...)                               \
  do {                                                             \
    CAM_LOG##level("[%u:%s] " fmt, mModel, __FUNCTION__, ##arg);   \
    mErrorPrinter->printFormatLine(#level " [%u:%s] " fmt, mModel, \
                                   __FUNCTION__, ##arg);           \
  } while (0)

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if (unlikely(cond)) {     \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if (unlikely(cond)) {     \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if (unlikely(cond)) {     \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define MY_LOGD1(...) MY_LOGD_IF((mLogLevel >= 1), __VA_ARGS__)
#define MY_LOGD2(...) MY_LOGD_IF(unlikely(mLogLevel >= 2), __VA_ARGS__)
#define MY_LOGD3(...) MY_LOGD_IF(unlikely(mLogLevel >= 3), __VA_ARGS__)

#if 1
#define FUNC_START MY_LOGD("%s +", __FUNCTION__);
#define FUNC_END MY_LOGD("%s -", __FUNCTION__);
#else
#define FUNC_START
#define FUNC_END
#endif

#define RETURN_IF_ERROR(_err_, _ops_)                             \
  do {                                                            \
    int const err = (_err_);                                      \
    if (unlikely(err != 0)) {                                     \
      MY_LOGE("err:%d(%s) ops:%s", err, ::strerror(-err), _ops_); \
      return err;                                                 \
    }                                                             \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/
#define add_stream_to_set(_set_, _IStreamInfo_)    \
  do {                                             \
    if (_IStreamInfo_.get()) {                     \
      _set_.emplace(_IStreamInfo_->getStreamId()); \
    }                                              \
  } while (0)

#define ALIGN2(x) x = (((x) + 1) & ~(1))

/******************************************************************************
 *
 ******************************************************************************/
#define isHalStream(_str_) (_str_->getStreamId() >= eSTREAMID_BEGIN_OF_INTERNAL)

/******************************************************************************
 *
 ******************************************************************************/
template <class DstStreamInfoT, class SrcStreamInfoT>
static void add_meta_stream(std::set<StreamId_T>& set,
                            DstStreamInfoT& dst,
                            SrcStreamInfoT const& src) {
  if (src != nullptr) {
    dst = src;
    set.emplace(src->getStreamId());
  }
}

template <class DstStreamInfoT, class SrcStreamInfoT>
static void add_image_stream(std::set<StreamId_T>& set,
                             DstStreamInfoT& dst,
                             SrcStreamInfoT const& src) {
  if (src != nullptr) {
    dst = src;
    set.emplace(src->getStreamId());
  }
}

template <class DstStreamInfoT, class SrcStreamInfoT>
static void add_image_stream(std::set<StreamId_T>& set,
                             std::vector<DstStreamInfoT>& dst,
                             SrcStreamInfoT const& src) {
  if (src != nullptr) {
    dst.push_back(src);
    set.emplace(src->getStreamId());
  }
}

template <class DstStreamInfoT, class SrcStreamInfoT>
static void add_image_stream(std::set<StreamId_T>& set,
                             std::map<MUINT32, DstStreamInfoT>& dst,
                             MUINT32 idx,
                             SrcStreamInfoT const& src) {
  if (src != nullptr) {
    dst.emplace(idx, src);
    set.emplace(src->getStreamId());
  }
}

inline MINT32 div_round(MINT32 const numerator, MINT32 const denominator) {
    return ((numerator < 0) ^ (denominator < 0)) ?
           ((numerator - denominator/2)/denominator) :
           ((numerator + denominator/2)/denominator);
}

static void refineCrop(MRect& crop, MSize outSize, MSize inSize) {
  if ((crop.s.w * outSize.h) >
      (crop.s.h * outSize.w)) {  // pillarbox
    // MY_LOGD("pillarbox");
    crop.s.w = div_round(crop.s.h * outSize.w, outSize.h);
  } else if ((crop.s.w * outSize.h) <
             (crop.s.h * outSize.w)) {  // letterbox
    // MY_LOGD("letterbox");
    crop.s.h = div_round(crop.s.w * outSize.h, outSize.w);
  }
  // ALIGN2(crop.s.w);
  // ALIGN2(crop.s.h);
  if (crop.s.w < outSize.w || crop.s.h < outSize.h) {
    MY_LOGD("set crop size(%d, %d) = outSize(%d, %d)",
      crop.s.w, crop.s.h, outSize.w, outSize.h);
    crop.s.w = outSize.w;
    crop.s.h = outSize.h;
  }
  if (crop.s.w > inSize.w) {
    MY_LOGW("warning, crop width(%d) should not larger than in-Image(%d)",
      crop.s.w, inSize.w);
    crop.s.w = inSize.w;
  }
  if (crop.s.h > inSize.h) {
    MY_LOGW("warning, crop height(%d) should not larger than in-Image(%d)",
      crop.s.h, inSize.h);
    crop.s.h = inSize.h;
  }
  crop.p.x = (inSize.w - crop.s.w) >> 1;
  crop.p.y = (inSize.h - crop.s.h) >> 1;
}

static void refineP2Crop(MRectF &P2Crop_2o, const MRect &P1Crop,
                         const MSize outSize, MSize inSize) {
  MSizeF tempCrop;
  MSizeF fullSize;
  MY_LOGD("outsize(%dx%d)", outSize.w, outSize.h);
  MY_LOGD("insize(%dx%d)", inSize.w, inSize.h);
  tempCrop.w = div_round(P2Crop_2o.s.w * static_cast<float>(inSize.w),
                         static_cast<float>(P1Crop.s.w));
  tempCrop.h = div_round(P2Crop_2o.s.h * static_cast<float>(inSize.h),
                         static_cast<float>(P1Crop.s.h));
  fullSize.w = P2Crop_2o.s.w + P2Crop_2o.p.x * 2;
  fullSize.h = P2Crop_2o.s.h + P2Crop_2o.p.y * 2;
  MY_LOGD("temp crop(%fx%f)", tempCrop.w, tempCrop.h);
  if (tempCrop.w < static_cast<float>(outSize.w) ||
      tempCrop.h < static_cast<float>(outSize.h)) {
    tempCrop.w = static_cast<float>(outSize.w) *
                 static_cast<float>(P1Crop.s.w) / static_cast<float>(inSize.w);
    tempCrop.h = outSize.h * static_cast<float>(P1Crop.s.h) /
                 static_cast<float>(inSize.h);
    P2Crop_2o.s = tempCrop;
    P2Crop_2o.p.x = (fullSize.w - tempCrop.w) / 2.0f;
    P2Crop_2o.p.y = (fullSize.h - tempCrop.h) / 2.0f;
  }
}

static auto parseOutputStreamInfo(
    std::shared_ptr<UserConfigurationParams> config __unused,
    int64_t featureMode __unused,
    PipelineModelStream::ConfigureInfo& OutInfo) -> bool {
  MSize maxStreamSize = MSize(0, 0);
  auto isRawSplit =
    featureMode == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_RAW_SPLITTER;
  int32_t rawSplitSensorId = 0;
  auto checkPreProcStream =
    [&](uint32_t sensorId, std::shared_ptr<IImageStreamInfo> pStreamInfo) {
    MY_LOGD("preproc stream id : 0x%lX", pStreamInfo->getStreamId());
    auto& outInfo = (OutInfo.pPhysicalImage->at(sensorId));
    Utils::PortsManager::getInstance().setConfigInfo(
      sensorId, pStreamInfo, Utils::ePostProcDev);
    switch (NSCam::StreamIdUtils::getP1DMAPort(pStreamInfo->getStreamId())
      & 0xFFFF) {
      case MTK_HALCORE_STREAM_SOURCE_YUV_R1:
        MY_LOGD("find R1");
        outInfo.pImage_PreProc_Main1 = pStreamInfo;
        break;
      case MTK_HALCORE_STREAM_SOURCE_YUV_R2:
        outInfo.pImage_PreProc_Scaled1 = pStreamInfo;
        break;
      case MTK_HALCORE_STREAM_SOURCE_YUV_R3:
        MY_LOGD("find R3");
        outInfo.pImage_PreProc_Main2 = pStreamInfo;
        break;
      case MTK_HALCORE_STREAM_SOURCE_YUV_R4:
        outInfo.pImage_PreProc_Scaled2 = pStreamInfo;
        break;
      case MTK_HALCORE_STREAM_SOURCE_ME:
        if (gIsSwapME) {
          outInfo.pImage_PreProc_ME2 = pStreamInfo;
        } else {
          outInfo.pImage_PreProc_ME1 = pStreamInfo;
        }
        break;
      case MTK_HALCORE_STREAM_SOURCE_FD:
        if (gIsSwapME) {
          outInfo.pImage_PreProc_ME1 = pStreamInfo;
        } else {
          outInfo.pImage_PreProc_ME2 = pStreamInfo;
        }
        break;
      default:
        outInfo.pISPImage_PreProc_In = pStreamInfo;
        OutInfo.vInputImageSizes.emplace(sensorId, pStreamInfo->getImgSize());
        break;
    }
  };
  for (const auto& pair : config->vSensorInImageMap) {
    const auto& sensorId = pair.first;
    const auto& vImageStreams = pair.second;
    if (OutInfo.pPhysicalImage == nullptr) {
      OutInfo.pPhysicalImage = std::make_shared<SensorMap<PhysicalImage>>();
    }
    OutInfo.pPhysicalImage->emplace(sensorId, PhysicalImage());
    for (auto const& pStreamInfo : vImageStreams) {
      // parse physical stream
      checkPreProcStream(sensorId, pStreamInfo);
      if (isRawSplit) {
        rawSplitSensorId = sensorId;
      }
    }
  }
  for (auto const& s : config->vOutImageStreams) {
    auto const& pStreamInfo = s.second;
    bool isOut = false;
    if (likely(pStreamInfo != nullptr)) {
      isOut =
        (pStreamInfo->getStreamType() == eSTREAMTYPE_IMAGE_OUT) ? true : false;

      if (isRawSplit) {
        checkPreProcStream(rawSplitSensorId, pStreamInfo);
        continue;
      }
      switch (pStreamInfo->getImgFormat()) {
        case eImgFmt_ISP_DEVICE_TUNING:
          if (isOut) {
            MY_LOGD("has output hidl tuning isp stream");
            OutInfo.pISPImage_TuningOut = pStreamInfo;
          }
          break;
        case eImgFmt_RAW16:
        case eImgFmt_BAYER10:
        case eImgFmt_BAYER8_UNPAK:
        case eImgFmt_BAYER10_UNPAK:
        case eImgFmt_BAYER12_UNPAK:
        case eImgFmt_BAYER14_UNPAK:
        case eImgFmt_BAYER15_UNPAK:
        case eImgFmt_BAYER16_APPLY_LSC:
          if (isOut) {
            MY_LOGD("find out raw stream");
            OutInfo.pISPImage_RawOut = pStreamInfo;
          } else {
            MY_LOGW("should not be raw-in");
          }
          break;
        case eImgFmt_RGB888:
        case eImgFmt_RGB48:
        case eImgFmt_RGBA8888:
        case eImgFmt_AFBC_RGBA8888:
          if (isOut) {
            MY_LOGW("find out RGB stream, not support yet, use yuv out flow");
            OutInfo.vISPImage_YuvOut.emplace(s.first, pStreamInfo);
          } else {
            MY_LOGW("should not be rgb-in");
          }
          break;
        case eImgFmt_BLOB:  // AS-IS: should be removed in the future
        case eImgFmt_JPEG:  // TO-BE: Jpeg Capture
        case eImgFmt_JPEGR:
          {
            MY_LOGD("not support jpeg stream");
          }
          break;
        case eImgFmt_Y8:
        case eImgFmt_Y16:
        case eImgFmt_YV12:
        case eImgFmt_AFBC_YV12:
        case eImgFmt_NV21:
        case eImgFmt_AFBC_NV21:
        case eImgFmt_NV12:
        case eImgFmt_AFBC_NV12:
        case eImgFmt_YUY2:
        case eImgFmt_YUV_P010:
        case eImgFmt_AFBC_YUV_P010:
          if (isOut) {
            MY_LOGD("find output yuv stream");
            OutInfo.vISPImage_YuvOut.emplace(s.first, pStreamInfo);
            if ((0 !=
                (pStreamInfo->getUsageForConsumer() &
                  (mcam::eBUFFER_USAGE_HW_TEXTURE |
                    mcam::eBUFFER_USAGE_HW_COMPOSER))) ||
                (pStreamInfo->getStreamUseCase() ==
                  MTK_SCALER_AVAILABLE_STREAM_USE_CASES_PREVIEW)) {
              OutInfo.previewId = s.first;
            } else if ((0 !=
                (pStreamInfo->getUsageForConsumer() &
                  mcam::eBUFFER_USAGE_HW_VIDEO_ENCODER)) ||
                (pStreamInfo->getStreamUseCase() ==
                  MTK_SCALER_AVAILABLE_STREAM_USE_CASES_VIDEO_RECORD)) {
              OutInfo.videoId = s.first;
              OutInfo.videoImageSize = pStreamInfo->getImgSize();
              MY_LOGD("OutInfo.videoImageSize : %dx%d",
                OutInfo.videoImageSize.w, OutInfo.videoImageSize.h);
            }
          } else {
            MY_LOGW("should not be yuv-in");
          }
          break;
        default:
          MY_LOGE("[%s] Unsupported format:0x%x"
            , __FUNCTION__, pStreamInfo->getImgFormat());
          break;
      }
      if (maxStreamSize.size() <= pStreamInfo->getImgSize().size()) {
        maxStreamSize = pStreamInfo->getImgSize();
      }
    }
  }
  OutInfo.maxImageSize = maxStreamSize;

  return true;
}
static auto updateP1NodeResultSize(
    IMetadata* pHalMeta,
    std::shared_ptr<SensorMap<PhysicalImage>> pPhysicalImage,
    bool hasME1Buffer,
    bool hasME2Buffer) -> bool {
  MY_LOGD("modify MTK_P1NODE_RESULT_STREAM_SIZE_INFO");
  IMetadata::IEntry halEntry =
            pHalMeta->entryFor(MTK_P1NODE_RESULT_STREAM_SIZE_INFO);
  constexpr auto kGroupNum = 7;
  for (auto i = 0; i < halEntry.count(); i += kGroupNum) {
    NSCam::StreamId_T p1SId = halEntry.itemAt(i, Type2Type<MINT64>());
    auto port = StreamIdUtils::getP1DMAPort(p1SId);
    auto sensorId = StreamIdUtils::getP1SensorId(p1SId);
    switch (port) {
      case camsys::p1dma::YUV_R1:
        if (auto pImage_PreProc_Main1 =
                pPhysicalImage->at(sensorId).pImage_PreProc_Main1;
            pImage_PreProc_Main1 != nullptr) {
          halEntry.replaceItemAt(i, pImage_PreProc_Main1->getStreamId(),
            Type2Type<MINT64>());
        }
        break;
      case camsys::p1dma::YUV_R2:
        if (auto pImage_PreProc_Scaled1 =
                pPhysicalImage->at(sensorId).pImage_PreProc_Scaled1;
            pImage_PreProc_Scaled1 != nullptr) {
          halEntry.replaceItemAt(i, pImage_PreProc_Scaled1->getStreamId(),
            Type2Type<MINT64>());
        }
        break;
      case camsys::p1dma::YUV_R3:
        if (auto pImage_PreProc_Main2 =
                pPhysicalImage->at(sensorId).pImage_PreProc_Scaled1;
            pImage_PreProc_Main2 != nullptr) {
          halEntry.replaceItemAt(i, pImage_PreProc_Main2->getStreamId(),
            Type2Type<MINT64>());
        }
        break;
      case camsys::p1dma::YUV_R4:
        if (auto pImage_PreProc_Scaled2 =
                pPhysicalImage->at(sensorId).pImage_PreProc_Scaled2;
            pImage_PreProc_Scaled2 != nullptr) {
          halEntry.replaceItemAt(i, pImage_PreProc_Scaled2->getStreamId(),
            Type2Type<MINT64>());
        }
        break;
      case camsys::p1dma::ME:
        if (hasME2Buffer) {
          if (auto pImage_PreProc_ME2 =
                  pPhysicalImage->at(sensorId).pImage_PreProc_ME2;
              pImage_PreProc_ME2 != nullptr) {
            halEntry.replaceItemAt(i, pImage_PreProc_ME2->getStreamId(),
            Type2Type<MINT64>());
          }
        } else if (hasME1Buffer) {
          if (auto pImage_PreProc_ME1 =
                  pPhysicalImage->at(sensorId).pImage_PreProc_ME1;
              pImage_PreProc_ME1 != nullptr) {
            halEntry.replaceItemAt(i, pImage_PreProc_ME1->getStreamId(),
            Type2Type<MINT64>());
          }
        }
        break;
      default:
        MY_LOGE("unkown port id : %d", port);
    }
  }
  pHalMeta->update(MTK_P1NODE_RESULT_STREAM_SIZE_INFO, halEntry);
  MY_LOGD("dump MTK_P1NODE_RESULT_STREAM_SIZE_INFO +");
  for (auto i = 0; i < halEntry.count(); i++) {
    MY_LOGD("P1 crop [%d]: 0x%llX", i,
      halEntry.itemAt(i, Type2Type<MINT64>()));
  }
  MY_LOGD("dump MTK_P1NODE_RESULT_STREAM_SIZE_INFO -");
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
template <typename T>
inline MBOOL tryGetMetadata(IMetadata const* metadata,
                            MUINT32 const tag,
                            T& rVal) {
  if (metadata == NULL) {
    MY_LOGE("InMetadata == NULL");
    return MFALSE;
  }

  IMetadata::IEntry entry = metadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

/******************************************************************************
 *
 ******************************************************************************/
static void addStream(IPipelineContextBuilder* pPipelineContextBuilder,
                      uint32_t attribute,
                      std::shared_ptr<IMetaStreamInfo> const& pStreamInfo) {
  using StreamT = IPipelineContextBuilder::MetaStream;
  pPipelineContextBuilder->addStream(StreamT{
      .pStreamInfo = pStreamInfo,
      .attribute = attribute,
  });
}

static void addStream(
    IPipelineContextBuilder* pPipelineContextBuilder,
    uint32_t attribute,
    std::shared_ptr<IImageStreamInfo> const& pStreamInfo,
    std::shared_ptr<IImageStreamBufferProvider> const& provider = nullptr) {
  using StreamT = IPipelineContextBuilder::ImageStream;
  pPipelineContextBuilder->addStream(StreamT{
      .pStreamInfo = pStreamInfo,
      .attribute = attribute,
      .pProvider = provider,
  });
}

static int buildContextLocked_Streams(
    std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
    std::shared_ptr<IPipelineContext> pContext,
    PipelineModelStream::ConfigureInfo& OutInfo) {
  FUNC_START;
#define BuildStream(_type_, _pIStreamInfo_)                                   \
  do {                                                                        \
    if (_pIStreamInfo_ != nullptr) {                                          \
      addStream(pPipelineContextBuilder.get(), static_cast<uint32_t>(_type_), \
                _pIStreamInfo_);                                              \
    }                                                                         \
  } while (0)

  // preproc app meta stream
  for (const auto& pair : *(OutInfo.pPhysicalMeta)) {
      auto& physicalMeta = pair.second;
    BuildStream(StreamAttribute::APP_META_USER, physicalMeta.pAppMeta_In);
    BuildStream(StreamAttribute::APP_META_USER, physicalMeta.pHalMeta_In);
    BuildStream(StreamAttribute::APP_META_USER,
      physicalMeta.pAppMeta_PreProcOut);

    // preproc hal meta stream
    BuildStream(StreamAttribute::HAL_META_USER,
      physicalMeta.pHalMeta_PreProcOut);
  }
  // app meta stream
  BuildStream(StreamAttribute::APP_META_USER, OutInfo.pAppMeta_P2SOut);
  BuildStream(StreamAttribute::APP_META_USER, OutInfo.pAppMeta_P2PackOut);
  /*
  if (OutInfo.needP2S) {
    BuildStream(StreamAttribute::HAL_PRIVATE_META_USER,
                OutInfo.pEarlyHalMeta_PreProcOut);
  } else {
    OutInfo.pEarlyHalMeta_PreProcOut = nullptr;
  }
  */
  // hal meta stream
  BuildStream(StreamAttribute::HAL_META_USER, OutInfo.pHalMeta_P2SOut);

  // hal image stream
  for (const auto& pair : *(OutInfo.pPhysicalImage)) {
    auto& physicalImage = pair.second;
    if (OutInfo.needP2S && OutInfo.postConfigure == false) {
      BuildStream(StreamAttribute::HAL_IMAGE_POOL,
        physicalImage.pImage_PreProc_Main1);
      BuildStream(StreamAttribute::HAL_IMAGE_POOL,
        physicalImage.pImage_PreProc_Scaled1);
      BuildStream(StreamAttribute::HAL_IMAGE_POOL,
        physicalImage.pImage_PreProc_ME1);
      BuildStream(StreamAttribute::HAL_IMAGE_POOL,
        physicalImage.pImage_PreProc_Main2);
      BuildStream(StreamAttribute::HAL_IMAGE_POOL,
        physicalImage.pImage_PreProc_Scaled2);
      BuildStream(StreamAttribute::HAL_IMAGE_POOL,
        physicalImage.pImage_PreProc_ME2);
    } else {
      BuildStream(StreamAttribute::APP_IMAGE_USER,
        physicalImage.pImage_PreProc_Main1);
      BuildStream(StreamAttribute::APP_IMAGE_USER,
        physicalImage.pImage_PreProc_Scaled1);
      BuildStream(StreamAttribute::APP_IMAGE_USER,
        physicalImage.pImage_PreProc_ME1);
      BuildStream(StreamAttribute::APP_IMAGE_USER,
        physicalImage.pImage_PreProc_Main2);
      BuildStream(StreamAttribute::APP_IMAGE_USER,
        physicalImage.pImage_PreProc_Scaled2);
      BuildStream(StreamAttribute::APP_IMAGE_USER,
        physicalImage.pImage_PreProc_ME2);
    }

    // ISP input image stream
    BuildStream(StreamAttribute::APP_IMAGE_USER,
      physicalImage.pISPImage_PreProc_In);
  }

  //  ISP output image stream
  for (const auto& n : OutInfo.vISPImage_YuvOut) {
    BuildStream(StreamAttribute::APP_IMAGE_USER, n.second);
  }
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_RawOut);
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_TuningOut);
  //
#undef BuildStream
  auto err = pPipelineContextBuilder->buildStreams();
  if (err != true) {
    MY_LOGE("build isp pipeline model stream failed");
  }
  FUNC_END;
  //
  return Core_OK;
}

/******************************************************************************
 *
 ******************************************************************************/
static int buildContextLocked_P2SNode(
    std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
    std::shared_ptr<IPipelineContext> pContext,
    std::shared_ptr<StreamingFeatureSetting> pStreamingFeatureSetting,
    PipelineModelStream::ConfigureInfo& OutInfo,
    std::vector<int32_t>& sensorIds) {
  typedef P2StreamingNode NodeT;

  NodeId_T const nodeId = eNODEID_P2StreamNode;
  if (sensorIds.size() == 0) {
    MY_LOGE("without sensor ids");
    return -1;
  }
  //
  NodeT::InitParams initParam;
  {
    initParam.openId = (MUINT32)sensorIds[0];
    initParam.nodeId = nodeId;
    for (size_t i = 1; i < sensorIds.size(); i++)
      initParam.subOpenIdList.push_back((MUINT32)sensorIds[i]);
    initParam.nodeName = "P2StreamNode";
    initParam.cameraInfoMap = *(OutInfo.pCameraInfoMap);
    initParam.pNodeCallback = pContext->getNodeCallback();
  }
  if (OutInfo.vISPImage_YuvOut.size() == 0) {
    OutInfo.needP2S = false;
    MY_LOGI("No need P2S node");
    return 0;
  }

  OutInfo.needP2S = true;
  //
  std::set<StreamId_T> oMetaStreams, iMetaStreams, oImageStreams, iImageStreams;
  NodeT::ConfigParams cfgParam;
  std::map<StreamId_T, StreamId_T> outSrcMap;
  bool isMultiBundle = pStreamingFeatureSetting->bIsMultiBundle;
  auto main1SensorId = sensorIds[0];
  {
    // p2s input physical meta
    // in meta
    for (const auto& pair : *(OutInfo.pPhysicalMeta)) {
      auto& sensorId = pair.first;
      auto& physicalMeta = pair.second;
      if (sensorId == main1SensorId) {
        add_meta_stream(iMetaStreams, cfgParam.pInAppMeta,
                        physicalMeta.pAppMeta_In);
        add_meta_stream(iMetaStreams, cfgParam.pInAppRetMeta,
                        physicalMeta. pAppMeta_PreProcOut);
        add_meta_stream(iMetaStreams, cfgParam.pInHalMeta,
                        physicalMeta.pHalMeta_PreProcOut);
        /*
        add_meta_stream(iMetaStreams, cfgParam.pInEarlyHalMeta,
                        physicalMeta.pEarlyHalMeta_PreProcOut);
        */
        auto iter = OutInfo.pPhysicalImage->find(sensorId);
        if (iter != OutInfo.pPhysicalImage->end()) {
          const auto& physicalImage = iter->second;
          // p2s input physical image
          // input image
          add_image_stream(iImageStreams, cfgParam.pInResizeds, 1,
                          physicalImage.pImage_PreProc_Main1);
          add_image_stream(iImageStreams, cfgParam.pInResizeds, 2,
                          physicalImage.pImage_PreProc_Scaled1);
          add_image_stream(iImageStreams, cfgParam.pInResizeds, 3,
                          physicalImage.pImage_PreProc_Main2);
          add_image_stream(iImageStreams, cfgParam.pInResizeds, 4,
                          physicalImage.pImage_PreProc_Scaled2);
          add_image_stream(iImageStreams, cfgParam.pInExtMeRaw,
                            physicalImage.pImage_PreProc_ME2);
          add_image_stream(iImageStreams, cfgParam.pInMeRaw,
                            physicalImage.pImage_PreProc_ME1);
        }
      } else {
        struct NodeT::ConfigParams::P1SubStreams subStreams;
        add_meta_stream(iMetaStreams, subStreams.pInAppRetMeta_Sub,
          physicalMeta.pAppMeta_PreProcOut);
        add_meta_stream(iMetaStreams, subStreams.pInHalMeta_Sub,
          physicalMeta.pHalMeta_PreProcOut);
        /*
        add_meta_stream(iMetaStreams, subStreams.pInEarlyHalMeta_Sub,
          physicalMeta.pEarlyHalMeta_PreProcOut);
        */
        auto iter = OutInfo.pPhysicalImage->find(sensorId);
        if (iter != OutInfo.pPhysicalImage->end()) {
          const auto& physicalImage = iter->second;
          add_image_stream(iImageStreams, subStreams.pInResizeds_Sub, 1,
                          physicalImage.pImage_PreProc_Main1);
          add_image_stream(iImageStreams, subStreams.pInResizeds_Sub, 2,
                          physicalImage.pImage_PreProc_Scaled1);
          add_image_stream(iImageStreams, subStreams.pInResizeds_Sub, 3,
                          physicalImage.pImage_PreProc_Main2);
          add_image_stream(iImageStreams, subStreams.pInResizeds_Sub, 4,
                          physicalImage.pImage_PreProc_Scaled2);
          add_image_stream(iImageStreams, subStreams.pInExtMeRaw_Sub,
                            physicalImage.pImage_PreProc_ME2);
          add_image_stream(iImageStreams, subStreams.pInMeRaw_Sub,
                            physicalImage.pImage_PreProc_ME1);
        }
        subStreams.sensorId = sensorId;
        cfgParam.vP1SubStreamsInfo.push_back(subStreams);
      }
    }

    // out meta
    add_meta_stream(oMetaStreams, cfgParam.pOutAppMeta,
                    OutInfo.pAppMeta_P2SOut);
    add_meta_stream(oMetaStreams, cfgParam.pOutHalMeta,
                    OutInfo.pHalMeta_P2SOut);


    // output image
    auto getBundleStreamId = [&](const uint32_t& sensorId,
                                 StreamId_T outStreamId,
                                 const MSize& imageSize) -> StreamId_T {
      MY_LOGD("cam(%d) Out[0x%09" PRIx64 "](%dx%d)",
        sensorId, outStreamId, imageSize.w, imageSize.h);
      // 1. customized bundle policy
      auto it = pStreamingFeatureSetting->customBundleStream.find(outStreamId);
      if (it != pStreamingFeatureSetting->customBundleStream.end()) {
        MY_LOGD("customization bundle = Out[0x%09" PRIx64 "](%dx%d)="
                "Map(0x%09" PRIx64 ")->(0x%09" PRIx64 ")",
                outStreamId, imageSize.w, imageSize.h, it->first, it->second);
        return it->second;
      }
      // 2. default bundle policy
      const auto& physicalImage = OutInfo.pPhysicalImage->at(sensorId);
      if (physicalImage.pImage_PreProc_Main1 == nullptr) {
        return physicalImage.pImage_PreProc_Main2->getStreamId();
      } else if (physicalImage.pImage_PreProc_Main2 == nullptr) {
        return physicalImage.pImage_PreProc_Main1->getStreamId();
      } else {
        // assume pImage_PreProc_Main2 is smaller
        if (imageSize.w <= physicalImage.pImage_PreProc_Main2->getImgSize().w &&
            imageSize.h <= physicalImage.pImage_PreProc_Main2->getImgSize().h) {
          return physicalImage.pImage_PreProc_Main2->getStreamId();
        }
        return physicalImage.pImage_PreProc_Main1->getStreamId();
      }
    };
    for (const auto& n : OutInfo.vISPImage_YuvOut) {
      if (NSCam::StreamIdUtils::getDMAPort(n.second->getStreamId()) ==
        MTK_HALCORE_STREAM_SOURCE_YUV_IMGSYS_LOW_QUALITY) {
        add_image_stream(oImageStreams, cfgParam.pOutFDImage, n.second);
        MY_LOGD("found custom img2o yuv");
      } else if (NSCam::StreamIdUtils::getDMAPort(n.second->getStreamId()) ==
        MTK_HALCORE_STREAM_SOURCE_YUV_IMGSYS_FULL) {
        add_image_stream(oImageStreams, cfgParam.pOutFullImage, n.second);
        MY_LOGD("found custom img3o yuv");
      } else {
        add_image_stream(oImageStreams, cfgParam.vOutImage, n.second);
        MY_LOGD("found custom yuv");
      }
      outSrcMap[n.second->getStreamId()] = getBundleStreamId(
        main1SensorId, n.second->getStreamId(), n.second->getImgSize());
    }
  }
  auto p2ConfigPolicy =
    pipeline::policy::makePolicy_P2StreamingNodeConfigParams_Default();
  if (p2ConfigPolicy == nullptr) {
    MY_LOGE("create p2s node policy failed");
    return -1;
  }
  SecureInfo secInfo;
  secInfo.type = SecType::mem_normal;
  P2StreamingNodeConfigParamsPolicy_InParams inParam{
    .pInitParams = &initParam,
    .pConfigParams = &cfgParam,
    .pStreamingFeatureSetting = pStreamingFeatureSetting.get(),
    .masterSensorId = main1SensorId,
    .isYUVSensor = false,
    .pAppParams = &(OutInfo.sessionParams),
    .pHalParams = &(OutInfo.halMeta),
    .secureInfo = secInfo,
    .configTimestamp = 0,
    .isVideoMode = static_cast<bool>(OutInfo.isVideoMode),
    .videoSize = OutInfo.videoImageSize,
    .isConstrainedHighSpeedMode = false,
  };
  P2StreamingNodeConfigParamsPolicy_OutParams outParam{
    .mUsageHint = &(cfgParam.mUsageHint),
  };
  P2StreamingNodeConfigParamsPolicy_Params policyParam{
    .Out = outParam,
    .In = inParam,
  };
  p2ConfigPolicy(policyParam);

  auto const& p2Usage = cfgParam.mUsageHint;
  #if 0
  P2Common::UsageHint p2Usage;
  {
    p2Usage.mP2NodeType = P2Common::P2_NODE_COMMON;
    p2Usage.m3DNRMode = pStreamingFeatureSetting->nr3dMode;
    p2Usage.mAISSMode = false;
    p2Usage.mFSCMode = pStreamingFeatureSetting->fscMode;
    p2Usage.mUseTSQ = pStreamingFeatureSetting->bEnableTSQ;
    p2Usage.mTP = pStreamingFeatureSetting->supportedScenarioFeatures;
    p2Usage.mFSCMaxMarginRatio = pStreamingFeatureSetting->fscMaxMarginRatio;
    p2Usage.mTPMarginRatio = pStreamingFeatureSetting->targetRrzoRatio;
    p2Usage.mTotalMarginRatio = pStreamingFeatureSetting->totalRatio;
    p2Usage.mAppSessionMeta = OutInfo.sessionParams;
    p2Usage.mDsdnHint = pStreamingFeatureSetting->dsdnHint;
    p2Usage.mOutSrcMap = outSrcMap;
    p2Usage.mEnableUFBCYUV = pStreamingFeatureSetting->bEnableUFBCYUV;
    p2Usage.mInCfg.mP1F0Fmt = (
        pStreamingFeatureSetting->addp1F0Format != -1 &&
        pStreamingFeatureSetting->p1F0Format != -1) ?
        static_cast<EImageFormat>(pStreamingFeatureSetting->addp1F0Format) :
        (pStreamingFeatureSetting->p1F0Format != -1) ?
        static_cast<EImageFormat>(pStreamingFeatureSetting->p1F0Format) :
        eImgFmt_UNKNOWN;
    p2Usage.mInCfg.mP1F1Fmt = (pStreamingFeatureSetting->p1F1Format != -1) ?
        static_cast<EImageFormat>(pStreamingFeatureSetting->p1F1Format) :
        eImgFmt_UNKNOWN;
    p2Usage.mInCfg.mP1ExtF0Fmt = (pStreamingFeatureSetting->addp1F0Format != -1
        && pStreamingFeatureSetting->p1F0Format != -1) ?
        static_cast<EImageFormat>(pStreamingFeatureSetting->p1F0Format) :
        eImgFmt_UNKNOWN;
    {
      for (const auto& pair : p2Usage.mOutSrcMap) {
        MY_LOGD("Stream[0x%09" PRIx64 "]bundle=Stream[0x%09" PRIx64 "]",
                pair.first, pair.second);
      }
    }
    p2Usage.mInCfg.mReqFps = pStreamingFeatureSetting->reqFps;
    p2Usage.mInCfg.mP1Batch = 1;
    // MCNRCfg
    auto toDsMode = [](int dsNum) -> P2Common::MCNRDsMode {
      switch (dsNum) {
        case 2:
          return P2Common::MCNR_Down2;
        case 4:
          return P2Common::MCNR_Down4;
        case 42:
          return P2Common::MCNR_Down42;
        default:
          return P2Common::MCNR_None;
      }
      return P2Common::MCNR_None;
    };

    P2Common::UsageHint::MCNRProp mcnrProp;

    // TODO(MTK): Tmp code for build pass

    const auto baseMode = isMultiBundle ?
        &pStreamingFeatureSetting->mcnrConfigMap.at(main1SensorId).addMode :
        &pStreamingFeatureSetting->mcnrConfigMap.at(main1SensorId).mode;
    const auto extMode = isMultiBundle ?
        &pStreamingFeatureSetting->mcnrConfigMap.at(main1SensorId).mode :
        nullptr;

    p2Usage.mMCNRCfgMap[main1SensorId].mDsMode = toDsMode(baseMode->dsNum);
    p2Usage.mMCNRCfgMap[main1SensorId].mLayer = baseMode->layerNum;
    if (extMode != nullptr) {
      p2Usage.mMCNRCfgMap[main1SensorId].mExtDsMode =
          toDsMode(extMode->dsNum);
      p2Usage.mMCNRCfgMap[main1SensorId].mExtLayer = extMode->layerNum;
    } else if (pStreamingFeatureSetting->bIsInline &&
               pStreamingFeatureSetting->eisExtraBufNum > 0) {
      p2Usage.mMCNRCfgMap[main1SensorId].mExtDsMode =
          toDsMode(baseMode->dsNum);
      p2Usage.mMCNRCfgMap[main1SensorId].mExtLayer = baseMode->layerNum;
    }

    mcnrProp.mInLine = pStreamingFeatureSetting->bIsInline;
    mcnrProp.mMarginRatio = pStreamingFeatureSetting->mcnrProp.marginRatio;

    p2Usage.mMCNRProp = mcnrProp;
    p2Usage.mIsMultiBundle = pStreamingFeatureSetting->bIsMultiBundle;
    p2Usage.mQueueMode = (pStreamingFeatureSetting->bIsInline &&
                          pStreamingFeatureSetting->eisExtraBufNum > 0)
      ? P2Common::Queue_P1Out
      : P2Common::Queue_None;
    p2Usage.mQueueMode = (pStreamingFeatureSetting->mPreTPIConfig.mIsRun)
      ? (pStreamingFeatureSetting->mPreTPIConfig.mIsDiv ||
         p2Usage.mQueueMode == P2Common::Queue_P1Out)
         ? P2Common::Queue_PTPIOut
         : p2Usage.mQueueMode
      : p2Usage.mQueueMode;

    MY_LOGD_IF(1,
                 "DsMode(%d),Layer(%d),ExtDsMode(%d),ExtLayer(%d),"
                 "InLine(%d),QueueMode(%d),TotalMarginRatio(%f)",
                 p2Usage.mMCNRCfgMap[main1SensorId].mDsMode,
                 p2Usage.mMCNRCfgMap[main1SensorId].mLayer,
                 p2Usage.mMCNRCfgMap[main1SensorId].mExtDsMode,
                 p2Usage.mMCNRCfgMap[main1SensorId].mExtLayer,
                 p2Usage.mMCNRProp.mInLine, p2Usage.mQueueMode,
                 p2Usage.mTotalMarginRatio);

    // GroupInMap
    const auto baseInline =
        (pStreamingFeatureSetting->bIsInline && isMultiBundle) ?
        (pStreamingFeatureSetting->addInlineF0.count(main1SensorId) > 0) ?
         &pStreamingFeatureSetting->addInlineF0.at(main1SensorId) : nullptr :
        (pStreamingFeatureSetting->inlineF0.count(main1SensorId) > 0) ?
         &pStreamingFeatureSetting->inlineF0.at(main1SensorId) : nullptr;
    const auto extInline =
        (pStreamingFeatureSetting->bIsInline && isMultiBundle) ?
        (pStreamingFeatureSetting->inlineF0.count(main1SensorId) > 0) ?
         &pStreamingFeatureSetting->inlineF0.at(main1SensorId) : nullptr
        : nullptr;
    // YUVO
    bool hasExtF0 = false;
    if (isMultiBundle &&
        OutInfo.pImage_PreProc_Main1 != nullptr &&
        OutInfo.pImage_PreProc_Scaled1 != nullptr &&
        OutInfo.pImage_PreProc_Main2 != nullptr &&
        OutInfo.pImage_PreProc_Scaled2) {
      // Preview f0 = PreProc_Main2
      {
        const auto& r3stream = OutInfo.pImage_PreProc_Main2;
        p2Usage.mGroupInMap[main1SensorId].mF0.mID = r3stream->getStreamId();
        p2Usage.mGroupInMap[main1SensorId].mF0.mP1Size = r3stream->getImgSize();
        p2Usage.mGroupInMap[main1SensorId].mF0.mP2Size =
          (baseInline != nullptr && baseInline->size() > 0) ?
           *baseInline : r3stream->getImgSize();
      }
      // Preview f1 = pImage_PreProc_Scaled2
      {
        const auto& r4stream = OutInfo.pImage_PreProc_Scaled2;
        p2Usage.mGroupInMap[main1SensorId].mF1.mID = r4stream->getStreamId();
        p2Usage.mGroupInMap[main1SensorId].mF1.mP1Size = r4stream->getImgSize();
      }
      // Record f0 = PreProc_Main1
      {
        const auto& r1stream = OutInfo.pImage_PreProc_Main1;
        p2Usage.mGroupInMap[main1SensorId].mExtF0.mID = r1stream->getStreamId();
        p2Usage.mGroupInMap[main1SensorId].mExtF0.mP1Size =
            r1stream->getImgSize();
        p2Usage.mGroupInMap[main1SensorId].mExtF0.mP2Size =
            (extInline != nullptr && extInline->size() > 0) ?
            *extInline : r1stream->getImgSize();
        hasExtF0 = true;
      }
      // Record f1 = pImage_PreProc_Scaled1
      {
        const auto& r2stream = OutInfo.pImage_PreProc_Scaled1;
        p2Usage.mGroupInMap[main1SensorId].mExtF1.mID = r2stream->getStreamId();
        p2Usage.mGroupInMap[main1SensorId].mExtF1.mP1Size =
          r2stream->getImgSize();
      }
    } else {
      // single bundle
      if (OutInfo.pImage_PreProc_Main1 != nullptr) {
        // f0 = PreProc_Main1
        const auto& f0stream = OutInfo.pImage_PreProc_Main1;
        p2Usage.mGroupInMap[main1SensorId].mF0.mID = f0stream->getStreamId();
        p2Usage.mGroupInMap[main1SensorId].mF0.mP1Size = f0stream->getImgSize();
        p2Usage.mGroupInMap[main1SensorId].mF0.mP2Size =
            (baseInline != nullptr && baseInline->size() > 0) ?
             *baseInline : f0stream->getImgSize();
        // f1 = pImage_PreProc_Scaled1
        if (OutInfo.pImage_PreProc_Scaled1 != nullptr) {
          const auto& f1stream = OutInfo.pImage_PreProc_Scaled1;
          p2Usage.mGroupInMap[main1SensorId].mF1.mID = f1stream->getStreamId();
          p2Usage.mGroupInMap[main1SensorId].mF1.mP1Size =
            f1stream->getImgSize();
        }
        OutInfo.mePath = MTK_ISP_P1_ME_PATH_R1;
      } else if (OutInfo.pImage_PreProc_Main2 != nullptr) {
        // f0 = PreProc_Main2
        const auto& f0stream = OutInfo.pImage_PreProc_Main2;
        p2Usage.mGroupInMap[main1SensorId].mF0.mID = f0stream->getStreamId();
        p2Usage.mGroupInMap[main1SensorId].mF0.mP1Size = f0stream->getImgSize();
        p2Usage.mGroupInMap[main1SensorId].mF0.mP2Size =
            (baseInline != nullptr && baseInline->size() > 0) ?
             *baseInline : f0stream->getImgSize();
        // f1 = pImage_PreProc_Scaled2
        if (OutInfo.pImage_PreProc_Scaled2 != nullptr) {
          const auto& f1stream = OutInfo.pImage_PreProc_Scaled2;
          p2Usage.mGroupInMap[main1SensorId].mF1.mID = f1stream->getStreamId();
          p2Usage.mGroupInMap[main1SensorId].mF1.mP1Size =
            f1stream->getImgSize();
        }
        OutInfo.mePath = MTK_ISP_P1_ME_PATH_R3;
      }
    }
    // DRZS4NOR3
    const auto& mestream = OutInfo.pImage_PreProc_ME1;
    const auto& me2stream = OutInfo.pImage_PreProc_ME2;
    if (isMultiBundle && mestream != nullptr && me2stream != nullptr)  {
      p2Usage.mGroupInMap[main1SensorId].mME0.mID = me2stream->getStreamId();
      p2Usage.mGroupInMap[main1SensorId].mME0.mP1Size = me2stream->getImgSize();
      p2Usage.mGroupInMap[main1SensorId].mExtME0.mID = mestream->getStreamId();
      p2Usage.mGroupInMap[main1SensorId].mExtME0.mP1Size
        = mestream->getImgSize();
      OutInfo.mePath = MTK_ISP_P1_ME_PATH_R1;
    } else if (mestream != nullptr) {
      if (hasExtF0) {
        p2Usage.mGroupInMap[main1SensorId].mExtME0.mID =
          mestream->getStreamId();
        p2Usage.mGroupInMap[main1SensorId].mExtME0.mP1Size =
          mestream->getImgSize();
        OutInfo.mePath = MTK_ISP_P1_ME_PATH_R1;
      } else {
        p2Usage.mGroupInMap[main1SensorId].mME0.mID =
          mestream->getStreamId();
        p2Usage.mGroupInMap[main1SensorId].mME0.mP1Size =
          mestream->getImgSize();
      }
    }
    MY_LOGD_IF(1,
               "cam(%d)f0(0x%09" PRIx64 ",%dx%d,%dx%d),"
               "f1(0x%09" PRIx64",%dx%d,%dx%d),"
               "extf0(0x%09" PRIx64 ",%dx%d,%dx%d),"
               "extf1(0x%09" PRIx64 ",%dx%d,%dx%d)"
               "me(0x%09" PRIx64 ",%dx%d,%dx%d)"
               "extme(0x%09" PRIx64 ",%dx%d,%dx%d)",
               main1SensorId,
               p2Usage.mGroupInMap[main1SensorId].mF0.mID,
               p2Usage.mGroupInMap[main1SensorId].mF0.mP1Size.w,
               p2Usage.mGroupInMap[main1SensorId].mF0.mP1Size.h,
               p2Usage.mGroupInMap[main1SensorId].mF0.mP2Size.w,
               p2Usage.mGroupInMap[main1SensorId].mF0.mP2Size.h,
               p2Usage.mGroupInMap[main1SensorId].mF1.mID,
               p2Usage.mGroupInMap[main1SensorId].mF1.mP1Size.w,
               p2Usage.mGroupInMap[main1SensorId].mF1.mP1Size.h,
               p2Usage.mGroupInMap[main1SensorId].mF1.mP2Size.w,
               p2Usage.mGroupInMap[main1SensorId].mF1.mP2Size.h,
               p2Usage.mGroupInMap[main1SensorId].mExtF0.mID,
               p2Usage.mGroupInMap[main1SensorId].mExtF0.mP1Size.w,
               p2Usage.mGroupInMap[main1SensorId].mExtF0.mP1Size.h,
               p2Usage.mGroupInMap[main1SensorId].mExtF0.mP2Size.w,
               p2Usage.mGroupInMap[main1SensorId].mExtF0.mP2Size.h,
               p2Usage.mGroupInMap[main1SensorId].mExtF1.mID,
               p2Usage.mGroupInMap[main1SensorId].mExtF1.mP1Size.w,
               p2Usage.mGroupInMap[main1SensorId].mExtF1.mP1Size.h,
               p2Usage.mGroupInMap[main1SensorId].mExtF1.mP2Size.w,
               p2Usage.mGroupInMap[main1SensorId].mExtF1.mP2Size.h,
               p2Usage.mGroupInMap[main1SensorId].mME0.mID,
               p2Usage.mGroupInMap[main1SensorId].mME0.mP1Size.w,
               p2Usage.mGroupInMap[main1SensorId].mME0.mP1Size.h,
               p2Usage.mGroupInMap[main1SensorId].mME0.mP2Size.w,
               p2Usage.mGroupInMap[main1SensorId].mME0.mP2Size.h,
               p2Usage.mGroupInMap[main1SensorId].mExtME0.mID,
               p2Usage.mGroupInMap[main1SensorId].mExtME0.mP1Size.w,
               p2Usage.mGroupInMap[main1SensorId].mExtME0.mP1Size.h,
               p2Usage.mGroupInMap[main1SensorId].mExtME0.mP2Size.w,
               p2Usage.mGroupInMap[main1SensorId].mExtME0.mP2Size.h);
    p2Usage.mPackedEisInfo = pStreamingFeatureSetting->eisInfo.toPackedData();
    p2Usage.mWarpoutRatio = pStreamingFeatureSetting->warpoutRatio;
    if (OutInfo.isVideoMode) {
      p2Usage.mHasVideo = true;
      p2Usage.mAppMode = P2Common::APP_MODE_VIDEO;
      p2Usage.mOutCfg.mVideoSize = OutInfo.videoImageSize;
    }
    p2Usage.mOutCfg.mMaxOutNum = cfgParam.vOutImage.size();
    p2Usage.mOutSizeVector.reserve(cfgParam.vOutImage.size());
    for (const auto& n : cfgParam.vOutImage) {
      p2Usage.mOutSizeVector.push_back(n->getImgSize());
      if (n->getStreamId() == pStreamingFeatureSetting->dispStream.first) {
        p2Usage.mOutCfg.mDisplaySize = n->getImgSize();
      }
    }
    p2Usage.mOutCfg.mHasPhysical = false;
    // HDR10
    p2Usage.mIsHdr10 = pStreamingFeatureSetting->bIsHdr10 ? MTRUE : MFALSE;
    p2Usage.mHdr10Spec = pStreamingFeatureSetting->hdr10Spec;
    // TPI
    {
      auto &cfg = p2Usage.mTPICustomConfig;
      auto &o = cfg.mPreTPI;
      auto &i = pStreamingFeatureSetting->mPreTPIConfig;
      cfg.mTimestamp = static_cast<int64_t>(0);
      o.mIsRun       = i.mIsRun;
      o.mImgFormat   = i.mImgFormat;
      o.mMargin      = i.mMargin;
      o.mQueueCount  = i.mQueueCount;
      o.mIsAccessImg = i.mIsAccessImg;
      o.mIsReBuildImg = i.mIsReBuildImg;
      o.mIsNeedWarp  = i.mIsNeedWarp;
      o.mIsDiv       = i.mIsDiv;
    }
    //
    p2Usage.mDispStreamId = pStreamingFeatureSetting->dispStream.first;
  }
  cfgParam.mUsageHint = p2Usage;
  #endif
  //
  auto pNode = makeINodeActor(
      NodeT::createInstance(P2StreamingNode::PASS2_STREAM, p2Usage));
  pNode->setInitOrder(
      -1);  // P2CaptureNode (default order: P2StreamNode -> P2CaptureNode)
  pNode->setInitTimeout(30000000000);
  pNode->setInitParam(initParam);
  pNode->setConfigParam(&cfgParam);
  //
  auto builder = pPipelineContextBuilder->makeNodeBuilder();
  MY_LOGF_IF(builder == nullptr, "Bad NodeBuilder");
  builder->setNode(pNode);
  builder->setStream(eSTREAMTYPE_IMAGE_IN, std::move(iImageStreams));
  builder->setStream(eSTREAMTYPE_META_IN, std::move(iMetaStreams));
  builder->setStream(eSTREAMTYPE_IMAGE_OUT, std::move(oImageStreams));
  builder->setStream(eSTREAMTYPE_META_OUT, std::move(oMetaStreams));
  //
  if (!builder->build()) {
    MY_LOGE("build node %s failed", toHexString(nodeId).c_str());
    return -1;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
static int buildContextLocked_P2IspTuningDataPackNode(
    std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
    std::shared_ptr<IPipelineContext> pContext,
    PipelineModelStream::ConfigureInfo& OutInfo,
    std::vector<int32_t>& sensorIds) {
  typedef IspTuningDataPackNode NodeT;
  //
  NodeId_T const nodeId = eNODEID_P2YuvIspTuningDataPackNode;
  //
  NodeT::InitParams initParam;
  {
    initParam.openId = sensorIds[0];
    for (size_t i = 1; i < sensorIds.size(); i++)
      initParam.subOpenIdList.push_back((MUINT32)sensorIds[i]);
    initParam.nodeId = nodeId;
    initParam.nodeName = "P2YuvIspTuningDataPackNode";
    initParam.pNodeCallback = pContext->getNodeCallback();
  }
  if (OutInfo.pISPImage_TuningOut == nullptr || OutInfo.needP2S == false) {
    OutInfo.needISPPack = false;
    MY_LOGI("No need P2YuvIspTuningDataPackNode node");
    return Core_OK;
  }
  NodeT::ConfigParams cfgParam;
  NodeT::ConfigParams::PackStreamInfo streamInfo;
  //
  std::set<StreamId_T> oMetaStreams, iMetaStreams, oImageStreams, iImageStreams;
  {
    cfgParam.sourceType = IspTuningDataPackNode::YuvFromP2;
    for (const auto& pair : *(OutInfo.pPhysicalMeta)) {
      auto& sensorId = pair.first;
      auto& physicalMeta = pair.second;
      if (sensorId == sensorIds[0]) {
        streamInfo.pvInAppCtlMetaInfo.push_back(
          physicalMeta.pAppMeta_In);
        add_stream_to_set(iMetaStreams, physicalMeta.pAppMeta_In);
      }
      streamInfo.pvInP1AppMetaInfo.push_back(
        physicalMeta.pAppMeta_PreProcOut);
      add_stream_to_set(iMetaStreams, physicalMeta.pAppMeta_PreProcOut);
    }
    streamInfo.pvInP2AppMetaInfo.push_back(OutInfo.pAppMeta_P2SOut);
    streamInfo.pvInHalMetaInfo.push_back(OutInfo.pHalMeta_P2SOut);
    streamInfo.pOutImgInfo = OutInfo.pISPImage_TuningOut;
    streamInfo.pOutAppMetaInfo = OutInfo.pAppMeta_P2PackOut;

    cfgParam.pvStreamInfoMap.emplace(0, streamInfo);
  }
  //
  auto pNode = makeINodeActor(NodeT::createInstance());
  pNode->setInitOrder(-1);
  pNode->setInitTimeout(30000000000);
  pNode->setInitParam(initParam);
  pNode->setConfigParam(&cfgParam);
  //
  add_stream_to_set(iMetaStreams, OutInfo.pAppMeta_P2SOut);
  add_stream_to_set(iMetaStreams, OutInfo.pHalMeta_P2SOut);
  //
  add_stream_to_set(oImageStreams, OutInfo.pISPImage_TuningOut);
  add_stream_to_set(oMetaStreams, OutInfo.pAppMeta_P2PackOut);
  //
  auto builder = pPipelineContextBuilder->makeNodeBuilder();
  MY_LOGF_IF(builder == nullptr, "Bad NodeBuilder");
  builder->setNode(pNode);
  builder->setStream(eSTREAMTYPE_IMAGE_IN, std::move(iImageStreams));
  builder->setStream(eSTREAMTYPE_META_IN, std::move(iMetaStreams));
  builder->setStream(eSTREAMTYPE_IMAGE_OUT, std::move(oImageStreams));
  builder->setStream(eSTREAMTYPE_META_OUT, std::move(oMetaStreams));
  //
  if (!builder->build()) {
    MY_LOGE("build node %s failed", toHexString(nodeId).c_str());
    return -1;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
static int buildContextLocked_PreProcNode(
    std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
    std::shared_ptr<IPipelineContext> pContext,
    std::shared_ptr<StreamingFeatureSetting> pSetting,
    PipelineModelStream::ConfigureInfo& OutInfo,
    std::vector<int32_t>& sensorIds) {
  typedef PreProcNode NodeT;
  //
  NodeId_T const nodeId = eNODEID_PreProcNode;
  //
  NodeT::InitParams initParam;
  {
    initParam.openId = sensorIds[0];
    initParam.nodeId = nodeId;
    initParam.nodeName = "PreProcNode";
    initParam.pNodeCallback = pContext->getNodeCallback();
  }
  auto needProcNode = false;
  for (const auto& pair : *(OutInfo.pPhysicalImage)) {
    auto& sensorId = pair.first;
    auto& physicalImage = pair.second;
    if (physicalImage.pImage_PreProc_Main1 != nullptr
      || physicalImage.pImage_PreProc_Main2 != nullptr) {
      needProcNode = true;
    }
  }
  if (!needProcNode) {
      MY_LOGE("No need PreProc node, must use PreProc node be root node");
      return -1;
  }
  NSCam::IMetadata cfgHalMeta;
  if (OutInfo.mePath != MTK_ISP_P1_ME_PATH_UNKNOWN) {
    IMetadata::IEntry entry(MTK_ISP_P1_ME_PATH_SELECT);
    entry.push_back(OutInfo.mePath, Type2Type<MINT32>());
    cfgHalMeta.update(entry.tag(), entry);
  }
  NodeT::ConfigParams cfgParam;
  std::set<StreamId_T> oMetaStreams, iMetaStreams, oImageStreams, iImageStreams;
  {
    for (const auto& pair : *(OutInfo.pPhysicalMeta)) {
      auto& sensorId = pair.first;
      auto& physicalMeta = pair.second;
      std::array<std::shared_ptr<IMetaStreamInfo>,
        NSCam::v3::pipeline::PreProc::META_STREAM_NUM>
        metaStreamInfos;
      add_meta_stream(iMetaStreams,
        metaStreamInfos[NSCam::v3::pipeline::PreProc::META_STREAM_IN_APP],
        physicalMeta.pAppMeta_In);
      add_meta_stream(iMetaStreams,
        metaStreamInfos[NSCam::v3::pipeline::PreProc::META_STREAM_IN_HAL],
        physicalMeta.pHalMeta_In);
      add_meta_stream(oMetaStreams,
        metaStreamInfos[NSCam::v3::pipeline::PreProc::META_STREAM_OUT_APP],
        physicalMeta.pAppMeta_PreProcOut);
      add_meta_stream(oMetaStreams,
        metaStreamInfos[NSCam::v3::pipeline::PreProc::META_STREAM_OUT_HAL],
        physicalMeta.pHalMeta_PreProcOut);
      /*
      add_meta_stream(oMetaStreams,
        metaStreamInfos[NSCam::v3::pipeline::PreProc::META_STREAM_OUT_EARLY_HAL],
        physicalMeta.pEarlyHalMeta_PreProcOut);
      */
      cfgParam.metaStreamInfoMap.emplace(sensorId, metaStreamInfos);
    }
    for (const auto& pair : *(OutInfo.pPhysicalImage)) {
      auto& sensorId = pair.first;
      auto& physicalImage = pair.second;

      std::array<std::shared_ptr<IImageStreamInfo>,
        NSCam::v3::pipeline::PreProc::IMAGE_STREAM_NUM>
        imageStreamInfos;
      // image
      add_image_stream(iImageStreams,
        imageStreamInfos[NSCam::v3::pipeline::PreProc::IMAGE_STREAM_IN],
        physicalImage.pISPImage_PreProc_In);
      //
      add_image_stream(oImageStreams,
        imageStreamInfos[NSCam::v3::pipeline::PreProc::IMAGE_STREAM_HIGH_F0],
        physicalImage.pImage_PreProc_Main1);
      add_image_stream(oImageStreams,
        imageStreamInfos[NSCam::v3::pipeline::PreProc::IMAGE_STREAM_HIGH_F1],
        physicalImage.pImage_PreProc_Scaled1);
      add_image_stream(oImageStreams,
        imageStreamInfos[NSCam::v3::pipeline::PreProc::IMAGE_STREAM_HIGH_ME],
        physicalImage.pImage_PreProc_ME1);
      add_image_stream(oImageStreams,
        imageStreamInfos[NSCam::v3::pipeline::PreProc::IMAGE_STREAM_F0],
        physicalImage.pImage_PreProc_Main2);
      add_image_stream(oImageStreams,
        imageStreamInfos[NSCam::v3::pipeline::PreProc::IMAGE_STREAM_F1],
        physicalImage.pImage_PreProc_Scaled2);
      add_image_stream(oImageStreams,
        imageStreamInfos[NSCam::v3::pipeline::PreProc::IMAGE_STREAM_ME],
        physicalImage.pImage_PreProc_ME2);
      cfgParam.imageStreamInfoMap.emplace(sensorId, imageStreamInfos);
    }
    cfgParam.cfgAppMeta = OutInfo.sessionParams;
    cfgParam.cfgHalMeta = cfgHalMeta;
    // If featureSetting is nullptr, we default enable gyro calculation.
    cfgParam.bEnableGyroMV = pSetting ? pSetting->bEnableGyroMV : true;
    cfgParam.bNeedMultiGyroMV = pSetting ? pSetting->bNeedMultiGyroMV : false;
    if (pSetting) {
      cfgParam.aisegParamsMap = pSetting->aisegParamsMap;
    }
  }
  //
  auto pNode = makeINodeActor(NodeT::createInstance());
  pNode->setInitOrder(-1);
  pNode->setInitTimeout(30000000000);
  pNode->setInitParam(initParam);
  pNode->setConfigParam(&cfgParam);
  //
  auto builder = pPipelineContextBuilder->makeNodeBuilder();
  MY_LOGF_IF(builder == nullptr, "Bad NodeBuilder");
  builder->setNode(pNode);
  builder->setStream(eSTREAMTYPE_IMAGE_IN, std::move(iImageStreams));
  builder->setStream(eSTREAMTYPE_META_IN, std::move(iMetaStreams));
  builder->setStream(eSTREAMTYPE_IMAGE_OUT, std::move(oImageStreams));
  builder->setStream(eSTREAMTYPE_META_OUT, std::move(oMetaStreams));
  //
  if (!builder->build()) {
    MY_LOGE("build node %s failed", toHexString(nodeId).c_str());
    return -1;
  }
  return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
PipelineModelStream::PipelineModelStream(
    ModelCreationParams const& creationParams __unused)
    : mErrorPrinter(creationParams.errorPrinter),
      mLogLevel(0),
      mModelName(),
      mModel(creationParams.id),
      mCamId(creationParams.camId) {
  mSensorIds = creationParams.sensorIds;
  mModelName = "OfflinePipe";
  {
    mLogLevel = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.log.offpipeline", 0);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::dumpState(IPrinter& printer __unused,
                                 const std::vector<std::string>& options
                                     __unused) -> void {
  //  Instantiation data

  auto timeout = std::chrono::milliseconds(100);

  //  Open data & Configuration data
  if (mLock.try_lock_for(timeout)) {
    printer.printFormatLine("{.mUserName=%s, .mCallback=%p}",
                            mModelName.c_str(), mCallback.lock().get());
    mLock.unlock();
  } else {
    printer.printLine("timeout: try_lock_for()");
  }

  //  PipelineContext
  if (mLock.try_lock_for(timeout)) {
  } else {
    printer.printLine("timeout: try_lock_for()");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::open(
    std::string const& userName,
    std::weak_ptr<IISPPipelineModelCallback> const& callback) -> int {
  MY_LOGD("+");
  //
  {
    std::lock_guard<std::timed_mutex> _l(mLock);

    mModelName = userName;
    mCallback = callback;
  }
  //
  MY_LOGD("-");
  return Core_OK;
}

auto PipelineModelStream::configurePipe(
  InternalStreamConfig const& config,
  ConfigResult& result) -> int {
  MY_LOGD("+");
  auto params = std::make_shared<UserConfigurationParams>();

  if (config.pCameraInfoMap == nullptr) {
    MY_LOGE("pCameraInfoMap is nullptr");
    return -1;
  }

  if (config.SensorIdSet.size() == 0) {
    MY_LOGE("without sensor id, return error");
    return -1;
  }
  auto inputStr = config.vInputInfo;
  auto outputStr = config.vOutputInfo;

  // Write sensor map of input images
  for (auto& [sensorId, configuredStreamInfo] : config.vSensorMapInfo) {
    MY_LOGD("config stream for sensor %d", sensorId);
    params->vSensorInImageMap.emplace(sensorId, configuredStreamInfo.vInput);
  }

  params->sessionParams  = *(config.pConfigureParam);
  params->pCameraInfoMap = config.pCameraInfoMap;
  params->vOutImageStreams.insert(outputStr.begin(), outputStr.end());
  params->vMetaStreams.insert(
    config.vTuningMetaInfo.begin(), config.vTuningMetaInfo.end());
  params->operationMode = config.operationMode;
  tryGetMetadata<MINT64>(&(params->sessionParams),
    MTK_POSTPROCDEV_VSE_CONFIG_FEATURES, mCurrentMode);

  if (mCurrentMode != MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_RAW_SPLITTER &&
      mCurrentMode != MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_TK_STREAMING) {
    MY_LOGE("invalid VSE feature : 0x%llX", mCurrentMode);
    return -1;
  }

  MINT32 logicalId = -1;
  tryGetMetadata<MINT32>(&(params->sessionParams),
    MTK_POSTPROCDEV_VSE_LOGICAL_ID, logicalId);
  MY_LOGI("logicalId : %d", logicalId);

  // create static info
  auto pPolicyStaticInfo = std::make_shared<PolicyStaticInfo>();
  mCreationInfo.pPolicyStaticInfo = pPolicyStaticInfo;
  pPolicyStaticInfo->uniqueKey = (int32_t)((MINTPTR)this);
  pPolicyStaticInfo->openId =
    (logicalId != -1) ? logicalId : config.SensorIdSet[0];
  pPolicyStaticInfo->sensorId = config.SensorIdSet;
  pPolicyStaticInfo->cameraInfoMap = *(config.pCameraInfoMap);
  pPolicyStaticInfo->sessionType =
    mcam::core::device::policy::PipelineSessionType::BASIC;

  if (configure(params, result) != 0) {
    MY_LOGE("configure pipe failed");
    return -1;
  }

  MY_LOGD("success -");
  return 0;
}

static auto buildStreamInfo(char const* streamName,
  P1PortInfo portSetting,
  uint8_t bufNum) -> std::shared_ptr<IImageStreamInfo> {
  auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder();
  if (builder == nullptr) {
    CAM_ULOGME("make builder failed");
    return nullptr;
  }
  int allocFormat = portSetting.imageFmt;
  NSCam::BufPlanes allocBufPlanes = portSetting.planeInfo;
  if (portSetting.bufferSize != 0) {
    size_t bufSize = static_cast<size_t>(portSetting.bufferSize);
    allocFormat = NSCam::eImgFmt_BLOB;
    allocBufPlanes.count = 1;
    allocBufPlanes.planes[0] = IImageStreamInfo::BufPlane{bufSize, bufSize};
  }
  builder->setStreamName((streamName != nullptr) ? streamName : "UNKNOWN");
  builder->setStreamId(portSetting.streamId);
  builder->setStreamType(NSCam::v3::eSTREAMTYPE_IMAGE_OUT);
  builder->setMinInitBufNum(1);
  builder->setUsageForAllocator(kDefaultUsageForAllocator);
  builder->setAllocImgFormat(allocFormat);
  builder->setAllocBufPlanes(allocBufPlanes);
  builder->setImgFormat(portSetting.imageFmt);
  builder->setBufPlanes(portSetting.planeInfo);
  builder->setImgSize(portSetting.imageSize);
  builder->setBufCount((portSetting.batchNum > 1) ? portSetting.batchNum : 1);
  builder->setBufStep((portSetting.batchNum > 1)
                          ? (portSetting.bufferSize / portSetting.batchNum)
                          : 0);
  builder->setBufStartOffset(0);
  // 4 is post proc base, bufNum is feature addition
  builder->setMaxBufNum(4 + bufNum);
  MY_LOGD("stream : %s set buffer num : %d", streamName, 4 + bufNum);
  auto pStreamInfo = builder->build();

  return pStreamInfo;
}

static auto buildTRawStreamInfo(
  std::shared_ptr<SensorMap<P1HwSetting>> p1PortSetting,
  HalP1OutputBufferNum const& bufNum,
  int32_t SensorId,
  PipelineModelStream::ConfigureInfo& OutInfo) -> int32_t {
  OutInfo.pPhysicalImage->emplace(SensorId, PhysicalImage());
  auto& outInfo = (OutInfo.pPhysicalImage->at(SensorId));
  auto& setting = p1PortSetting->at(SensorId);
  if (setting.mainYuv.streamId != -1) {
    auto port = StreamIdUtils::getP1DMAPort(setting.mainYuv.streamId);
    MY_LOGD("port id : 0x%X", port);
    if (port == camsys::p1dma::YUV_R1) {
      auto pStreamInfo =
      outInfo.pImage_PreProc_Main1 =
        buildStreamInfo("PreProcMain1", setting.mainYuv, bufNum.mainYuv);
      Utils::PortsManager::getInstance().setConfigInfo(
        SensorId, outInfo.pImage_PreProc_Main1, Utils::ePostProcDev);
    } else if (port == camsys::p1dma::YUV_R3) {
      outInfo.pImage_PreProc_Main2 =
        buildStreamInfo("PreProcMain2", setting.mainYuv, bufNum.mainYuv);
      Utils::PortsManager::getInstance().setConfigInfo(
        SensorId, outInfo.pImage_PreProc_Main2, Utils::ePostProcDev);
    } else {
      MY_LOGW("main yuv is not R1 or R3");
    }
  }
  for (auto& sub : setting.subYuv) {
    switch (sub.first) {
      case camsys::p1dma::YUV_R1:
        outInfo.pImage_PreProc_Main1 =
          buildStreamInfo("PreProcMain1", sub.second,
            bufNum.subYuv.at(sub.first));
        Utils::PortsManager::getInstance().setConfigInfo(
          SensorId, outInfo.pImage_PreProc_Main1, Utils::ePostProcDev);
        break;
      case camsys::p1dma::YUV_R2:
        outInfo.pImage_PreProc_Scaled1 =
          buildStreamInfo("PreProcScaled1", sub.second,
            bufNum.subYuv.at(sub.first));
        Utils::PortsManager::getInstance().setConfigInfo(
          SensorId, outInfo.pImage_PreProc_Scaled1, Utils::ePostProcDev);
        break;
      case camsys::p1dma::YUV_R3:
        outInfo.pImage_PreProc_Main2 =
          buildStreamInfo("PreProcMain2", sub.second,
            bufNum.subYuv.at(sub.first));
        Utils::PortsManager::getInstance().setConfigInfo(
          SensorId, outInfo.pImage_PreProc_Main2, Utils::ePostProcDev);
        break;
      case camsys::p1dma::YUV_R4:
        outInfo.pImage_PreProc_Scaled2 =
          buildStreamInfo("PreProcScaled2", sub.second,
            bufNum.subYuv.at(sub.first));
        Utils::PortsManager::getInstance().setConfigInfo(
          SensorId, outInfo.pImage_PreProc_Scaled2, Utils::ePostProcDev);
        break;
      default:
        MY_LOGE("unkown port id : %d", sub.first);
        return -1;
    }
  }
  if (setting.meInfo.streamId != -1) {
    outInfo.pImage_PreProc_ME1 =
      buildStreamInfo("PreProcME1", setting.meInfo, bufNum.meInfo);
    Utils::PortsManager::getInstance().setConfigInfo(
          SensorId, outInfo.pImage_PreProc_ME1, Utils::ePostProcDev);
  }
  if (setting.me2Info.streamId != -1) {
    outInfo.pImage_PreProc_ME2 =
      buildStreamInfo("PreProcME2", setting.me2Info, bufNum.me2Info);
    Utils::PortsManager::getInstance().setConfigInfo(
          SensorId, outInfo.pImage_PreProc_ME2, Utils::ePostProcDev);
  }
  return 0;
}

/*
 * [0] : port
 * [1] : format
 * [2] : width
 * [3] : height
 * [4] : stride[0]
 * [5] : stride[1]
 * [6] : stride[2]
 * [7] : buf number
*/
static auto fillStreamInfo(
  IMetadata::IEntry& entry,
  P1PortInfo portSetting,
  uint8_t bufNum,
  bool swapMEFDPort) -> void {
  int32_t port = StreamIdUtils::getP1DMAPort(portSetting.streamId);
  MY_LOGD("port id : 0x%X", port);
  if (swapMEFDPort && port == camsys::p1dma::ME) {
    port = camsys::p1dma::FD;
  } else if (swapMEFDPort && port == camsys::p1dma::FD) {
    port = camsys::p1dma::ME;
  }
  entry.push_back(port, Type2Type<MINT32>());
  entry.push_back(portSetting.imageFmt, Type2Type<MINT32>());
  entry.push_back(portSetting.imageSize.w, Type2Type<MINT32>());
  entry.push_back(portSetting.imageSize.h, Type2Type<MINT32>());
  entry.push_back(portSetting.planeInfo.planes[0].rowStrideInBytes,
    Type2Type<MINT32>());
  entry.push_back(portSetting.planeInfo.planes[1].rowStrideInBytes,
    Type2Type<MINT32>());
  entry.push_back(portSetting.planeInfo.planes[2].rowStrideInBytes,
    Type2Type<MINT32>());
  entry.push_back(4 + bufNum, Type2Type<MINT32>());
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::configure(
    std::shared_ptr<UserConfigurationParams> const& params) -> int {
  ConfigResult result;
  return configure(params, result);
}

/******************************************************************************
 *
 ******************************************************************************/
static auto parseCustomStream(
    PipelineModelStream::ConfigureInfo& OutInfo,
    std::shared_ptr<PolicyParsedAppImageStreamInfo> AppImgStreamInfo) -> bool {
  auto addCustomStream = [&](auto const& pStreamInfo) {
    if (pStreamInfo == nullptr) {
      return;
    }
    MY_LOGD("find custom stream (0x%" PRIx64 ")", pStreamInfo->getStreamId());
    auto sensorId =
      StreamIdUtils::getP1SensorId(pStreamInfo->getStreamId());
    if (AppImgStreamInfo->vCustomP1Image_Output.count(sensorId) == 0) {
      std::vector<std::shared_ptr<IImageStreamInfo>> vec;
      vec.push_back(pStreamInfo);
      AppImgStreamInfo->vCustomP1Image_Output.emplace(sensorId, vec);
    } else {
      AppImgStreamInfo->
        vCustomP1Image_Output[sensorId].push_back(pStreamInfo);
    }
  };
  for (const auto& pair : *(OutInfo.pPhysicalImage)) {
    auto& physicalImage = pair.second;
    addCustomStream(physicalImage.pImage_PreProc_Main1);
    addCustomStream(physicalImage.pImage_PreProc_Scaled1);
    addCustomStream(physicalImage.pImage_PreProc_Main2);
    addCustomStream(physicalImage.pImage_PreProc_Scaled2);
    addCustomStream(physicalImage.pImage_PreProc_ME1);
    addCustomStream(physicalImage.pImage_PreProc_ME2);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::configure(
    std::shared_ptr<UserConfigurationParams> const& params,
    ConfigResult& result) -> int {
  int err = 0;
  MY_LOGD("+");
  {
    std::lock_guard<std::timed_mutex> _l(mLock);
    MINT32 isPreConfigure = 0;

    mConfigureInfo.videoImageSize = MSize(0, 0);
    std::shared_ptr<StreamingFeatureSetting> pFeatureSetting = nullptr;
    mConfigureInfo.pCameraInfoMap = params->pCameraInfoMap;
    mConfigureInfo.sessionParams = params->sessionParams;
    SensorMap<std::pair<std::pair<StreamId_T, MSize>/*f0*/,
                      std::pair<StreamId_T, MSize>/*f1*/>> backupMaxStreams;
    SensorMap<std::pair<std::pair<StreamId_T, MSize>/*f0*/,
                      std::pair<StreamId_T, MSize>/*f1*/>> backupMinStreams;

    auto getEntryRet = IMetadata::getEntry<MINT32>(&(params->sessionParams),
      MTK_POSTPROCDEV_VSE_PRECONFIGURE, isPreConfigure);
    parseOutputStreamInfo(params, mCurrentMode, mConfigureInfo);

    auto isTKStreamingMode =
      (mCurrentMode == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_TK_STREAMING);
    auto isRawSplitterMode =
      (mCurrentMode == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_RAW_SPLITTER);
    if (isTKStreamingMode || isRawSplitterMode) {
      ConfigurationOutputParams fout;
      ConfigurationInputParams fin;
      bool isUFHD = false;

      mFeatureSettingPolicy = IFeatureSettingPolicy::create(mCreationInfo);
      if (mFeatureSettingPolicy == nullptr) {
        MY_LOGE("IFeatureSettingPolicy::create");
        return -1;
      }

      if (mConfigureInfo.videoImageSize.size() != 0) {
        mConfigureInfo.isVideoMode = true;
      }

      if (mConfigureInfo.videoImageSize.w * mConfigureInfo.videoImageSize.h
          > 8000000) {
        MY_LOGD("is 4K video mode");
        isUFHD = true;
      }

      mPolicyConfig.pParsedAppConfiguration =
        std::make_shared<PolicyParsedAppConfiguration>();
      mPolicyConfig.pParsedAppImageStreamInfo =
        std::make_shared<PolicyParsedAppImageStreamInfo>();

      if (isRawSplitterMode) {
        parseCustomStream(mConfigureInfo,
          mPolicyConfig.pParsedAppImageStreamInfo);
      }

      mPolicyConfig.pParsedAppConfiguration->operationMode =
        params->operationMode;
      mPolicyConfig.pParsedAppConfiguration->sessionParams =
        params->sessionParams;
      mPolicyConfig.pParsedAppConfiguration->pParsedMultiCamInfo = nullptr;
      mPolicyConfig.pParsedAppConfiguration->pParsedSMVRBatchInfo = nullptr;
      mPolicyConfig.pParsedAppConfiguration->hasTuningEnable = false;

      mPolicyConfig.pParsedAppImageStreamInfo->vAppImage_Output_Proc
        = mConfigureInfo.vISPImage_YuvOut;
      mPolicyConfig.pParsedAppImageStreamInfo->
        pAppImage_Output_IspTuningData_Yuv = mConfigureInfo.pISPImage_TuningOut;
      mPolicyConfig.pParsedAppImageStreamInfo->hasVideoConsumer
        = mConfigureInfo.isVideoMode;
      mPolicyConfig.pParsedAppImageStreamInfo->videoImageSize
        = mConfigureInfo.videoImageSize;
      mPolicyConfig.pParsedAppImageStreamInfo->hasVideo4K
        = isUFHD;
      mPolicyConfig.pParsedAppImageStreamInfo->maxYuvSize
        = mConfigureInfo.maxImageSize;
      mPolicyConfig.pParsedAppImageStreamInfo->maxStreamSize
        = mConfigureInfo.maxImageSize;
      mPolicyConfig.pParsedAppImageStreamInfo->vInputImageSizes
        = mConfigureInfo.vInputImageSizes;
      mPolicyConfig.pParsedAppImageStreamInfo->previewStreamId
              = mConfigureInfo.previewId;
      fin.pPolicyUserConfiguration = &mPolicyConfig;
      mFeatureSettingPolicy->evaluateConfigurationStreamOnly(
        mCreationInfo, &fin, &fout);

      if (fout.pStreamingParams == nullptr) {
        MY_LOGE("create fout.pStreamingParams failed");
        return -1;
      }
      if (fout.pvP1PortSetting == nullptr) {
        MY_LOGE("create fout.pvP1PortSetting failed");
        return -1;
      }
      pFeatureSetting = fout.pStreamingParams;
      if (pFeatureSetting->p1ConfigParam.count(mSensorIds[0])) {
        mConfigureInfo.halMeta =
          pFeatureSetting->p1ConfigParam.at(mSensorIds[0]).halMeta;
      }
      if (isPreConfigure) {
        MY_LOGD("PreConfigure flow, fill stream meta and return");
        IMetadata::IEntry entry(MTK_POSTPROCDEV_VSE_STREAM_INFO);
        auto& setting = fout.pvP1PortSetting->at(
          mCreationInfo.pPolicyStaticInfo->sensorId[0]);
        auto& bufNum = pFeatureSetting->additionalHalP1OutputBufferNum;
        if (setting.mainYuv.streamId != -1) {
          fillStreamInfo(entry, setting.mainYuv, bufNum.mainYuv, false);
        }
        for (auto& sub : setting.subYuv) {
          fillStreamInfo(entry, sub.second,
            bufNum.subYuv.at(sub.first), false);
        }
        if (setting.meInfo.streamId != -1 &&
            setting.me2Info.streamId != -1) {
          fillStreamInfo(entry, setting.meInfo,
            bufNum.meInfo, true);
          fillStreamInfo(entry, setting.me2Info,
            bufNum.me2Info, true);
          gIsSwapME = true;
        } else if (setting.meInfo.streamId != -1) {
          fillStreamInfo(entry, setting.meInfo,
            bufNum.meInfo, false);
        } else if (setting.me2Info.streamId != -1) {
          fillStreamInfo(entry, setting.me2Info,
            bufNum.me2Info, true);
          gIsSwapME = true;
        }
        result.resultMeta.update(entry.tag(), entry);
        return 0;
      }
      for (const auto& pair : *(mConfigureInfo.pPhysicalImage)) {
        auto& sensorId = pair.first;
        auto& physicalImage = pair.second;
        if ((physicalImage.pImage_PreProc_Main1 != nullptr ||
            physicalImage.pImage_PreProc_Main2 != nullptr) &&
            mCurrentMode ==
              MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_TK_STREAMING) {
          MY_LOGD("already preconfigured, custom zone setting main1/2");
          mConfigureInfo.postConfigure = true;
          MY_LOGD("Modify maxStreamInfo +");
          auto modifyStreamID = [&](StreamId_T &id) {
            MY_LOGD("first Stream ID: 0x%" PRIx64, id);
            switch (StreamIdUtils::getP1DMAPort(id)) {
              case MTK_HALCORE_STREAM_SOURCE_YUV_R1:
                if (physicalImage.pImage_PreProc_Main1 != nullptr) {
                  id = physicalImage.pImage_PreProc_Main1->getStreamId();
                }
                break;
              case MTK_HALCORE_STREAM_SOURCE_YUV_R2:
                if (physicalImage.pImage_PreProc_Scaled1 != nullptr) {
                  id = physicalImage.pImage_PreProc_Scaled1->getStreamId();
                }
                break;
              case MTK_HALCORE_STREAM_SOURCE_YUV_R3:
                if (physicalImage.pImage_PreProc_Main2 != nullptr) {
                  id = physicalImage.pImage_PreProc_Main2->getStreamId();
                }
                break;
              case MTK_HALCORE_STREAM_SOURCE_YUV_R4:
                if (physicalImage.pImage_PreProc_Scaled2 != nullptr) {
                  id = physicalImage.pImage_PreProc_Scaled2->getStreamId();
                }
                  break;
            }
            MY_LOGD("modified first Stream ID: 0x%" PRIx64, id);
          };
          backupMaxStreams = pFeatureSetting->maxStream;
          backupMinStreams = pFeatureSetting->minStream;
          auto maxIter = pFeatureSetting->maxStream.find(sensorId);
          if (maxIter != pFeatureSetting->maxStream.end()) {
            MY_LOGD("sensor Id: %d set maxStream", maxIter->first);
            modifyStreamID(maxIter->second.first.first);
            modifyStreamID(maxIter->second.second.first);
          }
          auto minIter = pFeatureSetting->minStream.find(sensorId);
          if (minIter != pFeatureSetting->minStream.end()) {
            MY_LOGD("sensor Id: %d set minStream", minIter->first);
            modifyStreamID(minIter->second.first.first);
            modifyStreamID(minIter->second.second.first);
          }
          MY_LOGD("Modify maxStreamInfo -");
        } else if (isTKStreamingMode && buildTRawStreamInfo(
          fout.pvP1PortSetting,
          pFeatureSetting->additionalHalP1OutputBufferNum,
          sensorId,
          mConfigureInfo) != 0) {
          MY_LOGE("Sensor %d build preproc output info failed", sensorId);
          return -1;
        }
        if (auto r1Info = physicalImage.pImage_PreProc_Main1) {
          CoreDev::ResultStream r1ResultStream;
          MY_LOGD("return r1 stream (%#" PRIx64 "), format %d ",
          r1Info->getStreamId(), r1Info->getImgFormat());
          r1ResultStream.id = r1Info->getStreamId();
          r1ResultStream.overrideFormat =
            static_cast<NSCam::EImageFormat>(r1Info->getImgFormat());
          r1ResultStream.overrideSize = r1Info->getImgSize();
          r1ResultStream.overrideBufPlanes = r1Info->getBufPlanes();
          result.resultStreams.push_back(r1ResultStream);
        }
        if (auto r2Info = physicalImage.pImage_PreProc_Scaled1) {
          CoreDev::ResultStream r2ResultStream;
          MY_LOGD("return r2 stream (%#" PRIx64 "), format %d",
          r2Info->getStreamId(), r2Info->getImgFormat());
          r2ResultStream.id = r2Info->getStreamId();
          r2ResultStream.overrideFormat =
            static_cast<NSCam::EImageFormat>(r2Info->getImgFormat());
          r2ResultStream.overrideSize = r2Info->getImgSize();
          r2ResultStream.overrideBufPlanes = r2Info->getBufPlanes();
          result.resultStreams.push_back(r2ResultStream);
        }
        if (auto meInfo = physicalImage.pImage_PreProc_ME1) {
          CoreDev::ResultStream meResultStream;
          MY_LOGD("return me stream (%#" PRIx64 "), format %d",
          meInfo->getStreamId(), meInfo->getImgFormat());
          meResultStream.id = meInfo->getStreamId();
          meResultStream.overrideFormat =
            static_cast<NSCam::EImageFormat>(meInfo->getImgFormat());
          meResultStream.overrideSize = meInfo->getImgSize();
          meResultStream.overrideBufPlanes = meInfo->getBufPlanes();
          result.resultStreams.push_back(meResultStream);
        }
      }
    }
    gIsSwapME = false;  // reset swap me flag
    mCurrentPipelineContext = nullptr;
    auto pPipelineContextBuilder = IPipelineContextBuilder::make();
    MY_LOGF_IF(pPipelineContextBuilder == nullptr,
               "Bad IPipelineContextBuilder");

    auto pPipelineContext =
        pPipelineContextBuilder->makePipelineContext(mModelName);
    if (!pPipelineContextBuilder->setPipelineContext(pPipelineContext)) {
      MY_LOGE("IPipelineContextBuilder::setPipelineContext");
      return -1;
    }

    pPipelineContext->beginConfigure();
    RETURN_IF_ERROR(parseConfigureParams(params),
                    "parse configure params failed");
    RETURN_IF_ERROR(
        buildStreams(params, pPipelineContextBuilder, pPipelineContext),
        "create offpipe streams failed");
    RETURN_IF_ERROR(buildNodes(pPipelineContextBuilder,
                      pPipelineContext, pFeatureSetting),
                    "build ISP nodes failed");
    RETURN_IF_ERROR(buildPipeline(pPipelineContextBuilder, pPipelineContext),
                    "build ISP pipeline failed");
    RETURN_IF_ERROR(
      buildContextLocked_Streams(
        pPipelineContextBuilder, pPipelineContext, mConfigureInfo),
      "build ISP streams failed");
    RETURN_IF_ERROR(pPipelineContext->setPipelineCallback(shared_from_this()),
                    "setPipelineCallback failed");
    RETURN_IF_ERROR(pPipelineContext->endConfigure(1, 0),
                    "endConfigure failed");
    mCurrentPipelineContext = pPipelineContext;
    if (mConfigureInfo.postConfigure) {
      if (pFeatureSetting != nullptr) {
        pFeatureSetting->maxStream = backupMaxStreams;
        pFeatureSetting->minStream = backupMinStreams;
      } else {
        MY_LOGE("null pFeatureSetting");
      }
    }
  }
  MY_LOGD("- err:%d", err);
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::close() -> void {
  MY_LOGD1("+");
  {
    std::lock_guard<std::timed_mutex> _l(mLock);

    NSCam::Utils::CamProfile profile(__FUNCTION__, mModelName.c_str());

    MY_LOGD1("destroying pipeline context");
    mCurrentPipelineContext = nullptr;

    if (mRegisterBufs.size() != 0) {
      MY_LOGW("request buffer is not all done!");
    }
    mRegisterBufs.clear();

    mModelName.clear();

    Utils::PortsManager::getInstance().clearConfigInfo(
            Utils::ePostProcDev);
  }
  MY_LOGD1("-");
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::beginFlush() -> int {
  int err = Core_OK;
  std::shared_ptr<IPipelineContext> pContext;
  MY_LOGD1("+");
  {
    std::lock_guard<std::timed_mutex> _l(mLock);
    pContext = mCurrentPipelineContext;
  }
  {
    if (unlikely(pContext == nullptr)) {
      MY_LOGE("null Context");
      err = -1;
    } else {
      RETURN_IF_ERROR(pContext->beginFlush(), "PipelineContext::beginFlush()");
    }
    pContext = nullptr;
  }

  MY_LOGD1("-");
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::endFlush() -> void {
  int err = Core_OK;
  std::shared_ptr<IPipelineContext> pContext;
  MY_LOGD1("+");
  {
    std::lock_guard<std::timed_mutex> _l(mLock);
    pContext = mCurrentPipelineContext;
  }
  {
    if (unlikely(pContext == nullptr)) {
      MY_LOGE("null Context");
      err = -1;
    } else {
      pContext->endFlush();
    }
    pContext = nullptr;
  }

  MY_LOGD1("-");
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::queryFeature(
    IMetadata const* pInMeta,
    std::vector<std::shared_ptr<IMetadata>>& outSetting) -> void {
  MY_LOGD1("+");

  MY_LOGD1("-");
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::onPipelineFrameDestroy(PipelineFrameDestroy&& arg)
    -> void {
  if (arg.groupFrameType != GroupFrameType::MAIN) {
    return;
  }

  std::shared_ptr<IISPPipelineModelCallback> pCallback;
  pCallback = mCallback.lock();
  if (unlikely(!pCallback.get())) {
    MY_LOGE("Have not set callback to ISP device");
    return;
  }
  {
    std::lock_guard<std::timed_mutex> _l(mBufLock);
    mRegisterBufs.erase(arg.requestNo);
  }

  {
    CAM_TRACE_CALL();
    UserOnFrameUpdated params;
    params.requestNo = arg.requestNo;
    params.bFrameEnd = true;
    pCallback->onFrameUpdated(params);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::onResult(Result&& result) -> void {
  if (result.groupFrameType != GroupFrameType::MAIN) {
    return;
  }

  std::shared_ptr<IISPPipelineModelCallback> pCallback;
  pCallback = mCallback.lock();
  if (unlikely(!pCallback.get())) {
    MY_LOGE("Have not set callback to ISP device");
    return;
  }

  {
    CAM_TRACE_CALL();
    UserOnFrameUpdated params;
    params.requestNo = result.requestNo;
    params.userId = result.userId;
    params.timestampStartOfFrame = 0;
    for (size_t i = 0; i < result.vAppOutMeta.size(); ++i) {
      params.vOutMeta.push_back(result.vAppOutMeta[i]);
    }
    for (size_t i = 0; i < result.vHalOutMeta.size(); ++i) {
      params.vOutMetahal.push_back(result.vHalOutMeta[i]);
    }
    params.blastMeta = result.hasLastAppOutMeta;

    pCallback->onFrameUpdated(params);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::onImageBufferReleased(ImageBufferReleased&& arg)
  -> void {
  auto frame = arg.frame;
  MY_LOGF_IF(!frame, "Bad IPipelineFrame");
  CAM_TRACE_CALL();
  auto requestNo = frame->getRequestNo();

  MY_LOGD("onImageBufferReleased req :  %d +", requestNo);
  auto pCallback = mCallback.lock();
  if (!pCallback) {
    MY_LOGE("Fail to lock IRequestCallback");
    return;
  }
  UserOnFrameUpdated params;
  {
    std::lock_guard<std::timed_mutex> _l(mBufLock);
    if (mRegisterBufs.count(requestNo) == 0) {
      MY_LOGE("request(%d) is not existed", requestNo);
      return;
    }
    auto& bufMap = mRegisterBufs.at(requestNo);
    for (auto const& b : arg.buffers) {
      auto bid = b->getStreamInfo()->getStreamId();
      params.vBufs.push_back(bufMap[bid]);
      MY_LOGD("stream(0x%llX) done", bid);
      bufMap.erase(bid);
      if (b->getStatus() & STREAM_BUFFER_STATUS::ERROR) {
        params.bufStatus = -1;
      }
    }
    params.requestNo = requestNo;
  }
  pCallback->onFrameUpdated(params);
}

// internal APIs
/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::parseConfigureParams(
    std::shared_ptr<UserConfigurationParams> const& params __unused) -> int {
  return Core_OK;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::buildStreams(
    std::shared_ptr<UserConfigurationParams> const& params,
    std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
    std::shared_ptr<IPipelineContext> pContext) -> int {
  int err = Core_OK;
  MY_LOGD("+");

  // create and set FBM
  {
    std::shared_ptr<pipeline::IFrameBufferManager>
        pFrameBufferManager;
    createFrameBufferManager(&pFrameBufferManager, mModelName.c_str());
    if (!pFrameBufferManager) return -1;
    pPipelineContextBuilder->setFrameBufferManager(pFrameBufferManager);
  }

// build meta
#define SET_METASTREAM(_id_, _s_)                  \
  do {                                             \
    auto stream = params->vMetaStreams.find(_id_); \
    if (stream != params->vMetaStreams.end()) {    \
      _s_ = stream->second;                        \
    }                                              \
  } while (0)
  for (const auto& pair : *(mConfigureInfo.pPhysicalImage)) {
    auto& sensorId = pair.first;
    if (mConfigureInfo.pPhysicalMeta == nullptr) {
      mConfigureInfo.pPhysicalMeta =
        std::make_shared<SensorMap<PhysicalMeta>>();
    }
    mConfigureInfo.pPhysicalMeta->emplace(sensorId, PhysicalMeta());
    auto& metaInfo = (mConfigureInfo.pPhysicalMeta->at(sensorId));
    SET_METASTREAM(eSTREAMID_META_APP_CONTROL, metaInfo.pAppMeta_In);
    SET_METASTREAM(StreamIdUtils::getP1HalDynamic(sensorId),
      metaInfo.pHalMeta_In);

    if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
      builder->setStreamName(std::string("OFFP:App:Meta:PreProcOut") +
        std::string("_") + std::to_string(sensorId));
      builder->setStreamId(StreamIdUtils::getPreProcAppDynamic(sensorId));
      builder->setStreamType(eSTREAMTYPE_META_OUT);
      metaInfo.pAppMeta_PreProcOut = builder->build();
    }
    if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
      builder->setStreamName(std::string("OFFP:Hal:Meta:PreProcOut") +
        std::string("_") + std::to_string(sensorId));
      builder->setStreamId(StreamIdUtils::getPreProcHalDynamic(sensorId));
      builder->setStreamType(eSTREAMTYPE_META_OUT);
      metaInfo.pHalMeta_PreProcOut = builder->build();
    }
    /*
    if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
      builder->setStreamName(std::string("OFFP:Early:Hal:Meta:PreProcOut") +
        std::string("_") + to_string(sensorId));
      builder->setStreamId(getPreProcEarlyHalDynamic(sensorId));
      builder->setStreamType(eSTREAMTYPE_META_OUT);
      metaInfo.pEarlyHalMeta_PreProcOut = builder->build();
    }
    */
  }
  if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
    builder->setStreamName("OFFP:App:Meta:P2SOut");
    builder->setStreamId(eSTREAMID_META_APP_DYNAMIC_02);
    builder->setStreamType(eSTREAMTYPE_META_INOUT);
    mConfigureInfo.pAppMeta_P2SOut = builder->build();
  }
  if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
    builder->setStreamName("OFFP:Hal:Meta:P2SOut");
    builder->setStreamId(eSTREAMID_META_PIPE_DYNAMIC_02);
    builder->setStreamType(eSTREAMTYPE_META_INOUT);
    mConfigureInfo.pHalMeta_P2SOut = builder->build();
  }
  if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
    builder->setStreamName("OFFP:App:Meta:TuningPackOut");
    builder->setStreamId(eSTREAMID_IMAGE_ISP_DEVICE_OUTPUT_TUNING);
    builder->setStreamType(eSTREAMTYPE_META_OUT);
    mConfigureInfo.pAppMeta_P2PackOut = builder->build();
  }

  MY_LOGD("- err:%d", err);
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::buildNodes(
    std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
    std::shared_ptr<IPipelineContext> pContext,
    std::shared_ptr<StreamingFeatureSetting> pSetting) -> int {
  int err = Core_OK;
  MY_LOGD("+");
  if (pSetting != nullptr) {
    RETURN_IF_ERROR(
        buildContextLocked_P2SNode(pPipelineContextBuilder, pContext,
                         pSetting, mConfigureInfo, mSensorIds),
        "build p2s failed");
  }
  RETURN_IF_ERROR(
      buildContextLocked_PreProcNode(pPipelineContextBuilder, pContext,
                                  pSetting, mConfigureInfo, mSensorIds),
      "build PreProc failed");
  RETURN_IF_ERROR(buildContextLocked_P2IspTuningDataPackNode(
                      pPipelineContextBuilder, pContext, mConfigureInfo,
                      mSensorIds),
                  "build ISPPack failed");

  MY_LOGD("- err:%d", err);
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::buildPipeline(
    std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
    std::shared_ptr<IPipelineContext> pContext) -> int {
  int err = Core_OK;
  MY_LOGD("+");

  /**
   * The root nodes of a pipeline.
   */
  NodeSet roots;
  /**
   * The edges to connect pipeline nodes.
   */
  NodeEdgeSet edges;

  MY_LOGD("needP2S[%d], needISPPack[%d]", mConfigureInfo.needP2S,
          mConfigureInfo.needISPPack);

  roots.emplace(eNODEID_PreProcNode);
  if (mConfigureInfo.needP2S) {
    MY_LOGD("set edge : PreProc -> P2S");
    edges.push_back({eNODEID_PreProcNode, eNODEID_P2StreamNode});
    if (mConfigureInfo.needISPPack) {
      MY_LOGD("set edge : P2S -> ISPTuningDataPack");
      edges.push_back({eNODEID_P2StreamNode,
                       eNODEID_P2YuvIspTuningDataPackNode});
    }
  }

  auto builder = pPipelineContextBuilder->makeTopologyBuilder();
  builder->setRoots(roots);
  builder->setEdges(edges);
  if (!builder->build()) {
    MY_LOGE("build topology failed");
    err = -1;
  }

  MY_LOGD("- err:%d", err);
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::processReqPipe(
      int32_t reqNo,
      std::vector<std::shared_ptr<RequestData>> reqs) -> int {
  MY_LOGD("+");
  std::vector<std::shared_ptr<UserRequestParams>> params;
  #define ADD_METASTREAMBUF(_stream_, _meta_, _req_)                 \
  {                                                                  \
    std::shared_ptr<ISPMetaStreamBuffer> pMetaStreamBuffer =         \
        ISPMetaStreamBuffer::Allocator(_stream_)(*(_meta_));         \
    _req_->vIMetaBuffers.insert(                                     \
        {pMetaStreamBuffer->getStreamInfo()->getStreamId(),          \
         pMetaStreamBuffer});                                        \
  }
  #define ADD_IMGISTREAMBUF(_stream_, _bufs_, _req_, _map_)          \
  if (_stream_ != nullptr) {                                         \
    if (_bufs_.count(_stream_->getStreamId())) {                     \
      std::shared_ptr<ISPImageStreamBuffer> pImgStreamBuffer =       \
        ISPImageStreamBuffer::Allocator(_stream_)(                   \
          _bufs_[_stream_->getStreamId()]);                          \
      _req_->vIImageBuffers.insert(                                  \
        {pImgStreamBuffer->getStreamInfo()->getStreamId(),           \
         pImgStreamBuffer});                                         \
      _map_.emplace(                                                 \
        _stream_->getStreamId(),                                     \
        _bufs_[_stream_->getStreamId()]);                            \
    }                                                                \
  }
  #define ADD_IMGOSTREAMBUF(_stream_, _buf_, _req_)                  \
  {                                                                  \
    std::shared_ptr<ISPImageStreamBuffer> pImgStreamBuffer =         \
        ISPImageStreamBuffer::Allocator(_stream_)(_buf_);            \
    _req_->vOImageBuffers.insert(                                    \
        {pImgStreamBuffer->getStreamInfo()->getStreamId(),           \
         pImgStreamBuffer});                                         \
  }
  #define ADD_IMGOSTREAMBUF2(_stream_, _bufs_, _req_)                \
  if (_stream_ != nullptr) {                                         \
    if (_bufs_.count(_stream_->getStreamId())) {                     \
      std::shared_ptr<ISPImageStreamBuffer> pImgStreamBuffer =       \
        ISPImageStreamBuffer::Allocator(_stream_)(                   \
          _bufs_[_stream_->getStreamId()]);                          \
      _req_->vOImageBuffers.insert(                                  \
        {pImgStreamBuffer->getStreamInfo()->getStreamId(),           \
         pImgStreamBuffer});                                         \
    }                                                                \
  }
  {
    std::lock_guard<std::timed_mutex> _l(mBufLock);
    for (auto& req : reqs) {
      auto temp = std::make_shared<UserRequestParams>();
      std::unordered_map<StreamId_T, std::shared_ptr<IImageBufferHeap>> bufMap;
      bufMap = req->mOutBufs;
      auto masterSensorId = mCamId;
      int err = (req->mvPrivateMeta.begin()->second).get()->burstRead(
          [&](const IMetadata::BurstEntry& entry) {
            int32_t err = 0;
            err |= entry.readEntry<MINT32>(
              MTK_DUALZOOM_REAL_MASTER, masterSensorId);
            return err;
          });
      temp->masterSensorId = masterSensorId;
      // get sensor of privatemeta map coresponding stream from config
      auto iter = mConfigureInfo.pPhysicalMeta->find(masterSensorId);
      if (iter != mConfigureInfo.pPhysicalMeta->end()) {
        const auto& physicalMeta = iter->second;
        ADD_METASTREAMBUF(physicalMeta.pAppMeta_In, req->mpAppControl, temp);
        ADD_METASTREAMBUF(physicalMeta.pHalMeta_In,
          req->mvPrivateMeta[masterSensorId], temp);
      }
      for (auto& pair : req->mvPrivateMeta) {
        auto& sensorId = pair.first;
        auto& halresult = pair.second;
        if (sensorId != masterSensorId) {
          auto iter = mConfigureInfo.pPhysicalMeta->find(sensorId);
          if (iter != mConfigureInfo.pPhysicalMeta->end()) {
            const auto& physicalMeta = iter->second;
            ADD_METASTREAMBUF(physicalMeta.pHalMeta_PreProcOut,
              halresult, temp);
          }
        }
      }
      if (mConfigureInfo.postConfigure) {
        for (auto& pair : req->mvAppCameraResult) {
          auto& sensorId = pair.first;
          auto& appresult = pair.second;
          auto iter = mConfigureInfo.pPhysicalMeta->find(sensorId);
          if (iter != mConfigureInfo.pPhysicalMeta->end()) {
            const auto& physicalMeta = iter->second;
            ADD_METASTREAMBUF(physicalMeta.pAppMeta_PreProcOut,
              appresult, temp);
          }
        }
      }

      for (const auto& pair : *(mConfigureInfo.pPhysicalImage)) {
        auto& physicalImage = pair.second;
        ADD_IMGISTREAMBUF(physicalImage.pISPImage_PreProc_In,
          req->mInBufs, temp, bufMap);
        if (mCurrentMode ==
          MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_TK_STREAMING) {
          // for tk streaming
          MY_LOGD("tk streaming request");
          ADD_IMGISTREAMBUF(physicalImage.pImage_PreProc_Main1,
            req->mInBufs, temp, bufMap);
          ADD_IMGISTREAMBUF(physicalImage.pImage_PreProc_Scaled1,
            req->mInBufs, temp, bufMap);
          ADD_IMGISTREAMBUF(physicalImage.pImage_PreProc_ME1,
            req->mInBufs, temp, bufMap);
          ADD_IMGISTREAMBUF(physicalImage.pImage_PreProc_Main2,
            req->mInBufs, temp, bufMap);
          ADD_IMGISTREAMBUF(physicalImage.pImage_PreProc_Scaled2,
            req->mInBufs, temp, bufMap);
          ADD_IMGISTREAMBUF(physicalImage.pImage_PreProc_ME2,
            req->mInBufs, temp, bufMap);
        }
      }
      if (mCurrentMode ==
          MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_TK_STREAMING) {
        std::vector<int64_t> outputs_rot;
        std::vector<int64_t> outputs_flip;
        int err = req->mpAppControl.get()->burstRead(
          [&](const IMetadata::BurstEntry& entry) {
            int32_t err = 0;
            err |= entry.readEntries<int64_t>(
              MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_ORIENTATION, outputs_rot);
            err |= entry.readEntries<int64_t>(
              MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_FLIP, outputs_flip);
            return err;
          });
        if (err) {
          MY_LOGW("MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_ORIENTATION or "
                  "MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_FLIP empty.");
        }

        auto getStreamRotAndFlip = [&](const StreamId_T& streamId, int& rotate,
          int& flip) -> void {
          for (size_t i = 0; i < outputs_rot.size(); i+=2) {
            if (outputs_rot[i] == streamId) {
              rotate = outputs_rot[i+1];
              flip = 0;
              MY_LOGD_IF(1, "Get Rotate [(%#" PRIx64 ")%ld]", outputs_rot[i],
              outputs_rot[i+1]);
              break;
            }
          }
          for (size_t i = 0; i < outputs_flip.size(); i+=2) {
            if (outputs_flip[i] == streamId){
              flip = outputs_flip[i+1];
              if (rotate == -1) {
                rotate = 0;
              }
              MY_LOGD_IF(1, "Get flip [(%#" PRIx64 ")%ld]", outputs_flip[i],
              outputs_flip[i+1]);
              break;
            }
          }
        };

        auto setRotateFlip = [&](std::shared_ptr<IImageStreamInfo>& pStreamInfo)
          -> void {
          auto flip = -1;
          auto rotate = -1;
          auto streamId = pStreamInfo->getStreamId();
          getStreamRotAndFlip(streamId, rotate, flip);

          if (flip == -1 && rotate == -1) {
            return;
          }

          if (flip == 0 /* flip: none */) {
            if (rotate == 0) {
              pStreamInfo->setTransform(0);
            } else if (rotate == 90) {
              pStreamInfo->setTransform(eTransform_ROT_90);  // 4
            } else if (rotate == 180) {
              pStreamInfo->setTransform(eTransform_ROT_180);  // 3
            } else if (rotate == 270) {
              pStreamInfo->setTransform(eTransform_ROT_270);  // 7
            }
          } else if (flip == 1 /* flip: vertical */) {
            if (rotate == 0) {
              pStreamInfo->setTransform(eTransform_FLIP_V);  // 2
            } else if (rotate == 90) {
              pStreamInfo->setTransform(eTransform_FLIP_V |
                eTransform_ROT_90);  // 6
            } else if (rotate == 180) {
              MY_LOGD("original setting: (flip, rotate) = (v, 180), "
                        "mapping to (h, 0) to fit driver enum");
              pStreamInfo->setTransform(eTransform_FLIP_H);
            } else if (rotate == 270) {
              MY_LOGD("original setting: (flip, rotate) = (v, 270), "
                        "mapping to (h, 90) to fit driver enum");
              pStreamInfo->setTransform(eTransform_FLIP_H | eTransform_ROT_90);
            }
          } else if (flip == 2 /* flip: horizontal */) {
            if (rotate == 0) {
              pStreamInfo->setTransform(eTransform_FLIP_H);  // 1
            } else if (rotate == 90) {
              pStreamInfo->setTransform(eTransform_FLIP_H |
                eTransform_ROT_90);  // 5
            } else if (rotate == 180) {
              MY_LOGD("original setting: (flip, rotate) = (h, 180), "
                        "mapping to (v, 0) to fit driver enum");
              pStreamInfo->setTransform(eTransform_FLIP_V);
            } else if (rotate == 270) {
              MY_LOGD("original setting: (flip, rotate) = (h, 270), "
                        "mapping to (v, 90) to fit driver enum");
              pStreamInfo->setTransform(eTransform_FLIP_V | eTransform_ROT_90);
            }
          }
        };

        for (auto& outBuf : req->mOutBufs) {
          std::shared_ptr<IImageStreamInfo> pStreamInfo = nullptr;
          if (mConfigureInfo.vISPImage_YuvOut.count(outBuf.first)) {
            pStreamInfo = mConfigureInfo.vISPImage_YuvOut[outBuf.first];
          } else if (mConfigureInfo.pISPImage_TuningOut != nullptr &&
            mConfigureInfo.pISPImage_TuningOut->getStreamId() == outBuf.first) {
            pStreamInfo = mConfigureInfo.pISPImage_TuningOut;
          } else if (mConfigureInfo.pISPImage_RawOut != nullptr &&
            mConfigureInfo.pISPImage_RawOut->getStreamId() == outBuf.first) {
            pStreamInfo = mConfigureInfo.pISPImage_RawOut;
          } else {
            MY_LOGE("reqeust(%d) has unconfigured out buffer", reqNo);
            return -1;
          }
          setRotateFlip(pStreamInfo);
          ADD_IMGOSTREAMBUF(
            pStreamInfo,
            outBuf.second,
            temp);
        }
      } else {
        // for raw splitter
        MY_LOGD("raw splitter request");
        for (const auto& pair : *(mConfigureInfo.pPhysicalImage)) {
          auto& physicalImage = pair.second;
          ADD_IMGOSTREAMBUF2(physicalImage.pImage_PreProc_Main1,
            req->mOutBufs, temp);
          ADD_IMGOSTREAMBUF2(physicalImage.pImage_PreProc_Scaled1,
            req->mOutBufs, temp);
          ADD_IMGOSTREAMBUF2(physicalImage.pImage_PreProc_ME1,
            req->mOutBufs, temp);
          ADD_IMGOSTREAMBUF2(physicalImage.pImage_PreProc_Main2,
            req->mOutBufs, temp);
          ADD_IMGOSTREAMBUF2(physicalImage.pImage_PreProc_Scaled2,
            req->mOutBufs, temp);
          ADD_IMGOSTREAMBUF2(physicalImage.pImage_PreProc_ME2,
            req->mOutBufs, temp);
        }
      }
      temp->requestNo = reqNo;
      params.push_back(temp);
      if (mRegisterBufs.count(reqNo) == 0) {
        mRegisterBufs.emplace(reqNo, bufMap);
      } else {
        MY_LOGE("reqeust(%d) is existed, has error!!", reqNo);
      }
    }
  }
  uint32_t num = 0;
  if (submitRequest(params, num) != 0) {
    MY_LOGE("process req(%d) error", reqNo);
    return -1;
  }


  MY_LOGD("success -");
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::submitRequest(
    std::vector<std::shared_ptr<UserRequestParams>> const& requests,
    uint32_t& numRequestProcessed __unused) -> int {
  int err = Core_OK;
  std::shared_ptr<IPipelineContext> pContext;

  MY_LOGD2("+");
  {
    std::lock_guard<std::timed_mutex> _l(mLock);
    pContext = mCurrentPipelineContext;
  }
  {
    if (unlikely(pContext == nullptr)) {
      MY_LOGE("null Context");
      err = -1;
    } else {
      std::shared_ptr<IPipelineFrame> pPipelineFrame;
      int32_t count = requests.size();
      int32_t index = 0;
      for (auto const& req : requests) {
        RETURN_IF_ERROR(
            buildPipelineFrame(req, pContext, pPipelineFrame, count, index),
            "handle request failed");
        RETURN_IF_ERROR(pContext->queue(pPipelineFrame),
                        "queue request failed");
        index++;
      }
    }
    pContext = nullptr;
  }
  MY_LOGD2("- err:%d", err);
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::parseImageBuffers(
  std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamBuffer>>&
    vIImageBuffers,
  std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamBuffer>>&
    vOImageBuffers,
  std::shared_ptr<IImageStreamBuffer>& pRawInputBuffer,
  IOMap& PreProcImageMap,
  IOMap& P2SImageMap,
  IOMap& ISPPackImageMap,
  std::shared_ptr<IFrameBuilder>& FrameBuilder,
  bool& hasME1Buffer,
  bool& hasME2Buffer,
  bool& needISPPack,
  bool& needP2S,
  PolicyParsedAppImageStreamInfo& parsedInfo) -> void {
#define IS_STREAM(_id_, _pinfo_) \
          (_pinfo_ != nullptr && _id_ == _pinfo_->getStreamId())
  // master & slave sensor stream buffer set
  for (const auto& buffer : vIImageBuffers) {
    auto addP2SImageInAndSetBuffer = [&]() {
      P2SImageMap.in.emplace(buffer.first);
      FrameBuilder->setAppImageStreamBuffer(buffer.first,
        buffer.second);
    };
    auto findMatch = false;
    for (const auto& pair : *(mConfigureInfo.pPhysicalImage)) {
      auto& physicalImage = pair.second;
      if (IS_STREAM(buffer.first, physicalImage.pISPImage_PreProc_In)) {
        PreProcImageMap.in.emplace(buffer.first);
        FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
        pRawInputBuffer = buffer.second;
        MY_LOGD("has input raw");
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first,
        physicalImage.pImage_PreProc_Main1)) {
        PreProcImageMap.out.emplace(buffer.first);
        addP2SImageInAndSetBuffer();
        MY_LOGD("has input main1");
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first,
        physicalImage.pImage_PreProc_Scaled1)) {
        PreProcImageMap.out.emplace(buffer.first);
        addP2SImageInAndSetBuffer();
        MY_LOGD("has input scaled1");
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first,
        physicalImage.pImage_PreProc_ME1)) {
        PreProcImageMap.out.emplace(buffer.first);
        addP2SImageInAndSetBuffer();
        MY_LOGD("has input me1");
        hasME1Buffer = true;
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first, physicalImage.pImage_PreProc_Main2)) {
        PreProcImageMap.out.emplace(buffer.first);
        addP2SImageInAndSetBuffer();
        MY_LOGD("has input main2");
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first,
        physicalImage.pImage_PreProc_Scaled2)) {
        PreProcImageMap.out.emplace(buffer.first);
        addP2SImageInAndSetBuffer();
        MY_LOGD("has input scaled2");
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first, physicalImage.pImage_PreProc_ME2)) {
        PreProcImageMap.out.emplace(buffer.first);
        addP2SImageInAndSetBuffer();
        hasME2Buffer = true;
        MY_LOGD("has input me2");
        findMatch = true;
        break;
      }
    }
    if (!findMatch) {
      MY_LOGW("unknown input stream id");
    }
  }


  for (const auto& buffer : vOImageBuffers) {
    auto addPreProcImageOutAndSetBuffer = [&]() {
      PreProcImageMap.out.emplace(buffer.first);
      FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
    };
    auto findMatch = false;
    for (const auto& pair : *(mConfigureInfo.pPhysicalImage)) {
      auto& physicalImage = pair.second;
      if (IS_STREAM(buffer.first, physicalImage.pImage_PreProc_Main1)) {
        addPreProcImageOutAndSetBuffer();
        MY_LOGD("has output main1");
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first,
        physicalImage.pImage_PreProc_Scaled1)) {
        addPreProcImageOutAndSetBuffer();
        MY_LOGD("has output scaled1");
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first, physicalImage.pImage_PreProc_ME1)) {
        addPreProcImageOutAndSetBuffer();
        MY_LOGD("has output me1");
        hasME1Buffer = true;
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first, physicalImage.pImage_PreProc_Main2)) {
        addPreProcImageOutAndSetBuffer();
        MY_LOGD("has output main2");
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first,
        physicalImage.pImage_PreProc_Scaled2)) {
        addPreProcImageOutAndSetBuffer();
        MY_LOGD("has output scaled2");
        findMatch = true;
        break;
      } else if (IS_STREAM(buffer.first, physicalImage.pImage_PreProc_ME2)) {
        addPreProcImageOutAndSetBuffer();
        hasME2Buffer = true;
        MY_LOGD("has output me2");
        findMatch = true;
        break;
      }
    }
    if (findMatch) {
      continue;
    } else if (IS_STREAM(buffer.first, mConfigureInfo.pISPImage_TuningOut)) {
      ISPPackImageMap.out.emplace(buffer.first);
      needISPPack = true;
      needP2S = true;
      FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
    } else {
      P2SImageMap.out.emplace(buffer.first);
      needP2S = true;
      FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);

      parsedInfo.vAppImage_Output_Proc.emplace(
        buffer.first, mConfigureInfo.vISPImage_YuvOut.at(buffer.first));
      if (buffer.first == mConfigureInfo.previewId) {
        parsedInfo.previewStreamId = buffer.first;
      } else if (buffer.first == mConfigureInfo.videoId) {
        parsedInfo.hasVideoConsumer = true;
        parsedInfo.videoImageSize = mConfigureInfo.videoImageSize;
        if (parsedInfo.videoImageSize.size() > 8000000) {
          MY_LOGD("request has 4k");
          parsedInfo.hasVideo4K = true;
        }
      }
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::parseMetaBuffers(
  std::unordered_map<StreamId_T, std::shared_ptr<IMetaStreamBuffer>>&
    vIMetaBuffers,
  std::shared_ptr<IImageStreamBuffer>& pRawInputBuffer,
  std::shared_ptr<IMetaStreamBuffer>& pAppMetaBuffer,
  std::shared_ptr<IMetaStreamBuffer>& pHalMetaBuffer,
  std::vector<std::shared_ptr<IMetaStreamBuffer>>& vpSlaveHalMetaBuffer,
  IMetadata*& pAppMetaControl,
  IMetadata*& pHalMetaControl,
  std::vector<IMetadata*>& vpSlaveHalMeta,
  IOMap& PreProcMetaMap,
  IOMap& P2SMetaMap,
  IOMap& ISPPackMetaMap,
  std::shared_ptr<IFrameBuilder>& FrameBuilder,
  bool& hasME1Buffer,
  bool& hasME2Buffer,
  bool& needP2SGenExtME,
  MINT64& timestamp,
  uint32_t& reqNo) -> void {
#define IS_STREAM(_id_, _pinfo_) \
          (_pinfo_ != nullptr && _id_ == _pinfo_->getStreamId())
    for (const auto& buffer : vIMetaBuffers) {
      if (buffer.first == eSTREAMID_META_APP_CONTROL) {
          MY_LOGD("set app control in");
          PreProcMetaMap.in.emplace(buffer.first);
          P2SMetaMap.in.emplace(buffer.first);
          ISPPackMetaMap.in.emplace(buffer.first);
          FrameBuilder->setAppMetaStreamBuffer(buffer.first, buffer.second);
          pAppMetaBuffer = buffer.second;
          pAppMetaControl = buffer.second->tryWriteLock(LOG_TAG);
          break;
      } else {
        for (const auto& pair : *(mConfigureInfo.pPhysicalMeta)) {
          auto& physicalMeta = pair.second;
          if (IS_STREAM(buffer.first, physicalMeta.pAppMeta_PreProcOut)) {
            MY_LOGD("set preproc app result from request");
            PreProcMetaMap.out.emplace(buffer.first);
            P2SMetaMap.in.emplace(buffer.first);
            FrameBuilder->setHalMetaStreamBuffer(buffer.first, buffer.second);
            break;
          } else if (IS_STREAM(buffer.first,
            physicalMeta.pHalMeta_PreProcOut)) {
            MY_LOGD("set preproc hal result from request");
            PreProcMetaMap.out.emplace(buffer.first);
            P2SMetaMap.in.emplace(buffer.first);
            FrameBuilder->setHalMetaStreamBuffer(buffer.first, buffer.second);
            vpSlaveHalMetaBuffer.push_back(buffer.second);
            vpSlaveHalMeta.push_back(buffer.second->tryWriteLock(LOG_TAG));
            break;
          } else if (IS_STREAM(buffer.first, physicalMeta.pHalMeta_In)) {
            MY_LOGD("set hal control in");
            MSize inRawSize = MSize(0, 0);
            PreProcMetaMap.in.emplace(buffer.first);
            FrameBuilder->setAppMetaStreamBuffer(buffer.first, buffer.second);
            pHalMetaBuffer = buffer.second;
            pHalMetaControl = buffer.second->tryWriteLock(LOG_TAG);
            if (pRawInputBuffer != nullptr && pHalMetaControl != nullptr) {
              auto pBufferHeap = pRawInputBuffer->tryWriteLock(LOG_TAG);
              const auto& rawInfo = pRawInputBuffer->getStreamInfo();
              IMetadata::IEntry Entry =
                  pHalMetaControl->entryFor(MTK_P1NODE_SENSOR_RAW_ORDER);
              if (!Entry.isEmpty()) {
                MINT32 order = Entry.itemAt(0, Type2Type<MINT32>());
                pBufferHeap->setColorArrangement(order);
                inRawSize = (pBufferHeap->getImgFormat() != eImgFmt_BLOB) ?
                  pBufferHeap->getImgSize() : rawInfo->getImgSize();
                MY_LOGD("set bayer-order = %d", order);
                MY_LOGD("input raw buffer size(%dx%d)",
                  inRawSize.w, inRawSize.h);
              } else {
                MY_LOGD("bayer-order info is empty");
              }
              pRawInputBuffer->unlock(LOG_TAG, pBufferHeap);
            }

            if (pHalMetaControl != nullptr) {
              // Add input raw size
              if (inRawSize.size() != 0) {
                IMetadata::IEntry rawEntry(
                  MTK_ISP_OFFLINE_INPUT_RAW_SIZE);
                rawEntry.push_back(inRawSize, Type2Type<MSize>());
                pHalMetaControl->update(MTK_ISP_OFFLINE_INPUT_RAW_SIZE,
                                        rawEntry);
              }
              // Add ISP Hint
              IMetadata::IEntry ispEntry(MTK_HAL_REQUEST_ISP_PIPELINE_MODE);
              ispEntry.push_back(1, Type2Type<MINT32>());
              pHalMetaControl->update(MTK_HAL_REQUEST_ISP_PIPELINE_MODE,
                                      ispEntry);
              // modify request number
              IMetadata::IEntry reqEntry(MTK_PIPELINE_REQUEST_NUMBER);
              reqEntry.push_back(reqNo, Type2Type<MINT32>());
              pHalMetaControl->update(MTK_PIPELINE_REQUEST_NUMBER, reqEntry);
              // get timestamp
              IMetadata::IEntry timeEntry =
                  pHalMetaControl->entryFor(MTK_P1NODE_FRAME_START_TIMESTAMP);
              if (!timeEntry.isEmpty()) {
                timestamp = timeEntry.itemAt(0, Type2Type<MINT64>());
              }
              if (pRawInputBuffer == nullptr && hasME1Buffer && hasME2Buffer &&
                mCurrentMode ==
                  MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_TK_STREAMING) {
                // modify request number
                MY_LOGD("set p2s generate ExtME");
                IMetadata::IEntry reqEntry(MTK_HAL_REQUEST_EMPTY_ME_HINT);
                reqEntry.push_back((MINT32)(MTK_EMPTY_ME_HINT_EXTME),
                  Type2Type<MINT32>());
                pHalMetaControl->update(MTK_HAL_REQUEST_EMPTY_ME_HINT,
                                        reqEntry);
                needP2SGenExtME = true;
              }
            }
            break;
          }
        }
      }
    }
  }

/******************************************************************************
 *
 ******************************************************************************/
  auto PipelineModelStream::setCrop(
      std::vector<IMetadata *> vpSlaveHalMeta, bool hasME1Buffer,
      bool hasME2Buffer, IMetadata *pAppMetaControl, IMetadata *pHalMetaControl,
      std::shared_ptr<IImageStreamBuffer> pRawInputBuffer,
      int32_t masterSensorId, bool isTKStreaming) -> void {
    // set crop
    for (auto &pSlaveHalMeta : vpSlaveHalMeta) {
      updateP1NodeResultSize(pSlaveHalMeta, mConfigureInfo.pPhysicalImage,
                             hasME1Buffer, hasME2Buffer);
    }
    if (pHalMetaControl != nullptr && pRawInputBuffer == nullptr) {
      updateP1NodeResultSize(pHalMetaControl, mConfigureInfo.pPhysicalImage,
                             hasME1Buffer, hasME2Buffer);
    } else if (pAppMetaControl != nullptr && pHalMetaControl != nullptr) {
      IMetadata::IEntry appEntry =
          pAppMetaControl->entryFor(MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_ROI);
      IMetadata::IEntry streamIDEntry;
      if (appEntry.isEmpty()) {
        appEntry = pAppMetaControl->entryFor(
            MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_ROI_FLOAT);
      }
      IMetadata::IEntry halEntry =
          pHalMetaControl->entryFor(MTK_DUALZOOM_CAP_CROP);
      if (halEntry.isEmpty()) {
        halEntry = pHalMetaControl->entryFor(MTK_SENSOR_SCALER_CROP_REGION);
      }
      std::vector<int32_t> fullCropPorts;
      int err =
          pAppMetaControl->burstRead([&](const IMetadata::BurstEntry &entry) {
            int32_t err = entry.readEntries<int32_t>(
                MTK_POSTPROCDEV_VSE_PREPROC_STREAM_SAT_FULL_CROP_YUV,
                fullCropPorts);
            return err;
          });
      bool hasCrop = false;
      MRectF p1Crop = MRectF(MPointF(0, 0), MSizeF(0, 0));
      MRectF p2Crop = MRectF(MPointF(0, 0), MSizeF(0, 0));
      MRectF p2Crop_2o = MRectF(MPointF(0, 0), MSizeF(0, 0));
      MSize p2ImgSize_2o = MSize(0, 0);
      IMetadata::IEntry cropEntry =
          pHalMetaControl->entryFor(MTK_P1NODE_CONTROL_SENSOR_CROP_REGION);
      IMetadata::IEntry resizedRawCropEntry(MTK_P2NODE_RAW_RESIZE_CROP_REGION);

      MSize &inSize = mConfigureInfo.vInputImageSizes.at(masterSensorId);
      auto inFormat = mConfigureInfo.pPhysicalImage->at(masterSensorId)
                          .pISPImage_PreProc_In->getImgFormat();
      bool isInputRaw = isHalRawFormat((NSCam::EImageFormat)(inFormat));
      if (appEntry.count() >= 5) {
        auto mapStreamId = [this, &masterSensorId](StreamId_T &streamId) {
          for (const auto &n : mConfigureInfo.vISPImage_YuvOut) {
            if (!isHalStream(n.second) &&
                StreamIdUtils::getLSBStreamId(n.first) == streamId) {
              streamId = n.first;
              return 0;
            }
          }
          auto physicalImage =
              mConfigureInfo.pPhysicalImage->at(masterSensorId);
          if (physicalImage.pImage_PreProc_Main1 != nullptr &&
              !isHalStream(physicalImage.pImage_PreProc_Main1) &&
              StreamIdUtils::getLSBStreamId(
                  physicalImage.pImage_PreProc_Main1->getStreamId() ==
                  streamId)) {
            streamId = physicalImage.pImage_PreProc_Main1->getStreamId();
            return 0;
          }
          if (physicalImage.pImage_PreProc_Main2 != nullptr &&
              !isHalStream(physicalImage.pImage_PreProc_Main2) &&
              StreamIdUtils::getLSBStreamId(
                  physicalImage.pImage_PreProc_Main2->getStreamId() ==
                  streamId)) {
            streamId = physicalImage.pImage_PreProc_Main2->getStreamId();
            return 0;
          }
          return 1;
        };
        MY_LOGD("app entry count %d", appEntry.count());
        size_t i = 0;
        while (i < appEntry.count()) {
          StreamId_T streamId;
          MRectF crop = MRectF(MPointF(0, 0), MSizeF(0, 0));
          auto pixelTolerance = 1;
          if (appEntry.tag() == MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_ROI) {
            streamId = appEntry.itemAt(i, Type2Type<MINT64>());
            crop.p.x =
                static_cast<float>(appEntry.itemAt(i + 1, Type2Type<MINT64>()));
            crop.p.y =
                static_cast<float>(appEntry.itemAt(i + 2, Type2Type<MINT64>()));
            crop.s.w =
                static_cast<float>(appEntry.itemAt(i + 3, Type2Type<MINT64>()));
            crop.s.h =
                static_cast<float>(appEntry.itemAt(i + 4, Type2Type<MINT64>()));
          } else {
            // auto tempid = appEntry.itemAt(i, Type2Type<int64_t>());
            // MY_LOGD("found custom crop stream id %f:", tempid);
            streamId =
                static_cast<int64_t>(appEntry.itemAt(i, Type2Type<float>()));
            crop.p.x = appEntry.itemAt(i + 1, Type2Type<float>());
            crop.p.y = appEntry.itemAt(i + 2, Type2Type<float>());
            crop.s.w = appEntry.itemAt(i + 3, Type2Type<float>());
            crop.s.h = appEntry.itemAt(i + 4, Type2Type<float>());
          }
          auto err = mapStreamId(streamId);
          MY_LOGD("found custom crop stream id %#" PRIx64 "", streamId);
          if (isTKStreaming) {
            if (err == 0) {
              hasCrop = true;
              MY_LOGD("get custom crop(%f,%f, %fx%f)", crop.p.x, crop.p.y,
                      crop.s.w, crop.s.h);
              if (NSCam::StreamIdUtils::getDMAPort(streamId) ==
                  MTK_HALCORE_STREAM_SOURCE_YUV_IMGSYS_LOW_QUALITY) {
                p2Crop_2o = crop;
                p2ImgSize_2o =
                    mConfigureInfo.vISPImage_YuvOut[streamId]->getImgSize();
                MY_LOGD("found img2o crop");
              } else if (NSCam::StreamIdUtils::getDMAPort(streamId) ==
                         MTK_HALCORE_STREAM_SOURCE_YUV_IMGSYS_FULL) {
                MY_LOGD("found img3o crop");
              } else {
                if (!(std::abs(crop.p.x + (crop.s.w / 2.0) - (inSize.w >> 1)) <=
                      pixelTolerance) &&
                    (std::abs(crop.p.y + (crop.s.h / 2.0) - (inSize.h >> 1)) <=
                     pixelTolerance)) {
                  MY_LOGW("custom crop set non center");
                }
                p2Crop = crop;
                MY_LOGD("found custom crop");
              }
              if (p1Crop.s.w < crop.s.w) {  // suspect all crop ratio are same
                p1Crop = crop;
              }
            }
          } else {
            hasCrop = true;
            if (NSCam::StreamIdUtils::getDMAPort(streamId) ==
                MTK_HALCORE_STREAM_SOURCE_YUV_R1) {
              MY_LOGD("found custom r1 crop");
            } else if (NSCam::StreamIdUtils::getDMAPort(streamId) ==
                       MTK_HALCORE_STREAM_SOURCE_YUV_R3) {
              MY_LOGD("found custom r3 crop");
            } else {
              MY_LOGE("only support r1 & r3 crop setting");
            }
            if (p1Crop.s.w > 0) {
              MY_LOGE("don't support setting both r1 & r3 crop");
            }
            p1Crop = crop;
          }
          i += 5;
        }
      }
      if (!halEntry.isEmpty() && !hasCrop) {
        hasCrop = true;
        if (halEntry.tag() == MTK_DUALZOOM_CAP_CROP) {
          MRect cropInt = halEntry.itemAt(0, Type2Type<MRect>());
          p1Crop = cropInt;
        } else if (halEntry.tag() == MTK_SENSOR_SCALER_CROP_REGION) {
          p1Crop.p.x = halEntry.itemAt(0, Type2Type<MFLOAT>());
          p1Crop.p.y = halEntry.itemAt(1, Type2Type<MFLOAT>());
          p1Crop.s.w = halEntry.itemAt(2, Type2Type<MFLOAT>());
          p1Crop.s.h = halEntry.itemAt(3, Type2Type<MFLOAT>());
        }
        IMetadata::IEntry sizeEntry =
            pHalMetaControl->entryFor(MTK_HAL_REQUEST_SENSOR_SIZE);
        if (!sizeEntry.isEmpty() && isInputRaw) {
          MSize sensorSize = sizeEntry.itemAt(0, Type2Type<MSize>());
          MY_LOGD("sensorSize = %dx%d", sensorSize.w, sensorSize.h);
          if (sensorSize.w != inSize.w && sensorSize.w != 0) {
            p1Crop.p.x = p1Crop.p.x * inSize.w / sensorSize.w;
            p1Crop.s.w = p1Crop.s.w * inSize.w / sensorSize.w;
          }
          if (sensorSize.h != inSize.h && sensorSize.h != 0) {
            p1Crop.p.y = p1Crop.p.y * inSize.h / sensorSize.h;
            p1Crop.s.h = p1Crop.s.h * inSize.h / sensorSize.h;
          }
          MY_LOGD("final hal crop : (%f, %f), (%fx%f)", p1Crop.p.x, p1Crop.p.y,
                  p1Crop.s.w, p1Crop.s.h);
          p2Crop = p1Crop;
        }
      }

      if (hasCrop) {
        auto physicalImage = mConfigureInfo.pPhysicalImage->at(masterSensorId);
        MRect main1Crop = p1Crop.toMRect();
        MRect main2Crop = p1Crop.toMRect();
        if (physicalImage.pImage_PreProc_Main1 != nullptr) {
          MSize strSize = physicalImage.pImage_PreProc_Main1->getImgSize();
          auto iter =
              std::find(fullCropPorts.begin(), fullCropPorts.end(),
                        NSCam::StreamIdUtils::getP1DMAPort(
                            physicalImage.pImage_PreProc_Main1->getStreamId()));
          if (iter != fullCropPorts.end()) {
            main1Crop.p = MPoint(0, 0);
            main1Crop.s = inSize;
            MY_LOGD("full crop port for main1 set");
          } else {
            refineCrop(main1Crop, strSize, inSize);
          }
          if (!cropEntry.isEmpty() && isInputRaw) {
            size_t i = 0;
            while (i < cropEntry.count()) {
              StreamId_T StreamId = cropEntry.itemAt(i, Type2Type<MINT64>());
              auto DMAPort = NSCam::StreamIdUtils::getP1DMAPort(StreamId);
              if (MTK_HALCORE_STREAM_SOURCE_RESIZED_RAW == DMAPort) {
                MRect existRect;
                MRect originSensorCrop;
                existRect.p.x = cropEntry.itemAt(i + 1, Type2Type<MINT64>());
                existRect.p.y = cropEntry.itemAt(i + 2, Type2Type<MINT64>());
                existRect.s.w = cropEntry.itemAt(i + 3, Type2Type<MINT64>());
                existRect.s.h = cropEntry.itemAt(i + 4, Type2Type<MINT64>());
                MY_LOGD("exist raw crop: s(%#" PRIx64 "), crop(%d, %d, %dx%d)",
                        StreamId, existRect.p.x, existRect.p.y, existRect.s.w,
                        existRect.s.h);
                if (inSize.w != 0) {
                  originSensorCrop.p.x =
                      existRect.p.x + main1Crop.p.x * existRect.s.w / inSize.w;
                  ALIGN2(originSensorCrop.p.x);
                  originSensorCrop.s.w =
                      main1Crop.s.w * existRect.s.w / inSize.w;
                  ALIGN2(originSensorCrop.s.w);
                }
                if (inSize.h != 0) {
                  originSensorCrop.p.y =
                      existRect.p.y + main1Crop.p.y * existRect.s.h / inSize.h;
                  ALIGN2(originSensorCrop.p.y);
                  originSensorCrop.s.h =
                      main1Crop.s.h * existRect.s.h / inSize.h;
                  ALIGN2(originSensorCrop.s.h);
                }
                MY_LOGD("originSensorcrop: crop(%d, %d, %dx%d)",
                        originSensorCrop.p.x, originSensorCrop.p.y,
                        originSensorCrop.s.w, originSensorCrop.s.h);
                resizedRawCropEntry.push_back(
                    physicalImage.pImage_PreProc_Main1->getStreamId(),
                    Type2Type<MINT64>());
                resizedRawCropEntry.push_back(originSensorCrop.p.x,
                                              Type2Type<MINT64>());
                resizedRawCropEntry.push_back(originSensorCrop.p.y,
                                              Type2Type<MINT64>());
                resizedRawCropEntry.push_back(originSensorCrop.s.w,
                                              Type2Type<MINT64>());
                resizedRawCropEntry.push_back(originSensorCrop.s.h,
                                              Type2Type<MINT64>());
                break;
              }
              i += 5;
            }
          }
          pHalMetaControl->update(resizedRawCropEntry.tag(),
                                  resizedRawCropEntry);
          MY_LOGD("update main1 crop(%d,%d, %dx%d)", main1Crop.p.x,
                  main1Crop.p.y, main1Crop.s.w, main1Crop.s.h);
          cropEntry.push_back(physicalImage.pImage_PreProc_Main1->getStreamId(),
                              Type2Type<MINT64>());
          cropEntry.push_back(main1Crop.p.x, Type2Type<MINT64>());
          cropEntry.push_back(main1Crop.p.y, Type2Type<MINT64>());
          cropEntry.push_back(main1Crop.s.w, Type2Type<MINT64>());
          cropEntry.push_back(main1Crop.s.h, Type2Type<MINT64>());
          if (physicalImage.pImage_PreProc_Scaled1 != nullptr) {
            cropEntry.push_back(
                physicalImage.pImage_PreProc_Scaled1->getStreamId(),
                Type2Type<MINT64>());
            cropEntry.push_back(main1Crop.p.x, Type2Type<MINT64>());
            cropEntry.push_back(main1Crop.p.y, Type2Type<MINT64>());
            cropEntry.push_back(main1Crop.s.w, Type2Type<MINT64>());
            cropEntry.push_back(main1Crop.s.h, Type2Type<MINT64>());
          }
          if (physicalImage.pImage_PreProc_ME1 != nullptr) {
            cropEntry.push_back(physicalImage.pImage_PreProc_ME1->getStreamId(),
                                Type2Type<MINT64>());
            cropEntry.push_back(main1Crop.p.x, Type2Type<MINT64>());
            cropEntry.push_back(main1Crop.p.y, Type2Type<MINT64>());
            cropEntry.push_back(main1Crop.s.w, Type2Type<MINT64>());
            cropEntry.push_back(main1Crop.s.h, Type2Type<MINT64>());
          }
        }
        if (physicalImage.pImage_PreProc_Main2 != nullptr) {
          MSize strSize = physicalImage.pImage_PreProc_Main2->getImgSize();
          auto iter =
              std::find(fullCropPorts.begin(), fullCropPorts.end(),
                        NSCam::StreamIdUtils::getP1DMAPort(
                            physicalImage.pImage_PreProc_Main2->getStreamId()));
          if (iter != fullCropPorts.end()) {
            main2Crop.p = MPoint(0, 0);
            main2Crop.s = inSize;
            MY_LOGD("full crop port for main2 set");
          } else {
            refineCrop(main2Crop, strSize, inSize);
          }
          MY_LOGD("update main2 crop(%d,%d, %dx%d)", main2Crop.p.x,
                  main2Crop.p.y, main2Crop.s.w, main2Crop.s.h);
          cropEntry.push_back(physicalImage.pImage_PreProc_Main2->getStreamId(),
                              Type2Type<MINT64>());
          cropEntry.push_back(main2Crop.p.x, Type2Type<MINT64>());
          cropEntry.push_back(main2Crop.p.y, Type2Type<MINT64>());
          cropEntry.push_back(main2Crop.s.w, Type2Type<MINT64>());
          cropEntry.push_back(main2Crop.s.h, Type2Type<MINT64>());
          if (physicalImage.pImage_PreProc_Scaled2 != nullptr) {
            cropEntry.push_back(
                physicalImage.pImage_PreProc_Scaled2->getStreamId(),
                Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.p.x, Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.p.y, Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.s.w, Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.s.h, Type2Type<MINT64>());
          }
          if (physicalImage.pImage_PreProc_ME2 != nullptr) {
            cropEntry.push_back(physicalImage.pImage_PreProc_ME2->getStreamId(),
                                Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.p.x, Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.p.y, Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.s.w, Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.s.h, Type2Type<MINT64>());
          } else if (physicalImage.pImage_PreProc_ME1 != nullptr &&
                     physicalImage.pImage_PreProc_Main1 == nullptr) {
            cropEntry.push_back(physicalImage.pImage_PreProc_ME1->getStreamId(),
                                Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.p.x, Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.p.y, Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.s.w, Type2Type<MINT64>());
            cropEntry.push_back(main2Crop.s.h, Type2Type<MINT64>());
          }
        }
        pHalMetaControl->update(MTK_P1NODE_CONTROL_SENSOR_CROP_REGION,
                                cropEntry);
        if (isInputRaw) {
          if (!halEntry.isEmpty()) {
            if (halEntry.tag() == MTK_DUALZOOM_CAP_CROP) {
              halEntry.replaceItemAt(0, p2Crop.toMRect(), Type2Type<MRect>());
              pHalMetaControl->update(MTK_DUALZOOM_CAP_CROP, halEntry);
            } else if (halEntry.tag() == MTK_SENSOR_SCALER_CROP_REGION) {
              halEntry.replaceItemAt(0, p2Crop.p.x, Type2Type<MFLOAT>());
              halEntry.replaceItemAt(1, p2Crop.p.y, Type2Type<MFLOAT>());
              halEntry.replaceItemAt(2, p2Crop.s.w, Type2Type<MFLOAT>());
              halEntry.replaceItemAt(3, p2Crop.s.h, Type2Type<MFLOAT>());
              pHalMetaControl->update(MTK_SENSOR_SCALER_CROP_REGION, halEntry);
            }
          } else {
            IMetadata::IEntry halEntry_P2;
            halEntry_P2.replaceItemAt(0, p2Crop.p.x, Type2Type<MFLOAT>());
            halEntry_P2.replaceItemAt(1, p2Crop.p.y, Type2Type<MFLOAT>());
            halEntry_P2.replaceItemAt(2, p2Crop.s.w, Type2Type<MFLOAT>());
            halEntry_P2.replaceItemAt(3, p2Crop.s.h, Type2Type<MFLOAT>());
            pHalMetaControl->update(MTK_SENSOR_SCALER_CROP_REGION, halEntry_P2);
          }
          if (p2Crop_2o.s.w > 0 && p2Crop_2o.s.h > 0) {
            IMetadata::IEntry halEntry_P2_2o;
            if (physicalImage.pImage_PreProc_Main1 != nullptr) {
              refineP2Crop(p2Crop_2o, main1Crop, p2ImgSize_2o,
                           physicalImage.pImage_PreProc_Main1->getImgSize());
            }
            MY_LOGD("update img2o crop(%f,%f, %fx%f)", p2Crop_2o.p.x,
                    p2Crop_2o.p.y, p2Crop_2o.s.w, p2Crop_2o.s.h);
            halEntry_P2_2o.push_back(p2Crop_2o.p.x, Type2Type<MFLOAT>());
            halEntry_P2_2o.push_back(p2Crop_2o.p.y, Type2Type<MFLOAT>());
            halEntry_P2_2o.push_back(p2Crop_2o.s.w, Type2Type<MFLOAT>());
            halEntry_P2_2o.push_back(p2Crop_2o.s.h, Type2Type<MFLOAT>());
            pHalMetaControl->update(MTK_SENSOR_FD_SCALER_CROP_REGION,
                                    halEntry_P2_2o);
          }
        }
      }
    }
  }

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelStream::buildPipelineFrame(
    std::shared_ptr<UserRequestParams> const& request,
    std::shared_ptr<IPipelineContext> pContext,
    std::shared_ptr<IPipelineFrame>& pFrame,
    int32_t frameCount,
    int32_t frameIndex) -> int {
  int err = Core_OK;
  MY_LOGD("+");
  auto FrameBuilder = IFrameBuilder::make();
  IOMap PreProcImageMap;
  IOMap PreProcMetaMap;
  IOMap P2SImageMap;
  IOMap P2SMetaMap;
  IOMap ISPPackImageMap;
  IOMap ISPPackMetaMap;
  bool needP2S = false;
  bool needISPPack = false;
  NodeId_T rootNode = eNODEID_PreProcNode;
  IMetadata* pAppMetaControl = nullptr;
  std::shared_ptr<IMetaStreamBuffer> pAppMetaBuffer = nullptr;
  IMetadata* pHalMetaControl = nullptr;
  std::shared_ptr<IMetaStreamBuffer> pHalMetaBuffer = nullptr;
  std::vector<IMetadata*> vpSlaveHalMeta;
  std::vector<std::shared_ptr<IMetaStreamBuffer>> vpSlaveHalMetaBuffer;
  std::shared_ptr<IImageStreamBuffer> pRawInputBuffer = nullptr;
  PolicyParsedAppImageStreamInfo parsedInfo;
  MINT64 timestamp = 0;
  bool hasME1Buffer = false;
  bool hasME2Buffer = false;
  bool needP2SGenExtME = false;
  auto& masterSensorId = request->masterSensorId;

  parseImageBuffers(request->vIImageBuffers, request->vOImageBuffers,
                    pRawInputBuffer, PreProcImageMap, P2SImageMap,
                    ISPPackImageMap, FrameBuilder, hasME1Buffer, hasME2Buffer,
                    needISPPack, needP2S, parsedInfo);

  parseMetaBuffers(request->vIMetaBuffers, pRawInputBuffer, pAppMetaBuffer,
                   pHalMetaBuffer, vpSlaveHalMetaBuffer, pAppMetaControl,
                   pHalMetaControl, vpSlaveHalMeta, PreProcMetaMap,
                   P2SMetaMap, ISPPackMetaMap, FrameBuilder, hasME1Buffer,
                   hasME2Buffer, needP2SGenExtME, timestamp,
                   request->requestNo);
  // set feature setting policy
  auto isTKStreaming =
      (mCurrentMode == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_TK_STREAMING);
  if (isTKStreaming) {
    RequestInputParams    fin;
    RequestOutputParams   fout;
    SensorMap<ParsedStreamInfo_P1> configP1Infos;
    for (const auto& pair : *(mConfigureInfo.pPhysicalImage)) {
      auto& sensorId = pair.first;
      auto& physicalImage = pair.second;
      ParsedStreamInfo_P1 p1Info;
      p1Info.outImage_MainYUV = physicalImage.pImage_PreProc_Main1;
      p1Info.outImage_ME = physicalImage.pImage_PreProc_ME1;
      p1Info.outImage_ME2 = physicalImage.pImage_PreProc_ME2;
      if (physicalImage.pImage_PreProc_Main1 != nullptr) {
        p1Info.outImage_YUV.emplace(1, physicalImage.pImage_PreProc_Main1);
      }
      if (physicalImage.pImage_PreProc_Scaled1 != nullptr) {
        p1Info.outImage_YUV.emplace(2, physicalImage.pImage_PreProc_Scaled1);
      }
      if (physicalImage.pImage_PreProc_Main2 != nullptr) {
        p1Info.outImage_YUV.emplace(3, physicalImage.pImage_PreProc_Main2);
      }
      if (physicalImage.pImage_PreProc_Scaled2 != nullptr) {
        p1Info.outImage_YUV.emplace(4, physicalImage.pImage_PreProc_Scaled2);
      }
      configP1Infos.emplace(sensorId, p1Info);
    }
    fin.requestNo = request->requestNo;
    fin.pRequest_AppControl = pAppMetaControl;
    fin.pRequest_AppImageStreamInfo = &parsedInfo;
    fin.pConfiguration_StreamInfo_P1 = &configP1Infos;
    fin.Configuration_HasRecording = (mConfigureInfo.videoId != -1);
    fin.needP2StreamNode = true;
    mFeatureSettingPolicy->evaluateRequestStreamOnly(
        mCreationInfo, &fin, &fout, masterSensorId);
    if (fout.mainFrame == nullptr) {
      MY_LOGE("feature evaluate request failed");
      return -1;
    }

    if (mConfigureInfo.postConfigure == false) {
      for (const auto& pair : *(mConfigureInfo.pPhysicalImage)) {
        auto& sensorId = pair.first;
        auto& physicalImage = pair.second;

        const bool isMultiBundleR3 =  // low quality yuv, use yuvR3
            fout.mainFrame->needP1Streams[mCamId].outImage_YUV.count(3) != 0;
        if (fout.mainFrame->needP1Streams[sensorId].outImage_MainYUV !=
          nullptr) {
          PreProcImageMap.out.emplace(
            physicalImage.pImage_PreProc_Main1->getStreamId());
          PreProcImageMap.out.emplace(
            physicalImage.pImage_PreProc_Scaled1->getStreamId());
          P2SImageMap.in.emplace(
            physicalImage.pImage_PreProc_Main1->getStreamId());
          P2SImageMap.in.emplace(
            physicalImage.pImage_PreProc_Scaled1->getStreamId());
          if (!isMultiBundleR3) {
            PreProcImageMap.out.emplace(
              physicalImage.pImage_PreProc_ME1->getStreamId());
            P2SImageMap.in.emplace(
              physicalImage.pImage_PreProc_ME1->getStreamId());
          }
        }
        // low quality yuv, use yuvR3
        if (isMultiBundleR3) {
          PreProcImageMap.out.emplace(
            physicalImage.pImage_PreProc_Main2->getStreamId());
          PreProcImageMap.out.emplace(
            physicalImage.pImage_PreProc_Scaled2->getStreamId());
          //
          P2SImageMap.in.emplace(
            physicalImage.pImage_PreProc_Main2->getStreamId());
          P2SImageMap.in.emplace(
            physicalImage.pImage_PreProc_Scaled2->getStreamId());
          //
          if (physicalImage.pImage_PreProc_ME1 != nullptr) {
            PreProcImageMap.out.emplace(
              physicalImage.pImage_PreProc_ME1->getStreamId());
            P2SImageMap.in.emplace(
              physicalImage.pImage_PreProc_ME1->getStreamId());
          } else if (physicalImage.pImage_PreProc_ME2 != nullptr
                  && physicalImage.pImage_PreProc_Main1 == nullptr) {
            PreProcImageMap.out.emplace(
              physicalImage.pImage_PreProc_ME2->getStreamId());
            P2SImageMap.in.emplace(
              physicalImage.pImage_PreProc_ME2->getStreamId());
          }
        }
      }
    }
    if (fout.mainFrame->additionalApp != nullptr) {
      *pAppMetaControl += *(fout.mainFrame->additionalApp);
    }
    if (fout.mainFrame->additionalHal.count(masterSensorId)) {
      *pHalMetaControl += *(fout.mainFrame->additionalHal.at(masterSensorId));
    }
  }
  setCrop(vpSlaveHalMeta, hasME1Buffer, hasME2Buffer, pAppMetaControl,
          pHalMetaControl, pRawInputBuffer, masterSensorId, isTKStreaming);

  FrameBuilder->setReprocessFrame(false);
  NodeSet roots;
  NodeEdgeSet edges;

  roots.emplace(rootNode);

  FrameBuilder->setRootNode(roots);

  {
    PreProcMetaMap.out.emplace(
      StreamIdUtils::getPreProcAppDynamic(masterSensorId));
    PreProcMetaMap.out.emplace(
      StreamIdUtils::getPreProcHalDynamic(masterSensorId));
    /*
    if (needP2S) {
      PreProcMetaMap.out.emplace(getPreProcEarlyHalDynamic(masterSensorId));
    }
    */
    FrameBuilder->setIOMap(eNODEID_PreProcNode, IOMapSet({PreProcImageMap}),
                           IOMapSet({PreProcMetaMap}));
  }

  if (needP2S) {
    P2SMetaMap.in.emplace(StreamIdUtils::getPreProcAppDynamic(masterSensorId));
    P2SMetaMap.in.emplace(StreamIdUtils::getPreProcHalDynamic(masterSensorId));
    // P2SMetaMap.in.emplace(getPreProcEarlyHalDynamic(masterSensorId));
    P2SMetaMap.out.emplace(eSTREAMID_META_APP_DYNAMIC_02);
    P2SMetaMap.out.emplace(eSTREAMID_META_PIPE_DYNAMIC_02);
    edges.push_back(
        {eNODEID_PreProcNode, eNODEID_P2StreamNode});
    FrameBuilder->setIOMap(eNODEID_P2StreamNode,
                           IOMapSet({P2SImageMap}),
                           IOMapSet({P2SMetaMap}));
  }

  if (needISPPack) {
    ISPPackMetaMap.in.emplace(eSTREAMID_META_APP_DYNAMIC_02);
    ISPPackMetaMap.in.emplace(eSTREAMID_META_PIPE_DYNAMIC_02);
    ISPPackMetaMap.out.emplace(eSTREAMID_IMAGE_ISP_DEVICE_OUTPUT_TUNING);
    edges.push_back(
        {eNODEID_P2StreamNode, eNODEID_P2YuvIspTuningDataPackNode});
    FrameBuilder->setIOMap(eNODEID_P2YuvIspTuningDataPackNode,
                           IOMapSet({ISPPackImageMap}),
                           IOMapSet({ISPPackMetaMap}));
  }

  FrameBuilder->setNodeEdges(edges);

  FrameBuilder->setReprocessTimestamps({{.sensor = timestamp}}, mCamId);

  if (pAppMetaBuffer != nullptr)
    pAppMetaBuffer->unlock(LOG_TAG, pAppMetaControl);
  if (pHalMetaBuffer != nullptr)
    pHalMetaBuffer->unlock(LOG_TAG, pHalMetaControl);
  for (int i = 0; i < vpSlaveHalMetaBuffer.size(); i++) {
    if (vpSlaveHalMetaBuffer[i] != nullptr) {
      vpSlaveHalMetaBuffer[i]->unlock(LOG_TAG, vpSlaveHalMeta[i]);
    }
  }
  if (frameIndex == 0) {
    FrameBuilder->setGroupFrameType(GroupFrameType::MAIN);
  } else {
    MY_LOGD("frame index is not zero, assume it is subframe, no need callback");
    FrameBuilder->setGroupFrameType(GroupFrameType::SUB);
  }
  FrameBuilder->setRequestNo(request->requestNo);
  auto pReqData = std::make_shared<OfflineReq>();
  pReqData->requestNo = request->requestNo;
  FrameBuilder->setUserData(pReqData);

  auto RequestBuilder = IRequestBuilder::make();

  pFrame = RequestBuilder->build(pContext, FrameBuilder);
  if (pFrame == nullptr) {
    MY_LOGE("build pipeline frame failed");
    err = -1;
  }
  MY_LOGD("- err:%d, pPipelineFrame : %p", err, pFrame.get());
  return err;
}

};  // namespace v3
};  // namespace NSCam

