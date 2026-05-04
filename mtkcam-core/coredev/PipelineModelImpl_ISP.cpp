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

#include <coredev/PipelineModelImpl_ISP.h>
#include "EventLog.h"
#include "MyUtils.h"

#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
//
#include <mtkcam-interfaces/utils/std/ULog.h>
// #include <mtkcam-core/coredev/IMetadataProvider.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
//
#include <mtkcam-interfaces/hw/camsys/P1_dma.h>
#include <mtkcam-interfaces/pipeline/hwnode/NodeId.h>
#include <mtkcam-interfaces/pipeline/hwnode/StreamId.h>
#include <mtkcam-interfaces/pipeline/hwnode/P2CaptureNode.h>
// #include <mtkcam-interfaces/pipeline/hwnode/FDNode.h>
#include <mtkcam-interfaces/pipeline/hwnode/IspTuningDataPackNode.h>
#include <mtkcam-interfaces/pipeline/hwnode/JpegNode.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>

#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContextBuilder.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamInfo.h>
#include <mtkcam-interfaces/pipeline/utils/stream/Factory.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/feature/utils/P1PortSelector_custom.h>

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <set>
#include <utility>
#include <vector>
/******************************************************************************
 *
 ******************************************************************************/
using NSCam::v3::coredev::model::IISPPipelineModel;
using NSCam::v3::coredev::model::PipelineModelISP;
using NSCam::v3::coredev::model::UserConfigurationParams;

using NSCam::v3::pipeline::GroupFrameType;
using NSCam::v3::pipeline::IOMap;
using NSCam::v3::pipeline::IOMapSet;
using NSCam::v3::pipeline::IspTuningDataPackNode;
using NSCam::v3::pipeline::JpegNode;
using NSCam::v3::pipeline::NodeEdgeSet;
using NSCam::v3::pipeline::NodeId_T;
using NSCam::v3::pipeline::NodeSet;
using NSCam::v3::pipeline::P2CaptureNode;
using NSCam::v3::pipeline::toHexString;

using NSCam::v3::pipeline::IFrameBuilder;
using NSCam::v3::pipeline::IPipelineContext;
using NSCam::v3::pipeline::IPipelineContextBuilder;
using NSCam::v3::pipeline::IRequestBuilder;
using NSCam::v3::pipeline::makeINodeActor;
using NSCam::v3::pipeline::StreamAttribute;

using NSCam::v3::pipeline::policy::featuresetting_isp::ConfigurationInputParams;
using NSCam::v3::pipeline::policy::featuresetting_isp::CreationParams;
using NSCam::v3::pipeline::policy::featuresetting_isp::RecommendedParams;

using NSCam::camsys::p1dma::YUV_R1;
using NSCam::camsys::p1dma::YUV_R2;
using NSCam::camsys::p1dma::YUV_R3;
using NSCam::camsys::p1dma::YUV_R4;
using NSCam::camsys::p1dma::YUV_R5;
using NSCam::camsys::p1dma::STT;
using NSCam::Feature::P2Util::P1PortSelector_custom;

#define Core_OK 0
#define Core_NO_ERROR 0
#define Core_UNKNOWN_ERROR 0x80000000
#define Core_INVALID_OPERATION -ENOSYS
#define Core_BAD_VALUE -EINVAL
#define Core_NO_MEMORY -ENOMEM
#define Core_NAME_NOT_FOUND -ENOEN
#define Core_PERMISSION_DENIED -EPERM
#define Core_NO_INIT -ENODEV
#define Core_DEAD_OBJECT -EPIPE
#define Not_OK -1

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

static auto parseOutputStreamInfo(
    std::shared_ptr<UserConfigurationParams> config __unused,
    PipelineModelISP::ConfigureInfo& OutInfo) -> bool {
  MSize maxStreamSize = MSize(0, 0);
  for (auto const& s : config->vImageStreams) {
    bool isOut = false;
    auto const& pStreamInfo = s.second;
    if (likely(pStreamInfo != nullptr)) {
      isOut =
        (pStreamInfo->getStreamType() == eSTREAMTYPE_IMAGE_OUT) ? true : false;
      auto portId =
        NSCam::StreamIdUtils::getP1DMAPort(pStreamInfo->getStreamId());
      if (OutInfo.streamID_BSSyuv != -1 &&
        s.first == OutInfo.streamID_BSSyuv) {
        MY_LOGD("has input rrzo stream");
        OutInfo.pISPImage_Resized_In = pStreamInfo;
        continue;
      }
      if (OutInfo.streamID_CapYuv != -1 &&
        s.first == OutInfo.streamID_CapYuv) {
        MY_LOGD("has input capYuv stream");
        OutInfo.pISPImage_CapYuv_In = pStreamInfo;
        continue;
      }
      if (OutInfo.streamID_QbinRaw!= -1 &&
        s.first == OutInfo.streamID_QbinRaw) {
        MY_LOGD("has input QbinRaw stream");
        OutInfo.pISPImage_QbinRaw_In = pStreamInfo;
        continue;
      }
      if (OutInfo.streamID_thumbnail != -1 &&
          s.first == OutInfo.streamID_thumbnail) {
        MY_LOGD("has input rrzo stream");
        OutInfo.pISPImage_Thumbnail_YUV = pStreamInfo;
        continue;
      }
      if (portId == STT &&
          OutInfo.pISPImage_Lcso_In == nullptr) {
        MY_LOGD("has input lcso stream");
        OutInfo.pISPImage_Lcso_In = pStreamInfo;
        continue;
      }
      if (OutInfo.streamID_Postview != -1 &&
        s.first == OutInfo.streamID_Postview) {
        MY_LOGD("has output postview stream");
        OutInfo.pISPImage_PostviewOut = pStreamInfo;
        continue;
      }
      if (OutInfo.streamID_AISeg != -1 &&
        s.first == OutInfo.streamID_AISeg) {
        MY_LOGD("has output AISeg stream");
        OutInfo.pISPImage_AISegOut = pStreamInfo;
        continue;
      }
      switch (pStreamInfo->getImgFormat()) {
        case eImgFmt_ISP_DEVICE_TUNING:
          if (isOut) {
            MY_LOGD("has output tuning isp stream");
            if (OutInfo.pISPImage_TuningOut == nullptr) {
              OutInfo.pISPImage_TuningOut = pStreamInfo;
            }
          }
          break;
        case eImgFmt_RAW16:
        case eImgFmt_BAYER10:
        case eImgFmt_BAYER12:
        case eImgFmt_BAYER10_MIPI:
        case eImgFmt_BAYER8_UNPAK:
        case eImgFmt_BAYER10_UNPAK:
        case eImgFmt_BAYER12_UNPAK:
        case eImgFmt_BAYER14_UNPAK:
        case eImgFmt_BAYER15_UNPAK:
        case eImgFmt_BAYER16_UNPAK:
          if (isOut) {
            MY_LOGD("find out raw stream");
            OutInfo.pvISPImage_RawOut.emplace(s.first, pStreamInfo);
          } else {
            if (OutInfo.pISPImage_Imgo_Raw_In == nullptr) {
              MY_LOGD("find input raw stream");
              OutInfo.pISPImage_Imgo_Raw_In = pStreamInfo;
            }
          }
          break;
        case eImgFmt_RGB888:
        case eImgFmt_RGB48:
        case eImgFmt_RGB8_UNPAK_3PLANE:
        case eImgFmt_RGB10_UNPAK_3PLANE:
        case eImgFmt_RGB12_UNPAK_3PLANE:
        case eImgFmt_RGB8_PAK_3PLANE:
        case eImgFmt_RGB10_PAK_3PLANE:
        case eImgFmt_RGB12_PAK_3PLANE:
        case eImgFmt_RGB1432:
          if (isOut) {
            MY_LOGW("find out RGB stream, not support yet, use yuv out flow");
            OutInfo.pvISPImage_YuvOut.emplace(s.first, pStreamInfo);
          } else {
            if (OutInfo.pISPImage_Imgo_Raw_In == nullptr) {
              MY_LOGD("find input RGB stream, use raw-in flow");
              OutInfo.pISPImage_Imgo_Raw_In = pStreamInfo;
            }
          }
          break;
        case eImgFmt_BLOB:  // AS-IS: should be removed in the future
        case eImgFmt_JPEG:  // TO-BE: Jpeg Capture
        case eImgFmt_HEIF:
        case eImgFmt_JPEGR:
          if (isOut) {
            MY_LOGD("find jpeg stream");
            OutInfo.pISPImage_JpegOut = pStreamInfo;
          }
          break;
        case eImgFmt_YV12:
        case eImgFmt_NV21:
        case eImgFmt_AFBC_NV21:
        case eImgFmt_NV12:
        case eImgFmt_AFBC_NV12:
        case eImgFmt_YUY2:
        case eImgFmt_Y8:
        case eImgFmt_Y16:
        case eImgFmt_YUV_P010:
        case eImgFmt_AFBC_YUV_P010:
        case eImgFmt_YUV_P012:
        case eImgFmt_YUV_P010_3PLANE:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P210_3PLANE:
        case eImgFmt_YUV_P210:
        case eImgFmt_MTK_YUV_P210:
          if (isOut) {
            MY_LOGD("find output yuv stream");
            OutInfo.pvISPImage_YuvOut.emplace(s.first, pStreamInfo);
          } else {
            if (OutInfo.pISPImage_Imgo_Yuv_In == nullptr) {
              MY_LOGD("find input yuv stream");
              OutInfo.pISPImage_Imgo_Yuv_In = pStreamInfo;
            }
          }
          break;
        default:
          MY_LOGE("[%s] Unsupported format:0x%x"
            , __FUNCTION__, pStreamInfo->getImgFormat());
          break;
      }
    }
    if (isOut) {
      if (maxStreamSize.size() <= pStreamInfo->getImgSize().size()) {
        maxStreamSize = pStreamInfo->getImgSize();
      }
    }
  }

  OutInfo.maxImageSize = maxStreamSize;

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

/*static void addCameraInfo(
    const std::vector<int32_t>&     sensorId,
    CameraInfoMapT&  cameraInfoMap
)
{
    for(size_t i = 0; i < sensorId.size(); i++) {
        auto pMetadataProvider =
NSMetadataProviderManager::valueFor(sensorId[i]); if (pMetadataProvider != NULL)
{ const IMetadata& mrStaticMetadata =
pMetadataProvider->getMtkStaticCharacteristics(); MRect activeArray; CameraInfo
info; float focalLengh; MINT32 orientation;

            HwInfoHelper helper(sensorId[i]);
            if ( unlikely(!helper.updateInfos()) ) {
                info.sensorRawType = SENSOR_RAW_FMT_NONE;
                MY_LOGE("cannot properly update infos");
            }
            if ( unlikely(!helper.getSensorRawFmtType(info.sensorRawType)) ) {
                info.sensorRawType = SENSOR_RAW_FMT_NONE;
                MY_LOGW("sensorId[%zu]:%d fail on getSensorRawFmtType", i,
sensorId[i]);
            }

            if (tryGetMetadata<MRect>(&mrStaticMetadata,
MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION, activeArray)) { info.activeArray[0] =
activeArray.p.x; info.activeArray[1] = activeArray.p.y; info.activeArray[2] =
activeArray.s.w; info.activeArray[3] = activeArray.s.h; } else {
                MY_LOGE("sensor:%d, no static info:
MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION", sensorId[i]); continue;
            }

            if (tryGetMetadata<MFLOAT>(&mrStaticMetadata,
MTK_LENS_INFO_AVAILABLE_FOCAL_LENGTHS, focalLengh)) { info.focalLength =
focalLengh; } else { MY_LOGE("sensor:%d, no static info:
MTK_LENS_INFO_AVAILABLE_FOCAL_LENGTHS", sensorId[i]); continue;
            }

            if (!tryGetMetadata<MUINT8>(&mrStaticMetadata,
MTK_SENSOR_INFO_FACING, info.sensorFacing)) { MY_LOGE("sensor:%d, no static
info: MTK_SENSOR_INFO_FACING", sensorId[i]); continue;
            }

            if (tryGetMetadata<MINT32>(&mrStaticMetadata,
MTK_SENSOR_INFO_ORIENTATION, orientation)) { info.sensorTransform = orientation
== 90  ? eTransform_ROT_90 : orientation == 180 ? eTransform_ROT_180 :
orientation == 270 ? eTransform_ROT_270 : eTransform_None; } else {
                MY_LOGE("sensor:%d, no static info:
MTK_SENSOR_INFO_ORIENTATION", sensorId[i]); continue;
            }

            // get sensor physical size
            IMetadata::IEntry entry =
mrStaticMetadata.entryFor(MTK_SENSOR_INFO_PHYSICAL_SIZE); if (entry.count() ==
2) { info.sensorPhysicalSize[0] = entry.itemAt(0, Type2Type<MFLOAT>());
                info.sensorPhysicalSize[1] = entry.itemAt(1,
Type2Type<MFLOAT>());
            }
            else {
                MY_LOGW("sensor:%d, MTK_SENSOR_INFO_PHYSICAL_SIZE size not eq
to 2.", sensorId[i]); continue;
            }

            cameraInfoMap.insert(std::make_pair(sensorId[i], info));
        } else {
            MY_LOGD("no metadata provider, sensor:%d", sensorId[i]);
        }
    }
}*/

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
    PipelineModelISP::ConfigureInfo& OutInfo) {
  FUNC_START;
#define BuildStream(_type_, _pIStreamInfo_)                                   \
  do {                                                                        \
    if (_pIStreamInfo_ != nullptr) {                                          \
      addStream(pPipelineContextBuilder.get(), static_cast<uint32_t>(_type_), \
                _pIStreamInfo_);                                              \
    }                                                                         \
  } while (0)

  // app meta stream
  BuildStream(StreamAttribute::APP_META_USER, OutInfo.pAppMeta_Control);
  BuildStream(StreamAttribute::APP_META_USER, OutInfo.pHalMeta_P2CIn);
  BuildStream(StreamAttribute::APP_META_USER, OutInfo.pAppMeta_P1Result);
  BuildStream(StreamAttribute::APP_META_USER, OutInfo.pAppMeta_P2COut);
  BuildStream(StreamAttribute::APP_META_USER, OutInfo.pAppMeta_JpegOut);
  BuildStream(StreamAttribute::APP_META_USER, OutInfo.pAppMeta_P2PackOut);

  // hal meta stream
  BuildStream(StreamAttribute::HAL_META_USER, OutInfo.pHalMeta_P2COut);

  // hal image stream
  {
    BuildStream(StreamAttribute::HAL_IMAGE_RUNTIME, OutInfo.pHalImage_Jpeg_YUV);
    BuildStream(StreamAttribute::HAL_IMAGE_RUNTIME,
                OutInfo.pHalImage_Thumbnail_YUV);
  }

  // ISP input image stream
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_Imgo_Raw_In);
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_Resized_In);
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_CapYuv_In);
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_QbinRaw_In);
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_Lcso_In);
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_Imgo_Yuv_In);
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_Thumbnail_YUV);

  //  ISP output image stream
  for (const auto& n : OutInfo.pvISPImage_YuvOut) {
    BuildStream(StreamAttribute::APP_IMAGE_USER, n.second);
  }
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_JpegOut);
  for (const auto& n : OutInfo.pvISPImage_RawOut) {
    BuildStream(StreamAttribute::APP_IMAGE_USER, n.second);
  }
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_TuningOut);
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_PostviewOut);
  BuildStream(StreamAttribute::APP_IMAGE_USER, OutInfo.pISPImage_AISegOut);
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
static int buildContextLocked_P2CNode(
    std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
    std::shared_ptr<IPipelineContext> pContext,
    PipelineModelISP::ConfigureInfo& OutInfo,
    int32_t camId,
    std::vector<int32_t>& sensorIds) {
  typedef P2CaptureNode NodeT;

  NodeId_T const nodeId = eNODEID_P2CaptureNode;
  //
  NodeT::InitParams initParam;
  {
    initParam.openId = (MUINT32)sensorIds[0];
    initParam.nodeId = nodeId;
    for (size_t i = 1; i < sensorIds.size(); i++)
      initParam.subOpenIdList.push_back((MUINT32)sensorIds[i]);
    initParam.nodeName = "P2CaptureNode";
    // addCameraInfo(sensorIds, initParam.cameraInfoMap);
    initParam.cameraInfoMap = *(OutInfo.pCameraInfoMap);
    initParam.pNodeCallback = pContext->getNodeCallback();
  }
  if (OutInfo.pHalImage_Jpeg_YUV == nullptr &&
      OutInfo.pvISPImage_YuvOut.size() == 0 &&
      OutInfo.pvISPImage_RawOut.size() == 0) {
    OutInfo.needP2C = false;
    MY_LOGI("No need P2C node");
    return Core_OK;
  }
  if (OutInfo.OnlyUseJpegNode) {
    OutInfo.needP2C = false;
    MY_LOGI("Only use jpegnode, No need P2C node");
    return Core_OK;
  }
  OutInfo.needP2C = true;
  //
  std::set<StreamId_T> oMetaStreams, iMetaStreams, oImageStreams, iImageStreams;
  NodeT::ConfigParams cfgParam;
  {
    add_meta_stream(oMetaStreams, cfgParam.pOutAppMeta,
                    OutInfo.pAppMeta_P2COut);
    add_meta_stream(oMetaStreams, cfgParam.pOutHalMeta,
                    OutInfo.pHalMeta_P2COut);
    add_meta_stream(iMetaStreams, cfgParam.pInAppMeta,
                    OutInfo.pAppMeta_Control);

    add_meta_stream(iMetaStreams, cfgParam.pInAppRetMeta,
                    OutInfo.pAppMeta_P1Result);
    add_meta_stream(iMetaStreams, cfgParam.pInHalMeta, OutInfo.pHalMeta_P2CIn);

    // input image
    if (auto pImgoStreamInfo = OutInfo.pISPImage_Imgo_Raw_In) {
      add_image_stream(iImageStreams, cfgParam.pvInFullRaw, pImgoStreamInfo);
    }
    add_image_stream(iImageStreams, cfgParam.pInResized,
                     OutInfo.pISPImage_Resized_In);

    uint16_t resizedPort = YUV_R1;
    auto resizedPortNum = NSCam::camsys::p1dma::toIndex(resizedPort);
    add_image_stream(iImageStreams, cfgParam.pInResizeds, resizedPortNum,
              OutInfo.pISPImage_Resized_In);
    MY_LOGD("Set preview yuv F0 use port %s directly",
        P1PortSelector_custom::portToString(resizedPort).c_str());

    uint16_t capYuvPort = YUV_R4;
    auto capYuvPortNum = NSCam::camsys::p1dma::toIndex(capYuvPort);
    add_image_stream(iImageStreams, cfgParam.pInResizeds, capYuvPortNum,
              OutInfo.pISPImage_CapYuv_In);
    MY_LOGD("Set capture yuv use port %s directly",
        P1PortSelector_custom::portToString(capYuvPort).c_str());

    add_image_stream(iImageStreams, cfgParam.pvInCamsvQBinRaw,
                     OutInfo.pISPImage_QbinRaw_In);

    add_image_stream(iImageStreams, cfgParam.pInP1SttRaw,
                     OutInfo.pISPImage_Lcso_In);
    //
    add_image_stream(iImageStreams, cfgParam.pInFullYuv,
                     OutInfo.pISPImage_Imgo_Yuv_In);

    // output image
    add_image_stream(oImageStreams, cfgParam.pOutPostView,
            OutInfo.pISPImage_PostviewOut);
    add_image_stream(oImageStreams, cfgParam.pOutAisegMapYuv,
            OutInfo.pISPImage_AISegOut);

    for (const auto& n : OutInfo.pvISPImage_YuvOut) {
      {
        add_image_stream(oImageStreams, cfgParam.pvOutImage, n.second);
      }
    }
    for (const auto& n : OutInfo.pvISPImage_RawOut) {
      {
        add_image_stream(oImageStreams, cfgParam.pvOutRaw, n.second);
      }
    }
    //
    add_image_stream(oImageStreams, cfgParam.pOutJpegYuv,
                     OutInfo.pHalImage_Jpeg_YUV);
    add_image_stream(oImageStreams, cfgParam.pOutThumbnailYuv,
                     OutInfo.pHalImage_Thumbnail_YUV);
    // [Jpeg packed]
  }
  //
  P2Common::Capture::UsageHint p2Usage;
  {
    // p2Usage.mSupportedScenarioFeatures =
    // pCaptureFeatureSetting->supportedScenarioFeatures;
    // p2Usage.mIsSupportedBGPreRelease = isSupportedBGPreRelease;
    p2Usage.mSupportedScenarioFeatures =
        OutInfo.featureInfo.ispCaptureParams.supportedScenarioFeatures;
    p2Usage.mPluginUniqueKey =
        OutInfo.featureInfo.ispCaptureParams.pluginUniqueKey;
    p2Usage.mIsHidlIsp = true;
  }
  cfgParam.mUsageHint = p2Usage;
  //
  auto pNode = makeINodeActor(
      NodeT::createInstance(P2CaptureNode::PASS2_TIMESHARING, p2Usage));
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
static int buildContextLocked_JpegNode(
    std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
    std::shared_ptr<IPipelineContext> pContext,
    PipelineModelISP::ConfigureInfo& OutInfo,
    int32_t camId,
    std::vector<int32_t>& sensorIds) {
  typedef JpegNode NodeT;
  //
  NodeId_T const nodeId = eNODEID_JpegNode;
  //
  NodeT::InitParams initParam;
  {
    initParam.openId = (MUINT32)sensorIds[0];
    initParam.nodeId = nodeId;
    for (size_t i = 1; i < sensorIds.size(); i++)
      initParam.subOpenIdList.push_back((MUINT32)sensorIds[i]);
    initParam.nodeName = "JpegNode";
    // addCameraInfo(sensorIds, initParam.cameraInfoMap);
    initParam.cameraInfoMap = *(OutInfo.pCameraInfoMap);
    initParam.pNodeCallback = pContext->getNodeCallback();
  }
  if (OutInfo.pISPImage_JpegOut == nullptr) {
    OutInfo.needJpeg = false;
    MY_LOGI("No need Jpeg node");
    return Core_OK;
  }
  OutInfo.needJpeg = true;
  NodeT::ConfigParams cfgParam;
  {
    cfgParam.pInAppMeta = OutInfo.pAppMeta_Control;
    if (OutInfo.OnlyUseJpegNode) {
      cfgParam.pInHalMeta_capture = OutInfo.pHalMeta_P2CIn;
    } else {
      cfgParam.pInHalMeta_capture = OutInfo.pHalMeta_P2COut;
    }
    cfgParam.pInHalMeta_streaming = nullptr;
    cfgParam.pOutAppMeta = OutInfo.pAppMeta_JpegOut;
    if (OutInfo.AppYuvDirectJpeg) {
      MY_LOGD("direct user yuv to jpeg");
      cfgParam.pInYuv_Main = OutInfo.pISPImage_Imgo_Yuv_In;
    } else {
      cfgParam.pInYuv_Main = OutInfo.pHalImage_Jpeg_YUV;
    }
    if (OutInfo.OnlyUseJpegNode && (OutInfo.streamID_thumbnail != -1)) {
      MY_LOGD("direct user yuv + thumbnail to jpeg");
      cfgParam.pInYuv_Thumbnail = OutInfo.pISPImage_Thumbnail_YUV;
    } else {
      cfgParam.pInYuv_Thumbnail = OutInfo.pHalImage_Thumbnail_YUV;
    }
    cfgParam.pOutJpeg = OutInfo.pISPImage_JpegOut;
    cfgParam.bIsPreReleaseEnable = false;
  }
  //
  auto pNode = makeINodeActor(NodeT::createInstance());
  pNode->setInitOrder(-1);  // JpegNode
  pNode->setInitTimeout(30000000000);
  pNode->setInitParam(initParam);
  pNode->setConfigParam(&cfgParam);
  //
  std::set<StreamId_T> oMetaStreams, iMetaStreams, oImageStreams, iImageStreams;
  //
  add_stream_to_set(iMetaStreams, cfgParam.pInAppMeta);
  add_stream_to_set(iMetaStreams, cfgParam.pInHalMeta_capture);
  add_stream_to_set(iImageStreams, cfgParam.pInYuv_Main);
  add_stream_to_set(iImageStreams, cfgParam.pInYuv_Thumbnail);
  //
  add_stream_to_set(oMetaStreams, cfgParam.pOutAppMeta);
  add_stream_to_set(oImageStreams, cfgParam.pOutJpeg);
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
    PipelineModelISP::ConfigureInfo& OutInfo,
    int32_t camId,
    std::vector<int32_t>& sensorIds) {
  typedef IspTuningDataPackNode NodeT;
  //
  NodeId_T const nodeId = eNODEID_P2YuvIspTuningDataPackNode;
  //
  NodeT::InitParams initParam;
  {
    initParam.openId = sensorIds[0];
    initParam.nodeId = nodeId;
    initParam.nodeName = "P2YuvIspTuningDataPackNode";
    initParam.pNodeCallback = pContext->getNodeCallback();
  }
  if (OutInfo.pISPImage_TuningOut == nullptr || OutInfo.needP2C == false) {
    OutInfo.needISPPack = false;
    MY_LOGI("No need P2YuvIspTuningDataPackNode node");
    return Core_OK;
  }
  NodeT::ConfigParams cfgParam;
  NodeT::ConfigParams::PackStreamInfo streamInfo;
  {
    cfgParam.sourceType = IspTuningDataPackNode::YuvFromP2;
    streamInfo.pvInAppCtlMetaInfo.push_back(OutInfo.pAppMeta_Control);
    streamInfo.pvInP1AppMetaInfo.push_back(OutInfo.pAppMeta_P1Result);
    streamInfo.pvInP2AppMetaInfo.push_back(OutInfo.pAppMeta_P2COut);
    streamInfo.pvInHalMetaInfo.push_back(OutInfo.pHalMeta_P2COut);
    streamInfo.pvInImgInfo_statistics.push_back(OutInfo.pISPImage_Lcso_In);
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
  std::set<StreamId_T> oMetaStreams, iMetaStreams, oImageStreams, iImageStreams;
  //
  add_stream_to_set(iMetaStreams, OutInfo.pAppMeta_Control);
  add_stream_to_set(iMetaStreams, OutInfo.pAppMeta_P1Result);
  add_stream_to_set(iMetaStreams, OutInfo.pAppMeta_P2COut);
  add_stream_to_set(iMetaStreams, OutInfo.pHalMeta_P2COut);
  add_stream_to_set(iImageStreams, OutInfo.pISPImage_Lcso_In);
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

static auto calcThumbnailYuvSize(MSize const rPicSize,
                                 MSize const rThumbnailsize) -> MSize {
#define align16(x) (((x) + 15) & (~0xF))
  MSize size;
  MUINT32 const val0 = rPicSize.w * rThumbnailsize.h;
  MUINT32 const val1 = rPicSize.h * rThumbnailsize.w;
  if (val0 > val1) {
    size.w = align16(val0 / rPicSize.h);
    size.h = align16(rThumbnailsize.h);
  } else if (val0 < val1) {
    size.w = align16(rThumbnailsize.w);
    size.h = align16(val1 / rPicSize.w);
  } else {
    size = rThumbnailsize;
  }
#undef align16
  MY_LOGD_IF(1, "thumb %dx%d, pic %dx%d -> yuv for thumb %dx%d",
             rThumbnailsize.w, rThumbnailsize.h, rPicSize.w, rPicSize.h, size.w,
             size.h);
  return size;
}

static auto createImageStreamInfo(char const* streamName,
                                  StreamId_T streamId,
                                  MUINT32 streamType,
                                  size_t maxBufNum,
                                  size_t minInitBufNum,
                                  MUINT usageForAllocator,
                                  MINT imgFormat,
                                  MSize const& imgSize,
                                  MUINT32 transform,
                                  int32_t dataSpace)
    -> std::shared_ptr<IImageStreamInfo> {
  IImageStreamInfo::BufPlanes_t bufPlanes;

#define ALIGN(_value_, _align_) (((_value_) + (_align_ - 1)) & ~(_align_ - 1))
  auto w = (size_t)ALIGN(imgSize.w, 16);
  auto h = (size_t)ALIGN(imgSize.h, 16);
  bufPlanes.count = 2;

  if (imgFormat == eImgFmt_YUV_P010) {
    bufPlanes.planes[0].sizeInBytes = (h * w) << 1;
    bufPlanes.planes[0].rowStrideInBytes = w * 2;
    bufPlanes.planes[1].sizeInBytes = (h * w);
    bufPlanes.planes[1].rowStrideInBytes = w * 2;
  } else {
    bufPlanes.planes[0].sizeInBytes = (h * w);
    bufPlanes.planes[0].rowStrideInBytes = w;
    bufPlanes.planes[1].sizeInBytes = ((h >> 1) * w);
    bufPlanes.planes[1].rowStrideInBytes = w;
  }
#undef ALIGN

  auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder();
  MY_LOGF_IF(builder == nullptr, "Bad builder");
  if (streamName != nullptr)
    builder->setStreamName(streamName);
  builder->setStreamId(streamId);
  builder->setStreamType(streamType);
  builder->setMaxBufNum(maxBufNum);
  builder->setMinInitBufNum(minInitBufNum);
  builder->setUsageForAllocator(usageForAllocator);
  builder->setAllocImgFormat(imgFormat);
  builder->setAllocBufPlanes(bufPlanes);
  builder->setImgFormat(imgFormat);
  builder->setBufPlanes(bufPlanes);
  builder->setImgSize(imgSize);
  builder->setBufCount(1);
  builder->setBufStep(0);
  builder->setBufStartOffset(0);
  builder->setTransform(transform);
  builder->setDataSpace(dataSpace);
  auto pStreamInfo = builder->build();

  MY_LOGE_IF(pStreamInfo == nullptr, "new ImageStreamInfo - %s %#" PRIx64,
             streamName, streamId);
  return pStreamInfo;
}

static auto createStreamInfo_Thumbnail_YUV(
    IMetadata* pAppControl,
    const int32_t reqcolorSpace,
    std::shared_ptr<IImageStreamInfo> pConfigMainInfo,
    std::shared_ptr<IImageStreamInfo> pConfigThumbInfo,
    std::shared_ptr<IImageStreamInfo>& pOutThumbInfo) -> int {
  auto const pMetadata = pAppControl;
  auto const pCfgThumbYUV = pConfigThumbInfo;
  auto const pCfgJpegYUV = pConfigMainInfo;
  if (unlikely(!pMetadata || !pConfigMainInfo.get())) {
    MY_LOGE("invlaid input params");
    return Core_NO_INIT;
  }

  IMetadata::IEntry const& entryThumbnailSize =
      pMetadata->entryFor(MTK_JPEG_THUMBNAIL_SIZE);
  MSize thumbnailSize = MSize(176, 128);
  bool useDefault = false;
  if (entryThumbnailSize.isEmpty()) {
    MY_LOGW("Bad thumbnail size, cannot get thumbnail size, use default");
    useDefault = true;
  } else {
    thumbnailSize = entryThumbnailSize.itemAt(0, Type2Type<MSize>());
    if (!thumbnailSize) {
      MY_LOGW("Bad thumbnail size: %dx%d, use default", thumbnailSize.w,
              thumbnailSize.h);
      useDefault = true;
    }
  }
  //
  IMetadata::IEntry const& entryJpegOrientation =
      pMetadata->entryFor(MTK_JPEG_ORIENTATION);
  if (entryJpegOrientation.isEmpty()) {
    MY_LOGW("No tag: MTK_JPEG_ORIENTATION");
  }

  if (useDefault) {
    if ((pCfgJpegYUV->getImgSize().w >= pCfgJpegYUV->getImgSize().h)) {
      thumbnailSize.w = 176;
      thumbnailSize.h = 128;
    } else {
      thumbnailSize.w = 128;
      thumbnailSize.h = 176;
    }
  }
  MY_LOGD_IF(1, "thumbnail size from metadata: %dx%d", thumbnailSize.w,
             thumbnailSize.h);

  //
  MSize const yuvthumbnailsize =
      calcThumbnailYuvSize(pCfgJpegYUV->getImgSize(), thumbnailSize);

  if (useDefault) {
    IMetadata::IEntry Entry1(MTK_JPEG_THUMBNAIL_SIZE);
    Entry1.push_back(yuvthumbnailsize, Type2Type<MSize>());
    if (pMetadata->update(MTK_JPEG_THUMBNAIL_SIZE, Entry1) != Core_OK)
      MY_LOGE("update MTK_JPEG_THUMBNAIL_SIZE fail");
  }
  //
  MINT32 jpegOrientation = 0;
  MUINT32 jpegTransform = 0;
  MSize thunmbSize = yuvthumbnailsize;  // default thumbnail size
  //
  MINT const format = pCfgThumbYUV->getImgFormat();
  IImageStreamInfo::BufPlanes_t bufPlanes;
  switch (format) {
    case eImgFmt_YUY2: {
      bufPlanes.count = 1;
      bufPlanes.planes[0].rowStrideInBytes = (yuvthumbnailsize.w << 1);
      bufPlanes.planes[0].sizeInBytes =
          bufPlanes.planes[0].rowStrideInBytes * yuvthumbnailsize.h;
    } break;
    case eImgFmt_NV21: {
      bufPlanes.count = 2;
      bufPlanes.planes[0].rowStrideInBytes = yuvthumbnailsize.w;
      bufPlanes.planes[0].sizeInBytes =
          bufPlanes.planes[0].rowStrideInBytes * yuvthumbnailsize.h;
      bufPlanes.planes[1].rowStrideInBytes = yuvthumbnailsize.w;
      bufPlanes.planes[1].sizeInBytes =
          bufPlanes.planes[1].rowStrideInBytes * (yuvthumbnailsize.h >> 1);
    } break;
    case eImgFmt_YUV_P010: {
      bufPlanes.count = 2;
      bufPlanes.planes[0].rowStrideInBytes = yuvthumbnailsize.w * 2;
      bufPlanes.planes[0].sizeInBytes =
          (yuvthumbnailsize.h * yuvthumbnailsize.w) << 1;
      bufPlanes.planes[1].rowStrideInBytes = yuvthumbnailsize.w * 2;
      bufPlanes.planes[1].sizeInBytes =
          yuvthumbnailsize.h * yuvthumbnailsize.w;
    } break;
    default:
      MY_LOGE("not supported format: %#x, replace with YUY2 bufPlanes", format);
      bufPlanes.count = 1;
      bufPlanes.planes[0].rowStrideInBytes = (yuvthumbnailsize.w << 1);
      bufPlanes.planes[0].sizeInBytes =
      bufPlanes.planes[0].rowStrideInBytes * yuvthumbnailsize.h;
      break;
  }
  //
  ImageBufferInfo imageBufferInfo;
  imageBufferInfo.bufStep = 0;
  imageBufferInfo.bufPlanes = bufPlanes;
  imageBufferInfo.imgFormat = format;
  imageBufferInfo.imgWidth = thunmbSize.w;
  imageBufferInfo.imgHeight = thunmbSize.h;

  auto builder =
      NSCam::v3::Utils::makeImageStreamInfoBuilder(pCfgThumbYUV.get());
  MY_LOGF_IF(builder == nullptr, "Bad builder");
  builder->setAllocImgFormat(format);
  builder->setAllocBufPlanes(bufPlanes);
  builder->setImageBufferInfo(imageBufferInfo);
  builder->setTransform(jpegTransform);
  builder->setDataSpace(reqcolorSpace);
  auto pStreamInfo = builder->build();

  if (unlikely(!pStreamInfo.get())) {
    MY_LOGE("fail to new thumbnail ImageStreamInfo: %s %#" PRIx64,
            pCfgThumbYUV->getStreamName(), pCfgThumbYUV->getStreamId());
    return Core_NO_MEMORY;
  }

  pOutThumbInfo = pStreamInfo;

  MY_LOGD_IF(1,
             "streamId:%#" PRIx64
             " name(%s) req(%p) cfg(%p) mainjpegsize:%dx%d "
             "yuvthumbnailsize:%dx%d jpegOrientation:%d",
             pStreamInfo->getStreamId(), pStreamInfo->getStreamName(),
             pStreamInfo.get(), pCfgThumbYUV.get(), pCfgJpegYUV->getImgSize().w,
             pCfgJpegYUV->getImgSize().h, thunmbSize.w, thunmbSize.h,
             jpegOrientation);

  return Core_OK;
}

static auto createRotationStreamInfo_Main_YUV(
    IMetadata* pAppControl,
    const int32_t reqColorSpace,
    std::shared_ptr<IImageStreamInfo> pConfigMainInfo,
    std::shared_ptr<IImageStreamInfo>& pOutMainInfo) -> int {
  auto const pMetadata = pAppControl;
  auto const pCfgMainYUV = pConfigMainInfo;
  if (unlikely(!pMetadata || !pCfgMainYUV.get())) {
    MY_LOGE("invlaid input params");
    return Core_NO_INIT;
  }

  IMetadata::IEntry const& entryJpegOrientation =
      pMetadata->entryFor(MTK_JPEG_ORIENTATION);
  if (entryJpegOrientation.isEmpty()) {
    MY_LOGW("No tag: MTK_JPEG_ORIENTATION");
    return -EINVAL;
  }

  int32_t jpegFlip = 0;
  IMetadata::IEntry const& entryJpegFlip =
      pMetadata->entryFor(MTK_CONTROL_CAPTURE_JPEG_FLIP_MODE);
  if (entryJpegFlip.isEmpty()) {
    MY_LOGD("No tag: MTK_CONTROL_CAPTURE_JPEG_FLIP_MODE");
  } else {
    jpegFlip = entryJpegFlip.itemAt(0, Type2Type<MINT32>());
  }

  int32_t jpegFlipProp = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.isphidl.Jpeg.flip", 0);

  int32_t const jpegOrientation =
      entryJpegOrientation.itemAt(0, Type2Type<MINT32>());
  uint32_t reqTransform = 0;

  if (jpegFlip || jpegFlipProp) {
    if (0 == jpegOrientation)
      reqTransform = eTransform_FLIP_H;
    else if (90 == jpegOrientation)
      reqTransform = eTransform_ROT_90 | eTransform_FLIP_V;
    else if (180 == jpegOrientation)
      reqTransform = eTransform_FLIP_V;
    else if (270 == jpegOrientation)
      reqTransform = eTransform_ROT_90 | eTransform_FLIP_H;
    else
      MY_LOGW("Invalid Jpeg Orientation value: %d", jpegOrientation);
  } else {
    if (0 == jpegOrientation)
      reqTransform = 0;
    else if (90 == jpegOrientation)
      reqTransform = eTransform_ROT_90;
    else if (180 == jpegOrientation)
      reqTransform = eTransform_ROT_180;
    else if (270 == jpegOrientation)
      reqTransform = eTransform_ROT_270;
    else
      MY_LOGW("Invalid Jpeg Orientation value: %d", jpegOrientation);
  }

  uint32_t const cfgTransform = pCfgMainYUV->getTransform();
  int32_t colorSpace = pCfgMainYUV->getDataSpace();
  MY_LOGD_IF(1,
             "Jpeg orientation metadata: %d degrees; transform request(%d) & "
             "config(%d) & flip(%d)"
             "configColorSpace(%d), requestColorSpace(%d)",
             jpegOrientation, reqTransform, cfgTransform, jpegFlip,
             colorSpace, reqColorSpace);
  if (reqTransform == cfgTransform && reqColorSpace == colorSpace) {
    pOutMainInfo = nullptr;
    return Core_OK;
  }

  MSize size, cfgSize(pCfgMainYUV->getImgSize().w, pCfgMainYUV->getImgSize().h);
  if (reqTransform & eTransform_ROT_90) {
    size.w = std::min(cfgSize.w, cfgSize.h);
    size.h = std::max(cfgSize.w, cfgSize.h);
  } else {
    size = cfgSize;
  }

  std::shared_ptr<IImageStreamInfo> pStreamInfo = createImageStreamInfo(
      pCfgMainYUV->getStreamName(), pCfgMainYUV->getStreamId(),
      pCfgMainYUV->getStreamType(), pCfgMainYUV->getMaxBufNum(),
      pCfgMainYUV->getMinInitBufNum(), pCfgMainYUV->getUsageForAllocator(),
      pCfgMainYUV->getImgFormat(), size, reqTransform, reqColorSpace);
  if (unlikely(!pStreamInfo.get())) {
    MY_LOGE("fail to new ImageStreamInfo: %s %#" PRIx64,
            pCfgMainYUV->getStreamName(), pCfgMainYUV->getStreamId());
    return Core_NO_MEMORY;
  }

  pOutMainInfo = pStreamInfo;

  MY_LOGD_IF(1,
             "streamId:%#" PRIx64
             " name(%s) req(%p) cfg(%p) yuvsize(%dx%d) jpegOrientation(%d)",
             pStreamInfo->getStreamId(), pStreamInfo->getStreamName(),
             pStreamInfo.get(), pCfgMainYUV.get(), pStreamInfo->getImgSize().w,
             pStreamInfo->getImgSize().h, jpegOrientation);

  return Core_OK;
}

/******************************************************************************
 *
 ******************************************************************************/
auto IISPPipelineModel::createInstance(int32_t id,
                                       int32_t camId,
                                       std::vector<int32_t>& sensorIds)
    -> std::shared_ptr<IISPPipelineModel> {
  PipelineModelISP::ModelCreationParams Params;
  Params.id = id;
  Params.camId = camId;
  Params.sensorIds = sensorIds;
  Params.errorPrinter = std::make_shared<EventLogPrinter>(15, 25);
  auto pPipeline = std::make_shared<PipelineModelISP>(Params);
  if (unlikely(!pPipeline.get())) {
    MY_LOGE("create pipelinemodel instance fail");
    return nullptr;
  }

  return pPipeline;
}

/******************************************************************************
 *
 ******************************************************************************/
PipelineModelISP::PipelineModelISP(
    ModelCreationParams const& creationParams __unused)
    : mErrorPrinter(creationParams.errorPrinter),
      mLogLevel(0),
      mModelName(),
      mModel(creationParams.id),
      mCamId(creationParams.camId) {
  mSensorIds = creationParams.sensorIds;
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log", 0);
  if (mLogLevel == 0) {
    mLogLevel = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.log.pipelinemodel", 0);
  }
  if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
    builder->setStreamName("Meta:App:EarlyCallback");
    builder->setStreamId(eSTREAMID_META_APP_DYNAMIC_CALLBACK);
    builder->setStreamType(eSTREAMTYPE_META_OUT);
    mpMetaStreamInfo = builder->build();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::dumpState(IPrinter& printer __unused,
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
auto PipelineModelISP::open(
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

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::configure(
    std::shared_ptr<UserConfigurationParams> const& params) -> int {
  int err = Core_OK;
  MY_LOGD("+");
  {
    std::lock_guard<std::timed_mutex> _l(mLock);

    {
      CreationParams featureParams;
      featureParams.sessionParams = &params->sessionParams;
      featureParams.openId = mCamId;
      featureParams.sensorId = mSensorIds;
      mpFeaturePolicy = createFeatureSettingPolicyInstance_ISP(featureParams);
      ConfigurationInputParams input;
      input.pipelineUniqueKey = (int32_t)((MINTPTR)this);
      mpFeaturePolicy->evaluateConfiguration(&mConfigureInfo.featureInfo,
                                             &input);
    }
    mCurrentPipelineContext = nullptr;
    auto pPipelineContextBuilder = IPipelineContextBuilder::make();
    MY_LOGF_IF(pPipelineContextBuilder == nullptr,
               "Bad IPipelineContextBuilder");

    auto pPipelineContext =
        pPipelineContextBuilder->makePipelineContext(mModelName);
    if (!pPipelineContextBuilder->setPipelineContext(pPipelineContext)) {
      MY_LOGE("IPipelineContextBuilder::setPipelineContext");
      return Core_UNKNOWN_ERROR;
    }

    pPipelineContext->beginConfigure();
    RETURN_IF_ERROR(parseConfigureParams(params),
                    "parse configure params failed");
    RETURN_IF_ERROR(
        buildISPStreams(params, pPipelineContextBuilder, pPipelineContext),
        "create ISP streams failed");
    RETURN_IF_ERROR(buildISPNodes(pPipelineContextBuilder, pPipelineContext),
                    "build ISP nodes failed");
    RETURN_IF_ERROR(buildISPPipeline(pPipelineContextBuilder, pPipelineContext),
                    "build ISP pipeline failed");
    RETURN_IF_ERROR(
      buildContextLocked_Streams(pPipelineContextBuilder, pPipelineContext,
        mConfigureInfo),
      "build ISP streams failed");
    RETURN_IF_ERROR(pPipelineContext->setPipelineCallback(shared_from_this()),
                    "setPipelineCallback failed");
    RETURN_IF_ERROR(pPipelineContext->endConfigure(1, 0),
                    "endConfigure failed");
    mCurrentPipelineContext = pPipelineContext;
  }
  MY_LOGD("- err:%d", err);
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::close() -> void {
  MY_LOGD1("+");
  {
    std::lock_guard<std::timed_mutex> _l(mLock);

    NSCam::Utils::CamProfile profile(__FUNCTION__, mModelName.c_str());

    MY_LOGD1("destroying pipeline context");
    mCurrentPipelineContext = nullptr;

    mModelName.clear();
  }
  MY_LOGD1("-");
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::submitRequest(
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
      err = Core_DEAD_OBJECT;
    } else {
      std::shared_ptr<IPipelineFrame> pPipelineFrame;
      int32_t count = requests.size();
      int32_t index = 0;
      for (auto const& req : requests) {
        RETURN_IF_ERROR(
            buildISPPipelineFrame(req, pContext, pPipelineFrame, count, index),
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
auto PipelineModelISP::beginFlush() -> int {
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
      err = Core_DEAD_OBJECT;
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
auto PipelineModelISP::endFlush() -> void {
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
      err = Core_DEAD_OBJECT;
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
auto PipelineModelISP::queryFeature(
    IMetadata const* pInMeta,
    std::vector<std::shared_ptr<IMetadata>>& outSetting) -> void {
  int err = Core_OK;
  MY_LOGD1("+");
  if (mpFeaturePolicy) {
    RecommendedParams params;
    params.pRequest_AppMetadata = pInMeta;
    mpFeaturePolicy->queryRecommendedSetting(&params);
    outSetting = params.framesSetting;
  }

  MY_LOGD1("-");
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::onPipelineFrameDestroy(PipelineFrameDestroy&& arg)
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
    UserOnFrameUpdated params;
    params.requestNo = arg.requestNo;
    params.bFrameEnd = true;
    pCallback->onFrameUpdated(params);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::onResult(Result&& result) -> void {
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

    pCallback->onFrameUpdated(params);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::onResultMetadataAvailable(
  ResultMetadataAvailable&& arg) -> void {
  auto frame = arg.frame;
  MY_LOGF_IF(!frame, "Bad IPipelineFrame");

  std::shared_ptr<IISPPipelineModelCallback> pCallback;
  pCallback = mCallback.lock();
  if (!pCallback) {
    MY_LOGE("Fail to lock IRequestCallback");
    return;
  }
  if (!mpMetaStreamInfo) {
    MY_LOGE("early meta info is nullptr");
    return;
  }
  {
    CAM_TRACE_CALL();
    UserOnFrameUpdated params;
    auto pMetaBuffer = NSCam::v3::Utils::makeHalMetaStreamBuffer(
      NSCam::v3::Utils::MakeHalMetaStreamBuffer{
        .pStreamInfo = mpMetaStreamInfo,
        .metadata = arg.resultMetadata,
      });
    params.requestNo = frame->getRequestNo();
    params.userId = arg.nodeId;
    params.bFrameEnd = false;
    params.timestampStartOfFrame = 0;
    params.vOutMeta.push_back(pMetaBuffer);

    pCallback->onFrameUpdated(params);
  }
}


// internal APIs
/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::parseConfigureParams(
    std::shared_ptr<UserConfigurationParams> const& params) -> int {
  mConfigureInfo.pCameraInfoMap = params->pCameraInfoMap;
  IMetadata::IEntry const& entryDirectJpeg =
      params->sessionParams.entryFor(MTK_CONFIGURE_ISP_YUV_DIRECT_JPEG);
  if (entryDirectJpeg.isEmpty()) {
    MY_LOGD("Didn't set yuv direct jpeg flag");
  } else {
    mConfigureInfo.AppYuvDirectJpeg =
        ((entryDirectJpeg.itemAt(0, Type2Type<MINT32>())) & 0x01) != 0;
    MY_LOGD("App set yuv direct jpeg flag(%d)",
            mConfigureInfo.AppYuvDirectJpeg);
    mConfigureInfo.WithoutThumbnail =
        ((entryDirectJpeg.itemAt(0, Type2Type<MINT32>())) & 0x02) != 0;
    MY_LOGD("App set yuv to jpeg without thumbnail flag(%d)",
            mConfigureInfo.WithoutThumbnail);
    mConfigureInfo.OnlyUseJpegNode =
        mConfigureInfo.AppYuvDirectJpeg && mConfigureInfo.WithoutThumbnail;
    MY_LOGD("App set yuv direct jpeg and only use jpeg node(%d)",
            mConfigureInfo.OnlyUseJpegNode);
  }

#define CheckUsage(_ID_, _Usage_, _mConfigureInfo_)                           \
  do {                                                                        \
      if (_Usage_ == MTK_POSTPROCDEV_CAPTURE_STREAM_USAGE_THUMBNAIL_INPUT) {  \
        _mConfigureInfo_.streamID_thumbnail = _ID_;                           \
      } else if (_Usage_ ==                                                   \
                  MTK_POSTPROCDEV_CAPTURE_STREAM_USAGE_YUV_BSS_INPUT) {       \
        _mConfigureInfo_.streamID_BSSyuv = _ID_;                              \
      } else if (_Usage_ ==                                                   \
                  MTK_POSTPROCDEV_CAPTURE_STREAM_USAGE_YUV_R3_INPUT) {        \
        _mConfigureInfo_.streamID_CapYuv = _ID_;                              \
      } else if (_Usage_ ==                                                   \
                  MTK_POSTPROCDEV_CAPTURE_STREAM_USAGE_QBINRAW_INPUT) {       \
        _mConfigureInfo_.streamID_QbinRaw = _ID_;                             \
      } else if (_Usage_ ==                                                   \
                  MTK_POSTPROCDEV_CAPTURE_STREAM_USAGE_POSTVIEW_OUTPUT) {     \
        _mConfigureInfo_.streamID_Postview = _ID_;                            \
      }  else if (_Usage_ ==                                                  \
                  MTK_POSTPROCDEV_CAPTURE_STREAM_USAGE_AISEGMAP_OUTPUT) {     \
        _mConfigureInfo_.streamID_AISeg = _ID_;                               \
      }                                                                       \
  } while (0)

  IMetadata::IEntry const& entryUsageMap =
    params->sessionParams.entryFor(MTK_POSTPROCDEV_CAPTURE_STREAM_USAGE_MAP);
  if (entryUsageMap.isEmpty()) {
    MY_LOGD("Didn't set capture usage map");
  } else {
    for (int i = 0; i < entryUsageMap.count(); i+=2) {
      auto streamID = entryUsageMap.itemAt(i, Type2Type<MINT64>());
      auto usage = entryUsageMap.itemAt(i+1, Type2Type<MINT64>());
      CheckUsage(streamID, usage, mConfigureInfo);
    }

    if (mConfigureInfo.OnlyUseJpegNode == false &&
        mConfigureInfo.streamID_thumbnail != -1) {
      MY_LOGE("Input thumbnail yuv is valid when OnlyUseJpegNode");
      return Not_OK;
    }
    MY_LOGD("usage map: thumbnail(0x%llX), BSSyuv(0x%llX), "
            "CapYuv(0x%llX), QbinRaw(0x%llX), postview(0x%llx), AISeg(0x%llx)",
            mConfigureInfo.streamID_thumbnail, mConfigureInfo.streamID_BSSyuv,
            mConfigureInfo.streamID_CapYuv, mConfigureInfo.streamID_QbinRaw,
            mConfigureInfo.streamID_Postview, mConfigureInfo.streamID_AISeg);
  }

  return Core_OK;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::buildISPStreams(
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
    if (!pFrameBufferManager) return Core_DEAD_OBJECT;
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
#define SET_IMAGESTREAM(_id_, _s_)                  \
  do {                                              \
    auto stream = params->vImageStreams.find(_id_); \
    if (stream != params->vImageStreams.end()) {    \
      _s_ = stream->second;                         \
    }                                               \
  } while (0)
  SET_METASTREAM(eSTREAMID_META_APP_CONTROL, mConfigureInfo.pAppMeta_Control);
  SET_METASTREAM(eSTREAMID_META_APP_DYNAMIC_01,
                 mConfigureInfo.pAppMeta_P1Result);
  SET_METASTREAM(eSTREAMID_META_PIPE_DYNAMIC_01, mConfigureInfo.pHalMeta_P2CIn);

  if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
    builder->setStreamName("ISP:App:Meta:DynamicP2Cap");
    builder->setStreamId(eSTREAMID_META_APP_DYNAMIC_02_CAP);
    builder->setStreamType(eSTREAMTYPE_META_OUT);
    mConfigureInfo.pAppMeta_P2COut = builder->build();
  }
  if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
    builder->setStreamName("ISP:Hal:Meta:P2C:Dynamic");
    builder->setStreamId(eSTREAMID_META_PIPE_DYNAMIC_02_CAP);
    builder->setStreamType(eSTREAMTYPE_META_INOUT);
    mConfigureInfo.pHalMeta_P2COut = builder->build();
  }
  if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
    builder->setStreamName("ISP:App:Meta:Jpeg");
    builder->setStreamId(eSTREAMID_META_APP_DYNAMIC_JPEG);
    builder->setStreamType(eSTREAMTYPE_META_OUT);
    mConfigureInfo.pAppMeta_JpegOut = builder->build();
  }
  if (auto builder = NSCam::v3::Utils::makeMetaStreamInfoBuilder()) {
    builder->setStreamName("ISP:App:Meta:P2Pack");
    builder->setStreamId(eSTREAMID_META_APP_DYNAMIC_P2ISPPack);
    builder->setStreamType(eSTREAMTYPE_META_OUT);
    mConfigureInfo.pAppMeta_P2PackOut = builder->build();
  }

  SET_IMAGESTREAM(eSTREAMID_IMAGE_ISP_DEVICE_OUTPUT_TUNING,
                  mConfigureInfo.pISPImage_TuningOut);

  parseOutputStreamInfo(params, mConfigureInfo);

  if (mConfigureInfo.pISPImage_JpegOut != nullptr) {
#define ALIGN(_value_, _align_) (((_value_) + (_align_ - 1)) & ~(_align_ - 1))
    // create jpeg/thumbnail hal stream info
    MUINT32 jpegNum =
      static_cast<MUINT32>(::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.isphidl.default.jpegnum", 6));

    int32_t jpegYuvDataSpace = mcam::Dataspace::V0_JFIF;
    int32_t thumbnailDataSpace = mcam::Dataspace::V0_JFIF;
    MINT jpegYuvFormat = eImgFmt_NV21;
    MINT thumbnailFormat = eImgFmt_NV21;
    MINT const jpegOutFormat =
                   mConfigureInfo.pISPImage_JpegOut->getImgFormat();
    if (mConfigureInfo.pISPImage_Imgo_Yuv_In != nullptr) {
      if (jpegOutFormat == eImgFmt_HEIF) {
        jpegYuvFormat = mConfigureInfo.pISPImage_Imgo_Yuv_In->getImgFormat();
      }
      if (jpegOutFormat == eImgFmt_JPEGR) {
        if (mConfigureInfo.pISPImage_Imgo_Yuv_In->getImgFormat() !=
            eImgFmt_YUV_P010) {
          MY_LOGE("JPEGR get unexpect yuv in fmt %d",
                  mConfigureInfo.pISPImage_Imgo_Yuv_In->getImgFormat());
        }
        jpegYuvFormat = eImgFmt_YUV_P010;
        thumbnailFormat = eImgFmt_YUV_P010;
      }
    }
    if (mConfigureInfo.pISPImage_Imgo_Yuv_In != nullptr) {
      auto yuvInDataSpace = mConfigureInfo.pISPImage_Imgo_Yuv_In->
        getDataSpace();
      if (jpegOutFormat == eImgFmt_JPEGR &&
          yuvInDataSpace != mcam::Dataspace::BT2020_ITU_HLG) {
        MY_LOGE("JPEGR get unexpect yuv in dataspace %d", yuvInDataSpace);
      }
      int32_t standard = (yuvInDataSpace & static_cast<int32_t>(
        mcam::Dataspace::STANDARD_MASK));
      if ((standard ==
          static_cast<int32_t>(mcam::Dataspace::STANDARD_BT2020)) ||
          (standard ==
          static_cast<int32_t>(mcam::Dataspace::STANDARD_DCI_P3))) {
        jpegYuvDataSpace = yuvInDataSpace;
        thumbnailDataSpace = yuvInDataSpace;
      }
    }
    // Jpeg YUV
    {
      MSize const& size = mConfigureInfo.pISPImage_JpegOut->getImgSize();

      MUINT const usage = 0;
      IImageStreamInfo::BufPlanes_t bufPlanes;
      auto w = (size_t)ALIGN(size.w, 16);
      auto h = (size_t)ALIGN(size.h, 16);
      bufPlanes.count = 2;

      if (jpegYuvFormat == eImgFmt_NV21) {
        bufPlanes.planes[0].sizeInBytes = (h * w);
        bufPlanes.planes[0].rowStrideInBytes = w;
        bufPlanes.planes[1].sizeInBytes = ((h >> 1) * w);
        bufPlanes.planes[1].rowStrideInBytes = w;
      } else if (jpegYuvFormat == eImgFmt_YUV_P010) {
        bufPlanes.planes[0].sizeInBytes = (h * w) << 1;
        bufPlanes.planes[0].rowStrideInBytes = w * 2;
        bufPlanes.planes[1].sizeInBytes = (h * w);
        bufPlanes.planes[1].rowStrideInBytes = w * 2;
      } else {
        MY_LOGE("Not support jpeg yuv format %d !", jpegYuvFormat);
      }

      auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder();
      MY_LOGF_IF(builder == nullptr, "Bad builder");
      builder->setStreamName("ISPHIDL:Image:YuvJpeg");
      builder->setStreamId(eSTREAMID_IMAGE_PIPE_YUV_JPEG_00);
      builder->setStreamType(eSTREAMTYPE_IMAGE_INOUT);
      builder->setMaxBufNum(jpegNum);
      builder->setMinInitBufNum(0);
      builder->setUsageForAllocator(usage);
      builder->setAllocImgFormat(jpegYuvFormat);
      builder->setAllocBufPlanes(bufPlanes);
      builder->setImgFormat(jpegYuvFormat);
      builder->setBufPlanes(bufPlanes);
      builder->setImgSize(size);
      builder->setBufCount(1);
      builder->setBufStep(0);
      builder->setBufStartOffset(0);
      builder->setDataSpace(jpegYuvDataSpace);
      mConfigureInfo.pHalImage_Jpeg_YUV = builder->build();
    }
    // Thumbnail YUV
    {
      MSize size(-1L, -1L);  // unknown now
      MUINT const usage = 0;
      IImageStreamInfo::BufPlanes_t bufPlanes;
      /*if (mConfigureInfo.AppYuvDirectJpeg)
      {
          size =
      calcThumbnailYuvSize(mConfigureInfo.pISPImage_JpegOut->getImgSize(),
      MSize(320, 240));
      }*/
      auto w = (size_t)(size.w << 1);
      auto h = (size_t)size.h;
      bufPlanes.count = 1;
      bufPlanes.planes[0].sizeInBytes = (h * w);
      bufPlanes.planes[0].rowStrideInBytes = w;

      auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder();
      MY_LOGF_IF(builder == nullptr, "Bad builder");
      builder->setStreamName("ISPHIDL:Image:YuvThumbnail");
      builder->setStreamId(eSTREAMID_IMAGE_PIPE_YUV_THUMBNAIL_00);
      builder->setStreamType(eSTREAMTYPE_IMAGE_INOUT);
      builder->setMaxBufNum(jpegNum);
      builder->setMinInitBufNum(0);
      builder->setUsageForAllocator(usage);
      builder->setAllocImgFormat(thumbnailFormat);
      builder->setAllocBufPlanes(bufPlanes);
      builder->setImgFormat(thumbnailFormat);
      builder->setBufPlanes(bufPlanes);
      builder->setImgSize(size);
      builder->setBufCount(1);
      builder->setBufStep(0);
      builder->setBufStartOffset(0);
      builder->setBufStep({0});
      builder->setDataSpace(thumbnailDataSpace);
      mConfigureInfo.pHalImage_Thumbnail_YUV = builder->build();
    }
  }

  // err = buildContextLocked_Streams(pPipelineContextBuilder, pContext,
  //                                 mConfigureInfo);

  MY_LOGD("- err:%d", err);
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::buildISPNodes(
    std::shared_ptr<IPipelineContextBuilder> pPipelineContextBuilder,
    std::shared_ptr<IPipelineContext> pContext) -> int {
  int err = Core_OK;
  MY_LOGD("+");
  RETURN_IF_ERROR(
      buildContextLocked_P2CNode(pPipelineContextBuilder, pContext,
                                 mConfigureInfo, mCamId, mSensorIds),
      "build p2c failed");
  RETURN_IF_ERROR(
      buildContextLocked_JpegNode(pPipelineContextBuilder, pContext,
                                  mConfigureInfo, mCamId, mSensorIds),
      "build jpeg failed");
  RETURN_IF_ERROR(buildContextLocked_P2IspTuningDataPackNode(
                      pPipelineContextBuilder, pContext, mConfigureInfo, mCamId,
                      mSensorIds),
                  "build ISPPack failed");

  MY_LOGD("- err:%d", err);
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto PipelineModelISP::buildISPPipeline(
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

  MY_LOGD("needP2C[%d], needJpeg[%d]", mConfigureInfo.needP2C,
          mConfigureInfo.needJpeg);

  if (mConfigureInfo.needP2C) {
    roots.emplace(eNODEID_P2CaptureNode);
    mConfigureInfo.rootNode = eNODEID_P2CaptureNode;
  } else if (mConfigureInfo.needJpeg) {
    roots.emplace(eNODEID_JpegNode);
    mConfigureInfo.rootNode = eNODEID_JpegNode;
  }

  if (mConfigureInfo.needP2C && mConfigureInfo.needJpeg) {
    edges.push_back({eNODEID_P2CaptureNode, eNODEID_JpegNode});
  }
  if (mConfigureInfo.needP2C && mConfigureInfo.needISPPack) {
    MY_LOGD("set edge : P2C -> ISPTuningDataPack");
    edges.push_back(
        {eNODEID_P2CaptureNode, eNODEID_P2YuvIspTuningDataPackNode});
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
auto PipelineModelISP::buildISPPipelineFrame(
    std::shared_ptr<UserRequestParams> const& request,
    std::shared_ptr<IPipelineContext> pContext,
    std::shared_ptr<IPipelineFrame>& pFrame,
    int32_t frameCount,
    int32_t frameIndex) -> int {
  int err = Core_OK;
  MY_LOGD("+");
  auto FrameBuilder = IFrameBuilder::make();
  IOMap P2CImageMap;
  IOMap P2CMetaMap;
  IOMap JpegImageMap;
  IOMap JpegMetaMap;
  IOMap ISPPackImageMap;
  IOMap ISPPackMetaMap;
  bool needP2C = true;
  bool needJpeg = false;
  bool needISPPack = false;
  NodeId_T rootNode = eNODEID_P2CaptureNode;
  IMetadata* pAppMetaControl = nullptr;
  std::shared_ptr<IMetaStreamBuffer> pAppMetaBuffer = nullptr;
  IMetadata* pAppMetaResult = nullptr;
  std::shared_ptr<IMetaStreamBuffer> pAppResultBuffer = nullptr;
  IMetadata* pHalMetaControl = nullptr;
  std::shared_ptr<IMetaStreamBuffer> pHalMetaBuffer = nullptr;
  std::shared_ptr<IImageStreamInfo> pMainJpegYuv = nullptr;
  std::shared_ptr<IImageStreamInfo> pThumbnailYuv = nullptr;
  RequestParams featureParams;
  std::shared_ptr<IImageStreamBuffer> pRawInputBuffer = nullptr;
  int32_t uniKey = 0, nddRequestNo = 0, nddFrameNo = 0;
  int32_t captureColorSpace = mcam::Dataspace::V0_JFIF;

  featureParams.requestNo = request->requestNo;
  featureParams.frameCount = frameCount;
  featureParams.frameIndex = frameIndex;

  // store FD information data to FDContainer(ISP)
  if (request->pFDData != nullptr && request->pFDData->size() != 0) {
    auto fdWriter = IFDContainer::createInstance(
        LOG_TAG, IFDContainer::eFDContainer_ISP_Opt_Write);
    auto fddata = fdWriter->editLock(request->FDDataTimestamp);
    MY_LOGD("store to fd isp container, key(%lld), size = (%" PRIu64 ")",
            request->FDDataTimestamp, request->pFDData->size());
    if (fddata != NULL) {
      MY_LOGD("size of MtkCameraFaceMetadata = (%" PRIu64 ")",
              sizeof(MtkCameraFaceMetadata));
      auto copyRet = memcpy(&(fddata->facedata), request->pFDData->data(),
             sizeof(MtkCameraFaceMetadata));
      fddata->sensorId = mSensorIds[0];
      fdWriter->editUnlock(fddata);
    } else {
      MY_LOGW("get container FD buffer null");
    }
  }
  if (mConfigureInfo.OnlyUseJpegNode == true) {
    needP2C = false;
    rootNode = eNODEID_JpegNode;
  }

  for (const auto& buffer : request->vIImageBuffers) {
    auto addP2CImageInAndSetBuffer = [&] () {
      P2CImageMap.in.emplace(buffer.first);
      FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
    };
    #define IS_STREAM(_id_, _pinfo_) \
            (_pinfo_ != nullptr && _id_ == _pinfo_->getStreamId())

    if (IS_STREAM(buffer.first, mConfigureInfo.pISPImage_Imgo_Raw_In)) {
      addP2CImageInAndSetBuffer();
      if (eImgFmt_CAMERA_OPAQUE ==
          mConfigureInfo.pISPImage_Imgo_Raw_In->getImgFormat()) {
        featureParams.pAppImage_Input_Priv =
            mConfigureInfo.pISPImage_Imgo_Raw_In;
        pRawInputBuffer = buffer.second;
      } else {
        pRawInputBuffer = buffer.second;
        auto builder =
          NSCam::v3::Utils::makeImageStreamInfoBuilder(
            (pRawInputBuffer->getStreamInfo()).get());
        if (builder != nullptr) {
          featureParams.pAppImage_Input_RAW16 = builder->build();
        }
      }
    } else if (IS_STREAM(buffer.first, mConfigureInfo.pISPImage_Imgo_Yuv_In)) {
      if (mConfigureInfo.OnlyUseJpegNode) {
        MY_LOGD("direct user yuv to jpeg, set app yuv in");
        JpegImageMap.in.emplace(buffer.first);
        FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
        featureParams.onlyUseJpeg  = true;
      } else if (mConfigureInfo.AppYuvDirectJpeg) {
        MY_LOGD("direct user yuv to jpeg and P2C, set app yuv in");
        JpegImageMap.in.emplace(buffer.first);
        addP2CImageInAndSetBuffer();
        featureParams.pAppImage_Input_Yuv =
          mConfigureInfo.pISPImage_Imgo_Yuv_In;
      } else {
        addP2CImageInAndSetBuffer();
        featureParams.pAppImage_Input_Yuv =
          mConfigureInfo.pISPImage_Imgo_Yuv_In;
      }
    } else if (IS_STREAM(buffer.first,
                         mConfigureInfo.pISPImage_Thumbnail_YUV)) {
      if (mConfigureInfo.OnlyUseJpegNode) {
        MY_LOGD("direct user yuv + thumbnail to jpeg, set thumbnail yuv in");
        JpegImageMap.in.emplace(buffer.first);
      } else {
        MY_LOGE("Input thumbnail yuv is only valid when AppYuvDirectJpeg");
      }
      FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
    } else if (IS_STREAM(buffer.first, mConfigureInfo.pISPImage_Resized_In)) {
      if (rootNode == eNODEID_P2CaptureNode) {
        addP2CImageInAndSetBuffer();
      }
    } else if (IS_STREAM(buffer.first, mConfigureInfo.pISPImage_CapYuv_In)) {
      if (rootNode == eNODEID_P2CaptureNode) {
        addP2CImageInAndSetBuffer();
        MY_LOGD("set capYuv to P2C iomap");
      }
    } else if (IS_STREAM(buffer.first, mConfigureInfo.pISPImage_QbinRaw_In)) {
      if (rootNode == eNODEID_P2CaptureNode) {
        addP2CImageInAndSetBuffer();
        MY_LOGD("set QbinRaw to P2C iomap");
      }
    } else if (IS_STREAM(buffer.first, mConfigureInfo.pISPImage_Lcso_In)) {
      if (rootNode == eNODEID_P2CaptureNode) {
        addP2CImageInAndSetBuffer();
        ISPPackImageMap.in.emplace(buffer.first);
      }
    } else {
      MY_LOGW("unsupport input buffer id(%#" PRIx64 ")", buffer.first);
    }
  }

  for (const auto& buffer : request->vOImageBuffers) {
    if (buffer.first == eSTREAMID_IMAGE_ISP_DEVICE_OUTPUT_TUNING ||
      IS_STREAM(buffer.first, mConfigureInfo.pISPImage_TuningOut)) {
      if (rootNode == eNODEID_P2CaptureNode) {
        needISPPack = true;
        ISPPackImageMap.out.emplace(buffer.first);
        FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
      }
    } else if (IS_STREAM(buffer.first, mConfigureInfo.pISPImage_PostviewOut)) {
        if (rootNode == eNODEID_P2CaptureNode) {
          P2CImageMap.out.emplace(buffer.first);
          FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
        }
    } else if (IS_STREAM(buffer.first, mConfigureInfo.pISPImage_AISegOut)) {
        if (rootNode == eNODEID_P2CaptureNode) {
          P2CImageMap.out.emplace(buffer.first);
          FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
        }
    } else {
      switch (buffer.second->getStreamInfo()->getImgFormat()) {
        case eImgFmt_RAW16:
        case eImgFmt_BAYER10:
        case eImgFmt_BAYER12:
        case eImgFmt_BAYER10_MIPI:
        case eImgFmt_BAYER8_UNPAK:
        case eImgFmt_BAYER10_UNPAK:
        case eImgFmt_BAYER12_UNPAK:
        case eImgFmt_BAYER14_UNPAK:
        case eImgFmt_BAYER15_UNPAK:
        case eImgFmt_BAYER16_UNPAK:
          P2CImageMap.out.emplace(buffer.first);
          FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
          featureParams.pAppImage_Output_RAW16 =
              mConfigureInfo.pvISPImage_RawOut[buffer.second->getStreamInfo()
                                                   ->getStreamId()];
          break;
        case eImgFmt_BLOB:
        case eImgFmt_JPEG:
        case eImgFmt_HEIF:
        case eImgFmt_JPEGR:
          JpegImageMap.out.emplace(buffer.first);
          if (mConfigureInfo.AppYuvDirectJpeg) {
            MY_LOGD("direct user yuv to jpeg, no need hal buffer");
          } else {
            JpegImageMap.in.emplace(eSTREAMID_IMAGE_PIPE_YUV_JPEG_00);
            P2CImageMap.out.emplace(eSTREAMID_IMAGE_PIPE_YUV_JPEG_00);
          }
          if (!mConfigureInfo.WithoutThumbnail) {
            if (!mConfigureInfo.OnlyUseJpegNode) {
              JpegImageMap.in.emplace(eSTREAMID_IMAGE_PIPE_YUV_THUMBNAIL_00);
            }
            P2CImageMap.out.emplace(eSTREAMID_IMAGE_PIPE_YUV_THUMBNAIL_00);
          }
          needJpeg = true;
          FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
          featureParams.pAppImage_Output_Jpeg =
              mConfigureInfo.pISPImage_JpegOut;
          break;
        case eImgFmt_YV12:
        case eImgFmt_NV21:
        case eImgFmt_AFBC_NV21:
        case eImgFmt_NV12:
        case eImgFmt_AFBC_NV12:
        case eImgFmt_YUY2:
        case eImgFmt_Y8:
        case eImgFmt_Y16:
        case eImgFmt_YUV_P010:
        case eImgFmt_AFBC_YUV_P010:
        case eImgFmt_YUV_P012:
        case eImgFmt_YUV_P010_3PLANE:
        case eImgFmt_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_YUV_P210:
        case eImgFmt_MTK_YUV_P210:
          P2CImageMap.out.emplace(buffer.first);
          FrameBuilder->setAppImageStreamBuffer(buffer.first, buffer.second);
          featureParams.pAppImage_Output_Yuv =
              mConfigureInfo.pvISPImage_YuvOut[buffer.second->getStreamInfo()
                                                   ->getStreamId()];
          break;
          //
        default:
          MY_LOGE("[%s] Unsupported format:0x%x", __FUNCTION__,
                  buffer.second->getStreamInfo()->getImgFormat());
          break;
      }
    }
  }

  for (const auto& buffer : request->vIMetaBuffers) {
    auto setP2CMetaInAndSetBuffer = [&](){
      P2CMetaMap.in.emplace(buffer.first);
      FrameBuilder->setAppMetaStreamBuffer(buffer.first, buffer.second);
    };
    switch (buffer.first) {
      case eSTREAMID_META_APP_CONTROL:
        setP2CMetaInAndSetBuffer();
        JpegMetaMap.in.emplace(buffer.first);
        ISPPackMetaMap.in.emplace(buffer.first);
        pAppMetaBuffer = buffer.second;
        pAppMetaControl = buffer.second->tryWriteLock(LOG_TAG);
        featureParams.pRequest_AppControl = pAppMetaControl;
        break;
      case eSTREAMID_META_APP_DYNAMIC_01:
        setP2CMetaInAndSetBuffer();
        ISPPackMetaMap.in.emplace(buffer.first);
        pAppResultBuffer = buffer.second;
        pAppMetaResult = buffer.second->tryWriteLock(LOG_TAG);
        featureParams.pRequest_AppResult = pAppMetaResult;
        break;
      case eSTREAMID_META_PIPE_DYNAMIC_01:
        setP2CMetaInAndSetBuffer();
        pHalMetaBuffer = buffer.second;
        pHalMetaControl = buffer.second->tryWriteLock(LOG_TAG);
        featureParams.pRequest_HalResult = pHalMetaControl;
        if (pRawInputBuffer != nullptr && pHalMetaControl != nullptr) {
          auto pBufferHeap = pRawInputBuffer->tryWriteLock(LOG_TAG);
          IMetadata::IEntry Entry =
              pHalMetaControl->entryFor(MTK_P1NODE_SENSOR_RAW_ORDER);
          if (!Entry.isEmpty()) {
            MINT32 order = Entry.itemAt(0, Type2Type<MINT32>());
            pBufferHeap->setColorArrangement(order);
            MY_LOGD("set bayer-order = %d", order);
          } else {
            MY_LOGD("bayer-order info is empty");
          }
          pRawInputBuffer->unlock(LOG_TAG, pBufferHeap);
        }

        if (pHalMetaControl != nullptr) {
          // Add ISP Hint
          IMetadata::IEntry ispEntry(MTK_HAL_REQUEST_ISP_PIPELINE_MODE);
          ispEntry.push_back(1, Type2Type<MINT32>());
          if (pHalMetaControl->update(
                MTK_HAL_REQUEST_ISP_PIPELINE_MODE, ispEntry) != Core_OK) {
            MY_LOGE("update MTK_HAL_REQUEST_ISP_PIPELINE_MODE fail");
          }
          // modify request number
          IMetadata::IEntry reqEntry(MTK_PIPELINE_REQUEST_NUMBER);
          reqEntry.push_back(request->requestNo, Type2Type<MINT32>());
          if (pHalMetaControl->update(
                MTK_PIPELINE_REQUEST_NUMBER, reqEntry) != Core_OK) {
            MY_LOGE("update MTK_PIPELINE_REQUEST_NUMBER fail");
          }
          IMetadata::IEntry capEntry =
              pHalMetaControl->entryFor(MTK_FEATURE_CAPTURE_COLORSPACE);
          if (!capEntry.isEmpty()) {
            captureColorSpace = capEntry.itemAt(0, Type2Type<MINT32>());
            MY_LOGD("capture colorspace = %d", captureColorSpace);
          } else {
            MY_LOGD("capture colorspace is empty");
          }
        }
        break;
    }
  }

  // for NDD
  if (mNddIns == nullptr) {
    mNddIns = NSCam::TuningUtils::INdd::getInstance();
  }
  if (frameIndex == 0 && frameCount > 1)
    mFirstMeta = pHalMetaControl;
  if (frameIndex > 0 && pHalMetaControl != nullptr) {
    mNddIns->align_uniquekey(*mFirstMeta, *pHalMetaControl);
  }
  if (pHalMetaControl != nullptr) {
    mNddIns->query_uniquekey(*pHalMetaControl,
      uniKey, nddRequestNo, nddFrameNo);
    auto pRecorder =
      TuningUtils::scenariorecorder::IScenarioRecorder::getInstance();
    if (pRecorder != nullptr && pRecorder->isScenarioRecorderOn()) {
      pRecorder->recordNddInfo(uniKey, nddRequestNo, nddFrameNo, true);
    }
  }

  FrameBuilder->setReprocessFrame(false);
  NodeSet roots;
  NodeEdgeSet edges;

  roots.emplace(rootNode);

  FrameBuilder->setRootNode(roots);

  auto replaceColorSpaceIfNeed =
    [&](std::shared_ptr<IImageStreamInfo> pStreamInfo) {
      if (pStreamInfo != nullptr &&
          pStreamInfo->getDataSpace() !=
          captureColorSpace) {
        MY_LOGD("replace capture dataspace according to config dataspace (%d)",
          pStreamInfo->getDataSpace());
        captureColorSpace = pStreamInfo->getDataSpace();
        IMetadata::IEntry capEntry =
            pHalMetaControl->entryFor(MTK_FEATURE_CAPTURE_COLORSPACE);
        if (!capEntry.isEmpty()) {
          capEntry.replaceItemAt(0, captureColorSpace , Type2Type<MINT32>());
          pHalMetaControl->update(capEntry.tag(), capEntry);
          MY_LOGD("replace capture colorspace to %d", captureColorSpace);
        } else {
          MY_LOGD("capture colorspace is empty, skip replace");
        }
      }
  };

  if (needP2C) {
    P2CMetaMap.out.emplace(eSTREAMID_META_APP_DYNAMIC_02_CAP);
    P2CMetaMap.out.emplace(eSTREAMID_META_PIPE_DYNAMIC_02_CAP);
    FrameBuilder->setIOMap(eNODEID_P2CaptureNode, IOMapSet({P2CImageMap}),
                           IOMapSet({P2CMetaMap}));
    replaceColorSpaceIfNeed(featureParams.pAppImage_Output_Yuv);
  }

  if (needISPPack) {
    ISPPackMetaMap.in.emplace(eSTREAMID_META_APP_DYNAMIC_02_CAP);
    ISPPackMetaMap.in.emplace(eSTREAMID_META_PIPE_DYNAMIC_02_CAP);
    ISPPackMetaMap.out.emplace(eSTREAMID_META_APP_DYNAMIC_P2ISPPack);
    edges.push_back(
        {eNODEID_P2CaptureNode, eNODEID_P2YuvIspTuningDataPackNode});
    FrameBuilder->setIOMap(eNODEID_P2YuvIspTuningDataPackNode,
                           IOMapSet({ISPPackImageMap}),
                           IOMapSet({ISPPackMetaMap}));
  }

  if (needJpeg) {
    if (needP2C == false) {
      MY_LOGI("direct to jpeg, use user hal meta");
      JpegMetaMap.in.emplace(eSTREAMID_META_PIPE_DYNAMIC_01);
    } else {
      JpegMetaMap.in.emplace(eSTREAMID_META_PIPE_DYNAMIC_02_CAP);
    }
    JpegMetaMap.out.emplace(eSTREAMID_META_APP_DYNAMIC_JPEG);

    replaceColorSpaceIfNeed(mConfigureInfo.pHalImage_Jpeg_YUV);
    // create new streaminfo if need
    createRotationStreamInfo_Main_YUV(
        pAppMetaControl, captureColorSpace,
        mConfigureInfo.pHalImage_Jpeg_YUV, pMainJpegYuv);
    if (mConfigureInfo.WithoutThumbnail == false) {
      createStreamInfo_Thumbnail_YUV(
          pAppMetaControl, captureColorSpace, mConfigureInfo.pHalImage_Jpeg_YUV,
          mConfigureInfo.pHalImage_Thumbnail_YUV, pThumbnailYuv);
    }
    if (pMainJpegYuv != nullptr && mConfigureInfo.AppYuvDirectJpeg == false) {
      FrameBuilder->replaceStreamInfo(eSTREAMID_IMAGE_PIPE_YUV_JPEG_00,
                                      pMainJpegYuv);
    }
    if (pThumbnailYuv != nullptr && mConfigureInfo.OnlyUseJpegNode == false &&
        mConfigureInfo.WithoutThumbnail == false) {
      FrameBuilder->replaceStreamInfo(eSTREAMID_IMAGE_PIPE_YUV_THUMBNAIL_00,
                                      pThumbnailYuv);
    }
    if (mConfigureInfo.OnlyUseJpegNode == false) {
      edges.push_back({eNODEID_P2CaptureNode, eNODEID_JpegNode});
    }
    FrameBuilder->setIOMap(eNODEID_JpegNode, IOMapSet({JpegImageMap}),
                           IOMapSet({JpegMetaMap}));
  }

  FrameBuilder->setNodeEdges(edges);
  mpFeaturePolicy->evaluateRequest(&featureParams);

  if (pAppMetaBuffer != nullptr)
    pAppMetaBuffer->unlock(LOG_TAG, pAppMetaControl);
  if (pAppResultBuffer != nullptr)
    pAppResultBuffer->unlock(LOG_TAG, pAppMetaResult);
  if (pHalMetaBuffer != nullptr)
    pHalMetaBuffer->unlock(LOG_TAG, pHalMetaControl);

  if (frameIndex == 0) {
    FrameBuilder->setGroupFrameType(GroupFrameType::MAIN);
  } else {
    MY_LOGD("frame index is not zero, assume it is subframe, no need callback");
    FrameBuilder->setGroupFrameType(GroupFrameType::SUB);
  }
  FrameBuilder->setRequestNo(request->requestNo);

  auto RequestBuilder = IRequestBuilder::make();

  pFrame = RequestBuilder->build(pContext, FrameBuilder);

  MY_LOGD("- err:%d, pPipelineFrame : %p", err, pFrame.get());
  return err;
}

};  // namespace v3
};  // namespace NSCam
