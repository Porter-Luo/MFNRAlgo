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

#define LOG_TAG "mtkcam-ppl_builder"
//
#include "pipeline/pipeline/RequestBuilderImpl.h"
//
#include <errno.h>
#include <inttypes.h>
#include <stdint.h>
//
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "MyUtils.h"
#include "PipelineContextImpl.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);
//
namespace pipeline = NSCam::v3::pipeline;
namespace ULog = NSCam::Utils::ULog;
using ULogPrinter = ULog::ULogPrinter;
using DetailsType = ULog::DetailsType;

#define ThisNamespace NSCam::v3::pipeline::FrameBuilderImpl

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {

/******************************************************************************
 *
 ******************************************************************************/
static auto getDebugLogLevel() -> int32_t {
  return NSCam::Utils::Properties::property_get_int32(
      "persist.vendor.debug.camera.RequestBuilder", 0);
}
static int32_t gDebugLevel = getDebugLogLevel();

/******************************************************************************
 *
 ******************************************************************************/
static void print(IPrinter* printer, FrameBuilderImpl const& o) {
  printer->printFormatLine(".requestNo=%u", o.mRequestNo);

  {
    std::string os;
    os += ".root=";
    os += pipeline::toString(o.mRootNodes);
    printer->printLine(os.c_str());
  }

  {
    std::string os;
    os += ".isReprocessFrame=";
    os += std::to_string(o.mbReprocessFrame);
    printer->printLine(os.c_str());
  }

  {
    auto const& x = o.mNodeEdges;
    std::string os;
    os += ".edges=";
    os += toString(x);
    printer->printLine(os.c_str());
  }

  {
    std::string os;
    os += "[IOStreams]";
    auto const& map = o.mNodeIOStreams;
    for (auto const& v : map) {
      auto const& nodeId = v.first;
      auto const& streams = v.second;
      os += "\n    <nodeId " + toHexString(nodeId) + ">=";
      os += " In: ";
      os += toString(*(streams[0]));
      os += " Out: ";
      os += toString(*(streams[1]));
    }
    printer->printLine(os.c_str());
  }

  {
    std::string os;
    os += "[IOMAP]";
    auto const& map = o.mNodeIOMaps;
    for (auto const& v : map) {
      auto const& nodeId = v.first;
      auto const& iomaps = v.second;
      os += "\n    <nodeId " + toHexString(nodeId) + ">=";
      os += " ";
      os += toString(iomaps.image);
      os += " ";
      os += toString(iomaps.meta);
    }
    printer->printLine(os.c_str());
  }

  {
    auto const& map = o.mReplacingInfos;
    std::string os;
    os += "[Overridden image stream info]";
    for (auto const& s : map) {
      auto const& v = s.second;
      os += "\n    ";
      os += v->toString();
    }
    printer->printLine(os.c_str());
  }

  {
    auto const& map = o.mStreamBuffers_AppImage;
    std::string os;
    os += "[App image stream buffers]";
    for (auto const& v : map) {
      auto const& streaminfo = v.second.first;
      auto const& streambuffer = v.second.second;
      os += "\n    ";
      os += streaminfo->toString();
      if (streambuffer == nullptr) {
        os += " (NO BUFFER)";
      }
    }
    printer->printLine(os.c_str());
  }

  {
    auto const& map = o.mStreamBuffers_HalImage;
    std::string os;
    os += "[Hal image stream buffers]";
    for (auto const& x : map) {
      auto const& v = x.second;
      os += "\n    ";
      os += v->toString();
    }
    printer->printLine(os.c_str());
  }

  {
    auto const& map = o.mStreamBuffers_AppMeta;
    std::string os;
    os += "[App meta stream buffers]";
    for (auto const& x : map) {
      auto const& v = x.second;
      os += "\n    ";
      os += v->toString();
    }
    printer->printLine(os.c_str());
  }

  {
    auto const& map = o.mStreamBuffers_HalMeta;
    std::string os;
    os += "[Hal meta stream buffers]";
    for (auto const& x : map) {
      auto const& v = x.second;
      os += "\n    ";
      os += v->toString();
    }
    printer->printLine(os.c_str());
  }

  {
    auto const& x = o.mvPhysicalCameraSetting;
    std::string os;
    os += ".PhysicalCameraSetting=";
    os += "{ ";
    for (auto const& v : x) {
      os += std::to_string(v) + " ";
    }
    os += "}";
    printer->printLine(os.c_str());
  }

  if (auto p = o.mTrackFrameResultParams.get()) {
    printer->printFormatLine(".TrackFrameResultParams=%s",
                             toString(*p).c_str());
  }

  if (o.mEnabledFlags.test(IFrameBuilder::ENABLED_FLAG_UNEXPECTED_TO_ABORT)) {
    printer->printLine(".UNEXPECTED_TO_ABORT=1");
  }

  {
    printer->printFormatLine(".GroupFrameType=%s",
                             toString(o.mGroupFrameType).c_str());
  }

  if (o.mBatchInfo.size != 0) {
    printer->printFormatLine(".BatchInfo=%s", toString(o.mBatchInfo).c_str());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
static inline void dumpToLog(FrameBuilderImpl const* builder,
                             DetailsType logPriority,
                             const char* prefix = 0) {
  if (builder != nullptr) {
    ULogPrinter logPrinter(__ULOG_MODULE_ID, LOG_TAG, logPriority, prefix);
    logPrinter.printLine("FrameBuilder=");
    print(&logPrinter, *builder);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
static inline void dumpToLogIfNeeded(FrameBuilderImpl const* builder) {
  if (gDebugLevel >= 2) {
    dumpToLog(builder, DetailsType::DETAILS_INFO);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
static inline void dumpToLogIfNeeded(
    std::vector<FrameBuilderImpl*> const& builders) {
  if (gDebugLevel >= 2) {
    for (size_t i = 0; i < builders.size(); i++) {
      auto const& builder = builders[i];
      dumpToLog(
          builder, DetailsType::DETAILS_INFO,
          (std::to_string(i) + "|" + std::to_string(builders.size())).c_str());
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
static inline auto convertToFrameBuilderImpl(IFrameBuilder* builder)
    -> FrameBuilderImpl* {
  return static_cast<FrameBuilderImpl*>(builder);
}

/******************************************************************************
 *
 ******************************************************************************/
auto IFrameBuilder::make() -> std::shared_ptr<IFrameBuilder> {
  return std::make_shared<FrameBuilderImpl>();
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::dumpState(IPrinter* printer) -> void {
  print(printer, *convertToFrameBuilderImpl(this));
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::onRequestConstructed() -> void {
  // clear one-shot data
  // mStreamBuffers_AppImage.clear();
  // mStreamBuffers_HalImage.clear();
  mStreamBuffers_AppMeta.clear();
  mStreamBuffers_HalMeta.clear();
  //
  mFlag = FLAG_NO_CHANGE;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setRequestNo(uint32_t requestNo) -> void {
  mRequestNo = requestNo;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setRepeatingType(int32_t type) -> void {
  mRepeatingType = type;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setSensorIdInfo(RequestSensorIdInfo info) -> void {
  mSensorIdInfo = info;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setFrameNo(uint32_t frameNo) -> void {
  mFrameNo = frameNo;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setReprocessFrame(bool const isReprocessFrame) -> void {
  mbReprocessFrame = isReprocessFrame;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setReprocessTimestamps(std::vector<TimestampT>&& timestamps,
                                           int32_t sensorId) -> void {
  mReprocessTimestamps.emplace(sensorId, timestamps);
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setIOMap(NodeId_T const nodeId,
                             IOMapSet const& imageIOMap,
                             IOMapSet const& metaIOMap) -> void {
  if (!getFlag(FLAG_IOMAP_CHANGED)) {
    mNodeIOMaps.clear();
    //
    setFlag(FLAG_IOMAP_CHANGED);
  }

  auto addTo = [](auto const& iomapset, auto& dstIn, auto& dstOut) {
    for (auto const& iomap : iomapset) {
      for (auto streamId : iomap.in) {
        dstIn.emplace(streamId);
      }
      for (auto streamId : iomap.out) {
        dstOut.emplace(streamId);
      }
    }
  };
  auto reqIStreams = std::make_shared<StreamIdSets>();
  auto reqOStreams = std::make_shared<StreamIdSets>();
  MY_LOGF_IF(reqIStreams == nullptr || reqOStreams == nullptr,
             "make_shared<StreamIdSets>");
  addTo(imageIOMap, reqIStreams->image, reqOStreams->image);
  addTo(metaIOMap, reqIStreams->meta, reqOStreams->meta);

  mNodeIOStreams[nodeId] = {std::move(reqIStreams), std::move(reqOStreams)};
  mNodeIOMaps[nodeId] = IOMaps{.meta = metaIOMap, .image = imageIOMap};
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setRootNode(NodeSet const& roots) -> void {
  setFlag(FLAG_NODEEDGE_CHANGED);
  mRootNodes = roots;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setNodeEdges(NodeEdgeSet const& edges) -> void {
  setFlag(FLAG_NODEEDGE_CHANGED);
  mNodeEdges = edges;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::replaceStreamInfo(
    StreamId_T const streamId,
    std::shared_ptr<IImageStreamInfo> pStreamInfo) -> void {
  setFlag(FLAG_REPLACE_STREAMINFO);
  mReplacingInfos.emplace(streamId, pStreamInfo);
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setAppImageStreamBuffer(
    StreamId_T const streamId,
    std::shared_ptr<IImageStreamInfo> pStreamInfo,
    std::shared_ptr<IImageStreamBuffer> pStreamBuffer) -> void {
  mStreamBuffers_AppImage[streamId] = {pStreamInfo, pStreamBuffer};
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setAppImageStreamBuffer(
    StreamId_T const streamId,
    std::shared_ptr<IImageStreamBuffer> pStreamBuffer) -> void {
  if (pStreamBuffer != nullptr) {
    auto pStreamInfo = std::const_pointer_cast<IImageStreamInfo>(
        pStreamBuffer->getStreamInfo());
    mStreamBuffers_AppImage[streamId] = {pStreamInfo, pStreamBuffer};
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setHalImageStreamBuffer(
    StreamId_T const streamId,
    std::shared_ptr<IImageStreamBuffer> buffer) -> void {
  mStreamBuffers_HalImage.emplace(streamId, buffer);
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::getAppMetaStreamBuffers(MetaStreamBufferSetT* out) const
    -> void {
  auto add = [&out](auto const& src) {
    for (auto const& b : src) {
      out->push_back(b.second);
    }
  };

  if (out) {
    out->reserve(mStreamBuffers_AppMeta.size());
    add(mStreamBuffers_AppMeta);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::getHalMetaStreamBuffers(MetaStreamBufferSetT* out) const
    -> void {
  auto add = [&out](auto const& src) {
    for (auto const& b : src) {
      out->push_back(b.second);
    }
  };

  if (out) {
    out->reserve(mStreamBuffers_HalMeta.size());
    add(mStreamBuffers_HalMeta);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setAppMetaStreamBuffer(
    StreamId_T const streamId,
    std::shared_ptr<IMetaStreamBuffer> buffer) -> void {
  mStreamBuffers_AppMeta.emplace(streamId, buffer);
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setHalMetaStreamBuffer(
    StreamId_T const streamId,
    std::shared_ptr<IMetaStreamBuffer> buffer) -> void {
  mStreamBuffers_HalMeta.emplace(streamId, buffer);
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::setTrackFrameResultParams(
    std::shared_ptr<TrackFrameResultParams const> const& arg) -> void {
  mTrackFrameResultParams = arg;
}

/******************************************************************************
 *
 ******************************************************************************/
auto IRequestBuilder::make() -> std::shared_ptr<IRequestBuilder> {
  return std::make_shared<RequestBuilderImpl>();
}

/******************************************************************************
 *
 ******************************************************************************/
auto RequestBuilderImpl::build(
    std::shared_ptr<IPipelineContext> pPipelineContext,
    std::vector<FrameBuilderT> const& builders) -> std::vector<PipelineFrameT> {
  std::vector<PipelineFrameT> out;

  auto pContextImpl = PipelineContextImpl::cast(pPipelineContext.get());
  if (pContextImpl == nullptr) {
    MY_LOGE("cannot cast context");
    return out;
  }
  //
  std::vector<FrameBuilderImpl*> temp;
  temp.reserve(builders.size());
  for (auto& builder : builders) {
    temp.push_back(convertToFrameBuilderImpl(builder.get()));
  }
  //
  dumpToLogIfNeeded(temp);
  out = pContextImpl->buildFrame(temp);
  if (out.empty()) {
    MY_LOGE("Failed on build multi frames (%zu frames expected)",
            builders.size());
    for (auto const& pFrameBuilderImpl : temp) {
      dumpToLog(pFrameBuilderImpl, DetailsType::DETAILS_ERROR, __FUNCTION__);
    }
  }
  return out;
}

/******************************************************************************
 *
 ******************************************************************************/
auto RequestBuilderImpl::build(
    std::shared_ptr<IPipelineContext> pPipelineContext,
    FrameBuilderT const& builder) -> PipelineFrameT {
  auto pContextImpl = PipelineContextImpl::cast(pPipelineContext.get());
  if (pContextImpl == nullptr) {
    MY_LOGE("cannot cast context");
    return nullptr;
  }
  //
  auto const& pFrameBuilderImpl = convertToFrameBuilderImpl(builder.get());
  dumpToLogIfNeeded(pFrameBuilderImpl);
  auto pFrame = pContextImpl->buildFrame(pFrameBuilderImpl);
  if (pFrame == nullptr) {
    MY_LOGE("Failed on build one frame");
    dumpToLog(pFrameBuilderImpl, DetailsType::DETAILS_ERROR, __FUNCTION__);
  }
  //
  return pFrame;
}

};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
