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

#define LOG_TAG "mtkcam-HwStreamInfoBuilder"

#include "pipeline/hwnode/HwStreamInfoBuilderImpl.h"
//
#include <algorithm>
#include <functional>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
//
#include "mtkcam-core/pipeline/utils/streaminfo/IStreamInfoPluginManager.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h"
#include "mtkcam-interfaces/utils/hw/HwInfoHelper.h"
#include "mtkcam-interfaces/pipeline/hwnode/StreamId.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_BASE_NODE);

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

#define DEFAULT_MIN_BUF_NUM_LOWMEM (6)
#define DEFAULT_MIN_BUF_NUM_HIGHMEM (7)
#define DEFAULT_BASE_BUF_NUM (4)
/******************************************************************************
 *
 ******************************************************************************/
using NSCam::utility::ICamsysSensorInfoHelper;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace HwStreamInfoBuilder {

static const uint32_t kDefaultUsageForAllocator =
  (mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);

/******************************************************************************
 *
 ******************************************************************************/
static ImageBufferInfo getImageBufferInfoForDefaultYuv(MSize const& imgSize,
                                                       int format) {
  ImageBufferInfo imageBufferInfo;
  imageBufferInfo.count = 1;
  imageBufferInfo.bufStep = 0;
  imageBufferInfo.startOffset = 0;
  imageBufferInfo.imgFormat = format;
  imageBufferInfo.imgWidth = imgSize.w;
  imageBufferInfo.imgHeight = imgSize.h;

  auto& bufPlanes = imageBufferInfo.bufPlanes;
  auto addBufPlane = [](size_t idx, BufPlane* planes, size_t height,
                        size_t stride) {
    planes[idx] = {
        .sizeInBytes = (height * stride),
        .rowStrideInBytes = stride,
    };
  };
  size_t w = std::max(imgSize.w, 0);
  size_t h = std::max(imgSize.h, 0);
  switch (format) {
    case eImgFmt_YV12:
      bufPlanes.count = 3;
      addBufPlane(0, bufPlanes.planes, h, w);
      addBufPlane(1, bufPlanes.planes, h >> 1, w >> 1);
      addBufPlane(2, bufPlanes.planes, h >> 1, w >> 1);
      break;
    case eImgFmt_NV21:
      bufPlanes.count = 2;
      addBufPlane(0, bufPlanes.planes, h, w);
      addBufPlane(1, bufPlanes.planes, h >> 1, w);
      break;
    case eImgFmt_YUV_P010:
      bufPlanes.count = 2;
      addBufPlane(0, bufPlanes.planes, h, w << 1);
      addBufPlane(1, bufPlanes.planes, h >> 1, w << 1);
      break;
    case eImgFmt_YUY2:
      bufPlanes.count = 1;
      addBufPlane(0, bufPlanes.planes, h, w << 1);
      break;
    case eImgFmt_Y16:
      bufPlanes.count = 1;
      addBufPlane(0, bufPlanes.planes, h, w << 1);
      break;
    case eImgFmt_Y8:
      bufPlanes.count = 1;
      addBufPlane(0, bufPlanes.planes, h, w);
      break;
    default:
      MY_LOGE("unsupported format:%#x", format);
      break;
  }

  return imageBufferInfo;
}

/******************************************************************************
 *
 ******************************************************************************/
static ImageBufferInfo getImageBufferInfoForHwJpegYuv(MSize const& imgSize,
                                                      int format) {
  ImageBufferInfo imageBufferInfo;
  imageBufferInfo.count = 1;
  imageBufferInfo.bufStep = 0;
  imageBufferInfo.startOffset = 0;
  imageBufferInfo.imgFormat = format;
  imageBufferInfo.imgWidth = imgSize.w;
  imageBufferInfo.imgHeight = imgSize.h;
  JpegInfoHelper helper;
  bool ret = helper.JpegInfoHelper::getDefaultBufPlanes_JpegYuv(
      imageBufferInfo.bufPlanes, format, imgSize);
  MY_LOGF_IF(!ret, "getDefaultBufPlanes_JpegYuv - format:%#x %dx%d", format,
             imgSize.w, imgSize.h);

  return imageBufferInfo;
}

/******************************************************************************
 *
 ******************************************************************************/
static std::string getPhysicalStreamNamePostfix(uint32_t sensorId) {
  return std::string("_") + std::to_string(sensorId);
}

/******************************************************************************
 *
 ******************************************************************************/
auto NSCam::v3::pipeline::HwStreamInfoBuilder::P1Node::makeMetaBuilder(
    MakeParams const& arg) -> std::unique_ptr<IMetaStreamInfoBuilderT> {
  return std::make_unique<P1NodeMetaStreamInfoBuilder>(arg);
}

/******************************************************************************
 *
 ******************************************************************************/
auto P1NodeMetaStreamInfoBuilder::setP1AppMetaDynamic_Default() -> void {
  setStreamName(std::string("App:Meta:P1:Dynamic") +
                getPhysicalStreamNamePostfix(mSensorId));
  setStreamId(StreamIdUtils::getP1AppDynamic(mSensorId));
  setStreamType(eSTREAMTYPE_META_OUT);
  setMaxBufNum(10);
  setMinInitBufNum(1);
}

auto P1NodeMetaStreamInfoBuilder::setP1HalMetaDynamic_Default() -> void {
  setStreamName(std::string("Hal:Meta:P1:Dynamic") +
                getPhysicalStreamNamePostfix(mSensorId));
  setStreamId(StreamIdUtils::getP1HalDynamic(mSensorId));
  setStreamType(eSTREAMTYPE_META_INOUT);
  setMaxBufNum(10);
  setMinInitBufNum(1);
}

auto P1NodeMetaStreamInfoBuilder::setP1EarlyHalMetaDynamic_Default() -> void {
  setStreamName(std::string("Early:Hal:Meta:P1:Dynamic") +
                getPhysicalStreamNamePostfix(mSensorId));
  setStreamId(StreamIdUtils::getP1EarlyHalDynamic(mSensorId));
  setStreamType(eSTREAMTYPE_META_INOUT);
  setMaxBufNum(10);
  setMinInitBufNum(1);
}

auto P1NodeMetaStreamInfoBuilder::setP1HalMetaControl_Default() -> void {
  setStreamName(std::string("Hal:Meta:Control") +
                getPhysicalStreamNamePostfix(mSensorId));
  setStreamId(StreamIdUtils::getP1HalControl(mSensorId));
  setStreamType(eSTREAMTYPE_META_IN);
  setMaxBufNum(10);
  setMinInitBufNum(1);
}

/******************************************************************************
 *
 ******************************************************************************/
auto NSCam::v3::pipeline::HwStreamInfoBuilder::P1Node::makeImageBuilder(
    MakeParams const& arg) -> std::unique_ptr<IImageStreamInfoBuilderT> {
  return std::make_unique<P1NodeImageStreamInfoBuilder>(arg);
}

/******************************************************************************
 *
 ******************************************************************************/
P1NodeImageStreamInfoBuilder::P1NodeImageStreamInfoBuilder(
    MakeParams const& arg)
    : mSensorId(arg.sensorId), mSecureInfo(arg.secureInfo) {
}

/******************************************************************************
 *
 ******************************************************************************/
auto P1NodeImageStreamInfoBuilder::toBufPlanes(
    IImageStreamInfo::BufPlanes_t* bufPlanes,
    size_t stride,
    int imgFormat,
    MSize const& imgSize) -> bool {
  bool ret = false;
  std::shared_ptr<ICamsysSensorInfoHelper > pCamsysSensorInfoHelper =
      ICamsysSensorInfoHelper::getInstance();
  ret = pCamsysSensorInfoHelper->getDefaultBufPlanes(
                    *bufPlanes, imgFormat, imgSize, stride);
  MY_LOGE_IF(!ret, "pCamsysSensorInfoHelper->getDefaultBufPlanes");
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto P1NodeImageStreamInfoBuilder::queryMinBufNum(char const* name) -> int32_t {
  static const bool kIsLowRam =
      NSCam::Utils::Properties::property_get_bool("ro.config.low_ram", false);

  std::string prefix{"persist.vendor.camera3.pipeline.bufnum."};
  MY_LOGF_IF(name == nullptr, "name is nullptr!");
  auto min_low_ram = NSCam::Utils::Properties::property_get_int32(
      (prefix + "min.low_ram." + name).c_str(), -1);
  auto min_high_ram = NSCam::Utils::Properties::property_get_int32(
      (prefix + "min.high_ram." + name).c_str(), -1);
  if (min_low_ram < 0) {
    MY_LOGI("%s isLowRam:%d min_low_ram:%d, use default : %d",
             name, kIsLowRam, min_low_ram, DEFAULT_MIN_BUF_NUM_LOWMEM);
    min_low_ram = DEFAULT_MIN_BUF_NUM_LOWMEM;
  }
  if (min_high_ram < 0) {
    MY_LOGI("%s isLowRam:%d min_high_ram:%d, use default : %d",
             name, kIsLowRam, min_high_ram, DEFAULT_MIN_BUF_NUM_HIGHMEM);
    min_high_ram = DEFAULT_MIN_BUF_NUM_HIGHMEM;
  }

  auto bufNum_min = kIsLowRam ? min_low_ram : min_high_ram;

  MY_LOGD("%s(%d)", (prefix + "min.low_ram." + name).c_str(), min_low_ram);
  MY_LOGD("%s(%d)", (prefix + "min.high_ram." + name).c_str(), min_high_ram);
  return bufNum_min;
}

auto P1NodeImageStreamInfoBuilder::queryBaseBufNum(char const* name)
    -> int32_t {
  std::string prefix{"persist.vendor.camera3.pipeline.bufnum."};
  MY_LOGF_IF(name == nullptr, "name is nullptr!");
  auto bufNum_base = NSCam::Utils::Properties::property_get_int32(
      (prefix + "base." + name).c_str(), -1);
  if (bufNum_base < 0) {
    MY_LOGI("%s bufNum_base:%d<0, use default : %d",
              name, bufNum_base, DEFAULT_BASE_BUF_NUM);
    bufNum_base = DEFAULT_BASE_BUF_NUM;
  }
  MY_LOGD("%s(%d)", (prefix + "base." + name).c_str(), bufNum_base);
  return bufNum_base;
}

static auto decideP1MaxBufNum(char const* name,
  size_t consumerBufNum, bool isCustomZoneStream)
    -> size_t {
  size_t minBufNum = P1NodeImageStreamInfoBuilder::queryMinBufNum(name);
  size_t baseBufNum = P1NodeImageStreamInfoBuilder::queryBaseBufNum(name);

  if (isCustomZoneStream) {
    CAM_ULOGMD("%s(custom), (base:%zu) v.s. min:%zu", name, baseBufNum,
             minBufNum);
    return std::max(baseBufNum, (size_t)(DEFAULT_BASE_BUF_NUM));
  }
  CAM_ULOGMD("%s (base:%zu + consumer:%zu) v.s. min:%zu", name, baseBufNum,
             consumerBufNum, minBufNum);
  return std::max(baseBufNum + consumerBufNum, minBufNum);
}

/******************************************************************************
 *
 ******************************************************************************/
auto P1NodeImageStreamInfoBuilder::setConsumerMaxBufNum_Default(
    std::string const& name,
    size_t consumerMaxBufNum,
    bool isCustomZoneStream) -> size_t {
  auto const& _name = [&name]() {
    if (name == "stt")
      return std::string("lcso");
    return name;
  }();

  size_t maxBufNum = decideP1MaxBufNum(_name.c_str(),
    consumerMaxBufNum, isCustomZoneStream);
  setMaxBufNum(maxBufNum);
  return maxBufNum;
}

/******************************************************************************
 *
 ******************************************************************************/
auto P1NodeImageStreamInfoBuilder::setP1Imgo_Default(
    MUINT64 configTimestamp,
    StreamId_T id,
    std::tuple<MSize, int, BufPlanes>const& defaultSetting,
    size_t bufferSize,
    size_t batchNum,
    std::string* stringPrefix) -> void {
  //
  MSize imgSize = std::get<0>(defaultSetting);
  int const imgFormat = std::get<1>(defaultSetting);
  BufPlanes defaultBufPlanes = std::get<2>(defaultSetting);
  // Allocate BufPlanes & format
  int allocFormat = imgFormat;
  BufPlanes allocBufPlanes = defaultBufPlanes;
  if (bufferSize != 0) {
    size_t bufSize = static_cast<size_t>(bufferSize);
    allocFormat = eImgFmt_BLOB;
    allocBufPlanes.count = 1;
    allocBufPlanes.planes[0] = IImageStreamInfo::BufPlane{bufSize, bufSize};
  }
  if (!stringPrefix) {
    setStreamName((std::string("Hal:Image:P1:Fullraw")
                 + getPhysicalStreamNamePostfix(mSensorId)));
  } else {
    setStreamName(((*stringPrefix) + getPhysicalStreamNamePostfix(mSensorId)));
  }
  setStreamId(id);
  setStreamType(eSTREAMTYPE_IMAGE_INOUT);
  setMinInitBufNum(0);
  setUsageForAllocator(0);
  setAllocImgFormat(allocFormat);
  setAllocBufPlanes(allocBufPlanes);

  setImgFormat(imgFormat);
  setImgSize(imgSize);
  setBufCount((batchNum > 1) ? batchNum : 1);
  setBufStartOffset(0);
  setBufStep((batchNum > 1) ? (bufferSize / batchNum) : 0);
  setBufPlanes(defaultBufPlanes);
  setSecureInfo(mSecureInfo);
}

auto P1NodeImageStreamInfoBuilder::setP1Yuvo_Default(
    MUINT64 configTimestamp,
    StreamId_T id,
    std::tuple<MSize, int, BufPlanes>const& defaultSetting,
    size_t bufferSize,
    size_t batchNum) -> void {
  //
  MSize imgSize = std::get<0>(defaultSetting);
  int const imgFormat = std::get<1>(defaultSetting);
  BufPlanes defaultBufPlanes = std::get<2>(defaultSetting);
  // Allocate BufPlanes & format
  int allocFormat = imgFormat;
  BufPlanes allocBufPlanes = defaultBufPlanes;
  if (bufferSize != 0) {
    size_t bufSize = static_cast<size_t>(bufferSize);
    allocFormat = eImgFmt_BLOB;
    allocBufPlanes.count = 1;
    allocBufPlanes.planes[0] = IImageStreamInfo::BufPlane{bufSize, bufSize};
  }

  setStreamName((std::string("Hal:Image:P1:YuvR")
                + std::to_string(StreamIdUtils::getP1DMAPort(id) & 0xFF)
                + getPhysicalStreamNamePostfix(mSensorId)));
  setStreamId(id);
  setStreamType(eSTREAMTYPE_IMAGE_INOUT);
  setMinInitBufNum(0);
  setUsageForAllocator(0);
  setAllocImgFormat(allocFormat);
  setAllocBufPlanes(allocBufPlanes);

  setImgFormat(imgFormat);
  setImgSize(imgSize);
  setBufCount((batchNum > 1) ? batchNum : 1);
  setBufStartOffset(0);
  setBufStep((batchNum > 1) ? (bufferSize / batchNum) : 0);
  setBufPlanes(defaultBufPlanes);
  setSecureInfo(mSecureInfo);
}

auto P1NodeImageStreamInfoBuilder::setPluginQueryParam(void* param) -> void {
  mPluginQueryParam = param;
}

auto P1NodeImageStreamInfoBuilder::setP1Stt_Default(
    StreamId_T id,
    std::tuple<MSize, int, BufPlanes>const& setting) -> void {
  setStreamName((std::string("Hal:Image:STT")
                + getPhysicalStreamNamePostfix(mSensorId)));
  setStreamId(id);
  setStreamType(eSTREAMTYPE_IMAGE_INOUT);
  setMinInitBufNum(1);
  setUsageForAllocator(0);
  //
  MSize imgSize = std::get<0>(setting);
  int const imgFormat = std::get<1>(setting);
  BufPlanes bufPlanes = std::get<2>(setting);
  //
  setAllocImgFormat(imgFormat);
  setAllocBufPlanes(bufPlanes);
  setImgFormat(imgFormat);
  setBufPlanes(bufPlanes);
  setImgSize(imgSize);  // BLOB: width=size, height=1
  setBufCount(1);
  setBufStartOffset(0);
  setBufStep(0);
}

auto P1NodeImageStreamInfoBuilder::setP1Rsso_Default(
    StreamId_T id,
    std::tuple<MSize, int, BufPlanes>const& defaultSetting,
    size_t bufferSize,
    size_t batchNum) -> void {
  MSize imgSize = std::get<0>(defaultSetting);
  int const imgFormat = std::get<1>(defaultSetting);
  BufPlanes defaultBufPlanes = std::get<2>(defaultSetting);
  int allocFormat = imgFormat;
  BufPlanes allocBufPlanes = defaultBufPlanes;
  if (bufferSize != 0) {
    allocFormat = eImgFmt_BLOB;
    allocBufPlanes.count = 1;
    allocBufPlanes.planes[0] = IImageStreamInfo::BufPlane{
        bufferSize, bufferSize};
  }

  setStreamName((std::string("Hal:Image:RSSO")
                + getPhysicalStreamNamePostfix(mSensorId)));
  setStreamId(id);
  setStreamType(eSTREAMTYPE_IMAGE_INOUT);
  setMinInitBufNum(1);
  setUsageForAllocator(kDefaultUsageForAllocator);

  ImageBufferInfo imageBufferInfo;
  imageBufferInfo.bufPlanes = defaultBufPlanes;
  imageBufferInfo.count     = 1;
  imageBufferInfo.bufStep   = 0;
  imageBufferInfo.startOffset = 0;
  imageBufferInfo.imgFormat = imgFormat;
  imageBufferInfo.imgWidth  = imgSize.w;
  imageBufferInfo.imgHeight = imgSize.h;
  setImageBufferInfo(imageBufferInfo);

  setAllocImgFormat(allocFormat);
  setAllocBufPlanes(allocBufPlanes);
  setBufCount((batchNum > 1) ? batchNum : 1);
  setBufStartOffset(0);
  setBufStep((batchNum > 1) ? (bufferSize / batchNum) : 0);
  setSecureInfo(mSecureInfo);
}

auto P1NodeImageStreamInfoBuilder::setP1FDYuv_Default(
    StreamId_T id,
    std::tuple<MSize, int, BufPlanes>const& defaultSetting,
    size_t bufferSize) -> void {
  MSize imgSize = std::get<0>(defaultSetting);
  int const imgFormat = std::get<1>(defaultSetting);
  BufPlanes defaultBufPlanes = std::get<2>(defaultSetting);
  int allocFormat = imgFormat;
  BufPlanes allocBufPlanes = defaultBufPlanes;
  if (bufferSize != 0) {
    allocFormat = eImgFmt_BLOB;
    allocBufPlanes.count = 1;
    allocBufPlanes.planes[0] = IImageStreamInfo::BufPlane{
        bufferSize, bufferSize};
  }

  setStreamName((std::string("Hal:Image:P1FDYuv")
                + getPhysicalStreamNamePostfix(mSensorId)));
  setStreamId(id);
  setStreamType(eSTREAMTYPE_IMAGE_INOUT);
  setMinInitBufNum(1);
  setUsageForAllocator(kDefaultUsageForAllocator);

  ImageBufferInfo imageBufferInfo;
  imageBufferInfo.bufPlanes = defaultBufPlanes;
  imageBufferInfo.count     = 1;
  imageBufferInfo.bufStep   = 0;
  imageBufferInfo.startOffset = 0;
  imageBufferInfo.imgFormat = imgFormat;
  imageBufferInfo.imgWidth  = imgSize.w;
  imageBufferInfo.imgHeight = imgSize.h;
  setImageBufferInfo(imageBufferInfo);
  setAllocImgFormat(allocFormat);
  setAllocBufPlanes(allocBufPlanes);
  setSecureInfo(mSecureInfo);
}

auto P1NodeImageStreamInfoBuilder::setP1DepthY8_Default(
    StreamId_T id,
    std::tuple<MSize, int, BufPlanes, std::string>const& setting) -> void {
  size_t maxBufNum = 8;
  MSize imgSize = std::get<0>(setting);
  int const imgFormat = std::get<1>(setting);
  BufPlanes bufPlanes = std::get<2>(setting);
  std::string P1dma = std::get<3>(setting);

  setStreamName((std::string("Hal:Image:P1") + P1dma +
                std::string("Y8") +
                getPhysicalStreamNamePostfix(mSensorId)));
  setStreamId(id);
  setStreamType(eSTREAMTYPE_IMAGE_INOUT);
  setMaxBufNum(maxBufNum);
  setMinInitBufNum(1);
  setUsageForAllocator(kDefaultUsageForAllocator);

  ImageBufferInfo imageBufferInfo;
  imageBufferInfo.bufPlanes = bufPlanes;
  imageBufferInfo.count     = 1;
  imageBufferInfo.bufStep   = 0;
  imageBufferInfo.startOffset = 0;
  imageBufferInfo.imgFormat = imgFormat;
  imageBufferInfo.imgWidth  = imgSize.w;
  imageBufferInfo.imgHeight = imgSize.h;
  setImageBufferInfo(imageBufferInfo);

  setAllocImgFormat(imgFormat);
  setAllocBufPlanes(imageBufferInfo.bufPlanes);
  setSecureInfo(mSecureInfo);
}

auto P1NodeImageStreamInfoBuilder::setP1AiTrackingYuv_Default(
    StreamId_T id,
    std::tuple<MSize, int, BufPlanes, std::string>const& setting) -> void {
  size_t maxBufNum = 8;
  MSize imgSize = std::get<0>(setting);
  int const imgFormat = std::get<1>(setting);
  BufPlanes bufPlanes = std::get<2>(setting);
  std::string P1dma = std::get<3>(setting);

  setStreamName((std::string("Hal:Image:P1") + P1dma +
                std::string("Yuv") +
                getPhysicalStreamNamePostfix(mSensorId)));
  setStreamId(id);
  setStreamType(eSTREAMTYPE_IMAGE_INOUT);
  setMaxBufNum(maxBufNum);
  setMinInitBufNum(1);
  setUsageForAllocator(kDefaultUsageForAllocator);

  ImageBufferInfo imageBufferInfo;
  imageBufferInfo.bufPlanes = bufPlanes;
  imageBufferInfo.count     = 1;
  imageBufferInfo.bufStep   = 0;
  imageBufferInfo.startOffset = 0;
  imageBufferInfo.imgFormat = imgFormat;
  imageBufferInfo.imgWidth  = imgSize.w;
  imageBufferInfo.imgHeight = imgSize.h;
  setImageBufferInfo(imageBufferInfo);

  setAllocImgFormat(imgFormat);
  setAllocBufPlanes(imageBufferInfo.bufPlanes);
  setSecureInfo(mSecureInfo);
}

auto P1NodeImageStreamInfoBuilder::setP1VainrRaw_Default(
    StreamId_T id,
    std::tuple<MSize, int, BufPlanes>const& setting,
    size_t bufferSize) -> void {
  size_t maxBufNum = 8;
  MSize imgSize = std::get<0>(setting);
  int const imgFormat = std::get<1>(setting);
  BufPlanes bufPlanes = std::get<2>(setting);
  // Allocate BufPlanes & format
  int allocFormat = imgFormat;
  BufPlanes allocBufPlanes = bufPlanes;
  if (bufferSize != 0) {
    size_t bufSize = static_cast<size_t>(bufferSize);
    allocFormat = eImgFmt_BLOB;
    allocBufPlanes.count = 1;
    allocBufPlanes.planes[0] = IImageStreamInfo::BufPlane{bufSize, bufSize};
  }
  setStreamName((std::string("Hal:Image:P1VainrRaw")
                + getPhysicalStreamNamePostfix(mSensorId)));
  setStreamId(id);
  setStreamType(eSTREAMTYPE_IMAGE_INOUT);
  setMaxBufNum(maxBufNum);
  setMinInitBufNum(1);
  setUsageForAllocator(kDefaultUsageForAllocator);

  ImageBufferInfo imageBufferInfo;
  imageBufferInfo.bufPlanes = bufPlanes;
  imageBufferInfo.count     = 1;
  imageBufferInfo.bufStep   = 0;
  imageBufferInfo.startOffset = 0;
  imageBufferInfo.imgFormat = imgFormat;
  imageBufferInfo.imgWidth  = imgSize.w;
  imageBufferInfo.imgHeight = imgSize.h;
  setImageBufferInfo(imageBufferInfo);

  setAllocImgFormat(allocFormat);
  setAllocBufPlanes(allocBufPlanes);
  setSecureInfo(mSecureInfo);
}

auto P1NodeImageStreamInfoBuilder::setPreISPYuv_Default(
    StreamId_T id,
    std::tuple<MSize, int, BufPlanes>const& setting) -> void {
  MSize imgSize = std::get<0>(setting);
  int const imgFormat = std::get<1>(setting);
  BufPlanes bufPlanes = std::get<2>(setting);

  setStreamName((std::string("Hal:Image:PreISP")
                + getPhysicalStreamNamePostfix(mSensorId)));
  setStreamId(id);
  setStreamType(eSTREAMTYPE_IMAGE_INOUT);
  setMinInitBufNum(1);
  setUsageForAllocator(kDefaultUsageForAllocator);

  ImageBufferInfo imageBufferInfo;
  imageBufferInfo.bufPlanes = bufPlanes;
  imageBufferInfo.count     = 1;
  imageBufferInfo.bufStep   = 0;
  imageBufferInfo.startOffset = 0;
  imageBufferInfo.imgFormat = imgFormat;
  imageBufferInfo.imgWidth  = imgSize.w;
  imageBufferInfo.imgHeight = imgSize.h;
  setImageBufferInfo(imageBufferInfo);

  setAllocImgFormat(imgFormat);
  setAllocBufPlanes(imageBufferInfo.bufPlanes);
}
/******************************************************************************
 *
 ******************************************************************************/
struct RAW16NodeMetaStreamInfoBuilder
    : public RAW16Node::IMetaStreamInfoBuilderT,
      public NSCam::v3::Utils::MetaStreamInfoBuilder {
  auto setRaw16AppMetaDynamic_Default(uint32_t sensorId) -> void override {
    std::string name("App:Meta:Raw16:Dynamic");
    if (sensorId < INT_MAX) {
      // Physical stream
      name += getPhysicalStreamNamePostfix(sensorId);
    }
    setStreamName(std::move(name));
    setStreamId(StreamIdUtils::getRaw16AppDynamic(sensorId));
    setStreamType(eSTREAMTYPE_META_OUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
};
auto NSCam::v3::pipeline::HwStreamInfoBuilder::RAW16Node::makeMetaBuilder()
    -> std::unique_ptr<IMetaStreamInfoBuilderT> {
  return std::make_unique<RAW16NodeMetaStreamInfoBuilder>();
}

/******************************************************************************
 *
 ******************************************************************************/
struct P2StreamingNodeMetaStreamInfoBuilder
    : public P2StreamingNode::IMetaStreamInfoBuilderT,
      public NSCam::v3::Utils::MetaStreamInfoBuilder {
  auto setP2SAppMetaDynamic_Default(uint32_t sensorId) -> void override {
    std::string name("App:Meta:P2S:Dynamic");
    if (sensorId < INT_MAX) {
      // Physical stream
      name += getPhysicalStreamNamePostfix(sensorId);
    }
    setStreamName(std::move(name));
    setStreamId(StreamIdUtils::getP2SAppDynamic(sensorId));
    setStreamType(eSTREAMTYPE_META_OUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
  auto setP2SHalMetaDynamic_Default() -> void override {
    setStreamName("Hal:Meta:P2S:Dynamic");
    setStreamId(eSTREAMID_META_PIPE_DYNAMIC_02);
    setStreamType(eSTREAMTYPE_META_INOUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
};
auto NSCam::v3::pipeline::HwStreamInfoBuilder::P2StreamingNode::
    makeMetaBuilder() -> std::unique_ptr<IMetaStreamInfoBuilderT> {
  return std::make_unique<P2StreamingNodeMetaStreamInfoBuilder>();
}

/******************************************************************************
 *
 ******************************************************************************/
struct P2CaptureNodeMetaStreamInfoBuilder
    : public P2CaptureNode::IMetaStreamInfoBuilderT,
      public NSCam::v3::Utils::MetaStreamInfoBuilder {
  auto setP2CAppMetaDynamic_Default(uint32_t sensorId) -> void override {
    std::string name("App:Meta:P2C:Dynamic");
    if (sensorId < INT_MAX) {
      // Physical stream
      name += getPhysicalStreamNamePostfix(sensorId);
    }
    setStreamName(std::move(name));
    setStreamId(StreamIdUtils::getP2CAppDynamic(sensorId));
    setStreamType(eSTREAMTYPE_META_OUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
  auto setP2CHalMetaDynamic_Default(uint32_t sensorId) -> void override {
    std::string name("Hal:Meta:P2C:Dynamic");
    if (sensorId < INT_MAX) {
      // Physical stream
      name += getPhysicalStreamNamePostfix(sensorId);
    }
    setStreamName(std::move(name));
    setStreamId(StreamIdUtils::getP2CHalDynamic(sensorId));
    setStreamType(eSTREAMTYPE_META_INOUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
};
auto NSCam::v3::pipeline::HwStreamInfoBuilder::P2CaptureNode::makeMetaBuilder()
    -> std::unique_ptr<IMetaStreamInfoBuilderT> {
  return std::make_unique<P2CaptureNodeMetaStreamInfoBuilder>();
}

/******************************************************************************
 *
 ******************************************************************************/
struct FdNodeMetaStreamInfoBuilder
    : public FdNode::IMetaStreamInfoBuilderT,
      public NSCam::v3::Utils::MetaStreamInfoBuilder {
  auto setFdAppMetaDynamic_Default(uint32_t sensorId) -> void override {
    std::string name("App:Meta:FD");
    if (sensorId < INT_MAX) {
      // Physical stream
      name += getPhysicalStreamNamePostfix(sensorId);
    }
    setStreamName(std::move(name));
    setStreamId(StreamIdUtils::getFdAppDynamic(sensorId));
    setStreamType(eSTREAMTYPE_META_OUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
};
auto NSCam::v3::pipeline::HwStreamInfoBuilder::FdNode::makeMetaBuilder()
    -> std::unique_ptr<IMetaStreamInfoBuilderT> {
  return std::make_unique<FdNodeMetaStreamInfoBuilder>();
}

struct FdNodeImageStreamInfoBuilder
    : public FdNode::IImageStreamInfoBuilderT,
      public NSCam::v3::Utils::ImageStreamInfoBuilder {
  auto setFDYuv_Default(MSize const& imgSize) -> void override {
    int format = eImgFmt_YUY2;

    setStreamName("Hal:Image:FD");
    setStreamId(eSTREAMID_IMAGE_FD);
    setStreamType(eSTREAMTYPE_IMAGE_INOUT);
    setMinInitBufNum(1);
    setUsageForAllocator(kDefaultUsageForAllocator);

    auto const imageBufferInfo =
        getImageBufferInfoForDefaultYuv(imgSize, format);
    setImageBufferInfo(imageBufferInfo);
    setAllocBufPlanes(imageBufferInfo.bufPlanes);
    setAllocImgFormat(format);
    // setSecureInfo(secureInfo);
  }
};
auto NSCam::v3::pipeline::HwStreamInfoBuilder::FdNode::makeImageBuilder()
    -> std::unique_ptr<IImageStreamInfoBuilderT> {
  return std::make_unique<FdNodeImageStreamInfoBuilder>();
}

/******************************************************************************
 *
 ******************************************************************************/
struct JpegNodeMetaStreamInfoBuilder
    : public JpegNode::IMetaStreamInfoBuilderT,
      public NSCam::v3::Utils::MetaStreamInfoBuilder {
  auto setJpegAppMetaDynamic_Default() -> void override {
    setStreamName("App:Meta:Jpeg");
    setStreamId(eSTREAMID_META_APP_DYNAMIC_JPEG);
    setStreamType(eSTREAMTYPE_META_OUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
};
auto NSCam::v3::pipeline::HwStreamInfoBuilder::JpegNode::makeMetaBuilder()
    -> std::unique_ptr<IMetaStreamInfoBuilderT> {
  return std::make_unique<JpegNodeMetaStreamInfoBuilder>();
}

struct JpegNodeImageStreamInfoBuilder
    : public JpegNode::IImageStreamInfoBuilderT,
      public NSCam::v3::Utils::ImageStreamInfoBuilder {
  auto setSwDefaultYuv(std::pair<MSize, int> const& setting) -> void override {
    auto const& imgSize = setting.first;
    int format = setting.second;
    // setStreamName("Hal:Image:ThumbnailYuv");
    // setStreamId(eSTREAMID_IMAGE_PIPE_YUV_THUMBNAIL_00);
    setStreamType(eSTREAMTYPE_IMAGE_INOUT);
    setMinInitBufNum(0);
    setUsageForAllocator(kDefaultUsageForAllocator);

    auto const imageBufferInfo =
        getImageBufferInfoForDefaultYuv(imgSize, format);
    setImageBufferInfo(imageBufferInfo);
    setAllocBufPlanes(imageBufferInfo.bufPlanes);
    setAllocImgFormat(format);
    // setSecureInfo(secureInfo);
  }
  auto setHwJpegYuv_Default(MSize const& imgSize, int format) -> void override {
    // setStreamName("Hal:Image:JpegYuv");
    // setStreamId(eSTREAMID_IMAGE_PIPE_YUV_JPEG_00);
    setStreamType(eSTREAMTYPE_IMAGE_INOUT);
    setMinInitBufNum(0);
    setUsageForAllocator(kDefaultUsageForAllocator);

    auto const imageBufferInfo =
        getImageBufferInfoForHwJpegYuv(imgSize, format);
    setImageBufferInfo(imageBufferInfo);
    setAllocBufPlanes(imageBufferInfo.bufPlanes);
    setAllocImgFormat(format);
    // setSecureInfo(secureInfo);
  }
  auto setMainJpegYuv_Default(MSize const& imgSize, int format)
      -> void override {
    setHwJpegYuv_Default(imgSize, format);
    setStreamName("Hal:Image:JpegYuv");
    setStreamId(eSTREAMID_IMAGE_PIPE_YUV_JPEG_00);
  }
  auto setThumbnailYuv_Default(MSize const& imgSize, int format)
      -> void override {
    setSwDefaultYuv({imgSize, format});
    setStreamName("Hal:Image:ThumbnailYuv");
    setStreamId(eSTREAMID_IMAGE_PIPE_YUV_THUMBNAIL_00);
  }
};
auto NSCam::v3::pipeline::HwStreamInfoBuilder::JpegNode::makeImageBuilder()
    -> std::unique_ptr<IImageStreamInfoBuilderT> {
  return std::make_unique<JpegNodeImageStreamInfoBuilder>();
}

/******************************************************************************
 *
 ******************************************************************************/
struct IspTuningDataPackNodeMetaStreamInfoBuilder
    : public IspTuningDataPackNode::IMetaStreamInfoBuilderT,
      public NSCam::v3::Utils::MetaStreamInfoBuilder {
  auto setP1IspTuningAppMetaDynamic_Default(uint32_t sensorId)
      -> void override {
    std::string name("App:Meta:P1IspPack:Dynamic");
    if (sensorId < INT_MAX) {
      // Physical stream
      name += getPhysicalStreamNamePostfix(sensorId);
    }
    setStreamName(std::move(name));
    setStreamId(StreamIdUtils::getP1IspTuningAppDynamic(sensorId));
    setStreamType(eSTREAMTYPE_META_OUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
  auto setP2IspTuningAppMetaDynamic_Default(uint32_t sensorId)
      -> void override {
    std::string name("App:Meta:P2IspPack:Dynamic");
    if (sensorId < INT_MAX) {
      // Physical stream
      name += getPhysicalStreamNamePostfix(sensorId);
    }
    setStreamName(std::move(name));
    setStreamId(StreamIdUtils::getP2IspTuningAppDynamic(sensorId));
    setStreamType(eSTREAMTYPE_META_OUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
};
auto NSCam::v3::pipeline::HwStreamInfoBuilder::IspTuningDataPackNode::
    makeMetaBuilder() -> std::unique_ptr<IMetaStreamInfoBuilderT> {
  return std::make_unique<IspTuningDataPackNodeMetaStreamInfoBuilder>();
}

/******************************************************************************
 *
 ******************************************************************************/
struct PreProcNodeMetaStreamInfoBuilder
    : public PreProcNode::IMetaStreamInfoBuilderT,
      public NSCam::v3::Utils::MetaStreamInfoBuilder {
  auto setPreProcAppMetaDynamic_Default(uint32_t sensorId) -> void override {
    std::string name("App:Meta:PreProc:Dynamic");
    if (sensorId < INT_MAX) {
      // Physical stream
      name += getPhysicalStreamNamePostfix(sensorId);
    }
    setStreamName(std::move(name));
    setStreamId(StreamIdUtils::getPreProcAppDynamic(sensorId));
    setStreamType(eSTREAMTYPE_META_INOUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
  auto setPreProcHalMetaDynamic_Default(uint32_t sensorId) -> void override {
    setStreamName("Hal:Meta:PreProc:Dynamic");
    setStreamId(StreamIdUtils::getPreProcHalDynamic(sensorId));
    setStreamType(eSTREAMTYPE_META_INOUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
  auto setPreProcEarlyHalMetaDynamic_Default(uint32_t sensorId)
    -> void override {
    setStreamName("Early:Hal:Meta:PreProc:Dynamic");
    setStreamId(StreamIdUtils::getPreProcEarlyHalDynamic(sensorId));
    setStreamType(eSTREAMTYPE_META_INOUT);
    setMaxBufNum(10);
    setMinInitBufNum(1);
  }
};
auto NSCam::v3::pipeline::HwStreamInfoBuilder::PreProcNode::
    makeMetaBuilder() -> std::unique_ptr<IMetaStreamInfoBuilderT> {
  return std::make_unique<PreProcNodeMetaStreamInfoBuilder>();
}

};  // namespace HwStreamInfoBuilder
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
