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
/* MediaTek Inc. (C) 2022. All rights reserved.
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
#define LOG_TAG "MtkCam/CoreDeviceWPE"

#include "coredev/CoreDeviceWPEImpl.h"

#include <optional>
#include <vector>
#include <memory>
#include <mutex>
#include <string>
#include <array>
#include <atomic>
#include <algorithm>
#include <utility>

#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/def/ImageFormat.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_POSTPROC_WPE);

#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) \
  CAM_ULOGM_FATAL(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)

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
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)

#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)

#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define CAM_TRACE_BEGIN_IF(cond, ...)       \
  do {                                      \
    if ((cond)) {                           \
      CAM_TRACE_BEGIN(__VA_ARGS__);         \
    }                                       \
  } while (0)

#define CAM_TRACE_END_IF(cond)              \
  do {                                      \
    if ((cond)) {                           \
      CAM_TRACE_END();                      \
    }                                       \
  } while (0)

#define CAM_TRACE_ASYNC_BEGIN_IF(cond, ...) \
  do {                                      \
    if ((cond)) {                           \
      CAM_TRACE_ASYNC_BEGIN(__VA_ARGS__);   \
    }                                       \
  } while (0)

#define CAM_TRACE_ASYNC_END_IF(cond, ...)   \
  do {                                      \
    if ((cond)) {                           \
      CAM_TRACE_ASYNC_END(__VA_ARGS__);     \
    }                                       \
  } while (0)

#define Core_OK 0
#define Core_Fail -1

using std::literals::chrono_literals::operator""ms;
using NSCam::Utils::Format::queryPlaneBitsPerPixel;

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

std::atomic<uint32_t> CoreDeviceWPEImpl::gUserIdCnt = 0;

static enum PQSerialID { WDMAO_SID = 0x01, WROTO_SID = 0x02 };

static constexpr char WPE_PROPERTY_TRACE[] =
      "vendor.debug.camera.coredevice.wpe.trace";

static constexpr char WPE_PROPERTY_DEBUG[] =
      "vendor.debug.camera.coredevice.wpe.dump";

static constexpr char WPE_PROPERTY_IMGDUMP_PREFRAME[] =
      "vendor.debug.camera.coredevice.wpe.dump.perframe.control";

static constexpr char WPE_PROPERTY_NDD_ALWAYS_DUMP[] =
      "vendor.debug.camera.coredevice.wpe.ndd.perframe";

static constexpr char WPE_PROPERTY_DRAW_DEBUG[] =
      "vendor.debug.camera.coredevice.wpe.draw";

static constexpr char WPE_PROPERTY_HDR10P_DEBUG[] =
      "vendor.debug.camera.coredevice.wpe.hdr10p.debug";

static constexpr char WPE_PROPERTY_BUFFER_POOL_BASE_NUM[] =
      "vendor.debug.camera.coredevice.wpe.bufferpool.basenum";

static constexpr char WPE_LOCK_BUFFER_NAME[] = "coreDeviceWPE";

static constexpr char WPE_LOCK_BUFFER_NAME_WARP[] = "coreDeviceWPE_warp";

static constexpr char WPE_LOCK_BUFFER_NAME_TUNING[] = "coreDeviceWPE_tuning";

static constexpr char WPE_LOCK_BUFFER_NAME_CTRLMETA[] =
      "coreDeviceWPE_ctrlMeta";

static constexpr int WPE_LOCK_BUFFER_USAGE_HWR =
      mcam::eBUFFER_USAGE_HW_CAMERA_READ;

static constexpr int WPE_LOCK_BUFFER_USAGE_HWR_SWR =
      mcam::eBUFFER_USAGE_SW_READ_OFTEN |
      mcam::eBUFFER_USAGE_HW_CAMERA_READ;

static constexpr int WPE_LOCK_BUFFER_USAGE_HWR_SWRW =
      mcam::eBUFFER_USAGE_SW_READ_OFTEN |
      mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
      mcam::eBUFFER_USAGE_HW_CAMERA_READ;

static constexpr int WPE_LOCK_BUFFER_USAGE_SWRW =
      mcam::eBUFFER_USAGE_SW_READ_OFTEN |
      mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;


static constexpr int WPE_WARP_STRIDE_IN_PIXEL = 4;

static constexpr int WIDTH_4K = 3840;

static constexpr size_t HDR10P_DEBUG_SIZE = 10;

static inline std::string getTraceName(
      const std::string& user,
      const std::string& postfix,
      const uint32_t reqNo) {
  return user + "-" + postfix + "|R" + std::to_string(reqNo);
}

static inline std::string getTraceName(
      const std::string& user,
      const std::string& postfix) {
  return user + "-" + postfix;
}

static inline int padToValue(int value, int size) {
  return (((size + (value - 1)) / value) * value);
}

static constexpr int CROP_FLOAT_COEEF = (1 << 20);

static void dumpWarpMapInLog(mcam::IImageBuffer* buf) {
  if (buf == nullptr) {
    MY_LOGE("get warp map buffer failed");
    return;
  }

  char* ptrX = reinterpret_cast<char*>(buf->getBufVA(0));
  char* ptrY = reinterpret_cast<char*>(buf->getBufVA(1));
  int32_t const bufSize = buf->getBufSizeInBytes(0);
  std::string xValueInByte(""), yValueInByte("");
  for (int i = 0; i < bufSize; ++i) {
    auto value = *(ptrX + i);
    xValueInByte += "[" + std::to_string(i) + "]" +
                    std::to_string(value) + " ";
  }
  MY_LOGD("warpMap X value in byte={%s}", xValueInByte.c_str());
  for (int i = 0; i < bufSize; ++i) {
    auto value = *(ptrY + i);
    yValueInByte += "[" + std::to_string(i) + "]" +
                    std::to_string(value) + " ";
  }
  MY_LOGD("warpMap Y value in byte={%s}", yValueInByte.c_str());

  int* pBufferVA_x = reinterpret_cast<int*>(buf->getBufVA(0));
  int* pBufferVA_y = reinterpret_cast<int*>(buf->getBufVA(1));
  auto sizeInPixel = buf->getBufStridesInPixel(0) * buf->getImgSize().h;
  std::string xValueInPixel(""), yValueInPixel("");
  for (int i = 0; i < sizeInPixel; ++i) {
    auto value = pBufferVA_x[i];
    xValueInPixel += "[" + std::to_string(i) + "]" +
                     std::to_string(value) + " ";
  }
  MY_LOGD("warpMap X value in pixel={%s}", xValueInPixel.c_str());
  for (int i = 0; i < sizeInPixel; ++i) {
    auto value = pBufferVA_y[i];
    yValueInPixel += "[" + std::to_string(i) + "]" +
                     std::to_string(value) + " ";
  }
  MY_LOGD("warpMap Y value in pixel={%s}", yValueInPixel.c_str());
}
static NSCam::EImageFormat toUnpakFmt(const NSCam::EImageFormat fmt) {
  switch (fmt) {
    case NSCam::eImgFmt_UFBC_NV12:
      return NSCam::eImgFmt_NV12;
    case NSCam::eImgFmt_UFBC_NV21:
      return NSCam::eImgFmt_NV21;
    case NSCam::eImgFmt_UFBC_YUV_P010:
      return NSCam::eImgFmt_YUV_P010;
    case NSCam::eImgFmt_UFBC_YVU_P010:
      return NSCam::eImgFmt_YVU_P010;
    case NSCam::eImgFmt_UFBC_YUV_P012:
      return NSCam::eImgFmt_YUV_P012;
    case NSCam::eImgFmt_UFBC_YVU_P012:
      return NSCam::eImgFmt_YVU_P012;
    default:
      MY_LOGE("currently not support format: %d", fmt);
      return NSCam::eImgFmt_UNKNOWN;
  }
}


CoreDeviceWPEImpl::ConfigWPE::ConfigWPE(
      uint32_t const userId,
      InternalStreamConfig const& config,
      ConfigResult& result,
      bool enableLog,
      bool dumpImage)
    : mUserId(userId)
    , mEnableLog(enableLog)
    , mDumpImage(dumpImage)
    , mEnableLogDebugLevel(
        NSCam::Utils::ULog::ULogger::isNormalDetailsEnabled(
            NSCam::Utils::ULog::getULogModuleId(__ULOG_MODULE_ID),
            NSCam::Utils::ULog::DETAILS_DEBUG)) {
  bool ret = true;
  ret = ret && generateUserName();
  ret = ret && determineNddSetting();
  ret = ret && determineOdtSetting(config);
  ret = ret && determineDrawDebug();
  ret = ret && parseInputStreams(config);
  ret = ret && determineIspHal();
  ret = ret && parseAppMetas(config);
  ret = ret && parseStreamMetas(config);
  ret = ret && determineFeatureControl();
  ret = ret && determineWarpMapSetting();
  ret = ret && checkWarpMapSetting();
  ret = ret && determineHdr10pSetting(config, result);
  ret = ret && determineWorstBatchNum();
  ret = ret && createBufferPools();
  mIsValid = ret;

  auto toString_map = [](const auto& map) -> std::string {
    if (map.empty())
      return std::string("X");
    std::string str = "";
    for (const auto& [idx, content] : map)
      str += "[" + std::to_string(idx) + "]" + std::to_string(content) + " ";
    return str;
  };

  auto toString_vector = [](const auto& vec) -> std::string {
    if (vec.empty())
      return std::string("X");
    std::string str = "";
    for (const auto& it : vec)
      str += std::to_string(it) + " ";
    return str;
  };

  auto toString_warpMaps = [](const auto& warpMapSizes) -> std::string {
    if (warpMapSizes.empty())
      return std::string("X");
    std::string str = "";
    for (const auto& [id, size] : warpMapSizes)
      str += "[" + std::to_string(id) + "]:(" + std::to_string(size.w) + "x" +
             std::to_string(size.h) + ") ";
    return str;
  };

  auto toString_warpMapInfos = [](const auto& infos) -> std::string {
    if (infos.empty())
      return std::string("X");
    std::string str = "";
    for (const auto& [id, pInfo] : infos) {
      str += "[" + std::to_string(id) + "]:(" +
             std::to_string(pInfo->warpMapSizeFromTag.w) + "x" +
             std::to_string(pInfo->warpMapSizeFromTag.h) + ", " +
             std::to_string(pInfo->warpMapBufSize.w) + "x" +
             std::to_string(pInfo->warpMapBufSize.h) + ") ";
    }

    return str;
  };

  MY_LOGI(
      "[%u] Config Info: mUserName=%s, mIsValid=%d, SensorId[0]=%d, "
      "mpNdd=%p, mEnableNddAlwaysDump=%d, mpOdt=%p, mpDraw=%p, "
      "mSourceStream2SensorId={%s}, mSourceWorstSize=%dx%d, "
      "mWorstBatchNum=%" PRIu32 ", warp map stream={%s}, mEnableWarpMapTag=%d, "
      "mShareWarpMapSizeFromTag=%dx%d, mShareWarpMapBufSize=%dx%d, "
      "mvWarpMapInfos(warp map size, warp map buf size)={%s}, "
      "mFeatureControl(UserSetting=%d, %s), mAutoCropMode=%d, "
      "mbIsHDR = %d, mbUpdateHDR10pMeta = %d, Tccso output streams={%s}",
      mUserId, mUserName.c_str(), mIsValid, config.SensorIdSet[0],
      mpNdd, mEnableNddAlwaysDump, mpOdt.get(), mpDraw.get(),
      toString_map(mSourceStream2SensorId).c_str(),
      mSourceWorstSize.w, mSourceWorstSize.h, mWorstBatchNum,
      toString_warpMaps(mvWarpMapStreamSize).c_str(), mEnableWarpMapTag,
      mShareWarpMapSizeFromTag.w, mShareWarpMapSizeFromTag.h,
      mShareWarpMapBufSize.w, mShareWarpMapBufSize.h,
      toString_warpMapInfos(mvWarpMapInfo).c_str(),
      mFeatureControlUser, toString(mFeatureControl).c_str(), mAutoCropMode,
      mbIsHDR, mbUpdateHDR10pMeta, toString_vector(mvTccsoStreamId).c_str());
}

bool CoreDeviceWPEImpl::ConfigWPE::isValid() const {
  if (!mIsValid) {
    MY_LOGE("[%u] Config Error: %s", mUserId, mDebugMsg.c_str());
  } else if (mEnableLog && !mDebugMsg.empty()) {
    MY_LOGD("[%u] Config Debug: %s", mUserId, mDebugMsg.c_str());
  }
  return mIsValid;
}

bool CoreDeviceWPEImpl::ConfigWPE::generateUserName() {
  mUserName = "wpepq" + std::to_string(mUserId);
  // the size of user name should not greater than 8 and should be unique
  const uint32_t userIdWithLast2Digit = mUserId % 100;
  int ret = snprintf(
        mUserNameIn8Digit, sizeof(mUserNameIn8Digit),
        "wpepq%02u", userIdWithLast2Digit);
  if (ret < 0) {
    appendDebugMsg("generateUserName failed");
    return false;
  }
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::determineNddSetting() {
  mpNdd = NSCam::TuningUtils::INdd::getInstance();
  if (mpNdd && mpNdd->is_enable_ndd()) {
    auto enableAlwaysDump = NSCam::Utils::Properties::property_get_int32(
          WPE_PROPERTY_NDD_ALWAYS_DUMP, 0);
    if (enableAlwaysDump > 0)
      mEnableNddAlwaysDump = true;
  } else {
    if (mpNdd == nullptr) {
      appendDebugMsg("get Ndd instance failed");
    } else {
      appendDebugMsg("disable Ndd");
    }
    mpNdd = nullptr;
  }
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::determineOdtSetting(
      InternalStreamConfig const& config) {
  mpOdt = TuningUtils::IOdtUtils::getInstance(
        static_cast<uint32_t>(config.SensorIdSet[0]));
  if (!mpOdt)
    appendDebugMsg("get Odt instance failed");
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::determineDrawDebug() {
  if (NSCam::Utils::Properties::property_get_int32(
          WPE_PROPERTY_DRAW_DEBUG, 0)) {
    mpDraw = std::make_shared<P2DrawIDMgr>();
    if (mpDraw) {
      mpDraw->setName(mUserName);
    }
  }

  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::parseInputStreams(
      InternalStreamConfig const& config) {
  for (auto&& it : config.vInputInfo) {
    if (it.first < eSTREAMID_END_OF_APP) {
      const auto& imgSize = it.second->getImgSize();
      if (it.second->getImgFormat() == eImgFmt_WARP_2PLANE) {
        mvWarpMapStreamSize.emplace(it.first, imgSize);
        continue;
      }
      mSourceStream2SensorId.emplace(it.first, -1);
      mSourceStreamInfo.emplace(it.first, it.second);
      // store the largest source size
      if (imgSize.w > mSourceWorstSize.w) mSourceWorstSize.w = imgSize.w;
      if (imgSize.h > mSourceWorstSize.h) mSourceWorstSize.h = imgSize.h;
    }
  }
  for (auto&& [sensorId, configStreamInfo] : config.vSensorMapInfo) {
    for (auto&& pStreamInfo : configStreamInfo.vInput) {
      if (pStreamInfo == nullptr) {
        appendDebugMsg("pStreamInfo == nullptr");
        return false;
      }
      const auto& streamId = pStreamInfo->getStreamId();
      auto it = mSourceStream2SensorId.find(streamId);
      if (it != mSourceStream2SensorId.end())
        it->second = sensorId;
    }
  }
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::determineIspHal() {
  // check all source streams have corresponding physical sensor id
  for (auto&& [streamId, sensorId] : mSourceStream2SensorId) {
    if (sensorId == -1) {
      appendDebugMsg("streamId(" + std::to_string(streamId) +
          ") has not set physical sensor id");
      return false;
    }
    auto it = mSensorId2IspHal.find(sensorId);
    if (it == mSensorId2IspHal.end()) {
      auto pIspHal = mtk::ispcf::IHalISPAdapter::createInstance(sensorId,
             DEFAULT_USER_ID);
      if (pIspHal == nullptr) {
        appendDebugMsg("create Isp Hal failed");
        return false;
      }
      mSensorId2IspHal.emplace(sensorId, pIspHal);
    }
  }
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::determineHdr10pSetting(
      InternalStreamConfig const& config,
      ConfigResult& result) {
  for (auto const& it : config.vOutputInfo) {
    if (hdr10::isHdrStandard(it.second->getDynamicRangeProfile())) {
      mbIsHDR = true;
      break;
    }
  }
  if (mbIsHDR) {
    for (auto const& it : config.vOutputInfo) {
      auto streamId = it.first;
      auto useCase = it.second->getStreamUseCase();
      if (useCase ==
          MTK_SCALER_AVAILABLE_STREAM_USE_CASES_POSTPROC_STREAMING_STATISTIC_OUTPUT) {
        result.resultStreams.emplace_back();
        auto& resultStream = result.resultStreams.back();
        resultStream.id = streamId;
        resultStream.overrideFormat = NSCam::eImgFmt_Y8;
        resultStream.overrideSize = MSize(mTccsoColumnNum * sizeof(int32_t), 1);
        resultStream.overrideBufPlanes.count = 1;
        resultStream.overrideBufPlanes.planes[0].rowStrideInBytes =
            resultStream.overrideSize.w *
            queryPlaneBitsPerPixel(NSCam::eImgFmt_Y8, 0) / 8;
        resultStream.overrideBufPlanes.planes[0].sizeInBytes =
            resultStream.overrideBufPlanes.planes[0].rowStrideInBytes;
        mbOutputTccso = true;
        mvTccsoStreamId.push_back(streamId);
      }
    }
    mEnableHDR10pDebug = NSCam::Utils::Properties::property_get_int32(
      WPE_PROPERTY_HDR10P_DEBUG, 0);
  }
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::determineWorstBatchNum() {
  // determine batch num by input source size
  mWorstBatchNum = mSourceStreamInfo.size();
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::createBufferPools() {
  {  // tuning
    mtk_isp_buf_info info;
    if (auto pIspHal = mSensorId2IspHal.begin()->second)
      pIspHal->queryISPBufferInfo(&info);
    if (info.imgsys_streaming_meta_size == 0) {
      MY_LOGW("imgsys_streaming_meta_size == 0, not support PQ");
    } else {
      MY_LOGD("imgsys_streaming_meta_size : %zu",
            info.imgsys_streaming_meta_size);
      ImageBufferPool::ImgBufInfo bufInfo;
      bufInfo.format = NSCam::eImgFmt_ISP_TUNING;
      bufInfo.size = MSize(info.imgsys_streaming_meta_size, 1);
      bufInfo.bufLockUsage = WPE_LOCK_BUFFER_USAGE_HWR_SWRW;
      mPools.mTuningBufferPool = ImageBufferPool::create(
          mUserName.c_str(), "Tuning", bufInfo);
      if (mPools.mTuningBufferPool.get() == nullptr) {
        MY_LOGF("tuning buffer pool create fail");
        return false;
      }
    }
  }

  {  // ctrl meta
    ImageBufferPool::ImgBufInfo info;
    info.format = NSCam::eImgFmt_BLOB;
    info.size = MSize(sizeof(imgsys_control_meta), 1);
    info.bufLockUsage = WPE_LOCK_BUFFER_USAGE_SWRW;

    mPools.mCtrlMetaBufferPool = ImageBufferPool::create(
        mUserName.c_str(), "CtrlMeta", info);
    if (mPools.mCtrlMetaBufferPool.get() == nullptr) {
      MY_LOGF("warp map buffer pool create fail");
      return false;
    }
  }

  // wpeo
  if ((mpNdd != nullptr || mDumpImage) &&
      mFeatureControl == FeatureWPEPQDIP) {
    for (auto const& [id, pStreamInfo] : mSourceStreamInfo) {
      NSCam::EImageFormat allocFormat = static_cast<NSCam::EImageFormat>(
                                          pStreamInfo->getAllocImgFormat());
      if (NSCam::isHalUfbcFormat(allocFormat)) {
        allocFormat = toUnpakFmt(allocFormat);
        if (allocFormat == NSCam::eImgFmt_UNKNOWN) {
          return false;
        }
      }
      ImageBufferPool::ImgBufInfo info;
      info.format = allocFormat;
      info.size = pStreamInfo->getImgSize();
      info.bufLockUsage = pStreamInfo->getUsageForAllocator();
      auto const& bufPlanes = pStreamInfo->getAllocBufPlanes();
      for (size_t i = 0; (i < bufPlanes.count && i < MAXPLANECOUNT); i++) {
        info.strides[i] = bufPlanes.planes[i].rowStrideInBytes;
      }
      std::string bufName = "Wpeo_" + std::to_string(id);
      auto pWpeOutBufferPool = ImageBufferPool::create(
          mUserName.c_str(), bufName.c_str(), info);
      if (pWpeOutBufferPool == nullptr) {
        MY_LOGF("wpeo buffer pool for input(%#" PRIx64 ") create fail", id);
        return false;
      }
      mPools.mvWpeOutBufferPool.emplace(id, pWpeOutBufferPool);
    }
  }

  {  // warp map
    int ret = 0;
    for (auto& [id, pWarpMapInfo] : mvWarpMapInfo) {
      ImageBufferPool::ImgBufInfo info;
      info.format = NSCam::eImgFmt_WARP_2PLANE;
      info.size = pWarpMapInfo->warpMapSizeFromTag;
      info.bufLockUsage = WPE_LOCK_BUFFER_USAGE_HWR_SWRW;
      info.strideAlignInByte = pWarpMapInfo->warpMapBufSize.w *
          queryPlaneBitsPerPixel(NSCam::eImgFmt_WARP_2PLANE, 0) / 8;
      std::string bufName = "Wmp_" + std::to_string(id);
      auto pWarpMapBufferPool = ImageBufferPool::create(
          mUserName.c_str(), bufName.c_str(), info);
      if (pWarpMapBufferPool.get() == nullptr) {
        MY_LOGF("warp map buffer pool create fail");
        return false;
      }
      mPools.mvWarpMapBufferPool.emplace(id, pWarpMapBufferPool);
    }
  }

  {  // tccso
    ImageBufferPool::ImgBufInfo bufInfo;
    bufInfo.format = NSCam::eImgFmt_Y8;
    bufInfo.size = MSize(mTccsoColumnNum * sizeof(int32_t), 1);
    bufInfo.bufLockUsage = WPE_LOCK_BUFFER_USAGE_HWR_SWRW;
    mPools.mTccsoBufferPool = ImageBufferPool::create(
        mUserName.c_str(), "Tccso", bufInfo);
    if (mPools.mTccsoBufferPool.get() == nullptr) {
      MY_LOGF("Tccso buffer pool create fail");
      return false;
    }
  }
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::parseAppMetas(
      InternalStreamConfig const& config) {
  auto const& pAppMeta = config.pConfigureParam.get();
  if (pAppMeta == nullptr) {
    // allows no app metas, but return warning message
    appendDebugMsg("get app meta failed");
    return true;
  }

  auto ret = pAppMeta->burstRead([&](IMetadata::BurstEntry const& entry) {
    // get warp map size
    {
      std::vector<MINT32> warpMapSize;
      if (!entry.readEntries<MINT32>(
               MTK_POSTPROCDEV_WPEPQ_WARPMAP_SIZE, warpMapSize) &&
          warpMapSize.size() == 2) {
        mEnableWarpMapTag = true;
        mShareWarpMapSizeFromTag = NSCam::MSize(warpMapSize[0], warpMapSize[1]);
        mShareWarpMapBufSize = padWarpMapSize(mShareWarpMapSizeFromTag);
      }
    }
    // get feature control
    {
      MUINT8 featureControlUser = FeatureNotSupport;
      if (!entry.readEntry<MUINT8>(
               MTK_POSTPROCDEV_WPEPQ_FEATURE_CONTROL, featureControlUser)) {
        mFeatureControlUser = featureControlUser;
      } else {
        mFeatureControlUser = MTK_POSTPROCDEV_WPEPQ_FEATURE_DEFAULT;
      }
    }
    // get auto crop
    {
      MUINT8 autoCrop = 0;
      if (!entry.readEntry<MUINT8>(
               MTK_POSTPROCDEV_WPEPQ_CONFIG_AUTO_CROP, autoCrop)) {
        mAutoCropMode = autoCrop;
      } else {
        mAutoCropMode = 0;
      }
    }
    // get isCapture
    {
      MUINT8 isCapture = 0;
      if (!entry.readEntry<MUINT8>(
               MTK_SINGLEHW_SETTING_WPEPQ_IS_CAPTURE, isCapture)) {
        MY_LOGD_IF(mEnableLog, "user set isCapture to %d", isCapture);
        mIsCapture = isCapture;
      }
    }
    // get hdr10p enable
    {
      MINT32 bUpdateHDR10p = 0;
      if (!entry.readEntry<MINT32>(
               MTK_POSTPROCDEV_WPEPQ_ENABLE_HDR10_META, bUpdateHDR10p)) {
        mbUpdateHDR10pMeta = bUpdateHDR10p;
        MY_LOGD_IF(mEnableLog, "user set update hdr10 meta to %d",
                   bUpdateHDR10p);
      }
    }
    return 0;
  });
  if (ret != 0) {
    // allows no app metas, but return warning message
    appendDebugMsg("burstRead failed");
  }
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::parseStreamMetas(
      InternalStreamConfig const& config) {
  for (auto [streamId, pMeta] : config.vInputStreamSetting) {
    if (pMeta == nullptr) {
      // allows no stream metas, but return warning message
      appendDebugMsg("get steam(" + std::to_string(streamId) + ") meta failed");
      continue;
    }
    auto ret = pMeta->burstRead([&](IMetadata::BurstEntry const& entry) {
      // get warp map size
      {
        std::vector<MINT32> warpMapSizeVec;
        if (!entry.readEntries<MINT32>(
                MTK_POSTPROCDEV_WPEPQ_WARPMAP_SIZE, warpMapSizeVec) &&
            warpMapSizeVec.size() == 2) {
          mEnableWarpMapTag = true;
          NSCam::MSize warpMapSize =
              NSCam::MSize(warpMapSizeVec[0], warpMapSizeVec[1]);
          addWarpMapInfo(streamId, warpMapSize, padWarpMapSize(warpMapSize));
        }
      }
      return 0;
    });
    if (ret != 0) {
      // allows no stream metas, but return warning message
      appendDebugMsg("stream(" + std::to_string(streamId) +
                     ") burstRead failed");
    }
  }
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::addWarpMapInfo(
      StreamId_T id, NSCam::MSize warpMapSize, NSCam::MSize warpMapBufSize) {
  auto pWarpMapInfo = std::make_shared<WarpMapInfo>();
  pWarpMapInfo->warpMapSizeFromTag = warpMapSize;
  pWarpMapInfo->warpMapBufSize = warpMapBufSize;
  mvWarpMapInfo.emplace(id, pWarpMapInfo);

  return true;
}

NSCam::MSize CoreDeviceWPEImpl::ConfigWPE::padWarpMapSize(
      NSCam::MSize warpMapSize) {
  NSCam::MSize warpMapBufSize;
  if (warpMapSize.w % WPE_WARP_STRIDE_IN_PIXEL == 0) {
    warpMapBufSize = warpMapSize;
  } else {
    warpMapBufSize.w = padToValue(
        WPE_WARP_STRIDE_IN_PIXEL, warpMapSize.w);
    warpMapBufSize.h = warpMapSize.h;
    MY_LOGD_IF(mEnableLog, "warpMapSizeFromTag=%dx%d, width need %d "
                           "pixel align", warpMapSize.w, warpMapSize.h,
                           WPE_WARP_STRIDE_IN_PIXEL);
  }

  return warpMapBufSize;
}

bool CoreDeviceWPEImpl::ConfigWPE::determineFeatureControl() {
  bool hasConfigWarpMap = (!mvWarpMapStreamSize.empty()) || mEnableWarpMapTag;
  if (mFeatureControlUser == MTK_POSTPROCDEV_WPEPQ_FEATURE_DEFAULT) {
    // default feature control is designed for forward compatibility.
    if (hasConfigWarpMap) {
      mFeatureControl = FeatureWPEPQDIP;
    } else {
      // user not bring the setting of warp map, use pq-dip only
      mFeatureControl = FeaturePQDIP;
    }
  } else if (mFeatureControlUser == MTK_POSTPROCDEV_WPEPQ_FEATURE_WPE) {
    mFeatureControl = FeatureWPE;
  } else if (mFeatureControlUser == MTK_POSTPROCDEV_WPEPQ_FEATURE_PQDIP) {
    mFeatureControl = FeaturePQDIP;
  } else if (mFeatureControlUser ==
                  MTK_POSTPROCDEV_WPEPQ_FEATURE_WPE_PQDIP) {
    mFeatureControl = FeatureWPEPQDIP;
  } else {
    // should not be here
    appendDebugMsg("get feature control not support");
  }

  if (mFeatureControl == FeatureNotSupport) {
    appendDebugMsg("get feature control failed: " + toString(mFeatureControl));
    return false;
  } else if ((mFeatureControl & FeatureWPE) && !hasConfigWarpMap) {
    appendDebugMsg("user has not set warp map");
    return false;
  }
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::determineWarpMapSetting() {
  if (mEnableWarpMapTag) {
    for (auto& [id, _] : mSourceStreamInfo) {
      if (mvWarpMapInfo.count(id) != 0) {
        continue;
      }
      if (mShareWarpMapSizeFromTag != NSCam::MSize(0, 0)) {
        addWarpMapInfo(id, mShareWarpMapSizeFromTag, mShareWarpMapBufSize);
      } else {
        appendDebugMsg("source stream(" + std::to_string(id) + ") "
                       "warp map size not set");
        return false;
      }
    }
  }
  return true;
}

bool CoreDeviceWPEImpl::ConfigWPE::checkWarpMapSetting() {
  bool needWarpMap = mFeatureControl & FeatureWPE;
  if (!needWarpMap)
    return true;

  static constexpr uint32_t warpMapSizeMinWidth = 2;
  static constexpr uint32_t warpMapSizeMaxWidth = 640;
  static constexpr uint32_t warpMapSizeMinHeight = 2;
  static constexpr uint32_t warpMapSizeMaxHeight = 480;

  auto checkSize = [&](NSCam::MSize warpMapBufSize) -> bool {
    if (warpMapBufSize.w < warpMapSizeMinWidth ||
        warpMapBufSize.w > warpMapSizeMaxWidth) {
      appendDebugMsg("warpMap width=" + std::to_string(warpMapBufSize.w) +
          " but limitation is [" + std::to_string(warpMapSizeMinWidth) +
          "," + std::to_string(warpMapSizeMaxWidth) + "]");
      return false;
    }
    if (warpMapBufSize.h < warpMapSizeMinHeight ||
        warpMapBufSize.h > warpMapSizeMaxHeight) {
      appendDebugMsg("warpMap height=" + std::to_string(warpMapBufSize.h) +
          " but limitation is [" + std::to_string(warpMapBufSize.h) +
          "," + std::to_string(warpMapSizeMaxHeight) + "]");
      return false;
    }
    return true;
  };

  if (mvWarpMapStreamSize.size()) {
    // get warp map setting from streams
    for (auto const& it : mvWarpMapStreamSize) {
      if (!checkSize(it.second)) return false;
    }
  } else if (mEnableWarpMapTag) {
    // get warp map setting from a tag
    for (auto const& [_, pWarpMapInfo] : mvWarpMapInfo) {
      if (!checkSize(pWarpMapInfo->warpMapBufSize)) return false;
    }
    if (mShareWarpMapBufSize != NSCam::MSize(0, 0)) {
      if (!checkSize(mShareWarpMapBufSize)) return false;
    }
  } else {
    appendDebugMsg("get warp map failed");
    return false;
  }

  return true;
}

void CoreDeviceWPEImpl::ConfigWPE::appendDebugMsg(const std::string& msg) {
  if (!mEnableLogDebugLevel) {
    return;
  }
  mDebugMsg += msg + " |";
}

CoreDeviceWPEImpl::PerFrameWPE::PerFrameWPE(
      std::shared_ptr<ConfigWPE> const& pConfig,
      std::shared_ptr<RequestData> const& pReqData,
      bool enableLog)
    : mpConfig(pConfig)
    , mEnableLog(enableLog)
    , mEnableLogDebugLevel(
        NSCam::Utils::ULog::ULogger::isNormalDetailsEnabled(
            NSCam::Utils::ULog::getULogModuleId(__ULOG_MODULE_ID),
            NSCam::Utils::ULog::DETAILS_DEBUG)) {
  bool ret = true;
  auto const& reqNo = pReqData->mRequestNo;
  ret = ret && checkConfig();
  ret = ret && parseInputSource(pReqData);
  ret = ret && determineHardware();
  ret = ret && checkInputSize(pReqData);
  ret = ret && checkOutputSize(pReqData);
  ret = ret && parseAppMetas(pReqData);
  ret = ret && parseBufferSettings(pReqData);
  ret = ret && determinePQDIPInfo(pReqData);
  ret = ret && determineTccsoInfo(pReqData);
  /// should be checked after all mUserCrops are set.
  ret = ret && checkUserCrop();
  mIsValid = ret;

  auto toString_opt_size = [](
        std::optional<NSCam::MSize> const& arg) -> std::string {
    if (!arg.has_value()) return std::string("X");
    std::string str("");
    str += std::to_string(arg.value().w) + "x" + std::to_string(arg.value().h);
    return str;
  };
  auto toString_opt_crop = [](
        std::optional<std::array<float, 4>> const& arg) -> std::string {
    if (!arg.has_value()) return std::string("X");
    std::string str("");
    for (auto const& it : arg.value()) {
      str += std::to_string(it) + ",";
    }
    return str;
  };
  auto toString_opt_int = [](auto const& arg) -> std::string {
    if (!arg.has_value()) return std::string("X");
    return std::to_string(arg.value());
  };
  auto toStirng_PQDIPInfos = [&]() -> std::string {
    if (mPQDIPInfos.size() == 0) return std::string("X");
    std::string str("");
    for (auto const& it : mPQDIPInfos) {
      str += "streamId=" + std::to_string(it.streamId) +
            " bufType=" + std::to_string(it.bufType) +
            " imgSize=" + std::to_string(it.imgSize.w) +
            "x" + std::to_string(it.imgSize.h) + " tccso streamId=" +
            std::to_string(it.tccsoStreamId)+ " bufSetting={";
      if (auto p = it.pParsedBufSetting) {
        str += "mUserCrop=" + toString_opt_crop(p->mUserCrop) +
               " mFlip=" + toString_opt_int(p->mFlip) +
               " mRotate=" + toString_opt_int(p->mRotate) +
               " mPQDIPOut=" + toString_opt_int(p->mPQDIPOut) + "}";
      } else {
        str += "X}";
      }
      str += " |";
    }
    return str;
  };

  MY_LOGI_IF(
      (!mIsValid || mEnableLog),
      "[%u] PerFrame Info: R%u mIsValid=%d, input source(%" PRId64 ")=%dx%d, "
      "mPQDIPInfos={%s}, mbUsingWPE=%d, mbUsingPQDIP=%d, mEnableNdd=%d, "
      "mWPEOutputSize={%s}, mUserCrop={%s}, mFlip=%d, mRotate=%d, mFps={%s}, "
      "mPQDIPOut=%d",
      mpConfig->mUserId, reqNo, mIsValid, mSourceStreamId,
      mSourceImgSize.w, mSourceImgSize.h, toStirng_PQDIPInfos().c_str(),
      mbUsingWPE, mbUsingPQDIP, mEnableNdd,
      toString_opt_size(mWPEOutputSize).c_str(),
      toString_opt_crop(mUserCrop).c_str(), mFlip, mRotate,
      toString_opt_int(mFps).c_str(), mPQDIPOut);
}

bool CoreDeviceWPEImpl::PerFrameWPE::isValid() const {
  if (!mIsValid) {
    MY_LOGE("[%u] PerFrame Error: %s", mpConfig->mUserId, mDebugMsg.c_str());
  } else if (mEnableLog && !mDebugMsg.empty()) {
    MY_LOGD("[%u] PerFrame Debug: %s", mpConfig->mUserId, mDebugMsg.c_str());
  }
  return mIsValid;
}

bool CoreDeviceWPEImpl::PerFrameWPE::checkConfig() {
  if (mpConfig == nullptr) {
    appendDebugMsg("get config failed");
    return false;
  }
  return true;
}

bool CoreDeviceWPEImpl::PerFrameWPE::parseInputSource(
      std::shared_ptr<RequestData> const& pReqData) {
  for (const auto& [streamId, sensorId] : mpConfig->mSourceStream2SensorId) {
    auto it = pReqData->mInBufs.find(streamId);
    if (it != pReqData->mInBufs.end()) {
      mSourceStreamId = streamId;
      mSourceImgSize = NSCam::MSize(it->second->getImgSize());

      auto it2 = mpConfig->mSensorId2IspHal.find(sensorId);
      if (it2 != mpConfig->mSensorId2IspHal.end())
        mpIspHal = it2->second;
      continue;
    }
  }
  if (mSourceStreamId == -1) {
    appendDebugMsg("get source image failed");
    return false;
  }
  return true;
}

bool CoreDeviceWPEImpl::PerFrameWPE::checkInputSize(
      std::shared_ptr<RequestData> const& pReqData) {
  auto const inSize = pReqData->mInBufs.size();
  if (mbUsingWPE && !mpConfig->mEnableWarpMapTag) {
    // need input source image & warp map
    if (inSize > 2) {
      appendDebugMsg("invalid input size=" + std::to_string(inSize) +
                     ", should be input source & warp map");
      return false;
    }
  } else {
    // need input source image only
    if (inSize > 1) {
      appendDebugMsg("invalid input size=" + std::to_string(inSize) +
                     ", should be input source only");
      return false;
    }
  }
  return true;
}

bool CoreDeviceWPEImpl::PerFrameWPE::checkOutputSize(
      std::shared_ptr<RequestData> const& pReqData) {
  auto const outSize = pReqData->mOutBufs.size();
  if (mbUsingWPE && !mbUsingPQDIP) {
    // need output WPE
    if (outSize == 0 || outSize > 1) {
      appendDebugMsg("invalid WPE output size=" + std::to_string(outSize));
      return false;
    }
  } else {
    // need output PQDIP (max two output image & two output statistic)
    if (outSize > 4) {
      appendDebugMsg("invalid PQDIP output size=" + std::to_string(outSize));
      return false;
    }
  }
  return true;
}

bool CoreDeviceWPEImpl::PerFrameWPE::determineHardware() {
  mbUsingWPE = mpConfig->mFeatureControl & FeatureWPE;
  mbUsingPQDIP = mpConfig->mFeatureControl & FeaturePQDIP;
  return true;
}

bool CoreDeviceWPEImpl::PerFrameWPE::parseAppMetas(
      std::shared_ptr<RequestData> const& pReqData) {
  auto const& pAppMeta = pReqData->mpAppControl.get();
  if (pAppMeta == nullptr) {
    // allows no app metas, but return warning message
    appendDebugMsg("get app meta failed");
    return true;
  }
  if (mpConfig->mEnableNddAlwaysDump) {
    // set mEnableNdd to enable if always dump is set at config
    // note that this should be done outside IMetadata::burstRead
    mEnableNdd = 1;
  }

  auto ret = pAppMeta->burstRead([&](IMetadata::BurstEntry const& entry) {
    // get enable Ndd dump
    if (!mEnableNdd) {
      entry.readEntry<MINT32>(MTK_POSTPROCDEV_WPEPQ_ENABLE_DUMP, mEnableNdd);
    }
    // get wpe(hardware) output size
    if (mbUsingWPE) {
      std::vector<MINT64> outSize;
      std::vector<MINT32> outSizeInt32;
      if (!entry.readEntries<MINT64>(
               MTK_POSTPROCDEV_WPEPQ_WPE_OUTPUT_SIZE, outSize) &&
          outSize.size() == 2) {
        mWPEOutputSize = std::optional<NSCam::MSize>({
                            static_cast<int32_t>(outSize[0]),
                            static_cast<int32_t>(outSize[1])});
      } else if (!entry.readEntries<MINT32>(
               MTK_SINGLEHW_SETTING_WPEPQ_WPE_OUTPUT_SIZE, outSizeInt32) &&
          outSizeInt32.size() == 2) {
        mWPEOutputSize = std::optional<NSCam::MSize>({
                            static_cast<int32_t>(outSizeInt32[0]),
                            static_cast<int32_t>(outSizeInt32[1])});
      } else {
        mWPEOutputSize = std::nullopt;
      }
    }
    // get crop
    {
      std::vector<MFLOAT> userCropFloat;
      std::vector<MINT32> userCropInt;
      if (!entry.readEntries<MFLOAT>(
            MTK_POSTPROCDEV_WPEPQ_CROP_INFO_FLOAT, userCropFloat) &&
          userCropFloat.size() == 4) {
        mUserCrop = std::optional<std::array<MFLOAT, 4>>({
              userCropFloat[0], userCropFloat[1],
              userCropFloat[2], userCropFloat[3]});
      } else if (!entry.readEntries<MINT32>(
            MTK_POSTPROCDEV_WPEPQ_CROP_INFO, userCropInt) &&
          userCropInt.size() == 4) {
        mUserCrop = std::optional<std::array<MFLOAT, 4>>({
              static_cast<MFLOAT>(userCropInt[0]),
              static_cast<MFLOAT>(userCropInt[1]),
              static_cast<MFLOAT>(userCropInt[2]),
              static_cast<MFLOAT>(userCropInt[3])});
      } else {
        mUserCrop = std::nullopt;
      }
    }
    // get flip
    {
      MUINT8 flip = 0;
      if (!entry.readEntry<MUINT8>(MTK_POSTPROCDEV_WPEPQ_FLIP, flip)) {
        mFlip = flip;
      } else {
        mFlip = 0;
      }
    }
    // get rotate
    {
      MUINT8 rotate = 0;
      if (!entry.readEntry<MUINT8>(MTK_POSTPROCDEV_WPEPQ_ROTATE, rotate)) {
        mRotate = rotate;
      } else {
        mRotate = MTK_POSTPROCDEV_WPEPQ_ROTATE_NONE;
      }
    }
    // get fps
    {
      MINT32 fps = 0;
      if (!entry.readEntry<MINT32>(MTK_POSTPROCDEV_WPEPQ_FPS, fps)) {
        mFps = std::optional<int32_t>{fps};
      } else {
        mFps = std::nullopt;
      }
    }
    // get PQDIP out
    {
      MUINT8 PQDIPOut = 0;
      if (!entry.readEntry<MUINT8>(
               MTK_POSTPROCDEV_WPEPQ_PQDIP_OUT_CONTROL, PQDIPOut)) {
        mPQDIPOut = PQDIPOut;
      } else {
        mPQDIPOut = MTK_POSTPROCDEV_WPEPQ_PQDIP_OUT_A;
      }
    }
    return 0;
  });
  if (ret != 0) {
    // allows no app metas, but return warning message
    appendDebugMsg("burstRead failed");
  }
  return true;
}

bool CoreDeviceWPEImpl::PerFrameWPE::parseBufferSettings(
      std::shared_ptr<RequestData> const& pReqData) {
  for (auto const& it : pReqData->mBufferSettings) {
    auto const streamId = it.first;
    auto const bufSetting = it.second.get();
    if (bufSetting == nullptr) {
      // allows no bufSetting, but return warning message
      appendDebugMsg("streamId=" + std::to_string(streamId) +
          " get bufSetting failed");
      return true;
    }
    auto pParsedBufSetting = std::make_shared<ParsedBufSetting>();
    auto ret = bufSetting->burstRead([&](IMetadata::BurstEntry const& entry) {
      // parse only MTK_POSTPROCDEV_WPEPQ_STATISTIC_OUT_CONTROL when it's tccso
      // stream
      auto sIdIter = std::find(mpConfig->mvTccsoStreamId.begin(),
                               mpConfig->mvTccsoStreamId.end(),
                               streamId);
      if (sIdIter != mpConfig->mvTccsoStreamId.end()) {
        // get Tccso out
        MUINT8 tccsoOut = 0;
        if (!entry.readEntry<MUINT8>(
                MTK_POSTPROCDEV_WPEPQ_STATISTIC_OUT_CONTROL, tccsoOut)) {
          pParsedBufSetting->mTccsoOut = std::optional<uint8_t>{tccsoOut};
        } else {
          pParsedBufSetting->mTccsoOut = std::nullopt;
        }
        mParsedBufSettings.emplace(streamId, pParsedBufSetting);
        return 0;
      }
      // get flip
      {
        MUINT8 flip = 0;
        if (!entry.readEntry<MUINT8>(MTK_POSTPROCDEV_WPEPQ_FLIP, flip)) {
          pParsedBufSetting->mFlip = std::optional<uint8_t>{flip};
        } else {
          pParsedBufSetting->mFlip = std::nullopt;
        }
      }
      // get rotate
      {
        MUINT8 rotate = 0;
        if (!entry.readEntry<MUINT8>(MTK_POSTPROCDEV_WPEPQ_ROTATE, rotate)) {
          pParsedBufSetting->mRotate = std::optional<uint8_t>{rotate};
        } else {
          pParsedBufSetting->mRotate = std::nullopt;
        }
      }
      // get crop
      {
        std::vector<MFLOAT> userCropFloat;
        std::vector<MINT32> userCropInt;
        if (!entry.readEntries<MFLOAT>(
              MTK_POSTPROCDEV_WPEPQ_CROP_INFO_FLOAT, userCropFloat) &&
            userCropFloat.size() == 4) {
          pParsedBufSetting->mUserCrop = std::optional<std::array<MFLOAT, 4>>({
                userCropFloat[0], userCropFloat[1],
                userCropFloat[2], userCropFloat[3]});
        } else if (!entry.readEntries<MINT32>(
              MTK_POSTPROCDEV_WPEPQ_CROP_INFO, userCropInt) &&
            userCropInt.size() == 4) {
          pParsedBufSetting->mUserCrop = std::optional<std::array<MFLOAT, 4>>({
                static_cast<MFLOAT>(userCropInt[0]),
                static_cast<MFLOAT>(userCropInt[1]),
                static_cast<MFLOAT>(userCropInt[2]),
                static_cast<MFLOAT>(userCropInt[3])});
        } else {
          pParsedBufSetting->mUserCrop = std::nullopt;
        }
      }
      // get PQDIP out
      {
        MUINT8 PQDIPOut = 0;
        if (!entry.readEntry<MUINT8>(
                MTK_POSTPROCDEV_WPEPQ_PQDIP_OUT_CONTROL, PQDIPOut)) {
          pParsedBufSetting->mPQDIPOut = std::optional<uint8_t>{PQDIPOut};
        } else {
          pParsedBufSetting->mPQDIPOut = std::nullopt;
        }
      }
      mParsedBufSettings.emplace(streamId, pParsedBufSetting);
      return 0;
    });
    if (ret != 0) {
      // allows no bufSetting, but return warning message
      appendDebugMsg("streamId=" + std::to_string(streamId) +
          " burstRead failed");
    }
  }
  return true;
}

bool CoreDeviceWPEImpl::PerFrameWPE::determinePQDIPInfo(
      std::shared_ptr<RequestData> const& pReqData) {
  if (!mbUsingPQDIP) {
    return true;
  }
  bool portAInUse = false;  // TYPE_WDMAO
  bool portBInUse = false;  // TYPE_WROTO
  uint8_t i = 0;
  mPQDIPInfos.clear();
  for (auto const& it : pReqData->mOutBufs) {
    auto const streamId = it.first;
    // create PQDIP info only for image stream
    auto sIdIter = std::find(mpConfig->mvTccsoStreamId.begin(),
                             mpConfig->mvTccsoStreamId.end(),
                             streamId);
    if (sIdIter != mpConfig->mvTccsoStreamId.end()) {
      continue;
    }
    PQDIPPortInfo info;
    info.streamId = streamId;
    info.imgSize = it.second->getImgSize();
    auto const iter = mParsedBufSettings.find(streamId);
    if (iter == mParsedBufSettings.end()) {
      // allows no bufSetting, but return warning message
      appendDebugMsg("streamId=" + std::to_string(streamId) +
          " get mParsedBufSettings failed");
      info.pParsedBufSetting = nullptr;
    } else {
      info.pParsedBufSetting = iter->second;
    }

    if (info.pParsedBufSetting != nullptr &&
        info.pParsedBufSetting->mPQDIPOut.has_value()) {
      // use preference from bufSetting
      auto const& phyPQDIPOut = info.pParsedBufSetting->mPQDIPOut.value();
      if (phyPQDIPOut == MTK_POSTPROCDEV_WPEPQ_PQDIP_OUT_A) {
        if (!portAInUse) {
          info.bufType = TYPE_WDMAO;
          portAInUse = true;
        } else {
          appendDebugMsg("WDMAO has already in use");
          return false;
        }
      } else if (phyPQDIPOut == MTK_POSTPROCDEV_WPEPQ_PQDIP_OUT_B) {
        if (!portBInUse) {
          info.bufType = TYPE_WROTO;
          portBInUse = true;
        } else {
          appendDebugMsg("WROTO has already in use");
          return false;
        }
      } else {
        appendDebugMsg("unknown port setting");
        return false;
      }
    } else {
      // use preference from appMeta or default (A -> B)
      if (mPQDIPOut == MTK_POSTPROCDEV_WPEPQ_PQDIP_OUT_A) {
        if (!portAInUse) {
          info.bufType = TYPE_WDMAO;
          portAInUse = true;
        } else if (!portBInUse) {
          info.bufType = TYPE_WROTO;
          portBInUse = true;
        } else {
          appendDebugMsg("both ports have already in use");
          return false;
        }
      } else if (mPQDIPOut == MTK_POSTPROCDEV_WPEPQ_PQDIP_OUT_B) {
        if (!portBInUse) {
          info.bufType = TYPE_WROTO;
          portBInUse = true;
        } else if (!portAInUse) {
          info.bufType = TYPE_WDMAO;
          portAInUse = true;
        } else {
          appendDebugMsg("both ports have already in use");
          return false;
        }
      } else {
        appendDebugMsg("unknown port setting");
        return false;
      }
    }
    mPQDIPInfos.emplace_back(info);
    i++;
  }
  return true;
}

bool CoreDeviceWPEImpl::PerFrameWPE::determineTccsoInfo(
      std::shared_ptr<RequestData> const& pReqData) {
  if (!mpConfig->mbIsHDR) {
    return true;
  }
  for (auto& id : mpConfig->mvTccsoStreamId) {
    auto outBufIter = pReqData->mOutBufs.find(id);
    if (outBufIter == pReqData->mOutBufs.end()) {
      continue;
    }
    if (mPQDIPInfos.size() == 1) {
      // assign tccso stream id directly when only one output stream
      mPQDIPInfos[0].tccsoStreamId = id;
      return true;
    } else {
      auto const iter = mParsedBufSettings.find(id);
      if (iter == mParsedBufSettings.end()) {
        appendDebugMsg("streamId=" + std::to_string(id) +
            " get mParsedBufSettings failed");
        return false;
      }
      auto& pBufSettings = iter->second;
      if (pBufSettings->mTccsoOut.has_value()) {
        auto const& tccsoOut = pBufSettings->mTccsoOut.value();
        for (auto& pqInfo : mPQDIPInfos) {
          auto pqdipOut = pqInfo.pParsedBufSetting->mPQDIPOut;
          if (!pqdipOut.has_value()) {
            continue;
          }
          if (tccsoOut == pqdipOut) {
            pqInfo.tccsoStreamId = id;
          }
        }
      } else {
        appendDebugMsg("streamId=" + std::to_string(id) +
            " statistic out control is not set");
        return false;
      }
    }
  }

  return true;
}

bool CoreDeviceWPEImpl::PerFrameWPE::checkUserCrop() {
  /// TODO(MTK)
  /// currently only check user crop setting should not be all zeros.
  /// need to add crop position check with PQDIP input image size.
  if (mUserCrop.has_value()) {
    const auto& crop = mUserCrop.value();
    if (crop[0] == 0 && crop[1] == 0 && crop[2] == 0 && crop[3] == 0) {
      appendDebugMsg("mUserCrop(appMeta) is all 0s");
      return false;
    }
  }
  for (const auto& [streamId, pParsedBufSetting] : mParsedBufSettings) {
    if (pParsedBufSetting && pParsedBufSetting->mUserCrop.has_value()) {
      const auto& crop = pParsedBufSetting->mUserCrop.value();
      if (crop[0] == 0 && crop[1] == 0 && crop[2] == 0 && crop[3] == 0) {
        appendDebugMsg("mUserCrop(" + std::to_string(streamId) + ") is all 0s");
        return false;
      }
    }
  }
  return true;
}

void CoreDeviceWPEImpl::PerFrameWPE::appendDebugMsg(const std::string& msg) {
  if (!mEnableLogDebugLevel) {
    return;
  }
  mDebugMsg += msg + " |";
}

CoreDeviceWPEImpl::CoreDeviceWPEImpl(int32_t id)
    : mId(id)
    , mUserId(getUniqueUserId())
    , mTraceLevel(NSCam::Utils::Properties::property_get_int32(
          WPE_PROPERTY_TRACE, 1))
    , mLogLevel(NSCam::Utils::Properties::property_get_int32(
          WPE_PROPERTY_DEBUG, 0)) {
  if (mLogLevel > 0) mOpenLog = true;
  if (mLogLevel >= 2) mDumpImage = true;
  if (mLogLevel >= 3) mDumpWarpMapInLog = true;

  MY_LOGD("[%u] ctor(%p): mLogLevel=%d, mOpenLog=%d, mDumpImage=%d, "
          "mDumpWarpMapInLog=%d",
          mUserId, this, mLogLevel, mOpenLog, mDumpImage, mDumpWarpMapInLog);
}

CoreDeviceWPEImpl::~CoreDeviceWPEImpl() {
  MY_LOGD("[%u] dtor(%p)", mUserId, this);
}

auto CoreDeviceWPEImpl::convertReqToImgParams(
      std::shared_ptr<PerFrameWPE> const& pPerFrame,
      std::shared_ptr<RequestData> const& req,
      ImgParams& enqueParams)
    -> int32_t {
  std::array<std::shared_ptr<mcam::IImageBuffer>, TYPE_NUM> reqBuffers;
  std::vector<NSCam::NSImgStream::PortInfo> inPortInfos;
  std::vector<NSCam::NSImgStream::PortInfo> outPortInfos;
  auto const& pAppMeta = (req->mpAppControl).get();
  auto const& pHalMeta = (req->mvPrivateMeta.begin()->second).get();
  auto frameParams = NSCam::NSImgStream::FrameParams();
  NSCam::MSize pqdipInputSize = NSCam::MSize();
  shared_ptr<mcam::IImageBuffer> tccsoABuffer = nullptr, tccsoBBuffer = nullptr;
  frameParams.mCategory = NSCam::TuningUtils::eCategory::kSTREAMING;
  frameParams.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

  // input source image
  {
    NSCam::NSImgStream::PortInfo src;
    src.mPortIdx = pPerFrame->mbUsingWPE ?
                   NSCam::NSImgStream::IMG_PORT_WPE_WPEI :
                   NSCam::NSImgStream::IMG_PORT_PIMGI;
    auto inputBufType = pPerFrame->mbUsingWPE ? TYPE_WPEI : TYPE_IMGI;
    if (inputBufType == TYPE_IMGI) {
      pqdipInputSize = NSCam::MSize(pPerFrame->mSourceImgSize.w,
                                    pPerFrame->mSourceImgSize.h);
    }

    auto it_inBuf = req->mInBufs.find(pPerFrame->mSourceStreamId);
    if (it_inBuf != req->mInBufs.end()) {
      auto buf = it_inBuf->second->createImageBuffer();
      reqBuffers[inputBufType] = buf;

      // Only allowed SW read write when enabling dump,
      // since there may be one input source sent to two different devices.
      auto const inputBufUsage = (mDumpImage || pPerFrame->mEnableNdd) ?
            WPE_LOCK_BUFFER_USAGE_HWR_SWR : WPE_LOCK_BUFFER_USAGE_HWR;
      buf->lockBuf(mpConfig->mUserName.c_str(), inputBufUsage);
      mBufType2Usage[inputBufType] = inputBufUsage;
      src.mBuffer = buf;
      MY_LOGD_IF(mOpenLog,
          "[%u] In buffer(%" PRId64 ") %dx%d stride(%zu), imgFormat(%d, %s), "
          "buffer heap(%p), color arrangement(%d), color space (%d)",
          mUserId, pPerFrame->mSourceStreamId,
          pPerFrame->mSourceImgSize.w, pPerFrame->mSourceImgSize.h,
          it_inBuf->second->getBufStridesInBytes(0),
          src.mBuffer->getImgFormat(),
          Utils::Format::queryImageFormatName(
              src.mBuffer->getImgFormat()).c_str(),
          src.mBuffer->getImageBufferHeap().get(),
          src.mBuffer->getColorArrangement(), src.mBuffer->getColorSpace());
    }
    inPortInfos.emplace_back(src);
  }

  // input warp map
  if (pPerFrame->mbUsingWPE) {
    StreamId_T warpMapStreamId = -1;
    NSCam::NSImgStream::PortInfo veci;
    veci.mPortIdx = NSCam::NSImgStream::IMG_PORT_WPE_VECI;
    std::shared_ptr<mcam::IImageBuffer> buf = nullptr;
    for (auto const& it : mpConfig->mvWarpMapStreamSize) {
      auto it_inBuf = req->mInBufs.find(it.first);
      if (it_inBuf != req->mInBufs.end()) {
        warpMapStreamId = it.first;
        buf = it_inBuf->second->createImageBuffer();
        break;
      }
    }
    if (mpConfig->mEnableWarpMapTag) {
      std::shared_ptr<ImageBufferPool> pPool =
          getWarpMapBufferPool(pPerFrame->mSourceStreamId);
      if (pPool == nullptr) {
        return Core_Fail;
      }
      buf = pPool->acquireBuffer(5000);
      if (!fillWarpMapContentFromMeta(buf, pAppMeta, pHalMeta,
                                      pPerFrame->mSourceStreamId)) {
        MY_LOGE("fillWarpMapContentFromMeta failed, return buffer to pool");
        pPool->returnBuffer(std::move(buf));
        return Core_Fail;
      }
    }

    if (buf == nullptr) {
      MY_LOGE("get warp map buffer failed, mEnableWarpMapTag=%d",
              mpConfig->mEnableWarpMapTag);
      return Core_Fail;
    }
    reqBuffers[TYPE_VECI] = buf;
    // only allowed SW read write when enabling dump
    if (!mpConfig->mEnableWarpMapTag) {
      auto const bufUsage = (mDumpImage || pPerFrame->mEnableNdd) ?
            WPE_LOCK_BUFFER_USAGE_HWR_SWRW : WPE_LOCK_BUFFER_USAGE_HWR;
      buf->lockBuf(mpConfig->mUserName.c_str(), bufUsage);
      mBufType2Usage[TYPE_VECI] = bufUsage;
    }
    veci.mBuffer = buf;
    inPortInfos.emplace_back(veci);

    MY_LOGD_IF(mOpenLog,
               "warpMap(%" PRId64 ")=%dx%d, stride=%zu",
               warpMapStreamId, buf->getImgSize().w,
               buf->getImgSize().h, buf->getBufStridesInBytes(0));
    if (mDumpWarpMapInLog) {
      dumpWarpMapInLog(buf.get());
    }
  }

  // output
  if (pPerFrame->mbUsingWPE && !pPerFrame->mbUsingPQDIP) {
    // wpe(hardware) only, need output WPEO
    NSCam::NSImgStream::PortInfo portInfo;
    portInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_WPE_WPEO;
    auto& bufHeap = req->mOutBufs.begin()->second;
    auto buf = bufHeap->createImageBuffer();
    reqBuffers[TYPE_WPEO] = buf;
    auto const bufUsage =
          (mDumpImage || pPerFrame->mEnableNdd || mpConfig->mpDraw) ?
          WPE_LOCK_BUFFER_USAGE_HWR_SWRW : WPE_LOCK_BUFFER_USAGE_HWR;
    buf->lockBuf(mpConfig->mUserName.c_str(), bufUsage);
    mBufType2Usage[TYPE_WPEO] = bufUsage;
    portInfo.mBuffer = buf;
    outPortInfos.emplace_back(portInfo);
  } else {
    if (mpConfig->mPools.mvWpeOutBufferPool.size() > 0) {
      auto pPool = getWpeOutBufferPool(pPerFrame->mSourceStreamId);
      if (pPool != nullptr) {
        auto buf = pPool->acquireBuffer(5000);
        if (buf.get() != nullptr) {
          NSCam::NSImgStream::PortInfo portInfo;
          portInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_WPE_WPEO;
          MSize wpeOutSize = pPerFrame->mWPEOutputSize.has_value() ?
              pPerFrame->mWPEOutputSize.value() : pPerFrame->mSourceImgSize;
          if (buf->getImgSize() != wpeOutSize) {
            buf->setExtParam(wpeOutSize);
          }
          reqBuffers[TYPE_WPEO] = buf;
          portInfo.mBuffer = buf;
          outPortInfos.emplace_back(portInfo);
          mBufType2Usage[TYPE_WPEO] = WPE_LOCK_BUFFER_USAGE_HWR_SWRW;
        } else {
          MY_LOGE("get wpeo buffer failed");
        }
      }
    }
    // need output PQDIP
    auto crop_default = generateDefaultCrop(pPerFrame, req);
    auto trans_default = generateTransform(
                             pPerFrame->mFlip, pPerFrame->mRotate);
    for (auto const& it : pPerFrame->mPQDIPInfos) {
      NSCam::NSImgStream::PortInfo portInfo;
      auto outBuf = req->mOutBufs[it.streamId];
      auto trans_temp = trans_default;
      auto crop_temp = crop_default;
      if (auto p = it.pParsedBufSetting) {
        // update transform from bufSetting
        if (p->mFlip.has_value() || p->mRotate.has_value()) {
          uint8_t flip = p->mFlip.has_value() ?
                p->mFlip.value() : 0;
          uint8_t rotate = p->mRotate.has_value() ?
                p->mRotate.value() : MTK_POSTPROCDEV_WPEPQ_ROTATE_NONE;
          trans_temp = generateTransform(flip, rotate);
          MY_LOGD_IF(mOpenLog,
              "update transform=%d, with flip=%d, rotate=%d",
              trans_temp, flip, rotate);
        }
        // update crop from bufSetting
        if (p->mUserCrop.has_value()) {
          crop_temp = p->mUserCrop.value();
          MY_LOGD_IF(mOpenLog, "update crop = [%f, %f, %f, %f]",
              crop_temp[0], crop_temp[1], crop_temp[2], crop_temp[3]);
        }
      }

      {
        // check PQDIP crop before setting to driver
        // TODO(MTK) : move to perframe check
        if (pPerFrame->mWPEOutputSize.has_value()) {
          pqdipInputSize = NSCam::MSize(pPerFrame->mWPEOutputSize.value().w,
                                        pPerFrame->mWPEOutputSize.value().h);
        }
        if (pqdipInputSize != NSCam::MSize()) {
          if ((crop_temp[0] + crop_temp[2]) > pqdipInputSize.w ||
              (crop_temp[1] + crop_temp[3]) > pqdipInputSize.h) {
            MY_LOGF("[%d] please check pqdip crop setting!! "
                "PQDIP input size = %dx%d, crop = [%f, %f, %f, %f]",
                mUserId, pqdipInputSize.w, pqdipInputSize.h,
                crop_temp[0], crop_temp[1], crop_temp[2], crop_temp[3]);
          }
        }
      }
      portInfo.mPortIdx = it.bufType == TYPE_WDMAO ?
                          NSCam::NSImgStream::IMG_PORT_WDMAO :
                          NSCam::NSImgStream::IMG_PORT_WROTO;
      setPortCropAndTransform(portInfo, crop_temp, trans_temp);

      auto buf = outBuf->createImageBuffer();
      reqBuffers[it.bufType] = buf;
      auto const bufUsage =
            (mDumpImage || pPerFrame->mEnableNdd || mpConfig->mpDraw) ?
            WPE_LOCK_BUFFER_USAGE_HWR_SWRW : WPE_LOCK_BUFFER_USAGE_HWR;
      buf->lockBuf(mpConfig->mUserName.c_str(), bufUsage);
      mBufType2Usage[it.bufType] = bufUsage;
      portInfo.mBuffer = buf;
      outPortInfos.emplace_back(portInfo);

      MY_LOGD_IF(mOpenLog,
          "[%u] Out buffer(%" PRId64 ") %dx%d stride(%zu), imgFormat(%d, %s), "
          "buffer heap(%p), color arrangement(%d), color space (%d)",
          mUserId, it.streamId, outBuf->getImgSize().w, outBuf->getImgSize().h,
          outBuf->getBufStridesInBytes(0), outBuf->getImgFormat(),
          Utils::Format::queryImageFormatName(outBuf->getImgFormat()).c_str(),
          buf->getImageBufferHeap().get(),
          buf->getColorArrangement(), buf->getColorSpace());
    }
  }

  // tccso
  if (pPerFrame->mbUsingPQDIP && mpConfig->mbIsHDR) {
    for (auto it : pPerFrame->mPQDIPInfos) {
      std::shared_ptr<IImageBuffer> tccsoBuf = nullptr;
      if (mpConfig->mbOutputTccso && it.tccsoStreamId != -1) {
        auto itOutBuf = req->mOutBufs.find(it.tccsoStreamId);
        if (itOutBuf != req->mOutBufs.end()) {
          tccsoBuf = itOutBuf->second->createImageBuffer();
          tccsoBuf->lockBuf(mpConfig->mUserName.c_str(),
                            WPE_LOCK_BUFFER_USAGE_HWR);
        } else {
          MY_LOGE("buftype %d: failed to get TCCSO buffer(%" PRId64 ") "
                  "from mOutBufs", it.bufType, it.tccsoStreamId);
        }
      } else if (mpConfig->mbUpdateHDR10pMeta) {
        tccsoBuf = mpConfig->mPools.mTccsoBufferPool->acquireBuffer(5000);
        if (tccsoBuf.get() == nullptr) {
          MY_LOGE("buftype %d: failed to get TCCSO buffer from pool",
                  it.bufType);
        }
      }
      if (tccsoBuf.get() != nullptr) {
        NSCam::NSImgStream::PortInfo portInfo;
        if (it.bufType == TYPE_WDMAO) {
          portInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_A_TCCSO;
          portInfo.mBuffer = tccsoABuffer = tccsoBuf;
        } else {
          portInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_B_TCCSO;
          portInfo.mBuffer = tccsoBBuffer = tccsoBuf;
        }
        outPortInfos.emplace_back(portInfo);
      }
    }
  }

  // tuning: ndd
  int32_t sensorId = -1;
  int32_t frameNo = 0;
  bool hasUserFeature = false;
  int32_t feature = NSIspTuning::EFeature_Preview;
  int32_t stage = NSIspTuning::EStage_WPE_PQDIP;
  if (pPerFrame->mbUsingWPE && !pPerFrame->mbUsingPQDIP) {
    // using wpe only
    stage = NSIspTuning::EStage_Pure_WPE;
  } else if (!pPerFrame->mbUsingWPE && pPerFrame->mbUsingPQDIP) {
    // using pqdip only
    stage = NSIspTuning::EStage_Pure_PQDIP;
  }
  int32_t action = 0;
  std::shared_ptr<mcam::IImageBuffer> tuningBuf = nullptr;
  bool pqEnable = false;
  if (pPerFrame->mpIspHal && req->mpAppControl &&
      req->mvPrivateMeta.size() > 0) {
    tuningBuf = mpConfig->mPools.mTuningBufferPool->acquireBuffer(5000);
  }
  if (tuningBuf.get() != nullptr) {
    MY_LOGD_IF(mOpenLog, "Prepare tuning info +");
    NSCam::NSImgStream::PortInfo metai;
    metai.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
    metai.mBuffer = tuningBuf;
    IMetadata appOut, halOut;
    mtk_halisp_metaset inMetaSet;
    inMetaSet.appMeta = (req->mpAppControl).get();
    inMetaSet.halMeta = (req->mvPrivateMeta.begin()->second).get();
    IMetadata::IEntry entry =
        req->mpAppControl->entryFor(MTK_POSTPROCDEV_WPEPQ_TUNING_FEATURE);
    if (entry.count() == 2) {
      hasUserFeature = true;
      feature = entry.itemAt(0, Type2Type<int32_t>());
      stage = entry.itemAt(1, Type2Type<int32_t>());
    }
    IMetadata::IEntry actEntry =
        inMetaSet.halMeta->entryFor(MTK_NDD_ACTION_VALUE);
    if (actEntry.count() == 1) {
      action = actEntry.itemAt(0, Type2Type<int32_t>());
    }
    IMetadata::IEntry sensorEntry =
        inMetaSet.halMeta->entryFor(MTK_HAL_REQUEST_SENSOR_ID);
    if (sensorEntry.count() != 0) {
      sensorId = sensorEntry.itemAt(0, Type2Type<int32_t>());
    }
    IMetadata::IEntry frameEntry =
        inMetaSet.halMeta->entryFor(MTK_PIPELINE_FRAME_NUMBER);
    if (frameEntry.count() != 0) {
      frameNo = frameEntry.itemAt(0, Type2Type<int32_t>());
    }
    IMetadata::setEntry<MINT64>(
        inMetaSet.halMeta, MTK_TUNING_FEATURE_STREAMING_HINT,
        static_cast<MINT64>(feature));
    mtk::isphal::IspTuningControl tuningControl = {
      stage : static_cast<uint32_t>(stage),
      action : static_cast<uint32_t>(action),
      update_mode : mtk::isphal::kIspUpdateModeAuto
    };
    mtk::isphal::IspTuningStatisticsP2 tuningStat;
    mtk::isphal::IspTuningBufferP2 tuningOut;
    MY_LOGD_IF(mOpenLog, "tuning buffer addr(0x%" PRIx64 ")",
               tuningBuf->getBufVA(0));
    tuningOut.p2_meta_buffer = mtk::isphal::Buffer(
        tuningBuf->getBufVA(0), tuningBuf->getFD(),
        tuningBuf->getBufOffsetInBytes(0), tuningBuf->getBufSizeInBytes(0),
        static_cast<NSCam::EImageFormat>(tuningBuf->getImgFormat()));
    for (auto const& it : outPortInfos) {
      if (it.mPortIdx != NSCam::NSImgStream::IMG_PORT_WDMAO &&
          it.mPortIdx != NSCam::NSImgStream::IMG_PORT_WROTO) {
        continue;
      }
      mtk::isphal::PQInfo info;
      info.CropSize.width = it.mSrcCrop.CropW;
      info.CropSize.height = it.mSrcCrop.CropH;
      info.OutSize.width = it.mBuffer ? it.mBuffer->getImgSize().w : 0;
      info.OutSize.height = it.mBuffer ? it.mBuffer->getImgSize().h : 0;
      info.serial_id = (it.mPortIdx == NSCam::NSImgStream::IMG_PORT_WDMAO)
                          ? WDMAO_SID : WROTO_SID;
      info.active_tcc = (it.mPortIdx == NSCam::NSImgStream::IMG_PORT_WDMAO)
                          ? (tccsoABuffer != nullptr)
                          : (tccsoBBuffer != nullptr);
      info.ctrl = mtk::isphal::kIspPQControlModeAuto;
      tuningOut.pq_info.push_back(info);
    }
    mtk_halisp_metaset outMetaSet(&appOut, &halOut);
    pPerFrame->mpIspHal->getImgSysMetaTuning(inMetaSet, inMetaSet,
          tuningControl, tuningStat, tuningOut, &outMetaSet);
    pqEnable = true;
    inPortInfos.emplace_back(metai);
    MY_LOGD_IF(mOpenLog, "Prepare tuning info -");
  } else {
    MY_LOGD_IF(mOpenLog, "Get tuning buffer failed, disable pq function");
  }

  // tuning: odt
  if (mpConfig->mpOdt && mpConfig->mpOdt->is_enable()) {
    MY_LOGD("[%u] WPEODT : +", mUserId);
    // fill in read back input buffers
    const int32_t layer = -1;  // for multi-run, not used for now
    for (uint32_t bufType : {TYPE_WPEI, TYPE_IMGI, TYPE_VECI}) {
      if (auto buf = reqBuffers[bufType]) {
        NSCam::TuningUtils::eModule module = gModuleMap[bufType];
        bool odtIsEnable = mpConfig->mpOdt->is_enable(
              static_cast<uint32_t>(frameNo), module, stage, layer, action);
        MY_LOGD("[%u] WPEODT : frameNo = %d, is_enable = %d, "
            "bufType = %u, stage = %d, layer = %d, action = %d",
            mUserId, frameNo, odtIsEnable, bufType, stage, layer, action);
        if (odtIsEnable) {
          auto odtInfo = mpConfig->mpOdt->get_cfg_info(
                static_cast<uint32_t>(frameNo), module, stage, layer, action);
          auto lockBufName =
                (bufType == TYPE_WPEI && mpConfig->mEnableWarpMapTag) ?
                WPE_LOCK_BUFFER_NAME_WARP : WPE_LOCK_BUFFER_NAME;

          if (odtInfo.error == TuningUtils::kOK) {
            buf->unlockBuf(lockBufName);
            int retryCnt = 1;
            MY_LOGD("[%u] WPEODT : loadFromFile(%s) start, bufType = %u",
                mUserId, odtInfo.file_path.c_str(), bufType);
            while (!buf->loadFromFile(odtInfo.file_path.c_str())) {
              if (retryCnt >= 500) {
                MY_LOGE("[%u] WPEODT : loadFromFile(%s) failed! "
                    "bufType = %u, retry times = %d, stop trying...",
                    mUserId, odtInfo.file_path.c_str(), bufType, retryCnt);
                break;
              }
              if (std::unique_lock<std::mutex> _l(mOdtLock);
                  mOdtCond.wait_for(_l, 2ms) == std::cv_status::timeout) {
                retryCnt++;
                MY_LOGD("[%u] WPEODT : loadFromFile(%s) failed! "
                    "bufType = %u, retry every 2ms, retry times = %d",
                    mUserId, odtInfo.file_path.c_str(), bufType, retryCnt);
              }
            }
            auto const bufUsage = mBufType2Usage[bufType];
            MY_LOGF_IF(bufUsage == -1,
                "[%u] WPEODT : buf[%u] get buffer lock usage failed!",
                mUserId, bufType);
            buf->lockBuf(lockBufName, bufUsage);
            buf->syncCache(mcam::eCACHECTRL_FLUSH);
          }
        }
      }
    }
    MY_LOGD("[%u] WPEODT : -", mUserId);
  }

  MY_LOGD_IF(mOpenLog, "[%u] inPortInfo(#%zu), outPortInfo(#%zu), pqEnable=%d",
             mUserId, inPortInfos.size(), outPortInfos.size(), pqEnable);
  for (auto&& it : inPortInfos) {
    frameParams.mvIn.push_back(it);
  }
  for (auto&& it : outPortInfos) {
    frameParams.mvOut.push_back(it);
  }

  // assign output size of WPE module
  // obtain output size from vendor tag
  NSCam::NSImgStream::ImgExtraParam extraParam;
  if (pPerFrame->mWPEOutputSize.has_value()) {
    extraParam.mID = NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO;
    extraParam.mData.mWPEInfo.vgen_out.x_start_point = 0;
    extraParam.mData.mWPEInfo.vgen_out.y_start_point = 0;
    extraParam.mData.mWPEInfo.vgen_out.x_end_point =
        pPerFrame->mWPEOutputSize.value().w - 1;
    extraParam.mData.mWPEInfo.vgen_out.y_end_point =
        pPerFrame->mWPEOutputSize.value().h - 1;
    extraParam.mData.mWPEInfo.wpe_mode = NSImgStream::EWPE_MODE_3rdParty;
    frameParams.mvExtraParam.push_back(extraParam);
  }

  // add ctrl meta
  std::shared_ptr<mcam::IImageBuffer> ctrlMetaBuf = nullptr;
  setCtrlMeta(ctrlMetaBuf, pPerFrame);

  // add tuning extraParam
  NSCam::NSImgStream::ImgExtraParam tuningExtra;
  if (pqEnable) {
    tuningExtra.mID = NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO;
    for (auto const& it : pPerFrame->mPQDIPInfos) {
      if (it.bufType == TYPE_WDMAO) {
        tuningExtra.mData.mPQPortInfo.mWdmaoPQIdx = WDMAO_SID;
      } else if (it.bufType == TYPE_WROTO) {
        tuningExtra.mData.mPQPortInfo.mWrotoPQIdx = WROTO_SID;
      }
    }
    frameParams.mvExtraParam.push_back(tuningExtra);
    MY_LOGD_IF(mOpenLog, "Add tuning extraParam");
  }

  frameParams.mCtrlMeta = ctrlMetaBuf;
  // fill in EnquePackage for mpCookie
  EnquePackage* pPackage = NULL;
  pPackage = new EnquePackage();
  pPackage->requestNo = req->mRequestNo;
  pPackage->mSourceStreamId = pPerFrame->mSourceStreamId;
  pPackage->mwpDevice = shared_from_this();
  for (int32_t i = 0; i < TYPE_NUM; i++) {
    pPackage->mbuf[i] = reqBuffers[i];
  }
  pPackage->mTuningBuf = tuningBuf;
  pPackage->mCtrlMetaBuf = ctrlMetaBuf;

  // tccso
  pPackage->mTccsoBuf[TYPE_TCCSO_A] = tccsoABuffer;
  pPackage->mTccsoBuf[TYPE_TCCSO_B] = tccsoBBuffer;
  for (auto const& it : pPerFrame->mPQDIPInfos) {
    auto iter = mvOutputInfo.find(it.streamId);
    if (iter != mvOutputInfo.end()) {
      if (it.bufType == TYPE_WDMAO) {
        pPackage->mDynamicRangeProfile[TYPE_TCCSO_A]
            = iter->second->getDynamicRangeProfile();
      } else {
        pPackage->mDynamicRangeProfile[TYPE_TCCSO_B]
            = iter->second->getDynamicRangeProfile();
      }
    }
  }

  // draw debug info
  if (mpConfig->mpDraw) {
    pPackage->mHalMeta = *((req->mvPrivateMeta.begin()->second).get());
    pPackage->mAppMeta = *((req->mvAppCameraResult.begin()->second).get());
  }

  // for ndd dump
  if (mpConfig->mpNdd != nullptr && pPerFrame->mEnableNdd != 0) {
    // p2 drv dumps registors
    NSCam::TuningUtils::eCategory category;
    NSCam::TuningUtils::NddData data;
    auto halMeta = *((req->mvPrivateMeta.begin()->second).get());
    {
      IMetadata::IEntry entry(MTK_NDD_CORE_ENGINE_ID);
      entry.push_back(static_cast<MINT32>(WPE_DEV), Type2Type<MINT32>());
      halMeta.update(entry.tag(), entry);
    }
    {
      IMetadata::IEntry entry(MTK_NDD_CORE_ENGINE_FUNC);
      if (mpConfig->mFeatureControl == FeatureWPE) {
        entry.push_back(
            static_cast<MINT32>(TuningUtils::eCoreEngineInfo::kWPE),
            Type2Type<MINT32>());
      } else if (mpConfig->mFeatureControl == FeaturePQDIP) {
        entry.push_back(
            static_cast<MINT32>(TuningUtils::eCoreEngineInfo::kPQDIP),
            Type2Type<MINT32>());
      } else {
        entry.push_back(
            static_cast<MINT32>(TuningUtils::eCoreEngineInfo::kWPE_PQDIP),
            Type2Type<MINT32>());
      }
      halMeta.update(entry.tag(), entry);
    }

    mpConfig->mpNdd->query_ndd_info(halMeta, category, data);
    data.stage = stage;
    data.feature = feature;
    data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(sensorId);
    data.frameNo = frameNo;
    data.requestNo = req->mRequestNo;
    frameParams.mNddData = data;
    frameParams.mCategory = category;
    MY_LOGD("[%u] WPENDD (enque to drv) : req = %d, frame = %d, stage = %d, "
        "hasUserFeature = %d, feature = %d, sensorId = %d, action = %d",
        mUserId, data.requestNo, data.frameNo, data.stage,
        hasUserFeature, (hasUserFeature ? data.feature : -1),
        data.sensorId, data.action);

    // MW dumps buffers
    pPackage->mEnableNdd = true;
    pPackage->mCategory = category;
    pPackage->mData = data;
  }

  MY_LOGD_IF(mOpenLog,
             "[%u] reqNo(%d) WPEI: %p, WPEO: %p, "
             "IMGI: %p, VECI: %p, WDMAO: %p, WROTO: %p, tuning: %p"
             "TCCSOA: %p, TCCSOB: %p, ctrlmeta: %p",
             mUserId, req->mRequestNo,
             reqBuffers[TYPE_WPEI].get(), reqBuffers[TYPE_WPEO].get(),
             reqBuffers[TYPE_IMGI].get(), reqBuffers[TYPE_VECI].get(),
             reqBuffers[TYPE_WDMAO].get(), reqBuffers[TYPE_WROTO].get(),
             pPackage->mTuningBuf.get(),
             pPackage->mTccsoBuf[TYPE_TCCSO_A].get(),
             pPackage->mTccsoBuf[TYPE_TCCSO_B].get(),
             pPackage->mCtrlMetaBuf.get());

  // dump input buffers before enque
  if (mDumpImage) {
    dumpBuffers(pPackage->mbuf, req->mRequestNo);
  }

  enqueParams.mHWSharing = mpConfig->mIsCapture;
  enqueParams.mpfnCB = WPEImgStreamCallback;
  enqueParams.mpCookie = reinterpret_cast<MVOID*>(pPackage);
  enqueParams.mvFrameParams.push_back(frameParams);
  if (pPerFrame->mFps.has_value()) {
    enqueParams.mFps = pPerFrame->mFps.value();
  }
  enqueParams.mRequestNo = req->mRequestNo;
  enqueParams.mFrameNo = frameNo;
  return Core_OK;
}

auto CoreDeviceWPEImpl::generateDefaultCrop(
      std::shared_ptr<PerFrameWPE> const& pPerFrame,
      std::shared_ptr<RequestData> const& req) -> std::array<float, 4> {
  if (pPerFrame->mUserCrop.has_value()) {
    return pPerFrame->mUserCrop.value();
  }

  float warpRatioWidth = 1.0f, warpRatioHeight = 1.0f;
  std::array<float, 4> crop = {0};
  if (pPerFrame->mWPEOutputSize.has_value()) {
    if (mpConfig->mAutoCropMode) {
      crop[2] = static_cast<float>(pPerFrame->mSourceImgSize.w);
      crop[3] = static_cast<float>(pPerFrame->mSourceImgSize.h);
      warpRatioWidth = static_cast<float>(
          pPerFrame->mWPEOutputSize.value().w) / static_cast<float>(crop[2]);
      warpRatioHeight = static_cast<float>(
          pPerFrame->mWPEOutputSize.value().h) / static_cast<float>(crop[3]);
      MY_LOGD_IF(mOpenLog,
          "auto crop: warp ratio (%f,%f)", warpRatioWidth, warpRatioHeight);
    } else {
      crop[2] = static_cast<float>(pPerFrame->mWPEOutputSize.value().w);
      crop[3] = static_cast<float>(pPerFrame->mWPEOutputSize.value().h);
    }
    MY_LOGD_IF(mOpenLog, "replace crop info size: %fx%f", crop[2], crop[3]);
  } else {
    crop[2] = static_cast<float>(pPerFrame->mSourceImgSize.w);
    crop[3] = static_cast<float>(pPerFrame->mSourceImgSize.h);
    MY_LOGD_IF(mOpenLog, "replace crop info with src image size: %fx%f",
        crop[2], crop[3]);
  }

  if (mpConfig->mAutoCropMode) {
    MRectF halCrop;
    auto phalMeta = (req->mvPrivateMeta.begin()->second).get();
    if (IMetadata::getEntry<MFLOAT>(
          phalMeta, MTK_SENSOR_SCALER_CROP_REGION, halCrop.p.x, 0) == true &&
        IMetadata::getEntry<MFLOAT>(
          phalMeta, MTK_SENSOR_SCALER_CROP_REGION, halCrop.p.y, 1) == true &&
        IMetadata::getEntry<MFLOAT>(
          phalMeta, MTK_SENSOR_SCALER_CROP_REGION, halCrop.s.w, 2) == true &&
        IMetadata::getEntry<MFLOAT>(
          phalMeta, MTK_SENSOR_SCALER_CROP_REGION, halCrop.s.h, 3) == true) {
      MRectF defaultRoi;
      defaultRoi.p.x = crop[0];
      defaultRoi.p.y = crop[1];
      defaultRoi.s.w = crop[2];
      defaultRoi.s.h = crop[3];
      if ((defaultRoi.s.w * halCrop.s.h) >
        (defaultRoi.s.h * halCrop.s.w)) {
        halCrop.s.h = halCrop.s.w * defaultRoi.s.h / defaultRoi.s.w;
      } else if ((defaultRoi.s.w * halCrop.s.h) <
        (defaultRoi.s.h * halCrop.s.w)) {
        halCrop.s.w = halCrop.s.h * defaultRoi.s.w / defaultRoi.s.h;
      }
      if (halCrop.s.w < defaultRoi.s.w) {
        MY_LOGD_IF(mOpenLog, "auto crop: modify default crop.s.w(%f) -> (%f)",
              defaultRoi.s.w, halCrop.s.w);
        defaultRoi.p.x += (defaultRoi.s.w - halCrop.s.w) / 2.0f;
        defaultRoi.s.w = halCrop.s.w;
      }
      if (halCrop.s.h < defaultRoi.s.h) {
        MY_LOGD_IF(mOpenLog, "auto crop: modify default crop.s.h(%f) -> (%f)",
              defaultRoi.s.h, halCrop.s.h);
        defaultRoi.p.y += (defaultRoi.s.h - halCrop.s.h) / 2.0f;
        defaultRoi.s.h = halCrop.s.h;
      }
      if (warpRatioWidth != 1.0f || warpRatioHeight != 1.0f) {
        defaultRoi.p.x *= warpRatioWidth;
        defaultRoi.p.y *= warpRatioHeight;
        defaultRoi.s.w *= warpRatioWidth;
        defaultRoi.s.h *= warpRatioHeight;
      }
      MY_LOGD_IF(mOpenLog, "auto crop: ROI [%f,%f,%f,%f]",
        defaultRoi.p.x, defaultRoi.p.y, defaultRoi.s.w, defaultRoi.s.h);
      crop[0] = defaultRoi.p.x;
      crop[1] = defaultRoi.p.y;
      crop[2] = defaultRoi.s.w;
      crop[3] = defaultRoi.s.h;
    }
  }
  return crop;
}

auto CoreDeviceWPEImpl::setPortCropAndTransform(
      NSCam::NSImgStream::PortInfo& portInfo,
      std::array<float, 4> crop,
      int32_t trans) -> void {
  std::array<int, 4> crop_temp_int = {
    static_cast<int>(crop[0]),
    static_cast<int>(crop[1]),
    static_cast<int>(crop[2]),
    static_cast<int>(crop[3])
  };
  portInfo.mSrcCrop.CropX = crop_temp_int[0];
  portInfo.mSrcCrop.CropY = crop_temp_int[1];
  portInfo.mSrcCrop.CropW = crop_temp_int[2];
  portInfo.mSrcCrop.CropH = crop_temp_int[3];
  portInfo.mSrcCrop.CropFloatX =
        (crop[0] - crop_temp_int[0]) * CROP_FLOAT_COEEF;
  portInfo.mSrcCrop.CropFloatY =
        (crop[1] - crop_temp_int[1]) * CROP_FLOAT_COEEF;
  portInfo.mSrcCrop.CropFloatW =
        (crop[2] - crop_temp_int[2]) * CROP_FLOAT_COEEF;
  portInfo.mSrcCrop.CropFloatH =
        (crop[3] - crop_temp_int[3]) * CROP_FLOAT_COEEF;
  portInfo.mTransform = trans;
}

auto CoreDeviceWPEImpl::setCtrlMeta(
      std::shared_ptr<mcam::IImageBuffer>& ctrlMetaBuf,
      std::shared_ptr<PerFrameWPE> const& pPerFrame) -> void {
  if (pPerFrame->mbUsingWPE) {
    ctrlMetaBuf = mpConfig->mPools.mCtrlMetaBufferPool->acquireBuffer(5000);
    if (ctrlMetaBuf != nullptr) {
      imgsys_control_meta* ctrl =
        reinterpret_cast<imgsys_control_meta*>(ctrlMetaBuf->getBufVA(0));
      memset(&ctrl->top, 0, sizeof(ctrl->top));
      // add cost function
      ctrl->top.wpe.eis_cost_enable = true;
      MY_LOGD_IF(mOpenLog, "set cost function enable for mCtrlMeta");
    }
  }
}

auto CoreDeviceWPEImpl::initBufferPools() -> int {
  CAM_TRACE_BEGIN_IF((mTraceLevel > 0),
      getTraceName(mpConfig->mUserName, __FUNCTION__).c_str());
  auto baseNum = NSCam::Utils::Properties::property_get_int32(
                 WPE_PROPERTY_BUFFER_POOL_BASE_NUM, 4);
  auto batchNum = mpConfig->mWorstBatchNum;
  if (mpConfig->mEnableWarpMapTag) {
    for (auto& it : mpConfig->mPools.mvWarpMapBufferPool) {
      it.second->alloc(baseNum);
    }
  }
  mpConfig->mPools.mTuningBufferPool->alloc(baseNum * batchNum);
  mpConfig->mPools.mCtrlMetaBufferPool->alloc(baseNum * batchNum);
  if (mpConfig->mbUpdateHDR10pMeta && !mpConfig->mbOutputTccso) {
    mpConfig->mPools.mTccsoBufferPool->alloc(baseNum * batchNum * 2);
  }
  for (auto& it : mpConfig->mPools.mvWpeOutBufferPool) {
    it.second->alloc(baseNum);
  }
  CAM_TRACE_END_IF((mTraceLevel > 0));
  return Core_OK;
}

auto CoreDeviceWPEImpl::configureCore(
      InternalStreamConfig const& config,
      ConfigResult& result)
    -> int {
  std::lock_guard<std::timed_mutex> _l(mLock);

  mpConfig = std::make_shared<ConfigWPE>(
      mUserId, config, result, mOpenLog, mDumpImage);
  if (mpConfig == nullptr) {
    MY_LOGE("mpConfig == nullptr, should not happen!!");
    return Core_Fail;
  }
  if (!mpConfig->isValid()) {
    MY_LOGE("configure failed!!");
    return Core_Fail;
  }

  mpImgStream = IImgStream::createInstance(
        EIGHTCC(mpConfig->mUserNameIn8Digit));
  if (mpImgStream == nullptr) {
    MY_LOGE("create IImgStream failed");
    return Core_Fail;
  }

  NSCam::NSImgStream::ImgInitParam imgInit;
  imgInit.mBatchNum = 1;
  // set mMaxFps = 60 to enable fps per-frame control.
  // if set mMaxFps = 0, the fps will always use highest setting.
  imgInit.mMaxFps = 60;
  imgInit.mMaxInOutWidth =
      static_cast<MUINT32>(mpConfig->mSourceWorstSize.w);
  imgInit.mMaxInOutHeight =
      static_cast<MUINT32>(mpConfig->mSourceWorstSize.h);
  imgInit.mMaxNumOfInflightRequests = 3 * mpConfig->mWorstBatchNum;
  imgInit.mPriority = NSCam::NSImgStream::IMG_PRIORITY_PREVIEW;
  if (mpConfig->mIsCapture) {
    imgInit.mIsCapture = true;
  }

  if (mpImgStream->init(imgInit) == false) {
    MY_LOGE("ImgStream init Fail");
    return Core_Fail;
  }

  if (initBufferPools() != Core_OK) {
    MY_LOGE("buffer pools init Fail");
    return Core_Fail;
  }

  return Core_OK;
}

auto CoreDeviceWPEImpl::processReqCore(
      int32_t reqNo,
      std::vector<std::shared_ptr<RequestData>> reqs)
    -> int {
  CAM_TRACE_BEGIN_IF((mTraceLevel > 0),
      getTraceName(mpConfig->mUserName, __FUNCTION__, reqNo).c_str());
  MY_LOGD_IF(mOpenLog, "[%u] reqNo=%d: + , size: %zu", mUserId, reqNo,
                                                       reqs.size());

  {
    std::lock_guard<std::timed_mutex> _l(mLock);
    for (size_t r = 0; r < reqs.size(); ++r) {
      auto& req = reqs[r];
      auto enqueParams = std::make_shared<ImgParams>();
      auto pPerFrame = std::make_shared<PerFrameWPE>(mpConfig, req, mOpenLog);
      if (!pPerFrame->isValid()) {
        MY_LOGE("processReq failed!!");
        return Core_Fail;
      }

      if (convertReqToImgParams(pPerFrame, req, *enqueParams) != Core_OK) {
        MY_LOGE("convertReqToImgParams failed");
        return Core_Fail;
      }

      {
        std::unique_lock<std::mutex> _lock(mReqLock);
        mInflightReq.push_back(req->mRequestNo);
      }
      {
        CAM_TRACE_ASYNC_BEGIN_IF(
            (mTraceLevel > 0),
            getTraceName(mpConfig->mUserName, "ImgStreamAsync").c_str(),
            reqNo);
        // enque imgstream may take times (wait for previous request done)
        if (mpImgStream->enque(enqueParams) == false) {
          MY_LOGE("ImgStream enque failed");
          return Core_Fail;
        }
      }
    }
  }

  MY_LOGD_IF(mOpenLog, "[%u] reqNo=%d: - ", mUserId, reqNo);
  CAM_TRACE_END_IF((mTraceLevel > 0));
  return Core_OK;
}

auto CoreDeviceWPEImpl::waitRequestDrain() -> int32_t {
  std::unique_lock<std::mutex> _lock(mReqLock);
  while (!mInflightReq.empty()) {
    auto err = mReqCond.wait_for(_lock, std::chrono::seconds(1));
    if (err == std::cv_status::timeout) {
      MY_LOGI("waitForReqDrained timeout : 1s");
    }
  }
  return Core_OK;
}

auto CoreDeviceWPEImpl::flushCore() -> int32_t {
  std::lock_guard<std::timed_mutex> _l(mLock);
  waitRequestDrain();
  return Core_OK;
}

auto CoreDeviceWPEImpl::closeCore() -> int32_t {
  std::lock_guard<std::timed_mutex> _l(mLock);
  MY_LOGD("closeCore + ");

  waitRequestDrain();
  mpImgStream->uninit();
  mpImgStream = nullptr;

  MY_LOGD("destroy pools");
  mpConfig->mPools.clear();

  MY_LOGD("closeCore - ");
  return Core_OK;
}

auto CoreDeviceWPEImpl::WPEImgStreamCallback(
  const std::shared_ptr<const ImgParams> rParams) -> void {
  EnquePackage* pPackage = static_cast<EnquePackage*>(rParams->mpCookie);
  ResultData result;
  result.requestNo = pPackage->requestNo;
  result.bCompleted = true;
  auto pDevice = pPackage->mwpDevice.lock();
  MY_LOGF_IF(pDevice == nullptr, "pDevice == nullptr, should not happen!!");

  CAM_TRACE_ASYNC_END_IF((pDevice->mTraceLevel),
      getTraceName(
          pDevice->mpConfig->mUserName, "ImgStreamAsync").c_str(),
      pPackage->requestNo);
  MY_LOGD("[%u] WPEImgStreamCallback, reqNo=%d: +",
      pDevice->mpConfig->mUserId, pPackage->requestNo);

  // for ndd dump
  if (pDevice->mpConfig->mpNdd != nullptr && pPackage->mEnableNdd) {
    MY_LOGD("[%u] WPENDD (deque from drv) : req = %d",
        pDevice->mpConfig->mUserId, pPackage->requestNo);
    for (int i = 0; i < TYPE_NUM; i++) {
      if (auto pBuffer = pPackage->mbuf[i]) {
        MY_LOGD_IF(pDevice->mOpenLog,
            "[%u] WPENDD (deque from drv) : dump buffer[%d]",
            pDevice->mpConfig->mUserId, i);
        NSCam::TuningUtils::eModule module = gModuleMap[i];
        pDevice->mpConfig->mpNdd->submit_request(
            pPackage->mCategory, module, pPackage->mData, pBuffer.get());
      }
    }
  }

  MY_LOGD_IF(pDevice->mOpenLog,
      "[%u] Erase reqNo(%d) WPEI: %p, WPEO: %p, "
      "IMGI: %p, VECI: %p, WDMAO: %p, WROTO: %p, tuning: %p, TCCSOA: %p, "
      "TCCSOB: %p, ctrlmeta: %p",
      pDevice->mpConfig->mUserId, pPackage->requestNo,
      pPackage->mbuf[TYPE_WPEI].get(), pPackage->mbuf[TYPE_WPEO].get(),
      pPackage->mbuf[TYPE_IMGI].get(), pPackage->mbuf[TYPE_VECI].get(),
      pPackage->mbuf[TYPE_WDMAO].get(), pPackage->mbuf[TYPE_WROTO].get(),
      pPackage->mTuningBuf.get(),
      pPackage->mTccsoBuf[TYPE_TCCSO_A].get(),
      pPackage->mTccsoBuf[TYPE_TCCSO_B].get(),
      pPackage->mCtrlMetaBuf.get());

  // draw debug info on output image
  if (auto pDraw = pDevice->mpConfig->mpDraw) {
    auto startDraw = [&halMeta = pPackage->mHalMeta,
                      &appMeta = pPackage->mAppMeta, pDraw](
          mcam::IImageBuffer* pBuf) {
      if (pDraw == nullptr || pBuf == nullptr)
        return;
      Feature::P2Util::DrawIDData drawIDData;
      int frameNum = 0;
      if (!IMetadata::getEntry<MINT32>(
            &halMeta, MTK_PIPELINE_FRAME_NUMBER, frameNum)) {
        MY_LOGD("cannot get MTK_PIPELINE_FRAME_NUMBER");
      }
      Feature::P2Util::P2Res p2Res;
      pDraw->fill(drawIDData, frameNum,  &halMeta, &appMeta);
      pDraw->draw(drawIDData, P2DrawIDMgr::TYPE_DISP, pBuf, true, &p2Res);
    };
    startDraw(pPackage->mbuf[TYPE_WDMAO].get());
    startDraw(pPackage->mbuf[TYPE_WROTO].get());
  }

  for (int32_t i = 0; i < TYPE_TCCSO_NUM; i++) {
    int32_t bufType = (i == TYPE_TCCSO_A) ? TYPE_WDMAO : TYPE_WROTO;
    auto buf = pPackage->mTccsoBuf[i];
    if (buf.get() != nullptr && pDevice->mpConfig->mbUpdateHDR10pMeta) {
      // write meta from tccso buffers to gralloc handle of output buffers
      if (result.pMetaRet == nullptr) {
        result.pMetaRet = std::make_shared<IMetadata>(pPackage->mAppMeta);
      }
      MY_LOGD_IF(pDevice->mOpenLog,
                  "fill HDR10pMeta to output buffer [+]: i=%d, bufType=%d",
                  i, bufType);
      pDevice->mHdrHelper.updateHDR10pMetadata(
          buf.get(), pPackage->mbuf[bufType].get(),
          pPackage->mDynamicRangeProfile[i], result.pMetaRet.get());
      MY_LOGD_IF(pDevice->mOpenLog, "fill HDR10pMeta to output buffer [-]");
      if (pDevice->mOpenLog) {
        auto printHDR10pMeta = [&](size_t debugSize) -> void {
          uint32_t* base = reinterpret_cast<uint32_t*>(buf->getBufVA(0));
          std::string os("");
          for (size_t i = 0; i < debugSize; i++) {
            os += "[" + std::to_string(i) + "]: " +
                  std::to_string(base[i]) + ", ";
          }
          MY_LOGD("i(%d) debug size(%zu), tccso content: {%s}", i,
                  debugSize, os.c_str());
        };
        printHDR10pMeta(10);
      }
      if (pDevice->mpConfig->mEnableHDR10pDebug) {
        if (result.pMetaHal == nullptr) {
          result.pMetaHal = std::make_shared<IMetadata>();
        }
        pDevice->fillHDR10pMetaToHalMeta(buf.get(), result.pMetaHal.get());
      }
    }
  }

  // dump output buffers before release
  if (pDevice->mDumpImage) {
    pDevice->dumpBuffers(pPackage->mbuf, pPackage->requestNo, true);
  }

  // release buffers
  MY_LOGD_IF(pDevice->mOpenLog, "unlock buffers");
  for (uint32_t i = 0; i < pPackage->mbuf.size(); i++) {
    auto& buf = pPackage->mbuf[i];
    if (buf != nullptr) {
      if (pDevice->mpConfig->mEnableWarpMapTag &&
          buf->getImgFormat() == NSCam::eImgFmt_WARP_2PLANE) {
        MY_LOGD_IF(pDevice->mOpenLog,
                   "do not unlock if warp map buffer is from pool");
      } else if (i == TYPE_WPEO &&
                 pDevice->mpConfig->mPools.mvWpeOutBufferPool.size() > 0) {
        MY_LOGD_IF(pDevice->mOpenLog,
                   "do not unlock if wpe output buffer is from pool");
      } else {
        buf->unlockBuf(pDevice->mpConfig->mUserName.c_str());
      }
    }
  }
  if (pDevice->mpConfig->mbOutputTccso) {
    for (size_t i = 0; i < TYPE_TCCSO_NUM; i++) {
      auto& buf = pPackage->mTccsoBuf[i];
      if (buf.get() != nullptr) {
        buf->unlockBuf(pDevice->mpConfig->mUserName.c_str());
        MY_LOGD_IF(pDevice->mOpenLog,
                   "unlock tccso output buffers(%zu)", i);
      }
    }
  }

  // return buffer to pool
  MY_LOGD_IF(pDevice->mOpenLog, "return buffers");
  if (pPackage->mTuningBuf.get() != nullptr) {
    pDevice->mpConfig->mPools.mTuningBufferPool->returnBuffer(
        std::move(pPackage->mTuningBuf));
  }
  if (pPackage->mbuf[TYPE_VECI].get() != nullptr &&
      pDevice->mpConfig->mEnableWarpMapTag) {
    auto pPool = pDevice->getWarpMapBufferPool(pPackage->mSourceStreamId);
    if (pPool != nullptr) {
      pPool->returnBuffer(std::move(pPackage->mbuf[TYPE_VECI]));
    }
  }
  if (pPackage->mbuf[TYPE_WPEO].get() != nullptr &&
      pDevice->mpConfig->mPools.mvWpeOutBufferPool.size() > 0) {
    auto pPool = pDevice->getWpeOutBufferPool(pPackage->mSourceStreamId);
    if (pPool != nullptr) {
      pPool->returnBuffer(std::move(pPackage->mbuf[TYPE_WPEO]));
    }
  }
  if (pPackage->mCtrlMetaBuf.get() != nullptr) {
    pDevice->mpConfig->mPools.mCtrlMetaBufferPool->returnBuffer(
        std::move(pPackage->mCtrlMetaBuf));
  }
  if (!pDevice->mpConfig->mbOutputTccso &&
      pDevice->mpConfig->mbUpdateHDR10pMeta) {
    for (size_t i = 0; i < TYPE_TCCSO_NUM; i++) {
      auto& buf = pPackage->mTccsoBuf[i];
      if (buf.get() != nullptr &&
          pDevice->mpConfig->mPools.mTccsoBufferPool.get() != nullptr) {
        pDevice->mpConfig->mPools.mTccsoBufferPool->returnBuffer(
            std::move(buf));
      }
    }
  }

  for (uint32_t i = 0; i < TYPE_NUM; i++) {
    pPackage->mbuf[i] = nullptr;
  }
  pPackage->mTuningBuf = nullptr;
  pPackage->mCtrlMetaBuf = nullptr;
  for (int32_t i = 0; i < TYPE_TCCSO_NUM; i++) {
    pPackage->mTccsoBuf[i] = nullptr;
  }
  // perform callback
  MY_LOGD("performCallback, R%u", result.requestNo);
  if (pDevice == nullptr || !pDevice->performCallback(result) == Core_OK) {
    MY_LOGE("performCallback Fail, R%u", result.requestNo);
  }

  delete pPackage;

  {
    std::unique_lock<std::mutex> _lock(pDevice->mReqLock);
    int32_t pos = 0;
    bool found = false;
    for (auto& req : pDevice->mInflightReq) {
      if (req == result.requestNo) {
        pDevice->mInflightReq.erase(pDevice->mInflightReq.begin() + pos);
        found = true;
        break;
      }
      pos++;
    }
    if (!found) {
      MY_LOGW("the req(%d) is not in inflight req list", result.requestNo);
    }
    if (pDevice->mInflightReq.empty()) {
      pDevice->mReqCond.notify_all();
    }
  }

  MY_LOGD("WPEImgStreamCallback -");
}

auto CoreDeviceWPEImpl::generateTransform(uint8_t flip, uint8_t rotate)
    -> int32_t {
  if (flip == 0 /* flip: none */) {
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_NONE)
      return 0;  // do nothing about flip and rotate
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_90)
      return eTransform_ROT_90;  // 4
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_180)
      return eTransform_ROT_180;  // 3
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_270)
      return eTransform_ROT_270;  // 7
  }

  if (flip == 1 /* flip: vertical */) {
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_NONE)
      return eTransform_FLIP_V;  // 2
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_90)
      return eTransform_FLIP_V | eTransform_ROT_90;  // 6
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_180) {
      MY_LOGD_IF(mOpenLog, "original setting: (flip, rotate) = (v, 180), "
                 "mapping to (h, 0) to fit driver enum");
      return eTransform_FLIP_H;
    }
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_270) {
      MY_LOGD_IF(mOpenLog, "original setting: (flip, rotate) = (v, 270), "
                 "mapping to (h, 90) to fit driver enum");
      return eTransform_FLIP_H | eTransform_ROT_90;
    }
  }

  if (flip == 2 /* flip: horizontal */) {
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_NONE)
      return eTransform_FLIP_H;  // 1
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_90)
      return eTransform_FLIP_H | eTransform_ROT_90;  // 5
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_180) {
      MY_LOGD_IF(mOpenLog, "original setting: (flip, rotate) = (h, 180), "
                 "mapping to (v, 0) to fit driver enum");
      return eTransform_FLIP_V;
    }
    if (rotate == MTK_POSTPROCDEV_WPEPQ_ROTATE_270) {
      MY_LOGD_IF(mOpenLog, "original setting: (flip, rotate) = (h, 270), "
                 "mapping to (v, 90) to fit driver enum");
      return eTransform_FLIP_V | eTransform_ROT_90;
    }
  }

  MY_LOGE("not supported setting: (flip, rotate) = (%d, %d)", flip, rotate);
  return 0;
}

auto CoreDeviceWPEImpl::fillWarpMapContentFromMeta(
      std::shared_ptr<mcam::IImageBuffer>& warpMapBuf,
      IMetadata* appMeta, IMetadata* halMeta, StreamId_T id)
    -> bool {
  if (warpMapBuf == nullptr) {
    MY_LOGE("warpMapBuf == nullptr");
    return false;
  }
  if (appMeta == nullptr) {
    MY_LOGE("appMeta == nullptr");
    return false;
  }
  if (halMeta == nullptr) {
    MY_LOGE("halMeta == nullptr");
    return false;
  }
  auto const& warpMapWidth = mpConfig->mvWarpMapInfo[id]->warpMapSizeFromTag.w;
  auto const& warpMapHeight = mpConfig->mvWarpMapInfo[id]->warpMapSizeFromTag.h;
  auto const& warMapBufWidth = mpConfig->mvWarpMapInfo[id]->warpMapBufSize.w;

  // fill warp map content from tag
  IMetadata::IEntry entry =
      appMeta->entryFor(MTK_POSTPROCDEV_WPEPQ_WARPMAP_CONTENT);
  if (entry.isEmpty()) {
    entry = halMeta->entryFor(MTK_POSTPROC_WPEPQ_CUSTOM_WARPMAP_CONTENT);
    MY_LOGD_IF(mOpenLog, "read warp map content from "
                         "MTK_POSTPROC_WPEPQ_CUSTOM_WARPMAP_CONTENT"
                         ", count = %d", entry.count());
  }
  int* pBufferVA_x = reinterpret_cast<int*>(warpMapBuf->getBufVA(0));
  int* pBufferVA_y = reinterpret_cast<int*>(warpMapBuf->getBufVA(1));
  const size_t sizeInPixel = warpMapWidth * warpMapHeight;
  const size_t tagEntryCont = entry.count();
  if ((2* sizeInPixel) != tagEntryCont) {
    MY_LOGF("Invalid warp map content, please check: "
            "MTK_POSTPROCDEV_WPEPQ_WARPMAP_CONTENT / "
            "MTK_SINGLEHW_SETTING_WPEPQ_WARPMAP_CONTENT / "
            "MTK_POSTPROC_WPEPQ_CUSTOM_WARPMAP_CONTENT. "
            "tagEntryCont != 2*sizeInPixel, tagEntryCont=%zu, sizeInPixel=%zu",
            tagEntryCont, sizeInPixel);
    return false;
  }
  int iter = 0;
  const int32_t *mapXData = reinterpret_cast<const int32_t *>(entry.data());
  const int32_t *mapYData = (mapXData + sizeInPixel);
  if (!mapXData) {
    MY_LOGE("mapXData is nullptr");
    return false;
  }

  for (int j = 0; j < warpMapHeight; j++) {
    for (int i = 0; i < warpMapWidth; i++) {
      pBufferVA_x[j * warMapBufWidth + i] = *(mapXData + iter);
      pBufferVA_y[j * warMapBufWidth + i] = *(mapYData + iter);
      iter++;
    }
  }


  // before hardware read, need sync cache,
  // or otherwise the content will be abnormal.
  warpMapBuf->syncCache(mcam::eCACHECTRL_FLUSH);
  return true;
}

std::shared_ptr<ImageBufferPool> CoreDeviceWPEImpl::getWarpMapBufferPool(
      StreamId_T id) {
  auto iter = mpConfig->mPools.mvWarpMapBufferPool.find(id);
  if (iter != mpConfig->mPools.mvWarpMapBufferPool.end()) {
    return iter->second;
  } else {
    MY_LOGE("Input source(%" PRId64 ") no matching warp map buffer pool",
            id);
    return nullptr;
  }
}

std::shared_ptr<ImageBufferPool> CoreDeviceWPEImpl::getWpeOutBufferPool(
      StreamId_T id) {
  auto iter = mpConfig->mPools.mvWpeOutBufferPool.find(id);
  if (iter != mpConfig->mPools.mvWpeOutBufferPool.end()) {
    return iter->second;
  } else {
    MY_LOGE("Input source(%" PRId64 ") no matching warp map buffer pool",
            id);
    return nullptr;
  }
}

int CoreDeviceWPEImpl::fillHDR10pMetaToHalMeta(
      mcam::IImageBuffer* tccsoBuffer,
      IMetadata* pHalMeta) {
  if (tccsoBuffer == nullptr) {
    MY_LOGE("tccsoBuffer == nullptr");
    return Core_Fail;
  }
  if (pHalMeta == nullptr) {
    MY_LOGE("pHalMeta == nullptr");
    return Core_Fail;
  }
  // fill tccso content into MTK_HDR_TCCSO_DEBUG for Hal IF UT verification
  IMetadata::IEntry entry(MTK_HDR_TCCSO_DEBUG);
  uint32_t* base = reinterpret_cast<uint32_t*>(tccsoBuffer->getBufVA(0));
  std::string os("");
  for (size_t i = 0; i < HDR10P_DEBUG_SIZE; i++) {
    int32_t data = static_cast<int32_t>(base[i]);
    os += "[" + std::to_string(i) + "]" + std::to_string(data) + " ";
    entry.push_back(data, Type2Type<MINT32>());
  }
  pHalMeta->update(entry.tag(), entry);
  MY_LOGD("fill tccso content={%s}, verfiy size=%zu",
          os.c_str(), HDR10P_DEBUG_SIZE);
  return Core_OK;
}

void CoreDeviceWPEImpl::dumpBuffers(
      std::array<std::shared_ptr<mcam::IImageBuffer>, TYPE_NUM> const& bufs,
      uint32_t const reqNo, bool const isResult) {
  auto isInputBuffers = [](uint32_t const bufType) -> bool {
    switch (bufType) {
      case TYPE_WPEI:
      case TYPE_IMGI:
      case TYPE_VECI:
        return true;
      default:
        return false;
    }
  };
  auto isOutputBuffers = [](uint32_t const bufType) -> bool {
    switch (bufType) {
      case TYPE_WPEO:
      case TYPE_WDMAO:
      case TYPE_WROTO:
        return true;
      default:
        return false;
    }
  };
  auto toString_bufType = [](uint32_t const bufType) -> std::string {
    switch (bufType) {
      case TYPE_WPEI:
        return "in-WPEI";
      case TYPE_WPEO:
        return "out-WPEO";
      case TYPE_IMGI:
        return "in-IMGI";
      case TYPE_VECI:
        return "in-VECI";
      case TYPE_WDMAO:
        return "out-WDMAO";
      case TYPE_WROTO:
        return "out-WROTO";
      default:
        return "UNKNOWN";
    }
  };

  for (uint32_t bufType = 0; bufType < TYPE_NUM; bufType++) {
    bool needDump = false;
    auto const& buf = bufs[bufType];
    if ((!isResult && isInputBuffers(bufType)) ||
        (isResult && isOutputBuffers(bufType))) {
      needDump = true;
    }
    if (buf != nullptr && needDump) {
      auto imgSize = buf->getImgSize();
      auto imgFormat = buf->getImgFormat();
      auto imgStride = buf->getBufStridesInBytes(0);
      char szFileName[1024];
      int ret = snprintf(
                    szFileName, sizeof(szFileName),
                    "/data/vendor/camera_dump/%s-%04d-%s-PW%dx%d-%zu.%s",
                    mpConfig->mUserName.c_str() /* wpepq + user id */,
                    reqNo, toString_bufType(bufType).c_str(),
                    imgSize.w, imgSize.h, imgStride,
                    Utils::Format::queryImageFormatName(imgFormat).c_str());

      if (ret >= 0) {
        MY_LOGD("[%u] dump image requestNo(%u) bufType(%u) "
                "imgFormat(%d, %s) to file(%s)",
                mpConfig->mUserId, reqNo, bufType, imgFormat,
                Utils::Format::queryImageFormatName(imgFormat).c_str(),
                szFileName);
        buf->saveToFile(szFileName);
      }
    }
  }
}

std::string CoreDeviceWPEImpl::toString(uint8_t const arg) {
  if ((arg & FeatureWPE) && !(arg & FeaturePQDIP)) return "WPE only";
  if (!(arg & FeatureWPE) && (arg & FeaturePQDIP)) return "PQDIP only";
  if ((arg & FeatureWPE) && (arg & FeaturePQDIP)) return "WPE + PQDIP";
  return "NotSupport";
}

uint32_t CoreDeviceWPEImpl::getUniqueUserId() {
  return gUserIdCnt++;
}
};  // namespace model
};  // namespace CoreDev
};  // namespace v3
};  // namespace NSCam
