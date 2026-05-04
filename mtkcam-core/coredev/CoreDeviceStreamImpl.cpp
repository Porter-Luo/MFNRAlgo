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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
#define LOG_TAG "MtkCam/CoreDeviceStream"

#include "coredev/CoreDeviceStreamImpl.h"
#include <mtkcam-interfaces/pipeline/utils/stream/Factory.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <iostream>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_POSTPROC_STREAM);

#define Core_OK 0
#define Not_OK -1
#define DEBUG_NAME "vendor.debug.camera.coredevice.stream.dump"

using NSCam::Vrp::ConfigYuvMcnr;
using NSCam::Vrp::Request;
using NSCam::Vrp::Response;
using NSCam::Vrp::VideoReprocPipe;
using std::make_shared;
using std::move;
using std::shared_ptr;
using std::vector;
using ResultCallback = NSCam::Vrp::VideoReprocPipe::ResultCallback;
using DownscaleLevel = NSCam::Vrp::ConfigYuvMcnr::DownscaleLevel;
using ModelCreationParams =
  NSCam::v3::coredev::model::PipelineModelStream::ModelCreationParams;

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) \
  CAM_LOGF(LOG_TAG "(%d)[%s] " fmt "\n", ::gettid(), __FUNCTION__, ##arg)

#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)

#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)

#define WMP_STRIDE_ALIGN_PIXEL 4

static inline int align_n(const int x, int align) {
  int aligned = (x + (align-1)) & ~(align-1);
  return aligned;
}

CoreDeviceStreamImpl::~CoreDeviceStreamImpl() {
  MY_LOGI("destroy CoreDeviceStreamImpl");
}

CoreDeviceStreamImpl::CoreDeviceStreamImpl(int32_t id) : mId(id) {
  MY_LOGI("create CoreDeviceStreamImpl");
}

auto CoreDeviceStreamImpl::convertMetaToConfigYuvMcnr(
    InternalStreamConfig const& config,
    shared_ptr<ConfigYuvMcnr>& param,
    ConfigResult& result) -> int32_t {
  auto inputStrBegin = config.vInputInfo.begin();
  auto outputStrBegin = config.vOutputInfo.begin();

  bool useSingleConfig = false;
  IMetadata::IEntry const& entrySensorIdSet = config.pConfigureParam.get()
                            ->entryFor(MTK_POSTPROCDEV_VSE_SENSOR_ID_SET);
  if (entrySensorIdSet.isEmpty()) {
    MY_LOGD("Didn't set MTK_POSTPROCDEV_VSE_SENSOR_ID_SET");
  } else {
    mSensorIds.resize(entrySensorIdSet.count());
    for (int i = 0; i < entrySensorIdSet.count(); i++) {
      auto sensorId = entrySensorIdSet.itemAt(i, Type2Type<MINT64>());
      mSensorIds[i] = sensorId;
      MY_LOGD("MTK_POSTPROCDEV_VSE_SENSOR_ID_SET: %d", mSensorIds[i]);
    }
    useSingleConfig = true;
  }

  param->enableInlineWarp = mEnable_inline;
  param->sensorIds = mSensorIds;
  // TODO(MTK): need to assign correct masterId
  param->masterId = mSensorIds[0];
  MY_LOGD("masterId: %d", param->masterId);
  param->layer = mLayer;
  param->dsLevel = static_cast<DownscaleLevel>(mDS);
  param->usePFT = mUsePFT;
  param->warpmapBasedSize = mWarpmapBasedSize;
  param->dynamicInput = toVrpDynamicInput(mDynamicInput);

  IMetadata::IEntry const& entryUsageMap = config.pConfigureParam.get()
                            ->entryFor(MTK_POSTPROCDEV_VSE_STREAM_USAGE_MAP);
  if (entryUsageMap.isEmpty()) {
    MY_LOGD("Didn't set stream usage map");
  } else {
    for (int i = 0; i < entryUsageMap.count(); i+=2) {
      auto streamID = entryUsageMap.itemAt(i, Type2Type<MINT64>());
      auto usage = entryUsageMap.itemAt(i+1, Type2Type<MINT64>());

      switch (usage) {
        case MTK_POSTPROCDEV_VSE_STREAM_USAGE_YUVMCNR_F0:
          vStreamID_f0.push_back(streamID);
          MY_LOGD("get streamID_f0: %ld", streamID);
          break;
        case MTK_POSTPROCDEV_VSE_STREAM_USAGE_YUVMCNR_F1:
          vStreamID_f1.push_back(streamID);
          MY_LOGD("get streamID_f1: %ld", streamID);
          break;
        case MTK_POSTPROCDEV_VSE_STREAM_USAGE_YUVMCNR_ME:
          vStreamID_ME.push_back(streamID);
          MY_LOGD("get streamID_ME: %ld", streamID);
          break;
        case MTK_POSTPROCDEV_VSE_STREAM_USAGE_YUVMCNR_TME:
          vStreamID_tME.push_back(streamID);
          MY_LOGD("get streamID_tME: %ld", streamID);
          break;
        case MTK_POSTPROCDEV_VSE_STREAM_USAGE_WARP_TABLE:
          vStreamID_warp.push_back(streamID);
          MY_LOGD("get streamID_warp: %ld", streamID);
          break;
        case MTK_POSTPROCDEV_VSE_STREAM_USAGE_YUVMCNR_TINY:
          streamID_tiny = streamID;
          MY_LOGD("get streamID_tiny: %ld", streamID);
          break;
        case MTK_POSTPROCDEV_VSE_STREAM_USAGE_HWME_MOTION_MAP:
          streamID_mmap = streamID;
          MY_LOGD("get streamID_mmap: %ld", streamID);
          break;
        case MTK_POSTPROCDEV_VSE_STREAM_USAGE_HWME_CONFIDENCE_MAP:
          streamID_conf = streamID;
          MY_LOGD("get streamID_conf: %ld", streamID);
          break;
        default:
          MY_LOGE("unknown stream usage");
          break;
      }
    }
  }



  if (param->enableInlineWarp) {
    MSizeF size(1.0, 1.0);
    if (IMetadata::getEntry<MFLOAT>(config.pConfigureParam.get(),
          MTK_POSTPROCDEV_VSE_STREAM_INLINE_WARP_RATIO, size.w, 0) == true &&
        IMetadata::getEntry<MFLOAT>(config.pConfigureParam.get(),
          MTK_POSTPROCDEV_VSE_STREAM_INLINE_WARP_RATIO, size.h, 1) == true) {
      MY_LOGD("get inline warp ratio: %f, %f", size.w, size.h);
    } else {
      MY_LOGD("get inline warp ratio Fail");
    }
    param->warpMapRatio = size;

    MRectF roi;
    if (IMetadata::getEntry<float>(config.pConfigureParam.get(),
          MTK_POSTPROCDEV_VSE_STREAM_INLINE_WARP_ROI, roi.p.x, 0) == true &&
        IMetadata::getEntry<float>(config.pConfigureParam.get(),
          MTK_POSTPROCDEV_VSE_STREAM_INLINE_WARP_ROI, roi.p.y, 1) == true &&
        IMetadata::getEntry<float>(config.pConfigureParam.get(),
          MTK_POSTPROCDEV_VSE_STREAM_INLINE_WARP_ROI, roi.s.w, 2) == true &&
        IMetadata::getEntry<float>(config.pConfigureParam.get(),
          MTK_POSTPROCDEV_VSE_STREAM_INLINE_WARP_ROI, roi.s.h, 3) == true) {
      MY_LOGD("get inline warp roi (x, y, w, h): %f, %f, %f, %f",
              roi.p.x, roi.p.y, roi.s.w, roi.s.h);
    } else {
      MY_LOGD("get inline warp roi Fail");
    }
    param->inlineWarpROI = roi;
  }

  {
    IMetadata::IEntry entry =
      config.pConfigureParam->entryFor(MTK_POSTPROCDEV_VSE_WARPMAP_SIZE);
    if (!entry.isEmpty()) {
      mWarpMapSize.w = entry.itemAt(0, Type2Type<MINT32>());
      mWarpMapSize.h = entry.itemAt(1, Type2Type<MINT32>());
      MY_LOGD("get warp map tag: size=%dx%d", mWarpMapSize.w, mWarpMapSize.h);

      mWarpMapBufSize.w = align_n(mWarpMapSize.w, WMP_STRIDE_ALIGN_PIXEL);
      mWarpMapBufSize.h = mWarpMapSize.h;

      MY_LOGD("set warp map buf size to (%dx%d) for %d pixel align",
              mWarpMapBufSize.w, mWarpMapBufSize.h, WMP_STRIDE_ALIGN_PIXEL);

      if (mWarpMapSize.w != 0 && mWarpMapSize.h != 0)
        mEnableWarpMapTag = true;
    }
  }
  if (mWarpMapSize.w != 0 && mWarpMapSize.h != 0 &&
      vStreamID_warp.size() == 0) {
    auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder();
    if (builder == nullptr) {
      MY_LOGE("Bad builder");
    } else {
      builder->setStreamName("VSE_TempWarpMap");
      builder->setImgFormat(eImgFmt_WARP_2PLANE);
      builder->setImgSize(mWarpMapSize);
      for (auto& sensorId : mSensorIds)
        param->mInStreamMap[sensorId].warpTable = builder->build();
      MY_LOGD("build warp map temp info");
    }
  }

  for (auto& [sensorId, configuredStreamInfo] : config.vSensorMapInfo) {
    MY_LOGD("config stream for sensor %d", sensorId);

    for (auto& streamInfo : configuredStreamInfo.vInput) {
      auto inStreamId = streamInfo->getStreamId();
      if (inStreamId > eSTREAMID_END_OF_APP) {
        MY_LOGD("Skip: in-img stream (%#" PRIx64 ") %dx%d is NOT configured",
                inStreamId, streamInfo->getImgSize().w,
                streamInfo->getImgSize().h);
        continue;
      }
      MY_LOGD("in-img stream (%#" PRIx64 ") %dx%d is configured, stride:%zu",
              inStreamId,
              streamInfo->getImgSize().w, streamInfo->getImgSize().h,
              streamInfo->getBufPlanes().planes[0].rowStrideInBytes);

      // APP output stream from HAL

      for (auto& streamId : vStreamID_f0) {
        if (inStreamId == streamId) {
          if (!useSingleConfig) {
            streamIDMap_f0[sensorId] = streamId;
            param->mInStreamMap[sensorId].inputMain = streamInfo;
          } else {
            for (auto& sid : mSensorIds) {
              streamIDMap_f0[sid] = streamId;
              param->mInStreamMap[sid].inputMain = streamInfo;
            }
          }
          break;
        }
      }
      for (auto& streamId : vStreamID_f1) {
        if (inStreamId == streamId) {
          if (!useSingleConfig) {
            streamIDMap_f1[sensorId] = streamId;
            param->mInStreamMap[sensorId].inputScaled0 = streamInfo;
          } else {
            for (auto& sid : mSensorIds) {
              streamIDMap_f1[sid] = streamId;
              param->mInStreamMap[sid].inputScaled0 = streamInfo;
            }
          }
          break;
        }
      }
      for (auto& streamId : vStreamID_ME) {
        if (inStreamId == streamId) {
          if (!useSingleConfig) {
            streamIDMap_ME[sensorId] = streamId;
            param->mInStreamMap[sensorId].inputStat0 = streamInfo;
          } else {
            for (auto& sid : mSensorIds) {
              streamIDMap_ME[sid] = streamId;
              param->mInStreamMap[sid].inputStat0 = streamInfo;
            }
          }
          break;
        }
      }
      for (auto& streamId : vStreamID_tME) {
        if (inStreamId == streamId) {
          if (!useSingleConfig) {
            streamIDMap_tME[sensorId] = streamId;
            param->mInStreamMap[sensorId].inputTStat0 = streamInfo;
          } else {
            for (auto& sid : mSensorIds) {
              streamIDMap_tME[sid] = streamId;
              param->mInStreamMap[sid].inputTStat0 = streamInfo;
            }
          }
          break;
        }
      }
      for (auto& streamId : vStreamID_warp) {
        if (inStreamId == streamId) {
          if (!useSingleConfig) {
            streamIDMap_warp[sensorId] = streamId;
            param->mInStreamMap[sensorId].warpTable = streamInfo;
          } else {
            for (auto& sid : mSensorIds) {
              streamIDMap_warp[sid] = streamId;
              param->mInStreamMap[sid].warpTable = streamInfo;
            }
          }
          break;
        }
      }
      for (auto& streamId : vStreamID_bmp_f0) {
        if (inStreamId == streamId) {
          if (!useSingleConfig) {
            streamIDMap_warp[sensorId] = streamId;
            param->mInStreamMap[sensorId].inputBlurMapMain = streamInfo;
          } else {
            for (auto& sid : mSensorIds) {
              streamIDMap_warp[sid] = streamId;
              param->mInStreamMap[sid].inputBlurMapMain = streamInfo;
            }
          }
          break;
        }
      }
      for (auto& streamId : vStreamID_bmp_f1) {
        if (inStreamId == streamId) {
          if (!useSingleConfig) {
            streamIDMap_warp[sensorId] = streamId;
            param->mInStreamMap[sensorId].inputBlurMapScaled0 = streamInfo;
          } else {
            for (auto& sid : mSensorIds) {
              streamIDMap_warp[sid] = streamId;
              param->mInStreamMap[sid].inputBlurMapScaled0 = streamInfo;
            }
          }
          break;
        }
      }

      /*// P1 stt
      if (streamInfo->getImgSize().h == 1 &&
          streamInfo->getImgFormat() == eImgFmt_BLOB) {
        param->inputStat0 = streamInfo;
      }*/
    }
  }
  int64_t dstID = -1;
  for (auto it : config.vOutputInfo) {
    if (it.first == streamID_tiny) {
      MY_LOGD("out-tiny stream (%#" PRIx64 ") %dx%d is configured, stride:%lu",
              it.first,
              it.second->getImgSize().w, it.second->getImgSize().h,
              it.second->getBufPlanes().planes[0].rowStrideInBytes);

      param->outputTiny = it.second;
    } else if (it.first == streamID_mmap) {
      if (it.second->getImgSize().w == 0 || it.second->getImgSize().h == 0 ||
          it.second->getImgFormat() == eImgFmt_IMPLEMENTATION_DEFINED) {
        NSCam::Vrp::StreamSettingProvider streamSettingProvider(param,
                                                                streamID_mmap);
        streamSettingProvider.overrideStreamSettings(Vrp::FID_HWME, result);
      }

      MY_LOGD("out-mmap stream (%#" PRIx64 ") %dx%d is configured, stride:%lu",
              it.first,
              it.second->getImgSize().w, it.second->getImgSize().h,
              it.second->getBufPlanes().planes[0].rowStrideInBytes);

      param->outputMmap = it.second;
    } else if (it.first == streamID_conf) {
      MY_LOGD("out-conf stream (%#" PRIx64 ") %dx%d is configured, stride:%lu",
              it.first,
              it.second->getImgSize().w, it.second->getImgSize().h,
              it.second->getBufPlanes().planes[0].rowStrideInBytes);

      param->outputConf = it.second;
    } else if (dstID < 0) {
      MY_LOGD("out-img stream (%#" PRIx64 ") %dx%d is configured, stride:%lu",
              it.first,
              it.second->getImgSize().w, it.second->getImgSize().h,
              it.second->getBufPlanes().planes[0].rowStrideInBytes);
      dstID = it.first;
      param->outputMain = it.second;
    } else {
      MY_LOGD("out-img2 stream (%#" PRIx64 ") %dx%d is configured, stride:%lu",
              it.first,
              it.second->getImgSize().w, it.second->getImgSize().h,
              it.second->getBufPlanes().planes[0].rowStrideInBytes);

      param->outputMain2 = it.second;
    }
  }
  for (auto it : config.vTuningMetaInfo) {
    MY_LOGD("meta stream (%#" PRIx64 ") is configured", it.first);
  }

  param->enablePQ = mPQ_enable;

  int64_t priority = -1;
  if (IMetadata::getEntry<int64_t>(config.pConfigureParam.get(),
      MTK_POSTPROCDEV_VSE_STREAM_PRIORITY_CONTROL, priority) == true) {
    MY_LOGD("get priority: %lld", priority);
  } else {
    MY_LOGE("get priority Fail");
  }
  param->priority = priority;

  int32_t fps = 30;
  if (IMetadata::getEntry<int32_t>(config.pConfigureParam.get(),
      MTK_POSTPROCDEV_VSE_PROCESSING_FPS, fps) == true) {
    MY_LOGD("get fps : %d", fps);
  }
  param->fps = fps;

  param->useHWMM = mUseHWMM;
  param->isoThreshold = mIsoThreshold;
  param->isoOffset = mIsoOffset;
  param->useAIColor = mUseAIColor;
  param->previousTNC = mPreviousTNC;
  param->useAISeg = mUseAISeg;

  mAutoCropMode = 0;
  if (IMetadata::getEntry<uint8_t>(config.pConfigureParam.get(),
      MTK_POSTPROCDEV_VSE_CONFIG_AUTO_CROP, mAutoCropMode) == true) {
    MY_LOGD("mAutoCropMode : %d", mAutoCropMode);
  }

  // set default 1%
  float zoomReserveMargin = 1.01f;
  if (IMetadata::getEntry<float>(config.pConfigureParam.get(),
      MTK_POSTPROCDEV_VSE_ZOOM_RESERVE_MARGIN_RATIO, zoomReserveMargin)) {
    MY_LOGD("get zoomReserveMargin : %f", zoomReserveMargin);
  }
  param->zoomReserveMargin = zoomReserveMargin;

  // set default 1%
  int32_t customHint = -1;
  if (IMetadata::getEntry<int32_t>(config.pConfigureParam.get(),
      MTK_POSTPROCDEV_VSE_CUSTOM_HINT_FOR_TUNING, customHint)) {
    MY_LOGD("get customHint : %d", customHint);
  }
  param->customHint = customHint;

  int32_t enableHdr10Meta = 0;
  if (IMetadata::getEntry<int32_t>(config.pConfigureParam.get(),
      MTK_POSTPROCDEV_VSE_ENABLE_HDR10_META, enableHdr10Meta)) {
    MY_LOGD("get enableHdr10Meta : %d", enableHdr10Meta);
  }
  param->enableHdr10Meta = enableHdr10Meta;

  MY_LOGD("convertMetaToConfigYuvMcnr() success");

  return Core_OK;
}

auto CoreDeviceStreamImpl::convertReqToVrpReq(shared_ptr<RequestData>& req,
                                              shared_ptr<Request>& ppl_request)
    -> int32_t {
#define DECIDEPLATFORMDATA(_metadata_, _descriptor_) {}

  {
    ppl_request->requestId = req->mRequestNo;
    ppl_request->priv = reinterpret_cast<void*>(1000);

    int32_t sensorId = -1;
    if (req->mvPrivateMeta.size() != 0 &&
        req->mvPrivateMeta.begin()->second != nullptr) {
      if (IMetadata::getEntry<int32_t>(req->mvPrivateMeta.begin()->second.get(),
            MTK_HAL_REQUEST_SENSOR_ID, sensorId) != true) {
        MY_LOGE("get MTK_HAL_REQUEST_SENSOR_ID Fail");
      }
      MY_LOGD("vrp request %d sensorId: %d", req->mRequestNo, sensorId);
    }

    auto pframe =
      (mFeatureId ==
        MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_YUVMCNR_LOW_LATENCY) ?
        make_shared<NSCam::Vrp::PerframeYuvMcnrLT>() :
      (mFeatureId == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_HWME) ?
        make_shared<NSCam::Vrp::PerframeHwme>() :
      (mFeatureId == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_YUVMCNR_2PASS) ?
        make_shared<NSCam::Vrp::PerframeYuvMcnr2Pass>() :
        make_shared<NSCam::Vrp::PerframeYuvMcnr>();

    // Decide Platform Data of PerframeYuvMcnrDesc
    DECIDEPLATFORMDATA(req, pframe->ioPlatformData)

    auto f0ID = (req->mInBufs.begin())->first;
    auto f0width = (req->mInBufs.begin())->second->getImgSize().w;
    MY_LOGD_IF(mOpenLog, "vrp request %d IO:", req->mRequestNo);
    for (auto it : req->mInBufs) {
      MY_LOGD_IF(mOpenLog, "in-img buffer (%#" PRIx64 ") %dx%d", it.first,
              it.second->getImgSize().w, it.second->getImgSize().h);
      if (it.second->getImgSize().w > f0width) {
        f0ID = it.first;
      }
    }
    // obtain output buffer
    int64_t dstID = -1, dst2ID = -1;
    auto outBufNum = req->mOutBufs.size();
    MSize outBufSize = MSize(0, 0);
    MY_LOGD_IF(mOpenLog, "output buffer size: %zu", req->mOutBufs.size());
    if (req->mOutBufs.size() > 3) {
      MY_LOGE("Not support more than 3 output buffer");
      return Not_OK;
    }
    for (auto&& it : req->mOutBufs) {
      auto setOutBufSizeAndCreateImage = [&](
        std::shared_ptr<mcam::IImageBuffer>& pImageBuf,
        bool setBufSize = false) {
        if (setBufSize) {
          outBufSize.w = it.second->getImgSize().w;
          outBufSize.h = it.second->getImgSize().h;
        }
        pImageBuf = it.second->createImageBuffer();
      };
      if (it.first == streamID_tiny) {
        MY_LOGD_IF(mOpenLog, "tinyID (%#" PRIx64 ") %dx%d", it.first,
              it.second->getImgSize().w, it.second->getImgSize().h);
        setOutBufSizeAndCreateImage(pframe->outputTiny, outBufSize.size() == 0);
        continue;
      }

      if (it.first == streamID_mmap) {
        MY_LOGD_IF(mOpenLog, "mmapID (%#" PRIx64 ") %dx%d", it.first,
              it.second->getImgSize().w, it.second->getImgSize().h);
        setOutBufSizeAndCreateImage(pframe->outputMmap, outBufSize.size() == 0);
        continue;
      }

      if (it.first == streamID_conf) {
        MY_LOGD_IF(mOpenLog, "confID (%#" PRIx64 ") %dx%d", it.first,
              it.second->getImgSize().w, it.second->getImgSize().h);
        setOutBufSizeAndCreateImage(pframe->outputConf, outBufSize.size() == 0);
        continue;
      }

      if (dstID < 0) {
        dstID = it.first;
        if (it.second != nullptr) {
          MY_LOGD_IF(mOpenLog, "out buffer %p", it.second.get());
          MY_LOGD_IF(mOpenLog, "dstID (%#" PRIx64 ") %dx%d", it.first,
              it.second->getImgSize().w, it.second->getImgSize().h);
          setOutBufSizeAndCreateImage(pframe->outputMain, true);
        } else {
          MY_LOGE("out buffer is null (id: (%#" PRIx64 "))", dstID);
          return Not_OK;
        }
      } else {
        dst2ID = it.first;
        if (it.second == nullptr) {
          MY_LOGE("out buffer2 is null (id: (%#" PRIx64 "))", dst2ID);
          return Not_OK;
        }
        pframe->outputMain2 = it.second->createImageBuffer();
        MY_LOGD_IF(mOpenLog, "dst2ID (%#" PRIx64 ") %dx%d", it.first,
              it.second->getImgSize().w, it.second->getImgSize().h);
      }
    }

#define queryRoiEntry(meta, getVal, index, isSet) \
  do { \
    if (!IMetadata::getEntry<int64_t>(meta, \
        MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_ROI, getVal, index))\
      isSet = false;\
  } while (0);

#define queryRoiEntryF(meta, getVal, index, isSet) \
  do { \
    if (!IMetadata::getEntry<float>(meta, \
        MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_ROI_FLOAT, getVal, index))\
      isSet = false;\
  } while (0);

    if (outBufSize.size() == 0) {
      MY_LOGE("with out any output buffer");
      return Not_OK;
    }
    // TODO(MTK): need confirm if the meta assignment is correct and access
    // with correct sensorId In Meta
    IMetadata appMeta, halMeta;
    if (req->mvAppCameraResult.size() != 0 &&
        req->mvAppCameraResult.begin()->second != nullptr) {
      appMeta = *(req->mvAppCameraResult.begin()->second);
    } else {
      MY_LOGD_IF(mOpenLog, "req(%d) without p1 app result", req->mRequestNo);
    }
    if (req->mpAppControl != nullptr) {
      appMeta += *(req->mpAppControl);
    } else {
      MY_LOGD_IF(mOpenLog, "req(%d) without app control", req->mRequestNo);
    }

    if (req->mvPrivateMeta.size() != 0 &&
        req->mvPrivateMeta.begin()->second != nullptr) {
      halMeta = *(req->mvPrivateMeta.begin()->second);
    } else {
      MY_LOGD_IF(mOpenLog, "req(%d) without hal meta", req->mRequestNo);
    }
    pframe->inputAppMeta = std::make_shared<IMetadata>(appMeta);
    pframe->inputHalMeta = std::make_shared<IMetadata>(halMeta);
    pframe->outputHalMeta = std::make_shared<IMetadata>();

    // Decide default ROI if user not set
    auto setDefaultROI = [&](MRectF& defaultRoi) {
      MSizeF inSize(0, 0), roiSize(0, 0); MPointF roiPoint(0, 0);
      MSizeF outSize(outBufSize.w, outBufSize.h);
      auto InBufferF0 = req->mInBufs.find(streamIDMap_f0[sensorId]);
      if (InBufferF0 != req->mInBufs.end()) {
        inSize.w = InBufferF0->second->getImgSize().w;
        inSize.h = InBufferF0->second->getImgSize().h;
        bool cropUpDown = 1.0*outSize.w/outSize.h > 1.0*inSize.w/inSize.h;
        roiSize.w = cropUpDown ? inSize.w : 1.0*inSize.h/outSize.h*outSize.w;
        roiSize.h = cropUpDown ? 1.0*inSize.w/outSize.w*outSize.h : inSize.h;
        roiPoint.x = cropUpDown ? roiPoint.x : 1.0*(inSize.w-roiSize.w)/2;
        roiPoint.y = cropUpDown ? 1.0*(inSize.h-roiSize.h)/2 : roiPoint.y;
      }
      defaultRoi.p = roiPoint;
      defaultRoi.s = roiSize;
      MY_LOGD_IF(mOpenLog, "Default ROI [%f,%f,%f,%f]",
                 roiPoint.x, roiPoint.y, roiSize.w, roiSize.h);
    };
    MRectF defaultRoi;
    setDefaultROI(defaultRoi);
    if (mAutoCropMode) {
      MRectF halCrop;
      if (IMetadata::getEntry<MFLOAT>(&halMeta, MTK_SENSOR_SCALER_CROP_REGION,
            halCrop.p.x, 0) == true &&
          IMetadata::getEntry<MFLOAT>(&halMeta, MTK_SENSOR_SCALER_CROP_REGION,
            halCrop.p.y, 1) == true &&
          IMetadata::getEntry<MFLOAT>(&halMeta, MTK_SENSOR_SCALER_CROP_REGION,
            halCrop.s.w, 2) == true &&
          IMetadata::getEntry<MFLOAT>(&halMeta, MTK_SENSOR_SCALER_CROP_REGION,
            halCrop.s.h, 3) == true) {
        if ((defaultRoi.s.w * halCrop.s.h) >
          (defaultRoi.s.h * halCrop.s.w)) {
          halCrop.s.h = halCrop.s.w * defaultRoi.s.h / defaultRoi.s.w;
        } else if ((defaultRoi.s.w * halCrop.s.h) <
          (defaultRoi.s.h * halCrop.s.w)) {
          halCrop.s.w = halCrop.s.h * defaultRoi.s.w / defaultRoi.s.h;
        }
        if (halCrop.s.w < defaultRoi.s.w) {
          MY_LOGD_IF(mOpenLog, "Modify default crop.s.w(%f) -> (%f)",
               defaultRoi.s.w, halCrop.s.w);
          defaultRoi.p.x += (defaultRoi.s.w - halCrop.s.w) / 2.0f;
          defaultRoi.s.w = halCrop.s.w;
        }
        if (halCrop.s.h < defaultRoi.s.h) {
          MY_LOGD_IF(mOpenLog, "Modify default crop.s.h(%f) -> (%f)",
               defaultRoi.s.h, halCrop.s.h);
          defaultRoi.p.y += (defaultRoi.s.h - halCrop.s.h) / 2.0f;
          defaultRoi.s.h = halCrop.s.h;
        }
        if (mConfigParams->enableInlineWarp) {
          defaultRoi.p.x *= mConfigParams->warpMapRatio.w;
          defaultRoi.p.y *= mConfigParams->warpMapRatio.h;
          defaultRoi.s.w *= mConfigParams->warpMapRatio.w;
          defaultRoi.s.h *= mConfigParams->warpMapRatio.h;
        }
      }
    }
    MY_LOGD_IF(mOpenLog, "Default ROI [%f,%f,%f,%f]",
               defaultRoi.p.x, defaultRoi.p.y, defaultRoi.s.w, defaultRoi.s.h);

    std::map<int64_t, MRectF> outputs_roi;
    std::map<int64_t, int64_t> outputs_rot;
    std::map<int64_t, int64_t> outputs_flip;
    for (size_t i = 0; i < outBufNum; ++i) {
      int64_t streamId = 0, x = 0, y = 0, w = 0, h = 0;
      float streamId_f = 0, x_f = 0, y_f = 0, w_f = 0, h_f = 0;
      int64_t rotate = 0, flip = 0;
      bool isSet = true;
      queryRoiEntry(req->mpAppControl.get(), streamId, 5 * i + 0, isSet);
      queryRoiEntry(req->mpAppControl.get(), x, 5 * i + 1, isSet);
      queryRoiEntry(req->mpAppControl.get(), y, 5 * i + 2, isSet);
      queryRoiEntry(req->mpAppControl.get(), w, 5 * i + 3, isSet);
      queryRoiEntry(req->mpAppControl.get(), h, 5 * i + 4, isSet);
      MY_LOGD_IF(mOpenLog, "Get ROI [%ld,%ld,%ld,%ld]", x, y, w, h);

      x_f = static_cast<float>(x);
      y_f = static_cast<float>(y);
      w_f = static_cast<float>(w);
      h_f = static_cast<float>(h);

      bool isSetF = true;
      queryRoiEntryF(req->mpAppControl.get(), streamId_f, 5 * i + 0, isSetF);
      queryRoiEntryF(req->mpAppControl.get(), x_f, 5 * i + 1, isSetF);
      queryRoiEntryF(req->mpAppControl.get(), y_f, 5 * i + 2, isSetF);
      queryRoiEntryF(req->mpAppControl.get(), w_f, 5 * i + 3, isSetF);
      queryRoiEntryF(req->mpAppControl.get(), h_f, 5 * i + 4, isSetF);
      MY_LOGD_IF(mOpenLog, "Get ROI [%f,%f,%f,%f]", x_f, y_f, w_f, h_f);


      if (isSet || isSetF) {
        streamId = streamId_f ? static_cast<int64_t>(streamId_f) : streamId;
        MRectF rect(MPointF{x_f, y_f}, MSizeF{w_f, h_f});
        outputs_roi.emplace(streamId, rect);
      } else {
        outputs_roi.emplace(streamId, defaultRoi);
      }

      IMetadata::getEntry<int64_t>(req->mpAppControl.get(),
        MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_ORIENTATION,
        streamId, 2 * i + 0);
      IMetadata::getEntry<int64_t>(req->mpAppControl.get(),
        MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_ORIENTATION,
        rotate, 2 * i + 1);
      outputs_rot.emplace(streamId, rotate);
      MY_LOGD_IF(mOpenLog, "Get Rotate [(%#" PRIx64 ")%ld]", streamId, rotate);

      IMetadata::getEntry<int64_t>(req->mpAppControl.get(),
        MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_FLIP,
        streamId, 2 * i + 0);
      IMetadata::getEntry<int64_t>(req->mpAppControl.get(),
        MTK_POSTPROCDEV_VSE_DESTINATION_IMAGE_FLIP,
        flip, 2 * i + 1);
      outputs_flip.emplace(streamId, flip);
      MY_LOGD_IF(mOpenLog, "Get Rotate [(%#" PRIx64 ")%ld]", streamId, flip);
    }
#undef queryRoiEntry
    MY_LOGD_IF(mOpenLog, "create out +");
    if (outBufNum == 0) return Not_OK;

    if (outputs_roi.count(dstID))
      pframe->descriptor.outputROI = outputs_roi[dstID];
    else
      pframe->descriptor.outputROI = defaultRoi;
    if (outputs_rot.count(dstID))
      pframe->descriptor.orientationOutputMain = outputs_rot[dstID];
    if (outputs_flip.count(dstID))
      pframe->descriptor.flipOutputMain = outputs_flip[dstID];

    if (outputs_roi.count(dst2ID))
      pframe->descriptor.outputROI2 = outputs_roi[dst2ID];
    else
      pframe->descriptor.outputROI2 = defaultRoi;
    if (outputs_rot.count(dst2ID))
      pframe->descriptor.orientationOutputMain2 = outputs_rot[dst2ID];
    if (outputs_flip.count(dst2ID))
      pframe->descriptor.flipOutputMain2 = outputs_flip[dst2ID];

    if (outputs_roi.count(streamID_tiny))
      pframe->descriptor.outputROI_Tiny = outputs_roi[streamID_tiny];
    else
      pframe->descriptor.outputROI_Tiny = defaultRoi;
    if (outputs_rot.count(streamID_tiny))
      pframe->descriptor.orientationOutputTiny = outputs_rot[streamID_tiny];
    if (outputs_flip.count(streamID_tiny))
      pframe->descriptor.flipOutputTiny = outputs_flip[streamID_tiny];
    MY_LOGD_IF(mOpenLog, "create out -");

    MRectF roi;
    IMetadata::getEntry<float>(req->mpAppControl.get(),
        MTK_POSTPROCDEV_VSE_STREAM_INLINE_WARP_ROI,
        roi.p.x, 0);

    IMetadata::getEntry<float>(req->mpAppControl.get(),
        MTK_POSTPROCDEV_VSE_STREAM_INLINE_WARP_ROI,
        roi.p.y, 1);

    IMetadata::getEntry<float>(req->mpAppControl.get(),
        MTK_POSTPROCDEV_VSE_STREAM_INLINE_WARP_ROI,
        roi.s.w, 2);

    IMetadata::getEntry<float>(req->mpAppControl.get(),
        MTK_POSTPROCDEV_VSE_STREAM_INLINE_WARP_ROI,
        roi.s.h, 3);

    pframe->descriptor.inlineWarpROI = roi;

    pframe->enablePQ = mPQ_enable;

    IMetadata::IEntry const& entry =
      req->mpAppControl->entryFor(MTK_POSTPROCDEV_VSE_FEATURE_CONTROL);
    if (!entry.isEmpty()) {
      for (auto i = 0; i < entry.count(); i += 2) {
        auto control = entry.itemAt(i, Type2Type<MINT64>());
        auto value = entry.itemAt(i+1, Type2Type<MINT64>());
        switch (control) {
          case MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_YUVMCNR_PQ_DIP_ENABLE:
            pframe->enablePQ = value;
            MY_LOGD("get pq_enable: %d", pframe->enablePQ);
            break;
          case MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_YUVMCNR_RESET_TNR:
            pframe->resetTNR = value;
            MY_LOGD("get resetTNR: %d", pframe->resetTNR);
            break;
          case MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_2PASS_SEAMLESS_MODE:
            if (mFeatureId ==
                  MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_YUVMCNR_2PASS) {
              auto pframe_2pass =
                static_cast<Vrp::PerframeYuvMcnr2Pass*>(pframe.get());
              pframe_2pass->is2PassMode =
                (value ==
                MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_2PASS_SEAMLESS_MODE_2PASS);
              MY_LOGD("get 2pass mode: %lld", value);
            }
            break;
          case MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_YUVMCNR_INLINE_WARP_LATENCY_OPTIMIZATION:
            if (mEnable_inline) {
              pframe->isInlineWarpCost = value;
              MY_LOGD("get isInlineWarpCost: %lld", value);
            }
            break;
        }
      }
    }

    // In ImageStreamBuffer
    auto InBuffer = req->mInBufs.find(streamIDMap_f0[sensorId]);
    if (InBuffer != req->mInBufs.end()) {
      pframe->inputMain = InBuffer->second->createImageBuffer();
      MY_LOGD_IF(mOpenLog, "f0 (%#" PRIx64 ") %dx%d stride:%ld",
          streamIDMap_f0[sensorId],
          InBuffer->second->getImgSize().w, InBuffer->second->getImgSize().h,
          InBuffer->second->getBufStridesInBytes(0));
    }
    if (streamIDMap_f1[sensorId] != -1) {
      auto InBuffer = req->mInBufs.find(streamIDMap_f1[sensorId]);
      if (InBuffer != req->mInBufs.end()) {
        pframe->inputScaled0 = InBuffer->second->createImageBuffer();
        MY_LOGD_IF(mOpenLog, "f1 (%#" PRIx64 ") %dx%d stride:%ld",
          streamIDMap_f1[sensorId],
          InBuffer->second->getImgSize().w, InBuffer->second->getImgSize().h,
          InBuffer->second->getBufStridesInBytes(0));
      }
    }
    if (streamIDMap_ME[sensorId] != -1) {
      auto InBuffer = req->mInBufs.find(streamIDMap_ME[sensorId]);
      if (InBuffer != req->mInBufs.end()) {
        pframe->inputStat0 = InBuffer->second->createImageBuffer();
        MY_LOGD_IF(mOpenLog, "ME (%#" PRIx64 ") %dx%d stride:%ld",
          streamIDMap_ME[sensorId],
          InBuffer->second->getImgSize().w, InBuffer->second->getImgSize().h,
          InBuffer->second->getBufStridesInBytes(0));
      }
    }
    if (streamIDMap_tME[sensorId] != -1) {
      auto InBuffer = req->mInBufs.find(streamIDMap_tME[sensorId]);
      if (InBuffer != req->mInBufs.end()) {
        pframe->inputTStat0 = InBuffer->second->createImageBuffer();
        MY_LOGD_IF(mOpenLog, "tME (%#" PRIx64 ") %dx%d stride:%ld",
          streamIDMap_tME[sensorId],
          InBuffer->second->getImgSize().w, InBuffer->second->getImgSize().h,
          InBuffer->second->getBufStridesInBytes(0));
      }
    }
    if (streamIDMap_bmp_f0[sensorId] != -1) {
      auto InBuffer = req->mInBufs.find(streamIDMap_bmp_f0[sensorId]);
      if (InBuffer != req->mInBufs.end()) {
        pframe->inputBlurMapMain = InBuffer->second->createImageBuffer();
        MY_LOGD_IF(mOpenLog, "bmp_f0 (%#" PRIx64 ") %dx%d stride:%ld",
          streamIDMap_bmp_f0[sensorId],
          InBuffer->second->getImgSize().w, InBuffer->second->getImgSize().h,
          InBuffer->second->getBufStridesInBytes(0));
      }
    }
    if (streamIDMap_bmp_f1[sensorId] != -1) {
      auto InBuffer = req->mInBufs.find(streamIDMap_bmp_f1[sensorId]);
      if (InBuffer != req->mInBufs.end()) {
        pframe->inputBlurMapScaled0 = InBuffer->second->createImageBuffer();
        MY_LOGD_IF(mOpenLog, "bmp_f1 (%#" PRIx64 ") %dx%d stride:%ld",
          streamIDMap_bmp_f1[sensorId],
          InBuffer->second->getImgSize().w, InBuffer->second->getImgSize().h,
          InBuffer->second->getBufStridesInBytes(0));
      }
    }
    if (mEnableWarpMapTag) {
      MY_LOGD_IF(mOpenLog, "fillWarpMapContentFromMeta [+]");
      auto buf = fillWarpMapContentFromMeta(
        req->mRequestNo, req->mpAppControl.get());
      MY_LOGD_IF(mOpenLog, "fillWarpMapContentFromMeta [-]");
      if (buf == nullptr) {
        MY_LOGE("fillWarpMapContentFromMeta failed");
        return Not_OK;
      }
      pframe->inputWarpMap = buf;
      MY_LOGD("wrap %dx%d stride:%lu",
          buf->getImgSize().w, buf->getImgSize().h,
          buf->getBufStridesInBytes(0));
    } else if (streamIDMap_warp.count(sensorId) &&
               streamIDMap_warp[sensorId] != -1) {
      auto InBuffer = req->mInBufs.find(streamIDMap_warp[sensorId]);
      if (InBuffer != req->mInBufs.end()) {
        pframe->inputWarpMap = InBuffer->second->createImageBuffer();
        MY_LOGD("wrap (%#" PRIx64 ") %dx%d stride:%ld",
          streamIDMap_warp[sensorId],
          InBuffer->second->getImgSize().w, InBuffer->second->getImgSize().h,
          InBuffer->second->getBufStridesInBytes(0));
      }
    }

    int64_t needCurrentSync = -1;
    if (IMetadata::getEntry<int64_t>(pframe->inputAppMeta.get(),
          MTK_POSTPROCDEV_VSE_CONCURRENT_REQUEST_ID, needCurrentSync) == true
          && needCurrentSync != -1) {
      int64_t count = 0;
      if (IMetadata::getEntry<int64_t>(pframe->inputAppMeta.get(),
            MTK_POSTPROCDEV_VSE_CONCURRENT_REQUEST_COUNT, count) != true) {
        MY_LOGE("get CONCURRENT_REQUEST_COUNT Fail");
      }
      int64_t index = 0;
      if (IMetadata::getEntry<int64_t>(pframe->inputAppMeta.get(),
            MTK_POSTPROCDEV_VSE_CONCURRENT_REQUEST_INDEX, index) != true) {
        MY_LOGE("get CONCURRENT_REQUEST_INDEX Fail");
      }
      int64_t hint = 0;
      int64_t ordered_index = 0;
      for (size_t i = 0, n = 0; i < count; ++i) {
        if (IMetadata::getEntry<int64_t>(pframe->inputAppMeta.get(),
            MTK_POSTPROCDEV_VSE_CONCURRENT_REQUEST_HINT, hint, n++) != true) {
          MY_LOGE("get CONCURRENT_REQUEST_HINT Fail");
        }
        if (IMetadata::getEntry<int64_t>(pframe->inputAppMeta.get(),
            MTK_POSTPROCDEV_VSE_CONCURRENT_REQUEST_HINT,
            ordered_index, n++) == true) {
            if (index == ordered_index) {
              pframe->concurrentPriority = i;
              pframe->concurrentIndex = index;
              pframe->concurrentCount = count;
              break;
            }
        }
      }
    }


    // TODO(MTK): assign the correct sensorId.
    pframe->sensorId = sensorId;

    ppl_request->perframe = pframe;
  }

  MY_LOGD_IF(mOpenLog, "convertReqToVrpReq() success");
  return Core_OK;
}

auto CoreDeviceStreamImpl::configPipelineModel(
  std::shared_ptr<IMetadata> pConfigureParam) -> int {
  if (mEnableWarpMapTag) {
    if (initWarpMapBufferPool(5) != Core_OK) {
      MY_LOGE("create warp map buffer pool failed");
      return Not_OK;
    }
  }
  MY_LOGD("VideoReprocPipe::init Start");

  if (!(mPipelineModel->config(mConfigParams) == Core_OK)) {
    MY_LOGE("VideoReprocPipe::config Fail");
    return Not_OK;
  } else {
    mPipelineModel->registerResultCallback(move(mPipelineCallback));
    MY_LOGD("VideoReprocPipe::registerResultCallback() Start");
  }

  if (!(mPipelineModel->init() == Core_OK)) {
    MY_LOGE("VideoReprocPipe::init Fail");
    return Not_OK;
  }

  if (!(mPipelineModel->start() == Core_OK)) {
    MY_LOGE("VideoReprocPipe::start Fail");
    return Not_OK;
  }
  return Core_OK;
}

auto CoreDeviceStreamImpl::waitUntilConfigDone(const char* szCallName) -> int {
    int err = 0;
    if ( !mAsyncConfigFutures.empty() ) {
        MY_LOGI("%s: wait for pipeline model config done", szCallName);
        std::unique_lock<std::mutex> _l(mAsyncConfigLock);
        if ( !mAsyncConfigFutures.empty() ) {
            for (auto& f : mAsyncConfigFutures) {
                int result = f.get();
                if ( 0 != result ) {
                    MY_LOGE("fail to configure - err:%d", err);
                    err = result;
                }
            }
            mAsyncConfigFutures.clear();
        }
        MY_LOGI("%s: pipeline config done - err:%d", szCallName, err);
    }
    return err;
}

auto CoreDeviceStreamImpl::getDBSetting(
    InternalStreamConfig const& config) -> void {
  const auto& configMeta = config.pConfigureParam.get();
  IMetadata::Memory data;
  configMeta->burstRead([&](const IMetadata::BurstEntry &entry) {
    return entry.readEntry<IMetadata::Memory>(MTK_HALCORE_RESULT_MCNR_DB_DATA,
                                              data);
  });

  if (data.size() == 0) {
    MY_LOGD("Didn't set MTK_HALCORE_RESULT_MCNR_DB_DATA");
  } else {
    MY_LOGD("read metadata DB +");
    const auto mcnrMode =
        reinterpret_cast<const StreamingFeatureSetting::MCNRConfig::MCNRMode*>(
            data.array());
    if (mcnrMode != nullptr) {
      mDS = mcnrMode->dsNum;
      mLayer = mcnrMode->layerNum;
      mUsePFT = mcnrMode->usePFT;
      mUseHWMM = mcnrMode->useHWMM;
      mIsoThreshold = mcnrMode->isoThreshold;
      mIsoOffset = mcnrMode->isoOffset;
      mUseAIColor = mcnrMode->useAIColor;
      mPreviousTNC = mcnrMode->previousTNC;
      mUseAISeg = mcnrMode->useAISeg;
    }

    MY_LOGD(
      "get DB setting (MCNRMode): mDS: %d, mLayer: %d, mUsePFT: %d, "
      "mUseHWMM: %d, mIsoThreshold: %d, mIsoOffset: %d, mUseAIColor: %d, "
      "mPreviousTNC: %d, mUseAISeg: %d",
      mDS, mLayer, mUsePFT, mUseHWMM, mIsoThreshold, mIsoOffset, mUseAIColor,
      mPreviousTNC, mUseAISeg);
    MY_LOGD("read metadata DB -");
  }
}

auto CoreDeviceStreamImpl::configureCore(
  InternalStreamConfig const& config,
  ConfigResult& result)
    -> int {
  std::lock_guard<std::timed_mutex> _l(mLock);
  MY_LOGD("configure + ");
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
            DEBUG_NAME, 0);
  if (mLogLevel > 0) {
    mOpenLog = true;
  }

  if (IMetadata::getEntry<int64_t>(config.pConfigureParam.get(),
      MTK_POSTPROCDEV_VSE_CONFIG_FEATURES, mFeatureId) != true) {
    MY_LOGE("get FEATURE Fail");
  }

  getDBSetting(config);

  IMetadata::IEntry const& entry =
      config.pConfigureParam->entryFor(
        MTK_POSTPROCDEV_VSE_FEATURE_CONTROL);
  if (!entry.isEmpty()) {
    for (auto i = 0; i < entry.count(); i += 2) {
      auto control = entry.itemAt(i, Type2Type<MINT64>());
      auto value = entry.itemAt(i+1, Type2Type<MINT64>());
      switch (control) {
        case (MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_YUVMCNR_INLINE_WARP_ENABLE):
          mEnable_inline = value;
          MY_LOGD("get enable_inline: 0x%d", mEnable_inline);
          break;
        case (MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_YUVMCNR_PQ_DIP_ENABLE):
          mPQ_enable = value;
          MY_LOGD("get pq_enable: %d", mPQ_enable);
          break;
        case (MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_YUVMCNR_DOWNSCALE_LEVEL):
          mDS = value;
          MY_LOGD("get ds_level: %d", mDS);
          break;
        case (MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_YUVMCNR_LAYER):
          mLayer = value;
          MY_LOGD("get layer : %d", mLayer);
          break;
        case (MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_HWME_WARPMAP_BASED_SIZE):
          mWarpmapBasedSize = MSize(value << 48 >> 48, value >> 16);
          MY_LOGD("get warpmapBasedSize : %ldx%ld (%ld)",
                   value << 48 >> 48, value >> 16, value);
          break;
        case (MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_YUVMCNR_DYNAMIC_INPUT):
          mDynamicInput = value;
          MY_LOGD("get dynamicInput : %d", mDynamicInput);
          break;
      }
    }
  }

  if (mFeatureId == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_RAW_SPLITTER
    || mFeatureId == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_TK_STREAMING) {
    MY_LOGI("create streaming pipeline model");
    if (config.SensorIdSet.size() == 0) {
      MY_LOGE("sensor id set is empty");
      return Not_OK;
    }
    ModelCreationParams params;
    params.id = 0;
    params.camId = config.SensorIdSet[0];
    params.sensorIds = config.SensorIdSet;
    mOfflinePipe = std::make_shared<PipelineModelStream>(params);
    mOfflinePipeCB = std::make_shared<OffPipeCallback>(shared_from_this());
    if (mOfflinePipe->open("CoreDevStream", mOfflinePipeCB) != Core_OK) {
      MY_LOGE("open streaming pipe failed");
      return Not_OK;
    }
    if (mOfflinePipe->configurePipe(config, result) != Core_OK) {
      MY_LOGE("configure streaming pipe failed");
      return Not_OK;
    }
    MY_LOGD("configure streaming pipeline model - ");
    return Core_OK;
  }

  mOfflinePipe = nullptr;
  mOfflinePipeCB = nullptr;
  mConfigParams =
    (mFeatureId == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_YUVMCNR_LOW_LATENCY) ?
      make_shared<NSCam::Vrp::ConfigYuvMcnrLT>() :
    (mFeatureId == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_HWME) ?
      make_shared<NSCam::Vrp::ConfigHwme>() :
    (mFeatureId == MTK_POSTPROCDEV_VSE_AVAILABLE_FEATURES_YUVMCNR_2PASS) ?
      make_shared<NSCam::Vrp::ConfigYuvMcnr2Pass>() :
      make_shared<NSCam::Vrp::ConfigYuvMcnr>();
  if (mConfigParams == nullptr) {
    MY_LOGE("mConfigParams make shard Fail");
    return Not_OK;
  }

  MY_LOGD("convertMetaToConfigYuvMcnr Start");
  if (!(CoreDeviceStreamImpl::convertMetaToConfigYuvMcnr(
            config, mConfigParams, result) == Core_OK)) {
    MY_LOGE("convertMetaToConfigYuvMcnr Fail");
    return Not_OK;
  }

  MY_LOGD("create VideoReprocPipe, feature: %d", mConfigParams->fid);
  int Id = 0;
  auto CamId = mSensorIds[0];
  mPipelineModel =
      NSCam::Vrp::VideoReprocPipe::create(mConfigParams->fid);
  if (mPipelineModel == nullptr) {
    MY_LOGE("mPipelineModel(VideoReprocPipe) create Fail");
    return Not_OK;
  }

  mPipelineCallback = make_shared<CoreDeviceVrpCallback>(shared_from_this());

  {
      std::unique_lock<std::mutex> _l(mAsyncConfigLock);
      mAsyncConfigFutures.push_back(
        std::async(
          std::launch::async,
          &CoreDeviceStreamImpl::configPipelineModel,
          this,
          config.pConfigureParam));
  }

  MY_LOGD("configure - ");
  return Core_OK;
}

auto CoreDeviceStreamImpl::processReqCore(int32_t reqNo,
                                          vector<shared_ptr<RequestData>> reqs)
    -> int {
  std::lock_guard<std::timed_mutex> _l(mLock);
  MY_LOGD_IF(mOpenLog, "processReqCore + ");
  int err = Core_OK;

  if (mOfflinePipe != nullptr) {
    if (mOfflinePipe->processReqPipe(reqNo, reqs) != Core_OK) {
      MY_LOGE("streaming pipe process req(%d) failed", reqNo);
      return Not_OK;
    }
    MY_LOGD_IF(mOpenLog, "processReqCore(streaming pipe) + ");
    return Core_OK;
  }

  for (size_t r = 0; r < reqs.size(); ++r) {
    auto& req = reqs[r];
    auto ppl_request = make_shared<NSCam::Vrp::Request>();

    MY_LOGD_IF(mOpenLog, "convertReqToVrpReq Start");
    if (!(CoreDeviceStreamImpl::convertReqToVrpReq(req, ppl_request) ==
          Core_OK)) {
      MY_LOGE("convertReqToVrpReq Fail");
      return Not_OK;
    }

    int errConfig = waitUntilConfigDone(__FUNCTION__);
    MY_LOGE_IF(0 != errConfig, "fail to configure - err:%d", errConfig);

    MY_LOGD("VideoReprocPipe::enque Start, reqNo: %d", reqNo);
    if (!(mPipelineModel->enque(ppl_request) == Core_OK)) {
      MY_LOGE("VideoReprocPipe::enque Fail");
      return Not_OK;
    }
    MY_LOGD_IF(mOpenLog, "enqued requestNo=%d", req->mRequestNo);
  }

  MY_LOGD_IF(mOpenLog, "processReqCore - ");
  return err;
}

auto CoreDeviceStreamImpl::closeCore() -> int32_t {
  std::lock_guard<std::timed_mutex> _l(mLock);
  MY_LOGD("closeCore + ");

  if (mPipelineModel != nullptr) {
    int errConfig = waitUntilConfigDone(__FUNCTION__);
    MY_LOGE_IF(0 != errConfig, "fail to configure - err:%d", errConfig);
    mPipelineModel->flush();
    mPipelineModel->stop();
    mPipelineModel->uninit();
  }

  if (mOfflinePipe != nullptr) {
    mOfflinePipe->beginFlush();
    mOfflinePipe->endFlush();
    if (mOfflinePipeCB != nullptr) {
      mOfflinePipeCB->waitForReqDrained(0);
    }
    mOfflinePipe->close();
  }

  mPipelineModel = nullptr;
  mPipelineCallback = nullptr;
  mConfigParams = nullptr;
  mOfflinePipe = nullptr;
  mOfflinePipeCB = nullptr;

  if (mEnableWarpMapTag) {
    MY_LOGD("destroyWarpMapBufferToPool");
    destroyWarpMapBufferToPool();
  }

  MY_LOGD("closeCore - ");
  return Core_OK;
}

auto CoreDeviceStreamImpl::flushCore() -> int32_t {
  std::lock_guard<std::timed_mutex> _l(mLock);
  MY_LOGD("flushCore + ");

  if (mPipelineModel != nullptr) {
    int errConfig = waitUntilConfigDone(__FUNCTION__);
    MY_LOGE_IF(0 != errConfig, "fail to configure - err:%d", errConfig);
    mPipelineModel->flush();
  }

  if (mOfflinePipe != nullptr) {
    mOfflinePipe->beginFlush();
    mOfflinePipe->endFlush();
    if (mOfflinePipeCB != nullptr) {
      mOfflinePipeCB->waitForReqDrained(0);
    }
  }

  MY_LOGD("flushCore - ");
  return Core_OK;
}

auto CoreDeviceStreamImpl::initWarpMapBufferPool(int32_t maxBufferNum) -> int {
  std::unique_lock<std::mutex> _l(mWarpMapPoolLock);
  for (int32_t i = 0; i < maxBufferNum; i++) {
    mcam::IImageBufferAllocator::ImgParam imgParam(
        NSCam::eImgFmt_WARP_2PLANE, mWarpMapSize,
        (mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_SW_MASK));
    imgParam.strideAlignInPixel = WMP_STRIDE_ALIGN_PIXEL;
    auto warpMapBuf = mcam::IImageBufferAllocator::alloc(
      "CoreDeviceStreamImpl", "WarpMapBuf", imgParam);
    if (warpMapBuf.get() == nullptr) {
      MY_LOGE("NULL warp map buffer");
      return Not_OK;
    }
    mWarpMapBufferPool.push_back(warpMapBuf);
    mMaxWarpMapBufNum++;
  }
  mWarpMapPoolCond.notify_all();
  return Core_OK;
}

auto CoreDeviceStreamImpl::getWarpMapBufferFromPool(int32_t reqNo)
    -> shared_ptr<mcam::IImageBuffer> {
  std::unique_lock<std::mutex> _l(mWarpMapPoolLock);
  if (mWarpMapBufferPool.size() > 0) {
    auto buf = mWarpMapBufferPool.back();
    mWarpMapBufferPool.pop_back();
    mWarpBufMap.emplace(reqNo, buf);
    return buf;
  }
  // wait for release buffer to pool
  MY_LOGD("wait for warp map buffer release to pool");
  mWarpMapPoolCond.wait_for(_l, std::chrono::milliseconds(5000),
      [&] { return (mWarpMapBufferPool.size() > 0); });
  if (mWarpMapBufferPool.size() > 0) {
    auto buf = mWarpMapBufferPool.back();
    mWarpMapBufferPool.pop_back();
    mWarpBufMap.emplace(reqNo, buf);
    return buf;
  }
  MY_LOGE("wait warp map buffer from pool timeout: 5000 ms");
  return nullptr;
}

auto CoreDeviceStreamImpl::releaseWarpMapBufferToPool(
    int32_t reqNo) -> int {
  std::unique_lock<std::mutex> _l(mWarpMapPoolLock);
  if (mWarpBufMap.count(reqNo)) {
    mWarpMapBufferPool.push_back(mWarpBufMap.at(reqNo));
    mWarpBufMap.erase(reqNo);
  }
  mWarpMapPoolCond.notify_all();
  return Core_OK;
}

auto CoreDeviceStreamImpl::destroyWarpMapBufferToPool() -> int {
  std::unique_lock<std::mutex> _l(mWarpMapPoolLock);
  while (mWarpMapBufferPool.size() < mMaxWarpMapBufNum) {
    MY_LOGD("wait warp map buffer release to pool");
    MY_LOGD("current pool size : %zu, mMaxWarpMapBufNum : %d",
            mWarpMapBufferPool.size(), mMaxWarpMapBufNum);
    mWarpMapPoolCond.wait(_l);
  }

  mWarpMapBufferPool.clear();
  mWarpBufMap.clear();
  return Core_OK;
}

auto CoreDeviceStreamImpl::fillWarpMapContentFromMeta(
  int32_t reqNo,
  IMetadata* appMeta)
  -> shared_ptr<mcam::IImageBuffer> {
  if (appMeta == nullptr) {
    MY_LOGE("appMeta == nullptr");
    return nullptr;
  }

  auto warpMapBuf = getWarpMapBufferFromPool(reqNo);
  if (warpMapBuf == nullptr) {
    MY_LOGE("getWarpMapBufferFromPool failed");
    return nullptr;
  }
  if (!warpMapBuf->lockBuf("CoreDeviceStreamImpl_WarpMap",
                             (mcam::eBUFFER_USAGE_HW_CAMERA_READ |
                              mcam::eBUFFER_USAGE_SW_MASK))) {
    MY_LOGE("lock Buffer failed");
    releaseWarpMapBufferToPool(reqNo);
    return nullptr;
  }

  // fill warp map content from tag
  IMetadata::IEntry entry =
      appMeta->entryFor(MTK_POSTPROCDEV_VSE_WARPMAP_CONTENT);
  int* pBufferVA_x = reinterpret_cast<int*>(warpMapBuf->getBufVA(0));
  int* pBufferVA_y = reinterpret_cast<int*>(warpMapBuf->getBufVA(1));
  const size_t sizeInPixel = mWarpMapSize.w * mWarpMapSize.h;
  const size_t tagEntryCont = entry.count();
  if ((2* sizeInPixel) != tagEntryCont) {
    MY_LOGE("tagEntryCont != 2*sizeInPixel, tagEntryCont=%zu, sizeInPixel=%zu",
            tagEntryCont, sizeInPixel);
    warpMapBuf->unlockBuf("CoreDeviceStreamImpl_WarpMap");
    releaseWarpMapBufferToPool(reqNo);
    return nullptr;
  }
  int iter = 0;
  const int32_t *mapXData = reinterpret_cast<const int32_t *>(entry.data());
  const int32_t *mapYData = (mapXData + sizeInPixel);
  for (int j = 0; j < mWarpMapSize.h; j++) {
    for (int i = 0; i < mWarpMapSize.w; i++) {
      if (const int32_t * mapXDataIter = (mapXData + iter)) {
        if (const int32_t * mapYDataIter = (mapYData + iter)) {
          pBufferVA_x[j * mWarpMapBufSize.w + i] =
              *(mapXDataIter);
          pBufferVA_y[j * mWarpMapBufSize.w + i] =
              *(mapYDataIter);
        } else {
          MY_LOGF("mapYData + iter is nullptr");
        }
      } else {
        MY_LOGF("mapXData iter is nullptr");
      }
      iter++;
    }
    if (mWarpMapBufSize.w > mWarpMapSize.w) {
      // Fill in 0 for 2 pixel align
      pBufferVA_x[j * mWarpMapBufSize.w + mWarpMapSize.w] = 0;
      pBufferVA_y[j * mWarpMapBufSize.w + mWarpMapSize.w] = 0;
    }
  }
  warpMapBuf->unlockBuf("CoreDeviceStreamImpl_WarpMap");

  return warpMapBuf;
}

int32_t CoreDeviceStreamImpl::performCallback(ResultData const& result) {
  MY_LOGD("CoreDeviceStreamImpl::performCallback +");
  if (mEnableWarpMapTag && result.bCompleted) {
    releaseWarpMapBufferToPool(result.requestNo);
  }
  CoreDeviceBase::performCallback(std::move(result));
  MY_LOGD("CoreDeviceStreamImpl::performCallback -");
  return 0;
}

ConfigYuvMcnr::DynamicInput
CoreDeviceStreamImpl::toVrpDynamicInput(int32_t dynamicInput) {
  switch (dynamicInput) {
    case MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_YUVMCNR_DYNAMIC_INPUT_ME:
      return ConfigYuvMcnr::DynamicInput::ME;
    case MTK_POSTPROCDEV_VSE_FEATURE_CONTROL_YUVMCNR_DYNAMIC_INPUT_F1_ME:
      return ConfigYuvMcnr::DynamicInput::F1_ME;
    default:
      return ConfigYuvMcnr::DynamicInput::NONE;
  }
}

CoreDeviceVrpCallback::~CoreDeviceVrpCallback() {
  MY_LOGI("destroy CoreDeviceVrpCallback");
}

CoreDeviceVrpCallback::CoreDeviceVrpCallback(
    shared_ptr<CoreDeviceBase> pDevice) {
  mwpDevice = pDevice;
  MY_LOGI("create CoreDeviceVrpCallback");
}

auto CoreDeviceVrpCallback::convertVrpResponseToResultData(
    shared_ptr<NSCam::Vrp::Response>&& resp,
    ResultData* result) -> int32_t {
  result->requestNo = resp->req->requestId;
  result->status = resp->status;
  result->pMetaRet = resp->pMetaRet;
  result->pMetaHal = resp->pMetaHal;
  result->bCompleted = resp->bCompleted;
  result->bLastMeta = resp->bLastMeta;
  result->completedBufs = resp->completedBufs;

  MY_LOGD("requestID: %d, response: status = %d", result->requestNo,
          resp->status);
  return Core_OK;
}

auto CoreDeviceVrpCallback::onProcessed(shared_ptr<Response>&& resp) -> void {
  ResultData result;
  if (!CoreDeviceVrpCallback::convertVrpResponseToResultData(
          move(resp), &result) == Core_OK) {
    MY_LOGE("convertVrpResponseToResultData Fail");
  }
  auto pDevice = mwpDevice.lock();
  if (pDevice == nullptr ||
      !pDevice->performCallback(result) == Core_OK) {
    MY_LOGE("performCallback Fail");
  }
}

// pipeline model callback
OffPipeCallback::~OffPipeCallback() {
  MY_LOGI("destroy OffPipeCallback");
}

OffPipeCallback::OffPipeCallback(
    shared_ptr<CoreDeviceBase> pDevice) {
  mwpDevice = pDevice;
  MY_LOGI("create OffPipeCallback");
}

auto OffPipeCallback::convertUserUpdateToResultData(
    UserOnFrameUpdated const& params,
    ResultData& result) -> int32_t {
  MY_LOGD("convertUserUpdateToResultData(), requestNo: %d, FEnd : %d",
          params.requestNo, params.bFrameEnd);
  result.requestNo = params.requestNo;
  result.bCompleted = params.bFrameEnd;
  result.bLastMeta = params.blastMeta;

  auto metaRet = std::make_shared<IMetadata>();
  auto metaRethal = std::make_shared<IMetadata>();

  for (auto const& OutMetaBuf : params.vOutMeta) {
    if (OutMetaBuf->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
      continue;
    }
    auto OutMeta = OutMetaBuf->tryReadLock(LOG_TAG);
    if (OutMeta != nullptr) {
      *(metaRet.get()) += *OutMeta;
      OutMetaBuf->unlock(LOG_TAG, OutMeta);
    }
  }
  for (auto const& OutMetaBufHal : params.vOutMetahal) {
    if (OutMetaBufHal->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
      continue;
    }
    auto OutMetaHal = OutMetaBufHal->tryReadLock(LOG_TAG);
    if (OutMetaHal != nullptr) {
      *(metaRethal.get()) += *OutMetaHal;
      OutMetaBufHal->unlock(LOG_TAG, OutMetaHal);
    }
  }
  result.pMetaHal = metaRethal;
  result.pMetaRet = metaRet;
  result.completedBufs = params.vBufs;
  result.status = params.bufStatus;

  MY_LOGD("convertUserUpdateToResultData() success");
  return Core_OK;
}

auto OffPipeCallback::onFrameUpdated(UserOnFrameUpdated const& params)
    -> void {
  MY_LOGD("onFrameUpdated() +");
  ResultData result;
  if (!OffPipeCallback::convertUserUpdateToResultData(params, result) ==
      Core_OK) {
    MY_LOGE("convertUserUpdateToResultData Fail");
  }

  auto pDevice = mwpDevice.lock();
  MY_LOGD("performCallback() start");
  if (pDevice == nullptr || !pDevice->performCallback(result) == Core_OK) {
    MY_LOGE("performCallback Fail");
  }
  MY_LOGD("onFrameUpdated() -");
}

auto OffPipeCallback::registerReq(uint32_t const& req) -> void {
  MY_LOGD("registerReq");
}

auto OffPipeCallback::waitForReqDrained(int32_t const& operation)
  -> void {
  MY_LOGD("waitForReqDrained");
}

};  // namespace model
};  // namespace CoreDev
};  // namespace v3
};  // namespace NSCam
