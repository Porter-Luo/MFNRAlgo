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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifdef LOG_TAG
#undef LOG_TAG
#endif  // LOG_TAG
#define LOG_TAG "mtkcam/TPI_MTK_SAT"
//
#include <unordered_map>
#include <algorithm>
#include <utility>
#include <future>
#include <memory>
#include <vector>
#include <string>
#include <queue>
#include <cmath>
//
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/hw/IGenericContainer.h"  // for data share
#include "mtkcam-interfaces/utils/hw/IFDContainer.h"  // for fd data share
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/thirdparty/core/sensorcontroldecision/types.h"
#include "mtkcam-interfaces/thirdparty/core/sensorcontroldecision/sat_zoom_data.h"
#include "mtkcam-interfaces/thirdparty/mtk/mtk_streaming_feature_type.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"
#include "mtkcam-interfaces/feature/utils/MTKFeatureMapper.h"
#include "mtkcam-interfaces/feature/utils/camera_mtk_feature_mapping.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h"
#include "mtkcam-core/thirdparty/mtk/MtkFovAlignStreamingData.h"
#include "mtkcam-core/thirdparty/core/PreviewQualityChecker.h"
#include "mtkcam-core/feature/vsdof/providers/nvram_provider/stereo_nvram_provider.h"
#include "libcamera_feature/libsat_lib/libcamalgo.sat/include/MTKSat.h"
#include "s_tpi_ut/s_tpi_ut.h"
#include "mtkcam-interfaces/feature/zoomoverride/IZoomOverrideMgr.h"
#include "mtkcam-interfaces/feature/zoomoverride/ZoomOverrideMeta.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"
#include "mtkcam-core/pipeline/hwnode/MyUtils.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_TPI_PLUGIN);
/******************************************************************************
 *
 ******************************************************************************/
namespace Properties = NSCam::Utils::Properties;
namespace NSDepthMap = NSCam::NSCamFeature::NSFeaturePipe::NSDepthMap;

using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::MERROR;
using NSCam::MPoint;
using NSCam::MPointF;
using NSCam::MRect;
using NSCam::MRectF;
using NSCam::MSize;
using NSCam::MSizeF;
using NSCam::Feature::IZoomOverrideMgr;
using NSCam::Feature::ZoomOverrideRequest;
using NSCam::Feature::ZoomOverrideP2Need;
using NSCam::Feature::ZoomOverrideMeta;
using NSCam::Feature::ZoomOverrideMode;
using NSCam::v3::simpleTransform;
using NSCam::SensorMap;
using NSCam::NSPipelinePlugin::BufferHandle;
using NSCam::NSPipelinePlugin::eJoinEntry_S_PRE_YUV;
using NSCam::NSPipelinePlugin::PRE_TPI;
using NSCam::NSPipelinePlugin::eJoinImageID_DEFAULT;
using NSCam::NSPipelinePlugin::eJoinImageID_MAIN1;
using NSCam::NSPipelinePlugin::eJoinImageID_EXT1;
using NSCam::NSPipelinePlugin::eJoinImageID_MAIN2;
using NSCam::NSPipelinePlugin::eJoinImageID_EXT2;
using NSCam::NSPipelinePlugin::MTK_STREAM_F0;
using NSCam::NSPipelinePlugin::MTK_STREAM_F1;
using NSCam::NSPipelinePlugin::MTK_STREAM_EXTF0;
using NSCam::NSPipelinePlugin::MTK_STREAM_EXTF1;
using NSCam::NSPipelinePlugin::eSelStage_CFG;
using NSCam::NSPipelinePlugin::eSelStage_P1;
using NSCam::NSPipelinePlugin::eSelStage_P2;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::Join;
using NSCam::NSPipelinePlugin::JoinImageInfo;
using NSCam::NSPipelinePlugin::JoinPlugin;
using NSCam::NSPipelinePlugin::JoinSensorInfoMap;
using NSCam::NSPipelinePlugin::MetadataHandle;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::MetadataPtr;
using NSCam::IFDContainer;
//
using NSCam::EImageFormat;
using NSCam::eImgFmt_NV12;
using NSCam::eImgFmt_NV21;
using NSCam::eImgFmt_YUY2;
using NSCam::eImgFmt_YV12;
using NSCam::eImgFmt_UNKNOWN;
using mtk::hal3a::mtk_hal3a_ae_info;
using DepthParamPtr = std::shared_ptr<NSDepthMap::FeaturePipeParam>;
// source id, target id
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGI_IF(c, ...) do { if (c) { MY_LOGI(__VA_ARGS__); } } while (0)
#define MY_LOGD_IF(c, ...) do { if (c) { MY_LOGD(__VA_ARGS__); } } while (0)
#define MY_LOGW_IF(c, ...) do { if (c) { MY_LOGW(__VA_ARGS__); } } while (0)
#define MY_LOGE_IF(c, ...) do { if (c) { MY_LOGE(__VA_ARGS__); } } while (0)
//
#define OIS_INTERVAL 60
#define GYRO_INTERVAL 60
#define VR_WIDTH_8K 7680
#define VR_HEIGHT_8K 4320
#define UHD_VR_WIDTH 3840
#define UHD_VR_HEIGHT 2160
#define TO_STRING(name) #name

/******************************************************************************
 *
 ******************************************************************************/
template <class T>
inline bool
tryGetMetadata(IMetadata* pMetadata, MUINT32 tag, T& rVal) {
  if (pMetadata == nullptr) {
    return false;
  }
  IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, NSCam::Type2Type<T>());
    return true;
  }
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
template <class T1, class T2>
inline void convertMRectToSatRect(const T1 &mRect, T2 &satRect) {
  satRect = T2{mRect.p.x, mRect.p.y, mRect.s.w, mRect.s.h};
}

/******************************************************************************
 *
 ******************************************************************************/
template <class T1, class T2>
inline void convertMSizeToSatImgSize(const T1 &mSize, T2 &satImgSize) {
  satImgSize = T2{mSize.w, mSize.h};
}

/******************************************************************************
 *
 ******************************************************************************/
template <class T1, class T2>
inline void convertSatRectToMRect(const T1 &satRect, T2 &mRect) {
  mRect = T2(MPoint(satRect.x, satRect.y),
            MSize(satRect.w, satRect.h));
}

/******************************************************************************
 *
 ******************************************************************************/
template <class T>
static std::string
vectorToStr(T const& v_, std::string delim = " ") {
  std::ostringstream oss;
  for (auto const& id : v_) {
    oss << id;
    if (id != v_.back()) {
      oss << delim;
    }
  }
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
template <typename T>
inline std::string arrayToStr(T *arr, int arrSize, std::string delim = " ") {
  std::ostringstream oss;
  for (int i = 0; i < arrSize; i++) {
    oss << arr[i] << delim;
  }
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
template <class T>
inline std::string sensorMapToStr(const T map, std::string delim = ": ") {
  std::ostringstream oss;
  for (auto const& [key, val] : map) {
    oss << key << "(" << val << ") ";
  }
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
class DepthPipeMgr {
  /////
  using N3D_SENSOR_PAIR = std::pair<int32_t, int32_t>;
  using DepthParamPtr = std::shared_ptr<NSDepthMap::FeaturePipeParam>;
  using IDepthMapPipe =
          NSCam::NSCamFeature::NSFeaturePipe::NSDepthMap::IDepthMapPipe;
  using BufferID_T =
          NSCam::NSCamFeature::NSFeaturePipe::NSDepthMap::DepthPublicBufferID;
  using FeaturePipeParam =
          NSCam::NSCamFeature::NSFeaturePipe::NSDepthMap::FeaturePipeParam;
  //
  enum eDepthPipeCbMsg {
    eTARGET_DEPTH_READY = 0,
    eTARGET_BUFFER_RELEASE_DEPTH,
    eTARGET_BUFFER_RELEASE_FE,
    eTARGET_TOTAL,
  };

  class DepthEnqueData {
   public:
    RequestPtr m_request;
    // sensor pair for N3D, <main,sub> = <source,target>
    std::vector<int32_t> m_group_sid;
    std::bitset<eTARGET_TOTAL> m_target_bitset;
  };

  using EnqueDataPtr = std::shared_ptr<DepthEnqueData>;
  class DepthPackage {
   public:
    EnqueDataPtr mpEnqueData;
    DepthParamPtr mpDepthParam;
  };

 public:
  struct CreationInfo {
    std::vector<uint32_t> sensorIds;
    NSCam::CameraInfoMapT cameraInfoMap;
    bool is4KRecord = false;
    bool isEnableMultiGyro = false;
    int32_t logLevel = 0;
  };
  explicit DepthPipeMgr(CreationInfo const& info);
  DepthPipeMgr() = delete;
  ~DepthPipeMgr();

 public:
  bool createFeaturePipe(NSDepthMap::IDepthMapPipe::UsageHint const& _hint);

  ///// request time
  // trigger N3D learning per-request
  bool processEnqueAsync(
          RequestPtr pRequest,
          std::vector<int32_t> const& groupSid);

  // N3D might callback before plugin process finish,
  // check callback to decide whether queueN3D is needed.
  auto checkIfCallbackDone(int32_t requestNo) -> bool;

 private:
  // callback from DepthMapPipe after enqueue and execute finished.
  static void onPipeCallback(
          const NSDepthMap::FeaturePipeParam::eResultMsg msg,
          const NSDepthMap::FeaturePipeParam& param);

 private:
  bool validateInputBuffers(DepthEnqueData const& enqueData);

  bool prepareInputBuffers(DepthParamPtr const& param,
                            DepthEnqueData& enqueData);

  void updateTuningFeature(IMetadata* const _pMeta,
                            const bool isPhysical,
                            const EMappingScenario scenario,
                            const ESensorCombination sensor,
                            const char* tag);

  bool onProcessEnqueAsync(DepthParamPtr pDepthParam);

  // buffer handle
  auto acquire(BufferHandle::Ptr const& handle) -> IImageBuffer* {
    return handle != nullptr ? handle->acquire() : nullptr;
  }
  auto acquire(MetadataHandle::Ptr const& handle) -> IMetadata* {
    return handle != nullptr ? handle->acquire() : nullptr;
  }

 private:
  int32_t mLoglevel = 0;
  NSCam::CameraInfoMapT mCameraInfoMap;
  std::vector<uint32_t> mSensorIds;
  bool mIs4KRecord = false;
  bool mIsEnableMultiGyro = false;

  ///// members
  NSDepthMap::IDepthMapPipe::UsageHint mHint;
  NSDepthMap::IDepthMapPipe* mFeaturePipe = nullptr;
  //
  std::mutex m_pack_lock;
  std::unordered_map<uint32_t, DepthPackage> mDepthPackMap;
};

/******************************************************************************
 *
 ******************************************************************************/
DepthPipeMgr::DepthPipeMgr(CreationInfo const& info)
  : mLoglevel(info.logLevel),
    mCameraInfoMap(info.cameraInfoMap),
    mSensorIds(info.sensorIds),
    mIs4KRecord(info.is4KRecord),
    mIsEnableMultiGyro(info.isEnableMultiGyro) {
}

/******************************************************************************
 *
 ******************************************************************************/
DepthPipeMgr::~DepthPipeMgr() {
  MY_LOGD("+");
  if (mDepthPackMap.size()) {
    MY_LOGE("DepthNodePack should be release before uninit, size:%zu",
            mDepthPackMap.size());
    mDepthPackMap.clear();
  }

  // uninit feature pipe
  if (mFeaturePipe != nullptr) {
    mFeaturePipe->uninit();
    mFeaturePipe->destroyInstance();
    mFeaturePipe = nullptr;
    MY_LOGD("uninitFeaturePipe done");
  }
  MY_LOGD("-");
}

/******************************************************************************
 *
 ******************************************************************************/
bool DepthPipeMgr::createFeaturePipe(
        NSDepthMap::IDepthMapPipe::UsageHint const& _hint) {
  mHint = _hint;
  mFeaturePipe = NSDepthMap::IDepthMapPipe::createInstance(mHint);
  if (mFeaturePipe) {
    MY_LOGD("DepthMapPipe init");
    return mFeaturePipe->init();
  } else {
    MY_LOGE("DepthMapPipe creation error");
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool DepthPipeMgr::validateInputBuffers(DepthEnqueData const& enqueData) {
  auto pRequest = enqueData.m_request;
  auto checkNotNull = [](auto ptr, std::string errMsg) -> bool {
    bool valid = (ptr != nullptr) ? true : false;
    MY_LOGE_IF(!valid, "%s", errMsg.c_str());
    return valid;
  };

  ///// check meta
  bool isValidMeta = true;
  // input
  isValidMeta &= checkNotNull(acquire(pRequest->mIMetadataApp),
                              "mIMetadataApp is null");
  isValidMeta &= checkNotNull(acquire(pRequest->mIMetadataHal1),
                              "mIMetadataHal1 is null");
  isValidMeta &= checkNotNull(acquire(pRequest->mIMetadataHal2),
                              "mIMetadataHal2 is null");
  isValidMeta &= checkNotNull(acquire(pRequest->mIMetadataDynamic1),
                              "mIMetadataDynamic1 is null");
  isValidMeta &= checkNotNull(acquire(pRequest->mIMetadataDynamic2),
                              "mIMetadataDynamic2 is null");
  // output
  isValidMeta &= checkNotNull(acquire(pRequest->mOMetadataApp),
                              "mOMetadataApp is null");
  isValidMeta &= checkNotNull(acquire(pRequest->mOMetadataHal),
                              "mOMetadataHal is null");

  ///// check FE buffer (4K=F1, FHD=F0)
  bool isValidFE = true;
  isValidFE &= checkNotNull(pRequest->mIBufferFE1, "mIBufferFE1 is null");
  isValidFE &= checkNotNull(pRequest->mIBufferFE2, "mIBufferFE2 is null");

  bool result = isValidFE && isValidMeta;
  MY_LOGE_IF(!result,
    "reqId=%u result=%d (isValidFE=%d isValidMeta=%d is4KRecord=%d)",
    pRequest->mMWRequestNo, result, isValidFE, isValidMeta, mIs4KRecord);
  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
bool DepthPipeMgr::prepareInputBuffers(DepthParamPtr const& param,
                                       DepthEnqueData& enqueData) {
  auto pRequest = enqueData.m_request;
  if (!pRequest) {
    MY_LOGE("null request");
    return false;
  }
  auto checkNotNull = [](auto ptr, std::string errMsg) -> bool {
    bool valid = (ptr != nullptr) ? true : false;
    MY_LOGE_IF(!valid, "%s", errMsg.c_str());
    return valid;
  };

  ///// set input metadata
  // learning mode doesn't has output meta
  auto& sensorPair = enqueData.m_group_sid;
  int32_t mainCam = sensorPair[0];  // small fov
  int32_t auxiCam = sensorPair[1];  // large fov

  struct N3D_PREPARE_INFO_T {
    IMetadata* dynMeta;
    IMetadata* halMeta;
    IImageBuffer* bufferFE;
    MRect sensorClip;
  };

  SensorMap<N3D_PREPARE_INFO_T> sensorPrepareInfoMap;

  auto addBufferToMap = [&](BufferHandle::Ptr pBuf, JoinImageInfo const& info) {
    if (pBuf) {
      auto sensorId = info.mISensorID;
      sensorPrepareInfoMap[sensorId].bufferFE = pBuf->acquire();
      sensorPrepareInfoMap[sensorId].sensorClip = info.mISensorClip.toMRect();
      auto const& sensorClip = sensorPrepareInfoMap[sensorId].sensorClip;
      MY_LOGD_IF(mLoglevel, "cam%d: add FE buffer, sensorClip=(%d,%d-%dx%d)",
                  sensorId, sensorClip.p.x, sensorClip.p.y,
                  sensorClip.s.w, sensorClip.s.h);
    }
  };
  addBufferToMap(pRequest->mIBufferFE1, pRequest->mIBufferFE1_Info);
  addBufferToMap(pRequest->mIBufferFE2, pRequest->mIBufferFE2_Info);
  addBufferToMap(pRequest->mIBufferFE3, pRequest->mIBufferFE3_Info);

  auto addMetaToMap = [&](MetadataHandle::Ptr pMetaHandle, bool isHal) {
    if (pMetaHandle) {
      auto sensorId = pMetaHandle->acquireSID();
      IMetadata* pMeta = acquire(pMetaHandle);
      if (isHal) {
        sensorPrepareInfoMap[sensorId].halMeta = pMeta;
        MY_LOGD_IF(mLoglevel, "cam%d: add halMeta", sensorId);
      } else {
        sensorPrepareInfoMap[sensorId].dynMeta = pMeta;
        MY_LOGD_IF(mLoglevel, "cam%d: add dynMeta", sensorId);
      }
    }
  };
  addMetaToMap(pRequest->mIMetadataHal1, true);
  addMetaToMap(pRequest->mIMetadataHal2, true);
  addMetaToMap(pRequest->mIMetadataHal3, true);
  addMetaToMap(pRequest->mIMetadataDynamic1, false);
  addMetaToMap(pRequest->mIMetadataDynamic2, false);
  addMetaToMap(pRequest->mIMetadataDynamic3, false);

  MY_LOGD("req=%d master=%d main=%d auxi=%d",
          pRequest->mMWRequestNo, pRequest->mMasterID, mainCam, auxiCam);


  // Metadata
  param->pushMetadata(BufferID_T::PBID_IN_APP_META,
                      pRequest->mIMetadataApp->acquire());

  param->pushMetadata(BufferID_T::PBID_IN_P1_RETURN_META,
                      sensorPrepareInfoMap[mainCam].dynMeta);

  param->pushMetadata(BufferID_T::PBID_IN_HAL_META_MAIN1,
                      sensorPrepareInfoMap[mainCam].halMeta);

  param->pushMetadata(BufferID_T::PBID_IN_HAL_META_MAIN2,
                      sensorPrepareInfoMap[auxiCam].halMeta);

  param->pushMetadata(BufferID_T::PBID_OUT_APP_META,
                      acquire(pRequest->mOMetadataApp));

  param->pushMetadata(BufferID_T::PBID_OUT_HAL_META,
                      acquire(pRequest->mOMetadataHal));

  ///// Image
  bool isValidFE = true;
  for (auto const& [sid, info] : sensorPrepareInfoMap) {
    if (sid == mainCam || sid == auxiCam) {
      isValidFE &= (info.bufferFE != nullptr);
      MY_LOGE_IF(!isValidFE || mLoglevel,
                "cam%d bufferFE=%d => isValidFE=%d",
                sid, info.bufferFE != nullptr, isValidFE);
    }
  }

  if (isValidFE) {
    param->pushImageBuffer(NSDepthMap::PBID_IN_FE1,
                          {sensorPrepareInfoMap[mainCam].bufferFE,
                            sensorPrepareInfoMap[mainCam].sensorClip});
    param->pushImageBuffer(NSDepthMap::PBID_IN_FE2,
                          {sensorPrepareInfoMap[auxiCam].bufferFE,
                            sensorPrepareInfoMap[auxiCam].sensorClip});
    return true;
  } else {
    MY_LOGE("unexpected setting: mIs4KRecord=%d isValidFE=%d",
            mIs4KRecord, isValidFE);
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void DepthPipeMgr::updateTuningFeature(
        IMetadata* const _pMeta, const bool isPhysical,
        const EMappingScenario scenario, const ESensorCombination sensor,
        const char* tag) {
  auto pMapper = MTKFeatureMapper::getInstance();
  pMapper->updateMtkTuningFeatureIndex(
    _pMeta, isPhysical, scenario, sensor, tag);
  MY_LOGD("add tuning");
}

/******************************************************************************
 *
 ******************************************************************************/
bool DepthPipeMgr::onProcessEnqueAsync(DepthParamPtr pDepthParam) {
  MY_LOGD_IF(mLoglevel, "[%d] FeaturePipe enque +", pDepthParam->m_req_no);
  mFeaturePipe->enque(pDepthParam);
  MY_LOGD_IF(mLoglevel, "[%d] FeaturePipe enque -", pDepthParam->m_req_no);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool DepthPipeMgr::processEnqueAsync(
          RequestPtr pRequest,
          std::vector<int32_t> const& groupSid) {
  const uint32_t requestNo = pRequest->mMWRequestNo;
  const uint32_t frameNo = pRequest->mMWFrameNo;
  const uint32_t masterId = pRequest->mMasterID;
  const uint32_t slaveId = (groupSid[0] == masterId)
                            ? groupSid[1] : groupSid[0];

  const uint32_t mainSensor = groupSid[0];
  const uint32_t subSensor = groupSid[1];

  IMetadata* appMeta_ = acquire(pRequest->mIMetadataApp);
  float zoomRatio = 0.0;
  if (!tryGetMetadata(appMeta_, MTK_CONTROL_HAL_ZOOM_RATIO, zoomRatio)) {
    MY_LOGE("MTKSAT: fail to get zoom ratio from AppMeta");
    return false;
  }
  int32_t rotAngle = StereoSettingProvider::getModuleRotation(1.0f/zoomRatio);

  DepthEnqueData enqueData;
  enqueData.m_request = pRequest;
  enqueData.m_target_bitset.reset();
  enqueData.m_group_sid = groupSid;

  bool isFullPack = validateInputBuffers(enqueData);
  MY_LOGE_IF(!isFullPack, "validateInputBuffers error fullPack=%d", isFullPack);

  MY_LOGD("[printFeaturePipeParam] req=%d main=%d sub=%d full=%d rotAngle=%d",
          requestNo, mainSensor, subSensor, isFullPack, rotAngle);

  DepthParamPtr pDepthParam = std::make_shared<NSDepthMap::FeaturePipeParam>(
          requestNo, frameNo, mainSensor, subSensor, isFullPack,
          rotAngle, onPipeCallback, this);

  bool ret = isFullPack && prepareInputBuffers(pDepthParam, enqueData);
  if (!ret) {
    MY_LOGE("[%d] error input buffers, skip enque", requestNo);
    return false;

  } else {
    // record one request enque to depth spipe
    {
      std::lock_guard<std::mutex> _l(m_pack_lock);
      DepthPackage pack = {
        .mpEnqueData = std::make_shared<DepthEnqueData>(enqueData),
        .mpDepthParam = pDepthParam,
      };
      mDepthPackMap.emplace(std::make_pair(requestNo, pack));
      MY_LOGD_IF(mLoglevel >= 2,
        "reqNo=%u frameNo=%u master=%u slave=%u depthPackMapSize=%zu",
        requestNo, frameNo, masterId, slaveId, mDepthPackMap.size());
    }
    // enque to DepthMapPipe is non-blocking call.
    onProcessEnqueAsync(pDepthParam);
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto DepthPipeMgr::checkIfCallbackDone(int32_t requestNo) -> bool {
  std::scoped_lock _l(m_pack_lock);
  if (mDepthPackMap.count(requestNo)) {
    return false;
  } else {
    MY_LOGD_IF(mLoglevel,
      "[req=%d] mDepthPackMap not found, "
      "N3D might not triggered or request might already callback.", requestNo);
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void DepthPipeMgr::onPipeCallback(
        const NSDepthMap::FeaturePipeParam::eResultMsg msg,
        const NSDepthMap::FeaturePipeParam& param) {
  DepthPipeMgr* pDepthMgr = reinterpret_cast<DepthPipeMgr*>(param.m_parent);
  std::string log = std::to_string(param.m_req_no);

  // handle depth pack
  {
    std::scoped_lock _l(pDepthMgr->m_pack_lock);
    auto it = pDepthMgr->mDepthPackMap.find(param.m_req_no);
    if (it == pDepthMgr->mDepthPackMap.end()) {
      MY_LOGW("reqNo=%u is missing, might released.", param.m_req_no);
      return;
    }

    DepthPackage depthNodePack = it->second;
    std::shared_ptr<DepthEnqueData> pEnqueData = depthNodePack.mpEnqueData;

    if (msg == NSDepthMap::FeaturePipeParam::RESULT_BUF_RELEASED_FE) {
      MY_LOGD("[r%d] msg=%s callback TPINode to release FE ..",
              param.m_req_no, FeaturePipeParam::toResultMsgStr(msg).c_str());
      pEnqueData->m_target_bitset.set(eTARGET_BUFFER_RELEASE_FE);
      if (pEnqueData->m_request->mIBufferFE1) {
        pEnqueData->m_request->mIBufferFE1->release();
      } else if (pEnqueData->m_request->mIBufferFE2) {
        pEnqueData->m_request->mIBufferFE2->release();
      } else if (pEnqueData->m_request->mIBufferFE3) {
        pEnqueData->m_request->mIBufferFE3->release();
      } else {
        MY_LOGW("mIBufferFE1, mIBufferFE2, mIBufferFE3 are all null, "
          "bypass release FE");
      }
    } else if (msg == NSDepthMap::FeaturePipeParam::RESULT_BUF_RELEASED_DEPTH) {
      pEnqueData->m_target_bitset.set(eTARGET_BUFFER_RELEASE_DEPTH);
      MY_LOGD("[r%d] msg=%s skip depth callback",
              param.m_req_no, FeaturePipeParam::toResultMsgStr(msg).c_str());

    } else if (msg == NSDepthMap::FeaturePipeParam::RESULT_DEPTH_READY ||
        msg == NSDepthMap::FeaturePipeParam::RESULT_DEPTH_NOT_READY ||
        msg == NSDepthMap::FeaturePipeParam::RESULT_SKIP_DEPTH) {
      pEnqueData->m_target_bitset.set(eTARGET_DEPTH_READY);
      MY_LOGD("[r%d] msg=%s skip depth callback",
              param.m_req_no, FeaturePipeParam::toResultMsgStr(msg).c_str());
    }

    if (pEnqueData->m_target_bitset.all()) {
      pDepthMgr->mDepthPackMap.erase(param.m_req_no);
      MY_LOGD("[r%d] receive all callback, clear depthPackMap", param.m_req_no);
    }

    // MY_LOGD("R:%u F:%u, state:%s, bitset:%lx, DepthPackMap size:%zu",
    //         param.m_req_no, param.m_frame_no,
    //         NSDepthMap::FeaturePipeParam::toResultMsgStr(msg).c_str(),
    //         pEnqueData->m_target_bitset.to_ulong(),
    //         pDepthMgr->mDepthPackMap.size());
  }  // end lock
}

/******************************************************************************
 *
 ******************************************************************************/
class MTK_SAT_Plugin : public TPI_UT_BASE {
  using N3D_SENSOR_PAIR = std::pair<int32_t, int32_t>;
  using IDepthMapPipe =
          NSCam::NSCamFeature::NSFeaturePipe::NSDepthMap::IDepthMapPipe;

 public:
  typedef JoinPlugin::Property Property;
  typedef JoinPlugin::Selection Selection;
  typedef JoinPlugin::Request::Ptr RequestPtr;
  typedef JoinPlugin::RequestCallback::Ptr RequestCallbackPtr;

  struct Sensor3AInfo {
    MBOOL AeValid = 0;
    MINT32 AeLV = 0;
    MINT32 AeLuxValue = 0;
    MUINT8 AfStatus = 0;
    MFLOAT AfDistance = 0;
    MRectF AfROI = MRectF(MPointF(0, 0), MSizeF(0, 0));
    MFLOAT AfLaserDist = MTK_DEFAULT_LASER_DISTANCE;
  };

  struct AppResultMeta {
    uint32_t masterId = 0;
    uint32_t fallbackResult = 0;
  };

  struct overrideMeta {
    bool isZoomSettingsOverride = false;
  };

 public:
  MTK_SAT_Plugin();
  ~MTK_SAT_Plugin();
  const Property& property();
  void init();
  bool negotiate(Selection& sel);
  bool process(RequestPtr pRequest, RequestCallbackPtr pCallback);
  void abort(std::vector<RequestPtr>& pRequests);
  void uninit();

 private:
  bool configSelection(Selection& sel);
  bool getP1Setting(Selection &sel);
  bool getP2Setting(Selection &sel);
  bool parseRequestHalMetaMap(RequestPtr pRequest);
  bool parseAppResultMap(RequestPtr pRequest);

  bool dumpSensorInfo();
  void setAdditionalAppMeta(AppResultMeta const& resultData,
                            IMetadata* pAppMetaOut);
  void doZoomOverride(RequestPtr pRequest);
  MRectF applyViewRatio(const MRectF& src,
                        const MSize& size) const;
  void setZoomOverrideMeta(overrideMeta const& data,
                            RequestPtr pRequest,
                            ZoomOverrideP2Need &zoInfo);
  void drawMasterId(MUINT32 const& masterId, IImageBuffer* out);

  // MTKSAT
  void getValidSensor(Selection sel);
  void satConfig(Selection &sel);
  void createSensorFovMap();
  bool sortSensorListByFov(
          std::vector<int32_t>& sensorList,
          bool isDescending);
  void setSensorBasicInfo(P_SAT_PARAMS_IN_DB &pSatParamsInDB);
  void dumpSatSensorInfo(SAT_INPUT_SENSOR_INFO sensorInfo);
  IMetadata* getP1AppResultMeta(int32_t sensorId);
  IMetadata* getRequestHalMetaMap(int32_t sensorId);
  void getAfInfo(int32_t sensorId, IMetadata *pAppMeta,
      Sensor3AInfo &sensor3AInfo);
  void getAeInfo(int32_t sensorId, Sensor3AInfo &sensor3AInfo);
  void get3AInfo(RequestPtr &pRequest, IMetadata *pAppMeta);
  void getISOValue(int32_t sensorId, int32_t &ISO);
  void getSeamlessMode(int32_t sensorId,
      SAT_MULTI_CFA_SENSOR_MODE_ENUM &seamlessMode);
  void prepareCropAndResizeInfo(MUINT32 sensorId, JoinImageInfo bufferInfo,
      MSize imgBufSize, SAT_SENSOR_ISP_TFORM &sensorIspTForm);
  bool updateDataToContainer(RequestPtr &pRequest, int32_t satMaster,
      P_SAT_DIGITAL_ZOOM_OUTPUT &pSatOutput1);
  void satProcess(RequestPtr pRequest, IMetadata *pAppMeta);
  void dumpSatInput(std::string bufName, SAT_DIGITAL_ZOOM_INPUT *pSatInput);
  void dumpSatOutput(std::string bufName, SAT_DIGITAL_ZOOM_OUTPUT *pSatOutput);
  void prepareWarpMap(SAT_RESULT_INFO_STRUCT_PRE_TPI satResultInfo,
      RequestPtr &pRequest);
  void prepareEisParams(RequestPtr &pRequest);

  /****************************************************************************
   * N3D+SAT
   ****************************************************************************/
  // called if N3D+SAT is enabled
  void configureN3DForSat(Selection &sel);
  void processN3DForSat(RequestPtr pRequest);

  ///// configure time
  bool createDepthPipe(Selection const& sel);

  ///// request time
  bool queryN3DLearningData(int32_t requestNo,
                            std::vector<int32_t> const& groupSid,
                            StereoHAL::LearnInfoQueryParam& learnInfo);

  bool triggerN3DLearningAsync(RequestPtr pRequest,
                               std::vector<int32_t> const& groupSid);

  // convert N3D result to MtkSat algo structure
  void convertN3DLearningData(StereoHAL::LearnInfoQueryParam const& learnInfo,
                              SAT_FROM_N3D__ASYNCHRONOUS_PARAMS& learnParam);

  bool tryReleaseFEBuffers(RequestPtr pRequest);

 private:
  // valid sensor pairs such as (UT,T) (T,W) (W,UW), etc.
  bool checkValidSensorPairForN3D(std::vector<int32_t> const& sensorIds);

  // valid sensor mode must not be crop mode, seamless should skip N3D learning.
  bool checkValidSensorMode(std::vector<int32_t> const& sensorIds);
  //
  std::shared_ptr<DepthPipeMgr> mpDepthMgr = nullptr;
  // N3D_SENSOR_PAIR = std::pair(source, target)
  std::vector<N3D_SENSOR_PAIR> mValidN3dSensorPairs;

  /****************************************************************************
   *
   ****************************************************************************/
 private:
  static IImageBuffer* acquire(const BufferHandle::Ptr &handle);
  static void release(const BufferHandle::Ptr &handle);
  static IMetadata* acquire(const MetadataHandle::Ptr &handle);
  static void release(const MetadataHandle::Ptr &handle);

 private:
  bool mIsInline = false;
  bool mIs4KRecord = false;
  bool mIsEIS = false;
  bool mIsEnableN3D = false;
  bool mIsEnableMultiGyro = false;
  //
  std::vector<MUINT32> mAllSensorIDs;
  JoinSensorInfoMap mSensorInfoMap;
  MSize mCfgMaxOutSize;
  SensorMap<std::pair<float, float>> mStaticSensorFovMap;
  Property mProp;
  std::shared_ptr<IFDContainer> mfdReader;
  // generic container: used to store 3rd party data for other module.
  template<class DataT>
  using ContainerT = NSCam::IGenericContainer<std::shared_ptr<DataT>>;
  std::shared_ptr<ContainerT<NSCam::v3::MtkFovAlignStreamingData>::Writer>
                    mpMtkPreTPIWriter = nullptr;
  std::shared_ptr<ContainerT<NSCam::v3::Sat_Zoom_Data>::Reader>
                    mpMtkSensorControlReader = nullptr;

  // request time
  SensorMap<IMetadata*> mAppResultMap;
  SensorMap<IMetadata*> mHalMetaMap;

  // debug
  int32_t mLoglevel = 0;
  int32_t mShowCam = 0;

  // Zoom Override
  std::shared_ptr<IZoomOverrideMgr> mpZoomOverrideMgr;
  MSize mInSize;
  ZoomOverrideP2Need mpZOInfo;
  bool mIsDoZoomOverride = false;
  bool mIsOverrideTargetISrcZoomROI = false;
  // ZoomOverrideCropLatest mZOInfo;

  // MTK SAT
  MTKSat *mpMTKSat = nullptr;
  std::unique_ptr<int[]> mpSensorList;
  std::unique_ptr<SAT_INPUT_SENSOR_INFO[]> mpSensorInfo;
  std::unique_ptr<SAT_INPUT_MARGIN[]> mpSensorMargin;
  void *mpWorkBuf = nullptr;
  float mWarpRemainRatio = 1.0f;
  SensorMap<Sensor3AInfo> mSensor3AMap;
  std::shared_ptr<SAT_TO_EIS__INIT_PARAMS> mpSatToEisInitParams = nullptr;
  bool mIsEisInitPassed = false;
  MSize mDisplaySize;
  MSize mScaledDisplaySize;
  std::vector<MUINT32> mValidSensorIDs;
  JoinSensorInfoMap mValidSensorInfoMap;
  NSCam::IHalSensorList *m_pHalSensorList = nullptr;
  float mfP1CropAspectRatio = 1.0f;
};

REGISTER_PLUGIN_PROVIDER(Join, MTK_SAT_Plugin);

/******************************************************************************
 *
 ******************************************************************************/
MTK_SAT_Plugin::MTK_SAT_Plugin(): TPI_UT_BASE("MTK_PRETPI_SAT") {
  CAM_ULOGM_APILIFE();
  mLoglevel = Properties::property_get_int32(
                "vendor.debug.tpi.s.sat.loglevel", 0);
  mShowCam = Properties::property_get_int32(
                "vendor.debug.tpi.s.sat.mShowCam", 0);
  mIsEnableN3D = NSCam::Utils::Properties::property_get_int32(
                "vendor.debug.camera.mtksat.n3d.enable", 1);
  mIsEnableMultiGyro = NSCam::Utils::Properties::property_get_int32(
                "vendor.debug.camera.mtksat.multiGyro.enable", 1);

  mProp.mName = "MTK_PRETPI_SAT";
  mProp.mFeatures = NSCam::NSPipelinePlugin::MTK_FEATURE_MTKSAT;

  int32_t stereoMode = StereoSettingProvider::getStereoFeatureMode();
  bool expectCtrl =
          !Properties::property_get_bool("vendor.debug.tpi.s.sat", false);
  bool runCtrl = expectCtrl &&
                (stereoMode & NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM);
  mProp.mInitRun = runCtrl;
  mProp.mWaitInitDone = true;
  mProp.mTPIMode = PRE_TPI;
  mProp.mIsNeedScale = MTRUE;
  mProp.mIsAccessImg = MFALSE;
  mProp.mIsNeedWarp = MTRUE;
  mProp.mWarpWidth = 2;
  mProp.mWarpHeight = 2;

  mpZoomOverrideMgr = IZoomOverrideMgr::getInstance();
  mIsOverrideTargetISrcZoomROI = true;

  // for xts, preview size might not set, skip N3D learning
  MSize previewSize = StereoSettingProvider::getPreviewSize();
  if (previewSize == MSize(0, 0)) {
    MY_LOGW("previewSize=%dx%d => disable N3D",
            previewSize.w, previewSize.h);
    mIsEnableN3D = false;
  }

  MY_LOGI("%s: expectCtrl(%d), feature(%" PRIu64 ") initRun(%d) "
          "TPIMode(%d) isEnableN3D(%d) isEnableMultiGyro(%d) "
          "streamSet(%" PRIu64") imgFmt(%d) loglevel(%d)",
          mProp.mName, expectCtrl, mProp.mFeatures, mProp.mInitRun,
          mProp.mTPIMode, mIsEnableN3D, mIsEnableMultiGyro, mProp.mStreamSet,
          mProp.mImgFormat, mLoglevel);
}

/******************************************************************************
 *
 ******************************************************************************/
MTK_SAT_Plugin::~MTK_SAT_Plugin() {
  MY_LOGD("destructor");
  if (mpMTKSat) {
    mpMTKSat->destroyInstance(mpMTKSat);
    mpMTKSat = nullptr;
    MY_LOGD("MTKSAT: destroy instance");
    if (mpWorkBuf) {
      free(mpWorkBuf);
      mpWorkBuf = nullptr;
    }
  }
  mpDepthMgr.reset();
}

/******************************************************************************
 *
 ******************************************************************************/
const MTK_SAT_Plugin::Property& MTK_SAT_Plugin::property() {
  return mProp;
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::negotiate(Selection& sel) {
  CAM_ULOGM_APILIFE();
  if (property().mInitRun) {
    // create MTKSAT instance
    if (!mpMTKSat) {
      mpMTKSat = MTKSat::createInstance(SAT_PROCESS_PRE_TPI_ENUM);
      MY_LOGD("MTKSAT: create instance");
      if (!mpMTKSat) {
        MY_LOGE("fail to create MTKSAT instance");
      }
    }
  }
  if (sel.mSelStage == eSelStage_CFG) {
    sel.mCfgOrder = 1;
    sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
    sel.mCfgRun = property().mInitRun;
    sel.mCfgInplace = MTRUE;
    MY_LOGD("eSelStage_CFG: mInitRun(%d), mCfgRun(%d)",
            property().mInitRun, sel.mCfgRun);
    return configSelection(sel);

  } else if (sel.mSelStage == eSelStage_P1) {
    MY_LOGD_IF(mLoglevel, "eSelStage_P1");
    return getP1Setting(sel);

  } else if (sel.mSelStage == eSelStage_P2) {
    MY_LOGD_IF(mLoglevel, "eSelStage_P2");
    return getP2Setting(sel);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::init() {
  CAM_ULOGM_APILIFE();
  // fd data reader
  mfdReader = IFDContainer::createInstance(
                  LOG_TAG,
                  IFDContainer::eFDContainer_Opt_Read);
  if (!mfdReader.get()) {
    MY_LOGE("failed to create instance, can not get fdContainer");
  }
  // write data to generic container
  if (mpMtkPreTPIWriter) {
    auto data = std::make_shared<NSCam::v3::MtkFovAlignStreamingData>(
                  NSCam::v3::MtkFovAlignStreamingData {
                    .masterId = mAllSensorIDs[0],
                    .slaveId = mAllSensorIDs[1]});

    MY_LOGD_IF(mLoglevel, "push data");
    mpMtkPreTPIWriter->push_back(data);
  }
  m_pHalSensorList = NSCam::IHalSensorList::get();
  if (!m_pHalSensorList) {
    MY_LOGE("fail to get IHalSensorList");
  }
  MY_LOGI("%s init done", mProp.mName);
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::abort(std::vector<RequestPtr>& pRequests) {
  for (auto req : pRequests) {
    MY_LOGD("%s req %d", mProp.mName, req->mMWRequestNo);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::uninit() {
  CAM_ULOGM_APILIFE();
  if (m_pHalSensorList) {
    m_pHalSensorList = nullptr;
  }
  MY_LOGI("done");
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::parseRequestHalMetaMap(RequestPtr pRequest) {
  mHalMetaMap.clear();

  IMetadata* halMeta1 = acquire(pRequest->mIMetadataHal1);
  IMetadata* halMeta2 = acquire(pRequest->mIMetadataHal2);
  IMetadata* halMeta3 = acquire(pRequest->mIMetadataHal3);

  MUINT32 sensorId1 = 0, sensorId2 = 0, sensorId3 = 0;
  if (halMeta1) {
    sensorId1 = pRequest->mIMetadataHal1->acquireSID();
    mHalMetaMap.emplace(sensorId1, halMeta1);
  }
  if (halMeta2) {
    sensorId2 = pRequest->mIMetadataHal2->acquireSID();
    mHalMetaMap.emplace(sensorId2, halMeta2);
  }
  if (halMeta3) {
    sensorId3 = pRequest->mIMetadataHal3->acquireSID();
    mHalMetaMap.emplace(sensorId3, halMeta3);
  }

  MY_LOGD_IF(mLoglevel, "sensorId1(%d), sensorId2(%d), sensorId3(%d), "
    "halMeta1:%p, halMeta2:%p, halMeta3:%p", sensorId1, sensorId2,
    sensorId3, halMeta1, halMeta2, halMeta3);

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::parseAppResultMap(RequestPtr pRequest) {
  CAM_ULOGM_APILIFE();
  mAppResultMap.clear();

  IMetadata* pP1DynMeta1 = acquire(pRequest->mIMetadataDynamic1);
  IMetadata* pP1DynMeta2 = acquire(pRequest->mIMetadataDynamic2);
  IMetadata* pP1DynMeta3 = acquire(pRequest->mIMetadataDynamic3);

  MUINT32 sensorId1 = 0, sensorId2 = 0, sensorId3 = 0;
  if (pP1DynMeta1) {
    sensorId1 = pRequest->mIMetadataDynamic1->acquireSID();
    mAppResultMap.emplace(sensorId1, pP1DynMeta1);
  }
  if (pP1DynMeta2) {
    sensorId2 = pRequest->mIMetadataDynamic2->acquireSID();
    mAppResultMap.emplace(sensorId2, pP1DynMeta2);
  }
  if (pP1DynMeta3) {
    sensorId3 = pRequest->mIMetadataDynamic3->acquireSID();
    mAppResultMap.emplace(sensorId3, pP1DynMeta3);
  }

  MY_LOGD_IF(mLoglevel, "sensorId1(%d), sensorId2(%d), sensorId3(%d), "
    "pP1DynMeta1:%p, pP1DynMeta2:%p, pP1DynMeta3:%p", sensorId1, sensorId2,
    sensorId3, pP1DynMeta1, pP1DynMeta2, pP1DynMeta3);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::process(RequestPtr pRequest,
                           RequestCallbackPtr /* pCallback */) {
  CAM_ULOGM_APILIFE();

  IMetadata* pAppMeta = acquire(pRequest->mIMetadataApp);
  MRectF const& srcROI = pRequest->mIBufferMain1_Info.mISrcZoomROI;
  MBOOL cropValid = (srcROI.s.w > 0 && srcROI.s.h > 0 &&
                     srcROI.p.x >= 0.0f && srcROI.p.y >= 0.0f);
  if (!cropValid) {
    MY_LOGW("src zoom ROI is invalid !! (%f,%f, %fx%f)",
            srcROI.p.x, srcROI.p.y, srcROI.s.w, srcROI.s.h);
  }

  MY_LOGD_IF(mLoglevel >= 1 && pRequest.get() != nullptr,
    "inBufMain1:%p, inBufMain2:%p, inBufMain3:%p, inBufScale1:%p, "
    "inBufScale2:%p, inBufScale3:%p, inBufExt1:%p, inBufExt2:%p, "
    "inBufExt3:%p, outBufMain1:%p, outBufMain2:%p, inAppMeta:%p, "
    "inHal1:%p, inHal2:%p, inHal3:%p, P1Dyn1:%p, "
    "P1Dyn2:%p, P1Dyn3:%p, outMetaApp:%p, outMetaHal:%p",
    pRequest->mIBufferMain1.get(), pRequest->mIBufferMain2.get(),
    pRequest->mIBufferMain3.get(), pRequest->mIBufferScale1.get(),
    pRequest->mIBufferScale2.get(), pRequest->mIBufferScale3.get(),
    pRequest->mIBufferExt1.get(), pRequest->mIBufferExt2.get(),
    pRequest->mIBufferExt2.get(), pRequest->mOBufferMain1.get(),
    pRequest->mOBufferMain2.get(), pRequest->mIMetadataApp.get(),
    pRequest->mIMetadataHal1.get(), pRequest->mIMetadataHal2.get(),
    pRequest->mIMetadataHal3.get(), pRequest->mIMetadataDynamic1.get(),
    pRequest->mIMetadataDynamic2.get(), pRequest->mIMetadataDynamic3.get(),
    pRequest->mOMetadataApp.get(), pRequest->mOMetadataHal.get());

  // create request metadata map

  // get master sensorID decided by SensorControl
  MSize in1Size, in2Size, in3Size;
  IImageBuffer *in1 = nullptr, *in2 = nullptr, *in3 = nullptr;
  uint32_t masterId = static_cast<MUINT32>(pRequest->mMasterID);

  if (pRequest->mIBufferMain1) {
    in1 = pRequest->mIBufferMain1->acquire();
    in1Size = in1->getImgSize();
    auto sensorId = pRequest->mIBufferMain1_Info.mISensorID;
    if (sensorId == masterId) {
      mInSize = in1Size;
    }
    MY_LOGD_IF(mLoglevel, "Cam%d: IN1 size (%d,%d)",
               sensorId, in1Size.w, in1Size.h);
  }

  if (pRequest->mIBufferMain2) {
    in2 = pRequest->mIBufferMain2->acquire();
    in2Size = in2->getImgSize();
    auto sensorId = pRequest->mIBufferMain2_Info.mISensorID;
    if (sensorId == masterId) {
      mInSize = in2Size;
    }
    MY_LOGD_IF(mLoglevel, "Cam%d: IN2 size (%d,%d)",
               sensorId, in2Size.w, in2Size.h);
  }

  if (pRequest->mIBufferMain3) {
    in3 = pRequest->mIBufferMain3->acquire();
    in3Size = in3->getImgSize();
    auto sensorId = pRequest->mIBufferMain3_Info.mISensorID;
    if (sensorId == masterId) {
      mInSize = in3Size;
    }
    MY_LOGD_IF(mLoglevel, "Cam%d: IN3 size (%d,%d)",
               sensorId, in3Size.w, in3Size.h);
  }

  // retrieve metadata to corresponding sensor
  if (!parseAppResultMap(pRequest)) {
    MY_LOGE("parse App result meta fail");
  }

  if (!parseRequestHalMetaMap(pRequest)) {
    MY_LOGE("parse Hal meta fail");
  }

  // MTK SAT request
  if (mpMTKSat) {
    doZoomOverride(pRequest);
    satProcess(pRequest, pAppMeta);
    return true;
  } else {
    MY_LOGE("MTKSAT: Can not find MTKSAT in request stage!!");
    return false;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::doZoomOverride(RequestPtr pRequest) {
    // 1. if p1 no callback, do callback (no mater p2s overrides or not)
    // 2. check doOverride(do in getP2Cropsetting)
    //     1) ZOInfo.isZoomSettingOverride == true
    //            (latest settings override is ZOOM) &&
    //     2) frame number is bigger than this frame &&
    //     3) zoom ratio is ZOOM IN or ZOOM stable

    simpleTransform mSensor2Resized;

    IMetadata const* pHalMeta1 = acquire(pRequest->mIMetadataHal1);

    uint32_t masterId = static_cast<MUINT32>(pRequest->mMasterID);
    IMetadata const *pAppResult = mAppResultMap.at(masterId);

    MINT32 reqOverrideStatus = MTK_ZOOM_OVERRIDE_STATUS_NONE;
    IMetadata::getEntry<MINT32>(pHalMeta1,
                                MTK_ZOOM_OVERRIDE_STATUS, reqOverrideStatus);
    // check MTK_ZOOM_OVERRIDE_STATUS
    auto isP1Override = (reqOverrideStatus ==
                              MTK_ZOOM_OVERRIDE_STATUS_NONE)? true: false;
    auto curReqNo = pRequest->mMWRequestNo;
    mIsDoZoomOverride = false;

    MY_LOGD_IF(mLoglevel, "reqOverrideStatus %d, isP1Override %d!",
               reqOverrideStatus, isP1Override);
    MFLOAT reqZoomRatio = 1.0f;
    IMetadata::getEntry<MFLOAT>(pAppResult,
                                MTK_CONTROL_HAL_ZOOM_RATIO, reqZoomRatio);

    if (mpZoomOverrideMgr) {
      // get latest crop
      ZoomOverrideRequest ZOMgrInput{.requestNo = curReqNo,
                                     .sensorId = masterId,
                                     .zoomRatio = reqZoomRatio};

      // manual: always override
      mpZoomOverrideMgr->getP2CropSetting(ZOMgrInput, mpZOInfo, true);

      // need to check override manually if use "manual" get settings
      mIsDoZoomOverride =
          (mpZOInfo.requestNo > curReqNo) && mpZOInfo.isZoomSettingOverride;

      MY_LOGD("isDoZoomOverride %d, en:%d, req(cur:%d, latest:%d, diff: %d)"
              ", zoomRatio %.2f->%.2f!",
              mIsDoZoomOverride, mpZOInfo.isZoomSettingOverride, curReqNo,
              mpZOInfo.requestNo, mpZOInfo.requestNo - curReqNo, reqZoomRatio,
              mpZOInfo.zoomRatio);
      // do callback
      overrideMeta rstData {
        .isZoomSettingsOverride = mIsDoZoomOverride,
        // .frameNo = zoInfo.requestNo,
        // .zoomRatio = zoInfo.zoomRatio,
        // .activeCropRegion = zoInfo.mScalerCropRegion
      };
      setZoomOverrideMeta(rstData, pRequest, mpZOInfo);
    }
    if (!mIsDoZoomOverride) {
      //  update ZoomRatio
      mpZOInfo.zoomRatio = reqZoomRatio;
      mpZOInfo.requestNo = curReqNo;
    }
}
/******************************************************************************
 *
 ******************************************************************************/
MRectF MTK_SAT_Plugin::applyViewRatio(const MRectF& src,
                                    const MSize& size) const {
  MRectF view = src;
  if (src.s.w * size.h > size.w * src.s.h) {
    view.s.w = (src.s.h * size.w / size.h);
    view.p.x += (src.s.w - view.s.w) / 2;
  } else {
    view.s.h = (src.s.w * size.h / size.w);
    view.p.y += (src.s.h - view.s.h) / 2;
  }
  MY_LOGD("with aspect ratio: size (%dx%d)", size.w, size.h);
  return view;
}
/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::setZoomOverrideMeta(overrideMeta const& data,
                                       RequestPtr pRequest,
                            ZoomOverrideP2Need &zoInfo) {
  IMetadata* pAppMetaOut = acquire(pRequest->mOMetadataApp);
  IMetadata* pAppMetaIn = acquire(pRequest->mIMetadataApp);
  IMetadata* pHalMetaOut = acquire(pRequest->mOMetadataHal);

  bool isSettingsOverride = data.isZoomSettingsOverride;

  auto isSrcAOSP = (zoInfo.zoomOverrideMode ==
                    ZoomOverrideMode::BY_REQUEST)? true: false;
  MFLOAT halZoomRatio = 1.0f;
  MRect cropRegion;
  MINT32 settingsOverride = MTK_CONTROL_SETTINGS_OVERRIDE_OFF;
  MINT32 settingsOverrideFrameNo = pRequest->mMWRequestNo;

  if (isSettingsOverride) {
    // do override
    halZoomRatio = zoInfo.zoomRatio;
    cropRegion = zoInfo.mScalerCropRegion;
    if (isSrcAOSP) {
      settingsOverride = MTK_CONTROL_SETTINGS_OVERRIDE_ZOOM;
      settingsOverrideFrameNo = zoInfo.requestNo;
    }

    // insert MTK_ZOOM_OVERRIDE_INFO
    IMetadata::Memory zoomInfo;
    zoomInfo.resize(sizeof(ZoomOverrideMeta));
    ::memcpy(zoomInfo.editArray(), &(zoInfo.newMeta),
             sizeof(ZoomOverrideMeta));
    if (pHalMetaOut) {
      IMetadata::setEntry<IMetadata::Memory>(
        pHalMetaOut, MTK_ZOOM_OVERRIDE_INFO, zoomInfo);
    }
  } else if (pAppMetaIn) {
    // no need override
    // just copy control to reuslt
    // MTK_CONTROL_HAL_ZOOM_RATIO
    IMetadata::getEntry<MFLOAT>(pAppMetaIn,
                                MTK_CONTROL_HAL_ZOOM_RATIO, halZoomRatio);

    // MTK_SCALER_CROP_REGION
    IMetadata::getEntry<MRect>(pAppMetaIn,
                                MTK_SCALER_CROP_REGION, cropRegion);
  }
  if (pAppMetaOut) {
    MY_LOGD("update appmeta settingsOverrideFrameNo %d->%d"
            ", settingsOverride %d, halZoomRatio %.2f!!",
            pRequest->mMWRequestNo, settingsOverrideFrameNo,
            settingsOverride, halZoomRatio);
    // MTK_CONTROL_HAL_ZOOM_RATIO
    IMetadata::setEntry<MFLOAT>(pAppMetaOut,
                                MTK_CONTROL_HAL_ZOOM_RATIO, halZoomRatio);
    // MTK_SCALER_CROP_REGION
    IMetadata::setEntry<MRect>(pAppMetaOut,
                                MTK_SCALER_CROP_REGION, cropRegion);
    // MTK_CONTROL_SETTINGS_OVERRIDE
    IMetadata::setEntry<MINT32>(pAppMetaOut,
                                MTK_CONTROL_SETTINGS_OVERRIDE,
                                settingsOverride);
    // MTK_CONTROL_SETTINGS_OVERRIDING_FRAME_NUMBER
    IMetadata::setEntry<MINT32>(pAppMetaOut,
                                MTK_CONTROL_SETTINGS_OVERRIDING_FRAME_NUMBER,
                                settingsOverrideFrameNo);
    // MTK_ZOOM_OVERRIDE_STATUS
    IMetadata::setEntry<MINT32>(pAppMetaOut,
                                MTK_ZOOM_OVERRIDE_STATUS,
                                MTK_ZOOM_OVERRIDE_STATUS_CALLBACK_BY_P2S);
  }
  if (pAppMetaIn && pAppMetaOut) {
    // just callback if need
    // MTK_CONTROL_ZOOM_RATIO
    MFLOAT orgZoomRatio = 1.0f;
    IMetadata::getEntry<MFLOAT>(pAppMetaIn,
                                MTK_CONTROL_ZOOM_RATIO, orgZoomRatio);
    IMetadata::setEntry<MFLOAT>(pAppMetaOut,
                                MTK_CONTROL_ZOOM_RATIO, orgZoomRatio);
    // MTK_SCALER_CROP_APP_REGION
    MRect orgScalerCropAppRegion;
    IMetadata::getEntry<MRect>(pAppMetaIn, MTK_SCALER_CROP_APP_REGION,
                                orgScalerCropAppRegion);
    IMetadata::setEntry<MRect>(pAppMetaOut, MTK_SCALER_CROP_APP_REGION,
                                orgScalerCropAppRegion);
    // MTK_CONTROL_AE_REGIONS
    // MTK_CONTROL_AF_REGIONS
    // MTK_CONTROL_AWB_REGIONS
    {
      IMetadata::IEntry entry = pAppMetaIn->entryFor(MTK_CONTROL_AE_REGIONS);
      if (!entry.isEmpty()) {
        pAppMetaOut->update(MTK_CONTROL_AE_REGIONS, entry);
      }
    }
    {
      IMetadata::IEntry entry = pAppMetaIn->entryFor(MTK_CONTROL_AF_REGIONS);
      if (!entry.isEmpty()) {
        pAppMetaOut->update(MTK_CONTROL_AF_REGIONS, entry);
      }
    }
    {
      IMetadata::IEntry entry = pAppMetaIn->entryFor(MTK_CONTROL_AWB_REGIONS);
      if (!entry.isEmpty()) {
        pAppMetaOut->update(MTK_CONTROL_AWB_REGIONS, entry);
      }
    }
  }
  release(pRequest->mOMetadataHal);
  // MY_LOGD_IF(mLoglevel, "master: %d", resultData.masterId);
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::drawMasterId(MUINT32 const& masterId, IImageBuffer* out) {
  // draw final master of sat plugin
  if (mShowCam) {
    drawString(500, 400,
               "SAT Cam:" + std::to_string(static_cast<int>(masterId)), out);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::setAdditionalAppMeta(AppResultMeta const& resultData,
                                        IMetadata* pAppMetaOut) {
  // set final master for sat plugin
  IMetadata::setEntry<MINT32>(pAppMetaOut,
                              MTK_MULTI_CAM_MASTER_ID,
                              resultData.masterId);
  // set fallback result
  IMetadata::setEntry<MINT32>(pAppMetaOut,
                              MTK_STEREO_FEATURE_WARNING,
                              resultData.fallbackResult);
  MY_LOGD_IF(mLoglevel, "set App result meta: master(%d), fallback(%d)",
    resultData.masterId, resultData.fallbackResult);
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::dumpSensorInfo() {
  std::string allSensorStr = "mAllSensorIDs: ";
  for (auto const& sensorId : mAllSensorIDs) {
    allSensorStr = allSensorStr + std::to_string(sensorId);
  }
  MY_LOGI("%s", allSensorStr.c_str());

  // CameraInfoMap
  for (auto const& [sensorId, info] : mSensorInfoMap) {
    MY_LOGI("(%u) ActiveArray (%d, %d, %d x %d)"
      "PhysicalSize (%f, %f), PixelArray (%d, %d), FocalLength(%s)",
      sensorId,
      info.mActiveArray.p.x, info.mActiveArray.p.y,
      info.mActiveArray.s.w, info.mActiveArray.s.h,
      info.mPhysicalSize.w, info.mPhysicalSize.h,
      info.mPixelArraySize.w, info.mPixelArraySize.h,
      vectorToStr(info.mFocalLength).c_str());
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::getValidSensor(Selection sel) {
  MSize sensorSize = MSize(0, 0);
  auto recordArea = sel.mCfgInfo.mVideoSize.w * sel.mCfgInfo.mVideoSize.h;
  for (auto const& [sensorId, info] : mSensorInfoMap) {
    auto pHalMeta = info.pHalMetadata;
    if (pHalMeta) {
      // get sensor size from hal meta
      if (IMetadata::getEntry<MSize>(
          pHalMeta.get(), MTK_MULTICAM_SENSOR_SIZE, sensorSize)) {
        MY_LOGD_IF(mLoglevel, "sensor(%d), sensorSize(%d, %d)", sensorId,
          sensorSize.w, sensorSize.h);
        if (sensorSize.h > 0) {
          mfP1CropAspectRatio = static_cast<float>(sensorSize.w / sensorSize.h);
        } else {
          MY_LOGW("invalid sensor(%d), sensorSize(%d, %d)",
                  sensorId, sensorSize.w, sensorSize.h);
        }

        // if sensorSize < recordSize, it indicates that the sensor is not
        // available.
        if (sensorSize.w * sensorSize.h >= recordArea) {
          mValidSensorIDs.push_back(sensorId);
          mValidSensorInfoMap.emplace(sensorId, mSensorInfoMap.at(sensorId));
        } else {
          MY_LOGD("invalid sensor(%d), "
                  "sensorSize(%d, %d) < record size(%d, %d)",
                  sensorId, sensorSize.w, sensorSize.h,
                  sel.mCfgInfo.mVideoSize.w, sel.mCfgInfo.mVideoSize.h);
        }
      } else {
        MY_LOGE("can't get sensor size from hal meta");
      }
    } else {
      MY_LOGE("can't get hal meta in config stage");
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::configSelection(Selection& sel) {
  mSensorInfoMap = sel.mSensorInfoMap;
  mAllSensorIDs = sel.mAllSensorIDs;
  mCfgMaxOutSize = sel.mCfgInfo.mMaxOutSize;
  mValidSensorIDs.clear();
  getValidSensor(sel);
  if (mValidSensorIDs.empty()) {
    CAM_ULOGM_ASSERT(false, "sensor size are all invalid, "
      "please check sensor size for each sensor");
  }
  if (mLoglevel) {
    dumpSensorInfo();
  }

  // static sensor fov for mValidSensorIDs
  createSensorFovMap();

  // generic container holder
  mpMtkPreTPIWriter =
    NSCam::IGenericContainer<
      std::shared_ptr<NSCam::v3::MtkFovAlignStreamingData>>::makeWriter(
          LOG_TAG,
          (uint64_t)NSCam::IGenericContainerKey::MTK_SENSOR_CONTROL);

  // keep lastest 3 data
  mpMtkPreTPIWriter->reserve(3);
  MY_LOGI("makeWriter mainKey(%" PRId64 "), capacity(%zu), size(%zu)",
          (uint64_t)NSCam::IGenericContainerKey::MTK_SENSOR_CONTROL,
          mpMtkPreTPIWriter->capacity(), mpMtkPreTPIWriter->size());

  // generic container holder
  mpMtkSensorControlReader =
    NSCam::IGenericContainer<
      std::shared_ptr<NSCam::v3::Sat_Zoom_Data>>::makeReader(
          LOG_TAG,
          (uint64_t)NSCam::IGenericContainerKey::MTK_SENSOR_CONTROL_ZOOM);
  MY_LOGE_IF(!mpMtkSensorControlReader.get(),
            "MTKSAT: invalid MTK SAT container, key: MTK_SENSOR_CONTROL_ZOOM");

  // Input Buffer
  sel.mIBufferMain1.setRequired(MTRUE);  // S0_F0
  sel.mIBufferMain2.setRequired(MTRUE);  // S1_F0
  sel.mIBufferMain3.setRequired(MTRUE);  // S2_F0
  // Input Ext Buffer
  mIsInline = (sel.mTPICustomConfig.mPreTPIWarpRule ==
                  NSCam::NSPipelinePlugin::ONP2Node) ||
              (sel.mIsInlineFlow)
                       ? true
                       : false;

  mIs4KRecord = (sel.mCfgInfo.mRecordSize.w >= UHD_VR_WIDTH ||
                  sel.mCfgInfo.mRecordSize.h >= UHD_VR_HEIGHT) &&
                (sel.mCfgInfo.mRecordSize.w < VR_WIDTH_8K ||
                  sel.mCfgInfo.mRecordSize.h < VR_HEIGHT_8K);
  mIsEIS = (sel.mTPICustomConfig.mPreTPIWarpRule ==
                  NSCam::NSPipelinePlugin::TOEIS);
  MY_LOGI("maxOutSize(%d, %d), streamingSize(%d, %d), "
    "scaledDisplaySize(%d, %d), recordSize(%d, %d), "
    "is4KRecord(%d), fps(%d), isEIS(%d), isInline(%d), mPreTPIWarpRule(%d)",
    sel.mCfgInfo.mMaxOutSize.w, sel.mCfgInfo.mMaxOutSize.h,
    sel.mCfgInfo.mStreamingSize.w, sel.mCfgInfo.mStreamingSize.h,
    sel.mCfgInfo.mScaledDisplaySize.w, sel.mCfgInfo.mScaledDisplaySize.h,
    sel.mCfgInfo.mVideoSize.w, sel.mCfgInfo.mVideoSize.h,
    mIs4KRecord, sel.mFPS, mIsEIS, sel.mIsInlineFlow,
    sel.mTPICustomConfig.mPreTPIWarpRule);

  if (mIsInline && (sel.mFPS != 60) && mIs4KRecord) {
    MY_LOGD("set EXT for Inline 4K");
    sel.mIBufferExt1.setRequired(MTRUE);
    sel.mIBufferExt2.setRequired(MTRUE);
    sel.mIBufferExt3.setRequired(MTRUE);
    sel.mIBufferExtScale1.setRequired(MTRUE);
    sel.mIBufferExtScale2.setRequired(MTRUE);
    sel.mIBufferExtScale3.setRequired(MTRUE);
  }

  // Input Metadata
  sel.mIMetadataApp.setRequired(MTRUE);
  sel.mIMetadataHal1.setRequired(MTRUE);
  sel.mIMetadataHal2.setRequired(MTRUE);
  sel.mIMetadataHal3.setRequired(MTRUE);
  sel.mIMetadataDynamic1.setRequired(MTRUE);
  sel.mIMetadataDynamic2.setRequired(MTRUE);
  sel.mIMetadataDynamic3.setRequired(MTRUE);

  // PreTPI preview
  sel.mOBufferMain1.setRequired(MTRUE);
  // PreTPI recording
  sel.mOBufferMain2.setRequired(MTRUE);
  // PreTPI warping
  sel.mOBufferWarp1.setRequired(MTRUE);
  sel.mOBufferWarp2.setRequired(MTRUE);
  // Output metadata
  sel.mOMetadataApp.setRequired(MTRUE);
  sel.mOMetadataHal.setRequired(MTRUE);

  // MTK SAT config
  if (mpMTKSat) {
    satConfig(sel);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::getP1Setting(Selection& sel) {
  (void)sel;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::getP2Setting(Selection& sel) {
  sel.mP2Run = MTRUE;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::configureN3DForSat(Selection &sel) {
  auto getValidSensorPairForN3D = [&]() {
    std::ostringstream oss;
    std::vector<N3D_SENSOR_PAIR> result;
    std::vector<int32_t> ascendingFovSensorList(mValidSensorIDs.begin(),
                                                mValidSensorIDs.end());
    sortSensorListByFov(ascendingFovSensorList, false /* ascending */);
    for (size_t i = 1; i < ascendingFovSensorList.size(); i++) {
      // source: small fov, target: large fov
      N3D_SENSOR_PAIR pair_ = std::make_pair(ascendingFovSensorList[i-1],
                                             ascendingFovSensorList[i]);
      result.push_back(pair_);
      oss << "(" << result.back().first << "," << result.back().second << ") ";
    }
    MY_LOGD("mValidN3dSensorPairs=%s", oss.str().c_str());
    return result;
  };

  mValidN3dSensorPairs = getValidSensorPairForN3D();
  // prepare N3D for SAT
  CAM_ULOGM_ASSERT(createDepthPipe(sel), "Failed to create DepthPipe.");

  // init for all valid sensor combination
  SAT_FROM_N3D__INIT_PARAMS satN3dInitParams;
  satN3dInitParams.num_CameraPairs = mValidN3dSensorPairs.size();
  for (size_t i = 0; i < mValidN3dSensorPairs.size(); i++) {
    int32_t source = mValidN3dSensorPairs[i].first;
    int32_t target = mValidN3dSensorPairs[i].second;
    std::vector<int32_t> groupSid = {source, target};

    // (todo) config_frame_id is dont-care due to it gets latest data.
    // (todo) currently get empty n3d param due to no valid enque has done yet.
    int32_t config_frame_id = 0;
    StereoHAL::LearnInfoQueryParam learnInfo_(config_frame_id);
    SAT_FROM_N3D__ASYNCHRONOUS_PARAMS learnParam;
    if (!queryN3DLearningData(config_frame_id, groupSid, learnInfo_)) {
      MY_LOGE("pair=(%d,%d) queryN3DLearningData failed.",
              groupSid[0], groupSid[1]);
      continue;
    }

    convertN3DLearningData(learnInfo_, learnParam);
    satN3dInitParams.asynchronousParams[i] = learnParam;
    MY_LOGD("satN3dInitParams initialized for pair(%d,%d).", source, target);
  }

  mpMTKSat->SatFeatureCtrl(SAT_FEATURE_SET_INIT_PARAMS_FROM_N3D,
                          &satN3dInitParams, nullptr);
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::satConfig(Selection &sel) {
  if (mIsEnableN3D) {
    configureN3DForSat(sel);
  }

  mDisplaySize = sel.mCfgInfo.mDisplaySize;
  mScaledDisplaySize = sel.mCfgInfo.mScaledDisplaySize;
  SAT_INIT_PARAM_STRUCT_PRE_TPI satInitParam;
  satInitParam.num_WarpingGrid_columns = mProp.mWarpWidth;
  satInitParam.num_WarpingGrid_rows = mProp.mWarpHeight;

  SAT_SENSOR_BASIC_INFO satSensorBasicInfo;
  memset(&satSensorBasicInfo, 0, sizeof(satSensorBasicInfo));
  auto sensorNum = mValidSensorIDs.size();
  satSensorBasicInfo.nSensorId_size = sensorNum;
  mpSensorList = std::make_unique<int[]>(sensorNum);
  mpSensorInfo = std::make_unique<SAT_INPUT_SENSOR_INFO[]>(sensorNum);
  mpSensorMargin = std::make_unique<SAT_INPUT_MARGIN[]>(sensorNum);

  auto i = 0;
  for (auto const& sensorId : mValidSensorIDs) {
    mpSensorList[i] = sensorId;
    i++;
  }
  satInitParam.pSatParamsInDB = nullptr;
  setSensorBasicInfo(satInitParam.pSatParamsInDB);
  satSensorBasicInfo.aSensorIdList = mpSensorList.get();
  satSensorBasicInfo.aSensorInfo = mpSensorInfo.get();
  satSensorBasicInfo.aMarginInfo = mpSensorMargin.get();
  satSensorBasicInfo.isUpdatedSensorInfo = true;
  satSensorBasicInfo.isFixedPixelMargin = true;
  satSensorBasicInfo.fFixedPixelMarginWeighting = 1.0f;
  satSensorBasicInfo.fFrameRate = sel.mFPS;
  satSensorBasicInfo.nMaxStreamingSensorNum = 2;
  satSensorBasicInfo.fSetP1CropAspectRatio = mfP1CropAspectRatio;
  satInitParam.sensorBasicInfo = satSensorBasicInfo;
  satInitParam.factorOf_numColumns_WarpingGridContainer = 4;
  satInitParam.isInline = sel.mIsInlineFlow;
  mpMTKSat->SatInit(&satInitParam);

  // allocate MTK SAT working buffer
  SAT_GET_PROC_INFO_STRUCT_PRE_TPI satGetProcInfoStructPreTpi;
  mpMTKSat->SatFeatureCtrl(SAT_FEATURE_GET_PROC_INFO,
                                NULL, &satGetProcInfoStructPreTpi);
  SAT_SET_WORKING_BUFFER_STRUCT_PRE_TPI satSetWorkingBufferStructPreTpi;
  satSetWorkingBufferStructPreTpi.extMemSize =
              satGetProcInfoStructPreTpi.ext_mem_size;
  if (mpWorkBuf) {
    free(mpWorkBuf);
    mpWorkBuf = nullptr;
  }
  mpWorkBuf = malloc(satSetWorkingBufferStructPreTpi.extMemSize);
  if (mpWorkBuf == nullptr) {
    MY_LOGE("set working buffer fail!!");
  }
  satSetWorkingBufferStructPreTpi.extMemStartAddr = mpWorkBuf;
  mpMTKSat->SatFeatureCtrl(SAT_FEATURE_SET_WORK_BUF_INFO,
                                &satSetWorkingBufferStructPreTpi, NULL);
  MY_LOGD("working buffer %d", satSetWorkingBufferStructPreTpi.extMemSize);
  mWarpRemainRatio = sel.mTPICustomConfig.mWarpRemainRatio;

  // set SAT To EIS Initial params
  mpSatToEisInitParams = std::make_shared<SAT_TO_EIS__INIT_PARAMS>();
  mpMTKSat->SatFeatureCtrl(SAT_FEATURE_GET_INIT_PARAMS_TO_EIS, NULL,
    mpSatToEisInitParams.get());
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::createSensorFovMap() {
  // compute fov
  for (auto const& [sensorId, info] : mValidSensorInfoMap) {
    auto fPhysicalSize_h = info.mPhysicalSize.h;
    auto fPhysicalSize_v = info.mPhysicalSize.w;
    auto focalLength = info.mFocalLength[0];
    auto fov_h = (2.0) * atan(fPhysicalSize_h/((2.0) * focalLength))
                  * 180 / M_PI;
    auto fov_v = (2.0) * atan(fPhysicalSize_v/((2.0) * focalLength))
                  * 180 / M_PI;
    mStaticSensorFovMap.emplace(sensorId, std::pair(fov_h, fov_v));
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::sortSensorListByFov(
        std::vector<int32_t>& sensorList, bool isDescending) {
  // check valid input
  for (auto const& id : sensorList) {
    auto iter = mStaticSensorFovMap.find(id);
    if (iter == mStaticSensorFovMap.end()) {
      MY_LOGE("Failed sorting due to invalid FOV of cam%d.", id);
      return false;
    }
  }

  auto compareFovFunc = [&](int id_a, int id_b) -> bool {
      auto fov_a = mStaticSensorFovMap.at(id_a).first;  // FOV_H
      auto fov_b = mStaticSensorFovMap.at(id_b).first;  // FOV_H
      return isDescending ? (fov_a > fov_b) : (fov_a < fov_b);
    };

  std::sort(sensorList.begin(), sensorList.end(), compareFovFunc);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::setSensorBasicInfo(P_SAT_PARAMS_IN_DB &pSatParamsInDB) {
  auto i = 0;
  for (auto const& [sensorId, info] : mValidSensorInfoMap) {
    auto focalLength = info.mFocalLength[0];
    auto const& fovInfo = mStaticSensorFovMap.at(sensorId);
    mpSensorInfo[i].fCameraNativeFov_H_InDegrees = std::get<0>(fovInfo);
    mpSensorInfo[i].fCameraNativeFov_V_InDegrees = std::get<1>(fovInfo);
    mpSensorInfo[i].fFocusLength = focalLength;
    i++;
  }

  // sort sensor list by fov
  std::vector<int32_t> vSortFovSensorList(mValidSensorIDs.begin(),
                                          mValidSensorIDs.end());
  sortSensorListByFov(vSortFovSensorList, true /* desceding */);

  std::vector<float> vZoomRatio {0.6, 1.0, 2.0, 8.0};
  SensorMap<float> sensorZoomRatioMap;
  SensorMap<int> sensorNextZoomMap;
  for (auto i = 0; i < vSortFovSensorList.size(); i++) {
    sensorZoomRatioMap.emplace(vSortFovSensorList[i], vZoomRatio[i]);
  }

  vSortFovSensorList.push_back(-1);
  auto sensorNum = mValidSensorIDs.size();
  for (auto i = 0; i < sensorNum; i++) {
    sensorNextZoomMap.emplace(vSortFovSensorList[i], vSortFovSensorList[i+1]);
  }
  MY_LOGD("sensorZoomRatioMap(%s), sensorNextZoomMap(%s)",
    sensorMapToStr(sensorNextZoomMap).c_str(),
    sensorMapToStr(sensorZoomRatioMap).c_str());

  // set satSensorBasicInfo
  i = 0;
  for (auto const& [sensorId, info] : mValidSensorInfoMap) {
    mpSensorInfo[i].sensorId = static_cast<int>(sensorId);
    SAT_IMG_SIZE defaultSize = {0, 0};
    mpSensorInfo[i].szP1MainYUVSize = defaultSize;
    convertMRectToSatRect(info.mActiveArray,
                          mpSensorInfo[i].roiActiveArrayRegion);
    convertMSizeToSatImgSize(info.mPixelArraySize,
                              mpSensorInfo[i].szPixelArraySize);
    convertMSizeToSatImgSize(info.mPhysicalSize,
                              mpSensorInfo[i].szfPhysicalSize);

    mpSensorInfo[i].zoomInTo_sensorId =
        sensorNextZoomMap[mpSensorInfo[i].sensorId];
    mpSensorInfo[i].appDefaultZoomRatio =
        sensorZoomRatioMap[mpSensorInfo[i].sensorId];
    mpSensorInfo[i].calibratedZoomRatioSlope_H = -1.0f;
    mpSensorInfo[i].calibratedZoomRatioBias_H = -1.0f;
    mpSensorInfo[i].calibratedZoomRatioSlope_V = -1.0f;
    mpSensorInfo[i].calibratedZoomRatioBias_V = -1.0f;
    auto pHalMeta = info.pHalMetadata;
    if (pHalMeta) {
      {
        auto entry = pHalMeta->entryFor(MTK_ALGO_SAT_SENSOR_BASIC_INFO);
        if (!entry.isEmpty()) {
          mpSensorInfo[i].calibratedZoomRatioSlope_H =
              entry.itemAt(0, NSCam::Type2Type<MFLOAT>());
          mpSensorInfo[i].calibratedZoomRatioBias_H =
              entry.itemAt(1, NSCam::Type2Type<MFLOAT>());
          mpSensorInfo[i].calibratedZoomRatioSlope_V =
              entry.itemAt(2, NSCam::Type2Type<MFLOAT>());
          mpSensorInfo[i].calibratedZoomRatioBias_V =
              entry.itemAt(3, NSCam::Type2Type<MFLOAT>());
        } else {
          MY_LOGE("MTKSAT: sensor(%u) hal meta is empty, "
            "use default calibrated params!", sensorId);
        }
      }
      {
        IMetadata::Memory satDbMem;
        if (IMetadata::getEntry<IMetadata::Memory>(pHalMeta.get(),
                MTK_MULTICAM_SAT_DB_DATA, satDbMem)) {
          if (satDbMem.size() != sizeof(SAT_PARAMS_IN_DB)) {
            MY_LOGE("MTKSAT:satDbMem mismatch %zu,%zu", satDbMem.size(),
                sizeof(SAT_PARAMS_IN_DB));
          } else {
            auto pSatDb =
                reinterpret_cast<const SAT_PARAMS_IN_DB*>(satDbMem.array());
            pSatParamsInDB = const_cast<SAT_PARAMS_IN_DB*>(pSatDb);
          }
        } else {
          MY_LOGE("MTKSAT: sensor(%u) hal meta is empty, "
            "use default db params!", sensorId);
        }
      }
    } else {
      MY_LOGE("MTKSAT: sensor(%u) hal meta not found, "
          "use default calibrated params!", sensorId);
    }
    mpSensorInfo[i].fixedPixelMargin_H = -1;
    mpSensorInfo[i].fixedPixelMargin_V = -1;
    mpSensorInfo[i].iInSensorZoomType = SAT_SENSOR_SINGLE_CELL;

    mpSensorMargin[i].sensorId = static_cast<int>(sensorId);
    mpSensorMargin[i].eisMarginProportion = 0.0f;
    mpSensorMargin[i].satMarginProportion = 0.12f;
    mpSensorMargin[i].mcnrMarginProportion = 0.0f;

    dumpSatSensorInfo(mpSensorInfo[i]);
    i++;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::dumpSatSensorInfo(SAT_INPUT_SENSOR_INFO sensorInfo) {
  MY_LOGD("MTKSAT: sensor(%d), focal length: (%f), "
          "fov_H: (%f), fov_V: (%f), "
          "active array: (%d, %d), (%d, %d), PhysicalSize (%f, %f), "
          "PixelArray (%d, %d), zoomInTo_sensorId (%d), "
          "appDefaultZoomRatio (%f), "
          "calibZoomRatio: (%f, %f), (%f, %f)",
          sensorInfo.sensorId, sensorInfo.fFocusLength,
          sensorInfo.fCameraNativeFov_H_InDegrees,
          sensorInfo.fCameraNativeFov_V_InDegrees,
          sensorInfo.roiActiveArrayRegion.x,
          sensorInfo.roiActiveArrayRegion.y,
          sensorInfo.roiActiveArrayRegion.w,
          sensorInfo.roiActiveArrayRegion.h,
          sensorInfo.szfPhysicalSize.w,
          sensorInfo.szfPhysicalSize.h,
          sensorInfo.szPixelArraySize.w,
          sensorInfo.szPixelArraySize.h,
          sensorInfo.zoomInTo_sensorId,
          sensorInfo.appDefaultZoomRatio,
          sensorInfo.calibratedZoomRatioSlope_H,
          sensorInfo.calibratedZoomRatioBias_H,
          sensorInfo.calibratedZoomRatioSlope_V,
          sensorInfo.calibratedZoomRatioBias_V);
}

/******************************************************************************
 *
 ******************************************************************************/
IMetadata* MTK_SAT_Plugin::getP1AppResultMeta(int32_t sensorId) {
  auto iter = mAppResultMap.find(sensorId);
  if (iter == mAppResultMap.end()) {
    MY_LOGE("cannot find Dynamic meta of sensor(%d)", sensorId);
    return nullptr;
  }
  if (!iter->second) {
    MY_LOGE("null app result meta for sensor(%d)", sensorId);
    return nullptr;
  }
  return iter->second;
}

/******************************************************************************
 *
 ******************************************************************************/
IMetadata* MTK_SAT_Plugin::getRequestHalMetaMap(int32_t sensorId) {
  auto iter = mHalMetaMap.find(sensorId);
  if (iter == mHalMetaMap.end()) {
    MY_LOGE("cannot find hal meta of sensor(%d)", sensorId);
    return nullptr;
  }
  if (!iter->second) {
    MY_LOGE("null hal meta for sensor(%d)", sensorId);
    return nullptr;
  }
  return iter->second;
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::getAfInfo(int32_t sensorId, IMetadata *pAppMeta,
    Sensor3AInfo &sensor3AInfo) {
  IMetadata *bufDynMeta = getP1AppResultMeta(sensorId);
  if (bufDynMeta) {
    // get AF status
    if (!tryGetMetadata(bufDynMeta, MTK_CONTROL_AF_STATE,
        sensor3AInfo.AfStatus)) {
      MY_LOGE("cam:%d, result meta get AF status failed", sensorId);
    }
    // get AF distance
    if (!tryGetMetadata(bufDynMeta, MTK_LENS_FOCUS_DISTANCE,
        sensor3AInfo.AfDistance)) {
      MY_LOGE("cam:%d, result meta get AF distance failed", sensorId);
    }
  }
  IMetadata *pHalMeta = getRequestHalMetaMap(sensorId);
  if (pHalMeta) {
    // get AF ROI
    IMetadata::IEntry entry = pHalMeta->entryFor(MTK_MULTI_CAM_AF_ROI);
    if (!entry.isEmpty()) {
      auto left = entry.itemAt(0, NSCam::Type2Type<MINT32>());
      auto top = entry.itemAt(1, NSCam::Type2Type<MINT32>());
      auto right = entry.itemAt(2, NSCam::Type2Type<MINT32>());
      auto bottom = entry.itemAt(3, NSCam::Type2Type<MINT32>());
      sensor3AInfo.AfROI.p.x = static_cast<float>(left);
      sensor3AInfo.AfROI.p.y = static_cast<float>(top);
      sensor3AInfo.AfROI.s.w = static_cast<float>(right - left);
      sensor3AInfo.AfROI.s.h = static_cast<float>(bottom - top);
    } else {
      MY_LOGE("cam:%d, hal meta get AF ROI failed", sensorId);
    }
  } else {
    MY_LOGE("fail to get hal meta");
  }
  if (bufDynMeta) {
    // get AF laser distance
    auto entry = bufDynMeta->entryFor(MTK_HALCORE_AF_LASER_DISTANCE);
    if (!entry.isEmpty()) {
      auto laserDistance = entry.itemAt(0, NSCam::Type2Type<MFLOAT>());
      auto laserConfidence = entry.itemAt(1, NSCam::Type2Type<MFLOAT>());
      auto isLaserValid = entry.itemAt(2, NSCam::Type2Type<MFLOAT>());
      if ((isLaserValid >= 1.0f) && (laserConfidence >= 80.0f)) {
        sensor3AInfo.AfLaserDist = laserDistance;
      }
      MY_LOGD_IF(mLoglevel, "cam:%d, p1 result meta get laserDistance(%f), "
        "laserConfidence(%f), isLaserValid(%f) => sensor3AInfo.AfLaserDist(%f)",
        sensorId, laserDistance, laserConfidence, isLaserValid,
        sensor3AInfo.AfLaserDist);
    } else {
      MY_LOGD_IF(mLoglevel, "cam:%d, p1 result meta get AF laser distance "
        "failed", sensorId);
    }
  } else {
    MY_LOGE("fail to get p1 result meta");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::getAeInfo(int32_t sensorId, Sensor3AInfo &sensor3AInfo) {
  IMetadata *pHalMeta = getRequestHalMetaMap(sensorId);
  if (pHalMeta) {
    // get AE valid from hal meta
    auto& checker = NSCam::thirdparty::PreviewQualityChecker::getInstance();
    sensor3AInfo.AeValid = checker.isValidAE(sensorId, pHalMeta);

    // get AE LV from hal meta
    IMetadata::Memory AEResult;
    if (!tryGetMetadata(pHalMeta, MTK_3A_AE_PERFRAME_RESULT,
        AEResult)) {
      MY_LOGE("cam:%d, hal meta get AE Result failed", sensorId);
    } else {
      auto aeInfo =
        reinterpret_cast<const struct mtk_hal3a_ae_info*>(AEResult.array());
      if (aeInfo) {
        sensor3AInfo.AeLV = aeInfo->ae_lv_x10;
        MY_LOGD_IF(mLoglevel, "cam:%d, hal meta get AE LV(%d)",
          sensorId, aeInfo->ae_lv_x10);
      } else {
        MY_LOGE("cam:%d, mtk_hal3a_ae_info is null, fail to get AE info",
          sensorId);
      }
    }
  } else {
    MY_LOGE("cam:%d, hal meta is null, fail to get AE info", sensorId);
  }
  // get AE LUX index value from result meta
  IMetadata *bufDynMeta = getP1AppResultMeta(sensorId);
  if (bufDynMeta) {
    if (!tryGetMetadata(bufDynMeta, MTK_3A_FEATURE_AE_LUX_INDEX_VALUE,
        sensor3AInfo.AeLuxValue)) {
      MY_LOGW("cam:%d, result meta get AE Lux index value failed", sensorId);
    } else {
      MY_LOGD_IF(mLoglevel, "cam:%d, result meta get AE Lux index value(%d)",
        sensorId, sensor3AInfo.AeLuxValue);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::get3AInfo(RequestPtr &pRequest, IMetadata *pAppMeta) {
  // get main1 3A info
  Sensor3AInfo sensor3AInfo1;
  auto sensorID1 = pRequest->mIBufferMain1_Info.mISensorID;
  getAfInfo(sensorID1, pAppMeta, sensor3AInfo1);
  getAeInfo(sensorID1, sensor3AInfo1);
  mSensor3AMap.emplace(sensorID1, sensor3AInfo1);

  // get main2 3A info
  Sensor3AInfo sensor3AInfo2;
  auto sensorID2 = pRequest->mIBufferMain2_Info.mISensorID;
  if (sensorID2 != -1) {
    getAfInfo(sensorID2, pAppMeta, sensor3AInfo2);
    getAeInfo(sensorID2, sensor3AInfo2);
    mSensor3AMap.emplace(sensorID2, sensor3AInfo2);
  }

  // get main3 3A info
  Sensor3AInfo sensor3AInfo3;
  auto sensorID3 = pRequest->mIBufferMain3_Info.mISensorID;
  if (sensorID3 != -1) {
    getAfInfo(sensorID3, pAppMeta, sensor3AInfo3);
    getAeInfo(sensorID3, sensor3AInfo3);
    mSensor3AMap.emplace(sensorID3, sensor3AInfo3);
  }

  for (auto it : mSensor3AMap) {
    MY_LOGD_IF(mLoglevel, "MTKSAT: sensor(%d): AeValid(%d), AeLV(%d), "
      "AfStatus(%u), AfDistance(%f)", it.first, it.second.AeValid,
      it.second.AeLV, it.second.AfStatus, it.second.AfDistance);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::getISOValue(int32_t sensorId, int32_t &ISO) {
  ISO = MTK_SAT_DEFAULT_ISO_NUM;
  IMetadata *bufDynMeta = getP1AppResultMeta(sensorId);
  if (bufDynMeta) {
    // get ISO
    if (!tryGetMetadata(bufDynMeta, MTK_SENSOR_SENSITIVITY, ISO)) {
      MY_LOGE("cam:%u, get ISO value failed", sensorId);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::getSeamlessMode(int32_t sensorId,
    SAT_MULTI_CFA_SENSOR_MODE_ENUM &seamlessMode) {
  seamlessMode = SAT_SENSOR_BINNING_MODE;
  IMetadata *pHalMeta = getRequestHalMetaMap(sensorId);
  if (pHalMeta) {
    // get ISZ sensor mode
    MINT32 _seamlessMode = 0;
    if (!tryGetMetadata(pHalMeta, MTK_MULTICAM_ALGO_INSENSORZOOM_SENSORMODE,
        _seamlessMode)) {
      MY_LOGE("cam:%d, fail to get InSensorZoom status from halMeta",
        sensorId);
    } else {
      seamlessMode = static_cast<SAT_MULTI_CFA_SENSOR_MODE_ENUM>(_seamlessMode);
      MY_LOGD_IF(mLoglevel, "sensor(%d): seamlessMode(%d)", sensorId,
        seamlessMode);
    }
  } else {
    MY_LOGE("fail to get hal meta of sensor(%d)", sensorId);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::updateDataToContainer(RequestPtr &pRequest,
      int32_t satMaster, P_SAT_DIGITAL_ZOOM_OUTPUT &pSatOutput1) {
  if (satMaster < 0) {
    MY_LOGE("invalid master cam(%d)", satMaster);
    return false;
  }

  if (mpMtkPreTPIWriter) {
    SAT_PARAMS_FROM_PRE_TPI_TO_SENSOR_CONTROL paramsToSC;
    mpMTKSat->SatFeatureCtrl(SAT_FEATURE_GET_PARAMS_FOR_SENSOR_CONTROL,
                                NULL, &paramsToSC);
    MY_LOGD_IF(mLoglevel, "MTKSAT: satCropRec(%f, %f, %f, %f)",
        paramsToSC.sat_cropping_rectangle.x,
        paramsToSC.sat_cropping_rectangle.y,
        paramsToSC.sat_cropping_rectangle.w,
        paramsToSC.sat_cropping_rectangle.h);

    SAT_COORDINATE_REMAPPING__PARAMS coordRemapParams;
    mpMTKSat->SatFeatureCtrl(SAT_FEATURE_GET_PARAMS_FOR_COORDINATE_REMAPPING,
                                NULL, &coordRemapParams);
    MY_LOGD_IF(mLoglevel, "MTKSAT: warpingParams(%d, %d)",
        coordRemapParams.warpingParams.grid_numColumns,
        coordRemapParams.warpingParams.grid_numRows);

    SensorMap<MBOOL> isValidAE;
    for (auto it : mSensor3AMap) {
      isValidAE[it.first] = it.second.AeValid;
    }
    auto data = std::make_shared<NSCam::v3::MtkFovAlignStreamingData>(
          NSCam::v3::MtkFovAlignStreamingData {
              .masterId = static_cast<MUINT32>(satMaster),
              .slaveId = 0,  // NO_USED
              .mLuxValue = pSatOutput1->nLightValue,
              .mFocusStatus = pSatOutput1->nFocusingStatus,
              .mFocusDistance = pSatOutput1->fFocusingDistance,
              .mLaserDistance = pSatOutput1->fLaserDistance,
              .mISO = pSatOutput1->nISO,
              .mIsValidAE = isValidAE,
              .mParamsToSC = paramsToSC,
              .mCoordRemapParams = coordRemapParams
          });
    std::string outValidAE = "";
    for (auto const& [sensorId, validAE] : data->mIsValidAE) {
      outValidAE += std::to_string(sensorId) + "(" +
          std::to_string(validAE) + ") ";
    }
    MY_LOGD_IF(mLoglevel, "MTKSAT: req %d: masterId(%d), AeLuxValue(%d), "
      "AfStatus(%d), AfDistance(%f), laserDist(%f), ISO(%d), isValidAE: %s",
      pRequest->mMWRequestNo, satMaster, data->mLuxValue,
      data->mFocusStatus, data->mFocusDistance, data->mLaserDistance,
      data->mISO, outValidAE.c_str());
    mpMtkPreTPIWriter->push_back(data);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::createDepthPipe(Selection const& sel) {
  // for zoom, cameraInfo can be empty for DepthMapPipe
  NSCam::CameraInfoMapT camInfoMap;
  for (size_t i = 0; i < mAllSensorIDs.size(); ++i) {
    camInfoMap.emplace(mAllSensorIDs[i], NSCam::CameraInfo());
  }

  DepthPipeMgr::CreationInfo _creationInfo {
    .sensorIds = mAllSensorIDs,
    .cameraInfoMap = camInfoMap,
    .is4KRecord = mIs4KRecord,
    .isEnableMultiGyro = mIsEnableMultiGyro,
    .logLevel = mLoglevel,
  };

  mpDepthMgr = std::make_shared<DepthPipeMgr>(_creationInfo);
  if (!mpDepthMgr) {
    MY_LOGE("mpDepthMgr is nullptr");
    return false;
  }

  // E_DUALCAM_FEATURE_ZOOM
  auto parsedFeatureMode = StereoSettingProvider::getStereoFeatureMode();
  if (parsedFeatureMode != NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM) {
    MY_LOGE("expect scenario=zoom, getStereoScenario=%s",
            StereoHAL::featureModeToStrings(parsedFeatureMode).c_str());
  }

  // keys for ratio ranges
  std::vector<float> _groupKeys = StereoSettingProvider::getStereoGroupKeys();
  // ratio ranges key correspoding to main/sub sensors
  std::unordered_map<float, std::vector<uint32_t>> _sensorIdMap;

  // <ratio, mainId, subId> ex., (1.0, 0, 2)
  for (auto const& key : _groupKeys) {
    int32_t mainId = INT_MAX;
    int32_t subId = INT_MAX;
    if (!StereoSettingProvider::getStereoSensorIndex(mainId, subId, key)) {
      MY_LOGE("getStereoSensorIndex error, key=%f main=%d sub=%d",
              key, mainId, subId);
    } else {
      std::vector<uint32_t> sensorList = {static_cast<uint32_t>(mainId),
                                          static_cast<uint32_t>(subId)};
      _sensorIdMap.emplace(key, sensorList);
      MY_LOGD("generate groups, key=%f main=%d sub=%d",
              key, sensorList[0], sensorList[1]);
    }
  }

  IDepthMapPipe::OISInfoMap _oisInfoMap;
  for (auto const& sensorId : mAllSensorIDs) {
    const auto config = StereoSettingProvider::getOISConfig(sensorId);
    IDepthMapPipe::OISInfo oisInfo;
    oisInfo.sensorID = sensorId;
    oisInfo.oisEnabled = config.oisEnabled;
    oisInfo.oisType = config.oisType;
    oisInfo.oisVectorSize = config.oisVectorSize;
    _oisInfoMap.emplace(sensorId, oisInfo);
  }

  NSDepthMap::IDepthMapPipe::UsageHint _hint {
    .m_sensor_id_map    = _sensorIdMap,
    .m_camera_info_map  = _creationInfo.cameraInfoMap,
    .m_active_groups    = _groupKeys,
    .m_ois_info_map     = _oisInfoMap,
    .m_req_fps          = sel.mFPS,
    .m_feature_mode     = IDepthMapPipe::FEATURE_MTK_N3D_LEARNING,
    .m_scenario         = StereoSettingProvider::getStereoScenario(),
    .m_is_slant         = StereoSettingProvider::isSlantCameraModule(),
    .m_need_f0_ds2      = true,
    .m_use_dvgf         = true,
    .m_f0_size          = IStereoSizeProvider::getInstance()->getP1YuvSize(),
    .m_is_4k2k          = mIs4KRecord,
  };

  MY_LOGD_IF(mLoglevel, "UsageHint=(%s)", _hint.toStr().c_str());

  if (!mpDepthMgr->createFeaturePipe(_hint)) {
    MY_LOGE("mpDepthMgr createFeaturePipe failed.");
    return false;
  } else {
    MY_LOGD("mpDepthMgr createFeaturePipe init done.");
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::checkValidSensorPairForN3D(
        std::vector<int32_t> const& sensorIds) {
  // N3D_SENSOR_PAIR = std::pair(source, target)
  // std::vector<N3D_SENSOR_PAIR> mValidN3dSensorPairs;
  if (sensorIds.size() != 2) {
    return false;
  } else {
    auto it = std::find(mValidN3dSensorPairs.begin(),
                        mValidN3dSensorPairs.end(),
                        std::make_pair(sensorIds[0], sensorIds[1]));
    MY_LOGD_IF(mLoglevel > 2, "input pair=(%d,%d)", sensorIds[0], sensorIds[1]);
    return (it != mValidN3dSensorPairs.end()) ? true : false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::checkValidSensorMode(
        std::vector<int32_t> const& sensorIds) {
  bool isValidRequest = true;
  for (auto const& sid : sensorIds) {
    auto iter = mHalMetaMap.find(sid);
    if (iter != mHalMetaMap.end()) {
      int32_t sensorMode;
      if (tryGetMetadata(iter->second,
                          MTK_MULTICAM_ALGO_INSENSORZOOM_SENSORMODE,
                          sensorMode)) {
        // SAT_MULTI_CFA_SENSOR_MODE_ENUM
        bool isCropMode = (sensorMode == SAT_SENSOR_CROP_MODE) ? true : false;
        isValidRequest &= !isCropMode;
        MY_LOGD_IF(mLoglevel >= 2 || isCropMode || !isValidRequest,
          "cam%d: isCropMode=%d isValidRequest=%d",
          sid, isCropMode, isValidRequest);
      }
    } else {
      MY_LOGE("cam%d: unknown halmeta -> invalid request", sid);
      isValidRequest = false;
    }
  }
  return isValidRequest;
}


/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::queryN3DLearningData(
                      int32_t requestNo,
                      std::vector<int32_t> const& groupSid,
                      StereoHAL::LearnInfoQueryParam& learnInfo) {
  if (!checkValidSensorPairForN3D(groupSid)) {
    MY_LOGE("req=%d invalid input sensor pairs=(%s)",
            requestNo, vectorToStr(groupSid).c_str());
    return false;
  }
  auto const provider = StereoHAL::IStereoNvRamProvider::getInstance();
  if (provider == nullptr) {
    MY_LOGE("IStereoNvRamProvider is null, query N3D data failed.");
    return false;
  }

  learnInfo._n3dInfo._source = groupSid[0];  // small fov
  learnInfo._n3dInfo._target = groupSid[1];  // large fov
  provider->getLearnInfo(learnInfo);
  MY_LOGD("[r%d] group(src=%d tar=%d) %s",
          requestNo, groupSid[0], groupSid[1], learnInfo.toStr().c_str());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::triggerN3DLearningAsync(
        RequestPtr pRequest,
        std::vector<int32_t> const& groupSid) {
  auto requestNo = pRequest->mMWRequestNo;
  if (!checkValidSensorPairForN3D(groupSid)) {
    MY_LOGE("req=%d invalid input sensor pairs=(%s)",
            requestNo, vectorToStr(groupSid).c_str());
    return false;
  }
  MY_LOGD("[r%d] trigger DepthMgr", requestNo);
  return mpDepthMgr->processEnqueAsync(pRequest, groupSid);
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::convertN3DLearningData(
        StereoHAL::LearnInfoQueryParam const& learnInfo,
        SAT_FROM_N3D__ASYNCHRONOUS_PARAMS& learnParam) {
  auto copy_arr = [](auto& t, auto const& s) { memcpy(&t, &s, sizeof(s)); };
  auto const& n3dInfo = learnInfo._n3dInfo;
  auto& rAlignParam = learnParam.image_alignment_params;

  learnParam.validity              = n3dInfo._isValid;
  // For SAT, source learning sensor should be the larger fov sensor,
  // and target learning sensor should be the smaller fov sensor
  learnParam.sensorID_Source       = n3dInfo._target;  // large fov
  learnParam.sensorID_Target       = n3dInfo._source;  // small fov
  learnParam.is_learning_completed = n3dInfo._isLearningCompleted;
  rAlignParam.frame_number         = n3dInfo._frameNo;
  rAlignParam.request_number       = n3dInfo._requestNo;
  rAlignParam.homography_type      = n3dInfo._homographyType;
  rAlignParam.num_disparity_samples = n3dInfo._disparitySampleSize;

  copy_arr(rAlignParam.homography_ForRowMajorVectors, n3dInfo._homographyList);
  copy_arr(rAlignParam.disparity_direction_XY, n3dInfo._disparityDirection);
  copy_arr(rAlignParam.disparity_samples, n3dInfo._disparitySamples);
}

/******************************************************************************
 *
 ******************************************************************************/
bool MTK_SAT_Plugin::tryReleaseFEBuffers(RequestPtr pRequest) {
  // FE buffers will all release by calling one of FE1~FE3.
  // FE1 exists most of the time
  if (pRequest->mIBufferFE1) {
    pRequest->mIBufferFE1->release();
  } else if (pRequest->mIBufferFE2) {
    pRequest->mIBufferFE2->release();
  } else if (pRequest->mIBufferFE3) {
    pRequest->mIBufferFE3->release();
  } else {
    MY_LOGW("mIBufferFE1, mIBufferFE2, mIBufferFE3 are all null, "
            "bypass release FE");
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::processN3DForSat(RequestPtr pRequest) {
  auto getRequestStreamingSensorList = [&]() {
    //
    std::vector<int32_t> sensorList;
    if (pRequest->mIBufferMain1) {
      sensorList.push_back(pRequest->mIBufferMain1_Info.mISensorID);
    }
    if (pRequest->mIBufferMain2) {
      sensorList.push_back(pRequest->mIBufferMain2_Info.mISensorID);
    }

    // for N3D main cam combination: (T,W) or (W,UW)
    sortSensorListByFov(sensorList, false /* ascending */);
    MY_LOGD_IF(mLoglevel, "[r%d] streaming sensorIds=(%s)",
            pRequest->mMWFrameNo, vectorToStr(sensorList).c_str());
    return sensorList;
  };

  // id[0]'s Fov should cover id[1] and FOV should be adjacent
  // [source, target] = [T,W], [W,UW], fov ascending
  std::vector<int32_t> groupSid = getRequestStreamingSensorList();
  if (groupSid.size() < 2) {
    MY_LOGD("[r%d] skip N3D action, sensor groupSid=(%s), release FE buffer.",
            pRequest->mMWRequestNo, vectorToStr(groupSid).c_str());
    tryReleaseFEBuffers(pRequest);
    return;
  }

  // at least 2 streaming sensors
  if (checkValidSensorPairForN3D(groupSid) && checkValidSensorMode(groupSid)) {
    // N3D learning
    // For MTKSAT, TPINode always queues FE buffers and wait depthPipe's
    // callback to release. If triggerN3DLearningAsync fails which causes
    // no callback, release FE buffer directly.
    if (!triggerN3DLearningAsync(pRequest, groupSid)) {
      MY_LOGW("[r%d] triggerN3DLearningAsync failed, release FE buffer.",
              pRequest->mMWRequestNo);
      tryReleaseFEBuffers(pRequest);
    }

    // per-frame query latest
    StereoHAL::LearnInfoQueryParam learnInfo_(pRequest->mMWRequestNo);
    if (!queryN3DLearningData(pRequest->mMWRequestNo, groupSid, learnInfo_)) {
      MY_LOGE("[r%d] queryN3DLearningData failed, pair=(%d,%d)",
              pRequest->mMWRequestNo, groupSid[0], groupSid[1]);
    } else {
      SAT_FROM_N3D__ASYNCHRONOUS_PARAMS learnParam;
      convertN3DLearningData(learnInfo_, learnParam);
      mpMTKSat->SatFeatureCtrl(SAT_FEATURE_SET_PARAMS_FROM_N3D,
                              &learnParam, nullptr);
    }

  } else {
    MY_LOGD("[r%d] skip N3D action, sensor groupSid=(%s), release FE buffer.",
            pRequest->mMWRequestNo, vectorToStr(groupSid).c_str());
    tryReleaseFEBuffers(pRequest);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::satProcess(RequestPtr pRequest, IMetadata* pAppMeta) {
  MFLOAT zoomRatio = 1.0;
  if (!tryGetMetadata(pAppMeta, MTK_CONTROL_HAL_ZOOM_RATIO, zoomRatio)) {
    MY_LOGE("fail to get zoom ratio from AppMeta!");
  }

  IMetadata *halMeta1 = nullptr;
  if (pRequest->mIBufferMain1) {
    if (mHalMetaMap.count(pRequest->mIBufferMain1_Info.mISensorID) > 0) {
      halMeta1 = mHalMetaMap.at(pRequest->mIBufferMain1_Info.mISensorID);
    } else {
      MY_LOGE("fail to get halMeta1!");
    }
  }


  SAT_SET_PROC_INFO_STRUCT_PRE_TPI satSetProcInfoStructPreTpi;
  satSetProcInfoStructPreTpi.fZoomRatio = zoomRatio;
  if (!tryGetMetadata(halMeta1, MTK_MULTICAM_ALGO_SAT_ZOOM_RATIO,
        satSetProcInfoStructPreTpi.fZoomRatio)) {
    MY_LOGE("fail to get SAT zoomratio from halMeta1!");
  }

  satSetProcInfoStructPreTpi.masterId = pRequest->mMasterID;
  satSetProcInfoStructPreTpi.frame_number =
          static_cast<int>(pRequest->mMWFrameNo);
  satSetProcInfoStructPreTpi.request_number =
          static_cast<int>(pRequest->mMWRequestNo);
  MY_LOGD("zoomRatio: (%f), SAT zoomRatio: (%f), masterId: (%d), "
          "request_number: (%d), frame_number: (%d)",
          zoomRatio, satSetProcInfoStructPreTpi.fZoomRatio,
          satSetProcInfoStructPreTpi.masterId,
          satSetProcInfoStructPreTpi.request_number,
          satSetProcInfoStructPreTpi.frame_number);

  get3AInfo(pRequest, pAppMeta);

  auto setSatDigitalZoomInput = [&] (auto bufferHandle, auto bufferInfo,
        auto &digitalZoomInput) -> bool {
    if (bufferHandle) {
      auto sensorId = bufferInfo.mISensorID;
      digitalZoomInput.sensorId = sensorId;
      auto imgBufSize = bufferHandle->acquire()->getImgSize();
      convertMSizeToSatImgSize(imgBufSize,
                              digitalZoomInput.inBufferMainImgSize);
      convertMSizeToSatImgSize(bufferInfo.mISensorSize,
                              digitalZoomInput.inSensorSize);
      convertMRectToSatRect(bufferInfo.mISensorClip,
                              digitalZoomInput.inSensorClip);
      convertMRectToSatRect(bufferInfo.mISrcZoomROI,
                              digitalZoomInput.inSrcZoomROI);
      convertMRectToSatRect(bufferInfo.mISrcZoomROI2,
                              digitalZoomInput.inSrcZoomROI2);
      digitalZoomInput.nFocusingStatus =
          static_cast<int>(mSensor3AMap[sensorId].AfStatus);
      digitalZoomInput.fFocusingDistance = mSensor3AMap[sensorId].AfDistance;
      digitalZoomInput.nLightValue = mSensor3AMap[sensorId].AeLuxValue;
      getISOValue(sensorId, digitalZoomInput.nISO);
      digitalZoomInput.iAppliedInSensorZoomStatus = SAT_IN_SENSOR_ZOOM_OFF;
      getSeamlessMode(sensorId, digitalZoomInput.iAppliedSeamlessMode);
      prepareCropAndResizeInfo(static_cast<MUINT32>(sensorId), bufferInfo,
        imgBufSize, digitalZoomInput.sensor_ISP_TForm);
      convertMRectToSatRect(mSensor3AMap[sensorId].AfROI,
                              digitalZoomInput.roi_af);
      return true;
    } else {
      return false;
    }
  };

  SAT_DIGITAL_ZOOM_INPUT inMain1;
  memset(&inMain1, 0, sizeof(inMain1));
  P_SAT_DIGITAL_ZOOM_INPUT pInMain1 = nullptr;
  if (setSatDigitalZoomInput(pRequest->mIBufferMain1,
                             pRequest->mIBufferMain1_Info, inMain1)) {
    pInMain1 = &inMain1;
  }

  SAT_DIGITAL_ZOOM_INPUT inExt1;
  memset(&inExt1, 0, sizeof(inExt1));
  P_SAT_DIGITAL_ZOOM_INPUT pInExt1 = nullptr;
  if (setSatDigitalZoomInput(pRequest->mIBufferExt1,
                             pRequest->mIBufferMain1Ext_Info, inExt1)) {
    pInExt1 = &inExt1;
  }

  SAT_DIGITAL_ZOOM_INPUT inMain2;
  memset(&inMain2, 0, sizeof(inMain2));
  P_SAT_DIGITAL_ZOOM_INPUT pInMain2 = nullptr;
  if (setSatDigitalZoomInput(pRequest->mIBufferMain2,
                             pRequest->mIBufferMain2_Info, inMain2)) {
    pInMain2 = &inMain2;
  }

  SAT_DIGITAL_ZOOM_INPUT inExt2;
  memset(&inExt2, 0, sizeof(inExt2));
  P_SAT_DIGITAL_ZOOM_INPUT pInExt2 = nullptr;
  if (setSatDigitalZoomInput(pRequest->mIBufferExt2,
                             pRequest->mIBufferMain2Ext_Info, inExt2)) {
    pInExt2 = &inExt2;
  }

  SAT_DIGITAL_ZOOM_INPUT inMain3;
  memset(&inMain3, 0, sizeof(inMain3));
  P_SAT_DIGITAL_ZOOM_INPUT pInMain3 = nullptr;
  if (setSatDigitalZoomInput(pRequest->mIBufferMain3,
                             pRequest->mIBufferMain3_Info, inMain3)) {
    pInMain3 = &inMain3;
  }

  SAT_DIGITAL_ZOOM_INPUT inExt3;
  memset(&inExt3, 0, sizeof(inExt3));
  P_SAT_DIGITAL_ZOOM_INPUT pInExt3 = nullptr;
  if (setSatDigitalZoomInput(pRequest->mIBufferExt3,
                             pRequest->mIBufferMain3Ext_Info, inExt3)) {
    pInExt3 = &inExt3;
  }

  if (pInMain1) {
    dumpSatInput("main1", pInMain1);
  }
  if (pInExt1) {
    dumpSatInput("ext1", pInExt1);
  }
  if (pInMain2) {
    dumpSatInput("main2", pInMain2);
  }
  if (pInExt2) {
    dumpSatInput("ext2", pInExt2);
  }
  if (pInMain3) {
    dumpSatInput("main3", pInMain3);
  }
  if (pInExt3) {
    dumpSatInput("ext3", pInExt3);
  }

  auto buffer1ID = pRequest->mIBufferMain1_Info.mISensorID;
  auto buffer2ID = pRequest->mIBufferMain2_Info.mISensorID;
  auto buffer3ID = pRequest->mIBufferMain3_Info.mISensorID;
  auto validAE1 = (mSensor3AMap.count(buffer1ID))?
      mSensor3AMap[buffer1ID].AeValid : 0;
  auto validAE2 = (mSensor3AMap.count(buffer2ID))?
      mSensor3AMap[buffer2ID].AeValid : 0;
  auto validAE3 = (mSensor3AMap.count(buffer3ID))?
      mSensor3AMap[buffer3ID].AeValid : 0;
  auto laserDistance = (mSensor3AMap.count(buffer1ID))?
      mSensor3AMap[buffer1ID].AfLaserDist : MTK_DEFAULT_LASER_DISTANCE;
  SAT_CAMERA_SELECT_BUFFERS_INPUT satCameraSelectInput = {
    .isVaildAE1 = static_cast<bool>(validAE1),
    .isVaildAE2 = static_cast<bool>(validAE2),
    .isVaildAE3 = static_cast<bool>(validAE3),
    .pInMain1 = pInMain1,
    .pInExt1 = pInExt1,
    .pInMain2 = pInMain2,
    .pInExt2 = pInExt2,
    .pInMain3 = pInMain3,
    .pInExt3 = pInExt3,
    // Inline MCNR needs MCNR margin, but Non-inline MCNR doesn't need it.
    // mWarpRemainRatio includes MCNR margin and source image.
    // In case of Inline MCNR, mWarpRemainRatio will be 1.01.
    // In case of Non-inline MCNR, mWarpRemainRatio will be 1.00.
    // McnrMarginProportion should be mWarpRemainRatio - 1 to exclude
    // source image part.
    .fMcnrMarginProportion_SW = mWarpRemainRatio - 1,
    .fLaserDistance = laserDistance
  };
  satSetProcInfoStructPreTpi.pCameraSelectInput = &satCameraSelectInput;

  // get SensorControl params from hal meta
  auto &scParams = satSetProcInfoStructPreTpi.paramsFromSensorControl;
  IMetadata::Memory scDataMem;
  if (IMetadata::getEntry<IMetadata::Memory>(halMeta1,
          MTK_MULTICAM_ALGO_SAT_CONTROL_INFO, scDataMem)) {
    if (scDataMem.size() != sizeof(scParams)) {
      MY_LOGE("MTKSAT: scDataMem mismatch %zu,%zu",
          scDataMem.size(), sizeof(scParams));
    } else {
      auto pScData = reinterpret_cast<
        const SAT_PARAMS_FROM_SENSOR_CONTROL_TO_PRE_TPI*>(scDataMem.array());
      scParams =
        *(const_cast<SAT_PARAMS_FROM_SENSOR_CONTROL_TO_PRE_TPI*>(pScData));
      MY_LOGD_IF(mLoglevel, "params from SensorControl: req(%d), frame(%d), "
        "isEnableAeFallback(%d), isEnableAfFallback(%d)",
        scParams.request_number, scParams.frame_number,
        scParams.isEnableAeFallback, scParams.isEnableAfFallback);
    }
  } else {
    MY_LOGE("fail to get SAT SensorControl info from halMeta1!");
  }

  // override data
  // work around: requestNumber assign to FrameNumber
  SAT_IMMEDIATE_PARAMS &immediateParams =
      satSetProcInfoStructPreTpi.sat_ImmediateParams;
  immediateParams.frame_number = mpZOInfo.requestNo;
  immediateParams.zoom_ratio = mpZOInfo.zoomRatio;

  MY_LOGD_IF(mLoglevel, "original<->override request: %d<->%d",
             satSetProcInfoStructPreTpi.request_number,
             immediateParams.frame_number);
  MY_LOGD_IF(mLoglevel, "original<->override ZoomRatio: %f<->%f",
             satSetProcInfoStructPreTpi.fZoomRatio, immediateParams.zoom_ratio);

  mpMTKSat->SatFeatureCtrl(SAT_FEATURE_SET_PROC_INFO,
                          &satSetProcInfoStructPreTpi, NULL);

  // N3D learning
  // For MTKSAT, TPINode always queues FE buffers and wait depthPipe's callback
  // to release. If N3D is not enabled, release FE buffer directly.
  if (mIsEnableN3D) {
    processN3DForSat(pRequest);
  } else {
    MY_LOGD("[r%d] non-N3D release FE buffer directly", pRequest->mMWRequestNo);
    tryReleaseFEBuffers(pRequest);
  }

  // set satMain output to PreTPI
  SAT_RESULT_INFO_STRUCT_PRE_TPI satResultInfoPreTpi;
  SAT_DIGITAL_ZOOM_BUFFERS_OUTPUT satDigitalZoomBuffersOutput;
  SAT_DIGITAL_ZOOM_OUTPUT output1, output2, output_preview, output_record;
  satDigitalZoomBuffersOutput.pOutMain1 = &output1;
  satDigitalZoomBuffersOutput.pOutMain2 = &output2;
  satDigitalZoomBuffersOutput.pOutMain_Preview = &output_preview;
  satDigitalZoomBuffersOutput.pOutMain_Recording = &output_record;
  satResultInfoPreTpi.pDigitalZoomOutput = &satDigitalZoomBuffersOutput;

  mpMTKSat->SatMain(&satResultInfoPreTpi);
  if (!satResultInfoPreTpi.pDigitalZoomOutput) {
    MY_LOGE("MTKSAT: SatMain output error!!");
  }
  auto satMaster = -1, satSlave = -1;
  P_SAT_DIGITAL_ZOOM_OUTPUT pSatOutput1 =
          satResultInfoPreTpi.pDigitalZoomOutput->pOutMain1;

  // mOUseSrcImageBuffer should always be true
  pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer =
    pSatOutput1->outUseSrcImageBuffer;
  pRequest->mOBufferMain1_Info.mOSrcImageID = eJoinImageID_DEFAULT;
  if (pSatOutput1->outSrcImageID == SAT_MAIN1) {
    pRequest->mOBufferMain1_Info.mOSrcImageID = eJoinImageID_MAIN1;
    satMaster = buffer1ID;
  } else if (pSatOutput1->outSrcImageID == SAT_MAIN2) {
    pRequest->mOBufferMain1_Info.mOSrcImageID = eJoinImageID_MAIN2;
    satMaster = buffer2ID;
  } else if (pSatOutput1->outSrcImageID == SAT_MAIN3) {
    pRequest->mOBufferMain1_Info.mOSrcImageID = eJoinImageID_MAIN3;
    satMaster = buffer3ID;
  }
  dumpSatOutput("output1", pSatOutput1);

  P_SAT_DIGITAL_ZOOM_OUTPUT pSatOutput2 =
          satResultInfoPreTpi.pDigitalZoomOutput->pOutMain2;

  // mOUseSrcImageBuffer should always be true
  pRequest->mOBufferMain2_Info.mOUseSrcImageBuffer =
    pSatOutput1->outUseSrcImageBuffer;
  pRequest->mOBufferMain2_Info.mOSrcImageID = eJoinImageID_DEFAULT;
  // if MTKSAT doesn't decide mOBufferMain2_Info.mOSrcImageID,
  // copy it from mOBufferMain1_Info.mOSrcImageID
  if (pSatOutput2->outSrcImageID == SAT_DEFAULT) {
    pRequest->mOBufferMain2_Info.mOSrcImageID =
        pRequest->mOBufferMain1_Info.mOSrcImageID;
  } else if (pSatOutput2->outSrcImageID == SAT_EXT1) {
    pRequest->mOBufferMain2_Info.mOSrcImageID = eJoinImageID_EXT1;
    satMaster = buffer1ID;
  } else if (pSatOutput2->outSrcImageID == SAT_EXT2) {
    pRequest->mOBufferMain2_Info.mOSrcImageID = eJoinImageID_EXT2;
    satMaster = buffer2ID;
  } else if (pSatOutput2->outSrcImageID == SAT_EXT3) {
    pRequest->mOBufferMain2_Info.mOSrcImageID = eJoinImageID_EXT3;
    satMaster = buffer3ID;
  }
  dumpSatOutput("output2", pSatOutput2);

  // draw masterId to screen
  if (pRequest->mOBufferMain1) {
    drawMasterId(static_cast<MUINT32>(satMaster),
        pRequest->mOBufferMain1->acquire());
  }
  if (pRequest->mOBufferMain2) {
    drawMasterId(static_cast<MUINT32>(satMaster),
        pRequest->mOBufferMain2->acquire());
  }

  // update selected master and fallback result to appMeta
  AppResultMeta resultData {
    .masterId = static_cast<MUINT32>(satMaster),
  };
  resultData.fallbackResult =
    (satResultInfoPreTpi.isOverAeThreshold << 1) |
    (satResultInfoPreTpi.isOverAfThreshold << 2);
  IMetadata* pAppMetaOut = acquire(pRequest->mOMetadataApp);
  setAdditionalAppMeta(resultData, pAppMetaOut);

  // set lossless_crop (IMG2O crop)
  if (mScaledDisplaySize.w != 0 || mScaledDisplaySize.h != 0) {
    convertSatRectToMRect(pSatOutput1->outDstImgxoClip,
      pRequest->mLoseLessCrop);
  }

  // w/o EIS, SAT PreTPI should set the output of outDstImageClip & warp map
  if (mIsEIS == false) {
    prepareWarpMap(satResultInfoPreTpi, pRequest);
  } else {
    // w/ EIS, SAT PreTPI should not set the output of outDstImageClip &
    // warp map, but PreTPI needs to pass warping params to EIS
    prepareEisParams(pRequest);
  }

  // set call back data to policy
  if (!updateDataToContainer(pRequest, satMaster, pSatOutput1)) {
    MY_LOGE("req %d: prepare callback data fail.", pRequest->mMWRequestNo);
  }
  mSensor3AMap.clear();
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::dumpSatInput(std::string bufName,
    SAT_DIGITAL_ZOOM_INPUT *pSatInput) {
  MY_LOGD("%s sensorId(%d), ImgSize: (%d, %d), "
    "inSensorSize: (%d, %d), inSensorClip: (%f, %f), (%f, %f), "
    "mISrcZoomROI: (%f, %f), (%f, %f), mISrcZoomROI2: (%f, %f), (%f, %f), "
    "imgxo_out_size: (%d, %d), "
    "AeValid(%d), AeLuxValue(%d), AfStatus(%d), AfDistance(%f), "
    "AfROI(%f, %f, %f, %f), ISO(%d), ISZ(%d)",
    bufName.c_str(), pSatInput->sensorId,
    pSatInput->inBufferMainImgSize.w, pSatInput->inBufferMainImgSize.h,
    pSatInput->inSensorSize.w, pSatInput->inSensorSize.h,
    pSatInput->inSensorClip.x, pSatInput->inSensorClip.y,
    pSatInput->inSensorClip.w, pSatInput->inSensorClip.h,
    pSatInput->inSrcZoomROI.x, pSatInput->inSrcZoomROI.y,
    pSatInput->inSrcZoomROI.w, pSatInput->inSrcZoomROI.h,
    pSatInput->inSrcZoomROI2.x, pSatInput->inSrcZoomROI2.y,
    pSatInput->inSrcZoomROI2.w, pSatInput->inSrcZoomROI2.h,
    mScaledDisplaySize.w, mScaledDisplaySize.h,
    mSensor3AMap[pSatInput->sensorId].AeValid, pSatInput->nLightValue,
    pSatInput->nFocusingStatus, pSatInput->fFocusingDistance,
    pSatInput->roi_af.x, pSatInput->roi_af.y,
    pSatInput->roi_af.w, pSatInput->roi_af.h,
    pSatInput->nISO, pSatInput->iAppliedSeamlessMode);

  auto tForm_sensor = pSatInput->sensor_ISP_TForm.sensor;
  MY_LOGD_IF(mLoglevel, "sensorId(%d), sensorIspTform sensor: "
    "full size(%d, %d), analog_crop(%d, %d, %d, %d), binned_size(%d, %d), "
    "digital_crop(%d, %d, %d, %d)",
    pSatInput->sensorId, tForm_sensor.full_size.w, tForm_sensor.full_size.h,
    tForm_sensor.analog_crop.x, tForm_sensor.analog_crop.y,
    tForm_sensor.analog_crop.w, tForm_sensor.analog_crop.h,
    tForm_sensor.binned_size.w, tForm_sensor.binned_size.h,
    tForm_sensor.digital_crop.x, tForm_sensor.digital_crop.y,
    tForm_sensor.digital_crop.w, tForm_sensor.digital_crop.h);
  auto tForm_p1 = pSatInput->sensor_ISP_TForm.isp_p1;
  MY_LOGD_IF(mLoglevel, "sensorId(%d), sensorIspTform p1: "
    "tg_grab(%d, %d, %d, %d), p1_out_crop(%d, %d, %d, %d), p1_out_size(%d, %d)",
    pSatInput->sensorId, tForm_p1.tg_grab.x, tForm_p1.tg_grab.y,
    tForm_p1.tg_grab.w, tForm_p1.tg_grab.h, tForm_p1.p1_out_crop.x,
    tForm_p1.p1_out_crop.y, tForm_p1.p1_out_crop.w, tForm_p1.p1_out_crop.h,
    tForm_p1.p1_out_size.w, tForm_p1.p1_out_size.h);
  auto tForm_p2 = pSatInput->sensor_ISP_TForm.isp_p2;
  MY_LOGD_IF(mLoglevel, "sensorId(%d), sensorIspTform p2: "
    "imgxo_out_crop(%d, %d, %d, %d), imgxo_out_size(%d, %d), "
    "pq_dip_out_size(%d, %d)",
    pSatInput->sensorId, tForm_p2.imgxo_out_crop.x, tForm_p2.imgxo_out_crop.y,
    tForm_p2.imgxo_out_crop.w, tForm_p2.imgxo_out_crop.h,
    tForm_p2.imgxo_out_size.w, tForm_p2.imgxo_out_size.h,
    tForm_p2.pq_dip_out_size.w, tForm_p2.pq_dip_out_size.h);
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::dumpSatOutput(std::string bufName,
    SAT_DIGITAL_ZOOM_OUTPUT *pSatOutput) {
  MY_LOGD("%s sensorId(%d), outDstImgxoClip: (%f, %f), (%f, %f), "
    "outSrcImageClip: (%f, %f), (%f, %f), outDstImageClip: (%f, %f), (%f, %f), "
    "outDstZoomROI: (%f, %f), (%f, %f), seamless(%d), AfDist(%f), "
    "AfStatus(%d), ISO(%d), AeLuxValue(%d), laserDistance(%f)",
    bufName.c_str(), pSatOutput->sensorId,
    pSatOutput->outDstImgxoClip.x, pSatOutput->outDstImgxoClip.y,
    pSatOutput->outDstImgxoClip.w, pSatOutput->outDstImgxoClip.h,
    pSatOutput->outSrcImageClip.x, pSatOutput->outSrcImageClip.y,
    pSatOutput->outSrcImageClip.w, pSatOutput->outSrcImageClip.h,
    pSatOutput->outDstImageClip.x, pSatOutput->outDstImageClip.y,
    pSatOutput->outDstImageClip.w, pSatOutput->outDstImageClip.h,
    pSatOutput->outDstZoomROI.x, pSatOutput->outDstZoomROI.y,
    pSatOutput->outDstZoomROI.w, pSatOutput->outDstZoomROI.h,
    pSatOutput->iAppliedSeamlessMode, pSatOutput->fFocusingDistance,
    pSatOutput->nFocusingStatus, pSatOutput->nISO, pSatOutput->nLightValue,
    pSatOutput->fLaserDistance);
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::prepareWarpMap(
    SAT_RESULT_INFO_STRUCT_PRE_TPI satResultInfo, RequestPtr &pRequest) {
  auto pSatOutput1 = satResultInfo.pDigitalZoomOutput->pOutMain1;
  auto pSatOutput2 = satResultInfo.pDigitalZoomOutput->pOutMain2;

  convertSatRectToMRect(pSatOutput1->outSrcImageClip,
                pRequest->mOBufferMain1_Info.mOSrcImageClip);
  convertSatRectToMRect(pSatOutput1->outDstImageClip,
                pRequest->mOBufferMain1_Info.mODstImageClip);
  convertSatRectToMRect(pSatOutput1->outDstZoomROI,
                pRequest->mOBufferMain1_Info.mODstZoomROI);

  convertSatRectToMRect(pSatOutput2->outSrcImageClip,
                pRequest->mOBufferMain2_Info.mOSrcImageClip);
  convertSatRectToMRect(pSatOutput2->outDstImageClip,
                pRequest->mOBufferMain2_Info.mODstImageClip);
  convertSatRectToMRect(pSatOutput2->outDstZoomROI,
                pRequest->mOBufferMain2_Info.mODstZoomROI);

  SAT_RESULT__WARPING_PARAMS satWarpParams;
  auto *warp = pRequest->mOBufferWarp1->acquire();

  // w/o EIS: provide WPE grid for both Main and Ext image streams
  SAT_QUERY_IMAGE_STREAM_IDENTIFIER satImgStreamIdentifier;
  satImgStreamIdentifier.is_Ext = false;
  mpMTKSat->SatFeatureCtrl(SAT_FEATURE_GET_PARAMS_FOR_WARPING,
      &satImgStreamIdentifier, &satWarpParams);

  // Due to 4 pixel align, if warp map is 2 * 2, the size will be aligned
  // to 2 * 4
  auto warpAlignCol = satWarpParams.gridContainer_numColumns;
  auto warpAlignRow = satWarpParams.gridContainer_numRows;
  auto warpAlignSize = warpAlignCol * warpAlignRow;
  auto pWarpPlane0 = reinterpret_cast<int*>(warp->getBufVA(0));
  auto pWarpPlane1 = reinterpret_cast<int*>(warp->getBufVA(1));
  memcpy(pWarpPlane0, satWarpParams.grid_X_RowMajor,
      sizeof(int) * warpAlignSize);
  memcpy(pWarpPlane1, satWarpParams.grid_Y_RowMajor,
      sizeof(int) * warpAlignSize);

  auto &main_info = pRequest->mOBufferMain1_Info;
  auto &warp_info = pRequest->mOBufferWarp1_Info;
  warp_info.mOSrcImageClip.s = main_info.mOSrcImageClip.s;
  warp_info.mODstImageClip.p.x = main_info.mODstImageClip.p.x;
  warp_info.mODstImageClip.p.y = main_info.mODstImageClip.p.y;
  warp_info.mODstImageClip.s = main_info.mODstImageClip.s;

  auto wWidth = warp->getImgSize().w;
  auto wHeight = warp->getImgSize().h;
  std::string outWarpGridX = "", outWarpGridY = "";
  for (auto i = 0; i < warpAlignSize; i++) {
    outWarpGridX +=
        std::to_string(satWarpParams.grid_X_RowMajor[i] / 32) + " ";
    outWarpGridY +=
        std::to_string(satWarpParams.grid_Y_RowMajor[i] / 32) + " ";
  }
  MY_LOGD("warp map size(%d, %d), aligned warp map size(%d, %d), "
      "gridX: %s, gridY: %s, is_GridForBackwardWarping(%d), "
      "grid_numColumns(%d), grid_numRows(%d), "
      "grid_ToAlignCorners(%d), grid_isNormalized(%d)",
      wWidth, wHeight, warpAlignCol, warpAlignRow,
      outWarpGridX.c_str(), outWarpGridY.c_str(),
      satWarpParams.is_GridForBackwardWarping,
      satWarpParams.grid_numColumns, satWarpParams.grid_numRows,
      satWarpParams.grid_ToAlignCorners, satWarpParams.grid_isNormalized);
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::prepareEisParams(RequestPtr &pRequest) {
  for (auto i = 0; i < MAX_NUM_CAMERAS; i++) {
    auto initParams = mpSatToEisInitParams->satToEis_realtimeParams[i];
    auto rotationMat = initParams.rotationMat_ForColumnMajorVectors;
    auto translation = initParams.translationOnInput_Pixels_XY;
    MY_LOGD_IF(mLoglevel > 2, "initParams cam(%d), validity(%d), "
      "sensorID_Source(%d), sensorID_Target(%d), "
      "wpe_input_size(%f, %f), wpe_output_size(%f, %f), "
      "rotation(%s), translation(%s), need_stabilization(%d)",
      i, initParams.validity, initParams.sensorID_Source,
      initParams.sensorID_Target,
      initParams.imageTransformationSeries_Preview.wpe_input_size.w,
      initParams.imageTransformationSeries_Preview.wpe_input_size.h,
      initParams.imageTransformationSeries_Recording.wpe_output_size.w,
      initParams.imageTransformationSeries_Recording.wpe_output_size.h,
      arrayToStr(rotationMat, 9).c_str(),
      arrayToStr(translation, 2).c_str(),
      initParams.need_stabilization);
  }
  SAT_TO_EIS__REALTIME_PARAMS satToEisRealParams;
  mpMTKSat->SatFeatureCtrl(SAT_FEATURE_GET_PARAMS_TO_EIS, NULL,
      &satToEisRealParams);

  auto realParams = satToEisRealParams;
  auto *rotationMat = realParams.rotationMat_ForColumnMajorVectors;
  auto *translation = realParams.translationOnInput_Pixels_XY;
  MY_LOGD("realParams validity(%d), sensorID_Source(%d), sensorID_Target(%d), "
    "wpe_input_size(%f, %f), wpe_output_size(%f, %f), "
    "rotation(%s), translation(%s), need_stabilization(%d)",
    realParams.validity, realParams.sensorID_Source,
    realParams.sensorID_Target,
    realParams.imageTransformationSeries_Preview.wpe_input_size.w,
    realParams.imageTransformationSeries_Preview.wpe_input_size.h,
    realParams.imageTransformationSeries_Recording.wpe_output_size.w,
    realParams.imageTransformationSeries_Recording.wpe_output_size.h,
    arrayToStr(rotationMat, 9).c_str(),
    arrayToStr(translation, 2).c_str(),
    realParams.need_stabilization);

  if (!pRequest->mTPIReqInfo) {
    CAM_ULOGM_ASSERT(false, "fail to get TPIReqInfo!");
  } else {
    auto &satToEisData = pRequest->mTPIReqInfo->mSatToEisData;
    satToEisData = std::make_shared<NSCam::NSPipelinePlugin::SATToEISData>();
    if (!mIsEisInitPassed) {
      satToEisData->initParams = mpSatToEisInitParams;
      mIsEisInitPassed = true;
    }
    satToEisData->realtimeParams = satToEisRealParams;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
IImageBuffer* MTK_SAT_Plugin::acquire(const BufferHandle::Ptr& handle) {
  return handle != nullptr ? handle->acquire() : nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::release(const BufferHandle::Ptr& handle) {
  if (handle != nullptr) {
    handle->release();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
IMetadata* MTK_SAT_Plugin::acquire(const MetadataHandle::Ptr& handle) {
  return handle != nullptr ? handle->acquire() : nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::release(const MetadataHandle::Ptr& handle) {
  if (handle != nullptr) {
    handle->release();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void MTK_SAT_Plugin::prepareCropAndResizeInfo(MUINT32 sensorId,
    JoinImageInfo bufferInfo, MSize imgBufSize,
    SAT_SENSOR_ISP_TFORM &sensorIspTForm) {
  auto halMeta = mHalMetaMap.at(sensorId);
  MINT32 sensorMode = 0;
  if (!tryGetMetadata(halMeta, MTK_P1NODE_SENSOR_MODE, sensorMode)) {
    if (halMeta == nullptr) {
      MY_LOGE("fail to get halMeta!");
    }
    MY_LOGE("fail to get sensor mode from halMeta!");
  }

  auto &sensorTForm = sensorIspTForm.sensor;
  sensorTForm.full_size.w = mSensorInfoMap.at(sensorId).mPixelArraySize.w;
  sensorTForm.full_size.h = mSensorInfoMap.at(sensorId).mPixelArraySize.h;

  NSCam::IHalSensor *pHalSensor = m_pHalSensorList->createSensor("MTKSAT", 1,
      reinterpret_cast<MUINT const*>(&sensorId));
  auto sensorDev = m_pHalSensorList->querySensorDevIdx(sensorId);
  if (pHalSensor) {
    SensorCropWinInfo cropInfo;
    auto err = pHalSensor->sendCommand(sensorDev,
                            NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
                            (MUINTPTR)&sensorMode, (MUINTPTR)&cropInfo,
                            0);
    if (err) {
      MY_LOGE("fail to get crop_win_info from halSensor");
    } else {
      sensorTForm.full_size.w = cropInfo.full_w;
      sensorTForm.full_size.h = cropInfo.full_h;
      sensorTForm.analog_crop.x = cropInfo.x0_offset;
      sensorTForm.analog_crop.y = cropInfo.y0_offset;
      sensorTForm.analog_crop.w = cropInfo.w0_size;
      sensorTForm.analog_crop.h = cropInfo.h0_size;
      sensorTForm.binned_size.w = cropInfo.scale_w;
      sensorTForm.binned_size.h = cropInfo.scale_h;
      sensorTForm.digital_crop.x = cropInfo.x1_offset;
      sensorTForm.digital_crop.y = cropInfo.y1_offset;
      sensorTForm.digital_crop.w = cropInfo.w1_size;
      sensorTForm.digital_crop.h = cropInfo.h1_size;

      auto &p1TForm = sensorIspTForm.isp_p1;
      // TODO(MTK): p1TForm.tg_grab
      p1TForm.p1_out_crop.x = bufferInfo.mISensorClip.p.x;
      p1TForm.p1_out_crop.y = bufferInfo.mISensorClip.p.y;
      p1TForm.p1_out_crop.w = bufferInfo.mISensorClip.s.w;
      p1TForm.p1_out_crop.h = bufferInfo.mISensorClip.s.h;
      p1TForm.p1_out_size.w = imgBufSize.w;
      p1TForm.p1_out_size.h = imgBufSize.h;

      auto &p2TForm = sensorIspTForm.isp_p2;
      p2TForm.imgxo_out_crop.x = 0;
      p2TForm.imgxo_out_crop.y = 0;
      p2TForm.imgxo_out_crop.w = 0;
      p2TForm.imgxo_out_crop.h = 0;
      p2TForm.imgxo_out_size.w = mScaledDisplaySize.w;
      p2TForm.imgxo_out_size.h = mScaledDisplaySize.h;
      p2TForm.pq_dip_out_size.w = mDisplaySize.w;
      p2TForm.pq_dip_out_size.h = mDisplaySize.h;
    }
    pHalSensor = nullptr;
  } else {
    MY_LOGE("fail to create halSensor");
  }
}
