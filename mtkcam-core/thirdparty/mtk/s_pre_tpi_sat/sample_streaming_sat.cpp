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
#define LOG_TAG "mtkcam/TPI_S_SAT"
//
#include <unordered_map>
#include <algorithm>
#include <utility>
#include <memory>
#include <vector>
#include <string>
#include <queue>
//
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"
#include "mtkcam-interfaces/utils/hw/IGenericContainer.h"  // for data share
#include "mtkcam-interfaces/utils/hw/IFDContainer.h"  // for fd data share
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-core/thirdparty/core/PreviewQualityChecker.h"
#include "mtkcam-core/thirdparty/mtk/MtkFovAlignStreamingData.h"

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

using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::MERROR;
using NSCam::MRect;
using NSCam::MRectF;
using NSCam::MSize;
using NSCam::MPoint;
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
using NSCam::Utils::SensorData;
using NSCam::Utils::SensorProvider;
using NSCam::Utils::eSensorType;
//
using NSCam::EImageFormat;
using NSCam::eImgFmt_NV12;
using NSCam::eImgFmt_NV21;
using NSCam::eImgFmt_YUY2;
using NSCam::eImgFmt_YV12;
using NSCam::eImgFmt_UNKNOWN;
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
class S_SAT_Plugin : public TPI_UT_BASE {
 public:
  typedef JoinPlugin::Property Property;
  typedef JoinPlugin::Selection Selection;
  typedef JoinPlugin::Request::Ptr RequestPtr;
  typedef JoinPlugin::RequestCallback::Ptr RequestCallbackPtr;

  struct SensorParams {
    // static sensor information.
    NSCam::NSPipelinePlugin::JoinSensorInfo const* staticParams = nullptr;
    MINT32 ISO = 0;
    MINT32 EV = 0;
    MINT64 Exposure = 0;
    MUINT8 AfStatus = 0;
    MFLOAT AfDistance = 0;
  };

  struct FrameData {
    MRect AfROI;
    MRect cropRegion;
    MINT64 timestamp = 0;
    SensorMap<SensorParams> sensorParams;
    void reset() {
      AfROI = MRect();
      cropRegion = MRect();
      sensorParams.clear();
    }
  };

  struct AppResultMeta {
    uint32_t masterId = 0;
  };

  struct overrideMeta {
    bool isZoomSettingsOverride = false;
  };

  class QData {
   public:
    BufferHandle::Ptr mInputHandle = nullptr;
    IImageBuffer* mInputBuffer = nullptr;
    MRectF mInputCrop;
    MRectF mTargetCrop;
    bool mChangeRoi = false;
    QData() {}
    QData(
          const BufferHandle::Ptr &handle,
          IImageBuffer *buf,
          const MRectF &inputCrop,
          const MRectF &targetCrop,
          bool changeRoi)
    : mInputHandle(handle)
    , mInputBuffer(buf)
    , mInputCrop(inputCrop)
    , mTargetCrop(targetCrop)
    , mChangeRoi(changeRoi)
    {}
    MVOID releaseInput() {
      release(mInputHandle);
      mInputBuffer = nullptr;
      mInputHandle = nullptr;
    }
  };

 public:
  S_SAT_Plugin();
  ~S_SAT_Plugin();
  const Property& property();
  void init();
  bool negotiate(Selection& sel);
  bool process(RequestPtr pRequest, RequestCallbackPtr pCallback);
  void abort(std::vector<RequestPtr>& pRequests);
  void uninit();

 private:
  void sortSensorByFov();
  bool configSelection(Selection& sel);
  bool getP1Setting(Selection &sel);
  bool getP2Setting(Selection &sel);
  bool parseAppResultMap(RequestPtr pRequest);
  bool prepareData(RequestPtr const& pRequest, int32_t realMasterId,
                   FrameData& data);
  void drawCamId(MUINT32 const& camID, IImageBuffer* out);

  bool enableSensorProviderGyro();
  bool disableSensorProviderGyro();
  void updateOisControl(RequestPtr pRequest);
  eSensorType mapOisType(MUINT32 sensorId);
  bool enableSensorProviderOis(eSensorType oisSensorType);
  bool disableSensorProviderOis(eSensorType oisSensorType);
  bool dumpSensorInfo();
  void clearQueue();
  void setAdditionalAppMeta(AppResultMeta const& resultData,
                            IMetadata* pAppMetaOut);
  void doZoomOverride(RequestPtr pRequest);
  MRectF applyViewRatio(const MRectF& src,
                        const MSize& size) const;
  void setZoomOverrideMeta(overrideMeta const& data,
                            RequestPtr pRequest,
                            ZoomOverrideP2Need &zoInfo);

  //
  void moveDstRoi(const QData &inData, JoinImageInfo &outInfo);
  void printLog(
                const QData &data,
                IImageBuffer *out,
                const MRectF &outCrop,
                const char* str);

 private:
  static IImageBuffer* acquire(const BufferHandle::Ptr &handle);
  static void release(const BufferHandle::Ptr &handle);
  static IMetadata* acquire(const MetadataHandle::Ptr &handle);
  static void release(const MetadataHandle::Ptr &handle);

 private:
  bool mOisEnable = false;
  bool isInline = false;
  //
  std::vector<MUINT32> mAllSensorIDs;
  std::vector<MUINT32> mvSortSensorList;
  MSize mCfgMaxOutSize;
  std::vector<MUINT32> mvLatestStreamSensorList;
  SensorMap<int32_t> mSensorFovRankMap;
  JoinSensorInfoMap mSensorInfoMap;
  Property mProp;
  std::shared_ptr<NSCam::Utils::SensorProvider> mpSensorProvider = nullptr;
  std::shared_ptr<IFDContainer> mfdReader;
  // generic container: used to store 3rd party data for other module.
  template<class DataT>
  using ContainerT = NSCam::IGenericContainer<std::shared_ptr<DataT>>;
  std::shared_ptr<ContainerT<NSCam::v3::MtkFovAlignStreamingData>::Writer>
                    mp3rdDataWriter = nullptr;

  // request time
  SensorMap<IMetadata*> mAppResultMap;

  // debug
  int32_t mLoglevel = 0;
  int32_t mShowCam = 0;

  // for FCT
  bool mForceMasterSwitch = false;

  // Zoom Override
  std::shared_ptr<IZoomOverrideMgr> mpZoomOverrideMgr;
  MSize mInSize;
  std::shared_ptr<ZoomOverrideP2Need> mpZOInfo;
  bool mIsDoZoomOverride = false;
  bool mIsOverrideTargetODstZoomROI = false;
  bool mIsOverrideTargetISrcZoomROI = false;
  // ZoomOverrideCropLatest mZOInfo;
};

REGISTER_PLUGIN_PROVIDER(Join, S_SAT_Plugin);

/******************************************************************************
 *
 ******************************************************************************/
S_SAT_Plugin::S_SAT_Plugin(): TPI_UT_BASE("S_PRETPI_SAT") {
  CAM_ULOGM_APILIFE();
  mLoglevel = Properties::property_get_int32(
                "vendor.debug.tpi.s.sat.loglevel", 0);
  mShowCam = Properties::property_get_int32(
                "vendor.debug.tpi.s.sat.mShowCam", 0);
  mProp.mName = "S_PRETPI_SAT";
  mProp.mFeatures = NSCam::NSPipelinePlugin::MTK_FEATURE_SATEIS;

  int32_t stereoMode = StereoSettingProvider::getStereoFeatureMode();
  bool expectCtrl =
          Properties::property_get_bool("vendor.debug.tpi.s.sat", true);
  MY_LOGD("expectCtrl(%d)", expectCtrl);
  bool runCtrl = expectCtrl &&
                (stereoMode & NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM);
  mProp.mInitRun = runCtrl;
  mProp.mTPIMode = PRE_TPI;
  mProp.mIsNeedScale = MTRUE;
  mProp.mIsAccessImg = MFALSE;

  mpZoomOverrideMgr = IZoomOverrideMgr::getInstance();
  bool mIsOverrideTargetODstZoomROI = true;
  bool mIsOverrideTargetISrcZoomROI = false;

  mForceMasterSwitch = Properties::property_get_bool(
      "vendor.debug.tpi.s.sat.force.switch_master", false);

  MY_LOGI("%s: feature(%" PRIu64 ") initRun(%d) TPIMode(%d) StreamSet(%" PRIu64
          ") imgFmt(%d) loglevel(%d), forceMasterSwitch(%d)",
          mProp.mName, mProp.mFeatures, mProp.mInitRun, mProp.mTPIMode,
          mProp.mStreamSet, mProp.mImgFormat, mLoglevel, mForceMasterSwitch);
}

/******************************************************************************
 *
 ******************************************************************************/
S_SAT_Plugin::~S_SAT_Plugin() {
  MY_LOGD("destructor");
}

/******************************************************************************
 *
 ******************************************************************************/
const S_SAT_Plugin::Property& S_SAT_Plugin::property() {
  return mProp;
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::negotiate(Selection& sel) {
  CAM_ULOGM_APILIFE();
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
void S_SAT_Plugin::init() {
  CAM_ULOGM_APILIFE();
  // fd data reader
  mfdReader = IFDContainer::createInstance(
                  LOG_TAG,
                  IFDContainer::eFDContainer_Opt_Read);
  if (!mfdReader.get()) {
    MY_LOGE("failed to create instance, can not get fdContainer");
  }
  enableSensorProviderGyro();
  // write data to generic container
  if (mp3rdDataWriter) {
    auto data = std::make_shared<NSCam::v3::MtkFovAlignStreamingData>(
                  NSCam::v3::MtkFovAlignStreamingData {
                    .masterId = mAllSensorIDs[0],
                    .slaveId = mAllSensorIDs[1]});

    MY_LOGD_IF(mLoglevel, "push data");
    mp3rdDataWriter->push_back(data);
  }
  MY_LOGI("%s init done", mProp.mName);
}

/******************************************************************************
 *
 ******************************************************************************/
void S_SAT_Plugin::abort(std::vector<RequestPtr>& pRequests) {
  for (auto req : pRequests) {
    MY_LOGD("%s req %d", mProp.mName, req->mRequestNo);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void S_SAT_Plugin::uninit() {
  CAM_ULOGM_APILIFE();
  disableSensorProviderGyro();
  MY_LOGI("done");
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::parseAppResultMap(RequestPtr pRequest) {
  CAM_ULOGM_APILIFE();
  mAppResultMap.clear();
  //
  auto sensorMain1 = pRequest->mIBufferMain1_Info.mISensorID;
  auto sensorMain2 = pRequest->mIBufferMain2_Info.mISensorID;
  IMetadata* pP1DynMeta1 = acquire(pRequest->mIMetadataDynamic1);
  IMetadata* pP1DynMeta2 = acquire(pRequest->mIMetadataDynamic2);

  bool needReverse = (pRequest->mMasterID == sensorMain1) ? false : true;
  // 2 streaming
  if (pP1DynMeta1 && pP1DynMeta2) {
    mAppResultMap.emplace(sensorMain1, needReverse ? pP1DynMeta2 : pP1DynMeta1);
    mAppResultMap.emplace(sensorMain2, needReverse ? pP1DynMeta1 : pP1DynMeta2);
  } else if (pP1DynMeta1) {
    mAppResultMap.emplace(sensorMain1, pP1DynMeta1);
  } else if (pP1DynMeta2) {
    mAppResultMap.emplace(sensorMain2, pP1DynMeta2);
  } else {
    MY_LOGW("null app result meta for all sensors.");
  }

  MY_LOGD_IF(mLoglevel, "needReverse(%d), sensorMain1(%d), sensorMain2(%d), "
            "P1DynMeta1:%p, P1DynMeta2:%p",
            needReverse, sensorMain1, sensorMain2, pP1DynMeta1, pP1DynMeta2);

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::process(RequestPtr pRequest,
                           RequestCallbackPtr /* pCallback */) {
  CAM_ULOGM_APILIFE();


  FrameData frameData;
  IImageBuffer* inMain1 = nullptr, *inMain2 = nullptr;
  IImageBuffer* disp = nullptr, *rec = nullptr;

  IMetadata* mAppMeta = acquire(pRequest->mIMetadataApp);
  MRectF const& srcROI = pRequest->mIBufferMain1_Info.mISrcZoomROI;
  MBOOL cropValid = (srcROI.s.w > 0 && srcROI.s.h > 0 &&
                     srcROI.p.x >= 0.0f && srcROI.p.y >= 0.0f);
  if (!cropValid) {
    MY_LOGW("src zoom ROI is invalid !! (%f,%f, %fx%f)",
            srcROI.p.x, srcROI.p.y, srcROI.s.w, srcROI.s.h);
  }

  MY_LOGD_IF(mLoglevel >= 1 && pRequest.get() != nullptr,
    "inBufMain1:%p, inBufMain2:%p, inBufScale1:%p, inBufScale2:%p, "
    "inBufExt1:%p, inBufExt2:%p, outBufMain1:%p, outBufMain2:%p, "
    "inAppMeta:%p, inHal1:%p, inHal2:%p, P1Dyn1:%p, P1Dyn2:%p, "
    "outMetaApp:%p, outMetaHal:%p",
    pRequest->mIBufferMain1.get(), pRequest->mIBufferMain2.get(),
    pRequest->mIBufferScale1.get(), pRequest->mIBufferScale2.get(),
    pRequest->mIBufferExt1.get(), pRequest->mIBufferExt2.get(),
    pRequest->mOBufferMain1.get(), pRequest->mOBufferMain2.get(),
    pRequest->mIMetadataApp.get(),
    pRequest->mIMetadataHal1.get(), pRequest->mIMetadataHal2.get(),
    pRequest->mIMetadataDynamic1.get(), pRequest->mIMetadataDynamic2.get(),
    pRequest->mOMetadataApp.get(), pRequest->mOMetadataHal.get());

  bool ret = true;
  uint32_t masterId = static_cast<MUINT32>(pRequest->mMasterID);
  MSize masterSize, masterExtSize, in1Size, in2Size;
  IImageBuffer *in = nullptr, *out, *in1, *in2;
  in1 = in2 = nullptr;

  auto sensorMain1 = pRequest->mIBufferMain1_Info.mISensorID;
  auto sensorMain2 = pRequest->mIBufferMain2_Info.mISensorID;

  if (pRequest->mIBufferMain1) {
    in1 = pRequest->mIBufferMain1->acquire();
    in1Size = in1->getImgSize();
    auto sensorId = pRequest->mIBufferMain1_Info.mISensorID;
    MY_LOGD_IF(mLoglevel, "Cam%d: IN1 size (%d,%d)",
               sensorId, in1Size.w, in1Size.h);
  }

  if (pRequest->mIBufferMain2) {
    in2 = pRequest->mIBufferMain2->acquire();
    in2Size = in2->getImgSize();
    auto sensorId = pRequest->mIBufferMain2_Info.mISensorID;
    MY_LOGD_IF(mLoglevel, "Cam%d: IN2 size (%d,%d)",
               sensorId, in2Size.w, in2Size.h);
    if (mForceMasterSwitch && (pRequest->mRequestNo % 2)) {
      auto originMaster = masterId;
      masterId = (originMaster == sensorMain1) ? sensorMain2 : sensorMain1;
      MY_LOGD_IF(mLoglevel >= 1, "req%d: main1(%d), main2(%d), "
          "force to switch master from (%d) to master(%d)",
          pRequest->mRequestNo, sensorMain1, sensorMain2, originMaster,
          masterId);
    }
  }

  // find master sensor & master size
  auto srcImageID = NSCam::NSPipelinePlugin::eJoinImageID_DEFAULT;
  IMetadata const* pHalMeta1 = acquire(pRequest->mIMetadataHal1);
  IMetadata const* pHalMeta2 = acquire(pRequest->mIMetadataHal2);

  // check whether HalMeta1 is the metadata of master sensor
  auto& checker = NSCam::thirdparty::PreviewQualityChecker::getInstance();
  bool needReverse = (pRequest->mMasterID == sensorMain1) ? false : true;
  bool valid_in1 = checker.isValidAE(sensorMain1,
                                     needReverse ? pHalMeta2 : pHalMeta1);
  bool valid_in2 = checker.isValidAE(sensorMain2,
                                     needReverse ? pHalMeta1 : pHalMeta2);
  MY_LOGW_IF(mLoglevel >= 1,
             "req%d: mw master(%d), sensorMain1(%d), sensorMain2(%d), "
             "valid_in1(%d), valid_in2(%d)",
             pRequest->mRequestNo, masterId, sensorMain1, sensorMain2,
             valid_in1, valid_in2);

  // retrieve metadata to corresponding sensor
  parseAppResultMap(pRequest);
  if (sensorMain1 != -1 && sensorMain2 != -1) {
    if (pRequest->mMasterID == sensorMain1 && !valid_in1) {
      masterId = sensorMain2;
      MY_LOGW("req%d: invalid request master(%d), reset master to cam(%d)",
              pRequest->mRequestNo, pRequest->mMasterID, masterId);
    }
    if (pRequest->mMasterID == sensorMain2 && !valid_in2) {
      masterId = sensorMain1;
      MY_LOGW("req%d: invalid request master(%d), reset master to cam(%d)",
              pRequest->mRequestNo, pRequest->mMasterID, masterId);
    }
  } else {
    MY_LOGD("req%d: keep request masterId=%d",
            pRequest->mRequestNo, pRequest->mMasterID);
  }
  if (in1 != nullptr && masterId == sensorMain1) {
    masterSize = in1->getImgSize();
    srcImageID = eJoinImageID_MAIN1;
    in = in1;
    if (pRequest->mIBufferExt1) {
      masterExtSize = pRequest->mIBufferExt1->acquire()->getImgSize();
    }
    MY_LOGW_IF(mLoglevel >= 1,
               "req%d: set in = main1(%d) in", pRequest->mRequestNo, masterId);
  }
  if (in2 != nullptr && masterId == sensorMain2) {
    masterSize = in2->getImgSize();
    srcImageID = eJoinImageID_MAIN2;
    in = in2;
    if (pRequest->mIBufferExt2) {
      masterExtSize = pRequest->mIBufferExt2->acquire()->getImgSize();
    }
    MY_LOGW("req%d: set in = main2(%d) in", pRequest->mRequestNo, masterId);
  }
  if (in && pRequest->mOBufferMain1) {
    MY_LOGD_IF(mLoglevel,
              "ReqNo:%d, selected master(%d)", pRequest->mRequestNo, masterId);

    // necessary data for SAT, use selected masterId
    if (!prepareData(pRequest, masterId, frameData)) {
      // MY_LOGW("req%d: prepare frame data fail.", pRequest->mRequestNo);
    }

    auto inSize = in->getImgSize();
    MY_LOGD_IF(mLoglevel, "IN/OUT size (%d,%d)", inSize.w, inSize.h);
    MY_LOGD_IF(mLoglevel, "Master size (%d,%d)", masterSize.w, masterSize.h);

    // update selected master to app result
    AppResultMeta resultData {
      .masterId = masterId,
    };
    IMetadata* pAppMetaOut = acquire(pRequest->mOMetadataApp);
    setAdditionalAppMeta(resultData, pAppMetaOut);
    //
    pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = true;
    pRequest->mOBufferMain1_Info.mOSrcImageID = srcImageID;

    mInSize = inSize;
    doZoomOverride(pRequest);
    // When switch sensor, must specify SrcImgClip/DstImgClip
    // Source is master sensor buffer size
    // Dest must be selected sensor buffer size

    // (todo) check output crop
    MRect crop;
    crop.s = masterSize;
    pRequest->mOBufferMain1_Info.mOSrcImageClip = crop;
    pRequest->mOBufferMain1_Info.mODstImageClip.s = inSize;
    drawCamId(masterId, pRequest->mOBufferMain1->acquire());

    MUINT slaveId = (MUINT32)-1;
    for (auto const& id : mAllSensorIDs) {
      if (id != masterId) {
        slaveId = id;
        break;
      }
    }
    auto& masterSensorParam = frameData.sensorParams[masterId];
    // call back data to policy
    if (mp3rdDataWriter) {
      auto data = std::make_shared<NSCam::v3::MtkFovAlignStreamingData>(
                    NSCam::v3::MtkFovAlignStreamingData {
                        .masterId = masterId,
                        .slaveId = slaveId,
                        .mFocusROI = frameData.AfROI,
                        .mExposureTime = masterSensorParam.Exposure,
                        .mFocusStatus = masterSensorParam.AfStatus,
                        .mFocusDistance = masterSensorParam.AfDistance,
                        .mISO = masterSensorParam.ISO});
      MY_LOGD_IF(mLoglevel >= 2, "req%d: writer update", pRequest->mRequestNo);
      mp3rdDataWriter->push_back(data);
    }

    // if have record buffer, use ext
    if (pRequest->mOBufferMain2) {
      MY_LOGD_IF(mLoglevel, "OUT YUV2 exists means record buffer exist");
      out = in;
      if (srcImageID == eJoinImageID_MAIN1 && pRequest->mIBufferExt1) {
        srcImageID = eJoinImageID_EXT1;
        out = pRequest->mIBufferExt1->acquire();
        masterSize = masterExtSize;
      } else if (srcImageID == eJoinImageID_MAIN2 && pRequest->mIBufferExt2) {
        srcImageID = eJoinImageID_EXT2;
        out = pRequest->mIBufferExt2->acquire();
        masterSize = masterExtSize;
      } else {
        MY_LOGW_IF(mLoglevel >= 1, "didn't have ext buffer for record");
      }
      auto recordSize = out->getImgSize();

      MRect crop;
      crop.s = masterSize;
      pRequest->mOBufferMain2_Info.mOSrcImageClip = crop;
      pRequest->mOBufferMain2_Info.mODstImageClip.s = recordSize;

      pRequest->mOBufferMain2_Info.mOUseSrcImageBuffer = true;
      pRequest->mOBufferMain2_Info.mOSrcImageID = srcImageID;
      drawCamId(masterId, pRequest->mOBufferMain2->acquire());
    }
  } else {
    MY_LOGD_IF(mLoglevel, "bypass due to no output buffer");
    ret = false;
  }
  MY_LOGD_IF(mLoglevel, "(ret=%d) -", ret);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::prepareData(RequestPtr const& pRequest,
                               int32_t realMasterId,
                               FrameData& data) {
  IMetadata* appControl = acquire(pRequest->mIMetadataApp);
  if (realMasterId < 0) {
    MY_LOGE("invalid master cam(%d)", realMasterId);
    return false;
  }

  // get primary app ret
  auto iter = mAppResultMap.find(realMasterId);
  if (iter == mAppResultMap.end()) {
    MY_LOGE("cannot find master cam(%d)", realMasterId);
    return false;
  }
  if (!iter->second) {
    MY_LOGE("null app result meta for cam(%d)", realMasterId);
    return false;
  }

  auto const& primaryRetMeta = iter->second;
  // get APP crop region from appControl.
  if (!tryGetMetadata<MRect>(appControl,
                             MTK_SCALER_CROP_REGION,
                             data.cropRegion)) {
    MY_LOGE("can not get cropRegion from mAppMeta");
  } else {
    MY_LOGD_IF(mLoglevel > 2, "data.cropRegion(%d,%d, %dx%d)",
            data.cropRegion.p.x, data.cropRegion.p.y,
            data.cropRegion.s.w, data.cropRegion.s.h);
  }

  // prepareData
  // P2 scalar crop
  // get active domain zoom crop for P2 from halMeta
  MRect activeCropRegion;
  if (!tryGetMetadata<MRect>(primaryRetMeta,
                             MTK_SENSOR_ACTIVE_SCALER_CROP_REGION,
                             data.cropRegion)) {
    MY_LOGE_IF(mLoglevel >= 1, "can not get sensor's active crop region");
  } else {
    MY_LOGD_IF(mLoglevel > 2,
        "activeCropRegion(%d,%d, %dx%d)",
        activeCropRegion.p.x, activeCropRegion.p.y,
        activeCropRegion.s.w, activeCropRegion.s.h);
  }

  // get frame timeStamp
  IMetadata *pHalMeta1 = acquire(pRequest->mIMetadataHal1);
  if (!tryGetMetadata<MINT64>(pHalMeta1,
                              MTK_P1NODE_FRAME_START_TIMESTAMP,
                              data.timestamp)) {
    MY_LOGE("can not get timestamp from halmeta1");
  } else {
    MY_LOGD_IF(mLoglevel > 2, "data.timestamp(%lld)", data.timestamp);
  }

  // get AfROI
  MINT32 afTopLeftX     = 0, afTopLeftY     = 0;
  MINT32 afBottomRightX = 0, afBottomRightY = 0;
  MINT32 afROINum       = 0, afROITagStart  = 0;
  if (primaryRetMeta != nullptr) {
    IMetadata::IEntry entry = primaryRetMeta->entryFor(MTK_3A_FEATURE_AF_ROI);
    if (!entry.isEmpty()) {
      afROINum = entry.itemAt(1, NSCam::Type2Type<MINT32>());
      // Special rule to map to 3A metadata tag order
      afROITagStart = (afROINum - 1) * 5 + 2;
      afTopLeftX =
          entry.itemAt(afROITagStart + 0, NSCam::Type2Type<MINT32>());
      afTopLeftY =
          entry.itemAt(afROITagStart + 1, NSCam::Type2Type<MINT32>());
      afBottomRightX =
          entry.itemAt(afROITagStart + 2, NSCam::Type2Type<MINT32>());
      afBottomRightY =
          entry.itemAt(afROITagStart + 3, NSCam::Type2Type<MINT32>());
      MY_LOGD_IF(mLoglevel > 2,
          "MTK_3A_FEATURE_AF_ROI: %d %d,(L/T/R/B): %d %d %d %d",
          afROINum, afROITagStart,
          afTopLeftX , afTopLeftY, afBottomRightX, afBottomRightY);

      data.AfROI.p.x = afTopLeftX;
      data.AfROI.p.y = afTopLeftY;
      data.AfROI.s.w = afBottomRightX - afTopLeftX;
      data.AfROI.s.h = afBottomRightY - afTopLeftY;

      MY_LOGD_IF(mLoglevel > 2,
          "data.AfROI(%d,%d, %dx%d)",
          data.AfROI.p.x, data.AfROI.p.y,
          data.AfROI.s.w, data.AfROI.s.h);
    }
  }

  for (auto const& [sensorId, meta] : mAppResultMap) {
    SensorParams params;
    // get ISO
    if (!tryGetMetadata<MINT32>(
          meta, MTK_SENSOR_SENSITIVITY, params.ISO)) {
      MY_LOGE("cam:%u, get ISO meta failed", sensorId);
    }
    // get EV
    if (!tryGetMetadata<MINT32>(
          meta, MTK_CONTROL_AE_EXPOSURE_COMPENSATION, params.EV)) {
      MY_LOGE("cam:%u, get EV meta failed", sensorId);
    }
    // get exposure time
    if (!tryGetMetadata<MINT64>(
          meta, MTK_SENSOR_EXPOSURE_TIME, params.Exposure)) {
      MY_LOGE("cam:%u, get Exposure meta failed", sensorId);
    }
    // get Focus status
    if (!tryGetMetadata<MUINT8>(
          meta, MTK_CONTROL_AF_STATE, params.AfStatus)) {
      MY_LOGE("cam:%u, get AfStatus meta failed", sensorId);
    }
    // get AF Distance
    if (!tryGetMetadata<float>(
          meta, MTK_LENS_FOCUS_DISTANCE, params.AfDistance)) {
      MY_LOGE("cam:%u, get AfDistance meta failed", sensorId);
    }

    MY_LOGD_IF(mLoglevel >= 1,
        "cam%d: params.ISO(%d), params.EV(%d), params.Exposure(%ld), "
        "params.AfStatus(%d), params.AfDistance(%f)",
        sensorId, params.ISO, params.EV, params.Exposure,
        params.AfStatus, params.AfDistance);

    data.sensorParams.emplace(sensorId, std::move(params));
  }

  // get gyro
  {
    SensorData sensorData;
    bool gyroRet = mpSensorProvider->getLatestSensorData(
                                        NSCam::Utils::SENSOR_TYPE_GYRO,
                                        sensorData);
    if (gyroRet && sensorData.timestamp) {
      MY_LOGD_IF(mLoglevel > 2,
          "gyro(%f,%f,%f, Ts:%" PRId64 ")",
          sensorData.gyro[0], sensorData.gyro[1], sensorData.gyro[2],
          sensorData.timestamp);
    }
  }

  // get ois data
  if (mOisEnable) {
    auto masterFovRank = mSensorFovRankMap.at(realMasterId);
    auto oisType = mapOisType(realMasterId);
    updateOisControl(pRequest);
    SensorData sensorData;
    bool oisRet = mpSensorProvider->getLatestSensorData(oisType, sensorData);
    if (oisRet && sensorData.timestamp) {
      MY_LOGD_IF(mLoglevel > 2,
          "ois(%f,%f, Ts:%lu)",
          sensorData.ois[0], sensorData.ois[1], sensorData.timestamp);
    } else {
      MY_LOGE("get master sensor(%u) ois data fail, oisRet(%d), timestamp(%lu)",
        realMasterId, oisRet, sensorData.timestamp);
    }
  }

  // get fdInfo by timestamp
  // first in first out fdContainer . get latest form fdData.end()
  auto fdData = mfdReader->queryLock();
  MY_LOGD_IF(mLoglevel > 2, "fdData.size: %zu", fdData.size());
  for (size_t idx = 0; idx < fdData.size(); idx++) {
    if (fdData[idx] != nullptr) {
      MY_LOGD_IF(mLoglevel > 2, "face:%zu,rect:%d,%d,%d,%d",
          idx,
          fdData[idx]->facedata.faces->rect[0],
          fdData[idx]->facedata.faces->rect[1],
          fdData[idx]->facedata.faces->rect[2],
          fdData[idx]->facedata.faces->rect[3]);
      MY_LOGD_IF(mLoglevel > 2, "face rop:%d,rip:%d",
          fdData[idx]->facedata.posInfo->rop_dir,
          fdData[idx]->facedata.posInfo->rip_dir);
      MY_LOGD_IF(mLoglevel > 2, "face count:%d",
          fdData[idx]->facedata.number_of_faces);
    }
  }
  // Note: fdDate must be return after use
  mfdReader->queryUnlock(fdData);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void S_SAT_Plugin::drawCamId(MUINT32 const& camID, IImageBuffer* out) {
  // set final master for sat plugin
  if (mShowCam) {
    drawString(500, 400,
               "SAT Cam:" + std::to_string(static_cast<int>(camID)), out);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
void S_SAT_Plugin::doZoomOverride(RequestPtr pRequest) {
    // 1. if p1 no callback, do callback (no mater p2s overrides or not)
    // 2. check doOverride
    //     1) ZOInfo.isZoomSettingOverride == true
    //            (latest settings override is ZOOM) &&
    //     2) frame number is bigger than this frame &&
    //     3) zoom ratio is ZOOM IN or ZOOM stable

    simpleTransform mSensor2Resized;
    MRectF view;
    IMetadata* pAppMetaIn = acquire(pRequest->mIMetadataApp);

    IMetadata const* pHalMeta1 = acquire(pRequest->mIMetadataHal1);

    uint32_t masterId = static_cast<MUINT32>(pRequest->mMasterID);

    MINT32 reqOverrideStatus = MTK_ZOOM_OVERRIDE_STATUS_NONE;
    IMetadata::getEntry<MINT32>(pHalMeta1,
                                MTK_ZOOM_OVERRIDE_STATUS, reqOverrideStatus);
    // check MTK_ZOOM_OVERRIDE_STATUS
    auto isDoCallbackZoomOverrideTag = (reqOverrideStatus ==
                              MTK_ZOOM_OVERRIDE_STATUS_NONE)? true: false;
    auto curReqNo = pRequest->mMWRequestNo;
    mIsDoZoomOverride = false;
    mpZOInfo = std::make_shared<ZoomOverrideP2Need>(
                ZoomOverrideP2Need {
                .isZoomSettingOverride = false,
                .zoomOverrideMode = ZoomOverrideMode::NONE,
                .requestNo = curReqNo});

    MY_LOGD_IF(mLoglevel, "reqOverrideStatus %d, isCallback %d!",
               reqOverrideStatus, isDoCallbackZoomOverrideTag);
    if (isDoCallbackZoomOverrideTag && mpZOInfo) {
      // get lastest crop
      auto &zoInfo = *mpZOInfo;
      if (mpZoomOverrideMgr) {
        // check if need Override
        // MTK_CONTROL_HAL_ZOOM_RATIO
        MFLOAT reqZoomRatio = 1.0f;
        IMetadata::getEntry<MFLOAT>(pAppMetaIn,
                                    MTK_CONTROL_HAL_ZOOM_RATIO, reqZoomRatio);
        ZoomOverrideRequest ZOMgrInput{.zoomRatio = reqZoomRatio,
                                       .requestNo = curReqNo,
                                       .sensorId = masterId};

        mIsDoZoomOverride =
            mpZoomOverrideMgr->getP2CropSetting(ZOMgrInput, zoInfo);

        MY_LOGD_IF(mLoglevel,
        "isDoZoomOverride %d, en:%d, req(cur:%d, latest:%d, diff: %d)"
        ", zoomRatio %.2f->%.2f!",
                 mIsDoZoomOverride, zoInfo.isZoomSettingOverride,
                 curReqNo, zoInfo.requestNo,
                 zoInfo.requestNo - curReqNo, reqZoomRatio,
                 zoInfo.zoomRatio);
        //  if (mIsDoZoomOverride && mIsOverrideTargetODstZoomROI) {

        if (mIsDoZoomOverride) {
          auto& srcClip = pRequest->mIBufferMain1_Info.mISensorClip;
          MRect orgCrop(MPoint(srcClip.p.x, srcClip.p.y),
                         MSize(srcClip.s.w, srcClip.s.h));
          mSensor2Resized = simpleTransform(orgCrop.p, orgCrop.s, mInSize);
          if (zoInfo.tgCropRegionList.count(masterId) > 0) {
            auto tgCrop = zoInfo.tgCropRegionList[masterId];
            view.p.x = tgCrop.p.x;
            view.p.y = tgCrop.p.y;
            view.s.w = tgCrop.s.w;
            view.s.h = tgCrop.s.h;
            view = applyViewRatio(view, mCfgMaxOutSize);
            view = transform(mSensor2Resized, view);
            MY_LOGD_IF(mLoglevel,
            "orgCrop: (%d, %d, %dx%d), latest crop: TG (%d, %d, %dx%d)"
            ", p2 crop size (%.2f, %.2f, %.2fx%.2f)",
                       orgCrop.p.x, orgCrop.p.y, orgCrop.s.w, orgCrop.s.h,
                       tgCrop.p.x, tgCrop.p.y, tgCrop.s.w, tgCrop.s.h,
                       view.p.x, view.p.y, view.s.w, view.s.h);
            pRequest->mOBufferMain1_Info.mODstZoomROI = view;
          }
        }
      }
      // do callback
      overrideMeta rstData {
        .isZoomSettingsOverride = mIsDoZoomOverride,
        // .frameNo = zoInfo.requestNo,
        // .zoomRatio = zoInfo.zoomRatio,
        // .activeCropRegion = zoInfo.mScalerCropRegion
      };
      setZoomOverrideMeta(rstData, pRequest, zoInfo);
    }
}
/******************************************************************************
 *
 ******************************************************************************/
MRectF S_SAT_Plugin::applyViewRatio(const MRectF& src,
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
void S_SAT_Plugin::setZoomOverrideMeta(overrideMeta const& data,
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
void S_SAT_Plugin::setAdditionalAppMeta(AppResultMeta const& resultData,
                                        IMetadata* pAppMetaOut) {
  // set final master for sat plugin
  IMetadata::setEntry<MINT32>(pAppMetaOut,
                              MTK_MULTI_CAM_MASTER_ID,
                              resultData.masterId);
  MY_LOGD_IF(mLoglevel, "master: %d", resultData.masterId);
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::enableSensorProviderGyro() {
  if (!mpSensorProvider.get()) {
    mpSensorProvider = SensorProvider::createInstance(LOG_TAG);
    if (mpSensorProvider.get()) {
      // enable gyro
      if (mpSensorProvider->enableSensor(
                        NSCam::Utils::SENSOR_TYPE_GYRO, GYRO_INTERVAL)) {
        MY_LOGD("SensorProvider(Gyro) enabled");
      } else {
        MY_LOGE("SensorProvider(Gyro) failed");
      }
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::disableSensorProviderGyro() {
  if (mpSensorProvider.get()) {
    // disable gyro
    if (mpSensorProvider->disableSensor(NSCam::Utils::SENSOR_TYPE_GYRO)) {
      MY_LOGD("disable SensorProvider(Gyro) success");
    } else {
      MY_LOGE("disable SensorProvider(Gyro) fail");
    }
    mpSensorProvider = nullptr;
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void S_SAT_Plugin::updateOisControl(RequestPtr pRequest) {
  // update streaming sensor list
  std::vector<MUINT32> streamSensorList;
  if (pRequest->mIBufferMain1) {
    auto sensorId1 = pRequest->mIBufferMain1_Info.mISensorID;
    streamSensorList.push_back(sensorId1);
  }
  if (pRequest->mIBufferMain2) {
    auto sensorId2 = pRequest->mIBufferMain2_Info.mISensorID;
    streamSensorList.push_back(sensorId2);
  }
  if (pRequest->mIBufferMain3) {
    auto sensorId3 = pRequest->mIBufferMain3_Info.mISensorID;
    streamSensorList.push_back(sensorId3);
  }

  // find resume done sensor, and enable ois of resume done sensor
  for (auto sensorId : streamSensorList) {
    auto it = find(mvLatestStreamSensorList.begin(),
        mvLatestStreamSensorList.end(), sensorId);
    if (it == mvLatestStreamSensorList.end()) {
      auto oisType = mapOisType(sensorId);
      enableSensorProviderOis(oisType);
      MY_LOGD_IF(mLoglevel > 2, "enable ois sensor(%u)", sensorId);
    }
  }

  // find suspend sensor, and disable ois of suspend sensor
  if (mvLatestStreamSensorList.size() > 0) {
    for (auto sensorId : mvLatestStreamSensorList) {
      auto it = find(streamSensorList.begin(),
          streamSensorList.end(), sensorId);
      if (it == streamSensorList.end()) {
        auto oisType = mapOisType(sensorId);
        disableSensorProviderOis(oisType);
        MY_LOGD_IF(mLoglevel > 2, "disable ois sensor(%u)", sensorId);
      }
    }
  }

  // update latest streaming sensor list
  mvLatestStreamSensorList.assign(streamSensorList.begin(),
    streamSensorList.end());
}

/******************************************************************************
 *
 ******************************************************************************/
eSensorType S_SAT_Plugin::mapOisType(MUINT32 sensorId) {
  auto sensorFovRank = mSensorFovRankMap.at(sensorId);
  if (sensorFovRank == 0) {
    return NSCam::Utils::SENSOR_TYPE_SOIS_ULTRA_WIDE_DATA;
  } else if (sensorFovRank == 1) {
    return NSCam::Utils::SENSOR_TYPE_SOIS_WIDE_DATA;
  } else if (sensorFovRank == 2) {
    return NSCam::Utils::SENSOR_TYPE_SOIS_TELE_DATA;
  } else if (sensorFovRank == 3) {
    return NSCam::Utils::SENSOR_TYPE_SOIS_ULTRA_TELE_DATA;
  } else {
    MY_LOGW("master ois type not found, use default ois data");
    return NSCam::Utils::SENSOR_TYPE_SOIS_WIDE_DATA;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::enableSensorProviderOis(eSensorType oisSensorType) {
#ifdef SENSOR_HUB_OIS
  mOisEnable = true;
#endif
  if (mpSensorProvider.get()) {
    // enable OIS
    if (mOisEnable) {
      if (mpSensorProvider->enableSensor(oisSensorType, OIS_INTERVAL)) {
        MY_LOGD("SensorProvider(OIS) enabled");
      } else {
        MY_LOGE("SensorProvider(OIS) failed");
      }
    }
  } else {
    MY_LOGE("fail to get SensorProvider(OIS)");
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::disableSensorProviderOis(eSensorType oisSensorType) {
  if (mpSensorProvider.get()) {
    // disable OIS
    if (mOisEnable) {
      if (mpSensorProvider->disableSensor(oisSensorType)) {
        MY_LOGD("disable SensorProvider(OIS) success");
      } else {
        MY_LOGE("disable SensorProvider(OIS) fail");
      }
    }
  }
#ifdef SENSOR_HUB_OIS
  mOisEnable = false;
#endif
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::dumpSensorInfo() {
  std::string allSensorStr = "mAllSensorIDs: ";
  for (auto const& sensorId : mAllSensorIDs) {
    allSensorStr = allSensorStr + std::to_string(sensorId);
  }
  MY_LOGI("%s", allSensorStr.c_str());

  // CameraInfoMap
  for (auto const& [sensorId, info] : mSensorInfoMap) {
    MY_LOGI("(%u) ActiveArray (%d, %d, %d x %d)",
            sensorId,
            info.mActiveArray.p.x, info.mActiveArray.p.y,
            info.mActiveArray.s.w, info.mActiveArray.s.h);
    MY_LOGI("(%u) PhysicalSize (%f, %f)",
            sensorId,
            info.mPhysicalSize.w, info.mPhysicalSize.h);
    MY_LOGI("(%u) PixelArray (%d, %d)",
            sensorId,
            info.mPixelArraySize.w, info.mPixelArraySize.h);
    MY_LOGI("(%u) FocalLength:", sensorId);
    for (auto const& val : info.mFocalLength) {
      MY_LOGI(" %f", val);
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void S_SAT_Plugin::sortSensorByFov() {
  SensorMap<float> sensorFovMap;
  for (auto const& [sensorId, info] : mSensorInfoMap) {
    // compute fov
    auto fPhysicalSize_h = info.mPhysicalSize.h;
    auto focalLength = info.mFocalLength[0];
    auto fov_h = (2.0) * atan(fPhysicalSize_h/((2.0) * focalLength))
                  * 180 / M_PI;
    sensorFovMap.emplace(sensorId, fov_h);
  }

  // sort sensor list by fov (descending)
  for (auto const& sensorId : mAllSensorIDs) {
    mvSortSensorList.push_back(sensorId);
  }
  auto compareFovFunc = [&](int id_a, int id_b) -> bool {
    auto fov_a = sensorFovMap.at(id_a);
    auto fov_b = sensorFovMap.at(id_b);
    return (fov_a > fov_b);
  };
  std::sort(mvSortSensorList.begin(), mvSortSensorList.end(),
      compareFovFunc);
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::configSelection(Selection& sel) {
  // sel.mCfgOrder = 1;
  // sel.mCfgJoinEntry = eJoinEntry_S_DIV_2;
  mSensorInfoMap = sel.mSensorInfoMap;
  mAllSensorIDs = sel.mAllSensorIDs;
  mCfgMaxOutSize = sel.mCfgInfo.mMaxOutSize;
  if (mAllSensorIDs.size() < 2) {
    MY_LOGW("Due to mAllSensorIDs(%zu) < 2 turn OFF S_SAT_Plugin",
       mAllSensorIDs.size());
    sel.mCfgRun = false;
    return false;
  }
  if (mLoglevel) {
    dumpSensorInfo();
  }
  MY_LOGI("MaxOutSize(%dx%d), StreamingSize(%dx%d), mDisplaySize(%dx%d)",
          sel.mCfgInfo.mMaxOutSize.w, sel.mCfgInfo.mMaxOutSize.h,
          sel.mCfgInfo.mStreamingSize.w, sel.mCfgInfo.mStreamingSize.h,
          sel.mCfgInfo.mDisplaySize.w, sel.mCfgInfo.mDisplaySize.h);

  sortSensorByFov();
  int sensorFovRank = 0;
  for (auto sensorId : mvSortSensorList) {
    mSensorFovRankMap.emplace(sensorId, sensorFovRank);
    sensorFovRank++;
  }

  // generic container holder
  mp3rdDataWriter =
    NSCam::IGenericContainer<
      std::shared_ptr<NSCam::v3::MtkFovAlignStreamingData>>::makeWriter(
          LOG_TAG,
          (uint64_t)NSCam::IGenericContainerKey::MTK_SENSOR_CONTROL);

  // keep lastest 3 data
  mp3rdDataWriter->reserve(3);
  MY_LOGI("makeWriter mainKey(%" PRId64 "), capacity(%zu), size(%zu)",
          (uint64_t)NSCam::IGenericContainerKey::MTK_SENSOR_CONTROL,
          mp3rdDataWriter->capacity(), mp3rdDataWriter->size());

  // Input Buffer
  sel.mIBufferMain1.setRequired(MTRUE);  // S0_F0
  sel.mIBufferMain2.setRequired(MTRUE);  // S1_F0
  // Input Ext Buffer
  isInline = (sel.mTPICustomConfig.mPreTPIWarpRule ==
                  NSCam::NSPipelinePlugin::ONP2Node) ||
              (sel.mIsInlineFlow)
                       ? true
                       : false;
  if (isInline && (sel.mFPS != 60) &&
      (sel.mCfgInfo.mRecordSize.w >= UHD_VR_WIDTH ||
        sel.mCfgInfo.mRecordSize.h >= UHD_VR_HEIGHT) &&
      (sel.mCfgInfo.mRecordSize.w < VR_WIDTH_8K ||
        sel.mCfgInfo.mRecordSize.h < VR_HEIGHT_8K)) {
    MY_LOGD("set EXT for Inline 4K");
    sel.mIBufferExt1.setRequired(MTRUE);
    sel.mIBufferExt2.setRequired(MTRUE);
    sel.mIBufferExtScale1.setRequired(MTRUE);
    sel.mIBufferExtScale2.setRequired(MTRUE);
  }

  // Input Metadata
  sel.mIMetadataApp.setRequired(MTRUE);
  sel.mIMetadataHal1.setRequired(MTRUE);
  sel.mIMetadataHal2.setRequired(MTRUE);
  sel.mIMetadataDynamic1.setRequired(MTRUE);
  sel.mIMetadataDynamic2.setRequired(MTRUE);

  // PreTPI preview
  sel.mOBufferMain1.setRequired(MTRUE);
  // PreTPI recording
  sel.mOBufferMain2.setRequired(MTRUE);
  // Output metadata
  sel.mOMetadataApp.setRequired(MTRUE);
  sel.mOMetadataHal.setRequired(MTRUE);

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::getP1Setting(Selection& sel) {
  (void)sel;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool S_SAT_Plugin::getP2Setting(Selection& sel) {
  sel.mP2Run = MTRUE;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void S_SAT_Plugin::moveDstRoi(const QData &inData, JoinImageInfo &outInfo) {
  float ratio = inData.mTargetCrop.s.w / outInfo.mODstImageClip.s.w;
  outInfo.mODstZoomROI.s.w =
        (inData.mTargetCrop.s.w <= outInfo.mODstImageClip.s.w)
                                  ? inData.mTargetCrop.s.w
                                  : outInfo.mODstImageClip.s.w;
  outInfo.mODstZoomROI.s.h =
        outInfo.mODstZoomROI.s.w *
        inData.mTargetCrop.s.h / inData.mTargetCrop.s.w;
  outInfo.mODstZoomROI.p.x = 0.0f;
  outInfo.mODstZoomROI.p.y = 0.0f;
}

/******************************************************************************
 *
 ******************************************************************************/
void S_SAT_Plugin::printLog(
  const QData &data,
  IImageBuffer *out,
  const MRectF &outCrop,
  const char* str) {
  if (out) {
    MY_LOGD("%s. In(%p) (%dx%d/%" PRId64
        ") InCrop(%.3f,%.3f, %.3fx%.3f) TargetCrop(%.3f,%.3f, %.3fx%.3f), "
        "out(%dx%d/%" PRId64 "), outCrop(%.3f,%.3f,%.3fx%.3f)",
        str, data.mInputBuffer, data.mInputBuffer->getImgSize().w,
        data.mInputBuffer->getImgSize().h,
        data.mInputBuffer->getTimestamp(), data.mInputCrop.p.x,
        data.mInputCrop.p.y, data.mInputCrop.s.w, data.mInputCrop.s.h,
        data.mTargetCrop.p.x, data.mTargetCrop.p.y, data.mTargetCrop.s.w,
        data.mTargetCrop.s.h, out->getImgSize().w, out->getImgSize().h,
        out->getTimestamp(), outCrop.p.x, outCrop.p.y, outCrop.s.w,
        outCrop.s.h);
  } else {
    MY_LOGD("%s. In(%p) (%dx%d/%" PRId64
            ") InCrop(%.3f,%.3f, %.3fx%.3f) TargetCrop(%.3f,%.3f, %.3fx%.3f), "
            "out=nullptr, outCrop(%.3f,%.3f,%.3fx%.3f)",
            str, data.mInputBuffer, data.mInputBuffer->getImgSize().w,
            data.mInputBuffer->getImgSize().h,
            data.mInputBuffer->getTimestamp(), data.mInputCrop.p.x,
            data.mInputCrop.p.y, data.mInputCrop.s.w, data.mInputCrop.s.h,
            data.mTargetCrop.p.x, data.mTargetCrop.p.y, data.mTargetCrop.s.w,
            data.mTargetCrop.s.h, outCrop.p.x, outCrop.p.y, outCrop.s.w,
            outCrop.s.h);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
IImageBuffer* S_SAT_Plugin::acquire(const BufferHandle::Ptr& handle) {
  return handle != nullptr ? handle->acquire() : nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
void S_SAT_Plugin::release(const BufferHandle::Ptr& handle) {
  if (handle != nullptr) {
    handle->release();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
IMetadata* S_SAT_Plugin::acquire(const MetadataHandle::Ptr& handle) {
  return handle != nullptr ? handle->acquire() : nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
void S_SAT_Plugin::release(const MetadataHandle::Ptr& handle) {
  if (handle != nullptr) {
    handle->release();
  }
}

