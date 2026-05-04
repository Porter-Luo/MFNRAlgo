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
 * MediaTek Inc. (C) 2017. All rights reserved.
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
#include "pipeline/hwnode/p2/test/TestP2_Mocks.h"

#include <algorithm>
#include <fstream>
#include <list>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

using NSCam::NSCamFeature::NSFeaturePipe::ImageBufferPool;
using NSCam::NSCamFeature::NSFeaturePipe::PoolConfig;

namespace P2 {

extern std::atomic<MUINT32> resultCount;

IMetadata* prepareMetaData(std::string name) {
  std::string fileFolder = "/vendor/bin/testdata/";
  auto readFromBinary = [](char* buf, size_t size, const char* name) -> void {
      std::ifstream ifs(name, std::ios::in | std::ios_base::binary);
      if (!ifs.is_open()) {
        std::cout << "readFromBinary fail: open file(" << name
                  << ") fail" << std::endl;
        return;
      }

      // get length of file:
      ifs.seekg(0, std::ios::end);
      int length = ifs.tellg();
      ifs.seekg(0, std::ios::beg);

      ifs.read(buf, size);
      ifs.close();
      std::cout << "readFromBinary: open file(" << name << ")" << std::endl;
      return;
    };

    auto getBufSize = [](const char* name) -> int {
      if (strlen(name) == 0) {
        std::cout << "cannot get filename" << std::endl;
        return 0;
      }

      char buf[512];
      char *substr = NULL;
      int cnt = 0;
      int size = 0;

      snprintf(buf, sizeof(buf), "%s", name);

      char* token;
      char* rest = buf;
      while ((token = strtok_r(rest, "_.", &rest))) {
        if (cnt == 1) {
            size = std::atoi(token);
            break;
        } else {
            cnt++;
        }
      }
      return size;
    };

    IMetadata* meta = new IMetadata();
    size_t size = getBufSize(name.c_str());
    std::unique_ptr<char[]> chunk(new char[size]);
    readFromBinary(reinterpret_cast<char*>(chunk.get()), size,
                   (fileFolder+name).c_str());
    meta->unflatten(chunk.get(), size);

    return meta;
}

MSize refineAlign(const MSize& hint) {
  constexpr unsigned align = 63;
  MSize size = hint;
  size.w = (hint.w + align) & ~align;
  return size;
}

//********************************************
// MWMetaMock
//********************************************
MWMetaMock::MWMetaMock(const ILog& log,
                       const P2Pack& p2Pack,
                       const StreamId_T& streamID,
                       IO_DIR dir,
                       const META_INFO& info,
                       std::string fileName)
    : P2Meta(log, p2Pack, info.id),
      mStreamID(streamID),
      mDir(dir),
      mStatus(IO_STATUS_INVALID),
      mMetadata(nullptr) {
  MY_LOGD("creating [%s] +", info.name.c_str());
  mMetadata = prepareMetaData(fileName);
  mStatus = IO_STATUS_READY;
  MY_LOGD("creating [%s] -", info.name.c_str());
}

MWMetaMock::~MWMetaMock() {
  if (mMetadata) {
    delete mMetadata;
    mMetadata = nullptr;
  }
}

StreamId_T MWMetaMock::getStreamID() const {
  return mStreamID;
}

MBOOL MWMetaMock::isValid() const {
  return (mMetadata != NULL);
}

P2::IO_DIR MWMetaMock::getDir() const {
  return mDir;
}

MVOID MWMetaMock::updateResult(MBOOL result) {
  if ((mDir & IO_DIR_OUT) && mStatus != IO_STATUS_INVALID) {
    mStatus = result ? IO_STATUS_OK : IO_STATUS_ERROR;
  }
}

IMetadata* MWMetaMock::getIMetadataPtr() const {
  return mMetadata;
}

IMetadata::IEntry MWMetaMock::getEntry(MUINT32 tag) const {
  IMetadata::IEntry entry;
  if (mMetadata) {
    entry = mMetadata->entryFor(tag);
  }
  return entry;
}

MBOOL MWMetaMock::setEntry(MUINT32 tag, const IMetadata::IEntry& entry) {
  MBOOL ret = MFALSE;
  if (mMetadata) {
    ret = (mMetadata->update(tag, entry) == 0);
  }
  return ret;
}

//********************************************
// MWImgMock
//********************************************
MWImgMock::MWImgMock(const ILog& log,
                     const P2Pack& p2Pack,
                     const StreamId_T& streamID,
                     IO_DIR dir,
                     const IMG_INFO& info,
                     MUINT32 debugIndex,
                     IMG_TYPE type,
                     ID_IMG src,
                     const MWImgMock::Config& config,
                     const MUINT32 usage,
                     const bool alignPixel)
    : P2Img(log, p2Pack, info.id, debugIndex),
      mStreamID(streamID),
      mDir(dir),
      mStatus(IO_STATUS_INVALID),
      mTransform(0),
      mUsage(usage),
      mType(type),
      mSrcID(src) {
  // alloc imgBuffer
  PoolConfig poolConfig;
  poolConfig.size = alignPixel
                    ? refineAlign(MSize(config.size.w, config.size.h))
                    : MSize(config.size.w, config.size.h);
  poolConfig.format = (NSCam::EImageFormat)config.format;
  poolConfig.usage = ImageBufferPool::USAGE_HW_AND_SW;
  poolConfig.singleBuffer = MFALSE;
  mpImagePool = ImageBufferPool::create(
      info.name.c_str(), "TEST_P2", poolConfig);  // continuous plane
  if (mpImagePool == nullptr) {
    MY_LOGE("create [%s] failed!", info.name.c_str());
  } else {
    mpImagePool->allocate(1);
    mSmpBuf = mpImagePool->requestIIBuffer();
    mSmpBuf->setExtParam(config.size);
    mImageBufferPtrs.push_back(getIImageBufferPtr());
  }
  MY_LOGD("creating [%s] -", info.name.c_str());
}

MWImgMock::~MWImgMock() {
  resultCount++;
  mSmpBuf = nullptr;
  mImageBufferPtrs.clear();
  ImageBufferPool::destroy(mpImagePool);
}

MBOOL MWImgMock::isValid() const {
  return (mSmpBuf != nullptr && mSmpBuf->getBufPtr() != nullptr);
}

P2::IO_DIR MWImgMock::getDir() const {
  return mDir;
}

MVOID MWImgMock::registerPlugin(
    const std::list<std::shared_ptr<P2ImgPlugin>>& plugin) {
  MY_LOGW("registerPlugin no support");
}

MVOID MWImgMock::updateResult(MBOOL result) {
  if ((mDir & IO_DIR_OUT) && mStatus != IO_STATUS_INVALID) {
    mStatus = result ? IO_STATUS_OK : IO_STATUS_ERROR;
  }
}

mcam::IImageBuffer* MWImgMock::getIImageBufferPtr() const {
  return (mSmpBuf != nullptr) ? mSmpBuf->getBufPtr() : nullptr;
}

MUINT32 MWImgMock::getTransform() const {
  return mTransform;
}

MUINT32 MWImgMock::getUsage() const {
  return mUsage;
}

MBOOL MWImgMock::isDisplay() const {
  return mType == IMG_TYPE_DISPLAY;
}

MBOOL MWImgMock::isRecord() const {
  return mType == IMG_TYPE_RECORD;
}

MBOOL MWImgMock::isCapture() const {
  return !(mUsage &
           (mcam::eBUFFER_USAGE_HW_COMPOSER |
            mcam::eBUFFER_USAGE_HW_VIDEO_ENCODER));
}

MBOOL MWImgMock::isFD() const {
  return mType == IMG_TYPE_FD;
}

MVOID MWImgMock::processPlugin() const {
  MY_LOGW("processPlugin no support");
}

//********************************************
// MWFrameRequestMock
//********************************************
MWFrameRequestMock::MWFrameRequestMock(
    const ILog& log,
    const P2Pack& pack,
    const std::shared_ptr<P2DataObj>& p2Data,
    const std::shared_ptr<P2InIDMap>& p2IdMap)
    : P2FrameRequest(log, pack, p2IdMap),
      mP2Data(p2Data) {
  createP2MetaMap();
  updateP2FrameData(mInIDMap->mMainSensorID);
  updateP2SensorData();
  updateP2PackMaster(mInIDMap->mMainSensorID);
}

MWFrameRequestMock::~MWFrameRequestMock() {
  // TODO(MTK):
}

MVOID MWFrameRequestMock::beginBatchRelease() {
  // TODO(MTK):
}

MVOID MWFrameRequestMock::endBatchRelease() {
  // TODO(MTK):
}

MVOID MWFrameRequestMock::earlyDispatch() {
}

MVOID MWFrameRequestMock::notifyNextCapture(int requestCnt, MBOOL bSkipCheck) {
  // TODO(MTK):
}
MVOID MWFrameRequestMock::metaResultAvailable(IMetadata* partialMeta) {
  // TODO(MTK):
}

std::vector<std::shared_ptr<P2::P2Request>>
MWFrameRequestMock::extractP2Requests() {
  std::vector<std::shared_ptr<P2::P2Request>> ret;
  int i = 0;

  ILog reqLog = makeRequestLogger(mLog, i);
  std::shared_ptr<IP2Frame> dummyHolder =
    std::make_shared<P2FrameHolder>(nullptr);
  std::set<ID_IMG> dropImgs;
  std::shared_ptr<P2Request> request =
    std::make_shared<P2Request>(reqLog, dummyHolder, mP2Pack, mInIDMap,
                                dropImgs, dropImgs.size());
  createP2ImgMap();

  for (MUINT32 sensorID : mP2Pack.getConfigInfo().mAllSensorID) {
    std::shared_ptr<Cropper> cropper =
      request->mP2Pack.getSensorData(sensorID).mCropper;
    std::vector<MINT64> ts;
    configInputBuffer(sensorID, cropper, ts);
    updateP2Metadata(sensorID, cropper);
  }

  fillP2Img(request);
  fillP2Meta(request);

  for (MUINT32 sensorID : mP2Pack.getConfigInfo().mAllSensorID) {
    fillDefaultP2Meta(request);
  }
  request->initIOInfo();
  request->updateSensorID();
  ret.push_back(request);

  return ret;
}

MVOID MWFrameRequestMock::configInputBuffer(MUINT32 sensorID,
                                      const std::shared_ptr<Cropper>& cropper,
                                      const std::vector<MINT64>& timestamp) {
  for (ID_IMG imgID : P2InIDMap::InputRrzImgIDs) {
    std::shared_ptr<P2Img> img = mImgMap[imgID];
    if (isValid(img)) {
      // MSize size = cropper->getP1OutSize(imgID);
      // img->setImgInfo(size, timestamp);
      img->setImgSize(cropper->getP1OutSize(imgID));
    }
  }
}

MVOID MWFrameRequestMock::updateP2Metadata(
    MUINT32 sensorID,
    const std::shared_ptr<Cropper>& cropper) {
  std::shared_ptr<P2Meta> inHalMeta;
  inHalMeta = mMetaMap[IN_P1_HAL];
  if (!isValid(inHalMeta)) {
    return;
  }

  MRect rect;
  if (!inHalMeta->tryGet<MRect>(MTK_3A_PRV_CROP_REGION, rect)) {
    std::shared_ptr<P2Img> display, outImg, target;
    for (auto& it : mImgOutArray) {
      if (it->isDisplay()) {
        display = it;
        break;
      } else if (!it->isFD() && (it->getDir() & IO_DIR_OUT)) {
        outImg = it;
      }
    }
    target = isValid(display) ? display : outImg;
    if (isValid(target)) {
      ID_IMG src = target->getSrcMirrorID();
      MUINT32 cropFlag = Cropper::USE_RESIZED;
      float totalRatio = 1.0f;
      if (mP2Pack.getConfigInfo().mUsageHint.mTotalMarginRatio > 1.0f) {
        totalRatio =
            1.0f / mP2Pack.getConfigInfo().mUsageHint.mTotalMarginRatio;
        cropFlag |= Cropper::USE_CROP_RATIO;
      }

      MRectF crop = cropper->calcViewAngleF(mLog, target->getTransformSize(),
                                            cropFlag, totalRatio, totalRatio,
                                            (DMAConstrain::NONE), src);
      rect = cropper->toActive(crop, src, MTRUE);
      inHalMeta->trySet<MRect>(MTK_3A_PRV_CROP_REGION, rect);
    }
  }
}

MVOID MWFrameRequestMock::fillP2Img(std::shared_ptr<P2Request> request) {
    for ( auto& in : mImgMap ) {
      if ( isValid(in.second) ) {
        request->mImg[in.first] = in.second;
      }
    }
    for ( auto& out : mImgOutArray ) {
      request->mImgOutArray.push_back(out);
    }
}

MVOID MWFrameRequestMock::fillP2Meta(std::shared_ptr<P2Request> request) {
  for ( auto meta : mMetaMap ) {
    if ( meta.second->isValid() ) {
      request->mMeta[meta.first] = mMetaMap[meta.first];
    }
  }
}

MVOID MWFrameRequestMock::fillDefaultP2Meta(
    std::shared_ptr<P2Request> request) {
  // TODO(mtk) :
}

MVOID MWFrameRequestMock::updateISO(const std::shared_ptr<P2Meta>& inApp,
                                    const std::shared_ptr<P2Meta>& p1App,
                                    const std::shared_ptr<P2Meta>& p1Hal,
                                    P2SensorData& data) {
  MINT32 hdrISO = getMeta<MINT32>(p1Hal, MTK_3A_AE_HDR_MIXED_ISO, 0);
  MINT32 realISO = 0;
  if (!tryGet<MINT32>(p1App, MTK_SENSOR_SENSITIVITY, realISO)) {
    tryGet<MINT32>(inApp, MTK_SENSOR_SENSITIVITY, realISO);
  }
  data.mISO = (hdrISO != 0) ? hdrISO : realISO;
}

MVOID MWFrameRequestMock::createP2ImgMap() {
  Config globalConfig;
  int debugIndex = 0;

  auto addImg_InOut = [&](MSize _size, MUINT32 _fmt, MUINT32 _trans,
                          IMG_INFO& _info, MUINT32 _dbIndex, IMG_TYPE _type,
                          ID_IMG _src, MUINT32 _usage,
                          MUINT32 _streamID, bool isIn = false,
                          bool alignPixel = false) {
    MWImgMock::Config conf(_size, _fmt, _trans);
    std::shared_ptr<P2Img> img = std::make_shared<MWImgMock>(
        mLog, mP2Pack, _streamID, _info.dir, _info, _dbIndex, _type, _src, conf,
        ImageBufferPool::USAGE_HW_AND_SW, alignPixel);

    if (isIn) {
      mImgMap[img->getID()] = img;
    } else {
      mImgOutArray.push_back(img);
    }
  };

  // inputs
  // yuvo_r1
  {
    IMG_INFO info(IN_RESIZED, IN_RESIZED, IO_DIR_IN, "IN_RESIZED",
                  IO_FLAG_DEFAULT, NO_STREAM);
    addImg_InOut(globalConfig.youv_r1_Size, NSCam::eImgFmt_MTK_YUV_P010,
                 0,  // transform
                 info, debugIndex++, IMG_TYPE_UNKNOWN, IN_RESIZED,
                 mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                 mcam::eBUFFER_USAGE_SW_WRITE_NEVER |
                 mcam::eBUFFER_USAGE_HW_TEXTURE,
                 mStreamCount++, true, true);
  }

  // inputs
  // yuvo_r2
  {
    IMG_INFO info(IN_RESIZED_R2, IN_RESIZED_R2, IO_DIR_IN, "IN_RESIZED_R2",
                  IO_FLAG_DEFAULT, NO_STREAM);
    addImg_InOut(globalConfig.youv_r2_Size, NSCam::eImgFmt_MTK_YUV_P012,
                 0,  // transform
                 info, debugIndex++, IMG_TYPE_UNKNOWN, IN_RESIZED_R2,
                 mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                 mcam::eBUFFER_USAGE_SW_WRITE_NEVER |
                 mcam::eBUFFER_USAGE_HW_TEXTURE,
                 mStreamCount++, true, true);
  }

  // inputs
  // yuvo_r2
  {
    IMG_INFO info(IN_ME0, IN_ME0, IO_DIR_IN, "IN_ME0",
                  IO_FLAG_DEFAULT, NO_STREAM);
    addImg_InOut(globalConfig.me0_Size, NSCam::eImgFmt_Y8,
                 0,  // transform
                 info, debugIndex++, IMG_TYPE_UNKNOWN, IN_ME0,
                 mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                 mcam::eBUFFER_USAGE_SW_WRITE_NEVER |
                 mcam::eBUFFER_USAGE_HW_TEXTURE,
                 mStreamCount++, true, true);
  }

  // outputs
  // display & record
  {
    IMG_INFO info(OUT_YUV, OUT_YUV, IO_DIR_OUT, "OUT_YUV",
                  IO_FLAG_DEFAULT, NO_STREAM);
    addImg_InOut(globalConfig.previewSize, NSCam::eImgFmt_NV21,
                 0,  // transform
                 info, debugIndex++, IMG_TYPE_DISPLAY, IN_RESIZED,
                 mcam::eBUFFER_USAGE_HW_COMPOSER |
                 mcam::eBUFFER_USAGE_HW_TEXTURE,
                 mStreamCount++);
    addImg_InOut(globalConfig.videoSize, NSCam::eImgFmt_YV12,
                 0,  // transform
                 info, debugIndex++, IMG_TYPE_RECORD, IN_RESIZED,
                 mcam::eBUFFER_USAGE_HW_COMPOSER |
                 mcam::eBUFFER_USAGE_HW_TEXTURE |
                 mcam::eBUFFER_USAGE_HW_VIDEO_ENCODER,
                 mStreamCount++);
  }
}

MVOID MWFrameRequestMock::createP2MetaMap() {
  Config globalConfig;

  // inputs
  {
    META_INFO info;
    info.id = IN_APP;
    info.dir = IO_DIR_IN;
    info.name = "IN_APP";
    std::shared_ptr<P2Meta> meta = std::make_shared<MWMetaMock>(
        mLog, mP2Pack, mStreamCount++, info.dir, info, sAppMetaFilename);
    mMetaMap[meta->getID()] = meta;
  }

  {
    META_INFO info;
    info.id = IN_P1_APP;
    info.dir = IO_DIR_IN;
    info.name = "IN_P1_APP";
    std::shared_ptr<P2Meta> meta = std::make_shared<MWMetaMock>(
        mLog, mP2Pack, mStreamCount++, info.dir, info, sP1AppMetaFilename);
    mMetaMap[meta->getID()] = meta;
  }

  {
    META_INFO info;
    info.id = IN_P1_HAL;
    info.dir = IO_DIR_IN;
    info.name = "IN_P1_HAL";
    std::shared_ptr<P2Meta> meta = std::make_shared<MWMetaMock>(
        mLog, mP2Pack, mStreamCount++, info.dir, info, sHalMetaFilename);
    mMetaMap[meta->getID()] = meta;
  }
}

MVOID MWFrameRequestMock::updateP2PackMaster(MUINT32 masterId) {
  mP2Pack = P2Pack(mP2Pack, mLog, masterId);
}

MVOID MWFrameRequestMock::updateP2FrameData(MUINT32 masterId) {
  P2FrameData& data = mP2Data->mFrameData;
  // Need decide master first
  data.mMasterSensorID = masterId;

  auto getP2Meta =
        [](ID_META id,
           std::unordered_map<ID_META, std::shared_ptr<P2Meta>>& metaMap) {
          return metaMap.find(id) != metaMap.end() ? metaMap[id] : nullptr;
        };
  // P1 HAL
  std::shared_ptr<P2Meta> inHalMeta =
      getP2Meta(mapID(masterId, IN_P1_HAL), mMetaMap);
  MINT32 appMode = getMeta<MINT32>(inHalMeta, MTK_FEATUREPIPE_APP_MODE,
                                   MTK_FEATUREPIPE_PHOTO_PREVIEW);
  data.mAppMode = appMode;
  data.mIsRecording = (appMode == MTK_FEATUREPIPE_VIDEO_RECORD) ||
                      (appMode == MTK_FEATUREPIPE_VIDEO_STOP);

  // App
  std::shared_ptr<P2Meta> inApp = getP2Meta(mapID(masterId, IN_APP), mMetaMap);
  std::vector<MINT32> vTargetFps =
      getMetaVector<MINT32>(inApp, MTK_CONTROL_AE_TARGET_FPS_RANGE);
  if (vTargetFps.size() == 2) {
    data.mMinFps = vTargetFps[0];
    data.mMaxFps = vTargetFps[1];
  } else {
    MY_S_LOGW(mLog, "targetFps in App Meta not correct! count(%zu)",
              vTargetFps.size());
  }
}

MVOID MWFrameRequestMock::updateP2SensorData() {
  for (MUINT32 sensorID : mP2Pack.getConfigInfo().mAllSensorID) {
    P2SensorData& data = mP2Data->mSensorDataMap[sensorID];

    auto getP2Meta =
        [](ID_META id,
           std::unordered_map<ID_META, std::shared_ptr<P2Meta>>& metaMap) {
          return metaMap.find(id) != metaMap.end() ? metaMap[id] : nullptr;
        };

    std::shared_ptr<P2Meta> inApp =
        getP2Meta(mapID(sensorID, IN_APP), mMetaMap);
    std::shared_ptr<P2Meta> p1Hal =
        getP2Meta(mapID(sensorID, IN_P1_HAL), mMetaMap);
    std::shared_ptr<P2Meta> p1App =
        getP2Meta(mapID(sensorID, IN_P1_APP), mMetaMap);
    const P2SensorInfo& sensorInfo = mP2Pack.getSensorInfo(sensorID);
    if (!isValid(p1Hal) || !isValid(p1App)) {
      data.mCropper = std::make_shared<P2Cropper>(mLog, &sensorInfo, &data);
      continue;
    }

    // P1 HAL
    data.mSensorID = sensorID;
    data.mLV = getMeta<MINT32>(p1Hal, MTK_REAL_LV, 0);
    data.mLensPosition = getMeta<MINT32>(p1Hal, MTK_3A_AF_LENS_POSITION, 0);
    data.mStreamingFeatureHint =
              getMeta<MINT64>(p1Hal, MTK_TUNING_FEATURE_STREAMING_HINT, -1);
    data.mNDDData.sensorId =
      static_cast<NSCam::TuningUtils::eSensorId>(sensorID);

    updateISO(inApp, p1App, p1Hal, data);

    // Cropper
    data.mSensorMode = getMeta<MINT32>(p1Hal, MTK_P1NODE_SENSOR_MODE, 0);
    data.mSensorSize =
        getMeta<MSize>(p1Hal, MTK_HAL_REQUEST_SENSOR_SIZE, MSize());
    {
      P2InInfo inInfo;
      inInfo.mP1Crop = MRectF(MPoint(0, 0), MSize(3840, 2160));
      inInfo.mP1OutSize = MSize(1936, 1088);
      data.mP2InMap[IN_RESIZED] = inInfo;
    }
    {
      P2InInfo inInfo;
      inInfo.mP1Crop = MRectF(MPoint(0, 0), MSize(3840, 2160));
      inInfo.mP1OutSize = MSize(968, 544);
      data.mP2InMap[IN_RESIZED_R2] = inInfo;
    }
    {
      P2InInfo inInfo;
      inInfo.mP1Crop = MRectF(MPoint(0, 0), MSize(3840, 2160));
      inInfo.mP1OutSize = MSize(576, 336);
      data.mP2InMap[IN_ME0] = inInfo;
    }

    if (MTK_CONTROL_VIDEO_STABILIZATION_MODE_ON ==
            getMeta<MUINT8>(inApp, MTK_CONTROL_VIDEO_STABILIZATION_MODE,
                            MTK_CONTROL_VIDEO_STABILIZATION_MODE_OFF) ||
        MTK_EIS_FEATURE_EIS_MODE_ON ==
            getMeta<MINT32>(inApp, MTK_EIS_FEATURE_EIS_MODE,
                            MTK_EIS_FEATURE_EIS_MODE_OFF)) {
      data.mAppEISOn = MTRUE;
    }
    data.mAppCrop =
        getMeta<MRect>(inApp, MTK_SCALER_CROP_REGION,
                       MRect(MPoint(0, 0), sensorInfo.mActiveArray.s));

    auto ret = IMetadata::getEntry<float>(toIMetadataPtr(p1Hal),
                MTK_P2NODE_SENSOR_CROP_REGION, data.mForceSensorCrop.p.x, 0);
    ret = IMetadata::getEntry<float>(toIMetadataPtr(p1Hal),
                MTK_P2NODE_SENSOR_CROP_REGION, data.mForceSensorCrop.p.y, 1);
    ret = IMetadata::getEntry<float>(toIMetadataPtr(p1Hal),
                MTK_P2NODE_SENSOR_CROP_REGION, data.mForceSensorCrop.s.w, 2);
    ret = IMetadata::getEntry<float>(toIMetadataPtr(p1Hal),
                MTK_P2NODE_SENSOR_CROP_REGION, data.mForceSensorCrop.s.h, 3);

    data.mCropper = std::make_shared<P2Cropper>(mLog, &sensorInfo, &data);

    MUINT32 aeAvailability = 0;
    aeAvailability |=
        (tryGet<MINT32>(p1Hal, MTK_3A_AE_BV, data.mAeBv) ? 0x1 : 0);
    aeAvailability |=
        (tryGet<MINT32>(p1Hal, MTK_3A_AE_CWV, data.mAeCwv) ? 0x2 : 0);
    if (aeAvailability != 0x3 && mP2Pack.getConfigInfo().mUsageHint.mIsHdr10) {
      MY_LOGW("[HDR10] AE info not available: 0x%x; sensor:%d  BV:%d, CWV:%d",
              aeAvailability, sensorID, data.mAeBv, data.mAeCwv);
    }

    // NR
    data.mForceTNROff = MFALSE;
  }
}

}  // namespace P2
