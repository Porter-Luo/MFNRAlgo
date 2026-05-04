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
#include "featurePipe/streaming/test/TestSFP_Common.h"

#include <gtest/gtest.h>

#include <fstream>
#include <memory>
#include <vector>
#include <map>
#include <string>

#include "featurePipe/core/include/ImageBufferPool.h"
#include "featurePipe/core/include/SecureBufferPool.h"
#include "featurePipe/streaming/StreamingFeature_Common.h"
#include "mtkcam-core/feature/featurePipe/IStreamingFeaturePipe.h"

#include "DebugControl.h"

#define PIPE_CLASS_TAG "TestSFP_Common"
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
using Feature::P2Util::P2DataObj;
using Feature::P2Util::P2InfoObj;
using Feature::P2Util::P2Pack;

const MSize& sensorSize = MSize(3840, 2160);
const MPoint& point = MPoint(0, 0);

namespace NSFeaturePipe {

// ***************************************************************
// Utility
// ***************************************************************
void Utility::periodicCall(
    std::chrono::seconds totalTime,
    std::function<void(std::chrono::seconds waitedTime)> func) {
  const int waitCountForSeconds = totalTime.count();
  const std::chrono::seconds oneSecond(1);
  for (int i = 1; i <= totalTime.count(); i++) {
    std::this_thread::sleep_for(oneSecond);
    func(std::chrono::seconds(i));
  }
}

std::shared_ptr<mcam::IImageBuffer> Utility::createImageBufferFromFile(
    const mcam::IImageBufferAllocator::ImgParam imgParam,
    const char* path,
    const char* name,
    MINT usage) {
  std::shared_ptr<mcam::IImageBuffer> imgBuf =
      mcam::IImageBufferAllocator::alloc(BUFFER_CLIENT_NAME, name, imgParam);
  EXPECT_TRUE(imgBuf->loadFromFile(path)) << "name: " << name << std::endl
                                          << "path: " << path;
  EXPECT_TRUE(imgBuf->lockBuf(name, usage)) << "name: " << name << std::endl
                                            << "usage: " << usage;
  return imgBuf;
}

std::shared_ptr<mcam::IImageBuffer> Utility::createEmptyImageBuffer(
    const mcam::IImageBufferAllocator::ImgParam imgParam,
    const char* name,
    MINT usage) {
  std::shared_ptr<mcam::IImageBuffer> imgBuf =
      mcam::IImageBufferAllocator::alloc(BUFFER_CLIENT_NAME, name, imgParam);
  EXPECT_TRUE(imgBuf->lockBuf(name, usage)) << "name: " << name << std::endl
                                            << "usage: " << usage;
  {}
  return imgBuf;
}

MVOID Utility::dumpBuffer(MINT32 frameNo,
                          mcam::IImageBuffer* buffer,
                          const char* fmt,
                          ...) {
  if (buffer) {
    MUINT32 stride, pbpp, ibpp, width, height, size;
    MINT format = buffer->getImgFormat();
    stride = buffer->getBufStridesInBytes(0);
    pbpp = buffer->getPlaneBitsPerPixel(0);
    ibpp = buffer->getImgBitsPerPixel();
    size = buffer->getBufSizeInBytes(0);
    pbpp = pbpp ? pbpp : 8;
    width = stride * 8 / pbpp;
    width = width ? width : 1;
    ibpp = ibpp ? ibpp : 8;
    height = size / width;
    if (buffer->getPlaneCount() == 1) {
      height = height * 8 / ibpp;
    }

    va_list ap;
    va_start(ap, fmt);

    char name[256] = {0};
    char path[256] = {0};
    if (0 >= vsnprintf(name, sizeof(name), fmt, ap)) {
      strncpy(name, "NA", sizeof(name));
      name[sizeof(name) - 1] = 0;
    }
    va_end(ap);

    snprintf(path, sizeof(path), "/sdcard/dump/%04d_%s_%dx%d_%d.%s.bin",
             frameNo, name, width, height, stride, Fmt2Name(format));

    buffer->saveToFile(path);
  }
}

MBOOL Utility::isBufferEmpty(mcam::IImageBuffer* buffer, void* emptyBuf) {
  if (buffer == NULL) {
    MY_LOGE("Can not check Buffer Empty!! Buffer is NULL!!");
    return MTRUE;
  }
  if (emptyBuf == NULL) {
    MY_LOGE("Can not check Buffer Empty!! Memcmp Empty Buffer is NULL!!");
    return MTRUE;
  }

  for (size_t i = 0; i < buffer->getPlaneCount(); i++) {
    // MUINT8* pBuf = (MUINT8*)buffer->getBufVA(i);
    size_t size = buffer->getBufSizeInBytes(i);
    if (memcmp(reinterpret_cast<void*>(buffer->getBufVA(i)),
                   emptyBuf, sizeof(size)) != 0) {
      return MFALSE;
    }
  }
  return MTRUE;
}

IMetadata* Utility::prepareMetaData(std::string name,
                                    SFPTestDataType testDataType) {
  std::string fileFolder = Utility::getFileFolder(testDataType);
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

std::shared_ptr<P2CBMetaHandler> Utility::makeMetaCBHolder(IMetadata* meta) {
  std::shared_ptr<P2CBMetaHandler> holder = std::make_shared<P2CBMetaHandler>();

  // cb function setting
  auto cb = [=]() {
    if (!meta) {
      printf("Fail to makeMetaCBHolder because empty meta !!!\n");
      return false;
    }
    holder->mMetadataPtr = meta;
    return true;
  };
  holder->setAcquireCB(std::move(cb));

  // dummy getP1TimeStamp cb function
  auto cbP1TimeStamp =
    [=](MUINT32 sensorID, NSCam::Feature::P2Util::P1TSInfo& p1TSInfo) {
    return;
  };
  holder->setAcquireCBTimestamp(std::move(cbP1TimeStamp));
  return holder;
}

MSize refineAlign(const MSize& hint) {
  constexpr unsigned align = 63;
  MSize size = hint;
  size.w = (hint.w + align) & ~align;
  return size;
}

std::string Utility::getFileFolder(SFPTestDataType testDataType) {
  std::string fileFolder = rootPath;
  fileFolder += toName(testDataType);
  fileFolder += "/";
  return fileFolder;
}

static SFPIO::Out parseOut(SFPTestOut sfpTestOut, PPUtil::OutType type) {
  SFPIO::Out out(sfpTestOut.getImgBuffer());
  out.setOutAttr(sfpTestOut.mSensorId,
    OutAttr(type, sfpTestOut.mCrop,
            sfpTestOut.getImgSize(), sfpTestOut.mTrans));
  return out;
}
// ***************************************************************
// DCMFPipeDataMock
// ***************************************************************
void SFPDataMock::initImgBuf() {
  for (auto& [inType, inTable] : mInTable) {
    PoolConfig config;
    config.size =
        inTable.alignPixel ? refineAlign(MSize(inTable.size.w, inTable.size.h))
                           : MSize(inTable.size.w, inTable.size.h);
    config.format = inTable.format;
    config.usage = PoolConfig::USAGE_HW_AND_SW;
    config.singleBuffer = MFALSE;
    std::shared_ptr<IBufferPool> pool;

    if (mIsSecure) {
      config.secType = SecType::mem_protected;
      pool = SecureBufferPool::create(BUFFER_CLIENT_NAME, "testIn", config);
    } else {
      pool = ImageBufferPool::create(BUFFER_CLIENT_NAME, "testIn", config);
    }
    pool->allocate(1);
    mInBufMap[inType] =
          SFPTestIn(inType, pool, MSize(inTable.size.w, inTable.size.h));
  }

  for (auto& [outType, outTable] : mOutTable) {
    std::shared_ptr<IBufferPool> pool;
    if (mIsSecure) {
      pool = SecureBufferPool::create(BUFFER_CLIENT_NAME, "testOut",
              outTable.size.w, outTable.size.h, outTable.format,
              PoolConfig::USAGE_HW);
    } else {
      pool = ImageBufferPool::create(BUFFER_CLIENT_NAME, "testOut",
              outTable.size.w, outTable.size.h, outTable.format,
              PoolConfig::USAGE_HW);
    }
    pool->allocate(1);
    mOutBufMap[outType] =
            SFPTestOut(outType, pool, outTable.trans, outTable.cropSize);

    mcam::IImageBuffer* buf = mOutBufMap[outType].getImgBuffer();
    for (size_t i = 0; i < buf->getPlaneCount(); i++) {
      size_t size = buf->getBufSizeInBytes(i);
      if (size > mMaxPlaneSize)
        mMaxPlaneSize = size;
    }
  }
}

void SFPDataMock::readBackImg(MUINT32 index, std::string filePath) {
  int ret = false;
  printf("IMG %d readfromfile start readBack\n", index);
  mcam::IImageBuffer* buffer = mInBufMap[index].getImgBuffer();
  buffer->unlockBuf("ReadbackTest");
  ret = buffer->loadFromFile(filePath.c_str());
  const auto __usage = (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                        mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                        mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
  buffer->lockBuf("ReadbackTest", __usage);
  buffer->syncCache(mcam::eCACHECTRL_FLUSH);
  printf("IMG %d readfromfile is %d\n", index, ret);
}

void SFPDataMock::createInputFile() {
  // Note: secure buffer can't be readback.
  if (mIsSecure) return;

  std::string fileFolder = Utility::getFileFolder(mTestDataType);
  std::string fileList = fileFolder + "files.txt";
  std::ifstream ifs(fileList, std::ios::in);
  std::string str;
  while (ifs >> str) {
    if (str.find("yuvor1") != std::string::npos)
      readBackImg(TEST_IN_RESIZED, fileFolder+str);
    else if (str.find("yuvor2") != std::string::npos)
      readBackImg(TEST_IN_RESIZED_R2, fileFolder+str);
    else if (str.find("yuvor3") != std::string::npos)
      readBackImg(TEST_IN_RESIZED_R3, fileFolder+str);
    else if (str.find("yuvor4") != std::string::npos)
      readBackImg(TEST_IN_RESIZED_R4, fileFolder+str);
    else if (str.find("meo") != std::string::npos)
      readBackImg(TEST_IN_ME0, fileFolder+str);
  }
}

std::shared_ptr<P2CBHandler> SFPDataMock::getImgCBHolder(MUINT32 type) {
  if (!mInBufHolder.count(type) && mInTable.count(type)) {
    std::shared_ptr<P2CBHandler> holder = std::make_shared<P2CBHandler>();
    mInBufHolder[type] = holder;

    // cb function setting
    auto cb = [=]() {
      auto buf = mInBufMap.at(type).getImgBuffer();
      if (!buf) {
        printf("type(%d) fail to makeImgCBHolder !!!\n", type);
        return false;
      }
      holder->mP2ImgInfo.mSize = mInTable[type].size;
      holder->mP2ImgInfo.mFmt = mInTable[type].format;
      holder->mP2ImgInfo.mBufferCount = 1;
      holder->mImageBufferPtrs.push_back(buf);
      return true;
    };
    holder->setAcquireCB(std::move(cb));
  }
  return mInBufHolder.at(type);
}

//********************************************
// SFPRequestCreater
//********************************************

MVOID SFPRequestCreater::createRequest(
    std::shared_ptr<FeaturePipeParam> param,
    MUINT32 sensorNum,
    std::map<GroupID, std::list<MUINT32>>& genOut,
    std::map<GroupID, TestMainIn>& genIn) {
  param->setVar<MINT32>(SFP_VAR::TEST_REQ_NO_STR, reqNo);
  reqNo++;
  SFPIO& sfpio = param->mSFPIO;
  struct OutTable {
    SFPIO::GroupID sfpGID;
    GroupID p2sGID;
  } outTable[] = {
    {SFPIO::GroupID::OUT_A, GroupID_A},
    {SFPIO::GroupID::OUT_B, GroupID_B},
  };

  // out
  GroupID metaOutG = genOut.count(GroupID_A) ? GroupID_A : GroupID_B;
  for (const OutTable& t : outTable) {
    if (genOut.count(t.p2sGID)) {
      const std::list<MUINT32>& p2sList = genOut.at(t.p2sGID);
      SFPIO::OutGroup& sfpOutG = sfpio.mGroupOut[t.sfpGID];
      for (MUINT32 idx : p2sList) {
          if ( idx == TEST_DISP_R ) {
            sfpOutG.mDisplay =
              parseOut(mMock->mOutBufMap[idx], PPUtil::OutType::PREVIEW);
          } else if ( idx == TEST_REC ) {
            sfpOutG.mRecord =
              parseOut(mMock->mOutBufMap[idx], PPUtil::OutType::RECORD);
          } else if ( idx == TEST_FD ) {
            sfpOutG.mFD = parseOut(mMock->mOutBufMap[idx], PPUtil::OutType::FD);
          } else {
            sfpOutG.mExtra.push_back(parseOut(mMock->mOutBufMap[idx],
                                              PPUtil::OutType::UNKNOWN));
          }
      }
      if (t.p2sGID == metaOutG) {
        IMetadata* halMeta = new IMetadata();
        sfpOutG.mAppOut = halMeta;
        IMetadata* appMeta = new IMetadata();
        sfpOutG.mHalOut = appMeta;
      }
    }
  }

  // in
  ClipInfo clipInfo = ClipInfo(sensorSize, MRect(point, sensorSize));
  for (MUINT32 sID = 0 ; sID < sensorNum ; sID++) {
    SFPIO::SensorIn& sfpIn = sfpio.mSensorIn[SENSOR_ID(sID)];
    if ( mMock->mInBufMap.count(TEST_IN_RESIZED) )
      sfpIn.mYUV1 =
              SFPIO::In(mMock->getImgCBHolder(TEST_IN_RESIZED), clipInfo);
    if ( mMock->mInBufMap.count(TEST_IN_RESIZED_R2) )
      sfpIn.mYUV2 =
              SFPIO::In(mMock->getImgCBHolder(TEST_IN_RESIZED_R2), clipInfo);
    if ( mMock->mInBufMap.count(TEST_IN_RESIZED_R3) )
      sfpIn.mYUV3 =
              SFPIO::In(mMock->getImgCBHolder(TEST_IN_RESIZED_R3), clipInfo);
    if ( mMock->mInBufMap.count(TEST_IN_RESIZED_R4) )
      sfpIn.mYUV4 =
              SFPIO::In(mMock->getImgCBHolder(TEST_IN_RESIZED_R4), clipInfo);
    if ( mMock->mInBufMap.count(TEST_IN_ME0) )
      sfpIn.mME_curr =
              SFPIO::In(mMock->getImgCBHolder(TEST_IN_ME0), clipInfo);
    if ( mMock->mInBufMap.count(TEST_IN_ME0) )
      sfpIn.mME_prev =
              SFPIO::In(mMock->getImgCBHolder(TEST_IN_ME0), clipInfo);

    IMetadata* appMeta = Utility::prepareMetaData(sAppMetaFilename,
                                                  mMock->mTestDataType);
    appInMetaList.push_back(appMeta);
    IMetadata* halMeta = Utility::prepareMetaData(sHalMetaFilename,
                                                  mMock->mTestDataType);
    halInMetaList.push_back(halMeta);
    IMetadata* P1AppMeta = Utility::prepareMetaData(sP1AppMetaFilename,
                                                    mMock->mTestDataType);
    P1appInMetaList.push_back(P1AppMeta);

    sfpIn.mAppIn = appMeta;
    sfpIn.mHalIn = Utility::makeMetaCBHolder(halMeta);
    sfpIn.mP1App = Utility::makeMetaCBHolder(P1AppMeta);
  }

  struct InTable {
        SFPIO::GroupID sfpGID;
        GroupID p2sGID;
  } inTable[] = {
        {SFPIO::GroupID::IN_A, GroupID_A},
        {SFPIO::GroupID::IN_B, GroupID_B},
  };
  for (const InTable& t : inTable) {
    if (genIn.count(t.p2sGID)) {
      TestMainIn p2sInG = genIn.at(t.p2sGID);
      SFPIO::InGroup& sfpInG = sfpio.mGroupIn[t.sfpGID];
      SENSOR_ID sID = SENSOR_ID(p2sInG.mSensorID);
      SFPIO::SensorIn& sensorIn = sfpio.mSensorIn[sID];
      sfpInG.mSensor = sID;
      sfpInG.mF0 = SFPIO::In(mMock->getImgCBHolder(p2sInG.mF0), clipInfo);
      sfpInG.mF1 = SFPIO::In(mMock->getImgCBHolder(p2sInG.mF1), clipInfo);
      if (p2sInG.mME0 != SFPTestBufType::TEST_NO_IMG)
        sfpInG.mME_curr =
                   SFPIO::In(mMock->getImgCBHolder(p2sInG.mME0), clipInfo);

      if (p2sInG.mME0 != SFPTestBufType::TEST_NO_IMG)
        sfpInG.mME_prev = sensorIn.mME_prev;
      sfpInG.mAppIn = sensorIn.mAppIn;
      sfpInG.mHalIn = sensorIn.mHalIn;
      sfpInG.mP1App = sensorIn.mP1App;
    }
  }

  // Create P2Pack
  const MUINT32 mainID = 0;
  Feature::ILog log = Feature::makeSensorLogger("SFPCommonTest", 0, mainID);
  Feature::ILog frameLog = Feature::makeFrameLogger(log, reqNo, reqNo, reqNo);
  std::shared_ptr<P2InfoObj> infoObj = std::make_shared<P2InfoObj>(log);
  infoObj->addSensorInfo(log, mainID);
  infoObj->mConfigInfo.mMainSensorID = mainID;
  std::shared_ptr<P2DataObj> dataObj = std::make_shared<P2DataObj>(log);
  param->mP2Pack = P2Pack(frameLog, infoObj, dataObj);

  // Create Slave param & VarMap
  param->mBasicData.mMasterID = SENSOR_ID(mainID);
  for (MUINT32 sID = 1; sID < sensorNum; sID++) {
    param->mBasicData.mSlaveID = SENSOR_ID(sID);
  }
}

SFPRequestCreater::~SFPRequestCreater() {
  for (IMetadata* meta : halInMetaList)
    delete meta;
  for (IMetadata* meta : appInMetaList)
    delete meta;
  for (IMetadata* meta : P1appInMetaList)
    delete meta;
}

// **************************************************************
// DualCamMFPipeCBHandlerBase
// **************************************************************
MUINT32 SFPCBHandlerBase::waitForDesiredCount(
    MUINT32 desiredCount,
    std::chrono::milliseconds timeout) {
  const auto startWaitTime = std::chrono::system_clock::now();
  std::chrono::milliseconds waitedTime(0);
  MUINT32 currentCount(0);
  while (true) {
    waitedTime = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now() - startWaitTime);
    currentCount = getReceivedEventCount();
    if (desiredCount == currentCount) {
      MY_LOGD(
          "wait for desired count completed, count: %d (%d), waitedTime: %lld "
          "(%lld) ms.",
          currentCount, desiredCount, waitedTime.count(), timeout.count());
      break;
    } else if (waitedTime.count() < timeout.count()) {
      MY_LOGD(
          "wait for desired count, count: %d (%d), waitedTime: %lld (%lld) ms.",
          currentCount, desiredCount, waitedTime.count(), timeout.count());
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    } else {  // wait timeout
      MY_LOGD(
          "wait for desired count timeout, count: %d (%d), waitedTime: %lld "
          "(%lld) ms.",
          currentCount, desiredCount, waitedTime.count(), timeout.count());
      break;
    }
  }
  return currentCount;
}

const char* SFPCBHandlerBase::toString(FeaturePipeParam::MSG_TYPE eventType) {
  switch (eventType) {
    case FeaturePipeParam::MSG_FRAME_DONE:
      return "MSG_FRAME_DONE";
    case FeaturePipeParam::MSG_DISPLAY_DONE:
      return "MSG_DISPLAY_DONE";
    case FeaturePipeParam::MSG_RSSO_DONE:
      return "MSG_RSSO_DONE";
    case FeaturePipeParam::MSG_FD_DONE:
      return "MSG_FD_DONE";
  }
  return "UNKNOWN";
}

MVOID SFPCBHandlerBase::dumpBuffer(MINT32 reqNo, const SFPIO& ioMap) {
  MUINT32 sID = mSensorIds[0];
  for (auto&& group : ioMap.mGroupOut) {
      if (group.second.mDisplay.isValid()) {
        Utility::dumpBuffer(reqNo, group.second.mDisplay.mBuffers[0],
                            "%d_%d_%s_%s", sID, group.first, "gen", "disp");
      }
      if (group.second.mRecord.isValid()) {
        Utility::dumpBuffer(reqNo, group.second.mRecord.mBuffers[0],
                            "%d_%d_%s_%s", sID, group.first, "gen", "video");
      }
  }
}

MVOID NSFeaturePipe::SFPCBHandlerBase::checkBufferContent(MINT32 reqNo,
                                           const SFPIO& ioMap) {
  MUINT32 sID = mSensorIds[0];
  for (auto&& group : ioMap.mGroupOut) {
    if (group.second.mDisplay.isValid()) {
      MBOOL bufEmpty =
        Utility::isBufferEmpty(group.second.mDisplay.mBuffers[0], mCmpBuf);
      MY_LOGD("%d_%s_%s, buffer empty (%d)", group.first,
              "gen", "disp", bufEmpty);
      if (bufEmpty)
        printf("!!!!! %d_%s_%s, buffer not filled!!\n", group.first,
               "gen", "disp");
      EXPECT_EQ(bufEmpty, MFALSE);
    }
     if (group.second.mRecord.isValid()) {
      MBOOL bufEmpty =
        Utility::isBufferEmpty(group.second.mRecord.mBuffers[0], mCmpBuf);
      MY_LOGD("%d_%s_%s, buffer empty (%d)", group.first,
              "gen", "video", bufEmpty);
      if (bufEmpty)
        printf("!!!!! %d_%s_%s, buffer not filled!!\n", group.first,
               "gen", "video");
      EXPECT_EQ(bufEmpty, MFALSE);
    }
  }
}
//********************************************
// StressTestEventCBHandler
//********************************************
MBOOL NSFeaturePipe::StressTestEventCBHandler::onEvent(
                        FeaturePipeParam::MSG_TYPE eventType,
                        FeaturePipeParam& param) {
  MINT32 reqNo = param.getVar<MINT32>(SFP_VAR::TEST_REQ_NO_STR, -1);
  MY_LOGD("receive req., #: %d, type: %s", reqNo, toString(eventType));
  if (eventType == FeaturePipeParam::MSG_FRAME_DONE) {
    MUINT32 newCount = mCompletedCount++;
    MY_LOGD("update complete count: %d (%s)", newCount, toString(eventType));
      if (mDumpBuffer) {
        dumpBuffer(reqNo, param.mSFPIO);
      }
      if (mCheckBufferContent) {
        checkBufferContent(reqNo, param.mSFPIO);
      }
  }
  return true;
}

// **************************************************************
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
