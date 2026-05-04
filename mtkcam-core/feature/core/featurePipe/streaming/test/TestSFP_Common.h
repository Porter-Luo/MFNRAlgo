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
#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_TEST_TESTSFP_COMMON_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_TEST_TESTSFP_COMMON_H_

#include <gtest/gtest.h>

#include <atomic>
#include <functional>
#include <fstream>
#include <list>
#include <random>
#include <thread>
#include <vector>
#include <utility>
#include <map>
#include <memory>
#include <string>

#include "mtkcam-interfaces/def/ImageFormat.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "feature/core/featurePipe/core/include/BufferPool_t.h"
#include "feature/core/featurePipe/core/include/IIBuffer.h"
#include "mtkcam-core/feature/featurePipe/IStreamingFeaturePipe.h"
#include "mtkcam-core/feature/featurePipe/SFPIO_type.h"
#include "MDPWrapper.h"

using NSCam::Feature::P2Util::P2IO;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

enum GroupID { GroupID_A, GroupID_B, GroupID_MAX };

// for testdata folder name parsing
enum SFPTestDataType {
  CAPTURE_MODE,
  VIDEO_MODE
};

inline const char* toName(SFPTestDataType type) {
  switch (type) {
  case SFPTestDataType::CAPTURE_MODE:     return "CaptureMode";
  case SFPTestDataType::VIDEO_MODE:       return "VideoMode";
  default:                                return "NA";
  }
}

//********************************************
// Utility
//********************************************
class Utility {
 public:
  static void periodicCall(
      std::chrono::seconds totalTime,
      std::function<void(std::chrono::seconds waitedTime)> func);

  template <typename T>
  static T getRandomNumber(T a, T b);

  static std::shared_ptr<mcam::IImageBuffer> createImageBufferFromFile(
      const mcam::IImageBufferAllocator::ImgParam imgParam,
      const char* path,
      const char* name,
      MINT usage);
  static std::shared_ptr<mcam::IImageBuffer> createEmptyImageBuffer(
      const mcam::IImageBufferAllocator::ImgParam imgParam,
      const char* name,
      MINT usage);
  static MVOID dumpBuffer(MINT32 frameNo,
                          mcam::IImageBuffer* buffer,
                          const char* fmt,
                          ...);
  static MBOOL isBufferEmpty(mcam::IImageBuffer* buffer, void* emptyBuf);

  static IMetadata* prepareMetaData(std::string name,
                                    SFPTestDataType testDataType);
  static std::shared_ptr<P2CBMetaHandler> makeMetaCBHolder(IMetadata* meta);
  static std::string getFileFolder(SFPTestDataType testDataType);

 private:
  inline static const std::string rootPath = "/vendor/bin/testdata/";
};

template <typename T>
T Utility::getRandomNumber(T a, T b) {
  static std::random_device rd;
  static std::mt19937 gen(rd());

  std::uniform_int_distribution<T> dis(a, b);
  return dis(gen);
}

//********************************************
// SFPDataMock
//********************************************
enum SFPTestBufType {
  // in
  TEST_NO_IMG,
  TEST_IN_REPROCESS,
  TEST_IN_REPROCESS2,
  TEST_IN_MAIN_IMG_START,
  // === Main input (MIRROR ID Use) ===
  TEST_IN_OPAQUE,
  TEST_IN_FULL,
  TEST_IN_RESIZED,
  TEST_IN_RESIZED_R2,
  TEST_IN_RESIZED_R3,
  TEST_IN_RESIZED_R4,
  TEST_IN_RESIZED_R5,
  TEST_IN_ME0,
  TEST_IN_FE,
  TEST_IN_DEPTH,
  TEST_IN_AI_STREAM,
  TEST_IN_P1STT,
  TEST_TestIn_COUNT,
  // out
  TEST_FD,
  TEST_DISP,
  TEST_DISP_R,
  TEST_REC,
  TEST_TestOut_COUNT
};

struct TestMainIn {
  MUINT32 mSensorID = INVALID_SENSOR_ID;
  SFPTestBufType mF0 = SFPTestBufType::TEST_NO_IMG;
  SFPTestBufType mF1 = SFPTestBufType::TEST_NO_IMG;
  SFPTestBufType mME0 = SFPTestBufType::TEST_NO_IMG;
  SFPTestBufType mExtF0 = SFPTestBufType::TEST_NO_IMG;
  SFPTestBufType mExtF1 = SFPTestBufType::TEST_NO_IMG;
};

struct InTable {
    MSize size;
    EImageFormat format;
    MBOOL alignPixel;
};

struct OutTable {
    MSize size;
    EImageFormat format;
    MUINT32 trans;
    MRectF cropSize;
};

class SFPTestIn {
 public:
  SFPTestIn() {}
  SFPTestIn(MUINT32 _type, std::shared_ptr<IBufferPool> _pool, MSize size)
      : mType(_type), mPool(_pool) {
    mBuffer = mPool->requestIIBuffer();
    mBuffer->setExtParam(size);
  }
  ~SFPTestIn() { mBuffer = NULL; }

  std::shared_ptr<IIBuffer> getBuffer() const { return mBuffer; }

  mcam::IImageBuffer* getImgBuffer() const {
    if (mBuffer != NULL)
      return mBuffer->getBufPtr();
    return NULL;
  }

  MSize getImgSize() const {
    if (mPool != NULL)
      return mPool->getImageSize();
    return MSize(0, 0);
  }

  MUINT32 mType;
  std::shared_ptr<IBufferPool> mPool;
  std::shared_ptr<IIBuffer> mBuffer;
};

class SFPTestOut {
 public:
  SFPTestOut() {}

  SFPTestOut(MUINT32 _type, std::shared_ptr<IBufferPool> _pool,
             MUINT32 _trans, MRectF _cropSize)
      : mType(_type), mTrans(_trans), mCrop(_cropSize), mPool(_pool) {
    mBuffer = mPool->requestIIBuffer();
  }

  ~SFPTestOut() { mBuffer = NULL; }

  mcam::IImageBuffer* getImgBuffer() const {
    if (mBuffer != NULL)
      return mBuffer->getBufPtr();
    return NULL;
  }

  MSize getImgSize() const {
    if (mBuffer != NULL)
      return mBuffer->getImgSize();
    return MSize(0, 0);
  }

  MUINT32 mType;
  MUINT32 mTrans;
  MUINT32 mSensorId = 0;
  MRectF mCrop = MRectF(0, 0);
  std::shared_ptr<IBufferPool> mPool;
  std::shared_ptr<IIBuffer> mBuffer;
};

class SFPDataMock {
 public:
  SFPDataMock(std::map<MUINT32, InTable> _inTable,
              std::map<MUINT32, OutTable> _outTable,
              SFPTestDataType testDataType,
              bool isSecure = false)
    : mTestDataType(testDataType), mIsSecure(isSecure),
      mInTable(_inTable), mOutTable(_outTable) {
      initImgBuf();
      createInputFile();
  }
  ~SFPDataMock() {}

 public:
  SFPDataMock(SFPDataMock const&) = delete;
  void operator=(SFPDataMock const&) = delete;

 public:
  mcam::IImageBuffer* getImgBuf(MUINT32 type) {
    if (type < TEST_TestIn_COUNT)
      return mInBufMap.at(type).getImgBuffer();
    else
      return mOutBufMap.at(type).getImgBuffer();
  }

  void readBackImg(MUINT32 index, std::string filePath);
  void createInputFile();
  std::shared_ptr<P2CBHandler> getImgCBHolder(MUINT32 type);

  // param
  SFPTestDataType mTestDataType;
  bool mIsSecure;

  // in
  std::map<MUINT32, InTable> mInTable;
  std::map<MUINT32, SFPTestIn> mInBufMap;
  std::map<MUINT32, std::shared_ptr<P2CBHandler>> mInBufHolder;

  // out
  std::map<MUINT32, OutTable> mOutTable;
  std::map<MUINT32, SFPTestOut> mOutBufMap;
  MUINT32 mMaxPlaneSize = 0;

 private:
  void initImgBuf();

  const char* sMain1FSFilename =
      "/sdcard/SFP/test/BID_INPUT_FSRAW_1_4208x3120_5260_3.raw";
  const char* sMain2FSFilename =
      "/sdcard/SFP/test/BID_INPUT_FSRAW_2_4208x3120_5260_3.raw";
  const char* sMain1RSFilename =
      "/sdcard/SFP/test/BID_INPUT_RSRAW_1_1920x1248_3600_0.raw";
  const char* sMain2RSFilename =
      "/sdcard/SFP/test/BID_INPUT_RSRAW_2_1920x1248_3600_0.raw";
  const char* sLCSO1Filename =
      "/sdcard/SFP/test/BID_LCSO_1_BUF_384x384_768.yuv";
  const char* sLCSO2Filename =
      "/sdcard/SFP/test/BID_LCSO_2_BUF_384x384_768.yuv";
};

//********************************************
// SFPRequestCreater
//********************************************
class SFPRequestCreater {
 public:
  explicit SFPRequestCreater(std::shared_ptr<SFPDataMock>& mock)
           : mMock(mock) {
    std::string fileFolder = Utility::getFileFolder(mMock->mTestDataType);
    std::string fileList = fileFolder + "files.txt";
    std::ifstream ifs(fileList, std::ios::in);
    std::string str;
    while (ifs >> str) {
      if (str.find("-AppMeta_") != std::string::npos)
        sAppMetaFilename = str;
      else if (str.find("-HalMeta_") != std::string::npos)
        sHalMetaFilename = str;
      else if (str.find("-P1AppMeta_") != std::string::npos)
        sP1AppMetaFilename = str;
    }
  }
  virtual MVOID createRequest(std::shared_ptr<FeaturePipeParam> param,
                              MUINT32 sensorNum,
                              std::map<GroupID, std::list<MUINT32>>& genOut,
                              std::map<GroupID, TestMainIn>& genIn);
  virtual ~SFPRequestCreater();

  MUINT32 reqNo = 0;
  std::vector<IMetadata*> halInMetaList;
  std::vector<IMetadata*> appInMetaList;
  std::vector<IMetadata*> P1appInMetaList;
  MUINT32 getMaxPlaneSize() {
    return (mMock != NULL) ? mMock->mMaxPlaneSize : 0;
  }

 private:
  std::shared_ptr<SFPDataMock> mMock;
  std::string sAppMetaFilename;
  std::string sP1AppMetaFilename;
  std::string sHalMetaFilename;
};

//********************************************
// DualCamMFPipeCBHandlerBase
//********************************************
class SFPCBHandlerBase {
 public:
  explicit SFPCBHandlerBase(MUINT32 maxPlaneSize, bool isSecure) :
    mCompletedCount(0) {
    mCheckBufferContent = isSecure ? MFALSE : MTRUE;
    mCmpBuf = malloc(maxPlaneSize);
    memset(mCmpBuf, 0, maxPlaneSize);
  }

  virtual ~SFPCBHandlerBase() {
    if (mCmpBuf != NULL)
      free(mCmpBuf);
  }

  MUINT32 getReceivedEventCount() { return mCompletedCount; }
  MUINT32 waitForDesiredCount(MUINT32 desiredCount,
                              std::chrono::milliseconds timeout);
  virtual MBOOL onEvent(FeaturePipeParam::MSG_TYPE msg,
                        FeaturePipeParam& param) = 0;

  MBOOL mDumpBuffer = MFALSE;
  MBOOL mCheckBufferContent = MTRUE;
  std::vector<MUINT32> mSensorIds;

 protected:
  const char* toString(FeaturePipeParam::MSG_TYPE eventType);
  MVOID dumpBuffer(MINT32 reqNo, const SFPIO& ioMap);
  MVOID checkBufferContent(MINT32 reqNo, const SFPIO& ioMap);
  void* mCmpBuf = NULL;

 protected:
  std::atomic<MUINT32> mCompletedCount;
};
//********************************************
// StressTestEventCBHandler
//********************************************
class StressTestEventCBHandler : public SFPCBHandlerBase {
 public:
  explicit StressTestEventCBHandler(MUINT32 maxPlaneSize, bool isSecure)
      : SFPCBHandlerBase(maxPlaneSize, isSecure) {}
  MBOOL onEvent(FeaturePipeParam::MSG_TYPE msg,
                FeaturePipeParam& param) override;
};
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
//********************************************
#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_TEST_TESTSFP_COMMON_H_
