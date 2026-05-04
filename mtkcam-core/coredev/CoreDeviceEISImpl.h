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
/* MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef COREDEV_COREDEVICEEISIMPL_H_
#define COREDEV_COREDEVICEEISIMPL_H_

#include <math.h>
#include <semaphore.h>
#include <stdint.h>

#include <condition_variable>
#include <list>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <utility>
#include <vector>
#include <queue>
#include <string>
#include <thread>

#include "CoreDeviceBase.h"
#include "MTKEisPlus.h"
#include "MTKGyro.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/feature/eis/eis_type.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"
#include "mtkcam-interfaces/utils/exif/IBaseCamExif.h"
#include "mtkcam-interfaces/feature/featurepolicy/db_handler.h"

struct NVRAM_CAMERA_FEATURE_STRUCT_t;
class EisHalMgr;

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {
class JpegEncodeThread;

enum EISQ_ACTION {
  EISQ_ACTION_NO,
  EISQ_ACTION_PUSH,
  EISQ_ACTION_RUN,
  EISQ_ACTION_STOP,
};

struct CoreEIS_SensorInfo {
  MUINT32 mSensorDev = 0;
  MINT64 mtRSTime = 0;
  MUINT32 mSensorPixelClock = 0;
  MUINT32 mSensorLinePixel = 0;
  MUINT32 mDefWidth = 0;
  MUINT32 mDefHeight = 0;
  MUINT32 mDefCrop = 0;
  MDOUBLE mGISParameter[6];
  SensorCropWinInfo mSensorCropInfo;

  CoreEIS_SensorInfo() { memset(mGISParameter, 0, sizeof(mGISParameter)); }
};

class CoreDeviceEISImpl : public CoreDeviceBase {
 public:
  virtual ~CoreDeviceEISImpl();
  explicit CoreDeviceEISImpl(int32_t id);

  int32_t configureCore(InternalStreamConfig const& config,
    ConfigResult& result) override;
  int32_t processReqCore(int32_t reqNo,
                         vector<shared_ptr<RequestData>> reqs) override;
  int32_t closeCore() override;

 private:
  struct CoreEIS_Config {
    MUINT32 imgiW = 0;
    MUINT32 imgiH = 0;
    MUINT32 warpOutW = 0;
    MUINT32 warpOutH = 0;
    MUINT32 sensorMode = 0;
    MUINT32 process_mode = 0;
    MUINT32 process_idx = 0;

    MSize sensorSize;
    MSize scaledIIRSize;
    MINT32 rrzCropW = 0;
    MINT32 rrzCropH = 0;
    MINT32 rrzCropX = 0;
    MINT32 rrzCropY = 0;
    MINT32 warpPrecision = 5;
    MINT32 EIS_standard_en = 0;
    MINT32 EIS_advance_en = 0;
    MINT32 fps = 0;
    MINT32 firFilter = MTK_POSTPROCDEV_EIS_FIR_FILTER_PRESERVE;
    MINT64 timestamp = 0;
    // FIXME: calcualte eis ratio by output size
    MFLOAT eisWidthRatio = 0;
    MFLOAT eisHeightRatio = 0;

    // AE related
    MINT32 iso = 0;
    MINT32 gain = 0;
    MINT64 expTime = 0;
    MINT64 longExpTime = 0;

    // for source dump
    MINT32 recordNo = 0;
    MINT32 sourceDumpIdx = 0;
    MINT32 quickDump = 0;
    MINT32 requestNo = 0;
  };

  struct BitTrueData {
    enum DataType {
      TYPE_WARPMAP_R,
      TYPE_WARPMAP_P,
      TYPE_EISPROC,
      TYPE_RSC,
      TYPE_GYROPROC,
      TYPE_EISENV,
      TYPE_GETPROC,
      TYPE_GYROINIT,
      TYPE_FSC,
      TYPE_ASSIST,
      TYPE_OIS,
      TYPE_COUNT
    };

    BitTrueData()
        : eisResult(NULL),
          eisProcInfo(NULL),
          gyroResult(NULL),
          gyroProcData(NULL),
          eisPlusAlgoInitData(NULL),
          eisPlusGetProcData(NULL),
          gyroInitInfo(NULL),
          fscData(NULL) {}
    EIS_PLUS_RESULT_INFO_STRUCT* eisResult;
    EIS_PLUS_SET_PROC_INFO_STRUCT* eisProcInfo;
    GYRO_MV_RESULT_INFO_STRUCT* gyroResult;
    GYRO_SET_PROC_INFO_STRUCT* gyroProcData;
    EIS_PLUS_SET_ENV_INFO_STRUCT* eisPlusAlgoInitData;
    EIS_PLUS_GET_PROC_INFO_STRUCT* eisPlusGetProcData;
    GYRO_INIT_INFO_STRUCT* gyroInitInfo;
    FSC_PACKAGE* fscData;
    MINT32 mwRequestNo = 0;
    MBOOL isOIS = false;
  };

  bool Meta2CropAndDstSize(
      const IMetadata::IEntry& entry,
      std::unordered_map<StreamId_T, std::pair<MRect, MSize>>& tbl);
  bool configMTKEis();
  bool doMTKEis();
  bool extractParams(const std::shared_ptr<RequestData>& req);
  // TBD: calculate separate W/H ratio
  bool calcEisRatio();
  MERROR processWarpmap();
  MERROR prepareTempMap();
  void performEisCallback();
  void performEisCallback_FIR();
  EISAlgMode getAlgMode();

  MERROR setAlgMode();
  MERROR shrinkIIRMap();
  MERROR flush();
  std::string dumpFIRFilter(const MINT32 firFilter);
  std::string dumpFIRState(const MINT32 firState);
  std::string dumpEISQAction(const EISQ_ACTION action);
  MVOID startSourceDump();
  MVOID stopSourceDump();

  std::shared_ptr<IImageBufferHeap> mPrvMapHeap = NULL;
  std::shared_ptr<IImageBufferHeap> mRecMapHeap = NULL;
  std::shared_ptr<IImageBuffer> mAlgPrvMap = NULL;
  std::shared_ptr<IImageBuffer> mAlgRecMap = NULL;
  std::shared_ptr<IImageBuffer> mScaledMap = NULL;
  std::shared_ptr<IImageBuffer> mTempPrvMap = NULL;
  std::shared_ptr<IImageBuffer> mTempRecMap = NULL;
  std::queue<std::shared_ptr<IImageBufferHeap>> mRecMapHeapQ;
  std::shared_ptr<JpegEncodeThread> mJpegEncodeThread = NULL;

  CoreEIS_Config mEisCfg;
  std::queue<MINT32> mReqNoQueue;

  int32_t mId = 0;
  bool mGyroConfiged = false;
  bool mEisConfiged = false;
  bool mEnablePrvEis = true;
  bool mEnableEisQ = false;
  bool mNeedFlush = false;
  MUINT32 mDebugDump = 0;
  MUINT32 mSensorIdx = 0;
  MUINT32 mReqNo = 0;
  MUINT32 mEisMaxQSize = 0;
  MUINT32 mEisQCount = 0;
  MINT32 mPrvMapStrmId = -1;
  MINT32 mRecMapStrmId = -1;
  MINT32 mWMapStrideW = 0;
  MINT32 mDebugMode = 0;
  MINT32 mQuickDump = 0;
  MINT32 mSourceDumpIdx = 0;
  MINT32 mMVWidth = 0;
  MINT32 mMVHeight = 0;
  MSize mScaledIIRSize;
  EISQ_ACTION mAction = EISQ_ACTION_NO;
  EISAlgMode mAlgMode = EISALG_QUEUE_NONE;
  FILE* mpSourceDumpFp = NULL;
  FILE* mpDumpVersionFp = NULL;
  FILE* mpCalibrationFp = NULL;
  FILE* mpGyroResultFp = NULL;
  NSCam::FeaturePolicy::DBHandler* mDBHandler = NULL;
  EISDBData::EISTuning* mEisTuning = NULL;
  EISDBData::GISCalTuning* mGisCalTuning = NULL;
  EISDBData::OISCalTuning* mOisCalTuning = NULL;
  EISDBData::EISOptGeoCalTuning* mEisOptGeoCalTuning = NULL;
  EIS_HAL_CONFIG_DATA mHalParam;
  std::shared_ptr<EisHalMgr> mEisHalMgr = NULL;
  std::vector<uint32_t> mActiveCameras;

  MINT64 mSleepTime = 0;
  MFLOAT mFocalLength = 0;
  int64_t mWMapStreamId = -1;
};

class JpegEncodeThread : public std::enable_shared_from_this<JpegEncodeThread> {
 protected:
  struct ProtectT {};

 public:
  static std::shared_ptr<JpegEncodeThread> getInstance(
      const MSizeF& finalCrop,
      const char* filename = NULL);

  MBOOL compressJpeg(const std::shared_ptr<IImageBuffer>& sourceBuffer);
  MBOOL compressJpeg(const mcam::IImageBuffer* srcBuffer);
  JpegEncodeThread(const ProtectT& protectT,
                   const MSizeF& finalCrop,
                   const char* filename = NULL);
  virtual ~JpegEncodeThread();

 private:
  class WorkThread {
    friend class JpegEncodeThread;

   public:
    explicit WorkThread(const std::shared_ptr<JpegEncodeThread>& outer)
        : wpEncoder(outer) {}
    virtual ~WorkThread() {}
    void run(const char* name);
    void requestExit();

   private:
    void threadEntry();
    bool readyToRun();
    bool threadLoop();
    void join();

    std::queue<std::shared_ptr<IImageBuffer> > mFullImgQueue;
    std::weak_ptr<JpegEncodeThread> wpEncoder;
    std::condition_variable mFullImgCond;
    std::mutex mFullImgLock;
    std::thread mThread;
    std::atomic_bool mContinue = true;
    std::string mThreadName;
  };

  class jpg_encode_params {
   public:
    // buffer
    mcam::IImageBuffer* pSrc = NULL;
    mcam::IImageBuffer* pDst = NULL;

    // settings
    MUINT32 transform = 0;
    MUINT32 isSOI = 0;
    MUINT32 quality = 0;
    MUINT32 codecType = 0;
    size_t bsOffset = 0;
    MRect crop;
  };

  bool init();

  bool prepareDumpBuffers(MUINT32 width, MUINT32 height, EImageFormat format);
  std::shared_ptr<mcam::IImageBuffer> getFullImgFromPool();
  int releaseFullImgToPool(std::shared_ptr<mcam::IImageBuffer> buf);
  int destroyFullImgPool();

  bool makeExifHeader(MUINT32 width,
                      MUINT32 height,
                      MUINT8* exifBuf,
                      size_t* exifSize);

  bool encode(const std::shared_ptr<IImageBuffer>& srcBuf);

  mutable std::mutex mPoolLock;
  std::condition_variable mPoolCond;
  static std::mutex sSingletonLock;
  static std::weak_ptr<JpegEncodeThread> sEncoder;
  std::string mFilePath;
  std::shared_ptr<mcam::IImageBuffer> mpJpegBuf = NULL;
  std::shared_ptr<WorkThread> mpThread = NULL;
  // FIXME
  // std::shared_ptr<IBufferPool> mpFullImgPool = NULL;
  std::vector<shared_ptr<mcam::IImageBuffer>> mpFullImgPool;
  mcam::IImageBufferAllocator* mpAllocator = NULL;
  MUINT8 mExifBuf[DBG_EXIF_SIZE] = {0};
  FILE* mpJpegFp = NULL;
  MSizeF mFinalCrop;
  MSize mStrideSize;
  size_t mExifSize = 0;
  bool mCropInfoSet = false;
  MUINT32 mFrameNum = 0;
  MUINT32 mMaxBufNum = 0;
  MUINT32 mJpegDebugDump = 0;
};

};      // namespace model
};      // namespace CoreDev
};      // namespace v3
};      // namespace NSCam
#endif  // COREDEV_COREDEVICEEISIMPL_H_
