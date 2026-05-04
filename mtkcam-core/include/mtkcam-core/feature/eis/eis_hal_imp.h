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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 *RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 *"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
 *IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
 *FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
 *ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
 *USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
 *TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 *MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION,
 *     TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY
 *SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
 *SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/

/**
 * @file eis_hal_imp.h
 *
 * EIS Hal Implementation Header File
 *
 */

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_EIS_EIS_HAL_IMP_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_EIS_EIS_HAL_IMP_H_

#include <memory>
#include <queue>
#include <vector>
#include <set>
#include <map>
#include <unordered_map>

#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/feature/eis/eis_hal.h"
#include "mtkcam-interfaces/feature/featurepolicy/db_handler.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/sys/sensor_type.h"

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

#define MAX_MEMORY_SIZE (40)
#define TSRECORD_MAXSIZE (108000)
#define EIS_ACCELEROMETER (1)
#define EIS_GYROSCOPE (2)
#define GYRO_DATA_PER_FRAME (100)
#define MAX_SENSOR_ID (10)

#define MAIN_SENSOR_ID 0
#define FRONT_SENSOR_ID 1
#define ULTRAWIDE_SENSOR_ID 2
#define TELE_SENSOR_ID 3

typedef struct EIS_GyroRecord_t {
  MINT32 id;
  MFLOAT x;
  MFLOAT y;
  MFLOAT z;
  MINT64 ts;
} EIS_GyroRecord;

class EIS_SensorInfo {
 public:
  MUINT32 mUsed;
  MUINT32 mSensorDev;
  MINT64 mtRSTime;
  MUINT32 mSensorPixelClock;
  MUINT32 mSensorLinePixel;
  MUINT32 mDefWidth;
  MUINT32 mDefHeight;
  MUINT32 mDefCrop;
  MDOUBLE mRecordParameter[6];
  SensorCropWinInfo mSensorCropInfo;

  EIS_SensorInfo() {
    MUINT32 i;
    mUsed = 0;
    mSensorDev = 0;
    mtRSTime = 0;
    mSensorPixelClock = 0;
    mSensorLinePixel = 0;
    mDefWidth = 0;
    mDefHeight = 0;
    mDefCrop = 0;
    for (i = 0; i < 6; i++) {
      mRecordParameter[i] = 0;
    }
  }
};

typedef struct GyroEISStatistics_t {
  MINT32 eis_data[EIS_WIN_NUM * 4];
  MUINT64 ts;
} GyroEISStatistics;

namespace NSCam {
namespace Utils {
class SensorProvider;
}
}  // namespace NSCam

/**
 *@class EisHalImp
 *@brief Implementation of EisHal class
 */
class EisHalImp : public EisHal {
  template <const unsigned int>
  friend class EisHalObj;

 private:
  EisHalImp(const EisHalImp&);
  EisHalImp& operator=(const EisHalImp&);
  /**
   *@brief EisHalImp constructor
   */
  EisHalImp(const NSCam::EIS::EisInfo& eisInfo,
            const MUINT32& aSensorIdx);

  /**
   *@brief EisHalImp destructor
   */
  ~EisHalImp() {}

 public:
  /**
   *@brief Create EisHal object
   *@param[in] aSensorIdx : sensor index
   *@return
   *-EisHal object
   */
  static EisHal* GetInstance(const NSCam::EIS::EisInfo& eisInfo,
                             const MUINT32& aSensorIdx);

  /**
   *@brief Destroy EisHal object
   *@param[in] userName : user name,i.e. who destroy EIS object
   */
  virtual MVOID DestroyInstance(char const* userName);

  /**
   *@brief Initialization function
   *@param[in] aSensorIdx : sensor index
   *@return
   *-EIS_RETURN_NO_ERROR indicates success, otherwise indicates fail
   */
  virtual MINT32 Init();

  /**
   *@brief Unitialization function
   *@return
   *-EIS_RETURN_NO_ERROR indicates success, otherwise indicates fail
   */
  virtual MINT32 Uninit();

  /**
   *@brief Configure EIS
   *@details Use this API after pass1/pass2 config and before pass1/pass2
   *start
   *@param[in] aEisPass : indicate pass1 or pass2
   *@param[in] aEisConfig : EIS config data
   *@return
   *-EIS_RETURN_NO_ERROR indicates success, otherwise indicates fail
   */
  virtual MINT32 ConfigRSCMEEis(const EIS_HAL_CONFIG_DATA& aEisConfig,
                                const MUINT32 eisMode = 0,
                                const FSC_INFO_T* fscInfo = NULL);

  virtual MINT32 DoRSCMEEis(EIS_HAL_CONFIG_DATA* apEisConfig,
                            IMAGE_BASED_DATA* imgBaseData);

  /**
   *@brief Get EIS Plus Warp infomation
   *@param[in] aGridX : pointer to array
   *@param[in] aGridY : pointer to array
   */
  virtual MVOID SetEisPlusWarpInfo(MINT32* const aGridX,
                                   MINT32* const aGridY,
                                   MINT32* const aGridX_standard,
                                   MINT32* const aGridY_standard);
  virtual MVOID setCameraMVInfo(double* const prvMVBuf,
                                        double* const recMVBuf);
  virtual MVOID setEisImgSize(SIZE_SETTING_FROM_SENSOR_TO_EIS& info,
                                     const NSCam::MRect& warpInCrop,
                                     const NSCam::MSize& warpInSize,
                                     const SensorCropWinInfo& cropInfo,
                                     const NSCam::MSizeF& warpOutSize,
                                     const NSCam::MRectF& zoomROI,
                                     const MBOOL& isRecord);

  virtual MVOID setGyroImgSize(SENSOR_SIZE_INFO_GYROLIB& info,
                                      const NSCam::MRect& warpInCrop,
                                      const NSCam::MSize& warpInSize,
                                      const SensorCropWinInfo& cropInfo,
                                      const bool& sizeRefine);

  virtual MVOID configMVNumber(const EIS_HAL_CONFIG_DATA& apEisConfig,
                               MINT32* mvWidth,
                               MINT32* mvHeight);

  virtual MBOOL getEisTuningData(const NSCam::MSize prvImgSize);

  virtual MVOID startFlushPhase();

  virtual MVOID getPrvSwitchParam(
    EIS_TO_EIS__CAMERA_SWITCHING_PARAMS& param);

  virtual MVOID setPrvSwitchParam(
    EIS_TO_EIS__CAMERA_SWITCHING_PARAMS& param);

  virtual MVOID getRecSwitchParam(
    EIS_TO_EIS__CAMERA_SWITCHING_PARAMS& param);

  virtual MVOID setRecSwitchParam(
    EIS_TO_EIS__CAMERA_SWITCHING_PARAMS& param);

  virtual MVOID getGyroSwitchParam(
    GYRO_TO_GYRO__CAMERA_SWITCHING_PARAMS& param);

  virtual MVOID setGyroSwitchParam(
    GYRO_TO_GYRO__CAMERA_SWITCHING_PARAMS& param);

 private:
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
          flushResult(NULL),
          eisProcInfo(NULL),
          gyroResult(NULL),
          gyroProcData(NULL),
          eisPlusAlgoInitData(NULL),
          eisPlusGetProcData(NULL),
          gyroInitInfo(NULL),
          fscData(NULL) {}
    EIS_PLUS_RESULT_INFO_STRUCT* eisResult;
    EIS_PLUS_RESULT_INFO_STRUCT* flushResult;
    EIS_PLUS_SET_PROC_INFO_STRUCT* eisProcInfo;
    GYRO_MV_RESULT_INFO_STRUCT* gyroResult;
    GYRO_SET_PROC_INFO_STRUCT* gyroProcData;
    EIS_PLUS_SET_ENV_INFO_STRUCT* eisPlusAlgoInitData;
    EIS_PLUS_GET_PROC_INFO_STRUCT* eisPlusGetProcData;
    GYRO_INIT_INFO_STRUCT* gyroInitInfo;
    FSC_PACKAGE* fscData;
    EIS_FROM_SAT__INIT_PARAMS* satInitData = NULL;
    EIS_FROM_SAT__REALTIME_PARAMS* satRTData = NULL;
    MINT32 mwRequestNo = 0;
    MBOOL initFile = false;
    MBOOL isOIS = false;
    MBOOL inFlush = false;
  };

  /**
   *@brief Get sensor info
   *@return
   *-EIS_RETURN_NO_ERROR indicates success, otherwise indicates fail
   */
  MINT32 GetSensorInfo(MUINT32 sensorID);
  MINT32 CalcSensorTrs(MUINT32 sensorID, double rst);

  /**
   *@brief Get EIS2.0 customize info
   *@param[in] apEisConfig : EIS config data, mainly for pass2
   *@param[out] a_pTuningData : EIS_PLUS_TUNING_PARA_STRUCT
   */
  MVOID GetEisPlusCustomize(EIS_PLUS_TUNING_PARA_STRUCT* a_pTuningData,
                            const EIS_HAL_CONFIG_DATA* apEisConfig = NULL);

  /**
   *@brief Get EIS3.0 customize info
   *@param[in] apEisConfig : EIS config data, mainly for pass2
   *@param[out] a_pTuningData : EIS30_TUNING_PARA_STRUCT
   */
  MVOID GetEis30Customize(EIS30_TUNING_PARA_STRUCT* a_pTuningData,
                          const EIS_HAL_CONFIG_DATA* apEisConfig = NULL);

  /**
   *@brief Create IMem buffer
   *@param[in,out] memSize : memory size, will align to L1 cache
   *@param[in] bufCnt : how many buffer
   *@param[in,out] bufInfo : IMem object
   *@return
   *-EIS_RETURN_NO_ERROR indicates success, otherwise indicates fail
   */
  MINT32 CreateMemBuf(MUINT32 memSize,
                      std::shared_ptr<mcam::IImageBuffer>& spImageBuf);

  MINT32 EnableSensor();

  MINT32 CreateEISPlusAlgoBuf();
  MINT32 ConfigGyroAlgo(const EIS_HAL_CONFIG_DATA& aEisConfig,
                        const EIS_PLUS_SET_ENV_INFO_STRUCT& eisInitData);
  MINT32 ExecuteGyroAlgo(const EIS_HAL_CONFIG_DATA* apEisConfig,
                         const MINT64 frameTsBoot,
                         const MUINT32 aExpTime,
                         const MUINT32 aLExpTime,
                         GYRO_MV_RESULT_INFO_STRUCT& gyroMVresult,
                         IMAGE_BASED_DATA* imgBaseData = NULL);
  MVOID GetSensorData(const MUINT32 sensorIdx);
  MVOID dumpBitTrue(const BitTrueData& data);
  MVOID dumpCalibrationData();
  MVOID createSourceDumpFile(const EIS_HAL_CONFIG_DATA& aEisConfig);
  MVOID closeSourceDumpFile();
  MVOID parseEisDB(MUINT32 sensorId);
  MVOID flushWarpMap(EIS_FLUSH_DATA* flushData);
  MVOID centralCrop(
    NSCam::MSizeF inSize, NSCam::MSizeF warpoutSize,
    NSCam::MSizeF wmapSize, MUINT32 wmapStrideW,
    MINT32* gridX, MINT32* gridY);
  MVOID handleSatData(bool isInit, const IMAGE_BASED_DATA* satData,
    const EIS_HAL_CONFIG_DATA* apEisConfig);

  volatile MINT32 mUsers = 0;
  mutable std::mutex mLock;

  // EIS algo object
  MTKGyro* m_pGisAlg = NULL;
  MTKEisPlus* m_pEisPlusAlg = NULL;
  EIS_PLUS_SET_ENV_INFO_STRUCT mEisPlusAlgoInitData;
  EIS_PLUS_GET_PROC_INFO_STRUCT mEisPlusGetProcData;
  GYRO_INIT_INFO_STRUCT mGyroAlgoInitData;
  GYRO_SET_PROC_INFO_STRUCT mGyroSetProcData;
  EIS_PLUS_INIT_PARAM_STRUCT mEisPlusInitParam;
  // EISPlus result
  EIS_PLUS_RESULT_INFO_STRUCT mEisPlusResult;

  std::shared_ptr<mcam::IImageBuffer> m_pEisDbgBuf = NULL;
  std::shared_ptr<mcam::IImageBuffer> m_pEisPlusWorkBuf = NULL;
  std::shared_ptr<mcam::IImageBuffer> m_pGisWorkBuf = NULL;

  // EIS Plus Member Variable
  MUINT32 mWarpmapW = 0;
  MUINT32 mWarpmapH = 0;
  MINT32 mMVWidth = 0;
  MINT32 mMVHeight = 0;

  // member variable
  MUINT32 mIsEisConfig = 0;
  MUINT32 mIsEisPlusConfig = 0;
  MUINT32 mEisMode = 0;
  MINT32 mEISInterval = 2;
  MINT32 mOISInterval = 1;
  MINT32 mSourceDumpIdx = 0;
  MINT32 mPrevSrcDumpIdx = 0;

  FSC_INFO mFSCInfo;
  COORDINATE mWarpGrid[4];

  std::shared_ptr<NSCam::Utils::SensorProvider> mpSensorProvider = NULL;

  // Sensor Hal
  NSCam::IHalSensorList* m_pHalSensorList = NULL;
  NSCam::IHalSensor* m_pHalSensor = NULL;
  // 3A
  std::shared_ptr<mtk::hal3a::IHal3AAssist> m_p3aHal = NULL;

  NSCam::EIS::EisInfo mEisInfo;
  MUINT32 mSensorIdx;
  MUINT32 mSensorMode = 0;
  MBOOL mGyroEnable = MFALSE;
  MBOOL mAccEnable = MFALSE;
  MBOOL mOisEnable = MFALSE;
  MBOOL mAssistSensor = MFALSE;
  MBOOL mGyroReverse = MFALSE;
  MUINT64 mTsForAlgoDebug = 0;
  MBOOL mCentralCrop = MFALSE;
  MBOOL mBypassWaitGyro = MFALSE;
  MBOOL mOisLock = MFALSE;
  MINT32 mAlgoEisMode = ALGO_EIS50_MODE;
  MFLOAT mFocalLength = 0;
  MINT32 mSourceDump = 0;
  MINT32 mOisHallValid = 1;
  MINT32 mQuickDump = 0;
  MINT32 mStaggerNum = 0;
  MINT64 mFirstFrameTs = 0;
  MDOUBLE mTRS = 0;
  FILE* mpSourceDumpFp = NULL;
  FILE* mpOISFp = NULL;
  FILE* mpOISResultFp = NULL;
  FILE* mpAssistFp = NULL;
  FILE* mpRequestNoFp = NULL;
  FILE* mpDumpVersionFp = NULL;
  FILE* mpCalibrationFp = NULL;
  FILE* mpGyroResultFp = NULL;
  FILE* mwUKeyFp = NULL;
  FILE* mSatToEisInitFp = NULL;
  FILE* mSatToEisRTFp = NULL;
  MBOOL mDumpConfiged = MFALSE;
  MUINT32 mStreamOrder = 0;
  MUINT32 mDumpRMapCnt = 0;
  MUINT32 mFlushRMapCnt = 0;
  MUINT32 mDumpStatCnt = 0;
  MUINT32 mSizeInfoLog[BitTrueData::TYPE_COUNT] = {0};
  // workaround
  const MINT32 RowSliceNum = 19;
  NSCam::MSize mSensorFullSize;
  NSCam::FeaturePolicy::DBHandler* mDBHandler = NULL;
  EISDBData::EISTuning* mEisTuning = NULL;
  EISDBData::GISCalTuning* mGisCalTuning = NULL;
  EISDBData::OISCalTuning* mOisCalTuning = NULL;
  EISDBData::EISOptGeoCalTuning* mEisOptGeoCalTuning = NULL;
  EIS_FROM_SAT__INIT_PARAMS mSatInitParam;
  EIS_FROM_SAT__REALTIME_PARAMS mSatRTParam;
  MUINT mFacing = 0;

  MUINT32 mCurSensorIdx = 0;
  EIS_SensorInfo mSensorInfo[MAX_SENSOR_ID];
  std::unordered_map<uint32_t, int32_t> mOisMode;
  NSCam::Utils::eSensorType mOisType = NSCam::Utils::SENSOR_TYPE_SOIS_WIDE_DATA;
  std::vector<int32_t> mSensorFovList;

  static std::mutex sInstanceMutex;

  std::vector<MUINT64> mGyroTimestamp;
  std::vector<MDOUBLE> mGyroData;
  std::vector<MUINT64> mAccTimestamp;
  std::vector<MDOUBLE> mAccData;
  std::vector<MUINT64> mMagTimestamp;
  std::vector<MDOUBLE> mMagData;
  std::vector<MUINT64> mRotVecTimestamp;
  std::vector<MDOUBLE> mRotVecData;
  std::vector<MUINT64> mOisTimestamp;
  std::vector<MDOUBLE> mOisGyroX;
  std::vector<MDOUBLE> mOisGyroY;
  std::vector<MDOUBLE> mOisX;
  std::vector<MDOUBLE> mOisY;
  std::vector<MDOUBLE> mOisHallX;
  std::vector<MDOUBLE> mOisHallY;

 public:
  MINT32 mEMEnabled = 0;
  MINT32 mDebugDump = 0;
  MINT32 mDisableGyroData = 0;
  MINT32 mGyroOnly = 0;
  MINT32 mImageOnly = 0;

  // for debug
  MUINT32 mPrvMapBinSize = 0;
  MUINT32 mRecMapBinSize = 0;
};

/**
 *@class EisHalObj
 *@brief singleton object for each EisHal which is seperated by sensor index
 */

template <const unsigned int aSensorIdx>
class EisHalObj : public EisHalImp {
 private:
  explicit EisHalObj(const NSCam::EIS::EisInfo& eisInfo)
    : EisHalImp(eisInfo, aSensorIdx) {}
  ~EisHalObj() {}

 public:
  static EisHal* GetInstance(const NSCam::EIS::EisInfo& eisInfo);
  static void destroyInstance(void);
};

static inline int64_t getNanosecondsByClockId(clockid_t id) {
  timespec ts;
  if (clock_gettime(id, &ts) == 0) {
    return ts.tv_sec * 1'000'000'000LL + ts.tv_nsec;
  } else {
    return 0;
  }
}

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_EIS_EIS_HAL_IMP_H_
