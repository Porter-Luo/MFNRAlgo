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

#ifndef FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FD5_0_FD_HAL50_BASE_H_
#define FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FD5_0_FD_HAL50_BASE_H_

#include <mtkcam-core/feature/FaceDetection/fd_hal_base.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
// systrace header
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <pthread.h>
#include <semaphore.h>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <memory>

#include "../FD_Tuning/TuningPara.h"
#include "../FDAdapter/FDAdapterBase.h"
#include "MTKDetection.h"

///////////////////////////////////////////////////////////////////////////
//! Helper macros to check error code
///////////////////////////////////////////////////////////////////////////
#define SUCCEEDED(Status) ((MRESULT)(Status) >= 0)
#define FAILED(Status) ((MRESULT)(Status) < 0)

#define MODULE_MTK_CNN (0)  // Temp value

#define ERRCODE(modid, errid)                                         \
  ((MINT32)((MUINT32)(0x80000000) | (MUINT32)((modid & 0x7f) << 24) | \
            (MUINT32)(errid & 0xffff)))

#define OKCODE(modid, okid)                                           \
  ((MINT32)((MUINT32)(0x00000000) | (MUINT32)((modid & 0x7f) << 24) | \
            (MUINT32)(okid & 0xffff)))

#define MTK_CNN_OKCODE(errid) OKCODE(MODULE_MTK_CNN, errid)
#define MTK_CNN_ERRCODE(errid) ERRCODE(MODULE_MTK_CNN, errid)

// Detection error code
#define S_CNN_OK MTK_CNN_OKCODE(0x0000)

#define E_CNN_NEED_OVER_WRITE MTK_CNN_ERRCODE(0x0001)
#define E_CNN_NULL_OBJECT MTK_CNN_ERRCODE(0x0002)
#define E_CNN_WRONG_STATE MTK_CNN_ERRCODE(0x0003)
#define E_CNN_WRONG_CMD_ID MTK_CNN_ERRCODE(0x0004)
#define E_CNN_WRONG_CMD_PARAM MTK_CNN_ERRCODE(0x0005)
#define E_CNN_INSUFF_WORK_BUF MTK_CNN_ERRCODE(0x0006)
#define E_CNN_WRONG_IMAGE_FMT MTK_CNN_ERRCODE(0x0007)
#define E_CNN_ILLEGAL_CONFIG MTK_CNN_ERRCODE(0x0008)
#define E_CNN_RECTIFY_FAIL MTK_CNN_ERRCODE(0x0009)
#define E_CNN_ILLEGAL_CORE_NUM MTK_CNN_ERRCODE(0x000A)
#define E_CNN_NULL_FILE_POINTER MTK_CNN_ERRCODE(0x000B)
#define E_CNN_MDP_FAIL MTK_CNN_ERRCODE(0x000C)
#define E_CNN_ABORT MTK_CNN_ERRCODE(0x000D)

#define E_CNN_ERR MTK_CNN_ERRCODE(0x0100)

class MTKDetection;
/*******************************************************************************
 *
 ********************************************************************************/
class halFDVT50Base : public halFDBase {
 public:
  //
  virtual void destroyInstance() = 0;
  //
  /////////////////////////////////////////////////////////////////////////
  //
  // halFDBase () -
  //! \brief FD Hal constructor
  //
  /////////////////////////////////////////////////////////////////////////
  halFDVT50Base()
      : mFDW(0),
        mFDH(0),
        mFDStride(0),
        mFDhw_W(0),
        mFDhw_H(0),
        mBuffCount(0),
        mInited(false),
        mFdResult_Num(0),
        mFTWidth(0),
        mFTHeight(0),
        mCurrentMode(0),
        mDoDumpImage(0),
        mFDFilterRatio(0.0),
        mFrameCount(0),
        mDetectedFaceNum(0),
        mFDRefresh(0),
        mTruncFLDNum(0),
        mTruncGenderNum(0),
        mTruncPoseNum(0),
        mBGBusy(false),
        mBGThread(NULL),
        mBGStop(0),
        mpMTKFDVTObj(nullptr),
        mFD_Y(0),
        mFD_UV(0),
        mFDStatus(0),
        mIsNeedHWFD(true),
        mTraceLevel(0) {
        for (int i = 0; i < 15; ++i) {
            mFdResult[i].score = 0;
            mFdResult[i].rop_dir = 0;
            mFdResult[i].rip_dir = 0;
        }
        mSemBGExec.count = 0;
        mSemBGIdle.count = 0;
    }

  /////////////////////////////////////////////////////////////////////////
  //
  // ~mhalCamBase () -
  //! \brief mhal cam base descontrustor
  //
  /////////////////////////////////////////////////////////////////////////
  virtual ~halFDVT50Base() {}

  /////////////////////////////////////////////////////////////////////////
  //
  // mHalFDInit () -
  //! \brief init face detection
  //
  /////////////////////////////////////////////////////////////////////////
  // virtual MINT32 halFDInit(MUINT32 fdW, MUINT32 fdH, MUINT32 WorkingBuffer,
  // MUINT32 WorkingBufferSize, MBOOL   SWResizerEnable);
  MINT32 halFDInit(const HalFDInitParam& param) override;

  /////////////////////////////////////////////////////////////////////////
  //
  // halFDGetVersion () -
  //! \brief get FD version
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halFDGetVersion() { return HAL_FD_VER_NONE; }

  /////////////////////////////////////////////////////////////////////////
  //
  // mHalFDVTDo () -
  //! \brief process face detection
  //
  /////////////////////////////////////////////////////////////////////////
  MINT32 halFDDo(struct FD_Frame_Parameters& Param);

  /////////////////////////////////////////////////////////////////////////
  //
  // mHalFDVTUninit () -
  //! \brief FDVT uninit
  //
  /////////////////////////////////////////////////////////////////////////
  MINT32 halFDUninit();

  /////////////////////////////////////////////////////////////////////////
  //
  // mHalFDVTGetFaceInfo () -
  //! \brief get face detection result
  //
  /////////////////////////////////////////////////////////////////////////
  MINT32 halFDGetFaceInfo(MtkCameraFaceMetadata* fd_info_result);

  /////////////////////////////////////////////////////////////////////////
  //
  // mHalFDVTGetFaceResult () -
  //! \brief get face detection result
  //
  /////////////////////////////////////////////////////////////////////////
  MINT32 halFDGetFaceResult(MtkCameraFaceMetadata* fd_result,
                            MINT32 ResultMode = 1);

  // for FD5.0
  MINT32 halGetGammaSetting(MINT32*& gammaCtrl);

 private:
  virtual MINT32 doHWFaceDetection(void* pCal_Data, void* pOption) { return 0; }
  virtual MINT32 doHWAttribute() { return 0; }

 protected:
  virtual void createBGThread() {}
  virtual MINT32 halFDDoByVersion(void* pCal_Data,
                                void* pOption) { return 0; }
  virtual struct tuning_para* getTuningParaByVersion() { return 0; }
  virtual MINT32 allocateWorkingBuffer() { return 0; }
  virtual void deallocateWorkingBuffer() {}
  virtual MUINT32 initFDDriver(MUINT32 fdW) { return 0; }
  virtual void uninitFDDriver() {}
  virtual MUINT32 getFDVersionForInit() { return 0; }

  void dumpFDImages(MUINT8* pFDImgBuffer, MUINT8* pFTImgBuffer);
  void dumpFDParam(MTKFDFTInitInfo& FDFTInitInfo);

  enum fdHalStatus {
    MHAL_NO_ERROR = 0,
    MHAL_INPUT_SIZE_ERROR,
    MHAL_UNINIT_ERROR,
    MHAL_REINIT_ERROR,
    MHAL_INIT_ERROR,
    MHAL_NULL_ERROR,
    MHAL_DRIVER_ERROR,
  };

  MTKDetection* mpMTKFDVTObj;
  std::unique_ptr<FDAdapterBase> mpFDAdapter;

  /////////////////////////////////////////////////////////////////////////
  //
  // For face detection task
  //
  /////////////////////////////////////////////////////////////////////////
  fd_cal_struct* pfd_cal_data = nullptr;
  FdOptions mFDOption;

  MINT32 mLogLevel = 0;
  MUINT32 mFDW;
  MUINT32 mFDH;
  MUINT32 mFDStride;
  MUINT32 mFDhw_W;
  MUINT32 mFDhw_H;
  MUINT32 mBuffCount;
  MBOOL mInited;
  MUINT8 mFDStatus;
  MBOOL mIsNeedHWFD;

  MINT32 mFdResult_Num;
  FD_RESULT mFdResult[15];
  MUINT32 mFTWidth;
  MUINT32 mFTHeight;
  MBOOL mCurrentMode;
  MUINT32 mDoDumpImage;
  float mFDFilterRatio;

  MUINT32 mFrameCount;
  MUINT32 mDetectedFaceNum;
  MUINT32 mFDRefresh;
  // MINT32  mSkipPartialFD; //only skip detect part
  // MINT32  mSkipAllFD; // skip detect part and post-processing part
  MINT32 mTruncFLDNum;
  MINT32 mTruncGenderNum;
  MINT32 mTruncPoseNum;
  MINT32 mFD_Y;
  MINT32 mFD_UV;

  // 3A/ISP
  MINT32 mGammaCtrl[193];  // index0 = type, index1~192 : curve
  // async
  mutable std::mutex mDriverLock;
  mutable std::mutex mSyncLock;
  std::condition_variable mFDCond;
  std::condition_variable mAttrCond;
  std::condition_variable mFLDCond;
  MINT32 mBGBusy;
  pthread_t mBGThread;
  sem_t mSemBGExec;
  sem_t mSemBGIdle;
  MINT32 mBGStop;
  mutable std::mutex mThreadSyncMutex;
  // secure
  bool misSecureFD = false;
  // systrace
  int mTraceLevel = 0;
};

#endif  // FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FD5_0_FD_HAL50_BASE_H_
