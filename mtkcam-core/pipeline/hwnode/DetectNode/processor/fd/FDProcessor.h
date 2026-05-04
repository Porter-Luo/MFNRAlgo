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

#ifndef PIPELINE_HWNODE_DETECTNODE_PROCESSOR_FD_FDPROCESSOR_H_
#define PIPELINE_HWNODE_DETECTNODE_PROCESSOR_FD_FDPROCESSOR_H_

#include <mtkcam-interfaces/feature/faceDetection/IFDStrategyFactory.h>
#include <mtkcam-interfaces/feature/faceDetection/IFDStrategy.h>
#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
// Dump naming rule
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
// for sensor
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/hw/HwTransform.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_fd_info_provider.h>
#include <mtkcam-interfaces/utils/sys/SensorProvider.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamBuffer.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamInfo.h>
#include <mtkcam-interfaces/def/CameraInfo.h>

#include <stdio.h>
#include <faces.h>
#include <math.h>
#include <semaphore.h>
#include <condition_variable>
#include <ctime>
#include <list>
#include <mutex>
#include <memory>
#include <vector>

#include "pipeline/hwnode/DetectNode/processor/BaseDetectProcessor.h"
#include "mtkcam-core/aaahal/aaa_hal_ctrl/IHal3AFlowCtrl.h"
#include "mtkcam-core/feature/aiseg/aiseg_hal.h"
#include "mtkcam-interfaces/feature/fsc/fsc_ext.h"
#include "mtkcam-interfaces/feature/utils/FeatureCache.h"
#include "pipeline/hwnode/DetectNode/coordinate/CoordinateTransform.h"

using mcam::IImageBuffer;
using NSCam::Utils::SensorProvider;
using NSCamHW::HwMatrix;
using NSCam::FSC::FSC_CROPPING_DATA_STRUCT;
using NSCam::Feature::EISCache;

struct FDImage {
  int w;
  int h;
  MUINT8* AddrY;
  MUINT8* AddrU;
  MUINT8* AddrV;
  MUINT8* AddrUV;
  MINT32 FD_Y;
  MINT32 FD_UV;
  MINT32 format;
  MINT32 planes;
  MINT32 gammaIndex = 0;
  MINT32 lvdata = 0;
  MINT64 timestamp;
  std::shared_ptr<mcam::IImageBuffer> pImg;
  MINTPTR SecureHandle = 0;
};

static timespec gUpdateTime;

/******************************************************************************
 *
 ******************************************************************************/

namespace NSCam {
namespace v3 {
namespace pipeline {

class FdProcessor : public BaseDetectProcessor {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                    Operations.
  static std::shared_ptr<FdProcessor> createInstance();

  FdProcessor();

  virtual ~FdProcessor();

  virtual void init(IDetectInitParams const& params);

  virtual void config(IDetectConfigParams const& params);

  virtual void uninit();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:  ////                    Operations.
  MVOID onProcessFrame(std::shared_ptr<IDetectFrame> pFrame);
  //
  MVOID ReturnFDResult(IMetadata* pOutMetadataResult,
                       IMetadata* pInpMetadataRequest);

  MVOID ReturnCustomResult(IMetadata* pOutMetadataResult,
                           MtkCameraFaceMetadata* pFaceMeta,
                           float FaceRatio);

  MVOID RunFaceDetection();

  MVOID syncMainCamRipRop();

  MINT32 setFDInfo(MtkCameraFaceMetadata* meta, bool isUI);

  void calculateMainCamUICrop(MRect& cropRegion);

  MVOID prepareFDParams(IMetadata* pInpMetadataRequest,
                        IMetadata* pInpMetadataHalResult,
                        MSize imgSize,
                        StreamId_T streamId);

  MINT32 calculateRotateDegree(MINT32& PhoneDevRot);

  MINT32 calculateP1FDCrop(IMetadata* pInpMetadataHalResult,
                           StreamId_T streamId);

  MUINT8 calculateSensorFov();

  void filterFaceNotInPreview();

  void filterFaceNotInPreviewOnAA();

  MVOID getResultFromFdContainer(MINT64 timestamp, MINT64 tolerance,
                                 MtkCameraFaceMetadata* pFaceMeta);

  MVOID getResultFromFdContainer_ISP(MINT64 timestamp, MINT64 tolerance,
                                 MtkCameraFaceMetadata* pFaceMeta);

  MVOID writeResultToFdContainer(MtkCameraFaceMetadata* pFaceMeta);

  MVOID writeResultToFdContainer_ISP(MtkCameraFaceMetadata* pFaceMeta);

 private:
  bool tryGetBuffer(std::shared_ptr<IDetectFrame> pFrame);
  bool tryGetImageBuffer(std::shared_ptr<IDetectFrame> pFrame);
  bool tryGetInputMetaBuffer(std::shared_ptr<IDetectFrame> pFrame);
  bool tryGetOutputMetaBuffer(std::shared_ptr<IDetectFrame> pFrame);
  bool tryGetOutputPhysicalMetaBuffer(std::shared_ptr<IDetectFrame> pFrame);
  void dumpFDInputBuffer(std::shared_ptr<IDetectFrame> pFrame);

/*******************************************************************
 *          Class Members
 *******************************************************************/

 protected:
  // init、config related members
  mutable std::mutex mConfigRWLock;
  std::shared_ptr<IMetaStreamInfo> mpOutMetaStreamInfo_Result;
  std::shared_ptr<IMetaStreamInfo> mpInMetaStreamInfo_Request;
  std::shared_ptr<IMetaStreamInfo> mpInMetaStreamInfo_P2Result;
  std::shared_ptr<IImageStreamInfo> mpInImageStreamInfo_Yuv;
  std::shared_ptr<IImageStreamInfo> mpHalImage_P1_Rrzo;
  int mBaseSensorId;

 protected:  ////                    Data Members. (Request Queue)
  bool mForceFDEnable;

 protected:  ////                    Data Members. (Request Queue)
  std::shared_ptr<mtk::hal3a::IHal3AFlowCtrl> mp3AHal;
  std::shared_ptr<mtk::ispcf::IHalISPAdapter> mpIspHal;
  std::shared_ptr<AisegHal> mpAISegHal;
  std::shared_ptr<StereoHAL::IStereoFDInfoProvider> mpStereoFDProvider;

  uint8_t mCurrentMode;
  // crop-related
  MRect mActiveArray;
  MRect mAppScalerCrop;
  MSize mDisplaySize;
  MINT32 mVisiblePercentThreshold = 0;
  MBOOL mFilterFaceOnAA = 0;
  std::shared_ptr<MtkCameraFaceMetadata> mpDetectedFaces;
  std::shared_ptr<MtkCameraFaceMetadata> mpDetected3AFaces;
  MBOOL mbInited;
  MBOOL mbDoFD;
  MUINT32 mFDSkip;
  std::shared_ptr<IFDStrategy> mpFDStrategy;
  MINT32 mImageWidth;
  MINT32 mImageHeight;
  struct FDImage mDupImage;
  MINT32 mSensorRot = 0;
  MINT32 mSensorFacing = 0;
  // EIS
  EISCache*                       mpEISCache = nullptr;
  bool                            mIsEisOn = false;
  MRect                           mEISCropOnTG;
  std::shared_ptr<mcam::IImageBuffer> mEISWarpMap = nullptr;
  MINT32 mMtkEisMargin = 0;
  MINT32 m3rdPartyEisMargin = 0;
  MPoint m3rdPartyEisOffset;
  // FSC
  bool mFscEnable = false;
  MFLOAT mFscScaleRatio = 100.0;

  MINT32 mFirstUpdate = 0;

  // Sensor
  std::shared_ptr<SensorProvider> mpSensorProvider;
  MINT32 mprvDegree = 0;
  MRect mcropRegion;
  MRect mUIcropRegion;
  MRect mFDYUVCropUI;
  MSize mSensorSize;
  MSize mSensorSize2Active;
  MINT32 mSensorMode;
  MINT32 mPrevSensorMode;
  HwMatrix mSensor2Active;
  HwMatrix mActive2Sensor;
  MRect mWarpInputCrop;
  MUINT8 mTemporalFOVChange = 100;
  MBOOL mIsEarlyCallback = false;

  MBOOL misDirectYuv = false;
  MBOOL mbCalculateP1FD = true;
  MINT32 mFDPeriod;
  MINT32 mConfigPeriod;
  MINT32 mVendorFdFps;
  MINT64 mLastFrameTime = 0;
  MINT32 mFDCountTime;
  MINT32 isStillCapture = 0;
  // for dual zoom
  float mFovRatio = 0.0;
  MPoint mShiftPoint = MPoint(0, 0);
  MINT32 mSkipStoreFDData = false;
  MINT32 prvSkipStoreFDData = false;
  MINT32 quickSwitchDelayFrames = 0;
  float  mDegreeRatioW;
  float  mDegreeRatioH;

  struct cameraInfo {
    float focalLength = 0.0f;     // unit: mm
    float physicalW = 0.0f;   // unit: mm
    float physicalH = 0.0f;  // unit: mm

    /* Tangent = physicalWidth(height) / (2 * focalLength) */
    float horizontalTangent = 0.0f;
    float verticalTangent = 0.0f;

    /* FOV degree = 2 * arctan(tangent) * (180 / PI) */
    double FOVDegreeW = 0.0f;
    double FOVDegreeH = 0.0f;

    /* FOV size = 2 * distance * tan(FOV degree / 2)  */
    float FOVSizeW = 0.0f;
    float FOVSizeH = 0.0f;
  };
  struct cameraInfo mThisCamInfo;
  struct cameraInfo mBaseCamInfo;
  //
  float mFaceRatio = 0.0;
  // secure camera
  MINT32 misSecure = false;
  SecType mSecureMemType = SecType::mem_normal;
  std::shared_ptr<mcam::IImageBuffer> mpSecureImageBuffer = nullptr;

  MBOOL mFaceDetected = false;
  MBOOL mIsVsdof = false;
  MBOOL mIsVsdofDualFD = false;
  MBOOL mIsDualZoom = false;

  // monitor FD fps
  MBOOL   mbNeedReCount = false;
  MINT64  mFdStartTime;
  MINT64  mFdEndTime;
  MINT32  mFdDoCounter = 0;
  MINT32  mLastFrameNo = 0;

  // Multicam FD flow control
  MINT32 mSensorFov = 0;
  MBOOL  misMainFD = true;
  MINT32 mConcurStreamSensor = 1;
  MUINT8 mFovRatioW = 100;
  MUINT8 mFovRatioH = 100;
  MUINT8 mCurrentFDHWStatus = 0;

  // Coordinate Transform
  std::shared_ptr<CoordinateTransform> mCoordTransform;

  // fd container
  std::shared_ptr<IFDContainer> mpFDContainerWriter;
  std::shared_ptr<IFDContainer> mpFDContainerWriter_ISP;
  std::shared_ptr<IFDContainer> mpFDContainerReader;
  std::shared_ptr<IFDContainer> mpFDContainerReader_ISP;

  // systrace
  MINT32 mTraceLevel = 0;
};
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_DETECTNODE_PROCESSOR_FD_FDPROCESSOR_H_
