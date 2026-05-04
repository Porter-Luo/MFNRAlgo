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

#ifndef COREDEV_COREDEVICEFDIMPL_H_
#define COREDEV_COREDEVICEFDIMPL_H_

#include <stdint.h>
#include <faces.h>
#include <mtkcam-core/feature/FaceDetection/fd_hal_base.h>
#include <mtkcam-interfaces/utils/sys/SensorProvider.h>
#include <mtkcam-interfaces/feature/faceresult/IFaceResultHandler.h>
#include "CoreDeviceBase.h"
//
#include <math.h>
#include <semaphore.h>
#include <condition_variable>
#include <list>
#include <memory>
#include <mutex>
#include <vector>

using NSCam::Utils::SensorProvider;
using NSCam::faceresult::IFaceResultHandler;

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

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

class CoreDeviceFDImpl : public CoreDeviceBase {
 public:
  virtual ~CoreDeviceFDImpl();
  explicit CoreDeviceFDImpl(int32_t id);

 public:
  int32_t configureCore(InternalStreamConfig const& config,
    ConfigResult& result) override;
  int32_t processReqCore(int32_t reqNo,
                         vector<shared_ptr<RequestData>> reqs) override;
  int32_t closeCore() override;

 private:
  int queue(std::shared_ptr<RequestData> pRequest);
  MERROR onDequeRequest(std::shared_ptr<RequestData>& rpRequest);
  void onProcessFrame(std::shared_ptr<RequestData> const& pRequest);
  void RunFaceDetection();
  int32_t convertResult(MtkCameraFaceMetadata* meta);
  int32_t calculateRotateDegree(MINT32& PhoneDevRot);
  bool exitPending();
  void ReturnFDResult(IMetadata* pOutMetadataResult);
  void waitForRequestDrained();
  static MVOID* mainThreadLoop(MVOID*);
  // +++ FD Async mode
  static MVOID* FDHalThreadLoop(MVOID*);
  MVOID setFDLock(MBOOL val);
  // --- FD Async mode
  void requestExit();
  MERROR readyToRun();
  MERROR flush();
  void handleFDMetadata(std::shared_ptr<RequestData> request);

 public:
  typedef std::shared_ptr<RequestData> QueNode_T;
  typedef std::list<QueNode_T> Que_T;

 protected:  ////                    Data Members. (Config)
  mutable std::mutex mConfigRWLock;

 protected:  ////                    Data Members. (Request Queue)
  mutable std::mutex mRequestQueueLock;
  mutable std::mutex mResultLock;
  std::condition_variable mResultCond;
  mutable std::mutex mFDRunningLock;
  std::condition_variable mRequestQueueCond;
  MBOOL mbRequestDrained;
  std::condition_variable mbRequestDrainedCond;
  Que_T mRequestQueue;

 private:
  int32_t mId = 0;
  uint32_t mReqNo = 0;
  int32_t mLogLevel = 0;
  int32_t mConfigPeriod = 33;
  int32_t mFDPeriod = 33;
  uint32_t mFDWorkingBufferSize;
  uint8_t* mFDWorkingBuffer;
  uint8_t* mPureYBuf;
  std::vector<halFDBase*> mvpFDHalObj;
  bool mIsFDBusy = false;
  bool mStopFD = false;
  bool mbInited = false;
  bool mexitThread = false;
  bool mbDoFD = false;
  MtkCameraFaceMetadata* mpDetected3AFaces;
  // Sensor
  std::shared_ptr<SensorProvider> mpSensorProvider;
  int32_t mprvDegree = 360;
  pthread_t mFDMainThread;
  // crop-related
  MUINT32 mFDSkip;
  halFDBase* mpFDHalObj;
  MINT32 mImageWidth;
  MINT32 mImageHeight;
  struct FDImage mDupImage;
  MINT32 mSensorRot = 0;
  MINT32 mSensorFacing = 0;
  MSize mImgSize;

  // +++ FD Async mode
  pthread_t mFDHalThread;
  sem_t semFD;
  mutable std::mutex mFDLock;
  // --- FD Async mode
  MINT64 mLastFrameTime = 0;
  MINT32 mFDCountTime;
  MINT32 mCurrentMode;
  std::shared_ptr<IFaceResultHandler> mpFaceResultHandler;
};

};      // namespace model
};      // namespace CoreDev
};      // namespace v3
};      // namespace NSCam
#endif  // COREDEV_COREDEVICEFDIMPL_H_
