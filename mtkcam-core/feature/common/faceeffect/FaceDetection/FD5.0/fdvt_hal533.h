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

#ifndef FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FD5_0_FDVT_HAL533_H_
#define FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FD5_0_FDVT_HAL533_H_

#include <IEgnStream.h>
#include <fdvtcommon.h>
#include "feature/common/faceeffect/FaceDetection/FD5.0/fd_hal50_base.h"

using FDVTConfig = NSCam::NSIoPipe::FDVTConfig;
using NSCam::NSIoPipe::NSEgn::EGNParams;
using NSCam::NSIoPipe::NSEgn::INITParams;
using mcam::IImageBuffer;
using mcam::IImageBufferAllocator;
/*******************************************************************************
 *
 ********************************************************************************/

enum eFLDPointType {
    E_START = 0,  // start
    LEFT_EYE_LEFT_CORNER = E_START,
    LEFT_EYE_UPPER_CORNER,
    LEFT_EYE_LOWER_CORNER,
    LEFT_EYE_RIGHT_CORNER,
    RIGHT_EYE_LEFT_CORNER,
    RIGHT_EYE_UPPER_CORNER,
    RIGHT_EYE_LOWER_CORNER,
    RIGHT_EYE_RIGHT_CORNER,
    NOSE_TIP,
    MOUTH_LEFT_CORNER,
    MOUTH_RIGHT_CORNER,
    E_END         // end
};

class halFDVT533 : public halFDVT50Base {
 public:
  //
  static halFDBase* getInstance();
  virtual void destroyInstance();
  //
  /////////////////////////////////////////////////////////////////////////
  //
  // halFDBase () -
  //! \brief FD Hal constructor
  //
  /////////////////////////////////////////////////////////////////////////
  halFDVT533();

  /////////////////////////////////////////////////////////////////////////
  //
  // ~mhalCamBase () -
  //! \brief mhal cam base descontrustor
  //
  /////////////////////////////////////////////////////////////////////////
  virtual ~halFDVT533();

  /////////////////////////////////////////////////////////////////////////
  //
  // halFDGetVersion () -
  //! \brief get FD version
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halFDGetVersion();

  bool handleFDCallback(EGNParams<FDVTConfig>& rParams);

 private:
  // for FD5.3.1
  static void* onBGThreadLoop(void*);
  //
  void prepareHWAttribute();
  void prepareHWLandmark();
  MINT32 doHWFaceDetection(void* pCal_Data, void* pOption) override;
  MINT32 doHWAttribute() override;
  MINT32 doHWFaceLandmark();
  void handleHWFaceResult(const FDVTConfig& faceResult);
  void handleHWAttributeResult(const FDVTConfig& attrResult);
  void handleHWLandmarkResult(const FDVTConfig& fldResult);
  bool skipFDCallback(EGNParams<FDVTConfig>& rParams);
  bool isHWAttributeNeeded();
  // for callback
  MINT32 waitCallback();
  void callbackNotify();

 protected:
  virtual void createBGThread();
  virtual MINT32 halFDDoByVersion(void* pCal_Data,
                                void* pOption);
  virtual struct tuning_para* getTuningParaByVersion();
  virtual MINT32 allocateWorkingBuffer();
  virtual void deallocateWorkingBuffer();
  virtual MUINT32 initFDDriver(MUINT32 fdW);
  virtual void uninitFDDriver();
  virtual MUINT32 getFDVersionForInit();

  // driver
  NSCam::NSIoPipe::FDVTINPUTDEGREE mFDDir;
  NSCam::NSIoPipe::FDVTINPUTDEGREE mAttDir;
  NSCam::NSIoPipe::FDVTINPUTDEGREE mFldDir;
  NSCam::NSIoPipe::NSEgn::IEgnStream<FDVTConfig>* mpFDStream;
  // driver enque/deque
  NSCam::NSIoPipe::NSEgn::EGNParams<FDVTConfig> mFdvtParams_face;
  NSCam::NSIoPipe::NSEgn::EGNParams<FDVTConfig> mFdvtParams_attr;
  NSCam::NSIoPipe::NSEgn::EGNParams<FDVTConfig> mFdvtParams_fld;

  /////////////////////////////////////////////////////////////////////////
  //
  // For attribute task
  // -
  //! \param mAttrWorkbuf[MAX_CROP_NUM][8]: output of sw algo
  //! \brief 1st dim: num of cropped face
  //! \brief 2nd dim: left, top, right, bottom, padL, padT, padR, padB
  // -
  //! \param mAttrResultbuf: output of hw
  //! \brief 1st dim: num of cropped face
  //! \brief 2nd dim: male, female, Asian, White, Black, isIndian,
  //! \brief          notIndian, age group
  // -
  //! \param mAttrTaskType
  //! \brief HW attribute task: AIE_ATTR_TYPE_GENDER, AIE_ATTR_TYPE_POSE
  //! \brief Only do AIE_ATTR_TYPE_GENDER in "FDHal533"
  // -
  //! \param mAttrTask: the total number of task for each AttrTaskType
  //! \param mtodoList: identify the task is corresponding to which face
  // -
  /////////////////////////////////////////////////////////////////////////
  uint16_t** mAttrWorkbuf;
  int16_t mAttrResultbuf[MAX_CROP_NUM][MAX_AIE2_ATT_LEN];
  int mAttrTaskType;
  int mAttrTask[MAX_AIE_ATTR_TYPE] = {0};
  int mAttrTaskIndex = 0;
  unsigned char mtodoList[MAX_AIE_ATTR_TYPE][MAX_CROP_NUM];
  unsigned char mbufStatus[MAX_AIE_ATTR_TYPE][MAX_CROP_NUM];
  int mpatchSize[MAX_CROP_NUM];

  /////////////////////////////////////////////////////////////////////////
  //
  // For face landmark task
  // -
  //! \param mFLDWorkbuf: output of sw algo
  //! \brief 1st dim: num of cropped face
  //! \brief 2nd dim: left, top, right, bottom & "Rough" rip, rop
  // -
  //! \param mFLDResultbuf: output of hw
  //! \brief 1st dim: num of cropped face
  //! \brief 2nd dim: face landmark position & "Accurate" rip, rop &
  //! \brief          confidence & blinkscore
  // -
  //! \param mMaxFLDNum: HW limited maximum of detected FLD face, default as 11
  //
  /////////////////////////////////////////////////////////////////////////
  uint16_t mFLDWorkbuf[MAX_CROP_NUM][6];
  int16_t mFLDResultbuf[MAX_CROP_NUM][MAX_FLD_LEN];
  int mMaxFLDNum = 0;
  int mFldNum = 0;

  //
  int semaphoreCount = 0;
  bool isTimeout = false;
};

#endif  // FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FD5_0_FDVT_HAL533_H_
