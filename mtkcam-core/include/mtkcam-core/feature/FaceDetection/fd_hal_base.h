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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_FACEDETECTION_FD_HAL_BASE_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_FACEDETECTION_FD_HAL_BASE_H_

#include <mtkcam-halif/def/UITypes.h>
#include <stdint.h>
#include <faces.h>
/*******************************************************************************
 *
 ********************************************************************************/
typedef unsigned int MUINT32;
typedef int MINT32;
typedef signed char MINT8;
typedef unsigned char MUINT8;
typedef signed int MBOOL;
typedef intptr_t MINTPTR;
#ifndef FALSE
#define FALSE 0
#endif
#ifndef TRUE
#define TRUE 1
#endif
#ifndef NULL
#define NULL 0
#endif

/*******************************************************************************
 *
 ********************************************************************************/
enum HalFDMode_e {
  HAL_FD_MODE_FD = 0,
  HAL_FD_MODE_SD,
  HAL_FD_MODE_VFB,
  HAL_FD_MODE_CFB,
  HAL_FD_MODE_VSDOF,
  HAL_FD_MODE_MANUAL
};

enum HalFDObject_e {
  HAL_FD_OBJ_NONE = 0,
  HAL_FD_OBJ_SW,
  HAL_FD_OBJ_HW,
  HAL_FD_OBJ_FDFT_SW,
  HAL_FD_OBJ_UNKNOWN = 0xFF
};

enum HalFDVersion_e {
  HAL_FD_VER_NONE = 0,
  HAL_FD_VER_HW36,
  HAL_FD_VER_HW37,
  HAL_FD_VER_SW36,
  HAL_FD_VER_HW40,
  HAL_FD_VER_HW41,
  HAL_FD_VER_HW42,
  HAL_FD_VER_HW43,
  HAL_FD_VER_HW50,
  HAL_FD_VER_HW51,
  HAL_FD_VER_HW52,
  HAL_FD_VER_HW53,
  HAL_FD_VER_HW531,
  HAL_FD_VER_HW533,
};

enum HalFDStatus {
  FULL = 0,
  HWFD,
  OT
};

struct FD_RESULT {
  MINT32 rect[4];
  MINT32 score;
  MINT32 rop_dir;
  MINT32 rip_dir;
};

struct FD_Frame_Parameters {
  MUINT8* pScaleImages;
  MUINT8* pRGB565Image;
  MUINT8* pPureYImage;
  MUINT8* pImageBufferPhyP0;  // Plane 0 of preview image physical address
  MUINT8* pImageBufferPhyP1;  // Plane 1 of preview image physical address
  MUINT8* pImageBufferPhyP2;  // Plane 2 of preview image physical address
  MUINT8* pImageBufferY;
  MUINT8* pImageBufferUV20;
  MUINT8* pImageBufferVirtual;
  MINT32 Rotation_Info;
  MUINT8 SDEnable;
  MUINT8 AEStable;
  MUINT8 padding_w;
  MUINT8 padding_h;
  MINT32 gammaType;
  MINT32 LvValue;
  MINT32 FD_Y;
  MINT32 FD_UV;
  NSCam::MSize sensorSize;
  NSCam::MRect tgCrop;
  MUINT8 fovRatio_W;
  MUINT8 fovRatio_H;
  MUINT8 temporalFOVChange;
  MUINT8 fdStatus;
  MINT32 sensorStreamingNum;
};


/*******************************************************************************
 *
 ********************************************************************************/
class halFDBase {
 public:
  struct HalFDInitParam {
    MUINT32 srcWidth;
    MUINT32 srcHeight;
    MUINT32 srcStride;
    MUINT8* workingBuffer;
    MUINT32 workBufSize;
    MBOOL isP1FD = true;
    MUINT8 currentMode;
    MINT32 fldNum;
    MBOOL isNormalWorld;
    MUINT8 camFov;
    MINT8 camId;
  };
  //
  static halFDBase* createInstance(HalFDObject_e eobject);
  virtual void destroyInstance() = 0;
  virtual ~halFDBase() {}
  /////////////////////////////////////////////////////////////////////////
  //
  // mHalFDInit () -
  //! \brief init face detection
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halFDInit(MUINT32 /*fdW*/,
                           MUINT32 /*fdH*/,
                           MUINT8* /*WorkingBuffer*/,
                           MUINT32 /*WorkingBufferSize*/,
                           MBOOL /*isP1Yuv*/,
                           MUINT8 /*Current_mode*/,
                           MINT32 FldNum = 1,
                           MBOOL isNormalWorld = true,
                           MUINT8 camFOV = 80,
                           MINT8  camID = 0) {
    return 0;
  }

  virtual MINT32 halFDInit(const HalFDInitParam& param) {
    return 0;
  }

  /////////////////////////////////////////////////////////////////////////
  //
  // halFDGetVersion () -
  //! \brief get FD version
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halFDGetVersion() { return HAL_FD_VER_NONE; }

  /////////////////////////////////////////////////////////////////////////
  //
  // mHalFDDo () -
  //! \brief process face detection
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halFDDo(struct FD_Frame_Parameters& /*Param*/) { return 0; }

  /////////////////////////////////////////////////////////////////////////
  //
  // mHalFDUninit () -
  //! \brief fd uninit
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halFDUninit() { return 0; }

  /////////////////////////////////////////////////////////////////////////
  //
  // mHalFDGetFaceInfo () -
  //! \brief get face detection result
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halFDGetFaceInfo(MtkCameraFaceMetadata* /*fd_info_result*/) {
    return 0;
  }

  /////////////////////////////////////////////////////////////////////////
  //
  // mHalFDGetFaceResult () -
  //! \brief get face detection result
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halFDGetFaceResult(MtkCameraFaceMetadata* /*fd_result*/,
                                    MINT32 ResultMode = 1) {
    (void)ResultMode;
    return 0;
  }

  /////////////////////////////////////////////////////////////////////////
  //
  // mHalSDGetSmileResult () -
  //! \brief get smile detection result
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halSDGetSmileResult() { return 0; }

  /////////////////////////////////////////////////////////////////////////
  //
  // halFDYUYV2ExtractY () -
  //! \brief create Y Channel
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halFDYUYV2ExtractY(MUINT8* /*dstAddr*/,
                                    MUINT8* /*srcAddr*/,
                                    MUINT32 /*src_width*/,
                                    MUINT32 /*src_height*/) {
    return 0;
  }

  /////////////////////////////////////////////////////////////////////////
  //
  // halFTBufferCreate () -
  //! \brief create face tracking buffer
  //
  /////////////////////////////////////////////////////////////////////////
  virtual MINT32 halFTBufferCreate(MUINT8* /*dstAddr*/,
                                   MUINT8* /*srcAddr*/,
                                   MUINT8 /*ucPlane*/,
                                   MUINT32 /*src_width*/,
                                   MUINT32 /*src_height*/) {
    return 0;
  }

  virtual MINT32 halGetFTBufferSize(MUINT32* /*width*/, MUINT32* /*height*/) {
    return 0;
  }

  virtual MINT32 halFTBufferCreateAsync(MUINT8* /*dstAddr*/,
                                        MUINT8* /*srcAddr*/,
                                        MUINT8 /*ucPlane*/,
                                        MUINT32 /*src_width*/,
                                        MUINT32 /*src_height*/) {
    return 0;
  }

  virtual MINT32 halGetGammaSetting(int*& /*gammaCtrl*/) { return 0; }
};

class halFDTmp : public halFDBase {
 public:
  //
  static halFDBase* getInstance();
  virtual void destroyInstance();
  //
  halFDTmp() {}
  virtual ~halFDTmp() {}
};

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_FACEDETECTION_FD_HAL_BASE_H_
