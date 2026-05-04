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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#ifndef UTILS_SIMAGER_SIMAGER_H_
#define UTILS_SIMAGER_SIMAGER_H_

//
#include "tuning_mapping/cam_idx_struct_ext.h"
#include "mtkcam-core/utils/SImager/IImageTransform.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/std/common.h"

using NSIspTuning::EStage_T;
/*******************************************************************************
 *
 ********************************************************************************/
namespace NSCam {
namespace NSSImager {

////////////////////////////////////////////////////////////////////////////////

/*******************************************************************************
 *
 ********************************************************************************/
class SImager {
 public:  ////    Constructor/Destructor.
  explicit SImager(mcam::IImageBuffer const* pImageBuffer,
                   MINT32 iSensorIdx = -1);
  virtual ~SImager();

 public:  //// attributes
#if 0
    virtual MUINT32  getJpegSize() {return mu4JpegSize; }
#endif

 public:  ////    Operations.
  virtual MBOOL execute(MBOOL bHWSharing = MTRUE,
                        MUINT32 u4Fps = 0,
                        EStage_T const stage = NSIspTuning::EStage_Default,
                        MUINT32 u4TimeoutMs = 0xFFFFFFFF);
  static unsigned int getHeifDstBufferSize(MSize srcSize, EImageFormat imgFmt);

 public:  ////    Settings.
  virtual MBOOL setSourceImgBuffer(mcam::IImageBuffer const* pImgBuffer);
  virtual MBOOL setTargetImgBuffer(mcam::IImageBuffer const* pImgBuffer);
  virtual MBOOL setTargetImgBuffer(mcam::IImageBuffer const* pImgBuffer,
                                   mcam::IImageBuffer const* pImgBuffer2);
  virtual MBOOL setTransform(MUINT32 const u4Transform);
  virtual MBOOL setTransform(MUINT32 const u4Transform,
                             MUINT32 const u4Transform2);
  virtual MBOOL setCropROI(MRect const rCropRect);
  virtual MBOOL setCropROI(MRect const rCropRect,
                           MRect const rCropRect2);
  virtual MBOOL setEncodeParam(MUINT32 const& u4IsSOI,
                               MUINT32 const& u4Quality,
                               MUINT32 const eCodecType,
                               MBOOL const srcBufNeedFlush,
                               size_t const u4BsOffset);
#if 0
    virtual MBOOL   setFormat(EImageFormat const eFormat);
    virtual MBOOL   setResize(MSize const rSize);
#endif

 public:  ////    Attributes
  virtual MINT32 getLastErrorCode() const { return mi4ErrorCode; }
  virtual MUINT32 getGridInfoOffset() const { return mu4GridInfoOffset; }

 private:  ////
  MINT32 mi4ErrorCode;
  MVOID* mpCbUser;  //  Callback user.

 private:           ////
  // MUINT32     mu4JpegSize;
  IImageTransform* mpImgTransform;
  mcam::IImageBuffer const* mpSrcImgBuf;
  mcam::IImageBuffer const* mpDstImgBuf;
  mcam::IImageBuffer const* mpDstImgBuf2;
  MUINT32 mu4Transform;
  MUINT32 mu4Transform2;
  MRect mCropRect;
  MRect mCropRect2;
#if 0
    MSize mSize;
    EImageFormat mFormat;
#endif
  MUINT32 mu4Quality;
  MUINT32 mu4IsSOI;
  MUINT32 meCodecType;
  MUINT32 mu4GridInfoOffset;
  size_t mu4BsOffset;
  MBOOL msrcBufNeedFlush;
  MINT32 mLogLevel;
  MINT32 miSensorIdx;

 private:  ////
  MBOOL isSupportedSrcFormat(EImageFormat const eFmt);
  //
  MBOOL imgTransform(mcam::IImageBuffer const* pSrcBufInfo,
                     mcam::IImageBuffer const* pDstBufInfo,
                     MRect const rROI,
                     MUINT32 const u4Transform,
                     MUINT32 const u4TimeOutInMs,
                     EStage_T const stage = NSIspTuning::EStage_Default,
                     MBOOL bHWSharing = MTRUE,
                     MUINT32 u4Fps = 0);
  MBOOL imgTransform(mcam::IImageBuffer const* pSrcBufInfo,
                     mcam::IImageBuffer const* pDstBufInfo,
                     mcam::IImageBuffer const* pDstBufInfo2,
                     MRect const rROI,
                     MRect const rROI2,
                     MUINT32 const u4Transform,
                     MUINT32 const u4Transform2,
                     MUINT32 const u4TimeOutInMs,
                     EStage_T const stage = NSIspTuning::EStage_Default,
                     MBOOL bHWSharing = MTRUE,
                     MUINT32 u4Fps = 0);
};

////////////////////////////////////////////////////////////////////////////////
};  // namespace NSSImager
};  // namespace NSCam

#endif  //  UTILS_SIMAGER_SIMAGER_H_
