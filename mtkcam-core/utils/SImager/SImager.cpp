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
#define LOG_TAG "MtkCam/SImager"
//
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SIMAGER);
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define FUNCTION_LOG_START MY_LOGD("+");
#define FUNCTION_LOG_END MY_LOGD("-");
//
#include "../../utils/SImager/SImager.h"
//
#include "mtkcam-core/utils/SImager/IImageTransform.h"
#include "IJpegCodec.h"
#include "MyUtils.h"
#include "HeifCodec/HeifCodec.h"
//

#define CHECK_OBJECT(x)              \
  {                                  \
    if (x == NULL) {                 \
      MY_LOGE("Null %s Object", #x); \
      return MFALSE;                 \
    }                                \
  }

using NSCam::NSSImager::SImager;

/*******************************************************************************
 *
 ********************************************************************************/

/*******************************************************************************
 *
 ********************************************************************************/
SImager::SImager(mcam::IImageBuffer const* pImageBuffer, MINT32 iSensorIdx)
    : mi4ErrorCode(0),
      mpCbUser(NULL),
      mpImgTransform(nullptr),
      mpSrcImgBuf(pImageBuffer),
      mpDstImgBuf(NULL),
      mpDstImgBuf2(NULL),
      mu4Transform(0),
      mu4Transform2(0),
      mu4Quality(96),
      mu4IsSOI(0),
      meCodecType(0),
      mu4GridInfoOffset(0),
      mu4BsOffset(0),
      msrcBufNeedFlush(MFALSE),
      miSensorIdx(iSensorIdx) {
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log.simager", 0);
  if (NULL != pImageBuffer) {
    mCropRect.p.x = 0;
    mCropRect.p.y = 0;
    mCropRect.s.w = pImageBuffer->getImgSize().w;
    mCropRect.s.h = pImageBuffer->getImgSize().h;
    //
    mCropRect2.p.x = 0;
    mCropRect2.p.y = 0;
    mCropRect2.s.w = pImageBuffer->getImgSize().w;
    mCropRect2.s.h = pImageBuffer->getImgSize().h;
  }
}

/*******************************************************************************
 *
 ********************************************************************************/
SImager::~SImager() {
  if (mpImgTransform != nullptr) {
    mpImgTransform->destroyInstance();
  }
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::execute(MBOOL bHWSharing,
                 MUINT32 u4Fps,
                 EStage_T const stage,
                 MUINT32 const u4TimeoutMs) {
  FUNCTION_LOG_START;
  MBOOL ret;
  //
  if (!mpSrcImgBuf || !mpDstImgBuf) {
    MY_LOGE("src(%p), dst(%p)", mpSrcImgBuf, mpDstImgBuf);
    return MFALSE;
  }
  //
  if (!isSupportedSrcFormat((NSCam::EImageFormat)mpSrcImgBuf->getImgFormat())) {
    MY_LOGE("Unsupport source format:0x%x", mpSrcImgBuf->getImgFormat());
    return MFALSE;
  }

  MY_LOGD_IF(mLogLevel,
             "src(%p) dst(%p)(fmt, width, height, trans)(0x%x, %d, %d, 0x%x) "
             "roi(x, y, w, h) = (%d, %d, %d, %d)",
             mpSrcImgBuf, mpDstImgBuf, mpDstImgBuf->getImgFormat(),
             mpDstImgBuf->getImgSize().w, mpDstImgBuf->getImgSize().h,
             mu4Transform, mCropRect.p.x, mCropRect.p.y, mCropRect.s.w,
             mCropRect.s.h);
  if (mpDstImgBuf2 != nullptr) {
    MY_LOGD_IF(mLogLevel,
             "src(%p) dst2(%p)(fmt, width, height, trans)(0x%x, %d, %d, 0x%x) "
             "roi(x, y, w, h) = (%d, %d, %d, %d)",
             mpSrcImgBuf, mpDstImgBuf2, mpDstImgBuf2->getImgFormat(),
             mpDstImgBuf2->getImgSize().w, mpDstImgBuf2->getImgSize().h,
             mu4Transform2, mCropRect2.p.x, mCropRect2.p.y, mCropRect2.s.w,
             mCropRect2.s.h);
  }
  if (eImgFmt_JPEG == mpDstImgBuf->getImgFormat()) {
    auto pJpegCodec = IJpegCodec::createInstance();
    ret = pJpegCodec->encode(mpSrcImgBuf, mpDstImgBuf, mCropRect, mu4Transform,
        mu4Quality, mu4IsSOI, meCodecType, u4TimeoutMs, msrcBufNeedFlush,
        mu4BsOffset);
    pJpegCodec->destroyInstance();
  } else if (mpDstImgBuf->getImgFormat() == eImgFmt_HEIF) {
    HeifCodec pHeifCodec;
    ret = pHeifCodec.encode(mpSrcImgBuf, mpDstImgBuf, mu4Quality);
    mu4GridInfoOffset = pHeifCodec.getGridInfoOffset();
  } else {
    if (mpDstImgBuf2 != nullptr) {
      ret = imgTransform(mpSrcImgBuf, mpDstImgBuf, mpDstImgBuf2,
                       mCropRect, mCropRect2, mu4Transform, mu4Transform2,
                       u4TimeoutMs, stage, bHWSharing, u4Fps);
    } else {
      ret = imgTransform(mpSrcImgBuf, mpDstImgBuf, mCropRect, mu4Transform,
                         u4TimeoutMs, stage, bHWSharing, u4Fps);
    }
  }

  FUNCTION_LOG_END;
  //
  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::setSourceImgBuffer(mcam::IImageBuffer const* pImgBuffer) {
  MY_LOGD_IF(mLogLevel, "src imgbuf(%p)", pImgBuffer);
  mpSrcImgBuf = pImgBuffer;
  // set crop info to default crop domain
  if (NULL != pImgBuffer) {
    mCropRect.p.x = 0;
    mCropRect.p.y = 0;
    mCropRect.s.w = pImgBuffer->getImgSize().w;
    mCropRect.s.h = pImgBuffer->getImgSize().h;
  }
  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::setTargetImgBuffer(mcam::IImageBuffer const* pImgBuffer) {
  MY_LOGD_IF(mLogLevel, "dst imgbuf(%p)", pImgBuffer);
  mpDstImgBuf = pImgBuffer;

  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::setTargetImgBuffer(mcam::IImageBuffer const* pImgBuffer,
                            mcam::IImageBuffer const* pImgBuffer2) {
  MY_LOGD_IF(mLogLevel, "dst imgbuf(%p) imgbuf2(%p)", pImgBuffer, pImgBuffer2);
  mpDstImgBuf = pImgBuffer;
  mpDstImgBuf2 = pImgBuffer2;

  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::setTransform(MUINT32 const u4Transform) {
  MY_LOGD_IF(mLogLevel, "Ori Transform = 0x%x, Target Transfrom = 0x%x",
             mu4Transform, u4Transform);
  mu4Transform = u4Transform;
  mu4Transform2 = u4Transform;

  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::setTransform(MUINT32 const u4Transform,
                      MUINT32 const u4Transform2) {
  MY_LOGD_IF(mLogLevel, "Ori Transform = 0x%x Ori Transform2 = 0x%x, "
                        "Target Transfrom = 0x%x Target Transfrom = 0x%x",
                        mu4Transform, mu4Transform2, u4Transform, u4Transform2);
  mu4Transform = u4Transform;
  mu4Transform2 = u4Transform2;

  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::setCropROI(MRect const rCropRect) {
  MY_LOGD_IF(mLogLevel, "roi (x, y, w, h) = (%d, %d, %d, %d)", rCropRect.p.x,
             rCropRect.p.y, rCropRect.s.w, rCropRect.s.h);
  if (rCropRect.p.x + rCropRect.s.w > mpSrcImgBuf->getImgSize().w) {
    MY_LOGE("Crop x + w > source width");
    return MFALSE;
  } else if (rCropRect.p.y + rCropRect.s.h > mpSrcImgBuf->getImgSize().h) {
    MY_LOGE("Crop y + h > source height");
    return MFALSE;
  }

  mCropRect = rCropRect;
  mCropRect2 = rCropRect;

  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::setCropROI(MRect const rCropRect,
                    MRect const rCropRect2) {
  MY_LOGD_IF(mLogLevel, "roi (x, y, w, h) = (%d, %d, %d, %d)", rCropRect.p.x,
             rCropRect.p.y, rCropRect.s.w, rCropRect.s.h);
  MY_LOGD_IF(mLogLevel, "roi2 (x, y, w, h) = (%d, %d, %d, %d)", rCropRect2.p.x,
             rCropRect2.p.y, rCropRect2.s.w, rCropRect2.s.h);

  if (rCropRect.p.x + rCropRect.s.w > mpSrcImgBuf->getImgSize().w) {
    MY_LOGE("Crop x + w > source width");
    return MFALSE;
  } else if (rCropRect.p.y + rCropRect.s.h > mpSrcImgBuf->getImgSize().h) {
    MY_LOGE("Crop y + h > source height");
    return MFALSE;
  }

  if (rCropRect2.p.x + rCropRect2.s.w > mpSrcImgBuf->getImgSize().w) {
    MY_LOGE("Crop2 x + w > source width");
    return MFALSE;
  } else if (rCropRect2.p.y + rCropRect2.s.h > mpSrcImgBuf->getImgSize().h) {
    MY_LOGE("Crop2 y + h > source height");
    return MFALSE;
  }

  mCropRect = rCropRect;
  mCropRect2 = rCropRect2;

  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::setEncodeParam(MUINT32 const& u4IsSOI,
                        MUINT32 const& u4Quality,
                        MUINT32 const eCodecType,
                        MBOOL const srcBufNeedFlush,
                        size_t const u4BsOffset) {
  MY_LOGD_IF(
      mLogLevel,
      "enc param (SOI, Quality, type, flush, offset) = (%d, %d, %d, %d, %zu)",
      u4IsSOI, u4Quality, eCodecType, srcBufNeedFlush, u4BsOffset);

  mu4IsSOI = u4IsSOI;
  mu4Quality = u4Quality;
  meCodecType = eCodecType;
  msrcBufNeedFlush = srcBufNeedFlush;
  mu4BsOffset = u4BsOffset;
  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::imgTransform(mcam::IImageBuffer const* pSrcBufInfo,
                      mcam::IImageBuffer const* pDstBufInfo,
                      MRect const rROI,
                      MUINT32 const u4Transform,
                      MUINT32 const u4TimeOutInMs,
                      EStage_T const stage,
                      MBOOL bHWSharing,
                      MUINT32 u4Fps) {
  FUNCTION_LOG_START;
  MBOOL ret = MTRUE;
  //
  if (!mpImgTransform) {
    mpImgTransform = IImageTransform::createInstance("SImage", miSensorIdx);
  }
  ret = mpImgTransform->execute(pSrcBufInfo, pDstBufInfo, NULL, rROI,
                          u4Transform, u4TimeOutInMs, stage, bHWSharing, u4Fps);
  //
  FUNCTION_LOG_END;
  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::imgTransform(mcam::IImageBuffer const* pSrcBufInfo,
                      mcam::IImageBuffer const* pDstBufInfo,
                      mcam::IImageBuffer const* pDstBufInfo2,
                      MRect const rROI,
                      MRect const rROI2,
                      MUINT32 const u4Transform,
                      MUINT32 const u4Transform2,
                      MUINT32 const u4TimeOutInMs,
                      EStage_T const stage,
                      MBOOL bHWSharing,
                      MUINT32 u4Fps) {
  FUNCTION_LOG_START;
  MBOOL ret = MTRUE;
  //
  if (!mpImgTransform) {
    mpImgTransform = IImageTransform::createInstance("SImage", miSensorIdx);
  }
  ret = mpImgTransform->execute(pSrcBufInfo, pDstBufInfo, pDstBufInfo2,
                               rROI, rROI2, u4Transform, u4Transform2,
                               u4TimeOutInMs, stage, bHWSharing, u4Fps);
  //
  FUNCTION_LOG_END;
  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
SImager::isSupportedSrcFormat(EImageFormat const eFmt) {
  EImageFormat eUnSupportFmtList[] = {
      eImgFmt_BAYER8,   eImgFmt_BAYER10, eImgFmt_BAYER12, eImgFmt_NV21_BLK,
      eImgFmt_NV12_BLK, eImgFmt_JPEG,    eImgFmt_RGB888,  eImgFmt_ARGB888};
  //
  for (MUINT32 i = 0; i < sizeof(eUnSupportFmtList) / sizeof(EImageFormat);
       i++) {
    if (eFmt == eUnSupportFmtList[i]) {
      return MFALSE;
    }
  }

  return MTRUE;
}

/******************************************************************************
 *
 ******************************************************************************/
unsigned int
SImager::
getHeifDstBufferSize(MSize srcSize, EImageFormat imgFmt) {
    return HeifCodec::getDstBufferSize(srcSize, imgFmt);
}
