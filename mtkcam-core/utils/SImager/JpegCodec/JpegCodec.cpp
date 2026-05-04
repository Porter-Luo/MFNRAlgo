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
#define LOG_TAG "MtkCam/JpegCodec"
//
#include <mtkcam-interfaces/utils/std/ULog.h>
#include "MyUtils.h"
//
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
#include <mtkcam-core/utils/SImager/IImageTransform.h>
#include <mtkcam-core/utils/SImager/ISImagerDataTypes.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/common.h>
//
#include <assert.h>
#include <stdlib.h>
#include <memory>
//
#if 1 == MTKCAM_USE_LEGACY_JPEGHW
// jpeg encoder
#include <enc/jpeg_hal.h>
#define JPEG_HAL_SUPPORT
#endif
//
// image transform
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/std/Format.h>
//
#include "./inc/JpegCodec.h"

#define MEDIA_PATH "data/vendor/trans"

#define CHECK_OBJECT(x)              \
  {                                  \
    if (x == NULL) {                 \
      MY_LOGE("Null %s Object", #x); \
      return MFALSE;                 \
    }                                \
  }
/*******************************************************************************
 *
 ********************************************************************************/
namespace NSCam {
namespace NSSImager {

////////////////////////////////////////////////////////////////////////////////

/*******************************************************************************
 *
 ********************************************************************************/
JpegCodec::JpegCodec() : mi4ErrorCode(0) {
  mu4DumpFlag = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.dump", 0);
  mEnableLog = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log.simager", 0);
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
JpegCodec::encode(mcam::IImageBuffer const* pSrcBufInfo,
                  mcam::IImageBuffer const* pDstBufInfo,
                  MRect const rROI,
                  MUINT32 const u4Transform,
                  MUINT32 const u4Quality,
                  MUINT32 const u4IsSOI,
                  MUINT32 const eCodecType,
                  MUINT32 const u4TimeoutMs,
                  MBOOL const srcBufNeedFlush,
                  size_t const u4BsOffset) {
  MBOOL ret = MTRUE;
  if (checkIfNeedImgTransform(eCodecType, pSrcBufInfo, pDstBufInfo, rROI,
                              u4Transform)) {
    //
    std::shared_ptr<mcam::IImageBuffer> pImageBuff;
    int format = pSrcBufInfo->getImgFormat();
    MUINT32 u4AlignedWidth = pDstBufInfo->getImgSize().w;
    MUINT32 u4AlignedHeight = pDstBufInfo->getImgSize().h;

    if (!isSupportedFormat((NSCam::EImageFormat)format)) {
      MY_LOGW("use yuy2 for jpeg encode");
      // default format
      format = eImgFmt_YUY2;
    } else if ((NSCam::EImageFormat)format == eImgFmt_AFBC_NV12 ||
               (NSCam::EImageFormat)format == eImgFmt_AFBC_NV21) {
      MY_LOGE("Not support AFBC yuv to do ImgTrsf.");
      return MFALSE;
    }

    {
      // Jpeg code width/height should be aligned
      MUINT32 w_align = 0, h_align = 0, w_stride_align = 0, h_stride_align = 0;
      getAlignment(eCodecType, format, &w_align, &h_align, &w_stride_align,
                   &h_stride_align);

      u4AlignedWidth = (~(w_align - 1)) & ((w_align - 1) + u4AlignedWidth);
      u4AlignedHeight = (~(h_align - 1)) & ((h_align - 1) + u4AlignedHeight);
      MY_LOGW(
          "[encode] Ori (width, height) = (%d, %d), Aligned (width, height) = "
          "(%d, %d) u4Transform(%d)",
          pSrcBufInfo->getImgSize().w, pSrcBufInfo->getImgSize().h,
          u4AlignedWidth, u4AlignedHeight, u4Transform);
    }

    if (!allocYuvMem(pImageBuff, MSize(u4AlignedWidth, u4AlignedHeight), format,
                     pSrcBufInfo->getImgSize(), pSrcBufInfo->getColorSpace())) {
      return MFALSE;
    }

    //
    IImageTransform* pImgTransform = IImageTransform::createInstance();

    if (!pImgTransform) {
      MY_LOGE("createInstance pImgTransform fail");
      return MFALSE;
    }

    ret = pImageBuff->lockBuf(
        LOG_TAG, mcam::eBUFFER_USAGE_HW_CAMERA_WRITE |
        mcam::eBUFFER_USAGE_SW_MASK);
    if (!ret) {
      MY_LOGE("LockBuffer failes, please check VA usage!");
      assert(1);
    }
    pImageBuff->setExtParam(pDstBufInfo->getImgSize());

    ret = pImageBuff->syncCache(mcam::eCACHECTRL_INVALID);

    ret =
        ret && pImgTransform->execute(pSrcBufInfo, pImageBuff.get(), NULL, rROI,
                                      u4Transform, u4TimeoutMs);  // 10s timeout

    if (ret && mu4DumpFlag) {
      char fileName[256] = {0};
      int snpret = 0;
      snpret = snprintf(fileName, sizeof(fileName), "/%s/trans_%dx%d.yuv",
               MEDIA_PATH, u4AlignedWidth, u4AlignedHeight);
      if (snpret < 0) {
        MY_LOGE("snprintf failed!");
      }
      pImageBuff->saveToFile(fileName);
    }

    pImgTransform->destroyInstance();
    // (2). Encode
    MSize srcImgSize = pImageBuff->getImgSize();
    if ((pDstBufInfo->getImgSize().w != u4AlignedWidth) ||
        (pDstBufInfo->getImgSize().h != u4AlignedHeight)) {
      srcImgSize = pSrcBufInfo->getImgSize();
      if ((u4Transform == eTransform_ROT_90) ||
          (u4Transform == eTransform_ROT_270))
        srcImgSize = MSize(srcImgSize.h, srcImgSize.w);
      else
        srcImgSize = pSrcBufInfo->getImgSize();
    }
    ret = ret &&
          encode(pImageBuff.get(), pDstBufInfo, u4Quality, u4IsSOI, eCodecType,
                 u4TimeoutMs, srcBufNeedFlush, srcImgSize, u4BsOffset);
    ret = pImageBuff->unlockBuf(LOG_TAG) && ret;

    //
  } else {
    ret = encode(pSrcBufInfo, pDstBufInfo, u4Quality, u4IsSOI, eCodecType,
                 u4TimeoutMs, srcBufNeedFlush, pSrcBufInfo->getImgSize(),
                 u4BsOffset);
  }
  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
JpegCodec::encode(mcam::IImageBuffer const* pSrcBufInfo,
                  mcam::IImageBuffer const* pDstBufInfo,
                  MUINT32 const u4Quality,
                  MUINT32 const u4IsSOI,
                  MUINT32 const eCodecType,
                  MUINT32 const u4TimeoutMs __attribute__((unused)),
                  MBOOL const srcBufNeedFlush,
                  MSize const imgSize,
                  size_t const u4BsOffset) {
  FUNCTION_LOG_START;
  // MtkCamUtils::CamProfile profile("encode", "JpegCodec");
  MBOOL ret = MTRUE;
#ifdef JPEG_HAL_SUPPORT
  JpgEncHal* pJpgEncoder = new JpgEncHal();
  CHECK_OBJECT(pJpgEncoder);

  MUINT32 planenum = 0;
  MUINT32 encfmt = JpgEncHal::kENC_YUY2_Format;
  MUINT32 plane[3] = {0};
  JpgEncHal::EncLockType lockType = JpgEncHal::JPEG_ENC_LOCK_HW_FIRST;
  switch (eCodecType) {
    case JPEGENC_HW_FIRST:
      lockType = JpgEncHal::JPEG_ENC_LOCK_HW_FIRST;
      break;
    case JPEGENC_SW:
      lockType = JpgEncHal::JPEG_ENC_LOCK_SW_ONLY;
      break;
    case JPEGENC_HW_ONLY:
      lockType = JpgEncHal::JPEG_ENC_LOCK_HW_ONLY;
      MY_LOGD("Force using hw to encode jpeg");
      break;
    default:
      break;
  }

  // check
  MY_LOGD("src(%p): %dx%d addr: 0x%zx, dst(%p): %dx%d addr: 0x%zx, "
      "format: 0x%x, Offset(%zu), quality(%d)",
      pSrcBufInfo, pSrcBufInfo->getImgSize().w,
      pSrcBufInfo->getImgSize().h, pSrcBufInfo->getBufVA(0),
      pDstBufInfo, pDstBufInfo->getImgSize().w,
      pDstBufInfo->getImgSize().h, pDstBufInfo->getBufVA(0),
      pDstBufInfo->getImgFormat(), u4BsOffset, u4Quality);

  // (1). Lock
  if (!pJpgEncoder->LevelLock(lockType)) {
    MY_LOGE("can't lock jpeg resource");
    goto EXIT;
  }

  if (!mapToJpgFmt(pSrcBufInfo->getImgFormat(), &encfmt, &planenum)) {
    MY_LOGE("map to jpeg fmt failed: 0x%x", pSrcBufInfo->getImgFormat());
    goto EXIT;
  }

  // (2). size, format, addr
  if (planenum == 1) {
    if (eCodecType == JPEGENC_SW) {
      ret = pJpgEncoder->setEncSize(imgSize.w, imgSize.h,
                                    static_cast<JpgEncHal::EncFormat>(encfmt),
                                    srcBufNeedFlush) &&
            pJpgEncoder->setSrcAddr(
                reinterpret_cast<void*>(pSrcBufInfo->getBufVA(0)),
                reinterpret_cast<void*>(NULL)) &&
            pJpgEncoder->setSrcBufSize(pSrcBufInfo->getBufStridesInBytes(0),
                                       pSrcBufInfo->getBufSizeInBytes(0), 0);
      MY_LOGD("SW encode, encode stride : %d",
              (int)pSrcBufInfo->getBufStridesInBytes(0));
    } else {
      ret = pJpgEncoder->setEncSize(imgSize.w, imgSize.h,
                                    static_cast<JpgEncHal::EncFormat>(encfmt),
                                    srcBufNeedFlush) &&
            pJpgEncoder->setSrcAddr(
                reinterpret_cast<void*>(pSrcBufInfo->getBufVA(0)),
                reinterpret_cast<void*>(NULL)) &&
            pJpgEncoder->setSrcBufSize(pSrcBufInfo->getBufStridesInBytes(0),
                                       pSrcBufInfo->getBufSizeInBytes(0), 0);
      MY_LOGD("HW encode, encode stride : %d",
              (int)pSrcBufInfo->getBufStridesInBytes(0));
    }
  } else if (planenum == 2) {
    if (eCodecType == JPEGENC_SW) {
      ret = pJpgEncoder->setEncSize(imgSize.w, imgSize.h,
                                    static_cast<JpgEncHal::EncFormat>(encfmt),
                                    srcBufNeedFlush) &&
            pJpgEncoder->setSrcAddr(
                reinterpret_cast<void*>(pSrcBufInfo->getBufVA(0)),
                reinterpret_cast<void*>(pSrcBufInfo->getBufVA(1))) &&
            pJpgEncoder->setSrcBufSize(pSrcBufInfo->getBufStridesInBytes(0),
                                       pSrcBufInfo->getBufSizeInBytes(0),
                                       pSrcBufInfo->getBufSizeInBytes(1));
      MY_LOGD("SW encode, encode stride : %d",
              (int)pSrcBufInfo->getBufStridesInBytes(0));
    } else {
      ret = pJpgEncoder->setEncSize(imgSize.w, imgSize.h,
                                    static_cast<JpgEncHal::EncFormat>(encfmt),
                                    srcBufNeedFlush) &&
            pJpgEncoder->setSrcAddr(
                reinterpret_cast<void*>(pSrcBufInfo->getBufVA(0)),
                reinterpret_cast<void*>(pSrcBufInfo->getBufVA(1))) &&
            pJpgEncoder->setSrcBufSize(pSrcBufInfo->getBufStridesInBytes(0),
                                       pSrcBufInfo->getBufSizeInBytes(0),
                                       pSrcBufInfo->getBufSizeInBytes(1));
      MY_LOGD("HW encode, encode stride : %d",
              (int)pSrcBufInfo->getBufStridesInBytes(0));
    }
  } else if (planenum == 3) {
    ret = pJpgEncoder->setEncSize(imgSize.w, imgSize.h,
                                  static_cast<JpgEncHal::EncFormat>(encfmt),
                                  srcBufNeedFlush)
          // workaround for YV12
          && pJpgEncoder->setSrcAddr(
                 reinterpret_cast<void*>(pSrcBufInfo->getBufVA(0)),
                 reinterpret_cast<void*>(pSrcBufInfo->getBufVA(2)),
                 reinterpret_cast<void*>(pSrcBufInfo->getBufVA(1))) &&
          pJpgEncoder->setSrcBufSize(pSrcBufInfo->getBufStridesInBytes(0),
                                     pSrcBufInfo->getBufSizeInBytes(0),
                                     pSrcBufInfo->getBufSizeInBytes(1),
                                     pSrcBufInfo->getBufSizeInBytes(2),
                                     pSrcBufInfo->getBufStridesInBytes(1));
  } else {
    MY_LOGE("Not support image format:0x%x",
            (NSCam::EImageFormat)pSrcBufInfo->getImgFormat());
    goto EXIT;
  }

  // (3). set quality
  ret = ret &&
        pJpgEncoder->setQuality(u4Quality) &&
        // (4). dst addr, size
        pJpgEncoder->setDstAddr(
            reinterpret_cast<void*>(pDstBufInfo->getBufVA(0))) &&
        pJpgEncoder->setDstSize(pDstBufInfo->getBufSizeInBytes(0));

  // (5). ion mode
  {
    MINT32 srcfd_count = pSrcBufInfo->getFDCount();
    MINT32 dstfd_count = pDstBufInfo->getFDCount();
    // set Ion mode
    // jpeg encoder doesn't support 3 plane yet
    if (planenum < 3 && srcfd_count && dstfd_count) {
      MINT srcfd0 = -1, srcfd1 = -1;

      // MY_LOGD("ion mode(1)");
      pJpgEncoder->setIonMode(1);

      if (planenum == 2) {
        if (srcfd_count == 1) {
          srcfd0 = srcfd1 = pSrcBufInfo->getFD(0);
        } else {
          srcfd0 = pSrcBufInfo->getFD(0);
          srcfd1 = pSrcBufInfo->getFD(1);
        }
      } else {
        srcfd0 = pSrcBufInfo->getFD(0);
      }

      MY_LOGD("set src fd %d, %d", srcfd0, srcfd1);
      pJpgEncoder->setSrcFD(srcfd0, srcfd1);
      pJpgEncoder->setDstFD(pDstBufInfo->getFD(0));
      pJpgEncoder->setDstOffset(u4BsOffset);
    } else if (planenum == 3 || (!srcfd_count && !dstfd_count)) {
      // MY_LOGD("ion mode(0)");
      pJpgEncoder->setIonMode(0);
    } else {
      ret = MFALSE;
      MY_LOGE("not support yet src fd count %d, dst fd count %d", srcfd_count,
              dstfd_count);
    }
  }

  // (6). set SOI
  pJpgEncoder->enableSOI((u4IsSOI > 0) ? 1 : 0);

  // (7).  Start

  MUINT32 u4EncSize;
  if (pJpgEncoder->start(&u4EncSize)) {
    MY_LOGD("Jpeg encode done, size = %d", u4EncSize);
    ret = (const_cast<mcam::IImageBuffer*>(pDstBufInfo))
          ->setBitstreamSize(u4EncSize);
  } else {
    MY_LOGE("encode start failed");
    ret = MFALSE;
    pJpgEncoder->unlock();
    goto EXIT;
  }

  pJpgEncoder->unlock();
  // profile.print();

EXIT:

  if (!ret) {
    // dump settings
    MY_LOGE("lock type 0x%x", eCodecType);
    MUINT32 plane = Utils::Format::queryPlaneCount(pSrcBufInfo->getImgFormat());
    MY_LOGE(
        " fmt 0x%x, wxh %dx%d, va 0x%zx/0x%zx, fd %d/%d, size "
        "%zu/%zu",
        pSrcBufInfo->getImgFormat(), pSrcBufInfo->getImgSize().w,
        pSrcBufInfo->getImgSize().h, pSrcBufInfo->getBufVA(0),
        plane > 1 ? pSrcBufInfo->getBufVA(1) : 0, pSrcBufInfo->getFD(0),
        plane > 1 ? pSrcBufInfo->getFD(1) : 0,
        pSrcBufInfo->getBufSizeInBytes(0),
        plane > 1 ? pSrcBufInfo->getBufSizeInBytes(1) : 0);
    MY_LOGE("quality %u, dstVA 0x%zx, size %zu, soi %d", u4Quality,
            pDstBufInfo->getBufVA(0),
            pDstBufInfo->getBufSizeInBytes(0), u4IsSOI);
  }
  delete pJpgEncoder;

  FUNCTION_LOG_END;
#else
#warning[jpeg hal not ready yet]
#endif
  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
JpegCodec::isSupportedFormat(EImageFormat const eFmt) {
  MY_LOGD("Format:0x%x", eFmt);

  switch (eFmt) {
    case eImgFmt_YUY2:
    // case eImgFmt_UYVY:
    case eImgFmt_NV12:
    case eImgFmt_AFBC_NV12:
    case eImgFmt_NV21:
    case eImgFmt_AFBC_NV21:
    case eImgFmt_YV12:
      return MTRUE;
    default:
      break;
  }
  MY_LOGD("not supported fmt 0x%x", eFmt);
  return MFALSE;
}

/******************************************************************************
 *
 *******************************************************************************/
MBOOL
JpegCodec::getAlignment(MUINT32 const eCodecType,
                        MINT32 const eFmt,
                        MUINT32* width,
                        MUINT32* height,
                        MUINT32* stride_width,
                        MUINT32* stride_height) {
  if (eCodecType == JPEGENC_SW) {
    *width = 1;
    *height = 1;
    *stride_width = 1;
    *stride_height = 1;
    return MTRUE;
  }
  // HW alignment
  // width/heigh alignment should in 2^k form
  switch (eFmt) {
    case eImgFmt_YUY2:
      *width = 16;
      *height = 8;
      *stride_width = 32;
      *stride_height = 8;
      return MTRUE;
#if 0
        case eImgFmt_UYVY:  // sw
#endif
    case eImgFmt_NV12:
    case eImgFmt_NV21:
      *width = 16;
      *height = 16;
      *stride_width = 16;
      *stride_height = 16;
      return MTRUE;
    case eImgFmt_AFBC_NV12:
    case eImgFmt_AFBC_NV21:
      *width = 32;
      *height = 32;
      *stride_width = 32;
      *stride_height = 32;
      return MTRUE;
    case eImgFmt_YV12:  // sw, no limitation
      *width = 1;
      *height = 1;
      *stride_width = 1;
      *stride_height = 1;
      return MTRUE;
    default:
      // jpeg not support
      break;
  }
  return MFALSE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
JpegCodec::mapToJpgFmt(MINT32 imgfmt, MUINT32* jpgfmt, MUINT32* planenum) {
  switch (imgfmt) {
    case eImgFmt_YUY2:
      *planenum = 1;
#ifdef JPEG_HAL_SUPPORT
      *jpgfmt = JpgEncHal::kENC_YUY2_Format;
#endif
      break;
    case eImgFmt_AFBC_NV12:
    case eImgFmt_AFBC_NV21:
      *planenum = 1;
      *jpgfmt = JpgEncHal::kENC_YUV8B_AFBC_Format;
      break;
#if 0
        case eImgFmt_UYVY:
            *planenum = 1;
            *jpgfmt = JpgEncHal::kENC_UYVY_Format;
            break;
#endif
    case eImgFmt_NV12:
      *planenum = 2;
#ifdef JPEG_HAL_SUPPORT
      *jpgfmt = JpgEncHal::kENC_NV12_Format;
#endif
      break;
    case eImgFmt_NV21:
      *planenum = 2;
#ifdef JPEG_HAL_SUPPORT
      *jpgfmt = JpgEncHal::kENC_NV21_Format;
#endif
      break;
    case eImgFmt_YV12:
      *planenum = 3;
      *jpgfmt = JpgEncHal::kENC_YV12_Format;
      break;
    default:
      return MFALSE;
  }
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
JpegCodec::checkIfNeedImgTransform(MUINT32 const eCodecType,
                                   mcam::IImageBuffer const* pSrcBufInfo,
                                   mcam::IImageBuffer const* pDstBufInfo,
                                   MRect const rROI,
                                   MUINT32 const u4Transform

) {
  MSize srcSize = pSrcBufInfo->getImgSize();
  MSize dstSize = pDstBufInfo->getImgSize();
  int format = pSrcBufInfo->getImgFormat();

  // resize
  if (dstSize != srcSize) {
    MY_LOGD("Resize src =(%d,%d), dst=(%d,%d)",
            srcSize.w, srcSize.h,
            dstSize.w, dstSize.h);
    return MTRUE;
  }

  // check if src meets alignment
  {
    MUINT32 w_align, h_align, w_stride_align, h_stride_align;
    if (getAlignment(eCodecType, format, &w_align,
                     &h_align, &w_stride_align, &h_stride_align)) {
      if ((NSCam::EImageFormat)format == eImgFmt_AFBC_NV12 ||
          (NSCam::EImageFormat)format == eImgFmt_AFBC_NV21) {
        if (((pSrcBufInfo->getBufStridesInBytes(0) & (w_stride_align - 1))
          != 0)) {
          MY_LOGW("AFBC Yuv buffer width is not 32-align");
          return MTRUE;
        }
      } else {
        if ((((pSrcBufInfo->getBufStridesInBytes(0) & (w_stride_align - 1)) !=
              0) ||
            (((pSrcBufInfo->getBufSizeInBytes(0) /
                pSrcBufInfo->getBufStridesInBytes(0)) &
              (h_stride_align - 1)) != 0))) {
          MY_LOGD(
              "encType 0x%x, src fmt 0x%x, stride width/stride height not "
              "aligh to %dx/%dx, src =(%d, %d), stride = (%d, %d)",
              eCodecType, format, w_stride_align,
              h_stride_align, srcSize.w, srcSize.h,
              static_cast<int>(pSrcBufInfo->getBufStridesInBytes(0)),
              static_cast<int>(pSrcBufInfo->getBufSizeInBytes(0) /
                              pSrcBufInfo->getBufStridesInBytes(0)));
          return MTRUE;
        }
      }
    }
  }

  // roi
  if (rROI.p.x != 0 || rROI.p.y != 0 ||
      rROI.s.w != srcSize.w ||
      rROI.s.h != srcSize.h) {
    MY_LOGD("Crop , roi = (%d, %d, %d, %d)", rROI.p.x, rROI.p.y, rROI.s.w,
            rROI.s.h);
    return MTRUE;
  }
  // image transform
  if (0 != u4Transform) {
    MY_LOGD("u4Transform: %d", u4Transform);
    return MTRUE;
  }
  // JPEG format but source format not support
  if (!isSupportedFormat((NSCam::EImageFormat)format)) {
    MY_LOGD("Not JPEG codec support fmt:0x%x",
            (NSCam::EImageFormat)format);
    return MTRUE;
  }
  //
  MY_LOGV("No need to do image transform");

  return MFALSE;
}

/******************************************************************************
 *
 *******************************************************************************/
MBOOL
JpegCodec::allocYuvMem(std::shared_ptr<mcam::IImageBuffer>& pBuf,
                       MSize const& align_imgSize,
                       int const format,
                       MSize const& imgSize,
                       MINT32 const colorSpace) {
  MUINT32 bufStridesInBytes[3] = {0};

  for (int i = 0; i < static_cast<int>(Utils::Format::queryPlaneCount(format));
       i++) {
    bufStridesInBytes[i] =
        (Utils::Format::queryPlaneWidthInPixels(format, i, align_imgSize.w) *
         Utils::Format::queryPlaneBitsPerPixel(format, i)) >>
        3;
  }
  //
  if (Utils::Format::queryPlaneCount(format) <= 0) {
    MY_LOGE("Error Format %d!\n", format);
    return MFALSE;
  }
  mcam::IImageBufferAllocator::ImgParam imgParam(
      format, align_imgSize,
      mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
      mcam::eBUFFER_USAGE_SW_READ_OFTEN);

  imgParam.colorspace = colorSpace;
  pBuf = mcam::IImageBufferAllocator::alloc("JpegCodec", "YuvMem", imgParam);
  if (pBuf == nullptr) {
    MY_LOGE("NULL YUV Buffer\n");
    return MFALSE;
  }
  //
  MY_LOGD("<YUV> ImgBitsPerPixel:%zu BufSizeInBytes:%zu",
          (pBuf)->getImgBitsPerPixel(), (pBuf)->getBufSizeInBytes(0));
  return MTRUE;
}

/******************************************************************************
 *
 *******************************************************************************/

////////////////////////////////////////////////////////////////////////////////

};  // namespace NSSImager
};  // namespace NSCam
