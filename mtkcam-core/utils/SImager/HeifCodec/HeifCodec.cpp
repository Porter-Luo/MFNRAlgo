/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#include "utils/SImager/HeifCodec/HeifCodec.h"

#include <assert.h>
#include <stdlib.h>
#include <memory>

#define LOG_TAG "MtkCam/HeifCodec"
#include "mtkcam-interfaces/utils/std/ULog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_SIMAGER);
#define MY_LOGV(fmt, arg...)  CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...)  CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...)  CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...)  CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...)  CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGV_IF(cond, ...) do { if (cond) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...) do { if (cond) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...) do { if (cond) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...) do { if (cond) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...) do { if (cond) { MY_LOGE(__VA_ARGS__); } }while(0)
#define FUNCTION_LOG_START    MY_LOGD("+");
#define FUNCTION_LOG_END      MY_LOGD("-");

#include "mtkcam-core/utils/SImager/IImageTransform.h"
#include "mtkcam-core/utils/SImager/ISImagerDataTypes.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/common.h"
//
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/std/Format.h"
#include "MyUtils.h"
#include "heic_enc_pipe.h"  // NOLINT
#include "ColorAspect.h"

#define MEDIA_PATH "data/vendor/trans"
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSSImager {


MBOOL
HeifCodec::getAlignment(EImageFormat eFmt,
                        MUINT32* width,
                        MUINT32* height,
                        MUINT32* stride_width,
                        MUINT32* stride_height) {
  // HW alignment
  // width/heigh alignment should in 2^k form
  switch (eFmt) {
    case eImgFmt_YUY2:
      *width = 16;
      *height = 8;
      *stride_width = 32;
      *stride_height = 8;
      return MTRUE;
    case eImgFmt_NV12:
    case eImgFmt_NV21:
    case eImgFmt_YUV_P010:
      *width = 16;
      *height = 16;
      *stride_width = 16;
      *stride_height = 16;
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

MBOOL
HeifCodec::checkIfNeedImgTransform(mcam::IImageBuffer const* pSrcBufInfo) {
  // check if src meets alignment
  {
    MUINT32 w_align, h_align, w_stride_align, h_stride_align;
    if (getAlignment(static_cast<EImageFormat>(pSrcBufInfo->getImgFormat()),
          &w_align, &h_align, &w_stride_align, &h_stride_align)) {
      if ((((pSrcBufInfo->getBufStridesInBytes(0) & (w_stride_align - 1)) !=
            0) ||
           (((pSrcBufInfo->getBufSizeInBytes(0) /
              pSrcBufInfo->getBufStridesInBytes(0)) &
             (h_stride_align - 1)) != 0))) {
        MY_LOGD(
            "src fmt 0x%x, stride width/stride height not aligh "
            "to %dx/%dx, src =(%d, %d), stride = (%d, %d)",
            pSrcBufInfo->getImgFormat(), w_stride_align,
            h_stride_align, pSrcBufInfo->getImgSize().w,
            pSrcBufInfo->getImgSize().h,
            static_cast<int>(pSrcBufInfo->getBufStridesInBytes(0)),
            static_cast<int>(pSrcBufInfo->getBufSizeInBytes(0) /
                             pSrcBufInfo->getBufStridesInBytes(0)));
        return MTRUE;
      }
    }
  }

  return MFALSE;
}

/******************************************************************************
 *
 *******************************************************************************/
MBOOL
HeifCodec::allocYuvMem(std::shared_ptr<mcam::IImageBuffer>& pBuf,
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
  pBuf = mcam::IImageBufferAllocator::alloc("HeifCodec", "YuvMem", imgParam);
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
 ******************************************************************************/
HeifCodec::HeifCodec() : mi4ErrorCode(0), mu4GridInfoOffset(0) {
    mu4DumpFlag = Utils::Properties::property_get_int32(
      "vendor.debug.camera.dump", 0);
    mEnableLog = Utils::Properties::property_get_int32(
      "vendor.debug.camera.log.simager", 0);
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
HeifCodec::encode(const mcam::IImageBuffer* pSrcBufInfo,
    const mcam::IImageBuffer* pDstBufInfo,
    MUINT32 u4Quality) {
  FUNCTION_LOG_START;
  MBOOL ret = MTRUE;
  if (checkIfNeedImgTransform(pSrcBufInfo)) {
    //
    std::shared_ptr<mcam::IImageBuffer> pImageBuff;
    MUINT32 u4AlignedWidth = pSrcBufInfo->getImgSize().w;
    MUINT32 u4AlignedHeight = pSrcBufInfo->getImgSize().h;

    auto format = static_cast<EImageFormat>(pSrcBufInfo->getImgFormat());
    {
      // Jpeg code width/height should be aligned
      MUINT32 w_align = 0, h_align = 0, w_stride_align = 0, h_stride_align = 0;
      getAlignment(format,
          &w_align, &h_align, &w_stride_align, &h_stride_align);

      u4AlignedWidth = (~(w_align - 1)) & ((w_align - 1) + u4AlignedWidth);
      u4AlignedHeight = (~(h_align - 1)) & ((h_align - 1) + u4AlignedHeight);
      MY_LOGW(
          "[encode] Ori (width, height) = (%d, %d), Aligned (width, height) = "
          "(%d, %d)",
          pSrcBufInfo->getImgSize().w, pSrcBufInfo->getImgSize().h,
          u4AlignedWidth, u4AlignedHeight);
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
    pImageBuff->setExtParam(pSrcBufInfo->getImgSize());

    ret = pImageBuff->syncCache(mcam::eCACHECTRL_INVALID);

    ret =
        ret && pImgTransform->execute(pSrcBufInfo, pImageBuff.get(), NULL,
            MRect(MPoint(0, 0), pSrcBufInfo->getImgSize()),
            eTransform_None, 0xFFFFFFFF);  // 10s timeout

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
    ret = ret && encodeImpl(pImageBuff.get(), pSrcBufInfo->getImgSize(),
        pDstBufInfo, u4Quality);
    ret = pImageBuff->unlockBuf(LOG_TAG) && ret;

    //
  } else {
    ret = encodeImpl(pSrcBufInfo, pSrcBufInfo->getImgSize(),
        pDstBufInfo, u4Quality);
  }
  FUNCTION_LOG_END;
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
HeifCodec::encodeImpl(const mcam::IImageBuffer* pSrcBufInfo,
    MSize imgSize,
    const mcam::IImageBuffer* pDstBufInfo,
    MUINT32 u4Quality) {
  FUNCTION_LOG_START;
  // MtkCamUtils::CamProfile profile("encode", "HeifCodec");
  MBOOL ret = MTRUE;
  MUINT32 u4EncSize = 0;
  MUINT32 colorPrimaries = 0;
  MUINT32 colorTransfer = 0;
  MUINT32 colorRange = 0;
  MUINT32 matrixCoeffs = 0;
  mcam::Dataspace colorSpace;

  auto pEnc = std::make_unique<HEICEncHal>();
  if (pEnc == nullptr) {
    MY_LOGE("HEICEncHal is nullptr");
    return MFALSE;
  }

  // (1). Lock
  if (!pEnc->lock()) {
    MY_LOGE("can't lock heif resource");
    return MFALSE;
  }

  HEICEncHal::SrcFormat encFmt;
  if (!mapToFmt(static_cast<EImageFormat>(pSrcBufInfo->getImgFormat()),
        encFmt)) {
    MY_LOGE("map to heif fmt failed: 0x%x", pSrcBufInfo->getImgFormat());
    goto EXIT;
  }

  // (2). size
  ret = pEnc->setEncSize(imgSize.w, imgSize.h, encFmt,
      pSrcBufInfo->getBufStridesInPixel(0));
  if (!ret) {
    MY_LOGE("Not support image format:0x%x", pSrcBufInfo->getImgFormat());
    goto EXIT;
  }

  // (3). set quality, dst size
  ret = ret && pEnc->setQuality(u4Quality)
    && pEnc->setDstSize(pDstBufInfo->getBufSizeInBytes(0));

  // (4). ion mode
  if (int srcfd_count = pSrcBufInfo->getFDCount(),
      dstfd_count = pDstBufInfo->getFDCount();
      srcfd_count && dstfd_count) {
    switch (srcfd_count) {
      case 1:
        pEnc->setSrcFD(pSrcBufInfo->getFD(0));
        break;
      case 2:
        pEnc->setSrcFD(pSrcBufInfo->getFD(0), pSrcBufInfo->getFD(1));
        break;
      case 3:
        pEnc->setSrcFD(pSrcBufInfo->getFD(0), pSrcBufInfo->getFD(1),
                       pSrcBufInfo->getFD(2));
        break;
      default:
        ret = MFALSE;
        MY_LOGE("not support yet src fd count %d, dst fd count %d",
                srcfd_count, dstfd_count);
    }
    pEnc->setDstFD(pDstBufInfo->getFD(0));
  } else {
    ret = MFALSE;
    MY_LOGE("not support yet src fd count %d, dst fd count %d",
            srcfd_count, dstfd_count);
  }

  // (5).  set color param
  colorSpace = static_cast<mcam::Dataspace>(pSrcBufInfo->getColorSpace());
  colorPrimaries = mapToV4L2ColorPrimaries(colorSpace);
  colorTransfer = mapToV4L2ColorTransfer(colorSpace);
  colorRange = mapToV4L2ColorRange(colorSpace);
  MY_LOGD("Set color param, colorSpace: %d, colorPrimaries: %u, "
    "colorTransfer: %u, colorRange: %u", colorSpace, colorPrimaries,
    colorTransfer, colorRange);
  ret = ret &&
    pEnc->setVuiParams(colorRange, colorPrimaries, colorTransfer, matrixCoeffs);

  // (6).  Start
  if (pEnc->start(&u4EncSize)) {
    MY_LOGD("Heif encode done, size = %u", u4EncSize);
    ret = const_cast<mcam::IImageBuffer*>(pDstBufInfo)->setBitstreamSize(
      u4EncSize);
  } else {
    MY_LOGE("encode start failed");
    ret = MFALSE;
  }

  // (7).  parsingGridInfoOffset
  if (ret) {
    auto heifbs_va =
      reinterpret_cast<void*>(pDstBufInfo->getBufVA(0));
    mu4GridInfoOffset = pEnc->parsingGridInfoOffset(heifbs_va, u4EncSize);
  }

  EXIT:
  pEnc->unlock();
  // profile.print();

  if (!ret) {
    // dump settings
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
    MY_LOGE("quality %u, dstVA 0x%zx, size %zu", u4Quality,
            pDstBufInfo->getBufVA(0),
            pDstBufInfo->getBufSizeInBytes(0));
  }
  FUNCTION_LOG_END;
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT32 HeifCodec::mapToV4L2ColorPrimaries(mcam::Dataspace colorSpace) {
  MUINT32 halColorPrimaries = colorSpace & mcam::Dataspace::STANDARD_MASK;
  MUINT32 colorPrimaries;

  switch (halColorPrimaries) {
    case (MUINT32)mcam::Dataspace::STANDARD_UNSPECIFIED:
      colorPrimaries = vcodec::primaries_t::PRIMARIES_UNSPECIFIED;
      break;
    case (MUINT32)mcam::Dataspace::STANDARD_BT709:
      colorPrimaries = vcodec::primaries_t::PRIMARIES_BT709;
      break;
    case (MUINT32)mcam::Dataspace::STANDARD_BT601_625:
    case (MUINT32)mcam::Dataspace::STANDARD_BT601_625_UNADJUSTED:
      colorPrimaries = vcodec::primaries_t::PRIMARIES_BT601_625;
      break;
    case (MUINT32)mcam::Dataspace::STANDARD_BT601_525:
    case (MUINT32)mcam::Dataspace::STANDARD_BT601_525_UNADJUSTED:
      colorPrimaries = vcodec::primaries_t::PRIMARIES_BT601_525;
      break;
    case (MUINT32)mcam::Dataspace::STANDARD_BT2020:
    case (MUINT32)mcam::Dataspace::STANDARD_BT2020_CONSTANT_LUMINANCE:
      colorPrimaries = vcodec::primaries_t::PRIMARIES_BT2020;
      break;
    case (MUINT32)mcam::Dataspace::STANDARD_BT470M:
      colorPrimaries = vcodec::primaries_t::PRIMARIES_BT470_M;
      break;
    case (MUINT32)mcam::Dataspace::STANDARD_FILM:
      colorPrimaries = vcodec::primaries_t::PRIMARIES_GENERIC_FILM;
      break;
    default:
      colorPrimaries = vcodec::primaries_t::PRIMARIES_OTHER;
      break;
  }
  return colorPrimaries;
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT32 HeifCodec::mapToV4L2ColorTransfer(mcam::Dataspace colorSpace) {
  MUINT32 halColorTransfer = colorSpace & mcam::Dataspace::TRANSFER_MASK;
  MUINT32 colorTransfer;

  switch (halColorTransfer) {
    case (MUINT32)mcam::Dataspace::TRANSFER_UNSPECIFIED:
      colorTransfer = vcodec::transfer_t::TRANSFER_UNSPECIFIED;
      break;
    case (MUINT32)mcam::Dataspace::TRANSFER_LINEAR:
      colorTransfer = vcodec::transfer_t::TRANSFER_LINEAR;
      break;
    case (MUINT32)mcam::Dataspace::TRANSFER_SRGB:
      colorTransfer = vcodec::transfer_t::TRANSFER_SRGB;
      break;
    case (MUINT32)mcam::Dataspace::TRANSFER_SMPTE_170M:
      colorTransfer = vcodec::transfer_t::TRANSFER_170M;
      break;
    case (MUINT32)mcam::Dataspace::TRANSFER_GAMMA2_2:
      colorTransfer = vcodec::transfer_t::TRANSFER_GAMMA22;
      break;
    case (MUINT32)mcam::Dataspace::TRANSFER_GAMMA2_8:
      colorTransfer = vcodec::transfer_t::TRANSFER_GAMMA28;
      break;
    case (MUINT32)mcam::Dataspace::TRANSFER_ST2084:
      colorTransfer = vcodec::transfer_t::TRANSFER_ST2084;
      break;
    case (MUINT32)mcam::Dataspace::TRANSFER_HLG:
      colorTransfer = vcodec::transfer_t::TRANSFER_HLG;
      break;
    default:
      colorTransfer = vcodec::transfer_t::TRANSFER_OTHER;
      break;
  }
  return colorTransfer;
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT32 HeifCodec::mapToV4L2ColorRange(mcam::Dataspace colorSpace) {
  MUINT32 halColorRange = colorSpace & mcam::Dataspace::RANGE_MASK;
  MUINT32 colorRange;

  switch (halColorRange) {
    case (MUINT32)mcam::Dataspace::RANGE_UNSPECIFIED:
      colorRange = vcodec::range_t::RANGE_UNSPECIFIED;
      break;
    case (MUINT32)mcam::Dataspace::RANGE_FULL:
      colorRange = vcodec::range_t::RANGE_FULL;
      break;
    case (MUINT32)mcam::Dataspace::RANGE_LIMITED:
      colorRange = vcodec::range_t::RANGE_LIMITED;
      break;
    default:
      colorRange = vcodec::range_t::RANGE_OTHER;
      break;
  }
  return colorRange;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
HeifCodec::mapToFmt(EImageFormat imgFmt, HEICEncHal::SrcFormat& encFmt) {
  switch (imgFmt) {
    case eImgFmt_YUY2:
      encFmt = HEICEncHal::kENC_YUY2_Format;
      break;
    case eImgFmt_NV12:
      encFmt = HEICEncHal::kENC_NV12_Format;
      break;
    case eImgFmt_NV21:
      encFmt = HEICEncHal::kENC_NV21_Format;
      break;
    case eImgFmt_YV12:
      encFmt = HEICEncHal::kENC_YV12_Format;
      break;
    case eImgFmt_YUV_P010:
      encFmt = HEICEncHal::kENC_P010_Format;
      break;
    default:
      return MFALSE;
  }
  return MTRUE;
}

unsigned int
HeifCodec::getDstBufferSize(MSize srcSize, EImageFormat imgFmt) {
  auto pEnc = std::make_unique<HEICEncHal>();
  HEICEncHal::SrcFormat encFmt;
  if (!mapToFmt(imgFmt, encFmt)) {
    MY_LOGE("map to heif fmt failed: 0x%x", imgFmt);
    return 0;
  }
  pEnc->setEncSize(srcSize.w, srcSize.h, encFmt);
  unsigned int size;
  pEnc->getDstBufSize(&size);
  return size;
}

}  // namespace NSSImager
}  // namespace NSCam
