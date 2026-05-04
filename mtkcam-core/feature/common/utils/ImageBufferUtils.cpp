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
/* MediaTek Inc. (C) 2015. All rights reserved.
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

#define LOG_TAG "MtkCam/IBUS"

#include <mtkcam-interfaces/def/ImageFormat.h>
#include <mtkcam-interfaces/def/UITypes.h>
#include <mtkcam-interfaces/feature/utils/ImageBufferUtils.h>
#include <mtkcam-interfaces/utils/std/Format.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <memory>

CAM_ULOG_DECLARE_MODULE_ID(MOD_IMAGE_BUFFER);

#define BUFFER_USAGE_SW                                         \
  (mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN | \
  mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE)

#define ALIGN_FLOOR(x, a) ((x) & ~((a)-1L))
#define ALIGN_CEIL(x, a) (((x) + (a)-1L) & ~((a)-1L))

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

// ---------------------------------------------------------------------------

using NSCam::ImageBufferUtils;

MBOOL ImageBufferUtils::allocBuffer(std::shared_ptr<mcam::IImageBuffer>& imageBuf,
                                    MUINT32 w,
                                    MUINT32 h,
                                    MUINT32 format,
                                    MBOOL isContinuous,
                                    MUINT32 aligned,
                                    MBOOL isPixelAligned) {
  MBOOL ret = MTRUE;
  std::shared_ptr<mcam::IImageBuffer> pBuf;

  mcam::IImageBufferAllocator::ImgParam param(format, MSize(w, h), BUFFER_USAGE_SW);
  param.continuousPlane = isContinuous;
  if (aligned) {
    if (isPixelAligned)
      param.strideAlignInPixel = aligned;
    else
      param.strideAlignInByte = aligned;
  }

  pBuf = mcam::IImageBufferAllocator::alloc("feature-utils", "", param);
  if (pBuf == NULL) {
    MY_LOGE("pBuf is NULL");
    return MFALSE;
  }

  if (!pBuf->lockBuf(LOG_TAG, BUFFER_USAGE_SW)) {
    MY_LOGE("lock Buffer failed");
    ret = MFALSE;
  } else {
    MY_LOGD("allocBuffer addr(%p) size(%dx%d) format(0x%x)", pBuf.get(), w, h,
            format);

    {
      MY_LOGD("allocBuffer");
      for (size_t i = 0; i < Utils::Format::queryPlaneCount(format); i++) {
        MY_LOGD(" plane:va(%zu:%#" PRIxPTR ")", i, pBuf->getBufVA(i));
      }
    }
    imageBuf = pBuf;
  }

  return ret;
}

void ImageBufferUtils::deallocBuffer(mcam::IImageBuffer* pBuf) {
  if (pBuf == NULL) {
    MY_LOGD("pBuf is NULL, do nothing");
    return;
  }

  // unlock image buffer
  pBuf->unlockBuf(LOG_TAG);
}

void ImageBufferUtils::deallocBuffer(std::shared_ptr<mcam::IImageBuffer>& pBuf) {
  deallocBuffer(pBuf.get());
}

MBOOL ImageBufferUtils::createBuffer(std::shared_ptr<mcam::IImageBuffer>& output_buf,
                                     std::shared_ptr<mcam::IImageBuffer>& input_buf) {
  MINT32 planeCount = input_buf->getPlaneCount();

  MINT32 format = eImgFmt_UNKNOWN;
  if (planeCount == 3) {
    format = *(reinterpret_cast<MINT32*>(input_buf->getBufVA(2)));
  } else {
    format = input_buf->getImgFormat();
  }

  mcam::IImageBufferAllocator::ImgParam param = mcam::IImageBufferAllocator::ImgParam(
      format, input_buf->getImgSize(), BUFFER_USAGE_SW);

  for (int i = 0; i < planeCount; ++i)
    param.strideInByte[i] = input_buf->getBufStridesInBytes(i);

  std::shared_ptr<mcam::IImageBufferHeap> pHeap =
      mcam::IImageBufferHeapFactory::create("feature-utils", "", param);
  if (pHeap == NULL) {
    MY_LOGE("[%s] Stuff ImageBufferHeap create fail", LOG_TAG);
    return MFALSE;
  }

  MINT imgFormat = pHeap->getImgFormat();
  mcam::ImgBufCreator creator(imgFormat);
  std::shared_ptr<mcam::IImageBuffer> pImgBuf = pHeap->createImageBuffer(&creator);
  if (pImgBuf == NULL) {
    MY_LOGE("[%s] Stuff ImageBuffer create fail", LOG_TAG);
    return MFALSE;
  }

  // lock buffer
  if (!(pImgBuf->lockBuf(LOG_TAG, BUFFER_USAGE_SW))) {
    MY_LOGE("[%s] Stuff ImageBuffer lock fail", LOG_TAG);
    return MFALSE;
  }

  output_buf = pImgBuf;
  return MTRUE;
}
