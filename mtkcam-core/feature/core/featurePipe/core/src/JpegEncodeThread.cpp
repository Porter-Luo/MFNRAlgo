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
#include <sys/prctl.h>
#include <sys/stat.h>

#include <string>
#include <memory>

#include "../include/DebugControl.h"
#define PIPE_TRACE TRACE_JPEG_ENCODE_THREAD
#define PIPE_CLASS_TAG "JpegEncodeThread"
#include "../include/PipeLog.h"

#include "../include/JpegEncodeThread.h"
#include "mtkcam-interfaces/utils/exif/StdExif.h"
#include "mtkcam-interfaces/utils/std/Profile.h"
#include "mtkcam-core/utils/SImager/ISImager.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

#define ALLOC_BUFFER_NUM 3

// std::mutex JpegEncodeThread::sSingletonLock;
// std::weak_ptr<JpegEncodeThread> JpegEncodeThread::sEncoder;
static inline MUINT32 _align16(MUINT32 x) {
  const MUINT32 MCU_ALIGN_LENGTH = 16;
  return (((x) + (MCU_ALIGN_LENGTH - 1)) / MCU_ALIGN_LENGTH) * MCU_ALIGN_LENGTH;
}

static MBOOL isHwEncodeSupported(int const format) {
  if (format == eImgFmt_YUY2 || format == eImgFmt_NV12 ||
      format == eImgFmt_NV21)
    return MTRUE;
  return MFALSE;
}

bool JpegEncodeThread::WorkThread::readyToRun() {
  TRACE_FUNC_ENTER();
  prctl(PR_SET_NAME, mThreadName.c_str(), 0, 0, 0);
  TRACE_FUNC_EXIT();
  return true;
}

bool JpegEncodeThread::WorkThread::threadLoop() {
  std::shared_ptr<IIBuffer> buffer = NULL;

  while (mContinue.load(std::memory_order_acquire)) {
    {
      std::unique_lock<std::mutex> lock(mFullImgLock);
      if (mFullImgQueue.empty()) {
        mFullImgCond.wait(lock);
        continue;
      }
      buffer = mFullImgQueue.front();
      mFullImgQueue.pop();
    }

    std::shared_ptr<JpegEncodeThread> encoder = wpEncoder.lock();
    if (encoder == NULL) {
      MY_LOGE("JpegEncodeThread promote failed");
      return false;
    }
    encoder->encode(buffer);
    buffer = NULL;
  }

  return false;
}

void JpegEncodeThread::WorkThread::threadEntry() {
  if (!readyToRun()) {
    return;
  }

  while (threadLoop()) {
  }
}

void JpegEncodeThread::WorkThread::run(const char* name) {
  mThreadName = std::string(name ? name : "unknown");
  mThread = std::thread(&WorkThread::threadEntry, this);
}

void JpegEncodeThread::WorkThread::requestExit() {
  mContinue.store(false, std::memory_order_release);
}

void JpegEncodeThread::WorkThread::join() {
  mThread.join();
}

std::shared_ptr<JpegEncodeThread> JpegEncodeThread::getInstance(
    const MSizeF& finalCrop,
    const char* filename) {
  // std::lock_guard<std::mutex> lock(sSingletonLock);

  std::shared_ptr<JpegEncodeThread> encoder =
    std::make_shared<JpegEncodeThread>(ProtectT(), finalCrop, filename);
  encoder->init();

  return encoder;
}

JpegEncodeThread::JpegEncodeThread(const ProtectT& protectT,
                                   const MSizeF& finalCrop,
                                   const char* filename) {
  MY_LOGD("JpegEncodeThread constructor, crop=(%.2f, %.2f)", finalCrop.w,
          finalCrop.h);
  if (filename != NULL) {
    mFilePath.assign(filename);
  } else {
    char fileName[100];
    int64_t timeNow = Utils::getTimeInMs();
    if (mkdir("/data/vendor/camera_dump/jpegencodethread", S_IRWXU | S_IRWXG)) {
      MY_LOGW("mkdir for jpegencodethread failed");
    }
    int res = snprintf(fileName, sizeof(fileName),
                       "/data/vendor/camera_dump/jpegencodethread/%" PRId64 "",
                       timeNow);
    MY_LOGE_IF((res < 0), "JpegEncode snprintf FAIL!");
    if (mkdir(fileName, S_IRWXU | S_IRWXG)) {
      MY_LOGW("mkdir for jpegencodethread file folder failed");
    }
    res = snprintf(fileName, sizeof(fileName),
                   "/data/vendor/camera_dump/jpegencodethread/%" PRId64
                   "/%" PRId64 ".jpg",
                   timeNow, timeNow);
    MY_LOGE_IF((res < 0), "JpegEncode snprintf FAIL!");
    mFilePath.assign(fileName);
  }

  mpJpegFp = fopen(mFilePath.c_str(), "ab");
  mFinalCrop = finalCrop;
  if (mpJpegFp == NULL) {
    MY_LOGE("fopen mpJpegFp failed");
  }
}

JpegEncodeThread::~JpegEncodeThread() {
  MY_LOGD("JpegEncodeThread destructor");
  mpThread->requestExit();
  mpThread->mFullImgCond.notify_one();
  mpThread->join();

  if (mpJpegFp != NULL) {
    MY_LOGE_IF(fclose(mpJpegFp) != 0, "Close file failed !!!");
    mpJpegFp = NULL;
  }
  IBufferPool::destroy(mpFullImgPool);
}

bool JpegEncodeThread::init() {
  std::shared_ptr<JpegEncodeThread> sharedPtrThread = shared_from_this();
  mpThread = std::make_shared<WorkThread>(sharedPtrThread);
  mpThread->run("FpipeJpgEnc");

  return true;
}

bool JpegEncodeThread::makeExifHeader(MUINT32 width,
                                      MUINT32 height,
                                      MUINT8* exifBuf,
                                      size_t* exifSize) {
  StdExif camExif;
  ExifParams exifParam;
  exifParam.u4ImageWidth = width;
  exifParam.u4ImageHeight = height;
  camExif.init(exifParam, false);
  camExif.make((MUINTPTR)exifBuf, *exifSize);
  camExif.uninit();
  MY_LOGD("image (w,h)=(%d,%d)", width, height);
  return true;
}

bool JpegEncodeThread::prepareBuffers(MUINT32 _width,
                                      MUINT32 _height,
                                      EImageFormat format) {
  MUINT32 width = (mMaxBufSize.w > 0) ? mMaxBufSize.w : _width;
  MUINT32 height = (mMaxBufSize.h > 0) ? mMaxBufSize.h : _height;
  if (mpJpegBuf == NULL) {
    mcam::IImageBufferAllocator::ImgParam imgParam(
        eImgFmt_JPEG, MSize(width, height),
        mcam::eBUFFER_USAGE_HW_CAMERA_WRITE | mcam::eBUFFER_USAGE_SW_MASK);
    imgParam.bufSizeInByte[0] = width * height * 2;
    mpJpegBuf =
        mcam::IImageBufferAllocator::alloc("FpipeJpgUser",
                                  "FpipeJpgEnc", imgParam);
    makeExifHeader(width, height, mExifBuf, &mExifSize);
    MY_LOGD("ExifSize(%zu)", mExifSize);
  }
  if (mpFullImgPool == NULL) {
    mpFullImgPool =
        ImageBufferPool::create("FpipeJpgUser", "FpipeJpgEnc", width, height,
                                format, ImageBufferPool::USAGE_HW_AND_SW);
    mStrideSize.w = width;
    mStrideSize.h = height;
  }
  MY_LOGD("Prepare dst img(%dx%d) fmt(%d)", width, height, format);

  if (mpFullImgPool->peakAvailableSize() <= 1) {
    MY_LOGD("allocate %d buffers (%dx%d)", ALLOC_BUFFER_NUM, width, height);
    mpFullImgPool->allocate(ALLOC_BUFFER_NUM);
  }

  return true;
}

MBOOL JpegEncodeThread::compressJpeg(
    const std::shared_ptr<IIBuffer>& sourceBuffer, bool markFrame) {
  if (sourceBuffer == NULL) {
    return false;
  }
  return compressJpeg(sourceBuffer->getBufPtr(), markFrame);
}

MBOOL JpegEncodeThread::compressJpeg(const mcam::IImageBuffer* srcBuffer,
    bool markFrame, MSize maxSize) {
  if (srcBuffer == NULL) {
    MY_LOGW("srcBuffer == NULL");
    return false;
  }
  mImageSize = srcBuffer->getImgSize();
  EImageFormat format = (EImageFormat)srcBuffer->getImgFormat();
  mMaxBufSize = maxSize;

  MUINT32 pbpp = srcBuffer->getPlaneBitsPerPixel(0);
  MUINT32 ibpp = srcBuffer->getImgBitsPerPixel();
  MUINT32 stride = srcBuffer->getBufStridesInBytes(0);
  pbpp = pbpp ? pbpp : 8;
  MSize strideSize;
  strideSize.w = stride * 8 / pbpp;
  strideSize.w = strideSize.w ? strideSize.w : 1;
  ibpp = ibpp ? ibpp : 8;
  strideSize.h = srcBuffer->getBufSizeInBytes(0) / strideSize.w;
  if (srcBuffer->getPlaneCount() == 1) {
    strideSize.h = strideSize.h * 8 / ibpp;
  }

  prepareBuffers(strideSize.w, strideSize.h, format);

  std::shared_ptr<IIBuffer> dstBuffer = mpFullImgPool->requestIIBuffer();
  if (dstBuffer == NULL) {
    MY_LOGE("request dstBuffer failed");
    return false;
  }
  // dstBuffer->setExtParam(mImageSize);
  dstBuffer->syncCache(mcam::eCACHECTRL_INVALID);

  TRACE_FUNC(
      "compressJpeg mImageSize=%dx%d, stride=%d, pbpp=%d, ibpp=%d, size=%d",
      mImageSize.w, mImageSize.h, srcBuffer->getBufStridesInBytes(0),
      srcBuffer->getPlaneBitsPerPixel(0), srcBuffer->getImgBitsPerPixel(),
      srcBuffer->getBufSizeInBytes(0));

  for (size_t plane = 0; plane < srcBuffer->getPlaneCount(); plane++) {
    if (format == eImgFmt_YV12) {
      if (markFrame) {
        memset(reinterpret_cast<void*>(srcBuffer->getBufVA(plane)), 0,
               (plane == 0) ? (strideSize.w * strideSize.h)
                            : (strideSize.w * strideSize.h) / 4);
      }
      memcpy(reinterpret_cast<void*>
             (dstBuffer->getBufVA(plane)),
             reinterpret_cast<void*>(srcBuffer->getBufVA(plane)),
             (plane == 0) ? (strideSize.w * strideSize.h)
                          : (strideSize.w * strideSize.h) / 4);
    } else if (format == eImgFmt_YUY2) {
      if (markFrame) {
        memset(reinterpret_cast<void*>(srcBuffer->getBufVA(plane)), 0,
               strideSize.w * strideSize.h * 2);
      }
      memcpy(reinterpret_cast<void*>
             (dstBuffer->getBufVA(plane)),
             reinterpret_cast<void*>(srcBuffer->getBufVA(plane)),
             strideSize.w * strideSize.h * 2);
    } else if (format == eImgFmt_NV21) {
      if (markFrame) {
        memset(reinterpret_cast<void*>(srcBuffer->getBufVA(plane)), 0,
               (plane == 0) ? (strideSize.w * strideSize.h)
                            : (strideSize.w * strideSize.h) / 2);
      }
      memcpy(reinterpret_cast<void*>
             (dstBuffer->getBufVA(plane)),
             reinterpret_cast<void*>(srcBuffer->getBufVA(plane)),
             (plane == 0) ? (strideSize.w * strideSize.h)
                          : (strideSize.w * strideSize.h) / 2);
    } else {
      MY_LOGE("Unsupported format(%d)", format);
    }
  }

  std::lock_guard<std::mutex> lock(mpThread->mFullImgLock);
  mpThread->mFullImgQueue.push(dstBuffer);
  mpThread->mFullImgCond.notify_one();

  return true;
}

bool JpegEncodeThread::encode(const std::shared_ptr<IIBuffer>& srcBuf) {
  if (srcBuf == NULL || mpJpegFp == NULL || mpJpegBuf == NULL) {
    MY_LOGE("NULL value, %p %p %p", srcBuf.get(), mpJpegFp, mpJpegBuf.get());
    return false;
  }

  int64_t t1 = Utils::getTimeInMs();

  MUINT32 jpegSize = 0;
  mcam::IImageBuffer* srcBuffer = srcBuf->getBufPtr();
  if (!srcBuffer) {
    MY_LOGE("srcBuffer get failed!");
    return false;
  }
  // MSize imgSize = srcBuffer->getImgSize();
  MSize encodeSize = mStrideSize;
  MINT32 format = srcBuffer->getImgFormat();

  // test/////////////////
  mpJpegBuf->syncCache(mcam::eCACHECTRL_INVALID);
  srcBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
  if (!mpJpegBuf->lockBuf("FpipeJpgEnc", (mcam::eBUFFER_USAGE_HW_CAMERA_WRITE |
                                          mcam::eBUFFER_USAGE_SW_MASK))) {
    MY_LOGE("jpegBuf operation failed!");
    return false;
  }

  MINT8 iEncTypeCheck = isHwEncodeSupported(srcBuffer->getImgFormat())
                            ? NSCam::NSSImager::JPEGENC_HW_ONLY
                            : NSCam::NSSImager::JPEGENC_SW;

  jpg_encode_params params;
  params.pSrc = srcBuffer;
  params.pDst = mpJpegBuf.get();
  params.transform = 0;
  params.crop = MRect(MPoint(0, 0), srcBuffer->getImgSize());
  params.isSOI = 0;
  params.quality = 50;  // 1~100
  // check
  // params.bsOffset = pEncodeFrame->exif.getHeaderSize();
  params.bsOffset = 0;
  params.codecType = iEncTypeCheck;

  MY_LOGD(
      "+ src: %dx%d, dst: %dx%d, src format: 0x%x, dst format: 0x%x, "
      "crop(%d,%d;%d,%d), bsOffset(%zu)",
      srcBuffer->getImgSize().w, srcBuffer->getImgSize().h,
      mpJpegBuf->getImgSize().w, mpJpegBuf->getImgSize().h,
      srcBuffer->getImgFormat(), mpJpegBuf->getImgFormat(), params.crop.p.x,
      params.crop.p.y, params.crop.s.w, params.crop.s.h, params.bsOffset);

  NSCam::NSSImager::ISImager* pSImager =
      NSCam::NSSImager::ISImager::createInstance(params.pSrc);
  MBOOL ret = MTRUE;

  ret = pSImager->setTargetImgBuffer(params.pDst) &&
        pSImager->setTransform(params.transform) &&
        pSImager->setCropROI(params.crop) &&
        pSImager->setEncodeParam(params.isSOI, params.quality, params.codecType,
                                 false, params.bsOffset) &&
        pSImager->execute();

  pSImager->destroyInstance();
  pSImager = NULL;

  bool success = true;
  success = success &&
            (fwrite(&mImageSize.w, sizeof(mImageSize.w), 1, mpJpegFp) > 0) &&
            (fwrite(&mImageSize.h, sizeof(mImageSize.h), 1, mpJpegFp) > 0);
#if 0
  if (!mCropInfoSet) {
    success = success &&
              (fwrite(&mFinalCrop.w, sizeof(mFinalCrop.w), 1, mpJpegFp) > 0) &&
              (fwrite(&mFinalCrop.h, sizeof(mFinalCrop.h), 1, mpJpegFp) > 0) &&
              (fwrite(&mImageSize.w, sizeof(mImageSize.w), 1, mpJpegFp) > 0) &&
              (fwrite(&mImageSize.h, sizeof(mImageSize.h), 1, mpJpegFp) > 0) &&
              (fwrite(&encodeSize.w, sizeof(encodeSize.w), 1, mpJpegFp) > 0) &&
              (fwrite(&encodeSize.h, sizeof(encodeSize.h), 1, mpJpegFp) > 0);
    mCropInfoSet = true;
  }
#endif
  jpegSize = mpJpegBuf->getBitstreamSize();

  MUINT32 writeSize = mExifSize + jpegSize;
  success = success && (fwrite(&writeSize, sizeof(MUINT32), 1, mpJpegFp) > 0) &&
            (fwrite(mExifBuf, mExifSize, 1, mpJpegFp) > 0) &&
            (fwrite(reinterpret_cast<void*>(mpJpegBuf->getBufVA(0)),
             jpegSize, 1, mpJpegFp) > 0);
  MY_LOGE_IF(!success, "Write file has error !");
  mpJpegBuf->unlockBuf("FpipeJpgEnc");

  mFrameNum++;

  int64_t t2 = Utils::getTimeInMs();
  MY_LOGD("encode done[t %" PRId64 "], jpegSize(%d) imageSize=(%d, %d), "
          "crop=(%.2f, %.2f), encodeSize=(%d, %d) %d "
          "frames written",
          t2 - t1, writeSize, mImageSize.w, mImageSize.h,
          mFinalCrop.w, mFinalCrop.h,
          encodeSize.w, encodeSize.h, mFrameNum);
  return true;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
