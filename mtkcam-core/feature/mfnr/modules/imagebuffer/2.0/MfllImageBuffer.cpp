/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2016. All rights reserved.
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
#define LOG_TAG "MfllCore/ImageBuffer"

#include <modules/imagebuffer/2.0/MfllImageBuffer.h>

// MFNR
#include <mtkcam-core/feature/mfnr/MfllLog.h>

// MTKCAM
#include <mtkcam-interfaces/def/ImageFormat.h>
#include <mtkcam-interfaces/def/UITypes.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/std/Format.h>

// C
#include <stdio.h>  // FILE

// STL
#include <functional>  // std::function
#include <memory>
#include <vector>  // std::vector

#define BUFFER_USAGE                                                       \
  mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN | \
      mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE

#define ALIGN(w, a) (((w + (a - 1)) / a) * a)

// using namespace NSCam;
using mcam::IImageBufferAllocator;
using NSCam::MSize;

// using namespace NSCam::Utils::Format;
using NSCam::Utils::Format::queryPlaneBitsPerPixel;
using NSCam::Utils::Format::queryPlaneCount;
using NSCam::Utils::Format::queryPlaneHeightInPixels;
using NSCam::Utils::Format::queryPlaneWidthInPixels;

using mcam::IImageBuffer;

namespace mfll {
// ----------------------------------------------------------------------------
// interfaces of IMfllImageBuffer
// ----------------------------------------------------------------------------
std::shared_ptr<IMfllImageBuffer> IMfllImageBuffer::createInstance(
    const char* bufferName /* = "" */,
    const IMfllImageBuffer_Flag_t& flag /* = Flag_Undefined */) {
  return std::make_shared<MfllImageBuffer>(bufferName, flag);
}

// ----------------------------------------------------------------------------
// class MfllImageBuffer
// ----------------------------------------------------------------------------
MfllImageBuffer::MfllImageBuffer(
    const char* bufferName /* = "" */,
    IMfllImageBuffer_Flag_t f /* = Flag_Undefined */
) {
  m_imgBuffer = NULL;
  m_imgChunk = NULL;
  m_spEventDispatcher = NULL;
  m_width = 0;
  m_height = 0;
  m_alignedWidth = 2;
  m_alignedHeight = 2;
  m_bufferSize = 0;
  m_bHasOwnership = true;
  m_bufferName = (bufferName == nullptr ? "" : bufferName);
  m_handleByQueue = false;
  m_flag = f;
  m_format = ImageFormat_Size;
  m_colorSpace = mcam::Dataspace::UNKNOWN;
  m_pCore = NULL;
  m_imgOwnFromOther = NULL;

  mfllLogD4("MFLL buff create buf %s : %p", m_bufferName.c_str(), this);
}

MfllImageBuffer::~MfllImageBuffer(void) {
  releaseBuffer();

  mfllLogD4("MFLL buff destroy buf %s : %p", m_bufferName.c_str(), this);
}

// ----------------------------------------------------------------------------
// Memory Usage
// ----------------------------------------------------------------------------
class MfllImageBufferUsage {
 public:
  MfllImageBufferUsage() : mInnerUsage(0), mOuterUsage(0) {}
  ~MfllImageBufferUsage() {}

 public:
  size_t getInnerUsageRelax() {
    // load relaxed
    return mInnerUsage.load(std::memory_order_relaxed);
  }

  size_t getOuterUsageRelax() {
    // load relaxed
    return mOuterUsage.load(std::memory_order_relaxed);
  }

  size_t getInnerUsage() {
    // load
    std::atomic_thread_fence(std::memory_order_acquire);
    std::lock_guard<std::mutex> __l(mInnerUsageLock);
    return mInnerUsage.load(std::memory_order_relaxed);
  }

  size_t getOuterUsage() {
    // load
    std::atomic_thread_fence(std::memory_order_acquire);
    std::lock_guard<std::mutex> __l(mOuterUsageLock);
    return mOuterUsage.load(std::memory_order_relaxed);
  }

  void incInnerUsage(size_t num) {
    // load
    size_t sum = 0;
    std::atomic_thread_fence(std::memory_order_acquire);
    std::lock_guard<std::mutex> __l(mInnerUsageLock);
    sum = mInnerUsage.load(std::memory_order_relaxed);
    sum += num;
    // store
    std::atomic_thread_fence(std::memory_order_release);
    mInnerUsage.store(sum, std::memory_order_relaxed);
  }

  void incOuterUsage(size_t num) {
    // load
    size_t sum = 0;
    std::atomic_thread_fence(std::memory_order_acquire);
    std::lock_guard<std::mutex> __l(mOuterUsageLock);
    sum = mOuterUsage.load(std::memory_order_relaxed);
    sum += num;
    // store
    std::atomic_thread_fence(std::memory_order_release);
    mOuterUsage.store(sum, std::memory_order_relaxed);
  }

  void decInnerUsage(size_t num) {
    // load
    size_t sum = 0;
    std::atomic_thread_fence(std::memory_order_acquire);
    std::lock_guard<std::mutex> __l(mInnerUsageLock);
    sum = mInnerUsage.load(std::memory_order_relaxed);
    sum -= num;
    // store
    std::atomic_thread_fence(std::memory_order_release);
    mInnerUsage.store(sum, std::memory_order_relaxed);
  }

  void decOuterUsage(size_t num) {
    // load
    size_t sum = 0;
    std::atomic_thread_fence(std::memory_order_acquire);
    std::lock_guard<std::mutex> __l(mOuterUsageLock);
    sum = mOuterUsage.load(std::memory_order_relaxed);
    sum -= num;
    // store
    std::atomic_thread_fence(std::memory_order_release);
    mOuterUsage.store(sum, std::memory_order_relaxed);
  }

  void dumpUsageLog(const char* name, size_t size) {
    mfllLogD("MIB usage: inner %zu, outer %zu. updated by %s(%zu)",
             getInnerUsage(), getOuterUsage(),
             (name != nullptr) ? name : "noname", size);
  }

 private:
  std::atomic<size_t> mInnerUsage;
  std::atomic<size_t> mOuterUsage;
  std::mutex mInnerUsageLock;
  std::mutex mOuterUsageLock;
};
static MfllImageBufferUsage gMfllImageBufferUsage;

size_t MfllImageBuffer::getTotalUsage(const IMfllImageBuffer_Unit_t unit) {
  return getInnerUsage(unit) + getOuterUsage(unit);
}

size_t MfllImageBuffer::getInnerUsage(const IMfllImageBuffer_Unit_t unit) {
  size_t div = static_cast<size_t>(unit);
  size_t total = gMfllImageBufferUsage.getInnerUsageRelax();

  return (div) ? total / div : total;
}

size_t MfllImageBuffer::getOuterUsage(const IMfllImageBuffer_Unit_t unit) {
  size_t div = static_cast<size_t>(unit);
  size_t total = gMfllImageBufferUsage.getOuterUsageRelax();

  return (div) ? total / div : total;
}

// ----------------------------------------------------------------------------
// helpers
// ----------------------------------------------------------------------------

static bool is_yuv422(ImageFormat f) {
  return (f == ImageFormat_Yuy2) || (f == ImageFormat_Yv16) ||
         (f == ImageFormat_I422);
}

enum MfllErr MfllImageBuffer::setResolution(unsigned int w, unsigned int h) {
  enum MfllErr err = MfllErr_Ok;
  m_width = w;
  m_height = h;
lbExit:
  return err;
}

enum MfllErr MfllImageBuffer::setAligned(unsigned int aligned_w,
                                         unsigned int aligned_h) {
  enum MfllErr err = MfllErr_Ok;
  m_alignedWidth = aligned_w;
  m_alignedHeight = aligned_h;
lbExit:
  return err;
}

enum MfllErr MfllImageBuffer::setImageFormat(enum ImageFormat f) {
  enum MfllErr err = MfllErr_Ok;

  std::unique_lock<decltype(m_mutex)> _l(m_mutex);  // lock as writing

  /* If not created by MfllImageBuffer, we cannot convert image format */
  if (m_bHasOwnership == false) {
    err = MfllErr_NotSupported;
    goto lbExit;
  }

  if (m_imgBuffer) {
    mfllLogW("%s: cannot set image format due to inited", __FUNCTION__);
    err = MfllErr_NotSupported;
    goto lbExit;
  }

  m_format = f;

lbExit:
  return err;
}

enum MfllErr MfllImageBuffer::setImageColorSpace(int32_t s) {
  enum MfllErr err = MfllErr_Ok;

  std::unique_lock<decltype(m_mutex)> _l(m_mutex);  // lock as writing

  /* If not created by MfllImageBuffer, we cannot change color space */
  if (m_bHasOwnership == false) {
    err = MfllErr_NotSupported;
    goto lbExit;
  }

  if (m_imgBuffer) {
    mfllLogW("%s: cannot set color space due to inited", __FUNCTION__);
    err = MfllErr_NotSupported;
    goto lbExit;
  }

  m_colorSpace = s;

lbExit:
  return err;
}

enum MfllErr MfllImageBuffer::getResolution(unsigned int& w, unsigned int& h) {
  std::shared_lock<decltype(m_mutex)> _l(m_mutex);  // lock as reading
  w = m_width;
  h = m_height;
  return MfllErr_Ok;
}

unsigned int MfllImageBuffer::getAlignedWidth(void) const {
  return ALIGN(m_width, m_alignedWidth);
}

unsigned int MfllImageBuffer::getAlignedHeight(void) const {
  return ALIGN(m_height, m_alignedHeight);
}

enum MfllErr MfllImageBuffer::getAligned(unsigned int& w, unsigned int& h) {
  std::shared_lock<decltype(m_mutex)> _l(m_mutex);  // lock as reading
  w = m_alignedWidth;
  h = m_alignedHeight;
  return MfllErr_Ok;
}

enum ImageFormat MfllImageBuffer::getImageFormat(void) {
  std::shared_lock<decltype(m_mutex)> _l(m_mutex);  // lock as reading
  return m_format;
}

enum MfllErr MfllImageBuffer::initBuffer(void) {
  enum MfllErr err = MfllErr_Ok;
  mfllFunctionIn();
  mfllTraceCall();

  std::unique_lock<decltype(m_mutex)> _l(m_mutex);  // lock as writing

  if (m_imgBuffer) {
    err = MfllErr_Shooted;
    goto lbExit;
  }

  mfllLogD4("MFLL buff init buf %s : %p", m_bufferName.c_str(), this);

  {
    /* create buffer */
    unsigned int imageSize = 0;
    err = createContinuousImageBuffer(m_format, imageSize);
    if (err == MfllErr_Ok) {
      m_bufferSize = imageSize;
      gMfllImageBufferUsage.incInnerUsage(m_bufferSize);
      if (MFLL_UNLIKELY(mfllLogCond(4)))
        gMfllImageBufferUsage.dumpUsageLog("created_by_inner", m_bufferSize);
    }
  }

lbExit:
  if (err != MfllErr_Ok) {
    if (err == MfllErr_Shooted) {
      mfllLogW("%s: Image buffer has been inited", __FUNCTION__);
      err = MfllErr_Ok;  // set MfllErr_Ok.
    } else {
      mfllLogE("%s: create buffer failed with code %d", __FUNCTION__,
               static_cast<int>(err));
    }
  }

  mfllFunctionOut();
  return err;
}

bool MfllImageBuffer::isInited(void) {
  std::shared_lock<decltype(m_mutex)> _l(m_mutex);  // lock as reading
  return m_imgBuffer ? true : false;
}

enum MfllErr MfllImageBuffer::convertImageFormat(const enum ImageFormat& f) {
  return MfllErr_NotSupported;
}

enum MfllErr MfllImageBuffer::setImageBuffer(void* lpBuffer) {
  enum MfllErr err = MfllErr_Ok;
  mcam::IImageBuffer* pBuffer = NULL;

  if (__builtin_expect(lpBuffer == nullptr, false)) {
    mfllLogE("%s: NULL argument", __FUNCTION__);
    return MfllErr_BadArgument;
  }

  std::shared_lock<decltype(m_mutex)> _l(m_mutex);  // lock as reading

  if (m_imgBuffer) {
    err = MfllErr_Shooted;
    goto lbExit;
  }

  mfllLogD4("MFLL buff assign buf %s : %p", m_bufferName.c_str(), this);

  pBuffer = reinterpret_cast<mcam::IImageBuffer*>(lpBuffer);

  m_bHasOwnership = false;  // Don't have ownership
  m_imgOwnFromOther = pBuffer;
  m_imgBuffer = pBuffer;
  m_width = pBuffer->getImgSize().w;
  m_height = pBuffer->getImgSize().h;
  m_alignedWidth = 1;
  m_alignedHeight = 1;

  /* get image buffer size */
  m_bufferSize = 0;
  for (MUINT32 i = 0; i < pBuffer->getPlaneCount(); i++)
    m_bufferSize += pBuffer->getBufSizeInBytes(i);
#define __DONT_CARE__ true
  m_format = mapImageFormat(pBuffer->getImgFormat(), __DONT_CARE__);
#undef __DONT_CARE__

  if (err == MfllErr_Ok) {
    gMfllImageBufferUsage.incOuterUsage(m_bufferSize);
    if (MFLL_UNLIKELY(mfllLogCond(4)))
      gMfllImageBufferUsage.dumpUsageLog("created_by_outer", m_bufferSize);
  }

lbExit:

  if (err != MfllErr_Ok) {
    if (err == MfllErr_Shooted) {
      mfllLogW("%s: Image buffer has been inited", __FUNCTION__);
      err = MfllErr_Ok;  // set MfllErr_Ok.
    } else {
      mfllLogE("%s: create buffer failed with code %d", __FUNCTION__,
               static_cast<int>(err));
    }
  }

  return MfllErr_Ok;
}

void* MfllImageBuffer::getVa(void) {
  void* va = NULL;

  std::shared_lock<decltype(m_mutex)> _l(m_mutex);  // lock as reading

  if (m_imgBuffer) {
    va =
        reinterpret_cast<void*>(static_cast<int64_t>(m_imgBuffer->getBufVA(0)));
  }
  return va;
}

size_t MfllImageBuffer::getRealBufferSize(void) {
  size_t r = 0;

  std::shared_lock<decltype(m_mutex)> _l(m_mutex);  // lock as reading

  if (m_imgBuffer)
    r = m_bufferSize;

  return r;
}

size_t MfllImageBuffer::getBufStridesInBytes(size_t index) {
  std::shared_lock<decltype(m_mutex)> _l(m_mutex);  // lock as reading
  if (MFLL_LIKELY(m_imgBuffer != nullptr)) {
    return m_imgBuffer->getBufStridesInBytes(index);
  }
  return 0;
}

void* MfllImageBuffer::getImageBuffer(void) {
  mcam::IImageBuffer* addr = NULL;
  std::shared_lock<decltype(m_mutex)> _l(m_mutex);  // lock as reading

  if (m_imgBuffer)
    addr = m_imgBuffer;

  return reinterpret_cast<void*>(addr);
}

enum MfllErr MfllImageBuffer::releaseBuffer(void) {
  enum MfllErr err = MfllErr_Ok;

  mfllFunctionIn();
  mfllTraceCall();

  mfllLogD4("MFLL buff release buf %s : %p", m_bufferName.c_str(), this);

  std::unique_lock<decltype(m_mutex)> _l(m_mutex);  // lock as writing

  releaseBufferNoLock();

lbExit:
  if (err == MfllErr_NullPointer) {
    mfllLogW("%s: m_imgBuffer is already NULL", __FUNCTION__);
    err = MfllErr_Ok;  // set back ok!
  }

  mfllFunctionOut();
  return MfllErr_Ok;
}

enum MfllErr MfllImageBuffer::syncCache(mcam::CacheCtrl ctrl) {
  std::unique_lock<decltype(m_mutex)> _l(m_mutex);  // lock as writing
  if (MFLL_LIKELY(m_imgBuffer != nullptr)) {
    m_imgBuffer->syncCache(ctrl);
    return MfllErr_Ok;
  }
  return MfllErr_NullPointer;
}

void MfllImageBuffer::operator=(const MfllImageBuffer& in) {
  m_width = in.m_width;
  m_height = in.m_height;
  m_alignedWidth = in.m_alignedWidth;
  m_alignedHeight = in.m_alignedHeight;
  m_bufferSize = in.m_bufferSize;
  m_format = in.m_format;
  m_spEventDispatcher = in.m_spEventDispatcher;
  m_pCore = in.m_pCore;
  m_imgBuffer = in.m_imgBuffer;
  m_imgChunk = in.m_imgChunk;
  m_imgOwnFromOther = in.m_imgOwnFromOther;
  m_bHasOwnership = in.m_bHasOwnership;
  m_bufferName = in.m_bufferName;
  m_handleByQueue = in.m_handleByQueue;
  m_flag = in.m_flag;
}

enum MfllErr MfllImageBuffer::registerEventDispatcher(
    const std::shared_ptr<IMfllEvents>& e) {
  std::unique_lock<decltype(m_mutex)> _l(m_mutex);  // lock as writing
  m_spEventDispatcher = e;
  return MfllErr_Ok;
}

enum MfllErr MfllImageBuffer::saveFile(const char* name, bool commonDump) {
  enum MfllErr err = MfllErr_Ok;
  FILE* fp = NULL;
  size_t fileSize = 0;
  size_t resultSize = 0;

  mfllFunctionIn();
  mfllTraceCall();

  std::unique_lock<decltype(m_mutex)> _l(m_mutex);  // lock as writing

  if (m_imgBuffer == NULL) {
    err = MfllErr_NullPointer;
    goto lbExit;
  }

  /* check has ownwership or not */
  if (m_bHasOwnership && !commonDump) {
    /* check file */
    fp = fopen(name, "wb");
    if (fp == NULL) {
      err = MfllErr_BadArgument;
      goto lbExit;
    }

    /* if has ownership, we always allocate our buffer by blob (one plane),
     * hence we have to write data manually */
    for (size_t i = 0; i < m_imgBuffer->getPlaneCount(); i++) {
      char* addr = reinterpret_cast<char*>(
          static_cast<int64_t>(m_imgBuffer->getBufVA(i)));
      /* query plane width, height, bbp (note: plane width doesn't equal to
       * image width) */
      size_t planeWidth = queryPlaneWidthInPixels(
          m_imgBuffer->getImgFormat(), i, m_imgBuffer->getImgSize().w);
      size_t planeHeight = queryPlaneHeightInPixels(
          m_imgBuffer->getImgFormat(), i, m_imgBuffer->getImgSize().h);
      size_t planeBPP = queryPlaneBitsPerPixel(m_imgBuffer->getImgFormat(), i);

      /* calculate line data size */
      size_t lineSize = (planeWidth * planeBPP) >> 3;

      mfllLogD("imgfmt=%d,WxH=%dx%d,plane(WxH)=%zux%zu,lineSize=%zu",
               m_imgBuffer->getImgFormat(), m_imgBuffer->getImgSize().w,
               m_imgBuffer->getImgSize().h, planeWidth, planeHeight, lineSize);

      /* write out all lines */
      for (size_t h = 0; h < planeHeight; h++) {
        /* write line data only (excluding padding) */
        if (lineSize !=
            fwrite(reinterpret_cast<void*>(addr), 1L, lineSize, fp)) {
          err = MfllErr_UnexpectedError;
          mfllLogE("%s: write line data failed", __FUNCTION__);
          goto lbExit;
        }
        /* move address, move by stride in bytes */
        addr += m_imgBuffer->getBufStridesInBytes(i);
      }
      mfllLogD("%s: write plane(%zu) with size %zu to %s", __FUNCTION__, i,
               lineSize, name);
    }
  } else {
    mfllLogD(
        "%s: write file using mcam::IImageBuffer::saveToFile due to no "
        "ownership",
        __FUNCTION__);
    mfllLogD("%s: save file to %s", __FUNCTION__, name);
    /* w/o ownership, using mcam::IImageBuffer::saveToFile instead */
    m_imgBuffer->saveToFile(name);
  }

lbExit:
  if (fp) {
    if (fclose(fp)) {
      mfllLogE("%s: fclose error", __FUNCTION__);
    }
  }

  if (err == MfllErr_NullPointer) {
    mfllLogE("%s: can't save file with NULL pointer", __FUNCTION__);
  } else if (err == MfllErr_UnexpectedError) {
    mfllLogE("%s: save file failed with unexpected fail", __FUNCTION__);
  }

  mfllFunctionOut();

  return err;
}

enum MfllErr MfllImageBuffer::loadFile(const char* name) {
  enum MfllErr err = MfllErr_Ok;
  MBOOL bRet = MTRUE;
  FILE* fp = NULL;
  size_t fileSize = 0;
  size_t resultSize = 0;
  size_t bufferSize = 0;

  std::unique_lock<decltype(m_mutex)> _l(m_mutex);  // lock as writing

  /* check imgBuf */
  if (m_imgBuffer == NULL) {
    err = MfllErr_NullPointer;
    goto lbExit;
  }

  /* check file */
  fp = fopen(name, "rb");
  if (fp == NULL) {
    err = MfllErr_BadArgument;
    goto lbExit;
  }

  /* tell file size */
  if (fseek(fp, 0L, SEEK_END)) {
    err = MfllErr_UnexpectedError;
    goto lbExit;
  }
  fileSize = ftell(fp);
  if (fseek(fp, 0L, SEEK_SET)) {
    err = MfllErr_UnexpectedError;
    goto lbExit;
  }
  bufferSize = getRealBufferSize();

  /* check file size with aligned */
  if (bufferSize != fileSize) {
    err = MfllErr_BadArgument;
    goto lbExit;
  }
  {
    void* addr =
        reinterpret_cast<void*>(static_cast<int64_t>(m_imgBuffer->getBufVA(0)));

    int num = 0;  // number of characters read
    num = fread(addr, 1L, bufferSize, fp);
    if (num) {  // fread success
      mfllLogE("%s: number of characters has been read = %d", __FUNCTION__,
               num);
    } else {  // fread failed
      err = MfllErr_UnexpectedError;
      mfllLogE("%s: number of items from fread != bufferSize", __FUNCTION__);
      goto lbExit;
    }
  }

lbExit:
  if (fp) {
    if (fclose(fp)) {
      mfllLogE("%s: fclose error", __FUNCTION__);
    }
  }

  if (err == MfllErr_NullPointer) {
    mfllLogE("%s: load file failed with NULL image buffer", __FUNCTION__);
  } else if (err == MfllErr_BadArgument) {
    if (bufferSize != fileSize)
      mfllLogE("%s: file size doesn't match, bufferSize = %zu, fileSize = %zu",
               __FUNCTION__, bufferSize, fileSize);
    else
      mfllLogE("%s: file %s cannot be opened", __FUNCTION__, name);
  }

  return err;
}

static void calculate_stride_offset_size(
    unsigned int width,
    unsigned int height,
    unsigned int alignedw,
    unsigned int alignedh,
    ImageFormat f,
    MUINT32 strideInBytes[],  // size should be 3
    MUINT32 addrOffset[],     // size should be 3
    MUINT32 bufSizeInByte[],  // size should be 3
    MUINT32& imageSize) {
  /* calculate total size, stride, and address of each planes */
  MUINT32 imgFmt = MfllImageBuffer::mapImageFormat(f);
  MUINT32 planeCount = queryPlaneCount(imgFmt);
  imageSize = 0;  // in bytes
  for (MUINT32 i = 0; i < planeCount; i++) {
    unsigned int w = queryPlaneWidthInPixels(imgFmt, i, alignedw);
    unsigned int h = queryPlaneHeightInPixels(imgFmt, i, alignedh);
    unsigned int bitsPerPixel = queryPlaneBitsPerPixel(imgFmt, i);

    strideInBytes[i] = (w * bitsPerPixel) / 8;
    addrOffset[i] = imageSize;
    bufSizeInByte[i] = (w * h * bitsPerPixel) / 8;  // calcuate in bytes
    imageSize += bufSizeInByte[i];                  // calcuate in bytes

    mfllLogD3("%s: plane %d, stride = %d, addr_offset = %d, bufSizeInByte = %d",
              __FUNCTION__, i, strideInBytes[i], addrOffset[i],
              bufSizeInByte[i]);
  }

  mfllLogD3(
      "%s: create buffer with (w,h,alignedw,alignedh,fmt)=(%d,%d,%d,%d,%d)",
      __FUNCTION__, width, height, alignedw, alignedh,
      static_cast<int>(imgFmt));
  mfllLogD3("%s: buffer size = %d", __FUNCTION__, imageSize);
}

/**
 *  The idea to create a continuous image bufer is:
 */
enum MfllErr MfllImageBuffer::createContinuousImageBuffer(
    const enum ImageFormat& f,
    unsigned int& imageSize) {
  enum MfllErr err = MfllErr_Ok;
  MUINT32 imgFmt = mapImageFormat(f);
  MUINT32 planeCount = queryPlaneCount(imgFmt);
  MINT32 bufBoundaryInBytes[3] = {0};  // always be zero
  MUINT32 strideInBytes[3] = {0};
  MUINT32 addrOffset[3] = {0};
  MUINT32 bufSizeInByte[3] = {0};
  MUINT32 width, height, alignedw, alignedh;
  MBOOL bLockBuf = MFALSE;
  imageSize = 0;

  mfllFunctionIn();
  mfllTraceCall();

  /* check image format if valid*/
  if (imgFmt == 0) {
    mfllLogE("%s: Invalid input image format=%d", __FUNCTION__,
             static_cast<int>(f));
    return MfllErr_BadArgument;
  }

  width = m_width;
  height = m_height;
  alignedw = m_alignedWidth;
  alignedh = m_alignedHeight;

  /* algin width and height */
  alignedw = ALIGN(width, alignedw);
  alignedh = ALIGN(height, alignedh);

  /* calculate total size, stride, and address of each planes */
  calculate_stride_offset_size(width, height, alignedw, alignedh, f,
                               strideInBytes, addrOffset, bufSizeInByte,
                               imageSize);

  /* create continuous blob heap and get virtual address */
  {
    std::shared_ptr<mcam::IImageBuffer> spTemp = NULL;
    mcam::IImageBufferAllocator::ImgParam imgParam(imgFmt, MSize(width, height),
                                                   0);  // blob buffer.
    imgParam.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;
    if (m_colorSpace != mcam::Dataspace::UNKNOWN) {
      imgParam.colorspace = m_colorSpace;
      mfllLogD("%s: set color space to %s", __FUNCTION__,
        mcam::queryDataspaceName(m_colorSpace).c_str());
    }
    //
    for (size_t i = 0; i < 3; i++) {
      imgParam.strideInByte[i] = strideInBytes[i];
      imgParam.bufSizeInByte[i] = bufSizeInByte[i];
    }

    mfllTraceBegin("ion_alloc");
    spTemp = mcam::IImageBufferAllocator::alloc(MFLL_LOG_KEYWORD, "mfllcore",
                                                imgParam);
    mfllTraceEnd();  // ion_alloc

    //
    m_imgChunk = spTemp;
    m_imgBuffer = m_imgChunk.get();
  }

  mfllTraceBegin("ion_lockbuf");
  bLockBuf = m_imgBuffer->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
  mfllTraceEnd();  // ion_lockbuf

  if (!bLockBuf) {
    mfllLogE("%s: lock buffer fail", __FUNCTION__);
    goto lbExit;
  }

  mfllLogD3("%s: allocated buffer %s %p with size %d", __FUNCTION__,
        m_bufferName.c_str(), reinterpret_cast<void*>(m_imgBuffer), imageSize);

  if (MFLL_UNLIKELY(mfllLogCond(4)))
    dumpDebugLog("MFLL-Create-Buffer");

lbExit:

  return err;
}

enum MfllErr MfllImageBuffer::releaseBufferNoLock(void) {
  /* If MfllImageBuffer has ownwership, release IImageBuffer.here */
  if (m_bHasOwnership) {
    if (m_imgBuffer) {
      m_imgBuffer->unlockBuf(MFLL_LOG_KEYWORD);
      gMfllImageBufferUsage.decInnerUsage(m_bufferSize);
      if (MFLL_UNLIKELY(mfllLogCond(4)))
        gMfllImageBufferUsage.dumpUsageLog("release_inner", m_bufferSize);
    }
  } else {
    if (m_imgBuffer && m_imgOwnFromOther != m_imgBuffer) {
      // restore lockBuf status if imgBuffer has been modified
      m_imgBuffer->unlockBuf(MFLL_LOG_KEYWORD);
      if (m_imgOwnFromOther &&
          !m_imgOwnFromOther->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE)) {
        mfllLogE("%s: lock buffer fail", __FUNCTION__);
      }
    }
    gMfllImageBufferUsage.decOuterUsage(m_bufferSize);
    if (MFLL_UNLIKELY(mfllLogCond(4)))
      gMfllImageBufferUsage.dumpUsageLog("release_outer", m_bufferSize);
  }

  m_bufferSize = 0;
  m_imgOwnFromOther = NULL;
  m_imgBuffer = NULL;
  m_imgChunk = NULL;
  m_bHasOwnership = true;

  return MfllErr_Ok;
}

MUINT32 MfllImageBuffer::mapImageFormat(const enum ImageFormat& fmt,
                                        bool dontCare /* = false */) {
  MUINT32 f = 0;
  switch (fmt) {
    case ImageFormat_Yuy2:
      f = NSCam::eImgFmt_YUY2;
      break;
    case ImageFormat_Yv16:
      f = NSCam::eImgFmt_YV16;
      break;
    case ImageFormat_I422:
      f = NSCam::eImgFmt_I422;
      break;
    case ImageFormat_Raw12:
      f = NSCam::eImgFmt_BAYER12;
      break;
    case ImageFormat_Raw10:
      f = NSCam::eImgFmt_BAYER10;
      break;
    case ImageFormat_Raw8:
      f = NSCam::eImgFmt_BAYER8;
      break;
    case ImageFormat_Y8:
      f = NSCam::eImgFmt_Y8; /* using bayer8 instead */
      break;
    case ImageFormat_Nv21:
      f = NSCam::eImgFmt_NV21;
      break;
    case ImageFormat_Nv12:
      f = NSCam::eImgFmt_NV12;
      break;
    case ImageFormat_YUV_P010:
      f = NSCam::eImgFmt_MTK_YUV_P010;
      break;
    case ImageFormat_YUV_P012:
      f = NSCam::eImgFmt_MTK_YUV_P012;
      break;
    case ImageFormat_YUV_P012_UP:
      f = NSCam::eImgFmt_YUV_P012;
      break;
    case ImageFormat_Nv16:
      f = NSCam::eImgFmt_NV16;
      break;
    case ImageFormat_I420:
      f = NSCam::eImgFmt_I420;
      break;
    case ImageFormat_Sta8:
      f = NSCam::eImgFmt_STA_BYTE;
      break;
    case ImageFormat_Sta32:
      f = NSCam::eImgFmt_STA_4BYTE;
      break;
    case ImageFormat_Warp_2Plane:
      f = NSCam::eImgFmt_WARP_2PLANE;
      break;
    default:
      f = 0xFFFFFFFF;
      if (!dontCare)
        mfllLogE("%s: Unsupport format 0x%x", __FUNCTION__, fmt);
      break;
  }
  return f;
}

enum ImageFormat MfllImageBuffer::mapImageFormat(const MUINT32& fmt,
                                                 bool dontCare /* = false */) {
  enum ImageFormat f;
  switch (fmt) {
    case NSCam::eImgFmt_YUY2:
      f = ImageFormat_Yuy2;
      break;
    case NSCam::eImgFmt_YV16:
      f = ImageFormat_Yv16;
      break;
    case NSCam::eImgFmt_I422:
      f = ImageFormat_I422;
      break;
    case NSCam::eImgFmt_BAYER12:
      f = ImageFormat_Raw12;
      break;
    case NSCam::eImgFmt_BAYER10:
      f = ImageFormat_Raw10;
      break;
    case NSCam::eImgFmt_BAYER8:
      f = ImageFormat_Raw8;
      break;
    case NSCam::eImgFmt_Y8:
      f = ImageFormat_Y8;
      break;
    case NSCam::eImgFmt_NV21:
      f = ImageFormat_Nv21;
      break;
    case NSCam::eImgFmt_NV12:
      f = ImageFormat_Nv12;
      break;
    case NSCam::eImgFmt_MTK_YUV_P010:
      f = ImageFormat_YUV_P010;
      break;
    case NSCam::eImgFmt_MTK_YUV_P012:
      f = ImageFormat_YUV_P012;
      break;
    case NSCam::eImgFmt_YUV_P012:
      f = ImageFormat_YUV_P012_UP;
      break;
    case NSCam::eImgFmt_NV16:
      f = ImageFormat_Nv16;
      break;
    case NSCam::eImgFmt_I420:
      f = ImageFormat_I420;
      break;
    case NSCam::eImgFmt_STA_BYTE:
      f = ImageFormat_Sta8;
      break;
    case NSCam::eImgFmt_STA_4BYTE:
      f = ImageFormat_Sta32;
      break;
    case NSCam::eImgFmt_WARP_2PLANE:
      f = ImageFormat_Warp_2Plane;
      break;
    default:
      f = ImageFormat_Size;
      if (!dontCare)
        mfllLogE("%s: Unsupport format 0x%x", __FUNCTION__, fmt);
      break;
  }
  return f;
}

unsigned int MfllImageBuffer::tranImageFormat(const enum ImageFormat& fmt) {
  return mapImageFormat(fmt);
}

enum ImageFormat MfllImageBuffer::tranImageFormat(const unsigned int& fmt) {
  return mapImageFormat(fmt);
}

void MfllImageBuffer::dumpDebugLog(const char* name) {
  if (m_imgBuffer == nullptr)
    return;

  mfllLogD(
      "%s: getImgFormat() = %x, getImgSize().w = %d, getImgSize().h = %d, "
      "getPlaneCount() = %zu",
      (name != nullptr) ? name : "noname", m_imgBuffer->getImgFormat(),
      m_imgBuffer->getImgSize().w, m_imgBuffer->getImgSize().h,
      m_imgBuffer->getPlaneCount());

  for (int i = 0; i < m_imgBuffer->getPlaneCount(); i++) {
    mfllLogD(
        "%s: getBufStridesInBytes(%d) = %zu, getBufSizeInBytes(%d) = %zu, "
        "getBufVA(%d) = 0x%p",
        (name != nullptr) ? name : "noname", i,
        m_imgBuffer->getBufStridesInBytes(i), i,
        m_imgBuffer->getBufSizeInBytes(i), i,
        reinterpret_cast<void*>(m_imgBuffer->getBufVA(i)));
  }
}
}  // namespace mfll
