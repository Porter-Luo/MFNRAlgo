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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_UTILS_BUFFERPOOL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_UTILS_BUFFERPOOL_H_

#include <memory>
#include <string>
#include <vector>

#include "mtkcam-interfaces/def/ImageFormat.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"

namespace NSCam {
namespace Feature {

/**
 * VideoReprocPipe supports WorkingBufferPool mechanism. It means caller can
 * share the same WorkingBufferPool between multiple VRP instances and to
 * share the working buffers to reduce CPU loading of buffer allocation. It is
 * okay to user VRP without WorkingBufferPool, but the memory foot print and
 * CPU loading of buffer allocation might be local optimized only.
 *
 * WorkingBufferPool is a pool to provide buffer allocation, background buffer
 * allocation possibility, working buffer reuse mechanism.
 * However, the buffers allocated by WorkingBufferPool has no need to be
 * returned to pool, caller can release it by set the std::shared_ptr<T> to
 * NULL. Or caller can return unused buffers back to pool for other
 * applications use.
 *
 * WorkingBufferPool is a base class, here defined 2 derived classes,
 * ImageBufferPool and GenericBufferPool. The first one is designed for
 * Mediatek open interface mcam::IImageBuffer, and the second one is for
 * the general CPU buffer (e.g.: allocated by ::malloc or new). Caller also can
 * customized the working buffer pool but need to implement all pure virtual
 * interfaces declared by WorkingBufferPool, and ImageBufferPool or
 * GenericBufferPool.
 *
 *  @note: This class is thread-safe and reentraint class.
 */

template <typename T>
class WorkingBufferPool {
 public:
  /**
   * Describe the buffer type.
   *  @TYPE_UNDEF: Undefined type, might be wrong configurations or defines.
   *  @TPYE_CPU: Memory buffers which only CPU can access, e.g.: malloc.
   *  @TPYE_IMG: Memory buffers allocated by ION, mcam::IImageBuffer instances.
   */
  enum PoolType {
    TYPE_UNDEF,
    TYPE_CPU,
    TYPE_IMG,
  };

  /**
   * Describe the CPU buffer information.
   *  @bufferSize: Buffer size in bytes.
   */
  struct CpuBufInfo {
    size_t bufferSize = 0;
  };

  /**
   * Describe the mcam::IImageBuffer buffer information.
   *  @format: Mediatek image format.
   *  @width: Image width in pixel.
   *  @height: Image height in pixel.
   *  @planeCount: Image buffer plane count.
   *  @strides: Stride in bytes of the given plane.
   *  @scanlines: Scanlines in line of the given plane.
   *  @bitsPerPixel: Bits per pixel of the given plane.
   *  @bufLockUsage: buffers will be locked in advance if the usage is nonzero.
   */
  struct ImgBufInfo {
    NSCam::EImageFormat format = NSCam::eImgFmt_UNKNOWN;
    MSize size = MSize(0, 0);
    size_t strideAlignInByte = 0;
    size_t strides[MAXPLANECOUNT] = {};
    size_t scanlines[MAXPLANECOUNT] = {};
    size_t bitsPerPixel[MAXPLANECOUNT] = {};
    uint64_t bufLockUsage = 0;
  };

  /**
   * Describe the pool information.
   *  @type: Pool type, CPU or IMG.
   *  @info: Based on type, indicate to different structures.
   *  TYPE_CPU --> `PoolInfo::info.cpu`
   *  TYPE_IMG --> `PoolInfo::info.img`
   */
  struct PoolInfo {
    PoolType type = TYPE_UNDEF;
    union {
      CpuBufInfo cpu;
      ImgBufInfo img;
    } info;
  };

 public:
  /**
   * Allocate N buffers. This method will be blocked until buffer allocation
   * has been finished.
   *  @param count Buffer count to allocate.
   *  @return 0 for succeed, otherwise check ErrorCode.
   */
  virtual int alloc(size_t count);

//   /**
//    * Asynchronized allocate N buffers in background to pool.
//    *  @param count Buffer count to allocate.
//    *  @return 0 for succeed, otherwise check ErrorCode.
//    */
//   virtual int asyncAlloc(size_t count);

//   /**
//    * Asynchronized call to allocation buffers, target count = |count|. And
//    * always reserve available |reservedCount| buffer(s) after caller acquired
//    * buffers from pool.
//    * For example, if caller set reserved buffer count to 1 and
//    * there is a buffer in pool, caller acquired the buffer and pool comes
//    * empty, WorkingBufferPool will automatically allocate 1 buffer in
//    * background to meet statement 'Reserved buffer count = 1'.
//    *  @param count Buffer count to allocate.
//    *  @param reservedCount Also update the reserve buffer count. If the
//    *  available buffer count < reserved buffer count, WorkingBufferPool will
//    *  allocate buffers in background to meet the reserved buffer count.
//    *  @return 0 indicate to succeed, otherwise check the ErrorCode.
//    *  @note If reserved buffer count > 0, this instance would own a thread
//    *  to realize background buffer allocation.
//    */
//   virtual int asyncAlloc(size_t count, size_t reservedCount);

//   /**
//    * Reserved N buffers, this function will return immediately, buffers will
//    * be allocated in background. This method won't clear any buffer in pool,
//    * if the current available buffer count > reserved buffer count, this
//    * method would update reservedBuffercount hint internally.
//    *  @note If reserved buffer count > 0, this instance would own a thread
//    *  to realize background buffer allocation.
//    */
//   virtual size_t reserveBuffer(size_t count) = 0;

//   /**
//    * Clear all availabe buffer (user caller's thread to release buffers).
//    * Buffer count to be released = available - reserved
//    */
//   virtual void clearBuffer() = 0;

//   /**
//    * Reduce memory usage, remove all available and reserved buffers in pool
//    * and set reserved buffer count to 0.
//    */
//   virtual void shrinkToFit() = 0;

//  public:
//   /**
//    * Get the working buffer pool type.
//    */
//   virtual PoolType getPoolType() const = 0;

//   /**
//    * Get the current PoolInfo.
//    */
//   virtual const PoolInfo& getPoolInfo() const = 0;

//   /**
//    * Get the count of the available buffer count.
//    *  @return Buffer count.
//    */
//   virtual size_t getAvailableBufferCount() const = 0;

//   /**
//    * Get reserved buffer count.
//    */
//   virtual size_t getReservedBufferCount() const = 0;

 protected:
  WorkingBufferPool() = default;
  virtual ~WorkingBufferPool();

  virtual std::shared_ptr<T> doAlloc() = 0;

 protected:
  WorkingBufferPool(const WorkingBufferPool&) = delete;
  WorkingBufferPool(WorkingBufferPool&&) = delete;

 protected:
  std::string mClientName;
  std::string mBufName;
  std::vector<std::shared_ptr<T>> mPool;
  std::mutex mLock;
  std::condition_variable mCond;
  size_t mTotalSize = 0;
  int32_t mLogLevel = 0;
};

/**
 * Buffer pool for mcam::IImageBuffer. If the PoolType is TYPE_IMG, the buffer pool
 * instance must inherit this class.
 */
class ImageBufferPool : public WorkingBufferPool<mcam::IImageBuffer> {
 public:
  static std::shared_ptr<ImageBufferPool> create(
      char const* clientName,
      char const* bufName,
      ImgBufInfo imgBufInfo);
  /**
   * Acquire image buffer from pool, if there is no buffer inside, it will
   * wait for |timeoutMs| milliseconds to see if any buffer available, or
   * return nullptr.
   *  @param timeoutMs Wait buffer time out in milliseconds.
   *  @return The image buffer, may have garbage data or null if timed out.
   *  @note This method is implementation dependent. It means different
   *  derived implementations may have different behavior, for example,
   *  derived implementations can allocate buffer immediately if the given
   *  pool is empty and then return it.
   */
  virtual std::shared_ptr<mcam::IImageBuffer> acquireBuffer(
      uint32_t timeoutMs = 1000);

  /**
   * Return buffer to pool, if the buffer info doesn't match the given pool,
   * this method return -E_BAD_ARG.
   *  @param buf Buffer to be returned. Caller has to use move semantic to
   *  move a shared_ptr to this pool. Make sure caller does not own the life
   *  cycle of the given buffer.
   */
  virtual int returnBuffer(std::shared_ptr<mcam::IImageBuffer>&& buf);

 protected:
  std::shared_ptr<mcam::IImageBuffer> doAlloc() override;

 protected:
  /* copy & move semantic were forbidden */
  ImageBufferPool(const ImageBufferPool&) = delete;
  ImageBufferPool(ImageBufferPool&&) = delete;

 public:
  ImageBufferPool() = default;
  ImageBufferPool(char const* clientName,
                  char const* bufName,
                  ImgBufInfo imgBufInfo);
  virtual ~ImageBufferPool();

 protected:
  ImgBufInfo mImgBufInfo;
};

/**
 * Buffer pool for generic usage (CPU). If the PoolType is TYPE_CPU, the buffer
 * instance must inherit this class.
 */
template <typename T>
class GenericBufferPool : public WorkingBufferPool<T> {
 public:
  struct Buffer {
    std::shared_ptr<uint8_t> data;
    size_t size = 0;
  };

 public:
  /**
   * Acquire generic buffer from pool, if there is no buffer inside, it will
   * wait for |timeoutMs| milliseconds to see if any buffer available, or
   * return nullptr.
   *  @param timeoutMs Wait buffer time out in milliseconds.
   *  @return The generic buffer, may have garbage data or null if timed out.
   *  @note This method is implementation dependent. It means different
   *  derived implementations may have different behavior, for example,
   *  derived implementations can allocate buffer immediately if the given
   *  pool is empty and then return it.
   */
  virtual Buffer acquireBuffer(uint32_t timeoutMs = 3000) = 0;

  /**
   * Before C++17, the std::shared_ptr<> must be created with a deletor for
   * array. For example:
   *
   *   auto b = std::shared_ptr<Byte>(new Byte[2048],
   *     std::default_delete<Byte[]>);
   *
   * or memory leakage might be happened.
   */
  virtual int returnBuffer(Buffer&& buf) = 0;

  /**
   * Check the given buffer |buf| is valid for this pool or not.
   *  @param buf The given buffer.
   *  @return True for valid, false for invalid.
   */
  virtual bool isValidBuffer(const Buffer& buf) = 0;

 protected:
  GenericBufferPool() = default;
  virtual ~GenericBufferPool() = default;

 protected:  // move and copy semantic were removed.
  GenericBufferPool(const GenericBufferPool&) = delete;
  GenericBufferPool(GenericBufferPool&&) = delete;
};

};  // namespace Feature
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_UTILS_BUFFERPOOL_H_
