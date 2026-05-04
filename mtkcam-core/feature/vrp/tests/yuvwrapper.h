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
#ifndef FEATURE_VRP_TESTS_YUVWRAPPER_H_
#define FEATURE_VRP_TESTS_YUVWRAPPER_H_

#include <utility>

// wrapper for 8 bits YUV
class YuvWrapper {
 public:  // types
  struct BufferInfo {
    uint32_t planeCount;         // plane count
    uint32_t width;              // image width in pixel
    uint32_t height;             // image height in pixel
    uint32_t stridesInBytes[3];  // stride in bytes of the given plane
    uint32_t scanlines[3];       // scanlines in lines of the given plane
    const void* data[3];         // buffer start address of the given plane
    uint32_t dataSize[3];        // buffer size
  };

 public:  // methods
  /**
   * Get pixel value of given planer |p| in 8 bits.
   *  @param x Position x.
   *  @param y Position y.
   *  @param p Planer, e.g.: usually Y channel is 0.
   *  @return Pixel value in 8 bits [0, 255].
   */
  virtual uint8_t valueAt(uint32_t x, uint32_t y, uint32_t p);

  /**
   * Get pixel value of the given planer |p| at position x and y.
   *  @param x Position x.
   *  @param y Position y.
   *  @param p Planer, e.g.: usually Y channel is 0.
   *  @return Pixel value in 8 bits [0, 255].
   */
  virtual uint8_t valueAt8bits(uint32_t x, uint32_t y, uint32_t p);

 public:  // constructors
  explicit YuvWrapper(const BufferInfo& b) {
    mPlaneCount = b.planeCount;
    mWidth = b.width;
    mHeight = b.height;
    for (uint32_t i = 0; i < b.planeCount; ++i) {
      mStride[i] = b.stridesInBytes[i];
      mScanlines[i] = b.scanlines[i];
      mData[i] = reinterpret_cast<const uint8_t*>(b.data[i]);
      mDataSize[i] = b.dataSize[i];
    }
  }
  virtual ~YuvWrapper() {}

 protected:
  uint32_t mPlaneCount;
  uint32_t mWidth;
  uint32_t mHeight;
  uint32_t mStride[3];  // strides in bytes
  uint32_t mScanlines[3];
  const uint8_t* mData[3];
  uint32_t mDataSize[3];
};

// wrapper for yuv 10 bits packed
class YuvWrapper10p : public YuvWrapper {
 public:
  explicit YuvWrapper10p(const BufferInfo& b) : YuvWrapper(b) {}

 public:
  /**
   * Get pixel value of the given planer |p| at position (x, y) in 8 bits.
   * Pixel value was normalized from 10 bits to 8 bits.
   *  @param x Position x.
   *  @param y Position y.
   *  @param p Planer, e.g.: usually Y channel is 0.
   *  @return Pixel value in 8 bits [0, 255].
   */
  uint8_t valueAt(uint32_t x, uint32_t y, uint32_t p);

  /**
   * Get pixel value of the given planer |p| at position (x, y) in 8 bits.
   * Pixel value was normalized from 10 bits to 8 bits.
   *  @param x Position x.
   *  @param y Position y.
   *  @param p Planer, e.g.: usually Y channel is 0.
   *  @return Pixel value in 8 bits [0, 255].
   */
  uint8_t valueAt8bits(uint32_t x, uint32_t y, uint32_t p);

  /**
   * Get pixel value of the given planer |p| at position (x, y) in 10 bits.
   *  @param x Position x.
   *  @param y Position y.
   *  @param p Planer, e.g.: usually Y channel is 0.
   *  @return Pixel value in 8 bits [0, 1023].
   */
  virtual uint16_t valueAt10bits(uint32_t x, uint32_t y, uint32_t p);
};

class YuvWrapper12p : public YuvWrapper {
 public:
  explicit YuvWrapper12p(const BufferInfo& b) : YuvWrapper(b) {}

 public:
  /**
   * Get pixel value of the given planer |p| at position (x, y) in 8 bits.
   * Pixel value was normalized from 10 bits to 8 bits.
   *  @param x Position x.
   *  @param y Position y.
   *  @param p Planer, e.g.: usually Y channel is 0.
   *  @return Pixel value in 8 bits [0, 255].
   */
  uint8_t valueAt(uint32_t x, uint32_t y, uint32_t p);

  /**
   * Get pixel value of the given planer |p| at position (x, y) in 8 bits.
   * Pixel value was normalized from 10 bits to 8 bits.
   *  @param x Position x.
   *  @param y Position y.
   *  @param p Planer, e.g.: usually Y channel is 0.
   *  @return Pixel value in 8 bits [0, 255].
   */
  uint8_t valueAt8bits(uint32_t x, uint32_t y, uint32_t p);

  virtual uint16_t valueAt10bits(uint32_t x, uint32_t y, uint32_t p);

  /**
   * Get pixel value of the given planer |p| at position (x, y) in 12 bits.
   *  @param x Position x.
   *  @param y Position y.
   *  @param p Planer, e.g.: usually Y channel is 0.
   *  @return Pixel value in 8 bits [0, 4095].
   */
  virtual uint32_t valueAt12bits(uint32_t x, uint32_t y, uint32_t plane);
};

#endif  // FEATURE_VRP_TESTS_YUVWRAPPER_H_
