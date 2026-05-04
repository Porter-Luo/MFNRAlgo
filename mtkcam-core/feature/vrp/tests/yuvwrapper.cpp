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
#include "../../../feature/vrp/tests/yuvwrapper.h"

uint8_t YuvWrapper::valueAt(uint32_t x, uint32_t y, uint32_t p) {
  return valueAt8bits(x, y, p);
}

uint8_t YuvWrapper::valueAt8bits(uint32_t x, uint32_t y, uint32_t p) {
  const uint32_t targetByte = mStride[p] * y + x;
  const uint8_t* pos = reinterpret_cast<const uint8_t*>(mData[p]);
  pos += targetByte;
  return *pos;
}

uint8_t YuvWrapper10p::valueAt(uint32_t x, uint32_t y, uint32_t p) {
  return valueAt8bits(x, y, p);
}

uint8_t YuvWrapper10p::valueAt8bits(uint32_t x, uint32_t y, uint32_t plane) {
  uint16_t v10b = static_cast<uint32_t>(valueAt10bits(x, y, plane));
  v10b = (v10b + 2) / 4;  // normalize to 8 bits
  if (v10b >= 256)        // clip
    v10b = 255;
  return static_cast<uint8_t>(v10b);
}

uint16_t YuvWrapper10p::valueAt10bits(uint32_t x, uint32_t y, uint32_t plane) {
  // move y lines by mStride, pick x * 10 bits, sample by 8 bits (a byte)
  const uint32_t targetByte = mStride[plane] * y + ((x * 10) >> 3);
  const uint32_t shiftBits =
      (10 * x) % 8;             // bits need to left shift from |targetByte|
  const uint32_t mask = 0x3FF;  // 10 bits mask

  const uint8_t* p = mData[plane];
  p += targetByte;
  uint32_t val = *reinterpret_cast<const uint32_t*>(p);
  val = (val >> shiftBits) & mask;
  return static_cast<uint16_t>(val);
}

uint8_t YuvWrapper12p::valueAt(uint32_t x, uint32_t y, uint32_t p) {
  return valueAt8bits(x, y, p);
}

uint8_t YuvWrapper12p::valueAt8bits(uint32_t x, uint32_t y, uint32_t p) {
  uint32_t v12b = static_cast<uint32_t>(valueAt12bits(x, y, p));
  v12b = (v12b + 8) / 16;  // normalize
  if (v12b >= 256)         // clip
    v12b = 255;

  return static_cast<uint8_t>(v12b);
}

uint16_t YuvWrapper12p::valueAt10bits(uint32_t x, uint32_t y, uint32_t plane) {
  // move y lines by mStride, pick x * 12 bits, sample by 8 bits (a byte)
  const uint32_t targetByte = mStride[plane] * y + ((x * 10) >> 3);
  const uint32_t shiftBits =
      (10 * x) % 8;             // bits need to left shift from |targetByte|
  const uint32_t mask = 0x3FF;  // 10 bits mask

  const uint8_t* p = mData[plane];
  p += targetByte;
  uint32_t val = *reinterpret_cast<const uint32_t*>(p);
  val = (val >> shiftBits) & mask;
  val = (val + 2) / 4;
  if (val >= 256)
    val = 255;
  return static_cast<uint16_t>(val);
}

uint32_t YuvWrapper12p::valueAt12bits(uint32_t x, uint32_t y, uint32_t plane) {
  // move y lines by mStride, pick x * 12 bits, sample by 8 bits (a byte)
  const uint32_t targetByte = mStride[plane] * y + ((x * 12) >> 3);
  const uint32_t shiftBits =
      (12 * x) % 8;             // bits need to left shift from |targetByte|
  const uint32_t mask = 0xFFF;  // 12 bits mask

  const uint8_t* p = mData[plane];
  p += targetByte;
  uint32_t val = *reinterpret_cast<const uint32_t*>(p);
  val = (val >> shiftBits) & mask;
  return static_cast<uint32_t>(val);
}
