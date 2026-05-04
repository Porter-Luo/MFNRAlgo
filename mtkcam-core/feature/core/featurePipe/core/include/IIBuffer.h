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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_IIBUFFER_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_IIBUFFER_H_

#include <memory>

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "MtkHeader.h"
// #include <mtkcam-interfaces/common.h>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class SharedBufferPool;

class IIBuffer {
 public:
  IIBuffer();
  virtual ~IIBuffer();

  virtual mcam::IImageBuffer* getBufPtr() const = 0;

  MSize getImgSize() const;
  MBOOL setExtParam(const MSize& size);
  MINT64 getTimestamp() const;
  MVOID setTimestamp(MINT64 timestamp);
  MBOOL syncCache(mcam::CacheCtrl ctrl);
  MINTPTR getBufVA(size_t index) const;
  /**
   * Remake image buffer from handle according to remake size.
   *
   * @param size How large can this buffer hold a image. It's different from
   * image size, which can be set by setExtParam. This size should not include
   * any pixel or stride alignment, as it's already controlled by pool.
   * @return A remaked buffer from same buffer handle, nullptr if current
   * IIBuffer has the same remake size with input size.
   */
  virtual std::shared_ptr<IIBuffer> remakeBuffer(const MSize& size);
  MBOOL erase();

  template <typename T>
  T getBufVA(size_t index) const {
    return reinterpret_cast<T>(getBufVA(index));
  }

 private:
  // SharedBuffer APIs
  friend class SharedBufferPool;
  virtual MBOOL getOwnerID(const SharedBufferPool* pool,
                           unsigned& ownerID) const;
  virtual MBOOL changeOwnerID(const SharedBufferPool* pool,
                              unsigned newID,
                              unsigned& oldID);
};

class IIBuffer_IImageBuffer : public IIBuffer {
 public:
  explicit IIBuffer_IImageBuffer(mcam::IImageBuffer* buffer);
  virtual ~IIBuffer_IImageBuffer();
  mcam::IImageBuffer* getBufPtr() const override;

 private:
  mcam::IImageBuffer* mBuffer = NULL;
};

typedef std::shared_ptr<IIBuffer> ImgBuffer;

ImgBuffer makeIIBuffer(mcam::IImageBuffer* buffer);

};      // namespace NSFeaturePipe
};      // namespace NSCamFeature
};      // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_IIBUFFER_H_
