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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BUFFERPOOLCTRL_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BUFFERPOOLCTRL_H_

#include <mtkcam-core/feature/pputil/PPIO_type.h>
#include <fpipe/ImageBufferPool.h>
#include <fpipe/FatImageBufferPool.h>
#include <fpipe/BatchBufferPool.h>
#include <fpipe/SecureBufferPool.h>
#include <fpipe/ResizableBufferPool.h>

#include <memory>

#include "Lazy.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

class BufferPoolCtrl {
 public:
  enum PoolType { IMG, TUN, GB };

 public:
  BufferPoolCtrl();
  BufferPoolCtrl(const std::shared_ptr<IBufferPool>& pool,
                 bool needErase = false);
  unsigned allocate(unsigned count = 0);
  unsigned autoAllocate();
  ImgBuffer request();
  void destroy();

  std::shared_ptr<IBufferPool> getPool() const;
  bool isNeedErase() const;
  void setNeed(unsigned need);
  void setAutoAllocateCount(unsigned count);
  void addNeed(unsigned need);
  unsigned getNeed() const;

  operator bool() const;
  bool isValid() const;
  const char* getName() const;

 public:
  template <typename Log>
  void print(Log& log, const char* prefix = NULL, bool force = false) const {
    if (mPool || force) {
      log.print("%sPool(%d) count/need=%d/%d",
                prefix ? prefix : "", static_cast<bool>(mPool), mCount, mNeed);
    }
  }

 private:
  std::shared_ptr<IBufferPool> mPool;
  bool mNeedErase = false;
  unsigned mNeed = 0;
  unsigned mCount = 0;
  unsigned mAutoAllocateCount = 0;
};

const char* toName(BufferPoolCtrl::PoolType poolType);

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BUFFERPOOLCTRL_H_
