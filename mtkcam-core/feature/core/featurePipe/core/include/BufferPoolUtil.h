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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_BUFFERPOOLUTIL_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_BUFFERPOOLUTIL_H_

#include <memory>
#include <string>
#include <vector>

#include "MtkHeader.h"
// #include <mtkcam-interfaces/utils/imagebuf/IIonImageBufferHeap.h>
#include "BufferPool.h"
#include "PoolConfig.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class FatHeap {
 public:
  FatHeap(const char* clientName,
          const char* name,
          MUINT32 size,
          MUINT32 count,
          MINT usage,
          const PoolConfig::FuncCB_T& allocateCB,
          const PoolConfig::FuncCB_T& releaseCB,
          EImageFormat fmt,
          mcam::Dataspace color = DEFAULT_COLORSPACE);
  virtual ~FatHeap();

  MBOOL isValid() const;
  MUINT32 getCount() const;
  std::shared_ptr<mcam::IImageBufferHeap> createDummyHeap();

 private:
  std::string mName;
  std::string mClientName;
  MINT mUsage;
  PoolConfig::FuncCB_T mAllocateCB;
  PoolConfig::FuncCB_T mReleaseCB;
  MUINT32 mChunkSize;
  MUINT32 mChunkCount;
  MUINT32 mChunkUsed;
  EImageFormat mFormat = eImgFmt_UNKNOWN;
  std::shared_ptr<mcam::IImageBufferHeap> mHeap;
  std::shared_ptr<mcam::IImageBuffer> mBuffer;
  mcam::Dataspace mColorspace = DEFAULT_COLORSPACE;
};

};      // namespace NSFeaturePipe
};      // namespace NSCamFeature
};      // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_BUFFERPOOLUTIL_H_
