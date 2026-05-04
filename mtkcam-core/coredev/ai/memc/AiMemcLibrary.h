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
 * Copyright  (C) 2023  MediaTek Inc. All rights reserved.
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

#ifndef COREDEV_AI_MEMC_AIMEMCLIBRARY_H_
#define COREDEV_AI_MEMC_AIMEMCLIBRARY_H_

#pragma once

#include <coredev/ai/memc/api/AiMemcApi.h>
#include <coredev/ai/utils/SharedLib.h>
#include <coredev/ai/utils/macros.h>

#include <memory>

namespace NSCam::v3::CoreDev::model {

class AiMemcLibrary final {
 public:
  AiMemcLibrary();

  ~AiMemcLibrary();

  bool Initialize();

 public:
  int Create(void** handler, uint32_t width, uint32_t height, uint32_t format) {
    if (UNLIKELY(mFnAiMemcApi_create == nullptr)) {
      return AIMEMC_UNEXPECTED_NULL;
    }
    return mFnAiMemcApi_create(handler, width, height, format);
  }

  int ApplyApu(void* handler,
               MemcExeMode mode,
               const MemcBufParams* inT0,
               const MemcBufParams* inT1,
               const MemcBufParams* out,
               uint32_t* aiMemcReqId) {
    if (UNLIKELY(mFnAiMemcApi_applyApu == nullptr)) {
      return AIMEMC_UNEXPECTED_NULL;
    }
    return mFnAiMemcApi_applyApu(handler, mode, inT0, inT1, out, aiMemcReqId);
  }

  int GetResult(void* handler, MemcOutputParams* params) {
    if (UNLIKELY(mFnAiMemcApi_getResult == nullptr)) {
      return AIMEMC_UNEXPECTED_NULL;
    }
    return mFnAiMemcApi_getResult(handler, params);
  }

  void Release(void* handler) {
    if (UNLIKELY(mFnAiMemcApi_release == nullptr)) {
      return;
    }
    mFnAiMemcApi_release(handler);
  }

 private:
  std::unique_ptr<SharedLib> mSharedLib;

 private:
#define INIT_FUNC(name) Fn##name mFn##name = nullptr;

  INIT_FUNC(AiMemcApi_create)
  INIT_FUNC(AiMemcApi_applyApu)
  INIT_FUNC(AiMemcApi_getResult)
  INIT_FUNC(AiMemcApi_release)

#undef INIT_FUNC

 private:
  DISALLOW_COPY_AND_ASSIGN(AiMemcLibrary);
};

}  // namespace NSCam::v3::CoreDev::model

#endif  // COREDEV_AI_MEMC_AIMEMCLIBRARY_H_
