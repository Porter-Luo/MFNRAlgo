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

#define LOG_TAG "AiMemcLibrary"

#include <coredev/ai/memc/AiMemcLibrary.h>
#include <coredev/ai/memc/GlobalConstants.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <utility>

namespace NSCam::v3::CoreDev::model {
CAM_ULOG_DECLARE_MODULE_ID(MOD_POSTPROC_AIMEMC);

AiMemcLibrary::AiMemcLibrary() {
  Initialize();
}

AiMemcLibrary::~AiMemcLibrary() {}

bool AiMemcLibrary::Initialize() {
  CAM_ULOGMI("AiMemcLibrary::Init -> Loading %s", kAimemcLibName);
  auto loader = SharedLib::Load(kAimemcLibName);

  if (UNLIKELY(loader == nullptr)) {
    CAM_ULOGMI(
        "AiMemcLibrary::Init -> Load Neuron runtime shared library failed.");
    return false;
  }
  CAM_ULOGMI("Initialize::Init -> Loaded %s", kAimemcLibName);
  mSharedLib = std::move(loader);

#define LOAD(Name, name) mFn##Name = mSharedLib->LoadFunc<Fn##Name>(#name);

  LOAD(AiMemcApi_create, AiMemcApi_create)
  LOAD(AiMemcApi_applyApu, AiMemcApi_applyApu)
  LOAD(AiMemcApi_getResult, AiMemcApi_getResult)
  LOAD(AiMemcApi_release, AiMemcApi_release)

#undef LOAD
  return true;
}

}  // namespace NSCam::v3::CoreDev::model
