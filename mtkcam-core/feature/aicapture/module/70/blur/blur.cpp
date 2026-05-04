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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "aicapture_blur"

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>

#include <memory>

#include "./log.h"

#include "include/blur.h"

namespace NSCam {
namespace aicapture {

Blur::Blur(const Config &cfg) {
  CAM_ULOGM_TAGLIFE("create Blur");

  cfg_ = cfg;

  processor_ = decltype(processor_)(MTKBLUR::createInstance(DRV_BLUR_OBJ_SW),
          [](MTKBLUR* p) {p->destroyInstance();});

  if (processor_ == nullptr) {
    ainrLogF("cannot create MTKBLUR");
    return;
  }
}

MBOOL Blur::process(const Pack& pack) {
  CAM_ULOGM_TAGLIFE("Blur Process");

  struct BLUR_IN_STRUCT in;
  auto size = pack.raw->getImgSize();
  std::unique_ptr<char[]> wm;

  in.u4InPckRaw = reinterpret_cast<MUINT32*>(pack.raw->getBufVA(0));
  in.i4Width = size.w;
  in.i4Height = size.h;
  in.i4RefStride = pack.raw->getBufStridesInBytes(0);
  cfg_.tuning_provider->getBlurTuning(in);

  // get info and create working buffer
  processor_->BLURFeatureCtrl(BLUR_FTCTRL_GET_PROC_INFO, &in, nullptr);
  wm = std::unique_ptr<char[]>(new char[in.u2WorkBuf.u4Size]{0});
  in.u2WorkBuf.prBuff = reinterpret_cast<MUINT16*>(wm.get());

  // set info
  processor_->BLURFeatureCtrl(BLUR_FTCTRL_SET_PROC_INFO, &in, nullptr);

  processor_->BLURMain(BLUR_PROC, &in, nullptr);
  pack.raw->syncCache(mcam::eCACHECTRL_FLUSH);

  return MTRUE;
}

std::shared_ptr<IBlur> IBlur::create(const Config &cfg) {
  return std::make_shared<Blur>(cfg);
}

};  // namespace aicapture
};  // namespace NSCam
