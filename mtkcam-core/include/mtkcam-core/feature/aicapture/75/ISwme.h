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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_ISWME_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_ISWME_H_

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>

#include <mtkcam-core/feature/featurePipe/ICaptureFeaturePipe.h>
#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>

#include <string>
#include <memory>

#include "ICore.h"
#include "ITuning.h"
#include "./type.h"

namespace NSCam {
namespace aicapture {

class ISwme {
 public:
  typedef NSCam::NSCamFeature::NSFeaturePipe::NSCapture::FDInfoGroup
      FDInfoGroup;
  using CaptureOdtUtil =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;

 public:
  struct Config {
    MSize raw_size;
    MSize yuv_size;
    MINT32 sensor_id;
    std::shared_ptr<ITuning> tuning_provider;
    NSCam::IMetadata* hal_meta_in;
    std::shared_ptr<CaptureOdtUtil> odt;
    bool homo_only = false;
    MUINT32 algo;
  };

  struct Pack {
    mcam::IImageBuffer* base;
    mcam::IImageBuffer* ref;
    mcam::IImageBuffer* warp_map;
    mcam::IImageBuffer* mono_warp_map;
    void* hg_result;
    const FDInfoGroup *fd_info;
    const FDInfoGroup *bss_fd_info;
    struct AeSetting ae_info;
    struct AeSetting bss_ae_info;
    MINT32 frame_idx;
    MBOOL is_rgbw;
  };

 public:
  static std::shared_ptr<ISwme> create(const Config &cfg);
  static MSize queryInputSize(MSize raw_size, MSize yuv_size);

 public:
  virtual MBOOL process(const Pack &pack);
  virtual void init() = 0;

 public:
  virtual MSize warp_map_size() = 0;
  virtual const std::string& version() = 0;

 public:
  virtual ~ISwme() {}
};  // class ISwme
};  // namespace aicapture
};  // namespace NSCam


#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_ISWME_H_
