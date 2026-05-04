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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_ITUNING_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_ITUNING_H_

#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>

#include <libMfbllWrapper.h>
#include <MTKAIBCWrapper.h>
#include <MTKBLUR.h>
#include <MTKDRC.h>
#include <MTKHG.h>
#include <MTKMSTM.h>

#include <memory>

#include "ICore.h"

namespace NSCam {
namespace aicapture {
class ITuning {
 public:
  using CaptureTuningProvider =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;
  using CaptureOdtUtil =
      NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;

 public:
  struct InitParam {
    MINT32 sensor_id;
    MUINT32 algo;
    CaptureOdtUtil* odt;
  };

  struct PreparePack {
    IMetadata* app_meta;
    IMetadata* hal_meta;
    MINT32 bss_frame_idx;
  };

 public:
  static std::shared_ptr<ITuning> create(const InitParam& init_param);

 public:
  virtual ~ITuning() {}

 public:
  virtual void prepareTuning(const PreparePack& param) {}

  virtual void getAIBCInitTuning(AIBCWRAPPER_INIT_IN_STRUCT& dst) {}
  virtual void getAIBCProcTuning(AIBCWRAPPER_PROC_IN_STRUCT& dst) {}
  virtual void getAIBCUnpackTuning(
      AIBCWRAPPER_CONFIG_UNPACK_BAYER_IN_STRUCT& dst) {}
  virtual void getBlurTuning(BLUR_IN_STRUCT& dst) {}
  virtual void getDRCTuning(DRCISPInfo& dst) {}
  virtual void getHomoTuning(HG_PROC1_IN_STRUCT& dst) {}
  virtual void getMSTMTuning(MSTMDBInfo& dst) {}
  virtual void getSWMETuning(IMFBLL_SET_PROC_INFO_STRUCT& dst) {}

 public:  // accessor
  virtual bool bpc_en() { return false; }
  virtual uint32_t ob() { return 0; }
};  // class ITuning
};  // namespace aicapture
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_ITUNING_H_
