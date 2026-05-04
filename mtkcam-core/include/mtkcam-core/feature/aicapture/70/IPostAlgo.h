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
 * MediaTek Inc. (C) 2021. All rights reserved.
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


#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_70_IPOSTALGO_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_70_IPOSTALGO_H_

#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>

#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>

#include <memory>
#include <string>
#include <vector>

#include "ICore.h"
#include "IIsp.h"
#include "ITuning.h"
#include "./type.h"

namespace NSCam {
namespace aicapture {

class IPostAlgo {
 public:
  using CaptureOdtUtil =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;

 public:
  struct MSTMParam {
    double imgsel_hdr_ratio;
    uint32_t iso_ne;
    uint32_t iso_se;
    int32_t bv;
    int32_t ae_comp;
  };

  struct Config {
    ICore::PostProc algo;
    MSize buf_size;
    MINT32 bayer_order;
    MINT32 sensor_id;
    std::shared_ptr<IIsp> isp_processor;
    std::shared_ptr<ITuning> tuning_provider;
    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* last_hal_meta_in;
    IMetadata* dynamic_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;
    struct AeSetting sse_ae_info;
    struct AeSetting se_ae_info;
    struct AeSetting ne_ae_info;
    struct AeSetting le_ae_info;
    struct AeSetting bss_ae_info;
    MSTMParam mstm_param;
    std::shared_ptr<CaptureOdtUtil> odt;
  };

  struct Pack {
    MINT32 frame_idx;
    mcam::IImageBuffer* in_buffer;
    mcam::IImageBuffer* out_buffer;
    MBOOL flash = MFALSE;
    MUINT32 prev_shutter = 0;  // in ns
    MUINT32 prev_sensor_gain = 0;
    MUINT32 prev_dgn_gain = 0;
  };

 public:
  static std::shared_ptr<IPostAlgo> create(Config &cfg);

 public:
  virtual MBOOL init() = 0;
  virtual MBOOL process(Pack& pack) = 0;

 public:
  virtual ~IPostAlgo() {}
};  // class IPostAlgo

};  // namespace aicapture
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_70_IPOSTALGO_H_
