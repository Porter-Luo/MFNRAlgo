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


#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_76_IMODEL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_76_IMODEL_H_

#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>

#include <memory>
#include <string>
#include <vector>

#include "ICore.h"
#include "ITuning.h"
#include "./type.h"

namespace NSCam {
namespace aicapture {

class IModel {
 public:
  struct Config {
    MUINT32 algo;
    MINT32 sensor_id;
    MSize raw_size;
    MINT32 bayer_order;
    MINT32 frame_cnt;
    MINT32 bss_ev_level;
    std::shared_ptr<ITuning> tuning_provider;
    MBOOL is_rgbw;
  };

  struct InitPack {
    const IMetadata* bss_hal_meta_in;
    const MBOOL flash;
  };

  struct Input {
    mcam::IImageBuffer *buf;
    mcam::IImageBuffer *mono_buf;
    struct AeSetting ae_info;
    bool is_bss;
    MINT32 bss_stride;
    MINT32 ref_stride;
  };

  struct Pack {
    std::vector<Input> inputs;
    mcam::IImageBuffer* out_buffer;
    IMetadata* bss_hal_meta_in;
    MINT32 ob_offset[4];
    MINT32 dgn_gain[4];
    void* flash_info;
    MUINT32 flash_info_size;
  };

 public:
  static std::shared_ptr<IModel> create(Config &cfg);

 public:
  virtual MBOOL init(InitPack &pack) = 0;
  virtual MBOOL preprocess(Pack& pack) = 0;
  virtual MBOOL process(Pack& pack) = 0;
  virtual void calToneMatrix(const struct AeSetting &dst,
          const struct AeSetting &src, std::vector<int> &matrix) = 0;

 public:
  virtual ~IModel() {}
};  // class IModel

};  // namespace aicapture
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_76_IMODEL_H_
