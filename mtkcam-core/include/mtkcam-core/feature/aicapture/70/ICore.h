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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_70_ICORE_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_70_ICORE_H_

#include <mtkcam-interfaces/def/common.h>

#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>

#include <mtkcam-core/feature/FaceRelight/IFaceRelight.h>

#include <list>
#include <memory>
#include <vector>

namespace NSCam {
namespace aicapture {

class ICore {
 public:
  enum Algo : MUINT32 {
    // main feature (bit 0-7)
    kNone = 0U,
    kAinr = 1U << 0,
    kAihdr = 1U << 1,
    kAishutter1_0 = 1U << 2,
    kAishutter2_0 = 1U << 3,

    // sub feature: exposure (bit 8-11)
    kSE = 1U << 8,
    kME = 1U << 9,
    kNE = 1U << 10,

    // sub feature: PostProc (bit 12-15)
    kDRC = 1U << 12,
    kMSTM = 1U << 13,

    // sub feature: feature combination (bit 16-19)
    kFR = 1U << 16,
    kAIColor = 1U << 17,

    // sub feature: others (bit 20-)
    kZSL = 1U << 20,

    kAbnormal = 1U << 31,
  };

  enum PostProc : MUINT32 {
    kPostProc_None,
    kPostProc_DRC,
    kPostProc_MSTM,
  };

  struct MSTMParam {
    double imgsel_hdr_ratio;
    uint32_t iso_ne;
    uint32_t iso_se;
    int32_t bv;
    int32_t ae_comp;
  };

  struct Config {
    MUINT32 algo;
    enum PostProc post_proc = kPostProc_None;
    MINT32 bayer_order;
    MINT32 unique_key;
    MINT32 capture_frame_cnt;  // how many raw capture
    MINT32 frame_cnt;  // how many raw processed
    MSize raw_size;
    MSize yuv_size = MSize(0, 0);
    MINT32 sensor_id;
    MINT32 output_mode;
    MBOOL flash = MFALSE;
    MBOOL is_rgbw = MFALSE;
    MBOOL is_ufbc = MFALSE;
    MBOOL fr_en = MFALSE;
    IMetadata* hal_meta_out;
    MINT32 last_frame_idx = UINT8_MAX;
    mcam::IImageBuffer* raw_out;

    MUINT8 base_ccm_matrix_idx = UINT8_MAX;
    MSTMParam mstm_param;
    bool is_offline_awb;
    std::shared_ptr<FR::IFaceRelight> fr_processor;
  };

  struct Pack {
    mcam::IImageBuffer* raw;
    mcam::IImageBuffer* qbin_raw;
    mcam::IImageBuffer* mono;
    mcam::IImageBuffer* yuv;

    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* dynamic_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    MUINT8 idx;
    MINT8 bss_idx;

    MINT32 ev_level = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE;
  };

  struct Callback {
    std::function<void()> cbNextCapture;
    std::function<void()> cbReleaseBuf;
  };

 public:
  static std::shared_ptr<ICore> create();
  virtual MBOOL init(const Config& cfg) = 0;
  virtual MBOOL prepare(const Pack &pack) = 0;
  virtual MBOOL process(Callback& cb) = 0;
  virtual MINT32 queryMainFrameIndex() = 0;

  static MVOID odtReadBack(
      MINT32& process_frame_cnt,
      std::list<MINT32>& l_frame_idx,
      const MINT32& sensor_id);

 public:
  virtual ~ICore() {}
};
};  // namespace aicapture
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_70_ICORE_H_
