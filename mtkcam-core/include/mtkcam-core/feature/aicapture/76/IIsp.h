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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_76_IISP_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_76_IISP_H_

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>

#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>
#include <mtkcam-core/hw/imgstream/IImgStream.h>

#include <memory>
#include <vector>

#include "ICore.h"

namespace NSCam {
namespace aicapture {
/**
 * IISP provides basic noise reduction and tuning which is based on imgsys
 */
class IIsp {
 public:
  using CaptureOdtUtil =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;
/**
 * Create the IIsp instance
 */
  struct Config {
    MINT32 sensor_id;
    std::shared_ptr<NSImgStream::IImgStream> imgstream;
    std::shared_ptr<CaptureOdtUtil> odt;
    MBOOL flash;
  };
  static std::shared_ptr<IIsp> create(const Config &cfg);

/**
 * Process funciton which is allowed after instance created
 */
 public:
  struct BssR2YPack {
    mcam::IImageBuffer* raw_in;
    mcam::IImageBuffer* nr_yuv_out;
    mcam::IImageBuffer* tncso;

    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    std::vector<int>* ccm_matrix;

    MINT32 frame_idx;
    MINT32 unique_key;
  };
  virtual MBOOL processBssR2Y(const BssR2YPack& pack) = 0;

 public:
  struct BssYuvPack {
    mcam::IImageBuffer* qbin_raw_in;
    mcam::IImageBuffer* yuv_in;
    mcam::IImageBuffer* nr_yuv_out;
    mcam::IImageBuffer* tncso;

    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    std::vector<int>* ccm_matrix;

    MINT32 frame_idx;
    MINT32 unique_key;
  };
  virtual MBOOL processBssYuv(const BssYuvPack& pack) = 0;

 public:
  struct BssYuvTncPack {
    mcam::IImageBuffer* qbin_raw_in;
    mcam::IImageBuffer* nr_yuv_in;
    mcam::IImageBuffer* tnci;
    mcam::IImageBuffer* tnc_y8_out;

    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    MINT32 unique_key;
  };
  virtual MBOOL processBssYuvTnc(const BssYuvTncPack& pack) = 0;

 public:
  struct RefR2YPack {
    mcam::IImageBuffer* raw_in;
    mcam::IImageBuffer* tnci;
    mcam::IImageBuffer* tnc_y8_out;

    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    std::vector<int>* ccm_matrix;

    MINT32 frame_idx;
    MINT32 unique_key;
  };
  virtual MBOOL processRefR2Y(const RefR2YPack& pack) = 0;

 public:
  struct RefYuvPack {
    mcam::IImageBuffer* qbin_raw_in;
    mcam::IImageBuffer* yuv_in;
    mcam::IImageBuffer* tnci;
    mcam::IImageBuffer* tnc_y8_out;

    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    std::vector<int>* ccm_matrix;

    MINT32 frame_idx;
    MINT32 unique_key;
  };
  virtual MBOOL processRefYuv(const RefYuvPack& pack) = 0;

 public:
  struct PreBPCPack {
    mcam::IImageBuffer* raw_in;
    mcam::IImageBuffer* raw_out;

    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    MINT32 unique_key;
  };
  virtual MBOOL processPreBPC(const PreBPCPack& pack);

 public:
  struct AFLSCPack {
    mcam::IImageBuffer* raw_in;
    mcam::IImageBuffer* raw_out;

    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    MINT32 dgn_gain;

    MINT32 frame_idx;
    MINT32 unique_key;
  };
  virtual MBOOL processAFLSC(const AFLSCPack& pack);

 public:
  struct BeforeMSTMPack {
    mcam::IImageBuffer* raw_in;
    mcam::IImageBuffer* raw_out;

    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* last_hal_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    MINT32 hlr_hdr_ratio;
    MINT32 dgn_gain;

    MINT32 unique_key;
  };
  virtual MBOOL processBeforeMSTM(const BeforeMSTMPack& pack);

 public:
  virtual size_t getImgsysStatSize() const = 0;
  virtual size_t getImgsysMetaSize(const MSize& timgiSize) const = 0;
  /**
   * Do shading alignment & calculate pre-crop info for TSFS recalculation.
   * Only run in the first shot, the others will bypass.
   */
  virtual MBOOL preprocessLSC() = 0;
  /**
   * Wait for preprocess done
   */
  virtual void waitLSCPreprocess() = 0;

 public:
  /** virtual destructor */
  virtual ~IIsp() {}
};  // class IIsp
};  // namespace aicapture
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_76_IISP_H_
