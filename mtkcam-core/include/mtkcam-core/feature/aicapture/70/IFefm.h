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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_70_IFEFM_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_70_IFEFM_H_

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>

#include <mtkcam-core/hw/imgstream/IImgStream.h>

#include <memory>

namespace NSCam {
namespace aicapture {
/**
 * IFefm provides feature extraction and matching which is based on imgsys
 */
class IFefm {
 public:
/**
 * Create the IFefm instance
 */
  struct Config {
    MSize size;  /** indicates the input buffer size for fe */
    MINT32 sensor_id;
    std::shared_ptr<NSImgStream::IImgStream> imgstream;
  };
  static std::shared_ptr<IFefm> create(const Config &cfg);

/**
 * Buffer size accessor which is allowed after instance created
 * Please prepare feo/fmo buffer with the size
 */
 public:
  virtual MSize feo_size() = 0;
  virtual MSize fmo_size() = 0;

/**
 * Process funciton which is allowed after instance created
 */
 public:
  struct FePack {
    mcam::IImageBuffer* input;
    mcam::IImageBuffer* feo;

    IMetadata* hal_meta_in;
  };
  virtual MBOOL processFe(const FePack& pack) = 0;

 public:
  struct FmPack {
    mcam::IImageBuffer* base_feo;
    mcam::IImageBuffer* ref_feo;
    mcam::IImageBuffer* fmo;

    IMetadata* hal_meta_in;
  };
  virtual MBOOL processFm(const FmPack& pack) = 0;

 public:
  struct FeFmPack {
    mcam::IImageBuffer* input;
    mcam::IImageBuffer* base_feo;
    mcam::IImageBuffer* ref_feo;
    mcam::IImageBuffer* base_fmo;
    mcam::IImageBuffer* ref_fmo;

    IMetadata* hal_meta_in;
  };
  virtual MBOOL processFeFm(const FeFmPack& pack) = 0;

 public:
  /** virtual destructor */
  virtual ~IFefm() {}
};  // class IFefm
};  // namespace aicapture
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_70_IFEFM_H_
