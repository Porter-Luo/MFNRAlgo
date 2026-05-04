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
#ifndef FEATURE_AICAPTURE_MODULE_70_FEFM_INCLUDE_FEFM_H_
#define FEATURE_AICAPTURE_MODULE_70_FEFM_INCLUDE_FEFM_H_

#include <mtkcam-core/hw/imgstream/IImgStream.h>

#include <memory>
#include <list>

#include "IFefm.h"

namespace NSCam {
namespace aicapture {
class Fefm : public IFefm {
 public:
  explicit Fefm(const IFefm::Config &cfg);
  ~Fefm() {}

 public:
  inline MSize feo_size() {return feo_size_;}
  inline MSize fmo_size() {return fmo_size_;}

 public:
  MBOOL processFe(const FePack& pack);
  MBOOL processFm(const FmPack& pack);
  MBOOL processFeFm(const FeFmPack& pack);

 private:
  void setStaticFeInfo();
  void setStaticFmInfo();
  void calcFeFmInfo();

  struct ExtraPack {
    std::list<MUINT32> token_list;
    bool is_ref;
  };

  void prepareFe(
      NSImgStream::ImgParams* param,
      const FePack& pack,
      const ExtraPack* extra_pack = nullptr);
  void prepareFm(
      NSImgStream::ImgParams* param,
      const FmPack& pack,
      const ExtraPack* extra_pack = nullptr);

  std::list<MUINT32> createTokenList(MUINT32 const& num);

  std::list<MUINT32> popOneToken(std::list<MUINT32>& src_list);

 private:
  IFefm::Config cfg_;

  MSize size_;
  MSize feo_size_, fmo_size_;
  MUINT32 block_size_;

  NSCam::NSImgStream::FEInfo fe_info_;
  NSCam::NSImgStream::FMInfo fm_info_;

  std::shared_ptr<NSImgStream::IImgStream> imgstream_;
};  // class Fefm
};  // namespace aicapture
};  // namespace NSCam

#endif  // FEATURE_AICAPTURE_MODULE_70_FEFM_INCLUDE_FEFM_H_
