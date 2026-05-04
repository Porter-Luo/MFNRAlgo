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
#ifndef FEATURE_AICAPTURE_MODULE_75_SWME_INCLUDE_SWME_H_
#define FEATURE_AICAPTURE_MODULE_75_SWME_INCLUDE_SWME_H_

#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>

#include <libMfbllWrapper.h>

#include <memory>
#include <string>
#include <mutex>
#include <condition_variable>

#include "ISwme.h"

namespace NSCam {
namespace aicapture {
class Swme : public ISwme {
 public:
  explicit Swme(const Config &cfg);
  ~Swme();

 public:  // accessor
  inline MSize warp_map_size() {
      return MSize(processor_get_info_.WpeMap_width,
                   processor_get_info_.WpeMap_height);
  }

  inline const std::string& version() {
      return version_;
  }

 public:
  MBOOL process(const Pack &pack);
  void init();

 private:
  void odtReadBack(MINT32 frame_idx);
  MBOOL waitInit();

 private:
  Config cfg_;

  std::unique_ptr<IMfbll, std::function<void(IMfbll*)>> processor_;

  IMFBLL_INIT_PARAM_STRUCT processor_init_param;
  IMFBLL_SET_PROC_INFO_STRUCT processor_set_info_;
  IMFBLL_GET_PROC_INFO_STRUCT processor_get_info_{};

  std::unique_ptr<char[]> wm_;
  MUINT32 wm_size_ = 0;

  std::unique_ptr<char[]> mv_;
  MUINT32 mv_size_ = 0;

  std::string version_;

  std::mutex lock_;
  std::condition_variable cv_;
  MBOOL init_ = MFALSE;
};  // class Swme
};  // namespace aicapture
};  // namespace NSCam
#endif  // FEATURE_AICAPTURE_MODULE_75_SWME_INCLUDE_SWME_H_
