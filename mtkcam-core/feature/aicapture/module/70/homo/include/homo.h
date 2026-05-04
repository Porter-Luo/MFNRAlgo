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
#ifndef FEATURE_AICAPTURE_MODULE_70_HOMO_INCLUDE_HOMO_H_
#define FEATURE_AICAPTURE_MODULE_70_HOMO_INCLUDE_HOMO_H_

#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <MTKHG.h>

#include <memory>
#include <mutex>
#include <condition_variable>

#include "IBuf.h"
#include "IHomo.h"

namespace NSCam {
namespace aicapture {
class Homo : public IHomo {
 public:
  explicit Homo(const Config &cfg);
  ~Homo();

 public:
  MBOOL process(const Pack& pack);
  void init();
  inline void* hg_result() {return reinterpret_cast<void*>(&proc_out_);}

 private:
  void odtReadBack(HG_PROC1_IN_STRUCT &out, MINT32 frame_idx);
  MBOOL waitInit();

 private:
  Config cfg_;
  std::unique_ptr<MTKHG, std::function<void(MTKHG*)>> hg_processor_;

  MUINT32 wm_size_ = 0;
  std::unique_ptr<char[]> wm_;

  NSCam::TuningUtils::NddData ndd_data_;
  HG_PROC1_OUT_STRUCT proc_out_ = {};  // output

  std::mutex lock_;
  std::condition_variable cv_;
  MBOOL init_ = MFALSE;
};  // class Homo
};  // namespace aicapture
};  // namespace NSCam

#endif  // FEATURE_AICAPTURE_MODULE_70_HOMO_INCLUDE_HOMO_H_
