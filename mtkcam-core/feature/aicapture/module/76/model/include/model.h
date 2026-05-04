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
#ifndef FEATURE_AICAPTURE_MODULE_76_MODEL_INCLUDE_MODEL_H_
#define FEATURE_AICAPTURE_MODULE_76_MODEL_INCLUDE_MODEL_H_

#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <MTKAIBCWrapper.h>

#include <condition_variable>
#include <mutex>
#include <memory>
#include <vector>

#include "IBuf.h"
#include "IModel.h"

namespace NSCam {
namespace aicapture {
class Model : public IModel {
 public:
  MBOOL init(InitPack &pack);
  MBOOL preprocess(Pack& pack);
  MBOOL process(Pack& pack);
  void calToneMatrix(const struct AeSetting&, const struct AeSetting&,
          std::vector<int>&);

  explicit Model(Config &cfg);
  ~Model() {}

 private:
  void fillInProcIn(Pack& pack, int index);
  MBOOL waitInit();

 private:
  Config cfg_;
  std::unique_ptr<MTKAIBCWrapper,
      std::function<void(MTKAIBCWrapper*)>> core_;

  std::vector<std::shared_ptr<IBuf>> wm_;      // rBuf
  std::vector<std::shared_ptr<IBuf>> wm_mono_;  // rWBuf
  std::vector<std::shared_ptr<IBuf>> mean_wm_;  // rTileBuf
  std::vector<std::shared_ptr<IBuf>> adbs_wm_;  // rADBSPadBuf
  std::vector<std::shared_ptr<IBuf>> dgn_wm_;  // rDGNMapBuf
  std::vector<std::shared_ptr<IBuf>> inv_dgn_wm_;  // rInvDGNMapBuf

  std::shared_ptr<IBuf> tsfso1_;
  std::shared_ptr<IBuf> tsfso2_;

  NSCam::TuningUtils::NddData ndd_data_;

  AIBCWRAPPER_SET_PROC_INFO_IN_STRUCT proc_info_in_ = {};
  AIBCWRAPPER_GET_PROC_INFO_OUT_STRUCT proc_info_out_ = {};
  AIBCWRAPPER_PROC_IN_STRUCT proc_in_ = {};
  AIBCWRAPPER_PROC_OUT_STRUCT proc_out_ = {};

  // check
  volatile MBOOL init_;
  std::mutex lock_;
  std::condition_variable cv_;
};  // class Model
};  // namespace aicapture
};  // namespace NSCam
#endif  // FEATURE_AICAPTURE_MODULE_76_MODEL_INCLUDE_MODEL_H_
