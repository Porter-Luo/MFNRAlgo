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
#ifndef FEATURE_AICAPTURE_MODULE_70_TUNING_INCLUDE_TUNING_H_
#define FEATURE_AICAPTURE_MODULE_70_TUNING_INCLUDE_TUNING_H_

#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>

#include <memory>

#include "ITuning.h"

namespace NSCam {
namespace aicapture {
class Tuning : public ITuning {
 public:
  explicit Tuning(const InitParam& init_param);
  ~Tuning();

 public:
  void prepareTuning(const PreparePack& param);

  void getAIBCInitTuning(AIBCWRAPPER_INIT_IN_STRUCT& dst);
  void getAIBCProcTuning(AIBCWRAPPER_PROC_IN_STRUCT& dst);
  void getAIBCUnpackTuning(
      AIBCWRAPPER_CONFIG_UNPACK_BAYER_IN_STRUCT& dst);
  void getBlurTuning(BLUR_IN_STRUCT& dst);
  void getDRCTuning(DRCISPInfo& dst);
  void getHomoTuning(HG_PROC1_IN_STRUCT& dst);
  void getMSTMTuning(MSTMDBInfo& dst);
  void getSWMETuning(IMFBLL_SET_PROC_INFO_STRUCT& dst);

 public:  // accessor
  bool bpc_en() { return (bpc_en_ > 0); }
  uint32_t ob() { return ob_; }

 private:
  void prepareTuning_AIHDR(const PreparePack& param);
  void prepareTuning_AINR(const PreparePack& param);
  void prepareTuning_AIS1(const PreparePack& param);
  void prepareTuning_AIS2(const PreparePack& param);

  void prepareTuning_AIISP(const PreparePack& param);
  void prepareTuning_AIS2AIISP(const PreparePack& param);
  void prepareTuning_DRC(const PreparePack& param);
  void prepareTuning_MSTM(const PreparePack& param);
  void prepareTuning_SWME(const PreparePack& param);

 private:
  InitParam init_param_;
  std::shared_ptr<CaptureTuningProvider> tuning_provider_;

  bool bpc_en_;
  uint32_t ob_;
};  // class Tuning
};  // namespace aicapture
};  // namespace NSCam

#endif  // FEATURE_AICAPTURE_MODULE_70_TUNING_INCLUDE_TUNING_H_
