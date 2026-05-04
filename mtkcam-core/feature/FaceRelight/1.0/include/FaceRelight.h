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
#ifndef FEATURE_FACERELIGHT_1_0_INCLUDE_FACERELIGHT_H_
#define FEATURE_FACERELIGHT_1_0_INCLUDE_FACERELIGHT_H_

#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>

#include <mtkcam-core/feature/FaceRelight/IFaceRelight.h>
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>

#include <BasicModule/auto/isp/isp_db_Type.h>

#include "MTKFRCore.h"

#include <condition_variable>
#include <memory>
#include <atomic>
#include <vector>
#include <future>

namespace NSCam {
namespace FR {

class FaceRelight : public IFaceRelight {
 public:
  using CaptureTuningProvider =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;

 public:
  void init(const IFaceRelight::Config& cfg);
  void setWorkingMem(
          const std::vector<std::shared_ptr<mcam::IImageBuffer>>& reuse);
  void queryWorkingMem(std::vector<MUINT32>& wm_size);
  void skinMapCalculate(const IFaceRelight::skinMapCalculatePack& pack);
  void waitSkinMapCalculation();
  void relight(const IFaceRelight::relightPack& pack);
  MBOOL isSkinMapCalCalled();
  MBOOL isWorkingMemSet();
  MBOOL isInited();
  inline MINT32 timestamp() {return timestamp_;}
  inline MSize lsm_yuv_size() {return lsm_yuv_size_;}
  inline MSize full_yuv_size() {return cfg_.input_yuv_size;}

 private:
  void set3AInfo(const IMetadata *meta);
  void odtReadBack();

 public:
  FaceRelight(std::shared_ptr<MtkCameraFaceMetadata> face_data,
          std::shared_ptr<isp_frnvramgroup_Param> tuning);
  FaceRelight();
  ~FaceRelight();

 private:
  std::atomic<MBOOL> is_init = MFALSE;
  std::atomic<MBOOL> is_buf_set = MFALSE;
  std::atomic<MBOOL> is_skin_cal_called = MFALSE;
  MINT32 timestamp_ = 0;
  IFaceRelight::Config cfg_ = {};
  std::unique_ptr<MTKFRCore, std::function<void(MTKFRCore*)>> processor_;

  FRCORE_MAIN_GEN_SKIN_MAP_IN_STRUCT skin_map_process_in_ = {};

  // for async skinMapCalculate
  std::mutex lock_;
  std::atomic<MBOOL> is_skin_cal_done = MFALSE;
  std::condition_variable skin_cal_cv_;

  FRCORE_GET_WORK_BUF_INFO_OUT_STRUCT wm_info_ = {};  // query from processor_
  FRCORE_SET_WORK_BUF_INFO_IN_STRUCT wm_ = {};  // to set into processor_

  std::vector<std::shared_ptr<mcam::IImageBuffer>> wm_dma_;
  // TODO(MTK) if non-ion, use malloc instead of IImageBuffer
  std::vector<std::unique_ptr<char>> wm_cpu_;

  std::unique_ptr<FRCORE_AWB_INFO_T> awb_info_;
  std::unique_ptr<FRCORE_AAHO_RAW_DATA> aaho_;

  NSCam::TuningUtils::NddData ndd_data_ = {};
  std::shared_ptr<isp_frnvramgroup_Param> tuning_;
  const MSize lsm_yuv_size_ = MSize(800, 600);

  std::shared_ptr<MtkCameraFaceMetadata> face_data_;

  FRCORE_INIT_IN_STRUCT fr_in_ = {};
};  // class FaceRelight

};  // namespace FR
};  // namespace NSCam

#endif  // FEATURE_FACERELIGHT_1_0_INCLUDE_FACERELIGHT_H_
