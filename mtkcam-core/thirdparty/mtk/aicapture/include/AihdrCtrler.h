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

#ifndef THIRDPARTY_MTK_AICAPTURE_INCLUDE_AIHDRCTRLER_H_
#define THIRDPARTY_MTK_AICAPTURE_INCLUDE_AIHDRCTRLER_H_

// mtkcam-core
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>
#include <mtkcam-core/feature/FaceRelight/IFaceRelight.h>

// mtkcam-interfaces
#include <mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h>
#include <mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h>
#include <mtkcam-interfaces/def/common.h>

#include <list>
#include <memory>
#include <future>
#include <vector>

#include "ICore.h"
#include "./type.h"

namespace NSCam {
namespace aicapture {

class AihdrCtrler {
 public:
  using RequestPtr = NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr;
  using RequestCallbackPtr =
    NSCam::NSPipelinePlugin::MultiFramePlugin::RequestCallback::Ptr;
  using CaptureTuningProvider =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;

 public:
  struct Config {
    MINT32 preview_iso;
    MINT32 preview_shutter;
    MINT32 unique_key;
    MINT32 frame_cnt = -1;
    MSize sensor_size;
    MINT32 sensor_id;
    MBOOL flash;
    MBOOL is_rgbw;
  };

 public:
  static std::shared_ptr<AihdrCtrler> create(const Config& cfg);

  // Determine if enable shot by preview ISO
  void determine();

  // Determine
  // 1. Output bits mode
  // 2. How many frame for AIHDR processing
  void updateStrategy(IMetadata* meta);

  // Check if enable face relight
  void handleFR(IMetadata* meta);

  // Update metadata
  MVOID updateEvBssToMeta(const int frame_idx, IMetadata* hal_meta_in);

  MBOOL prepare(RequestPtr req, RequestCallbackPtr cb);
  MBOOL process();
  MBOOL wait();

 public:
  void onComplete();

 public:  // accessor
  inline MINT32 frame_cnt() {return frame_cnt_;}
  inline MINT32 output_fmt() {return output_fmt_;}
  inline MINT32 process_frame_cnt() {return process_frame_cnt_;}
  inline MBOOL enable() {return enable_;}
  inline MINT32 unique_key() {return unique_key_;}
  inline MINT32 sensor_id() {return cfg_.sensor_id;}
  inline MBOOL is_rgbw() {return cfg_.is_rgbw;}

 public:
  explicit AihdrCtrler(const struct Config& cfg);
  ~AihdrCtrler();

 private:
  MVOID determineDropPolicy();
  void nddOdtRawIn(
      mcam::IImageBuffer* raw_buf_in,
      IMetadata* hal_meta_in,
      const MINT32& frame_idx);

 private:
  Config cfg_;

  MINT32 unique_key_;

  MINT32 real_iso_;
  MINT32 real_shutter_;

  // from determine
  MINT32 frame_cnt_;
  MINT32 enable_;
  MINT32 iso_low_th_;
  MINT32 iso_high_th_;
  std::vector<MINT32> exp_type_seq_;
  std::vector<MBOOL> flash_off_;

  // from updateStrategy
  MINT32 output_fmt_;
  MINT32 process_frame_cnt_;

  // for processing
  std::vector<RequestPtr> reqs_;
  std::vector<RequestCallbackPtr> cbs_;

  // for ODT
  std::list<MINT32> l_frame_idx_odt_;

  std::shared_ptr<CaptureTuningProvider> tuning_provider_;

  std::shared_ptr<ICore> core_;

 private:
  std::shared_future<MBOOL> future_;

  ICore::Callback input_cb_;

  std::vector<MUINT32> drop_index_;

  std::shared_ptr<NSCam::FR::IFaceRelight> fr_processor_;
};  // class AihdrCtrler
};  // namespace aicapture
};  // namespace NSCam

#endif  // THIRDPARTY_MTK_AICAPTURE_INCLUDE_AIHDRCTRLER_H_
