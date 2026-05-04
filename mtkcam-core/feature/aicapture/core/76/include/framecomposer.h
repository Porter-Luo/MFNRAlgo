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

#ifndef FEATURE_AICAPTURE_CORE_76_INCLUDE_FRAMECOMPOSER_H_
#define FEATURE_AICAPTURE_CORE_76_INCLUDE_FRAMECOMPOSER_H_
#include <mtkcam-interfaces/utils/std/JobQueue.h>

#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>
#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>
#include <mtkcam-core/feature/FaceRelight/IFaceRelight.h>

#include <functional>
#include <future>
#include <memory>
#include <vector>

#include "ICore.h"
#include "IBuf.h"
#include "IIsp.h"
#include "IModel.h"
#include "IPostAlgo.h"
#include "ITuning.h"
#include "./type.h"

namespace NSCam {
namespace aicapture {

class FrameComposer {
 public:
  using CaptureOdtUtil =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;
  using CapturePerfCtrler =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CapturePerfCtrler;
  using IFaceRelight = NSCam::FR::IFaceRelight;

 public:
  struct MSTMParam {
    double imgsel_hdr_ratio;
    uint32_t iso_ne;
    uint32_t iso_se;
    int32_t bv;
    int32_t ae_comp;
  };

  struct Config {
    MUINT32 algo;
    MSize buf_size;
    MINT32 bayer_order;
    MINT32 sensor_id;
    MINT32 bss_frame_idx;
    MINT32 frame_cnt;
    MBOOL flash;
    MBOOL is_rgbw;
    MINT32 bss_ev_level;
    std::shared_ptr<ITuning> tuning_provider;
    std::shared_ptr<IIsp> isp_processor;
    std::shared_ptr<IFaceRelight> fr_processor;

    IMetadata* bss_app_meta_in;
    IMetadata* bss_hal_meta_in;
    IMetadata* bss_dynamic_meta_in;
    IMetadata* bss_app_meta_out;
    IMetadata* bss_hal_meta_out;
    mcam::IImageBuffer* out_buffer;

    MINT32 ob_offset[4];
    MINT32 dgn_gain[4];

    MSTMParam mstm_param;

    bool is_offline_awb;

    std::shared_ptr<JobQueue<void()>> minor_queue;
    std::shared_ptr<JobQueue<void()>> major_queue;
    std::shared_ptr<CaptureOdtUtil> odt;
    std::shared_ptr<CapturePerfCtrler> perf_ctrler;
  };

  explicit FrameComposer(const Config &cfg);

  void init();

 public:
  struct Input {
    mcam::IImageBuffer *buf;
    mcam::IImageBuffer *mono_buf;
    struct AeSetting ae_info;
    bool is_bss;
    MINT32 bss_stride;
    MINT32 ref_stride;
  };

  struct Pack {
    std::vector<Input> inputs;
    mcam::IImageBuffer *fr_yuv;
  };

  void preprocessMDLA(const Pack &pack);
  void process(const Pack &pack);
  void calToneMatrix(const struct AeSetting &dst,
      const struct AeSetting &src, std::vector<int> &matrix);

 private:
  void processMDLA(const Pack &pack);
  void processFaceRelight(const Pack &pack);
  void waitFaceRelight();
  void preparePostProc(const Pack &pack);
  void processPostProc(const Pack &pack);
  void preprocessLSC();
  void waitLSCPreprocess();
  void processOfflineAWB();

 private:
  MUINT32 algo_;
  MSize buf_size_;
  MINT32 bss_frame_idx_;
  MINT32 frame_cnt_;
  MINT32 bayer_order_;
  MINT32 sensor_id_;
  MBOOL flash_;
  MBOOL is_rgbw_;
  MINT32 bss_ev_level_;
  MSTMParam mstm_param_;
  bool is_offline_awb_;
  IModel::Pack model_pack_;

  IMetadata* bss_app_meta_in_;
  IMetadata* bss_hal_meta_in_;
  IMetadata* bss_dynamic_meta_in_;
  IMetadata* bss_app_meta_out_;
  IMetadata* bss_hal_meta_out_;
  mcam::IImageBuffer* out_buffer_;
  MINT32 ob_offset_[4];
  MINT32 dgn_gain_[4];

  std::shared_ptr<IModel> model_;
  std::shared_ptr<ITuning> tuning_provider_;

  std::shared_ptr<IIsp> isp_processor_;
  std::shared_ptr<IPostAlgo> post_algo_processor_;

  // FaceRelight
  std::shared_ptr<IFaceRelight> fr_processor_;
  std::future<void> fr_job_;

  std::unique_ptr<char[]> flash_info_;

  std::shared_ptr<JobQueue<void()>> minor_queue_;
  std::shared_ptr<JobQueue<void()>> major_queue_;
  JobQueue<void()>::JobHandle mdla_job_handle_;
  std::shared_ptr<CaptureOdtUtil> odt_;
  std::shared_ptr<CapturePerfCtrler> perf_ctrler_;
};  // class FrameComposer

};  // namespace aicapture
};  // namespace NSCam

#endif  // FEATURE_AICAPTURE_CORE_76_INCLUDE_FRAMECOMPOSER_H_
