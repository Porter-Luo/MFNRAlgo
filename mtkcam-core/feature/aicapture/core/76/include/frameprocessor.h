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

#ifndef FEATURE_AICAPTURE_CORE_76_INCLUDE_FRAMEPROCESSOR_H_
#define FEATURE_AICAPTURE_CORE_76_INCLUDE_FRAMEPROCESSOR_H_
#include <mtkcam-interfaces/utils/std/JobQueue.h>

#include <mtkcam-core/feature/featurePipe/ICaptureFeaturePipe.h>
#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>
#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>

#include <functional>
#include <future>
#include <memory>
#include <vector>
#include <string>
#include <utility>

#include "IBlur.h"
#include "IBuf.h"
#include "ICore.h"
#include "IFefm.h"
#include "IHomo.h"
#include "IIsp.h"
#include "IReusedBufMgr.h"
#include "ISwme.h"
#include "ITuning.h"
#include "IWarp.h"
#include "./type.h"

namespace NSCam {
namespace aicapture {

class FrameProcessor {
 public:
  using CaptureOdtUtil =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;
  using CapturePerfCtrler =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CapturePerfCtrler;
  typedef NSCam::NSCamFeature::NSFeaturePipe::NSCapture::FDInfoGroup
      FDInfoGroup;

 public:  /** CONSTRUCTOR */
  struct Config {
    MUINT32 algo;
    MINT32 frame_cnt;
    MINT32 frame_idx;
    MBOOL flash;
    MBOOL is_rgbw;
    mcam::IImageBuffer* raw;
    mcam::IImageBuffer* qbin_raw;
    mcam::IImageBuffer* mono;
    mcam::IImageBuffer* yuv;
    MSize me_yuv_size;
    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* dynamic_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;
    std::shared_ptr<IIsp> isp_processor;
    std::shared_ptr<IFefm> fefm_processor;
    std::shared_ptr<IWarp> warp_processor;
    std::shared_ptr<JobQueue<void()>> major_queue;
    std::shared_ptr<JobQueue<void()>> minor_queue;
    std::shared_ptr<IReusedBufMgr> wpeo_buf_pool;
    MINT32 unique_key;
    MINT32 sensor_id;
    MINT32 ev_level;
    std::shared_ptr<ITuning> tuning_provider;
    std::shared_ptr<CaptureOdtUtil> odt;
    std::shared_ptr<CapturePerfCtrler> perf_ctrler;
    MINT32 *ob_offset_odt;
    std::vector<std::pair<MINT32, struct AeSetting>> *ae_setting_odt;
    MINT32 bayer_order;
  };

  explicit FrameProcessor(const Config& cfg);
  virtual ~FrameProcessor() {}

 public:
  inline void setToneMatrix(std::vector<int> &ccm_matrix) {
      ccm_matrix_ = ccm_matrix;
  }

 public:
  inline MINT32 frame_idx() {return frame_idx_;}
  inline MINT32 frame_number() {return frame_number_;}
  inline const struct AeSetting& ae_setting() {return ae_setting_;}
  inline IMetadata* app_meta_in() {return app_meta_in_;}
  inline IMetadata* hal_meta_in() {return hal_meta_in_;}
  inline IMetadata* dynamic_meta_in() {return dynamic_meta_in_;}
  inline IMetadata* app_meta_out() {return app_meta_out_;}
  inline IMetadata* hal_meta_out() {return hal_meta_out_;}
  inline std::vector<int>* ccm_matrix() {return &ccm_matrix_;}
  inline const FDInfoGroup* fd_info() {return &fd_info_;}
  inline MBOOL need_r2y() {return yuv_ == nullptr;}

 protected:
  void odtHack();
  void doBpc(mcam::IImageBuffer* in,
             std::shared_ptr<IBuf>& buf);

 private:
  void parseMeta(const Config& cfg);

 protected:  /** MEMBER VARIABLE */
  // config
  MUINT32 algo_;
  MINT32 frame_cnt_;
  MINT32 frame_idx_;
  MINT32 frame_number_;
  MBOOL flash_;
  MINT32 flash_force_off_;

  mcam::IImageBuffer* raw_;
  MSize raw_size_;
  MSize me_yuv_size_;
  MUINT32 raw_stride_;

  mcam::IImageBuffer* qbin_raw_;

  mcam::IImageBuffer* mono_raw_;
  mcam::IImageBuffer* yuv_;

  IMetadata* app_meta_in_;
  IMetadata* hal_meta_in_;
  IMetadata* dynamic_meta_in_;
  IMetadata* app_meta_out_;
  IMetadata* hal_meta_out_;

  std::shared_ptr<IIsp> isp_processor_;

  std::shared_ptr<IFefm> fefm_processor_;
  MSize feo_size_;
  MSize fmo_size_;

  std::shared_ptr<IWarp> warp_processor_;

  std::shared_ptr<JobQueue<void()>> major_queue_;
  std::shared_ptr<JobQueue<void()>> minor_queue_;

  std::shared_ptr<ITuning> tuning_provider_;
  std::shared_ptr<IReusedBufMgr> wpeo_buf_pool_;
  std::shared_ptr<CaptureOdtUtil> odt_;
  std::shared_ptr<CapturePerfCtrler> perf_ctrler_;

  MINT32 unique_key_;

  MINT32 sensor_id_;

  struct AeSetting ae_setting_;
  FDInfoGroup fd_info_;

  std::vector<int> ccm_matrix_;

  MINT32 bayer_order_;
  std::shared_ptr<IBuf> bpc_raw_;
  std::shared_ptr<IBuf> bpc_mono_;
};  // class FrameProcessor


class BaseFrameProcessor : public FrameProcessor {
 public:  /** CONSTRUCTOR */
  explicit BaseFrameProcessor(const Config& cfg);
  ~BaseFrameProcessor() {}

 public:  /** FUNCTION */
  struct Pack {
    bool bpc_en = 0;
  };
  void process(const Pack& pack);

 private:
  void doR2YTnc();  // generate tnc_yuv & tnc_y8
  void doTnc();     // generate tnc_yuv & tnc_y8
  void doFe();

 public:  /** ACCESSOR */
  // would be bpc or not
  mcam::IImageBuffer* raw_buf_ptr();
  mcam::IImageBuffer* yuv_buf_ptr();
  mcam::IImageBuffer* mono_buf_ptr() {return mono_buf_ptr_;}
  inline std::shared_ptr<IBuf> tncs_buf() {return tncs_;}
  inline std::shared_ptr<IBuf> tnc_y8_buf() {return tnc_y8_;}
  inline std::shared_ptr<IBuf> feo_buf() {return feo_;}
  inline MINT32 dgn_gain() {return ae_setting_.dgn_gain;}
  inline void ob_offset(MINT32 in[4]) {
    for (auto i = 0; i < 4; ++i) {
      in[i] = ob_offset_[i];
    }
  }

 private:  /** MEMBER VARIABLE */
  MINT32 ob_offset_[4];

  // resource for pre-process
  std::shared_ptr<IBuf> nr_yuv_;
  std::shared_ptr<IBuf> tncs_;
  std::shared_ptr<IBuf> tnc_y8_;

 private:
  // resource for fefm
  std::shared_ptr<IBuf> feo_;
  IImageBuffer* raw_buf_ptr_;
  IImageBuffer* mono_buf_ptr_;
};  // class BaseFrameProcessor


class RefFrameProcessor : public FrameProcessor {
 public:  /** CONSTRUCTOR */
  explicit RefFrameProcessor(const Config& cfg);
  ~RefFrameProcessor() {}

 public:  /** FUNCTION */
  struct Pack {
    std::shared_ptr<IBuf> base_tncs;
    std::shared_ptr<IBuf> base_tnc_y8;
    std::shared_ptr<IBuf> base_feo;
    MINT32 bss_dgn_gain;
    MINT32 bss_ob_offset[4];
    const FDInfoGroup *bss_fd_info;
    IMetadata *bss_hal_meta_in;
    struct AeSetting bss_ae_info;
    bool bpc_en = 0;
  };
  void process(const Pack& pack);
  void wait();
  void waitWpeoBuf();

 private:
  void doR2YTnc(const Pack& pack);
  void doTnc(const Pack& pack);
  void doFeFm(const Pack& pack);
  void doMatching(const Pack& pack);

 private:
  void preparePreprocess();
  void createHomo();
  void prepareHomo();
  void createSwme();
  void prepareSwme();
  void prepareWarp();
  void prepareMonoWarp();
  void prepareBlur();

  struct BpcBlurWarpPack {
    std::shared_ptr<IBuf> bpc_out;
    std::shared_ptr<IBuf> warp_map;
    std::shared_ptr<IReusedBufMgr::Cookie> cookie;
    mcam::IImageBuffer* in;
    mcam::IImageBuffer* warp_out;
    bool bpc_en;
  };
  void doBpcBlurWarp(BpcBlurWarpPack& pack);

 public:  /** ACCESSOR */
  inline std::shared_ptr<IBuf> feo_buf() {return feo_;}
  inline mcam::IImageBuffer* raw_buf_ptr() {return wpeo_buf_;}
  inline mcam::IImageBuffer* mono_buf_ptr() {return mono_buf_;}
  inline const std::string& swme_version() {return swme_version_;}
  MINT32 wpeo_stride();

 private:  /** MEMBER VARIABLE */
  // resource for pre-process
  std::shared_ptr<IBuf> tnc_y8_;

  // resource for fefm
  std::shared_ptr<IBuf> feo_;
  std::shared_ptr<IBuf> fmo_base_;
  std::shared_ptr<IBuf> fmo_ref_;

 private:
  std::shared_ptr<IHomo> homo_processor_;

 private:
  // resource for swme
  std::shared_ptr<IBuf> swme_map_;
  std::shared_ptr<IBuf> swme_mono_map_;
  std::shared_ptr<ISwme> swme_processor_;

 private:
  // resource for warp
  std::vector<std::shared_ptr<IReusedBuf>> recycle_wpeo_;
  std::vector<std::shared_ptr<IReusedBuf>> recycle_mono_wpeo_;
  std::shared_ptr<IReusedBufMgr::Cookie> wpei_cookie_;
  std::shared_ptr<IReusedBufMgr::Cookie> wpei_mono_cookie_;
  std::shared_ptr<IBuf> wpeo_;
  std::shared_ptr<IBuf> wpeo_mono_;
  mcam::IImageBuffer* wpeo_buf_;
  mcam::IImageBuffer* mono_buf_;

 private:
  // resource for swme
  std::string swme_version_ = "";

 private:
  // resource for blur
  std::shared_ptr<IBlur> blur_processor_;

 private:
  std::future<void> job_;
  std::mutex wpeo_buf_lock_;
  std::condition_variable cv_;
};  // class RefFrameProcessor

};  // namespace aicapture
};  // namespace NSCam

#endif  // FEATURE_AICAPTURE_CORE_76_INCLUDE_FRAMEPROCESSOR_H_
