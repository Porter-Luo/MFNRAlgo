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

// define
#define LOG_TAG "AinrCtrler"

// header
// mtkcam-interfaces
#include <mtkcam-interfaces/utils/std/Format.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>

// mtkcam-core
#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>
#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>

#include <BasicModule/auto/isp/isp_db_Type.h>

#include <memory>
#include <utility>
#include <vector>

#include "./aicap_idx_struct_ext.h"
#include "./log.h"

#include "include/AinrCtrler.h"

using RequestPtr = NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr;
using RequestCallbackPtr =
    NSCam::NSPipelinePlugin::MultiFramePlugin::RequestCallback::Ptr;
using mcam::IImageBuffer;

// ODT
using CaptureOdtUtil =
    NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;

// NDD
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;

#define NDD_RAW_IN_STAGE AIStage_RAW_PRE_BPC
#define NDD_RAW_IN_MODULE NSCam::TuningUtils::eModule::kIMGI_T1

namespace NSCam {
namespace aicapture {

AinrCtrler::AinrCtrler(const struct AinrCtrler::Config& cfg)
  : cfg_(cfg)
  , real_iso_(-1)
  , real_shutter_(-1)
  , frame_cnt_(cfg.frame_cnt)
  , enable_(0)
  , output_mode_(-1)
  , output_fmt_(eImgFmt_BAYER16_UNPAK)
  , process_frame_cnt_(-1)
  , prepared_frame_cnt_(0)
  , iso_low_th_(-1)
  , iso_high_th_(-1)
  , unique_key_(cfg.unique_key) {
  input_cb_.cbNextCapture = [this]() {
    for (int i = 0; i < reqs_.size(); i++) {
      auto req = reqs_[i];
      if (req->mRequestIndex == req->mRequestCount - 1) {
        cbs_[i]->onNextCapture(req);
        ainrLogD("trigger next capture idx:%d", req->mRequestIndex);
      }
    }
  };

  input_cb_.cbReleaseBuf = [this]() {
    #define RELEASE_BUF(v)        \
    {                             \
      if (v) {                    \
        v->release();             \
      }                           \
    }

    ainrLogD("release %zu buffer", reqs_.size());
    for (int i = 0; i < reqs_.size(); i++) {
      auto req = reqs_[i];
      RELEASE_BUF(req->mIBufferFull);
      RELEASE_BUF(req->mIBufferFullFovYUV);
      RELEASE_BUF(req->mOBufferFull);
      RELEASE_BUF(req->mIMetadataApp);
      RELEASE_BUF(req->mIMetadataHal);
      RELEASE_BUF(req->mIMetadataDynamic);
      RELEASE_BUF(req->mOMetadataApp);
      RELEASE_BUF(req->mOMetadataHal);
    }
  };
}

std::shared_ptr<AinrCtrler>
AinrCtrler::create(const struct AinrCtrler::Config& cfg) {
  std::shared_ptr<AinrCtrler> ctrler = std::make_shared<AinrCtrler>(cfg);

  if (ctrler == nullptr) {
    ainrLogF("fail to create AinrCtrler");
  }

  return ctrler;
}

void AinrCtrler::determine() {
  if (cfg_.flash == MTRUE) {
    ainrLogD("not support AINR with flash");
    enable_ = MFALSE;
    return;
  }

  tuning_provider_ = std::make_shared<CaptureTuningProvider>(sensor_id());
  auto feature = AIFeature_AINR;
  auto tuning =
      tuning_provider_->query<isp_aiispev_Param>(feature, AIStage_BSSYUV_PRE);
  if (tuning == nullptr) {
    ainrLogF("cannot get tuning");
  }

  iso_low_th_ = tuning->AIISP_Part1_Start;
  iso_high_th_ = tuning->AIISP_Part1_End;

  #define BUILD_EV_TYPES(IDX)                              \
  {                                                        \
      auto type = static_cast<enum ExpType>(tuning->IDX);  \
      switch (type) {                                      \
          case kSSE:                                       \
          case kSE:                                        \
          case kNE:                                        \
          case kLE:                                        \
              exp_type_seq_.push_back(tuning->IDX);        \
              break;                                       \
          case kBypass:                                    \
          default:                                         \
              break;                                       \
      }                                                    \
  }

  BUILD_EV_TYPES(AIISP_EV_Sel_Seq0);
  BUILD_EV_TYPES(AIISP_EV_Sel_Seq1);
  BUILD_EV_TYPES(AIISP_EV_Sel_Seq2);
  BUILD_EV_TYPES(AIISP_EV_Sel_Seq3);
  BUILD_EV_TYPES(AIISP_EV_Sel_Seq4);
  BUILD_EV_TYPES(AIISP_EV_Sel_Seq5);
  BUILD_EV_TYPES(AIISP_EV_Sel_Seq6);
  BUILD_EV_TYPES(AIISP_EV_Sel_Seq7);

  frame_cnt_ = exp_type_seq_.size();

  if (cfg_.preview_iso >= iso_low_th_ &&
      cfg_.preview_iso <= iso_high_th_) {
    enable_ = MTRUE;
  } else {
    enable_ = MFALSE;
  }

  // force mode
  MINT32 force = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.ainr.enable", -1);

  if (iso_low_th_ == 0 && iso_high_th_ == 0) {
    enable_ = MFALSE;
    ainrLogD("ISO threshold is 0, force off");
  } else if (force >= 0) {
    enable_ = ((force > 0) ? MTRUE : MFALSE);
    ainrLogD("force enable = %u", enable_);
  } else if (cfg_.is_force) {
    enable_ = MTRUE;
  }

  ainrLogD("en:%d, prev_iso:%d low_th:%d, high_th:%d, frame_cnt:%d",
          enable_, cfg_.preview_iso, iso_low_th_, iso_high_th_, frame_cnt_);
}

MBOOL AinrCtrler::prepare(RequestPtr req, RequestCallbackPtr cb) {
#define ACQUIRE_META(V, TYPE)            \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquire();            \
  } else {                               \
    ainrLogF("cannot acquire metadata"); \
  }                                      \
}

#define ACQUIRE_BUF(V, TYPE)             \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquire();            \
  } else {                               \
    ainrLogF("cannot acquire buffer");   \
  }                                      \
}

#define ACQUIRE_BUF_MULTI(V, TYPE)       \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquireMulti();       \
  } else {                               \
    ainrLogF("cannot acquire buffer");   \
  }                                      \
}

#define TRY_ACQUIRE_BUF(V, TYPE)         \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquire();            \
  }                                      \
}

#define TRY_ACQUIRE_META(V, TYPE)        \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquire();            \
  }                                      \
}

  IImageBuffer *raw_buf_in = nullptr;
  IImageBuffer *mono_buf_in = nullptr;
  IImageBuffer *yuv_buf_in = nullptr;
  IImageBuffer *raw_buf_out = nullptr;
  IMetadata *app_meta_in = nullptr;
  IMetadata *hal_meta_in = nullptr;
  IMetadata *dynamic_meta_in = nullptr;
  IMetadata *app_meta_out = nullptr;
  IMetadata *hal_meta_out = nullptr;

  if (is_rgbw()) {
    std::vector<mcam::IImageBuffer*> multiBuffers;
    ACQUIRE_BUF_MULTI(multiBuffers, mIBufferFull);
    if (multiBuffers.size() < 2) {
      ainrLogF("Get less than 2 buffers after ACQUIRE_BUF_MULTI");
    } else {
      raw_buf_in = multiBuffers[0];
      mono_buf_in = multiBuffers[1];
    }
  } else {
    ACQUIRE_BUF(raw_buf_in, mIBufferFull);
  }
  TRY_ACQUIRE_BUF(yuv_buf_in,  mIBufferFullFovYUV);
  TRY_ACQUIRE_BUF(raw_buf_out, mOBufferFull);

  ACQUIRE_META(app_meta_in,  mIMetadataApp);
  ACQUIRE_META(hal_meta_in,  mIMetadataHal);
  ACQUIRE_META(dynamic_meta_in, mIMetadataDynamic);
  TRY_ACQUIRE_META(app_meta_out,  mOMetadataApp);
  TRY_ACQUIRE_META(hal_meta_out,  mOMetadataHal);

  if (core_ == nullptr) {
    core_ = ICore::create();
    ICore::Config cfg = {
      .algo = ICore::Algo::kAinr,
      .unique_key = unique_key_,
      .capture_frame_cnt = frame_cnt_,
      .frame_cnt = process_frame_cnt(),
      .bayer_order = raw_buf_in->getColorArrangement(),
      .raw_size = raw_buf_in->getImgSize(),
      .sensor_id = cfg_.sensor_id,
      .is_rgbw = cfg_.is_rgbw,
      .is_ufbc = cfg_.is_ufbc,
      .output_mode = output_mode_,
      .hal_meta_out = hal_meta_out,
      .raw_out = raw_buf_out,
    };

    if (yuv_buf_in) {
      cfg.yuv_size = yuv_buf_in->getImgSize();
    }

    core_->init(cfg);
  }

  struct ICore::Pack pack = {
    .raw = raw_buf_in,
    .mono = mono_buf_in,
    .yuv = yuv_buf_in,
    .app_meta_in = app_meta_in,
    .hal_meta_in = hal_meta_in,
    .dynamic_meta_in = dynamic_meta_in,
    .app_meta_out = app_meta_out,
    .hal_meta_out = hal_meta_out,
    .idx = req->mRequestIndex,
    .bss_idx = req->mRequestBSSIndex,
  };

  nddOdtRawIn(raw_buf_in, hal_meta_in);
  // TODO(Peter): Check if mono buffer can also use nddOdtRawIn
  // nddOdtRawIn(mono_buf_in, hal_meta_in);

  if (prepared_frame_cnt_ < process_frame_cnt_) {
    core_->prepare(pack);
    prepared_frame_cnt_++;
  }

  reqs_.push_back(req);
  cbs_.push_back(cb);

  return MTRUE;
}

// TODO(MTK) check this
MBOOL AinrCtrler::process() {
  auto fu = std::async(std::launch::async, [this]() mutable {
    auto r = core_->process(input_cb_);
    return r;
  });

  future_ = std::shared_future<MBOOL>(std::move(fu));

  return true;
}

// TODO(MTK) check this
MBOOL AinrCtrler::wait() {
  MBOOL ret = MTRUE;

  if (future_.valid()) {
    future_.wait();
  } else {
    ret = MFALSE;
  }

  return ret;
}

void AinrCtrler::onComplete() {
  // Call onComplete
  auto cb = cbs_.back();

  for (int i = 0; i < reqs_.size(); i++) {
    auto req = reqs_[i];
    cb->onCompleted(req, true);
  }
}

void AinrCtrler::updateStrategy(IMetadata* hal_meta, IMetadata* app_meta) {
  if (tuning_provider_ == nullptr) {
    tuning_provider_ = std::make_shared<CaptureTuningProvider>(sensor_id());
  }

  auto tuning = tuning_provider_->query<isp_aiispisoapupart1_Param>(
          hal_meta, AIStage_BSSYUV_PRE, MFALSE, app_meta);

  // update output fmt
  output_mode_ = tuning->AIISP_APU_Part1_SW_Flow_Demux;

  // TODO(MTK) change to -1
  MINT32 force_mode = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.aicapture.output.mode", -1);
  if (force_mode >= 0) {
    output_mode_ = force_mode;
  }

  if (output_mode_ == kOutputNNLowBit) {
    output_fmt_ = eImgFmt_BAYER14_UNPAK;
  } else if (output_mode_ == kOutputNNHighBit) {
    output_fmt_ = eImgFmt_BAYER16_UNPAK;
  } else {
    ainrLogE("wrong output mode:%d", output_mode_);
  }

  // 2. update process frame count, if 0 not drop frame
  process_frame_cnt_ = tuning->AIISP_APU_Part1_InputFrameNo;
  if (process_frame_cnt_ == 0) {
    process_frame_cnt_ = frame_cnt_;
  }

  ICore::odtReadBack(process_frame_cnt_, l_frame_idx_odt_, sensor_id());

  MINT32 force_frame_cnt = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.aicapture.framecnt", -1);
  if (force_frame_cnt > 0) {
    process_frame_cnt_ = force_frame_cnt;
  }

  // only support drop into 1/3/6 frame so far
  if ((process_frame_cnt_ > frame_cnt_) ||
      ((process_frame_cnt_ != 1) &&
       (process_frame_cnt_ != 3) &&
       (process_frame_cnt_ != 6))) {
    ainrLogE("error cfg: frame_cnt_:%d process_frame_cnt_:%d",
            frame_cnt_, process_frame_cnt_);
    process_frame_cnt_ = frame_cnt_;
  }

  ainrLogD("output_fmt:%s, process_frame_cnt:%d, force_frame_cnt:%d",
          NSCam::Utils::Format::queryImageFormatName(output_fmt_).c_str(),
          process_frame_cnt_, force_frame_cnt);
}

void AinrCtrler::nddOdtRawIn(
    IImageBuffer* raw_buf_in,
    IMetadata* hal_meta_in) {
  if (!raw_buf_in) {
    return;
  }

  auto odt = std::make_shared<CaptureOdtUtil>(sensor_id());
  if (odt->is_enable()) {
    if (l_frame_idx_odt_.size() > 0) {
      auto idx = l_frame_idx_odt_.front();
      l_frame_idx_odt_.pop_front();

      if (!odt->readImage(
            raw_buf_in, NDD_RAW_IN_MODULE, NDD_RAW_IN_STAGE, idx)) {
        ainrLogE("cannot read raw in buffer (idx:%d)", idx);
      }
    }
  }

  DumpData data(NDD_RAW_IN_MODULE, NDD_RAW_IN_STAGE, cfg_.sensor_id);
  CaptureNddProvider::dump(LOG_TAG, *hal_meta_in, raw_buf_in, data);
}

AinrCtrler::~AinrCtrler() {
  ainrLogD("%s", __func__);
}

};  // namespace aicapture
};  // namespace NSCam
