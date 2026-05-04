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
#define LOG_TAG "AihdrCtrler"

// header
// mtkcam-interfaces
#include <mtkcam-interfaces/utils/hw/IBssContainer.h>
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
#include <string>
#include <algorithm>
#include <vector>

#include "./mtk_sub_feature_type.h"
#include "./aicap_idx_struct_ext.h"
#include "./log.h"

#include "include/AihdrCtrler.h"

using RequestPtr = NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr;
using RequestCallbackPtr =
    NSCam::NSPipelinePlugin::MultiFramePlugin::RequestCallback::Ptr;
using mcam::IImageBuffer;
using NSCam::IBssContainer;

// ODT
using CaptureOdtUtil =
    NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;

// NDD
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;

using NSCam::FR::IFaceRelight;

#define NDD_RAW_IN_STAGE AIStage_RAW_PRE_BPC
#define NDD_RAW_IN_MODULE NSCam::TuningUtils::eModule::kIMGI_T1

namespace NSCam {
namespace aicapture {

AihdrCtrler::AihdrCtrler(const struct AihdrCtrler::Config& cfg)
  : cfg_(cfg)
  , real_iso_(-1)
  , real_shutter_(-1)
  , frame_cnt_(cfg.frame_cnt)
  , enable_(0)
  , output_fmt_(eImgFmt_BAYER16_UNPAK)
  , process_frame_cnt_(-1)
  , iso_low_th_(-1)
  , iso_high_th_(-1)
  , unique_key_(cfg.unique_key) {
// TODO(MTK) check this
#if 1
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
    auto cb = cbs_.back();
    auto main_frame_idx = core_->queryMainFrameIndex();

    for (auto&& req : reqs_) {
      if (req->mRequestIndex == main_frame_idx) {
        ainrLogD("main frame idx = %d", main_frame_idx);
        cb->onConfigMainFrame(req);
      }
    }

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
#else
  input_cb_.cbNextCapture = [this]() {
    ainrLogW("dummy cbNextCapture");
  };

  input_cb_.cbReleaseBuf = [this]() {
    ainrLogW("dummy cbNextCapture");
  };

#endif
}

std::shared_ptr<AihdrCtrler>
AihdrCtrler::create(const struct AihdrCtrler::Config& cfg) {
  std::shared_ptr<AihdrCtrler> ctrler = std::make_shared<AihdrCtrler>(cfg);

  if (ctrler == nullptr) {
    ainrLogF("fail to create AihdrCtrler");
  }

  return ctrler;
}

void AihdrCtrler::determine() {
  tuning_provider_ = std::make_shared<CaptureTuningProvider>(sensor_id());
  auto flash = ((cfg_.flash > 0) ?
          NSIspTuning::EFlash_MainFlash :
          NSIspTuning::EFlash_No);
  auto tuning =
      tuning_provider_->query<isp_aiispev_Param>(
          AIFeature_AIHDR, AIStage_BSSYUV_PRE, flash);
  if (tuning == nullptr) {
    ainrLogF("cannot get tuning");
  }

  iso_low_th_ = tuning->AIISP_Part1_Start;
  iso_high_th_ = tuning->AIISP_Part1_End;

  #define BUILD_EV_TYPES(IDX)                              \
  {                                                        \
      MUINT32 type = tuning->IDX;                          \
      if (type & kFlashOff) {                              \
        flash_off_.push_back(MTRUE);                       \
        type -= kFlashOff;                                 \
      } else {                                             \
        flash_off_.push_back(MFALSE);                      \
      }                                                    \
      switch (type) {                                      \
          case kSSE:                                       \
          case kSE:                                        \
          case kNE:                                        \
          case kLE:                                        \
              exp_type_seq_.push_back(type);               \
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

  // If fail to query AIHDR tuning, ATMS would give AINR tuning param
  // and make AIHDR shot fail. Disable AIHDR if fail to query tuning.
  if (frame_cnt_ == 6) {
    ainrLogE("Fail to query AIHDR tuning... Disable AIHDR");
    enable_ = MFALSE;
  }

  // force mode, default off so far
  MINT32 force = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.aihdr.enable", -1);

  if (iso_low_th_ == 0 && iso_high_th_ == 0) {
    enable_ = MFALSE;
    ainrLogD("ISO threshold is 0, force off");
  } else if (force >= 0) {
    enable_ = ((force > 0) ? MTRUE : MFALSE);
    ainrLogD("force enable = %u", enable_);
  }

  ainrLogD("en:%d prev_iso:%d low_th:%d high_th:%d, frame_cnt:%d flash:%u",
           enable_, cfg_.preview_iso, iso_low_th_,
           iso_high_th_, frame_cnt_, cfg_.flash);
}

MBOOL AihdrCtrler::prepare(RequestPtr req, RequestCallbackPtr cb) {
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
  ACQUIRE_BUF(yuv_buf_in, mIBufferFullFovYUV);
  TRY_ACQUIRE_BUF(raw_buf_out, mOBufferFull);

  ACQUIRE_META(app_meta_in,  mIMetadataApp);
  ACQUIRE_META(hal_meta_in,  mIMetadataHal);
  ACQUIRE_META(dynamic_meta_in, mIMetadataDynamic);
  TRY_ACQUIRE_META(app_meta_out, mOMetadataApp);
  TRY_ACQUIRE_META(hal_meta_out, mOMetadataHal);

  if (core_ == nullptr) {
    determineDropPolicy();

    MUINT32 algo = (ICore::Algo::kAihdr|ICore::Algo::kDRC);
    MINT64 sub_feature = 0;
    if (IMetadata::getEntry<MINT64>(
        hal_meta_in, MTK_FEATURE_CAPTURE_SUB, sub_feature)) {
      if (sub_feature & NSPipelinePlugin::MTK_SUB_FEATURE_NE) {
        algo |= ICore::Algo::kNE;
      } else {
        algo |= ICore::Algo::kSE;
      }
    } else {
      algo |= ICore::Algo::kSE;
    }

    if (fr_processor_) {
      algo |= ICore::Algo::kFR;
    }

    core_ = ICore::create();
    ICore::Config cfg = {
      .algo = algo,
      .unique_key = unique_key_,
      .capture_frame_cnt = frame_cnt_,
      .frame_cnt = process_frame_cnt(),
      .bayer_order = raw_buf_in->getColorArrangement(),
      .raw_size = raw_buf_in->getImgSize(),
      .sensor_id = cfg_.sensor_id,
      .flash = cfg_.flash,
      .is_rgbw = cfg_.is_rgbw,
      .hal_meta_out = hal_meta_out,
      .raw_out = raw_buf_out,
      .fr_processor = fr_processor_,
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

  nddOdtRawIn(raw_buf_in, hal_meta_in, req->mRequestBSSIndex);
  // TODO(Peter): Not sure mono buffer can also use nddOdtRawIn
  // nddOdtRawIn(mono_buf_in, hal_meta_in, req->mRequestBSSIndex);

  // if mRequestIndex != drop_index_, prepare it
  auto find = std::find(drop_index_.begin(),
          drop_index_.end(), req->mRequestIndex);
  if (find == drop_index_.end()) {
    core_->prepare(pack);
  }

  reqs_.push_back(req);
  cbs_.push_back(cb);

  return MTRUE;
}

// TODO(MTK) check this
MBOOL AihdrCtrler::process() {
  auto fu = std::async(std::launch::async, [this]() mutable {
    auto r = core_->process(input_cb_);
    return r;
  });

  future_ = std::shared_future<MBOOL>(std::move(fu));

  return true;
}

// TODO(MTK) check this
MBOOL AihdrCtrler::wait() {
  MBOOL ret = MTRUE;

  if (future_.valid()) {
    future_.wait();
  } else {
    ret = MFALSE;
  }

  return ret;
}

void AihdrCtrler::onComplete() {
  // Call onComplete
  auto cb = cbs_.back();

#if 0
  auto main_frame_idx = core_->queryMainFrameIndex();

  for (auto&& req : reqs_) {
    if (req->mRequestIndex == main_frame_idx) {
      ainrLogD("main frame idx = %d", main_frame_idx);
      cb->onConfigMainFrame(req);
    }
  }
#endif

  for (auto&& req : reqs_) {
    cb->onCompleted(req, true);
  }
}

void AihdrCtrler::updateStrategy(IMetadata* meta) {
  if (tuning_provider_ == nullptr) {
    tuning_provider_ = std::make_shared<CaptureTuningProvider>(sensor_id());
  }

  auto tuning = tuning_provider_->query<isp_aiispisoapupart1_Param>(
      meta, AIStage_BSSYUV_PRE);

  output_fmt_ = eImgFmt_BAYER16_UNPAK;

  // Update process frame count from DB, if 0 not drop frame
  process_frame_cnt_ = tuning->AIISP_APU_Part1_InputFrameNo;
  if (process_frame_cnt_ == 0) {
    process_frame_cnt_ = frame_cnt_;
  }

  ICore::odtReadBack(process_frame_cnt_, l_frame_idx_odt_, sensor_id());

  // Update process frame count from adb cmd
  MINT32 force_frame_cnt = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.aicapture.framecnt", -1);
  // we do not support 1 frame AIHDR so far
  if (force_frame_cnt > 0) {
    process_frame_cnt_ = force_frame_cnt;
  }

  // Final determine process_frame_cnt_
  if (cfg_.flash == MTRUE) {  // AI Flash
    // no support drop frame so far
    process_frame_cnt_ = frame_cnt_;
  } else {  // AIHDR
    // only support drop into 3/5/7 frame so far
    if ((process_frame_cnt_ > frame_cnt_) ||
        ((process_frame_cnt_ != 3) &&
         (process_frame_cnt_ != 5) &&
         (process_frame_cnt_ != 7))) {
      ainrLogE("error cfg: frame_cnt_:%d process_frame_cnt_:%d",
              frame_cnt_, process_frame_cnt_);
      process_frame_cnt_ = frame_cnt_;
    }
  }

  ainrLogD("output_fmt:%s, frame_cnt:%d "
          "process_frame_cnt:%d force_frame_cnt:%d",
          NSCam::Utils::Format::queryImageFormatName(output_fmt_).c_str(),
          frame_cnt_, process_frame_cnt_, force_frame_cnt);
}

AihdrCtrler::~AihdrCtrler() {
  ainrLogD("%s", __func__);
}

MVOID AihdrCtrler::determineDropPolicy() {
  if (frame_cnt_ == process_frame_cnt_) {
    ainrLogD("no need to drop");
    return;
  }

  if (l_frame_idx_odt_.size() > 0) {
    std::string log = "";
    log += "drop frame: ";
    for (int i = 0; i < frame_cnt_; ++i) {
      auto find = std::find(
          l_frame_idx_odt_.begin(), l_frame_idx_odt_.end(), i);
      if (find == l_frame_idx_odt_.end()) {
        drop_index_.push_back(i);
        log += std::to_string(i) + ", ";
      }
    }
    ainrLogD("%s", log.c_str());
    return;
  }

  // {SE, NE, SE, NE, SE, NE, LE} or {SE, NE, SE, NE, SE, NE}
  MINT32 bss_en_cnt = frame_cnt_ / 2;

  std::string log = "";
  // query bss score
  std::vector<std::pair<MINT64, MUINT32>> pairs;
  pairs.resize(bss_en_cnt);
  auto bss_reader = IBssContainer::createInstance(
          "AIHDR", IBssContainer::eBssContainer_Opt_Read);
  auto bss_data = bss_reader->queryLock(unique_key_);
  if (bss_data == nullptr) {
    ainrLogF("cannot get bss data key:%d", unique_key_);
    return;
  }
  for (auto i = 0; i < bss_en_cnt; ++i) {
    auto &pair = pairs[i];
    pair.first = bss_data->bssOutputData.final_score[i];
    pair.second = i;
    log += "bss req:" + std::to_string(pair.second) +
           " score:" + std::to_string(pair.first) + ", ";
  }
  bss_reader->queryUnlock(bss_data);

  // decide which to drop
  // If the scores are all eqaul, choose first frame as bss.
  std::sort(pairs.begin(), pairs.end(),
            [](const auto &in1, const auto &in2) -> bool {
              return (in1.first <= in2.first);
           });

  MUINT32 drop_group_cnt = (frame_cnt_ - process_frame_cnt_) / 2;
  log += "drop frame: ";
  for (auto i = 0; i < drop_group_cnt; i++) {
    auto idx = pairs[i].second;
    drop_index_.push_back(idx*2);
    drop_index_.push_back(idx*2+1);
    log += std::to_string(idx*2) + ", " +
           std::to_string(idx*2+1) + ", ";
  }

  ainrLogI("%s", log.c_str());
}

void AihdrCtrler::nddOdtRawIn(
    IImageBuffer* raw_buf_in,
    IMetadata* hal_meta_in,
    const MINT32& frame_idx) {
  if (!raw_buf_in) {
    return;
  }

  auto odt = std::make_shared<CaptureOdtUtil>(sensor_id());
  if (odt->is_enable()) {
    if (!odt->readImage(
          raw_buf_in, NDD_RAW_IN_MODULE, NDD_RAW_IN_STAGE, frame_idx)) {
      ainrLogE("cannot read raw in buffer (frame_idx:%d)", frame_idx);
    }
  }

  DumpData data(NDD_RAW_IN_MODULE, NDD_RAW_IN_STAGE, cfg_.sensor_id);
  CaptureNddProvider::dump(LOG_TAG, *hal_meta_in, raw_buf_in, data);
}

MVOID AihdrCtrler::updateEvBssToMeta(const int frame_idx,
        IMetadata* hal_meta_in) {
  if (frame_idx >= exp_type_seq_.size() || frame_idx < 0) {
    ainrLogF("invalid input ==> frame idx:%d, exp size:%zu",
            frame_idx, exp_type_seq_.size());
    return;
  }

  // set ev type
  MINT32 ev_type = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE;
  switch (exp_type_seq_[frame_idx]) {
    case kSE:
      ev_type = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT;
      break;
    case kNE:
      ev_type = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL;
      break;
    case kLE:
      ev_type = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_LONG;
      break;
    default:
      ainrLogF("not support ev type:%d", exp_type_seq_[frame_idx]);
      break;
  }
  IMetadata::setEntry<MINT32>(hal_meta_in,
          MTK_3A_FEATURE_AE_EXPOSURE_LEVEL, ev_type);

  if (cfg_.flash == MTRUE) {
    if (flash_off_[frame_idx] == MTRUE) {
      IMetadata::setEntry<MINT32>(hal_meta_in, MTK_3A_FLASH_FORCE_OFF, 1);
    } else {
      IMetadata::setEntry<MINT32>(hal_meta_in, MTK_3A_FLASH_FORCE_OFF, 0);
    }
  }

  // set bss
  IMetadata::setEntry<MINT32>(hal_meta_in,
          MTK_FEATURE_BSS_SELECTED_FRAME_COUNT, frame_cnt_);

  IMetadata::setEntry<MINT32>(hal_meta_in, MTK_FEATURE_BSS_FORCE_DROP_NUM, 0);

  IMetadata::setEntry<MBOOL>(hal_meta_in, MTK_FEATURE_BSS_REORDER, MFALSE);

  IMetadata::setEntry<MINT32>(hal_meta_in,
          MTK_FEATURE_BSS_PROCESS, MTK_FEATURE_BSS_AIHDR_LATE_DETERMINE);

  ainrLogD("idx:%d, ev_type:%d, bss late determine", frame_idx, ev_type);
}

void AihdrCtrler::handleFR(IMetadata* meta) {
  if (cfg_.flash > 0) {
    return;
  }

  // Check if enable for golden frame
  MBOOL is_golden = MFALSE;
  IMetadata::getEntry<MBOOL>(meta, MTK_FEATURE_BSS_ISGOLDEN, is_golden);
  if (is_golden == MFALSE) {
    return;
  }

  // check if FR enable
  IFaceRelight::Param param = {
    .hal_meta = meta,
    .sensor_id = sensor_id(),
  };
  auto fr_processor = IFaceRelight::createInstance(param);

  // set FR enable
  if (fr_processor) {
    if (fr_processor_) {
      ainrLogF("fr_processor_ is already exists");
    } else {
      fr_processor_ = fr_processor;
    }

    MINT64 value = 0;
    IMetadata::getEntry<MINT64>(meta, MTK_FEATURE_CAPTURE_SUB, value);

    value |= NSPipelinePlugin::MTK_SUB_FEATURE_AIFR;
    NSCam::IMetadata::setEntry<MINT64>(meta, MTK_FEATURE_CAPTURE_SUB, value);

    ainrLogD("enable FR");
  }
}

};  // namespace aicapture
};  // namespace NSCam
