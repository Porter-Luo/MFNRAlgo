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
#define LOG_TAG "aicapture_core"

#include "include/frameprocessor.h"

#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>

#include <mtkcam-core/feature/featurePipe/ICaptureFeaturePipe.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "./log.h"

#define SUB_SAMPLE_SIZE 3
#define WPEO_ALIGN 16
#define TIMGI_ALIGN 32
#define WPEI_ALIGN 64
#define SWME_MAP_ALIGN 16
#define ALIGN(v, a) ((v + a - 1) & (~(a - 1)))

using NSCam::TuningUtils::scenariorecorder::DecisionType::DECISION_FEATURE;
using NSCam::TuningUtils::scenariorecorder::DecisionInput;
using mtk::hal3a::mtk_ae_exposure_setting;
using mtk::hal3a::mtk_hal3a_ae_info;

namespace NSCam {
namespace aicapture {
/******************************************************************************
 *
 ******************************************************************************/
static int32_t evLevel2ExpMode(const int32_t& ev_level) {
  // int32_t exp_mode = mtk::hal3a::kExpModeMax;
  int32_t exp_mode = mtk::hal3a::kExpModeNE;
  switch (ev_level) {
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT_SHORT:
      exp_mode = mtk::hal3a::kExpModeSSE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT:
      exp_mode = mtk::hal3a::kExpModeSE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_MEDIUM:
      exp_mode = mtk::hal3a::kExpModeME;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL:
      exp_mode = mtk::hal3a::kExpModeNE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_LONG:
      exp_mode = mtk::hal3a::kExpModeLE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_DUMMY:
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE:
    default:
      // TODO(MTK) should we assert here?
      break;
  }
  return exp_mode;
}

/******************************************************************************
 *
 ******************************************************************************/
FrameProcessor::FrameProcessor(const Config& cfg)
  : algo_(cfg.algo)
  , frame_cnt_(cfg.frame_cnt)
  , frame_idx_(cfg.frame_idx)
  , frame_number_(-1)
  , flash_(cfg.flash)
  , flash_force_off_(0)
  , raw_(cfg.raw)
  , raw_size_(cfg.raw->getImgSize())
  , me_yuv_size_(cfg.me_yuv_size)
  , raw_stride_(static_cast<MUINT32>(cfg.raw->getBufStridesInBytes(0)))
  , qbin_raw_(cfg.qbin_raw)
  , mono_raw_(cfg.mono)
  , yuv_(cfg.yuv)
  , app_meta_in_(cfg.app_meta_in)
  , hal_meta_in_(cfg.hal_meta_in)
  , dynamic_meta_in_(cfg.dynamic_meta_in)
  , app_meta_out_(cfg.app_meta_out)
  , hal_meta_out_(cfg.hal_meta_out)
  , isp_processor_(cfg.isp_processor)
  , fefm_processor_(cfg.fefm_processor)
  , feo_size_(fefm_processor_->feo_size())
  , fmo_size_(fefm_processor_->fmo_size())
  , warp_processor_(cfg.warp_processor)
  , major_queue_(cfg.major_queue)
  , minor_queue_(cfg.minor_queue)
  , unique_key_(cfg.unique_key)
  , sensor_id_(cfg.sensor_id)
  , tuning_provider_(cfg.tuning_provider)
  , perf_ctrler_(cfg.perf_ctrler)
  , wpeo_buf_pool_(cfg.wpeo_buf_pool)
  , odt_(cfg.odt)
  , bayer_order_(cfg.bayer_order) {
  parseMeta(cfg);

  // hack ae_setting_ when odt
  if (odt_->is_enable()) {
    for (auto && info : *cfg.ae_setting_odt) {
      if (info.first == frame_idx_) {
        ae_setting_ = info.second;
        ainrLogD("odt overwrite ae_setting, idx:%d", info.first);
      }
    }
  }
}

void FrameProcessor::parseMeta(const Config& cfg) {
  if (cfg.ev_level != MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE) {
    ae_setting_.ev_level = cfg.ev_level;
  } else {
    MINT32 ev_level = 0;
    if (IMetadata::getEntry<MINT32>(hal_meta_in_,
                MTK_3A_FEATURE_AE_EXPOSURE_LEVEL, ev_level)) {
      ae_setting_.ev_level = ev_level;
    } else {
      ainrLogF("Cannot parse ev_level");
    }
  }

  // parsing AE param
  IMetadata::Memory ae_info;
  if (IMetadata::getEntry<IMetadata::Memory>(hal_meta_in_,
              MTK_3A_AE_PERFRAME_RESULT, ae_info)) {
    if (ae_info.size() != sizeof(struct mtk_hal3a_ae_info)) {
      ainrLogF("ae_info info mismatch %zu,%zu",
              ae_info.size(), sizeof(struct mtk_hal3a_ae_info));
    }
    auto info =
        reinterpret_cast<const struct mtk_hal3a_ae_info*>(ae_info.array());
    ae_setting_.hdr_ratio = info->full_ratio;
    ae_setting_.lv = info->real_light_value_x10;
    ae_setting_.iso = info->ae_iso;

    auto const& exp_setting_table = info->ae_exp_table.table;
    auto const table_size =
        sizeof(exp_setting_table)/sizeof(mtk_ae_exposure_setting);
    int32_t valid_table_size = 0;
    for (int i = 0; i < table_size; ++i) {
      if (exp_setting_table[i].mode != 0)
        ++valid_table_size;
    }

    if (valid_table_size > 1) {
      auto target_exp_mode = evLevel2ExpMode(ae_setting_.ev_level);
      auto const& exp_setting = exp_setting_table[target_exp_mode];
        ae_setting_.exposure_time = exp_setting.exposure_ns;
        ae_setting_.sensor_gain = exp_setting.afe_gain;
        ae_setting_.dgn_gain = exp_setting.isp_gain;
    } else {
      ae_setting_.exposure_time = info->ae_exposure_time;
      ae_setting_.sensor_gain = info->ae_sensor_gain;
      ae_setting_.dgn_gain = info->ae_dgn_gain;
    }

  } else {
    ainrLogF("Cannot parse ae info");
  }

  MINT64 feature = 0;
  if (!IMetadata::getEntry<MINT64>(hal_meta_in_,
              MTK_TUNING_FEATURE_CAPTURE_HINT, feature)) {
    ainrLogF("Cannot parse feature");
  }

  IMetadata::Memory face_info;
  if (IMetadata::getEntry<IMetadata::Memory>(hal_meta_in_,
              MTK_FEATURE_CAPTURE_FACE_INFO, face_info)) {
    // check size
    if (face_info.size() != sizeof(FDInfoGroup)) {
      ainrLogF("face info mismatch %zu,%zu",
              face_info.size(), sizeof(FDInfoGroup));
    }
    auto ptr =
        reinterpret_cast<const FDInfoGroup*>(face_info.array());
    memcpy(&fd_info_, ptr, sizeof(FDInfoGroup));

    // sort fd with size
    if (fd_info_.fd_cnt > 1) {
      auto &fds = fd_info_.fd;
      std::sort(fds, fds + fd_info_.fd_cnt,
               [](const FDInfoGroup::FDInfo &in1,
                  const FDInfoGroup::FDInfo &in2) -> bool {
                 return ((in1.rect_in_tg.s.h * in1.rect_in_tg.s.w) >
                         (in2.rect_in_tg.s.h * in2.rect_in_tg.s.w));
               });
    }

    ainrLogD("frame_ts:%lld, fd_ts:%lld, fd_cnt:%u",
            fd_info_.frame_ts, fd_info_.fd_ts, fd_info_.fd_cnt);
    for (auto i = 0; i < fd_info_.fd_cnt; ++i) {
      auto &info = fd_info_.fd[i];
      ainrLogD("id:%d rec_tg:(%d,%d,%d,%d)"
              "rec_pipe:(%d,%d,%d,%d) pos:(%d,%d,%d)", i,
              info.rect_in_tg.p.x, info.rect_in_tg.p.y,
              info.rect_in_tg.s.w, info.rect_in_tg.s.h,
              info.rect_in_pipe.p.x, info.rect_in_pipe.p.y,
              info.rect_in_pipe.s.w, info.rect_in_pipe.s.h,
              info.pos_x, info.pos_y, info.pos_z);
    }
  }

  // parse frame number
  MINT32 frame_number = 0;
  if (IMetadata::getEntry<MINT32>(hal_meta_in_,
              MTK_PIPELINE_FRAME_NUMBER, frame_number)) {
    frame_number_ = frame_number;
  } else {
    ainrLogF("Cannot parse MTK_PIPELINE_FRAME_NUMBER");
  }

  // parse af state
  MUINT8 af_state = 0;
  std::string af_state_str;
  if (!IMetadata::getEntry<MUINT8>(dynamic_meta_in_,
              MTK_CONTROL_AF_STATE, af_state)) {
    ainrLogE("Cannot parse MTK_CONTROL_AF_STATE");
    af_state_str = "unknown";
  } else {
    if (af_state == MTK_CONTROL_AF_STATE_PASSIVE_SCAN) {
      af_state_str = "unlocked/passive_scan";
    } else if (af_state == MTK_CONTROL_AF_STATE_ACTIVE_SCAN) {
      af_state_str = "unlocked/active_scan";
    } else {
      af_state_str = "locked";
    }
  }
  struct DecisionInput in;
  in.staticInfo.sensorId = sensor_id_;
  in.staticInfo.moduleId = NSCam::Utils::ULog::MOD_P2_CAPTURE_LIB_AICAPTURE;
  in.decisionType = DECISION_FEATURE;
  in.isCapture = true;
  WRITE_DECISION_LOG_INTO_FILE(hal_meta_in_,
          in, "af_state:%s", af_state_str.c_str());

  // parse if flash force off
  if (flash_) {
    IMetadata::getEntry<MINT32>(hal_meta_in_,
            MTK_3A_FLASH_FORCE_OFF, flash_force_off_);
  }

  ainrLogD("feature:%lld frame_number:%d shutter:%d sensorG:%d "
           "dgnG:%d ev_level:%d hdr_ratio:%u af_state:%s "
           "flash:%u flash force off:%d",
          feature, frame_number,
          ae_setting_.exposure_time,
          ae_setting_.sensor_gain,
          ae_setting_.dgn_gain,
          ae_setting_.ev_level,
          ae_setting_.hdr_ratio,
          af_state_str.c_str(),
          flash_, flash_force_off_);
}

void FrameProcessor::odtHack() {
  // hack MTK_HAL_REQUEST_INDEX_BSS for isphal ODT
  if (odt_->is_enable()) {
    IMetadata::setEntry<MINT32>(hal_meta_in_,
            MTK_HAL_REQUEST_INDEX_BSS, frame_idx_);
  }
}

void FrameProcessor::doBpc(
  mcam::IImageBuffer* in,
  std::shared_ptr<IBuf>& buf) {
  if (in == nullptr) {
    buf = nullptr;
    return;
  }

  // create bpc output buffer
  IBuf::Param bpc_param("bpc_raw", raw_size_.w, raw_size_.h,
          NSCam::eImgFmt_BAYER10);
  bpc_param.pixel_align = WPEI_ALIGN;
  buf = IBuf::alloc(bpc_param);
  if (buf == nullptr) {
    ainrLogF("Create BPC output buffer fail!");
  }

  auto out = buf->get().get();
  out->setColorArrangement(bayer_order_);

  // do bpc
  IIsp::PreBPCPack isp_pack = {
    .raw_in = in,
    .raw_out = out,
    .app_meta_in = app_meta_in_,
    .app_meta_out = app_meta_out_,
    .hal_meta_in = hal_meta_in_,
    .hal_meta_out = hal_meta_out_,
  };

  ainrLogD("bpc+");
  isp_processor_->processPreBPC(isp_pack);
  ainrLogD("bpc-");
}

IImageBuffer* BaseFrameProcessor::raw_buf_ptr() {
  if (raw_buf_ptr_ == nullptr) {
    ainrLogF("raw_buf_ptr is nullptr");
  }
  return raw_buf_ptr_;
}

IImageBuffer* BaseFrameProcessor::yuv_buf_ptr() {
  return yuv_;
}

BaseFrameProcessor::BaseFrameProcessor(const Config& cfg)
  : FrameProcessor(cfg)
  , raw_buf_ptr_(nullptr)
  , mono_buf_ptr_(nullptr) {
  // PreSW_OB indicates ob_offset
  // 8-bits for each channel, lsb for OB0
  // bit[7] represents sign; bit[6:0] represents value
  auto computeObOffset = [&]() {
    auto val = tuning_provider_->ob();
    if (val > 0) {
      for (auto i = 0; i < 4; ++i) {
        int offset = ((val & (0xff << (8*i))) >> (8*i));
        if (offset & 0x80) {
          ob_offset_[i] = 256 - (offset & 0x7F);
        } else {
          ob_offset_[i] = 256 + (offset & 0x7F);
        }
      }
    } else {
      for (auto i = 0; i < 4; ++i) {
          ob_offset_[i] = 256;
      }
    }

    return true;
  } ();

  if (odt_->is_enable()) {
    for (auto i = 0; i < 4; ++i) {
      ob_offset_[i] = cfg.ob_offset_odt[i];
    }
    ainrLogD("odt overwrite ob_offset: %d %d %d %d",
            ob_offset_[0], ob_offset_[1],
            ob_offset_[2], ob_offset_[3]);
  }

  // do nothing if single frame mode
  if (frame_cnt_ == 1) {
    return;
  }

  /* img3o has no ability to resize */
  MSize nr_yuv_size(0, 0);
  if (yuv_) {
    nr_yuv_size = yuv_->getImgSize();
  } else if (qbin_raw_) {
    nr_yuv_size.w = qbin_raw_->getImgSize().w;
    nr_yuv_size.h = qbin_raw_->getImgSize().h / SUB_SAMPLE_SIZE;
  } else {
    nr_yuv_size = me_yuv_size_;
  }
  IBuf::Param nr_yuv_param("nr_yuv", nr_yuv_size.w, nr_yuv_size.h,
          NSCam::eImgFmt_MTK_YUV_P010);
  nr_yuv_param.byte_align = TIMGI_ALIGN;
  nr_yuv_ = IBuf::create(nr_yuv_param);

  size_t tncs_size = isp_processor_->getImgsysStatSize();
  IBuf::Param tncs_param("tncs", tncs_size, 1,
          NSCam::eImgFmt_BLOB);
  tncs_ = IBuf::create(tncs_param);

  IBuf::Param tnc_y8_param("tnc_y8", me_yuv_size_.w, me_yuv_size_.h,
          NSCam::eImgFmt_Y8);
  tnc_y8_ = IBuf::create(tnc_y8_param);

  IBuf::Param feo_param("feo", feo_size_.w, feo_size_.h,
          NSCam::eImgFmt_STA_BYTE);
  feo_ = IBuf::create(feo_param);

  auto _alloc_buf = [this] () -> void {
    nr_yuv_->alloc();
    tncs_->alloc();
    tnc_y8_->alloc();
    feo_->alloc();
  };
  major_queue_->addJob(std::bind(_alloc_buf));
}

void BaseFrameProcessor::process(const Pack& pack) {
  odtHack();

  // generate tnc_yuv and tnc_y8
  if (frame_cnt_ > 1) {
    if (need_r2y()) {
      doR2YTnc();
    } else {
      doTnc();
    }
    doFe();
  }

  if (pack.bpc_en) {
    doBpc(raw_, bpc_raw_);
    if (bpc_raw_) {
      raw_buf_ptr_ = bpc_raw_->get().get();
    }
    doBpc(mono_raw_, bpc_mono_);
    if (bpc_mono_) {
      mono_buf_ptr_ = bpc_mono_->get().get();
    }
  } else {
    raw_buf_ptr_ = raw_;
    mono_buf_ptr_ = mono_raw_;
  }
}

void BaseFrameProcessor::doR2YTnc() {
  IIsp::BssR2YPack bss_r2y_pack = {
    .raw_in = raw_,
    .nr_yuv_out = nr_yuv_->get().get(),
    .tncso = tncs_->get().get(),
    .app_meta_in = app_meta_in_,
    .hal_meta_in = hal_meta_in_,
    .app_meta_out = app_meta_out_,
    .hal_meta_out = hal_meta_out_,
    .frame_idx = frame_idx_,
    .unique_key = unique_key_,
  };
  if (ccm_matrix_.size()) {
    bss_r2y_pack.ccm_matrix = &ccm_matrix_;
  }
  isp_processor_->processBssR2Y(bss_r2y_pack);

  IIsp::BssYuvTncPack bss_yuv_tnc_pack = {
    .nr_yuv_in = nr_yuv_->get().get(),
    .tnci = tncs_->get().get(),
    .tnc_y8_out = tnc_y8_->get().get(),
    .app_meta_in = app_meta_in_,
    .hal_meta_in = hal_meta_in_,
    .app_meta_out = app_meta_out_,
    .hal_meta_out = hal_meta_out_,
    .unique_key = unique_key_,
  };
  isp_processor_->processBssYuvTnc(bss_yuv_tnc_pack);
}

void BaseFrameProcessor::doTnc() {
  std::shared_ptr<IBuf> qbin_raw = nullptr;
  if (qbin_raw_) {
    IBuf::Param qbin_raw_param(
        "qbin_raw",
        qbin_raw_->getImgSize().w,
        qbin_raw_->getImgSize().h / SUB_SAMPLE_SIZE,
        qbin_raw_->getImgFormat());
    qbin_raw_param.byte_align =
        qbin_raw_->getBufStridesInBytes(0)*SUB_SAMPLE_SIZE;

    qbin_raw = IBuf::create(qbin_raw_param);

    if (!qbin_raw->realloc(qbin_raw_)) {
      ainrLogF("realloc qbin_raw failed!!!");
    }
  }

  IIsp::BssYuvPack bss_yuv_pack = {
    .qbin_raw_in = (qbin_raw != nullptr) ? qbin_raw->get().get() : nullptr,
    .yuv_in = yuv_,
    .nr_yuv_out = nr_yuv_->get().get(),
    .tncso = tncs_->get().get(),
    .app_meta_in = app_meta_in_,
    .hal_meta_in = hal_meta_in_,
    .app_meta_out = app_meta_out_,
    .hal_meta_out = hal_meta_out_,
    .frame_idx = frame_idx_,
    .unique_key = unique_key_,
  };
  if (ccm_matrix_.size()) {
    bss_yuv_pack.ccm_matrix = &ccm_matrix_;
  }
  isp_processor_->processBssYuv(bss_yuv_pack);

  IIsp::BssYuvTncPack bss_yuv_tnc_pack = {
    .qbin_raw_in = (qbin_raw != nullptr) ? qbin_raw->get().get() : nullptr,
    .nr_yuv_in = nr_yuv_->get().get(),
    .tnci = tncs_->get().get(),
    .tnc_y8_out = tnc_y8_->get().get(),
    .app_meta_in = app_meta_in_,
    .hal_meta_in = hal_meta_in_,
    .app_meta_out = app_meta_out_,
    .hal_meta_out = hal_meta_out_,
    .unique_key = unique_key_,
  };
  isp_processor_->processBssYuvTnc(bss_yuv_tnc_pack);
}

void BaseFrameProcessor::doFe() {
  IFefm::FePack pack = {
    .input =  tnc_y8_->get().get(),
    .feo = feo_->get().get(),
    .hal_meta_in = hal_meta_in_,
  };
  fefm_processor_->processFe(pack);
}

/****************************************************/
/*****************  RefFrameProcessor  **************/
/****************************************************/
RefFrameProcessor::RefFrameProcessor(const Config& cfg)
  : FrameProcessor(cfg)
  , wpeo_buf_(nullptr)
  , mono_buf_(nullptr) {
  preparePreprocess();
  createSwme();
  minor_queue_->addJob(std::bind(
    &RefFrameProcessor::prepareSwme, this));
  createHomo();
  minor_queue_->addJob(std::bind(
    &RefFrameProcessor::prepareHomo, this));
  prepareBlur();
  prepareWarp();
  prepareMonoWarp();
}

void RefFrameProcessor::preparePreprocess() {
  IBuf::Param tnc_y8_param("tnc_y8", me_yuv_size_.w, me_yuv_size_.h,
          NSCam::eImgFmt_Y8);
  tnc_y8_ = IBuf::create(tnc_y8_param);

  IBuf::Param feo_param("feo", feo_size_.w, feo_size_.h,
          NSCam::eImgFmt_STA_BYTE);
  feo_ = IBuf::create(feo_param);

  IBuf::Param fmo_param("fmo", fmo_size_.w, fmo_size_.h,
          NSCam::eImgFmt_STA_BYTE);
  fmo_base_ = IBuf::create(fmo_param);
  fmo_ref_  = IBuf::create(fmo_param);

  auto _alloc_buf = [this] () -> void {
    tnc_y8_->alloc();
    feo_->alloc();
    fmo_base_->alloc();
    fmo_ref_->alloc();
  };
  major_queue_->addJob(std::bind(_alloc_buf));
}

void RefFrameProcessor::createHomo() {
  IHomo::Config cfg = {
    .feo_size = feo_size_,
    .sensor_id = sensor_id_,
    .odt = odt_,
    .tuning_provider = tuning_provider_,
  };

  homo_processor_ = IHomo::create(cfg);
}

void RefFrameProcessor::prepareHomo() {
  homo_processor_->init();
}

void RefFrameProcessor::createSwme() {
  // create swme_processor_
  ISwme::Config swme_cfg = {
    .raw_size = MSize(raw_size_.w, raw_size_.h),
    .yuv_size = me_yuv_size_,
    .sensor_id = sensor_id_,
    .tuning_provider = tuning_provider_,
    .hal_meta_in = hal_meta_in_,
    .odt = odt_,
    .algo = algo_,
  };
  if (flash_ == MTRUE && flash_force_off_ > 0) {
    swme_cfg.homo_only = true;
  }
  swme_processor_ = ISwme::create(swme_cfg);
  swme_version_ = swme_processor_->version();
}

void RefFrameProcessor::prepareSwme() {
  swme_processor_->init();

  // create swme_map_
  MSize map_size = swme_processor_->warp_map_size();
  IBuf::Param map_param("meMap", map_size.w, map_size.h,
          NSCam::eImgFmt_WARP_2PLANE);
  map_param.byte_align = SWME_MAP_ALIGN;
  swme_map_ = IBuf::create(map_param);
  swme_map_->alloc();

  // create swme_mono_map_
  if (mono_raw_ != nullptr) {
    // TODO(Peter): Check mono warp map size
    MSize map_size = swme_processor_->warp_map_size();
    IBuf::Param map_param("meWMap", map_size.w, map_size.h,
          NSCam::eImgFmt_WARP_2PLANE);
    map_param.byte_align = SWME_MAP_ALIGN;
    swme_mono_map_ = IBuf::create(map_param);
    swme_mono_map_->alloc();
  }
}

void RefFrameProcessor::prepareWarp() {
  MUINT32 wpeo_w = raw_size_.w;
  MUINT32 wpeo_h = raw_size_.h;

  // try to get wpe from recycle pool
  if (wpeo_buf_pool_) {
    IReusedBufMgr::Param wpeo_param = {
      .name = "wpeo",
      .w = wpeo_w,
      .h = wpeo_h,
      .fmt = NSCam::eImgFmt_BAYER10,
      .byte_align = WPEO_ALIGN,
    };
    std::vector<const IReusedBufMgr::Param> params;
    params.push_back(wpeo_param);

    wpeo_buf_pool_->getBuf(params, recycle_wpeo_);
    if (recycle_wpeo_.size()) {
      ainrLogD("get WPEO buffer from recycle pool");
    }
  }

  if (recycle_wpeo_.size() == 0) {
    IBuf::Param wpeo_param("wpeo", wpeo_w, wpeo_h,
            NSCam::eImgFmt_BAYER10);
    wpeo_param.byte_align = WPEO_ALIGN;
    wpeo_ = IBuf::create(wpeo_param);

    auto _alloc_buf = [this] () -> void {
      wpeo_->alloc();
    };
    minor_queue_->addJob(std::bind(_alloc_buf));
  }

  // push WPEI into recycle pool
  if (wpeo_buf_pool_) {
    wpei_cookie_ = wpeo_buf_pool_->recycleBuf(raw_);
  }
}

void RefFrameProcessor::prepareMonoWarp() {
  if (!mono_raw_) {
    return;
  }

  MUINT32 wpeo_w = raw_size_.w;
  MUINT32 wpeo_h = raw_size_.h;

  // try to get wpe from recycle pool
  if (wpeo_buf_pool_) {
    IReusedBufMgr::Param wpeo_param = {
      .name = "wpeo",
      .w = wpeo_w,
      .h = wpeo_h,
      .fmt = NSCam::eImgFmt_BAYER10,
      .byte_align = WPEO_ALIGN,
    };
    std::vector<const IReusedBufMgr::Param> params;
    params.push_back(wpeo_param);

    wpeo_buf_pool_->getBuf(params, recycle_mono_wpeo_);
    if (recycle_mono_wpeo_.size()) {
      ainrLogD("get mono WPEO buffer from recycle pool");
    }
  }

  if (recycle_mono_wpeo_.size() == 0) {
    IBuf::Param wpeo_param("wpeo", wpeo_w, wpeo_h,
            NSCam::eImgFmt_BAYER10);
    wpeo_param.byte_align = WPEO_ALIGN;
    wpeo_mono_ = IBuf::create(wpeo_param);

    auto _alloc_buf = [this] () -> void {
      wpeo_mono_->alloc();
    };
    minor_queue_->addJob(std::bind(_alloc_buf));
  }

  // push WPEI into recycle pool
  if (wpeo_buf_pool_) {
    wpei_mono_cookie_ = wpeo_buf_pool_->recycleBuf(mono_raw_);
  }
}

void RefFrameProcessor::prepareBlur() {
  IBlur::Config cfg = {
    .tuning_provider = tuning_provider_,
    .algo =  algo_,
  };
  blur_processor_ = IBlur::create(cfg);
}

void RefFrameProcessor::process(const Pack& pack) {
  odtHack();

  // tnc
  if (need_r2y()) {
    doR2YTnc(pack);
  } else {
    doTnc(pack);
  }

  // doFeFm
  doFeFm(pack);

  // doMatching
  job_ = std::async(std::launch::async,
          &RefFrameProcessor::doMatching, this, pack);
}

void RefFrameProcessor::doR2YTnc(const Pack& pack) {
  IIsp::RefR2YPack ref_r2y_pack = {
    .raw_in = raw_,
    .tnci = pack.base_tncs->get().get(),
    .tnc_y8_out = tnc_y8_->get().get(),
    .app_meta_in = app_meta_in_,
    .hal_meta_in = hal_meta_in_,
    .app_meta_out = app_meta_out_,
    .hal_meta_out = hal_meta_out_,
    .frame_idx = frame_idx_,
    .unique_key = unique_key_,
  };
  if (ccm_matrix_.size()) {
    ref_r2y_pack.ccm_matrix = &ccm_matrix_;
  }
  isp_processor_->processRefR2Y(ref_r2y_pack);
}

void RefFrameProcessor::doTnc(const Pack& pack) {
  std::shared_ptr<IBuf> qbin_raw = nullptr;
  if (qbin_raw_) {
    IBuf::Param qbin_raw_param(
        "qbin_raw",
        qbin_raw_->getImgSize().w, qbin_raw_->getImgSize().h / SUB_SAMPLE_SIZE,
        qbin_raw_->getImgFormat());
    qbin_raw_param.byte_align =
        qbin_raw_->getBufStridesInBytes(0)*SUB_SAMPLE_SIZE;

    qbin_raw = IBuf::create(qbin_raw_param);

    if (!qbin_raw->realloc(qbin_raw_)) {
      ainrLogF("realloc qbin_raw failed!!!");
    }
  }

  IIsp::RefYuvPack ref_yuv_pack = {
    .qbin_raw_in = (qbin_raw != nullptr) ? qbin_raw->get().get() : nullptr,
    .yuv_in = yuv_,
    .tnci = pack.base_tncs->get().get(),
    .tnc_y8_out = tnc_y8_->get().get(),
    .app_meta_in = app_meta_in_,
    .hal_meta_in = hal_meta_in_,
    .app_meta_out = app_meta_out_,
    .hal_meta_out = hal_meta_out_,
    .frame_idx = frame_idx_,
    .unique_key = unique_key_,
  };
  if (ccm_matrix_.size()) {
    ref_yuv_pack.ccm_matrix = &ccm_matrix_;
  }
  isp_processor_->processRefYuv(ref_yuv_pack);
}

void RefFrameProcessor::doFeFm(const Pack& pack) {
  IFefm::FeFmPack fefm_pack = {
    .input = tnc_y8_->get().get(),
    .base_feo = pack.base_feo->get().get(),
    .ref_feo = feo_->get().get(),
    .base_fmo = fmo_base_->get().get(),
    .ref_fmo = fmo_ref_->get().get(),
    .hal_meta_in = hal_meta_in_,
  };
  fefm_processor_->processFeFm(fefm_pack);
}

void RefFrameProcessor::doMatching(const Pack& pack) {
  CAM_ULOGM_FUNCLIFE();

  perf_ctrler_->perfBoost(15);
  // homo
  IHomo::Pack homo_pack = {
    .base_feo = pack.base_feo->get().get(),
    .base_fmo = fmo_base_->get().get(),
    .ref_feo = feo_->get().get(),
    .ref_fmo = fmo_ref_->get().get(),
    .raw_size = raw_size_,
    .yuv_size = tnc_y8_->get()->getImgSize(),
    .fd_info = &fd_info_,
    .bss_fd_info = pack.bss_fd_info,
    .hal_meta_in = hal_meta_in_,
    .frame_idx = frame_idx_,
  };

  homo_processor_->process(homo_pack);

  // swme
  ISwme::Pack swme_pack = {
    .base = pack.base_tnc_y8->get().get(),
    .ref = tnc_y8_->get().get(),
    .warp_map = swme_map_->get().get(),
    .mono_warp_map = (swme_mono_map_)? swme_mono_map_->get().get() : nullptr,
    .hg_result = homo_processor_->hg_result(),
    .fd_info = &fd_info_,
    .bss_fd_info = pack.bss_fd_info,
    .ae_info = ae_setting_,
    .bss_ae_info = pack.bss_ae_info,
    .frame_idx = frame_idx_,
  };
  swme_processor_->process(swme_pack);

  if (recycle_wpeo_.size()) {
    recycle_wpeo_[0]->waitAvailable();
    wpeo_buf_ = recycle_wpeo_[0]->getBuf().get();
  } else {
    wpeo_buf_ = wpeo_->get().get();
  }
  //
  BpcBlurWarpPack bpc_blur_warp_pack = {
    .in = raw_,
    .bpc_out = bpc_raw_,
    .warp_map = swme_map_,
    .cookie = wpei_cookie_,
    .warp_out = wpeo_buf_,
    .bpc_en = pack.bpc_en,
  };
  doBpcBlurWarp(bpc_blur_warp_pack);

  if (mono_raw_) {
    if (recycle_mono_wpeo_.size()) {
      recycle_mono_wpeo_[0]->waitAvailable();
      mono_buf_ = recycle_mono_wpeo_[0]->getBuf().get();
    } else {
      mono_buf_ = wpeo_mono_->get().get();
    }
  }
  {
    std::lock_guard<std::mutex> lk(wpeo_buf_lock_);
    cv_.notify_all();
  }

  bpc_blur_warp_pack.in = mono_raw_,
  bpc_blur_warp_pack.bpc_out = bpc_mono_,
  bpc_blur_warp_pack.warp_map = swme_mono_map_,
  bpc_blur_warp_pack.cookie = wpei_mono_cookie_,
  bpc_blur_warp_pack.warp_out = mono_buf_,

  doBpcBlurWarp(bpc_blur_warp_pack);
}

void RefFrameProcessor::doBpcBlurWarp(BpcBlurWarpPack& pack) {
  IImageBuffer* warp_in = pack.in;

  if (warp_in == nullptr) {
    return;
  }

  if (pack.bpc_en) {
      doBpc(pack.in, pack.bpc_out);
      if (pack.bpc_out) {
        warp_in = pack.bpc_out->get().get();
      }
  }

  IBlur::Pack blur_pack = {
    .raw = warp_in,
  };
  blur_processor_->process(blur_pack);

  // warp
  IWarp::Pack warp_pack = {
    .frame_number = frame_number_,
    .frame_idx = frame_idx_,
    .buf = warp_in,
    .warp_map = (pack.warp_map) ? pack.warp_map->get().get() : nullptr,
    .app_meta_in = app_meta_in_,
    .hal_meta_in = hal_meta_in_,
    .app_meta_out = app_meta_out_,
    .hal_meta_out = hal_meta_out_,
    .outBuf = pack.warp_out,
  };
  perf_ctrler_->perfRelease();

  if (pack.cookie) {
    warp_pack.wpei_cookie = pack.cookie;
  }

  warp_processor_->process(warp_pack);
}

void RefFrameProcessor::wait() {
  if (job_.valid()) {
    job_.wait();
  } else {
    ainrLogF("did not start image alignment");
  }
}

void RefFrameProcessor::waitWpeoBuf() {
  std::unique_lock<std::mutex> lk(wpeo_buf_lock_);
  if ((mono_raw_ && (wpeo_buf_ && mono_buf_)) ||
      (!mono_raw_ && wpeo_buf_)) {
    return;
  } else {
    ainrLogD("wait for WPEO buffer +");
    cv_.wait(lk);
    ainrLogD("wait for WPEO buffer -");
  }
}

MINT32 RefFrameProcessor::wpeo_stride() {
  if (wpeo_ == nullptr) {
    ainrLogF("get wpeo stride before allocate");
    return 0;
  } else {
    return wpeo_->get().get()->getBufStridesInBytes(0);
  }
}

};  // namespace aicapture
};  // namespace NSCam
