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

#define LOG_TAG "aicapture_composer"

#include "include/framecomposer.h"

#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>

#include <memory>
#include <mutex>
#include <vector>
#include <unordered_map>

#include "./log.h"

using mtk::hal3a::mtk_hal3a_flash_info;

static_assert((sizeof(mtk::isphal::UserSettingAwb::debug_info)
        == sizeof(mtk::hal3a::mtk_hal3a_offlineAWB_output::bss_debug_info)),
    "ISPHAL & 3AHAL debug_info size error");

// Only one NN processing is allowed at same time
std::mutex g_NNCoreMx;
// Only allow one user to access g_lsc_sensor_map_ at a time
std::mutex g_sensor_map_lock_;
// A map for maintaining which sensor has done lsc preprocesssing
std::unordered_map<int, bool> g_lsc_sensor_map_;

namespace NSCam {
namespace aicapture {
FrameComposer::FrameComposer(const Config &cfg)
  : algo_(cfg.algo)
  , buf_size_(cfg.buf_size)
  , bss_frame_idx_(cfg.bss_frame_idx)
  , frame_cnt_(cfg.frame_cnt)
  , bayer_order_(cfg.bayer_order)
  , sensor_id_(cfg.sensor_id)
  , flash_(cfg.flash)
  , is_rgbw_(cfg.is_rgbw)
  , bss_ev_level_(cfg.bss_ev_level)
  , tuning_provider_(cfg.tuning_provider)
  , isp_processor_(cfg.isp_processor)
  , fr_processor_(cfg.fr_processor)
  , bss_app_meta_in_(cfg.bss_app_meta_in)
  , bss_hal_meta_in_(cfg.bss_hal_meta_in)
  , bss_dynamic_meta_in_(cfg.bss_dynamic_meta_in)
  , bss_app_meta_out_(cfg.bss_app_meta_out)
  , bss_hal_meta_out_(cfg.bss_hal_meta_out)
  , out_buffer_(cfg.out_buffer)
  , mstm_param_(cfg.mstm_param)
  , is_offline_awb_(cfg.is_offline_awb)
  , minor_queue_(cfg.minor_queue)
  , major_queue_(cfg.major_queue)
  , mdla_job_handle_(0)
  , odt_(cfg.odt)
  , perf_ctrler_(cfg.perf_ctrler) {
  for (auto i = 0; i < 4; i++) {
    ob_offset_[i] = cfg.ob_offset[i];
    dgn_gain_[i] = cfg.dgn_gain[i];
  }
  IModel::Config model_cfg{
    .algo = algo_,
    .sensor_id = sensor_id_,
    .raw_size = buf_size_,
    .bayer_order = bayer_order_,
    .frame_cnt = frame_cnt_,
    .bss_ev_level = bss_ev_level_,
    .tuning_provider = tuning_provider_,
    .is_rgbw = is_rgbw_,
  };
  model_ = IModel::create(model_cfg);
}

void FrameComposer::init() {
  IModel::InitPack init_pack = {
    .bss_hal_meta_in = bss_hal_meta_in_,
    .flash = flash_,
  };
  model_->init(init_pack);

  // parse flash_info
  if (flash_) {
    IMetadata::Memory flash_info;
    if (IMetadata::getEntry<IMetadata::Memory>(bss_hal_meta_in_,
                MTK_3A_FLASH_PERFRAME_RESULT, flash_info)) {
      if (flash_info.size() != sizeof(struct mtk_hal3a_flash_info)) {
        ainrLogF("flash_info info mismatch %zu,%zu",
                flash_info.size(), sizeof(struct mtk_hal3a_flash_info));
      }
      auto ptr = flash_info.array();
      // create mem and copy
      flash_info_ =
          std::unique_ptr<char[]>(new char[flash_info.size()]{0});
      memcpy(flash_info_.get(), ptr, flash_info.size());
    } else {
      ainrLogF("cannot parse MTK_3A_FLASH_PERFRAME_RESULT");
    }
  }
}

void FrameComposer::process(const Pack &pack) {
  preparePostProc(pack);

  preprocessLSC();

  if ((algo_ & kAinr) && mdla_job_handle_.valid()) {
    ainrLogD("wait general operation +");
    mdla_job_handle_.get();
    ainrLogD("wait general operation -");
  }

  processMDLA(pack);

  processFaceRelight(pack);

  // AIHDR does TSFS re-apply in DRC-stage,
  // needs to wait before processPostProc.
  waitLSCPreprocess();

  processOfflineAWB();

  processPostProc(pack);

  waitFaceRelight();
}

void FrameComposer::preprocessMDLA(const Pack &pack) {
  std::lock_guard<std::mutex> _g_lk(g_NNCoreMx);
  model_pack_.inputs.clear();

  model_pack_.flash_info = reinterpret_cast<void*>(flash_info_.get());
  model_pack_.flash_info_size = sizeof(struct mtk_hal3a_flash_info);
  model_pack_.bss_hal_meta_in = bss_hal_meta_in_;

  for (auto&& in : pack.inputs) {
    // set invalide before CPU usage
    if (in.buf) {
      in.buf->syncCache(mcam::eCACHECTRL_INVALID);
    }
    if (in.mono_buf) {
      in.mono_buf->syncCache(mcam::eCACHECTRL_INVALID);
    }

    IModel::Input _in = {
      .buf = in.buf,
      .mono_buf = in.mono_buf,
      .ae_info = in.ae_info,
      .is_bss = in.is_bss,
      .bss_stride = in.bss_stride,
      .ref_stride = in.ref_stride,
    };
    model_pack_.inputs.push_back(_in);
  }

  model_pack_.out_buffer = out_buffer_;

  for (auto i = 0; i < 4; ++i) {
    model_pack_.ob_offset[i] = ob_offset_[i];
    model_pack_.dgn_gain[i] = dgn_gain_[i];
  }

  if (algo_ & kAinr) {
    auto _mdlaPreprocess = [this]() -> void {
      model_->preprocess(model_pack_);
    };
    mdla_job_handle_ = major_queue_->addJob(std::bind(_mdlaPreprocess));
  } else {
    model_->preprocess(model_pack_);
  }
}

void FrameComposer::processMDLA(const Pack &pack) {
  std::lock_guard<std::mutex> _g_lk(g_NNCoreMx);

  for (int i = model_pack_.inputs.size(); i < pack.inputs.size(); ++i) {
    auto& in = pack.inputs[i];
    // set invalide before CPU usage
    if (in.buf) {
      in.buf->syncCache(mcam::eCACHECTRL_INVALID);
    }
    if (in.mono_buf) {
      in.mono_buf->syncCache(mcam::eCACHECTRL_INVALID);
    }

    IModel::Input _in = {
      .buf = in.buf,
      .mono_buf = in.mono_buf,
      .ae_info = in.ae_info,
      .is_bss = in.is_bss,
      .bss_stride = in.bss_stride,
      .ref_stride = in.ref_stride,
    };
    model_pack_.inputs.push_back(_in);
  }

  perf_ctrler_->perfBoost(20);

  model_->process(model_pack_);

  perf_ctrler_->perfRelease();

  // set flush before ISP usage
  out_buffer_->syncCache(mcam::eCACHECTRL_FLUSH);
}

void FrameComposer::processFaceRelight(const Pack &pack) {
  auto _process = [&pack, this] () -> void {
    IFaceRelight::skinMapCalculatePack input = {
      .skin_yuv = pack.fr_yuv,
    };
    std::vector<std::shared_ptr<IImageBuffer>> reuse;
    fr_processor_->setWorkingMem(reuse);
    fr_processor_->skinMapCalculate(input);
  };
  if (fr_processor_) {
    major_queue_->addJob(std::bind(_process));
  }
}

void FrameComposer::waitFaceRelight() {
  if (fr_processor_) {
    fr_processor_->waitSkinMapCalculation();

    // push info into fr container
    auto key = FR::IFaceRelightContainer::push(fr_processor_);

    // set info into metadata
    IMetadata::Memory info;
    info.resize(sizeof(FR::FaceRelightInfo));
    auto ptr = reinterpret_cast<FR::FaceRelightInfo*>(info.editArray());
    if (ptr) ptr->key = key;
    IMetadata::setEntry<IMetadata::Memory>(bss_hal_meta_in_,
            MTK_FEATURE_CAPTURE_FACE_RELIGHT_INFO, info);
  }
}

void FrameComposer::preparePostProc(const Pack &pack) {
  if (!(algo_ & ICore::Algo::kMSTM)) {
    return;
  }

  IPostAlgo::MSTMParam mstm_param = {
    .imgsel_hdr_ratio = mstm_param_.imgsel_hdr_ratio,
    .iso_ne = mstm_param_.iso_ne,
    .iso_se = mstm_param_.iso_se,
    .bv = mstm_param_.bv,
    .ae_comp = mstm_param_.ae_comp,
  };

  IPostAlgo::Config cfg = {
    .algo = algo_,
    .buf_size = buf_size_,
    .bayer_order = bayer_order_,
    .sensor_id = sensor_id_,
    .isp_processor = isp_processor_,
    .tuning_provider = tuning_provider_,
    .app_meta_in = bss_app_meta_in_,
    .hal_meta_in = bss_hal_meta_in_,
    .dynamic_meta_in = bss_dynamic_meta_in_,
    .app_meta_out = bss_app_meta_out_,
    .hal_meta_out = bss_hal_meta_out_,
    .mstm_param = mstm_param,
    .odt = odt_,
  };

  for (auto&& in : pack.inputs) {
    const auto& info = in.ae_info;
    if (in.is_bss) {
      cfg.bss_ae_info = info;
    }
    if (info.ev_level == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT) {
      cfg.se_ae_info = info;
    } else if (info.ev_level == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL) {
      cfg.ne_ae_info = info;
    } else if (info.ev_level == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_LONG) {
      cfg.le_ae_info = info;
    }
  }

  cfg.is_offline_awb = is_offline_awb_;

  post_algo_processor_ = IPostAlgo::create(cfg);

  minor_queue_->addJob(std::bind(&IPostAlgo::init,
              post_algo_processor_.get()));
}

void FrameComposer::processOfflineAWB() {
  if (algo_ & ICore::Algo::kMSTM)
    return;

  if (!is_offline_awb_)
    return;

  // create 16-bit aflsc raw
  CAM_ULOGM_TAGLIFE("allocate aflsc_raw");
  IBuf::Param img_param("aflsc_raw", buf_size_.w, buf_size_.h,
      NSCam::eImgFmt_BAYER16_UNPAK);
  auto aflsc_raw = IBuf::alloc(img_param);

  // DNG && LSC before SWAA
  auto swaa_in = aflsc_raw->get().get();
  swaa_in->setColorArrangement(bayer_order_);

  IIsp::AFLSCPack isp_pack = {
    .raw_in = out_buffer_,
    .raw_out = swaa_in,
    .app_meta_in = bss_app_meta_in_,
    .app_meta_out = bss_app_meta_out_,
    .hal_meta_in = bss_hal_meta_in_,
    .hal_meta_out = bss_hal_meta_out_,
    .dgn_gain = -1,
    .frame_idx = bss_frame_idx_,
  };
  isp_processor_->processAFLSC(isp_pack);

  // set invalide before CPU usage
  swaa_in->syncCache(mcam::eCACHECTRL_INVALID);

  auto aaa_hal = mtk::hal3a::IHal3AAssist::createInstance(
      static_cast<uint32_t>(sensor_id_));
  int32_t stat_buf_size = aaa_hal->getStatBufferSize();

  // create aflsc_stat
  IBuf::Param stat_param(
      "aflsc_stat", stat_buf_size, 1, NSCam::eImgFmt_ISP_TUNING);
  auto aflsc_stat = IBuf::alloc(stat_param);

  mtk::hal3a::mtk_hal3a_offlineAWB_input offline_awb_in = {
    .image_input = swaa_in,
    .stat = reinterpret_cast<void*>(aflsc_stat->get()->getBufVA(0)),
    .stat_size = stat_buf_size,
    .hal_meta = bss_hal_meta_in_,
    .app_meta = bss_app_meta_in_,
  };

  IMetadata exif_meta;
  if (!IMetadata::getEntry<IMetadata>(bss_hal_meta_in_,
      MTK_3A_EXIF_METADATA, exif_meta)) {
    ainrLogE("YUTING No MTK_3A_EXIF_METADATA in bss_hal_meta_in_");
  }

  mtk::hal3a::mtk_hal3a_offlineAWB_output offline_awb_out{};
  offline_awb_out.output_hal_meta = bss_hal_meta_in_;

  aaa_hal->doOfflineAWB(offline_awb_in, offline_awb_out);

  mtk::isphal::UserSettingAwb awb_setting{};
  awb_setting.gain_r = offline_awb_out.bss_awbgain_r;
  awb_setting.gain_g = offline_awb_out.bss_awbgain_g;
  awb_setting.gain_b = offline_awb_out.bss_awbgain_b;
  memcpy(&awb_setting.debug_info, &offline_awb_out.bss_debug_info,
      sizeof(awb_setting.debug_info));
  ainrLogD("AWB2.0: Offline AWB gain_r:%u gain_g:%u gain_b:%u",
      awb_setting.gain_r, awb_setting.gain_g, awb_setting.gain_b);

  IMetadata::Memory awb_buffer;
  int awb_size = static_cast<int>(sizeof(mtk::isphal::UserSettingAwb));
  awb_buffer.resize(awb_size);
  if (awb_buffer.editArray()) {
    memcpy(reinterpret_cast<void*>(awb_buffer.editArray()),
        &(awb_setting), awb_size);
    IMetadata::setEntry<IMetadata::Memory>(
        bss_hal_meta_in_, MTK_ISP_AWB_GAIN, awb_buffer);
  }
}

void FrameComposer::processPostProc(const Pack &pack) {
  if (!(algo_ & ICore::Algo::kMSTM)) {
    return;
  }

  IPostAlgo::Pack drc_pack = {
    .frame_idx = bss_frame_idx_,
    .in_buffer = out_buffer_,
    .out_buffer = out_buffer_,
  };

  if (flash_info_) {
    auto info =
        reinterpret_cast<struct mtk_hal3a_flash_info*>(flash_info_.get());
    drc_pack.flash = MTRUE;
    drc_pack.prev_shutter = info->pv_exp * 1000;  // us -> ns
    drc_pack.prev_sensor_gain = static_cast<MUINT32>(info->pv_afe);
    drc_pack.prev_dgn_gain = static_cast<MUINT32>(info->pv_isp);
  }
  post_algo_processor_->process(drc_pack);
}

void FrameComposer::calToneMatrix(const struct AeSetting &dst,
      const struct AeSetting &src, std::vector<int> &matrix) {
  model_->calToneMatrix(dst, src, matrix);
}

void FrameComposer::preprocessLSC() {
  // lock for protecting g_lsc_sensor_set
  std::lock_guard<std::mutex> lk(g_sensor_map_lock_);

  // already done, no need to wait
  if (g_lsc_sensor_map_.count(sensor_id_) > 0) {
    return;
  }

  minor_queue_->addJob(std::bind(&IIsp::preprocessLSC,
                isp_processor_.get()));
  g_lsc_sensor_map_[sensor_id_] = false;
}

void FrameComposer::waitLSCPreprocess() {
  isp_processor_->waitLSCPreprocess();
}

};  // namespace aicapture
};  // namespace NSCam
