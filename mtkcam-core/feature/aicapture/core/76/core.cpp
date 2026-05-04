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

#include "include/core.h"

#include <mtkcam-interfaces/feature/utils/MTKFeatureMapper.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-interfaces/utils/exif/DebugExifUtils.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>
#include <mtkcam-core/feature/AIColor/ICaptureAIColor.h>
#include <mtkcam-core/aaahal/aaa_hal_ctrl/IHal3AFlowCtrl.h>

#include <tuning_mapping/cam_idx_struct_ext.h>
#include <debug_exif/cam/dbg_cam_param.h>
#include <debug_exif/aaa/dbg_aaa_param.h>

#include <unistd.h>

#include <list>
#include <map>
#include <mutex>
#include <string>
#include <sstream>
#include <fstream>
#include <algorithm>
#include <vector>
#include <utility>
#include <memory>

#include "ISwme.h"

#include "./aicap_idx_struct_ext.h"
#include "./log.h"
#include "./mtk_sub_feature_type.h"
#include "isphal/IspControls.h"

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CapturePerfCtrler;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eModule;
using NSCam::DebugExifUtils;
using NSCam::FR::IFaceRelight;
using NSCam::CaptureAIColor::ICaptureAIColor;
using NSCam::CaptureAIColor::ICaptureAIColorContainer;
using std::string;
using std::to_string;

MINT32 g_bpc_en = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.aicapture.bpc.en", 0);

namespace NSCam {
namespace aicapture {
static void odtReadFile(
    std::ifstream& file,
    NSCam::TuningUtils::IOdtUtils* odt) {
  if (odt->is_enable() == 0) {
    return;
  }

  if (odt->is_enable(eModule::kAINR_TUNING_BIN,
              AIStage_AIBLEND) == 0) {
    ainrLogE("read ainr_tuning.bin disabled");
    return;
  }

  // This is workaround to find correct index
  NSCam::TuningUtils::mtk_tuning_cfg_info info;
  for (auto i = 0; i < 8; i++) {
    info = odt->get_cfg_info(eModule::kAINR_TUNING_BIN,
            AIStage_AIBLEND, i);
    if (info.error == NSCam::TuningUtils::kOK) {
      break;
    }
  }

  if (info.error != NSCam::TuningUtils::kOK) {
    ainrLogE("fail to find path of ainr_tuning.bin");
    return;
  }

  file.open(info.file_path.c_str());
  if (!file) {
    ainrLogE("fail to read file:%s", info.file_path.c_str());
  }
}

static void odtReadCnt(
    MINT32& capture_frame_cnt,
    MINT32& process_frame_cnt,
    std::ifstream& file) {
  if (!file.is_open()) {
    return;
  }

  std::string str;
  std::getline(file, str);

  if (sscanf(str.c_str(), "capture_cnt=%d, process_cnt=%d",
              &capture_frame_cnt, &process_frame_cnt) <= 0) {
    ainrLogD("fail to parse capture_cnt/process_cnt");
  } else {
    ainrLogD("capture_cnt:%d, process_cnt:%d",
            capture_frame_cnt, process_frame_cnt);
  }
}

static void odtReadIdx(
    std::list<MINT32>& l_frame_idx,
    std::ifstream& file) {
  if (!file.is_open()) {
    return;
  }

  // parse l_frame_idx_
  std::string str;
  std::stringstream str_str;

  std::getline(file, str);
  str_str << str;
  while (!str_str.eof()) {
    std::string temp_str;
    int temp_int;
    str_str >> temp_str;
    if (std::stringstream(temp_str) >> temp_int) {
      l_frame_idx.push_back(temp_int);
    }
  }
}

Core::Core()
  : algo_(0)
  , frame_cnt_(-1)
  , capture_frame_cnt_(-1)
  , sensor_id_(-1)
  , flash_(MFALSE)
  , is_rgbw_(MFALSE)
  , is_ufbc_(MFALSE)
  , bpc_en_(false)
  , hal_meta_out_(nullptr)
  , raw_out_(nullptr)
  , base_ccm_matrix_idx_(0)
  , last_frame_idx_(0)
  , unique_key_(-1)
  , bss_frame_idx_(-1)
  , main_frame_idx_(-1)
  , bayer_order_(0)
  , fr_processor_(nullptr)
  , bss_frame_idx_odt_(-1)
  , is_offline_awb_(false) {
}

Core::~Core() {
  if (imgstream_) {
    imgstream_->uninit();
  }
}

MBOOL Core::init(const Config& cfg) {
  CAM_ULOGM_TAGLIFE("core init");

  algo_ = cfg.algo;
  unique_key_ = cfg.unique_key;
  capture_frame_cnt_ = cfg.capture_frame_cnt;
  frame_cnt_ = cfg.frame_cnt;
  raw_size_ = cfg.raw_size;
  yuv_size_ = cfg.yuv_size;
  me_yuv_size_ = ISwme::queryInputSize(raw_size_, cfg.yuv_size);
  sensor_id_ = cfg.sensor_id;
  bayer_order_ = cfg.bayer_order;
  flash_ = cfg.flash;
  is_rgbw_ = cfg.is_rgbw;
  is_ufbc_ = cfg.is_ufbc;
  hal_meta_out_ = cfg.hal_meta_out;
  raw_out_ = cfg.raw_out;
  last_frame_idx_ = cfg.last_frame_idx;
  base_ccm_matrix_idx_ = cfg.base_ccm_matrix_idx;
  mstm_param_ = cfg.mstm_param;
  is_offline_awb_ = cfg.is_offline_awb;
  fr_processor_ = cfg.fr_processor;

  if (hal_meta_out_ == nullptr) {
    ainrLogF("no hal_meta_out");
  }

  if (raw_out_ == nullptr) {
    ainrLogF("no raw_out");
  }

  {
    MINT32 force_post_proc = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.aicapture.postproc", -1);
    switch (force_post_proc) {
      case 2:
        algo_ |= ICore::Algo::kMSTM;
        break;
      default:
        break;
    }
  }

  // reload ODT data
  odtReadBackPrivate();

  ainrLogI("algo:0x%08x", algo_);

  // create jobQueue
  major_queue_ = std::make_shared<JobQueue<void()>>("AicapMajor");
  minor_queue_ = std::make_shared<JobQueue<void()>>("AicapMinor");

  {
    CAM_ULOGM_TAGLIFE("CaptureOdtUtil create");
    odt_ = std::make_shared<CaptureOdtUtil>(sensor_id_);
  }

  {
    CAM_ULOGM_TAGLIFE("tuning_provider_ init");
    ITuning::InitParam init_param = {
      .sensor_id = sensor_id_,
      .algo = algo_,
      .odt = odt_.get(),
    };
    tuning_provider_ = ITuning::create(init_param);
  }

  // create imgstream_
  {
    CAM_ULOGM_TAGLIFE("imgstream init");

    EIGHTCC user("aiCore");
    imgstream_ = NSImgStream::IImgStream::createInstance(user);
    if (imgstream_ == nullptr) {
      imgstream_ = nullptr;
      ainrLogF("cannot create imgstream");
      return MFALSE;
    }

    NSImgStream::ImgInitParam imgsys_param;
    imgsys_param.mMaxNumOfInflightRequests = 1;
    imgsys_param.mIsCapture = true;
    if (imgstream_->init(imgsys_param) == MFALSE) {
      imgstream_ = nullptr;
      ainrLogF("cannot init imgstream");
      return MFALSE;
    }
  }

  // create warp_processor_
  IWarp::Config warp_cfg {
    .sensor_id = sensor_id_,
  };
  warp_processor_ = IWarp::create(warp_cfg);

  // create fefm_processor_
  IFefm::Config fefm_cfg {
    .size = me_yuv_size_,
    .sensor_id = sensor_id_,
    .imgstream = imgstream_,
  };
  fefm_processor_ = IFefm::create(fefm_cfg);

  // create isp_processor_
  IIsp::Config isp_cfg {
    .sensor_id = sensor_id_,
    .imgstream = imgstream_,
    .odt = odt_,
    .flash = flash_,
  };
  isp_processor_ = IIsp::create(isp_cfg);

  // enable wpeo_buf_pool
  MINT32 wpeo_buf_pool_en = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.ainr.wpeo_pool_en", 1);
  if (wpeo_buf_pool_en) {
    wpeo_buf_pool_ = IReusedBufMgr::create();
  }

  perf_ctrler_ = CapturePerfCtrler::createInstance("aicap",
          CapturePerfCtrler::kBoostCPU | CapturePerfCtrler::kBoostDRAM);

  return MTRUE;
}

MBOOL Core::prepare(const Pack &pack) {
  odtHack(pack);

  // parseMeta
  parseMeta(pack);

  // collect frame idx
  l_frame_idx_.push_back(pack.idx);

  // create frame processor
  FrameProcessor::Config cfg{
    .algo = algo_,
    .frame_cnt = frame_cnt_,
    .frame_idx = pack.idx,
    .flash = flash_,
    .is_rgbw = is_rgbw_,
    .raw = pack.raw,
    .qbin_raw = pack.qbin_raw,
    .mono = pack.mono,
    .yuv = pack.yuv,
    .me_yuv_size = me_yuv_size_,
    .app_meta_in = pack.app_meta_in,
    .hal_meta_in = pack.hal_meta_in,
    .dynamic_meta_in = pack.dynamic_meta_in,
    .app_meta_out = pack.app_meta_out,
    .hal_meta_out = pack.hal_meta_out,
    .isp_processor = isp_processor_,
    .fefm_processor = fefm_processor_,
    .warp_processor = warp_processor_,
    .major_queue = major_queue_,
    .minor_queue = minor_queue_,
    .unique_key = unique_key_,
    .sensor_id = sensor_id_,
    .ev_level = pack.ev_level,
    .tuning_provider = tuning_provider_,
    .wpeo_buf_pool = wpeo_buf_pool_,
    .odt = odt_,
    .perf_ctrler = perf_ctrler_,
    .ob_offset_odt = ob_offset_odt_,
    .ae_setting_odt = &ae_setting_odt_,
    .bayer_order = bayer_order_,
  };

  if (bss_frame_idx_ == pack.idx) {
    bss_pack_ = pack;

    ITuning::PreparePack prepare_pack = {
      .meta = pack.hal_meta_in,
      .bss_frame_idx = bss_frame_idx_,
    };
    tuning_provider_->prepareTuning(prepare_pack);

    bpc_en_ = tuning_provider_->bpc_en();
    ainrLogD("bpc_en_:%u", bpc_en_);
    // Check if the format is BAYER12, if so, enable bpc
    if (pack.raw->getImgFormat() == NSCam::eImgFmt_BAYER12 ||
        pack.raw->getImgFormat() == NSCam::eImgFmt_BAYER12_UNPAK) {
      bpc_en_ = true;
      ainrLogD("BAYER12 raw input, force bpc enable");
    }

    base_frame_processor_ = std::make_shared<BaseFrameProcessor>(cfg);
  } else {
    ref_frame_processor_.push_back(
            std::make_shared<RefFrameProcessor>(cfg));
    ref_pack_.push_back(pack);
  }

  return MTRUE;
}

void Core::parseMeta(const Pack &pack) {
  auto hal_meta = pack.hal_meta_in;

  // parsing bss frame
  MBOOL is_golden = MFALSE;

  // parse golden index
  if (bss_frame_idx_odt_ < 0 &&
      IMetadata::getEntry<MBOOL>(hal_meta,
          MTK_FEATURE_BSS_ISGOLDEN, is_golden)) {
    if (is_golden == MTRUE) {
      if (bss_frame_idx_ >= 0) {
        ainrLogF("two bss_frame_idx_:%d %d", bss_frame_idx_, pack.idx);
      } else {
        bss_frame_idx_ = pack.idx;
        ainrLogD("update bss_frame_idx_:%d", bss_frame_idx_);
      }
    }
  }

  // parsing main_frame_idx_
  main_frame_idx_ = bss_frame_idx_;  // TODO(MTK) fix this
}

void Core::calToneMatrix() {
  if (algo_ & kAinr || algo_ & kAishutter1_0) {
    return;
  }

  AeSetting dst_ae_info;
  if (algo_ & kAishutter2_0) {
    if (base_ccm_matrix_idx_ == UINT8_MAX) {
      ainrLogF("invalid base_ccm_matrix_idx_!!!");
    }

    bool is_dst_ready = false;
    if (base_frame_processor_->frame_idx() == base_ccm_matrix_idx_) {
      dst_ae_info = base_frame_processor_->ae_setting();
      is_dst_ready = true;
    }

    for (auto const& processor : ref_frame_processor_) {
      if (processor->frame_idx() == base_ccm_matrix_idx_) {
        dst_ae_info = processor->ae_setting();
        is_dst_ready = true;
        break;
      }
    }

    if (!is_dst_ready) {
      ainrLogF("no matching dst_ae_info(base_ccm_matrix_idx_:%d)",
          base_ccm_matrix_idx_);
    }
  } else {
    // find normal exposure
    const MINT32 dst_ev = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL;
    dst_ae_info = base_frame_processor_->ae_setting();
    if (dst_ae_info.ev_level != dst_ev) {
      for (auto&& processor : ref_frame_processor_) {
        dst_ae_info = processor->ae_setting();
        if (dst_ae_info.ev_level == dst_ev) {
          break;
        }
      }
    }

    if (dst_ae_info.ev_level != dst_ev) {
      ainrLogF("cannot find frame with ev_level: %d",
              MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL);
    }
  }

  // calculate for base_frame_processor_
  std::vector<int> matrix;
  composer_->calToneMatrix(dst_ae_info,
          base_frame_processor_->ae_setting(), matrix);
  base_frame_processor_->setToneMatrix(matrix);

  for (auto&& processor : ref_frame_processor_) {
    std::vector<int> matrix;
    composer_->calToneMatrix(dst_ae_info, processor->ae_setting(), matrix);
    processor->setToneMatrix(matrix);
  }
}

void Core::prepareFaceRelight() {
  if (fr_processor_ == nullptr) {
    return;
  }

  ainrLogD("init fr_processor_");

  IFaceRelight::Config cfg;
  cfg.skin_yuv_size = yuv_size_;
  cfg.input_yuv_size = raw_size_;
  cfg.output_yuv_size = raw_size_;
  cfg.hal_meta = base_frame_processor_->hal_meta_in();
  cfg.sensor_id = sensor_id_;

  fr_processor_->init(cfg);
}

void Core::prepareComposer() {
  prepareFaceRelight();

  // create frame composer_
  FrameComposer::MSTMParam mstm_param {
    .imgsel_hdr_ratio = mstm_param_.imgsel_hdr_ratio,
    .iso_ne = mstm_param_.iso_ne,
    .iso_se = mstm_param_.iso_se,
    .bv = mstm_param_.bv,
    .ae_comp = mstm_param_.ae_comp,
  };

  FrameComposer::Config cfg{
    .algo = algo_,
    .buf_size = raw_size_,
    .bayer_order = bayer_order_,
    .sensor_id = sensor_id_,
    .flash = flash_,
    .is_rgbw = is_rgbw_,
    .bss_ev_level = base_frame_processor_->ae_setting().ev_level,
    .bss_frame_idx = bss_frame_idx_,
    .frame_cnt = frame_cnt_,
    .tuning_provider = tuning_provider_,
    .isp_processor = isp_processor_,
    .fr_processor = fr_processor_,
    .bss_app_meta_in = base_frame_processor_->app_meta_in(),
    .bss_hal_meta_in = base_frame_processor_->hal_meta_in(),
    .bss_dynamic_meta_in = base_frame_processor_->dynamic_meta_in(),
    .bss_app_meta_out = base_frame_processor_->app_meta_out(),
    .bss_hal_meta_out = base_frame_processor_->hal_meta_out(),
    .out_buffer = raw_out_,
    .mstm_param = mstm_param,
    .is_offline_awb = is_offline_awb_,
    .minor_queue = minor_queue_,
    .major_queue = major_queue_,
    .odt = odt_,
    .perf_ctrler = perf_ctrler_,
  };
  // use base frame ob_offset and dgn_gain
  base_frame_processor_->ob_offset(cfg.ob_offset);
  for (int i = 0; i < 4; i++) {
    cfg.dgn_gain[i] = base_frame_processor_->dgn_gain();
  }
  composer_ = std::make_shared<FrameComposer>(cfg);
}

void Core::aaaDebug() {
#if 0
  auto aaa_debug = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.aicapture.aaa_debug", 0);

  if (aaa_debug == 0) {
    return;
  }
  ainrLogW("aaa debug");
#endif
  std::map<MUINT32, struct AeSetting> info;
  auto checkAeInfo = [&] (const struct AeSetting& in) {
    ainrLogD("[AICAP AE Check] in: %d %d %d %d",
            in.ev_level, in.exposure_time,
            in.sensor_gain, in.dgn_gain);
    // check invalid
    {
      bool valid = ((in.exposure_time > 0) &&
                    (in.sensor_gain > 0) &&
                    (in.dgn_gain > 0));
      if (!valid) {
        ainrLogE("in:%d %d %d %d", in.ev_level,
                in.exposure_time, in.sensor_gain, in.dgn_gain);
        ainrSystemDump("CRDISPATCH_KEY:AICAP AE Invalid");
      }
    }
  };

  checkAeInfo(base_frame_processor_->ae_setting());
  for (auto && processor : ref_frame_processor_) {
    checkAeInfo(processor->ae_setting());
  }
}

MBOOL Core::process(Callback& cb) {
  // Check
  if (frame_cnt_ != (ref_frame_processor_.size() + 1)) {
    ainrLogF("frame cnt:%d, number of ref_frame_processor_:%zu",
            frame_cnt_, ref_frame_processor_.size());
  }

  if (base_frame_processor_ == nullptr) {
    ainrLogF("base_frame_processor_ == nullptr, bss_frame_idx_:%d",
            bss_frame_idx_);
  }

  // Check if AE correct
  aaaDebug();

  prepareComposer();

  // calculate tone alignment matrix
  calToneMatrix();

  // Set output buffer color arrangment
  raw_out_->setColorArrangement(bayer_order_);

  minor_queue_->addJob(std::bind(&FrameComposer::init, composer_.get()));

  remapMultiWB();

  FrameComposer::Pack composer_pack;
  {
    CAM_ULOGM_TAGLIFE("image alignment");

    // Process
    // base_frame_processor_->process
    BaseFrameProcessor::Pack pack = {
      .bpc_en = (bpc_en_ || is_ufbc_),
    };
    base_frame_processor_->process(pack);

    // In order to hide the computing time of general operation
    // invoke general operation with bss frame info here
    if (algo_ & kAinr) {
      FrameComposer::Input bss_in = {
        // raw_buf_ptr would be bpc or not
        .buf = base_frame_processor_->raw_buf_ptr(),
        .mono_buf = base_frame_processor_->mono_buf_ptr(),
        .ae_info = base_frame_processor_->ae_setting(),
        .is_bss = 1,
      };
      bss_in.bss_stride =
        base_frame_processor_->raw_buf_ptr()->getBufStridesInBytes(0);
      if (ref_frame_processor_.size() > 0) {
        bss_in.ref_stride = ref_frame_processor_[0]->wpeo_stride();
      } else {
        bss_in.ref_stride = 0;
      }
      composer_pack.inputs.push_back(bss_in);
      if (fr_processor_) {
        composer_pack.fr_yuv = base_frame_processor_->yuv_buf_ptr();
      }
      ainrLogD("AINR do general operation earlier");
      composer_->preprocessMDLA(composer_pack);
    }
    // ref_frame_processor_->process
    for (auto&& processor : ref_frame_processor_) {
      RefFrameProcessor::Pack pack = {
        .base_tncs = base_frame_processor_->tncs_buf(),
        .base_tnc_y8 = base_frame_processor_->tnc_y8_buf(),
        .base_feo = base_frame_processor_->feo_buf(),
        .bss_dgn_gain = base_frame_processor_->dgn_gain(),
        .bss_fd_info = base_frame_processor_->fd_info(),
        .bss_hal_meta_in = base_frame_processor_->hal_meta_in(),
        .bss_ae_info = base_frame_processor_->ae_setting(),
        .bpc_en = (bpc_en_ || is_ufbc_),
      };
      base_frame_processor_->ob_offset(pack.bss_ob_offset);
      processor->process(pack);
    }

    // AI Color
    ICaptureAIColor::InitParam init_param {
      .halMetadata = base_frame_processor_->hal_meta_in(),
      .appMetadata = base_frame_processor_->app_meta_in(),
      .sensorID = sensor_id_,
    };
    auto ai_color = ICaptureAIColor::createInstance(init_param);
    if (ai_color && ai_color->init()) {
      ICaptureAIColor::ProposeOutParam proposeOutParam = ai_color->propose();
      MSize limitSize = MSize(proposeOutParam.limit_yuv_width,
          proposeOutParam.limit_yuv_height);
      // [TODO] Consider cases without cap YUV but support AIColor
      MSize yuvSize = base_frame_processor_->need_r2y() ? MSize(0, 0)
                        : base_frame_processor_->yuv_buf_ptr()->getImgSize();
      if ((proposeOutParam.enable || proposeOutParam.enable_nr
          || proposeOutParam.enable_ee) &&
          (yuvSize.w > limitSize.w && yuvSize.h > limitSize.h)) {
        ICaptureAIColor::ProcessInParam ai_color_in {
          .image = base_frame_processor_->yuv_buf_ptr(),
        };
        ai_color->process(ai_color_in);
        auto aiColorKey = ICaptureAIColorContainer::push(std::move(ai_color));
        IMetadata::setEntry<MINT32>(base_frame_processor_->hal_meta_in(),
            MTK_FEATURE_CAPTURE_AI_COLOR_KEY, aiColorKey);
      } else {
        ainrLogD("input yuv size (%d x %d) is not supported, AI-color disable. "
            "limit size (%d x %d)", yuvSize.w, yuvSize.h, limitSize.w,
            limitSize.h);
      }
    } else {
      ainrLogE("Create Capture AIColor instance failed or init AIColor fail");
    }
  }

  {
    CAM_ULOGM_TAGLIFE("NRCore process");

    if (!(algo_ & kAinr)) {
      // BSS frame composing
      FrameComposer::Input bss_in = {
        // raw_buf_ptr would be bpc or not
        .buf = base_frame_processor_->raw_buf_ptr(),
        .mono_buf = base_frame_processor_->mono_buf_ptr(),
        .ae_info = base_frame_processor_->ae_setting(),
        .is_bss = 1,
      };
      bss_in.bss_stride =
        base_frame_processor_->raw_buf_ptr()->getBufStridesInBytes(0);
      if (ref_frame_processor_.size() > 0) {
        bss_in.ref_stride = ref_frame_processor_[0]->wpeo_stride();
      } else {
        bss_in.ref_stride = 0;
      }
      composer_pack.inputs.push_back(bss_in);
      if (fr_processor_) {
        composer_pack.fr_yuv = base_frame_processor_->yuv_buf_ptr();
      }
    }

    // Ref frame composing
    for (auto&& processor : ref_frame_processor_) {
      processor->wait();

      FrameComposer::Input ref_in = {
        .buf = processor->raw_buf_ptr(),
        .mono_buf = processor->mono_buf_ptr(),
        .ae_info = processor->ae_setting(),
        .is_bss = 0,
      };
      composer_pack.inputs.push_back(ref_in);
    }

    if (!(algo_ & kAinr)) {
      composer_->preprocessMDLA(composer_pack);
    }

    composer_->process(composer_pack);
  }

  setExifInfo();
  dumpTuning();

  // TODO(MTK) refine the timing of calling next capture & release buf
  cb.cbNextCapture();
  cb.cbReleaseBuf();

  return MTRUE;
}

// The EXIF data is written into hal_meta_out_, however, we need to write
// 3A EXIF with bss frame for AIHDR case. Use EXIF of bss frame and copy
// MFNR EXIF from hal_meta_out_.
void Core::setExifInfo() {
  IMetadata::Memory mfnr_exif;
  IMetadata exif_meta;

  // parse MFNR_EXIF from hal_meta_out_
  {
    IMetadata main_exif_meta;
    if (!IMetadata::getEntry<IMetadata>(hal_meta_out_,
                MTK_3A_EXIF_METADATA, main_exif_meta)) {
      ainrLogE("No MTK_3A_EXIF_METADATA in bss hal_meta_out");
      return;
    }
    if (!IMetadata::getEntry<IMetadata::Memory>(&main_exif_meta,
                MTK_MF_EXIF_DBGINFO_MF_DATA, mfnr_exif)) {
      ainrLogE("No MTK_MF_EXIF_DBGINFO_MF_DATA in main MTK_3A_EXIF_METADATA");
      return;
    }
  }

  // update MFNR_EXIF into MTK_3A_EXIF_METADATA of hal_meta_in (exif_meta)
  if (!IMetadata::getEntry<IMetadata>(base_frame_processor_->hal_meta_in(),
              MTK_3A_EXIF_METADATA, exif_meta)) {
    ainrLogE("No MTK_3A_EXIF_METADATA in bss hal_meta_in");
    return;
  } else {
    IMetadata::setEntry<IMetadata::Memory>(&exif_meta,
            MTK_MF_EXIF_DBGINFO_MF_DATA, mfnr_exif);
  }

  std::map<MUINT32, MUINT32> data;
  data[MF_TAG_AINR_EN] = algo_;
  data[MFNR_CAPTURE_M] = capture_frame_cnt_;
  data[MFNR_PROCESSING_NUMBER] = frame_cnt_;

  DebugExifUtils::setDebugExif(DebugExifUtils::DebugExifType::DEBUG_EXIF_MF,
          static_cast<MUINT32>(MTK_MF_EXIF_DBGINFO_MF_KEY),
          static_cast<MUINT32>(MTK_MF_EXIF_DBGINFO_MF_DATA),
          data, &exif_meta);

  // TODO(MTK): hack for AWB, refine this
  // parse AWB_DEBUG_INFO_T/AWB_DEBUG_DATA_T from last_hal_meta_in_
  if (last_frame_idx_ != UINT8_MAX) {
    IMetadata::Memory aaa_exif_mem;
    IMetadata::Memory last_aaa_exif_mem;

    IMetadata* last_hal_meta_in = nullptr;
    if (base_frame_processor_->frame_idx() == last_frame_idx_) {
      last_hal_meta_in = base_frame_processor_->hal_meta_in();
    }

    if (!last_hal_meta_in) {
      for (auto const& ref_frame_processor : ref_frame_processor_) {
        if (ref_frame_processor->frame_idx() == last_frame_idx_) {
          last_hal_meta_in = ref_frame_processor->hal_meta_in();
          break;
        }
      }
    }

    IMetadata last_exif_meta;
    if (!IMetadata::getEntry<IMetadata>(last_hal_meta_in,
          MTK_3A_EXIF_METADATA, last_exif_meta)) {
      ainrLogE("No MTK_3A_EXIF_METADATA in last_hal_meta_in");
      goto lbExit;
    }

    if (!IMetadata::getEntry<IMetadata::Memory>(&last_exif_meta,
          MTK_3A_EXIF_DBGINFO_ISP_DATA, last_aaa_exif_mem)) {
      ainrLogE("No MTK_3A_EXIF_DBGINFO_ISP_DATA in MTK_3A_EXIF_METADATA "
          "(last_hal_meta_in_)");
      goto lbExit;
    }

    if (!IMetadata::getEntry<IMetadata::Memory>(&exif_meta,
          MTK_3A_EXIF_DBGINFO_ISP_DATA, aaa_exif_mem)) {
      ainrLogE("No MTK_3A_EXIF_DBGINFO_ISP_DATA in MTK_3A_EXIF_METADATA");
      goto lbExit;
    } else {
      if (last_aaa_exif_mem.size() != sizeof(AAA_DEBUG_INFO2_T)) {
        ainrLogE("last_aaa_exif_mem size mismatch memory/struct(%zu, %zu)",
            last_aaa_exif_mem.size(), sizeof(AAA_DEBUG_INFO2_T));
        goto lbExit;
      }

      if (aaa_exif_mem.size() != sizeof(AAA_DEBUG_INFO2_T)) {
        ainrLogE("aaa_exif_mem size mismatch memory/struct(%zu, %zu)",
            aaa_exif_mem.size(), sizeof(AAA_DEBUG_INFO2_T));
        goto lbExit;
      }

      auto last_aaa_exif = reinterpret_cast<const AAA_DEBUG_INFO2_T*>(
          last_aaa_exif_mem.array());
      auto aaa_exif = reinterpret_cast<AAA_DEBUG_INFO2_T*>(
          aaa_exif_mem.editArray());

      aaa_exif->rAWBDebugInfo = last_aaa_exif->rAWBDebugInfo;
      aaa_exif->rAWBDebugData = last_aaa_exif->rAWBDebugData;

      IMetadata::setEntry<>(&exif_meta,
          MTK_3A_EXIF_DBGINFO_ISP_DATA, aaa_exif_mem);
    }
  }

lbExit:
  IMetadata::setEntry<IMetadata>(hal_meta_out_,
          MTK_3A_EXIF_METADATA, exif_meta);
}

void Core::dumpTuning() {
  string log = "";
  std::vector<std::pair<MUINT32, string>> frame_log;

  // dump golden idx
  log = log + "capture_cnt=" + to_string(capture_frame_cnt_) +
        ", process_cnt=" + to_string(frame_cnt_) + "\n";

  // dump bss frame idx
  log = log + "BSS golden index=" + to_string(bss_frame_idx_) + "\n";

  // dump frame idx
  log = log + "frame_idx= ";
  for (auto const& frame_idx : l_frame_idx_) {
    log = log + to_string(frame_idx) + ' ';
  }
  log = log + "\n";

  // dump algo
  log = log + "algo=" + to_string(algo_) + "\n";

  // dump is_offline_awb
  log = log + "is_offline_awb=" + to_string(is_offline_awb_) + "\n";

  // dump base_ccm_matrix_idx_
  log = log + "Base CCM Matrix Idx=" +
      to_string(base_ccm_matrix_idx_) + "\n";

  // dump APU in sequence
  log = log + "sequence=";
  log = log + to_string(base_frame_processor_->frame_number()) + ", ";
  for (auto&& processor : ref_frame_processor_) {
    log = log + to_string(processor->frame_number()) + ", ";
  }
  log = log + "\n";

  // dump ob offset
  MINT32 ob[4];
  base_frame_processor_->ob_offset(ob);
  log = log + "OB ofst=" +
        to_string(ob[0]) + ", "+ to_string(ob[1]) + ", " +
        to_string(ob[2]) + ", "+ to_string(ob[3]) + "\n";

  // dump swme version
  log = log + "SWME version=";
  if (ref_frame_processor_.size()) {
    log = log + ref_frame_processor_[0]->swme_version();
  }
  log = log + "\n";

#define DUMP_PROCESSOR(PROCESSOR)                                     \
{                                                                     \
  string str;                                                         \
  str = str + "index=" + to_string(PROCESSOR->frame_idx()) + ", ";    \
  auto info = PROCESSOR->ae_setting();                                \
  str = str + "exp=" + to_string(info.exposure_time) + ", ";          \
  str = str + "sensorG=" + to_string(info.sensor_gain) + ", ";        \
  str = str + "dgnG=" + to_string(info.dgn_gain) + ", ";              \
  str = str + "evType=" + to_string(info.ev_level) + ", ";            \
  str = str + "lv=" + to_string(info.lv) + ", ";                      \
  str = str + "hdrRatio=" + to_string(info.hdr_ratio) + ", ";         \
                                                                      \
  auto matrix = PROCESSOR->ccm_matrix();                              \
  str = str + "toneMatrix: ";                                         \
  for (auto i = 0; i < matrix->size(); ++i) {                         \
    str = str + to_string((*matrix)[i]) + ", ";                       \
  }                                                                   \
  str += "\n";                                                        \
  frame_log.push_back(                                                \
          std::pair<MUINT32, string>(PROCESSOR->frame_idx(), str));   \
}

  // dump AE info/toneMatrix
  DUMP_PROCESSOR(base_frame_processor_);
  for (auto&& processor : ref_frame_processor_) {
    DUMP_PROCESSOR(processor);
  }

  std::sort(frame_log.begin(), frame_log.end(),
          [](const auto &in1, const auto &in2) -> bool {
            return (in1.first < in2.first);
          });
  for (auto && l : frame_log) {
    log += l.second;
  }

  DumpData data(eModule::kAINR_TUNING_BIN,
      AIStage_AIBLEND, sensor_id_);
  CaptureNddProvider::dump(
      LOG_TAG, *(base_frame_processor_->hal_meta_in()),
      reinterpret_cast<const void*>(log.c_str()), log.length(), data);
}

void Core::odtHack(const Pack &pack) {
  if (odt_->is_enable() == 0) {
    return;
  }

  auto hal_meta = pack.hal_meta_in;

  // update MTK_FEATURE_CAPTURE_SUB
  MINT64 sub_feature = NSCam::NSPipelinePlugin::MTK_SUB_FEATURE_NON;
  if (algo_ & ICore::Algo::kAishutter2_0) {
    if (algo_ & ICore::Algo::kMSTM) {
      sub_feature |= NSCam::NSPipelinePlugin::MTK_SUB_FEATURE_HDR;
    }
  }

  if (algo_ & ICore::Algo::kFR) {
    sub_feature |= NSCam::NSPipelinePlugin::MTK_SUB_FEATURE_AIFR;
  }
  IMetadata::setEntry<MINT64>(
      hal_meta, MTK_FEATURE_CAPTURE_SUB, sub_feature);

  // update MTK_TUNING_FEATURE_CAPTURE_HINT
  auto mapper = MTKFeatureMapper::getInstance();
  mapper->updateMtkTuningFeatureIndex(
      hal_meta, false, eMappingScenario_Capture,
      eSensorComb_Single, LOG_TAG);

  // update MTK_HAL_REQUEST_INDEX_BSS into bss_frame_idx_odt_ for LPNR
  IMetadata::setEntry<MINT32>(
      hal_meta, MTK_HAL_REQUEST_INDEX_BSS, bss_frame_idx_odt_);
}

void Core::odtReadBackPrivate() {
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(sensor_id_);

  if (odt->is_enable() == 0) {
    return;
  }

  std::ifstream file;
  odtReadFile(file, odt.get());

  if (!file.is_open()) {
    return;
  }

  // parse capture_frame_cnt_/frame_cnt_
  odtReadCnt(capture_frame_cnt_, frame_cnt_, file);

  // parse bss_frame_idx_odt_
  {
    std::string str;
    std::getline(file, str);
    if (sscanf(str.c_str(), "BSS golden index=%d",
                &bss_frame_idx_odt_) <= 0) {
      ainrLogD("fail to parse bss_frame_idx_odt_");
    } else {
      ainrLogD("bss_frame_idx_odt_:%d", bss_frame_idx_odt_);
    }
    bss_frame_idx_ = bss_frame_idx_odt_;
    ainrLogD("update bss index from odt:%d", bss_frame_idx_);
  }

  // bypass odtReadIdx
  {
    std::string str;
    std::getline(file, str);
  }

  // parse algo_
  {
    std::string str;
    std::getline(file, str);
    if (sscanf(str.c_str(), "algo=%d", &algo_) <= 0) {
      ainrLogD("fail to parse algo_");
    } else {
      ainrLogD("algo_:0x%08x", algo_);
    }
  }

  // parse is_offline_awb_
  {
    std::string str;
    std::getline(file, str);
    if (sscanf(str.c_str(), "is_offline_awb=%d", &is_offline_awb_) <= 0) {
      ainrLogD("fail to parse is_offline_awb_");
    } else {
      ainrLogD("is_offline_awb_:%d", is_offline_awb_);
    }
  }

  // parse base_ccm_matrix_idx_
  {
    std::string str;
    std::getline(file, str);
    if (sscanf(str.c_str(), "Base CCM Matrix Idx=%d",
        &base_ccm_matrix_idx_) <= 0) {
      ainrLogD("fail to parse base_ccm_matrix_idx_");
    } else {
      ainrLogD("base_ccm_matrix_idx_:%d", base_ccm_matrix_idx_);
    }
  }

  // bypass APU in sequence
  {
    std::string str;
    std::getline(file, str);
  }

  // parse ob_offset_odt_
  {
    std::string str;
    std::getline(file, str);
    if (sscanf(str.c_str(), "OB ofst=%d, %d, %d, %d",
                &ob_offset_odt_[0], &ob_offset_odt_[1],
                &ob_offset_odt_[2], &ob_offset_odt_[3]) <= 0) {
      ainrLogD("fail to parse ob_offset_odt_");
    } else {
      ainrLogD("ob_offset_odt_:%d, %d, %d, %d",
              ob_offset_odt_[0], ob_offset_odt_[1],
              ob_offset_odt_[2], ob_offset_odt_[3]);
    }
  }

  // parse swme version
  {
    std::string str;
    std::getline(file, str);
  }

  {
    std::string str;
    while (std::getline(file, str)) {
      MINT32 idx;
      struct AeSetting info{};
      if (sscanf(str.c_str(), "index=%d, exp=%d, "
                  "sensorG=%d, dgnG=%d, "
                  "evType=%d, lv=%d, hdrRatio=%u, ",
                  &idx, &info.exposure_time,
                  &info.sensor_gain, &info.dgn_gain, &info.ev_level,
                  &info.lv, &info.hdr_ratio) >= 0) {
        ae_setting_odt_.emplace_back();
        auto &pair = ae_setting_odt_.back();
        pair.first = idx;
        pair.second = info;
      } else {
        break;
      }
    }
    for (auto && pair : ae_setting_odt_) {
      ainrLogD("index=%d, exp=%d, sensorG=%d, dgnG=%d, "
               "evType=%d, lv=%d, hdrRatio=%u, ", pair.first,
               pair.second.exposure_time,
               pair.second.sensor_gain, pair.second.dgn_gain,
               pair.second.ev_level, pair.second.lv, pair.second.hdr_ratio);
    }
  }

  file.close();
}

void Core::remapMultiWB() {
  if (algo_ & kAishutter2_0) {
    return;
  }

  // create IHal3AFlowCtrl
  auto hal3a_flow_ctrl = mtk::hal3a::IHal3AFlowCtrl::createInstance(sensor_id_);
  if (!hal3a_flow_ctrl) {
    ainrLogE("Create Hal3AFlowCtrl fail while remapping multi-wb!");
    return;
  }
  // create mtk_awb_remap_info & fill in
  mtk::hal3a::mtk_wb_remap_info remap_info;
  remap_info.hdr_en = (algo_ & kAinr)? 0 : 1;
  remap_info.sensor_idx = sensor_id_;
  if (algo_ & kAinr) {
    remap_info.bit_depth = 15;
  } else {
    ainrLogF("Unexpected ai algo: %u", algo_);
  }

  IMetadata* bss_meta = base_frame_processor_->hal_meta_in();
  {
    IMetadata::Memory memory;
    if (IMetadata::getEntry<IMetadata::Memory>(
      bss_meta, MTK_PROCESSOR_CAMINFO, memory)) {
      if (memory.size() != sizeof(mtk::isphal::v1_0::IspPerframeControl)) {
        ainrLogF("IspPerframeControl size mismatch memory/struct(%zu/%zu)",
          memory.size(), sizeof(mtk::isphal::v1_0::IspPerframeControl));
      }
      auto info = reinterpret_cast<
        const mtk::isphal::v1_0::IspPerframeControl*>(memory.array());
      remap_info.bss_awbgain_r = info->awb_info.pgn.i4R;
      remap_info.bss_awbgain_g = info->awb_info.pgn.i4G;
      remap_info.bss_awbgain_b = info->awb_info.pgn.i4B;
      memcpy(&remap_info.bss_debug_info, info->awb_info.debug_info,
        sizeof(remap_info.bss_debug_info));
    } else {
      ainrLogF("remap-multiWB: get entry MTK_PORCESSOR_CAMINFO fail!");
    }
  }
  // se、ne iso/shutter
  if (algo_ & kAinr) {
    remap_info.se_iso = 0;
    remap_info.se_shutter = 0;
    remap_info.ne_iso = 0;
    remap_info.ne_shutter = 0;
  } else {
    const auto& baseAESetting = base_frame_processor_->ae_setting();
    if (baseAESetting.ev_level == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT) {
      remap_info.se_iso = baseAESetting.iso;
      remap_info.se_shutter = baseAESetting.exposure_time;
      for (auto&& processor : ref_frame_processor_) {
        const auto& refAESetting = processor->ae_setting();
        if (refAESetting.ev_level == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL) {
          remap_info.ne_iso = refAESetting.iso;
          remap_info.ne_shutter = refAESetting.exposure_time;
          break;
        }
      }
    } else {
      remap_info.ne_iso = baseAESetting.iso;
      remap_info.ne_shutter = baseAESetting.exposure_time;
      for (auto&& processor : ref_frame_processor_) {
        const auto& refAESetting = processor->ae_setting();
        if (refAESetting.ev_level == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT) {
          remap_info.se_iso = refAESetting.iso;
          remap_info.se_shutter = refAESetting.exposure_time;
          break;
        }
      }
    }
  }
  ainrLogD("multi wb remap info: hdr_en(%d), sensor_idx(%d), se_iso(%d), "
           "se_shutter(%d), ne_iso(%d), ne_shutter(%d), bit_depth(%d), "
           "awb_gain(R:%d, G:%d, B:%d)",
           remap_info.hdr_en, remap_info.sensor_idx, remap_info.se_iso,
           remap_info.se_shutter, remap_info.ne_iso, remap_info.ne_shutter,
           remap_info.bit_depth, remap_info.bss_awbgain_r,
           remap_info.bss_awbgain_g, remap_info.bss_awbgain_b);

  // invoke remap function
  hal3a_flow_ctrl->GetMultiWBRemapping(remap_info, bss_meta);
}

MVOID ICore::odtReadBack(
    MINT32& process_frame_cnt,
    std::list<MINT32>& l_frame_idx,
    const MINT32& sensor_id) {
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(sensor_id);

  if (!odt->is_enable()) {
    return;
  }

  std::ifstream file;
  odtReadFile(file, odt.get());

  MINT32 capture_frame_cnt;
  odtReadCnt(capture_frame_cnt, process_frame_cnt, file);

  {
    // bypass odtReadGolden
    std::string str;
    std::getline(file, str);
  }

  odtReadIdx(l_frame_idx, file);

  if (file.is_open()) {
    file.close();
  }
}

std::shared_ptr<ICore> ICore::create() {
  return std::make_shared<Core>();
}

};  // namespace aicapture
};  // namespace NSCam
