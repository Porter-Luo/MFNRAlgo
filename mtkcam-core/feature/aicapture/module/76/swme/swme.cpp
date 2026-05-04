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

#define LOG_TAG "aicapture_swme"

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>

#include <memory>
#include <string>

#include "./aicap_idx_struct_ext.h"
#include "./log.h"

#include "include/swme.h"

#define BUF_CLIENT "aicap"
#define NDD_STAGE AIStage_SWME

#define ALIGN_128(v) ((v + 127) & (~127))

using mcam::IImageBuffer;
using mcam::IImageBufferAllocator;
using mcam::eBUFFER_USAGE_SW_MASK;
using mcam::eBUFFER_USAGE_HW_CAMERA_MASK;

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eModule;

namespace NSCam {
namespace aicapture {

Swme::Swme(const Config &cfg)
  : processor_(nullptr) {
  CAM_ULOGM_TAGLIFE("create Swme");

  cfg_ = cfg;

  MFBLL_FEATURE_ENUM type = None;
  if (cfg.algo & ICore::Algo::kAishutter2_0) {
    type = AIS2;
  } else {
    type = MFNR;
  }

  processor_ = decltype(processor_)(IMfbll::createInstance(
              IDRV_MFBLL_OBJ_SW, type),
          [](IMfbll* p) {p->destroyInstance();});
}

void Swme::init() {
  // init processor_
  processor_init_param.Proc1_imgW = cfg_.yuv_size.w;
  processor_init_param.Proc1_imgH = cfg_.yuv_size.h;
  processor_init_param.core_num = 4;
  processor_init_param.Proc1_DSUS_mode = 0;

  if (processor_->MfbllInit(&processor_init_param, nullptr)) {
    ainrLogF("Fail to init processor");
  }

  processor_set_info_.Proc1_me_wpe_np1_mode = 0;
  if (processor_->MfbllFeatureCtrl(IMFBLL_FTCTRL_GET_PROC_INFO,
                                   &processor_set_info_,
                                   &processor_get_info_)) {
    ainrLogF("Fail to get info");
  }

  if (cfg_.homo_only) {
    processor_set_info_.Proc1_ME_force_mode = 2;
    ainrLogD("set SWME into homo only");
  }

  // get version info
  {
    struct IMFBLL_VerInfo info;
    processor_->MfbllFeatureCtrl(IMFBLL_FTCTRL_GET_VERSION, nullptr, &info);
    version_ = std::string(info.rMainVer) + "_" +
               std::string(info.rSubVer) + "_" +
               std::string(info.rPatchVer);
  }

  ainrLogD("working buf:%u, mv:%dx%d, warp:%dx%d version:%s",
           processor_get_info_.Ext_mem_size,
           processor_get_info_.MV_width,
           processor_get_info_.MV_height,
           processor_get_info_.WpeMap_width,
           processor_get_info_.WpeMap_height,
           version_.c_str());

  // allocate buffer here
  {
    CAM_ULOGM_TAGLIFE("allocate meWork");
    wm_size_ = processor_get_info_.Ext_mem_size;
    wm_ = std::unique_ptr<char[]>(new char[wm_size_]{0});
  }

  {
    CAM_ULOGM_TAGLIFE("allocate meMv");
    mv_size_ = processor_get_info_.MV_width *
           processor_get_info_.MV_height * 4;
    mv_ = std::unique_ptr<char[]>(new char[mv_size_]{0});
  }

  {
    std::lock_guard<std::mutex> lk(lock_);
    init_ = MTRUE;
  }
  cv_.notify_all();
}

MBOOL Swme::process(const Pack &pack) {
  waitInit();
  IMFBLL_SET_PROC_INFO_STRUCT &info = processor_set_info_;

  info.workbuf_addr = reinterpret_cast<MUINT8*>(wm_.get());
  info.buf_size = wm_size_;
  info.Proc1_base = reinterpret_cast<MUINT8*>(pack.base->getBufVA(0));
  info.Proc1_ref  = reinterpret_cast<MUINT8*>(pack.ref->getBufVA(0));
  info.Proc1_width = pack.base->getImgSize().w;
  info.Proc1_height = pack.base->getImgSize().h;
  info.Proc1_me_wpe_image_width = cfg_.raw_size.w / 2;
  info.Proc1_me_wpe_image_height = cfg_.raw_size.h / 2;
  processor_set_info_.Proc1_me_wpe_np1_mode = 0;
  info.Proc1_ImgFmt = IPROC1_FMT_Y;

  info.Proc1_ME_top_mode = 1;  // means AINR
  if (pack.is_rgbw) {
    info.Proc1_ME_RGBW_MODE = 1;
  } else {
    info.Proc1_ME_RGBW_MODE = 0;
  }
  info.Proc1_me_wpe_stride = pack.warp_map->getBufStridesInBytes(0);
  info.Proc1_FD_image_width = cfg_.raw_size.w;
  info.Proc1_FD_image_height = cfg_.raw_size.h;

  ainrLogD("width/height:%dx%d me_wpe_width/height:%dx%d "
           "fd_width/height: %dx%d map w/h/s: %u/%u/%u",
           info.Proc1_width, info.Proc1_height,
           info.Proc1_me_wpe_image_width, info.Proc1_me_wpe_image_height,
           info.Proc1_FD_image_width, info.Proc1_FD_image_height,
           processor_get_info_.WpeMap_width,
           processor_get_info_.WpeMap_height,
           info.Proc1_me_wpe_stride);

  // eye information is not used so far

  // face info
  if (pack.fd_info->fd_cnt > 0) {
    const auto &rect = pack.fd_info->fd[0].rect_in_tg;
    info.Proc1_Ref_FDROI_X0 = rect.p.x;
    info.Proc1_Ref_FDROI_Y0 = rect.p.y;
    info.Proc1_Ref_FDROI_X1 = rect.p.x + rect.s.w;
    info.Proc1_Ref_FDROI_Y1 = rect.p.y + rect.s.h;
  }
  if (pack.bss_fd_info->fd_cnt > 0) {
    const auto &rect = pack.bss_fd_info->fd[0].rect_in_tg;
    info.Proc1_Bst_FDROI_X0 = rect.p.x;
    info.Proc1_Bst_FDROI_Y0 = rect.p.y;
    info.Proc1_Bst_FDROI_X1 = rect.p.x + rect.s.w;
    info.Proc1_Bst_FDROI_Y1 = rect.p.y + rect.s.h;
  }

  // ae info
  info.Proc1_base_ae_dgn_gain = pack.bss_ae_info.dgn_gain;
  info.Proc1_base_ae_exposure_time = pack.bss_ae_info.exposure_time;
  info.Proc1_base_ae_sensor_gain = pack.bss_ae_info.sensor_gain;
  info.Proc1_ref_ae_dgn_gain = pack.ae_info.dgn_gain;
  info.Proc1_ref_ae_exposure_time = pack.ae_info.exposure_time;
  info.Proc1_ref_ae_sensor_gain = pack.ae_info.sensor_gain;

  info.Proc1_HG_info_en = 1;
  info.HGInfo = *(reinterpret_cast<IMFBLL_HG_Info*>(pack.hg_result));

  cfg_.tuning_provider->getSWMETuning(info);

  // read back processor_set_info_
  odtReadBack(pack.frame_idx);

  if (processor_->MfbllFeatureCtrl(IMFBLL_FTCTRL_SET_PROC_INFO,
                                   &processor_set_info_, nullptr)) {
    ainrLogF("Fail to set info");
  }

  IMFBLL_PROC1_OUT_STRUCT out_param = {
    .pu1MV = reinterpret_cast<MUINT8*>(mv_.get()),
    .pi4WpeMapX = reinterpret_cast<MINT32*>(pack.warp_map->getBufVA(0)),
    .pi4WpeMapY = reinterpret_cast<MINT32*>(pack.warp_map->getBufVA(1)),
    .u4WpeMapSize = static_cast<MUINT32>(pack.warp_map->getBufSizeInBytes(0)),
    .u4MVSize = static_cast<MUINT32>(mv_size_),
  };
  if (pack.is_rgbw) {
    if (pack.mono_warp_map == nullptr) {
      ainrLogF("Mono warp map is null in RGBW flow");
    }
    out_param.pi4MonoWpeMapX =
      reinterpret_cast<MINT32*>(pack.mono_warp_map->getBufVA(0));
    out_param.pi4MonoWpeMapY =
      reinterpret_cast<MINT32*>(pack.mono_warp_map->getBufVA(1));
  }

  {
    CAM_ULOGM_TAGLIFE("doSWME");

    ainrLogD("swme process+");
    auto ret = processor_->MfbllMain(IMFBLL_PROC1, nullptr, &out_param);
    ainrLogD("swme process-");
  }

  {
    // NDD
    {
      DumpData data(eModule::kSWME_OUT, NDD_STAGE, cfg_.sensor_id);
      CaptureNddProvider::dump(
          LOG_TAG, *cfg_.hal_meta_in,
          reinterpret_cast<void*>(&out_param),
          sizeof(IMFBLL_PROC1_OUT_STRUCT),
          data);
    }

    {
      DumpData data(eModule::kSWME_PARAM, NDD_STAGE, cfg_.sensor_id);
      CaptureNddProvider::dump(
          LOG_TAG, *cfg_.hal_meta_in,
          reinterpret_cast<void*>(&processor_set_info_),
          sizeof(IMFBLL_SET_PROC_INFO_STRUCT),
          data);
    }
  }

  pack.warp_map->syncCache(mcam::eCACHECTRL_FLUSH);
  if (pack.is_rgbw) {
    pack.mono_warp_map->syncCache(mcam::eCACHECTRL_FLUSH);
  }

  return MTRUE;
}

void Swme::odtReadBack(MINT32 frame_idx) {
  if (cfg_.odt->is_enable() == 0) {
    return;
  }

  IMFBLL_SET_PROC_INFO_STRUCT odt_in;
  cfg_.odt->readData(&odt_in, sizeof(IMFBLL_SET_PROC_INFO_STRUCT),
          eModule::kSWME_PARAM, NDD_STAGE, frame_idx);

  // overwrite processor_set_info_
  processor_set_info_.Proc1_Bst_FDROI_X0 = odt_in.Proc1_Bst_FDROI_X0;
  processor_set_info_.Proc1_Bst_FDROI_Y0 = odt_in.Proc1_Bst_FDROI_Y0;
  processor_set_info_.Proc1_Bst_FDROI_X1 = odt_in.Proc1_Bst_FDROI_X1;
  processor_set_info_.Proc1_Bst_FDROI_Y1 = odt_in.Proc1_Bst_FDROI_Y1;
  processor_set_info_.Proc1_Ref_FDROI_X0 = odt_in.Proc1_Ref_FDROI_X0;
  processor_set_info_.Proc1_Ref_FDROI_Y0 = odt_in.Proc1_Ref_FDROI_Y0;
  processor_set_info_.Proc1_Ref_FDROI_X1 = odt_in.Proc1_Ref_FDROI_X1;
  processor_set_info_.Proc1_Ref_FDROI_Y1 = odt_in.Proc1_Ref_FDROI_Y1;

  processor_set_info_.Proc1_base_ae_dgn_gain =
      odt_in.Proc1_base_ae_dgn_gain;
  processor_set_info_.Proc1_base_ae_exposure_time =
      odt_in.Proc1_base_ae_exposure_time;
  processor_set_info_.Proc1_base_ae_sensor_gain =
      odt_in.Proc1_base_ae_sensor_gain;
  processor_set_info_.Proc1_ref_ae_dgn_gain =
      odt_in.Proc1_ref_ae_dgn_gain;
  processor_set_info_.Proc1_ref_ae_exposure_time =
      odt_in.Proc1_ref_ae_exposure_time;
  processor_set_info_.Proc1_ref_ae_sensor_gain =
      odt_in.Proc1_ref_ae_sensor_gain;

  processor_set_info_.HGInfo = odt_in.HGInfo;
}

MBOOL Swme::waitInit() {
  std::unique_lock<std::mutex> lk(lock_);

  if (init_ == MFALSE) {
    ainrLogD("wait+");
    cv_.wait(lk);
    ainrLogD("wait-");
  }

  return MTRUE;
}

Swme::~Swme() {
}

std::shared_ptr<ISwme>
ISwme::create(const Config &cfg) {
  return std::make_shared<Swme>(cfg);
}

#define SWME_W_MAX   1248
#define SWME_W_MIN   992
#define SWME_H_MAX   944
#define SWME_H_MIN   736

MSize calSwmeSize(MSize raw_size) {
  int w = raw_size.w / 4, h = raw_size.h / 4;
  const int w_ceil = SWME_W_MAX, w_floor = SWME_W_MIN;
  const int h_ceil = SWME_H_MAX, h_floor = SWME_H_MIN;
  const int align = 16;

  w = ((w > w_ceil) ? w_ceil : w);
  w = ((w < w_floor) ? w_floor : w);
  w = ((w > (raw_size.w / 2)) ? (raw_size.w / 2) : w);

  h = ((h > h_ceil) ? h_ceil : h);
  h = ((h < h_floor) ? h_floor : h);
  h = ((h > (raw_size.h / 2)) ? (raw_size.h / 2) : h);

  w = (w / align) * align;
  h = (h / align) * align;

  return MSize(w, h);
}

MSize ISwme::queryInputSize(MSize raw_size, MSize yuv_size) {
  MSize output = yuv_size;

  if (output.w == 0 || output.h == 0) {
    ainrLogD("yuv_size is not valid, calSwmeSize");
    output = calSwmeSize(raw_size);
  } else {
    if (output.w < SWME_W_MIN || output.h < SWME_H_MIN) {
      ainrLogF("invalid yuv_size %dx%d",
              output.w, output.h);
    }
  }

  // boundary check
  if (output.w > SWME_W_MAX) {
    output.w = SWME_W_MAX;
  }

  if (output.h > SWME_H_MAX) {
    output.h = SWME_H_MAX;
  }

  ainrLogD("raw:%dx%d, yuv:%dx%d, swme yuv:%dx%d",
          raw_size.w, raw_size.h,
          yuv_size.w, yuv_size.h,
          output.w, output.h);

  return output;
}

};  // namespace aicapture
};  // namespace NSCam
