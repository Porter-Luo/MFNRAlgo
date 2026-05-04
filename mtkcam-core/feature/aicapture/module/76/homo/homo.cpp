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

#define LOG_TAG "aicapture_hg"

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>

#include <memory>

#include "IBuf.h"
#include "./aicap_idx_struct_ext.h"
#include "./log.h"

#include "include/homo.h"

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eCategory;

#define NDD_STAGE AIStage_SWME

namespace NSCam {
namespace aicapture {

Homo::Homo(const Config &cfg) {
  CAM_ULOGM_TAGLIFE("create Homo");

  cfg_ = cfg;

  hg_processor_ = decltype(hg_processor_)(MTKHG::createInstance(DRV_HG_OBJ_SW),
          [](MTKHG* p) {p->destroyInstance();});

  if (hg_processor_ == nullptr) {
    ainrLogF("cannot create MTKHG");
    return;
  }
}

void Homo::init() {
  hg_processor_->HGInit(nullptr, nullptr);

  // get information
  HG_GET_PROC_INFO_IN_STRUCT get_info_in;
  HG_GET_PROC_INFO_OUT_STRUCT get_info_out;
  get_info_in.i4MaxFP = cfg_.feo_size.w * cfg_.feo_size.h / 40;
  hg_processor_->HGFeatureCtrl(HG_FTCTRL_GET_PROC_INFO,
          &get_info_in, &get_info_out);

  {
    wm_size_ = get_info_out.i4ReqWMSize;
    wm_ = std::unique_ptr<char[]>(new char[wm_size_]{0});
    ainrLogD("allocate wm size = %u", wm_size_);
  }

  {
    std::lock_guard<std::mutex> lk(lock_);
    init_ = MTRUE;
  }
  cv_.notify_all();
}

MBOOL Homo::process(const Pack& pack) {
  waitInit();
  //  set proc
  HG_SET_PROC_INFO_IN_STRUCT set_info_in;

  set_info_in.pvWM = reinterpret_cast<void*>(wm_.get());
  set_info_in.i4WMSize = wm_size_;
  hg_processor_->HGFeatureCtrl(HG_FTCTRL_SET_PROC_INFO,
          &set_info_in, nullptr);

  // process
  HG_PROC1_IN_STRUCT proc_in;

  // set invalid before CPU usage
  pack.base_feo->syncCache(mcam::eCACHECTRL_INVALID);
  pack.ref_feo->syncCache(mcam::eCACHECTRL_INVALID);
  pack.base_fmo->syncCache(mcam::eCACHECTRL_INVALID);
  pack.ref_fmo->syncCache(mcam::eCACHECTRL_INVALID);

  proc_in.pi2BaseFe = reinterpret_cast<MINT16*>(pack.base_feo->getBufVA(0));
  proc_in.pi2NewFe = reinterpret_cast<MINT16*>(pack.ref_feo->getBufVA(0));
  proc_in.pi2BaseFm = reinterpret_cast<MINT16*>(pack.base_fmo->getBufVA(0));
  proc_in.pi2NewFm = reinterpret_cast<MINT16*>(pack.ref_fmo->getBufVA(0));

  proc_in.i4ImageWidth = pack.yuv_size.w;
  proc_in.i4ImageHeight = pack.yuv_size.h;

#define SET_ROI(ROI, RECT, XRATIO, YRATIO) \
{                                          \
  ROI.valid = 1;                           \
  ROI.x0 = XRATIO * RECT.p.x;              \
  ROI.y0 = YRATIO * RECT.p.y;              \
  ROI.x1 = XRATIO * (RECT.p.x + RECT.s.w); \
  ROI.y1 = YRATIO * (RECT.p.y + RECT.s.h); \
}

  const float x_ratio = 1.0 * pack.yuv_size.w / pack.raw_size.w;
  const float y_ratio = 1.0 * pack.yuv_size.h / pack.raw_size.h;

  MRect bg(MPoint(0, 0),
           MPoint(proc_in.i4ImageWidth-1,
                  proc_in.i4ImageHeight-1));
  SET_ROI(proc_in.backgroundROI, bg, 1, 1);

  if (pack.fd_info->fd_cnt > 0) {
    const int cnt = ((pack.fd_info->fd_cnt > 2) ? 2 : pack.fd_info->fd_cnt);
    for (auto i = 0; i < cnt; ++i) {
      auto &rect = pack.fd_info->fd[i].rect_in_tg;
      auto &roi = proc_in.refFaceROI[i];
      SET_ROI(roi, rect, x_ratio, y_ratio);
    }
  }

  if (pack.bss_fd_info->fd_cnt > 0) {
    const int cnt = ((pack.bss_fd_info->fd_cnt > 2) ?
            2 : pack.bss_fd_info->fd_cnt);
    for (auto i = 0; i < cnt; ++i) {
      auto &rect = pack.bss_fd_info->fd[i].rect_in_tg;
      auto &roi = proc_in.baseFaceROI[i];
      SET_ROI(roi, rect, x_ratio, y_ratio);
    }
  }

  ainrLogD("raw:(%d,%d) image:(%d,%d) bg roi:(%d,%d,%d,%d)",
          pack.raw_size.w, pack.raw_size.h,
          proc_in.i4ImageWidth, proc_in.i4ImageHeight,
          proc_in.backgroundROI.x0, proc_in.backgroundROI.y0,
          proc_in.backgroundROI.x1, proc_in.backgroundROI.y1);

  for (auto i = 0; i < 2; ++i) {
    auto &roi = proc_in.refFaceROI[i];
    if (roi.valid > 0) {
      ainrLogD("%d ref face roi (%d,%d,%d,%d)",
              i, roi.x0, roi.y0, roi.x1, roi.y1);
    }
  }

  for (auto i = 0; i < 2; ++i) {
    auto &roi = proc_in.baseFaceROI[i];
    if (roi.valid > 0) {
      ainrLogD("%d base face roi (%d,%d,%d,%d)",
              i, roi.x0, roi.y0, roi.x1, roi.y1);
    }
  }

  // set NDD data
  eCategory category;
  DumpData dump_data;
  dump_data.mStage = NDD_STAGE;
  dump_data.mSensorId = cfg_.sensor_id;
  CaptureNddProvider::prepareNDDData(
      *pack.hal_meta_in, dump_data, category, ndd_data_);
  proc_in.dumpInfo.pNddData = reinterpret_cast<void *>(&ndd_data_);

  // set tuning db
  cfg_.tuning_provider->getHomoTuning(proc_in);

  odtReadBack(proc_in, pack.frame_idx);
  {
    CAM_ULOGM_TAGLIFE("doHG");
    hg_processor_->HGMain(HG_PROC1, &proc_in, &proc_out_);
  }

  // dump HOMO_IN/HOMO_OUT
  {
    DumpData data(
        eModule::kHOMO_IN, NDD_STAGE, cfg_.sensor_id);
    CaptureNddProvider::dump(
        LOG_TAG, *pack.hal_meta_in,
        reinterpret_cast<void*>(&proc_in), sizeof(HG_PROC1_IN_STRUCT), data);
  }

  {
    DumpData data(
        eModule::kHOMO_OUT, NDD_STAGE, cfg_.sensor_id);
    CaptureNddProvider::dump(
        LOG_TAG, *pack.hal_meta_in,
        reinterpret_cast<void*>(&proc_out_), sizeof(HG_PROC1_OUT_STRUCT), data);
  }

  return MTRUE;
}

void Homo::odtReadBack(HG_PROC1_IN_STRUCT &out, MINT32 frame_idx) {
  if (cfg_.odt->is_enable() == 0) {
    return;
  }

  HG_PROC1_IN_STRUCT odt_in;
  cfg_.odt->readData(&odt_in, sizeof(HG_PROC1_IN_STRUCT),
          eModule::kHOMO_IN, NDD_STAGE, frame_idx);

  // overwrite info
  for (auto i = 0; i < sizeof(odt_in.baseFaceROI) /
          sizeof(HG_ROI_STRUCT); ++i) {
    out.baseFaceROI[i] = odt_in.baseFaceROI[i];
  }
  for (auto i = 0; i < sizeof(odt_in.refFaceROI) /
          sizeof(HG_ROI_STRUCT); ++i) {
    out.refFaceROI[i] = odt_in.refFaceROI[i];
  }
}

MBOOL Homo::waitInit() {
  std::unique_lock<std::mutex> lk(lock_);

  if (init_ == MFALSE) {
    ainrLogD("wait+");
    cv_.wait(lk);
    ainrLogD("wait-");
  }

  return MTRUE;
}

Homo::~Homo() {
}

std::shared_ptr<IHomo> IHomo::create(const Config &cfg) {
  return std::make_shared<Homo>(cfg);
}

};  // namespace aicapture
};  // namespace NSCam
