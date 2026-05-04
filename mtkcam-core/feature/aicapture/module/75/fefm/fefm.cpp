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

#define LOG_TAG "aicapture_fefm"

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>

#include <memory>
#include <utility>
#include <string>
#include <list>

#include "./aicap_idx_struct_ext.h"
#include "./log.h"
#include "./type.h"

#include "include/fefm.h"

using mcam::IImageBuffer;

using NSCam::NSImgStream::IImgStream;
using NSCam::NSImgStream::ImgParams;

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eModule;

#define SET_PORT(info, port, buf)               \
{                                               \
  info.mPortIdx = port;                         \
  info.mBuffer = buf->getPtr();                 \
  info.mSrcCrop.CropW = buf->getImgSize().w;    \
  info.mSrcCrop.CropH = buf->getImgSize().h;    \
}

#define TOKEN_NUM 2

namespace NSCam {
namespace aicapture {

Fefm::Fefm(const IFefm::Config &cfg) {
  CAM_ULOGM_TAGLIFE("create Fefm");

  cfg_ = cfg;

  setStaticFeInfo();

  setStaticFmInfo();

  calcFeFmInfo();

  // create imgstream_
  if (cfg_.imgstream) {
    imgstream_ = cfg_.imgstream;
  } else {
    CAM_ULOGM_TAGLIFE("init imgStream");

    EIGHTCC user("aiFEFM");
    imgstream_ = NSImgStream::IImgStream::createInstance(user);
    if (imgstream_ == nullptr) {
      imgstream_ = nullptr;
      ainrLogF("cannot create imgstream");
      return;
    }

    NSImgStream::ImgInitParam imgsys_param;
    imgsys_param.mMaxNumOfInflightRequests = 1;
    imgsys_param.mIsCapture = true;
    if (imgstream_->init(imgsys_param) == MFALSE) {
      imgstream_ = nullptr;
      ainrLogF("cannot init imgstream");
      return;
    }
  }
}

void Fefm::setStaticFeInfo() {
  // FE info
  fe_info_.mFEDSCR_SBIT = 3;
  fe_info_.mFETH_C = 2;
  fe_info_.mFETH_G = 0;
  fe_info_.mFEFLT_EN = 1;
  fe_info_.mFEPARAM = 8;

  fe_info_.mFEMODE = 1;
  block_size_ = 16;

  fe_info_.mFEYIDX = 0;
  fe_info_.mFEXIDX = 0;
  fe_info_.mFESTART_X = 0;
  fe_info_.mFESTART_Y = 0;
}

void Fefm::setStaticFmInfo() {
  // FM info
  fm_info_.mFMSR_TYPE = 0;
  fm_info_.mFMOFFSET_X = 16;
  fm_info_.mFMOFFSET_Y = 16;
  fm_info_.mFMRES_TH = 2;
  fm_info_.mFMSAD_TH = 1023;
  fm_info_.mFMMIN_RATIO = 90;
}

void Fefm::calcFeFmInfo() {
  // There is w/h limitation for fefm, need to do resize if exceeds limit
  // out_w/out_h is the calcuated size
  MUINT32 out_w = cfg_.size.w;
  MUINT32 out_h = cfg_.size.h;

  // Check if w exceeds imgsys maximum, if so scaling down
  MUINT32 imgsys_max_w = 0;
  IImgStream::queryImgsysInfo(
      NSImgStream::IMG_SYS_INFO_FM_WIDTH_LIMITATION,
      imgsys_max_w);
  if (imgsys_max_w < out_w) {
    out_h = (out_h * imgsys_max_w) / out_w;
    out_w = imgsys_max_w;
  }

  // do block_size_ alignment
#define ALIGN_FLOOR(v, a) ((v / a) * a)
  out_w = ALIGN_FLOOR(out_w, block_size_);
  out_h = ALIGN_FLOOR(out_h, block_size_);
#undef ALIGN_FLOOR

  fm_info_.mFMWIDTH = out_w / block_size_;
  fm_info_.mFMHEIGHT = out_h / block_size_;

  feo_size_ = MSize((out_w / block_size_) * 40,
                     out_h / block_size_);
  fmo_size_ = MSize((feo_size_.w / 40) * 2,
                     feo_size_.h);
  size_ = MSize(out_w, out_h);

  fe_info_.mFEIN_HT = size_.h;
  fe_info_.mFEIN_WD = size_.w;

  ainrLogD("in_size(%dx%d) out_size(%dx%d) feo(%dx%d) fmo(%dx%d)",
          cfg_.size.w, cfg_.size.h,
          size_.w, size_.h,
          feo_size_.w, feo_size_.h,
          fmo_size_.w, fmo_size_.h);
}

MBOOL Fefm::processFe(const FePack& pack) {
  std::shared_ptr<ImgParams> param = std::make_shared<ImgParams>();

  prepareFe(param.get(), pack);

  param->mFps = 0;

  Pass2Async p2Async;
  param->mpCookie = static_cast<void*>(&p2Async);
  param->mpfnCB = [](const std::shared_ptr<const NSImgStream::ImgParams>
          rParams) -> MVOID {
    if (UNLIKELY(rParams->mpCookie == nullptr))
      return;

    Pass2Async* pAsync = static_cast<Pass2Async*>(rParams->mpCookie);
    std::lock_guard<std::mutex> __l(pAsync->getLocker());
    pAsync->notifyOne();
    ainrLogD("fe done");
  };

  // Start to enque request to pass2
  {
    CAM_ULOGM_TAGLIFE("doFe");

    auto __l = p2Async.uniqueLock();
    MBOOL bEnqueResult = MTRUE;

    ainrLogD("fe enque");
    bEnqueResult = imgstream_->enque(param);

    if (UNLIKELY(!bEnqueResult)) {
      ainrLogE("fe enque fail");
      return MFALSE;
    } else {
      p2Async.wait(std::move(__l));
    }
  }

  {
    // NDD
    DumpData data(
        eModule::kFEO, AIStage_AIBLEND, cfg_.sensor_id);
    CaptureNddProvider::dump(
        LOG_TAG, *pack.hal_meta_in, pack.feo, data);
  }

  return MTRUE;
}

MBOOL Fefm::processFm(const FmPack& pack) {
  std::shared_ptr<ImgParams> param = std::make_shared<ImgParams>();

  prepareFm(param.get(), pack);

  param->mFps = 0;

  Pass2Async p2Async;
  param->mpCookie = static_cast<void*>(&p2Async);
  param->mpfnCB = [](const std::shared_ptr<const NSImgStream::ImgParams>
          rParams) -> MVOID {
    if (UNLIKELY(rParams->mpCookie == nullptr))
      return;

    Pass2Async* pAsync = static_cast<Pass2Async*>(rParams->mpCookie);
    std::lock_guard<std::mutex> __l(pAsync->getLocker());
    pAsync->notifyOne();
    ainrLogD("fm done");
  };

  // Start to enque request to pass2
  {
    CAM_ULOGM_TAGLIFE("doFm");

    auto __l = p2Async.uniqueLock();
    MBOOL bEnqueResult = MTRUE;

    ainrLogD("fm enque");
    bEnqueResult = imgstream_->enque(param);

    if (UNLIKELY(!bEnqueResult)) {
      ainrLogE("fm enque fail");
      return MFALSE;
    } else {
      p2Async.wait(std::move(__l));
    }
  }

  return MTRUE;
}

MBOOL Fefm::processFeFm(const FeFmPack& pack) {
  std::shared_ptr<ImgParams> param = std::make_shared<ImgParams>();

  auto token_list = createTokenList(TOKEN_NUM);
  {
    IFefm::FePack _pack = {
      .input = pack.input,
      .feo = pack.ref_feo,
      .hal_meta_in = pack.hal_meta_in,
    };

    ExtraPack extra_pack = {
      .token_list = token_list,
    };

    prepareFe(param.get(), _pack, &extra_pack);
  }

  {
    IFefm::FmPack _pack = {
      .base_feo = pack.base_feo,
      .ref_feo = pack.ref_feo,
      .fmo = pack.ref_fmo,
      .hal_meta_in = pack.hal_meta_in,
    };

    ExtraPack extra_pack = {
      .token_list = popOneToken(token_list),
      .is_ref = true,
    };

    prepareFm(param.get(), _pack, &extra_pack);
  }

  {
    IFefm::FmPack _pack = {
      .base_feo = pack.ref_feo,
      .ref_feo = pack.base_feo,
      .fmo = pack.base_fmo,
      .hal_meta_in = pack.hal_meta_in,
    };

    ExtraPack extra_pack = {
      .token_list = popOneToken(token_list),
      .is_ref = false,
    };

    prepareFm(param.get(), _pack, &extra_pack);
  }

  param->mFps = 0;

  Pass2Async p2Async;
  param->mpCookie = static_cast<void*>(&p2Async);
  param->mpfnCB = [](const std::shared_ptr<const NSImgStream::ImgParams>
          rParams) -> MVOID {
    if (UNLIKELY(rParams->mpCookie == nullptr))
      return;

    Pass2Async* pAsync = static_cast<Pass2Async*>(rParams->mpCookie);
    std::lock_guard<std::mutex> __l(pAsync->getLocker());
    pAsync->notifyOne();
    ainrLogD("fefm done");
  };

  // Start to enque request to pass2
  {
    CAM_ULOGM_TAGLIFE("doFeFm");

    auto __l = p2Async.uniqueLock();
    MBOOL bEnqueResult = MTRUE;

    ainrLogD("fefm enque");
    bEnqueResult = imgstream_->enque(param);

    if (UNLIKELY(!bEnqueResult)) {
      ainrLogE("fefm enque fail");
      return MFALSE;
    } else {
      p2Async.wait(std::move(__l));
    }
  }

  {
    // NDD
    auto dumpBuffer = [&](
        const eModule& port,
        IImageBuffer* image_buffer,
        const std::string& user_string = "") -> MVOID {
      if (image_buffer) {
        DumpData data(port, AIStage_AIBLEND, cfg_.sensor_id);

        if (!user_string.empty()) {
          data.mDebugStr = user_string;
        }

        CaptureNddProvider::dump(
            LOG_TAG, *pack.hal_meta_in, image_buffer, data);
      }
    };

    dumpBuffer(eModule::kFEO, pack.ref_feo);
    dumpBuffer(eModule::kFMO, pack.base_fmo, "Base");
    dumpBuffer(eModule::kFMO, pack.ref_fmo, "Ref");
  }

  return MTRUE;
}

void Fefm::prepareFe(
    NSImgStream::ImgParams* param,
    const FePack& pack,
    const ExtraPack* extra_pack) {
  NSImgStream::FrameParams fe_param;

  fe_param.mScenPath = NSImgStream::IMG_SCENARIO_FE;

  IImageBuffer* in = pack.input;
  NSImgStream::PortInfo input_info;
  SET_PORT(input_info, NSImgStream::IMG_PORT_TIMGI, in);
  fe_param.mvIn.push_back(input_info);

  IImageBuffer* out = pack.feo;
  NSImgStream::PortInfo output_info;
  SET_PORT(output_info, NSImgStream::IMG_PORT_FEO, out);
  fe_param.mvOut.push_back(output_info);

  //
  struct NSImgStream::ImgExtraParam fe_extra_info;
  fe_extra_info.mID = NSImgStream::IMG_EXTRA_PARAM_ID_FE_INFO;
  fe_extra_info.mData.mFEInfo = fe_info_;
  fe_param.mvExtraParam.push_back(fe_extra_info);

  MSize input_size = pack.input->getImgSize();
  struct NSImgStream::ImgExtraParam srz_extra_info;
  struct NSImgStream::SRZInfo &data = srz_extra_info.mData.mSRZInfo;
  data.srzId = NSImgStream::IMG_SRZ_ID_FESRZ;
  data.in_w = input_size.w;
  data.in_h = input_size.h;
  data.out_w = size_.w;
  data.out_h = size_.h;
  data.crop_w = input_size.w;  // input crop
  data.crop_h = input_size.h;  // input crop
  data.crop_x = 0;
  data.crop_y = 0;
  data.crop_floatX = 0;
  data.crop_floatY = 0;
  srz_extra_info.mID = NSImgStream::IMG_EXTRA_PARAM_ID_SRZ_INFO;
  fe_param.mvExtraParam.push_back(srz_extra_info);

  NddData ndd_data;
  eCategory category;
  DumpData dump_data;
  dump_data.mStage = AIStage_YUV_FE;
  dump_data.mSensorId = cfg_.sensor_id;
  CaptureNddProvider::prepareNDDData(
      *pack.hal_meta_in, dump_data, category, ndd_data);

  fe_param.mNddData = ndd_data;
  fe_param.mCategory = category;

  if (extra_pack && !extra_pack->token_list.empty()) {
    fe_param.mSyncTokenNotifyList = extra_pack->token_list;
  }

  param->mvFrameParams.push_back(fe_param);
}

void Fefm::prepareFm(
    NSImgStream::ImgParams* param,
    const FmPack& pack,
    const ExtraPack* extra_pack) {
  NSImgStream::FrameParams fm_param;
  fm_param.mScenPath = NSImgStream::IMG_SCENARIO_FM;

  NSImgStream::PortInfo feo_base_port;
  IImageBuffer* feo_base = pack.base_feo;
  SET_PORT(feo_base_port, NSImgStream::IMG_PORT_LFEOI, feo_base);
  fm_param.mvIn.push_back(feo_base_port);

  NSImgStream::PortInfo feo_ref_port;
  IImageBuffer* feo_ref = pack.ref_feo;
  SET_PORT(feo_ref_port, NSImgStream::IMG_PORT_RFEOI, feo_ref);
  fm_param.mvIn.push_back(feo_ref_port);

  NSImgStream::PortInfo fmo_port;
  IImageBuffer* fmo = pack.fmo;
  SET_PORT(fmo_port, NSImgStream::IMG_PORT_FMO, fmo);
  fm_param.mvOut.push_back(fmo_port);

  struct NSImgStream::ImgExtraParam fm_extra_info;
  fm_extra_info.mID = NSImgStream::IMG_EXTRA_PARAM_ID_FM_INFO;
  fm_extra_info.mData.mFMInfo = fm_info_;
  fm_param.mvExtraParam.push_back(fm_extra_info);

  if (extra_pack && !extra_pack->token_list.empty()) {
    fm_param.mSyncTokenWaitList = extra_pack->token_list;
  }

  NddData ndd_data;
  eCategory category;
  DumpData dump_data;
  dump_data.mStage = AIStage_YUV_FM;
  dump_data.mSensorId = cfg_.sensor_id;
  if (extra_pack) {
    dump_data.mDebugStr = extra_pack->is_ref ? "Ref" : "Base";
  }
  CaptureNddProvider::prepareNDDData(
      *pack.hal_meta_in, dump_data, category, ndd_data);

  fm_param.mNddData = ndd_data;
  fm_param.mCategory = category;

  param->mvFrameParams.push_back(fm_param);
}

std::list<MUINT32> Fefm::createTokenList(MUINT32 const& num) {
  return NSImgStream::IImgStream::getFrameSyncToken(num);
}

std::list<MUINT32> Fefm::popOneToken(std::list<MUINT32>& src_list) {
  std::list<MUINT32> dst_list;

  if (!src_list.empty()) {
    auto front = src_list.front();
    ainrLogD("get token: %d", front);

    src_list.pop_front();
    dst_list.emplace_back(front);
  } else {
    ainrLogE("empty src_list");
  }

  return dst_list;
}

std::shared_ptr<IFefm>
IFefm::create(const IFefm::Config &cfg) {
  return std::make_shared<Fefm>(cfg);
}

};  // namespace aicapture
};  // namespace NSCam
