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

#define LOG_TAG "aicapture_warp"

#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>
#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>

#include <utility>
#include <memory>
#include <string>

#include "./aicap_idx_struct_ext.h"
#include "./log.h"
#include "./type.h"

#include "include/warp.h"

using mcam::IImageBuffer;
using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::IMG_SYS_INFO_WPE_HW;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eModule;

#define NDD_STAGE AIStage_WPE_PRE

namespace NSCam {
namespace aicapture {

Warp::Warp(const Config &cfg) {
  CAM_ULOGM_TAGLIFE("create Warp");

  cfg_ = cfg;

  {
    CAM_ULOGM_TAGLIFE("create imgstream");

    EIGHTCC user("aiWPE");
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

  {
    CAM_ULOGM_TAGLIFE("create isphal");
    // create isphal_
    isphal_ = mtk::ispcf::IHalISPAdapter::createInstance(cfg_.sensor_id,
                CAPTURE_USER_ID);
    if (isphal_ == nullptr) {
      ainrLogF("cannot create isphal");
    }
  }

  {
    MUINT32 supWPEType = 0;
    NSImgStream::IImgStream::queryImgsysInfo(IMG_SYS_INFO_WPE_HW,
                                             supWPEType);
    support_wpe_lite_ = (supWPEType & NSImgStream::EWPE_HW_LITE) > 0;
  }
}

MBOOL Warp::process(const Pack &pack) {
  // Need to dump WPEI before process due to WPEI/WPEO mem improve
  // NDD
  auto dumpBuffer = [&](
      const eModule& port,
      IImageBuffer* image_buffer,
      const std::string& user_string = "") -> MVOID {
    if (image_buffer) {
      auto odt = std::make_shared<CaptureOdtUtil>(cfg_.sensor_id);
      if (odt->is_enable()) {
        if (!odt->readImage(
            image_buffer, port, NDD_STAGE, pack.frame_idx)) {
          ainrLogE("cannot read wpe buffer (frame_idx:%d)", pack.frame_idx);
        }
      }
      DumpData data(port, NDD_STAGE, cfg_.sensor_id);

      if (!user_string.empty()) {
        data.mDebugStr = user_string;
      }

      CaptureNddProvider::dump(
          LOG_TAG, *pack.hal_meta_in, image_buffer, data);
    }
  };
  dumpBuffer(eModule::kAINR_WPEI, pack.buf);
  dumpBuffer(eModule::kWPE_MAP_X, pack.warp_map);

  std::shared_ptr<ImgParams> img_param = std::make_shared<ImgParams>();

  auto tuning = prepareTuning(pack);

  if (pack.outBuf == nullptr) {
    ainrLogF("WPEO buffer is nullptr");
  }
  prepare(img_param.get(), tuning, pack, OutBufType::BAYER);

  // set time sharing
  img_param->mHWSharing = MTRUE;
  img_param->mFps = 0;

  Pass2Async p2Async;
  img_param->mpCookie = static_cast<void*>(&p2Async);
  img_param->mpfnCB = [](const std::shared_ptr<const NSImgStream::ImgParams>
          rParams) -> MVOID {
    if (UNLIKELY(rParams->mpCookie == nullptr))
      return;

    Pass2Async* pAsync = static_cast<Pass2Async*>(rParams->mpCookie);
    std::lock_guard<std::mutex> __l(pAsync->getLocker());
    pAsync->notifyOne();
    ainrLogD("Warping pass2 done");
  };

  // Start to enque request to pass2
  {
    CAM_ULOGM_TAGLIFE("doWarp");

    auto __l = p2Async.uniqueLock();
    MBOOL bEnqueResult = MTRUE;

    ainrLogD("Warping pass2 enque (frame_number:%d)", pack.frame_number);
    bEnqueResult = imgstream_->enque(img_param);

    // wpei_cookie notify
    if (pack.wpei_cookie) {
      pack.wpei_cookie->notify();
    }

    if (UNLIKELY(!bEnqueResult)) {
      ainrLogE("Warping enque fail");
      return MFALSE;
    } else {
      p2Async.wait(std::move(__l));
    }
  }

  dumpBuffer(eModule::kAINR_WPEO, pack.outBuf);

  return MTRUE;
}

std::shared_ptr<IBuf>
Warp::prepareTuning(const Pack& pack) {
  // query tuning buffer info
  if (pack.buf == nullptr) {
    ainrLogF("Warp in buffer is nullptr while preparing tuning");
  }
  mtk_isp_buf_info isphal_info;
  mtk::isphal::size isphal_timgi_size = {
    .width = static_cast<unsigned int>(pack.buf->getImgSize().w),
    .height = static_cast<unsigned int>(pack.buf->getImgSize().h),
  };
  isphal_->queryISPBufferInfo(&isphal_info, isphal_timgi_size);
  ainrLogD("get imgsys meta size(%lux%d) by imgi size (%dx%d)",
      isphal_info.imgsys_capture_meta_size, 1,
      isphal_timgi_size.width, isphal_timgi_size.height);

  // create tuning buffer
  IBuf::Param param("tuning", isphal_info.imgsys_capture_meta_size,
          1, NSCam::eImgFmt_ISP_TUNING);
  std::shared_ptr<IBuf> tuning = IBuf::alloc(param);
  if (!tuning || !tuning->get()) {
    ainrLogE("allocateTuning fail while prepareTuning");
    return nullptr;
  }

  // lambda functions
  auto toIspHalBuffer =
      [&](const IImageBuffer* image_buffer) -> mtk::isphal::Buffer {
    if (image_buffer) {
      return mtk::isphal::Buffer(
          image_buffer->getBufVA(0),
          image_buffer->getFD(),
          image_buffer->getBufOffsetInBytes(0),
          image_buffer->getBufSizeInBytes(0),
          static_cast<NSCam::EImageFormat>(
            image_buffer->getImgFormat()));
    } else {
      return mtk::isphal::Buffer();
    }
  };

  // prepare control_from_camsys
  mtk_halisp_metaset control_from_camsys(pack.app_meta_in, pack.hal_meta_in);
  IMetadata app_meta_in, hal_meta_in;
  mtk_halisp_metaset control_imgsys(&app_meta_in, &hal_meta_in);

  // prepare tuning_control
  mtk::isphal::IspTuningControl tuning_control {
    .stage = NDD_STAGE,
    .action =  NSIspTuning::EAction_Capture,
    .update_mode = mtk::isphal::kIspUpdateModeAuto,
  };

  mtk::isphal::IspTuningStatisticsP2 tuning_statistics;

  // prepare IspTuningBufferP2
  mtk::isphal::IspTuningBufferP2 tuning_data;
  tuning_data.p2_meta_buffer = toIspHalBuffer(tuning->get().get());
  // add WPE info
  tuning_data.wpe_info.emplace_back();
  if (support_wpe_lite_) {
    tuning_data.wpe_info[0].buf_id = mtk::isphal::kWPE_LITE;
  } else {
    tuning_data.wpe_info[0].buf_id = mtk::isphal::kWPE_EIS;
  }
  tuning_data.wpe_info[0].is_motion = false;

  // Comment from ISP Hal expert, if the input buffer is not
  // cropped/resized/warped, we can set isFullSize = true directly.
  tuning_data.p2In_p1Src_CropRzinfo.isFullSize  = true;

  MBOOL ret = MTRUE;
  {
    CAM_ULOGM_TAGLIFE("getImgSysMetaTuning");

    ainrLogD("getImgSysMetaTuning +");
    ret = isphal_->getImgSysMetaTuning(
        control_from_camsys,
        control_imgsys,
        tuning_control,
        tuning_statistics,
        tuning_data,
        nullptr);
    ainrLogD("getImgSysMetaTuning -");
  }

  if (!ret) {
    ainrLogE("getImgSysMetaTuning fail");
    return nullptr;
  }

  return tuning;
}

void Warp::prepare(NSImgStream::ImgParams* img_param,
        std::shared_ptr<IBuf> tuning,
        const Pack &pack, OutBufType type) {
  NSImgStream::FrameParams frame_param;

#define SET_PORT(info, port, buf)               \
{                                               \
  info.mPortIdx = port;                         \
  info.mBuffer = buf->getPtr();                 \
  info.mSrcCrop.CropW = buf->getImgSize().w;    \
  info.mSrcCrop.CropH = buf->getImgSize().h;    \
}

  // set input port
  IImageBuffer* in = pack.buf;
  NSImgStream::PortInfo input_info;
  SET_PORT(input_info, NSImgStream::IMG_PORT_WPE_WPEI, in);
  frame_param.mvIn.push_back(input_info);

  IImageBuffer* map = pack.warp_map;
  NSImgStream::PortInfo map_info;
  SET_PORT(map_info, NSImgStream::IMG_PORT_WPE_VECI, map);
  frame_param.mvIn.push_back(map_info);

  // set TuningUtils
  NSImgStream::PortInfo tuning_info;
  SET_PORT(tuning_info, NSImgStream::IMG_PORT_METAI, tuning->get().get());
  frame_param.mvIn.push_back(tuning_info);

  // set output port
  IImageBuffer* out = nullptr;
  switch (type) {
    case OutBufType::RG:
      out = pack.rg;
      break;
    case OutBufType::GB:
      out = pack.gb;
      break;
    case OutBufType::BAYER:
      out = pack.outBuf;
      break;
  }
  NSImgStream::PortInfo output_info;
  SET_PORT(output_info, NSImgStream::IMG_PORT_WPE_WPEO, out);
  frame_param.mvOut.push_back(output_info);

  // set color arrangement
  out->setColorArrangement(in->getColorArrangement());

  // set scenario
  frame_param.mScenPath = NSImgStream::IMG_SCENARIO_NORMAL;

  // set extra cmd
  struct NSImgStream::ImgExtraParam extra_param;
  extra_param.mID = NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO;
  NSImgStream::WPEInfo& info = extra_param.mData.mWPEInfo;
  if (support_wpe_lite_) {
    info.wpe_mode = NSImgStream::EWPE_HW_LITE;
  } else {
    info.wpe_mode = NSImgStream::EWPE_HW_EIS;
  }

  info.vgen_out.x_start_point = 0;
  info.vgen_out.y_start_point = 0;
  info.vgen_out.x_end_point = 0;
  info.vgen_out.y_end_point = 0;

  switch (type) {
    case OutBufType::RG:
      info.rgb_mode = NSImgStream::EWPE_RGB_ODD_LINE;
      break;
    case OutBufType::GB:
      info.rgb_mode = NSImgStream::EWPE_RGB_EVEN_LINE;
      break;
    case OutBufType::BAYER:
      // TODO(Peter): Do we need to set rgb_mode when bayer out?
      break;
  }

  info.tbl_sel_v = NSImgStream::PSP_TABLE_DEFAULT;
  info.tbl_sel_h = NSImgStream::PSP_TABLE_DEFAULT;

  frame_param.mvExtraParam.push_back(extra_param);

  // add for NDD
  NddData ndd_data;
  eCategory category;
  DumpData dump_data;
  dump_data.mStage = NDD_STAGE;
  dump_data.mSensorId = cfg_.sensor_id;
  CaptureNddProvider::prepareNDDData(
      *pack.hal_meta_in, dump_data, category, ndd_data);

  frame_param.mNddData = ndd_data;
  frame_param.mCategory = category;
  frame_param.mStage = NDD_STAGE;

  img_param->mvFrameParams.push_back(frame_param);
}

Warp::~Warp() {
  if (imgstream_) {
    imgstream_->uninit();
  }
}

std::shared_ptr<IWarp>
IWarp::create(const Config &cfg) {
  return std::make_shared<Warp>(cfg);
}

};  // namespace aicapture
};  // namespace NSCam
