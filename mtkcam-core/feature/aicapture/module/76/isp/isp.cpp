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

#define LOG_TAG "aicapture_isp"

#include <mtkcam-interfaces/feature/faceresult/IFaceResultHandler.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/TuningUtils/CommonRule.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>
#include <ILscMgr.h>
#include <isp_tuning_cam_info.h>

#include <memory>
#include <utility>
#include <vector>
#include <unordered_map>

#include "mtkcam-core/aaa/lsc_mgr/include/LscMgrApiStruct.h"
#include "MappinginfoConverter/MappinginfoConverter.h"
#include "./aicap_idx_struct_ext.h"
#include "./log.h"
#include "./type.h"

#include "include/isp.h"

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;

using NSCam::TuningUtils::DUMP_FEATURE_CAPTURE;
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::NddData;

using NSCam::NSImgStream::ImgParams;

using mtk::hal3a::mtk_hal3a_ae_info;
using mtk::hal3a::mtk_hal3a_af_info;

#define FD_TOLERANCE_NS 100000000

extern std::mutex g_sensor_map_lock_;
extern std::unordered_map<int, bool> g_lsc_sensor_map_;

namespace NSCam {
namespace aicapture {
Isp::Isp(const IIsp::Config &cfg) {
  CAM_ULOGM_TAGLIFE("create Isp");

  cfg_ = cfg;

  // create imgstream_
  if (cfg_.imgstream) {
    imgstream_ = cfg_.imgstream;
  } else {
    EIGHTCC user("aiISP");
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

  // create isphal_
  isphal_ = mtk::ispcf::IHalISPAdapter::createInstance(cfg_.sensor_id,
              CAPTURE_USER_ID);

  odt_ = cfg_.odt;

  setP2ISPInfo();
}

size_t Isp::getImgsysStatSize() const {
  return isphal_info_.imgsys_stat_size;
}

size_t Isp::getImgsysMetaSize(const MSize& timgiSize) const {
  if (isphal_) {
    mtk::isphal::size isphal_timgi_size = {
      .width = static_cast<unsigned int>(timgiSize.w),
      .height = static_cast<unsigned int>(timgiSize.h),
    };
    mtk_isp_buf_info temp_isphal_info;
    isphal_->queryISPBufferInfo(&temp_isphal_info, isphal_timgi_size);
    ainrLogD("get imgsys meta size(%lux%d) by imgi size (%dx%d)",
      temp_isphal_info.imgsys_capture_meta_size, 1,
      isphal_timgi_size.width, isphal_timgi_size.height);

    return temp_isphal_info.imgsys_capture_meta_size;
  } else {
    ainrLogF("isphal_ is nullptr");
    return isphal_info_.imgsys_capture_meta_size;
  }
}

MBOOL Isp::processBssR2Y(const BssR2YPack& pack) {
  CAM_ULOGM_TAGLIFE("processBssR2Y");

  odt_->readImage(pack.raw_in, eModule::kIMGI_T1,
                  AIStage_BSSR2Y_PRE, pack.frame_idx);

  P2ISPPack p2isp_pack {
    .timgi_raw = pack.raw_in,
    .img2o = pack.nr_yuv_out,
    .tncso = pack.tncso,
    .app_meta_in = pack.app_meta_in,
    .hal_meta_in = pack.hal_meta_in,
    .app_meta_out = pack.app_meta_out,
    .hal_meta_out = pack.hal_meta_out,
    .ccm_matrix = pack.ccm_matrix,
    .need_update_fd = true,
    .unique_key = pack.unique_key,
    .stage = AIStage_BSSR2Y_PRE,
  };

  return processP2ISP(p2isp_pack);
}

MBOOL Isp::processBssYuv(const BssYuvPack& pack) {
  CAM_ULOGM_TAGLIFE("processBssYuv");

  odt_->readImage(pack.yuv_in, eModule::kIMGI_T1,
                  AIStage_BSSYUV_PRE, pack.frame_idx);

  P2ISPPack p2isp_pack {
    .timgi_raw = pack.qbin_raw_in,
    .timgi_yuv = pack.yuv_in,
    .img3o = pack.nr_yuv_out,
    .tncso = pack.tncso,
    .app_meta_in = pack.app_meta_in,
    .hal_meta_in = pack.hal_meta_in,
    .app_meta_out = pack.app_meta_out,
    .hal_meta_out = pack.hal_meta_out,
    .ccm_matrix = pack.ccm_matrix,
    .need_update_fd = true,
    .unique_key = pack.unique_key,
    .stage = pack.qbin_raw_in ? AIStage_BSSQR2Y_PRE
                              : AIStage_BSSYUV_PRE,
  };

  return processP2ISP(p2isp_pack);
}

MBOOL Isp::processBssYuvTnc(const BssYuvTncPack& pack) {
  CAM_ULOGM_TAGLIFE("processBssYuvTnc");

  P2ISPPack p2isp_pack {
    .imgi_yuv = pack.nr_yuv_in,
    .tnci = pack.tnci,
    .img2o = pack.tnc_y8_out,
    .app_meta_in = pack.app_meta_in,
    .hal_meta_in = pack.hal_meta_in,
    .app_meta_out = pack.app_meta_out,
    .hal_meta_out = pack.hal_meta_out,
    .need_update_fd = true,
    .unique_key = pack.unique_key,
    .stage = pack.qbin_raw_in ? AIStage_BSSQYUV_PRE_TNC
                              : AIStage_BSSYUV_PRE_TNC,
  };

  return processP2ISP(p2isp_pack);
}

MBOOL Isp::processRefR2Y(const RefR2YPack& pack) {
  CAM_ULOGM_TAGLIFE("processRefR2Y");

  odt_->readImage(pack.raw_in, eModule::kIMGI_T1,
                  AIStage_REFR2Y_PRE, pack.frame_idx);

  P2ISPPack p2isp_pack {
    .timgi_raw = pack.raw_in,
    .tnci = pack.tnci,
    .img2o = pack.tnc_y8_out,
    .app_meta_in = pack.app_meta_in,
    .hal_meta_in = pack.hal_meta_in,
    .app_meta_out = pack.app_meta_out,
    .hal_meta_out = pack.hal_meta_out,
    .ccm_matrix = pack.ccm_matrix,
    .need_update_fd = true,
    .unique_key = pack.unique_key,
    .stage = AIStage_REFR2Y_PRE,
  };

  return processP2ISP(p2isp_pack);
}

MBOOL Isp::processRefYuv(const RefYuvPack& pack) {
  CAM_ULOGM_TAGLIFE("processRefYuv");

  odt_->readImage(pack.yuv_in, eModule::kIMGI_T1,
                  AIStage_REFYUV_PRE, pack.frame_idx);

  P2ISPPack p2isp_pack {
    .timgi_raw = pack.qbin_raw_in,
    .timgi_yuv = pack.yuv_in,
    .tnci = pack.tnci,
    .img2o = pack.tnc_y8_out,
    .app_meta_in = pack.app_meta_in,
    .hal_meta_in = pack.hal_meta_in,
    .app_meta_out = pack.app_meta_out,
    .hal_meta_out = pack.hal_meta_out,
    .ccm_matrix = pack.ccm_matrix,
    .need_update_fd = true,
    .unique_key = pack.unique_key,
    .stage = pack.qbin_raw_in ? AIStage_REFQR2Y_PRE : AIStage_REFYUV_PRE,
  };

  return processP2ISP(p2isp_pack);
}

MBOOL Isp::processPreBPC(const PreBPCPack& pack) {
  CAM_ULOGM_TAGLIFE("processPreBPC");

  P2ISPPack p2isp_pack {
    .timgi_raw = pack.raw_in,
    .timgo_raw = pack.raw_out,
    .app_meta_in = pack.app_meta_in,
    .hal_meta_in = pack.hal_meta_in,
    .app_meta_out = pack.app_meta_out,
    .hal_meta_out = pack.hal_meta_out,
    .unique_key = pack.unique_key,
    .stage = AIStage_RAW_PRE_BPC,
  };

  return processP2ISP(p2isp_pack);
}

MBOOL Isp::processAFLSC(const AFLSCPack& pack) {
  CAM_ULOGM_TAGLIFE("processAFLSC");

  odt_->readImage(pack.raw_in, eModule::kIMGI_T1,
      AIStage_TR_R2R_AFLSC, pack.frame_idx);

  P2ISPPack p2isp_pack {
    .timgi_raw = pack.raw_in,
    .timgo_raw = pack.raw_out,
    .app_meta_in = pack.app_meta_in,
    .hal_meta_in = pack.hal_meta_in,
    .app_meta_out = pack.app_meta_out,
    .hal_meta_out = pack.hal_meta_out,
    .dgn_gain = pack.dgn_gain,
    .unique_key = pack.unique_key,
    .stage = AIStage_TR_R2R_AFLSC,
  };

  return processP2ISP(p2isp_pack);
}

MBOOL Isp::processBeforeMSTM(const BeforeMSTMPack& pack) {
  CAM_ULOGM_TAGLIFE("processBeforeMSTM");

  P2ISPPack p2isp_pack {
    .timgi_raw = pack.raw_in,
    .timgo_raw = pack.raw_out,
    .app_meta_in = pack.app_meta_in,
    .hal_meta_in = pack.hal_meta_in,
    .app_meta_out = pack.app_meta_out,
    .hal_meta_out = pack.hal_meta_out,
    .hlr_hdr_ratio = pack.hlr_hdr_ratio,
    .dgn_gain = pack.dgn_gain,
    .unique_key = pack.unique_key,
    .stage = AIStage_RAW_BEFOREDRC,
  };

  return processP2ISP(p2isp_pack);
}

MBOOL Isp::preprocessLSC() {
  CAM_ULOGM_TAGLIFE("LSC preprocess");

  auto pLsc = ILscMgr::createInstance(
    cfg_.sensor_id, mtk::isphal::kLSC_AICAPTURE);
  if (!pLsc) {
    ainrLogF("Create LscMgr fail!");
    return MFALSE;
  }

  _CAM_IDX_QRY_COMB_ISP7 mapping_info = {};
  mapping_info.eFeature = NSIspTuning::EFeature_Capture_ainr;
  mapping_info.eSensorMode =
      static_cast<ESensorMode_T>(SENSOR_SCENARIO_ID_NORMAL_CAPTURE);
  LSC_CONFIG_INFO_T configInfo = {
      .mapping_info = mapping_info,
      .ishighFrameRate = false,
      .isAovEnable = false,
      .eisMargin = 0,
      .isRgbwEn = false};
  pLsc->oneShotConfig(configInfo);

  std::lock_guard<std::mutex> lscLock(g_sensor_map_lock_);
  g_lsc_sensor_map_[cfg_.sensor_id] = true;
  cv_.notify_all();
  ainrLogD("preprocessing LSC done, notify waiting thread");

  return MTRUE;
}

MBOOL Isp::processP2ISP(const P2ISPPack& pack) {
  debugP2ISP(pack);

  // prepareTuning
  std::shared_ptr<IBuf> tuning = prepareTuning(pack);
  if (!tuning || !tuning->get()) {
    ainrLogE("prepareTuning fail");
    return MFALSE;
  }

  // prepareImgParams
  std::shared_ptr<ImgParams> param = std::make_shared<ImgParams>();
  if (!prepareImgParams(param.get(), tuning->get().get(), pack)) {
    ainrLogE("prepareImgParams fail");
    return MFALSE;
  }

  // MTK(TODO) force VSS to workaround tuning issue
  param->mHWSharing = MTRUE;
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
  };

  // Start to enque request to pass2
  {
    CAM_ULOGM_TAGLIFE("imgstream->enque");

    auto __l = p2Async.uniqueLock();
    MBOOL bEnqueResult = MTRUE;

    auto converter = MappinginfoConverter::createInstance();
    const char* stage_name = converter->factorToString(
        NSIspTuning::EDim_Stage, pack.stage);

    ainrLogD("stage: %s(%d) enque", stage_name, pack.stage);
    bEnqueResult = imgstream_->enque(param);

    if (UNLIKELY(!bEnqueResult)) {
      ainrLogE("stage: %s(%d) enque fail", stage_name, pack.stage);
      return MFALSE;
    } else {
      p2Async.wait(std::move(__l));
      ainrLogD("stage: %s(%d) enque done", stage_name, pack.stage);
    }
  }

  {
    // NDD
    auto dumpBuffer = [&](
        const eModule& port,
        IImageBuffer* image_buffer) -> MVOID {
      if (image_buffer) {
        DumpData data(port, pack.stage, cfg_.sensor_id);
        CaptureNddProvider::dump(
            LOG_TAG, *pack.hal_meta_in, image_buffer, data);
      }
    };

    dumpBuffer(eModule::kTIMGO_T1, pack.timgo_raw);
    dumpBuffer(eModule::kIMGI_T1, pack.timgi_raw);
    dumpBuffer(eModule::kIMGI_T1, pack.timgi_yuv);
    dumpBuffer(eModule::kIMGI_D1, pack.imgi_yuv);
    dumpBuffer(eModule::kIMG3O, pack.img3o);
    dumpBuffer(eModule::kIMG2O, pack.img2o);
  }

  return MTRUE;
}

MBOOL Isp::prepareImgParams(
    NSImgStream::ImgParams* p_param,
    IImageBuffer* tuning,
    const P2ISPPack& pack) {
  NSImgStream::FrameParams frame_param;

  mcam::IImageBuffer* in = nullptr;
  MUINT32 in_port_idx = 0;

  auto addInput = [&](IImageBuffer* image_buffer, MUINT32 port_idx) -> void {
    if (image_buffer) {
      NSImgStream::PortInfo port_info;
      setPortInfo(&port_info, image_buffer, port_idx);
      dumpPortInfo(port_info);
      frame_param.mvIn.push_back(port_info);

      // record input for output src crop setting
      if (port_idx == NSImgStream::IMG_PORT_TIMGI ||
          port_idx == NSImgStream::IMG_PORT_IMGI) {
        in_port_idx = port_idx;
        in = image_buffer;
      }
    }
  };
  addInput(pack.timgi_raw, NSImgStream::IMG_PORT_TIMGI);
  addInput(pack.timgi_yuv, NSImgStream::IMG_PORT_TIMGI);
  addInput(pack.imgi_yuv, NSImgStream::IMG_PORT_IMGI);
  addInput(tuning, NSImgStream::IMG_PORT_METAI);

  auto setSrcCrop = [&](NSImgStream::PortInfo *info,
          IImageBuffer* image_buffer) {
    auto idx = info->mPortIdx;
    if (idx == NSImgStream::IMG_PORT_TIMGO ||
        idx == NSImgStream::IMG_PORT_IMG3O ||
        idx == NSImgStream::IMG_PORT_IMG2O) {
      MSize crop = ((in_port_idx == 0) ?
                    image_buffer->getImgSize() :
                    in->getImgSize());
      info->mSrcCrop.CropW = crop.w;
      info->mSrcCrop.CropH = crop.h;
    }
  };

  auto addOutput = [&](IImageBuffer* image_buffer, MUINT32 port_idx) -> void {
    if (image_buffer) {
      NSImgStream::PortInfo port_info;
      setPortInfo(&port_info, image_buffer, port_idx);
      setSrcCrop(&port_info, image_buffer);
      dumpPortInfo(port_info, true);
      frame_param.mvOut.push_back(port_info);
    }
  };
  addOutput(pack.timgo_raw, NSImgStream::IMG_PORT_TIMGO);
  addOutput(pack.img3o, NSImgStream::IMG_PORT_IMG3O);
  addOutput(pack.img2o, NSImgStream::IMG_PORT_IMG2O);
  addOutput(pack.tncso, NSImgStream::IMG_PORT_IMGSTATO);

  if (pack.stage == AIStage_RAW_PRE_BPC) {
    frame_param.mPortSel[NSImgStream::IMG_PORT_TIMGO] =
        NSImgStream::IMG_OUTPUT_SEL_TIMGO_AFTER_OBC;
    ainrLogD("stage:%d set OBC out", pack.stage);
  }

  if (pack.stage == AIStage_RAW_BEFOREDRC) {
    frame_param.mPortSel[NSImgStream::IMG_PORT_TIMGO] =
        NSImgStream::IMG_OUTPUT_SEL_TIMGO_AFTER_HLR;
    frame_param.mPortSel[NSImgStream::IMG_PORT_TIMGI] =
        NSImgStream::IMG_INPUT_SEL_PRC_RAW_I_1;
    ainrLogD("stage:%d set DGN in + HLR out", pack.stage);
  }

  if (pack.stage == AIStage_TR_R2R_AFLSC) {
    frame_param.mPortSel[NSImgStream::IMG_PORT_TIMGO] =
        NSImgStream::IMG_OUTPUT_SEL_TIMGO_AFTER_LSC;
    frame_param.mPortSel[NSImgStream::IMG_PORT_TIMGI] =
        NSImgStream::IMG_INPUT_SEL_PRC_RAW_I_1;
    ainrLogD("stage:%d set DGN in + LSC out", pack.stage);
  }

  NddData ndd_data;
  eCategory category;
  DumpData dump_data;
  dump_data.mStage = pack.stage;
  dump_data.mSensorId = cfg_.sensor_id;
  CaptureNddProvider::prepareNDDData(
      *pack.hal_meta_in, dump_data, category, ndd_data);

  frame_param.mNddData = ndd_data;
  frame_param.mCategory = category;
  frame_param.mTimestamp = pack.unique_key;
  frame_param.mScenPath = NSImgStream::IMG_SCENARIO_NORMAL;
  frame_param.mStage = pack.stage;

  p_param->mvFrameParams.emplace_back(std::move(frame_param));

  return MTRUE;
}

// TODO(Yu-Ting): think about yuv & raw
std::shared_ptr<IBuf> Isp::prepareTuning(const P2ISPPack& pack) {
  // check & decide image_in
  mcam::IImageBuffer* image_in;
  if (pack.timgi_yuv) {
    image_in = pack.timgi_yuv;
  } else if (pack.imgi_yuv) {
    image_in = pack.imgi_yuv;
  } else if (pack.timgi_raw) {
    image_in = pack.timgi_raw;
  } else {
    ainrLogE("no input image buffer while prepareTuning");
    return nullptr;
  }

  std::shared_ptr<IBuf> tuning = allocateTuning(image_in->getImgSize());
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

  auto toIspHalImageBuffer =
      [&](const IImageBuffer* image_buffer) -> mtk::isphal::ImageBuffer {
    if (image_buffer) {
      MSize size = image_buffer->getImgSize();
      EImageFormat fmt =
          static_cast<EImageFormat>(image_buffer->getImgFormat());
      size_t bit_depth = std::atoi(IMAGE_FORMAT_TO_BITS(fmt));
      return mtk::isphal::ImageBuffer(
          size.w, size.h, bit_depth,
          mtk::isphal::kImageDomainYUV,
          toIspHalBuffer(image_buffer),
          static_cast<mcam::Dataspace>(image_buffer->getColorSpace()));
    } else {
      return mtk::isphal::ImageBuffer();
    }
  };

  // prepare control_from_camsys
  mtk_halisp_metaset control_from_camsys(pack.app_meta_in, pack.hal_meta_in);

  // prepare control_imgsys
  IMetadata app_meta_in, hal_meta_in;
  if (pack.tnci) {
    MSize tncs_intput_size = image_in->getImgSize();
    MRect tncs_input_crop = MRect(MPoint(0, 0), image_in->getImgSize());
    MRect tnci_crop_info = MRect(MPoint(0, 0), image_in->getImgSize());
    IMetadata::setEntry<MRect>(
        &hal_meta_in, MTK_ISP_P2_TNC_CROP_INFO, tnci_crop_info);

    ainrLogD(
        "tncs_intput_size:%dx%d tncs_input_crop:%d,%d,%dx%d "
        "tnci_crop_info:%d,%d,%dx%d",
        tncs_intput_size.w, tncs_intput_size.h,
        tncs_input_crop.p.x, tncs_input_crop.p.y,
        tncs_input_crop.s.w, tncs_input_crop.s.h,
        tnci_crop_info.p.x, tnci_crop_info.p.y,
        tnci_crop_info.s.w, tnci_crop_info.s.h);
  } else if (pack.tncso) {
    MSize tncs_intput_size = image_in->getImgSize();
    MRect tncs_input_crop = MRect(MPoint(0, 0), image_in->getImgSize());
    MSize tncso_target_size = image_in->getImgSize();
    IMetadata::setEntry<MSize>(
        &hal_meta_in, MTK_ISP_P2_TNC_TARGET_SIZE, tncso_target_size);

    MRect tncso_crop_info = MRect(MPoint(0, 0), image_in->getImgSize());
    IMetadata::setEntry<MRect>(
        &hal_meta_in, MTK_ISP_P2_TNCS_CROP_INFO, tncso_crop_info);

    ainrLogD(
        "tncs_intput_size:%dx%d tncs_input_crop:%d,%d,%dx%d "
        "tncso_target_size:%dx%d tncso_crop_info:%d,%d,%dx%d",
        tncs_intput_size.w, tncs_intput_size.h,
        tncs_input_crop.p.x, tncs_input_crop.p.y,
        tncs_input_crop.s.w, tncs_input_crop.s.h,
        tncso_target_size.w, tncso_target_size.h,
        tncso_crop_info.p.x, tncso_crop_info.p.y,
        tncso_crop_info.s.w, tncso_crop_info.s.h);
  }

  if (pack.hlr_hdr_ratio >= 0) {
    IMetadata::setEntry<MINT32>(&hal_meta_in,
        MTK_ISP_HLR_RATIO, pack.hlr_hdr_ratio);
    ainrLogD("hlr_hdr_ratio:%d", pack.hlr_hdr_ratio);
  }

  if (pack.dgn_gain >= 0) {
    IMetadata::setEntry<MINT32>(&hal_meta_in,
        MTK_ISP_DGN_GAIN, pack.dgn_gain);
    ainrLogD("dgn_gain:%d", pack.dgn_gain);
  }

  mtk_halisp_metaset control_imgsys(&app_meta_in, &hal_meta_in);

  // prepare tuning_control
  mtk::isphal::IspTuningControl tuning_control {
    .stage = pack.stage,
    .action =  NSIspTuning::EAction_Capture,
    .update_mode = mtk::isphal::kIspUpdateModeAuto,
  };

  // prepare tuning_statistics
  mtk::isphal::IspTuningStatisticsP2 tuning_statistics;
  if (pack.tnci) {
    tuning_statistics.imgsys_statistics = toIspHalBuffer(pack.tnci);
  }

  if (pack.ccm_matrix) {
    tuning_statistics.reserved[mtk::isphal::kISPExtBif_CcmSetting] =
        mtk::isphal::Buffer((intptr_t)pack.ccm_matrix->data(),
                0, 0, pack.ccm_matrix->size() * sizeof(int));
  }

  std::shared_ptr<MtkCameraFaceMetadata> fdInfo = nullptr;
  if (pack.need_update_fd) {
    fdInfo = updateFD(pack);
    if (fdInfo) {
      tuning_statistics
          .reserved[mtk::isphal::kISPExtBif_IN_P2_PRECISE_FD_INFO] =
          mtk::isphal::Buffer(reinterpret_cast<intptr_t>(fdInfo.get()),
                  0, 0, sizeof(MtkCameraFaceMetadata));
    }
  }

  // TSFS
  IMetadata::Memory tsfsBuffer;
  mtk::isphal::AiCaptureTsfInfo isp_tsf_info;
  if (pack.hal_meta_in) {
    if (IMetadata::getEntry<IMetadata::Memory>(
        pack.hal_meta_in, MTK_ISP_TSF_INFO, tsfsBuffer)) {
      if (tsfsBuffer.size() < sizeof(ICore::TSFInfo)) {
        ainrLogF("TSF info size too small, memory/struct(%zu/%zu)",
            tsfsBuffer.size(), sizeof(ICore::TSFInfo));
      }
      auto ptr = tsfsBuffer.editArray();
      auto tsf_info = reinterpret_cast<ICore::TSFInfo*>(ptr);

      if (tsfsBuffer.size() != tsf_info->total_size) {
        ainrLogF("TSF info size mismatch, memory/struct + buffer(%zu/%d)",
            tsfsBuffer.size(), tsf_info->total_size);
      }

      isp_tsf_info.ptsfso_r1 =
        reinterpret_cast<void*>(ptr + tsf_info->tsfso1_offset);
      isp_tsf_info.ptsfso_r2 =
        reinterpret_cast<void*>(ptr + tsf_info->tsfso2_offset);
      isp_tsf_info.tsfso_r1_size = TSFSO_R1_SIZE;
      isp_tsf_info.tsfso_r2_size = TSFSO_R2_SIZE;

      tuning_statistics.reserved[mtk::isphal::kISPExtBif_IN_AI_CAPTURE_TSF_INFO]
          = mtk::isphal::Buffer((intptr_t)(&isp_tsf_info),
                  0, 0, sizeof(mtk::isphal::AiCaptureTsfInfo));
    }
  }

  // prepare tuning_data
  mtk::isphal::IspTuningBufferP2 tuning_data;
  if (tuning) {
    tuning_data.p2_meta_buffer = toIspHalBuffer(tuning->get().get());
  }

  tuning_data.in_image = std::make_pair(toIspHalImageBuffer(image_in), 0);

  auto addOutImage = [&](const IImageBuffer* image_buffer) -> void {
    if (image_buffer) {
      tuning_data.out_image.push_back(
        std::make_pair(toIspHalImageBuffer(image_buffer), 0));
    }
  };
  addOutImage(pack.timgo_raw);
  addOutImage(pack.img3o);
  addOutImage(pack.img2o);

  // prepare pResult
  mtk_halisp_metaset result(pack.app_meta_out, pack.hal_meta_out);
  mtk_halisp_metaset* pResult = &result;

  // Comment from ISP Hal expert, if the input buffer is not
  // cropped/resized/warped, we can set isFullSize = true directly.
  tuning_data.p2In_p1Src_CropRzinfo.isFullSize = true;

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
        pResult);
    ainrLogD("getImgSysMetaTuning -");
  }

  if (!ret) {
    ainrLogE("getImgSysMetaTuning fail");
    return nullptr;
  }

  return tuning;
}

std::shared_ptr<MtkCameraFaceMetadata> Isp::updateFD(const P2ISPPack& pack) {
  auto fdContainer = IFDContainer::createInstance(
    LOG_TAG, IFDContainer::eFDContainer_ISP_Opt_Read);

  MINT64 timestamp = 0;
  if (!IMetadata::getEntry<MINT64>(pack.hal_meta_in,
      MTK_P1NODE_FRAME_START_TIMESTAMP, timestamp)) {
    ainrLogW("cannot parse MTK_P1NODE_FRAME_START_TIMESTAMP");
    return nullptr;
  }

  auto createFaceDataPtr = [&fdContainer](
      const MINT64& tsStart,
      const MINT64& tsEnd) {
    using FaceData = std::vector<FD_DATATYPE*>;
    FaceData* pFaceData = new FaceData();
    (*pFaceData) = fdContainer->queryLock(tsStart, tsEnd);
    using FaceDataPtr =
        std::unique_ptr<FaceData, std::function<MVOID(FaceData*)>>;
    return FaceDataPtr(pFaceData, [&fdContainer](FaceData* p) {
        fdContainer->queryUnlock(*p);
        delete p;
    });
  };

  auto faceDataPtr =
      createFaceDataPtr(timestamp-FD_TOLERANCE_NS, timestamp);
  auto foundItem =
      std::find_if(faceDataPtr->rbegin(), faceDataPtr->rend(),
                   [](const FD_DATATYPE* e) { return e != nullptr; });

  if (foundItem == faceDataPtr->rend()) {
    ainrLogW("stage:%d timestamp:%" PRId64 " get FD failed",
        pack.stage, timestamp);
    if (0) {
      fdContainer->dumpInfo();
    }
    return nullptr;
  }

  ainrLogD("stage:%d timestamp:%" PRId64 " get FD(timestamp:%" PRId64 ")",
      pack.stage, timestamp, (*foundItem)->facedata.timestamp);

  // AA to TG domain
  MINT32 sensorMode = 0;
  if (!IMetadata::getEntry<MINT32>(pack.hal_meta_in,
      MTK_P1NODE_SENSOR_MODE, sensorMode)) {
    ainrLogW("cannot parse MTK_P1NODE_SENSOR_MODE");
    return nullptr;
  }

  auto fdInfo =
      std::make_shared<MtkCameraFaceMetadata>((*foundItem)->facedata);
  auto pFaceResultHandler =
      std::make_shared<NSCam::faceresult::IFaceResultHandler>();
  pFaceResultHandler->convertResultToTGDomain(
      cfg_.sensor_id, sensorMode, fdInfo.get());

  return fdInfo;
}

MVOID Isp::setPortInfo(
    NSImgStream::PortInfo* p_port_info,
    IImageBuffer* image_buffer,
    const MUINT32 port_idx) {
  if (image_buffer) {
    NSImgStream::PortInfo& port_info = *p_port_info;
    port_info.mPortIdx = port_idx;
    port_info.mBuffer = image_buffer->getPtr();
  }
}

MVOID Isp::dumpPortInfo(
    const NSImgStream::PortInfo& port_info,
    const MBOOL& is_out) {
  ainrLogD("mPortIdx = %d, mBuffer = %p, is_out = %d, crop = %dx%d",
      port_info.mPortIdx, port_info.mBuffer.get(), is_out,
      port_info.mSrcCrop.CropW, port_info.mSrcCrop.CropH);
  if (port_info.mBuffer) {
    ainrLogD("mBuffer->getImgSize = %dx%d, mBuffer->getImgFormat = %x",
        port_info.mBuffer->getImgSize().w,
        port_info.mBuffer->getImgSize().h,
        port_info.mBuffer->getImgFormat());
  }
}

MVOID Isp::debugP2ISP(const P2ISPPack& pack) {
  bool is_timgi_raw = ((pack.timgi_raw != nullptr) ? true : false);
  bool is_timgo_raw = ((pack.timgo_raw != nullptr) ? true : false);
  bool is_timgi_yuv = ((pack.timgi_yuv != nullptr) ? true : false);
  bool is_imgi_yuv = ((pack.imgi_yuv != nullptr) ? true : false);
  bool is_tnci = ((pack.tnci != nullptr) ? true : false);

  bool is_img3o = ((pack.img3o != nullptr) ? true : false);
  bool is_img2o = ((pack.img2o != nullptr) ? true : false);
  bool is_tncso = ((pack.tncso != nullptr) ? true : false);

  bool is_app_meta_in = ((pack.app_meta_in != nullptr) ? true : false);
  bool is_hal_meta_in = ((pack.hal_meta_in != nullptr) ? true : false);
  bool is_app_meta_out = ((pack.app_meta_out != nullptr) ? true : false);
  bool is_hal_meta_out = ((pack.hal_meta_out != nullptr) ? true : false);

  bool is_ccm_matrix = ((pack.ccm_matrix != nullptr) ? true : false);
  bool is_hlr_hdr_ratio = ((pack.hlr_hdr_ratio < 0) ? false : true);

  auto converter = MappinginfoConverter::createInstance();
  const char* stage_name = converter->factorToString(
      NSIspTuning::EDim_Stage, pack.stage);

  ainrLogD(
      "stage: %s(%d), "
      "is_timgi_raw: %d, is_timgo_raw: %d, "
      "is_timgi_yuv: %d, "
      "is_imgi_yuv: %d, is_tnci: %d, "
      "is_img3o: %d, is_img2o: %d, is_tncso: %d, "
      "is_app_meta_in: %d, is_hal_meta_in: %d, "
      "is_app_meta_out: %d, is_hal_meta_out: %d, "
      "is_ccm_matrix: %d, is_hlr_hdr_ratio: %d",
      stage_name, pack.stage,
      is_timgi_raw, is_timgo_raw,
      is_timgi_yuv,
      is_imgi_yuv, is_tnci,
      is_img3o, is_img2o, is_tncso,
      is_app_meta_in, is_hal_meta_in,
      is_app_meta_out, is_hal_meta_out,
      is_ccm_matrix, is_hlr_hdr_ratio);
}

MVOID Isp::setP2ISPInfo() {
  if (isphal_) {
    isphal_->queryISPBufferInfo(&isphal_info_);
  }
}

void Isp::waitLSCPreprocess() {
  CAM_ULOGM_TAGLIFE("wait LSC preprocess");

  std::unique_lock<std::mutex> lk(g_sensor_map_lock_);
  if (g_lsc_sensor_map_.count(cfg_.sensor_id) > 0 &&
      g_lsc_sensor_map_[cfg_.sensor_id] == true) {
    return;
  }
  ainrLogD("wait LSC pre-process +");
  cv_.wait(lk);
  ainrLogD("wait LSC pre-process -");
}

std::shared_ptr<IBuf> Isp::allocateTuning(const MSize& timgiSize) {
  // create tuning buffer
  IBuf::Param tuning_param(
    "tuning",
    getImgsysMetaSize(timgiSize),
    1,
    NSCam::eImgFmt_ISP_TUNING);
  std::shared_ptr<IBuf> tuning = IBuf::create(tuning_param);
  tuning->alloc();
  return tuning;
}

std::shared_ptr<IIsp>
IIsp::create(const IIsp::Config &cfg) {
  return std::make_shared<Isp>(cfg);
}

};  // namespace aicapture
};  // namespace NSCam
