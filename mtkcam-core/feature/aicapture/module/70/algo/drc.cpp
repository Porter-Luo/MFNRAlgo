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

#define LOG_TAG "aicapture_DRC"

#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h>
#include <mtkcam-interfaces/feature/faceresult/IFaceResultHandler.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>
#include <mtkcam-core/isphal/IspControlBasic.h>

#include <memory>
#include <vector>

#include "./aicap_idx_struct_ext.h"
#include "./log.h"

#include "include/drc.h"

using mcam::IImageBuffer;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eCategory;
using ISP_FD_INFO = mtk::isphal::CAMERA_TUNING_FD_INFO_T;

#define NDD_STAGE AIStage_DRC
#define FD_TOLERANCE_NS 100000000

namespace NSCam {
namespace aicapture {

DRCAlgo::DRCAlgo(Config &cfg)
  : init_(MFALSE) {
  cfg_ = cfg;

  core_ = decltype(core_)(MTKDRC::createInstance(DRV_DRC_OBJ_SW),
                          [](MTKDRC* p) {p->destroyInstance();});

  if (core_ == nullptr) {
    ainrLogF("core init fail");
  }
}

MBOOL DRCAlgo::process(Pack& pack) {
  waitInit();

  prepare(pack);

  calStatistic(pack);

  processHighBitRaw(pack);

  processDRCAlgo(pack);

  return MTRUE;
}

void DRCAlgo::parseMeta(Pack& pack) {
  auto app_meta = cfg_.app_meta_in;
  auto hal_meta = cfg_.hal_meta_in;

  // prepareFD
  auto prepareFD = [&]() {
    auto fdContainer = IFDContainer::createInstance(
        LOG_TAG, IFDContainer::eFDContainer_ISP_Opt_Read);

    MINT64 timestamp = 0;
    if (!IMetadata::getEntry<MINT64>(cfg_.hal_meta_in,
        MTK_P1NODE_FRAME_START_TIMESTAMP, timestamp)) {
      ainrLogW("cannot parse MTK_P1NODE_FRAME_START_TIMESTAMP");
      return false;
    }

    auto createFaceDataPtr = [&fdContainer](
        const MINT64& tsStart,
        const MINT64& tsEnd) {
      using FaceData = vector<FD_DATATYPE*>;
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
      ainrLogW("timestamp:%" PRId64 " get FD failed", timestamp);
      return false;
    }

    ainrLogD("timestamp:%" PRId64 " get FD(timestamp:%" PRId64 ")",
        timestamp, (*foundItem)->facedata.timestamp);

    // AA to TG domain
    MINT32 sensorMode = 0;
    if (!IMetadata::getEntry<MINT32>(cfg_.hal_meta_in,
        MTK_P1NODE_SENSOR_MODE, sensorMode)) {
      ainrLogW("cannot parse MTK_P1NODE_SENSOR_MODE");
      return false;
    }

    auto fdInfo =
        std::make_shared<MtkCameraFaceMetadata>((*foundItem)->facedata);
    auto pFaceResultHandler =
        std::make_shared<NSCam::faceresult::IFaceResultHandler>();
    pFaceResultHandler->convertResultToTGDomain(
        cfg_.sensor_id, sensorMode, fdInfo.get());

    if (fdInfo && (fdInfo->number_of_faces > 0)) {
      face_data_.u4FaceNum = fdInfo->number_of_faces;
      for (auto i = 0; i < fdInfo->number_of_faces; ++i) {
        auto& face = face_data_.FaceInfo[i];
        face.u4WinStaX = fdInfo->faces[i].rect[0];
        face.u4WinStaY = fdInfo->faces[i].rect[1];
        face.u4WinEndX = fdInfo->faces[i].rect[2];
        face.u4WinEndY = fdInfo->faces[i].rect[3];
        ainrLogD("face%u rect:%d,%d,%d,%d", i,
                fdInfo->faces[i].rect[0], fdInfo->faces[i].rect[1],
                fdInfo->faces[i].rect[2], fdInfo->faces[i].rect[3]);
      }
    }
    return true;
  }();
}

void DRCAlgo::prepare(Pack& pack) {
  parseMeta(pack);

  // prepare DRCInput
  {
    DRCInput &cfg = drc_algo_in_.DrcIn;
    cfg.ImgWidth = cfg_.buf_size.w;
    cfg.ImgHeight = cfg_.buf_size.h;
    cfg.BayerOrder = cfg_.bayer_order;
    cfg.RawIN =
        reinterpret_cast<uint16_t*>(high_bit_raw_->get()->getBufVA(0));
    cfg.mtkCameraFaceMetadata = &face_data_;
  }

  {
    DRCAEInfo &cfg = drc_algo_in_.DrcAe;

    auto buildAeInfo = [](const struct AeSetting &in, DRC_IMG_AE_INFO &out) {
      out.s8Exposuretime = in.exposure_time;
      out.u4SensorGain = in.sensor_gain;
      out.u4DGNGain = in.dgn_gain;
    };

    buildAeInfo(cfg_.sse_ae_info, cfg.sSSE);
    buildAeInfo(cfg_.se_ae_info, cfg.sSE);
    buildAeInfo(cfg_.ne_ae_info, cfg.sNE_Capture);
    buildAeInfo(cfg_.le_ae_info, cfg.sLE);

    // TODO(MTK) use latest preview info so far
    auto aaa_hal = mtk::hal3a::IHal3AAssist::createInstance(
            static_cast<uint32_t>(cfg_.sensor_id));
    struct mtk::hal3a::mtk_hal3a_info prev_3a_info;
    aaa_hal->get3AInfo(&prev_3a_info);
    if (pack.flash == MTRUE) {
      cfg.sNE_Preview = {
          .s8Exposuretime = pack.prev_shutter,
          .u4SensorGain = pack.prev_sensor_gain,
          .u4DGNGain = pack.prev_dgn_gain,
      };
      ainrLogD("flash ae %u/%u/%u; last ae %u/%u/%u",
              pack.prev_shutter,
              pack.prev_sensor_gain,
              pack.prev_dgn_gain,
              prev_3a_info.ae_info.ae_exposure_time,
              prev_3a_info.ae_info.ae_sensor_gain,
              prev_3a_info.ae_info.ae_dgn_gain);
    } else {
      cfg.sNE_Preview = {
          .s8Exposuretime = prev_3a_info.ae_info.ae_exposure_time,
          .u4SensorGain = prev_3a_info.ae_info.ae_sensor_gain,
          .u4DGNGain = prev_3a_info.ae_info.ae_dgn_gain,
      };
      ainrLogD("last ae %u/%u/%u",
              prev_3a_info.ae_info.ae_exposure_time,
              prev_3a_info.ae_info.ae_sensor_gain,
              prev_3a_info.ae_info.ae_dgn_gain);
    }

    cfg.i4LV = cfg_.bss_ae_info.lv;
  }

  {
    eCategory category;
    DumpData dump_data;
    dump_data.mStage = NDD_STAGE;
    dump_data.mSensorId = cfg_.sensor_id;
    CaptureNddProvider::prepareNDDData(
        *cfg_.hal_meta_in, dump_data, category, ndd_data_);
    drc_algo_in_.dumpInfo.pNddData = reinterpret_cast<void *>(&ndd_data_);
  }

  // prepare DRCISPInfo
  cfg_.tuning_provider->getDRCTuning(drc_algo_in_.DrcIsp);

  {
    drc_algo_out_->RawOUT =
        reinterpret_cast<uint16_t*>(pack.out_buffer->getBufVA(0));
  }

  // read back drc_algo_in_
  odtReadBack(pack.frame_idx);
}

void DRCAlgo::calStatistic(Pack& pack) {
  CAM_ULOGM_TAGLIFE("DRC_PROC_STATISTIC");
  ainrLogD("%s+", __func__);

  core_->DRCMain(DRC_PROC_STATISTICS, &drc_algo_in_,
          reinterpret_cast<void*>(drc_algo_out_.get()));

  ainrLogD("%s-", __func__);
}

void DRCAlgo::processHighBitRaw(Pack& pack) {
  auto out_buf = high_bit_raw_->get().get();

  out_buf->setColorArrangement(cfg_.bayer_order);

  IIsp::BeforeDRCPack isp_pack = {
    .raw_in = pack.out_buffer,
    .raw_out = out_buf,
    .app_meta_in = cfg_.app_meta_in,
    .app_meta_out = cfg_.app_meta_out,
    .hal_meta_in = cfg_.hal_meta_in,
    .hal_meta_out = cfg_.hal_meta_out,
    .hlr_hdr_ratio =
        static_cast<MINT32>(drc_algo_out_->DRCISPReg.HLR_HDR_RATIO),
  };

  cfg_.isp_processor->processBeforeDRC(isp_pack);
}

void DRCAlgo::processDRCAlgo(Pack& pack) {
  CAM_ULOGM_TAGLIFE("DRC_PROC_MAIN");
  ainrLogD("%s+", __func__);

  // set invalid before CPU usage
  high_bit_raw_->get()->syncCache(mcam::eCACHECTRL_INVALID);

  core_->DRCMain(DRC_PROC_APPLY, &drc_algo_in_,
          reinterpret_cast<void*>(drc_algo_out_.get()));

  // set flush before ISP usage
  pack.out_buffer->syncCache(mcam::eCACHECTRL_FLUSH);

  // Copy result to Metadata
  IMetadata::Memory ltm_buffer;
  int ltm_size = static_cast<int>(sizeof(AIHDR_DRC::HWLTMReg));
  ltm_buffer.resize(ltm_size);
  memcpy(reinterpret_cast<void*>(ltm_buffer.editArray()),
      &(drc_algo_out_->DRCHWLTMReg), ltm_size);
  IMetadata::setEntry<IMetadata::Memory>(cfg_.hal_meta_in,
      MTK_ISP_DRC_CURVE, ltm_buffer);

  ainrLogD("%s-", __func__);
}

void DRCAlgo::odtReadBack(MINT32 frame_idx) {
  if (cfg_.odt->is_enable() == 0) {
    return;
  }

  // read data
  cfg_.odt->readData(&drc_algo_in_, sizeof(DRC_IN_STRUCT),
      eModule::kAIHDR_DRCCORE_IN_STRUCT, NDD_STAGE, frame_idx, 0);

  cfg_.odt->readData(&face_data_, sizeof(AIHDR_DRC::FACE_DATA),
      eModule::kAIHDR_DRCCORE_IN_FACEINFO, NDD_STAGE, frame_idx, 0);

  // update DRCInput
  {
    DRCInput &cfg = drc_algo_in_.DrcIn;
    cfg.RawIN =
        reinterpret_cast<uint16_t*>(high_bit_raw_->get()->getBufVA(0));
    cfg.mtkCameraFaceMetadata = &face_data_;
  }

  // update DRCISPInfo
  cfg_.tuning_provider->getDRCTuning(drc_algo_in_.DrcIsp);

  // update pNddData
  {
    eCategory category;
    DumpData dump_data;
    dump_data.mStage = NDD_STAGE;
    dump_data.mSensorId = cfg_.sensor_id;
    CaptureNddProvider::prepareNDDData(
        *cfg_.hal_meta_in, dump_data, category, ndd_data_);
    drc_algo_in_.dumpInfo.pNddData = reinterpret_cast<void *>(&ndd_data_);
  }
}

MBOOL DRCAlgo::init() {
  CAM_ULOGM_TAGLIFE("Init DRC");
  ainrLogD("init+");

  // create 22-bit high-bit raw
  {
    IBuf::Param param("high_bit_raw", cfg_.buf_size.w, cfg_.buf_size.h,
            NSCam::eImgFmt_BAYER22_PAK);
    high_bit_raw_ = IBuf::alloc(param);
  }

  drc_algo_out_ = std::make_unique<DRC_OUT_STRUCT>();

  drc_init_.ImgWidth = cfg_.buf_size.w;
  drc_init_.ImgHeight = cfg_.buf_size.h;
  core_->DRCInit(&drc_init_, nullptr);

  {
    std::lock_guard<std::mutex> lk(lock_);
    init_ = MTRUE;
  }

  cv_.notify_all();

  ainrLogD("init-");

  return MTRUE;
}

MBOOL DRCAlgo::waitInit() {
  CAM_ULOGM_TAGLIFE("wait DRC init");

  std::unique_lock<std::mutex> lk(lock_);
  if (init_ == MFALSE) {
    ainrLogD("wait+");
    cv_.wait(lk);
    ainrLogD("wait-");
  }

  return MTRUE;
}

};  // namespace aicapture
};  // namespace NSCam
