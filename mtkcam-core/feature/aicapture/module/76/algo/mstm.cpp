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

#define LOG_TAG "aicapture_MSTM"

#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/feature/faceresult/IFaceResultHandler.h>
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>
#include <mtkcam-core/isphal/IspControlBasic.h>

#include <memory>
#include <vector>

#include "./aicap_idx_struct_ext.h"
#include "./log.h"

#include "include/mstm.h"

using mcam::IImageBuffer;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eCategory;
using ISP_FD_INFO = mtk::isphal::CAMERA_TUNING_FD_INFO_T;

#define NDD_STAGE AIStage_MSTM
#define FD_TOLERANCE_NS 100000000

static_assert((sizeof(mtk::isphal::UserSettingAwb::debug_info)
        == sizeof(mtk::hal3a::mtk_hal3a_offlineAWB_output::bss_debug_info)),
    "ISPHAL & 3AHAL debug_info size error");

static_assert(
    (sizeof(mtk::hal3a::mtk_hal3a_ae_info::pipe_info)
        == sizeof(MSTMAEInfo::AEPipeInfo)),
    "AEPipeInfo size error");

namespace NSCam {
namespace aicapture {

MSTMAlgo::MSTMAlgo(Config &cfg)
  : init_(MFALSE) {
  cfg_ = cfg;

  core_ = decltype(core_)(MTKMSTM::createInstance(DRV_MSTM_OBJ_SW),
                          [](MTKMSTM* p) {p->destroyInstance();});

  if (core_ == nullptr) {
    ainrLogF("core init fail");
  }
}

MBOOL MSTMAlgo::process(Pack& pack) {
  waitInit();

  prepare(pack);

  calStatistic();

  processOfflineAWB(pack);

  processHighBitRaw(pack);

  processMSTMAlgo(pack);

  return MTRUE;
}

void MSTMAlgo::prepare(Pack& pack) {
  /*
   * prepare MSTM input
   */
  mstm_algo_in_.RawIN =
      reinterpret_cast<uint8_t*>(high_bit_raw_->get()->getBufVA(0));
  mstm_algo_in_.ImgWidth = cfg_.buf_size.w;
  mstm_algo_in_.ImgHeight = cfg_.buf_size.h;
  mstm_algo_in_.BayerOrder = cfg_.bayer_order;

  // prepare MSTMAEInfo
  mstm_algo_in_.MSTMAE.hdr_ratio = cfg_.mstm_param.imgsel_hdr_ratio;
  mstm_algo_in_.MSTMAE.ISO_1 = cfg_.mstm_param.iso_ne;
  mstm_algo_in_.MSTMAE.ISO_2 = cfg_.mstm_param.iso_se;
  mstm_algo_in_.MSTMAE.BV = cfg_.mstm_param.bv;
  mstm_algo_in_.MSTMAE.i4AEComp = cfg_.mstm_param.ae_comp;

  IMetadata::Memory ae_info;
  if (IMetadata::getEntry<IMetadata::Memory>(cfg_.hal_meta_in,
              MTK_3A_AE_PERFRAME_RESULT, ae_info)) {
    if (ae_info.size() != sizeof(mtk::hal3a::mtk_hal3a_ae_info)) {
      ainrLogF("ae_info info mismatch %zu,%zu",
              ae_info.size(), sizeof(mtk::hal3a::mtk_hal3a_ae_info));
    }
    auto info =
        reinterpret_cast<const mtk::hal3a::mtk_hal3a_ae_info*>(ae_info.array());
    memcpy(&mstm_algo_in_.MSTMAE.AEPipeInfo, &info->pipe_info,
        sizeof(mstm_algo_in_.MSTMAE.AEPipeInfo));
  }

  ainrLogD("[MSTMAE] hdr_ratio:%f, ISO_1:%d, ISO_2:%d, BV:%d, i4AEComp:%d",
      mstm_algo_in_.MSTMAE.hdr_ratio,
      mstm_algo_in_.MSTMAE.ISO_1, mstm_algo_in_.MSTMAE.ISO_2,
      mstm_algo_in_.MSTMAE.BV, mstm_algo_in_.MSTMAE.i4AEComp);

  // prepare MSTMDBInfo
  cfg_.tuning_provider->getMSTMTuning(mstm_algo_in_.MSTMDB);

  // prepare MSTMFDInfo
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
      mstm_algo_in_.MSTMFD.u4FaceNum = fdInfo->number_of_faces;
      for (auto i = 0; i < fdInfo->number_of_faces; ++i) {
        auto& face = mstm_algo_in_.MSTMFD.FaceInfo[i];
        face.u4WinStaX = fdInfo->faces_origin[i].rect[0];
        face.u4WinStaY = fdInfo->faces_origin[i].rect[1];
        face.u4WinEndX = fdInfo->faces_origin[i].rect[2];
        face.u4WinEndY = fdInfo->faces_origin[i].rect[3];
        ainrLogD("face%u rect:%d,%d,%d,%d", i,
                fdInfo->faces_origin[i].rect[0],
                fdInfo->faces_origin[i].rect[1],
                fdInfo->faces_origin[i].rect[2],
                fdInfo->faces_origin[i].rect[3]);
      }
    }
    return true;
  }();

  // prepare MSTMISPInfo
  mstm_algo_in_.MSTMISP.isp_gain = cfg_.bss_ae_info.dgn_gain;

  /*
   * prepare MSTM output
   */
  mstm_algo_out_->RawOUT =
      reinterpret_cast<uint16_t*>(pack.out_buffer->getBufVA(0));
  mstm_algo_out_->ImgWidth = cfg_.buf_size.w;
  mstm_algo_out_->ImgHeight = cfg_.buf_size.h;

  // read back mstm_algo_in_
  odtReadBack(pack);
}

void MSTMAlgo::calStatistic() {
  CAM_ULOGM_TAGLIFE("DRC_PROC_STATISTIC");
  ainrLogD("%s+", __func__);

  core_->MSTMDGain(
      &mstm_algo_in_.MSTMISP, &mstm_algo_out_->DRCISPReg);

  ainrLogD("%s-", __func__);
}

void MSTMAlgo::processOfflineAWB(Pack& pack) {
  if (!cfg_.is_offline_awb)
    return;

  // DNG && LSC before SWAA
  auto swaa_in = aflsc_raw_->get().get();
  swaa_in->setColorArrangement(cfg_.bayer_order);

  IIsp::AFLSCPack isp_pack = {
    .raw_in = pack.out_buffer,
    .raw_out = swaa_in,
    .app_meta_in = cfg_.app_meta_in,
    .app_meta_out = cfg_.app_meta_out,
    .hal_meta_in = cfg_.hal_meta_in,
    .hal_meta_out = cfg_.hal_meta_out,
    .dgn_gain = static_cast<MINT32>(mstm_algo_out_->DRCISPReg.DGN_VALUE),
    .frame_idx = pack.frame_idx,
  };

  cfg_.isp_processor->processAFLSC(isp_pack);

  // set invalide before CPU usage
  swaa_in->syncCache(mcam::eCACHECTRL_INVALID);

  auto aaa_hal = mtk::hal3a::IHal3AAssist::createInstance(
      static_cast<uint32_t>(cfg_.sensor_id));
  int32_t stat_buf_size = aaa_hal->getStatBufferSize();

  // create aflsc_stat
  IBuf::Param param(
      "aflsc_stat", stat_buf_size, 1, NSCam::eImgFmt_ISP_TUNING);
  auto aflsc_stat = IBuf::alloc(param);

  if (!aflsc_stat) {
    ainrLogF("alloc aflsc_stat fail!!!");
    return;
  }

  mtk::hal3a::mtk_hal3a_offlineAWB_input offline_awb_in = {
    .image_input = swaa_in,
    .stat = reinterpret_cast<void*>(aflsc_stat->get()->getBufVA(0)),
    .stat_size = stat_buf_size,
    .hal_meta = cfg_.hal_meta_in,
    .app_meta = cfg_.app_meta_in,
  };

  mtk::hal3a::mtk_hal3a_offlineAWB_output offline_awb_out{};
  offline_awb_out.output_hal_meta = cfg_.hal_meta_in;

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
        cfg_.hal_meta_in, MTK_ISP_AWB_GAIN, awb_buffer);
  }
}

void MSTMAlgo::processHighBitRaw(Pack& pack) {
  auto out_buf = high_bit_raw_->get().get();
  out_buf->setColorArrangement(cfg_.bayer_order);

  IIsp::BeforeMSTMPack isp_pack = {
    .raw_in = pack.out_buffer,
    .raw_out = out_buf,
    .app_meta_in = cfg_.app_meta_in,
    .app_meta_out = cfg_.app_meta_out,
    .hal_meta_in = cfg_.hal_meta_in,
    .hal_meta_out = cfg_.hal_meta_out,
    .hlr_hdr_ratio =
       static_cast<MINT32>(mstm_algo_out_->DRCISPReg.HLR_HDR_RATIO),
    .dgn_gain =
        static_cast<MINT32>(mstm_algo_out_->DRCISPReg.DGN_VALUE),
  };

  cfg_.isp_processor->processBeforeMSTM(isp_pack);
}

void MSTMAlgo::processMSTMAlgo(Pack& pack) {
  CAM_ULOGM_TAGLIFE("MSTM_PROC_MAIN");

  // set invalid before CPU usage
  high_bit_raw_->get()->syncCache(mcam::eCACHECTRL_INVALID);

  ainrLogD("%s+", __func__);

  core_->MSTMMain(&mstm_algo_in_, mstm_algo_out_.get());

  ainrLogD("%s-", __func__);

  // set flush before ISP usage
  pack.out_buffer->syncCache(mcam::eCACHECTRL_FLUSH);

  // Copy result to Metadata
  IMetadata::Memory ltm_buffer;
  int ltm_size = static_cast<int>(sizeof(HWLTMCurve));
  ltm_buffer.resize(ltm_size);
  if (ltm_buffer.editArray()) {
    memcpy(reinterpret_cast<void*>(ltm_buffer.editArray()),
        &(mstm_algo_out_->MSTMHWLTMCurve), ltm_size);
    IMetadata::setEntry<IMetadata::Memory>(cfg_.hal_meta_in,
        MTK_ISP_DRC_CURVE, ltm_buffer);
  }

  IMetadata::Memory tnc_buffer;
  int tnc_size = static_cast<int>(sizeof(MSTMTNCInfo));
  tnc_buffer.resize(tnc_size);
  if (tnc_buffer.editArray()) {
    memcpy(reinterpret_cast<void*>(tnc_buffer.editArray()),
        &(mstm_algo_out_->MSTMTNC), tnc_size);
    IMetadata::setEntry<IMetadata::Memory>(cfg_.hal_meta_in,
        MTK_FEATURE_AI_SHUTTER_TNC_INFO, tnc_buffer);
  }
}

void MSTMAlgo::odtReadBack(Pack& pack) {
  if (cfg_.odt->is_enable() == 0) {
    return;
  }

  // read data
  if (!cfg_.odt->readImage(pack.out_buffer,
      eModule::kIMGI_T1, AIStage_RAW_BEFOREDRC, pack.frame_idx)) {
    ainrLogW("cannot read rawBeforeDRC buffer (frame_idx:%d)", pack.frame_idx);
  }

  cfg_.odt->readData(&mstm_algo_in_, sizeof(MSTMInput),
      eModule::kAISHUTTER20_MSTMCORE_IN_MSTMINPUT,
      NDD_STAGE, pack.frame_idx, 0);

  // update RawIn
  mstm_algo_in_.RawIN =
      reinterpret_cast<uint8_t*>(high_bit_raw_->get()->getBufVA(0));

  // update MSTMDBInfo
  cfg_.tuning_provider->getMSTMTuning(mstm_algo_in_.MSTMDB);
}

MBOOL MSTMAlgo::init() {
  CAM_ULOGM_TAGLIFE("Init MSTM");
  ainrLogD("init+");

  if (cfg_.is_offline_awb) {
    // create 16-bit aflsc raw
    CAM_ULOGM_TAGLIFE("allocate aflsc_raw");
    IBuf::Param param("aflsc_raw", cfg_.buf_size.w, cfg_.buf_size.h,
        NSCam::eImgFmt_BAYER16_UNPAK);
    aflsc_raw_ = IBuf::alloc(param);
  }

  // create 22-bit high-bit raw
  {
    CAM_ULOGM_TAGLIFE("allocate 22b pak raw");
    IBuf::Param param("high_bit_raw", cfg_.buf_size.w, cfg_.buf_size.h,
            NSCam::eImgFmt_BAYER22_PAK);
    high_bit_raw_ = IBuf::alloc(param);
  }

  mstm_algo_out_ = std::make_unique<MSTMOutput>();

  {
    CAM_ULOGM_TAGLIFE("Init MSTM algo");
    mstm_init_.ImgWidth = cfg_.buf_size.w;
    mstm_init_.ImgHeight = cfg_.buf_size.h;

    // prepare NDD
    eCategory category;
    DumpData dump_data;
    dump_data.mStage = NDD_STAGE;
    dump_data.mSensorId = cfg_.sensor_id;
    CaptureNddProvider::prepareNDDData(
        *cfg_.hal_meta_in, dump_data, category, ndd_data_);
    mstm_init_.MSTMDumpInfo.pNddData = reinterpret_cast<void*>(&ndd_data_);

    core_->MSTMInit(&mstm_init_);
  }

  {
    std::lock_guard<std::mutex> lk(lock_);
    init_ = MTRUE;
  }

  cv_.notify_all();

  ainrLogD("init-");

  return MTRUE;
}

MBOOL MSTMAlgo::waitInit() {
  CAM_ULOGM_TAGLIFE("wait MSTM init");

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
