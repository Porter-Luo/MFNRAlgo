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

#define LOG_TAG "aicapture_model"

#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>

#include <memory>
#include <vector>

#include "IBuf.h"
#include "./aicap_idx_struct_ext.h"
#include "./log.h"

#include "include/model.h"

#define NDD_STAGE AIStage_AIBLEND

using mcam::IImageBuffer;

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eCategory;

namespace NSCam {
namespace aicapture {

Model::Model(Config &cfg)
  : init_(MFALSE) {
  CAM_ULOGM_TAGLIFE("create Model");

  cfg_ = cfg;

  enum DRVAIBCWrapperObject_s type = DRV_AIBCWRAPPER_OBJ_NONE;
  if ((cfg_.algo & ICore::Algo::kAinr)
      || (cfg_.algo & ICore::Algo::kAishutter1_0)) {
    type = DRV_AIBCWRAPPER_OBJ_NRCORE;
  } else if (cfg_.algo & ICore::Algo::kAishutter2_0) {
    type = DRV_AIBCWRAPPER_OBJ_AIS2CORE;
  } else {
    ainrLogF("not support algo:%u", cfg_.algo);
  }

  ainrLogD("use model:%u for algo:%u", type, cfg_.algo);
  core_ = decltype(core_)(MTKAIBCWrapper::createInstance(type),
                          [](MTKAIBCWrapper* p) {p->destroyInstance();});

  if (core_ == nullptr) {
    ainrLogF("core init fail");
  }
}

enum AIBCWRAPPER_IMG_EV_TYPE convertEv(MINT32 ev) {
  auto out_ev = AIBCWRAPPER_IMG_EV_TYPE_UNKNOWN;

  if (ev == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT_SHORT) {
    out_ev = AIBCWRAPPER_IMG_EV_TYPE_SSE;
  } else if (ev == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT) {
    out_ev = AIBCWRAPPER_IMG_EV_TYPE_SE;
  } else if (ev == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL) {
    out_ev = AIBCWRAPPER_IMG_EV_TYPE_NE;
  } else if (ev == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_LONG) {
    out_ev = AIBCWRAPPER_IMG_EV_TYPE_LE;
  }

  return out_ev;
}

MBOOL Model::init(InitPack &pack) {
  CAM_ULOGM_TAGLIFE("init Model");
  ainrLogD("init+");

  AIBCWRAPPER_INIT_IN_STRUCT init;

  init.u4CoreNum = 8;
  init.u4Width  = cfg_.raw_size.w;
  init.u4Height = cfg_.raw_size.h;
  init.u4FrameNum = cfg_.frame_cnt;
  init.u4AiFlashMode = pack.flash;
  init.BaseFrameEvType = convertEv(cfg_.bss_ev_level);
  init.u4BayerOrder = cfg_.bayer_order;

  // dumpInfo
  eCategory category;
  DumpData dump_data;
  dump_data.mStage = NDD_STAGE;
  dump_data.mSensorId = cfg_.sensor_id;
  CaptureNddProvider::prepareNDDData(
      *pack.bss_hal_meta_in, dump_data, category, ndd_data_);
  init.dumpInfo.pNddData = reinterpret_cast<void *>(&ndd_data_);

  // tuningBuffer
  cfg_.tuning_provider->getAIBCInitTuning(init);

  core_->AIBCWrapperInit(&init, &proc_out_);

  // query working buffer
  core_->AIBCWrapperFeatureCtrl(AIBCWRAPPER_FTCTRL_GET_PROC_INFO,
          nullptr, &proc_info_out_);

#define PREPARE_BUF(SIZE, INFO, BUF_NAME, MEM_V)                \
  {                                                             \
    int _cnt = 0;                                               \
    int _size = 0;                                              \
    for (int i = 0; i < SIZE; i++) {                            \
      if (proc_info_out_.INFO[i].u4Size == 0) {                 \
        ainrLogD("MDLA WM %s cnt: %d size: %d",                 \
                BUF_NAME, _cnt, _size);                         \
        break;                                                  \
      }                                                         \
      _cnt++;                                                   \
      _size = proc_info_out_.INFO[i].u4Size;                    \
      IBuf::Param param(BUF_NAME,                               \
              proc_info_out_.INFO[i].u4Size,                    \
              1, NSCam::eImgFmt_STA_BYTE);                      \
      param.need_va = 1;                                        \
      MEM_V.push_back(IBuf::alloc(param));                      \
      proc_info_in_.INFO[i] = proc_info_out_.INFO[i];           \
      auto buf = MEM_V.back()->get();                           \
      proc_info_in_.INFO[i].i4BuffFD = buf->getFD(0);           \
      proc_info_in_.INFO[i].prBuff =                            \
          reinterpret_cast<void*>(buf->getBufVA(0));            \
      ainrLogD("%s i4BuffFD: %d", BUF_NAME, buf->getFD(0));     \
    }                                                           \
  }

  if (cfg_.algo & ICore::Algo::kAishutter2_0) {
    // [Prepare] fill in proc_info_in_
    PREPARE_BUF(AIBCWRAPPER_MAX_DLA_BUF_NUM, rBuf, "AIMUB_NNBuf", wm_);
    // Isp7s flow
    if (cfg_.is_rgbw) {
      PREPARE_BUF(AIBCWRAPPER_MAX_DLA_BUF_NUM, rWBuf, "AIMUB_NNWBuf", wm_mono_);
    }
    PREPARE_BUF(AIBCWRAPPER_MAX_DLA_BUF_NUM, rTileBuf,
            "AIMUB_NNTileBuf", mean_wm_);
    PREPARE_BUF(AIBCWRAPPER_MAX_DLA_BUF_NUM, rADBSPadBuf,
            "AIMUB_NNAdbsBuf", adbs_wm_);
    PREPARE_BUF(AIBCWRAPPER_MAX_DGN_MAP_NUM, rDGNMapBuf,
            "AIMUB_NNDgnBuf", dgn_wm_);
    PREPARE_BUF(AIBCWRAPPER_MAX_DGN_MAP_NUM, rInvDGNMapBuf,
            "AIMUB_NNInvDgnBuf", inv_dgn_wm_);
  } else {
    // [Prepare] fill in proc_info_in_
    PREPARE_BUF(AIBCWRAPPER_MAX_DLA_BUF_NUM, rBuf, "AINR_NNBuf", wm_);
    // Isp7s flow
    if (cfg_.is_rgbw) {
      PREPARE_BUF(AIBCWRAPPER_MAX_DLA_BUF_NUM, rWBuf, "AINR_NNWBuf", wm_mono_);
    }
    PREPARE_BUF(AIBCWRAPPER_MAX_DLA_BUF_NUM, rTileBuf,
            "AINR_NNTileBuf", mean_wm_);
    PREPARE_BUF(AIBCWRAPPER_MAX_DLA_BUF_NUM, rADBSPadBuf,
            "AINR_NNAdbsBuf", adbs_wm_);
    PREPARE_BUF(AIBCWRAPPER_MAX_DGN_MAP_NUM, rDGNMapBuf,
            "AINR_NNDgnBuf", dgn_wm_);
    PREPARE_BUF(AIBCWRAPPER_MAX_DGN_MAP_NUM, rInvDGNMapBuf,
            "AINR_NNInvDgnBuf", inv_dgn_wm_);
  }

  // allocate tsfso buffer
  ainrLogD("Size of tsfso1:%d, tsfso2:%d",
    proc_out_.tsfso[0].u4Size, proc_out_.tsfso[1].u4Size);
  if (proc_out_.tsfso[0].u4Size > 0) {
    IBuf::Param tsfso_param("tsfso1", proc_out_.tsfso[0].u4Size, 1,
          NSCam::eImgFmt_STA_BYTE);
    tsfso1_ = IBuf::alloc(tsfso_param);
  }
  if (proc_out_.tsfso[1].u4Size > 0) {
    IBuf::Param tsfso_param("tsfso2", proc_out_.tsfso[1].u4Size, 1,
          NSCam::eImgFmt_STA_BYTE);
    tsfso2_ = IBuf::alloc(tsfso_param);
  }

  {
    std::lock_guard<std::mutex> lk(lock_);
    init_ = MTRUE;
  }

  cv_.notify_all();

  ainrLogD("init-");

  return MTRUE;
}

MBOOL Model::waitInit() {
  CAM_ULOGM_TAGLIFE("wait Model init");

  std::unique_lock<std::mutex> lk(lock_);
  if (init_ == MFALSE) {
    ainrLogD("wait+");
    cv_.wait(lk);
    ainrLogD("wait-");
  }

  return MTRUE;
}

MBOOL Model::preprocess(Pack& pack) {
  waitInit();

  // [Prepare 1] fill in proc_in_
  for (int i = 0; i < pack.inputs.size(); ++i) {
    fillInProcIn(pack, i);
  }

  for (int i = 0; i < 4; i++) {
    proc_in_.i4ObOffst[i] = pack.ob_offset[i];
    proc_in_.i4DgnGain[i] = pack.dgn_gain[i];
  }

  cfg_.tuning_provider->getAIBCProcTuning(proc_in_);

  auto fmt = pack.out_buffer->getImgFormat();
  if (fmt == NSCam::eImgFmt_BAYER12_UNPAK) {
    proc_in_.i4OutRawBitDepth = AIBCWRAPPER_OUT_RAW_12_BIT;
  } else if (fmt == NSCam::eImgFmt_BAYER14_UNPAK) {
    proc_in_.i4OutRawBitDepth = AIBCWRAPPER_OUT_RAW_14_BIT;
  } else if (fmt == NSCam::eImgFmt_BAYER16_UNPAK) {
    proc_in_.i4OutRawBitDepth = AIBCWRAPPER_OUT_RAW_16_BIT;
  } else {
    ainrLogF("unknown output fmt:%d", fmt);
  }

  // mtk_hal3a_flash_info =
  // AIBCWRAPPER_AI_FLASH_INFO + int32 pv_exp + int32 pv_afe + int32 pv_isp
  if (pack.flash_info) {
    const int size_oft = 12;
    if (pack.flash_info_size != sizeof(AIBCWRAPPER_AI_FLASH_INFO) + size_oft) {
      ainrLogF("flash_info size mismatch %u %zu", pack.flash_info_size,
              sizeof(AIBCWRAPPER_AI_FLASH_INFO) + size_oft);
    } else {
      ainrLogD("set flash info");
    }
    proc_in_.aiFlashInfo =
        reinterpret_cast<AIBCWRAPPER_AI_FLASH_INFO*>(pack.flash_info);

    DumpData data(eModule::kAIFLASH_INFO, NDD_STAGE, cfg_.sensor_id);
    CaptureNddProvider::dump(LOG_TAG, *pack.bss_hal_meta_in,
        reinterpret_cast<void*>(proc_in_.aiFlashInfo),
        sizeof(AIBCWRAPPER_AI_FLASH_INFO), data);
  }

  // [Prepare 2] fill in proc_out_
  proc_out_.outImg.u4Size = pack.out_buffer->getBufSizeInBytes(0);
  proc_out_.outImg.bUseIon = true;
  proc_out_.outImg.i4BuffFD = pack.out_buffer->getFD(0);
  proc_out_.outImg.prBuff =
      reinterpret_cast<void*>(pack.out_buffer->getBufVA(0));
  if (tsfso1_ && tsfso2_) {
    auto o1 = tsfso1_->get().get();
    auto o2 = tsfso2_->get().get();
    if (!o1 || !o2) {
      ainrLogF("tsfso buffer is created but not allocated");
    }

    proc_out_.tsfso[0].i4BuffFD = o1->getFD(0);
    proc_out_.tsfso[0].prBuff =
        reinterpret_cast<void*>(o1->getBufVA(0));
    proc_out_.tsfso[1].i4BuffFD = o2->getFD(0);
    proc_out_.tsfso[1].prBuff =
        reinterpret_cast<void*>(o2->getBufVA(0));
  }
  if (tsfso1_ && tsfso2_) {
    ainrLogD("outImg i4BuffFD: %d, tsfso[0] i4BuffFD: %d, "
             "tsfso[1] i4BuffFD: %d", proc_out_.outImg.i4BuffFD,
             proc_out_.tsfso[0].i4BuffFD, proc_out_.tsfso[1].i4BuffFD);
  } else {
    ainrLogD("outImg i4BuffFD: %d", proc_out_.outImg.i4BuffFD);
  }

  // [Prepare 3] fill in upk_cfg_
  auto& upk_cfg = proc_info_in_.rUpkCfgIn;
  upk_cfg.i4Width = cfg_.raw_size.w;
  upk_cfg.i4Height = cfg_.raw_size.h;
  upk_cfg.i4BaseStride = pack.inputs[0].bss_stride;
  upk_cfg.i4UVStride = pack.inputs[0].ref_stride;
  upk_cfg.i4OutBits = 12;
  upk_cfg.i4Mode = 1;

  cfg_.tuning_provider->getAIBCUnpackTuning(upk_cfg);

  for (int i = 0; i < 4; i++) {
    upk_cfg.i4ObOffst[i] = pack.ob_offset[i];
    upk_cfg.i4DgnGain[i] = pack.dgn_gain[i];
  }

  // [Operation 1] set proc info
  {
    CAM_ULOGM_TAGLIFE("set proc info");
    core_->AIBCWrapperFeatureCtrl(AIBCWRAPPER_FTCTRL_SET_PROC_INFO,
            &proc_info_in_, nullptr);
  }

  // [Operation 2] general operation
  {
    CAM_ULOGM_TAGLIFE("calculate frame mean");
    ainrLogD("frame mean+");
    core_->AIBCWrapperFeatureCtrl(AIBCWRAPPER_FTCTRL_GENERAL_OPERATION,
            &proc_in_, &proc_out_);
    ainrLogD("frame mean-");
  }
  return MTRUE;
}

MBOOL Model::process(Pack& pack) {
  // AINR does preprocess earlier with bss input
  // Should fill in reference input info into proc_in here
  if (cfg_.algo & ICore::Algo::kAinr) {
    for (int i = 1; i < cfg_.frame_cnt; ++i) {
      fillInProcIn(pack, i);
    }
  }

  // [Operation 3] model process
  {
    CAM_ULOGM_TAGLIFE("model processing");

    ainrLogD("model processing+");
    auto ret =
        core_->AIBCWrapperMain(AIBCWRAPPER_PROC, &proc_in_, &proc_out_);

    if (ret == S_AIBCWRAPPER_OK) {
      ainrLogD("MDLA processing -");
    } else if (ret == E_AIBCWRAPPER_BYPASS_DLA) {
      ainrLogE("MDLA processing bypass");
    } else {
      ainrLogF("MDLA processing fail");
    }
  }

  // store tsfo to metadata
  if (tsfso1_ && tsfso2_) {
    ICore::TSFInfo tsfInfo;
    tsfInfo.tsfso1_offset = static_cast<int>(sizeof(ICore::TSFInfo));
    tsfInfo.tsfso2_offset =
      static_cast<int>(sizeof(ICore::TSFInfo) + proc_out_.tsfso[0].u4Size);

    tsfInfo.total_size =
      static_cast<int>(sizeof(ICore::TSFInfo) + proc_out_.tsfso[0].u4Size +
                       proc_out_.tsfso[1].u4Size);

    IMetadata::Memory tsf_buffer;
    tsf_buffer.resize(tsfInfo.total_size);

    auto ptr = tsf_buffer.editArray();
    memcpy(reinterpret_cast<void*>(ptr),
        &(tsfInfo), sizeof(ICore::TSFInfo));
    memcpy(reinterpret_cast<void*>(ptr + tsfInfo.tsfso1_offset),
        proc_out_.tsfso[0].prBuff, proc_out_.tsfso[0].u4Size);
    memcpy(reinterpret_cast<void*>(ptr + tsfInfo.tsfso2_offset),
        proc_out_.tsfso[1].prBuff, proc_out_.tsfso[1].u4Size);
    IMetadata::setEntry<IMetadata::Memory>(pack.bss_hal_meta_in,
        MTK_ISP_TSF_INFO, tsf_buffer);

    // NDD dump tsfso
    DumpData tsfs_data1(eModule::kTSFSO_SW1, NDD_STAGE, cfg_.sensor_id);
    CaptureNddProvider::dump(LOG_TAG, *pack.bss_hal_meta_in,
        proc_out_.tsfso[0].prBuff,
        proc_out_.tsfso[0].u4Size, tsfs_data1);
    DumpData tsfs_data2(eModule::kTSFSO_SW2, NDD_STAGE, cfg_.sensor_id);
    CaptureNddProvider::dump(LOG_TAG, *pack.bss_hal_meta_in,
        proc_out_.tsfso[1].prBuff,
        proc_out_.tsfso[1].u4Size, tsfs_data2);
  }
  return MTRUE;
}

void Model::calToneMatrix(const struct AeSetting &dst,
          const struct AeSetting &src, std::vector<int> &matrix) {
  auto fillAeInfo = [](const struct AeSetting &info,
          AIBCWRAPPER_IMG_AE_INFO* coreAeInfo) -> void {
    coreAeInfo->s8Exposuretime = info.exposure_time;
    coreAeInfo->u4SensorGain = info.sensor_gain;
    coreAeInfo->u4DGNGain = info.dgn_gain;
  };

  AIBCWRAPPER_TONE_ALIGNMENT_IN_STRUCT input = {};
  fillAeInfo(src, &input.CurrentImgAeInfo);
  fillAeInfo(dst, &input.TargetImgAeInfo);
  AIBCWRAPPER_TONE_ALIGNMENT_OUT_STRUCT output = {};
  output.CCM = &matrix;
  core_->AIBCWrapperFeatureCtrl(AIBCWRAPPER_FTCTRL_TONE_ALIGNMENT,
          &input, &output);
}

void Model::fillInProcIn(Pack& pack, int index) {
  auto &buf = proc_in_.ImgBuf[index];
  if (pack.inputs[index].buf == nullptr) {
    ainrLogF("Frame %d buffer not ready, please check sw flow", index);
  }
  if (cfg_.is_rgbw && pack.inputs[index].mono_buf == nullptr) {
    ainrLogF("Frame %d mono buffer not ready, please check sw flow", index);
  }
  // u2Img
  buf.bIsBss = (pack.inputs[index].is_bss > 0);
  if (buf.bIsBss) {
    buf.BaseIn.u4Size = pack.inputs[index].buf->getBufSizeInBytes(0);
    buf.BaseIn.bUseIon = true;
    buf.BaseIn.i4BuffFD = pack.inputs[index].buf->getFD(0);
    buf.BaseIn.prBuff =
        reinterpret_cast<void*>(pack.inputs[index].buf->getBufVA(0));
    if (cfg_.is_rgbw) {
      buf.BaseWIn.u4Size = pack.inputs[index].mono_buf->getBufSizeInBytes(0);
      buf.BaseWIn.bUseIon = true;
      buf.BaseWIn.i4BuffFD = pack.inputs[index].mono_buf->getFD(0);
      buf.BaseWIn.prBuff =
        reinterpret_cast<void*>(pack.inputs[index].mono_buf->getBufVA(0));
    }
    proc_in_.u4ImgSize = pack.inputs[index].buf->getBufSizeInBytes(0);

    if (cfg_.is_rgbw) {
      ainrLogD("ImgBuf[%d] BaseIn i4BuffFD: %d, BaseWIn i4BuffFD: %d",
               index, buf.BaseIn.i4BuffFD, buf.BaseWIn.i4BuffFD);
    } else {
      ainrLogD("ImgBuf[%d] BaseIn i4BuffFD: %d",
               index, buf.BaseIn.i4BuffFD);
    }
  } else {
    buf.RefIn.u4Size = pack.inputs[index].buf->getBufSizeInBytes(0);
    buf.RefIn.bUseIon = true;
    buf.RefIn.i4BuffFD = pack.inputs[index].buf->getFD(0);
    buf.RefIn.prBuff =
        reinterpret_cast<void*>(pack.inputs[index].buf->getBufVA(0));
    if (cfg_.is_rgbw) {
      buf.RefWIn.u4Size = pack.inputs[index].mono_buf->getBufSizeInBytes(0);
      buf.RefWIn.bUseIon = true;
      buf.RefWIn.i4BuffFD = pack.inputs[index].mono_buf->getFD(0);
      buf.RefWIn.prBuff =
          reinterpret_cast<void*>(pack.inputs[index].mono_buf->getBufVA(0));
    }

    if (cfg_.is_rgbw) {
      ainrLogD("ImgBuf[%d] RefIn i4BuffFD: %d, RefWIn i4BuffFD: %d",
               index, buf.RefIn.i4BuffFD, buf.RefWIn.i4BuffFD);
    } else {
      ainrLogD("ImgBuf[%d] RefIn i4BuffFD: %d",
               index, buf.RefIn.i4BuffFD);
    }
  }
  buf.EvType = convertEv(pack.inputs[index].ae_info.ev_level);
  // ImgAeInfo
  auto &ae_info = buf.ImgAeInfo;
  ae_info.s8Exposuretime = pack.inputs[index].ae_info.exposure_time;
  ae_info.u4SensorGain = pack.inputs[index].ae_info.sensor_gain;
  ae_info.u4DGNGain = pack.inputs[index].ae_info.dgn_gain;

  ainrLogD("is_bss:%d, ev:%d", buf.bIsBss, buf.EvType);
}

};  // namespace aicapture
};  // namespace NSCam
