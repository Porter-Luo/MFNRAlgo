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

#define LOG_TAG "aicapture_tuning"

#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>

#include <BasicModule/auto/isp/isp_db_Type.h>

#include <memory>

#include "./aicap_idx_struct_ext.h"
#include "./log.h"

#include "include/tuning.h"

using NSCam::TuningUtils::eModule;

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;

namespace NSCam {
namespace aicapture {
Tuning::Tuning(const InitParam& init_param)
    : init_param_(init_param) {
  {
    CAM_ULOGM_TAGLIFE("tuningProvider init");
    tuning_provider_ =
        std::make_shared<CaptureTuningProvider>(init_param.sensor_id);
  }

  bpc_en_ = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.aicapture.bpc.en", 0);

  ob_ = 0;
}

Tuning::~Tuning() {
  // empty destructor
}

void Tuning::prepareTuning(const PreparePack& param) {
#define GET_TUNING(TYPE, ENUM, STAGE)                                 \
{                                                                     \
  auto tuning = tuning_provider_->query<TYPE>(param.meta, STAGE);     \
  if (init_param_.odt && init_param_.odt->is_enable()) {              \
    init_param_.odt->readData(reinterpret_cast<void*>(tuning.get()),  \
            sizeof(TYPE), ENUM, STAGE, param.bss_frame_idx);          \
  }                                                                   \
}

#define GET_TUNING_N_DUMP(TYPE, ENUM, STAGE)                          \
{                                                                     \
  auto tuning = tuning_provider_->query<TYPE>(param.meta, STAGE);     \
  if (init_param_.odt && init_param_.odt->is_enable()) {              \
    init_param_.odt->readData(reinterpret_cast<void*>(tuning.get()),  \
            sizeof(TYPE), ENUM, STAGE, param.bss_frame_idx);          \
  }                                                                   \
                                                                      \
  DumpData data(ENUM, STAGE, init_param_.sensor_id);                  \
  CaptureNddProvider::dump(                                           \
      LOG_TAG, *param.meta, reinterpret_cast<void*>(tuning.get()),    \
      sizeof(TYPE), data);                                            \
}

#define GET_TUNING_W_LAYER(TYPE, ENUM, STAGE, LAYER)                  \
{                                                                     \
  auto tuning = tuning_provider_->query<TYPE>(param.meta, STAGE);     \
  if (init_param_.odt && init_param_.odt->is_enable()) {              \
    init_param_.odt->readData(reinterpret_cast<void*>(tuning.get()),  \
            sizeof(TYPE), ENUM, STAGE, param.bss_frame_idx, LAYER);   \
  }                                                                   \
}

  switch (init_param_.algo) {
    case ICore::Algo::kAinr:
      prepareTuning_AINR(param);
      break;
    case ICore::Algo::kAihdr:
      prepareTuning_AIHDR(param);
      break;
    case ICore::Algo::kAishutter1_0:
      prepareTuning_AIS1(param);
      break;
    case ICore::Algo::kAishutter2_0:
      prepareTuning_AIS2(param);
      break;
    default:
      break;
  }
}

void Tuning::prepareTuning_AIHDR(const PreparePack& param) {
  prepareTuning_AIISP(param);
  prepareTuning_DRC(param);
  prepareTuning_SWME(param);
}

void Tuning::prepareTuning_AINR(const PreparePack& param) {
  prepareTuning_AIISP(param);
  prepareTuning_SWME(param);
}

void Tuning::prepareTuning_AIS1(const PreparePack& param) {
  prepareTuning_AIISP(param);
  prepareTuning_SWME(param);
}

void Tuning::prepareTuning_AIS2(const PreparePack& param) {
  prepareTuning_AIS2AIISP(param);
  prepareTuning_MSTM(param);
  prepareTuning_SWME(param);
}

void Tuning::prepareTuning_AIISP(const PreparePack& param) {
  GET_TUNING_N_DUMP(isp_aiispisoapupart1_Param,
      eModule::kAPU_TUNING, AIStage_AIBLEND);
  GET_TUNING_N_DUMP(isp_aiispisopostsw_Param,
      eModule::kPOST_SW, AIStage_AIBLEND);

  {
    auto tuning = tuning_provider_->get<isp_aiispisoapupart1_Param>();
    if (tuning->AIISP_APU_Part1_Noise_RAW_BPC_EN > 0 || bpc_en_ > 0) {
      bpc_en_ = 1;
    }
    ob_ = tuning->AIISP_APU_Part1_PreSW_OB;
  }
}

void Tuning::prepareTuning_AIS2AIISP(const PreparePack& param) {
  GET_TUNING_N_DUMP(isp_aishutter20isoapupart1_Param,
      eModule::kAPU_TUNING, AIStage_AIBLEND);
  GET_TUNING_N_DUMP(isp_aishutter20isopostsw_Param,
      eModule::kPOST_SW, AIStage_AIBLEND);

  {
    auto tuning = tuning_provider_->get<isp_aishutter20isoapupart1_Param>();
    if (tuning->AISHUTTER20_APU_Part1_Noise_RAW_BPC_EN > 0 || bpc_en_ > 0) {
      bpc_en_ = 1;
    }
    ob_ = tuning->AISHUTTER20_APU_Part1_PreSW_OB;
  }
}

void Tuning::prepareTuning_DRC(const PreparePack& param) {
  GET_TUNING_W_LAYER(isp_aiispisodrc_Param,
      eModule::kAIHDR_DRCCORE_IN_NVRAM, AIStage_DRC, 0);
  GET_TUNING_W_LAYER(isp_aiispdrctbl1_Param,
      eModule::kAIHDR_DRCCORE_GTM_LV, AIStage_DRC, 0);
  GET_TUNING_W_LAYER(isp_aiispdrctbl2_Param,
      eModule::kAIHDR_DRCCORE_LIN_TSF, AIStage_DRC, 0);
}

void Tuning::prepareTuning_MSTM(const PreparePack& param) {
  GET_TUNING_W_LAYER(isp_aishutter20isomstm_Param,
      eModule::kAISHUTTER20_MSTMCORE_IN_NVRAM,
      AIStage_MSTM, 0);
  GET_TUNING_W_LAYER(isp_aishutter20mstmtbl1_Param,
      eModule::kAISHUTTER20_MSTMCORE_IN_NVRAMTABLE1LIST,
      AIStage_MSTM, 0);
  GET_TUNING_W_LAYER(isp_aishutter20mstmtbl2_Param,
      eModule::kAISHUTTER20_MSTMCORE_IN_NVRAMTABLE2LIST,
      AIStage_MSTM, 0);
  GET_TUNING_W_LAYER(isp_aishutter20mstmtbl3_Param,
      eModule::kAISHUTTER20_MSTMCORE_IN_NVRAMTABLE3LIST,
      AIStage_MSTM, 0);
  GET_TUNING_W_LAYER(isp_aishutter20mstmtbl4_Param,
      eModule::kAISHUTTER20_MSTMCORE_IN_NVRAMTABLE4LIST,
      AIStage_MSTM, 0);
  GET_TUNING_W_LAYER(isp_aishutter20mstmtbl5_Param,
      eModule::kAISHUTTER20_MSTMCORE_IN_NVRAMTABLE5LIST,
      AIStage_MSTM, 0);
}

void Tuning::prepareTuning_SWME(const PreparePack& param) {
  GET_TUNING_N_DUMP(isp_swme_Param,
      eModule::kSWME_TUNING, AIStage_SWME);
  GET_TUNING_N_DUMP(isp_hg_Param,
      eModule::kHOMO_PARA, AIStage_SWME);
}

void Tuning::getAIBCInitTuning(AIBCWRAPPER_INIT_IN_STRUCT& dst) {
  if (init_param_.algo != ICore::kAishutter2_0) {
    dst.tuningBuffer.apu_part1 =
        tuning_provider_->get<isp_aiispisoapupart1_Param>().get();
    dst.tuningBuffer.postsw =
        tuning_provider_->get<isp_aiispisopostsw_Param>().get();
  } else {
    dst.tuningBuffer.apu_part1 =
        tuning_provider_->get<isp_aishutter20isoapupart1_Param>().get();
    dst.tuningBuffer.postsw =
        tuning_provider_->get<isp_aishutter20isopostsw_Param>().get();
  }
}

void Tuning::getAIBCProcTuning(AIBCWRAPPER_PROC_IN_STRUCT& dst) {
  if (init_param_.algo != ICore::kAishutter2_0) {
    dst.tuningBuffer.apu_part1 =
        tuning_provider_->get<isp_aiispisoapupart1_Param>().get();
    dst.tuningBuffer.postsw =
        tuning_provider_->get<isp_aiispisopostsw_Param>().get();
  } else {
    dst.tuningBuffer.apu_part1 =
        tuning_provider_->get<isp_aishutter20isoapupart1_Param>().get();
    dst.tuningBuffer.postsw =
        tuning_provider_->get<isp_aishutter20isopostsw_Param>().get();
  }
}

void Tuning::getAIBCUnpackTuning(
      AIBCWRAPPER_CONFIG_UNPACK_BAYER_IN_STRUCT& dst) {
  if (init_param_.algo != ICore::kAishutter2_0) {
    dst.tuningBuffer.apu_part1 =
        tuning_provider_->get<isp_aiispisoapupart1_Param>().get();
    dst.tuningBuffer.postsw =
        tuning_provider_->get<isp_aiispisopostsw_Param>().get();
  } else {
    dst.tuningBuffer.apu_part1 =
        tuning_provider_->get<isp_aishutter20isoapupart1_Param>().get();
    dst.tuningBuffer.postsw =
        tuning_provider_->get<isp_aishutter20isopostsw_Param>().get();
  }
}

void Tuning::getDRCTuning(DRCISPInfo& dst) {
  dst.NVRAMTable =
      tuning_provider_->get<isp_aiispisodrc_Param>().get();
  dst.NVRAMTable1List =
      tuning_provider_->get<isp_aiispdrctbl1_Param>().get();
  dst.NVRAMTable2List =
      tuning_provider_->get<isp_aiispdrctbl2_Param>().get();
}

void Tuning::getHomoTuning(HG_PROC1_IN_STRUCT& dst) {
  dst.tuningBuffer.hg =
      tuning_provider_->get<isp_hg_Param>().get();
}

void Tuning::getBlurTuning(BLUR_IN_STRUCT& dst) {
  if (init_param_.algo != ICore::kAishutter2_0) {
    dst.tuningBuffer.apu_part1 =
        tuning_provider_->get<isp_aiispisoapupart1_Param>().get();
  } else {
    dst.tuningBuffer.apu_part1 = reinterpret_cast<isp_aiispisoapupart1_Param*>(
        tuning_provider_->get<isp_aishutter20isoapupart1_Param>().get());
  }
}

void Tuning::getMSTMTuning(MSTMDBInfo& dst) {
  dst.NVRAMTable =
      tuning_provider_->get<isp_aishutter20isomstm_Param>().get();
  dst.NVRAMTable1List =
      tuning_provider_->get<isp_aishutter20mstmtbl1_Param>().get();
  dst.NVRAMTable2List =
      tuning_provider_->get<isp_aishutter20mstmtbl2_Param>().get();
  dst.NVRAMTable3List =
      tuning_provider_->get<isp_aishutter20mstmtbl3_Param>().get();
  dst.NVRAMTable4List =
      tuning_provider_->get<isp_aishutter20mstmtbl4_Param>().get();
  dst.NVRAMTable5List =
      tuning_provider_->get<isp_aishutter20mstmtbl5_Param>().get();
}

void Tuning::getSWMETuning(IMFBLL_SET_PROC_INFO_STRUCT& dst) {
  dst.pSWMENvram = tuning_provider_->get<isp_swme_Param>().get();
}

std::shared_ptr<ITuning>
ITuning::create(
    const InitParam& init_param) {
  return std::make_shared<Tuning>(init_param);
}

};  // namespace aicapture
};  // namespace NSCam
