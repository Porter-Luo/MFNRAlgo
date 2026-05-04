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

#include <p2g/wrapper/ReadbackUtil.h>
#include <p2g/pathEngine/mtkcam_dep/depend_type.h>
#include <mtkcam-core/feature/pputil/AutoLog.h>

#include <memory>
#include <vector>

#include "tuning_mapping/cam_idx_struct_ext.h"
#include "../DebugControl.h"
#define PIPE_CLASS_TAG "ReadbackUtil"
#define PIPE_TRACE TRACE_READBACK_UTIL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::IOdtUtils;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {
namespace ReadbackUtil {

bool needReadBack(const PEU_Type& peuType) {
  switch (peuType) {
    case PEU_Type::UNKNOWN:     return false;
    case PEU_Type::CTRL_TYPE:   return false;
    default:                    return true;
  }
}

bool needReadBack(const PEU_DATA_TYPE& type) {
  switch (type) {
    case PEU_DATA_TYPE::UNKNOWN:  return false;
    case PEU_DATA_TYPE::IMG_IMG:  return true;
    case PEU_DATA_TYPE::META:     return false;
    case PEU_DATA_TYPE::IMG_STT:  return true;
    case PEU_DATA_TYPE::IMG_TUN:  return false;
    case PEU_DATA_TYPE::IMG_SYS:  return false;
    default:                      return false;
  }
}

eModule getModule(const PEU_PORT& port, const PEU_Stage& stage,
                  const PEU_Type& type) {
#define RET_EMODULE(casePort, module) \
  case PEU_PORT::casePort:            \
    return eModule::module;
#define SEL_EMODULE(casePort, caseStage, module1, module2) \
    case PEU_PORT::casePort:                               \
      return (stage == caseStage) ? eModule::module1 : eModule::module2;

  switch (port) {
    // HwIn
    case PEU_PORT::HWIN_IMGI:
      return (stage == HW_DS_HWMVP) ? eModule::kMMAP_X
             : (type == PEU_Type::HW_DIP) ? eModule::kIMGI_D1
             : eModule::kIMGI_T1;
    RET_EMODULE(HWIN_WPEI, kWPEI);
    RET_EMODULE(HWIN_VECI, kWPE_MAP_X);
    RET_EMODULE(HWIN_WPEI_TNR, kWPETI);
    RET_EMODULE(HWIN_VECI_TNR, kWPET_MAP_X);
    RET_EMODULE(HWIN_VIPI, kVIPI);
    RET_EMODULE(HWIN_RECI, kRECI_D1);
    RET_EMODULE(HWIN_RECI_D2, kRECI_D2);
    RET_EMODULE(HWIN_RECI_D3, kRECI_D3);
    RET_EMODULE(HWIN_TNR_WI, kTNRWI);
    RET_EMODULE(HWIN_TNR_MI, kTNRMI);
    RET_EMODULE(HWIN_TNR_SI, kTNRSI);
    RET_EMODULE(HWIN_TNR_CI, kTNRCI);
    RET_EMODULE(HWIN_TNR_LI, kTNRLI);
    RET_EMODULE(HWIN_TNR_VBI, kTNRVBI);
    RET_EMODULE(HWIN_CSMCSI, kCSMCSI);
    // HwIn ME
    RET_EMODULE(HWIN_ME0_CURR, kMEI_L0);
    RET_EMODULE(HWIN_ME1_CURR, kMEI_L1);
    RET_EMODULE(HWIN_ME0_PREV, kMEI_L0_P);
    RET_EMODULE(HWIN_ME1_PREV, kMEI_L1_P);
    RET_EMODULE(HWIN_ME_A_FST, kFST_M0);
    RET_EMODULE(HWIN_ME_A_FMB1, kFMB_L1_M0);
    RET_EMODULE(HWIN_ME_A_MV0, kMV_L0_M0);
    // RET_EMODULE(HWIN_ME_A_MV0_P, kMV_L0_M0_P);
    RET_EMODULE(HWIN_ME_A_MV1_P, kMV_L1_M0_P);
    RET_EMODULE(HWIN_ME_B_MV0_P, kMV_L0_M1_P);
    // RET_EMODULE(HWIN_ME_B_MV1_P, kMV_L1_M1_P);
    RET_EMODULE(HWIN_ME_A_MV0_P_1P, kMV_L0_M2_P);
    RET_EMODULE(HWIN_ME_A_MV1_P_1P, kMV_L1_M2_P);
    RET_EMODULE(HWIN_ME_A_MV0_P_1PM3, kMV_L0_M3_P);
    RET_EMODULE(HWIN_ME_A_MV1_P_1PM3, kMV_L1_M3_P);
    // 1PASS_MODE3 no need to readback MIL & FST
    SEL_EMODULE(HWIN_ME_MIL, HW_ME_1PASS_MODE_3, kDEBUGPORT, kMIL);
    SEL_EMODULE(HWIN_MM_FST, HW_ME_1PASS_MODE_3, kDEBUGPORT, kMMG_FST);
    RET_EMODULE(HWIN_ME_GYRO, kHWMM_GYRO_MV);
    // WMPIn
    RET_EMODULE(WMPI, kMMAP_X);
    // BOK
    RET_EMODULE(HWIN_BOKPYI, kBOKPYI);
    RET_EMODULE(HWIN_BOKMI, kBOKMI);

    default:   return eModule::kDEBUGPORT;
  }

  #undef SEL_EMODULE
  #undef RET_EMODULE
}

void ReadBackData::operator()(const LazyImg& img,
                              const PortParams& params) {
  if ( img && needReadBack(params.mPeuType) && needReadBack(params.mType) &&
       mPassData ) {
    auto& staticPass = mPassData->mStaticPassValue;
    mcam::IImageBuffer* buffer = peek(img);
    const MINT32 frameId = mPassData->mLog.getLogMWFrameID();
    const MINT32 stage = params.mpHwInfo ?
                         StageUtil::toISPStage(params.mStage, *params.mpHwInfo):
                         StageUtil::toISPStage(params.mStage);
    const MINT32 action = mPassData->mTuningAction;
    eModule module = getModule(params.mPort, params.mStage, params.mPeuType);
    unsigned layer = mDSInfo.mValid ? mDSInfo.mIndex : -1;
    if ( staticPass->mOdtUtil->is_enable(frameId, module, stage, layer, action)
         && buffer ) {
      MY_LOGF_IF(!img->isOdtBuffer(),
                "Stage %s readback a non odt port %s",
                toName(params.mStage), toName(params.mPort));
      ReadbackUtil::readbackBuf(PIPE_CLASS_TAG, staticPass->mOdtUtil, frameId,
                                module, stage, layer, action, buffer);
    }
  }
}

void ReadBackData::operator()(const IMetadataPtr& meta,
                              const PortParams& params) {
  (void)meta;
  (void)params;
  // No need dump metadata
}

void ReadBackData::setDSInfo(const MCNR::DSInfo& dsInfo) {
  mDSInfo = dsInfo;
}

void readbackBuf(const char* pUserName,
                 const std::shared_ptr<IOdtUtils>& odt,
                 const MINT32 frameId,
                 const TuningUtils::eModule& module,
                 const MINT32 stage,
                 const unsigned layer,
                 const MINT32 action,
                 mcam::IImageBuffer* out_pImgBuf) {
  MBOOL ret = MFALSE;

  NSCam::TuningUtils::mtk_tuning_cfg_info info;
  info = odt->get_cfg_info(frameId, module, stage, layer, action);

  if ( info.error == TuningUtils::kOK ) {
    out_pImgBuf->unlockBuf(pUserName);
    ret = out_pImgBuf->loadFromFile((info.file_path).c_str());
    const auto __usage = (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                          mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                          mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    out_pImgBuf->lockBuf(pUserName, __usage);
    out_pImgBuf->syncCache(mcam::eCACHECTRL_FLUSH);
  }
  MY_LOGD("info.error: %d, eModule:%d, stage:%d, frameNo:%d, "
          "layer: %d, action: %d, result:%d",
           info.error, module, stage, frameId, layer, action, ret);
}

void refillReadbackBuffer(std::vector<IO>& ios, Path& path) {
  IO& io = ios[0];
  ReadbackUtil::ReadBackBufferCtrl
    rbBufferCtrl(io.mFrameSetting.mPassData);
  auto& staticPass = io.mFrameSetting.mPassData->mStaticPassValue;
  for (auto& peu : path.mPEUs) {
    rbBufferCtrl.setDSInfo(peu.mDSInfo);
    enumerateHWIn_W(rbBufferCtrl, peu, io.mLoopOut, peu.mStage,
        peu.mType, peu.mHwInfo, peu.mBatchIdx, staticPass->mMmapDs1Zero);
  }
}

void acquireBuffer(std::vector<IO>& ios, Path& path) {
  IO& io = ios[0];
  ReadbackUtil::AcquireBuffer
    buffer(io.mFrameSetting.mPassData);
  auto& staticPass = io.mFrameSetting.mPassData->mStaticPassValue;
  for (auto& peu : path.mPEUs) {
    enumerateHWIn(buffer, peu.mHWIn, peu.mStage,
        peu.mType, peu.mHwInfo, peu.mBatchIdx,
        staticPass->mMmapDs1Zero);
    enumerateHWOut(buffer, peu.mHWOut, peu.mStage,
        peu.mType, peu.mHwInfo, peu.mBatchIdx);
  }
}

bool tryReadback(const FrameSetting& setting,
                 const PEU& peu) {
  const PassData& passData = setting.mPassData;
  auto& staticPass = passData->mStaticPassValue;
  if ( staticPass->mOdtUtil && staticPass->mOdtUtil->is_enable() ) {
    ReadbackUtil::ReadBackData readBackData(passData);
    readBackData.setDSInfo(peu.mDSInfo);
    enumerateHWIn(readBackData, peu.mHWIn, peu.mStage, peu.mType, peu.mHwInfo,
                  peu.mBatchIdx, staticPass->mMmapDs1Zero);
    return true;
  } else {
    if ( !staticPass->mOdtUtil ) {
      MY_LOGW("OdtUtil of sensor ID %d is NULL", setting.mSensorID.u32());
    }
    return false;
  }
}

void ReadBackBufferCtrl::operator()
  (LazyImg& in, LazyImg& out, LazyImg& loop, const PortParams& params) {
  if ( in && needReadBack(params.mPeuType) && needReadBack(params.mType) &&
       mPassData ) {
    auto& staticPass = mPassData->mStaticPassValue;
    const MINT32 frameId = mPassData->mLog.getLogMWFrameID();
    const MINT32 stage = params.mpHwInfo ?
                         StageUtil::toISPStage(params.mStage, *params.mpHwInfo):
                         StageUtil::toISPStage(params.mStage);
    const MINT32 action = mPassData->mTuningAction;
    eModule module = getModule(params.mPort, params.mStage, params.mPeuType);
    unsigned layer = mDSInfo.mValid ? mDSInfo.mIndex : -1;
    if (staticPass->mOdtUtil->
        is_enable(frameId, module, stage, layer, action)) {
      bool needOutReset = (in.get() == out.get());
      bool needLoopReset = (in.get() == loop.get());
      auto img = Hide::makeCopyLazyImg(in);
      if (img == nullptr) {
        MY_LOGE("makeCopyLazyImg FAIL!");
      } else {
        in = img;
        in->acquire();
        if (needOutReset) out = in;
        if (needLoopReset) loop = in;
      }
      MY_LOGD("refill readback buffer frameId(%d), Stage(%s), Port(%s) "
              "module(%d), stage(%d), layer(%d), action(%d)",
              frameId, toName(params.mStage), toName(params.mPort),
              static_cast<MINT32>(module), stage, layer, action);
    }
  }
}

void AcquireBuffer::operator()(const LazyImg& img,
                               const PortParams& params) {
  (void)params;
  if (img) {
    img->acquire();
  }
}

void readbackSwData(IO& io, const std::shared_ptr<IOdtUtils>& odtUtil) {
  auto& setting = io.mFrameSetting;
  auto stage = StageUtil::toISPStage(SW_DATA);
  eModule module = eModule::kSWDATA;
  const MINT32 action = setting.mPassData->mTuningAction;
  if (odtUtil && odtUtil->is_enable(module, stage, -1, action)) {
    const MINT32 frameId = setting.mPassData->mLog.getLogMWFrameID();
    auto info = odtUtil->get_cfg_info(frameId, module, stage, -1, action);
    const char* filePath = info.file_path.c_str();
    FILE* pFile = fopen(filePath, "rb");
    if (pFile != NULL) {
      SwData swDataODT;
      if (fread(static_cast<void*>(&swDataODT), sizeof(swDataODT), 1,
                pFile) == 1) {
        // replace data by readbacked SwData
        IO::LoopData odtLoopIn = IO::makeCopyLoopData(io.mLoopIn);
        odtLoopIn->mCropUnion = swDataODT.mCropUnion;
        setting.mResetTNR = swDataODT.mIsResetMode;
        setting.mResetTNC = swDataODT.mIsResetMode;
        io.mLoopIn = odtLoopIn;

        PPUtil::AutoLog log(MAKE_PRINTER_D());
        swDataODT.print(log, "Readback");
      } else {
        MY_LOGE("Fail to readback SwData!");
      }
    } else {
      MY_LOGE_IF(0, "Can not fopen %s for ODT!", filePath);
    }

    if (pFile != NULL) {
      if (fclose(pFile) != 0) MY_LOGE("Fail to close file: %s", filePath);
    }
  }
}

}  // namespace ReadbackUtil
}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
