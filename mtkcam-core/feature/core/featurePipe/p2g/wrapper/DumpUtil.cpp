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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#include <p2g/wrapper/Wrapper.h>
#include <p2g/wrapper/StageUtil.h>
#include <mtkcam-core/feature/pputil/AutoLog.h>
#include <p2g/pathEngine/PathEngine_enumerate.h>

#include <memory>

#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "DumpUtil"
#define PIPE_TRACE TRACE_DUMP_UTIL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::NddData;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

static const char* Fmt2Name(MINT fmt) {
#define FMT_TO_NAME(fmt, name) \
  case eImgFmt_##fmt:          \
    return name
  switch (fmt) {
    FMT_TO_NAME(BAYER8,       "bayer8");
    FMT_TO_NAME(BAYER10,      "bayer10");
    FMT_TO_NAME(BAYER12,      "bayer12");
    FMT_TO_NAME(BAYER14,      "bayer14");
    FMT_TO_NAME(BAYER12_UNPAK, "bayer12_unpak");
    FMT_TO_NAME(FG_BAYER8,    "fgbayer8");
    FMT_TO_NAME(FG_BAYER10,   "fgbayer10");
    FMT_TO_NAME(FG_BAYER12,   "fgbayer12");
    FMT_TO_NAME(FG_BAYER14,   "fgbayer14");
    FMT_TO_NAME(RGBA8888,     "rgba");
    FMT_TO_NAME(RGB888,       "rgb");
    FMT_TO_NAME(YUY2,         "yuy2");
    FMT_TO_NAME(YV12,         "yv12");
    FMT_TO_NAME(NV21,         "nv21");
    FMT_TO_NAME(NV12,         "nv12");
    FMT_TO_NAME(YUV_P010,     "p010");
    FMT_TO_NAME(YUV_P012,     "p012");
    FMT_TO_NAME(WARP_2PLANE,  "warp2plane");
    FMT_TO_NAME(MTK_YUV_P010, "mtkp010");
    FMT_TO_NAME(MTK_YUV_P012, "mtkp012");
    FMT_TO_NAME(Y8,           "y8");
    FMT_TO_NAME(BLOB,         "blob");
    FMT_TO_NAME(STA_4BYTE,    "sta4byte");
    FMT_TO_NAME(AFBC_RGBA8888, "afbc_rgba");
    FMT_TO_NAME(AFBC_NV21,    "afbc_nv21");
    FMT_TO_NAME(AFBC_NV12,    "afbc_nv12");
    FMT_TO_NAME(UFBC_NV12,    "ufbc_nv12");
    FMT_TO_NAME(UFBC_YUV_P010, "ufbc_yuv_p010");
    FMT_TO_NAME(UFBC_YUV_P012, "ufbc_yuv_p012");
    FMT_TO_NAME(FG_BAYER12_PAK_2PLANE, "fg2p_12");
    FMT_TO_NAME(FG_BAYER12_PAK_3PLANE, "fg3p_12");
    default:  return          "unknown";
  }
#undef FMT_TO_NAME
}

class DumpData {
 public:
  DumpData(const PassData& passData, bool isNDD, bool isEnque,
           const DumpScope &dumpScope, const CostPort &costPort,
           const bool& useICGyroBuf, PPUtil::SENSOR_ID sensorID) :
           mPassData(passData), mIsNDD(isNDD), mIsEnque(isEnque),
           mDumpScope(dumpScope), mCostPort(costPort),
           mUseICGyroBuf(useICGyroBuf), mSensorID(sensorID)
           { (void) isNDD; }
  void operator()(const LazyImg& img, const PortParams& params);
  void operator()(const IMetadataPtr& meta, const PortParams& params);
  void setDSInfo(const MCNR::DSInfo& dsInfo);

 private:
  bool needDump(bool isEnque, PORT_ATTR attr, bool forceDump = false);
  bool needDump(PEU_DATA_TYPE imgName);
  bool needDump(PEU_PORT port);
  eModule getModule(PEU_PORT port, PEU_Stage stage, PEU_Type type);
  void dumpNDD(mcam::IImageBuffer* buffer, const PortParams& params);
  void dumpData(mcam::IImageBuffer* buffer, const PortParams& params);

 private:
  PassData mPassData;
  bool mIsNDD = false;
  bool mIsEnque = false;
  DumpScope mDumpScope;
  CostPort mCostPort;
  bool mUseICGyroBuf = false;
  PPUtil::SENSOR_ID mSensorID;
  MCNR::DSInfo mDSInfo;
};

void DumpData::operator()(const LazyImg& img, const PortParams& params) {
  mcam::IImageBuffer* buffer = Hide::peek(img);
  bool isTNRSI = (params.mPort == PEU_PORT::HWIN_TNR_SI);
  if (params.mPort == PEU_PORT::HWOUT_TCCSO_A ||
      params.mPort == PEU_PORT::HWOUT_TCCSO_B) {
      buffer = (img && img->getTccso())? img->getTccso()->getTccsoImgPtr()
                                       : nullptr;
  }

  if (buffer && needDump(mIsEnque, params.mAttr, isTNRSI) &&
      needDump(params.mType) && needDump(params.mPort) && mPassData) {
    if (mIsNDD) {
      dumpNDD(buffer, params);
    } else {
      dumpData(buffer, params);
    }
  }
}

void DumpData::operator()(const IMetadataPtr& meta, const PortParams& params) {
  (void)meta;
  (void)params;
  // No need dump metadata
}

void DumpData::setDSInfo(const MCNR::DSInfo& dsInfo) {
  mDSInfo = dsInfo;
}

void DumpData::dumpNDD(mcam::IImageBuffer* buffer,
                       const PortParams& params) {
  eModule module = getModule(params.mPort, params.mStage, params.mPeuType);
  TuningUtils::NddData nddData = mPassData->mNDDData;
  nddData.batchfid = params.mBatchIdx;
  nddData.stage =
    static_cast<int>(params.mpHwInfo ?
                     StageUtil::toISPStage(params.mStage, *params.mpHwInfo) :
                     StageUtil::toISPStage(params.mStage));
  if (mDSInfo.mValid) {
    nddData.layer = mDSInfo.mIndex;
  }
  MY_LOGD("DumpNDD (%p), Stage:%s, Port:%s, eModule:%d, "
          "NDDData(sensorId:%d, stage:%d, layer:%d, "
          "requestNo:%d, frameNo:%d, batchfid:%d, userStr:%s, timestamp:%d)",
          buffer, toName(params.mStage), toName(params.mPort), module,
          nddData.sensorId, nddData.stage, nddData.layer,
          nddData.requestNo, nddData.frameNo, nddData.batchfid,
          nddData.userstring.c_str(), nddData.timestamp);

  NDD_DUMP(eCategory::kSTREAMING, module, nddData, buffer);
}

void DumpData::dumpData(mcam::IImageBuffer* buffer, const PortParams& params) {
  MUINT32 stride, pbpp, ibpp, width, height, size;
  MINT format = buffer->getImgFormat();
  if (!isHalUfbcFormat(static_cast<NSCam::EImageFormat>(format))) {
    stride = buffer->getBufStridesInBytes(0);
    pbpp = buffer->getPlaneBitsPerPixel(0);
    ibpp = buffer->getImgBitsPerPixel();
    size = buffer->getBufSizeInBytes(0);
    pbpp = pbpp ? pbpp : 8;
    width = stride * 8 / pbpp;
    width = width ? width : 1;
    ibpp = ibpp ? ibpp : 8;
    height = size / width;
    if (buffer->getPlaneCount() == 1) {
      height = height * 8 / ibpp;
    }
  } else {
    auto header =
        reinterpret_cast<NSCam::UfbcBufferHeader*>(buffer->getBufVA(0));
    stride = 0;
    width = header->width;
    height = header->height;
  }

  char path[256];
  int res;
  char userStr[32] = "";
  if (params.mBatchIdx >= 0) {
    res = snprintf(userStr, sizeof(userStr)-1, "_b%d", params.mBatchIdx);
    MY_LOGE_IF((res < 0), "allocate buf snprintf FAIL!");
  }
#undef USERSTR_NUM
  res =
      snprintf(path, sizeof(path),
               "/data/vendor/dump/%d_%d_%s_%s_%dx%d_%d-PW%dxPH%d%s.%s.bin",
               mPassData->mLog.getLogMWRequestID(),
               mPassData->mLog.getLogMWFrameID(),
               toName(params.mStage), toName(params.mPort),
               buffer->getImgSize().w, buffer->getImgSize().h, stride,
               width, height, userStr , Fmt2Name(format));
  MY_LOGE_IF((res < 0), "dump buf path snprintf FAIL");
  MY_LOGD("DumpData file:%s", path);
  TRACE_FUNC("dump to %s", path);
  buffer->saveToFile(path);
}

bool DumpData::needDump(bool isEnque, PORT_ATTR attr, bool forceDump) {
  bool isInplace = (attr & ATTR_INPLACE);
  return (isEnque && isInplace) || (!isEnque && !isInplace) || forceDump;
}

bool DumpData::needDump(PEU_DATA_TYPE type) {
  switch (type) {
    case PEU_DATA_TYPE::UNKNOWN:  return false;
    case PEU_DATA_TYPE::IMG_IMG:  return true;
    case PEU_DATA_TYPE::META:     return false;
    case PEU_DATA_TYPE::IMG_STT:  return true;
    case PEU_DATA_TYPE::IMG_TUN:  return false;
    case PEU_DATA_TYPE::IMG_SYS:  return true;
    default:                      return false;
  }
}

bool DumpData::needDump(PEU_PORT port) {
  DUMP_SCOPE dumpLevel = mDumpScope.getDumpLevel();
#define RET_DUMP(port, level) \
  case PEU_PORT::port: \
    return (dumpLevel >= DUMP_SCOPE::level);
#define RET_DUMP_SEL(port, cond, level1, level2) \
  case PEU_PORT::port: \
    return cond ? (dumpLevel >= DUMP_SCOPE::level1) : \
                  (dumpLevel >= DUMP_SCOPE::level2);
  switch (port) {
    // HwIn
    RET_DUMP(HWIN_IMGI, BASIC);
    RET_DUMP(HWIN_WPEI, DETAIL);
    RET_DUMP_SEL(HWIN_VECI,
                 mCostPort.mUseVeciCostDS || mCostPort.mUseVeciCostZero,
                 BYPASS, DETAIL);
    RET_DUMP_SEL(HWIN_VECI_CostDS, mCostPort.mUseVeciCostDS, DETAIL, BYPASS);
    RET_DUMP_SEL(HWIN_VECI_CostZero, mCostPort.mUseVeciCostZero,
                                     DETAIL, BYPASS);
    RET_DUMP(HWIN_WPEI_TNR, DETAIL);
    RET_DUMP_SEL(HWIN_VECI_TNR,
                 mCostPort.mUseVeciTnrCostDS || mCostPort.mUseVeciTnrCostZero,
                 BYPASS, DETAIL);
    RET_DUMP_SEL(HWIN_VECI_TNR_CostDS, mCostPort.mUseVeciTnrCostDS,
                 DETAIL, BYPASS);
    RET_DUMP_SEL(HWIN_VECI_TNR_CostZero, mCostPort.mUseVeciTnrCostZero,
                 DETAIL, BYPASS);
    RET_DUMP(HWIN_VIPI, DETAIL);
    RET_DUMP(HWIN_RECI, DETAIL);
    RET_DUMP(HWIN_RECI_D2, DETAIL);
    RET_DUMP(HWIN_RECI_D3, DETAIL);
    RET_DUMP(HWIN_TNR_WI, DETAIL);
    RET_DUMP(HWIN_TNR_MI, DETAIL);
    RET_DUMP(HWIN_TNR_SI, DETAIL);
    RET_DUMP(HWIN_TNR_CI, DETAIL);
    RET_DUMP(HWIN_TNR_LI, DETAIL);
    RET_DUMP(HWIN_TNR_VBI, DETAIL);
    RET_DUMP(HWIN_BOKMI, DETAIL);
    RET_DUMP(HWIN_BOKPYI, DETAIL);
    RET_DUMP_SEL(HWIN_ME_MIL, mUseICGyroBuf, BYPASS, DETAIL);
    RET_DUMP_SEL(HWIN_MM_FST, mUseICGyroBuf, BYPASS, DETAIL);
    RET_DUMP_SEL(HWIN_ICGYRO_MIL, mUseICGyroBuf, DETAIL, BYPASS);
    RET_DUMP_SEL(HWIN_ICGYRO_MM_FST, mUseICGyroBuf, DETAIL, BYPASS);

    // HwOut
    RET_DUMP(HWOUT_IMG2O, BASIC);
    RET_DUMP(HWOUT_IMG3O, BASIC);
    RET_DUMP(HWOUT_IMG4O, BASIC);
    RET_DUMP(HWOUT_WDMAO, BASIC);
    RET_DUMP(HWOUT_WROTO, BASIC);
    RET_DUMP(HWOUT_WPEO, DETAIL);
    RET_DUMP(HWOUT_WPEO_TNR, DETAIL);
    RET_DUMP(HWOUT_WPEO_MASKO, DETAIL);
    RET_DUMP(HWOUT_WPEO_TNR_MASKO, DETAIL);
    RET_DUMP(HWOUT_TR_YUV1O, DETAIL);
    RET_DUMP(HWOUT_TR_YUV2O, DETAIL);
    RET_DUMP(HWOUT_TR_YUV3O, DETAIL);
    RET_DUMP(HWOUT_TR_YUV4O, DETAIL);
    RET_DUMP(HWOUT_TR_YUV5O, DETAIL);
    RET_DUMP(HWOUT_TR_TIMGO, DETAIL);
    RET_DUMP(HWOUT_TNR_WO, DETAIL);
    RET_DUMP(HWOUT_TNR_MO, DETAIL);
    RET_DUMP(HWOUT_TNR_SO, DETAIL);
    RET_DUMP(HWOUT_ME_CONFO, DETAIL);
    RET_DUMP(HWOUT_ME_MMAPO, DETAIL);
    RET_DUMP(HWOUT_BOKMO, DETAIL);
    RET_DUMP(HWOUT_CNRO, DETAIL);

    default: return (dumpLevel >= DUMP_SCOPE::ALL);
  }
#undef RET_DUMP
}

eModule DumpData::getModule(PEU_PORT port, PEU_Stage stage, PEU_Type type) {
#define RET_EMODULE(casePort, module) \
  case PEU_PORT::casePort:            \
    return eModule::module;
#define SEL_EMODULE(casePort, caseStage, module1, module2) \
  case PEU_PORT::casePort:                                 \
    return (stage == caseStage) ? eModule::module1 : eModule::module2;

  switch (port) {
    // HwIn
    case PEU_PORT::HWIN_IMGI:
      return (stage == HW_DS_HWMVP) ? eModule::kMMAP_X
             : (type == PEU_Type::HW_DIP) ? eModule::kIMGI_D1
             : eModule::kIMGI_T1;
    RET_EMODULE(HWIN_WPEI, kWPEI);
    RET_EMODULE(HWIN_VECI, kWPE_MAP_X);
    RET_EMODULE(HWIN_VECI_CostDS, kWPE_MAP_X);
    RET_EMODULE(HWIN_VECI_CostZero, kWPE_MAP_X);
    RET_EMODULE(HWIN_WPEI_TNR, kWPETI);
    RET_EMODULE(HWIN_VECI_TNR, kWPET_MAP_X);
    RET_EMODULE(HWIN_VECI_TNR_CostDS, kWPET_MAP_X);
    RET_EMODULE(HWIN_VECI_TNR_CostZero, kWPET_MAP_X);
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
//    RET_EMODULE(HWIN_ME_A_MV0_P, kMV_L0_M0_P);  // no need
    RET_EMODULE(HWIN_ME_A_MV1_P, kMV_L1_M0_P);
    RET_EMODULE(HWIN_ME_B_MV0_P, kMV_L0_M1_P);
//    RET_EMODULE(HWIN_ME_B_MV1_P, kMV_L1_M1_P);   // no need
    RET_EMODULE(HWIN_ME_A_MV0_P_1P, kMV_L0_M2_P);
    RET_EMODULE(HWIN_ME_A_MV1_P_1P, kMV_L1_M2_P);
    RET_EMODULE(HWIN_ME_A_MV0_P_1PM3, kMV_L0_M3_P);
    RET_EMODULE(HWIN_ME_A_MV1_P_1PM3, kMV_L1_M3_P);
    RET_EMODULE(HWIN_ME_MIL, kMIL);
    RET_EMODULE(HWIN_MM_FST, kMMG_FST);
    RET_EMODULE(HWIN_ICGYRO_MIL, kMIL);
    RET_EMODULE(HWIN_ICGYRO_MM_FST, kMMG_FST);
    RET_EMODULE(HWIN_ME_GYRO, kHWMM_GYRO_MV);
    RET_EMODULE(HWIN_BOKMI, kBOKMI);
    RET_EMODULE(HWIN_BOKPYI, kBOKPYI);
    // RET_EMODULE(HWIN_BOK_PCI, kBOKPCI);
    //
    // WMPIn
    RET_EMODULE(WMPI, kMMAP_X);

    // HwOut
    RET_EMODULE(HWOUT_WPEO, kWPEO);
    RET_EMODULE(HWOUT_WPEO_TNR, kWPETO);
    RET_EMODULE(HWOUT_WPEO_MASKO, kWPE_MASK);
    RET_EMODULE(HWOUT_WPEO_TNR_MASKO, kWPET_MASK);
    RET_EMODULE(HWOUT_TR_YUV1O, kYUVO_T1);
    SEL_EMODULE(HWOUT_TR_YUV2O, HW_DS_HWMVP, kMMAP_DS0_X, kYUVO_T2);
    SEL_EMODULE(HWOUT_TR_YUV3O, HW_DS_HWMVP, kMMAP_DS1_X, kYUVO_T3);
    SEL_EMODULE(HWOUT_TR_YUV4O, HW_DS_HWMVP, kMMAP_DS2_X, kYUVO_T4);
    RET_EMODULE(HWOUT_TR_YUV5O, kYUVO_T5);
    RET_EMODULE(HWOUT_TR_TIMGO, kTIMGO);
    RET_EMODULE(HWOUT_TR_MEO, kXTMEO);
    RET_EMODULE(HWOUT_TR_FDO, kXTFDO);
    RET_EMODULE(HWOUT_IMG2O, kIMG2O);
    RET_EMODULE(HWOUT_IMG3O, kIMG3O);
    RET_EMODULE(HWOUT_IMG4O, kIMG4O);
    RET_EMODULE(HWOUT_TNR_WO, kTNRWO);
    RET_EMODULE(HWOUT_TNR_MO, kTNRMO);
    RET_EMODULE(HWOUT_TNR_SO, kTNRSO);
    RET_EMODULE(HWOUT_CSMCSO, kCSMCSO);
    RET_EMODULE(HWOUT_WDMAO, kWDMAO);
    RET_EMODULE(HWOUT_WROTO, kWROTO);
    RET_EMODULE(HWOUT_TCCSO_A, kTCCSO_P1);
    RET_EMODULE(HWOUT_TCCSO_B, kTCCSO_P1);
    RET_EMODULE(HWOUT_BOKMO, kBOKMO);
    RET_EMODULE(HWOUT_CNRO, kCNRO);
    // HwOut ME
    RET_EMODULE(HWOUT_ME_CONFO, kCONF_MAP);
    RET_EMODULE(HWOUT_ME_MMAPO, kMMAP_X);
    RET_EMODULE(HWOUT_ME_MV0O, kMV_L0);
    RET_EMODULE(HWOUT_ME_MV1O, kMV_L1);
    RET_EMODULE(HWOUT_ME_FST, kFST);
    RET_EMODULE(HWOUT_ME_FMB0, kFMB_L0);
    RET_EMODULE(HWOUT_ME_FMB1, kFMB_L1);
    // HwOut MM
    RET_EMODULE(HWOUT_MM_MIL, kHWMM_MIL);
    RET_EMODULE(HWOUT_MM_FST, kHWMM_FST);
    // WMPOut
    RET_EMODULE(WMP2O, kMMAP_DS0_X);
    RET_EMODULE(WMP3O, kMMAP_DS1_X);
    RET_EMODULE(WMP4O, kMMAP_DS2_X);

    default:
      return eModule::kDEBUGPORT;
  }

#undef SEL_EMODULE
#undef RET_EMODULE
}

void dumpDataPath(const RefPath& path, bool isNDD, const DumpScope& dumpScope,
                  const CostPort& costPort, const bool& useICGyroBuf) {
  DumpData dumpData(path.getPassData(), isNDD, false, dumpScope, costPort,
                    useICGyroBuf, path.getSensorID());
  auto& staticPass = path.getPassData()->mStaticPassValue;
  for (const PEU& peu : path) {
    dumpData.setDSInfo(peu.mDSInfo);
    // enumerateSWIn(dumpData, peu.mSWIn, peu.mStage, peu.mType, peu.mHwInfo,
    //               peu.mBatchIdx);
    // enumerateSWOut(dumpData, peu.mSWOut, peu.mStage, peu.mType, peu.mHwInfo,
    //               peu.mBatchIdx);
    enumerateHWIn(dumpData, peu.mHWIn, peu.mStage, peu.mType, peu.mHwInfo,
                  peu.mBatchIdx, staticPass->mMmapDs1Zero);
    enumerateHWOut(dumpData, peu.mHWOut, peu.mStage, peu.mType, peu.mHwInfo,
                  peu.mBatchIdx);
    enumerateWMPIn(dumpData, peu.mWMPIn, peu.mStage, peu.mType, peu.mHwInfo);
    enumerateWMPOut(dumpData, peu.mWMPOut, peu.mStage, peu.mType, peu.mHwInfo);
    // enumerateSYSOut(dumpData, peu.mSYSOut, peu.mStage, peu.mType,
    //            peu.mBatchIdx);
  }
}

void dumpEnqDataPath(const RefPath& path, bool isNDD,
                     const DumpScope& dumpScope, const CostPort& costPort,
                     const bool& useICGyroBuf) {
  bool isEnque = true;
  auto& staticPass = path.getPassData()->mStaticPassValue;
  DumpData dumpData(path.getPassData(), isNDD, isEnque, dumpScope, costPort,
                    useICGyroBuf, path.getSensorID());
  for (const PEU& peu : path) {
    dumpData.setDSInfo(peu.mDSInfo);

    enumerateHWIn(dumpData, peu.mHWIn, peu.mStage, peu.mType, peu.mHwInfo,
                  peu.mBatchIdx, staticPass->mMmapDs1Zero);
    enumerateWMPIn(dumpData, peu.mWMPIn, peu.mStage, peu.mType, peu.mHwInfo);
  }
}

void dumpSwData(const IO& io) {
  const IO::LoopData_const& loopIn = io.mLoopIn;
  const FrameSetting& setting = io.mFrameSetting;

  SwData swData;
  swData.mCropUnion = loopIn->mCropUnion;
  swData.mIsResetMode = setting.mResetTNR;

  NddData nddData = setting.mPassData->mNDDData;
  nddData.action = static_cast<int>(setting.mPassData->mTuningAction);
  nddData.stage = StageUtil::toISPStage(SW_DATA);
  eModule module = eModule::kSWDATA;
  NDD_DUMP(eCategory::kSTREAMING, module, nddData, &swData, sizeof(swData));
  PPUtil::AutoLog log(MAKE_PRINTER_D());
  swData.print(log, "Dump");
}

void DumpPath::runDump() const {
  if (mInfo.mNeedDump && mInfo.mpCostPort && mInfo.mpUseICGyroBuf) {
    dumpDataPath(mPath, mInfo.mIsNdd, mInfo.mDumpScope,
                 *mInfo.mpCostPort, *mInfo.mpUseICGyroBuf);
  }
}

void DumpPath::runEnqDump() const {
  if (mInfo.mNeedDump && mInfo.mpCostPort && mInfo.mpUseICGyroBuf) {
    dumpEnqDataPath(mPath, mInfo.mIsNdd, mInfo.mDumpScope,
                    *mInfo.mpCostPort, *mInfo.mpUseICGyroBuf);
  }
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
