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

#include "featurePipe/capture/CaptureFeature_ISPUsage.h"
//
#include <fstream>
#include <memory>
#include <list>
//
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/TuningUtils/CommonRule.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
//
#define PIPE_MODULE_TAG "MtkCam/CapturePipe"
#define PIPE_CLASS_TAG "ISPUsage"
#define PIPE_TRACE TRACE_CAPTURE_FEATURE_COMMON
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

/*******************************************************************************
 * MACRO Utilities Define.
 ******************************************************************************/
namespace {  // anonymous namespace for MACRO function
inline MUINT32 getLogLevel() {
  return ::NSCam::Utils::Properties::property_get_int32(
              "vendor.debug.camera.capture.log", 0);
}
}  // anonymous namespace

namespace NSCam {
int folderCreate(char* filename, int nFilename) {
  static bool folderCreated = 0;
  static const MINT32 writePermission = 0660;
  const char* dumpPath = "/data/vendor/camera_dump";

  if (!folderCreated) {
    if (!NSCam::Utils::makePath(dumpPath, writePermission)) {
      CAM_ULOGME("craete folder <%s> fail", dumpPath);
    } else {
      CAM_ULOGMI("create folder <%s>", dumpPath);
      folderCreated = 1;
    }
  }
  int t, ret = 0;
  t = snprintf(filename, nFilename, "%s", dumpPath);
  if (t >= 0 && t < nFilename) {
    filename += t;
    nFilename -= t;
    ret += t;
  } else {
    CAM_ULOGMW("[%s] Add dumpPath into dump file prefix fail!", __FUNCTION__);
  }

  return ret;
}

void genFileName(char* pFilename, int nFilename,
                 const TuningUtils::FILE_DUMP_NAMING_HINT* pHint) {
  int t;
  char* ptr = pFilename;

  t = folderCreate(ptr, nFilename);
  ptr += t;
  nFilename -= t;

  bool isRaw = (NSCam::isHalRawFormat((EImageFormat)pHint->ImgFormat) ||
      NSCam::isHalUfbcBayerFormat((EImageFormat)pHint->ImgFormat));
  t = snprintf(ptr, nFilename, (isRaw ? "/imgo" : "/imgi"));
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }

  t = snprintf(ptr, nFilename, "-PW%d-PH%d-BW%d", pHint->BufWidth,
               pHint->BufHeight, pHint->BufStride);
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }

  t = snprintf(ptr, nFilename, "__%dx%d_%s_s0", pHint->ImgWidth,
               pHint->ImgHeight, IMAGE_FORMAT_TO_BITS(pHint->ImgFormat));
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }

  t = snprintf(ptr, nFilename, ".%s",
               IMAGE_FORMAT_TO_FILE_EXT(pHint->ImgFormat));
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }
}

void saveFileName(char* fn) {
  char buf[512];
  char *substr = NULL;
  int cnt = 0;
  int size = 0;
  int ret = 0;
  ret = snprintf(buf, sizeof(buf), "%s", fn);
  if (ret < 0) {
    MY_LOGE("snprintf failed!");
  }
  char* token;
  char* rest = buf;
  while ((token = strtok_r(rest, "/", &rest))) {
    if (strcmp(token, "camera_dump") == 0) {
        break;
    }
  }

  const char* dumpPath = "/data/vendor/camera_dump/files.txt";
  std::fstream dumpFiles(dumpPath, std::ios_base::out | std::ios_base::app);
  if (dumpFiles.is_open()) {
    dumpFiles << rest << std::endl;
    dumpFiles.close();
  } else {
    MY_LOGW("cannot open file(%s)", dumpPath);
  }
}
}  // namespace NSCam

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {
/*******************************************************************************
 * Alias.
 ******************************************************************************/
using NSImgStream::IMG_PORT;
using NSImgStream::PortCaps;

using NSImgStream::ImgParams;
using NSImgStream::FrameParams;
using NSImgStream::PortInfo;
using NSImgStream::CropInfo;
using NSImgStream::ImgExtraParam;
using NSImgStream::ExtraParamStruct;

using TuningUtils::eCategory;
using TuningUtils::INdd;
using TuningUtils::NddData;
using TuningUtils::eSensorId;
using TuningUtils::eSensorExp;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  ImgPortCapability Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
mtk::isphal::Buffer ISPHalUtility::toIspHalBuffer(
    const mcam::IImageBuffer* pImgBuf) {
  return pImgBuf
            ? mtk::isphal::Buffer(pImgBuf->getBufVA(0), pImgBuf->getFD(),
                                  pImgBuf->getBufOffsetInBytes(0),
                                  pImgBuf->getBufSizeInBytes(0),
                                  static_cast<NSCam::EImageFormat>(
                                    pImgBuf->getImgFormat()))
            : mtk::isphal::Buffer();
}

mtk::isphal::ImageBuffer ISPHalUtility::toIspHalImageBuffer(
  const mcam::IImageBuffer* pImgBuf) {
  auto GetBitDepth = [&](EImageFormat fmt) -> size_t {
    return std::atoi(IMAGE_FORMAT_TO_BITS(fmt));
  };
  if (pImgBuf == nullptr) {
    MY_LOGW("pImgBuf is nullptr!");
    return mtk::isphal::ImageBuffer();
  }
  EImageFormat fmt = static_cast<EImageFormat>(pImgBuf->getImgFormat());
  bool isRaw = (isHalRawFormat(fmt) || isHalUfbcBayerFormat(fmt));
  mtk::isphal::Buffer buf = toIspHalBuffer(pImgBuf);
  MSize size = pImgBuf->getImgSize();
  return  mtk::isphal::ImageBuffer(size.w, size.h, GetBitDepth(fmt),
    isRaw ? mtk::isphal::kImageDomainBayer : mtk::isphal::kImageDomainYUV, buf,
    static_cast<mcam::Dataspace>(pImgBuf->getColorSpace()));
}

mtk::isphal::size ISPHalUtility::toIspHalSize(const MSize size) {
  mtk::isphal::size s = {.width = static_cast<uint32_t>(size.w),
                         .height = static_cast<uint32_t>(size.h)};
  return s;
}

ISPHalUtility::TuningSize ISPHalUtility::mTuningSize;

void ISPHalUtility::configTuningSize(const mtk_isp_buf_info info) {
  mTuningSize.mImgSysStatSize = info.imgsys_stat_size;
  mTuningSize.mImgSysMetaSize = info.imgsys_capture_meta_size;
  mTuningSize.mAIColorStatSize = info.imgsys_ai_color_stat_size;
  mTuningSize.mIsConfig = true;
}

bool ISPHalUtility::isTuningSizeConfig() {
  MY_LOGD("tuning size has been configured %d", mTuningSize.mIsConfig);
  return mTuningSize.mIsConfig;
}

MUINT32 ISPHalUtility::getTuningSize(TuningType type) {
  if (!mTuningSize.mIsConfig) {
    MY_LOGE("tuning size not config yet, please get the info first!");
    return 0;
  }

  MUINT32 tuningSize = 0;
  switch (type) {
    case Imgsys_Stat:
      tuningSize = mTuningSize.mImgSysStatSize;
      break;
    case Imgsys_Meta:
      tuningSize = mTuningSize.mImgSysMetaSize;
      break;
    case AIColor_Stat:
      tuningSize = mTuningSize.mAIColorStatSize;
      break;
    default:
      tuningSize = 0;
      break;
  }
  return tuningSize;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  ImgPortCapability Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
std::map<IMG_PORT, PortCaps> ImgPortCapability::mPortCaps =
  NSImgStream::IImgStream::queryPortInfo();

bool ImgPortCapability::isSupport(IMG_PORT portIdx, PortCapability cap) {
  PortCaps caps;
  if (mPortCaps.find(portIdx) != mPortCaps.end()) {
    caps = mPortCaps.at(portIdx);
  } else {
    MY_LOGE("not invalid portIdx %d", portIdx);
    return false;
  }

  bool isValid = false;
  switch (cap) {
    case Cap_SrcCrop:
      isValid = caps.mbSrcCrop;
      break;
    case Cap_Transform:
      isValid = caps.mbTransform;
      break;
    case Cap_Resizable:
      isValid = caps.mbResizable;
      break;
    default:
      isValid = false;
      break;
  }

  return isValid;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  ImgParamsGenerator Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ImgParamsGenerator::ImgParamsGenerator(
    NSImgStream::IMG_SCENARIO_PATH scenPath) {
  mPass2EnqueFrame.mScenPath = scenPath;
}

MVOID ImgParamsGenerator::addCrop(const MRect& cropRegion, CropInfo* cropInfo) {
  cropInfo->CropX = cropRegion.p.x;
  cropInfo->CropY = cropRegion.p.y;
  cropInfo->CropW = cropRegion.s.w;
  cropInfo->CropH = cropRegion.s.h;
}

MVOID ImgParamsGenerator::addInput(NSImgStream::IMG_PORT portId,
                                   mcam::IImageBuffer* pImgBuf,
                                   bool setResizeRatio) {
  PortInfo src;
  src.mPortIdx = portId;
  src.mBuffer = pImgBuf->getPtr();
  if (setResizeRatio)
      src.mResizeInfo.mResizeRatio = NSImgStream::IMG_RESIZE_DOWN4;
  mPass2EnqueFrame.mvIn.push_back(src);
}

MVOID ImgParamsGenerator::addOutput(NSImgStream::IMG_PORT portId,
                                    mcam::IImageBuffer* pImgBuf,
                                    const MRect& cropRegion,
                                    MINT32 transform,
                                    bool setResizeRatio) {
  PortInfo out;
  out.mPortIdx = portId;
  out.mTransform = transform;
  out.mBuffer = pImgBuf->getPtr();
  if (setResizeRatio)
    out.mResizeInfo.mResizeRatio = NSImgStream::IMG_RESIZE_DOWN4;
  addCrop(cropRegion, &out.mSrcCrop);
  mPass2EnqueFrame.mvOut.push_back(out);
}

MVOID ImgParamsGenerator::addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID id,
                                        const ExtraParamStruct& param) {
  ImgExtraParam extra;
  extra.mID = id;
  extra.mData = param;
  mPass2EnqueFrame.mvExtraParam.push_back(extra);
}

MVOID ImgParamsGenerator::setPortSel(MUINT32 port, MUINT32 sel) {
  mPass2EnqueFrame.mPortSel[port] = sel;
}

MVOID ImgParamsGenerator::setInfo(const FrameInfo& frameInfo, MINT8 dumpFlag) {
  NddData data;

  if (frameInfo.HalMeta != nullptr) {
    INdd* ins = INdd::getInstance();
    eCategory category;
    ins->query_ndd_info(*(frameInfo.HalMeta), category, data);
  } else {
    data.timestamp = frameInfo.UniqueKey;
    data.requestNo = frameInfo.RequestNo;
    data.frameNo = frameInfo.FrameNo;
  }
  data.stage = frameInfo.Stage;
  data.sensorId = static_cast<eSensorId>(frameInfo.SensorId);
  if (frameInfo.SensorExp != -1) {  // check if HDR usecase
    data.sensorExp = static_cast<eSensorExp>(frameInfo.SensorExp);
  }

  mPass2EnqueFrame.mNddData = data;
  mPass2EnqueFrame.mCategory = eCategory::kCAPTURE;
  mPass2EnqueFrame.mTimestamp = frameInfo.UniqueKey;
  mPass2EnqueFrame.mStage = frameInfo.Stage;

  return;
}

MVOID ImgParamsGenerator::setNotifyToken(std::list<MUINT32> tokenList) {
  mPass2EnqueFrame.mSyncTokenNotifyList = tokenList;
  return;
}

MVOID ImgParamsGenerator::setWaitToken(std::list<MUINT32> tokenList) {
  mPass2EnqueFrame.mSyncTokenWaitList = tokenList;
  return;
}

MBOOL ImgParamsGenerator::generate(std::shared_ptr<ImgParams>& rImgParams) {
  if (checkValid()) {
    rImgParams->mvFrameParams.push_back(mPass2EnqueFrame);

    return MTRUE;
  } else {
    return MFALSE;
  }
}

MBOOL ImgParamsGenerator::checkValid() {
  bool bAllSuccess = MTRUE;

  // check in/out size
  if ((mPass2EnqueFrame.mvIn.size() == 0 &&
       mPass2EnqueFrame.mvOut.size() != 0) ||
      (mPass2EnqueFrame.mvIn.size() != 0 &&
       mPass2EnqueFrame.mvOut.size() == 0)) {
    MY_LOGE("In/Out buffer size is not consistent, in:%zu out:%zu",
            mPass2EnqueFrame.mvIn.size(), mPass2EnqueFrame.mvOut.size());
    bAllSuccess = MFALSE;
  }

  // for each mvOut, check the corresponding crop setting is ready
  for (const PortInfo& output : mPass2EnqueFrame.mvOut) {
    bool bIsSetCrop = MTRUE;
    if (output.mPortIdx == NSImgStream::IMG_PORT_WROTO ||
        output.mPortIdx == NSImgStream::IMG_PORT_WDMAO ||
        output.mPortIdx == NSImgStream::IMG_PORT_IMG2O) {
      if ((output.mSrcCrop.CropW == 0) || (output.mSrcCrop.CropH == 0)) {
        bIsSetCrop = MFALSE;
      }
    } else {
      continue;
    }

    if (!bIsSetCrop) {
      MY_LOGE(
          "has output buffer with portID=%d, but has zero size of crop: (%d, "
          "%d)",
          output.mPortIdx, output.mSrcCrop.CropW, output.mSrcCrop.CropH);
      bAllSuccess = MFALSE;
    }
  }

  // check duplicated input port
  for (const PortInfo& input : mPass2EnqueFrame.mvIn) {
    bool bSuccess = MTRUE;
    int count = 0;
    for (const PortInfo& chkIn : mPass2EnqueFrame.mvIn) {
      if (chkIn.mPortIdx == input.mPortIdx)
        count++;

      if (count > 1) {
        bSuccess = MFALSE;
        MY_LOGE("Duplicated mvIn portID:%d!!", chkIn.mPortIdx);
        break;
      }
    }
    if (!bSuccess) {
      bAllSuccess = MFALSE;
    }
  }

  // check duplicated output port
  for (const PortInfo& output : mPass2EnqueFrame.mvOut) {
    bool bSuccess = MTRUE;
    int count = 0;
    for (const PortInfo& chkOut : mPass2EnqueFrame.mvOut) {
      if (chkOut.mPortIdx == output.mPortIdx)
        count++;

      if (count > 1) {
        bSuccess = MFALSE;
        MY_LOGE("Duplicated mvOut portID:%d!!", chkOut.mPortIdx);
        break;
      }
    }
    if (!bSuccess) {
      bAllSuccess = MFALSE;
    }
  }
  return bAllSuccess;
}

MVOID dumpImgParams(std::shared_ptr<NSImgStream::ImgParams>& rImgParams) {
  if (getLogLevel() < 3)
    return;

  MY_LOGD("Frame size = %zu", rImgParams->mvFrameParams.size());
  for (size_t index = 0; index < rImgParams->mvFrameParams.size(); ++index) {
    auto& frameParam = rImgParams->mvFrameParams[index];
    MY_LOGD("=================================================");
    MY_LOGD("Frame index = %zu", index);
    MY_LOGD("mScenPath=%d", frameParam.mScenPath);
    MY_LOGD("=== mvIn section ===");
    for (size_t index2 = 0; index2 < frameParam.mvIn.size(); ++index2) {
      PortInfo data = frameParam.mvIn[index2];
      MY_LOGD("Index = %zu", index2);
      MY_LOGD("mvIn.mPortIdx = %d", data.mPortIdx);
      MY_LOGD("mvIn.mBuffer=%p", data.mBuffer.get());
      if (data.mBuffer != NULL) {
        MY_LOGD("mvIn.mBuffer->getImgSize = %dx%d",
                data.mBuffer->getImgSize().w, data.mBuffer->getImgSize().h);
        MY_LOGD("mvIn.mBuffer->getImgFormat = %x",
                data.mBuffer->getImgFormat());
        MY_LOGD("mvIn.mBuffer->getPlaneCount = %zu",
                data.mBuffer->getPlaneCount());
        for (int j = 0; j < data.mBuffer->getPlaneCount(); j++) {
          MY_LOGD("mvIn.mBuffer->getBufVA(%d) = %#" PRIxPTR "", j,
                  data.mBuffer->getBufVA(j));
          MY_LOGD("mvIn.mBuffer->getBufStridesInBytes(%d) = %zu", j,
                  data.mBuffer->getBufStridesInBytes(j));
        }
      } else {
        MY_LOGD("mvIn.mBuffer is NULL!!");
      }
      MY_LOGD("mvIn.mTransform = %d", data.mTransform);
    }
    MY_LOGD("=== mvOut section ===");
    for (size_t index2 = 0; index2 < frameParam.mvOut.size(); index2++) {
      PortInfo data = frameParam.mvOut[index2];
      MY_LOGD("Index = %zu", index2);
      MY_LOGD("mvOut.mPortIdx = %d", data.mPortIdx);
      MY_LOGD("mvOut.mBuffer=%p", data.mBuffer.get());
      if (data.mBuffer != NULL) {
        MY_LOGD("mvOut.mBuffer->getImgSize = %dx%d",
                data.mBuffer->getImgSize().w, data.mBuffer->getImgSize().h);
        MY_LOGD("mvOut.mBuffer->getImgFormat = %x",
                data.mBuffer->getImgFormat());
        MY_LOGD("mvOut.mBuffer->getPlaneCount = %zu",
                data.mBuffer->getPlaneCount());
        for (size_t j = 0; j < data.mBuffer->getPlaneCount(); j++) {
          MY_LOGD("mvOut.mBuffer->getBufVA(%zu) = %#" PRIxPTR "", j,
                  data.mBuffer->getBufVA(j));
          MY_LOGD("mvOut.mBuffer->getBufStridesInBytes(%zu) = %zu", j,
                  data.mBuffer->getBufStridesInBytes(j));
        }
      } else {
        MY_LOGD("mvOut.mBuffer is NULL!!");
      }
      MY_LOGD("mvOut.mTransform = %d", data.mTransform);
      MY_LOGD("--- CropInfo section ---");
      CropInfo crop = data.mSrcCrop;
      MY_LOGD("mSrcCrop.CropFloatX, mSrcCrop.CropFloatY=(%d,%d) ",
              crop.CropFloatX, crop.CropFloatY);
      MY_LOGD("mSrcCrop.CropX, mSrcCrop.CropY=(%d,%d) ", crop.CropX,
              crop.CropY);
      MY_LOGD("mSrcCrop.CropW, mSrcCrop.CropH=%d x %d ", crop.CropW,
              crop.CropH);
      MY_LOGD("------------------------------");
    }
    MY_LOGD("=== mvExtraData section ===");
    for (size_t i = 0; i < frameParam.mvExtraParam.size(); i++) {
      auto extraParam = frameParam.mvExtraParam[i];
      MY_LOGD("ExtraParam mID:%d", extraParam.mID);
      if (extraParam.mID == NSImgStream::IMG_EXTRA_PARAM_ID_DIP_MULTISCALE_INFO)
        MY_LOGD(".mMutiScaleInfo.mScaleIdx = %u",
                extraParam.mData.mMutiScaleInfo.mScaleIdx);
      if (extraParam.mID == NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO)
        MY_LOGD(".mPQPortInfo.mWdmaoPQIdx = %u, .mPQPortInfo.mWrotoPQIdx = %u",
                extraParam.mData.mPQPortInfo.mWdmaoPQIdx,
                extraParam.mData.mPQPortInfo.mWrotoPQIdx);
    }
    MY_LOGD_IF(frameParam.mpfnCallback != nullptr, "Frame with early callback");
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  LegacyDump Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID LegacyDump::DumpYuvBuffer(IImageBuffer* pImgBuf,
                                TuningUtils::YUV_PORT port,
                                TuningUtils::FILE_DUMP_NAMING_HINT& hint,
                                const char* pStr) {
  if (pImgBuf == NULL)
    return;

  char filename[256] = {0};
  extract(&hint, pImgBuf);
  if (pStr == NULL) {
    genFileName_YUV(filename, sizeof(filename), &hint, port);
  } else {
    genFileName_YUV(filename, sizeof(filename), &hint, port, pStr);
  }

  pImgBuf->saveToFile(filename);
  MY_LOGD("Dump YUV: %s", filename);
}

MVOID LegacyDump::DumpRawBuffer(IImageBuffer* pImgBuf,
                                TuningUtils::RAW_PORT port,
                                TuningUtils::FILE_DUMP_NAMING_HINT& hint,
                                const char* pStr) {
  if (pImgBuf == NULL)
    return;

  char filename[256] = {0};
  extract(&hint, pImgBuf);
  genFileName_RAW(filename, sizeof(filename), &hint, port, pStr);
  pImgBuf->saveToFile(filename);
  MY_LOGD("Dump RAW: %s", filename);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  UTDump Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID UTDump::DumpImageBuffer(IImageBuffer* pImgBuf, int sensorId) {
  if (pImgBuf == NULL)
    return;

  TuningUtils::FILE_DUMP_NAMING_HINT hint;
  extract_by_SensorOpenId(&hint, sensorId);
  extract(&hint, pImgBuf);

  char filename[256] = {0};
  genFileName(filename, sizeof(filename), &hint);

  pImgBuf->saveToFile(filename);
  MY_LOGD("Dump YUV: %s", filename);
  saveFileName(filename);
}

MVOID UTDump::DumpMetaBin(IMetadata* meta, const char* name) {
  // lambda: dump binary
  auto dump2Binary = [](const char* data, size_t size, const char* fn) -> void {
    int t;
    char filepath[512] = {0};
    int nFilename = sizeof(filepath);
    char* ptr = filepath;

    t = folderCreate(ptr, nFilename);
    ptr += t;
    nFilename -= t;

    t = snprintf(ptr, nFilename, "/%s_%zu.bin", fn, size);
    if (t >= 0 && t < nFilename) {
      ptr += t;
      nFilename -= t;
    }
    std::ofstream ofs(filepath, std::ios_base::out | std::ios_base::binary);
    if (!ofs.is_open()) {
      MY_LOGW("dump2Binary: open file(%s) fail", filepath);
      return;
    }
    MY_LOGD("write file(%s)", filepath);
    ofs.write(data, size);
    ofs.close();

    saveFileName(filepath);

    return;
  };

  auto size = meta->flattenSize();
  MY_LOGD("%s size %zu", name, size);
  std::unique_ptr<char[]> chunk(new char[size]);
  auto ret = meta->flatten(chunk.get(), size);

  dump2Binary(reinterpret_cast<const char*>(chunk.get()), size, name);
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
