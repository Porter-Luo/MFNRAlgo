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
 * MediaTek Inc. (C) 2023. All rights reserved.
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

#define LOG_TAG "CaptureAIColor"

#include "feature/AIColor/2.0/CaptureAIColor.h"

#include <sys/prctl.h>

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/Time.h>
#include <mtkcam-interfaces/utils/std/StlUtils.h>
#include <mtkcam-interfaces/utils/std/Trace.h>  // CAM_TRACE_NAME
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-halif/utils/metadata/1.x/IMetadata.h>
#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>
#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>

#include <vector>
#include <string>
#include <memory>
#include <future>
#include <atomic>
#include <utility>
#include <mutex>
#include <thread>
#include <condition_variable>

#include "mtkcam-core/feature/featurePipe/CaptureTuningProvider.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_AICOLOR);

#define MyLogV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define MyLogIf(level, fmt, arg...)                             \
  do {                                                          \
    if (level > 0)                                              \
      MyLogD(fmt, ##arg);                                       \
  } while (0)

#define PRINTER_BUFFER_SIZE 100
#define AEE_ASSERT(fmt, arg...)                                 \
  do {                                                          \
    std::string str;                                            \
    char buffer[PRINTER_BUFFER_SIZE];                           \
    int ret = ::snprintf(buffer, sizeof(buffer), fmt, ##arg);   \
    buffer[sizeof(buffer) - 1] = '\0';                          \
    if (ret > 0)                                                \
      str += std::string(buffer);                               \
    CAM_ULOGME("ASSERT(%s) fail", str.c_str());                 \
    CAM_ULOGM_FATAL("Capture AI Color", str.c_str());           \
    int res = raise(SIGKILL);                                   \
  } while (0)

#define USAGE (mcam::eBUFFER_USAGE_SW_READ_OFTEN |              \
               mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |             \
               mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE)

#define createInvalid(str)                                      \
  do {                                                          \
    MyLogE(str);                                                \
    mCreateValid = false;                                       \
    return mCreateValid;                                        \
  } while (0)

#define nullCheck(buf)                                          \
  do {                                                          \
    if (buf != nullptr) {                                       \
      buf->unlockBuf(LOG_TAG);                                  \
      buf = nullptr;                                            \
    }                                                           \
  } while (0)

using mtk::hal3a::mtk_hal3a_ae_info;
using mtk::ispcf::IHalISPAdapter;
using mcam::IImageBufferAllocator;
using mcam::IImageBuffer;
using mcam::IImageBufferHeap;
using mcam::IImageBufferHeapFactory;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CapturePerfCtrler;
using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::IImgStream;
using NSCam::NSImgStream::PortInfo;
using NSCam::TuningUtils::NddData;
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::eSensorExp;
using NSCam::MSize;
using NSCam::EImageFormat;

namespace NSCam {
namespace CaptureAIColor {

// Turn this on for more log.
static MINT32 logLevel = NSCam::Utils::Properties::property_get_int32(
  "vendor.debug.camera.aicolor.log", 0);

CaptureAIColor::CaptureAIColor(const InitParam &init) {
  mSensorID = init.sensorID;
  mTimestamp = NSCam::Utils::TimeTool::getReadableTime();
  mPack.appMetadata = init.appMetadata;
  mPack.halMetadata = init.halMetadata;
  MyLogIf(logLevel, "app meta:%p, hal meta:%p",
    mPack.appMetadata, mPack.halMetadata);

  if (!onInit(mPack)) {
    MyLogW("createInstance failed, return nullptr to user.");
  } else {
    MyLogD("createInstance done, sensorID(%d), iso(%d), timestamp(%d), "
      "mAisegHal(%p), mImgStream(%p), isInit(%d)",
      mSensorID, mIso, mTimestamp, mAisegHalPack->mAisegHal.get(),
      mAisegHalPack->mImgStream.get(), mAisegHalPack->isInit);
  }
}

bool CaptureAIColor::onInit(const P2Pack& pack) {
  IMetadata::Memory ae_info;
  if (!(IMetadata::getEntry<IMetadata::Memory>(pack.halMetadata,
    MTK_3A_AE_PERFRAME_RESULT, ae_info))) {
    createInvalid("getEntry failed, can't parse ae info.");
  } else {
    if (ae_info.size() != sizeof(struct mtk_hal3a_ae_info)) {
      MyLogW("ae_info info mismatch %zu,%zu",
            ae_info.size(), sizeof(struct mtk_hal3a_ae_info));
    }
    auto info
      = reinterpret_cast<const struct mtk_hal3a_ae_info*>(ae_info.array());
    if (info != nullptr) {
      mIso = static_cast<MINT32>(info->ae_iso);
      mLV = static_cast<MINT32>(info->ae_lv_x10);
    } else {
      createInvalid("getEntry failed, can't parse mtk_hal3a_ae_info.");
    }
  }

  if (!(IMetadata::getEntry<MINT32>(pack.halMetadata,
    MTK_PIPELINE_FRAME_NUMBER, mFrameID))) {
    createInvalid("getEntry failed, can't parse frameID.");
  }

  mAisegHalPack =
    AisegHalPackContainer::getInstance()->getPack(mSensorID, false);
  if (!mAisegHalPack) {
    createInvalid("Get AisegHalPack failed.");
  }

  auto mTuningProvider = std::make_shared<CaptureTuningProvider>(mSensorID);
  if ((!mTuningProvider)) {
    createInvalid("Create capture tuning provider failed.");
  }

  mTuningAIColorParam = mTuningProvider->query<isp_aicolorparam_Param>(
            pack.halMetadata, NSIspTuning::EStage_T::EStage_P2_MS_F0,
            MFALSE, pack.appMetadata);

  mTuningEEParam = mTuningProvider->query<isp_fwcsee_Param>(
            pack.halMetadata, NSIspTuning::EStage_T::EStage_P2_MS_F0,
            MFALSE, pack.appMetadata);

  mTuningNRParam = mTuningProvider->query<isp_fwcssnr_Param>(
            pack.halMetadata, NSIspTuning::EStage_T::EStage_P2_MS_F0,
            MFALSE, pack.appMetadata);

  if (!mTuningAIColorParam || !mTuningEEParam || !mTuningNRParam) {
    createInvalid("DB pointer is null");
  }
  return mCreateValid;
}

std::shared_ptr<ICaptureAIColor> ICaptureAIColor::
createInstance(const InitParam &init) {
  if (init.halMetadata == nullptr || init.appMetadata == nullptr
    || init.sensorID == -1) {
    MyLogE("InitParam is wrong, sensorID(%d)", init.sensorID);
    return nullptr;
  }
  auto ai_color = std::make_shared<CaptureAIColor>(init);
  return (ai_color->isValid()) ? ai_color : nullptr;
}

CaptureAIColor::~CaptureAIColor() {
  if (mAsyncStatus.valid()) {
    MyLogIf(logLevel, "Check if need to wait for onProcess thread!");
    mAsyncStatus.wait();
    MyLogIf(logLevel, "onProcess has done!");
  }

  nullCheck(mSemanticMap);
  nullCheck(mPersonMap);
  nullCheck(mLabelMap);
  nullCheck(mMetaBuf);
  nullCheck(mResizeBuf);

  if (mBufferHeap != nullptr) {
    mBufferHeap = nullptr;
  }
}

bool CaptureAIColor::queryAisegHal() {
  query_cap_in_t mQueryIn = {
    .iso = mIso
  };

  bool isValid;
  {
    std::lock_guard<std::mutex> _l(mAisegHalPack->mx);
    isValid = mAisegHalPack->mAisegHal->queryCap(mQueryIn, mQueryOut);
  }

  MyLogIf(logLevel, "yuv_width = %d, yuv_height = %d, map_width = %d, "
    "map_height = %d, map_size = %d)",
    mQueryOut.yuv_width, mQueryOut.yuv_height,
    mQueryOut.map_width, mQueryOut.map_height, mQueryOut.map_size);

  return isValid;
}

bool CaptureAIColor::isEnableNR() {
  // Force enable NR.
  MINT32 force_nr = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.aicolor.enable.nr", -1);

  if (force_nr == 0) {
    MyLogI("AIColor force off NR!");
    return false;
  } else if (force_nr == 1) {
    MyLogI("AIColor force on NR!");
    mEnableNR = true;
    return true;
  }

  // query NR db
  mEnableNR = mTuningNRParam->FW_CSSNR_EN;
  return mEnableNR;
}

bool CaptureAIColor::isEnableEE() {
  // Force enable EE.
  MINT32 force_ee = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.aicolor.enable.ee", -1);

  if (force_ee == 0) {
    MyLogI("AIColor force off EE!");
    return false;
  } else if (force_ee == 1) {
    MyLogI("AIColor force on EE!");
    mEnableEE = true;
    return true;
  }

  // query EE db
  mEnableEE = mTuningEEParam->FW_CSEE_EN;
  return mEnableEE;
}

bool CaptureAIColor::isEnableAIColor() {
  // Force AIColor on or off.
  MINT32 force = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.aicolor.enable", -1);

  // force mode
  if (force == 0) {
    MyLogI("AIColor force off!");
    return false;
  } else if (force > 0) {
    MyLogI("AIColor force on!");
    mEnableAIColor = true;
    return true;
  }

  // 1.Check LV Value
  if (mLV < mTuningAIColorParam->AICOLOR_PARAM_LV_TH) {
    MyLogW("mLV(%d) < AICOLOR_PARAM_LV_TH(%d), AIColor off!",
      mLV, mTuningAIColorParam->AICOLOR_PARAM_LV_TH);
    return false;
  }

  // 2.Check db param
  int w1_ai_enable = mTuningAIColorParam->AICOLOR_PARAM_W1_AI_STA_EN;
  int w2_ai_enable = mTuningAIColorParam->AICOLOR_PARAM_W2_AI_STA_EN;
  int w3_ai_enable = mTuningAIColorParam->AICOLOR_PARAM_W3_AI_STA_EN;
  int w1_local_enable = mTuningAIColorParam->AICOLOR_PARAM_W1_LOCAL_EN;
  int w2_local_enable = mTuningAIColorParam->AICOLOR_PARAM_W2_LOCAL_EN;
  int w3_local_enable = mTuningAIColorParam->AICOLOR_PARAM_W3_LOCAL_EN;

  mEnableAIColor = (w1_ai_enable || w2_ai_enable || w3_ai_enable ||
    w1_local_enable || w2_local_enable || w3_local_enable);
  MyLogIf(logLevel, "w1_ai_enable = %d, w2_ai_enable = %d, w3_ai_enable = %d, "
    "w1_local_enable = %d, w2_local_enable = %d, w3_local_enable = %d.",
    w1_ai_enable, w2_ai_enable, w3_ai_enable,
    w1_local_enable, w2_local_enable, w3_local_enable);

  return mEnableAIColor;
}

ICaptureAIColor::ProposeOutParam CaptureAIColor::propose() {
  ICaptureAIColor::ProposeOutParam proposeResult;
#ifdef MTKCAM_FORCE_OFF_AISEG
  {
    return proposeResult;
  }
#else
  {
    // 1.Query information from AisegHal
    bool seg_map_valid = queryAisegHal();
    proposeResult.limit_yuv_height = mQueryOut.yuv_height;
    proposeResult.limit_yuv_width = mQueryOut.yuv_width;

    // 2.Query AIColor / NR / EE enable
    if (seg_map_valid) {
      proposeResult.enable = isEnableAIColor();
      proposeResult.enable_nr = isEnableNR();
      proposeResult.enable_ee = isEnableEE();
    }

    MyLogD("seg_map_valid(%d), mEnableAIColor(%d), mEnableNR(%d), "
      "mEnableEE(%d).", seg_map_valid, mEnableAIColor, mEnableNR,
      mEnableEE);
    return proposeResult;
  }
#endif
}

bool CaptureAIColor::init() {
  std::lock_guard<std::mutex> _l(mAisegHalPack->mx);
  if (!mAisegHalPack->isInit) {
    std::shared_ptr<CapturePerfCtrler> ctrler_cpu =
      CapturePerfCtrler::createInstance("AIColor_CPU",
      CapturePerfCtrler::kBoostCPU);
    std::shared_ptr<CapturePerfCtrler> ctrler_dram =
      CapturePerfCtrler::createInstance("AIColor_DRAM",
      CapturePerfCtrler::kBoostDRAM);
    ctrler_cpu->perfBoost(50);
    ctrler_dram->perfBoost(50);

    aiseg_init_cap_in_t capInitIn;
    aiseg_init_cap_out_t capInitOut;

    CAM_TRACE_BEGIN("AIColor:processCap_init");
    int status =
      mAisegHalPack->mAisegHal->processCap_init(capInitIn, capInitOut);
    CAM_TRACE_END();
    if (status == 0) {
      MyLogD("processCap_init done!");
      mAisegHalPack->isInit = true;
      mAisegHalPack->mModelParam = capInitOut.aiseg_param;
      return true;
    } else {
      MyLogW("processCap_init fail!");
      return false;
    }
  } else {
    MyLogD("CaptureAIColor model has been initialized.");
    return true;
  }
}

ICaptureAIColor::ProcessStatus CaptureAIColor::isProcessed() {
  return mStatus;
}

bool CaptureAIColor::prepareTuning(const P2Pack& pack) {
  std::shared_ptr<IHalISPAdapter> halISPAdapter =
    IHalISPAdapter::createInstance(mSensorID, CAPTURE_USER_ID);
  if (!halISPAdapter) {
    AEE_ASSERT("Create IHalISPAdapter failed.");
  }

  // lambda functions
  auto toIspHalBuffer =
      [&](const IImageBuffer* imageBuf) -> mtk::isphal::Buffer {
    if (imageBuf) {
      return mtk::isphal::Buffer(
          imageBuf->getBufVA(0),
          imageBuf->getFD(),
          imageBuf->getBufOffsetInBytes(0),
          imageBuf->getBufSizeInBytes(0),
          static_cast<NSCam::EImageFormat>(
            imageBuf->getImgFormat()));
    } else {
      return mtk::isphal::Buffer();
    }
  };

  auto toIspHalImageBuffer =
      [&](const IImageBuffer* imageBuf) -> mtk::isphal::ImageBuffer {
    if (imageBuf) {
      MSize size = imageBuf->getImgSize();
      NSCam::EImageFormat fmt =
          static_cast<NSCam::EImageFormat>(imageBuf->getImgFormat());
      size_t bitDepth = std::atoi(IMAGE_FORMAT_TO_BITS(fmt));
      return mtk::isphal::ImageBuffer(
          size.w, size.h, bitDepth,
          mtk::isphal::kImageDomainYUV,
          toIspHalBuffer(imageBuf));
    } else {
      return mtk::isphal::ImageBuffer();
    }
  };

  auto allocateMetaBuf = [&]() -> bool {
    if (!halISPAdapter->queryISPBufferInfo(&mIsphalInfo)) {
      MyLogE("queryISPBufferInfo failed!");
      return false;
    }
    IImageBufferAllocator::ImgParam metaBufParam(
      eImgFmt_ISP_TUNING,
      MSize(mIsphalInfo.imgsys_capture_meta_size, 1), USAGE);
    mMetaBuf = IImageBufferAllocator::alloc("AIColor", "mMetaBuf",
      metaBufParam);
    if (mMetaBuf == nullptr ||
        mMetaBuf->lockBuf(LOG_TAG, USAGE) == false) {
      MyLogE("Fail to allocate mMetaBuf for AIColor");
      return false;
    }
    MyLogD("Allocate mMetaBuf success, mem size(%dx%d = %zu), "
      "VA(%#" PRIxPTR "), format(0x%x), buf(%p)",
      mMetaBuf->getImgSize().w, mMetaBuf->getImgSize().h,
      mIsphalInfo.imgsys_capture_meta_size, mMetaBuf->getBufVA(0),
      mMetaBuf->getImgFormat(), mMetaBuf.get());
    return true;
  };

  auto allocatemResizeBuf = [&]() -> bool {
    size_t size = mQueryOut.yuv_width*mQueryOut.yuv_height;
    IImageBufferAllocator::ImgParam resizeBufParam(eImgFmt_NV21,
      MSize(mQueryOut.yuv_width, mQueryOut.yuv_height) , USAGE);
    mResizeBuf = IImageBufferAllocator::alloc("AIColor", "mResizeBuf",
      resizeBufParam);
    if (mResizeBuf == nullptr ||
        mResizeBuf->lockBuf(LOG_TAG, USAGE) == false) {
      MyLogE("Fail to allocate mResizeBuf for AIColor");
      return false;
    }
    MyLogD("Allocate mResizeBuf success, mem size(%dx%d = %zu), "
      "VA(%#" PRIxPTR "), format(0x%x), buf(%p)",
      mResizeBuf->getImgSize().w, mResizeBuf->getImgSize().h,
      size, mResizeBuf->getBufVA(0),
      mResizeBuf->getImgFormat(), mResizeBuf.get());
    return true;
  };

  // 1.prepare control_from_camsys
  mtk_halisp_metaset mControlFromCamsys(pack.appMetadata, pack.halMetadata);
  MyLogIf(logLevel, "app meta:%p, hal meta:%p",
    pack.appMetadata, pack.halMetadata);

  // 2.prepare control_imgsys
  IMetadata appMetadata, halMetadata;
  mPack.sensorExp = -1;
  MINT32 hdrType = -1;
  if ((IMetadata::getEntry<MINT32>(mPack.appMetadata,
    MTK_CONTROL_CAPTURE_HDR_TYPE, hdrType))) {
    if (hdrType != -1) {
      IMetadata::setEntry<MINT32>(&halMetadata,
        MTK_CONTROL_CAPTURE_HDR_TYPE, hdrType);
      switch (hdrType) {
        case MTK_CONTROL_CAPTURE_HDR_TYPE_ME:
          mPack.sensorExp = static_cast<MINT32>(eSensorExp::kMIDEXP);
          break;
        case MTK_CONTROL_CAPTURE_HDR_TYPE_SE:
          mPack.sensorExp = static_cast<MINT32>(eSensorExp::kSHTEXP);
          break;
        default:
          break;  // Skip setting of normal case
      }
    }
  }

  mtk_halisp_metaset mControlImgsys(&appMetadata, &halMetadata);

  // 3.prepare tuning_control
  mtk::isphal::IspTuningControl mTuningControl {
    .stage = pack.stage,
    .action = NSIspTuning::EAction_Capture,
    .update_mode = mtk::isphal::kIspUpdateModeAuto
  };

  // 4.prepare tuning_statistics
  mtk::isphal::IspTuningStatisticsP2 mTuningStatistics;

  // 5.prepare tuning_data
  mtk::isphal::IspTuningBufferP2 mTuningData;
  bool ret = allocateMetaBuf();
  if (!ret) {
    AEE_ASSERT("Allocate IImageBuffer for Tuning Result failed!");
  }
  ret = allocatemResizeBuf();
  if (!ret) {
    AEE_ASSERT("Allocate IImageBuffer for TR_AISEG output failed!");
  }

  mTuningData.p2_meta_buffer = toIspHalBuffer(mMetaBuf.get());
  mTuningData.in_image =
    std::make_pair(toIspHalImageBuffer(pack.inputImage), 0);
  mTuningData.out_image.push_back(
    std::make_pair(toIspHalImageBuffer(mResizeBuf.get()), 0));

  // 6.getImgSysMetaTuning
  MyLogD("getImgSysMetaTuning +");
  ret = halISPAdapter->getImgSysMetaTuning(
    mControlFromCamsys,
    mControlImgsys,
    mTuningControl,
    mTuningStatistics,
    mTuningData,
    nullptr);
  MyLogD("getImgSysMetaTuning -");

  if (!ret) {
    MyLogE("getImgSysMetaTuning failed");
  }
  return ret;
}

bool CaptureAIColor::prepareImgParams(ImgParams* mParam, const P2Pack& pack) {
  NSCam::NSImgStream::FrameParams mFrameParam;

  // lambda functions
  auto setPortInfo = [&](PortInfo* portInfo, IImageBuffer* imageBuf,
    const MUINT32 portIndex) -> MVOID {
    PortInfo& tempPortInfo = *portInfo;
    tempPortInfo.mPortIdx = portIndex;
    tempPortInfo.mBuffer = imageBuf->getPtr();
  };

  auto dumpPortInfo = [&](const PortInfo& portInfo,
    const int isOutputPort) -> MVOID {
    MyLogD("mPortIdx = %d, mBuffer = %p, isOutputPort = %d, crop = %dx%d",
      portInfo.mPortIdx, portInfo.mBuffer.get(), isOutputPort,
      portInfo.mSrcCrop.CropW, portInfo.mSrcCrop.CropH);
    if (portInfo.mBuffer) {
      MyLogD("mBuffer size(%dx%d), format(0x%x)",
        portInfo.mBuffer->getImgSize().w,
        portInfo.mBuffer->getImgSize().h,
        portInfo.mBuffer->getImgFormat());
    }
  };

  auto addIOImgStream = [&](IImageBuffer* imageBuf,
    const MUINT32 portIndex, const int isOutputPort) -> MVOID {
    NSImgStream::PortInfo portInfo;
    setPortInfo(&portInfo, imageBuf, portIndex);
    if (logLevel)
      dumpPortInfo(portInfo, isOutputPort);
    if (!isOutputPort) {
      mFrameParam.mvIn.push_back(portInfo);
    } else {
      mFrameParam.mvOut.push_back(portInfo);
    }
  };

  // 1.Add Input ImgStream
  addIOImgStream(pack.inputImage, NSImgStream::IMG_PORT_TIMGI, false);
  addIOImgStream(mMetaBuf.get(), NSImgStream::IMG_PORT_METAI, false);

  // 2.Add Output ImgStream
  if (!isYUV3OValid) {
    addIOImgStream(mResizeBuf.get(), NSImgStream::IMG_PORT_TYUV4O, true);
  } else {
    addIOImgStream(mResizeBuf.get(), NSImgStream::IMG_PORT_TYUV3O, true);
  }

  // 3.Fill in FrameParams
  NddData mNddData;
  mNddData.sensorExp = static_cast<eSensorExp>(pack.sensorExp);
  eCategory mCategory;
  DumpData mDumpData;
  mDumpData.mStage = pack.stage;
  mDumpData.mSensorId = mSensorID;
  mDumpData.mSensorExp = pack.sensorExp;
  if (!CaptureNddProvider::prepareNDDData(*pack.halMetadata,
    mDumpData, mCategory, mNddData)) {
    MyLogE("prepareNDDData failed!");
    return false;
  }

  mFrameParam.mNddData = mNddData;
  mFrameParam.mCategory = mCategory;
  mFrameParam.mTimestamp = mTimestamp;
  mFrameParam.mScenPath = NSImgStream::IMG_SCENARIO_NORMAL;
  mFrameParam.mStage = pack.stage;

  mParam->mvFrameParams.emplace_back(std::move(mFrameParam));
  return true;
}

bool CaptureAIColor::allocateSemanticMap() {
  auto heapParam = IImageBufferAllocator::ImgParam::getBlobParam(
    mQueryOut.map_size, USAGE);
  mBufferHeap = IImageBufferHeapFactory::create(
    "AIColor", "mBufferHeap", heapParam);
  if (mBufferHeap == NULL) {
    MyLogE("Fail to create ImageBufferHeap");
    return false;
  }
  mSemanticMap = mBufferHeap->createImageBuffer();
  if (mSemanticMap == nullptr ||
      mSemanticMap->lockBuf(LOG_TAG, USAGE) == false) {
    MyLogE("Fail to allocate mSemanticMap for AIColor");
    return false;
  }
  MyLogD("Allocate mSemanticMap success, mem size(%dx%d = %d), "
    "VA(%#" PRIxPTR "), format(0x%x), buf(%p)",
    mSemanticMap->getImgSize().w, mSemanticMap->getImgSize().h,
    mQueryOut.map_size, mSemanticMap->getBufVA(0),
    mSemanticMap->getImgFormat(), mSemanticMap.get());
  return true;
}

bool CaptureAIColor::allocatePersonMap() {
  auto personMapParam = IImageBufferAllocator::ImgParam::getBlobParam(
    mQueryOut.map_size, USAGE);
  mPersonMap = IImageBufferAllocator::alloc("AIColor", "mPersonMap",
    personMapParam);
  if (mPersonMap == nullptr ||
      mPersonMap->lockBuf(LOG_TAG, USAGE) == false) {
    MyLogE("Fail to allocate mPersonMap for AIColor");
    return false;
  }
  MyLogD("Allocate mPersonMap success, mem size(%dx%d = %d), "
    "VA(%#" PRIxPTR "), format(0x%x), buf(%p)",
    mPersonMap->getImgSize().w, mPersonMap->getImgSize().h,
    mQueryOut.map_size, mPersonMap->getBufVA(0),
    mPersonMap->getImgFormat(), mPersonMap.get());
  return true;
}

bool CaptureAIColor::allocateLabelMap() {
  size_t mapSize = mQueryOut.map_width*mQueryOut.map_height*1;
  size_t strides[4] = {};
  strides[0] = mQueryOut.map_width;
  mLabelMap = mBufferHeap->createImageBuffer_FromBlobHeap(
    mCapRunOut.semantic_map.label_offset,
    eImgFmt_STA_BYTE,
    MSize(mQueryOut.map_width, mQueryOut.map_height),
    strides);
  if (mLabelMap == nullptr ||
      mLabelMap->lockBuf(LOG_TAG, USAGE) == false) {
    MyLogE("Fail to allocate mLabelMap for AIColor");
    return false;
  }
  MyLogD("Allocate mLabelMap success, mem size(%dx%d = %zu), "
    "VA(%#" PRIxPTR "), format(0x%x), buf(%p)",
    mLabelMap->getImgSize().w, mLabelMap->getImgSize().h, mapSize,
    mLabelMap->getBufVA(0), mLabelMap->getImgFormat(), mLabelMap.get());
  return true;
}

MVOID CaptureAIColor::process(const ICaptureAIColor::ProcessInParam &in) {
  MyLogD("process +");
  if (in.image == nullptr) {
    AEE_ASSERT("ProcessInParam is wrong!");
  }

  if (mStatus != kNotCalled) {
    AEE_ASSERT("process failed since it has been called once!");
  }

  if (!mAisegHalPack->isInit) {
    AEE_ASSERT("process failed since AIColor model hasn't been initialized!");
  }

  // check HW capability:
  // up scale : not support
  // down scale 1x ~ 1/4x : YUV3O
  // down scale 1/4x ~ 1/24x : YUV4O
  // down scale over 1/24x : not support
  if (in.image->getImgSize().h < mQueryOut.yuv_height ||
    in.image->getImgSize().w < mQueryOut.yuv_width) {
    AEE_ASSERT("process failed since input image is too small!");
  } else if (in.image->getImgSize().h > (mQueryOut.yuv_height*24)
    || in.image->getImgSize().w > (mQueryOut.yuv_width*24)) {
    AEE_ASSERT("process failed since input image is too large!");
  } else if (in.image->getImgSize().h <= (mQueryOut.yuv_height*4) &&
    in.image->getImgSize().w <= (mQueryOut.yuv_width*4)) {
    isYUV3OValid = true;
  } else {
    isYUV3OValid = false;
  }
  MyLogD("Input ImageBuffer size(%dx%d), YUV size from queryCap(%dx%d), "
    "isYUV3OValid(%d)", in.image->getImgSize().w, in.image->getImgSize().h,
    mQueryOut.yuv_width, mQueryOut.yuv_height, isYUV3OValid);

  mPack.inputImage = in.image;
  mSem = in.semaphore;
  mTiming = in.timing;
  mStatus = kProcessing;

  auto onProcess = [&]() -> MVOID {
    ::prctl(PR_SET_NAME, "AIColor:onProcess", 0, 0, 0);
    MyLogD("onProcess +");
    // 1.Allocate IImageBuffer for Semantic Map
    bool ret = allocateSemanticMap();
    if (!ret) {
      AEE_ASSERT("Allocate IImageBuffer for Semantic Map failed!");
    }

    // 2.Prepare Tuning
    mPack.stage = NSIspTuning::EStage_T::EStage_TR_AISEG;
    ret = prepareTuning(mPack);
    if (!ret) {
      AEE_ASSERT("prepareTuning failed!");
    }

    // 3.Prepare ImgParams
    std::shared_ptr<ImgParams> mParam = std::make_shared<ImgParams>();
    ret = prepareImgParams(mParam.get(), mPack);
    if (!ret) {
      AEE_ASSERT("prepareImgParams failed!");
    }
    mParam->mHWSharing = true;
    EnquePackage mEnquePackage;
    mParam->mpCookie = static_cast<MVOID*>(&mEnquePackage);
    // Setup callback function
    mParam->mpfnCB = [](const std::shared_ptr<const ImgParams>
      rParams) -> MVOID {
      if (!(rParams->mpCookie)) {
        return;
      }
      EnquePackage* enquePackage =
        static_cast<EnquePackage*>(rParams->mpCookie);
      MyLogD("P2 Callback");
      {
        std::lock_guard<std::mutex> _l(enquePackage->mx);
        enquePackage->callbackDone = true;
        enquePackage->cv.notify_all();
      }
    };

    // Start to enque ImgParams to pass2
    {
      std::unique_lock<std::mutex> _l(mEnquePackage.mx);
      MyLogD("stage(%d) start to enque ImgParams to pass2", mPack.stage);
      CAM_TRACE_BEGIN("AIColor:enque");
      int enqueResult = mAisegHalPack->mImgStream->enque(mParam);
      if (mSem != nullptr &&
          mTiming == ICaptureAIColor::TIMING_POST_AFTER_ENQUE_TRAW) {
        sem_post(mSem.get());
      }
      if (!enqueResult) {
        AEE_ASSERT("stage(%d) enque failed!", mPack.stage);
      } else {
        mEnquePackage.cv.wait(_l, [&](){
          return mEnquePackage.callbackDone;
        });
        MyLogD("stage(%d) enque done!", mPack.stage);
      }
      CAM_TRACE_END();
    }

    // NDD
    {
      auto dumpBuffer = [&](const eModule& port,
        IImageBuffer* imageBuf) -> MVOID {
        if (imageBuf) {
          DumpData dumpData(port, mPack.stage, mSensorID);
          dumpData.mSensorExp = mPack.sensorExp;
          CaptureNddProvider::dump(
              LOG_TAG, *mPack.halMetadata, imageBuf, dumpData);
        }
      };

      dumpBuffer(eModule::kIMGI_T1, mPack.inputImage);
      if (!isYUV3OValid) {
        dumpBuffer(eModule::kYUVO_T4, mResizeBuf.get());
      } else {
        dumpBuffer(eModule::kYUVO_T3, mResizeBuf.get());
      }
    }

    // 4.Allocate IImageBuffer for Person Map
    ret = allocatePersonMap();
    if (!ret) {
      AEE_ASSERT("Allocate IImageBuffer for Person Map failed!");
    }

    // 5.Fill in aiseg_process_cap_in_t and aiseg_process_cap_out_t
    IMetadata::IEntry cropEntry = mPack.appMetadata->entryFor(
      MTK_POSTPROCDEV_PROCESSED_CROP_INFO);
    MRect crop;
    if (cropEntry.count() == 4) {
      crop.p.x = cropEntry.itemAt(0, Type2Type<MINT32>());
      crop.p.y = cropEntry.itemAt(1, Type2Type<MINT32>());
      crop.s.w = cropEntry.itemAt(2, Type2Type<MINT32>());
      crop.s.h = cropEntry.itemAt(3, Type2Type<MINT32>());
      MyLogD("TG crop info: (%d, %d, %dx%d)",
        crop.p.x, crop.p.y, crop.s.w, crop.s.h);
    } else if (!cropEntry.isEmpty()) {
      MyLogW("Get incorrect size of crop!(%d)", cropEntry.count());
    }

    aiseg_process_cap_in_t mCapRunIn = {
      .sensor_idx = mSensorID,
      .aiseg_param = mAisegHalPack->mModelParam,
      .frame_id = mFrameID,
      .yuv_fd = mResizeBuf->getPlaneFD(0),
      .yuv = reinterpret_cast<MUINT8*>(mResizeBuf->getBufVA(0)),
      .hal_meta = *mPack.halMetadata,
      .yuv_crop = crop,
    };
    mCapRunOut.semantic_map.map_ptr =
      reinterpret_cast<MUINT8*>(mSemanticMap->getBufVA(0));
    mCapRunOut.person_map.map_ptr =
      reinterpret_cast<MUINT8*>(mPersonMap->getBufVA(0));

    // 6.Call processCap_run
    {
      std::lock_guard<std::mutex> _l(mAisegHalPack->mx);
      CAM_TRACE_BEGIN("AIColor:processCap_run");
      int status =
        mAisegHalPack->mAisegHal->processCap_run(mCapRunIn, mCapRunOut);
      CAM_TRACE_END();
    }
    MyLogD("processCap_run done!");
    mStatus = kProcessed;
    mSemanticMap->syncCache(mcam::eCACHECTRL_FLUSH);
    mPersonMap->syncCache(mcam::eCACHECTRL_FLUSH);

    // 7.Allocate IImageBuffer for Label Map
    ret = allocateLabelMap();
    if (!ret) {
      AEE_ASSERT("Allocate IImageBuffer for Label Map failed!");
    }

    // 8.Fill in output AiCaptureInfo for isphal
    mInfo.frameId = mFrameID;
    mInfo.width = mQueryOut.map_width;
    mInfo.height = mQueryOut.map_height;
    mInfo.mapSize = mQueryOut.map_size;
    mInfo.isAiSegMapValid = true;
    mInfo.sematic_class_ver = mCapRunOut.semantic_map.class_ver;
    mInfo.mapAddress =
      reinterpret_cast<MUINT8*>(mSemanticMap->getBufVA(0));
    mInfo.cvmapOffset = mCapRunOut.semantic_map.cv_offset;
    mInfo.labelmapOffset = mCapRunOut.semantic_map.label_offset;
    mInfo.pPDInfo = reinterpret_cast<void*>(&mCapRunOut.det_info);
    mInfo.imgAddress =
      reinterpret_cast<MUINT8*>(mResizeBuf->getBufVA(0));
    mInfo.img_width = mQueryOut.yuv_width;
    mInfo.img_height = mQueryOut.yuv_height;
    mInfo.PersonMapAddress =
      reinterpret_cast<MUINT8*>(mPersonMap->getBufVA(0));
    mInfo.PersonCVMapOffset = mCapRunOut.person_map.cv_offset;
    mInfo.PersonLabelMapOffset = mCapRunOut.person_map.label_offset;

    // Legacy Dump
    {
      bool isLegacyDump = (NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.aicolor.legacy.dump", 0) > 0);
      if (isLegacyDump) {
        MyLogD("AIColor Legacy Dump.");
        char fileName[256] = {0};
        int snpret = snprintf(fileName, sizeof(fileName),
          "/data/vendor/camera_dump/cap_aicolor_aiseg_map_out_%d_%d.blob",
          mQueryOut.map_width, mQueryOut.map_height*2);
        if (snpret < 0) {
          MyLogE("snprintf failed!");
        }
        int mapSize = mQueryOut.map_width*mQueryOut.map_height;
        auto dumpImgParam = IImageBufferAllocator::ImgParam::getBlobParam(
          mapSize*2, USAGE);
        std::shared_ptr<IImageBuffer> dumpImg =
          IImageBufferAllocator::alloc("AIColor", "dumpImg", dumpImgParam);
        if (dumpImg == nullptr ||
            dumpImg->lockBuf(LOG_TAG, USAGE) == false) {
          MyLogE("Fail to allocate dumpImg for AIColor");
          return;
        }
        // Label map
        std::memcpy(
          reinterpret_cast<MUINT8*>(dumpImg->getBufVA(0)),
          reinterpret_cast<MUINT8*>(mPersonMap->getBufVA(0) +
          mInfo.PersonLabelMapOffset),
          mapSize);
        // CV map
        std::memcpy(
          reinterpret_cast<MUINT8*>(dumpImg->getBufVA(0) + mapSize),
          reinterpret_cast<MUINT8*>(mPersonMap->getBufVA(0) +
          mInfo.PersonCVMapOffset),
          mapSize);
        dumpImg->saveToFile(fileName);
        dumpImg->unlockBuf(LOG_TAG);
        dumpImg = nullptr;
      }
    }

    MyLogD("onProcess -");
  };

  mAsyncStatus = std::async(std::launch::async, onProcess);
  MyLogD("process -");
}

MVOID CaptureAIColor::getResult(std::shared_ptr<IImageBuffer> &label_map,
  mtk::isphal::AiCaptureInfo &out) {
  MyLogD("getResult +");
  if (mStatus == kNotCalled) {
    AEE_ASSERT("getResult failed since process hasn't been called!");
  }
  // wait until the process thread done
  mAsyncStatus.wait();

  out = mInfo;
  label_map = mLabelMap;
  MyLogD("getResult -");
}

AisegHalPack::~AisegHalPack() {
  std::lock_guard<std::mutex> _l(mx);
  mImgStream = nullptr;
  if (isInit) {
    MyLogI("processCap_deinit + , sensorID(%d) mAisegHal(%p)",
      sensorID, mAisegHal.get());
    aiseg_deinit_cap_in_t capDeinitIn = {
      .aiseg_param = mModelParam,
    };
    aiseg_deinit_cap_out_t capDeinitOut;
    int status = mAisegHal->processCap_deinit(capDeinitIn, capDeinitOut);
    MyLogI("processCap_deinit - , sensorID(%d) mAisegHal(%p)",
      sensorID, mAisegHal.get());
    isInit = false;
  }
}

std::unique_ptr<ICaptureAIColor::AIColorCookie>
  ICaptureAIColor::initAIColor() {
  auto aiColorCookie =
    std::make_unique<ICaptureAIColor::AIColorCookie>();
  return aiColorCookie;
}

ICaptureAIColor::AIColorCookie::AIColorCookie() {
  AisegHalPackContainer::getInstance()->init();
}

ICaptureAIColor::AIColorCookie::~AIColorCookie() {
  AisegHalPackContainer::getInstance()->deInit();
}

// ===================================================== //
// =============== AisegHalPackContainer =============== //
// ===================================================== //
std::shared_ptr<AisegHalPackContainer> AisegHalPackContainer::getInstance() {
  // singleton
  static auto inst = std::make_shared<AisegHalPackContainer>();
  return inst;
}

AisegHalPackContainer::AisegHalPackContainer() {
  mRefCnt = 0;

  // Reuse AisegHal's AIColor model or not.
  mModeReuse = (NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.aicolor.model.reuse", 1) > 0);

  // Decide whether the CapturePipe should init AIColor model earlier or not.
  mNeedEarlyInit = (NSCam::Utils::Properties::property_get_int32(
              "vendor.debug.camera.aicolor.early.init", 0) > 0);
  if (mNeedEarlyInit) {
    mModeReuse = true;
  }

  mInitSleepTime = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.aicolor.init.sleep", 800);
}

void AisegHalPackContainer::init() {
  std::lock_guard<std::mutex> l(mLock);

  mRefCnt++;
  MyLogD("refCount increase, existing pipe(%d)", mRefCnt);
  if (mRefCnt == 1 && mNeedEarlyInit) {
    // create a thread to getPack
    std::thread([this]() {
      // delay mInitSleepTime ms
      const int delay = 100;  // in ms
      for (int i = 0; i < mInitSleepTime/delay; i++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(delay));
        {
          std::lock_guard<std::mutex> l(mLock);
          // If the mRefCnt becomes 0 during the sleeping time, then skip
          // the AIColor Model initialization.
          if (mRefCnt == 0) {
            return;
          }
        }
      }
      getPack(0, true);
    }).detach();
  }
}

void AisegHalPackContainer::deInit() {
  std::lock_guard<std::mutex> l(mLock);

  mRefCnt--;
  MyLogD("refCount decrease, existing pipe(%d)", mRefCnt);
  if (mRefCnt == 0 && !mMap.empty()) {
    auto it = mMap.begin();
    if (it->second->mImgStream != nullptr) {
      it->second->mImgStream->uninit();
      it->second->mImgStream = nullptr;
    }
    mMap.clear();
  }
}

std::shared_ptr<struct AisegHalPack>
AisegHalPackContainer::getPack(MINT32 sensor, bool init) {
  std::lock_guard<std::mutex> l(mLock);

  sensor = ((mModeReuse) ? 0 : sensor);
  auto it = mMap.find(sensor);
  if (it != mMap.end()) {
    MyLogIf(logLevel, "Get AisegHalPack(%p) with sensorID(%d), mAisegHal(%p)",
      it->second.get(), sensor, it->second->mAisegHal.get());
    return it->second;
  }

  MyLogIf(logLevel, "Failed to get AisegHalPack with sensorID(%d)", sensor);
  auto aisegHal = AisegHal::createInstance(sensor);
  if (!aisegHal) {
    MyLogF("Fail to create AisegHal");
    return nullptr;
  }

  auto aisegHalPack = std::make_shared<AisegHalPack>();
  if (!aisegHalPack) {
    MyLogF("Fail to create AisegHalPack");
    return nullptr;
  }

  //
  aisegHalPack->mAisegHal = aisegHal;
  aisegHalPack->sensorID = sensor;
  if (init) {
    std::lock_guard<std::mutex> _l(aisegHalPack->mx);

    aiseg_init_cap_in_t capInitIn;
    aiseg_init_cap_out_t capInitOut;

    CAM_TRACE_BEGIN("AIColor:processCap_init");
    int status =
      aisegHalPack->mAisegHal->processCap_init(capInitIn, capInitOut);
    CAM_TRACE_END();
    if (status == 0) {
      MyLogD("processCap_init done in (%dms)!", mInitSleepTime);
      aisegHalPack->isInit = true;
      aisegHalPack->mModelParam = capInitOut.aiseg_param;
    } else {
      MyLogW("Fail to processCap_init!");
      return nullptr;
    }
  }

  // Reuse IImgStream
  if (mMap.empty()) {
    EIGHTCC user("AIColor");
    std::shared_ptr<IImgStream> imgStream =
      IImgStream::createInstance(user);
    if (!imgStream) {
      MyLogF("Create IImgStream failed.");
    }
    NSCam::NSImgStream::ImgInitParam imgsysParam;
    imgsysParam.mMaxFps = 0;
    imgsysParam.mMaxNumOfInflightRequests = 3;
    imgsysParam.mIsCapture = true;
    if (!(imgStream->init(imgsysParam))) {
      imgStream = nullptr;
      MyLogF("IImgStream init failed.");
    }
    aisegHalPack->mImgStream = imgStream;
  } else {
    auto it = mMap.begin();
    aisegHalPack->mImgStream = it->second->mImgStream;
  }

  //
  mMap.emplace(sensor, aisegHalPack);
  MyLogD("Emplace AisegHalPack(%p) sensorID(%d), mAisegHal(%p), mImgStream(%p)"
    ", init(%u), mModeReuse(%u), mNeedEarlyInit(%u)",
    aisegHalPack.get(), sensor, aisegHal.get(), aisegHalPack->mImgStream.get(),
    init, mModeReuse, mNeedEarlyInit);

  return aisegHalPack;
}



};  // namespace CaptureAIColor
};  // namespace NSCam
