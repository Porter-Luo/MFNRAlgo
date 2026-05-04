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

#define LOG_TAG "MtkCam/TPI_PreprocPostdata"

#include "IApudcUtil.h"
#include <semaphore.h>
#include <mtkcam-core/hw/imgstream/IImgStream.h>
#include <mtkcam-core/hw/imgstream/ImgPortDef.h>
#include <mtkcam-core/hw/imgstream/IImgStreamDef.h>
#include <mtkcam-halif/include/mtkcam-halif/utils/aaa/aaa_data.h>
#include <algorithm>
#include <map>
#include <memory>
#include <vector>
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

using NSCam::NSPipelinePlugin::Preproc;
using NSCam::NSPipelinePlugin::PreprocPlugin;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::eSelStage_CFG;
using NSCam::NSPipelinePlugin::eSelStage_P1;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::ePreprocType_PreData;
using NSCam::NSPipelinePlugin::ePreprocType_PostData;
using NSCam::EImageFormat;
using NSCam::eImgFmt_NV12;
using NSCam::eImgFmt_NV21;
using NSCam::eImgFmt_BAYER10;
using NSCam::eImgFmt_BAYER12;
using NSCam::eImgFmt_BAYER10_UNPAK;
using NSCam::eImgFmt_BAYER12_UNPAK;
using NSCam::eImgFmt_UNKNOWN;
using NSCam::eImgFmt_YV12;
using NSCam::eImgFmt_Y8;
using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::MERROR;
using NSCam::MSize;
#ifdef LOG_TAG
#endif  // LOG_TAG

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define FUNCTION_IN MY_LOGD("%s +", __FUNCTION__)
#define FUNCTION_OUT MY_LOGD("%s -", __FUNCTION__)

using NSCam::NSApuDcUtil::BufferInfo;

CAM_ULOG_DECLARE_MODULE_ID(MOD_CUST_ZONE);

class Preproc_PostData : public PreprocPlugin::IProvider {
 public:
  typedef PreprocPlugin::Property Property;
  typedef PreprocPlugin::Selection Selection;
  typedef PreprocPlugin::Request::Ptr RequestPtr;
  typedef PreprocPlugin::RequestCallback::Ptr RequestCallbackPtr;

 public:
  class BufferHandler {
   public:
    std::shared_ptr<IImageBuffer> mOutBuffer;
    std::shared_ptr<IImageBuffer> mSLBBuffer;
    sem_t* mSem = nullptr;
  };

  static void ApuDoneCB(uint64_t job_id, void* opaque, int status);

 public:
  Preproc_PostData();
  ~Preproc_PostData();
  const Property& property();
  void init();
  void uninit();
  bool negotiate(Selection& sel);
  bool process(RequestPtr pRequest, RequestCallbackPtr pCallback);
  bool processRaw(RequestPtr pRequest, RequestCallbackPtr pCallback);
  bool processYuv(RequestPtr pRequest, RequestCallbackPtr pCallback);

  bool processAPUDirCouple(const mcam::IImageBuffer* in);
  void abort(std::vector<RequestPtr>& pRequests);

 private:
  bool getConfigSetting(Selection& sel);
  bool getP1RunTimeSetting(Selection& sel);
  bool checkConfig(const mcam::IImageBuffer* in,
                   const mcam::IImageBuffer* out) const;
  void copy(const mcam::IImageBuffer* in, mcam::IImageBuffer* out);
  void drawMask(mcam::IImageBuffer* buffer,
                float fx, float fy, float fw, float fh);

 private:
  MINT64 mAPUToken = -1;
  MBOOL mAPUAlgoInit = MFALSE;
  std::map<MUINT8, BufferHandler> mBufHandleMap;
  // for simulating jitter situation
  MUINT64 mSimulationCounter = 0;
  MBOOL mSimulateJitter = false;
  MBOOL mSimulateRunProcess = false;
  unsigned int mSimulateTimeSeed = 100;
  MBOOL mUseApuDc20 = false;
};

void Preproc_PostData::ApuDoneCB(uint64_t job_id, void* opaque, int status) {
  MY_LOGI("APU inference done");
}

Preproc_PostData::Preproc_PostData() {
  MY_LOGI("create PreprocPostData plugin");
  // for simulating jitter situation
  mSimulateJitter = NSCam::Utils::Properties::property_get_bool(
    "vendor.debug.preproc.postdata.simulatejitter", 0);
}

Preproc_PostData::~Preproc_PostData() {
  MY_LOGI("destroy PreprocPostData plugin");
}

const Preproc_PostData::Property& Preproc_PostData::property() {
  static Property prop;
  static bool inited;

  if (!inited) {
    prop.mName = "MTK Preproc PostData";
    bool useNV21 = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.postdata.usenv21", 0);
    bool usebayer010 = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.postdata.usebayer010", 0);
    bool usebayer012 = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.postdata.usebayer012", 0);
    bool usebayer10unpack = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.postdata.usebayer010unpack", 0);
    bool usebayer12unpack = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.postdata.usebayer012unpack", 0);
    bool isInplace = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.postdata.isInplace", 1);

    // prop.mSensorMode = static_cast<MINT32>(MTK_HALCORE_SENSOR_MODE_VIDEO);
    prop.mSensorMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.preproc.postdata.sensormode", -1);

    if (useNV21)
      prop.mImgFormat = eImgFmt_NV21;
    else if (usebayer010)
      prop.mImgFormat = eImgFmt_BAYER10;
    else if (usebayer012)
      prop.mImgFormat = eImgFmt_BAYER12;
    else if (usebayer10unpack)
      prop.mImgFormat = eImgFmt_BAYER10_UNPAK;
    else if (usebayer12unpack)
      prop.mImgFormat = eImgFmt_BAYER12_UNPAK;
    else
      prop.mImgFormat = eImgFmt_NV21;
    prop.mInPlace = isInplace;

    // example for setting different output buffer format/size
    // prop.mImgFormat = eImgFmt_BAYER10_UNPAK;
    // prop.mImgFormatOut = eImgFmt_BAYER12_UNPAK;
    // prop.mUseBinSize = true;
    // MUST set mInplace to false
    // prop.mInPlace = false;

    prop.mPluginType = ePreprocType_PostData;
    prop.mAPUDirCouple = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.postdata.mAPUDirCouple", 0);
    prop.mBufferPoolSize = 8;
    prop.mOutBufNoCache = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.postdata.outBufNoCache", 0);

    prop.mFullProcRaw = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.postdata.fullProcRaw", 0);

    MY_LOGD("Preproc_PostData property: mSensorMode: %d, mImgFormat: %d, "
      "mImgFormatOut: %d, "
      "mInPlace: %d, mAPUDirCouple: %d, mBufferPoolSize: %d, mFullProcRaw: %d"
      " mOutBufNoCache: %d",
       prop.mSensorMode, prop.mImgFormat, prop.mImgFormatOut,
       prop.mInPlace, prop.mAPUDirCouple,
       prop.mBufferPoolSize, prop.mFullProcRaw, prop.mOutBufNoCache);

    inited = true;
  }
  return prop;
}

bool Preproc_PostData::negotiate(Selection& sel) {
  bool ret = true;

  if (sel.mSelStage == eSelStage_CFG) {
    ret = getConfigSetting(sel);
  } else if (sel.mSelStage == eSelStage_P1) {
    ret = getP1RunTimeSetting(sel);
  }

  return ret;
}

bool Preproc_PostData::getConfigSetting(Selection& sel) {
  bool supportLastOut = NSCam::Utils::Properties::property_get_bool(
                              "vendor.debug.preproc.postdata.lastout", false);
  sel.mCfgRun = NSCam::Utils::Properties::property_get_bool(
                              "vendor.debug.preproc.postdata.cfgRun", 0);
  sel.mIBufferRaw.setRequired(MTRUE);
  sel.mLastOBufferRaw.setRequired(supportLastOut);
  sel.mOBufferRaw.setRequired(MTRUE);
  // sel.mOBufferRaw.setSpecifiedSize(MSize(2400, 1350));

  sel.mIBufferYuv.setRequired(MTRUE);
  sel.mOBufferYuv.setRequired(MTRUE);

  sel.mIMetadataApp.setRequired(MTRUE);
  sel.mIMetadataHal.setRequired(MTRUE);
  sel.mOMetadataApp.setRequired(MTRUE);

  // example for using SessionParam in config time negotiate
  IMetadata* meta = sel.mIMetadataApp.getControl().get();
  MY_LOGD("sessionMeta=%p", meta);
  if (meta) {
    IMetadata::IEntry entry = meta->entryFor(MTK_CONTROL_CAPTURE_ZSL_MODE);
    if (!entry.isEmpty()) {
      auto val = entry.itemAt(0, NSCam::Type2Type<MUINT8>());
      MY_LOGD("debug: check  MTK_CONTROL_CAPTURE_ZSL_MODE: %d", val);
    } else {
      MY_LOGD("debug: no  MTK_CONTROL_CAPTURE_ZSL_MODE tag");
    }
  } else {
    MY_LOGE("debug: no in app metadata");
  }

  return true;
}

bool Preproc_PostData::getP1RunTimeSetting(Selection& sel) {
  (void)sel;
  auto prop = property();
  sel.mRun = !(NSCam::Utils::Properties::property_get_bool(
                                      "vendor.debug.postdata.bypassPlugin", 0));
  // simulate jitter only, do not apply to plugin
  if (mSimulateJitter) {
    mSimulationCounter++;
    if (mSimulationCounter % 100 == 0) {
      auto randNum = rand_r(&mSimulateTimeSeed) % 10 + 1;
      if (randNum <= 5) {
        mSimulateRunProcess = false;
        MY_LOGD("[simulation] skip process");
      } else {
        mSimulateRunProcess = true;
        MY_LOGD("[simulation] run process");
      }
    }
    sel.mRun = mSimulateRunProcess;
  }

  sel.mDoAPUDirCouple = prop.mAPUDirCouple;
  // example for using appMeta in request time negotiate
  IMetadata* meta = sel.mIMetadataApp.getControl().get();
  if (meta) {
    IMetadata::IEntry entry = meta->entryFor(MTK_CONTROL_CAPTURE_INTENT);
    if (!entry.isEmpty()) {
      auto val = entry.itemAt(0, NSCam::Type2Type<MUINT8>());
      MY_LOGD("debug: check capture intent: %d", val);
    } else {
      MY_LOGD("debug: no capture intent tag");
    }
  } else {
    MY_LOGE("debug: no in app metadata");
  }
  return true;
}

void Preproc_PostData::init() {
  MY_LOGI("init Preproc plugin");
  mUseApuDc20 = NSCam::Utils::Properties::property_get_bool(
                                 "vendor.debug.preproc.postdata.useapudc20", 0);
}

void Preproc_PostData::uninit() {
  MY_LOGI("uninit Preproc plugin");
  auto prop = property();
  mAPUAlgoInit = MFALSE;
  if (mAPUToken != -1 && prop.mAPUDirCouple) {
    if (mUseApuDc20)
      NSCam::NSApuDcUtil::IApuDcUtil::ApuFlush(mAPUToken);
    NSCam::NSApuDcUtil::IApuDcUtil::ApuExit(mAPUToken);
    MY_LOGD("debug: call apuexit with token: %lld", mAPUToken);
    mAPUToken = -1;
  }
}

void Preproc_PostData::abort(std::vector<RequestPtr>& pRequests) {
  (void)pRequests;
  MY_LOGD("uninit Preproc plugin");
}

bool Preproc_PostData::process(RequestPtr pRequest,
                             RequestCallbackPtr pCallback) {
  auto prop = property();
  auto imgFmt = prop.mImgFormat;
  bool ret = false;
  if (imgFmt == eImgFmt_BAYER10 ||
      imgFmt == eImgFmt_BAYER12 ||
      imgFmt == eImgFmt_BAYER10_UNPAK ||
      imgFmt == eImgFmt_BAYER12_UNPAK) {
    ret = processRaw(pRequest, pCallback);
  } else if (imgFmt == eImgFmt_NV21) {
    ret = processYuv(pRequest, pCallback);
  }

  return ret;
}

bool Preproc_PostData::processRaw(RequestPtr pRequest,
                             RequestCallbackPtr pCallback) {
  (void)pCallback;
  bool ret = false;
  mcam::IImageBuffer *in = NULL, *out = NULL, *lastOut = nullptr;
  MUINT8 reqNo = pRequest->mRequestNo;

  MY_LOGD("debug: pRequest->mIBufferRaw != NULL: %d, "
          "pRequest->mOBufferRaw != NULL: %d",
    pRequest->mIBufferRaw != NULL, pRequest->mOBufferRaw != NULL);
  if (pRequest->mIBufferRaw != NULL && pRequest->mOBufferRaw != NULL) {
    ret = true;
    MSize inSize, outSize;
    unsigned inPlane = 0, outPlane = 0;
    EImageFormat inFmt = eImgFmt_UNKNOWN, outFmt = eImgFmt_UNKNOWN;
    auto prop = property();

    in = pRequest->mIBufferRaw->acquire();
    out = pRequest->mOBufferRaw->acquire();

    if (pRequest->mLastOBufferRaw)
      lastOut = pRequest->mLastOBufferRaw->acquire();

    if (in) {
      inSize = in->getImgSize();
      inPlane = in->getPlaneCount();
      inFmt = (EImageFormat)in->getImgFormat();
    }
    if (out) {
      outSize = out->getImgSize();
      outPlane = out->getPlaneCount();
      outFmt = (EImageFormat)out->getImgFormat();
    }

    // optional, if set different out buffer size/format, no need to check
    bool check = checkConfig(in, out);
    MY_LOGD(
        "PREPROC_PostData check=%d "
        "in=[%d](%dx%d)(0x%x)=%p out[%d](%dx%d)(0x%x)=%p",
        check, inPlane, inSize.w, inSize.h, inFmt, in, outPlane, outSize.w,
        outSize.h, outFmt, out);

    IMetadata* appMetaIn = pRequest->mIMetadataApp->acquire();
    if (appMetaIn) {
      IMetadata::IEntry entry = appMetaIn->entryFor(MTK_PRIVATE_3A_INFO);
      if (!entry.isEmpty()) {
        auto memory = entry.itemAt(0, NSCam::Type2Type<IMetadata::Memory>());
        auto data3A =
            reinterpret_cast<const mcam::Utils::Private3AInfo*>(memory.array());
        if (data3A) {
          MY_LOGD("debug: check iso: %d, exp_index: %u, ev: %u, "
                  "flash_used: %d, shutter: %ld, lux_index: %d, "
                  "sensor_anolog_gain: %d, sensor_gain: %d, isp_gain: %d, "
                  "black_level(%d, %d, %d, %d), bright_level(%d, %d, %d, %d), "
                  "awb_gain(%d, %d, %d), lsc_width: %u, lsc_height: %u, "
                  "enable_lsc: %d",
                  data3A->iso, data3A->expIndex, data3A->ev,
                  data3A->flashUsed, data3A->shutter, data3A->luxIndex,
                  data3A->sensorAnologGain, data3A->sensorGain,
                  data3A->ispGain,
                  data3A->blackLevel[0], data3A->blackLevel[1],
                  data3A->blackLevel[2], data3A->blackLevel[3],
                  data3A->brightLevel[0], data3A->brightLevel[1],
                  data3A->brightLevel[2], data3A->brightLevel[3],
                  data3A->awbGain[0], data3A->awbGain[1], data3A->awbGain[2],
                  data3A->lscWidth, data3A->lscHeight, data3A->enableLsc);
        }
      } else {
        MY_LOGD("debug: no MTK_PRIVATE_3A_INFO tag");
      }
    } else {
      MY_LOGW("debug: no mIMetadataApp");
    }

    IMetadata* appMetaOut = pRequest->mOMetadataApp->acquire();
    if (appMetaOut) {
      // this is only an example for showing how to fill "out APPMeta"
      /* IMetadata::IEntry face_rect_tag(MTK_STATISTICS_FACE_RECTANGLES);
      NSCam::MRect rect = NSCam::MRect(NSCam::MPoint(10, 10),
                                    NSCam::MSize(100, 100));
      face_rect_tag.push_back(rect, NSCam::Type2Type<NSCam::MRect>());
      appMetaOut->update(MTK_STATISTICS_FACE_RECTANGLES, face_rect_tag);
      IMetadata::IEntry face_score_tag(MTK_STATISTICS_FACE_SCORES);
      MUINT8 face_score = 100;
      face_score_tag.push_back(face_score, NSCam::Type2Type<MUINT8>());
      appMetaOut->update(MTK_STATISTICS_FACE_SCORES, face_score_tag); */
    } else {
      MY_LOGW("debug: no mOMetadataApp");
    }

    // if (check && in && out) {
    if (in && out) {
      if (!property().mInPlace &&
          inFmt == outFmt) {
        copy(in, out);
        // drawMask(out, 0.3, 0.3, 0.2, 0.2);
      }

      if (prop.mAPUDirCouple) {
        ret = processAPUDirCouple(in);
        pRequest->mReturnedToken = mAPUToken;
      }

      // simulate jitter only, do not apply to plugin
      if (mSimulateJitter && !prop.mAPUDirCouple) {
        // simulate delay 10 ms
        usleep(10000);
      }
    }

    // end
    pRequest->mIBufferRaw->release();
    pRequest->mOBufferRaw->release();
    if (pRequest->mLastOBufferRaw)
      pRequest->mLastOBufferRaw->release();
    if (pRequest->mIMetadataHal)
      pRequest->mIMetadataHal->release();
    if (pRequest->mLastP1OMetadataHal)
      pRequest->mLastP1OMetadataHal->release();
  }

  MY_LOGD("exit PREPROC_PostData Raw process ret=%s", (ret ? "OK" : "FAILED"));
  return ret;
}

bool Preproc_PostData::processYuv(RequestPtr pRequest,
                             RequestCallbackPtr pCallback) {
  (void)pCallback;
  bool ret = false;
  mcam::IImageBuffer *in = NULL, *out = NULL;
  MUINT8 reqNo = pRequest->mRequestNo;

  MY_LOGD("debug: pRequest->mIBufferYuv != NULL: %d, "
          "pRequest->mOBufferYuv != NULL: %d",
    pRequest->mIBufferYuv != NULL, pRequest->mOBufferYuv != NULL);
  if (pRequest->mIBufferYuv != NULL && pRequest->mOBufferYuv != NULL) {
    ret = true;
    MSize inSize, outSize;
    unsigned inPlane = 0, outPlane = 0;
    EImageFormat inFmt = eImgFmt_UNKNOWN, outFmt = eImgFmt_UNKNOWN;
    auto prop = property();

    in = pRequest->mIBufferYuv->acquire();
    out = pRequest->mOBufferYuv->acquire();

    if (in) {
      inSize = in->getImgSize();
      inPlane = in->getPlaneCount();
      inFmt = (EImageFormat)in->getImgFormat();
    }
    if (out) {
      outSize = out->getImgSize();
      outPlane = out->getPlaneCount();
      outFmt = (EImageFormat)out->getImgFormat();
    }

    bool check = checkConfig(in, out);
    MY_LOGD(
        "PREPROC_PostData check=%d "
        "in=[%d](%dx%d)(0x%x)=%p out[%d](%dx%d)(0x%x)=%p",
        check, inPlane, inSize.w, inSize.h, inFmt, in, outPlane, outSize.w,
        outSize.h, outFmt, out);

    if (check && in && out) {
      if (!property().mInPlace) {
        copy(in, out);
      }
    }

    // end
    pRequest->mIBufferYuv->release();
    pRequest->mOBufferYuv->release();
    if (pRequest->mIMetadataHal)
      pRequest->mIMetadataHal->release();
    if (pRequest->mLastP1OMetadataHal)
      pRequest->mLastP1OMetadataHal->release();
  }

  MY_LOGD("exit PREPROC_PostData Yuv process ret=%s", (ret ? "OK" : "FAILED"));
  return ret;
}

bool Preproc_PostData::processAPUDirCouple(const mcam::IImageBuffer* in) {
  bool ret = true;
  if (!mAPUAlgoInit) {
    NSCam::NSApuDcUtil::ImgInfo info;
    info.img_width = in->getImgSize().w;
    info.img_height = in->getImgSize().h;
    info.img_stride = in->getBufStridesInBytes(0);
    MY_LOGD("debug: info.img_width: %d, info.img_height: %d, "
            "info.img_stride: %d",
            info.img_width, info.img_height, info.img_stride);
    info.img_fmt = NSCam::NSApuDcUtil::ImgFmt_BAYER12;
    auto colorOrder = in->getColorArrangement();
    switch (colorOrder) {
      case NSCam ::eSensorColorArrangement_BAYER_BGGR:
        info.img_order = NSCam::NSApuDcUtil::BAYER_ORDER_RAW_B;
        break;
      case NSCam ::eSensorColorArrangement_BAYER_GBRG:
        info.img_order = NSCam::NSApuDcUtil::BAYER_ORDER_RAW_Gb;
        break;
      case NSCam ::eSensorColorArrangement_BAYER_GRBG:
        info.img_order = NSCam::NSApuDcUtil::BAYER_ORDER_RAW_Gr;
        break;
      case NSCam ::eSensorColorArrangement_BAYER_RGGB:
        info.img_order = NSCam::NSApuDcUtil::BAYER_ORDER_RAW_R;
        break;
      default:
        info.img_order = NSCam::NSApuDcUtil::BAYER_ORDER_RAW_B;
    }
    MY_LOGD("debug: check color order: %d", info.img_order);

    char* dlaPtr = nullptr;
    char w4000h3000s6000dla[] =
        "/data/local/tmp/P2_APU_DC_copy_smp4_bayer12_4000x3000_stride_6000.dla";
    char w4000h3000s6048dla[] =
        "/data/local/tmp/P2_APU_DC_copy_smp4_bayer12_4000x3000_stride_6048.dla";
    char w4096h2304s6144dla[] =
        "/data/local/tmp/P2_APU_DC_copy_smp4_bayer12_4096x2304_stride_6144.dla";
    char w4096h3072s6144dla[] =
        "/data/local/tmp/P2_APU_DC_copy_smp4_bayer12_4096x3072_stride_6144.dla";
    if (info.img_width == 4000 && info.img_height == 3000 &&
        info.img_stride == 6000) {
      dlaPtr = w4000h3000s6000dla;
      MY_LOGD("choose w4000h3000s6000dla");
    } else if (info.img_width == 4000 && info.img_height == 3000 &&
        info.img_stride == 6048) {
      dlaPtr = w4000h3000s6048dla;
      MY_LOGD("choose w4000h3000s6048dla");
    } else if (info.img_width == 4096 && info.img_height == 2304 &&
        info.img_stride == 6144) {
      dlaPtr = w4096h2304s6144dla;
      MY_LOGD("choose w4096h2304s6144dla");
    } else if (info.img_width == 4096 && info.img_height == 3072 &&
        info.img_stride == 6144) {
      dlaPtr = w4096h3072s6144dla;
      MY_LOGD("choose w4096h3072s6144dla");
    } else {
      dlaPtr = w4000h3000s6048dla;
      MY_LOGD("choose w4000h3000s6048dla");
    }

    // set isp clock
    info.isp_opp = NSCam::Utils::Properties::property_get_int32(
                        "vendor.debug.preproc.postdata.ispclock", info.isp_opp);
    MY_LOGD("isp_opp value: %u", info.isp_opp);

    ret = 0 == NSCam::NSApuDcUtil::IApuDcUtil::ApuInit(
                    &mAPUToken, info,
                    dlaPtr,
                    1, true, true, true, 2, 2);
    if (!ret) {
      MY_LOGE("APUInit fail");
      return ret;
    }
    mAPUAlgoInit = MTRUE;
  }

  BufferInfo input;
  input.buffer = reinterpret_cast<void*>(in->getBufVA(0));
  input.length = in->getBufSizeInBytes(0);
  input.fd = in->getFD(0);
  input.offset = 0;

  std::vector<BufferInfo> inputs;
  inputs.push_back(input);

  std::vector<BufferInfo> outputs;
  if (mUseApuDc20) {
    NSCam::NSApuDcUtil::IApuDcUtil::ApuEnque(mAPUToken,
                                             inputs, outputs,
                                             this->ApuDoneCB,
                                             nullptr);
  } else {
    NSCam::NSApuDcUtil::IApuDcUtil::ApuInference(mAPUToken,
                                          inputs, this->ApuDoneCB,
                                          nullptr);
  }
  return ret;
}

bool Preproc_PostData::checkConfig(const mcam::IImageBuffer* in,
                                 const mcam::IImageBuffer* out) const {
  bool ret = false;
  if (in && out) {
    ret = true;
    MSize inSize = in->getImgSize();
    MSize outSize = out->getImgSize();
    EImageFormat inFmt = (EImageFormat)in->getImgFormat();
    EImageFormat outFmt = (EImageFormat)out->getImgFormat();
    if ((inFmt != outFmt)) {
      MY_LOGW(
          "PREPROC_PostData: fmt not match: inFmt(0x%x) outFmt(0x%x)",
           inFmt, outFmt);
      ret = false;
    }
    if (inSize != outSize) {
      MY_LOGW(
          "PREPROC_PostData: size not match: inSize=(%dx%d) "
          "outSize=(%dx%d)", inSize.w, inSize.h, outSize.w, outSize.h);
      ret = false;
    }
  }
  return ret;
}

void Preproc_PostData::copy(const mcam::IImageBuffer* in,
                            mcam::IImageBuffer* out) {
  if (!in || !out) {
    return;
  }

  unsigned inPlane = in->getPlaneCount();
  unsigned outPlane = out->getPlaneCount();

  for (unsigned i = 0; i < inPlane && i < outPlane; ++i) {
    char* inPtr = reinterpret_cast<char*>(in->getBufVA(i));
    char* outPtr = reinterpret_cast<char*>(out->getBufVA(i));
    unsigned inStride = in->getBufStridesInBytes(i);
    unsigned outStride = out->getBufStridesInBytes(i);
    unsigned inBytes = in->getBufSizeInBytes(i);
    unsigned outBytes = out->getBufSizeInBytes(i);

    if (!inPtr || !outPtr || !inStride || !outStride) {
      continue;
    }

    if (inStride == outStride) {
      memcpy(outPtr, inPtr, std::min(inBytes, outBytes));
    } else {
      int stride = std::min(inStride, outStride);
      int height = std::min(inBytes / inStride, outBytes / outStride);
      for (int y = 0; y < height; ++y) {
        memcpy(outPtr + y * outStride, inPtr + y * inStride, stride);
      }
    }
  }
}

void Preproc_PostData::drawMask(mcam::IImageBuffer* buffer,
                              float fx,
                              float fy,
                              float fw,
                              float fh) {
  // sample: modify output buffer
  if (buffer) {
    char* ptr = reinterpret_cast<char*>(buffer->getBufVA(0));
    if (ptr) {
      char mask = 128;
      MSize size = buffer->getImgSize();
      int stride = buffer->getBufStridesInBytes(0);
      int y_from = fy * size.h;
      int y_to = (fy + fh) * size.h;
      int x = fx * size.w;
      int width = fw * size.w;

      y_to = std::max(0, std::min(y_to, size.h));
      y_from = std::max(0, std::min(y_from, y_to));
      x = std::max(0, std::min(x, size.w));
      width = std::max(0, std::min(width, size.w));

      for (int y = y_from; y < y_to; ++y) {
        memset(ptr + y * stride + x, mask, width);
      }
    }
  }
}

REGISTER_PLUGIN_PROVIDER(Preproc, Preproc_PostData);
