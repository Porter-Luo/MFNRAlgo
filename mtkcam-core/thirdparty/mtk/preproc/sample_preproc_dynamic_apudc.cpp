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

#define LOG_TAG "MtkCam/TPI_PreprocDynaApuDc"

#include "IApudcUtil.h"
#include <vector>
#include <thread>
#include <future>
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

using NSCam::NSPipelinePlugin::Preproc;
using NSCam::NSPipelinePlugin::PreprocPlugin;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::eSelStage_CFG;
using NSCam::NSPipelinePlugin::eSelStage_P1;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::ePreprocType_PostData;
using NSCam::EImageFormat;
using NSCam::eImgFmt_BAYER10;
using NSCam::eImgFmt_BAYER12;
using NSCam::eImgFmt_BAYER10_UNPAK;
using NSCam::eImgFmt_BAYER12_UNPAK;
using NSCam::eImgFmt_UNKNOWN;
using mcam::IImageBuffer;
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

class Preproc_DynaApuDc : public PreprocPlugin::IProvider {
 public:
  typedef PreprocPlugin::Property Property;
  typedef PreprocPlugin::Selection Selection;
  typedef PreprocPlugin::Request::Ptr RequestPtr;
  typedef PreprocPlugin::RequestCallback::Ptr RequestCallbackPtr;

 public:
  static void ApuDoneCB(uint64_t job_id, void* opaque, int status);
  Preproc_DynaApuDc();
  ~Preproc_DynaApuDc();
  const Property& property();
  void init();
  void uninit();
  bool negotiate(Selection& sel);
  bool process(RequestPtr pRequest, RequestCallbackPtr pCallback);
  void abort(std::vector<RequestPtr>& pRequests);

 private:
  struct ApuDcInitInput {
    int width = 0;
    int height = 0;
    int stride = 0;
    int colorArrange = 0;
    int sensorId = 0;
    Preproc_DynaApuDc* self = nullptr;
  };

  static bool apuDcInit(const ApuDcInitInput input);
  bool getConfigSetting(Selection& sel);
  bool getP1RunTimeSetting(Selection& sel);
  bool checkNeedApuInit(RequestPtr pRequest);
  bool processAPUDirCouple(const mcam::IImageBuffer* in);

 private:
  MINT64 mAPUToken = -1;
  std::atomic<bool> mAPUAlgoInit = false;
  ApuDcInitInput mApuDcInitInput;
  int mLastSensorId = -1;
  std::future<bool> mProcessApuDcInit;
};

void Preproc_DynaApuDc::ApuDoneCB(uint64_t job_id, void* opaque, int status) {
  MY_LOGI("APU inference done");
}

Preproc_DynaApuDc::Preproc_DynaApuDc() {
  MY_LOGI("create PreprocDynaApuDc plugin");
}

Preproc_DynaApuDc::~Preproc_DynaApuDc() {
  MY_LOGI("destroy PreprocDynaApuDc plugin");
}

const Preproc_DynaApuDc::Property& Preproc_DynaApuDc::property() {
  static Property prop;
  static bool inited;

  if (!inited) {
    prop.mName = "MTK Preproc Dynamic ApuDc";
    bool usebayer010 = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.dynaapudc.usebayer010", 0);
    bool usebayer012 = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.dynaapudc.usebayer012", 0);
    bool usebayer10unpack = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.dynaapudc.usebayer010unpack", 0);
    bool usebayer12unpack = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.dynaapudc.usebayer012unpack", 0);
    bool isInplace = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.dynaapudc.isInplace", 1);

    // prop.mSensorMode = static_cast<MINT32>(MTK_HALCORE_SENSOR_MODE_VIDEO);
    prop.mSensorMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.preproc.dynaapudc.sensormode", -1);

    if (usebayer010)
      prop.mImgFormat = eImgFmt_BAYER10;
    else if (usebayer012)
      prop.mImgFormat = eImgFmt_BAYER12;
    else if (usebayer10unpack)
      prop.mImgFormat = eImgFmt_BAYER10_UNPAK;
    else if (usebayer12unpack)
      prop.mImgFormat = eImgFmt_BAYER12_UNPAK;
    else
      prop.mImgFormat = eImgFmt_BAYER10;
    prop.mInPlace = isInplace;

    prop.mPluginType = ePreprocType_PostData;
    prop.mAPUDirCouple = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.dynaapudc.mAPUDirCouple", 0);
    prop.mBufferPoolSize = 8;
    prop.mOutBufNoCache = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.dynaapudc.outBufNoCache", 0);

    prop.mFullProcRaw = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.dynaapudc.fullProcRaw", 0);

    MY_LOGD("Preproc_DynaApuDc property: mSensorMode: %d, mImgFormat: %d, "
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

bool Preproc_DynaApuDc::negotiate(Selection& sel) {
  bool ret = true;

  if (sel.mSelStage == eSelStage_CFG) {
    ret = getConfigSetting(sel);
  } else if (sel.mSelStage == eSelStage_P1) {
    ret = getP1RunTimeSetting(sel);
  }

  return ret;
}

bool Preproc_DynaApuDc::getConfigSetting(Selection& sel) {
  sel.mCfgRun = NSCam::Utils::Properties::property_get_bool(
                              "vendor.debug.preproc.dynaapudc.cfgRun", 0);
  sel.mIBufferRaw.setRequired(MTRUE);
  sel.mOBufferRaw.setRequired(MTRUE);

  sel.mIMetadataApp.setRequired(MTRUE);
  sel.mIMetadataHal.setRequired(MTRUE);
  sel.mOMetadataApp.setRequired(MTRUE);
  return true;
}

bool Preproc_DynaApuDc::getP1RunTimeSetting(Selection& sel) {
  (void)sel;
  auto prop = property();
  sel.mRun = !(NSCam::Utils::Properties::property_get_bool(
                                     "vendor.debug.dynaapudc.bypassPlugin", 0));

  sel.mDoAPUDirCouple = prop.mAPUDirCouple;

  return true;
}

void Preproc_DynaApuDc::init() {
  MY_LOGI("init Preproc plugin");
}

void Preproc_DynaApuDc::uninit() {
  MY_LOGI("uninit Preproc plugin");
  auto prop = property();
  if (mProcessApuDcInit.valid()) {
    mProcessApuDcInit.get();
  }
  mAPUAlgoInit = false;
  if (mAPUToken != -1 && prop.mAPUDirCouple) {
    NSCam::NSApuDcUtil::IApuDcUtil::ApuFlush(mAPUToken);
    NSCam::NSApuDcUtil::IApuDcUtil::ApuExit(mAPUToken);
    MY_LOGD("debug: call apuexit with token: %lld", mAPUToken);
    mAPUToken = -1;
  }
}

void Preproc_DynaApuDc::abort(std::vector<RequestPtr>& pRequests) {
  (void)pRequests;
  MY_LOGD("uninit PreprocDynaApuDc plugin");
}

bool Preproc_DynaApuDc::process(RequestPtr pRequest,
                             RequestCallbackPtr pCallback) {
  (void)pCallback;
  bool ret = false;
  mcam::IImageBuffer *in = NULL, *out = NULL;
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

    MY_LOGD("PREPROC_DynaApuDc "
            "in=[%d](%dx%d)(0x%x)=%p out[%d](%dx%d)(0x%x)=%p",
            inPlane, inSize.w, inSize.h, inFmt, in, outPlane, outSize.w,
            outSize.h, outFmt, out);

    MY_LOGD("pRequest->mSensorId: %d, mLastSensorId: %d",
                            pRequest->mSensorId, mLastSensorId);
    if (in && out && prop.mAPUDirCouple) {
      if (checkNeedApuInit(pRequest)) {
        MY_LOGD(
          "debug: mProcessApuDcInit.valid(): %d", mProcessApuDcInit.valid());

        mAPUAlgoInit = false;

        mApuDcInitInput.width = in->getImgSize().w;
        mApuDcInitInput.height = in->getImgSize().h;
        mApuDcInitInput.stride = in->getBufStridesInBytes(0);
        mApuDcInitInput.colorArrange = in->getColorArrangement();
        mApuDcInitInput.self = this;
        mApuDcInitInput.sensorId = pRequest->mSensorId;

        mProcessApuDcInit =
          std::async(std::launch::async, &(apuDcInit), mApuDcInitInput);
        ret = false;
      }
      ret = ret && processAPUDirCouple(in);
      pRequest->mReturnedToken = mAPUToken;
    }

    pRequest->mIBufferRaw->release();
    pRequest->mOBufferRaw->release();
    if (pRequest->mLastOBufferRaw)
      pRequest->mLastOBufferRaw->release();
    if (pRequest->mIMetadataHal)
      pRequest->mIMetadataHal->release();
    if (pRequest->mLastP1OMetadataHal)
      pRequest->mLastP1OMetadataHal->release();
  }

  MY_LOGD("exit PREPROC_DynaApuDc process ret=%s", (ret ? "OK" : "FAILED"));
  return ret;
}

bool Preproc_DynaApuDc::apuDcInit(const ApuDcInitInput input) {
  // The uninit and init action works on a different thread
  if (!input.self)
    return false;

  MY_LOGD("debug: apuDcInit start");
  if (input.self->mAPUToken != -1) {
    MY_LOGD("debug: do drain start");
    NSCam::NSApuDcUtil::IApuDcUtil::ApuWaitUntilDrain(input.self->mAPUToken);
    MY_LOGD("debug: do drain done");
    MY_LOGD("debug: do uninit start");
    NSCam::NSApuDcUtil::IApuDcUtil::ApuExit(input.self->mAPUToken);
    MY_LOGD("debug: do uninit done");
    input.self->mAPUToken = -1;
  }

  MY_LOGD("debug: do init start");
  NSCam::NSApuDcUtil::ImgInfo info;
  info.img_width = input.width;
  info.img_height = input.height;
  info.img_stride = input.stride;
  MY_LOGD("debug: info.img_width: %d, info.img_height: %d, "
          "info.img_stride: %d",
          info.img_width, info.img_height, info.img_stride);
  info.img_fmt = NSCam::NSApuDcUtil::ImgFmt_BAYER12;
  auto colorOrder = input.colorArrange;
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
      "/data/local/tmp/bayer12_4000x3000_stride_6000.dla";
  char w4000h3000s6048dla[] =
      "/data/local/tmp/bayer12_4000x3000_stride_6048.dla";
  char w4096h2304s6144dla[] =
      "/data/local/tmp/bayer12_4096x2304_stride_6144.dla";
  char w4096h3072s6144dla[] =
      "/data/local/tmp/bayer12_4096x3072_stride_6144.dla";
  char w4000h2256s6048dla[] =
      "/data/local/tmp/bayer12_4000x2256_stride_6048.dla";
  char w4624h2604s7008dla[] =
      "/data/local/tmp/bayer12_4624x2604_stride_7008.dla";
  char w4624h3472s7008dla[] =
      "/data/local/tmp/bayer12_4624x3472_stride_7008.dla";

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
  } else if (info.img_width == 4000 && info.img_height == 2256 &&
      info.img_stride == 6048) {
    dlaPtr = w4000h2256s6048dla;
    MY_LOGD("choose w4000h2256s6048dla");
  } else if (info.img_width == 4624 && info.img_height == 2604 &&
      info.img_stride == 7008) {
    dlaPtr = w4624h2604s7008dla;
    MY_LOGD("choose w4624h2604s7008dla");
  } else if (info.img_width == 4624 && info.img_height == 3472 &&
      info.img_stride == 7008) {
    dlaPtr = w4624h3472s7008dla;
    MY_LOGD("choose w4624h3472s7008dla");
  } else {
    dlaPtr = w4000h3000s6048dla;
    MY_LOGD("choose w4000h3000s6048dla");
  }

  // set isp clock
  info.isp_opp = NSCam::Utils::Properties::property_get_int32(
                      "vendor.debug.preproc.dynaapudc.ispclock", info.isp_opp);
  MY_LOGD("isp_opp value: %u", info.isp_opp);

  bool ret = 0 == NSCam::NSApuDcUtil::IApuDcUtil::ApuInit(
                  &(input.self->mAPUToken), info,
                  dlaPtr,
                  1, true, true, true, 2, 2);
  if (!ret) {
    MY_LOGE("APUInit fail");
    return false;
  }

  MY_LOGD("debug: do init done");

  input.self->mAPUAlgoInit = true;
  input.self->mLastSensorId = input.sensorId;

  MY_LOGD("debug: input.sensorId: %d, mLastSensorId: %d",
                                input.sensorId, input.self->mLastSensorId);
  MY_LOGD("debug: do apuDcInit done");
  return true;
}

bool Preproc_DynaApuDc::checkNeedApuInit(RequestPtr pRequest) {
  if ((mLastSensorId == -1 && !mProcessApuDcInit.valid()) ||
      ((mLastSensorId != pRequest->mSensorId) && mAPUAlgoInit)) {
    MY_LOGD("debug: need init");
    return true;
  }

  return false;
}

bool Preproc_DynaApuDc::processAPUDirCouple(const mcam::IImageBuffer* in) {
  if (!mAPUAlgoInit) {
    MY_LOGD("no need processAPUDirCouple");
    return false;
  }
  if (mApuDcInitInput.width != in->getImgSize().w ||
                        mApuDcInitInput.height != in->getImgSize().h) {
    MY_LOGD("image size doesn't match dla model size, no need APUDC");
    return false;
  }
  MY_LOGD("need processAPUDirCouple");
  BufferInfo input;
  input.buffer = reinterpret_cast<void*>(in->getBufVA(0));
  input.length = in->getBufSizeInBytes(0);
  input.fd = in->getFD(0);
  input.offset = 0;

  std::vector<BufferInfo> inputs;
  inputs.push_back(input);

  std::vector<BufferInfo> outputs;
  NSCam::NSApuDcUtil::IApuDcUtil::ApuEnque(mAPUToken,
                                           inputs, outputs,
                                           ApuDoneCB,
                                           nullptr);
  return true;
}

REGISTER_PLUGIN_PROVIDER(Preproc, Preproc_DynaApuDc);
