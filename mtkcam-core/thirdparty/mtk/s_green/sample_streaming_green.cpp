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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#define LOG_TAG "MtkCam/TPI_S_Green"

#include <algorithm>
#include <vector>

#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "s_tpi_ut/s_tpi_ut.h"
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::Join;
using NSCam::NSPipelinePlugin::JoinPlugin;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::eJoinEntry_S_YUV;
using NSCam::NSPipelinePlugin::eJoinEntry_S_YUV_R;
using NSCam::NSPipelinePlugin::eJoinImageID_MAIN1;
using NSCam::NSPipelinePlugin::eSelStage_CFG;
using NSCam::NSPipelinePlugin::eSelStage_P1;
using NSCam::NSPipelinePlugin::eSelStage_P2;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::Join;
using NSCam::NSPipelinePlugin::JoinPlugin;
using NSCam::NSPipelinePlugin::JoinSensorInfoMap;
using NSCam::NSPipelinePlugin::MTK_FEATURE_FB;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::EImageFormat;
using NSCam::eImgFmt_NV12;
using NSCam::eImgFmt_NV21;
using NSCam::eImgFmt_UNKNOWN;
using NSCam::eImgFmt_YV12;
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

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_TPI_PLUGIN);

class S_GREEN_Plugin : public TPI_UT_BASE {
 public:
  typedef JoinPlugin::Property Property;
  typedef JoinPlugin::Selection Selection;
  typedef JoinPlugin::Request::Ptr RequestPtr;
  typedef JoinPlugin::RequestCallback::Ptr RequestCallbackPtr;
  typedef JoinPlugin::ConfigParam ConfigParam;

 public:
  S_GREEN_Plugin();
  ~S_GREEN_Plugin();
  const Property& property();
  void set(MINT32 openID1, MINT32 openID2);
  void init();
  void uninit();
  void config(const ConfigParam& param);
  bool negotiate(Selection& sel);
  bool process(RequestPtr pRequest, RequestCallbackPtr pCallback);
  void abort(std::vector<RequestPtr>& pRequests);

 private:
  bool getConfigSetting(Selection& sel);
  bool getP1Setting(Selection& sel);
  bool getP2Setting(Selection& sel);
  bool checkConfig(const mcam::IImageBuffer* in,
            const mcam::IImageBuffer* out) const;
  bool matchFormat(EImageFormat fmt) const;
  void copy(const mcam::IImageBuffer* in, mcam::IImageBuffer* out);
  void drawMask(mcam::IImageBuffer* buffer,
        float fx, float fy, float fw, float fh);

 private:
  bool mDisponly = false;
  bool mInplace = false;
  int mOpenID1 = 0;
  int mOpenID2 = 0;
  int mPathHint = 0;
  int mUTOrder = 0;
  bool mIsFirstTPI = false;
  bool mIsLastTPI = false;
  bool mIsRecordPath = 0;
  bool mUseNV21 = false;
  bool mUseNV12 = false;
  bool mUseYV12 = false;
  bool mUseSize = false;
  MSize mSize;
  float mDrawSize = 0;
};

S_GREEN_Plugin::S_GREEN_Plugin() :  TPI_UT_BASE("S_GREEN_Plugin") {
  mProp.mFeatures = MTK_FEATURE_FB;
  mProp.mInitRun = NSCam::Utils::Properties::property_get_bool(
                      "vendor.debug.tpi.s.green", mProp.mInitRun);
  mProp.mIsNeedWarp = NSCam::Utils::Properties::property_get_bool(
                      "vendor.debug.tpi.s.green.warp", 0);
  if (mProp.mIsNeedWarp) {
    mProp.mWarpWidth = 32;
    mProp.mWarpHeight = 24;
  }
  MY_LOGI("create S_GREEN plugin");
}

S_GREEN_Plugin::~S_GREEN_Plugin() {
  MY_LOGI("destroy  S_GREEN plugin");
}

void S_GREEN_Plugin::set(MINT32 openID1, MINT32 openID2) {
  MY_LOGD("set openID1:%d openID2:%d", openID1, openID2);
  mOpenID1 = openID1;
  mOpenID2 = openID2;
}

const S_GREEN_Plugin::Property& S_GREEN_Plugin::property() {
  return mProp;
}

bool S_GREEN_Plugin::negotiate(Selection& sel) {
  bool ret = true;

  if (sel.mSelStage == eSelStage_CFG) {
    ret = getConfigSetting(sel);
  } else if (sel.mSelStage == eSelStage_P1) {
    ret = getP1Setting(sel);
  } else if (sel.mSelStage == eSelStage_P2) {
    ret = getP2Setting(sel);
  }

  return ret;
}

bool S_GREEN_Plugin::getConfigSetting(Selection& sel) {
  // 0 for preview / default, 1 for record, 2 for both
  mPathHint = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.tpi.s.green.hint", 0);
  mDisponly = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.tpi.s.green.disponly", 0);
  mInplace = mDisponly || NSCam::Utils::Properties::property_get_bool(
                              "vendor.debug.tpi.s.green.inplace", 0);
  mUseNV21 = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.tpi.s.green.nv21", 0);
  mUseNV12 = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.tpi.s.green.nv12", 0);
  mUseYV12 = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.tpi.s.green.yv12", 0);
  mUseSize = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.tpi.s.green.size", 0);

  mSize = MSize(640, 480);
  mIsRecordPath = sel.mIsRecordPath;
  mDrawSize = mIsRecordPath? 0.3 : 0.2;

  sel.mPathHint = mPathHint;
  sel.mCfgOrder = mUTOrder ? mUTOrder : 5;
  sel.mCfgJoinEntry = mIsRecordPath ?
                      eJoinEntry_S_YUV_R : eJoinEntry_S_YUV;
  sel.mCfgInplace = mInplace;
  sel.mCfgEnableFD = MTRUE;
  // Record path must run
  sel.mCfgRun = property().mInitRun;
  sel.mIBufferMain1.setRequired(MTRUE);
  if (mUseNV21)
    sel.mIBufferMain1.addAcceptedFormat(eImgFmt_NV21);
  if (mUseNV12)
    sel.mIBufferMain1.addAcceptedFormat(eImgFmt_NV12);
  if (mUseYV12)
    sel.mIBufferMain1.addAcceptedFormat(eImgFmt_YV12);
  if (mUseSize)
    sel.mIBufferMain1.setSpecifiedSize(mSize);
  sel.mOBufferMain1.setRequired(MTRUE);
  // sel.mIBufferMain1.addAcceptedFormat(eImgFmt_NV21);

  if (property().mIsNeedWarp) {
    sel.mOBufferWarp1.setRequired(MTRUE);
  }
  IMetadata* meta = sel.mIMetadataApp.getControl().get();
  MY_LOGD("sessionMeta=%p", meta);

  return true;
}

bool S_GREEN_Plugin::getP1Setting(Selection& sel) {
  (void)sel;
  return true;
}

bool S_GREEN_Plugin::getP2Setting(Selection& sel) {
  IMetadata* meta = sel.mIMetadataApp.getControl().get();
  sel.mP2Run = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.tpi.s.green.run", 1);
  MY_LOGD("mP2Run=%d meta=%p", sel.mP2Run, meta);
  return true;
}

void S_GREEN_Plugin::init() {
  MY_LOGI("init S_GREEN plugin");
}

void S_GREEN_Plugin::config(const ConfigParam& param) {
  MY_LOGI("config S_GREEN plugin: fmt=0x%x size=%dx%d stride=%d"
          " isFirst=%d, isLast=%d",
          param.mIBufferMain1.mFormat, param.mIBufferMain1.mSize.w,
          param.mIBufferMain1.mSize.h, param.mIBufferMain1.mStride,
          param.mIsFirstTPI, param.mIsLastTPI);
  // store local variable for syncCache use if neccesary.
  mIsFirstTPI = param.mIsFirstTPI;
  mIsLastTPI = param.mIsLastTPI;
}

void S_GREEN_Plugin::uninit() {
  MY_LOGI("uninit S_GREEN plugin");
}

void S_GREEN_Plugin::abort(std::vector<RequestPtr>& pRequests) {
  (void)pRequests;
  MY_LOGD("uninit S_GREEN plugin");
}

bool S_GREEN_Plugin::process(RequestPtr pRequest,
                             RequestCallbackPtr pCallback) {
  (void)pCallback;
  bool ret = false;
  MBOOL needRun = MFALSE;
  mcam::IImageBuffer *in = NULL, *out = NULL;
  mcam::IImageBuffer *warp = NULL;
  needRun = MTRUE;
  MY_LOGD("enter GREEN_PLUGIN needRun=%d", needRun);

  if (needRun && pRequest->mIBufferMain1 != NULL &&
      pRequest->mOBufferMain1 != NULL) {
    MSize inSize, outSize;
    unsigned inPlane = 0, outPlane = 0;
    EImageFormat inFmt = eImgFmt_UNKNOWN, outFmt = eImgFmt_UNKNOWN;

    in = pRequest->mIBufferMain1->acquire();
    out = pRequest->mOBufferMain1->acquire();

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
    // Identical warping process(in==out)
    if (pRequest->mOBufferWarp1 && in) {
      MY_LOGD("GREEN_PLUGIN: Process warp1.");
      MSize inSize = in->getImgSize();
      warp = pRequest->mOBufferWarp1->acquire();
      auto& warp_info = pRequest->mOBufferWarp1_Info;
      warp_info.mOSrcImageClip.s = inSize;
      warp_info.mODstImageClip.p.x = 0;
      warp_info.mODstImageClip.p.y = 0;
      warp_info.mODstImageClip.s = inSize;
      genWarpMap(warp, warp_info);
    }

    bool check = checkConfig(in, out);
    MY_LOGD(
        "GREEN_PLUGIN check=%d in=[%d](%dx%d)(0x%x)=%p out[%d](%dx%d)(0x%x)=%p",
        check, inPlane, inSize.w, inSize.h, inFmt, in, outPlane, outSize.w,
        outSize.h, outFmt, out);

    if (check && in && out) {
      if (!mInplace) {
        copy(in, out);
      }
      drawMask(out, 0.4, 0.4, mDrawSize, mDrawSize);

      // simulate delay 10 ms
      usleep(10000);
      ret = true;
    }
    if (mIsLastTPI && out) {
      MY_LOGD("Final plugin calls syncCache flush");
      out->syncCache(mcam::eCACHECTRL_FLUSH);
    }
    pRequest->mIBufferMain1->release();
    pRequest->mOBufferMain1->release();
  }

  MY_LOGD("exit GREEN_PLUGIN ret=%s", (ret ? "OK" : "FAILED"));
  return ret;
}

bool S_GREEN_Plugin::checkConfig(const mcam::IImageBuffer* in,
                                 const mcam::IImageBuffer* out) const {
  bool ret = false;
  if (in && out) {
    ret = true;
    MSize inSize = in->getImgSize();
    MSize outSize = out->getImgSize();
    EImageFormat inFmt = (EImageFormat)in->getImgFormat();
    EImageFormat outFmt = (EImageFormat)out->getImgFormat();
    if ((inFmt != outFmt) || !matchFormat(inFmt)) {
      MY_LOGW(
          "GREEN_PLUGIN: fmt not match: useNV21(0x%x)=%d useNV12(0x%x)=%d "
          "useYV12(0x%x)=%d inFmt(0x%x) outFmt(0x%x)",
          eImgFmt_NV21, mUseNV21, eImgFmt_NV12, mUseNV12, eImgFmt_YV12,
          mUseYV12, inFmt, outFmt);
      ret = false;
    }
    if (inSize != outSize || (mUseSize && inSize != mSize)) {
      MY_LOGW(
          "GREEN_PLUGIN: size not match: useSize(%dx%d)=%d inSize=(%dx%d) "
          "outSize=(%dx%d)",
          mSize.w, mSize.h, mUseSize, inSize.w, inSize.h, outSize.w, outSize.h);
      ret = false;
    }
  }
  return ret;
}

bool S_GREEN_Plugin::matchFormat(EImageFormat fmt) const {
  if (mUseNV21 || mUseNV12 || mUseYV12) {
    return (mUseNV21 && fmt == eImgFmt_NV21) ||
           (mUseNV12 && fmt == eImgFmt_NV12) ||
           (mUseYV12 && fmt == eImgFmt_YV12);
  }
  return true;
}

void S_GREEN_Plugin::copy(const mcam::IImageBuffer* in,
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

void S_GREEN_Plugin::drawMask(mcam::IImageBuffer* buffer,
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


REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, S_GREEN_Plugin, MTK_FEATURE_FB);
