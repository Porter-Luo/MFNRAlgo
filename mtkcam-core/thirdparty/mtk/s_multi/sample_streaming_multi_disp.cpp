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

#define LOG_TAG "MtkCam/TPI_S_MULTI_DISP"

#include <algorithm>
#include <queue>
#include <vector>

#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "s_tpi_ut/s_tpi_ut.h"

using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::MERROR;
using NSCam::MRect;
using NSCam::MRectF;
using NSCam::MSize;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::Join;
using NSCam::NSPipelinePlugin::JoinPlugin;
using NSCam::NSPipelinePlugin::JoinSensorInfoMap;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::MTK_FEATURE_FB;
using NSCam::NSPipelinePlugin::BufferHandle;
using NSCam::NSPipelinePlugin::eJoinEntry_S_YUV;
using NSCam::NSPipelinePlugin::eJoinEntry_S_YUV_R;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_POP_ALL;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_PUSH;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_PUSH_POP;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_FLUSH;
using NSCam::NSPipelinePlugin::eSelStage_CFG;
using NSCam::EImageFormat;
using NSCam::eImgFmt_UNKNOWN;
using NSCam::eImgFmt_NV21;
#ifdef LOG_TAG
#endif  // LOG_TAG

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define FUNCTION_IN MY_LOGD("%s +", __FUNCTION__)
#define FUNCTION_OUT MY_LOGD("%s -", __FUNCTION__)
CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_TPI_PLUGIN);

namespace Properties = NSCam::Utils::Properties;

class S_MULTI_DISP_Plugin : public TPI_UT_BASE {
 public:
  typedef JoinPlugin::Property Property;
  typedef JoinPlugin::Selection Selection;
  typedef JoinPlugin::Request::Ptr RequestPtr;
  typedef JoinPlugin::RequestCallback::Ptr RequestCallbackPtr;
  typedef JoinPlugin::ConfigParam ConfigParam;

 public:
  S_MULTI_DISP_Plugin();
  ~S_MULTI_DISP_Plugin();
  const Property& property();
  void init();
  void uninit();
  void config(const ConfigParam& param);
  bool negotiate(Selection& sel);
  bool process(RequestPtr pRequest, RequestCallbackPtr);
  void abort(std::vector<RequestPtr>& pRequests);

 private:
  void copy(const mcam::IImageBuffer* in, mcam::IImageBuffer* out);
  void drawMask(mcam::IImageBuffer* buffer,
        float fx, float fy, float fw, float fh);

 private:
  static mcam::IImageBuffer* acquire(const BufferHandle::Ptr& handle);
  static void release(const BufferHandle::Ptr& handle);

 private:
  bool mIsRecordPath = 0;
  bool mInplace = false;
  int mUTOrder = 0;
  int testNumber = 0;
  float mDrawSize = 0;
  int mQueueCount = 0;
  bool mNeedWarp = false;
  bool mIsFirstTPI = false;
  bool mIsLastTPI = false;
};

S_MULTI_DISP_Plugin::S_MULTI_DISP_Plugin() : TPI_UT_BASE(
                                             "S_MULTI_DISP_Plugin") {
  mProp.mInitRun = NSCam::Utils::Properties::property_get_bool(
                      "vendor.debug.tpi.s.multi.disp", mProp.mInitRun);
  mProp.mFeatures = MTK_FEATURE_FB;
  mProp.mImgFormat = NSCam::eImgFmt_NV21;
  mProp.mTPIMode = NSCam::NSPipelinePlugin::POST_TPI;
  mProp.mIsNeedWarp =
      Properties::property_get_bool("vendor.debug.tpi.s.eisq.warp", 0);
  mProp.mWarpWidth = 32;
  mProp.mWarpHeight = 24;
  mProp.mQueueCount = 0;  // Always no queueCount for disp plugin
  MY_LOGI("create S_MULTI_DISP plugin");
}

S_MULTI_DISP_Plugin::~S_MULTI_DISP_Plugin() {
  MY_LOGI("destroy S_MULTI_DISP plugin");
}

const S_MULTI_DISP_Plugin::Property& S_MULTI_DISP_Plugin::property() {
  int newTestNumber = getTestCaseNum();
  if (newTestNumber != testNumber) {
    testNumber = newTestNumber;
    mUTOrder = getPluginOrder();
    MY_LOGD("S_MULTI_DISP Order(%d),Case(%d)",
              mUTOrder, testNumber);
  }
  return mProp;
}

void S_MULTI_DISP_Plugin::init() {
  MY_LOGI("init S_MULTI_DISP plugin");
}

void S_MULTI_DISP_Plugin::uninit() {
  MY_LOGI("uninit S_MULTI_DISP plugin");
}

void S_MULTI_DISP_Plugin::config(const ConfigParam& param) {
  MY_LOGI("config S_MULTI_DISP plugin: fmt=0x%x size=%dx%d stride=%d"
          " isFirst=%d, isLast=%d",
          param.mIBufferMain1.mFormat, param.mIBufferMain1.mSize.w,
          param.mIBufferMain1.mSize.h, param.mIBufferMain1.mStride,
          param.mIsFirstTPI, param.mIsLastTPI);
  // store local variable for syncCache use if neccesary.
  mIsFirstTPI = param.mIsFirstTPI;
  mIsLastTPI = param.mIsLastTPI;
}

void S_MULTI_DISP_Plugin::abort(std::vector<RequestPtr>& pRequests) {
  (void)pRequests;
  MY_LOGD("uninit S_MULTI_DISP plugin");
}

bool S_MULTI_DISP_Plugin::negotiate(Selection& sel) {
  if (sel.mSelStage == eSelStage_CFG) {
    MY_LOGI("max out size(%dx%d)", sel.mCfgInfo.mMaxOutSize.w,
            sel.mCfgInfo.mMaxOutSize.h);
    mIsRecordPath = sel.mIsRecordPath;
    mDrawSize = 0.2;
    mInplace =
        Properties::property_get_bool("vendor.debug.tpi.s.eisq.inplace",
                                                property().mIsNeedWarp);
    sel.mCfgInplace = mInplace;
    sel.mPathHint = NSCam::NSPipelinePlugin::ePath_P;
    sel.mCfgOrder = mUTOrder ? mUTOrder : 20;
    sel.mCfgJoinEntry = eJoinEntry_S_YUV;
    sel.mCfgRun = property().mInitRun;
    mNeedWarp = property().mIsNeedWarp;
    sel.mIBufferMain1.setRequired(MTRUE);
    sel.mIBufferMain1.addAcceptedFormat(eImgFmt_NV21);
    sel.mOBufferMain1.setRequired(MTRUE);
    if (mNeedWarp) {
      sel.mOBufferWarp1.setRequired(MTRUE);
    }
  }
  return true;
}

bool S_MULTI_DISP_Plugin::process(RequestPtr pRequest, RequestCallbackPtr) {
  bool ret = true;
  mcam::IImageBuffer *in = NULL, *out = NULL;
  mcam::IImageBuffer *warp = NULL;
  MY_LOGD("enter S_MULTI_DISP_Plugin No=%d", pRequest->mRequestNo);
  if (pRequest->mIBufferMain1 != NULL &&
      pRequest->mOBufferMain1 != NULL) {
    MSize inSize, outSize;
    unsigned inPlane = 0, outPlane = 0;
    EImageFormat inFmt = eImgFmt_UNKNOWN, outFmt = eImgFmt_UNKNOWN;

    in = pRequest->mIBufferMain1->acquire();
    if (mIsFirstTPI && in) {
      in->syncCache(mcam::eCACHECTRL_INVALID);
    }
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

    if (pRequest->mOBufferWarp1 && in) {
      MSize inSize = in->getImgSize();
      warp = pRequest->mOBufferWarp1->acquire();
      auto& warp_info = pRequest->mOBufferWarp1_Info;
      warp_info.mOSrcImageClip.s = inSize;
      warp_info.mODstImageClip.p.x = 0;
      warp_info.mODstImageClip.p.y = 0;
      warp_info.mODstImageClip.s = inSize;
      genWarpMap(warp, warp_info);
    }

    MY_LOGD(
        "S_MULTI_DISP_Plugin in=[%d](%dx%d)(0x%x)=%p out[%d](%dx%d)(0x%x)=%p",
        inPlane, inSize.w, inSize.h, inFmt, in, outPlane, outSize.w,
        outSize.h, outFmt, out);

    if (in && out) {
      if (mInplace) {
        pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = true;
        pRequest->mOBufferMain1_Info.mOSrcImageID = eJoinImageID_MAIN1;
        // Not support image buffer modification in not 4K scenario,
        // since it will cause both of disp & rec buffer being modified.
        // (Inplace + SharedInput + PostSplitTPIEIS)
        // The drawString functional call below is only for internal testing
      } else {
        copy(in, out);
      }
      drawString(100, 200, "TSET_DISP----", out);
      ret = true;
    }
    if (mIsLastTPI && out) {
      out->syncCache(mcam::eCACHECTRL_FLUSH);
    }
    pRequest->mIBufferMain1->release();
    pRequest->mOBufferMain1->release();
  }
  MY_LOGD("exit S_MULTI_DISP_Plugin ret=%s, mIsRecordPath=%d, mInplace=%d",
          (ret ? "OK" : "FAILED"), mIsRecordPath, mInplace);
  return ret;
}

void S_MULTI_DISP_Plugin::copy(const mcam::IImageBuffer* in,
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
      unsigned stride = std::min(inStride, outStride);
      unsigned height = std::min(inBytes / inStride, outBytes / outStride);
      for (unsigned y = 0; y < height; ++y) {
        memcpy(outPtr + y * outStride, inPtr + y * inStride, stride);
      }
    }
  }
}

void S_MULTI_DISP_Plugin::drawMask(mcam::IImageBuffer* buffer,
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

mcam::IImageBuffer* S_MULTI_DISP_Plugin::acquire(
    const BufferHandle::Ptr& handle) {
  return handle != NULL ? handle->acquire() : NULL;
}

void S_MULTI_DISP_Plugin::release(const BufferHandle::Ptr& handle) {
  return handle != NULL ? handle->release() : void();
}

REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, S_MULTI_DISP_Plugin, MTK_FEATURE_FB);
