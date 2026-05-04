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

#define LOG_TAG "MtkCam/TPI_S_MULTI_RECQ"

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

class S_MULTI_RECQ_Plugin : public TPI_UT_BASE {
 public:
  typedef JoinPlugin::Property Property;
  typedef JoinPlugin::Selection Selection;
  typedef JoinPlugin::Request::Ptr RequestPtr;
  typedef JoinPlugin::RequestCallback::Ptr RequestCallbackPtr;
  typedef JoinPlugin::ConfigParam ConfigParam;

  class QData {
   public:
    BufferHandle::Ptr mInputHandle = NULL;
    mcam::IImageBuffer* mInputBuffer = NULL;

    QData() {}
    QData(const BufferHandle::Ptr& handle,
          mcam::IImageBuffer* buf)
        : mInputHandle(handle),
          mInputBuffer(buf) {}

    MVOID releaseInput() {
      release(mInputHandle);
      mInputBuffer = NULL;
      mInputHandle = NULL;
    }
  };

 public:
  S_MULTI_RECQ_Plugin();
  ~S_MULTI_RECQ_Plugin();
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
  void processRecord(const QData& qData,
                    mcam::IImageBuffer* out,
                    mcam::IImageBuffer* outWarp,
                    JoinImageInfo& outInfo,
                    JoinImageInfo& outWarpInfo);
  void clearQueue();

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
  int mStage1CountDown = 0;  // direct output rec frame with eis algo
  int mStage2CountDown = 0;  // queue rec frame
  bool mNeedWarp = false;
  bool mIsFirstTPI = false;
  bool mIsLastTPI = false;
  std::queue<QData> mQueue;
};

S_MULTI_RECQ_Plugin::S_MULTI_RECQ_Plugin() : TPI_UT_BASE(
                                             "S_MULTI_RECQ_Plugin") {
  mProp.mInitRun = NSCam::Utils::Properties::property_get_bool(
                      "vendor.debug.tpi.s.multi.recq", mProp.mInitRun);
  mProp.mFeatures = MTK_FEATURE_FB;
  mProp.mImgFormat = NSCam::eImgFmt_NV21;
  mProp.mTPIMode = NSCam::NSPipelinePlugin::POST_TPI;
  mProp.mIsNeedWarp =
      Properties::property_get_bool("vendor.debug.tpi.s.eisq.warp", 0);
  mProp.mWarpWidth = 32;
  mProp.mWarpHeight = 24;
  mProp.mQueueCount =
      Properties::property_get_int32(
        "vendor.debug.tpi.s.eisq.qcount", 30);
  MY_LOGI("create S_MULTI_RECQ plugin");
}

S_MULTI_RECQ_Plugin::~S_MULTI_RECQ_Plugin() {
  MY_LOGI("destroy S_MULTI_RECQ plugin");
}

const S_MULTI_RECQ_Plugin::Property& S_MULTI_RECQ_Plugin::property() {
  int newTestNumber = getTestCaseNum();
  if (newTestNumber != testNumber) {
    testNumber = newTestNumber;
    bool forceDisable = NSCam::Utils::Properties::property_get_bool(
                      "vendor.debug.tpi.s.multi.recq.disable", 0);
    if (forceDisable) {
      mProp.mInitRun = 0;
      MY_LOGD("Force disable S_MULTI_RECQ plugin");
    }
    mUTOrder = getPluginOrder();
    MY_LOGD("S_MULTI_RECQ Order(%d),Case(%d)",
              mUTOrder, testNumber);
  }
  return mProp;
}

void S_MULTI_RECQ_Plugin::init() {
  MY_LOGI("init S_MULTI_RECQ plugin");
}

void S_MULTI_RECQ_Plugin::uninit() {
  MY_LOGI("uninit S_MULTI_RECQ plugin");
  clearQueue();
}

void S_MULTI_RECQ_Plugin::config(const ConfigParam& param) {
  MY_LOGI("config S_MULTI_RECQ plugin: fmt=0x%x size=%dx%d stride=%d"
          " isFirst=%d, isLast=%d",
          param.mIBufferMain1.mFormat, param.mIBufferMain1.mSize.w,
          param.mIBufferMain1.mSize.h, param.mIBufferMain1.mStride,
          param.mIsFirstTPI, param.mIsLastTPI);
  // store local variable for syncCache use if neccesary.
  mIsFirstTPI = param.mIsFirstTPI;
  mIsLastTPI = param.mIsLastTPI;
}

void S_MULTI_RECQ_Plugin::abort(std::vector<RequestPtr>& pRequests) {
  (void)pRequests;
  MY_LOGD("uninit S_MULTI_RECQ plugin");
}

bool S_MULTI_RECQ_Plugin::negotiate(Selection& sel) {
  if (sel.mSelStage == eSelStage_CFG) {
    MY_LOGI("max out size(%dx%d)", sel.mCfgInfo.mMaxOutSize.w,
            sel.mCfgInfo.mMaxOutSize.h);
    mIsRecordPath = sel.mIsRecordPath;
    mDrawSize = 0.2;
    mInplace =
        Properties::property_get_bool("vendor.debug.tpi.s.eisq.inplace",
                                                property().mIsNeedWarp);
    sel.mCfgInplace = mInplace;
    sel.mPathHint = NSCam::NSPipelinePlugin::ePath_R;
    sel.mCfgSharedInput =
        Properties::property_get_bool(
          "vendor.debug.tpi.s.multi.recq.shareinput", 1);
          // SharedInput must be 1 in this scenario
    sel.mCfgOrder = mUTOrder ? mUTOrder : 20;
    sel.mCfgJoinEntry = mIsRecordPath ?
                        eJoinEntry_S_YUV_R : eJoinEntry_S_YUV;
    sel.mCfgRun = property().mInitRun;
    mNeedWarp = property().mIsNeedWarp;
    sel.mIBufferMain1.setRequired(MTRUE);
    sel.mIBufferMain1.addAcceptedFormat(eImgFmt_NV21);
    sel.mOBufferMain1.setRequired(MTRUE);
    if (mNeedWarp) {
      sel.mOBufferWarp1.setRequired(MTRUE);
    }
    mQueueCount = property().mQueueCount;
    clearQueue();
    mStage1CountDown = Properties::property_get_int32(
    "vendor.debug.tpi.s.eisq.stage1.countdown", 0);
    mStage2CountDown = mQueueCount;
  }
  return true;
}

bool S_MULTI_RECQ_Plugin::process(RequestPtr pRequest, RequestCallbackPtr) {
  bool ret = true;
  mcam::IImageBuffer *in = NULL, *out = NULL;
  mcam::IImageBuffer *outWarp = NULL;
  MY_LOGD("enter S_MULTI_RECQ_Plugin No=%d, isFlushing=%d",
                                      pRequest->mRequestNo,
                                      pRequest->mIsFlushing);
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

    if (pRequest->mOBufferWarp1) {
      outWarp = pRequest->mOBufferWarp1->acquire();
    }

    MY_LOGD(
        "S_MULTI_RECQ_Plugin in=[%d](%dx%d)(0x%x)=%p out[%d](%dx%d)(0x%x)=%p",
        inPlane, inSize.w, inSize.h, inFmt, in, outPlane, outSize.w,
        outSize.h, outFmt, out);

    // For this queue flow:
    // i.e:
    //   stage1: direct output count(18)
    //   stage2: eis queue count(12)
    //
    //   frame 1~18 will process immediatly (record to video file)
    //   frame 19~30 will be queued (record buffer mark error)
    //   frame 31 start to process frame 19 from queue (record to video file
    //   with timestamp modification)
    //   flush will be triggered by TPINode automatically after stop recording

    if (in && out) {
      // QUEUE Mechanism
      QData newData(pRequest->mIBufferMain1, in);
      if (pRequest->mIsFlushing) {
        MY_LOGD("record flush");
        clearQueue();
        mStage1CountDown = Properties::property_get_int32(
        "vendor.debug.tpi.s.eisq.stage1.countdown", 0);
        mStage2CountDown = mQueueCount;
        // process flushed data in queue giving from TPIEngine
        pRequest->mOQueueCmd = eJoinQueueCmd_FLUSH;
        processRecord(newData, out, outWarp, pRequest->mOBufferMain1_Info,
                                             pRequest->mOBufferWarp1_Info);
        newData.releaseInput();
      } else if (mStage1CountDown > 0) {
        MY_LOGD("Stage 1 countdown %d", mStage1CountDown);
        // Just direct handle recording
        mStage1CountDown--;

        // Start Output record. push current frame and pop immediate
        // ONLY PUSH_POP will send record buffer to encoder
        pRequest->mOQueueCmd = eJoinQueueCmd_PUSH_POP;
        mQueue.push(newData);
        QData qData = mQueue.front();
        mQueue.pop();
        processRecord(qData, out, outWarp, pRequest->mOBufferMain1_Info,
                                           pRequest->mOBufferWarp1_Info);
        qData.releaseInput();
      } else if (mStage2CountDown > 0) {
        MY_LOGD("Stage 2 countdown %d", mStage2CountDown);
        mStage2CountDown--;
        // Just do eis display, start queue
        // ONLY PUSH will mark record buffer as ERROR buffer (skip encoder)
        pRequest->mOQueueCmd = eJoinQueueCmd_PUSH;
        mQueue.push(newData);
      } else {
        MY_LOGD("Stage 3 EIS");
        // Start Output record. The oldest QData need to be pop and release in
        // this frame. ONLY PUSH_POP will send record buffer to encoder
        pRequest->mOQueueCmd = eJoinQueueCmd_PUSH_POP;
        mQueue.push(newData);
        QData qData = mQueue.front();
        mQueue.pop();
        processRecord(qData, out, outWarp, pRequest->mOBufferMain1_Info,
                                           pRequest->mOBufferWarp1_Info);
        qData.releaseInput();
      }
      ret = true;
    }

    if (mIsLastTPI && out) {
      out->syncCache(mcam::eCACHECTRL_FLUSH);
    }
    pRequest->mIBufferMain1->release();
    pRequest->mOBufferMain1->release();
  }
  MY_LOGD("exit S_MULTI_RECQ_Plugin ret=%s, mIsRecordPath=%d, mInplace=%d",
        (ret ? "OK" : "FAILED"), mIsRecordPath, mInplace);
  return ret;
}

void S_MULTI_RECQ_Plugin::processRecord(const QData& qData,
                                        mcam::IImageBuffer* out,
                                        mcam::IImageBuffer* outWarp,
                                        JoinImageInfo& outInfo,
                                        JoinImageInfo& outWarpInfo) {
  mcam::IImageBuffer* in = qData.mInputBuffer;
  MSize inSize, outSize;
  if (in && out) {
    inSize = in->getImgSize();
    outSize = out->getImgSize();
    if (mInplace) {
      outInfo.mOUseSrcImageBuffer = true;
      outInfo.mOSrcImageID = eJoinImageID_MAIN1;
      // Not support image buffer modification in not 4K scenario,
      // since it will cause both of disp & rec buffer being modified
      // (Inplace + SharedInput + PostSplitTPIEIS)
    } else {
      copy(in, out);
      drawMask(out, 0.4, 0.4, mDrawSize, mDrawSize);
      drawString(100, 200, "TSET_RECQ----", out);
    }
    if (outWarp) {
      outWarpInfo.mOSrcImageClip.s = inSize;
      outWarpInfo.mODstImageClip.p.x = 0;
      outWarpInfo.mODstImageClip.p.y = 0;
      outWarpInfo.mODstImageClip.s = inSize;
      genWarpMap(outWarp, outWarpInfo);
    }
  }
  MY_LOGD("record(%dx%d) = in(%dx%d) out=%p in=%p",
          outSize.w, outSize.h, inSize.w, inSize.h, out, in);
}

void S_MULTI_RECQ_Plugin::clearQueue() {
  while (!mQueue.empty()) {
    QData data = mQueue.front();
    data.releaseInput();
    mQueue.pop();
  }
}

void S_MULTI_RECQ_Plugin::copy(const mcam::IImageBuffer* in,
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

void S_MULTI_RECQ_Plugin::drawMask(mcam::IImageBuffer* buffer,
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

mcam::IImageBuffer* S_MULTI_RECQ_Plugin::acquire(
    const BufferHandle::Ptr& handle) {
  return handle != NULL ? handle->acquire() : NULL;
}

void S_MULTI_RECQ_Plugin::release(const BufferHandle::Ptr& handle) {
  return handle != NULL ? handle->release() : void();
}

REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, S_MULTI_RECQ_Plugin, MTK_FEATURE_FB);
