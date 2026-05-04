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

#define LOG_TAG "MtkCam/TPI_S_AUTO_SWITCH"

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
using NSCam::NSPipelinePlugin::BufferHandle;
using NSCam::NSPipelinePlugin::eJoinEntry_S_DIV_2;
using NSCam::NSPipelinePlugin::eJoinEntry_S_YUV;
using NSCam::NSPipelinePlugin::eJoinImageID_MAIN1;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_POP_ALL;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_PUSH;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_PUSH_POP;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_FLUSH;
using NSCam::NSPipelinePlugin::eSelStage_CFG;
using NSCam::NSPipelinePlugin::eSelStage_P1;
using NSCam::NSPipelinePlugin::eSelStage_P2;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::Join;
using NSCam::NSPipelinePlugin::JoinImageInfo;
using NSCam::NSPipelinePlugin::JoinPlugin;
using NSCam::NSPipelinePlugin::JoinSensorInfoMap;
using NSCam::NSPipelinePlugin::MetadataHandle;
using NSCam::NSPipelinePlugin::MTK_FEATURE_EIS;
using NSCam::NSPipelinePlugin::MTK_FEATURE_FB;
using NSCam::NSPipelinePlugin::MTK_FEATURE_UT_EXAMPLE;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::PRE_TPI;
using NSCam::NSPipelinePlugin::POST_TPI;
using NSCam::NSPipelinePlugin::MTK_STREAM_F0;
using NSCam::NSPipelinePlugin::MTK_STREAM_F1;
#ifdef LOG_TAG
#endif  // LOG_TAG

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define FUNCTION_IN MY_LOGD("%s +", __FUNCTION__)
#define FUNCTION_OUT MY_LOGD("%s -", __FUNCTION__)

#define VR_WIDTH_8K 7680
#define VR_HEIGHT_8K 4320
#define UHD_VR_WIDTH 3840
#define UHD_VR_HEIGHT 2160

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_TPI_PLUGIN);

using NSCam::EImageFormat;
using NSCam::eImgFmt_NV12;
using NSCam::eImgFmt_NV21;
using NSCam::eImgFmt_UNKNOWN;
using NSCam::eImgFmt_YUY2;
using NSCam::eImgFmt_YV12;
namespace Properties = NSCam::Utils::Properties;

class S_AUTO_SWITCH_Plugin : public TPI_UT_BASE {
 public:
  typedef JoinPlugin::Property Property;
  typedef JoinPlugin::Selection Selection;
  typedef JoinPlugin::Request::Ptr RequestPtr;
  typedef JoinPlugin::RequestCallback::Ptr RequestCallbackPtr;

  class QData {
   public:
    BufferHandle::Ptr mInputHandle = NULL;
    mcam::IImageBuffer* mInputBuffer = NULL;
    MRectF mInputCrop;
    MRectF mTargetCrop;
    bool mChangeRoi = false;

    QData() {}
    QData(const BufferHandle::Ptr& handle,
          mcam::IImageBuffer* buf,
          const MRectF& inputCrop,
          const MRectF& targetCrop,
          bool changeRoi)
        : mInputHandle(handle),
          mInputBuffer(buf),
          mInputCrop(inputCrop),
          mTargetCrop(targetCrop),
          mChangeRoi(changeRoi) {}

    MVOID releaseInput() {
      release(mInputHandle);
      mInputBuffer = NULL;
      mInputHandle = NULL;
    }
  };

 public:
  S_AUTO_SWITCH_Plugin();
  ~S_AUTO_SWITCH_Plugin();
  const Property& property();
  void set(MINT32 openID1, MINT32 openID2);
  void init();
  void uninit();
  void config(const ConfigParam& param);
  void sessionConfig(const SessionParam& param);
  bool negotiate(Selection& sel);
  bool process(RequestPtr pRequest, RequestCallbackPtr pCallback);
  void abort(std::vector<RequestPtr>& pRequests);

 private:
  bool getPreTPIConfigSetting(Selection& sel);
  bool getPostTPIConfigSetting(Selection& sel);
  bool processPreTPI(RequestPtr pRequest, RequestCallbackPtr pCallback);
  bool processPostTPI(RequestPtr pRequest, RequestCallbackPtr pCallback);
  bool checkConfig(const mcam::IImageBuffer* in) const;
  bool matchFormat(EImageFormat fmt) const;
  void copy(const mcam::IImageBuffer* in, mcam::IImageBuffer* out);
  void copyCrop(const mcam::IImageBuffer* in,
                mcam::IImageBuffer* out, const MRect& crop);
  void drawMask(mcam::IImageBuffer* buffer,
                float fx,
                float fy,
                float fw,
                float fh,
                unsigned char mask);
  void drawStringOnBuffer(mcam::IImageBuffer* buf,
                          int requestNo,
                          int masterId,
                          MSize in1Size,
                          MSize in2Size);
  void processDisplay(const QData& newData,
                      mcam::IImageBuffer* disp,
                      JoinImageInfo& outDispInfo);
  void processRecord(const QData& qData,
                     mcam::IImageBuffer* rec,
                     mcam::IImageBuffer* recWarp,
                     JoinImageInfo& outRecInfo,
                     JoinImageInfo& outRecWarpInfo);
  void moveDstRoi(const QData& inData, JoinImageInfo& outInfo);
  void printLog(const QData& data,
                mcam::IImageBuffer* out,
                const MRectF& outCrop,
                const char* str);
  void clearQueue();

 private:
  static mcam::IImageBuffer* acquire(const BufferHandle::Ptr& handle);
  static void release(const BufferHandle::Ptr& handle);
  static IMetadata* acquire(const MetadataHandle::Ptr& handle);
  static void release(const MetadataHandle::Ptr& handle);

 private:
  bool mEISPreview = false;
  bool mInplace = false;
  int mMargin = 0;
  int mQueueCount = 0;
  int mStage1CountDown = 0;  // direct output rec frame with eis algo
  int mStage2CountDown = 0;  // queue rec frame
  int mUTOrder = 0;  // for ut only
  int testNumber = 0;
  int mOpenID1 = 0;
  int mOpenID2 = 0;
  unsigned mTPIMode = NSCam::NSPipelinePlugin::POST_TPI;
  float mShrinkRatio = 0.0f;
  bool mUseNV21 = false;
  bool mUseNV12 = false;
  bool mUseYV12 = false;
  bool mUseYUY2 = false;
  bool mNeedWarp = false;
  bool mIsFirstTPI = false;
  bool mIsLastTPI = false;
  bool onlyF1Flag = false;
  std::queue<QData> mQueue;
};

S_AUTO_SWITCH_Plugin::S_AUTO_SWITCH_Plugin() : TPI_UT_BASE(
                                            "S_AUTO_SWITCH_Plugin") {
  mProp.mFeatures = MTK_FEATURE_EIS;
  // mTPIMode & mQueueCount will be assigned in sessionConfig
  mProp.mTPIMode = NSCam::NSPipelinePlugin::POST_TPI;
  mProp.mInitRun = NSCam::Utils::Properties::property_get_bool(
                  "vendor.debug.tpi.s.auto.switch", mProp.mInitRun);
  mProp.mIsNeedWarp =
      Properties::property_get_bool("vendor.debug.tpi.s.eisq.warp", 1);
  mProp.mWarpWidth = 32;
  mProp.mWarpHeight = 24;
  mProp.mQueueCount =
      Properties::property_get_int32("vendor.debug.tpi.s.eisq.qcount", 20);
  mProp.mMargin =
      Properties::property_get_int32("vendor.debug.tpi.s.eisq.margin", 0);
  mProp.mImgFormat = NSCam::eImgFmt_NV21;
  MY_LOGI("create S_AUTO_SWITCH plugin");
}

S_AUTO_SWITCH_Plugin::~S_AUTO_SWITCH_Plugin() {
  MY_LOGI("destroy S_AUTO_SWITCH plugin");
}

void S_AUTO_SWITCH_Plugin::set(MINT32 openID1, MINT32 openID2) {
  MY_LOGD("set openID1:%d openID2:%d", openID1, openID2);
  mOpenID1 = openID1;
  mOpenID2 = openID2;
}

void S_AUTO_SWITCH_Plugin::sessionConfig(const SessionParam& param) {
  TPI_UT_BASE::sessionConfig(param);
  if ((param.recStreamSize.w >= UHD_VR_WIDTH
      || param.recStreamSize.h >= UHD_VR_HEIGHT) &&
      param.reqFps == 60) {
    // 4K60: PreTPI prop setting
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    mProp.mQueueCount = 0;
    mProp.mIsAccessImg = MTRUE;
    mProp.mIsNeedScale = MTRUE;
    mProp.mTPIMode = NSCam::NSPipelinePlugin::PRE_TPI;
    onlyF1Flag = NSCam::Utils::Properties::
                      property_get_int32("vendor.debug.ptpi.s.f1.flag", 1);
    if (onlyF1Flag) {
      mProp.mStreamSet = MTK_STREAM_F1;
    } else {
      mProp.mStreamSet = MTK_STREAM_F0;
    }
  } else {
    // Others: PostTPI prop setting
    mProp.mFeatures = MTK_FEATURE_EIS;
    mProp.mQueueCount = 20;
    mProp.mTPIMode = NSCam::NSPipelinePlugin::POST_TPI;
  }
  MY_LOGD("S_AUTO_SWITCH recStreamSize.w(%d), recStreamSize.h(%d), reqFps(%u), "
          "TPIMode(%d), mQueueCount(%d)",
          param.recStreamSize.w, param.recStreamSize.h, param.reqFps,
          mProp.mTPIMode, mProp.mQueueCount);
}

const S_AUTO_SWITCH_Plugin::Property& S_AUTO_SWITCH_Plugin::property() {
  // UT case to change prop
  int newTestNumber = getTestCaseNum();
  if (newTestNumber != testNumber) {
    testNumber = newTestNumber;
    mUTOrder = getPluginOrder();
    MY_LOGD("S_AUTO_SWITCH Order(%d),Case(%d),isWarp(%d)",
              mUTOrder, testNumber, mProp.mIsNeedWarp);
  }
  return mProp;
}

bool S_AUTO_SWITCH_Plugin::negotiate(Selection& sel) {
  bool ret = true;
  mTPIMode = property().mTPIMode;
  if (sel.mSelStage == eSelStage_CFG) {
    if (mTPIMode == NSCam::NSPipelinePlugin::PRE_TPI) {
      ret = getPreTPIConfigSetting(sel);
    } else if (mTPIMode == NSCam::NSPipelinePlugin::POST_TPI) {
      ret = getPostTPIConfigSetting(sel);
    } else {
      MY_LOGE("Unknown TPIMode(%d), use PostTPI setting",
              mTPIMode);
      ret = getPostTPIConfigSetting(sel);
    }
  }
  return ret;
}

bool S_AUTO_SWITCH_Plugin::getPreTPIConfigSetting(Selection& sel) {
    sel.mCfgOrder = getPluginOrder();
    sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
    sel.mCfgRun = property().mInitRun;

    sel.mIBufferMain1.setRequired(MTRUE);
    sel.mIBufferScale1.setRequired(MTRUE);
    sel.mIBufferMain2.setRequired(MTRUE);
    sel.mIBufferScale2.setRequired(MTRUE);
    sel.mOBufferMain1.setRequired(MTRUE);
    sel.mOBufferWarp1.setRequired(MTRUE);
  return true;
}

bool S_AUTO_SWITCH_Plugin::getPostTPIConfigSetting(Selection& sel) {
  MY_LOGI("max out size(%dx%d)", sel.mCfgInfo.mMaxOutSize.w,
          sel.mCfgInfo.mMaxOutSize.h);
  mEISPreview =
      Properties::property_get_bool("vendor.debug.tpi.s.eisq.preview", 0);
  mMargin = property().mMargin;
  mQueueCount = property().mQueueCount;
  mShrinkRatio = 1.0f / (1.0f + (static_cast<float>(mMargin) /
                                 100.0f));  // out * (1 + margin) = input
  mUseNV21 = Properties::property_get_bool("vendor.debug.tpi.s.eisq.nv21", 0);
  mUseNV12 = Properties::property_get_bool("vendor.debug.tpi.s.eisq.nv12", 0);
  mUseYV12 = Properties::property_get_bool("vendor.debug.tpi.s.eisq.yv12", 0);
  mUseYUY2 = Properties::property_get_bool("vendor.debug.tpi.s.eisq.yuy2", 0);
  mInplace =
      Properties::property_get_bool("vendor.debug.tpi.s.eisq.inplace",
                                              property().mIsNeedWarp);
  sel.mCfgSharedInput =
      Properties::property_get_bool("vendor.debug.tpi.s.eisq.shareinput", 0);
  sel.mCfgOrder = mUTOrder ? mUTOrder : 20;
  sel.mCfgInplace = mInplace;
  sel.mCfgJoinEntry = eJoinEntry_S_DIV_2;

  // sel.mCfgEnableFD = MTRUE;
  sel.mCfgRun = property().mInitRun;

  mNeedWarp = property().mIsNeedWarp;
  sel.mIBufferMain1.setRequired(MTRUE);
  if (mUseNV21)
    sel.mIBufferMain1.addAcceptedFormat(eImgFmt_NV21);
  if (mUseNV12)
    sel.mIBufferMain1.addAcceptedFormat(eImgFmt_NV12);
  if (mUseYV12)
    sel.mIBufferMain1.addAcceptedFormat(eImgFmt_YV12);
  if (mUseYUY2)
    sel.mIBufferMain1.addAcceptedFormat(eImgFmt_YUY2);
  sel.mOBufferRecord.setRequired(MTRUE);

  if (mEISPreview) {
    sel.mOBufferDisplay.setRequired(MTRUE);
  }
  if (mNeedWarp) {
    sel.mOBufferWarpP.setRequired(MTRUE);
    sel.mOBufferWarpR.setRequired(MTRUE);
  }
  IMetadata* meta = sel.mIMetadataApp.getControl().get();
  MY_LOGD("sessionMeta=%p", meta);

  return true;
}

bool S_AUTO_SWITCH_Plugin::checkConfig(const mcam::IImageBuffer* in) const {
  bool ret = false;
  if (in) {
    ret = true;
    EImageFormat inFmt = (EImageFormat)in->getImgFormat();
    if (!matchFormat(inFmt)) {
      MY_LOGW(
          "S_AUTO_SWITCH_Plugin: fmt not match: useNV21(0x%x)=%d"
          " useNV12(0x%x)=%d useYV12(0x%x)=%d useYUY2(0x%x)=%d inFmt(0x%x)",
          eImgFmt_NV21, mUseNV21, eImgFmt_NV12, mUseNV12, eImgFmt_YV12,
          mUseYV12, eImgFmt_YUY2, mUseYUY2, inFmt);
      ret = false;
    }
  }
  return ret;
}

bool S_AUTO_SWITCH_Plugin::matchFormat(EImageFormat fmt) const {
  if (mUseNV21 || mUseNV12 || mUseYV12 || mUseYUY2) {
    return (mUseNV21 && fmt == eImgFmt_NV21) ||
           (mUseNV12 && fmt == eImgFmt_NV12) ||
           (mUseYV12 && fmt == eImgFmt_YV12) ||
           (mUseYUY2 && fmt == eImgFmt_YUY2);
  }
  return true;
}

void S_AUTO_SWITCH_Plugin::init() {
  MY_LOGI("init S_AUTO_SWITCH plugin");
}

void S_AUTO_SWITCH_Plugin::uninit() {
  MY_LOGI("uninit S_AUTO_SWITCH plugin, clear queue");
  clearQueue();
}

void S_AUTO_SWITCH_Plugin::config(const ConfigParam& param) {
  MY_LOGI("config S_AUTO_SWITCH plugin: fmt=0x%x size=%dx%d stride=%d"
          " isFirst=%d, isLast=%d",
          param.mIBufferMain1.mFormat, param.mIBufferMain1.mSize.w,
          param.mIBufferMain1.mSize.h, param.mIBufferMain1.mStride,
          param.mIsFirstTPI, param.mIsLastTPI);
  // store local variable for syncCache use if neccesary.
  mIsFirstTPI = param.mIsFirstTPI;
  mIsLastTPI = param.mIsLastTPI;
}

void S_AUTO_SWITCH_Plugin::abort(std::vector<RequestPtr>& pRequests) {
  (void)pRequests;
  MY_LOGD("uninit S_AUTO_SWITCH plugin");
}

bool S_AUTO_SWITCH_Plugin::process(RequestPtr pRequest,
                                RequestCallbackPtr pCallback) {
  bool ret = false;
  if (mTPIMode == NSCam::NSPipelinePlugin::PRE_TPI) {
    ret = processPreTPI(pRequest, pCallback);
  } else if (mTPIMode == NSCam::NSPipelinePlugin::POST_TPI) {
    ret = processPostTPI(pRequest, pCallback);
  }
  return ret;
}

bool S_AUTO_SWITCH_Plugin::processPreTPI(RequestPtr pRequest,
                                RequestCallbackPtr pCallback) {
  (void)pCallback;
  bool ret = true;
  int master = pRequest->mMasterID;
  MSize masterSize, in1Size, in2Size;
  mcam::IImageBuffer *in, *in1, *in2, *out, *scaleBuf;

  in = in1 = in2 = out = scaleBuf = nullptr;
  if (pRequest->mIBufferMain1) {
    in1 = pRequest->mIBufferMain1->acquire();
    in1Size = in1->getImgSize();
    auto& roi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
    auto& roi2 = pRequest->mIBufferMain1_Info.mISrcZoomROI2;
    MY_LOGD("IN1 size (%d,%d) roi(%f,%f)@(%f,%f) roi2(%f,%f)@(%f,%f)",
            in1Size.w, in1Size.h, roi.s.w, roi.s.h, roi.p.x, roi.p.y,
            roi2.s.w, roi2.s.h, roi2.p.x, roi2.p.y);
  }
  if (pRequest->mIBufferMain2) {
    in2 = pRequest->mIBufferMain2->acquire();
    in2Size = in2->getImgSize();
    auto& roi = pRequest->mIBufferMain2_Info.mISrcZoomROI;
    auto& roi2 = pRequest->mIBufferMain2_Info.mISrcZoomROI2;
    MY_LOGD("IN2 size (%d,%d) roi(%f,%f)@(%f,%f) roi2(%f,%f)@(%f,%f)",
            in2Size.w, in2Size.h, roi.s.w, roi.s.h, roi.p.x, roi.p.y,
            roi2.s.w, roi2.s.h, roi2.p.x, roi2.p.y);
  }

  // find master sensor & master size
  JoinImageID srcImageID = eJoinImageID_DEFAULT;
  if (in1 && master == pRequest->mIBufferMain1_Info.mISensorID) {
    masterSize = in1->getImgSize();
    srcImageID = eJoinImageID_MAIN1;
    in = in1;
    out = in1;  // draw to input buffer
    scaleBuf = pRequest->mIBufferScale1->acquire();
  }
  if (in2 && master == pRequest->mIBufferMain2_Info.mISensorID) {
    masterSize = in2->getImgSize();
    srcImageID = eJoinImageID_MAIN2;
    in = in2;
    out = in2;  // draw to input buffer
    scaleBuf = pRequest->mIBufferScale2->acquire();
  }

  if (in && pRequest->mOBufferMain1) {
    MY_LOGD("[%s] No:%d", mProp.mName, pRequest->mRequestNo);
    auto warpOutSize = pRequest->mWarpOutSize1[master];
    auto inSize = in->getImgSize();
    MY_LOGD("IN/OUT size (%d,%d)", inSize.w, inSize.h);
    MY_LOGD("Master size (%d,%d)", masterSize.w, masterSize.h);
    MY_LOGD("warpOutSize (%d,%d)", warpOutSize.w, warpOutSize.h);
    if (!onlyF1Flag) {
      drawStringOnBuffer(out, pRequest->mRequestNo, master, in1Size, in2Size);
    } else {
      drawStringOnBuffer(scaleBuf, pRequest->mRequestNo, master,
                          in1Size, in2Size);
    }

    pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = true;
    pRequest->mOBufferMain1_Info.mOSrcImageID = srcImageID;

    // When switch sensor, must specify SrcImgClip/DstImgClip
    // Source is master sensor buffer size
    // Dest must be selected sensor buffer size
    MRect crop;
    crop.s = masterSize;
    pRequest->mOBufferMain1_Info.mOSrcImageClip = crop;
    pRequest->mOBufferMain1_Info.mODstImageClip.s = inSize;

    // create warpmap
    if (pRequest->mOBufferWarp1) {
      auto* warp = pRequest->mOBufferWarp1->acquire();
      auto& warp_info = pRequest->mOBufferWarp1_Info;

      // Demo to modify warpmap
      // int stage = (pRequest->mRequestNo /100) %2;
      // int step = (pRequest->mRequestNo %100);
      // step = (stage == 0)? step : 100-step;
      // float ratio = (step)/100.0;

      warp_info.mOSrcImageClip.s = inSize;
      /*
      warp_info.mODstImageClip.p.x = inSize.w /10.0 * ratio;
      warp_info.mODstImageClip.p.y = inSize.h /10.0 * ratio;
      warp_info.mODstImageClip.s.w = int(inSize.w
                                      - warp_info.mODstImageClip.p.x*2)&(~1);
      warp_info.mODstImageClip.s.h = int(inSize.h
                                      - warp_info.mODstImageClip.p.y*2)&(~1);
      */
      warp_info.mODstImageClip.p.x = 0;
      warp_info.mODstImageClip.p.y = 0;
      warp_info.mODstImageClip.s = warpOutSize;
      genWarpMap(warp, warp_info);

      // When switch sensor, must specify SrcImgClip/DstImgClip
      // Source is master sensor buffer size
      // Dest must be selected sensor buffer size
      MRect crop;
      crop.s = masterSize;
      pRequest->mOBufferMain1_Info.mOSrcImageClip = crop;
      pRequest->mOBufferMain1_Info.mODstImageClip.s = inSize;

      const auto& inRoi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
      pRequest->mOBufferMain1_Info.mODstZoomROI = inRoi;
    }

    // sw-->hw read need flush
    if (!onlyF1Flag) {
      out->syncCache(mcam::eCACHECTRL_FLUSH);
    } else {
      scaleBuf->syncCache(mcam::eCACHECTRL_FLUSH);
    }
  } else {
    MY_LOGD("bypass due to no output buffer");
    ret = false;
  }
  return ret;
}

bool S_AUTO_SWITCH_Plugin::processPostTPI(RequestPtr pRequest,
                                RequestCallbackPtr pCallback) {
  (void)pCallback;
  bool ret = false;
  MBOOL needRun = MFALSE;
  mcam::IImageBuffer *in = NULL, *disp = NULL, *rec = NULL;
  mcam::IImageBuffer *warpDisp = NULL, *warpRec = NULL;
  MRectF& srcROI = pRequest->mIBufferMain1_Info.mISrcZoomROI;
  MBOOL cropValid = (srcROI.s.w > 0 && srcROI.s.h > 0 && srcROI.p.x >= 0.0f &&
                     srcROI.p.y >= 0.0f);

  needRun = MTRUE;
  if (!cropValid) {
    MY_LOGW("src zoom ROI is invalid !! (%f,%f, %fx%f)", srcROI.p.x, srcROI.p.y,
            srcROI.s.w, srcROI.s.h);
  }
  MY_LOGD("enter S_AUTO_SWITCH_Plugin No=%d,"
          "needRun=%d, cropValid=%d, isFlushing=%d",
          pRequest->mRequestNo, needRun, cropValid, pRequest->mIsFlushing);

  if (needRun && pRequest->mIBufferMain1 != NULL && cropValid) {
    bool changeRoi =
        Properties::property_get_bool("vendor.debug.tpi.s.eisq.changeRoi", 0);
    in = acquire(pRequest->mIBufferMain1);
    if (mIsFirstTPI && in) {
      in->syncCache(mcam::eCACHECTRL_INVALID);
    }
    disp = acquire(pRequest->mOBufferDisplay);
    rec = acquire(pRequest->mOBufferRecord);

    QData newData(pRequest->mIBufferMain1, in,
                  pRequest->mIBufferMain1_Info.mISensorClip,
                  pRequest->mIBufferMain1_Info.mISrcZoomROI, changeRoi);
    // Default warp map for preview.
    // If need to change, revise it when processing display
    if (pRequest->mOBufferWarpP && in) {
      MSize inSize = in->getImgSize();
      warpDisp = pRequest->mOBufferWarpP->acquire();
      auto& warp_info = pRequest->mOBufferWarpP_Info;
      warp_info.mOSrcImageClip.s = inSize;
      warp_info.mODstImageClip.p.x = 0;
      warp_info.mODstImageClip.p.y = 0;
      warp_info.mODstImageClip.s = inSize;
      genWarpMap(warpDisp, warp_info);
    }
    if (mEISPreview && disp) {
      processDisplay(newData, disp, pRequest->mOBufferDisplay_Info);
      disp->syncCache(mcam::eCACHECTRL_FLUSH);
    }
    if (pRequest->mOBufferWarpR) {
      warpRec = pRequest->mOBufferWarpR->acquire();
    }
    // mOQueueCmd define how APP get record result when record buffer exists.
    // 1) PUSH: mark this record buffer as ERROR. it cause video codec skip this
    // frame 2) PUSH_POP: use record buffer as result 3) default(error handle):
    // use DISPLAY buffer as record result. it cause MP4 encoding the display
    // content

    // For this queue flow:
    // i.e:
    //   stage1: direct output count(18)
    //   stage2: eis queue count(12)
    //
    //   frame 1~18 will process immediatly (record to video file)
    //   frame 19~30 will be queued ( record buffer mark error)
    //   frame 31 start to process frame 19 from queue ( record to video file
    //   with timestamp modification)
    //   When triggering flush, next frame will be the past image
    //   (eJoinQueueCmd_POP_ALL ==>trigger flush)

    if (pRequest->mIsFlushing) {
      // process flushed data in queue giving from TPIEngine
      pRequest->mOQueueCmd = eJoinQueueCmd_FLUSH;
      processRecord(newData, rec, warpRec, pRequest->mOBufferRecord_Info,
                                        pRequest->mOBufferWarpR_Info);
      newData.releaseInput();
    } else if (rec == NULL) {
      // Just do eis display, clear queue
      pRequest->mOQueueCmd = eJoinQueueCmd_POP_ALL;
      clearQueue();
      newData.releaseInput();

      // reset stage 1 counter
      // direct output frame to avoid < 1 seconds recording fail
      // suggest>13 due to encoder may drop 10 frames to avoid record start
      // sound
      mStage1CountDown = Properties::property_get_int32(
          "vendor.debug.tpi.s.eisq.stage1.countdown", 0);

      // reset stage 2 counter
      // eis queue numbers
      mStage2CountDown = mQueueCount;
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
      processRecord(qData, rec, warpRec, pRequest->mOBufferRecord_Info,
                                        pRequest->mOBufferWarpR_Info);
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
      processRecord(qData, rec, warpRec, pRequest->mOBufferRecord_Info,
                                        pRequest->mOBufferWarpR_Info);
      qData.releaseInput();
    }
    // Tell platform which buffer is queued when record buffer exists.
    if (rec != NULL) {
      pRequest->mOBufferRecord_Info.mIsQueued = MTRUE;
    }
    /*
    Call syncCache(Flush) under HW-->SW
    Image mode: image processing (HW-->SW)
    Warp map mode: Let Warpnode deal with image(HW-->HW)
    */
    if (mIsLastTPI && in) {
      in->syncCache(mcam::eCACHECTRL_FLUSH);
    }
    release(pRequest->mOBufferDisplay);
    release(pRequest->mOBufferRecord);
    // release(pRequest->mIBufferMain1) by qData.releaseInput()

    ret = true;
  }
  MY_LOGD("exit S_AUTO_SWITCH_Plugin ret=%s", (ret ? "OK" : "FAILED"));
  return ret;
}

void S_AUTO_SWITCH_Plugin::printLog(const QData& data,
                             mcam::IImageBuffer* out,
                             const MRectF& outCrop,
                             const char* str) {
  if (out) {
    MY_LOGD("%s. In(%p) (%dx%d/%" PRId64
            ") InCrop(%.3f,%.3f, %.3fx%.3f) TargetCrop(%.3f,%.3f, %.3fx%.3f), "
            "out(%dx%d/%" PRId64 "), outCrop(%.3f,%.3f,%.3fx%.3f)",
            str, data.mInputBuffer, data.mInputBuffer->getImgSize().w,
            data.mInputBuffer->getImgSize().h,
            data.mInputBuffer->getTimestamp(), data.mInputCrop.p.x,
            data.mInputCrop.p.y, data.mInputCrop.s.w, data.mInputCrop.s.h,
            data.mTargetCrop.p.x, data.mTargetCrop.p.y, data.mTargetCrop.s.w,
            data.mTargetCrop.s.h, out->getImgSize().w, out->getImgSize().h,
            out->getTimestamp(), outCrop.p.x, outCrop.p.y, outCrop.s.w,
            outCrop.s.h);
  } else {
    MY_LOGD("%s. In(%p) (%dx%d/%" PRId64
            ") InCrop(%.3f,%.3f, %.3fx%.3f) TargetCrop(%.3f,%.3f, %.3fx%.3f), "
            "out=NULL, outCrop(%.3f,%.3f,%.3fx%.3f)",
            str, data.mInputBuffer, data.mInputBuffer->getImgSize().w,
            data.mInputBuffer->getImgSize().h,
            data.mInputBuffer->getTimestamp(), data.mInputCrop.p.x,
            data.mInputCrop.p.y, data.mInputCrop.s.w, data.mInputCrop.s.h,
            data.mTargetCrop.p.x, data.mTargetCrop.p.y, data.mTargetCrop.s.w,
            data.mTargetCrop.s.h, outCrop.p.x, outCrop.p.y, outCrop.s.w,
            outCrop.s.h);
  }
}

void S_AUTO_SWITCH_Plugin::processDisplay(const QData& inData,
                                   mcam::IImageBuffer* disp,
                                   JoinImageInfo& outDispInfo) {
  mcam::IImageBuffer* in = inData.mInputBuffer;
  // Get AHardwareBuffer Example
  // AHardwareBuffer* aIn = NSCam::BufferHelper::getAHWBuffer(in);
  // AHardwareBuffer* aDisp = NSCam::BufferHelper::getAHWBuffer(disp);
  MSize inSize, outSize;
  MRect crop;

  if (in && disp) {
    inSize = in->getImgSize();
    outSize = MSize(inSize.w * mShrinkRatio, inSize.h * mShrinkRatio);
    outSize.w &= ~1;  // 2-byte align test
    outSize.h &= ~1;  // 2-byte align test

    // center crop and 2-byte align for Display test
    crop.p.x = ((inSize.w - outSize.w) / 2) & ~1;
    crop.p.y = ((inSize.h - outSize.h) / 2) & ~1;
    crop.s = outSize;
    if (checkConfig(in) && !mInplace) {
      copyCrop(in, disp, crop);
      drawMask(disp, 0.48, 0, 0.04, 1, 128);
    }
  }
  MY_LOGD("display(%dx%d) = in(%dx%d/%dx%d)@(%d,%d) disp=%p in=%p", outSize.w,
          outSize.h, crop.s.w, crop.s.h, inSize.w, inSize.h, crop.p.x, crop.p.y,
          disp, in);

  // set output buffer info
  outDispInfo.mOSrcImageClip = crop;
  outDispInfo.mODstImageClip.s = outSize;

  if (inData.mChangeRoi) {
    moveDstRoi(inData, outDispInfo);
  }
  printLog(inData, disp, outDispInfo.mOSrcImageClip, "S_AUTO_SWITCH Disp");
}

void S_AUTO_SWITCH_Plugin::processRecord(const QData& qData,
                                  mcam::IImageBuffer* rec,
                                  mcam::IImageBuffer* recWarp,
                                  JoinImageInfo& outRecInfo,
                                  JoinImageInfo& outRecWarpInfo) {
  mcam::IImageBuffer* in = qData.mInputBuffer;
  // Get AHardwareBuffer Example
  // AHardwareBuffer* aIn = NSCam::BufferHelper::getAHWBuffer(in);
  // AHardwareBuffer* aRec = NSCam::BufferHelper::getAHWBuffer(rec);
  MSize inSize, outSize;
  MRect crop;

  // Record crop left top for test
  if (in && rec) {
    inSize = in->getImgSize();
    outSize = MSize(inSize.w * mShrinkRatio, inSize.h * mShrinkRatio);
    outSize.w &= ~1;  // 2-byte align t est
    outSize.h &= ~1;  // 2-byte align test
    crop.p.x = 0;
    crop.p.y = 0;
    crop.s = outSize;
    if (checkConfig(in) && !mInplace) {
      copy(in, rec);
      drawMask(rec, 0, 0.48, 1, 0.04, 255);
    }
  }
  MY_LOGD("record(%dx%d) = in(%dx%d/%dx%d)@(%d,%d) rec=%p in=%p", outSize.w,
          outSize.h, crop.s.w, crop.s.h, inSize.w, inSize.h, crop.p.x, crop.p.y,
          rec, in);
  // Warp map mode
  if (recWarp && rec) {
    outRecInfo.mODstImageClip.s = inSize;
    outRecWarpInfo.mOSrcImageClip.s = inSize;
    outRecWarpInfo.mODstImageClip.p.x = ((inSize.w - outSize.w) / 2) & ~1;
    outRecWarpInfo.mODstImageClip.p.y = ((inSize.h - outSize.h) / 2) & ~1;
    outRecWarpInfo.mODstImageClip.s.w = outSize.w;
    outRecWarpInfo.mODstImageClip.s.h = outSize.h;
    if (mInplace) {
      outRecInfo.mOUseSrcImageBuffer = true;
      outRecInfo.mOSrcImageID = eJoinImageID_MAIN1;
    }
    // do central warp
    genWarpMap(recWarp, outRecWarpInfo);
  } else {  // Normal crop
    // set output buffer info
    outRecInfo.mOSrcImageClip = crop;
    outRecInfo.mODstImageClip.s = outSize;
  }
  if (rec) {
    rec->syncCache(mcam::eCACHECTRL_FLUSH);
  }
  if (qData.mChangeRoi) {
    moveDstRoi(qData, outRecInfo);
  }
  printLog(qData, rec, outRecInfo.mOSrcImageClip, "AUTO_SWITCH Rec");
}

void S_AUTO_SWITCH_Plugin::moveDstRoi(const QData& inData,
                                   JoinImageInfo& outInfo) {
  float ratio = inData.mTargetCrop.s.w / outInfo.mODstImageClip.s.w;
  outInfo.mODstZoomROI.s.w =
      (inData.mTargetCrop.s.w <= outInfo.mODstImageClip.s.w)
          ? inData.mTargetCrop.s.w
          : outInfo.mODstImageClip.s.w;
  outInfo.mODstZoomROI.s.h = outInfo.mODstZoomROI.s.w * inData.mTargetCrop.s.h /
                             inData.mTargetCrop.s.w;
  outInfo.mODstZoomROI.p.x = 0.0f;
  outInfo.mODstZoomROI.p.y = 0.0f;
}

void S_AUTO_SWITCH_Plugin::clearQueue() {
  while (!mQueue.empty()) {
    QData data = mQueue.front();
    data.releaseInput();
    mQueue.pop();
  }
}

void S_AUTO_SWITCH_Plugin::copy(const mcam::IImageBuffer* in,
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

void S_AUTO_SWITCH_Plugin::copyCrop(const mcam::IImageBuffer* in,
                             mcam::IImageBuffer* out,
                             const MRect& crop) {
  if (in && out) {
    EImageFormat inFmt = (EImageFormat)in->getImgFormat();
    EImageFormat outFmt = (EImageFormat)out->getImgFormat();
    unsigned inIBPP = in->getImgBitsPerPixel();
    unsigned outIBPP = out->getImgBitsPerPixel();
    unsigned inPlane = in->getPlaneCount();
    unsigned outPlane = out->getPlaneCount();
    MSize inSize = in->getImgSize();
    MSize outSize = out->getImgSize();
    bool check1 = true;

    check1 = (inFmt == outFmt) && (inPlane == outPlane) && (inPlane > 0);
    MY_LOGD("run=%d in:size(%dx%d) fmt(0x%x) IBPP(%d) plane(%d)", check1,
            inSize.w, inSize.h, inFmt, inIBPP, inPlane);
    MY_LOGD("run=%d out:size(%dx%d) fmt(0x%x) IBPP(%d) plane(%d)", check1,
            outSize.w, outSize.h, outFmt, outIBPP, outPlane);
    unsigned imgStrideP = check1 ? in->getBufStridesInPixel(0) : 1;
    unsigned imgLineP = check1 ? in->getBufScanlines(0) : 1;

    for (unsigned i = 0; i < inPlane; ++i) {
      char* inPtr = reinterpret_cast<char*>(in->getBufVA(i));
      char* outPtr = reinterpret_cast<char*>(out->getBufVA(i));
      unsigned inBPP = in->getPlaneBitsPerPixel(i);
      unsigned outBPP = out->getPlaneBitsPerPixel(i);
      unsigned inBytes = in->getBufSizeInBytes(i);
      unsigned outBytes = out->getBufSizeInBytes(i);
      unsigned inStrideB = in->getBufStridesInBytes(i);
      unsigned outStrideB = out->getBufStridesInBytes(i);
      unsigned inStrideP = in->getBufStridesInPixel(i);
      unsigned outStrideP = out->getBufStridesInPixel(i);
      unsigned inLineP = in->getBufScanlines(i);
      unsigned outLineP = out->getBufScanlines(i);
      bool check2 = check1 && inPtr && outPtr && inStrideB && outStrideB &&
                    inStrideP && outStrideP && (inBPP == outBPP);
      unsigned sampleH = check2 ? imgStrideP / inStrideP : 1;
      unsigned sampleV = check2 ? imgLineP / inLineP : 1;

      MY_LOGD("check2=%d in[%d]: bpp(%d) bytes(%d) stride(%d/%d) line(%d)",
              check2, i, inBPP, inBytes, inStrideB, inStrideP, inLineP);
      MY_LOGD("check2=%d out[%d]: bpp(%d) bytes(%d) stride(%d/%d) line(%d)",
              check2, i, outBPP, outBytes, outStrideB, outStrideP, outLineP);

      MRect cropP = crop;
      cropP.p.x /= sampleH;
      cropP.p.y /= sampleV;
      cropP.s.w /= sampleH;
      cropP.s.h /= sampleV;

      unsigned cropWidthByte = cropP.s.w * inBPP / 8;
      unsigned inOffsetX = cropP.p.x * inBPP / 8;
      unsigned inOffsetY = cropP.p.y * inStrideB;
      if (check2) {
        for (unsigned dy = 0; dy < (unsigned)cropP.s.h; ++dy) {
          unsigned inOffset = dy * inStrideB + inOffsetX + inOffsetY;
          unsigned outOffset = dy * outStrideB;
          memcpy(outPtr + outOffset, inPtr + inOffset, cropWidthByte);
        }
      }
    }
  }
}

void S_AUTO_SWITCH_Plugin::drawMask(mcam::IImageBuffer* buffer,
                             float fx,
                             float fy,
                             float fw,
                             float fh,
                             unsigned char mask) {
  // sample: modify output buffer
  if (buffer) {
    char* ptr = reinterpret_cast<char*>(buffer->getBufVA(0));
    if (ptr) {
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

void S_AUTO_SWITCH_Plugin::drawStringOnBuffer(mcam::IImageBuffer* buf,
                            int requestNo,
                            int masterId,
                            MSize in1Size,
                            MSize in2Size) {
  drawString(100, 0, "T" + std::to_string(getTestCaseNum()), buf);
  drawString(100, 100,
              "No: " + std::to_string(requestNo) +
                  ", M: " + std::to_string(masterId),
              buf);
  drawString(100, 200,
              "IN1 (" + std::to_string(in1Size.w) + "," +
                  std::to_string(in1Size.h) + ")" + "IN2 (" +
                  std::to_string(in2Size.w) + "," +
                  std::to_string(in2Size.h) + ")",
              buf);
}

mcam::IImageBuffer* S_AUTO_SWITCH_Plugin::acquire(
    const BufferHandle::Ptr& handle) {
  return handle != NULL ? handle->acquire() : NULL;
}

void S_AUTO_SWITCH_Plugin::release(const BufferHandle::Ptr& handle) {
  return handle != NULL ? handle->release() : void();
}

IMetadata* S_AUTO_SWITCH_Plugin::acquire(const MetadataHandle::Ptr& handle) {
  return handle != NULL ? handle->acquire() : NULL;
}

void S_AUTO_SWITCH_Plugin::release(const MetadataHandle::Ptr& handle) {
  return handle != NULL ? handle->release() : void();
}

REGISTER_PLUGIN_PROVIDER(Join, S_AUTO_SWITCH_Plugin);
