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
#include "featurePipe/streaming/tpi/TPIMgr_PluginWrapper.h"

#include <memory>
#include <vector>
#include <thread>
#include <chrono>

#include "TPIMgr_Util.h"

#include "mtkcam-core/feature/utils/p2/P2Trace.h"
#include "mtkcam-core/feature/pputil/AutoLog.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

#include "featurePipe/core/include/StringUtil.h"
#include "featurePipe/core/include/Timer.h"

#include "DebugControl.h"
#define PIPE_CLASS_TAG "TPI_MGR"
#define PIPE_TRACE TRACE_TPI_MGR
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

using NSCam::NSPipelinePlugin::BufferHandle;
using NSCam::NSPipelinePlugin::MetadataHandle;
typedef MetadataHandle::Ptr T_MetaHandle;
typedef BufferHandle::Ptr T_BufferHandle;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

static const char* toFmtName(EImageFormat fmt) {
  switch (fmt) {
    case eImgFmt_YV12:
      return "yv12";
    case eImgFmt_NV21:
      return "nv21";
    case eImgFmt_NV12:
      return "nv12";
    case eImgFmt_YUY2:
      return "yuy2";
    case eImgFmt_YUV_P010:
      return "yuv_p010";
    default:
      return "unknown";
  }
}

void TPIMgr_PluginWrapper::initProperty(T_Property& prop) {
  prop.mName = "unknown";
  prop.mFeatures = 0;
}

void initFormat(NSPipelinePlugin::BufferSelection& sel) {
  sel.addSupportFormat(eImgFmt_YV12);
  sel.addSupportFormat(eImgFmt_NV21);
  sel.addSupportFormat(eImgFmt_NV12);
  sel.addSupportFormat(eImgFmt_YUY2);
  sel.addSupportFormat(eImgFmt_YUV_P010);
}

NSPipelinePlugin::JoinSensorInfoMap toJoinSensorInfoMap(
    const SensorMap<NSCam::IMetadata>& halMetaMap,
    const CameraInfoMapT& camInfos) {
  NSPipelinePlugin::JoinSensorInfoMap outMap;
  for (auto const& [sensorId, info] : camInfos) {
    NSPipelinePlugin::JoinSensorInfo outInfo;
    std::vector<float> focalLengths;
    focalLengths.push_back(info.focalLength);
    outInfo.mFacing = info.sensorFacing;
    outInfo.mTransform = info.sensorTransform;
    outInfo.mActiveArray.p.x = info.activeArray[0];
    outInfo.mActiveArray.p.y = info.activeArray[1];
    outInfo.mActiveArray.s.w = info.activeArray[2];
    outInfo.mActiveArray.s.h = info.activeArray[3];
    outInfo.mFocalLength = focalLengths;
    outInfo.mPhysicalSize =
                          MSizeF(info.sensorPhysicalSize[0],
                                info.sensorPhysicalSize[1]);
    outInfo.mPixelArraySize =
                          MSize(info.sensorPixelArraySize[0],
                                info.sensorPixelArraySize[1]);
    outInfo.pHalMetadata = halMetaMap.count(sensorId) ?
      std::make_shared<const IMetadata>(
          halMetaMap.find(sensorId)->second) : nullptr;
    outMap[sensorId] = outInfo;
  }
  return outMap;
}

void TPIMgr_PluginWrapper::initSelection(
    T_Selection& sel,
    const std::shared_ptr<NSCam::IMetadata>& appMeta) {
  if (sel != NULL) {
    sel->mSelStage = NSPipelinePlugin::eSelStage_CFG;
    sel->mCfgOrder = 0;
    sel->mIsRecordPath = false;
    sel->mPathHint = NSPipelinePlugin::ePath_P;
    sel->mCfgJoinEntry = NSPipelinePlugin::eJoinEntry_S_YUV;
    sel->mCfgInplace = false;
    sel->mCfgCropInput = false;
    sel->mCfgEnableFD = 0;
    sel->mCfgExpectMS = 0;
    sel->mCfgAsyncType = NSPipelinePlugin::eAsyncType_FIX_RATE;
    sel->mCfgRun = false;
    sel->mCfgEnablePerFrameNegotiate = true;
    sel->mP2Run = false;
    sel->mIMetadataApp.setControl(appMeta);
  }
}

void TPIMgr_PluginWrapper::initCfgSelection(
    T_Selection& sel,
    const std::shared_ptr<NSCam::IMetadata>& appMeta,
    const SensorMap<NSCam::IMetadata>& halMetaMap,
    const CameraInfoMapT& camInfos) {
  if (sel != NULL) {
    initSelection(sel, appMeta);
    initFormat(sel->mIBufferMain1);
    initFormat(sel->mIBufferMain2);
    initFormat(sel->mIBufferMain3);
    initFormat(sel->mOBufferMain1);
    initFormat(sel->mOBufferMain2);
    initFormat(sel->mOBufferDisplay);
    initFormat(sel->mOBufferRecord);
    sel->mSelStage = NSPipelinePlugin::eSelStage_CFG;
    sel->mSensorInfoMap = toJoinSensorInfoMap(halMetaMap, camInfos);
  }
}

void TPIMgr_PluginWrapper::initP2Selection(
    T_Selection& sel,
    const std::shared_ptr<NSCam::IMetadata>& meta,
    const T_Selection& oldSel) {
  if (sel != NULL) {
    initSelection(sel, meta);
    sel->mSelStage = NSPipelinePlugin::eSelStage_P2;
    sel->mCfgJoinEntry = oldSel->mCfgJoinEntry;
    sel->mIsHdr10 = oldSel->mIsHdr10;
    sel->mP2Run = true;
  }
}

void TPIMgr_PluginWrapper::initConfigParam(T_ConfigParam& param,
                                           const TPI_ConfigInfo& info) {
  param.mIBufferMain1.mFormat = info.mBufferInfo.mFormat;
  param.mIBufferMain1.mSize = info.mBufferInfo.mSize;
  param.mIBufferMain1.mStride = info.mBufferInfo.mStride;
  param.mIsFirstTPI = info.mIsFirstTPI;
  param.mIsLastTPI = info.mIsLastTPI;
}

void TPIMgr_PluginWrapper::print(const T_Property& prop) {
  MY_LOGD("name=[%s] feature=[0x%016" PRIx64 "]", prop.mName, prop.mFeatures);
}

const char* toEntryName(MUINT32 entry) {
  switch (entry) {
    case NSPipelinePlugin::eJoinEntry_S_YUV:
      return "yuv";
    case NSPipelinePlugin::eJoinEntry_S_YUV_R:
      return "yuv_R";
    case NSPipelinePlugin::eJoinEntry_S_PRE_YUV:
      return "preYuv";
    case NSPipelinePlugin::eJoinEntry_S_RAW:
      return "raw";
    case NSPipelinePlugin::eJoinEntry_S_ASYNC:
      return "async";
    case NSPipelinePlugin::eJoinEntry_S_DISP_ONLY:
      return "disp";
    case NSPipelinePlugin::eJoinEntry_S_META_ONLY:
      return "meta";
    case NSPipelinePlugin::eJoinEntry_S_DIV_2:
      return "div";
    case NSPipelinePlugin::eJoinEntry_S_APP_DISP:
      return "repr disp";
    case NSPipelinePlugin::eJoinEntry_S_APP_REC:
      return "repr rec";
    default:
      return "unknown";
  }
}

const char* toAsyncName(MUINT32 async) {
  switch (async) {
    case NSPipelinePlugin::eAsyncType_FIX_RATE:
      return "fix";
    case NSPipelinePlugin::eAsyncType_WAITING:
      return "wait";
    case NSPipelinePlugin::eAsyncType_POLLING:
      return "poll";
    default:
      return "unknown";
  }
}

const char* toSelStageName(MUINT32 stage) {
  switch (stage) {
    case NSPipelinePlugin::eSelStage_CFG:
      return "stage_cfg";
    case NSPipelinePlugin::eSelStage_P1:
      return "stage_p1";
    case NSPipelinePlugin::eSelStage_P2:
      return "stage_p2";
    default:
      return "stage_unknown";
  }
}

const char* toPathHintName(MUINT32 PathHint) {
  switch (PathHint) {
    case NSPipelinePlugin::ePath_P:
      return "plugin_p";
    case NSPipelinePlugin::ePath_R:
      return "plugin_r";
    case NSPipelinePlugin::ePath_P_R:
      return "plugin_pr";
    default:
      return "PathHint_unknown";
  }
}

TPIOEntry toTPIOEntry(MUINT32 entry) {
  switch (entry) {
    case NSPipelinePlugin::eJoinEntry_S_YUV:
      return TPIOEntry::YUV;
    case NSPipelinePlugin::eJoinEntry_S_YUV_R:
      return TPIOEntry::YUV_R;
    case NSPipelinePlugin::eJoinEntry_S_PRE_YUV:
      return TPIOEntry::PRE_YUV;
    case NSPipelinePlugin::eJoinEntry_S_RAW:
      return TPIOEntry::RAW;
    case NSPipelinePlugin::eJoinEntry_S_ASYNC:
      return TPIOEntry::ASYNC;
    case NSPipelinePlugin::eJoinEntry_S_DISP_ONLY:
      return TPIOEntry::DISP;
    case NSPipelinePlugin::eJoinEntry_S_META_ONLY:
      return TPIOEntry::META;
    case NSPipelinePlugin::eJoinEntry_S_DIV_2:
      return TPIOEntry::YUV;
    case NSPipelinePlugin::eJoinEntry_S_APP_DISP:
      return TPIOEntry::APP_DISP;
    case NSPipelinePlugin::eJoinEntry_S_APP_REC:
      return TPIOEntry::APP_REC;
    default:
      return TPIOEntry::UNKNOWN;
  }
}

const char* toStr(NSPipelinePlugin::JoinQueueCmd cmd) {
  switch (cmd) {
    case NSPipelinePlugin::eJoinQueueCmd_NONE:
      return "none";
    case NSPipelinePlugin::eJoinQueueCmd_PUSH:
      return "push";
    case NSPipelinePlugin::eJoinQueueCmd_PUSH_POP:
      return "push_pop";
    case NSPipelinePlugin::eJoinQueueCmd_POP_ALL:
      return "pop_all";
    default:
      return "unknown";
  }
}

const char* toTPIModeName(MUINT32 mode) {
  switch (mode) {
    case NSPipelinePlugin::POST_TPI:
      return "post_tpi";
    case NSPipelinePlugin::PRE_TPI:
      return "pre_tpi";
    case NSPipelinePlugin::AUTO_MODE:
      return "auto mode";
    default:
      return "unknown";
  }
}

template <typename Log>
void TPIMgr_PluginWrapper::print(Log &log, const T_Selection& sel) {
  if (sel == NULL) {
    log.print("sel=NULL");
  } else {
    log.print("sel->[mSelStage=%d(%s) ", sel->mSelStage,
            toSelStageName(sel->mSelStage));
    log.print("mCfgOrder=%d ", sel->mCfgOrder);
    log.print("mCfgJoinEntry=%d(%s) ", sel->mCfgJoinEntry,
            toEntryName(sel->mCfgJoinEntry));
    log.print("mIsRecordPath=%d ", sel->mIsRecordPath);
    log.print("mPathHint=%s ", toPathHintName(sel->mPathHint));
    log.print("mCfgInplace=%d ", sel->mCfgInplace);
    log.print("mCfgCropIntput=%d ", sel->mCfgCropInput);
    log.print("mCfgSharedInput=%d ", sel->mCfgSharedInput);
    log.print("mCfgEnableFD=%d ", sel->mCfgEnableFD);
    log.print("mCfgExpectMS=%d ", sel->mCfgExpectMS);
    log.print("mCfgAsyncType=%d(%s) ", sel->mCfgAsyncType,
            toAsyncName(sel->mCfgAsyncType));
    log.print("mCfgRun=%d ", sel->mCfgRun);
    log.print("mCfgEnablePerFrameNegotiate=%d ",
            sel->mCfgEnablePerFrameNegotiate);
    log.print("mP2Run=%d ]\n", sel->mP2Run);
    auto printSelection = [&](
        const NSPipelinePlugin::BufferSelection& sel,
        const char* name) -> void {
      if (sel.getRequired()) {
      std::vector<MINT> fmts = sel.getFormats();
      EImageFormat fmt = fmts.size() ? (EImageFormat)fmts[0] : eImgFmt_UNKNOWN;
      MSize size = sel.getSpecifiedSize();
      MUINT32 alignW = 0, alignH = 0;
      sel.getAlignment(alignW, alignH);
      log.print("%s size(%d,%d) align(%d,%d) fmtList(#=%zu)[0]=%x/%s) |", name,
              size.w, size.h, alignW, alignH, fmts.size(), fmt, toFmtName(fmt));
      }
    };
    printSelection(sel->mIBufferMain1, "sel->in_main1");
    printSelection(sel->mIBufferMain2, "sel->in_main2");
    printSelection(sel->mIBufferMain3, "sel->in_main3");
    printSelection(sel->mIBufferWarp1, "sel->in_warp1");
    printSelection(sel->mIBufferWarp2, "sel->in_warp2");
    printSelection(sel->mIBufferDepth, "sel->in_depth");
    printSelection(sel->mIBufferFE1, "sel->in_fe1");
    printSelection(sel->mIBufferFE2, "sel->in_fe2");
    printSelection(sel->mIBufferFE3, "sel->in_fe3");
    printSelection(sel->mOBufferMain1, "sel->out_main1");
    printSelection(sel->mOBufferMain2, "sel->out_main2");
    printSelection(sel->mOBufferWarp1, "sel->out_warp1");
    printSelection(sel->mOBufferWarp2, "sel->out_warp2");
    printSelection(sel->mOBufferDepth, "sel->out_depth");
    printSelection(sel->mOBufferDisplay, "sel->out_display");
    printSelection(sel->mOBufferRecord, "sel->out_record");
    printSelection(sel->mOBufferWarpP, "sel->out_warpP");
    printSelection(sel->mOBufferWarpR, "sel->out_warpR");
    log.print("\n");
  }
}
template <typename Log>
void TPIMgr_PluginWrapper::print(Log& log, const T_Property& prop,
    const char* stage, const T_NodeID id, bool dual, bool match, bool run) {
  log.print("negotiate[ID:%d] %s [0x%016" PRIx64
            "][%s] match=%d isDualPlugin=%d mode = %s run=%d \n",
            id, stage, prop.mFeatures, prop.mName, match, dual,
            toTPIModeName(prop.mTPIMode), run);
}

template <typename Log>
void TPIMgr_PluginWrapper::print(Log& log, const T_Request& req) {
  TRACE_FUNC("req->queueCmd=%d(%s)", req->mOQueueCmd, toStr(req->mOQueueCmd));
  print(log, "req->in_main1", req->mIBufferMain1, req->mIBufferMain1_Info);
  print(log, "req->in_main2", req->mIBufferMain2, req->mIBufferMain2_Info);
  print(log, "req->in_main3", req->mIBufferMain3, req->mIBufferMain3_Info);
  print(log, "req->in_warp1", req->mIBufferWarp1, req->mIBufferWarp1_Info);
  print(log, "req->in_warp2", req->mIBufferWarp2, req->mIBufferWarp2_Info);
  print(log, "req->in_depth", req->mIBufferDepth, req->mIBufferDepth_Info);
  print(log, "req->in_full1", req->mIBufferFull1, req->mIBufferFull1_Info);
  print(log, "req->in_full2", req->mIBufferFull2, req->mIBufferFull2_Info);
  print(log, "req->in_full3", req->mIBufferFull3, req->mIBufferFull3_Info);
  print(log, "req->in_fe1", req->mIBufferFE1, req->mIBufferFE1_Info);
  print(log, "req->in_fe2", req->mIBufferFE2, req->mIBufferFE2_Info);
  print(log, "req->in_fe3", req->mIBufferFE3, req->mIBufferFE3_Info);
  print(log, "req->out_main1", req->mOBufferMain1, req->mOBufferMain1_Info);
  print(log, "req->out_main2", req->mOBufferMain2, req->mOBufferMain2_Info);
  print(log, "req->out_warp1", req->mOBufferWarp1, req->mOBufferWarp1_Info);
  print(log, "req->out_warp2", req->mOBufferWarp2, req->mOBufferWarp2_Info);
  print(log, "req->out_display", req->mOBufferDisplay,
                                 req->mOBufferDisplay_Info);
  print(log, "req->out_record", req->mOBufferRecord, req->mOBufferRecord_Info);
  print(log, "req->out_vss", req->mOBufferVSS, req->mOBufferVSS_Info);
  print(log, "req->out_thumbnail", req->mOBufferThumbnail,
                                   req->mOBufferThumbnail_Info);
  print(log, "req->in_tccso1", req->mIBufferTCCSO1, req->mIBufferTCCSO1_Info);
  print(log, "req->in_tccso2", req->mIBufferTCCSO2, req->mIBufferTCCSO2_Info);
}

template <typename Log>
void TPIMgr_PluginWrapper::print(Log& log, const char* name,
                                 const T_BufferHandle& buffer,
                                 const JoinImageInfo& info) {
  if (buffer != NULL) {
    log.print(
        "%s: sensor=id(%d)size(%dx%d)clip(%dx%d@%d,%d) "
        "src=id(%d)inplace(%d) "
        "src=roi(%dx%d@%d,%d)clip(%dx%d@%d,%d) "
        "dst=roi(%dx%d@%d,%d)clip(%dx%d@%d,%d)\n",
        name, info.mISensorID, static_cast<int>(info.mISensorSize.w),
        static_cast<int>(info.mISensorSize.h),
        static_cast<int>(info.mISensorClip.s.w),
        static_cast<int>(info.mISensorClip.s.h),
        static_cast<int>(info.mISensorClip.p.x),
        static_cast<int>(info.mISensorClip.p.y), info.mOSrcImageID,
        info.mOUseSrcImageBuffer, static_cast<int>(info.mISrcZoomROI.s.w),
        static_cast<int>(info.mISrcZoomROI.s.h),
        static_cast<int>(info.mISrcZoomROI.p.x),
        static_cast<int>(info.mISrcZoomROI.p.y),
        static_cast<int>(info.mOSrcImageClip.s.w),
        static_cast<int>(info.mOSrcImageClip.s.h),
        static_cast<int>(info.mOSrcImageClip.p.x),
        static_cast<int>(info.mOSrcImageClip.p.y),
        static_cast<int>(info.mODstZoomROI.s.w),
        static_cast<int>(info.mODstZoomROI.s.h),
        static_cast<int>(info.mODstZoomROI.p.x),
        static_cast<int>(info.mODstZoomROI.p.y),
        static_cast<int>(info.mODstImageClip.s.w),
        static_cast<int>(info.mODstImageClip.s.h),
        static_cast<int>(info.mODstImageClip.p.x),
        static_cast<int>(info.mODstImageClip.p.y));
  }
}

class MyBufferHandle : public BufferHandle {
 public:
  MyBufferHandle() : BufferHandle() {}
  explicit MyBufferHandle(const TPI_Image& img)
      : BufferHandle(), mData(img.mBufferPtr) {}
  virtual ~MyBufferHandle() {}
  mcam::IImageBuffer* acquire(MINT) { return mData; }
  MVOID release() {}
  MVOID dump(std::ostream&) const {}

 private:
  mcam::IImageBuffer* mData = NULL;
};

class FEBufferHandle : public BufferHandle {
 public:
  FEBufferHandle() : BufferHandle() {}
  explicit FEBufferHandle(const TPI_Image& img, TPI_NodePackPtr pPack,
                          T_Callback cb)
      : BufferHandle(), mData(img.mBufferPtr), mPackPtr(pPack), mPluginCB(cb) {}
  virtual ~FEBufferHandle() {}
  mcam::IImageBuffer* acquire(MINT) { return mData; }
  MVOID release() {
    if (mPluginCB) mPluginCB(mPackPtr);
  }
  MVOID dump(std::ostream&) const {}

 private:
  mcam::IImageBuffer* mData = NULL;
  TPI_NodePackPtr mPackPtr = NULL;
  T_Callback mPluginCB = NULL;
};

class MyMetaHandle : public MetadataHandle {
 public:
  MyMetaHandle() : MetadataHandle() {}
  explicit MyMetaHandle(const TPI_Meta& meta)
      : MetadataHandle(), mSensorID(meta.mSensorID), mData(meta.mMetaPtr) {}
  virtual ~MyMetaHandle() {}
  NSCam::IMetadata* acquire() { return mData; }
  unsigned acquireSID() { return mSensorID; }
  MVOID release() {}
  MVOID dump(std::ostream&) const {}

 private:
  unsigned mSensorID = (unsigned)-1;
  IMetadata* mData = NULL;
};

T_BufferHandle makeBufferHandle(const TPI_Image& img) {
  return std::make_shared<MyBufferHandle>(img);
}

T_BufferHandle makeFEBufferHandle(const TPI_Image& img, TPI_NodePackPtr pPack,
                                  T_Callback cb) {
  return std::make_shared<FEBufferHandle>(img, pPack, cb);
}

T_MetaHandle makeMetaHandle(const TPI_Meta& meta) {
  return std::make_shared<MyMetaHandle>(meta);
}

TPIMgr_PluginWrapper::PluginInfo::PluginInfo() {
  initProperty(mProperty);
  initSelection(mSelection, NULL);
}

TPIMgr_PluginWrapper::PluginInfo::PluginInfo(const T_Plugin& plugin,
                                             const T_Property& prop,
                                             const T_Selection& selection)
    : mPlugin(plugin), mProperty(prop), mSelection(selection) {}

bool TPIMgr_PluginWrapper::PluginInfo::init(T_NodeID id,
                                            const T_ConfigParam& param) {
  bool ret = false;
  if (mPlugin == NULL) {
    MY_LOGW("Invalid node[0x%x)](%s) = NULL inited=%d", id, mProperty.mName,
            mInited.load());
  } else if (!mInited) {
    P2_CAM_TRACE_FMT_BEGIN(TRACE_DEFAULT, "TPI init(0x%x/%s)", id,
                           mProperty.mName);
    mPlugin->init();
    mPlugin->config(param);
    P2_CAM_TRACE_END(TRACE_DEFAULT);
    mInited = true;
    ret = true;
  }
  return ret;
}

bool TPIMgr_PluginWrapper::PluginInfo::uninit(T_NodeID id) {
  bool ret = false;
  if (mPlugin == NULL) {
    MY_LOGE("Invalid node[0x%x](%s) = NULL inited=%d", id, mProperty.mName,
            mInited.load());
  } else if (mInited) {
    P2_CAM_TRACE_FMT_BEGIN(TRACE_DEFAULT, "TPI uninit(0x%x/%s)", id,
                           mProperty.mName);
    mPlugin->uninit();
    P2_CAM_TRACE_END(TRACE_DEFAULT);
    mInited = false;
    ret = true;
  }
  return ret;
}

const char* TPIMgr_PluginWrapper::PluginInfo::getName() const {
  return mProperty.mName;
}

const char* TPIMgr_PluginWrapper::PluginInfo::getEntryName() const {
  return mSelection != NULL ? toEntryName(mSelection->mCfgJoinEntry) : "x";
}

TPIMgr_PluginWrapper::TPIMgr_PluginWrapper() : TPIMgr() {}

TPIMgr_PluginWrapper::~TPIMgr_PluginWrapper() {
  if (mState == STATE_INIT) {
    MY_LOGD("User should call uninit before exit");
    this->TPIMgr_PluginWrapper::uninitSession();
  }
  if (mState == STATE_UNINIT) {
    MY_LOGD("User should call destroy before exit");
    this->TPIMgr_PluginWrapper::destroySession();
  }
}

bool TPIMgr_PluginWrapper::createSession(
            const TPI_SessionInfo& tpiSessionInfo) {
  bool ret = false;
  MY_LOGI("+ sensor(#%d:main=%d) mask=[0x%016" PRIx64
          "] size(raw:%dx%d app:%dx%d disp:%dx%d rec:%dx%d video:%dx%d"
          " scaled:%dx%d)margin(%.3f) isHdr10(%d)",
          tpiSessionInfo.numSensor, tpiSessionInfo.mainSensorID,
          tpiSessionInfo.masks, tpiSessionInfo.maxRawSize.w,
          tpiSessionInfo.maxRawSize.h, tpiSessionInfo.maxOutSize.w,
          tpiSessionInfo.maxOutSize.h, tpiSessionInfo.displaySize.w,
          tpiSessionInfo.displaySize.h, tpiSessionInfo.recordSize.w,
          tpiSessionInfo.recordSize.h, tpiSessionInfo.videoSize.w,
          tpiSessionInfo.videoSize.h, tpiSessionInfo.scaledDisplaySize.w,
          tpiSessionInfo.scaledDisplaySize.h, tpiSessionInfo.marginRatio,
          tpiSessionInfo.isHdr10);
  if (mState == TPIMgr_PluginWrapper::STATE_IDLE) {
    fillInSession(mSession, tpiSessionInfo);

    createPluginSession(tpiSessionInfo);
    convertPluginToSession();
    NSFeaturePipe::print(mSession);

    mState = TPIMgr_PluginWrapper::STATE_CREATE;
    ret = true;
  }
  MY_LOGI("- ret=%d", ret);
  return ret;
}

bool TPIMgr_PluginWrapper::destroySession() {
  bool ret = false;
  MY_LOGI("+");
  if (mState == TPIMgr_PluginWrapper::STATE_UNINIT) {
    destroyPluginSession();
    mSession.mSessionCookie = NULL;
    mState = TPIMgr_PluginWrapper::STATE_DESTROY;
    ret = true;
  }
  MY_LOGI("- ret=%d", ret);
  return ret;
}

bool TPIMgr_PluginWrapper::initSession() {
  bool ret = false;
  if (mState == TPIMgr_PluginWrapper::STATE_CREATE) {
    mState = TPIMgr_PluginWrapper::STATE_INIT;
    ret = true;
  }
  return ret;
}

bool TPIMgr_PluginWrapper::uninitSession() {
  bool ret = false;
  if (mState == TPIMgr_PluginWrapper::STATE_INIT) {
    mState = TPIMgr_PluginWrapper::STATE_UNINIT;
    ret = true;
  }
  return ret;
}

bool TPIMgr_PluginWrapper::initNode(T_NodeID nodeID,
                                    const TPI_ConfigInfo& config) {
  bool ret = false;
  if (mState == TPIMgr_PluginWrapper::STATE_INIT) {
    Timer timer(MTRUE);
    T_ConfigParam configParam;
    initConfigParam(configParam, config);
    ret = mPluginMap[nodeID].init(nodeID, configParam);
    timer.stop();
    MY_LOGI("Plugin (%s) init %d ms", mPluginMap[nodeID].getName(),
            timer.getElapsed());
  }
  if (!ret) {
    MY_LOGW("init Plugin Node(%u) fail", nodeID);
  }
  return ret;
}

bool TPIMgr_PluginWrapper::uninitNode(T_NodeID nodeID) {
  bool ret = false;
  if (mState == TPIMgr_PluginWrapper::STATE_INIT) {
    ret = mPluginMap[nodeID].uninit(nodeID);
  }
  if (!ret) {
    MY_LOGW("uninit Plugin Node(%u) fail", nodeID);
  }
  return ret;
}

bool TPIMgr_PluginWrapper::genFrame(TPIOFrame& frame,
                                    const TPIOEntrySet& entrySet,
                                    const IMetadata* meta) {
  bool ret = true;
  T_Selection sel;
  std::shared_ptr<NSCam::IMetadata> metaPtr;

  sel = mPluginPool != NULL ? mPluginPool->createSelection() : NULL;
  metaPtr = meta ? std::make_shared<NSCam::IMetadata>(*meta) : NULL;
  if (mState == TPIMgr_PluginWrapper::STATE_INIT && sel != NULL &&
      metaPtr != NULL) {
    StringUtil str;
    frame.setID(++mFrameID);
    for (auto& info : mPluginMap) {
      if (!info.second.mInited && info.second.mPlugin != NULL &&
          info.second.mProperty.mWaitInitDone &&
          checkNodeExist(mSession, info.first) &&
          entrySet.count(toTPIOEntry(info.second.mSelection->mCfgJoinEntry))) {
        while (!info.second.mInited) {
          MY_LOGW("Plugin(%s) init undone, wait 5ms... "
                  "maybe performance issue or topology incorrect.",
                  info.second.getName());
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      }
      if (info.second.mInited && info.second.mSelection != NULL &&
          info.second.mPlugin != NULL) {
        bool run = true;
        MUINT32 entry = info.second.mSelection->mCfgJoinEntry;
        if (entry == NSPipelinePlugin::eJoinEntry_S_YUV ||
            entry == NSPipelinePlugin::eJoinEntry_S_PRE_YUV ||
            entry == NSPipelinePlugin::eJoinEntry_S_YUV_R ||
            entry == NSPipelinePlugin::eJoinEntry_S_DIV_2 ||
            entry == NSPipelinePlugin::eJoinEntry_S_ASYNC ||
            entry == NSPipelinePlugin::eJoinEntry_S_APP_REC ||
            entry == NSPipelinePlugin::eJoinEntry_S_APP_DISP) {
          if (info.second.mSelection->mCfgEnablePerFrameNegotiate) {
            initP2Selection(sel, metaPtr, info.second.mSelection);
            P2_CAM_TRACE_FMT_BEGIN(TRACE_ADVANCED, "TPI query(0x%x/%s)",
                                   info.first, info.second.mProperty.mName);
            info.second.mPlugin->negotiate(*sel);
            P2_CAM_TRACE_END(TRACE_ADVANCED);
            run = sel->mP2Run;
          }
          if (run) {
            frame.add(toTPIOEntry(entry), info.first);
          }
        }
        str.printf(" [%d/%s(%s)run=%d]", info.first, info.second.getName(),
                   info.second.getEntryName(), run);
      } else {
        ret &= false;
        MY_LOGD(" FalseCause [%d/%s(%s)] init undone",
         info.first, info.second.getName(), info.second.getEntryName());
      }
    }

    MY_LOGD("TPIFrame#%d(meta=%p)(preyuv=%d)(yuv=%d)(yuv2=%d)(async=%d)"
            "(repr_disp=%d)(repr_rec=%d):%s",
            mFrameID, meta,
            frame.needEntry(TPIOEntry::PRE_YUV),
            frame.needEntry(TPIOEntry::YUV),
            frame.needEntry(TPIOEntry::YUV_R),
            frame.needEntry(TPIOEntry::ASYNC),
            frame.needEntry(TPIOEntry::APP_DISP),
            frame.needEntry(TPIOEntry::APP_REC),
            str.c_str());
  }
  TRACE_FUNC_EXIT();
  return ret;
}

TPIMgr_PluginWrapper::T_Request TPIMgr_PluginWrapper::makeRequest(
    TPI_Meta meta[],
    size_t metaCount,
    TPI_Image img[],
    size_t imgCount,
    const TPI_EnqueInfo& enqueInfo) {
  T_Request request = mPluginPool->createRequest();
  initRequest(request);
  auto pPack = std::make_shared<TPI_NodePack>(enqueInfo.frame,
                                              enqueInfo.mParent);
  for (unsigned i = 0; i < metaCount; ++i) {
    fillMeta(request, meta[i]);
  }
  for (unsigned i = 0; i < imgCount; ++i) {
    fillBuffer(request, img[i], pPack, enqueInfo.mCB);
  }
  return request;
}

void TPIMgr_PluginWrapper::fillExtraInfo(T_Request& request,
                                    const TPI_EnqueInfo& enqueInfo) {
  request->mRequestNo = enqueInfo.frame;
  request->mMWRequestNo = enqueInfo.mMWRequestNo;
  request->mMWFrameNo = enqueInfo.mMWFrameNo;
  request->mMasterID = enqueInfo.masterID;
  request->mTimestamp = enqueInfo.mTimestamp;
  request->mWarpOutSize1 = enqueInfo.mWarpOutSizeA;
  request->mWarpOutSize2 = enqueInfo.mWarpOutSizeB;
  request->mTPIReqInfo = enqueInfo.mTPIReqInfo;
  request->mIsFlushing = enqueInfo.mIsFlushing;
  request->mDynamicRangeProfile = enqueInfo.mDynamicRangeProfile;
}

bool TPIMgr_PluginWrapper::enqueNode(T_NodeID nodeID,
                                     const TPI_EnqueInfo& enqueInfo,
                                     TPI_Meta meta[],
                                     size_t metaCount,
                                     TPI_Image img[],
                                     size_t imgCount,
                                     TPI_Data& data,
                                     char* traceName) {
  bool ret = false;
  char naming[80] = {0};
  int res = snprintf(naming, sizeof(naming), "%s_%s",
      traceName ? traceName : "enqueNode", "plugin");
  MY_LOGE_IF((res < 0), "allocate buf snprintf FAIL!");
  TRACE_FUNC("+ node:%d frame:%d", nodeID, enqueInfo.frame);
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, naming);
  if (mState == TPIMgr_PluginWrapper::STATE_INIT) {
    T_Plugin plugin = mPluginMap[nodeID].mPlugin;
    if (plugin != NULL) {
      T_Request request;
      request = makeRequest(meta, metaCount, img, imgCount, enqueInfo);
      fillExtraInfo(request, enqueInfo);
      if (plugin->process(request)) {
        ret = true;
        updateResult(request, img, imgCount, data);
      }
    }
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  TRACE_FUNC("- node:%d frame:%d ret:%d", nodeID, enqueInfo.frame, ret);
  return ret;
}

bool TPIMgr_PluginWrapper::getSessionInfo(TPI_Session& session) const {
  bool ret = false;
  if (mState != STATE_IDLE && mState != STATE_DESTROY) {
    session = mSession;
    ret = true;
  }
  return ret;
}

unsigned TPIMgr_PluginWrapper::generateSessionID() {
  static std::atomic<unsigned> sSessionID(0);
  return sSessionID++;
}

bool TPIMgr_PluginWrapper::checkSession(const TPI_Session& session) const {
  bool ret = true;
  if (session.mMgrVersion != TPI_VERSION ||
      session.mClientVersion != TPI_VERSION) {
    MY_LOGE("Invalid API VERSION");
    ret = false;
  } else if (session.mScenario == TPI_SCENARIO_UNKNOWN) {
    MY_LOGE("Invalid scenario");
    ret = false;
  } else if (session.mNodeInfoListCount > TPI_NODE_INFO_LIST_SIZE ||
             session.mPathInfoListCount > TPI_PATH_INFO_LIST_SIZE) {
    MY_LOGE("Invalid info list count");
    ret = false;
  }
  for (size_t i = 0; i < session.mNodeInfoListCount; ++i) {
    (void)session.mNodeInfoList[i];
  }
  for (size_t i = 0; i < session.mPathInfoListCount; ++i) {
    (void)session.mPathInfoList[i];
  }
  return ret;
}

bool isDualPlugin(MUINT64 plugin) {
  return !!(plugin & (NSPipelinePlugin::MTK_FEATURE_BOKEH |
                      NSPipelinePlugin::TP_FEATURE_BOKEH |
                      NSPipelinePlugin::MTK_FEATURE_DUAL_YUV |
                      NSPipelinePlugin::TP_FEATURE_DUAL_YUV |
                      NSPipelinePlugin::MTK_FEATURE_DUAL_HWDEPTH |
                      NSPipelinePlugin::TP_FEATURE_DUAL_HWDEPTH |
                      NSPipelinePlugin::MTK_FEATURE_SATEIS));
}

void TPIMgr_PluginWrapper::createPluginSession(
            const TPI_SessionInfo& tpiSessionInfo) {
  TRACE_FUNC_ENTER();
  PPUtil::AutoLog slog(MAKE_PRINTER_I());
  mPluginPool = T_PluginType::getInstance(
      tpiSessionInfo.tpiCustomConfig.mUniqueKey);
  if (mPluginPool != NULL) {
    T_NodeID id = 0;  // must be between 0~1000
    int providerIndex = 0;
    std::shared_ptr<NSCam::IMetadata> appMetaPtr =
        std::make_shared<NSCam::IMetadata>(tpiSessionInfo.appMeta);
    for (auto& plugin : mPluginPool->getProviders(tpiSessionInfo.masks)) {
      ++id;
      T_Selection sel;
      T_Selection sel_r;
      T_Property prop = plugin->property();
      T_Property prop_r;
      bool dual = isDualPlugin(prop.mFeatures);
      bool match = !!(prop.mFeatures & tpiSessionInfo.masks);
      bool run = false;
      print(slog, prop, "+", id, dual, match, run);
      if (match) {
        sel = mPluginPool->createSelection();
        initCfgSelection(sel, appMetaPtr, tpiSessionInfo.halMetaMap,
                         tpiSessionInfo.camInfos);
        configSelection(sel, tpiSessionInfo);
        if (prop.mTPIMode == 1 &&
            !tpiSessionInfo.tpiCustomConfig.mPreTPI.mIsRun) {
          ++providerIndex;
          continue;
        }
        plugin->negotiate(*sel);

        checkPropertyConfig(sel, prop, tpiSessionInfo.tpiCustomConfig);
        // If FOVA is on, pathHint needs to be ePath_P
        if (sel->mCfgRun) {
          run = true;
          switch (sel->mPathHint) {
            case NSPipelinePlugin::ePath_P: {
              mPluginMap[id] = PluginInfo(plugin, prop, sel);
              break;
            }
            case NSPipelinePlugin::ePath_R: {
              // change to another path
              sel->mIsRecordPath = true;
              plugin->negotiate(*sel);
              checkRecPropertyConfig(sel, prop);
              mPluginMap[id] = PluginInfo(plugin, prop, sel);
              break;
            }
            case NSPipelinePlugin::ePath_P_R: {
              mPluginMap[id] = PluginInfo(plugin, prop, sel);
              sel_r = mPluginPool->createSelection();
              initCfgSelection(sel_r, appMetaPtr, tpiSessionInfo.halMetaMap,
                               tpiSessionInfo.camInfos);
              configSelection(sel_r, tpiSessionInfo);
              auto plugin_2nd =
                        mPluginPool->createPluginByIndex(providerIndex);
              prop_r = plugin_2nd->property();
              sel_r->mIsRecordPath = true;
              plugin_2nd->negotiate(*sel_r);
              checkRecPropertyConfig(sel_r, prop_r);
              // add record one
              ++id;
              mPluginMap[id] = PluginInfo(plugin_2nd, prop_r, sel_r);
              break;
            }
            default:
              break;
          }
        }
      }
      print(slog, prop, "-", id, dual, match, run);
      if (match && run) {
        print(slog, sel);
        if (sel->mCfgJoinEntry == NSPipelinePlugin::eJoinEntry_S_DIV_2) {
          slog.print("Property Magin[%d]- Qcount=[%d] - Ratio[%.3f]",
              prop.mMargin, prop.mQueueCount, tpiSessionInfo.marginRatio);
        }
        if (sel->mPathHint == NSPipelinePlugin::ePath_P_R) {
          slog.print("negotiate[ID:%d] name=[%s] : 2nd Plugin", id, prop.mName);
          print(slog, sel_r);
        }
      }
      ++providerIndex;
    }
  }
  TRACE_FUNC_EXIT();
}

void TPIMgr_PluginWrapper::fillInSession(TPI_Session& session,
                        const TPI_SessionInfo& tpiSessionInfo) {
  (void) session;
  mSession.mSessionID = generateSessionID();
  mSession.mLogicalSensorID = tpiSessionInfo.mainSensorID;
  mSession.mScenario = TPI_SCENARIO_STREAMING_SINGLE;
  mSession.mMaxRawWidth = tpiSessionInfo.maxRawSize.w;
  mSession.mMaxRawHeight = tpiSessionInfo.maxRawSize.h;
  mSession.mMaxOutWidth = tpiSessionInfo.maxOutSize.w;
  mSession.mMaxOutHeight = tpiSessionInfo.maxOutSize.h;
  mSession.mDisplayWidth = tpiSessionInfo.displaySize.w;
  mSession.mDisplayHeight = tpiSessionInfo.displaySize.h;
  mSession.mVideoWidth = tpiSessionInfo.videoSize.w;
  mSession.mVideoHeight = tpiSessionInfo.videoSize.h;
  mSession.mRecordWidth = tpiSessionInfo.recordSize.w;
  mSession.mRecordHeight = tpiSessionInfo.recordSize.h;
  mSession.mScaledDisplayWidth = tpiSessionInfo.scaledDisplaySize.w;
  mSession.mScaledDisplayHeight = tpiSessionInfo.scaledDisplaySize.h;
  mSession.mIs4k2k = tpiSessionInfo.is4k2k;
}

void TPIMgr_PluginWrapper::configSelection(
    const T_Selection& sel,
    const TPI_SessionInfo& tpiSessionInfo) {
  const std::vector<MUINT32>& allSensorIDs = tpiSessionInfo.allSensorIDs;
  const NSPipelinePlugin::TPICustomConfig& tpiCustomConfig =
      tpiSessionInfo.tpiCustomConfig;
  TRACE_FUNC_ENTER();
  if (sel != NULL) {
    sel->mCfgInfo.mMaxOutSize =
        MSize(mSession.mMaxOutWidth, mSession.mMaxOutHeight);
    sel->mCfgInfo.mStreamingSize =
        MSize(mSession.mMaxRawWidth, mSession.mMaxRawHeight);
    sel->mCfgInfo.mDisplayDataSpace = tpiSessionInfo.displayDataSpace;
    sel->mCfgInfo.mRecordDataSpace = tpiSessionInfo.recordDataSpace;
    sel->mCfgInfo.mDisplaySize =
        MSize(mSession.mDisplayWidth, mSession.mDisplayHeight);
    sel->mCfgInfo.mVideoSize =
        MSize(mSession.mVideoWidth, mSession.mVideoHeight);
    sel->mCfgInfo.mRecordSize =
        MSize(mSession.mRecordWidth, mSession.mRecordHeight);
    sel->mCfgInfo.mScaledDisplaySize =
        MSize(mSession.mScaledDisplayWidth, mSession.mScaledDisplayHeight);
    sel->mAllSensorIDs = allSensorIDs;
    sel->mTPICustomConfig = tpiCustomConfig;
    sel->mIsInlineFlow = tpiSessionInfo.isInlineFlow;
    sel->mFPS = tpiSessionInfo.fps;
    sel->mIsHdr10 = tpiSessionInfo.isHdr10;
  }
  TRACE_FUNC_EXIT();
}

void TPIMgr_PluginWrapper::disableCropInput(T_Selection& sel,
                                                const T_Property& prop) {
  if (sel->mCfgCropInput) {
    MY_LOGW("Plugin(%s) can't use cropInput"
            "cropInput (%d)",
            prop.mName,
            sel->mCfgCropInput);
    sel->mCfgCropInput = false;
  }
}

void TPIMgr_PluginWrapper::disableWarpUsed(T_Selection& sel,
                                                const T_Property& prop) {
  if (sel->mOBufferWarp1.getRequired() ||
      sel->mOBufferWarp2.getRequired() ||
      sel->mOBufferWarpP.getRequired() ||
      sel->mOBufferWarpR.getRequired()) {
    MY_LOGW("Plugin(%s) can't use warpmap if disable mIsNeedWarp."
            "mOBufferWarp1 %d, mOBufferWarp2 %d"
            "mOBufferWarpP %d, mOBufferWarpR %d",
            prop.mName,
            sel->mOBufferWarp1.getRequired(),
            sel->mOBufferWarp2.getRequired(),
            sel->mOBufferWarpP.getRequired(),
            sel->mOBufferWarpR.getRequired());
    sel->mOBufferWarp1.setRequired(MFALSE);
    sel->mOBufferWarp2.setRequired(MFALSE);
    sel->mOBufferWarpP.setRequired(MFALSE);
    sel->mOBufferWarpR.setRequired(MFALSE);
  }
}

void TPIMgr_PluginWrapper::disableSpecifiedSize(T_Selection& sel,
                                                const T_Property& prop) {
  if ((sel->mIBufferMain1.getRequired()
      && !!sel->mIBufferMain1.getSpecifiedSize())
    ||(sel->mIBufferMain2.getRequired()
      && !!sel->mIBufferMain2.getSpecifiedSize())
    ||(sel->mOBufferMain1.getRequired()
      && !!sel->mOBufferMain1.getSpecifiedSize())
    ||(sel->mOBufferMain2.getRequired()
      && !!sel->mOBufferMain2.getSpecifiedSize())) {
    MY_LOGW("Plugin(%s) can't setSpecifiedSize."
      "mIBufferMain1 %d, mIBufferMain2 %d, "
      "mOBufferMain1 %d, mOBufferMain2 %d",
      prop.mName,
      !!sel->mIBufferMain1.getSpecifiedSize(),
      !!sel->mIBufferMain2.getSpecifiedSize(),
      !!sel->mOBufferMain1.getSpecifiedSize(),
      !!sel->mOBufferMain2.getSpecifiedSize());

      sel->mIBufferMain1.setSpecifiedSize(MSize());
      sel->mIBufferMain2.setSpecifiedSize(MSize());
      sel->mOBufferMain1.setSpecifiedSize(MSize());
      sel->mOBufferMain2.setSpecifiedSize(MSize());
  }
}

void TPIMgr_PluginWrapper::disableOutputMetadata(T_Selection& sel,
                                                 const T_Property& prop) {
  if (sel->mOMetadataHal.getRequired() ||
      sel->mOMetadataApp.getRequired()) {
    MY_LOGW("Plugin(%s) can't use mOMetadata if it's record path."
            "mOMetadataHal %d, mOMetadataApp %d",
            prop.mName,
            sel->mOMetadataHal.getRequired(),
            sel->mOMetadataApp.getRequired());
    sel->mOMetadataHal.setRequired(MFALSE);
    sel->mOMetadataApp.setRequired(MFALSE);
  }
}

void TPIMgr_PluginWrapper::checkPostPropertyConfig(T_Selection& sel,
                                                const T_Property& prop) {
  if (sel->mCfgRun) {
    if (prop.mIsNeedWarp) {
      // use warp and not allowed setSpecifiedSize
      disableSpecifiedSize(sel, prop);
      disableCropInput(sel, prop);
    } else {
      disableWarpUsed(sel, prop);
    }
  }
}

void TPIMgr_PluginWrapper::checkPrePropertyConfig(T_Selection& sel,
                                                const T_Property& prop,
            const NSPipelinePlugin::TPICustomConfig& tpiCustomConfig) {
  MBOOL supportPreTPIWarping =
        ((tpiCustomConfig.mPreTPIWarpRule == NSPipelinePlugin::ONP2Node) ||
        (tpiCustomConfig.mPreTPIWarpRule == NSPipelinePlugin::ONWarpNode));
  if (prop.mInitRun && sel->mCfgRun) {
    // pretpi not allow setSpecifiedSize
    disableSpecifiedSize(sel, prop);
    // pretpi not allow shareInput
    if (sel->mCfgSharedInput) {
      MY_LOGW("pretpi Plugin(%s) can't enable mCfgSahredInput", prop.mName);
      sel->mCfgSharedInput = MFALSE;
    }

    if (!prop.mIsNeedWarp || !supportPreTPIWarping) {
      disableWarpUsed(sel, prop);
    }
  }
}

void TPIMgr_PluginWrapper::checkPropertyConfig(T_Selection& sel,
                                          const T_Property& prop,
            const NSPipelinePlugin::TPICustomConfig& tpiCustomConfig) {
  TRACE_FUNC_ENTER();
  if (sel != NULL) {
    if (!prop.mInitRun && sel->mCfgRun &&
        prop.mTPIMode == NSCam::NSPipelinePlugin::PRE_TPI) {
      MY_LOGW("Plugin(%s): sel->mCfgRun(%d) != propperty.mInitRun(%d)",
        prop.mName, sel->mCfgRun, prop.mInitRun);
      sel->mCfgRun = MFALSE;
    }
    switch (prop.mTPIMode) {
      case NSCam::NSPipelinePlugin::POST_TPI:
      {
        checkPostPropertyConfig(sel, prop);
        break;
      }
      case NSCam::NSPipelinePlugin::PRE_TPI:
      {
        checkPrePropertyConfig(sel, prop, tpiCustomConfig);
        break;
      }
      case NSCam::NSPipelinePlugin::AUTO_MODE:
      {
        if (mSession.mIs4k2k &&
            !!(prop.mFeatures & NSPipelinePlugin::MTK_FEATURE_EIS)) {
          sel->mCfgJoinEntry = NSPipelinePlugin::eJoinEntry_S_PRE_YUV;
          checkPrePropertyConfig(sel, prop, tpiCustomConfig);
        } else {  // Post TPI
          sel->mCfgJoinEntry =
                !!(prop.mFeatures & NSPipelinePlugin::MTK_FEATURE_EIS) ?
                                  NSPipelinePlugin::eJoinEntry_S_DIV_2 :
                                  NSPipelinePlugin::eJoinEntry_S_YUV;
          checkPostPropertyConfig(sel, prop);
        }
        MY_LOGD("name:%s run auto mode -->Entry(%s)",
              prop.mName, toEntryName(sel->mCfgJoinEntry));
        break;
      }
      default:
        break;
    }
  }
  TRACE_FUNC_EXIT();
}

void TPIMgr_PluginWrapper::checkRecPropertyConfig(T_Selection& sel,
                                            const T_Property& prop) {
  TRACE_FUNC_ENTER();
  if (sel != NULL) {
    if (sel->mCfgRun) {
      disableOutputMetadata(sel, prop);
    }
  }
  TRACE_FUNC_EXIT();
}

void TPIMgr_PluginWrapper::destroyPluginSession() {
  for (auto& info : mPluginMap) {
    info.second.uninit(info.first);
    info.second.mPlugin = NULL;
  }
  mPluginMap.clear();
  mPluginPool = NULL;
}

void TPIMgr_PluginWrapper::convertPluginToSession() {
  NodeIDList yuvList;
  NodeIDList yuvList2;
  NodeIDList asyncList;
  NodeIDList dispList;
  NodeIDList metaList;
  NodeIDList divList;
  NodeIDList preYuvList;
  NodeIDList reprDispList;
  NodeIDList reprRecList;

  for (const auto& info : mPluginMap) {
    if (info.second.mSelection != NULL) {
      switch (info.second.mSelection->mCfgJoinEntry) {
        case NSPipelinePlugin::eJoinEntry_S_YUV:
          yuvList.push_back(info.first);
          break;
        case NSPipelinePlugin::eJoinEntry_S_YUV_R:
          yuvList2.push_back(info.first);
          break;
        case NSPipelinePlugin::eJoinEntry_S_PRE_YUV:
          preYuvList.push_back(info.first);
          break;
        case NSPipelinePlugin::eJoinEntry_S_ASYNC:
          asyncList.push_back(info.first);
          break;
        case NSPipelinePlugin::eJoinEntry_S_DISP_ONLY:
          dispList.push_back(info.first);
          break;
        case NSPipelinePlugin::eJoinEntry_S_META_ONLY:
          metaList.push_back(info.first);
          break;
        case NSPipelinePlugin::eJoinEntry_S_DIV_2:
          divList.push_back(info.first);
          break;
        case NSPipelinePlugin::eJoinEntry_S_APP_DISP:
          reprDispList.push_back(info.first);
          break;
        case NSPipelinePlugin::eJoinEntry_S_APP_REC:
          reprRecList.push_back(info.first);
          break;
        default:
          break;
      }
    }
  }

  if (divList.size() > 1) {
    MY_LOGW("Entry:%s count(%zu) exceeds limit(1), skip",
            toEntryName(NSPipelinePlugin::eJoinEntry_S_DIV_2), divList.size());
    divList.clear();
  }
  if (yuvList2.size() && divList.size()) {
    MY_LOGW("DIV path is not allowed to be used while YUV_R path has node!");
    divList.clear();
  }
  // TODO(TPI) : Check if fova is on, yuvR need to be empty. (from mSession)
  MY_LOGD("YUVR Count: (%zu)", yuvList2.size());
  build(mSession, mPluginMap, PathType::YUV, yuvList, divList);
  build(mSession, mPluginMap, PathType::YUV_R, yuvList2);
  build(mSession, mPluginMap, PathType::PRE_YUV, preYuvList);
  build(mSession, mPluginMap, PathType::ASYNC, asyncList);
  build(mSession, mPluginMap, PathType::DISP, dispList);
  build(mSession, mPluginMap, PathType::META, metaList);
  build(mSession, mPluginMap, PathType::APP_DISP, reprDispList);
  build(mSession, mPluginMap, PathType::APP_REC, reprRecList);
}

void TPIMgr_PluginWrapper::updateResult(const T_Request& request,
                                        TPI_Image img[],
                                        size_t imgCount,
                                        TPI_Data& data) {
  checkRequest(request);
  for (unsigned i = 0; i < imgCount; ++i) {
    updateImageInfo(request, img[i]);
  }
  updateData(request, data);
}

void TPIMgr_PluginWrapper::initRequest(T_Request& request) {
  request->mOQueueCmd = NSPipelinePlugin::eJoinQueueCmd_NONE;
}

void TPIMgr_PluginWrapper::fillMeta(T_Request& request, const TPI_Meta& meta) {
  switch (meta.mMetaID) {
    case TPI_META_ID_MTK_IN_APP:
      request->mIMetadataApp = makeMetaHandle(meta);
      break;
    case TPI_META_ID_MTK_IN_P1_APP:
      request->mIMetadataDynamic1 = makeMetaHandle(meta);
      break;
    case TPI_META_ID_MTK_IN_P1_HAL:
      request->mIMetadataHal1 = makeMetaHandle(meta);
      break;
    case TPI_META_ID_MTK_IN_P1_APP_2:
      request->mIMetadataDynamic2 = makeMetaHandle(meta);
      break;
    case TPI_META_ID_MTK_IN_P1_HAL_2:
      request->mIMetadataHal2 = makeMetaHandle(meta);
      break;
    case TPI_META_ID_MTK_IN_P1_APP_3:
      request->mIMetadataDynamic3 = makeMetaHandle(meta);
      break;
    case TPI_META_ID_MTK_IN_P1_HAL_3:
      request->mIMetadataHal3 = makeMetaHandle(meta);
      break;
    case TPI_META_ID_MTK_OUT_P2_APP:
      request->mOMetadataApp = makeMetaHandle(meta);
      break;
    case TPI_META_ID_MTK_OUT_P2_HAL:
      request->mOMetadataHal = makeMetaHandle(meta);
      break;
    default:
      break;
  }
}

void TPIMgr_PluginWrapper::fillBuffer(T_Request& request,
                                      const TPI_Image& img,
                                      TPI_NodePackPtr pPack,
                                      T_Callback cb) {
  switch (img.mBufferID) {
    case TPI_BUFFER_ID_MTK_YUV:
      request->mIBufferMain1 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferMain1_Info);
      break;
    case TPI_BUFFER_ID_MTK_YUV_SCALE:
      request->mIBufferScale1 = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_YUV_2:
      request->mIBufferMain2 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferMain2_Info);
      break;
    case TPI_BUFFER_ID_MTK_YUV_SCALE_2:
      request->mIBufferScale2 = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_YUV_3:
      request->mIBufferMain3 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferMain3_Info);
      break;
    case TPI_BUFFER_ID_MTK_YUV_SCALE_3:
      request->mIBufferScale3 = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_DEPTH:
      request->mIBufferDepth = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferDepth_Info);
      break;
    case TPI_BUFFER_ID_MTK_DEPTH_INTENSITY:
      // request->mIBufferDepthIntensity = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_FULL_FOV_1:
      request->mIBufferFull1 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferFull1_Info);
      break;
    case TPI_BUFFER_ID_MTK_FULL_FOV_2:
      request->mIBufferFull2 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferFull2_Info);
      break;
    case TPI_BUFFER_ID_MTK_FULL_FOV_3:
      request->mIBufferFull3 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferFull3_Info);
      break;
    case TPI_BUFFER_ID_MTK_FE_1:
      request->mIBufferFE1 = makeFEBufferHandle(img, pPack, cb);
      initImageInfo(img, request->mIBufferFE1_Info);
      break;
    case TPI_BUFFER_ID_MTK_FE_2:
      request->mIBufferFE2 = makeFEBufferHandle(img, pPack, cb);
      initImageInfo(img, request->mIBufferFE2_Info);
      break;
    case TPI_BUFFER_ID_MTK_FE_3:
      request->mIBufferFE3 = makeFEBufferHandle(img, pPack, cb);
      initImageInfo(img, request->mIBufferFE3_Info);
      break;
    case TPI_BUFFER_ID_MTK_PURE:
      // request->mIBufferMain1 = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_PURE_2:
      // request->mIBufferMain1 = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_OUT_YUV:
      request->mOBufferMain1 = makeBufferHandle(img);
      initImageInfo(img, request->mOBufferMain1_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_YUV_SCALE:
      request->mOBufferScale1 = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_YUV_EXT:
      request->mIBufferExt1 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferMain1Ext_Info);
      break;
    case TPI_BUFFER_ID_MTK_YUV_EXT_SCALE:
      request->mIBufferExtScale1 = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_OUT_YUV_2:
      request->mOBufferMain2 = makeBufferHandle(img);
      initImageInfo(img, request->mOBufferMain2_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_YUV_SCALE_2:
      request->mOBufferScale2 = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_YUV_EXT_2:
      request->mIBufferExt2 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferMain2Ext_Info);
      break;
    case TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_2:
      request->mIBufferExtScale2 = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_YUV_EXT_3:
      request->mIBufferExt3 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferMain3Ext_Info);
      break;
    case TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_3:
      request->mIBufferExtScale3 = makeBufferHandle(img);
      break;
    case TPI_BUFFER_ID_MTK_WARP:
      request->mIBufferWarp1 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferWarp1_Info);
      break;
    case TPI_BUFFER_ID_MTK_WARP_2:
      request->mIBufferWarp2 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferWarp2_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_WARP:
      request->mOBufferWarp1 = makeBufferHandle(img);
      initImageInfo(img, request->mOBufferWarp1_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_WARP_2:
      request->mOBufferWarp2 = makeBufferHandle(img);
      initImageInfo(img, request->mOBufferWarp2_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_DISPLAY:
      request->mOBufferDisplay = makeBufferHandle(img);
      initImageInfo(img, request->mOBufferDisplay_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_RECORD:
      request->mOBufferRecord = makeBufferHandle(img);
      initImageInfo(img, request->mOBufferRecord_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_VSS:
      request->mOBufferVSS = makeBufferHandle(img);
      initImageInfo(img, request->mOBufferVSS_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_THUMBNAIL:
      request->mOBufferThumbnail = makeBufferHandle(img);
      initImageInfo(img, request->mOBufferThumbnail_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_WARP_P:
      request->mOBufferWarpP = makeBufferHandle(img);
      initImageInfo(img, request->mOBufferWarpP_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_WARP_R:
      request->mOBufferWarpR = makeBufferHandle(img);
      initImageInfo(img, request->mOBufferWarpR_Info);
      break;
    case TPI_BUFFER_ID_MTK_TCCSO_1:
      request->mIBufferTCCSO1 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferTCCSO1_Info);
      break;
    case TPI_BUFFER_ID_MTK_TCCSO_2:
      request->mIBufferTCCSO2 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferTCCSO2_Info);
      break;
    case TPI_BUFFER_ID_MTK_TCCSO_3:
      request->mIBufferTCCSO3 = makeBufferHandle(img);
      initImageInfo(img, request->mIBufferTCCSO3_Info);
      break;
    default:
      break;
  }
}

void TPIMgr_PluginWrapper::initImageInfo(const TPI_Image& img,
                                         JoinImageInfo& info) {
  info.mISensorID = img.mViewInfo.mSensorID;
  info.mISensorSize = img.mViewInfo.mSensorSize;
  info.mISensorClip = img.mViewInfo.mSensorClip;

  info.mISrcZoomROI = img.mViewInfo.mSrcZoomROI;
  info.mISrcZoomROI2 = img.mViewInfo.mSrcZoomROI2;

  info.mOSrcImageID = NSPipelinePlugin::eJoinImageID_DEFAULT;
  info.mOSrcImageClip = img.mViewInfo.mSrcImageClip;
  info.mODstImageClip = img.mViewInfo.mDstImageClip;
  info.mODstZoomROI = img.mViewInfo.mDstZoomROI;

  info.mOUseSrcImageBuffer = false;
}

void TPIMgr_PluginWrapper::checkRequest(const T_Request& request) {
  auto isValid = [](const MSizeF& size) -> bool {
    return size.w > 0.0f && size.h > 0.0f;
  };

  if (request->mOBufferWarp1 != NULL) {
    if (!isValid(request->mOBufferWarp1_Info.mODstZoomROI.s)) {
      request->mOBufferWarp1_Info.mODstZoomROI
          = request->mOBufferMain1_Info.mODstZoomROI;
    }
    request->mOBufferMain1_Info.mODstZoomROI = MRectF();
    request->mOBufferMain1_Info.mODstImageClip.s = MSizeF();
  }
  if (request->mOBufferWarp2 != NULL) {
    if (!isValid(request->mOBufferWarp2_Info.mODstZoomROI.s)) {
      request->mOBufferWarp2_Info.mODstZoomROI
          = request->mOBufferMain2 ? request->mOBufferMain2_Info.mODstZoomROI
                                   : request->mOBufferMain1_Info.mODstZoomROI;
    }
    request->mOBufferMain2_Info.mODstZoomROI = MRectF();
    request->mOBufferMain2_Info.mODstImageClip.s = MSizeF();
  }
}

void TPIMgr_PluginWrapper::updateImageInfo(const T_Request& request,
                                           TPI_Image& img) {
  switch (img.mBufferID) {
    case TPI_BUFFER_ID_MTK_OUT_YUV:
      updateImageInfo(img, request->mOBufferMain1_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_YUV_2:
      updateImageInfo(img, request->mOBufferMain2_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_WARP:
      updateImageInfo(img, request->mOBufferWarp1_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_WARP_2:
      updateImageInfo(img, request->mOBufferWarp2_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_DISPLAY:
      updateImageInfo(img, request->mOBufferDisplay_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_RECORD:
      updateImageInfo(img, request->mOBufferRecord_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_VSS:
      updateImageInfo(img, request->mOBufferVSS_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_THUMBNAIL:
      updateImageInfo(img, request->mOBufferThumbnail_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_WARP_P:
      updateImageInfo(img, request->mOBufferWarpP_Info);
      break;
    case TPI_BUFFER_ID_MTK_OUT_WARP_R:
      updateImageInfo(img, request->mOBufferWarpR_Info);
      break;
    default:
      break;
  }
}

TPI_BUFFER_ID_MTK toSrcImageID(NSPipelinePlugin::JoinImageID srcId) {
  switch (srcId) {
    case NSPipelinePlugin::eJoinImageID_MAIN1:
      return TPI_BUFFER_ID_MTK_YUV;
    case NSPipelinePlugin::eJoinImageID_MAIN2:
      return TPI_BUFFER_ID_MTK_YUV_2;
    case NSPipelinePlugin::eJoinImageID_MAIN3:
      return TPI_BUFFER_ID_MTK_YUV_3;
    case NSPipelinePlugin::eJoinImageID_EXT1:
      return TPI_BUFFER_ID_MTK_YUV_EXT;
    case NSPipelinePlugin::eJoinImageID_EXT2:
      return TPI_BUFFER_ID_MTK_YUV_EXT_2;
    case NSPipelinePlugin::eJoinImageID_EXT3:
      return TPI_BUFFER_ID_MTK_YUV_EXT_3;
    case NSPipelinePlugin::eJoinImageID_FULL1:
      return TPI_BUFFER_ID_MTK_FULL_FOV_1;
    case NSPipelinePlugin::eJoinImageID_FULL2:
      return TPI_BUFFER_ID_MTK_FULL_FOV_2;
    case NSPipelinePlugin::eJoinImageID_FULL3:
      return TPI_BUFFER_ID_MTK_FULL_FOV_3;
    default:
      return TPI_BUFFER_ID_UNKNOWN;
  }
}

void TPIMgr_PluginWrapper::updateImageInfo(TPI_Image& img,
                                           const JoinImageInfo& info) {
  img.mUseSrcImageBuffer = info.mOUseSrcImageBuffer;
  TRACE_FUNC("img(%s) mUseSrcImageBuffer(%d) mOSrcImageID(%d) mIsQueued %d",
              toBufferName(img.mBufferID),
              img.mUseSrcImageBuffer,
              info.mOSrcImageID, info.mIsQueued);

  img.mViewInfo.mSrcImageID = toSrcImageID(info.mOSrcImageID);
  if (img.mViewInfo.mSrcImageID == TPI_BUFFER_ID_UNKNOWN) {
    MY_LOGW_IF(img.mUseSrcImageBuffer,
               "img(%s) use Src img replace, but unknown srcImgId(%d), "
               "ignore src inplace!!",
               toBufferName(img.mBufferID), info.mOSrcImageID);
    img.mUseSrcImageBuffer = MFALSE;
  }

  TRACE_FUNC("img(%s).mViewInfo.mSrcImageID = (%s)",
          toBufferName(img.mBufferID), toBufferName(img.mViewInfo.mSrcImageID));
  img.mViewInfo.mSrcImageClip = info.mOSrcImageClip;
  img.mViewInfo.mDstImageClip = info.mODstImageClip;
  img.mViewInfo.mDstZoomROI = info.mODstZoomROI;
  img.mViewInfo.mWarpOutSize = info.mOWarpOutSize;
  img.mIsQueued = info.mIsQueued;
}

TPI_DATA_QUEUE_CMD toQueueCmd(NSPipelinePlugin::JoinQueueCmd cmd) {
  switch (cmd) {
    case NSPipelinePlugin::eJoinQueueCmd_NONE:
      return TPI_DATA_QUEUE_CMD_NONE;
    case NSPipelinePlugin::eJoinQueueCmd_PUSH:
      return TPI_DATA_QUEUE_CMD_PUSH;
    case NSPipelinePlugin::eJoinQueueCmd_PUSH_POP:
      return TPI_DATA_QUEUE_CMD_PUSH_POP;
    case NSPipelinePlugin::eJoinQueueCmd_POP_ALL:
      return TPI_DATA_QUEUE_CMD_POP_ALL;
    case NSPipelinePlugin::eJoinQueueCmd_FLUSH:
      return TPI_DATA_QUEUE_CMD_FLUSH;
    default:
      return TPI_DATA_QUEUE_CMD_NONE;
  }
}

void TPIMgr_PluginWrapper::updateData(const T_Request& request,
                                      TPI_Data& data) {
  data.mQueueCmd = toQueueCmd(request->mOQueueCmd);
  data.mLoseLessCrop = request->mLoseLessCrop;
  TRACE_FUNC("frame:%d CMD:%d", request->mRequestNo, data.mQueueCmd);
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
