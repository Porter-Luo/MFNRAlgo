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

// define
#define LOG_TAG "AihdrPlugin"

// header
// mtkcam-interfaces
#include <mtkcam-interfaces/utils/std/Time.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/feature/bsscore/IBssProvider.h>

#include <tuning_mapping/cam_idx_struct_ext.h>

// mtkcam-core
#include <memory>
#include <atomic>
#include <utility>
#include <vector>

#include "./log.h"

#include "include/AihdrPlugin.h"

// alias
using NSCam::aicapture::AihdrCtrler;
using Property   = NSCam::NSPipelinePlugin::MultiFramePlugin::Property;
using Selection  = NSCam::NSPipelinePlugin::MultiFramePlugin::Selection;
using RequestPtr = NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr;
using RequestCallbackPtr =
    NSCam::NSPipelinePlugin::MultiFramePlugin::RequestCallback::Ptr;

using NSCam::NSPipelinePlugin::ISP_HIDL_STAGE_DISABLED;

/* add using for namespace NSCam */
using NSCam::MSize;
using NSCam::EImageFormat;
using NSCam::IMetadata;
using mcam::IImageBuffer;
using NSCam::Type2Type;

/* add using for namespace NSPipelinePlugin */
using NSCam::NSPipelinePlugin::MultiFrame;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::MetadataPtr;
using NSCam::NSPipelinePlugin::EImageSize;
using NSCam::NSPipelinePlugin::eImgSize_Full;
using NSCam::NSPipelinePlugin::eImgSize_Resized;
using NSCam::NSPipelinePlugin::eImgSize_Specified;
using NSCam::NSPipelinePlugin::ISP_HIDL_STAGE_DISABLED;
using NSCam::NSPipelinePlugin::ISP_HIDL_STAGE_REUEST_FRAME_FROM_CAMERA;
using NSCam::NSPipelinePlugin::ISP_HIDL_STAGE_PROCESS_FRAME_IN_ISP_HIDL;

static std::atomic<int> gShotCount = 0;

const Property&
AihdrPlugin::property() {
  CAM_ULOGM_APILIFE();

  static Property prop;
  static bool inited = false;

  if (!inited) {
    prop.mName = "MTK AIHDR";
    prop.mFeatures = NSCam::NSPipelinePlugin::MTK_FEATURE_AIHDR;
    prop.mThumbnailTiming = NSCam::NSPipelinePlugin::eTiming_Provider_01;
    prop.mPriority = NSCam::NSPipelinePlugin::ePriority_Highest;
    prop.mZsdBufferMaxNum = 7;     // maximum frames requirement
    prop.mNeedRrzoBuffer = MTRUE;  // rrzo requirement for BSS
    inited = true;
  }
  return prop;
}

bool
AihdrPlugin::negotiate(Selection& sel) {
  CAM_ULOGM_APILIFE();

  // TODO(MTK) consider ISP HIDL case
  switch (sel.mIspHidlStage) {
      case ISP_HIDL_STAGE_DISABLED:
        return negotiateHal(sel);
        break;
      case ISP_HIDL_STAGE_REUEST_FRAME_FROM_CAMERA:
        return negotiateIspHidlCamera(sel);
        break;
      case ISP_HIDL_STAGE_PROCESS_FRAME_IN_ISP_HIDL:
        return negotiateIspHidlHal(sel);
        break;
    default:
      ainrLogE("cannot handle mIspHidlStage:%d", sel.mIspHidlStage);
      break;
  }

  return false;
}

bool
AihdrPlugin::negotiateHal(Selection& sel) {
  // negotiate would be called N times, for 1st frame do:
  // 1. Create ctrler
  // 2. do determine()
  std::shared_ptr<AihdrCtrler> ctrler = nullptr;
  IMetadata* app_meta = sel.mIMetadataApp.getControl().get();
  IMetadata* hal_meta = sel.mIMetadataHal.getControl().get();
  MINT32 frame_idx = sel.mRequestIndex;

  if (frame_idx == 0) {
    MBOOL is_zsl = sel.mState.mZslRequest && sel.mState.mZslPoolReady;
    MINT32 preview_iso = sel.mState.mPredictIso;
    MINT32 preview_shutter = sel.mState.mPredictShutter;
    MINT32 unique_key = NSCam::Utils::TimeTool::getReadableTime();

    if (gShotCount > 1) {
      ainrLogW("No need to do AIHDR. ShotCount(%d)",
              gShotCount.load(std::memory_order_relaxed));
      return false;
    }

    // mfb mode
    auto mfb_mode = updateMfbMode(app_meta, is_zsl, sel.mState.mFlashFired);
    if (mfb_mode == NSCam::aicapture::kModeOff) {
      ainrLogW("App mode is not support aihdr");
      return false;
    }

    // create ctrl
    AihdrCtrler::Config cfg = {
      .preview_iso = preview_iso,
      .preview_shutter = preview_shutter,
      .unique_key = unique_key,
      .sensor_size = sel.mState.mSensorSize,
      .sensor_id = sel.mSensorId,
      .flash = sel.mState.mFlashFired,
      .is_rgbw = sel.mIsRGBWDualMode,
    };

    ctrler = AihdrCtrler::create(cfg);
    addCtrler(ctrler);

    ctrler->determine();

    if (ctrler->enable() == MTRUE) {
      ainrLogD("Enable AIHDR, frame_num:%d", ctrler->frame_cnt());
    } else {
      ainrLogD("Disable AIHDR");
      removeCtrler(ctrler->unique_key());
      return false;
    }

    // only nZSL mode for AIHDR
    sel.mDecision.mZslEnabled = NSCam::ZslPolicy::eZslFlow_OFF;
    ainrLogD("zsl mode:%u flash:%u",
            sel.mDecision.mZslEnabled,
            sel.mState.mFlashFired);
  }

  // Frame 2~N is negotiated only when AIHDR enable
  ctrler = getLastCtrler();

  // config sel for 1~N frame
  sel.mRequestCount = ctrler->frame_cnt();

  // set input/output
  configInOutSel(sel, frame_idx);

  // set metadata
  if (sel.mIMetadataApp.getControl() != nullptr) {
    MetadataPtr pAppAddtional = std::make_shared<IMetadata>();
    MetadataPtr pHalAddtional = std::make_shared<IMetadata>();

    IMetadata* pAppMeta = pAppAddtional.get();
    IMetadata* pHalMeta = pHalAddtional.get();

    ctrler->updateEvBssToMeta(sel.mRequestIndex, pHalMeta);

    IMetadata::setEntry<MINT32>(pHalMeta, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
            ctrler->unique_key());

    // TODO(MTK) set AE param here

    // TODO(MTK) refactor for FD control
    IMetadata::setEntry<MUINT8>(
        pHalMeta, MTK_FEATURE_FD_MODE, MTK_FEATURE_FD_MODE_ON);
    IMetadata::setEntry<MUINT8>(
        pHalMeta, MTK_HAL_REQUEST_HIGH_QUALITY_CAP, 1);

    // Debug exif requirement
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_REQUIRE_EXIF, 1);
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_DUMP_EXIF, 1);

    sel.mIMetadataApp.setAddtional(pAppAddtional);
    sel.mIMetadataHal.setAddtional(pHalAddtional);
  }

  return true;
}

enum NSCam::aicapture::Algo AihdrPlugin::parseIspHidlAlgo(IMetadata* meta) {
  enum NSCam::aicapture::Algo algo = NSCam::aicapture::kNone;

  MINT32 value = -1;
  if (IMetadata::getEntry<MINT32>(
      meta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING, value)) {
    ainrLogD("MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING:%d", value);
    if (value == MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_AIHDR) {
       algo = NSCam::aicapture::kAihdr;
    }
  } else {
    ainrLogW("cannot get MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING");
  }

  return algo;
}

bool AihdrPlugin::negotiateIspHidlCamera(Selection& sel) {
  static MINT32 unique_key = 0;
  IMetadata* app_meta = sel.mIMetadataApp.getControl().get();
  IMetadata* hal_meta = sel.mIMetadataHal.getControl().get();
  std::shared_ptr<AihdrCtrler> ctrler = nullptr;

  int frame_count = -1, frame_idx = -1, tuning_hint = -1;

  auto algo = parseIspHidlAlgo(app_meta);
  if (algo != NSCam::aicapture::kAihdr) {
    ainrLogI("No need to do AIHDR");
    return false;
  }

  if (!IMetadata::getEntry<MINT32>(app_meta,
              MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_COUNT, frame_count)) {
    ainrLogE("cannot get MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_COUNT");
    return false;
  }

  if (!IMetadata::getEntry<MINT32>(app_meta,
              MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX, frame_idx)) {
    ainrLogE("cannot get MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX");
    return false;
  }

  ainrLogD("frame_idx:%d, frame_cnt:%d", frame_idx, frame_count);

  if (frame_idx == 0) {
    MINT32 preview_iso = sel.mState.mPredictIso;
    MINT32 preview_shutter = sel.mState.mPredictShutter;
    unique_key = NSCam::Utils::TimeTool::getReadableTime();

    // create ctrl
    AihdrCtrler::Config cfg = {
      .preview_iso = preview_iso,
      .preview_shutter = preview_shutter,
      .unique_key = unique_key,
      .frame_cnt = frame_count,
      .sensor_size = sel.mState.mSensorSize,
      .sensor_id = sel.mSensorId,
      .flash = sel.mState.mFlashFired,
      .is_rgbw = sel.mIsRGBWDualMode,
    };

    ctrler = AihdrCtrler::create(cfg);
    addCtrler(ctrler);

    ctrler->determine();
  }

  // update ZSL info
  sel.mDecision.mZslEnabled = NSCam::ZslPolicy::eZslFlow_OFF;

  // Only 1 request in ISP HIDL
  sel.mRequestCount = 1;

  sel.mDecision.mProcess = MFALSE;

  // set input/output
  configInOutSel(sel, frame_idx);

  // set metadata
  {
    MetadataPtr pHalAddtional = std::make_shared<IMetadata>();

    IMetadata* pHalMeta = pHalAddtional.get();

    ctrler = getLastCtrler();
    ctrler->updateEvBssToMeta(frame_idx, pHalMeta);
    // last frame, remove ctrler
    if (frame_count -1 == frame_idx) {
      removeCtrler(ctrler->unique_key());
    }

    IMetadata::setEntry<MINT32>(pHalMeta, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
            unique_key);
    auto bssProvider = BSSCore::IBssProvider::createInstance();
    IMetadata* pAppMeta = sel.mIMetadataApp.getControl().get();
    if (bssProvider != nullptr) {
      if (bssProvider->queryBssFlow(pAppMeta)
          == BSSCore::BssFlow_Isp_Hidl_Left) {
        IMetadata::setEntry<MBOOL>(pHalMeta,
                                  MTK_FEATURE_BSS_DOWNSAMPLE, MFALSE);
        IMetadata::setEntry<MUINT8>(pHalMeta, MTK_FEATURE_PACK_RRZO, 0);
      } else {
        IMetadata::setEntry<MBOOL>(pHalMeta, MTK_FEATURE_BSS_DOWNSAMPLE, MTRUE);
        IMetadata::setEntry<MUINT8>(pHalMeta, MTK_FEATURE_PACK_RRZO, 1);
      }
    } else {
      ainrLogD("Creating BssProvider failed");
    }
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_FEATURE_PACK_YUVOR3, 1);

    // TODO(MTK) refactor for FD control
    IMetadata::setEntry<MUINT8>(
        pHalMeta, MTK_FEATURE_FD_MODE, MTK_FEATURE_FD_MODE_ON);
    IMetadata::setEntry<MUINT8>(
        pHalMeta, MTK_HAL_REQUEST_HIGH_QUALITY_CAP, 1);

    // Debug exif requirement
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_REQUIRE_EXIF, 1);
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_DUMP_EXIF, 1);

    sel.mIMetadataHal.setAddtional(pHalAddtional);
  }

  return true;
}

bool AihdrPlugin::negotiateIspHidlHal(Selection& sel) {
  std::shared_ptr<AihdrCtrler> ctrler = nullptr;
  IMetadata* app_meta = sel.mIMetadataApp.getControl().get();
  IMetadata* hal_meta = sel.mIMetadataHal.getControl().get();

  int frame_count = sel.mStateIspHidl.frameCount;
  int frame_idx = sel.mStateIspHidl.frameIndex;
  int tuning_hint = -1;
  MINT32 unique_key = -1;

  auto algo = parseIspHidlAlgo(app_meta);
  if (algo != NSCam::aicapture::kAihdr) {
    ainrLogI("No need to do AIHDR");
    return false;
  }

  if (!IMetadata::getEntry<MINT32>(hal_meta,
            MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, unique_key)) {
    ainrLogF("cannot get unique about aihdr capture");
    return false;
  }

  ainrLogD("frame_idx:%d, frame_cnt:%d unique_key:%d",
          frame_idx, frame_count, unique_key);

  if (frame_idx == 0) {
    MINT32 preview_iso = sel.mState.mPredictIso;
    MINT32 preview_shutter = sel.mState.mPredictShutter;
    MBOOL flash = MFALSE;

    MINT32 val = 0;
    if (IMetadata::getEntry<MINT32>(hal_meta, MTK_3A_FLASH_FORCE_OFF, val)) {
      flash = MTRUE;
    }

    // create ctrl
    AihdrCtrler::Config cfg = {
      .preview_iso = preview_iso,
      .preview_shutter = preview_shutter,
      .unique_key = unique_key,
      .frame_cnt = frame_count,
      .sensor_size = sel.mState.mSensorSize,
      .sensor_id = sel.mSensorId,
      // mFlashFired is not valid in ISP_HIDL_STAGE_PROCESS_FRAME_IN_ISP_HIDL
      // use MTK_3A_FLASH_FORCE_OFF as hint
      .flash = flash,
      .is_rgbw = sel.mIsRGBWDualMode,
    };

    ctrler = AihdrCtrler::create(cfg);
    addCtrler(ctrler);
  }

  // Frame 2~N is negotiated only when AIHDR enable
  ctrler = getLastCtrler();

  // Only 1 request in ISP HIDL
  sel.mRequestCount = 1;

  sel.mDecision.mProcess = MTRUE;

  // set input/output
  configInOutSel(sel, frame_idx);

  // set metadata
  {
    MetadataPtr pHalAddtional = std::make_shared<IMetadata>();

    IMetadata* pHalMeta = pHalAddtional.get();

    // ctrler->updateEvBssToMeta(frame_idx, pHalMeta);

    IMetadata::setEntry<MINT32>(pHalMeta, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
            unique_key);

    // Debug exif requirement
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_REQUIRE_EXIF, 1);
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_DUMP_EXIF, 1);

    sel.mIMetadataHal.setAddtional(pHalAddtional);
  }

  return true;
}

void AihdrPlugin::
abort(std::vector<RequestPtr>& pRequests __attribute__((unused))) {
  CAM_ULOGM_APILIFE();

  // Wait all jobs in queue to be finished
  {
    std::lock_guard<std::mutex> lk(job_queue_lock_);
    if (job_queue_.get()) {
      ainrLogD("JobQueue wait+");
      job_queue_->requestExit();
      job_queue_->wait();

      // Need to release jobQueue after wait
      job_queue_ = nullptr;
      ainrLogD("JobQueue wait-");
    }
  }

  ainrLogD("AIHDR abort");
  if (plugin_cb_.get()) {
    for (auto&& req : pRequests) {
      plugin_cb_->onAborted(req);
    }
  }
}

bool AihdrPlugin::queryRecommendedFrameSetting(RecommendedParam& param) {
  // TODO(MTK): use DB to return count
  auto const& app_meta_in = param.pAppMetadata;

  uint8_t ae_mode = MTK_CONTROL_AE_MODE_OFF;
  if (!IMetadata::getEntry<MUINT8>(
      app_meta_in, MTK_CONTROL_AE_MODE, ae_mode)) {
    ainrLogW("cannot get MTK_CONTROL_AE_MODE");
  }

  bool is_flash_fired = (ae_mode == MTK_CONTROL_AE_MODE_ON_ALWAYS_FLASH);
  ainrLogD("ae_mode:%d, is_flash_fired:%d", ae_mode, is_flash_fired);

  int count = 0;
  if (is_flash_fired) {
    count = 4;
  } else {
    count = property().mZsdBufferMaxNum;
  }

  for (int i = 0; i < count; ++i) {
    auto app_meta_out = std::make_shared<IMetadata>();
    param.framesSetting.emplace_back(std::move(app_meta_out));
  }

  return true;
}

void AihdrPlugin::configInOutSel(Selection& sel, MINT32 idx) {
  // TODO(MTK) consider ISP HIDL
  // set input buffer
  sel.mIBufferFullFovYUV.setRequired(MTRUE)
                        .addAcceptedFormat(NSCam::eImgFmt_MTK_YUV_P010)
                        .addAcceptedSize(eImgSize_Resized);

  sel.mIBufferFull.setRequired(MTRUE)
                  .addAcceptedFormat(NSCam::eImgFmt_BAYER10)
                  .addAcceptedSize(eImgSize_Full);

  // set metadata
  sel.mIMetadataDynamic.setRequired(MTRUE);
  sel.mIMetadataApp.setRequired(MTRUE);
  sel.mIMetadataHal.setRequired(MTRUE);

  // set output buffer
  if (idx == 0) {
    sel.mOBufferFull.setRequired(MTRUE)
                    .addAcceptedSize(eImgSize_Full);

    sel.mOMetadataApp.setRequired(MTRUE);
    sel.mOMetadataHal.setRequired(MTRUE);
  } else {
    sel.mOBufferFull.setRequired(MFALSE);
    sel.mOMetadataApp.setRequired(MFALSE);
    sel.mOMetadataHal.setRequired(MFALSE);
  }
}

bool AihdrPlugin::negotiateUpdate(Selection& sel) {
  CAM_ULOGM_APILIFE();

  auto hal_meta = sel.mIMetadataHal.getAddtional().get();

  // get ctrler
  MINT32 unique_key = 0;
  {
    if (!IMetadata::getEntry<MINT32>(hal_meta,
                MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, unique_key)) {
      ainrLogF("cannot get unique key");
      return 0;
    }
  }
  auto ctrler = getCtrler(unique_key);
  if (ctrler == nullptr) {
    ainrLogF("cannot get ctrler, key:%d", unique_key);
    return 0;
  }

  // check if enable FR
  ctrler->handleFR(hal_meta);

  // update output sel for main frame
  bool main = 0;
  if (sel.mIspHidlStage == ISP_HIDL_STAGE_DISABLED) {
    main = ((sel.mRequestIndex == 0) ? 1 : 0);
  } else {
    main = ((sel.mStateIspHidl.frameIndex == 0) ? 1 : 0);
  }
  if (!main) {
    return true;
  }

  ctrler->updateStrategy(hal_meta);
  auto format = ctrler->output_fmt();

  sel.mOBufferFull.addAcceptedFormat(format);

  return true;
}

enum NSCam::aicapture::AinrMode
AihdrPlugin::updateMfbMode(NSCam::IMetadata* meta, MBOOL zsl, MBOOL flash) {
  auto mode = NSCam::aicapture::kModeOff;

  MUINT8 scene_mode = -1;
  MINT32 mfb = MTK_MFNR_FEATURE_MFB_OFF;

  IMetadata::getEntry<MUINT8>(meta, MTK_CONTROL_SCENE_MODE, scene_mode);
  IMetadata::getEntry<MINT32>(meta, MTK_MFNR_FEATURE_MFB_MODE, mfb);

  if (scene_mode == MTK_CONTROL_SCENE_MODE_HDR) {
    mode = NSCam::aicapture::kModeNormal;
  } else if (mfb != MTK_MFNR_FEATURE_MFB_OFF && flash == MTRUE) {
    // AI Flash
    mode = NSCam::aicapture::kModeNormal;
  } else {
    mode = NSCam::aicapture::kModeOff;
  }

  ainrLogD("mode:%d, scene_mode:%d", mode, scene_mode);

  return mode;
}

template <class T>
static inline void _releasePluginBuffer(T var) {
  if (var)
    var->release();
}

bool AihdrPlugin::process(RequestPtr req, RequestCallbackPtr cb) {
  CAM_ULOGM_APILIFE();

  ainrLogD("process req_idx:%u/bss_idx:%d/cnt:%d",
          req->mRequestIndex,
          req->mRequestBSSIndex,
          req->mRequestBSSCount);

  plugin_cb_ = cb;

// acquire buffer and metadata
#define ACQUIRE_META(V, TYPE)            \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquire();            \
  } else {                               \
    ainrLogF("cannot acquire metadata"); \
  }                                      \
}

  IImageBuffer *raw_buf_in, *raw_buf_out;
  IMetadata *hal_meta_in;

  ACQUIRE_META(hal_meta_in, mIMetadataHal);

  // Get the controller
  MINT32 unique_key = 0;
  if (!IMetadata::getEntry<MINT32>(hal_meta_in,
              MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, unique_key)) {
    ainrLogF("cannot get unique about aihdr capture");
    return false;
  }
  std::shared_ptr<AihdrCtrler> ctrler = getCtrler(unique_key);
  if (ctrler == nullptr) {
    ainrLogF("Cannot get ctrler:%d", unique_key);
  }

  auto ret = ctrler->prepare(req, cb);
  if (ret == MFALSE) {
    return false;
  }

  // Last frame do ctrler process
  if (req->mRequestBSSIndex == req->mRequestBSSCount - 1) {
    auto ret = ctrler->process();

    if (ret == MFALSE) {
      return false;
    }

    gShotCount++;

    auto _job = [this](std::shared_ptr<AihdrCtrler> ctrler) {
      ctrler->wait();

      gShotCount--;

      ctrler->onComplete();

      removeCtrler(ctrler->unique_key());
    };

    acquireJobQueue();
    {
      std::lock_guard<std::mutex> lk(job_queue_lock_);
      job_queue_->addJob(std::bind(_job, ctrler));
    }
  }

  return true;
}

// AihdrCtrler
MBOOL AihdrPlugin::addCtrler(std::shared_ptr<AihdrCtrler> ctrl) {
  std::lock_guard<std::mutex> lk(ctrler_lock_);

  last_ctrler_ = ctrl;

  ctrlers_.emplace(ctrl->unique_key(), ctrl);

  ainrLogD("Add AihdrCtrler: %d", ctrl->unique_key());

  return MTRUE;
}

MBOOL AihdrPlugin::removeCtrler(MUINT32 unique_key) {
  std::lock_guard<std::mutex> lk(ctrler_lock_);

  if (last_ctrler_ && last_ctrler_->unique_key() == unique_key) {
    last_ctrler_ = nullptr;
  }

  if (ctrlers_.count(unique_key)) {
    ainrLogD("Remvoe AihdrCtrler: %d", unique_key);
    ctrlers_[unique_key] = nullptr;
    ctrlers_.erase(unique_key);
  } else {
    ainrLogF("Cannot find AihdrCtrler: %d", unique_key);
    return MFALSE;
  }

  return MTRUE;
}

std::shared_ptr<AihdrCtrler>
AihdrPlugin::getCtrler(MUINT32 unique_key) {
  std::lock_guard<std::mutex> lk(ctrler_lock_);

  if (ctrlers_.count(unique_key)) {
    return ctrlers_[unique_key];
  } else {
    ainrLogF("Cannot find AihdrCtrler: %d", unique_key);
    return nullptr;
  }
}

std::shared_ptr<AihdrCtrler>
AihdrPlugin::getLastCtrler() {
  std::lock_guard<std::mutex> lk(ctrler_lock_);
  if (last_ctrler_ == nullptr) {
    ainrLogF("Last AihdrCtrler is nullptr");
    return nullptr;
  } else {
    return last_ctrler_;
  }
}

void AihdrPlugin::acquireJobQueue() {
  std::lock_guard<std::mutex> lk(job_queue_lock_);

  if (job_queue_.get() == nullptr) {
    job_queue_ = std::make_shared<NSCam::JobQueue<void()>>("AihdrCbJob");
  }
}

REGISTER_PLUGIN_PROVIDER(MultiFrame, AihdrPlugin);
