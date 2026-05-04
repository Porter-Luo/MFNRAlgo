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
#define LOG_TAG "AiShutter2Plugin"

// mtkcam-interfaces
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Time.h>
#include <mtkcam-interfaces/feature/bsscore/IBssProvider.h>

#include <map>
#include <memory>
#include <atomic>
#include <utility>
#include <vector>

#include "./log.h"
#include "./AiShutter2Selector.h"

#include "include/AiShutter2Plugin.h"

// alias
using NSCam::aicapture::AiShutter2Ctrler;
using NSCam::aicapture::AiShutter2Selector;

using Property   = NSCam::NSPipelinePlugin::MultiFramePlugin::Property;
using Selection  = NSCam::NSPipelinePlugin::MultiFramePlugin::Selection;
using RequestPtr = NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr;
using RequestCallbackPtr =
    NSCam::NSPipelinePlugin::MultiFramePlugin::RequestCallback::Ptr;

/* add using for namespace NSCam */
using NSCam::IMetadata;

/* add using for namespace NSPipelinePlugin */
using NSCam::NSPipelinePlugin::eImgSize_Full;
using NSCam::NSPipelinePlugin::eImgSize_Resized;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::ISP_HIDL_STAGE_DISABLED;
using NSCam::NSPipelinePlugin::ISP_HIDL_STAGE_PROCESS_FRAME_IN_ISP_HIDL;
using NSCam::NSPipelinePlugin::ISP_HIDL_STAGE_REUEST_FRAME_FROM_CAMERA;
using NSCam::NSPipelinePlugin::MetadataPtr;
using NSCam::NSPipelinePlugin::MultiFrame;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;

static std::atomic<int> gShotCount = 0;

AiShutter2Plugin::
AiShutter2Plugin() {
  CAM_ULOGM_APILIFE();

  force_enable_ = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.aishutter2.enable", -1);

  zsd_buffer_max_num_ = AiShutter2Selector::getZsdBufferMaxNum();

  ainrLogD("zsd_buffer_max_num_ = %d", zsd_buffer_max_num_);
}

const Property&
AiShutter2Plugin::
property() {
  CAM_ULOGM_APILIFE();

  static Property prop;
  static bool inited = false;

  if (!inited) {
    prop.mName = "MTK AISHUTTER2";
    prop.mFeatures = NSCam::NSPipelinePlugin::MTK_FEATURE_AISHUTTER2;
    prop.mThumbnailTiming = NSCam::NSPipelinePlugin::eTiming_Provider_01;
    prop.mPriority = NSCam::NSPipelinePlugin::ePriority_Highest;
    prop.mZsdBufferMaxNum = zsd_buffer_max_num_;  // maximum frames requirement
    prop.mNeedRrzoBuffer = MTRUE;  // rrzo requirement for BSS
    inited = true;
  }
  return prop;
}

bool
AiShutter2Plugin::
negotiate(Selection& sel) {
  CAM_ULOGM_APILIFE();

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
      ainrLogF("cannot handle mIspHidlStage:%d", sel.mIspHidlStage);
      break;
  }

  return false;
}

bool
AiShutter2Plugin::
negotiateUpdate(Selection& sel) {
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

  return true;
}

bool
AiShutter2Plugin::
process(RequestPtr req, RequestCallbackPtr cb) {
  CAM_ULOGM_APILIFE();

  ainrLogD(
      "process req_idx:%u/req_cnt:%u/bss_idx:%d/bss_cnt:%d",
      req->mRequestIndex, req->mRequestCount,
      req->mRequestBSSIndex, req->mRequestBSSCount);

  plugin_cb_ = cb;

#define ACQUIRE_META(V, TYPE)            \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquire();            \
  } else {                               \
    ainrLogF("cannot acquire metadata"); \
  }                                      \
}

  // acquire buffer and metadata
  IMetadata *hal_meta_in = nullptr;
  ACQUIRE_META(hal_meta_in,  mIMetadataHal);

  // Get the controller
  MINT32 timestamp = 0;
  if (!IMetadata::getEntry<MINT32>(hal_meta_in,
      MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, timestamp)) {
    ainrLogF("cannot get unique about AiShutter2 capture");
    return false;
  }
  std::shared_ptr<AiShutter2Ctrler> ctrler = getCtrler(timestamp);
  if (ctrler == nullptr) {
    ainrLogF("Cannot get ctrler:%d", timestamp);
    return false;
  }

  auto ret = ctrler->prepare(req, cb);
  if (ret == MFALSE) {
    return false;
  }

  // Last frame do ctrler process
  if (req->mRequestIndex == req->mRequestCount - 1) {
    auto ret = ctrler->process();

    if (ret == MFALSE) {
      return false;
    }

    gShotCount++;

    auto _job = [this](std::shared_ptr<AiShutter2Ctrler> ctrler) {
      ctrler->wait();

      gShotCount--;

      ctrler->onComplete();

      removeCtrler(ctrler->timestamp());
    };

    acquireJobQueue();
    {
      std::lock_guard<std::mutex> lk(job_queue_lock_);
      job_queue_->addJob(std::bind(_job, ctrler));
    }
  }

  return true;
}

void
AiShutter2Plugin::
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

  ainrLogD("AiShutter2 abort");
  if (plugin_cb_.get()) {
    for (auto&& req : pRequests) {
      plugin_cb_->onAborted(req);
    }
  }
}

bool
AiShutter2Plugin::
queryRecommendedFrameSetting(RecommendedParam& param) {
  // TODO(MTK): use DB to return count
  auto const& app_meta_in = param.pAppMetadata;

  auto count = property().mZsdBufferMaxNum;
  for (int i = 0; i < count; ++i) {
    auto app_meta_out = std::make_shared<IMetadata>();
    param.framesSetting.emplace_back(std::move(app_meta_out));
  }

  return true;
}

bool
AiShutter2Plugin::
negotiateHal(Selection& sel) {
  static int32_t unique_key;

  if (sel.mPreCollectIndex != UINT8_MAX) {
    return negotiatePreCollectFrame(sel, unique_key);
  } else {
    if (sel.mRequestIndex == 0) {
      unique_key = NSCam::Utils::TimeTool::getReadableTime();
    }
    return negotiateNormalFrame(sel, unique_key);
  }
}

bool
AiShutter2Plugin::
negotiateIspHidlCamera(Selection& sel) {
  static std::map<int32_t, int32_t> unique_key;

  if (sel.mPreCollectIndex != UINT8_MAX) {
    return negotiatePreCollectFrame(sel, unique_key[sel.mSensorId]);
  } else {
    IMetadata* app_meta = nullptr;
    bool is_app_meta = sel.mIMetadataApp.getControl() != nullptr;
    if (is_app_meta) {
      app_meta = sel.mIMetadataApp.getControl().get();
    }

    int frame_idx = -1;
    if (!IMetadata::getEntry<MINT32>(app_meta,
        MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX, frame_idx)) {
      ainrLogE("cannot get MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX");
      return false;
    }

    if (frame_idx == 0) {
      unique_key[sel.mSensorId] = NSCam::Utils::TimeTool::getReadableTime();
    }

    return negotiateNormalFrame_IspHidlCamera(sel, unique_key[sel.mSensorId]);
  }
}

bool
AiShutter2Plugin::
negotiateIspHidlHal(Selection& sel) {
  // negotiate would be called N times

  // get app_meta
  IMetadata* app_meta = nullptr;
  bool is_app_meta = sel.mIMetadataApp.getControl() != nullptr;
  if (is_app_meta) {
    app_meta = sel.mIMetadataApp.getControl().get();
  }
  IMetadata* hal_meta = nullptr;
  bool is_hal_meta = sel.mIMetadataHal.getControl() != nullptr;
  if (is_hal_meta) {
    hal_meta = sel.mIMetadataHal.getControl().get();
  }

  auto algo = parseIspHidlAlgo(app_meta);
  if (algo != NSCam::aicapture::kAishutter) {
    ainrLogI("No need to do AiShutter2");
    return false;
  }

  int frame_idx = sel.mStateIspHidl.frameIndex;
  int frame_count = sel.mStateIspHidl.frameCount;
  int unique_key = -1;
  if (!IMetadata::getEntry<MINT32>(hal_meta,
            MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, unique_key)) {
    ainrLogF("cannot get unique about aishutter2 capture");
    return false;
  }
  ainrLogD("frame_idx:%d, frame_cnt:%d, unique_key:%d",
      frame_idx, frame_count, unique_key);

  // For Frame 0,
  // 1. create ctrler
  std::shared_ptr<AiShutter2Ctrler> ctrler = nullptr;
  if (frame_idx == 0) {
    // create ctrl
    AiShutter2Ctrler::Config cfg;
    prepareCtrlerCfg(cfg, sel, app_meta, unique_key);
    ctrler = AiShutter2Ctrler::create(cfg);

    ctrler->updateFrameCnt(frame_count);

    addCtrler(ctrler);
  }

  // For Frame 0~N-1,
  // negotiate only if Frame 0 is enabled.
  ctrler = getLastCtrler(unique_key);

  sel.mRequestCount = 1;

  // config sel for 0~N-1 frame
  // set input/output
  configInOutSel(sel, frame_idx, ctrler->need_qbin());

  // set metadata
  if (is_app_meta) {
    MetadataPtr pAppAddtional = std::make_shared<IMetadata>();
    MetadataPtr pHalAddtional = std::make_shared<IMetadata>();

    IMetadata* pAppMeta = pAppAddtional.get();
    IMetadata* pHalMeta = pHalAddtional.get();

    IMetadata::setEntry<MINT32>(pHalMeta, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
        unique_key);

    // Debug exif requirement
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_REQUIRE_EXIF, 1);
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_DUMP_EXIF, 1);

    sel.mIMetadataApp.setAddtional(pAppAddtional);
    sel.mIMetadataHal.setAddtional(pHalAddtional);
  }

  return true;
}

bool
AiShutter2Plugin::
negotiateNormalFrame(Selection& sel, const int32_t& unique_key) {
  // negotiate would be called N times

  // get app_meta
  IMetadata* app_meta = nullptr;
  bool is_app_meta = sel.mIMetadataApp.getControl() != nullptr;
  if (is_app_meta) {
    app_meta = sel.mIMetadataApp.getControl().get();
  }

  // For Frame 0,
  // 1. create ctrler
  // 2. do determine()
  // 3. If enable, set zsl param
  std::shared_ptr<AiShutter2Ctrler> ctrler = nullptr;
  if (sel.mRequestIndex == 0) {
    if (gShotCount > 1) {
      ainrLogW("No need to do AiShutter2. ShotCount(%d)",
              gShotCount.load(std::memory_order_relaxed));
      return false;
    }

    if (force_enable_ == 0) {
      ainrLogW("force disable AiShutter2");
      return false;
    }

    auto mfb_mode = updateMfbMode(app_meta);
    if (mfb_mode == NSCam::aicapture::kModeOff && !(force_enable_ > 0)) {
      ainrLogW("mfb mode does not support AiShutter2");
      return false;
    }

    bool is_zsl = sel.mState.mZslRequest && sel.mState.mZslPoolReady;
    if (!is_zsl) {
      ainrLogW("zsl mode does not support AiShutter2");
      return false;
    }

    bool is_flash_fired = sel.mState.mFlashFired;
    if (is_flash_fired) {
      ainrLogW("flash mode does not support AiShutter2");
      return false;
    }

    // create ctrl
    AiShutter2Ctrler::Config cfg;
    prepareCtrlerCfg(cfg, sel, app_meta, unique_key);
    ctrler = AiShutter2Ctrler::create(cfg);
    addCtrler(ctrler);

    // get hal_meta
    IMetadata* hal_meta = nullptr;
    bool is_hal_meta = sel.mIMetadataHal.getControl() != nullptr;
    if (is_hal_meta) {
      hal_meta = sel.mIMetadataHal.getControl().get();
    }

    // determine
    AiShutter2Ctrler::DetermineIn detIn = {
      .history_frame_operator = sel.mState.pHistoryFrameOperator,
      .hal_meta_in = hal_meta,
    };
    ctrler->determine(detIn);

    if (ctrler->enable() == MTRUE) {
      ainrLogD("Enable AiShutter2, frame_num:%d", ctrler->frame_cnt());
    } else {
      ainrLogD("Disable AiShutter2");
      removeCtrler(ctrler->timestamp());
      return false;
    }

    // set zsl param
    sel.mDecision.mZslEnabled = NSCam::ZslPolicy::eZslFlow_ON;
    sel.mDecision.mZslPolicy.pSelector = ctrler->selector();

    // TODO(MTK): refine to new structure
    // if (ctrler->need_qbin()) {
    //   sel.mDecision.mExpNum = NSCam::NSPipelinePlugin::eExpNum_2;
    // }
  }

  // For Frame 0~N-1,
  // negotiate only if Frame 0 is enabled.
  ctrler = getLastCtrler(unique_key);

  sel.mRequestCount = ctrler->frame_cnt();
  sel.mPreCollectCount = ctrler->pre_collect_frame_cnt();

  // set input/output
  configInOutSel(sel, sel.mRequestIndex, ctrler->need_qbin());

  // set metadata
  if (is_app_meta) {
    MetadataPtr pAppAddtional = std::make_shared<IMetadata>();
    MetadataPtr pHalAddtional = std::make_shared<IMetadata>();

    IMetadata* pAppMeta = pAppAddtional.get();
    IMetadata* pHalMeta = pHalAddtional.get();

    ctrler->updateBssMeta(sel.mRequestIndex, pHalMeta);
    ctrler->updateEvMeta(sel.mRequestIndex, pHalMeta);
    ctrler->updateSubFeatureMeta(pHalMeta);

    IMetadata::setEntry<MINT32>(pHalMeta, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
        ctrler->timestamp());

    // Debug exif requirement
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_REQUIRE_EXIF, 1);
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_DUMP_EXIF, 1);

    sel.mIMetadataApp.setAddtional(pAppAddtional);
    sel.mIMetadataHal.setAddtional(pHalAddtional);
  }

  return true;
}

bool
AiShutter2Plugin::
negotiateNormalFrame_IspHidlCamera(Selection& sel, const int32_t& unique_key) {
  // get app_meta
  IMetadata* app_meta = nullptr;
  bool is_app_meta = sel.mIMetadataApp.getControl() != nullptr;
  if (is_app_meta) {
    app_meta = sel.mIMetadataApp.getControl().get();
  }

  auto algo = parseIspHidlAlgo(app_meta);
  if (algo != NSCam::aicapture::kAishutter) {
    ainrLogI("No need to do AiShutter2");
    return false;
  }

  int frame_count = -1, frame_idx = -1;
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

  bool is_zsl = sel.mState.mZslRequest && sel.mState.mZslPoolReady;
  if (!is_zsl) {
    ainrLogW("zsl mode does not support AiShutter2");
    return false;
  }

  // For Frame 0,
  // 1. create ctrler
  // 2. do determine()
  std::shared_ptr<AiShutter2Ctrler> ctrler = nullptr;
  if (frame_idx == 0) {
    ainrLogI("create AiShutter2Ctrler sensor_id:%d unique_key:%d",
        sel.mSensorId, unique_key);

    // create ctrl
    AiShutter2Ctrler::Config cfg;
    prepareCtrlerCfg(cfg, sel, app_meta, unique_key);
    ctrler = AiShutter2Ctrler::create(cfg);
    addCtrler(ctrler);

    // get hal_meta
    IMetadata* hal_meta = nullptr;
    bool is_hal_meta = sel.mIMetadataHal.getControl() != nullptr;
    if (is_hal_meta) {
      hal_meta = sel.mIMetadataHal.getControl().get();
    }

    // determine
    AiShutter2Ctrler::DetermineIn detIn = {
      .history_frame_operator = sel.mState.pHistoryFrameOperator,
      .hal_meta_in = hal_meta,
    };
    ctrler->determine(detIn);

    sel.mPreCollectCount = ctrler->pre_collect_frame_cnt();
  }

  // For Frame 0~N-1,
  // negotiate only if Frame 0 is enabled.
  ctrler = getLastCtrler(unique_key);

  // set zsl param
  sel.mDecision.mZslEnabled = NSCam::ZslPolicy::eZslFlow_ON;
  sel.mDecision.mZslPolicy.pSelector = ctrler->selector();

  // TODO(MTK): refine to new structure
  // if (ctrler->need_qbin()) {
  //   sel.mDecision.mExpNum = NSCam::NSPipelinePlugin::eExpNum_2;
  // }

  sel.mDecision.mProcess = MFALSE;

  // Only 1 request in ISP HIDL
  sel.mRequestCount = 1;

  // set input/output
  configInOutSel(sel, frame_idx, ctrler->need_qbin());

  // set metadata
  if (is_app_meta) {
    MetadataPtr pAppAddtional = std::make_shared<IMetadata>();
    MetadataPtr pHalAddtional = std::make_shared<IMetadata>();

    IMetadata* pAppMeta = pAppAddtional.get();
    IMetadata* pHalMeta = pHalAddtional.get();

    ctrler->updateBssMeta(frame_idx, pHalMeta);
    ctrler->updateEvMeta(frame_idx, pHalMeta);
    ctrler->updateSubFeatureMeta(pHalMeta);

    IMetadata::setEntry<MINT32>(
        pHalMeta, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, unique_key);
    auto bssProvider = BSSCore::IBssProvider::createInstance();
    IMetadata* pMeta = sel.mIMetadataApp.getControl().get();
    if (bssProvider != nullptr) {
      if (bssProvider->queryBssFlow(pMeta)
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

    // Debug exif requirement
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_REQUIRE_EXIF, 1);
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_DUMP_EXIF, 1);

    sel.mIMetadataApp.setAddtional(pAppAddtional);
    sel.mIMetadataHal.setAddtional(pHalAddtional);
  }

  // last frame, remove ctrler
  if (frame_count-1 == frame_idx) {
    removeCtrler(ctrler->timestamp());
  }

  return true;
}

bool
AiShutter2Plugin::
negotiatePreCollectFrame(Selection& sel, const int32_t& unique_key) {
  // negotiate would be called N times

  // get app_meta
  IMetadata* app_meta = nullptr;
  bool is_app_meta = sel.mIMetadataApp.getControl() != nullptr;
  if (is_app_meta) {
    app_meta = sel.mIMetadataApp.getControl().get();
  }

  auto ctrler = getLastCtrler(unique_key);

  sel.mPreCollectCount = ctrler->pre_collect_frame_cnt();

  // set metadata
  if (is_app_meta) {
    MetadataPtr pAppAddtional = std::make_shared<IMetadata>();
    MetadataPtr pHalAddtional = std::make_shared<IMetadata>();

    IMetadata* pAppMeta = pAppAddtional.get();
    IMetadata* pHalMeta = pHalAddtional.get();

    ctrler->updatePreCollectEvMeta(sel.mPreCollectIndex, pHalMeta);

    // TODO(MTK) refactor for FD control
    IMetadata::setEntry<MUINT8>(
        pHalMeta, MTK_FEATURE_FD_MODE, MTK_FEATURE_FD_MODE_ON);

    sel.mIMetadataApp.setAddtional(pAppAddtional);
    sel.mIMetadataHal.setAddtional(pHalAddtional);
  }

  return true;
}

NSCam::aicapture::AinrMode
AiShutter2Plugin::
updateMfbMode(const NSCam::IMetadata* meta) {
  auto mode = NSCam::aicapture::kModeOff;

  MUINT8 scene_mode = -1;
  MINT32 mfb = MTK_MFNR_FEATURE_MFB_OFF;

  IMetadata::getEntry<MUINT8>(meta, MTK_CONTROL_SCENE_MODE, scene_mode);
  IMetadata::getEntry<MINT32>(meta, MTK_MFNR_FEATURE_MFB_MODE, mfb);

  if (scene_mode == MTK_CONTROL_SCENE_MODE_HDR) {
    mode = NSCam::aicapture::kModeOff;
  } else if (mfb == MTK_MFNR_FEATURE_MFB_AIS) {
    mode = NSCam::aicapture::kModeNormal;
  }

  ainrLogD("mfb:%d, scene_mode:%d, mode:%d", mfb, scene_mode, mode);

  return mode;
}

NSCam::aicapture::Algo
AiShutter2Plugin::
parseIspHidlAlgo(const IMetadata* meta) {
  NSCam::aicapture::Algo algo = NSCam::aicapture::kNone;

  MINT32 value = -1;
  if (IMetadata::getEntry<MINT32>(
      meta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING, value)) {
    ainrLogD("MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING:%d", value);
    if (value == MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_AISHUTTER2) {
      algo = NSCam::aicapture::kAishutter;
    }
  } else {
    ainrLogW("cannot get MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING");
  }

  return algo;
}

void
AiShutter2Plugin::
configInOutSel(Selection& sel, const MINT32& idx, const MBOOL& need_qbin) {
  // set input buffer & meta
  int imgoFormat = NSCam::eImgFmt_UFBC_BAYER10;
  if (!sel.mState.mUFBCBayerEn) {
    imgoFormat = NSCam::eImgFmt_BAYER10;
  }

  sel.mIBufferFull
      .setRequired(MTRUE)
      .addAcceptedFormat(imgoFormat)
      .addAcceptedSize(eImgSize_Full);

  if (need_qbin) {
    sel.mIBufferCamsvQBinRAW
        .setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER10)
        .addAcceptedSize(eImgSize_Resized);
  } else {
    sel.mIBufferFullFovYUV
        .setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_MTK_YUV_P010)
        .addAcceptedSize(eImgSize_Resized);
  }

  sel.mIMetadataDynamic.setRequired(MTRUE);
  sel.mIMetadataApp.setRequired(MTRUE);
  sel.mIMetadataHal.setRequired(MTRUE);

  // set output buffer & meta
  if (idx == 0) {
#if AISHUTTER2_UT
    sel.mOBufferFull
        .setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER10)
        .addAcceptedSize(eImgSize_Full);
#else
    sel.mOBufferFull
        .setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_BAYER16_UNPAK)
        .addAcceptedSize(eImgSize_Full);
#endif
    sel.mOMetadataApp.setRequired(MTRUE);
    sel.mOMetadataHal.setRequired(MTRUE);
  } else {
    sel.mOBufferFull.setRequired(MFALSE);
    sel.mOMetadataApp.setRequired(MFALSE);
    sel.mOMetadataHal.setRequired(MFALSE);
  }
}

void
AiShutter2Plugin::
prepareCtrlerCfg(
    AiShutter2Ctrler::Config& cfg,
    const Selection& sel,
    const IMetadata* meta,
    const MUINT32& timestamp) {
  cfg.timestamp = timestamp;
  cfg.feature = property().mFeatures;
  cfg.sensor_id = sel.mSensorId;
  // TODO(MTK): refine to new structure
  // if (sel.mIspHidlStage == ISP_HIDL_STAGE_PROCESS_FRAME_IN_ISP_HIDL) {
  //   cfg.valid_exp_num = sel.mStateIspHidl.mValidExpNum;
  // } else {
  //   cfg.valid_exp_num = sel.mState.mValidExpNum;
  // }
  cfg.is_rgbw = sel.mIsRGBWDualMode;
  cfg.is_ufbc = sel.mState.mUFBCBayerEn;
  cfg.is_isphidl = (sel.mIspHidlStage != ISP_HIDL_STAGE_DISABLED);
  cfg.is_force_enable = (force_enable_ > 0) ? MTRUE : MFALSE;
}

MBOOL
AiShutter2Plugin::
addCtrler(std::shared_ptr<AiShutter2Ctrler> ctrl) {
  std::lock_guard<std::mutex> lk(ctrler_lock_);

  last_ctrler_.emplace(ctrl->timestamp(), ctrl);
  ctrlers_.emplace(ctrl->timestamp(), ctrl);

  return MTRUE;
}

MBOOL
AiShutter2Plugin::
removeCtrler(MUINT32 timestamp) {
  std::lock_guard<std::mutex> lk(ctrler_lock_);

  if (last_ctrler_.count(timestamp)) {
    last_ctrler_[timestamp] = nullptr;
    last_ctrler_.erase(timestamp);
  }

  if (ctrlers_.count(timestamp)) {
    ainrLogD("Remvoe AiShutter2Ctrler: %d", timestamp);
    ctrlers_[timestamp] = nullptr;
    ctrlers_.erase(timestamp);
  } else {
    ainrLogF("Cannot find AiShutter2Ctrler: %d", timestamp);
    return MFALSE;
  }

  return MTRUE;
}

std::shared_ptr<AiShutter2Ctrler>
AiShutter2Plugin::
getCtrler(MUINT32 timestamp) {
  std::lock_guard<std::mutex> lk(ctrler_lock_);

  if (ctrlers_.count(timestamp)) {
    return ctrlers_[timestamp];
  } else {
    ainrLogF("Cannot find AiShutter2Ctrler: %d", timestamp);
    return nullptr;
  }
}

std::shared_ptr<AiShutter2Ctrler>
AiShutter2Plugin::
getLastCtrler(MUINT32 timestamp) {
  std::lock_guard<std::mutex> lk(ctrler_lock_);
  if (ctrlers_.count(timestamp)) {
    return last_ctrler_[timestamp];
  } else {
    ainrLogF("Last AiShutter2Ctrler is nullptr: %d", timestamp);
    return nullptr;
  }
}

void
AiShutter2Plugin::
acquireJobQueue() {
  std::lock_guard<std::mutex> lk(job_queue_lock_);

  if (job_queue_.get() == nullptr) {
    job_queue_ = std::make_shared<NSCam::JobQueue<void()>>("AiShutter2CbJob");
  }
}

REGISTER_PLUGIN_PROVIDER(MultiFrame, AiShutter2Plugin);
