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
#define LOG_TAG "AiShutter2Ctrler"

// header
// custom
#include <tuning_mapping/cam_idx_struct_ext.h>

// mtkcam-interfaces
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>

#if AISHUTTER2_UT
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#endif

// mtkcam-core
#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>
#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>
#include <mtkcam-core/feature/FaceRelight/IFaceRelight.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "./aicap_idx_struct_ext.h"
#include "./log.h"
#include "./mtk_sub_feature_type.h"

#include "include/AiShutter2Ctrler.h"

using mcam::IImageBuffer;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;

using NSCam::FR::IFaceRelight;

#define NDD_RAW_IN_MODULE NSCam::TuningUtils::eModule::kIMGI_T1
#define NDD_RAW_IN_STAGE AIStage_RAW_PRE_BPC

namespace NSCam {
namespace aicapture {
/******************************************************************************
 *
 ******************************************************************************/
static inline std::string exp2Str(const MINT32& exp_level) {
  std::string str = "";
  switch (exp_level) {
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_DUMMY:
      str += "DE";
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT:
      str += "SE";
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_MEDIUM:
      str += "ME";
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL:
      str += "NE";
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_LONG:
      str += "LE";
      break;
    default:
      break;
  }
  return str;
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<AiShutter2Ctrler>
AiShutter2Ctrler::
create(const Config& cfg) {
  std::shared_ptr<AiShutter2Ctrler> ctrler =
      std::make_shared<AiShutter2Ctrler>(cfg);

  if (ctrler == nullptr) {
    ainrLogF("fail to create AiShutter2Ctrler");
  }

  return ctrler;
}

AiShutter2Ctrler::
AiShutter2Ctrler(const Config& cfg)
  : cfg_(cfg)
  , enable_(MFALSE)
  , unique_key_(0)
  , frame_cnt_(0)
  , pre_collect_frame_cnt_(0)
  , process_frame_cnt_(0) {
  // create AiShutter2Selector
  AiShutter2Selector::Config selector_cfg = {
    .timestamp = cfg.timestamp,
    .feature = cfg.feature,
    .sensor_id = cfg.sensor_id,
    .valid_exp_num = cfg.valid_exp_num,
    .is_isphidl = cfg.is_isphidl,
    .is_force_enable = cfg.is_force_enable,
  };
  selector_ = AiShutter2Selector::create(selector_cfg);
  need_qbin_ = selector_->need_qbin();

  input_cb_.cbNextCapture = [this]() {
    for (auto& it : m_parsed_req_) {
      auto req = it.second.req_ptr;
      if (req->mRequestIndex == req->mRequestCount - 1) {
        auto cb = it.second.cb_ptr;
        cb->onNextCapture(req);
        ainrLogD("trigger next capture idx:%d", req->mRequestIndex);
      }
    }
  };

  input_cb_.cbReleaseBuf = [this]() {
    auto main_frame_idx = core_->queryMainFrameIndex();
    for (auto& it : m_parsed_req_) {
      auto req = it.second.req_ptr;
      if (req->mRequestIndex == main_frame_idx) {
        ainrLogD("main frame idx = %d", main_frame_idx);
        it.second.cb_ptr->onConfigMainFrame(req);
      }
    }

    #define RELEASE_BUF(v)        \
    {                             \
      if (v) {                    \
        v->release();             \
      }                           \
    }
    ainrLogD("release %zu buffer", m_parsed_req_.size());
    for (auto& it : m_parsed_req_) {
      auto req = it.second.req_ptr;
      RELEASE_BUF(req->mIBufferFull);
      RELEASE_BUF(req->mIBufferFullFovYUV);
      RELEASE_BUF(req->mIBufferCamsvQBinRAW);
      RELEASE_BUF(req->mOBufferFull);
      RELEASE_BUF(req->mIMetadataApp);
      RELEASE_BUF(req->mIMetadataHal);
      RELEASE_BUF(req->mIMetadataDynamic);
      RELEASE_BUF(req->mOMetadataApp);
      RELEASE_BUF(req->mOMetadataHal);
    }
  };
}

AiShutter2Ctrler::
~AiShutter2Ctrler() {
  ainrLogD("%s", __func__);
}

void
AiShutter2Ctrler::
determine(const DetermineIn& in) {
  AiShutter2Selector::SelectIn sel_in = {
    .history_frame_operator = in.history_frame_operator,
    .hal_meta_in = in.hal_meta_in,
  };
  selector_->doSelect(sel_in);

  enable_ = selector_->enable();

  if (enable_) {
    frame_cnt_ = selector_->frame_cnt();
    pre_collect_frame_cnt_ = selector_->pre_collect_frame_cnt();

    ainrLogD("frame_cnt_:%d pre_collect_frame_cnt_:%d",
            frame_cnt_, pre_collect_frame_cnt_);
  }
}

MVOID
AiShutter2Ctrler::
updateFrameCnt(const MUINT8 frame_cnt) {
  frame_cnt_ = frame_cnt;
  selector_->updateFrameCnt(frame_cnt);
}

MVOID
AiShutter2Ctrler::
updateBssMeta(const MUINT8 frame_idx, IMetadata* hal_meta_in) {
  auto const& bss_frame_cnt = selector_->bss_frame_cnt();
  IMetadata::setEntry<MINT32>(hal_meta_in,
      MTK_FEATURE_BSS_SELECTED_FRAME_COUNT, bss_frame_cnt);

  IMetadata::setEntry<MINT32>(hal_meta_in,
      MTK_FEATURE_BSS_FORCE_DROP_NUM, 0);

  IMetadata::setEntry<MBOOL>(hal_meta_in,
      MTK_FEATURE_BSS_REORDER, MFALSE);

  MINT32 bss_enable = MTK_FEATURE_BSS_PROCESS_DISABLE;
  if (selector_->v_is_bss_enable(frame_idx)) {
    bss_enable = MTK_FEATURE_BSS_PROCESS_ENABLE;
  }
  IMetadata::setEntry<MINT32>(hal_meta_in,
      MTK_FEATURE_BSS_PROCESS, bss_enable);

  ainrLogD("frame_idx:%d, bss_frame_cnt:%d bss_enable:%d",
      frame_idx, bss_frame_cnt, bss_enable);
}

MVOID
AiShutter2Ctrler::
updateEvMeta(const MUINT8 frame_idx, IMetadata* hal_meta_in) {
  auto const& exp_level = selector_->exp_level(frame_idx);
  IMetadata::setEntry<MINT32>(
      hal_meta_in, MTK_3A_FEATURE_AE_EXPOSURE_LEVEL, exp_level);

  ainrLogD("frame_idx:%d, exp_level:%s",
      frame_idx, exp2Str(exp_level).c_str());
}

MVOID
AiShutter2Ctrler::
updatePreCollectEvMeta(const MUINT8 frame_idx, IMetadata* hal_meta_in) {
  auto const& v_exp_level = selector_->v_pre_collect_exp_level(frame_idx);
  IMetadata::IEntry entry(MTK_3A_FEATURE_AE_EXPOSURE_LEVEL);
  for (int i = 0; i < v_exp_level.size(); ++i) {
    entry.push_back(v_exp_level.at(i), NSCam::Type2Type<MINT32>());
  }
  hal_meta_in->update(entry.tag(), entry);

  std::ostringstream oss;
  oss << "frame_idx:" << static_cast<int32_t>(frame_idx) << ", v_exp_level:";
  for (auto const& exp_level : v_exp_level) {
    oss << exp2Str(exp_level) << ' ';
  }
  ainrLogD("%s", oss.str().c_str());
}

MVOID
AiShutter2Ctrler::
updateSubFeatureMeta(IMetadata* hal_meta_in) {
  if (selector_->algo() & ICore::Algo::kMSTM) {
    IMetadata::setEntry<MINT64>(
        hal_meta_in, MTK_FEATURE_CAPTURE_SUB,
        NSCam::NSPipelinePlugin::MTK_SUB_FEATURE_HDR);
  }
}

MBOOL
AiShutter2Ctrler::
prepare(RequestPtr req, RequestCallbackPtr cb) {
#define ACQUIRE_META(V, TYPE)            \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquire();            \
  } else {                               \
    ainrLogF("cannot acquire metadata"); \
  }                                      \
}

#define TRY_ACQUIRE_META(V, TYPE)        \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquire();            \
  }                                      \
}

#define ACQUIRE_BUF_MULTI(V, TYPE)       \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquireMulti();       \
  } else {                               \
    ainrLogF("cannot acquire buffer");   \
  }                                      \
}

#define ACQUIRE_BUF(V, TYPE)             \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquire();            \
  } else {                               \
    ainrLogF("cannot acquire buffer");   \
  }                                      \
}

#define TRY_ACQUIRE_BUF(V, TYPE)         \
{                                        \
  if (req->TYPE) {                       \
    V = req->TYPE->acquire();            \
  }                                      \
}

#define ACQUIRE_BUF_BY_IDX(V, TYPE, IDX)                \
{                                                       \
  if (req->TYPE) {                                      \
    V = req->TYPE->acquireMulti().at(IDX);              \
  } else {                                              \
    ainrLogF("cannot acquire buffer by idx(%d)", IDX);  \
  }                                                     \
}

  // acquire metadata
  IMetadata *app_meta_in = nullptr, *app_meta_out = nullptr;
  IMetadata *hal_meta_in = nullptr, *hal_meta_out = nullptr;
  IMetadata *dynamic_meta_in = nullptr;
  ACQUIRE_META(app_meta_in,  mIMetadataApp);
  ACQUIRE_META(hal_meta_in,  mIMetadataHal);
  ACQUIRE_META(dynamic_meta_in, mIMetadataDynamic);
  TRY_ACQUIRE_META(app_meta_out, mOMetadataApp);
  TRY_ACQUIRE_META(hal_meta_out, mOMetadataHal);

  // acquire image buffer
  IImageBuffer *raw_buf_in = nullptr;
  IImageBuffer *mono_buf_in = nullptr;
  IImageBuffer *qbin_buf_in = nullptr;
  IImageBuffer *yuv_buf_in = nullptr;
  IImageBuffer *raw_buf_out = nullptr;
  if (is_rgbw()) {
    std::vector<mcam::IImageBuffer*> multiBuffers;
    ACQUIRE_BUF_MULTI(multiBuffers, mIBufferFull);
    if (multiBuffers.size() < 2) {
      ainrLogF("Get less than 2 buffers after ACQUIRE_BUF_MULTI");
    } else {
      raw_buf_in = multiBuffers[0];
      mono_buf_in = multiBuffers[1];
    }
    ACQUIRE_BUF(yuv_buf_in, mIBufferFullFovYUV);
  } else {
    auto buffer_index = queryBufferIndex(hal_meta_in);
    ACQUIRE_BUF_BY_IDX(raw_buf_in, mIBufferFull, buffer_index);

    if (selector_->need_qbin()) {
        ACQUIRE_BUF_BY_IDX(qbin_buf_in, mIBufferCamsvQBinRAW, buffer_index);
    } else {
      ACQUIRE_BUF(yuv_buf_in, mIBufferFullFovYUV);
    }
  }
  TRY_ACQUIRE_BUF(raw_buf_out, mOBufferFull);

  ParsedReq parsed_req = {
    .sensor_id = req->mSensorId,
    .bss_idx = req->mRequestBSSIndex,
    .raw_buf_in = raw_buf_in,
    .mono_buf_in = mono_buf_in,
    .qbin_buf_in = qbin_buf_in,
    .yuv_buf_in = yuv_buf_in,
    .raw_buf_out = raw_buf_out,
    .app_meta_in = app_meta_in,
    .hal_meta_in = hal_meta_in,
    .dynamic_meta_in = dynamic_meta_in,
    .app_meta_out = app_meta_out,
    .hal_meta_out = hal_meta_out,
    .req_ptr = req,
    .cb_ptr = cb,
  };
  m_parsed_req_.emplace(req->mRequestIndex, parsed_req);

  if (m_parsed_req_.size() == frame_cnt_) {
    // 1. call selector to decide frames to process
    std::vector<AiShutter2Selector::BSSDropIn> v_bss_drop_in;
    for (auto const& it : m_parsed_req_) {
      auto const& idx = it.first;
      auto const& parsed_req = it.second;

      AiShutter2Selector::BSSDropIn bss_drop_in = {
        .idx = idx,
        .app_meta_in = parsed_req.app_meta_in,
        .hal_meta_in = parsed_req.hal_meta_in,
        .dynamic_meta_in = parsed_req.dynamic_meta_in,
      };
      v_bss_drop_in.emplace_back(bss_drop_in);
    }
    selector_->doBSSDrop(v_bss_drop_in);
    process_frame_cnt_ = selector_->process_frame_cnt();

#if !AISHUTTER2_UT
    // 2. generate core
    auto const& main_req = m_parsed_req_.at(0);

    parseMeta(main_req.hal_meta_in);

    if (core_ == nullptr) {
      core_ = ICore::create();

      MUINT32 algo = selector_->algo();
      if (fr_processor_) {
        algo |= ICore::Algo::kFR;
      }

      ICore::Config cfg = {
        .algo = algo,
        .unique_key = unique_key_,
        .capture_frame_cnt = frame_cnt_,
        .frame_cnt = process_frame_cnt_,
        .bayer_order = main_req.raw_buf_in->getColorArrangement(),
        .raw_size = main_req.raw_buf_in->getImgSize(),
        .sensor_id = cfg_.sensor_id,
        .hal_meta_out = main_req.hal_meta_out,
        .is_rgbw = cfg_.is_rgbw,
        .is_ufbc = cfg_.is_ufbc,
        .last_frame_idx = selector_->last_frame_idx(),
        .raw_out = main_req.raw_buf_out,
        .base_ccm_matrix_idx = selector_->golden_NE_idx(),
        .mstm_param = selector_->mstm_param(),
        .is_offline_awb = selector_->is_offline_awb(),
        .fr_processor = fr_processor_,
      };

      if (yuv_buf_in) {
        cfg.yuv_size = yuv_buf_in->getImgSize();
      }

      core_->init(cfg);
    }

    // 3. prepare pack for core
    auto const& v_process_frame_idx = selector_->process_frame_idx();
    for (auto const& process_frame_idx : v_process_frame_idx) {
      auto it = m_parsed_req_.find(process_frame_idx);
      if (it != m_parsed_req_.end()) {
        auto const& parsed_req = it->second;

        ICore::Pack pack = {
          .raw = parsed_req.raw_buf_in,
          .mono = parsed_req.mono_buf_in,
          .qbin_raw = parsed_req.qbin_buf_in,
          .yuv = parsed_req.yuv_buf_in,
          .app_meta_in = parsed_req.app_meta_in,
          .hal_meta_in = parsed_req.hal_meta_in,
          .dynamic_meta_in = parsed_req.dynamic_meta_in,
          .app_meta_out = parsed_req.app_meta_out,
          .hal_meta_out = parsed_req.hal_meta_out,
          .idx = process_frame_idx,
          .bss_idx = parsed_req.bss_idx,
          .ev_level = selector_->exp_level(process_frame_idx),
        };

        nddOdtRawIn(
            parsed_req.raw_buf_in,
            parsed_req.hal_meta_in,
            process_frame_idx);

        core_->prepare(pack);
      }
    }  // for-loop
#endif
  }
  return MTRUE;
}

MBOOL
AiShutter2Ctrler::
process() {
  auto fu = std::async(std::launch::async, [this]() mutable {
#if AISHUTTER2_UT
  auto dumpBuffer = [](
      const IMetadata* hal_meta_in,
      const MINT32 sensor_id,
      IImageBuffer* image_buffer,
      const char* user_string) -> void {
    char file_name[256] = "";

    NSCam::TuningUtils::FILE_DUMP_NAMING_HINT hint{};
    memset(&hint, 0, sizeof(NSCam::TuningUtils::FILE_DUMP_NAMING_HINT));

    // extract hint from metadata
    extract(&hint, hal_meta_in);

    // extract hint from sensor
    extract_by_SensorOpenId(&hint, sensor_id);

    // extract hint from buffer
    extract(&hint, image_buffer);

    genFileName_RAW(
        file_name, sizeof(file_name), &hint,
        NSCam::TuningUtils::RAW_PORT_NULL, user_string);

    image_buffer->saveToFile(file_name);
  };

  auto const& v_process_frame_idx = selector_->process_frame_idx();
  for (auto const& process_frame_idx : v_process_frame_idx) {
    auto it = m_parsed_req_.find(process_frame_idx);
    if (it == m_parsed_req_.end())
      continue;

    auto const& req_idx = it->first;
    auto const& parsed_req = it->second;

    IImageBuffer* raw_buf_in = nullptr;
    if (parsed_req.raw_buf_in) {
      raw_buf_in = parsed_req.raw_buf_in;
      ainrLogD(
          "[IN] Full image VA: 0x%p "
          "size:(%d,%d) fmt: 0x%x planecount: %zu colorOrder: %d",
          reinterpret_cast<void*>(raw_buf_in->getBufVA(0)),
          raw_buf_in->getImgSize().w, raw_buf_in->getImgSize().h,
          raw_buf_in->getImgFormat(),
          raw_buf_in->getPlaneCount(),
          raw_buf_in->getColorArrangement());

      // dump input buffer
      char userString[50];
      auto cx = snprintf(
          userString, sizeof(userString), "aishutter2-in-%d", req_idx);
      dumpBuffer(
          parsed_req.hal_meta_in, parsed_req.sensor_id,
          raw_buf_in, userString);
    }

    if (parsed_req.qbin_buf_in) {
      auto const& qbin_buf_in = parsed_req.qbin_buf_in;
      ainrLogD(
          "[IN] Full image VA: 0x%p "
          "size:(%d,%d) fmt: 0x%x planecount: %zu colorOrder: %d",
          reinterpret_cast<void*>(qbin_buf_in->getBufVA(0)),
          qbin_buf_in->getImgSize().w, qbin_buf_in->getImgSize().h,
          qbin_buf_in->getImgFormat(),
          qbin_buf_in->getPlaneCount(),
          qbin_buf_in->getColorArrangement());

      // dump input buffer
      char userString[50];
      auto cx = snprintf(
          userString, sizeof(userString), "aishutter2-in-%d", req_idx);
      dumpBuffer(
          parsed_req.hal_meta_in, parsed_req.sensor_id,
          qbin_buf_in, userString);
    }

    if (parsed_req.raw_buf_out) {
      auto const& raw_buf_out = parsed_req.raw_buf_out;
      ainrLogD(
          "[OUT] Full image VA: 0x%p "
          "size:(%d,%d) fmt: 0x%x planecount: %zu colorOrder: %d",
          reinterpret_cast<void*>(raw_buf_out->getBufVA(0)),
          raw_buf_out->getImgSize().w, raw_buf_out->getImgSize().h,
          raw_buf_out->getImgFormat(),
          raw_buf_out->getPlaneCount(),
          raw_buf_out->getColorArrangement());

      // copy input to output
      if (raw_buf_in) {
        for (size_t i = 0; i < raw_buf_out->getPlaneCount(); ++i) {
          size_t planeBufSize = raw_buf_out->getBufSizeInBytes(i);
          MUINT8* srcPtr = reinterpret_cast<MUINT8*>(raw_buf_in->getBufVA(i));
          void* dstPtr = reinterpret_cast<void*>(raw_buf_out->getBufVA(i));
          memcpy(dstPtr, srcPtr, planeBufSize);
        }

        // set color arrangement
        int color_order = raw_buf_in->getColorArrangement();
        raw_buf_out->setColorArrangement(color_order);
        ainrLogD("set color_order to %d", color_order);

        // dump output buffer
        char userString[50];
        auto cx = snprintf(
            userString, sizeof(userString), "aishutter2-out-%d", req_idx);
        dumpBuffer(
            parsed_req.hal_meta_in, parsed_req.sensor_id,
            raw_buf_in, userString);
      }
    }
  }
  return MTRUE;
#else
    auto ret = core_->process(input_cb_);
    return ret;
#endif
  });

  future_ = std::shared_future<MBOOL>(std::move(fu));

  return true;
}

MBOOL
AiShutter2Ctrler::
wait() {
  MBOOL ret = MTRUE;

  if (future_.valid()) {
    future_.wait();
  } else {
    ret = MFALSE;
  }

  return ret;
}

void
AiShutter2Ctrler::
onComplete() {
#if !AISHUTTER2_UT
  auto main_frame_idx = core_->queryMainFrameIndex();
  for (auto const& it : m_parsed_req_) {
    auto const& idx = it.first;
    auto const& parsed_req = it.second;
    if (idx == main_frame_idx) {
      ainrLogD("main frame idx = %d", main_frame_idx);
      parsed_req.cb_ptr->onConfigMainFrame(parsed_req.req_ptr);
    }
  }
#endif

  for (auto const& it : m_parsed_req_) {
    auto const& parsed_req = it.second;
    parsed_req.cb_ptr->onCompleted(parsed_req.req_ptr, true);
  }
}

MINT32
AiShutter2Ctrler::
queryBufferIndex(const IMetadata* hal_meta_in) {
  if (cfg_.is_isphidl) {
    return 0;
  }

  MINT32 buffer_index = 0;
  if (IMetadata::getEntry<MINT32>(
      hal_meta_in, MTK_FEATURE_VALID_IMAGE_INDEX, buffer_index)) {
    ainrLogD(
        "get buffer_index(%d) from MTK_FEATURE_VALID_IMAGE_INDEX",
        buffer_index);
  } else {
    IMetadata::IEntry entry =
        hal_meta_in->entryFor(MTK_HDR_BLOB_IMGO_ORDER);
    if (!entry.isEmpty()) {
      auto entrySize = entry.count();
      for (int idx = 0; idx < entrySize; ++idx) {
        auto tmp = entry.itemAt(idx, Type2Type<MUINT8>());
        if (tmp == MTK_HDR_IMGO_NE) {
          buffer_index = idx;
          break;
        }
      }
      ainrLogD(
          "get buffer_index(%d) from MTK_HDR_BLOB_IMGO_ORDER",
          buffer_index);
    } else {
      ainrLogW("cannot get buffer_index from metadata");
    }
  }
  return buffer_index;
}

MVOID
AiShutter2Ctrler::
parseMeta(const IMetadata* hal_meta_in) {
  // parsing unique_key_
  if (!IMetadata::getEntry<MINT32>(
        hal_meta_in, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, unique_key_)) {
    ainrLogW("Cannot parse MTK_FEATURE_MULTIFRAME_UNIQUE_KEY");
  }
}

MVOID
AiShutter2Ctrler::
nddOdtRawIn(
    IImageBuffer* raw_buf_in,
    IMetadata* hal_meta_in,
    const MINT32& frame_idx) {
  if (!raw_buf_in) {
    return;
  }

  auto odt = std::make_shared<CaptureOdtUtil>(cfg_.sensor_id);
  if (odt->is_enable()) {
    if (!odt->readImage(
          raw_buf_in, NDD_RAW_IN_MODULE, NDD_RAW_IN_STAGE, frame_idx)) {
      ainrLogE("cannot read raw in buffer (frame_idx:%d)", frame_idx);
    }
  }

  DumpData data(NDD_RAW_IN_MODULE, NDD_RAW_IN_STAGE, cfg_.sensor_id);
  CaptureNddProvider::dump(LOG_TAG, *hal_meta_in, raw_buf_in, data);
}

void AiShutter2Ctrler::handleFR(IMetadata* meta) {
  // Check if enable for golden frame
  MBOOL is_golden = MFALSE;
  IMetadata::getEntry<MBOOL>(meta, MTK_FEATURE_BSS_ISGOLDEN, is_golden);
  if (is_golden == MFALSE) {
    return;
  }

  // check if FR enable
  IFaceRelight::Param param = {
    .hal_meta = meta,
    .sensor_id = cfg_.sensor_id,
  };
  auto fr_processor = IFaceRelight::createInstance(param);

  // set FR enable
  if (fr_processor) {
    if (fr_processor_) {
      ainrLogF("fr_processor_ is already exists");
    } else {
      fr_processor_ = fr_processor;
    }

    MINT64 value = 0;
    IMetadata::getEntry<MINT64>(meta, MTK_FEATURE_CAPTURE_SUB, value);

    value |= NSPipelinePlugin::MTK_SUB_FEATURE_AIFR;
    NSCam::IMetadata::setEntry<MINT64>(meta, MTK_FEATURE_CAPTURE_SUB, value);

    ainrLogD("enable FR");
  }
}

};  // namespace aicapture
};  // namespace NSCam
