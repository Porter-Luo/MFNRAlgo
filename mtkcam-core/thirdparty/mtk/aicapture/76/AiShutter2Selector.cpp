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
#define LOG_TAG "AiShutter2Selector"

// header
// mtkcam-interfaces
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>

// mtkcam-core
#include <mtkcam-core/aaa/common/mgr_3a_adapter/AwbMgrAdapt.h>
#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>
#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>

#include <BasicModule/auto/isp/isp_db_Type.h>

#include <list>
#include <map>
#include <memory>
#include <queue>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "isphal/IspControls.h"
#include "utils/Timers.h"

#include "./aicap_idx_struct_ext.h"
#include "./log.h"

#include "./AiShutter2Selector.h"

using mtk::hal3a::mtk_ae_exposure_setting;
using mtk::hal3a::mtk_hal3a_ae_info;
using mtk::hal3a::mtk_hal3a_ai3a_info;
using mtk::hal3a::MtkAeExpMode;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eCategory;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;

#define DB_FEATURE AIFeature_AIS2
#define DB_STAGE AIStage_IMAGE_SELECTION
#define NDD_STAGE AIStage_IMAGE_SELECTION

static_assert((sizeof(mtk::isphal::UserSettingAwb::debug_info)
        == sizeof(awb_isp_info_t::debug_info)),
    "ISPHAL debug_info size error");

static_assert((sizeof(mtk::isphal::UserSettingAwb::debug_info)
        == sizeof(multiwb_remap_out_t::debug_info)),
    "ISPHAL & AWB debug_info size error");

namespace NSCam {
namespace aicapture {
/******************************************************************************
 *
 ******************************************************************************/
static inline std::string toStr(
    const mtk::aimub::imgsel::SensorType& sensor_type) {
  std::string str = "";
  switch (sensor_type) {
    case mtk::aimub::imgsel::SensorType::UNDEFINED:
      str += "UNDEFINED";
      break;
    case mtk::aimub::imgsel::SensorType::NORMAL:
      str += "NORMAL";
      break;
    case mtk::aimub::imgsel::SensorType::STAGGER2:
      str += "STAGGER2";
      break;
    case mtk::aimub::imgsel::SensorType::STAGGER2_ISO_RCFG:
      str += "STAGGER2_ISO_RCFG";
      break;
    case mtk::aimub::imgsel::SensorType::STAGGER3:
      str += "STAGGER3";
      break;
    case mtk::aimub::imgsel::SensorType::STAGGER3_ISO_RCFG:
      str += "STAGGER3_ISO_RCFG";
      break;
    default:
      break;
  }
  return str;
}

static inline std::string toStr(
    const mtk::aimub::imgsel::ImageType& image_type) {
  std::string str = "";
  switch (image_type) {
    case mtk::aimub::imgsel::ImageType::UNDEFINED:
      str += "UNDEFINED";
      break;
    case mtk::aimub::imgsel::ImageType::NE:
      str += "NE";
      break;
    case mtk::aimub::imgsel::ImageType::SE:
      str += "SE";
      break;
    case mtk::aimub::imgsel::ImageType::ME:
      str += "ME";
      break;
    case mtk::aimub::imgsel::ImageType::LE:
      str += "LE";
      break;
    case mtk::aimub::imgsel::ImageType::DE:
      str += "DE";
      break;
    default:
      break;
  }
  return str;
}

static inline std::string toStr(
    const mtk::aimub::imgsel::Tone& tone) {
  std::string str = "";
  switch (tone) {
    case mtk::aimub::imgsel::Tone::MSTM:
      str += "MSTM";
      break;
    case mtk::aimub::imgsel::Tone::DRC:
      str += "DRC";
      break;
    case mtk::aimub::imgsel::Tone::NONE:
      str += "NONE";
    default:
      break;
  }
  return str;
}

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

static inline std::string blob2Str(const MINT32& blob_type) {
  std::string str = "";
  switch (blob_type) {
    case MTK_HDR_IMGO_NE:
      str += "IMGO_NE";
      break;
    case MTK_HDR_IMGO_ME:
      str += "IMGO_ME";
      break;
    case MTK_HDR_IMGO_SE:
      str += "IMGO_SE";
      break;
    default:
      break;
  }
  return str;
}

static inline void writeFeatureDecisionLog(
    IMetadata* log_meta,
    const MINT32& sensor_id,
    const char* log) {
  NSCam::TuningUtils::scenariorecorder::DecisionInput param;
  param.staticInfo.sensorId = sensor_id;
  param.staticInfo.moduleId = NSCam::Utils::ULog::MOD_P2_CAPTURE_LIB_AICAPTURE;
  param.decisionType = NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;
  param.isCapture = true;
  WRITE_DECISION_LOG_INTO_FILE(log_meta, param, "%s", log);
}

static inline void dump(
    const mtk::aimub::imgsel::Input1& selector_algo_in_1,
    const MINT32& sensor_id,
    IMetadata* log_meta) {
  {
    std::ostringstream oss;
    oss << "[Input1] sensor(" << toStr(selector_algo_in_1.sensor)
        << ") is_forced_on(" << selector_algo_in_1.is_forced_on << ')';
    ainrLogD("%s", oss.str().c_str());
    writeFeatureDecisionLog(log_meta, sensor_id, oss.str().c_str());

    std::ostringstream oss_cat;
    oss_cat << "[Input1] sensor:"
        << static_cast<int32_t>(selector_algo_in_1.sensor)
        << " is_forced_on:" << selector_algo_in_1.is_forced_on << ' ';
    CAT_LOGD("[CAT][AIMUB] %s", oss_cat.str().c_str());
  }

  auto const& frames = selector_algo_in_1.frames;
  for (auto const& frame : frames) {
    {
      std::ostringstream oss;
      oss << "[Input1] frame_id(" << frame.frame_id
          << ") score(" << frame.score
          << ") is_zsd(" << frame.is_zsd
          << ") bv(" << frame.bv
          << ") hdr_ratio(" << frame.hdr_ratio
          << ") is_with_motion(" << frame.is_with_motion
          << ") is_zsl_suggested(" << frame.is_zsl_suggested
          << ") is_hdr(" << frame.is_hdr
          << ") ae_state(" << static_cast<uint32_t>(frame.ae_state)
          << ") af_state(" << static_cast<uint32_t>(frame.af_state)
          << ") awb_state(" << static_cast<uint32_t>(frame.awb_state)
          << ") lens_state(" << static_cast<uint32_t>(frame.lens_state)
          << ") is_ae_soft_stable(" << frame.is_ae_soft_stable << ')';
      ainrLogD("%s", oss.str().c_str());
      writeFeatureDecisionLog(log_meta, sensor_id, oss.str().c_str());
    }

    for (auto const& info : frame.infos) {
      std::ostringstream oss;
      oss << "[Input1]   type(" << toStr(info.type)
        << ") exposure_time(" << info.exposure_time
        << ") sensor_gain(" << info.sensor_gain
        << ") digital_gain(" << info.digital_gain
        << ") iso(" << info.iso << ')';
      ainrLogD("%s", oss.str().c_str());
      writeFeatureDecisionLog(log_meta, sensor_id, oss.str().c_str());

      std::ostringstream oss_cat;
      oss_cat << "[Input1] frame_id:" << frame.frame_id
          << " score:" << frame.score
          << " is_with_motion:" << frame.is_with_motion
          << " is_zsl_suggested:" << frame.is_zsl_suggested
          << " is_hdr:" << frame.is_hdr
          << " type:" << static_cast<int32_t>(info.type)
          << " exposure_time:" << info.exposure_time
          << " sensor_gain:" << info.sensor_gain
          << " digital_gain:" << info.digital_gain
          << " iso:" << info.iso << ' ';
      CAT_LOGD("[CAT][AIMUB] %s", oss_cat.str().c_str());
    }
  }
}

static inline void dump(
    const mtk::aimub::imgsel::Output1& selector_algo_out_1,
    const MINT32& sensor_id,
    IMetadata* log_meta) {
  {
    std::ostringstream oss;
    oss << "[Output1] enabled(" << selector_algo_out_1.enabled
        << ") is_forced_nonzsl(" << selector_algo_out_1.is_forced_nonzsl
        << ") is_offline_awb_on(" << selector_algo_out_1.is_offline_awb_on
        << ") tone(" << toStr(selector_algo_out_1.tone)
        << ") bss_type(" << toStr(selector_algo_out_1.bss_type) << ')';
    ainrLogD("%s", oss.str().c_str());
    writeFeatureDecisionLog(log_meta, sensor_id, oss.str().c_str());

    std::ostringstream oss_cat;
    oss_cat << "[Output1] enabled:" << selector_algo_out_1.enabled
        << " is_forced_nonzsl:" << selector_algo_out_1.is_forced_nonzsl
        << " tone:" << static_cast<int32_t>(selector_algo_out_1.tone)
        << " bss_type:"
        << static_cast<int32_t>(selector_algo_out_1.bss_type) << ' ';
    CAT_LOGD("[CAT][AIMUB] %s", oss_cat.str().c_str());
  }

  auto const& frames = selector_algo_out_1.frames;
  for (auto const& frame : frames) {
    std::ostringstream oss;
    oss << "[Output1] is_preview(" << frame.is_preview
        << ") frame_id(" << frame.frame_id
        << ") is_bss_cand(" << frame.is_bss_cand
        << ") types(";
    for (auto const& type : frame.types) {
      oss << toStr(type) << "/";
    }
    oss << ')';
    ainrLogD("%s", oss.str().c_str());
    writeFeatureDecisionLog(log_meta, sensor_id, oss.str().c_str());

    // TODO(MTK): consider 2DOL cases
    std::ostringstream oss_cat;
    oss_cat << "[Output1] is_preview:" << frame.is_preview
        << " frame_id:" << frame.frame_id
        << " is_bss_cand:" << frame.is_bss_cand
        << " types:";
    for (auto const& type : frame.types) {
      oss_cat << static_cast<int32_t>(type) << ' ';
    }
    CAT_LOGD("[CAT][AIMUB] %s", oss_cat.str().c_str());
  }
}

static void dump(
    const mtk::aimub::imgsel::RepickInput& repick_input,
    const MINT32& sensor_id,
    IMetadata* log_meta) {
  {
    std::ostringstream oss;
    oss << "[RepickInput] passed_time_in_ms("
        << repick_input.passed_time_in_ms
        << ") is_last_repick(" << repick_input.is_last_repick << ')';
    ainrLogD("%s", oss.str().c_str());
    writeFeatureDecisionLog(log_meta, sensor_id, oss.str().c_str());
  }

  auto const& frames = repick_input.frames;
  for (auto const& frame : frames) {
    {
      std::ostringstream oss;
      oss << "[RepickInput] frame_id(" << frame.frame_id
          << ") score(" << frame.score
          << ") is_zsd(" << frame.is_zsd
          << ") bv(" << frame.bv
          << ") hdr_ratio(" << frame.hdr_ratio
          << ") is_with_motion(" << frame.is_with_motion
          << ") is_zsl_suggested(" << frame.is_zsl_suggested
          << ") is_hdr(" << frame.is_hdr
          << ") ae_state(" << static_cast<uint32_t>(frame.ae_state)
          << ") af_state(" << static_cast<uint32_t>(frame.af_state)
          << ") awb_state(" << static_cast<uint32_t>(frame.awb_state)
          << ") lens_state(" << static_cast<uint32_t>(frame.lens_state)
          << ") is_ae_soft_stable(" << frame.is_ae_soft_stable << ')';
      ainrLogD("%s", oss.str().c_str());
      writeFeatureDecisionLog(log_meta, sensor_id, oss.str().c_str());
    }

    for (auto const& info : frame.infos) {
      std::ostringstream oss;
      oss << "[RepickInput]   type(" << toStr(info.type)
          << ") exposure_time(" << info.exposure_time
          << ") sensor_gain(" << info.sensor_gain
          << ") digital_gain(" << info.digital_gain
          << ") iso(" << info.iso << ')';
      ainrLogD("%s", oss.str().c_str());
      writeFeatureDecisionLog(log_meta, sensor_id, oss.str().c_str());
    }
  }
}

static void dump(
    const mtk::aimub::imgsel::RepickOutput& repick_output,
    const MINT32& sensor_id,
    IMetadata* log_meta) {
  {
    std::ostringstream oss;
    oss << "[RepickOutput] is_forced_nonzsl ("
        << repick_output.is_forced_nonzsl
        << ") error_msg(" << repick_output.error_msg << ')';
    ainrLogD("%s", oss.str().c_str());
    writeFeatureDecisionLog(log_meta, sensor_id, oss.str().c_str());
  }

  auto const& frames = repick_output.previews;
  for (auto const& frame : frames) {
    std::ostringstream oss;
    oss << "[RepickOutput] is_preview(" << frame.is_preview
        << ") frame_id(" << frame.frame_id
        << ") is_bss_cand(" << frame.is_bss_cand
        << ") types(";
    for (auto const& type : frame.types) {
      oss << toStr(type) << "/";
    }
    oss << ')';
    ainrLogD("%s", oss.str().c_str());
    writeFeatureDecisionLog(log_meta, sensor_id, oss.str().c_str());
  }
}

static void dump(const mtk::aimub::imgsel::Input2& selector_algo_in_2) {
  {
    std::ostringstream oss;
    oss << "[Input2] sensor(" << toStr(selector_algo_in_2.sensor)
        << ") tone(" << toStr(selector_algo_in_2.tone) << ')';
    ainrLogD("%s", oss.str().c_str());

    std::ostringstream oss_cat;
    oss_cat << "[Input2] sensor:"
        << static_cast<int32_t>(selector_algo_in_2.sensor)
        << " tone:" << static_cast<int32_t>(selector_algo_in_2.tone) << ' ';
    CAT_LOGD("[CAT][AIMUB] %s", oss_cat.str().c_str());
  }

  auto const& frames = selector_algo_in_2.frames;
  for (auto const& frame : frames) {
    {
      std::ostringstream oss;
      oss << "[Input2] frame_id(" << frame.frame_id
          << ") score(" << frame.score
          << ") is_zsd(" << frame.is_zsd
          << ") bv(" << frame.bv
          << ") hdr_ratio(" << frame.hdr_ratio
          << ") is_with_motion(" << frame.is_with_motion
          << ") is_zsl_suggested(" << frame.is_zsl_suggested
          << ") is_hdr(" << frame.is_hdr
          << ") ae_state(" << static_cast<uint32_t>(frame.ae_state)
          << ") af_state(" << static_cast<uint32_t>(frame.af_state)
          << ") awb_state(" << static_cast<uint32_t>(frame.awb_state)
          << ") lens_state(" << static_cast<uint32_t>(frame.lens_state)
          << ") is_ae_soft_stable(" << frame.is_ae_soft_stable << ')';
      ainrLogD("%s", oss.str().c_str());
    }

    for (auto const& info : frame.infos) {
      std::ostringstream oss;
      oss << "[Input2]   type(" << toStr(info.type)
          << ") exposure_time(" << info.exposure_time
          << ") sensor_gain(" << info.sensor_gain
          << ") digital_gain(" << info.digital_gain
          << ") iso(" << info.iso << ')';
      ainrLogD("%s", oss.str().c_str());

      std::ostringstream oss_cat;
      oss_cat << "[Input2] frame_id:" << frame.frame_id
          << " score:" << frame.score
          << " is_with_motion:" << frame.is_with_motion
          << " is_zsl_suggested:" << frame.is_zsl_suggested
          << " is_hdr:" << frame.is_hdr
          << " type:" << static_cast<int32_t>(info.type)
          << " exposure_time:" << info.exposure_time
          << " sensor_gain:" << info.sensor_gain
          << " digital_gain:" << info.digital_gain
          << " iso:" << info.iso << ' ';
      CAT_LOGD("[CAT][AIMUB] %s", oss_cat.str().c_str());
    }
  }
}

static void dump(const mtk::aimub::imgsel::Output2& selector_algo_out_2) {
  {
    std::ostringstream oss;
    oss << "[Output2] hdr_ratio(" << selector_algo_out_2.hdr_ratio << ')';
    ainrLogD("%s", oss.str().c_str());

    std::ostringstream oss_cat;
    oss_cat << "[Output2] hdr_ratio:" << selector_algo_out_2.hdr_ratio << ' ';
    CAT_LOGD("[CAT][AIMUB] %s", oss_cat.str().c_str());
  }

  auto const& frames = selector_algo_out_2.frames;
  for (auto const& frame : frames) {
    std::ostringstream oss;
    oss << "[Output2] is_preview(" << frame.is_preview
        << ") frame_id(" << frame.frame_id
        << ") is_bss_cand(" << frame.is_bss_cand
        << ") types(";
    for (auto const& type : frame.types) {
      oss << toStr(type) << "/";
    }
    oss << ')';
    ainrLogD("%s", oss.str().c_str());

    std::ostringstream oss_cat;
    oss_cat << "[Output2] is_preview:" << frame.is_preview
        << " frame_id:" << frame.frame_id
        << " is_bss_cand:" << frame.is_bss_cand
        << " types:";
    for (auto const& type : frame.types) {
      oss_cat << static_cast<int32_t>(type) << ' ';
    }
    CAT_LOGD("[CAT][AIMUB] %s", oss_cat.str().c_str());
  }
}

static void dump(const std::map<uint32_t, AiShutter2Selector::OpT>& out)  {
  for (auto const& it : out) {
    ainrLogD("[HistoryFrameOperatorOut] historyFrameNo(%d) opt(%d)",
        it.first, it.second);
  }
}

static void dump(const AiShutter2Selector::SelectOutputParams& out) {
  auto const& selected = out.selected;
  for (auto const& it : selected) {
    auto const& zslFrameIdx = it.first;
    auto const& zslFrameResult = it.second;
    ainrLogD(
        "[SelectOutputParams] zslFrameIdx(%d) historyFrameNo(%d) clone(%d)",
        zslFrameIdx, zslFrameResult.frameNo, zslFrameResult.clone);
  }

  auto const& operations = out.operations;
  for (auto it : operations) {
    ainrLogD("[SelectOutputParams] historyFrameNo(%d) opt(%d)",
        it.first, it.second);
  }

  std::ostringstream oss;
  oss << "[SelectOutputParams] keepPreCollects(";
  auto const& keepPreCollects = out.keepPreCollects;
  for (auto const& keepPreCollect : keepPreCollects) {
    oss << keepPreCollect << ' ';
  }
  oss << ')';
  ainrLogD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT8
AiShutter2Selector::
getZsdBufferMaxNum() {
  return mtk::aimub::imgsel::get_max_group_num();
}

std::shared_ptr<AiShutter2Selector>
AiShutter2Selector::
create(const Config& cfg) {
  std::shared_ptr<AiShutter2Selector> selector =
      std::make_shared<AiShutter2Selector>(cfg);

  if (selector == nullptr) {
    ainrLogF("fail to create AiShutter2Selector");
  }

  return selector;
}

AiShutter2Selector::
AiShutter2Selector(const Config& cfg)
    : cfg_(cfg)
    , need_qbin_(MFALSE)
    , enable_(MFALSE)
    , algo_(ICore::Algo::kNone)
    , frame_cnt_(0)
    , pre_collect_frame_cnt_(0)
    , bss_frame_cnt_(0)
    , need_repick_(MFALSE)
    , last_repick_hf_no_(UINT32_MAX)
    , golden_NE_idx_(UINT8_MAX)
    , golden_SE_idx_(UINT8_MAX)
    , last_frame_idx_(UINT8_MAX)
    , process_frame_cnt_(0)
    , is_offline_awb_(false)
    , zsd_frame_no_(UINT32_MAX)
    , collected_cnt_(0)
    , pending_cnt_(0)
    , is_unpacked_(MFALSE) {
  // need_qbin_
  if (cfg_.valid_exp_num == MTK_STAGGER_VALID_EXPOSURE_2) {
    need_qbin_ = MTRUE;
  }
  ainrLogI("need_qbin_:%d", need_qbin_);

  // tuning_provider_
  tuning_provider_ =
      std::make_shared<CaptureTuningProvider>(cfg_.sensor_id);

  // zsl_time_diff_ms_
  int64_t default_zsl_ts_diff = NSCam::Utils::Properties::property_get_int64(
      "ro.vendor.camera3.zsl.default", 0);
  int64_t project_zsl_ts_diff = NSCam::Utils::Properties::property_get_int64(
      "ro.vendor.camera3.zsl.project", 0);
  int64_t user_zsl_ts_diff = NSCam::Utils::Properties::property_get_int64(
      "vendor.debug.camera3.zsl.timestamp", 0);
  zsl_time_diff_ms_ =
      default_zsl_ts_diff + project_zsl_ts_diff + user_zsl_ts_diff;
}

AiShutter2Selector::
~AiShutter2Selector() {
  ainrLogD("%s", __func__);
}

/******************************************************************************
 * ReqSetting
 ******************************************************************************/
void
AiShutter2Selector::
dumpReqSetting() const {
  for (auto const& req_setting : v_req_setting_) {
    ainrLogD(
        "[ReqSetting] history_frame_no(%d) pre_collect_frame_no(%d) "
        "exp_level(%s) blob_type(%s) "
        "is_bss_enable(%d) is_clone(%d)",
        req_setting.history_frame_no, req_setting.pre_collect_frame_no,
        exp2Str(req_setting.exp_level).c_str(),
        blob2Str(req_setting.blob_type).c_str(),
        req_setting.is_bss_enable, req_setting.is_clone);
  }
}

/******************************************************************************
 * For MTKIMGSEL phase_1
 ******************************************************************************/
void
AiShutter2Selector::
doSelect(const SelectIn& in) {
  CAM_ULOGM_TAGLIFE("AIMUB doSelect");

  auto const& history_frame_operator = in.history_frame_operator;

  if (in.history_frame_operator == nullptr) {
    ainrLogF("history_frame_operator is nullptr");
    return;
  }

  auto is_odt = odt_doSelect();
  if (is_odt) {
    return;
  }

  ainrLogD("%s +", __func__);

  auto const& current_frames = history_frame_operator->beginOperate(LOG_TAG);
  auto const& history_frames = current_frames.historyFrames;
  auto const& inflight_frames = current_frames.inflightFrames;
  auto history_cnt = history_frames.size();
  auto inflight_cnt = inflight_frames.size();
  ainrLogD("history_cnt(%zu) inflight_cnt(%zu)", history_cnt, inflight_cnt);

  // set zsd_frame_no_
  setZSD(history_frames);

  mtk::aimub::imgsel::Input1 selector_algo_in_1;
  convertToAlgoInput_1(selector_algo_in_1, history_frames, in.hal_meta_in);

  mtk::aimub::imgsel::Output1 selector_algo_out_1;
  auto ret_imgsel = mtk::aimub::imgsel::main1(
      selector_algo_in_1, &selector_algo_out_1, &selector_algo_storage_);
  if (!ret_imgsel) {
    ainrLogF("mtk::aimub::imgsel::main1 process failed!!!");
  }

  convertFromAlgoOutput_1(selector_algo_out_1, in.hal_meta_in);

  extractRepickInfo(history_frames, inflight_frames);

  std::map<uint32_t, OpT> out;
  generateOut_negotiate(out);

  auto ret = history_frame_operator->endOperate(out);
  if (!ret) {
    enable_ = MFALSE;
    ainrLogF("history_frame_operator->endOperate failed!!!");
  }

  ainrLogD("%s -", __func__);
}

bool
AiShutter2Selector::
odt_doSelect() {
  auto odt = std::make_shared<CaptureOdtUtil>(cfg_.sensor_id);
  if (!odt->is_enable()) {
    return false;
  }

  enable_ = MTRUE;

  pending_cnt_ = frame_cnt_ = getZsdBufferMaxNum();

  // TODO(MTK): deal with Stagger 2EXP case
  for (int i = 0; i < frame_cnt_; ++i) {
    ReqSetting req_setting;
    req_setting.pre_collect_frame_no = pre_collect_frame_cnt_;
    req_setting.exp_level = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL;
    req_setting.blob_type = expLevel2BlobType(req_setting.exp_level);
    req_setting.is_bss_enable = true;
    v_req_setting_.emplace_back(std::move(req_setting));

    v_exp_level_.emplace_back(req_setting.exp_level);

    std::vector<MINT32> v_exp_level;
    v_exp_level.emplace_back(req_setting.exp_level);
    v_v_pre_collect_exp_level_.emplace_back(v_exp_level);

    v_is_bss_enable_.emplace_back(req_setting.is_bss_enable);
    if (req_setting.is_bss_enable) {
      ++bss_frame_cnt_;
    }

    ++pre_collect_frame_cnt_;
  }

  dumpReqSetting();

  return true;
}

void
AiShutter2Selector::
convertToAlgoInput_1(
    mtk::aimub::imgsel::Input1& selector_algo_in_1,
    const std::map<uint32_t, HistoryFrame>& history_frames,
    IMetadata* log_meta) {
  // prepare sensor
  selector_algo_in_1.sensor = decideSensorType();

  // prepare is_forced_on
  selector_algo_in_1.is_forced_on =
      (cfg_.is_force_enable || cfg_.is_isphidl);

  // prepare frames
  const IMetadata* last_hal_meta_in = nullptr;
  for (auto const& [history_frame_no, history_frame] : history_frames) {
    if (!is_valid_history_frame(
        history_frame, history_frame_no, cfg_.sensor_id)) {
      continue;
    }

    auto app_stream_id = eSTREAMID_META_APP_DYNAMIC_BEGIN
        + static_cast<StreamId_T>(cfg_.sensor_id);
    auto const& app_metas = history_frame.appMetas;
    auto it_app_meta = app_metas.find(app_stream_id);

    auto hal_stream_id = eSTREAMID_META_PIPE_DYNAMIC_BEGIN
        + static_cast<StreamId_T>(cfg_.sensor_id);
    auto const& hal_metas = history_frame.halMetas;
    auto it_hal_meta = hal_metas.find(hal_stream_id);

    if (it_app_meta != app_metas.end()
        && it_hal_meta != hal_metas.end()) {
      auto const& app_meta = it_app_meta->second;
      auto const& hal_meta = it_hal_meta->second;

      last_hal_meta_in = it_hal_meta->second;

      selector_algo_in_1.frames.emplace_back();
      auto& frame = selector_algo_in_1.frames.back();
      extractFrameIn(frame, app_meta, hal_meta, history_frame_no);
    } else {
      ainrLogW(
          "no app_stream_id:%ld or hal_stream_id:%ld "
          "for history_frame_no:%d",
          app_stream_id, hal_stream_id, history_frame_no);
    }
  }

  // prepare db
  selector_algo_in_1.db =
      tuning_provider_->query<isp_aimubselector_Param>(
      DB_FEATURE, DB_STAGE).get();

  // reserve AE info for MSTM
  extractMSTMParam(last_hal_meta_in);

  dump(selector_algo_in_1, cfg_.sensor_id, log_meta);
}

void
AiShutter2Selector::
convertFromAlgoOutput_1(
    mtk::aimub::imgsel::Output1& selector_algo_out_1,
    IMetadata* log_meta) {
  dump(selector_algo_out_1, cfg_.sensor_id, log_meta);

  // set enable_
  if (selector_algo_out_1.enabled) {
    enable_ = MTRUE;
  } else {
    return;
  }

  // set is_offline_awb_
  auto is_offline_awb = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.aishutter2.offlineawb.enable", -1);
  is_offline_awb_ = (is_offline_awb == -1) ?
      selector_algo_out_1.is_offline_awb_on : is_offline_awb;

  // set v_req_setting_
  auto const& frames = selector_algo_out_1.frames;
  for (auto const& frame : frames) {
    auto const& types = frame.types;
    size_t type_size = types.size();

    std::vector<MINT32> v_exp_level;
    for (int i = 0; i < type_size; ++i) {
      auto const& type = types.at(i);

      v_req_setting_.emplace_back();
      auto& req_setting = v_req_setting_.back();

      // set history_frame_no
      req_setting.history_frame_no = frame.frame_id;

      // set pre_collect_frame_no
      if (!frame.is_preview) {
        req_setting.pre_collect_frame_no = pre_collect_frame_cnt_;
      }

      // set need_repick_
      if (frame.is_preview && frame.frame_id == UINT32_MAX) {
        need_repick_ = true;
      }

      // set exp_level & v_exp_level_
      req_setting.exp_level = imageType2ExpLevel(type);
      v_exp_level_.emplace_back(req_setting.exp_level);
      if (frame.frame_id == UINT32_MAX) {
        v_exp_level.emplace_back(req_setting.exp_level);
      }

      // set blob_type
      req_setting.blob_type = expLevel2BlobType(req_setting.exp_level);

      // set is_bss_enable
      if (frame.is_bss_cand && type == selector_algo_out_1.bss_type) {
        req_setting.is_bss_enable = true;
      }

      // set is_clone
      if (i == type_size-1) {
        req_setting.is_clone = false;
      } else {
        req_setting.is_clone = true;
      }
    }

    // set pre_collect_frame_cnt_
    if (!frame.is_preview) {
      ++pre_collect_frame_cnt_;
    }

    // set v_v_pre_collect_exp_level_
    if (!frame.is_preview) {
      v_v_pre_collect_exp_level_.emplace_back(v_exp_level);
    }
  }

  // set frame_cnt_
  frame_cnt_ = v_req_setting_.size();

  bool is_zsl = false;
  for (auto const& req_setting : v_req_setting_) {
    // set v_is_bss_enable_ & bss_frame_cnt_
    v_is_bss_enable_.emplace_back(req_setting.is_bss_enable);
    if (req_setting.is_bss_enable) {
      ++bss_frame_cnt_;
    }

    if (req_setting.pre_collect_frame_no == UINT8_MAX) {
      is_zsl = true;
    }
  }

  // set algo_
  algo_ = extractAlgo(
      selector_algo_out_1.tone, is_zsl,
      selector_algo_out_1.is_forced_nonzsl);

  // set pending_cnt_
  pending_cnt_ = frame_cnt_;

  if (frame_cnt_ < 1) {
    enable_ = MFALSE;
  }

  dumpReqSetting();
}

void
AiShutter2Selector::
extractRepickInfo(
    const std::map<uint32_t, HistoryFrame>& history_frames,
    const std::map<uint32_t, InflightFrame>& inflight_frames) {
  if (!need_repick_) {
    return;
  }

  uint8_t repick_cnt = 0;
  std::set<uint32_t> selected_history_frame_no;
  for (auto const& req_setting : v_req_setting_) {
    if (req_setting.pre_collect_frame_no == UINT8_MAX) {
      if (req_setting.history_frame_no != UINT32_MAX) {
        selected_history_frame_no.insert(req_setting.history_frame_no);
      } else {
        ++repick_cnt;
      }
    }
  }

  // check repick_cnt vs available_history_cnt
  auto const history_cnt = history_frames.size();
  auto const available_history_cnt =
      history_cnt - selected_history_frame_no.size();
  if (repick_cnt > (available_history_cnt)) {
    ainrLogF("no enough history frame for repick, "
        "repick_cnt:%d available_history_cnt:%lu(history_cnt:%lu)!!!",
        repick_cnt, available_history_cnt, history_cnt);
    return;
  }

  // extract s_backup_repick_hf_no_
  for (auto rit_hf = history_frames.rbegin();
      rit_hf != history_frames.rend(); ++rit_hf) {
    if (s_backup_repick_hf_no_.size() == repick_cnt)
      break;

    if (selected_history_frame_no.count(rit_hf->first))
      continue;

    s_backup_repick_hf_no_.insert(rit_hf->first);
  }

  {
    std::ostringstream oss;
    oss << "s_backup_repick_hf_no_:";
    for (auto const& frame_no : s_backup_repick_hf_no_) {
      oss << static_cast<int32_t>(frame_no) << ' ';
    }
    ainrLogD("%s", oss.str().c_str());
  }

  // extract last_repick_hf_no_
  auto rit_if = inflight_frames.rbegin();
  if (rit_if != inflight_frames.rend()) {
    last_repick_hf_no_ = rit_if->first;
    ainrLogD("last_repick_hf_no_:%u", last_repick_hf_no_);
  }
}

void
AiShutter2Selector::
generateOut_negotiate(std::map<uint32_t, OpT>& out) {
  for (auto const& req_setting : v_req_setting_) {
    auto const& history_frame_no = req_setting.history_frame_no;
    if ((history_frame_no != UINT32_MAX)
        && (!out.count(history_frame_no))) {
      out.emplace(history_frame_no, OpT::lock);
    }
  }

  for (auto const& backup_repick_hf_no : s_backup_repick_hf_no_) {
    out.emplace(backup_repick_hf_no, OpT::lock);
  }

  dump(out);
}

MUINT32
AiShutter2Selector::
extractAlgo(
    const Tone& tone, const bool& is_zsl, const bool& is_abnormal) {
  MUINT32 algo = ICore::Algo::kAishutter2_0;

  // add PostProc bit
  switch (tone) {
    case Tone::MSTM:
      algo |= ICore::Algo::kMSTM;
      break;
    case Tone::NONE:
    default:
      break;
  }

  // add ZSL bit
  if (is_zsl) {
    algo |= ICore::Algo::kZSL;
  }

  // add abnormal bit
  if (is_abnormal) {
    algo |= ICore::Algo::kAbnormal;
  }

  return algo;
}

/******************************************************************************
 * For MTKIMGSEL phase_2
 ******************************************************************************/
void
AiShutter2Selector::
doBSSDrop(const std::vector<BSSDropIn>& in) {
  CAM_ULOGM_TAGLIFE("AIMUB doBSSDrop");

  if (cfg_.is_isphidl) {
    unpackPack(in);
    dumpReqSetting();
  }

  auto is_odt = odt_BSSDrop();
  if (is_odt) {
    return;
  }

  extractGoldenIdx(in);

  extractAWBParam(in);

  mtk::aimub::imgsel::Input2 selector_algo_in_2;
  convertToAlgoInput_2(selector_algo_in_2, in);

  mtk::aimub::imgsel::Output2 selector_algo_out_2;
  auto ret = mtk::aimub::imgsel::main2(
      selector_algo_in_2, &selector_algo_out_2, &selector_algo_storage_);
  if (!ret) {
    ainrLogF("mtk::aimub::imgsel::main2 process failed!!!");
  }

  convertFromAlgoOutput_2(selector_algo_out_2);
}

bool
AiShutter2Selector::
odt_BSSDrop() {
  auto odt = std::make_shared<CaptureOdtUtil>(cfg_.sensor_id);
  if (!odt->is_enable()) {
    return false;
  }

  MINT32 process_frame_cnt_odt = 0;
  std::list<MINT32> l_frame_idx_odt;
  ICore::odtReadBack(process_frame_cnt_odt, l_frame_idx_odt, cfg_.sensor_id);

  process_frame_cnt_ = static_cast<MUINT8>(process_frame_cnt_odt);
  for (auto const& it : l_frame_idx_odt) {
    v_process_frame_idx_.emplace_back(static_cast<MUINT8>(it));
  }

  {
    // dump
    std::ostringstream oss;
    oss << "process_frame_cnt_("
        << static_cast<int32_t>(process_frame_cnt_)
        << ") v_process_frame_idx_( ";
    for (auto const& process_frame_idx : v_process_frame_idx_) {
      oss << static_cast<int32_t>(process_frame_idx) << ' ';
    }
    oss << ") ";
    ainrLogD("%s", oss.str().c_str());
  }

  return true;
}

void
AiShutter2Selector::
extractGoldenIdx(
    const std::vector<BSSDropIn>& v_bss_drop_in) {
  for (auto const& bss_drop_in : v_bss_drop_in) {
    auto const& idx = bss_drop_in.idx;
    auto const& meta = bss_drop_in.hal_meta_in;

    MBOOL is_golden = MFALSE;
    IMetadata::getEntry<MBOOL>(
        meta, MTK_FEATURE_BSS_ISGOLDEN, is_golden);
    if (is_golden) {
      auto const& history_frame_no =
          v_req_setting_.at(idx).history_frame_no;

      if (m_history_frame_info_.count(history_frame_no)) {
        auto& history_frame_info =
            m_history_frame_info_.at(history_frame_no);

        if (history_frame_info.m_exp_to_idx.count(
            MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL)) {
          golden_NE_idx_ = history_frame_info.m_exp_to_idx
            .at(MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL);
        } else {
          golden_NE_idx_ = idx;
        }

        history_frame_info.is_golden = true;
        if (history_frame_info.m_exp_to_idx.count(
            MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT)) {
          golden_SE_idx_ = history_frame_info.m_exp_to_idx
            .at(MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT);
        } else {
          golden_SE_idx_ = idx;
        }
      } else {
        // TODO(MTK): consider 2DOL cases
        ainrLogW("no history_frame_info for frame_id:%d", idx);
        golden_NE_idx_ = golden_SE_idx_ = idx;
      }

      ainrLogD("golden_NE_idx_:%d golden_SE_idx_:%d",
          golden_NE_idx_, golden_SE_idx_);
      break;
    }
  }
  dumpHistoryFrameInfo();
}

void
AiShutter2Selector::
extractAWBParam(
    const std::vector<BSSDropIn>& v_bss_drop_in) {
  if (decideSensorType() != SensorType::NORMAL) {
    ainrLogD("AWB2.0: No Need");
    return;
  }

  if (is_offline_awb_)
    return;

  bool direct_reapply = false;
  if (algo_ & ICore::Algo::kMSTM) {
    direct_reapply = true;
    for (auto const& req_setting : v_req_setting_) {
      if (req_setting.pre_collect_frame_no == UINT8_MAX) {
        direct_reapply = false;
        break;
      }
    }
  }

  IMetadata* awb_setting_meta = nullptr;
  if (direct_reapply) {
    awb_setting_meta = v_bss_drop_in.at(v_bss_drop_in.size()-1).hal_meta_in;
    last_frame_idx_ = v_bss_drop_in.at(v_bss_drop_in.size()-1).idx;
  } else {
    awb_setting_meta = v_bss_drop_in.at(golden_SE_idx_).hal_meta_in;
  }

  mtk::isphal::UserSettingAwb awb_setting{};
  if (awb_setting_meta) {
    IMetadata::Memory memory;
    if (IMetadata::getEntry<IMetadata::Memory>(
        awb_setting_meta, MTK_PROCESSOR_CAMINFO, memory)) {
      if (memory.size() != sizeof(mtk::isphal::v1_0::IspPerframeControl)) {
        ainrLogF("IspPerframeControl size mismatch memory/struct(%zu/%zu)",
            memory.size(), sizeof(mtk::isphal::v1_0::IspPerframeControl));
      }
      auto info = reinterpret_cast<
          const mtk::isphal::v1_0::IspPerframeControl*>(memory.array());
      awb_setting.gain_r = info->awb_info.pgn.i4R;
      awb_setting.gain_g = info->awb_info.pgn.i4G;
      awb_setting.gain_b = info->awb_info.pgn.i4B;
      memcpy(&awb_setting.debug_info, &info->awb_info.debug_info,
          sizeof(awb_setting.debug_info));
    }
  }

  if (!direct_reapply) {
    // prepare golden meta
    IMetadata* bss_hal_meta_in = v_bss_drop_in.at(golden_SE_idx_).hal_meta_in;

    // prepare non-golden meta
    MINT32 golden_exp_level = v_req_setting_.at(golden_SE_idx_).exp_level;
    auto extract_candiate = [&](MUINT8& dst_idx, const MUINT8& src_idx) {
      if (algo_ & ICore::Algo::kMSTM) {
        auto const& candidate_exp_level = v_req_setting_.at(src_idx).exp_level;
        if (candidate_exp_level != golden_exp_level) {
          dst_idx = src_idx;
        }
      } else {
        dst_idx = src_idx;
      }
    };

    MUINT8 pre_candidate_idx = UINT8_MAX;
    MUINT8 post_candidate_idx = UINT8_MAX;
    for (size_t idx = 0; idx < v_req_setting_.size(); ++idx) {
      if (idx < golden_SE_idx_) {
        extract_candiate(pre_candidate_idx, idx);
      } else if (idx > golden_SE_idx_) {
        extract_candiate(post_candidate_idx, idx);
      }

      if (post_candidate_idx != UINT8_MAX) {
        break;
      }
    }

    IMetadata* non_bss_hal_meta_in = nullptr;
    auto const& candidiate_idx = (pre_candidate_idx != UINT8_MAX) ?
        pre_candidate_idx : post_candidate_idx;
    if (candidiate_idx < v_bss_drop_in.size()) {
      non_bss_hal_meta_in = v_bss_drop_in.at(candidiate_idx).hal_meta_in;
    }
    ainrLogD("AWB2.0: golden idx:%d non-golden idx:%d",
        golden_SE_idx_, candidiate_idx);

    // GetMultiWB_Remap_Out
    auto extract_ae_info = [&](
        int32_t& dst_iso, int32_t& dst_shutter, const IMetadata* meta) {
      IMetadata::Memory memory;
      if (IMetadata::getEntry<IMetadata::Memory>(
          meta, MTK_3A_AE_PERFRAME_RESULT, memory)) {
        if (memory.size() != sizeof(mtk_hal3a_ae_info)) {
          ainrLogF("ae_info size mismatch memory/struct(%zu, %zu)",
              memory.size(), sizeof(mtk_hal3a_ae_info));
        }
        auto ae_info =
            reinterpret_cast<const mtk_hal3a_ae_info*>(memory.array());
        dst_iso = ae_info->ae_iso;
        dst_shutter = ae_info->ae_exposure_time;
      } else {
        ainrLogW("can not get MTK_3A_AE_PERFRAME_RESULT!!!");
      }
    };

    // prepare multiwb_remap_in_t
    multiwb_remap_in_t multiwb_remap_in;
    multiwb_remap_in.hdr_en = 1;
    multiwb_remap_in.sensor_idx = cfg_.sensor_id;
    multiwb_remap_in.bit_depth = 16;

    if (bss_hal_meta_in && non_bss_hal_meta_in) {
      extract_ae_info(
          multiwb_remap_in.se_iso, multiwb_remap_in.se_shutter,
          bss_hal_meta_in);
      extract_ae_info(
          multiwb_remap_in.ne_iso, multiwb_remap_in.ne_shutter,
          non_bss_hal_meta_in);
    }
    awb_gain_t bss_awbgain = {
      .i4R = static_cast<int32_t>(awb_setting.gain_r),
      .i4G = static_cast<int32_t>(awb_setting.gain_g),
      .i4B = static_cast<int32_t>(awb_setting.gain_b),
    };
    multiwb_remap_in.bss_awbgain = bss_awbgain;
    for (size_t i = 0;
        i < (sizeof(multiwb_remap_in.bss_debug_info) /
            sizeof(multiwb_remap_in.bss_debug_info[0])); ++i) {
      multiwb_remap_in.bss_debug_info[i] =
          static_cast<int32_t>(awb_setting.debug_info[i]);
    }

    IMetadata exif_meta;
    IMetadata::Memory aaa_exif_mem;
    AAA_DEBUG_INFO2_T* aaa_exif = nullptr;
    if (!IMetadata::getEntry<IMetadata>(
         bss_hal_meta_in, MTK_3A_EXIF_METADATA, exif_meta)) {
      ainrLogE("No MTK_3A_EXIF_METADATA in bss_hal_meta_in");
    } else if (!IMetadata::getEntry<IMetadata::Memory>(
        &exif_meta, MTK_3A_EXIF_DBGINFO_ISP_DATA, aaa_exif_mem)) {
      ainrLogE("No MTK_3A_EXIF_DBGINFO_ISP_DATA in MTK_3A_EXIF_METADATA");
    } else if (aaa_exif_mem.size() != sizeof(AAA_DEBUG_INFO2_T)) {
      ainrLogE("aaa_exif_mem size mismatch memory/struct(%zu, %zu)",
          aaa_exif_mem.size(), sizeof(AAA_DEBUG_INFO2_T));
    } else {
      aaa_exif = reinterpret_cast<AAA_DEBUG_INFO2_T*>(
          aaa_exif_mem.editArray());
      multiwb_remap_in.p_dbg_info = &(aaa_exif->rAWBDebugInfo);
    }

    multiwb_remap_out_t multiwb_remap_out{};
    AwbMgrAdapt::GetMultiWB_Remap_Out(&multiwb_remap_in, &multiwb_remap_out);

    // get multiwb_remap_out_t
    awb_setting.gain_r = multiwb_remap_out.awbgain.i4R;
    awb_setting.gain_g = multiwb_remap_out.awbgain.i4G;
    awb_setting.gain_b = multiwb_remap_out.awbgain.i4B;
    memcpy(&awb_setting.debug_info, &multiwb_remap_out.debug_info,
        sizeof(awb_setting.debug_info));

    IMetadata::setEntry<IMetadata::Memory>(
        &exif_meta, MTK_3A_EXIF_DBGINFO_ISP_DATA, aaa_exif_mem);
    IMetadata::setEntry<IMetadata>(
        bss_hal_meta_in, MTK_3A_EXIF_METADATA, exif_meta);
  }
  ainrLogD("AWB2.0: direct_reapply:%d gain_r:%u gain_g:%u gain_b:%u",
      direct_reapply, awb_setting.gain_r,
      awb_setting.gain_g, awb_setting.gain_b);

  IMetadata::Memory awb_buffer;
  int awb_size = static_cast<int>(sizeof(mtk::isphal::UserSettingAwb));
  awb_buffer.resize(awb_size);
  if (awb_buffer.editArray()) {
    memcpy(reinterpret_cast<void*>(awb_buffer.editArray()),
        &(awb_setting), awb_size);
    IMetadata::setEntry<IMetadata::Memory>(
        v_bss_drop_in.at(golden_SE_idx_).hal_meta_in,
        MTK_ISP_AWB_GAIN, awb_buffer);
  }
}

void
AiShutter2Selector::
convertToAlgoInput_2(
    mtk::aimub::imgsel::Input2& selector_algo_in_2,
    const std::vector<BSSDropIn>& v_bss_drop_in) {
  // prepare sensor
  selector_algo_in_2.sensor = decideSensorType();

  // prepare frames
  IMetadata* bss_hal_meta_in = nullptr;
  for (auto const& bss_drop_in : v_bss_drop_in) {
    auto const& dynamic_meta = bss_drop_in.dynamic_meta_in;
    auto const& hal_meta = bss_drop_in.hal_meta_in;

    auto const& req_setting = v_req_setting_.at(bss_drop_in.idx);

    selector_algo_in_2.frames.emplace_back();
    auto& frame = selector_algo_in_2.frames.back();
    extractFrameIn(
        frame, dynamic_meta, hal_meta,
        bss_drop_in.idx, req_setting.exp_level);

    MBOOL is_golden = 0;
    IMetadata::getEntry<MBOOL>(
        hal_meta, MTK_FEATURE_BSS_ISGOLDEN, is_golden);
    if (is_golden) {
      bss_hal_meta_in = hal_meta;
    }
  }

  // prepare tone
  selector_algo_in_2.tone = algo2Tone(algo_);

  // prepare db
  if (bss_hal_meta_in) {
    selector_algo_in_2.db =
        tuning_provider_->query<isp_aimubselector_Param>(
        bss_hal_meta_in, DB_STAGE).get();
  }

  // prepare NDD
  if (bss_hal_meta_in) {
    eCategory category;
    DumpData dump_data;
    dump_data.mStage = NDD_STAGE;
    dump_data.mSensorId = cfg_.sensor_id;
    CaptureNddProvider::prepareNDDData(
        *bss_hal_meta_in, dump_data, category, ndd_data_);
    selector_algo_in_2.ndd_handle = &ndd_data_;
  }

  dump(selector_algo_in_2);
}

void
AiShutter2Selector::
convertFromAlgoOutput_2(
    const mtk::aimub::imgsel::Output2& selector_algo_out_2) {
  dump(selector_algo_out_2);

  mstm_param_.imgsel_hdr_ratio = selector_algo_out_2.hdr_ratio;

  auto const& frames = selector_algo_out_2.frames;
  for (auto const& frame : frames) {
    auto const& frame_id = frame.frame_id;
    auto const& types = frame.types;

    size_t type_size = types.size();

    auto const& req_setting = v_req_setting_.at(frame_id);

    auto const& history_frame_no = req_setting.history_frame_no;
    if (m_history_frame_info_.count(history_frame_no)) {
      auto const& history_frame_info =
          m_history_frame_info_.at(history_frame_no);
      auto const& m_exp_to_idx = history_frame_info.m_exp_to_idx;

      if (type_size > m_exp_to_idx.size()) {
        ainrLogF("type_size(%zu) > m_exp_to_idx(%zu), not expected!!!",
            type_size, m_exp_to_idx.size());
      }

      for (auto const& type : types) {
        auto const& idx = m_exp_to_idx.at(imageType2ExpLevel(type));
        v_process_frame_idx_.emplace_back(idx);
      }
    } else {
      ainrLogW("no history_frame_info for frame_id:%d", frame_id);

      v_process_frame_idx_.emplace_back(frame_id);
    }
  }

  process_frame_cnt_ = v_process_frame_idx_.size();

  {
    // dump
    std::ostringstream oss;
    oss << "process_frame_cnt_("
        << static_cast<int32_t>(process_frame_cnt_)
        << ") v_process_frame_idx_( ";
    for (auto const& process_frame_idx : v_process_frame_idx_) {
      oss << static_cast<int32_t>(process_frame_idx) << ' ';
    }
    oss << ')';
    ainrLogD("%s", oss.str().c_str());
  }

  if (process_frame_cnt_ != getZsdBufferMaxNum()) {
    ainrLogF("The output from MTKIMGSEL is not expected!!!");
  }
}

mtk::aimub::imgsel::Tone
AiShutter2Selector::
algo2Tone(const MUINT32& algo) {
  Tone tone = Tone::NONE;
  if (algo & ICore::Algo::kMSTM) {
    tone = Tone::MSTM;
  }
  return tone;
}

/******************************************************************************
 * For MTKIMGSEL phase_1 & phase2
 ******************************************************************************/
mtk::aimub::imgsel::SensorType
AiShutter2Selector::
decideSensorType() {
  SensorType sensor_type = SensorType::NORMAL;
  switch (cfg_.valid_exp_num) {
    case MTK_STAGGER_VALID_EXPOSURE_2:
      sensor_type = SensorType::STAGGER2;
      break;
    case MTK_STAGGER_VALID_EXPOSURE_1:
      sensor_type = SensorType::STAGGER2_ISO_RCFG;  // STAGGER3_ISO_RCFG
      break;
    case MTK_STAGGER_VALID_EXPOSURE_3:
      sensor_type = SensorType::STAGGER3;
      break;
    default:
      break;
  }
  return sensor_type;
}

void
AiShutter2Selector::
extractFrameIn(
    FrameIn& frame_in,
    const IMetadata* app_meta,
    const IMetadata* hal_meta,
    const MUINT32& frame_no,
    const MINT32& exp_level) {
  // set frame_id
  frame_in.frame_id = frame_no;

  // set bss score
  if (exp_level != MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE) {
    if (exp_level == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL
        && frame_no == golden_NE_idx_)
      frame_in.score = 1;
    if (exp_level == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT
        && frame_no == golden_SE_idx_)
      frame_in.score = 1;
  } else {
    frame_in.score = 0;
  }

  // set is_zsd
  frame_in.is_zsd = (frame_no == zsd_frame_no_);

  // set per frame ae info (app meta)
  if (IMetadata::getEntry<MUINT8>(
      app_meta, MTK_CONTROL_AE_STATE, frame_in.ae_state)) {
  } else {
    ainrLogW("can not get MTK_CONTROL_AE_STATE!!!");
  }
  if (!IMetadata::getEntry<MUINT8>(
      app_meta, MTK_CONTROL_AF_STATE, frame_in.af_state)) {
    ainrLogW("can not get MTK_CONTROL_AF_STATE!!!");
  }
  if (!IMetadata::getEntry<MUINT8>(
      app_meta, MTK_CONTROL_AWB_STATE, frame_in.awb_state)) {
    ainrLogW("can not get MTK_CONTROL_AWB_STATE!!!");
  }
  if (!IMetadata::getEntry<MUINT8>(
      app_meta, MTK_LENS_STATE, frame_in.lens_state)) {
    ainrLogW("can not get MTK_LENS_STATE!!!");
  }

  // set per frame ae info (hal meta)
  int32_t ae_soft_stable = 0;
  if (!IMetadata::getEntry<MINT32>(
      hal_meta, MTK_3A_AE_ZSL_STABLE, ae_soft_stable)) {
    ainrLogW("can not get MTK_3A_AE_ZSL_STABLE!!!");
  }
  frame_in.is_ae_soft_stable = (ae_soft_stable == 1) ? true : false;

  IMetadata::Memory memory;
  if (!IMetadata::getEntry<IMetadata::Memory>(
      hal_meta, MTK_3A_AE_PERFRAME_RESULT, memory)) {
    ainrLogW("can not get MTK_3A_AE_PERFRAME_RESULT!!!");
    return;
  }
  if (memory.size() != sizeof(mtk_hal3a_ae_info)) {
    ainrLogF("mtk_hal3a_ae_info size mismatch memory/struct(%zu, %zu)",
        memory.size(), sizeof(mtk_hal3a_ae_info));
    return;
  }
  auto ae_info = reinterpret_cast<const mtk_hal3a_ae_info*>(memory.array());
  frame_in.bv = ae_info->ae_bv_x10;
  frame_in.hdr_ratio = ae_info->full_ratio;
  frame_in.is_with_motion = ae_info->ai_shutter_exist_motion;
  frame_in.is_zsl_suggested = ae_info->is_zsl_suggestion;
  frame_in.is_hdr = ae_info->is_auto_det_hdr;

  // set per exposure ae info
  extractIMGSELAEInfo(frame_in, exp_level, hal_meta, ae_info);
}

void
AiShutter2Selector::
extractIMGSELAEInfo(
    FrameIn& frame_in,
    const MINT32& exp_level,
    const IMetadata* hal_meta,
    const mtk::hal3a::mtk_hal3a_ae_info* ae_info) {
  if (ae_info) {
    auto const& exp_setting_table = ae_info->ae_exp_table.table;
    auto const table_size =
        sizeof(exp_setting_table)/sizeof(mtk_ae_exposure_setting);
    for (int i = 0; i < table_size; ++i) {
      auto const& exp_setting = exp_setting_table[i];

      if (exp_setting.mode != 0) {
        auto type = extractImageType(i, hal_meta);
        if ((exp_level != MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE)
            && (expLevel2ImageType(exp_level) != type))
          continue;

        frame_in.infos.emplace_back();
        auto& info = frame_in.infos.back();
        info.type = type;
        info.exposure_time = exp_setting.exposure_ns;
        info.sensor_gain = exp_setting.afe_gain;
        info.digital_gain =  exp_setting.isp_gain;
        info.iso = exp_setting.iso;
      }
    }
  }
}

void
AiShutter2Selector::
extractMSTMParam(
    const IMetadata* meta) {
  IMetadata::Memory memory;
  if (IMetadata::getEntry<IMetadata::Memory>(
      meta, MTK_3A_AE_PERFRAME_RESULT, memory)) {
    if (memory.size() != sizeof(mtk_hal3a_ae_info)) {
      ainrLogF("ae_info size mismatch memory/struct(%zu, %zu)",
          memory.size(), sizeof(mtk_hal3a_ae_info));
    }
    auto ae_info =
        reinterpret_cast<const mtk_hal3a_ae_info*>(memory.array());

    mstm_param_.bv = ae_info->ae_bv_x10;
    mstm_param_.ae_comp = ae_info->ae_ev_comp_x1000;

    auto const& exp_setting_table = ae_info->ae_exp_table.table;
    auto const table_size =
        sizeof(exp_setting_table)/sizeof(mtk_ae_exposure_setting);
    for (int i = 0;
        i < table_size; ++i) {
      auto const& exp_setting = exp_setting_table[i];
      if (exp_setting.mode != 0 && i == mtk::hal3a::kExpModeNE) {
        mstm_param_.iso_ne = exp_setting.iso;
        mstm_param_.iso_se = exp_setting.iso;
      }

      if (exp_setting.mode != 0 && i == mtk::hal3a::kExpModeSE) {
        mstm_param_.iso_se = exp_setting.iso;
      }
    }
  } else {
    ainrLogW("can not get MTK_3A_AE_PERFRAME_RESULT!!!");
  }
}

mtk::aimub::imgsel::ImageType
AiShutter2Selector::
extractImageType(
    const int32_t& exp_mode,
    const IMetadata* meta) {
  ImageType image_type = ImageType::UNDEFINED;
  if (cfg_.valid_exp_num == MTK_STAGGER_VALID_EXPOSURE_2) {
    switch (exp_mode) {
      case mtk::hal3a::kExpModeLE:
        image_type = ImageType::LE;
        break;
      case mtk::hal3a::kExpModeNE:
        image_type = ImageType::NE;
        break;
      case mtk::hal3a::kExpModeME:
        image_type = ImageType::ME;
        break;
      case mtk::hal3a::kExpModeSE:
        image_type = ImageType::SE;
        break;
      case mtk::hal3a::kExpModeSSE:
      default:
        break;
    }
  } else {
    MINT32 exp_level = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL;
    IMetadata::getEntry<MINT32>(
        meta, MTK_3A_FEATURE_AE_EXPOSURE_LEVEL, exp_level);
    image_type = expLevel2ImageType(exp_level);
  }
  return image_type;
}

mtk::aimub::imgsel::ImageType
AiShutter2Selector::
expLevel2ImageType(const MINT32& exp_level) {
  ImageType image_type = ImageType::UNDEFINED;
  switch (exp_level) {
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_DUMMY:
      image_type = ImageType::DE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT:
      image_type = ImageType::SE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_MEDIUM:
      image_type = ImageType::ME;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL:
      image_type = ImageType::NE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_LONG:
      image_type = ImageType::LE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT_SHORT:
    default:
      break;
  }
  return image_type;
}

MINT32
AiShutter2Selector::
imageType2ExpLevel(const ImageType& image_type) {
  MINT32 exp_level = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE;
  switch (image_type) {
    case ImageType::NE:
      exp_level = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL;
      break;
    case ImageType::SE:
      exp_level = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT;
      break;
    case ImageType::ME:
      exp_level = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_MEDIUM;
      break;
    case ImageType::LE:
      exp_level = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_LONG;
      break;
    case ImageType::DE:
      exp_level = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_DUMMY;
      break;
    default:
      break;
  }

  return exp_level;
}

MINT32
AiShutter2Selector::
expLevel2BlobType(const MINT32& exp_level) {
  MINT32 blob_type = MTK_HDR_IMGO_NONE;
  switch (exp_level) {
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_DUMMY:
      blob_type = MTK_HDR_IMGO_SE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT_SHORT:
      blob_type = MTK_HDR_IMGO_SE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT:
      blob_type = MTK_HDR_IMGO_SE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_MEDIUM:
      blob_type = MTK_HDR_IMGO_NE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL:
      blob_type = MTK_HDR_IMGO_NE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_LONG:
      blob_type = MTK_HDR_IMGO_NE;
      break;
    default:
      break;
  }
  return blob_type;
}

/******************************************************************************
 *  For ISelector
 ******************************************************************************/
const char*
AiShutter2Selector::
getName() const {
  return LOG_TAG;
}

AiShutter2Selector::SelectOutputParams
AiShutter2Selector::
select(SelectInputParams const& in) {
  CAM_ULOGM_TAGLIFE("AIMUB select");

  auto const& zsl_request = in.zslRequest;
  ainrLogD("reqNo(%d) durationMs(%ld) zsdTimestampNs(%ld) select +",
      zsl_request.requestNo, zsl_request.durationMs,
      zsl_request.zsdTimestampNs);

  auto const& zsl_request_frames = zsl_request.frames;
  auto const& pre_collect_frames = zsl_request.curPreCollects;
  auto const& history_frames = in.curFrames.historyFrames;
  auto const& inflight_frames = in.curFrames.inflightFrames;
  auto request_cnt = zsl_request_frames.size();
  auto history_cnt = history_frames.size();
  auto inflight_cnt = inflight_frames.size();
  ainrLogD("request_cnt(%zu) history_cnt(%zu) inflight_cnt(%zu)",
          request_cnt, history_cnt, inflight_cnt);

  if (need_repick_) {
    IMetadata* log_meta = nullptr;
    if (zsl_request_frames.size() > 0) {
      log_meta = &(zsl_request_frames.begin()
          ->second.pInHalMetas->at(cfg_.sensor_id));
    }

    mtk::aimub::imgsel::RepickInput repick_input;
    convertToRepickInput(
        repick_input, zsl_request.durationMs, history_frames, log_meta);

    mtk::aimub::imgsel::RepickOutput repick_output;
    auto ret = mtk::aimub::imgsel::repick(
        repick_input, &repick_output, &selector_algo_storage_);
    if (!ret) {
      ainrLogF("mtk::aimub::imgsel::repick process failed!!!");
    }

    convertFromRepickOutput(repick_output, log_meta);

    if (repick_input.is_last_repick && need_repick_) {
      ainrLogF("It should be the last repick while still need to repick!!!");
    }

    updateRepickInfo(history_frames);
  }

  collectHistoryFrame(history_frames);

  SelectOutputParams out;
  generateOut_select(
      out, zsl_request_frames, history_frames, pre_collect_frames);

  ainrLogD("reqNo(%d) select -", zsl_request.requestNo);

  return out;
}

void
AiShutter2Selector::
setZSD(
    const std::map<uint32_t, HistoryFrame>& history_frames) {
  auto const zsd_timestamp_ns =
      ::systemTime(SYSTEM_TIME_BOOTTIME) - zsl_time_diff_ms_ * 1e6;

  int64_t pre_diff = -1;
  for (auto const& it : history_frames) {
    auto const& history_frame_no = it.first;
    auto const& history_frame = it.second;
    auto diff = std::abs(history_frame.sensorTimestampNs - zsd_timestamp_ns);
    if (pre_diff < 0 || diff < pre_diff) {
      pre_diff = diff;
      zsd_frame_no_ = history_frame_no;
    }
  }
  ainrLogD("zsd_frame_no_:%d", zsd_frame_no_);
}

void
AiShutter2Selector::
convertToRepickInput(
    mtk::aimub::imgsel::RepickInput& repick_input,
    const int64_t& duration_ms,
    const std::map<uint32_t, HistoryFrame>& history_frames,
    IMetadata* log_meta) {
  // prepare passed_time_in_ms
  repick_input.passed_time_in_ms = duration_ms;

  // prepare is_last_repick
  repick_input.is_last_repick = false;
  if (last_repick_hf_no_ == UINT32_MAX) {
    repick_input.is_last_repick = true;
  } else if ((duration_ms) >= NSCam::ZslPolicy::kTimeoutMs) {
    repick_input.is_last_repick = true;
  } else {
    for (auto const& [history_frame_no, _] : history_frames) {
      if (history_frame_no >= last_repick_hf_no_) {
        repick_input.is_last_repick = true;
        break;
      }
    }
  }

  // prepare db
  repick_input.db =
      tuning_provider_->query<isp_aimubselector_Param>(
      DB_FEATURE, DB_STAGE).get();

  // prepare frames
  for (auto const& [history_frame_no, history_frame] : history_frames) {
    if (!is_valid_history_frame(
        history_frame, history_frame_no, cfg_.sensor_id)) {
      continue;
    }

    if (history_frame_no > last_repick_hf_no_)
      continue;

    auto app_stream_id = eSTREAMID_META_APP_DYNAMIC_BEGIN
        + static_cast<StreamId_T>(cfg_.sensor_id);
    auto const& app_metas = history_frame.appMetas;
    auto it_app_meta = app_metas.find(app_stream_id);

    auto hal_stream_id = eSTREAMID_META_PIPE_DYNAMIC_BEGIN
        + static_cast<StreamId_T>(cfg_.sensor_id);
    auto const& hal_metas = history_frame.halMetas;
    auto it_hal_meta = hal_metas.find(hal_stream_id);

    if (it_app_meta != app_metas.end()
        && it_hal_meta != hal_metas.end()) {
      auto const& app_meta = it_app_meta->second;
      auto const& hal_meta = it_hal_meta->second;

      repick_input.frames.emplace_back();
      auto& frame = repick_input.frames.back();
      extractFrameIn(frame, app_meta, hal_meta, history_frame_no);
    } else {
      ainrLogW(
          "no app_stream_id:%ld or hal_stream_id:%ld "
          "for history_frame_no:%d",
          app_stream_id, hal_stream_id, history_frame_no);
    }
  }

  dump(repick_input, cfg_.sensor_id, log_meta);
}

void
AiShutter2Selector::
updateRepickInfo(
    const std::map<uint32_t, HistoryFrame>& history_frames) {
  if (!need_repick_) {
    s_old_backup_repick_hf_no_ = std::move(s_backup_repick_hf_no_);
  } else {
    uint8_t repick_cnt = 0;
    std::set<uint32_t> selected_history_frame_no;
    for (auto const& req_setting : v_req_setting_) {
      if (req_setting.pre_collect_frame_no == UINT8_MAX) {
        if (req_setting.history_frame_no != UINT32_MAX) {
          selected_history_frame_no.insert(req_setting.history_frame_no);
        } else {
          ++repick_cnt;
        }
      }
    }

    // update s_backup_repick_hf_no_ && s_old_backup_repick_hf_no_
    s_old_backup_repick_hf_no_ = std::move(s_backup_repick_hf_no_);
    s_backup_repick_hf_no_.clear();
    for (auto rit = history_frames.rbegin();
        rit != history_frames.rend(); ++rit) {
      if (rit->first > last_repick_hf_no_)
        continue;

      if (selected_history_frame_no.count(rit->first))
        continue;

      if (s_backup_repick_hf_no_.size() == repick_cnt)
        break;

      if (s_old_backup_repick_hf_no_.count(rit->first))
        s_old_backup_repick_hf_no_.erase(rit->first);

      s_backup_repick_hf_no_.insert(rit->first);
    }

    // check repick_cnt vs s_backup_repick_hf_no_
    if (repick_cnt > s_backup_repick_hf_no_.size()) {
      ainrLogF("no enough history frame for repick, "
          "repick_cnt:%d s_backup_repick_hf_no_:%lu!!!",
          repick_cnt, s_backup_repick_hf_no_.size());
      return;
    }
  }

  {
    std::ostringstream oss;
    oss << "s_old_backup_repick_hf_no_:";
    for (auto const& frame_no : s_old_backup_repick_hf_no_) {
      oss << static_cast<int32_t>(frame_no) << ' ';
    }

    oss << " s_backup_repick_hf_no_:";
    for (auto const& frame_no : s_backup_repick_hf_no_) {
      oss << static_cast<int32_t>(frame_no) << ' ';
    }
    ainrLogD("%s", oss.str().c_str());
  }
}

void
AiShutter2Selector::
convertFromRepickOutput(
    mtk::aimub::imgsel::RepickOutput& repick_output,
    IMetadata* log_meta) {
  dump(repick_output, cfg_.sensor_id, log_meta);

  bool is_forced_nonzsl = false;
  if (repick_output.is_forced_nonzsl) {
    // set algo_
    algo_ |= ICore::Algo::kAbnormal;

    auto zsl_frame_cnt = frame_cnt_ - pre_collect_frame_cnt_;
    if (zsl_frame_cnt > repick_output.previews.size()) {
      is_forced_nonzsl = true;
    }
  }

  bool need_repick = false;
  if (is_forced_nonzsl) {
    // TODO(MTK): consider 2DOL cases
    // reset v_req_setting_
    for (int idx = 0; idx < v_req_setting_.size(); ++idx) {
      auto& req_setting = v_req_setting_.at(idx);

      if (idx < pre_collect_frame_cnt_) {
        req_setting.history_frame_no = UINT32_MAX;
        req_setting.pre_collect_frame_no = idx;
      } else {
        req_setting.pre_collect_frame_no = UINT8_MAX;
        req_setting.is_forced_nonzsl = true;
      }
    }
  } else {
    std::queue<uint32_t> q_repick_frame_no;
    auto const& frames = repick_output.previews;
    for (auto const& frame : frames) {
      q_repick_frame_no.push(frame.frame_id);
    }

    for (auto& req_setting : v_req_setting_) {
      if (req_setting.history_frame_no == UINT32_MAX
          && req_setting.pre_collect_frame_no == UINT8_MAX) {
        if (!q_repick_frame_no.empty()) {
          auto repick_frame_no = q_repick_frame_no.front();
          req_setting.history_frame_no = repick_frame_no;
          q_repick_frame_no.pop();
        } else {
          need_repick = true;
        }
      }
    }
  }

  dumpReqSetting();

  need_repick_ = need_repick;
  ainrLogD("need_repick_:%d", need_repick_);
}

void
AiShutter2Selector::
collectHistoryFrame(
    const std::map<uint32_t, HistoryFrame>& history_frames) {
  for (auto const& it_frame : history_frames) {
    auto const& history_frame_no = it_frame.first;
    auto const& history_frame = it_frame.second;

    auto stream_id = eSTREAMID_META_PIPE_DYNAMIC_BEGIN
        + static_cast<StreamId_T>(cfg_.sensor_id);
    auto const& hal_metas = history_frame.halMetas;
    auto it_meta = hal_metas.find(stream_id);
    if (it_meta != hal_metas.end()) {
      auto const& meta = it_meta->second;

      MINT64 feature_combination = 0;
      if ((IMetadata::getEntry<MINT64>(
              meta, MTK_FEATURE_CAPTURE, feature_combination) ||
          IMetadata::getEntry<MINT64>(
              meta, MTK_FEATURE_CAPTURE_PHYSICAL, feature_combination))
          && (feature_combination & cfg_.feature)) {
        if (!s_collect_history_frame_no_.count(history_frame_no)) {
          updateReqSetting(collected_cnt_, history_frame_no);

          ++collected_cnt_;
          s_collect_history_frame_no_.insert(history_frame_no);

          ainrLogI("found pre_collect!!! "
              "history_frame_no:%d collected_cnt_:%d",
              history_frame_no, collected_cnt_);

          dumpReqSetting();
        }
      }
    } else {
      ainrLogW("no stream_id:%ld for history_frame_no:%d",
          stream_id, history_frame_no);
    }
  }
}

void
AiShutter2Selector::
generateOut_select(
    SelectOutputParams& out,
    const std::map<int32_t, ZslFrameInfo>& zsl_request_frames,
    const std::map<uint32_t, HistoryFrame>& history_frames,
    const std::map<uint32_t, PreCollectSelectInfo>& pre_collect_frames) {
  // generate select
  for (auto const& it : zsl_request_frames) {
    auto const& zsl_frame_idx = it.first;
    auto const& zsl_request_frame = it.second;
    auto app_meta = zsl_request_frame.pInAppMeta;
    auto hal_meta = &(zsl_request_frame.pInHalMetas->at(cfg_.sensor_id));

    MINT32 req_index = -1;
    if (!cfg_.is_isphidl) {
      if (!IMetadata::getEntry<MINT32>(
          hal_meta, MTK_HAL_REQUEST_INDEX, req_index)) {
        ainrLogF("can not get MTK_HAL_REQUEST_INDEX");
      }
    } else {
      if (!IMetadata::getEntry<MINT32>(
          app_meta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX, req_index)) {
        ainrLogF("can not get MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX");
      }

      // FIFO protection
      if (pending_cnt_ + req_index != v_req_setting_.size()) {
        break;
      }
    }

    auto const& req_setting = v_req_setting_.at(req_index);
    auto const& history_frame_no = req_setting.history_frame_no;

    if (req_setting.is_forced_nonzsl) {
      // TODO(MTK): consider 2DOL cases
      ZslFrameResult zsl_frame_result;
      zsl_frame_result.frameNo = UINT32_MAX;
      zsl_frame_result.clone = false;

      IMetadata::setEntry<MINT32>(
          hal_meta, MTK_FEATURE_VALID_IMAGE_INDEX, 0);

      if (cfg_.is_isphidl) {
        packPack(hal_meta, req_setting);
      }

      out.selected.emplace(zsl_frame_idx, zsl_frame_result);
      --pending_cnt_;
    } else if (history_frame_no != UINT32_MAX) {
      extractHistoryFrameInfo(
          history_frame_no, history_frames, req_index, req_setting);

      // generate out
      ZslFrameResult zsl_frame_result;
      zsl_frame_result.frameNo = history_frame_no;
      zsl_frame_result.clone = req_setting.is_clone;
      setBufferIndex(
          hal_meta,
          req_setting.blob_type,
          m_history_frame_info_.at(history_frame_no));

      if (cfg_.is_isphidl) {
        packPack(hal_meta, req_setting);
      }

      out.selected.emplace(zsl_frame_idx, zsl_frame_result);
      --pending_cnt_;
    } else {
      break;
    }
  }

  // generate operations
  for (auto const& req_setting : v_req_setting_) {
    if (req_setting.history_frame_no != UINT32_MAX &&
        history_frames.count(req_setting.history_frame_no)) {
      out.operations.emplace(req_setting.history_frame_no, OpT::lock);
    }
  }

  if (pending_cnt_ > 0) {
    for (auto const& frame_no : s_backup_repick_hf_no_) {
      out.operations.emplace(frame_no, OpT::lock);
    }
  }

  for (auto const& frame_no : s_old_backup_repick_hf_no_) {
    out.operations.emplace(frame_no, OpT::unlock);
  }

  dump(out);
}

void
AiShutter2Selector::
updateReqSetting(
    const MUINT8& collected_cnt,
    const MUINT32& history_frame_no) {
  for (auto& req_setting : v_req_setting_) {
    if (req_setting.pre_collect_frame_no == collected_cnt) {
      req_setting.history_frame_no = history_frame_no;
    }
  }
}

void
AiShutter2Selector::
extractHistoryFrameInfo(
    const uint32_t& history_frame_no,
    const std::map<uint32_t, HistoryFrame>& history_frames,
    const int32_t& req_index,
    const ReqSetting& req_setting) {
  if (!m_history_frame_info_.count(history_frame_no)) {
    auto it_frame = history_frames.find(history_frame_no);
    if (it_frame != history_frames.end()) {
      auto const& history_frame = it_frame->second;

      HistoryFrameInfo history_frame_info;

      // set is_zsd
      if (history_frame_no == zsd_frame_no_) {
        history_frame_info.is_zsd = true;
      }

      // set NE_idx/ME_idx/SE_idx
      auto stream_id = eSTREAMID_META_PIPE_DYNAMIC_BEGIN
          + static_cast<StreamId_T>(cfg_.sensor_id);
      auto const& hal_metas = history_frame.halMetas;
      auto it_meta = hal_metas.find(stream_id);
      if (it_meta != hal_metas.end()) {
        auto const& meta = it_meta->second;
        extractBlobOrder(history_frame_info, meta);
      } else {
        ainrLogW("no stream_id:%ld  for history_frame_no:%d",
            stream_id, history_frame_no);
      }

      m_history_frame_info_.emplace(
          history_frame_no, std::move(history_frame_info));
    }
  }

  if (m_history_frame_info_.count(history_frame_no)) {
    m_history_frame_info_.at(history_frame_no)
        .m_exp_to_idx.emplace(req_setting.exp_level, req_index);
  }

  if ((req_index+1) == v_req_setting_.size()) {
    dumpHistoryFrameInfo();
  }
}

void
AiShutter2Selector::
dumpHistoryFrameInfo() const {
  for (auto const& it : m_history_frame_info_) {
    auto const& history_frame_no = it.first;
    auto const& history_frame_info = it.second;
    std::ostringstream oss;
    oss << "[HistoryFrameInfo] history_frame_no("
        << history_frame_no
        << ") is_zsd("
        << history_frame_info.is_zsd
        << ") NEIdx/MEIdx/SEIdx("
        << static_cast<int32_t>(history_frame_info.NE_idx) << '/'
        << static_cast<int32_t>(history_frame_info.ME_idx) << '/'
        << static_cast<int32_t>(history_frame_info.SE_idx)
        << ") m_exp_to_idx(exp/idx ";

    auto const& m_exp_to_idx = history_frame_info.m_exp_to_idx;
    for (auto const& item : m_exp_to_idx) {
      oss << item.first << '/' << static_cast<int32_t>(item.second) << ' ';
    }

    oss << ')';

    ainrLogD("%s", oss.str().c_str());
  }
}

void
AiShutter2Selector::
extractBlobOrder(
    HistoryFrameInfo& history_frame_info,
    const IMetadata* meta) {
  IMetadata::IEntry entry = meta->entryFor(MTK_HDR_BLOB_IMGO_ORDER);
  if (!entry.isEmpty()) {
    MUINT8 entrySize = entry.count();
    for (int i = 0; i < entrySize; ++i) {
      auto tmp = entry.itemAt(i, Type2Type<MUINT8>());
      switch (tmp) {
        case MTK_HDR_IMGO_NE:
          history_frame_info.NE_idx = i;
          break;
        case MTK_HDR_IMGO_ME:
          history_frame_info.ME_idx = i;
          break;
        case MTK_HDR_IMGO_SE:
          history_frame_info.SE_idx = i;
          break;
        default:
          break;
      }
    }
  } else {
    ainrLogW("Can not get MTK_HDR_BLOB_IMGO_ORDER!!!");
  }
}

void
AiShutter2Selector::
setBufferIndex(
    IMetadata* meta,
    const MINT8& blob_type,
    const HistoryFrameInfo& history_frame_info) {
  MINT32 buffer_index = 0;
  switch (blob_type) {
    case MTK_HDR_IMGO_NE:
      buffer_index = history_frame_info.NE_idx;
      break;
    case MTK_HDR_IMGO_ME:
      buffer_index = history_frame_info.ME_idx;
      break;
    case MTK_HDR_IMGO_SE:
      buffer_index = history_frame_info.SE_idx;
      break;
    default:
      buffer_index = history_frame_info.NE_idx;
      break;
  }
  IMetadata::setEntry<MINT32>(
      meta, MTK_FEATURE_VALID_IMAGE_INDEX, buffer_index);
}

/******************************************************************************
 * Common
 ******************************************************************************/
bool
AiShutter2Selector::
is_valid_history_frame(
    const HistoryFrame& history_frame,
    const uint32_t& history_frame_no,
    const uint32_t& sensor_id) {
  if (history_frame.locked &&
      !s_backup_repick_hf_no_.count(history_frame_no)) {
    return false;
  }

  // TODO(MTK): FIX ME
  // assume that if IMGO exists then the frame is valid
  auto imgo_stream_id = NSCam::StreamIdUtils::getP1HalStreamId(
      sensor_id, NSCam::camsys::p1dma::FULL_RAW);
  if (!history_frame.streams.halImages.count(imgo_stream_id)) {
    ainrLogW("Not valid history frame (history_frame_no:%d)! "
        "No FULL_RAW for main cam (sensor_id:%d)", history_frame_no, sensor_id);
    return false;
  }

  return true;
}

/******************************************************************************
 *  For ISPHIDL
 ******************************************************************************/
MVOID
AiShutter2Selector::
updateFrameCnt(const MUINT8& frame_cnt) {
  frame_cnt_ = frame_cnt;
}

void
AiShutter2Selector::
packPack(
    IMetadata* meta,
    const ReqSetting& req_setting) {
  Pack pack = {
    .req_setting = req_setting,
    .zsd_frame_no = zsd_frame_no_,
    .algo = algo_,
    .is_offline_awb = is_offline_awb_,
    .mstm_param = mstm_param_,
    .selector_algo_storage = selector_algo_storage_,
  };

  IMetadata::Memory memory;
  memory.resize(sizeof(Pack));
  if (memory.editArray()) {
    ::memcpy(memory.editArray(), &pack, sizeof(Pack));
    IMetadata::setEntry<IMetadata::Memory>(
        meta, MTK_FEATURE_AISHUTTER2_PACK, memory);
  }
}

void
AiShutter2Selector::
unpackPack(
    const std::vector<BSSDropIn>& v_bss_drop_in) {
  for (auto const& bss_drop_in : v_bss_drop_in) {
    auto const& idx = bss_drop_in.idx;
    auto const& meta = bss_drop_in.hal_meta_in;

    IMetadata::Memory memory;
    if (IMetadata::getEntry<IMetadata::Memory>(
        meta, MTK_FEATURE_AISHUTTER2_PACK, memory)) {
      if (memory.size() != sizeof(Pack)) {
        ainrLogF("pack size mismatch memory/struct(%zu/%zu)",
            memory.size(), sizeof(Pack));
      }
      auto pack =
          reinterpret_cast<const Pack*>(memory.array());

      // unpack overall data
      if (!is_unpacked_) {
        v_req_setting_.clear();

        zsd_frame_no_ = pack->zsd_frame_no;
        algo_ = pack->algo;
        mstm_param_ = pack->mstm_param;
        is_offline_awb_ = pack->is_offline_awb;
        selector_algo_storage_ = pack->selector_algo_storage;

        is_unpacked_ = MTRUE;
      }

      // unpack v_req_setting_
      auto const& req_setting = pack->req_setting;
      v_req_setting_.emplace_back(req_setting);

      // reconstruct v_exp_level_
      v_exp_level_.emplace_back(req_setting.exp_level);

      // reconstruct HistoryFrameInfo
      auto it = m_history_frame_info_.find(req_setting.history_frame_no);
      if (it != m_history_frame_info_.end()) {
        auto& history_frame_info = it->second;
        history_frame_info.m_exp_to_idx.emplace(req_setting.exp_level, idx);
      } else {
        HistoryFrameInfo history_frame_info;
        history_frame_info.m_exp_to_idx.emplace(req_setting.exp_level, idx);
        m_history_frame_info_.emplace(
            req_setting.history_frame_no, history_frame_info);
      }
      if (req_setting.history_frame_no == zsd_frame_no_) {
        m_history_frame_info_.at(req_setting.history_frame_no).is_zsd = true;
      }
    }
  }
}

};  // namespace aicapture
};  // namespace NSCam
