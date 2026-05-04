/*
 * Copyright (C) 2021 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#define LOG_TAG "MtkCam/StringProvider"

#include <video/mtk_camera-v4l2-controls.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeMgrDefs.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/StringProvider.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/MetaData.h>

#include <string>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

std::string StringProvider::toString(CtrlId id) {
  switch (id) {
    case V4L2_CID_HBLANK:
      return  "HBLANK";
    case V4L2_CID_VBLANK:
      return  "VBLANK";
    case V4L2_CID_EXPOSURE:
      return  "EXPOSURE";
    case V4L2_CID_MTK_SENSOR_PIXEL_RATE:
      return  "MTK_SENSOR_PIXEL_RATE";
    case V4L2_CID_MTK_ANTI_FLICKER:
      return  "MTK_ANTI_FLICKER";
    case V4L2_CID_MTK_MAX_FPS:
      return  "MTK_MAX_FPS";
    case V4L2_CID_MTK_CAM_PIXEL_RATE:
      return  "MTK_CAM_PIXEL_RATE";
    case V4L2_CID_MTK_STAGGER_INFO:
      return  "MTK_STAGGER_INFO";
    case V4L2_CID_MTK_CAM_FEATURE:
      return  "MTK_CAM_FEATURE";
    case V4L2_CID_MTK_CAM_RESOURCE_PLAN_POLICY:
      return  "MTK_CAM_RESOURCE_PLAN_POLICY";
    case V4L2_CID_MTK_CAM_USED_ENGINE:
      return  "MTK_CAM_USED_ENGINE";
    case V4L2_CID_MTK_CAM_BIN:
      return  "MTK_CAM_BIN";
    case V4L2_CID_MTK_CAM_BIN_LIMIT:
      return  "MTK_CAM_BIN_LIMIT";
    case V4L2_CID_MTK_CAM_BIN_TRY:
      return  "MTK_CAM_BIN_TRY";
    case V4L2_CID_MTK_CAM_USED_ENGINE_LIMIT:
      return  "MTK_CAM_USED_ENGINE_LIMIT";
    case V4L2_CID_MTK_CAM_FRZ:
      return  "MTK_CAM_FRZ";
    case V4L2_CID_MTK_CAM_FRZ_LIMIT:
      return  "MTK_CAM_FRZ_LIMIT";
    case V4L2_CID_MTK_CAM_FRZ_TRY:
      return  "MTK_CAM_FRZ_TRY";
    case V4L2_CID_MTK_CAM_SYNC_ID:
      return  "MTK_CAM_SYNC_ID";
    case V4L2_CID_MTK_CAM_RAW_PATH_SELECT:
      return  "MTK_CAM_RAW_PATH_SELECT";
    case V4L2_CID_TEST_PATTERN:
      return  "TEST_PATTERN";
    case V4L2_CID_MTK_SENINF_S_STREAM:
      return  "MTK_SENINF_S_STREAM";
    case V4L2_CID_MTK_CAM_PDE_INFO:
      return  "MTK_CAM_PDE_INFO";
    case V4L2_CID_SEAMLESS_SCENARIOS:
      return  "SEAMLESS_SCENARIOS";
    case V4L2_CID_MTK_CAM_MSTREAM_EXPOSURE:
      return "MTK_CAM_MSTREAM_EXPOSURE";
    case V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC:
      return "MTK_CAM_RAW_RESOURCE_CALC";
    case V4L2_CID_MTK_CAM_RAW_RESOURCE_UPDATE:
      return "MTK_CAM_RAW_RESOURCE_UPDATE";
    case V4L2_CID_START_SEAMLESS_SWITCH:
      return  "START_SEAMLESS_SWITCH";
    case V4L2_CID_MTK_CAM_HSF_EN:
      return  "MTK_CAM_HSF_EN";
    case V4L2_CID_MTK_CAM_TG_FLASH_CFG:
      return  "MTK_CAM_TG_FLASH_CFG";
    case V4L2_CID_MTK_SENSOR_STATIC_PARAM:
      return "MTK_SENSOR_STATIC_PARAM";
    case V4L2_CID_MTK_SENSOR_TEST_PATTERN_DATA:
      return  "MTK_SENSOR_TEST_PATTERN_DATA";
    case V4L2_CID_MTK_CAM_CAMSYS_HW_MODE:
      return  "MTK_CAM_CAMSYS_HW_MODE";
    case V4L2_CID_MTK_STAGGER_AE_CTRL:
      return  "MTK_STAGGER_AE_CTRL";
    case V4L2_CID_MTK_AWB_GAIN:
      return  "MTK_AWB_GAIN";
    case V4L2_CID_MTK_CAM_FRAME_SYNC:
      return  "MTK_CAM_FRAME_SYNC";
    default:
      LOGW("invalid ctrl id(0x%x)", id);
      return "UNKNOWN_ID";
    }
}

std::string StringProvider::toString(EngineType type) {
  switch (type) {
    case EngineType::RAW:
      return "RAW";
    case EngineType::MRAW:
      return "MRAW";
    case EngineType::CAMSV:
      return "CAMSV";
    case EngineType::CAMSVx2:
      return "CAMSVx2";
    default:
      CAM_ULOGM_ASSERT(false, "invalid engine type(%d)", type);
      return "UNKNOWN_TYPE";
  }
}

std::string StringProvider::toString(NodeId nodeId) {
  static const PipeMgrDefs kDefs;

  switch (nodeId) {
    // stream: raw [2-3] input
    case NODE_ID_RAWI_2:
      return kDefs.rawi_2_suffix;
    case NODE_ID_RAWI_3:
      return kDefs.rawi_3_suffix;

    // stream: raw output
    case NODE_ID_MAIN_STREAM:
      return kDefs.raw_prefix + kDefs.raw_sink_suffix;

    // stream: camsv output
    case NODE_ID_SV_MAIN_STREAM:
      return kDefs.camsv_prefix + kDefs.camsv_sink_suffix;

    // stream: tuing input
    case NODE_ID_META_STATS_CFG:
      return kDefs.tuning_source_suffix;

    // stream: tuing [0-2] output
    case NODE_ID_META_STATS_0:
      return kDefs.tuning_sink_0_suffix;
    case NODE_ID_META_STATS_1:
      return kDefs.tuning_sink_1_suffix;
    case NODE_ID_META_STATS_2:
      return kDefs.tuning_sink_2_suffix;

    // stream: tuing [0-2] output
    case NODE_ID_EXTMETA_STATS_0:
      return kDefs.ext_sink_0_suffix;
    case NODE_ID_EXTMETA_STATS_1:
      return kDefs.ext_sink_1_suffix;
    case NODE_ID_EXTMETA_STATS_2:
      return kDefs.ext_sink_2_suffix;
    // stream: yuv [1-5] output
    case NODE_ID_YUVO_1:
      return kDefs.yuvo_sink_1_suffix;
    case NODE_ID_YUVO_2:
      return kDefs.yuvo_sink_2_suffix;
    case NODE_ID_YUVO_3:
      return kDefs.yuvo_sink_3_suffix;
    case NODE_ID_YUVO_4:
      return kDefs.yuvo_sink_4_suffix;
    case NODE_ID_YUVO_5:
      return kDefs.yuvo_sink_5_suffix;

    // stream: drzs4n [1-3] output
    case NODE_ID_DRZS4NO_1:
      return kDefs.drzs4no_sink_1_suffix;
    case NODE_ID_DRZS4NO_2:
      return kDefs.drzs4no_sink_2_suffix;
    case NODE_ID_DRZS4NO_3:
      return kDefs.drzs4no_sink_3_suffix;

    // stream: rzh1n2t [1-3] output
    case NODE_ID_RZH1N2TO_1:
      return kDefs.rzh1n2to_sink_1_suffix;
    case NODE_ID_RZH1N2TO_2:
      return kDefs.rzh1n2to_sink_2_suffix;
    case NODE_ID_RZH1N2TO_3:
      return kDefs.rzh1n2to_sink_3_suffix;
    // stream: mraw tuing input
    case NODE_ID_MRAW_META_STATS_CFG:
      return kDefs.mraw_tuning_source_suffix;

    // stream: mraw tuing output
    case NODE_ID_MRAW_META_STATS_0:
      return kDefs.mraw_tuning_sink_0_suffix;

    case NODE_ID_SVIMGO_1:
      return kDefs.sv_imgo_sink_1_suffix;
    case NODE_ID_SVIMGO_2:
      return kDefs.sv_imgo_sink_2_suffix;
    default:
      CAM_ULOGM_ASSERT(false, "invalid node id(%d)", nodeId);
      return "UNKNOWN_NODE_ID";
  }
}

std::string StringProvider::toString(PipeStream::EntityId entityId) {
  static const PipeMgrDefs kDefs;

  switch (entityId) {
    case PipeStream::EntityId::RAW_INPUT_2:
      return kDefs.rawi_2_suffix;
    case PipeStream::EntityId::RAW_OUTPUT:
      return kDefs.raw_prefix + kDefs.raw_sink_suffix;
    case PipeStream::EntityId::CAMSV_OUTPUT:
      return kDefs.camsv_prefix + kDefs.camsv_sink_suffix;
    case PipeStream::EntityId::META_INPUT:
      return kDefs.tuning_source_suffix;
    case PipeStream::EntityId::META_OUTPUT_0:
      return kDefs.tuning_sink_0_suffix;
    case PipeStream::EntityId::META_OUTPUT_1:
      return kDefs.tuning_sink_1_suffix;
    case PipeStream::EntityId::META_OUTPUT_2:
      return kDefs.tuning_sink_2_suffix;
    case PipeStream::EntityId::YUV_OUTPUT_1:
      return kDefs.yuvo_sink_1_suffix;
    case PipeStream::EntityId::YUV_OUTPUT_2:
      return kDefs.yuvo_sink_2_suffix;
    case PipeStream::EntityId::YUV_OUTPUT_3:
      return kDefs.yuvo_sink_3_suffix;
    case PipeStream::EntityId::YUV_OUTPUT_4:
      return kDefs.yuvo_sink_4_suffix;
    case PipeStream::EntityId::YUV_OUTPUT_5:
      return kDefs.yuvo_sink_5_suffix;
    case PipeStream::EntityId::DRZS4N_OUTPUT_1:
      return kDefs.drzs4no_sink_1_suffix;
    case PipeStream::EntityId::DRZS4N_OUTPUT_2:
      return kDefs.drzs4no_sink_2_suffix;
    case PipeStream::EntityId::DRZS4N_OUTPUT_3:
      return kDefs.drzs4no_sink_3_suffix;
    case PipeStream::EntityId::RZH1N2T_OUTPUT_1:  // RZH1N2T outpu:
      return kDefs.rzh1n2to_sink_1_suffix;
    case PipeStream::EntityId::RZH1N2T_OUTPUT_2:
      return kDefs.rzh1n2to_sink_2_suffix;
    case PipeStream::EntityId::RZH1N2T_OUTPUT_3:
      return kDefs.rzh1n2to_sink_3_suffix;
    case PipeStream::EntityId::EXTMETA_OUTPUT_0:
      return kDefs.ext_sink_0_suffix;
    case PipeStream::EntityId::EXTMETA_OUTPUT_1:
      return kDefs.ext_sink_1_suffix;
    case PipeStream::EntityId::EXTMETA_OUTPUT_2:
      return kDefs.ext_sink_2_suffix;
    case PipeStream::EntityId::SVIMGO_OUTPUT_1:
      return kDefs.sv_imgo_sink_1_suffix;
    case PipeStream::EntityId::SVIMGO_OUTPUT_2:
      return kDefs.sv_imgo_sink_2_suffix;
    default:
      CAM_ULOGM_ASSERT(false, "invalid entity ID(%d)", entityId);
      return "NODE_ID_UNKNOWN";
  }
}

std::string StringProvider::toString(int32_t changes) {
  std::stringstream debugMsg;

  if ((changes &
       ~(1 << RESULT_ID_RESOURCE_CHANGE |
         1 << RESULT_ID_NODE_FORMAT_CHANGE |
         1 << RESULT_ID_SENSOR_FORMAT_CHANGE)) != 0) {
           debugMsg << "invalid changes(" << changes << ")";
           return debugMsg.str();
  }

  auto hasChange = [changes](TryBuildFeedback feedback) {
    return (changes & (1 << feedback)) == (1 << feedback);
  };

  if (hasChange(RESULT_ID_SENSOR_FORMAT_CHANGE))
    debugMsg << " sensor";
  if (hasChange(RESULT_ID_RESOURCE_CHANGE))
    debugMsg << " resource";
  if (hasChange(RESULT_ID_NODE_FORMAT_CHANGE))
    debugMsg << " node";

  return debugMsg.str();
}

std::string StringProvider::toString(const StreamInfo& streamInfo) {
  std::ostringstream ss;

  ss << "nodeId(" << toString(streamInfo.nodeId) << ") "
     << "size(" << streamInfo.size.w << "x" << streamInfo.size.h << ") "
     << "stride(" << streamInfo.stride << ") "
     << "imageSize(" << streamInfo.sizeImage << ") "
     << "rawFormat(" << streamInfo.rawFormat << ") "
     << "imageFormat(0x" << std::hex  << streamInfo.imageFormat << ")";

  return ss.str();
}

std::string StringProvider::toString(SensorMode mode) {
  switch (mode) {
    case SensorMode::TEST_PATTERN:
      return "TEST_PATTERN";
    case SensorMode::NORMAL:
      return "NORMAL";
    case SensorMode::STAGGER_TEST_PATTERN:
      return "STAGGER_TEST_PATTERN";
    case SensorMode::PDAF_TEST_PATTERN:
      return "PDAF_TEST_PATTERN";
    case SensorMode::EXT_ISP_TEST_PATTERN:
      return "EXT_ISP_TEST_PATTERN";
    case SensorMode::RAW_AND_W_TEST_PATTERN:
      return "RAW_AND_W_TEST_PATTERN";
    default:
      CAM_ULOGM_ASSERT(false, "invalid sensor mode(%d)", mode);
      return "UNKNOWN_SENSOR_MODE";
  }
}

std::string StringProvider::toString(MstreamOrientation orientation) {
  switch (orientation) {
    case MstreamOrientation::MSTREAM_OFF:
      return "OFF";
    case MstreamOrientation::MSTREAM_ORIENT_NE_SE:
      return "NE_SE";
    case MstreamOrientation::MSTREAM_ORIENT_SE_NE:
      return "SE_NE";
    default:
      CAM_ULOGM_ASSERT(false, "invalid mstream orientation(%d)", orientation);
      return "UNKNOWN_MSTREAM_ORIENTATION";
  }
}

std::string StringProvider::toString(HardwareMode mode) {
  switch (mode) {
    case HardwareMode::HARDWARE_MODE_DEFAULT:
      return "DEFAULT";
    case HardwareMode::HARDWARE_MODE_ON_THE_FLY:
      return "ON_THE_FLY";
    case HardwareMode::HARDWARE_MODE_DCIF:
      return "DCIF";
    default:
      CAM_ULOGM_ASSERT(false, "invalid hardware mode(%d)", mode);
      return "UNKNOWN_HARDWARE_MODE";
  }
}

std::string StringProvider::toString(const mtk_sensor_driver_control& setting) {
  std::stringstream ss;

  // exposure part
  ss << "exp_cnt(" << setting.exposure.cnt << ") ";
  if (setting.exposure.cnt > 0) {
    std::string aeExp;
    std::string aeGain;
    ae_exposure_setting_table exposure = setting.exposure;

    for (int exp = 0; exp < AE_EXP_MODE_MAX_T; ++exp) {
      if (exposure.table[exp].mode <= 0) {
        aeExp += "-|";
        aeGain += "-|";
        continue;
      }
      aeExp += std::to_string(exposure.table[exp].exposure_line) + "|";
      aeGain += std::to_string(exposure.table[exp].afe_gain) + "|";
    }
    ss << "exposure(" << aeExp << ") gain(" << aeGain << ") hint_only("
       << setting.hint_only << ") req_id(" << setting.req_id << ") ";
  }

  // others
  ss << "flk(" << setting.flicker_adjustment << ") fps("
     << setting.frame_rate << ") test_ptn(" << setting.test_pattern << ","
     << setting.test_pattern_data.valid << ") "
     << "SensorScenario(" << setting.sensor_scenario << ") extend("
     << setting.extend_frame_length << ") fus_only(" << setting.fus_only << ") "
     << "awbGain(" << setting.awb_gain_valid << ")";

  return ss.str();
}

std::string StringProvider::toString(BufferState state) {
  switch (state) {
    case BufferState::FRAME_DONE_ERROR:
      return "ERROR";
    case BufferState::FRAME_UNDONE:
      return "UNDONE";
    case BufferState::FRAME_DONE_NO_ERROR:
      return "NO_ERROR";
    default:
      CAM_ULOGM_ASSERT(false, "invalid buffer state(%d)",
        NSCam::toLiteral(state));
      return "UNKNOWN_BUFFER_STATE";
  }
}

std::string StringProvider::toString(FrameSyncSwitch fs) {
  if (fs == FrameSyncSwitch::NO_CTRL)
    return "-";

  std::stringstream ss;
  ss << "0x" << std::hex << NSCam::toLiteral(fs);
  std::string val = ss.str();

  if (fs == FrameSyncSwitch::FRAME_SYNC_OFF)
    return "OFF/" + val;

  if (auto v = NSCam::toLiteral(fs); v & 0x1) {
    std::string ret;
    if (v & 0x100)
      ret = "ON_ASYN";
    else
      ret = "ON_NORM";

    if (v & 0x8)
      ret += "_L";
    if (v & 0x10)
      ret += "_S";
    return ret + "/" + val;
  }

  return "UNK_FS/" + val;
}

std::string StringProvider::toString(StopOption option) {
  switch (option) {
    case StopOption::KEEP_LINK_AND_BUF:
      return "KEEP_LINK_AND_BUF";
    case StopOption::KEEP_LINK_ONLY:
      return "KEEP_LINK_ONLY";
    case StopOption::RELEASE_ALL:
      return "RELEASE_ALL";
    default:
      return "UNKNOWN_STOP_OPTION";
  }
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
