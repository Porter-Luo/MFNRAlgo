/*
 * Copyright (C) 2022 MediaTek Inc.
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

#include <video/mtk_camera-v4l2-controls-7sp.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeMgrDefs.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/StringProvider.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/MetaData.h>

#include <string>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

// keep it sync with CIDtoStr defined in common.h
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
    case V4L2_CID_MTK_CAM_SYNC_ID:
      return  "MTK_CAM_SYNC_ID";
    case V4L2_CID_MTK_CAM_RAW_PATH_SELECT:
      return  "MTK_CAM_RAW_PATH_SELECT";
    case V4L2_CID_TEST_PATTERN:
      return  "TEST_PATTERN";
    case V4L2_CID_MTK_SENINF_S_STREAM:
      return  "MTK_SENINF_S_STREAM";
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
    case V4L2_CID_MTK_STAGGER_AE_CTRL:
      return  "MTK_STAGGER_AE_CTRL";
    case V4L2_CID_MTK_AWB_GAIN:
      return  "MTK_AWB_GAIN";
    case V4L2_CID_MTK_CAM_FRAME_SYNC:
      return  "MTK_CAM_FRAME_SYNC";
    case V4L2_CID_MTK_CAM_CAMSYS_HDR_TIMESTAMP:
      return  "MTK_CAM_CAMSYS_HDR_TIMESTAMP";
    case V4L2_CID_FRAME_SYNC:
      return  "FRAME_SYNC";
    case V4L2_CID_FSYNC_ASYNC_MASTER:
      return  "FSYNC_ASYNC_MASTER";
    case V4L2_CID_MTK_CAM_INTERNAL_MEM_CTRL:
      return  "V4L2_CID_MTK_CAM_INTERNAL_MEM_CTRL";
    case V4L2_CID_MTK_SENSOR_RESET:
      return  "V4L2_CID_MTK_SENSOR_RESET";
    case V4L2_CID_MTK_SENSOR_RESET_S_STREAM:
      return  "V4L2_CID_MTK_SENSOR_RESET_S_STREAM";
    case V4L2_CID_GET_CSI2_IRQ_STATUS:
      return  "V4L2_CID_GET_CSI2_IRQ_STATUS ";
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
    // stream: raw [2] input
    case NODE_ID_RAWI_2:
      return kDefs.rawi_2_suffix;

    // stream: raw output
    case NODE_ID_MAIN_STREAM:
      return kDefs.raw_prefix + kDefs.raw_sink_suffix;

    // stream: pure raw output
    case NODE_ID_PURE_RAW:
      return kDefs.raw_prefix + kDefs.pure_raw_sink_suffix;

    // stream: camsv output
    case NODE_ID_SV_MAIN_STREAM:
      return kDefs.camsv_prefix + kDefs.camsv_sink_suffix;
    case NODE_ID_SV_EXT_STREAM:
      return kDefs.camsv_prefix + kDefs.camsv_ext_sink_suffix;

    // stream: tuing input
    case NODE_ID_META_STATS_CFG:
      return kDefs.tuning_source_suffix;

    // stream: tuing [0-1] output
    case NODE_ID_META_STATS_0:
      return kDefs.tuning_sink_0_suffix;
    case NODE_ID_META_STATS_1:
      return kDefs.tuning_sink_1_suffix;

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

    // stream: drzs4n [1,3] output
    case NODE_ID_DRZS4NO_1:
      return kDefs.drzs4no_sink_1_suffix;
    case NODE_ID_DRZS4NO_3:
      return kDefs.drzs4no_sink_3_suffix;

    // stream: drzb2n [1] output
    case NODE_ID_DRZB2NO_1:
      return kDefs.drzb2no_sink_1_suffix;

    // stream: rzh1n2t [1-3] output
    case NODE_ID_RZH1N2TO_1:
      return kDefs.rzh1n2to_sink_1_suffix;
    case NODE_ID_RZH1N2TO_2:
      return kDefs.rzh1n2to_sink_2_suffix;
    case NODE_ID_RZH1N2TO_3:
      return kDefs.rzh1n2to_sink_3_suffix;
    // stream: mraw tuing input
    case NODE_ID_MRAW_META_STATS_CFG:
      return kDefs.mraw_tuning_source;

    // stream: mraw tuing output
    case NODE_ID_MRAW_META_STATS_0:
      return kDefs.mraw_tuning_sink_0;

    case NODE_ID_SVIMGO_1:
      return kDefs.sv_imgo_sink_1_suffix;
    case NODE_ID_SVIMGO_2:
      return kDefs.sv_imgo_sink_2_suffix;

    // stream: image process unit output
    case NODE_ID_IPUO:
      return kDefs.ipuo_sink_suffix;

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
    case PipeStream::EntityId::PURE_RAW_OUTPUT:
      return kDefs.raw_prefix + kDefs.pure_raw_sink_suffix;
    case PipeStream::EntityId::CAMSV_OUTPUT:
      return kDefs.camsv_prefix + kDefs.camsv_sink_suffix;
    case PipeStream::EntityId::META_INPUT:
      return kDefs.tuning_source_suffix;
    case PipeStream::EntityId::META_OUTPUT_0:
      return kDefs.tuning_sink_0_suffix;
    case PipeStream::EntityId::META_OUTPUT_1:
      return kDefs.tuning_sink_1_suffix;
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
    case PipeStream::EntityId::DRZS4N_OUTPUT_3:
      return kDefs.drzs4no_sink_3_suffix;
    case PipeStream::EntityId::DRZB2N_OUTPUT_1:
      return kDefs.drzb2no_sink_1_suffix;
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
    case PipeStream::EntityId::IPU_OUTPUT:
      return kDefs.ipuo_sink_suffix;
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
    std::string aeExpGain;
    ae_exposure_setting_table exposure = setting.exposure;

    for (int exp = 0; exp < AE_EXP_MODE_MAX_T; ++exp) {
      if (exposure.table[exp].mode <= 0) {
        aeExpGain += "-|";
        continue;
      }
      aeExpGain = aeExpGain
                + std::to_string(exposure.table[exp].exposure_line) + "/"
                + std::to_string(exposure.table[exp].afe_gain) + "/"
                + std::to_string(exposure.table[exp].exposure_ns) + "|";
    }
    ss << "exposure/gain/exp_ns(" << aeExpGain;
    ss << ") hint_only(" << (setting.hint_only ? "1" : "0");
    ss << ") req_id(" << setting.req_id << ") ";
  }

  // others
  ss << "flk(" << setting.flicker_adjustment << ") fps("
     << setting.frame_rate << ") test_ptn(" << setting.test_pattern << ","
     << setting.test_pattern_data.valid << "_"
     << setting.test_pattern_data.Channel_R << "/"
     << setting.test_pattern_data.Channel_Gr << "/"
     << setting.test_pattern_data.Channel_Gb << "/"
     << setting.test_pattern_data.Channel_B << ") "
     << "SensorScenario(" << setting.sensor_scenario << ") extend("
     << toString(ExtendAction(setting.extend_frame_length)) << ") awbGain("
     << setting.awb_gain_valid << ") master(" << setting.master_sensor << ")";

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

std::string StringProvider::toString(const mtk_cam_scen& scene) {
  std::stringstream ss;

  ss << "scene(" << toString(scene.id) << ") ";

  switch (scene.id) {
    case mtk_cam_scen_id::MTK_CAM_SCEN_NORMAL:
    case mtk_cam_scen_id::MTK_CAM_SCEN_ODT_NORMAL:
    case mtk_cam_scen_id::MTK_CAM_SCEN_M2M_NORMAL:
    {
      const auto& normal(scene.scen.normal);
      ss << "maxExpNum(" << static_cast<int32_t>(normal.max_exp_num)
         << ") expNum(" << static_cast<int32_t>(normal.exp_num)
         << ") expOrder(" << toString(mtk_cam_exp_order(normal.exp_order));
      if (normal.w_chn_supported > 0 && normal.w_chn_enabled > 0) {
        ss << ") wChnSupport(" << static_cast<int32_t>(normal.w_chn_supported)
           << ") wChnEnable(" << static_cast<int32_t>(normal.w_chn_enabled)
           << ") frmOrder("
           << toString(mtk_cam_frame_order(normal.frame_order));
      }
      ss << ") type(" << toString(mtk_cam_stagger_type(normal.stagger_type))
         << ") ";
    }
    break;
    case mtk_cam_scen_id::MTK_CAM_SCEN_MSTREAM:
    case mtk_cam_scen_id::MTK_CAM_SCEN_ODT_MSTREAM:
    {
      const auto& mstream(scene.scen.mstream);
      ss << "type(" << toString(mtk_cam_mstream_type(mstream.type)) << ") ";
    }
    break;
    case mtk_cam_scen_id::MTK_CAM_SCEN_SMVR:
    {
      const auto& smvr(scene.scen.smvr);
      ss << "subsampleNum(" << static_cast<int32_t>(smvr.subsample_num) << ") "
         << "outputFirstFrameOnly(" <<
          (smvr.output_first_frame_only == 1 ? "true" : "false") << ") ";
    }
    break;
    case mtk_cam_scen_id::MTK_CAM_SCEN_EXT_ISP:
    {
      const auto& extisp(scene.scen.extisp);
      ss << "type(" << extisp.type << ") ";
    }
    break;
    case mtk_cam_scen_id::MTK_CAM_SCEN_TIMESHARE:
    {
      const auto& timeshare(scene.scen.timeshare);
      ss << "group(" << static_cast<int32_t>(timeshare.group) << ") ";
    }
    break;
    default:
      CAM_ULOGM_ASSERT(false, "invalid scene id(%d)", scene.id);
  }

  return ss.str();
}

std::string StringProvider::toString(const DynamicMetaParams& params) {
  std::stringstream ss;

  ss << " Dynamic Meta Data{"
     << "width(" << params.sensor_width
     << ") height(" << params.sensor_height
     << ") bin(" << static_cast<int32_t>(params.bin)
     << ") isRGBW(" << params.isRGBW
     << ") isPD(" << params.isPD
     << ") isCAC(" << params.isCAC
     << ") min_meta_cfg_size(" << params.min_meta_cfg_size
     << ") min_meta0_size(" << params.min_meta0_size
     << ") min_meta1_size(" << params.min_meta1_size
     << ") cac(" << params.cac_w << "x" << params.cac_h
     << ") caci_size(" << params.caci_size << ")}";

  return ss.str();
}

std::string StringProvider::toString(const mtk_cam_scen_id& id) {
  switch (id) {
    case mtk_cam_scen_id::MTK_CAM_SCEN_NORMAL:
      return "NORMAL";
    case mtk_cam_scen_id::MTK_CAM_SCEN_MSTREAM:
      return "MSTREAM";
    case mtk_cam_scen_id::MTK_CAM_SCEN_SMVR:
      return "SMVR";
    case mtk_cam_scen_id::MTK_CAM_SCEN_ODT_NORMAL:
      return "ODT_NORMAL";
    case mtk_cam_scen_id::MTK_CAM_SCEN_ODT_MSTREAM:
      return "ODT_MSTREAM";
    case mtk_cam_scen_id::MTK_CAM_SCEN_M2M_NORMAL:
      return "M2M_NORMAL";
    case mtk_cam_scen_id::MTK_CAM_SCEN_TIMESHARE:
      return "TIMESHARE";
    case mtk_cam_scen_id::MTK_CAM_SCEN_CAMSV_RGBW:
      return "CAMSV_RGBW";
    case mtk_cam_scen_id::MTK_CAM_SCEN_EXT_ISP:
      return "EXT_ISP";
    default:
      return "UNKNOWN_SCEN_ID";
  }
}

std::string StringProvider::toString(const mtk_cam_mstream_type& type) {
  switch (type) {
    case mtk_cam_mstream_type::MTK_CAM_MSTREAM_1_EXPOSURE:
      return "MSTREAM_1EXP";
    case mtk_cam_mstream_type::MTK_CAM_MSTREAM_NE_SE:
      return "MSTREAM_2EXP_NS";
    case mtk_cam_mstream_type::MTK_CAM_MSTREAM_SE_NE:
      return "MSTREAM_2EXP_SN";
    default:
      return "UNKNOWN_MSTREAM_TPYE";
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

std::string StringProvider::toString(const mtk_cam_hdr_timestamp_info& ts) {
  std::string s("hdrTs(B/M)_L(");
  s.append(std::to_string(ts.le)).append("/")
      .append(std::to_string(ts.le_mono))
      .append(")_N(")
      .append(std::to_string(ts.ne)).append("/")
      .append(std::to_string(ts.ne_mono))
      .append(")_S(")
      .append(std::to_string(ts.se)).append("/")
      .append(std::to_string(ts.se_mono)).append(")");
  return s;
}

std::string StringProvider::toString(const mtk_cam_exp_order& order) {
  switch (order) {
    case mtk_cam_exp_order::MTK_CAM_EXP_SE_LE:
      return "SL";
    case mtk_cam_exp_order::MTK_CAM_EXP_LE_SE:
      return "LS";
    case mtk_cam_exp_order::MTK_CAM_EXP_SE_ME_LE:
      return "SML";
    case mtk_cam_exp_order::MTK_CAM_EXP_LE_ME_SE:
      return "LMS";
    default:
      return "UNKNOWN_EXP_ORDER";
  }
}

std::string StringProvider::toString(const mtk_cam_frame_order& order) {
  switch (order) {
    case mtk_cam_frame_order::MTK_CAM_FRAME_BAYER_W:
      return "BW";
    case mtk_cam_frame_order::MTK_CAM_FRAME_W_BAYER:
      return "WB";
    default:
      return "UNKNOWN_FRAME_ORDER";
  }
}

std::string StringProvider::toString(const SyncCache type) {
  switch (type) {
    case SyncCache::SYNC_CACHE_DEFAULT:
      return "Def";
    case SyncCache::SYNC_CACHE_ENABLE:
      return "En";
    case SyncCache::SYNC_CACHE_DISABLE:
      return "Dis";
    default:
      return "UNKNOWN_SYNC_CACHE_TYPE";
  }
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

std::string StringProvider::toString(const JobState state) {
  switch (state) {
    case JobState::JOB_UNDONE:
      return "UNDONE";
    case JobState::JOB_DONE:
      return "DONE";
    case JobState::JOB_ERR:
      return "ERR";
    default:
      return "UNKNOWN";
  }
}

std::string StringProvider::toString(const APUPath path) {
  switch (path) {
    case APUPath::APU_NONE:
      return "APU_NONE";
    case APUPath::APU_FRAME_MODE:
      return "APU_FRAME_MODE";
    case APUPath::APU_DC_RAW:
      return "APU_DC_RAW";
    case APUPath::RAW_DC_APU:
      return "RAW_DC_APU";
    case APUPath::RAW_DC_APU_DC_RAW:
      return "RAW_DC_APU_DC_RAW";
    default:
      return "UNKNOWN";
  }
}

std::string StringProvider::toString(const mtk_cam_data_pattern& type) {
  switch (type) {
    case mtk_cam_data_pattern::MTK_CAM_PATTERN_BAYER:
      return "BAYER";
    case mtk_cam_data_pattern::MTK_CAM_PATTERN_4CELL:
      return "4CELL";
    default:
      return "UNK_DATA_PATTERN";
  }
}

std::string StringProvider::toString(const mtk_cam_stagger_type& type) {
  switch (type) {
    case mtk_cam_stagger_type::MTK_CAM_STAGGER_NONE:
      return "NONE";
    case mtk_cam_stagger_type::MTK_CAM_STAGGER_NORMAL:
      return "STAG";
    case mtk_cam_stagger_type::MTK_CAM_STAGGER_DCG_SENSOR_MERGE:
      return "DCG_SEN";
    case mtk_cam_stagger_type::MTK_CAM_STAGGER_DCG_AP_MERGE:
      return "DCG_AP";
    case mtk_cam_stagger_type::MTK_CAM_STAGGER_LBMF:
      return "LBMF";
    default:
      return "UNK_STAGGER_TYPE";
  }
}

std::string StringProvider::toString(ExtendAction action) {
  switch (action) {
    case ExtendAction::EXTEND:
      return "EXT";
    case ExtendAction::DISABLE_EXTEND:
      return "DIS";
    case ExtendAction::NO_ACTION:
      return "-";
    default:
      return "UNK";
  }
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
