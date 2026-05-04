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
#define LOG_TAG "MtkCam/ISPVersionAdaptor"

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/ISPVersionAdaptor.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>

#include <algorithm>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

struct mtk_cam_scen ISPVersionAdaptor::toISP(
  const struct MWFormat::mtk_cam_scen& scen) {
  struct mtk_cam_scen result = {};

  result.id = static_cast<mtk_cam_scen_id>(static_cast<int>(scen.id));
  switch (scen.id) {
    case MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_NORMAL:
    case MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_ODT_NORMAL:
    case MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_M2M_NORMAL:
    {
      result.scen.normal.max_exp_num = scen.scen.normal.max_exp_num;
      result.scen.normal.exp_num = scen.scen.normal.exp_num;
      result.scen.normal.exp_order = scen.scen.normal.exp_order;
      result.scen.normal.w_chn_supported = scen.scen.normal.w_chn_supported;
      result.scen.normal.w_chn_enabled = scen.scen.normal.w_chn_enabled;
      result.scen.normal.frame_order = scen.scen.normal.frame_order;
      result.scen.normal.mem_saving = scen.scen.normal.mem_saving;
      // skip stagger_type, since this field is not supported in isp7s
    }
    break;
    case MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_MSTREAM:
    case MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_ODT_MSTREAM:
    {
      result.scen.mstream.type = scen.scen.mstream.type;
      result.scen.mstream.mem_saving = scen.scen.mstream.mem_saving;
    }
    break;
    case MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_SMVR:
    {
      result.scen.smvr.subsample_num = scen.scen.smvr.subsample_num;
      result.scen.smvr.output_first_frame_only =
        scen.scen.smvr.output_first_frame_only;
    }
    break;
    case mtk_cam_scen_id::MTK_CAM_SCEN_EXT_ISP:
    {
      result.scen.extisp.type = static_cast<mtk_cam_extisp_type>(
                                  static_cast<int>(scen.scen.extisp.type));
    }
    break;
    case mtk_cam_scen_id::MTK_CAM_SCEN_TIMESHARE:
    {
      result.scen.timeshare.group = scen.scen.timeshare.group;
    }
    break;
    default:
      CAM_ULOGM_ASSERT(false, "invalid scene id(%d)", scen.id);
  }
  std::copy(scen.dbg_str, scen.dbg_str + 16, result.dbg_str);

  return result;
}

// struct mtk_cam_scen_normal ISPVersionAdaptor::toISP(
//   const struct pipemgr::isp7::MWFormat::mtk_cam_scen_normal& scen) {
//   struct mtk_cam_scen_normal result = {};
//   return result;
// }

struct mtk_cam_resource_raw_v2 ISPVersionAdaptor::toISP(
  const RawResourceV2& raw_v2) {
  mtk_cam_resource_raw_v2 result = {};

  result.scen = toISP(raw_v2.scen);
  result.raws = raw_v2.raws;
  result.raws_must = raw_v2.raws_must;
  result.raws_max_num = raw_v2.raws_max_num;
  result.bin = raw_v2.bin;
  result.raw_pixel_mode = raw_v2.raw_pixel_mode;
  result.hw_mode = raw_v2.hw_mode;
  // skip freq, since this field is not supported in isp7s
  result.img_wbuf_size = raw_v2.img_wbuf_size;
  result.img_wbuf_num = raw_v2.img_wbuf_num;
  // skip slb_size, since this field is not supported in isp7s

  return result;
}

struct mtk_cam_hdr_timestamp_info ISPVersionAdaptor::toISP(
  const struct MWFormat::mtk_cam_hdr_timestamp_info info) {
  struct mtk_cam_hdr_timestamp_info result = {};

  result.le = info.le;
  result.le_mono = info.le_mono;
  result.ne = info.ne;
  result.ne_mono = info.ne_mono;
  result.se = info.se;
  result.se_mono = info.se_mono;

  return result;
}

struct MWFormat::mtk_cam_scen ISPVersionAdaptor::toMW(
  const struct mtk_cam_scen& scen) {
  struct MWFormat::mtk_cam_scen result = {};

  result.id = static_cast<MWFormat::mtk_cam_scen_id>(static_cast<int>(scen.id));
  switch (scen.id) {
    case mtk_cam_scen_id::MTK_CAM_SCEN_NORMAL:
    case mtk_cam_scen_id::MTK_CAM_SCEN_ODT_NORMAL:
    case mtk_cam_scen_id::MTK_CAM_SCEN_M2M_NORMAL:
    {
      result.scen.normal.max_exp_num = scen.scen.normal.max_exp_num;
      result.scen.normal.exp_num = scen.scen.normal.exp_num;
      result.scen.normal.exp_order = scen.scen.normal.exp_order;
      result.scen.normal.w_chn_supported = scen.scen.normal.w_chn_supported;
      result.scen.normal.w_chn_enabled = scen.scen.normal.w_chn_enabled;
      result.scen.normal.frame_order = scen.scen.normal.frame_order;
      result.scen.normal.mem_saving = scen.scen.normal.mem_saving;
      // set stagger_type to 0, since this field is not supported in isp7s
      result.scen.normal.stagger_type = 0;
    }
    break;
    case mtk_cam_scen_id::MTK_CAM_SCEN_MSTREAM:
    case mtk_cam_scen_id::MTK_CAM_SCEN_ODT_MSTREAM:
    {
      result.scen.mstream.type = scen.scen.mstream.type;
      result.scen.mstream.mem_saving = scen.scen.mstream.mem_saving;
    }
    break;
    case mtk_cam_scen_id::MTK_CAM_SCEN_SMVR:
    {
      result.scen.smvr.subsample_num = scen.scen.smvr.subsample_num;
      result.scen.smvr.output_first_frame_only =
        scen.scen.smvr.output_first_frame_only;
    }
    break;
    case mtk_cam_scen_id::MTK_CAM_SCEN_EXT_ISP:
    {
      result.scen.extisp.type = static_cast<MWFormat::mtk_cam_extisp_type>(
                                  static_cast<int>(scen.scen.extisp.type));
    }
    break;
    case mtk_cam_scen_id::MTK_CAM_SCEN_TIMESHARE:
    {
      result.scen.timeshare.group = scen.scen.timeshare.group;
    }
    break;
    default:
      CAM_ULOGM_ASSERT(false, "invalid scene id(%d)", result.id);
  }
  std::copy(scen.dbg_str, scen.dbg_str + 16, result.dbg_str);

  return result;
}


RawResourceV2 ISPVersionAdaptor::toMW(
  const struct mtk_cam_resource_raw_v2& raw_v2) {
  RawResourceV2 result = {};

  result.scen = toMW(raw_v2.scen);
  result.raws = raw_v2.raws;
  result.raws_must = raw_v2.raws_must;
  result.raws_max_num = raw_v2.raws_max_num;
  result.bin = raw_v2.bin;
  result.raw_pixel_mode = raw_v2.raw_pixel_mode;
  result.hw_mode = raw_v2.hw_mode;
  // set freq to 0, since this field is not supported in isp7s
  result.freq = 0;
  result.img_wbuf_size = raw_v2.img_wbuf_size;
  result.img_wbuf_num = raw_v2.img_wbuf_num;
  // set slb_size to 0, since this field is not supported in isp7s
  result.slb_size = 0;

  return result;
}

struct MWFormat::mtk_cam_hdr_timestamp_info ISPVersionAdaptor::toMW(
  const struct mtk_cam_hdr_timestamp_info& info) {
  MWFormat::mtk_cam_hdr_timestamp_info result = {};

  result.le = info.le;
  result.le_mono = info.le_mono;
  result.ne = info.ne;
  result.ne_mono = info.ne_mono;
  result.se = info.se;
  result.se_mono = info.se_mono;

  return result;
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
