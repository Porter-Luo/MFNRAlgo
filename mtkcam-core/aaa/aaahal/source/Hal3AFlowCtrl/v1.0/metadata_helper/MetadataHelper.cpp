/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "MetadataHelper"

#include "metadata_helper/MetadataHelper.h"
#include <common/include/3a_hal_log.h>
#include <common/include/Property.h>

// feature define
#include <aaa_hal_policy/AePolicy.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h>
#include <mtkcam-interfaces/feature/vhdr/Defs.h>
#include <mtkcam-interfaces/isphal/IDngInfo.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

// custom folder
#include <hal/inc/debug_exif/aaa/dbg_aaa_param.h>

// std
#include <algorithm>
#include <string>
#include <utility>
#include <vector>

/******************************************************************************
 *
 ******************************************************************************/
#define FAST_SWITCH_PARSER(type, tag, var)                         \
  do {                                                             \
    if (!entry.readEntry<type>(tag, var)) {                        \
      if (var != output_param->fast_switch_param.var) {            \
        HAL_LLSD1(#tag ":%d", var);                                \
        output_param->fast_switch_param.var = var;                 \
      }                                                            \
    }                                                              \
  } while (0)

#define OVERRIDE_AE (1 << 0)
#define OVERRIDE_AWB (1 << 1)
#define OVERRIDE_AF (1 << 2)
#define METADATA_LOG_PERFRAME (1 << 0)
#define METADATA_LOG_REGION (1 << 1)

using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_sensor_test_pattern_data;
using mtk::hal3a::v1_0::mtk_sensor_test_pattern_mode;
using mtk::hal3a::v1_0::mtk_hal3a_partial_result;

using NSCam::HDRMode;
using NSCam::Type2Type;
using NSCam::TuningUtils::INdd;

using std::abs;
using std::max;
using std::min;


static uint32_t g_debug_log = 0;
static uint32_t g_enable_multicam = 0;
static uint32_t g_enable_test_pattern = 0;

namespace mtk {
namespace hal3a {

mtk_3a_area MetadataHelper::transformArea(const mtk_3a_area& area) {
  if (area.left == 0 && area.top == 0 && area.right == 0 && area.bottom == 0) {
    return area;
  }

  uint32_t debug_log = g_debug_log & METADATA_LOG_REGION;
  mtk_3a_area out;
  MSize size(area.right - area.left, area.bottom - area.top);
  MPoint point(area.left, area.top);
  MRect input(point, size);
  MRect output;

  // use tg matrix to transform area from AA -> TG
  m_hw_mat.transform(input, output);
  out.left = output.p.x;
  out.right = output.p.x + output.s.w;
  out.top = output.p.y;
  out.bottom = output.p.y + output.s.h;
  out.weight = area.weight;

  HAL_LLD2_IF(debug_log,
              "in(%d,%d,%d,%d), out(%d,%d,%d,%d), area(%d,%d,%d,%d), "
              "out(%d,%d,%d,%d)",
              input.p.x, input.p.y, input.s.w, input.s.h, output.p.x,
              output.p.y, output.s.w, output.s.h, area.left, area.top,
              area.right, area.bottom, out.left, out.top, out.right,
              out.bottom);
  return out;
}

inline static mtk_3a_area _clipArea(const uint32_t tg_width,
                                    const uint32_t tg_height,
                                    const mtk_3a_area& area) {
  if (area.left == 0 && area.top == 0 && area.right == 0 && area.bottom == 0) {
    return area;
  }
  if (tg_width == 0 && tg_height == 0) {
    return area;
  }

  uint32_t debug_log = g_debug_log & METADATA_LOG_REGION;
  mtk_3a_area out;
  int32_t area_width = area.right - area.left;
  int32_t area_height = area.bottom - area.top;
  int32_t x_offset = 0;
  int32_t y_offset = 0;
  if (area_width > tg_width)
    x_offset = (area_width - tg_width) / 2;
  if (area_height > tg_height)
    y_offset = (area_height - tg_height) / 2;
  out.left = area.left + x_offset;
  out.top = area.top + y_offset;
  out.right = area.right - x_offset;
  out.bottom = area.bottom - y_offset;
  out.weight = area.weight;

  HAL_LLD2_IF(debug_log, "area(%d,%d,%d,%d), out(%d,%d,%d,%d) offset(%d,%d)",
              area.left, area.top, area.right, area.bottom, out.left, out.top,
              out.right, out.bottom, x_offset, y_offset);
  return out;
}

mtk_3a_area MetadataHelper::transformArea2Active(const mtk_3a_area& area) {
  if (area.left == 0 && area.top == 0 && area.right == 0 && area.bottom == 0) {
    return area;
  }

  uint32_t debug_log = g_debug_log & METADATA_LOG_REGION;
  mtk_3a_area out;
  MSize size(area.right - area.left, area.bottom - area.top);
  MPoint point(area.left, area.top);
  MRect input(point, size);
  MRect output;

  // use active matrix to transform area from TG -> AA
  m_hw_mat_active.transform(input, output);
  out.left = output.p.x;
  out.right = output.p.x + output.s.w;
  out.top = output.p.y;
  out.bottom = output.p.y + output.s.h;
  out.weight = area.weight;

  HAL_LLD2_IF(debug_log,
              "in(%d,%d,%d,%d), out(%d,%d,%d,%d), area(%d,%d,%d,%d), "
              "out(%d,%d,%d,%d)",
              input.p.x, input.p.y, input.s.w, input.s.h, output.p.x,
              output.p.y, output.s.w, output.s.h, area.left, area.top,
              area.right, area.bottom, out.left, out.top, out.right,
              out.bottom);
  return out;
}

/******************************************************************************
 *                   MetadataHelper implement
 *******************************************************************************/
MetadataHelper::MetadataHelper()
    : m_3a_static_info(),
      m_sensor_index(0),
      m_tg_width(0),
      m_tg_height(0),
      m_early_callback_lock() {}

mtk_3a_area MetadataHelper::clipArea(const mtk_3a_area& area) {
  return _clipArea(m_tg_width, m_tg_height, area);
}

bool MetadataHelper::setupStaticMeta(const mtk_3a_setup_info& setup_info,
                                     const IMetadata& static_meta) {
  GET_PROP("vendor.debug.hal3actrl.enable", g_debug_log, 0);
  GET_PROP("vendor.debug.test.pattern", g_enable_test_pattern, 1);
  GET_PROP("vendor.debug.sync3a.enable", g_enable_multicam, 1);
  m_sensor_index = setup_info.sensor_idx;
  m_tg_width = setup_info.tg_width;
  m_tg_height = setup_info.tg_height;

  NSCamHW::HwTransHelper helper(setup_info.sensor_idx);
  if (!helper.getMatrixFromActive(setup_info.sensor_mode, m_hw_mat))
    HAL_LLSE1("Get hw matrix tg domain failed");
  if (!helper.getMatrixToActive(setup_info.sensor_mode, m_hw_mat_active))
    HAL_LLSE1("Get hw matrix aa domain failed");

  static_meta.burstRead([&](const IMetadata::BurstEntry& entry) {
    int32_t err = 0;

    // AE Comp Step
    MRational step;
    if (!entry.readEntry<MRational>(MTK_CONTROL_AE_COMPENSATION_STEP, step)) {
      m_3a_static_info.ae_exp_step =
          static_cast<float>(step.numerator) / step.denominator;
    }

    // Max region count
    std::vector<MINT32> regions;
    if (!entry.readEntries<MINT32>(MTK_CONTROL_MAX_REGIONS, regions) &&
        regions.size() == 3) {
      m_3a_static_info.max_region_ae = regions[0];
      m_3a_static_info.max_region_awb = regions[1];
      m_3a_static_info.max_region_af = regions[2];
    }

    MUINT8 sub_flash_enable;
    if (!entry.readEntry<MUINT8>(MTK_FLASH_FEATURE_CUSTOMIZATION_AVAILABLE,
                                 sub_flash_enable))
      m_3a_static_info.sub_flash_enable = sub_flash_enable;

    MUINT8 flash_avalible = 0;
    if (!entry.readEntry<MUINT8>(MTK_FLASH_INFO_AVAILABLE,
                                 flash_avalible))
      m_3a_static_info.flash_avalible = flash_avalible;

    MBOOL rolling_shutter_skew = false;
    std::vector<MINT32> available_keys;
    err |= entry.readEntries<MINT32>(MTK_REQUEST_AVAILABLE_RESULT_KEYS,
                                     available_keys);
    for (MUINT32 i = 0; i < available_keys.size(); i++) {
      if ((MINT32)MTK_SENSOR_ROLLING_SHUTTER_SKEW == available_keys.at(i)) {
        rolling_shutter_skew = true;
        break;
      }
    }
    m_3a_static_info.rolling_shutter_skew = rolling_shutter_skew;

    // active array size for normalizing
    err |= entry.readEntry<MRect>(MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION,
                                  m_active_array_rect);

    // facing, orientation of sensor
    MINT32 orientation = 0;
    if (!entry.readEntry<MINT32>(MTK_SENSOR_ORIENTATION, orientation))
      m_3a_static_info.sensor_orientation = orientation;
    MUINT8 facing = 0;
    if (!entry.readEntry<MUINT8>(MTK_SENSOR_INFO_FACING, facing))
      m_3a_static_info.facing = facing;

    // lens's static information
    MFLOAT f_number = 0, f_length = 0;
    if (!entry.readEntry<MFLOAT>(MTK_LENS_INFO_AVAILABLE_APERTURES, f_number))
      m_3a_static_info.f_number = f_number;
    if (!entry.readEntry<MFLOAT>(MTK_LENS_INFO_AVAILABLE_FOCAL_LENGTHS,
                                 f_length))
      m_3a_static_info.focus_length = f_length;

    // override
    std::vector<MUINT8> available_scene;
    if (entry.readEntries<MUINT8>(MTK_CONTROL_AVAILABLE_SCENE_MODES,
                                  available_scene)) {
      HAL_LLSE1("MTK_CONTROL_AVAILABLE_SCENE_MODES are not defined");
    } else {
      std::vector<MUINT8> scene_override;
      if (entry.readEntries<MUINT8>(MTK_CONTROL_SCENE_MODE_OVERRIDES,
                                    scene_override)) {
        HAL_LLSE1("MTK_CONTROL_SCENE_MODE_OVERRIDES are not defined");
      } else {
        for (int32_t i = 0; i < available_scene.size(); i++) {
          uint8_t scene_mode = available_scene.at(i);
          if (scene_override.size() >= 3 * i) {
            // override
            mtk_3a_mode_overrides mode_overrides;
            mode_overrides.ae_mode = scene_override.at(3 * i);
            mode_overrides.awb_mode = scene_override.at(3 * i + 1);
            mode_overrides.af_mode = scene_override.at(3 * i + 2);
            m_3a_static_info.scene_mode_overrides.insert(
                std::pair<uint8_t, mtk_3a_mode_overrides>(scene_mode,
                                                          mode_overrides));
            HAL_LLSD1("Scene mode(%d) overrides AE(%d), AWB(%d), AF(%d)", i,
                      mode_overrides.ae_mode, mode_overrides.awb_mode,
                      mode_overrides.af_mode);
          }
        }
      }
    }

    std::vector<int32_t> physical_ids;
    if (entry.readEntries<int32_t>(MTK_LOGICAL_MULTI_CAMERA_PHYSICAL_IDS,
                                   physical_ids)) {
      HAL_LLSE1("MTK_LOGICAL_MULTI_CAMERA_PHYSICAL_IDS are not defined");
    } else {
      m_3a_static_info.cam_physical_numbers = (physical_ids.size() / 2);
    }

    return err;
  });

  HAL_LLSD1(
      "tg(%d,%d) step(%f) max_region(%d,%d,%d), rolling_shutter_skew(%d), "
      "ori(%d), facing(%d), active(%d,%d,%d,%d), fNum(%.5f), fLength(%.5f), "
      "CamPhysicalNums(%d)",
      m_tg_width, m_tg_height, m_3a_static_info.ae_exp_step,
      m_3a_static_info.max_region_ae, m_3a_static_info.max_region_awb,
      m_3a_static_info.max_region_af, m_3a_static_info.rolling_shutter_skew,
      m_3a_static_info.sensor_orientation, m_3a_static_info.facing,
      m_active_array_rect.p.x, m_active_array_rect.p.y, m_active_array_rect.s.w,
      m_active_array_rect.s.h, m_3a_static_info.f_number,
      m_3a_static_info.focus_length, m_3a_static_info.cam_physical_numbers);
  return true;
}

bool MetadataHelper::convertToRequestAppMeta(
    const mtk_hal3a_metaset& input_metaset,
    mtk_hal3a_metaset* /* output_metaset */,
    mtk_3a_param* output_param,
    mtk_sync3a_control_info* output_sync3a_control_info,
    uint8_t& override_3a,
    std::vector<mtk_3a_modified_meta>& modified_meta_list) {
  const IMetadata& _appmeta = input_metaset.appMeta;
  uint32_t region_debug_log = g_debug_log & METADATA_LOG_REGION;
  uint32_t perframe_debug_log = g_debug_log & METADATA_LOG_PERFRAME;
  /**************************************************
   *            APP Metadata
   **************************************************/

  // ----------------------Android tag---------------------------
  _appmeta.burstRead([&](const IMetadata::BurstEntry& entry) {
    int32_t err = 0;

    MRect scaler_crop_rect;
    int32_t scaler_crop[4];
    bool crop = false;
    crop = !entry.readEntry<MRect>(MTK_SCALER_CROP_REGION, scaler_crop_rect);
    scaler_crop[0] = scaler_crop_rect.p.x;
    scaler_crop[1] = scaler_crop_rect.p.y;
    scaler_crop[2] = scaler_crop_rect.p.x + scaler_crop_rect.s.w;
    scaler_crop[3] = scaler_crop_rect.p.y + scaler_crop_rect.s.h;

    int32_t old_test_pattern_mode = output_param->sensor_test_pattern.
      test_pattern_mode.sensor_test_pattern_mode;

    if (!output_param->repeat_tag && !input_metaset.dummy) {
      MUINT8 u1TonemapMode = 0;
      err |= entry.readEntry<MUINT8>(MTK_TONEMAP_MODE, u1TonemapMode);
      output_param->tonemap_mode = u1TonemapMode;

      output_param->ae_exp_step = m_3a_static_info.ae_exp_step;

      for (int32_t j = 0; j < entry.count(); j++) {
        IMetadata::Tag_t ttag;
        if (!entry.getTagByIndex(j, ttag))
          continue;
        mtk_camera_metadata_tag_t tag = (mtk_camera_metadata_tag_t)ttag;
        // convert metadata tag into 3A settings.
        switch (tag) {
          case MTK_CONTROL_MODE: {
            // dynamic
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_MODE,
                                           output_param->control_mode);
          } break;
          case MTK_CONTROL_CAPTURE_INTENT: {
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_CAPTURE_INTENT,
                                           output_param->capture_intent);
          } break;
          // AWB
          case MTK_CONTROL_AWB_LOCK: {
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_AWB_LOCK,
                                           output_param->awb_lock);
          } break;
          case MTK_CONTROL_AWB_MODE:  // dynamic
          {
            uint8_t awb_mode = output_param->awb_mode;
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_AWB_MODE,
                                           output_param->awb_mode);
            HAL_LLSD2_IF(awb_mode != output_param->awb_mode,
                "(#%#lx) MTK_CONTROL_AWB_MODE, (%d->%d)",
                output_param->request_id, awb_mode, output_param->awb_mode);
            override_3a &= (~OVERRIDE_AWB);
          } break;
          case MTK_CONTROL_AWB_REGIONS: {
            if (m_3a_static_info.max_region_awb != 0) {
              IMetadata::IEntry entryNew(MTK_CONTROL_AWB_REGIONS);
              std::vector<MINT32> awb_vec;
              err |=
                  entry.readEntries<MINT32>(MTK_CONTROL_AWB_REGIONS, awb_vec);
              int32_t numRgns = awb_vec.size() / 5;
              for (int32_t k = 0; k < numRgns; k++) {
                mtk_3a_area area;
                area.left = awb_vec.at(k * 5 + 0);
                area.top = awb_vec.at(k * 5 + 1);
                area.right = awb_vec.at(k * 5 + 2);
                area.bottom = awb_vec.at(k * 5 + 3);
                area.weight = awb_vec.at(k * 5 + 4);
                HAL_LLSD2_IF(region_debug_log,
                             "MTK_CONTROL_AWB_REGIONS(%d,%d,%d,%d) W(%d)",
                             area.left, area.top, area.right, area.bottom,
                             area.weight);
                if (crop) {
                  area.left =
                      min(max(area.left, scaler_crop[0]), scaler_crop[2]);
                  area.top = min(max(area.top, scaler_crop[1]), scaler_crop[3]);
                  area.right =
                      max(min(area.right, scaler_crop[2]), scaler_crop[0]);
                  area.bottom =
                      max(min(area.bottom, scaler_crop[3]), scaler_crop[1]);
                }
                HAL_LLSD2_IF(region_debug_log,
                             "Return to AP AWREGIONS(%d,%d,%d,%d) W(%d)",
                             area.left, area.top, area.right, area.bottom,
                             area.weight);
                entryNew.push_back(area.left, Type2Type<MINT32>());
                entryNew.push_back(area.top, Type2Type<MINT32>());
                entryNew.push_back(area.right, Type2Type<MINT32>());
                entryNew.push_back(area.bottom, Type2Type<MINT32>());
                entryNew.push_back(area.weight, Type2Type<MINT32>());
                area = transformArea(area);
                area = _clipArea(m_tg_width, m_tg_height, area);
                HAL_LLSD2_IF(region_debug_log,
                             "MTK_CONTROL_AWB_REGIONS mod(%d,%d,%d,%d) W(%d)",
                             area.left, area.top, area.right, area.bottom,
                             area.weight);
              }
              modified_meta_list.push_back({MTK_CONTROL_AWB_REGIONS, entryNew});
            }
          } break;
          // AE
          case MTK_CONTROL_AE_ANTIBANDING_MODE: {
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_AE_ANTIBANDING_MODE,
                                           output_param->ae_anti_banding_mode);
          } break;
          case MTK_CONTROL_AE_EXPOSURE_COMPENSATION: {
            err |= entry.readEntry<MINT32>(MTK_CONTROL_AE_EXPOSURE_COMPENSATION,
                                           output_param->ae_exp_index);
          } break;
          case MTK_CONTROL_AE_LOCK: {
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_AE_LOCK,
                                           output_param->ae_lock);
          } break;
          case MTK_CONTROL_AE_MODE: {
            uint8_t ae_mode = output_param->ae_mode;
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_AE_MODE,
                                           output_param->ae_mode);
            HAL_LLSD2_IF(ae_mode != output_param->ae_mode,
                "(#%#lx) MTK_CONTROL_AE_MODE, (%d->%d)",
                output_param->request_id, ae_mode, output_param->ae_mode);
            override_3a &= (~OVERRIDE_AE);
          } break;
          case MTK_CONTROL_AE_REGIONS:  // dynamic
          {
            if (m_3a_static_info.max_region_ae != 0) {
              IMetadata::IEntry entryNew(MTK_CONTROL_AE_REGIONS);
              std::vector<MINT32> ae_vec;
              err |= entry.readEntries<MINT32>(MTK_CONTROL_AE_REGIONS, ae_vec);
              int32_t numRgns = ae_vec.size() / 5;
              output_param->ae_region.count = numRgns;
              for (int32_t k = 0; k < numRgns; k++) {
                mtk_3a_area& area = output_param->ae_region.areas[k];
                area.left = ae_vec.at(k * 5 + 0);
                area.top = ae_vec.at(k * 5 + 1);
                area.right = ae_vec.at(k * 5 + 2);
                area.bottom = ae_vec.at(k * 5 + 3);
                area.weight = ae_vec.at(k * 5 + 4);
                HAL_LLSD2_IF(region_debug_log,
                             "MTK_CONTROL_AE_REGIONS(%d,%d,%d,%d) W(%d)",
                             area.left, area.top, area.right, area.bottom,
                             area.weight);
                if (crop) {
                  area.left =
                      min(max(area.left, scaler_crop[0]), scaler_crop[2]);
                  area.top = min(max(area.top, scaler_crop[1]), scaler_crop[3]);
                  area.right =
                      max(min(area.right, scaler_crop[2]), scaler_crop[0]);
                  area.bottom =
                      max(min(area.bottom, scaler_crop[3]), scaler_crop[1]);
                }
                HAL_LLSD2_IF(region_debug_log,
                             "Return to AP AE_REGIONS(%d,%d,%d,%d) W(%d)",
                             area.left, area.top, area.right, area.bottom,
                             area.weight);
                entryNew.push_back(area.left, Type2Type<MINT32>());
                entryNew.push_back(area.top, Type2Type<MINT32>());
                entryNew.push_back(area.right, Type2Type<MINT32>());
                entryNew.push_back(area.bottom, Type2Type<MINT32>());
                entryNew.push_back(area.weight, Type2Type<MINT32>());

                area = transformArea(area);
                area = _clipArea(m_tg_width, m_tg_height, area);
                HAL_LLSD2_IF(region_debug_log,
                             "MTK_CONTROL_AE_REGIONS mod(%d,%d,%d,%d) W(%d)",
                             area.left, area.top, area.right, area.bottom,
                             area.weight);
              }
              modified_meta_list.push_back({MTK_CONTROL_AE_REGIONS, entryNew});
            }
          } break;
          case MTK_CONTROL_AE_TARGET_FPS_RANGE: {
            std::vector<MINT32> fps_range;
            err |= entry.readEntries<MINT32>(MTK_CONTROL_AE_TARGET_FPS_RANGE,
                                             fps_range);
            output_param->ae_min_fps = 1000 * fps_range.at(0);
            output_param->ae_max_fps = 1000 * fps_range.at(1);
          } break;
          case MTK_CONTROL_AE_PRECAPTURE_TRIGGER: {
            uint8_t previous_flag = output_param->ae_precap_trigger;
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_AE_PRECAPTURE_TRIGGER,
                                           output_param->ae_precap_trigger);
            uint8_t current_flag = output_param->ae_precap_trigger;
            //
            if (current_flag == MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START) {
              HAL_LLSD1("(#%#lx) MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START, "
                  "(%d->%d)", output_param->request_id,
                              previous_flag, current_flag);
            } else if (current_flag ==
                       MTK_CONTROL_AE_PRECAPTURE_TRIGGER_CANCEL) {
              HAL_LLSD1("(#%#lx) MTK_CONTROL_AE_PRECAPTURE_TRIGGER_CANCEL, "
                  "(%d->%d)", output_param->request_id,
                              previous_flag, current_flag);
            }
          } break;
          case MTK_FLASH_MODE: {
            err |= entry.readEntry<MUINT8>(MTK_FLASH_MODE,
                                           output_param->strobe_mode);
          } break;
          // Sensor
          case MTK_SENSOR_EXPOSURE_TIME: {
            err |= entry.readEntry<MINT64>(MTK_SENSOR_EXPOSURE_TIME,
                                           output_param->sensor_exposure);
          } break;
          case MTK_SENSOR_SENSITIVITY: {
            err |= entry.readEntry<MINT32>(MTK_SENSOR_SENSITIVITY,
                                           output_param->sensor_sensitivity);
          } break;
          case MTK_SENSOR_FRAME_DURATION: {
            err |= entry.readEntry<MINT64>(MTK_SENSOR_FRAME_DURATION,
                                           output_param->sensor_frame_duration);
          } break;
          case MTK_BLACK_LEVEL_LOCK: {
            err |= entry.readEntry<MUINT8>(MTK_BLACK_LEVEL_LOCK,
                                           output_param->black_level_lock);
          } break;
          // AF
          case MTK_CONTROL_AF_MODE: {
            uint8_t af_mode = output_param->af_mode;
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_AF_MODE,
                                           output_param->af_mode);
            HAL_LLSD2_IF(af_mode != output_param->af_mode,
                "(#%#lx) MTK_CONTROL_AF_MODE, (%d->%d)",
                output_param->request_id, af_mode, output_param->af_mode);
            override_3a &= (~OVERRIDE_AF);
          } break;
          case MTK_CONTROL_AF_REGIONS:  // dynamic
          {
            if (m_3a_static_info.max_region_af != 0) {
              IMetadata::IEntry entryNew(MTK_CONTROL_AF_REGIONS);
              std::vector<MINT32> af_vec;
              err |= entry.readEntries<MINT32>(MTK_CONTROL_AF_REGIONS, af_vec);
              int32_t numRgns = af_vec.size() / 5;
              output_param->af_region.count = numRgns;
              output_param->is_center_region = MFALSE;

              for (int32_t k = 0; k < numRgns; k++) {
                mtk_3a_area& area = output_param->af_region.areas[k];
                area.left = af_vec.at(k * 5 + 0);
                area.top = af_vec.at(k * 5 + 1);
                area.right = af_vec.at(k * 5 + 2);
                area.bottom = af_vec.at(k * 5 + 3);
                area.weight = af_vec.at(k * 5 + 4);

                // check the af region is center region or not.
                uint32_t x_diff = 0, y_diff = 0, point = 0, center_diff = 0;
                x_diff = abs(area.left + area.right - scaler_crop_rect.s.w);
                y_diff = abs(area.top + area.bottom - scaler_crop_rect.s.h);
                point = (area.left == area.right && area.top == area.bottom);
                center_diff = max(x_diff / 2, y_diff / 2);
                output_param->is_center_region |=
                    point ? 1 : center_diff <= 1 ? 1 : 0;

                HAL_LLSD2_IF(region_debug_log,
                             "MTK_CONTROL_AF_REGIONS(%d,%d,%d,%d) W(%d) C(%d)",
                             area.left, area.top, area.right, area.bottom,
                             area.weight, output_param->is_center_region);
                if (crop) {
                  area.left =
                      min(max(area.left, scaler_crop[0]), scaler_crop[2]);
                  area.top = min(max(area.top, scaler_crop[1]), scaler_crop[3]);
                  area.right =
                      max(min(area.right, scaler_crop[2]), scaler_crop[0]);
                  area.bottom =
                      max(min(area.bottom, scaler_crop[3]), scaler_crop[1]);
                }
                HAL_LLSD2_IF(region_debug_log,
                             "Return to AP AF_REGIONS(%d,%d,%d,%d) W(%d)",
                             area.left, area.top, area.right, area.bottom,
                             area.weight);
                entryNew.push_back(area.left, Type2Type<MINT32>());
                entryNew.push_back(area.top, Type2Type<MINT32>());
                entryNew.push_back(area.right, Type2Type<MINT32>());
                entryNew.push_back(area.bottom, Type2Type<MINT32>());
                entryNew.push_back(area.weight, Type2Type<MINT32>());
                area = transformArea(area);
                area = _clipArea(m_tg_width, m_tg_height, area);
                HAL_LLSD2_IF(region_debug_log,
                             "MTK_CONTROL_AF_REGIONS mod(%d,%d,%d,%d) W(%d)",
                             area.left, area.top, area.right, area.bottom,
                             area.weight);
              }
              modified_meta_list.push_back({MTK_CONTROL_AF_REGIONS, entryNew});
            }
          } break;
          case MTK_CONTROL_AF_TRIGGER: {
            uint8_t previous_flag = output_param->af_trigger;
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_AF_TRIGGER,
                                           output_param->af_trigger);
            uint8_t current_flag = output_param->af_trigger;
            //
            if (current_flag == MTK_CONTROL_AF_TRIGGER_START) {
              HAL_LLSD1("(#%#lx) MTK_CONTROL_AF_TRIGGER_START, (%d->%d)",
                        output_param->request_id, previous_flag, current_flag);
            } else if (current_flag == MTK_CONTROL_AF_TRIGGER_CANCEL) {
              HAL_LLSD1("(#%#lx) MTK_CONTROL_AF_TRIGGER_CANCEL, (%d->%d)",
                        output_param->request_id, previous_flag, current_flag);
            }
          } break;
          // Lens
          case MTK_LENS_FOCUS_DISTANCE: {
            err |= entry.readEntry<MFLOAT>(MTK_LENS_FOCUS_DISTANCE,
                                           output_param->af_focus_distance);
          } break;
          // ISP
          case MTK_CONTROL_SCENE_MODE: {
            err |= entry.readEntry<MUINT8>(MTK_CONTROL_SCENE_MODE,
                                           output_param->scene_mode);
          } break;
          case MTK_TONEMAP_MODE: {
            err |= entry.readEntry<MUINT8>(MTK_TONEMAP_MODE,
                                           output_param->tonemap_mode);
          } break;
          // Color correction
          case MTK_COLOR_CORRECTION_MODE: {
            err |= entry.readEntry<MUINT8>(MTK_COLOR_CORRECTION_MODE,
                                           output_param->color_correct_mode);
          } break;
          case MTK_COLOR_CORRECTION_GAINS: {
            // [R G_even G_odd B]
            std::vector<MFLOAT> fGains;
            err |=
                entry.readEntries<MFLOAT>(MTK_COLOR_CORRECTION_GAINS, fGains);
            output_param->color_correct_gain[0] = fGains.at(0);
            output_param->color_correct_gain[1] = fGains.at(1);
            output_param->color_correct_gain[2] = fGains.at(2);
            output_param->color_correct_gain[3] = fGains.at(3);
          } break;
          case MTK_COLOR_CORRECTION_TRANSFORM: {
            std::vector<MRational> cct_vec;
            err |= entry.readEntries<MRational>(MTK_COLOR_CORRECTION_TRANSFORM,
                                                cct_vec);
            for (MINT32 k = 0; k < 9; k++) {
              MRational rMat = cct_vec.at(k);
              output_param->color_correct_mat[k] =
                  (0.0f != rMat.denominator)
                      ? (MFLOAT)rMat.numerator / rMat.denominator
                      : 0.0f;
            }
          } break;
          case MTK_COLOR_CORRECTION_ABERRATION_MODE: {
            MUINT8 u1ColorAberrationMode = 0;
            err |= entry.readEntry<MUINT8>(MTK_COLOR_CORRECTION_ABERRATION_MODE,
                                           u1ColorAberrationMode);
          } break;
          case MTK_HOT_PIXEL_MODE: {
            MUINT8 u1HotPixelMode = 0;
            err |= entry.readEntry<MUINT8>(MTK_HOT_PIXEL_MODE, u1HotPixelMode);
          } break;
          case MTK_STATISTICS_HOT_PIXEL_MAP_MODE: {
            MUINT8 u1HotPixelMap = 0;
            err |= entry.readEntry<MUINT8>(MTK_STATISTICS_HOT_PIXEL_MAP_MODE,
                                           u1HotPixelMap);
          } break;
          // Shading
          case MTK_SHADING_MODE: {
            err |= entry.readEntry<MUINT8>(MTK_SHADING_MODE,
                                           output_param->shading_mode);
          } break;
          case MTK_STATISTICS_LENS_SHADING_MAP_MODE: {
            err |= entry.readEntry<MUINT8>(MTK_STATISTICS_LENS_SHADING_MAP_MODE,
                                           output_param->shadingmap_mode);
          } break;
          case MTK_LENS_OPTICAL_STABILIZATION_MODE: {
            err |= entry.readEntry<MUINT8>(MTK_LENS_OPTICAL_STABILIZATION_MODE,
                                           output_param->lens_ois_mode);
            break;
          }
          case MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING: {
            std::vector<int32_t> custom_features;
            err |= entry.readEntries<int32_t>(
                MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING,
                custom_features);
                if (custom_features.size() > 0)
                  output_param->custom_feature =
                    custom_features.at(0);
                if (custom_features.size() > 1)
                  output_param->custom_feature2 =
                    custom_features.at(1);
            break;
          }
          case MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING: {
            std::vector<int32_t> custom_features;
            err |= entry.readEntries<int32_t>(
                MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING,
                custom_features);
                if (custom_features.size() > 0)
                  output_param->custom_feature_cap =
                    custom_features.at(0);
                if (custom_features.size() > 1)
                  output_param->custom_feature_cap2 =
                    custom_features.at(1);
          } break;
          case MTK_SENSOR_TEST_PATTERN_MODE: {
            if (g_enable_test_pattern) {
              int32_t new_test_pattern_mode = -1;
              err |= entry.readEntry<MINT32>(
                  MTK_SENSOR_TEST_PATTERN_MODE, new_test_pattern_mode);
              output_param->sensor_test_pattern.test_pattern_mode
                  .sensor_test_pattern_mode = new_test_pattern_mode;
            }
            HAL_LLSD2_IF(
                perframe_debug_log,
                "MTK_SENSOR_TEST_PATTERN_MODE(%d), g_enable_test_pattern(%u)",
                output_param->sensor_test_pattern.test_pattern_mode
                .sensor_test_pattern_mode,
                g_enable_test_pattern);
          } break;
          case MTK_SENSOR_TEST_PATTERN_DATA: {
            // [R G_even G_odd B] G_odd: Gr
            std::vector<MINT32> patternData;
            if (g_enable_test_pattern) {
              err |= entry.readEntries<MINT32>(MTK_SENSOR_TEST_PATTERN_DATA,
                                               patternData);
              mtk_sensor_test_pattern_data& test_pattern_data =
                  output_param->sensor_test_pattern.test_pattern_data;
              test_pattern_data.Channel_R = patternData.at(0);
              test_pattern_data.Channel_Gb = patternData.at(1);
              test_pattern_data.Channel_Gr = patternData.at(2);
              test_pattern_data.Channel_B =  patternData.at(3);
              test_pattern_data.valid = true;
            }
            HAL_LLSD2_IF(
                perframe_debug_log,
                "MTK_SENSOR_TEST_PATTERN_DATA g_enable_test_pattern(%u)"
                " patternDataSize(%lu)",
                g_enable_test_pattern, patternData.size());
            break;
          }
          case MTK_MFNR_FEATURE_MFB_MODE: {
            err |= entry.readEntry<MINT32>(
                MTK_MFNR_FEATURE_MFB_MODE, output_param->mfb_mode);
            break;
          }
          default:
            break;
        }
      }
    } else {            // repeat Tag
      override_3a = 0;  // reduce AWB,AF,AE default value
    }

    output_param->sensor_test_pattern.test_pattern_mode
      .sensor_test_pattern_mode_change = old_test_pattern_mode !=
      output_param->sensor_test_pattern.
                           test_pattern_mode.sensor_test_pattern_mode;

    MFLOAT fZoomRatio = 0;
    if (!entry.readEntry<MFLOAT>(MTK_CONTROL_HAL_ZOOM_RATIO, fZoomRatio)) {
      output_param->zoom_ratio = (MUINT32)(fZoomRatio * 100);
      output_sync3a_control_info->zoom_ratio = output_param->zoom_ratio;
    } else {
      HAL_LLSE1("[%s] query MTK_CONTROL_HAL_ZOOM_RATIO Fail !!", __FUNCTION__);
    }

    return err;
  });

  return true;
}

bool MetadataHelper::convertToRequestHalMeta(
    const mtk_hal3a_metaset& input_metaset,
    mtk_hal3a_metaset* /* output_metaset */,
    mtk_3a_param* output_param,
    mtk_sync3a_control_info* /* output_sync3a_control_info */,
    MUINT8& jpeg_reprocessing) {
  const IMetadata& _halmeta = input_metaset.halMeta;
  uint32_t region_debug_log = g_debug_log & METADATA_LOG_REGION;
  uint32_t perframe_debug_log = g_debug_log & METADATA_LOG_PERFRAME;
  /**************************************************
   *            HAL Metadata - part1
   **************************************************/
  _halmeta.burstRead([&](const IMetadata::BurstEntry& entry) {
    int32_t err = 0;

    /**
     * fd_enable is from FDNode.
     * FDNode judge MTK_FACE_FEATURE_FORCE_FACE_3A and
     * MTK_STATISTICS_FACE_DETECT_MODE of app metadata
     */
    uint8_t fd_enable = 0;
    err |= entry.readEntry<uint8_t>(MTK_FACE_FEATURE_FD_ENABLE, fd_enable);
    output_param->is_fd_enable = (fd_enable != 0) ? true : false;

    MUINT8 u1IsGetExif = 0;
    INdd* ndd = INdd::getInstance();
    err |= entry.readEntry<MUINT8>(MTK_HAL_REQUEST_REQUIRE_EXIF, u1IsGetExif);
    output_param->get_exif = u1IsGetExif || (ndd && ndd->is_enable_ndd());

    // for HAL to pause AF.
    MUINT8 u1AfPause = 0;
    err |= entry.readEntry<MUINT8>(MTK_FOCUS_PAUSE, u1AfPause);
    output_param->pause_af = (u1AfPause != 0) ? true : false;

    MINT32 i4ImgoType = NSIspTuning::ERawType_Pure;
    err |= entry.readEntry<MINT32>(MTK_ISPHAL_IMGO_TYPE, i4ImgoType);
    output_param->imgo_type = i4ImgoType;

    MINT32 i4AETargetMode = 0;
    err |=
        entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_TARGET_MODE, i4AETargetMode);
    output_param->ae_target_mode = i4AETargetMode;
    output_param->is_mstream =
      (i4AETargetMode == MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR);

    MUINT8 u1MtkHdrMode = static_cast<MUINT8>(HDRMode::OFF);
    err |= entry.readEntry<MUINT8>(MTK_3A_HDR_MODE, u1MtkHdrMode);
    switch (static_cast<HDRMode>(u1MtkHdrMode)) {
      case HDRMode::VIDEO_ON:
        output_param->hdr_mode = 1;
        break;
      case HDRMode::VIDEO_AUTO:
        output_param->hdr_mode = 2;
        break;
      case HDRMode::ON:
      case HDRMode::OFF:
      case HDRMode::AUTO:
      default:
        output_param->hdr_mode = 0;
        break;
    }

    MUINT8 remosaic_enable = 0;
    if (!entry.readEntry<MUINT8>(MTK_HAL_REQUEST_REMOSAIC_ENABLE,
                                remosaic_enable)) {
      HAL_LLSD2_IF(remosaic_enable, "remosaic_enable: %d", remosaic_enable);
    }
    output_param->remosaic_enable = remosaic_enable;

    // parse MVHDR, MStreamHDR, StaggerHDR mode
    MINT32 i4MultiExpHDRMode = 0;
    err |= entry.readEntry<MINT32>(MTK_HDR_FEATURE_HDR_HAL_MODE,
                                   i4MultiExpHDRMode);
    output_param->multiexp_hdr_mode = i4MultiExpHDRMode;
    output_param->is_stagger =
      (i4MultiExpHDRMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER);

    // parse i4AEValidExp
    MINT32 i4AEValidExp = 0;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
                                   i4AEValidExp);
    output_param->ae_valid_exp = i4AEValidExp;

    // These tags are for algo pre-calc before reconfig
    MINT32 ae_target_mode_next =
      output_param->fast_switch_param.ae_target_mode_next;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_REQUEST_TARGET_MODE,
                                   ae_target_mode_next);
    if (ae_target_mode_next !=
        output_param->fast_switch_param.ae_target_mode_next) {
      HAL_LLSD1("MTK_3A_FEATURE_AE_REQUEST_TARGET_MODE(%d)",
                ae_target_mode_next);
      output_param->fast_switch_param.ae_target_mode_next = ae_target_mode_next;
    }

    MINT32 ae_valid_exp_next =
      output_param->fast_switch_param.ae_valid_exp_next;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_REQUEST_EXPOSURE_NUM,
                                   ae_valid_exp_next);
    if (ae_valid_exp_next !=
        output_param->fast_switch_param.ae_valid_exp_next) {
      HAL_LLSW1("MTK_3A_FEATURE_AE_REQUEST_EXPOSURE_NUM(%d)",
                ae_valid_exp_next);
      output_param->fast_switch_param.ae_valid_exp_next = ae_valid_exp_next;
    }

    MINT32 ae_sensor_mode_next =
      output_param->fast_switch_param.ae_sensor_mode_next;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_REQUEST_SENSOR_MODE,
                                   ae_sensor_mode_next);
    if (ae_sensor_mode_next !=
        output_param->fast_switch_param.ae_sensor_mode_next) {
      HAL_LLSW1("MTK_3A_FEATURE_AE_REQUEST_SENSOR_MODE(%d)",
                ae_sensor_mode_next);
      output_param->fast_switch_param.ae_sensor_mode_next = ae_sensor_mode_next;
    }

    MINT64 ae_sensor_feature_mode_next =
      output_param->fast_switch_param.ae_sensor_feature_mode_next;
    err |=
      entry.readEntry<MINT64>(MTK_3A_FEATURE_AE_REQUEST_SENSOR_FEATURE_MODE,
                              ae_sensor_feature_mode_next);
    if (ae_sensor_feature_mode_next !=
        output_param->fast_switch_param.ae_sensor_feature_mode_next) {
      HAL_LLSW1("MTK_3A_FEATURE_AE_REQUEST_SENSOR_FEATURE_MODE(%ld)",
                ae_sensor_feature_mode_next);
      output_param->fast_switch_param.ae_sensor_feature_mode_next =
        ae_sensor_feature_mode_next;
    }
    //

    if (!entry.readEntry<MUINT8>(MTK_3A_JPEGNODE_EXIST,
                                   jpeg_reprocessing)) {
      HAL_LLSD1("MTK_3A_JPEGNODE_EXIST (%d)", jpeg_reprocessing);
    }

    std::vector<int32_t> ae_exp_level;
    err |= entry.readEntries<int32_t>(MTK_3A_FEATURE_AE_EXPOSURE_LEVEL,
                                      ae_exp_level);
    output_param->ae_exp_level = std::move(ae_exp_level);

    // parse AIFlash flash control
    MINT32 flash_off = 0;
    err |= entry.readEntry<MINT32>(MTK_3A_FLASH_FORCE_OFF, flash_off);
    output_param->is_flash_force_off = flash_off;

    std::vector<int32_t> ae_sensor_fps_range;
    if (!entry.readEntries<int32_t>(MTK_3A_AE_SENSOR_FPS_RANGE,
                                    ae_sensor_fps_range) &&
        ae_sensor_fps_range.size() == 2) {
      output_param->ae_sensor_min_fps = ae_sensor_fps_range[0] * 1000;
      output_param->ae_sensor_max_fps = ae_sensor_fps_range[1] * 1000;
    }

    // parse APP mode
    MINT32 i4APPMode = MTK_FEATUREPIPE_PHOTO_PREVIEW;
    err |= entry.readEntry<MINT32>(MTK_FEATUREPIPE_APP_MODE, i4APPMode);
    output_param->app_mode = i4APPMode;

    MINT32 i4SubSampleSync = 0;
    err |=
        entry.readEntry<MINT32>(MTK_3A_SYNC_INFORMATION_REQ, i4SubSampleSync);
    output_param->subsample_sync_info = i4SubSampleSync;

    // parse stereo demoise mode
    MINT32 i4DenoiseMode = MTK_VSDOF_FEATURE_DENOISE_OFF;
    err |=
        entry.readEntry<MINT32>(MTK_STEREO_FEATURE_DENOISE_MODE, i4DenoiseMode);
    output_param->denoise_mode = i4DenoiseMode;

    MINT32 i4AwbValue = 0;
    err |=
        entry.readEntry<MINT32>(MTK_3A_FEATURE_AWB_REQUEST_VALUE, i4AwbValue);
    output_param->mwb_cct = i4AwbValue;

    NSCam::MSize target_size = {};
    err |=
        entry.readEntry<NSCam::MSize>(MTK_3A_ISP_MDP_TARGET_SIZE, target_size);
    output_param->target_size_w = target_size.w;
    output_param->target_size_h = target_size.h;

    MINT32 isp_fus_num = 0;
    err |= entry.readEntry<MINT32>(MTK_3A_ISP_FUS_NUM, isp_fus_num);
    output_param->isp_fus_num = isp_fus_num;

    entry.readEntry<int64_t>(MTK_TUNING_FEATURE_STREAMING_HINT,
                             output_param->tuning_feature);
    entry.readEntry<int64_t>(MTK_TUNING_FEATURE_CAPTURE_HINT,
                             output_param->tuning_feature_cap);
    entry.readEntry<int64_t>(MTK_SENSOR_FEATURE_MODE,
                             output_param->sensor_feature);

    // hal evc control
    int32_t ae_hal_exp_index = 0;
    err |= entry.readEntry<MINT32>(MTK_3A_AE_HAL_EXPOSURE_COMPENSATION,
                                   ae_hal_exp_index);
    output_param->ae_hal_exp_index = ae_hal_exp_index;

    // parse manual ev control
    int32_t frame_count = 0;
    int32_t frame_index = 0;
    err |= entry.readEntry<MINT32>(MTK_HAL_REQUEST_ADDITIONAL_TEST_FRAME_COUNT,
                                   frame_count);
    output_param->manual_ev_ctrl.frame_count = frame_count;

    err |= entry.readEntry<MINT32>(MTK_HAL_REQUEST_ADDITIONAL_TEST_FRAME_INDEX,
                                   frame_index);
    output_param->manual_ev_ctrl.frame_index = frame_index;

    if (frame_count) {
      int32_t ev_step = 0;
      int32_t ev_begin = 0;
      uint8_t ae_lock = 0;
      GET_PROP("vendor.debug.camera.additional.evstep", ev_step, 0);
      GET_PROP("vendor.debug.camera.additional.evbegin", ev_begin, 0);
      GET_PROP("vendor.debug.camera.additional.aelock", ae_lock, 0);
      if (ev_step && ev_begin) {
        output_param->manual_ev_ctrl.ev_step = (MFLOAT)ev_step / 10;
        output_param->manual_ev_ctrl.ev_begin = (MFLOAT)ev_begin / 10;
      }
      if (ae_lock)
        output_param->manual_ev_ctrl.ae_lock = ae_lock;
    }

    std::vector<MINT32> sensor_reconfig_list;
    output_param->fast_switch_param.is_seamless = false;
    if (!entry.readEntries<MINT32>(MTK_MULTICAM_SENSOR_RECONFIG_LIST,
                                   sensor_reconfig_list) &&
        sensor_reconfig_list.size() % 2 == 0) {
      int32_t multicam_sensor_status = 0;
      err |= entry.readEntry<MINT32>(MTK_MULTICAM_SENSOR_STREAMING_MODE,
                                     multicam_sensor_status);
      int32_t p1node_sensor_status = 0;
      err |= entry.readEntry<MINT32>(MTK_P1NODE_SENSOR_STATUS,
                                     p1node_sensor_status);
      if (!(multicam_sensor_status == MTK_MULTICAM_SENSOR_STREAMING_ON &&
            p1node_sensor_status == MTK_P1_SENSOR_STATUS_STREAMING)) {
        // if NOT resume frame, check if it's seamless.
        for (uint8_t i = 0; i < sensor_reconfig_list.size(); i += 2) {
          if (sensor_reconfig_list.at(i) == m_sensor_index) {
            if (sensor_reconfig_list.at(i + 1) !=
                output_param->fast_switch_param.sensor_mode) {
              output_param->fast_switch_param.sensor_mode =
                sensor_reconfig_list.at(i + 1);
              output_param->fast_switch_param.is_seamless = true;
              HAL_LLSD1("Seamless Switch: %d ",
                        output_param->fast_switch_param.sensor_mode);
            }
            break;
          }
        }
      }
    }

    MUINT8 seam_policy = MTK_SEAMLESS_SWITCH_POLICY_NON_ABANDON;
    FAST_SWITCH_PARSER(MUINT8, MTK_P1NODE_SEAMLESS_SWITCH_POLICY, seam_policy);

    MSize tg_size = {};
    if (!entry.readEntry<MSize>(MTK_HAL_REQUEST_SENSOR_SIZE, tg_size)) {
      if ((tg_size.w != output_param->fast_switch_param.tg_size.w) ||
          (tg_size.h != output_param->fast_switch_param.tg_size.h)) {
        output_param->fast_switch_param.tg_size = tg_size;
        HAL_LLSD1("MTK_HAL_REQUEST_SENSOR_SIZE: %d/%d ",
                  tg_size.w, tg_size.h);
      }
    }

    output_param->prolong_frame_length = 0;
    if (!entry.readEntry<MINT32>(MTK_HDR_PROLONG_FRAME_LENGTH,
                      output_param->prolong_frame_length)) {
      HAL_LLSD1("MTK_HDR_PROLONG_FRAME_LENGTH from in-hal %d",
              output_param->prolong_frame_length);
    }

    uint8_t is_hqc = 0;
    if (!entry.readEntry<MUINT8>(MTK_HAL_REQUEST_HIGH_QUALITY_CAP,
                                is_hqc)) {
      HAL_LLSD2_IF(is_hqc, "is_hqc: %d", is_hqc);
    }
    output_param->is_hqc = is_hqc;

    int32_t sensor_rgbw_mode = -1;
    if (!entry.readEntry<int32_t>(MTK_SENSOR_RGBW_MODE, sensor_rgbw_mode)) {
      HAL_LLSD1("MTK_SENSOR_RGBW_MODE: %d", sensor_rgbw_mode);
    }
    output_param->sensor_rgbw_mode = sensor_rgbw_mode;

    uint8_t force_3a_calc_done = 0;
    if (!entry.readEntry<uint8_t>(MTK_3A_FORCE_CALCULATION_DONE,
                                  force_3a_calc_done)) {
      HAL_LLSD1("MTK_3A_FORCE_CALCULATION_DONE: %d", force_3a_calc_done);
    }
    output_param->force_3a_calc_done = force_3a_calc_done;

    return err;
  });

  return true;
}

bool MetadataHelper::convertToRequest(
    const mtk_hal3a_metaset& input_metaset,
    mtk_hal3a_metaset* output_metaset,
    mtk_3a_param* output_param,
    mtk_sync3a_control_info* output_sync3a_control_info) {
  const IMetadata& _halmeta = input_metaset.halMeta;
  const IMetadata& _appmeta = input_metaset.appMeta;

  uint8_t override_3a = (OVERRIDE_AE | OVERRIDE_AWB | OVERRIDE_AF);
  uint32_t region_debug_log = g_debug_log & METADATA_LOG_REGION;
  uint32_t perframe_debug_log = g_debug_log & METADATA_LOG_PERFRAME;

  // reset control
  resetRequest(*output_param);

  std::vector<mtk_3a_modified_meta> modified_meta_list;
  MUINT8 jpeg_reprocessing = 0;

  MRect scaler_crop_rect;
  MRectF scaler_crop_rect_f;
  bool has_tg_crop = QUERY_ENTRY_SINGLE_BY_IDX(
    _halmeta, MTK_SENSOR_SCALER_CROP_REGION, &scaler_crop_rect_f.p.x, 0);
  has_tg_crop = QUERY_ENTRY_SINGLE_BY_IDX(
    _halmeta, MTK_SENSOR_SCALER_CROP_REGION, &scaler_crop_rect_f.p.y, 1);
  has_tg_crop = QUERY_ENTRY_SINGLE_BY_IDX(
    _halmeta, MTK_SENSOR_SCALER_CROP_REGION, &scaler_crop_rect_f.s.w, 2);
  has_tg_crop = QUERY_ENTRY_SINGLE_BY_IDX(
    _halmeta, MTK_SENSOR_SCALER_CROP_REGION, &scaler_crop_rect_f.s.h, 3);
  scaler_crop_rect = scaler_crop_rect_f.toMRect();
  if (!has_tg_crop) {
    QUERY_ENTRY_SINGLE(_appmeta, MTK_SCALER_CROP_REGION, &scaler_crop_rect);
    HAL_LLSW0("No TG crop, use active crop(%d,%d,%d,%d)",
              scaler_crop_rect.p.x, scaler_crop_rect.p.y,
              scaler_crop_rect.s.w, scaler_crop_rect.s.h);
  }

  MUINT8 u1RepeatTag = 0;
  QUERY_ENTRY_SINGLE(_halmeta, MTK_HAL_REQUEST_REPEAT, &u1RepeatTag);
  output_param->repeat_tag = (u1RepeatTag != 0) ? true : false;

  convertToRequestHalMeta(input_metaset, output_metaset, output_param,
                          output_sync3a_control_info, jpeg_reprocessing);
  convertToRequestAppMeta(input_metaset, output_metaset, output_param,
                          output_sync3a_control_info, override_3a,
                          modified_meta_list);

  // control mode and scene mode
  handleCtrlAndSceneMode(override_3a, output_param);

  /**************************************************
   *            HAL Metadata - part2
   **************************************************/
  // MTK_3A_PRV_CROP_REGION is TG domain
  mtk_3a_area& area = output_param->prv_crop_region;
  MRect prv_crop_rect_tg_domain;
  // convert (offset + width + height) to (left + top + right + bottom)
  mtk_3a_area scaler_crop_area;
  scaler_crop_area.left = scaler_crop_rect.p.x;
  scaler_crop_area.top = scaler_crop_rect.p.y;
  scaler_crop_area.right = scaler_crop_rect.p.x + scaler_crop_rect.s.w;
  scaler_crop_area.bottom = scaler_crop_rect.p.y + scaler_crop_rect.s.h;
  if (QUERY_ENTRY_SINGLE(_halmeta, MTK_3A_PRV_CROP_REGION,
                         &prv_crop_rect_tg_domain)) {
    area.left = prv_crop_rect_tg_domain.p.x;
    area.top = prv_crop_rect_tg_domain.p.y;
    area.right = prv_crop_rect_tg_domain.p.x + prv_crop_rect_tg_domain.s.w;
    area.bottom = prv_crop_rect_tg_domain.p.y + prv_crop_rect_tg_domain.s.h;
    HAL_LLSD2_IF(region_debug_log, "3A CROP region tg domain(%d,%d,%d,%d)",
                 output_param->prv_crop_region.left,
                 output_param->prv_crop_region.top,
                 output_param->prv_crop_region.right,
                 output_param->prv_crop_region.bottom);

    output_param->prv_crop_normalize_region = scaler_crop_area;
    HAL_LLSD2_IF(region_debug_log, "SCL CROP(%d,%d,%d,%d)",
                 output_param->prv_crop_normalize_region.left,
                 output_param->prv_crop_normalize_region.top,
                 output_param->prv_crop_normalize_region.right,
                 output_param->prv_crop_normalize_region.bottom);
  } else {
    if ((output_param->prv_crop_normalize_region.left !=
         scaler_crop_area.left) ||
        (output_param->prv_crop_normalize_region.top != scaler_crop_area.top) ||
        (output_param->prv_crop_normalize_region.right !=
         scaler_crop_area.right) ||
        (output_param->prv_crop_normalize_region.bottom !=
         scaler_crop_area.bottom)) {
      output_param->prv_crop_normalize_region = scaler_crop_area;
      // crop info for AE, AF
      if (has_tg_crop) {
        area = scaler_crop_area;
      } else {
        area = transformArea(scaler_crop_area);
        HAL_LLSD1("Crop after transform(%d,%d,%d,%d)",
                  area.left, area.top, area.right, area.bottom);
        area = _clipArea(m_tg_width, m_tg_height, area);
      }
      HAL_LLSD2_IF(
          region_debug_log, "AE SCL CROP(%d,%d,%d,%d) AF SCL CROP(%d,%d,%d,%d)",
          output_param->prv_crop_region.left, output_param->prv_crop_region.top,
          output_param->prv_crop_region.right,
          output_param->prv_crop_region.bottom, area.left, area.top, area.right,
          area.bottom);
    }
  }

  // ----------------------Vendor tag---------------------------
  convertVendorTagToRequest(input_metaset, output_param);

  /**************************************************
   *            Control of Multi-Camera
   **************************************************/
  if (g_enable_multicam)
    convertToStereoRequest(input_metaset, output_param,
                           output_sync3a_control_info);

  /**************************************************
   *            Re-process of control
   **************************************************/
  handleRequest(output_param);
  AePolicy::handleRequest(output_param);

  /**************************************************
   *            Print log
   **************************************************/
  printRequest(input_metaset, *output_param, *output_sync3a_control_info);

  /**************************************************
   *            clone metadata
   **************************************************/

  output_metaset->appMeta = input_metaset.appMeta;
  output_metaset->halMeta = input_metaset.halMeta;
  if (!u1RepeatTag) {
    if (jpeg_reprocessing) {
      output_metaset->appMeta.remove(MTK_JPEG_THUMBNAIL_SIZE);
      output_metaset->appMeta.remove(MTK_JPEG_ORIENTATION);
    }

    // Update appMeta changed by 3A
    for (size_t k = 0; k < modified_meta_list.size(); k++)
      output_metaset->appMeta.update(modified_meta_list[k].tag,
                                     modified_meta_list[k].entry);
  }

  return true;
}

bool MetadataHelper::convertToPartialMetaset2A(const uint64_t request_id,
    const mtk_hal3a_partial_result& partial_result, IMetadata& app_meta) {
  if ( (partial_result.convert_partial_result_option &
        MTK_3A_FEATURE_TURN_ON_CONVERT_2A_PARTIAL_RESULT)
        != MTK_3A_FEATURE_TURN_ON_CONVERT_2A_PARTIAL_RESULT )
    return false;
  //----------------------- app meta -----------------------
  app_meta.burstWrite([&](IMetadata::BurstEntry& entry) {
    // AE
    entry.writeEntry<MINT32>(MTK_HDR_FEATURE_AE_SMOOTH_RESULT,
          partial_result.ae_seamless_smooth_result);
  });
  HAL_LLSD1("(#%#lx) Done AeHdrSmooth(%d)", request_id,
             partial_result.ae_seamless_smooth_result);

  {
    std::lock_guard<std::mutex> autoLock(m_early_callback_lock);
    if (m_early_callback_2A_status.find(request_id) ==
        m_early_callback_2A_status.end()) {
      m_early_callback_2A_status.insert(request_id);
    }
  }
  return true;
}

bool MetadataHelper::convertToPartialMetasetAF(const uint64_t request_id,
    const mtk_hal3a_partial_result& partial_result, IMetadata& app_meta) {
  if ( (partial_result.convert_partial_result_option &
        MTK_3A_FEATURE_TURN_ON_CONVERT_AF_PARTIAL_RESULT)
        != MTK_3A_FEATURE_TURN_ON_CONVERT_AF_PARTIAL_RESULT )
    return false;
  //----------------------- app meta -----------------------
  app_meta.burstWrite([&](IMetadata::BurstEntry& entry) {
    if (partial_result.af_trigger == MTK_CONTROL_AF_TRIGGER_START
        && (request_id & 0xFFFFFFFF) > 0) {
      // AF
      entry.writeEntry<MUINT8>(MTK_CONTROL_AF_STATE, partial_result.af_state);
    }
  });

  {
    std::lock_guard<std::mutex> autoLock(m_early_callback_lock);
    if (m_early_callback_AF_status.find(request_id) ==
        m_early_callback_AF_status.end()) {
      m_early_callback_AF_status.insert(request_id);
    }
  }
  return true;
}

void MetadataHelper::removePartialMetasetAppTag(const uint64_t request_id,
    const int32_t convert_partial_result_option, IMetadata& app_meta) {
  removePartialMetasetAppTag2A(request_id, convert_partial_result_option,
      app_meta);
  removePartialMetasetAppTagAF(request_id, convert_partial_result_option,
      app_meta);
}

void MetadataHelper::removePartialMetasetAppTag2A(const uint64_t request_id,
    const int32_t convert_partial_result_option, IMetadata& app_meta) {
  if ( (convert_partial_result_option &
        MTK_3A_FEATURE_TURN_ON_CONVERT_2A_PARTIAL_RESULT)
        != MTK_3A_FEATURE_TURN_ON_CONVERT_2A_PARTIAL_RESULT )
    return;
  //----------------------- 2A meta -----------------------
  {
    std::lock_guard<std::mutex> autoLock(m_early_callback_lock);
    auto iter = m_early_callback_2A_status.find(request_id);
    if (iter != m_early_callback_2A_status.end()) {
      m_early_callback_2A_status.erase(iter);
    }
  }
}

void MetadataHelper::removePartialMetasetAppTagAF(const uint64_t request_id,
    const int32_t convert_partial_result_option, IMetadata& app_meta) {
  if ( (convert_partial_result_option &
        MTK_3A_FEATURE_TURN_ON_CONVERT_AF_PARTIAL_RESULT)
        != MTK_3A_FEATURE_TURN_ON_CONVERT_AF_PARTIAL_RESULT )
    return;
  //----------------------- AF meta -----------------------
  {
    std::lock_guard<std::mutex> autoLock(m_early_callback_lock);
    auto iter = m_early_callback_AF_status.find(request_id);
    if (iter != m_early_callback_AF_status.end()) {
      app_meta.remove(MTK_CONTROL_AF_STATE);
      m_early_callback_AF_status.erase(iter);
    }
  }
}

bool MetadataHelper::convertToMetaset(const uint64_t request_id,
                                      const mtk_3a_frame_info& frame_info,
                                      const mtk_3a_result& result,
                                      const bool is_hqc,
                                      mtk_hal3a_metaset* const output_metaset) {
  uint32_t perframe_debug_log = g_debug_log & METADATA_LOG_PERFRAME;
  // MTK_CONTROL_AE_STATE
  // Overwrite AE state when pre flash stage
  auto orig_ae_state = result.ae_result.ae_state;
  auto is_hack_ae_state = frame_info.flash_ctrl_policy.is_hack_ae_state;
  auto hack_ae_state = frame_info.flash_ctrl_policy.hack_ae_state;
  MUINT8 ae_state = is_hack_ae_state? hack_ae_state : orig_ae_state;

  // Overwrite AF state
  auto orig_af_state = result.af_result.af_state;
  // auto is_hack_af_state = frame_info.af_ctrl_policy.is_hack_af_state;
  // auto hack_af_state = frame_info.af_ctrl_policy.hack_af_state;
  // MUINT8 af_state = is_hack_af_state ? hack_af_state : orig_af_state;
  MUINT8 af_state = result.af_result.af_state;
  //
  MINT32 flashlight_by_flash = frame_info.flash_ctrl_policy.flashlight_by_flash;
  MINT64 exposure_time = result.standard_exif.exposure_time;
  MINT32 iso_speed = result.standard_exif.iso_speed;
  MUINT8 sub_flash_state = frame_info.flash_ctrl_policy.sub_flash_state;
  MUINT8 flash_state = frame_info.flash_ctrl_policy.flash_state;
  MUINT8 flash_type = frame_info.flash_ctrl_policy.flash_type;
  MUINT8 face_num = frame_info.r_3a_param.face_num;
  int32_t sensor_rgbw_mode = frame_info.r_3a_param.sensor_rgbw_mode;
  //
  MUINT8 atms_flash_type =
      (flash_type == kPreFlash)
          ? NSIspTuning::EFlash_PreFlash
          : ((flash_type == kMainFlash) || (flash_type == kAiFlashMainFlash) ||
             (flash_type == kSlowSyncMainFlash))
                ? NSIspTuning::EFlash_MainFlash
                : (flash_type == kTorchFlash) ? NSIspTuning::EFlash_Torch
                                              : NSIspTuning::EFlash_No;
  MUINT8 atms_fd = face_num > 0 ? NSIspTuning::EFaceDetection_Yes
                                : NSIspTuning::EFaceDetection_No;
  //
  //----------------------- app meta -----------------------
  output_metaset->appMeta.burstWrite([&](IMetadata::BurstEntry& entry) {
    entry.writeEntry<MFLOAT>(MTK_LENS_APERTURE, m_3a_static_info.f_number);
    entry.writeEntry<MFLOAT>(MTK_LENS_FOCAL_LENGTH,
                             m_3a_static_info.focus_length);
    // AE
    entry.writeEntry<MUINT8>(MTK_CONTROL_AE_STATE, ae_state);
    entry.writeEntry<MINT64>(MTK_SENSOR_EXPOSURE_TIME,
                             result.ae_result.sensor_exposure_time);
    entry.writeEntry<MINT64>(MTK_SENSOR_FRAME_DURATION,
                             result.ae_result.sensor_frame_duration);
    entry.writeEntry<MINT32>(MTK_SENSOR_SENSITIVITY,
                             result.ae_result.sensor_sensitivity);
    entry.writeEntry<MFLOAT>(MTK_SENSOR_GREEN_SPLIT, 0.0f);
    // AF
    entry.writeEntry<MUINT8>(MTK_CONTROL_AF_STATE, af_state);
    entry.writeEntry<MUINT8>(MTK_LENS_STATE, result.af_result.lens_state);
    entry.writeEntry<MFLOAT>(MTK_LENS_FOCUS_DISTANCE,
                             result.af_result.lens_focus_distance);
    entry.writeEntries<MFLOAT>(MTK_LENS_FOCUS_RANGE,
                               result.af_result.lens_focus_range.data(),
                               kNumLensFocusRange);
    entry.writeEntry<MINT32>(MTK_3A_FEATURE_AF_ZOOM_RATIO_VALUE,
                             result.af_result.lens_zoom_ratio);
    entry.writeEntry<MINT32>(MTK_3A_FEATURE_AF_ZOOM_STOP,
                             result.af_result.lens_zoom_stop);
    // AWB
    entry.writeEntry<MUINT8>(MTK_CONTROL_AWB_STATE,
                             result.awb_result.awb_state);
    MRational neutral_color[3];
    for (int32_t k = 0; k < 3; k++) {
      neutral_color[k].denominator = result.awb_result.awb_gain[k];
      neutral_color[k].numerator = result.awb_result.awb_gain_scale_uint;
    }
    entry.writeEntries<MRational>(MTK_SENSOR_NEUTRAL_COLOR_POINT, neutral_color,
                                  3);
    entry.writeEntry<MUINT8>(MTK_COLOR_CORRECTION_ABERRATION_MODE,
                             MTK_COLOR_CORRECTION_ABERRATION_MODE_OFF);
    entry.writeEntries<MFLOAT>(MTK_COLOR_CORRECTION_GAINS,
                               result.awb_result.color_correct_gain.data(),
                               kMaxColorGainsCount);
    entry.writeEntry<MINT32>(MTK_3A_FEATURE_AWB_COLOR_TEMPERATURE,
                             result.awb_result.awb_color_temperature);
    // Flash
    entry.writeEntry<MUINT8>(MTK_FLASH_STATE, flash_state);
    entry.writeEntry<MUINT8>(MTK_FLASH_FEATURE_ALGO_VERSION,
                             result.flash_result.algo_version);
    // Flicker
    entry.writeEntry<MUINT8>(MTK_STATISTICS_SCENE_FLICKER,
                             result.flk_result.flicker_state);

    //----------------------- vendor tag -----------------------
    // AE
    entry.writeEntry<MINT32>(MTK_HDR_FEATURE_HDR_DETECTION_RESULT,
                             result.ae_result.auto_hdr_result);
    entry.writeEntry<MINT32>(MTK_3A_FEATURE_AE_SENSOR_GAIN_VALUE,
                             result.ae_result.sensor_gain);
    entry.writeEntry<MINT32>(MTK_3A_FEATURE_AE_ISP_GAIN_VALUE,
                             result.ae_result.isp_gain);
    entry.writeEntry<MINT32>(MTK_3A_FEATURE_AE_LUX_INDEX_VALUE,
                             result.ae_result.lux_index);
    MUINT8 ae_metering_mode[3] = {0, 1, 2};
    entry.writeEntries<MUINT8>(MTK_3A_FEATURE_AE_AVAILABLE_METERING,
                               ae_metering_mode, 3);
    // AF
    // AWB
    entry.writeEntries<MINT32>(MTK_3A_FEATURE_AWB_AVAILABL_RANGE,
                               result.awb_result.awb_available_range.data(),
                               kNumAwbRange);
    entry.writeEntry<MINT32>(MTK_3A_FEATURE_AWB_CCT,
                             result.flash_result.panel_rgb);
    // Flash
    entry.writeEntry<MINT32>(MTK_FLASH_FEATURE_CALIBRATION_STATE,
                             result.flash_result.flash_cali_state);
    entry.writeEntry<MINT32>(MTK_FLASH_FEATURE_CALIBRATION_RESULT,
                             result.flash_result.flash_cali_result);
    entry.writeEntry<MUINT8>(MTK_FLASH_FEATURE_CUSTOMIZED_RESULT,
                             sub_flash_state);
  });

  // convert AE/AF/AWB ROI
  convertROI(result.ae_result.area, output_metaset, MTK_3A_FEATURE_AE_ROI);
  convertROI(result.af_result.area, output_metaset, MTK_3A_FEATURE_AF_ROI);
  convertROI(result.awb_result.area, output_metaset, MTK_3A_FEATURE_AWB_ROI);

  int32_t lsc_data_size = result.shading_result.lsc_data.size();
  //
  output_metaset->halMeta.burstWrite([&](IMetadata::BurstEntry& entry) {
    // HQC
    if (is_hqc) {
      entry.writeEntry<MBOOL>(MTK_3A_HIGH_QUALITY_CAPTURE, MTRUE);
      entry.writeEntry<MINT64>(MTK_3A_HIGH_QUALITY_CAPTURE_P2_ID, request_id);
    }
    // AE
    UPDATE_MEMORY(entry, MTK_3A_AE_PERFRAME_RESULT,
                  result.ae_result.perframe_output);
    entry.writeEntry<MINT32>(MTK_ANALOG_GAIN, result.ae_result.sensor_gain);
    entry.writeEntry<MINT32>(MTK_3A_AE_ZSL_STABLE,
                             result.ae_result.i4AESoftStable);
    entry.writeEntry<MINT32>(MTK_REAL_LV, result.ae_result.ae_real_lv_x10);
    // update MStream/Stagger AE exposure array for EIS
    std::vector<int64_t> exp_vec;
    exp_vec.resize(AE_EXP_MODE_MAX_T);
    const ae_exposure_setting* exp_array = result.ae_result.ae_exp_table.table;
    for (uint32_t i = 0; i < AE_EXP_MODE_MAX_T; i++) {
      exp_vec[i] = static_cast<int64_t>(exp_array[i].exposure_ns);
    }
    entry.writeEntries<MINT64>(MTK_VHDR_MULTIFRAME_EXPOSURE_TIME,
                               exp_vec.data(), AE_EXP_MODE_MAX_T);
    entry.writeEntry<MBOOL>(MTK_MULTI_CAM_3AAE_DISPLAY_INVALID,
                             result.ae_result.bDisplayInvalid);
    // AF
    UPDATE_MEMORY(entry, MTK_3A_AF_PERFRAME_RESULT,
                  result.af_result.perframe_output);
    UPDATE_MEMORY(entry, MTK_3A_PD_PERFRAME_RESULT,
                  result.afasst_result.pd_perframe_output);
    // AF add lens position to draw ID
    entry.writeEntry<MINT32>(MTK_3A_AF_LENS_POSITION,
                             result.af_result.lens_position);
    entry.writeEntry<MINT32>(MTK_3A_PD_INFO,
                             result.afasst_result.pd_info);
    // Sensor
    entry.writeEntry<MINT32>(MTK_3A_FLICKER_RESULT,
                             (result.sensor_result.flicker_status +
                              10 * result.sensor_result.flicker_confidence));
    entry.writeEntry<MINT32>(MTK_3A_FLICKER_RATIO,
                             result.sensor_result.flicker_ac_dc_ratio_x100);
    entry.writeEntry<MINT32>(MTK_3A_FLICKER_FREQUENCY,
                             result.sensor_result.flicker_frequency);
    // AWB
    UPDATE_MEMORY(entry, MTK_3A_AWB_PERFRAME_RESULT,
                  result.awb_result.perframe_output);

    HAL_LLSD2_IF(perframe_debug_log,
        "(#%lx) Debug Perframe AWBInfo full_gain(%d/%d/%d), "
        "pref_gain(%d/%d/%d), nopref_gain(%d/%d/%d)", request_id,
        result.awb_result.perframe_output.full_gain.r_x512,
        result.awb_result.perframe_output.full_gain.g_x512,
        result.awb_result.perframe_output.full_gain.b_x512,
        result.awb_result.perframe_output.pref_gain.r_x512,
        result.awb_result.perframe_output.pref_gain.g_x512,
        result.awb_result.perframe_output.pref_gain.b_x512,
        result.awb_result.perframe_output.nopref_gain.r_x512,
        result.awb_result.perframe_output.nopref_gain.g_x512,
        result.awb_result.perframe_output.nopref_gain.b_x512);

    entry.writeEntry<MINT32>(MTK_AWB_RGAIN, result.awb_result.awb_gain[0]);
    entry.writeEntry<MINT32>(MTK_AWB_GGAIN, result.awb_result.awb_gain[1]);
    entry.writeEntry<MINT32>(MTK_AWB_BGAIN, result.awb_result.awb_gain[2]);
    // Flash
    UPDATE_MEMORY(entry, MTK_3A_FLASH_PERFRAME_RESULT,
                  result.flash_result.perframe_output);
    // Image Orientation
    entry.writeEntry<MINT32>(MTK_IMG_ORIENTATION,
                             (MINT32)frame_info.r_3a_param.img_orientation);
    // Shading
    if (result.shading_result.lsc_data.array()) {
      entry.writeEntry<IMetadata::Memory>(MTK_LSC_TBL_DATA,
        result.shading_result.lsc_data);
    }

    if (sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL) {
      // W path
      if (result.shading_result.lsc_data_w.array()) {
        entry.writeEntry<IMetadata::Memory>(MTK_LSC_W_TBL_DATA,
          result.shading_result.lsc_data_w);
      }
    }

    // LTM
    if (result.tone_result.ltm_data.array()) {
      entry.writeEntry<IMetadata::Memory>(MTK_LTM_DATA,
        result.tone_result.ltm_data);
    }

    if (sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL) {
      // W path
      if (result.tone_result.ltm_data_w.array()) {
        entry.writeEntry<IMetadata::Memory>(MTK_LTM_DATA_W,
          result.tone_result.ltm_data_w);
      }
    }
  });

  // DNG
  NS3Av3::IDngInfo* p_dng_info =
      NS3Av3::IDngInfo::getInstance(LOG_TAG, m_sensor_index);
  if (p_dng_info) {
    {
      IMetadata r_dng_meta = {};
      int32_t sensor_sensitivity = result.ae_result.sensor_sensitivity;
      r_dng_meta = p_dng_info->getDynamicNoiseProfile(sensor_sensitivity);
      output_metaset->appMeta += r_dng_meta;
    }

    MUINT8 shading_mode = MTK_SHADING_MODE_OFF;
    MUINT8 shading_map_mode = MTK_STATISTICS_LENS_SHADING_MAP_MODE_OFF;
    QUERY_ENTRY_SINGLE(output_metaset->appMeta, MTK_SHADING_MODE,
                       &shading_mode);
    QUERY_ENTRY_SINGLE(output_metaset->appMeta,
                       MTK_STATISTICS_LENS_SHADING_MAP_MODE, &shading_map_mode);
    if (shading_map_mode != MTK_STATISTICS_LENS_SHADING_MAP_MODE_OFF) {
      IMetadata r_dng_meta = {};
      r_dng_meta = p_dng_info->getShadingMapFromMem(shading_mode,
                      result.shading_result.lsc_data);
      output_metaset->appMeta += r_dng_meta;
    }
  }

  // Exif
  uint32_t debug_3a_size = 0;
  uint32_t debug_isp_size = 0;
  uint32_t debug_daulcam_size = 0;

  // Check is exif needed
  if (frame_info.r_3a_param.get_exif) {
    IMetadata metaExif;
    MINT32 ret = 0;
    ret = QUERY_ENTRY_SINGLE(output_metaset->halMeta, MTK_3A_EXIF_METADATA,
                             &metaExif);
    // flash
    MUINT8 ae_mode = 0;
    MUINT8 flash_mode = 0;
    MUINT8 flash_state = 0;
    ret = QUERY_ENTRY_SINGLE(output_metaset->appMeta, MTK_CONTROL_AE_MODE,
                             &ae_mode);
    ret = QUERY_ENTRY_SINGLE(output_metaset->appMeta, MTK_FLASH_MODE,
                             &flash_mode);
    ret = QUERY_ENTRY_SINGLE(output_metaset->appMeta, MTK_FLASH_STATE,
                             &flash_state);
    metaExif.burstWrite([&](IMetadata::BurstEntry& entry) {
      // standard exif
      entry.writeEntry<MINT32>(MTK_3A_EXIF_AWB_MODE,
                               result.standard_exif.awb_mode);
      entry.writeEntry<MINT32>(MTK_3A_EXIF_LIGHT_SOURCE,
                               result.standard_exif.light_source);
      entry.writeEntry<MINT32>(MTK_3A_EXIF_EXP_PROGRAM,
                               result.standard_exif.exposure_program);
      entry.writeEntry<MINT32>(MTK_3A_EXIF_SCENE_CAP_TYPE,
                               result.standard_exif.scene_cap_type);
      entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_LIGHT_TIME_US,
                               flashlight_by_flash);
      entry.writeEntry<MINT32>(MTK_3A_EXIF_AE_METER_MODE,
                               result.standard_exif.ae_meter_mode);
      entry.writeEntry<MINT32>(MTK_3A_EXIF_AE_EXP_BIAS,
                               result.standard_exif.ae_exp_bias);
      entry.writeEntry<MINT64>(MTK_3A_EXIF_CAP_EXPOSURE_TIME, exposure_time);
      entry.writeEntry<MINT32>(MTK_3A_EXIF_AE_ISO_SPEED, iso_speed);
      entry.writeEntry<MINT32>(MTK_3A_EXIF_AE_BRIGHTNESS_VALUE,
                               result.standard_exif.ae_brightness_value);
      // lens from static metadata
      entry.writeEntry<MINT32>(MTK_3A_EXIF_FNUMBER,
                               m_3a_static_info.f_number * 1000);
      entry.writeEntry<MINT32>(MTK_3A_EXIF_FOCAL_LENGTH,
                               m_3a_static_info.focus_length * 1000);

      if (flash_state == MTK_FLASH_STATE_FIRED ||
          flash_state == MTK_FLASH_STATE_PARTIAL) {
        entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_FIRING_STATUS,
                                 MTK_3A_EXIF_FLASH_FIRING_STATUS_FIRED);
      } else if (flashlight_by_flash != 0) {
        entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_FIRING_STATUS,
                                 MTK_3A_EXIF_FLASH_FIRING_STATUS_FIRED);
      } else {
        entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_FIRING_STATUS,
                                 MTK_3A_EXIF_FLASH_FIRING_STATUS_NOT_FIRED);
      }

      if (ae_mode == MTK_CONTROL_AE_MODE_ON_AUTO_FLASH) {
        entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_MODE,
                                 MTK_3A_EXIF_FLASH_MODE_AUTO);
      } else if (ae_mode == MTK_CONTROL_AE_MODE_ON_ALWAYS_FLASH ||
                 ((ae_mode == MTK_CONTROL_AE_MODE_ON ||
                   ae_mode == MTK_CONTROL_AE_MODE_OFF) &&
                  (flash_mode == MTK_FLASH_MODE_TORCH ||
                   flash_mode == MTK_FLASH_MODE_SINGLE))) {
        entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_MODE,
                                 MTK_3A_EXIF_FLASH_MODE_COMPULSORY_FIRING);
      } else {
        entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_MODE,
                                 MTK_3A_EXIF_FLASH_MODE_COMPULSORY_SUPPRESSION);
      }

      if (m_3a_static_info.flash_avalible == MTK_FLASH_INFO_AVAILABLE_TRUE) {
        entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_FUNCTION,
                                 MTK_3A_EXIF_FLASH_FUNCTION_SUPPORT);
      } else if (m_3a_static_info.sub_flash_enable == 1) {
        entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_FUNCTION,
                                 MTK_3A_EXIF_FLASH_FUNCTION_SUPPORT);
      } else {
        entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_FUNCTION,
                                 MTK_3A_EXIF_FLASH_FUNCTION_NOT_SUPPORT);
      }

      // Currently not supported
      entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_RETURN_DETECTION,
                               MTK_3A_EXIF_FLASH_RETURN_DETECTION_NOT_SUPPORT);
      entry.writeEntry<MINT32>(MTK_3A_EXIF_FLASH_REDEYE,
                               MTK_3A_EXIF_FLASH_REDEYE_NOT_SUPPORT);

      // debug info
      if (result.debug_3a_info && result.debug_isp_info) {
        entry.writeEntry<MINT32>(MTK_3A_EXIF_DBGINFO_AAA_KEY, AAA_DEBUG_KEYID);
        entry.writeEntry<MINT32>(MTK_3A_EXIF_DBGINFO_SDINFO_KEY,
                                 DEBUG_SHAD_TABLE_KEYID);
        entry.writeEntry<MINT32>(MTK_3A_EXIF_DBGINFO_ISP_KEY, ISP_DEBUG_KEYID);

        UPDATE_MEMORY(entry, MTK_3A_EXIF_DBGINFO_AAA_DATA,
                      *result.debug_3a_info);
        UPDATE_MEMORY(entry, MTK_3A_EXIF_DBGINFO_ISP_DATA,
                      *result.debug_isp_info);
      }
    });

    UPDATE_ENTRY_SINGLE(&output_metaset->halMeta, MTK_3A_EXIF_METADATA,
                        metaExif);
    UPDATE_ENTRY_SINGLE<MUINT8>(&output_metaset->halMeta,
                                MTK_HAL_REQUEST_REQUIRE_EXIF, 1);
  }

  HAL_LLSD1(
      "(#%#lx) Done (State:Ae,Af,Awb,Flash,Flk)(%d->%d,%d->%d,%d,%d,%d) "
      "RSS(%d) is_hqc(%d) ExpTime(%ld) FrmDuration(%ld) ISO(%d) "
      "BvTrig(%d) DisplayInvalid(%d) LscSize(%d) "
      "(EXIF:3A,Isp,Daul)(%d,%d,%d), (StdEXIF:flash/exp/iso)(%d/%ld/%d)"
      "SubFlash: state(%d)  CCG(%f/%f/%f/%f) i4AESoftStable(%d)",
      request_id, orig_ae_state, ae_state, orig_af_state, af_state,
      result.awb_result.awb_state, flash_state, result.flk_result.flicker_state,
      m_3a_static_info.rolling_shutter_skew, is_hqc,
      result.ae_result.sensor_exposure_time,
      result.ae_result.sensor_frame_duration,
      result.ae_result.sensor_sensitivity, result.flash_result.flash_bv_trigger,
      result.ae_result.bDisplayInvalid,
      lsc_data_size, debug_3a_size, debug_isp_size, debug_daulcam_size,
      flashlight_by_flash, exposure_time, iso_speed, sub_flash_state,
      result.awb_result.color_correct_gain[0],
      result.awb_result.color_correct_gain[1],
      result.awb_result.color_correct_gain[2],
      result.awb_result.color_correct_gain[3], result.ae_result.i4AESoftStable);
  return true;
}

bool MetadataHelper::convertToConfigRequest(
    const v1_0::mtk_hal3a_config& input_config,
    mtk_sync3a_config* output_sync3a_config) {
  const IMetadata& _appmeta = input_config.appMeta;

  int32_t feature_mode = kMULTI_CAM_FEATURE_MODE_ZOOM;
  QUERY_ENTRY_SINGLE(_appmeta, MTK_MULTI_CAM_FEATURE_MODE, &feature_mode);
  switch (feature_mode) {
    case MTK_MULTI_CAM_FEATURE_MODE_ZOOM:
      output_sync3a_config->feature_mode = kMULTI_CAM_FEATURE_MODE_ZOOM;
      break;
    case MTK_MULTI_CAM_FEATURE_MODE_VSDOF:
      output_sync3a_config->feature_mode = kMULTI_CAM_FEATURE_MODE_VSDOF;
      break;
    case MTK_MULTI_CAM_FEATURE_MODE_DENOISE:
      output_sync3a_config->feature_mode = kMULTI_CAM_FEATURE_MODE_DENOISE;
      break;
    default:
      output_sync3a_config->feature_mode = kMULTI_CAM_FEATURE_MODE_ZOOM;
      break;
  }

  return true;
}

bool MetadataHelper::convertToConfigRequest(
    const v1_0::mtk_hal3a_config& input_config,
    v1_0::mtk_3a_config* const output_config,
    mtk_sync3a_config* output_sync3a_config) {
  const IMetadata& _halmeta = input_config.halMeta;
  const IMetadata& _appmeta = input_config.appMeta;

  _halmeta.burstRead([&](const IMetadata::BurstEntry& entry) {
    MINT32 ae_target_mode = 0;
    if (entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_TARGET_MODE,
                                ae_target_mode)) {
      HAL_LLSE1("query MTK_3A_FEATURE_AE_TARGET_MODE Fail !!");
    }
    output_config->ae_target_mode = ae_target_mode;

    output_config->isp_fus_num = 0;
    if (entry.readEntry<int32_t>(MTK_3A_ISP_FUS_NUM,
                                 output_config->isp_fus_num)) {
      HAL_LLSE1("query MTK_3A_ISP_FUS_NUM Fail !!");
    }

    std::vector<int32_t> ae_sensor_fps_range;
    if (!entry.readEntries<int32_t>(MTK_3A_AE_SENSOR_FPS_RANGE,
                                    ae_sensor_fps_range) &&
        ae_sensor_fps_range.size() == 2) {
      output_config->ae_sensor_min_fps = ae_sensor_fps_range[0] * 1000;
      output_config->ae_sensor_max_fps = ae_sensor_fps_range[1] * 1000;
    } else {
      HAL_LLSE1("query MTK_3A_AE_SENSOR_FPS_RANGE Fail !!");
    }

    // parse MVHDR, MStreamHDR, StaggerHDR mode
    MINT32 multiexp_hdr_mode = 0;
    if (entry.readEntry<MINT32>(MTK_HDR_FEATURE_HDR_HAL_MODE,
                                multiexp_hdr_mode)) {
      HAL_LLSE1("query MTK_HDR_FEATURE_HDR_HAL_MODE Fail !!");
    }
    output_config->multiexp_hdr_mode = multiexp_hdr_mode;

    // parse i4AEValidExp
    MINT32 ae_valid_exp = 0;
    if (entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
                                ae_valid_exp)) {
      HAL_LLSE1("query MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM Fail !!");
    }
    output_config->ae_valid_exp = ae_valid_exp;

    entry.readEntry<int64_t>(MTK_TUNING_FEATURE_STREAMING_HINT,
                             output_config->tuning_feature);
    entry.readEntry<int64_t>(MTK_TUNING_FEATURE_CAPTURE_HINT,
                             output_config->tuning_feature_cap);
    entry.readEntry<int64_t>(MTK_SENSOR_FEATURE_MODE,
                             output_config->sensor_feature);

    NSCam::MSize target_size = {};
    if (!entry.readEntry<NSCam::MSize>(MTK_3A_ISP_MDP_TARGET_SIZE,
                                       target_size)) {
      output_config->target_size_w = target_size.w;
      output_config->target_size_h = target_size.h;
    } else {
      HAL_LLSE1("[%s] query MTK_3A_ISP_MDP_TARGET_SIZE Fail !!", __FUNCTION__);
    }
    entry.readEntry<int64_t>(MTK_FEATURE_CAPTURE,
                             output_config->capture_feature);
    MUINT8 remosaic_enable = 0;
    if (!entry.readEntry<MUINT8>(MTK_HAL_REQUEST_REMOSAIC_ENABLE,
                                remosaic_enable)) {
      HAL_LLSD2_IF(remosaic_enable, "remosaic_enable: %d", remosaic_enable);
    }
    output_config->remosaic_enable = ((remosaic_enable == 1) ? true : false);


    MBOOL keep_streaming_info = MFALSE;
    if (!entry.readEntry<MBOOL>(MTK_3A_KEEP_STREAMING_INFO,
                                keep_streaming_info)) {
      HAL_LLSD2_IF(keep_streaming_info,
          "keep_streaming_info: %d", keep_streaming_info);
    }
    output_config->is_keep_streaming_info =
        ((keep_streaming_info == MTRUE) ? true : false);
    /**
     * fd_enable is from FDNode.
     * FDNode judge MTK_FACE_FEATURE_FORCE_FACE_3A and
     * MTK_STATISTICS_FACE_DETECT_MODE of app metadata
     */
    uint8_t fd_enable = 0;
    if (!entry.readEntry<uint8_t>(MTK_FACE_FEATURE_FD_ENABLE, fd_enable))
      output_config->is_fd_enable = (fd_enable != 0) ? true : false;
    else
      HAL_LLSE1("[%s] query MTK_FACE_FEATURE_FD_ENABLE Fail !!", __FUNCTION__);

    int32_t sensor_rgbw_mode = -1;
    if (!entry.readEntry<int32_t>(MTK_SENSOR_RGBW_MODE, sensor_rgbw_mode)) {
      HAL_LLSD1("MTK_SENSOR_RGBW_MODE: %d", sensor_rgbw_mode);
    }
    output_config->sensor_rgbw_mode = sensor_rgbw_mode;

    int32_t eisFactor = -1;
    if (!entry.readEntry<int32_t>(MTK_EIS_FACTOR, eisFactor)) {
      HAL_LLSD1("MTK_EIS_FACTOR: %d", eisFactor);
    }
    output_config->eisMargin = eisFactor;

    int32_t ois_on = 0, update_dac = 0;
    if (!entry.readEntry<int32_t>(MTK_OIS_ON, ois_on))
      HAL_LLSD1("MTK_OIS_ON: %d", ois_on);
    else
      HAL_LLSE1("[%s] query MTK_OIS_ON Fail !!", __FUNCTION__);
    if (!entry.readEntry<int32_t>(MTK_OIS_UPDATE_DAC, update_dac))
      HAL_LLSD1("MTK_OIS_UPDATE_DAC: %d", update_dac);
    else
      HAL_LLSE1("[%s] query MTK_OIS_UPDATE_DAC Fail !!", __FUNCTION__);
    output_config->ois_update_af_dac =
      (ois_on && update_dac) ? true : false;

    return 0;
  });

  _appmeta.burstRead([&](const IMetadata::BurstEntry& entry) {
    std::vector<MINT32> ae_fps_range;
    if (!entry.readEntries<MINT32>(MTK_CONTROL_AE_TARGET_FPS_RANGE,
                                   ae_fps_range) &&
        ae_fps_range.size() == 2) {
      output_config->ae_min_fps = ae_fps_range.at(0) * 1000;
      output_config->ae_max_fps = ae_fps_range.at(1) * 1000;
    } else {
      HAL_LLSE1("query MTK_CONTROL_AE_TARGET_FPS_RANGE Fail !!");
    }

    MFLOAT fZoomRatio = 0;
    if (!entry.readEntry<MFLOAT>(MTK_CONTROL_HAL_ZOOM_RATIO, fZoomRatio)) {
      output_config->zoom_ratio = (MUINT32)(fZoomRatio * 100);
    } else {
      HAL_LLSE1("[%s] query MTK_CONTROL_HAL_ZOOM_RATIO Fail !!", __FUNCTION__);
    }

    MUINT8 capture_intent = 0;
    if (!entry.readEntry<MUINT8>(MTK_CONTROL_CAPTURE_INTENT, capture_intent)) {
      HAL_LLSE1("capture_intent: %d", capture_intent);
    }
    output_config->capture_intent = capture_intent;

    MINT32 aov_mode = 0;
    if (!entry.readEntry<MINT32>(MTK_AOVSERVICE_FEATURE_AOV_MODE, aov_mode)) {
      HAL_LLSD1("MTK_AOVSERVICE_FEATURE_AOV_MODE(%d)", aov_mode);
    }
    output_config->aov_enable = (aov_mode == MTK_AOVSERVICE_FEATURE_AOV_ON);

    std::vector<int32_t> custom_features;
    int err = entry.readEntries<int32_t>(
        MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING,
        custom_features);

    if (custom_features.size() == 0) {
      HAL_LLSE1(
          "[%s] query MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING Fail !!",
          __FUNCTION__);
    } else {
      if (custom_features.size() > 0)
        output_config->custom_feature =
          custom_features.at(0);
      if (custom_features.size() > 1)
        output_config->custom_feature2 =
          custom_features.at(1);
    }

    std::vector<int32_t> cap_custom_features;
    err = entry.readEntries<int32_t>(
        MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING,
        cap_custom_features);

    if (cap_custom_features.size() == 0) {
      HAL_LLSE1(
          "[%s] query MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING Fail !!",
          __FUNCTION__);
    } else {
      if (cap_custom_features.size() > 0)
        output_config->custom_feature_cap =
          cap_custom_features.at(0);
      if (cap_custom_features.size() > 1)
        output_config->custom_feature_cap2 =
          cap_custom_features.at(1);
    }

    int32_t feature_mode = kMULTI_CAM_FEATURE_MODE_ZOOM;
    if (!entry.readEntry<int32_t>(MTK_MULTI_CAM_FEATURE_MODE, feature_mode)) {
      switch (feature_mode) {
        case MTK_MULTI_CAM_FEATURE_MODE_ZOOM:
          output_sync3a_config->feature_mode = kMULTI_CAM_FEATURE_MODE_ZOOM;
          break;
        case MTK_MULTI_CAM_FEATURE_MODE_VSDOF:
          output_sync3a_config->feature_mode = kMULTI_CAM_FEATURE_MODE_VSDOF;
          break;
        case MTK_MULTI_CAM_FEATURE_MODE_DENOISE:
          output_sync3a_config->feature_mode = kMULTI_CAM_FEATURE_MODE_DENOISE;
          break;
        default:
          output_sync3a_config->feature_mode = kMULTI_CAM_FEATURE_MODE_ZOOM;
          break;
      }
    } else {
      output_sync3a_config->feature_mode = kMULTI_CAM_FEATURE_MODE_ZOOM;
      HAL_LLSE1("query MTK_MULTI_CAM_FEATURE_MODE Fail !!");
    }

    // customer filled MTK_3A_FEATURE_AISHUTTER_MODE
    uint8_t ais_enable = 0;
    if (!entry.readEntry<uint8_t>(MTK_3A_FEATURE_AISHUTTER_MODE, ais_enable)) {
      output_config->is_ais_enable = (ais_enable != 0) ? true : false;
      HAL_LLSD1("MTK_3A_FEATURE_AISHUTTER_MODE: %d, is_ais_enable(%d)",
                                  ais_enable, output_config->is_ais_enable);
    } else {
      HAL_LLSE1("query MTK_3A_FEATURE_AISHUTTER_MODE Fail !!");
    }

    return 0;
  });

  if (input_config.subsample_count != 0 &&
      output_config->ae_max_fps / input_config.subsample_count == 60000) {
    output_config->is_subsample_mode = true;
    output_sync3a_config->is_subsample_mode = true;
  } else {
    output_config->is_subsample_mode = false;
    output_sync3a_config->is_subsample_mode = false;
  }

  return true;
}

bool MetadataHelper::convertROI(const std::vector<int32_t>& region,
                                mtk_hal3a_metaset* output_metaset,
                                const mtk_camera_metadata_tag_t& tag) {
  uint32_t debug_log = g_debug_log & METADATA_LOG_REGION;
  // order is Type,Number of ROI,left,top,right,bottom,Result,
  // left,top,right,bottom,Result...
  HAL_LLSD2_IF(debug_log, "size(%lu) output_metaset:%p, tag(%lx)",
               region.size(), output_metaset, static_cast<int64_t>(tag));
  if (region.size() != 0) {
    if (tag == MTK_3A_FEATURE_AF_ROI) {
      CAM_ULOGM_ASSERT(region.size() == 7, "[%s] Size of non-empty region must "
          "be 7, real_size(%lu), tag is MTK_3A_FEATURE_AF_ROI",
          __FUNCTION__, region.size());
    }
    IMetadata::IEntry new_entry(tag);
    const int32_t* p_region_info = region.data();
    mtk_3a_area area;
    int32_t type = *p_region_info++;
    int32_t region_count = *p_region_info++;
    int32_t result = 0;
    new_entry.push_back(type, Type2Type<MINT32>());
    new_entry.push_back(region_count, Type2Type<MINT32>());
    HAL_LLSD2_IF(debug_log, "region_count(%d)", region_count);
    if (region_count == 0) {
      new_entry.push_back(0, Type2Type<MINT32>());
      new_entry.push_back(0, Type2Type<MINT32>());
      new_entry.push_back(0, Type2Type<MINT32>());
      new_entry.push_back(0, Type2Type<MINT32>());
      new_entry.push_back(0, Type2Type<MINT32>());
    }
    for (MINT32 i = 0; i < region_count; i++) {
      area.left = *p_region_info++;
      area.top = *p_region_info++;
      area.right = *p_region_info++;
      area.bottom = *p_region_info++;
      result = *p_region_info++;
      area.weight = 0;
      HAL_LLSD2_IF(
          debug_log,
          "Count(%d), Indx(%d), Left(%d), Top(%d), Right(%d), Bottom(%d)",
          region_count, i, area.left, area.top, area.right, area.bottom);
      area = transformArea2Active(area);
      HAL_LLSD2_IF(debug_log,
                   " Active Left(%d), Top(%d), Right(%d),"
                   " Bottom(%d)",
                   area.left, area.top, area.right, area.bottom);
      new_entry.push_back(area.left, Type2Type<MINT32>());
      new_entry.push_back(area.top, Type2Type<MINT32>());
      new_entry.push_back(area.right, Type2Type<MINT32>());
      new_entry.push_back(area.bottom, Type2Type<MINT32>());
      new_entry.push_back(result, Type2Type<MINT32>());
    }
    auto new_tag = new_entry.tag();
    if (new_tag != NSCam::IMetadata::IEntry::BAD_TAG &&
       (!new_entry.isEmpty())) {
      output_metaset->appMeta.update(new_tag, new_entry);
      return true;
    }
  }
  return false;
}

void MetadataHelper::handleRequest(mtk_3a_param* output_param) {
  output_param->lock_ratio =
      (output_param->ae_mode == MTK_CONTROL_AE_MODE_OFF) ? true : false;
}

void MetadataHelper::handleCtrlAndSceneMode(uint8_t& override_3a,
                                            mtk_3a_param* output_param) {
  uint32_t perframe_debug_log = g_debug_log & METADATA_LOG_PERFRAME;
  switch (output_param->control_mode) {
    case MTK_CONTROL_MODE_OFF:
      output_param->ae_mode = MTK_CONTROL_AE_MODE_OFF;
      output_param->awb_mode = MTK_CONTROL_AWB_MODE_OFF;
      break;
    case MTK_CONTROL_MODE_USE_SCENE_MODE:
      switch (output_param->scene_mode) {
        case MTK_CONTROL_SCENE_MODE_DISABLED:
        case MTK_CONTROL_SCENE_MODE_FACE_PRIORITY:
        case MTK_CONTROL_SCENE_MODE_NORMAL:
          break;
        default: {
          if (!m_3a_static_info.scene_mode_overrides.empty()) {
            uint8_t scene_mode = (uint8_t)output_param->scene_mode;
            mtk_3a_mode_overrides r_override;
            r_override = m_3a_static_info.scene_mode_overrides[scene_mode];
            uint8_t ae_mode = output_param->ae_mode;
            uint8_t awb_mode = output_param->awb_mode;
            uint8_t af_mode = output_param->af_mode;
            output_param->ae_mode = (override_3a & OVERRIDE_AE)
                                        ? r_override.ae_mode
                                        : output_param->ae_mode;
            output_param->awb_mode = (override_3a & OVERRIDE_AWB)
                                         ? r_override.awb_mode
                                         : output_param->awb_mode;
            output_param->af_mode = (override_3a & OVERRIDE_AF)
                                        ? r_override.af_mode
                                        : output_param->af_mode;

            HAL_LLSD2_IF((ae_mode != output_param->ae_mode ||
                          awb_mode != output_param->awb_mode ||
                          af_mode != output_param->af_mode),
              "(#%#lx) Scene mode(%d) overrides AE(%d->%d), AWB(%d->%d), "
              "AF(%d->%d)", output_param->request_id, output_param->scene_mode,
              ae_mode, output_param->ae_mode, awb_mode, output_param->awb_mode,
              af_mode, output_param->af_mode);
          } else {
            HAL_LLSE1("Scene mode(%d) overrides Fails",
                      output_param->scene_mode);
          }
        } break;
      }
      break;
    default:
      break;
  }
}

bool MetadataHelper::convertVendorTagToRequest(
    const mtk_hal3a_metaset& input_metaset,
    mtk_3a_param* output_param) {
  const IMetadata& _appmeta = input_metaset.appMeta;
  const IMetadata& _halmeta = input_metaset.halMeta;

  // ----------------------Vendor tag---------------------------
  _appmeta.burstRead([&](const IMetadata::BurstEntry& entry) {
    int32_t err = 0;

    // common flow
    MINT32 convert_partial_result_option =
        MTK_3A_FEATURE_TURN_OFF_CONVERT_PARTIAL_RESULT;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_CONVERT_PARTIAL_RESULT_MODE,
                                   convert_partial_result_option);
    output_param->convert_partial_result_option = convert_partial_result_option;

    // AE feature
    MINT32 i4CustomPlineMode = 0;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_CUSTOM_PLINE_MODE,
                                   i4CustomPlineMode);
    output_param->ae_custom_pline_mode = i4CustomPlineMode;

    MINT32 i4ManualPlineIdx = 0;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_PLINE_INDEX,
                                   i4ManualPlineIdx);
    output_param->ae_manual_pline_idx = i4ManualPlineIdx;

    MINT32 i4IsoSpeedMode = 0;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_REQUEST_ISO_SPEED,
                                   i4IsoSpeedMode);
    output_param->ae_iso_speed_mode = i4IsoSpeedMode;

    MUINT8 u1AeMeteringMode = 0;
    err |= entry.readEntry<MUINT8>(MTK_3A_FEATURE_AE_REQUEST_METERING_MODE,
                                   u1AeMeteringMode);
    output_param->ae_meter_mode = u1AeMeteringMode;

    MINT32 u1AeConvergenceSpeed = 0;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_CONVERGENCE_SPEED,
                                   u1AeConvergenceSpeed);
    output_param->ae_convergence_speed = u1AeConvergenceSpeed;

    MINT32 ae_custom_metering_table_mode =
        MTK_3A_FEATURE_AE_CUSTOM_METERING_TABLE_OFF;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_CUSTOM_METERING_TABLE_MODE,
                                   ae_custom_metering_table_mode);
    output_param->ae_custom_metering_table_mode = ae_custom_metering_table_mode;

    output_param->ae_clusive_roi_mode = MTK_3A_FEATURE_AE_CLUSIVE_ROI_OFF;

    std::vector<MUINT8> ae_custom_metering_table;
    err |= entry.readEntries<MUINT8>(MTK_3A_FEATURE_AE_CUSTOM_METERING_TABLE,
                                     ae_custom_metering_table);
    output_param->ae_custom_metering_table =
        std::move(ae_custom_metering_table);

    std::vector<int32_t> ae_pline_anchor;
    err |= entry.readEntries<int32_t>(MTK_3A_FEATURE_AE_PLINE_ANCHOR,
                                      ae_pline_anchor);
    output_param->ae_pline_anchor = std::move(ae_pline_anchor);

    std::vector<int32_t> ae_clusive_roi;
    err |= entry.readEntries<int32_t>(MTK_3A_FEATURE_AE_CLUSIVE_ROI,
                                      ae_clusive_roi);
    output_param->ae_clusive_roi = std::move(ae_clusive_roi);

    std::vector<int32_t> ae_manualarea_roi;
    err |= entry.readEntries<int32_t>(MTK_3A_FEATURE_AE_MANUALAREA_ROI,
                                      ae_manualarea_roi);
    output_param->ae_manualarea_roi = std::move(ae_manualarea_roi);

    // flash calibration enable
    MINT32 i4FlashCaliEn = 0;
    err |= entry.readEntry<MINT32>(MTK_FLASH_FEATURE_CALIBRATION_ENABLE,
                                   i4FlashCaliEn);
    output_param->flash_cali_en = i4FlashCaliEn;

    MINT32 i4ZoomRatio = 0;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AF_ZOOM_RATIO_VALUE,
                                   i4ZoomRatio);
    output_param->af_zoom_ratio = i4ZoomRatio;
    MINT32 i4ZoomStop = 0;
    err |= entry.readEntry<MINT32>(MTK_3A_FEATURE_AF_ZOOM_STOP, i4ZoomStop);
    output_param->af_zoom_stop = i4ZoomStop;

    // awb vendor tag
    output_param->awb_convergence_speed = MTK_AWB_SPEED_CTRL_OFF;
    MINT32 iAwbConvergenceSpeed = 0;
    if (!entry.readEntry<MINT32>(MTK_3A_FEATURE_AWB_CONVERGENCE_SPEED,
                                 iAwbConvergenceSpeed)) {
      output_param->awb_convergence_speed = iAwbConvergenceSpeed;
    }

    output_param->awb_warmstart_enable = MTK_AWB_WARMSTART_ON;
    MINT32 i4AwbWarmstartEn = 0;
    if (!entry.readEntry<MINT32>(MTK_3A_FEATURE_AWB_WARMSTART_ENABLE,
                                 i4AwbWarmstartEn)) {
      output_param->awb_warmstart_enable = i4AwbWarmstartEn;
    }

    std::vector<int32_t> ae_hdr_ratio;
    err |= entry.readEntries<int32_t>(MTK_3A_FEATURE_AE_HDR_RATIO,
                                      ae_hdr_ratio);
    output_param->ae_hdr_ratio.resize(ae_hdr_ratio.size());
    memcpy(output_param->ae_hdr_ratio.data(), ae_hdr_ratio.data(),
           ae_hdr_ratio.size() * sizeof(int32_t));

    return err;
  });

  return true;
}

void MetadataHelper::convertToStereoRequest(
    const mtk_hal3a_metaset& input_metaset,
    mtk_3a_param* output_param,
    mtk_sync3a_control_info* output_sync3a_control_info) {
  uint32_t debug_log = g_debug_log & METADATA_LOG_REGION;
  const IMetadata& _appmeta = input_metaset.appMeta;
  const IMetadata& _halmeta = input_metaset.halMeta;
  // multi camera control data
  output_sync3a_control_info->clear_vector();
  int32_t i4previous_master_idx = 0;
  int32_t i4previous_awb_master_idx = -1;
  int32_t i4previous_ae_master_idx = -1;
  int32_t i4Awb_master_idx = -1;
  int32_t i4Ae_master_idx = -1;
  int32_t i4Sync2AMode = kSYNC2A_MODE_OFF;
  int32_t i4SyncAFMode = kSYNCAF_MODE_OFF;
  int32_t i4HwSyncMode = kHW_FRM_SYNC_MODE_OFF;
  int32_t i4Sync3ANOTIFY = kSYNC3A_NOTIFY_NONE;
  int32_t i4Sync3ASwitchOn = kSYNC3A_NOTIFY_NONE;
  int32_t i4IsLowFps = MTK_MULTICAM_LOW_FPS_OFF;
  int32_t i4StreamingStatus = MTK_P1_SENSOR_STATUS_NONE;
  int32_t i4LaggingLauch = MTK_MULTICAM_SENSOR_STREAMING_OFF;

  _halmeta.burstRead([&](const IMetadata::BurstEntry& entry) {
    int32_t err = 0;

    err |= entry.readEntry<MINT32>(MTK_MULTI_CAM_SYNC2A_MODE, i4Sync2AMode);
    err |= entry.readEntry<MINT32>(MTK_MULTI_CAM_SYNCAF_MODE, i4SyncAFMode);
    err |=
        entry.readEntry<MINT32>(MTK_MULTI_CAM_HW_FRM_SYNC_MODE, i4HwSyncMode);
    err |= entry.readEntry<MINT32>(MTK_MULTI_CAM_NOTIFY, i4Sync3ANOTIFY);
    err |= entry.readEntry<MINT32>(MTK_MULTI_CAM_SYNC2A_PREVIOUS_MASTER,
                                   i4previous_master_idx);
    err |= entry.readEntry<MINT32>(MTK_MULTI_CAM_3AAWB_PREVIOUS_MASTER,
                                   i4previous_awb_master_idx);
    err |= entry.readEntry<MINT32>(MTK_MULTI_CAM_3AAE_PREVIOUS_MASTER,
                                   i4previous_ae_master_idx);
    err |=
        entry.readEntry<MINT32>(MTK_MULTI_CAM_3AAWB_MASTER, i4Awb_master_idx);
    err |=
        entry.readEntry<MINT32>(MTK_MULTI_CAM_3AAE_MASTER, i4Ae_master_idx);
    err |= entry.readEntry<MINT32>(MTK_MULTICAM_LOW_FPS, i4IsLowFps);

    err |= entry.readEntry<MINT32>(MTK_P1NODE_SENSOR_STATUS, i4StreamingStatus);

    std::vector<MINT32> lagging_launch_vec;
    err |= entry.readEntries<MINT32>(MTK_MULTICAM_SENSOR_STREAMING_MODE,
                                     lagging_launch_vec);
    int32_t nums = lagging_launch_vec.size();
    if (nums != 0) {
      for (int32_t i = 0; i < nums; i += 2) {
        if (m_sensor_index == lagging_launch_vec[i])
          i4LaggingLauch = lagging_launch_vec[i + 1];
      }
    }

    IMetadata::Memory tempMeta;
    if (!entry.readEntry<IMetadata::Memory>(MTK_MULTI_CAM_FOV_ALIGN_RESULT,
                                            tempMeta)) {
      int32_t size = tempMeta.size();
      int32_t num = (size / sizeof(fov_align_result));
      HAL_LLSD2_IF(debug_log, "IMemory_size(%d) fov_align_result(%lu) num(%d)",
                   size, sizeof(fov_align_result), num);
      const fov_align_result* fov_result =
          reinterpret_cast<const fov_align_result*>(tempMeta.array());

      for (int32_t i = 0; i < num; i++) {
        (output_sync3a_control_info->fov_result).push_back(fov_result[i]);
        // print log for debug
        HAL_LLSD2_IF(
            debug_log,
            "MS(%d,%d) Master(%d, %d, %d, %d, %d, %d, %d)"
            " Slave (%d, %d, %d, %d, %d, %d, %d)"
            " AF (%d, %d, %d, %d) en_third_party(%d) zoom_ratio(%d)",
            fov_result[i].master_idx, fov_result[i].slave_idx,
            fov_result[i].master_PV_left, fov_result[i].master_PV_top,
            fov_result[i].master_PV_right, fov_result[i].master_PV_bottom,
            fov_result[i].master_sensor_width,
            fov_result[i].master_sensor_height, fov_result[i].master_mag_num,
            fov_result[i].slave_PV_left, fov_result[i].slave_PV_top,
            fov_result[i].slave_PV_right, fov_result[i].slave_PV_bottom,
            fov_result[i].slave_sensor_width, fov_result[i].slave_sensor_height,
            fov_result[i].slave_mag_num, fov_result[i].ROI_left,
            fov_result[i].ROI_top, fov_result[i].ROI_right,
            fov_result[i].ROI_bottom, fov_result[i].en_third_party,
            fov_result[i].zoom_ratio);
      }
    }
    i4Sync3ASwitchOn = ((i4Sync3ANOTIFY >> kSYNC3A_NOTIFY_SWITCH_ON) & 0x1);

    std::vector<MINT32> sync2a_master_slave;
    err |= entry.readEntries<MINT32>(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE,
                                     sync2a_master_slave);
    if (!sync2a_master_slave.empty()) {
      MUINT32 u4Count = sync2a_master_slave.size();
      for (MUINT32 i = 0; i < u4Count; i++) {
        if (i == 0) {
          output_sync3a_control_info->master_idx = sync2a_master_slave.at(i);
          if (output_param)
            output_param->master_idx = output_sync3a_control_info->master_idx;
        } else {
          MINT32 i4Slaves = sync2a_master_slave.at(i);
          (output_sync3a_control_info->v_slave_idx).push_back(i4Slaves);
        }
      }
    }
    std::vector<MINT32> master_slave_in_all_sensor;
    err |= entry.readEntries<MINT32>(MTK_MULTICAM_PREVIEW_MASTER_SLAVE,
                                     master_slave_in_all_sensor);
    if (!master_slave_in_all_sensor.empty()) {
      MUINT32 u4Count = master_slave_in_all_sensor.size();
      for (MUINT32 i = 0; i < u4Count; i++) {
        if (i == 0) {
          output_sync3a_control_info->viewing_idx =
              master_slave_in_all_sensor.at(i);
        } else {
          MINT32 i4Slaves = master_slave_in_all_sensor.at(i);
          (output_sync3a_control_info->
              v_slave_idx_in_all_sensor).push_back(i4Slaves);
        }
      }
    }
    if (i4Sync2AMode == kSYNC2A_MODE_SYNC)
      output_sync3a_control_info->sync_mode_count =
          (output_sync3a_control_info->v_slave_idx).size() + 1;
    output_sync3a_control_info->previous_master_idx =
        (uint32_t)i4previous_master_idx;
    output_sync3a_control_info->previous_awb_master_idx =
        i4previous_awb_master_idx;
    output_sync3a_control_info->previous_ae_master_idx =
        i4previous_ae_master_idx;
    output_sync3a_control_info->awb_master_idx = i4Awb_master_idx;
    output_sync3a_control_info->ae_master_idx = i4Ae_master_idx;
    output_sync3a_control_info->sync2a_mode = (uint32_t)i4Sync2AMode;
    output_sync3a_control_info->syncaf_mode = (uint32_t)i4SyncAFMode;
    output_sync3a_control_info->synchw_mode = (uint32_t)i4HwSyncMode;
    output_sync3a_control_info->low_fps = i4IsLowFps;
    if (output_param) {
      output_param->awb_master_idx = i4Awb_master_idx;
      output_param->ae_master_idx = i4Ae_master_idx;
      output_param->sync2a_mode = i4Sync2AMode;
      output_param->low_fps = i4IsLowFps;
    }

    if (output_param) {
      // refine 3A ROI for stereo camera (TG domain)
      std::vector<MINT32> multi_awb_roi;
      err |= entry.readEntries<MINT32>(MTK_MULTI_CAM_AWB_ROI, multi_awb_roi);
      if (!multi_awb_roi.empty()) {
        if (m_3a_static_info.max_region_awb != 0) {
          MINT32 numRgns = multi_awb_roi.size() / 5;
          HAL_LLSD2_IF(debug_log, "MTK_MULTI_CAM_AWROI(%d)", numRgns);
          for (MINT32 k = 0; k < numRgns; k++) {
            mtk_3a_area area;
            area.left = multi_awb_roi.at(k * 5 + 0);
            area.top = multi_awb_roi.at(k * 5 + 1);
            area.right = multi_awb_roi.at(k * 5 + 2);
            area.bottom = multi_awb_roi.at(k * 5 + 3);
            area.weight = multi_awb_roi.at(k * 5 + 4);
            HAL_LLSD2_IF(
                debug_log, "MTK_MULTI_CAM_AWROI L(%d) T(%d) R(%d) B(%d) W(%d)",
                area.left, area.top, area.right, area.bottom, area.weight);
          }
        }
      }

      std::vector<MINT32> multi_ae_roi;
      err |= entry.readEntries<MINT32>(MTK_MULTI_CAM_AE_ROI, multi_ae_roi);
      if (!multi_ae_roi.empty()) {
        if (m_3a_static_info.max_region_ae != 0) {
          MINT32 numRgns = multi_ae_roi.size() / 5;
          output_param->ae_region.count = numRgns;
          HAL_LLSD2_IF(debug_log, "MTK_MULTI_CAM_AE_ROI(%d)", numRgns);
          for (MINT32 k = 0; k < numRgns; k++) {
            mtk_3a_area& area = output_param->ae_region.areas[k];
            area.left = multi_ae_roi.at(k * 5 + 0);
            area.top = multi_ae_roi.at(k * 5 + 1);
            area.right = multi_ae_roi.at(k * 5 + 2);
            area.bottom = multi_ae_roi.at(k * 5 + 3);
            area.weight = multi_ae_roi.at(k * 5 + 4);
            HAL_LLSD2_IF(
                debug_log, "MTK_MULTI_CAM_AE_ROI L(%d) T(%d) R(%d) B(%d) W(%d)",
                area.left, area.top, area.right, area.bottom, area.weight);
          }
        }
      }

      std::vector<MINT32> multi_af_roi;
      err |= entry.readEntries<MINT32>(MTK_MULTI_CAM_AF_ROI, multi_af_roi);
      if (!multi_af_roi.empty()) {
        if (m_3a_static_info.max_region_af != 0) {
          MINT32 numRgns = multi_af_roi.size() / 5;
          output_param->af_region.count = numRgns;
          HAL_LLSD2_IF(debug_log, "MTK_MULTI_CAM_AF_ROI(%d)", numRgns);
          for (MINT32 k = 0; k < numRgns; k++) {
            mtk_3a_area& area = output_param->af_region.areas[k];
            area.left = multi_af_roi.at(k * 5 + 0);
            area.top = multi_af_roi.at(k * 5 + 1);
            area.right = multi_af_roi.at(k * 5 + 2);
            area.bottom = multi_af_roi.at(k * 5 + 3);
            area.weight = multi_af_roi.at(k * 5 + 4);
            HAL_LLSD2_IF(
                debug_log, "MTK_MULTI_CAM_AF_ROI L(%d) T(%d) R(%d) B(%d) W(%d)",
                area.left, area.top, area.right, area.bottom, area.weight);
          }
        }
      }
      if (output_param->subsample_sync_info)
        output_sync3a_control_info->sync3a_scenario |=
            kSYNC3A_SCENARIO_SUBSAMPLE_SYNC_INFO;
      else
        output_sync3a_control_info->sync3a_scenario &=
            (~kSYNC3A_SCENARIO_SUBSAMPLE_SYNC_INFO);
      HAL_LLSD2_IF(debug_log,
                   "output_param->subsample_sync_info(%d) sync3a_scenario(%d)",
                   output_param->subsample_sync_info,
                   output_sync3a_control_info->sync3a_scenario);
    }

    return err;
  });

  /**************************************************
   *            handle stereo request
   **************************************************/
  char buf[64] = "";
  std::string slave_list;
  uint32_t v_slave_idx_size = output_sync3a_control_info->v_slave_idx.size();
  if (v_slave_idx_size > 0) {
    for (std::vector<uint32_t>::const_iterator it =
             output_sync3a_control_info->v_slave_idx.begin();
         it != output_sync3a_control_info->v_slave_idx.end(); it++) {
      int32_t ret = snprintf(buf, sizeof(buf), "%d", *it);
      if (ret < 0) {
        HAL_LLSW1("snprintf error(%s)", strerror(errno));
      }
      slave_list += std::string(buf);
    }
  }
  uint32_t scenatio = output_sync3a_control_info->sync3a_scenario;
  HAL_LLSD2_IF((scenatio & kSYNC3A_SCENARIO_OFFLINE_SYNC),
               "MultiCam(ReqNum:#%#lx,scenatio:%d,M:%d->%d,"
               "S:%s->%d,AeM:%d->%d,AwbM:%d->%d,sync2a:%d->align,"
               "syncaf:%d->on)",
               (uint64_t)output_sync3a_control_info->request_number,
               output_sync3a_control_info->sync3a_scenario,
               output_sync3a_control_info->master_idx,
               output_sync3a_control_info->previous_master_idx,
               slave_list.c_str(), m_sensor_index,
               output_sync3a_control_info->ae_master_idx,
               output_sync3a_control_info->previous_ae_master_idx,
               output_sync3a_control_info->awb_master_idx,
               output_sync3a_control_info->previous_awb_master_idx,
               output_sync3a_control_info->sync2a_mode,
               output_sync3a_control_info->syncaf_mode);

  if (scenatio & kSYNC3A_SCENARIO_OFFLINE_SYNC) {
    output_sync3a_control_info->master_idx =
        output_sync3a_control_info->previous_master_idx;
    output_sync3a_control_info->awb_master_idx =
        output_sync3a_control_info->previous_awb_master_idx;
    output_sync3a_control_info->ae_master_idx =
        output_sync3a_control_info->previous_ae_master_idx;
    output_sync3a_control_info->clear_slave_idx_vector();
    (output_sync3a_control_info->v_slave_idx).push_back(m_sensor_index);
    output_sync3a_control_info->sync2a_mode = kSYNC2A_MODE_ALIGN;
    output_sync3a_control_info->syncaf_mode = kSYNCAF_MODE_ON;
    if (i4Sync2AMode == kSYNC2A_MODE_ALIGN)
      output_sync3a_control_info->sync_mode_count = 0;

    // camctrl only set MTK_P1_SENSOR_STATUS_STREAMING
    if (i4StreamingStatus == MTK_P1_SENSOR_STATUS_STREAMING)
      output_sync3a_control_info->sync3a_scenario |= kSYNC3A_SCENARIO_RESUME;
    if (i4LaggingLauch == MTK_MULTICAM_SENSOR_STREAMING_ON)
      output_sync3a_control_info->sync3a_scenario |=
          kSYNC3A_SCENARIO_LAGGING_LAUNCH;
  }
}

void MetadataHelper::resetRequest(mtk_3a_param& output_param) {
  // reset control
  if (output_param.capture_intent ==
          MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE ||
      output_param.capture_intent ==
          MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG)
    output_param.capture_intent = MTK_CONTROL_CAPTURE_INTENT_PREVIEW;
  else if (output_param.capture_intent ==
           MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT)
    output_param.capture_intent = MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD;
  output_param.ae_precap_trigger = MTK_CONTROL_AE_PRECAPTURE_TRIGGER_IDLE;
  output_param.af_trigger = MTK_CONTROL_AF_TRIGGER_IDLE;
}

void MetadataHelper::reset() {
  {
    std::lock_guard<std::mutex> autoLock(m_early_callback_lock);
    m_early_callback_2A_status.clear();
    m_early_callback_AF_status.clear();
  }
}

void MetadataHelper::printRequest(
    const mtk_hal3a_metaset& input_metaset,
    const mtk_3a_param& output_param,
    const mtk_sync3a_control_info& output_sync3a_control_info) {

  if (!NSCam::Utils::ULog::isULogDetailsEnabled(
      NSCam::Utils::ULog::MOD_HAL3A_REQUEST, NSCam::Utils::ULog::DETAILS_DEBUG))
    return;

  size_t exp_level_size = output_param.ae_exp_level.size();
  int32_t exp_level = exp_level_size ? output_param.ae_exp_level[0] : 0;

  char ae_debug_log[200];
  int32_t ae_debug_length = snprintf(
      ae_debug_log, sizeof(ae_debug_log),
      "AE(L:%d,M:%d/%d,R:%d/%d/%d/%d/"
      "%d,Trig:%d,Exp:%ld,Iso:%d,D:%ld,Idx:%d/%d,Step:%f,Fps:%d/"
      "%d,ExpL:%lu/%d,Anti:%d,BL:%d,MANCount:%d/FIdx:%d/Step:%f/EVB:%f/L:%d)",
      output_param.ae_lock, output_param.ae_mode, output_param.ae_target_mode,
      output_param.ae_region.count, output_param.ae_region.areas[0].left,
      output_param.ae_region.areas[0].top,
      output_param.ae_region.areas[0].right,
      output_param.ae_region.areas[0].bottom, output_param.ae_precap_trigger,
      output_param.sensor_exposure, output_param.sensor_sensitivity,
      output_param.sensor_frame_duration, output_param.ae_exp_index,
      output_param.ae_hal_exp_index, output_param.ae_exp_step,
      output_param.ae_min_fps, output_param.ae_max_fps,
      exp_level_size, exp_level, output_param.ae_anti_banding_mode,
      output_param.black_level_lock, output_param.manual_ev_ctrl.frame_count,
      output_param.manual_ev_ctrl.frame_index,
      output_param.manual_ev_ctrl.ev_step, output_param.manual_ev_ctrl.ev_begin,
      output_param.manual_ev_ctrl.ae_lock);
  if (ae_debug_length < 0)
    HAL_LLSW1("snprintf error(%s)", strerror(errno));

  char af_debug_log[200];
  int32_t af_debug_length = snprintf(
      af_debug_log, sizeof(af_debug_log),
      "AF(M:%d,R:%d/%d/%d/%d/%d,Trig:%d,Dst:%f,Pause:%d,Ratio:%d, Stop:%d)",
      output_param.af_mode, output_param.af_region.count,
      output_param.af_region.areas[0].left, output_param.af_region.areas[0].top,
      output_param.af_region.areas[0].right,
      output_param.af_region.areas[0].bottom, output_param.af_trigger,
      output_param.af_focus_distance, output_param.pause_af,
      output_param.af_zoom_ratio, output_param.af_zoom_stop);
  if (af_debug_length < 0)
    HAL_LLSW1("snprintf error(%s)", strerror(errno));

  char awb_debug_log[200];
  int32_t awb_debug_length = snprintf(
      awb_debug_log, sizeof(awb_debug_log),
      "AWB(L:%d,M:%d,CCM:%d,CCG:%f/%f/%f/%f,CCM:%f/%f/%f/%f/%f/%f/%f/%f/"
      "%f),MWB:%d",
      output_param.awb_lock, output_param.awb_mode,
      output_param.color_correct_mode, output_param.color_correct_gain[0],
      output_param.color_correct_gain[1], output_param.color_correct_gain[2],
      output_param.color_correct_gain[3], output_param.color_correct_mat[0],
      output_param.color_correct_mat[1], output_param.color_correct_mat[2],
      output_param.color_correct_mat[3], output_param.color_correct_mat[4],
      output_param.color_correct_mat[5], output_param.color_correct_mat[6],
      output_param.color_correct_mat[7], output_param.color_correct_mat[8],
      output_param.mwb_cct);
  if (awb_debug_length < 0)
    HAL_LLSW1("snprintf error(%s)", strerror(errno));

  char flash_debug_log[200];
  int32_t flash_debug_length =
      snprintf(flash_debug_log, sizeof(flash_debug_log), "Flash(M:%d)",
               output_param.strobe_mode);
  if (flash_debug_length < 0) {
    HAL_LLSW1("snprintf error(%s)", strerror(errno));
  }

  char buf[64] = "";
  std::string slave_list;
  uint32_t v_slave_idx_size = output_sync3a_control_info.v_slave_idx.size();
  if (v_slave_idx_size > 0) {
    for (std::vector<uint32_t>::const_iterator it =
             output_sync3a_control_info.v_slave_idx.begin();
         it != output_sync3a_control_info.v_slave_idx.end(); it++) {
      int32_t ret = snprintf(buf, sizeof(buf), "%d", *it);
      if (ret < 0) {
        HAL_LLSW1("snprintf error(%s)", strerror(errno));
      }
      slave_list += std::string(buf);
    }
  }
  char buf_t[64] = "";
  std::string slave_all_list = "";
  uint32_t v_slave_idx_all_size =
      output_sync3a_control_info.v_slave_idx_in_all_sensor.size();
  if (v_slave_idx_all_size > 0) {
    for (std::vector<uint32_t>::const_iterator it =
             output_sync3a_control_info.v_slave_idx_in_all_sensor.begin();
         it != output_sync3a_control_info.v_slave_idx_in_all_sensor.end();
         it++) {
      int32_t ret = snprintf(buf_t, sizeof(buf_t), "%d", *it);
      if (ret < 0)
        HAL_LLSW1("snprintf error(%s)", strerror(errno));
      slave_all_list += std::string(buf_t);
    }
  }
  char multi_cam_debug_log[200];
  int32_t multi_cam_debug_length =
      snprintf(multi_cam_debug_log, sizeof(multi_cam_debug_log),
               "MultiCam(ReqNum:#%#lx(#%d),scenatio:%d,PreM:%d,M:%d,S:%lu/"
               "%s,S_All:%d/%s,AeM:%d,AwbM:%d,sync2a:%d,syncaf:%d,synchw:%d,"
               "syncModeCnt:%d,zoomRto:%d,lowfps:%d",
               (uint64_t)(output_sync3a_control_info.request_number),
               output_sync3a_control_info.request_number,
               output_sync3a_control_info.sync3a_scenario,
               output_sync3a_control_info.previous_master_idx,
               output_sync3a_control_info.master_idx,
               output_sync3a_control_info.v_slave_idx.size(),
               slave_list.c_str(),
               v_slave_idx_all_size, slave_all_list.c_str(),
               output_sync3a_control_info.ae_master_idx,
               output_sync3a_control_info.awb_master_idx,
               output_sync3a_control_info.sync2a_mode,
               output_sync3a_control_info.syncaf_mode,
               output_sync3a_control_info.synchw_mode,
               output_sync3a_control_info.sync_mode_count,
               output_sync3a_control_info.zoom_ratio,
               output_sync3a_control_info.low_fps);
  if (multi_cam_debug_length < 0)
    HAL_LLSW1("snprintf error(%s)", strerror(errno));

  char common_debug_log[500];
  int32_t common_debug_length = snprintf(
      common_debug_log, sizeof(common_debug_log),
      "CMN(Req:#%#lx(#%d),Repeat:%d,Cap:%d,Exif:%d,Face:%d/%d,Zoom:%d,"
      "Dummy:%d,Crop:%d/"
      "%d/%d/%d,CropN:%d/%d/%d/%d,RawT:%d,HDR:%d,App:%d,Denois:%d,"
      "TSize:%d/%d,CtrlM:%d,SceM:%d,TonM:%d,ShadM:%d/%d,FD:%d/%d,"
      "test_pattern: Mode(%d/%d) data(%d/%d/%d/%d/%d) subsample:%d",
      output_param.request_id, (int32_t)output_param.request_id,
      output_param.repeat_tag,
      output_param.capture_intent, output_param.get_exif,
      output_param.is_fd_enable, output_param.is_fd_ready,
      output_param.zoom_ratio, input_metaset.dummy,
      output_param.prv_crop_region.left, output_param.prv_crop_region.top,
      output_param.prv_crop_region.right, output_param.prv_crop_region.bottom,
      output_param.prv_crop_normalize_region.left,
      output_param.prv_crop_normalize_region.top,
      output_param.prv_crop_normalize_region.right,
      output_param.prv_crop_normalize_region.bottom, output_param.imgo_type,
      output_param.multiexp_hdr_mode, output_param.app_mode,
      output_param.denoise_mode, output_param.target_size_w,
      output_param.target_size_h, output_param.control_mode,
      output_param.scene_mode, output_param.tonemap_mode,
      output_param.shading_mode, output_param.shadingmap_mode,
      output_param.face_detect_mode, output_param.face_detect_force,
      output_param.sensor_test_pattern.test_pattern_mode
          .sensor_test_pattern_mode,
      output_param.sensor_test_pattern.test_pattern_mode
          .sensor_test_pattern_mode_change,
      output_param.sensor_test_pattern.test_pattern_data.valid,
      output_param.sensor_test_pattern.test_pattern_data.Channel_R,
      output_param.sensor_test_pattern.test_pattern_data.Channel_Gb,
      output_param.sensor_test_pattern.test_pattern_data.Channel_Gr,
      output_param.sensor_test_pattern.test_pattern_data.Channel_B,
      output_param.subsample_sync_info);
  if (common_debug_length < 0) {
    HAL_LLSW1("snprintf error(%s)", strerror(errno));
  }
  HAL_LLSD1("%s %s %s %s %s %s", common_debug_log, ae_debug_log, af_debug_log,
            awb_debug_log, flash_debug_log, multi_cam_debug_log);
}
};  // namespace hal3a
};  // namespace mtk
