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
#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_METADATA_HELPER_METADATAHELPER_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_METADATA_HELPER_METADATAHELPER_H_

#include <pthread.h>
#include <unistd.h>

#include <aaa_hal_private.h>
#include <mtkcam-core/aaahal/aaa_hal_ctrl/aaa_hal_ctrl_def.h>
#include <mtkcam-interfaces/utils/hw/HwTransform.h>

#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
//
// Stereo Feature
#include <sync3a_control/ISync3AFlowCtrl.h>
// std lib
#include <list>
#include <set>
#include <map>
#include <mutex>
#include <vector>

#include "aaa_hal_policy/PolicyStruct.h"
#include "Hal3AFrameInfo.h"

using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::v1_0::mtk_hal3a_metaset;

using NSCam::IMetadata;
using NSCam::MPoint;
using NSCam::MRational;
using NSCam::MRect;
using NSCam::MRectF;
using NSCam::MSize;

namespace mtk {
namespace hal3a {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template <typename T>
inline MINT32 UPDATE_ENTRY_SINGLE(NSCam::IMetadata* metadata,
                                  MINT32 entry_tag,
                                  T value) {
  NSCam::IMetadata::IEntry entry(entry_tag);
  entry.push_back(value, NSCam::Type2Type<T>());
  return metadata->update(entry_tag, entry);
}

template <typename T>
inline MINT32 UPDATE_ENTRY_ARRAY(NSCam::IMetadata* metadata,
                                 MINT32 entry_tag,
                                 const T* array,
                                 MUINT32 size) {
  NSCam::IMetadata::IEntry entry(entry_tag);
  for (MUINT32 i = size; i != 0; i--) {
    entry.push_back(*array++, NSCam::Type2Type<T>());
  }
  return metadata->update(entry_tag, entry);
}

template <typename T>
inline MINT32 UPDATE_MEMORY(IMetadata::BurstEntry& entry,
                            MINT32 entry_tag,
                            const T& data) {
  IMetadata::Memory mem;
  int32_t size = sizeof(data);
  mem.resize(size);
  if (mem.editArray()) {
    ::memcpy(mem.editArray(), &data, size);
  }
  entry.writeEntry<IMetadata::Memory>(entry_tag, mem);
  return 0;
}

template <typename T>
inline MBOOL QUERY_ENTRY_SINGLE(const NSCam::IMetadata& metadata,
                                MINT32 entry_tag,
                                T* value) {
  NSCam::IMetadata::IEntry entry = metadata.entryFor(entry_tag);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    *value = entry.itemAt(0, NSCam::Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

template <typename T>
inline MBOOL QUERY_ENTRY_SINGLE_BY_IDX(const NSCam::IMetadata& metadata,
                                       MINT32 entry_tag,
                                       T* value,
                                       MINT32 idx) {
  NSCam::IMetadata::IEntry entry = metadata.entryFor(entry_tag);
  if (entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG && entry.count() > idx) {
    *value = entry.itemAt(idx, NSCam::Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

template <typename T>
inline MBOOL GET_ENTRY_SINGLE_IN_ARRAY(const NSCam::IMetadata& metadata,
                                       MINT32 entry_tag,
                                       T tag) {
  MUINT32 cnt = 0;

  NSCam::IMetadata::IEntry entry = metadata.entryFor(entry_tag);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    cnt = entry.count();
    for (MUINT32 i = 0; i < cnt; i++) {
      if (tag == entry.itemAt(i, NSCam::Type2Type<T>())) {
        return MTRUE;
      }
    }
  }
  return MFALSE;
}

template <typename T>
inline MBOOL GET_ENTRY_ARRAY(const NSCam::IMetadata& metadata,
                             MINT32 entry_tag,
                             T* array,
                             MUINT32 size) {
  NSCam::IMetadata::IEntry entry = metadata.entryFor(entry_tag);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (entry.count() == size)) {
    for (MUINT32 i = 0; i < size; i++) {
      *array++ = entry.itemAt(i, NSCam::Type2Type<T>());
    }
    return MTRUE;
  }
  return MFALSE;
}

template <typename T>
inline MBOOL GET_ENTRY_ARRAY_TO_VECTOR(const NSCam::IMetadata& metadata,
                                       MINT32 entry_tag,
                                       std::vector<T>* array) {
  MUINT32 cnt = 0;
  NSCam::IMetadata::IEntry entry = metadata.entryFor(entry_tag);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    cnt = entry.count();
    for (MUINT32 i = 0; i < cnt; i++) {
      (*array).push_back(entry.itemAt(i, NSCam::Type2Type<T>()));
    }
    return MTRUE;
  }
  return MFALSE;
}

struct mtk_3a_setup_info {
  int sensor_mode;
  uint32_t sensor_idx;
  uint32_t tg_width;
  uint32_t tg_height;

  mtk_3a_setup_info(uint32_t _sensor_mode,
                    uint32_t _sensor_idx,
                    uint32_t _tg_width,
                    uint32_t _tg_height)
      : sensor_mode(_sensor_mode),
        sensor_idx(_sensor_idx),
        tg_width(_tg_width),
        tg_height(_tg_height) {}

  mtk_3a_setup_info()
      : sensor_mode(0), sensor_idx(0), tg_width(0), tg_height(0) {}
};

struct mtk_3a_mode_overrides {
  uint8_t ae_mode;
  uint8_t awb_mode;
  uint8_t af_mode;
};

struct mtk_3a_static_info {
  uint32_t max_region_ae;
  uint32_t max_region_awb;
  uint32_t max_region_af;
  float ae_exp_step;
  float f_number;
  float focus_length;
  uint8_t rolling_shutter_skew;
  int32_t sensor_orientation;
  uint8_t facing;
  uint8_t sub_flash_enable;
  std::map<uint8_t, mtk_3a_mode_overrides> scene_mode_overrides;
  uint32_t cam_physical_numbers;
  uint8_t flash_avalible;
  int32_t ois_mode;

  mtk_3a_static_info()
      : max_region_ae(0),
        max_region_awb(0),
        max_region_af(0),
        ae_exp_step(5),
        f_number(0),
        focus_length(0),
        rolling_shutter_skew(0),
        sensor_orientation(0),
        facing(0),
        sub_flash_enable(0),
        cam_physical_numbers(0),
        flash_avalible(0),
        ois_mode(MTK_EIS_FEATURE_OIS_OFF) {}
};

class MetadataHelper {
  struct mtk_3a_modified_meta {
    mtk_camera_metadata_tag_t tag;
    IMetadata::IEntry entry;
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
 public:
  bool setupStaticMeta(const mtk_3a_setup_info& setup_info,
                       const IMetadata& static_meta);

  bool convertToRequest(const mtk_hal3a_metaset& input_metaset,
                        mtk_hal3a_metaset* output_metaset,
                        mtk_3a_param* output_param,
                        mtk_sync3a_control_info* output_sync3a_control_info);

  /**
   * @brief Convert 2A result to early metaset. Then call back to camCtrl.
   *        Notice : If call back is AOSP tag, need to remove AOSP tag at
   *                 removePartialMetasetAppTag function.
   *        Avoid android testing fail.
   * @param [in] request_id: request id front camCtrl
   * @param [in] partial_result: Only get 3A result
   * @param [out] app_meta: convert app metadata
   * @return true: enable to convert, false: disenable to convert
   */
  bool convertToPartialMetaset2A(const uint64_t request_id,
                  const v1_0::mtk_hal3a_partial_result& partial_result,
                  IMetadata& app_meta);

  /**
   * @brief Convert AF result to early metaset. Then call back to camCtrl.
   *        Notice : If call back is AOSP tag, need to remove AOSP tag at
   *                 removePartialMetasetAppTag function.
   *        Avoid android testing fail.
   * @param [in] request_id: request id front camCtrl
   * @param [in] partial_result: Only get 3A result
   * @param [out] app_meta: convert app metadata
   * @return true: enable to convert, false: disenable to convert
   */
  bool convertToPartialMetasetAF(const uint64_t request_id,
            const v1_0::mtk_hal3a_partial_result& partial_result,
            IMetadata& app_meta);

  /**
   * @brief Remove early call back tag of AOSP define. Because return AOSP tag
   *        twice, android test will fail. ex: af state
   * @param [in] request_id: request id front camCtrl
   * @param [in] convert_partial_result_option: convert partial result mode
   * @param [out] app_meta: convert app metadata
   * @return
   */
  void removePartialMetasetAppTag(const uint64_t request_id,
      const int32_t convert_partial_result_option,
      IMetadata& app_meta);

  bool convertToMetaset(const uint64_t request_id,
                        const mtk_3a_frame_info& frame_info,
                        const mtk_3a_result& result,
                        const bool is_hqc,
                        mtk_hal3a_metaset* const output_metaset);

  bool convertROI(const std::vector<int32_t>& region,
                  mtk_hal3a_metaset* output_metaset,
                  const mtk_camera_metadata_tag_t& tag);

  bool convertToConfigRequest(const v1_0::mtk_hal3a_config& input_config,
                              mtk_sync3a_config* output_sync3a_config);

  bool convertToConfigRequest(const v1_0::mtk_hal3a_config& input_config,
                              v1_0::mtk_3a_config* const output_config,
                              mtk_sync3a_config* output_sync3a_config);

  void convertToStereoRequest(
      const mtk_hal3a_metaset& input_metaset,
      mtk_3a_param* output_param,
      mtk_sync3a_control_info* output_sync3a_control_info);

  void resetRequest(mtk_3a_param& output_param);

  mtk_3a_static_info getStaticInfo() { return m_3a_static_info; }

  mtk_3a_area clipArea(const mtk_3a_area& area);

  /**
   * @brief Reset global member when suspend and streamoff
   * @return
   */
  void reset();

 private:
  void handleRequest(mtk_3a_param* output_param);
  void handleCtrlAndSceneMode(uint8_t& override_3a,
                              mtk_3a_param* output_param);
  bool convertVendorTagToRequest(const mtk_hal3a_metaset& input_metaset,
                                 mtk_3a_param* output_param);
  void printRequest(const mtk_hal3a_metaset& input_metaset,
                    const mtk_3a_param& output_param,
                    const mtk_sync3a_control_info& output_sync3a_control_info);
  bool convertToRequestHalMeta(const mtk_hal3a_metaset& input_metaset,
                        mtk_hal3a_metaset* output_metaset,
                        mtk_3a_param* output_param,
                        mtk_sync3a_control_info* output_sync3a_control_info,
                        MUINT8& jpeg_reprocessing);
  bool convertToRequestAppMeta(const mtk_hal3a_metaset& input_metaset,
                        mtk_hal3a_metaset* output_metaset,
                        mtk_3a_param* output_param,
                        mtk_sync3a_control_info* output_sync3a_control_info,
                        uint8_t& override_3a,
                        std::vector<mtk_3a_modified_meta>& modified_meta_list);
  /**
   * @brief Remove 2a early call back tag of AOSP define. Because return AOSP tag
   *        twice, android test will fail. ex: af state
   * @param [in] request_id: request id front camCtrl
   * @param [in] convert_partial_result_option: convert partial result mode
   * @param [out] app_meta: convert app metadata
   * @return
   */
  void removePartialMetasetAppTag2A(const uint64_t request_id,
      const int32_t convert_partial_result_option,
      IMetadata& app_meta);

  /**
   * @brief Remove af early call back tag of AOSP define. Because return AOSP tag
   *        twice, android test will fail. ex: af state
   * @param [in] request_id: request id front camCtrl
   * @param [in] convert_partial_result_option: convert partial result mode
   * @param [out] app_meta: convert app metadata
   * @return
   */
  void removePartialMetasetAppTagAF(const uint64_t request_id,
      const int32_t convert_partial_result_option,
      IMetadata& app_meta);
  mtk_3a_area transformArea(const mtk_3a_area& area);
  mtk_3a_area transformArea2Active(const mtk_3a_area& area);

 private:
  mtk_3a_static_info m_3a_static_info;
  uint32_t m_sensor_index;
  uint32_t m_tg_width;
  uint32_t m_tg_height;
  MRect m_active_array_rect;
  /// early call back flow
  std::mutex m_early_callback_lock;
  std::set<uint64_t> m_early_callback_2A_status;
  std::set<uint64_t> m_early_callback_AF_status;
  NSCamHW::HwMatrix m_hw_mat;  // tg domain
  NSCamHW::HwMatrix m_hw_mat_active;  // aa domain

 public:  //    Ctor/Dtor.
  MetadataHelper();
  virtual ~MetadataHelper() {}

  MetadataHelper(const MetadataHelper&);
  MetadataHelper& operator=(const MetadataHelper&);
};
};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_METADATA_HELPER_METADATAHELPER_H_
