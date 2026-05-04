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
#ifndef INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_CTRL_AAA_HAL_CTRL_DEF_H_
#define INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_CTRL_AAA_HAL_CTRL_DEF_H_

#include <string>

#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/MetaData.h"
#include "public/aaa_hal_common.h"
#include "peripheralcontroller/include/IPeripheralController.h"
#include "mtkcam-core/aaahal/aaa_hal_ctrl/IHal3AListener.h"
#include "mtkcam-core/aaahal/aaa_hal_ctrl/hal3a_stt_info.h"

namespace mtk {
namespace hal3a {

struct mtk_camsys_info {
  struct img_size_after_frz {
    uint32_t width;
    uint32_t height;
    img_size_after_frz()
    : width(0),
      height(0) {}
  } size_after_frz;
  mtk_camsys_info()
    : size_after_frz() {}
};

struct mtk_cac_info {
  uint32_t caci_table_size;
  mtk_cac_info()
    : caci_table_size(0) {}
};

struct mtk_pde_info {
  uint32_t pdo_max_size;
  uint32_t pdi_table_size;
  uint32_t pdi_table_offset;
  mtk_pde_info()
    : pdo_max_size(0),
      pdi_table_size(0),
      pdi_table_offset(0) {}
};

namespace v1_0 {
struct mtk_hal3a_initial_info {
  struct sensor_info {
    NSCam::camsys::pipemgr::isp7::mtk_sensor_driver_control ctrl;
  } sensor;
};

struct mtk_hal3a_config {
  uint32_t subsample_count;
  uint32_t request_count;
  uint32_t sensor_mode;
  uint32_t sensor_dev;
  uint32_t sensor_id;
  uint32_t sensor_tg_width;
  uint32_t sensor_tg_height;
  uint32_t bit_mode;
  IHal3AListener* p_3a_listener;
  NSCam::IMetadata appMeta;
  NSCam::IMetadata halMeta;

  // [3AHAL Customize plug-in]
  // reference to mtk_hal3a_config_custom from aaa_hal_custom.h
  void* p_hal3a_config_custom;

  mtk_hal3a_config()
      : subsample_count(1),
        request_count(1),
        sensor_mode(0),
        sensor_dev(0),
        sensor_id(0),
        sensor_tg_width(4000),
        sensor_tg_height(3000),
        bit_mode(kBitMode_12Bit),
        p_3a_listener(0),
        p_hal3a_config_custom(nullptr) {}
};

// mtk_hal3a_metaset move to mtkcam-interfaces
// include/mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AComon.h

struct mtk_hal3a_sof_info {
  uint32_t sof_id;
};

/**
 * @brief 3a setting
 * @details provide 3a setting to user to set driver and sensor
 *
 * @raw_meta_va: metabuffer address
 * @raw_meta_buffer_size: metabuffer size
 * @mraw_meta: metabuffer of pdaf
 * @driver_setting: pass1 setting
 * @ai3ao_crop: ai3a crop information
 * @request_id: request number of 3a result
 * @pde_info: pde information
 */
struct mtk_hal3a_setting {
  intptr_t raw_meta_va = 0;
  size_t raw_meta_buffer_size = 0;
  mtk_cam_uapi_meta_mraw_stats_cfg* mraw_meta[VC_MAX_NUM];
  NSCam::camsys::pipemgr::isp7::mtk_cam_front_end_setting* driver_setting;
  NSCam::MRect ai3ao_crop;
  uint64_t request_id;
  mtk_cac_info cac_info;
  mtk_pde_info pde_info;
  // custom_driver_control* custom_driver_setting;
  // [3AHAL Customize plug-in]
  // reference to mtk_hal3a_setting_custom from aaa_hal_custom.h
  void* p_hal3a_setting_custom = nullptr;
};

struct mtk_hal3a_debug {
  std::string str = "";
};

};  // namespace v1_0

namespace v2_0 {
struct mtk_hal3a_config : v1_0::mtk_hal3a_config {};
struct mtk_hal3a_metaset : v1_0::mtk_hal3a_metaset {};
struct mtk_hal3a_setting : v1_0::mtk_hal3a_setting {};
struct mtk_hal3a_sof_info : v1_0::mtk_hal3a_sof_info {};
};  // namespace v2_0

};      // namespace hal3a
};      // namespace mtk
#endif  // INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_CTRL_AAA_HAL_CTRL_DEF_H_
