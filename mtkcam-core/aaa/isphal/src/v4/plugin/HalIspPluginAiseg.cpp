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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "HalIspPluginAiseg"

// For Metadata
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

// metadata helper
#include <public/aaa_hal_common.h>
#include <metadata_helper/MetadataHelper.h>

// For systrace
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <aaa_trace.h>

// v4l2 header
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <Log_util.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <HalIspPluginAiseg.h>

// feature stage
#include <tuning_mapping/cam_idx_struct_ext.h>

#include <ITuningDataProvider.h>
#include <BasicModule/auto/isp/isp_db_Type.h>

// std c++
#include <algorithm>      // std max
#include <memory>         // std make_unique
#include <mutex>          // std mutex
#include <utility>        // std pair
#include <vector>         // std vector
#include <string>         // std string
#include <set>            // std set
#include <tuple>          // std tuple

int32_t tcy_curve[3][32] = {
  // 0.5
  {11862144, 16777438, 20578590, 23724371,
   26542464, 29032873, 31392206, 33554928,
   35586576, 37487150, 39322187, 41091686,
   42795648, 44368537, 45941425, 47448777,
   48890591, 50332405, 51708683, 53084959,
   54395700, 55640903, 56886107, 58131310,
   59310976, 60490642, 61670308, 62784437,
   63898566, 64947159, 66061288, 67109880},
  // 0.7
  {5963832, 9633912, 12779692, 15663322,
   18284803, 20775211, 23134544, 25428339,
   27591061, 29753782, 31785429, 33751540,
   35717650, 37618224, 39518796, 41288296,
   43123332, 44892831, 46596794, 48300756,
   50004718, 51643143, 53281568, 54854457,
   56427345, 58000234, 59573121, 61146009,
   62653360, 64160711, 65602526, 67109877},
  // 0.9
  {2949144, 5505089, 7995495, 10354828,
   12648623, 14876882, 17105140, 19267861,
   21430583, 23527767, 25690488, 27787672,
   29819319, 31916503, 33948150, 35979797,
   38011444, 39977555, 42009201, 43975312,
   45941422, 47907532, 49873642, 51774216,
   53740325, 55640899, 57607008, 59507581,
   61408155, 63308728, 65209301, 67109874}
};

static mtk::ispcf::HalIspPluginAisegFactory pluginFactory;
using mtk::isphal::v1::ITuningDataProvider;

static std::set<mtk::ispcf::Tup>
  g_select_method = {
    // no need to provide normal select method,
    // MW provide a special hint to recognize this scenario
};

mtk::ispcf::HalIspPluginAiseg::
HalIspPluginAiseg(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method, LOG_TAG) {
}

std::shared_ptr<mtk::ispcf::IHalIspPlugin>
mtk::ispcf::HalIspPluginAisegFactory::
createPlugin(int32_t sensor_idx) {
  return std::make_shared<
    mtk::ispcf::HalIspPluginAiseg>(sensor_idx);
}

bool
mtk::ispcf::HalIspPluginAiseg::
isMatchPluginImgSys(
  const std::tuple<int, int>& /* method */,
  const mtk_halisp_metaset& /* control_from_camsys */,
  const mtk_halisp_metaset& /* control_imgsys */,
  const mtk::isphal::IspTuningControl& tuning_control) {
  if (tuning_control.stage == NSIspTuning::EStage_TR_AISEG)
    return true;
  else
    return false;
}

bool
mtk::ispcf::HalIspPluginAiseg::doImgSysPreProc(
  const mtk_halisp_metaset& /* control_from_camsys */,
  const mtk_halisp_metaset& /* control_imgsys */,
  const mtk::isphal::IspTuningControl& /* tuning_control */,
  const mtk::isphal::IspTuningStatisticsP2& /* tuning_statistics */,
  const mtk::isphal::IspTuningBufferP2& /* tuning_data */,
  std::pair<std::string,
      std::vector<
        std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* /* result */
  ) {
  return true;
}

bool
mtk::ispcf::HalIspPluginAiseg::doImgSysPostProc(
  const mtk_halisp_metaset& /* control_from_camsys */,
  const mtk_halisp_metaset& /* control_imgsys */,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& /* tuning_statistics */,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& /* exif */,
  const mtk::isphal::v1_0::IspImgSysControl& /* imgsys_info */) {
  HAL_LLD1("+");

  if (tuning_control.stage == NSIspTuning::EStage_TR_AISEG) {
    auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
    reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));

    int32_t curve_idx = NSCam::Utils::Properties::property_get_int32(
    "vendor.aiseg.traw.tcy_index", 1);

    memcpy(&buf->prot.tcy_t5.TCY_TC_G1, &tcy_curve[curve_idx][0],
      sizeof(int32_t)*32);

    HAL_LLD1("curve_idx(%d)", curve_idx);
  }

  HAL_LLD1("-");
  return true;
}

