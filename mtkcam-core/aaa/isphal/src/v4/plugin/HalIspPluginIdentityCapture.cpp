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
#define LOG_TAG "HalIspPluginIdentityCapture"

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
#include <HalIspPluginIdentityCapture.h>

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


static mtk::ispcf::HalIspPluginIdentityCaptureFactory pluginFactory;
using mtk::isphal::v1::ITuningDataProvider;

static std::set<mtk::ispcf::Tup>
  g_select_method = {
    // no need to provide normal select method,
    // MW provide a special hint to recognize this scenario
};

mtk::ispcf::HalIspPluginIdentityCapture::
HalIspPluginIdentityCapture(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method, LOG_TAG) {
}

std::shared_ptr<mtk::ispcf::IHalIspPlugin>
mtk::ispcf::HalIspPluginIdentityCaptureFactory::
createPlugin(int32_t sensor_idx) {
  return std::make_shared<
    mtk::ispcf::HalIspPluginIdentityCapture>(sensor_idx);
}

bool
mtk::ispcf::HalIspPluginIdentityCapture::
isMatchPluginImgSys(
  const std::tuple<int, int>& /* method */,
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& /* control_imgsys */,
  const mtk::isphal::IspTuningControl& tuning_control) {
  std::vector<int32_t> custom_features;


  bool isCapture =
    (tuning_control.action == NSIspTuning::EAction_Capture)?
    true:false;
  if (!isCapture)
    return false;

  mtk::hal3a::GET_ENTRY_ARRAY_TO_VECTOR(
    *control_from_camsys.appMeta,
    MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING,
    &custom_features);

  if ((custom_features.size() == 0) &&
      ((NSIspTuning::EStage_TR_R2R_3rd == tuning_control.stage) ||
       (NSIspTuning::EStage_TR_Y2Y_P2_PQDIP_3rd == tuning_control.stage)))
    return true;
  else
    return false;
}

bool
mtk::ispcf::HalIspPluginIdentityCapture::doImgSysPreProc(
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
mtk::ispcf::HalIspPluginIdentityCapture::doImgSysPostProc(
  const mtk_halisp_metaset& /* control_from_camsys */,
  const mtk_halisp_metaset& /* control_imgsys */,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& /* tuning_statistics */,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& /* exif */,
  const mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  HAL_LLD1("+");

  if ((NSIspTuning::EStage_TR_R2R_3rd == tuning_control.stage)) {
    auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
    reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));

    // clear buffer
    memset(buf, 0, tuning_data.p2_meta_buffer.getBufferSize());

    // enable hw component traw
    buf->prot.traw_tuning_enable = true;

    // RCLM settings
    buf->prot.rclm_t1_enable = 1;
    int dgnShitBit = imgsys_info.dgn_shift_bit;
    size_t inImgBit = tuning_data.in_image.first.getBitDepth();

    if (buf->dgn_enable) {
      if (inImgBit == 10 || inImgBit == 12 || inImgBit == 14) {
        buf->prot.rclm_t1_param.high_bit = (15 - dgnShitBit);
        buf->prot.rclm_t1_param.low_bit = (16 - dgnShitBit - inImgBit);
      } else if (inImgBit == 16) {
        buf->prot.rclm_t1_param.high_bit = (19 - dgnShitBit);
        buf->prot.rclm_t1_param.low_bit = (20 - dgnShitBit - inImgBit);
      }
    } else {
      if (inImgBit == 10 || inImgBit == 12 || inImgBit == 14) {
        buf->prot.rclm_t1_param.high_bit = 15;
        buf->prot.rclm_t1_param.low_bit = (16 - inImgBit);
      } else if (inImgBit == 16) {
        buf->prot.rclm_t1_param.high_bit = 19;
        buf->prot.rclm_t1_param.low_bit = (20 - inImgBit);
      }
    }

    HAL_LLD1("dgn shit bit: %d, input bit depth: %zu, rclm enable: %u, "
        "rclm high/low bit: %u/%u",
        dgnShitBit, inImgBit, buf->prot.rclm_t1_enable,
        buf->prot.rclm_t1_param.high_bit, buf->prot.rclm_t1_param.low_bit);
  } else if (NSIspTuning::EStage_TR_Y2Y_P2_PQDIP_3rd ==
             tuning_control.stage) {
    auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
    reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));

    // clear buffer
    memset(buf, 0, tuning_data.p2_meta_buffer.getBufferSize());

    buf->prot.traw_tuning_enable = true;
    buf->prot.dip_tuning_enable = true;
    buf->prot.pq_dip_tuning_enable = true;
  }

  HAL_LLD1("-");
  return true;
}
