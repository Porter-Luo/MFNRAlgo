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
#define LOG_TAG "HalIspPluginIdentityCapture"
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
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
#include <unordered_set>  // std unordered_set
#include <tuple>          // std tuple


static mtk::ispcf::HalIspPluginIdentityCaptureFactory pluginFactory;
using mtk::isphal::v1::ITuningDataProvider;

static std::unordered_set<mtk::ispcf::Tup, mtk::ispcf::tuple_hash>
  g_select_method = {
    // no need to provide normal select method,
    // MW provide a special hint to recognize this scenario
};

mtk::ispcf::HalIspPluginIdentityCapture::
HalIspPluginIdentityCapture(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method) {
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
  const std::tuple<int, int, int, int>& method,
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control) {
  int32_t _custom_feature = -999;

  bool isCapture =
    (tuning_control.action == NSIspTuning::EAction_Capture)?
    true:false;

  mtk::hal3a::QUERY_ENTRY_SINGLE(*control_from_camsys.appMeta,
    MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING, &_custom_feature);

  if ((isCapture && (_custom_feature == -999)) &&
      ((NSIspTuning::EStage_TR_R2R_3rd == tuning_control.stage) ||
       (NSIspTuning::EStage_TR_Y2Y_P2_PQDIP_3rd == tuning_control.stage)))
    return true;
  else
    return false;
}

bool
mtk::ispcf::HalIspPluginIdentityCapture::doImgSysPreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  std::pair<std::string,
      std::vector<
        std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result
  ) {
  return true;
}

bool
mtk::ispcf::HalIspPluginIdentityCapture::doImgSysPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& exif) {
  MTKISPHAL_LOGD("[%s] +", __FUNCTION__);

  if ((NSIspTuning::EStage_TR_R2R_3rd == tuning_control.stage)) {
    auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
    reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));

    // clear buffer
    memset(buf, 0, tuning_data.p2_meta_buffer.getBufferSize());

    // enable hw component traw
    buf->prot.traw_tuning_enable = true;
  } else if (NSIspTuning::EStage_TR_Y2Y_P2_PQDIP_3rd ==
             tuning_control.stage) {
    auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
    reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));

    // clear buffer
    memset(buf, 0, tuning_data.p2_meta_buffer.getBufferSize());

    // enable hw component traw
    buf->prot.traw_tuning_enable = true;

    // c2g identity setting
    buf->prot.c2g_t1_enable = true;
    buf->prot.c2g_t1.C2G_CONV_0A.bits.C2G_CNV_00 = 512;
    buf->prot.c2g_t1.C2G_CONV_0A.bits.C2G_CNV_01 = 0;
    buf->prot.c2g_t1.C2G_CONV_0B.bits.C2G_CNV_02 = 0;
    buf->prot.c2g_t1.C2G_CONV_0B.bits.C2G_Y_OFST = 0;
    buf->prot.c2g_t1.C2G_CONV_1A.bits.C2G_CNV_10 = 0;
    buf->prot.c2g_t1.C2G_CONV_1A.bits.C2G_CNV_11 = 512;
    buf->prot.c2g_t1.C2G_CONV_1B.bits.C2G_CNV_12 = 0;
    buf->prot.c2g_t1.C2G_CONV_1B.bits.C2G_U_OFST = 2044;
    buf->prot.c2g_t1.C2G_CONV_2A.bits.C2G_CNV_20 = 0;
    buf->prot.c2g_t1.C2G_CONV_2A.bits.C2G_CNV_21 = 0;
    buf->prot.c2g_t1.C2G_CONV_2B.bits.C2G_CNV_22 = 512;
    buf->prot.c2g_t1.C2G_CONV_2B.bits.C2G_V_OFST = 2044;

    // ggm identity setting
    buf->prot.ggm_t1_tuning_enable = true;
    buf->prot.ggm_t1.GGM_CTRL.val = 0;
    buf->prot.ggm_t1.GGM_CTRL.bits.GGM_LNR = 1;

    // iggm identity setting
    buf->prot.iggm_t1_enable = true;
    buf->prot.iggm_t1.IGGM_CTRL.val = 0;
    buf->prot.iggm_t1.IGGM_CTRL.bits.IGGM_LNR = 1;

    // g2cx identity setting
    buf->prot.g2cx_t1_enable = true;
    buf->prot.g2cx_t1.G2CX_CONV_0A.bits.G2CX_CNV_00 = 512;
    buf->prot.g2cx_t1.G2CX_CONV_0A.bits.G2CX_CNV_01 = 0;
    buf->prot.g2cx_t1.G2CX_CONV_0B.bits.G2CX_CNV_02 = 0;
    buf->prot.g2cx_t1.G2CX_CONV_0B.bits.G2CX_Y_OFST = 0;
    buf->prot.g2cx_t1.G2CX_CONV_1A.bits.G2CX_CNV_10 = 0;
    buf->prot.g2cx_t1.G2CX_CONV_1A.bits.G2CX_CNV_11 = 512;
    buf->prot.g2cx_t1.G2CX_CONV_1B.bits.G2CX_CNV_12 = 0;
    buf->prot.g2cx_t1.G2CX_CONV_1B.bits.G2CX_U_OFST = 513;
    buf->prot.g2cx_t1.G2CX_CONV_2A.bits.G2CX_CNV_20 = 0;
    buf->prot.g2cx_t1.G2CX_CONV_2A.bits.G2CX_CNV_21 = 0;
    buf->prot.g2cx_t1.G2CX_CONV_2B.bits.G2CX_CNV_22 = 512;
    buf->prot.g2cx_t1.G2CX_CONV_2B.bits.G2CX_V_OFST = 513;

    buf->prot.dip_tuning_enable = true;
    buf->prot.pq_dip_tuning_enable = true;
  }

  MTKISPHAL_LOGD("[%s] -", __FUNCTION__);
  return true;
}

