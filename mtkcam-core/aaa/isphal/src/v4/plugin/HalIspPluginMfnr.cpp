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
#define LOG_TAG "HalIspPluginMfnr"

// For Metadata
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

// metadata helper
#include <public/aaa_hal_common.h>

// For systrace
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <aaa_trace.h>

// v4l2 header
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <Log_util.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <HalIspPluginMfnr.h>

// feature stage
#include <tuning_mapping/cam_idx_struct_ext.h>

#include <ITuningDataProvider.h>
#include <BasicModule/auto/isp/isp_db_Type.h>
#include <fw_tnr/isp_tnrfw.h>

// std c++
#include <algorithm>      // std max
#include <memory>         // std make_unique
#include <mutex>          // std mutex
#include <utility>        // std pair
#include <vector>         // std vector
#include <string>         // std string
#include <set>            // std set
#include <tuple>          // std: tuple


static mtk::ispcf::HalIspPluginMfnrFactory pluginFactory;
using mtk::isphal::v1::ITuningDataProvider;

static std::set<mtk::ispcf::Tup>
  g_select_method = {
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_BFBLD_BASE),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_BFBLD_REF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_BFME),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MCDS_F1),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F6),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F5),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F4),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F3),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F2),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F1),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F0),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F6),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F5),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F4),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F3),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F2),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F1),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_CSMCS_F1),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F0),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_BFBLD_BASE),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_BFBLD_REF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_BFME),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MCDS_F1),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F6),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F5),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F4),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F3),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F2),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F1),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F0),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F6),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F5),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F4),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F3),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F2),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F1),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_CSMCS_F1),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F0)
};

mtk::ispcf::HalIspPluginMfnr::
HalIspPluginMfnr(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method, LOG_TAG),
    m_had_hist(false),
    m_had_bfme(false),
    m_had_db(false) {
  m_DbParam = std::make_shared<isp_swtnr_Param>();
  m_bfbld_meta_buffer.clear();
  memset(&m_bfme_meta_buffer, 0, sizeof(m_bfme_meta_buffer));
}

std::shared_ptr<mtk::ispcf::IHalIspPlugin>
mtk::ispcf::HalIspPluginMfnrFactory::
createPlugin(int32_t sensor_idx) {
  return std::make_shared<
    mtk::ispcf::HalIspPluginMfnr>(sensor_idx);
}

bool
mtk::ispcf::HalIspPluginMfnr::
isMatchPluginImgSys(
  const std::tuple<int, int>& method,
  const mtk_halisp_metaset& /* control_from_camsys */,
  const mtk_halisp_metaset& /* control_imgsys */,
  const mtk::isphal::IspTuningControl& tuning_control) {
  bool isCapture =
    (tuning_control.action == NSIspTuning::EAction_Capture)?
    true : false;
  if (!isCapture)
    return false;
  auto it = g_select_method.find(method);
  return (it == g_select_method.end()) ? false : true;
}

bool
mtk::ispcf::HalIspPluginMfnr::doImgSysPreProc(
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
mtk::ispcf::HalIspPluginMfnr::doImgSysPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& /* tuning_statistics */,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& exif,
  const mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  HAL_LLD1("+");

  if (tuning_control.stage == NSIspTuning::EStage_BFBLD_BASE) {
    // copy result of bfbld_base tuning
    m_bfbld_meta_buffer.resize(tuning_data.p2_meta_buffer.getBufferSize(), 0);
    memcpy(&m_bfbld_meta_buffer[0],
           reinterpret_cast<void*>(tuning_data.p2_meta_buffer.getVa()),
           tuning_data.p2_meta_buffer.getBufferSize());
    HAL_LLD1("save to m_bfbld_meta_buffer, m_had_hist:%d, meta buf size:%zu",
      m_had_hist, tuning_data.p2_meta_buffer.getBufferSize());
    m_had_hist = 1;
  } else if (m_had_hist == 1 &&
             tuning_control.stage == NSIspTuning::EStage_BFBLD_REF) {
    mtk_img_uapi_meta_raw_stats_cfg* reg_out =
    reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));

    CAT_LOGD("[CAT][MFNR] fixedTuning_copy:1");
    HAL_LLD1("copy from m_bfbld_meta_buffer, meta buffer size:%zu",
      tuning_data.p2_meta_buffer.getBufferSize());
    memcpy(reg_out, &m_bfbld_meta_buffer[0],
      tuning_data.p2_meta_buffer.getBufferSize());
    reg_out->prot.tncs_t1_tuning_enable = 0;
    reg_out->prot.rgbbin_t1_tuning_enable = 0;
  } else if (tuning_control.stage == NSIspTuning::EStage_BFME) {
    MINT32 req_index = -1;
    NSCam::IMetadata::getEntry<MINT32>(control_from_camsys.halMeta,
          MTK_HAL_REQUEST_INDEX, req_index);

    MBOOL isGolden = false;
    if (NSCam::IMetadata::getEntry<MBOOL>(control_from_camsys.halMeta,
            MTK_FEATURE_BSS_ISGOLDEN, isGolden)) {
      if (isGolden == MTRUE) {
        memcpy(&m_bfme_meta_buffer,
               reinterpret_cast<void*>(tuning_data.p2_meta_buffer.getVa()),
               sizeof(mtk_img_uapi_meta_raw_stats_cfg));
        m_had_bfme = true;
        HAL_LLD1("save to m_bfme_meta_buffer, req index:%d", req_index);
      } else {
        HAL_LLD1("MTK_FEATURE_BSS_ISGOLDEN:%d, req index:%d",
                 isGolden, req_index);
      }
    }
    if (m_had_bfme && !isGolden) {
      mtk_img_uapi_meta_raw_stats_cfg* reg_out =
      reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
        reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));
      memcpy(reg_out, &m_bfme_meta_buffer,
        sizeof(mtk_img_uapi_meta_raw_stats_cfg));
      HAL_LLD1("copy from m_bfme_meta_buffer, req index:%d", req_index);
    }
  } else if (tuning_control.stage == NSIspTuning::EStage_MCDS_F1) {
    mtk_img_uapi_meta_raw_stats_cfg* reg_out =
    reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));
    HAL_LLD1("MFNR force set MSKO_INV = 1");
    reg_out->prot.wpe_e1a.WPE_TOP_CTL_FMT_SEL.bits.WPE_TOP_MSK_INV_EN = 1;
    reg_out->prot.wpe_e1b.WPE_TOP_CTL_FMT_SEL.bits.WPE_TOP_MSK_INV_EN = 1;
#if EN_WPE_E1C
    reg_out->prot.wpe_e1c.WPE_TOP_CTL_FMT_SEL.bits.WPE_TOP_MSK_INV_EN = 1;
#endif
  } else if (
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F0 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F1 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F2 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F3 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F4 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F5 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F6 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F0 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F1 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_CSMCS_F1 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F2 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F3 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F4 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F5 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F6) {
    if (!m_had_db && m_DbParam != nullptr) {
      std::shared_ptr<ITuningDataProvider> provider_;

      // get sensor dev
      auto sensor_list = NSCam::IHalSensorList::get();
      if (sensor_list == nullptr) {
        HAL_LLE1("fail to get hal sensor list");
      }
      MINT32 sensor_dev_ = sensor_list->querySensorDevIdx(m_sensor_idx);

      // create ITuningDataProvider
      provider_ = ITuningDataProvider::createInstance(
              m_sensor_idx, sensor_dev_, 0);

      CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO qry;
      NSCam::IMetadata::Memory qry_info;
      if (NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
          control_from_camsys.halMeta,
          MTK_ISP_ATMS_MAPPING_INFO_WITH_SYSTEM_INFO, qry_info)) {
        if (qry_info.editArray() != nullptr)
          memcpy(&qry, qry_info.editArray(),
                sizeof(CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO));
      } else {
        HAL_LLW1(
          "cannot parse MTK_ISP_ATMS_MAPPING_INFO_WITH_SYSTEM_INFO, "
          "use latest mapping info instead");
        provider_->getLatestMappingInfo(qry);
      }

      MINT64 feature = 0;
      if (!NSCam::IMetadata::getEntry<MINT64>(control_from_camsys.halMeta,
              MTK_TUNING_FEATURE_CAPTURE_HINT, feature)) {
        HAL_LLE1("cannot parse MTK_TUNING_FEATURE_CAPTURE_HINT");
        feature = NSIspTuning::EFeature_Capture_mfnr;
      }

      qry.mapping_info.eFeature = static_cast<NSIspTuning::EFeature_T>(feature);
      qry.mapping_info.eStage = (NSIspTuning::EStage_T)tuning_control.stage;
      qry.mapping_info.eAction = EAction_Capture;

      if (control_from_camsys.appMeta != nullptr) {
        control_from_camsys.appMeta->burstRead([&]
          (const NSCam::IMetadata::BurstEntry &entry) {
          std::vector<int32_t> v_custom_feature;
          int err =
            entry.readEntries<int32_t>(
                              MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING,
                              v_custom_feature);
          HAL_LLD1("v_custom_feature size:%zu", v_custom_feature.size());
          if (v_custom_feature.size() > 0) {
            qry.mapping_info.eCustomFeature =
              static_cast<NSIspTuning::ECustomFeature_T>
                (v_custom_feature.at(0));
          }
          if (v_custom_feature.size() > 1) {
            qry.mapping_info.eCustomFeature2 =
              static_cast<NSIspTuning::ECustomFeature2_T>
                (v_custom_feature.at(1));
          }
          return 0;
        });
      }

      HAL_LLD1(
        "query tuning with feature:%ld, stage:%ld, flash:%u force:%u, "
        "custom Feature:%d, custom feature2:%d",
        feature, static_cast<MINT64>(tuning_control.stage),
        qry.mapping_info.eFlash, false, qry.mapping_info.eCustomFeature,
        qry.mapping_info.eCustomFeature2);

      auto size = sizeof(isp_swtnr_Param);
      provider_->readDataForFeature(
              static_cast<void*>(m_DbParam.get()),
              size, NSIspTuning::EModuleDB_SW_TNR, qry);
      m_had_db = true;
    }
    if (tuning_control.stage == NSIspTuning::EStage_AFBLD_F0) {
      m_had_hist = false;
      m_had_bfme = false;
      m_had_db = false;
    }

    mtk_img_uapi_meta_raw_stats_cfg* reg_out =
    reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));

    int scale_total = 0, scale_index = 0, frame_total = 0, frame_index = 0;

    if (!NSCam::IMetadata::getEntry<MINT32>(
                control_imgsys.halMeta,
                MTK_ISP_TNR_FRAME_INDEX, frame_index)) {
      HAL_LLE1("cannot get MTK_ISP_TNR_FRAME_INDEX");
    }
    if (!NSCam::IMetadata::getEntry<MINT32>(
                control_imgsys.halMeta,
                MTK_ISP_TNR_FRAME_TOTAL, frame_total)) {
      HAL_LLE1("cannot get MTK_ISP_TNR_FRAME_TOTAL");
    }
    if (!NSCam::IMetadata::getEntry<MINT32>(
                control_imgsys.halMeta,
                MTK_ISP_TNR_SCALE_INDEX, scale_index)) {
      HAL_LLE1("cannot get MTK_ISP_TNR_SCALE_INDEX");
    }
    if (!NSCam::IMetadata::getEntry<MINT32>(
                control_imgsys.halMeta,
                MTK_ISP_TNR_TOTAL_SCALE, scale_total)) {
      HAL_LLE1("cannot get MTK_ISP_TNR_TOTAL_SCALE");
    }

    if (sizeof(isp_swtnr_Param) == sizeof(TNR_SW_EXIF)) {
      TNR_SW_EXIF* p_exif_4_mfnr = NULL;
      if (exif.valid) {
        // Setup ISP EXIF SW TAG Pointer
        AAA_DEBUG_INFO2_T& rDbgIspInfo =
          *reinterpret_cast<AAA_DEBUG_INFO2_T*>(&(exif.data[0]));
        void* pIspSwTags =
          reinterpret_cast<void*>(&rDbgIspInfo.rISPDebugInfo.debugInfo.tags[0]);

        p_exif_4_mfnr = reinterpret_cast<TNR_SW_EXIF*>(
          GET_SW_TAG_POINTER(TNR, sizeof(TNR_SW_EXIF), pIspSwTags));

        if (p_exif_4_mfnr != nullptr && m_DbParam != nullptr) {
          HAL_LLD1("copy sw_tnr params to sw_tag, size:%zu",
                  sizeof(isp_swtnr_Param));
          memcpy(p_exif_4_mfnr, m_DbParam.get(), sizeof(isp_swtnr_Param));
        }
      } else {
        HAL_LLW1("ExifInfoP2 is not valid");
      }
    } else {
      HAL_LLW1(
        "size of isp_swtnr_Param:%zu is not equal to TNR_SW_EXIF:%zu",
        sizeof(isp_swtnr_Param), sizeof(TNR_SW_EXIF));
    }

    if (m_DbParam != nullptr) {
      HAL_LLD1(
        "TNR_SW2HW_MFNR scale total:%d, index:%d. frame total:%d, index:%d",
        scale_total, scale_index, frame_total, frame_index);

      TNR_SW2HW_MFNR(*m_DbParam,
                    reg_out->prot.tnr_d1,
                    reg_out->prot.tnr_param,
                    scale_total,
                    scale_index,
                    frame_total,
                    frame_index,
                    1,
                    imgsys_info.tnr_tcy_curve.data());
    } else {
      HAL_LLW1("m_DbParam is nullptr!");
    }
  }

  HAL_LLD1("-");
  return true;
}

