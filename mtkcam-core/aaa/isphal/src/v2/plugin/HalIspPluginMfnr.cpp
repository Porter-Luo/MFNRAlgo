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

// For systrace
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <aaa_trace.h>

// v4l2 header
#define LOG_TAG "HalIspPluginMfnr"
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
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
#include <unordered_set>  // std unordered_set


static mtk::ispcf::HalIspPluginMfnrFactory pluginFactory;
using mtk::isphal::v1::ITuningDataProvider;

static std::unordered_set<mtk::ispcf::Tup, mtk::ispcf::tuple_hash>
  g_select_method = {
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_BFBLD_BASE,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_BFBLD_REF,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_BFME,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F6,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F5,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F4,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F3,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F2,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F1,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_MSBLD_F0,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F6,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F5,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F4,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F3,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F2,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F1,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_mfnr,
                    NSIspTuning::EStage_AFBLD_F0,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_BFBLD_BASE,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_BFBLD_REF,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_BFME,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F6,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F5,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F4,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F3,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F2,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F1,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_MSBLD_F0,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F6,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F5,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F4,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F3,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F2,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F1,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_remosaic_mfnr,
                    NSIspTuning::EStage_AFBLD_F0,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF)
};

mtk::ispcf::HalIspPluginMfnr::
HalIspPluginMfnr(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method),
    m_had_hist(false),
    m_had_db(false),
    m_had_bfme(false) {
  m_DbParam = std::make_shared<isp_swtnr_Param>();
  memset(&m_bfblf_meta_buffer, 0, sizeof(m_bfblf_meta_buffer));
  memset(&m_bfme_meta_buffer, 0, sizeof(m_bfme_meta_buffer));
}

std::shared_ptr<mtk::ispcf::IHalIspPlugin>
mtk::ispcf::HalIspPluginMfnrFactory::
createPlugin(int32_t sensor_idx) {
  return std::make_shared<
    mtk::ispcf::HalIspPluginMfnr>(sensor_idx);
}

bool
mtk::ispcf::HalIspPluginMfnr::doImgSysPreProc(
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
mtk::ispcf::HalIspPluginMfnr::doImgSysPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& exif) {
  MTKISPHAL_LOGD("[%s] +", __FUNCTION__);

  if (tuning_control.stage == NSIspTuning::EStage_BFBLD_BASE) {
    // copy result of bfbld_base tuning
    memcpy(&m_bfblf_meta_buffer,
           reinterpret_cast<void*>(tuning_data.p2_meta_buffer.getVa()),
           sizeof(mtk_img_uapi_meta_raw_stats_cfg));

    MTKISPHAL_LOGD("[%s] save to m_bfblf_meta_buffer, m_had_hist:%d",
      __FUNCTION__, m_had_hist);
    m_had_hist = 1;
  } else if (m_had_hist == 1 &&
             tuning_control.stage == NSIspTuning::EStage_BFBLD_REF) {
    mtk_img_uapi_meta_raw_stats_cfg* reg_out =
    reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));

    MTKISPHAL_LOGD("[%s] copy from m_bfblf_meta_buffer", __FUNCTION__);
    CAT_LOGD("[CAT][MFNR] fixedTuning_copy:1");
    memcpy(reg_out, &m_bfblf_meta_buffer,
      sizeof(mtk_img_uapi_meta_raw_stats_cfg));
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
        MTKISPHAL_LOGD("[%s] save to m_bfme_meta_buffer, req index:%d",
            __FUNCTION__, req_index);
      } else {
        MTKISPHAL_LOGD("[%s] MTK_FEATURE_BSS_ISGOLDEN:%d, req index:%d",
            __FUNCTION__, isGolden, req_index);
      }
    } else if (m_had_bfme) {
      mtk_img_uapi_meta_raw_stats_cfg* reg_out =
      reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
        reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));
      memcpy(reg_out, &m_bfme_meta_buffer,
        sizeof(mtk_img_uapi_meta_raw_stats_cfg));
      MTKISPHAL_LOGD("[%s] copy from m_bfme_meta_buffer, req index:%d",
          __FUNCTION__, req_index);
    } else {
      MTKISPHAL_LOGD("[%s] should not be here, req index:%d",
          __FUNCTION__, req_index);
    }
  }

  if (tuning_control.stage == NSIspTuning::EStage_MSBLD_F0 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F1 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F2 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F3 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F4 ||
      tuning_control.stage == NSIspTuning::EStage_MSBLD_F5 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F0 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F1 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F2 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F3 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F4 ||
      tuning_control.stage == NSIspTuning::EStage_AFBLD_F5 ) {
    if (!m_had_db && m_DbParam != nullptr) {
      std::shared_ptr<ITuningDataProvider> provider_;

      // get sensor dev
      auto sensor_list = NSCam::IHalSensorList::get();
      if (sensor_list == nullptr) {
        MTKISPHAL_LOGE("fail to get hal sensor list");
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
        memcpy(&qry, qry_info.editArray(),
                sizeof(CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO));
      } else {
        MTKISPHAL_LOGW(
          "cannot parse MTK_ISP_ATMS_MAPPING_INFO_WITH_SYSTEM_INFO, "
          "use latest mapping info instead");
        provider_->getLatestMappingInfo(qry);
      }

      MINT64 feature = 0;
      if (!NSCam::IMetadata::getEntry<MINT64>(control_from_camsys.halMeta,
              MTK_TUNING_FEATURE_CAPTURE_HINT, feature)) {
        MTKISPHAL_LOGE("cannot parse MTK_TUNING_FEATURE_CAPTURE_HINT");
        feature = NSIspTuning::EFeature_Capture_mfnr;
      }

      qry.mapping_info.eFeature = static_cast<NSIspTuning::EFeature_T>(feature);
      qry.mapping_info.eStage = (NSIspTuning::EStage_T)tuning_control.stage;
      qry.mapping_info.eAction = EAction_Capture;

      int32_t custom_feature = -999;
      if (NSCam::IMetadata::getEntry<int32_t>(control_from_camsys.appMeta,
              MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING, custom_feature)) {
        MTKISPHAL_LOGD("get custom capture hit:%d", custom_feature);
        if (custom_feature != -999) {
            qry.mapping_info.eCustomFeature =
            static_cast<NSIspTuning::ECustomFeature_T>(custom_feature);
        }
      }

      MTKISPHAL_LOGD(
        "query tuning with feature:%lld, stage:%lld, flash:%u force:%u, "
        "custom Feature:%d",
        feature, static_cast<MINT64>(tuning_control.stage),
        qry.mapping_info.eFlash, false, qry.mapping_info.eCustomFeature);

      auto size = sizeof(isp_swtnr_Param);
      provider_->readDataForFeature(
              static_cast<void*>(m_DbParam.get()),
              size, NSIspTuning::EModuleDB_SW_TNR, qry);
      m_had_db = true;
    }
    if (tuning_control.stage == NSIspTuning::EStage_AFBLD_F0)
      m_had_db = false;

    mtk_img_uapi_meta_raw_stats_cfg* reg_out =
    reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tuning_data.p2_meta_buffer.getVa()));

    int scale_total = 0, scale_index = 0, frame_total = 0, frame_index = 0;

    if (!NSCam::IMetadata::getEntry<MINT32>(
                control_imgsys.halMeta,
                MTK_ISP_TNR_FRAME_INDEX, frame_index)) {
      MTKISPHAL_LOGE("cannot get MTK_ISP_TNR_FRAME_INDEX");
    }
    if (!NSCam::IMetadata::getEntry<MINT32>(
                control_imgsys.halMeta,
                MTK_ISP_TNR_FRAME_TOTAL, frame_total)) {
      MTKISPHAL_LOGE("cannot get MTK_ISP_TNR_FRAME_TOTAL");
    }
    if (!NSCam::IMetadata::getEntry<MINT32>(
                control_imgsys.halMeta,
                MTK_ISP_TNR_SCALE_INDEX, scale_index)) {
      MTKISPHAL_LOGE("cannot get MTK_ISP_TNR_SCALE_INDEX");
    }
    if (!NSCam::IMetadata::getEntry<MINT32>(
                control_imgsys.halMeta,
                MTK_ISP_TNR_TOTAL_SCALE, scale_total)) {
      MTKISPHAL_LOGE("cannot get MTK_ISP_TNR_TOTAL_SCALE");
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

        MTKISPHAL_LOGD("[%s] copy sw_tnr params to sw_tag, size:%zu",
          __FUNCTION__, sizeof(isp_swtnr_Param));
        memcpy(p_exif_4_mfnr, m_DbParam.get(), sizeof(isp_swtnr_Param));
      } else {
        MTKISPHAL_LOGW("ExifInfoP2 is not valid");
      }
    } else {
      MTKISPHAL_LOGW(
        "size of isp_swtnr_Param:%zu is not equal to TNR_SW_EXIF:%zu",
        sizeof(isp_swtnr_Param), sizeof(TNR_SW_EXIF));
    }

    MTKISPHAL_LOGD(
      "[%s] TNR_SW2HW_MFNR scale total:%d, index:%d. frame total:%d, index:%d",
      __FUNCTION__, scale_total, scale_index, frame_total, frame_index);

    TNR_SW2HW_MFNR(*m_DbParam,
                   reg_out->prot.tnr_d1,
                   reg_out->prot.tnr_param,
                   scale_total,
                   scale_index,
                   frame_total,
                   frame_index,
                   1);
  }

  MTKISPHAL_LOGD("[%s] -", __FUNCTION__);
  return true;
}

