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

#define LOG_TAG "HalIspTemplate"

// For Metadata
#include <mtkcam-android/utils/metastore/IMetadataProvider.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/thirdparty/mtk/mtk_streaming_feature_type.h>

// For NodeID
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>
#include <mtkcam-interfaces/hw/camsys/P1_dma.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>

#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>

// FD Transformation
#include <mtkcam-core/feature/FaceDetection/fd_warp_convert.h>

// metadata helper
#include <metadata_helper/MetadataHelper.h>
#include <public/aaa_hal_common.h>

// debug header
#include <dbg_aaa_param.h>
// #include <debug_exif/dbg_id_param.h>  // for DEBUG_XXX_KEY_ID
#include <private/aaa_utils.h>

// v4l2 header
#include <HalIspAdapterImpBase.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

using NSCam::IMetadataProvider;
using NSCam::camsys::pipemgr::isp7::NodeId;
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::eSensorId;
using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::IOdtUtils;
using NSCam::TuningUtils::mtk_tuning_cfg_info;
using NSCam::TuningUtils::MtkTuningError;
using NSCam::TuningUtils::NddCommon;
using NSCam::TuningUtils::NddData;

// Sandbox IPC
#include <HalIspIPCClient.h>

// face header
#include <faces.h>

#define ABS(a) ((a) > 0 ? (a) : -(a))

// std c++
#include <algorithm>      // std max
#include <memory>         // std make_unique
#include <mutex>          // std mutex
#include <string>         // std string
#include <tuple>          // std tuple
#include <unordered_map>  // std unordered_map
#include <utility>        // std pair
#include <vector>         // std vector
#include <new>            // std bad_alloc

// Guarantee the config magic num from p1 node
#define HAL_ISP_CONFIG_MAGIC (1)

#define CAMSYS_MOCK_PROP "vendor.halisp.camsys_mock.enable"
#define IMGSYS_MOCK_PROP "vendor.halisp.imgsys_mock.enable"
static int32_t camsys_mock_en = 0;
static int32_t imgsys_mock_en = 0;

typedef std::pair<size_t, uint64_t> instance_key;

struct instance_struct {
  std::mutex instance_lock;
  std::weak_ptr<mtk::ispcf::IHalISPAdapter> instance;
};

struct my_hash {
  std::size_t operator()(const instance_key& ins) const {
    return ins.first ^ ins.second;
  }
};

static std::
    unordered_map<instance_key, instance_struct, my_hash>
        gMultitonHalIspImp;
static std::mutex g_multiton_lock;

// backup caminfo
typedef struct {
  bool valid;
  mtk::isphal::v1_0::IspPerframeControl caminfo;
  mtk::isphal::v1_0::IspReadOnlyControl caminfo_3a;
} backup_caminfo_t;

static std::unordered_map<size_t, backup_caminfo_t> gMultitonBackupCaminfo;
static std::mutex g_backup_caminfo_lock;

static bool isActionCapture(int action) {
  return (action == NSIspTuning::EAction_Capture) ? true : false;
}
std::shared_ptr<mtk::ispcf::IHalISPAdapter>
mtk::ispcf::IHalISPAdapter::createInstance(size_t sensor_idx, uint64_t userId) {
  instance_struct* singleton = nullptr;

  {
    std::lock_guard<std::mutex> lock(g_multiton_lock);

    singleton = &gMultitonHalIspImp[std::make_pair(sensor_idx, userId)];
  }

  std::shared_ptr<mtk::ispcf::IHalISPAdapter> HalIspInstance = nullptr;

  {
    std::lock_guard<std::mutex> lock(singleton->instance_lock);

    HalIspInstance = singleton->instance.lock();

    if (HalIspInstance.get() == nullptr) {
      HalIspInstance = std::make_shared<mtk::ispcf::HalISPAdapterImpBase>(
          (int32_t const)sensor_idx, userId);
      {
        std::lock_guard<std::mutex> lock(g_multiton_lock);

        gMultitonHalIspImp[std::make_pair(sensor_idx, userId)].instance =
            HalIspInstance;
      }

      MTKISPHAL_LOGD(
          "[%s] allocate instance for idx %lu, "
          "user id %lu, addr (%p)",
          __FUNCTION__, sensor_idx, userId, HalIspInstance.get());
    } else {
      MTKISPHAL_LOGD("[%s] get idx %lu, user id %lu, addr (%p)", __FUNCTION__,
                     sensor_idx, userId, HalIspInstance.get());
    }
  }

  return HalIspInstance;
}

mtk::ispcf::HalISPAdapterImpBase::HalISPAdapterImpBase(MINT32 const i4SensorIdx,
                                                       uint64_t userId)
    : m_i4LogEn(HALISP_LOG_SET_P1 | HALISP_LOG_SET_P2),
      m_i4DbCheckLogEn(0),
      m_Lock(),
      m_rResultMtx(),
      m_i4SensorIdx(i4SensorIdx),
      m_i4SensorDev(0),
      m_user_id(userId),
      m_i4SubsampleCount(1),
      m_u1ColorCorrectMode(MTK_COLOR_CORRECTION_MODE_FAST),
      m_i4TestSensorPatternMode(MTK_SENSOR_TEST_PATTERN_MODE_OFF),
      m_bIsCapEnd(0),
      m_P1CamInfo(),
      m_FD_enable(false) {
  MINT32 sensor_dev = NS3Av3::mapSensorIdxToDev(i4SensorIdx);
  if (sensor_dev != -1) {
    m_i4SensorDev = sensor_dev;
  }
  MINT32 sensor_id = NS3Av3::mapSensorIdxToSensorId(i4SensorIdx);
  if (sensor_id != -1) {
    m_i4SensorId = sensor_id;
  }

#ifdef ISPHAL_FAKE_SENSOR
  // For 7.0 EP only, to be remove this part after FPGA test done
  m_i4SensorIdx = 0;
  m_i4SensorDev = 1;

  MTKISPHAL_LOGD("[%s] FPGA EP id %d, idx %d", __FUNCTION__, m_i4SensorDev,
                 m_i4SensorIdx);
#endif

  MTKISPHAL_LOGD(
    "[%s] dev %d, idx %d, user %llu, addr (%p) sensor id %d, prop en %d",
    __FUNCTION__, m_i4SensorDev, m_i4SensorIdx, m_user_id, this,
    m_i4SensorId, mtk::isphal::CHECK_PROP_EN());

#if IS_BUILD_USER == 0
  m_i4LogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.camera.isp.log_level",
                                  HALISP_LOG_SET_P1 | HALISP_LOG_SET_P2);
#else
  m_i4LogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.camera.isp.log_level", 0);
#endif

  m_i4DbCheckLogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.camera.isp.db_check_log", 0);

  m_i4RecorderEnable = mtk::isphal::FORCE_GET_PROP(
      "vendor.debug.camera.scenarioRecorder.enable", 0);  // 0:disable, 1:enable

  m_AI_3A_Enable = mtk::isphal::FORCE_GET_PROP("vendor.debug.ai3a_flow.enable",
                                               0);  // 0:disable, 1:enable

  camsys_mock_en = mtk::isphal::GET_PROP(CAMSYS_MOCK_PROP, 0);
  imgsys_mock_en = mtk::isphal::GET_PROP(IMGSYS_MOCK_PROP, 0);

  memset(&m_FD_info, 0, sizeof(m_FD_info));

  m_pHalisp = isphal::v1::IHalIsp::createInstance(m_i4SensorDev,
                                                  m_i4SensorIdx, m_user_id);

  m_pPluginNotifier = IPluginNotifier::createInstance(m_i4SensorIdx);

  m_cache_flusher = std::make_shared<NSCam::CacheFlusher>();
  mpGyroMVProvider =
    NSCam::Utils::GyroMVProvider::createInstance("isphal");
  if (!mpGyroMVProvider) {
    MTKISPHAL_LOGE("mpGyroMVProvider is null");
  }

  // pre-alloc cache buffer
  {
    std::lock_guard<std::mutex> lock(camsys_meta_mutex);

    mtk_isp_buf_info bufferInfo;
    m_pHalisp->queryISPBufferInfo(&bufferInfo);

    camsys_meta_version = bufferInfo.camsys_meta_version;
  }
}

mtk::ispcf::HalISPAdapterImpBase::~HalISPAdapterImpBase() {
  MTKISPHAL_LOGD("[%s] destory dev %d, idx %d, id %d, user %llu, addr %p",
                 __FUNCTION__, m_i4SensorDev, m_i4SensorIdx, m_i4SensorId,
                 m_user_id, this);

  m_cache_flusher = nullptr;

  m_pHalisp = nullptr;
  if (m_gro_result.mv != NULL) {
    free(m_gro_result.mv);
    free(m_gro_result.valid_gyro_num);
    m_gro_result.mv = NULL;
  }
  mpGyroMVProvider = nullptr;
}

bool mtk::ispcf::HalISPAdapterImpBase::init4CamSys(const char* strUser,
                                                   bool mock) {
  m_P1CamInfo.mock_camsys = mock;
  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::uninit4Camsys(const char* strUser) {
  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::config4Camsys(
    const mtk_isp_config& rConfigInfo) {
  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_i4SubsampleCount != rConfigInfo.sub_sample_count) {
    MTKISPHAL_LOGD("[%s] sub_sample_count(%d, %d)", __FUNCTION__,
                   m_i4SubsampleCount, rConfigInfo.sub_sample_count);
    m_i4SubsampleCount = rConfigInfo.sub_sample_count;

    // TBD do not call p1 driver(tuning mgr) directly
    // configTuning(rConfigInfo.i4SubsampleCount);
  }

  mtk::isphal::Size tg_size(rConfigInfo.tg_width, rConfigInfo.tg_height);
  m_P1CamInfo.rCropRzInfo.sTGout = tg_size;

  // set default profile
  // set default feature, stage, SensorFeatureMode, customHint
  m_P1CamInfo.rMapping_Info.eStage = NSIspTuning::EStage_P1;
  m_P1CamInfo.rMapping_Info.eCustomFeature = NSIspTuning::ECustomFeature_OFF;

  int64_t _feature = -999;
  mtk::hal3a::QUERY_ENTRY_SINGLE(rConfigInfo._halMeta,
                            MTK_TUNING_FEATURE_STREAMING_HINT, &_feature);
  if (_feature != -999) {
    m_P1CamInfo.rMapping_Info.eFeature =
      static_cast<NSIspTuning::EFeature_T>(_feature);
  } else {
    m_P1CamInfo.rMapping_Info.eFeature =
      NSIspTuning::EFeature_Preview;
  }

  int64_t _sensor_feature = -999;
  mtk::hal3a::QUERY_ENTRY_SINGLE(rConfigInfo._halMeta, MTK_SENSOR_FEATURE_MODE,
                                 &_sensor_feature);
  if (_sensor_feature != -999) {
    m_P1CamInfo.rMapping_Info.eSensorFeature =
      static_cast<NSIspTuning::ESensorFeature_T>(_sensor_feature);
  } else {
    m_P1CamInfo.rMapping_Info.eSensorFeature =
      NSIspTuning::ESensorFeature_OFF;
  }

  // P1 YUV Port Info
  m_P1CamInfo.p1_yuv_port = 0x0111;  // rConfigInfo.direct_yuv_path;
  m_P1CamInfo.bYUV_after_rrz = rConfigInfo.yuv_after_rrz;

  MINT32 i4fus_num = 0;
  MINT32 i4hwhdr_type = 0;
  mtk::hal3a::QUERY_ENTRY_SINGLE(rConfigInfo._halMeta, MTK_3A_ISP_FUS_NUM,
                                 &i4fus_num);
  mtk::hal3a::QUERY_ENTRY_SINGLE(rConfigInfo._halMeta,
                                 MTK_HDR_FEATURE_HDR_HAL_MODE, &i4hwhdr_type);
  m_P1CamInfo.hwhdr_info.i4fus_num = i4fus_num;

  if (i4fus_num > 1) {
    if ((i4hwhdr_type ==
         MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) ||
        (i4hwhdr_type == MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_PREVIEW)) {
      std::vector<int32_t> ae_exp_level;
      mtk::hal3a::GET_ENTRY_ARRAY_TO_VECTOR(rConfigInfo._halMeta,
                                            MTK_3A_FEATURE_AE_EXPOSURE_LEVEL,
                                            &ae_exp_level);
      if ((ae_exp_level.size() > 0) &&
          (ae_exp_level.at(0) == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL)) {
        m_P1CamInfo.hwhdr_info.hdr_type =
            isphal::v1_0::EISP_HWHDRType_mStreamNESE;
      } else {
        m_P1CamInfo.hwhdr_info.hdr_type =
            isphal::v1_0::EISP_HWHDRType_mStreamSENE;
      }
    } else {
      m_P1CamInfo.hwhdr_info.hdr_type = isphal::v1_0::EISP_HWHDRType_Stagger;
    }
  } else {
    m_P1CamInfo.hwhdr_info.hdr_type = isphal::v1_0::EISP_HWHDRType_None;
  }

  IMetadataProvider* pMetadataProvider =
      NSCam::NSMetadataProviderManager::valueFor(m_i4SensorIdx);
  if (pMetadataProvider) {
    IMetadata r_static_meta = pMetadataProvider->getMtkStaticCharacteristics();
    mtk::hal3a::QUERY_ENTRY_SINGLE(
        r_static_meta, MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION, &active_array_rect);
  }

  std::vector<int32_t> yuvo_info;
  mtk::hal3a::GET_ENTRY_ARRAY_TO_VECTOR(rConfigInfo._halMeta,
                                        MTK_P1NODE_DS_MODE,
                                        &yuvo_info);

  if ((yuvo_info.size() * sizeof(int32_t)) % sizeof(mtk_yuvo_info) == 0) {
    int info_num =
      (yuvo_info.size() * sizeof(int32_t)) / sizeof(mtk_yuvo_info);
    mtk_yuvo_info* all_info =
      reinterpret_cast<mtk_yuvo_info*>(yuvo_info.data());

    for (int i = 0; i < info_num; i++) {
      int32_t port = all_info[i].port;
      int32_t down_scale_mode = all_info[i].ds_mode;

      if (port == NSCam::camsys::p1dma::YUV_R2) {
        m_P1CamInfo.yuvo_ds_mode_info.yuvo_r2_ds = down_scale_mode;
      } else if (port == NSCam::camsys::p1dma::YUV_R4) {
        m_P1CamInfo.yuvo_ds_mode_info.yuvo_r4_ds = down_scale_mode;
      }
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_META,
                        "[%s] port, down_scale (%d, %d)",
                        __FUNCTION__, port, down_scale_mode);
    }
  } else {
    MTKISPHAL_LOGE("[%s] yuvo_info size(%lu) unexpected",
      __FUNCTION__, yuvo_info.size());
  }

  MINT32 drzh1n_path_select = 0;
  if (mtk::hal3a::QUERY_ENTRY_SINGLE(rConfigInfo._halMeta,
                                     MTK_ISP_P1_ME_PATH_SELECT,
                                     &drzh1n_path_select)) {
    m_P1CamInfo.drzh1n_path_select = drzh1n_path_select;
  }

  // get raw bit depth
  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  NSCam::SensorStaticInfo sensorStaticInfo;

  if (pHalSensorList) {
    pHalSensorList->querySensorStaticInfo(m_i4SensorDev, &sensorStaticInfo);
    m_P1CamInfo.ob_pedestal = sensorStaticInfo.OB_pedestal;
  } else {
    MTKISPHAL_LOGE("pHalSensorList is NULL");
  }

  MTKISPHAL_LOGD("[%s] config i4SubsampleCount(%d) tg(%d, %d) "
                 "youvo_ds(r2:%d/r4:%d) drz1n_sel(%d) ob_pedestal(%d)",
                 __FUNCTION__,
                 rConfigInfo.sub_sample_count,
                 rConfigInfo.tg_width, rConfigInfo.tg_height,
                 m_P1CamInfo.yuvo_ds_mode_info.yuvo_r2_ds,
                 m_P1CamInfo.yuvo_ds_mode_info.yuvo_r4_ds,
                 m_P1CamInfo.drzh1n_path_select,
                 m_P1CamInfo.ob_pedestal);

  // MTKISPHAL_LOGD("[%s]- After Bin Raw Size(%dx%d)", __FUNCTION__,
  // rNewConfigParam.u4ISPRawWidth, rNewConfigParam.u4ISPRawHeight);
  return MTRUE;
}

void mtk::ispcf::HalISPAdapterImpBase::setSensorMode(int32_t i4SensorMode) {
  std::lock_guard<std::mutex> lock(m_Lock);

  if (mpGyroMVProvider) {
    if (m_gro_result.mv != NULL) {
      MTKISPHAL_LOGD("m_gro_result.mv is not null, free mv and num");
      free(m_gro_result.mv);
      free(m_gro_result.valid_gyro_num);
      m_gro_result.mv = NULL;
    }
    mpGyroMVProvider->queryGyroMVInfo(m_gro_result.mvSize,
                                      m_gro_result.gyroNumSize);

    MTKISPHAL_LOGD("[%s] mvSize, gyroNumSize (%d,%d)",
      __FUNCTION__, m_gro_result.mvSize, m_gro_result.gyroNumSize);

    if (m_gro_result.mvSize > 0) {
      void* mallocByMvSize = malloc(m_gro_result.mvSize);
      if (!mallocByMvSize) {
        MTKISPHAL_LOGE("Malloc fail: mallocByMvSize(%p)", mallocByMvSize);
      } else {
        m_gro_result.mv = reinterpret_cast<MUINT8*>(mallocByMvSize);
      }
      void* mallocByGyroSize = malloc(m_gro_result.gyroNumSize);
      if (!mallocByGyroSize) {
        MTKISPHAL_LOGE("Malloc fail: mallocByGyroSize(%p)", mallocByGyroSize);
      } else {
        m_gro_result.valid_gyro_num =
          reinterpret_cast<MUINT8*>(mallocByGyroSize);
      }
    }
  } else {
    MTKISPHAL_LOGE("mpGyroMVProvider not init yet, create instance fail");
  }

  {
    std::lock_guard<std::mutex> lock(m_qMutex);

    m_isp_info_que.clear();
  }

  MTKISPHAL_LOGD("[%s] mode and clear queue(%d)", __FUNCTION__, i4SensorMode);

  int32_t prev_sensormode = static_cast<int32_t>(
                              m_P1CamInfo.rMapping_Info.eSensorMode);
  if (prev_sensormode != i4SensorMode) {
    MTKISPHAL_LOGD("[%s] switch sensor mode from (%d) to (%d)",
                   __FUNCTION__, prev_sensormode, i4SensorMode);
    m_P1CamInfo.is_switch_sensormode = true;
  }

  m_P1CamInfo.rMapping_Info.eSensorMode =
      static_cast<ESensorMode_T>(i4SensorMode);
}

int mtk::ispcf::HalISPAdapterImpBase::getCamSysMetaTuning(
    uint64_t frmId, uint64_t aaaFrmId,
    const std::vector<mtk::hal3a::v1_0::mtk_hal3a_metaset*>& requestQ,
    const isphal::IspTuningCamsysControl& tuning_control,
    isphal::IspTuningBufferP1& tuning_data) {
  std::lock_guard<std::mutex> lock(m_Lock);

  m_P1CamInfo.i4_sensor_id = m_i4SensorId;
  m_P1CamInfo.mock_camsys = m_P1CamInfo.mock_camsys || (camsys_mock_en != 0);

  // Target structure
  isphal::v1_0::TuningParamP1 tuning_param_p1 = {};
  isphal::v1_0::ReturnParamP1 result_p1 = {};

  // setup input/out data
  tuning_param_p1.cam_info = &m_P1CamInfo;
  tuning_param_p1.cam_info_3a = &m_P1CamInfo_3a;
  result_p1.tuning_data = &tuning_data;

  setupCamsysSelectInfo(tuning_data, result_p1);

  tuning_param_p1.tuning_stat = nullptr;
  tuning_param_p1.tuning_control = tuning_control;

  // convert latest fd info to current sensor mode domain
  m_P1CamInfo.fgFDEnable = m_FD_enable;
  NSCam::FDUtil::convertResultToTargetMode(&m_FD_info, m_i4SensorIdx,
                              m_P1CamInfo.rMapping_Info.eSensorMode);
  m_pHalisp->setFDInfo2Ctrl(m_P1CamInfo, &m_FD_info);

  queryGyroMVInfo(*tuning_param_p1.cam_info);
  tuning_param_p1.cam_info->summary_ret_err = kISPErr_NoErr;

  /*****************************
   *     Special flow - InitReq
   *     Warning : MW set one request only, unlike set three request to HAL3A
   *               So ISP_profile will wrong, this issue need to fix from MW
   *****************************/

  if (tuning_control.fgForce || m_P1CamInfo.mock_camsys) {
    MTKISPHAL_LOGD("[%s] FrameNo(%u), frmId(0x%llx), aaaFrmId(0x%llx ==> "
                   "0x%llx), fgForce(%d), fgDue(%d), mock(%d), m_user_id(%llu)",
                   __FUNCTION__, static_cast<uint32_t>(frmId), frmId,
                   m_P1CamInfo.aaaId, aaaFrmId, tuning_control.fgForce,
                   tuning_control.fgDue, m_P1CamInfo.mock_camsys, m_user_id);

    tuning_param_p1.magic_num = frmId;
    tuning_param_p1.aaa_magic_num = m_P1CamInfo.aaaId = aaaFrmId;
    tuning_param_p1.subsample_count = m_i4SubsampleCount;

    // disable scenario recorder, since there is no halmeta at initReq
    tuning_param_p1.cam_info->sr_para.enable = 0;

    m_pHalisp->getCamSysMetaTuning(&tuning_param_p1, &result_p1);
    getCurrResult(frmId, &result_p1);

    if (!tuning_control.fgForce) {
      // Dummy request had no halmeta
      INdd* ndd = INdd::getInstance();
      std::shared_ptr<IOdtUtils> odt = IOdtUtils::getInstance(m_i4SensorIdx);

      if ((ndd && ndd->is_enable_ndd()) || (odt && odt->is_enable())) {
        // update input
        NddData ndd_data;
        eCategory category;
        ndd->query_ndd_info(requestQ[0]->halMeta, category, ndd_data);
        ndd_data.sensorId = static_cast<eSensorId>(m_i4SensorIdx);

        m_P1CamInfo.rNdd_info.ndd_data = ndd_data;
        m_P1CamInfo.rNdd_info.ndd_category = category;
        // stage for NDD in CamSys is always EStage_P1
        m_P1CamInfo.rNdd_info.ndd_data.stage = EStage_P1;
      }

      int32_t odt_ret = 0;
      odt_ret = OdtMetaBuffer((uint32_t)eModule::kMETA_P1,
        static_cast<uint32_t>(tuning_param_p1.magic_num),
        tuning_param_p1.cam_info->rMapping_Info.eStage, 0,
        tuning_param_p1.cam_info->rNdd_info,
        reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
        result_p1.tuning_data->p1_meta_buffer.getBufferSize());

      MTKISPHAL_LOGD_IF((odt_ret == 0), "ODT(%d), pad is active", odt_ret);
    }

    m_pHalisp->reportStatus4CamSys(&tuning_param_p1, &result_p1);

    return tuning_param_p1.cam_info->summary_ret_err;
  }

  int32_t i4fus_num = 0, i4hwhdr_type = 0;

  std::vector<int32_t> ae_exp_level;

  int retSync2AMode = -1;
  MBOOL sync_2a_mode = false;
  int32_t previous_master_idx = -1;
  std::vector<MINT32> sync2a_master_slave;
  IMetadata* halMeta = const_cast<IMetadata*>(&requestQ[0]->halMeta);

  // burst read for request 0
  int resultHalMeta =
      halMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
        int err = 0;

        err |= entry.readEntry<MINT32>(MTK_3A_ISP_FUS_NUM, i4fus_num);
        err |=
            entry.readEntry<MINT32>(MTK_HDR_FEATURE_HDR_HAL_MODE, i4hwhdr_type);

        if (i4fus_num > 1) {
          if ((i4hwhdr_type ==
               MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) ||
              (i4hwhdr_type == MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_PREVIEW)) {
            err |= entry.readEntries<int32_t>(MTK_3A_FEATURE_AE_EXPOSURE_LEVEL,
                                              ae_exp_level);
          }
        }

        retSync2AMode =
            entry.readEntry<MBOOL>(MTK_MULTI_CAM_SYNC2A_MODE, sync_2a_mode);

        err |= entry.readEntry<MINT32>(MTK_MULTI_CAM_SYNC2A_PREVIOUS_MASTER,
                                       previous_master_idx);
        err |= entry.readEntries<MINT32>(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE,
                                         sync2a_master_slave);
        return err;
      });

  tuning_param_p1.cam_info->hwhdr_info.i4fus_num = i4fus_num;

  if (i4fus_num > 1) {
    if ((i4hwhdr_type ==
         MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) ||
        (i4hwhdr_type == MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_PREVIEW)) {
      if ((ae_exp_level.size() > 0) &&
          (ae_exp_level.at(0) == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL)) {
        tuning_param_p1.cam_info->hwhdr_info.hdr_type =
            isphal::v1_0::EISP_HWHDRType_mStreamNESE;
      } else {
        tuning_param_p1.cam_info->hwhdr_info.hdr_type =
            isphal::v1_0::EISP_HWHDRType_mStreamSENE;
      }
    } else {
      tuning_param_p1.cam_info->hwhdr_info.hdr_type =
          isphal::v1_0::EISP_HWHDRType_Stagger;
    }
  } else {
    tuning_param_p1.cam_info->hwhdr_info.hdr_type =
        isphal::v1_0::EISP_HWHDRType_None;
  }

  if (sync2a_master_slave.size() > 0 && previous_master_idx != -1) {
    int current_master_idx = sync2a_master_slave[0];
    if (previous_master_idx != current_master_idx &&
        current_master_idx == m_i4SensorIdx) {
      tuning_param_p1.cam_info->is_switch_cam = true;
    } else {
      tuning_param_p1.cam_info->is_switch_cam = false;
    }
  } else {
    tuning_param_p1.cam_info->is_switch_cam = false;
  }
  /*****************************
   *     Parse ISP Param & Set All P1 params to ISP
   *****************************/
  MUINT8 i4CapIntent = 0xFF;

  int retModuleMeta = -1;
  IMetadata::Memory moduleRoMeta;

  mtk_hal3a_metaset* it = requestQ[0];

  for (auto it : requestQ) {
    tuning_param_p1.magic_num = frmId;
    tuning_param_p1.aaa_magic_num = aaaFrmId;
    tuning_param_p1.subsample_count = m_i4SubsampleCount;

    IMetadata *appMeta = &it->appMeta, *halMeta = &it->halMeta;

    int64_t _feature = -999, _sensor_feature = -999;
    uint8_t _quadratic_remosaic = 0;
    MSize targetSize;

    // burst read hal meta for each request
    int resultHalMetaQ =
        halMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
          int err = 0;

          err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_STREAMING_HINT,
                                          _feature);
          err |= entry.readEntry<int64_t>(MTK_SENSOR_FEATURE_MODE,
                                          _sensor_feature);

          err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_ISP_REMOSAIC_MODE,
                                          _quadratic_remosaic);

          // parse size info to ATMs
          err |= entry.readEntry<MSize>(MTK_3A_ISP_MDP_TARGET_SIZE, targetSize);

          err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_REQUIRE_EXIF,
                                          tuning_param_p1.is_need_exif);

          retModuleMeta = entry.readEntry<IMetadata::Memory>(
              MTK_ISP_MODULES_CONTROL, moduleRoMeta);

          return err;
        });

    tuning_param_p1.cam_info->rMapping_Info.eFeature =
        static_cast<NSIspTuning::EFeature_T>(_feature);
    tuning_param_p1.cam_info->rMapping_Info.eStage = NSIspTuning::EStage_P1;

    if (_sensor_feature != -999) {
      tuning_param_p1.cam_info->rMapping_Info.eSensorFeature =
          static_cast<NSIspTuning::ESensorFeature_T>(_sensor_feature);
    } else {
      tuning_param_p1.cam_info->rMapping_Info.eSensorFeature =
          NSIspTuning::ESensorFeature_OFF;
    }

    if (_quadratic_remosaic == MTK_ISPRM_MODE_P1_APPLY) {
      tuning_param_p1.cam_info->qrm_enable  = true;
      tuning_param_p1.cam_info->qbpc_enable = true;
    } else {
      tuning_param_p1.cam_info->qrm_enable  = false;
      tuning_param_p1.cam_info->qbpc_enable = false;
    }

    int retZoomRatio = -1, retControlMode = -1;
    int retCustomFeature = -1, retCaptureIntent = -1, retFPS_MAX = -1;
    int retCCMode = -1, retCCMatrix = -1, retTestSensorPatternMode = -1;
    int retAOV_Mode = -1, retAOV_Config = -1, retContrastLevel = -1;

    MFLOAT fZoomRatio = 0;
    uint8_t control_mode = 0;
    MRect scaler_crop_rect = {};
    std::vector<MRational> rMat;
    int32_t aov_mode = 0, aov_config = 0;
    int32_t _custom_feature = -999;
    std::vector<MINT32> fps_range;
    int32_t contrast_level = 0xFF;

    // burst read app meta for each request
    int resultAppMetaQ = appMeta->burstRead([&](
                           const IMetadata::BurstEntry &entry) {
      int err = 0;

      retZoomRatio =
        entry.readEntry<MFLOAT>(MTK_CONTROL_HAL_ZOOM_RATIO, fZoomRatio);
      err |=
        entry.readEntry<MRect>(MTK_SCALER_CROP_REGION, scaler_crop_rect);

      retControlMode = entry.readEntry<uint8_t>(MTK_CONTROL_MODE, control_mode);

      retCaptureIntent =
        entry.readEntry<MUINT8>(MTK_CONTROL_CAPTURE_INTENT, i4CapIntent);

      retCCMode =
        entry.readEntry<MUINT8>(MTK_COLOR_CORRECTION_MODE,
          m_u1ColorCorrectMode);

      retCCMatrix =
        entry.readEntries<MRational>(MTK_COLOR_CORRECTION_TRANSFORM,
          rMat);

      retTestSensorPatternMode =
        entry.readEntry<MINT32>(MTK_SENSOR_TEST_PATTERN_MODE,
          m_i4TestSensorPatternMode);

      retAOV_Mode =
        entry.readEntry<MINT32>(MTK_AOVSERVICE_FEATURE_AOV_MODE, aov_mode);

      retAOV_Config =
        entry.readEntry<MINT32>(MTK_AOVSERVICE_FEATURE_PIPELINE_CONFIG,
          aov_config);

      // Remember that the feature profile will not change so frequently.
      retCustomFeature =
        entry.readEntry<int32_t>(MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING,
          _custom_feature);

      retFPS_MAX =
        entry.readEntries<MINT32>(MTK_CONTROL_AE_TARGET_FPS_RANGE, fps_range);

      retContrastLevel = entry.readEntry<int32_t>(
        MTK_ISP_FEATURE_CONTROL_CONTRAST_LEVEL, contrast_level);

      return err;
    });

    if (retZoomRatio == 0) {
      tuning_param_p1.cam_info->i4ZoomRatio_x100 = (MUINT32)(fZoomRatio * 100);
    } else {
      MTKISPHAL_LOGE("zoom ratio not found in MTK_CONTROL_HAL_ZOOM_RATIO");
    }

    MTKISPHAL_LOGD_IF(m_i4DbCheckLogEn,
      "[CAT][ISP][DB_CHECK][P1] magic_num:%lu retZoomRatio:%d "
      "fZoomRatio:%.6f i4ZoomRatio_x100:%d active_array_rect.s.w:%d "
      "scaler_crop_rect.s.w:%d",
      tuning_param_p1.cam_info->u8Id, retZoomRatio, fZoomRatio,
      tuning_param_p1.cam_info->i4ZoomRatio_x100, active_array_rect.s.w,
      scaler_crop_rect.s.w);

    mtk::isphal::Size tSize(targetSize.w, targetSize.h);
    tuning_param_p1.cam_info->rCropRzInfo.targetSize = tSize;

    if (retControlMode == 0) {
      tuning_param_p1.cam_info->control_mode =
          (control_mode) ? isphal::v1_0::kControlModeOn
                         : isphal::v1_0::kControlModeOff;
    }

    if (retCaptureIntent == 0) {
      if (i4CapIntent != MTK_CONTROL_CAPTURE_INTENT_PREVIEW) {
        tuning_param_p1.capture_mode = isphal::v1_0::kCaptureModeNormal;
      }
    }

    if (retCCMode == 0) {
      if (m_u1ColorCorrectMode == MTK_COLOR_CORRECTION_MODE_TRANSFORM_MATRIX)
        tuning_param_p1.cam_info->color_correction_mode =
            isphal::v1_0::kColorCorrectionModeManual;
      else
        tuning_param_p1.cam_info->color_correction_mode =
            isphal::v1_0::kColorCorrectionModeAuto;
    }

    if (retTestSensorPatternMode == 0) {
      if (m_i4TestSensorPatternMode == MTK_SENSOR_TEST_PATTERN_MODE_OFF)
        tuning_param_p1.cam_info->sensor_test_pattern_mode =
            isphal::v1_0::kSensorTestPatternModeOff;
      else
        tuning_param_p1.cam_info->sensor_test_pattern_mode =
            isphal::v1_0::kSensorTestPatternModeOn;
    }

    if (tuning_param_p1.cam_info->color_correction_mode ==
            isphal::v1_0::kColorCorrectionModeManual && retCCMatrix == 0) {
      for (MINT32 k = 0; k < 9; k++) {
        tuning_param_p1.cam_info->color_correction_transform.mat[k] =
            (0.0f != rMat[k].denominator)
                ? (MFLOAT)rMat[k].numerator / rMat[k].denominator : 0.0f;
      }
    }

    if (retAOV_Mode == 0) {
      tuning_param_p1.cam_info->aov_mode = aov_mode;
    }

    if (retAOV_Config == 0) {
      tuning_param_p1.cam_info->aov_partial_config =
        (aov_config == MTK_AOVSERVICE_FEATURE_PARTIAL_PIPELINE);
    }

    if (retCustomFeature == 0) {
      if (_custom_feature != -999) {
        tuning_param_p1.cam_info->rMapping_Info.eCustomFeature =
            static_cast<NSIspTuning::ECustomFeature_T>(_custom_feature);
      } else {
        tuning_param_p1.cam_info->rMapping_Info.eCustomFeature =
            NSIspTuning::ECustomFeature_OFF;
      }
    }

    if (retFPS_MAX == 0) {
      // 0:min, 1:max
      tuning_param_p1.cam_info->frame_rate = fps_range.at(1);
    }

    tuning_param_p1.cam_info->contrast_level = contrast_level;

    INdd* ndd = INdd::getInstance();
    if (ndd && ndd->is_enable_ndd()) {
      tuning_param_p1.is_need_exif |= 1;
    }
  }

  tuning_param_p1.cam_info->u8Id = frmId;  // update frame number

  if (tuning_param_p1.cam_info->rMapping_Info.eFeature == -999) {
    switch (i4CapIntent) {
      case MTK_CONTROL_CAPTURE_INTENT_PREVIEW:
      case MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG:
        tuning_param_p1.cam_info->rMapping_Info.eFeature =
            NSIspTuning::EFeature_Preview;
        break;

      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD:
      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT:
        tuning_param_p1.cam_info->rMapping_Info.eFeature =
            NSIspTuning::EFeature_Video;
        break;

      default:
        tuning_param_p1.cam_info->rMapping_Info.eFeature =
            NSIspTuning::EFeature_Preview;
        break;
    }
    MTKISPHAL_LOGW("[%s] No Feature: CaptureIntent: %d, Default Feature: %d",
                   __FUNCTION__, i4CapIntent,
                   tuning_param_p1.cam_info->rMapping_Info.eFeature);
  }

  if ((uint8_t)tuning_param_p1.cam_info->rMapping_Info.eFeature >=
      (uint8_t)NSIspTuning::EFeature_NUM) {
    MTKISPHAL_LOGE("P1 Feature (%d) exceed Feature_NUM(%d)",
                   (uint8_t)tuning_param_p1.cam_info->rMapping_Info.eFeature,
                   (uint8_t)NSIspTuning::EFeature_NUM);
  }

  if (retSync2AMode == 0) {
    tuning_param_p1.cam_info->rP1SyncInfo.sync_2a_mode = sync_2a_mode;
  }

  MINT32 StereoData[2] = {0};
  if (mtk::hal3a::GET_ENTRY_ARRAY(requestQ[0]->halMeta,
                                  MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE, StereoData,
                                  2)) {
    tuning_param_p1.cam_info->rP1SyncInfo.master_sensor_idx
      = StereoData[0];

    // Slave Sensor IDX
    if (m_i4SensorIdx == StereoData[1]) {
      tuning_param_p1.cam_info->rP1SyncInfo.slave_p1 = true;
    } else {  // Master Sensor IDX
      tuning_param_p1.cam_info->rP1SyncInfo.slave_p1 = false;
    }
  }

  if (requestQ[0]->dummy) {
    tuning_param_p1.cam_info->rP1SyncInfo.sync_2a_mode = false;
    tuning_param_p1.cam_info->rP1SyncInfo.slave_p1 = false;
  }

  if (retModuleMeta == 0) {
    tuning_param_p1.pModulesCtrl = (const uint8_t*)(moduleRoMeta.array());
  } else {
    tuning_param_p1.pModulesCtrl = NULL;
  }

  INdd* ndd = INdd::getInstance();
  std::shared_ptr<IOdtUtils> odt = IOdtUtils::getInstance(m_i4SensorIdx);

  if ((ndd && ndd->is_enable_ndd()) || (odt && odt->is_enable())) {
    // update input
    NddData ndd_data;
    eCategory category;
    ndd->query_ndd_info(requestQ[0]->halMeta, category, ndd_data);
    ndd_data.sensorId = static_cast<eSensorId>(m_i4SensorIdx);

    m_P1CamInfo.rNdd_info.ndd_data = ndd_data;
    m_P1CamInfo.rNdd_info.ndd_category = category;
    // stage for NDD in CamSys is always EStage_P1
    m_P1CamInfo.rNdd_info.ndd_data.stage = EStage_P1;
  }

  /****************************
   *    Scenario Recorder
   ****************************/
  tuning_param_p1.cam_info->sr_para.enable = m_i4RecorderEnable;
  // read back tuning buffer for p1
  tuning_param_p1.cam_info->streamNddEnable =
    mtk::isphal::GET_PROP("vendor.debug.ndd.prv_ready",
                          0);  // 1: enable, 0: disable
  int32_t force_atms_recorder_enable =
    mtk::isphal::GET_PROP("vendor.debug.atms.force_dump",
                          0);  // 1: enable, 0: disable

  tuning_param_p1.cam_info->streamNddEnable =
    (tuning_param_p1.cam_info->streamNddEnable ||
    force_atms_recorder_enable);

  if (m_i4RecorderEnable == 1) {
    tuning_param_p1.cam_info->sr_para.pHalMeta = &(requestQ[0]->halMeta);
    // decision log
    tuning_param_p1.cam_info->sr_para.decision_param.magicNum =
        static_cast<uint32_t>(tuning_param_p1.magic_num);
    tuning_param_p1.cam_info->sr_para.decision_param.staticInfo.sensorId =
        m_i4SensorIdx;
    tuning_param_p1.cam_info->sr_para.decision_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p1.cam_info->sr_para.decision_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
    // execution log
    tuning_param_p1.cam_info->sr_para.result_param.magicNum =
        static_cast<uint32_t>(tuning_param_p1.magic_num);
    tuning_param_p1.cam_info->sr_para.result_param.staticInfo.sensorId =
        m_i4SensorIdx;
    tuning_param_p1.cam_info->sr_para.result_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p1.cam_info->sr_para.result_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
    tuning_param_p1.cam_info->sr_para.result_param.stageId =
        tuning_param_p1.cam_info->rMapping_Info.eStage;
  }

  // AI-3A
  if (m_AI_3A_Enable == 0) {
    tuning_param_p1.cam_info->ggm_info.is_ai3a_en = false;
  } else {
    tuning_param_p1.cam_info->ggm_info.is_ai3a_en = true;
  }

  MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P1,
    "[CamsysIn] hardreal FrameNo(0x%llx) AaaFrameNo(0x%llx ==> 0x%llx) "
    "magic_num(%d), senIdx(%d), uId(%llu), fgDue(%d) "
    "sync_2a_mode(%d) slave_p1(%d) master_sensor_idx(%d) "
    "P1 Meta: VA(%ld), FD(%d), buf size (%lu), "
    "i4CapIntent %u, (f,s,c,fs) = (%d, %d, %d, %d) "
    "i4fus_num(%d) hdr_type(%d) qbpc(%d), qrm(%d) ccm mode(%d) "
    "ccm matrix (%.2f,%.2f,%.2f)(%.2f,%.2f,%.2f)(%.2f,%.2f,%.2f) "
    "is_need_exif(%d) testSensorPatternMode(%d) contrast_level(%d)",
    frmId, m_P1CamInfo.aaaId, aaaFrmId,
    static_cast<uint32_t>(tuning_param_p1.magic_num), m_i4SensorIdx,
    m_user_id, tuning_control.fgDue,
    tuning_param_p1.cam_info->rP1SyncInfo.sync_2a_mode,
    tuning_param_p1.cam_info->rP1SyncInfo.slave_p1,
    tuning_param_p1.cam_info->rP1SyncInfo.master_sensor_idx,
    result_p1.tuning_data->p1_meta_buffer.getVa(),
    result_p1.tuning_data->p1_meta_buffer.getFd(),
    result_p1.tuning_data->p1_meta_buffer.getBufferSize(),
    i4CapIntent,
    tuning_param_p1.cam_info->rMapping_Info.eFeature,
    tuning_param_p1.cam_info->rMapping_Info.eStage,
    tuning_param_p1.cam_info->rMapping_Info.eCustomFeature,
    tuning_param_p1.cam_info->rMapping_Info.eSensorFeature,
    tuning_param_p1.cam_info->hwhdr_info.i4fus_num,
    tuning_param_p1.cam_info->hwhdr_info.hdr_type,
    tuning_param_p1.cam_info->qbpc_enable,
    tuning_param_p1.cam_info->qrm_enable,
    m_u1ColorCorrectMode,
    tuning_param_p1.cam_info->color_correction_transform.mat[0],
    tuning_param_p1.cam_info->color_correction_transform.mat[1],
    tuning_param_p1.cam_info->color_correction_transform.mat[2],
    tuning_param_p1.cam_info->color_correction_transform.mat[3],
    tuning_param_p1.cam_info->color_correction_transform.mat[4],
    tuning_param_p1.cam_info->color_correction_transform.mat[5],
    tuning_param_p1.cam_info->color_correction_transform.mat[6],
    tuning_param_p1.cam_info->color_correction_transform.mat[7],
    tuning_param_p1.cam_info->color_correction_transform.mat[8],
    tuning_param_p1.is_need_exif, m_i4TestSensorPatternMode,
    tuning_param_p1.cam_info->contrast_level);

  m_P1CamInfo.aaaId = aaaFrmId;

  // check mapping info for p1 node/HAL meta, app
  MTKISPHAL_LOGD_IF(m_i4DbCheckLogEn,
    "[CAT][ISP][DB_CHECK][P1] magic_num:%lu sensor_mode:%d "
    "eFlash:%d targetSize.w:%lu targetSize.h:%lu eApp:%d eSensorFeature:%d "
    "eCustomFeature:%d eFeature:%d eCustom:%d fgFDEnable:%d",
    tuning_param_p1.cam_info->u8Id,
    tuning_param_p1.cam_info->rMapping_Info.eSensorMode,
    tuning_param_p1.cam_info->rMapping_Info.eFlash,
    tuning_param_p1.cam_info->rCropRzInfo.targetSize.width(),
    tuning_param_p1.cam_info->rCropRzInfo.targetSize.height(),
    tuning_param_p1.cam_info->rMapping_Info.eApp,
    tuning_param_p1.cam_info->rMapping_Info.eSensorFeature,
    tuning_param_p1.cam_info->rMapping_Info.eCustomFeature,
    tuning_param_p1.cam_info->rMapping_Info.eFeature,
    tuning_param_p1.cam_info->rMapping_Info.eCustom,
    tuning_param_p1.cam_info->fgFDEnable);

  /*****************************
   *     ISP Validate
   *****************************/
  m_pHalisp->getCamSysMetaTuning(&tuning_param_p1, &result_p1);

  // Camsys plugin
  m_pPluginNotifier->doAllCamSysPostProc(frmId, requestQ,
    tuning_control, tuning_data);

  /*****************************
   *     Get ISP Result
   *****************************/
  for (int i = 0; i < tuning_param_p1.subsample_count; i++) {
    getCurrResult(tuning_param_p1.magic_num,
                  &result_p1,
                  tuning_param_p1.is_need_exif);

    int32_t odt_ret = 0, ndd_ret = 0;
    odt_ret = OdtMetaBuffer((uint32_t)eModule::kMETA_P1,
        static_cast<uint32_t>(tuning_param_p1.magic_num),
        tuning_param_p1.cam_info->rMapping_Info.eStage, 0,
        tuning_param_p1.cam_info->rNdd_info,
        reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
        result_p1.tuning_data->p1_meta_buffer.getBufferSize());

    ndd_ret = dumpISPNDD(
        (uint32_t)eModule::kMETA_P1, tuning_param_p1.cam_info->rNdd_info,
        reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
        result_p1.tuning_data->p1_meta_buffer.getBufferSize());

    MTKISPHAL_LOGD_IF((odt_ret == 0 || ndd_ret == 0),
                    "ODT(%d), NDD(%d) is active", odt_ret, ndd_ret);
  }
  MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
    "[%s] - FrameNo(%u) frmId(0x%llx) aaaFrmId(0x%llx)",
    __FUNCTION__, static_cast<uint32_t>(frmId), frmId, aaaFrmId);

  m_pHalisp->reportStatus4CamSys(&tuning_param_p1, &result_p1);

  return tuning_param_p1.cam_info->summary_ret_err;
}

bool mtk::ispcf::HalISPAdapterImpBase::notifyCamSysMetaTuning(
    uint64_t frmId, uint64_t aaaFrmId,
    const std::vector<mtk::hal3a::v1_0::mtk_hal3a_metaset*>& requestQ,
    const isphal::IspTuningCamsysControl& tuning_control,
    isphal::IspTuningBufferP1& tuning_data) {
  isphal::v1_0::TuningParamP1 tuning_param_p1 = {};
  isphal::v1_0::ReturnParamP1 result_p1 = {};

  // In normal case, aaaID == frmID
  // When due, aaaID < frmID
  uint64_t find_info_id = (aaaFrmId == 0)? frmId:aaaFrmId;

  // prevent data race on queue
  std::lock_guard<std::mutex> lock(m_qMutex);

  if (m_isp_info_que.size() == 0) {
    MTKISPHAL_LOGE("Nelson's Out");
    return false;
  }

  // find caminfo in queue
  ISP_QUE_INFO* q_info = &m_isp_info_que.front().second;

  bool found = false;

  for (auto &iter : m_isp_info_que) {
    if (iter.first == find_info_id) {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                        "[%s] id(0x%llx) FrameNo(%u) is found in queue",
                        __FUNCTION__, frmId, static_cast<uint32_t>(frmId));
      found = true;
      q_info = &iter.second;
      break;
    }
  }

  // Update AAA id for 3a result id
  q_info->cam_info.ISP_3A_result_id = static_cast<uint32_t>(find_info_id);

  // this will be replace in parseCamsysReprocMetadata
  tuning_param_p1.cam_info = &q_info->cam_info;

  // Update AAA id for caminfo
  tuning_param_p1.aaa_magic_num =
    tuning_param_p1.cam_info->aaaId = aaaFrmId;

  tuning_param_p1.magic_num = frmId;

  // setup tuning buf for halisp
  result_p1.tuning_data = &tuning_data;
  tuning_param_p1.tuning_stat = nullptr;
  tuning_param_p1.tuning_control = tuning_control;

  // Due flag and remove pad case
  if (frmId != aaaFrmId &&
      aaaFrmId != 0) {
    tuning_param_p1.tuning_control.fgDue = true;

    std::lock_guard<std::mutex> lock(m_record_mutex);

    // update isp info to queue
    if (m_dueRecord.size() == Q_CAM_INFO_SIZE) {
      m_dueRecord.pop_front();
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
        "[%s] m_dueRecord is full, delete one item",
        __FUNCTION__);
    }

    m_dueRecord.emplace_back();
    m_dueRecord.back().first = frmId;
    m_dueRecord.back().second = aaaFrmId;
  }

  // setup port select result for arg
  for (auto it : q_info->port_sel) {
    int in_out_type = std::get<kISP_PORT_SEL_TUP_TYPE>(it);
    uint32_t node_id = std::get<kISP_PORT_SEL_TUP_PORT_ID>(it);

    if (in_out_type == kISP_PORT_SEL_TYPE_IN &&
      node_id == NSCam::camsys::pipemgr::isp7::NODE_ID_IPUO &&
      result_p1.tuning_data->raw_in_from_vpu_select_info != NULL)
      *result_p1.tuning_data->raw_in_from_vpu_select_info =
        std::get<kISP_PORT_SEL_TUP_PORT_VAL>(it);
    else if (in_out_type == kISP_PORT_SEL_TYPE_OUT &&
      node_id == NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM &&
      result_p1.tuning_data->raw_out_select_info != NULL)
      *result_p1.tuning_data->raw_out_select_info =
        std::get<kISP_PORT_SEL_TUP_PORT_VAL>(it);

    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
    "FrameNo(%u), type (%d), port value (%d)",
    static_cast<uint32_t>(frmId), in_out_type,
    std::get<kISP_PORT_SEL_TUP_PORT_VAL>(it));
  }

  if (!tuning_control.fgForce) {
    INdd* ndd = INdd::getInstance();
    std::shared_ptr<IOdtUtils> odt = IOdtUtils::getInstance(m_i4SensorIdx);
    if ((ndd && ndd->is_enable_ndd()) || (odt && odt->is_enable())) {
      // update input
      NddData ndd_data;
      eCategory category;
      ndd->query_ndd_info(requestQ[0]->halMeta, category, ndd_data);
      ndd_data.sensorId = static_cast<eSensorId>(m_i4SensorIdx);

      tuning_param_p1.cam_info->rNdd_info.ndd_data = ndd_data;
      tuning_param_p1.cam_info->rNdd_info.ndd_category = category;
      // stage for NDD in CamSys is always EStage_P1
      tuning_param_p1.cam_info->rNdd_info.ndd_data.stage
        = NSIspTuning::EStage_P1;
      tuning_param_p1.cam_info->rMapping_Info.eStage
        = NSIspTuning::EStage_P1;
    }

    // Add meta buffer version
    tuning_param_p1.cam_info->rNdd_info.ndd_data.version
      = camsys_meta_version;

    int32_t odt_ret = 0;

    odt_ret = OdtMetaBuffer(
        (uint32_t)eModule::kMETA_P1,
        static_cast<uint32_t>(frmId),
        tuning_param_p1.cam_info->rMapping_Info.eStage, 0,
        tuning_param_p1.cam_info->rNdd_info,
        reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
        result_p1.tuning_data->p1_meta_buffer.getBufferSize());

    int32_t ndd_ret = 0, ndd_module_ret = 0;
    ndd_ret =
      dumpISPNDD(
        (uint32_t)eModule::kMETA_P1, tuning_param_p1.cam_info->rNdd_info,
        reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
        result_p1.tuning_data->p1_meta_buffer.getBufferSize());

    if (ndd && ndd->is_enable_ndd()) {
      // notify all module dump
      m_pHalisp->dump4CamSysModule(&tuning_param_p1, &result_p1);
    }

    MTKISPHAL_LOGD_IF(
      (odt_ret == 0 || ndd_ret == 0),
      "ODT(%d), NDD(%d) is active",
      odt_ret, ndd_ret);

    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                      "[%s] - FrameNo(%u) frmId(0x%llx) aaaFrmId(0x%llx)",
                      __FUNCTION__,
                      static_cast<uint32_t>(frmId), frmId, aaaFrmId);
  }

  m_pHalisp->reportStatus4CamSys(&tuning_param_p1, &result_p1);

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::getResultByFrameID(
    uint64_t frmId,
    const mtk_frame_info& frame_info,
    mtk_hal3a_metaset* result) {
  MTKISPHAL_LOGD_IF(
    m_i4LogEn & HALISP_LOG_GET_P1,
    "[%s] sensorIdx(%d) R(0x%llx) FrameNo(%u), %p, adatperAddr(%p), Qsize(%lu)",
    __FUNCTION__, m_i4SensorIdx, frmId,
    static_cast<uint32_t>(frmId),
    result, this, m_isp_info_que.size());

  // prevent data race on queue
  std::lock_guard<std::mutex> lock(m_qMutex);

  if (m_isp_info_que.size() == 0) {
    MTKISPHAL_LOGE("Nelson's Out");
    return false;
  }

  // In normal case, aaaID == frmID
  uint64_t find_info_id = frmId;

  // check due
  {
    std::lock_guard<std::mutex> lock(m_record_mutex);

    for (auto &iter : m_dueRecord) {
      if (iter.first == frmId) {
        // Due happen, aaaID != requestID, use aaaID as Key
        find_info_id = iter.second;

        MTKISPHAL_LOGD_IF(frmId != find_info_id,
          "[%s][sensorIdx(%d)] Due Mode, ReqId(%u) takes AaaId(%u) as Result",
          __FUNCTION__, m_i4SensorIdx,
          static_cast<uint32_t>(frmId),
          static_cast<uint32_t>(find_info_id));

        break;
      }
    }
  }

  // find caminfo in queue
  ISP_QUE_INFO* q_info = &m_isp_info_que.front().second;

  MTKISPHAL_LOGD_IF(m_isp_info_que.size() == 0,
                    "[%s] sensorIdx(%d) R(0x%llx) FrameNo(%u) "
                    "history que is empty", __FUNCTION__,
                    m_i4SensorIdx, frmId, static_cast<uint32_t>(frmId));

  bool found = false;

  for (auto &iter : m_isp_info_que) {
    if (iter.first == find_info_id) {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                        "[%s] id(0x%llx) FrameNo(%u) is found in queue",
                        __FUNCTION__, frmId, static_cast<uint32_t>(frmId));
      found = true;
      q_info = &iter.second;
      break;
    }
  }
  q_info->cam_info.ISP_3A_result_id = static_cast<uint32_t>(find_info_id);

  if (!found) {
    MTKISPHAL_LOGD("[%s] sensorIdx(%d) R(0x%llx/%u) not found in queue, "
                   "use R(0x%llx/%u) get 3A info.", __FUNCTION__,
                    m_i4SensorIdx, frmId, static_cast<uint32_t>(frmId),
                   find_info_id, static_cast<uint32_t>(find_info_id));
    mtk::isphal::v1_0::IspBlockControl tempCtrl;
    auto null_port = std::make_pair((uint8_t)0, 0);
    tempCtrl.init(&q_info->cam_info, nullptr,
                  &q_info->cam_info_3a, nullptr,
                  nullptr, nullptr);
    m_pHalisp->get3AResult(m_i4SensorIdx, find_info_id, m_i4SubsampleCount,
                           &q_info->cam_info_3a, &tempCtrl,
                           m_i4DbCheckLogEn);
  }

  if (result != NULL) {
    // Update 3A info for HQC
    MBOOL isHQC = MFALSE;
    mtk::hal3a::QUERY_ENTRY_SINGLE(result->halMeta,
        MTK_3A_HIGH_QUALITY_CAPTURE, &isHQC);
    q_info->cam_info.is_enable_HQC = isHQC;
    if (isHQC == MTRUE) {
      q_info->cam_info.HQC_3A_stt_id = static_cast<int32_t>(frmId);
      MTKISPHAL_LOGD("[%s][sensorIdx(%d)][Req(0x%llx/%d)] "
                     "Update 3A info for HQC.",
                     __FUNCTION__, m_i4SensorIdx,
                     frmId, static_cast<int32_t>(frmId));
      mtk::isphal::v1_0::IspBlockControl tempCtrl;
      auto null_port = std::make_pair((uint8_t)0, 0);
      tempCtrl.init(&q_info->cam_info, nullptr,
                    &q_info->cam_info_3a, nullptr,
                    nullptr, nullptr);
      m_pHalisp->get3AResult(m_i4SensorIdx, frmId, m_i4SubsampleCount,
                             &q_info->cam_info_3a, &tempCtrl,
                             m_i4DbCheckLogEn);
    }
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                      "[%s][sensorIdx(%d)][Req(0x%llx/%d)] "
                      "MTK_3A_HIGH_QUALITY_CAPTURE(%d)",
                      __FUNCTION__, m_i4SensorIdx,
                      frmId, static_cast<int32_t>(frmId), isHQC);

    // hal meta plugin
    ISP_CAMERA_INFO ispCameraInfo = {&q_info->cam_info, &q_info->cam_info_3a};
    bool plugin_ret = m_pPluginNotifier->updateAllCamsysResult(
        frmId, frame_info, ispCameraInfo, result);

    IMetadata::Memory meta_mapping_info;
    IMetadata::Memory meta_mapping_info_with_sys_info;
    IMetadata::Memory meta_cam_info;
    IMetadata::Memory meta_cam_info_fd;
    IMetadata::Memory meta_cam_info_3a;
    IMetadata::Memory meta_db_sceanrio;

    meta_mapping_info.resize(sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));
    meta_mapping_info_with_sys_info.resize(
        sizeof(NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO));
    meta_cam_info.resize(sizeof(mtk::isphal::v1_0::IspPerframeControl));
    meta_cam_info_fd.resize(sizeof(mtk::isphal::CAMERA_TUNING_FD_INFO_T));
    meta_cam_info_3a.resize(sizeof(mtk::isphal::v1_0::IspReadOnlyControl));
    meta_db_sceanrio.resize(sizeof(q_info->cam_info.scenario));

    ::memcpy(meta_db_sceanrio.editArray(), &q_info->cam_info.scenario,
             sizeof(q_info->cam_info.scenario));

    ::memcpy(meta_mapping_info.editArray(), &q_info->cam_info.rMapping_Info,
             sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));
    ::memcpy(meta_mapping_info_with_sys_info.editArray(),
             &q_info->cam_info.rMapping_Info_with_sys_info,
             sizeof(NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO));
    ::memcpy(meta_cam_info.editArray(), &q_info->cam_info,
             sizeof(mtk::isphal::v1_0::IspPerframeControl));
    ::memcpy(meta_cam_info_fd.editArray(), &q_info->cam_info.rFdInfo,
             sizeof(mtk::isphal::CAMERA_TUNING_FD_INFO_T));
    ::memcpy(meta_cam_info_3a.editArray(), &q_info->cam_info_3a,
             sizeof(mtk::isphal::v1_0::IspReadOnlyControl));

    // update ccm to metadata
    if (q_info->ccm_valid) {
      const MFLOAT* pfMat = &(q_info->color_correction_transform.mat[0]);
      IMetadata::IEntry entry(MTK_COLOR_CORRECTION_TRANSFORM);
      for (MINT32 k = 0; k < 9; k++) {
        MRational rMat;
        MFLOAT fVal = *pfMat++;
        rMat.numerator = fVal * 512;
        rMat.denominator = 512;
        entry.push_back(rMat, NSCam::Type2Type<MRational>());
        MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                          "[%s] Mat[%d] = (%3.6f, %d)", __FUNCTION__, k, fVal,
                          rMat.numerator);
      }
      result->appMeta.update(MTK_COLOR_CORRECTION_TRANSFORM, entry);
    }

    /*****************************
     *     Convert ISP Result to Metadata
     *****************************/
    // query exif data
    bool bMetaExif = false;
    IMetadata metaExif;

    if (q_info->exif.valid) {
      if (mtk::hal3a::QUERY_ENTRY_SINGLE(result->halMeta, MTK_3A_EXIF_METADATA,
                                         &metaExif)) {
        // Need to over-write CCU data to ISP EXIF
        // setCCUFeedbackExif(rNewP1GetParam, tempCamInfo);

        IMetadata::Memory pISPDbg_from_3A;

        if (NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
                &metaExif, MTK_3A_EXIF_DBGINFO_ISP_DATA, pISPDbg_from_3A)) {
          // merge exif from 3A & ISP P1
          if (mergeExif(&(q_info->exif.data[0]), pISPDbg_from_3A)) {
            mtk::hal3a::UPDATE_ENTRY_SINGLE(
                &metaExif, MTK_3A_EXIF_DBGINFO_ISP_DATA, pISPDbg_from_3A);

            bMetaExif = true;
          } else {
            MTKISPHAL_LOGE("[%s] 3A/ISP EXIF merge fail", __FUNCTION__);
          }
        } else {
          MTKISPHAL_LOGE("[%s] Cannot query MTK_3A_EXIF_DBGINFO_ISP_DATA",
                         __FUNCTION__);
        }
      } else {
        MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                          "[%s] Cannot query MTK_3A_EXIF_METADATA",
                          __FUNCTION__);
      }
    } else {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                        "[%s] invalid EXIF in queue", __FUNCTION__);
    }

    MUINT8 tripodMode =
      static_cast<MUINT8>(q_info->cam_info.rMapping_Info.eTripod);
    MUINT32 tripodMaxGyroMv = q_info->cam_info.tripod_max_gyro_mv;
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
      "[%s] - MTK_3A_ISP_FULL_PROCESS_RAW(%d), tripodMode(%d), "
      "tripodMaxGyroMv(%d)",
      __FUNCTION__, q_info->is_imgo_full_processed, tripodMode,
      tripodMaxGyroMv);

    // burst write to hal meta
    result->halMeta.burstWrite([&](IMetadata::BurstEntry& entry) {
      // update caminfo related meta
      entry.writeEntry<IMetadata::Memory>(MTK_ISP_ATMS_MAPPING_INFO,
                                          meta_mapping_info);
      entry.writeEntry<IMetadata::Memory>(
          MTK_ISP_ATMS_MAPPING_INFO_WITH_SYSTEM_INFO,
          meta_mapping_info_with_sys_info);
      entry.writeEntry<IMetadata::Memory>(MTK_PROCESSOR_CAMINFO, meta_cam_info);
      entry.writeEntry<IMetadata::Memory>(MTK_PROCESSOR_CAMINFO_RO,
                                          meta_cam_info_3a);
      entry.writeEntry<IMetadata::Memory>(MTK_PROCESSOR_FD, meta_cam_info_fd);

      entry.writeEntry<int32_t>(MTK_FEATURE_FACE_APPLIED_TCY,
                                q_info->cam_info.rFdInfo.tcy_index);

      entry.writeEntry<int32_t>(
          MTK_3A_AE_HDR_MIXED_ISO,
          q_info->cam_info.isp_iso_info[isphal::v1_0::kAfterFUS].isp_iso_value);

      if (bMetaExif) {
        entry.writeEntry<IMetadata>(MTK_3A_EXIF_METADATA, metaExif);
      }

      entry.writeEntry<MBOOL>(MTK_3A_ISP_FULL_PROCESS_RAW,
                              q_info->is_imgo_full_processed);

      entry.writeEntry<MUINT8>(MTK_HAL_ISP_TRIPOD_MODE, tripodMode);
      entry.writeEntry<MINT32>(MTK_HAL_ISP_TRIPOD_MAX_GYRO_MV,
                               tripodMaxGyroMv);

      entry.writeEntry<IMetadata::Memory>(MTK_HAL_ISP_DB_SCENARIO,
                                          meta_db_sceanrio);
    });
    return true;
  } else {
    return false;
  }
}

bool mtk::ispcf::HalISPAdapterImpBase::parseImgSysMetadata(
    const mtk_halisp_metaset& control_imgsys,
    mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  IMetadata* halMeta = const_cast<IMetadata*>(control_imgsys.halMeta);

  int32_t p2_in_img_fmg = 0;

  // info for TNR
  imgsys_info.tnr_fw_config.frameIndex = 0;
  imgsys_info.tnr_fw_config.scaleIndex = 0;
  imgsys_info.tnr_fw_config.totalScaleNo = 0;
  imgsys_info.tnr_fw_config.frameTotal = 0;

  // size related metadata
  int retBeforeWarpingCrop = -1;
  MRect rpBeforeWarpingCrop = {};

  int retMeL0Size = -1, retGyroMwSize = -1, retBeforeWarpingSize = -1;
  MSize rpMeL0Size, rpGyroMwSize, rpBeforeWarpingSize;

  // parse tncs size info for p2
  int retTNCSInfoIsValid = -1;
  MRect rTncs_In_CropInfo = {};
  MSize rTarget_Tnc_Size = {};

  // parse tnc size info for p2
  int retTNCInfoIsValid = -1;
  MRect rTnc_In_CropInfo = {};

  int retWarpRegionMeta = -1;
  IMetadata::Memory pWarpRegionMeta;
  const mtk::isphal::WarpingParam* rpWarpRegion = NULL;

  int retP2InSwCrop = -1;
  MRect p2In_SW_Crop = {};

  int retBypass_nr = -1;
  MBOOL bypass_nr = MFALSE;

  uint8_t _quadratic_remosaic = 0;

  int resultHalMeta =
      halMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
        int err = 0;

        err |= entry.readEntry<int32_t>(MTK_PIPELINE_REQUEST_NUMBER,
                                        imgsys_info.sequence_num);
        err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_DUMP_EXIF,
                                        imgsys_info.is_need_dump_exif);
        err |= entry.readEntry<int32_t>(MTK_ISP_P2_IN_IMG_FMT, p2_in_img_fmg);

        // Tone Related Meta
        err |= entry.readEntry<int32_t>(MTK_ISP_HLR_RATIO,
                                        imgsys_info.hlr_info.hlr_p2_fake_ratio);

        // info for TNR
        err |= entry.readEntry<int32_t>(MTK_ISP_TNR_FRAME_INDEX,
                                        imgsys_info.tnr_fw_config.frameIndex);
        err |= entry.readEntry<int32_t>(MTK_ISP_TNR_SCALE_INDEX,
                                        imgsys_info.tnr_fw_config.scaleIndex);
        err |= entry.readEntry<int32_t>(MTK_ISP_TNR_TOTAL_SCALE,
                                        imgsys_info.tnr_fw_config.totalScaleNo);
        err |= entry.readEntry<int32_t>(MTK_ISP_TNR_INK_MODE,
                                        imgsys_info.tnr_fw_config.bInkMode);
        err |= entry.readEntry<int32_t>(MTK_ISP_TNR_FRAME_TOTAL,
                                        imgsys_info.tnr_fw_config.frameTotal);

        err |= entry.readEntry<int>(MTK_SW_DS_MODE, imgsys_info.ds_mode);

        err |= entry.readEntry<int>(MTK_TOTAL_MULTI_FRAME_NUM,
                                    imgsys_info.total_frame_num);

        retMeL0Size = entry.readEntry<MSize>(MTK_ME_L0_SIZE, rpMeL0Size);
        retGyroMwSize = entry.readEntry<MSize>(MTK_GYRO_MV_SIZE, rpGyroMwSize);

        retTNCSInfoIsValid = entry.readEntry<MRect>(MTK_ISP_P2_TNCS_CROP_INFO,
                                                    rTncs_In_CropInfo);

        retTNCSInfoIsValid &= entry.readEntry<MSize>(MTK_ISP_P2_TNC_TARGET_SIZE,
                                                     rTarget_Tnc_Size);

        retTNCInfoIsValid =
            entry.readEntry<MRect>(MTK_ISP_P2_TNC_CROP_INFO, rTnc_In_CropInfo);

        err |= entry.readEntry<int32_t>(MTK_ISP_P2_IN_IMG_RES_REVISED,
                                        imgsys_info.ResizeYUV);

        retWarpRegionMeta = entry.readEntry<IMetadata::Memory>(
            MTK_ISP_P2_WARPING_REGION, pWarpRegionMeta);

        // Feature Control Overwrite
        retBypass_nr = entry.readEntry<MBOOL>(MTK_3A_ISP_DISABLE_NR, bypass_nr);

        // P2 In SW Crop Info
        retP2InSwCrop = entry.readEntry<MRect>(MTK_3A_ISP_P2IN_SW_CROP_REGION,
                                              p2In_SW_Crop);
        // 4-cell
        err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_ISP_REMOSAIC_MODE,
                                        _quadratic_remosaic);

        return err;
      });

  imgsys_info.srcimg_descriptor.p2_in_img_fmg = p2_in_img_fmg;

  if (retMeL0Size == 0) {
    mtk::isphal::Size mel0Out(rpMeL0Size.w, rpMeL0Size.h);
    imgsys_info.rCropRzInfo.sMEL0out = mel0Out;
  }
  if (retGyroMwSize == 0) {
    mtk::isphal::Size gyroMv(rpGyroMwSize.w, rpGyroMwSize.h);
    imgsys_info.rCropRzInfo.sGyroMv = gyroMv;
  }

  imgsys_info.tncs_info.bValid = (retTNCSInfoIsValid == 0);

  if (imgsys_info.tncs_info.bValid) {
    mtk::isphal::Rectangle tncs_in_cropinfo(
        rTncs_In_CropInfo.p.x, rTncs_In_CropInfo.p.y, rTncs_In_CropInfo.s.w,
        rTncs_In_CropInfo.s.h);
    imgsys_info.tncs_info.tncs_in_cropinfo = tncs_in_cropinfo;

    mtk::isphal::Size target_tnc_size(rTarget_Tnc_Size.w, rTarget_Tnc_Size.h);
    imgsys_info.tncs_info.target_tnc_size = target_tnc_size;
  }

  imgsys_info.tnc_roi.bValid = (retTNCInfoIsValid == 0);

  if (imgsys_info.tnc_roi.bValid) {
    mtk::isphal::Rectangle tnc_in_cropinfo(
        rTnc_In_CropInfo.p.x, rTnc_In_CropInfo.p.y, rTnc_In_CropInfo.s.w,
        rTnc_In_CropInfo.s.h);
    imgsys_info.tnc_roi.tnc_in_cropinfo = tnc_in_cropinfo;
  }

  if (retWarpRegionMeta == 0) {
    rpWarpRegion = (const mtk::isphal::WarpingParam*)(pWarpRegionMeta.array());
  }

  if (rpWarpRegion != NULL)
    imgsys_info.rWarpingInfo = *rpWarpRegion;

  if (retBypass_nr == 0) {
    imgsys_info.bypass_nr = bypass_nr;
  }

  // P2 In SW Crop Info
  if (retP2InSwCrop == 0) {
    imgsys_info.rCropRzInfo.bP2In_SW_Crop_En = true;

    imgsys_info.rCropRzInfo.rP2In_SW_Crop.size().width()
      = p2In_SW_Crop.s.w;
    imgsys_info.rCropRzInfo.rP2In_SW_Crop.size().height()
      = p2In_SW_Crop.s.h;
    imgsys_info.rCropRzInfo.rP2In_SW_Crop.pos().x()
      = p2In_SW_Crop.p.x;
    imgsys_info.rCropRzInfo.rP2In_SW_Crop.pos().y()
      = p2In_SW_Crop.p.y;
  }

  // Update for remosaic mode
  if (_quadratic_remosaic == MTK_ISPRM_MODE_P2_APPLY) {
    imgsys_info.qrm_enable  = true;
    imgsys_info.qbpc_enable = true;
  } else {
    imgsys_info.qrm_enable  = false;
    imgsys_info.qbpc_enable = false;
  }

  return true;
}

void mtk::ispcf::HalISPAdapterImpBase::setupCamsysSelectInfo(
      const mtk::isphal::IspTuningBufferP1& tuning_data,
      isphal::v1_0::ReturnParamP1& result_p1) {
  // TO-DO: Yang add enum and flow for IMGI in camsys
  if (tuning_data.raw_in_from_vpu_select_info != NULL) {
    auto imgi_port_num =
      NSCam::camsys::pipemgr::isp7::NODE_ID_IPUO;
    auto init_value_imgi = 0;
      // NSCam::camsys::pipemgr::isp7::APUStreamPathControl::default;
    *tuning_data.raw_in_from_vpu_select_info =
      static_cast<uint8_t>(init_value_imgi);
    result_p1.raw_in_select =
      std::make_pair(imgi_port_num, tuning_data.raw_in_from_vpu_select_info);
  }

  if (tuning_data.raw_out_select_info != NULL) {
    auto imgo_port_num =
      NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM;
    auto init_value_imgo =
      NSCam::camsys::pipemgr::isp7::MainStreamPathControl::UNPROCESSED;
    *tuning_data.raw_out_select_info = static_cast<uint8_t>(init_value_imgo);
    result_p1.raw_out_select =
      std::make_pair(imgo_port_num, tuning_data.raw_out_select_info);
  }
}

static mtk::isphal::v1_0::IspReadOnlyControl mock_caminfo_3a;

bool mtk::ispcf::HalISPAdapterImpBase::parsePipelineMetadata(
    IMetadata::Memory& caminfoRoMeta,
    IMetadata::Memory& shadingRoMeta,
    IMetadata::Memory& tsfsoRoMeta,
    IMetadata::Memory& cacRoMeta,
    IMetadata::Memory& moduleRoMeta,
    const mtk_halisp_metaset& control_from_camsys,
    const bool& is_capture,
    isphal::v1_0::TuningParamDip& tuning_param_p2,
    int32_t& camsysFrmId) {
  // read only caminfo from metadata
  const isphal::v1_0::IspPerframeControl* pCaminfoBuf = NULL;
  const isphal::v1_0::IspReadOnlyControl* pCaminfoBuf_3a = NULL;
  const const uint8_t* pModuleBuf = NULL;

  int retCamInfoMeta = -1, retCamInfoRoMeta = -1, retShadingMeta = -1;
  int retModuleMeta = -1, retTsfsoMeta = -1;
  int retCacMeta = -1;
  IMetadata::Memory pCaminfoMeta;

  IMetadata* halMeta = const_cast<IMetadata*>(control_from_camsys.halMeta);

  int64_t _feature = -999, streaming_feature = 0;
  int32_t _multi_frame_bss_index = 0, pipeFrameNum = -1;

  // parse size info to ATMs
  MSize targetSize;

  if (!tuning_param_p2.imgsys_info[0].mock_imgsys) {
    // burst read for hal meta
    int resultHalMeta =
        halMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
          retCamInfoMeta = entry.readEntry<IMetadata::Memory>(
              MTK_PROCESSOR_CAMINFO, pCaminfoMeta);
          retCamInfoRoMeta = entry.readEntry<IMetadata::Memory>(
              MTK_PROCESSOR_CAMINFO_RO, caminfoRoMeta);
          retShadingMeta =
              entry.readEntry<IMetadata::Memory>(
              MTK_LSC_TBL_DATA, shadingRoMeta);
          retTsfsoMeta =
              entry.readEntry<IMetadata::Memory>(
              MTK_LSC_TSF_DATA, tsfsoRoMeta);
          retCacMeta =
              entry.readEntry<IMetadata::Memory>(
              MTK_CAC_TBL_DATA, cacRoMeta);
          retModuleMeta = entry.readEntry<IMetadata::Memory>(
              MTK_ISP_MODULES_CONTROL, moduleRoMeta);

          int err = 0;

          // update exif
          err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_REQUIRE_EXIF,
                                          tuning_param_p2.is_need_exif);

          if (is_capture) {
            err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_CAPTURE_HINT,
                                            _feature);
          } else {
            err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_STREAMING_HINT,
                                            _feature);
          }

          err |= entry.readEntry<MINT32>(MTK_HAL_REQUEST_INDEX_BSS,
                                         _multi_frame_bss_index);
          err |= entry.readEntry<MINT32>(MTK_PIPELINE_FRAME_NUMBER,
                                         pipeFrameNum);

          if (is_capture) {
            err |= entry.readEntry<MSize>(MTK_3A_ISP_CAPTURE_TARGET_SIZE,
                                          targetSize);
          } else {
            err |= entry.readEntry<MSize>(MTK_3A_ISP_MDP_TARGET_SIZE,
                                          targetSize);
          }

          err |= entry.readEntry<int64_t>(MTK_FEATURE_STREAMING,
                                          streaming_feature);

          return err;
        });
  } else {
    int resultHalMeta =
        halMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
          int err = 0;

          if (is_capture) {
            err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_CAPTURE_HINT,
                                            _feature);
          } else {
            err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_STREAMING_HINT,
                                            _feature);
          }
          return err;
        });
  }
  if (tuning_param_p2.imgsys_info[0].mock_imgsys) {
    MTKISPHAL_LOGD("[%s] Skip parsing caminfo.", __FUNCTION__);
  } else {
    if (retCamInfoMeta == 0) {
      pCaminfoBuf =
          (const isphal::v1_0::IspPerframeControl*)(pCaminfoMeta.array());
    }
    if (pCaminfoBuf) {
      ::memcpy(&tuning_param_p2.cam_info, pCaminfoBuf,
               sizeof(isphal::v1_0::IspPerframeControl));
    }

    if (retCamInfoRoMeta == 0) {
      pCaminfoBuf_3a =
          (const isphal::v1_0::IspReadOnlyControl*)(caminfoRoMeta.array());
    }
    if (pCaminfoBuf_3a) {
      tuning_param_p2.cam_info_3a = pCaminfoBuf_3a;
    }

    if (retModuleMeta == 0) {
      pModuleBuf = (const uint8_t*)moduleRoMeta.array();
    }
  }

  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    tuning_param_p2.is_need_exif |= 1;
  }

  if (tuning_param_p2.imgsys_info[0].mock_imgsys) {
    MTKISPHAL_LOGD("[%s] Skip parsing caminfo backup.", __FUNCTION__);
    isphal::v1_0::IspPerframeControl& cam_info = tuning_param_p2.cam_info;
    cam_info.shd_info.p1_shading_enable = 0;
    cam_info.awb_info.pgn.i4R = 800;
    cam_info.awb_info.pgn.i4G = 512;
    cam_info.awb_info.pgn.i4B = 1070;
    cam_info.ae_info.isp_data.i4RealLightValue_x10 = 50;
    cam_info.awb_info.cct = 5000;
    cam_info.i4ZoomRatio_x100 = 100;
    cam_info.ae_info.exp_table.table[AE_EXP_MODE_NE_T].mode = 1;
    cam_info.ae_info.exp_table.table[AE_EXP_MODE_NE_T].gainRA_x100 = 400;
    memset(&mock_caminfo_3a, 0, sizeof(isphal::v1_0::IspReadOnlyControl));
    tuning_param_p2.cam_info_3a = &mock_caminfo_3a;
  } else {
    // update backup caminfo in result pool, and copy them to pCaminfoBuf
    {
      std::lock_guard<std::mutex> lock(g_backup_caminfo_lock);
      backup_caminfo_t& backup_caminfo = gMultitonBackupCaminfo[m_i4SensorIdx];
      // Restore caminfo
      if (pCaminfoBuf == NULL && backup_caminfo.valid) {
        // update backup caminfo in result pool by current status
        backup_caminfo.caminfo.rMapping_Info.eFeature =
            tuning_param_p2.cam_info.rMapping_Info.eFeature;
        backup_caminfo.caminfo.rMapping_Info.eStage =
            tuning_param_p2.cam_info.rMapping_Info.eStage;
        backup_caminfo.caminfo.rMapping_Info.eCustomFeature =
            tuning_param_p2.cam_info.rMapping_Info.eCustomFeature;
        backup_caminfo.caminfo.rMapping_Info.eSensorFeature =
            tuning_param_p2.cam_info.rMapping_Info.eSensorFeature;

        MTKISPHAL_LOGD(
            "[%s] Restore caminfo,mode(%d)/feature(%d)/FrmId(0x%llx)"
            "/FrameNo(%u)/PipeFrameNo(%d)/TG(%lu,%lu)",
            __FUNCTION__, backup_caminfo.caminfo.rMapping_Info.eSensorMode,
            backup_caminfo.caminfo.rMapping_Info.eFeature,
            tuning_param_p2.cam_info.u8Id,
            static_cast<uint32_t>(tuning_param_p2.cam_info.u8Id),
            pipeFrameNum,
            backup_caminfo.caminfo.rCropRzInfo.sTGout.width(),
            backup_caminfo.caminfo.rCropRzInfo.sTGout.height());

        // copy caminfo from result pool
        pCaminfoBuf = &backup_caminfo.caminfo;
        if (pCaminfoBuf) {
          ::memcpy(&tuning_param_p2.cam_info, pCaminfoBuf,
                   sizeof(isphal::v1_0::IspPerframeControl));
        }
      }
      if (pCaminfoBuf_3a == NULL && backup_caminfo.valid) {
        tuning_param_p2.is_backup_caminfo_3a = true;
        tuning_param_p2.cam_info_3a =
          reinterpret_cast<mtk::isphal::v1_0::IspReadOnlyControl*>(
            ::malloc(sizeof(mtk::isphal::v1_0::IspReadOnlyControl)));
        pCaminfoBuf_3a = &backup_caminfo.caminfo_3a;
        if (pCaminfoBuf_3a && tuning_param_p2.cam_info_3a) {
          ::memcpy(const_cast<mtk::isphal::v1_0::IspReadOnlyControl*>(
                     tuning_param_p2.cam_info_3a),
                   pCaminfoBuf_3a,
                   sizeof(isphal::v1_0::IspReadOnlyControl));
        }
      }
    }

    if (pModuleBuf) {
      tuning_param_p2.pModulesCtrl = pModuleBuf;
    } else {
      tuning_param_p2.pModulesCtrl = NULL;
    }
  }

  // Update u8Id to pipe frame no to align NDD
  camsysFrmId = tuning_param_p2.cam_info.u8Id;
  tuning_param_p2.cam_info.u8Id = pipeFrameNum;

  // Log for AE Info UT/IT
  isphal::v1_0::IspPerframeControl& cam_info = tuning_param_p2.cam_info;
  CAT_LOGD("[CAT][ISP_AE_DST] sensor_index:%d imgsysRequestId:%d "
      "camsysRequestId:%d dgnGain:%d hdrIso:%d", m_i4SensorIdx,
      static_cast<int32_t>(pipeFrameNum), static_cast<int32_t>(camsysFrmId),
      cam_info.ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain,
      cam_info.ae_info.calc_table.full_ratio);

  // put shading data to input buffer:
  if (retShadingMeta == 0) {
    tuning_param_p2.shading_table = (const uint8_t*)(shadingRoMeta.array());
    tuning_param_p2.shading_table_size = shadingRoMeta.size();
    tuning_param_p2.cam_info.shd_info.data_valid = true;
  }

  if (retTsfsoMeta == 0) {
    tuning_param_p2.tsfso = (const uint8_t*)(tsfsoRoMeta.array());
    tuning_param_p2.tsfso_size = tsfsoRoMeta.size();
  }

  // put cac data to input buffer:
  if (retCacMeta == 0) {
    tuning_param_p2.cac_table = (const uint8_t*)(cacRoMeta.array());
    tuning_param_p2.cac_table_size = cacRoMeta.size();
  }

  tuning_param_p2.cam_info.multi_frame_bss_index = _multi_frame_bss_index;

  tuning_param_p2.cam_info.user_id = m_user_id;

  tuning_param_p2.cam_info.summary_ret_err = kISPErr_NoErr;

  IMetadata* appMeta = const_cast<IMetadata*>(control_from_camsys.appMeta);

  MUINT8 i4CapIntent = 0xFF;
  uint8_t tone_map_mode = 0xFF;
  uint8_t edge_mode = 0xFF;
  uint8_t nr_mode = 0xFF;
  int32_t edge_level = 0xFF;
  int32_t saturation_level = 0xFF;
  int32_t _custom_feature = -999;

  // burst read for app meta
  if (!tuning_param_p2.imgsys_info[0].mock_imgsys) {
    int resultAppMeta =
        appMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
          int err = 0;

          err |= entry.readEntry<MUINT8>(MTK_CONTROL_CAPTURE_INTENT,
                                         i4CapIntent);

          err |= entry.readEntry<uint8_t>(MTK_TONEMAP_MODE, tone_map_mode);
          err |= entry.readEntry<uint8_t>(MTK_EDGE_MODE, edge_mode);
          err |= entry.readEntry<uint8_t>(MTK_NOISE_REDUCTION_MODE, nr_mode);

          err |= entry.readEntry<int32_t>(MTK_SENSOR_SENSITIVITY,
                                     tuning_param_p2.cam_info.app_iso_value);

          if (is_capture) {
            err |= entry.readEntry<int32_t>(
                MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING, _custom_feature);
          } else {
            err |= entry.readEntry<int32_t>(
                MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING, _custom_feature);
          }

          err |= entry.readEntry<int32_t>(
            MTK_ISP_FEATURE_CONTROL_EDGE_LEVEL, edge_level);
          err |= entry.readEntry<int32_t>(
            MTK_ISP_FEATURE_CONTROL_SATURATION_LEVEL, saturation_level);

          return err;
        });
  }

  if (_feature == -999) {
    switch (i4CapIntent) {
      case MTK_CONTROL_CAPTURE_INTENT_PREVIEW:
      case MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG:
        tuning_param_p2.cam_info.rMapping_Info.eFeature =
            NSIspTuning::EFeature_Preview;
        break;

      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD:
      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT:
        tuning_param_p2.cam_info.rMapping_Info.eFeature =
            NSIspTuning::EFeature_Video;
        break;

      default:
        tuning_param_p2.cam_info.rMapping_Info.eFeature =
            NSIspTuning::EFeature_Preview;
        break;
    }

    MTKISPHAL_LOGE(
        "[%s] No ISP Feature: CaptureIntent: %d, Default Profile: %d",
        __FUNCTION__, i4CapIntent,
        tuning_param_p2.cam_info.rMapping_Info.eFeature);
  } else {
    if (_feature >= EFeature_NUM) {
      MTKISPHAL_LOGE("[%s] Feature:(%ld) exceeds max num of feature(%d)",
                     __FUNCTION__, _feature, EFeature_NUM);
    } else {
      tuning_param_p2.cam_info.rMapping_Info.eFeature =
          static_cast<NSIspTuning::EFeature_T>(_feature);
    }
  }

  if (_custom_feature != -999) {
    tuning_param_p2.cam_info.rMapping_Info.eCustomFeature =
        static_cast<NSIspTuning::ECustomFeature_T>(_custom_feature);
  } else {
    tuning_param_p2.cam_info.rMapping_Info.eCustomFeature =
        NSIspTuning::ECustomFeature_OFF;
  }

  tuning_param_p2.camsys_history.tone_map_mode = tone_map_mode;
  tuning_param_p2.camsys_history.edge_mode = edge_mode;
  tuning_param_p2.camsys_history.nr_mode = nr_mode;

  if (streaming_feature &
      NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_VSDOF)
    tuning_param_p2.cam_info.vsdof_enable = true;
  else
    tuning_param_p2.cam_info.vsdof_enable = false;
  MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                    "streaming_feature(%lld), vsdof(%d)",
                    streaming_feature, tuning_param_p2.cam_info.vsdof_enable);

  if (tone_map_mode == MTK_TONEMAP_MODE_CONTRAST_CURVE)
    tuning_param_p2.cam_info.tone_map_mode = isphal::v1_0::kToneMapModeMaual;

  if ((edge_mode == MTK_EDGE_MODE_OFF) ||
      (edge_mode == MTK_EDGE_MODE_ZERO_SHUTTER_LAG))
    tuning_param_p2.cam_info.edge_mode = isphal::v1_0::kEdgeModeOff;

  mtk::isphal::Size tSize(targetSize.w, targetSize.h);
  tuning_param_p2.cam_info.rCropRzInfo.targetSize = tSize;

  // app meta part
  queryToneMapCurve(control_from_camsys, tuning_param_p2.cam_info);

  tuning_param_p2.capture_mode =
      (i4CapIntent == MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT ||
       i4CapIntent == MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG ||
       i4CapIntent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE)
          ? isphal::v1_0::kCaptureModeNormal
          : isphal::v1_0::kCaptureModeNone;

  tuning_param_p2.cam_info.edge_level = edge_level;
  tuning_param_p2.cam_info.saturation_level = saturation_level;

  /****************************
   *    NDD
   ****************************/
  std::shared_ptr<IOdtUtils> odt = IOdtUtils::getInstance(m_i4SensorIdx);

  if ((ndd && ndd->is_enable_ndd()) || (odt && odt->is_enable())) {
    // update input
    NddData ndd_data;
    eCategory category;
    ndd->query_ndd_info(*(control_from_camsys.halMeta), category, ndd_data);
    ndd_data.sensorId = static_cast<eSensorId>(m_i4SensorIdx);
    tuning_param_p2.cam_info.rNdd_info.ndd_data = ndd_data;
    tuning_param_p2.cam_info.rNdd_info.ndd_category = category;
  }

  /****************************
   *    Scenario Recorder
   ****************************/
  tuning_param_p2.cam_info.sr_para.enable = m_i4RecorderEnable;
  if (m_i4RecorderEnable == 1) {
    tuning_param_p2.cam_info.sr_para.pHalMeta = control_from_camsys.halMeta;
    // decision log
    tuning_param_p2.cam_info.sr_para.decision_param.magicNum =
        static_cast<uint32_t>(tuning_param_p2.cam_info.u8Id);
    tuning_param_p2.cam_info.sr_para.decision_param.staticInfo.sensorId =
        m_i4SensorIdx;
    tuning_param_p2.cam_info.sr_para.decision_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p2.cam_info.sr_para.decision_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
    // execution log
    tuning_param_p2.cam_info.sr_para.result_param.magicNum =
        static_cast<uint32_t>(tuning_param_p2.cam_info.u8Id);
    tuning_param_p2.cam_info.sr_para.result_param.staticInfo.sensorId =
        m_i4SensorIdx;
    tuning_param_p2.cam_info.sr_para.result_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p2.cam_info.sr_para.result_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
  }
  if (tuning_param_p2.imgsys_info[0].mock_imgsys) {
    MTKISPHAL_LOGD("[%s] Skip check caminfo valid.", __FUNCTION__);
    return true;
  } else {
    return (retCamInfoMeta == 0);
  }
}

bool mtk::ispcf::HalISPAdapterImpBase::parseCamsysReprocMetadata(
    IMetadata::Memory& caminfoRoMeta,
    IMetadata::Memory& shadingRoMeta,
    IMetadata::Memory& cacRoMeta,
    const mtk_halisp_metaset& control_from_camsys,
    const bool& is_capture,
    isphal::v1_0::TuningParamP1& tuning_param_p1) {
  // read only caminfo from metadata
  const isphal::v1_0::IspPerframeControl* pCaminfoBuf = NULL;
  const isphal::v1_0::IspReadOnlyControl* pCaminfoBuf_3a = NULL;

  int retCamInfoMeta = -1, retCamInfoRoMeta = -1, retShadingMeta = -1;
  int retCacMeta = -1;
  IMetadata::Memory pCaminfoMeta;

  IMetadata* halMeta = const_cast<IMetadata*>(control_from_camsys.halMeta);

  int64_t _sensor_feature = -999;
  int64_t _feature = -999;

  uint8_t _quadratic_remosaic = 0;

  // burst read for hal meta
  int resultHalMeta =
      halMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
        retCamInfoMeta = entry.readEntry<IMetadata::Memory>(
            MTK_PROCESSOR_CAMINFO, pCaminfoMeta);
        retCamInfoRoMeta = entry.readEntry<IMetadata::Memory>(
            MTK_PROCESSOR_CAMINFO_RO, caminfoRoMeta);
        retShadingMeta =
            entry.readEntry<IMetadata::Memory>(MTK_LSC_TBL_DATA, shadingRoMeta);
        retCacMeta =
            entry.readEntry<IMetadata::Memory>(MTK_CAC_TBL_DATA, cacRoMeta);

        int err = 0;

        // update exif
        err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_REQUIRE_EXIF,
                                        tuning_param_p1.is_need_exif);

        if (is_capture) {
          err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_CAPTURE_HINT,
                                          _feature);
        } else {
          err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_STREAMING_HINT,
                                          _feature);
        }
        err |= entry.readEntry<int64_t>(MTK_SENSOR_FEATURE_MODE,
                                        _sensor_feature);

        err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_ISP_REMOSAIC_MODE,
                                          _quadratic_remosaic);

        err |= entry.readEntry<MINT32>(
            MTK_HAL_REQUEST_INDEX_BSS,
            tuning_param_p1.cam_info->multi_frame_bss_index);

        return err;
      });

  if (retCamInfoMeta == 0) {
    pCaminfoBuf =
        (const isphal::v1_0::IspPerframeControl*)(pCaminfoMeta.array());
  }
  if (pCaminfoBuf) {
    ::memcpy(tuning_param_p1.cam_info, pCaminfoBuf,
             sizeof(isphal::v1_0::IspPerframeControl));
  }

  if (retCamInfoRoMeta == 0) {
    pCaminfoBuf_3a =
        (const isphal::v1_0::IspReadOnlyControl*)(caminfoRoMeta.array());
  }
  if (pCaminfoBuf_3a) {
    ::memcpy(tuning_param_p1.cam_info_3a, pCaminfoBuf_3a,
             sizeof(isphal::v1_0::IspReadOnlyControl));
  }

  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    tuning_param_p1.is_need_exif |= 1;
  }

  // update backup caminfo in result pool, and copy them to pCaminfoBuf
  {
    std::lock_guard<std::mutex> lock(g_backup_caminfo_lock);
    backup_caminfo_t& backup_caminfo = gMultitonBackupCaminfo[m_i4SensorIdx];
    // Restore caminfo
    if (pCaminfoBuf == NULL && backup_caminfo.valid) {
      // update backup caminfo in result pool by current status
      backup_caminfo.caminfo.rMapping_Info.eFeature =
          tuning_param_p1.cam_info->rMapping_Info.eFeature;
      backup_caminfo.caminfo.rMapping_Info.eStage =
          tuning_param_p1.cam_info->rMapping_Info.eStage;
      backup_caminfo.caminfo.rMapping_Info.eCustomFeature =
          tuning_param_p1.cam_info->rMapping_Info.eCustomFeature;
      backup_caminfo.caminfo.rMapping_Info.eSensorFeature =
          tuning_param_p1.cam_info->rMapping_Info.eSensorFeature;

      MTKISPHAL_LOGD(
          "[%s] Restore caminfo,mode(%d)/feature(%d)/FrmId(0x%llx)"
          "/FrameNo(%u)/TG(%lu,%lu)",
          __FUNCTION__, backup_caminfo.caminfo.rMapping_Info.eSensorMode,
          backup_caminfo.caminfo.rMapping_Info.eFeature,
          tuning_param_p1.cam_info->u8Id,
          static_cast<uint32_t>(tuning_param_p1.cam_info->u8Id),
          backup_caminfo.caminfo.rCropRzInfo.sTGout.width(),
          backup_caminfo.caminfo.rCropRzInfo.sTGout.height());

      // copy caminfo from result pool
      pCaminfoBuf = &backup_caminfo.caminfo;
    }
    if (pCaminfoBuf_3a == NULL && backup_caminfo.valid) {
      pCaminfoBuf_3a = &backup_caminfo.caminfo_3a;
    }

    if (pCaminfoBuf) {
      ::memcpy(tuning_param_p1.cam_info, pCaminfoBuf,
               sizeof(isphal::v1_0::IspPerframeControl));
    }
    if (pCaminfoBuf_3a) {
      ::memcpy(tuning_param_p1.cam_info_3a, pCaminfoBuf_3a,
               sizeof(isphal::v1_0::IspReadOnlyControl));
    }
  }

  // put shading data to input buffer:
  if (retShadingMeta == 0) {
    tuning_param_p1.shading_table = (const uint8_t*)(shadingRoMeta.array());
    tuning_param_p1.shading_table_size = shadingRoMeta.size();
    tuning_param_p1.cam_info->shd_info.data_valid = true;
  }

  // put cac data to input buffer:
  if (retCacMeta == 0) {
    tuning_param_p1.cac_table = (const uint8_t*)(cacRoMeta.array());
    tuning_param_p1.cac_table_size = cacRoMeta.size();
  }

  if (_sensor_feature != -999) {
    tuning_param_p1.cam_info->rMapping_Info.eSensorFeature =
        static_cast<NSIspTuning::ESensorFeature_T>(_sensor_feature);
  } else {
    tuning_param_p1.cam_info->rMapping_Info.eSensorFeature =
        NSIspTuning::ESensorFeature_OFF;
  }

  if (_quadratic_remosaic == MTK_ISPRM_MODE_P1_APPLY) {
    tuning_param_p1.cam_info->qrm_enable  = true;
    tuning_param_p1.cam_info->qbpc_enable = true;
  } else {
    tuning_param_p1.cam_info->qrm_enable  = false;
    tuning_param_p1.cam_info->qbpc_enable = false;
  }

  IMetadata* appMeta = const_cast<IMetadata*>(control_from_camsys.appMeta);

  MUINT8 i4CapIntent = 0xFF;
  uint8_t tone_map_mode = 0xFF;
  int32_t _custom_feature = -999;
  int32_t contrast_level = 0xFF;

  // burst read for app meta
  int resultAppMeta =
      appMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
        int err = 0;

        err |= entry.readEntry<MUINT8>(MTK_CONTROL_CAPTURE_INTENT, i4CapIntent);

        err |= entry.readEntry<uint8_t>(MTK_TONEMAP_MODE, tone_map_mode);

        if (is_capture) {
          err |= entry.readEntry<int32_t>(
              MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING, _custom_feature);
        } else {
          err |= entry.readEntry<int32_t>(
              MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING, _custom_feature);
        }

        err |= entry.readEntry<int32_t>(
          MTK_ISP_FEATURE_CONTROL_CONTRAST_LEVEL, contrast_level);

        return err;
      });

  if (_feature == -999) {
    switch (i4CapIntent) {
      case MTK_CONTROL_CAPTURE_INTENT_PREVIEW:
      case MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG:
        tuning_param_p1.cam_info->rMapping_Info.eFeature =
            NSIspTuning::EFeature_Preview;
        break;

      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD:
      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT:
        tuning_param_p1.cam_info->rMapping_Info.eFeature =
            NSIspTuning::EFeature_Video;
        break;

      default:
        tuning_param_p1.cam_info->rMapping_Info.eFeature =
            NSIspTuning::EFeature_Preview;
        break;
    }

    MTKISPHAL_LOGE(
        "[%s] No ISP Feature: CaptureIntent: %d, Default Profile: %d",
        __FUNCTION__, i4CapIntent,
        tuning_param_p1.cam_info->rMapping_Info.eFeature);
  } else {
    if (_feature >= EFeature_NUM) {
      MTKISPHAL_LOGE("[%s] Feature:(%ld) exceeds max num of feature(%d)",
                     __FUNCTION__, _feature, EFeature_NUM);
    } else {
      tuning_param_p1.cam_info->rMapping_Info.eFeature =
          static_cast<NSIspTuning::EFeature_T>(_feature);
    }
  }

  if (_custom_feature != -999) {
    tuning_param_p1.cam_info->rMapping_Info.eCustomFeature =
        static_cast<NSIspTuning::ECustomFeature_T>(_custom_feature);
  } else {
    tuning_param_p1.cam_info->rMapping_Info.eCustomFeature =
        NSIspTuning::ECustomFeature_OFF;
  }

  if (tone_map_mode == MTK_TONEMAP_MODE_CONTRAST_CURVE)
    tuning_param_p1.cam_info->tone_map_mode = isphal::v1_0::kToneMapModeMaual;

  // app meta part
  queryToneMapCurve(control_from_camsys, *tuning_param_p1.cam_info);

  tuning_param_p1.capture_mode =
      (i4CapIntent == MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT ||
       i4CapIntent == MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG ||
       i4CapIntent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE)
          ? isphal::v1_0::kCaptureModeNormal
          : isphal::v1_0::kCaptureModeNone;

  tuning_param_p1.cam_info->contrast_level = contrast_level;

  /****************************
   *    NDD
   ****************************/
  std::shared_ptr<IOdtUtils> odt = IOdtUtils::getInstance(m_i4SensorIdx);

  if ((ndd && ndd->is_enable_ndd()) || (odt && odt->is_enable())) {
    // update input
    NddData ndd_data;
    eCategory category;
    ndd->query_ndd_info(*(control_from_camsys.halMeta), category, ndd_data);
    ndd_data.sensorId = static_cast<eSensorId>(m_i4SensorIdx);
    tuning_param_p1.cam_info->rNdd_info.ndd_data = ndd_data;
    tuning_param_p1.cam_info->rNdd_info.ndd_category = category;
  }

  /****************************
   *    Scenario Recorder
   ****************************/
  tuning_param_p1.cam_info->sr_para.enable = m_i4RecorderEnable;
  if (m_i4RecorderEnable == 1) {
    tuning_param_p1.cam_info->sr_para.pHalMeta = control_from_camsys.halMeta;
    // decision log
    tuning_param_p1.cam_info->sr_para.decision_param.magicNum =
        static_cast<uint32_t>(tuning_param_p1.cam_info->u8Id);
    tuning_param_p1.cam_info->sr_para.decision_param.staticInfo.sensorId =
        m_i4SensorIdx;
    tuning_param_p1.cam_info->sr_para.decision_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p1.cam_info->sr_para.decision_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
    // execution log
    tuning_param_p1.cam_info->sr_para.result_param.magicNum =
        static_cast<uint32_t>(tuning_param_p1.cam_info->u8Id);
    tuning_param_p1.cam_info->sr_para.result_param.staticInfo.sensorId =
        m_i4SensorIdx;
    tuning_param_p1.cam_info->sr_para.result_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p1.cam_info->sr_para.result_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
  }

  return (retCamInfoMeta == 0);
}

bool dump_buffer(const mtk::isphal::Buffer& buffer,
                 const int64_t feature,
                 const int64_t stage,
                 const char* name) {
  FILE* pFile;
  char outName[500] = {'\0'};
  intptr_t dumpPtr = buffer.getVa();
  uint64_t dumpSize = buffer.getBufferSize();
  int snprintfRet = snprintf(outName, sizeof(outName),
           "/data/vendor/camera_dump/feature_%ld_stage_%ld_size_%ld.%s",
           feature, stage, dumpSize, name);
  if (snprintfRet < 0) {
    MTKISPHAL_LOGD("snprintfRet(%d) < 0", snprintfRet);
  }
  pFile = fopen(outName, "wb");
  if (pFile != NULL) {
    if (fwrite(reinterpret_cast<void*>(dumpPtr), dumpSize, 1, pFile) != 1) {
      MTKISPHAL_LOGE("fwrite for imgsys_statistics fail. "
                     "(addr:%" PRIiPTR ", size:%lu)",
                     dumpPtr, dumpSize);
    }
    if (fclose(pFile) < 0) {
      MTKISPHAL_LOGE("fclose return negative result.");
    }
  } else {
    MTKISPHAL_LOGE("can not fopen for imgsys_statistics");
  }
  return true;
}

bool dump_tuning_statistics(
    const int64_t feature,
    const int64_t stage,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics) {
  // 0: disable, 1: mcnr, 2:lpnr
  uint32_t dump_stats = mtk::isphal::GET_PROP("vendor.isp.tune_stat.dump", 0);
  // MTKISPHAL_LOGD("feature:%ld(mcnr:%d/lpnr:%d), "
  //                "stage:%ld, dump_stats_adb:%d",
  //                 feature, Comm_EFeature_Preview, Comm_EFeature_Capture_lpnr,
  //                 stage, dump_stats);
  if (((feature == EFeature_Capture_lpnr) && (dump_stats == 2)) ||
      ((feature == EFeature_Preview) && (dump_stats == 1))) {
    // imgsys_statistics
    dump_buffer(tuning_statistics.imgsys_statistics, feature, stage,
                "imgsys_statistics");
    // imgsys_hist_buffer
    dump_buffer(tuning_statistics.imgsys_hist_buffer, feature, stage,
                "imgsys_hist_buffer");
    // reserved
    for (auto& entry : tuning_statistics.reserved) {
      switch (entry.first) {
        case mtk::isphal::kISPExtBif_IN_HWME_STAT_0: {
          dump_buffer(entry.second, feature, stage, "IN_HWME_STAT_0");
        } break;
        case mtk::isphal::kISPExtBif_IN_HWME_STAT_1: {
          dump_buffer(entry.second, feature, stage, "IN_HWME_STAT_1");
        } break;
        case mtk::isphal::kISPExtBif_IN_HWME_MODE_0_TUN_BUF: {
          dump_buffer(entry.second, feature, stage, "IN_HWME_MODE_0_TUN_BUF");
        } break;
        case mtk::isphal::kISPExtBif_IN_FWME_FST: {
          dump_buffer(entry.second, feature, stage, "IN_FWME_FST");
        } break;
        case mtk::isphal::kISPExtBif_IN_FWMM_MMG_FBFST: {
          dump_buffer(entry.second, feature, stage, "IN_FWMM_MMG_FBFST");
        } break;
        case mtk::isphal::kISPExtBif_IN_FWMM_MMG_RST: {
          dump_buffer(entry.second, feature, stage, "IN_FWMM_MMG_RST");
        } break;
        case mtk::isphal::kISPExtBif_IN_WPE_BW_INFO: {
          dump_buffer(entry.second, feature, stage, "IN_WPE_BW_INFO");
        } break;
        case mtk::isphal::kISPExtBif_IN_GYRO_MV: {
          dump_buffer(entry.second, feature, stage, "IN_GYRO_MV");
        } break;
        case mtk::isphal::kISPExtBif_IN_WARP_MAP_X: {
          dump_buffer(entry.second, feature, stage, "IN_WARP_MAP_X");
        } break;
        case mtk::isphal::kISPExtBif_IN_WARP_MAP_Y: {
          dump_buffer(entry.second, feature, stage, "IN_WARP_MAP_Y");
        } break;
        case mtk::isphal::kISPExtBif_OUT_FWME_FST: {
          dump_buffer(entry.second, feature, stage, "OUT_FWME_FST");
        } break;
        case mtk::isphal::kISPExtBif_OUT_FWMM_MMG_FBFST: {
          dump_buffer(entry.second, feature, stage, "OUT_FWMM_MMG_FBFST");
        } break;
        case mtk::isphal::kISPExtBif_OUT_FWMM_MMG_RST: {
          dump_buffer(entry.second, feature, stage, "OUT_FWMM_MMG_RST");
        } break;
        case mtk::isphal::kISPExtBif_OUT_FWMM_MIL: {
          dump_buffer(entry.second, feature, stage, "OUT_FWMM_MIL");
        } break;
        default:
          break;
      }
    }
  }
  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::getCamSysReprocMetaTuning(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    mtk::isphal::IspTuningBufferP1& tuning_data,
    mtk_halisp_metaset* resultMeta) {
  bool i4Ret = false;

  // share buffer to metadata
  IMetadata::Memory caminfoRoMeta;
  IMetadata::Memory shadingRoMeta;
  IMetadata::Memory cacRoMeta;

  isphal::v1_0::TuningParamP1 tuning_param_p1 = {};
  isphal::v1_0::ReturnParamP1 result_p1 = {};

  mtk::isphal::v1_0::IspPerframeControl empty_camInfo;
  mtk::isphal::v1_0::IspReadOnlyControl empty_camInfo_3a;

  // this will be replace in parseCamsysReprocMetadata
  tuning_param_p1.cam_info = &empty_camInfo;
  tuning_param_p1.cam_info_3a = &empty_camInfo_3a;

  setupCamsysSelectInfo(tuning_data, result_p1);

  // put reprocessing tuning_data to tuning_data_reproc
  result_p1.tuning_data = &tuning_data;

  // setup metadata part
  bool parse_ret = true;

  parse_ret &= parseCamsysReprocMetadata(
      caminfoRoMeta, shadingRoMeta, cacRoMeta, control_from_camsys,
      isActionCapture(tuning_control.action), tuning_param_p1);

  // setup struct part
  parse_ret &= parseCamSysBriefPart(tuning_control, *tuning_param_p1.cam_info);

  // key different to camsys original flow
  tuning_param_p1.cam_info->is_camsys_reprocess = true;
  tuning_param_p1.magic_num = tuning_param_p1.cam_info->u8Id;

  MTKISPHAL_LOGP(
    "[CamsysIn] reproc magic_num(%u) "
    "P1 Meta: VA(%ld), FD(%d), buf size (%lu)"
    "(f,s,c,fs) = (%d, %d, %d, %d) "
    "i4fus_num(%d) hdr_type(%d) qbpc(%d), qrm(%d) ccm mode(%d) "
    "ccm matrix (%.2f,%.2f,%.2f)(%.2f,%.2f,%.2f)(%.2f,%.2f,%.2f) "
    "is_need_exif(%d) testSensorPatternMode(%d) contrast_level(%d)",
    static_cast<uint32_t>(tuning_param_p1.cam_info->u8Id),
    result_p1.tuning_data->p1_meta_buffer.getVa(),
    result_p1.tuning_data->p1_meta_buffer.getFd(),
    result_p1.tuning_data->p1_meta_buffer.getBufferSize(),
    tuning_param_p1.cam_info->rMapping_Info.eFeature,
    tuning_param_p1.cam_info->rMapping_Info.eStage,
    tuning_param_p1.cam_info->rMapping_Info.eCustomFeature,
    tuning_param_p1.cam_info->rMapping_Info.eSensorFeature,
    tuning_param_p1.cam_info->hwhdr_info.i4fus_num,
    tuning_param_p1.cam_info->hwhdr_info.hdr_type,
    tuning_param_p1.cam_info->qbpc_enable,
    tuning_param_p1.cam_info->qrm_enable,
    m_u1ColorCorrectMode,
    tuning_param_p1.cam_info->color_correction_transform.mat[0],
    tuning_param_p1.cam_info->color_correction_transform.mat[1],
    tuning_param_p1.cam_info->color_correction_transform.mat[2],
    tuning_param_p1.cam_info->color_correction_transform.mat[3],
    tuning_param_p1.cam_info->color_correction_transform.mat[4],
    tuning_param_p1.cam_info->color_correction_transform.mat[5],
    tuning_param_p1.cam_info->color_correction_transform.mat[6],
    tuning_param_p1.cam_info->color_correction_transform.mat[7],
    tuning_param_p1.cam_info->color_correction_transform.mat[8],
    tuning_param_p1.is_need_exif,
    m_i4TestSensorPatternMode, tuning_param_p1.cam_info->contrast_level);

  NSCam::IMetadata rexifMeta;
  NSCam::IMetadata::Memory rpdbgIsp;

  setupCamsysExifRequire(control_from_camsys, tuning_param_p1, result_p1,
                         resultMeta, rexifMeta, rpdbgIsp);

  if (parse_ret ||
      (gMultitonBackupCaminfo[m_i4SensorIdx].valid == true) ||
      (tuning_control.update_mode == isphal::kIspUpdateModeWithoutHistory)) {
    i4Ret = (m_pHalisp->getCamSysMetaTuning(&tuning_param_p1, &result_p1) == 0)
                ? true
                : false;
  } else {
    MTKISPHAL_LOGE("[%s] NG (no caminfo)", __FUNCTION__);
    i4Ret = false;
  }  // end of caminfo null check

  // Camsys reproc plugin
  m_pPluginNotifier->doAllCamSysReprocPostProc(
    control_from_camsys, control_imgsys,
    tuning_control, tuning_data);

  int32_t odt_ret = 0;

  odt_ret = OdtMetaBuffer(
      (uint32_t)eModule::kMETA_P1,
      static_cast<uint32_t>(tuning_param_p1.magic_num),
      tuning_param_p1.cam_info->rMapping_Info.eStage, 0,
      tuning_param_p1.cam_info->rNdd_info,
      reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
      result_p1.tuning_data->p1_meta_buffer.getBufferSize());

  int32_t ndd_ret = 0;
  ndd_ret = dumpISPNDD(
      (uint32_t)eModule::kMETA_P1, tuning_param_p1.cam_info->rNdd_info,
      reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
      result_p1.tuning_data->p1_meta_buffer.getBufferSize());

  MTKISPHAL_LOGD_IF((odt_ret == 0 || ndd_ret == 0),
                    "ODT(%d), NDD(%d) is active", odt_ret, ndd_ret);

  if (resultMeta) {
    updateCamsysExif2Metadata(tuning_param_p1, result_p1, rexifMeta, rpdbgIsp,
                              resultMeta);
  } else {
    MTKISPHAL_LOGD("There is no resultMeta from MW.");
  }

  m_pHalisp->reportStatus4CamSys(&tuning_param_p1, &result_p1);

  return i4Ret;
}

int mtk::ispcf::HalISPAdapterImpBase::getImgSysMetaTuning(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const isphal::IspTuningStatisticsP2& tuning_statistics,
    isphal::IspTuningBufferP2& tuning_data,
    mtk_halisp_metaset* resultMeta) {
  uint32_t test_en = mtk::isphal::GET_PROP("vendor.isphal.reproc.ut", 0);

  if (test_en) {
    // test reproc flow
    mtk::isphal::IspTuningControl tuning_control;
    mtk::isphal::IspTuningBufferP1 tuning_data;
    isphal::size imgSize = {};

    tuning_control.stage = NSIspTuning::EStage_P1;

    std::vector<int> memory_buf;

    mtk_isp_buf_info bufferInfo;

    queryISPBufferInfo(&bufferInfo, imgSize);

    memory_buf.resize(bufferInfo.camsys_meta_size);

    mtk::isphal::Buffer p1_meta(reinterpret_cast<intptr_t>(memory_buf.data()),
                                0, 0, memory_buf.size());

    tuning_data.p1_meta_buffer = p1_meta;

    getCamSysReprocMetaTuning(control_from_camsys, control_from_camsys,
                              tuning_control, tuning_data, resultMeta);
  }

  bool i4Ret = false;

  // share buffer to metadata
  IMetadata::Memory caminfoRoMeta;
  IMetadata::Memory shadingRoMeta;
  IMetadata::Memory tsfsoRoMeta;
  IMetadata::Memory cacRoMeta;
  IMetadata::Memory moduleRoMeta;

  isphal::v1_0::TuningParamDip tuning_param_p2 = {};
  isphal::v1_0::ReturnParamDip result_p2 = {};
  tuning_param_p2.tuning_stat.push_back(&tuning_statistics);
  result_p2.tuning_data.push_back(&tuning_data);

  tuning_param_p2.imgsys_info.emplace_back();
  mtk::isphal::v1_0::IspImgSysControl& imgsys_info =
      tuning_param_p2.imgsys_info.back();
  imgsys_info.mock_imgsys = tuning_control.mock || (imgsys_mock_en != 0);

  // pre-processing for plugin
  std::vector<
      std::pair<std::string,
                std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>>
      buf_list_in;
  bool plugin_ret1 = m_pPluginNotifier->doAllImgSysPreproc(
      control_from_camsys, control_imgsys, tuning_control, tuning_statistics,
      *result_p2.tuning_data[0], buf_list_in);

  if (plugin_ret1) {
    MTKISPHAL_LOGD("There are some plugin available for pre-processing");

    for (auto& plugin : buf_list_in) {
      for (auto& el : plugin.second) {
        uint32_t* p_buf = reinterpret_cast<uint32_t*>(el.second.getVa());

        if (p_buf != NULL) {
          MTKISPHAL_LOGD(
              "feature %s, "
              "type %d, pBuf %p"
              "input buffer[0] %d",
              plugin.first.c_str(), el.first, p_buf, p_buf[0]);
          // special bit setting for AINR or customer's flow
          if (el.first == kISPPLUGIN_BIT_INFO) {
            auto bit_info =
                reinterpret_cast<mtk::isphal::v1_0::SpecialBitInfo*>(p_buf);
            tuning_param_p2.bit_info = *bit_info;
          }
        } else {
          MTKISPHAL_LOGD(
              "feature %s, "
              "type %d, pBuf %p",
              plugin.first.c_str(), el.first, p_buf);
        }
      }
    }
  }

  // setup metadata part
  bool parse_ret = true;
  int32_t camsysFrmId = -1;

  parse_ret &= parsePipelineMetadata(
      caminfoRoMeta, shadingRoMeta, tsfsoRoMeta, cacRoMeta, moduleRoMeta,
      control_from_camsys, isActionCapture(tuning_control.action),
      tuning_param_p2, camsysFrmId);

  dump_tuning_statistics(tuning_param_p2.cam_info.rMapping_Info.eFeature,
                         tuning_control.stage, tuning_statistics);
  parse_ret &=
      parseImgSysMetadata(control_imgsys, tuning_param_p2.imgsys_info[0]);

  // setup struct part
  parse_ret &= parseImgSysBriefPart(tuning_control, *result_p2.tuning_data[0],
                                    tuning_param_p2.imgsys_info[0]);

  // mix camsys meta and imgsys meta together
  parse_ret &= mixMetadataParseResult(
      isActionCapture(tuning_control.action), tuning_param_p2.is_need_exif,
      tuning_param_p2.camsys_history, tuning_param_p2.cam_info,
      tuning_param_p2.imgsys_info[0]);

  if (m_i4LogEn & HALISP_LOG_SET_P2)
    printImgsysParseResult(
        isActionCapture(tuning_control.action), tuning_param_p2.is_need_exif,
        tuning_param_p2.camsys_history, tuning_param_p2.cam_info,
        tuning_param_p2.imgsys_info, tuning_param_p2.pModulesCtrl, camsysFrmId);

  NSCam::IMetadata rexifMeta;
  NSCam::IMetadata::Memory rpdbgIsp, p3ADbg;

  setupImgsysExifRequire(control_from_camsys, tuning_param_p2, result_p2,
                         resultMeta, rexifMeta, rpdbgIsp, p3ADbg);
  if (parse_ret ||
      (gMultitonBackupCaminfo[m_i4SensorIdx].valid == true) ||
      (tuning_control.update_mode == isphal::kIspUpdateModeWithoutHistory)) {
    i4Ret = (m_pHalisp->getImgSysMetaTuning(&tuning_param_p2, &result_p2) == 0)
                ? true
                : false;
  } else {
    MTKISPHAL_LOGE("[%s] NG (no caminfo)", __FUNCTION__);
    i4Ret = false;
  }  // end of caminfo null check

  // flush ion buffer here to workaround
  if (ionBufferFlush(result_p2) == false)
    i4Ret = false;

  // post-processing for plugin
  bool plugin_ret2 = m_pPluginNotifier->doAllImgSysPostProc(
      control_from_camsys, control_imgsys, tuning_control, tuning_statistics,
      *result_p2.tuning_data[0], result_p2.exif);

  if (plugin_ret2) {
    MTKISPHAL_LOGD("There are some plugin available for post-processing");
  }

  int32_t odt_ret = 0;
  odt_ret = OdtMetaBuffer(
      (uint32_t)eModule::kMETA_P2,
      static_cast<uint32_t>(tuning_param_p2.cam_info.u8Id),
      tuning_param_p2.imgsys_info[0].rMapping_Info.eStage,
      tuning_param_p2.cam_info.multi_frame_bss_index,
      tuning_param_p2.imgsys_info[0].rNdd_info,
      reinterpret_cast<void*>(result_p2.tuning_data[0]->p2_meta_buffer.getVa()),
      result_p2.meta_size);

  int32_t ndd_ret = 0;
  ndd_ret = dumpISPNDD(
      (uint32_t)eModule::kMETA_P2, tuning_param_p2.imgsys_info[0].rNdd_info,
      reinterpret_cast<void*>(result_p2.tuning_data[0]->p2_meta_buffer.getVa()),
      result_p2.meta_size);

  // debug info
  int32_t ndd_isp_info_ret = -2;
  if (result_p2.exif.valid) {
    // dump isp info
    ndd_isp_info_ret = dumpISPInfo(tuning_param_p2.imgsys_info[0].rNdd_info,
                                   tuning_param_p2.exif_3a, result_p2.exif);
  }

  MTKISPHAL_LOGD_IF((odt_ret == 0 || ndd_ret == 0 || ndd_isp_info_ret == 0),
                    "ODT(%d), NDD(%d, %d) is active", odt_ret, ndd_ret,
                    ndd_isp_info_ret);

  if (resultMeta) {
    updateImgsysExif2Metadata(tuning_param_p2, result_p2, rexifMeta, rpdbgIsp,
                              resultMeta);

    updateCamInfo2Metadata(tuning_param_p2.cam_info, resultMeta);

    updateResult2Metadata(result_p2.tone_map_curve, rexifMeta, resultMeta);
  } else {
    MTKISPHAL_LOGD("There is no resultMeta from MW.");
  }

  updatePipelineMetadata(tuning_param_p2.cam_info, control_from_camsys);

  releaseImgsysMemory(tuning_param_p2);

  if (i4Ret) {
    return tuning_param_p2.cam_info.summary_ret_err;
  } else {
    return i4Ret;
  }
}

bool mtk::ispcf::HalISPAdapterImpBase::parseCamSysBriefPart(
    const mtk::isphal::IspTuningControl& tuning_control,
    mtk::isphal::v1_0::IspPerframeControl& cam_info) {
  auto stage = static_cast<NSIspTuning::EStage_T>(tuning_control.stage);

  // replace with correct stage
  cam_info.rMapping_Info.eStage = stage;
  cam_info.rMapping_Info.eAction = (EAction_T)tuning_control.action;

  /****************************
   *    Scenario Recorder
   ****************************/
  INdd* ndd = INdd::getInstance();
  if (ndd) {
    cam_info.rNdd_info.ndd_data.stage = stage;
    cam_info.rNdd_info.ndd_data.action = tuning_control.action;
  }

  /****************************
   *    Scenario Recorder
   ****************************/
  if (m_i4RecorderEnable == 1) {
    cam_info.sr_para.result_param.stageId = stage;
  }

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::parseImgSysBriefPart(
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningBufferP2& tuning_data,
    mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  uint8_t u1P2TuningUpdate = tuning_control.update_mode;
  imgsys_info.tuing_update_mode =
      static_cast<isphal::v1_0::TuningUpdateMode>(u1P2TuningUpdate);

  imgsys_info.stage = static_cast<NSIspTuning::EStage_T>(tuning_control.stage);

  auto& image_desc = tuning_data.in_image.first;

  mtk::isphal::Size imgsys_in_size(image_desc.getWidth(),
                                   image_desc.getHeight());
  imgsys_info.rCropRzInfo.imgsys_in_size = imgsys_in_size;

  imgsys_info.is_capture = isActionCapture(tuning_control.action);
  imgsys_info.action = tuning_control.action;

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::mixMetadataParseResult(
    bool is_capture,
    bool is_need_exif,
    const isphal::v1_0::HalIspInputSetup& camsys_working_variable,
    mtk::isphal::v1_0::IspPerframeControl& cam_info,
    mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  MINT32 ResizeYUV = imgsys_info.ResizeYUV;
  int32_t p2_in_img_fmg = imgsys_info.srcimg_descriptor.p2_in_img_fmg;

  if (cam_info.srcimg_descriptor.format != isphal::kImageFormatMtkRawIR) {
    switch (p2_in_img_fmg) {
      case ERaw2Yuv:
        imgsys_info.srcimg_descriptor.format = isphal::kImageFormatMtkRawBayer;
        break;
      case ERaw2Yuv_MONO:
        imgsys_info.srcimg_descriptor.format = isphal::kImageFormatMtkRawMono;
        break;
      case EYuv2Yuv:
        imgsys_info.srcimg_descriptor.format = isphal::kImageFormatMtkYuvReProc;
        break;
      default:
        imgsys_info.srcimg_descriptor.format = isphal::kImageFormatUndef;
        break;
    }
  }

  if (p2_in_img_fmg == EYuv2Yuv) {
    MUINT32 ResizeYUV_W = ResizeYUV & 0x0000FFFF;
    MUINT32 ResizeYUV_H = ResizeYUV >> 16;

    if (ResizeYUV_W != 0 && ResizeYUV_H != 0) {
      mtk::isphal::Size p2In(ResizeYUV_W, ResizeYUV_H);
      imgsys_info.rCropRzInfo.imgsys_in_size = p2In;
    }
  }
  // end if size config

  // decide app part
  uint8_t tone_map_mode = camsys_working_variable.tone_map_mode;
  uint8_t edge_mode = camsys_working_variable.edge_mode;
  uint8_t nr_mode = camsys_working_variable.nr_mode;

  if ((nr_mode == MTK_NOISE_REDUCTION_MODE_OFF) ||
      (nr_mode == MTK_NOISE_REDUCTION_MODE_ZERO_SHUTTER_LAG) ||
      (nr_mode == MTK_NOISE_REDUCTION_MODE_MINIMAL))
    imgsys_info.nr_mode = isphal::v1_0::kNoiseReductionModeOff;
  else
    imgsys_info.nr_mode = isphal::v1_0::kNoiseReductionModeOn;

  bool bypass_nr = imgsys_info.bypass_nr;
  bool bFinal_nr_mode = ((MBOOL)imgsys_info.nr_mode || bypass_nr);

  imgsys_info.nr_mode =
      (bFinal_nr_mode == 0)
          ? isphal::v1_0::kNoiseReductionModeOn
          : isphal::v1_0::kNoiseReductionModeOff;  // Disable NR if byPassNR
                                                   // or mode off

  // copy caminfo
  imgsys_info.rMapping_Info = cam_info.rMapping_Info;
  imgsys_info.rMapping_Info_with_sys_info =
      cam_info.rMapping_Info_with_sys_info;
  imgsys_info.rNdd_info = cam_info.rNdd_info;
  imgsys_info.sr_para = cam_info.sr_para;

  // replace with correct stage
  imgsys_info.rMapping_Info.eStage =
      static_cast<NSIspTuning::EStage_T>(imgsys_info.stage);
  imgsys_info.rMapping_Info.eAction =
      static_cast<NSIspTuning::EAction_T>(imgsys_info.action);

  /****************************
   *    Scenario Recorder
   ****************************/
  INdd* ndd = INdd::getInstance();
  if (ndd) {
    imgsys_info.rNdd_info.ndd_data.stage = imgsys_info.stage;
    imgsys_info.rNdd_info.ndd_data.action = imgsys_info.action;
  }

  /****************************
   *    Scenario Recorder
   ****************************/
  if (m_i4RecorderEnable == 1) {
    imgsys_info.sr_para.result_param.stageId = imgsys_info.stage;
  }

  MTKISPHAL_LOGD_IF(m_i4DbCheckLogEn,
    "[CAT][ISP][DB_CHECK][P2] magic_num:%lu i4ZoomRatio_x100:%d "
    "action:%d sensor_mode:%d eFlash:%d targetSize.w:%lu targetSize.h:%lu "
    "eApp:%d eSensorFeature:%d eCustomFeature:%d eFeature:%d eCustom:%d "
    "fgFDEnable:%d",
    cam_info.u8Id, cam_info.i4ZoomRatio_x100, imgsys_info.action,
    cam_info.rMapping_Info.eSensorMode, cam_info.rMapping_Info.eFlash,
    cam_info.rCropRzInfo.targetSize.width(),
    cam_info.rCropRzInfo.targetSize.height(), cam_info.rMapping_Info.eApp,
    cam_info.rMapping_Info.eSensorFeature,
    cam_info.rMapping_Info.eCustomFeature, cam_info.rMapping_Info.eFeature,
    cam_info.rMapping_Info.eCustom, cam_info.fgFDEnable);

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::printImgsysParseResult(
    bool is_capture,
    bool is_need_exif,
    const isphal::v1_0::HalIspInputSetup& camsys_working_variable,
    mtk::isphal::v1_0::IspPerframeControl& cam_info,
    std::vector<mtk::isphal::v1_0::IspImgSysControl>& imgsys_info_list,
    const uint8_t* pModulesCtrl, const int32_t& camsysFrmId) {
  char buff[1024];

  int snprintfRet = snprintf(buff, sizeof(buff),
           "[ImgsysIn %u] (idx, dev)=(%d, %d), uId(%llu), "
           "camsysId(%d), Cap(%d), "
           "(tone, edge, nr)=(%d, %d, %d), "
           "exif(%d), bSize (%lu), bssIdx(%d), "
           "roPtr(%p), "
           "sync2A(%d), isSlave(%d), masterSensorID(%d), "
           "edge_level(%d), saturation_level(%d), contrast_level(%d) ",
           static_cast<uint32_t>(cam_info.u8Id), m_i4SensorIdx, m_i4SensorDev,
           m_user_id, camsysFrmId, is_capture,
           camsys_working_variable.tone_map_mode,
           camsys_working_variable.edge_mode, camsys_working_variable.nr_mode,
           is_need_exif, imgsys_info_list.size(),
           cam_info.multi_frame_bss_index, pModulesCtrl,
           cam_info.rP1SyncInfo.sync_2a_mode,
           cam_info.rP1SyncInfo.slave_p1,
           cam_info.rP1SyncInfo.master_sensor_idx,
           cam_info.edge_level, cam_info.saturation_level,
           cam_info.contrast_level);
  if (snprintfRet < 0) {
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P2,
      "snprintfRet(%d) < 0", snprintfRet);
  }

  std::string buffAsStdStr = buff;

  for (int i = 0; i < imgsys_info_list.size(); i++) {
    char buff2[1024] = "";
    snprintfRet = snprintf(buff2, sizeof(buff2),
             "[i=%d] Action(%d), mode(%d) "
             "(f,s,c,fs)=(%d, %d, %d, %d), "
             "(TNR frameIdx, scaleIdx, totalScale)=(%d, %d, %d) "
             "dsMode(%d), frameNum(%d), "
             "exif(%d) ",
             i, imgsys_info_list[i].action,
             imgsys_info_list[i].tuing_update_mode,
             imgsys_info_list[i].rMapping_Info.eFeature,
             imgsys_info_list[i].rMapping_Info.eStage,
             imgsys_info_list[i].rMapping_Info.eCustomFeature,
             imgsys_info_list[i].rMapping_Info.eSensorFeature,
             imgsys_info_list[i].tnr_fw_config.frameIndex,
             imgsys_info_list[i].tnr_fw_config.scaleIndex,
             imgsys_info_list[i].tnr_fw_config.totalScaleNo,
             imgsys_info_list[i].ds_mode, imgsys_info_list[i].total_frame_num,
             imgsys_info_list[i].is_need_dump_exif);
    if (snprintfRet < 0) {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P2,
        "snprintfRet(%d) < 0", snprintfRet);
    }

    std::string imgsys_print = buff2;

    if ((buffAsStdStr.size() + imgsys_print.size()) > MTKISPHAL_LOG_LINE_CNT) {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P2, "%s",
                        buffAsStdStr.c_str());

      buffAsStdStr = "[ImgsysIn " +
                     std::to_string(static_cast<uint32_t>(cam_info.u8Id)) + "]";
    }

    buffAsStdStr.append(imgsys_print);
  }

  if (buffAsStdStr.size() > 0)
    MTKISPHAL_LOGP("%s", buffAsStdStr.c_str());

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::ionBufferFlush(
    isphal::v1_0::ReturnParamDip& result_p2) {
  int flush_size = result_p2.tuning_data.size();
  bool ret = true;

  for (int i = 0; i < flush_size; i++) {
    auto buffer_format =
        result_p2.tuning_data[i]->p2_meta_buffer.getBufferFormat();

    if (buffer_format != NSCam::EImageFormat::eImgFmt_ISP_TUNING) {
      // flush real
      m_cache_flusher->flushBuffer(
          result_p2.tuning_data[i]->p2_meta_buffer.getFd(),
          reinterpret_cast<void*>(
              result_p2.tuning_data[i]->p2_meta_buffer.getVa()),
          result_p2.tuning_data[i]->p2_meta_buffer.getBufferSize());

      MTKISPHAL_LOGW(
          "[%s] please allocate tuning buffer with eImgFmt_ISP_TUNING"
          " at index (%d) instead of format (0x%x)",
          __FUNCTION__, i, buffer_format);

      ret &= false;
    }
  }

  return ret;
}

bool mtk::ispcf::HalISPAdapterImpBase::setupCamsysExifRequire(
    const mtk_halisp_metaset& control_from_camsys,
    isphal::v1_0::TuningParamP1& tuning_param_p1,
    isphal::v1_0::ReturnParamP1& result_p1,
    mtk_halisp_metaset* resultMeta,
    NSCam::IMetadata& rexifMeta,
    NSCam::IMetadata::Memory& rpdbgIsp) {
  bool bResult3aMetaExif = MFALSE;

  if (resultMeta && resultMeta->halMeta) {
    if (mtk::hal3a::QUERY_ENTRY_SINGLE(*resultMeta->halMeta,
                                       MTK_3A_EXIF_METADATA, &rexifMeta)) {
      mtk::hal3a::QUERY_ENTRY_SINGLE<NSCam::IMetadata::Memory>(
          rexifMeta, MTK_3A_EXIF_DBGINFO_ISP_DATA, &rpdbgIsp);
      bResult3aMetaExif = MTRUE;
    }
  }

  if (!bResult3aMetaExif) {
    if (mtk::hal3a::QUERY_ENTRY_SINGLE(*control_from_camsys.halMeta,
                                       MTK_3A_EXIF_METADATA, &rexifMeta)) {
      mtk::hal3a::QUERY_ENTRY_SINGLE<NSCam::IMetadata::Memory>(
          rexifMeta, MTK_3A_EXIF_DBGINFO_ISP_DATA, &rpdbgIsp);
    }
  }

  // setup exif & call getImgSysMetaTuning to ihalisp
  // check if need to update exif info
  if (tuning_param_p1.is_need_exif) {
    if (rpdbgIsp.size() >= sizeof(AAA_DEBUG_INFO2_T) &&
        rpdbgIsp.size() <= isphal::v1_0::ISP_EXIF_SIZE) {
      // after got p1 debug info
      memcpy(&result_p1.exif.data[0], rpdbgIsp.editArray(),
             sizeof(rpdbgIsp.size()));
      result_p1.exif.valid = true;
    } else {
      result_p1.exif.valid = false;
    }
  }

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::setupImgsysExifRequire(
    const mtk_halisp_metaset& control_from_camsys,
    isphal::v1_0::TuningParamDip& tuning_param_p2,
    isphal::v1_0::ReturnParamDip& result_p2,
    mtk_halisp_metaset* resultMeta,
    NSCam::IMetadata& rexifMeta,
    NSCam::IMetadata::Memory& rpdbgIsp,
    NSCam::IMetadata::Memory& p3ADbg) {
  bool bResult3aMetaExif = MFALSE;

  if (resultMeta && resultMeta->halMeta) {
    if (mtk::hal3a::QUERY_ENTRY_SINGLE(*resultMeta->halMeta,
                                       MTK_3A_EXIF_METADATA, &rexifMeta)) {
      mtk::hal3a::QUERY_ENTRY_SINGLE<NSCam::IMetadata::Memory>(
          rexifMeta, MTK_3A_EXIF_DBGINFO_ISP_DATA, &rpdbgIsp);
      bResult3aMetaExif = MTRUE;
    }
  }

  if (!bResult3aMetaExif) {
    if (mtk::hal3a::QUERY_ENTRY_SINGLE(*control_from_camsys.halMeta,
                                       MTK_3A_EXIF_METADATA, &rexifMeta)) {
      mtk::hal3a::QUERY_ENTRY_SINGLE<NSCam::IMetadata::Memory>(
          rexifMeta, MTK_3A_EXIF_DBGINFO_ISP_DATA, &rpdbgIsp);
    }
  }

  if (IMetadata::getEntry<IMetadata::Memory>(
          &rexifMeta, MTK_3A_EXIF_DBGINFO_AAA_DATA, p3ADbg)) {
    tuning_param_p2.exif_3a.size = (MINT32)p3ADbg.size();
    tuning_param_p2.exif_3a.data = (const uint8_t*)(p3ADbg.array());
  }

  // setup exif & call getImgSysMetaTuning to ihalisp
  // check if need to update exif info
  if (tuning_param_p2.is_need_exif) {
    if (rpdbgIsp.size() >= sizeof(AAA_DEBUG_INFO2_T) &&
        rpdbgIsp.size() <= isphal::v1_0::ISP_EXIF_SIZE) {
      // after got p1 debug info
      result_p2.exif.data = rpdbgIsp.editArray();
      result_p2.exif.size = rpdbgIsp.size();
      result_p2.exif.valid = true;
    } else {
      result_p2.exif.valid = false;
    }
  }

  return true;
}

void mtk::ispcf::HalISPAdapterImpBase::updateCamsysExif2Metadata(
    isphal::v1_0::TuningParamP1& tuning_param_p1,
    isphal::v1_0::ReturnParamP1& result_p1,
    NSCam::IMetadata& rexifMeta,
    NSCam::IMetadata::Memory& rpdbgIsp,
    mtk_halisp_metaset* resultMeta) {
  // check if need to update exif info
  if (tuning_param_p1.is_need_exif) {
    // after got p1 debug info, append p2 debug info, and then put to result
    if (result_p1.exif.valid) {
      mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT32>(
          &rexifMeta, MTK_3A_EXIF_DBGINFO_ISP_KEY, ISP_DEBUG_KEYID);

      // write back to meta and update
      memcpy(rpdbgIsp.editArray(), &result_p1.exif.data[0], rpdbgIsp.size());

      mtk::hal3a::UPDATE_ENTRY_SINGLE(&rexifMeta, MTK_3A_EXIF_DBGINFO_ISP_DATA,
                                      rpdbgIsp);
    }

    if (resultMeta && resultMeta->halMeta) {
      mtk::hal3a::UPDATE_ENTRY_SINGLE(resultMeta->halMeta, MTK_3A_EXIF_METADATA,
                                      rexifMeta);
    } else {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P2,
        "update exif meta fail resultMeta(%p)", resultMeta);
      if (resultMeta) {
        MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P2,
          "update exif meta fail resultMeta->halMeta(%p)", resultMeta->halMeta);
      }
    }

    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                      "[%s] EXIF valid(%d) meta size(%lu)", __FUNCTION__,
                      result_p1.exif.valid, rpdbgIsp.size());
  }

  return;
}

void mtk::ispcf::HalISPAdapterImpBase::updateImgsysExif2Metadata(
    isphal::v1_0::TuningParamDip& tuning_param_p2,
    isphal::v1_0::ReturnParamDip& result_p2,
    NSCam::IMetadata& rexifMeta,
    NSCam::IMetadata::Memory& rpdbgIsp,
    mtk_halisp_metaset* resultMeta) {
  // check if need to update exif info
  if (tuning_param_p2.is_need_exif) {
    // after got p1 debug info, append p2 debug info, and then put to result
    if (result_p2.exif.valid) {
      mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT32>(
          &rexifMeta, MTK_3A_EXIF_DBGINFO_ISP_KEY, ISP_DEBUG_KEYID);
      mtk::hal3a::UPDATE_ENTRY_SINGLE(&rexifMeta, MTK_3A_EXIF_DBGINFO_ISP_DATA,
                                      rpdbgIsp);
    }

    if (resultMeta && resultMeta->halMeta) {
      mtk::hal3a::UPDATE_ENTRY_SINGLE(resultMeta->halMeta, MTK_3A_EXIF_METADATA,
                                      rexifMeta);
    } else {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P2,
        "update exif meta fail resultMeta(%p)", resultMeta);
      if (resultMeta) {
        MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P2,
          "update exif meta fail resultMeta->halMeta(%p)", resultMeta->halMeta);
      }
    }

    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                      "[%s] EXIF valid(%d) meta size(%lu)", __FUNCTION__,
                      result_p2.exif.valid, rpdbgIsp.size());
  }

  return;
}

void mtk::ispcf::HalISPAdapterImpBase::updateResult2Metadata(
    mtk::isphal::v1_0::ToneMapCurve& tone_map_curve,
    NSCam::IMetadata& rexifMeta,
    mtk_halisp_metaset* resultMeta) {
  // update tone map curve to app meta
  if (resultMeta != NULL && resultMeta->appMeta != NULL) {
    float *pIn, *pOut;
    int32_t i4NumPt = isphal::v1_0::ISP_TONE_MAP_CURVE_SIZE;

    std::vector<float> pCurveR, pCurveG, pCurveB;

    // tonemap R channel
    {
      pIn = tone_map_curve.red_X;
      pOut = tone_map_curve.red_Y;

      for (int32_t i = 0; i < i4NumPt; i++) {
        pCurveR.push_back(*pIn++);
        pCurveR.push_back(*pOut++);
      }
    }

    // tonemap G channel
    {
      pIn = tone_map_curve.green_X;
      pOut = tone_map_curve.green_Y;

      for (int32_t i = 0; i < i4NumPt; i++) {
        pCurveG.push_back(*pIn++);
        pCurveG.push_back(*pOut++);
      }
    }

    // tonemap B channel
    {
      pIn = tone_map_curve.blue_X;
      pOut = tone_map_curve.blue_Y;

      for (int32_t i = 0; i < i4NumPt; i++) {
        pCurveB.push_back(*pIn++);
        pCurveB.push_back(*pOut++);
      }
    }

    // burst write for app meta
    resultMeta->appMeta->burstWrite([&](IMetadata::BurstEntry& entry) {
      entry.writeEntries<float>(MTK_TONEMAP_CURVE_RED, pCurveR.data(),
                                pCurveR.size());
      entry.writeEntries<float>(MTK_TONEMAP_CURVE_GREEN, pCurveG.data(),
                                pCurveG.size());
      entry.writeEntries<float>(MTK_TONEMAP_CURVE_BLUE, pCurveB.data(),
                                pCurveB.size());
    });

  } else {
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                      "resultMeta(%p)", resultMeta);
    if (resultMeta) {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                        "resultMeta->appMeta(%p)", resultMeta->appMeta);
    }
  }

  return;
}

void mtk::ispcf::HalISPAdapterImpBase::updateCamInfo2Metadata(
    const isphal::v1_0::IspPerframeControl& cam_info,
    mtk_halisp_metaset* resultMeta) {
  // HAL Meta
  NSCam::IMetadata::Memory tnrTcyCurve;
  uint32_t tcySize = sizeof(cam_info.tnr_tcy_curve);
  tnrTcyCurve.resize(tcySize);

  if (tnrTcyCurve.editArray() && resultMeta->halMeta) {
    ::memcpy(tnrTcyCurve.editArray(), cam_info.tnr_tcy_curve.data(), tcySize);
    resultMeta->halMeta->burstWrite([&](IMetadata::BurstEntry& entry) {
      entry.writeEntry<IMetadata::Memory>(MTK_3A_ISP_TNR_TCY_CURVE,
                                          tnrTcyCurve);
    });
  }

  // APP Meta
  int32_t GtmCurrGain = 0;
  m_pHalisp->sendIspCtrl(isphal::v1_0::kISPCtrl_HalIsp_GetLCEGain,
                         reinterpret_cast<intptr_t>(&GtmCurrGain),
                         sizeof(GtmCurrGain), 0, 0);

  MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                    "[%s][R:0x%llx/%d][senIdx:%d][uId:0x%llx] GtmCurrGain(%d)",
                    __FUNCTION__, cam_info.u8Id,
                    static_cast<int32_t>(cam_info.u8Id), m_i4SensorIdx,
                    m_user_id, GtmCurrGain);

  if (resultMeta->appMeta) {
    resultMeta->appMeta->burstWrite([&](IMetadata::BurstEntry& entry) {
      entry.writeEntry<int32_t>(MTK_3A_FEATURE_ADRC_GAIN_VALUE,
                                GtmCurrGain);
    });
  }
}

void mtk::ispcf::HalISPAdapterImpBase::updatePipelineMetadata(
    const isphal::v1_0::IspPerframeControl& cam_info,
    const mtk_halisp_metaset& control_from_camsys) {
  IMetadata* hal_meta = const_cast<IMetadata*>(control_from_camsys.halMeta);
  NSCam::IMetadata::Memory meta_cam_info;
  uint32_t ctrlSize = sizeof(mtk::isphal::v1_0::IspPerframeControl);
  meta_cam_info.resize(ctrlSize);
  if (hal_meta) {
    if (meta_cam_info.editArray())
      ::memcpy(meta_cam_info.editArray(), &cam_info, ctrlSize);
    hal_meta->burstWrite([&](IMetadata::BurstEntry& entry) {
      entry.writeEntry<IMetadata::Memory>(MTK_PROCESSOR_CAMINFO, meta_cam_info);
    });
  }
}

void mtk::ispcf::HalISPAdapterImpBase::releaseImgsysMemory(
    isphal::v1_0::TuningParamDip& tuning_param_p2) {
  // free backup caminfo 3a memory
  if (tuning_param_p2.is_backup_caminfo_3a && tuning_param_p2.cam_info_3a)
    free(const_cast<mtk::isphal::v1_0::IspReadOnlyControl*>(
      tuning_param_p2.cam_info_3a));
}

int mtk::ispcf::HalISPAdapterImpBase::batchImgSysMetaTuning(
    const mtk_halisp_metaset& control_from_camsys,
    std::vector<mtk_imgsys_halisp_config>& tuning_config_set,
    mtk_halisp_metaset* resultMeta,
    std::shared_ptr<isphal::P2ISPFrameMetadataInfo> /* meta_info */ ) {
  bool _ret = true;

  uint32_t batch_size = tuning_config_set.size();

  uint32_t disable_batch =
      mtk::isphal::GET_PROP("vendor.isphal.imgsys.batch.disable", 0);

  uint32_t batch_index = 0;

  if (disable_batch) {
    for (; batch_index < batch_size; batch_index++) {
      _ret |= getImgSysMetaTuning(
          control_from_camsys, tuning_config_set[batch_index].control_imgsys,
          tuning_config_set[batch_index].tuning_control,
          tuning_config_set[batch_index].tuning_statistics,
          tuning_config_set[batch_index].tuning_data, resultMeta);
    }

    return _ret;
  }

  // share buffer to metadata
  IMetadata::Memory caminfoRoMeta;
  IMetadata::Memory shadingRoMeta;
  IMetadata::Memory tsfsoRoMeta;
  IMetadata::Memory cacRoMeta;
  IMetadata::Memory moduleRoMeta;

  isphal::v1_0::TuningParamDip tuning_param_p2 = {};
  isphal::v1_0::ReturnParamDip result_p2 = {};

  tuning_param_p2.is_batch = true;

  for (batch_index = 0; batch_index < batch_size; batch_index++) {
    tuning_param_p2.tuning_stat.push_back(
        &tuning_config_set[batch_index].tuning_statistics);
    result_p2.tuning_data.push_back(
        &tuning_config_set[batch_index].tuning_data);

    // alloc imgsys input for multi-layer
    tuning_param_p2.imgsys_info.emplace_back();
    mtk::isphal::v1_0::IspImgSysControl& imgsys_info =
        tuning_param_p2.imgsys_info.back();
    imgsys_info.mock_imgsys =
        tuning_config_set[batch_index].tuning_control.mock ||
        (imgsys_mock_en != 0);
  }  // end of batch

  // setup metadata part
  bool parse_ret = true;
  int32_t camsysFrmId = -1;

  // At least one command to parse
  parse_ret &= parsePipelineMetadata(
      caminfoRoMeta, shadingRoMeta, tsfsoRoMeta, cacRoMeta,
      moduleRoMeta, control_from_camsys,
      isActionCapture(tuning_config_set[0].tuning_control.action),
      tuning_param_p2, camsysFrmId);

  for (batch_index = 0; batch_index < batch_size; batch_index++) {
    // pre-processing for plugin
    std::vector<std::pair<
        std::string,
        std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>>
        buf_list_in;

    bool plugin_ret1 = m_pPluginNotifier->doAllImgSysPreproc(
        control_from_camsys, tuning_config_set[batch_index].control_imgsys,
        tuning_config_set[batch_index].tuning_control,
        tuning_config_set[batch_index].tuning_statistics,
        *result_p2.tuning_data[batch_index], buf_list_in);

    if (plugin_ret1) {
      MTKISPHAL_LOGD("There are some plugin available for pre-processing");

      for (auto& plugin : buf_list_in) {
        for (auto& el : plugin.second) {
          uint32_t* p_buf = reinterpret_cast<uint32_t*>(el.second.getVa());

          if (p_buf != NULL) {
            MTKISPHAL_LOGD(
                "feature %s, "
                "type %d, pBuf %p"
                "input buffer[0] %d",
                plugin.first.c_str(), el.first, p_buf, p_buf[0]);
            // special bit setting for AINR or customer's flow
            if (el.first == kISPPLUGIN_BIT_INFO) {
              auto bit_info =
                  reinterpret_cast<mtk::isphal::v1_0::SpecialBitInfo*>(p_buf);
              tuning_param_p2.bit_info = *bit_info;
            }
          } else {
            MTKISPHAL_LOGD(
                "feature %s, "
                "type %d, pBuf %p",
                plugin.first.c_str(), el.first, p_buf);
          }
        }
      }
    }  // end of debug plugin

    dump_tuning_statistics(tuning_param_p2.cam_info.rMapping_Info.eFeature,
                           tuning_config_set[batch_index].tuning_control.stage,
                           tuning_config_set[batch_index].tuning_statistics);
    parse_ret &=
        parseImgSysMetadata(tuning_config_set[batch_index].control_imgsys,
                            tuning_param_p2.imgsys_info[batch_index]);

    // setup struct part
    parse_ret &=
        parseImgSysBriefPart(tuning_config_set[batch_index].tuning_control,
                             *result_p2.tuning_data[batch_index],
                             tuning_param_p2.imgsys_info[batch_index]);

    // mix camsys meta and imgsys meta together
    parse_ret &= mixMetadataParseResult(
        isActionCapture(tuning_config_set[batch_index].tuning_control.action),
        tuning_param_p2.is_need_exif, tuning_param_p2.camsys_history,
        tuning_param_p2.cam_info, tuning_param_p2.imgsys_info[batch_index]);
  }  // end of input setup for both plugin and meta

  if (m_i4LogEn & HALISP_LOG_SET_P2)
    printImgsysParseResult(
        isActionCapture(tuning_config_set[0].tuning_control.action),
        tuning_param_p2.is_need_exif, tuning_param_p2.camsys_history,
        tuning_param_p2.cam_info, tuning_param_p2.imgsys_info,
        tuning_param_p2.pModulesCtrl, camsysFrmId);

  NSCam::IMetadata rexifMeta;
  NSCam::IMetadata::Memory rpdbgIsp, p3ADbg;

  setupImgsysExifRequire(control_from_camsys, tuning_param_p2, result_p2,
                         resultMeta, rexifMeta, rpdbgIsp, p3ADbg);

  if (parse_ret ||
      (gMultitonBackupCaminfo[m_i4SensorIdx].valid == true)) {
    _ret = (m_pHalisp->getImgSysMetaTuning(&tuning_param_p2, &result_p2) == 0)
               ? true
               : false;

  } else {
    MTKISPHAL_LOGE("[%s] NG (no caminfo)", __FUNCTION__);
    _ret = false;
  }  // end of caminfo null check

  for (batch_index = 0; batch_index < batch_size; batch_index++) {
    // post-processing for plugin
    bool plugin_ret2 = m_pPluginNotifier->doAllImgSysPostProc(
        control_from_camsys, tuning_config_set[batch_index].control_imgsys,
        tuning_config_set[batch_index].tuning_control,
        tuning_config_set[batch_index].tuning_statistics,
        *result_p2.tuning_data[0], result_p2.exif);

    if (plugin_ret2) {
      MTKISPHAL_LOGD("There are some plugin available for post-processing");
    }
  }

  for (batch_index = 0; batch_index < batch_size; batch_index++) {
    int32_t odt_ret = 0;
    odt_ret = OdtMetaBuffer(
        (uint32_t)eModule::kMETA_P2,
        static_cast<uint32_t>(tuning_param_p2.cam_info.u8Id),
        tuning_param_p2.imgsys_info[batch_index].rMapping_Info.eStage,
        tuning_param_p2.cam_info.multi_frame_bss_index,
        tuning_param_p2.imgsys_info[batch_index].rNdd_info,
        reinterpret_cast<void*>(
            result_p2.tuning_data[batch_index]->p2_meta_buffer.getVa()),
        result_p2.meta_size);

    int32_t ndd_ret = 0;
    ndd_ret = dumpISPNDD(
        (uint32_t)eModule::kMETA_P2,
        tuning_param_p2.imgsys_info[batch_index].rNdd_info,
        reinterpret_cast<void*>(
            result_p2.tuning_data[batch_index]->p2_meta_buffer.getVa()),
        result_p2.meta_size);

    // debug info
    int32_t ndd_isp_info_ret = -2;
    if (result_p2.exif.valid) {
      // dump isp info
      ndd_isp_info_ret =
          dumpISPInfo(tuning_param_p2.imgsys_info[batch_index].rNdd_info,
                      tuning_param_p2.exif_3a, result_p2.exif);
    }

    MTKISPHAL_LOGD_IF((odt_ret == 0 || ndd_ret == 0 || ndd_isp_info_ret == 0),
                      "ODT(%d), NDD(%d, %d) is active", odt_ret, ndd_ret,
                      ndd_isp_info_ret);
  }

  if (ionBufferFlush(result_p2) == false)
    _ret = false;

  if (resultMeta) {
    updateImgsysExif2Metadata(tuning_param_p2, result_p2, rexifMeta, rpdbgIsp,
                              resultMeta);

    updateCamInfo2Metadata(tuning_param_p2.cam_info, resultMeta);

    updateResult2Metadata(result_p2.tone_map_curve, rexifMeta, resultMeta);
  } else {
    MTKISPHAL_LOGD("There is no resultMeta from MW.");
  }

  updatePipelineMetadata(tuning_param_p2.cam_info, control_from_camsys);

  releaseImgsysMemory(tuning_param_p2);

  if (_ret) {
    return tuning_param_p2.cam_info.summary_ret_err;
  } else {
    return _ret;
  }
}

bool mtk::ispcf::HalISPAdapterImpBase::getCurrResult(
    uint64_t u8FrmId,
    isphal::v1_0::ReturnParamP1* result_p1,
    bool need_exif) {
  if (nullptr == result_p1) {
    MTKISPHAL_LOGE("result_p1 is null");
    return false;
  }

  std::lock_guard<std::mutex> lock(m_qMutex);

  // remove latest dup
  int cnt = 0;
  bool found = false;

  for (auto &iter : m_isp_info_que) {
    if (iter.first == u8FrmId) {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                        "[%s] dup frmId(%llu) is found, delete it",
                        __FUNCTION__, u8FrmId);
      found = true;
      break;
    }

    cnt++;
  }

  if (found) {
    m_isp_info_que.erase(m_isp_info_que.begin() + cnt);
  } else {
    // update isp info to queue
    if (m_isp_info_que.size() == Q_CAM_INFO_SIZE) {
      m_isp_info_que.pop_front();
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                        "[%s] isp_que_info is full, delete one item",
                        __FUNCTION__);
    }
  }

  m_isp_info_que.emplace_back();
  m_isp_info_que.back().first = u8FrmId;

  ISP_QUE_INFO& isp_info = m_isp_info_que.back().second;

  // update caminfo to queue
  isp_info.cam_info = m_P1CamInfo;
  isp_info.cam_info_3a = m_P1CamInfo_3a;

  // update ccm to queue
  if (m_u1ColorCorrectMode != MTK_COLOR_CORRECTION_MODE_TRANSFORM_MATRIX &&
      result_p1 != NULL) {
    memcpy(isp_info.color_correction_transform.mat,
           m_P1CamInfo.color_correction_transform.mat,
           sizeof(mtk::isphal::v1_0::ColorCorrectionTransform));
    isp_info.ccm_valid = true;
  }

  if (m_P1CamInfo.is_switch_sensormode) {
    m_P1CamInfo.is_switch_sensormode = false;
  }

  // backup cam_info
  {
    std::lock_guard<std::mutex> lock(g_backup_caminfo_lock);
    backup_caminfo_t& backup_caminfo = gMultitonBackupCaminfo[m_i4SensorIdx];
    // Backup caminfo
    memcpy(&backup_caminfo.caminfo, &m_P1CamInfo,
             sizeof(mtk::isphal::v1_0::IspPerframeControl));
    memcpy(&backup_caminfo.caminfo_3a, &m_P1CamInfo_3a,
             sizeof(mtk::isphal::v1_0::IspReadOnlyControl));

    backup_caminfo.valid = true;

    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                      "[%s] Backup caminfo,copied(%d)/mode(%d)", __FUNCTION__,
                      backup_caminfo.valid,
                      backup_caminfo.caminfo.rMapping_Info.eSensorMode);
  }

  if (need_exif && result_p1->exif.valid) {
    memcpy(&(isp_info.exif), &(result_p1->exif),
           sizeof(mtk::isphal::v1_0::ExifInfo));
    isp_info.exif.valid = true;
  } else {
    isp_info.exif.valid = false;
  }

  // NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM;
  int imgi_port_num = 0;

  // debug for imgo sel
  int imgi_sel = mtk::isphal::FORCE_GET_PROP("vendor.debug.vpuo.port.sel", -1);

  // push back fake imgo sel for debug
  if (imgi_sel != -1 &&
    result_p1->tuning_data->raw_in_from_vpu_select_info != NULL) {
    *result_p1->tuning_data->raw_in_from_vpu_select_info = imgi_sel;
  }

  // keep select result to isp queue
  if (result_p1->tuning_data->raw_in_from_vpu_select_info != NULL &&
      *result_p1->tuning_data->raw_in_from_vpu_select_info != 0) {
    isp_info.port_sel.push_back(
      std::make_tuple(imgi_port_num,
        *result_p1->tuning_data->raw_in_from_vpu_select_info,
        kISP_PORT_SEL_TYPE_IN));

    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                "raw_in select is %d",
                *result_p1->tuning_data->raw_in_from_vpu_select_info);
  }

  int imgo_port_num = NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM;

  // debug for imgo sel
  int imgo_sel = mtk::isphal::FORCE_GET_PROP("vendor.debug.imgo.port.sel", -1);

  // push back fake imgo sel for debug
  if (imgo_sel != -1 && result_p1->tuning_data->raw_out_select_info != NULL) {
    *result_p1->tuning_data->raw_out_select_info = imgo_sel;
  }

  // keep select result to isp queue
  if (result_p1->tuning_data->raw_out_select_info != NULL &&
      *result_p1->tuning_data->raw_out_select_info != 0) {
    isp_info.port_sel.push_back(
      std::make_tuple(imgo_port_num,
        *result_p1->tuning_data->raw_out_select_info, kISP_PORT_SEL_TYPE_OUT));

    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                "raw_out select is %d",
                *result_p1->tuning_data->raw_out_select_info);

    if (*result_p1->tuning_data->raw_out_select_info ==
        static_cast<uint32_t>(
            NSCam::camsys::pipemgr::isp7::
                MainStreamPathControl::FULLY_PROCESSED))
      isp_info.is_imgo_full_processed = true;
    else
      isp_info.is_imgo_full_processed = false;
  }

  MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                "push back id(%#lx) FrameNo(%u) to queue, "
                "MTK_3A_ISP_FULL_PROCESS_RAW(%d),"
                "imgi_debug_sel(%d), imgo_debug_sel(%d)",
                u8FrmId, static_cast<uint32_t>(u8FrmId),
                isp_info.is_imgo_full_processed, imgi_sel, imgo_sel);

  return true;
}

inline static mtk::hal3a::mtk_3a_area _transformArea(
    const MUINT32 i4SensorIdx,
    const MINT32 i4SensorMode,
    const mtk::hal3a::mtk_3a_area& area) {
  if (area.left == 0 && area.top == 0 && area.right == 0 && area.bottom == 0) {
    return area;
  }

  mtk::hal3a::mtk_3a_area rOut;
  MSize size(area.right - area.left, area.bottom - area.top);
  MPoint point(area.left, area.top);
  MRect input(point, size);
  MRect output;

  NSCamHW::HwTransHelper helper(i4SensorIdx);
  NSCamHW::HwMatrix mat;
  if (!helper.getMatrixFromActive(i4SensorMode, mat))
    MTKISPHAL_LOGE("Get hw matrix failed");
  mat.transform(input, output);

  rOut.left = output.p.x;
  rOut.right = output.p.x + output.s.w;
  rOut.top = output.p.y;
  rOut.bottom = output.p.y + output.s.h;
  rOut.weight = area.weight;

  return rOut;
}

bool mtk::ispcf::HalISPAdapterImpBase::setFDInfo(void* prFaces, bool FdEN) {
  m_FD_enable = FdEN;
  memcpy(&m_FD_info, prFaces, sizeof(m_FD_info));
  if (m_i4LogEn & HALISP_LOG_SET_FD) {
    MTKISPHAL_LOGD("m_FD_enable(%d)", m_FD_enable);
    MtkCameraFaceMetadata* pFaces =
        reinterpret_cast<MtkCameraFaceMetadata*>(prFaces);
    MTKISPHAL_LOGD("faceMagicNo(%d), faceNum(%d)",
                    pFaces->magicNo, pFaces->number_of_faces);
    for (int i = 0; i < pFaces->number_of_faces; i++) {
      MTKISPHAL_LOGD("After _transformArea x0(%d), y0(%d), x1(%d), y1(%d)",
                     pFaces->faces[i].rect[0], pFaces->faces[i].rect[1],
                     pFaces->faces[i].rect[2], pFaces->faces[i].rect[3]);
    }
  }
  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::queryISPBufferInfo(
    mtk_isp_buf_info* bufferInfo, isphal::size imgSize) {
  return m_pHalisp->queryISPBufferInfo(bufferInfo);
}

int mtk::ispcf::HalISPAdapterImpBase::sendIspCtrl(kISPCtrl_T eISPCtrl,
                                                  intptr_t iArg1,
                                                  uint32_t sizeArg1,
                                                  intptr_t iArg2,
                                                  uint32_t sizeArg2) {
  switch (eISPCtrl) {
    // ----------------------------------ISP----------------------------------
    case kISPCtrl_GetOBOffset:
      memcpy(reinterpret_cast<int32_t*>(iArg1), &(m_P1CamInfo.obc_ofst),
             sizeof(m_P1CamInfo.obc_ofst));
      break;
    case kISPCtrl_SetOperMode:
      if (*reinterpret_cast<EOperMode_T*>(iArg1) != EOperMode_Meta)
        m_P1CamInfo.oper_mode = *reinterpret_cast<EOperMode_T*>(iArg1);
      break;
    case kISPCtrl_GetOperMode:
      *reinterpret_cast<EOperMode_T*>(iArg1) = m_P1CamInfo.oper_mode;
      break;
    case kISPCtrl_GetP2TuningInfo:
      m_pHalisp->sendIspCtrl(isphal::v1_0::kISPCtrl_HalIsp_GetP2TuningInfo,
                             iArg1, sizeArg1, iArg2, sizeArg2);
      break;
    case kISPCtrl_GetLCEGain:
      m_pHalisp->sendIspCtrl(isphal::v1_0::kISPCtrl_HalIsp_GetLCEGain, iArg1,
                             sizeArg1, iArg2, sizeArg2);
      break;
    case kISPCtrl_GetAINRParam:
      m_pHalisp->sendIspCtrl(isphal::v1_0::kISPCtrl_HalIsp_GetAINRParam, iArg1,
                             sizeArg1, iArg2, sizeArg2);
      break;
    case kISPCtrl_SetFdSource:
      m_P1CamInfo.rFdInfo.FD_source = *reinterpret_cast<uint32_t*>(iArg1);
      break;
    case kISPCtrl_GetMsfTuning_With_Luma:
      m_pHalisp->sendIspCtrl(
          isphal::v1_0::kISPCtrl_HalIsp_GetMsfTuning_With_Luma, iArg1, sizeArg1,
          iArg2, sizeArg2);
      break;
    case kISPCtrl_GetMaxRrzRatio:
      m_pHalisp->sendIspCtrl(isphal::v1_0::kISPCtrl_HalIsp_GetMaxRrzRatio,
                             iArg1, sizeArg1, iArg2, sizeArg2);
      break;
    case kISPCtrl_GetHDRISO:
      *reinterpret_cast<uint32_t*>(iArg1) =
          m_P1CamInfo.isp_iso_info[isphal::v1_0::kAfterFUS].isp_iso_value;
      break;
    default:

      MTKISPHAL_LOGD("[%s] Unsupport Command(%d)", __FUNCTION__, eISPCtrl);
      return -ENOTSUP;
  }
  return 0;
}

bool mtk::ispcf::HalISPAdapterImpBase::mergeExif(
    void* exif_data,
    IMetadata::Memory& pISPDbg_from_3A) {
  bool ret = false;

  if (pISPDbg_from_3A.size() >= sizeof(AAA_DEBUG_INFO2_T)) {
    AAA_DEBUG_INFO2_T& rDbgIspInfo_from_3A =
        *reinterpret_cast<AAA_DEBUG_INFO2_T*>(pISPDbg_from_3A.editArray());
    AAA_DEBUG_INFO2_T& rDbgIspInfo_from_ISP =
        *reinterpret_cast<AAA_DEBUG_INFO2_T*>(exif_data);
    memcpy(&(rDbgIspInfo_from_3A.rISPDebugInfo),
           &(rDbgIspInfo_from_ISP.rISPDebugInfo),
           sizeof(NSIspExifDebug::IspExifDebugInfo_T));
    ret = true;
  } else {
    MTKISPHAL_LOGE("[%s] exif size mismatch (%lu)", __FUNCTION__,
                   pISPDbg_from_3A.size());
  }

  return ret;
}

bool mtk::ispcf::HalISPAdapterImpBase::queryToneMapCurve(
    const mtk_halisp_metaset& control,
    isphal::v1_0::IspPerframeControl& cam_info) {
  IMetadata::IEntry entryRed = control.appMeta->entryFor(MTK_TONEMAP_CURVE_RED);
  if (entryRed.tag() != IMetadata::IEntry::BAD_TAG) {
    if (entryRed.count() <= isphal::v1_0::ISP_TONE_MAP_CURVE_SIZE * 2) {
      int32_t i4Cnt = entryRed.count() / 2;
      const MFLOAT* pCurve = (const MFLOAT*)entryRed.data();
      if (nullptr != pCurve) {
        cam_info.tone_map_curve.red_Cnt = i4Cnt;
        for (int32_t i = 0; i < i4Cnt; i++) {
          cam_info.tone_map_curve.red_X[i] = *pCurve++;
          cam_info.tone_map_curve.red_Y[i] = *pCurve++;
        }
      } else {
        cam_info.tone_map_curve.red_Cnt = 0;
        MTKISPHAL_LOGE("entryRed.data() is null");
      }
    } else {
      MTKISPHAL_LOGE("[Red] unsupport tonemap curve format");
    }
  }

  IMetadata::IEntry entryGreen =
      control.appMeta->entryFor(MTK_TONEMAP_CURVE_GREEN);
  if (entryGreen.tag() != IMetadata::IEntry::BAD_TAG) {
    if (entryGreen.count() <= isphal::v1_0::ISP_TONE_MAP_CURVE_SIZE * 2) {
      int32_t i4Cnt = entryGreen.count() / 2;
      const MFLOAT* pCurve = (const MFLOAT*)entryGreen.data();
      if (nullptr != pCurve) {
        cam_info.tone_map_curve.green_Cnt = i4Cnt;
        for (int32_t i = 0; i < i4Cnt; i++) {
          cam_info.tone_map_curve.green_X[i] = *pCurve++;
          cam_info.tone_map_curve.green_Y[i] = *pCurve++;
        }
      } else {
        cam_info.tone_map_curve.green_Cnt = 0;
        MTKISPHAL_LOGE("entryGreen.data() is null");
      }
    } else {
      MTKISPHAL_LOGE("[Green] unsupport tonemap curve format");
    }
  }

  IMetadata::IEntry entryBlue =
      control.appMeta->entryFor(MTK_TONEMAP_CURVE_BLUE);
  if (entryBlue.tag() != IMetadata::IEntry::BAD_TAG) {
    if (entryBlue.count() <= isphal::v1_0::ISP_TONE_MAP_CURVE_SIZE * 2) {
      int32_t i4Cnt = entryBlue.count() / 2;
      const MFLOAT* pCurve = (const MFLOAT*)entryBlue.data();
      if (nullptr != pCurve) {
        cam_info.tone_map_curve.blue_Cnt = i4Cnt;
        for (int32_t i = 0; i < i4Cnt; i++) {
          cam_info.tone_map_curve.blue_X[i] = *pCurve++;
          cam_info.tone_map_curve.blue_Y[i] = *pCurve++;
        }
      } else {
        cam_info.tone_map_curve.blue_Cnt = 0;
        MTKISPHAL_LOGE("entryGreen.data() is null");
      }
    } else {
      MTKISPHAL_LOGE("[Blue] unsupport tonemap curve format");
    }
  }

  MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SETPARAM_P2,
                    "[%s] MTK_TONEMAP_MODE(%d), MagicNum(0x%llx) FrameNo(%u) "
                    "Rsize(%d) Gsize(%d) Bsize(%d)",
                    __FUNCTION__, cam_info.tone_map_mode, cam_info.u8Id,
                    static_cast<uint32_t>(cam_info.u8Id), entryRed.count(),
                    entryGreen.count(), entryBlue.count());

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::queryGyroMVInfo(
    isphal::v1_0::IspPerframeControl& cam_info) {
  bool ret = false, malloc_ret = true;
  if (mpGyroMVProvider) {
    if (m_gro_result.mv == NULL) {
      mpGyroMVProvider->queryGyroMVInfo(m_gro_result.mvSize,
                                        m_gro_result.gyroNumSize);
      MTKISPHAL_LOGD("[%s]  mvSize, gyroNumSize (%d,%d)...",
        __FUNCTION__, m_gro_result.mvSize, m_gro_result.gyroNumSize);

      if (m_gro_result.mvSize > 0) {
        void* mallocByMvSize = malloc(m_gro_result.mvSize);
        if (!mallocByMvSize) {
          MTKISPHAL_LOGE("Malloc fail: mallocByMvSize(%p)", mallocByMvSize);
          malloc_ret = false;
        } else {
          m_gro_result.mv = reinterpret_cast<MUINT8*>(mallocByMvSize);
        }
        void* mallocByGyroSize = malloc(m_gro_result.gyroNumSize);
        if (!mallocByGyroSize) {
          MTKISPHAL_LOGE("Malloc fail: mallocByGyroSize(%p)", mallocByGyroSize);
          malloc_ret = false;
        } else {
          m_gro_result.valid_gyro_num =
            reinterpret_cast<MUINT8*>(mallocByGyroSize);
        }
      }
    }
    ret = mpGyroMVProvider->getLatestGyroMV(m_i4SensorIdx, m_gro_result);
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_GET_P1,
      "m_gro_result: mv(%p), mvWidth(%d), mvHeight(%d)...",
      m_gro_result.mv, m_gro_result.mvWidth, m_gro_result.mvHeight);
  } else {
    MTKISPHAL_LOGD("mpGyroMVProvider not init yet, create instance fail");
  }

  if (ret && malloc_ret) {
    // setup p1 tuning buffer
    void* addr = static_cast<void*>(m_gro_result.mv);
    cam_info.mvWidth = m_gro_result.mvWidth;
    cam_info.mvHeight = m_gro_result.mvHeight;
    mtk::isphal::Buffer tmpBuf(
      (intptr_t)addr, 0, 0, m_gro_result.mvSize);
    cam_info.sensor_gyro_status = tmpBuf;
    cam_info.isGyroMvValid = true;
  } else {
    cam_info.isGyroMvValid = false;
    MTKISPHAL_LOGD("getLatestGyroMV(%d) or malloc(%d) fail, isGyroMvValid(%d)",
       ret, malloc_ret, cam_info.isGyroMvValid);
  }
  return ret;
}

int32_t mtk::ispcf::HalISPAdapterImpBase::OdtMetaBuffer(
    uint32_t u4dump_module,
    uint32_t request_id,
    uint32_t eStage,
    int32_t frame_index,
    struct isphal::v1_0::NddInfo& ndd_info,
    void* p_meta_buffer,
    uint64_t size) {
  int32_t ret = -1;

  std::shared_ptr<IOdtUtils> odt = IOdtUtils::getInstance(m_i4SensorIdx);

  if (odt && odt->is_enable()) {
    NSCam::TuningUtils::eModule e_dump_module =
        (NSCam::TuningUtils::eModule)u4dump_module;

    int32_t stage = 0;
    int32_t layer = ndd_info.ndd_data.layer;
    uint32_t action = ndd_info.ndd_data.action;

    switch (e_dump_module) {
      case eModule::kMETA_P1:
        stage = EStage_P1;
        break;
      case eModule::kMETA_P2:
        stage = eStage;
        break;
      default:
        break;
    }

    mtk_tuning_cfg_info fileCfg;

    // is streaming
    if (ndd_info.ndd_category == eCategory::kSTREAMING) {
      fileCfg =
          odt->get_cfg_info(request_id, e_dump_module, stage, layer, action);
    } else {
      // TBD for index id
      fileCfg =
          odt->get_cfg_info(e_dump_module, stage, frame_index, layer, action);
    }

    if (fileCfg.error == MtkTuningError::kOK) {
      const char* outName2 = fileCfg.file_path.c_str();
      FILE* pFile2;

      pFile2 = fopen(outName2, "r");
      if (pFile2 != NULL) {
        if (fread(static_cast<void*>(p_meta_buffer), sizeof(uint8_t), size,
                  pFile2) != size) {
          MTKISPHAL_LOGE("[%s] fread fail", __FUNCTION__);
        } else {
          ret = 0;
        }
        if (fclose(pFile2) < 0) {
          MTKISPHAL_LOGE("fclose return negative result.");
        }
      } else {
        MTKISPHAL_LOGE("[%s] can not fopen %s for ODT (read)", __FUNCTION__,
                       outName2);
      }
    } else {
      ret = fileCfg.error;
    }
  }

  return ret;
}

int32_t mtk::ispcf::HalISPAdapterImpBase::dumpISPNDD(
    uint32_t u4dump_module,
    struct isphal::v1_0::NddInfo& ndd_info,
    void* p_meta_buffer,
    uint64_t size) {
  int32_t ret = -1;

  INdd* ndd = INdd::getInstance();

  if (ndd && ndd->is_enable_ndd()) {
    // get common info
    NSCam::TuningUtils::eModule e_dump_module =
        (NSCam::TuningUtils::eModule)u4dump_module;

    switch (e_dump_module) {
      case eModule::kMETA_P1:
        ndd_info.ndd_data.stage = EStage_P1;
        break;
      case eModule::kMETA_P2:
      default:
        break;
    }

    // dump meta buffer
    ndd->submit_request(ndd_info.ndd_category, e_dump_module, ndd_info.ndd_data,
                        p_meta_buffer, size);

    ret = 0;
  }

  return ret;
}

int32_t mtk::ispcf::HalISPAdapterImpBase::dumpISPInfo(
    struct isphal::v1_0::NddInfo& ndd_info,
    isphal::v1_0::ExifInfo3A& exif_3a,
    isphal::v1_0::ExifInfoP2& exif_isp) {
  int32_t ret = -1;

  INdd* ndd = INdd::getInstance();

  if (ndd && ndd->is_enable_ndd()) {
    std::vector<MUINT8> info;

    // package 3A/ISP debug info into .ispinfo format
    {
      info.resize(6 + exif_3a.size + 4 + exif_isp.size);
      // 3A
      MUINT8* AAAInfo = info.data();
      AAAInfo[0] = 0;
      AAAInfo[1] = 0;
      AAAInfo[2] = 0xFF;
      AAAInfo[3] = 0xE6;
      AAAInfo[4] = ((exif_3a.size + 2) >> 8);
      AAAInfo[5] = ((exif_3a.size + 2) & 0xFF);
      memcpy(&(AAAInfo[6]), exif_3a.data, exif_3a.size);
      // ISP
      MUINT8* ISPInfo = info.data() + 6 + exif_3a.size;
      ISPInfo[0] = 0xFF;
      ISPInfo[1] = 0xE7;
      ISPInfo[2] = ((exif_isp.size + 2) >> 8);
      ISPInfo[3] = ((exif_isp.size + 2) & 0xFF);
      memcpy(&(ISPInfo[4]), exif_isp.data, exif_isp.size);
    }

    NSCam::TuningUtils::eModule e_dump_module = eModule::kISPINFO;

    ndd->submit_request(ndd_info.ndd_category, e_dump_module, ndd_info.ndd_data,
                        info.data(), info.size());

    ret = 0;
  }

  return ret;
}
