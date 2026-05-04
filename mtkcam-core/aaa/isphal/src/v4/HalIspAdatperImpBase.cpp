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
#include <mtkcam-interfaces/thirdparty/mtk/mtk_streaming_feature_type.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <peripheralcontroller/include/IPeripheralController.h>

// For NodeID
#include <mtkcam-interfaces/hw/camsys/P1_dma.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>

#include <mtkcam-interfaces/isphal/IDngInfo.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>

// FD Transformation
#include <mtkcam-core/feature/FaceDetection/fd_warp_convert.h>

// For trace
#include <mtkcam-interfaces/utils/std/Trace.h>

// metadata helper
#include <metadata_helper/MetadataHelper.h>
#include <public/aaa_hal_common.h>

// debug header
#include <dbg_aaa_param.h>
// #include <debug_exif/dbg_id_param.h>  // for DEBUG_XXX_KEY_ID
#include <private/aaa_utils.h>

// v4l2 header
#include <HalIspAdapterImpBase.h>
#include <Log_util.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

using NSCam::IMetadataProvider;
using NSCam::camsys::pipemgr::isp7::NodeId;
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::eSensorExp;
using NSCam::TuningUtils::eSensorId;
using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::IOdtUtils;
using NSCam::TuningUtils::mtk_tuning_cfg_info;
using NSCam::TuningUtils::MtkTuningError;
using NSCam::TuningUtils::NddCommon;
using NSCam::TuningUtils::NddData;
using PerFrameControlDescriptor =
    mtk::isphal::PreAllocDescriptor<mtk::isphal::v1_0::IspPerframeControl>;
using PerStageControlDescriptor =
    mtk::isphal::PreAllocDescriptor<mtk::isphal::v1_0::IspImgSysControl>;

// Sandbox IPC
// #include <HalIspIPCClient.h>
#include <imgsys/mtk_img_metabuf.h>

// face header
#include <faces.h>

#define ABS(a) ((a) > 0 ? (a) : -(a))

// std c++
#include <algorithm>      // std max
#include <memory>         // std make_unique
#include <mutex>          // std mutex
#include <new>            // std bad_alloc
#include <string>         // std string
#include <tuple>          // std tuple
#include <unordered_map>  // std unordered_map
#include <utility>        // std pair
#include <vector>         // std vector

#include "mtkcam-interfaces/utils/std/StlUtils.h"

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

#ifndef ISPHAL_SPEED_UP_LAUNCH
static std::unordered_map<instance_key, instance_struct, my_hash>
    gMultitonHalIspImp;
#else
static std::unordered_map<instance_key, instance_struct>,
    my_hash > gMultitonHalIspImp;
#endif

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

#ifndef ISPHAL_SPEED_UP_LAUNCH
    HalIspInstance = singleton->instance.lock();
#else
    HalIspInstance = singleton->instance;
#endif

    if (HalIspInstance.get() == nullptr) {
      HalIspInstance = std::shared_ptr<mtk::ispcf::HalISPAdapterImpBase>(
          new mtk::ispcf::HalISPAdapterImpBase(
          (int32_t const)sensor_idx, userId));
      {
        std::lock_guard<std::mutex> lock(g_multiton_lock);

        gMultitonHalIspImp[std::make_pair(sensor_idx, userId)].instance =
            HalIspInstance;
      }

      HAL_LLD0("allocate instance for idx %lu, user id %lu, addr (%p)",
               sensor_idx, userId, HalIspInstance.get());
    } else {
      HAL_LLD0("get idx %lu, user id %lu, addr (%p)", sensor_idx, userId,
               HalIspInstance.get());
    }
  }

  return HalIspInstance;
}

mtk::ispcf::HalISPAdapterImpBase::HalISPAdapterImpBase(MINT32 const i4SensorIdx,
                                                       uint64_t userId)
    : m_i4LogEn(HALISP_LOG_DEFAULT),
      m_i4DbCheckLogEn(0),
      m_Lock(),
      m_rResultMtx(),
      m_sensor_index(i4SensorIdx),
      m_i4SensorDev(0),
      m_i4SensorId(0),
      m_user_id(userId),
      m_i4SubsampleCount(1),
      m_u1ColorCorrectMode(MTK_COLOR_CORRECTION_MODE_FAST),
      m_i4TestSensorPatternMode(MTK_SENSOR_TEST_PATTERN_MODE_OFF),
      m_bIsCapEnd(0),
      m_FD_enable(false),
      m_P1CamInfo(),
      m_fgRgbwMode(false),
      m_bufferInfo{},
      m_result_p1{},
      m_ndd(INdd::getInstance()),
      m_odt(IOdtUtils::getInstance(m_sensor_index)),
      m_lsc_asst(ILscMgrAsst::CreateInstance(LOG_TAG)) {
  CAM_TRACE_NAME("HalIspAdapter_Constructor");
  HALISP_ASSERT(i4SensorIdx >= 0, "user(%lu) sensor index(%d) is illegal",
                userId, i4SensorIdx);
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
  m_sensor_index = 0;
  m_i4SensorDev = 1;

  HAL_LLSUD0("FPGA EP sensor dev %d", m_i4SensorDev);
#endif

  HAL_LLSUD0("dev %d, addr (%p) sensor id %d, prop en %d", m_i4SensorDev, this,
             m_i4SensorId, mtk::isphal::CHECK_PROP_EN());
#if IS_BUILD_USER == 0
  m_i4LogEn = mtk::isphal::FORCE_GET_PROP("vendor.debug.camera.isp.log_level",
                                          HALISP_LOG_DEFAULT);
#else
  m_i4LogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.camera.isp.log_level", 0);
#endif

  m_i4DbCheckLogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.camera.isp.db_check_log", 0);

  m_i4RecorderEnable = mtk::isphal::FORCE_GET_PROP(
      "vendor.debug.camera.scenarioRecorder.enable", 0);  // 0:disable, 1:enable

  m_i4PerframeUpdateDbgInfo =
      mtk::isphal::FORCE_GET_PROP("vendor.perframe.update.dbginfo.enable", 0);

  m_AI_3A_Enable = mtk::isphal::FORCE_GET_PROP("vendor.debug.ai3a_flow.enable",
                                               0);  // 0:disable, 1:enable

  camsys_mock_en = mtk::isphal::GET_PROP(CAMSYS_MOCK_PROP, 0);
  imgsys_mock_en = mtk::isphal::GET_PROP(IMGSYS_MOCK_PROP, 0);

  memset(&m_FD_info, 0, sizeof(m_FD_info));

  // default value
  int32_t i4MIN_SENSITIVITY = 100;

  NSCam::IMetadataProvider* pMetadataProvider =
      NSCam::NSMetadataProviderManager::valueFor(m_sensor_index);

  if (pMetadataProvider) {
    NSCam::IMetadata r_static_meta =
        pMetadataProvider->getMtkStaticCharacteristics();
    NSCam::IMetadata::IEntry SENSITIVITYEntry =
        r_static_meta.entryFor(MTK_SENSOR_INFO_SENSITIVITY_RANGE);

    if (!SENSITIVITYEntry.isEmpty()) {
      // SENSITIVITYEntry non Empty
      i4MIN_SENSITIVITY =
          SENSITIVITYEntry.itemAt(0, NSCam::Type2Type<MINT32>());
      HAL_LLSUD0("[%s] sensor (%d) Static Metadata minISO (%d)", __FUNCTION__,
                 m_sensor_index, i4MIN_SENSITIVITY);
    } else {
      HAL_LLSUE1(
          "[%s] sensor (%d) MTK_SENSOR_INFO_SENSITIVITY_RANGE"
          " isEmpty in Static Metadata!",
          __FUNCTION__, m_sensor_index);
    }
  } else {
    HAL_LLSUE1("[%s] sensor (%d) Static Metadata is NULL", __FUNCTION__,
               m_sensor_index);
  }

  isphal::v1_0::IspInitControl initCtrl;
  initCtrl.sensor_dev = m_i4SensorDev;
  initCtrl.sensor_idx = m_sensor_index;
  initCtrl.user_id = m_user_id;
  initCtrl.i4min_iso = i4MIN_SENSITIVITY;
  m_pHalisp = isphal::v1::IHalIsp::createInstance(initCtrl);

  m_pPluginNotifier = IPluginNotifier::createInstance(m_sensor_index);
  HAL_LLSUD1("Plugin construcotr done");
  m_cache_flusher = std::make_shared<NSCam::CacheFlusher>();
  mpGyroMVProvider = NSCam::Utils::GyroMVProvider::createInstance("isphal");

  // pre-alloc cache buffer
  {
    std::lock_guard<std::mutex> lock(camsys_meta_mutex);

    m_pHalisp->queryISPBufferInfo(&m_bufferInfo);

    camsys_meta_version = m_bufferInfo.camsys_meta_version;
  }

  if (userId == CAMSYS_USER_ID) {
    for (auto& iter : m_isp_info_que) {
      std::lock_guard<std::mutex> lock(iter.second.mutex_lock);
      iter.first = -1;
      iter.second.reset();
      iter.second.clear();
      iter.second.cam_info.fastResize(
          sizeof(mtk::isphal::v1_0::IspPerframeControl));
      iter.second.cam_info_3a.fastResize(
          sizeof(mtk::isphal::v1_0::IspReadOnlyControl));
      iter.second.meta_mapping_info.fastResize(
          sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));
      iter.second.meta_mapping_info_with_sys_info.fastResize(
          sizeof(NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO));
      iter.second.meta_db_sceanrio.fastResize(
          sizeof(mtk::isphal::v1_0::IspPerframeControl::scenario));
      iter.second.meta_hlr_data.fastResize(sizeof(mtk::isphal::v1_0::HLR_INFO));
      iter.second.meta_wb_data.fastResize(
          sizeof(mtk::isphal::v1_0::ISP_WB_INFO));
      iter.second.exif.data.resize(isphal::v1_0::ISP_EXIF_SIZE);
    }
    m_meta_tsf_data.fastResize(MTK_CAM_UAPI_TSFSO_SIZE);
    m_result_p1.exif.data.resize(isphal::v1_0::ISP_EXIF_SIZE);
  }

  // crop info from sensor
  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  if (pHalSensorList) {
    auto p_halsensor =
        pHalSensorList->createSensor("HalIspAdapter", m_sensor_index);
    if (p_halsensor) {
      for (uint32_t i = 0; i < SENSOR_SCENARIO_ID_MAX; i++) {
        p_halsensor->sendCommand(m_i4SensorDev,
                                 NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
                                 (intptr_t)&i, (intptr_t)&m_cropInfo[i], 0);
        HAL_LLSUD1(
            "cropinfo: w0_size(%d), scale_w(%d), x0_offset(%d), x1_offset(%d), "
            "h0_size(%d), scale_h(%d), y0_offset(%d), y1_offset(%d)",
            m_cropInfo[i].w0_size, m_cropInfo[i].scale_w,
            m_cropInfo[i].x0_offset, m_cropInfo[i].x1_offset,
            m_cropInfo[i].h0_size, m_cropInfo[i].scale_h,
            m_cropInfo[i].y0_offset, m_cropInfo[i].y1_offset);
      }
      p_halsensor->destroyInstance("HalIspAdapter");
    }
  }
}

mtk::ispcf::HalISPAdapterImpBase::~HalISPAdapterImpBase() {
  HAL_LLSUD0("destory dev %d, id %d, addr %p", m_i4SensorDev, m_i4SensorId,
             this);

  m_cache_flusher = nullptr;

  m_pHalisp = nullptr;
  if (m_gro_result.mv != NULL) {
    free(m_gro_result.mv);
    free(m_gro_result.valid_gyro_num);
    m_gro_result.mv = NULL;
  }

  mpGyroMVProvider = nullptr;

  for (auto& iter : m_isp_info_que) {
    std::lock_guard<std::mutex> lock(iter.second.mutex_lock);
    iter.first = -1;
    iter.second.reset();
    iter.second.clear();
  }
  m_meta_tsf_data.clear();
  m_result_p1.exif.data.clear();
  m_result_p1.exif_wPath.data.clear();
}

bool mtk::ispcf::HalISPAdapterImpBase::init4CamSys(const char* /* strUser */,
                                                   bool mock) {
  m_P1CamInfo.mock_camsys = mock;
  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::uninit4Camsys(
    const char* /* strUser */) {
  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::config4Camsys(
    const mtk_isp_config& rConfigInfo) {
  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_i4SubsampleCount != rConfigInfo.sub_sample_count) {
    HAL_LLSUD1("sub_sample_count(%d, %d)", m_i4SubsampleCount,
               rConfigInfo.sub_sample_count);
    m_i4SubsampleCount = rConfigInfo.sub_sample_count;

    // TBD do not call p1 driver(tuning mgr) directly
    // configTuning(rConfigInfo.i4SubsampleCount);
  }

  mtk::isphal::Size tg_size(rConfigInfo.tg_width, rConfigInfo.tg_height);
  m_P1CamInfo.rCropRzInfo.sTGout = tg_size;
  m_P1CamInfo.rReProcSizeInfo.sTGoutOrigin = tg_size;
  memset(&m_FD_info, 0, sizeof(m_FD_info));
  // set default profile
  // set default feature, stage, SensorFeatureMode, customHint
  m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eStage =
      NSIspTuning::EStage_P1;
  m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eCustomFeature =
      NSIspTuning::ECustomFeature_OFF;

  int64_t _feature = -999;
  mtk::hal3a::QUERY_ENTRY_SINGLE(rConfigInfo._halMeta,
                                 MTK_TUNING_FEATURE_STREAMING_HINT, &_feature);
  if (_feature != -999) {
    m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eFeature =
        static_cast<NSIspTuning::EFeature_T>(_feature);
  } else {
    m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eFeature =
        NSIspTuning::EFeature_Preview;
  }

  int64_t _sensor_feature = -999;
  mtk::hal3a::QUERY_ENTRY_SINGLE(rConfigInfo._halMeta, MTK_SENSOR_FEATURE_MODE,
                                 &_sensor_feature);
  if (_sensor_feature != -999) {
    m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eSensorFeature =
        static_cast<NSIspTuning::ESensorFeature_T>(_sensor_feature);
  } else {
    m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eSensorFeature =
        NSIspTuning::ESensorFeature_OFF;
  }

  // P1 YUV Port Info
  m_P1CamInfo.p1_yuv_port = 0x0111;  // rConfigInfo.direct_yuv_path;
  m_P1CamInfo.bYUV_after_rrz = rConfigInfo.yuv_after_rrz;

  MINT32 i4fus_num = 0;

  mtk::hal3a::QUERY_ENTRY_SINGLE(rConfigInfo._halMeta, MTK_3A_ISP_FUS_NUM,
                                 &i4fus_num);
  m_P1CamInfo.hwhdr_info.i4fus_num = i4fus_num;
  m_P1CamInfo.hwhdr_info.u4support_exp_num = rConfigInfo.max_exposure_num;

  IMetadataProvider* pMetadataProvider =
      NSCam::NSMetadataProviderManager::valueFor(m_sensor_index);
  if (pMetadataProvider) {
    IMetadata r_static_meta = pMetadataProvider->getMtkStaticCharacteristics();
    mtk::hal3a::QUERY_ENTRY_SINGLE(
        r_static_meta, MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION, &active_array_rect);
  }

  std::vector<int32_t> yuvo_info;
  mtk::hal3a::GET_ENTRY_ARRAY_TO_VECTOR(rConfigInfo._halMeta,
                                        MTK_P1NODE_DS_MODE, &yuvo_info);

  if ((yuvo_info.size() * sizeof(int32_t)) % sizeof(mtk_yuvo_info) == 0) {
    int info_num = (yuvo_info.size() * sizeof(int32_t)) / sizeof(mtk_yuvo_info);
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
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_META,
                    "port, down_scale (%d, %d)", port, down_scale_mode);
    }
  } else {
    HAL_LLSUE1("yuvo_info size(%lu) unexpected", yuvo_info.size());
  }

  MINT32 drzh1n_path_select = 0;
  if (mtk::hal3a::QUERY_ENTRY_SINGLE(rConfigInfo._halMeta,
                                     MTK_ISP_P1_ME_PATH_SELECT,
                                     &drzh1n_path_select)) {
    m_P1CamInfo.drzh1n_path_select = drzh1n_path_select;
  }

  // get sensor static info
  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  NSCam::SensorStaticInfo sensorStaticInfo;
  MUINT32 rawBit = 0;

  uint32_t sensor_mode =
      m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eSensorMode;

  if (pHalSensorList) {
    int is_sensor_support_pd = 0;

    pHalSensorList->querySensorStaticInfo(m_i4SensorDev, &sensorStaticInfo);
    switch (sensorStaticInfo.mode_stats[sensor_mode].rawSensorBit) {
      case NSCam::RAW_SENSOR_8BIT:
        rawBit = 8;
        break;
      case NSCam::RAW_SENSOR_10BIT:
        rawBit = 10;
        break;
      case NSCam::RAW_SENSOR_12BIT:
        rawBit = 12;
        break;
      case NSCam::RAW_SENSOR_14BIT:
        rawBit = 14;
        break;
      default:
        HAL_LLSE0("rawSensorBit unexpected");
        break;
    }
    auto p_halsensor =
        pHalSensorList->createSensor("HalIspAdapter", m_sensor_index);
    if (p_halsensor) {
      p_halsensor->sendCommand(
          m_i4SensorDev, NSCam::SENSOR_CMD_GET_SENSOR_PDAF_CAPACITY,
          (intptr_t)&sensor_mode, (intptr_t)&is_sensor_support_pd, 0);
      p_halsensor->destroyInstance("HalIspAdapter");
    } else {
      HAL_LLSUE1("p_halsensor is nullptr");
    }

    m_P1CamInfo.sensor_info.sensor_raw_bit = rawBit;
    m_P1CamInfo.sensor_info.ob_pedestal =
        sensorStaticInfo.mode_stats[sensor_mode].OB_pedestal;
    m_P1CamInfo.sensor_info.saturation_level =
        sensorStaticInfo.mode_stats[sensor_mode].saturation_level;
    m_P1CamInfo.sensor_info.gain_ratio =
        sensorStaticInfo.mode_stats[sensor_mode].gain_ratio;
    m_P1CamInfo.sensor_info.pd_enable =
        is_sensor_support_pd &&
        sensorStaticInfo.mode_stats[sensor_mode].isPdcEnabled;
    m_P1CamInfo.sensor_info.bp_enable =
        sensorStaticInfo.mode_stats[sensor_mode].isDpcEnabled;
    m_P1CamInfo.sensor_info.is_qpd_pattern =
        (sensorStaticInfo.PDAF_Support == PDAF_SUPPORT_CAMSV_QPD);
  } else {
    HAL_LLSE0("pHalSensorList is NULL");
  }

  // RGBW mode configuration
  int32_t sensor_rgbw_mode = -1;
  mtk::hal3a::QUERY_ENTRY_SINGLE(rConfigInfo._halMeta, MTK_SENSOR_RGBW_MODE,
                                 &sensor_rgbw_mode);
  if (sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL) {
    m_P1CamInfo.RgbwModeInfo.rgbwMode = true;
    // set mapping info stage to rgbw stage
    m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eStage =
        NSIspTuning::EStage_P1_RGBWM;
    m_fgRgbwMode = true;
    m_result_p1.exif_wPath.data.resize(isphal::v1_0::ISP_EXIF_SIZE);
  } else {
    m_P1CamInfo.RgbwModeInfo.rgbwMode = false;
    m_fgRgbwMode = false;
  }

  HAL_LLSUD1(
      "config i4SubsampleCount(%d) tg(%d, %d) "
      "youvo_ds(r2:%d/r4:%d) drz1n_sel(%d) sensor_raw_bit(%d) "
      "ob_pedestal(%d) saturation_level(%d) gain_ratio(%d) pd_enable(%d) "
      "bp_enable(%d) is_qpd_pattern(%d) rgbwMode(%d)",
      rConfigInfo.sub_sample_count, rConfigInfo.tg_width, rConfigInfo.tg_height,
      m_P1CamInfo.yuvo_ds_mode_info.yuvo_r2_ds,
      m_P1CamInfo.yuvo_ds_mode_info.yuvo_r4_ds, m_P1CamInfo.drzh1n_path_select,
      m_P1CamInfo.sensor_info.sensor_raw_bit,
      m_P1CamInfo.sensor_info.ob_pedestal,
      m_P1CamInfo.sensor_info.saturation_level,
      m_P1CamInfo.sensor_info.gain_ratio, m_P1CamInfo.sensor_info.pd_enable,
      m_P1CamInfo.sensor_info.bp_enable, m_P1CamInfo.sensor_info.is_qpd_pattern,
      m_P1CamInfo.RgbwModeInfo.rgbwMode);

  return MTRUE;
}

void mtk::ispcf::HalISPAdapterImpBase::setSensorMode(int32_t i4SensorMode) {
  std::lock_guard<std::mutex> lock(m_Lock);

  if (mpGyroMVProvider) {
    if (m_gro_result.mv != NULL) {
      HAL_LLSUD1("m_gro_result.mv is not null, free mv and num");
      free(m_gro_result.mv);
      free(m_gro_result.valid_gyro_num);
      m_gro_result.mv = NULL;
    }
    mpGyroMVProvider->queryGyroMVInfo(m_gro_result.mvSize,
                                      m_gro_result.gyroNumSize);

    HAL_LLSUD1("mvSize, gyroNumSize (%d,%d)", m_gro_result.mvSize,
               m_gro_result.gyroNumSize);

    if (m_gro_result.mvSize > 0) {
      void* mallocByMvSize = malloc(m_gro_result.mvSize);
      if (!mallocByMvSize) {
        HAL_LLSUE1("Malloc fail: mallocByMvSize(%p)", mallocByMvSize);
      } else {
        m_gro_result.mv = reinterpret_cast<MUINT8*>(mallocByMvSize);
      }
      void* mallocByGyroSize = malloc(m_gro_result.gyroNumSize);
      if (!mallocByGyroSize) {
        HAL_LLSUE1("Malloc fail: mallocByGyroSize(%p)", mallocByGyroSize);
      } else {
        m_gro_result.valid_gyro_num =
            reinterpret_cast<MUINT8*>(mallocByGyroSize);
      }
    }
  } else {
    HAL_LLSUE1("mpGyroMVProvider not init yet, create instance fail");
  }

  HAL_LLSUD1("mode(%d)", i4SensorMode);
  int32_t prev_sensormode =
      static_cast<int32_t>(
          m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eSensorMode);
  if (prev_sensormode != i4SensorMode) {
    HAL_LLSUD1("switch sensor mode from (%d) to (%d)",
               prev_sensormode, i4SensorMode);
    m_P1CamInfo.is_switch_sensormode = true;
  }
  m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eSensorMode =
      static_cast<ESensorMode_T>(i4SensorMode);

  if (i4SensorMode >= 0) {
    m_P1CamInfo.cropInfo = m_cropInfo[i4SensorMode];
    HAL_LLSUD1(
        "cropinfo: w0_size(%d), scale_w(%d), x0_offset(%d), x1_offset(%d), "
        "h0_size(%d), scale_h(%d), y0_offset(%d), y1_offset(%d)",
        m_cropInfo[i4SensorMode].w0_size, m_cropInfo[i4SensorMode].scale_w,
        m_cropInfo[i4SensorMode].x0_offset, m_cropInfo[i4SensorMode].x1_offset,
        m_cropInfo[i4SensorMode].h0_size, m_cropInfo[i4SensorMode].scale_h,
        m_cropInfo[i4SensorMode].y0_offset, m_cropInfo[i4SensorMode].y1_offset);
  }
  {
    std::lock_guard<std::mutex> lock(g_backup_caminfo_lock);
    backup_caminfo_t& backup_caminfo = gMultitonBackupCaminfo[m_sensor_index];
    backup_caminfo.valid = false;
  }
}

int mtk::ispcf::HalISPAdapterImpBase::getCamSysMetaTuning(
    uint64_t frmId,
    uint64_t aaaFrmId,
    const std::vector<mtk::hal3a::v1_0::mtk_hal3a_metaset*>& requestQ,
    const isphal::IspTuningCamsysControl& tuning_control,
    isphal::IspTuningBufferP1& tuning_data) {
  std::lock_guard<std::mutex> lock(m_Lock);
  m_P1CamInfo.i4_sensor_id = m_i4SensorId;
  m_P1CamInfo.mock_camsys = m_P1CamInfo.mock_camsys || (camsys_mock_en != 0);

  // Target structure
  isphal::v1_0::TuningParamP1 tuning_param_p1 = {};
  isphal::v1_0::ReturnParamP1& result_p1 = m_result_p1;

  // setup input/out data
  tuning_param_p1.cam_info = &m_P1CamInfo;
  tuning_param_p1.cam_info_3a = &m_P1CamInfo_3a;
  result_p1.init(&tuning_data);

  setupCamsysSelectInfo(tuning_data, result_p1, m_P1CamInfo);

  tuning_param_p1.tuning_stat = nullptr;
  tuning_param_p1.tuning_control = tuning_control;

  // cac size
  mtk::isphal::Size cac_in_size(
      tuning_param_p1.tuning_control.cac_in_size.width,
      tuning_param_p1.tuning_control.cac_in_size.height);
  m_P1CamInfo.rCropRzInfo.cac_in_size = cac_in_size;

  // convert latest fd info to current sensor mode domain
  m_P1CamInfo.fgFDEnable = m_FD_enable;
  NSCam::FDUtil::convertResultToTargetMode(
      &m_FD_info, m_sensor_index,
      m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eSensorMode);
  m_pHalisp->setFDInfo2Ctrl(m_P1CamInfo, &m_FD_info);

  queryGyroMVInfo(*tuning_param_p1.cam_info);
  queryRawOutBit(tuning_data, *tuning_param_p1.cam_info);
  tuning_param_p1.cam_info->summary_ret_err = kISPErr_NoErr;
  tuning_param_p1.cam_info->obc_ofst_valid = false;
  tuning_param_p1.cam_info->vhdr_fake_dol = false;

  /*****************************
   *     Special flow - InitReq
   *     Warning : MW set one request only, unlike set three request to HAL3A
   *               So ISP_profile will wrong, this issue need to fix from MW
   *****************************/

  if (tuning_control.fgForce || m_P1CamInfo.mock_camsys) {
    HAL_LLSUD1(
        "FrameNo(%u), frmId(%#lx), aaaFrmId(%#lx ==> %#lx), "
        "fgForce(%d), fgDue(%d), mock(%d)",
        static_cast<uint32_t>(frmId), frmId, m_P1CamInfo.aaaId, aaaFrmId,
        tuning_control.fgForce, tuning_control.fgDue, m_P1CamInfo.mock_camsys);

    tuning_param_p1.magic_num = frmId;
    tuning_param_p1.aaa_magic_num = m_P1CamInfo.aaaId = aaaFrmId;
    tuning_param_p1.subsample_count = m_i4SubsampleCount;

    // disable scenario recorder, since there is no halmeta at initReq
    tuning_param_p1.cam_info->sr_para.enable = 0;

    m_pHalisp->getCamSysMetaTuning(&tuning_param_p1, &result_p1);
    getCurrResult(frmId, &result_p1);

    if (!tuning_control.fgForce) {
      // Dummy request had no halmeta

      if (m_ndd && m_ndd->is_enable_ndd()) {
        // update input
        NddData ndd_data;
        eCategory category;
        m_ndd->query_ndd_info(requestQ[0]->halMeta, category, ndd_data);
        ndd_data.sensorId = static_cast<eSensorId>(m_sensor_index);

        m_P1CamInfo.rNdd_info.ndd_data = ndd_data;
        m_P1CamInfo.rNdd_info.ndd_category = category;
        // stage for NDD in CamSys is always EStage_P1
        m_P1CamInfo.rNdd_info.ndd_data.stage = EStage_P1;
      }

      int32_t odt_ret = 0;
      odt_ret =
          OdtMetaBuffer((uint32_t)eModule::kMETA_P1,
                        static_cast<uint32_t>(tuning_param_p1.magic_num),
                        tuning_param_p1.cam_info->rMapping_Info_with_sys_info
                            .mapping_info.eStage,
                        0, tuning_param_p1.cam_info->rNdd_info,
                        reinterpret_cast<void*>(
                            result_p1.tuning_data->p1_meta_buffer.getVa()),
                        m_bufferInfo.camsys_meta_size);

      HAL_LLSUD2_IF((odt_ret == 0), "ODT(%d), pad is active", odt_ret);
    }

    m_pHalisp->reportStatus4CamSys(&tuning_param_p1, &result_p1);

    return tuning_param_p1.cam_info->summary_ret_err;
  }

  int32_t i4fus_num = 0;

  std::vector<int32_t> ae_exp_level;

  MBOOL sync_2a_mode = false;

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

    parseCamSysMetadata(&tuning_param_p1, it, &i4CapIntent, &retModuleMeta,
                        moduleRoMeta);
  }

  tuning_param_p1.cam_info->u8Id = frmId;  // update frame number

  if ((uint8_t)tuning_param_p1.cam_info->rMapping_Info_with_sys_info
          .mapping_info.eFeature >= (uint8_t)NSIspTuning::EFeature_NUM) {
    HAL_LLSUE1("P1 Feature (%d) exceed Feature_NUM(%d)",
               (uint8_t)tuning_param_p1.cam_info->rMapping_Info_with_sys_info
                   .mapping_info.eFeature,
               (uint8_t)NSIspTuning::EFeature_NUM);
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

  if (m_ndd && m_ndd->is_enable_ndd()) {
    // update input
    NddData ndd_data;
    eCategory category;
    m_ndd->query_ndd_info(requestQ[0]->halMeta, category, ndd_data);
    ndd_data.sensorId = static_cast<eSensorId>(m_sensor_index);

    m_P1CamInfo.rNdd_info.ndd_data = ndd_data;
    m_P1CamInfo.rNdd_info.ndd_category = category;
    // stage for NDD in CamSys is always EStage_P1
    m_P1CamInfo.rNdd_info.ndd_data.stage = EStage_P1;
  }

  /****************************
   *    Scenario Recorder
   ****************************/
  tuning_param_p1.cam_info->sr_para.enable = m_i4RecorderEnable;
  tuning_param_p1.cam_info->streamNddEnable =
      mtk::isphal::GET_PROP("vendor.debug.ndd.prv_ready",
                            0);  // 1: enable, 0: disable
  tuning_param_p1.cam_info->captureNddEnable =
      mtk::isphal::GET_PROP("vendor.debug.ndd.atms_capture_info",
                            0);  // 1: enable, 0: disable

  int32_t force_atms_recorder_enable =
      mtk::isphal::GET_PROP("vendor.debug.atms.force_dump",
                            0);  // 1: enable, 0: disable

  tuning_param_p1.cam_info->streamNddEnable =
      (tuning_param_p1.cam_info->streamNddEnable || force_atms_recorder_enable);

  tuning_param_p1.cam_info->captureNddEnable =
      (tuning_param_p1.cam_info->captureNddEnable ||
       force_atms_recorder_enable);

  if (m_i4RecorderEnable == 1) {
    tuning_param_p1.cam_info->sr_para.pHalMeta = &(requestQ[0]->halMeta);
    // decision log
    tuning_param_p1.cam_info->sr_para.decision_param.magicNum =
        static_cast<uint32_t>(tuning_param_p1.magic_num);
    tuning_param_p1.cam_info->sr_para.decision_param.staticInfo.sensorId =
        m_sensor_index;
    tuning_param_p1.cam_info->sr_para.decision_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p1.cam_info->sr_para.decision_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
    // execution log
    tuning_param_p1.cam_info->sr_para.result_param.magicNum =
        static_cast<uint32_t>(tuning_param_p1.magic_num);
    tuning_param_p1.cam_info->sr_para.result_param.staticInfo.sensorId =
        m_sensor_index;
    tuning_param_p1.cam_info->sr_para.result_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p1.cam_info->sr_para.result_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
    tuning_param_p1.cam_info->sr_para.result_param.stageId =
        tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
            .eStage;
  }

  // AI-3A
  tuning_param_p1.cam_info->ggm_info.is_ai3a_en = m_AI_3A_Enable ? true : false;

  printCamsysParseResult(frmId, aaaFrmId, i4CapIntent, tuning_param_p1,
                         result_p1);

  m_P1CamInfo.aaaId = aaaFrmId;

  /*****************************
   *     ISP Validate
   *****************************/

  m_pHalisp->getCamSysMetaTuning(&tuning_param_p1, &result_p1);
  int32_t feature = tuning_param_p1.cam_info->rMapping_Info_with_sys_info
                        .mapping_info.eFeature;
  // Camsys plugin
  m_pPluginNotifier->doAllCamSysPostProc(frmId, requestQ, tuning_control,
                                         tuning_data, feature);

  /*****************************
   *     Get ISP Result
   *****************************/
  for (int i = 0; i < tuning_param_p1.subsample_count; i++) {
    getCurrResult(tuning_param_p1.magic_num, &result_p1,
                  tuning_param_p1.is_need_exif);

    int32_t odt_ret = 0, ndd_ret = 0;
    odt_ret = OdtMetaBuffer(
        (uint32_t)eModule::kMETA_P1,
        static_cast<uint32_t>(tuning_param_p1.magic_num),
        tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
            .eStage,
        0, tuning_param_p1.cam_info->rNdd_info,
        reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
        m_bufferInfo.camsys_meta_size);

    odt_ret |= OdtMetaBuffer(
        (uint32_t)eModule::kLSC,
        static_cast<uint32_t>(tuning_param_p1.magic_num),
        tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
            .eStage,
        0, tuning_param_p1.cam_info->rNdd_info,
        reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa() +
                                m_bufferInfo.camsys_lsci_offset),
        m_bufferInfo.lsci_size);

    // meta_w odt ndd
    if (m_fgRgbwMode) {
      odt_ret |=
          OdtMetaBuffer((uint32_t)eModule::kMETA_P1W,
                        static_cast<uint32_t>(tuning_param_p1.magic_num),
                        EStage_P1_W, 0, tuning_param_p1.cam_info->rNdd_info,
                        reinterpret_cast<void*>(
                            result_p1.tuning_data->p1_meta_buffer.getVa() +
                            m_bufferInfo.camsys_meta_w_offset),
                        m_bufferInfo.camsys_meta_w_size);
      odt_ret |=
          OdtMetaBuffer((uint32_t)eModule::kLSC,
                        static_cast<uint32_t>(tuning_param_p1.magic_num),
                        EStage_P1_W, 0, tuning_param_p1.cam_info->rNdd_info,
                        reinterpret_cast<void*>(
                            result_p1.tuning_data->p1_meta_buffer.getVa() +
                            m_bufferInfo.camsys_lsci_w_offset),
                        m_bufferInfo.lsci_size);

      isphal::v1_0::ExifInfo3A exif_3a = {};
      isphal::v1_0::ExifInfoP2 exif_Isp = {};
      AAA_DEBUG_INFO1_T aaaExifData = {};
      exif_3a.size = sizeof(AAA_DEBUG_INFO1_T);
      exif_3a.data = reinterpret_cast<uint8_t*>(&aaaExifData);
      exif_Isp.size = sizeof(AAA_DEBUG_INFO2_T);
      exif_Isp.data = result_p1.exif_wPath.data.data();
      exif_Isp.valid = result_p1.exif_wPath.valid;

      ndd_ret |=
          dumpISPInfo(tuning_param_p1.cam_info->rNdd_info, exif_3a, exif_Isp);
    }

    ndd_ret |= dumpISPNDD(
        (uint32_t)eModule::kMETA_P1, tuning_param_p1.cam_info->rNdd_info,
        reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
        m_bufferInfo.camsys_meta_size);

    HAL_LLSUD2_IF((odt_ret == 0 || ndd_ret == 0), "ODT(%d), NDD(%d) is active",
                  odt_ret, ndd_ret);
  }
  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                "FrameNo(%u) frmId(0x%lx) aaaFrmId(0x%lx)",
                static_cast<uint32_t>(frmId), frmId, aaaFrmId);

  m_pHalisp->reportStatus4CamSys(&tuning_param_p1, &result_p1);

  return tuning_param_p1.cam_info->summary_ret_err;
}

bool mtk::ispcf::HalISPAdapterImpBase::notifyCamSysMetaTuning(
    uint64_t /* frmId */,
    uint64_t /* aaaFrmId */,
    const std::vector<mtk::hal3a::v1_0::mtk_hal3a_metaset*>& /* requestQ */,
    const isphal::IspTuningCamsysControl& /* tuning_control */,
    isphal::IspTuningBufferP1& /* tuning_data */) {
  // This API is no longer supported
  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::getResultByFrameID(
    uint64_t frmId,
    const mtk_frame_info& frame_info,
    mtk_hal3a_metaset* result) {
  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                "R(%#lx) FrameNo(%u), %p, adatperAddr(%p), "
                "Qsize(%lu), struct_size(%lu)",
                frmId, static_cast<uint32_t>(frmId), result, this,
                m_isp_info_que.size(), sizeof(ISP_QUE_INFO));

  {
    ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                      "getResultByFrameID", 5000, 5000,
                                      "HalISP", IS_BUILD_USER);
    // In normal case, aaaID == frmID
    uint64_t find_info_id = frmId;

    // find caminfo in queue
    ISP_QUE_INFO* q_info = &m_isp_info_que.front().second;
    uint64_t queId = -1;

    bool found = false;
    for (auto& iter : m_isp_info_que) {
      if (iter.first == frmId) {
        HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                      "R(%#lx) FrameNo(%u) is found in queue", frmId,
                      static_cast<uint32_t>(frmId));
        found = true;
        q_info = &iter.second;
        queId = iter.first;
        break;
      }
    }

    std::lock_guard<std::mutex> lock(q_info->mutex_lock);
    if (queId == -1) {
      HAL_LLSUE1("Nelson's Out");
      return false;
    }
    auto pcam_info =
        (mtk::isphal::v1_0::IspPerframeControl*)q_info->cam_info.editArray();
    auto pcam_info_3a =
        (mtk::isphal::v1_0::IspReadOnlyControl*)q_info->cam_info_3a.editArray();

    pcam_info->ISP_3A_result_id = static_cast<uint32_t>(find_info_id);

    // set imgo select out into ctrl
    for (int i = 0; i < q_info->port_sel.size(); ++i) {
      auto& sel_result = q_info->port_sel[i];
      uint32_t port = std::get<kISP_PORT_SEL_TUP_PORT_ID>(sel_result);
      uint8_t mux_sel = std::get<kISP_PORT_SEL_TUP_PORT_VAL>(sel_result);

      if (port == NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM) {
        pcam_info->imgo_select_out = mux_sel;
        break;
      }
    }

    if (!found) {
      HAL_LLSUD1(
          "R(0x%lx/%u) not found in queue, "
          "use R(0x%lx/%u) get 3A info.",
          frmId, static_cast<uint32_t>(frmId), find_info_id,
          static_cast<uint32_t>(find_info_id));
      mtk::isphal::v1_0::IspBlockControl tempCtrl;
      auto null_port = std::make_pair((uint8_t)0, 0);
      tempCtrl.init(pcam_info, nullptr, pcam_info_3a, nullptr);
      m_pHalisp->get3AResult(m_sensor_index, find_info_id, m_i4SubsampleCount,
                             pcam_info_3a, &tempCtrl, m_i4DbCheckLogEn);
    }

    if (result != NULL) {
      // Update 3A info for HQC
      MBOOL isHQC = MFALSE;
      mtk::hal3a::QUERY_ENTRY_SINGLE(result->halMeta,
                                     MTK_3A_HIGH_QUALITY_CAPTURE, &isHQC);
      pcam_info->is_enable_HQC = isHQC;
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                    "[Req(%#lx/%d)] MTK_3A_HIGH_QUALITY_CAPTURE(%d)", frmId,
                    static_cast<int32_t>(frmId), isHQC);
      if (isHQC == MTRUE) {
        int64_t aaa_req = 0;
        mtk::hal3a::QUERY_ENTRY_SINGLE(
            result->halMeta, MTK_3A_HIGH_QUALITY_CAPTURE_P2_ID, &aaa_req);
        uint64_t hqc_req = static_cast<uint64_t>(aaa_req);
        pcam_info->HQC_3A_stt_id = static_cast<int32_t>(hqc_req);
        HAL_LLSUD1("[Req(%#lx/%d)] Update 3A info to Req(%#lx/%d) for HQC.",
                   frmId, static_cast<int32_t>(frmId), hqc_req,
                   static_cast<int32_t>(hqc_req));
        mtk::isphal::v1_0::IspBlockControl tempCtrl;
        auto null_port = std::make_pair((uint8_t)0, 0);
        tempCtrl.init(pcam_info, nullptr, pcam_info_3a, nullptr);
        m_pHalisp->get3AResult(m_sensor_index, hqc_req, m_i4SubsampleCount,
                               pcam_info_3a, &tempCtrl, m_i4DbCheckLogEn);
      }

      // hal meta plugin
      ISP_CAMERA_INFO ispCameraInfo = {pcam_info, pcam_info_3a};
      bool plugin_ret = m_pPluginNotifier->updateAllCamsysResult(
          frmId, frame_info, ispCameraInfo, result);

      ::memcpy(q_info->meta_wb_data.editArray(), &(pcam_info->isp_wb_info),
               sizeof(mtk::isphal::v1_0::ISP_WB_INFO));
      ::memcpy(q_info->meta_hlr_data.editArray(), &(pcam_info->hlr_info),
               sizeof(mtk::isphal::v1_0::HLR_INFO));
      ::memcpy(q_info->meta_db_sceanrio.editArray(), &(pcam_info->scenario),
               sizeof(pcam_info->scenario));
      ::memcpy(q_info->meta_mapping_info.editArray(),
               &(pcam_info->rMapping_Info_with_sys_info.mapping_info),
               sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));
      ::memcpy(q_info->meta_mapping_info_with_sys_info.editArray(),
               &(pcam_info->rMapping_Info_with_sys_info),
               sizeof(NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO));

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
          HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1, "Mat[%d] = (%3.6f, %d)",
                        k, fVal, rMat.numerator);
        }
        result->appMeta.update(MTK_COLOR_CORRECTION_TRANSFORM, entry);
      }

      // update dynamic OBC offset to metadata
      if (pcam_info->obc_ofst_valid) {
        IMetadata::IEntry obcEntry(MTK_SENSOR_DYNAMIC_BLACK_LEVEL);
        for (MINT32 n = 0; n < 4; n++) {
          MFLOAT obcVal = abs(pcam_info->obc_ofst[n]) * 1.0f;

          int diff = pcam_info->obc_bit_depth - pcam_info->output_raw_bit;

          if (diff >= 0) {
            obcVal = obcVal / (1 << diff);
          } else {
            obcVal = obcVal * (1 << (-diff));
          }

          obcEntry.push_back(obcVal, NSCam::Type2Type<MFLOAT>());
          HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                        "customize dynamic obc[%d] = %f "
                        "(obc_bit: %d, output_raw_bit: %d)",
                        n, obcVal, pcam_info->obc_bit_depth,
                        pcam_info->output_raw_bit);
        }
        result->appMeta.update(MTK_SENSOR_DYNAMIC_BLACK_LEVEL, obcEntry);
      }

      // update dynamic white level
      int white_level = (1 << pcam_info->output_raw_bit) - 1;
      IMetadata::IEntry whiteEntry(MTK_SENSOR_DYNAMIC_WHITE_LEVEL);
      whiteEntry.push_back(white_level , NSCam::Type2Type<MINT32>());
      result->appMeta.update(MTK_SENSOR_DYNAMIC_WHITE_LEVEL, whiteEntry);
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                    "customize dynamic white level = %d", white_level);

      /*****************************
       *     Convert ISP Result to Metadata
       *****************************/
      // query exif data
      bool bMetaExif = false;
      IMetadata metaExif;

      if (q_info->exif.valid) {
        if (mtk::hal3a::QUERY_ENTRY_SINGLE(result->halMeta,
                                           MTK_3A_EXIF_METADATA, &metaExif)) {
          // Need to over-write CCU data to ISP EXIF
          // setCCUFeedbackExif(rNewP1GetParam, tempCamInfo);

          IMetadata::Memory pISPDbg_from_3A;

          if (NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
                  &metaExif, MTK_3A_EXIF_DBGINFO_ISP_DATA, pISPDbg_from_3A)) {
            // merge exif from 3A & ISP P1
            if (mergeExif(q_info->exif.data.data(), pISPDbg_from_3A)) {
              mtk::hal3a::UPDATE_ENTRY_SINGLE(
                  &metaExif, MTK_3A_EXIF_DBGINFO_ISP_DATA, pISPDbg_from_3A);

              bMetaExif = true;
            } else {
              HAL_LLSUE1("3A/ISP EXIF merge fail");
            }
          } else {
            HAL_LLSUE1("Cannot query MTK_3A_EXIF_DBGINFO_ISP_DATA");
          }
        } else {
          HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                        "Cannot query MTK_3A_EXIF_METADATA");
        }
      } else {
        HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1, "invalid EXIF in queue");
      }

      MUINT8 tripodMode = static_cast<MUINT8>(
          pcam_info->rMapping_Info_with_sys_info.mapping_info.eTripod[0]);
      MUINT32 tripodMaxGyroMv = pcam_info->tripod_max_gyro_mv;
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                    "MTK_3A_ISP_FULL_PROCESS_RAW(%d), tripodMode(%d), "
                    "tripodMaxGyroMv(%d)",
                    q_info->is_imgo_full_processed, tripodMode,
                    tripodMaxGyroMv);

      // burst write to hal meta
      result->halMeta.burstWrite([&](IMetadata::BurstEntry& entry) {
        // update caminfo related meta
        entry.writeEntry<IMetadata::Memory>(MTK_ISP_ATMS_MAPPING_INFO,
                                            q_info->meta_mapping_info);
        entry.writeEntry<IMetadata::Memory>(
            MTK_ISP_ATMS_MAPPING_INFO_WITH_SYSTEM_INFO,
            q_info->meta_mapping_info_with_sys_info);
        entry.writeEntry<IMetadata::Memory>(MTK_PROCESSOR_CAMINFO,
                                            q_info->cam_info);
        entry.writeEntry<IMetadata::Memory>(MTK_PROCESSOR_CAMINFO_RO,
                                            q_info->cam_info_3a);

        entry.writeEntry<int32_t>(MTK_FEATURE_FACE_APPLIED_TCY,
                                  pcam_info->rFdInfo.tcy_index);

        entry.writeEntry<int32_t>(
            MTK_3A_AE_HDR_MIXED_ISO,
            pcam_info->isp_iso_info[isphal::v1_0::kAfterFUS].isp_iso_value);

        if (bMetaExif) {
          entry.writeEntry<IMetadata>(MTK_3A_EXIF_METADATA, metaExif);
        }

        if (frame_info.camsys_statistics.getVa()) {
          const uint8_t* tsfso_ptr = m_lsc_asst->GetTsfsoBuffer(
              reinterpret_cast<mtk_cam_uapi_meta_raw_stats_0*>(
                  frame_info.camsys_statistics.getVa()));
          if (tsfso_ptr) {
            ::memcpy(m_meta_tsf_data.editArray(), tsfso_ptr,
                    MTK_CAM_UAPI_TSFSO_SIZE);
            entry.writeEntry<IMetadata::Memory>(MTK_LSC_TSF_DATA,
                                              m_meta_tsf_data);
          } else {
            HAL_LLSUE1("Camsys statistics is invalid");
          }
        } else {
          HAL_LLSUE1("Camsys statistics is unavaliable");
        }

        entry.writeEntry<MBOOL>(MTK_3A_ISP_FULL_PROCESS_RAW,
                                q_info->is_imgo_full_processed);

        entry.writeEntry<MUINT8>(MTK_HAL_ISP_TRIPOD_MODE, tripodMode);
        entry.writeEntry<MINT32>(MTK_HAL_ISP_TRIPOD_MAX_GYRO_MV,
                                 tripodMaxGyroMv);

        entry.writeEntry<IMetadata::Memory>(MTK_HAL_ISP_DB_SCENARIO,
                                            q_info->meta_db_sceanrio);
        entry.writeEntry<IMetadata::Memory>(MTK_ISP_TONE_H_DATA,
                                            q_info->meta_hlr_data);
        if (m_i4PerframeUpdateDbgInfo) {
          entry.writeEntry<MFLOAT>(MTK_ISP_TSF_MV_SUM_X,
                                   (MFLOAT)pcam_info->tsf_mv_sum_x);
          entry.writeEntry<MFLOAT>(MTK_ISP_TSF_MV_SUM_Y,
                                   (MFLOAT)pcam_info->tsf_mv_sum_y);
        }
        entry.writeEntry<IMetadata::Memory>(MTK_ISP_WB_DATA,
                                            q_info->meta_wb_data);
      });
      return true;
    } else {
      return false;
    }
  }
}

inline bool parseImgSysInfo(
    const std::shared_ptr<mtk::isphal::P2ISPFrameMetadataInfo>& frameInfo,
    const std::shared_ptr<mtk::isphal::P2ISPStageMetadataInfo>& stageInfo,
    mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  imgsys_info.tnr_fw_config.frameIndex = frameInfo->tnr_frame_index;
  imgsys_info.tnr_fw_config.totalScaleNo = frameInfo->tnr_total_scale;
  imgsys_info.ds_mode = frameInfo->sw_ds_mode;
  mtk::isphal::Size mel0Out(frameInfo->me_l0_size.w, frameInfo->me_l0_size.h);
  imgsys_info.rCropRzInfo.sMEL0out = mel0Out;
  mtk::isphal::Rectangle tncs_in_cropinfo(
      frameInfo->p2_tncs_crop_info.p.x, frameInfo->p2_tncs_crop_info.p.y,
      frameInfo->p2_tncs_crop_info.s.w, frameInfo->p2_tncs_crop_info.s.h);
  imgsys_info.tncs_roi.tncs_in_cropinfo = tncs_in_cropinfo;
  imgsys_info.tncs_roi.valid =
      (imgsys_info.tncs_roi.tncs_in_cropinfo.size().width() != 0);
  mtk::isphal::Rectangle tnc_in_cropinfo(
      frameInfo->p2_tnc_crop_info.p.x, frameInfo->p2_tnc_crop_info.p.y,
      frameInfo->p2_tnc_crop_info.s.w, frameInfo->p2_tnc_crop_info.s.h);
  imgsys_info.tnc_roi.tnc_in_cropinfo = tnc_in_cropinfo;
  imgsys_info.tnc_roi.valid =
      (imgsys_info.tnc_roi.tnc_in_cropinfo.size().width() != 0);
  mtk::isphal::Size f0_size(frameInfo->p2_tnc_target_size_f0.w,
                            frameInfo->p2_tnc_target_size_f0.h);
  imgsys_info.tnc_target_info.f0_size = f0_size;
  imgsys_info.tnc_target_info.f0_valid =
      (imgsys_info.tnc_target_info.f0_size.width() != 0);
  mtk::isphal::Size f1_size(frameInfo->p2_tnc_target_size_f1.w,
                            frameInfo->p2_tnc_target_size_f1.h);
  imgsys_info.tnc_target_info.f1_size = f1_size;
  imgsys_info.tnc_target_info.f1_valid =
      (imgsys_info.tnc_target_info.f1_size.width() != 0);
  imgsys_info.tnc_one_shot = frameInfo->p2_tnc_one_shot;
  imgsys_info.rWarpingInfo = frameInfo->p2_warping_region;
  imgsys_info.mcnrIspInfo = frameInfo->mcnr_isp_info;

  imgsys_info.rCropRzInfo.rP2In_SW_Crop.size().width() =
      frameInfo->p2in_sw_crop_region.s.w;
  imgsys_info.rCropRzInfo.rP2In_SW_Crop.size().height() =
      frameInfo->p2in_sw_crop_region.s.h;
  imgsys_info.rCropRzInfo.rP2In_SW_Crop.pos().x() =
      frameInfo->p2in_sw_crop_region.p.x;
  imgsys_info.rCropRzInfo.rP2In_SW_Crop.pos().y() =
      frameInfo->p2in_sw_crop_region.p.y;
  imgsys_info.rCropRzInfo.bP2In_SW_Crop_En =
      (imgsys_info.rCropRzInfo.rP2In_SW_Crop.size().width() != 0);

  imgsys_info.openme_en = frameInfo->openme_en;

  if (stageInfo) {
    imgsys_info.tnr_fw_config.scaleIndex = stageInfo->tnr_scale_index;
    imgsys_info.tnr_fw_config.bInkMode = stageInfo->tnr_ink_mode;
    imgsys_info.gyro_timestamp = stageInfo->gyro_timestamp;
    imgsys_info.wpeTimeStamp = stageInfo->wpe_timestamp;
  }

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::parseImgSysMetadata(
    const mtk_halisp_metaset& control_imgsys,
    mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  IMetadata* halMeta = const_cast<IMetadata*>(control_imgsys.halMeta);

  // info for TNR
  imgsys_info.tnr_fw_config.frameIndex = 0;
  imgsys_info.tnr_fw_config.scaleIndex = 0;
  imgsys_info.tnr_fw_config.totalScaleNo = 0;
  imgsys_info.tnr_fw_config.frameTotal = 0;

  // size related metadata
  int retBeforeWarpingCrop = -1;
  MRect rpBeforeWarpingCrop = {};

  int retMeL0Size = -1, retBeforeWarpingSize = -1;
  int retP2RGBWHint = -1;
  MSize rpMeL0Size, rpBeforeWarpingSize;

  // parse tncs roi info
  int retTncsRoiIsValid = -1;
  MRect rTncs_In_CropInfo = {};

  // parse tnc roi info
  int retTncRoiIsValid = -1;
  MRect rTnc_In_CropInfo = {};

  // parse tnc target size info
  int retTncTargetIsValid = -1;
  std::vector<MSize> rTarget_Tnc_Size = {};

  int retWarpRegionMeta = -1;
  IMetadata::Memory pWarpRegionMeta;
  int retMcnrIspInfo = -1;
  IMetadata::Memory pMcnrIspInfo;
  const mtk::isphal::WarpingParam* rpWarpRegion = NULL;

  int retP2InSwCrop = -1;
  MRect p2In_SW_Crop = {};
  uint8_t rgbw_hint = 0;
  uint8_t _quadratic_remosaic = 0;
  int32_t _capture_iso_type = -1;
  int cust_hdr_input = -1;

  if (halMeta) {
    int resultHalMeta =
        halMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
          int err = 0;

          // Tone Related Meta
          err |= entry.readEntry<int32_t>(
              MTK_ISP_HLR_RATIO, imgsys_info.hlr_info.hlr_p2_fake_ratio);

          // info for TNR
          err |= entry.readEntry<int32_t>(MTK_ISP_TNR_FRAME_INDEX,
                                          imgsys_info.tnr_fw_config.frameIndex);
          err |= entry.readEntry<int32_t>(MTK_ISP_TNR_SCALE_INDEX,
                                          imgsys_info.tnr_fw_config.scaleIndex);
          err |= entry.readEntry<int32_t>(
              MTK_ISP_TNR_TOTAL_SCALE, imgsys_info.tnr_fw_config.totalScaleNo);
          err |= entry.readEntry<int32_t>(MTK_ISP_TNR_INK_MODE,
                                          imgsys_info.tnr_fw_config.bInkMode);
          err |= entry.readEntry<int32_t>(MTK_ISP_TNR_FRAME_TOTAL,
                                          imgsys_info.tnr_fw_config.frameTotal);
          err |= entry.readEntry<int>(MTK_SW_DS_MODE, imgsys_info.ds_mode);

          retMeL0Size = entry.readEntry<MSize>(MTK_ME_L0_SIZE, rpMeL0Size);

          retTncsRoiIsValid = entry.readEntry<MRect>(MTK_ISP_P2_TNCS_CROP_INFO,
                                                     rTncs_In_CropInfo);

          retTncTargetIsValid = entry.readEntries<MSize>(
              MTK_ISP_P2_TNC_TARGET_SIZE, rTarget_Tnc_Size);

          retTncRoiIsValid = entry.readEntry<MRect>(MTK_ISP_P2_TNC_CROP_INFO,
                                                    rTnc_In_CropInfo);
          err |= entry.readEntry<uint8_t>(MTK_ISP_P2_TNC_ONE_SHOT,
                                          imgsys_info.tnc_one_shot);

          retWarpRegionMeta = entry.readEntry<IMetadata::Memory>(
              MTK_ISP_P2_WARPING_REGION, pWarpRegionMeta);

          // P2 In SW Crop Info
          retP2InSwCrop = entry.readEntry<MRect>(MTK_3A_ISP_P2IN_SW_CROP_REGION,
                                                 p2In_SW_Crop);

          // RGBW W path hint
          retP2RGBWHint =
              entry.readEntry<uint8_t>(MTK_ISP_P2_RGBW_INFO, rgbw_hint);

          // mcnr isp info
          retMcnrIspInfo = entry.readEntry<IMetadata::Memory>(
              MTK_ISP_MCNR_ISPINFO, pMcnrIspInfo);

          // 4-cell
          err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_ISP_REMOSAIC_MODE,
                                          _quadratic_remosaic);

          // P2 capture ISO type in fake dol
          err |= entry.readEntry<int32_t>(MTK_CONTROL_CAPTURE_HDR_TYPE,
                                          _capture_iso_type);

          // P2 capture hdr input
          err |= entry.readEntry<int32_t>(MTK_CONTROL_CAPTURE_TONEGAIN_INPUT,
                                          cust_hdr_input);
          return err;
        });
  } else {
    HAL_LLSUE1("control_imgsys halmeta is nullptr");
  }

  if (retMeL0Size == 0) {
    mtk::isphal::Size mel0Out(rpMeL0Size.w, rpMeL0Size.h);
    imgsys_info.rCropRzInfo.sMEL0out = mel0Out;
  }

  imgsys_info.tncs_roi.valid = (retTncsRoiIsValid == 0);
  if (imgsys_info.tncs_roi.valid) {
    mtk::isphal::Rectangle tncs_in_cropinfo(
        rTncs_In_CropInfo.p.x, rTncs_In_CropInfo.p.y, rTncs_In_CropInfo.s.w,
        rTncs_In_CropInfo.s.h);
    imgsys_info.tncs_roi.tncs_in_cropinfo = tncs_in_cropinfo;
  }

  imgsys_info.tnc_roi.valid = (retTncRoiIsValid == 0);
  if (imgsys_info.tnc_roi.valid) {
    mtk::isphal::Rectangle tnc_in_cropinfo(
        rTnc_In_CropInfo.p.x, rTnc_In_CropInfo.p.y, rTnc_In_CropInfo.s.w,
        rTnc_In_CropInfo.s.h);
    imgsys_info.tnc_roi.tnc_in_cropinfo = tnc_in_cropinfo;
  }

  if (retTncTargetIsValid == 0) {
    if (rTarget_Tnc_Size.size() >= 1) {
      imgsys_info.tnc_target_info.f0_valid = true;
      mtk::isphal::Size f0_size(rTarget_Tnc_Size.at(0).w,
                                rTarget_Tnc_Size.at(0).h);
      imgsys_info.tnc_target_info.f0_size = f0_size;
    }
    if (rTarget_Tnc_Size.size() >= 2) {
      imgsys_info.tnc_target_info.f1_valid = true;
      mtk::isphal::Size f1_size(rTarget_Tnc_Size.at(1).w,
                                rTarget_Tnc_Size.at(1).h);
      imgsys_info.tnc_target_info.f1_size = f1_size;
    }
  }

  if (retWarpRegionMeta == 0) {
    rpWarpRegion = (const mtk::isphal::WarpingParam*)(pWarpRegionMeta.array());
  }

  if (rpWarpRegion != NULL)
    imgsys_info.rWarpingInfo = *rpWarpRegion;

  if (retMcnrIspInfo == 0 && pMcnrIspInfo.array()) {
    imgsys_info.mcnrIspInfo =
        *(const mtk::isphal::MCNRIspInfo*)(pMcnrIspInfo.array());
  }

  if (retP2RGBWHint == 0) {
    imgsys_info.RgbwModeInfo.rgbwMode = rgbw_hint;
  }

  // P2 In SW Crop Info
  if (retP2InSwCrop == 0) {
    imgsys_info.rCropRzInfo.bP2In_SW_Crop_En = true;

    imgsys_info.rCropRzInfo.rP2In_SW_Crop.size().width() = p2In_SW_Crop.s.w;
    imgsys_info.rCropRzInfo.rP2In_SW_Crop.size().height() = p2In_SW_Crop.s.h;
    imgsys_info.rCropRzInfo.rP2In_SW_Crop.pos().x() = p2In_SW_Crop.p.x;
    imgsys_info.rCropRzInfo.rP2In_SW_Crop.pos().y() = p2In_SW_Crop.p.y;
  }

  // Update for remosaic mode
  imgsys_info.crm_enable = (_quadratic_remosaic == MTK_ISPRM_MODE_P2_APPLY);

  // Update for remosaic mode
  switch (_capture_iso_type) {
    case MTK_CONTROL_CAPTURE_HDR_TYPE_NE:
      imgsys_info.capture_iso_type = isphal::v1_0::kP2_ISO_TYPE_NE;
      break;
    case MTK_CONTROL_CAPTURE_HDR_TYPE_ME:
      imgsys_info.capture_iso_type = isphal::v1_0::kP2_ISO_TYPE_ME;
      break;
    case MTK_CONTROL_CAPTURE_HDR_TYPE_SE:
      imgsys_info.capture_iso_type = isphal::v1_0::kP2_ISO_TYPE_SE;
      break;
    default:
      imgsys_info.capture_iso_type = isphal::v1_0::kP2_ISO_TYPE_NE;
      break;
  }

  if (cust_hdr_input != -1)
      imgsys_info.cust_hdr_input = cust_hdr_input;

  auto appMeta = control_imgsys.appMeta;
  int32_t regen_lsc = 0;
  if (appMeta) {
    // burst read for app meta
    int resultAppMeta =
        appMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
          int err = 0;
          err |= entry.readEntry<int32_t>(MTK_CONTROL_CAPTURE_REGEN_SHADING_MAP,
                                          regen_lsc);

          return err;
        });
  }
  imgsys_info.forceCalLsc = regen_lsc;

  return true;
}

void mtk::ispcf::HalISPAdapterImpBase::setupCamsysSelectInfo(
    const mtk::isphal::IspTuningBufferP1& tuning_data,
    isphal::v1_0::ReturnParamP1& result_p1,
    mtk::isphal::v1_0::IspPerframeControl& cam_info) {
  // TO-DO : Yang add enum and flow for IMGI in camsys
  if (tuning_data.raw_in_from_vpu_select_info != NULL) {
    auto imgi_port_num = NSCam::camsys::pipemgr::isp7::NODE_ID_IPUO;

    auto init_value_imgi =
        NSCam::camsys::pipemgr::isp7::APUStreamPathControl::AFTER_SEP_R1;

    if (cam_info.imgo_select_out ==
        static_cast<uint32_t>(
            NSCam::camsys::pipemgr::isp7::MainStreamPathControl::AFTER_BPC)) {
      init_value_imgi =
          NSCam::camsys::pipemgr::isp7::APUStreamPathControl::AFTER_BPC;
    } else if (cam_info.imgo_select_out ==
               static_cast<uint32_t>(NSCam::camsys::pipemgr::isp7::
                                         MainStreamPathControl::AFTER_LTM)) {
      init_value_imgi =
          NSCam::camsys::pipemgr::isp7::APUStreamPathControl::AFTER_LTM;
    }

    *tuning_data.raw_in_from_vpu_select_info =
        static_cast<uint8_t>(init_value_imgi);
    result_p1.raw_in_select =
        std::make_pair(imgi_port_num, tuning_data.raw_in_from_vpu_select_info);
  }

  if (tuning_data.raw_out_select_info != NULL) {
    auto imgo_port_num = NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM;
    auto init_value_imgo =
        NSCam::camsys::pipemgr::isp7::MainStreamPathControl::UNPROCESSED;
    *tuning_data.raw_out_select_info = static_cast<uint8_t>(init_value_imgo);
    result_p1.raw_out_select =
        std::make_pair(imgo_port_num, tuning_data.raw_out_select_info);
  }

  // for DRZB2N output port
  {
    auto drzb2no_port_num = NSCam::camsys::pipemgr::isp7::NODE_ID_DRZB2NO_1;
    auto init_value_drzb2no = MTK_CAM_UAPI_PMRG_R7_SEL_AFTER_SEP_R2;

    struct mtk_cam_uapi_meta_raw_stats_cfg* reg_out =
        (struct mtk_cam_uapi_meta_raw_stats_cfg*)
            tuning_data.p1_meta_buffer.getVa();

    reg_out->pmrg_r7_sel_param.select_control = init_value_drzb2no;
    result_p1.raw_resize_out_select = std::make_pair(
        drzb2no_port_num, reinterpret_cast<uint8_t*>(
                              &(reg_out->pmrg_r7_sel_param.select_control)));
  }
}

void mtk::ispcf::HalISPAdapterImpBase::retrieveVpuoSelectInfo(
    isphal::v1_0::ReturnParamP1* result_p1) {
  // NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM;
  int imgi_port_num = NSCam::camsys::pipemgr::isp7::NODE_ID_IPUO;

  // debug for imgo sel
  int imgi_sel = mtk::isphal::GET_PROP("vendor.debug.vpuo.port.sel", -1);

  // push back fake imgo sel for debug
  if (imgi_sel != -1 &&
      result_p1->tuning_data->raw_in_from_vpu_select_info != NULL) {
    *result_p1->tuning_data->raw_in_from_vpu_select_info = imgi_sel;
  }

  // keep select result to isp queue
  if (result_p1->tuning_data->raw_in_from_vpu_select_info != NULL &&
      *result_p1->tuning_data->raw_in_from_vpu_select_info != 0) {
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1, "raw_in select is %d",
                  *result_p1->tuning_data->raw_in_from_vpu_select_info);
  }
}

void mtk::ispcf::HalISPAdapterImpBase::retrieveImgoSelectInfo(
    ISP_QUE_INFO* isp_info,
    isphal::v1_0::ReturnParamP1* result_p1) {
  int imgo_port_num = NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM;

  // debug for imgo sel
  int imgo_sel = mtk::isphal::GET_PROP("vendor.debug.imgo.port.sel", -1);

  // push back fake imgo sel for debug
  if (imgo_sel != -1 && result_p1->tuning_data->raw_out_select_info != NULL) {
    *result_p1->tuning_data->raw_out_select_info = imgo_sel;
  }

  // keep select result to isp queue
  if (result_p1->tuning_data->raw_out_select_info != NULL &&
      *result_p1->tuning_data->raw_out_select_info != 0) {
    if (isp_info != NULL) {
      isp_info->port_sel.push_back(std::make_tuple(
          imgo_port_num, *result_p1->tuning_data->raw_out_select_info,
          kISP_PORT_SEL_TYPE_OUT));

      if (*result_p1->tuning_data->raw_out_select_info ==
          static_cast<uint32_t>(NSCam::camsys::pipemgr::isp7::
                                    MainStreamPathControl::FULLY_PROCESSED))
        isp_info->is_imgo_full_processed |= true;
      else
        isp_info->is_imgo_full_processed |= false;
    }

    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1, "raw_out select is %d",
                  *result_p1->tuning_data->raw_out_select_info);
  }
}

void mtk::ispcf::HalISPAdapterImpBase::retrieveDrzb2noSelectInfo(
    ISP_QUE_INFO* isp_info,
    isphal::v1_0::ReturnParamP1* result_p1) {
  int drzb2no_port_num = NSCam::camsys::pipemgr::isp7::NODE_ID_DRZB2NO_1;

  // debug for imgo sel
  int drzb2no_sel = mtk::isphal::GET_PROP("vendor.debug.drzb2no.port.sel", -1);

  struct mtk_cam_uapi_meta_raw_stats_cfg* reg_out =
      (struct mtk_cam_uapi_meta_raw_stats_cfg*)
          result_p1->tuning_data->p1_meta_buffer.getVa();

  // push back fake imgo sel for debug
  if (drzb2no_sel != -1) {
    reg_out->pmrg_r7_sel_param.select_control = drzb2no_sel;
  }

  // keep select result to isp queue
  if (isp_info != NULL) {
    isp_info->port_sel.push_back(std::make_tuple(
        drzb2no_port_num, reg_out->pmrg_r7_sel_param.select_control,
        kISP_PORT_SEL_TYPE_OUT));

    if (reg_out->pmrg_r7_sel_param.select_control ==
        MTK_CAM_UAPI_PMRG_R7_SEL_FULLY_PROCESSED)
      isp_info->is_imgo_full_processed |= true;
    else
      isp_info->is_imgo_full_processed |= false;
  }

  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1, "raw_resize_out select is %d",
                reg_out->pmrg_r7_sel_param.select_control);
}

void mtk::ispcf::HalISPAdapterImpBase::parseCamSysMetadata(
    mtk::isphal::v1_0::TuningParamP1* tuning_param_p1,
    mtk_hal3a_metaset* it,
    MUINT8* i4CapIntent,
    int* retModuleMeta,
    IMetadata::Memory& moduleRoMeta) {
  IMetadata *appMeta = &it->appMeta, *halMeta = &it->halMeta;

  int64_t _feature = -999, _sensor_feature = -999;
  uint8_t _quadratic_remosaic = 0;
  int32_t dol_fus_en = -1;
  int32_t i4fus_num = 0;
  int32_t retSync2AMode = -1, retStereoData = -1;
  int32_t sync_2a_mode = 0;
  int32_t previous_master_idx = -1;
  std::vector<MINT32> sync2a_master_slave;
  MSize targetSize;
  std::vector<MINT32> StereoData;

  // burst read hal meta for each request
  int resultHalMetaQ =
      halMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
        int err = 0;

        err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_STREAMING_HINT,
                                        _feature);
        err |=
            entry.readEntry<int64_t>(MTK_SENSOR_FEATURE_MODE, _sensor_feature);

        err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_ISP_REMOSAIC_MODE,
                                        _quadratic_remosaic);

        err |= entry.readEntry<int32_t>(MTK_FEATURE_DOL_FUS, dol_fus_en);

        // parse size info to ATMs
        err |= entry.readEntry<MSize>(MTK_3A_ISP_MDP_TARGET_SIZE, targetSize);

        err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_REQUIRE_EXIF,
                                        tuning_param_p1->is_need_exif);
        err |= entry.readEntry<int32_t>(MTK_3A_ISP_FUS_NUM, i4fus_num);

        retStereoData = entry.readEntries<int32_t>(
            MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE, StereoData);

        *retModuleMeta = entry.readEntry<IMetadata::Memory>(
            MTK_ISP_MODULES_CONTROL, moduleRoMeta);

        retSync2AMode =
            entry.readEntry<int32_t>(MTK_MULTI_CAM_SYNC2A_MODE, sync_2a_mode);

        err |= entry.readEntry<MINT32>(MTK_MULTI_CAM_SYNC2A_PREVIOUS_MASTER,
                                       previous_master_idx);
        err |= entry.readEntries<MINT32>(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE,
                                         sync2a_master_slave);
        return err;
      });

  if (retStereoData == 0) {
    if (StereoData.size() >= 1) {
      tuning_param_p1->cam_info->rP1SyncInfo.master_sensor_idx = StereoData[0];
      if (StereoData.size() >= 2) {
        // Slave Sensor IDX
        if (m_sensor_index == StereoData[1]) {
          tuning_param_p1->cam_info->rP1SyncInfo.slave_p1 = true;
        }
      }
    }
  }

  tuning_param_p1->cam_info->hwhdr_info.i4fus_num = i4fus_num;

  if (sync2a_master_slave.size() > 0 && previous_master_idx != -1) {
    int current_master_idx = sync2a_master_slave[0];
    if (previous_master_idx != current_master_idx &&
        current_master_idx == m_sensor_index) {
      tuning_param_p1->cam_info->is_switch_cam = true;
    } else {
      tuning_param_p1->cam_info->is_switch_cam = false;
    }
  } else {
    tuning_param_p1->cam_info->is_switch_cam = false;
  }

  tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info.eStage =
      NSIspTuning::EStage_P1;
  if (tuning_param_p1->cam_info->RgbwModeInfo.rgbwMode) {
    tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info.eStage =
        NSIspTuning::EStage_P1_RGBWM;
  }

  if (_sensor_feature != -999) {
    tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info
        .eSensorFeature =
        static_cast<NSIspTuning::ESensorFeature_T>(_sensor_feature);
  } else {
    tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info
        .eSensorFeature = NSIspTuning::ESensorFeature_OFF;
  }

  tuning_param_p1->cam_info->crm_enable =
      (_quadratic_remosaic == MTK_ISPRM_MODE_P1_APPLY);

  if (dol_fus_en == MTK_FEATURE_DOL_FUS_DISABLE) {
    tuning_param_p1->cam_info->vhdr_fake_dol = true;
  } else {
    tuning_param_p1->cam_info->vhdr_fake_dol = false;
  }

  if (retSync2AMode == 0) {
    tuning_param_p1->cam_info->rP1SyncInfo.sync_2a_mode = sync_2a_mode;
  } else {  // Master Sensor IDX
    tuning_param_p1->cam_info->rP1SyncInfo.slave_p1 = false;
  }

  int retZoomRatio = -1;
  int retCustomFeature = -1, retCaptureIntent = -1, retFPS_MAX = -1;
  int retCCMode = -1, retCCMatrix = -1, retTestSensorPatternMode = -1;
  int retAOV_Mode = -1, retAOV_Config = -1, retContrastLevel = -1;
  int retIdentifyGGM = -1;

  MFLOAT fZoomRatio = 0;
  std::vector<MRational> rMat;
  int32_t aov_mode = 0, aov_config = 0;
  std::vector<MINT32> fps_range;
  int32_t contrast_level = 0xFF;
  std::vector<int32_t> custom_features;
  int32_t identify_ggm = 0;

  // burst read app meta for each request
  int resultAppMetaQ =
      appMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
        int err = 0;

        retZoomRatio =
            entry.readEntry<MFLOAT>(MTK_CONTROL_HAL_ZOOM_RATIO, fZoomRatio);

        retCaptureIntent =
            entry.readEntry<MUINT8>(MTK_CONTROL_CAPTURE_INTENT, *i4CapIntent);

        retCCMode = entry.readEntry<MUINT8>(MTK_COLOR_CORRECTION_MODE,
                                            m_u1ColorCorrectMode);

        retCCMatrix =
            entry.readEntries<MRational>(MTK_COLOR_CORRECTION_TRANSFORM, rMat);

        retTestSensorPatternMode = entry.readEntry<MINT32>(
            MTK_SENSOR_TEST_PATTERN_MODE, m_i4TestSensorPatternMode);

        retAOV_Mode =
            entry.readEntry<MINT32>(MTK_AOVSERVICE_FEATURE_AOV_MODE, aov_mode);

        retAOV_Config = entry.readEntry<MINT32>(
            MTK_AOVSERVICE_FEATURE_PIPELINE_CONFIG, aov_config);

        retCustomFeature = entry.readEntries<int32_t>(
            MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING, custom_features);

        retFPS_MAX = entry.readEntries<MINT32>(MTK_CONTROL_AE_TARGET_FPS_RANGE,
                                               fps_range);

        retContrastLevel = entry.readEntry<int32_t>(
            MTK_ISP_FEATURE_CONTROL_CONTRAST_LEVEL, contrast_level);

        retIdentifyGGM = entry.readEntry<int32_t>(
                MTK_CONTROL_VIDEO_IDENTIFY_GGM, identify_ggm);

        return err;
      });

  if (retZoomRatio == 0) {
    tuning_param_p1->cam_info->i4ZoomRatio_x100 = (MUINT32)(fZoomRatio * 100);
  } else {
    MTKISPHAL_LOGE("zoom ratio not found in MTK_CONTROL_HAL_ZOOM_RATIO");
  }

  HAL_LLSUD2_IF(m_i4DbCheckLogEn,
                "[CAT][ISP][DB_CHECK][P1] magic_num:%lu retZoomRatio:%d "
                "fZoomRatio:%.6f i4ZoomRatio_x100:%d",
                tuning_param_p1->cam_info->u8Id, retZoomRatio, fZoomRatio,
                tuning_param_p1->cam_info->i4ZoomRatio_x100);

  mtk::isphal::Size tSize(targetSize.w, targetSize.h);
  tuning_param_p1->cam_info->rCropRzInfo.targetSize = tSize;

  if (retCaptureIntent == 0) {
    if (*i4CapIntent != MTK_CONTROL_CAPTURE_INTENT_PREVIEW) {
      tuning_param_p1->capture_mode = isphal::v1_0::kCaptureModeNormal;
    }
    tuning_param_p1->cam_info->captureIntent = *i4CapIntent;
  } else {
    tuning_param_p1->cam_info->captureIntent = 0;
  }

  if (retCCMode == 0) {
    if (m_u1ColorCorrectMode == MTK_COLOR_CORRECTION_MODE_TRANSFORM_MATRIX)
      tuning_param_p1->cam_info->color_correction_mode =
          isphal::v1_0::kColorCorrectionModeManual;
    else
      tuning_param_p1->cam_info->color_correction_mode =
          isphal::v1_0::kColorCorrectionModeAuto;
  }

  if (retTestSensorPatternMode == 0) {
    if (m_i4TestSensorPatternMode == MTK_SENSOR_TEST_PATTERN_MODE_OFF)
      tuning_param_p1->cam_info->sensor_test_pattern_mode =
          isphal::v1_0::kSensorTestPatternModeOff;
    else
      tuning_param_p1->cam_info->sensor_test_pattern_mode =
          isphal::v1_0::kSensorTestPatternModeOn;
  }

  if (tuning_param_p1->cam_info->color_correction_mode ==
          isphal::v1_0::kColorCorrectionModeManual &&
      retCCMatrix == 0) {
    for (MINT32 k = 0; k < 9; k++) {
      tuning_param_p1->cam_info->color_correction_transform.mat[k] =
          (0.0f != rMat[k].denominator)
              ? (MFLOAT)rMat[k].numerator / rMat[k].denominator
              : 0.0f;
    }
  }

  if (retAOV_Mode == 0) {
    tuning_param_p1->cam_info->aov_mode = aov_mode;
  }

  if (retAOV_Config == 0) {
    tuning_param_p1->cam_info->aov_partial_config =
        (aov_config == MTK_AOVSERVICE_FEATURE_PARTIAL_PIPELINE);
  }

  if (retCustomFeature == 0 && custom_features.size() > 0) {
    if (custom_features.at(0) != -999) {
      tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info
          .eCustomFeature =
          static_cast<NSIspTuning::ECustomFeature_T>(custom_features.at(0));
    } else {
      tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info
          .eCustomFeature = NSIspTuning::ECustomFeature_OFF;
    }
    if (custom_features.size() > 1 && custom_features.at(1) != -999) {
      tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info
          .eCustomFeature2 =
          static_cast<NSIspTuning::ECustomFeature2_T>(custom_features.at(1));
    } else {
      tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info
          .eCustomFeature2 = NSIspTuning::ECustomFeature2_OFF;
    }
  }

  if (_feature != -999) {
    tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info
        .eFeature = static_cast<NSIspTuning::EFeature_T>(_feature);
  } else {
    switch (*i4CapIntent) {
      case MTK_CONTROL_CAPTURE_INTENT_PREVIEW:
      case MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG:
        tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info
            .eFeature = NSIspTuning::EFeature_Preview;
        break;

      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD:
      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT:
        tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info
            .eFeature = NSIspTuning::EFeature_Video;
        break;

      case MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE:
        // In no-ZSL case, capture node would not take streaming feature hint
        // use previous frame Feature enum
        break;

      default:
        tuning_param_p1->cam_info->rMapping_Info_with_sys_info.mapping_info
            .eFeature = NSIspTuning::EFeature_Preview;
        break;
    }
    HAL_LLSUW1("No Feature: CaptureIntent: %d, Default Feature: %d",
               *i4CapIntent,
               tuning_param_p1->cam_info->rMapping_Info_with_sys_info
                   .mapping_info.eFeature);
  }

  if (retFPS_MAX == 0) {
    // 0:min, 1:max
    tuning_param_p1->cam_info->frame_rate = fps_range.at(1);
  }

  tuning_param_p1->cam_info->contrast_level = contrast_level;
  tuning_param_p1->cam_info->identify_ggm = identify_ggm;

  if (m_ndd && m_ndd->is_enable_ndd()) {
    tuning_param_p1->is_need_exif |= 1;
  }
}

bool mtk::ispcf::HalISPAdapterImpBase::checkPipelineHistory(
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    isphal::v1_0::TuningParamDip& tuning_param_p2) {
  // history buffer
  bool history_valid = false;
  ISP_HISTORY_T* pisp_hist = reinterpret_cast<ISP_HISTORY_T*>(
      tuning_statistics.imgsys_hist_buffer.getVa());

  if (pisp_hist && pisp_hist->tuning_param_history.isHistoryValid) {
    // TODO(MTK) : Yang. Protect this CS when batch racing in the future
    memcpy(&tuning_param_p2,
           pisp_hist->tuning_param_history.tuning_param_storage,
           sizeof(isphal::v1_0::TuningParamDip));

    history_valid = true;
  }

  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2, "history flag is (%d)",
                history_valid);

  return history_valid;
}

bool mtk::ispcf::HalISPAdapterImpBase::storePipelineHistory(
    isphal::v1_0::TuningParamDip& tuning_param_p2,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics) {
  // history buffer
  bool history_valid = false;
  ISP_HISTORY_T* pisp_hist = reinterpret_cast<ISP_HISTORY_T*>(
      tuning_statistics.imgsys_hist_buffer.getVa());

  if (pisp_hist) {
    // TODO(MTK) : Yang. Protect this CS when batch racing in the future
    memcpy(pisp_hist->tuning_param_history.tuning_param_storage,
           &tuning_param_p2, sizeof(isphal::v1_0::TuningParamDip));

    pisp_hist->tuning_param_history.isHistoryValid = true;
    history_valid = true;
  }
  return history_valid;
}

static mtk::isphal::v1_0::IspReadOnlyControl mock_caminfo_3a;

bool mtk::ispcf::HalISPAdapterImpBase::parsePipelineMetadata(
    pipelineMetadataSet& roMeta,
    const mtk_halisp_metaset& control_from_camsys,
    const bool& is_capture,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    isphal::v1_0::TuningParamDip& tuning_param_p2,
    isphal::v1_0::TuningParamStage& tuning_param_stage,
    int32_t& camsysFrmId) {
  // read only caminfo from metadata
  const isphal::v1_0::IspPerframeControl* pCaminfoBuf = NULL;
  const isphal::v1_0::IspReadOnlyControl* pCaminfoBuf_3a = NULL;
  const uint8_t* pModuleBuf = NULL;

  int retCamInfoMeta = -1, retCamInfoRoMeta = -1, retShadingMeta = -1;
  int retModuleMeta = -1, retTsfsoMeta = -1, retShadingWMeta = -1;
  int retLtmMeta = -1;
  int retLtmWMeta = -1;
  int retGgmInfo = -1;
  int retRawResize = -1;
  IMetadata::Memory pCaminfoMeta;
  IMetadata::Memory ggm_info;

  IMetadata* halMeta = const_cast<IMetadata*>(control_from_camsys.halMeta);

  int64_t _feature = -999, streaming_feature = 0;
  int32_t _multi_frame_bss_index = 0, pipeFrameNum = -1;

  // parse size info to ATMs
  MSize targetSize;
  MSize rawResize;

  if (halMeta) {
    if (!tuning_param_stage.imgsys_info[0]->mock_imgsys) {
      // burst read for hal meta
      int resultHalMeta =
          halMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
            retCamInfoMeta = entry.readEntry<IMetadata::Memory>(
                MTK_PROCESSOR_CAMINFO, pCaminfoMeta);
            retCamInfoRoMeta = entry.readEntry<IMetadata::Memory>(
                MTK_PROCESSOR_CAMINFO_RO, roMeta.caminfoRoMeta);
            retModuleMeta = entry.readEntry<IMetadata::Memory>(
                MTK_ISP_MODULES_CONTROL, roMeta.moduleRoMeta);

            retGgmInfo =
                entry.readEntry<IMetadata::Memory>(MTK_ISP_GGM_INFO, ggm_info);
            retRawResize = entry.readEntry<MSize>(
                MTK_ISP_OFFLINE_INPUT_RAW_SIZE, rawResize);

            int err = 0;

            // update exif
            err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_REQUIRE_EXIF,
                                            tuning_param_p2.is_need_exif);

            if (is_capture) {
              err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_CAPTURE_HINT,
                                              _feature);
              err |= entry.readEntry<MSize>(MTK_3A_ISP_CAPTURE_TARGET_SIZE,
                                            targetSize);
              retShadingMeta = entry.readEntry<IMetadata::Memory>(
                  MTK_LSC_TBL_DATA, roMeta.shadingRoMeta);
              retTsfsoMeta = entry.readEntry<IMetadata::Memory>(
                  MTK_LSC_TSF_DATA, roMeta.tsfsoRoMeta);
              retShadingWMeta = entry.readEntry<IMetadata::Memory>(
                  MTK_LSC_W_TBL_DATA, roMeta.shadingWRoMeta);
              retLtmMeta = entry.readEntry<IMetadata::Memory>(MTK_LTM_DATA,
                                                              roMeta.ltmRoMeta);
              retLtmWMeta = entry.readEntry<IMetadata::Memory>(
                MTK_LTM_DATA_W, roMeta.ltmWRoMeta);
              err |= entry.readEntry<MINT32>(MTK_HAL_REQUEST_INDEX_BSS,
                                             _multi_frame_bss_index);
              err |= entry.readEntry<MINT32>(MTK_CAP_SW_TSFS_BIT_DEPTH,
                                             tuning_param_p2.tsfs_bit_depth);
            } else {
              err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_STREAMING_HINT,
                                              _feature);
              err |= entry.readEntry<MSize>(MTK_3A_ISP_MDP_TARGET_SIZE,
                                            targetSize);
            }
            err |= entry.readEntry<MINT32>(MTK_PIPELINE_FRAME_NUMBER,
                                           pipeFrameNum);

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
  } else {
    HAL_LLSUE1("control_from_camsys halmeta is nullptr");
  }

  if (tuning_param_stage.imgsys_info[0]->mock_imgsys) {
    HAL_LLSUD1("Skip parsing caminfo.");
  } else {
    if (retCamInfoMeta == 0) {
      pCaminfoBuf =
          (const isphal::v1_0::IspPerframeControl*)(pCaminfoMeta.array());
    }

    if (retCamInfoRoMeta == 0) {
      pCaminfoBuf_3a =
          (const isphal::v1_0::IspReadOnlyControl*)(roMeta.caminfoRoMeta
                                                        .array());
    }

    if (retModuleMeta == 0) {
      pModuleBuf = (const uint8_t*)roMeta.moduleRoMeta.array();
    }
  }

  if (m_ndd && m_ndd->is_enable_ndd()) {
    tuning_param_p2.is_need_exif |= 1;
  }

  if (tuning_param_stage.imgsys_info[0]->mock_imgsys) {
    HAL_LLSUD1("Skip parsing caminfo backup.");
    isphal::v1_0::IspPerframeControl& cam_info = *(tuning_param_p2.cam_info);
    cam_info.shd_info.p1_shading_enable = 0;
    cam_info.awb_info.pgn.i4R = 800;
    cam_info.awb_info.pgn.i4G = 512;
    cam_info.awb_info.pgn.i4B = 1070;
    cam_info.ae_info.isp_data.i4RealLightValue_x10 = 50;
    cam_info.awb_info.cct = 5000;
    cam_info.i4ZoomRatio_x100 = 100;
    cam_info.ae_info.exp_table.table[AE_EXP_MODE_NE_T].mode = 1;
    cam_info.ae_info.exp_table.table[AE_EXP_MODE_NE_T].iso = 400;
    cam_info.rCropRzInfo.sTGout.width() = 4000;
    cam_info.rCropRzInfo.sTGout.height() = 3000;
    memset(&mock_caminfo_3a, 0, sizeof(isphal::v1_0::IspReadOnlyControl));
    tuning_param_p2.cam_info_3a = &mock_caminfo_3a;
  } else {
    // update backup caminfo in result pool, and copy them to pCaminfoBuf
    if (pCaminfoBuf == nullptr || pCaminfoBuf_3a == nullptr) {
      std::lock_guard<std::mutex> lock(g_backup_caminfo_lock);
      backup_caminfo_t& backup_caminfo = gMultitonBackupCaminfo[m_sensor_index];
      if (pCaminfoBuf == nullptr && backup_caminfo.valid) {
        // update backup caminfo in result pool by current status
        backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info
            .eFeature = tuning_param_p2.cam_info->rMapping_Info_with_sys_info
                            .mapping_info.eFeature;
        backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info.eStage =
            tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
                .eStage;
        backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info
            .eCustomFeature =
            tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
                .eCustomFeature;
        backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info
            .eSensorFeature =
            tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
                .eSensorFeature;
        HAL_LLSUD1(
            "Restore caminfo,mode(%d)/feature(%d)/FrmId(%#lx)"
            "/FrameNo(%u)/PipeFrameNo(%d)/TG(%lu,%lu)",
            backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info
                .eSensorMode,
            backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info
                .eFeature,
            tuning_param_p2.cam_info->u8Id,
            static_cast<uint32_t>(tuning_param_p2.cam_info->u8Id), pipeFrameNum,
            backup_caminfo.caminfo.rCropRzInfo.sTGout.width(),
            backup_caminfo.caminfo.rCropRzInfo.sTGout.height());

        // copy caminfo from result pool
        pCaminfoBuf = &backup_caminfo.caminfo;
      }
      if (pCaminfoBuf_3a == nullptr && backup_caminfo.valid) {
        pCaminfoBuf_3a = &backup_caminfo.caminfo_3a;
      }
    }
    if (pCaminfoBuf) {
      ::memcpy(tuning_param_p2.cam_info, pCaminfoBuf,
               sizeof(isphal::v1_0::IspPerframeControl));
    }

    // put ready only to input buffer
    if (pCaminfoBuf_3a) {
      tuning_param_p2.cam_info_3a = pCaminfoBuf_3a;
    }

    if (pModuleBuf) {
      tuning_param_p2.pModulesCtrl = pModuleBuf;
    } else {
      tuning_param_p2.pModulesCtrl = NULL;
    }
  }

  // Update u8Id to pipe frame no to align NDD
  camsysFrmId = tuning_param_p2.cam_info->u8Id;
  tuning_param_p2.cam_info->u8Id = pipeFrameNum;

  // set TG to resize size
  if (retRawResize == 0) {
    mtk::isphal::Size tg_size(rawResize.w, rawResize.h);
    tuning_param_p2.cam_info->rReProcSizeInfo.isReProcessResize = true;
    tuning_param_p2.cam_info->rCropRzInfo.sTGout = tg_size;
    if (rawResize.w != 0 &&
        rawResize.w <
            tuning_param_p2.cam_info->rCropRzInfo.cac_in_size.width()) {
      tuning_param_p2.cam_info->rCropRzInfo.cac_in_size = tg_size;
    }
  } else {
    tuning_param_p2.cam_info->rReProcSizeInfo.isReProcessResize = false;
    tuning_param_p2.cam_info->rCropRzInfo.sTGout =
        tuning_param_p2.cam_info->rReProcSizeInfo.sTGoutOrigin;
  }

  // Log for AE Info UT/IT
  isphal::v1_0::IspPerframeControl& cam_info = *(tuning_param_p2.cam_info);
  CAT_LOGD(
      "[CAT][ISP_AE_DST] sensor_index:%d imgsysRequestId:%d "
      "camsysRequestId:%d dgnGain:%d hdrIso:%d",
      m_sensor_index, static_cast<int32_t>(pipeFrameNum),
      static_cast<int32_t>(camsysFrmId),
      cam_info.ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain,
      cam_info.ae_info.calc_table.full_ratio);

  // put shading data to input buffer:
  if (retShadingMeta == 0) {
    tuning_param_p2.shading_table =
        (const uint8_t*)(roMeta.shadingRoMeta.array());
    tuning_param_p2.shading_table_size = roMeta.shadingRoMeta.size();
    tuning_param_p2.cam_info->shd_info.data_valid = true;
  }

  if (retShadingWMeta == 0) {
    tuning_param_p2.shading_table_w =
        (const uint8_t*)(roMeta.shadingWRoMeta.array());
  }

  if (retTsfsoMeta == 0) {
    tuning_param_p2.tsfso = (const uint8_t*)(roMeta.tsfsoRoMeta.array());
    tuning_param_p2.tsfso_size = roMeta.tsfsoRoMeta.size();
  }

  // put ltm data to input buffer:
  if (retLtmMeta == 0) {
    tuning_param_p2.ltm_data = (const uint8_t*)(roMeta.ltmRoMeta.array());
    tuning_param_p2.ltm_data_size = roMeta.ltmRoMeta.size();
    tuning_param_p2.ltm_data_valid = true;
  } else {
    tuning_param_p2.ltm_data_valid = false;
  }

  // put ltm data for w path to input buffer:
  if (retLtmWMeta == 0) {
    tuning_param_p2.ltm_data_w = (const uint8_t*)(roMeta.ltmWRoMeta.array());
    tuning_param_p2.ltm_data_size_w = roMeta.ltmWRoMeta.size();
    tuning_param_p2.ltm_data_valid_w = true;
  } else {
    tuning_param_p2.ltm_data_valid_w = false;
  }

  tuning_param_p2.cam_info->multi_frame_bss_index = _multi_frame_bss_index;

  tuning_param_p2.cam_info->summary_ret_err = kISPErr_NoErr;

  if (retGgmInfo == 0 && ggm_info.array()) {
    memcpy(&tuning_param_p2.cam_info->ggm_info, ggm_info.array(),
           sizeof(mtk::isphal::v1_0::IspPerframeControl::_ggm_info));
  }

  IMetadata* appMeta = const_cast<IMetadata*>(control_from_camsys.appMeta);

  MUINT8 i4CapIntent = 0xFF;
  uint8_t tone_map_mode = 0xFF;
  uint8_t edge_mode = 0xFF;
  uint8_t nr_mode = 0xFF;
  int32_t edge_level = 0xFF;
  int32_t saturation_level = 0xFF;
  int32_t feature_hdr10 = 0;
  std::vector<int32_t> custom_features;

  if (appMeta) {
    // burst read for app meta
    if (!tuning_param_stage.imgsys_info[0]->mock_imgsys) {
      int resultAppMeta =
          appMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
            int err = 0;

            err |= entry.readEntry<MUINT8>(MTK_CONTROL_CAPTURE_INTENT,
                                           i4CapIntent);
            err |= entry.readEntry<uint8_t>(MTK_TONEMAP_MODE, tone_map_mode);
            err |= entry.readEntry<uint8_t>(MTK_EDGE_MODE, edge_mode);
            err |= entry.readEntry<uint8_t>(MTK_NOISE_REDUCTION_MODE, nr_mode);

            err |= entry.readEntry<int32_t>(
                MTK_SENSOR_SENSITIVITY,
                tuning_param_p2.cam_info->app_iso_value);

            if (is_capture) {
              err |= entry.readEntries<int32_t>(
                  MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING, custom_features);
            } else {
              err |= entry.readEntries<int32_t>(
                  MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING,
                  custom_features);
            }

            err |= entry.readEntry<int32_t>(MTK_ISP_FEATURE_CONTROL_EDGE_LEVEL,
                                            edge_level);
            err |= entry.readEntry<int32_t>(
                MTK_ISP_FEATURE_CONTROL_SATURATION_LEVEL, saturation_level);

            return err;
          });
    }
  } else {
    HAL_LLSUE1("control_from_camsys appMeta is nullptr");
  }

  if (_feature == -999) {
    switch (i4CapIntent) {
      case MTK_CONTROL_CAPTURE_INTENT_PREVIEW:
      case MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG:
        tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
            .eFeature = NSIspTuning::EFeature_Preview;
        break;

      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD:
      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT:
        tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
            .eFeature = NSIspTuning::EFeature_Video;
        break;

      case MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE:
        // In VSDOF case
        // sometimes P2S in capture frame would not take streaming feature hint
        // use P1 Feature enum
        break;

      default:
        tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
            .eFeature = NSIspTuning::EFeature_Preview;
        break;
    }

    HAL_LLSUE1("No ISP Feature: CaptureIntent: %d, Default Profile: %d",
               i4CapIntent,
               tuning_param_p2.cam_info->rMapping_Info_with_sys_info
                   .mapping_info.eFeature);
  } else {
    if (_feature >= EFeature_NUM) {
      HAL_LLSUE1("Feature:(%ld) exceeds max num of feature(%d)", _feature,
                 EFeature_NUM);
    } else {
      tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eFeature = static_cast<NSIspTuning::EFeature_T>(_feature);
    }
  }

  if (custom_features.size() > 0 && custom_features.at(0) != -999) {
    tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
        .eCustomFeature =
        static_cast<NSIspTuning::ECustomFeature_T>(custom_features.at(0));
  } else {
    tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
        .eCustomFeature = NSIspTuning::ECustomFeature_OFF;
  }

  if (custom_features.size() > 1 && custom_features.at(1) != -999) {
    tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
        .eCustomFeature2 =
        static_cast<NSIspTuning::ECustomFeature2_T>(custom_features.at(1));
  } else {
    tuning_param_p2.cam_info->rMapping_Info_with_sys_info.mapping_info
        .eCustomFeature2 = NSIspTuning::ECustomFeature2_OFF;
  }

  tuning_param_p2.camsys_history.tone_map_mode = tone_map_mode;
  tuning_param_p2.camsys_history.edge_mode = edge_mode;
  tuning_param_p2.camsys_history.nr_mode = nr_mode;

  if (streaming_feature & NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_VSDOF)
    tuning_param_p2.cam_info->vsdof_enable = true;
  else
    tuning_param_p2.cam_info->vsdof_enable = false;
  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                "streaming_feature(%ld), vsdof(%d)", streaming_feature,
                tuning_param_p2.cam_info->vsdof_enable);

  if (tone_map_mode == MTK_TONEMAP_MODE_CONTRAST_CURVE) {
    tuning_param_p2.cam_info->tone_map_mode = isphal::v1_0::kToneMapModeMaual;
    queryToneMapCurve(control_from_camsys, *(tuning_param_p2.cam_info));
  }

  if ((edge_mode == MTK_EDGE_MODE_OFF) ||
      (edge_mode == MTK_EDGE_MODE_ZERO_SHUTTER_LAG))
    tuning_param_p2.cam_info->edge_mode = isphal::v1_0::kEdgeModeOff;

  mtk::isphal::Size tSize(targetSize.w, targetSize.h);
  tuning_param_p2.cam_info->rCropRzInfo.targetSize = tSize;

  tuning_param_p2.capture_mode =
      (i4CapIntent == MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT ||
       i4CapIntent == MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG ||
       i4CapIntent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE)
          ? isphal::v1_0::kCaptureModeNormal
          : isphal::v1_0::kCaptureModeNone;

  tuning_param_p2.cam_info->edge_level = edge_level;
  tuning_param_p2.cam_info->saturation_level = saturation_level;

  /****************************
   *    NDD
   ****************************/

  if (m_ndd && m_ndd->is_enable_ndd()) {
    // update input
    NddData ndd_data;
    eCategory category;
    m_ndd->query_ndd_info(*(control_from_camsys.halMeta), category, ndd_data);
    ndd_data.sensorId = static_cast<eSensorId>(m_sensor_index);
    ndd_data.sttId = ndd_data.frameNo;
    tuning_param_p2.cam_info->rNdd_info.ndd_data = ndd_data;
    tuning_param_p2.cam_info->rNdd_info.ndd_category = category;
  }

  /****************************
   *    Scenario Recorder
   ****************************/
  tuning_param_p2.cam_info->sr_para.enable = m_i4RecorderEnable;
  if (m_i4RecorderEnable == 1) {
    tuning_param_p2.cam_info->sr_para.pHalMeta = control_from_camsys.halMeta;
    // decision log
    tuning_param_p2.cam_info->sr_para.decision_param.magicNum =
        static_cast<uint32_t>(tuning_param_p2.cam_info->u8Id);
    tuning_param_p2.cam_info->sr_para.decision_param.staticInfo.sensorId =
        m_sensor_index;
    tuning_param_p2.cam_info->sr_para.decision_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p2.cam_info->sr_para.decision_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
    // execution log
    tuning_param_p2.cam_info->sr_para.result_param.magicNum =
        static_cast<uint32_t>(tuning_param_p2.cam_info->u8Id);
    tuning_param_p2.cam_info->sr_para.result_param.staticInfo.sensorId =
        m_sensor_index;
    tuning_param_p2.cam_info->sr_para.result_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p2.cam_info->sr_para.result_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
  }

  // store history to buffer
  bool store_ret = storePipelineHistory(tuning_param_p2, tuning_statistics);

  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2, "store flag is (%d)", store_ret);

  if (tuning_param_stage.imgsys_info[0]->mock_imgsys) {
    HAL_LLSUD1("Skip check caminfo valid.");
    return true;
  } else {
    return (retCamInfoMeta == 0);
  }
}

bool mtk::ispcf::HalISPAdapterImpBase::parseCamsysReprocMetadata(
    camsysReprocMetadataSet& roMeta,
    const mtk_halisp_metaset& control_from_camsys,
    const bool& is_capture,
    isphal::v1_0::TuningParamP1& tuning_param_p1) {
  // read only caminfo from metadata
  const isphal::v1_0::IspPerframeControl* pCaminfoBuf = NULL;
  const isphal::v1_0::IspReadOnlyControl* pCaminfoBuf_3a = NULL;

  int retCamInfoMeta = -1, retCamInfoRoMeta = -1, retShadingMeta = -1;
  int retLtmMeta = -1;
  int retLtmWMeta = -1;
  int retRawResize = -1;
  IMetadata::Memory pCaminfoMeta;
  MSize rawResize;

  IMetadata* halMeta = const_cast<IMetadata*>(control_from_camsys.halMeta);

  int64_t _feature = -999;

  uint8_t _quadratic_remosaic = 0;

  if (halMeta) {
    // burst read for hal meta
    int resultHalMeta =
        halMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
          retCamInfoMeta = entry.readEntry<IMetadata::Memory>(
              MTK_PROCESSOR_CAMINFO, pCaminfoMeta);
          retCamInfoRoMeta = entry.readEntry<IMetadata::Memory>(
              MTK_PROCESSOR_CAMINFO_RO, roMeta.caminfoRoMeta);
          retShadingMeta = entry.readEntry<IMetadata::Memory>(
              MTK_LSC_TBL_DATA, roMeta.shadingRoMeta);
          retLtmMeta = entry.readEntry<IMetadata::Memory>(MTK_LTM_DATA,
                                                          roMeta.ltmRoMeta);
          retLtmWMeta = entry.readEntry<IMetadata::Memory>(MTK_LTM_DATA_W,
                                                           roMeta.ltmWRoMeta);
          retRawResize =
              entry.readEntry<MSize>(MTK_ISP_OFFLINE_INPUT_RAW_SIZE, rawResize);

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

          err |= entry.readEntry<uint8_t>(MTK_HAL_REQUEST_ISP_REMOSAIC_MODE,
                                          _quadratic_remosaic);

          err |= entry.readEntry<MINT32>(
              MTK_HAL_REQUEST_INDEX_BSS,
              tuning_param_p1.cam_info->multi_frame_bss_index);

          return err;
        });
  } else {
    HAL_LLSUE1("control_from_camsys halmeta is nullptr");
  }

  if (retCamInfoMeta == 0) {
    pCaminfoBuf =
        (const isphal::v1_0::IspPerframeControl*)(pCaminfoMeta.array());
  }

  if (retCamInfoRoMeta == 0) {
    pCaminfoBuf_3a =
        (const isphal::v1_0::IspReadOnlyControl*)(roMeta.caminfoRoMeta.array());
  }

  if (m_ndd && m_ndd->is_enable_ndd()) {
    tuning_param_p1.is_need_exif |= 1;
  }
  // update backup caminfo in result pool, and copy them to pCaminfoBuf
  {
    std::lock_guard<std::mutex> lock(g_backup_caminfo_lock);
    backup_caminfo_t& backup_caminfo = gMultitonBackupCaminfo[m_sensor_index];
    // Restore caminfo
    if (pCaminfoBuf == NULL && backup_caminfo.valid) {
      // update backup caminfo in result pool by current status
      backup_caminfo.caminfo.rCropRzInfo.sTGout =
          m_P1CamInfo.rCropRzInfo.sTGout;
      backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info
          .eSensorMode =
          m_P1CamInfo.rMapping_Info_with_sys_info.mapping_info.eSensorMode;

      backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info.eFeature =
          tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
              .eFeature;
      backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info.eStage =
          tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
              .eStage;
      backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info
          .eCustomFeature =
          tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
              .eCustomFeature;
      backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info
          .eSensorFeature =
          tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
              .eSensorFeature;

      HAL_LLSUD1(
          "Restore caminfo,mode(%d)/feature(%d)/FrmId(%#lx)"
          "/FrameNo(%u)/TG(%lu,%lu)",
          backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info
              .eSensorMode,
          backup_caminfo.caminfo.rMapping_Info_with_sys_info.mapping_info
              .eFeature,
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
  }
  if (pCaminfoBuf) {
    ::memcpy(tuning_param_p1.cam_info, pCaminfoBuf,
             sizeof(isphal::v1_0::IspPerframeControl));
  }

  // put ready only to input buffer
  if (pCaminfoBuf_3a) {
    ::memcpy(tuning_param_p1.cam_info_3a, pCaminfoBuf_3a,
             sizeof(isphal::v1_0::IspReadOnlyControl));
  }

  // put shading data to input buffer:
  if (retShadingMeta == 0) {
    tuning_param_p1.shading_table =
        (const uint8_t*)(roMeta.shadingRoMeta.array());
    tuning_param_p1.shading_table_size = roMeta.shadingRoMeta.size();
    tuning_param_p1.cam_info->shd_info.data_valid = true;
  }

  // set TG to resize size
  if (retRawResize == 0) {
    mtk::isphal::Size tg_size(rawResize.w, rawResize.h);
    tuning_param_p1.cam_info->rReProcSizeInfo.isReProcessResize = true;
    tuning_param_p1.cam_info->rCropRzInfo.sTGout = tg_size;
    if (rawResize.w != 0 &&
        rawResize.w <
            tuning_param_p1.cam_info->rCropRzInfo.cac_in_size.width()) {
      tuning_param_p1.cam_info->rCropRzInfo.cac_in_size = tg_size;
    }
  } else {
    tuning_param_p1.cam_info->rReProcSizeInfo.isReProcessResize = false;
    tuning_param_p1.cam_info->rCropRzInfo.sTGout =
        tuning_param_p1.cam_info->rReProcSizeInfo.sTGoutOrigin;
  }
  // put ltm data to input buffer:
  if (retLtmMeta == 0) {
    tuning_param_p1.ltm_data = (const uint8_t*)(roMeta.ltmRoMeta.array());
    tuning_param_p1.ltm_data_size = roMeta.ltmRoMeta.size();
    tuning_param_p1.ltm_data_valid = true;
  } else {
    tuning_param_p1.ltm_data_valid = false;
  }

  // put ltm data for w path to input buffer:
  if (retLtmWMeta == 0) {
    tuning_param_p1.ltm_data_w = (const uint8_t*)(roMeta.ltmWRoMeta.array());
    tuning_param_p1.ltm_data_size_w = roMeta.ltmWRoMeta.size();
    tuning_param_p1.ltm_data_valid_w = true;
  } else {
    tuning_param_p1.ltm_data_valid_w = false;
  }

  tuning_param_p1.cam_info->crm_enable =
      (_quadratic_remosaic == MTK_ISPRM_MODE_P1_APPLY);

  tuning_param_p1.cam_info->hwhdr_info.i4fus_num = 0;
  tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
      .eSensorFeature = ESensorFeature_OFF;

  IMetadata* appMeta = const_cast<IMetadata*>(control_from_camsys.appMeta);

  MUINT8 i4CapIntent = 0xFF;
  uint8_t tone_map_mode = 0xFF;
  std::vector<int32_t> custom_features;
  int32_t contrast_level = 0xFF;

  if (appMeta) {
    // burst read for app meta
    int resultAppMeta =
        appMeta->burstRead([&](const IMetadata::BurstEntry& entry) {
          int err = 0;

          err |=
              entry.readEntry<MUINT8>(MTK_CONTROL_CAPTURE_INTENT, i4CapIntent);

          err |= entry.readEntry<uint8_t>(MTK_TONEMAP_MODE, tone_map_mode);

          if (is_capture) {
            err |= entry.readEntries<int32_t>(
                MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING, custom_features);
          } else {
            err |= entry.readEntries<int32_t>(
                MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING, custom_features);
          }

          err |= entry.readEntry<int32_t>(
              MTK_ISP_FEATURE_CONTROL_CONTRAST_LEVEL, contrast_level);

          return err;
        });
  } else {
    HAL_LLSUE1("control_from_camsys appMeta is nullptr");
  }

  if (_feature == -999) {
    switch (i4CapIntent) {
      case MTK_CONTROL_CAPTURE_INTENT_PREVIEW:
      case MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG:
        tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
            .eFeature = NSIspTuning::EFeature_Preview;
        break;

      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD:
      case MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT:
        tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
            .eFeature = NSIspTuning::EFeature_Video;
        break;

      default:
        tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
            .eFeature = NSIspTuning::EFeature_Preview;
        break;
    }

    HAL_LLSUE1("No ISP Feature: CaptureIntent: %d, Default Profile: %d",
               i4CapIntent,
               tuning_param_p1.cam_info->rMapping_Info_with_sys_info
                   .mapping_info.eFeature);
  } else {
    if (_feature >= EFeature_NUM) {
      HAL_LLSUE1("Feature:(%ld) exceeds max num of feature(%d)", _feature,
                 EFeature_NUM);
    } else {
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eFeature = static_cast<NSIspTuning::EFeature_T>(_feature);
    }
  }

  if (custom_features.size() > 0 && custom_features.at(0) != -999) {
    tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
        .eCustomFeature =
        static_cast<NSIspTuning::ECustomFeature_T>(custom_features.at(0));
  } else {
    tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
        .eCustomFeature = NSIspTuning::ECustomFeature_OFF;
  }

  if (custom_features.size() > 1 && custom_features.at(1) != -999) {
    tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
        .eCustomFeature2 =
        static_cast<NSIspTuning::ECustomFeature2_T>(custom_features.at(1));
  } else {
    tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
        .eCustomFeature2 = NSIspTuning::ECustomFeature2_OFF;
  }

  if (tone_map_mode == MTK_TONEMAP_MODE_CONTRAST_CURVE) {
    tuning_param_p1.cam_info->tone_map_mode = isphal::v1_0::kToneMapModeMaual;
    queryToneMapCurve(control_from_camsys, *tuning_param_p1.cam_info);
  }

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

  if (m_ndd && m_ndd->is_enable_ndd()) {
    // update input
    NddData ndd_data;
    eCategory category;
    m_ndd->query_ndd_info(*(control_from_camsys.halMeta), category, ndd_data);
    ndd_data.sensorId = static_cast<eSensorId>(m_sensor_index);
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
        m_sensor_index;
    tuning_param_p1.cam_info->sr_para.decision_param.staticInfo.moduleId =
        NSCam::Utils::ULog::MOD_HALISP_REQUEST;
    tuning_param_p1.cam_info->sr_para.decision_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
    // execution log
    tuning_param_p1.cam_info->sr_para.result_param.magicNum =
        static_cast<uint32_t>(tuning_param_p1.cam_info->u8Id);
    tuning_param_p1.cam_info->sr_para.result_param.staticInfo.sensorId =
        m_sensor_index;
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
  int snprintfRet =
      snprintf(outName, sizeof(outName),
               "/data/vendor/camera_dump/feature_%ld_stage_%ld_size_%ld.%s",
               feature, stage, dumpSize, name);
  if (snprintfRet < 0) {
    HAL_LLE1("snprintfRet(%d) < 0", snprintfRet);
  }
  pFile = fopen(outName, "wb");
  if (pFile != NULL) {
    if (fwrite(reinterpret_cast<void*>(dumpPtr), dumpSize, 1, pFile) != 1) {
      HAL_LLE1(
          "fwrite for imgsys_statistics fail. "
          "(addr:%" PRIiPTR ", size:%lu)",
          dumpPtr, dumpSize);
    }
    if (fclose(pFile) < 0) {
      HAL_LLE1("fclose return negative result.");
    }
  } else {
    HAL_LLE1("can not fopen for imgsys_statistics");
  }
  return true;
}

bool dump_tuning_statistics(
    const int64_t feature,
    const int64_t stage,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics) {
  // 0: disable, 1: mcnr, 2:lpnr
  uint32_t dump_stats = mtk::isphal::GET_PROP("vendor.isp.tune_stat.dump", 0);
  // HAL_LLD1("feature:%ld(mcnr:%d/lpnr:%d), "
  //          "stage:%ld, dump_stats_adb:%d",
  //           feature, Comm_EFeature_Preview, Comm_EFeature_Capture_lpnr,
  //           stage, dump_stats);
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
        case mtk::isphal::kISPExtBif_IN_MEMM_MMG_FST: {
          dump_buffer(entry.second, feature, stage, "IN_MEMM_MMG_FST");
        } break;
        case mtk::isphal::kISPExtBif_IN_WPE_BW_INFO: {
          dump_buffer(entry.second, feature, stage, "IN_WPE_BW_INFO");
        } break;
        case mtk::isphal::kISPExtBif_IN_GYRO_MV: {
          dump_buffer(entry.second, feature, stage, "IN_GYRO_MV");
        } break;
        case mtk::isphal::kISPExtBif_IN_EIS_MV: {
          dump_buffer(entry.second, feature, stage, "IN_EIS_MV");
        } break;
        case mtk::isphal::kISPExtBif_IN_WARP_MAP_X: {
          dump_buffer(entry.second, feature, stage, "IN_WARP_MAP_X");
        } break;
        case mtk::isphal::kISPExtBif_IN_WARP_MAP_Y: {
          dump_buffer(entry.second, feature, stage, "IN_WARP_MAP_Y");
        } break;
        case mtk::isphal::kISPExtBif_IN_CSMCSO: {
          dump_buffer(entry.second, feature, stage, "IN_CSMCSO");
        } break;
        case mtk::isphal::kISPExtBif_IN_STREAMING_CSMCSO: {
          dump_buffer(entry.second, feature, stage, "IN_STREAMING_CSMCSO");
        } break;
        case mtk::isphal::kISPExtBif_IN_AI_CAPTURE_INFO: {
          dump_buffer(entry.second, feature, stage, "IN_AI_CAPTURE_INFO");
        } break;
        case mtk::isphal::kISPExtBif_IN_AI_STREAMING_INFO: {
          dump_buffer(entry.second, feature, stage,
                      "IN_AI_COLOR_STREAMING_INFO");
        } break;
        case mtk::isphal::kISPExtBif_OUT_FWME_FST: {
          dump_buffer(entry.second, feature, stage, "OUT_FWME_FST");
        } break;
        case mtk::isphal::kISPExtBif_OUT_MEMM_MMG_FST: {
          dump_buffer(entry.second, feature, stage, "OUT_MEMM_MMG_FST");
        } break;
        case mtk::isphal::kISPExtBif_OUT_FWMM_MIL: {
          dump_buffer(entry.second, feature, stage, "OUT_FWMM_MIL");
        } break;
        case mtk::isphal::kISPExtBif_OUT_CSMCI: {
          dump_buffer(entry.second, feature, stage, "OUT_CSMCI");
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
  camsysReprocMetadataSet roMeta = {};

  isphal::v1_0::TuningParamP1 tuning_param_p1 = {};
  isphal::v1_0::ReturnParamP1 result_p1 = {};
  result_p1.exif.data.resize(isphal::v1_0::ISP_EXIF_SIZE);

  mtk::isphal::v1_0::IspPerframeControl empty_camInfo;
  mtk::isphal::v1_0::IspReadOnlyControl empty_camInfo_3a;

  // this will be replace in parseCamsysReprocMetadata
  tuning_param_p1.cam_info = &empty_camInfo;
  tuning_param_p1.cam_info_3a = &empty_camInfo_3a;

  // put reprocessing tuning_data to tuning_data_reproc
  result_p1.tuning_data = &tuning_data;

  // setup metadata part
  bool parse_ret = true;

  parse_ret &= parseCamsysReprocMetadata(roMeta, control_from_camsys,
                                         isActionCapture(tuning_control.action),
                                         tuning_param_p1);

  // setup struct part
  parse_ret &= parseCamSysBriefPart(tuning_control, *tuning_param_p1.cam_info);

  setupCamsysSelectInfo(tuning_data, result_p1, *tuning_param_p1.cam_info);

  // key different to camsys original flow
  tuning_param_p1.cam_info->is_camsys_reprocess = true;
  // rConfigInfo.direct_yuv_path;
  tuning_param_p1.cam_info->p1_yuv_port = 0x0111;
  tuning_param_p1.magic_num = tuning_param_p1.cam_info->u8Id;

  HAL_LLSUD1(
      "[CamsysIn] reproc magic_num(%u) "
      "P1 Meta: VA(%ld), FD(%d), buf size (%lu)"
      "(f,s,c,fs) = (%d, %d, %d, %d) "
      "i4fus_num(%d) support_exp_num(%d) "
      "crm(%d), ccm mode(%d) "
      "ccm matrix (%.2f,%.2f,%.2f)(%.2f,%.2f,%.2f)(%.2f,%.2f,%.2f) "
      "is_need_exif(%d) testSensorPatternMode(%d) contrast_level(%d)"
      "cac in size(%lu, %lu)",
      static_cast<uint32_t>(tuning_param_p1.cam_info->u8Id),
      result_p1.tuning_data->p1_meta_buffer.getVa(),
      result_p1.tuning_data->p1_meta_buffer.getFd(),
      result_p1.tuning_data->p1_meta_buffer.getBufferSize(),
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eFeature,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info.eStage,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eCustomFeature,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eSensorFeature,
      tuning_param_p1.cam_info->hwhdr_info.i4fus_num,
      tuning_param_p1.cam_info->hwhdr_info.u4support_exp_num,
      tuning_param_p1.cam_info->crm_enable, m_u1ColorCorrectMode,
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
      tuning_param_p1.cam_info->contrast_level,
      tuning_param_p1.cam_info->rCropRzInfo.cac_in_size.width(),
      tuning_param_p1.cam_info->rCropRzInfo.cac_in_size.height());

  NSCam::IMetadata rexifMeta;
  NSCam::IMetadata::Memory rpdbgIsp;

  setupCamsysExifRequire(control_from_camsys, tuning_param_p1, result_p1,
                         resultMeta, rexifMeta, rpdbgIsp);

  if (parse_ret || (gMultitonBackupCaminfo[m_sensor_index].valid == true) ||
      (tuning_control.update_mode == isphal::kIspUpdateModeWithoutHistory)) {
    i4Ret = (m_pHalisp->getCamSysMetaTuning(&tuning_param_p1, &result_p1) == 0)
                ? true
                : false;
  } else {
    HAL_LLSUE1("NG (no caminfo)");
    i4Ret = false;
  }  // end of caminfo null check

  // Camsys reproc plugin
  int32_t feature = tuning_param_p1.cam_info->rMapping_Info_with_sys_info
                        .mapping_info.eFeature;
  m_pPluginNotifier->doAllCamSysReprocPostProc(control_from_camsys,
                                               control_imgsys, tuning_control,
                                               tuning_data, feature);

  retrieveVpuoSelectInfo(&result_p1);

  int32_t odt_ret = 0;

  odt_ret = OdtMetaBuffer(
      (uint32_t)eModule::kMETA_P1,
      static_cast<uint32_t>(tuning_param_p1.magic_num),
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info.eStage,
      0, tuning_param_p1.cam_info->rNdd_info,
      reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
      m_bufferInfo.camsys_meta_size);

  odt_ret |= OdtMetaBuffer(
      (uint32_t)eModule::kLSC, static_cast<uint32_t>(tuning_param_p1.magic_num),
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info.eStage,
      0, tuning_param_p1.cam_info->rNdd_info,
      reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa() +
                              m_bufferInfo.camsys_lsci_offset),
      m_bufferInfo.lsci_size);

  int32_t ndd_ret = 0;
  ndd_ret = dumpISPNDD(
      (uint32_t)eModule::kMETA_P1, tuning_param_p1.cam_info->rNdd_info,
      reinterpret_cast<void*>(result_p1.tuning_data->p1_meta_buffer.getVa()),
      m_bufferInfo.camsys_meta_size);

  HAL_LLSUD2_IF((odt_ret == 0 || ndd_ret == 0), "ODT(%d), NDD(%d) is active",
                odt_ret, ndd_ret);

  if (resultMeta) {
    updateCamsysExif2Metadata(tuning_param_p1, result_p1, rexifMeta, rpdbgIsp,
                              resultMeta);
  } else {
    HAL_LLSUD1("There is no resultMeta from MW.");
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

    tuning_control.stage = NSIspTuning::EStage_P1;

    isphal::size imgSize = {};

    std::vector<int> memory_buf;

    mtk_isp_buf_info bufferInfo;

    queryISPBufferInfo(&bufferInfo, imgSize);

    NSCam::vectorFastResize<int>(bufferInfo.camsys_meta_size, memory_buf);

    mtk::isphal::Buffer p1_meta(reinterpret_cast<intptr_t>(memory_buf.data()),
                                0, 0, memory_buf.size());

    tuning_data.p1_meta_buffer = p1_meta;

    getCamSysReprocMetaTuning(control_from_camsys, control_from_camsys,
                              tuning_control, tuning_data, resultMeta);
  }

  bool i4Ret = false;

  // share buffer to metadata
  pipelineMetadataSet roMeta = {};

  isphal::v1_0::TuningParamDip tuning_param_p2 = {};
  isphal::v1_0::TuningParamStage tuning_param_stage = {};
  isphal::v1_0::ReturnParamDip result_p2;
  tuning_param_stage.tuning_stat.push_back(&tuning_statistics);
  tuning_param_stage.is_bs.push_back(false);
  result_p2.tuning_data.push_back(&tuning_data);

  std::vector<PerStageControlDescriptor> perStageDesc;

  bool stage_control_ret = m_stage_ctrl_handler.getControlList(1, perStageDesc);

  HAL_LLSUD2_IF((m_i4LogEn & HALISP_LOG_GET_P2) || (stage_control_ret == false),
                "stage control pool status is (%u)",
                m_stage_ctrl_handler.getDataSize());

  if (stage_control_ret == false) {
    return -2;
  }

  // tuning_param_p2.imgsys_info.emplace_back();
  perStageDesc[0].control->init();
  tuning_param_stage.imgsys_info.push_back(perStageDesc[0].control);

  mtk::isphal::v1_0::IspImgSysControl& imgsys_info =
      *tuning_param_stage.imgsys_info.back();
  imgsys_info.mock_imgsys = tuning_control.mock || (imgsys_mock_en != 0);

  bool caminfo_ready = false;
  caminfo_ready = checkPipelineHistory(tuning_statistics, tuning_param_p2);

  // setup metadata part
  bool parse_ret = true;
  int32_t camsysFrmId = -1;

  // At least one command to parse
  std::vector<PerFrameControlDescriptor> perFrameDesc;
  if (caminfo_ready == false || tuning_param_p2.cam_info == nullptr) {
    bool frame_control_ret =
        m_frame_ctrl_handler.getControlList(1, perFrameDesc);

    HAL_LLSUD2_IF(
        (m_i4LogEn & HALISP_LOG_GET_P2) || (frame_control_ret == false),
        "frame control pool status is (%u), control addr is (%p)",
        m_frame_ctrl_handler.getDataSize(), perFrameDesc[0].control);

    if (frame_control_ret == false) {
      return -2;
    }

    tuning_param_p2.cam_info = perFrameDesc[0].control;

    parse_ret &= parsePipelineMetadata(
        roMeta, control_from_camsys, isActionCapture(tuning_control.action),
        tuning_statistics, tuning_param_p2, tuning_param_stage, camsysFrmId);
  } else {
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                  "[caminfo] addr on History is %p", tuning_param_p2.cam_info);
  }

  // pre-processing for plugin
  std::vector<
      std::pair<std::string,
                std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>>
      buf_list_in;
  uint32_t feature = tuning_param_p2.cam_info->rMapping_Info_with_sys_info
                         .mapping_info.eFeature;
  bool plugin_ret1 = m_pPluginNotifier->doAllImgSysPreproc(
      control_from_camsys, control_imgsys, tuning_control, tuning_statistics,
      *result_p2.tuning_data[0], buf_list_in, feature);

  if (plugin_ret1) {
    HAL_LLSUD1("There are some plugin available for pre-processing");

    for (auto& plugin : buf_list_in) {
      for (auto& el : plugin.second) {
        uint32_t* p_buf = reinterpret_cast<uint32_t*>(el.second.getVa());

        if (p_buf != NULL) {
          HAL_LLSUD1("feature %s, type %d, pBuf %p, input buffer[0] %d",
                     plugin.first.c_str(), el.first, p_buf, p_buf[0]);
          // special bit setting for AINR or customer's flow
          if (el.first == kISPPLUGIN_BIT_INFO) {
            auto bit_info =
                reinterpret_cast<mtk::isphal::v1_0::SpecialBitInfo*>(p_buf);
            tuning_param_p2.bit_info = *bit_info;
          }
          if (el.first == kISPPLUGIN_C3D_TBL_CUSTOM) {
            auto c3d_tbl_custom_enable =
                reinterpret_cast<int*>(p_buf);
            tuning_param_p2.c3d_tbl_custom_enable =
              *c3d_tbl_custom_enable;
            HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
              "c3d_tbl_custom_enable(%d)",
              tuning_param_p2.c3d_tbl_custom_enable);
          }
        } else {
          HAL_LLSUD1("feature %s, type %d, pBuf %p", plugin.first.c_str(),
                     el.first, p_buf);
        }
      }
    }
  }

  dump_tuning_statistics(tuning_param_p2.cam_info->rMapping_Info_with_sys_info
                             .mapping_info.eFeature,
                         tuning_control.stage, tuning_statistics);
  parse_ret &=
      parseImgSysMetadata(control_imgsys, *tuning_param_stage.imgsys_info[0]);

  // setup struct part
  parse_ret &= parseImgSysBriefPart(tuning_control, *result_p2.tuning_data[0],
                                    *tuning_param_stage.imgsys_info[0]);

  // mix camsys meta and imgsys meta together
  parse_ret &= mixMetadataParseResult(
      isActionCapture(tuning_control.action), tuning_param_p2.is_need_exif,
      tuning_param_p2.camsys_history, *(tuning_param_p2.cam_info),
      *tuning_param_stage.imgsys_info[0]);

  if (m_i4LogEn & HALISP_LOG_DEFAULT)
    printImgsysParseResult(
        isActionCapture(tuning_control.action), tuning_param_p2.is_need_exif,
        tuning_param_p2.camsys_history, *(tuning_param_p2.cam_info),
        tuning_param_stage.imgsys_info, tuning_param_p2.pModulesCtrl,
        camsysFrmId);

  NSCam::IMetadata rexifMeta;
  NSCam::IMetadata::Memory rpdbgIsp, p3ADbg;

  setupImgsysExifRequire(control_from_camsys, tuning_param_p2, result_p2,
                         resultMeta, rexifMeta, rpdbgIsp, p3ADbg);
  if (parse_ret || (gMultitonBackupCaminfo[m_sensor_index].valid == true) ||
      (tuning_control.update_mode == isphal::kIspUpdateModeWithoutHistory)) {
    i4Ret = (m_pHalisp->getImgSysMetaTuning(
                 &tuning_param_p2, &tuning_param_stage, &result_p2) == 0)
                ? true
                : false;
  } else {
    HAL_LLSUE1("NG (no caminfo)");
    i4Ret = false;
  }  // end of caminfo null check

  // flush ion buffer here to workaround
  if (ionBufferFlush(result_p2) == false)
    i4Ret = false;

  // post-processing for plugin
  bool plugin_ret2 = m_pPluginNotifier->doAllImgSysPostProc(
      control_from_camsys, control_imgsys, tuning_control, tuning_statistics,
      *result_p2.tuning_data[0], result_p2.exif,
      *tuning_param_stage.imgsys_info[0]);

  if (plugin_ret2) {
    HAL_LLSUD1("There are some plugin available for post-processing");
  }

  int32_t odt_ret = 0;
  odt_ret = OdtMetaBuffer(
      (uint32_t)eModule::kMETA_P2,
      static_cast<uint32_t>(tuning_param_p2.cam_info->u8Id),
      tuning_param_stage.imgsys_info[0]
          ->rMapping_Info_with_sys_info.mapping_info.eStage,
      tuning_param_p2.cam_info->multi_frame_bss_index,
      tuning_param_stage.imgsys_info[0]->rNdd_info,
      reinterpret_cast<void*>(result_p2.tuning_data[0]->p2_meta_buffer.getVa()),
      result_p2.meta_size);

  int32_t ndd_ret = 0;
  ndd_ret = dumpISPNDD(
      (uint32_t)eModule::kMETA_P2, tuning_param_stage.imgsys_info[0]->rNdd_info,
      reinterpret_cast<void*>(result_p2.tuning_data[0]->p2_meta_buffer.getVa()),
      result_p2.meta_size);

  // debug info
  int32_t ndd_isp_info_ret = -2;
  if (result_p2.exif.valid) {
    // dump isp info
    ndd_isp_info_ret = dumpISPInfo(tuning_param_stage.imgsys_info[0]->rNdd_info,
                                   tuning_param_p2.exif_3a, result_p2.exif);
  }

  HAL_LLSUD2_IF((odt_ret == 0 || ndd_ret == 0 || ndd_isp_info_ret == 0),
                "ODT(%d), NDD(%d, %d) is active", odt_ret, ndd_ret,
                ndd_isp_info_ret);

  if (resultMeta) {
    updateImgsysExif2Metadata(tuning_param_p2, result_p2, rexifMeta, rpdbgIsp,
                              resultMeta);
    if (tuning_control.update_meta && resultMeta->appMeta) {
      updateCamInfo2Metadata(*tuning_param_p2.cam_info, resultMeta);
      updateResult2Metadata(control_from_camsys, tuning_param_p2, result_p2,
                            tuning_param_stage, resultMeta);
    }
  } else {
    HAL_LLSUD1("There is no resultMeta from MW.");
  }

  updatePipelineMetadata(tuning_param_p2, tuning_param_stage, tuning_statistics,
                         control_from_camsys);

  int return_code = tuning_param_p2.cam_info->summary_ret_err;

  m_frame_ctrl_handler.releaseControlList(perFrameDesc);

  m_stage_ctrl_handler.releaseControlList(perStageDesc);

  if (i4Ret) {
    return return_code;
  } else {
    return i4Ret;
  }
}

bool mtk::ispcf::HalISPAdapterImpBase::parseCamSysBriefPart(
    const mtk::isphal::IspTuningControl& tuning_control,
    mtk::isphal::v1_0::IspPerframeControl& cam_info) {
  auto stage = static_cast<NSIspTuning::EStage_T>(tuning_control.stage);

  // replace with correct stage
  cam_info.rMapping_Info_with_sys_info.mapping_info.eStage = stage;
  cam_info.rMapping_Info_with_sys_info.mapping_info.eAction =
      (EAction_T)tuning_control.action;

  /****************************
   *    Scenario Recorder
   ****************************/
  if (m_ndd) {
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
    bool /* is_capture */,
    bool /* is_need_exif */,
    const isphal::v1_0::HalIspInputSetup& camsys_working_variable,
    mtk::isphal::v1_0::IspPerframeControl& cam_info,
    mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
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

  bool bFinal_nr_mode = (MBOOL)imgsys_info.nr_mode;

  imgsys_info.nr_mode =
      (bFinal_nr_mode == 0)
          ? isphal::v1_0::kNoiseReductionModeOn
          : isphal::v1_0::kNoiseReductionModeOff;  // Disable NR if byPassNR
                                                   // or mode off

  // copy caminfo
  imgsys_info.rMapping_Info_with_sys_info =
      cam_info.rMapping_Info_with_sys_info;
  imgsys_info.rNdd_info = cam_info.rNdd_info;
  imgsys_info.sr_para = cam_info.sr_para;

  // replace with correct stage
  imgsys_info.rMapping_Info_with_sys_info.mapping_info.eStage =
      static_cast<NSIspTuning::EStage_T>(imgsys_info.stage);
  imgsys_info.rMapping_Info_with_sys_info.mapping_info.eAction =
      static_cast<NSIspTuning::EAction_T>(imgsys_info.action);

  /****************************
   *    Scenario Recorder
   ****************************/
  if (m_ndd) {
    imgsys_info.rNdd_info.ndd_data.stage = imgsys_info.stage;
    imgsys_info.rNdd_info.ndd_data.action = imgsys_info.action;
    if (imgsys_info.capture_iso_type == isphal::v1_0::kP2_ISO_TYPE_ME) {
      imgsys_info.rNdd_info.ndd_data.sensorExp = eSensorExp::kMIDEXP;
    } else if (imgsys_info.capture_iso_type == isphal::v1_0::kP2_ISO_TYPE_SE) {
      imgsys_info.rNdd_info.ndd_data.sensorExp = eSensorExp::kSHTEXP;
    }
  }

  /****************************
   *    Scenario Recorder
   ****************************/
  if (m_i4RecorderEnable == 1) {
    imgsys_info.sr_para.result_param.stageId = imgsys_info.stage;
  }

  HAL_LLSUD2_IF(
      m_i4DbCheckLogEn,
      "[CAT][ISP][DB_CHECK][P2] magic_num:%lu i4ZoomRatio_x100:%d "
      "action:%d sensor_mode:%d eFlash:%d targetSize.w:%lu targetSize.h:%lu "
      "eApp:%d eSensorFeature:%d eCustomFeature:%d eFeature:%d eCustom:%d "
      "fgFDEnable:%d",
      cam_info.u8Id, cam_info.i4ZoomRatio_x100, imgsys_info.action,
      cam_info.rMapping_Info_with_sys_info.mapping_info.eSensorMode,
      cam_info.rMapping_Info_with_sys_info.mapping_info.eFlash,
      cam_info.rCropRzInfo.targetSize.width(),
      cam_info.rCropRzInfo.targetSize.height(),
      cam_info.rMapping_Info_with_sys_info.mapping_info.eApp,
      cam_info.rMapping_Info_with_sys_info.mapping_info.eSensorFeature,
      cam_info.rMapping_Info_with_sys_info.mapping_info.eCustomFeature,
      cam_info.rMapping_Info_with_sys_info.mapping_info.eFeature,
      cam_info.rMapping_Info_with_sys_info.mapping_info.eCustom,
      cam_info.fgFDEnable);

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::printImgsysParseResult(
    bool is_capture,
    bool is_need_exif,
    const isphal::v1_0::HalIspInputSetup& camsys_working_variable,
    mtk::isphal::v1_0::IspPerframeControl& cam_info,
    std::vector<mtk::isphal::v1_0::IspImgSysControl*>& imgsys_info_list,
    const uint8_t* pModulesCtrl,
    const int32_t& camsysFrmId) {
  char buff[1024];

  int snprintfRet = snprintf(
      buff, sizeof(buff),
      "[ImgsysIn %u] (idx, dev)=(%d, %d), uId(%lu), "
      "camsysId(%d), Cap(%d), "
      "(tone, edge, nr)=(%d, %d, %d), "
      "exif(%d), bSize (%lu), bssIdx(%d), "
      "roPtr(%p) "
      "sync2A(%d), isSlave(%d), masterSensorID(%d), "
      "edge_level(%d), saturation_level(%d), contrast_level(%d), "
      "forceCalLsc(%d)",
      static_cast<uint32_t>(cam_info.u8Id), m_sensor_index, m_i4SensorDev,
      m_user_id, camsysFrmId, is_capture, camsys_working_variable.tone_map_mode,
      camsys_working_variable.edge_mode, camsys_working_variable.nr_mode,
      is_need_exif, imgsys_info_list.size(), cam_info.multi_frame_bss_index,
      pModulesCtrl, cam_info.rP1SyncInfo.sync_2a_mode,
      cam_info.rP1SyncInfo.slave_p1, cam_info.rP1SyncInfo.master_sensor_idx,
      cam_info.edge_level, cam_info.saturation_level, cam_info.contrast_level,
      imgsys_info_list[0]->forceCalLsc);
  if (snprintfRet < 0) {
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_DEFAULT, "snprintfRet(%d) < 0",
                  snprintfRet);
  }

  std::string buffAsStdStr = buff;

  for (int i = 0; i < imgsys_info_list.size(); i++) {
    char buff2[1024] = "";
    snprintfRet = snprintf(
        buff2, sizeof(buff2),
        "[i=%d] Action(%d), mode(%d) "
        "(f,s,c,fs)=(%d, %d, %d, %d), "
        "(TNR frameIdx, scaleIdx, totalScale)=(%d, %d, %d) "
        "dsMode(%d), frameNum(%d)",
        i, imgsys_info_list[i]->action, imgsys_info_list[i]->tuing_update_mode,
        imgsys_info_list[i]->rMapping_Info_with_sys_info.mapping_info.eFeature,
        imgsys_info_list[i]->rMapping_Info_with_sys_info.mapping_info.eStage,
        imgsys_info_list[i]
            ->rMapping_Info_with_sys_info.mapping_info.eCustomFeature,
        imgsys_info_list[i]
            ->rMapping_Info_with_sys_info.mapping_info.eSensorFeature,
        imgsys_info_list[i]->tnr_fw_config.frameIndex,
        imgsys_info_list[i]->tnr_fw_config.scaleIndex,
        imgsys_info_list[i]->tnr_fw_config.totalScaleNo,
        imgsys_info_list[i]->ds_mode,
        imgsys_info_list[i]->tnr_fw_config.frameTotal);
    if (snprintfRet < 0) {
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_DEFAULT, "snprintfRet(%d) < 0",
                    snprintfRet);
    }

    std::string imgsys_print = buff2;

    if ((buffAsStdStr.size() + imgsys_print.size()) > MTKISPHAL_LOG_LINE_CNT) {
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_DEFAULT, "%s", buffAsStdStr.c_str());

      buffAsStdStr = "[ImgsysIn " +
                     std::to_string(static_cast<uint32_t>(cam_info.u8Id)) + "]";
    }

    buffAsStdStr.append(imgsys_print);
  }

  if (buffAsStdStr.size() > 0)
    HAL_LLSUD1("%s", buffAsStdStr.c_str());

  return true;
}

void mtk::ispcf::HalISPAdapterImpBase::printCamsysParseResult(
    uint64_t frmId,
    uint64_t aaaFrmId,
    MUINT8 i4CapIntent,
    isphal::v1_0::TuningParamP1& tuning_param_p1,
    isphal::v1_0::ReturnParamP1& result_p1) {
  // print result of parsing metadata
  HAL_LLSUD2_IF(
      m_i4LogEn & HALISP_LOG_DEFAULT,
      "[CamsysIn] hardreal FrameNo(%#lx) AaaFrameNo(%#lx ==> %#lx) "
      "magic_num(%d), senIdx(%d), uId(%lu), fgDue(%d) "
      "P1 Meta: VA(%ld), FD(%d), buf size (%lu)"
      "i4CapIntent %u, (f,s,c,fs) = (%d, %d, %d, %d) "
      "i4fus_num(%d) support_exp_num(%d) "
      "crm(%d), ccm mode(%d) "
      "ccm matrix (%.2f,%.2f,%.2f)(%.2f,%.2f,%.2f)(%.2f,%.2f,%.2f) "
      "is_need_exif(%d) testSensorPatternMode(%d) contrast_level(%d)"
      "Cac in size(%d, %d)",
      frmId, m_P1CamInfo.aaaId, aaaFrmId,
      static_cast<uint32_t>(tuning_param_p1.magic_num), m_sensor_index,
      m_user_id, tuning_param_p1.tuning_control.fgDue,
      result_p1.tuning_data->p1_meta_buffer.getVa(),
      result_p1.tuning_data->p1_meta_buffer.getFd(),
      result_p1.tuning_data->p1_meta_buffer.getBufferSize(), i4CapIntent,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eFeature,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info.eStage,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eCustomFeature,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eSensorFeature,
      tuning_param_p1.cam_info->hwhdr_info.i4fus_num,
      tuning_param_p1.cam_info->hwhdr_info.u4support_exp_num,
      tuning_param_p1.cam_info->crm_enable, m_u1ColorCorrectMode,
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
      tuning_param_p1.cam_info->contrast_level,
      tuning_param_p1.tuning_control.cac_in_size.width,
      tuning_param_p1.tuning_control.cac_in_size.height);

  // check mapping info for p1 node/HAL meta, app
  HAL_LLSUD2_IF(
      m_i4DbCheckLogEn,
      "[CAT][ISP][DB_CHECK][P1] magic_num:%lu sensor_mode:%d "
      "eFlash:%d targetSize.w:%lu targetSize.h:%lu eApp:%d eSensorFeature:%d "
      "eCustomFeature:%d eFeature:%d eCustom:%d fgFDEnable:%d",
      tuning_param_p1.cam_info->u8Id,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eSensorMode,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info.eFlash,
      tuning_param_p1.cam_info->rCropRzInfo.targetSize.width(),
      tuning_param_p1.cam_info->rCropRzInfo.targetSize.height(),
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info.eApp,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eSensorFeature,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eCustomFeature,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eFeature,
      tuning_param_p1.cam_info->rMapping_Info_with_sys_info.mapping_info
          .eCustom,
      tuning_param_p1.cam_info->fgFDEnable);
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

      HAL_LLSUW1(
          "please allocate tuning buffer with eImgFmt_ISP_TUNING"
          " at index (%d) instead of format (0x%x)",
          i, buffer_format);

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
  // setup exif & call getImgSysMetaTuning to ihalisp
  // check if need to update exif info
  if (tuning_param_p1.is_need_exif) {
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

    if (rpdbgIsp.size() >= sizeof(AAA_DEBUG_INFO2_T) &&
        rpdbgIsp.size() <= isphal::v1_0::ISP_EXIF_SIZE) {
      // after got p1 debug info
      memcpy(result_p1.exif.data.data(), rpdbgIsp.editArray(),
             rpdbgIsp.size());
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
  // setup exif & call getImgSysMetaTuning to ihalisp
  // check if need to update exif info
  if (tuning_param_p2.is_need_exif) {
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
      tuning_param_p2.exif_3a.data = const_cast<uint8_t*>(p3ADbg.array());
    }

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
      memcpy(rpdbgIsp.editArray(), result_p1.exif.data.data(), rpdbgIsp.size());

      mtk::hal3a::UPDATE_ENTRY_SINGLE(&rexifMeta, MTK_3A_EXIF_DBGINFO_ISP_DATA,
                                      rpdbgIsp);
    }

    if (resultMeta && resultMeta->halMeta) {
      mtk::hal3a::UPDATE_ENTRY_SINGLE(resultMeta->halMeta, MTK_3A_EXIF_METADATA,
                                      rexifMeta);
    } else {
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                    "update exif meta fail resultMeta(%p) ", resultMeta);
      if (resultMeta) {
        HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2, "resultMeta->halMeta(%p)",
                      resultMeta->halMeta);
      }
    }

    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                  "EXIF valid(%d) meta size(%lu)", result_p1.exif.valid,
                  rpdbgIsp.size());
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
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                    "update exif meta fail resultMeta(%p)", resultMeta);
      if (resultMeta) {
        HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2, "resultMeta->halMeta(%p)",
                      resultMeta->halMeta);
      }
    }

    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                  "EXIF valid(%d) meta size(%lu)", result_p2.exif.valid,
                  rpdbgIsp.size());
  }

  return;
}

void mtk::ispcf::HalISPAdapterImpBase::updateCamInfo2Metadata(
    const isphal::v1_0::IspPerframeControl& cam_info,
    mtk_halisp_metaset* resultMeta) {
  // APP Meta
  if (m_i4PerframeUpdateDbgInfo) {
    int32_t GtmCurrGain = 0;
    m_pHalisp->sendIspCtrl(isphal::v1_0::kISPCtrl_HalIsp_GetLCEGain,
                           reinterpret_cast<intptr_t>(&GtmCurrGain),
                           sizeof(GtmCurrGain), 0, 0);

    isphal::v1_0::custom_tnc_gain custTncGain = {};
    m_pHalisp->sendIspCtrl(isphal::v1_0::kISPCtrl_HalIsp_GetCustomTncGain,
                           reinterpret_cast<intptr_t>(&custTncGain),
                           sizeof(custTncGain), 0, 0);

    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                  "[R:%#lx/%d] "
                  "GtmCurrGain(%d) midTncGain(%d) darkTncGain(%d)",
                  cam_info.u8Id, static_cast<int32_t>(cam_info.u8Id),
                  GtmCurrGain, custTncGain.mid_tone_gain,
                  custTncGain.dark_tone_gain);

    std::vector<int32_t> vCustTncGain;
    vCustTncGain.reserve(
        (sizeof(GtmCurrGain) + sizeof(isphal::v1_0::custom_tnc_gain)) /
        sizeof(int32_t));
    vCustTncGain.push_back(GtmCurrGain);
    vCustTncGain.push_back(custTncGain.mid_tone_gain);
    vCustTncGain.push_back(custTncGain.dark_tone_gain);
    resultMeta->appMeta->burstWrite([&](IMetadata::BurstEntry& entry) {
      entry.writeEntries<int32_t>(MTK_3A_FEATURE_ADRC_GAIN_VALUE,
                                  vCustTncGain.data(), vCustTncGain.size());
    });
  }
}

void mtk::ispcf::HalISPAdapterImpBase::updateResult2Metadata(
    const mtk_halisp_metaset& control_from_camsys,
    isphal::v1_0::TuningParamDip& tuning_param_p2,
    isphal::v1_0::ReturnParamDip& result_p2,
    isphal::v1_0::TuningParamStage& tuning_param_stage,
    mtk_halisp_metaset* resultMeta) {
  // update tone map curve to app meta
  if (tuning_param_p2.cam_info->tone_map_mode ==
          isphal::v1_0::kToneMapModeMaual ||
      m_i4PerframeUpdateDbgInfo) {
    mtk::isphal::v1_0::ToneMapCurve& tone_map_curve = result_p2.tone_map_curve;
    int32_t i4NumPt = isphal::v1_0::ISP_TONE_MAP_CURVE_SIZE;
    std::vector<float> pCurveR(tone_map_curve.red,
                               tone_map_curve.red + i4NumPt * 2);
    std::vector<float> pCurveG(tone_map_curve.green,
                               tone_map_curve.green + i4NumPt * 2);
    std::vector<float> pCurveB(tone_map_curve.blue,
                               tone_map_curve.blue + i4NumPt * 2);
    // burst write for app meta
    resultMeta->appMeta->burstWrite([&](IMetadata::BurstEntry& entry) {
      entry.writeEntries<float>(MTK_TONEMAP_CURVE_RED, pCurveR.data(),
                                pCurveR.size());
      entry.writeEntries<float>(MTK_TONEMAP_CURVE_GREEN, pCurveG.data(),
                                pCurveG.size());
      entry.writeEntries<float>(MTK_TONEMAP_CURVE_BLUE, pCurveB.data(),
                                pCurveB.size());
    });
  }
  if (tuning_param_stage.imgsys_info[0]->forceCalLsc) {
    IMetadata::Memory r_lsc_data;
    NS3Av3::IDngInfo* p_dng_info =
        NS3Av3::IDngInfo::getInstance(LOG_TAG, m_sensor_index);
    if (p_dng_info) {
      MUINT8 shading_mode = MTK_SHADING_MODE_OFF;
      MUINT8 shading_map_mode = MTK_STATISTICS_LENS_SHADING_MAP_MODE_OFF;
      IMetadata* appControlMeta =
          const_cast<IMetadata*>(control_from_camsys.appMeta);
      mtk::hal3a::QUERY_ENTRY_SINGLE(*(appControlMeta), MTK_SHADING_MODE,
                                     &shading_mode);
      mtk::hal3a::QUERY_ENTRY_SINGLE(*(appControlMeta),
                                     MTK_STATISTICS_LENS_SHADING_MAP_MODE,
                                     &shading_map_mode);
      HAL_LLSUD1("QUERY shading_mode(%d), shading_map_mode(%d)", shading_mode,
                 shading_map_mode);
      if (shading_map_mode != MTK_STATISTICS_LENS_SHADING_MAP_MODE_OFF) {
        auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
            result_p2.tuning_data[0]->p2_meta_buffer.getVa());
        auto pTable = reinterpret_cast<uint8_t*>(reg_out) +
                      reg_out->lsc_param.lsci_buf.offset;
        ILscTable::RsvdData ratio(reg_out->prot.lsc_t1.LSC_RATIO.bits.LSC_RA00);
        mtk::hal3a::QUERY_ENTRY_SINGLE(*(control_from_camsys.halMeta),
                                       MTK_LSC_TBL_DATA, &r_lsc_data);
        memcpy(r_lsc_data.editArray() + sizeof(ILscTable::Config), &ratio,
               sizeof(ILscTable::RsvdData));
        memcpy(r_lsc_data.editArray() + sizeof(ILscTable::Config) +
                   sizeof(ILscTable::RsvdData),
               pTable, MTK_IMG_LSCI_TABLE_SIZE);
        IMetadata r_dng_meta = {};
        const bool clip1 = (tuning_param_stage.imgsys_info[0]->forceCalLsc ==
                            MTK_CONTROL_CAPTURE_REGEN_SHADING_MAP_ON_CLIP1);
        r_dng_meta = p_dng_info->getShadingMapFromMem(1, r_lsc_data, clip1);
        *(resultMeta->appMeta) += r_dng_meta;
      }
    }
  }
}

void mtk::ispcf::HalISPAdapterImpBase::updatePipelineMetadata(
    const isphal::v1_0::TuningParamDip& tuning_param_p2,
    const isphal::v1_0::TuningParamStage& tuning_param_stage,
    const isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk_halisp_metaset& control_from_camsys) {
  IMetadata* hal_meta = control_from_camsys.halMeta;
  bool is_need_update = false;

  for (int i = 0; i < tuning_param_stage.imgsys_info.size(); i++) {
    if (tuning_param_stage.imgsys_info[i]->is_ggm_recalculate) {
      is_need_update = true;
      break;
    }
  }

  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                "hal_meta(%p) is_need_update(%d)", hal_meta, is_need_update);

  if (is_need_update) {
    ISP_HISTORY_T* pisp_hist = reinterpret_cast<ISP_HISTORY_T*>(
        tuning_statistics.imgsys_hist_buffer.getVa());

    uint32_t ggm_info_size =
        sizeof(mtk::isphal::v1_0::IspPerframeControl::_ggm_info);

    if (pisp_hist && pisp_hist->tuning_param_history.isHistoryValid) {
      // TODO(MTK) : Yang. Protect this CS when batch racing in the future
      isphal::v1_0::TuningParamDip* ptuning_param =
          reinterpret_cast<isphal::v1_0::TuningParamDip*>(
              pisp_hist->tuning_param_history.tuning_param_storage);

      memcpy(&ptuning_param->cam_info->ggm_info,
             &tuning_param_p2.cam_info->ggm_info, ggm_info_size);

      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                    "update ggm to history buffer");
    } else if (hal_meta) {
      NSCam::IMetadata::Memory ggm_info(
          reinterpret_cast<const void*>(&tuning_param_p2.cam_info->ggm_info),
          ggm_info_size);

      hal_meta->burstWrite([&](IMetadata::BurstEntry& entry) {
        entry.writeEntry<IMetadata::Memory>(MTK_ISP_GGM_INFO, ggm_info);
      });
    }
  }
}

int mtk::ispcf::HalISPAdapterImpBase::batchImgSysMetaTuning(
    const mtk_halisp_metaset& control_from_camsys,
    std::vector<mtk_imgsys_halisp_config>& tuning_config_set,
    mtk_halisp_metaset* resultMeta,
    std::shared_ptr<isphal::P2ISPFrameMetadataInfo> meta_info) {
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

  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SETPARAM_P2,
                "metainfo(%p), stageInfo(%p)", meta_info.get(),
                tuning_config_set[batch_index].tuning_data.stageMetaInfo.get());

  // share buffer to metadata
  pipelineMetadataSet roMeta = {};

  isphal::v1_0::TuningParamDip tuning_param_p2 = {};
  isphal::v1_0::TuningParamStage tuning_param_stage = {};
  isphal::v1_0::ReturnParamDip result_p2;

  tuning_param_p2.is_batch = true;

  std::vector<PerStageControlDescriptor> perStageDesc;

  bool stage_control_ret =
      m_stage_ctrl_handler.getControlList(batch_size, perStageDesc);

  HAL_LLSUD2_IF((m_i4LogEn & HALISP_LOG_GET_P2) || (stage_control_ret == false),
                "stage control pool status is (%u)",
                m_stage_ctrl_handler.getDataSize());

  if (stage_control_ret == false) {
    return -2;
  }

  tuning_param_stage.imgsys_info.reserve(batch_size);
  tuning_param_stage.tuning_stat.reserve(batch_size);
  result_p2.tuning_data.reserve(batch_size);

  for (batch_index = 0; batch_index < batch_size; batch_index++) {
    tuning_param_stage.tuning_stat.emplace_back(
        &tuning_config_set[batch_index].tuning_statistics);
    result_p2.tuning_data.emplace_back(
        &tuning_config_set[batch_index].tuning_data);

    // alloc imgsys input for multi-layer
    perStageDesc[batch_index].control->init();
    tuning_param_stage.imgsys_info.emplace_back(
        perStageDesc[batch_index].control);

    mtk::isphal::v1_0::IspImgSysControl& imgsys_info =
        *perStageDesc[batch_index].control;

    imgsys_info.mock_imgsys =
        tuning_config_set[batch_index].tuning_control.mock ||
        (imgsys_mock_en != 0);
    if (tuning_config_set[batch_index].tuning_control.is_cache_ctrl &&
        tuning_config_set[batch_index].tuning_control.is_bs) {
      tuning_param_stage.is_bs.push_back(true);
    } else {
      tuning_param_stage.is_bs.push_back(false);
      tuning_param_p2.non_bs_size++;
    }
  }  // end of batch

  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                "batch size(%d), non bs size(%d)", batch_size,
                tuning_param_p2.non_bs_size);

  bool caminfo_ready = false;
  caminfo_ready = checkPipelineHistory(tuning_config_set[0].tuning_statistics,
                                       tuning_param_p2);

  // setup metadata part
  bool parse_ret = true;
  int32_t camsysFrmId = -1;

  // At least one command to parse
  std::vector<PerFrameControlDescriptor> perFrameDesc;
  if (caminfo_ready == false || tuning_param_p2.cam_info == nullptr) {
    bool frame_control_ret =
        m_frame_ctrl_handler.getControlList(1, perFrameDesc);

    HAL_LLSUD2_IF(
        (m_i4LogEn & HALISP_LOG_GET_P2) || (frame_control_ret == false),
        "frame control pool status is (%u), control addr is (%p)",
        m_frame_ctrl_handler.getDataSize(), perFrameDesc[0].control);

    if (frame_control_ret == false) {
      return -2;
    }

    tuning_param_p2.cam_info = perFrameDesc[0].control;

    parse_ret &= parsePipelineMetadata(
        roMeta, control_from_camsys,
        isActionCapture(tuning_config_set[0].tuning_control.action),
        tuning_config_set[0].tuning_statistics, tuning_param_p2,
        tuning_param_stage, camsysFrmId);
  } else {
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                  "[caminfo] addr on History is %p", tuning_param_p2.cam_info);
  }

  for (batch_index = 0; batch_index < batch_size; batch_index++) {
    if (tuning_param_stage.is_bs[batch_index])
      continue;
    // pre-processing for plugin
    std::vector<std::pair<
        std::string,
        std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>>
        buf_list_in;
    int32_t feature = tuning_param_p2.cam_info->rMapping_Info_with_sys_info
                          .mapping_info.eFeature;
    bool plugin_ret1 = m_pPluginNotifier->doAllImgSysPreproc(
        control_from_camsys, tuning_config_set[batch_index].control_imgsys,
        tuning_config_set[batch_index].tuning_control,
        tuning_config_set[batch_index].tuning_statistics,
        *result_p2.tuning_data[batch_index], buf_list_in, feature);

    if (plugin_ret1) {
      HAL_LLSUD1("There are some plugin available for pre-processing");

      for (auto& plugin : buf_list_in) {
        for (auto& el : plugin.second) {
          uint32_t* p_buf = reinterpret_cast<uint32_t*>(el.second.getVa());

          if (p_buf != NULL) {
            HAL_LLSUD1("feature %s, type %d, pBuf %p, input buffer[0] %d",
                       plugin.first.c_str(), el.first, p_buf, p_buf[0]);
            // special bit setting for AINR or customer's flow
            if (el.first == kISPPLUGIN_BIT_INFO) {
              auto bit_info =
                  reinterpret_cast<mtk::isphal::v1_0::SpecialBitInfo*>(p_buf);
              tuning_param_p2.bit_info = *bit_info;
            }
            if (el.first == kISPPLUGIN_C3D_TBL_CUSTOM) {
              auto c3d_tbl_custom_enable =
                  reinterpret_cast<int*>(p_buf);
              tuning_param_p2.c3d_tbl_custom_enable =
                *c3d_tbl_custom_enable;
              HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P2,
                "c3d_tbl_custom_enable(%d)",
                tuning_param_p2.c3d_tbl_custom_enable);
            }
          } else {
            HAL_LLSUD1("feature %s, type %d, pBuf %p", plugin.first.c_str(),
                       el.first, p_buf);
          }
        }
      }
    }  // end of debug plugin

    dump_tuning_statistics(tuning_param_p2.cam_info->rMapping_Info_with_sys_info
                               .mapping_info.eFeature,
                           tuning_config_set[batch_index].tuning_control.stage,
                           tuning_config_set[batch_index].tuning_statistics);
    parse_ret &=
        meta_info == nullptr
            ? parseImgSysMetadata(tuning_config_set[batch_index].control_imgsys,
                                  *tuning_param_stage.imgsys_info[batch_index])
            : parseImgSysInfo(
                  meta_info,
                  tuning_config_set[batch_index].tuning_data.stageMetaInfo,
                  *tuning_param_stage.imgsys_info[batch_index]);
  }
  for (batch_index = 0; batch_index < batch_size; batch_index++) {
    // setup struct part
    parse_ret &=
        parseImgSysBriefPart(tuning_config_set[batch_index].tuning_control,
                             *result_p2.tuning_data[batch_index],
                             *tuning_param_stage.imgsys_info[batch_index]);

    // mix camsys meta and imgsys meta together
    parse_ret &= mixMetadataParseResult(
        isActionCapture(tuning_config_set[batch_index].tuning_control.action),
        tuning_param_p2.is_need_exif, tuning_param_p2.camsys_history,
        *(tuning_param_p2.cam_info),
        *tuning_param_stage.imgsys_info[batch_index]);
  }  // end of input setup for both plugin and meta

  if (m_i4LogEn & HALISP_LOG_DEFAULT)
    printImgsysParseResult(
        isActionCapture(tuning_config_set[0].tuning_control.action),
        tuning_param_p2.is_need_exif, tuning_param_p2.camsys_history,
        *(tuning_param_p2.cam_info), tuning_param_stage.imgsys_info,
        tuning_param_p2.pModulesCtrl, camsysFrmId);

  NSCam::IMetadata rexifMeta;
  NSCam::IMetadata::Memory rpdbgIsp, p3ADbg;

  setupImgsysExifRequire(control_from_camsys, tuning_param_p2, result_p2,
                         resultMeta, rexifMeta, rpdbgIsp, p3ADbg);

  if (parse_ret || (gMultitonBackupCaminfo[m_sensor_index].valid == true)) {
    _ret = (m_pHalisp->getImgSysMetaTuning(
                &tuning_param_p2, &tuning_param_stage, &result_p2) == 0)
               ? true
               : false;

  } else {
    HAL_LLSUE1("NG (no caminfo)");
    _ret = false;
  }  // end of caminfo null check

  for (batch_index = 0; batch_index < batch_size; batch_index++) {
    if (tuning_param_stage.is_bs[batch_index])
      continue;
    // post-processing for plugin
    bool plugin_ret2 = m_pPluginNotifier->doAllImgSysPostProc(
        control_from_camsys, tuning_config_set[batch_index].control_imgsys,
        tuning_config_set[batch_index].tuning_control,
        tuning_config_set[batch_index].tuning_statistics,
        *result_p2.tuning_data[batch_index], result_p2.exif,
        *tuning_param_stage.imgsys_info[batch_index]);

    if (plugin_ret2) {
      HAL_LLSUD1("There are some plugin available for post-processing");
    }
  }

  for (batch_index = 0; batch_index < batch_size; batch_index++) {
    int32_t odt_ret = 0;
    odt_ret = OdtMetaBuffer(
        (uint32_t)eModule::kMETA_P2,
        static_cast<uint32_t>(tuning_param_p2.cam_info->u8Id),
        tuning_param_stage.imgsys_info[batch_index]
            ->rMapping_Info_with_sys_info.mapping_info.eStage,
        tuning_param_p2.cam_info->multi_frame_bss_index,
        tuning_param_stage.imgsys_info[batch_index]->rNdd_info,
        reinterpret_cast<void*>(
            result_p2.tuning_data[batch_index]->p2_meta_buffer.getVa()),
        result_p2.meta_size);

    int32_t ndd_ret = 0;
    ndd_ret = dumpISPNDD(
        (uint32_t)eModule::kMETA_P2,
        tuning_param_stage.imgsys_info[batch_index]->rNdd_info,
        reinterpret_cast<void*>(
            result_p2.tuning_data[batch_index]->p2_meta_buffer.getVa()),
        result_p2.meta_size);

    // debug info
    int32_t ndd_isp_info_ret = -2;
    if (result_p2.exif.valid) {
      // dump isp info
      ndd_isp_info_ret =
          dumpISPInfo(tuning_param_stage.imgsys_info[batch_index]->rNdd_info,
                      tuning_param_p2.exif_3a, result_p2.exif);
    }

    HAL_LLSUD2_IF((odt_ret == 0 || ndd_ret == 0 || ndd_isp_info_ret == 0),
                  "ODT(%d), NDD(%d, %d) is active", odt_ret, ndd_ret,
                  ndd_isp_info_ret);
  }

  if (ionBufferFlush(result_p2) == false)
    _ret = false;

  if (resultMeta) {
    updateImgsysExif2Metadata(tuning_param_p2, result_p2, rexifMeta, rpdbgIsp,
                              resultMeta);
    if (tuning_config_set[0].tuning_control.update_meta &&
        resultMeta->appMeta) {
      updateCamInfo2Metadata(*tuning_param_p2.cam_info, resultMeta);
      updateResult2Metadata(control_from_camsys, tuning_param_p2, result_p2,
                            tuning_param_stage, resultMeta);
    }
  } else {
    HAL_LLSUD1("There is no resultMeta from MW.");
  }

  updatePipelineMetadata(tuning_param_p2, tuning_param_stage,
                         tuning_config_set[0].tuning_statistics,
                         control_from_camsys);

  int return_code = tuning_param_p2.cam_info->summary_ret_err;

  m_frame_ctrl_handler.releaseControlList(perFrameDesc);

  m_stage_ctrl_handler.releaseControlList(perStageDesc);

  if (_ret) {
    return return_code;
  } else {
    return _ret;
  }
}

bool mtk::ispcf::HalISPAdapterImpBase::getCurrResult(
    uint64_t u8FrmId,
    isphal::v1_0::ReturnParamP1* result_p1,
    bool need_exif) {
  if (nullptr == result_p1) {
    HAL_LLE1("result_p1 is null");
    return false;
  }

  // remove latest dup
  bool found = false;
  ISP_QUE_INFO* p_info = nullptr;
  for (auto& iter : m_isp_info_que) {
    if (iter.first == u8FrmId) {
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                    "[%s] dup frmId(%lu) is found, delete it", __FUNCTION__,
                    u8FrmId);
      found = true;
      p_info = &iter.second;
      break;
    }
  }

  if (!found) {
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1, "update que with idx(%d)",
                  oldest_que_idx);
    m_isp_info_que[oldest_que_idx].first = u8FrmId;
    p_info = &(m_isp_info_que[oldest_que_idx].second);
    oldest_que_idx++;
    oldest_que_idx %= Q_CAM_INFO_SIZE;
  }

  std::lock_guard<std::mutex> lock(p_info->mutex_lock);
  ISP_QUE_INFO& isp_info = *p_info;
  isp_info.reset();

  // update caminfo to queue
  memcpy(isp_info.cam_info.editArray(), &m_P1CamInfo,
         sizeof(mtk::isphal::v1_0::IspPerframeControl));
  memcpy(isp_info.cam_info_3a.editArray(), &m_P1CamInfo_3a,
         sizeof(mtk::isphal::v1_0::IspReadOnlyControl));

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
    backup_caminfo_t& backup_caminfo = gMultitonBackupCaminfo[m_sensor_index];
    if (!backup_caminfo.valid) {
      // Backup caminfo
      ::memcpy(&backup_caminfo.caminfo, &m_P1CamInfo,
               sizeof(mtk::isphal::v1_0::IspPerframeControl));
      ::memcpy(&backup_caminfo.caminfo_3a, &m_P1CamInfo_3a,
               sizeof(mtk::isphal::v1_0::IspReadOnlyControl));

      backup_caminfo.valid = true;

      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                    "Backup caminfo,copied(%d)/mode(%d)", backup_caminfo.valid,
                    backup_caminfo.caminfo.rMapping_Info_with_sys_info
                        .mapping_info.eSensorMode);
    }
  }

  if (need_exif && result_p1->exif.valid) {
    memcpy(isp_info.exif.data.data(), result_p1->exif.data.data(),
           isphal::v1_0::ISP_EXIF_SIZE);
    isp_info.exif.valid = true;
  } else {
    isp_info.exif.valid = false;
  }

  retrieveImgoSelectInfo(&isp_info, result_p1);
  retrieveDrzb2noSelectInfo(&isp_info, result_p1);

  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                "push back id(%#lx) FrameNo(%u) to queue, "
                "MTK_3A_ISP_FULL_PROCESS_RAW(%d),",
                u8FrmId, static_cast<uint32_t>(u8FrmId),
                isp_info.is_imgo_full_processed);

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::setFDInfo(void* prFaces, bool FdEN) {
  m_FD_enable = FdEN;
  memcpy(&m_FD_info, prFaces, sizeof(m_FD_info));
  if (m_i4LogEn & HALISP_LOG_SET_FD) {
    HAL_LLSUD1("m_FD_enable(%d)", m_FD_enable);
    MtkCameraFaceMetadata* pFaces =
        reinterpret_cast<MtkCameraFaceMetadata*>(prFaces);
    HAL_LLSUD1("faceMagicNo(%d), faceNum(%d)", pFaces->magicNo,
               pFaces->number_of_faces);
    for (int i = 0; i < pFaces->number_of_faces; i++) {
      HAL_LLSUD1("After _transformArea x0(%d), y0(%d), x1(%d), y1(%d)",
                 pFaces->faces[i].rect[0], pFaces->faces[i].rect[1],
                 pFaces->faces[i].rect[2], pFaces->faces[i].rect[3]);
    }
  }

  return true;
}

bool mtk::ispcf::HalISPAdapterImpBase::queryISPBufferInfo(
    mtk_isp_buf_info* bufferInfo,
    isphal::size imgSize) {
  return m_pHalisp->queryISPBufferInfo(bufferInfo, imgSize);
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
    case kISPCtrl_GetAOVTuning:
      m_pHalisp->sendIspCtrl(isphal::v1_0::kISPCtrl_HalIsp_GetAOVTuning, iArg1,
                             sizeArg1, iArg2, sizeArg2);
      break;
    case kISPCtrl_GetAOVTuningSize:
      m_pHalisp->sendIspCtrl(isphal::v1_0::kISPCtrl_HalIsp_GetAOVTuningSize,
                             iArg1, sizeArg1, iArg2, sizeArg2);
      break;
    default:

      HAL_LLSUD1("Unsupport Command(%d)", eISPCtrl);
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
    HAL_LLSUD1("exif size mismatch (%lu)", pISPDbg_from_3A.size());
  }

  return ret;
}

bool mtk::ispcf::HalISPAdapterImpBase::queryToneMapCurve(
    const mtk_halisp_metaset& control,
    isphal::v1_0::IspPerframeControl& cam_info) {
  if (!control.appMeta) {
    HAL_LLSUE1("control appMeta is nullptr");
    return false;
  }

  IMetadata::IEntry entryRed = control.appMeta->entryFor(MTK_TONEMAP_CURVE_RED);
  if (entryRed.tag() != IMetadata::IEntry::BAD_TAG) {
    if (entryRed.count() <= isphal::v1_0::ISP_TONE_MAP_CURVE_SIZE * 2) {
      const MFLOAT* pCurve = (const MFLOAT*)entryRed.data();
      if (nullptr != pCurve) {
        cam_info.tone_map_curve.red_Cnt = entryRed.count();
        for (int32_t i = 0; i < entryRed.count(); i++) {
          cam_info.tone_map_curve.red[i] = *pCurve++;
        }
      } else {
        cam_info.tone_map_curve.red_Cnt = 0;
        HAL_LLSUE1("entryRed.data() is null");
      }
    } else {
      HAL_LLSUE1("[Red] unsupport tonemap curve format");
    }
  }

  IMetadata::IEntry entryGreen =
      control.appMeta->entryFor(MTK_TONEMAP_CURVE_GREEN);
  if (entryGreen.tag() != IMetadata::IEntry::BAD_TAG) {
    if (entryGreen.count() <= isphal::v1_0::ISP_TONE_MAP_CURVE_SIZE * 2) {
      const MFLOAT* pCurve = (const MFLOAT*)entryGreen.data();
      if (nullptr != pCurve) {
        cam_info.tone_map_curve.green_Cnt = entryGreen.count();
        for (int32_t i = 0; i < entryGreen.count(); i++) {
          cam_info.tone_map_curve.green[i] = *pCurve++;
        }
      } else {
        cam_info.tone_map_curve.green_Cnt = 0;
        HAL_LLSUE1("entryGreen.data() is null");
      }
    } else {
      HAL_LLSUE1("[Green] unsupport tonemap curve format");
    }
  }

  IMetadata::IEntry entryBlue =
      control.appMeta->entryFor(MTK_TONEMAP_CURVE_BLUE);
  if (entryBlue.tag() != IMetadata::IEntry::BAD_TAG) {
    if (entryBlue.count() <= isphal::v1_0::ISP_TONE_MAP_CURVE_SIZE * 2) {
      const MFLOAT* pCurve = (const MFLOAT*)entryBlue.data();
      if (nullptr != pCurve) {
        cam_info.tone_map_curve.blue_Cnt = entryBlue.count();
        for (int32_t i = 0; i < entryBlue.count(); i++) {
          cam_info.tone_map_curve.blue[i] = *pCurve++;
        }
      } else {
        cam_info.tone_map_curve.blue_Cnt = 0;
        HAL_LLSUE1("entryBlue.data() is null");
      }
    } else {
      HAL_LLSUE1("[Blue] unsupport tonemap curve format");
    }
  }

  HAL_LLSUD2_IF((cam_info.tone_map_mode == isphal::v1_0::kToneMapModeMaual &&
                 cam_info.ae_info.isp_data.bManualAE) ||
                    (m_i4LogEn & HALISP_LOG_SETPARAM_P2),
                "MTK_TONEMAP_MODE(%d), MagicNum(%#lx) FrameNo(%u) "
                "Rsize(%d) Gsize(%d) Bsize(%d)",
                cam_info.tone_map_mode, cam_info.u8Id,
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
      HAL_LLSUD1("mvSize, gyroNumSize (%d,%d)...", m_gro_result.mvSize,
                 m_gro_result.gyroNumSize);

      if (m_gro_result.mvSize > 0) {
        void* mallocByMvSize = malloc(m_gro_result.mvSize);
        if (!mallocByMvSize) {
          HAL_LLSUE1("Malloc fail: mallocByMvSize(%p)", mallocByMvSize);
          malloc_ret = false;
        } else {
          m_gro_result.mv = reinterpret_cast<MUINT8*>(mallocByMvSize);
        }
        void* mallocByGyroSize = malloc(m_gro_result.gyroNumSize);
        if (!mallocByGyroSize) {
          HAL_LLSUE1("Malloc fail: mallocByGyroSize(%p)", mallocByGyroSize);
          malloc_ret = false;
        } else {
          m_gro_result.valid_gyro_num =
              reinterpret_cast<MUINT8*>(mallocByGyroSize);
        }
      }
    }
    ret = mpGyroMVProvider->getLatestGyroMV(m_sensor_index, m_gro_result);
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1,
                  "m_gro_result: mv(%p), mvWidth(%d), mvHeight(%d)...",
                  m_gro_result.mv, m_gro_result.mvWidth, m_gro_result.mvHeight);
  } else {
    HAL_LLSUD1("mpGyroMVProvider not init yet, create instance fail");
  }

  if (ret && malloc_ret) {
    // setup p1 tuning buffer
    void* addr = static_cast<void*>(m_gro_result.mv);
    cam_info.mvWidth = m_gro_result.mvWidth;
    cam_info.mvHeight = m_gro_result.mvHeight;
    cam_info.mvImgWidth = m_gro_result.imgW;
    cam_info.mvImgHeight = m_gro_result.imgH;
    mtk::isphal::Buffer tmpBuf((intptr_t)addr, 0, 0, m_gro_result.mvSize);
    cam_info.sensor_gyro_status = tmpBuf;
    cam_info.isGyroMvValid = true;
  } else {
    cam_info.isGyroMvValid = false;
    HAL_LLSUD1("getLatestGyroMV(%d) or malloc(%d) fail, isGyroMvValid(%d)", ret,
               malloc_ret, cam_info.isGyroMvValid);
  }
  return ret;
}

void mtk::ispcf::HalISPAdapterImpBase::queryRawOutBit(
    const isphal::IspTuningBufferP1& tuning_data,
    isphal::v1_0::IspPerframeControl& cam_info) {
  int raw_bit = 10;
  for (auto& image_dec : tuning_data.out_image) {
    if (image_dec.second == NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM) {
      raw_bit = image_dec.first.getBitDepth();
      break;
    }
  }
  cam_info.output_raw_bit = raw_bit;

  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_GET_P1, "customize set raw bit(%d)",
                cam_info.output_raw_bit);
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

  if (m_odt && m_odt->is_enable()) {
    NSCam::TuningUtils::eModule e_dump_module =
        (NSCam::TuningUtils::eModule)u4dump_module;

    int32_t stage = eStage;
    int32_t layer = ndd_info.ndd_data.layer;
    uint32_t action = ndd_info.ndd_data.action;

    mtk_tuning_cfg_info fileCfg;

    // is streaming
    if (ndd_info.ndd_category == eCategory::kSTREAMING) {
      fileCfg =
          m_odt->get_cfg_info(request_id, e_dump_module, stage, layer, action);
    } else {
      // TBD for index id
      fileCfg =
          m_odt->get_cfg_info(e_dump_module, stage, frame_index, layer, action);
    }

    if (fileCfg.error == MtkTuningError::kOK) {
      const char* outName2 = fileCfg.file_path.c_str();
      FILE* pFile2;

      pFile2 = fopen(outName2, "r");
      if (pFile2 != NULL) {
        if (e_dump_module == eModule::kLSC) {
          if (fseek(pFile2, offsetof(ILscTable::lscDumpFormat, table),
                    SEEK_SET) != 0) {
            HAL_LLSUE1("fseek return non zero result.");
          }
        }
        if (fread(static_cast<void*>(p_meta_buffer), sizeof(uint8_t), size,
                  pFile2) != size) {
          HAL_LLSUE1("fread fail");
        } else {
          ret = 0;
        }
        if (fclose(pFile2) < 0) {
          HAL_LLSUE1("fclose return negative result.");
        }
      } else {
        HAL_LLSUE1("can not fopen %s for ODT (read)", outName2);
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

  if (m_ndd && m_ndd->is_enable_ndd()) {
    // get common info
    NSCam::TuningUtils::eModule e_dump_module =
        (NSCam::TuningUtils::eModule)u4dump_module;
    // dump P1 LSCI
    if (e_dump_module == eModule::kMETA_P1) {
      int dumpSize = sizeof(ILscTable::Config) + sizeof(ILscTable::RsvdData) +
                     MTK_CAM_LSCI_TABLE_SIZE;
      vector<uint8_t> nddTbl;
      nddTbl.resize(dumpSize);
      NSIspTuning::ILscTable::Config config;
      config.i4ImgWd = m_P1CamInfo.rCropRzInfo.sTGout.width();
      config.i4ImgHt = m_P1CamInfo.rCropRzInfo.sTGout.height();
      config.i4GridX = 17;
      config.i4GridY = 17;
      config.rCfgBlk = NSIspTuning::ILscTable::ConfigBlk(
          config.i4ImgWd, config.i4ImgHt, config.i4GridX, config.i4GridY);
      ILscTable::RsvdData rsv(32);
      auto pTable = reinterpret_cast<uint8_t*>(p_meta_buffer) +
                    m_bufferInfo.camsys_lsci_offset;
      ::memcpy(nddTbl.data(), &config, sizeof(ILscTable::Config));
      ::memcpy(nddTbl.data() + sizeof(ILscTable::Config), &rsv,
               sizeof(ILscTable::RsvdData));
      ::memcpy(nddTbl.data() + sizeof(ILscTable::Config) +
                   sizeof(ILscTable::RsvdData),
               pTable, MTK_CAM_LSCI_TABLE_SIZE);
      if (m_fgRgbwMode) {
        ndd_info.ndd_data.stage = EStage_P1_RGBWM;
        m_ndd->submit_request(ndd_info.ndd_category, eModule::kLSC,
                              ndd_info.ndd_data, nddTbl.data(), dumpSize);
        ndd_info.ndd_data.stage = EStage_P1_W;
        pTable = reinterpret_cast<uint8_t*>(p_meta_buffer) +
                 m_bufferInfo.camsys_lsci_w_offset;
        ::memcpy(nddTbl.data() + sizeof(ILscTable::Config) +
                     sizeof(ILscTable::RsvdData),
                 pTable, MTK_CAM_LSCI_TABLE_SIZE);
        m_ndd->submit_request(ndd_info.ndd_category, eModule::kLSC,
                              ndd_info.ndd_data, nddTbl.data(), dumpSize);
        ndd_info.ndd_data.stage = EStage_P1;
      } else {
        m_ndd->submit_request(ndd_info.ndd_category, eModule::kLSC,
                              ndd_info.ndd_data, nddTbl.data(), dumpSize);
      }
    }
    // dump meta buffer
    if (m_fgRgbwMode && e_dump_module == eModule::kMETA_P1) {
      ndd_info.ndd_data.stage = EStage_P1_RGBWM;
      m_ndd->submit_request(ndd_info.ndd_category, e_dump_module,
                            ndd_info.ndd_data, p_meta_buffer,
                            m_bufferInfo.camsys_meta_size);
      ndd_info.ndd_data.stage = EStage_P1_W;
      uint8_t* p_meta_w = reinterpret_cast<uint8_t*>(p_meta_buffer) +
                          m_bufferInfo.camsys_meta_w_offset;
      m_ndd->submit_request(ndd_info.ndd_category, eModule::kMETA_P1W,
                            ndd_info.ndd_data, p_meta_w,
                            m_bufferInfo.camsys_meta_w_size);
    } else {
      m_ndd->submit_request(ndd_info.ndd_category, e_dump_module,
                            ndd_info.ndd_data, p_meta_buffer, size);
    }

    ret = 0;
  }

  return ret;
}

int32_t mtk::ispcf::HalISPAdapterImpBase::dumpISPInfo(
    struct isphal::v1_0::NddInfo& ndd_info,
    isphal::v1_0::ExifInfo3A& exif_3a,
    isphal::v1_0::ExifInfoP2& exif_isp) {
  int32_t ret = -1;

  if (m_ndd && m_ndd->is_enable_ndd()) {
    std::vector<MUINT8> info;

    // package 3A/ISP debug info into .ispinfo format
    {
      NSCam::vectorFastResize<MUINT8>(6 + exif_3a.size + 4 + exif_isp.size,
                                      info);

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

    m_ndd->submit_request(ndd_info.ndd_category, e_dump_module,
                          ndd_info.ndd_data, info.data(), info.size());

    ret = 0;
  }

  return ret;
}
