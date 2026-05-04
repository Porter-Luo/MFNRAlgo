/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "AeMgrAdapt"

#include "mgr_3a_adapter/AeMgrAdapt.h"

/* for AI-Shutter */
#include <aishutter_calc_if.h>

#include "hardware/libcamera_3a/libcommon_lib/lib3a.feature/aaa_feature/include/versionGit.h"
#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/StlUtils.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_AE_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOG(AELogLevel, loglevel, ...) \
  do {                                    \
    if (AELogLevel & loglevel) {          \
      MY_LOGD(__VA_ARGS__);               \
    }                                     \
  } while (0)

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define MY_AEE_ASSERT(fmt, arg...)                       \
  do {                                                   \
    CAM_ULOGME("ASSERT [%s] " fmt, __FUNCTION__, ##arg); \
    NSCam::Utils::Aee::triggerAeeException(              \
        "ae_mgr_v4l2", NULL, fmt, ##arg);                \
    int res = raise(SIGKILL);                            \
    if (res)                                             \
      CAM_ULOGME("[%s] raise fail, ret = %d",            \
                 __FUNCTION__, res);                     \
  } while (0)

#define AE_memcpy(dst, src, size)        \
  {                                      \
    void* ret = memcpy(dst, src, size);  \
    if (ret == 0) {                      \
      MY_LOGE("AE_memcpy ERROR\n");      \
    }                                    \
  }
#define AE_memset(ptr, value, size)      \
  {                                      \
    void* ret = memset(ptr, value, size);\
    if (ret == 0) {                      \
      MY_LOGE("AE_memset ERROR\n");      \
    }                                    \
  }
#define AE_strncpy(dst, src, size)       \
  {                                      \
    void* ret = strncpy(dst, src, size); \
    if (ret == 0) {                      \
      MY_LOGE("AE_strncpy ERROR\n");     \
    }                                    \
  }
#define AE_strncat(dst, src, size)       \
  {                                      \
    void* ret = strncat(dst, src, size); \
    if (ret == 0) {                      \
      MY_LOGE("AE_strncat ERROR\n");     \
    }                                    \
  }

/******************************************************************************
 * AeEnumCheck, it will check below in compile time
 ******************************************************************************/
static_assert(
  MTK_3A_FEATURE_AE_CUSTOM_METERING_TABLE_ON_KEEP ==
    AE_CUSTOM_METERING_TABLE_ON_KEEP &&
  MTK_3A_FEATURE_AE_CUSTOM_METERING_TABLE_ON_CHANGE ==
    AE_CUSTOM_METERING_TABLE_ON_CHANGE,
  "AE_CUSTOM_METERING_TABLE enum mismatch!");
static_assert(
  MTK_3A_FEATURE_AE_CLUSIVE_ROI_ON_KEEP == AE_CLUSIVE_ROI_ON_KEEP &&
  MTK_3A_FEATURE_AE_CLUSIVE_ROI_ON_CHANGE == AE_CLUSIVE_ROI_ON_CHANGE,
  "AE_CLUSIVE_ROI enum mismatch!");
static_assert(
  MTK_CONTROL_AE_STATE_INACTIVE == AE_STATE_INACTIVE &&
  MTK_CONTROL_AE_STATE_SEARCHING == AE_STATE_SEARCHING &&
  MTK_CONTROL_AE_STATE_CONVERGED == AE_STATE_CONVERGED &&
  MTK_CONTROL_AE_STATE_LOCKED == AE_STATE_LOCKED &&
  MTK_CONTROL_AE_STATE_FLASH_REQUIRED == AE_STATE_FLASH_REQUIRED &&
  MTK_CONTROL_AE_STATE_PRECAPTURE ==  AE_STATE_PRECAPTURE,
  "AE_STATE enum mismatch!");
static_assert(
  MTK_CONTROL_AE_MODE_OFF == LIB3A_AE_MODE_OFF &&
  MTK_CONTROL_AE_MODE_ON == LIB3A_AE_MODE_ON &&
  MTK_CONTROL_AE_MODE_ON_EXTERNAL_FLASH == LIB3A_AE_MODE_ON_EXTERNAL_FLASH,
  "AE_MODE enum mismatch!");
static_assert(
  MTK_CONTROL_SCENE_MODE_FIREWORKS == AE_SCENE_MODE_FIREWORKS &&
  MTK_CONTROL_SCENE_MODE_NUM == AE_SCENE_MODE_NUM,
  "AE_SCENE enum mismatch!");
static_assert(
  sizeof(awb_pre_config_info)  == sizeof(awb_pre_config_info_t),
  "AWB pre-config size mismatch!");
static_assert(
  mtk::hal3a::kFlashOff  == AE_FLASH_STATE_OFF &&
  mtk::hal3a::kFlashPartial == AE_FLASH_STATE_PARTIAL &&
  mtk::hal3a::kFlashFired == AE_FLASH_STATE_FIRED,
  "Flash enum mismatch!");
static_assert(
  sizeof(AE_Cust_Param2_T) == sizeof(mtk::hal3a::v1_0::mtk_3a_custom_param),
  "custom param size mismatch!");

int32_t aishutter_log_print(int cond, const char* format, ...) {
    int err = 0;
    char buffer[2048];

    if (cond) {
      va_list args;
      va_start(args, format);
      int len = vsnprintf(buffer, sizeof(buffer), format, args);
      if (len < 0 || len >= sizeof(buffer)) {
        err = -1;
      } else {
        MY_LOGD("%.*s", len, buffer);
      }
      va_end(args);
    }
    return err;
}

static int32_t aiseg_en = 0;
static uint32_t mock_mode = 0;
static bool flash_calib_en = false;
static bool is_subsample_mode = false;
static MUINT8 PIXEL_HISTOGRAM_COUNT_LE = 0;
static MUINT8 PIXEL_HISTOGRAM_COUNT_SE = 0;
static MUINT8 ROI_HISTOGRAM_COUNT_LE = 0;
static MUINT8 ROI_HISTOGRAM_COUNT_SE = 0;

int32_t AeMgrAdapt::m_i4AELogLevel = AE_LOG_LV_1;
bool AeMgrAdapt::m_bgetAlgoDebugInfo_en = MFALSE;
FeatureUtil_Helper AeMgrAdapt::m_FeatureHelper[20];

int32_t AeMgrAdapt::GetStaticInfo(const uint32_t idx,
                                  ae_static_info& static_info) {
  return 0;
}

int32_t AeMgrAdapt::Init(const mtk_3a_init& init,
                         const Mgr3AParam& mgr_param,
                         AeInfo* const info_out) {
  // log level
  switch (AE_property_get_int32("vendor.debug.ae_mgr.log.level", 1)) {
    case 0:
      m_i4AELogLevel = AE_LOG_LV_0;
      break;
    case 1:
      m_i4AELogLevel = AE_LOG_LV_1;
      break;
    case 2:
      m_i4AELogLevel = AE_LOG_LV_2 | AE_LOG_LV_1;
      break;
    case 3:
    default:
      m_i4AELogLevel = AE_LOG_LV_3 | AE_LOG_LV_2 | AE_LOG_LV_1;
      break;
  }
  m_bgetAlgoDebugInfo_en = AE_property_get_int32(
      "vendor.debug.ae.get.algo_debug_info.enable", 1);

  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  mock_mode = init.mock_mode;
  // MTKCAM_AISEG_SUPPORT: true after isp7s, false in isp7
  aiseg_en = AE_property_get_int32("vendor.debug.ae.aiseg.enable", 1)
      & MTKCAM_AISEG_SUPPORT;

  SetCusInitParam(init, mgr_param);
  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &dev, sizeof(dev)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_init, &group, sizeof(group), NULL, 0);

  int32_t i4CurrModuleId, i4CurrLensId;
  i4CurrModuleId =
      (init.cal_data.PartNumber[1] << 8) + init.cal_data.PartNumber[0];
  i4CurrLensId =
      (init.cal_data.PartNumber[9] << 8) + init.cal_data.PartNumber[8];
  IAeMgr::getInstance().sendAECtrl(
      idx, EAECtrl_SetModuleLensID, reinterpret_cast<MINTPTR>(&i4CurrModuleId),
      reinterpret_cast<MINTPTR>(&i4CurrLensId), NULL, NULL);

  // Customized DB path to mgr/algo
  IAeMgr::getInstance().sendAECtrl(
      idx, EAECtrl_SetCustomerDBPath,
      reinterpret_cast<MINTPTR>(mgr_param.comm->db_path), NULL, NULL, NULL);

  auto& config_out = info_out->ae_config;
  config_out.mvSize = init.gyro_mv_size;
  config_out.gyroNumSize = init.gyro_num_size;
  config_out.m_is_iris_support = init.is_iris_support;

  // FeatureDB init
  FeatureUtil_FuncSet featureFuncSet;
  AE_memset(&featureFuncSet, 0, sizeof(FeatureUtil_FuncSet));
  featureFuncSet.print = &aishutter_log_print;
  m_FeatureHelper[idx].sensor_idx = idx;
  m_FeatureHelper[idx].db_info.map_db_path =
          sqlitemod::getDBPathFromInstall(
            reinterpret_cast<const char*>(mgr_param.comm->db_path));
  m_FeatureHelper[idx].db_info.parm_db_path =
          sqlitemod::getDBPathFromInstall<db_kIdx_feature>(
            reinterpret_cast<const char*>(mgr_param.comm->db_path));
  m_FeatureHelper[idx].dubug_func = featureFuncSet;
  FeatureUtil_Init_In pInit = { 0, 0, 0 };
  pInit.m_helper = &m_FeatureHelper[idx];
  FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_INIT,
  reinterpret_cast<void*>(&pInit), sizeof(FeatureUtil_Init_In), NULL, 0);
  MY_LOG(m_i4AELogLevel, AE_LOG_LV_3,
          "[%s] sensor_idx: %d, mgr_param.comm->db_path: %s",
          __FUNCTION__, m_FeatureHelper[idx].sensor_idx,
          m_FeatureHelper[idx].db_info.parm_db_path);

  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  NSCam::vectorFastResize(sizeof(struct mtk_cam_uapi_ae_param),
                          *(uniq_ptr.get()));
  auto p =
      reinterpret_cast<struct mtk_cam_uapi_ae_param*>(uniq_ptr.get()->data());
  PIXEL_HISTOGRAM_COUNT_LE =
      sizeof(p->pixel_hist_win_cfg_le) / sizeof(p->pixel_hist_win_cfg_le[0]);
  PIXEL_HISTOGRAM_COUNT_SE =
      sizeof(p->pixel_hist_win_cfg_se) / sizeof(p->pixel_hist_win_cfg_se[0]);
  ROI_HISTOGRAM_COUNT_LE =
      sizeof(p->roi_hist_cfg_le) / sizeof(p->roi_hist_cfg_le[0]);
  ROI_HISTOGRAM_COUNT_SE =
      sizeof(p->roi_hist_cfg_se) / sizeof(p->roi_hist_cfg_se[0]);

  return 0;
}

int32_t AeMgrAdapt::PrepareConfigInfo(const mtk_3a_config& config,
                                      const Mgr3AParam& mgr_param,
                                      AeInfo* const info_out) {
  auto& config_out = info_out->ae_config;
  config_out.m_u4TgWidth = config.tg_width;
  config_out.m_u4TgHeight = config.tg_height;
  config_out.m_eSensorMode = config.sensor_mode;
  auto& pre_config_out = info_out->ae_pre_config;
  auto& idx = mgr_param.comm->sensor_idx;
  auto& awb_pre_config = mgr_param.awb.awb_pre_config;

  IAeMgr::getInstance().sendAECtrl(
      idx, EAECtrl_SetSensorMode, config_out.m_eSensorMode,
      config_out.m_u4TgWidth, config_out.m_u4TgHeight, NULL);

  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_GetPreconfigInfo,
                                   reinterpret_cast<MINTPTR>(&pre_config_out),
                                   NULL, NULL, NULL);

    // Set preconfig info (AAO width/height & se HDR ratio...) from AWB
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAWBPreConfigInfo,
                                   reinterpret_cast<MINTPTR>(&awb_pre_config),
                                   NULL, NULL, NULL);

  MY_LOGD("ActWinXStart/ActWinXEnd/ActWinYStart/ActWinYEnd=%d/%d/%d/%d",
          pre_config_out.ActWinXStart, pre_config_out.ActWinXEnd,
          pre_config_out.ActWinYStart, pre_config_out.ActWinYEnd);

  return 0;
}
int32_t AeMgrAdapt::LightWeightReConfig(const mtk_3a_config& config,
                             const Mgr3AParam& mgr_param,
                             AeInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& s_info = config.sensor_static_info_array.at(idx);
  mtk::hal3a::SensorInitialDynamicInfo sensor_init_dynamic_info =
      mgr_param.comm->sensor_init_dynamic_info;
  auto& config_out = info_out->ae_config;
  MBOOL bIsConfig = MTRUE;

  //=======
  const IMetadata& _appmeta = config.static_meta;
  // setup min. iso
  IMetadata::IEntry SENSITIVITYEntry =
      _appmeta.entryFor(MTK_SENSOR_INFO_SENSITIVITY_RANGE);
  MUINT32 u4MIN_SENSITIVITY = 100;    // default value
  if (!SENSITIVITYEntry.isEmpty()) {  // SENSITIVITYEntry non Empty
    u4MIN_SENSITIVITY = SENSITIVITYEntry.itemAt(0, Type2Type<MINT32>());
  } else {
    MY_LOGE("[%s:%d] sensor metadata isEmpty !", __FUNCTION__, __LINE__);
  }
  sensor_init_dynamic_info.gain_iSO = u4MIN_SENSITIVITY;
  //=====================

  MY_LOGD(
      "[CAT][AE] sensor_index:%d Dev:%d Config_sensor_id:%d fno:%.3f "
      "focal_length:%.3f gtbl_num:%d gain_iso:%d gain_type:%d "
      "gain_step_unit:%d dgain_step_unit:%d\n",
      idx, dev, s_info.sensor_id, config.fno, config.focal_length,
      sensor_init_dynamic_info.real_gain_table_size / 4,
      sensor_init_dynamic_info.gain_iSO,
      sensor_init_dynamic_info.gain_type,
      sensor_init_dynamic_info.gain_step_unit,
      sensor_init_dynamic_info.dgain_step_unit);
  for (uint32_t i = 0; i < SENSOR_SCENARIO_ID_MAX; i++) {
    MY_LOGD(
        "[CAT][AE] sensor_index:%d Dev:%d sensor_mode:%d line_time_ns:%d "
        "shutter_step:%d min_time_ns:%d ratio:%d min_gain:%d max_gain:%d "
        "rolling_shutter:%d fine_integ_line:%d exp_margin:%d "
        "max_me_time_us:%d max_se_time_us:%d min_dgain:%d max_dgain:%d\n",
        idx, dev, i, sensor_init_dynamic_info.by_sensor_mode_info[i].line_time,
        sensor_init_dynamic_info.by_sensor_mode_info[i].shutter_step,
        sensor_init_dynamic_info.by_sensor_mode_info[i].min_time_ns,
        sensor_init_dynamic_info.by_sensor_mode_info[i].bin_sum_ratio,
        sensor_init_dynamic_info.by_sensor_mode_info[i].min_gain,
        sensor_init_dynamic_info.by_sensor_mode_info[i].max_gain,
        sensor_init_dynamic_info.by_sensor_mode_info[i].rolling_shutter,
        sensor_init_dynamic_info.by_sensor_mode_info[i].fine_integ_line,
        sensor_init_dynamic_info.by_sensor_mode_info[i].exp_margin,
        sensor_init_dynamic_info.by_sensor_mode_info[i].max_me_time_us,
        sensor_init_dynamic_info.by_sensor_mode_info[i].max_se_time_us,
        sensor_init_dynamic_info.by_sensor_mode_info[i].min_dgain,
        sensor_init_dynamic_info.by_sensor_mode_info[i].max_dgain);
  }

  if (m_i4AELogLevel & AE_LOG_LV_3) {
    MUINT32 tbl_num = sensor_init_dynamic_info.real_gain_table_size/4;
    char Tablelog[1024] = {"\0"};
    char tmpString[128] = {"\0"};
    MUINT32 j = 0, tbl_idx = 0;

    AE_memset(tmpString, 0, sizeof(char) * 128);
    if (snprintf(tmpString, sizeof(tmpString), "%s %d",
      __FUNCTION__, tbl_num-1) < 0) {
      MY_LOGE("snprintf error\n");
    }
    AE_strncat(Tablelog, tmpString, sizeof(Tablelog) - strlen(Tablelog) - 1);

    for (j = 0; j < tbl_num; j++) {
        if (snprintf(tmpString, sizeof(tmpString),
          "%d/", sensor_init_dynamic_info.gain_table[j]) < 0) {
          MY_LOGE("snprintf error\n");
        }
        AE_strncat(Tablelog, tmpString,
                   sizeof(Tablelog) - strlen(Tablelog) - 1);
        if ((j+1)%100 == 0) {
          MY_LOGD("GainTbl[%d->%d]:%s\n", j-100+1, j, Tablelog);
          AE_memset(Tablelog, 0, sizeof(char) * 1024);
        } else if (j == (tbl_num-1)) {
          MY_LOGD("GainTbl[%d->%d]:%s\n", j-j%100, tbl_num-1, Tablelog);
        }
    }
  }

  // Set sensor info
  SensorModeInfo sSensorModeInfo;
  GetSensorModeInfo(mgr_param, sensor_init_dynamic_info,
      reinterpret_cast<MINTPTR>(&config.sensor_mode),
      reinterpret_cast<MINTPTR>(&bIsConfig),
      reinterpret_cast<MINTPTR>(&sSensorModeInfo));
  IAeMgr::getInstance().sendAECtrl(
      idx, EAECtrl_SetSensorInfo,
      reinterpret_cast<MINTPTR>(&sSensorModeInfo),
      reinterpret_cast<MINTPTR>(&config.sensor_mode),
      reinterpret_cast<MINTPTR>(&bIsConfig), NULL);

  config_out.m_bEnSWBuffMode = (config.control_config.subsample_count > 1);
  config_out.m_i4SMSubSamples = config.control_config.subsample_count;
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetSMBuffermode,
                                   config_out.m_bEnSWBuffMode,
                                   config_out.m_i4SMSubSamples, NULL, NULL);
  // Set sw subsample
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetSWSubsamplemode, MFALSE,
                                   NULL, NULL, NULL);
  is_subsample_mode = config.is_subsample_mode;
  // Set Fno & focal length
  AE_STATIC_PARAM fno_info;
  if (mock_mode) {
    fno_info.fFNum = 180;
  } else {
    fno_info.fFNum = config.fno;
  }
  if (config_out.m_is_iris_support) {
    if (config.iris_info.fn_cali > 0)
      fno_info.fFNum = config.iris_info.fn_cali;
    else
      MY_LOGE("[%s:%d] Fail to get fn_cali!", __FUNCTION__, __LINE__);
  }
  fno_info.fFocalLength = config.focal_length;
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAFMetaInfo2AE,
                                   reinterpret_cast<MINTPTR>(&fno_info), NULL,
                                   NULL, NULL);
  // Set min/max frame rate
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAEFrameRate,
                                   config.ae_sensor_min_fps,
                                   config.ae_sensor_max_fps, NULL, NULL);
  // Set AOV mode enable
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAOVModeEnable,
                                   config.aov_enable, NULL, NULL,
                                   NULL);

  // Set DB mapping key
  config_out.m_rMappingInfo.db_sensor =
      mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  config_out.m_rMappingInfo.db_app = mgr_param.db_key.eApp;
  config_out.m_rMappingInfo.db_flash = mgr_param.db_key.eFlash;
  config_out.m_rMappingInfo.db_project = mgr_param.db_key.eProject;
  config_out.m_rMappingInfo.db_feature = mgr_param.db_key.eFeature;
  config_out.m_rMappingInfo.db_sensor_feature =
      static_cast<int>(mgr_param.db_key.eSensorFeature);
  config_out.m_rMappingInfo.db_custom_feature =
      static_cast<int>(mgr_param.db_key.eCustomFeature);
  config_out.m_rMappingInfo.db_custom_feature2 =
      static_cast<int>(mgr_param.db_key.eCustomFeature2);
  config_out.m_rMappingInfo.db_custom =
      static_cast<int>(mgr_param.db_key.eCustom);
  config_out.m_rMappingInfo.db_sensor_mode =
      static_cast<int>(mgr_param.db_key.eSensorMode);
  config_out.m_rMappingInfo.db_fps =
      static_cast<int>(mgr_param.db_key.eFPS);
  config_out.m_rMappingInfo.db_camera_module =
      static_cast<int>(mgr_param.db_key.eCameraModule);
  IAeMgr::getInstance().sendAECtrl(
      idx, EAECtrl_SetParamKey,
      reinterpret_cast<MINTPTR>(&(config_out.m_rMappingInfo)), NULL, NULL,
      NULL);

  config_out.m_eSensorMode = config.sensor_mode;
  config_out.eAETargetMode = (eAETargetMODE)config.ae_target_mode;
  config_out.i4ValidExpNum = config.ae_valid_exp;

  SetCusInitSettingParam(config, mgr_param);
  IAeMgr::getInstance().sendAECtrl(
      idx, EAECtrl_GetInitSetting, config_out.m_eSensorMode,
      config_out.eAETargetMode, config_out.i4ValidExpNum, NULL);

  // Set next sensor mode/feature/target default value
  config_out.m_eTargetModeNext = (eAETargetMODE)config.ae_target_mode_next;
  config_out.m_i4ValidExpNext = config.ae_valid_exp_next;
  config_out.m_u4SensorModeNext = config.ae_sensor_mode_next;
  config_out.m_i8SensorFeatureNext = config.ae_sensor_feature_mode_next;
  config_out.m_bIsLightReconfig = true;

  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &config_out, sizeof(config_out)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_LightStart, &group, sizeof(group), NULL, 0);

  return 0;
}
int32_t AeMgrAdapt::Pause(const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;
  ae_output_ctrl& output_ctrl = mgr_param._3a_output->ae;

  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_Pause, &group, sizeof(group), NULL, 0);

  output_ctrl.clearQueue();
  SetCusPauseParam(mgr_param);
  return 0;
}
int32_t AeMgrAdapt::Resume(const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;
  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_Resume, &group, sizeof(group), NULL, 0);

  SetCusResumeParam(mgr_param);
  return 0;
}

int32_t AeMgrAdapt::Config(const mtk_3a_config& config,
                           const Mgr3AParam& mgr_param,
                           AeInfo* const info_out) {
  auto& input = info_out->ae_input;
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->ae_config;
  auto& awb_pre_config = mgr_param.awb.awb_pre_config;
  MBOOL bIsConfig = MTRUE;
  input.is_dummy_request = false;

  // Raise FD skip AE flag if FD is enable
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetFDenable,
                                   config.is_fd_enable, NULL, NULL, NULL);
  if (idx == 1)  // only front cam skip fd ae
    IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetFDSkipCalAE,
                                     config.is_fd_enable, NULL, NULL, NULL);
  else
    IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetFDSkipCalAE,
                                     0, NULL, NULL, NULL);


  // Set AI shutter enable
  if (((!config.aov_enable) && (config.capture_feature &
    NSCam::NSPipelinePlugin::MTK_FEATURE_AISHUTTER1)) || config.is_ais_enable)
    IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAiShutterEnable, MTRUE,
                                     NULL, NULL, NULL);
  else
    IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAiShutterEnable, MFALSE,
                                     NULL, NULL, NULL);

  // ---
  // prepare NDD/ODT Info
  AE_NDD_ODT_INFO strNDD_ODT_INFO;
  AE_memset(&strNDD_ODT_INFO, 0, sizeof(AE_NDD_ODT_INFO));
  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
  strNDD_ODT_INFO.bNDD_enable = ndd->is_enable_ndd();
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(idx);
  strNDD_ODT_INFO.bODT_enable = odt->is_enable();
  strNDD_ODT_INFO.bODT_AEOUT_enable =
       odt->is_enable(NSCam::TuningUtils::eModule::kAE_OUT,
       NSIspTuning::EStage_P1);
  if (strNDD_ODT_INFO.bODT_enable && strNDD_ODT_INFO.bODT_AEOUT_enable) {
    NSCam::TuningUtils::mtk_tuning_cfg_info info;
    info = odt->get_cfg_info(input.i4RequestNum,
    NSCam::TuningUtils::eModule::kAE_OUT,
           NSIspTuning::EStage_P1);
    strNDD_ODT_INFO.bODT_path_ready =
         (info.error == NSCam::TuningUtils::kOK) ? MTRUE : MFALSE;
    if (strNDD_ODT_INFO.bODT_path_ready)
      strNDD_ODT_INFO.str_ODT_path = info.file_path;
  }
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetNDDandODT,
           reinterpret_cast<MINTPTR>(&(strNDD_ODT_INFO)),
           NULL, NULL, NULL);
  // ---
  // Set next sensor mode/feature/target default value
  config_out.m_eTargetModeNext = (eAETargetMODE)config.ae_target_mode_next;
  config_out.m_i4ValidExpNext = config.ae_valid_exp_next;
  config_out.m_u4SensorModeNext = config.ae_sensor_mode_next;
  config_out.m_i8SensorFeatureNext = config.ae_sensor_feature_mode_next;
  config_out.m_bIsLightReconfig = false;

  SetCusStartParam(config, mgr_param);

  // Set DB for AIS FeatureDB Util
  static AiShutter_db_group sAIShutterDB;
  AE_memset(&sAIShutterDB, 0, sizeof(AiShutter_db_group));
  AiShutter_db_group* pAIShutterDB = &sAIShutterDB;
  ReadFeatureDB(mgr_param, reinterpret_cast<MVOID*>(&(sAIShutterDB)));

  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &config_out, sizeof(config_out)},
    {2, reinterpret_cast<void*>(&sAIShutterDB), sizeof(sAIShutterDB)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_Start, &group, sizeof(group), NULL, 0);

  return 0;
}

void AeMgrAdapt::ReadFeatureDB(const Mgr3AParam& mgr_param, MVOID* pFeatureDB) {
  auto& idx = mgr_param.comm->sensor_idx;
  static feature_all_Param featurebuff;
  AiShutter_db_group* pAIShutterDB;
  pAIShutterDB = reinterpret_cast<AiShutter_db_group*>(pFeatureDB);
  AE_memset(&featurebuff, 0, sizeof(feature_all_Param));

  ai3a_start_info_t rAIShutMapkey;
  rAIShutMapkey.db_sensor_id =
    mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  rAIShutMapkey.db_action = mgr_param.db_key.eAction;;
  rAIShutMapkey.db_project = mgr_param.db_key.eProject;
  rAIShutMapkey.db_sensor_mode = mgr_param.db_key.eSensorMode;
  rAIShutMapkey.db_custom_00 =
    static_cast<int>(mgr_param.db_key.eCustom);
  rAIShutMapkey.db_app = mgr_param.db_key.eApp;
  rAIShutMapkey.db_camera_module =
    static_cast<int>(mgr_param.db_key.eCameraModule);
  rAIShutMapkey.db_sensor_feature =
    static_cast<int>(mgr_param.db_key.eSensorFeature);
  rAIShutMapkey.db_custom_feature =
    static_cast<int>(mgr_param.db_key.eCustomFeature);
  rAIShutMapkey.db_app_size = 0;

  MY_LOG(m_i4AELogLevel, AE_LOG_LV_3,
         "[startAIShutter][DB_key] sensor_id(0x%x) action(%d)"
         " project(%d) sensor_mode(%d) custom_00(%d) app(%d)"
         " cameramodule(%d) sensorfeature(%d) customfeature(%d)\n",
         rAIShutMapkey.db_sensor_id, rAIShutMapkey.db_action,
         rAIShutMapkey.db_project, rAIShutMapkey.db_sensor_mode,
         rAIShutMapkey.db_custom_00, rAIShutMapkey.db_app,
         rAIShutMapkey.db_camera_module, rAIShutMapkey.db_sensor_feature,
         rAIShutMapkey.db_custom_feature);

  /* start readAIShuuterDB */
  feature_db_ParamMap feature_DBKeyStatus = { 0 };
  feature_db_ParamMap feature_paramMap = { 0 };
  feature_db_all_ParamPtr feature_paramData = { 0 };

  feature_paramMap.db_CustomIDFeature = rAIShutMapkey.db_custom_00;
  feature_paramMap.db_ProjectIDFeature = rAIShutMapkey.db_project;
  feature_paramMap.db_SensorIDFeature = rAIShutMapkey.db_sensor_id;
  feature_paramMap.db_ActionIDFeature = rAIShutMapkey.db_action;
  feature_paramMap.db_SensorModeIDFeature = rAIShutMapkey.db_sensor_mode;
  feature_paramMap.db_AppIDFeature = rAIShutMapkey.db_app;
  feature_paramMap.db_FeatureParamID = 0;
  feature_paramMap.db_CameraModuleIDFeature = rAIShutMapkey.db_camera_module;
  feature_paramMap.db_SensorFeatureIDFeature =
    rAIShutMapkey.db_sensor_feature;
  feature_paramMap.db_CustomFeatureIDFeature =
    rAIShutMapkey.db_custom_feature;
  feature_paramMap.db_AppSizeIDFeature = rAIShutMapkey.db_app_size;

  // FeatureDB ReadData
  FeatureUtil_LoadData_In pLoadData_in = { 0, 0, 0 };
  pLoadData_in.m_paramap = &feature_paramMap;
  pLoadData_in.m_helper = &m_FeatureHelper[idx];
  feature_all_Param* pLoadData_out = &featurebuff;
  FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_LOAD_DATA,
    reinterpret_cast<void*>(&pLoadData_in),
    sizeof(feature_db_ParamMap),
    reinterpret_cast<void*>(pLoadData_out),
    sizeof(feature_all_Param));

  // FeatureDB GetKeyStatus
  FeatureUtil_GetKeyStatus_In pGetKeyStatus_in = { 0, 0 };
  pGetKeyStatus_in.m_helper = &m_FeatureHelper[idx];
  feature_db_ParamMap* pGetKeyStatus_out = &feature_DBKeyStatus;
  FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_GET_DB_KEY,
  reinterpret_cast<void*>(&pGetKeyStatus_in),
  sizeof(FeatureUtil_GetKeyStatus_In),
  reinterpret_cast<void*>(pGetKeyStatus_out),
  sizeof(feature_db_ParamMap));

  MY_LOG(m_i4AELogLevel, AE_LOG_LV_3,
      "[readAIShutterDB] AI feature db version:%d "
      " paramMap:(%zu)(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d) / "
      " [feature_db] "
      " DBKeyStatus:(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
      getModuleVersion(), sizeof(feature_paramMap),
      feature_paramMap.db_CustomIDFeature,
      feature_paramMap.db_ProjectIDFeature,
      feature_paramMap.db_SensorIDFeature,
      feature_paramMap.db_ActionIDFeature,
      feature_paramMap.db_SensorModeIDFeature,
      feature_paramMap.db_AppIDFeature,
      feature_paramMap.db_CameraModuleIDFeature,
      feature_paramMap.db_SensorFeatureIDFeature,
      feature_paramMap.db_CustomFeatureIDFeature,
      feature_paramMap.db_AppSizeIDFeature,
      feature_DBKeyStatus.db_CustomIDFeature,
      feature_DBKeyStatus.db_ProjectIDFeature,
      feature_DBKeyStatus.db_SensorIDFeature,
      feature_DBKeyStatus.db_ActionIDFeature,
      feature_DBKeyStatus.db_SensorModeIDFeature,
      feature_DBKeyStatus.db_AppIDFeature,
      feature_DBKeyStatus.db_FeatureParamID,
      feature_DBKeyStatus.db_CameraModuleIDFeature,
      feature_DBKeyStatus.db_SensorFeatureIDFeature,
      feature_DBKeyStatus.db_CustomFeatureIDFeature,
      feature_DBKeyStatus.db_AppSizeIDFeature);

  AE_memcpy(pAIShutterDB, &(featurebuff.aishut_group),
                        sizeof(aishut_db_group));
}

int32_t AeMgrAdapt::GetInitSetting(const mtk_3a_config& config,
                                   const Mgr3AParam& mgr_param,
                                   AeInfo* const info_out) {
  auto& idx = config.sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& s_info = config.sensor_static_info_array.at(idx);
  mtk::hal3a::SensorInitialDynamicInfo sensor_init_dynamic_info =
      config.sensor_init_dynamic_info;
  auto& config_out = info_out->ae_config;
  MBOOL bIsConfig = MTRUE;

  //=======
  const IMetadata& _appmeta = config.static_meta;
  // setup min. iso
  IMetadata::IEntry SENSITIVITYEntry =
      _appmeta.entryFor(MTK_SENSOR_INFO_SENSITIVITY_RANGE);
  MUINT32 u4MIN_SENSITIVITY = 100;    // default value
  if (!SENSITIVITYEntry.isEmpty()) {  // SENSITIVITYEntry non Empty
    u4MIN_SENSITIVITY = SENSITIVITYEntry.itemAt(0, Type2Type<MINT32>());
  } else {
    MY_LOGE("[%s:%d] sensor metadata isEmpty !", __FUNCTION__, __LINE__);
  }
  sensor_init_dynamic_info.gain_iSO = u4MIN_SENSITIVITY;
  //=====================

  MY_LOGD(
      "[CAT][AE] sensor_index:%d Dev:%d Config_sensor_id:%d fno:%.3f "
      "focal_length:%.3f gtbl_num:%d gain_iso:%d gain_type:%d "
      "gain_step_unit:%d dgain_step_unit:%d\n",
      idx, dev, s_info.sensor_id, config.fno, config.focal_length,
      sensor_init_dynamic_info.real_gain_table_size / 4,
      sensor_init_dynamic_info.gain_iSO,
      sensor_init_dynamic_info.gain_type,
      sensor_init_dynamic_info.gain_step_unit,
      sensor_init_dynamic_info.dgain_step_unit);
  for (uint32_t i = 0; i < SENSOR_SCENARIO_ID_MAX; i++) {
    MY_LOGD(
        "[CAT][AE] sensor_index:%d Dev:%d sensor_mode:%d line_time_ns:%d "
        "shutter_step:%d min_time_ns:%d ratio:%d min_gain:%d max_gain:%d "
        "rolling_shutter:%d fine_integ_line:%d exp_margin:%d "
        "max_me_time_us:%d max_se_time_us:%d min_dgain:%d max_dgain:%d "
        "dcg table size=%d, [0]=%d, min/max:%d/%d, merge/gain:%d/%d \n",
        idx, dev, i, sensor_init_dynamic_info.by_sensor_mode_info[i].line_time,
        sensor_init_dynamic_info.by_sensor_mode_info[i].shutter_step,
        sensor_init_dynamic_info.by_sensor_mode_info[i].min_time_ns,
        sensor_init_dynamic_info.by_sensor_mode_info[i].bin_sum_ratio,
        sensor_init_dynamic_info.by_sensor_mode_info[i].min_gain,
        sensor_init_dynamic_info.by_sensor_mode_info[i].max_gain,
        sensor_init_dynamic_info.by_sensor_mode_info[i].rolling_shutter,
        sensor_init_dynamic_info.by_sensor_mode_info[i].fine_integ_line,
        sensor_init_dynamic_info.by_sensor_mode_info[i].exp_margin,
        sensor_init_dynamic_info.by_sensor_mode_info[i].max_me_time_us,
        sensor_init_dynamic_info.by_sensor_mode_info[i].max_se_time_us,
        sensor_init_dynamic_info.by_sensor_mode_info[i].min_dgain,
        sensor_init_dynamic_info.by_sensor_mode_info[i].max_dgain,
        sensor_init_dynamic_info.by_sensor_mode_info[i].real_ratio_table_size,
        sensor_init_dynamic_info.by_sensor_mode_info[i].ratio_table[0],
        sensor_init_dynamic_info.by_sensor_mode_info[i].min_dcg_raio,
        sensor_init_dynamic_info.by_sensor_mode_info[i].max_dcg_raio,
        sensor_init_dynamic_info.by_sensor_mode_info[i].dcg_merge_mode,
        sensor_init_dynamic_info.by_sensor_mode_info[i].dcg_gain_mode);
  }

  if (m_i4AELogLevel & AE_LOG_LV_3) {
    MUINT32 tbl_num = sensor_init_dynamic_info.real_gain_table_size/4;
    char Tablelog[1024] = {"\0"};
    char tmpString[128] = {"\0"};
    MUINT32 j = 0, tbl_idx = 0;

    AE_memset(tmpString, 0, sizeof(char) * 128);
    if (snprintf(tmpString, sizeof(tmpString), "%s %d",
      __FUNCTION__, tbl_num-1) < 0) {
      MY_LOGE("snprintf error\n");
    }
    AE_strncat(Tablelog, tmpString, sizeof(Tablelog) - strlen(Tablelog) - 1);

    for (j = 0; j < tbl_num; j++) {
        if (snprintf(tmpString, sizeof(tmpString),
          "%d/", sensor_init_dynamic_info.gain_table[j]) < 0) {
          MY_LOGE("snprintf error\n");
        }
        AE_strncat(Tablelog, tmpString,
                   sizeof(Tablelog) - strlen(Tablelog) - 1);
        if ((j+1)%100 == 0) {
          MY_LOGD("GainTbl[%d->%d]:%s\n", j-100+1, j, Tablelog);
          AE_memset(Tablelog, 0, sizeof(char) * 1024);
        } else if (j == (tbl_num-1)) {
          MY_LOGD("GainTbl[%d->%d]:%s\n", j-j%100, tbl_num-1, Tablelog);
        }
    }
  }

  // Set sensor info
  SensorModeInfo sSensorModeInfo;
  GetSensorModeInfo(mgr_param, sensor_init_dynamic_info,
      reinterpret_cast<MINTPTR>(&config.sensor_mode),
      reinterpret_cast<MINTPTR>(&bIsConfig),
      reinterpret_cast<MINTPTR>(&sSensorModeInfo));
  IAeMgr::getInstance().sendAECtrl(
      idx, EAECtrl_SetSensorInfo,
      reinterpret_cast<MINTPTR>(&sSensorModeInfo),
      reinterpret_cast<MINTPTR>(&config.sensor_mode),
      reinterpret_cast<MINTPTR>(&bIsConfig), NULL);

  config_out.m_bEnSWBuffMode = (config.control_config.subsample_count > 1);
  config_out.m_i4SMSubSamples = config.control_config.subsample_count;
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetSMBuffermode,
                                   config_out.m_bEnSWBuffMode,
                                   config_out.m_i4SMSubSamples, NULL, NULL);
  // Set sw subsample
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetSWSubsamplemode, MFALSE,
                                   NULL, NULL, NULL);
  is_subsample_mode = config.is_subsample_mode;
  // Set Fno & focal length
  AE_STATIC_PARAM fno_info;
  if (mock_mode) {
    fno_info.fFNum = 180;
  } else {
    fno_info.fFNum = config.fno;
  }
  if (config_out.m_is_iris_support) {
    if (config.iris_info.fn_cali > 0)
      fno_info.fFNum = config.iris_info.fn_cali;
    else
      MY_LOGE("[%s:%d] Fail to get fn_cali!", __FUNCTION__, __LINE__);
  }
  fno_info.fFocalLength = config.focal_length;
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAFMetaInfo2AE,
                                   reinterpret_cast<MINTPTR>(&fno_info), NULL,
                                   NULL, NULL);
  // Set min/max frame rate
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAEFrameRate,
                                   config.ae_sensor_min_fps,
                                   config.ae_sensor_max_fps, NULL, NULL);
  // Set AOV mode enable
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAOVModeEnable,
                                   config.aov_enable, NULL, NULL,
                                   NULL);

  // Set DB mapping key
  config_out.m_rMappingInfo.db_sensor =
      mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  config_out.m_rMappingInfo.db_app = mgr_param.db_key.eApp;
  config_out.m_rMappingInfo.db_flash = mgr_param.db_key.eFlash;
  config_out.m_rMappingInfo.db_project = mgr_param.db_key.eProject;
  config_out.m_rMappingInfo.db_feature = mgr_param.db_key.eFeature;
  config_out.m_rMappingInfo.db_sensor_feature =
      static_cast<int>(mgr_param.db_key.eSensorFeature);
  config_out.m_rMappingInfo.db_custom_feature =
      static_cast<int>(mgr_param.db_key.eCustomFeature);
  config_out.m_rMappingInfo.db_custom_feature2 =
      static_cast<int>(mgr_param.db_key.eCustomFeature2);
  config_out.m_rMappingInfo.db_custom =
      static_cast<int>(mgr_param.db_key.eCustom);
  config_out.m_rMappingInfo.db_sensor_mode =
      static_cast<int>(mgr_param.db_key.eSensorMode);
  config_out.m_rMappingInfo.db_fps =
      static_cast<int>(mgr_param.db_key.eFPS);
  config_out.m_rMappingInfo.db_camera_module =
      static_cast<int>(mgr_param.db_key.eCameraModule);
  IAeMgr::getInstance().sendAECtrl(
      idx, EAECtrl_SetParamKey,
      reinterpret_cast<MINTPTR>(&(config_out.m_rMappingInfo)), NULL, NULL,
      NULL);

  config_out.m_eSensorMode = config.sensor_mode;
  config_out.eAETargetMode = (eAETargetMODE)config.ae_target_mode;
  config_out.i4ValidExpNum = config.ae_valid_exp;

  SetCusInitSettingParam(config, mgr_param);
  IAeMgr::getInstance().sendAECtrl(
      idx, EAECtrl_GetInitSetting, config_out.m_eSensorMode,
      config_out.eAETargetMode, config_out.i4ValidExpNum, NULL);

  return 0;
}

int32_t AeMgrAdapt::Start(const mtk_3a_start& start,
                          const Mgr3AParam& mgr_param,
                          AeInfo* const info_out) {
  return 0;
}

MINT32 CapLevel2ExpEnum(MINT32 CapExpLevel) {
  MINT32 AEExpEnum = AE_EXP_MODE_NE;
  switch (CapExpLevel) {
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_DUMMY:
      AEExpEnum = AE_EXP_MODE_VVSE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT_SHORT:
      AEExpEnum = AE_EXP_MODE_SSE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT:
      AEExpEnum = AE_EXP_MODE_SE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL:
      AEExpEnum = AE_EXP_MODE_NE;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_MEDIUM:
      AEExpEnum = AE_EXP_MODE_ME;
      break;
    case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_LONG:
      AEExpEnum = AE_EXP_MODE_LE;
      break;
    default:
      AEExpEnum = AE_EXP_MODE_UNKNOWN_T;
      break;
  }
  return AEExpEnum;
}

int32_t SetFDinfo(ae_algo_pf_face& DstFaces,
                  const MtkCameraFaceMetadata* SrcFaces) {
  if (SrcFaces != NULL) {
    DstFaces.fd_mag_num = SrcFaces->magicNo;

    // Define FD area number
    if (SrcFaces->number_of_faces > MAX_NUM_OF_FACE) {
      DstFaces.fd_win.count = MAX_NUM_OF_FACE;
    } else {
      DstFaces.fd_win.count = SrcFaces->number_of_faces;
    }

    for (MUINT32 ifaceIdx = 0; ifaceIdx < DstFaces.fd_win.count; ifaceIdx++) {
      DstFaces.fd_win.areas[ifaceIdx].left =
          SrcFaces->faces[ifaceIdx].rect[0];
      DstFaces.fd_win.areas[ifaceIdx].right =
          SrcFaces->faces[ifaceIdx].rect[2];
      DstFaces.fd_win.areas[ifaceIdx].top =
          SrcFaces->faces[ifaceIdx].rect[1];
      DstFaces.fd_win.areas[ifaceIdx].bottom =
          SrcFaces->faces[ifaceIdx].rect[3];
      DstFaces.fd_win.areas[ifaceIdx].weight = 1;
      // new FD info +
      DstFaces.fd_win.areas[ifaceIdx].id = SrcFaces->faces[ifaceIdx].id;
      DstFaces.fd_win.areas[ifaceIdx].type = SrcFaces->faces_type[ifaceIdx];
      DstFaces.fd_win.areas[ifaceIdx].landmark_rip =
          SrcFaces->fld_rip[ifaceIdx];
      DstFaces.fd_win.areas[ifaceIdx].landmark_rop =
          SrcFaces->fld_rop[ifaceIdx];
      DstFaces.fd_win.areas[ifaceIdx].rop =
          SrcFaces->posInfo[ifaceIdx].rop_dir;
      DstFaces.fd_win.areas[ifaceIdx].motion[0] =
          SrcFaces->motion[ifaceIdx][0];
      DstFaces.fd_win.areas[ifaceIdx].motion[1] =
          SrcFaces->motion[ifaceIdx][1];
      // landmark cv
      DstFaces.fd_win.areas[ifaceIdx].landmark_cv = SrcFaces->fa_cv[ifaceIdx];
      if (SrcFaces->fa_cv[ifaceIdx] > 0) {
        // left eye
        DstFaces.fd_win.areas[ifaceIdx].landmark[0][0] =
            SrcFaces->leyex0[ifaceIdx];
        DstFaces.fd_win.areas[ifaceIdx].landmark[0][1] =
            SrcFaces->leyey0[ifaceIdx];
        DstFaces.fd_win.areas[ifaceIdx].landmark[0][2] =
            SrcFaces->leyex1[ifaceIdx];
        DstFaces.fd_win.areas[ifaceIdx].landmark[0][3] =
            SrcFaces->leyey1[ifaceIdx];
        // right eye
        DstFaces.fd_win.areas[ifaceIdx].landmark[1][0] =
            SrcFaces->reyex0[ifaceIdx];
        DstFaces.fd_win.areas[ifaceIdx].landmark[1][1] =
            SrcFaces->reyey0[ifaceIdx];
        DstFaces.fd_win.areas[ifaceIdx].landmark[1][2] =
            SrcFaces->reyex1[ifaceIdx];
        DstFaces.fd_win.areas[ifaceIdx].landmark[1][3] =
            SrcFaces->reyey1[ifaceIdx];
        // mouth
        DstFaces.fd_win.areas[ifaceIdx].landmark[2][0] =
            SrcFaces->mouthx0[ifaceIdx];
        DstFaces.fd_win.areas[ifaceIdx].landmark[2][1] =
            SrcFaces->mouthy0[ifaceIdx];
        DstFaces.fd_win.areas[ifaceIdx].landmark[2][2] =
            SrcFaces->mouthx1[ifaceIdx];
        DstFaces.fd_win.areas[ifaceIdx].landmark[2][3] =
            SrcFaces->mouthy1[ifaceIdx];
      }

      // race info
      DstFaces.race_idx[ifaceIdx] = SrcFaces->RaceLabel[ifaceIdx];
      // 0: ASIAN, 1: WHITE, 2: BLACK, 3: INDIAN
      for (MUINT32 i = 0; i < AE_RACE_NUM; i++) {
        DstFaces.race_cv[ifaceIdx][i] = SrcFaces->RaceCV[ifaceIdx][i];
      }
    }
  }

  return 0;
}

int32_t AeMgrAdapt::SetParams(const mtk_3a_param& param,
                              const Mgr3AParam& mgr_param,
                              AeInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& input = info_out->ae_input;
  auto& calc_out = info_out->ae_calc;

  mgr_param._3a_output->ae.ReLoadInfo();

  SetCusPerframeParam(param, mgr_param);

  input.is_dummy_request = param.is_dummy_request;
  IAeMgr::getInstance().sendAECtrl(
        idx, EAECtrl_IsDummyRequest, (MBOOL)param.is_dummy_request,
        NULL, NULL, NULL);
  if (param.is_dummy_request) {
    return 0;
  }
  // flciker info
  uint64_t id = 0;
  flicker_output_ctrl::Value flicker_out = {};
  auto ret = mgr_param._3a_output->flicker.ReadLast(id, flicker_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get flicker last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto flicker_info =
      reinterpret_cast<const flicker_output_info*>(flicker_out.sp_vec->data());
  // AF info
  id = 0;
  af_output_ctrl::Value af_out = {};
  ret = mgr_param._3a_output->af.ReadLast(id, af_out);
  if (ret != 0) {
    return 0;
  }
  auto af_info = reinterpret_cast<const af_output_info*>(af_out.sp_vec->data());
  //
  id = 0;
  awb_output_ctrl::Value awb_out = {};
  ret = mgr_param._3a_output->awb.ReadLast(id, awb_out);
  if (ret != 0) {
    return 0;
  }
  auto awb_info =
      reinterpret_cast<const awb_output_info*>(awb_out.sp_vec->data());
  //
  id = 0;
  ir_output_ctrl::Value ir_out = {};
  ret = mgr_param._3a_output->ir.ReadLast(id, ir_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get IR last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto ir_info = reinterpret_cast<const ir_output_info*>(ir_out.sp_vec->data());

  //
  id = 0;
  sensor_output_ctrl::Value sensor_out = {};
  ret = mgr_param._3a_output->sensor.ReadLast(id, sensor_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get sensor last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto sensor_info =
      reinterpret_cast<const sensor_output_info*>(sensor_out.sp_vec->data());

  input.rAEParam.bIsAELock = param.ae_lock;
  input.rAEParam.bBlackLvlLock = param.black_level_lock;
  input.rAEParam.i4MinFps = param.ae_sensor_min_fps;
  input.rAEParam.i4MaxFps = param.ae_sensor_max_fps;
  input.rAEParam.u4AeMeterMode = param.ae_meter_mode;
  input.rAEParam.i4RotateDegree = 0;
  input.rAEParam.i4IsoSpeedMode = param.ae_iso_speed_mode;
  input.rAEParam.i4ExpIndex = param.ae_exp_index;
  input.rAEParam.fExpCompStep = param.ae_exp_step;
  input.rAEParam.u4AeMode = param.ae_mode;
  input.rAEParam.i4DenoiseMode = param.denoise_mode;
  input.rAEParam.u4SceneMode = param.scene_mode;
  input.rAEParam.u1HdrMode = param.hdr_mode;
  input.rAEParam.i4ZoomRatio = param.zoom_ratio;
  input.rAEParam.i4ConvergenceSpeed = param.ae_convergence_speed;
  input.rAEParam.i4AE_custom_metering_table_mode =
      param.ae_custom_metering_table_mode;
  input.rAEParam.ae_custom_metering_table = param.ae_custom_metering_table;
  input.rAEParam.i4AE_clusive_roi_mode = param.ae_clusive_roi_mode;
  input.rAEParam.ae_clusive_roi = param.ae_clusive_roi;
  input.hdr_ratio = param.ae_hdr_ratio;
  input.i4FlickerScore50 = flicker_info->flickerScore50;
  input.i4FlickerScore60 = flicker_info->flickerScore60;
  input.i4FlickerScoreActive = flicker_info->flickerScoreActive;

  input.rAEParam.u4FlickerFrequency = 0;
  // decide flicker frequency by output of flicker algo
  if (flicker_info->flicker_sensor_enable &&
    flicker_info->flickerState == FLK_DETECT_NONE) {
    // AE algo will *2 for shutter calculation
    input.rAEParam.u4FlickerFrequency =
      flicker_info->flicker_sensor_result.flicker_frequency / 2;
  } else {
    if (flicker_info->flickerState == FLK_DETECT_50HZ)
      input.rAEParam.u4FlickerFrequency = 50;
    if (flicker_info->flickerState == FLK_DETECT_60HZ)
      input.rAEParam.u4FlickerFrequency = 60;
  }
  MY_LOGW_IF(input.rAEParam.u4FlickerFrequency == 0,
    "[WARNING] invalid flicker freq.: sensor_en:%d, state:%d\n",
    flicker_info->flicker_sensor_enable,
    flicker_info->flickerState);

  for (auto i = 0; i < 9; ++i) {
    input.rAEParam.rMeteringAreas.rAreas[i].i4Left =
        param.ae_region.areas[i].left;
    input.rAEParam.rMeteringAreas.rAreas[i].i4Top =
        param.ae_region.areas[i].top;
    input.rAEParam.rMeteringAreas.rAreas[i].i4Right =
        param.ae_region.areas[i].right;
    input.rAEParam.rMeteringAreas.rAreas[i].i4Bottom =
        param.ae_region.areas[i].bottom;
    input.rAEParam.rMeteringAreas.rAreas[i].i4Weight =
        param.ae_region.areas[i].weight;
  }
  input.rAEParam.rMeteringAreas.u4Count = param.ae_region.count;

  if (param.ae_manualarea_roi.size() == 5 && param.ae_manualarea_roi[0] == 1) {
    // {enable, Xoffset, Yoffset, Width, Height}
    input.rAEParam.u4ZoomXOffset = param.ae_manualarea_roi[1];
    input.rAEParam.u4ZoomYOffset = param.ae_manualarea_roi[2];
    input.rAEParam.u4ZoomWidth = param.ae_manualarea_roi[3];
    input.rAEParam.u4ZoomHeight = param.ae_manualarea_roi[4];
  } else {
    input.rAEParam.u4ZoomXOffset = param.prv_crop_region.left;
    input.rAEParam.u4ZoomYOffset = param.prv_crop_region.top;
    input.rAEParam.u4ZoomWidth =
        (param.prv_crop_region.right - param.prv_crop_region.left);
    input.rAEParam.u4ZoomHeight =
        (param.prv_crop_region.bottom - param.prv_crop_region.top);
  }
  input.rAEParam.i4MStreamHDRMode = param.multiexp_hdr_mode;
  input.rAEParam.eAETargetMode = (eAETargetMODE)param.ae_target_mode;
  input.rAEParam.i4ValidExpNum = param.ae_valid_exp;
  input.rAEParam.eSensorMode = param.fast_switch_param.sensor_mode;
  input.rAEParam.tg_width = param.fast_switch_param.tg_size.w;
  input.rAEParam.tg_height = param.fast_switch_param.tg_size.h;

  input.rAEParam.eAETargetModeNext =
      (eAETargetMODE)(param.fast_switch_param.ae_target_mode_next);
  input.rAEParam.i4ValidExpNumNext = param.fast_switch_param.ae_valid_exp_next;
  input.rAEParam.eSensorModeNext = param.fast_switch_param.ae_sensor_mode_next;
  input.rAEParam.eSensorFeatureNext =
    param.fast_switch_param.ae_sensor_feature_mode_next;
  input.rAEParam.bIsSeamless = param.fast_switch_param.is_seamless;
  // copy ae_exp_level to vAEExpMode first (vector copy)
  input.rAEParam.vAEExpMode = param.ae_exp_level;
  // parsing exposure level to AE exposure mode for every element
  for (int i = 0; i < param.ae_exp_level.size(); i++) {
    input.rAEParam.vAEExpMode[i] = CapLevel2ExpEnum(param.ae_exp_level[i]);
    if (input.rAEParam.vAEExpMode[i] < 0) {
      MY_LOGE("vAEExpMode[%d] < 0, set AEExpEnum to 0\n", i);
      input.rAEParam.vAEExpMode[i] = 0;
    }
  }
  // sync3A declares that if req=0, AE sync flow should not be actived
  // so sync2a_mode will be set as false by force
  int32_t i4Sync2AMode = 0;
  i4Sync2AMode = (static_cast<int32_t>(param.request_id) == 0) ? 0 :
                       param.sync2a_mode;
  switch (i4Sync2AMode) {
    case mtk::hal3a::kSYNC2A_MODE_OFF:
      i4Sync2AMode = SYNC2A_MODE_OFF;
      break;
    case mtk::hal3a::kSYNC2A_MODE_SYNC:
      i4Sync2AMode = SYNC2A_MODE_SYNC;
      break;
    case mtk::hal3a::kSYNC2A_MODE_ALIGN:
      i4Sync2AMode = SYNC2A_MODE_ALIGN;
      break;
  }
  input.i4Sync2AMode = i4Sync2AMode;
  input.i4MasterCamIdx = param.sync2a_mode != mtk::hal3a::kSYNC2A_MODE_OFF
    ? (param.ae_master_idx != -1
    ? param.ae_master_idx : param.master_idx) : idx;
  input.i4FOVMagNum = 0;
  for (int i = 0; i < param.r_sync3a_control_info.fov_result.size(); i++) {
    if (idx == param.r_sync3a_control_info.fov_result[i].master_idx) {
      input.i4FOVMagNum =
        param.r_sync3a_control_info.fov_result[i].master_mag_num;
      break;
    } else if (idx == param.r_sync3a_control_info.fov_result[i].slave_idx) {
      input.i4FOVMagNum =
        param.r_sync3a_control_info.fov_result[i].slave_mag_num;
      break;
    }
  }

  input.rAeCustParam = reinterpret_cast<const void*>(&param.custom_param);
  input.i4RequestNum = param.request_id;
  input.i4IsLowFps = param.low_fps;
  //
  input.ext_set_converge = param.set_converge;

  // Sensor param
  input.i8FrameDuration = param.sensor_frame_duration;
  input.i8ExposureTime = param.sensor_exposure;
  input.i4Sensitivity = param.sensor_sensitivity;

  input.awb_pregain2.i4R = awb_info->awb_stat_config.pregain2_r;
  input.awb_pregain2.i4G = awb_info->awb_stat_config.pregain2_g;
  input.awb_pregain2.i4B = awb_info->awb_stat_config.pregain2_b;
  input.awb_cct = awb_info->awb_isp_info.cct;

  // FD related info
  input.bIsFDReady = param.is_fd_ready;
  input.fd_enable = param.is_fd_enable;
  input.i8FaceDecTime = param.faces.timestamp;
  SetFDinfo(input.prFaces, &param.faces);

  input.cafSearchIng = af_info->res_caf_searching;
  input.cafReqDiffEv_x1000 = af_info->res_caf_req_diffev_x1000;
  if (ir_info->ir_isp_info.isp_mode == ISP_COLOR)
    input.ir_isp_mode = ISP_COLOR_MODE;
  else
    input.ir_isp_mode = ISP_MONO_MODE;
  input.iris_status = param.iris_info.iris_status & 0x03;
  input.iris_current_pos = (MUINT32)(100 * param.iris_info.fn_cali);
  input.i4Subsample_Sync =
      is_subsample_mode ? param.subsample_sync_info : MTRUE;
  input.m_rMappingInfo.db_sensor =
      mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  input.m_rMappingInfo.db_app = mgr_param.db_key.eApp;
  input.m_rMappingInfo.db_flash = mgr_param.db_key.eFlash;
  input.m_rMappingInfo.db_project = mgr_param.db_key.eProject;
  input.m_rMappingInfo.db_feature = mgr_param.db_key.eFeature;
  input.m_rMappingInfo.db_sensor_feature =
      static_cast<int>(mgr_param.db_key.eSensorFeature);
  input.m_rMappingInfo.db_custom_feature =
      static_cast<int>(mgr_param.db_key.eCustomFeature);
  input.m_rMappingInfo.db_custom_feature2 =
      static_cast<int>(mgr_param.db_key.eCustomFeature2);
  input.m_rMappingInfo.db_custom =
      static_cast<int>(mgr_param.db_key.eCustom);
  input.m_rMappingInfo.db_sensor_mode =
      static_cast<int>(mgr_param.db_key.eSensorMode);
  input.m_rMappingInfo.db_fps =
      static_cast<int>(mgr_param.db_key.eFPS);
  input.m_rMappingInfo.db_camera_module =
      static_cast<int>(mgr_param.db_key.eCameraModule);
  // copy ccm info for ae algo
  for (int i = 0; i < 9; i++) {
    input.i4CCM[i] = mgr_param.ccm[i];
  }
  // AIMUB related member
  MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[%s:%d] param.mfb_mode:%d",
           __FUNCTION__, __LINE__, param.mfb_mode);
  input.u1EnAisZsl = (param.mfb_mode == MTK_MFNR_FEATURE_MFB_AIS) ? 1 : 0;

  // OT info
  UpdateOTMotion(idx, reinterpret_cast<MINTPTR>(&(param.ot_info)));

  if (input.rAEParam.bIsSeamless) {
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_1, "[%s:%d] bIsSeamless:%d set sensor "
           "mode\n", __FUNCTION__, __LINE__, input.rAEParam.bIsSeamless);
    // Set sensor info
    MBOOL bIsConfig = MFALSE;
    mtk::hal3a::SensorInitialDynamicInfo sensor_init_dynamic_info =
        mgr_param.comm->sensor_init_dynamic_info;
    SensorModeInfo sSensorModeInfo;
    GetSensorModeInfo(mgr_param, sensor_init_dynamic_info,
        reinterpret_cast<MINTPTR>(&input.rAEParam.eSensorMode),
        reinterpret_cast<MINTPTR>(&bIsConfig),
        reinterpret_cast<MINTPTR>(&sSensorModeInfo));
    IAeMgr::getInstance().sendAECtrl(
        idx, EAECtrl_SetSensorInfo,
        reinterpret_cast<MINTPTR>(&sSensorModeInfo),
        reinterpret_cast<MINTPTR>(&input.rAEParam.eSensorMode),
        reinterpret_cast<MINTPTR>(&bIsConfig), NULL);
  }

  // Get sensor provider info (gyro/acce/light...)
  input.gyro_valid = param.gyro_valid;
  input.gyro_time_stamp = param.gyro_data.timestamp;
  input.gyro_value[0] = param.gyro_data.gyro[0];
  input.gyro_value[1] = param.gyro_data.gyro[1];
  input.gyro_value[2] = param.gyro_data.gyro[2];
  input.acce_valid = param.acce_valid;
  input.acce_time_stamp = param.acce_data.timestamp;
  input.acce_value[0] = param.acce_data.acceleration[0];
  input.acce_value[1] = param.acce_data.acceleration[1];
  input.acce_value[2] = param.acce_data.acceleration[2];
  input.light_valid = param.light_valid;
  input.light_time_stamp = param.light_data.timestamp;
  input.light_value = param.light_data.light;

  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &input, sizeof(input)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_setAEParams, &group, sizeof(group), NULL, 0);

  // flash calibration
  flash_calib_en = (param.flash_full_cali_en || param.flash_fast_cali_en);
  if (flash_calib_en) {
    uint64_t id = 0;
    flash_output_ctrl::Value flash_out = {};
    auto ret = mgr_param._3a_output->flash.ReadLast(id, flash_out);
    if (ret != 0) {
      return 0;
    }
    auto flash_info =
        reinterpret_cast<const flash_output_info*>(flash_out.sp_vec->data());

    if (flash_info->aeSetting.updatePreviewParams) {
      IAeMgr::getInstance().sendAECtrl(
          idx, EAECtrl_SetPreviewParams,
          reinterpret_cast<MINTPTR>(&(flash_info->aeSetting.expTable)), NULL,
          NULL, NULL);
    }
    IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_EnableAE, MFALSE, NULL, NULL,
                                     NULL);
  } else {
    IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_EnableAE, MTRUE, NULL, NULL,
                                     NULL);
  }
  // sensor_mgr flicker information
  bool sensor_enabled;
  sensor_flicker_result sensor_result;
  if (sensor_info->flicker_primary_type == kSensorTypeFlicker) {
    sensor_enabled = flicker_info->flicker_sensor_enable;
  } else {
    sensor_enabled = flicker_info->als_enable;
  }

//  if (sensor_enabled) {
  // get result from flicker sensor or als sensor,
  // depended on what flicker algo assigns
  sensor_result = flicker_info->flicker_sensor_result;
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_NotifyFlickerDetection,
    sensor_enabled ? sensor_result.flicker_status_secondary : MTRUE,
    sensor_enabled ? sensor_result.flicker_status : MTRUE,
    sensor_enabled, NULL);
//  }

  return 0;
}

int32_t AeMgrAdapt::Calculate(const mtk_3a_request& request,
                              const Mgr3AParam& mgr_param,
                              AeInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& calc_out = info_out->ae_calc;
  auto& input = info_out->ae_input;

  SetCusRequest(request, mgr_param);

  calc_out.need_skip_ae = input.is_dummy_request ? MTRUE : MFALSE;
  calc_out.doAE_option = 0;  // reset

  if (mock_mode) {
    return 0;
  }

  if (request.stt_buf.buf == nullptr) {
    MY_LOGE("stt buf is null !");
    return 0;
  }
  if (!request.stt_buf.buf->ae_awb_stats_enabled) {
    MY_LOGE("aao is not enabled !");
    return 0;
  }

  // AI Seg related
  AE_AISEG_INPUT_INFO AiSegInput = {0};
  // 1. check if AI Seg is enabled
  if (aiseg_en) {
    AiSegInput.is_enabled = mgr_param.aiseg.aiseg_output.is_enabled;
    AiSegInput.is_output_valid =
      mgr_param.aiseg.aiseg_output.is_output_valid;
    // 2. check if info from AI Seg is valid
    if (AiSegInput.is_enabled && AiSegInput.is_output_valid) {
      AiSegInput.request_id = mgr_param.aiseg.aiseg_output.request_id;
      AiSegInput.map_width = mgr_param.aiseg.aiseg_output.map_width;
      AiSegInput.map_height = mgr_param.aiseg.aiseg_output.map_height;
      AiSegInput.map_size = mgr_param.aiseg.aiseg_output.map_size;
      AiSegInput.semantic_class_ver =
        mgr_param.aiseg.aiseg_output.semantic_class_ver;
      AiSegInput.person_class_ver =
        mgr_param.aiseg.aiseg_output.person_class_ver;
      AiSegInput.fd_num = mgr_param.aiseg.aiseg_output.fd_num;
      for (auto i = 0; i < AISEG_MAX_FD_METER_AREAS; ++i) {
        AE_memcpy(&(AiSegInput.fd_area[i]),
               &(mgr_param.aiseg.aiseg_output.fd_area[i]),
               sizeof(ae_aiseg_fd_area_t));
        AE_memcpy(&(AiSegInput.fs_info[i]),
               &(mgr_param.aiseg.aiseg_output.fs_info[i]),
               sizeof(ae_aiseg_aifs_fd_info_t));
      }
      AE_memcpy(&AiSegInput.ai3ao_crop,
             &(mgr_param.aiseg.aiseg_output.ai3ao_crop),
             sizeof(ae_aiseg_ai3ao_crop_t));
      auto map_ptr = reinterpret_cast<const aiseg_map_t*>
                   (mgr_param.aiseg.aiseg_output.map_ptr.get());
      AiSegInput.aiseg_semantic_map_addr =
        reinterpret_cast<const void*>(map_ptr->semantic_map);
      if (AiSegInput.aiseg_semantic_map_addr == nullptr)
        MY_LOGE("NULL AISA POINTER!\n");
      AiSegInput.aiseg_person_map_addr =
        reinterpret_cast<const void*>(map_ptr->person_map);
      if (AiSegInput.aiseg_person_map_addr == nullptr)
        MY_LOGE("NULL AIFA POINTER!\n");
      AiSegInput.aifs_req_id = mgr_param.aiseg.aiseg_output.fs_req_id;
      AiSegInput.aifs_is_output_valid =
        mgr_param.aiseg.aiseg_output.fs_is_output_valid;
      AiSegInput.aifs_max_fd_num =
        mgr_param.aiseg.aiseg_output.aifs_max_fd_num;
      AiSegInput.aifs_fd_num = mgr_param.aiseg.aiseg_output.aifs_fd_num;

      // person detection
      AiSegInput.det_info.detect_count =
        mgr_param.aiseg.aiseg_output.det_info.detect_count;
      AE_memset(&(AiSegInput.det_info.det_area), 0,
        sizeof(ae_aiseg_det_area_t)*AISEG_MAX_DETECT_AREAS);
      for (auto i = 0; i < AiSegInput.det_info.detect_count; ++i) {
        AE_memcpy(&(AiSegInput.det_info.det_area[i]),
               &(mgr_param.aiseg.aiseg_output.det_info.det_area[i]),
               sizeof(ae_aiseg_det_area_t));
      }
      AiSegInput.det_info.class_ver =
        mgr_param.aiseg.aiseg_output.det_info.class_ver;
    } else {
      MY_LOG(m_i4AELogLevel, AE_LOG_LV_1,
        "[AISeg] info will not be sent to algo. "
        "is_enabled:%d is_output_valid:%d\n",
        AiSegInput.is_enabled, AiSegInput.is_output_valid);
    }
  } else {
    AiSegInput.is_enabled = MFALSE;
  }
  MY_LOG(m_i4AELogLevel, AE_LOG_LV_2,
    "[AISeg] map_size:%d sp_addr:%p use_count:%lld "
    "semantic_map:%p person_map:%p "
    "<PD> det_count:%d class_ver:%u "
    "areas[0]:%d/%d/%d/%d/%d/%d\n",
    AiSegInput.map_size,
    mgr_param.aiseg.aiseg_output.map_ptr.get(),
    mgr_param.aiseg.aiseg_output.map_ptr.use_count(),
    AiSegInput.aiseg_semantic_map_addr,
    AiSegInput.aiseg_person_map_addr,
    AiSegInput.det_info.detect_count, AiSegInput.det_info.class_ver,
    AiSegInput.det_info.det_area[0].left,
    AiSegInput.det_info.det_area[0].right,
    AiSegInput.det_info.det_area[0].top,
    AiSegInput.det_info.det_area[0].bottom,
    AiSegInput.det_info.det_area[0].score,
    AiSegInput.det_info.det_area[0].type);

  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAISegInfo,
    reinterpret_cast<MINTPTR>(&(AiSegInput)), NULL, NULL, NULL);

  // PrepareCalcBuffer
  if (!PrepareCalcBuffer(mgr_param, info_out)) {
    return 0;
  }
  // +++ for AAO/AAHO dump
  auto& aao_buf = request.stt_buf.buf->ae_awb_stats.aao_buf;
  auto& aaho_buf = request.stt_buf.buf->ae_awb_stats.aaho_buf;
  AE_STAT_PTR_INPUT ae_stat;
  ae_stat.pAAOAddr = NULL;
  ae_stat.pAAHOAddr1 = NULL;
  ae_stat.pAAHOAddr2 = NULL;
  ae_stat.pAAHOAddr3 = NULL;
  ae_stat.pAAOAddr = reinterpret_cast<const void*>(
      reinterpret_cast<intptr_t>(request.stt_buf.buf) + aao_buf.offset);
  switch (request.stt_buf.buf->pipeline_config.num_of_core) {
    case 3:
      ae_stat.pAAHOAddr3 = reinterpret_cast<const void*>(
          reinterpret_cast<intptr_t>(request.stt_buf.buf) + aaho_buf.offset +
          MTK_CAM_UAPI_AAHO_HIST_SIZE * 2);
    case 2:
      ae_stat.pAAHOAddr2 = reinterpret_cast<const void*>(
          reinterpret_cast<intptr_t>(request.stt_buf.buf) + aaho_buf.offset +
          MTK_CAM_UAPI_AAHO_HIST_SIZE);
    case 1:
    default:
      ae_stat.pAAHOAddr1 = reinterpret_cast<const void*>(
          reinterpret_cast<intptr_t>(request.stt_buf.buf) + aaho_buf.offset);
      break;
  }
  ae_stat.u4HwMagicNum = request.buf_info.request_id;
  ae_stat.u4AAOBufSize = aao_buf.size;
  ae_stat.u4AAHOBufSize = aaho_buf.size;
  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, reinterpret_cast<void*>(&ae_stat), sizeof(ae_stat)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_setAEStatPtr, &group, sizeof(group), NULL, 0);
  // ---
  // prepare NDD/ODT Info
  AE_NDD_ODT_INFO strNDD_ODT_INFO;
  AE_memset(&strNDD_ODT_INFO, 0, sizeof(AE_NDD_ODT_INFO));
  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
  strNDD_ODT_INFO.bNDD_enable = ndd->is_enable_ndd();
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(idx);
  strNDD_ODT_INFO.bODT_enable = odt->is_enable();
  strNDD_ODT_INFO.bODT_AEOUT_enable =
       odt->is_enable(NSCam::TuningUtils::eModule::kAE_OUT,
       NSIspTuning::EStage_P1);
  if (strNDD_ODT_INFO.bODT_enable && strNDD_ODT_INFO.bODT_AEOUT_enable) {
    NSCam::TuningUtils::mtk_tuning_cfg_info info;
    info = odt->get_cfg_info(input.i4RequestNum,
    NSCam::TuningUtils::eModule::kAE_OUT,
           NSIspTuning::EStage_P1);
    strNDD_ODT_INFO.bODT_path_ready =
         (info.error == NSCam::TuningUtils::kOK) ? MTRUE : MFALSE;
    if (strNDD_ODT_INFO.bODT_path_ready)
      strNDD_ODT_INFO.str_ODT_path = info.file_path;
  }
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetNDDandODT,
           reinterpret_cast<MINTPTR>(&(strNDD_ODT_INFO)),
           NULL, NULL, NULL);
  // ---

  // Update Gyro/ME motion for AIS1
  UpdateAISMotion(mgr_param,
                  reinterpret_cast<MINTPTR>(&(request.gyromv_result)),
                  reinterpret_cast<MINTPTR>(&(request.me_result)));

  MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "flash_type:%d->%d flash_status:%d "
    "stt_flash_state:%d flash_3a_action:%d scenario:%d stt_id(#%#lx)",
    request.previous_flash_type, request.flash_type, request.flash_status,
    request.buf_info.flash_state, request.flash_3a_action, request.scenario,
    request.buf_info.request_id);

  if (request.scenario == mtk::hal3a::kPreview) {
    calc_out.doAE_type = DOPVAE;
  } else if (request.scenario == mtk::hal3a::kTouchAE) {
    calc_out.doAE_type = DOAFAE;
  } else if (request.scenario == mtk::hal3a::kPreCapture) {
    calc_out.doAE_type = DOPRECAPAE;
  } else if (request.scenario == mtk::hal3a::kCaptureP1) {
    calc_out.doAE_type = DOCAPAE;
  }

  if (request.scenario == mtk::hal3a::kCaptureP2) {
    calc_out.doAE_option |= POSTCAP;
    MY_LOGW("skip only captureP2 scenario\n");
    // workaround
    // this return condition should remove next generation with only one call
    return 0;
  }

  if (request.scenario == mtk::hal3a::kCaptureP1) {
    uint64_t id = 0;
    flash_output_ctrl::Value flash_out = {};
    auto ret = mgr_param._3a_output->flash.ReadLast(id, flash_out);
    if (ret != 0) {  // Fail to get last flash data
      IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_PrepareCaptureParams, NULL,
        NULL, NULL, NULL);
    } else {
      auto flash_info = reinterpret_cast<
          const flash_output_info*>(flash_out.sp_vec->data());
      if (flash_info->aeSetting.updateCaptureParams) {
        MY_LOG(m_i4AELogLevel, AE_LOG_LV_1,
          "exp table from flash_info: exp_cnt:%u "
          "[NE] e/ag/dg:%lu/%u/%u [SE] e/ag/dg:%lu/%u/%u\n",
          flash_info->aeSetting.expTable.cnt,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_NE].exposure_ns,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_NE].afe_gain,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_NE].isp_gain,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_SE].exposure_ns,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_SE].afe_gain,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_SE].isp_gain);
        IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_PrepareCaptureParams,
          reinterpret_cast<MINTPTR>(&(flash_info->aeSetting.expTable)), NULL,
          NULL, NULL);
      } else {
        IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_PrepareCaptureParams,
          NULL, NULL, NULL, NULL);
      }
    }
    IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAESkipCalcMechanism,
      E_SKIP_CALC, 0, NULL, NULL);
    ae_Unit units[] = {
      {0, &idx, sizeof(idx)},
      {1, reinterpret_cast<void*>(&calc_out), sizeof(calc_out)},
    };
    ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAeMgr::getInstance().SendAECtrl_V2(
        AECtrl_doCapAE, &group, sizeof(group), NULL, 0);
  } else {
    if (mgr_param.skip_ae_calc)
      calc_out.need_skip_ae = MTRUE;
    handleFlashAE(request, mgr_param, info_out);
    if (calc_out.need_skip_ae) {
      IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAESkipCalcMechanism,
        E_SKIP_CALC, 0, NULL, NULL);
    }
    ae_Unit units[] = {
      {0, &idx, sizeof(idx)},
      {1, reinterpret_cast<void*>(&calc_out), sizeof(calc_out)},
    };
    ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAeMgr::getInstance().SendAECtrl_V2(
        AECtrl_doCalcAE, &group, sizeof(group), NULL, 0);
  }
  units[0] = {0, &idx, sizeof(idx)};
  units[1] = {1, reinterpret_cast<void*>(&calc_out), sizeof(calc_out)};
  group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_doAE, &group, sizeof(group), NULL, 0);
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_GetDebugInfo, NULL, NULL, NULL,
                                   NULL);

  return 0;
}

void AeMgrAdapt::handleFlashAE(const mtk_3a_request& request,
                               const Mgr3AParam& mgr_param,
                               AeInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& calc_out = info_out->ae_calc;

  // skip AE by flash_status
  switch (request.flash_status) {
    case mtk::hal3a::MtkFlashStatus::kChangeToOn:
      calc_out.doAE_option |= BACKUP;
      calc_out.current_flash_state =
        mtk::hal3a::MtkSttBufFlashState::kFlashFired;
      // when switch on
      if (request.flash_type == mtk::hal3a::MtkFlashType::kPreFlash) {
        // when preflash
        uint64_t id = 0;
        flash_output_ctrl::Value flash_out = {};
        auto ret = mgr_param._3a_output->flash.ReadLast(id, flash_out);
        if (ret != 0) {
          // without flash data
          MY_LOGW("[FLASH_DATA] Fail to get last flash data!\n");
          calc_out.need_skip_ae = MTRUE;
        } else {
          // with flash data
          auto flash_info = reinterpret_cast<
              const flash_output_info*>(flash_out.sp_vec->data());
          IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetFlashSpeedUpEV,
            flash_info->aeSetting.preflashSpeedUpEV_x1000, NULL, NULL, NULL);
          IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAESkipCalcMechanism,
            E_SKIP_CALC, 2, NULL, NULL);
        }
      } else {
        calc_out.need_skip_ae = MTRUE;
      }
      break;
    case mtk::hal3a::MtkFlashStatus::kChangeToOff:
      calc_out.current_flash_state =
        mtk::hal3a::MtkSttBufFlashState::kFlashOff;
      calc_out.need_skip_ae = MTRUE;
      break;
    // statistics relative
    case mtk::hal3a::MtkFlashStatus::kStillOn:
      calc_out.current_flash_state =
        mtk::hal3a::MtkSttBufFlashState::kFlashFired;
      if (request.buf_info.flash_state !=
        mtk::hal3a::MtkSttBufFlashState::kFlashFired) {
        calc_out.need_skip_ae = MTRUE;
      }
      break;
    case mtk::hal3a::MtkFlashStatus::kStillOff:
      calc_out.current_flash_state =
        mtk::hal3a::MtkSttBufFlashState::kFlashOff;
      if (request.buf_info.flash_state !=
        mtk::hal3a::MtkSttBufFlashState::kFlashOff) {
        calc_out.need_skip_ae = MTRUE;
      }
      break;
    default:
      calc_out.current_flash_state =
        mtk::hal3a::MtkSttBufFlashState::kFlashOff;
      break;
  }

  if (request.flash_3a_action == mtk::hal3a::MtkFlash3AAction::kRestore) {
    calc_out.doAE_option |= RESTORE;
    IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetAESkipCalcMechanism,
            E_SKIP_CALC, 2, NULL, NULL);
  }
}

int32_t AeMgrAdapt::ParseAEResult(std::vector<uint8_t>* const ae_output,
                            AE_RESULT_T* pAEResult, int64_t req_id) {
  auto ts = std::chrono::system_clock::now();
  NSCam::vectorFastResize(sizeof(ae_output_info), *ae_output);
  auto p = reinterpret_cast<ae_output_info*>(ae_output->data());
  AE_memcpy(&(p->ae_output_isp_info), pAEResult->ae_output_isp_info,
         sizeof(ae_output_isp_info_t));
  AE_memcpy(&(p->ae_update_info), pAEResult->ae_update_info,
         sizeof(AE_UPDATE_INFO_T));
  AE_memcpy(&(p->ae_exp_table), pAEResult->ae_exp_table,
         sizeof(ae_exposure_setting_table));
  AE_memcpy(&(p->ae_calc_table), pAEResult->ae_calc_table,
         sizeof(ae_calculation_setting_table));
  AE_memcpy(&(p->sensor_param), pAEResult->sensor_param,
         sizeof(AE_SENSOR_PARAM_T));

  AE_memcpy(p->pipe_info.data(),
    pAEResult->pipeOutput, sizeof(p->pipe_info));
  MY_LOG(m_i4AELogLevel, AE_LOG_LV_2,
    "pipe_size(in/out):%lu/%lu pipe_info(0/1/2):%d/%d/%d\n",
    sizeof(pAEResult->pipeOutput), sizeof(p->pipe_info),
    p->pipe_info[0], p->pipe_info[1], p->pipe_info[2]);

  AE_memset(&p->ae_stat_config.pixel_hist_win_cfg_le, 0,
         sizeof(mtk_cam_uapi_ae_hist_cfg) * PIXEL_HISTOGRAM_COUNT_LE);
  AE_memset(&p->ae_stat_config.pixel_hist_win_cfg_se, 0,
         sizeof(mtk_cam_uapi_ae_hist_cfg) * PIXEL_HISTOGRAM_COUNT_SE);

  // set pixel_hist_win_cfg - LE part
  auto pAEStatHistCfg = reinterpret_cast<ae_ext_aaho_cfg_v7_0_out*>
                                          (pAEResult->rAEStatHistCfg);
  if (!(*pAEResult->isAOVModeEnable)) {  // disable all hist cfg in AOV mode
    for (int i = 0; i < PIXEL_HISTOGRAM_COUNT_LE; i++) {
      p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_en =
          pAEStatHistCfg->aaho_win[i].enable;
      p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_opt =
          pAEStatHistCfg->aaho_win[i].out_mode;
      p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_bin =
          pAEStatHistCfg->aaho_win[i].bin_mode_le;
      p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_y_hi =
          pAEStatHistCfg->aaho_win[i].hist_y_high;
      p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_y_low =
          pAEStatHistCfg->aaho_win[i].hist_y_low;
      p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_x_hi =
          pAEStatHistCfg->aaho_win[i].hist_x_high;
      p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_x_low =
          pAEStatHistCfg->aaho_win[i].hist_x_low;

      p->ae_stat_ratio_config.Le[i].hist_start_ratio_y =
          pAEStatHistCfg->aaho_cfg[i].hist_start_ratio_y;
      p->ae_stat_ratio_config.Le[i].hist_end_ratio_y =
          pAEStatHistCfg->aaho_cfg[i].hist_end_ratio_y;
      p->ae_stat_ratio_config.Le[i].hist_start_ratio_x =
          pAEStatHistCfg->aaho_cfg[i].hist_start_ratio_x;
      p->ae_stat_ratio_config.Le[i].hist_end_ratio_x =
          pAEStatHistCfg->aaho_cfg[i].hist_end_ratio_x;
    }
  }

  if (!(*pAEResult->isAOVModeEnable)) {  // disable all hist cfg in AOV mode
    for (int i = 0; i < PIXEL_HISTOGRAM_COUNT_SE; i++) {
      p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_en =
          pAEStatHistCfg->aaho_win[i].enable;
      p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_opt =
          pAEStatHistCfg->aaho_win[i].out_mode;
      p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_bin =
          pAEStatHistCfg->aaho_win[i].bin_mode_se;
      p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_y_hi =
          pAEStatHistCfg->aaho_win[i].hist_y_high;
      p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_y_low =
          pAEStatHistCfg->aaho_win[i].hist_y_low;
      p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_x_hi =
          pAEStatHistCfg->aaho_win[i].hist_x_high;
      p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_x_low =
          pAEStatHistCfg->aaho_win[i].hist_x_low;

      p->ae_stat_ratio_config.Se[i].hist_start_ratio_y =
          pAEStatHistCfg->aaho_cfg[i].hist_start_ratio_y;
      p->ae_stat_ratio_config.Se[i].hist_end_ratio_y =
          pAEStatHistCfg->aaho_cfg[i].hist_end_ratio_y;
      p->ae_stat_ratio_config.Se[i].hist_start_ratio_x =
          pAEStatHistCfg->aaho_cfg[i].hist_start_ratio_x;
      p->ae_stat_ratio_config.Se[i].hist_end_ratio_x =
          pAEStatHistCfg->aaho_cfg[i].hist_end_ratio_x;
    }
  }
  if (m_i4AELogLevel & AE_LOG_LV_2) {
    char logString[512] = {0};
    char tmpString[96] = {0};
    if (snprintf(tmpString, sizeof(tmpString),
                 "PHC(LE/SE):%u/%u RHC(LE/SE):%u/%u ",
                 PIXEL_HISTOGRAM_COUNT_LE, PIXEL_HISTOGRAM_COUNT_SE,
                 ROI_HISTOGRAM_COUNT_LE, ROI_HISTOGRAM_COUNT_SE) < 0) {
      MY_LOGE("snprintf error\n");
    }
    AE_strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);
    AE_memset(tmpString, 0, sizeof(char) * 96);
    if (snprintf(tmpString, sizeof(tmpString),
         "LE:[i][en/opt/bin_mode/y_hi/y_low/x_hi/x_low/"
         "y_s_rto/y_e_rto/x_s_rto/x_e_rto] ") < 0) {
      MY_LOGE("snprintf error\n");
    }
    AE_strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);
    if (!(*pAEResult->isAOVModeEnable)) {  // disable all hist cfg in AOV mode
      for (int i = 0; i < PIXEL_HISTOGRAM_COUNT_LE; i++) {
        AE_memset(tmpString, 0, sizeof(char) * 64);
        if (snprintf(tmpString, sizeof(tmpString),
             "[%d][%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d] ", i,
             p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_en,
             p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_opt,
             p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_bin,
             p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_y_hi,
             p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_y_low,
             p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_x_hi,
             p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_x_low,
             p->ae_stat_ratio_config.Le[i].hist_start_ratio_y,
             p->ae_stat_ratio_config.Le[i].hist_end_ratio_y,
             p->ae_stat_ratio_config.Le[i].hist_start_ratio_x,
             p->ae_stat_ratio_config.Le[i].hist_end_ratio_x) < 0) {
          MY_LOGE("snprintf error\n");
        }
        AE_strncat(logString, tmpString,
                sizeof(logString) - strlen(logString) - 1);
      }
    }
    AE_memset(tmpString, 0, sizeof(char) * 96);
    // set pixel_hist_win_cfg - SE part
    if (snprintf(tmpString, sizeof(tmpString),
         "SE:[i][en/opt/bin_mode/y_hi/y_low/x_hi/x_low/"
         "y_s_rto/y_e_rto/x_s_rto/x_e_rto] ") < 0) {
      MY_LOGE("snprintf error\n");
    }
    AE_strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);
    if (!(*pAEResult->isAOVModeEnable)) {  // disable all hist cfg in AOV mode
      for (int i = 0; i < PIXEL_HISTOGRAM_COUNT_SE; i++) {
        AE_memset(tmpString, 0, sizeof(char) * 64);
        if (snprintf(tmpString, sizeof(tmpString),
             "[%d][%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d] ", i,
             p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_en,
             p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_opt,
             p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_bin,
             p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_y_hi,
             p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_y_low,
             p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_x_hi,
             p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_x_low,
             p->ae_stat_ratio_config.Se[i].hist_start_ratio_y,
             p->ae_stat_ratio_config.Se[i].hist_end_ratio_y,
             p->ae_stat_ratio_config.Se[i].hist_start_ratio_x,
             p->ae_stat_ratio_config.Se[i].hist_end_ratio_x) < 0) {
          MY_LOGE("snprintf error\n");
        }
        AE_strncat(logString, tmpString,
                sizeof(logString) - strlen(logString) - 1);
      }
    }
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "%s", logString);
  }

  p->ae_stat_config.hdr_ratio = p->ae_calc_table.full_ratio;
  AE_memset(&p->ae_stat_config.roi_hist_cfg_le, 0,
         sizeof(mtk_cam_uapi_ae_hist_cfg) * ROI_HISTOGRAM_COUNT_LE);
  AE_memset(&p->ae_stat_config.roi_hist_cfg_se, 0,
         sizeof(mtk_cam_uapi_ae_hist_cfg) * ROI_HISTOGRAM_COUNT_SE);
  auto pAERoiMap = reinterpret_cast<uint8_t*>(pAEResult->eAERoiMap);
  if (*(pAEResult->AAIEnable) ||
      *(pAEResult->AAIDebugEnable)) {
    p->ae_stat_config.aai_r1_enable = MTRUE;
    for (int i = 0; i < ROI_HISTOGRAM_COUNT_LE; i++) {
      p->ae_stat_config.roi_hist_cfg_le[i].hist_en = MTRUE;
      p->ae_stat_config.roi_hist_cfg_le[i].hist_opt = 4;
    }
    for (int i = 0; i < ROI_HISTOGRAM_COUNT_SE; i++) {
      p->ae_stat_config.roi_hist_cfg_se[i].hist_en = MTRUE;
      p->ae_stat_config.roi_hist_cfg_se[i].hist_opt = 4;
    }

    if (*(pAEResult->AAIDebugEnable)) {
      for (int i = 0; i < *(pAEResult->AAOHeight); i++) {
        for (int j = 0; j < *(pAEResult->AAOWidth); j++) {
          if ((i < *(pAEResult->AAOHeight) / 2) &&
              (j > *(pAEResult->AAOWidth) / 2))
            pAERoiMap[j + *(pAEResult->AAOWidth) * i] = 0xf;
        }
        MY_LOG(m_i4AELogLevel, AE_LOG_LV_2,
               "i=%d map:%d %d %d %d %d %d %d %d %d\n", i,
               pAERoiMap[120 * i], pAERoiMap[14 + 120 * i],
               pAERoiMap[29 + 120 * i], pAERoiMap[44 + 120 * i],
               pAERoiMap[59 + 120 * i], pAERoiMap[74 + 120 * i],
               pAERoiMap[89 + 120 * i], pAERoiMap[104 + 120 * i],
               pAERoiMap[119 + 120 * i]);
      }
    }

    AE_memcpy(&(p->ae_stat_config.aai_roi_map), pAERoiMap,
           sizeof(uint8_t) * MTK_CAM_UAPI_ROI_MAP_BLK_NUM);
  } else {
    p->ae_stat_config.aai_r1_enable = MFALSE;
    for (int i = 0; i < ROI_HISTOGRAM_COUNT_LE; i++) {
      p->ae_stat_config.roi_hist_cfg_le[i].hist_en = MFALSE;
    }
    for (int i = 0; i < ROI_HISTOGRAM_COUNT_SE; i++) {
      p->ae_stat_config.roi_hist_cfg_se[i].hist_en = MFALSE;
    }
  }

#ifndef PLATFORM_MT8195
  p->ae_stat_config.act_win_x_start =
    pAEResult->ae_preconfig_info->ActWinXStart;
  p->ae_stat_config.act_win_x_end =
    pAEResult->ae_preconfig_info->ActWinXEnd;
  p->ae_stat_config.act_win_y_start =
    pAEResult->ae_preconfig_info->ActWinYStart;
  p->ae_stat_config.act_win_y_end =
    pAEResult->ae_preconfig_info->ActWinYEnd;
#endif
#ifdef PLATFORM_ISP7SP
  p->ae_stat_config.se_precision_mode = pAEStatHistCfg->se_precision_mode;
#endif
  p->hist_le_se_output_bin = pAEStatHistCfg->hist_le_se_output_bin;
  p->is_iris_need_switch = *(pAEResult->is_iris_need_switch);
  p->iris_target_step = *(pAEResult->iris_target_step);
  p->ev_index = *(pAEResult->ev_index);
  p->dummy_exposure_ns = *(pAEResult->dummy_exposure_ns);
  p->dummy_exposure_line = *(pAEResult->dummy_exposure_line);

  MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "ev_index:%d Iris:%d/%d full_ratio:%d "
         "dummy:%llu/%llu hist_le_se_out_bin:%u\n", p->ev_index,
         p->is_iris_need_switch, p->iris_target_step,
         p->ae_calc_table.full_ratio,
         p->dummy_exposure_ns, p->dummy_exposure_line,
         p->hist_le_se_output_bin);

  AE_memcpy(&(p->ae_stat_config_w), &(p->ae_stat_config),
         sizeof(mtk_cam_uapi_ae_param));

  p->ae_meter_mode = *reinterpret_cast<MUINT32*>(pAEResult->ae_meter_mode);
  AAA_TRACE_D("AeMgrAdapt_GetAlgoDebugInfo");
  if (m_bgetAlgoDebugInfo_en) {
    AE_memcpy(&(p->exif_debug_info), pAEResult->exif_debug_info,
           sizeof(AE_DEBUG_INFO_T));
    AE_memcpy(&(p->exif_debug_data), pAEResult->exif_debug_data,
           sizeof(AE_DEBUG_DATA_T));
  }
  AAA_TRACE_END_D;

  p->ae_exp_bias = *(pAEResult->APEVcomp) / 10;
  p->ae_enable = MTRUE;
  p->test_pattern_mode = *(pAEResult->test_pattern_mode);

  p->p_ae_alg_data =
  reinterpret_cast<VOID*>
    (pAEResult->p_ae_alg_data[*(pAEResult->ae_alg_dbg_idx) % ALGO_DBG_SUPPORT]);
  p->ae_alg_data_size = *pAEResult->ae_alg_data_size;;
  MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "AlgoDbgIdx:%d AlgoDebugData:%p\n",
       *pAEResult->ae_alg_dbg_idx,
       pAEResult->p_ae_alg_data[*pAEResult->ae_alg_dbg_idx % ALGO_DBG_SUPPORT]);

  AE_memcpy(&(p->ae_zoom_win), pAEResult->ae_zoom_win, sizeof(AEZOOM_WINDOW_T));
  p->ae_aao_win.u4XLow = pAEStatHistCfg->aao_win.x_low;
  p->ae_aao_win.u4XHigh = pAEStatHistCfg->aao_win.x_high;
  p->ae_aao_win.u4YLow = pAEStatHistCfg->aao_win.y_low;
  p->ae_aao_win.u4YHigh = pAEStatHistCfg->aao_win.y_high;

  CheckAEResult(ae_output, req_id);
  auto te = std::chrono::system_clock::now();
  float t_timeMs = std::chrono::duration<double>(te-ts).count() * 1000;
  // if this function takes over 33ms, print warning log
  MY_LOGW_IF(t_timeMs >= 33, "[TIMEOUT] execute time:%.3f ms\n", t_timeMs);
  return 0;
}

int32_t AeMgrAdapt::CheckAEResult(std::vector<uint8_t>* const ae_output,
                               int64_t req_id) {
  auto p = reinterpret_cast<ae_output_info*>(ae_output->data());
  for (int i = 0; i < PIXEL_HISTOGRAM_COUNT_LE; i++) {
    bool ae_hist_valid =
        p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_en ?
        ((p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_y_hi > 0) &&
        (p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_x_hi > 0) &&
        (p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_y_hi >
        p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_y_low) &&
        (p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_x_hi >
        p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_x_low) &&
        (p->ae_stat_ratio_config.Le[i].hist_end_ratio_y > 0) &&
        (p->ae_stat_ratio_config.Le[i].hist_end_ratio_x > 0) &&
        (p->ae_stat_ratio_config.Le[i].hist_end_ratio_y >
        p->ae_stat_ratio_config.Le[i].hist_start_ratio_y) &&
        (p->ae_stat_ratio_config.Le[i].hist_end_ratio_x >
        p->ae_stat_ratio_config.Le[i].hist_start_ratio_x)) : 1;

    if (!ae_hist_valid) {
      MY_AEE_ASSERT("req(#%#lx/#%d) has wrong AE Result!! [LE] index:%d "
        "count:%d hist_en:%d hist_x_hi:%d hist_x_low:%d "
        "hist_y_hi:%d hist_y_low:%d, hist_x_ratio_end:%d "
        "hist_x_ratio_start:%d, hist_y_ratio_end:%d "
        "hist_y_ratio_start:%d\n",
        req_id, (int32_t)req_id, i, PIXEL_HISTOGRAM_COUNT_LE,
        p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_en,
        p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_x_hi,
        p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_x_low,
        p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_y_hi,
        p->ae_stat_config.pixel_hist_win_cfg_le[i].hist_y_low,
        p->ae_stat_ratio_config.Le[i].hist_end_ratio_x,
        p->ae_stat_ratio_config.Le[i].hist_start_ratio_x,
        p->ae_stat_ratio_config.Le[i].hist_end_ratio_y,
        p->ae_stat_ratio_config.Le[i].hist_start_ratio_y);
    }
  }
  for (int i = 0; i < PIXEL_HISTOGRAM_COUNT_SE; i++) {
    bool ae_hist_valid =
        p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_en ?
        ((p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_y_hi > 0) &&
        (p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_x_hi > 0) &&
        (p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_y_hi >
        p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_y_low) &&
        (p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_x_hi >
        p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_x_low) &&
        (p->ae_stat_ratio_config.Se[i].hist_end_ratio_y > 0) &&
        (p->ae_stat_ratio_config.Se[i].hist_end_ratio_x > 0) &&
        (p->ae_stat_ratio_config.Se[i].hist_end_ratio_y >
        p->ae_stat_ratio_config.Se[i].hist_start_ratio_y) &&
        (p->ae_stat_ratio_config.Se[i].hist_end_ratio_x >
        p->ae_stat_ratio_config.Se[i].hist_start_ratio_x)) : 1;

    if (!ae_hist_valid) {
      MY_AEE_ASSERT("req(#%#lx/#%d) has wrong AE Result!! [SE] index:%d "
        "count:%d hist_en:%d hist_x_hi:%d hist_x_low:%d "
        "hist_y_hi:%d hist_y_low:%d, hist_x_ratio_end:%d "
        "hist_x_ratio_start:%d, hist_y_ratio_end:%d "
        "hist_y_ratio_start:%d\n",
        req_id, (int32_t)req_id, i, PIXEL_HISTOGRAM_COUNT_SE,
        p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_en,
        p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_x_hi,
        p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_x_low,
        p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_y_hi,
        p->ae_stat_config.pixel_hist_win_cfg_se[i].hist_y_low,
        p->ae_stat_ratio_config.Se[i].hist_end_ratio_x,
        p->ae_stat_ratio_config.Se[i].hist_start_ratio_x,
        p->ae_stat_ratio_config.Se[i].hist_end_ratio_y,
        p->ae_stat_ratio_config.Se[i].hist_start_ratio_y);
    }
  }
  if (p->ae_stat_config.hdr_ratio < 1000) {
    MY_AEE_ASSERT("req(#%#lx/#%d) has wrong AE Result!! hdr_ratio: %d\n",
                  req_id, (int32_t)req_id, p->ae_stat_config.hdr_ratio);
  }
  return 0;
}

int32_t AeMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                            const mtk_result_event& mgr_event,
                            ae_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_event.is_first_n_frame_enq ?
                 mgr_event.first_n_frame_enq_id : mgr_param.request_id;

  void* cusParamOut = nullptr;
  AAA_TRACE_D("AeMgrAdapt_GetInfo");
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  AE_RESULT_T* pAEResult = nullptr;
  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &pAEResult, sizeof(pAEResult)},
    {2, &mock_mode, sizeof(mock_mode)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_GetAEResult, &group, sizeof(group), NULL, 0);
  ParseAEResult(uniq_ptr.get(), pAEResult, req_id);
  GetCusResult(mgr_param, uniq_ptr.get());
  bool is_final = mgr_param.update_partial_result ? false : true;
  if (mgr_event.is_first_n_frame_enq)
    is_final = true;
  ae_output_ctrl::Key key = { .enq_id = std::nullopt,
                              .uniq_id = req_id, .is_final = is_final };
  out->Write(key, std::move(uniq_ptr));
  AAA_TRACE_END_D;

  return 0;
}

int32_t AeMgrAdapt::PrepareCaptureParams(const Mgr3AParam& mgr_param,
                                       int32_t* ae_output) {
  uint64_t idx = mgr_param.comm->sensor_idx;
  int32_t isNeedHQC = 0;  // no HQC

  AAA_TRACE_D("AeMgrAdapt_PrepareCaptureParams");

  uint64_t id = 0;
  flash_output_ctrl::Value flash_out = {};
  auto ret = mgr_param._3a_output->flash.ReadLast(id, flash_out);
  if (ret != 0) {  // Fail to get last flash data
    IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_PrepareCaptureParams, NULL,
    NULL, NULL, NULL);
  } else {
      auto flash_info = reinterpret_cast<
          const flash_output_info*>(flash_out.sp_vec->data());
    if (flash_info->aeSetting.updateCaptureParams) {
      MY_LOG(m_i4AELogLevel, AE_LOG_LV_1,
          "exp table from flash_info: exp_cnt:%u "
          "[NE] e/ag/dg:%lu/%u/%u [SE] e/ag/dg:%lu/%u/%u\n",
          flash_info->aeSetting.expTable.cnt,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_NE].exposure_ns,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_NE].afe_gain,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_NE].isp_gain,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_SE].exposure_ns,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_SE].afe_gain,
          flash_info->aeSetting.expTable.table[AE_EXP_MODE_SE].isp_gain);
      IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_PrepareCaptureParams,
      reinterpret_cast<MINTPTR>(&(flash_info->aeSetting.expTable)), NULL,
      NULL, NULL);
    } else {
      IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_PrepareCaptureParams,
      NULL, NULL, NULL, NULL);
    }
  }
  isNeedHQC = IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_GetNeedHQCInfo,
      NULL, NULL, NULL, NULL);
  *ae_output = isNeedHQC;
  MY_LOG(m_i4AELogLevel,
                AE_LOG_LV_2, "AeMgrAdapt_PrepareCaptureParams:%d", isNeedHQC);
  AAA_TRACE_END_D;
  return 0;
}

int32_t AeMgrAdapt::Stop(const mtk_3a_stop& stop,
                         const Mgr3AParam& mgr_param,
                         AeInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  ae_output_ctrl& output_ctrl = mgr_param._3a_output->ae;
  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_Stop, &group, sizeof(group), NULL, 0);
  output_ctrl.clearQueue();

  SetCusStopParam(stop, mgr_param);

  return 0;
}

int32_t AeMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                           const Mgr3AParam& mgr_param,
                           AeInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};

  /* AI-Shutter: uninit db FeatureDB delete */
  FeatureUtil_Delete_In pDelete = { 0, 0 };
  pDelete.m_helper = &m_FeatureHelper[idx];
  FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_UNINIT,
  reinterpret_cast<void*>(&pDelete), sizeof(FeatureUtil_Delete_In), NULL, 0);
  MY_LOG(m_i4AELogLevel, AE_LOG_LV_3,
          "[%s] sensor_idx: %d",
          __FUNCTION__, idx);

  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_uninit, &group, sizeof(group), NULL, 0);

  SetCusUninitParam(uninit, mgr_param);

  return 0;
}
int32_t AeMgrAdapt::FastSwitchTransform(const mtk_3a_param& param,
                                        const Mgr3AParam& mgr_param,
                                        AeInfo* const info_out,
                                        ae_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->ae_config;
  auto& req_id = mgr_param.request_id;
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();

  uint64_t transform_result_id = 0;
  uint64_t id = 0;
  transform_result_id = mgr_param.transform_result_id;
  ae_output_ctrl::Value ae_out = {};
  const ae_output_info* ae_data = NULL;
  // get by transform id
  auto ret = mgr_param._3a_output->ae.Read(transform_result_id, ae_out);
  if (ret != 0) {
    // get Last
    ret = mgr_param._3a_output->ae.ReadLast(id, ae_out);
  }
  MY_LOG(m_i4AELogLevel, AE_LOG_LV_1,
  "FastSwitchTrigger Trans_id = %llu, id = %llu, ret = %d",
         transform_result_id, id, ret);
  if (ret == 0) {
    ae_data =
        reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());
  }
  // pass source to destination
  if (ae_data != NULL) {
    uniq_ptr.get()->resize(sizeof(ae_output_info));
    AE_memcpy(uniq_ptr.get()->data(), ae_data,
         sizeof(ae_output_info));
  } else {
    return 0;
  }

  // Set DB mapping key
  config_out.m_rMappingInfo.db_sensor =
      mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  config_out.m_rMappingInfo.db_app = mgr_param.db_key.eApp;
  config_out.m_rMappingInfo.db_flash = mgr_param.db_key.eFlash;
  config_out.m_rMappingInfo.db_project = mgr_param.db_key.eProject;
  config_out.m_rMappingInfo.db_feature = mgr_param.db_key.eFeature;
  config_out.m_rMappingInfo.db_sensor_feature =
      static_cast<int>(mgr_param.db_key.eSensorFeature);
  config_out.m_rMappingInfo.db_custom_feature =
      static_cast<int>(mgr_param.db_key.eCustomFeature);
  config_out.m_rMappingInfo.db_custom_feature2 =
      static_cast<int>(mgr_param.db_key.eCustomFeature2);
  config_out.m_rMappingInfo.db_custom =
      static_cast<int>(mgr_param.db_key.eCustom);
  config_out.m_rMappingInfo.db_sensor_mode =
      static_cast<int>(mgr_param.db_key.eSensorMode);
  config_out.m_rMappingInfo.db_fps =
      static_cast<int>(mgr_param.db_key.eFPS);
  config_out.m_rMappingInfo.db_camera_module =
      static_cast<int>(mgr_param.db_key.eCameraModule);
  // prepare pline info
  AE_FASTSWITCHTRANSFORM rFastSwitchTransform;
  rFastSwitchTransform.u4SensorMode = param.fast_switch_param.sensor_mode;
  rFastSwitchTransform.u4AEScene = param.scene_mode;
  rFastSwitchTransform.u4AEISOSpeedMode = param.ae_iso_speed_mode;
  // ISO shutter priority feature
  if (param.ae_mode == MTK_CONTROL_AE_MODE_OFF) {
    if (param.sensor_exposure <= 0 && param.sensor_sensitivity > 0) {
      // ISO priority
      rFastSwitchTransform.i4AEISOSpeed = param.sensor_sensitivity;
      rFastSwitchTransform.i8AEShutter = 0;
    } else if (param.sensor_exposure > 0 && param.sensor_sensitivity <= 0) {
      // shutter priority
      rFastSwitchTransform.i4AEISOSpeed = 0;
      rFastSwitchTransform.i8AEShutter = param.sensor_exposure;
    } else {
      rFastSwitchTransform.i4AEISOSpeed = 0;
      rFastSwitchTransform.i8AEShutter = 0;
    }
  }

  // Set sensor info
  MBOOL bIsConfig = MFALSE;
  mtk::hal3a::SensorInitialDynamicInfo sensor_init_dynamic_info =
      mgr_param.comm->sensor_init_dynamic_info;
  SensorModeInfo sSensorModeInfo;
  GetSensorModeInfo(mgr_param, sensor_init_dynamic_info,
    reinterpret_cast<MINTPTR>(&rFastSwitchTransform.u4SensorMode),
    reinterpret_cast<MINTPTR>(&bIsConfig),
    reinterpret_cast<MINTPTR>(&sSensorModeInfo));
  ae_output_info* pAeOutputInfo =
    reinterpret_cast<ae_output_info*>(uniq_ptr.get()->data());
  dataForFST p = {0};
  p.i4AECurrentEV_x1000 = pAeOutputInfo->ae_update_info.i4AECurrentEV_x1000;
  p.ae_exp_table = &pAeOutputInfo->ae_exp_table;
  p.ae_calc_table = &pAeOutputInfo->ae_calc_table;
  IAeMgr::getInstance().sendAECtrl(
      idx, EAECtrl_GetFastSwitchTransform,
      reinterpret_cast<MINTPTR>(&rFastSwitchTransform),
      reinterpret_cast<MINTPTR>(&(config_out.m_rMappingInfo)),
      reinterpret_cast<MINTPTR>(&sSensorModeInfo),
      reinterpret_cast<MINTPTR>(&p));

  out->Write(req_id, std::move(uniq_ptr));
  return 1;
}

int32_t AeMgrAdapt::PrepareCalcBuffer(const Mgr3AParam& mgr_param,
                                      AeInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& calc_out = info_out->ae_calc;
  auto& input = info_out->ae_input;
  uint64_t id = 0;  // query output queue id

  // get Last STT
  stt_output_ctrl::Value last_stt_out = {};
  auto ret = mgr_param._3a_output->stt.ReadLast(id, last_stt_out);
  if (ret != 0) {
    MY_LOGE("[LAST_STT] Fail to get last stt data!\n");
    IAeMgr::getInstance().sendBufferInfo(idx, LAST_STT, NULL);
    IAeMgr::getInstance().sendBufferInfo(idx, FOV_STT, NULL);
    return 0;  // no more calculate
  }
  auto last_stt_data = reinterpret_cast<
      const stt_output_info*>(last_stt_out.sp_vec->data());
  MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[LAST_STT] id:%lu mag:%d sp addr:%p "
    "use_count:%ld\n", id, last_stt_data->magic_num, last_stt_out.sp_vec.get(),
    last_stt_out.sp_vec.use_count());
  // temp: additionally send last frame id
  // TODO(MTK): should integrate fid to stt_output_ctrl
  IAeMgr::getInstance().sendBufferInfo(idx, LAST_STT,
    reinterpret_cast<MINTPTR>(&last_stt_out));

  tone_output_ctrl::Key tone_key = {};
  tone_output_ctrl::Value tone_out = {};
  ret = mgr_param._3a_output->tone.ReadByEnQId(
    last_stt_data->driver_frame_id, tone_key, tone_out);
  if (ret != 0) {
    MY_LOGE("[TONE_DATA] LAST_STT_Fid:%d Fail to get tone data!\n",
      (int)last_stt_data->driver_frame_id);
    IAeMgr::getInstance().sendBufferInfo(idx, TONE_DATA, NULL);
  } else {
    auto tone_data = reinterpret_cast<
        const tone_output_info*>(tone_out.sp_vec->data());
    uint32_t ltms_glbhist_int =
      tone_data->ltms_r1.LTMS_GLBHIST_INT.bits.LTMS_GLBHIST_INT;
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[TONE_DATA] LAST_STT_Fid:%lu "
           "ltms_glbhist_int:%u sp addr:%p use_count:%ld\n",
           last_stt_data->driver_frame_id, ltms_glbhist_int,
           tone_out.sp_vec.get(), tone_out.sp_vec.use_count());
    // send last frame id tone data to buffer
    IAeMgr::getInstance().sendBufferInfo(idx, TONE_DATA,
     reinterpret_cast<MINTPTR>(&ltms_glbhist_int));
  }

  // get FOV STT
  if (input.i4FOVMagNum != 0) {
    id = input.i4FOVMagNum;
    stt_output_ctrl::Value fov_stt_out = {};
    ret = mgr_param._3a_output->stt.ReadByFrmId(id, fov_stt_out);
    if (ret != 0) {
      MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[FOV_STT] apply LAST STT as FOV STT,"
        " can't get id:%lu\n", id);
      IAeMgr::getInstance().sendBufferInfo(idx, FOV_STT,
        reinterpret_cast<MINTPTR>(&last_stt_out));
    } else {
      auto fov_stt_data = reinterpret_cast<
          const stt_output_info*>(fov_stt_out.sp_vec->data());
      MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[FOV_STT] id:%lu mag:%d sp addr:%p "
        "use_count:%ld\n", id, fov_stt_data->magic_num,
        fov_stt_out.sp_vec.get(), fov_stt_out.sp_vec.use_count());
      IAeMgr::getInstance().sendBufferInfo(idx, FOV_STT,
        reinterpret_cast<MINTPTR>(&fov_stt_out));
    }
  } else {
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[FOV_STT] apply LAST STT as FOV STT, "
      "mag:%d\n", input.i4FOVMagNum);
    IAeMgr::getInstance().sendBufferInfo(idx, FOV_STT,
      reinterpret_cast<MINTPTR>(&last_stt_out));
  }

  // get FD STT
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_GetFDMagicNO,
                                   reinterpret_cast<MINTPTR>(&id), NULL,
                                   NULL, NULL);
  stt_output_ctrl::Key stt_key = {};
  stt_output_ctrl::Value fd_stt_out = {};
  ret = mgr_param._3a_output->stt.ReadByEnQId(id, stt_key, fd_stt_out);
  if (ret != 0) {
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2,
      "[FD_STT] Fail to get id = %lu FD stt data!\n", id);
    IAeMgr::getInstance().sendBufferInfo(idx, FD_STT, NULL);
  } else {
    auto fd_stt_data = reinterpret_cast<
        const stt_output_info*>(fd_stt_out.sp_vec->data());
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[FD_STT] id:%lu mag:%d sp addr:%p "
      "use_count:%ld\n", id, fd_stt_data->magic_num, fd_stt_out.sp_vec.get(),
      fd_stt_out.sp_vec.use_count());
    IAeMgr::getInstance().sendBufferInfo(idx, FD_STT,
      reinterpret_cast<MINTPTR>(&fd_stt_out));
  }

  // get AI3A DATA
  int sa_id = -1;
  int fs_id = -1;
  #ifdef STTPLATFORM_ISP71
  id = 0;
  ai3a_output_ctrl::Value ai3a_out = {};
  ret = mgr_param._3a_output->ai3a.ReadLast(id, ai3a_out);
  if (ret != 0) {
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2,
      "[AI3A_DATA] Fail to get last AI3A data!\n");
    IAeMgr::getInstance().sendBufferInfo(idx, AI3A_DATA, NULL);
    IAeMgr::getInstance().sendBufferInfo(idx, SA_STT, NULL);
    IAeMgr::getInstance().sendBufferInfo(idx, FS_STT, NULL);
  } else {
    auto ai3a_data = reinterpret_cast<
        const ai3a_output_info*>(ai3a_out.sp_vec->data());
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[AI3A_DATA] id:%lu valid(sa/fs):%d/%d "
      "sp addr:%p use_count:%ld\n", id, ai3a_data->sa_output.sa_output_valid,
      ai3a_data->fs_output.fs_output_valid, ai3a_out.sp_vec.get(),
      ai3a_out.sp_vec.use_count());
    IAeMgr::getInstance().sendBufferInfo(idx, AI3A_DATA,
      reinterpret_cast<MINTPTR>(&ai3a_out));
    // get sa_buf mapping STT
    if (ai3a_data->sa_output.sa_output_valid) {
      sa_id = ai3a_data->sa_output.aao_magic_num;
    }
    // get fs_buf mapping STT
    if (ai3a_data->fs_output.fs_output_valid) {
      fs_id = ai3a_data->fs_output.aao_magic_num;
    }
  }
  #endif
  #ifdef STTPLATFORM_ISP7S
  if (aiseg_en && mgr_param.aiseg.aiseg_output.is_enabled) {
    if (mgr_param.aiseg.aiseg_output.is_output_valid) {
      sa_id = mgr_param.aiseg.aiseg_output.request_id;
    }
    if (mgr_param.aiseg.aiseg_output.fs_is_output_valid) {
     fs_id = mgr_param.aiseg.aiseg_output.fs_req_id;
    }
  }
  #endif
  // get sa_buf mapping STT
  stt_output_ctrl::Key sa_key = {};
  stt_output_ctrl::Key fs_key = {};
  if (sa_id >=0) {
    stt_output_ctrl::Value sa_stt_out = {};
      ret = mgr_param._3a_output->stt.ReadByEnQId(sa_id, sa_key, sa_stt_out);
      if (ret != 0) {
        MY_LOG(m_i4AELogLevel, AE_LOG_LV_2,
          "[SA_STT] Fail to get id = %lu SA stt data!\n", id);
        IAeMgr::getInstance().sendBufferInfo(idx, SA_STT, NULL);
      } else {
        auto sa_stt_data = reinterpret_cast<
            const stt_output_info*>(sa_stt_out.sp_vec->data());
        MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[SA_STT] id:%d mag:%d sp addr:%p "
          "use_count:%ld\n", sa_id, sa_stt_data->magic_num,
          sa_stt_out.sp_vec.get(), sa_stt_out.sp_vec.use_count());
        IAeMgr::getInstance().sendBufferInfo(idx, SA_STT,
          reinterpret_cast<MINTPTR>(&sa_stt_out));
      }
  } else {
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[SA_STT] SA not valid, "
        "clear SA STT\n");
      IAeMgr::getInstance().sendBufferInfo(idx, SA_STT, NULL);
  }
  // get fs_buf mapping STT
  if (fs_id >=0) {
    stt_output_ctrl::Value fs_stt_out = {};
      ret = mgr_param._3a_output->stt.ReadByEnQId(fs_id, fs_key, fs_stt_out);
      if (ret != 0) {
        MY_LOG(m_i4AELogLevel, AE_LOG_LV_2,
          "[FS_STT] Fail to get id = %lu FS stt data!\n", id);
        IAeMgr::getInstance().sendBufferInfo(idx, FS_STT, NULL);
      } else {
        auto fs_stt_data = reinterpret_cast<
            const stt_output_info*>(fs_stt_out.sp_vec->data());
        MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[FS_STT] id:%d mag:%d sp addr:%p "
          "use_count:%ld\n", fs_id, fs_stt_data->magic_num,
          fs_stt_out.sp_vec.get(), fs_stt_out.sp_vec.use_count());
        IAeMgr::getInstance().sendBufferInfo(idx, FS_STT,
          reinterpret_cast<MINTPTR>(&fs_stt_out));
      }
  } else {
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[FS_STT] FS not valid, "
        "clear FS STT\n");
      IAeMgr::getInstance().sendBufferInfo(idx, FS_STT, NULL);
  }

  return 1;
}

int32_t AeMgrAdapt::NotifyEventDue(const Mgr3AParam& mgr_param,
                              const uint64_t request_id) {
  return 0;
}

int32_t AeMgrAdapt::GetCapPline(const mtk_3a_config& config,
                                const Mgr3AParam& mgr_param,
                    ae_pline_anchor_table* cap_pline) {
  return 0;
}

void AeMgrAdapt::parseMeData(MINTPTR pSrc, MINTPTR pDst) {
  mtk_me_buf_info* pSrcData = reinterpret_cast<mtk_me_buf_info*>(pSrc);
  strAiShutterMeBuf* pMEData = reinterpret_cast<strAiShutterMeBuf*>(pDst);

  pMEData->pBuf = pSrcData->p_buf;
  pMEData->u4BufSize = pSrcData->buf_size;
  pMEData->u4BufStrides = pSrcData->buf_strides;
  pMEData->u4DataWidth = pSrcData->data_width;
  pMEData->u4DataHeight = pSrcData->data_height;
}

int32_t AeMgrAdapt::UpdateAISMotion(const Mgr3AParam& mgr_param,
                                     MINTPTR iArg1, MINTPTR iArg2) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& awb_pre_config = mgr_param.awb.awb_pre_config;
  uint64_t id = 0;  // query output queue id
  mtk::hal3a::GyroMvResult* pGyroMVResult =
                    reinterpret_cast<mtk::hal3a::GyroMvResult*>(iArg1);
  mtk::hal3a::v1_0::mtk_me_result* pMeResult =
                    reinterpret_cast<mtk::hal3a::v1_0::mtk_me_result*>(iArg2);
  strAiShutterGyroInfo sAiShutterGyroInfo;
  strAiShutterMeInfo sAiShutterMeInfo;
  AE_memset(&sAiShutterGyroInfo, 0, sizeof(strAiShutterGyroInfo));
  AE_memset(&sAiShutterMeInfo, 0, sizeof(strAiShutterMeInfo));

  // Update Gyro MV motion for AIS1
  if ((pGyroMVResult->mv_width < pGyroMVResult->img_w) ||
      (pGyroMVResult->mv_height < pGyroMVResult->img_h)) {
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_3,
      "[UpdateGyroMV] mvWidth/mvHeight: %d/%d imgW/imgH: %d/%d\n",
      pGyroMVResult->mv_width, pGyroMVResult->mv_height,
      pGyroMVResult->img_w, pGyroMVResult->img_h);
      sAiShutterGyroInfo.pMotionMap = pGyroMVResult->mv->data();
      sAiShutterGyroInfo.u4MapSizeW = pGyroMVResult->mv_width;
      sAiShutterGyroInfo.u4MapSizeH = pGyroMVResult->mv_height;
      sAiShutterGyroInfo.u4RRZOSizeW = pGyroMVResult->img_w;
      sAiShutterGyroInfo.u4RRZOSizeH = pGyroMVResult->img_h;
  } else {
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[UpdateGyroMV] MV info is invalid "
                   "mvWidth/mvHeight: %d/%d imgW/imgH: %d/%d\n",
                pGyroMVResult->mv_width, pGyroMVResult->mv_height,
                pGyroMVResult->img_w, pGyroMVResult->img_h);
  }
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetGyroMVResult,
    reinterpret_cast<MINTPTR>(&(sAiShutterGyroInfo)), NULL, NULL, NULL);

  // Update ME motion for AIS1
  if ((pMeResult != NULL) && (pMeResult->is_valid)) {
    sAiShutterMeInfo.u4MagNum = pMeResult->mag_num;
    sAiShutterMeInfo.u8Timestamp = pMeResult->time_stamp;
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_3, "[UpdateME] is_valid: %d, mag_num: %d",
       pMeResult->is_valid, pMeResult->mag_num);
    parseMeData(reinterpret_cast<MINTPTR>(&(pMeResult->pReserved_1)),
                reinterpret_cast<MINTPTR>(&(sAiShutterMeInfo.Reserved_1)));
    parseMeData(reinterpret_cast<MINTPTR>(&(pMeResult->pReserved_2)),
                reinterpret_cast<MINTPTR>(&(sAiShutterMeInfo.Reserved_2)));
    parseMeData(reinterpret_cast<MINTPTR>(&(pMeResult->pReserved_3)),
                reinterpret_cast<MINTPTR>(&(sAiShutterMeInfo.Reserved_3)));
    parseMeData(reinterpret_cast<MINTPTR>(&(pMeResult->pReserved_4)),
                reinterpret_cast<MINTPTR>(&(sAiShutterMeInfo.Reserved_4)));
    parseMeData(reinterpret_cast<MINTPTR>(&(pMeResult->pReserved_5)),
                reinterpret_cast<MINTPTR>(&(sAiShutterMeInfo.Reserved_5)));
  } else {
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_2, "[UpdateME] ME result is NULL\n");
  }
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_SetMeResult,
    reinterpret_cast<MINTPTR>(&(sAiShutterMeInfo)), NULL, NULL, NULL);

  return 0;
}

int32_t AeMgrAdapt::UpdateOTMotion(int32_t idx, MINTPTR iArg1) {
  mtk::hal3a::Mtk3AOTInfo* pMtk3AOTInfo =
                    reinterpret_cast<mtk::hal3a::Mtk3AOTInfo*>(iArg1);
  strAiShutterOtInfo sAiShutterOtInfo;
  AE_memset(&sAiShutterOtInfo, 0, sizeof(strAiShutterOtInfo));

  sAiShutterOtInfo.bValidOT = pMtk3AOTInfo->is_valid;
  if (pMtk3AOTInfo->is_valid) {
    sAiShutterOtInfo.i4FrameNum = pMtk3AOTInfo->data.i4FrameNum;
    sAiShutterOtInfo.u8image_timestamp = pMtk3AOTInfo->data.u8image_timestamp;
    sAiShutterOtInfo.i4TrackingBox[0] = pMtk3AOTInfo->data.i4TrackingBox[0];
    sAiShutterOtInfo.i4TrackingBox[1] = pMtk3AOTInfo->data.i4TrackingBox[1];
    sAiShutterOtInfo.i4TrackingBox[2] = pMtk3AOTInfo->data.i4TrackingBox[2];
    sAiShutterOtInfo.i4TrackingBox[3] = pMtk3AOTInfo->data.i4TrackingBox[3];
    sAiShutterOtInfo.fTrustValue = pMtk3AOTInfo->data.fTrustValue;
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_3, "[UpdateOTMotion] mag: %d, "
                                        "ot_box: %d/%d/%d/%d(%f)",
          sAiShutterOtInfo.i4FrameNum, sAiShutterOtInfo.i4TrackingBox[0],
          sAiShutterOtInfo.i4TrackingBox[1], sAiShutterOtInfo.i4TrackingBox[2],
          sAiShutterOtInfo.i4TrackingBox[3], sAiShutterOtInfo.fTrustValue);
  }
  IAeMgr::getInstance().sendAECtrl(idx, EAECtrl_UpdateOtInfo,
    reinterpret_cast<MINTPTR>(&(sAiShutterOtInfo)), NULL, NULL, NULL);
  return 0;
}

int32_t AeMgrAdapt::GetSensorModeInfo(const Mgr3AParam& mgr_param,
                        mtk::hal3a::SensorInitialDynamicInfo& InitialInfo,
                             MINTPTR sensor_mode, MINTPTR bIsConfig,
                             MINTPTR sSensorModeInfo) {
  auto& idx = mgr_param.comm->sensor_idx;
  uint32_t SensorMode = *reinterpret_cast<uint32_t*>(sensor_mode);
  bool isConfig = *reinterpret_cast<bool*>(bIsConfig);
  mtk::hal3a::SensorStaticInfo StaticInfo =
                           mgr_param.comm->sensor_static_info_array.at(idx);
  auto& InitialInfo_S = InitialInfo.by_sensor_mode_info[SensorMode];

  SensorModeInfo *sSensorDeviceInfo =
      reinterpret_cast<SensorModeInfo*>(sSensorModeInfo);

  if (InitialInfo_S.min_gain == 0) {
    MY_LOGE("InitialInfo_S.min_gain = 0, set min_gain = %d\n",
            AE_GAIN_BASE_AFE);
    sSensorDeviceInfo->min_gain = AE_GAIN_BASE_AFE;
  } else {
    sSensorDeviceInfo->min_gain = InitialInfo_S.min_gain;
  }
  sSensorDeviceInfo->max_min_gain = 0;
  sSensorDeviceInfo->max_gain = InitialInfo_S.max_gain;
  sSensorDeviceInfo->min_dgain = InitialInfo_S.min_dgain;
  sSensorDeviceInfo->max_dgain = InitialInfo_S.max_dgain;
  if (isConfig)
    sSensorDeviceInfo->gain_iSO = InitialInfo.gain_iSO;
  sSensorDeviceInfo->gain_step_unit = InitialInfo.gain_step_unit;
  sSensorDeviceInfo->dgain_step_unit = InitialInfo.dgain_step_unit;
  if (InitialInfo_S.bin_sum_ratio < 1) {
    sSensorDeviceInfo->bin_sum_ratio = 1;  // error case
    MY_LOG(m_i4AELogLevel, AE_LOG_LV_1,
                    "query binning ratio < 1, set m_u4BinSumRatio = 1\n");
  } else {
    sSensorDeviceInfo->bin_sum_ratio = InitialInfo_S.bin_sum_ratio;
  }
  for (int i = 0; i < SENSOR_SCENARIO_ID_MAX; i++) {
    if (InitialInfo.by_sensor_mode_info[i].bin_sum_ratio > 0) {
      sSensorDeviceInfo->max_bin_sum_ratio =
         sSensorDeviceInfo->max_bin_sum_ratio <
         InitialInfo.by_sensor_mode_info[i].bin_sum_ratio
         ? InitialInfo.by_sensor_mode_info[i].bin_sum_ratio
         : sSensorDeviceInfo->max_bin_sum_ratio;
    }
    if (InitialInfo.by_sensor_mode_info[i].min_gain >= AE_GAIN_BASE_AFE) {
      sSensorDeviceInfo->max_min_gain =
        sSensorDeviceInfo->max_min_gain <
        InitialInfo.by_sensor_mode_info[i].min_gain
        ? InitialInfo.by_sensor_mode_info[i].min_gain :
        sSensorDeviceInfo->max_min_gain;
    }
  }

  sSensorDeviceInfo->gain_table = InitialInfo.gain_table.data();
  sSensorDeviceInfo->real_gain_table_size = InitialInfo.real_gain_table_size;
  sSensorDeviceInfo->gain_type = InitialInfo.gain_type;
  sSensorDeviceInfo->min_time_ns = InitialInfo_S.min_time_ns;
  sSensorDeviceInfo->line_time = InitialInfo_S.line_time;
  sSensorDeviceInfo->shutter_step = InitialInfo_S.shutter_step;
  sSensorDeviceInfo->fine_integ_line = InitialInfo_S.fine_integ_line;

  sSensorDeviceInfo->fps = StaticInfo.info.mode_stats[SensorMode].fps;
  sSensorDeviceInfo->sensor_id = StaticInfo.sensor_id;

  // +++ stagger
  sSensorDeviceInfo->exp_margin = InitialInfo_S.exp_margin;
  /* after isp7 series, max_()_time_us in device info is actually shtter_line,
     so we multipy it with line_time to become "real" shutter time.
     (degree of line time from device info is ns) */
  sSensorDeviceInfo->max_me_time_us =
    (MUINT64)InitialInfo_S.max_me_time_us * InitialInfo_S.line_time / 1000;
  sSensorDeviceInfo->max_se_time_us =
    (MUINT64)InitialInfo_S.max_se_time_us * InitialInfo_S.line_time / 1000;
  sSensorDeviceInfo->rolling_shutter = InitialInfo_S.rolling_shutter;

  MUINT32 current_mode_hdr_cap = StaticInfo.info.mode_stats[SensorMode].hdr_cap;
  sSensorDeviceInfo->eAEStaggerType = AE_STAGGER_TYPE_NONE;
  if (current_mode_hdr_cap == HDR_RAW_LBMF) {
    sSensorDeviceInfo->eAEStaggerType = AE_STAGGER_TYPE_NDOL;
  } else if (current_mode_hdr_cap == HDR_RAW_STAGGER) {
    if (StaticInfo.info.HDR_Support & HDR_SUPPORT_STAGGER_FDOL)
       sSensorDeviceInfo->eAEStaggerType = AE_STAGGER_TYPE_FDOL;
    else if (StaticInfo.info.HDR_Support & HDR_SUPPORT_STAGGER_NDOL)
       sSensorDeviceInfo->eAEStaggerType = AE_STAGGER_TYPE_NDOL;
    else  // default DOL
       sSensorDeviceInfo->eAEStaggerType = AE_STAGGER_TYPE_DOL;
  }

  // DCG info
  sSensorDeviceInfo->ratio_table = InitialInfo_S.ratio_table.data();
  sSensorDeviceInfo->real_ratio_table_size =
                                InitialInfo_S.real_ratio_table_size;
  sSensorDeviceInfo->min_dcg_raio = InitialInfo_S.min_dcg_raio;
  sSensorDeviceInfo->max_dcg_raio = InitialInfo_S.max_dcg_raio;
  sSensorDeviceInfo->dcg_merge_mode = InitialInfo_S.dcg_merge_mode;
  sSensorDeviceInfo->dcg_gain_mode = InitialInfo_S.dcg_gain_mode;
  AE_memcpy(&(sSensorDeviceInfo->dcg_gain), InitialInfo_S.dcg_gain,
           sizeof(InitialInfo_S.dcg_gain));
  return 0;
}

int32_t AeMgrAdapt::SendAEAdaptCtrl(eAEAdaptCtrl ctrl_enum,
                              void* ctrl_in, int size_in,
                              void* ctrl_out, int size_out) {
  int32_t ret = 0;
  ae_adapt_Group* group_in = reinterpret_cast<ae_adapt_Group*>(ctrl_in);
  ae_adapt_Group* group_out = reinterpret_cast<ae_adapt_Group*>(ctrl_out);

  switch (ctrl_enum) {
    case AEAdaptCtrl_doPrepareCapAE:
      PrepareCaptureParams(
                       *reinterpret_cast<Mgr3AParam*>(group_in->units[0].data),
                         reinterpret_cast<int32_t*>(group_out->units[0].data));
      break;
    default:
      break;
  }
  return ret;
}

int32_t AeMgrAdapt::PostConfig(const mtk_3a_param& param,
                               const Mgr3AParam& mgr_param,
                               AeInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& input = info_out->ae_input;

  input.i4RequestNum = param.request_id;
  if (param.ae_manualarea_roi.size() == 5 && param.ae_manualarea_roi[0] == 1) {
    // {enable, Xoffset, Yoffset, Width, Height}
    input.rAEParam.u4ZoomXOffset = param.ae_manualarea_roi[1];
    input.rAEParam.u4ZoomYOffset = param.ae_manualarea_roi[2];
    input.rAEParam.u4ZoomWidth = param.ae_manualarea_roi[3];
    input.rAEParam.u4ZoomHeight = param.ae_manualarea_roi[4];
  } else {
    input.rAEParam.u4ZoomXOffset = param.prv_crop_region.left;
    input.rAEParam.u4ZoomYOffset = param.prv_crop_region.top;
    input.rAEParam.u4ZoomWidth =
        (param.prv_crop_region.right - param.prv_crop_region.left);
    input.rAEParam.u4ZoomHeight =
        (param.prv_crop_region.bottom - param.prv_crop_region.top);
  }
  input.rAEParam.i4ZoomRatio = param.zoom_ratio;

  ae_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &input, sizeof(input)},
  };
  ae_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAeMgr::getInstance().SendAECtrl_V2(
      AECtrl_postConfig, &group, sizeof(group), NULL, 0);


  return 0;
}
