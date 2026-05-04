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
#define LOG_TAG "TuningDataProvider"
#include <isphalimp/utils/Log.h>
#include <Log_util.h>
#include <tuning/TuningDataProvider.h>
#include <tuning/ParameterHistoryHandler.h>
#include <tuning/TuningDataProviderAuxStruct.h>

#include <isphal/utils/PropertyStrings.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <SwTopCtrlMgr.h>
#include <TopCtrlMgr.h>
#include <TopCtrlProvider.h>
#include <ATMsEventMgr.h>
#include <aaa_trace.h>
#include <MappinginfoConverter/MappinginfoConverter.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/hw/aov/AOVSensor.h>

// ATMS DB
#include <BasicModule/auto/isp/isp_db_Type.h>
#include <DBAccessor/auto/isp/isp_db_DBHandle.h>
#include <SQLiteModule/sqlitemod_CFunction.h>
#include <SQLiteModule/sqlitemod_Handle.h>

// ALG interpolation
#include <ccm_mgr/ccm_mgr.h>
#include <fus_mgr/fus_mgr.h>
#include <tnc_mgr/tnc_mgr.h>
#include <isp_interpInfo_db.h>
#include <temporal_smooth_history.h>
#include <isp_interpolation.h>
#include <isp_interpolation/facenr_interpolation.h>

#include <fw_tripod_detection/fw_tripod_detect.h>
#include <isphalimp/utils/ExifSwTag.h>  // mtk::isphal::setExifSwTag
// aaa / include
#include <assert.h>
#include <private/aaa_utils.h>

// libcamera_ext
#include <BasicModule/debug/debug_CFunction.h>
#include <BasicModule/debug/debug_CameraDebugFunction.h>
#include <BasicModule/debug/debug_CameraDebugHandle.h>
#include <BasicModule/debug/debug_CameraDebugType.h>

// stl
#include <stdlib.h>

#include <shared_mutex>
#include <future>
#include <array>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>
#include <utility>
#include <set>

#if MTKCAM_HAVE_AEE_FEATURE == 1
#include <mtkcam-interfaces/utils/std/Aee.h>
#define AEE_ASSERT_DB_PRECHECK_FAIL(message, arg...) \
    do { \
        HAL_LLSUE1("aee_system_exception()"); \
        NSCam::Utils::Aee::triggerAeeException( \
            "TuningDataProvider", \
            NULL, \
            message, ##arg); \
        int ret = raise(SIGKILL); \
        if (ret != 0) { \
          HAL_LLSUE1("raise(SIGKILL %d)", ret); \
        }  \
    } while (0)
#else
#define AEE_ASSERT_DB_PRECHECK_FAIL(message, arg...) \
    HAL_LLSUE1(message, ##arg);
#endif

namespace mtk {
namespace isphal {

namespace v1_0 {

struct tuning_reload_control_t {
    int count;
    debug_CameraDebugHandle cameraDebug;
};

typedef std::pair<size_t, uint64_t> instance_key;

struct my_hash {
  std::size_t operator()(const instance_key& ins) const {
    return ins.first ^ ins.second;
  }
};

static std::mutex g_multiton_lock;

struct INST_FOR_PORT_SEL_DB_T {
  std::once_flag onceFlag;
  sqlitemod_SQLCHandle* handle_parameter;
};

static INST_FOR_PORT_SEL_DB_T gPortSelDbHandle;
static std::mutex g_multiton_lock_port_sel;

// port selector input
// in: feature, stage, hw_sensor_mode, custom_hint, bit_depth, port_index
typedef std::tuple<int, int, int, int, int> PortInputType;

// out: bit_depth, port_index
typedef std::tuple<int, int> PortOutputType;

struct PortElement {
  PortInputType key;
  PortOutputType val;

  PortElement(const PortInputType& input, const PortOutputType& output)
    : key(input), val(output) {}
};

// in:  port selector input
// out: bit_depth, port_index, mux_select
static std::vector<PortElement> gPortMap;

inline static EStandard_T _colorSpace2Standard(IspBlockControl& ctrl) {
  if (ctrl.out_color_space.size() > 0) {
    mcam::Dataspace colorSpace = ctrl.out_color_space[0].first;
    if (mcam::isPQ(colorSpace)) {
      return EStandard_BT2020_ITU_PQ;
    } else if (mcam::isHLG(colorSpace)) {
      return EStandard_BT2020_ITU_HLG;
    } else if (mcam::isP3(colorSpace)) {
      return EStandard_DISPLAY_P3;
    }
  }
  return EStandard_Conventional;
}

inline static void _setAeExpISO(ISP_ISO_TYPE iso_type,
                                EExposure_T exp_mode, IspBlockControl& ctrl) {
  ISP_ISO_INFO_T& isp_iso_info = ctrl.base->isp_iso_info[iso_type];
  ae_exposure_setting_table* pExp_tbl = &(ctrl.base->ae_info.exp_table);

  switch (exp_mode) {
    case EExposure_NE:
      if (pExp_tbl->table[AE_EXP_MODE_NE_T].mode) {
        isp_iso_info.valid = true;
        isp_iso_info.isp_iso_value = pExp_tbl->table[AE_EXP_MODE_NE_T].iso;
      } else {
        HAL_LLE1("AE EXP (%d) Mode false", AE_EXP_MODE_NE_T);
      }
      break;
    case EExposure_ME:
      if (pExp_tbl->table[AE_EXP_MODE_ME_T].mode) {
        isp_iso_info.valid = true;
        isp_iso_info.isp_iso_value = pExp_tbl->table[AE_EXP_MODE_ME_T].iso;
      } else {
        HAL_LLE1("AE EXP (%d) Mode false", AE_EXP_MODE_ME_T);
      }
      break;
    case EExposure_SE:
      if (pExp_tbl->table[AE_EXP_MODE_SE_T].mode) {
        isp_iso_info.valid = true;
        isp_iso_info.isp_iso_value = pExp_tbl->table[AE_EXP_MODE_SE_T].iso;
      } else {
        HAL_LLE1("AE EXP (%d) Mode false", AE_EXP_MODE_SE_T);
      }
      break;
    case EExposure_OFF:
      break;
    default:
      HAL_LLE1("Unexpected exposure mode");
      break;
  }
}

enum TupleIdx {
  TupleIdx_LL = 0,
  TupleIdx_UU,
  TupleIdx_LU,
  TupleIdx_UL,
};

// helpers
template <EModuleDB_T Module>
inline static void* getTuning_Current(NSIspTuning::IdxCache* idxmgr,
                                      IDXCACHE_STAGE stage,
                                      TuningDataProvider* dataprovider,
                                      IspBlockControl* ctrl,
                                      int param_size) {
  void* current_ptr = nullptr;

  if (!ctrl) {
    HAL_LLE1("ctrl is nullptr Module(%d)", Module);
  } else if (!ctrl->base) {
    HAL_LLE1("ctrl->base is nullptr Module(%d)", Module);
  } else if (!ctrl->base_imgsys) {
    HAL_LLE1("ctrl->base_imgsys is nullptr Module(%d)", Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
        (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info_with_sys_info.mapping_info
            : ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info;
    dataprovider->get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, idxmgr,
                                   ctrl, stage);
    dataprovider->get_module_tuning(Module,
                                    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT],
                                    &current_ptr, param_size);
  }

  return current_ptr;
}

template <EModuleDB_T Module>
inline static std::tuple<void*, void*> getTuning_Iso_db(
    NSIspTuning::IdxCache* idxmgr,
    IDXCACHE_STAGE stage,
    TuningDataProvider* dataprovider,
    IspBlockControl* ctrl,
    int param_size) {
  void* ll = nullptr;
  void* uu = nullptr;

  if (!ctrl) {
    HAL_LLE1("ctrl is nullptr Module(%d)", Module);
  } else if (!ctrl->base) {
    HAL_LLE1("ctrl->base is nullptr Module(%d)", Module);
  } else if (!ctrl->base_imgsys) {
    HAL_LLE1("ctrl->base_imgsys is nullptr Module(%d)", Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl->base->rMapping_Info_with_sys_info.mapping_info
          : ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info;

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module,
        ctrl->all_result[IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM], &ll, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module,
        ctrl->all_result[IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM], &uu, param_size);
  }

  return std::make_tuple(ll, uu);
}

template <EModuleDB_T Module>
inline static std::tuple<void*, void*, void*, void*> getTuning_IsoZoom_db(
    NSIspTuning::IdxCache* idxmgr,
    IDXCACHE_STAGE stage,
    TuningDataProvider* dataprovider,
    IspBlockControl* ctrl,
    int param_size) {
  void* ll = nullptr;
  void* uu = nullptr;
  void* lu = nullptr;
  void* ul = nullptr;

  if (!ctrl) {
    HAL_LLE1("ctrl is nullptr Module(%d)", Module);
  } else if (!ctrl->base) {
    HAL_LLE1("ctrl->base is nullptr Module(%d)", Module);
  } else if (!ctrl->base_imgsys) {
    HAL_LLE1("ctrl->base_imgsys is nullptr Module(%d)", Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
        (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info_with_sys_info.mapping_info
            : ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info;

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module,
        ctrl->all_result[IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM], &ll, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module,
        ctrl->all_result[IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM], &uu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module,
        ctrl->all_result[IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM], &lu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module,
        ctrl->all_result[IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM], &ul, param_size);
  }

  return std::make_tuple(ll, uu, lu, ul);
}

template <EModuleDB_T Module>
inline static std::tuple<void*, void*> getTuning_Lv_db(
    NSIspTuning::IdxCache* idxmgr,
    IDXCACHE_STAGE stage,
    TuningDataProvider* dataprovider,
    IspBlockControl* ctrl,
    int param_size) {
  void* ll = nullptr;
  void* uu = nullptr;

  if (!ctrl) {
    HAL_LLE1("ctrl is nullptr Module(%d)", Module);
  } else if (!ctrl->base) {
    HAL_LLE1("ctrl->base is nullptr Module(%d)", Module);
  } else if (!ctrl->base_imgsys) {
    HAL_LLE1("ctrl->base_imgsys is nullptr Module(%d)", Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
        (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info_with_sys_info.mapping_info
            : ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info;

    dataprovider->get_ISP_index_db(IDXCACHE_VALTYPE_LOWERLV, idxmgr,
                                   ctrl, stage);
    dataprovider->get_module_tuning(Module,
                                    ctrl->all_result[IDXCACHE_VALTYPE_LOWERLV],
                                    &ll, param_size);

    dataprovider->get_ISP_index_db(IDXCACHE_VALTYPE_UPPERLV, idxmgr,
                                   ctrl, stage);
    dataprovider->get_module_tuning(Module,
                                    ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV],
                                    &uu, param_size);
  }

  return std::make_tuple(ll, uu);
}

template <EModuleDB_T Module>
inline static std::tuple<void*, void*, void*, void*> getTuning_LvCt_db(
    NSIspTuning::IdxCache* idxmgr,
    IDXCACHE_STAGE stage,
    TuningDataProvider* dataprovider,
    IspBlockControl* ctrl,
    int param_size) {
  void* ll = nullptr;
  void* uu = nullptr;
  void* lu = nullptr;
  void* ul = nullptr;

  if (!ctrl) {
    HAL_LLE1("ctrl is nullptr Module(%d)", Module);
  } else if (!ctrl->base) {
    HAL_LLE1("ctrl->base is nullptr Module(%d)", Module);
  } else if (!ctrl->base_imgsys) {
    HAL_LLE1("ctrl->base_imgsys is nullptr Module(%d)", Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
        (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info_with_sys_info.mapping_info
            : ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info;

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERLV_LOWERCT, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_LOWERLV_LOWERCT],
        &ll, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERLV_UPPERCT, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_UPPERCT],
        &uu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERLV_UPPERCT, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_LOWERLV_UPPERCT],
        &lu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERLV_LOWERCT, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_LOWERCT],
        &ul, param_size);
  }

  return std::make_tuple(ll, uu, lu, ul);
}

template <EModuleDB_T Module>
inline static std::tuple<void*, void*, void*, void*> getTuning_ISORatio_db(
    NSIspTuning::IdxCache* idxmgr,
    IDXCACHE_STAGE stage,
    TuningDataProvider* dataprovider,
    IspBlockControl* ctrl,
    int param_size) {
  void* ll = nullptr;
  void* uu = nullptr;
  void* lu = nullptr;
  void* ul = nullptr;

  if (!ctrl) {
    HAL_LLE1("ctrl is nullptr Module(%d)", Module);
  } else if (!ctrl->base) {
    HAL_LLE1("ctrl->base is nullptr Module(%d)", Module);
  } else if (!ctrl->base_imgsys) {
    HAL_LLE1("ctrl->base_imgsys is nullptr Module(%d)", Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
        (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info_with_sys_info.mapping_info
            : ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info;

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERISO_LOWERRATIO, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_LOWERISO_LOWERRATIO],
        &ll, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERISO_UPPERRATIO, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_UPPERISO_UPPERRATIO],
        &uu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERISO_UPPERRATIO, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_LOWERISO_UPPERRATIO],
        &lu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERISO_LOWERRATIO, idxmgr, ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_UPPERISO_LOWERRATIO],
        &ul, param_size);
  }

  return std::make_tuple(ll, uu, lu, ul);
}

static int char2Int(const char* input) {
  std::stringstream ss;
  ss << input;
  int output = 0;
  ss >> output;
  return output;
}

template <typename T>
struct INST_FOR_DP_T {
  std::mutex instance_lock;
  std::weak_ptr<T> instance;
};

#define MY_INST_DP_IMP INST_FOR_DP_T<mtk::isphal::v1_0::TuningDataProvider>
#define SCENARIO_COUNT_DOWN_NUM 900

static std::array<std::string, SENSOR_IDX_MAX> m_scenario_key_history;
static std::array<std::string, SENSOR_IDX_MAX> m_scenario_preview_history;
static std::array<std::mutex, SENSOR_IDX_MAX> g_watermark_lock;

static std::
    unordered_map<instance_key, MY_INST_DP_IMP, my_hash>
        gMultitonDataProvider;
static std::mutex g_multiton_lock_dp;

static std::array<bool, SENSOR_IDX_MAX> TDP_sensor_array;

std::shared_ptr<mtk::isphal::v1::ITuningDataProvider>
TuningDataProvider::createInstance(size_t sensor_index,
                                   size_t sensor_dev_id,
                                   uint64_t user_id,
                                   size_t sensor_id) {
  MY_INST_DP_IMP* singleton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_multiton_lock_dp);
    singleton = &gMultitonDataProvider[std::make_pair(sensor_index, user_id)];
  }

  std::shared_ptr<mtk::isphal::v1_0::TuningDataProvider> TDPInstance = nullptr;

  {
    std::lock_guard<std::mutex> lock(singleton->instance_lock);
    TDPInstance = singleton->instance.lock();

    if (TDPInstance.get() == nullptr) {
      TDPInstance = std::shared_ptr<mtk::isphal::v1_0::TuningDataProvider>(
          new mtk::isphal::v1_0::TuningDataProvider(
            (int32_t const)sensor_index, sensor_dev_id, user_id, sensor_id));
      {
        std::lock_guard<std::mutex> lock(g_multiton_lock_dp);
        gMultitonDataProvider[std::make_pair(sensor_index, user_id)].instance =
            TDPInstance;
        TDP_sensor_array[sensor_index] = true;
      }

      HAL_LLD0(
        "allocate instance for feature id %lu, idx %lu, dev id %lu, "
        "user id %lu, addr (%p)",
        sensor_id, sensor_index, sensor_dev_id, user_id,
        TDPInstance.get());
    }
  }

  return TDPInstance;
}

TuningDataProvider::TuningDataProvider(
    size_t sensor_index,
    size_t sensor_dev_id,
    uint64_t user_id,
    size_t sensor_id)
    : m_sensor_dev_id(sensor_dev_id),
      m_sensor_index(sensor_index),
      m_user_id(user_id),
      m_debugEnable(0),
      m_i4DbCheckLogEn(0),
      m_idxmgr(sensor_dev_id, user_id),
      m_minISO(100),
      m_minISOvalid(false),
      m_pIspFWTRP(nullptr),
      m_scenario_count(0),
      m_DebugSample(-1)  {
  CAM_TRACE_NAME("TuningDataProvider_Constructor");
  m_isp_tuning_custom = std::shared_ptr<NSIspTuning::IspTuningCustom>(
      NSIspTuning::IspTuningCustom::createInstance(sensor_dev_id, sensor_id,
                                                   sensor_index),
      [](NSIspTuning::IspTuningCustom* p) { p->destroyInstance(); });
  pFusMgr = FusMgr::createInstance(m_sensor_index, m_user_id);
  this->init();
}

void TuningDataProvider::init() {
  HAL_LLSUD1("sensor_index %lu, dev id %lu, user id %lu",
             m_sensor_index, m_sensor_dev_id, m_user_id);

  m_debugEnable =
    mtk::isphal::FORCE_GET_PROP("vendor.dataprovider.debug.enable", 0);

  m_interpolation =
    mtk::isphal::FORCE_GET_PROP(
                    "vendor.dataprovider.interpolation.enable", 1);

  m_interpolation_ccm =
    mtk::isphal::GET_PROP("vendor.dataprovider.ccm.enable", 1);

  m_i4DbCheckLogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.camera.isp.db_check_log", 0);

  m_debugScenarioEnable =
    mtk::isphal::FORCE_GET_PROP("vendor.dataprovider.debug.scenario", 0);

  m_DebugSample =
    mtk::isphal::GET_PROP("vendor.debug.cmd.enable", -1);

  auto sw_top_control_mgr =
    SwTopCtrlMgr::getInstance(m_sensor_index);
  HAL_LLSUD1("sw top control mgr init done");

  m_idxmgr.getEnv(m_all_interval);
  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_HALISP_BASIC,
                  (m_all_interval.Iso_Env.size() != 0) &&
                  (m_all_interval.Iso_Env.size() <=
                    NVRAM_ISP_REGS_ISO_GROUP_NUM),
                  "[%s] check size fail !! Iso_Env.size(%lu) "
                  "NVRAM_ISP_REGS_ISO_GROUP_NUM(%d)",
                  __FUNCTION__, m_all_interval.Iso_Env.size(),
                  NVRAM_ISP_REGS_ISO_GROUP_NUM);

  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_HALISP_BASIC,
                  (m_all_interval.Lv_Env.size() != 0) &&
                  (m_all_interval.Lv_Env.size() <=
                    NVRAM_ISP_REGS_LV_GROUP_NUM),
                  "[%s] check size fail !! Lv_Env.size(%lu) "
                  "NVRAM_ISP_REGS_LV_GROUP_NUM(%d)",
                  __FUNCTION__, m_all_interval.Lv_Env.size(),
                  NVRAM_ISP_REGS_LV_GROUP_NUM);

  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_HALISP_BASIC,
                  (m_all_interval.Ct_Env.size() != 0) &&
                  (m_all_interval.Ct_Env.size() <=
                    NVRAM_ISP_REGS_CT_GROUP_NUM),
                  "[%s] check size fail !! Ct_Env.size(%lu) "
                  "NVRAM_ISP_REGS_CT_GROUP_NUM(%d)",
                  __FUNCTION__, m_all_interval.Ct_Env.size(),
                  NVRAM_ISP_REGS_CT_GROUP_NUM);

  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_HALISP_BASIC,
                  (m_all_interval.Ratio_Env.size() != 0) &&
                  (m_all_interval.Ratio_Env.size() <=
                    NVRAM_ISP_REGS_RATIO_GROUP_NUM),
                  "[%s] check size fail !! Ratio_Env.size(%lu) "
                  "NVRAM_ISP_REGS_RATIO_GROUP_NUM(%d)",
                  __FUNCTION__, m_all_interval.Ratio_Env.size(),
                  NVRAM_ISP_REGS_RATIO_GROUP_NUM);

  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_HALISP_BASIC,
                  (m_all_interval.Tonegain_Env.size() != 0) &&
                  (m_all_interval.Tonegain_Env.size() <=
                    NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM),
                  "[%s] check size fail !! Tonegain_Env.size(%lu) "
                  "NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM(%d)",
                  __FUNCTION__, m_all_interval.Tonegain_Env.size(),
                  NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM);

  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_HALISP_BASIC,
                  (m_all_interval.Dr_Env.size() != 0) &&
                  (m_all_interval.Dr_Env.size() <=
                    NVRAM_ISP_REGS_DR_GROUP_NUM),
                  "[%s] check size fail !! Dr_Env.size(%lu) "
                  "NVRAM_ISP_REGS_DR_GROUP_NUM(%d)",
                  __FUNCTION__, m_all_interval.Dr_Env.size(),
                  NVRAM_ISP_REGS_DR_GROUP_NUM);

  auto top_control_dataprovider =
    TopCtrlDataProvider::getInstance();

  m_scenario_key_history[m_sensor_index] = "";
  m_scenario_preview_history[m_sensor_index] = "";

  int err;
  // check custom iso setting
  if (!check_ISO_env_info()) {
    err = MERR_CUSTOM_ISO_ENV_ERR;
    HAL_LLSUE1("invalid Iso_Env[j] !");
  }

  if (!check_CT_env_info()) {
    err = MERR_CUSTOM_CT_ENV_ERR;
    HAL_LLSUE1("invalid ISP_NVRAM_COLOR_CT_NUM !");
  }

  path =
      IdxMgr::createInstance(
        static_cast<NSIspTuning::ESensorDev_T>(m_sensor_dev_id))
          ->getSensorDBfilePath(m_sensor_index) +
      "/ISP_param.db";

  m_isTuningFromSensorSelf = isTuningFromSensorSelf();

  m_tuning_db_handler = mtk::isphal::v1_0::TuningDBHandler::createInstance(
    m_sensor_index, m_sensor_dev_id, m_user_id);

  {
    std::lock_guard<std::mutex> lock(g_multiton_lock_port_sel);

    if (m_debugScenarioEnable) {
      sqlitemod_SQLCHandle* db_handle = nullptr;

      HAL_LLD0("sqlitemod_sqlchandle_allocate PRAGMA_table_info +");
      int err = sqlitemod_sqlchandle_allocate(&db_handle, path.c_str());
      HAL_LLD0("sqlitemod_sqlchandle_allocate PRAGMA_table_info +");

      sqlitemod_SQLTable tbl_info = {};
      std::string sql_cmd =
        std::string("SELECT name FROM PRAGMA_table_info(\"") +
        "All_General" + std::string("\")");

      HAL_LLD0("sqlitemod_sqlchandle_execute PRAGMA_table_info +");
      err = sqlitemod_sqlchandle_execute(db_handle, sql_cmd.c_str(), &tbl_info);
      HAL_LLD0("sqlitemod_sqlchandle_execute PRAGMA_table_info +");

      if (err) {
        HAL_LLSUE1("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
                 err, sql_cmd.c_str());
        AEE_ASSERT_DB_PRECHECK_FAIL("getTblColNames Query Fail\n"
                                    "CRDISPATCH_KEY:db_precheck_SW8");
      }

      int rows = tbl_info.rows;
      int cols = tbl_info.cols;

      std::vector<std::string> result;
      result.reserve(rows);

      for (int i = 0; i < rows; ++i) {
        auto&& _col_name = tbl_info.data[i * cols + 0];
        std::string str(_col_name.data);
        std::size_t found = str.find("Param_Ver");
        if (found != std::string::npos) {
          result.push_back(std::string(_col_name.data));
        }
      }

      // query param ver
      if (result.size() != 0) {
        // parse version data
        tbl_info = {};
        sql_cmd = "SELECT ";

        for (int i = 0; i < result.size(); i++) {
          if (i != result.size() - 1) {
            sql_cmd += result[i] + ", ";
          } else {
            sql_cmd += result[i] + " ";
          }
        }

        sql_cmd += std::string("FROM ") +
          std::string("All_General");

        err = sqlitemod_sqlchandle_execute(
          db_handle, sql_cmd.c_str(), &tbl_info);

        if (err) {
          HAL_LLSUE1("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
                   err, sql_cmd.c_str());
          AEE_ASSERT_DB_PRECHECK_FAIL("getTblColNames Query Fail\n"
                                      "CRDISPATCH_KEY:db_precheck_SW8");
        }

        rows = tbl_info.rows;
        cols = tbl_info.cols;

        for (int i = 0; i < cols; i++) {
          auto&& _data = tbl_info.data[i];
          std::string param_ver =
            result[i] + " " + std::string(_data.data) + ",";
          db_vesion_str = db_vesion_str + param_ver;
        }

        HAL_LLSUE1("db_vesion_str %s", db_vesion_str.c_str());
      } else {
        HAL_LLSUE1("db_vesion_str not exist");
      }
      sqlitemod_sqlchandle_deallocate(&db_handle);
    }

    INST_FOR_PORT_SEL_DB_T& rSelHandle = gPortSelDbHandle;
    std::call_once(rSelHandle.onceFlag, [&] {
      std::string ab_port_select_db_path
        (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
          "/DataSet/SQLiteModule/db/port_select.db");

      HAL_LLD0("sqlitemod_sqlchandle_allocate Port-Selector +");
      int err = sqlitemod_sqlchandle_allocate(
          &rSelHandle.handle_parameter, ab_port_select_db_path.c_str());
      HAL_LLD0("sqlitemod_sqlchandle_allocate Port-Selector +");

      HAL_LLSUD2_IF(m_debugEnable, "read port_select.db: %s",
                    ab_port_select_db_path.c_str());
      if (err) {
        HAL_LLSUE1("port_select db allocate fail error(%d)", err);
      }

      sqlitemod_SQLTable table_info{};
      std::string get_table_sql_cmd = PORT_SELECTOR_SQL;

      HAL_LLD0("sqlitemod_sqlchandle_execute Port-Selector +");
      err = sqlitemod_sqlchandle_execute(
          rSelHandle.handle_parameter, get_table_sql_cmd.c_str(), &table_info);
      HAL_LLD0("sqlitemod_sqlchandle_execute Port-Selector ");

      if (err) {
        HAL_LLSUE1("port sel db query fail err(%d)", err);
      } else {
        int rows = table_info.rows;
        int cols = table_info.cols;

        gPortMap.reserve(rows);

        for (int j = 0; j < cols; j++) {
          HAL_LLSUD1("column name is %s", table_info.columnNames[j].data);
        }
        for (int i = 0; i < rows; i++) {
          auto _port_sel_key = std::make_tuple(
              atoi(table_info.data[i * cols + 0].data),
              atoi(table_info.data[i * cols + 1].data),
              atoi(table_info.data[i * cols + 2].data),
              atoi(table_info.data[i * cols + 3].data),
              atoi(table_info.data[i * cols + 4].data));
          auto _port_sel_val = std::make_tuple(
              atoi(table_info.data[i * cols + 5].data),
              atoi(table_info.data[i * cols + 6].data));

          HAL_LLSUD1(
              "row %d, (f, s, fs, c, b) = (%d, %d, %d, %d, %d) "
              "(port index 0x%x, mux_sel %d)",
              i, std::get<0>(_port_sel_key), std::get<1>(_port_sel_key),
              std::get<2>(_port_sel_key), std::get<3>(_port_sel_key),
              std::get<4>(_port_sel_key), std::get<0>(_port_sel_val),
              std::get<1>(_port_sel_val));

          gPortMap.emplace_back(_port_sel_key, _port_sel_val);
        }
      }

      sqlitemod_sqlchandle_deallocate(&rSelHandle.handle_parameter);
    });
    m_pIspFWTRP = IspFWTRP::getInstance();
    m_ParameterHistoryHandler = ParameterHistoryHandler::createInstance(
      m_sensor_index, m_sensor_dev_id, m_user_id);
  }

  return;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool TuningDataProvider::check_ISO_env_info() {
  int32_t temp_count;

  for (int32_t j = 0; j < NVRAM_ISP_REGS_ISO_GROUP_NUM; j++) {
    temp_count = 0;

    for (int i = 0; i < (m_all_interval.Iso_Env[j].size() - 1); i++) {
      if ((m_all_interval.Iso_Env[j][i] < m_all_interval.Iso_Env[j][i + 1]) &&
          (m_all_interval.Iso_Env[j][i] > 0)) {
        temp_count++;
      }
    }
    if (temp_count != (m_all_interval.Iso_Env[j].size() - 1)) {
      HAL_LLSUE1("CUSTOM_ISO_ENV_SETTING_ERROR");
      return false;
    }
  }
  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

bool TuningDataProvider::revise_ISO_env_with_minISO(int32_t minISO) {
  if (!m_minISOvalid) {
    HAL_LLSUD0("[%s] sensorIdx(%lu) 1st time revise boundary by minISO(%d)",
        __FUNCTION__,
        m_sensor_index,
        minISO);

    m_minISO = minISO;
    for (int32_t j = 0; j < NVRAM_ISP_REGS_ISO_GROUP_NUM; j++) {
      for (int i = 0; i < m_all_interval.Iso_Env[j].size(); i++) {
        // in DB, 100 = 1x, so we divide db value with 100
        m_all_interval.Iso_Env[j][i] =
            (m_all_interval.Iso_Env[j][i] * m_minISO) / 100;
        HAL_LLSUD0("[%s] AFTER Revision ISO_Group(%d), Boundary(%d, %d)",
            __FUNCTION__, j, i,
            m_all_interval.Iso_Env[j][i]);
      }
    }
    m_minISOvalid = true;
  }
  return true;
}

//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

bool TuningDataProvider::check_CT_env_info() {
  // int32_t temp_count = 0;
  // int32_t color_ct_env[5] = {2000, 3500, 5000, 6500, 8000};
  // for (int32_t i = 0; i < (ISP_NVRAM_COLOR_CT_NUM - 1); i++) {
  //   if ((color_ct_env[i] < color_ct_env[i + 1]) && (color_ct_env[i] > 0)) {
  //     temp_count++;
  //   }
  // }
  // if (temp_count != (ISP_NVRAM_COLOR_CT_NUM - 1)) {
  //   HAL_LLSUE1("CUSTOM_ISO_ENV_SETTING_ERROR");
  //   return false;
  // }
  return true;
}

// ISO_Strategy +
void TuningDataProvider::calculate_ISP_ISO(IDXCACHE_STAGE stage,
                                           IspBlockControl& ctrl) {
  for (int i = 0; i < kISO_TYPE_NUM; i++) {
    ctrl.base->isp_iso_info[i].valid = false;
  }

  if (ctrl.base->hwhdr_info.i4fus_num > 1) {
    // vhdr flow
    EExposure_T exp_mode_r1 =
      ctrl.vhdr_instance_info[
        IspGroupTypeBase::subGroupId2CtrlIdx(IspGroupTypeBase::SubGroupId_R1)]
          .operator_info.exp_mode;
    EExposure_T exp_mode_r2 =
      ctrl.vhdr_instance_info[
        IspGroupTypeBase::subGroupId2CtrlIdx(IspGroupTypeBase::SubGroupId_R2)]
          .operator_info.exp_mode;
    EExposure_T exp_mode_r3 =
      ctrl.vhdr_instance_info[
        IspGroupTypeBase::subGroupId2CtrlIdx(IspGroupTypeBase::SubGroupId_R3)]
          .operator_info.exp_mode;

    _setAeExpISO(kBeforeFUS_R1, exp_mode_r1, ctrl);
    _setAeExpISO(kBeforeFUS_R2, exp_mode_r2, ctrl);
    _setAeExpISO(kBeforeFUS_R3, exp_mode_r3, ctrl);

    HAL_LLSUD2_IF(
        m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
        "FrmId(%lu), AE [NE/SE/ME](mode, iso)=[(%d,%d)/(%d,%d)/(%d,%d)] "
        "ISP_BeforeFUS [R1/R2/R3](exp_mode, valid, iso)="
        "[(%d,%d,%d)/(%d,%d,%d)/(%d,%d,%d)]",
        ctrl.base->u8Id,
        ctrl.base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].mode,
        ctrl.base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].iso,
        ctrl.base->ae_info.exp_table.table[AE_EXP_MODE_SE_T].mode,
        ctrl.base->ae_info.exp_table.table[AE_EXP_MODE_SE_T].iso,
        ctrl.base->ae_info.exp_table.table[AE_EXP_MODE_ME_T].mode,
        ctrl.base->ae_info.exp_table.table[AE_EXP_MODE_ME_T].iso,
        exp_mode_r1,
        ctrl.base->isp_iso_info[kBeforeFUS_R1].valid,
        ctrl.base->isp_iso_info[kBeforeFUS_R1].isp_iso_value,
        exp_mode_r2,
        ctrl.base->isp_iso_info[kBeforeFUS_R2].valid,
        ctrl.base->isp_iso_info[kBeforeFUS_R2].isp_iso_value,
        exp_mode_r3,
        ctrl.base->isp_iso_info[kBeforeFUS_R3].valid,
        ctrl.base->isp_iso_info[kBeforeFUS_R3].isp_iso_value);

    // mix iso
    {
      // SW_VHDR only have 1 data set
      void* pTempDB = getTuning_Current<EModuleDB_SW_VHDR>(&m_idxmgr, stage,
                        this, &ctrl, sizeof(IspGroupType_FUS::SWHDR_DBType));

      if (pTempDB) {
        isp_swvhdr_Param swhdr_data =
            *(reinterpret_cast<isp_swvhdr_Param*>(pTempDB));

        uint32_t u4HDRISO = 0;
        {
          CAM_TRACE_NAME("fwAlgoCalculate_hdrISO");
          if (pFusMgr == nullptr) {
            HAL_LLSUE1("FusMgr getInstance fail");
            pFusMgr = FusMgr::createInstance(m_sensor_index, m_user_id);
          }
          std::lock_guard<std::mutex> lock(m_hdrIsoLock);
          pFusMgr->fwAlgoCalculate_hdrISO(&ctrl, &swhdr_data, u4HDRISO);
        }
        ctrl.base->isp_iso_info[kAfterFUS].valid = true;
        ctrl.base->isp_iso_info[kAfterFUS].isp_iso_value = u4HDRISO;
      }
      HAL_LLSUD2_IF(
          m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
          "FrmId(%lu), mix(mode, iso)=(%d,%d), after(valid, iso)=(%d,%d) ",
          ctrl.base->u8Id,
          ctrl.base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].mode,
          ctrl.base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].iso,
          ctrl.base->isp_iso_info[kAfterFUS].valid,
          ctrl.base->isp_iso_info[kAfterFUS].isp_iso_value);
    }
  } else {
    // normal flow
    _setAeExpISO(kBeforeFUS_R1, EExposure_NE, ctrl);
    _setAeExpISO(kAfterFUS, EExposure_NE, ctrl);
  }
}

void TuningDataProvider::get_all_ISP_ISO_IDX(IDXCACHE_STAGE stage,
                                             IspBlockControl& ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info_with_sys_info.mapping_info
          : ctrl.base_imgsys->rMapping_Info_with_sys_info.mapping_info;

  for (uint32_t iso_type_idx = 0; iso_type_idx < kISO_TYPE_NUM;
       iso_type_idx++) {
    if (ctrl.base->isp_iso_info[iso_type_idx].valid) {
      for (uint32_t group_index = 0; group_index < NVRAM_ISP_REGS_ISO_GROUP_NUM;
           group_index++) {
        ctrl.base->isp_iso_info[iso_type_idx].isp_iso_idx[group_index] =
            map_ISO_value2index(
                ctrl.base->isp_iso_info[iso_type_idx].isp_iso_value,
                (EISO_GROUP_T)group_index);

        get_ISOIdx_neighbor(ctrl, iso_type_idx, group_index);

        HAL_LLSUD2_IF(
            m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
            "ISO_TYPE(%d), GROUP_IDX(%d), iso(%d), idx(%d),(upper, lower)="
            "(%d, %d)",
            iso_type_idx, group_index,
            ctrl.base->isp_iso_info[iso_type_idx].isp_iso_value,
            (ctrl.base->isp_iso_info[iso_type_idx].isp_iso_idx[group_index]),
            ctrl.base->isp_iso_info[iso_type_idx].isp_iso_idx_u[group_index],
            ctrl.base->isp_iso_info[iso_type_idx].isp_iso_idx_l[group_index]);

        if (iso_type_idx == kAfterFUS) {
          rMapping_Info.eISO[group_index] = (EISO_T)(
              ctrl.base->isp_iso_info[iso_type_idx].isp_iso_idx[group_index]);
          ctrl.base->int_sys_info.idx_iso_u[group_index] =
              ctrl.base->isp_iso_info[iso_type_idx].isp_iso_idx_u[group_index];
          ctrl.base->int_sys_info.idx_iso_l[group_index] =
              ctrl.base->isp_iso_info[iso_type_idx].isp_iso_idx_l[group_index];

          HAL_LLSUD2_IF(
              m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
              "OLD FLOW GROUP_IDX(%d), idx(%d),(upper, lower)=(%d, %d)",
              group_index, rMapping_Info.eISO[group_index],
              ctrl.base->int_sys_info.idx_iso_u[group_index],
              ctrl.base->int_sys_info.idx_iso_l[group_index]);
        }
      }
    } else {
      HAL_LLSUD2_IF(m_debugEnable, "ISO_TYPE(%d) Unvalid", iso_type_idx);
    }
  }
}

// ISO_Strategy -

// CT_Strategy +
void TuningDataProvider::get_all_ISP_CT_IDX(IDXCACHE_STAGE stage,
                                            IspBlockControl& ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info_with_sys_info.mapping_info
          : ctrl.base_imgsys->rMapping_Info_with_sys_info.mapping_info;
  for (uint32_t group_index = 0; group_index < NVRAM_ISP_REGS_CT_GROUP_NUM;
       group_index++) {
    rMapping_Info.eCT[group_index] =
      map_CT_value2index(ctrl.base->awb_info.cct, group_index);

    get_CTIdx_neighbor(ctrl, rMapping_Info.eCT[group_index], group_index);

    HAL_LLSUD2_IF(
      m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "GROUP_IDX(%d), ct(%d), idx(%d), (upper, lower)="
      "(%d, %d)",
      group_index, ctrl.base->awb_info.cct,
      rMapping_Info.eCT[group_index],
      ctrl.base->int_sys_info.idx_ct_u[group_index],
      ctrl.base->int_sys_info.idx_ct_l[group_index]);
  }
}
// CT_Strategy -

// LV_Strategy +
void TuningDataProvider::get_all_ISP_LV_IDX(IDXCACHE_STAGE stage,
                                            IspBlockControl& ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info_with_sys_info.mapping_info
          : ctrl.base_imgsys->rMapping_Info_with_sys_info.mapping_info;
  for (uint32_t group_index = 0; group_index < NVRAM_ISP_REGS_LV_GROUP_NUM;
       group_index++) {
    rMapping_Info.eLV[group_index] =
      map_LV_value2index(
        ctrl.base->ae_info.isp_data.i4RealLightValue_x10, group_index);

    get_LVIdx_neighbor(ctrl, rMapping_Info.eLV[group_index], group_index);

    HAL_LLSUD2_IF(
      m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "GROUP_IDX(%d), lv(%d), idx(%d), (upper, lower)="
      "(%d, %d)",
      group_index, ctrl.base->ae_info.isp_data.i4RealLightValue_x10,
      rMapping_Info.eLV[group_index],
      ctrl.base->int_sys_info.idx_lv_u[group_index],
      ctrl.base->int_sys_info.idx_lv_l[group_index]);
  }
}
// LV_Strategy -

// Ratio_Strategy +
void TuningDataProvider::get_all_ISP_Ratio_IDX(IDXCACHE_STAGE stage,
                                               IspBlockControl& ctrl,
                                               uint32_t const ratio) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info_with_sys_info.mapping_info
          : ctrl.base_imgsys->rMapping_Info_with_sys_info.mapping_info;
  for (uint32_t group_index = 0; group_index < NVRAM_ISP_REGS_RATIO_GROUP_NUM;
       group_index++) {
    rMapping_Info.eRatio[group_index] =
      map_Ratio_value2index(ratio, group_index);

    get_RatioIdx_neighbor(ctrl, rMapping_Info.eRatio[group_index],
                          ratio, group_index);

    HAL_LLSUD2_IF(
      m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "GROUP_IDX(%d), ratio(%d), idx(%d), (upper, lower)="
      "(%d, %d)",
      group_index, ratio,
      rMapping_Info.eRatio[group_index],
      ctrl.base->int_sys_info.idx_ratio_u[group_index],
      ctrl.base->int_sys_info.idx_ratio_l[group_index]);
  }
}
// Ratio_Strategy -

// ToneGain_Strategy +
void TuningDataProvider::get_all_ISP_ToneGain_IDX(IDXCACHE_STAGE stage,
                                                  IspBlockControl& ctrl,
                                                  MUINT32 u4ToneGain) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info_with_sys_info.mapping_info
          : ctrl.base_imgsys->rMapping_Info_with_sys_info.mapping_info;

  uint32_t final_tonegain = u4ToneGain;
  if (ctrl.base_imgsys->cust_hdr_input != -1) {
    final_tonegain = ctrl.base_imgsys->cust_hdr_input;
  }
  for (uint32_t group_index = 0;
       group_index < NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM;
       group_index++) {
    rMapping_Info.eToneGain[group_index] =
      map_ToneGain_value2index(final_tonegain, group_index);

    get_ToneGainIdx_neighbor(ctrl, rMapping_Info.eToneGain[group_index],
                             u4ToneGain, group_index);

    HAL_LLSUD2_IF(
      m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "GROUP_IDX(%d), tonegain(%d), cust_tone(%d), final_tonegain(%d),"
      "idx(%d) (upper, lower) = (%d, %d)",
      group_index, u4ToneGain, ctrl.base_imgsys->cust_hdr_input,
      final_tonegain,
      rMapping_Info.eToneGain[group_index],
      ctrl.base->int_sys_info.idx_tonegain_u[group_index],
      ctrl.base->int_sys_info.idx_tonegain_l[group_index]);
  }
}
// ToneGain_Strategy -

// DynamicRange_Strategy +
void TuningDataProvider::get_all_ISP_DR_IDX(IDXCACHE_STAGE stage,
                                            IspBlockControl& ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO&
    rMapping_Info_with_sys_info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info_with_sys_info
          : ctrl.base_imgsys->rMapping_Info_with_sys_info;
  for (uint32_t group_index = 0; group_index < NVRAM_ISP_REGS_DR_GROUP_NUM;
       group_index++) {
    rMapping_Info_with_sys_info.mapping_info.eDR[group_index] =
      map_DynamicRange_value2index(
        rMapping_Info_with_sys_info.i4DynamicRange, group_index);

    get_DRIdx_neighbor(ctrl,
                       rMapping_Info_with_sys_info.mapping_info.eDR[
                         group_index],
                       rMapping_Info_with_sys_info.i4DynamicRange,
                       group_index);

    HAL_LLSUD2_IF(
      m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "GROUP_IDX(%d), dr(%d), idx(%d) (upper, lower)="
      "(%d, %d)",
      group_index, rMapping_Info_with_sys_info.i4DynamicRange,
      rMapping_Info_with_sys_info.mapping_info.eDR[group_index],
      ctrl.base->int_sys_info.idx_dr_u[group_index],
      ctrl.base->int_sys_info.idx_dr_l[group_index]);
  }
}
// DynamicRange_Strategy -

// Zoom_Strategy +
void TuningDataProvider::get_all_ISP_Zoom_IDX(IDXCACHE_STAGE stage,
                                            IspBlockControl& ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info_with_sys_info.mapping_info
          : ctrl.base_imgsys->rMapping_Info_with_sys_info.mapping_info;
  for (uint32_t group_index = 0; group_index < NVRAM_ISP_REGS_ZOOM_GROUP_NUM;
       group_index++) {
    rMapping_Info.eZoom[group_index] =
      map_Zoom_value2index(
        ctrl.base->i4ZoomRatio_x100, group_index);

    get_ZOOMIdx_neighbor(ctrl, rMapping_Info.eZoom[group_index],
                         group_index);

    HAL_LLSUD2_IF(
      m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "GROUP_IDX(%d), zoom(%d), idx(%d)",
      group_index, ctrl.base->i4ZoomRatio_x100,
      rMapping_Info.eZoom[group_index]);
  }
}
// Zoom_Strategy -

EISO_T
TuningDataProvider::map_ISO_value2index(uint32_t const iso,
                                        EISO_GROUP_T iso_group) const {
  if (!m_minISOvalid) {
    HAL_LLSUE1("[%s] sensorIdx(%lu), minISO is unvalid",
        __FUNCTION__, m_sensor_index);
  }

  uint32_t group_idx =
    (iso_group > m_all_interval.Iso_Env.size() - 1)
      ? m_all_interval.Iso_Env.size() - 1 : iso_group;
  uint16_t length = m_all_interval.Iso_Env[group_idx].size();

  for (int i = 0; i < length; i++) {
    if (iso <= m_all_interval.Iso_Env[group_idx][i])
      return static_cast<EISO_T>(i);
  }

  return static_cast<EISO_T>(length - 1);  // max
}

EZoom_T TuningDataProvider::map_Zoom_value2index(
    uint32_t const zoom_ratio_x100) const {
  MUINT16 length = m_all_interval.Zoom_Env[0].size();

  for (int i = 0; i < length; i++) {
    if (zoom_ratio_x100 <= m_all_interval.Zoom_Env[0][i])
      return static_cast<EZoom_T>(i);
  }

  return static_cast<EZoom_T>(length - 1);  // max
}

EZoom_T TuningDataProvider::map_Zoom_value2index(
    uint32_t const zoom_ratio_x100,
    uint32_t zoom_group) const {
  uint32_t group_idx =
    (zoom_group > m_all_interval.Zoom_Env.size() - 1)
      ? m_all_interval.Zoom_Env.size() - 1 : zoom_group;
  MUINT16 length = m_all_interval.Zoom_Env[group_idx].size();

  for (int i = 0; i < length; i++) {
    if (zoom_ratio_x100 <= m_all_interval.Zoom_Env[group_idx][i])
      return static_cast<EZoom_T>(i);
  }

  return static_cast<EZoom_T>(length - 1);  // max
}

ELV_T
TuningDataProvider::map_LV_value2index(int32_t const lv,
                                       uint32_t lv_group) const {
  uint32_t group_idx =
    (lv_group > m_all_interval.Lv_Env.size() - 1)
      ? m_all_interval.Lv_Env.size() - 1 : lv_group;
  MUINT16 length = m_all_interval.Lv_Env[group_idx].size();

  for (int i = 0; i < length; i++) {
    if (lv <= m_all_interval.Lv_Env[group_idx][i])
      return static_cast<ELV_T>(i);
  }
  return static_cast<ELV_T>(length - 1);  // max
}

ECT_T
TuningDataProvider::map_CT_value2index(int32_t const ct,
                                       uint32_t ct_group) const {
  uint32_t group_idx =
    (ct_group > m_all_interval.Ct_Env.size() - 1)
      ? m_all_interval.Ct_Env.size() - 1 : ct_group;
  MUINT16 length = m_all_interval.Ct_Env[group_idx].size();

  for (int i = 0; i < length; i++) {
    if (ct <= m_all_interval.Ct_Env[group_idx][i])
      return static_cast<ECT_T>(i);
  }
  return static_cast<ECT_T>(length - 1);  // max
}

ERatio_T TuningDataProvider::map_Ratio_value2index(
    int32_t const ratio,
    uint32_t ratio_group) const {
  uint32_t group_idx =
    (ratio_group > m_all_interval.Ratio_Env.size() - 1)
      ? m_all_interval.Ratio_Env.size() - 1 : ratio_group;
  MUINT16 length = m_all_interval.Ratio_Env[group_idx].size();

  for (int i = 0; i < length; i++) {
    if (ratio <= m_all_interval.Ratio_Env[group_idx][i])
      return static_cast<ERatio_T>(i);
  }
  return static_cast<ERatio_T>(length - 1);  // max
}

EToneGain_T TuningDataProvider::map_ToneGain_value2index(
                                    int32_t const tone_gain,
                                    uint32_t tonegain_group) const {
  uint32_t group_idx =
    (tonegain_group > m_all_interval.Tonegain_Env.size() - 1)
      ? m_all_interval.Tonegain_Env.size() - 1 : tonegain_group;
  MUINT16 length = m_all_interval.Tonegain_Env[group_idx].size();

  for (int i = 0; i < length; i++) {
    if (tone_gain <= m_all_interval.Tonegain_Env[group_idx][i])
      return static_cast<EToneGain_T>(i);
  }
  return static_cast<EToneGain_T>(length - 1);  // max
}

EDR_T TuningDataProvider::map_DynamicRange_value2index(
                                    int32_t const dynamic_range,
                                    uint32_t dr_group) const {
  uint32_t group_idx =
    (dr_group > m_all_interval.Dr_Env.size() - 1)
      ? m_all_interval.Dr_Env.size() - 1 : dr_group;
  MUINT16 length = m_all_interval.Dr_Env[group_idx].size();

  for (int i = 0; i < length; i++) {
    if (dynamic_range <= m_all_interval.Dr_Env[group_idx][i])
      return static_cast<EDR_T>(i);
  }
  return static_cast<EDR_T>(length - 1);  // max
}

void TuningDataProvider::get_ISOIdx_neighbor(IspBlockControl& ctrl,
                                             uint32_t iso_type,
                                             uint32_t iso_group) {
  uint32_t group_idx =
    (iso_group > m_all_interval.Iso_Env.size() - 1)
      ? m_all_interval.Iso_Env.size() - 1 : iso_group;
  uint32_t iso = ctrl.base->isp_iso_info[iso_type].isp_iso_value;
  uint32_t iso_idx = ctrl.base->isp_iso_info[iso_type].isp_iso_idx[group_idx];
  uint32_t max_iso_idx = m_all_interval.Iso_Env[group_idx].size() - 1;

  if (iso >= (EISO_T)m_all_interval.Iso_Env[group_idx][max_iso_idx]) {
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_l[group_idx] = max_iso_idx;
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_u[group_idx] = max_iso_idx;
  } else if (iso_idx == 0) {
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_l[group_idx] = 0;
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_u[group_idx] = 0;
  } else if (iso == (EISO_T)m_all_interval.Iso_Env[group_idx][iso_idx]) {
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_l[group_idx] = iso_idx;
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_u[group_idx] = iso_idx;
  } else {
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_l[group_idx] = iso_idx - 1;
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_u[group_idx] = iso_idx;
  }

  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
        "(iso_type, iso_group, group_idx) = (%d, %d, %d), "
        "(upIdx, lowerIdx, upISO, lowerISO) = (%d, %d, %d, %d)",
        iso_type, iso_group, group_idx,
        ctrl.base->isp_iso_info[iso_type].isp_iso_idx_u[group_idx],
        ctrl.base->isp_iso_info[iso_type].isp_iso_idx_l[group_idx],
        m_all_interval.Iso_Env[group_idx][
            ctrl.base->isp_iso_info[iso_type].isp_iso_idx_u[group_idx]],
        m_all_interval.Iso_Env[group_idx][
            ctrl.base->isp_iso_info[iso_type].isp_iso_idx_l[group_idx]]);
}

void TuningDataProvider::get_CTIdx_neighbor(IspBlockControl& ctrl,
                                            ECT_T const ct_idx,
                                            uint32_t ct_group) {
  int32_t ct = ctrl.base->awb_info.cct;
  uint32_t group_idx =
    (ct_group > m_all_interval.Ct_Env.size() - 1)
      ? m_all_interval.Ct_Env.size() - 1 : ct_group;
  uint32_t max_ct_idx = m_all_interval.Ct_Env[group_idx].size() - 1;

  if (ct >= (ECT_T)m_all_interval.Ct_Env[group_idx][max_ct_idx]) {
    ctrl.base->int_sys_info.idx_ct_l[group_idx] =
      static_cast<ECT_T>(max_ct_idx);
    ctrl.base->int_sys_info.idx_ct_u[group_idx] =
      static_cast<ECT_T>(max_ct_idx);
  } else if (ct_idx == 0) {
    ctrl.base->int_sys_info.idx_ct_l[group_idx] = static_cast<ECT_T>(0);
    ctrl.base->int_sys_info.idx_ct_u[group_idx] = static_cast<ECT_T>(0);
  } else if (ct == (int32_t)m_all_interval.Ct_Env[group_idx][ct_idx]) {
    ctrl.base->int_sys_info.idx_ct_l[group_idx] =
      static_cast<ECT_T>(ct_idx);
    ctrl.base->int_sys_info.idx_ct_u[group_idx] =
      static_cast<ECT_T>(ct_idx);
  } else {
    ctrl.base->int_sys_info.idx_ct_l[group_idx] =
      static_cast<ECT_T>(ct_idx - 1);
    ctrl.base->int_sys_info.idx_ct_u[group_idx] =
      static_cast<ECT_T>(ct_idx);
  }

  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
        "(ct_group, group_idx) = (%d, %d), (upIdx, lowerIdx, upCt, lowerCt)"
        " = (%d, %d, %d, %d)",
        ct_group, group_idx,
        ctrl.base->int_sys_info.idx_ct_u[group_idx],
        ctrl.base->int_sys_info.idx_ct_l[group_idx],
        m_all_interval.Ct_Env[group_idx][
            ctrl.base->int_sys_info.idx_ct_u[group_idx]],
        m_all_interval.Ct_Env[group_idx][
            ctrl.base->int_sys_info.idx_ct_l[group_idx]]);
}

void TuningDataProvider::get_LVIdx_neighbor(IspBlockControl& ctrl,
                                            ELV_T const lv_idx,
                                            uint32_t lv_group) {
  int32_t lv = ctrl.base->ae_info.isp_data.i4RealLightValue_x10;
  uint32_t group_idx =
    (lv_group > m_all_interval.Lv_Env.size() - 1)
      ? m_all_interval.Lv_Env.size() - 1 : lv_group;
  uint32_t max_lv_idx = m_all_interval.Lv_Env[group_idx].size() - 1;

  if (lv >= (ELV_T)m_all_interval.Lv_Env[group_idx][max_lv_idx]) {
    ctrl.base->int_sys_info.idx_lv_l[group_idx] =
        static_cast<ELV_T>(max_lv_idx);
    ctrl.base->int_sys_info.idx_lv_u[group_idx] =
        static_cast<ELV_T>(max_lv_idx);
  } else if (lv_idx == 0) {
    ctrl.base->int_sys_info.idx_lv_l[group_idx] = static_cast<ELV_T>(0);
    ctrl.base->int_sys_info.idx_lv_u[group_idx] = static_cast<ELV_T>(0);
  } else if (lv == (int32_t)m_all_interval.Lv_Env[group_idx][lv_idx]) {
    ctrl.base->int_sys_info.idx_lv_l[group_idx] = static_cast<ELV_T>(lv_idx);
    ctrl.base->int_sys_info.idx_lv_u[group_idx] = static_cast<ELV_T>(lv_idx);
  } else {
    ctrl.base->int_sys_info.idx_lv_l[group_idx] =
        static_cast<ELV_T>(lv_idx - 1);
    ctrl.base->int_sys_info.idx_lv_u[group_idx] = static_cast<ELV_T>(lv_idx);
  }
  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
        "(lv_group, group_idx) = (%d, %d), (upIdx, lowerIdx, upLv, lowerLv)"
        " = (%d, %d, %d, %d)",
        lv_group, group_idx,
        ctrl.base->int_sys_info.idx_lv_u[group_idx],
        ctrl.base->int_sys_info.idx_lv_l[group_idx],
        m_all_interval.Lv_Env[group_idx][
            ctrl.base->int_sys_info.idx_lv_u[group_idx]],
        m_all_interval.Lv_Env[group_idx][
            ctrl.base->int_sys_info.idx_lv_l[group_idx]]);
}

void TuningDataProvider::get_ZOOMIdx_neighbor(IspBlockControl& ctrl,
                                              EZoom_T const zoom_idx,
                                              uint32_t zoom_group) {
  int32_t zoom = ctrl.base->i4ZoomRatio_x100;
  uint32_t group_idx =
    (zoom_group > m_all_interval.Zoom_Env.size() - 1)
      ? m_all_interval.Zoom_Env.size() - 1 : zoom_group;
  uint32_t max_zoom_idx = m_all_interval.Zoom_Env[group_idx].size() - 1;

  if (zoom >= (MUINT32)m_all_interval.Zoom_Env[group_idx][max_zoom_idx]) {
    ctrl.base->int_sys_info.idx_zoom_l[group_idx] =
        static_cast<EZoom_T>(max_zoom_idx);
    ctrl.base->int_sys_info.idx_zoom_u[group_idx] =
        static_cast<EZoom_T>(max_zoom_idx);
  } else if (zoom_idx == 0) {
    ctrl.base->int_sys_info.idx_zoom_l[group_idx] = static_cast<EZoom_T>(0);
    ctrl.base->int_sys_info.idx_zoom_u[group_idx] = static_cast<EZoom_T>(0);
  } else if (zoom ==
             (MUINT32)m_all_interval.Zoom_Env[group_idx][zoom_idx]) {
    ctrl.base->int_sys_info.idx_zoom_l[group_idx] =
      static_cast<EZoom_T>(zoom_idx);
    ctrl.base->int_sys_info.idx_zoom_u[group_idx] =
      static_cast<EZoom_T>(zoom_idx);
  } else {
    ctrl.base->int_sys_info.idx_zoom_l[group_idx] =
      static_cast<EZoom_T>(zoom_idx - 1);
    ctrl.base->int_sys_info.idx_zoom_u[group_idx] = zoom_idx;
  }

  HAL_LLSUD2_IF(
      m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "(zoom_group, group_idx) = (%d, %d), "
      "(upIdx, lowerIdx, upZoom, lowerZoom) = (%d, %d, %d, %d)",
      zoom_group, group_idx,
      ctrl.base->int_sys_info.idx_zoom_u[group_idx],
      ctrl.base->int_sys_info.idx_zoom_l[group_idx],
      m_all_interval.Zoom_Env[group_idx][
        ctrl.base->int_sys_info.idx_zoom_u[group_idx]],
      m_all_interval.Zoom_Env[group_idx][
        ctrl.base->int_sys_info.idx_zoom_l[group_idx]]);
}

void TuningDataProvider::get_RatioIdx_neighbor(IspBlockControl& ctrl,
                                               ERatio_T const ratio_idx,
                                               uint32_t const ratio,
                                               uint32_t ratio_group) {
  uint32_t group_idx =
    (ratio_group > m_all_interval.Ratio_Env.size() - 1)
      ? m_all_interval.Ratio_Env.size() - 1 : ratio_group;
  uint32_t max_ratio_idx = m_all_interval.Ratio_Env[group_idx].size() - 1;

  if (ratio >=
        (ERatio_T)m_all_interval.Ratio_Env[group_idx][max_ratio_idx]) {
    ctrl.base->int_sys_info.idx_ratio_l[group_idx] =
      static_cast<ERatio_T>(max_ratio_idx);
    ctrl.base->int_sys_info.idx_ratio_u[group_idx] =
      static_cast<ERatio_T>(max_ratio_idx);
  } else if (ratio_idx == 0) {
    ctrl.base->int_sys_info.idx_ratio_l[group_idx] =
      static_cast<ERatio_T>(0);
    ctrl.base->int_sys_info.idx_ratio_u[group_idx] =
      static_cast<ERatio_T>(0);
  } else if (ratio ==
              (ERatio_T)m_all_interval.Ratio_Env[group_idx][ratio_idx]) {
    ctrl.base->int_sys_info.idx_ratio_l[group_idx] =
      static_cast<ERatio_T>(ratio_idx);
    ctrl.base->int_sys_info.idx_ratio_u[group_idx] =
      static_cast<ERatio_T>(ratio_idx);
  } else {
    ctrl.base->int_sys_info.idx_ratio_l[group_idx] =
      static_cast<ERatio_T>(ratio_idx - 1);
    ctrl.base->int_sys_info.idx_ratio_u[group_idx] =
      static_cast<ERatio_T>(ratio_idx);
  }

  HAL_LLSUD2_IF(
      m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "(lv_group, group_idx) = (%d, %d), (upIdx, lowerIdx, upRatio, lowerRatio)"
      " = (%d, %d, %d, %d)",
      ratio_group, group_idx,
      ctrl.base->int_sys_info.idx_ratio_u[group_idx],
      ctrl.base->int_sys_info.idx_ratio_l[group_idx],
      m_all_interval.Ratio_Env[group_idx][
        ctrl.base->int_sys_info.idx_ratio_u[group_idx]],
      m_all_interval.Ratio_Env[group_idx][
        ctrl.base->int_sys_info.idx_ratio_l[group_idx]]);
}

void TuningDataProvider::get_ToneGainIdx_neighbor(
    IspBlockControl& ctrl,
    EToneGain_T const tonegain_idx,
    uint32_t const tonegain,
    uint32_t tonegain_group) {
  uint32_t group_idx =
    (tonegain_group > m_all_interval.Tonegain_Env.size() - 1)
      ? m_all_interval.Tonegain_Env.size() - 1 : tonegain_group;
  uint32_t max_tonegain_idx = m_all_interval.Tonegain_Env[group_idx].size() - 1;

  if (tonegain >=
        (EToneGain_T)m_all_interval.Tonegain_Env[group_idx][max_tonegain_idx]) {
    ctrl.base->int_sys_info.idx_tonegain_l[group_idx] =
      static_cast<EToneGain_T>(max_tonegain_idx);
    ctrl.base->int_sys_info.idx_tonegain_u[group_idx] =
      static_cast<EToneGain_T>(max_tonegain_idx);
  } else if (tonegain_idx == 0) {
    ctrl.base->int_sys_info.idx_tonegain_l[group_idx] =
      static_cast<EToneGain_T>(0);
    ctrl.base->int_sys_info.idx_tonegain_u[group_idx] =
      static_cast<EToneGain_T>(0);
  } else if (tonegain ==
             (EToneGain_T)m_all_interval.Tonegain_Env[
                group_idx][tonegain_idx]) {
    ctrl.base->int_sys_info.idx_tonegain_l[group_idx] =
      static_cast<EToneGain_T>(tonegain_idx);
    ctrl.base->int_sys_info.idx_tonegain_u[group_idx] =
      static_cast<EToneGain_T>(tonegain_idx);
  } else {
    ctrl.base->int_sys_info.idx_tonegain_l[group_idx] =
      static_cast<EToneGain_T>(tonegain_idx - 1);
    ctrl.base->int_sys_info.idx_tonegain_u[group_idx] =
      static_cast<EToneGain_T>(tonegain_idx);
  }

  HAL_LLSUD2_IF(
      m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "(tonegain_group, group_idx) = (%d, %d), "
      "(upIdx, lowerIdx, upToneGain, lowerToneGain)"
      " = (%d, %d, %d, %d)",
      tonegain_group, group_idx,
      ctrl.base->int_sys_info.idx_tonegain_u[group_idx],
      ctrl.base->int_sys_info.idx_tonegain_l[group_idx],
      m_all_interval.Tonegain_Env[group_idx][
        ctrl.base->int_sys_info.idx_tonegain_u[group_idx]],
      m_all_interval.Tonegain_Env[group_idx][
        ctrl.base->int_sys_info.idx_tonegain_l[group_idx]]);
}

void TuningDataProvider::get_DRIdx_neighbor(IspBlockControl& ctrl,
                                            EDR_T const dr_idx,
                                            int32_t const dr,
                                            uint32_t dr_group) {
  uint32_t group_idx =
    (dr_group > m_all_interval.Dr_Env.size() - 1)
      ? m_all_interval.Dr_Env.size() - 1 : dr_group;
  uint32_t max_dr_idx = m_all_interval.Dr_Env[group_idx].size() - 1;

  if (dr >= (EDR_T)m_all_interval.Dr_Env[group_idx][max_dr_idx]) {
    ctrl.base->int_sys_info.idx_dr_l[group_idx] =
        static_cast<EDR_T>(max_dr_idx);
    ctrl.base->int_sys_info.idx_dr_u[group_idx] =
        static_cast<EDR_T>(max_dr_idx);
  } else if (dr_idx == 0) {
    ctrl.base->int_sys_info.idx_dr_l[group_idx] = static_cast<EDR_T>(0);
    ctrl.base->int_sys_info.idx_dr_u[group_idx] = static_cast<EDR_T>(0);
  } else if (dr == (int32_t)m_all_interval.Dr_Env[group_idx][dr_idx]) {
    ctrl.base->int_sys_info.idx_dr_l[group_idx] = static_cast<EDR_T>(dr_idx);
    ctrl.base->int_sys_info.idx_dr_u[group_idx] = static_cast<EDR_T>(dr_idx);
  } else {
    ctrl.base->int_sys_info.idx_dr_l[group_idx] =
        static_cast<EDR_T>(dr_idx - 1);
    ctrl.base->int_sys_info.idx_dr_u[group_idx] = static_cast<EDR_T>(dr_idx);
  }
  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
        "(lv_group, group_idx) = (%d, %d), (upIdx, lowerIdx, upLv, lowerLv)"
        " = (%d, %d, %d, %d)",
        dr_group, group_idx,
        ctrl.base->int_sys_info.idx_dr_u[group_idx],
        ctrl.base->int_sys_info.idx_dr_l[group_idx],
        m_all_interval.Dr_Env[group_idx][
            ctrl.base->int_sys_info.idx_dr_u[group_idx]],
        m_all_interval.Dr_Env[group_idx][
            ctrl.base->int_sys_info.idx_dr_l[group_idx]]);
}

int TuningDataProvider::updateConfig(IspBlockControl& ctrl,
                                     NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info_with_sys_info.mapping_info
          : ctrl.base_imgsys->rMapping_Info_with_sys_info.mapping_info;

  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    std::string str_factor_value = "MTKCam";
    MBOOL ret = NSCam::ATMsEventMgr::getInstance()->getFactor("APP_NAME",
                                                              str_factor_value);
    rMapping_Info.eApp =
        (EApp_T)m_isp_tuning_custom->map_AppName_to_MappingInfo(
            str_factor_value.c_str(), 0);

    if (ctrl.base->mock_camsys)
      rMapping_Info.eApp = NSIspTuning::EApp_MOCK_MODE;

    get_all_ISP_Zoom_IDX(stage, ctrl);

    rMapping_Info.eYUVSize =
        (EYUVSize_T)m_isp_tuning_custom->map_Target_Size_to_MappingInfo(
            ctrl.base->rCropRzInfo.targetSize.width(),
            ctrl.base->rCropRzInfo.targetSize.height(),
            "do_validatePerFrameP1");

    EStandard_T curr_standard = _colorSpace2Standard(ctrl);
    if (rMapping_Info.eStandard != curr_standard) {
      HAL_LLSUD1("switch standard from (%d) to (%d)",
                 rMapping_Info.eStandard, curr_standard);
      ctrl.base->is_switch_standard = true;
    } else {
      ctrl.base->is_switch_standard = false;
    }
    rMapping_Info.eStandard = curr_standard;

    if (ctrl.base->is_camsys_reprocess) {
      HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
        "is camsys reprocess, skip fw tripod");
    } else {
      fwAlgoCalculateTripod(ctrl, rMapping_Info.eAction);
      for (uint32_t group_index = 0;
          group_index < NVRAM_ISP_REGS_TRIPOD_GROUP_NUM; group_index++) {
        rMapping_Info.eTripod[group_index] =
          (ETripod_T)ctrl.base->tripodOutput.tripod_flag;
      }
    }

    HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "eStandard(%d), eTripod[0](%d), is_camsys_reprocess(%d)",
      rMapping_Info.eStandard, rMapping_Info.eTripod[0],
      ctrl.base->is_camsys_reprocess);

    ctrl.base->rMapping_Info_with_sys_info.i4ZoomRatio_x100 =
        ctrl.base->i4ZoomRatio_x100;
    ctrl.base->standard_enable =
      (rMapping_Info.eStandard != EStandard_Conventional);

    memcpy(static_cast<void*>(&ctrl.base->rMapping_Info_with_sys_info.int_info),
      &(ctrl.base->int_sys_info), sizeof(interpolation_sys_info));

    auto idx_mgr =
        IdxMgr::createInstance(static_cast<ESensorDev_T>(m_sensor_dev_id));
    idx_mgr->updateLatestMappingInfo(static_cast<ESensorDev_T>(m_sensor_dev_id),
                                     ctrl.base->rMapping_Info_with_sys_info);
    idx_mgr->updateLatestMappingInfo(
        static_cast<ESensorDev_T>(m_sensor_dev_id),
        ctrl.base->rMapping_Info_with_sys_info.mapping_info);
    if (m_DebugSample >= 0) {
      m_tuning_db_handler->runCameraDebugSample();
    }

    queryPortSelectForCamsys(rMapping_Info, ctrl);
  } else if (stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    ISP_HISTORY_T* pisp_hist =
        reinterpret_cast<ISP_HISTORY_T*>(ctrl.buf_isp_history.getVa());

    if (ctrl.base_imgsys->is_capture)
      rMapping_Info.eStandard = _colorSpace2Standard(ctrl);

    if (pisp_hist && pisp_hist->tnc_hist.isHistoryValid) {
        // Tone Gain Only Valid after MCNR IDI Stage
        auto pTncMgr = TncMgr::getInstance(m_sensor_index, m_user_id);
        if (pTncMgr == nullptr) {
          HAL_LLSUE1("TncMgr getInstance fail");
        } else {
          tone_gain_output* tnc_gain_output = pTncMgr->getLatest_ToneGain();
          get_all_ISP_ToneGain_IDX(stage, ctrl, tnc_gain_output->u4ToneGain);
          ctrl.base->rMapping_Info_with_sys_info.u4ToneGain =
                                                  tnc_gain_output->u4ToneGain;
        }
    }

    rMapping_Info.eYUVSize =
        (EYUVSize_T)m_isp_tuning_custom->map_Target_Size_to_MappingInfo(
            ctrl.base->rCropRzInfo.targetSize.width(),
            ctrl.base->rCropRzInfo.targetSize.height(),
            "do_validatePerFrameP2");

    if (ctrl.base_imgsys->is_capture) {
      ctrl.base->tripodOutput.smooth_flag = false;
      HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
        "is_capture(%d), set smooth_flag(%d) false",
        ctrl.base_imgsys->is_capture, ctrl.base->tripodOutput.smooth_flag);
    }
  }

  m_idxmgr.updateMergeKeyInfo(rMapping_Info);

  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
    "[CAT][ISP][DB_CHECK][TUNING_DATA] magic_num:%lu eLV:%d "
    "eCT:%d eZoom:%d eYUVSize:%d",
    ctrl.base->u8Id, rMapping_Info.eLV[0], rMapping_Info.eCT[0],
    rMapping_Info.eZoom[0], rMapping_Info.eYUVSize);

  return 0;
}

void TuningDataProvider::queryPortSelectForCamsys(
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info,
    IspBlockControl& ctrl) {
  std::set<int> found_ports;

  for (int i = gPortMap.size() - 1; i >= 0; --i) {
    PortInputType& key = gPortMap[i].key;
    PortOutputType& val = gPortMap[i].val;

    int feature = std::get<0>(key);
    int stage = std::get<1>(key);
    int sensor_feature = std::get<2>(key);
    int custom_hint = std::get<3>(key);
    int bit_depth = std::get<4>(key);
    int port_index = std::get<0>(val);
    int mux_select = std::get<1>(val);

    bool index_in_select_info =
      (ctrl.base_port_select_info.find(port_index) !=
       ctrl.base_port_select_info.end());

    if (index_in_select_info && !found_ports.count(port_index)) {
      bool scenario_check_result =
        (feature < 0 ||
         feature == static_cast<int>(rMapping_Info.eFeature)) &&
        (stage < 0 ||
         stage == static_cast<int>(rMapping_Info.eStage)) &&
        (sensor_feature < 0 ||
         sensor_feature == static_cast<int>(rMapping_Info.eSensorFeature)) &&
        (custom_hint < 0 ||
         custom_hint == static_cast<int>(rMapping_Info.eCustomFeature));

      bool bit_depth_check_result =
        (bit_depth != 0) && (ctrl.bitdepth_map[port_index] == bit_depth);

      if (scenario_check_result || bit_depth_check_result) {
        if ((ctrl.base_port_select_info)[port_index] != NULL) {
          *((ctrl.base_port_select_info)[port_index]) = mux_select;
        }

        found_ports.insert(port_index);

        HAL_LLSUD2_IF(m_debugEnable,
          "base <(f, s, fs, c, bitdepth), (port id, sel)> "
          "= <(%d, %d, %d, %d, %d), (0x%x, %d)>",
          rMapping_Info.eFeature, rMapping_Info.eStage,
          rMapping_Info.eSensorFeature,
          rMapping_Info.eCustomFeature,
          bit_depth, port_index, mux_select);
      }
    }
  }
}

int TuningDataProvider::updateConfigBy3AStatistics(
    IspBlockControl& ctrl,
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO&
    rMapping_Info_with_sys_info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info_with_sys_info
          : ctrl.base_imgsys->rMapping_Info_with_sys_info;

  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    calculate_ISP_ISO(stage, ctrl);
    get_all_ISP_ISO_IDX(stage, ctrl);

    get_all_ISP_LV_IDX(stage, ctrl);

    get_all_ISP_CT_IDX(stage, ctrl);

    rMapping_Info_with_sys_info.i4DynamicRange =
      NSIspTuning::IspTuningCustom::map_dr_source_target(ctrl);

    get_all_ISP_DR_IDX(stage, ctrl);

    rMapping_Info_with_sys_info.i4Iso =
      ctrl.base->isp_iso_info[kAfterFUS].isp_iso_value;
    rMapping_Info_with_sys_info.i4RealLightValue_x10 =
      ctrl.base->ae_info.isp_data.i4RealLightValue_x10;
    rMapping_Info_with_sys_info.cct = ctrl.base->awb_info.cct;

    memcpy(static_cast<void*>(&rMapping_Info_with_sys_info.int_info),
      &(ctrl.base->int_sys_info), sizeof(interpolation_sys_info));

    if (ctrl.base->is_enable_HQC) {
      HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
                    "HQC capture update iso/ct/lv/dr key");
    }
  } else if (stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (ctrl.base_imgsys->
          rMapping_Info_with_sys_info.mapping_info.eAction ==
            EAction_Capture) {
      calculate_ISP_ISO(stage, ctrl);
      get_all_ISP_ISO_IDX(stage, ctrl);
      rMapping_Info_with_sys_info.i4Iso =
        ctrl.base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].iso;
    }

    memcpy(static_cast<void*>(&rMapping_Info_with_sys_info.int_info),
      &(ctrl.base->int_sys_info), sizeof(interpolation_sys_info));
  }

  auto idx_mgr =
    IdxMgr::createInstance(static_cast<ESensorDev_T>(m_sensor_dev_id));
  idx_mgr->updateLatestMappingInfo(static_cast<ESensorDev_T>(m_sensor_dev_id),
                                   rMapping_Info_with_sys_info);
  idx_mgr->updateLatestMappingInfo(static_cast<ESensorDev_T>(m_sensor_dev_id),
                                   rMapping_Info_with_sys_info.mapping_info);

  return 0;
}

TuningDataProvider::~TuningDataProvider() {
  HAL_LLSUD1("destory instance (FwTripod) for idx %lu, user id %lu, addr (%p)",
               m_sensor_index, m_user_id, this);
  if (nullptr != m_pIspFWTRP) {
    m_pIspFWTRP->destroyInstance();
    m_pIspFWTRP = nullptr;
  }

  m_tuning_db_handler = nullptr;
}

template <class IspGroupType>
bool TuningDataProvider::isInterpolation(
    typename IspGroupType::SubGroupId) const {
  return m_interpolation;
}

int TuningDataProvider::sendcmd(kTuningProviderCmd_T cmd,
                                intptr_t arg1, uint32_t sizeArg1,
                                intptr_t arg2, uint32_t sizeArg2) {
  switch (cmd) {
    case kTuningProviderCmd_getNvram_Feature_interpolation:
      // getNvram_Feature_interpolation(arg1, arg2);
      break;

    case kTuningProviderCmd_CalculateMsf_with_luma_mean:
      // CalculateMsf_with_luma_mean(
      //       *reinterpret_cast<ISP_NVRAM_MSF_T*>(arg1),
      //       *reinterpret_cast<uint32_t*>(arg2));
      break;
    case kTuningProviderCmd_get_AOV_tuning:
        // checksize
        if (sizeArg1 >= sizeof(Isp_AOV_DBType)) {
          *reinterpret_cast<Isp_AOV_DBType*>(arg1) =
            getAOVTuning(reinterpret_cast<void*>(arg2));
          HAL_LLSUD1("[%s] buffer ptr(%p) size(%d) type ptr(%p) size(%d)",
                     __FUNCTION__, reinterpret_cast<void*>(arg1),
                     sizeArg1, reinterpret_cast<void*>(arg2), sizeArg2);
        } else {
          HAL_LLSUE1("AOV tuning buffer too small size(%d)", sizeArg1);
        }
      break;
    case kTuningProviderCmd_get_AOV_tuning_size:
      if (sizeArg1 >= sizeof(int)) {
          *reinterpret_cast<int*>(arg1) = sizeof(Isp_AOV_DBType);
          HAL_LLSUD1("[%s] size of AOV tuning(%lu)", __FUNCTION__,
                     sizeof(Isp_AOV_DBType));
        } else {
          HAL_LLSUE1("AOV tuning size buffer too small size(%d)", sizeArg1);
        }
      break;
    default:
      HAL_LLSUD1("Unsupport Command(%d)", cmd);
      return -ENOTSUP;
  }
  return 0;
}

void TuningDataProvider::set_scenario_data(
  IspBlockControl* ctrl,
  const NSIspTuning::IDXCACHE_STAGE& stage) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl->base->rMapping_Info_with_sys_info.mapping_info
          : ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info;

  const std::shared_ptr<AllModuleQueryResult>& allresult =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT];

  std::lock_guard<std::mutex> lock(g_watermark_lock[m_sensor_index]);

  int8_t group_id =
    static_cast<int8_t>(mtk::isphal::FORCE_GET_PROP(
                            "vendor.dataprovider.debug.scenario.group", -1));

  char pScenarioKey[PROPERTY_VALUE_MAX];
  NSCam::Utils::Properties::property_get(
    "vendor.dataprovider.debug.scenario.key", pScenarioKey, "");

  std::string m_scenario_key(pScenarioKey);

  if (!m_scenario_key.empty()) {
    m_scenario_key_history[m_sensor_index] = "";
    for_each(m_scenario_key.begin(), m_scenario_key.end(),
           [](char& c) { c = tolower(c); });
    if (m_scenario_key.find("ct") != std::string::npos) {
      // mDrawKeyCtrl.en_bit.ct = 1;
      m_scenario_key_history[m_sensor_index] +=
        "CT " + std::to_string(ctrl->base->awb_info.cct) + ",";
    }
    if (m_scenario_key.find("lv") != std::string::npos) {
      // mDrawKeyCtrl.en_bit.lv = 1;
      m_scenario_key_history[m_sensor_index] += "LV " +
        std::to_string(ctrl->base->ae_info.isp_data.i4RealLightValue_x10) +
        ",";
    }
    if (m_scenario_key.find("zoom") != std::string::npos) {
      // mDrawKeyCtrl.en_bit.zoom = 1;
      m_scenario_key_history[m_sensor_index] +=
        "ZOOM " + std::to_string(ctrl->base->i4ZoomRatio_x100) + ",";
    }
    if (m_scenario_key.find("dr") != std::string::npos) {
      // mDrawKeyCtrl.en_bit.dr = 1;
      m_scenario_key_history[m_sensor_index] += "DR " +
        std::to_string(
            ctrl->base->rMapping_Info_with_sys_info.i4DynamicRange) + ",";
    }
    m_scenario_key_history[m_sensor_index] +=
        TUNING_MAPPING_INFO(rMapping_Info).key_info_to_string(
                                            m_scenario_key, m_all_interval,
                                            ctrl->base->int_sys_info,
                                            group_id);
    HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
                  "m_scenario_key: %s group_id: %d m_scenario_key_history: %s",
                  m_scenario_key.c_str(), group_id,
                  m_scenario_key_history[m_sensor_index].c_str());
  } else {
    if (m_debugEnable & DATA_PROVIDER_LOG_PERFRAME) {
      HAL_LLSUW1("m_scenario_key get fail! sensorIndex(%lu), SensorDevId %lu",
                 m_sensor_index, m_sensor_dev_id);
    }
  }

  if (rMapping_Info.eAction == NSIspTuning::EAction_Capture) {
      m_scenario_capture_history = std::string(allresult->scenario_name);
      m_scenario_count = SCENARIO_COUNT_DOWN_NUM;
  } else {
    m_scenario_preview_history[m_sensor_index] =
                                    std::string(allresult->scenario_name);
    if (m_scenario_count != 0) {
      m_scenario_count--;
    } else {
      m_scenario_capture_history.clear();
    }
  }

  return;
}

void TuningDataProvider::write_scenario_recorder(
  IspBlockControl* ctrl,
  const NSIspTuning::IDXCACHE_STAGE& stage) {
  if (m_debugEnable || ctrl->base->sr_para.enable) {
    std::string scenarios_str;
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      getMappingInfoByStage(ctrl, stage);
    std::unordered_map<std::string, int> scenario_map;

    bool atms_sceanrio_recorder_enable =
      ctrl->base->sr_para.enable &&
      ((rMapping_Info.eAction == EAction_Capture &&
        ctrl->base->captureNddEnable) ||
       ctrl->base->streamNddEnable);

    for (int i = 0; i < IDXCACHE_VALTYPE_NUM; i++) {
      const std::shared_ptr<AllModuleQueryResult>& allresult =
        ctrl->all_result[i];
      std::string scenario_name(allresult == nullptr ?
                                "" : allresult->scenario_name);
      if (!scenario_name.empty()) {
        auto it = scenario_map.find(scenario_name);

        if (it != scenario_map.end()) {
          // already in scenario_map
          continue;
        } else {
          if (scenario_map.size())
            scenarios_str = scenarios_str + " & " + scenario_name;
          else
            scenarios_str = scenario_name;
          std::pair<std::string, int> data(scenario_name, i);
          scenario_map.insert(data);
        }
      }
    }

    HAL_LLSUD2_IF(m_debugEnable,
                  "scenario(%s) %s",
                  scenarios_str.c_str(),
                  TUNING_MAPPING_INFO(rMapping_Info).to_string().c_str());

    if (atms_sceanrio_recorder_enable) {
      char buffer[1024] = {};
      char buffer_sensor[1024] = {};

      auto converter = MappinginfoConverter::createInstance();
      size_t len = std::snprintf(
          buffer, sizeof(buffer),
          "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)] scenario(%s), %s",
          m_sensor_index, rMapping_Info.eFeature, rMapping_Info.eStage,
          Stage_str[rMapping_Info.eStage].c_str(),
          scenarios_str.c_str(),
          TUNING_MAPPING_INFO(rMapping_Info).to_string().c_str());

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer);
      }

      len = 0;
      len += snprintf(buffer_sensor + len, sizeof(buffer_sensor) - len,
                      "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][sensor] %s",
                      m_sensor_index, rMapping_Info.eFeature,
                      rMapping_Info.eStage,
                      Stage_str[rMapping_Info.eStage].c_str(), path.c_str());
      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_sensor);
      }
    }

    if (atms_sceanrio_recorder_enable &&
        rMapping_Info.eAction == EAction_Capture) {
      char buffer_iso_curr[1024] = {};
      char buffer_iso_upper[1024] = {};
      char buffer_iso_lower[1024] = {};
      char buffer_ct_curr[1024] = {};
      char buffer_ct_upper[1024] = {};
      char buffer_ct_lower[1024] = {};
      char buffer_lv_curr[1024] = {};
      char buffer_lv_upper[1024] = {};
      char buffer_lv_lower[1024] = {};
      char buffer_sensor[1024] = {};

      NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO&
        rMapping_Info_with_sys_info =
          (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info_with_sys_info
            : ctrl->base_imgsys->rMapping_Info_with_sys_info;

      DYNAMIC_KEY_GROUP& group_idx =
        ctrl->all_result[
          IDXCACHE_VALTYPE_CURRENT]->group_idx[0];

      auto converter = MappinginfoConverter::createInstance();
      size_t len = std::snprintf(
          buffer_iso_curr, sizeof(buffer_iso_curr),
          "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][Current]"
          "Tonegain(%d), DR(%d), Tripod(%d), FaceDetection(%d),"
          " Zoom(%d), Ratio(%d), ISO(%d)\n",
          m_sensor_index, rMapping_Info.eFeature, rMapping_Info.eStage,
          Stage_str[rMapping_Info.eStage].c_str(),
          rMapping_Info_with_sys_info.u4ToneGain,
          rMapping_Info_with_sys_info.i4DynamicRange,
#ifdef NVRAM_ISP_REGS_TRIPOD_GROUP_NUM
          rMapping_Info_with_sys_info.mapping_info.eTripod[0],
#else
          rMapping_Info_with_sys_info.mapping_info.eTripod,
#endif
#ifdef NVRAM_ISP_REGS_FACEDETECTION_GROUP_NUM
          rMapping_Info_with_sys_info.mapping_info.eFaceDetection[0],
#else
          rMapping_Info_with_sys_info.mapping_info.eFaceDetection,
#endif
          rMapping_Info_with_sys_info.i4ZoomRatio_x100,
          100,
          rMapping_Info_with_sys_info.i4Iso);

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_iso_curr);
      }

      len = std::snprintf(
          buffer_iso_upper, sizeof(buffer_iso_upper),
          "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][Upper]"
          "Tonegain(%d), DR(%d), Tripod(%d), FaceDetection(%d),"
          " Zoom(%d), Ratio(%d), ISO(%d)\n",
          m_sensor_index, rMapping_Info.eFeature, rMapping_Info.eStage,
          Stage_str[rMapping_Info.eStage].c_str(),
          static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_ToneGain, group_idx.tonegainGroup,
                      ctrl->base->int_sys_info.idx_tonegain_u)),
          static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_DR, group_idx.drGroup,
                      ctrl->base->int_sys_info.idx_dr_u)),
#ifdef NVRAM_ISP_REGS_TRIPOD_GROUP_NUM
          rMapping_Info_with_sys_info.mapping_info.eTripod[0],
#else
          rMapping_Info_with_sys_info.mapping_info.eTripod,
#endif
#ifdef NVRAM_ISP_REGS_FACEDETECTION_GROUP_NUM
          rMapping_Info_with_sys_info.mapping_info.eFaceDetection[0],
#else
          rMapping_Info_with_sys_info.mapping_info.eFaceDetection,
#endif
          static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_Zoom, group_idx.zoomGroup,
                      ctrl->base->int_sys_info.idx_zoom_u)),
          100,
          static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_ISO, group_idx.isoGroup,
                      ctrl->base->int_sys_info.idx_iso_u)));

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_iso_upper);
      }

      len = std::snprintf(
          buffer_iso_lower, sizeof(buffer_iso_lower),
          "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][Lower]"
          "Tonegain(%d), DR(%d), Tripod(%d), FaceDetection(%d),"
          " Zoom(%d), Ratio(%d), ISO(%d)",
          m_sensor_index, rMapping_Info.eFeature, rMapping_Info.eStage,
          Stage_str[rMapping_Info.eStage].c_str(),
          static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_ToneGain, group_idx.tonegainGroup,
                      ctrl->base->int_sys_info.idx_tonegain_l)),
           static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_DR, group_idx.drGroup,
                      ctrl->base->int_sys_info.idx_dr_l)),
#ifdef NVRAM_ISP_REGS_TRIPOD_GROUP_NUM
          rMapping_Info_with_sys_info.mapping_info.eTripod[0],
#else
          rMapping_Info_with_sys_info.mapping_info.eTripod,
#endif
#ifdef NVRAM_ISP_REGS_FACEDETECTION_GROUP_NUM
          rMapping_Info_with_sys_info.mapping_info.eFaceDetection[0],
#else
          rMapping_Info_with_sys_info.mapping_info.eFaceDetection,
#endif
          static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_Zoom, group_idx.zoomGroup,
                      ctrl->base->int_sys_info.idx_zoom_l)),
          100,
          static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_ISO, group_idx.isoGroup,
                      ctrl->base->int_sys_info.idx_iso_l)));

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_iso_lower);
      }

      len = std::snprintf(
          buffer_ct_curr, sizeof(buffer_ct_curr),
          "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][Current]"
          "CT(%d)\n",
          m_sensor_index, rMapping_Info.eFeature, rMapping_Info.eStage,
          Stage_str[rMapping_Info.eStage].c_str(),
          rMapping_Info_with_sys_info.cct);

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_ct_curr);
      }

      len = std::snprintf(
          buffer_ct_upper, sizeof(buffer_ct_upper),
          "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][Upper]"
          "CT_00(%d)\n",
          m_sensor_index, rMapping_Info.eFeature, rMapping_Info.eStage,
          Stage_str[rMapping_Info.eStage].c_str(),
          static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_CT, group_idx.ctGroup,
                        ctrl->base->int_sys_info.idx_ct_u)));

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_ct_upper);
      }

      len = std::snprintf(
          buffer_ct_lower, sizeof(buffer_ct_lower),
          "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][Lower]"
          "CT_00(%d)\n",
          m_sensor_index, rMapping_Info.eFeature, rMapping_Info.eStage,
          Stage_str[rMapping_Info.eStage].c_str(),
          static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_CT, group_idx.ctGroup,
                        ctrl->base->int_sys_info.idx_ct_l)));

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_ct_lower);
      }

      len = std::snprintf(
          buffer_lv_curr, sizeof(buffer_lv_curr),
          "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][Current]"
          "LV(%d)\n",
          m_sensor_index, rMapping_Info.eFeature, rMapping_Info.eStage,
          Stage_str[rMapping_Info.eStage].c_str(),
          rMapping_Info_with_sys_info.i4RealLightValue_x10);

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_lv_curr);
      }

      len = std::snprintf(
          buffer_lv_upper, sizeof(buffer_lv_upper),
          "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][Upper] "
          "LV_00(%d)\n",
          m_sensor_index, rMapping_Info.eFeature, rMapping_Info.eStage,
          Stage_str[rMapping_Info.eStage].c_str(),
          static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_LV, group_idx.lvGroup,
                        ctrl->base->int_sys_info.idx_lv_u)));

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_lv_upper);
      }

      len = std::snprintf(
          buffer_lv_lower, sizeof(buffer_lv_lower),
          "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][Lower]"
          "LV_00(%d)\n",
          m_sensor_index, rMapping_Info.eFeature, rMapping_Info.eStage,
          Stage_str[rMapping_Info.eStage].c_str(),
          static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_LV, group_idx.lvGroup,
                        ctrl->base->int_sys_info.idx_lv_l)));

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_lv_lower);
      }

      len = snprintf(buffer_sensor, sizeof(buffer_sensor),
                      "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][sensor] %s",
                      m_sensor_index, rMapping_Info.eFeature,
                      rMapping_Info.eStage,
                      Stage_str[rMapping_Info.eStage].c_str(), path.c_str());
      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        _sr_para.decision_param.isCapture =
            (rMapping_Info.eAction == EAction_Capture);
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_sensor);
      }
    }

    if (scenario_map.size()) {
      for (auto& it : scenario_map) {
        const std::shared_ptr<AllModuleQueryResult>& allresult =
          ctrl->all_result[it.second];
        if (atms_sceanrio_recorder_enable) {
          auto converter = MappinginfoConverter::createInstance();
          int module_per_line = 15;
          int line_num = (EModuleDB_NUM / module_per_line) + 1;

          for (int line = 0; line < line_num; line++) {
            size_t len = 0;
            char buffer_index[1024] = {};

            len += snprintf(
              buffer_index + len, sizeof(buffer_index) - len,
              "[ATMS][SenIdx:%lu][Feature:%d][Stage:%d(%s)][Index] (%s)",
              m_sensor_index, rMapping_Info.eFeature,
              rMapping_Info.eStage,
              Stage_str[rMapping_Info.eStage].c_str(),
              allresult->scenario_name);

            int module = line * module_per_line;
            for (int i = 0; i < module_per_line; i++) {
              int module = line * module_per_line + i;
              if (module < EModuleDB_NUM) {
                len += snprintf(buffer_index + len, sizeof(buffer_index) - len,
                                " %s:(%d)",
                                converter->factorToStringModule(module),
                                allresult->idxBase[module]);
              }
            }

            if (len > 0) {
              auto _sr_para = ctrl->base->sr_para;
              _sr_para.decision_param.decisionType =
                  NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
              _sr_para.decision_param.isCapture =
                  (rMapping_Info.eAction == EAction_Capture);
              NSCam::TuningUtils::scenariorecorder::
                IScenarioRecorder::getInstance()
                  ->submitDecisionRecord(
                    _sr_para.pHalMeta, _sr_para.decision_param,
                    buffer_index);
            }
          }
        }
      }
    }

    if (atms_sceanrio_recorder_enable) {
      std::lock_guard<std::mutex> lock(m_srLock);

      size_t len = 0;

      if (rMapping_Info.eAction == EAction_Capture) {
        for (int log = 0; log < m_tuning_capture_history.size(); log++) {
          char buffer_feature[1024] = {};
          len = snprintf(buffer_feature, sizeof(buffer_feature),
                         "%s", m_tuning_capture_history[log].c_str());
          if (len > 0) {
            auto _sr_para = ctrl->base->sr_para;
            _sr_para.decision_param.decisionType =
              NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
            _sr_para.decision_param.isCapture =
              (rMapping_Info.eAction == EAction_Capture);
            NSCam::TuningUtils::scenariorecorder::
              IScenarioRecorder::getInstance()
                ->submitDecisionRecord(
                  _sr_para.pHalMeta, _sr_para.decision_param,
                  buffer_feature);
          }
        }
        m_tuning_capture_history.clear();
      } else {
        for (int log = 0; log < m_tuning_preview_history.size(); log++) {
          char buffer_feature[1024] = {};
          len = snprintf(buffer_feature, sizeof(buffer_feature),
                         "%s", m_tuning_preview_history[log].c_str());
          if (len > 0) {
            auto _sr_para = ctrl->base->sr_para;
            _sr_para.decision_param.decisionType =
              NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
            _sr_para.decision_param.isCapture =
              (rMapping_Info.eAction == EAction_Capture);
            NSCam::TuningUtils::scenariorecorder::
              IScenarioRecorder::getInstance()
                ->submitDecisionRecord(
                  _sr_para.pHalMeta, _sr_para.decision_param,
                  buffer_feature);
          }
        }
        m_tuning_preview_history.clear();
      }
    }
  }
}

void TuningDataProvider::queryTuningIdxAllModuleCamSys(
    uint32_t /* module_index_count */,
    IspBlockControl* ctrl,
    const NSIspTuning::IDXCACHE_STAGE& stage) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl->base->rMapping_Info_with_sys_info.mapping_info
          : ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info;
  std::shared_ptr<AllModuleQueryResult>& allresult =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT];
  m_idxmgr.queryAllModuleIdxFromDB(rMapping_Info, allresult);

  if (m_debugScenarioEnable) {
    std::lock_guard<std::mutex> lock(g_watermark_lock[m_sensor_index]);
    std::string version_info = "";
    std::string db_scenario =
      db_vesion_str +
      "STREAM " + m_scenario_preview_history[m_sensor_index] + "," +
      m_scenario_key_history[m_sensor_index] + "\0";
    HAL_LLSUD1("[%s] db_vesion_str(%s)",
               db_scenario.c_str(), db_vesion_str.c_str());
    if (!strncpy(ctrl->base->scenario,
      db_scenario.c_str(), sizeof(ctrl->base->scenario))) {
        HAL_LLSUD1("strncpy error!");
      }
    ctrl->base->scenario[sizeof(ctrl->base->scenario) - 1] = 0;
  }
  return;
}
void TuningDataProvider::queryTuningIdxAllModuleImgSys(
    uint32_t /* module_index_count */,
    IspBlockControl* ctrl,
    const NSIspTuning::IDXCACHE_STAGE& stage) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl->base->rMapping_Info_with_sys_info.mapping_info
          : ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info;
  std::shared_ptr<AllModuleQueryResult>& allresult =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT];
  m_idxmgr.queryAllModuleIdxFromDB(rMapping_Info, allresult);

  if (m_debugScenarioEnable)
    set_scenario_data(ctrl, stage);

  return;
}
void TuningDataProvider::get_ISP_index_db(IDXCACHE_VALTYPE eValType,
                                          NSIspTuning::IdxCache* idxmgr,
                                          IspBlockControl* ctrl,
                                          IDXCACHE_STAGE stage) {
  if (ctrl->all_result_status[eValType]) {
    return;
  }

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? *reinterpret_cast<NSIspTuning::CAM_IDX_QRY_COMB_ISP7*>(
                &(ctrl->base->rMapping_Info_with_sys_info.mapping_info))
          : *reinterpret_cast<NSIspTuning::CAM_IDX_QRY_COMB_ISP7*>(
                &(ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info));

  get_index_with_int_info(eValType,
    idxmgr, ctrl->all_result[eValType],
    qry, ctrl->base->int_sys_info);

  ctrl->all_result_status[eValType] = true;
  return;
}

void TuningDataProvider::get_index_with_int_info(IDXCACHE_VALTYPE eValType,
                        NSIspTuning::IdxCache* idxmgr,
                        std::shared_ptr<AllModuleQueryResult>& allresult,
                        const CAM_IDX_QRY_COMB_ISP7& qry,
                        const interpolation_sys_info& info) {
  CAM_IDX_QRY_COMB_ISP7 _qry = qry;

  switch (eValType) {
    case IDXCACHE_VALTYPE_UPPERISO: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERLV: {
      ::memcpy(&(_qry.eLV), &(info.idx_lv_u),
               sizeof(NSIspTuning::ELV_T) * NVRAM_ISP_REGS_LV_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERLV: {
      ::memcpy(&(_qry.eLV), &(info.idx_lv_l),
               sizeof(NSIspTuning::ELV_T) * NVRAM_ISP_REGS_LV_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERLV_LOWERCT: {
      ::memcpy(&(_qry.eLV), &(info.idx_lv_l),
               sizeof(NSIspTuning::ELV_T) * NVRAM_ISP_REGS_LV_GROUP_NUM);
      ::memcpy(&(_qry.eCT), &(info.idx_ct_l),
               sizeof(NSIspTuning::ECT_T) * NVRAM_ISP_REGS_CT_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERLV_UPPERCT: {
      ::memcpy(&(_qry.eLV), &(info.idx_lv_l),
               sizeof(NSIspTuning::ELV_T) * NVRAM_ISP_REGS_LV_GROUP_NUM);
      ::memcpy(&(_qry.eCT), &(info.idx_ct_u),
               sizeof(NSIspTuning::ECT_T) * NVRAM_ISP_REGS_CT_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERLV_LOWERCT: {
      ::memcpy(&(_qry.eLV), &(info.idx_lv_u),
               sizeof(NSIspTuning::ELV_T) * NVRAM_ISP_REGS_LV_GROUP_NUM);
      ::memcpy(&(_qry.eCT), &(info.idx_ct_l),
               sizeof(NSIspTuning::ECT_T) * NVRAM_ISP_REGS_CT_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERLV_UPPERCT: {
      ::memcpy(&(_qry.eLV), &(info.idx_lv_u),
               sizeof(NSIspTuning::ELV_T) * NVRAM_ISP_REGS_LV_GROUP_NUM);
      ::memcpy(&(_qry.eCT), &(info.idx_ct_u),
               sizeof(NSIspTuning::ECT_T) * NVRAM_ISP_REGS_CT_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_l),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_u),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_l),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_u),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_LOWERRATIO: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eRatio), &(info.idx_ratio_l),
               sizeof(NSIspTuning::ERatio_T) * NVRAM_ISP_REGS_RATIO_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_UPPERRATIO: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eRatio), &(info.idx_ratio_u),
               sizeof(NSIspTuning::ERatio_T) * NVRAM_ISP_REGS_RATIO_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_LOWERRATIO: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eRatio), &(info.idx_ratio_l),
               sizeof(NSIspTuning::ERatio_T) * NVRAM_ISP_REGS_RATIO_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_UPPERRATIO: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eRatio), &(info.idx_ratio_u),
               sizeof(NSIspTuning::ERatio_T) * NVRAM_ISP_REGS_RATIO_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM_UPPERTONEGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_u),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eToneGain), &(info.idx_tonegain_u),
               sizeof(NSIspTuning::EToneGain_T) *
               NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM_LOWERTONEGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_u),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eToneGain), &(info.idx_tonegain_l),
               sizeof(NSIspTuning::EToneGain_T) *
               NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM_UPPERTONEGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_l),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eToneGain), &(info.idx_tonegain_u),
               sizeof(NSIspTuning::EToneGain_T) *
               NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM_LOWERTONEGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_l),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eToneGain), &(info.idx_tonegain_l),
               sizeof(NSIspTuning::EToneGain_T) *
               NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM_UPPERTONEGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_u),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eToneGain), &(info.idx_tonegain_u),
               sizeof(NSIspTuning::EToneGain_T) *
               NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM_LOWERTONEGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_u),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eToneGain), &(info.idx_tonegain_l),
               sizeof(NSIspTuning::EToneGain_T) *
               NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM_UPPERTONEGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_l),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eToneGain), &(info.idx_tonegain_u),
               sizeof(NSIspTuning::EToneGain_T) *
               NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM_LOWERTONEGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_l),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eToneGain), &(info.idx_tonegain_l),
               sizeof(NSIspTuning::EToneGain_T) *
               NVRAM_ISP_REGS_TONEGAIN_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM_UPPERDRCGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_u),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eDR), &(info.idx_dr_u),
               sizeof(NSIspTuning::EDR_T) * NVRAM_ISP_REGS_DR_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM_LOWERDRCGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_u),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eDR), &(info.idx_dr_l),
               sizeof(NSIspTuning::EDR_T) * NVRAM_ISP_REGS_DR_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM_UPPERDRCGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_l),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eDR), &(info.idx_dr_u),
               sizeof(NSIspTuning::EDR_T) * NVRAM_ISP_REGS_DR_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM_LOWERDRCGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_l),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eDR), &(info.idx_dr_l),
               sizeof(NSIspTuning::EDR_T) * NVRAM_ISP_REGS_DR_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM_UPPERDRCGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_u),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eDR), &(info.idx_dr_u),
               sizeof(NSIspTuning::EDR_T) * NVRAM_ISP_REGS_DR_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM_LOWERDRCGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_u),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eDR), &(info.idx_dr_l),
               sizeof(NSIspTuning::EDR_T) * NVRAM_ISP_REGS_DR_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM_UPPERDRCGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_l),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eDR), &(info.idx_dr_u),
               sizeof(NSIspTuning::EDR_T) * NVRAM_ISP_REGS_DR_GROUP_NUM);
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM_LOWERDRCGAIN: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      ::memcpy(&(_qry.eZoom), &(info.idx_zoom_l),
               sizeof(NSIspTuning::EZoom_T) * NVRAM_ISP_REGS_ZOOM_GROUP_NUM);
      ::memcpy(&(_qry.eDR), &(info.idx_dr_l),
               sizeof(NSIspTuning::EDR_T) * NVRAM_ISP_REGS_DR_GROUP_NUM);
      break;
    }
    default:
      break;
  }

  idxmgr->queryAllModuleIdxFromDB(_qry, allresult, eValType);

  return;
}



template <EModuleDB_T Module>
inline static void* getTuning_single_db(IDXCACHE_VALTYPE eValType,
                  NSIspTuning::IdxCache* idxmgr,
                  TuningDataProvider* dataprovider,
                  std::shared_ptr<AllModuleQueryResult>& allresult,
                  const CAM_IDX_QRY_COMB_ISP7& qry,
                  const interpolation_sys_info& info,
                  int param_size) {
  void* ptr = nullptr;
  dataprovider->get_index_with_int_info(
                                 eValType, idxmgr,
                                 allresult,
                                 qry, info);

  dataprovider->get_module_tuning(Module,
                                  allresult,
                                  &ptr, param_size);
  return ptr;
}

template <EModuleDB_T Module>
inline static std::tuple<void*, void*, void*, void*> getTuning_IsoZoom_db(
  NSIspTuning::IdxCache* idxmgr,
  TuningDataProvider* dataprovider,
  std::shared_ptr<AllModuleQueryResult>& allresult,
  const CAM_IDX_QRY_COMB_ISP7& qry,
  const interpolation_sys_info& info,
  int param_size) {
  void* ll = nullptr;
  void* uu = nullptr;
  void* lu = nullptr;
  void* ul = nullptr;

  ll = getTuning_single_db<Module>(IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM,
                           idxmgr, dataprovider, allresult, qry, info,
                           param_size);

  uu = getTuning_single_db<Module>(IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM,
                           idxmgr, dataprovider, allresult, qry, info,
                           param_size);

  lu = getTuning_single_db<Module>(IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM,
                           idxmgr, dataprovider, allresult, qry, info,
                           param_size);

  ul = getTuning_single_db<Module>(IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM,
                           idxmgr, dataprovider, allresult, qry, info,
                           param_size);

  return std::make_tuple(ll, uu, lu, ul);
}

inline static void* getTuning_single_db(IDXCACHE_VALTYPE eValType,
                  NSIspTuning::IdxCache* idxmgr,
                  TuningDataProvider* dataprovider,
                  const CAM_IDX_QRY_COMB_ISP7& /* qry */,
                  const interpolation_sys_info& /* info */,
                  int param_size,
                  EModuleDB_T module,
                  IspBlockControl* ctrl,
                  IDXCACHE_STAGE stage) {
  void* ptr = nullptr;
  dataprovider->get_ISP_index_db(eValType, idxmgr,
                                 ctrl, stage);

  dataprovider->get_module_tuning(module,
                                  ctrl->all_result[eValType],
                                  &ptr, param_size);
  return ptr;
}

void TuningDataProvider::getTuning_IsoZoom_interpolation(
    const tuning_provider_params& params,
    IspBlockControl* ctrl,
    IDXCACHE_STAGE stage,
    void* p_out) {

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  const interpolation_sys_info info = ctrl->base->int_sys_info;
  const bool b_calculation = isInterpolation<IspGroupType_Util>();
  // no need to interpolation
  if (b_calculation) {
    void* tuningLL = nullptr;
    void* tuningUL = nullptr;
    void* tuningUU = nullptr;
    void* tuningLU = nullptr;

    tuningLL = getTuning_single_db(IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningUU = getTuning_single_db(IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningLU = getTuning_single_db(IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningUL = getTuning_single_db(IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
      return;
    }

    DYNAMIC_KEY_GROUP& group_idx =
        ctrl->all_result[
        IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM]->group_idx[params.db_module];

    ISO_Zoom_interpInfo_T interpInfo = {
      .u4RealISO = ctrl->base->isp_iso_info[params.iso_type].isp_iso_value,
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4UpperISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_ISO, group_idx.isoGroup,
                        ctrl->base->int_sys_info.idx_iso_u)),
      .u4LowerISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_ISO, group_idx.isoGroup,
                        ctrl->base->int_sys_info.idx_iso_l)),
      .u4UpperZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_Zoom, group_idx.zoomGroup,
                        ctrl->base->int_sys_info.idx_zoom_u)),
      .u4LowerZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_Zoom, group_idx.zoomGroup,
                        ctrl->base->int_sys_info.idx_zoom_l)),
      .Upper_Iso_Lower_zoom = tuningUL,
      .Lower_Iso_Lower_zoom = tuningLL,
      .Upper_Iso_Upper_zoom = tuningUU,
      .Lower_Iso_Upper_zoom = tuningLU,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = false,
      .frameNum = ctrl->base->u8Id,
      .history = params.tuning_history,
      .is_p1 = (stage == IDXCACHE_STAGE_P1),
    };

    ISP_INTERPOLATION(params.db_module, &interpInfo, p_out);
    return;

  } else {
    void* tuningUU = getTuning_single_db(IDXCACHE_VALTYPE_CURRENT,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    if (tuningUU) {
      memcpy(reinterpret_cast<void*>(p_out), tuningUU, params.data_size);
    }
    return;
  }
}

void TuningDataProvider::getTuning_IsoZoomToneGain_interpolation(
    const tuning_provider_params& params,
    IspBlockControl* ctrl,
    IDXCACHE_STAGE stage,
    void* p_out) {

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  const interpolation_sys_info info = ctrl->base->int_sys_info;
  const bool b_calculation = isInterpolation<IspGroupType_Util>();
  // no need to interpolation
  if (b_calculation) {
    void* tuningLLL = nullptr;
    void* tuningLLU = nullptr;
    void* tuningUUL = nullptr;
    void* tuningUUU = nullptr;
    void* tuningLUL = nullptr;
    void* tuningLUU = nullptr;
    void* tuningULL = nullptr;
    void* tuningULU = nullptr;

    tuningLLL = getTuning_single_db(
      IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM_LOWERTONEGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningLLU = getTuning_single_db(
      IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM_UPPERTONEGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningUUL = getTuning_single_db(
      IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM_LOWERTONEGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningUUU = getTuning_single_db(
      IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM_UPPERTONEGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningLUL = getTuning_single_db(
      IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM_LOWERTONEGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningLUU = getTuning_single_db(
      IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM_UPPERTONEGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningULL = getTuning_single_db(
      IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM_LOWERTONEGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningULU = getTuning_single_db(
      IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM_LOWERTONEGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    if (!tuningLLL || !tuningLLU || !tuningULL || !tuningULU ||
        !tuningUUL || !tuningUUU || !tuningLUL || !tuningLUU) {
      return;
    }

    DYNAMIC_KEY_GROUP& group_idx =
      ctrl->all_result[
        IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM_UPPERTONEGAIN]->
          group_idx[params.db_module];

    ISO_Zoom_Gain_interpInfo_T interpInfo = {
      .u4RealISO = ctrl->base->isp_iso_info[params.iso_type].isp_iso_value,
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4RealGain = static_cast<uint32_t>(
                        ctrl->base->rMapping_Info_with_sys_info.u4ToneGain),
      .u4UpperISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_ISO, group_idx.isoGroup,
                        ctrl->base->int_sys_info.idx_iso_u)),
      .u4LowerISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_ISO, group_idx.isoGroup,
                        ctrl->base->int_sys_info.idx_iso_l)),
      .u4UpperZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_Zoom, group_idx.zoomGroup,
                        ctrl->base->int_sys_info.idx_zoom_u)),
      .u4LowerZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_Zoom, group_idx.zoomGroup,
                        ctrl->base->int_sys_info.idx_zoom_l)),
      .u4UpperGain = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_ToneGain, group_idx.tonegainGroup,
                        ctrl->base->int_sys_info.idx_tonegain_u)),
      .u4LowerGain = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_ToneGain, group_idx.tonegainGroup,
                        ctrl->base->int_sys_info.idx_tonegain_l)),
      .Upper_Iso_Lower_zoom_Lower_gain = tuningULL,
      .Lower_Iso_Lower_zoom_Lower_gain = tuningLLL,
      .Upper_Iso_Upper_zoom_Lower_gain = tuningUUL,
      .Lower_Iso_Upper_zoom_Lower_gain = tuningLUL,
      .Upper_Iso_Lower_zoom_Upper_gain = tuningULU,
      .Lower_Iso_Lower_zoom_Upper_gain = tuningLLU,
      .Upper_Iso_Upper_zoom_Upper_gain = tuningUUU,
      .Lower_Iso_Upper_zoom_Upper_gain = tuningLUU,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = true,
      .frameNum = ctrl->base->u8Id,
      .history = params.tuning_history,
      .is_p1 = (stage == IDXCACHE_STAGE_P1),
    };

    ISP_INTERPOLATION(params.db_module, &interpInfo, p_out, true);
    return;

  } else {
    void* tuningUU = getTuning_single_db(IDXCACHE_VALTYPE_CURRENT,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    if (tuningUU) {
      memcpy(reinterpret_cast<void*>(p_out), tuningUU, params.data_size);
    }
    return;
  }
}

void TuningDataProvider::getTuning_IsoZoomDRCGain_interpolation(
    const tuning_provider_params& params,
    IspBlockControl* ctrl,
    IDXCACHE_STAGE stage,
    void* p_out) {

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  const interpolation_sys_info info = ctrl->base->int_sys_info;
  const bool b_calculation = isInterpolation<IspGroupType_Util>();
  // no need to interpolation
  if (b_calculation) {
    void* tuningLLL = nullptr;
    void* tuningLLU = nullptr;
    void* tuningUUL = nullptr;
    void* tuningUUU = nullptr;
    void* tuningLUL = nullptr;
    void* tuningLUU = nullptr;
    void* tuningULL = nullptr;
    void* tuningULU = nullptr;

    tuningLLL = getTuning_single_db(
      IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM_LOWERDRCGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningLLU = getTuning_single_db(
      IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM_UPPERDRCGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningUUL = getTuning_single_db(
      IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM_LOWERDRCGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningUUU = getTuning_single_db(
      IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM_UPPERDRCGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningLUL = getTuning_single_db(
      IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM_LOWERDRCGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningLUU = getTuning_single_db(
      IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM_UPPERDRCGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningULL = getTuning_single_db(
      IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM_LOWERDRCGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningULU = getTuning_single_db(
      IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM_LOWERDRCGAIN,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    if (!tuningLLL || !tuningLLU || !tuningULL || !tuningULU ||
        !tuningUUL || !tuningUUU || !tuningLUL || !tuningLUU) {
      return;
    }

    DYNAMIC_KEY_GROUP& group_idx =
      ctrl->all_result[
        IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM_UPPERDRCGAIN]->
          group_idx[params.db_module];

    ISO_Zoom_Gain_interpInfo_T interpInfo = {
      .u4RealISO = ctrl->base->isp_iso_info[params.iso_type].isp_iso_value,
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4RealGain = static_cast<uint32_t>(
                        ctrl->base->
                          rMapping_Info_with_sys_info.i4DynamicRange),
      .u4UpperISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_ISO, group_idx.isoGroup,
                        ctrl->base->int_sys_info.idx_iso_u)),
      .u4LowerISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_ISO, group_idx.isoGroup,
                        ctrl->base->int_sys_info.idx_iso_l)),
      .u4UpperZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_Zoom, group_idx.zoomGroup,
                        ctrl->base->int_sys_info.idx_zoom_u)),
      .u4LowerZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_Zoom, group_idx.zoomGroup,
                        ctrl->base->int_sys_info.idx_zoom_l)),
      .u4UpperGain = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_DR, group_idx.drGroup,
                        ctrl->base->int_sys_info.idx_dr_u)),
      .u4LowerGain = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_DR, group_idx.drGroup,
                        ctrl->base->int_sys_info.idx_dr_l)),
      .Upper_Iso_Lower_zoom_Lower_gain = tuningULL,
      .Lower_Iso_Lower_zoom_Lower_gain = tuningLLL,
      .Upper_Iso_Upper_zoom_Lower_gain = tuningUUL,
      .Lower_Iso_Upper_zoom_Lower_gain = tuningLUL,
      .Upper_Iso_Lower_zoom_Upper_gain = tuningULU,
      .Lower_Iso_Lower_zoom_Upper_gain = tuningLLU,
      .Upper_Iso_Upper_zoom_Upper_gain = tuningUUU,
      .Lower_Iso_Upper_zoom_Upper_gain = tuningLUU,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = true,
      .frameNum = ctrl->base->u8Id,
      .history = params.tuning_history,
      .is_p1 = (stage == IDXCACHE_STAGE_P1),
    };

    ISP_INTERPOLATION(params.db_module, &interpInfo, p_out, true);
    return;

  } else {
    void* tuningUU = getTuning_single_db(IDXCACHE_VALTYPE_CURRENT,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    if (tuningUU) {
      memcpy(reinterpret_cast<void*>(p_out), tuningUU, params.data_size);
    }
    return;
  }
}

void TuningDataProvider::getTuning_lv_interpolation(
    const tuning_provider_params& params,
    IspBlockControl* ctrl,
    IDXCACHE_STAGE stage,
    void* p_out) {

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  interpolation_sys_info info = ctrl->base->int_sys_info;
  const bool b_calculation = isInterpolation<IspGroupType_Util>();
  // no need to interpolation


  if (b_calculation) {
    void* tuningLL = nullptr;
    void* tuningUU = nullptr;

    tuningLL = getTuning_single_db(IDXCACHE_VALTYPE_LOWERLV,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningUU = getTuning_single_db(IDXCACHE_VALTYPE_UPPERLV,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    if (!tuningLL || !tuningUU) {
      return;
    }

    DYNAMIC_KEY_GROUP& group_idx =
        ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV]->group_idx[params.db_module];

    ISO_Zoom_LV_interpInfo_T interpInfo = {
      .u4RealISO = ctrl->base->ae_info.isp_data.i4RealLightValue_x10,
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4UpperISO = m_all_interval.get_env_value(
                        EDim_LV, group_idx.lvGroup,
                        ctrl->base->int_sys_info.idx_lv_u),
      .u4LowerISO = m_all_interval.get_env_value(
                        EDim_LV, group_idx.lvGroup,
                        ctrl->base->int_sys_info.idx_lv_l),
      .u4UpperZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_Zoom, group_idx.zoomGroup,
                        ctrl->base->int_sys_info.idx_zoom_u)),
      .u4LowerZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_Zoom, group_idx.zoomGroup,
                        ctrl->base->int_sys_info.idx_zoom_l)),
      .Upper_Iso_Lower_zoom = tuningUU,
      .Lower_Iso_Lower_zoom = tuningLL,
      .Upper_Iso_Upper_zoom = tuningUU,
      .Lower_Iso_Upper_zoom = tuningLL,
      .isLvInterp = true,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = true,
      .frameNum = ctrl->base->u8Id,
      .history = params.tuning_history,
      .is_p1 = (stage == IDXCACHE_STAGE_P1),
    };

    ISP_INTERPOLATION(params.db_module, &interpInfo, p_out);
    return;

  } else {
    void* tuningUU = getTuning_single_db(IDXCACHE_VALTYPE_CURRENT,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    if (tuningUU) {
      memcpy(reinterpret_cast<void*>(p_out), tuningUU, params.data_size);
    }
    return;
  }
}

void TuningDataProvider::getTuning_Iso_interpolation(
    const tuning_provider_params& params,
    IspBlockControl* ctrl,
    IDXCACHE_STAGE stage,
    void* p_out) {

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  interpolation_sys_info info = ctrl->base->int_sys_info;
  const bool b_calculation = isInterpolation<IspGroupType_Util>();
  // no need to interpolation


  if (b_calculation) {
    void* tuningLL = nullptr;
    void* tuningUU = nullptr;

    tuningLL = getTuning_single_db(IDXCACHE_VALTYPE_LOWERISO,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    tuningUU = getTuning_single_db(IDXCACHE_VALTYPE_UPPERISO,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    if (!tuningLL || !tuningUU) {
      return;
    }

    DYNAMIC_KEY_GROUP& group_idx =
        ctrl->all_result[IDXCACHE_VALTYPE_UPPERISO]
            ->group_idx[params.db_module];

    ISO_Zoom_LV_interpInfo_T interpInfo = {
      .u4RealISO = static_cast<int32_t>(
        ctrl->base->isp_iso_info[params.iso_type].isp_iso_value),
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4UpperISO = m_all_interval.get_env_value(
                        EDim_ISO, group_idx.isoGroup,
                        ctrl->base->int_sys_info.idx_iso_u),
      .u4LowerISO = m_all_interval.get_env_value(
                        EDim_ISO, group_idx.isoGroup,
                        ctrl->base->int_sys_info.idx_iso_l),
      .u4UpperZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_Zoom, group_idx.zoomGroup,
                        ctrl->base->int_sys_info.idx_zoom_u)),
      .u4LowerZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                        EDim_Zoom, group_idx.zoomGroup,
                        ctrl->base->int_sys_info.idx_zoom_l)),
      .Upper_Iso_Lower_zoom = tuningUU,
      .Lower_Iso_Lower_zoom = tuningLL,
      .Upper_Iso_Upper_zoom = tuningUU,
      .Lower_Iso_Upper_zoom = tuningLL,
      .isLvInterp = false,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = true,
      .frameNum = ctrl->base->u8Id,
      .history = params.tuning_history,
      .is_p1 = (stage == IDXCACHE_STAGE_P1),
    };

    ISP_INTERPOLATION(params.db_module, &interpInfo, p_out);
    return;

  } else {
    void* tuningUU = getTuning_single_db(IDXCACHE_VALTYPE_CURRENT,
      &m_idxmgr, this, qry, info,
      params.data_size, params.db_module, ctrl, stage);

    if (tuningUU) {
      memcpy(reinterpret_cast<void*>(p_out), tuningUU, params.data_size);
    }
    return;
  }
}

/*
void TuningDataProvider::getTuning_Iso(
  AllModuleQueryResult& allresult,
  CAM_IDX_QRY_COMB_ISP7& qry,
  interpolation_sys_info& info,
  void* p_out
  int param_size);

void TuningDataProvider::getTuning_ct(
  AllModuleQueryResult& allresult,
  CAM_IDX_QRY_COMB_ISP7& qry,
  interpolation_sys_info& info,
  void* p_out
  int param_size);

void TuningDataProvider::getTuning_lv(
  AllModuleQueryResult& allresult,
  CAM_IDX_QRY_COMB_ISP7& qry,
  interpolation_sys_info& info,
  void* p_out
  int param_size);

void TuningDataProvider::getTuning_lv_ct(
  AllModuleQueryResult& allresult,
  CAM_IDX_QRY_COMB_ISP7& qry,
  interpolation_sys_info& info,
  void* p_out
  int param_size);
*/
void TuningDataProvider::getTuning_current(
    const tuning_provider_params& params,
    IspBlockControl* ctrl,
    IDXCACHE_STAGE stage,
    void* p_out) {

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  interpolation_sys_info info = ctrl->base->int_sys_info;
  const bool b_calculation = isInterpolation<IspGroupType_Util>();

  void* tuningUU = getTuning_single_db(IDXCACHE_VALTYPE_CURRENT,
    &m_idxmgr, this, qry, info,
    params.data_size, params.db_module, ctrl, stage);

  if (tuningUU) {
    memcpy(reinterpret_cast<void*>(p_out), tuningUU, params.data_size);
  }
}


void TuningDataProvider::get_tuning_data(
  const tuning_provider_params& params,
  IspBlockControl* ctrl,
  IDXCACHE_STAGE stage,
  void* p_out) {
  if (m_debugEnable & DATA_PROVIDER_LOG_MODULE_INDEX) {
    auto converter = MappinginfoConverter::createInstance();
    HAL_LLSUD1("get module(%d)(%s) tuning with interp_type(%d)",
               params.db_module,
               converter->factorToStringModule(params.db_module),
               params.int_type);
  }
  switch (params.int_type) {
    case INTERPOLATION_TYPE_ISO_ZOOM:
      getTuning_IsoZoom_interpolation(params, ctrl, stage, p_out);
      break;
    case INTERPOLATION_TYPE_ISO:
      getTuning_Iso_interpolation(params, ctrl, stage, p_out);
      break;
    case INTERPOLATION_TYPE_LV:
      getTuning_lv_interpolation(params, ctrl, stage, p_out);
      break;
    case INTERPOLATION_TYPE_ISO_ZOOM_TONEGAIN:
      getTuning_IsoZoomToneGain_interpolation(
        params, ctrl, stage, p_out);
      break;
    case INTERPOLATION_TYPE_ISO_ZOOM_DRCGAIN:
      getTuning_IsoZoomDRCGain_interpolation(
        params, ctrl, stage, p_out);
      break;
    case INTERPOLATION_TYPE_CT:
    case INTERPOLATION_TYPE_LV_CT:
    case INTERPOLATION_TYPE_CURRENT:
    default:
      getTuning_current(params, ctrl, stage, p_out);
      break;
  }
}
//
// IspGroupType_AKS
//
template <>
int TuningDataProvider::readData<IspGroupType_AKS, IspGroupType_AKS::DBType>(
    IspGroupType_AKS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_AKS::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  AKS_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_AKS, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_AKS,
    .data_size = sizeof(IspGroupType_AKS::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_BPC
//
template <>
int TuningDataProvider::readData<IspGroupType_BPC, IspGroupType_BPC::DBType>(
    IspGroupType_BPC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_BPC::SubGroupId sgid,
    IspBlockControl* ctrl) {
  if (ctrl->base->hwhdr_info.i4fus_num < 2) {
    // non-VHDR
    tuning_provider_params params = {
      .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
      .db_module = EModuleDB_BPC_BPC,
      .data_size = sizeof(IspGroupType_BPC::DBType),
    };
    get_tuning_data(params, ctrl, stage, p_out);
  } else {
    // VHDR
    // for iso strategy info
    CAM_IDX_QRY_COMB_ISP7& _qry = getMappingInfoByStage(ctrl, stage);
    BPC_BPC_history* history = {};
    m_ParameterHistoryHandler->getHistoryByMappingInfo(
      _qry, EModuleDB_BPC_BPC, &history, ctrl->base->tripodOutput);

    uint32_t iso_type_idx = kAfterFUS;
    switch (sgid) {
      case IspGroupType_BPC::SubGroupId_R1:
        iso_type_idx = kBeforeFUS_R1;
        break;
      case IspGroupType_BPC::SubGroupId_R2:
        iso_type_idx = kBeforeFUS_R2;
        break;
      case IspGroupType_BPC::SubGroupId_R3:
        iso_type_idx = kBeforeFUS_R3;
        break;
      case IspGroupType_BPC::SubGroupId_T1:
      default:
        iso_type_idx = kAfterFUS;
        break;
    }

    interpolation_sys_info _int_sys_info = {};
    ::memcpy(&_int_sys_info, &(ctrl->base->int_sys_info),
             sizeof(_int_sys_info));
    // replace iso idx with the corresponding ISO
    ::memcpy(&(_int_sys_info.idx_iso_u[0]),
             &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_u[0]),
            sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
    ::memcpy(&(_int_sys_info.idx_iso_l[0]),
             &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_l[0]),
            sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);

    std::shared_ptr<AllModuleQueryResult> _allresult = nullptr;

    const auto tuningByIsoZoom = [&]() {
      switch (sgid) {
        case IspGroupType_BPC::SubGroupId_R1:
        case IspGroupType_BPC::SubGroupId_T1:
          return getTuning_IsoZoom_db<EModuleDB_BPC_BPC>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_BPC::DBType));
        case IspGroupType_BPC::SubGroupId_R2:
          return getTuning_IsoZoom_db<EModuleDB_BPC_BPC_R2>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_BPC::DBType));
        case IspGroupType_BPC::SubGroupId_R3:
          return getTuning_IsoZoom_db<EModuleDB_BPC_BPC_R3>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_BPC::DBType));
        default:
          break;
      }
      return std::make_tuple<void*, void*, void*, void*>(nullptr, nullptr,
                                                         nullptr, nullptr);
    }();

    const auto tuningLL = reinterpret_cast<IspGroupType_BPC::DBType*>(
        std::get<TupleIdx_LL>(tuningByIsoZoom));
    const auto tuningUU = reinterpret_cast<IspGroupType_BPC::DBType*>(
        std::get<TupleIdx_UU>(tuningByIsoZoom));
    const auto tuningLU = reinterpret_cast<IspGroupType_BPC::DBType*>(
        std::get<TupleIdx_LU>(tuningByIsoZoom));
    const auto tuningUL = reinterpret_cast<IspGroupType_BPC::DBType*>(
        std::get<TupleIdx_UL>(tuningByIsoZoom));
    if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
      HAL_LLSUE1("get BPC tuning Fail");
      return -EINVAL;
    }

    const bool b_calculation = isInterpolation<IspGroupType_BPC>();
    // no need to interpolation
    if (b_calculation == false) {
      *p_out = *tuningLL;
      return 0;
    }

    DYNAMIC_KEY_GROUP group_idx = [&]() {
      switch (sgid) {
        case IspGroupType_BPC::SubGroupId_R1:
        case IspGroupType_BPC::SubGroupId_T1:
          return _allresult->group_idx[EModuleDB_BPC_BPC];
        case IspGroupType_BPC::SubGroupId_R2:
          return _allresult->group_idx[EModuleDB_BPC_BPC_R2];
        case IspGroupType_BPC::SubGroupId_R3:
          return _allresult->group_idx[EModuleDB_BPC_BPC_R3];
        default:
          break;
      }
      return _allresult->group_idx[EModuleDB_BPC_BPC];
    }();

    IspGroupType_BPC::InterpInfoType interpInfo = {
      .u4RealISO = ctrl->base->isp_iso_info[iso_type_idx].isp_iso_value,
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4UpperISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_ISO, group_idx.isoGroup,
                          _int_sys_info.idx_iso_u)),
      .u4LowerISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_ISO, group_idx.isoGroup,
                          _int_sys_info.idx_iso_l)),
      .u4UpperZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_Zoom, group_idx.zoomGroup,
                          ctrl->base->int_sys_info.idx_zoom_u)),
      .u4LowerZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_Zoom, group_idx.zoomGroup,
                          ctrl->base->int_sys_info.idx_zoom_l)),
      .Upper_Iso_Lower_zoom = tuningUL,
      .Lower_Iso_Lower_zoom = tuningLL,
      .Upper_Iso_Upper_zoom = tuningUU,
      .Lower_Iso_Upper_zoom = tuningLU,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = false,
      .frameNum = ctrl->base->u8Id,
      .history = static_cast<void*>(history),
      .is_p1 = (stage == IDXCACHE_STAGE_P1),
    };

    ISP_INTERPOLATION(EModuleDB_BPC_BPC, &interpInfo, p_out);
  }

  return 0;
}

//
// IspGroupType_CT
//
template <>
int TuningDataProvider::readData<IspGroupType_CT, IspGroupType_CT::DBType>(
    IspGroupType_CT::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_CT::SubGroupId sgid,
    IspBlockControl* ctrl) {
  if (ctrl->base->hwhdr_info.i4fus_num < 2) {
    // non-VHDR
    tuning_provider_params params = {
      .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
      .db_module = EModuleDB_BPC_CT,
      .data_size = sizeof(IspGroupType_CT::DBType),
    };
    get_tuning_data(params, ctrl, stage, p_out);
  } else {
    // VHDR
    // for iso strategy info
    CAM_IDX_QRY_COMB_ISP7& _qry = getMappingInfoByStage(ctrl, stage);
    BPC_CT_history* history = {};
    m_ParameterHistoryHandler->getHistoryByMappingInfo(
      _qry, EModuleDB_BPC_CT, &history, ctrl->base->tripodOutput);

    uint32_t iso_type_idx = kAfterFUS;
    switch (sgid) {
      case IspGroupType_CT::SubGroupId_R1:
        iso_type_idx = kBeforeFUS_R1;
        break;
      case IspGroupType_CT::SubGroupId_R2:
        iso_type_idx = kBeforeFUS_R2;
        break;
      case IspGroupType_CT::SubGroupId_R3:
        iso_type_idx = kBeforeFUS_R3;
        break;
      case IspGroupType_CT::SubGroupId_T1:
      default:
        iso_type_idx = kAfterFUS;
        break;
    }

    interpolation_sys_info _int_sys_info = {};
    ::memcpy(&_int_sys_info, &(ctrl->base->int_sys_info),
             sizeof(_int_sys_info));
    // replace iso idx with the corresponding ISO
    ::memcpy(&(_int_sys_info.idx_iso_u[0]),
             &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_u[0]),
            sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
    ::memcpy(&(_int_sys_info.idx_iso_l[0]),
             &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_l[0]),
            sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);

    std::shared_ptr<AllModuleQueryResult> _allresult = nullptr;

    const auto tuningByIsoZoom = [&]() {
      switch (sgid) {
        case IspGroupType_CT::SubGroupId_R1:
        case IspGroupType_CT::SubGroupId_T1:
          return getTuning_IsoZoom_db<EModuleDB_BPC_CT>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_CT::DBType));
        case IspGroupType_CT::SubGroupId_R2:
          return getTuning_IsoZoom_db<EModuleDB_BPC_CT_R2>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_CT::DBType));
        case IspGroupType_CT::SubGroupId_R3:
          return getTuning_IsoZoom_db<EModuleDB_BPC_CT_R3>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_CT::DBType));
        default:
          break;
      }
      return std::make_tuple<void*, void*, void*, void*>(nullptr, nullptr,
                                                         nullptr, nullptr);
    }();

    const auto tuningLL = reinterpret_cast<IspGroupType_CT::DBType*>(
        std::get<TupleIdx_LL>(tuningByIsoZoom));
    const auto tuningUU = reinterpret_cast<IspGroupType_CT::DBType*>(
        std::get<TupleIdx_UU>(tuningByIsoZoom));
    const auto tuningLU = reinterpret_cast<IspGroupType_CT::DBType*>(
        std::get<TupleIdx_LU>(tuningByIsoZoom));
    const auto tuningUL = reinterpret_cast<IspGroupType_CT::DBType*>(
        std::get<TupleIdx_UL>(tuningByIsoZoom));
    if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
      HAL_LLSUE1("get CT tuning Fail");
      return -EINVAL;
    }

    const bool b_calculation = isInterpolation<IspGroupType_CT>();
    // no need to interpolation
    if (b_calculation == false) {
      *p_out = *tuningLL;
      return 0;
    }

    DYNAMIC_KEY_GROUP group_idx = [&]() {
      switch (sgid) {
        case IspGroupType_CT::SubGroupId_R1:
        case IspGroupType_CT::SubGroupId_T1:
          return _allresult->group_idx[EModuleDB_BPC_CT];
        case IspGroupType_CT::SubGroupId_R2:
          return _allresult->group_idx[EModuleDB_BPC_CT_R2];
        case IspGroupType_CT::SubGroupId_R3:
          return _allresult->group_idx[EModuleDB_BPC_CT_R3];
        default:
          break;
      }
      return _allresult->group_idx[EModuleDB_BPC_CT];
    }();

    IspGroupType_CT::InterpInfoType interpInfo = {
      .u4RealISO = ctrl->base->isp_iso_info[iso_type_idx].isp_iso_value,
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4UpperISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_ISO, group_idx.isoGroup,
                          _int_sys_info.idx_iso_u)),
      .u4LowerISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_ISO, group_idx.isoGroup,
                          _int_sys_info.idx_iso_l)),
      .u4UpperZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_Zoom, group_idx.zoomGroup,
                          ctrl->base->int_sys_info.idx_zoom_u)),
      .u4LowerZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_Zoom, group_idx.zoomGroup,
                          ctrl->base->int_sys_info.idx_zoom_l)),
      .Upper_Iso_Lower_zoom = tuningUL,
      .Lower_Iso_Lower_zoom = tuningLL,
      .Upper_Iso_Upper_zoom = tuningUU,
      .Lower_Iso_Upper_zoom = tuningLU,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = false,
      .frameNum = ctrl->base->u8Id,
      .history = static_cast<void*>(history),
      .is_p1 = (stage == IDXCACHE_STAGE_P1),
    };

    ISP_INTERPOLATION(EModuleDB_BPC_CT, &interpInfo, p_out);
  }

  return 0;
}

//
// IspGroupType_PDC
//
template <>
int TuningDataProvider::readData<IspGroupType_PDC, IspGroupType_PDC::DBType>(
    IspGroupType_PDC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_PDC::SubGroupId sgid,
    IspBlockControl* ctrl) {
  if (ctrl->base->hwhdr_info.i4fus_num < 2) {
    // non-VHDR
    tuning_provider_params params = {
      .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
      .db_module = EModuleDB_BPC_CT,
      .data_size = sizeof(IspGroupType_CT::DBType),
    };
    get_tuning_data(params, ctrl, stage, p_out);
  } else {
    // VHDR
    // for iso strategy info
    CAM_IDX_QRY_COMB_ISP7& _qry = getMappingInfoByStage(ctrl, stage);
    BPC_PDC_history* history = {};
    m_ParameterHistoryHandler->getHistoryByMappingInfo(
      _qry, EModuleDB_BPC_PDC, &history, ctrl->base->tripodOutput);

    uint32_t iso_type_idx = kAfterFUS;
    switch (sgid) {
      case IspGroupType_PDC::SubGroupId_R1:
        iso_type_idx = kBeforeFUS_R1;
        break;
      case IspGroupType_PDC::SubGroupId_R2:
        iso_type_idx = kBeforeFUS_R2;
        break;
      case IspGroupType_PDC::SubGroupId_R3:
        iso_type_idx = kBeforeFUS_R3;
        break;
      case IspGroupType_PDC::SubGroupId_T1:
      default:
        iso_type_idx = kAfterFUS;
        break;
    }

    interpolation_sys_info _int_sys_info = {};
    ::memcpy(&_int_sys_info, &(ctrl->base->int_sys_info),
             sizeof(_int_sys_info));
    // replace iso idx with the corresponding ISO
    ::memcpy(&(_int_sys_info.idx_iso_u[0]),
             &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_u[0]),
            sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
    ::memcpy(&(_int_sys_info.idx_iso_l[0]),
             &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_l[0]),
            sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);

    std::shared_ptr<AllModuleQueryResult> _allresult = nullptr;

    const auto tuningByIsoZoom = [&]() {
      switch (sgid) {
        case IspGroupType_PDC::SubGroupId_R1:
        case IspGroupType_PDC::SubGroupId_T1:
          return getTuning_IsoZoom_db<EModuleDB_BPC_PDC>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_PDC::DBType));
        case IspGroupType_PDC::SubGroupId_R2:
          return getTuning_IsoZoom_db<EModuleDB_BPC_PDC_R2>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_PDC::DBType));
        case IspGroupType_PDC::SubGroupId_R3:
          return getTuning_IsoZoom_db<EModuleDB_BPC_PDC_R3>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_PDC::DBType));
        default:
          break;
      }
      return std::make_tuple<void*, void*, void*, void*>(nullptr, nullptr,
                                                         nullptr, nullptr);
    }();

    const auto tuningLL = reinterpret_cast<IspGroupType_PDC::DBType*>(
        std::get<TupleIdx_LL>(tuningByIsoZoom));
    const auto tuningUU = reinterpret_cast<IspGroupType_PDC::DBType*>(
        std::get<TupleIdx_UU>(tuningByIsoZoom));
    const auto tuningLU = reinterpret_cast<IspGroupType_PDC::DBType*>(
        std::get<TupleIdx_LU>(tuningByIsoZoom));
    const auto tuningUL = reinterpret_cast<IspGroupType_PDC::DBType*>(
        std::get<TupleIdx_UL>(tuningByIsoZoom));
    if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
      HAL_LLSUE1("get PDC tuning Fail");
      return -EINVAL;
    }

    const bool b_calculation = isInterpolation<IspGroupType_PDC>();
    // no need to interpolation
    if (b_calculation == false) {
      *p_out = *tuningLL;
      return 0;
    }

    DYNAMIC_KEY_GROUP group_idx = [&]() {
      switch (sgid) {
        case IspGroupType_PDC::SubGroupId_R1:
        case IspGroupType_PDC::SubGroupId_T1:
          return _allresult->group_idx[EModuleDB_BPC_PDC];
        case IspGroupType_PDC::SubGroupId_R2:
          return _allresult->group_idx[EModuleDB_BPC_PDC_R2];
        case IspGroupType_PDC::SubGroupId_R3:
          return _allresult->group_idx[EModuleDB_BPC_PDC_R3];
        default:
          break;
      }
      return _allresult->group_idx[EModuleDB_BPC_PDC];
    }();

    IspGroupType_PDC::InterpInfoType interpInfo = {
      .u4RealISO = ctrl->base->isp_iso_info[iso_type_idx].isp_iso_value,
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4UpperISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_ISO, group_idx.isoGroup,
                          _int_sys_info.idx_iso_u)),
      .u4LowerISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_ISO, group_idx.isoGroup,
                          _int_sys_info.idx_iso_l)),
      .u4UpperZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_Zoom, group_idx.zoomGroup,
                          ctrl->base->int_sys_info.idx_zoom_u)),
      .u4LowerZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_Zoom, group_idx.zoomGroup,
                          ctrl->base->int_sys_info.idx_zoom_l)),
      .Upper_Iso_Lower_zoom = tuningUL,
      .Lower_Iso_Lower_zoom = tuningLL,
      .Upper_Iso_Upper_zoom = tuningUU,
      .Lower_Iso_Upper_zoom = tuningLU,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = false,
      .frameNum = ctrl->base->u8Id,
      .history = static_cast<void*>(history),
      .is_p1 = (stage == IDXCACHE_STAGE_P1),
    };

    ISP_INTERPOLATION(EModuleDB_BPC_PDC, &interpInfo, p_out);
  }

  return 0;
}

//
// IspGroupType_CCM
//
template <>
int TuningDataProvider::readData<IspGroupType_CCM,
                                 IspGroupType_CCM::MatrixType>(
    IspGroupType_CCM::MatrixType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_CCM::SubGroupId,
    IspBlockControl* ctrl) {
  if (ctrl->ccm_interpolation && (m_interpolation_ccm == 1)) {
    HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
                  "ccm_interpolation work normally");

    const auto tuningByLv = getTuning_Lv_db<EModuleDB_FW_CCM>(
        &m_idxmgr, stage, this, ctrl, sizeof(isp_fwccm_Param));
    const auto tuningLL = reinterpret_cast<IspGroupType_CCM::DBType*>(
        std::get<TupleIdx_LL>(tuningByLv));
    const auto tuningUU = reinterpret_cast<IspGroupType_CCM::DBType*>(
        std::get<TupleIdx_UU>(tuningByLv));

  if (!tuningLL || !tuningUU) {
    return -EINVAL;
  }

  {
    ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "fwAlgocalculateCCM", 1000, 2000,
                               "HalISP_CCM", IS_BUILD_USER);

    auto pCcmMgr = CcmMgr::getInstance(m_sensor_index, m_user_id);

    DYNAMIC_KEY_GROUP& group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV]->group_idx[EModuleDB_FW_CCM];

    if (pCcmMgr == nullptr) {
      HAL_LLSUE1("CcmMgr getInstance fail");
    } else {
      pCcmMgr->tuningSmooth_CCM(p_out, ctrl->base->isp_alg_ver.sCCM, ctrl,
                (const isp_fwccm_Param&)*tuningUU,
                (const isp_fwccm_Param&)*tuningLL,
                m_all_interval.get_env_value(
                  EDim_LV, group_idx.lvGroup,
                  ctrl->base->int_sys_info.idx_lv_u),
                m_all_interval.get_env_value(
                  EDim_LV, group_idx.lvGroup,
                  ctrl->base->int_sys_info.idx_lv_l),
                stage);
    }
  }
  } else {
    HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
                  "ccm_interpolation is disable");

    // CCM
    tuning_provider_params params = {
      .int_type = INTERPOLATION_TYPE_CURRENT,
      .db_module = EModuleDB_CCM,
      .data_size = sizeof(IspGroupType_CCM::DBType),
    };

    IspGroupType_CCM::DBType tmp_out;

    get_tuning_data(params, ctrl, stage, &tmp_out);

    p_out->element[0] = tmp_out.CCM_CNV_00;
    p_out->element[1] = tmp_out.CCM_CNV_01;
    p_out->element[2] = tmp_out.CCM_CNV_02;
    p_out->element[3] = tmp_out.CCM_CNV_10;
    p_out->element[4] = tmp_out.CCM_CNV_11;
    p_out->element[5] = tmp_out.CCM_CNV_12;
    p_out->element[6] = tmp_out.CCM_CNV_20;
    p_out->element[7] = tmp_out.CCM_CNV_21;
    p_out->element[8] = tmp_out.CCM_CNV_22;
  }

  return 0;
}

//
// IspGroupType_CNR
//
template <>
int TuningDataProvider::readData<IspGroupType_CNR, IspGroupType_CNR::DBType>(
    IspGroupType_CNR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_CNR::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  CNR_CNR_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_CNR_CNR, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_CNR_CNR,
    .data_size = sizeof(IspGroupType_CNR::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_BOK
//
template <>
int TuningDataProvider::readData<IspGroupType_BOK, IspGroupType_BOK::DBType>(
    IspGroupType_BOK::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_BOK::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BOK_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_BOK, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_BOK,
    .data_size = sizeof(IspGroupType_BOK::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_BOK,
  IspGroupType_BOK::Alphain_DBType>(
    IspGroupType_BOK::Alphain_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_BOK::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BOK_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_bok_alpha_in, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_bok_alpha_in,
    .data_size = sizeof(IspGroupType_BOK::Alphain_DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_BOK,
  IspGroupType_BOK::Rankwei_DBType>(
    IspGroupType_BOK::Rankwei_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_BOK::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BOK_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_bok_rank_wei, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_bok_rank_wei,
    .data_size = sizeof(IspGroupType_BOK::Rankwei_DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_BOK,
  IspGroupType_BOK::Alphaup_DBType>(
    IspGroupType_BOK::Alphaup_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_BOK::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BOK_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_bok_alpha_up, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_bok_alpha_up,
    .data_size = sizeof(IspGroupType_BOK::Alphaup_DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_BOK,
  IspGroupType_BOK::Kernel_DBType>(
    IspGroupType_BOK::Kernel_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_BOK::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BOK_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_bok_kernel, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_bok_kernel,
    .data_size = sizeof(IspGroupType_BOK::Kernel_DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_DVGF, IspGroupType_DVGF::DBType>(
    IspGroupType_DVGF::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DVGF::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BOK_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DVGF, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_DVGF,
    .data_size = sizeof(IspGroupType_DVGF::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_DVP, IspGroupType_DVP::DBType>(
    IspGroupType_DVP::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DVP::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BOK_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DVP, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_DVP,
    .data_size = sizeof(IspGroupType_DVP::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_DVS, IspGroupType_DVS::DBType>(
    IspGroupType_DVS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DVS::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BOK_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DVS, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_DVS,
    .data_size = sizeof(IspGroupType_DVS::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}


//
// IspGroupType_ABF
//
template <>
int TuningDataProvider::readData<IspGroupType_ABF, IspGroupType_ABF::DBType>(
    IspGroupType_ABF::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_ABF::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  CNR_ABF_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_CNR_ABF, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_CNR_ABF,
    .data_size = sizeof(IspGroupType_ABF::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_EE
//
template <>
int TuningDataProvider::readData<IspGroupType_EE, IspGroupType_EE::DBType>(
    IspGroupType_EE::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_EE::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  EE_history* history = nullptr;
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_EE, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .db_module = EModuleDB_EE,
    .data_size = sizeof(IspGroupType_EE::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  DYNAMIC_KEY_GROUP& group_idx =
        ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
          ->group_idx[EModuleDB_EE];
  if (group_idx.check_interp_dim(EDim_DR)) {
    params.int_type = INTERPOLATION_TYPE_ISO_ZOOM_DRCGAIN;
  } else if (group_idx.check_interp_dim(EDim_ToneGain)) {
    params.int_type = INTERPOLATION_TYPE_ISO_ZOOM_TONEGAIN;
  } else {
    params.int_type = INTERPOLATION_TYPE_ISO_ZOOM;
  }

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_DGN
//
template <>
int TuningDataProvider::readData<IspGroupType_DGN, IspGroupType_DGN::DBType>(
    IspGroupType_DGN::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_DGN::SubGroupId /* gid */,
    IspBlockControl* /* ctrl */) {
  // there is no getNvram behavior in DGN
  return 0;
}

//
// IspGroupType_DM
//
template <>
int TuningDataProvider::readData<IspGroupType_DM, IspGroupType_DM::DBType>(
    IspGroupType_DM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DM::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  DM_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DM, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_DM,
    .data_size = sizeof(IspGroupType_DM::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);


  return 0;
}


//
// IspGroupType_FUS
//
template <>
int TuningDataProvider::readData<IspGroupType_FUS, IspGroupType_FUS::DBType>(
    IspGroupType_FUS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FUS::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_FUS_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_FUS, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_FW_FUS,
    .data_size = sizeof(IspGroupType_FUS::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_FUS
//
template <>
int TuningDataProvider::readData<IspGroupType_FUS, IspGroupType_FUS::NM_DBType>(
    IspGroupType_FUS::NM_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FUS::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FW_FUS_NM>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_FUS::NM_DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_FUS::NM_DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  if (!tuningLL) {
    HAL_LLSUE1("get FUS NM tuning Fail");
    return -EINVAL;
  }

  *p_out = *tuningLL;

  return 0;
}

//
// IspGroupType_FUS
//
template <>
int TuningDataProvider::readData<IspGroupType_FUS,
                                 IspGroupType_FUS::SWHDR_DBType>(
    IspGroupType_FUS::SWHDR_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FUS::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_SW_VHDR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_FUS::SWHDR_DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_FUS::SWHDR_DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  if (!tuningLL) {
    HAL_LLSUE1("get FUS SW HDR tuning Fail");
    return -EINVAL;
  }

  *p_out = *tuningLL;

  return 0;
}

//
// IspGroupType_G2C
//
template <>
int TuningDataProvider::readData<IspGroupType_G2C, IspGroupType_G2C::DBType>(
    IspGroupType_G2C::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_G2C::SubGroupId /* gid */,
    IspBlockControl* /* ctrl */) {
  /// there is no getNvram behavior in G2C
  return 0;
}

//
// IspGroupType_GGM
//
template <>
int TuningDataProvider::readData<IspGroupType_GGM, IspGroupType_GGM::DBType>(
    IspGroupType_GGM::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_GGM::SubGroupId /* gid */,
    IspBlockControl* /* ctrl */) {
  // GGM use toneDB
  return 0;
}

//
// IspGroupType_HLR
//
template <>
int TuningDataProvider::readData<IspGroupType_HLR, IspGroupType_HLR::DBType>(
    IspGroupType_HLR::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_HLR::SubGroupId /* gid */,
    IspBlockControl* /* ctrl */) {
  // HLR use toneDB
  return 0;
}

//
// IspGroupType_RNR
//
template <>
int TuningDataProvider::readData<IspGroupType_RNR, IspGroupType_RNR::DBType>(
    IspGroupType_RNR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_RNR::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  // RNR
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_FW_RNR,
    .data_size = sizeof(IspGroupType_RNR::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);
  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_RNR,
                                 IspGroupType_RNR::RNR_TBL_DBType>(
    IspGroupType_RNR::RNR_TBL_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_RNR::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  // RNR
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_FW_RNR_TBL,
    .data_size = sizeof(IspGroupType_RNR::RNR_TBL_DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);
  return 0;
}

//
// IspGroupType_RGBWM
//
template <>
int TuningDataProvider::readData<IspGroupType_RGBWM,
                                 IspGroupType_RGBWM::DBType>(
    IspGroupType_RGBWM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_RGBWM::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  // RGBWM
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_RGBWM,
    .data_size = sizeof(IspGroupType_RGBWM::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);
  return 0;
}

//
// IspGroupType_IGGM
//
template <>
int TuningDataProvider::readData<IspGroupType_IGGM, IspGroupType_IGGM::DBType>(
    IspGroupType_IGGM::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_IGGM::SubGroupId /* gid */,
    IspBlockControl* /* ctrl */) {
  // GGM use toneDB
  return 0;
}

//
// IspGroupType_LSC
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC, IspGroupType_LSC::DBType>(
    IspGroupType_LSC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_LSC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_RA_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_RA, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_LV,
    .db_module = EModuleDB_FW_RA,
    .data_size = sizeof(IspGroupType_LSC::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_LSC, IspGroupType_LSC::HW_DBType>(
    IspGroupType_LSC::HW_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_LSC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_RA_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_LSC, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_LSC,
    .data_size = sizeof(IspGroupType_LSC::HW_DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_LSC_ISOBASE,
                                 IspGroupType_LSC_ISOBASE::DBType>(
    IspGroupType_LSC_ISOBASE::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_LSC_ISOBASE::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_RA_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_RA, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO,
    .db_module = EModuleDB_FW_RA,
    .data_size = sizeof(IspGroupType_LSC_ISOBASE::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_LSC_CONFIG
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_CONFIG,
                                 IspGroupType_LSC_CONFIG::DBType>(
    IspGroupType_LSC_CONFIG::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_CONFIG;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_CONFIG::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_CONFIG::DBType));

  return 0;
}

//
// IspGroupType_LSC_ENRESERVE
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_ENRESERVE,
                                 IspGroupType_LSC_ENRESERVE::DBType>(
    IspGroupType_LSC_ENRESERVE::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_EN;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_ENRESERVE::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_ENRESERVE::DBType));

  return 0;
}

//
// IspGroupType_LSC_PARARESERVE
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_PARARESERVE,
                                 IspGroupType_LSC_PARARESERVE::DBType>(
    IspGroupType_LSC_PARARESERVE::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_PARA;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_PARARESERVE::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_PARARESERVE::DBType));

  return 0;
}

//
// IspGroupType_LSC_CAPTBL0
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_CAPTBL0,
                                 IspGroupType_LSC_CAPTBL0::DBType>(
    IspGroupType_LSC_CAPTBL0::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_CAP_CT0_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_CAPTBL0::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_CAPTBL0::DBType));

  return 0;
}

//
// IspGroupType_LSC_CAPTBL1
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_CAPTBL1,
                                 IspGroupType_LSC_CAPTBL1::DBType>(
    IspGroupType_LSC_CAPTBL1::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_CAP_CT1_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_CAPTBL1::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_CAPTBL1::DBType));

  return 0;
}

//
// IspGroupType_LSC_CAPTBL2
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_CAPTBL2,
                                 IspGroupType_LSC_CAPTBL2::DBType>(
    IspGroupType_LSC_CAPTBL2::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_CAP_CT2_TBL;
  void* ptr = nullptr;

  readDataForFeature(reinterpret_cast<void*>(p_out),
    sizeof(IspGroupType_LSC_CAPTBL2::DBType), module, qry);

  return 0;
}

//
// IspGroupType_LSC_CAPTBL3
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_CAPTBL3,
                                 IspGroupType_LSC_CAPTBL3::DBType>(
    IspGroupType_LSC_CAPTBL3::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_CAP_CT3_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_CAPTBL3::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_CAPTBL3::DBType));

  return 0;
}

//
// IspGroupType_LSC_OTPCONFIG
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_OTPCONFIG,
                                 IspGroupType_LSC_OTPCONFIG::DBType>(
    IspGroupType_LSC_OTPCONFIG::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_OTP_CONFIG;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_OTPCONFIG::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_OTPCONFIG::DBType));

  return 0;
}

//
// IspGroupType_LSC_OTPTBL
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_OTPTBL,
                                 IspGroupType_LSC_OTPTBL::DBType>(
    IspGroupType_LSC_OTPTBL::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_OTP_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_OTPTBL::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_OTPTBL::DBType));

  return 0;
}

//
// IspGroupType_LSC_ZOOMPARA
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_ZOOMPARA,
                                 IspGroupType_LSC_ZOOMPARA::DBType>(
    IspGroupType_LSC_ZOOMPARA::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_ZOOM;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_ZOOMPARA::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_ZOOMPARA::DBType));

  return 0;
}

//
// IspGroupType_LSC_ZOOMTBL
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_ZOOMTBL,
                                 IspGroupType_LSC_ZOOMTBL::DBType>(
    IspGroupType_LSC_ZOOMTBL::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_ZOOM_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_ZOOMTBL::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_ZOOMTBL::DBType));

  return 0;
}

//
// IspGroupType_LSC_TSFEXTBL
//
template <>
int TuningDataProvider::readData<IspGroupType_LSC_TSFEXTBL,
                                 IspGroupType_LSC_TSFEXTBL::DBType>(
    IspGroupType_LSC_TSFEXTBL::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_TSF_PLUS;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_TSFEXTBL::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_TSFEXTBL::DBType));

  return 0;
}

//
// IspGroupType_TSF_DATA
//
template <>
int TuningDataProvider::readData<IspGroupType_TSF_DATA,
                                 IspGroupType_TSF_DATA::DBType>(
    IspGroupType_TSF_DATA::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_TSF_DATA_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_TSF_DATA::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_TSF_DATA::DBType));

  return 0;
}

//
// IspGroupType_TSF_PARA
//
template <>
int TuningDataProvider::readData<IspGroupType_TSF_PARA,
                                 IspGroupType_TSF_PARA::DBType>(
    IspGroupType_TSF_PARA::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  NSIspTuning::EModuleDB_T module = EModuleDB_TSF_PARA_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  write_scenario_data_for_feature(qry, allresult, module);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_TSF_PARA::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_TSF_PARA::DBType));

  return 0;
}

//
// IspGroupType_LTM
//
template <>
int TuningDataProvider::readData<IspGroupType_LTM, IspGroupType_LTM::DBType>(
    IspGroupType_LTM::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_LTM::SubGroupId /* gid */,
    IspBlockControl* /* ctrl */) {
  // LTM use toneDB
  return 0;
}

//
// IspGroupType_LTMS
//
template <>
int TuningDataProvider::readData<IspGroupType_LTMS, IspGroupType_LTMS::DBType>(
    IspGroupType_LTMS::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_LTMS::SubGroupId /* gid */,
    IspBlockControl* /* ctrl */) {
  // LTM use toneDB
  return 0;
}

//
//
// IspGroupType_OBC
//
template <>
int TuningDataProvider::readData<IspGroupType_OBC, IspGroupType_OBC::DBType>(
    IspGroupType_OBC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_OBC::SubGroupId sgid,
    IspBlockControl* ctrl) {
  if (ctrl->base->hwhdr_info.i4fus_num < 2) {
    // non-VHDR
    tuning_provider_params params = {
      .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
      .db_module = EModuleDB_OBC,
      .data_size = sizeof(IspGroupType_OBC::DBType),
    };
    get_tuning_data(params, ctrl, stage, p_out);
  } else {
    // VHDR
    // for iso strategy info
    CAM_IDX_QRY_COMB_ISP7& _qry = getMappingInfoByStage(ctrl, stage);
    OBC_history* history = {};
    m_ParameterHistoryHandler->getHistoryByMappingInfo(
      _qry, EModuleDB_OBC, &history, ctrl->base->tripodOutput);

    uint32_t iso_type_idx = kAfterFUS;
    switch (sgid) {
      case IspGroupType_OBC::SubGroupId_R1:
        iso_type_idx = kBeforeFUS_R1;
        break;
      case IspGroupType_OBC::SubGroupId_R2:
        iso_type_idx = kBeforeFUS_R2;
        break;
      case IspGroupType_OBC::SubGroupId_R3:
        iso_type_idx = kBeforeFUS_R3;
        break;
      case IspGroupType_OBC::SubGroupId_T1:
        iso_type_idx = kAfterFUS;
        break;
      default:
        break;
    }

    interpolation_sys_info _int_sys_info = {};
    ::memcpy(&_int_sys_info, &(ctrl->base->int_sys_info),
             sizeof(_int_sys_info));
    // replace iso idx with the corresponding ISO
    ::memcpy(&(_int_sys_info.idx_iso_u[0]),
             &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_u[0]),
            sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
    ::memcpy(&(_int_sys_info.idx_iso_l[0]),
             &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_l[0]),
            sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);

    std::shared_ptr<AllModuleQueryResult> _allresult = nullptr;

    const auto tuningByIsoZoom = [&]() {
      switch (sgid) {
        case IspGroupType_OBC::SubGroupId_R1:
        case IspGroupType_OBC::SubGroupId_T1:
          return getTuning_IsoZoom_db<EModuleDB_OBC>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_OBC::DBType));
        case IspGroupType_OBC::SubGroupId_R2:
          return getTuning_IsoZoom_db<EModuleDB_OBC_R2>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_OBC::DBType));
        case IspGroupType_OBC::SubGroupId_R3:
          return getTuning_IsoZoom_db<EModuleDB_OBC_R3>(
                    &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                    IspGroupType_OBC::DBType));
        default:
          break;
      }
      return std::make_tuple<void*, void*, void*, void*>(nullptr, nullptr,
                                                         nullptr, nullptr);
    }();

    const auto tuningLL = reinterpret_cast<IspGroupType_OBC::DBType*>(
        std::get<TupleIdx_LL>(tuningByIsoZoom));
    const auto tuningUU = reinterpret_cast<IspGroupType_OBC::DBType*>(
        std::get<TupleIdx_UU>(tuningByIsoZoom));
    const auto tuningUL = reinterpret_cast<IspGroupType_OBC::DBType*>(
        std::get<TupleIdx_UL>(tuningByIsoZoom));
    const auto tuningLU = reinterpret_cast<IspGroupType_OBC::DBType*>(
        std::get<TupleIdx_LU>(tuningByIsoZoom));
    if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
      HAL_LLSUE1("get OBC_GRAY tuning Fail");
      return -EINVAL;
    }
    const bool b_calculation = isInterpolation<IspGroupType_OBC>();
    // no need to interpolation
    if (b_calculation == false) {
      *p_out = *tuningLL;
      return 0;
    }

    DYNAMIC_KEY_GROUP group_idx = [&]() {
      switch (sgid) {
        case IspGroupType_OBC::SubGroupId_R1:
        case IspGroupType_OBC::SubGroupId_T1:
          return _allresult->group_idx[EModuleDB_OBC];
        case IspGroupType_OBC::SubGroupId_R2:
          return _allresult->group_idx[EModuleDB_OBC_R2];
        case IspGroupType_OBC::SubGroupId_R3:
          return _allresult->group_idx[EModuleDB_OBC_R3];
        default:
          break;
      }
      return _allresult->group_idx[EModuleDB_OBC];
    }();

    IspGroupType_OBC::InterpInfoType interpInfo = {
      .u4RealISO = ctrl->base->isp_iso_info[iso_type_idx].isp_iso_value,
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4UpperISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_ISO, group_idx.isoGroup,
                          _int_sys_info.idx_iso_u)),
      .u4LowerISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_ISO, group_idx.isoGroup,
                          _int_sys_info.idx_iso_l)),
      .u4UpperZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_Zoom, group_idx.zoomGroup,
                          ctrl->base->int_sys_info.idx_zoom_u)),
      .u4LowerZoom = static_cast<uint32_t>(m_all_interval.get_env_value(
                          EDim_Zoom, group_idx.zoomGroup,
                          ctrl->base->int_sys_info.idx_zoom_l)),
      .Upper_Iso_Lower_zoom = tuningUL,
      .Lower_Iso_Lower_zoom = tuningLL,
      .Upper_Iso_Upper_zoom = tuningUU,
      .Lower_Iso_Upper_zoom = tuningLU,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = false,
      .frameNum = ctrl->base->u8Id,
      .history = static_cast<void*>(history),
      .is_p1 = (stage == IDXCACHE_STAGE_P1),
    };

    ISP_INTERPOLATION(EModuleDB_OBC, &interpInfo, p_out);
  }

  return 0;
}

//
//
// IspGroupType_FW_OBC
//
template <>
int TuningDataProvider::readData<IspGroupType_FW_OBC,
                                 IspGroupType_FW_OBC::DBType>(
    IspGroupType_FW_OBC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FW_OBC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_OBC_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_OBC, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_FW_OBC,
    .data_size = sizeof(IspGroupType_FW_OBC::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
//
// IspGroupType_FW_OBC_PN
//
template <>
int TuningDataProvider::readData<IspGroupType_FW_OBC,
                                 IspGroupType_FW_OBC::PN_DBType>(
    IspGroupType_FW_OBC::PN_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FW_OBC::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_OBC_PN_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_OBC_PN1, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_FW_OBC_PN1,
    .data_size = sizeof(IspGroupType_FW_OBC::PN_DBType),
    .tuning_history = static_cast<void*>(history),
  };

  if (sgid == IspGroupType_FW_OBC::SubGroupId_R1 ||
      sgid == IspGroupType_FW_OBC::SubGroupId_R2 ||
      sgid == IspGroupType_FW_OBC::SubGroupId_R3) {
    size_t ctrl_idx = IspGroupType_FW_OBC::subGroupId2CtrlIdx(sgid);
    int exp_mode = ctrl->vhdr_instance_info[ctrl_idx].operator_info.exp_mode;

    if (ctrl->base->hwhdr_info.i4fus_num == 3) {
      if (exp_mode == EExposure_NE) {
        params.db_module = EModuleDB_FW_OBC_PN1;
      } else if (exp_mode == EExposure_ME) {
        params.db_module = EModuleDB_FW_OBC_PN2;
      } else if (exp_mode == EExposure_SE) {
        params.db_module = EModuleDB_FW_OBC_PN3;
      }
    } else if (ctrl->base->hwhdr_info.i4fus_num == 2) {
      if (exp_mode == EExposure_NE) {
        params.db_module = EModuleDB_FW_OBC_PN1;
      } else if (exp_mode == EExposure_SE) {
        params.db_module = EModuleDB_FW_OBC_PN2;
      }
    }
  }

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_WB
//
template <>
int TuningDataProvider::readData<IspGroupType_WB, IspGroupType_WB::DBType>(
    IspGroupType_WB::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_WB::SubGroupId /* sgid */,
    IspBlockControl* /* ctrl */) {
  // there is no WB field in ISP_NVRAM_REGISTER_STRUCT
  return 0;
}

//
// IspGroupType_WPE
//
template <>
int TuningDataProvider::readData<IspGroupType_WPE, IspGroupType_WPE::DBType>(
    IspGroupType_WPE::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_WPE::SubGroupId sgid,
    IspBlockControl* ctrl) {
  bool is_motion = 0;

  // there is no WPE field in ISP_NVRAM_REGISTER_STRUCT
  switch (sgid) {
    case IspGroupType_WPE::SubGroupId_E1A:
      is_motion = ctrl->all_wpe_info.port_info[0].is_motion;
      break;
    case IspGroupType_WPE::SubGroupId_E1B:
      is_motion = ctrl->all_wpe_info.port_info[1].is_motion;
      break;
    case IspGroupType_WPE::SubGroupId_E1C:
      is_motion = ctrl->all_wpe_info.port_info[2].is_motion;
      break;
    default:
      break;
  }

  const auto ptr_current =
      (is_motion)
          ? getTuning_Current<EModuleDB_WPET>(&m_idxmgr, stage, this, ctrl,
                                              sizeof(IspGroupType_WPE::DBType))
          : getTuning_Current<EModuleDB_WPE>(&m_idxmgr, stage, this, ctrl,
                                             sizeof(IspGroupType_WPE::DBType));

  if (!ptr_current) {
    HAL_LLSUD1("WPE_PARAM_DBType fail");
    return -EINVAL;
  }

  // no need to interpolation
  memcpy(p_out, ptr_current, sizeof(IspGroupType_WPE::DBType));
  return 0;
}

//
// IspGroupType_ACTS
//
template <>
int TuningDataProvider::readData<IspGroupType_ACTS, IspGroupType_ACTS::DBType>(
    IspGroupType_ACTS::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_ACTS::SubGroupId /* sgid */,
    IspBlockControl* /* ctrl */) {
  return 0;
}

//
// IspGroupType_C2G
//
template <>
int TuningDataProvider::readData<IspGroupType_C2G, IspGroupType_C2G::DBType>(
    IspGroupType_C2G::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_C2G::SubGroupId /* sgid */,
    IspBlockControl* /* ctrl */) {
  return 0;
}

//
// IspGroupType_CAC
//
template <>
int TuningDataProvider::readData<IspGroupType_CAC, IspGroupType_CAC::DBType>(
    IspGroupType_CAC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_CAC::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  // RNR
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_CAC,
    .data_size = sizeof(IspGroupType_CAC::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);
  return 0;
}


//
// IspGroupType_DRZF2N
//
template <>
int TuningDataProvider::readData<IspGroupType_DRZF2N,
                                 IspGroupType_DRZF2N::DBType>(
    IspGroupType_DRZF2N::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DRZF2N::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  DRZF2N_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DRZF2N, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_DRZF2N,
    .data_size = sizeof(IspGroupType_DRZF2N::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_DRZH2N
//
template <>
int TuningDataProvider::readData<IspGroupType_DRZH2N,
                                 IspGroupType_DRZH2N::DBType>(
    IspGroupType_DRZH2N::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DRZH2N::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  SW_DRZH2N_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_SW_DRZH2N, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_SW_DRZH2N,
    .data_size = sizeof(IspGroupType_DRZH2N::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_DRZS4N
//
template <>
int TuningDataProvider::readData<IspGroupType_DRZS4N,
                                 IspGroupType_DRZS4N::DBType>(
    IspGroupType_DRZS4N::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DRZS4N::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  DRZS4N_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DRZS4N, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_DRZS4N,
    .data_size = sizeof(IspGroupType_DRZS4N::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_DRZS8T
//
template <>
int TuningDataProvider::readData<IspGroupType_DRZS8T,
                                 IspGroupType_DRZS8T::DBType>(
    IspGroupType_DRZS8T::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DRZS8T::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  DRZS8T_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DRZS8T, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_DRZS8T,
    .data_size = sizeof(IspGroupType_DRZS8T::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  switch (sgid) {
    case IspGroupType_DRZS8T::SubGroupId_R1:
    case IspGroupType_DRZS8T::SubGroupId_D1:
      params.db_module = EModuleDB_DRZS8T;
      break;
    case IspGroupType_DRZS8T::SubGroupId_R2:
      params.db_module = EModuleDB_DRZS8T_R2;
      break;
    case IspGroupType_DRZS8T::SubGroupId_T1:
      params.db_module = EModuleDB_DRZS8T_T1;
      break;
    default:
      break;
  }

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_HPX
//
template <>
int TuningDataProvider::readData<IspGroupType_HPX, IspGroupType_HPX::DBType>(
    IspGroupType_HPX::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_HPX::SubGroupId /* sgid */,
    IspBlockControl* /* ctrl */) {
  return 0;
}

//
// IspGroupType_NDG
//
template <>
int TuningDataProvider::readData<IspGroupType_NDG, IspGroupType_NDG::DBType>(
    IspGroupType_NDG::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_NDG::SubGroupId /* sgid */,
    IspBlockControl* /* ctrl */) {
  return 0;
}

//
// IspGroupType_QBPC
//
template <>
int TuningDataProvider::readData<IspGroupType_QBPC, IspGroupType_QBPC::DBType>(
    IspGroupType_QBPC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_QBPC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  QBPC_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_QBPC, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_QBPC,
    .data_size = sizeof(IspGroupType_QBPC::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_NBPC
//
template <>
int TuningDataProvider::readData<IspGroupType_NBPC, IspGroupType_NBPC::DBType>(
    IspGroupType_NBPC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_NBPC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  NBPC_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_NBPC, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_NBPC,
    .data_size = sizeof(IspGroupType_NBPC::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_HDBPC
//
template <>
int TuningDataProvider::readData<IspGroupType_HDBPC,
                                 IspGroupType_HDBPC::DBType>(
    IspGroupType_HDBPC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_HDBPC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  HDBPC_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_HDBPC, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_HDBPC,
    .data_size = sizeof(IspGroupType_HDBPC::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_HDRM
//
template <>
int TuningDataProvider::readData<IspGroupType_HDRM, IspGroupType_HDRM::DBType>(
    IspGroupType_HDRM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_HDRM::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  HDRM_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_HDRM, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_HDRM,
    .data_size = sizeof(IspGroupType_HDRM::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_NRM
//
template <>
int TuningDataProvider::readData<IspGroupType_NRM, IspGroupType_NRM::DBType>(
    IspGroupType_NRM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_NRM::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  NRM_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_NRM, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_NRM,
    .data_size = sizeof(IspGroupType_NRM::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_QRM
//
template <>
int TuningDataProvider::readData<IspGroupType_QRM, IspGroupType_QRM::DBType>(
    IspGroupType_QRM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_QRM::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  QRM_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_QRM, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_QRM,
    .data_size = sizeof(IspGroupType_QRM::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_REC
//
template <>
int TuningDataProvider::readData<IspGroupType_REC, IspGroupType_REC::DBType>(
    IspGroupType_REC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_REC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  REC_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_REC, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_REC,
    .data_size = sizeof(IspGroupType_REC::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_SNR
//
template <>
int TuningDataProvider::readData<IspGroupType_SNR, IspGroupType_SNR::DBType>(
    IspGroupType_SNR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_SNR::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  SNR_history* history = {};
  uint64_t key = m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_SNR, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_SNR,
    .data_size = sizeof(IspGroupType_SNR::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  DYNAMIC_KEY_GROUP& group_idx =
        ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
          ->group_idx[EModuleDB_SNR];
  if (group_idx.check_interp_dim(EDim_DR)) {
    params.int_type = INTERPOLATION_TYPE_ISO_ZOOM_DRCGAIN;
  } else if (group_idx.check_interp_dim(EDim_ToneGain)) {
    params.int_type = INTERPOLATION_TYPE_ISO_ZOOM_TONEGAIN;
  } else {
    params.int_type = INTERPOLATION_TYPE_ISO_ZOOM;
  }

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_CNT
//
template <>
int TuningDataProvider::readData<IspGroupType_CNT, IspGroupType_CNT::DBType>(
    IspGroupType_CNT::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_CNT::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  CNR_ABF_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_CNR_ABF, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_SNR_CNT,
    .data_size = sizeof(IspGroupType_CNT::DBType),
    .tuning_history = static_cast<void*>(history),
  };

  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_SNR_SKIN_LINK
//
template <>
int TuningDataProvider::readData<IspGroupType_SNR_SKIN_LINK,
                                 IspGroupType_SNR_SKIN_LINK::DBType>(
    IspGroupType_SNR_SKIN_LINK::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_SNR_SKIN_LINK::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FW_SNR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_SNR_SKIN_LINK::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_SNR_SKIN_LINK::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_SNR_SKIN_LINK::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_SNR_SKIN_LINK::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_SNR_SKIN_LINK::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUU) {
    HAL_LLSUE1("get FW SNR tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_SNR_SKIN_LINK>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr, ctrl, stage);
  DYNAMIC_KEY_GROUP& group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->group_idx[EModuleDB_FW_SNR];

  uint32_t real_iso = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value;

  void* p_exif =
      GET_SW_TAG_POINTER(SNR_FD, sizeof(FaceNR_EXIF_INFO), ctrl->pIspSwTags);

  FaceNR_EXIF_INFO* pAlgoExif = reinterpret_cast<FaceNR_EXIF_INFO*>(p_exif);

#if 1
  ISP_INTERPOLATION_SNR_FD(
      real_iso,
      m_all_interval.get_env_value(
        EDim_ISO, group_idx.isoGroup,
        ctrl->base->int_sys_info.idx_iso_u),  // Upper ISO
      m_all_interval.get_env_value(
        EDim_ISO, group_idx.isoGroup,
        ctrl->base->int_sys_info.idx_iso_l),  // Lower ISO
      *tuningLU, *tuningUU, *p_out,
      pAlgoExif);  // Output
#endif

  return 0;
}

//
// IspGroupType_SNR_SKIN_LINK
//
template <>
int TuningDataProvider::readData<IspGroupType_SNR_SKIN_LINK,
                                 IspGroupType_SNR_SKIN_LINK::NvramType>(
    IspGroupType_SNR_SKIN_LINK::NvramType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_SNR_SKIN_LINK::SubGroupId /* sgid */,
    IspBlockControl* /* ctrl */) {
  return 0;
}

//
// IspGroupType_SNR_TBL
//
template <>
int TuningDataProvider::readData<IspGroupType_SNR_TBL,
                                 IspGroupType_SNR_TBL::DBType>(
    IspGroupType_SNR_TBL::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_SNR_TBL::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_SNR_TBL,
    .data_size = sizeof(IspGroupType_SNR_TBL::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_SNRS
//
template <>
int TuningDataProvider::readData<IspGroupType_SNRS, IspGroupType_SNRS::DBType>(
    IspGroupType_SNRS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_SNRS::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  SNRS_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_SNRS, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_SNRS,
    .data_size = sizeof(IspGroupType_SNRS::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_SNRS_TBL
//
template <>
int TuningDataProvider::readData<IspGroupType_SNRS_TBL,
                                 IspGroupType_SNRS_TBL::DBType>(
    IspGroupType_SNRS_TBL::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_SNRS_TBL::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_SNRS_TBL,
    .data_size = sizeof(IspGroupType_SNRS_TBL::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_TCY
//
template <>
int TuningDataProvider::readData<IspGroupType_TCY, IspGroupType_TCY::DBType>(
    IspGroupType_TCY::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_TCY::SubGroupId /* sgid */,
    IspBlockControl* /* ctrl */) {
  return 0;
}

//
// IspGroupType_CGN
//
template <>
int TuningDataProvider::readData<IspGroupType_CGN, IspGroupType_CGN::DBType>(
    IspGroupType_CGN::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_CGN::SubGroupId /* sgid */,
    IspBlockControl* /* ctrl */) {
  return 0;
}

//
// IspGroupType_TDSHP
//
template <>
int TuningDataProvider::readData<IspGroupType_TDSHP,
                                 IspGroupType_TDSHP::DBType>(
    IspGroupType_TDSHP::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_TDSHP::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  TDSHP_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_TDSHP, &history, ctrl->base->tripodOutput);

  uint32_t ClearZoom_Ratio = 100;

  switch (sgid) {
    case IspGroupType_TDSHP::SubGroupId_P1A:
      if (ctrl->all_pq_info.port_info[0].is_valid) {
        ClearZoom_Ratio = ctrl->all_pq_info.port_info[0].ratio;
      } else {
        HAL_LLSUE1("invalid PQInfo sgid(%d)", sgid);
        return 0;
      }
      break;
    case IspGroupType_TDSHP::SubGroupId_P1B:
      if (ctrl->all_pq_info.port_info[1].is_valid) {
        ClearZoom_Ratio = ctrl->all_pq_info.port_info[1].ratio;
      } else {
        HAL_LLSUE1("invalid PQInfo sgid(%d)", sgid);
        return 0;
      }
      break;
    default:
      return -EINVAL;
  }

  get_all_ISP_Ratio_IDX(stage, *ctrl, ClearZoom_Ratio);

  if (m_i4DbCheckLogEn) {
    std::string ratio_log = "";
    for (int group_idx = 0;
         group_idx < NVRAM_ISP_REGS_RATIO_GROUP_NUM; group_idx++) {
      ratio_log +=
        "eIdx_Ratio_" + std::to_string(group_idx) + ":" +
          std::to_string(stage == NSIspTuning::IDXCACHE_STAGE_P1 ?
              ctrl->base->
                rMapping_Info_with_sys_info.mapping_info.eRatio[group_idx] :
              ctrl->base_imgsys->
                rMapping_Info_with_sys_info.mapping_info.eRatio[group_idx]) +
              " ";
    }

    HAL_LLSUD1("[CAT][ISP][DB_CHECK][TDSHP] magic_num:%lu "
               "ClearZoom_Ratio:%d %s",
               ctrl->base->u8Id, ClearZoom_Ratio, ratio_log.c_str());
  }


  const auto tuningByIsoRatio = getTuning_ISORatio_db<EModuleDB_TDSHP>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_TDSHP::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_TDSHP::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoRatio));
  const auto tuningUU = reinterpret_cast<IspGroupType_TDSHP::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoRatio));
  const auto tuningLU = reinterpret_cast<IspGroupType_TDSHP::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoRatio));
  const auto tuningUL = reinterpret_cast<IspGroupType_TDSHP::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoRatio));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    HAL_LLSUE1("get TDSHP tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_TDSHP>();

  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.tdshp_apply_log", 0);

  for (int group_idx = 0;
       group_idx < NVRAM_ISP_REGS_RATIO_GROUP_NUM; group_idx++) {
    HAL_LLSUD2_IF(logEnable,
          "TDSHP ClearZoom_Ratio(%d) GROUP_IDX(%d) "
          "eint_sys_info.idx_ratio_u(%d) eint_sys_info.idx_ratio_l(%d) "
          "Ratio_Env_U(%d) Ratio_Env_L(%d)",
          ClearZoom_Ratio, group_idx,
          ctrl->base->int_sys_info.idx_ratio_u[group_idx],
          ctrl->base->int_sys_info.idx_ratio_l[group_idx],
          m_all_interval.Ratio_Env[group_idx][
            ctrl->base->int_sys_info.idx_ratio_u[group_idx]],
          m_all_interval.Ratio_Env[group_idx][
            ctrl->base->int_sys_info.idx_ratio_l[group_idx]]);
  }

  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr, ctrl, stage);
  DYNAMIC_KEY_GROUP& group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
          ->group_idx[EModuleDB_TDSHP];

  IspGroupType_TDSHP::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealRatio = ClearZoom_Ratio,
    .u4UpperISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                    EDim_ISO, group_idx.isoGroup,
                    ctrl->base->int_sys_info.idx_iso_u)),
    .u4LowerISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                    EDim_ISO, group_idx.isoGroup,
                    ctrl->base->int_sys_info.idx_iso_l)),
    .u4UpperRatio = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_Ratio, group_idx.ratioGroup,
                      ctrl->base->int_sys_info.idx_ratio_u)),
    .u4LowerRatio = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_Ratio, group_idx.ratioGroup,
                      ctrl->base->int_sys_info.idx_ratio_l)),
    .Upper_Iso_Lower_Ratio = tuningUL,
    .Lower_Iso_Lower_Ratio = tuningLL,
    .Upper_Iso_Upper_Ratio = tuningUU,
    .Lower_Iso_Upper_Ratio = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
    .is_p1 = (stage == IDXCACHE_STAGE_P1),
  };

  ISP_INTERPOLATION(EModuleDB_TDSHP, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_HFG
//
template <>
int TuningDataProvider::readData<IspGroupType_HFG, IspGroupType_HFG::DBType>(
    IspGroupType_HFG::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_HFG::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  TDSHP_HFG_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_TDSHP_HFG, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_TDSHP_HFG,
    .data_size = sizeof(IspGroupType_HFG::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}


//
// IspGroupType_CSMC
//
template <>
int TuningDataProvider::readData<IspGroupType_CSMC,
                                 IspGroupType_CSMC::DBType>(
    IspGroupType_CSMC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_CSMC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  const auto FwAiColor_DB_ByCTLV = getTuning_LvCt_db<EModuleDB_FW_AICOLOR>(
    &m_idxmgr, stage, this, ctrl,
    sizeof(IspGroupType_CSMC::FwAiColor_DBType));
  const auto tuningLL =
    reinterpret_cast<IspGroupType_CSMC::FwAiColor_DBType*>(
      std::get<TupleIdx_LL>(FwAiColor_DB_ByCTLV));
  const auto tuningUU =
    reinterpret_cast<IspGroupType_CSMC::FwAiColor_DBType*>(
      std::get<TupleIdx_UU>(FwAiColor_DB_ByCTLV));
  const auto tuningLU =
    reinterpret_cast<IspGroupType_CSMC::FwAiColor_DBType*>(
      std::get<TupleIdx_LU>(FwAiColor_DB_ByCTLV));
  const auto tuningUL =
    reinterpret_cast<IspGroupType_CSMC::FwAiColor_DBType*>(
      std::get<TupleIdx_UL>(FwAiColor_DB_ByCTLV));
  if (!tuningLL || !tuningUU || !tuningLU || !tuningUL) {
    HAL_LLSUD1("FwAiColor_DBType fail");
    return -EINVAL;
  }

  p_out->fwaicolor_Param_LL = tuningLL;
  p_out->fwaicolor_Param_UU = tuningUU;
  p_out->fwaicolor_Param_LU = tuningLU;
  p_out->fwaicolor_Param_UL = tuningUL;
  p_out->INDEX_FWAICOLOR_LV_LO_CT_LO =
    ctrl->all_result[IDXCACHE_VALTYPE_LOWERLV_LOWERCT]->
          idxBase[EModuleDB_FW_AICOLOR];
  p_out->INDEX_FWAICOLOR_LV_LO_CT_UP =
    ctrl->all_result[IDXCACHE_VALTYPE_LOWERLV_UPPERCT]->
          idxBase[EModuleDB_FW_AICOLOR];
  p_out->INDEX_FWAICOLOR_LV_UP_CT_LO =
    ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_LOWERCT]->
          idxBase[EModuleDB_FW_AICOLOR];
  p_out->INDEX_FWAICOLOR_LV_UP_CT_UP =
    ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_UPPERCT]->
          idxBase[EModuleDB_FW_AICOLOR];

  const auto AiColor_DB =
    reinterpret_cast<IspGroupType_CSMC::AiColorParam_DBType*>(
      getTuning_Current<EModuleDB_AICOLOR_PARAM>(
        &m_idxmgr, stage, this, ctrl,
        sizeof(IspGroupType_CSMC::AiColorParam_DBType)));
  if (!AiColor_DB) {
    HAL_LLSUD1("AiColorParam_DBType fail");
    return -EINVAL;
  }
  p_out->aicolorparam_Param_Current = AiColor_DB;
  p_out->INDEX_AICOLOR_PARAM =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
        ->idxBase[EModuleDB_AICOLOR_PARAM];

  DYNAMIC_KEY_GROUP& group_idx =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
        ->group_idx[EModuleDB_AICOLOR_PARAM];

  p_out->UPPER_CT = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_CT, group_idx.ctGroup,
                      ctrl->base->int_sys_info.idx_ct_u));
  p_out->LOWER_CT = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_CT, group_idx.ctGroup,
                      ctrl->base->int_sys_info.idx_ct_l));
  p_out->UPPER_LV = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_LV, group_idx.lvGroup,
                      ctrl->base->int_sys_info.idx_lv_u));
  p_out->LOWER_LV = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_LV, group_idx.lvGroup,
                      ctrl->base->int_sys_info.idx_lv_l));

  return 0;
}


//
// IspGroupType_CSMCS
//
template <>
int TuningDataProvider::readData<IspGroupType_CSMCS,
                                 IspGroupType_CSMCS::DBType>(
    IspGroupType_CSMCS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_CSMCS::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  const auto FwAiCS_DB_ByCTLV = getTuning_LvCt_db<EModuleDB_FW_AICS>(
    &m_idxmgr, stage, this, ctrl,
    sizeof(IspGroupType_CSMCS::FwAics_DBType));
  const auto tuningLL =
    reinterpret_cast<IspGroupType_CSMCS::FwAics_DBType*>(
      std::get<TupleIdx_LL>(FwAiCS_DB_ByCTLV));
  const auto tuningUU =
    reinterpret_cast<IspGroupType_CSMCS::FwAics_DBType*>(
      std::get<TupleIdx_UU>(FwAiCS_DB_ByCTLV));
  const auto tuningLU =
    reinterpret_cast<IspGroupType_CSMCS::FwAics_DBType*>(
      std::get<TupleIdx_LU>(FwAiCS_DB_ByCTLV));
  const auto tuningUL =
    reinterpret_cast<IspGroupType_CSMCS::FwAics_DBType*>(
      std::get<TupleIdx_UL>(FwAiCS_DB_ByCTLV));
  if (!tuningLL || !tuningUU || !tuningLU || !tuningUL) {
    HAL_LLSUD1("FwAics_DBType fail");
    return -EINVAL;
  }
  p_out->fwaics_Param_LL = tuningLL;
  p_out->fwaics_Param_UU = tuningUU;
  p_out->fwaics_Param_LU = tuningLU;
  p_out->fwaics_Param_UL = tuningUL;
  p_out->INDEX_FWAICS_LV_LO_CT_LO =
    ctrl->all_result[IDXCACHE_VALTYPE_LOWERLV_LOWERCT]->
          idxBase[EModuleDB_FW_AICS];
  p_out->INDEX_FWAICS_LV_LO_CT_UP =
    ctrl->all_result[IDXCACHE_VALTYPE_LOWERLV_UPPERCT]->
          idxBase[EModuleDB_FW_AICS];
  p_out->INDEX_FWAICS_LV_UP_CT_LO =
    ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_LOWERCT]->
          idxBase[EModuleDB_FW_AICS];
  p_out->INDEX_FWAICS_LV_UP_CT_UP =
    ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_UPPERCT]->
          idxBase[EModuleDB_FW_AICS];

  const auto Csmcs_DB =
    reinterpret_cast<IspGroupType_CSMCS::Csmcs_DBType*>(
      getTuning_Current<EModuleDB_CSMCS>(
        &m_idxmgr, stage, this, ctrl,
        sizeof(IspGroupType_CSMCS::Csmcs_DBType)));
  if (!Csmcs_DB) {
    HAL_LLSUD1("Csmcs_DBType fail");
    return -EINVAL;
  }
  p_out->csmcs_Param_Current = Csmcs_DB;
  p_out->INDEX_CSMCS =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->idxBase[EModuleDB_CSMCS];

  const auto AicsParam_DB =
    reinterpret_cast<IspGroupType_CSMCS::AicsParam_DBType*>(
      getTuning_Current<EModuleDB_AICS_PARAM>(
        &m_idxmgr, stage, this, ctrl,
        sizeof(IspGroupType_CSMCS::AicsParam_DBType)));
  if (!AicsParam_DB) {
    HAL_LLSUD1("AicsParam_DBType fail");
    return -EINVAL;
  }
  p_out->aicsparam_Param_Current = AicsParam_DB;
  p_out->INDEX_AICS_PARAM =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->idxBase[EModuleDB_AICS_PARAM];

  const auto AiColorParam_DB =
    reinterpret_cast<IspGroupType_CSMCS::AiColorParam_DBType*>(
      getTuning_Current<EModuleDB_AICOLOR_PARAM>(
        &m_idxmgr, stage, this, ctrl,
        sizeof(IspGroupType_CSMCS::AiColorParam_DBType)));
  if (!AiColorParam_DB) {
    HAL_LLSUD1("AiColorParam_DBType fail");
    return -EINVAL;
  }
  p_out->aicolorparam_Param_Current = AiColorParam_DB;
  p_out->INDEX_AICOLOR_PARAM =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
        ->idxBase[EModuleDB_AICOLOR_PARAM];

  DYNAMIC_KEY_GROUP& group_idx =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
        ->group_idx[EModuleDB_AICOLOR_PARAM];

  p_out->UPPER_CT = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_CT, group_idx.ctGroup,
                      ctrl->base->int_sys_info.idx_ct_u));
  p_out->LOWER_CT = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_CT, group_idx.ctGroup,
                      ctrl->base->int_sys_info.idx_ct_l));
  p_out->UPPER_LV = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_LV, group_idx.lvGroup,
                      ctrl->base->int_sys_info.idx_lv_u));
  p_out->LOWER_LV = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_LV, group_idx.lvGroup,
                      ctrl->base->int_sys_info.idx_lv_l));

  return 0;
}


//
// IspGroupType_TNC
//
template <>
int TuningDataProvider::readData<IspGroupType_TNC,
  IspGroupType_TNC::tnchfe_DBType>(
    IspGroupType_TNC::tnchfe_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_TNC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  tuning_provider_params fw_mm_params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_TNC_HFE,
    .data_size = sizeof(IspGroupType_TNC::tnchfe_DBType),
  };
  get_tuning_data(fw_mm_params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_TNC,
  IspGroupType_TNC::tnchfr_DBType>(
    IspGroupType_TNC::tnchfr_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_TNC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  tuning_provider_params fw_mm_params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_TNC_HFR,
    .data_size = sizeof(IspGroupType_TNC::tnchfr_DBType),
  };
  get_tuning_data(fw_mm_params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_TNC,
  IspGroupType_TNC::color_DBType>(
    IspGroupType_TNC::color_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_TNC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  /*
  typedef struct {
    isp_fdcolor_Param* FD_COLOR;            // FD color param
    isp_c3dlut_Param* C3D_TBL;              // HW C3D table
    isp_color_Param* COLOR_TBL;             // HW color param
    isp_fwcolor_Param* FW_COLOR_ENG;        // FW color enginge param
    isp_fwcolorsat_Param* FW_COLORSAT_ENG;  // FW color_sat enginge param
    isp_fwlmc_Param* FW_LMC_ENG;            // FW LMC engine param
  } ISP_DB_COLOR_STRUCT;

  typedef struct{
     MUINT32 u4UpperCT;                       // Upper CT
     MUINT32 u4LowerCT;                       // Lower CT
     MINT32 i4UpperLV;                        // Upper LV
     MINT32 i4LowerLV;                        // Lower LC
     ISP_DB_COLOR_STRUCT  PARAM_LL;
     ISP_DB_COLOR_STRUCT  PARAM_UU;
     ISP_DB_COLOR_STRUCT  PARAM_LU;
     ISP_DB_COLOR_STRUCT  PARAM_UL;
     isp_colorparam_Param* const Para_Color;
  } ISP_COLOW_FW_FUNCTION_DB_PARAM_T;

  */

  const auto FW_COLOR_ENG_TuningByCTLV = getTuning_LvCt_db<EModuleDB_FW_COLOR>(
      &m_idxmgr, stage, this, ctrl,
      sizeof(IspGroupType_TNC::FW_COLOR_ENG_DBType));
  const auto tuningLLFwColorEng =
      reinterpret_cast<IspGroupType_TNC::FW_COLOR_ENG_DBType*>(
          std::get<TupleIdx_LL>(FW_COLOR_ENG_TuningByCTLV));
  const auto tuningUUFwColorEng =
      reinterpret_cast<IspGroupType_TNC::FW_COLOR_ENG_DBType*>(
          std::get<TupleIdx_UU>(FW_COLOR_ENG_TuningByCTLV));
  const auto tuningLUFwColorEng =
      reinterpret_cast<IspGroupType_TNC::FW_COLOR_ENG_DBType*>(
          std::get<TupleIdx_LU>(FW_COLOR_ENG_TuningByCTLV));
  const auto tuningULFwColorEng =
      reinterpret_cast<IspGroupType_TNC::FW_COLOR_ENG_DBType*>(
          std::get<TupleIdx_UL>(FW_COLOR_ENG_TuningByCTLV));
  if (!tuningLLFwColorEng || !tuningUUFwColorEng || !tuningLUFwColorEng ||
      !tuningULFwColorEng) {
    HAL_LLSUD1("FW_COLOR_ENG_DBType fail");
    return -EINVAL;
  }

  p_out->PARAM_LL.FW_COLOR_ENG = tuningLLFwColorEng;
  p_out->PARAM_UU.FW_COLOR_ENG = tuningUUFwColorEng;
  p_out->PARAM_LU.FW_COLOR_ENG = tuningLUFwColorEng;
  p_out->PARAM_UL.FW_COLOR_ENG = tuningULFwColorEng;

  const auto FW_COLOR_SAT_TuningByCTLV =
      getTuning_LvCt_db<EModuleDB_FW_COLOR_SAT>(
          &m_idxmgr, stage, this, ctrl,
          sizeof(IspGroupType_TNC::FW_COLORSAT_ENG_DBType));
  const auto tuningLLFwColorSat =
      reinterpret_cast<IspGroupType_TNC::FW_COLORSAT_ENG_DBType*>(
          std::get<TupleIdx_LL>(FW_COLOR_SAT_TuningByCTLV));
  const auto tuningUUFwColorSat =
      reinterpret_cast<IspGroupType_TNC::FW_COLORSAT_ENG_DBType*>(
          std::get<TupleIdx_UU>(FW_COLOR_SAT_TuningByCTLV));
  const auto tuningLUFwColorSat =
      reinterpret_cast<IspGroupType_TNC::FW_COLORSAT_ENG_DBType*>(
          std::get<TupleIdx_LU>(FW_COLOR_SAT_TuningByCTLV));
  const auto tuningULFwColorSat =
      reinterpret_cast<IspGroupType_TNC::FW_COLORSAT_ENG_DBType*>(
          std::get<TupleIdx_UL>(FW_COLOR_SAT_TuningByCTLV));
  if (!tuningLLFwColorSat || !tuningUUFwColorSat || !tuningLUFwColorSat ||
      !tuningULFwColorSat) {
    HAL_LLSUD1("FW_COLORSAT_ENG_DBType fail");
    return -EINVAL;
  }

  p_out->PARAM_LL.FW_COLORSAT_ENG = tuningLLFwColorSat;
  p_out->PARAM_UU.FW_COLORSAT_ENG = tuningUUFwColorSat;
  p_out->PARAM_LU.FW_COLORSAT_ENG = tuningLUFwColorSat;
  p_out->PARAM_UL.FW_COLORSAT_ENG = tuningULFwColorSat;



  DYNAMIC_KEY_GROUP& group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
          ->group_idx[EModuleDB_FW_COLOR];

  p_out->u4UpperCT = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_CT, group_idx.ctGroup,
                      ctrl->base->int_sys_info.idx_ct_u));
  p_out->u4LowerCT = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_CT, group_idx.ctGroup,
                      ctrl->base->int_sys_info.idx_ct_l));
  p_out->i4UpperLV = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_LV, group_idx.lvGroup,
                      ctrl->base->int_sys_info.idx_lv_u));
  p_out->i4LowerLV = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_LV, group_idx.lvGroup,
                      ctrl->base->int_sys_info.idx_lv_l));

  const auto ptr_current =
      reinterpret_cast<IspGroupType_TNC::COLOR_PARAM_DBType*>(
          getTuning_Current<EModuleDB_COLOR_PARAM>(
              &m_idxmgr, stage, this, ctrl,
              sizeof(IspGroupType_TNC::COLOR_PARAM_DBType)));
  if (!ptr_current) {
    HAL_LLSUD1("COLOR_PARAM_DBType fail");
    return -EINVAL;
  }

  p_out->Para_Color = ptr_current;
  return 0;
}

//
// IspGroupType_TNR
//
template <>
int TuningDataProvider::readData<IspGroupType_TNR, IspGroupType_TNR::DBType>(
    IspGroupType_TNR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_TNR::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  SW_TNR_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_SW_TNR, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_SW_TNR,
    .data_size = sizeof(IspGroupType_TNR::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_SWMCNR
//
template <>
int TuningDataProvider::readData<IspGroupType_SWMCNR,
                                 IspGroupType_SWMCNR::DBType>(
    IspGroupType_SWMCNR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_SWMCNR::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_SW_MCNR,
    .data_size = sizeof(IspGroupType_SWMCNR::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_ME
//
template <>
int TuningDataProvider::readData<IspGroupType_ME, IspGroupType_ME::DBType>(
    IspGroupType_ME::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_ME::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_ME_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_ME, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_FW_ME,
    .data_size = sizeof(IspGroupType_ME::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_ME_CFG_BI,
                                 IspGroupType_ME_CFG_BI::DBType>(
    IspGroupType_ME_CFG_BI::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_ME_CFG_BI::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_ME_CFG_BI_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_ME_CFG_BI, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_FW_ME_CFG_BI,
    .data_size = sizeof(IspGroupType_ME_CFG_BI::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_ME_CFG_BS,
                                 IspGroupType_ME_CFG_BS::DBType>(
    IspGroupType_ME_CFG_BS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_ME_CFG_BS::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_FW_ME_CFG_BS,
    .data_size = sizeof(IspGroupType_ME_CFG_BS::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_MM, IspGroupType_MM::fwmm_DBType>(
    IspGroupType_MM::fwmm_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MM::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_MM_history* fw_mm_history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_MM, &fw_mm_history, ctrl->base->tripodOutput);

  tuning_provider_params fw_mm_params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_FW_MM,
    .data_size = sizeof(IspGroupType_MM::fwmm_DBType),
    .tuning_history = static_cast<void*>(fw_mm_history),
  };
  get_tuning_data(fw_mm_params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_MM, IspGroupType_MM::hwmm_DBType>(
    IspGroupType_MM::hwmm_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MM::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  HW_MM_history* hw_mm_history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MEMM, &hw_mm_history, ctrl->base->tripodOutput);

  tuning_provider_params hw_mm_params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_MEMM,
    .data_size = sizeof(IspGroupType_MM::hwmm_DBType),
    .tuning_history = static_cast<void*>(hw_mm_history),
  };
  get_tuning_data(hw_mm_params, ctrl, stage, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_IC_GYRO,
  IspGroupType_IC_GYRO::DBType>(
    IspGroupType_IC_GYRO::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MM::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);

  tuning_provider_params icgyro_params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_FW_ICGYRO,
    .data_size = sizeof(IspGroupType_IC_GYRO::DBType),
    .tuning_history = nullptr,
  };
  get_tuning_data(icgyro_params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_ME_TCY
//
template <>
int TuningDataProvider::readData<IspGroupType_ME_TCY,
                                 IspGroupType_ME_TCY::DBType>(
    IspGroupType_ME_TCY::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& /* qry */,
    NSIspTuning::IDXCACHE_STAGE /* stage */) {
  const int data_size = sizeof(IspGroupType_ME_TCY::DBType);
  NSIspTuning::EModuleDB_T module = EModuleDB_FW_ME_TCY;
  NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO qry_with_sys_info = {};
  getLatestMappingInfo(qry_with_sys_info);

  readDataForFeature(reinterpret_cast<void*>(p_out), data_size, module,
                     qry_with_sys_info);

  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
    "[%s] ME TCY DB interpolation module(%d), data_size(%d), p_out(%p)",
    __FUNCTION__, module, data_size, p_out);

  return 0;
}

//
// IspGroupType_TSFS
//
template <>
int TuningDataProvider::readData<IspGroupType_TSFS, IspGroupType_TSFS::DBType>(
    IspGroupType_TSFS::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_TSFS::SubGroupId /* sgid */,
    IspBlockControl* /* ctrl */) {
  return 0;
}

//
// IspGroupType_MSYUV_MSSNR
//
template <>
int TuningDataProvider::readData<IspGroupType_MSYUV_MSSNR,
                                 IspGroupType_MSYUV_MSSNR::DBType>(
    IspGroupType_MSYUV_MSSNR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MSYUV_MSSNR::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSSNR_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSSNR, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_MSYUV_MSSNR,
    .data_size = sizeof(IspGroupType_MSYUV_MSSNR::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_MSYUV_MSSNRS
//
template <>
int TuningDataProvider::readData<IspGroupType_MSYUV_MSSNRS,
                                 IspGroupType_MSYUV_MSSNRS::DBType>(
    IspGroupType_MSYUV_MSSNRS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MSYUV_MSSNRS::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSSNRS_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSSNRS, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_MSYUV_MSSNRS,
    .data_size = sizeof(IspGroupType_MSYUV_MSSNRS::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_MSYUV_MSCNR
//
template <>
int TuningDataProvider::readData<IspGroupType_MSYUV_MSCNR,
                                 IspGroupType_MSYUV_MSCNR::DBType>(
    IspGroupType_MSYUV_MSCNR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MSYUV_MSCNR::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSCNR_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSCNR, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_MSYUV_MSCNR,
    .data_size = sizeof(IspGroupType_MSYUV_MSCNR::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_MSYUV_MSABF
//
template <>
int TuningDataProvider::readData<IspGroupType_MSYUV_MSABF,
                                 IspGroupType_MSYUV_MSABF::DBType>(
    IspGroupType_MSYUV_MSABF::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MSYUV_MSABF::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSABF_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSABF, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_MSYUV_MSABF,
    .data_size = sizeof(IspGroupType_MSYUV_MSABF::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_MSYUV_MSCNT
//
template <>
int TuningDataProvider::readData<IspGroupType_MSYUV_MSCNT,
                                 IspGroupType_MSYUV_MSCNT::DBType>(
    IspGroupType_MSYUV_MSCNT::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MSYUV_MSCNT::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSCNT_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSCNT, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_MSYUV_MSCNT,
    .data_size = sizeof(IspGroupType_MSYUV_MSCNT::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_MSYUV_EE
//
template <>
int TuningDataProvider::readData<IspGroupType_MSYUV_EE,
                                 IspGroupType_MSYUV_EE::DBType>(
    IspGroupType_MSYUV_EE::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MSYUV_EE::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSEE_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSEE, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_MSYUV_MSEE,
    .data_size = sizeof(IspGroupType_MSYUV_EE::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_SLK
//
template <>
int TuningDataProvider::readData<IspGroupType_SLK, IspGroupType_SLK::DBType>(
    IspGroupType_SLK::DBType* /* p_out */,
    NSIspTuning::IDXCACHE_STAGE /* stage */,
    IspGroupType_SLK::SubGroupId /* sgid */,
    IspBlockControl* /* ctrl */) {
  return 0;
}

//
// IspGroupType_TCC
//
template <>
int TuningDataProvider::readData<IspGroupType_TCC, IspGroupType_TCC::DBType>(
    IspGroupType_TCC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_TCC::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_TCC,
    .data_size = sizeof(IspGroupType_TCC::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);

  return 0;
}

//
// IspGroupType_DRZ8T
//
template <>
int TuningDataProvider::readData<IspGroupType_DRZ8T,
                                 IspGroupType_DRZ8T::DBType>(
    IspGroupType_DRZ8T::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DRZ8T::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_DRZ8T_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DRZ8T, &history, ctrl->base->tripodOutput);

  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO_ZOOM,
    .db_module = EModuleDB_DRZ8T,
    .data_size = sizeof(IspGroupType_DRZ8T::DBType),
    .tuning_history = static_cast<void*>(history),
  };
  get_tuning_data(params, ctrl, stage, p_out);


  return 0;
}

//
// IspGroupType_URZ6T
//
template <>
int TuningDataProvider::readData<IspGroupType_URZ6T,
                                 IspGroupType_URZ6T::DBType>(
    IspGroupType_URZ6T::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_URZ6T::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_URZ6T_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_URZ6T, &history, ctrl->base->tripodOutput);

  uint32_t ClearZoom_Ratio = 100;

  switch (sgid) {
    case IspGroupType_URZ6T::SubGroupId_P1A:
      if (ctrl->all_pq_info.port_info[0].is_valid) {
        ClearZoom_Ratio = ctrl->all_pq_info.port_info[0].ratio;
      } else {
        HAL_LLSUE1("invalid PQInfo sgid(%d)", sgid);
        return 0;
      }
      break;
    case IspGroupType_URZ6T::SubGroupId_P1B:
      if (ctrl->all_pq_info.port_info[1].is_valid) {
        ClearZoom_Ratio = ctrl->all_pq_info.port_info[1].ratio;
      } else {
        HAL_LLSUE1("invalid PQInfo sgid(%d)", sgid);
        return 0;
      }
      break;
    default:
      return -EINVAL;
  }

  get_all_ISP_Ratio_IDX(stage, *ctrl, ClearZoom_Ratio);

  if (m_i4DbCheckLogEn) {
    std::string ratio_log = "";
    for (int group_idx = 0;
         group_idx < NVRAM_ISP_REGS_RATIO_GROUP_NUM; group_idx++) {
      ratio_log +=
        "eIdx_Ratio_" + std::to_string(group_idx) + ":" +
          std::to_string(stage == NSIspTuning::IDXCACHE_STAGE_P1 ?
              ctrl->base->
                rMapping_Info_with_sys_info.mapping_info.eRatio[group_idx] :
              ctrl->base_imgsys->
                rMapping_Info_with_sys_info.mapping_info.eRatio[group_idx]) +
              " ";
    }

    HAL_LLSUD1("[CAT][ISP][DB_CHECK][URZ6T] magic_num:%lu "
               "ClearZoom_Ratio:%d %s",
               ctrl->base->u8Id, ClearZoom_Ratio, ratio_log.c_str());
  }

  const auto tuningByIsoRatio = getTuning_ISORatio_db<EModuleDB_URZ6T>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_URZ6T::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_URZ6T::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoRatio));
  const auto tuningUU = reinterpret_cast<IspGroupType_URZ6T::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoRatio));
  const auto tuningLU = reinterpret_cast<IspGroupType_URZ6T::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoRatio));
  const auto tuningUL = reinterpret_cast<IspGroupType_URZ6T::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoRatio));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    HAL_LLSUE1("get URZ6T tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_URZ6T>();

  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.urz6t_apply_log", 0);

  for (int group_idx = 0;
       group_idx < NVRAM_ISP_REGS_RATIO_GROUP_NUM; group_idx++) {
    HAL_LLSUD2_IF(logEnable,
        "URZ6T ClearZoom_Ratio(%d) GROUP_IDX(%d) "
        "eint_sys_info.idx_ratio_u(%d) eint_sys_info.idx_ratio_l(%d) "
        "Ratio_Env_U(%d) Ratio_Env_L(%d)",
        ClearZoom_Ratio, group_idx,
        ctrl->base->int_sys_info.idx_ratio_u[group_idx],
        ctrl->base->int_sys_info.idx_ratio_l[group_idx],
        m_all_interval.Ratio_Env[group_idx][
            ctrl->base->int_sys_info.idx_ratio_u[group_idx]],
        m_all_interval.Ratio_Env[group_idx][
            ctrl->base->int_sys_info.idx_ratio_l[group_idx]]);
  }

  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr, ctrl, stage);
  DYNAMIC_KEY_GROUP& group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->group_idx[EModuleDB_URZ6T];

  IspGroupType_URZ6T::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealRatio = ClearZoom_Ratio,
    .u4UpperISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                    EDim_ISO, group_idx.isoGroup,
                    ctrl->base->int_sys_info.idx_iso_u)),
    .u4LowerISO = static_cast<uint32_t>(m_all_interval.get_env_value(
                    EDim_ISO, group_idx.isoGroup,
                    ctrl->base->int_sys_info.idx_iso_l)),
    .u4UpperRatio = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_Ratio, group_idx.ratioGroup,
                      ctrl->base->int_sys_info.idx_ratio_u)),
    .u4LowerRatio = static_cast<uint32_t>(m_all_interval.get_env_value(
                      EDim_Ratio, group_idx.ratioGroup,
                      ctrl->base->int_sys_info.idx_ratio_l)),
    .Upper_Iso_Lower_Ratio = tuningUL,
    .Lower_Iso_Lower_Ratio = tuningLL,
    .Upper_Iso_Upper_Ratio = tuningUU,
    .Lower_Iso_Upper_Ratio = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
    .is_p1 = (stage == IDXCACHE_STAGE_P1),
  };

  ISP_INTERPOLATION(EModuleDB_URZ6T, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_DFE
//
template <>
int TuningDataProvider::readData<IspGroupType_DFE, IspGroupType_DFE::DBType>(
    IspGroupType_DFE::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DFE::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_DFE,
    .data_size = sizeof(IspGroupType_DFE::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);
  return 0;
}

// IspGroupType_FM
//
template <>
int TuningDataProvider::readData<IspGroupType_FM, IspGroupType_FM::DBType>(
    IspGroupType_FM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FM::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  // FM
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_FM,
    .data_size = sizeof(IspGroupType_FM::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);
  return 0;
}

//
// IspGroupType_CBN
//
template <>
int TuningDataProvider::readData<IspGroupType_CBN,
                                 IspGroupType_CBN::DBType>(
    IspGroupType_CBN::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_CBN::SubGroupId /* sgid */,
    IspBlockControl* ctrl) {
  // CBN
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_CBN,
    .data_size = sizeof(IspGroupType_CBN::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);
  return 0;
}

//
// IspGroupType_FBW
//
template <>
int TuningDataProvider::readData<IspGroupType_FBW, IspGroupType_FBW::DBType>(
    IspGroupType_FBW::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FBW::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  // FBW
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_CURRENT,
    .db_module = EModuleDB_FBW,
    .data_size = sizeof(IspGroupType_FBW::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);
  return 0;
}

//
// IspGroupType_QMLS
//
template <>
int TuningDataProvider::readData<IspGroupType_QMLS, IspGroupType_QMLS::DBType>(
    IspGroupType_QMLS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_QMLS::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  // QMLS
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO,
    .db_module = EModuleDB_QMLS,
    .data_size = sizeof(IspGroupType_QMLS::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);
  return 0;
}

//
// IspGroupType_HDQMLS
//
template <>
int TuningDataProvider::readData<IspGroupType_HDQMLS,
                                 IspGroupType_HDQMLS::DBType>(
    IspGroupType_HDQMLS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_HDQMLS::SubGroupId /* gid */,
    IspBlockControl* ctrl) {
  // HDQMLS
  tuning_provider_params params = {
    .int_type = INTERPOLATION_TYPE_ISO,
    .db_module = EModuleDB_HDQMLS,
    .data_size = sizeof(IspGroupType_HDQMLS::DBType),
  };
  get_tuning_data(params, ctrl, stage, p_out);
  return 0;
}

void TuningDataProvider::get_module_tuning(
    EModuleDB_T module,
    const std::shared_ptr<AllModuleQueryResult>& allresult,
    void** param,
    int param_size) {
  if (m_debugEnable & DATA_PROVIDER_LOG_MODULE_INDEX) {
    auto converter = MappinginfoConverter::createInstance();
    HAL_LLSUD1("get module(%d)(%s) tuning with idx(%d)",
               module, converter->factorToStringModule(module),
               allresult->idxBase[module]);
  }

  m_tuning_db_handler->get_module_tuning(
                            module, allresult->idxBase[module],
                            param, param_size);

  return;
}

void TuningDataProvider::fwAlgoCalculateTripod(IspBlockControl& ctrl,
                                               EAction_T action) {
  int32_t tripod_en = mtk::isphal::GET_PROP("vendor.debug.isp.tripod_en", 1);
  const bool isTripodOff =
    (ctrl.base->aov_mode && ctrl.base->aov_partial_config) ||
    (NSIspTuning::EAction_Capture == action) || (tripod_en == 0) ||
    (ctrl.base->isGyroMvValid == false);
  if (isTripodOff) {
    ctrl.base->tripodOutput.tripod_flag = false;
    ctrl.base->tripodOutput.smooth_flag = false;
    ctrl.base->tripodOutput.storeMeta_flag = false;
    ctrl.base->tripodOutput.alpha = 0.0;
    HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "Tripod off: aov_mode(%d), "
      "aov_partial_config(%d), action(%d), tripod_en(%d), isGyroMvValid(%d)",
      ctrl.base->aov_mode, ctrl.base->aov_partial_config, action, tripod_en,
      ctrl.base->isGyroMvValid);
    return;
  }

  intptr_t ptr = ctrl.base->sensor_gyro_status.getVa();
  if (!ptr) {
    HAL_LLSUE1("ctrl.base->sensor_gyro_status.getVa() is null");
    return;
  }
  FW_TRP_GYRO_INFO fw_gyto_info = {
    .mv = reinterpret_cast<MUINT8*>(ptr),
    .mvWidth = ctrl.base->mvWidth,
    .mvHeight = ctrl.base->mvHeight,
  };

  const bool nullCheckPass = fw_gyto_info.mv && m_pIspFWTRP &&
    (ctrl.base->mvWidth != 0) && (ctrl.base->mvHeight != 0);
  if (nullCheckPass) {
    fwtrp_system_info system_info = {
      .magicNum = static_cast<uint32_t>(ctrl.base->u8Id),
      .mock_en = ctrl.base->mock_camsys,
    };

    isp_fwtrp_Param db_fwtrp;
    getFwTrpDB(ctrl.base->rMapping_Info_with_sys_info.mapping_info, &db_fwtrp);

    FW_TRP_EXIF* pExif = nullptr;
    if (sizeof(ctrl.base->tripod_exif) >= sizeof(FW_TRP_EXIF)) {
      pExif = reinterpret_cast<FW_TRP_EXIF*>(ctrl.base->tripod_exif.data());
    } else {
      HAL_LLSUE1("Exif size mismatch: tripod_exif.size(%lu), "
        "sizeof(FW_TRP_EXIF)(%lu)",
        sizeof(ctrl.base->tripod_exif), sizeof(FW_TRP_EXIF));
    }

    TRP_SET_PROC_INFO_STRUCT tripodProcInfo = {
      .gyro_info = fw_gyto_info,
      .pNVRAM_FWTRP = &db_fwtrp,
      .pfwtrp_system_info = &system_info,
      .pEXIF = pExif,
    };

    INdd* ndd = INdd::getInstance();
    if (ndd && ndd->is_enable_ndd()) {
      HAL_LLSUD1("NDD category(%d), stage(%d), sensorId(%d)",
        ctrl.base->rNdd_info.ndd_category,
        ctrl.base->rNdd_info.ndd_data.stage,
        ctrl.base->rNdd_info.ndd_data.sensorId);
      NddData ndd_data = ctrl.base->rNdd_info.ndd_data;
      ndd_data.stage =
        ctrl.base->rMapping_Info_with_sys_info.mapping_info.eStage;
      ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
        ctrl.base->sr_para.decision_param.staticInfo.sensorId);
      HAL_LLSUD1("update stage(%d), sensorId(%d)",
                 ndd_data.stage, ndd_data.sensorId);

      void* buffer = reinterpret_cast<void*>(fw_gyto_info.mv);
      int size = ctrl.base->sensor_gyro_status.getBufferSize();
      ndd_data.width = ctrl.base->mvWidth;
      ndd_data.height = ctrl.base->mvHeight;
      ndd_data.bitResultion =
        (size / (ndd_data.width * ndd_data.height)) << 2;
      ndd->submit_request(ctrl.base->rNdd_info.ndd_category,
                          eModule::kGYRO_MV,
                          ndd_data, buffer, size);
    }

    HAL_LLSUD2_IF(m_debugEnable,
      "tripodProcInfo: mv(%p), mvWidth(%d), mvHeight(%d)",
      tripodProcInfo.gyro_info.mv,
      tripodProcInfo.gyro_info.mvWidth, tripodProcInfo.gyro_info.mvHeight);

    m_pIspFWTRP->fwtrp_core(tripodProcInfo);

    ctrl.base->tripodOutput.tripod_flag = tripodProcInfo.status.tripod_flag;
    ctrl.base->tripodOutput.smooth_flag = tripodProcInfo.status.smooth_flag;
    ctrl.base->tripodOutput.storeMeta_flag =
      tripodProcInfo.status.storeMeta_flag;
    ctrl.base->tripodOutput.alpha = tripodProcInfo.status.alpha;
    ctrl.base->tripod_max_gyro_mv = pExif->max_gyro_mv;

    HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
      "magicNum(%d), mock_en(%d), "
      "tripod_flag(%d), smooth_flag(%d), storeMeta_flag(%d), alpha(%f), "
      "mvWidth(%d), mvHeight(%d), *u32_mv(%x), exif(%p, %lu, %lu), "
      "max_gyro_mv(%d)",
      system_info.magicNum, system_info.mock_en,
      tripodProcInfo.status.tripod_flag, ctrl.base->tripodOutput.smooth_flag,
      ctrl.base->tripodOutput.storeMeta_flag, ctrl.base->tripodOutput.alpha,
      ctrl.base->mvWidth, ctrl.base->mvHeight,
      *reinterpret_cast<uint32_t*>(fw_gyto_info.mv),
      pExif, sizeof(ctrl.base->tripod_exif), sizeof(FW_TRP_EXIF),
      pExif->max_gyro_mv);
  } else {
    ctrl.base->tripodOutput.tripod_flag = false;
    ctrl.base->tripodOutput.smooth_flag = false;
    ctrl.base->tripodOutput.storeMeta_flag = false;
    ctrl.base->tripodOutput.alpha = 0.0;
    HAL_LLSUE1("Wrong tripod mv(%p), m_pIspFWTRP(%p), mvWidth(%d), "
      "mvHeight(%d), turn tripod off",
      fw_gyto_info.mv, m_pIspFWTRP, ctrl.base->mvWidth, ctrl.base->mvHeight);
  }
  return;
}

void TuningDataProvider::getFwTrpDB(
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info,
    isp_fwtrp_Param* p_db_fwtrp) {
  NSIspTuning::EModuleDB_T module = EModuleDB_FW_TRP;
  void* dbptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(rMapping_Info, allresult);
  write_scenario_data_for_feature(rMapping_Info, allresult, module);
  get_module_tuning(module, allresult, &dbptr,
                    sizeof(isp_fwtrp_Param));
  memcpy(reinterpret_cast<void*>(p_db_fwtrp), dbptr,
         sizeof(isp_fwtrp_Param));
}

NSIspTuning::CAM_IDX_QRY_COMB_ISP7& TuningDataProvider::getMappingInfoByStage(
    IspBlockControl* ctrl, NSIspTuning::IDXCACHE_STAGE stage) {
  return (stage == NSIspTuning::IDXCACHE_STAGE_P1)
           ? *reinterpret_cast<NSIspTuning::CAM_IDX_QRY_COMB_ISP7*>(
               &(ctrl->base->rMapping_Info_with_sys_info.mapping_info))
           : *reinterpret_cast<NSIspTuning::CAM_IDX_QRY_COMB_ISP7*>(
               &(ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info));
}

std::string TuningDataProvider::getAovDBPath() {
  std::string aov_db_path = "";
  std::string sensorName = "";
  std::string ab_aov_tuning_db_base_path
    (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
      AOV_TUNING_DB_BASE_PATH);
  std::string ab_aov_isp_info_db_path
    (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
      AOV_ISP_INFO_DB_PATH);

  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  if (pHalSensorList) {
    auto pName = pHalSensorList->queryDriverName(m_sensor_index);
    sensorName = (pName) ? pName : "";
    size_t prefixPos = sensorName.find(SENSOR_DRVNAME_PREFIX);
    if (prefixPos != std::string::npos) {
      sensorName.erase(prefixPos, SENSOR_DRVNAME_PREFIX.length());
    }
    for (auto& _c : sensorName)
      _c = tolower(_c);
  } else {
    HAL_LLSUE1("[%s] pHalSensorList is NULL", __FUNCTION__);
  }

  HAL_LLSUD2_IF(m_debugEnable, "sensorName(%s) m_sensor_index(%lu)",
                sensorName.c_str(), m_sensor_index);

  sqlitemod_SQLTable tbl_info = {};
  // get default sensor or current sensor DB
  std::string sql_cmd = std::string(SENSOR_MAP_SQL) +
                        " WHERE SensorName=\"" + sensorName +
                        "\" OR SensorName=\"" + DEFAULT_SENSOR_NAME + "\"";
  /*
  SELECT
    SensorName, DBName
  FROM
    db_SensorDBMap
  WHERE
    SensorName="XXX" OR SensorName="default_sensor"
  */

  sqlitemod_SQLCHandle* handle_isp_info = nullptr;
  int err = sqlitemod_sqlchandle_allocate(&handle_isp_info,
                                          ab_aov_isp_info_db_path.c_str());
  if (err) {
    HAL_LLSUE1("[%s] db allocate fail err(%d) path(%s)",
                   __FUNCTION__, err, ab_aov_isp_info_db_path.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL(
      "TuningDataProvider - ISP_info Cannot Allocate\n");
  }

  err = sqlitemod_sqlchandle_execute(handle_isp_info, sql_cmd.c_str(),
                                     &tbl_info);
  if (err) {
    HAL_LLSUE1("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
               err, sql_cmd.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL(
      "TuningDataProvider - SnesorDBMap Query Fail\n");
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  for (int i = 0; i < rows; i++) {
    std::string _sensorName = tbl_info.data[i * cols + 0].data;
    std::string _DBName = tbl_info.data[i * cols + 1].data;

    HAL_LLSUD2_IF(m_debugEnable,
                  "sensor_DB_map_info: i(%d) _sensorName(%s) _DBName(%s)",
                  i, _sensorName.c_str(), _DBName.c_str());

    if (sensorName.compare(_sensorName) == 0) {
      aov_db_path = ab_aov_tuning_db_base_path + _DBName;
      break;
    } else if (_sensorName.compare(DEFAULT_SENSOR_NAME) == 0) {
      aov_db_path = ab_aov_tuning_db_base_path + _DBName;
    }
  }

  HAL_LLSUD2_IF(m_debugEnable, "aov_db_path(%s)", aov_db_path.c_str());

  sqlitemod_sqlchandle_deallocate(&handle_isp_info);

  return aov_db_path;
}

Isp_AOV_DBType TuningDataProvider::getAOVTuning(void* aov_type) {
  Isp_AOV_DBType aov_tuning = {};
  sensor_object* type = reinterpret_cast<sensor_object*>(aov_type);

  int32_t get_aov_tuning =
    mtk::isphal::GET_PROP("vendor.debug.get_aov_tuning.enable", 1);

  if (get_aov_tuning != 0 && type != NULL) {
    db_DBHandleConfig dbHandleConfig{};
    isp_db_DBHandle* dbHandle;

    std::string ab_parameter_db_path
      (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
        "/DataSet/SQLiteModule/db/ParameterDB.db");
    dbHandleConfig.pathMap = ab_parameter_db_path.c_str();

    std::string aov_db_path = getAovDBPath() + "/ISP_param.db";

    dbHandleConfig.pathParam = aov_db_path.c_str();

    HAL_LLSUD1("[%s] read ISP_param.db: %s", __FUNCTION__,
               dbHandleConfig.pathParam);

    {
      std::lock_guard<std::mutex> lock(g_multiton_lock);

      isp_db_allocateDBHandleFromConfig(&dbHandle, &dbHandleConfig);

      int tuning_index = 0;

      if (*type & AOV_OBJECT_FACE_SIMPLE) {
        tuning_index = 1;
      } else if (*type & AOV_OBJECT_FACE_FULL) {
        tuning_index = 2;
      } else if (*type & AOV_OBJECT_GAZE) {
        tuning_index = 3;
      } else if (*type & AOV_OBJECT_GESTURE) {
        tuning_index = 4;
      } else if (*type & AOV_OBJECT_QRCODE_SCANNER) {
        tuning_index = 5;
      }

      tuning_index =
        mtk::isphal::GET_PROP("vendor.isp.debug.aov_tuning_idx", tuning_index);

      auto param_apgn =
        isp_db_loadDataFromBinarySingle(dbHandle, EModuleDB_APGN, tuning_index);
      auto param_ccm =
        isp_db_loadDataFromBinarySingle(dbHandle, EModuleDB_CCM, tuning_index);

      if (param_apgn) {
        aov_tuning.apgn =
          *reinterpret_cast<isp_apgn_Param*>(param_apgn);
      }
      if (param_ccm) {
        aov_tuning.ccm =
          *reinterpret_cast<isp_ccm_Param*>(param_ccm);
      }

      HAL_LLSUD1("[%s] total tuning size(%lu) idx(%d)", __FUNCTION__,
                 sizeof(aov_tuning), tuning_index);

      isp_db_deallocateDBHandle(&dbHandle);
    }
  }

  return aov_tuning;
}

bool TuningDataProvider::isTuningFromSensorSelf() {
  std::string DBPath =
    IdxMgr::createInstance(
      static_cast<NSIspTuning::ESensorDev_T>(m_sensor_dev_id))
        ->getSensorDBfilePath(m_sensor_index);

  std::string sensorName =
    IdxMgr::createInstance(
      static_cast<NSIspTuning::ESensorDev_T>(m_sensor_dev_id))
        ->getSensorName(m_sensor_index);

  m_sensor_db_name = DBPath.substr(DBPath.find_last_of("/\\") + 1);

  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
    "sensorName(%s) baseFolderName(%s)",
    sensorName.c_str(), m_sensor_db_name.c_str());

  if (m_sensor_db_name == sensorName) {
    return true;
  } else if (m_sensor_db_name.find(sensorName) != std::string::npos) {
    std::string last_segment =
      m_sensor_db_name.substr(m_sensor_db_name.find_last_of("_") + 1);

    for (char const &c : last_segment) {
      if (std::isdigit(c) == 0) {
        return false;
      }
    }

    return true;
  }

  return false;
}

std::string& TuningDataProvider::get_DB_sensor_name() {
  return m_sensor_db_name;
}

static std::shared_future<bool> mResetDBFuture;

void TuningDataProvider::resetCameraDB(bool use_customized_db) {
  NSIspTuning::IspTuningCustom::SET_CAMERA_DB_PATH(use_customized_db);
  if (use_customized_db) {
    CAM_ULOGMD("[%s] Reload DB with customized DB.", __FUNCTION__);
  }

  auto resetSensorMappingDB = [=](){
    for (int sensor_idx = 0; sensor_idx < SENSOR_IDX_MAX; sensor_idx++) {
      if (TDP_sensor_array[sensor_idx]) {
        auto sensor_dev_id = NS3Av3::mapSensorIdxToDev(sensor_idx);
        IdxMgr::createInstance(
                  static_cast<NSIspTuning::ESensorDev_T>(sensor_dev_id))
                    ->releaseSensorMappingDB(sensor_dev_id);
      }
    }

    return true;
  };
  mResetDBFuture = std::async(std::launch::async, resetSensorMappingDB);

  TopCtrlDataProvider::getInstance()->releaseTopCtrlDB();
}

bool TuningDataProvider::get_isTuningFromSensorSelf() {
  return m_isTuningFromSensorSelf;
}

void TuningDataProvider::setDNGisReleaseDBEnabled(bool isReleaseDBEnabled) {
  m_tuning_db_handler->setDNGisReleaseDBEnabled(isReleaseDBEnabled);
}

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
