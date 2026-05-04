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
#include <tuning/TuningDataProvider.h>
#include <tuning/ParameterHistoryHandler.h>

#include <isphal/utils/PropertyStrings.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <TopCtrlMgr.h>
#include <TopCtrlProvider.h>
#include <ATMsEventMgr.h>
#include <MappinginfoConverter/MappinginfoConverter.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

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
#include <nvbuf_util.h>

// libcamera_ext
#include <BasicModule/debug/debug_CFunction.h>
#include <BasicModule/debug/debug_CameraDebugFunction.h>
#include <BasicModule/debug/debug_CameraDebugHandle.h>
#include <BasicModule/debug/debug_CameraDebugType.h>

// stl
#include <stdlib.h>

#include <future>
#include <array>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>
#include <set>
#include <utility>

#if MTKCAM_HAVE_AEE_FEATURE == 1
#include <mtkcam-interfaces/utils/std/Aee.h>
#define AEE_ASSERT_DB_PRECHECK_FAIL(message, arg...) \
    do { \
        MTKISPHAL_LOGE("aee_system_exception()"); \
        NSCam::Utils::Aee::triggerAeeException( \
            "TuningDataProvider", \
            NULL, \
            message, ##arg); \
        MTKISPHAL_LOGE("raise(SIGKILL)"); \
        int ret = raise(SIGKILL);    \
        if (ret != 0) { \
            MTKISPHAL_LOGE("SIGKILL(%d)", ret); \
        } \
    } while (0)
#else
#define AEE_ASSERT_DB_PRECHECK_FAIL(message, arg...) \
    MTKISPHAL_LOGE(message, ##arg);
#endif

namespace mtk {
namespace isphal {

namespace v1_0 {

struct tuning_reload_control_t {
    int count;
    debug_CameraDebugHandle cameraDebug;
};

struct INST_FOR_DB_T {
  bool load_db = false;
  std::mutex dbHandle_lock;
  std::shared_future<bool> mDBHandleFuture;
  isp_db_DBHandle* dbHandle;
  bool param_size_checked[EModuleDB_NUM] = {};
  tuning_reload_control_t reload_control;
};

static std::unordered_map<size_t, INST_FOR_DB_T> gMultitonDbHandle;
static std::mutex g_multiton_lock;

struct INST_FOR_PORT_SEL_DB_T {
  std::once_flag onceFlag;
  sqlitemod_SQLCHandle* handle_parameter;
};

static INST_FOR_PORT_SEL_DB_T gPortSelDbHandle;

// port selector input
// in: feature, stage, hw_sensor_mode, custom_hint, bit_depth, port_index
typedef std::tuple<int, int, int, int> PortInputType;

// out: bit_depth, port_index
typedef std::tuple<int, int, int> PortOutputType;

// design hash for port input args
struct port_input_hash {
  std::size_t operator()(const PortInputType& port_in) const {
    return get<0>(port_in) ^ get<1>(port_in) ^
           get<2>(port_in) ^ get<3>(port_in);
  }
};

// in:  port selector input
// out: bit_depth, port_index, mux_select
static std::unordered_map<PortInputType, std::vector<PortOutputType>,
  port_input_hash> gPortMap;

inline static EStandard_T _colorSpace2Standard(IspBlockControl& ctrl) {
  if (ctrl.out_color_space.size() > 0) {
    mcam::Dataspace colorSpace = ctrl.out_color_space[0];
    if (mcam::isPQ(colorSpace)) {
      return EStandard_HDR10P;
    }
  }
  return EStandard_Conventional;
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
    MTKISPHAL_LOGE("[%s] ctrl is nullptr Module(%d)", __FUNCTION__, Module);
  } else if (!ctrl->base) {
    MTKISPHAL_LOGE("[%s] ctrl->base is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else if (!ctrl->base_imgsys) {
    MTKISPHAL_LOGE("[%s] ctrl->base_imgsys is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
        (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info
            : ctrl->base_imgsys->rMapping_Info;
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
    MTKISPHAL_LOGE("[%s] ctrl is nullptr Module(%d)", __FUNCTION__, Module);
  } else if (!ctrl->base) {
    MTKISPHAL_LOGE("[%s] ctrl->base is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else if (!ctrl->base_imgsys) {
    MTKISPHAL_LOGE("[%s] ctrl->base_imgsys is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl->base->rMapping_Info
          : ctrl->base_imgsys->rMapping_Info;

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module,
        ctrl->all_result[IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM], &ll, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM, idxmgr,
        ctrl, stage);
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
    MTKISPHAL_LOGE("[%s] ctrl is nullptr Module(%d)", __FUNCTION__, Module);
  } else if (!ctrl->base) {
    MTKISPHAL_LOGE("[%s] ctrl->base is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else if (!ctrl->base_imgsys) {
    MTKISPHAL_LOGE("[%s] ctrl->base_imgsys is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
        (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info
            : ctrl->base_imgsys->rMapping_Info;

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module,
        ctrl->all_result[IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM], &ll, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module,
        ctrl->all_result[IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM], &uu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module,
        ctrl->all_result[IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM], &lu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM, idxmgr,
        ctrl, stage);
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
    MTKISPHAL_LOGE("[%s] ctrl is nullptr Module(%d)", __FUNCTION__, Module);
  } else if (!ctrl->base) {
    MTKISPHAL_LOGE("[%s] ctrl->base is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else if (!ctrl->base_imgsys) {
    MTKISPHAL_LOGE("[%s] ctrl->base_imgsys is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
        (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info
            : ctrl->base_imgsys->rMapping_Info;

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
    MTKISPHAL_LOGE("[%s] ctrl is nullptr Module(%d)", __FUNCTION__, Module);
  } else if (!ctrl->base) {
    MTKISPHAL_LOGE("[%s] ctrl->base is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else if (!ctrl->base_imgsys) {
    MTKISPHAL_LOGE("[%s] ctrl->base_imgsys is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
        (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info
            : ctrl->base_imgsys->rMapping_Info;

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERLV_LOWERCT, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_LOWERLV_LOWERCT],
        &ll, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERLV_UPPERCT, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_UPPERCT],
        &uu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERLV_UPPERCT, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_LOWERLV_UPPERCT],
        &lu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERLV_LOWERCT, idxmgr,
        ctrl, stage);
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
    MTKISPHAL_LOGE("[%s] ctrl is nullptr Module(%d)", __FUNCTION__, Module);
  } else if (!ctrl->base) {
    MTKISPHAL_LOGE("[%s] ctrl->base is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else if (!ctrl->base_imgsys) {
    MTKISPHAL_LOGE("[%s] ctrl->base_imgsys is nullptr Module(%d)",
                   __FUNCTION__, Module);
  } else {
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
        (stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info
            : ctrl->base_imgsys->rMapping_Info;

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERISO_LOWERRATIO, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_LOWERCT],
        &ll, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERISO_UPPERRATIO, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_LOWERCT],
        &uu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_LOWERISO_UPPERRATIO, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_LOWERCT],
        &lu, param_size);

    dataprovider->get_ISP_index_db(
        IDXCACHE_VALTYPE_UPPERISO_LOWERRATIO, idxmgr,
        ctrl, stage);
    dataprovider->get_module_tuning(
        Module, ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV_LOWERCT],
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
#define SENSOR_IDX_MAX 20
#define SCENARIO_COUNT_DOWN_NUM 900

static std::array<MY_INST_DP_IMP, SENSOR_IDX_MAX> gMultitonDataProvider;
static std::mutex g_multiton_lock_dp;

static std::set<std::pair<size_t, size_t>> TDP_sensor_list;

std::shared_ptr<mtk::isphal::v1::ITuningDataProvider>
TuningDataProvider::createInstance(size_t sensor_index,
                                   size_t sensor_dev_id,
                                   uint64_t user_id,
                                   size_t sensor_id) {
  MY_INST_DP_IMP* singleton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_multiton_lock_dp);
    singleton = &gMultitonDataProvider[sensor_index];
  }

  std::shared_ptr<mtk::isphal::v1_0::TuningDataProvider> TDPInstance = nullptr;

  {
    std::lock_guard<std::mutex> lock(singleton->instance_lock);
    TDPInstance = singleton->instance.lock();

    if (TDPInstance.get() == nullptr) {
      TDPInstance = std::make_shared<mtk::isphal::v1_0::TuningDataProvider>(
          (int32_t const)sensor_index, sensor_dev_id, user_id, sensor_id);
      {
        std::lock_guard<std::mutex> lock(g_multiton_lock_dp);
        gMultitonDataProvider[sensor_index].instance = TDPInstance;
        TDP_sensor_list.insert(std::make_pair(sensor_index, sensor_dev_id));
      }

      MTKISPHAL_LOGD(
          "[%s] allocate instance for feature id %lu, idx %lu, dev id %lu, "
          "user id %lu, addr (%p)",
          __FUNCTION__, sensor_id, sensor_index, sensor_dev_id, user_id,
          TDPInstance.get());
    } else {
      MTKISPHAL_LOGD(
          "[%s] get id %lu, idx %lu, dev id %lu, user id %lu, addr (%p)",
          __FUNCTION__, sensor_id, sensor_index, sensor_dev_id, user_id,
          TDPInstance.get());
    }
  }

  return TDPInstance;
}

std::shared_ptr<mtk::isphal::v1_0::TuningDataProvider>
TuningDataProvider::createInstance(
  size_t sensor_index,
  size_t sensor_dev_id,
  uint64_t user_id,
  std::shared_ptr<NSIspTuning::IspTuningCustom> isp_tuning_custom,
  size_t sensor_id) {
  MY_INST_DP_IMP* singleton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_multiton_lock_dp);
    singleton = &gMultitonDataProvider[sensor_index];
  }

  std::shared_ptr<mtk::isphal::v1_0::TuningDataProvider> TDPInstance = nullptr;

  {
    std::lock_guard<std::mutex> lock(singleton->instance_lock);
    TDPInstance = singleton->instance.lock();

    if (TDPInstance.get() == nullptr) {
      TDPInstance = std::make_shared<mtk::isphal::v1_0::TuningDataProvider>(
          (int32_t const)sensor_index, sensor_dev_id, user_id, sensor_id);
      {
        std::lock_guard<std::mutex> lock(g_multiton_lock_dp);
        gMultitonDataProvider[sensor_index].instance = TDPInstance;
        TDP_sensor_list.insert(std::make_pair(sensor_index, sensor_dev_id));
      }

      MTKISPHAL_LOGD(
          "[%s] allocate instance for isp id %lu, idx %lu, dev id %lu, "
          "user id %lu, addr (%p)",
          __FUNCTION__, sensor_id, sensor_index, sensor_dev_id, user_id,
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
      m_sensor_idx(sensor_index),
      m_user_id(user_id),
      m_debugEnable(0),
      m_i4DbCheckLogEn(0),
      m_idxmgr(sensor_dev_id, user_id),
      m_pIspFWTRP(nullptr),
      m_scenario_count(0),
      DNGisReleaseDBEnabled(false) {
  m_isp_tuning_custom = std::shared_ptr<NSIspTuning::IspTuningCustom>(
      NSIspTuning::IspTuningCustom::createInstance(sensor_dev_id, sensor_id,
                                                   sensor_index),
      [](NSIspTuning::IspTuningCustom* p) { p->destroyInstance(); });
  this->init();
}

void TuningDataProvider::init() {
  MTKISPHAL_LOGD("[%s] sensor_index %lu, dev id %lu", __FUNCTION__,
                 m_sensor_idx, m_sensor_dev_id);

  m_debugEnable = mtk::isphal::GET_PROP("vendor.dataprovider.debug.enable", 0);

  m_debugScenarioEnable =
    mtk::isphal::FORCE_GET_PROP("vendor.dataprovider.debug.scenario", 0);

  m_i4DbCheckLogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.camera.isp.db_check_log", 0);

  m_idxmgr.getEnv(m_all_interval);
  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_HALISP_BASIC,
                  m_all_interval.Iso_Env.size() == NVRAM_ISP_REGS_ISO_GROUP_NUM,
                  "[%s] check size fail !! Iso_Env.size(%lu) "
                  "NVRAM_ISP_REGS_ISO_GROUP_NUM(%d)",
                  __FUNCTION__, m_all_interval.Iso_Env.size(),
                  NVRAM_ISP_REGS_ISO_GROUP_NUM);

  auto top_control_dataprovider =
    TopCtrlDataProvider::getInstance();

  int err;
  // check custom iso setting
  if (!check_ISO_env_info()) {
    err = MERR_CUSTOM_ISO_ENV_ERR;
    MTKISPHAL_LOGE("invalid Iso_Env[j] !");
  }

  if (!check_CT_env_info()) {
    err = MERR_CUSTOM_CT_ENV_ERR;
    MTKISPHAL_LOGE("invalid ISP_NVRAM_COLOR_CT_NUM !");
  }

  db_DBHandleConfig dbHandleConfig{};
  isp_ParamMap paramMap{};

  dbHandleConfig.pathMap = nullptr;
  path =
      IdxMgr::createInstance(
        static_cast<NSIspTuning::ESensorDev_T>(m_sensor_dev_id))
          ->getSensorDBfilePath(m_sensor_idx) +
      "/ISP_param.db";

  dbHandleConfig.pathParam = path.c_str();
  MTKISPHAL_LOGD("[%s] [DB_Debug] read ISP_param.db: %s", __FUNCTION__,
                 dbHandleConfig.pathParam);

  INST_FOR_DB_T* rSingleton = nullptr;
  // lock this section for multiton
  {
    std::lock_guard<std::mutex> lock(g_multiton_lock);
    rSingleton = &gMultitonDbHandle[m_sensor_idx];
  }
  auto allocateDBHandle = [=](){
    std::lock_guard<std::mutex> lock(rSingleton->dbHandle_lock);
    if (!rSingleton->load_db) {
      isp_db_allocateDBHandleFromConfig(&rSingleton->dbHandle,
                                        &dbHandleConfig);
      // query tuning let DB content load in cache
      isp_db_loadDataFromBinarySingle(rSingleton->dbHandle, 0, 0);

      int all_db_size = 0;
      std::string sensor_name =
          IdxMgr::createInstance(
              static_cast<NSIspTuning::ESensorDev_T>(m_sensor_dev_id))
              ->getSensorName(m_sensor_idx);

      for (int i = 0; i < EModuleDB_NUM; ++i) {
        const db_SubmoduleInfo* moduleInfo =
            isp_db_getSubmoduleInfo(rSingleton->dbHandle, i);

        if (moduleInfo) {
          all_db_size += moduleInfo->sizeMax;
          MTKISPHAL_LOGD("i(%d) module_size(%d)", i,
                         moduleInfo->sizeMax);
        } else {
          MTKISPHAL_LOGE("moduleInfo i(%d) is nullptr", i);
        }
      }
      rSingleton->load_db = true;
      MTKISPHAL_LOGD("[DB_Debug] sensor %s ISP tuning all DB size(%d)",
                     sensor_name.c_str(), all_db_size);
    }

    if (m_debugScenarioEnable) {
      sqlitemod_SQLCHandle* db_handle = nullptr;
      int err = sqlitemod_sqlchandle_allocate(&db_handle, path.c_str());
      sqlitemod_SQLTable tbl_info = {};
      std::string sql_cmd =
        std::string("SELECT name FROM PRAGMA_table_info(\"") +
        "All_General" + std::string("\")");

      err = sqlitemod_sqlchandle_execute(db_handle, sql_cmd.c_str(), &tbl_info);

      if (err) {
        MTKISPHAL_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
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
          MTKISPHAL_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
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

        MTKISPHAL_LOGE("db_vesion_str %s", db_vesion_str.c_str());
      } else {
        MTKISPHAL_LOGE("db_vesion_str not exist");
      }
      sqlitemod_sqlchandle_deallocate(&db_handle);
    }

    {
      debug_CameraDebugInitParam initParam{};
      initParam.propGet = debug_getProp;
      initParam.propSet = debug_setProp_all;
      initParam.cameraIdx = m_sensor_idx;
      initParam.tagIdx = 5;
      debug_initCameraDebug(&rSingleton->reload_control.cameraDebug,
        &initParam);

      debug_setCameraDebugCallback(&rSingleton->reload_control.cameraDebug,
        debug_kCDFIDBIDAssign,
        debug_createCameraDebugCallback(assignDBID,
        &rSingleton->reload_control));
      debug_setCameraDebugCallback(&rSingleton->reload_control.cameraDebug,
        debug_kCDFIDBParamReload,
        debug_createCameraDebugCallback(reloadDBParam,
        &rSingleton->reload_control));
    }

    INST_FOR_PORT_SEL_DB_T& rSelHandle = gPortSelDbHandle;
    std::call_once(rSelHandle.onceFlag, [&] {
      std::string ab_port_select_db_path
        (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
          "/DataSet/SQLiteModule/db/port_select.db");
      int err = sqlitemod_sqlchandle_allocate(
          &rSelHandle.handle_parameter, ab_port_select_db_path.c_str());
      MTKISPHAL_LOGD_IF(m_debugEnable, "[%s] read port_select.db: %s",
                        __FUNCTION__, ab_port_select_db_path.c_str());
      if (err) {
        MTKISPHAL_LOGE("[%s] port_select db allocate fail error(%d)",
                       __FUNCTION__, err);
      }

      sqlitemod_SQLTable table_info{};
      std::string get_table_sql_cmd = "SELECT * FROM port_select";

      err = sqlitemod_sqlchandle_execute(
          rSelHandle.handle_parameter, get_table_sql_cmd.c_str(), &table_info);

      if (err) {
        MTKISPHAL_LOGE("[%s] port sel db query fail err(%d)", __FUNCTION__,
                       err);
      } else {
        for (int j = 0; j < table_info.cols; j++) {
          MTKISPHAL_LOGD("column name is %s", table_info.columnNames[j].data);
        }
        for (int i = 0; i < table_info.rows; i++) {
          auto _port_sel_key = std::make_tuple(
              atoi(table_info.data[i * table_info.cols + 0].data),
              atoi(table_info.data[i * table_info.cols + 1].data),
              atoi(table_info.data[i * table_info.cols + 2].data),
              atoi(table_info.data[i * table_info.cols + 3].data));

          auto _port_sel_val = std::make_tuple(
              atoi(table_info.data[i * table_info.cols + 4].data),
              atoi(table_info.data[i * table_info.cols + 5].data),
              atoi(table_info.data[i * table_info.cols + 6].data));

          MTKISPHAL_LOGD(
              "row %d, (f, s, fs, c, b) = (%d, %d, %d, %d, %d) "
              "(port index 0x%x, mux_sel %d)",
              i, std::get<0>(_port_sel_key), std::get<1>(_port_sel_key),
              std::get<2>(_port_sel_key), std::get<3>(_port_sel_key),
              std::get<0>(_port_sel_val), std::get<1>(_port_sel_val),
              std::get<2>(_port_sel_val));

          gPortMap[_port_sel_key].push_back(_port_sel_val);
        }
      }

      sqlitemod_sqlchandle_deallocate(&rSelHandle.handle_parameter);
    });

    m_pIspFWTRP = IspFWTRP::getInstance();

    m_ParameterHistoryHandler = ParameterHistoryHandler::createInstance(
      m_sensor_idx, m_sensor_dev_id, m_user_id);

    return true;
  };
  rSingleton->mDBHandleFuture =
    std::async(std::launch::async, allocateDBHandle);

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
      MTKISPHAL_LOGE("CUSTOM_ISO_ENV_SETTING_ERROR");
      return false;
    }
  }
  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool TuningDataProvider::check_CT_env_info() {
  // int32_t temp_count = 0;
  // int32_t color_ct_env[5] = {2000, 3500, 5000, 6500, 8000};
  // for (int32_t i = 0; i < (ISP_NVRAM_COLOR_CT_NUM - 1); i++) {
  //   if ((color_ct_env[i] < color_ct_env[i + 1]) && (color_ct_env[i] > 0)) {
  //     temp_count++;
  //   }
  // }
  // if (temp_count != (ISP_NVRAM_COLOR_CT_NUM - 1)) {
  //   MTKISPHAL_LOGE("CUSTOM_ISO_ENV_SETTING_ERROR");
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

  ae_exposure_setting_table* pExp_tbl = &(ctrl.base->ae_info.exp_table);

  if (ctrl.base->hwhdr_info.i4fus_num > 2) {
    // stagger 3
    if (pExp_tbl->table[AE_EXP_MODE_ME_T].mode) {
      ctrl.base->isp_iso_info[kBeforeFUS_R3].valid = true;
      ctrl.base->isp_iso_info[kBeforeFUS_R3].isp_iso_value =
          pExp_tbl->table[AE_EXP_MODE_ME_T].gainRA_x100;
    } else {
      MTKISPHAL_LOGE("AE EXP (%d) Mode false", AE_EXP_MODE_ME_T);
    }
  }

  if (ctrl.base->hwhdr_info.i4fus_num > 1) {
    // stagger 3 or 2
    // mStreamNE(R2)SE(R1)
    ISP_ISO_TYPE NE_Target = kBeforeFUS_R2;
    ISP_ISO_TYPE SE_Target = kBeforeFUS_R1;
    if (ctrl.base->hwhdr_info.hdr_type ==
        isphal::v1_0::EISP_HWHDRType_mStreamSENE) {
      // mStreamSE(R2)NE(R1)
      NE_Target = kBeforeFUS_R1;
      SE_Target = kBeforeFUS_R2;
    }

    if (pExp_tbl->table[AE_EXP_MODE_SE_T].mode) {
      ctrl.base->isp_iso_info[SE_Target].valid = true;
      ctrl.base->isp_iso_info[SE_Target].isp_iso_value =
          pExp_tbl->table[AE_EXP_MODE_SE_T].gainRA_x100;
    } else {
      MTKISPHAL_LOGE("AE EXP (%d) Mode false", AE_EXP_MODE_SE_T);
    }

    if (pExp_tbl->table[AE_EXP_MODE_NE_T].mode) {
      ctrl.base->isp_iso_info[NE_Target].valid = true;
      ctrl.base->isp_iso_info[NE_Target].isp_iso_value =
          pExp_tbl->table[AE_EXP_MODE_NE_T].gainRA_x100;
    } else {
      MTKISPHAL_LOGE("AE EXP (%d) Mode false", AE_EXP_MODE_NE_T);
    }

    MTKISPHAL_LOGD_IF(
        m_debugEnable,
        "FrmId(%lu), SE(mode, iso)=(%d,%d), R1(valid, iso)=(%d,%d) "
        "ISO_TYPE_Target(%d) ",
        ctrl.base->u8Id, pExp_tbl->table[AE_EXP_MODE_SE_T].mode,
        pExp_tbl->table[AE_EXP_MODE_SE_T].gainRA_x100,
        ctrl.base->isp_iso_info[SE_Target].valid,
        ctrl.base->isp_iso_info[SE_Target].isp_iso_value,
        SE_Target);

    MTKISPHAL_LOGD_IF(
        m_debugEnable,
        "FrmId(%lu), NE(mode, iso)=(%d,%d), NE(valid, iso)=(%d,%d), "
        "ISO_TYPE_Target(%d) ",
        ctrl.base->u8Id, pExp_tbl->table[AE_EXP_MODE_NE_T].mode,
        pExp_tbl->table[AE_EXP_MODE_NE_T].gainRA_x100,
        ctrl.base->isp_iso_info[NE_Target].valid,
        ctrl.base->isp_iso_info[NE_Target].isp_iso_value,
        NE_Target);

    // mix iso
    {
      // SW_VHDR only have 1 data set
      void* pTempDB = getTuning_Current<EModuleDB_SW_VHDR>(&m_idxmgr, stage,
                        this, &ctrl, sizeof(IspGroupType_FUS::SWHDR_DBType));

      if (pTempDB) {
        isp_swvhdr_Param swhdr_data =
            *(reinterpret_cast<isp_swvhdr_Param*>(pTempDB));

        uint32_t u4HDRISO = 0;
        FusMgr::getInstance(m_sensor_idx)
            ->fwAlgoCalculate_hdrISO(&ctrl, &swhdr_data, u4HDRISO);

        ctrl.base->isp_iso_info[kAfterFUS].valid = true;
        ctrl.base->isp_iso_info[kAfterFUS].isp_iso_value = u4HDRISO;
      }
      MTKISPHAL_LOGD_IF(
          m_debugEnable,
          "FrmId(%lu), mix(mode, iso)=(%d,%d), after(valid, iso)=(%d,%d) ",
          ctrl.base->u8Id, pExp_tbl->table[AE_EXP_MODE_NE_T].mode,
          pExp_tbl->table[AE_EXP_MODE_NE_T].gainRA_x100,
          ctrl.base->isp_iso_info[kAfterFUS].valid,
          ctrl.base->isp_iso_info[kAfterFUS].isp_iso_value);
    }
  } else {
    // normal flow
    if (pExp_tbl->table[AE_EXP_MODE_NE_T].mode) {
      ctrl.base->isp_iso_info[kBeforeFUS_R1].valid = true;
      ctrl.base->isp_iso_info[kBeforeFUS_R1].isp_iso_value =
          pExp_tbl->table[AE_EXP_MODE_NE_T].gainRA_x100;

      ctrl.base->isp_iso_info[kAfterFUS].valid = true;
      ctrl.base->isp_iso_info[kAfterFUS].isp_iso_value =
          pExp_tbl->table[AE_EXP_MODE_NE_T].gainRA_x100;
    } else {
      MTKISPHAL_LOGE("AE EXP (%d) Mode false", AE_EXP_MODE_NE_T);
    }
  }
}

void TuningDataProvider::get_all_ISP_ISO_IDX(IDXCACHE_STAGE stage,
                                             IspBlockControl& ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info
          : ctrl.base_imgsys->rMapping_Info;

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

        MTKISPHAL_LOGD_IF(
            m_debugEnable,
            "[%s]ISO_TYPE(%d), GROUP_IDX(%d),iso(%d), idx(%d),(upper, lower)="
            "(%d, %d)",
            __FUNCTION__, iso_type_idx, group_index,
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

          MTKISPHAL_LOGD_IF(
              m_debugEnable,
              "[%s]OLD FLOW GROUP_IDX(%d), idx(%d),(upper, lower)=(%d, %d)",
              __FUNCTION__, group_index, rMapping_Info.eISO[group_index],
              ctrl.base->int_sys_info.idx_iso_u[group_index],
              ctrl.base->int_sys_info.idx_iso_l[group_index]);
        }
      }
    } else {
      MTKISPHAL_LOGD_IF(m_debugEnable, "[%s]ISO_TYPE(%d) Unvalid", __FUNCTION__,
                        iso_type_idx);
    }
  }
}

// ISO_Strategy -

EISO_T
TuningDataProvider::map_ISO_value2index(uint32_t const iso,
                                        EISO_GROUP_T iso_group) const {
  uint16_t length = m_all_interval.Iso_Env[iso_group].size();

  for (int i = 0; i < length; i++) {
    if (iso <= m_all_interval.Iso_Env[iso_group][i])
      return static_cast<EISO_T>(i);
  }

  return static_cast<EISO_T>(length - 1);  // max
}

EZoom_T TuningDataProvider::map_Zoom_value2index(
    uint32_t const zoom_ratio_x100) const {
  MUINT16 length = m_all_interval.Zoom_Env.size();

  for (int i = 0; i < length; i++) {
    if (zoom_ratio_x100 <= m_all_interval.Zoom_Env[i])
      return static_cast<EZoom_T>(i);
  }

  return static_cast<EZoom_T>(length - 1);  // max
}

ELV_T
TuningDataProvider::map_LV_value2index(int32_t const lv) const {
  MUINT16 length = m_all_interval.Lv_Env.size();

  for (int i = 0; i < length; i++) {
    if (lv <= m_all_interval.Lv_Env[i])
      return static_cast<ELV_T>(i);
  }
  return static_cast<ELV_T>(length - 1);  // max
}

EIspLV_T TuningDataProvider::map_LV_value2IspLV_index(int32_t const lv) const {
  MUINT16 length = m_all_interval.Lv_Env.size();

  for (int i = 0; i < length; i++) {
    if (lv <= m_all_interval.Lv_Env[i])
      return static_cast<EIspLV_T>(i);
  }
  return static_cast<EIspLV_T>(length - 1);  // max
}

ECT_T
TuningDataProvider::map_CT_value2index(int32_t const ct) const {
  MUINT16 length = m_all_interval.Ct_Env.size();

  for (int i = 0; i < length; i++) {
    if (ct <= m_all_interval.Ct_Env[i])
      return static_cast<ECT_T>(i);
  }
  return static_cast<ECT_T>(length - 1);  // max
}

ERatio_T TuningDataProvider::map_Ratio_value2index(int32_t const ratio) const {
  MUINT16 length = m_all_interval.Ratio_Env.size();

  for (int i = 0; i < length; i++) {
    if (ratio <= m_all_interval.Ratio_Env[i])
      return static_cast<ERatio_T>(i);
  }
  return static_cast<ERatio_T>(length - 1);  // max
}

EToneGain_T TuningDataProvider::map_ToneGain_value2index(
                                    int32_t const tone_gain) const {
  MUINT16 length = m_all_interval.Tonegain_Env.size();

  for (int i = 0; i < length; i++) {
    if (tone_gain <= m_all_interval.Tonegain_Env[i])
      return static_cast<EToneGain_T>(i);
  }
  return static_cast<EToneGain_T>(length - 1);  // max
}

EDR_T TuningDataProvider::map_DynamicRange_value2index(
                                    int32_t const dynamic_range) const {
  MUINT16 length = m_all_interval.Dr_Env.size();

  for (int i = 0; i < length; i++) {
    if (dynamic_range <= m_all_interval.Dr_Env[i])
      return static_cast<EDR_T>(i);
  }
  return static_cast<EDR_T>(length - 1);  // max
}

void TuningDataProvider::get_ISOIdx_neighbor(IspBlockControl& ctrl,
                                             uint32_t iso_type,
                                             uint32_t iso_group) {
  uint32_t iso = ctrl.base->isp_iso_info[iso_type].isp_iso_value;
  uint32_t iso_idx = ctrl.base->isp_iso_info[iso_type].isp_iso_idx[iso_group];
  uint32_t max_iso_idx = m_all_interval.Iso_Env[iso_group].size() - 1;

  if (iso >= (EISO_T)m_all_interval.Iso_Env[iso_group][max_iso_idx]) {
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_l[iso_group] = max_iso_idx;
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_u[iso_group] = max_iso_idx;
  } else if (iso_idx == 0) {
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_l[iso_group] = 0;
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_u[iso_group] = 0;
  } else if (iso == (EISO_T)m_all_interval.Iso_Env[iso_group][iso_idx]) {
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_l[iso_group] = iso_idx;
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_u[iso_group] = iso_idx;
  } else {
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_l[iso_group] = iso_idx - 1;
    ctrl.base->isp_iso_info[iso_type].isp_iso_idx_u[iso_group] = iso_idx;
  }
}

void TuningDataProvider::get_CTIdx_neighbor(IspBlockControl& ctrl,
                                            ECT_T const ct_idx) {
  MINT32 length = (MUINT32)m_all_interval.Ct_Env.size();
  if (ctrl.base->awb_info.cct >= (MUINT32)m_all_interval.Ct_Env[length - 1]) {
    ctrl.base->int_sys_info.idx_ct_l = static_cast<ECT_T>(length - 1);
    ctrl.base->int_sys_info.idx_ct_u = static_cast<ECT_T>(length - 1);
  } else if (ct_idx == 0) {
    ctrl.base->int_sys_info.idx_ct_l = static_cast<ECT_T>(0);
    ctrl.base->int_sys_info.idx_ct_u = static_cast<ECT_T>(0);
  } else if (ctrl.base->awb_info.cct ==
             (MUINT32)m_all_interval.Ct_Env[ct_idx]) {
    ctrl.base->int_sys_info.idx_ct_l = static_cast<ECT_T>(ct_idx);
    ctrl.base->int_sys_info.idx_ct_u = static_cast<ECT_T>(ct_idx);
  } else {
    ctrl.base->int_sys_info.idx_ct_l = static_cast<ECT_T>(ct_idx - 1);
    ctrl.base->int_sys_info.idx_ct_u = static_cast<ECT_T>(ct_idx);
  }

  MTKISPHAL_LOGD_IF(m_debugEnable,
        "[%s] (upIdx, lowerIdx, upCt, lowerCt) = (%d, %d, %d, %d)",
        __FUNCTION__,
        ctrl.base->int_sys_info.idx_ct_u,
        ctrl.base->int_sys_info.idx_ct_l,
        m_all_interval.Ct_Env[ctrl.base->int_sys_info.idx_ct_u],
        m_all_interval.Ct_Env[ctrl.base->int_sys_info.idx_ct_l]);
}

void TuningDataProvider::get_LVIdx_neighbor(IspBlockControl& ctrl,
                                            ELV_T const lv_idx) {
  if (ctrl.base->ae_info.isp_data.i4RealLightValue_x10 >=
      (ELV_T)m_all_interval.Lv_Env[m_all_interval.Lv_Env.size() - 1]) {
    ctrl.base->int_sys_info.idx_lv_l =
        static_cast<ELV_T>(m_all_interval.Lv_Env.size() - 1);
    ctrl.base->int_sys_info.idx_lv_u =
        static_cast<ELV_T>(m_all_interval.Lv_Env.size() - 1);
  } else if (lv_idx == 0) {
    ctrl.base->int_sys_info.idx_lv_l = static_cast<ELV_T>(0);
    ctrl.base->int_sys_info.idx_lv_u = static_cast<ELV_T>(0);
  } else if (ctrl.base->ae_info.isp_data.i4RealLightValue_x10 ==
             (ELV_T)m_all_interval.Lv_Env[lv_idx]) {
    ctrl.base->int_sys_info.idx_lv_l = static_cast<ELV_T>(lv_idx);
    ctrl.base->int_sys_info.idx_lv_u = static_cast<ELV_T>(lv_idx);
  } else {
    ctrl.base->int_sys_info.idx_lv_l = static_cast<ELV_T>(lv_idx - 1);
    ctrl.base->int_sys_info.idx_lv_u = static_cast<ELV_T>(lv_idx);
  }
  MTKISPHAL_LOGD_IF(m_debugEnable,
        "[%s] (upIdx, lowerIdx, upLv, lowerLv) = (%d, %d, %d, %d)",
        __FUNCTION__,
        ctrl.base->int_sys_info.idx_lv_u,
        ctrl.base->int_sys_info.idx_lv_l,
        m_all_interval.Lv_Env[ctrl.base->int_sys_info.idx_lv_u],
        m_all_interval.Lv_Env[ctrl.base->int_sys_info.idx_lv_l]);
}

void TuningDataProvider::get_ZOOMIdx_neighbor(IspBlockControl& ctrl,
                                              EZoom_T const zoom_idx) {
  if (ctrl.base->i4ZoomRatio_x100 >=
      (MUINT32)m_all_interval.Zoom_Env[m_all_interval.Zoom_Env.size() - 1]) {
    ctrl.base->int_sys_info.idx_zoom_l =
        static_cast<EZoom_T>(m_all_interval.Zoom_Env.size() - 1);
    ctrl.base->int_sys_info.idx_zoom_u =
        static_cast<EZoom_T>(m_all_interval.Zoom_Env.size() - 1);
  } else if (zoom_idx == 0) {
    ctrl.base->int_sys_info.idx_zoom_l = static_cast<EZoom_T>(0);
    ctrl.base->int_sys_info.idx_zoom_u = static_cast<EZoom_T>(0);
  } else if (ctrl.base->i4ZoomRatio_x100 ==
             (MUINT32)m_all_interval.Zoom_Env[zoom_idx]) {
    ctrl.base->int_sys_info.idx_zoom_l = zoom_idx;
    ctrl.base->int_sys_info.idx_zoom_u = zoom_idx;
  } else {
    ctrl.base->int_sys_info.idx_zoom_l = static_cast<EZoom_T>(zoom_idx - 1);
    ctrl.base->int_sys_info.idx_zoom_u = zoom_idx;
  }

  MTKISPHAL_LOGD_IF(
      m_debugEnable,
      "[%s] (upIdx, lowerIdx, upZoom, lowerZoom) = (%d, %d, %d, %d)",
      __FUNCTION__,
      ctrl.base->int_sys_info.idx_zoom_u,
      ctrl.base->int_sys_info.idx_zoom_l,
      m_all_interval.Zoom_Env[ctrl.base->int_sys_info.idx_zoom_u],
      m_all_interval.Zoom_Env[ctrl.base->int_sys_info.idx_zoom_l]);
}

void TuningDataProvider::get_RatioIdx_neighbor(IspBlockControl& ctrl,
                                               ERatio_T const ratio_idx,
                                               uint32_t const ratio) {
  if (ratio >=
      (ERatio_T)m_all_interval.Ratio_Env[m_all_interval.Ratio_Env.size() - 1]) {
    ctrl.base->int_sys_info.idx_ratio_l =
      static_cast<ERatio_T>(m_all_interval.Ratio_Env.size() - 1);
    ctrl.base->int_sys_info.idx_ratio_u =
      static_cast<ERatio_T>(m_all_interval.Ratio_Env.size() - 1);
  } else if (ratio_idx == 0) {
    ctrl.base->int_sys_info.idx_ratio_l =
      static_cast<ERatio_T>(0);
    ctrl.base->int_sys_info.idx_ratio_u =
      static_cast<ERatio_T>(0);
  } else if (ratio == (ERatio_T)m_all_interval.Ratio_Env[ratio_idx]) {
    ctrl.base->int_sys_info.idx_ratio_l =
      static_cast<ERatio_T>(ratio_idx);
    ctrl.base->int_sys_info.idx_ratio_u =
      static_cast<ERatio_T>(ratio_idx);
  } else {
    ctrl.base->int_sys_info.idx_ratio_l =
      static_cast<ERatio_T>(ratio_idx - 1);
    ctrl.base->int_sys_info.idx_ratio_u =
      static_cast<ERatio_T>(ratio_idx);
  }

  MTKISPHAL_LOGD_IF(
      m_debugEnable,
      "[%s] (upIdx, lowerIdx, upRatio, lowerRatio) = (%d, %d, %d, %d)",
      __FUNCTION__,
      ctrl.base->int_sys_info.idx_ratio_u,
      ctrl.base->int_sys_info.idx_ratio_l,
      m_all_interval.Ratio_Env[ctrl.base->int_sys_info.idx_ratio_u],
      m_all_interval.Ratio_Env[ctrl.base->int_sys_info.idx_ratio_l]);
}

int TuningDataProvider::updateConfig(IspBlockControl& ctrl,
                                     NSIspTuning::IDXCACHE_STAGE& stage) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl.base->rMapping_Info
          : ctrl.base_imgsys->rMapping_Info;

  MTKISPHAL_LOGD_IF(m_i4DbCheckLogEn,
    "[CAT][ISP][DB_CHECK][TUNING_DATA] magic_num:%lu "
    "i4ZoomRatio_x100:%d action:%d sensor_mode:%d eFlash:%d targetSize.w:%lu "
    "targetSize.h:%lu eApp:%d eSensorFeature:%d eCustomFeature:%d eFeature:%d "
    "eCustom:%d fgFDEnable:%d",
    ctrl.base->u8Id, ctrl.base->i4ZoomRatio_x100, ctrl.base_imgsys->action,
    ctrl.base->rMapping_Info.eSensorMode, ctrl.base->rMapping_Info.eFlash,
    ctrl.base->rCropRzInfo.targetSize.width(),
    ctrl.base->rCropRzInfo.targetSize.height(),
    ctrl.base->rMapping_Info.eApp, ctrl.base->rMapping_Info.eSensorFeature,
    ctrl.base->rMapping_Info.eCustomFeature, ctrl.base->rMapping_Info.eFeature,
    ctrl.base->rMapping_Info.eCustom,
    ctrl.base->fgFDEnable);

  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    std::string str_factor_value = "MTKCam";
    MBOOL ret = NSCam::ATMsEventMgr::getInstance()->getFactor("APP_NAME",
                                                              str_factor_value);
    rMapping_Info.eApp =
        (EApp_T)m_isp_tuning_custom->map_AppName_to_MappingInfo(
            str_factor_value.c_str(), 0);

    if (ctrl.base->mock_camsys)
      rMapping_Info.eApp = NSIspTuning::EApp_MOCK_MODE;

    calculate_ISP_ISO(stage, ctrl);
    get_all_ISP_ISO_IDX(stage, ctrl);

    EIspLV_T const eIdx_IspLv = map_LV_value2IspLV_index(
        ctrl.base->ae_info.isp_data.i4RealLightValue_x10);

    ELV_T const eIdx_Lv =
        map_LV_value2index(ctrl.base->ae_info.isp_data.i4RealLightValue_x10);
    rMapping_Info.eLV = eIdx_Lv;
    get_LVIdx_neighbor(ctrl, eIdx_Lv);
    MTKISPHAL_LOGD_IF(m_debugEnable, "(i4RealLightValue_x10, eIdx_Lv)=(%d, %d)",
                      ctrl.base->ae_info.isp_data.i4RealLightValue_x10,
                      eIdx_Lv);

    ECT_T const eIdx_CT = map_CT_value2index(ctrl.base->awb_info.cct);
    rMapping_Info.eCT = eIdx_CT;
    get_CTIdx_neighbor(ctrl, rMapping_Info.eCT);

    EZoom_T const eIdx_ZOOM = map_Zoom_value2index(ctrl.base->i4ZoomRatio_x100);
    rMapping_Info.eZoom = eIdx_ZOOM;
    get_ZOOMIdx_neighbor(ctrl, eIdx_ZOOM);
    MTKISPHAL_LOGD_IF(m_debugEnable,
      "(i4ZoomRatio_x100, eIdx_Zoom, Zoom_upper,Zoom_lower)=(%d, %d, %d, %d)",
      ctrl.base->i4ZoomRatio_x100,
      rMapping_Info.eZoom,
      ctrl.base->int_sys_info.idx_zoom_u,
      ctrl.base->int_sys_info.idx_zoom_l);

    rMapping_Info.eYUVSize =
        (EYUVSize_T)m_isp_tuning_custom->map_Target_Size_to_MappingInfo(
            ctrl.base->rCropRzInfo.targetSize.width(),
            ctrl.base->rCropRzInfo.targetSize.height(),
            "do_validatePerFrameP1");

    EStandard_T curr_standard = _colorSpace2Standard(ctrl);
    if (rMapping_Info.eStandard != curr_standard) {
      MTKISPHAL_LOGD("[%s] switch standard from (%d) to (%d)",
                      __FUNCTION__, rMapping_Info.eStandard, curr_standard);
      ctrl.base->is_switch_standard = true;
    } else {
      ctrl.base->is_switch_standard = false;
    }
    rMapping_Info.eStandard = curr_standard;

    EDR_T const eIdx_DR = map_DynamicRange_value2index(
                              ctrl.base->ae_info.isp_data.i4AEDynamicRange);
    rMapping_Info.eDR = eIdx_DR;

    fwAlgoCalculateTripod(ctrl, rMapping_Info.eAction);
    rMapping_Info.eTripod = (ETripod_T)ctrl.base->tripodOutput.tripod_flag;

    MTKISPHAL_LOGD_IF(m_debugEnable, "eStandard(%d)", rMapping_Info.eStandard);

    memcpy(static_cast<void*>(
        &ctrl.base->rMapping_Info_with_sys_info.mapping_info),
        &rMapping_Info, sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));
    ctrl.base->rMapping_Info_with_sys_info.i4Iso =
        ctrl.base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].gainRA_x100;
    ctrl.base->rMapping_Info_with_sys_info.i4RealLightValue_x10 =
        ctrl.base->ae_info.isp_data.i4RealLightValue_x10;
    ctrl.base->rMapping_Info_with_sys_info.cct = ctrl.base->awb_info.cct;
    ctrl.base->rMapping_Info_with_sys_info.i4ZoomRatio_x100 =
        ctrl.base->i4ZoomRatio_x100;
    ctrl.base->hdr10_enable =
      (rMapping_Info.eStandard != EStandard_Conventional);

    memcpy(static_cast<void*>(&ctrl.base->rMapping_Info_with_sys_info.int_info),
      &(ctrl.base->int_sys_info), sizeof(interpolation_sys_info));

    auto idx_mgr =
        IdxMgr::createInstance(static_cast<ESensorDev_T>(m_sensor_dev_id));
    idx_mgr->updateLatestMappingInfo(static_cast<ESensorDev_T>(m_sensor_dev_id),
                                     ctrl.base->rMapping_Info_with_sys_info);
    idx_mgr->updateLatestMappingInfo(static_cast<ESensorDev_T>(m_sensor_dev_id),
                                     ctrl.base->rMapping_Info);
    runCameraDebugSample();
  } else if (stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    // Recalculation Mapping info if YUV Reprocess or HDR Pure Raw in P2
    // FUS only one instance, P1/P2 both call will have race condition
    // calculate_ISP_ISO(stage, ctrl);
    // get_all_ISP_ISO_IDX(stage, ctrl);

    ISP_HISTORY_T* pisp_hist =
        reinterpret_cast<ISP_HISTORY_T*>(ctrl.buf_isp_history.getVa());

    if (pisp_hist && pisp_hist->tnc_hist.isHistoryValid) {
        // Tone Gain Only Valid after MCNR IDI Stage
        auto pTncMgr = TncMgr::getInstance(m_sensor_idx, ctrl.base->user_id);
        tone_gain_output* tnc_gain_output = pTncMgr->getLatest_ToneGain();
        rMapping_Info.eToneGain =
            map_ToneGain_value2index(tnc_gain_output->u4ToneGain);
    }

    rMapping_Info.eLV =
        map_LV_value2index(ctrl.base->ae_info.isp_data.i4RealLightValue_x10);
    get_LVIdx_neighbor(ctrl, rMapping_Info.eLV);
    rMapping_Info.eCT = map_CT_value2index(ctrl.base->awb_info.cct);
    get_CTIdx_neighbor(ctrl, rMapping_Info.eCT);
    rMapping_Info.eYUVSize =
        (EYUVSize_T)m_isp_tuning_custom->map_Target_Size_to_MappingInfo(
            ctrl.base->rCropRzInfo.targetSize.width(),
            ctrl.base->rCropRzInfo.targetSize.height(),
            "do_validatePerFrameP2");

    // TO-DO: idxCache.update should use CAM_IDX_QRY_COMB in new namespace
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7 _mapping_info = {};
    memcpy(static_cast<void*>(&_mapping_info), &rMapping_Info,
           sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));
  }

  MTKISPHAL_LOGD_IF(m_i4DbCheckLogEn,
    "[CAT][ISP][DB_CHECK][TUNING_DATA] magic_num:%lu eLV:%d "
    "eCT:%d eZoom:%d eYUVSize:%d",
    ctrl.base->u8Id, rMapping_Info.eLV, rMapping_Info.eCT,
    rMapping_Info.eZoom, rMapping_Info.eYUVSize);

  auto select_result = gPortMap.find(
    std::make_tuple(static_cast<int>(rMapping_Info.eFeature),
                    static_cast<int>(rMapping_Info.eStage),
                    static_cast<int>(rMapping_Info.eSensorFeature),
                    static_cast<int>(rMapping_Info.eCustomFeature)));

  // found !
  if (select_result != gPortMap.end()) {
    if ((ctrl.base_port_select_info)[std::get<1>(select_result->second[0])]
        != NULL)
      *((ctrl.base_port_select_info)[std::get<1>(select_result->second[0])])
        = std::get<2>(select_result->second[0]);

    MTKISPHAL_LOGD_IF(m_debugEnable,
                    "[stage (%d)] <(f, s, fs, c), (bitdepth, port id, sel)> "
                    "= <(%d, %d, %d, %d), (%d, %x, %d)>",
                    stage, rMapping_Info.eFeature, rMapping_Info.eStage,
                    rMapping_Info.eSensorFeature,
                    rMapping_Info.eCustomFeature,
                    std::get<0>(select_result->second[0]),
                    std::get<1>(select_result->second[0]),
                    std::get<2>(select_result->second[0]));

    // apply filter of port id and bit depth
    if (ctrl.base_port_select_info.size() != 0) {
      for (auto& port : (ctrl.base_port_select_info)) {
        for (auto& rec : select_result->second) {
          if (ctrl.bitdepth_map[port.first] == std::get<0>(rec) &&
              ctrl.bitdepth_map[port.first] == std::get<1>(rec)) {
            if (port.second != NULL)
              *(port.second) = std::get<2>(rec);
          }
        }

        MTKISPHAL_LOGD_IF(m_debugEnable,
                    "[stage (%d)] <(f, s, fs, c), (bitdepth, port id, sel)> "
                    "= <(%d, %d, %d, %d), (%lu, %x, %d)>",
                    stage, rMapping_Info.eFeature, rMapping_Info.eStage,
                    rMapping_Info.eSensorFeature,
                    rMapping_Info.eCustomFeature,
                    ctrl.bitdepth_map[port.first], port.first, port.second);
      }
    }
  }

  return 0;
}

TuningDataProvider::~TuningDataProvider() {
  MY_INST_DP_IMP* singleton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_multiton_lock_dp);
    singleton = &gMultitonDataProvider[m_sensor_idx];
  }

  std::shared_ptr<mtk::isphal::v1_0::TuningDataProvider> TDPInstance = nullptr;

  {
    std::lock_guard<std::mutex> lock(singleton->instance_lock);
    TDPInstance = singleton->instance.lock();

    MTKISPHAL_LOGD(
        "[%s] destory instance (FwTripod) for idx %lu, "
        "addr (%p)",
        __FUNCTION__, m_sensor_idx, this);

    bool _isReleaseDBEnabled =
        mtk::isphal::GET_PROP("vendor.camera.tdp.release_db.enable", 1);

    if ((DNGisReleaseDBEnabled || _isReleaseDBEnabled) &&
        TDPInstance.get() == nullptr) {
      releaseSensorTuningDB(m_sensor_idx, m_sensor_dev_id);
    }

    if (nullptr != m_pIspFWTRP) {
      m_pIspFWTRP->destroyInstance();
      m_pIspFWTRP = nullptr;
    }
  }
}

template <class IspGroupType>
bool TuningDataProvider::isInterpolation(
    typename IspGroupType::SubGroupId) const {
  return mtk::isphal::GET_PROP("vendor.dataprovider.interpolation.enable", 1);
}

int TuningDataProvider::sendcmd(kTuningProviderCmd_T cmd,
                                intptr_t arg1,
                                intptr_t arg2) {
  switch (cmd) {
    case kTuningProviderCmd_getNvram_Feature_interpolation:
      // getNvram_Feature_interpolation(arg1, arg2);
      break;

    case kTuningProviderCmd_CalculateMsf_with_luma_mean:
      // CalculateMsf_with_luma_mean(
      //       *reinterpret_cast<ISP_NVRAM_MSF_T*>(arg1),
      //       *reinterpret_cast<uint32_t*>(arg2));
      break;

    default:
      MTKISPHAL_LOGD("[%s] Unsupport Command(%d)", __FUNCTION__, cmd);
      return -ENOTSUP;
  }
  return 0;
}

int TuningDataProvider::sendcmd(kTuningProviderCmd_T cmd,
                                intptr_t arg1, uint32_t sizeArg1,
                                intptr_t arg2, uint32_t sizeArg2) {
  // not support in IPS7.0
  return 0;
}

void TuningDataProvider::set_scenario_data(
  IspBlockControl* ctrl,
  const NSIspTuning::IDXCACHE_STAGE& stage) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl->base->rMapping_Info
          : ctrl->base_imgsys->rMapping_Info;

  const std::shared_ptr<AllModuleQueryResult>& allresult =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT];

  std::lock_guard<std::mutex> lock(m_Lock);

  if (rMapping_Info.eAction == NSIspTuning::EAction_Capture) {
      m_scenario_capture_history = allresult->scenario_name;
      m_scenario_count = SCENARIO_COUNT_DOWN_NUM;
  } else {
    m_scenario_preview_history = allresult->scenario_name;
    if (m_scenario_count != 0) {
      m_scenario_count--;
    } else {
      m_scenario_capture_history.clear();
    }
  }

  return;
}

void TuningDataProvider::queryTuningIdxAllModuleCamSys(
    uint32_t module_index_count,
    IspBlockControl* ctrl,
    const NSIspTuning::IDXCACHE_STAGE& stage) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl->base->rMapping_Info
          : ctrl->base_imgsys->rMapping_Info;

  if (m_debugScenarioEnable) {
    std::lock_guard<std::mutex> lock(m_Lock);
    std::string version_info = "";
    std::string db_scenario =
      db_vesion_str +
      "STREAM " + m_scenario_preview_history + "," +
      "CAPTURE " + m_scenario_capture_history +"\0";
    MTKISPHAL_LOGD("[%s] db_vesion_str(%s)",
                   db_scenario.c_str(), db_vesion_str.c_str());
    strncpy(ctrl->base->scenario,
      db_scenario.c_str(), sizeof(ctrl->base->scenario));
    ctrl->base->scenario[sizeof(ctrl->base->scenario) - 1] = 0;
  }


  std::shared_ptr<AllModuleQueryResult>& allresult =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT];
  m_idxmgr.queryAllModuleIdxFromDB(rMapping_Info, allresult);
  MTKISPHAL_LOGD_IF(m_debugEnable, "[%s] scenario(%s) %s",
                  __FUNCTION__,
                  allresult->scenario_name.c_str(),
                  TUNING_MAPPING_INFO(rMapping_Info).to_string().c_str());
  if (ctrl->base->sr_para.enable && ctrl->base->streamNddEnable) {
    char buffer[1024] = {};
    auto converter = MappinginfoConverter::createInstance();
    size_t len = std::snprintf(
        buffer, sizeof(buffer),
        "[ATMS] scenario(%s), %s",
        allresult->scenario_name.c_str(),
        TUNING_MAPPING_INFO(rMapping_Info).to_string().c_str());

    auto _sr_para = ctrl->base->sr_para;
    _sr_para.decision_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
    if (len > 0) {
      NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
          ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                 buffer);
    }

    len = 0;
    char buffer_sensor[1024] = {};
    len += snprintf(buffer_sensor + len, sizeof(buffer_sensor) - len,
                    "[ATMS][sensor] %s", path.c_str());
    if (len > 0) {
      NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
          ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                 buffer_sensor);
    }

    if (m_debugScenarioEnable) {
      len = 0;
      char buffer_ver[1024] = {};
      len += snprintf(buffer_ver + len, sizeof(buffer_ver) - len,
                      "[ATMS][VERSION_INFO] %s", db_vesion_str.c_str());
      if (len > 0) {
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_ver);
      }
    }

    int module_per_line = 15;
    int line_num = (EModuleDB_NUM / module_per_line) + 1;

    for (int line = 0; line < line_num; line++) {
      len = 0;
      char buffer_index[1024] = {};

      len += snprintf(buffer_index + len, sizeof(buffer_index) - len,
                      "[ATMS][Index]");

      int module = line * module_per_line;
      for (int i = 0; i < module_per_line; i++) {
        int module = line * module_per_line + i;
        if (module < EModuleDB_NUM)
          len += snprintf(buffer_index + len, sizeof(buffer_index) - len,
                          " %s:(%d)", converter->factorToStringModule(module),
                          allresult->idxBase[module]);
      }

      if (len > 0) {
        auto _sr_para = ctrl->base->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_index);
      }
    }
  }

  for (uint32_t i = 0; i < module_index_count; i++) {
    if (ctrl->module_enable[i]) {
      ctrl->module_nvram_index[i] =
          allresult->idxBase[ctrl->module_nvram_group[i]];
    }
  }

  return;
}

void TuningDataProvider::queryTuningIdxAllModuleImgSys(
    uint32_t module_index_count,
    IspBlockControl* ctrl,
    const NSIspTuning::IDXCACHE_STAGE& stage) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (stage == NSIspTuning::IDXCACHE_STAGE_P1)
          ? ctrl->base->rMapping_Info
          : ctrl->base_imgsys->rMapping_Info;

  std::shared_ptr<AllModuleQueryResult>& allresult =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT];
  m_idxmgr.queryAllModuleIdxFromDB(rMapping_Info, allresult);

  if (m_debugScenarioEnable)
    set_scenario_data(ctrl, stage);

  MTKISPHAL_LOGD_IF(m_debugEnable, "[%s] scenario(%s) %s",
                    __FUNCTION__,
                    allresult->scenario_name.c_str(),
                    TUNING_MAPPING_INFO(rMapping_Info).to_string().c_str());
  if (ctrl->base->sr_para.enable && ctrl->base->streamNddEnable) {
    char buffer[1024] = {};
    auto converter = MappinginfoConverter::createInstance();
    size_t len = std::snprintf(
        buffer, sizeof(buffer),
        "[ATMS] scenario(%s) %s",
        allresult->scenario_name.c_str(),
        TUNING_MAPPING_INFO(rMapping_Info).to_string().c_str());

    auto _sr_para = ctrl->base_imgsys->sr_para;
    _sr_para.decision_param.decisionType =
        NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
    if (len > 0) {
      NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
          ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                 buffer);
    }

    len = 0;
    char buffer_sensor[1024] = {};
    len += snprintf(buffer_sensor + len, sizeof(buffer_sensor) - len,
                    "[ATMS][sensor] %s", path.c_str());
    if (len > 0) {
      NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
          ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                 buffer_sensor);
    }

    int module_per_line = 15;
    int line_num = (EModuleDB_NUM / module_per_line) + 1;

    for (int line = 0; line < line_num; line++) {
      len = 0;
      char buffer_index[1024] = {};

      len += snprintf(buffer_index + len, sizeof(buffer_index) - len,
                      "[ATMS][Index]");

      int module = line * module_per_line;
      for (int i = 0; i < module_per_line; i++) {
        int module = line * module_per_line + i;
        if (module < EModuleDB_NUM)
          len += snprintf(buffer_index + len, sizeof(buffer_index) - len,
                          " %s:(%d)", converter->factorToStringModule(module),
                          allresult->idxBase[module]);
      }

      if (len > 0) {
        auto _sr_para = ctrl->base_imgsys->sr_para;
        _sr_para.decision_param.decisionType =
            NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   buffer_index);
      }
    }
  }

  for (uint32_t i = 0; i < module_index_count; i++) {
    ctrl->module_nvram_index[i] =
        allresult->idxBase[ctrl->module_nvram_group[i]];
  }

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
                &(ctrl->base->rMapping_Info))
          : *reinterpret_cast<NSIspTuning::CAM_IDX_QRY_COMB_ISP7*>(
                &(ctrl->base_imgsys->rMapping_Info));

  get_index_with_int_info(eValType,
    idxmgr, ctrl->all_result[eValType],
    qry, ctrl->base->int_sys_info);

  ctrl->all_result_status[eValType] = true;
  return;
}

void TuningDataProvider::get_index_with_int_info(IDXCACHE_VALTYPE eValType,
                        NSIspTuning::IdxCache* idxmgr,
                        std::shared_ptr<AllModuleQueryResult>& allresult,
                        CAM_IDX_QRY_COMB_ISP7& qry,
                        interpolation_sys_info& info) {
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
      _qry.eLV = (NSIspTuning::ELV_T)info.idx_lv_u;
      break;
    }
    case IDXCACHE_VALTYPE_LOWERLV: {
      _qry.eLV = (NSIspTuning::ELV_T)info.idx_lv_l;
      break;
    }
    case IDXCACHE_VALTYPE_LOWERLV_LOWERCT: {
      _qry.eLV = (NSIspTuning::ELV_T)info.idx_lv_l;
      _qry.eCT = (NSIspTuning::ECT_T)info.idx_ct_l;
      break;
    }
    case IDXCACHE_VALTYPE_LOWERLV_UPPERCT: {
      _qry.eLV = (NSIspTuning::ELV_T)info.idx_lv_l;
      _qry.eCT = (NSIspTuning::ECT_T)info.idx_ct_u;
      break;
    }
    case IDXCACHE_VALTYPE_UPPERLV_LOWERCT: {
      _qry.eLV = (NSIspTuning::ELV_T)info.idx_lv_u;
      _qry.eCT = (NSIspTuning::ECT_T)info.idx_ct_l;
      break;
    }
    case IDXCACHE_VALTYPE_UPPERLV_UPPERCT: {
      _qry.eLV = (NSIspTuning::ELV_T)info.idx_lv_u;
      _qry.eCT = (NSIspTuning::ECT_T)info.idx_ct_u;
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      _qry.eZoom = (NSIspTuning::EZoom_T)info.idx_zoom_l;
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      _qry.eZoom = (NSIspTuning::EZoom_T)info.idx_zoom_u;
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      _qry.eZoom = (NSIspTuning::EZoom_T)info.idx_zoom_l;
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      _qry.eZoom = (NSIspTuning::EZoom_T)info.idx_zoom_u;
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_LOWERRATIO: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      _qry.eRatio = (NSIspTuning::ERatio_T)info.idx_ratio_l;
      break;
    }
    case IDXCACHE_VALTYPE_LOWERISO_UPPERRATIO: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_l),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      _qry.eRatio = (NSIspTuning::ERatio_T)info.idx_ratio_u;
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_LOWERRATIO: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      _qry.eRatio = (NSIspTuning::ERatio_T)info.idx_ratio_l;
      break;
    }
    case IDXCACHE_VALTYPE_UPPERISO_UPPERRATIO: {
      ::memcpy(&(_qry.eISO), &(info.idx_iso_u),
               sizeof(NSIspTuning::EISO_T) * NVRAM_ISP_REGS_ISO_GROUP_NUM);
      _qry.eRatio = (NSIspTuning::ERatio_T)info.idx_ratio_u;
      break;
    }
    default:
      break;
  }

  idxmgr->queryAllModuleIdxFromDB(_qry, allresult);

  return;
}



template <EModuleDB_T Module>
inline static void* getTuning_single_db(IDXCACHE_VALTYPE eValType,
                  NSIspTuning::IdxCache* idxmgr,
                  TuningDataProvider* dataprovider,
                  std::shared_ptr<AllModuleQueryResult>& allresult,
                  CAM_IDX_QRY_COMB_ISP7& qry,
                  interpolation_sys_info& info,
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
  CAM_IDX_QRY_COMB_ISP7& qry,
  interpolation_sys_info& info,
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
//
// IspGroupType_AKS
//
template <>
int TuningDataProvider::readData<IspGroupType_AKS, IspGroupType_AKS::DBType>(
    IspGroupType_AKS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_AKS::SubGroupId gid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  AKS_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_AKS, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_AKS>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_AKS::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_AKS::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_AKS::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_AKS::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_AKS::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_AKS>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_LOWERISO_LOWERRATIO, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_AKS];

  IspGroupType_AKS::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_AKS, &interpInfo, p_out);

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
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BPC_BPC_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_BPC_BPC, &history, ctrl->base->tripodOutput.storeMeta_flag);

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

  // for iso strategy info
  CAM_IDX_QRY_COMB_ISP7 _qry = {};
  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ::memcpy(&_qry, &(ctrl->base->rMapping_Info),
         sizeof(CAM_IDX_QRY_COMB_ISP7));
  } else {
    ::memcpy(&_qry, &(ctrl->base_imgsys->rMapping_Info),
       sizeof(CAM_IDX_QRY_COMB_ISP7));
  }

  ::memcpy(&(_qry.eISO[0]),
           &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_l[0]),
          sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);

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
#ifndef ISP_HAL_MT6879
      case IspGroupType_BPC::SubGroupId_R3:
        return getTuning_IsoZoom_db<EModuleDB_BPC_BPC_R3>(
                  &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                  IspGroupType_BPC::DBType));
#endif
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
    MTKISPHAL_LOGE("get BPC tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_BPC>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  int group_idx = [&]() {
    switch (sgid) {
      case IspGroupType_BPC::SubGroupId_R1:
      case IspGroupType_BPC::SubGroupId_T1:
        return _allresult->isoGroup[EModuleDB_BPC_BPC];
      case IspGroupType_BPC::SubGroupId_R2:
        return _allresult->isoGroup[EModuleDB_BPC_BPC_R2];
#ifndef ISP_HAL_MT6879
      case IspGroupType_BPC::SubGroupId_R3:
        return _allresult->isoGroup[EModuleDB_BPC_BPC_R3];
#endif
      default:
        break;
    }
    return _allresult->isoGroup[EModuleDB_BPC_BPC];
  }();

  IspGroupType_BPC::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[iso_type_idx].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    _int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    _int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  MTKISPHAL_LOGD_IF(m_debugEnable,
                    "FrmId(%lu), BPC (%d), isoType(%d), ISO(%d), Idx(%d, %d), "
                    "BPC_OBC_ZOFST ULF (%d, %d, %d)",
                    ctrl->base->u8Id, sgid, iso_type_idx,
                    ctrl->base->isp_iso_info[iso_type_idx].isp_iso_value,
                    _allresult->idxBase[EModuleDB_BPC_BPC],
                    _allresult->idxBase[EModuleDB_BPC_BPC_R2],
                    tuningUL->BPC_OBC_ZOFST,
                    tuningLL->BPC_OBC_ZOFST,
                    p_out->BPC_OBC_ZOFST);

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
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BPC_CT_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_BPC_CT, &history, ctrl->base->tripodOutput.storeMeta_flag);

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

  // for iso strategy info
  CAM_IDX_QRY_COMB_ISP7 _qry = {};
  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ::memcpy(&_qry, &(ctrl->base->rMapping_Info),
         sizeof(CAM_IDX_QRY_COMB_ISP7));
  } else {
    ::memcpy(&_qry, &(ctrl->base_imgsys->rMapping_Info),
       sizeof(CAM_IDX_QRY_COMB_ISP7));
  }

  ::memcpy(&(_qry.eISO[0]),
           &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_l[0]),
          sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);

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
#ifndef ISP_HAL_MT6879
      case IspGroupType_CT::SubGroupId_R3:
        return getTuning_IsoZoom_db<EModuleDB_BPC_CT_R3>(
                  &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                  IspGroupType_CT::DBType));
#endif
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
    MTKISPHAL_LOGE("get CT tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_CT>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  int group_idx = [&]() {
    switch (sgid) {
      case IspGroupType_CT::SubGroupId_R1:
      case IspGroupType_CT::SubGroupId_T1:
        return _allresult->isoGroup[EModuleDB_BPC_CT];
      case IspGroupType_CT::SubGroupId_R2:
        return _allresult->isoGroup[EModuleDB_BPC_CT_R2];
#ifndef ISP_HAL_MT6879
      case IspGroupType_CT::SubGroupId_R3:
        return _allresult->isoGroup[EModuleDB_BPC_CT_R3];
#endif
      default:
        break;
    }
    return _allresult->isoGroup[EModuleDB_BPC_CT];
  }();

  IspGroupType_CT::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[iso_type_idx].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    _int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    _int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_BPC_CT, &interpInfo, p_out);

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
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  BPC_PDC_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_BPC_PDC, &history, ctrl->base->tripodOutput.storeMeta_flag);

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

  // for iso strategy info
  CAM_IDX_QRY_COMB_ISP7 _qry = {};
  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ::memcpy(&_qry, &(ctrl->base->rMapping_Info),
         sizeof(CAM_IDX_QRY_COMB_ISP7));
  } else {
    ::memcpy(&_qry, &(ctrl->base_imgsys->rMapping_Info),
       sizeof(CAM_IDX_QRY_COMB_ISP7));
  }

  ::memcpy(&(_qry.eISO[0]),
           &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_l[0]),
          sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);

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
#ifndef ISP_HAL_MT6879
      case IspGroupType_PDC::SubGroupId_R3:
        return getTuning_IsoZoom_db<EModuleDB_BPC_PDC_R3>(
                  &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                  IspGroupType_PDC::DBType));
#endif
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
    MTKISPHAL_LOGE("get PDC tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_PDC>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  int group_idx = [&]() {
    switch (sgid) {
      case IspGroupType_PDC::SubGroupId_R1:
      case IspGroupType_PDC::SubGroupId_T1:
        return _allresult->isoGroup[EModuleDB_BPC_PDC];
      case IspGroupType_PDC::SubGroupId_R2:
        return _allresult->isoGroup[EModuleDB_BPC_PDC_R2];
#ifndef ISP_HAL_MT6879
      case IspGroupType_PDC::SubGroupId_R3:
        return _allresult->isoGroup[EModuleDB_BPC_PDC_R3];
#endif
      default:
        break;
    }
    return _allresult->isoGroup[EModuleDB_BPC_PDC];
  }();

  IspGroupType_PDC::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[iso_type_idx].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    _int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    _int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_BPC_PDC, &interpInfo, p_out);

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
  const auto tuningByLv = getTuning_Lv_db<EModuleDB_CCM>(
      &m_idxmgr, stage, this, ctrl, sizeof(isp_ccm_Param));
  const auto tuningLL = reinterpret_cast<IspGroupType_CCM::DBType*>(
      std::get<TupleIdx_LL>(tuningByLv));
  const auto tuningUU = reinterpret_cast<IspGroupType_CCM::DBType*>(
      std::get<TupleIdx_UU>(tuningByLv));

  if (!tuningLL || !tuningUU) {
    return -EINVAL;
  }

#if 1
  //   AAA_TRACE_ALG(tuningSmooth_CCM);

  auto pCcmMgr = CcmMgr::getInstance(m_sensor_idx, ctrl->base->user_id);

  pCcmMgr->tuningSmooth_CCM(p_out, ctrl->base->isp_alg_ver.sCCM, ctrl,
            (const isp_ccm_Param&)*tuningUU,
            (const isp_ccm_Param&)*tuningLL,
            m_all_interval.Lv_Env[ctrl->base->int_sys_info.idx_lv_u],
            m_all_interval.Lv_Env[ctrl->base->int_sys_info.idx_lv_l],
            stage);

// AAA_TRACE_END_ALG;
#endif

  return 0;
}

//
// IspGroupType_CNR
//
template <>
int TuningDataProvider::readData<IspGroupType_CNR, IspGroupType_CNR::DBType>(
    IspGroupType_CNR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_CNR::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  CNR_CNR_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_CNR_CNR, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_CNR_CNR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_CNR::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_CNR::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_CNR::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_CNR::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_CNR::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get CNR tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_CNR>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_CNR_CNR];

  IspGroupType_CNR::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_CNR_CNR, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_CCR
//
template <>
int TuningDataProvider::readData<IspGroupType_CCR, IspGroupType_CCR::DBType>(
    IspGroupType_CCR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_CCR::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  CNR_CCR_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_CNR_CCR, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_CNR_CCR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_CCR::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_CCR::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_CCR::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_CCR::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_CCR::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get CCR tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_CCR>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_CNR_CCR];

  IspGroupType_CCR::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_CNR_CCR, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_ABF
//
template <>
int TuningDataProvider::readData<IspGroupType_ABF, IspGroupType_ABF::DBType>(
    IspGroupType_ABF::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_ABF::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  CNR_ABF_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_CNR_ABF, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_CNR_ABF>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_ABF::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_ABF::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_ABF::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_ABF::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_ABF::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get ABF tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_ABF>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_CNR_ABF];

  IspGroupType_ABF::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_CNR_ABF, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_EE
//
template <>
int TuningDataProvider::readData<IspGroupType_EE, IspGroupType_EE::DBType>(
    IspGroupType_EE::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_EE::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  EE_history* history = nullptr;
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_EE, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_EE>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_EE::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_EE::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_EE::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_EE::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_EE::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get EE tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_EE>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_EE];

  IspGroupType_EE::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_EE, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_DGN
//
template <>
int TuningDataProvider::readData<IspGroupType_DGN, IspGroupType_DGN::DBType>(
    IspGroupType_DGN::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_DGN::SubGroupId gid,
    IspBlockControl* ctrl) {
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
    IspGroupType_DM::SubGroupId gid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  DM_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DM, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_DM>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_DM::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_DM::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_DM::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_DM::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_DM::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get DM tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_DM>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_DM];

  IspGroupType_DM::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_DM, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_FRZ
//
template <>
int TuningDataProvider::readData<IspGroupType_FRZ, IspGroupType_FRZ::DBType>(
    IspGroupType_FRZ::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FRZ::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FRZ_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FRZ, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FRZ>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_FRZ::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_FRZ::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_FRZ::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_FRZ::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_FRZ::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get FRZ tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_FRZ>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);

  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_FRZ];

  IspGroupType_FRZ::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_FRZ, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_FUS
//
template <>
int TuningDataProvider::readData<IspGroupType_FUS, IspGroupType_FUS::DBType>(
    IspGroupType_FUS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FUS::SubGroupId gid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_FUS_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_FUS, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FW_FUS>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_FUS::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_FUS::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_FUS::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_FUS::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_FUS::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get FUS tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_FUS>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
  } else {
    std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
    m_idxmgr.queryAllModuleIdxFromDB(ctrl->base->rMapping_Info, allresult);

    int group_idx = allresult->isoGroup[EModuleDB_FW_FUS];

    IspGroupType_FUS::InterpInfoType interpInfo = {
      .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                      ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
      .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                      ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
      .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                      ctrl->base->int_sys_info.idx_zoom_u]),
      .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                      ctrl->base->int_sys_info.idx_zoom_l]),
      .Upper_Iso_Lower_zoom = tuningUL,
      .Lower_Iso_Lower_zoom = tuningLL,
      .Upper_Iso_Upper_zoom = tuningUU,
      .Lower_Iso_Upper_zoom = tuningLU,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = false,
      .frameNum = ctrl->base->u8Id,
      .history = static_cast<void*>(history),
    };

    ISP_INTERPOLATION(EModuleDB_FW_FUS, &interpInfo, p_out);

    MTKISPHAL_LOGD_IF(
        m_debugEnable,
        "FrmId(%lu), FUS, ISO(%d), Idx(%d), FW_FUS_OSC_TH ULF(%d, %d, %d), "
        "ISO(%d,%d)",
        ctrl->base->u8Id, ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
        allresult->idxBase[EModuleDB_FW_FUS], tuningUL->FW_FUS_OSC_TH,
        tuningLL->FW_FUS_OSC_TH, p_out->FW_FUS_OSC_TH,
        m_all_interval.Iso_Env[group_idx][
          ctrl->base->int_sys_info.idx_iso_u[group_idx]],
        m_all_interval.Iso_Env[group_idx][
          ctrl->base->int_sys_info.idx_iso_l[group_idx]]);
  }

  return 0;
}

//
// IspGroupType_FUS
//
template <>
int TuningDataProvider::readData<IspGroupType_FUS, IspGroupType_FUS::NR_DBType>(
    IspGroupType_FUS::NR_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FUS::SubGroupId gid,
    IspBlockControl* ctrl) {
  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FW_FUS_NR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_FUS::NR_DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_FUS::NR_DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  if (!tuningLL) {
    MTKISPHAL_LOGE("get FUS NR tuning Fail");
    return -EINVAL;
  }

  *p_out = *tuningLL;

  return 0;
}

//
// IspGroupType_FUS
//
template <>
int TuningDataProvider::readData<IspGroupType_FUS, IspGroupType_FUS::NM_DBType>(
    IspGroupType_FUS::NM_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FUS::SubGroupId gid,
    IspBlockControl* ctrl) {
  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FW_FUS_NM>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_FUS::NM_DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_FUS::NM_DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  if (!tuningLL) {
    MTKISPHAL_LOGE("get FUS NM tuning Fail");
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
                                 IspGroupType_FUS::CFG_DBType>(
    IspGroupType_FUS::CFG_DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_FUS::SubGroupId gid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_FUS_CFG_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_FUS_CFG, &history,
    ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FW_FUS_CFG>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_FUS::CFG_DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_FUS::CFG_DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_FUS::CFG_DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_FUS::CFG_DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_FUS::CFG_DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get FUS tuning Fail");

    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_FUS>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
  } else {
    std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
    m_idxmgr.queryAllModuleIdxFromDB(ctrl->base->rMapping_Info, allresult);

    int group_idx = allresult->isoGroup[EModuleDB_FW_FUS_CFG];

    IspGroupType_FUS::InterpInfoType interpInfo = {
      .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
      .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
      .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                      ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
      .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                      ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
      .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                      ctrl->base->int_sys_info.idx_zoom_u]),
      .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                      ctrl->base->int_sys_info.idx_zoom_l]),
      .Upper_Iso_Lower_zoom = tuningUL,
      .Lower_Iso_Lower_zoom = tuningLL,
      .Upper_Iso_Upper_zoom = tuningUU,
      .Lower_Iso_Upper_zoom = tuningLU,
      .tripodOutput =
        reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
      .skipTemporalSmooth = false,
      .frameNum = ctrl->base->u8Id,
      .history = static_cast<void*>(history),
    };

    ISP_INTERPOLATION(EModuleDB_FW_FUS_CFG, &interpInfo, p_out);

    MTKISPHAL_LOGD_IF(
        m_debugEnable,
        "FrmId(%lu), FUS_CFG, ISO(%d), Idx(%d), FW_FUS_RSV7 ULF(%d, %d, %d), "
        "ISO(%d,%d)",
        ctrl->base->u8Id, ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
        allresult->idxBase[EModuleDB_FW_FUS_CFG], tuningUL->FW_FUS_RSV7,
        tuningLL->FW_FUS_RSV7, p_out->FW_FUS_RSV7,
        m_all_interval.Iso_Env[group_idx][
          ctrl->base->int_sys_info.idx_iso_u[group_idx]],
        m_all_interval.Iso_Env[group_idx][
          ctrl->base->int_sys_info.idx_iso_l[group_idx]]);
  }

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
    IspGroupType_FUS::SubGroupId gid,
    IspBlockControl* ctrl) {
  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_SW_VHDR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_FUS::SWHDR_DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_FUS::SWHDR_DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  if (!tuningLL) {
    MTKISPHAL_LOGE("get FUS SW HDR tuning Fail");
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
    IspGroupType_G2C::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_G2C::SubGroupId gid,
    IspBlockControl* ctrl) {
  /// there is no getNvram behavior in G2C
  return 0;
}

//
// IspGroupType_G2CX
//
template <>
int TuningDataProvider::readData<IspGroupType_G2CX, IspGroupType_G2CX::DBType>(
    IspGroupType_G2CX::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_G2CX::SubGroupId gid,
    IspBlockControl* ctrl) {
  // there is no getNvram behavior in G2CX
  return 0;
}

//
// IspGroupType_GGM
//
template <>
int TuningDataProvider::readData<IspGroupType_GGM, IspGroupType_GGM::DBType>(
    IspGroupType_GGM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_GGM::SubGroupId gid,
    IspBlockControl* ctrl) {
  // GGM use toneDB
  return 0;
}

//
// IspGroupType_HLR
//
template <>
int TuningDataProvider::readData<IspGroupType_HLR, IspGroupType_HLR::DBType>(
    IspGroupType_HLR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_HLR::SubGroupId gid,
    IspBlockControl* ctrl) {
  // HLR use toneDB
  return 0;
}

//
// IspGroupType_IGGM
//
template <>
int TuningDataProvider::readData<IspGroupType_IGGM, IspGroupType_IGGM::DBType>(
    IspGroupType_IGGM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_IGGM::SubGroupId,
    IspBlockControl* ctrl) {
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
    IspGroupType_LSC::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_RA_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_RA, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByLv = getTuning_Lv_db<EModuleDB_FW_RA>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_LSC::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_LSC::DBType*>(
      std::get<TupleIdx_LL>(tuningByLv));
  const auto tuningUU = reinterpret_cast<IspGroupType_LSC::DBType*>(
      std::get<TupleIdx_UU>(tuningByLv));

  if (!tuningLL || !tuningUU) {
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_LSC>();
  *p_out = *tuningLL;
  // no need to interpolation
  if (false == b_calculation) {
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);

  IspGroupType_LSC::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->ae_info.isp_data.i4RealLightValue_x10,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = m_all_interval.Lv_Env[ctrl->base->int_sys_info.idx_lv_u],
    .u4LowerISO = m_all_interval.Lv_Env[ctrl->base->int_sys_info.idx_lv_l],
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUU,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLL,
    .isLvInterp = true,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_FW_RA, &interpInfo, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_LSC_ISOBASE,
                                 IspGroupType_LSC_ISOBASE::DBType>(
    IspGroupType_LSC_ISOBASE::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_LSC_ISOBASE::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_RA_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_RA, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FW_RA>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_LSC_ISOBASE::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_LSC_ISOBASE::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_LSC_ISOBASE::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_LSC_ISOBASE::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_LSC_ISOBASE::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get DM tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_LSC_ISOBASE>();
  *p_out = *tuningLL;
  // no need to interpolation
  if (false == b_calculation) {
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_FW_RA];

  IspGroupType_LSC_ISOBASE::InterpInfoType interpInfo = {
    .u4RealISO = static_cast<MINT32>(
                    ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value),
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]],
    .u4LowerISO = m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]],
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .isLvInterp = false,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_FW_RA, &interpInfo, p_out);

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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_CONFIG;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);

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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_EN;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);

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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_PARA;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_CAP_CT0_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);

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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_CAP_CT1_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_CAP_CT2_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_LSC_CAPTBL2::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_LSC_CAPTBL2::DBType));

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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_CAP_CT3_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_OTP_CONFIG;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_OTP_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_ZOOM;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_LSC_ZOOM_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_TSF_PARA_EX_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_TSF_DATA_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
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
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_TSF_PARA_TBL;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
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
    IspGroupType_LTM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_LTM::SubGroupId gid,
    IspBlockControl* ctrl) {
  // LTM use toneDB
  return 0;
}

//
// IspGroupType_LTMS
//
template <>
int TuningDataProvider::readData<IspGroupType_LTMS, IspGroupType_LTMS::DBType>(
    IspGroupType_LTMS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_LTMS::SubGroupId,
    IspBlockControl* ctrl) {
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
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  OBC_GRAY_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_OBC_GRAY, &history, ctrl->base->tripodOutput.storeMeta_flag);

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

  // for iso strategy info
  CAM_IDX_QRY_COMB_ISP7 _qry = {};
  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ::memcpy(&_qry, &(ctrl->base->rMapping_Info),
         sizeof(CAM_IDX_QRY_COMB_ISP7));
  } else {
    ::memcpy(&_qry, &(ctrl->base_imgsys->rMapping_Info),
       sizeof(CAM_IDX_QRY_COMB_ISP7));
  }

  ::memcpy(&(_qry.eISO[0]),
           &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_l[0]),
          sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);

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

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
  const auto tuningByIsoZoom = [&]() {
    switch (sgid) {
      case IspGroupType_OBC::SubGroupId_R1:
      case IspGroupType_OBC::SubGroupId_T1:
        return getTuning_IsoZoom_db<EModuleDB_OBC_GRAY>(
                  &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                  IspGroupType_OBC::DBType));
      case IspGroupType_OBC::SubGroupId_R2:
        return getTuning_IsoZoom_db<EModuleDB_OBC_GRAY_R2>(
                  &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                  IspGroupType_OBC::DBType));
#ifndef ISP_HAL_MT6879
      case IspGroupType_OBC::SubGroupId_R3:
        return getTuning_IsoZoom_db<EModuleDB_OBC_GRAY_R3>(
                  &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                  IspGroupType_OBC::DBType));
#endif
      default:
        break;
    }
    return std::make_tuple<void*, void*, void*, void*>(nullptr, nullptr,
                                                       nullptr, nullptr);
  }();
#else
  const auto tuningByIsoZoom =
               getTuning_IsoZoom_db<EModuleDB_OBC_GRAY_R3>(
                 &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                 IspGroupType_OBC::DBType));
#endif

  const auto tuningLL = reinterpret_cast<IspGroupType_OBC::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_OBC::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_OBC::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_OBC::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get OBC_GRAY tuning Fail");
    return -EINVAL;
  }
  const bool b_calculation = isInterpolation<IspGroupType_OBC>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
  int group_idx = [&]() {
    switch (sgid) {
      case IspGroupType_OBC::SubGroupId_R1:
      case IspGroupType_OBC::SubGroupId_T1:
        return _allresult->isoGroup[EModuleDB_OBC_GRAY];
      case IspGroupType_OBC::SubGroupId_R2:
        return _allresult->isoGroup[EModuleDB_OBC_GRAY_R2];
#ifndef ISP_HAL_MT6879
      case IspGroupType_OBC::SubGroupId_R3:
        return _allresult->isoGroup[EModuleDB_OBC_GRAY_R3];
#endif
      default:
        break;
    }
    return _allresult->isoGroup[EModuleDB_OBC_GRAY];
  }();
#else
  int group_idx = _allresult->isoGroup[EModuleDB_OBC_GRAY];
#endif

  IspGroupType_OBC::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[iso_type_idx].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    _int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    _int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_OBC_GRAY, &interpInfo, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_OBC_OFST,
                                 IspGroupType_OBC_OFST::DBType>(
    IspGroupType_OBC_OFST::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_OBC_OFST::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  OBC_OFST_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_OBC_OFST, &history, ctrl->base->tripodOutput.storeMeta_flag);

  uint32_t iso_type_idx = kAfterFUS;
  switch (sgid) {
    case IspGroupType_OBC_OFST::SubGroupId_R1:
      iso_type_idx = kBeforeFUS_R1;
      break;
    case IspGroupType_OBC_OFST::SubGroupId_R2:
      iso_type_idx = kBeforeFUS_R2;
      break;
    case IspGroupType_OBC_OFST::SubGroupId_R3:
      iso_type_idx = kBeforeFUS_R3;
      break;
    case IspGroupType_OBC_OFST::SubGroupId_T1:
    default:
      iso_type_idx = kAfterFUS;
      break;
  }

  // for iso strategy info
  CAM_IDX_QRY_COMB_ISP7 _qry = {};
  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ::memcpy(&_qry, &(ctrl->base->rMapping_Info),
         sizeof(CAM_IDX_QRY_COMB_ISP7));
  } else {
    ::memcpy(&_qry, &(ctrl->base_imgsys->rMapping_Info),
       sizeof(CAM_IDX_QRY_COMB_ISP7));
  }

  ::memcpy(&(_qry.eISO[0]),
           &(ctrl->base->isp_iso_info[iso_type_idx].isp_iso_idx_l[0]),
          sizeof(uint32_t) * NVRAM_ISP_REGS_ISO_GROUP_NUM);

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
      case IspGroupType_OBC_OFST::SubGroupId_R1:
      case IspGroupType_OBC_OFST::SubGroupId_T1:
        return getTuning_IsoZoom_db<EModuleDB_OBC_OFST>(
                  &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                  IspGroupType_OBC_OFST::DBType));
      case IspGroupType_OBC_OFST::SubGroupId_R2:
        return getTuning_IsoZoom_db<EModuleDB_OBC_OFST_R2>(
                  &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                  IspGroupType_OBC_OFST::DBType));
#ifndef ISP_HAL_MT6879
      case IspGroupType_OBC_OFST::SubGroupId_R3:
        return getTuning_IsoZoom_db<EModuleDB_OBC_OFST_R3>(
                  &m_idxmgr, this, _allresult, _qry, _int_sys_info, sizeof(
                  IspGroupType_OBC_OFST::DBType));
#endif
      default:
        break;
    }
    return std::make_tuple<void*, void*, void*, void*>(nullptr, nullptr,
                                                       nullptr, nullptr);
  }();

  const auto tuningLL = reinterpret_cast<IspGroupType_OBC_OFST::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_OBC_OFST::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_OBC_OFST::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_OBC_OFST::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get OBC_OFST tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_OBC_OFST>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  int group_idx = [&]() {
    switch (sgid) {
      case IspGroupType_OBC_OFST::SubGroupId_R1:
      case IspGroupType_OBC_OFST::SubGroupId_T1:
        return _allresult->isoGroup[EModuleDB_OBC_OFST];
      case IspGroupType_OBC_OFST::SubGroupId_R2:
        return _allresult->isoGroup[EModuleDB_OBC_OFST_R2];
#ifndef ISP_HAL_MT6879
      case IspGroupType_OBC_OFST::SubGroupId_R3:
        return _allresult->isoGroup[EModuleDB_OBC_OFST_R3];
#endif
      default:
        break;
    }
    return _allresult->isoGroup[EModuleDB_OBC_OFST];
  }();

  IspGroupType_OBC_OFST::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[iso_type_idx].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    _int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    _int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_OBC_OFST, &interpInfo, p_out);

  MTKISPHAL_LOGD_IF(m_debugEnable,
                    "FrmId(%lu), OBC (%d), isoType(%d), ISO(%d), Idx(%d, %d), "
                    "OBC_OFST ULF (%d, %d, %d)",
                    ctrl->base->u8Id, sgid, iso_type_idx,
                    ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
                    _allresult->idxBase[EModuleDB_OBC_OFST],
                    _allresult->idxBase[EModuleDB_OBC_OFST_R2],
                    tuningUL->OBC_OFST_R,
                    tuningLL->OBC_OFST_R,
                    p_out->OBC_OFST_R);

  return 0;
}

//
// IspGroupType_WB
//
template <>
int TuningDataProvider::readData<IspGroupType_WB, IspGroupType_WB::DBType>(
    IspGroupType_WB::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_WB::SubGroupId,
    IspBlockControl* ctrl) {
  // there is no WB field in ISP_NVRAM_REGISTER_STRUCT
  return 0;
}

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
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
    MTKISPHAL_LOGD("WPE_PARAM_DBType fail");
    return -EINVAL;
  }

  // no need to interpolation
  memcpy(p_out, ptr_current, sizeof(IspGroupType_WPE::DBType));
  return 0;
}
#endif

//
// IspGroupType_ACTS
//
template <>
int TuningDataProvider::readData<IspGroupType_ACTS, IspGroupType_ACTS::DBType>(
    IspGroupType_ACTS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_ACTS::SubGroupId,
    IspBlockControl* ctrl) {
  return 0;
}

//
// IspGroupType_C2G
//
template <>
int TuningDataProvider::readData<IspGroupType_C2G, IspGroupType_C2G::DBType>(
    IspGroupType_C2G::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_C2G::SubGroupId,
    IspBlockControl* ctrl) {
  return 0;
}

//
// IspGroupType_CAC
//
template <>
int TuningDataProvider::readData<IspGroupType_CAC, IspGroupType_CAC::DBType>(
    IspGroupType_CAC::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE stage) {
#if SUPPORT_CAC == 1
  NSIspTuning::EModuleDB_T module = EModuleDB_CAC;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);
  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_CAC::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_CAC::DBType));
#endif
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
    IspGroupType_DRZH2N::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  SW_DRZH2N_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_SW_DRZH2N, &history,
    ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_SW_DRZH2N>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_DRZH2N::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_DRZH2N::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_DRZH2N::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_DRZH2N::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_DRZH2N::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get DRZH2N tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_DRZH2N>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_SW_DRZH2N];

  IspGroupType_DRZH2N::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_SW_DRZH2N, &interpInfo, p_out);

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
    IspGroupType_DRZS4N::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  DRZS4N_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DRZS4N, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_DRZS4N>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_DRZS4N::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_DRZS4N::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_DRZS4N::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_DRZS4N::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_DRZS4N::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get DRZS4N tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_DRZS4N>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_DRZS4N];

  IspGroupType_DRZS4N::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_DRZS4N, &interpInfo, p_out);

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
    qry, EModuleDB_DRZS8T, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = [&]() {
    switch (sgid) {
      case IspGroupType_DRZS8T::SubGroupId_R1:
      case IspGroupType_DRZS8T::SubGroupId_D1:
        return getTuning_IsoZoom_db<EModuleDB_DRZS8T>(
            &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_DRZS8T::DBType));
      case IspGroupType_DRZS8T::SubGroupId_R2:
        return getTuning_IsoZoom_db<EModuleDB_DRZS8T_R2>(
            &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_DRZS8T::DBType));
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
#if SUPPORT_XTRAW == 1
      case IspGroupType_DRZS8T::SubGroupId_T1:
        return getTuning_IsoZoom_db<EModuleDB_DRZS8T_T1>(
            &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_DRZS8T::DBType));
#endif
#endif
      default:
        break;
    }
    return std::make_tuple<void*, void*, void*, void*>(nullptr, nullptr,
                                                       nullptr, nullptr);
  }();

  const auto tuningLL = reinterpret_cast<IspGroupType_DRZS8T::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_DRZS8T::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_DRZS8T::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_DRZS8T::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get DRZS8T tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_DRZS8T>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  std::shared_ptr<AllModuleQueryResult> allresult =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT];

  int group_idx = [&]() {
    switch (sgid) {
      case IspGroupType_DRZS8T::SubGroupId_R1:
      case IspGroupType_DRZS8T::SubGroupId_D1:
        return allresult->isoGroup[EModuleDB_DRZS8T];
      case IspGroupType_DRZS8T::SubGroupId_R2:
        return allresult->isoGroup[EModuleDB_DRZS8T_R2];
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
      case IspGroupType_DRZS8T::SubGroupId_T1:
        return allresult->isoGroup[EModuleDB_DRZS8T_T1];
#endif
      default:
        break;
    }
    return allresult->isoGroup[EModuleDB_DRZS8T];
  }();

  IspGroupType_DRZS8T::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_DRZS8T, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_RZH4N6T
//
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895)
template <>
int TuningDataProvider::readData<IspGroupType_RZH4N6T,
                                 IspGroupType_RZH4N6T::DBType>(
    IspGroupType_RZH4N6T::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_RZH4N6T::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  RZH4N6T_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_RZH4N6T, &history, ctrl->base->tripodOutput.storeMeta_flag);

  uint32_t ClearZoom_Ratio = 100;

  switch (sgid) {
    case IspGroupType_RZH4N6T::SubGroupId_P1A:
      if (ctrl->all_pq_info.port_info[0].is_valid) {
        ClearZoom_Ratio = ctrl->all_pq_info.port_info[0].ratio;
      } else {
        MTKISPHAL_LOGE("invalid PQInfo sgid(%d)", sgid);
        return 0;
      }
      break;
    case IspGroupType_RZH4N6T::SubGroupId_P1B:
      if (ctrl->all_pq_info.port_info[1].is_valid) {
        ClearZoom_Ratio = ctrl->all_pq_info.port_info[1].ratio;
      } else {
        MTKISPHAL_LOGE("invalid PQInfo sgid(%d)", sgid);
        return 0;
      }
      break;
    default:
      return -EINVAL;
  }

  ERatio_T const eIdx_Ratio = map_Ratio_value2index(ClearZoom_Ratio);
  MTKISPHAL_LOGD_IF(m_i4DbCheckLogEn,
    "[CAT][ISP][DB_CHECK][RZH4N6T] magic_num:%d "
    "ClearZoom_Ratio:%d eIdx_Ratio:%d",
    ctrl->base->u8Id, ClearZoom_Ratio, eIdx_Ratio);

  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ctrl->base->rMapping_Info.eRatio = eIdx_Ratio;
  } else {
    ctrl->base_imgsys->rMapping_Info.eRatio = eIdx_Ratio;
  }

  get_RatioIdx_neighbor(*ctrl, eIdx_Ratio, ClearZoom_Ratio);

  const auto tuningByIsoRatio = getTuning_ISORatio_db<EModuleDB_RZH4N6T>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_RZH4N6T::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_RZH4N6T::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoRatio));
  const auto tuningUU = reinterpret_cast<IspGroupType_RZH4N6T::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoRatio));
  const auto tuningLU = reinterpret_cast<IspGroupType_RZH4N6T::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoRatio));
  const auto tuningUL = reinterpret_cast<IspGroupType_RZH4N6T::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoRatio));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get RZH4N6T tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_RZH4N6T>();

  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.rzh4n6t_apply_log", 0);

  MTKISPHAL_LOGD_IF(logEnable,
      "RZH4N6T ClearZoom_Ratio(%d)"
      "eint_sys_info.idx_ratio_u(%d) eint_sys_info.idx_ratio_l(%d)"
      "Ratio_Env_U(%d) Ratio_Env_L(%d)",
      ClearZoom_Ratio, ctrl->base->int_sys_info.idx_ratio_u,
      ctrl->base->int_sys_info.idx_ratio_l,
      m_all_interval.Ratio_Env[ctrl->base->int_sys_info.idx_ratio_u],
      m_all_interval.Ratio_Env[ctrl->base->int_sys_info.idx_ratio_l]);

  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_RZH4N6T];

  IspGroupType_RZH4N6T::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealRatio = ClearZoom_Ratio,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Ratio_Env[
                     ctrl->base->int_sys_info.idx_ratio_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Ratio_Env[
                     ctrl->base->int_sys_info.idx_ratio_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_RZH4N6T, &interpInfo, p_out);

  return 0;
}
#endif

//
// IspGroupType_HPX
//
template <>
int TuningDataProvider::readData<IspGroupType_HPX, IspGroupType_HPX::DBType>(
    IspGroupType_HPX::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_HPX::SubGroupId,
    IspBlockControl* ctrl) {
  return 0;
}

//
// IspGroupType_NDG
//
template <>
int TuningDataProvider::readData<IspGroupType_NDG, IspGroupType_NDG::DBType>(
    IspGroupType_NDG::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_NDG::SubGroupId,
    IspBlockControl* ctrl) {
  return 0;
}

#if SUPPORT_QuadBayer == 1
//
// IspGroupType_QBPC
//
template <>
int TuningDataProvider::readData<IspGroupType_QBPC, IspGroupType_QBPC::DBType>(
    IspGroupType_QBPC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_QBPC::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  QBPC_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_QBPC, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_QBPC>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_QBPC::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_QBPC::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_QBPC::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_QBPC::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_QBPC::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get QBPC tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_QBPC>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_QBPC];

  IspGroupType_QBPC::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_QBPC, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_QRM
//
template <>
int TuningDataProvider::readData<IspGroupType_QRM, IspGroupType_QRM::DBType>(
    IspGroupType_QRM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_QRM::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  QRM_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_QRM, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_QRM>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_QRM::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_QRM::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_QRM::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_QRM::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_QRM::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get QRM tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_QRM>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_QRM];

  IspGroupType_QRM::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_QRM, &interpInfo, p_out);

  return 0;
}
#endif

//
// IspGroupType_REC
//
template <>
int TuningDataProvider::readData<IspGroupType_REC, IspGroupType_REC::DBType>(
    IspGroupType_REC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_REC::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  REC_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_REC, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_REC>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_REC::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_REC::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_REC::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_REC::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_REC::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get REC tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_REC>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_REC];

  IspGroupType_REC::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_REC, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_SNR
//
template <>
int TuningDataProvider::readData<IspGroupType_SNR, IspGroupType_SNR::DBType>(
    IspGroupType_SNR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_SNR::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  SNR_history* history = {};
  uint64_t key = m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_SNR, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_SNR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_SNR::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_SNR::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_SNR::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_SNR::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_SNR::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get SNR tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_SNR>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_SNR];

  IspGroupType_SNR::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_SNR, &interpInfo, p_out);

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
    IspGroupType_SNR_SKIN_LINK::SubGroupId,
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
    MTKISPHAL_LOGE("get FW SNR tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_SNR_SKIN_LINK>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_FW_SNR];

  uint32_t real_iso = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value;

  void* p_exif =
      GET_SW_TAG_POINTER(SNR_FD, sizeof(FaceNR_EXIF_INFO), ctrl->pIspSwTags);

  FaceNR_EXIF_INFO* pAlgoExif = reinterpret_cast<FaceNR_EXIF_INFO*>(p_exif);

#if 1
  ISP_INTERPOLATION_SNR_FD(
      real_iso,
      m_all_interval.Iso_Env[group_idx][
        ctrl->base->int_sys_info.idx_iso_u[group_idx]],  // Upper ISO
      m_all_interval.Iso_Env[group_idx][
        ctrl->base->int_sys_info.idx_iso_l[group_idx]],  // Lower ISO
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
    IspGroupType_SNR_SKIN_LINK::NvramType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_SNR_SKIN_LINK::SubGroupId,
    IspBlockControl* ctrl) {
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
    IspGroupType_SNR_TBL::SubGroupId sgid,
    IspBlockControl* ctrl) {
  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_SNR_TBL>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_SNR_TBL::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_SNR_TBL::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_SNR_TBL::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_SNR_TBL::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_SNR_TBL::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get SNR_TBL tuning Fail");
    return -EINVAL;
  }

  *p_out = *tuningLL;

  return 0;
}

//
// IspGroupType_SNRS
//
template <>
int TuningDataProvider::readData<IspGroupType_SNRS, IspGroupType_SNRS::DBType>(
    IspGroupType_SNRS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_SNRS::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  SNRS_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_SNRS, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_SNRS>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_SNRS::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_SNRS::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_SNRS::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_SNRS::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_SNRS::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get SNRS tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_SNRS>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_SNRS];

  IspGroupType_SNRS::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_SNRS, &interpInfo, p_out);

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
    IspGroupType_SNRS_TBL::SubGroupId sgid,
    IspBlockControl* ctrl) {
  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_SNRS_TBL>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_SNRS_TBL::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_SNRS_TBL::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_SNRS_TBL::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_SNRS_TBL::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_SNRS_TBL::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get SNRS_TBL tuning Fail");
    return -EINVAL;
  }

  *p_out = *tuningLL;

  return 0;
}

//
// IspGroupType_TCY
//
template <>
int TuningDataProvider::readData<IspGroupType_TCY, IspGroupType_TCY::DBType>(
    IspGroupType_TCY::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_TCY::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::EModuleDB_T module = EModuleDB_FW_ME_TCY;
  void* ptr = nullptr;
  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);

  get_module_tuning(module,
                    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT], &ptr,
                    sizeof(IspGroupType_TCY::DBType));

  memcpy(reinterpret_cast<void*>(p_out), ptr, sizeof(IspGroupType_TCY::DBType));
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
    qry, EModuleDB_TDSHP, &history, ctrl->base->tripodOutput.storeMeta_flag);

  uint32_t ClearZoom_Ratio = 100;

  switch (sgid) {
    case IspGroupType_TDSHP::SubGroupId_P1A:
      if (ctrl->all_pq_info.port_info[0].is_valid) {
        ClearZoom_Ratio = ctrl->all_pq_info.port_info[0].ratio;
      } else {
        MTKISPHAL_LOGE("invalid PQInfo sgid(%d)", sgid);
        return 0;
      }
      break;
    case IspGroupType_TDSHP::SubGroupId_P1B:
      if (ctrl->all_pq_info.port_info[1].is_valid) {
        ClearZoom_Ratio = ctrl->all_pq_info.port_info[1].ratio;
      } else {
        MTKISPHAL_LOGE("invalid PQInfo sgid(%d)", sgid);
        return 0;
      }
      break;
    default:
      return -EINVAL;
  }

  ERatio_T const eIdx_Ratio = map_Ratio_value2index(ClearZoom_Ratio);
  MTKISPHAL_LOGD_IF(m_i4DbCheckLogEn,
    "[CAT][ISP][DB_CHECK][TDSHP] magic_num:%lu "
    "ClearZoom_Ratio:%d eIdx_Ratio:%d",
    ctrl->base->u8Id, ClearZoom_Ratio, eIdx_Ratio);

  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ctrl->base->rMapping_Info.eRatio = eIdx_Ratio;
  } else {
    ctrl->base_imgsys->rMapping_Info.eRatio = eIdx_Ratio;
  }

  get_RatioIdx_neighbor(*ctrl, eIdx_Ratio, ClearZoom_Ratio);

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
    MTKISPHAL_LOGE("get TDSHP tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_TDSHP>();

  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.tdshp_apply_log", 0);

  MTKISPHAL_LOGD_IF(logEnable,
        "TDSHP ClearZoom_Ratio(%d)"
        "eint_sys_info.idx_ratio_u(%d) eint_sys_info.idx_ratio_l(%d)"
        "Ratio_Env_U(%d) Ratio_Env_L(%d)",
        ClearZoom_Ratio, ctrl->base->int_sys_info.idx_ratio_u,
        ctrl->base->int_sys_info.idx_ratio_l,
        m_all_interval.Ratio_Env[ctrl->base->int_sys_info.idx_ratio_u],
        m_all_interval.Ratio_Env[ctrl->base->int_sys_info.idx_ratio_l]);

  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_TDSHP];

  IspGroupType_TDSHP::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealRatio = ClearZoom_Ratio,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperRatio = static_cast<MUINT32>(m_all_interval.Ratio_Env[
                     ctrl->base->int_sys_info.idx_ratio_u]),
    .u4LowerRatio = static_cast<MUINT32>(m_all_interval.Ratio_Env[
                     ctrl->base->int_sys_info.idx_ratio_l]),
    .Upper_Iso_Lower_Ratio = tuningUL,
    .Lower_Iso_Lower_Ratio = tuningLL,
    .Upper_Iso_Upper_Ratio = tuningUU,
    .Lower_Iso_Upper_Ratio = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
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
    IspGroupType_HFG::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  TDSHP_HFG_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_TDSHP_HFG, &history,
    ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_TDSHP_HFG>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_HFG::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_HFG::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_HFG::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_HFG::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_HFG::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get HFG tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_HFG>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_TDSHP_HFG];

  IspGroupType_HFG::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_TDSHP_HFG, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_TNC
//
template <>
int TuningDataProvider::readData<IspGroupType_TNC, IspGroupType_TNC::DBType>(
    IspGroupType_TNC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_TNC::SubGroupId,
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

  const auto FD_COLOR_TuningByCTLV = getTuning_LvCt_db<EModuleDB_FD_COLOR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_TNC::FD_COLOR_DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_TNC::FD_COLOR_DBType*>(
      std::get<TupleIdx_LL>(FD_COLOR_TuningByCTLV));
  const auto tuningUU = reinterpret_cast<IspGroupType_TNC::FD_COLOR_DBType*>(
      std::get<TupleIdx_UU>(FD_COLOR_TuningByCTLV));
  const auto tuningLU = reinterpret_cast<IspGroupType_TNC::FD_COLOR_DBType*>(
      std::get<TupleIdx_LU>(FD_COLOR_TuningByCTLV));
  const auto tuningUL = reinterpret_cast<IspGroupType_TNC::FD_COLOR_DBType*>(
      std::get<TupleIdx_UL>(FD_COLOR_TuningByCTLV));

  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGD("FD_COLOR_DBType fail");
    return -EINVAL;
  }
  p_out->PARAM_LL.FD_COLOR = tuningLL;
  p_out->PARAM_UU.FD_COLOR = tuningUU;
  p_out->PARAM_LU.FD_COLOR = tuningLU;
  p_out->PARAM_UL.FD_COLOR = tuningUL;

  const auto C3D_TBL_TuningByCTLV = getTuning_LvCt_db<EModuleDB_C3D_LUT>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_TNC::C3D_TBL_DBType));
  const auto tuningLLC3dTbl =
      reinterpret_cast<IspGroupType_TNC::C3D_TBL_DBType*>(
          std::get<TupleIdx_LL>(C3D_TBL_TuningByCTLV));
  const auto tuningUUC3dTbl =
      reinterpret_cast<IspGroupType_TNC::C3D_TBL_DBType*>(
          std::get<TupleIdx_UU>(C3D_TBL_TuningByCTLV));
  const auto tuningLUC3dTbl =
      reinterpret_cast<IspGroupType_TNC::C3D_TBL_DBType*>(
          std::get<TupleIdx_LU>(C3D_TBL_TuningByCTLV));
  const auto tuningULC3dTbl =
      reinterpret_cast<IspGroupType_TNC::C3D_TBL_DBType*>(
          std::get<TupleIdx_UL>(C3D_TBL_TuningByCTLV));
  if (!tuningLLC3dTbl || !tuningUUC3dTbl || !tuningLUC3dTbl ||
      !tuningULC3dTbl) {
    MTKISPHAL_LOGD("C3D_TBL_DBType fail");
    return -EINVAL;
  }
  p_out->PARAM_LL.C3D_TBL = tuningLLC3dTbl;
  p_out->PARAM_UU.C3D_TBL = tuningUUC3dTbl;
  p_out->PARAM_LU.C3D_TBL = tuningLUC3dTbl;
  p_out->PARAM_UL.C3D_TBL = tuningULC3dTbl;

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
  const auto C3D_TBL_17_TuningByCTLV = getTuning_LvCt_db<EModuleDB_C3D_LUT_17>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_TNC::C3D_TBL17_DBType));
  const auto tuningLLC3dTbl_17 =
      reinterpret_cast<IspGroupType_TNC::C3D_TBL17_DBType*>(
          std::get<TupleIdx_LL>(C3D_TBL_17_TuningByCTLV));
  const auto tuningUUC3dTbl_17 =
      reinterpret_cast<IspGroupType_TNC::C3D_TBL17_DBType*>(
          std::get<TupleIdx_UU>(C3D_TBL_17_TuningByCTLV));
  const auto tuningLUC3dTbl_17 =
      reinterpret_cast<IspGroupType_TNC::C3D_TBL17_DBType*>(
          std::get<TupleIdx_LU>(C3D_TBL_17_TuningByCTLV));
  const auto tuningULC3dTbl_17 =
      reinterpret_cast<IspGroupType_TNC::C3D_TBL17_DBType*>(
          std::get<TupleIdx_UL>(C3D_TBL_17_TuningByCTLV));
  if (!tuningLLC3dTbl_17 || !tuningUUC3dTbl_17 || !tuningLUC3dTbl_17 ||
      !tuningULC3dTbl_17) {
    MTKISPHAL_LOGD("C3D_TBL17_DBType fail");
    return -EINVAL;
  }

  p_out->PARAM_LL.C3D_TBL_17 = tuningLLC3dTbl_17;
  p_out->PARAM_UU.C3D_TBL_17 = tuningUUC3dTbl_17;
  p_out->PARAM_LU.C3D_TBL_17 = tuningLUC3dTbl_17;
  p_out->PARAM_UL.C3D_TBL_17 = tuningULC3dTbl_17;

#endif

  const auto COLOR_TBL_TuningByCTLV = getTuning_LvCt_db<EModuleDB_COLOR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_TNC::COLOR_TBL_DBType));
  const auto tuningLLColorTbl =
      reinterpret_cast<IspGroupType_TNC::COLOR_TBL_DBType*>(
          std::get<TupleIdx_LL>(COLOR_TBL_TuningByCTLV));
  const auto tuningUUColorTbl =
      reinterpret_cast<IspGroupType_TNC::COLOR_TBL_DBType*>(
          std::get<TupleIdx_UU>(COLOR_TBL_TuningByCTLV));
  const auto tuningLUColorTbl =
      reinterpret_cast<IspGroupType_TNC::COLOR_TBL_DBType*>(
          std::get<TupleIdx_LU>(COLOR_TBL_TuningByCTLV));
  const auto tuningULColorTbl =
      reinterpret_cast<IspGroupType_TNC::COLOR_TBL_DBType*>(
          std::get<TupleIdx_UL>(COLOR_TBL_TuningByCTLV));
  if (!tuningLLColorTbl || !tuningUUColorTbl || !tuningLUColorTbl ||
      !tuningULColorTbl) {
    MTKISPHAL_LOGD("COLOR_TBL_DBType fail");
    return -EINVAL;
  }

  p_out->PARAM_LL.COLOR_TBL = tuningLLColorTbl;
  p_out->PARAM_UU.COLOR_TBL = tuningUUColorTbl;
  p_out->PARAM_LU.COLOR_TBL = tuningLUColorTbl;
  p_out->PARAM_UL.COLOR_TBL = tuningULColorTbl;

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
    MTKISPHAL_LOGD("FW_COLOR_ENG_DBType fail");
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
    MTKISPHAL_LOGD("FW_COLORSAT_ENG_DBType fail");
    return -EINVAL;
  }

  p_out->PARAM_LL.FW_COLORSAT_ENG = tuningLLFwColorSat;
  p_out->PARAM_UU.FW_COLORSAT_ENG = tuningUUFwColorSat;
  p_out->PARAM_LU.FW_COLORSAT_ENG = tuningLUFwColorSat;
  p_out->PARAM_UL.FW_COLORSAT_ENG = tuningULFwColorSat;

  const auto LMC_TuningByCTLV = getTuning_LvCt_db<EModuleDB_FW_LMC>(
      &m_idxmgr, stage, this, ctrl,
      sizeof(IspGroupType_TNC::FW_LMC_ENG_DBType));
  const auto tuningLLLmc =
      reinterpret_cast<IspGroupType_TNC::FW_LMC_ENG_DBType*>(
          std::get<TupleIdx_LL>(LMC_TuningByCTLV));
  const auto tuningUULmc =
      reinterpret_cast<IspGroupType_TNC::FW_LMC_ENG_DBType*>(
          std::get<TupleIdx_UU>(LMC_TuningByCTLV));
  const auto tuningLULmc =
      reinterpret_cast<IspGroupType_TNC::FW_LMC_ENG_DBType*>(
          std::get<TupleIdx_LU>(LMC_TuningByCTLV));
  const auto tuningULLmc =
      reinterpret_cast<IspGroupType_TNC::FW_LMC_ENG_DBType*>(
          std::get<TupleIdx_UL>(LMC_TuningByCTLV));
  if (!tuningLLLmc || !tuningUULmc || !tuningLULmc || !tuningULLmc) {
    MTKISPHAL_LOGD("FW_LMC_ENG_DBType fail");
    return -EINVAL;
  }

  p_out->PARAM_LL.FW_LMC_ENG = tuningLLLmc;
  p_out->PARAM_UU.FW_LMC_ENG = tuningUULmc;
  p_out->PARAM_LU.FW_LMC_ENG = tuningLULmc;
  p_out->PARAM_UL.FW_LMC_ENG = tuningULLmc;

  p_out->u4UpperCT = m_all_interval.Ct_Env[ctrl->base->int_sys_info.idx_ct_u];
  p_out->u4LowerCT = m_all_interval.Ct_Env[ctrl->base->int_sys_info.idx_ct_l];
  p_out->i4UpperLV = m_all_interval.Lv_Env[ctrl->base->int_sys_info.idx_lv_u];
  p_out->i4LowerLV = m_all_interval.Lv_Env[ctrl->base->int_sys_info.idx_lv_l];

  const auto ptr_current =
      reinterpret_cast<IspGroupType_TNC::COLOR_PARAM_DBType*>(
          getTuning_Current<EModuleDB_COLOR_PARAM>(
              &m_idxmgr, stage, this, ctrl,
              sizeof(IspGroupType_TNC::COLOR_PARAM_DBType)));
  if (!ptr_current) {
    MTKISPHAL_LOGD("COLOR_PARAM_DBType fail");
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
    IspGroupType_TNR::SubGroupId gid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  SW_TNR_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_SW_TNR, &history, ctrl->base->tripodOutput.storeMeta_flag);

  NSIspTuning::EModuleDB_T module = EModuleDB_SW_TNR;
  void* ptr = nullptr;

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_SW_TNR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_TNR::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_TNR::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_TNR::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_TNR::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_TNR::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    return -EINVAL;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx = ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[module];

  IspGroupType_TNR::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_SW_TNR, &interpInfo, p_out);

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
    IspGroupType_SWMCNR::SubGroupId gid,
    IspBlockControl* ctrl) {
  NSIspTuning::EModuleDB_T module = EModuleDB_SW_MCNR;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(ctrl->base->rMapping_Info, allresult);

  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_SWMCNR::DBType));
  if (nullptr == ptr) {
    return -EINVAL;
  }
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_SWMCNR::DBType));
  return 0;
}

//
// IspGroupType_ME
//
template <>
int TuningDataProvider::readData<IspGroupType_ME, IspGroupType_ME::DBType>(
    IspGroupType_ME::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_ME::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_ME_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_ME, &history, ctrl->base->tripodOutput.storeMeta_flag);

  NSIspTuning::EModuleDB_T module = EModuleDB_FW_ME;
  void* ptr = nullptr;

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FW_ME>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_ME::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_ME::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_ME::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_ME::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_ME::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("LL(%p),UL(%p),UU(%p),LU(%p)", tuningLL, tuningUL, tuningUU,
                   tuningLU);
    return -EINVAL;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_FW_ME];

  IspGroupType_ME::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_FW_ME, &interpInfo, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_ME_CFG_BI,
                                 IspGroupType_ME_CFG_BI::DBType>(
    IspGroupType_ME_CFG_BI::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_ME_CFG_BI::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_ME_CFG_BI_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_ME_CFG_BI, &history,
    ctrl->base->tripodOutput.storeMeta_flag);

  NSIspTuning::EModuleDB_T module = EModuleDB_FW_ME_CFG_BI;
  void* ptr = nullptr;

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FW_ME_CFG_BI>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_ME_CFG_BI::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_ME_CFG_BI::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_ME_CFG_BI::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_ME_CFG_BI::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_ME_CFG_BI::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("LL(%p),UL(%p),UU(%p),LU(%p)", tuningLL, tuningUL, tuningUU,
                   tuningLU);
    return -EINVAL;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx = ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
                      ->isoGroup[EModuleDB_FW_ME_CFG_BI];

  IspGroupType_ME_CFG_BI::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_FW_ME_CFG_BI, &interpInfo, p_out);

  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_ME_CFG_BS,
                                 IspGroupType_ME_CFG_BS::DBType>(
    IspGroupType_ME_CFG_BS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_ME_CFG_BS::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::EModuleDB_T module = EModuleDB_FW_ME_CFG_BS;
  void* ptr = nullptr;

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);

  get_module_tuning(module,
                    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT], &ptr,
                    sizeof(IspGroupType_ME_CFG_BS::DBType));

  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_ME_CFG_BS::DBType));
  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_MM, IspGroupType_MM::DBType>(
    IspGroupType_MM::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MM::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  FW_MM_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_FW_MM, &history, ctrl->base->tripodOutput.storeMeta_flag);

  NSIspTuning::EModuleDB_T module = EModuleDB_FW_MM;
  void* ptr = nullptr;

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_FW_MM>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_MM::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_MM::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_MM::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_MM::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_MM::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("LL(%p),UL(%p),UU(%p),LU(%p)", tuningLL, tuningUL, tuningUU,
                   tuningLU);
    return -EINVAL;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_FW_MM];

  IspGroupType_MM::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_FW_MM, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_ME_TCY
//
template <>
int TuningDataProvider::readData<IspGroupType_ME_TCY,
                                 IspGroupType_ME_TCY::DBType>(
    IspGroupType_ME_TCY::DBType* p_out,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
    NSIspTuning::IDXCACHE_STAGE stage) {
  NSIspTuning::EModuleDB_T module = EModuleDB_FW_ME_TCY;
  void* ptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(qry, allresult);

  get_module_tuning(module, allresult, &ptr,
                    sizeof(IspGroupType_ME_TCY::DBType));
  memcpy(reinterpret_cast<void*>(p_out), ptr,
         sizeof(IspGroupType_ME_TCY::DBType));

  return 0;
}

//
// IspGroupType_TSFS
//
template <>
int TuningDataProvider::readData<IspGroupType_TSFS, IspGroupType_TSFS::DBType>(
    IspGroupType_TSFS::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_TSFS::SubGroupId,
    IspBlockControl* ctrl) {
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
    IspGroupType_MSYUV_MSSNR::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSSNR_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSSNR, &history,
    ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_MSYUV_MSSNR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_MSYUV_MSSNR::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_MSYUV_MSSNR::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_MSYUV_MSSNR::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_MSYUV_MSSNR::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_MSYUV_MSSNR::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_MSYUV_MSSNR>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx = ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
                      ->isoGroup[EModuleDB_MSYUV_MSSNR];

  IspGroupType_MSYUV_MSSNR::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_MSYUV_MSSNR, &interpInfo, p_out);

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
    IspGroupType_MSYUV_MSSNRS::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSSNRS_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSSNRS, &history,
    ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_MSYUV_MSSNRS>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_MSYUV_MSSNRS::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_MSYUV_MSSNRS::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_MSYUV_MSSNRS::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_MSYUV_MSSNRS::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_MSYUV_MSSNRS::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_MSYUV_MSSNRS>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);

  int group_idx = ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
                      ->isoGroup[EModuleDB_MSYUV_MSSNRS];

  IspGroupType_MSYUV_MSSNRS::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_MSYUV_MSSNRS, &interpInfo, p_out);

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
    IspGroupType_MSYUV_MSCNR::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSCNR_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSCNR, &history,
    ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_MSYUV_MSCNR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_MSYUV_MSCNR::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_MSYUV_MSCNR::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_MSYUV_MSCNR::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_MSYUV_MSCNR::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_MSYUV_MSCNR::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_MSYUV_MSCNR>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx = ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
                      ->isoGroup[EModuleDB_MSYUV_MSCNR];

  IspGroupType_MSYUV_MSCNR::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_MSYUV_MSCNR, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_MSYUV_MSCCR
//
template <>
int TuningDataProvider::readData<IspGroupType_MSYUV_MSCCR,
                                 IspGroupType_MSYUV_MSCCR::DBType>(
    IspGroupType_MSYUV_MSCCR::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_MSYUV_MSCCR::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSCCR_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSCCR, &history,
    ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_MSYUV_MSCCR>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_MSYUV_MSCCR::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_MSYUV_MSCCR::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_MSYUV_MSCCR::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_MSYUV_MSCCR::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_MSYUV_MSCCR::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_MSYUV_MSCCR>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);

  int group_idx = ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
                      ->isoGroup[EModuleDB_MSYUV_MSCCR];

  IspGroupType_MSYUV_MSCCR::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_MSYUV_MSCCR, &interpInfo, p_out);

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
    IspGroupType_MSYUV_MSABF::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSABF_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSABF, &history,
    ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_MSYUV_MSABF>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_MSYUV_MSABF::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_MSYUV_MSABF::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_MSYUV_MSABF::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_MSYUV_MSABF::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_MSYUV_MSABF::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_MSYUV_MSABF>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx = ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
                      ->isoGroup[EModuleDB_MSYUV_MSABF];

  IspGroupType_MSYUV_MSABF::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_MSYUV_MSABF, &interpInfo, p_out);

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
    IspGroupType_MSYUV_EE::SubGroupId,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_MSEE_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_MSYUV_MSEE, &history,
    ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_MSYUV_MSEE>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_MSYUV_EE::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_MSYUV_EE::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_MSYUV_EE::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_MSYUV_EE::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_MSYUV_EE::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_MSYUV_EE>();
  // no need to interpolation
  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]
          ->isoGroup[EModuleDB_MSYUV_MSEE];

  IspGroupType_MSYUV_EE::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_MSYUV_MSEE, &interpInfo, p_out);

  return 0;
}

//
// IspGroupType_SLK
//
template <>
int TuningDataProvider::readData<IspGroupType_SLK, IspGroupType_SLK::DBType>(
    IspGroupType_SLK::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_SLK::SubGroupId,
    IspBlockControl* ctrl) {
  return 0;
}

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
//
// IspGroupType_TCC
//
template <>
int TuningDataProvider::readData<IspGroupType_TCC, IspGroupType_TCC::DBType>(
    IspGroupType_TCC::DBType* p_out,
    NSIspTuning::IDXCACHE_STAGE stage,
    IspGroupType_TCC::SubGroupId sgid,
    IspBlockControl* ctrl) {
  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_TCC>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_TCC::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_TCC::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_TCC::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_TCC::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_TCC::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get TCC tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_TCC>();

  *p_out = *tuningLL;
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
    IspGroupType_DRZ8T::SubGroupId sgid,
    IspBlockControl* ctrl) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry = getMappingInfoByStage(ctrl, stage);
  MSYUV_DRZ8T_history* history = {};
  m_ParameterHistoryHandler->getHistoryByMappingInfo(
    qry, EModuleDB_DRZ8T, &history, ctrl->base->tripodOutput.storeMeta_flag);

  const auto tuningByIsoZoom = getTuning_IsoZoom_db<EModuleDB_DRZ8T>(
      &m_idxmgr, stage, this, ctrl, sizeof(IspGroupType_DRZ8T::DBType));
  const auto tuningLL = reinterpret_cast<IspGroupType_DRZ8T::DBType*>(
      std::get<TupleIdx_LL>(tuningByIsoZoom));
  const auto tuningUU = reinterpret_cast<IspGroupType_DRZ8T::DBType*>(
      std::get<TupleIdx_UU>(tuningByIsoZoom));
  const auto tuningLU = reinterpret_cast<IspGroupType_DRZ8T::DBType*>(
      std::get<TupleIdx_LU>(tuningByIsoZoom));
  const auto tuningUL = reinterpret_cast<IspGroupType_DRZ8T::DBType*>(
      std::get<TupleIdx_UL>(tuningByIsoZoom));
  if (!tuningLL || !tuningUL || !tuningUU || !tuningLU) {
    MTKISPHAL_LOGE("get DRZ8T tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_DRZ8T>();

  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_DRZ8T];

  IspGroupType_DRZ8T::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealZoom = ctrl->base->i4ZoomRatio_x100,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_u]),
    .u4LowerZoom = static_cast<MUINT32>(m_all_interval.Zoom_Env[
                     ctrl->base->int_sys_info.idx_zoom_l]),
    .Upper_Iso_Lower_zoom = tuningUL,
    .Lower_Iso_Lower_zoom = tuningLL,
    .Upper_Iso_Upper_zoom = tuningUU,
    .Lower_Iso_Upper_zoom = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_DRZ8T, &interpInfo, p_out);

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
    qry, EModuleDB_URZ6T, &history, ctrl->base->tripodOutput.storeMeta_flag);

  uint32_t ClearZoom_Ratio = 100;

  switch (sgid) {
    case IspGroupType_URZ6T::SubGroupId_P1A:
      if (ctrl->all_pq_info.port_info[0].is_valid) {
        ClearZoom_Ratio = ctrl->all_pq_info.port_info[0].ratio;
      } else {
        MTKISPHAL_LOGE("invalid PQInfo sgid(%d)", sgid);
        return 0;
      }
      break;
    case IspGroupType_URZ6T::SubGroupId_P1B:
      if (ctrl->all_pq_info.port_info[1].is_valid) {
        ClearZoom_Ratio = ctrl->all_pq_info.port_info[1].ratio;
      } else {
        MTKISPHAL_LOGE("invalid PQInfo sgid(%d)", sgid);
        return 0;
      }
      break;
    default:
      return -EINVAL;
  }

  ERatio_T const eIdx_Ratio = map_Ratio_value2index(ClearZoom_Ratio);
  MTKISPHAL_LOGD_IF(m_i4DbCheckLogEn,
    "[CAT][ISP][DB_CHECK][URZ6T] magic_num:%lu "
    "ClearZoom_Ratio:%d eIdx_Ratio:%d",
    ctrl->base->u8Id, ClearZoom_Ratio, eIdx_Ratio);

  if (stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ctrl->base->rMapping_Info.eRatio = eIdx_Ratio;
  } else {
    ctrl->base_imgsys->rMapping_Info.eRatio = eIdx_Ratio;
  }

  get_RatioIdx_neighbor(*ctrl, eIdx_Ratio, ClearZoom_Ratio);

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
    MTKISPHAL_LOGE("get URZ6T tuning Fail");
    return -EINVAL;
  }

  const bool b_calculation = isInterpolation<IspGroupType_URZ6T>();

  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.urz6t_apply_log", 0);

  MTKISPHAL_LOGD_IF(logEnable,
      "URZ6T ClearZoom_Ratio(%d) eint_sys_info.idx_ratio_u(%d)"
      "eint_sys_info.idx_ratio_l(%d) Ratio_Env_U(%d) Ratio_Env_L(%d)",
      ClearZoom_Ratio,
      ctrl->base->int_sys_info.idx_ratio_u,
      ctrl->base->int_sys_info.idx_ratio_l,
      m_all_interval.Ratio_Env[ctrl->base->int_sys_info.idx_ratio_u],
      m_all_interval.Ratio_Env[ctrl->base->int_sys_info.idx_ratio_l]);

  if (b_calculation == false) {
    *p_out = *tuningLL;
    return 0;
  }

  get_ISP_index_db(IDXCACHE_VALTYPE_CURRENT, &m_idxmgr,
                   ctrl, stage);
  int group_idx =
      ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->isoGroup[EModuleDB_URZ6T];

  IspGroupType_URZ6T::InterpInfoType interpInfo = {
    .u4RealISO = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value,
    .u4RealRatio = ClearZoom_Ratio,
    .u4UpperISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_u[group_idx]]),
    .u4LowerISO = static_cast<MUINT32>(m_all_interval.Iso_Env[group_idx][
                    ctrl->base->int_sys_info.idx_iso_l[group_idx]]),
    .u4UpperRatio = static_cast<MUINT32>(m_all_interval.Ratio_Env[
                     ctrl->base->int_sys_info.idx_ratio_u]),
    .u4LowerRatio = static_cast<MUINT32>(m_all_interval.Ratio_Env[
                     ctrl->base->int_sys_info.idx_ratio_l]),
    .Upper_Iso_Lower_Ratio = tuningUL,
    .Lower_Iso_Lower_Ratio = tuningLL,
    .Upper_Iso_Upper_Ratio = tuningUU,
    .Lower_Iso_Upper_Ratio = tuningLU,
    .tripodOutput =
      reinterpret_cast<FW_TRP_OUTPUT_STA*>(&ctrl->base->tripodOutput),
    .skipTemporalSmooth = false,
    .frameNum = ctrl->base->u8Id,
    .history = static_cast<void*>(history),
  };

  ISP_INTERPOLATION(EModuleDB_URZ6T, &interpInfo, p_out);

  return 0;
}
#endif

void TuningDataProvider::get_module_tuning(
    EModuleDB_T module,
    const std::shared_ptr<AllModuleQueryResult>& allresult,
    void** param,
    int param_size) {
  INST_FOR_DB_T* rSingleton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_multiton_lock);
    rSingleton = &gMultitonDbHandle[m_sensor_idx];
  }
  if (rSingleton->mDBHandleFuture.get()) {
    MTKISPHAL_LOGD_IF(m_debugEnable, "get module(%d) tuning with idx(%d)",
                      module, allresult->idxBase[module]);
    std::lock_guard<std::mutex> lock(rSingleton->dbHandle_lock);
    if (!rSingleton->param_size_checked[module]) {
      const db_SubmoduleInfo* moduleInfo =
          isp_db_getSubmoduleInfo(rSingleton->dbHandle, module);
      if (moduleInfo) {
        MTKISPHAL_LOGD_IF(m_debugEnable,
                          "unitSizeDB(%d) unitSizeCode(%d) "
                          "param_size(%d)",
                          moduleInfo->unitSizeDB, moduleInfo->unitSizeCode,
                          param_size);

        if (moduleInfo->unitSizeDB != moduleInfo->unitSizeCode ||
            moduleInfo->unitSizeDB != param_size ||
            moduleInfo->unitSizeCode != param_size) {
          MTKISPHAL_LOGE("[%s] check size fail !! module(%d) unitSizeDB(%d) "
                         "unitSizeCode(%d) param_size(%d)",
                         __FUNCTION__, module, moduleInfo->unitSizeDB,
                         moduleInfo->unitSizeCode, param_size);
          AEE_ASSERT_DB_PRECHECK_FAIL("tuning size Check Fail\n"
                                      "module(%d) unitSizeDB(%d) "
                                      "unitSizeCode(%d) param_size(%d)\n"
                                      "CRDISPATCH_KEY:db_precheck_ALG6",
                                      module, moduleInfo->unitSizeDB,
                                      moduleInfo->unitSizeCode, param_size);
        }

        rSingleton->param_size_checked[module] = true;
      } else {
        MTKISPHAL_LOGE("moduleInfo is null");
      }
    }

    auto _param = isp_db_loadDataFromBinarySingle(rSingleton->dbHandle, module,
                                                  allresult->idxBase[module]);
    if (_param) {
      *param = _param;
    } else {
      MTKISPHAL_LOGE("[DB_Debug] get nullptr from tuning DB. "
                     "sensor_idx(%lu) sensor_dev(%lu) module(%d)",
                     m_sensor_idx, m_sensor_dev_id, module);
    }
  }
  return;
}

int TuningDataProvider::assignDBID(
  void* object, const debug_PropValues_int* input) {
    auto&& sampleObject =
      static_cast<tuning_reload_control_t*>(object);

    if (!input)
        return share_kECInvalidParam;

    // assignDBID here

    // update output
    debug_PropValues_int output{};
    output.values[debug_kPVIIDFunction] = input->values[debug_kPVIIDFunction];
    output.values[debug_kPVIID0] = input->values[debug_kPVIID0];
    output.size = debug_kPVIID0 + 1;

    debug_clearCameraDebugInput(&sampleObject->cameraDebug);
    debug_setCameraDebugValues_int(&sampleObject->cameraDebug,
      &output, nullptr);

    return share_kECSuccess;
}

int TuningDataProvider::reloadDBParam(
  void* object, const debug_PropValues_int* input) {
    auto&& sampleObject = static_cast<tuning_reload_control_t*>(object);

    if (!input)
        return share_kECInvalidParam;

    int sensor_idx =
      sampleObject->cameraDebug.cameraIdx;
    // reloadDBParam here
    MTKISPHAL_LOGD("[%s] [DB_Debug] module(%d) id(%d) sensor_idx(%d)",
                   __FUNCTION__,
                   input->values[debug_kPVIParamSubmodule],
                   input->values[debug_kPVIParamIdentification],
                   sensor_idx);

    INST_FOR_DB_T* rSingleton = nullptr;
    {
      std::lock_guard<std::mutex> lock(g_multiton_lock);
      rSingleton = &gMultitonDbHandle[sensor_idx];
    }
    if (rSingleton->mDBHandleFuture.get()) {
      std::lock_guard<std::mutex> lock(rSingleton->dbHandle_lock);
      isp_db_reloadDataFromBinary(rSingleton->dbHandle,
        input->values[debug_kPVIParamSubmodule],
        input->values[debug_kPVIParamIdentification]);
    }

    // update output
    debug_PropValues_int output{};
    output.values[debug_kPVIParamFunction] =
      input->values[debug_kPVIParamFunction];
    output.values[debug_kPVIParamSubmodule] =
      input->values[debug_kPVIParamSubmodule];
    output.values[debug_kPVIParamIdentification] =
      input->values[debug_kPVIParamIdentification];
    output.size = debug_kPVIParamIdentification + 1;

    debug_clearCameraDebugInput(&sampleObject->cameraDebug);
    debug_setCameraDebugValues_int(&sampleObject->cameraDebug,
      &output, nullptr);

    return share_kECSuccess;
}

int TuningDataProvider::runCameraDebugSample() {
    INST_FOR_DB_T* rSingleton = nullptr;
    int err = 0;
    {
      std::lock_guard<std::mutex> lock(g_multiton_lock);
      rSingleton = &gMultitonDbHandle[m_sensor_idx];
    }
    if (rSingleton->mDBHandleFuture.get()) {
      std::lock_guard<std::mutex> lock(rSingleton->dbHandle_lock);
      err = debug_runCameraDebug(
        &rSingleton->reload_control.cameraDebug);
    }
    return err;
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
    MTKISPHAL_LOGD_IF(m_debugEnable, "Tripod off: aov_mode(%d), "
      "aov_partial_config(%d), action(%d), tripod_en(%d), isGyroMvValid(%d)",
      ctrl.base->aov_mode, ctrl.base->aov_partial_config, action, tripod_en,
      ctrl.base->isGyroMvValid);
    return;
  }

  intptr_t ptr = ctrl.base->sensor_gyro_status.getVa();
  if (NULL == ptr) {
    MTKISPHAL_LOGE("ctrl.base->sensor_gyro_status.getVa() is null");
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

    isp_swmcnr_Param db_swmcnr;
    getSwMcnrDB(ctrl.base->rMapping_Info, &db_swmcnr);

    FW_TRP_EXIF* pExif = nullptr;
    if (sizeof(ctrl.base->tripod_exif) >= sizeof(FW_TRP_EXIF)) {
      pExif = reinterpret_cast<FW_TRP_EXIF*>(ctrl.base->tripod_exif.data());
    } else {
      MTKISPHAL_LOGE("Exif size mismatch: tripod_exif.size(%lu), "
        "sizeof(FW_TRP_EXIF)(%lu)",
        sizeof(ctrl.base->tripod_exif), sizeof(FW_TRP_EXIF));
    }

    TRP_SET_PROC_INFO_STRUCT tripodProcInfo = {
      .gyro_info = fw_gyto_info,
      .pNVRAM_SWMCNR = &db_swmcnr,
      .pfwtrp_system_info = &system_info,
      .pEXIF = pExif,
    };

    INdd* ndd = INdd::getInstance();
    if (ndd && ndd->is_enable_ndd()) {
      MTKISPHAL_LOGD("[%s] NDD category(%d), stage(%d), sensorId(%d)",
        __FUNCTION__,
        ctrl.base->rNdd_info.ndd_category,
        ctrl.base->rNdd_info.ndd_data.stage,
        ctrl.base->rNdd_info.ndd_data.sensorId);
      NddData ndd_data = ctrl.base->rNdd_info.ndd_data;
      ndd_data.stage = ctrl.base->rMapping_Info.eStage;
      ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
        ctrl.base->sr_para.decision_param.staticInfo.sensorId);
      MTKISPHAL_LOGD("[%s] update stage(%d), sensorId(%d)", __FUNCTION__,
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

    MTKISPHAL_LOGD_IF(m_debugEnable,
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

    MTKISPHAL_LOGD_IF(m_debugEnable, "magicNum(%d), mock_en(%d), "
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
    MTKISPHAL_LOGE("Wrong tripod mv(%p), m_pIspFWTRP(%p), mvWidth(%d), "
      "mvHeight(%d), turn tripod off",
      fw_gyto_info.mv, m_pIspFWTRP, ctrl.base->mvWidth, ctrl.base->mvHeight);
  }
  return;
}

void TuningDataProvider::getSwMcnrDB(
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info,
    isp_swmcnr_Param* p_db_swmcnr) {
  void* dbptr = nullptr;
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;
  m_idxmgr.queryAllModuleIdxFromDB(rMapping_Info, allresult);
  get_module_tuning(EModuleDB_SW_MCNR, allresult, &dbptr,
                    sizeof(IspGroupType_SWMCNR::DBType));
  memcpy(reinterpret_cast<void*>(p_db_swmcnr), dbptr,
         sizeof(IspGroupType_SWMCNR::DBType));

  MTKISPHAL_LOGD_IF(m_debugEnable, "isp_swmcnr_Param: "
    "MCNR_DBG_1(%d), MCNR_DBG_2(%d), MCNR_DBG_3(%d), SW_MCNR_CTRL0_rsv_30(%d), "
    "MCNR_DBG_4(%d), MCNR_DBG_5(%d), SW_MCNR_CTRL1_rsv_20(%d), "
    "MCNR_ME_SRCH_RNG_V(%d), MCNR_ME_SRCH_RNG_H(%d), "
    "ME_SRCH_RNG_ZOOM_CROP_EN(%d), SW_MCNR_CTRL2_rsv_17(%d)",
    p_db_swmcnr->MCNR_DBG_1, p_db_swmcnr->MCNR_DBG_2,
    p_db_swmcnr->MCNR_DBG_3, p_db_swmcnr->SW_MCNR_CTRL0_rsv_30,
    p_db_swmcnr->MCNR_DBG_4, p_db_swmcnr->MCNR_DBG_5,
    p_db_swmcnr->SW_MCNR_CTRL1_rsv_20, p_db_swmcnr->MCNR_ME_SRCH_RNG_V,
    p_db_swmcnr->MCNR_ME_SRCH_RNG_H, p_db_swmcnr->ME_SRCH_RNG_ZOOM_CROP_EN,
    p_db_swmcnr->SW_MCNR_CTRL2_rsv_17);
}

NSIspTuning::CAM_IDX_QRY_COMB_ISP7& TuningDataProvider::getMappingInfoByStage(
    IspBlockControl* ctrl, NSIspTuning::IDXCACHE_STAGE stage) {
  return (stage == NSIspTuning::IDXCACHE_STAGE_P1)
           ? *reinterpret_cast<NSIspTuning::CAM_IDX_QRY_COMB_ISP7*>(
               &(ctrl->base->rMapping_Info))
           : *reinterpret_cast<NSIspTuning::CAM_IDX_QRY_COMB_ISP7*>(
               &(ctrl->base_imgsys->rMapping_Info));
}

void TuningDataProvider::releaseSensorTuningDB(size_t sensor_index,
                                               size_t sensor_dev_id) {
  if ((sensor_index != m_sensor_idx) || (sensor_dev_id != m_sensor_dev_id)) {
    MTKISPHAL_LOGE("[%s] fail to release sensor tuning DB", __FUNCTION__);
    return;
  }

  INST_FOR_DB_T* rSingleton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_multiton_lock);
    rSingleton = &gMultitonDbHandle[m_sensor_idx];
  }
  if (rSingleton->mDBHandleFuture.get()) {
    std::lock_guard<std::mutex> lock(rSingleton->dbHandle_lock);
    if (rSingleton->load_db) {
      isp_db_deallocateDBHandle(&rSingleton->dbHandle);
      rSingleton->load_db = false;
      MTKISPHAL_LOGD("[DB_Debug] ISP sensor tuning DB has been reset."
                     " sensor_idx(%lu) sensor_dev(%lu)",
                     m_sensor_idx, m_sensor_dev_id);
    }
  }
}

static std::shared_future<bool> mResetDBFuture;

void TuningDataProvider::resetCameraDB(bool use_customized_db) {
  NSIspTuning::IspTuningCustom::SET_CAMERA_DB_PATH(use_customized_db);
  if (use_customized_db) {
    CAM_ULOGMD("[%s] Reload DB with customized DB.", __FUNCTION__);
  }

  auto resetSensorMappingDB = [=](){
    for (auto it = TDP_sensor_list.begin(); it != TDP_sensor_list.end(); it++) {
      IdxMgr::createInstance(
                static_cast<NSIspTuning::ESensorDev_T>((*it).second))
                  ->releaseSensorMappingDB((*it).second);
    }

    return true;
  };
  mResetDBFuture = std::async(std::launch::async, resetSensorMappingDB);

  TopCtrlDataProvider::getInstance()->releaseTopCtrlDB();
}

void TuningDataProvider::setDNGisReleaseDBEnabled(bool isReleaseDBEnabled) {
  DNGisReleaseDBEnabled = isReleaseDBEnabled;
}

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
