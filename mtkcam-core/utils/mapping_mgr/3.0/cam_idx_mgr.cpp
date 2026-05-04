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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#if MTK_CAM_NEW_NVRAM_SUPPORT
#define LOG_TAG "MtkCam/MappingMgr"

#include "EApp_string.h"
#include "ECustomFeature_string.h"
#include "EFeature_string.h"
#include "EIspProfile_string.h"
#include "EModule_string.h"
#include "ESensorFeature_string.h"
#include "ESensorMode_string.h"
#include "EStage_string.h"

#include <assert.h>
#include <isphalimp/utils/Properties.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <shared_mutex>
#include <array>
#include <algorithm>
#include <list>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include <utility>
#include <cstring>
#include "MyUtils.h"
#include "aaahal/source/Hal3A/utils/property_utils.h"
#include "mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h"
#include "mtkcam-core/utils/allocated_memory.h"
#include "mtkcam-interfaces/utils/debug/Backtrace.h"
#include "mtkcam-interfaces/utils/std/Aee.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONConvertor.h"
#include "private/aaa_utils.h"

#include "BasicModule/auto/isp/isp_db_Type.h"

// *******************
// ******* LOG ((*****
// *******************
#define LOG_QUERY_BASIC (0x1u << 0)
#define LOG_QUERY_FULL (0x1u << 1)
#define LOG_QUERY_DBG (0x1u << 2)
#define LOG_QUERY_CALLER (0x1u << 3)

#define IS_LOG_BASIC (s_bDebugEnable & LOG_QUERY_BASIC)
#define IS_LOG_FULL (s_bDebugEnable & LOG_QUERY_FULL)
#define IS_LOG_DBG (s_bDebugEnable & LOG_QUERY_DBG)
#define IS_LOG_CALLER (s_bDebugEnable & LOG_QUERY_CALLER)

#define IDX_LOGV(fmt, arg...) \
  CAM_ULOGV(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, \
    "[%s] " fmt, __FUNCTION__, ##arg)
#define IDX_LOGD(fmt, arg...) \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, \
    "[%s] " fmt, __FUNCTION__, ##arg)
#define IDX_LOGI(fmt, arg...) \
  CAM_ULOGI(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, \
    "[%s] " fmt, __FUNCTION__, ##arg)
#define IDX_LOGW(fmt, arg...) \
  CAM_ULOGW(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, \
    "[%s] " fmt, __FUNCTION__, ##arg)
#define IDX_LOGE(fmt, arg...) \
  CAM_ULOGE(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, \
    "[%s] " fmt, __FUNCTION__, ##arg)
//
#define IDX_LOGV_IF(cond, ...) \
  do {                         \
    if ((cond)) {              \
      IDX_LOGV(__VA_ARGS__);   \
    }                          \
  } while (0)
#define IDX_LOGD_IF(cond, ...) \
  do {                         \
    if ((cond)) {              \
      IDX_LOGD(__VA_ARGS__);   \
    }                          \
  } while (0)
#define IDX_LOGI_IF(cond, ...) \
  do {                         \
    if ((cond)) {              \
      IDX_LOGI(__VA_ARGS__);   \
    }                          \
  } while (0)
#define IDX_LOGW_IF(cond, ...) \
  do {                         \
    if ((cond)) {              \
      IDX_LOGW(__VA_ARGS__);   \
    }                          \
  } while (0)
#define IDX_LOGE_IF(cond, ...) \
  do {                         \
    if ((cond)) {              \
      IDX_LOGE(__VA_ARGS__);   \
    }                          \
  } while (0)

#define IDX_TRACE_BEGIN(...)            \
  do {                                  \
    if (s_bTraceEnable) {               \
      CAM_TRACE_FMT_BEGIN(__VA_ARGS__); \
    }                                   \
  } while (0)
#define IDX_TRACE_END()    \
  do {                     \
    if (s_bTraceEnable) {  \
      CAM_TRACE_FMT_END(); \
    }                      \
  } while (0)

#if MTKCAM_HAVE_AEE_FEATURE == 1
#define AEE_ASSERT_DB_PRECHECK_FAIL(message, arg...) \
    do { \
        IDX_LOGE("aee_system_exception()"); \
        NSCam::Utils::Aee::triggerAeeException( \
            "IdxMgr", \
            NULL, \
            message, ##arg); \
        IDX_LOGE("raise(SIGKILL)"); \
        raise(SIGKILL);    \
    } while (0)
#else
#define AEE_ASSERT_DB_PRECHECK_FAIL(message, arg...) \
    IDX_LOGE(message, ##arg);
#endif

static MBOOL s_bDebugEnable = MFALSE;
static MBOOL s_bAeeEnable = MFALSE;
static MBOOL s_bTraceEnable = MFALSE;
static MBOOL s_bDumpDebugEnable = MFALSE;
static MBOOL s_bBypassUnnecessaryDBCheck = MFALSE;
static MBOOL s_bPrintMemoryFromDB = MFALSE;

static_assert(DYNAMIC_KEY_DIM_NUM <= 16,
              "Number of Dynamic Key should not exceed 16.");

// *******************
// ***** IdxMask *****
// *******************
IdxMask::IdxMask()
    : m_mod(EModule_NUM),
      dim_ns(0),
      dims(NULL),
      expand(NULL),
      entry_ns(0),
      key_sz(0),
      acc_factor_ns(NULL),
      key(NULL) {}

IdxMask::~IdxMask() {}
MVOID IdxMask::genKey(std::vector<MUINT16>& /* factor */) {
  return;
}
MINT32 IdxMask::compareKey(MUINT32* /* key_in */, MUINT32* /* key_golden */) {
  return MFALSE;
}

// *******************
// ***** IdxMgr ******
// *******************
// helper func
static int char2Int(const char* input) {
  std::stringstream ss;
  ss << input;
  int output = 0;
  ss >> output;
  return output;
}

static std::string toLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c){ return std::tolower(c); });
    return s;
}

static bool hash2int(const char* hash,
                     DYNAMIC_KEY_GROUP& group_idx,
                     uint16_t& result) {
    std::string hash_str = hash;

    size_t found = hash_str.find('_');
    if (found != std::string::npos)
      hash_str = hash_str.substr(found + 1);
    else
      return false;

    if (DYNAMIC_KEY_DIM_NUM != hash_str.length())
      return false;

    for (int i = 0; i < DYNAMIC_KEY_DIM_NUM; ++i) {
      if (isxdigit(hash_str[i])) {
        if (hash_str[i] == '0') {
          group_idx.query[i] = -1;
        } else {
          group_idx.query[i] =
            static_cast<int8_t>(
              std::stoi(hash_str.substr(i, 1), nullptr, 16) - 1);
          result |= (1 << i);
        }
      } else {
        return false;
      }
    }

    return true;
}

static std::vector<std::string> split(const std::string& str,
                                      const string& delim) {
  std::vector<std::string> result;

  if (str == "")
    return result;

  std::string strs = str + delim;
  int pos;

  for (int i = 0; i < strs.size(); ++i) {
    pos = strs.find(delim, i);

    if (pos < strs.size()) {
      std::string s = strs.substr(i, pos - i);
      result.push_back(s);
      i = pos + delim.size() - 1;
    }
  }

  return result;
}

IdxMgr* IdxMgr::createInstance(MUINT32 eSensorDev) {
  static IdxMgr singleton;

  auto idx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (idx < 0) {
    IDX_LOGE("get idx from mapSensorDevToIdx() using [Dev:%d] failed",
             eSensorDev);
    return &singleton;
  }

  if (singleton.m_pIdxMgrImpBase[idx] == nullptr) {
    CAM_TRACE_NAME("IdxMgr_Constructor");
    s_bDebugEnable =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.mapping_mgr.enable", 0);
    s_bAeeEnable =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.mapping_mgr.aee", 0);
    s_bTraceEnable =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.mapping_mgr.trace", 0);
    s_bDumpDebugEnable =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.atms.dump", 0);
    s_bBypassUnnecessaryDBCheck =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.bypass.db_precheck", 0);
    s_bPrintMemoryFromDB =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.mapping_mgr.db_memory", 0);
    singleton.m_pIdxMgrImpBase[idx] = IdxMgrImplBase::getInstance(eSensorDev);
  }

  s_bDebugEnable =
    mtk::isphal::GET_PROP("vendor.debug.mapping_mgr.enable", 0);
  s_bAeeEnable =
    mtk::isphal::GET_PROP("vendor.debug.mapping_mgr.aee", 0);
  s_bTraceEnable =
    mtk::isphal::GET_PROP(
                  "vendor.debug.mapping_mgr.trace", 0);
  s_bDumpDebugEnable =
    mtk::isphal::GET_PROP("vendor.debug.atms.dump", 0);
  s_bBypassUnnecessaryDBCheck =
    mtk::isphal::GET_PROP("vendor.debug.bypass.db_precheck", 0);
  s_bPrintMemoryFromDB =
    mtk::isphal::GET_PROP("vendor.debug.mapping_mgr.db_memory", 0);
  IDX_LOGE_IF((singleton.m_pIdxMgrImpBase[idx] == NULL),
              "[Dev:%d] IdxMgrImplBase::getInstance fail", eSensorDev);
  IDX_LOGD_IF(IS_LOG_BASIC, "[Dev:%d] %p", eSensorDev,
              singleton.m_pIdxMgrImpBase[idx].get());

  return &singleton;
}

IdxMgr::IdxMgr() : m_flag{0},
                   m_error_msg{"Idx_Mgr Not initialized"} {
  for (int i = 0; i < SENSOR_IDX_MAX; ++i) {
    m_pIdxMgrImpBase[i] = nullptr;
  }
}

IdxMgr::~IdxMgr() {
  for (int i = 0; i < SENSOR_IDX_MAX; ++i) {
    m_pIdxMgrImpBase[i] = nullptr;
  }
}

MUINT16 IdxMgr::queryAllModuleIdxFromDB(MUINT32 eSensorDev,
                                        const CAM_IDX_QRY_COMB_ISP7& qry,
                                        AllModuleQueryResult& all_result) {
  auto idx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (idx < 0) {
    IDX_LOGE("get idx from mapSensorDevToIdx() using [Dev:%d] failed",
             eSensorDev);
    return 0;
  }

  if (m_pIdxMgrImpBase[idx]) {
    auto rtnVal =
        m_pIdxMgrImpBase[idx]->queryAllModuleIdxFromDB(qry, all_result);
  } else {
    IDX_LOGE("[Dev:%d] Not initialized", eSensorDev);
  }
  return 0;
}

MVOID IdxMgr::getEnv(MUINT32 eSensorDev,
                     ALL_ISP_INTERVAL& all_interval) {
  auto idx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (idx < 0) {
    IDX_LOGE("get idx from mapSensorDevToIdx() using [Dev:%d] failed",
             eSensorDev);
    return;
  }

  if (m_pIdxMgrImpBase[idx]) {
    m_pIdxMgrImpBase[idx]->getEnv(all_interval);
  } else {
    IDX_LOGE("[Dev:%d] Not initialized", eSensorDev);
  }
  return;
}

MVOID IdxMgr::updateMergeKeyInfo(MUINT32 eSensorDev,
                                 CAM_IDX_QRY_COMB_ISP7& sQry) {
  auto idx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (idx < 0) {
    IDX_LOGE("get idx from mapSensorDevToIdx()using [Dev:%d] failed",
             eSensorDev);
    return;
  }

  if (m_pIdxMgrImpBase[idx]) {
    m_pIdxMgrImpBase[idx]->updateMergeKeyInfo(sQry);
  } else {
    IDX_LOGE("[Dev:%d] Not initialized", eSensorDev);
  }
  return;
}

MVOID IdxMgr::updateLatestMappingInfo(MUINT32 eSensorDev,
                                      const CAM_IDX_QRY_COMB_ISP7& input) {
  auto idx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (idx < 0) {
    IDX_LOGE("get idx from mapSensorDevToIdx() using [Dev:%d] failed",
             eSensorDev);
    return;
  }
  if (m_pIdxMgrImpBase[idx]) {
    m_pIdxMgrImpBase[idx]->updateLatestMappingInfo(input);
  } else {
    IDX_LOGE("[Dev:%d] Idx_Mgr Not initialized", eSensorDev);
  }
  return;
}

MVOID IdxMgr::getLatestMappingInfo(MUINT32 eSensorDev,
                                   CAM_IDX_QRY_COMB_ISP7& output) {
  auto idx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (idx < 0) {
    IDX_LOGE("get idx from mapSensorDevToIdx() using [Dev:%d] failed",
             eSensorDev);
    return;
  }
  if (m_pIdxMgrImpBase[idx]) {
    m_pIdxMgrImpBase[idx]->getLatestMappingInfo(output);
  } else {
    IDX_LOGE("[Dev:%d] Idx_Mgr Not initialized", eSensorDev);
  }
  return;
}

MVOID IdxMgr::updateLatestMappingInfo(MUINT32 eSensorDev,
                      const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& input) {
  auto idx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (idx < 0) {
    IDX_LOGE("get idx from mapSensorDevToIdx() using [Dev:%d] failed",
             eSensorDev);
    return;
  }
  if (m_pIdxMgrImpBase[idx]) {
    m_pIdxMgrImpBase[idx]->updateLatestMappingInfo(input);
  } else {
    IDX_LOGE("[Dev:%d] Idx_Mgr Not initialized", eSensorDev);
  }
  return;
}

MVOID IdxMgr::getLatestMappingInfo(MUINT32 eSensorDev,
                            CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& output) {
  auto idx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (idx < 0) {
    IDX_LOGE("get idx from mapSensorDevToIdx() using [Dev:%d] failed",
             eSensorDev);
    return;
  }
  if (m_pIdxMgrImpBase[idx]) {
    m_pIdxMgrImpBase[idx]->getLatestMappingInfo(output);
  } else {
    IDX_LOGE("[Dev:%d] Idx_Mgr Not initialized", eSensorDev);
  }
  return;
}

std::string& IdxMgr::getSensorDBfilePath(uint32_t sensorIdx) {
  if (m_pIdxMgrImpBase[sensorIdx]) {
    return m_pIdxMgrImpBase[sensorIdx]->getSensorDBfilePath();
  } else {
    IDX_LOGE("[sensorIdx:%d] Idx_Mgr Not initialized", sensorIdx);
    return m_error_msg;
  }
}

MBOOL IdxMgr::getSensorReleaseMemoryHint(uint32_t sensorIdx) {
  if (m_pIdxMgrImpBase[sensorIdx]) {
    return m_pIdxMgrImpBase[sensorIdx]->getSensorReleaseMemoryHint();
  } else {
    IDX_LOGE("[sensorIdx:%d] Idx_Mgr Not initialized", sensorIdx);
    return 0;
  }
}

std::string& IdxMgr::getSensorName(uint32_t sensorIdx) {
  if (m_pIdxMgrImpBase[sensorIdx]) {
    return m_pIdxMgrImpBase[sensorIdx]->getSensorName();
  } else {
    IDX_LOGE("[sensorIdx:%d] Idx_Mgr Not initialized", sensorIdx);
    return m_error_msg;
  }
}

MVOID IdxMgr::getScenarioInfo(MUINT32 eSensorDev,
                              MUINT16& scenarioNs) {
  auto idx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (idx < 0) {
    IDX_LOGE("get idx from mapSensorDevToIdx() using [Dev:%d] failed",
             eSensorDev);
    return;
  }

  if (m_pIdxMgrImpBase[idx]) {
    scenarioNs = m_pIdxMgrImpBase[idx]->getScenarioNs();
  } else {
    IDX_LOGE("[Dev:%d] Idx_Mgr Not initialized", eSensorDev);
  }
}

MVOID IdxMgr::releaseSensorMappingDB(MUINT32 eSensorDev) {
  auto idx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (idx < 0) {
    IDX_LOGE("get idx from mapSensorDevToIdx() using [Dev:%d] failed",
             eSensorDev);
    return;
  }

  if (m_pIdxMgrImpBase[idx]) {
    m_pIdxMgrImpBase[idx] = nullptr;
    IDX_LOGD("[DB_Debug] ISP sensor mapping DB has been reset. "
             "sensor idx (%d), sensor dev id (%u)",
             idx, eSensorDev);
    m_pIdxMgrImpBase[idx] = IdxMgrImplBase::getInstance(eSensorDev);
  } else {
    IDX_LOGE("[Dev:%d] Not initialized", eSensorDev);
  }
  return;
}

std::shared_ptr<IdxMgrImplBase>
IdxMgrImplBase::getInstance(MUINT32 eSensorDev) {
  auto pMgrImplBase = IdxMgrImpl::getInstance(eSensorDev);

  if (pMgrImplBase.get() == nullptr) {
    IDX_LOGE("[Dev:%d] IdxMgrImpl::getInstance fail",
             eSensorDev);
  }

  return pMgrImplBase;
}

IdxMgrImplBase::IdxMgrImplBase() {}

IdxMgrImplBase::~IdxMgrImplBase() {}

template <typename T>
struct INST_T {
  std::mutex instance_lock;
  std::weak_ptr<T> instance;
};

#define MY_INST_IDX_MGR INST_T<IdxMgrImpl>
static std::array<MY_INST_IDX_MGR, SENSOR_IDX_MAX> gMultitonIdxMgr;
static std::shared_mutex g_multiton_lock_idxmgr;

std::shared_ptr<IdxMgrImplBase>
IdxMgrImpl::getInstance(MUINT32 eSensorDev) {
  auto i4SensorIdx = NS3Av3::mapSensorDevToIdx(eSensorDev);
  if (i4SensorIdx >= SENSOR_IDX_MAX || i4SensorIdx < 0) {
    return nullptr;
  }

  MY_INST_IDX_MGR* rSingleton = nullptr;
  {
    std::shared_lock<std::shared_mutex> lock(g_multiton_lock_idxmgr);
    rSingleton = &gMultitonIdxMgr[i4SensorIdx];
  }

  std::shared_ptr<IdxMgrImpl> IdxMgrImplInstance = nullptr;

  {
    std::lock_guard<std::mutex> lock(rSingleton->instance_lock);
    IdxMgrImplInstance = rSingleton->instance.lock();

    if (IdxMgrImplInstance.get() == nullptr) {
      IdxMgrImplInstance = std::make_shared<IdxMgrImpl>(i4SensorIdx);
      {
        std::unique_lock<std::shared_mutex> lock(g_multiton_lock_idxmgr);
        gMultitonIdxMgr[i4SensorIdx].instance = IdxMgrImplInstance;
      }
      if (IdxMgrImplInstance.get()) {
        IdxMgrImplInstance.get()->init(i4SensorIdx);
      }

      IDX_LOGD(
        "[DB_Debug] allocate IdxMgrImpl instance for idx %d, "
        "dev id %d, addr (%p)",
        i4SensorIdx, eSensorDev, IdxMgrImplInstance.get());
    }
  }

  return IdxMgrImplInstance;
}

IdxMgrImpl::IdxMgrImpl(uint32_t sensorIdx)
    : m_pFactorNs(NULL),
      m_scenarioNs(0),
      m_pIspTuningCustom(NULL),
      m_sensor_index(sensorIdx) {
  memset(m_pMobObj, 0, sizeof(m_pMobObj));
  for (int dim = 0; dim < EDim_NUM; dim++)
    m_funcs[dim] = NULL;
  m_latest_mappingInfo_with_sysinfo = {};
//  this->init(m_sensor_index);
}

IdxMgrImpl::~IdxMgrImpl() {
  std::lock_guard<std::mutex> lock(m_lock);
  IDX_LOGD("[DB_Debug] IdxMgrImpl destructor sensor_idx(%lu)",
           m_sensor_index);
  for (MINT32 i = 0; i < EModule_NUM; i++) {
    if (m_pMobObj[i]) {
      delete m_pMobObj[i];
    }
  }
  memset(m_pMobObj, 0, sizeof(m_pMobObj));
}

std::vector<std::string> IdxMgrImpl::getTblColNamesOrigin(
                                sqlitemod_SQLCHandle* handle,
                                const std::string& table_name) {
  sqlitemod_SQLTable tbl_info = {};
  std::string sql_cmd = std::string("SELECT name FROM PRAGMA_table_info(\"") +
                        table_name + std::string("\")");
  /*
    SELECT
      name
    FROM
      PRAGMA_table_info("XXXX")
  */
  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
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
    result.push_back(std::string(_col_name.data));
  }

  return result;
}

std::vector<std::string> IdxMgrImpl::getTblColNames(
                                sqlitemod_SQLCHandle* handle,
                                const std::string& table_name) {
  sqlitemod_SQLTable tbl_info = {};
  std::string sql_cmd = std::string("SELECT name FROM PRAGMA_table_info(\"") +
                        table_name + std::string("\")");
  /*
    SELECT
      name
    FROM
      PRAGMA_table_info("XXXX")
  */
  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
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
    result.push_back(std::string(_col_name.data));
  }

  return result;
}

std::vector<std::string> IdxMgrImpl::getDBTblNames(
                                sqlitemod_SQLCHandle* handle) {
  sqlitemod_SQLTable tbl_info = {};
  std::string sql_cmd = std::string(
    "SELECT name FROM sqlite_schema "
    "WHERE type =\"table\" AND name NOT LIKE \"sqlite_%\"");

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL("getDBTblNames Query Fail\n"
                                "CRDISPATCH_KEY:db_precheck_SW8");
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  std::vector<std::string> result;
  result.reserve(rows);

  for (int i = 0; i < rows; ++i) {
    auto&& _col_name = tbl_info.data[i * cols + 0];
    result.push_back(toLower(std::string(_col_name.data)));
  }

  return result;
}

std::string IdxMgrImpl::printMissingCols(std::vector<std::string>& col_names,
                                         const std::string& err_sql_cmd) {
  std::string s = err_sql_cmd;
  std::string err_log = "";

  // get column name sub-string
  s.erase(s.find("FROM"));
  s = s.substr(6);

  // remove space
  std::string::iterator end_pos = std::remove(s.begin(), s.end(), ' ');
  s.erase(end_pos, s.end());

  std::vector<std::string> query_cols = split(s, ",");

  for (int i = 0; i < query_cols.size(); ++i) {
    std::vector<std::string>::iterator it = std::find(col_names.begin(),
                                                      col_names.end(),
                                                      toLower(query_cols[i]));
    if (it == col_names.end()) {
      IDX_LOGE("[%s] column \"%s\" not found in table", __FUNCTION__,
               query_cols[i].c_str());
      err_log += query_cols[i] + ",";
    }
  }

  return err_log;
}

MBOOL IdxMgrImpl::parseDownScaleTbl(sqlitemod_SQLCHandle* handle) {
  CAM_TRACE_NAME("Parse_DownScale_Table");
  sqlitemod_SQLTable tbl_info = {};

  for (int i = 0; i < down_scale_cmd.size(); i++) {
    const EDim_T& dim = std::get<0>(down_scale_cmd[i]);
    const std::string& sql_cmd = std::get<1>(down_scale_cmd[i]);

    int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);
    /*
    SELECT
      db/key_XXXID, db/key_XXXOrder
    FROM
      db/key_XXX
    */
    if (err) {
      IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
               err, sql_cmd.c_str());
      AEE_ASSERT_DB_PRECHECK_FAIL("ParamaterDB - DownScale Query Fail\n"
                                  "CRDISPATCH_KEY:db_precheck_SW8");
    }

    int rows = tbl_info.rows;
    int cols = tbl_info.cols;

    std::map<uint16_t, uint16_t> down_scale_tbl;

    for (int j = 0; j < rows; j++) {
      auto&& _id = tbl_info.data[j * cols + 0];
      auto&& _order = tbl_info.data[j * cols + 1];

      uint16_t id = static_cast<uint16_t>(char2Int(_id.data));
      uint16_t order = static_cast<uint16_t>(char2Int(_order.data));

      down_scale_tbl.insert(std::pair<uint16_t, uint16_t>(id, order));

      IDX_LOGD_IF(IS_LOG_BASIC, "[%s] down_scale_tbl[%d](%d) ", __FUNCTION__,
                  id, order);
    }

    all_down_scale_tbl.insert(dim, down_scale_tbl);
  }

  return true;
}

MBOOL IdxMgrImpl::parseMergeKeyTbl(sqlitemod_SQLCHandle* handle) {
  CAM_TRACE_NAME("Parse_MergeKey_Table");
  sqlitemod_SQLTable tbl_info = {};

  for (int i = 0; i < merge_sql_cmd.size(); i++) {
    const EMergeDim_T& dim = std::get<0>(merge_sql_cmd[i]);
    const std::string& sql_cmd = std::get<1>(merge_sql_cmd[i]);

    int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);
    /*
    SELECT
      db/key_XXXID, db/key_XXXOrder
    FROM
      db/key_XXX
    */
    if (err) {
      IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
               err, sql_cmd.c_str());
      AEE_ASSERT_DB_PRECHECK_FAIL("ParamaterDB - DownScale Query Fail\n"
                                  "CRDISPATCH_KEY:db_precheck_SW8");
    }

    int rows = tbl_info.rows;
    int cols = tbl_info.cols;

    std::vector<std::string> merge_key_tbl;
    std::pair<std::vector<std::string>, std::string> merge_key_input;
    std::pair<int, std::string> ret;

    for (int j = 0; j < rows; j++) {
      auto&& _id = tbl_info.data[j * cols + (cols-1)];
      merge_key_tbl.clear();
      for (int k = 0; k < (cols-1); k++) {
        auto&& _merge_key_dim = tbl_info.data[j * cols + k];
        string merge_key_dim = std::string(_merge_key_dim.data);
        // remove space
        std::string::iterator end_pos = std::remove(merge_key_dim.begin(),
                                                    merge_key_dim.end(), ' ');
        merge_key_dim.erase(end_pos, merge_key_dim.end());
        merge_key_tbl.push_back(merge_key_dim);
      }
      merge_key_input = std::pair<std::vector<std::string>, std::string>(
                          merge_key_tbl,
                          std::string(_id.data));
      ret = m_merge_key_info.set_member(
                              merge_key_input, dim);
      if (ret.first) {
        IDX_LOGE("[%s] merge_dim(%d) row(%d) %s",
                 __FUNCTION__, i, j, ret.second.c_str());
      } else {
        IDX_LOGD_IF(IS_LOG_BASIC, "[%s] merge_dim(%d) row(%d) %s",
                    __FUNCTION__, i, j, ret.second.c_str());
      }
    }
  }

  return true;
}

MBOOL IdxMgrImpl::parseDBFeatureTbl(sqlitemod_SQLCHandle* handle,
                                std::vector<std::string>& parameterDB_feature) {
  CAM_TRACE_NAME("Parse_DBFeature_Table");
  sqlitemod_SQLTable tbl_info = {};
  std::string sql_cmd = DB_FEATURE_SQL;
  /*
    SELECT
      db_FeatureName, db_FeatureOrder
    FROM
      db_Feature
    ORDER BY
      db_FeatureID
  */

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL("ParamaterDB - Feature Query Fail\n"
                                "CRDISPATCH_KEY:db_precheck_SW8");
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  if (!s_bBypassUnnecessaryDBCheck) {
    if (rows != DB_FEATURE_NUM) {
      IDX_LOGE("[%s] check fail !! rows(%d) DB_FEATURE_NUM(%d) ",
               __FUNCTION__, rows, DB_FEATURE_NUM);
      AEE_ASSERT_DB_PRECHECK_FAIL("ParamaterDB - Feature Check Fail\n"
                                  "rows(%d) DB_FEATURE_NUM(%d)\n"
                                  "CRDISPATCH_KEY:db_precheck_ALG6",
                                  rows, DB_FEATURE_NUM);
    }
  }

  parameterDB_feature.reserve(rows);

  for (int i = 0; i < rows; i++) {
    auto&& _featureName = tbl_info.data[i * cols + 0];
    auto&& _featureOrder = tbl_info.data[i * cols + 1];
    parameterDB_feature.push_back(std::string(_featureName.data));
    IDX_LOGD_IF(IS_LOG_BASIC, "[%s] i(%d) parameterDB_feature[%d](%s) ",
                __FUNCTION__, i, i, parameterDB_feature[i].c_str());
  }

  return true;
}

MBOOL IdxMgrImpl::parseKeyStageTbl(sqlitemod_SQLCHandle* handle,
                                  std::vector<std::string>& parameterDB_stage) {
  CAM_TRACE_NAME("Parse_KeyStage_Table");
  sqlitemod_SQLTable tbl_info = {};
  std::string sql_cmd = KEY_STAGE_SQL;
  /*
    SELECT
      key_StageName, key_StageOrder
    FROM
      key_Stage
    ORDER BY
      key_StageID
  */

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL("ParamaterDB - Feature Query Fail\n"
                                "CRDISPATCH_KEY:db_precheck_SW8");
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  if (!s_bBypassUnnecessaryDBCheck) {
    if (rows != DB_STAGE_NUM) {
      IDX_LOGE("[%s] check fail !! rows(%d) DB_STAGE_NUM(%d) ",
               __FUNCTION__, rows, DB_STAGE_NUM);
      AEE_ASSERT_DB_PRECHECK_FAIL("ParamaterDB - Stage Check Fail\n"
                                  "rows(%d) DB_STAGE_NUM(%d)\n"
                                  "CRDISPATCH_KEY:db_precheck_ALG6",
                                  rows, DB_STAGE_NUM);
    }
  }

  parameterDB_stage.reserve(rows);

  for (int i = 0; i < rows; i++) {
    auto&& _stageName = tbl_info.data[i * cols + 0];
    auto&& _stageOrder = tbl_info.data[i * cols + 1];
    parameterDB_stage.push_back(std::string(_stageName.data));
    IDX_LOGD_IF(IS_LOG_BASIC, "[%s] i(%d) parameterDB_stage[%d](%s)",
                __FUNCTION__, i, i, parameterDB_stage[i].c_str());
  }

  return true;
}

MBOOL IdxMgrImpl::parseCombineFeatureInfoTbl(sqlitemod_SQLCHandle* handle,
    const std::vector<std::string>& /* parameterDB_feature */,
    const std::vector<std::string>& module_list) {
  CAM_TRACE_NAME("Parse_Combine_FeatureInfo_Table");
  sqlitemod_SQLTable tbl_info = {};
  std::vector<std::string> col_names =
    getTblColNamesOrigin(handle,
                         COMBINE_FEATURE_INFO_TABLE_NAME);
  std::string combine_feature_info_prefix(COMBINE_FEATURE_INFO_DIM_SQL);
  std::string sql_cmd = "SELECT ";

  if (combine_feature_info_prefix.empty()) {
    IDX_LOGW("Combine feature info prefix not found");
    return false;
  }

  sql_cmd = sql_cmd + combine_feature_info_prefix + ", ";

  std::string missing_module = "";
  for (int i = 0; i < module_list.size(); i++) {
    std::string combine_module_name =
      module_list[i] + COMBINE_FEATURE_INFO_POSTFIX;
    if (std::find(col_names.begin(),
      col_names.end(),
      combine_module_name) == col_names.end()) {
      missing_module = missing_module + combine_module_name;
    }

    if (i != module_list.size() - 1) {
      sql_cmd += combine_module_name + ", ";
    } else {
      sql_cmd += combine_module_name + " ";
    }
  }

  if (missing_module.length() == 0 ||
    COMBINE_FEATURE_INFO_DIM_NUM == 0) {
    IDX_LOGD("Combine feature in %s",
    COMBINE_FEATURE_INFO_TABLE_NAME);
  } else {
    IDX_LOGW("Combine feature not found in %s, missing %s",
      COMBINE_FEATURE_INFO_TABLE_NAME,
      missing_module.c_str());
    return false;
  }

  sql_cmd += std::string("FROM ") +
    std::string(COMBINE_FEATURE_INFO_TABLE_NAME) +
    std::string(COMBINE_FEATURE_INFO_POSTFIX_SQL);

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    std::string ret_log = printMissingCols(col_names, sql_cmd);
    AEE_ASSERT_DB_PRECHECK_FAIL(
      "ISP_info - Combine Feature_Module Index Query Fail\n"
      "missing column(%s)\n"
      "CRDISPATCH_KEY:db_precheck_SW8",
      ret_log.c_str());
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  if (rows == 0) {
    IDX_LOGW("[%s] Combine feature info is empty",
    __FUNCTION__);
    return false;
  }

  // foolproof size mismath (enum vs. db)
  if ((cols-COMBINE_FEATURE_INFO_DIM_NUM) != DB_MODULE_NUM) {
    IDX_LOGE("[%s] check size fail !! cols(%d) DB_MODULE_NUM(%d) ",
             __FUNCTION__, (cols - COMBINE_FEATURE_INFO_DIM_NUM),
             DB_MODULE_NUM);
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Feature_Module Index Check Fail\n"
                                "cols(%d) DB_MODULE_NUM(%d)\n"
                                "CRDISPATCH_KEY:db_precheck_SW8",
                                (cols-COMBINE_FEATURE_INFO_DIM_NUM),
                                DB_MODULE_NUM);
  }

  m_combine_feature_info =
    vector<vector<int>>(
    rows, vector<int>(COMBINE_FEATURE_INFO_DIM_NUM , 0));
  m_combine_feature_module = vector<vector<uint16_t>>(
    rows, vector<uint16_t>(cols-COMBINE_FEATURE_INFO_DIM_NUM, 0));

  for (int i = 0; i < rows; i++) {
    for (int j = 0; j < COMBINE_FEATURE_INFO_DIM_NUM; j++) {
      auto&& _data = tbl_info.data[i * cols + j];
      m_combine_feature_info[i][j] =
        static_cast<int>(char2Int(_data.data));
    }

    IDX_LOGD_IF(IS_LOG_BASIC,
      "[%s] (f, s, flash, cs) (%d, %d, %d, %d)",
      __FUNCTION__,
      m_combine_feature_info[i][0],
      m_combine_feature_info[i][1],
      m_combine_feature_info[i][2],
      m_combine_feature_info[i][3]);

    for (int j = COMBINE_FEATURE_INFO_DIM_NUM ; j < cols; j++) {
      auto&& _data = tbl_info.data[i * cols + j];
      m_combine_feature_module[i][j - COMBINE_FEATURE_INFO_DIM_NUM] =
        static_cast<uint16_t>(char2Int(_data.data));
      IDX_LOGD_IF(IS_LOG_BASIC,
          "m_combine_feature_module i(%d)j(%d) %d ", i,
          j - COMBINE_FEATURE_INFO_DIM_NUM,
          m_combine_feature_module[i][j - COMBINE_FEATURE_INFO_DIM_NUM]);
    }
  }
  return true;
}

MBOOL IdxMgrImpl::parseFeatureInfoTbl(sqlitemod_SQLCHandle* handle,
                            const std::vector<std::string>& parameterDB_feature,
                            const std::vector<std::string>& module_list) {
  CAM_TRACE_NAME("Parse_FeatureInfo_Table");
  sqlitemod_SQLTable tbl_info = {};
  std::string sql_cmd = FEATURE_INFO_GET_NAME_SQL;
  /*
    SELECT
      FeatureName
    FROM
      FeatureInfo
    ORDER BY
      FeatureID
  */

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Feature Query Fail\n"
                                "CRDISPATCH_KEY:db_precheck_SW8");
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  /* pre-check */
  if (IS_LOG_BASIC) {
    if (rows != DB_FEATURE_NUM || rows != parameterDB_feature.size()) {
      IDX_LOGE("[%s] check fail !! rows(%d) DB_FEATURE_NUM(%d) "
               "parameterDB_feature.size(%lu)", __FUNCTION__,
               rows, DB_FEATURE_NUM, parameterDB_feature.size());
    }

    for (int i = 0; i < rows; i++) {
      auto&& _data = tbl_info.data[i * cols + 0];
      std::string _featureName = _data.data;
      if (parameterDB_feature[i].compare(_featureName) != 0) {
        IDX_LOGE("[%s] check size fail !! i(%d) parameterDB_feature[%d](%s) "
                 "_featureName(%s)", __FUNCTION__, i, i,
                 parameterDB_feature[i].c_str(), _featureName.c_str());
      }
    }
  }

  std::vector<std::string> col_names = getTblColNames(handle,
                                                      FEATURE_INFO_TABLE_NAME);

  tbl_info = {};
  sql_cmd = "SELECT ";

  for (int i = 0; i < module_list.size(); i++) {
    if (i != module_list.size() - 1) {
      sql_cmd += module_list[i] + FEATURE_INFO_POSTFIX + ", ";
    } else {
      sql_cmd += module_list[i] + FEATURE_INFO_POSTFIX + " ";
    }
  }

  sql_cmd += std::string("FROM ") + std::string(FEATURE_INFO_TABLE_NAME) +
             std::string(FEATURE_INFO_POSTFIX_SQL);
  /*
    SELECT
      XX_FeatureModuleID, XX_FeatureModuleID, ...
    FROM
      FeatureInfo
    ORDER BY
      FeatureID
  */

  err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    std::string ret_log = printMissingCols(col_names, sql_cmd);
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Feature_Module Index Query Fail\n"
                                "missing column(%s)\n"
                                "CRDISPATCH_KEY:db_precheck_SW8",
                                ret_log.c_str());
  }

  rows = tbl_info.rows;
  cols = tbl_info.cols;

  // foolproof size mismath (enum vs. db)
  if (IS_LOG_BASIC) {
    if (rows != DB_FEATURE_NUM) {
      IDX_LOGE("[%s] check size fail !! rows(%d) DB_FEATURE_NUM(%d) ",
               __FUNCTION__, rows, DB_FEATURE_NUM);
    }
  }
  if (cols != DB_MODULE_NUM) {
    IDX_LOGE("[%s] check size fail !! cols(%d) DB_MODULE_NUM(%d) ",
             __FUNCTION__, cols, DB_MODULE_NUM);
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Feature_Module Index Check Fail\n"
                                "cols(%d) DB_MODULE_NUM(%d)\n"
                                "CRDISPATCH_KEY:db_precheck_SW8",
                                cols, DB_MODULE_NUM);
  }

  m_feature_module = vector<vector<uint16_t>>(rows, vector<uint16_t>(cols, 0));

  for (int i = 0; i < rows; i++) {
    for (int j = 0; j < cols; j++) {
      auto&& _data = tbl_info.data[i * cols + j];
      m_feature_module[i][j] = static_cast<uint16_t>(char2Int(_data.data));
      IDX_LOGD_IF(IS_LOG_BASIC, "m_feature_module i(%d)j(%d) %d ", i, j,
                  m_feature_module[i][j]);
    }
  }

  return true;
}

MBOOL IdxMgrImpl::parseIspFeatureModuleTbl(sqlitemod_SQLCHandle* handle,
                                std::vector<std::string>& feature_module_list) {
  CAM_TRACE_NAME("Parse_IspFeatureModule_Table");
  sqlitemod_SQLTable tbl_info = {};
  std::string sql_cmd = FEATURE_MODULE_SQL;
  /*
  SELECT
    FileGroup, Module, StageClassCount
  FROM
    isp_FeatureModule
  ORDER BY
    FeatureModuleID
  */

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - IspFeatureModule Query Fail\n"
                                "CRDISPATCH_KEY:db_precheck_SW8");
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  m_db_feature_module_num = static_cast<uint16_t>(rows);
  m_feature_module_stage_count.reserve(m_db_feature_module_num);

  for (int i = 0; i < rows; i++) {
      auto&& _feature = tbl_info.data[i * cols + 0];
      auto&& _module = tbl_info.data[i * cols + 1];
      auto&& _stage_count = tbl_info.data[i * cols + 2];
      std::string _feature_module = std::string(_feature.data) + "_" +
                                    std::string(_module.data);
      feature_module_list.push_back(_feature_module);
      m_feature_module_stage_count.push_back(
        static_cast<uint16_t>(char2Int(_stage_count.data)));
      IDX_LOGD_IF(IS_LOG_BASIC, "i(%d) feature_module_list: %s stage_count: %d",
                                i, _feature_module.c_str(),
                                m_feature_module_stage_count.back());
  }

  IDX_LOGD_IF(IS_LOG_BASIC, "m_db_feature_module_num %d ",
              m_db_feature_module_num);

  return true;
}

MBOOL IdxMgrImpl::parseStageInfoTbl(sqlitemod_SQLCHandle* handle,
                              const std::vector<std::string>& parameterDB_stage,
                              const std::vector<std::string>& module_list) {
  CAM_TRACE_NAME("Parse_StageInfo_Table");
  sqlitemod_SQLTable tbl_info = {};
  std::string sql_cmd = STAGE_INFO_GET_NAME_SQL;
  /*
    SELECT
      StageName
    FROM
      StageInfo
    ORDER BY
      StageID
  */

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Stage Query Fail\n"
                                "CRDISPATCH_KEY:db_precheck_SW8");
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  /* pre-check */
  if (IS_LOG_BASIC) {
    if (rows != DB_STAGE_NUM || rows != parameterDB_stage.size()) {
      IDX_LOGE("[%s] check fail !! rows(%d) DB_STAGE_NUM(%d) "
               "parameterDB_stage.size(%lu)", __FUNCTION__,
               rows, DB_STAGE_NUM, parameterDB_stage.size());
    }

    for (int i = 0; i < rows; i++) {
      auto&& _data = tbl_info.data[i * cols + 0];
      std::string _stageName = _data.data;
      if (rows != DB_STAGE_NUM || rows != parameterDB_stage.size()) {
        IDX_LOGE("[%s] check fail !! i(%d) parameterDB_stage[%d](%s) "
                 "_stageName(%s)", __FUNCTION__, i, i,
                 parameterDB_stage[i].c_str(), _stageName.c_str());
      }
    }
  }

  std::vector<std::string> col_names = getTblColNames(handle,
                                                      STAGE_INFO_TABLE_NAME);

  tbl_info = {};
  sql_cmd = "SELECT ";

  for (int i = 0; i < module_list.size(); ++i) {
    if (i != module_list.size() - 1) {
      sql_cmd += module_list[i] + STAGE_INFO_POSTFIX + ", ";
    } else {
      sql_cmd += module_list[i] + STAGE_INFO_POSTFIX + " ";
    }
  }

  sql_cmd += std::string("FROM ") + std::string(STAGE_INFO_TABLE_NAME) +
             std::string(STAGE_INFO_POSTFIX_SQL);
  /*
    SELECT
      XX_StageID, XX_StageID, ...
    FROM
      StageInfo
    ORDER BY
      StageID
  */

  err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    std::string ret_log = printMissingCols(col_names, sql_cmd);
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Stage_Module Index Query Fail\n"
                                "missing column(%s)\n"
                                "CRDISPATCH_KEY:db_precheck_SW8",
                                ret_log.c_str());
  }

  rows = tbl_info.rows;
  cols = tbl_info.cols;

  // foolproof size mismath (enum vs. db)
  if (IS_LOG_BASIC) {
    if (rows != DB_STAGE_NUM) {
      IDX_LOGE("[%s] check fail !! rows(%d) DB_STAGE_NUM(%d) ",
               __FUNCTION__, rows, DB_STAGE_NUM);
    }
  }
  if (cols != DB_MODULE_NUM) {
    IDX_LOGE("[%s] check fail !! cols(%d) DB_MODULE_NUM(%d) ",
             __FUNCTION__, cols, DB_MODULE_NUM);
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Stage_Module Index Check Fail\n"
                                "cols(%d) DB_MODULE_NUM(%d)\n"
                                "CRDISPATCH_KEY:db_precheck_SW8",
                                cols, DB_MODULE_NUM);
  }

  m_stage_info = vector<vector<uint16_t>>(rows, vector<uint16_t>(cols, 0));

  for (int i = 0; i < rows; i++) {
    for (int j = 0; j < cols; j++) {
      auto&& _data = tbl_info.data[i * cols + j];
      m_stage_info[i][j] = static_cast<uint16_t>(char2Int(_data.data));
      IDX_LOGD_IF(IS_LOG_BASIC, "m_stage_info i(%d)j(%d) %d ", i, j,
                  m_stage_info[i][j]);
    }
  }

  return true;
}

MBOOL IdxMgrImpl::parseIspModuleTbl(sqlitemod_SQLCHandle* handle,
                                    std::vector<std::string>& module_list) {
  CAM_TRACE_NAME("Parse_IspModule_Table");
  sqlitemod_SQLTable tbl_info = {};
  // ISO_MODULE_DYNAMIC_DIM_SQL generated at build time
  std::string sql_cmd = std::string("SELECT ModuleName FROM ") +
                        std::string(ISO_MODULE_TABLE_NAME) +
                        std::string(ISP_MODULE_POSTFIX_SQL);

  /*
    SELECT
      ModuleName
    FROM
      isp_Module
    ORDER BY
      ModuleID
  */

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Module Query Fail\n"
                                "CRDISPATCH_KEY:db_precheck_SW8");
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  // foolproof size mismath (enum vs. db)
  if (rows != DB_MODULE_NUM) {
    IDX_LOGE("[%s] check fail !! rows(%d) DB_MODULE_NUM(%d) ",
             __FUNCTION__, rows, DB_MODULE_NUM);
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Module Check Fail\n"
                                "rows(%d) DB_MODULE_NUM(%d)\n"
                                "CRDISPATCH_KEY:db_precheck_ALG6",
                                rows, DB_MODULE_NUM);
  }

  for (int i = 0; i < rows; i++) {
    auto&& _data = tbl_info.data[i * cols + 0];
    module_list.push_back(std::string(_data.data));
    IDX_LOGD_IF(IS_LOG_BASIC, "m_module_expand_info i(%d) %s ", i,
                module_list.back().c_str());
  }

  return true;
}

MBOOL IdxMgrImpl::parseSensorDBMapTbl(sqlitemod_SQLCHandle* handle,
                                      const std::string& sensorName,
                                      const uint32_t moduleId) {
  CAM_TRACE_NAME("Parse_SensorDBMap_Table");
  std::string sensorNamewithModuleId = sensorName + "_" +
                                        std::to_string(moduleId);
  sqlitemod_SQLTable tbl_info = {};
  // get default sensor or current sensor DB
  std::string sql_cmd = std::string(SENSOR_MAP_SQL) +
                        " WHERE SensorName=\"" + sensorName +
                        "\" OR SensorName=\"" + DEFAULT_SENSOR_NAME +
                        "\" OR SensorName=\"" + sensorNamewithModuleId + "\"";
  /*
  SELECT
    SensorName, DBName
  FROM
    db_SensorDBMap
  WHERE
    SensorName="XXX" OR SensorName="default_sensor"
  */

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - SnesorDBMap Query Fail\n"
                                "CRDISPATCH_KEY:db_precheck_SW8");
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  std::string DBfilePath_sensorNamewithModuleId = "";
  std::string DBfilePath_sensorName = "";
  std::string DBfilePath_default = "";

  std::string ab_tuning_db_base_path
    (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
      TUNING_DB_BASE_PATH);

  for (int i = 0; i < rows; i++) {
    std::string _sensorName = tbl_info.data[i * cols + 0].data;
    std::string _DBName = tbl_info.data[i * cols + 1].data;
    std::string _DBReleaseMemory = tbl_info.data[i * cols + 2].data;

    IDX_LOGD_IF(IS_LOG_BASIC,
                "sensor_DB_map_info: i(%d) _sensorName(%s) _DBName(%s) "
                "_DBReleaseMemory(%s)", i, _sensorName.c_str(),
                _DBName.c_str(), _DBReleaseMemory.c_str());

    if (sensorNamewithModuleId.compare(_sensorName) == 0) {
      DBfilePath_sensorNamewithModuleId = ab_tuning_db_base_path  + _DBName;
    } else if (sensorName.compare(_sensorName) == 0) {
      DBfilePath_sensorName = ab_tuning_db_base_path  + _DBName;
    } else if (_sensorName.compare(DEFAULT_SENSOR_NAME) == 0) {
      DBfilePath_default = ab_tuning_db_base_path  + _DBName;
    }

    if (_DBReleaseMemory == "Yes") {
      m_sensorReleaseMemory = true;
    } else {
      m_sensorReleaseMemory = false;
    }
  }

  if (!DBfilePath_sensorNamewithModuleId.empty()) {
    m_sensorDBfilePath = DBfilePath_sensorNamewithModuleId;
  } else {
    IDX_LOGW("[%s] SnesorDBMap query not found sensorName(%s) moduleId(%d)",
             __FUNCTION__, sensorName.c_str(), moduleId);
    if (!DBfilePath_sensorName.empty()) {
      m_sensorDBfilePath = DBfilePath_sensorName;
    } else {
      m_sensorDBfilePath = DBfilePath_default;
    }
  }

  IDX_LOGD_IF(IS_LOG_BASIC, "m_sensorDBfilePath(%s)",
              m_sensorDBfilePath.c_str());

  return true;
}

void IdxMgrImpl::calExpandResult(const int& feature_module,
                            const uint16_t& expand_info,
                            ExpandResult_T& expand_cal_result,
                            const DYNAMIC_KEY_GROUP& group_idx,
                            const bool& isReserverd) {
  bool err = false;
  std::vector<uint64_t> expand_interval = {};
  if (isReserverd) {
    expand_interval =
      m_all_interval.get_expand_interval(
        m_feature_module_stage_count[feature_module]);
  } else {
    expand_interval =
      m_all_interval.get_expand_interval(
        m_feature_module_stage_count[feature_module],
        group_idx);
  }

  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_TUNING_UTIL_RESULT,
                  expand_interval.size() == DYNAMIC_KEY_DIM_NUM,
                  "[%s] check size fail !! expand_interval.size(%lu) "
                  "DYNAMIC_KEY_DIM_NUM(%d) ", __FUNCTION__,
                  expand_interval.size(), DYNAMIC_KEY_DIM_NUM);

  for (int i = 0; i < DYNAMIC_KEY_DIM_NUM; i++) {
    if (((expand_info >> i) & 1U) == 0) {
      expand_cal_result.idx[i] = 0;
      continue;
    }

    expand_cal_result.idx[i] = 1;
    for (int j = i + 1; j < DYNAMIC_KEY_DIM_NUM; j++) {
      if (((expand_info >> j) & 1U)) {
        if (expand_interval[j] == 0)
          err = true;
        expand_cal_result.idx[i] *= expand_interval[j];
      }
    }
  }

  if (IS_LOG_BASIC || err) {
    // expand_interval log
    std::string log = "";
    if (err)
      log += "calExpandResult Error ";

    log += std::string("[") + std::string(__FUNCTION__) +
           std::string("] expand_interval: ");
    for (int i = 0; i < DYNAMIC_KEY_DIM_NUM; ++i) {
      log += std::to_string(expand_interval[i]) + " ";
    }

    // expand_info log
    log += "| expand_info: ";
    for (int i = 0; i < DYNAMIC_KEY_DIM_NUM; ++i) {
      int val = (expand_info >> i) & 1U;
      log += std::to_string(val) + " ";
    }

    // expand_result log
    log += "| expand_result: " + expand_cal_result.to_string();

    IDX_LOGD("%s", log.c_str());
  }
}

MBOOL IdxMgrImpl::parseScenarioTreeTbl(sqlitemod_SQLCHandle* handle,
                          const std::vector<std::string>& feature_module_list) {
  CAM_TRACE_NAME("Parse_ScenarioTree_Table");
  std::vector<std::string> col_names = getTblColNames(handle,
                                                      SCENARIO_TREE_TABLE_NAME);

  sqlitemod_SQLTable tbl_info = {};
  std::string sql_cmd = GET_IS_RESERVED_COLUMN_SQL;

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    std::string ret_log = printMissingCols(col_names, sql_cmd);
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Tree_misc Query Fail\n"
                                "missing column(%s)\n"
                                "CRDISPATCH_KEY:db_precheck_IQTE",
                                ret_log.c_str());
  }

  auto&& _isReserverd = tbl_info.data[0];
  bool isReserverd = static_cast<bool>(char2Int(_isReserverd.data));

  tbl_info = {};
  // SCENARIO_TREE_DIM_SQL generated at build time
  sql_cmd = std::string("SELECT ") + std::string(SCENARIO_TREE_DIM_SQL);

  for (int i = 0; i < feature_module_list.size(); ++i) {
    sql_cmd +=
      feature_module_list[i] + SCENARIO_TREE_BASE_POSTFIX + ", " +
      feature_module_list[i] + SCENARIO_TREE_ISO_GROUP_POSTFIX + ", " +
      feature_module_list[i] + SCENARIO_TREE_HASH_POSTFIX + ", ";
  }

  sql_cmd += std::string(" Scenario FROM ") +
             std::string(SCENARIO_TREE_TABLE_NAME);

  bool filter_null_col = false;
  if (std::find(col_names.begin(), col_names.end(), SCENARIO_TREE_ORDER_NAME) !=
      col_names.end()) {
    filter_null_col = true;
    sql_cmd += std::string(" ORDER BY ") +
               std::string(SCENARIO_TREE_ORDER_NAME);
  }
  /*
  SELECT
    XXX(static key)..., XX_Base, XXX_IsoMap, XX_Hash, XX_Base, XXX_IsoMap ...
  FROM
    ScenarioTree
  */

  err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    std::string ret_log = printMissingCols(col_names, sql_cmd);
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - ScenarioTree Query Fail\n"
                                "missing column(%s)\n"
                                "CRDISPATCH_KEY:db_precheck_IQTE",
                                ret_log.c_str());
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  // foolproof size mismath (enum vs. db)
  if (cols != STATIC_KEY_DIM_NUM + 3 * m_db_feature_module_num + 1) {
    IDX_LOGE("[%s] check size fail !! cols(%d) STATIC_KEY_DIM_NUM(%d) "
             "m_db_feature_module_num(%d)", __FUNCTION__,
             cols, STATIC_KEY_DIM_NUM, m_db_feature_module_num);
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - ScenarioTree Check Fail\n"
                 "cols(%d) STATIC_KEY_DIM_NUM(%d) m_db_feature_module_num(%d)\n"
                 "CRDISPATCH_KEY:db_precheck_IQTE", cols, STATIC_KEY_DIM_NUM,
                 m_db_feature_module_num);
  }

  IDX_LOGD_IF(IS_LOG_BASIC, "DB_FEATURE_MODULE_NUM(%d)",
              m_db_feature_module_num);

  for (int i = 0; i < rows; i++) {
    std::vector<int16_t> _key(STATIC_KEY_DIM_NUM, 0);
    ScenarioResult scenario_result;
    scenario_result.module_result.reserve(m_db_feature_module_num);
    scenario_result.expand_cal_result.resize(m_db_feature_module_num);

    // get key
    for (int j = 0; j < STATIC_KEY_DIM_NUM; j++) {
      auto&& _data = tbl_info.data[i * cols + j];
      _key[j] = static_cast<int16_t>(char2Int(_data.data));
    }

    // get feature module map
    for (int j = 0; j < m_db_feature_module_num; j++) {
      auto&& _idxBase =
        tbl_info.data[i * cols + STATIC_KEY_DIM_NUM + 3 * j + 0];
      auto&& _isoGroup =
        tbl_info.data[i * cols + STATIC_KEY_DIM_NUM + 3 * j + 1];
      auto&& _hash =
        tbl_info.data[i * cols + STATIC_KEY_DIM_NUM + 3 * j + 2];

      uint16_t expand_info = 0;

      DYNAMIC_KEY_GROUP group_idx;

      bool ret = hash2int(_hash.data, group_idx, expand_info);

      ExpandResult_T& module_expand_cal_result =
        scenario_result.expand_cal_result.at(j);

      calExpandResult(j, expand_info,
                      module_expand_cal_result,
                      group_idx, isReserverd);

      if (!ret) {
        IDX_LOGE("[%s] transfer hash fail !! hash(%s) DYNAMIC_KEY_DIM_NUM(%d)",
                 __FUNCTION__, _hash.data, DYNAMIC_KEY_DIM_NUM);
        AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - ScenarioTree Check Fail\n"
                                    "hash(%s) DYNAMIC_KEY_DIM_NUM(%d)\n"
                                    "CRDISPATCH_KEY:db_precheck_IQTE",
                                    _hash.data, DYNAMIC_KEY_DIM_NUM);
      }

      scenario_result.module_result.push_back(FeatureModuleQueryResult{
                                static_cast<uint16_t>(char2Int(_idxBase.data)),
                                group_idx,
                                expand_info});

      std::string log = "[ ";
      for (int k = 0;
           k < (sizeof(group_idx.query)/sizeof(*group_idx.query));
           k++) {
        log += std::to_string(group_idx.query[k]) + " ";
      }
      log += "]";

      IDX_LOGD_IF(IS_LOG_FULL, "FeatureModuleQueryResult i(%d) j(%d) "
                  "idxBase(%d) group_idx(%s) hash(%s)", i, j,
                  scenario_result.module_result.back().idxBase,
                  log.c_str(), _hash.data);
    }

    auto&& temp_name =
      tbl_info.data[(i + 1) * cols - 1];

    std::string scenario_name = temp_name.data;

    if (filter_null_col) {
      for (int j = i + 1; j < rows; j++) {
        if (scenario_name == "null") {
          auto&& _scenario_name = tbl_info.data[(j + 1) * cols - 1];
          scenario_name = _scenario_name.data;
        } else {
          break;
        }
      }
    }

    scenario_result.scenario_name = scenario_name;

    m_global_mapping.insert(
      std::pair<std::vector<int16_t>, ScenarioResult>(
      _key, scenario_result));

    if (IS_LOG_BASIC) {
      std::string key_log =
        "scenario :" + scenario_result.scenario_name + " i(" +
        std::to_string(i) + ")";
      for (int j = 0; j < STATIC_KEY_DIM_NUM; j++) {
        key_log += " _key[" + std::to_string(j) + "] : " +
                   std::to_string(_key[j]);
      }
      IDX_LOGD("%s", key_log.c_str());
    }
  }

  return true;
}

MBOOL IdxMgrImpl::parseScenarioNodeTbl(sqlitemod_SQLCHandle* handle) {
  CAM_TRACE_NAME("Parse_ScenarioNode_Table");
  sqlitemod_SQLTable tbl_info = {};

  if (STATIC_KEY_DIM_NUM <= 1) {
    IDX_LOGE("[%s] STATIC_KEY_DIM_NUM(%d) <= 1",
             __FUNCTION__, STATIC_KEY_DIM_NUM);
    return false;
  }

  vector<std::string> sql_cmd(STATIC_KEY_DIM_NUM - 1, "");

  for (int i = 0; i < STATIC_KEY_DIM_NUM - 1; ++i) {
    char num[100];
    snprintf(num, sizeof(num), "%s_%02d", SCENARIO_NODE_BASIC_SQL, i + 1);
    sql_cmd[i] = num;
  }
  /*
  SELECT
    *
  FROM
    ScenarioNode_XX
  */

  std::map<std::array<MINT16, 2>, std::array<MINT16, 2>> map_per_node;
  m_scenario_node.reserve(STATIC_KEY_DIM_NUM - 1);

  for (int k = 0; k < STATIC_KEY_DIM_NUM - 1; ++k) {
    map_per_node.clear();
    tbl_info = {};
    int err = sqlitemod_sqlchandle_execute(handle, sql_cmd[k].c_str(),
                                           &tbl_info);

    if (err) {
      IDX_LOGE("[%s] db query fail err(%d) sql(%s)",
               __FUNCTION__, err, sql_cmd[k].c_str());
      AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - ScenarioNode Query Fail\n"
                                  "err(%d) sql(%s)\n"
                                  "CRDISPATCH_KEY:db_precheck_IQTE",
                                  err, sql_cmd[k].c_str());
    }

    int rows = tbl_info.rows;
    int cols = tbl_info.cols;

    IDX_LOGD_IF(IS_LOG_BASIC, "ScenarioNode_%02d", k + 1);

    for (int i = 0; i < rows; i++) {
      std::array<MINT16, 2> _key_input;
      std::array<MINT16, 2> _key_output;


      auto&& _input_1 = tbl_info.data[i * cols + 0];
      auto&& _input_2 = tbl_info.data[i * cols + 1];
      auto&& _output_1 = tbl_info.data[i * cols + 2];
      auto&& _output_2 = tbl_info.data[i * cols + 3];

      _key_input[0] = char2Int(_input_1.data) % 10000;
      _key_input[1] = char2Int(_input_2.data);
      _key_output[0] = char2Int(_output_1.data) % 10000;
      _key_output[1] = char2Int(_output_2.data);

      map_per_node.insert(std::pair<std::array<MINT16, 2>,
                    std::array<MINT16, 2>>(_key_input, _key_output));
      IDX_LOGD_IF(IS_LOG_BASIC, "i(%d) input(%d %d) output(%d %d)", i,
                  _key_input[0], _key_input[1], _key_output[0], _key_output[1]);
    }

    m_scenario_node.push_back(map_per_node);
  }

  return true;
}

MBOOL IdxMgrImpl::parseAnchorTbl(sqlitemod_SQLCHandle* handle) {
  CAM_TRACE_NAME("Parse_Anchor_Table");
  sqlitemod_SQLTable tbl_info = {};
  std::string sql_cmd = GET_DB_TABLE_SQL;
  std::vector<std::string> anchor_dimensions;
  /*
  SELECT
    name
  FROM
    sqlite_master
  WHERE
    type="table"
  */

  int err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

  if (err) {
    IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
             err, sql_cmd.c_str());
    AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Anchor Query Fail\n"
                                "CRDISPATCH_KEY:db_precheck_SW8");
  }

  int rows = tbl_info.rows;
  int cols = tbl_info.cols;

  // get all anchor table name
  for (int i = 0; i < rows; i++) {
    auto&& _data = tbl_info.data[i * cols + 0];
    std::string table_name = _data.data;
    if (table_name.rfind("Anchor_", 0) == 0) {
      std::string dimension_name = table_name.substr(7);
      anchor_dimensions.push_back(dimension_name);
    }
  }

  // get anchor
  std::map<std::string, std::vector<std::vector<int>>> anchor_map;

  for (int i = 0; i < anchor_dimensions.size(); ++i) {
    tbl_info = {};
    std::vector<std::vector<int>> intervals;
    sql_cmd = std::string("PRAGMA table_info(Anchor_") +
              anchor_dimensions[i] + std::string(")");
    /*
    PRAGMA
      table_info(Anchor_XXX)
    */

    err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

    if (err) {
      IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
               err, sql_cmd.c_str());
      AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Anchor Query Fail\n"
                                  "CRDISPATCH_KEY:db_precheck_SW8");
    }

    rows = tbl_info.rows;
    cols = tbl_info.cols;

    std::vector<std::string> col_names;
    // Expect XXID & XXOrder
    col_names.reserve(rows - 2);

    for (int j = 0; j < rows; j++) {
      auto&& _data = tbl_info.data[j * cols + 1];
      std::string col_name = std::string(_data.data);
      if ((col_name != (anchor_dimensions[i] + "ID")) &&
          (col_name != (anchor_dimensions[i] + "Order"))) {
        col_names.push_back(col_name);
      }
    }

    tbl_info = {};
    sql_cmd = "SELECT ";
    for (int j = 0; j < col_names.size(); j++) {
      if (j != col_names.size() - 1) {
        sql_cmd += col_names[j] + ", ";
      } else {
        sql_cmd += col_names[j] + " ";
      }
    }
    sql_cmd += "FROM Anchor_" + anchor_dimensions[i] +
               " ORDER BY " + anchor_dimensions[i] + "ID";
    /*
    SELECT
      XX_00, XX_01, ...
    FROM
      Anchor_XX
    ORDER BY
      XXID
    */

    err = sqlitemod_sqlchandle_execute(handle, sql_cmd.c_str(), &tbl_info);

    if (err) {
      IDX_LOGE("[%s] db query fail err(%d) sql(%s)", __FUNCTION__,
               err, sql_cmd.c_str());
      AEE_ASSERT_DB_PRECHECK_FAIL("ISP_info - Anchor Query Fail\n"
                                  "CRDISPATCH_KEY:db_precheck_SW8");
    }

    rows = tbl_info.rows;
    cols = tbl_info.cols;

    for (int j = 0; j < cols; j++) {
      std::vector<int> interval;
      bool exist_null_entry = false;
      for (int k = 0; k < rows; k++) {
        auto&& _data = tbl_info.data[k * cols + j];
        if ((_data.data != NULL) && !std::string(_data.data).empty()) {
          if (exist_null_entry) {
            IDX_LOGE("[%s] NULL existed in Anchor_%s table.",
                     __FUNCTION__, anchor_dimensions[i].c_str());
            break;
          }
          std::string interval_name = toLower(std::string(_data.data));

          if (interval_name == "yes") {
            interval.push_back(1);
          } else if (interval_name == "no") {
            interval.push_back(0);
          } else {
            interval.push_back(stoi(interval_name));
          }
        } else {
          exist_null_entry = true;
        }
      }

      if (!interval.empty()) {
        intervals.push_back(interval);
      }
    }

    anchor_map.insert(std::pair<std::string, std::vector<std::vector<int>>>(
                        anchor_dimensions[i], intervals));
  }

  m_all_interval.set_env_by_map_for_dynamic_key(anchor_map);

  if (IS_LOG_BASIC) {
    for (int i = 0; i < anchor_dimensions.size(); ++i) {
      IDX_LOGD("%s",
        m_all_interval.to_str_for_dynamic_key(anchor_dimensions[i]).c_str());
    }
  }

  IDX_LOGD_IF(IS_LOG_BASIC, "%s",
    m_all_interval.to_str_for_static_key().c_str());

  return true;
}

MBOOL IdxMgrImpl::parseParameterDB(
    std::vector<std::string>& parameterDB_feature,
    std::vector<std::string>& parameterDB_stage) {
  CAM_TRACE_NAME("Parse_ParameterDB");
  // get handler for ParameterDB.db
  sqlitemod_SQLCHandle* handle_parameter = nullptr;
  std::string ab_parameter_db_path
    (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
      PARAMETER_DB_PATH);
  int err = sqlitemod_sqlchandle_allocate(&handle_parameter,
                                          ab_parameter_db_path.c_str());

  if (err) {
    IDX_LOGE("[%s] db allocate fail err(%d) path(%s)",
             __FUNCTION__, err, ab_parameter_db_path.c_str());
    return false;
  }

  IDX_LOGD_IF(IS_LOG_BASIC, "[%s] read ParameterDB.db path: %s",
              __FUNCTION__, ab_parameter_db_path.c_str());

  bool parseTblResult = true;
  if (!IsIspMergeMapExist) {
    parseTblResult &= parseMergeKeyTbl(handle_parameter);
  }
  parseTblResult &= parseDownScaleTbl(handle_parameter);
  parseTblResult &= parseDBFeatureTbl(handle_parameter, parameterDB_feature);
  parseTblResult &= parseKeyStageTbl(handle_parameter, parameterDB_stage);

  sqlitemod_sqlchandle_deallocate(&handle_parameter);

  return parseTblResult;
}

MBOOL IdxMgrImpl::parseIspInfoDB(const std::string& sensorName,
                            const std::vector<std::string>& parameterDB_feature,
                            const std::vector<std::string>& parameterDB_stage,
                            std::vector<std::string>& feature_module_list,
                            const uint32_t moduleId) {
  CAM_TRACE_NAME("Parse_ISP_Info_DB");
  // get handler for ISP_info.db
  sqlitemod_SQLCHandle* handle_isp_info = nullptr;
  std::string ab_isp_info_db_path
    (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
      ISP_INFO_DB_PATH);
  int err = sqlitemod_sqlchandle_allocate(&handle_isp_info,
                                          ab_isp_info_db_path.c_str());

  if (err) {
    IDX_LOGE("[%s] db allocate fail err(%d) path(%s)",
             __FUNCTION__, err, ab_isp_info_db_path.c_str());
    return false;
  }

  IDX_LOGD_IF(IS_LOG_BASIC, "[%s] read ISP_info.db path: %s",
              __FUNCTION__, ab_isp_info_db_path.c_str());

  bool parseTblResult = true;
  std::vector<std::string> module_list;

  parseTblResult &= parseIspModuleTbl(handle_isp_info, module_list);
  parseTblResult &= parseCombineFeatureInfoTbl(
    handle_isp_info, parameterDB_feature, module_list);
  if (IsIspMergeMapExist) {
    parseTblResult &= parseMergeKeyTbl(handle_isp_info);
  }
  parseTblResult &= parseFeatureInfoTbl(handle_isp_info, parameterDB_feature,
                                        module_list);

  parseTblResult &= parseStageInfoTbl(handle_isp_info, parameterDB_stage,
                                      module_list);
  parseTblResult &= parseIspFeatureModuleTbl(handle_isp_info,
                                             feature_module_list);
  parseTblResult &= parseSensorDBMapTbl(handle_isp_info, sensorName, moduleId);

  sqlitemod_sqlchandle_deallocate(&handle_isp_info);

  return parseTblResult;
}

MBOOL IdxMgrImpl::parseIspMappingDB(
    const std::vector<std::string>& feature_module_list) {
  CAM_TRACE_NAME("Parse_ISP_mapping_DB");
  // get handler for ISP_mapping.db
  sqlitemod_SQLCHandle* handle_isp_mapping = nullptr;
  std::string isp_mapping_path = m_sensorDBfilePath + "/" + ISP_MAPPING_DB_NAME;
  int err = sqlitemod_sqlchandle_allocate(&handle_isp_mapping,
                                          isp_mapping_path.c_str());

  if (err) {
    IDX_LOGE("[%s] db allocate fail err(%d) path(%s)",
             __FUNCTION__, err, isp_mapping_path.c_str());
    return false;
  }

  IDX_LOGD_IF(IS_LOG_BASIC, "read ISP_mapping.db path: %s",
              isp_mapping_path.c_str());

  bool parseTblResult = true;

  parseTblResult &= parseAnchorTbl(handle_isp_mapping);
  parseTblResult &= parseScenarioNodeTbl(handle_isp_mapping);
  parseTblResult &= parseScenarioTreeTbl(handle_isp_mapping,
                                         feature_module_list);

  sqlitemod_sqlchandle_deallocate(&handle_isp_mapping);

  return parseTblResult;
}

void IdxMgrImpl::printAllocatedMemFromDB() {
  uint64_t down_scale_tbl_mem = 0;
  uint64_t merge_key_info_mem = 0;
  uint64_t feature_info_mem = 0;
  uint64_t stage_info_mem = 0;
  uint64_t feature_module_mem = 0;
  uint64_t sensor_db_map_mem = 0;
  uint64_t combine_feature_info_mem = 0;
  uint64_t combine_feature_module_mem = 0;
  uint64_t interval_mem = 0;
  uint64_t scenario_tree_mem = 0;
  uint64_t scenario_node_mem = 0;

  // ParameterDB
  {
    // all_down_scale_tbl
    down_scale_tbl_mem += all_down_scale_tbl.allocated_memory_size();
    // m_merge_key_info
    merge_key_info_mem += m_merge_key_info.allocated_memory_size();
  }

  // ISP info
  {
    // m_feature_module
    feature_info_mem += vectorMem<std::vector<uint16_t>>(m_feature_module);
    for (int i = 0; i < m_feature_module.size(); ++i) {
      feature_info_mem += vectorMem<uint16_t>(m_feature_module[i]);
    }
    // m_stage_info
    stage_info_mem += vectorMem<std::vector<uint16_t>>(m_stage_info);
    for (int i = 0; i < m_stage_info.size(); ++i) {
      stage_info_mem += vectorMem<uint16_t>(m_stage_info[i]);
    }
    // m_feature_module_stage_count
    feature_module_mem += vectorMem<uint16_t>(m_feature_module_stage_count);
    // m_sensorDBfilePath
    sensor_db_map_mem += stringMem(m_sensorDBfilePath);
    // m_combine_feature_info
    combine_feature_info_mem +=
      vectorMem<std::vector<int>>(m_combine_feature_info);
    for (int i = 0; i < m_combine_feature_info.size(); ++i) {
      combine_feature_info_mem += vectorMem<int>(m_combine_feature_info[i]);
    }
    // m_combine_feature_module
    combine_feature_module_mem +=
      vectorMem<std::vector<uint16_t>>(m_combine_feature_module);
    for (int i = 0; i < m_combine_feature_module.size(); ++i) {
      combine_feature_module_mem +=
        vectorMem<uint16_t>(m_combine_feature_module[i]);
    }
  }

  // ISP mapping
  {
    // m_all_interval;
    interval_mem += m_all_interval.allocated_memory_size();

    // m_global_mapping
    scenario_tree_mem +=
      mapMem<std::vector<int16_t>, ScenarioResult>(m_global_mapping);
    for (auto it = m_global_mapping.begin();
         it != m_global_mapping.end(); it++) {
      scenario_tree_mem +=
        vectorMem<int16_t>(it->first);
      scenario_tree_mem +=
        vectorMem<FeatureModuleQueryResult>(it->second.module_result);
      scenario_tree_mem +=
        vectorMem<ExpandResult_T>(it->second.expand_cal_result);
      scenario_tree_mem +=
        stringMem(it->second.scenario_name);
    }

    // m_scenario_node
    scenario_node_mem +=
      vectorMem<std::map<std::array<MINT16, 2>, std::array<MINT16, 2>>>
        (m_scenario_node);
    for (int i = 0; i < m_scenario_node.size(); ++i) {
      scenario_node_mem +=
        mapMem<std::array<MINT16, 2>, std::array<MINT16, 2>>
          (m_scenario_node[i]);
    }
  }

  uint64_t parameterDBMem = down_scale_tbl_mem + merge_key_info_mem;
  uint64_t ispInfoMem = feature_info_mem + stage_info_mem +
                        feature_module_mem + sensor_db_map_mem +
                        combine_feature_info_mem + combine_feature_module_mem;
  uint64_t ispMappingMem = interval_mem + scenario_tree_mem + scenario_node_mem;

  IDX_LOGD("%s Memory distribution: "
           "parameterDB.db "
           "{ down_scale_tbl(%lu), MergeKeyInfo(%lu), total(%lu) } "
           "ISP_info.db { FeatureInfo(%lu), StageInfo(%lu), "
           "isp_FeatureModule(%lu), db_SensorDBMap(%lu), "
           "CombineFeatureInfo(%lu), CombineFeatureModule(%lu), total(%lu) } "
           "ISP_mapping.db { Anchor(%lu), ScenarioTree(%lu), "
           "ScenarioNode(%lu), scenario Num(%lu) total(%lu) }",
           m_sensorName.c_str(), down_scale_tbl_mem, merge_key_info_mem,
           parameterDBMem,
           feature_info_mem, stage_info_mem, feature_module_mem,
           sensor_db_map_mem, combine_feature_info_mem,
           combine_feature_module_mem, ispInfoMem,
           interval_mem, scenario_tree_mem,
           scenario_node_mem, m_global_mapping.size(), ispMappingMem);
}

MVOID IdxMgrImpl::init(uint32_t sensorIdx) {
  std::lock_guard<std::mutex> lock(m_lock);

  // sensor to DB file mapping
  m_sensorName = "";
  const char* pName = NS3Av3::mapSensorIdxToSensorName(sensorIdx);

  if (pName != nullptr) {
    m_sensorName = pName;
    for (auto& _c : m_sensorName)
      _c = tolower(_c);
    IDX_LOGD_IF(IS_LOG_BASIC, "sensor name(tolower) :%s", m_sensorName.c_str());
  } else {
    IDX_LOGE("m_sensorName get fail sensorIdx(%d)", sensorIdx);
  }

  m_moduleId = NS3Av3::mapSensorIdxToModuleId(sensorIdx);

  if (m_moduleId != INVALID_MODULEID) {
    IDX_LOGD_IF(IS_LOG_BASIC, "module Id: %d", m_moduleId);
  } else {
    IDX_LOGE("m_moduleId get fail sensorIdx(%d)", sensorIdx);
  }

  std::vector<std::string> parameterDB_feature;
  std::vector<std::string> parameterDB_stage;
  std::vector<std::string> feature_module_list;

  parseParameterDB(parameterDB_feature, parameterDB_stage);
  parseIspInfoDB(m_sensorName, parameterDB_feature, parameterDB_stage,
                 feature_module_list, m_moduleId);
  parseIspMappingDB(feature_module_list);

  if (s_bPrintMemoryFromDB) {
    printAllocatedMemFromDB();
  }

  return;
}

void IdxMgrImpl::downScaleKey(TUNING_MAPPING_INFO& tuning_mapping) {
  IDX_TRACE_BEGIN("DB_downScaleKey");
  IDX_LOGD_IF(IS_LOG_BASIC, "[%s] input tuning_mapping.query: %s",
              __FUNCTION__, tuning_mapping.to_string().c_str());

  tuning_mapping.reset_key_with_down_scale_tbl(all_down_scale_tbl);

  if (tuning_mapping.eFeature >= m_feature_module.size()) {
    IDX_LOGE("[%s] ISP_info unexpected feature tuning_mapping: %s",
             __FUNCTION__, tuning_mapping.to_string().c_str());
    tuning_mapping.eFeature = static_cast<EFeature_T>(0);
  }

  if (tuning_mapping.eStage >= m_stage_info.size()) {
    IDX_LOGE("[%s] ISP_info unexpected stage tuning_mapping: %s",
             __FUNCTION__, tuning_mapping.to_string().c_str());
    tuning_mapping.eStage = static_cast<EStage_T>(0);;
  }

  IDX_LOGD_IF(IS_LOG_BASIC, "[%s] output tuning_mapping.query: %s",
              __FUNCTION__, tuning_mapping.to_string().c_str());
  IDX_TRACE_END();
}

void IdxMgrImpl::replaceKey(const TUNING_MAPPING_INFO& tuning_mapping,
                            std::vector<int16_t>& modified_qry) {
  IDX_TRACE_BEGIN("DB_replaceKey");

  IDX_LOGD_IF(IS_LOG_BASIC, "[%s] input tuning_mapping.query: %s", __FUNCTION__,
      tuning_mapping.to_string().c_str());

  std::array<MINT16, 2> scene_node_input =
    {(MINT16)tuning_mapping.query[0], (MINT16)tuning_mapping.query[1]};

  IDX_LOGD_IF(IS_LOG_BASIC, "scene node1 input: %d  %d",
              tuning_mapping.query[0], tuning_mapping.query[1]);

  auto&& _it = m_scenario_node[0].find(scene_node_input);

  if (_it == m_scenario_node[0].end()) {
    IDX_LOGE("input(%d  %d) NOT found", tuning_mapping.query[0],
             tuning_mapping.query[1]);
  }

  auto&& _val = _it->second;
  IDX_LOGD_IF(IS_LOG_BASIC, "scene node1 result== %d %d", _val[0], _val[1]);

  modified_qry[0] = static_cast<int16_t>(tuning_mapping.query[0]);
  modified_qry[1] = _val[1];

  MINT16 currentNode = _val[0];

  for (int i = 1; i < STATIC_KEY_DIM_NUM - 1; i++) {
    IDX_LOGD_IF(IS_LOG_BASIC,
                "scene node(%d)+input: curr node:%d  query[i](%d)",
                i + 1, currentNode, tuning_mapping.query[i + 1]);

    scene_node_input[0] = currentNode;
    scene_node_input[1] = (MINT16)tuning_mapping.query[i + 1];
    auto&& _itt = m_scenario_node[i].find(scene_node_input);

    if (_itt != m_scenario_node[i].end()) {
      IDX_LOGD_IF(IS_LOG_BASIC, "scene node(%d) res == found", i + 1);
    } else {
      _itt = m_scenario_node[i].begin();
      IDX_LOGE_IF(IS_LOG_BASIC, "scene node(%d) res == NOT found", i + 1);
    }

    auto&& _vall = _itt->second;

    IDX_LOGD_IF(IS_LOG_BASIC, "scene node(%d) result== %d %d",
                i + 1, _vall[0], _vall[1]);

    modified_qry[i + 1] = _vall[1];
    currentNode = _vall[0];
  }


  if (tuning_mapping.query[EDim_App] == EApp_MOCK_MODE) {
    for (int i = 0; i < STATIC_KEY_DIM_NUM; ++i) {
        modified_qry[i] = -1;
    }
    modified_qry[EDim_Project] = 0;
    modified_qry[EDim_App] = EApp_MOCK_MODE;
  }

  if (IS_LOG_BASIC) {
    std::string log = "";
    for (int i = 0; i < STATIC_KEY_DIM_NUM; ++i) {
      log += std::to_string(modified_qry[i]) + " ";
    }
    IDX_LOGD("[%s] input modified_qry: %s", __FUNCTION__, log.c_str());
  }

  IDX_TRACE_END();
  return;
}

static void
findCombineInfo(const CAM_IDX_QRY_COMB_ISP7& mapping_info,
               std::vector<std::vector<int>> combine_feature_info,
               int& data_id) {
    int row_num = 0;
    data_id = -1;

    COMBINE_FEATURE_KEY input_key(mapping_info);

    for (auto& row_vec : combine_feature_info) {
      if (input_key.compare(row_vec)) {
        data_id = row_num;
        break;
      }
      row_num++;
    }
    return;
}

void IdxMgrImpl::calAllmoduleIdx(const TUNING_MAPPING_INFO& tuning_mapping,
                    const std::vector<int16_t>& modified_qry,
                    AllModuleQueryResult& all_result,
                    const CAM_IDX_QRY_COMB_ISP7& _qry) {
  IDX_TRACE_BEGIN("DB_calAllmoduleIdx");

  if (IS_LOG_BASIC) {
    std::string log = "";
    for (int i = 0; i < STATIC_KEY_DIM_NUM; ++i) {
      log += std::to_string(modified_qry[i]) + " ";
    }
    IDX_LOGD("[%s] m_query_input: %s", __FUNCTION__, log.c_str());
  }

  auto&& _itr = m_global_mapping.find(modified_qry);
  if (_itr != m_global_mapping.end()) {
    auto&& _val = _itr->second.module_result;
    if (IS_LOG_BASIC) {
      std::string log = "[ ";
      for (int k = 0;
           k < (sizeof(_val.at(0).group_idx.query) /
             sizeof(*_val.at(0).group_idx.query));
           k++) {
        log += std::to_string(_val.at(0).group_idx.query[k]) + " ";
      }
      log += "]";
      IDX_LOGD("found DB res== %d %s", _val.at(0).idxBase,
               log.c_str());
    }
  } else {
    _itr = m_global_mapping.begin();
    IDX_LOGE("NOT found DB res, use first mapping rule");
  }

  int len =
    std::snprintf(all_result.scenario_name,
                  sizeof(all_result.scenario_name) - 1,
                  "%s", _itr->second.scenario_name.c_str());

  if (len < 0)
    IDX_LOGE("scenario_name(%s) copy fail",
             _itr->second.scenario_name.c_str());

  int combine_info_id = -1;
  findCombineInfo(_qry,
    m_combine_feature_info,
    combine_info_id);


  // map all module to its feature_module base on current feature
  for (int module = 0; module < DB_MODULE_NUM; module++) {
    // calculate dynamic key expand

    auto combine_feature_module =
      (combine_info_id > 0)
      ? m_combine_feature_module[combine_info_id][module] - 1
      : 0;

    auto _feature_module =
      (combine_info_id > 0)
      ? combine_feature_module
      : m_feature_module[tuning_mapping.eFeature][module] - 1;

    IDX_LOGD_IF(IS_LOG_BASIC,
      "module(%d) final_feature_module(%d) " \
      "combine_id(%d) combine_feature_mod(%d) feature_mod(%d)",
                module, _feature_module,
                combine_info_id,
                combine_feature_module,
                m_feature_module[tuning_mapping.eFeature][module] - 1);

    if (_feature_module < 0) {
      IDX_LOGE("Unexpected _feature_module(%d) feature(%d) module(%d)",
               _feature_module, tuning_mapping.eFeature, module);
      _feature_module = 0;
    }

    uint32_t idxBase = _itr->second.module_result.at(_feature_module).idxBase;
    DYNAMIC_KEY_GROUP& group_idx =
      _itr->second.module_result.at(_feature_module).group_idx;
    uint16_t& expand_info =
      _itr->second.module_result.at(_feature_module).expand_info;
    ExpandResult_T& module_expand_cal_result =
      _itr->second.expand_cal_result.at(_feature_module);

    uint32_t stage_for_exp = static_cast<uint32_t>(
                              m_stage_info[tuning_mapping.eStage][module]);

    if (IS_LOG_BASIC) {
      IDX_LOGD("mod(%d) fmod(%d) get tuning index input: idxBase(%d) "
               "group_idx(%s)",
               module, _feature_module, idxBase,
               group_idx.to_string().c_str());
    }

    all_result.idxBase[module] =
      module_expand_cal_result.get_tuning_index(
        tuning_mapping, idxBase, stage_for_exp, group_idx);

    all_result.group_idx[module] = group_idx;

    if (IS_LOG_BASIC) {
      IDX_LOGD("map module2fmod== mod(%d): fmod(%d)  idxBase(%d) "
               "all_result's group_idx(%s) =idx(%d)= |  %s",
               module, _feature_module, idxBase,
               group_idx.to_string().c_str(),
               all_result.idxBase[module],
               module_expand_cal_result.to_string().c_str());
    }
  }
  IDX_TRACE_END();
  return;
}

std::string& IdxMgrImpl::getSensorDBfilePath() {
  return m_sensorDBfilePath;
}

MBOOL IdxMgrImpl::getSensorReleaseMemoryHint() {
  return m_sensorReleaseMemory;
}

std::string& IdxMgrImpl::getSensorName() {
  return m_sensorName;
}

MUINT16 IdxMgrImpl::queryAllModuleIdxFromDB(const CAM_IDX_QRY_COMB_ISP7& _qry,
                                            AllModuleQueryResult& all_result) {
  IDX_TRACE_BEGIN("DB_queryAllModule");

  std::vector<int16_t> modified_qry(STATIC_KEY_DIM_NUM, 0);

  TUNING_MAPPING_INFO tuning_mapping(_qry);

  downScaleKey(tuning_mapping);

  replaceKey(tuning_mapping, modified_qry);

  calAllmoduleIdx(tuning_mapping, modified_qry, all_result, _qry);

  IDX_TRACE_END();
  return 0;
}

MVOID IdxMgrImpl::updateLatestMappingInfo(const CAM_IDX_QRY_COMB_ISP7& qry) {
  m_latest_mappingInfo_with_sysinfo.mapping_info = qry;
  return;
}

MVOID IdxMgrImpl::getLatestMappingInfo(CAM_IDX_QRY_COMB_ISP7& qry) {
  qry = m_latest_mappingInfo_with_sysinfo.mapping_info;
  return;
}


MVOID IdxMgrImpl::updateLatestMappingInfo(
  const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry) {
  m_latest_mappingInfo_with_sysinfo = qry;
  return;
}

MVOID IdxMgrImpl::getLatestMappingInfo(
  CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry) {
  qry = m_latest_mappingInfo_with_sysinfo;
  return;
}

MUINT16 IdxMgrImpl::getScenarioNs() {
  return m_scenarioNs;
}

MVOID IdxMgrImpl::getEnv(ALL_ISP_INTERVAL& all_interval) {
  all_interval = m_all_interval;
  return;
}

MVOID IdxMgrImpl::updateMergeKeyInfo(CAM_IDX_QRY_COMB_ISP7& sQry) {
  for (int dim = 0; dim < EMergeDim_NUM; ++dim) {
    int ret = 0;
    ret = m_merge_key_info.set_db_key(static_cast<EMergeDim_T>(dim), sQry);
    if (ret < 0) {
      IDX_LOGD_IF(IS_LOG_BASIC, "[ATMs_Debug] %s",
                  m_merge_key_info.to_string_not_found(
                    static_cast<EMergeDim_T>(dim),
                      sQry).c_str());
    } else {
      IDX_LOGD_IF(IS_LOG_BASIC, "[ATMs_Debug] %s",
                  m_merge_key_info.to_string(
                    static_cast<EMergeDim_T>(dim),
                      sQry).c_str());
    }
  }
  return;
}

#endif
