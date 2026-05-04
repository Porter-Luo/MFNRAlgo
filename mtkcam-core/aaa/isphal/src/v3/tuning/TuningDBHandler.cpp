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
#define LOG_TAG "TuningDBHandler"
#include <isphalimp/utils/Log.h>
#include <Log_util.h>
#include <tuning/TuningDBHandler.h>

#include <isphal/utils/PropertyStrings.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <aaa_trace.h>
#include <MappinginfoConverter/MappinginfoConverter.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>

// ATMS DB
#include <BasicModule/auto/isp/isp_db_Type.h>
#include <DBAccessor/auto/isp/isp_db_DBHandle.h>
#include <SQLiteModule/sqlitemod_CFunction.h>
#include <SQLiteModule/sqlitemod_Handle.h>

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

#include <shared_mutex>
#include <future>
#include <array>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>
#include <utility>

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

template <typename T>
struct INST_FOR_TDH_T {
  std::mutex instance_lock;
  std::weak_ptr<T> instance;
};

#define MY_INST_TDH_IMP INST_FOR_TDH_T<mtk::isphal::v1_0::TuningDBHandler>
#define SENSOR_IDX_MAX 20
#define SCENARIO_COUNT_DOWN_NUM 900

static std::array<MY_INST_TDH_IMP, SENSOR_IDX_MAX> gMultitonTuningDbHandler;
static std::mutex g_multiton_lock_tdh;

std::shared_ptr<mtk::isphal::v1_0::TuningDBHandler>
TuningDBHandler::createInstance(size_t sensor_index,
                                size_t sensor_dev_id,
                                uint64_t user_id) {
  MY_INST_TDH_IMP* singleton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_multiton_lock_tdh);
    singleton = &gMultitonTuningDbHandler[sensor_index];
  }

  std::shared_ptr<mtk::isphal::v1_0::TuningDBHandler> TDHInstance = nullptr;

  {
    std::lock_guard<std::mutex> lock(singleton->instance_lock);
    TDHInstance = singleton->instance.lock();

    if (TDHInstance.get() == nullptr) {
      TDHInstance = std::make_shared<mtk::isphal::v1_0::TuningDBHandler>(
          (int32_t const)sensor_index, sensor_dev_id, user_id);
      {
        std::lock_guard<std::mutex> lock(g_multiton_lock_tdh);
        gMultitonTuningDbHandler[sensor_index].instance = TDHInstance;
      }

      HAL_LLD0(
        "allocate instance for sensor idx %lu, devid %lu, "
        "user id %lu, addr (%p)",
        sensor_index, sensor_dev_id, user_id,
        TDHInstance.get());
    }
  }

  return TDHInstance;
}

TuningDBHandler::TuningDBHandler(
    size_t sensor_index,
    size_t sensor_dev_id,
    uint64_t user_id)
    : m_sensor_dev_id(sensor_dev_id),
      m_sensor_index(sensor_index),
      m_user_id(user_id),
      m_debugEnable(0),
      DNGisReleaseDBEnabled(false) {
  CAM_TRACE_NAME("TuningDBHandler_Constructor");
  this->init();
}

void TuningDBHandler::init() {
  HAL_LLSUD1("sensor_index %lu, dev_id %lu", m_sensor_index, m_sensor_dev_id);

  m_debugEnable =
    mtk::isphal::FORCE_GET_PROP("vendor.dbhandle.debug.enable", 0);

  m_debugScenarioEnable =
    mtk::isphal::FORCE_GET_PROP("vendor.dataprovider.debug.scenario", 0);

  m_sensorReleaseMemory =
    IdxMgr::createInstance(
      static_cast<NSIspTuning::ESensorDev_T>(m_sensor_dev_id))
        ->getSensorReleaseMemoryHint(m_sensor_index);

  INST_FOR_DB_T* rSingleton = &gMultitonDbHandle[m_sensor_index];
  auto allocateDBHandle = [=](){
    std::lock_guard<std::mutex> lock(rSingleton->dbHandle_lock);
    db_DBHandleConfig dbHandleConfig{};

    dbHandleConfig.pathMap = nullptr;
    path =
        IdxMgr::createInstance(
          static_cast<NSIspTuning::ESensorDev_T>(m_sensor_dev_id))
            ->getSensorDBfilePath(m_sensor_index) +
        "/ISP_param.db";
    dbHandleConfig.pathParam = path.c_str();
    HAL_LLSUD1("[DB_Debug] read ISP_param.db: %s", dbHandleConfig.pathParam);

    if (!rSingleton->load_db) {
      CAM_TRACE_NAME("TuningDataProvider_read_ISP_param_DB");
      isp_db_allocateDBHandleFromConfig(&rSingleton->dbHandle,
                                        &dbHandleConfig);
      HAL_LLSUD1("[DB_Debug] allocate sqlHandleMap(%p) sqlHandleParam(%p)",
                 isp_db_getSQLHandleMap(rSingleton->dbHandle),
                 isp_db_getSQLHandleParam(rSingleton->dbHandle));
      // query tuning let DB content load in cache
      isp_db_loadDataFromBinarySingle(rSingleton->dbHandle, 0, 0);

      int all_db_size = 0;
      std::string sensor_name =
          IdxMgr::createInstance(
              static_cast<NSIspTuning::ESensorDev_T>(m_sensor_dev_id))
              ->getSensorName(m_sensor_index);

      for (int i = 0; i < EModuleDB_NUM; ++i) {
        const db_SubmoduleInfo* moduleInfo =
            isp_db_getSubmoduleInfo(rSingleton->dbHandle, i);

        if (moduleInfo) {
          all_db_size += moduleInfo->sizeMax;
          HAL_LLSUD2_IF(m_debugEnable, "i(%d) module_size(%d)",
                        i, moduleInfo->sizeMax);
        } else {
          HAL_LLSUE1("moduleInfo i(%d) is nullptr", i);
        }
      }
      rSingleton->load_db = true;
      HAL_LLSUD1("[DB_Debug] sensor %s ISP tuning all DB size(%d)",
                 sensor_name.c_str(), all_db_size);
    }

    {
      debug_CameraDebugInitParam initParam{};
      initParam.propGet = debug_getProp;
      initParam.propSet = debug_setProp_all;
      initParam.cameraIdx = m_sensor_index;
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

    return true;
  };
  rSingleton->mDBHandleFuture =
    std::async(std::launch::async, allocateDBHandle);

  return;
}

TuningDBHandler::~TuningDBHandler() {
  MY_INST_TDH_IMP* singleton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_multiton_lock_tdh);
    singleton = &gMultitonTuningDbHandler[m_sensor_index];
  }

  std::shared_ptr<mtk::isphal::v1_0::TuningDBHandler> TDHInstance = nullptr;

  {
    std::lock_guard<std::mutex> lock(singleton->instance_lock);
    TDHInstance = singleton->instance.lock();

    HAL_LLSUD1("destructor for idx %lu, addr (%p)",
               m_sensor_index, this);

    bool _isReleaseDBEnabled =
        mtk::isphal::FORCE_GET_PROP("vendor.camera.tdp.release_db.enable", 0);

    if ((DNGisReleaseDBEnabled || _isReleaseDBEnabled || m_sensorReleaseMemory)
        && TDHInstance.get() == nullptr) {
      releaseSensorTuningDB(m_sensor_index, m_sensor_dev_id);
    }
  }
}

void TuningDBHandler::get_module_tuning(EModuleDB_T module,
                                        int32_t& idxBase,
                                        void** param,
                                        int& param_size) {
  INST_FOR_DB_T* rSingleton = &gMultitonDbHandle[m_sensor_index];
  if (rSingleton->load_db || rSingleton->mDBHandleFuture.get()) {
    if (!rSingleton->param_size_checked[module]) {
      const db_SubmoduleInfo* moduleInfo =
        isp_db_getSubmoduleInfo(rSingleton->dbHandle, module);
      if (moduleInfo) {
        HAL_LLSUD2_IF(m_debugEnable,
                      "unitSizeDB(%d) unitSizeCode(%d) "
                      "param_size(%d)",
                      moduleInfo->unitSizeDB, moduleInfo->unitSizeCode,
                      param_size);

      if (moduleInfo->unitSizeDB != moduleInfo->unitSizeCode ||
          moduleInfo->unitSizeDB != param_size ||
          moduleInfo->unitSizeCode != param_size) {
        HAL_LLSUE1("check size fail !! module(%d) unitSizeDB(%d) "
                   "unitSizeCode(%d) param_size(%d)",
                   module, moduleInfo->unitSizeDB,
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
        HAL_LLSUE1("moduleInfo is null");
      }
    }

    auto _param = isp_db_loadDataFromBinarySingle(
                    rSingleton->dbHandle, module, idxBase);
    if (_param) {
      *param = _param;
    } else {
      HAL_LLSUE1("[DB_Debug] get nullptr from tuning DB. "
                 "module(%d)", module);
    }
  }
  return;
}

int TuningDBHandler::assignDBID(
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

int TuningDBHandler::reloadDBParam(
  void* object, const debug_PropValues_int* input) {
    auto&& sampleObject = static_cast<tuning_reload_control_t*>(object);

    if (!input)
        return share_kECInvalidParam;

    int sensor_idx =
      sampleObject->cameraDebug.cameraIdx;
    // reloadDBParam here
    HAL_LLD1("[DB_Debug] module(%d) id(%d) sensor_idx(%d)",
      input->values[debug_kPVIParamSubmodule],
      input->values[debug_kPVIParamIdentification],
      sensor_idx);

    INST_FOR_DB_T* rSingleton = &gMultitonDbHandle[sensor_idx];
    if (rSingleton->load_db || rSingleton->mDBHandleFuture.get()) {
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

int TuningDBHandler::runCameraDebugSample() {
    int err = 0;
    INST_FOR_DB_T* rSingleton = &gMultitonDbHandle[m_sensor_index];
    if (rSingleton->load_db || rSingleton->mDBHandleFuture.get()) {
      std::lock_guard<std::mutex> lock(rSingleton->dbHandle_lock);
      err = debug_runCameraDebug(
        &rSingleton->reload_control.cameraDebug);
    }
    return err;
}

void TuningDBHandler::releaseSensorTuningDB(size_t sensor_index,
                                            size_t sensor_dev_id) {
  if ((sensor_index != m_sensor_index) ||
      (sensor_dev_id != m_sensor_dev_id)) {
    HAL_LLSUE1("fail to release sensor tuning DB");
    return;
  }

  INST_FOR_DB_T* rSingleton = &gMultitonDbHandle[m_sensor_index];
  if (rSingleton->load_db || rSingleton->mDBHandleFuture.get()) {
    std::lock_guard<std::mutex> lock(rSingleton->dbHandle_lock);
    if (rSingleton->load_db) {
      HAL_LLSUD1("[DB_Debug] deallocate sqlHandleMap(%p) sqlHandleParam(%p)",
                 isp_db_getSQLHandleMap(rSingleton->dbHandle),
                 isp_db_getSQLHandleParam(rSingleton->dbHandle));
      isp_db_deallocateDBHandle(&rSingleton->dbHandle);
      rSingleton->load_db = false;
      HAL_LLSUD1("[DB_Debug] ISP sensor tuning DB has been reset. "
                 "sensor idx (%lu), sensor dev id (%lu)",
                 sensor_index, sensor_dev_id);
    }
  }
}

void TuningDBHandler::setDNGisReleaseDBEnabled(bool isReleaseDBEnabled) {
  DNGisReleaseDBEnabled = isReleaseDBEnabled;
}

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
