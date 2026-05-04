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
#include <SwTopCtrlMgr.h>

#include <isphal/utils/PropertyStrings.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <ATMsEventMgr.h>
#include <MappinginfoConverter/MappinginfoConverter.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>

// ATMS DB
#include <BasicModule/auto/isp/isp_db_Type.h>
#include <DBAccessor/auto/isp/isp_db_DBHandle.h>
#include <SQLiteModule/sqlitemod_CFunction.h>
#include <SQLiteModule/sqlitemod_Handle.h>

// ALG interpolation
#include <fus_mgr/fus_mgr.h>
#include <ccm_mgr/ccm_mgr.h>
#include <isp_interpolation.h>

// stl
#include <tuple>

#include <memory>
#include <string>
#include <unordered_map>

#define DATA_PROVIDER_GET_DB_TUNING_WITH_SYS_INFO(            \
    MODULE, IDX_MGR, QRY, P_OUT, DATASIZE)                    \
  void* ptr = nullptr;                                        \
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;  \
  IDX_MGR.updateMergeKeyInfo(QRY);                            \
  IDX_MGR.queryAllModuleIdxFromDB(                            \
    QRY, allresult);                                          \
  write_scenario_data_for_feature(                            \
    QRY, allresult, MODULE);                                  \
  get_module_tuning(MODULE,                                   \
    allresult, &ptr, DATASIZE);                               \
  memcpy(reinterpret_cast<void*>(P_OUT), ptr, DATASIZE);      \
  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,   \
                "scenario(%s) %s",                            \
                allresult->scenario_name,                     \
                TUNING_MAPPING_INFO(                          \
                QRY).to_string().c_str());

#define DATA_PROVIDER_GET_DB_TUNING(                          \
    MODULE, IDX_MGR, QRY, P_OUT, DATASIZE)                    \
  void* ptr = nullptr;                                        \
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;  \
  IDX_MGR.updateMergeKeyInfo(QRY);                            \
  IDX_MGR.queryAllModuleIdxFromDB(QRY, allresult);            \
  write_scenario_data_for_feature(QRY, allresult, MODULE);    \
  get_module_tuning(MODULE,                                   \
    allresult, &ptr, DATASIZE);                               \
  memcpy(reinterpret_cast<void*>(P_OUT), ptr, DATASIZE);      \
  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,   \
                "scenario(%s) %s",                            \
                allresult->scenario_name,                     \
                TUNING_MAPPING_INFO(                          \
                QRY).to_string().c_str());

#define DATA_PROVIDER_GET_DB_TUNING_ISO_ZOOM_INTERPOLATION(   \
    MODULE, IDX_MGR, QRY, QRY_WITH_SYS_INFO, P_OUT, DATASIZE) \
  std::shared_ptr<AllModuleQueryResult> _allresult = nullptr; \
  IDX_MGR.updateMergeKeyInfo(QRY);                            \
  interpolation_sys_info  int_info = {};                      \
  memcpy(static_cast<void*>(&int_info),                       \
      &(QRY_WITH_SYS_INFO.int_info),                          \
      sizeof(interpolation_sys_info));                        \
                                                              \
  void* tuningUL = nullptr;                                   \
  get_index_with_int_info(                                    \
                         IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM, \
                         &IDX_MGR,                            \
                         allresult,                           \
                         QRY,                                 \
                         int_info);                           \
  get_module_tuning(MODULE, allresult, &tuningUL, DATASIZE);  \
                                                              \
  void* tuningLL = nullptr;                                   \
  get_index_with_int_info(                                    \
                         IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM, \
                         &IDX_MGR,                            \
                         allresult,                           \
                         QRY,                                 \
                         int_info);                           \
  get_module_tuning(MODULE, allresult, &tuningLL, DATASIZE);  \
  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,   \
                "scenario(%s)",                               \
                allresult->scenario_name);                    \
                                                              \
  void* tuningUU = nullptr;                                   \
  get_index_with_int_info(                                    \
                         IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM, \
                         &IDX_MGR,                            \
                         allresult,                           \
                         QRY,                                 \
                         int_info);                           \
  get_module_tuning(MODULE, allresult, &tuningUU, DATASIZE);  \
  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,   \
                "scenario(%s)",                               \
                allresult->scenario_name);                    \
                                                              \
  void* tuningLU = nullptr;                                   \
  get_index_with_int_info(                                    \
                         IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM, \
                         &IDX_MGR,                            \
                         allresult,                           \
                         QRY,                                 \
                         int_info);                           \
  get_module_tuning(MODULE, allresult, &tuningLU, DATASIZE);  \
                                                              \
  DYNAMIC_KEY_GROUP& group_idx = allresult->group_idx[MODULE]; \
                                                              \
  ISO_Zoom_interpInfo_T interpInfo = {                        \
  .u4RealISO = static_cast<uint32_t>(QRY_WITH_SYS_INFO.i4Iso), \
  .u4RealZoom = static_cast<uint32_t>(                        \
    QRY_WITH_SYS_INFO.i4ZoomRatio_x100),                      \
  .u4UpperISO =                                               \
    static_cast<uint32_t>(m_all_interval.get_env_value(       \
      EDim_ISO, group_idx.isoGroup,                           \
      QRY_WITH_SYS_INFO.int_info.idx_iso_u)),                 \
  .u4LowerISO =                                               \
    static_cast<uint32_t>(m_all_interval.get_env_value(       \
      EDim_ISO, group_idx.isoGroup,                           \
      QRY_WITH_SYS_INFO.int_info.idx_iso_l)),                 \
  .u4UpperZoom =                                              \
    static_cast<uint32_t>(m_all_interval.get_env_value(       \
      EDim_Zoom, group_idx.zoomGroup,                         \
      QRY_WITH_SYS_INFO.int_info.idx_zoom_u)),                \
  .u4LowerZoom =                                              \
    static_cast<uint32_t>(m_all_interval.get_env_value(       \
      EDim_Zoom, group_idx.zoomGroup,                         \
      QRY_WITH_SYS_INFO.int_info.idx_zoom_l)),                \
  .Upper_Iso_Lower_zoom = tuningUL,                           \
  .Lower_Iso_Lower_zoom = tuningLL,                           \
  .Upper_Iso_Upper_zoom = tuningUU,                           \
  .Lower_Iso_Upper_zoom = tuningLU,                           \
  .tripodOutput = nullptr,                                    \
  .skipTemporalSmooth = false,                                \
  .frameNum = 0,                                              \
  .history = nullptr,                                         \
  .is_p1 = false,                                             \
  };                                                          \
                                                              \
  ISP_INTERPOLATION(MODULE, &interpInfo, P_OUT);

inline static int64_t _bit_diff_transfer(int bit_diff, int64_t offset) {
  if (bit_diff >= 0) {
    return (abs(offset) << bit_diff);
  } else {
    return ((abs(offset) + (1 << (-bit_diff - 1))) >> (-bit_diff));
  }
}

namespace mtk {
namespace isphal {
namespace v1_0 {

//
// IspGroupType_ME_TCY
//
template <>
int TuningDataProvider::readData<IspGroupType_ME_TCY::DBType>(
    IspGroupType_ME_TCY::DBType* p_out,
    NSIspTuning::EModuleDB_T module,
    const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 _mapping_info = {};
  memcpy(static_cast<void*>(&_mapping_info),
         &(qry_with_sys_info.mapping_info),
         sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));
  DATA_PROVIDER_GET_DB_TUNING_WITH_SYS_INFO(module, m_idxmgr,
                              _mapping_info, p_out,
                              sizeof(IspGroupType_ME_TCY::DBType));
  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_ME_TCY::DBType>(
    IspGroupType_ME_TCY::DBType* p_out,
    NSIspTuning::EModuleDB_T module,
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry) {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 _mapping_info = {};
  memcpy(static_cast<void*>(&_mapping_info), &(qry),
         sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));
  DATA_PROVIDER_GET_DB_TUNING(module, m_idxmgr, _mapping_info, p_out,
                              sizeof(IspGroupType_ME_TCY::DBType));
  return 0;
}


bool TuningDataProvider::readDataForFeature(void* p_out,
      int data_size,
      EModuleDB_T atms_module,
      const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry) {
  if (m_debugEnable) {
    auto converter = MappinginfoConverter::createInstance();
    HAL_LLD1("module(%d)(%s) enter for DB data, size(%d)",
             atms_module,
             std::string(converter->factorToStringModule(atms_module)).c_str(),
                         data_size);
  }

  if (atms_module >= EModuleDB_NUM) {
    HAL_LLE1("module(%d) exceed EModuleDB_NUM(%d)",
             atms_module, EModuleDB_NUM);
    return false;
  }

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 _mapping_info = {};
  memcpy(static_cast<void*>(&_mapping_info), &(qry),
         sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));

  switch (atms_module) {
    // case EModuleDB_XXX:
    default:
      DATA_PROVIDER_GET_DB_TUNING(
        atms_module, m_idxmgr, _mapping_info, p_out, data_size);
      return true;
  }
  return true;
}

bool TuningDataProvider::readDataForFeature(
    void* p_out,
    int data_size,
    SW_TOP_DB_MODULE module,
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry) {

  if (m_debugEnable) {
    auto converter = MappinginfoConverter::createInstance();
    HAL_LLD1("module(%d)(%s) enter SW top control  data, size(%d)",
             module,
             std::string(converter->factorToStringModule(module)).c_str(),
                         data_size);
  }

  if (module >= F_SW_TOP_DB_MODULE_NUM) {
    HAL_LLE1("module(%d) exceed F_SW_TOP_DB_MODULE_NUM(%d)",
             module, F_SW_TOP_DB_MODULE_NUM);
    return false;
  }
  HAL_LLSUD2_IF(m_debugEnable & DATA_PROVIDER_LOG_PERFRAME,
                "%s", TUNING_MAPPING_INFO(qry).to_string().c_str());

  auto sw_top_control_mgr = SwTopCtrlMgr::getInstance(m_sensor_index);
  if (sw_top_control_mgr) {
    sw_top_control_mgr->getCtrl(p_out,
      data_size,
      module,
      qry);
  }
  return true;
}

bool TuningDataProvider::readDataForFeature(
    void* p_out,
    int data_size,
    SW_TOP_DB_MODULE module,
    const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info) {

  readDataForFeature(
    p_out, data_size, module, qry_with_sys_info.mapping_info);
  return true;
}

bool TuningDataProvider::readDataForFeature(void* p_out,
      int data_size,
      EModuleDB_T atms_module,
      const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info) {
  if (m_debugEnable) {
    auto converter = MappinginfoConverter::createInstance();
    HAL_LLD1("module(%d)(%s) enter for DB data, size(%d)",
             atms_module,
             std::string(converter->factorToStringModule(atms_module)).c_str(),
                         data_size);
  }

  if (atms_module >= EModuleDB_NUM) {
    HAL_LLE1("module(%d) exceed EModuleDB_NUM(%d)",
             atms_module, EModuleDB_NUM);
    return false;
  }

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 _mapping_info = {};
  memcpy(static_cast<void*>(&_mapping_info),
         &(qry_with_sys_info.mapping_info),
         sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));

  switch (atms_module) {
    // case EModuleDB_XXX:
    default:
      DATA_PROVIDER_GET_DB_TUNING_WITH_SYS_INFO(
        atms_module, m_idxmgr, _mapping_info, p_out, data_size);
      DATA_PROVIDER_GET_DB_TUNING_ISO_ZOOM_INTERPOLATION(
        atms_module, m_idxmgr, _mapping_info,
        qry_with_sys_info, p_out, data_size);
      return true;
  }
  return true;
}

void TuningDataProvider::getLatestMappingInfo(
  CAM_IDX_QRY_COMB_ISP7& output) {
  auto idx_mgr = IdxMgr::createInstance(
    static_cast<ESensorDev_T>(m_sensor_dev_id));
  idx_mgr->getLatestMappingInfo(static_cast<ESensorDev_T>(m_sensor_dev_id),
    output);
}

void TuningDataProvider::getLatestMappingInfo(
  CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& output) {
  auto idx_mgr = IdxMgr::createInstance(
    static_cast<ESensorDev_T>(m_sensor_dev_id));
  idx_mgr->getLatestMappingInfo(static_cast<ESensorDev_T>(m_sensor_dev_id),
    output);
}

void TuningDataProvider::getStaticObcOfst(
  int& ofst_r, int& ofst_gr, int& ofst_gb, int& ofst_b) {
  CAM_IDX_QRY_COMB_ISP7 qry = {};
  isp_obc_Param OBCTuning = {};

  readDataForFeature(reinterpret_cast<void*>(&OBCTuning),
                     sizeof(isp_obc_Param),
                     NSIspTuning::EModuleDB_OBC, qry);

  int bit_diff = 12 - OBCTuning.OBC_TUNE_BIT;
  ofst_r = (_bit_diff_transfer(bit_diff,
              static_cast<int64_t>(OBCTuning.OBC_OFST_TUNE_R)) + 500) / 1000;
  ofst_gr = (_bit_diff_transfer(bit_diff,
              static_cast<int64_t>(OBCTuning.OBC_OFST_TUNE_GR)) + 500) / 1000;
  ofst_gb = (_bit_diff_transfer(bit_diff,
              static_cast<int64_t>(OBCTuning.OBC_OFST_TUNE_GB)) + 500) / 1000;
  ofst_b = (_bit_diff_transfer(bit_diff,
              static_cast<int64_t>(OBCTuning.OBC_OFST_TUNE_B)) + 500) / 1000;
}

void TuningDataProvider::write_scenario_data_for_feature(
  const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
  const std::shared_ptr<AllModuleQueryResult>& allresult,
  NSIspTuning::EModuleDB_T module) {
  bool i4RecorderEnable = mtk::isphal::GET_PROP(
      "vendor.debug.camera.scenarioRecorder.enable", 0);
  bool i4StreamNddEnable = mtk::isphal::GET_PROP(
      "vendor.debug.ndd.prv_ready", 0);
  bool i4ForceATMsRecordEnable = mtk::isphal::GET_PROP(
      "vendor.debug.atms.force_dump", 0);

  i4StreamNddEnable = (i4StreamNddEnable || i4ForceATMsRecordEnable);

  if (i4RecorderEnable &&
    (i4StreamNddEnable || qry.eAction == EAction_Capture)) {
    auto converter = MappinginfoConverter::createInstance();
    std::string scenario_str = "";
    std::string sensor_str = "";
    std::string index_str = "";

    scenario_str = "[ATMS][SenIdx:" + std::to_string(m_sensor_index) +
                   "][Feature:" + std::to_string(qry.eFeature) +
                   "][Stage:" + std::to_string(qry.eStage) + "(" +
                   Stage_str[qry.eStage] + ")][Module:" +
                   std::to_string(module) + "(" +
                   std::string(converter->factorToStringModule(module)) +
                   ")] scenario(" + std::string(allresult->scenario_name) +
                   "), " + TUNING_MAPPING_INFO(qry).to_string();

    sensor_str = "[ATMS][SenIdx:" + std::to_string(m_sensor_index) +
                 "][Feature:" + std::to_string(qry.eFeature) +
                 "][Stage:" + std::to_string(qry.eStage) + "(" +
                 Stage_str[qry.eStage] + ")][Module:" +
                 std::to_string(module) + "(" +
                 std::string(converter->factorToStringModule(module)) +
                 ")][sensor] " + path;

    index_str = "[ATMS][SenIdx:" + std::to_string(m_sensor_index) +
                "][Feature:" + std::to_string(qry.eFeature) +
                "][Stage:" + std::to_string(qry.eStage) + "(" +
                Stage_str[qry.eStage] + ")][Module:" +
                std::to_string(module) + "(" +
                std::string(converter->factorToStringModule(module)) +
                ")][Index] (" + std::string(allresult->scenario_name) +
                ") " + std::string(converter->factorToStringModule(module)) +
                ":(" + std::to_string(allresult->idxBase[module]) + ") ";

    {
      std::lock_guard<std::mutex> lock(m_srLock);
      if (qry.eAction == EAction_Capture) {
        m_tuning_capture_history.push_back(scenario_str);
        m_tuning_capture_history.push_back(sensor_str);
        m_tuning_capture_history.push_back(index_str);
      } else {
        m_tuning_preview_history.push_back(scenario_str);
        m_tuning_preview_history.push_back(sensor_str);
        m_tuning_preview_history.push_back(index_str);
      }
    }
  }
}

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
