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
#ifndef UTILS_MAPPING_MGR_3_0_CAM_IDX_MGR_IMPL_H_
#define UTILS_MAPPING_MGR_3_0_CAM_IDX_MGR_IMPL_H_

#include <mtkcam-interfaces/def/common.h>
#include <isp_tuning_custom.h>
#include <camera_custom_nvram.h>

#include <stdarg.h>
#include <vector>
#include <list>
#include <atomic>
#include <mutex>
#include <map>
#include <string>
#include <memory>

#include "isp_tuning/isp_tuning_cam_info.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

#include "SQLiteModule/sqlitemod_CFunction.h"
#include "SQLiteModule/sqlitemod_Handle.h"

/*
extra include path needed to use isp_tuning_cam_info.h
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/$(MTK_CAM_SW_VERSION)
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa
LOCAL_C_INCLUDES +=
$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa/$(MTK_CAM_SW_VERSION) LOCAL_C_INCLUDES
+= $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning LOCAL_C_INCLUDES +=
$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
*/
#include "isp_tuning/isp_tuning_sensor.h"

#define MAPPING_INFO_LIST_SIZE (150)
#define IDXMGRIMP_SIZE (5)

#define INVALID_SCENARIO 0xFFFF

// general
#define DB_FEATURE_NUM (EFeature_NUM)
#define DB_STAGE_NUM (EStage_NUM)
#define DB_MODULE_NUM (EModuleDB_NUM)

// path
#define ISP_INFO_DB_PATH \
  ("/DataSet/SQLiteModule/db/tuning_DB/ISP_info.db")
#define PARAMETER_DB_PATH \
  ("/DataSet/SQLiteModule/db/ParameterDB.db")
#define TUNING_DB_BASE_PATH \
  ("/DataSet/SQLiteModule/db/tuning_DB/")

// name
#define ISP_MAPPING_DB_NAME   ("ISP_mapping.db")
#define FEATURE_INFO_TABLE_NAME ("FeatureInfo")
#define COMBINE_FEATURE_INFO_TABLE_NAME ("CombineFeatureInfo")
#define STAGE_INFO_TABLE_NAME ("StageInfo")
#define DEFAULT_SENSOR_NAME ("default_sensor")
#define SCENARIO_TREE_TABLE_NAME ("ScenarioTree")
#define SCENARIO_TREE_ORDER_NAME ("ScenarioTreeOrder")
#define ANCHOR_ISO_TABLE_NAME ("Anchor_ISOMap")
#define ISO_MODULE_TABLE_NAME ("isp_Module")

#define COMBINE_FEATURE_INFO_KEY_NUM (4)

// SQL command
#define DB_FEATURE_SQL \
  ("SELECT db_FeatureName, db_FeatureOrder FROM db_Feature " \
  "ORDER BY db_FeatureID")
#define KEY_STAGE_SQL \
  ("SELECT key_StageName, key_StageOrder FROM key_Stage ORDER BY key_StageID")
#define FEATURE_INFO_GET_NAME_SQL \
  ("SELECT FeatureName FROM FeatureInfo ORDER BY FeatureOrder")
#define STAGE_INFO_GET_NAME_SQL \
  ("SELECT StageName FROM StageInfo ORDER BY StageOrder")
#define FEATURE_MODULE_SQL \
  ("SELECT FileGroup, Module, StageClassCount FROM isp_FeatureModule " \
  "ORDER BY FeatureModuleOrder")
#define DIM_SCENARIO_TREE_SQL \
  ("SELECT Dim_ScenarioTreeName FROM isp_Dim_ScenarioTree " \
  "ORDER BY Dim_ScenarioTreeOrder")
#define SENSOR_MAP_SQL \
  ("SELECT SensorName, DBName, ReleaseMemory FROM db_SensorDBMap")
#define SCENARIO_NODE_BASIC_SQL \
  ("SELECT * FROM ScenarioNode")
#define ANCHOR_ISO_BASIC_SQL \
  ("SELECT ISO FROM ")
#define GET_DB_TABLE_SQL \
  ("SELECT name FROM sqlite_master WHERE type=\"table\"")
#define ANCHOR_ISO_POSTFIX_SQL \
  (" ORDER BY ISO")
#define STAGE_INFO_POSTFIX_SQL \
  (" ORDER BY StageOrder")
#define FEATURE_INFO_POSTFIX_SQL \
  (" ORDER BY FeatureOrder")
#define COMBINE_FEATURE_INFO_POSTFIX_SQL \
  (" ORDER BY CombineFeatureOrder")
#define ISP_MODULE_POSTFIX_SQL \
  (" ORDER BY ModuleOrder")
#define GET_IS_RESERVED_COLUMN_SQL \
  ("SELECT IsReserved FROM Tree_misc;")


// prefix
#define COMBINE_FEATURE_INFO_GET_NAME_SQL_PREFIX \
  ("FeatureID, StageID, FlashID, CustomFeatureID, ")

// postfix
#define FEATURE_INFO_POSTFIX ("_FeatureModuleID")
#define COMBINE_FEATURE_INFO_POSTFIX ("_CombineFeatureModuleID")
#define STAGE_INFO_POSTFIX ("_StageID")
#define SCENARIO_TREE_BASE_POSTFIX ("_Base")
#define SCENARIO_TREE_ISO_GROUP_POSTFIX ("_IsoMap")
#define SCENARIO_TREE_HASH_POSTFIX ("_Hash")

typedef struct {
  MUINT16 idx;
  MUINT16 scenario;
  MUINT16 group;
} IDX_QUERY_RESULT;

typedef struct {
  MUINT16 idx;
  MUINT16 scenario;
  char* pScenario;
  MUINT16 group;
  MUINT16 base;
  MUINT16 rule_type;
  MUINT16* pModExpend;
} IDXMGR_QUERY_RESULT;

struct FeatureModuleQueryResult {
  uint16_t idxBase;
  DYNAMIC_KEY_GROUP group_idx;
  uint16_t expand_info;
};

class IdxBase {
 public:
  virtual ~IdxBase() {}
};

class IdxMask : public IdxBase {
 public:
  IdxMask();
  virtual ~IdxMask();

 private:
  MVOID genKey(std::vector<MUINT16>& factor);
  MINT32 compareKey(MUINT32* key_in, MUINT32* key_golden);

  EModule_T m_mod;
  MUINT16 dim_ns;
  MUINT16* dims;
  MUINT16* expand;
  MUINT32 entry_ns;
  MUINT32 key_sz;
  MUINT16* acc_factor_ns;
  MUINT32* key;
};


typedef MUINT32 (IspTuningCustom::*mappingfn)(MUINT32, MVOID*);
#define CALL_MEMBER_FN(object, ptrToMember) ((object).*(ptrToMember))

class IdxMgrImplBase {
 public:
  static std::shared_ptr<IdxMgrImplBase> getInstance(MUINT32 eSensorDev);

  IdxMgrImplBase();
  virtual ~IdxMgrImplBase();

  virtual MVOID init(uint32_t sensorIdx) = 0;
  virtual MUINT16 queryAllModuleIdxFromDB(const CAM_IDX_QRY_COMB_ISP7& qry,
                                          AllModuleQueryResult& all_result) = 0;
  virtual MVOID updateLatestMappingInfo(const CAM_IDX_QRY_COMB_ISP7& qry) = 0;
  virtual MVOID getLatestMappingInfo(CAM_IDX_QRY_COMB_ISP7& qry) = 0;
  virtual MVOID updateLatestMappingInfo(
    const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry) = 0;
  virtual MVOID getLatestMappingInfo(
    CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry) = 0;
  virtual std::string& getSensorDBfilePath() = 0;
  virtual MBOOL getSensorReleaseMemoryHint() = 0;
  virtual std::string& getSensorName() = 0;
  virtual MVOID getEnv(ALL_ISP_INTERVAL& all_interval) = 0;
  virtual MUINT16 getScenarioNs() = 0;
  virtual MVOID updateMergeKeyInfo(CAM_IDX_QRY_COMB_ISP7& sQry) = 0;
};

class IdxMgrImpl : public IdxMgrImplBase {
 public:
  static std::shared_ptr<IdxMgrImplBase> getInstance(MUINT32 eSensorDev);

  explicit IdxMgrImpl(uint32_t sensorIdx);
  ~IdxMgrImpl();

  virtual MVOID init(uint32_t sensorIdx);
  virtual MUINT16 queryAllModuleIdxFromDB(const CAM_IDX_QRY_COMB_ISP7& qry,
                                          AllModuleQueryResult& all_result);
  virtual MVOID updateLatestMappingInfo(const CAM_IDX_QRY_COMB_ISP7& qry);
  virtual MVOID getLatestMappingInfo(CAM_IDX_QRY_COMB_ISP7& qry);
  virtual MVOID updateLatestMappingInfo(
    const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry);
  virtual MVOID getLatestMappingInfo(CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry);
  void replaceKey(const TUNING_MAPPING_INFO& qry,
                  std::vector<int16_t>& modified_qry);
  void downScaleKey(TUNING_MAPPING_INFO& qry);

  void calExpandResult(const int& feature_module,
                       const uint16_t& expand_info,
                       ExpandResult_T& expand_cal_result,
                       const DYNAMIC_KEY_GROUP& group_idx,
                       const bool& isReserverd);
  void calAllmoduleIdx(const TUNING_MAPPING_INFO& qry,
                       const std::vector<int16_t>& modified_qry,
                       AllModuleQueryResult& all_result,
                       const CAM_IDX_QRY_COMB_ISP7& _qry);
  virtual std::string& getSensorDBfilePath();
  virtual MBOOL getSensorReleaseMemoryHint();
  virtual std::string& getSensorName();
  virtual MVOID getEnv(ALL_ISP_INTERVAL& all_interval);
  virtual MUINT16 getScenarioNs();
  virtual MVOID updateMergeKeyInfo(CAM_IDX_QRY_COMB_ISP7& sQry);

 private:
  MBOOL parseDBFeatureTbl(sqlitemod_SQLCHandle* handle,
                          std::vector<std::string>& parameterDB_feature);
  MBOOL parseKeyStageTbl(sqlitemod_SQLCHandle* handle,
                         std::vector<std::string>& parameterDB_stage);
  MBOOL parseFeatureInfoTbl(sqlitemod_SQLCHandle* handle,
                            const std::vector<std::string>& parameterDB_feature,
                            const std::vector<std::string>& module_list);
  MBOOL parseCombineFeatureInfoTbl(
    sqlitemod_SQLCHandle* handle,
    const std::vector<std::string>& parameterDB_feature,
    const std::vector<std::string>& module_list);
  MBOOL parseIspFeatureModuleTbl(sqlitemod_SQLCHandle* handle,
                                 std::vector<std::string>& feature_module_list);
  MBOOL parseStageInfoTbl(sqlitemod_SQLCHandle* handle,
                          const std::vector<std::string>& parameterDB_stage,
                          const std::vector<std::string>& module_list);
  MBOOL parseIspModuleTbl(sqlitemod_SQLCHandle* handle,
                          std::vector<std::string>& module_list);
  MBOOL parseSensorDBMapTbl(sqlitemod_SQLCHandle* handle,
                            const std::string& sensorName,
                            const uint32_t moduleId);
  MBOOL parseScenarioTreeTbl(
    sqlitemod_SQLCHandle* handle,
    const std::vector<std::string>& feature_module_list);
  MBOOL parseScenarioNodeTbl(sqlitemod_SQLCHandle* handle);
  MBOOL parseAnchorTbl(sqlitemod_SQLCHandle* handle);
  MBOOL parseDownScaleTbl(sqlitemod_SQLCHandle* handle);
  MBOOL parseMergeKeyTbl(sqlitemod_SQLCHandle* handle);
  MBOOL parseParameterDB(std::vector<std::string>& parameterDB_feature,
                         std::vector<std::string>& parameterDB_stage);
  MBOOL parseIspInfoDB(const std::string& sensorName,
                       const std::vector<std::string>& parameterDB_feature,
                       const std::vector<std::string>& parameterDB_stage,
                       std::vector<std::string>& feature_module_list,
                       const uint32_t moduleId);

  MBOOL parseIspMappingDB(
      const std::vector<std::string>& feature_module_list);
  std::vector<std::string> getTblColNames(sqlitemod_SQLCHandle* handle,
                                          const std::string& table_name);
  std::vector<std::string> getTblColNamesOrigin(
    sqlitemod_SQLCHandle* handle,
    const std::string& table_name);
  virtual std::vector<std::string> getDBTblNames(sqlitemod_SQLCHandle* handle);

  std::string printMissingCols(std::vector<std::string>& col_names,
                               const std::string& err_sql_cmd);
  void printAllocatedMemFromDB();

  std::mutex m_lock;
  IdxBase* m_pMobObj[EModule_NUM];
  MUINT16* m_pFactorNs;
  MUINT16 m_scenarioNs;
  mappingfn m_funcs[EDim_NUM];
  IspTuningCustom* m_pIspTuningCustom;
  CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO m_latest_mappingInfo_with_sysinfo;
  // DB
  std::string m_sensorDBfilePath;
  std::string m_sensorName;
  uint32_t m_moduleId;
  size_t m_sensor_index;
  bool m_sensorReleaseMemory;

  struct ScenarioResult{
       std::vector<FeatureModuleQueryResult> module_result;
       std::vector<ExpandResult_T> expand_cal_result;
       std::string scenario_name;
  };

  std::map<std::vector<int16_t>, ScenarioResult> m_global_mapping;

  std::vector<std::map<std::array<MINT16, 2>, std::array<MINT16, 2>>>
    m_scenario_node;

  std::vector<uint16_t> m_feature_module_stage_count;
  DOWN_SCALE_TBL all_down_scale_tbl;
  std::vector<std::vector<uint16_t>> m_feature_module;
  std::vector<std::vector<int>> m_combine_feature_info;
  std::vector<std::vector<uint16_t>> m_combine_feature_module;
  std::vector<std::vector<uint16_t>> m_stage_info;
  uint16_t m_db_feature_module_num;
  ALL_ISP_INTERVAL m_all_interval;
  // GROUP_UPPER_BOUND m_group_upper_bound;
  MERGE_KEY_INFO m_merge_key_info;
};

#endif  // UTILS_MAPPING_MGR_3_0_CAM_IDX_MGR_IMPL_H_
