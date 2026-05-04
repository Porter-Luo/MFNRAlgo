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

// aaa / include
#include <nvbuf_util.h>

// stl
#include <tuple>

#include <memory>
#include <string>
#include <unordered_map>

#define DATA_PROVIDER_GET_DB_TUNING_WITH_SYS_INFO( \
    MODULE, IDX_MGR, QRY_WITH_SYS_INFO, P_OUT, DATASIZE) \
  void* ptr = nullptr;  \
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;  \
  IDX_MGR.queryAllModuleIdxFromDB(  \
  QRY_WITH_SYS_INFO.mapping_info, allresult); \
  get_module_tuning(MODULE, \
    allresult, &ptr, DATASIZE); \
  memcpy(reinterpret_cast<void*>(P_OUT), ptr, DATASIZE); \
  MTKISPHAL_LOGD("[%s] scenario(%s) %s", \
                __FUNCTION__, \
                allresult->scenario_name.c_str(), \
                TUNING_MAPPING_INFO( \
                QRY_WITH_SYS_INFO.mapping_info).to_string().c_str());

#define DATA_PROVIDER_GET_DB_TUNING( \
    MODULE, IDX_MGR, QRY, P_OUT, DATASIZE) \
  void* ptr = nullptr;  \
  std::shared_ptr<AllModuleQueryResult> allresult = nullptr;  \
  IDX_MGR.queryAllModuleIdxFromDB(QRY, allresult); \
  get_module_tuning(MODULE, \
    allresult, &ptr, DATASIZE); \
  memcpy(reinterpret_cast<void*>(P_OUT), ptr, DATASIZE); \
  MTKISPHAL_LOGD("[%s] scenario(%s) %s", \
              __FUNCTION__, \
              allresult->scenario_name.c_str(), \
              TUNING_MAPPING_INFO( \
              QRY).to_string().c_str());

#define DATA_PROVIDER_GET_DB_TUNING_ISO_ZOOM_INTERPOLATION(   \
    MODULE, IDX_MGR, QRY_WITH_SYS_INFO, P_OUT, DATASIZE)      \
  std::shared_ptr<AllModuleQueryResult> _allresult = nullptr;  \
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 mapping_info = {};       \
  memcpy(static_cast<void*>(&mapping_info),                   \
      &(QRY_WITH_SYS_INFO.mapping_info),                      \
      sizeof(NSIspTuning::CAM_IDX_QRY_COMB_ISP7));            \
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
                         mapping_info,                        \
                         int_info);                           \
  get_module_tuning(MODULE, allresult, &tuningUL, DATASIZE);  \
                                                              \
  void* tuningLL = nullptr;                                   \
  get_index_with_int_info(                                    \
                         IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM, \
                         &IDX_MGR,                            \
                         allresult,                           \
                         mapping_info,                        \
                         int_info);                           \
  get_module_tuning(MODULE, allresult, &tuningLL, DATASIZE);  \
  MTKISPHAL_LOGD("[%s] scenario(%s)",                         \
                __FUNCTION__,                                 \
                allresult->scenario_name.c_str());             \
                                                              \
  void* tuningUU = nullptr;                                   \
  get_index_with_int_info(                                    \
                         IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM, \
                         &IDX_MGR,                            \
                         allresult,                           \
                         mapping_info,                        \
                         int_info);                           \
  get_module_tuning(MODULE, allresult, &tuningUU, DATASIZE);  \
  MTKISPHAL_LOGD("[%s] scenario(%s)",                         \
                __FUNCTION__,                                 \
                allresult->scenario_name.c_str());             \
                                                              \
                                                              \
  void* tuningLU = nullptr;                                   \
  get_index_with_int_info(                                    \
                         IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM, \
                         &IDX_MGR,                            \
                         allresult,                           \
                         mapping_info,                        \
                         int_info);                           \
  get_module_tuning(MODULE, allresult, &tuningLU, DATASIZE);  \
                                                              \
  int group_idx = allresult->isoGroup[MODULE];                 \
                                                              \
  ISO_Zoom_interpInfo_T interpInfo = {                        \
  .u4RealISO = static_cast<uint32_t>(QRY_WITH_SYS_INFO.i4Iso), \
  .u4RealZoom = static_cast<uint32_t>(                        \
    QRY_WITH_SYS_INFO.i4ZoomRatio_x100),                      \
  .u4UpperISO =                                               \
    static_cast<uint32_t>(m_all_interval.Iso_Env[group_idx][  \
    QRY_WITH_SYS_INFO.int_info.idx_iso_u[group_idx]]),        \
  .u4LowerISO =                                               \
    static_cast<uint32_t>(m_all_interval.Iso_Env[group_idx][  \
    QRY_WITH_SYS_INFO.int_info.idx_iso_l[group_idx]]),        \
  .u4UpperZoom =                                              \
    static_cast<uint32_t>(m_all_interval.Zoom_Env[            \
    QRY_WITH_SYS_INFO.int_info.idx_zoom_u]),                  \
  .u4LowerZoom =                                              \
    static_cast<uint32_t>(m_all_interval.Zoom_Env[            \
    QRY_WITH_SYS_INFO.int_info.idx_zoom_l]),                  \
  .Upper_Iso_Lower_zoom = tuningUL,                           \
  .Lower_Iso_Lower_zoom = tuningLL,                           \
  .Upper_Iso_Upper_zoom = tuningUU,                           \
  .Lower_Iso_Upper_zoom = tuningLU,                           \
  .tripodOutput = nullptr,                                    \
  .skipTemporalSmooth = false,                                \
  .frameNum = 0,                                              \
  .history = nullptr,                                         \
  };                                                          \
                                                              \
  ISP_INTERPOLATION(MODULE, &interpInfo, P_OUT);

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
    DATA_PROVIDER_GET_DB_TUNING_WITH_SYS_INFO(module, m_idxmgr,
                              qry_with_sys_info, p_out,
                              sizeof(IspGroupType_ME_TCY::DBType));
  return 0;
}

template <>
int TuningDataProvider::readData<IspGroupType_ME_TCY::DBType>(
    IspGroupType_ME_TCY::DBType* p_out,
    NSIspTuning::EModuleDB_T module,
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry) {
  DATA_PROVIDER_GET_DB_TUNING(module, m_idxmgr, qry, p_out,
                              sizeof(IspGroupType_ME_TCY::DBType));
  return 0;
}


bool TuningDataProvider::readDataForFeature(void* p_out,
      int data_size,
      EModuleDB_T atms_module,
      const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry) {
  MTKISPHAL_LOGD("[%s] module(%d) enter for DB data, size(%d)",
    __FUNCTION__, atms_module, data_size);

  if (atms_module >= EModuleDB_NUM) {
    MTKISPHAL_LOGE("[%s] module(%d) exceed EModuleDB_NUM(%d)",
      __FUNCTION__, atms_module, EModuleDB_NUM);
    return false;
  }

  switch (atms_module) {
    case EModuleDB_FW_ME_TCY:
    {
      // if user need interpolation
      auto err = readData<IspGroupType_ME_TCY::DBType>(
        reinterpret_cast<IspGroupType_ME_TCY::DBType*>(p_out),
        atms_module, qry);
      break;
    }
    default:
      DATA_PROVIDER_GET_DB_TUNING(
        atms_module, m_idxmgr, qry, p_out, data_size);
      return true;
  }
  return true;
}

bool TuningDataProvider::readDataForFeature(void* p_out,
      int data_size,
      EModuleDB_T atms_module,
      const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info) {
  MTKISPHAL_LOGD("[%s] module(%d) enter for DB data, size(%d)",
    __FUNCTION__, atms_module, data_size);

  if (atms_module >= EModuleDB_NUM) {
    MTKISPHAL_LOGE("[%s] module(%d) exceed EModuleDB_NUM(%d)",
      __FUNCTION__, atms_module, EModuleDB_NUM);
    return false;
  }

  switch (atms_module) {
    case EModuleDB_FW_ME_TCY:
    {
      // if user need interpolation
      auto err = readData<IspGroupType_ME_TCY::DBType>(
        reinterpret_cast<IspGroupType_ME_TCY::DBType*>(p_out),
        atms_module, qry_with_sys_info);
      break;
    }
    default:
      DATA_PROVIDER_GET_DB_TUNING_WITH_SYS_INFO(
        atms_module, m_idxmgr, qry_with_sys_info, p_out, data_size);
      DATA_PROVIDER_GET_DB_TUNING_ISO_ZOOM_INTERPOLATION(
        atms_module, m_idxmgr, qry_with_sys_info, p_out, data_size);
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
  isp_obcofst_Param OBCTuning = {};

  readDataForFeature(reinterpret_cast<void*>(&OBCTuning),
                     sizeof(isp_obcofst_Param),
                     NSIspTuning::EModuleDB_OBC_OFST, qry);

  ofst_r = -(OBCTuning.OBC_OFST_R);
  ofst_gr = -(OBCTuning.OBC_OFST_GR);
  ofst_gb = -(OBCTuning.OBC_OFST_GB);
  ofst_b = -(OBCTuning.OBC_OFST_B);
}

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
