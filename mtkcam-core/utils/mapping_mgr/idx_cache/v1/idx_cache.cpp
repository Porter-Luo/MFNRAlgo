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
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "idx_cache"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <mtkcam-interfaces/utils/std/Log.h>

#include <mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h>
#include <mtkcam-core/utils/mapping_mgr/idx_cache.h>
#include <nvbuf_util.h>

#include <mtkcam-interfaces/utils/std/ULog.h>

#include <mtkcam-interfaces/utils/std/Trace.h>

#include <cam_idx_stage_mapping.h>

#include <EApp_string.h>
#include <EIspProfile_string.h>
#include <EModule_string.h>
#include <ESensorMode_string.h>
#include <vector>
#include <string>
#include <memory>

#define IDX_LOGE(fmt, arg...) \
  CAM_ULOGE(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, \
    "[%s] " fmt, __FUNCTION__, ##arg)
#define IDX_LOGD(fmt, arg...) \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, \
    "[%s] " fmt, __FUNCTION__, ##arg)

#define IDX_LOGD_IF(cond, ...) \
  do {                         \
    if ((cond)) {              \
      IDX_LOGD(__VA_ARGS__);   \
    }                          \
  } while (0)

#define IDX_CACHE_TRACE_BEGIN(...)            \
  do {                                  \
    if (m_bTraceEnable) {               \
      CAM_TRACE_FMT_BEGIN(__VA_ARGS__); \
    }                                   \
  } while (0)
#define IDX_CACHE_TRACE_END()    \
  do {                     \
    if (m_bTraceEnable) {  \
      CAM_TRACE_FMT_END(); \
    }                      \
  } while (0)

// using namespace NSIspTuning;

namespace NSIspTuning {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MUINT8 IdxCache::s_idxReMapping[IDXCACHE_VALTYPE_NUM] = {
    0,  // IDXCACHE_VALTYPE_CURRENT
    0,  // IDXCACHE_VALTYPE_LOWERISO
    1,  // IDXCACHE_VALTYPE_UPPERISO
    0,  // IDXCACHE_VALTYPE_LOWERLV
    1,  // IDXCACHE_VALTYPE_UPPERLV
    0,  // IDXCACHE_VALTYPE_LOWERLV_LOWERCT
    1,  // IDXCACHE_VALTYPE_LOWERLV_UPPERCT
    2,  // IDXCACHE_VALTYPE_UPPERLV_LOWERCT
    3,  // IDXCACHE_VALTYPE_UPPERLV_UPPERCT
};

IdxCache::IdxCache(uint32_t eSensorDev, uint64_t user_id)
    : m_bEnabled(MTRUE),
      m_eSensorDev(eSensorDev),
      m_user_id(user_id),
      QRY2Result(LRU_CACHE_BUFFER_SIZE, LRU_CACHE_BUCKET_COUNT) {
  CAM_TRACE_NAME("IdxCache_Constructor");
  getPropInt("vendor.debug.idxcache.log", &m_bLogEnable, 0);
  getPropInt("vendor.debug.atms.dump", &m_bDumpLogEnable, 0);
  getPropInt("vendor.debug.idxcache.trace", &m_bTraceEnable, 0);
  m_scenarioNs = 0;
  for (int i = 0; i < HASH_TABLE_NUM; ++i) {
    m_all_result_tbl[i] = {};
  }
  for (int i = 0; i < IDXCACHE_VALTYPE_NUM; ++i) {
    m_interp_offset_tbl[i] = i * INTERP_OFFSET;
  }
  for (int i = 0; i < NSIspTuning::ETripod_NUM; ++i) {
    m_tripod_offset_tbl[i] = i * TRIPOD_OFFSET;
  }
  IdxMgr::createInstance(m_eSensorDev)
      ->getScenarioInfo(m_eSensorDev, m_scenarioNs);

  ::memset(reinterpret_cast<void*>(m_perStageHead), 0, sizeof(m_perStageHead));

  int new_buffer_size = -1;
  getPropInt("vendor.debug.idxcache.buffer_size", &new_buffer_size, -1);
  if (new_buffer_size != -1) {
    IDX_LOGD("Reset LRU Cache buffer size(%d)", new_buffer_size);
    QRY2Result.resetBufferSize(new_buffer_size);
  }

  int new_bucket_count = -1;
  getPropInt("vendor.debug.idxcache.bucket_count", &new_bucket_count, -1);
  if (new_bucket_count != -1) {
    IDX_LOGD("Reset LRU Cache bucket count(%d)", new_bucket_count);
    QRY2Result.resetBucketCount(new_bucket_count);
  }
}

MVOID IdxCache::setEnable(MBOOL bEnabled) {
  m_bEnabled = bEnabled;
}

MVOID IdxCache::setLogEnable() {
  getPropInt("vendor.debug.idxcache.log", &m_bLogEnable, 0);
}

// DB
MUINT16 IdxCache::queryAllModuleIdxFromDB(
    const CAM_IDX_QRY_COMB_ISP7& sQry,
    std::shared_ptr<AllModuleQueryResult>& result,
    IDXCACHE_VALTYPE interpType) {
  IDX_CACHE_TRACE_BEGIN("IdxCache_queryAllModuleIdxFromDB");
  MBOOL bUseCache = m_bEnabled;
  TUNING_MAPPING_INFO tuning_mapping(sQry);

#ifdef IDX_STAGE_MAPPING_ENABLE
  uint32_t hash_tbl_idx = m_tripod_offset_tbl[
                            tuning_mapping.get(EDim_Tripod)] +
                          m_interp_offset_tbl[interpType] +
                          mapping_stage_in_use[tuning_mapping.eStage][1];

#else
  uint32_t hash_tbl_idx = m_tripod_offset_tbl[
                            tuning_mapping.get(EDim_Tripod)] +
                          m_interp_offset_tbl[interpType] +
                          tuning_mapping.eStage;
#endif

  std::shared_ptr<AllModuleQueryResult> search_result = nullptr;
  {
    std::lock_guard<std::mutex> _l(m_lock);
    size_t hash_val = tuning_mapping.to_hash();
    size_t& old_hash_val =
                  m_all_result_tbl[hash_tbl_idx].hash_val;
    ESensorMode_T& old_sensor_mode =
                  m_all_result_tbl[hash_tbl_idx].sensor_mode;
    ESensorFeature_T& old_sensor_feature =
                  m_all_result_tbl[hash_tbl_idx].sensor_feature;
    IDX_LOGD_IF(m_bLogEnable,
      "[Cache_Debug] hash_tbl_idx(%d) interpType(%d) "
      "hash_val(%lu) old_hash_val(%lu) old_ sensor_mode(%d) "
      "old_sensor_feature(%d) key: %s",
      hash_tbl_idx, interpType, hash_val, old_hash_val,
      old_sensor_mode, old_sensor_feature,
      tuning_mapping.to_string().c_str());
    if ((old_hash_val != hash_val) ||
        (old_sensor_mode != sQry.eSensorMode) ||
        (old_sensor_feature != sQry.eSensorFeature)) {
      old_hash_val = hash_val;
      old_sensor_mode = sQry.eSensorMode;
      old_sensor_feature = sQry.eSensorFeature;
      m_all_result_tbl[hash_tbl_idx].all_result_ptr =
                                              QRY2Result.get(tuning_mapping);
    }
    search_result = m_all_result_tbl[hash_tbl_idx].all_result_ptr;
    if (search_result) {
      result = search_result;
    }
  }

  if (!search_result) {
    result = std::make_shared<AllModuleQueryResult>(AllModuleQueryResult{});
    IDX_LOGD_IF(m_bLogEnable,
                "[%s] Unordered_map cache miss. tuning key(%lu): %s",
                __FUNCTION__, tuning_mapping.to_hash(),
                tuning_mapping.to_string().c_str());
    auto err = IdxMgr::createInstance(m_eSensorDev)
                ->queryAllModuleIdxFromDB(m_eSensorDev, sQry, *result);
    {
      std::lock_guard<std::mutex> _l(m_lock);
      QRY2Result.put(tuning_mapping, result);
      m_all_result_tbl[hash_tbl_idx].all_result_ptr = result;
    }
  }

  IDX_LOGD_IF(m_bLogEnable,
    "[Cache_Debug] scenario(%s) key: %s",
    result->scenario_name,
    tuning_mapping.to_string().c_str());

/*
  if (m_bLogEnable & 0x10) {
    uint64_t hash_key = qry_hash;

    IDX_LOGD_IF(m_bLogEnable & 0x100, "=== Current tuning mapping %s %lu ===",
                tuning_mapping.to_string().c_str(), hash_key);

    if (rev_test.find(hash_key) != rev_test.end()) {
      if (::memcmp(&tuning_mapping, &rev_test[hash_key],
          sizeof(TUNING_MAPPING_INFO)) != 0) {
          IDX_LOGD("=== Hit_hit tuning mapping %s ===",
                   rev_test[hash_key].to_string().c_str());
      }
    } else {
      rev_test[hash_key] = tuning_mapping;
    }
  }
*/
  IDX_CACHE_TRACE_END();
  return 0;
}

MVOID IdxCache::getEnv(ALL_ISP_INTERVAL& all_interval) {
  IdxMgr::createInstance(m_eSensorDev)->getEnv(m_eSensorDev,
                                               all_interval);
  return;
}

MVOID IdxCache::updateMergeKeyInfo(CAM_IDX_QRY_COMB_ISP7& sQry) {
  IdxMgr::createInstance(m_eSensorDev)->updateMergeKeyInfo(
                                            m_eSensorDev, sQry);
  return;
}

}  // namespace NSIspTuning
