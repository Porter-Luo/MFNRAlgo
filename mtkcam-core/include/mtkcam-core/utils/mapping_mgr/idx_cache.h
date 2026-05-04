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
#ifndef INCLUDE_MTKCAM_CORE_UTILS_MAPPING_MGR_IDX_CACHE_H_
#define INCLUDE_MTKCAM_CORE_UTILS_MAPPING_MGR_IDX_CACHE_H_
#ifndef PER_STAGE_NUM
#define PER_STAGE_CACHE_NUM (80)
#endif

#define LRU_CACHE_BUFFER_SIZE (500)
#define LRU_CACHE_BUCKET_COUNT (2000)
#define LRU_HASH_GOLDEN_RATIO 0x9e3779b97f4a7c16

#include <aaa_types.h>
#include <isp_tuning_cam_info.h>
#include <tuning_mapping/cam_idx_struct_ext.h>
#include <mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h>
#include <mtkcam-core/utils/LRUCache/LRUCache.h>

#include <functional>
#include <mutex>
#include <unordered_map>
#include <vector>
#include <memory>

#ifdef IDX_STAGE_MAPPING_ENABLE
constexpr uint32_t INTERP_OFFSET = IDXCACHE_STAGE_IN_USE_NUM;
#else
constexpr uint32_t INTERP_OFFSET = NSIspTuning::EStage_NUM;
#endif

constexpr uint32_t TRIPOD_OFFSET = INTERP_OFFSET * IDXCACHE_VALTYPE_NUM;
constexpr uint32_t HASH_TABLE_NUM = TRIPOD_OFFSET * NSIspTuning::ETripod_NUM;

using std::hash;
using std::unordered_map;

namespace NSIspTuning {

typedef enum : MUINT32 {
  IDXCACHE_STAGE_P1,
  IDXCACHE_STAGE_P2,
  IDXCACHE_STAGE_NUM
} IDXCACHE_STAGE;

typedef enum {
  IDXCACHE_QRYMODE_NORMAL,
  IDXCACHE_QRYMODE_FORCE,
  IDXCACHE_QRYMODE_NUM
} IDXCACHE_QRYMODE;

typedef union {
  MUINT16 val[4];
  struct {
    MUINT16 u2Val0;
    MUINT16 u2Val1;
    MUINT16 u2Val2;
    MUINT16 u2Val3;
  };
} IDXCACHE_VAL_T;

typedef struct _IDXCACHE_HASH_TBL {
  size_t hash_val;
  ESensorMode_T sensor_mode;
  ESensorFeature_T sensor_feature;
  std::shared_ptr<AllModuleQueryResult> all_result_ptr;
  _IDXCACHE_HASH_TBL() {
    hash_val = 0;
    sensor_mode = ESensorMode_Preview;
    sensor_feature = ESensorFeature_OFF;
    all_result_ptr = nullptr;
  }
} IDXCACHE_HASH_TBL;

class IdxCache {
 public:
  explicit IdxCache(uint32_t, uint64_t);

  MVOID setEnable(MBOOL bEnable);

  MUINT16 queryAllModuleIdxFromDB(
    const CAM_IDX_QRY_COMB_ISP7& sQry,
    std::shared_ptr<AllModuleQueryResult>& result,
    IDXCACHE_VALTYPE interpType = IDXCACHE_VALTYPE_CURRENT);

  MVOID setLogEnable();
  MVOID getEnv(ALL_ISP_INTERVAL& all_interval);
  MVOID updateMergeKeyInfo(CAM_IDX_QRY_COMB_ISP7& sQry);

  //
 private:
  struct my_hash {
    std::size_t operator()(const TUNING_MAPPING_INFO& sqry) const {
      return sqry.to_hash();
    }
  };
  MBOOL m_bEnabled;
  MBOOL m_bLogEnable;
  MBOOL m_bDumpLogEnable;
  MBOOL m_bTraceEnable;
  uint32_t m_eSensorDev;
  uint64_t m_user_id;

  char(*m_pScenarios)[][64];
  MUINT16 m_scenarioNs;

  static MUINT8 s_idxReMapping[IDXCACHE_VALTYPE_NUM];
  MUINT16 m_perStageHead[IDXCACHE_STAGE_NUM];
  // DB
  std::mutex m_lock;
  MBOOL m_cacheSameKeyDB;

  LRU_CACHE<TUNING_MAPPING_INFO, AllModuleQueryResult, my_hash> QRY2Result;
  IDXCACHE_HASH_TBL m_all_result_tbl[HASH_TABLE_NUM];
  uint32_t m_tripod_offset_tbl[NSIspTuning::ETripod_NUM];
  uint32_t m_interp_offset_tbl[IDXCACHE_VALTYPE_NUM];
  // unordered_map<size_t, TUNING_MAPPING_INFO> rev_test;
};

};      // namespace NSIspTuning
#endif  // INCLUDE_MTKCAM_CORE_UTILS_MAPPING_MGR_IDX_CACHE_H_
