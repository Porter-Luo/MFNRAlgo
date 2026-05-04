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

#include <EApp_string.h>
#include <EIspProfile_string.h>
#include <EModule_string.h>
#include <ESensorMode_string.h>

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
    0,  // IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM
    1,  // IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM
    2,  // IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM
    3,  // IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM
    0,  // IDXCACHE_VALTYPE_LOWERISO_LOWERRATIO
    1,  // IDXCACHE_VALTYPE_LOWERISO_UPPERRATIO
    2,  // IDXCACHE_VALTYPE_UPPERISO_LOWERRATIO
    3,  // IDXCACHE_VALTYPE_UPPERISO_UPPERRATIO
};

IdxCache::IdxCache(MUINT32 eSensorDev)
    : m_bEnabled(MTRUE),
      m_eSensorDev(eSensorDev),
      m_cacheRuleType{0},
      m_modExpend{nullptr} {
  char* pScenario;
  getPropInt("vendor.debug.idxcache.log", &m_bLogEnable, 0);
  getPropInt("vendor.debug.atms.dump", &m_bDumpLogEnable, 0);
  ::memset(reinterpret_cast<void*>(m_cacheSameKey), 0, sizeof(m_cacheSameKey));
  ::memset(reinterpret_cast<void*>(m_cacheValid), 0, sizeof(m_cacheValid));
  ::memset(reinterpret_cast<void*>(m_cacheVal), 0, sizeof(m_cacheVal));
  ::memset(reinterpret_cast<void*>(m_scnIdx), 0, sizeof(m_scnIdx));
  m_scenarioNs = 0;
  IdxMgr::createInstance(m_eSensorDev)
      ->getScenarioInfo(m_eSensorDev, &pScenario, m_scenarioNs);
  m_pScenarios = (char(*)[][64])pScenario;
  if (!m_pScenarios) {
    IDX_LOGE("[IdxCache::IdxCache] m_pScenarios(NULL)\n");
  }

  ::memset(reinterpret_cast<void*>(m_perStageHead), 0, sizeof(m_perStageHead));
  ::memset(reinterpret_cast<void*>(m_writeHead), 0, sizeof(m_writeHead));

  auto err = NvBufUtil::getInstance().getBufAndRead(
      CAMERA_NVRAM_DATA_ISP, eSensorDev, (MVOID*&)m_pIspParam);
  if (err != 0)
    IDX_LOGE("getBufAndRead CAMERA_NVRAM_DATA_ISP failed");
}

MVOID IdxCache::setEnable(MBOOL bEnabled) {
  m_bEnabled = bEnabled;
}

MVOID IdxCache::updateKey(CAM_IDX_QRY_COMB_ISP7& sQry, IDXCACHE_STAGE eStage) {
  m_cacheSameKey[eStage] = MFALSE;
  MUINT16 writeHead = m_writeHead[eStage];

  for (MUINT32 i = 0; i < PER_STAGE_CACHE_NUM; i++) {
    MUINT32 searchHead =
        (writeHead + PER_STAGE_CACHE_NUM - i) % PER_STAGE_CACHE_NUM;
    if (::memcmp(&sQry, &m_key[eStage][searchHead],
                 sizeof(__CAM_IDX_QRY_COMB_FOR_IDXCACHE_ONLY))) {
      continue;
    } else {
      m_cacheSameKey[eStage] = MTRUE;
      m_perStageHead[eStage] = searchHead;
      IDX_LOGD_IF(m_bLogEnable, "[%s] stage(%d) cache hit stageHead(%d)",
                  __FUNCTION__, eStage, m_perStageHead[eStage]);
      break;
    }
  }

  if (m_cacheSameKey[eStage] == MFALSE) {
    m_writeHead[eStage] =
        (m_writeHead[eStage] + 1) %
        PER_STAGE_CACHE_NUM;  // move write head before write mapping info
    m_perStageHead[eStage] =
        m_writeHead[eStage];  // record write head for each stage
    ::memcpy(&m_key[eStage][m_writeHead[eStage]], &sQry,
             sizeof(CAM_IDX_QRY_COMB_ISP7));
    IDX_LOGD_IF(m_bLogEnable, "[%s] stage(%d) cache miss stageHead(%d)",
                __FUNCTION__, eStage, m_perStageHead[eStage]);
  }

  IDX_LOGD_IF(m_bLogEnable,
              "[IdxCache::%s (PF %s, SM %s, P2 %d, FLASH %d, APP %s, "
              "FD %d, ZOOM %d, LV %d, CT %d, ISO %d",
              __FUNCTION__, strEIspProfile[sQry.eFeature],
              strESensorMode[sQry.eSensorMode], sQry.eSize, sQry.eFlash,
              strEApp[sQry.eApp], sQry.eFaceDetection, sQry.eZoom_Idx,
              sQry.eLV_Idx, sQry.eCT_Idx, sQry.eISO_Idx[0]);
}

#define IDXCACHE_LOG(bHit, module, index, info, result)                        \
  IDX_LOGD_IF(m_bLogEnable,                                                    \
              "[IdxCache::From:%s] [Caller: %s] [Dev:%d-Mod:%s(%d)] (Idx %d) " \
              "(%s) (Feature %s, SM %s, P2 %d, FLASH %d, APP %s, FD %d, "      \
              "ZOOM %d, LV %d, CT %d, ISO %d, ISO_GROUP %d)  (Base_Idx %d)",   \
              bHit ? "IdxCache" : "IdxMgr", caller, m_eSensorDev,              \
              strEModule[module], module, index, (*m_pScenarios)[u2ScnIdx],    \
              strEIspProfile[info.eFeature], strESensorMode[info.eSensorMode], \
              info.eSize, info.eFlash, strEApp[info.eApp],                     \
              info.eFaceDetection, info.eZoom_Idx, info.eLV_Idx, info.eCT_Idx, \
              info.eISO_Idx[u2IsoGrpIdx], u2IsoGrpIdx, u2IdxBase);

MUINT16 IdxCache::query(EModule_T eMod,
                        IDXCACHE_STAGE eStage,
                        IDXCACHE_VALTYPE eType,
                        CAM_IDX_QRY_COMB_ISP7& sQry,
                        const char* caller,
                        IDXCACHE_QRYMODE eMode,
                        MUINT32 const userDefRealIso) {
  MUINT16 stageHead = m_perStageHead[eStage];
  MUINT16 u2Idx = 0, u2ScnIdx = 0, u2IsoGrpIdx = 0, u2IdxBase = 0,
          u2RuleType = 0;
  MUINT16* pModExpend = nullptr;
  IDXMGR_QUERY_RESULT result = {0, 0, NULL, 0, 0, 0, nullptr};
  MBOOL bUseCache = (m_bEnabled && (eMode == IDXCACHE_QRYMODE_NORMAL));
  MBOOL bCacheHit = MFALSE;
  MUINT8 idxType = s_idxReMapping[eType];

  if (bUseCache) {
    if (m_cacheSameKey[eStage] &&
        (m_cacheValid[eStage][stageHead][eMod] & ((MUINT8)0x1 << idxType))) {
      u2Idx = m_cacheVal[eStage][stageHead][eMod].val[idxType];
      u2IsoGrpIdx = m_cacheIsoGroup[eStage][stageHead][eMod].val[idxType];
      u2ScnIdx = m_scnIdx[eStage][stageHead];
      u2IdxBase = m_cacheIdxBase[eStage][stageHead][eMod].val[idxType];
      bCacheHit = MTRUE;

      u2RuleType = m_cacheRuleType[eStage][stageHead][eMod];
      pModExpend = m_modExpend[eMod];

      goto QUERY_EXIT;
    }
  }

  u2Idx = IdxMgr::createInstance(m_eSensorDev)
              ->query(m_eSensorDev, eMod, sQry, result, caller);

  // if (bUseCache)
  {
    m_cacheVal[eStage][stageHead][eMod].val[idxType] = u2Idx;
    m_scnIdx[eStage][stageHead] = u2ScnIdx = result.scenario;
    m_cacheValid[eStage][stageHead][eMod] |= ((MUINT8)0x1 << idxType);
    m_cacheIsoGroup[eStage][stageHead][eMod].val[idxType] = u2IsoGrpIdx =
        result.group;
    m_cacheIdxBase[eStage][stageHead][eMod].val[idxType] = u2IdxBase =
        result.base;
    m_cacheRuleType[eStage][stageHead][eMod] = u2RuleType = result.rule_type;
    m_modExpend[eMod] = pModExpend = result.pModExpend;
  }

QUERY_EXIT:
  if (u2ScnIdx >= m_scenarioNs) {
    IDX_LOGE(
        "[IdxCache::query] Scenario Index out of bounds, Scenario idx: %d, "
        "Total: %d",
        u2ScnIdx, m_scenarioNs);
    return 0;
  }

  MUINT16 u2IsoIdxForExpend = sQry.eISO_Idx[u2IsoGrpIdx];

  if (userDefRealIso != 0) {
    MUINT16 userDefIsoIdx = 0;
    MUINT16 _userDefIsoIdxU = 0;
    MUINT16 _userDefIsoIdxL = 0;
    if (!m_pIspParam) {
      IDX_LOGE("[IdxCache::query] m_pIspParam is nullptr");
      return 0;
    }
    MUINT16 length = m_pIspParam->ISPRegs.Iso_Env[u2IsoGrpIdx].u2Length;
    for (int i = 0; i < length; i++) {
      if (userDefRealIso <=
          m_pIspParam->ISPRegs.Iso_Env[u2IsoGrpIdx].IDX_Partition[i]) {
        userDefIsoIdx = i;
        break;
      }
    }

    if (userDefIsoIdx >=
        (EISO_T)m_pIspParam->ISPRegs.Iso_Env[u2IsoGrpIdx]
            .IDX_Partition[m_pIspParam->ISPRegs.Iso_Env[u2IsoGrpIdx].u2Length -
                           1]) {
      _userDefIsoIdxU = m_pIspParam->ISPRegs.Iso_Env[u2IsoGrpIdx].u2Length - 1;
      _userDefIsoIdxL = m_pIspParam->ISPRegs.Iso_Env[u2IsoGrpIdx].u2Length - 1;
    } else if (userDefIsoIdx == 0 ||
               userDefRealIso ==
                   (EISO_T)m_pIspParam->ISPRegs.Iso_Env[u2IsoGrpIdx]
                       .IDX_Partition[userDefIsoIdx]) {
      _userDefIsoIdxU = userDefIsoIdx;
      _userDefIsoIdxL = userDefIsoIdx;
    } else {
      _userDefIsoIdxU = userDefIsoIdx;
      _userDefIsoIdxL = userDefIsoIdx - 1;
    }

    switch (eType) {
      case IDXCACHE_VALTYPE_CURRENT:
      case IDXCACHE_VALTYPE_UPPERISO:
      case IDXCACHE_VALTYPE_LOWERLV:
      case IDXCACHE_VALTYPE_UPPERLV:
      case IDXCACHE_VALTYPE_LOWERLV_LOWERCT:
      case IDXCACHE_VALTYPE_LOWERLV_UPPERCT:
      case IDXCACHE_VALTYPE_UPPERLV_LOWERCT:
      case IDXCACHE_VALTYPE_UPPERLV_UPPERCT:
      case IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM:
      case IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM:
        u2IsoIdxForExpend = _userDefIsoIdxU;
        break;
      case IDXCACHE_VALTYPE_LOWERISO:
      case IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM:
      case IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM:
        u2IsoIdxForExpend = _userDefIsoIdxL;
        break;
      default:
        IDX_LOGE("[IdxCache::query] eType is invalid, eType(%d)", eType);
        break;
    }

    IDX_LOGD_IF(
        m_bLogEnable,
        "[IdxCache::user define ISO] [Dev:%d-Mod:%s(%d)] (Idx %d) (%s) , LV "
        "%d, CT %d, userDefISOIdx %d, ISO_GROUP %d  (Base_Idx %d), "
        "u2IsoIdxForExpend(%d), _userDefIsoIdxU(%d), _userDefIsoIdxL(%d)",
        m_eSensorDev, strEModule[eMod], eMod, u2Idx, (*m_pScenarios)[u2ScnIdx],
        sQry.eLV_Idx, sQry.eCT_Idx, userDefIsoIdx, u2IsoGrpIdx, u2IdxBase,
        u2IsoIdxForExpend, _userDefIsoIdxU, _userDefIsoIdxL);
  }

  if ((u2RuleType == 1) && (pModExpend)) {  // match LV rule
    m_cacheVal[eStage][stageHead][eMod].val[idxType] = u2IdxBase;
  } else if (pModExpend) {
    m_cacheVal[eStage][stageHead][eMod].val[idxType] = u2Idx =
        u2IdxBase + sQry.eLV_Idx * pModExpend[0] +
        sQry.eCT_Idx * pModExpend[1] + u2IsoIdxForExpend * pModExpend[2] +
        sQry.eRatio_Idx * pModExpend[3];
  } else {
    m_cacheVal[eStage][stageHead][eMod].val[idxType] = 0;
    // IDX_LOGE("[IdxCache::query] pModExpend info missing");
  }

  if (m_pScenarios) {
    IDXCACHE_LOG(bCacheHit, eMod, u2Idx, sQry, result);
    if (m_bDumpLogEnable) {
      char str_dump[500] = "";
      snprintf(str_dump, sizeof(str_dump),
               "[IdxCache::From:%s] [Caller: %s] [Dev:%d-Mod:%s(%d)] (Idx %d) "
               "(%s) (Feature %s, SM %s, P2 %d, FLASH %d, APP %s, FD %d, "
               "ZOOM %d, LV %d, CT %d, ISO %d, ISO_GROUP %d)  (Base_Idx %d)\n",
               bCacheHit ? "IdxCache" : "IdxMgr", caller, m_eSensorDev,
               strEModule[eMod], eMod, u2Idx, (*m_pScenarios)[u2ScnIdx],
               strEIspProfile[sQry.eFeature], strESensorMode[sQry.eSensorMode],
               sQry.eSize, sQry.eFlash, strEApp[sQry.eApp], sQry.eFaceDetection,
               sQry.eZoom_Idx, sQry.eLV_Idx, sQry.eCT_Idx,
               sQry.eISO_Idx[u2IsoGrpIdx], u2IsoGrpIdx, u2IdxBase);

      FILE* pFile = fopen("/sdcard/ATMs.log", "a");
      if (pFile) {
        fwrite(str_dump, strlen(str_dump), 1, pFile);
        fclose(pFile);
      }
    }
  }
  return u2Idx;
}

MUINT16 IdxCache::query(EModule_T eMod,
                        IDXCACHE_STAGE eStage,
                        IDXCACHE_VALTYPE eType,
                        CAM_IDX_QRY_COMB_ISP7& sQry,
                        IDXCACHE_QRYMODE eMode) {
  MUINT16 u2Idx = 0;
  u2Idx = query(eMod, eStage, eType, sQry, __FUNCTION__, eMode);

  return u2Idx;
}

MBOOL IdxCache::isSameKey(IDXCACHE_STAGE eStage) {
  MUINT16 stageHead = m_perStageHead[eStage];
  return m_cacheSameKey[eStage];
}

MUINT16 IdxCache::getCacheValue(EModule_T eMod,
                                IDXCACHE_STAGE eStage,
                                IDXCACHE_VALTYPE eType) const {
  MUINT16 stageHead = m_perStageHead[eStage];
  MUINT8 idxType = s_idxReMapping[eType];

  return m_cacheVal[eStage][stageHead][eMod].val[idxType];
}

MUINT16 IdxCache::getIsoGroupValue(EModule_T eMod,
                                   IDXCACHE_STAGE eStage,
                                   IDXCACHE_VALTYPE eType) const {
  MUINT16 stageHead = m_perStageHead[eStage];
  MUINT8 idxType = s_idxReMapping[eType];

  return m_cacheIsoGroup[eStage][stageHead][eMod].val[idxType];
}

MUINT16 IdxCache::getSceneIdx(IDXCACHE_STAGE eStage) const {
  MUINT16 stageHead = m_perStageHead[eStage];
  return m_scnIdx[eStage][stageHead];
}

MVOID IdxCache::setLogEnable() {
  getPropInt("vendor.debug.idxcache.log", &m_bLogEnable, 0);
}

MVOID IdxCache::setCacheValid(EModule_T eMod,
                              IDXCACHE_STAGE eStage,
                              MBOOL enabled,
                              IDXCACHE_VALTYPE eType) {
  MUINT16 stageHead = m_perStageHead[eStage];
  if (enabled) {
    MUINT8 idxType = s_idxReMapping[eType];
    m_cacheValid[eStage][stageHead][eMod] |= ((MUINT8)0x1 << idxType);
  } else {
    m_cacheValid[eStage][stageHead][eMod] = 0;
  }
}

}  // namespace NSIspTuning
