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
#include <ae_mgr.h>

static strAEMOVE AESenstivityRatioTable[] = {
    // for preview / capture
    {-20, 25, 20},   //   mean below -2 move increase 20 index
    {-15, 33, 15},   //   -1.5
    {-10, 50, 10},   //     -1
    {-9, 55, 9},     //   -0.9
    {-8, 58, 8},     //   -0.8
    {-7, 63, 7},     //   -0.7
    {-6, 67, 6},     //   -0.6
    {-5, 72, 5},     //   -0.5
    {-4, 77, 4},     //   -0.4
    {-3, 82, 3},     //   -0.3
    {-2, 88, 2},     //   -0.2
    {-1, 94, 1},     //   -0.1
    {0, 100, 0},     //      0
    {0, 107, 0},     //      0
    {1, 108, -1},    //    0.1
    {2, 115, -2},    //    0.2
    {3, 123, -3},    //    0.3
    {4, 132, -4},    //    0.4
    {5, 141, -5},    //    0.5
    {6, 152, -6},    //    0.6
    {7, 162, -7},    //    0.7
    {8, 174, -8},    //    0.8
    {9, 186, -9},    //    0.9
    {10, 200, -10},  //    1.0
    {11, 214, -11},  //    1.1
    {12, 230, -12},  //    1.2
    {13, 246, -13},  //    1.3
    {14, 264, -14},  //    1.4
    {15, 283, -15},  //    1.5
    {16, 303, -16},  //    1.6
    {17, 325, -17},  //    1.7
    {18, 348, -18},  //    1.8
    {19, 373, -19},  //    1.9
    {20, 400, -20},  //      2 EV
    {21, 429, -20},  //    2.1 EV
    {22, 459, -20},  //    2.2 EV
    {23, 492, -20},  //    2.3 EV
    {24, 528, -20},  //    2.4 EV
    {25, 566, -25},  //    2.5 EV
    {30, 800, -30},  //      3 EV
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::setSceneMode(MUINT32 u4NewAEScene) {
  AE_CONTROL_SCENE_MODE_T eNewAEScene =
      static_cast<AE_CONTROL_SCENE_MODE_T>(u4NewAEScene);
  LIB3A_AE_SCENE_T eAEScene;

  switch (eNewAEScene) {
    case AE_SCENE_MODE_DISABLED:
      eAEScene = LIB3A_AE_SCENE_OFF;
      break;
    case AE_SCENE_MODE_FACE_PRIORITY:
    case AE_SCENE_MODE_BARCODE:
      eAEScene = LIB3A_AE_SCENE_AUTO;
      break;
    case AE_SCENE_MODE_ACTION:
      eAEScene = LIB3A_AE_SCENE_ACTION;
      break;
    case AE_SCENE_MODE_PORTRAIT:
      eAEScene = LIB3A_AE_SCENE_PORTRAIT;
      break;
    case AE_SCENE_MODE_LANDSCAPE:
      eAEScene = LIB3A_AE_SCENE_LANDSCAPE;
      break;
    case AE_SCENE_MODE_NIGHT:
      eAEScene = LIB3A_AE_SCENE_NIGHT;
      break;
    case AE_SCENE_MODE_NIGHT_PORTRAIT:
      eAEScene = LIB3A_AE_SCENE_NIGHT_PORTRAIT;
      break;
    case AE_SCENE_MODE_THEATRE:
      eAEScene = LIB3A_AE_SCENE_THEATRE;
      break;
    case AE_SCENE_MODE_BEACH:
      eAEScene = LIB3A_AE_SCENE_BEACH;
      break;
    case AE_SCENE_MODE_SNOW:
      eAEScene = LIB3A_AE_SCENE_SNOW;
      break;
    case AE_SCENE_MODE_SUNSET:
      eAEScene = LIB3A_AE_SCENE_SUNSET;
      break;
    case AE_SCENE_MODE_STEADYPHOTO:
      eAEScene = LIB3A_AE_SCENE_STEADYPHOTO;
      break;
    case AE_SCENE_MODE_FIREWORKS:
      eAEScene = LIB3A_AE_SCENE_FIREWORKS;
      break;
    case AE_SCENE_MODE_SPORTS:
      eAEScene = LIB3A_AE_SCENE_SPORTS;
      break;
    case AE_SCENE_MODE_PARTY:
      eAEScene = LIB3A_AE_SCENE_PARTY;
      break;
    case AE_SCENE_MODE_CANDLELIGHT:
      eAEScene = LIB3A_AE_SCENE_CANDLELIGHT;
      break;
    default:
      AE_LOG(AE_LOG_LV_2, "The Scene mode is not correctly:%d\n", eNewAEScene);
      eAEScene = LIB3A_AE_SCENE_AUTO;
      break;
  }

  if (m_eAEScene != eAEScene) {
    AE_LOG(AE_LOG_LV_2, "m_eAEScene:%d->%d\n", m_eAEScene, eAEScene);
    m_eAEScene = eAEScene;
    // firework mode using manual pline, other mode using db-mapping pline
    if (m_eAEScene == LIB3A_AE_SCENE_FIREWORKS)
      m_u4PlineMappingChangeBy |= AE_PLINE_CHANGE_BY_MANUAL;
    else
      m_u4PlineMappingChangeBy |= AE_PLINE_CHANGE_BY_DBKEY |
                                  AE_PLINE_CHANGE_BY_MANUAL;
    m_bRequestMetaChange = MTRUE;
  }

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::setAEISOSpeed(MUINT32 u4NewAEISOSpeed) {
  MUINT32 eAEISOSpeed;

  if (u4NewAEISOSpeed > LIB3A_AE_ISO_SPEED_MAX) {
    AE_LOGE("Unsupport AE ISO Speed:%d\n", u4NewAEISOSpeed);
    return E_AE_UNSUPPORT_MODE;
  }
  switch (u4NewAEISOSpeed) {
    case 0:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_AUTO;
      break;
    case 50:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_50;
      break;
    case 100:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_100;
      break;
    case 150:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_150;
      break;
    case 200:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_200;
      break;
    case 300:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_300;
      break;
    case 400:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_400;
      break;
    case 600:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_600;
      break;
    case 800:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_800;
      break;
    case 1200:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_1200;
      break;
    case 1600:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_1600;
      break;
    case 2400:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_2400;
      break;
    case 3200:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_3200;
      break;
    case 6400:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_6400;
      break;
    case 12800:
      eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_12800;
      break;
    default:
      if (m_bRealISOSpeed == MTRUE) {
        AE_LOG(AE_LOG_LV_3, "The Real ISO speed:%d m_bRealISOSpeed:%d\n",
               u4NewAEISOSpeed, m_bRealISOSpeed);
        eAEISOSpeed = u4NewAEISOSpeed;
      } else {
        AE_LOGW("The iso enum value is incorrectly:%d\n", u4NewAEISOSpeed);
        eAEISOSpeed = (MUINT32)LIB3A_AE_ISO_SPEED_AUTO;
      }
      break;
  }

  if (m_u4AEISOSpeedMode != eAEISOSpeed) {
    AE_LOG(AE_LOG_LV_2, "m_u4AEISOSpeedMode:%d->%d\n",
           m_u4AEISOSpeedMode, eAEISOSpeed);
    m_u4AEISOSpeedMode = eAEISOSpeed;
    if (m_u4AEISOSpeedMode >0)
      m_u4PlineMappingChangeBy |= AE_PLINE_CHANGE_BY_MANUAL;
    else
      m_u4PlineMappingChangeBy |= AE_PLINE_CHANGE_BY_DBKEY |
                                  AE_PLINE_CHANGE_BY_MANUAL;
  }
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::getAEPLineMappingID(LIB3A_AE_SCENE_T a_eAESceneID,
                                   MINT32 i4SensorMode,
                                   eAETableID* pAEPrePLineID,
                                   eAETableID* pAECapPLineID) {
  MUINT32 i;

  AE_LOG(AE_LOG_LV_2,
         "SensorDev:%d SceneId:%d ISO:%d SensorIdx:%d\n",
         m_eSensorDev, a_eAESceneID, m_u4AEISOSpeed, i4SensorMode);

  if (m_pAEPlineTable == NULL || m_pAEMapPlineTable == NULL) {
    AE_LOGE(
        "SensorDev:%d i4SensorMode:%d The pointer is "
        "NULL\n",
        m_eSensorDev, m_eSensorMode);
    return E_AE_NULL_AE_TABLE;
  }
  // AE_LOG(AE_LOG_LV_1, "[getAEPLineMappingID] Allen1\n");
  *pAEPrePLineID = m_pAEMapPlineTable[0].ePLineID[LIB3A_SENSOR_MODE_PRVIEW];
  // AE_LOG(AE_LOG_LV_1, "[getAEPLineMappingID] Allen2\n");
  if (i4SensorMode == LIB3A_SENSOR_MODE_PRVIEW) {
    *pAECapPLineID = m_pAEMapPlineTable[0].ePLineID[LIB3A_SENSOR_MODE_CAPTURE];
  } else {
    *pAECapPLineID = *pAEPrePLineID;
  }

  if ((i4SensorMode > LIB3A_SENSOR_MODE_CAPTURE_ZSD) ||
      (i4SensorMode < LIB3A_SENSOR_MODE_PRVIEW)) {
    AE_LOGE("SensorDev:%d i4SensorMode error:%d\n", m_eSensorDev,
            m_eSensorMode);
    return E_AE_NULL_AE_TABLE;
  }

  for (i = 0; i < MAX_MAPPING_PLINE_TABLE; i++) {
    if (m_pAEMapPlineTable[i].eAEScene == LIB3A_AE_SCENE_UNSUPPORTED) {
      AE_LOG(AE_LOG_LV_2, "No find Mapping PLine ID:%d\n", a_eAESceneID);
      break;
    }

    if (m_pAEMapPlineTable[i].eAEScene == a_eAESceneID) {
      if (i4SensorMode == LIB3A_SENSOR_MODE_CAPTURE) {
        *pAEPrePLineID =
            m_pAEMapPlineTable[i].ePLineID[LIB3A_SENSOR_MODE_CAPTURE_ZSD];
      } else {
        *pAEPrePLineID = m_pAEMapPlineTable[i].ePLineID[i4SensorMode];
      }
      if (i4SensorMode == LIB3A_SENSOR_MODE_PRVIEW) {
        *pAECapPLineID =
            m_pAEMapPlineTable[i].ePLineID[LIB3A_SENSOR_MODE_CAPTURE];
      } else {
        *pAECapPLineID = *pAEPrePLineID;
      }
      AE_LOG(AE_LOG_LV_2, "SceneID:%d Pre:%d CapID:%d\n", a_eAESceneID,
             *pAEPrePLineID, *pAECapPLineID);
      return S_AE_OK;
    }
  }
  return S_AE_OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MRESULT AeMgr::getAETableMaxBV(const AE_PLINETABLE_T* a_aepara,
                               eAETableID id,
                               MINT32* i4MaxBV) {
  MUINT32 i;

  if (a_aepara != NULL) {
    for (i = 0; i < (MUINT32)MAX_PLINE_TABLE; i++) {
      if (a_aepara->AEPlineTable.sPlineTable[i].eID == id) {
        *i4MaxBV = a_aepara->AEPlineTable.sPlineTable[i].i4MaxBV;
        break;
      }
    }
  }
  return S_AE_OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MRESULT AeMgr::searchPlineMaxISOShutter(
                                   const ae_pline_anchor_tbl* pCurrentPline,
                                   MUINT32& u4MaxISO, MUINT64& u8MaxShutter) {
  MUINT32 max_iso = 100;
  MUINT64 max_shutter = 100000;
  // check current pline with frame rate setting
  for (int i = 0; i < pCurrentPline->cnt; i++) {
    if (pCurrentPline->table[i].iso_ratio_max > max_iso)
      max_iso = pCurrentPline->table[i].iso_ratio_max;
    if (pCurrentPline->table[i].exp_max_ns > max_shutter)
      max_shutter = pCurrentPline->table[i].exp_max_ns;
  }
    AE_LOG(AE_LOG_LV_2, "max iso/shutter = %d/%lu \n",
           max_iso, max_shutter);
  u4MaxISO = max_iso;
  u8MaxShutter = max_shutter;
  return S_AE_OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32 AeMgr::getSenstivityDeltaIndex(MUINT32 u4NextSenstivity) {
  MUINT32 u4Ratio = 100;
  MINT32 i4DeltaIndex;
  MUINT32 u4AEtablesize = sizeof(AESenstivityRatioTable) / sizeof(strAEMOVE);
  MUINT32 i;

  if (u4NextSenstivity != 0x00) {
    u4Ratio = 100 * SENSTIVITY_UINT / u4NextSenstivity;
  } else {
    AE_LOGW("The senstivity is zero\n");
  }

  // calculate the different index for different senstivity
  if (sizeof(AESenstivityRatioTable) == 0) {
    AE_LOGE("No AE senstivity ratio table\n");
    return 0;
  }

  i4DeltaIndex = AESenstivityRatioTable[u4AEtablesize - (MUINT32)1].Diff_EV;

  for (i = 0; i < u4AEtablesize; i++) {
    if (u4Ratio <= (MUINT32)AESenstivityRatioTable[i].Ration) {
      i4DeltaIndex = AESenstivityRatioTable[i].Diff_EV;
      break;
    }
  }
  if (i4DeltaIndex != 0) {
    AE_LOG(AE_LOG_LV_2, "%d %d\n", i4DeltaIndex, u4NextSenstivity);
  }
  return i4DeltaIndex;
}

/*******************************************************************************
 *
 ********************************************************************************/
MRESULT AeMgr::switchSensorModeMaxBVSensitivityDiff(
    MINT32 i4newSensorMode,
    MINT32 i4oldSensorMode,
    MINT32& i4SenstivityDeltaIdx,
    MINT32& i4BVDeltaIdx) {
  eAETableID ePreviewPLineTableID = AETABLE_RPEVIEW_AUTO, eCapturePLineTableID;
  MUINT32 u4CurRatio, u4PreRatio;
  MINT32 i4CurMaxBV, i4PreMaxBV;

  // for sensor mode change to adjust the Pline index
  getAEPLineMappingID(m_eAEScene, LIB3A_SENSOR_MODE_PRVIEW,
                      &ePreviewPLineTableID, &eCapturePLineTableID);
  getAETableMaxBV(m_pAEPlineTable, ePreviewPLineTableID, &m_i4PreviewMaxBV);
  getAEPLineMappingID(m_eAEScene, LIB3A_SENSOR_MODE_VIDEO,
                      &ePreviewPLineTableID, &eCapturePLineTableID);
  getAETableMaxBV(m_pAEPlineTable, ePreviewPLineTableID, &m_i4VideoMaxBV);
  getAEPLineMappingID(m_eAEScene, LIB3A_SENSOR_MODE_CAPTURE_ZSD,
                      &ePreviewPLineTableID, &eCapturePLineTableID);
  getAETableMaxBV(m_pAEPlineTable, ePreviewPLineTableID, &m_i4ZSDMaxBV);
  getAEPLineMappingID(m_eAEScene, LIB3A_SENSOR_MODE_VIDEO1,
                      &ePreviewPLineTableID, &eCapturePLineTableID);
  getAETableMaxBV(m_pAEPlineTable, ePreviewPLineTableID, &m_i4Video1MaxBV);
  getAEPLineMappingID(m_eAEScene, LIB3A_SENSOR_MODE_VIDEO2,
                      &ePreviewPLineTableID, &eCapturePLineTableID);
  getAETableMaxBV(m_pAEPlineTable, ePreviewPLineTableID, &m_i4Video2MaxBV);

  switch (i4newSensorMode) {
    case LIB3A_SENSOR_MODE_CAPTURE:
    case LIB3A_SENSOR_MODE_CAPTURE_ZSD:
      u4CurRatio = 1024;
      i4CurMaxBV = m_i4ZSDMaxBV;
      break;
    case LIB3A_SENSOR_MODE_VIDEO:
      u4CurRatio = 1024;
      i4CurMaxBV = m_i4VideoMaxBV;
      break;
    case LIB3A_SENSOR_MODE_VIDEO1:
      u4CurRatio = 1024;
      i4CurMaxBV = m_i4Video1MaxBV;
      break;
    case LIB3A_SENSOR_MODE_VIDEO2:
      u4CurRatio = 1024;
      i4CurMaxBV = m_i4Video2MaxBV;
      break;
    default:
    case LIB3A_SENSOR_MODE_PRVIEW:
      u4CurRatio = 1024;
      i4CurMaxBV = m_i4PreviewMaxBV;
      break;
  }

  switch (i4oldSensorMode) {
    case LIB3A_SENSOR_MODE_CAPTURE:
    case LIB3A_SENSOR_MODE_CAPTURE_ZSD:
      u4PreRatio = 1024;
      i4PreMaxBV = m_i4ZSDMaxBV;
      break;
    case LIB3A_SENSOR_MODE_VIDEO:
      u4PreRatio = 1024;
      i4PreMaxBV = m_i4VideoMaxBV;
      break;
    case LIB3A_SENSOR_MODE_VIDEO1:
      u4PreRatio = 1024;
      i4PreMaxBV = m_i4Video1MaxBV;
      break;
    case LIB3A_SENSOR_MODE_VIDEO2:
      u4PreRatio = 1024;
      i4PreMaxBV = m_i4Video2MaxBV;
      break;
    default:
    case LIB3A_SENSOR_MODE_PRVIEW:
      u4PreRatio = 1024;
      i4PreMaxBV = m_i4PreviewMaxBV;
      break;
  }

  if (u4PreRatio != 0x00) {
    i4SenstivityDeltaIdx =
        getSenstivityDeltaIndex(SENSTIVITY_UINT * u4CurRatio / u4PreRatio);
  } else {
    AE_LOG(AE_LOG_LV_2, "u4PreRatio is zero:%d %d\n", u4PreRatio, u4CurRatio);
    i4SenstivityDeltaIdx = 0;
  }
  i4BVDeltaIdx = i4CurMaxBV - i4PreMaxBV;
  m_i4DeltaSensitivityIdx = i4SenstivityDeltaIdx;
  m_i4DeltaBVIdx = i4BVDeltaIdx;
  return S_AE_OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MRESULT AeMgr::checkAEPline(ae_param_map_key& rAEMapKey,
                            ae_pline_anchor_tbl& rCurrentPlineTable,
                            ae_ext_exp_list_out& rShutterTbl,
                            MBOOL &bFirstLaunchCam,
                            MINT32 &i4EvIndex_x1000) {
  ae_ext_para_nvram_in init_nvram;
  FillInMappingKey(init_nvram, rAEMapKey);
  init_nvram.map_path =
    sqlitemod::getDBPathFromInstall(m_pCustomDBPath);
  init_nvram.param_path =
    sqlitemod::getDBPathFromInstall<db_kIdx_ae>(m_pCustomDBPath);
  AE_ALGO_COMMON_GROUP *ExtInitInGroup = &(m_rAEExtInitGroup.ExtParaInGroup);
  CLEAR_GROUP_INFO(ExtInitInGroup);
  PACK_INFO_IN_GROUP(ExtInitInGroup, init_nvram,
                     ae_ext_para_nvram_in, AE_EXT_PARA_NVRAM_IN);

  ae_ext_para_device_in ext_device;
  ext_device.device_info = &m_rAeHwCfgCurrent;
  ext_device.gain_tbl = &m_rGainTbl;
  PACK_INFO_IN_GROUP(ExtInitInGroup, ext_device,
                     ae_ext_para_device_in, AE_EXT_PARA_DEVICE_IN);

  ae_ext_para_ctrl_in ext_ctrl;
  ext_ctrl.mini_fps = m_i4AEMinFps /10;  // 1-base fps to ext
  PACK_INFO_IN_GROUP(ExtInitInGroup, ext_ctrl,
                     ae_ext_para_ctrl_in, AE_EXT_PARA_CTRL_IN);

  ae_ext_para_common ext_common;
  ext_common.ae_target_mode = m_eAETargetMode;
  PACK_INFO_IN_GROUP(ExtInitInGroup, ext_common,
                     ae_ext_para_common, AE_EXT_PARA_COMMON);

  ae_ext_para_ctrl_out ext_init_ctrl_out = {0};
  ae_ext_para_pline_out ext_init_pline_out = {0};
  AE_ALGO_COMMON_GROUP *ExtInitOutGroup = &(m_rAEExtInitGroup.ExtParaOutGroup);
  CLEAR_GROUP_INFO(ExtInitOutGroup);
  PACK_INFO_IN_GROUP(ExtInitOutGroup, ext_init_ctrl_out,
                     ae_ext_para_ctrl_out, AE_EXT_PARA_CTRL_OUT);
  PACK_INFO_IN_GROUP(ExtInitOutGroup, ext_init_pline_out,
                     ae_ext_para_pline_out, AE_EXT_PARA_PLINE_OUT);

  AE_LOG(AE_LOG_LV_1, "gen pline from algo_ext started\n");
  AAA_TRACE_D("AeMgr_GetInitPline");
  ae_algo_ext((MUINT32)AE_EXT_CTRL_GET_PARA_INFO, m_i4SensorIdx,
              reinterpret_cast<void*>(ExtInitInGroup),
              sizeof(AE_ALGO_COMMON_GROUP),
              reinterpret_cast<void*>(ExtInitOutGroup),
              sizeof(AE_ALGO_COMMON_GROUP));
  AAA_TRACE_END_D;
  AE_LOG(AE_LOG_LV_1, "gen pline from algo_ext ended\n");
  AE_LOG(AE_LOG_LV_3,
         "EV_index:%d pline_exp_ns(min/max):%lu/%lu iso_ratio(min/max):%d/%d\n",
         ext_init_ctrl_out.ev_idx,
         ext_init_pline_out.pline_info.table[0].exp_min_ns,
         ext_init_pline_out.pline_info.table[0].exp_max_ns,
         ext_init_pline_out.pline_info.table[0].iso_ratio_min,
         ext_init_pline_out.pline_info.table[0].iso_ratio_max);
  if (bFirstLaunchCam)
    i4EvIndex_x1000 = ext_init_ctrl_out.ev_idx;
  bFirstLaunchCam = MFALSE;
  memcpy(&rCurrentPlineTable, &(ext_init_pline_out.pline_info),
         sizeof(ae_pline_anchor_tbl));
  /* Get Pline Shutter table */
  /* AE_FLOW_CPU_EXT_INFO_T rExtInput = {0};
  prepareExtExpInputInfo(&(rExtInput.mExtExpInData), &m_rAEExtGroup.ExtInGroup,
                         m_i4EvIndex_x1000, m_i4AEMinFps);

  CLEAR_GROUP_INFO(ExtInitOutGroup);
  PACK_INFO_IN_GROUP(ExtInitOutGroup, rShutterTbl,
    ae_ext_exp_list_out, AE_EXT_EXP_LIST_OUT);

  ae_algo_ext((MUINT32)AE_EXT_CTRL_GET_EXP_SETTING, m_i4SensorIdx,
              reinterpret_cast<void*>(&(m_rAEExtGroup.ExtInGroup)),
              sizeof(AE_ALGO_COMMON_GROUP),
              reinterpret_cast<void*>(ExtInitOutGroup),
              sizeof(AE_ALGO_COMMON_GROUP));
  AE_LOG(AE_LOG_LV_3,
         "ShutterTable(cnt: %d)[0 / 2 / 4 / 6 / 8] = %ld/ %ld/ %ld/ %ld/ %ld\n",
         rShutterTbl.exp_cnt, rShutterTbl.exp_list[0],
         rShutterTbl.exp_list[2], rShutterTbl.exp_list[4],
         rShutterTbl.exp_list[6], rShutterTbl.exp_list[8]); */
  /* **************** */
  return S_AE_OK;
}
/*******************************************************************************
 *
 ********************************************************************************/
MRESULT AeMgr::checkManualPline(MUINT32 u4SensorMode,
                                LIB3A_AE_SCENE_T eAEScene,
                                MUINT32 u4AEISOSpeedMode,
                                MUINT32 u4AEISOSpeed,
                                MUINT64 u8AEShutter,
                                ae_pline_anchor_tbl& rCurrentPlineTable) {
  if (IsManualPlineEnable(eAEScene, u4AEISOSpeedMode, u4AEISOSpeed,
                          u8AEShutter)) {
    ManualPlineParam sMPParam;
    MUINT32 iso_speed = (u4AEISOSpeed > 0) ? u4AEISOSpeed :
                      ((u4AEISOSpeedMode > 0) ? u4AEISOSpeedMode : 0);
    MINT32 gain_ratio = (MINT32)(iso_speed * 100 /
                                m_rAeHwCfgCurrent.iso_base);
    gain_ratio = (gain_ratio > 0) ?
                 ((gain_ratio >= 100) ? gain_ratio : 100) : 0;
    searchPlineMaxISOShutter(&m_rCurrentPlineTable,
                             m_u4MaxISO, m_u8MaxShutter);
    sMPParam = ManualPlineParam(
        (MINT32)m_i4AEMinFps, (MINT32)m_i4AEMaxFps, (MINT32)u4SensorMode,
        (MINT32)eAEScene, gain_ratio, (MINT64)u8AEShutter, m_u4MaxISO,
        m_u8MaxShutter);
    getAEManualPline(sMPParam, rCurrentPlineTable);

    AE_LOG(AE_LOG_LV_1,
         "current pline_exp_ns(min/max):%llu/%llu iso_ratio(min/max):%d/%d\n",
         rCurrentPlineTable.table[0].exp_min_ns,
         rCurrentPlineTable.table[0].exp_max_ns,
         rCurrentPlineTable.table[0].iso_ratio_min,
         rCurrentPlineTable.table[0].iso_ratio_max);
  }
  return S_AE_OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MRESULT AeMgr::prepareCheckPline(MBOOL bUpdateSetting) {
  if (m_u4PlineMappingChangeBy) {
    if (m_u4PlineMappingChangeBy & AE_PLINE_CHANGE_BY_DBKEY)
      checkAEPline(m_rAEMapKey, m_rCurrentPlineTable, m_rShutterTbl,
                   m_bFirstLaunchCam, m_i4EvIndex_x1000);
    if (m_u4PlineMappingChangeBy & AE_PLINE_CHANGE_BY_MANUAL)
      checkManualPline(m_eSensorMode, m_eAEScene, m_u4AEISOSpeedMode,
                     m_u4AEISOSpeed, m_u8AEShutter, m_rCurrentPlineTable);
    m_u4PlineMappingChangeFor = AE_PLINE_CHANGE_FOR_ALGO |
                                AE_PLINE_CHANGE_FOR_PIPE;
    m_isPlineUpdated = MTRUE;
  }
  // reset pline change from db/manual flag
  m_u4PlineMappingChangeBy = 0;
  if (bUpdateSetting) {
    // get expo setting
    m_u4UpdateAEInfoFrom |= UPDATE_AE_INFO_FROM_SEAMLESS;
    getInitSettingCPUAE(&m_rAESettingPreview);
    m_pAESettingCurrent = &m_rAESettingPreview;
    UpdateSensorISPParams(*m_pAESettingCurrent, MTRUE);
  }

  return S_AE_OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MRESULT AeMgr::getAEManualPline(const ManualPlineParam& manualPlineParam,
                                ae_pline_anchor_tbl& CurrentPline) {
    ae_pline_anchor_tbl original_tbl = {0};
    memcpy(&original_tbl, &CurrentPline, sizeof(ae_pline_anchor_tbl));

    memset(&CurrentPline, 0, sizeof(ae_pline_anchor_tbl));
    if (manualPlineParam.SceneMode == LIB3A_AE_SCENE_FIREWORKS) {
       CurrentPline.cnt = 1;
       CurrentPline.table[0].exp_max_ns = 100000000;
       CurrentPline.table[0].exp_min_ns = 100000000;
       CurrentPline.table[0].iso_ratio_max = 4000;
       CurrentPline.table[0].iso_ratio_min = 4000;
    } else if (manualPlineParam.FixISOSpeed> 0) {
       CurrentPline.cnt = 1;
       CurrentPline.table[0].exp_max_ns = manualPlineParam.MaxShutter;
       CurrentPline.table[0].exp_min_ns = MIN_MANUAL_EXP_VALUE;
       CurrentPline.table[0].iso_ratio_max = manualPlineParam.FixISOSpeed*10;
       CurrentPline.table[0].iso_ratio_min = manualPlineParam.FixISOSpeed*10;
    } else if (manualPlineParam.FixShutter> 0) {
       CurrentPline.cnt = 1;
       CurrentPline.table[0].exp_max_ns = manualPlineParam.FixShutter;
       CurrentPline.table[0].exp_min_ns = manualPlineParam.FixShutter;
       CurrentPline.table[0].iso_ratio_max = manualPlineParam.MaxISOSpeed;
       CurrentPline.table[0].iso_ratio_min = MIN_MANUAL_ISO_VALUE;
    } else {
       CurrentPline.cnt = 2;
       CurrentPline.table[0].exp_max_ns = 10000000;
       CurrentPline.table[0].exp_min_ns = 43000;
       CurrentPline.table[0].iso_ratio_max = 1000;
       CurrentPline.table[0].iso_ratio_min = 1000;
       CurrentPline.table[1].exp_max_ns = 10000000;
       CurrentPline.table[1].exp_min_ns = 10000000;
       CurrentPline.table[1].iso_ratio_max = 168000;
       CurrentPline.table[1].iso_ratio_min = 1000;
    }
    return S_AE_OK;
}
