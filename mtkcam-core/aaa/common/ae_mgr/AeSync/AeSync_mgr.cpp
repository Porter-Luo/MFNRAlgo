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
 * LEGAL DISCLAIMER
 *
 * (Header of MediaTek Software/Firmware Release or Documentation)
 *
 * BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND
 *AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 *RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 *"AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 *EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 *MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER
 *DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE SOFTWARE OF
 *ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR SUPPLIED WITH THE
 *MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY
 *WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 *ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION OR TO CONFORM TO
 *A PARTICULAR STANDARD OR OPEN FORUM.
 *
 * BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH
 *THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "aesync_mgr_v4l2"

#include "AeSync_mgr.h"
#include <string>
#include <map>

// Fix multi-cam build error
CAM_ULOG_DECLARE_MODULE_ID(MOD_AE_BASIC);

#define AESYNC_property_get(key, value, default_value) \
  NSCam::Utils::Properties::property_get(key, value, default_value)

#define AESYNC_property_get_int32(key, default_value) \
  NSCam::Utils::Properties::property_get_int32(key, default_value)

// userdebug log level
#define AESYNC_LOG(loglevel, ...)        \
  do {                                   \
    if (m_i4AESyncLogLevel & loglevel) { \
      AESYNC_LOGD(__VA_ARGS__);          \
    }                                    \
  } while (0)

// user logI enable & userdebug level 1
#define AESYNC_LOG_LV1(...)                        \
  do {                                             \
    if (m_i4DgbLogI) {                             \
      AESYNC_LOGI(__VA_ARGS__);                    \
    } else if (m_i4AESyncLogLevel & AE_LOG_LV_1) { \
      AESYNC_LOGD(__VA_ARGS__);                    \
    }                                              \
  } while (0)

#define AESYNC_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define AESYNC_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define AESYNC_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define AESYNC_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define AESYNC_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define AESYNC_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define AESYNC_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)

#define AESYNC_LOGV_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AESYNC_LOGV(__VA_ARGS__);   \
    }                             \
  } while (0)
#define AESYNC_LOGD_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AESYNC_LOGD(__VA_ARGS__);   \
    }                             \
  } while (0)
#define AESYNC_LOGI_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AESYNC_LOGI(__VA_ARGS__);   \
    }                             \
  } while (0)
#define AESYNC_LOGW_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AESYNC_LOGW(__VA_ARGS__);   \
    }                             \
  } while (0)
#define AESYNC_LOGE_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AESYNC_LOGE(__VA_ARGS__);   \
    }                             \
  } while (0)
#define AESYNC_LOGA_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AESYNC_LOGA(__VA_ARGS__);   \
    }                             \
  } while (0)
#define AESYNC_LOGF_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AESYNC_LOGF(__VA_ARGS__);   \
    }                             \
  } while (0)

// using namespace NS3Av3;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
NS3Av3::AESyncMgr& NS3Av3::AESyncMgr::getInstance() {
  static AESyncMgr singleton;
  return singleton;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
NS3Av3::AESyncMgr::AESyncMgr()
    :m_Users(ATOMIC_VAR_INIT(0)),
     m_Lock(),
     m_copyCtrlInfoLock(),
     m_i4AESyncLogLevel(AE_LOG_LV_1),
     m_i4DgbLogI(0),
     m_i4CustomFlow(0) {
  memset(&m_rCtrlInfo, 0, sizeof(AESYNC_CTRL_PARAM_T));
  m_rCtrlInfo.i4MasterSensorIdxForAE = -1;
  memset(&m_rSyncDirInfo, 0, sizeof(AESYNC_UPDATE_SYNC_DIRECTION_T));
  memset(&m_pICustomAeAlgo, 0, sizeof(ICustomAeSyncAlgo));
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
NS3Av3::AESyncMgr::~AESyncMgr() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void NS3Av3::AESyncMgr::pack_ae_sync_unit(ae_sync_unit* unit,
                                          int32_t cam_id,
                                          uint32_t header,
                                          uint32_t size,
                                          void* ptr,
                                          uint32_t& cnt,
                                          uint32_t max_cnt,
                                          const std::string& unit_type) {
  if (cnt < max_cnt) {
    ae_sync_unit* cur_unit = (unit + cnt);
    cur_unit->cam_id = cam_id;
    cur_unit->header = header;
    cur_unit->size = size;
    cur_unit->ptr = ptr;
    cnt++;
    AESYNC_LOG(AE_LOG_LV_3,
               "cam_id:%2d %s header:%d size:%d cnt/max_cnt:%d/%d\n", cam_id,
               unit_type.c_str(), header, size, cnt, max_cnt);
  } else {
    AESYNC_LOGE(
        "fail group full, "
        "cam_id:%2d %s header:%d size:%d cnt/max_cnt:%d/%d\n",
        cam_id, unit_type.c_str(), header, size, cnt, max_cnt);
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t NS3Av3::AESyncMgr::init(int32_t i4SensorIdx) {
  AESYNC_LOGD("sensorIdx:%d, E. m_Users:%d\n",
    i4SensorIdx, std::atomic_load((&m_Users)));

  std::lock_guard<std::mutex> lock((m_Lock));
  /* AE algo type decision */
  m_i4CustomFlow = AESYNC_property_get_int32("vendor.debug.ae.custom.flow", 0);

  if (m_Users > 0) {
    AESYNC_LOGD("%d has created, aesync init already done\n",
                std::atomic_load((&m_Users)));
    MINT32 i4BeforeUserCount = std::atomic_fetch_add((&m_Users), 1);
    AESYNC_LOGD("BeforeUserCount %d, %d has created\n", i4BeforeUserCount,
                std::atomic_load((&m_Users)));
  } else {
    std::atomic_fetch_add((&m_Users), 1);
    uint32_t platform = AE_ALGO_PLATFORM_7_0;
    ae_sync_unit unit_platform;
    uint32_t cnt = 0;
    pack_ae_sync_unit(&unit_platform, -1, 0, sizeof(platform), &platform, cnt,
                      1, "ver");
    if (m_i4CustomFlow) {
      m_pICustomAeAlgo.CUS_AE_Sync_Algo_Ctrl(AE_SYNC_CTRL_SET_PLATFORM,
        &unit_platform, sizeof(unit_platform), NULL, 0);
      m_pICustomAeAlgo.CUS_AE_Sync_Algo_Init(NULL, 0);
    } else {
      /* MTK ae sync algo interface */
      ae_sync_ctrl(AE_SYNC_CTRL_SET_PLATFORM, &unit_platform,
                 sizeof(unit_platform), NULL, 0);
      ae_sync_init(NULL, 0);
    }
    m_mCamInfo.clear();
    memset(&m_rCtrlInfo, 0, sizeof(AESYNC_CTRL_PARAM_T));
    AESYNC_LOGD("%d created, aesync init done\n", std::atomic_load((&m_Users)));
  }

  char value[PROPERTY_VALUE_MAX] = {'\0'};
  AESYNC_property_get("vendor.debug.ae_mgr.log.level", value, "1");
  switch (atoi(value)) {
    case 0:
      m_i4AESyncLogLevel = AE_LOG_LV_0;
      break;
    case 1:
      m_i4AESyncLogLevel = AE_LOG_LV_1;
      break;
    case 2:
      m_i4AESyncLogLevel = AE_LOG_LV_2 | AE_LOG_LV_1;
      break;
    case 3:
    default:
      m_i4AESyncLogLevel = AE_LOG_LV_3 | AE_LOG_LV_2 | AE_LOG_LV_1;
      break;
  }
  if (AESYNC_property_get_int32("vendor.debug.aesync_mgr.log.enable", 0)) {
    m_i4AESyncLogLevel = AE_LOG_LV_3 | AE_LOG_LV_2 | AE_LOG_LV_1;
  }

  m_i4DgbLogI = AESYNC_property_get_int32("vendor.debug.ae_logi.enable", 0);

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t NS3Av3::AESyncMgr::uninit() {
  AESYNC_LOGD("E. m_Users:%d\n", std::atomic_load((&m_Users)));

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_Users > 1) {
    AESYNC_LOGD("%d still existed, aesync uninit not done\n",
                std::atomic_load((&m_Users)));
    MINT32 i4BeforeUserCount = std::atomic_fetch_sub((&m_Users), 1);
    AESYNC_LOGD("BeforeUserCount %d, Still %d users\n", i4BeforeUserCount,
                std::atomic_load((&m_Users)));
  } else if (m_Users == 1) {
    std::atomic_fetch_sub((&m_Users), 1);
    if (m_i4CustomFlow) {
      m_pICustomAeAlgo.CUS_AE_Sync_Algo_Reset();
    } else {
      /* MTK ae sync algo interface */
      ae_sync_reset();
    }
    m_mCamInfo.clear();
    memset(&m_rCtrlInfo, 0, sizeof(AESYNC_CTRL_PARAM_T));
    AESYNC_LOGD("aesync uninit done\n");
  } else {
    AESYNC_LOGD("aesync uninit already done\n");
  }
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
uint32_t NS3Av3::AESyncMgr::get_cam_num(int32_t i4Sync2AMode,
  std::map<int32_t, AESYNC_CAM_PARAM_T> camInfo) {
  uint32_t cam_num = 0;
  if (i4Sync2AMode == mtk::hal3a::kSYNC2A_MODE_ALIGN) {
    // align mode, only one slave sync one master
    cam_num = 2;
  } else if (i4Sync2AMode == mtk::hal3a::kSYNC2A_MODE_SYNC) {
    // sync mode, count the number of sync mode cam (include master)
    for (std::map<int32_t, AESYNC_CAM_PARAM_T>::iterator it =
             camInfo.begin();
         it != camInfo.end(); ++it) {
      if (it->second.i4Sync2AMode == mtk::hal3a::kSYNC2A_MODE_SYNC &&
          it->second.bIsWorking) {
        cam_num++;
      }
    }
  } else {
    AESYNC_LOGE("wrong i4Sync2AMode:%d\n", i4Sync2AMode);
  }
  return cam_num;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
const char* NS3Av3::AESyncMgr::get_Sync2AMode(int32_t mode) {
  switch (mode) {
    case SYNC2A_MODE_OFF:
      return "OFF";
    case SYNC2A_MODE_SYNC:
      return "SYNC";
    case SYNC2A_MODE_ALIGN:
      return "ALIGN";
    default:
      return "NONE";
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void NS3Av3::AESyncMgr::printExpTableLog(int32_t i4SensorIdx,
                                         ae_exp_setting_tbl* ae_exp_table,
                                         ae_calc_setting_tbl* ae_calc_table) {
  if (ae_exp_table != NULL && ae_calc_table != NULL) {
    char logString[1024] = {"\0"};
    char tmpString[128] = {"\0"};
    if (snprintf(
            tmpString, sizeof(tmpString),
            "cam_id:%d cnt:%d/%d full_ratio:%d "
            "[ExpEnum][mode/ev/exp_ns/exp_line/afe/isp/iso/iso_base/iris] ",
            i4SensorIdx, ae_exp_table->cnt, ae_calc_table->cnt,
            ae_calc_table->full_ratio) < 0) {
      AESYNC_LOGE("snprintf error\n");
    }
    strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);

    // first always print NE for debug
    memset(tmpString, 0, sizeof(char) * 128);
    if (snprintf(tmpString, sizeof(tmpString),
                 "[%d][%d/%d/%lld/%d/%d/%d/%d/%d/%d] ", AE_EXP_MODE_NE,
                 ae_exp_table->table[AE_EXP_MODE_NE].mode,
                 ae_exp_table->table[AE_EXP_MODE_NE].ev,
                 ae_exp_table->table[AE_EXP_MODE_NE].exposure_ns,
                 ae_exp_table->table[AE_EXP_MODE_NE].exposure_line,
                 ae_exp_table->table[AE_EXP_MODE_NE].afe_gain,
                 ae_exp_table->table[AE_EXP_MODE_NE].isp_gain,
                 ae_exp_table->table[AE_EXP_MODE_NE].iso,
                 ae_exp_table->table[AE_EXP_MODE_NE].iso_base,
                 ae_exp_table->table[AE_EXP_MODE_NE].iris) < 0) {
      AESYNC_LOGE("snprintf error\n");
    }
    strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);

    for (int i = AE_EXP_MODE_VVLE; i < AE_EXP_MODE_MAX; i++) {
      if (ae_exp_table->table[i].mode <= 0 || i == AE_EXP_MODE_NE)
        continue;
      memset(tmpString, 0, sizeof(char) * 128);
      if (snprintf(tmpString, sizeof(tmpString),
                   "[%d][%d/%d/%lld/%d/%d/%d/%d/%d/%d] ", i,
                   ae_exp_table->table[i].mode, ae_exp_table->table[i].ev,
                   ae_exp_table->table[i].exposure_ns,
                   ae_exp_table->table[i].exposure_line,
                   ae_exp_table->table[i].afe_gain,
                   ae_exp_table->table[i].isp_gain, ae_exp_table->table[i].iso,
                   ae_exp_table->table[i].iso_base,
                   ae_exp_table->table[i].iris) < 0) {
        AESYNC_LOGE("snprintf error\n");
      }
      strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);
    }

    if (snprintf(tmpString, sizeof(tmpString), "[ExpEnum][mode/ratio] ") < 0) {
      AESYNC_LOGE("snprintf error\n");
    }
    strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);

    for (int i = AE_EXP_MODE_VVLE; i < AE_EXP_MODE_MAX; i++) {
      if (ae_calc_table->table[i].mode <= 0)
        continue;
      memset(tmpString, 0, sizeof(char) * 128);
      if (snprintf(tmpString, sizeof(tmpString), "[%d][%d/%d] ", i,
                   ae_calc_table->table[i].mode,
                   ae_calc_table->table[i].ratio) < 0) {
        AESYNC_LOGE("snprintf error\n");
      }
      strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);
    }

    AESYNC_LOG(AE_LOG_LV_2, "%s\n", logString);
  } else {
    AESYNC_LOGE("ae_exp_table or ae_calc_table is NULL\n");
    return;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void NS3Av3::AESyncMgr::update_sync_direction(
  int32_t i4SensorIdx, int32_t *masterIdx,
  std::map<int32_t, AESYNC_CAM_PARAM_T> camInfo) {
  if (m_rSyncDirInfo.i4LastSyncTiming % 2 ==
      camInfo[i4SensorIdx].i4SyncTiming % 2)
    return;
  else
    m_rSyncDirInfo.i4LastSyncTiming = camInfo[i4SensorIdx].i4SyncTiming;

  /*
    OFFLINE SYNC step:
    record the master's idx, zoom_ratio and ev_idx
  */
  if (camInfo[i4SensorIdx].i4SyncTiming % 2 != 0) {
    // to get ev_idx
    AESYNC_CAM_PARAM_T* cur_cam_param = &(camInfo[*masterIdx]);
    // to get zoom_ratio
    IAeMgr::getInstance().sendAECtrl(
        m_rCtrlInfo.i4MasterSensorIdx, EAECtrl_GetDualCamAEParams,
        reinterpret_cast<MINTPTR>(&(cur_cam_param->rAEParam)), NULL, NULL,
        NULL);
    m_rSyncDirInfo.i4MasterIdx = *masterIdx;
    m_rSyncDirInfo.i4LastZoomRatio =
      cur_cam_param->rAEParam.zoom_ratio;
    m_rSyncDirInfo.i4LastEVIdx =
      cur_cam_param->rAEParam.main_ctrl_info.ev_idx;
    m_rSyncDirInfo.bReadyToCheck = MTRUE;
    AESYNC_LOG(AE_LOG_LV_1,
      "[OFFLINE SYNC] idx:%d zoom_ratio/ev_idx:%d/%d\n",
      m_rSyncDirInfo.i4MasterIdx,
      m_rSyncDirInfo.i4LastZoomRatio, m_rSyncDirInfo.i4LastEVIdx);
    return;
  }

  /*
  ONLINE SYNC step:
  if 1. it is SYNC MODE in OFFLINE SYNC phase
     2. current master idx is not the recorded cam idx
     3. the recorded cam still in the camera list
        (i.e. the recorded cam was master in OFFLINE SYNC but is slave now)
  then get the current zoom_ratio and ev_idx of the recored cam idx
  and compare them with the recorded data to decide if sync direction
  is needed to change
  */
  if (camInfo[i4SensorIdx].i4SyncTiming % 2 == 0) {
    if (camInfo[i4SensorIdx].i4Sync2AMode != SYNC2A_MODE_ALIGN &&
        m_rSyncDirInfo.i4MasterIdx != *masterIdx &&
        camInfo.find(m_rSyncDirInfo.i4MasterIdx) != camInfo.end() &&
        m_rSyncDirInfo.bReadyToCheck) {
      // to get ev_idx
      AESYNC_CAM_PARAM_T* cur_cam_param =
        &(camInfo[m_rSyncDirInfo.i4MasterIdx]);
      // to get zoom_ratio
      IAeMgr::getInstance().sendAECtrl(
        m_rSyncDirInfo.i4MasterIdx, EAECtrl_GetDualCamAEParams,
        reinterpret_cast<MINTPTR>(&(cur_cam_param->rAEParam)), NULL, NULL,
        NULL);
      AESYNC_LOG(AE_LOG_LV_1,
        "[ONLINE SYNC] idx:%d last zoom_ratio/ev_idx:%d/%d, "
        "new zoom_ratio/ev_idx:%d/%d\n",
        m_rSyncDirInfo.i4MasterIdx, m_rSyncDirInfo.i4LastZoomRatio,
        m_rSyncDirInfo.i4LastEVIdx,
        cur_cam_param->rAEParam.zoom_ratio,
        cur_cam_param->rAEParam.main_ctrl_info.ev_idx);
      // check if sync direction should be changed
      if (m_rSyncDirInfo.i4LastZoomRatio <
        cur_cam_param->rAEParam.zoom_ratio &&
        abs(cur_cam_param->rAEParam.main_ctrl_info.ev_idx -
            m_rSyncDirInfo.i4LastEVIdx) > 10) {
        AESYNC_LOG(AE_LOG_LV_1, "[ONLINE SYNC] SYNC DIR. CHANGED: %d -> %d\n",
                 *masterIdx, m_rSyncDirInfo.i4MasterIdx);
        *masterIdx = m_rSyncDirInfo.i4MasterIdx;
      } else {
        AESYNC_LOG(AE_LOG_LV_1, "[ONLINE SYNC] cancelled");
      }
    }
    m_rSyncDirInfo.bReadyToCheck = MFALSE;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t NS3Av3::AESyncMgr::main(int32_t i4SensorIdx) {
  AESYNC_CTRL_PARAM_T localCtrlInfo = {0};
  std::map<int32_t, AESYNC_CAM_PARAM_T> localCamInfo;
  // copy ctrl_info to local parameter to prevent modified by ctrl()
  {
    std::lock_guard<std::mutex> lock(m_copyCtrlInfoLock);
    AE_memcpy(&localCtrlInfo, &m_rCtrlInfo, sizeof(AESYNC_CTRL_PARAM_T));
    localCamInfo = m_mCamInfo;
  }
  // check if masterCam calls sync mgr
  if (localCamInfo[i4SensorIdx].i4Sync2AMode ==
      mtk::hal3a::kSYNC2A_MODE_ALIGN &&
      i4SensorIdx == localCtrlInfo.i4MasterSensorIdx) {
    AESYNC_LOGW("master can not call sync mgr in align mode, return. "
                "Idx:%d/%d/%d\n", i4SensorIdx,
               localCtrlInfo.i4MasterSensorIdx,
               localCtrlInfo.i4MasterSensorIdxForAE);
    return S_AE_OK;
  }
  // check if AE sync is in fact asked to not executed
  MBOOL bIsMasterCam = (i4SensorIdx == localCtrlInfo.i4MasterSensorIdx);
  if (localCtrlInfo.bNoSync == MTRUE) {
    if (localCamInfo[i4SensorIdx].i4SyncTiming % 2 != 0) {
      IAeMgr::getInstance().updateDualCamAESetting(
        i4SensorIdx, bIsMasterCam,
        DUALCAM_AE_SETTING_UPDATE_TYPE::OFFLINE_SYNC);
    } else {
      IAeMgr::getInstance().updateDualCamAESetting(
        i4SensorIdx, bIsMasterCam,
        DUALCAM_AE_SETTING_UPDATE_TYPE::AE_SYNC_BUT_NO_SYNC);
    }
    localCamInfo[i4SensorIdx].bIsWorking = MFALSE;
    AESYNC_LOGW("unsupport AESync :: underperformance. i4SensorIdx:%d\n",
        i4SensorIdx);
    return S_AE_OK;
  }
  // log buffer
  char mainlogString[1024] = {"\0"};
  char datalogString[256] = {"\0"};
  char fovlogString[512] = {"\0"};
  char tmpString[128] = {"\0"};

  uint32_t cam_num = get_cam_num(localCamInfo[i4SensorIdx].i4Sync2AMode,
    localCamInfo);

  // +++ perframe unit & group
  uint32_t pf_data_cnt = 0;
  // N * 1 + 1 (cam num * pf_data_num + common_info)
  uint32_t pf_data_max_cnt = cam_num * (AE_SYNC_PER_FRAME_ITEM_MAX - 1) + 1;
  ae_sync_unit* pf_data_unit = new ae_sync_unit[pf_data_max_cnt]();
  ae_sync_group pf_data_group = {0};
  pf_data_group.group = &pf_data_unit[0];
  // ---

  // +++ runtime unit & group
  uint32_t rt_data_cnt = 0;
  // N * 4 + 1 (cam num * rt_data_num + common_info)
  uint32_t rt_data_max_cnt = cam_num * (AE_SYNC_RUN_TIME_ITEM_MAX - 2) + 1;
  ae_sync_unit* rt_data_unit = new ae_sync_unit[rt_data_max_cnt]();
  ae_sync_group rt_data_group = {0};
  rt_data_group.group = &rt_data_unit[0];
  // ---

  // +++ main unit & group
  uint32_t main_in_data_cnt = 0;
  // N * 2 + 1 (cam num * main_in_data_num + common info)
  uint32_t main_in_data_max_cnt = cam_num * 2 + 1;
  ae_sync_unit* main_in_data_unit = new ae_sync_unit[main_in_data_max_cnt]();
  ae_sync_group main_in_data_group = {0};
  main_in_data_group.group = &main_in_data_unit[0];

  uint32_t main_out_data_cnt = 0;
  // N * 2 (cam num * main_out_data_num)
  uint32_t main_out_data_max_cnt = cam_num * 2;
  ae_sync_unit* main_out_data_unit = new ae_sync_unit[main_out_data_max_cnt]();
  ae_sync_group main_out_data_group = {0};
  main_out_data_group.group = &main_out_data_unit[0];
  // ---

  update_sync_direction(i4SensorIdx, &localCtrlInfo.i4MasterSensorIdx,
    localCamInfo);

  memset(tmpString, 0, sizeof(char) * 128);
  if (snprintf(tmpString, sizeof(tmpString),
               "masteridx:%d cam_num:%d mode:%s "
               "prepare_data_cnt(pf/rt/main_in/main_out):%d/%d/%d/%d ",
               localCtrlInfo.i4MasterSensorIdx,
               cam_num, get_Sync2AMode(localCamInfo[i4SensorIdx].i4Sync2AMode),
               pf_data_max_cnt, rt_data_max_cnt, main_in_data_max_cnt,
               main_out_data_max_cnt) < 0) {
    AESYNC_LOGE("snprintf error\n");
  }
  strncat(mainlogString, tmpString, 1024 - strlen(mainlogString) - 1);

  // +++ perframe common
  ae_sync_pf_common pf_common_info = {0};
  pf_common_info.app_type = localCtrlInfo.AppType;
  pack_ae_sync_unit(pf_data_unit, -1, AE_SYNC_PER_FRAME_COMMON,
                    sizeof(ae_sync_pf_common), &pf_common_info, pf_data_cnt,
                    pf_data_max_cnt, "pf");
  // ---

  // +++ main common
  ae_sync_main_in_common main_common_info = {0};
  main_common_info.master_id = localCtrlInfo.i4MasterSensorIdx;
  main_common_info.cam_num = cam_num;
  pack_ae_sync_unit(main_in_data_unit, -1, AE_SYNC_MAIN_IN_COMMON,
                    sizeof(ae_sync_main_in_common), &main_common_info,
                    main_in_data_cnt, main_in_data_max_cnt, "mi");
  // ---

  if (snprintf(datalogString, sizeof(datalogString),
               "[iter][Idx/Mag/AETargetMode/is_with_aao/bIsFrameSync/"
               "exp_align_mode/bIsSubSample/timing/bIsLowFps/"
               "sync_mode] ") < 0) {
    AESYNC_LOGE("snprintf error\n");
  }

  if (snprintf(fovlogString, sizeof(fovlogString),
               "fov_align [iter][(M/S)(idx/mag/left/right/bottom/top/width/"
               "height)/is_change]:") < 0) {
    AESYNC_LOGE("snprintf error\n");
  }

  // +++ pick camera in map to sync by sync or align mode
  uint32_t u4ActiveCam = 0;
  bool bIsScenario60fps = false;
  ae_pipe_main_out_info_v2* pMasterPipeOut = nullptr;
  for (std::map<int32_t,
       AESYNC_CAM_PARAM_T>::iterator it = localCamInfo.begin();
       it != localCamInfo.end(); ++it) {
    int32_t cur_sensor_idx = it->first;
    AESYNC_CAM_PARAM_T* cur_cam_param = &(it->second);
    ae_sync_pf_ctrl* cur_pf_ctrl_info = &(cur_cam_param->rAEParam.pf_ctrl_info);
    ae_sync_rt_config* cur_rt_config_info =
        &(cur_cam_param->rAEParam.rt_config_info);
    ae_sync_rt_fov_align* cur_rt_fov_align_info =
        &(cur_cam_param->rAEParam.rt_fov_align_info);
    ae_sync_rt_fov_stat* cur_rt_fov_stat_info =
        &(cur_cam_param->rAEParam.rt_fov_stat_info);
    ae_algo_main_out_exp* cur_main_out_info =
        &(cur_cam_param->rAEParam.ae_algo_out_exp);
    ae_sync_main_ctrl* cur_main_ctrl_info =
        &(cur_cam_param->rAEParam.main_ctrl_info);

    if (!cur_cam_param->bIsWorking &&
      cur_sensor_idx != localCtrlInfo.i4MasterSensorIdx) {
      // not working, pass (except master)
      // int32_t original_size = localCamInfo.size();
      // localCamInfo.erase(cur_sensor_idx);
      // AESYNC_LOGD("i4SensorIdx:%d bIsWorking:%d MapSize:%d->%d\n",
      //             cur_sensor_idx, cur_cam_param->bIsWorking, original_size,
      //             localCamInfo.size());
      continue;
    }

    /*
    pick camera
    1. master
    2. sync mode, get all sync mode camera
    3. align mode, get exact this idx camera
    */
    if (cur_sensor_idx == localCtrlInfo.i4MasterSensorIdx ||
        (localCamInfo[i4SensorIdx].i4Sync2AMode ==
             mtk::hal3a::kSYNC2A_MODE_SYNC &&
         cur_cam_param->i4Sync2AMode == mtk::hal3a::kSYNC2A_MODE_SYNC) ||
        (localCamInfo[i4SensorIdx].i4Sync2AMode ==
             mtk::hal3a::kSYNC2A_MODE_ALIGN &&
         cur_sensor_idx == i4SensorIdx)) {
      if (u4ActiveCam  < cam_num) {
        IAeMgr::getInstance().sendAECtrl(
            cur_sensor_idx, EAECtrl_GetDualCamAEParams,
            reinterpret_cast<MINTPTR>(&(cur_cam_param->rAEParam)), NULL, NULL,
            NULL);

        // +++ perframe each cam
        cur_pf_ctrl_info->exp_align_mode = 0;
        cur_pf_ctrl_info->sync_mode = AESYNC_MODE_UNKNOWN;
        if (cur_sensor_idx != localCtrlInfo.i4MasterSensorIdx) {
          // slave cam & SkipSync & online sync
          // Master to slave do not do sync setting
          if (cur_cam_param->rAEParam.bIsSkipSync &&
            cur_cam_param->i4SyncTiming % 2 == 0) {
            if (cur_cam_param->i4Sync2AMode == mtk::hal3a::kSYNC2A_MODE_ALIGN) {
              delete[] pf_data_unit;
              delete[] rt_data_unit;
              delete[] main_in_data_unit;
              delete[] main_out_data_unit;
              cur_cam_param->bIsWorking = false;
              AESYNC_LOG_LV1("skip sync in ALIGN mode, return. Idx:%d\n",
                cur_sensor_idx);
              return S_AE_OK;
            }
            if (cur_cam_param->i4Sync2AMode == mtk::hal3a::kSYNC2A_MODE_SYNC) {
              AESYNC_LOG_LV1("skip sync in SYNC mode. Idx:%d\n",
                cur_sensor_idx);
              continue;
            }
          }
          // ++++ set sync mode by sync timing
          if (cur_cam_param->i4SyncTiming % 2 == 0) {
            // 1. case of online sync
            // 1-1. case of 60fps mode
            if (cur_cam_param->bIsSubsampleMode &&
                (cur_cam_param->i4SyncTiming ==
                  (mtk::hal3a::kSYNC3A_SCENARIO_ONLINE_SYNC|
                  mtk::hal3a::kSYNC3A_SCENARIO_SUBSAMPLE_SYNC_INFO))) {
                AESYNC_LOGD("AESync timing = 60FPS. "
                            "Idx:%d\n", cur_sensor_idx);
                bIsScenario60fps = true;
            }
            cur_pf_ctrl_info->sync_mode = AESYNC_MODE_ONLINE;
          } else if (cur_cam_param->i4SyncTiming > 0) {
            // 2. case of offline sync
            cur_pf_ctrl_info->is_with_aao = false;
            if (cur_cam_param->i4SyncTiming ==
                (mtk::hal3a::kSYNC3A_SCENARIO_OFFLINE_SYNC|
                 mtk::hal3a::kSYNC3A_SCENARIO_LOW_TO_HIGH_FPS)) {
              cur_pf_ctrl_info->sync_mode = AESYNC_MODE_KEEP;
            } else {
              cur_pf_ctrl_info->sync_mode = AESYNC_MODE_OFFLINE;
            }
          } else {
            AESYNC_LOGW("unsupport AESync timing:%d "
                        "set as ONLNIE SYNC\n", cur_cam_param->i4SyncTiming);
            cur_pf_ctrl_info->sync_mode = AESYNC_MODE_ONLINE;
          }
        }
        pack_ae_sync_unit(pf_data_unit, cur_sensor_idx, AE_SYNC_PER_FRAME_CTRL,
                          sizeof(ae_sync_pf_ctrl), cur_pf_ctrl_info,
                          pf_data_cnt, pf_data_max_cnt, "pf");
        // ----
        // ---

        // +++ runtime each cam
        pack_ae_sync_unit(rt_data_unit, cur_sensor_idx, AE_SYNC_RUN_TIME_CONFIG,
                          sizeof(ae_sync_rt_config), cur_rt_config_info,
                          rt_data_cnt, rt_data_max_cnt, "rt");
        pack_ae_sync_unit(rt_data_unit, cur_sensor_idx, AE_SYNC_RUN_TIME_DEVICE,
                          sizeof(ae_algo_rt_device),
                          &cur_cam_param->rAEParam.rt_device_info, rt_data_cnt,
                          rt_data_max_cnt, "rt");
        pack_ae_sync_unit(rt_data_unit, cur_sensor_idx, AE_SYNC_RUN_TIME_NVRAM,
                          sizeof(ae_algo_rt_nvram),
                          &cur_cam_param->rAEParam.rt_nvram_info, rt_data_cnt,
                          rt_data_max_cnt, "rt");
        pack_ae_sync_unit(rt_data_unit, cur_sensor_idx,
                          AE_SYNC_RUN_TIME_STAGGER, sizeof(ae_algo_rt_stagger),
                          &cur_cam_param->rAEParam.rt_stagger_info, rt_data_cnt,
                          rt_data_max_cnt, "rt");
        if (cur_cam_param->rAEParam.bIsPlineUpdated) {
          pack_ae_sync_unit(rt_data_unit, cur_sensor_idx,
                          AE_SYNC_RUN_TIME_PLINE, sizeof(ae_algo_rt_pline),
                          &cur_cam_param->rAEParam.rt_pline_info, rt_data_cnt,
                          rt_data_max_cnt, "rt");
        }
        memset(cur_rt_fov_stat_info, 0, sizeof(ae_sync_rt_fov_stat));
        if (cur_sensor_idx != localCtrlInfo.i4MasterSensorIdx &&
          cur_rt_fov_align_info->is_change) {
          pack_ae_sync_unit(rt_data_unit, cur_sensor_idx,
                          AE_SYNC_RUN_TIME_FOV_ALIGN,
                          sizeof(ae_sync_rt_fov_align),
                          cur_rt_fov_align_info, rt_data_cnt,
                          rt_data_max_cnt, "rt");
          cur_rt_fov_stat_info->master_stat.sensor_index =
            cur_rt_fov_align_info->master_fov.sensor_index;
          IAeMgr::getInstance().sendAECtrl(
            localCtrlInfo.i4MasterSensorIdx, EAECtrl_GetSttStat,
            reinterpret_cast<MINTPTR>(&(cur_rt_fov_stat_info->master_stat)),
            NULL, cur_sensor_idx, NULL);
          cur_rt_fov_stat_info->slave_stat.sensor_index =
            cur_rt_fov_align_info->slave_fov.sensor_index;
          IAeMgr::getInstance().sendAECtrl(
            cur_sensor_idx, EAECtrl_GetSttStat,
            reinterpret_cast<MINTPTR>(&(cur_rt_fov_stat_info->slave_stat)),
            NULL, cur_sensor_idx, NULL);
          pack_ae_sync_unit(rt_data_unit, cur_sensor_idx,
                          AE_SYNC_RUN_TIME_FOV_STAT,
                          sizeof(ae_sync_rt_fov_stat),
                          cur_rt_fov_stat_info, rt_data_cnt,
                          rt_data_max_cnt, "rt");
        }
        // ---

        // +++ main each cam
        pack_ae_sync_unit(main_in_data_unit, cur_sensor_idx,
                          AE_SYNC_MAIN_IN_EXP, sizeof(ae_algo_main_out_exp),
                          cur_main_out_info, main_in_data_cnt,
                          main_in_data_max_cnt, "mi");
        pack_ae_sync_unit(main_in_data_unit, cur_sensor_idx,
                          AE_SYNC_MAIN_IN_CTRL, sizeof(ae_sync_main_ctrl),
                          cur_main_ctrl_info, main_in_data_cnt,
                          main_in_data_max_cnt, "mi");
        pack_ae_sync_unit(main_out_data_unit, cur_sensor_idx,
                          AE_SYNC_MAIN_OUT_EXP, sizeof(ae_algo_main_out_exp),
                          cur_main_out_info, main_out_data_cnt,
                          main_out_data_max_cnt, "mo");
        pack_ae_sync_unit(main_out_data_unit, cur_sensor_idx,
                          AE_SYNC_MAIN_OUT_CTRL, sizeof(ae_sync_main_ctrl),
                          cur_main_ctrl_info, main_out_data_cnt,
                          main_out_data_max_cnt, "mo");
        // ---
        printExpTableLog(cur_sensor_idx, &cur_main_out_info->output_setting,
                         &cur_main_out_info->output_calc);

        memset(tmpString, 0, sizeof(char) * 128);
        if (snprintf(tmpString, sizeof(tmpString),
                     "[%d][%d/%d/%d/%d/%d/%d/%d/%d/%d/%d] ",
                     u4ActiveCam,
                     cur_sensor_idx, cur_cam_param->rAEParam.cur_magic_num,
                     cur_pf_ctrl_info->target_mode,
                     cur_pf_ctrl_info->is_with_aao,
                     cur_pf_ctrl_info->is_exp_align,
                     cur_pf_ctrl_info->exp_align_mode,
                     cur_cam_param->bIsSubsampleMode,
                     cur_cam_param->i4SyncTiming,
                     cur_cam_param->bIsLowFps,
                     cur_pf_ctrl_info->sync_mode) < 0) {
          AESYNC_LOGE("snprintf error\n");
        }
        strncat(datalogString, tmpString, 256 - strlen(datalogString) - 1);

        memset(tmpString, 0, sizeof(char) * 128);
        ae_sync_fov_win *cur_master_info = &(cur_rt_fov_align_info->master_fov);
        ae_sync_fov_win *cur_slave_info = &(cur_rt_fov_align_info->slave_fov);
        if (snprintf(tmpString, sizeof(tmpString), "[%d][(%d/%d/%d/%d/%d/%d/"
                    "%d/%d)(%d/%d/%d/%d/%d/%d/%d/%d)(%d)]"
                    , u4ActiveCam, cur_master_info->sensor_index,
                    cur_master_info->mag_num, cur_master_info->left,
                    cur_master_info->right, cur_master_info->bottom,
                    cur_master_info->top, cur_master_info->full_width,
                    cur_master_info->full_height,
                    cur_slave_info->sensor_index,
                    cur_slave_info->mag_num, cur_slave_info->left,
                    cur_slave_info->right, cur_slave_info->bottom,
                    cur_slave_info->top, cur_slave_info->full_width,
                    cur_slave_info->full_height,
                    cur_rt_fov_align_info->is_change)
                    < 0) {
          AESYNC_LOGE("snprintf error\n");
        }
        strncat(fovlogString, tmpString, 512 - strlen(fovlogString) - 1);
        if (cur_rt_fov_stat_info->master_stat.raw_stat == NULL ||
            cur_rt_fov_stat_info->slave_stat.raw_stat == NULL) {
          if (snprintf(tmpString, sizeof(tmpString), "[NULL]") < 0) {
            AESYNC_LOGE("snprintf error\n");
          }
        }
        strncat(fovlogString, tmpString, 512 - strlen(fovlogString) - 1);
        u4ActiveCam++;
      } else {
        AESYNC_LOGE("wrong cam_num:%d\n", u4ActiveCam);
      }
      cur_cam_param->bIsWorking = false;
    }

    // get master pipe_out for pasting to slave later
    if (cur_sensor_idx == localCtrlInfo.i4MasterSensorIdx) {
      pMasterPipeOut = &(cur_cam_param->rAEParam.ae_algo_out_pipe);
    }
  }

  memset(tmpString, 0, sizeof(char) * 128);
  if (snprintf(tmpString, sizeof(tmpString),
               "usage_data_cnt(pf/rt/main_in/main_out):%d/%d/%d/%d ",
               pf_data_cnt, rt_data_cnt, main_in_data_cnt,
               main_out_data_cnt) < 0) {
    AESYNC_LOGE("snprintf error\n");
  }
  strncat(mainlogString, tmpString, 1024 - strlen(mainlogString) - 1);
  strncat(mainlogString, datalogString, 1024 - strlen(mainlogString) - 1);
  strncat(mainlogString, fovlogString, 1024 - strlen(mainlogString) - 1);

  AESYNC_LOG_LV1("%s\n", mainlogString);

  pf_data_group.count = pf_data_cnt;
  rt_data_group.count = rt_data_cnt;
  main_in_data_group.count = main_in_data_cnt;
  main_out_data_group.count = main_out_data_cnt;

  /* if 1. less than 2 cams are actived
        2. scenario 60fps_skip happens
     do not eneter sync algo to update setting
  */
  if (u4ActiveCam > 1 && !bIsScenario60fps) {
    if (m_i4CustomFlow) {
      m_pICustomAeAlgo.CUS_AE_Sync_Algo_Ctrl(AE_SYNC_CTRL_SET_VSYNC_INFO,
          &pf_data_group, sizeof(ae_sync_group), NULL, 0);

      m_pICustomAeAlgo.CUS_AE_Sync_Algo_Ctrl(
          AE_SYNC_CTRL_SET_RUN_TIME_INFO,
          &rt_data_group, sizeof(ae_sync_group), NULL, 0);

      m_pICustomAeAlgo.CUS_AE_Sync_Algo_Main(
          &main_in_data_group, sizeof(ae_sync_group),
          &main_out_data_group, sizeof(ae_sync_group));
    } else {
      /* MTK ae sync algo interface */
      ae_sync_ctrl(AE_SYNC_CTRL_SET_VSYNC_INFO, &pf_data_group,
                   sizeof(ae_sync_group), NULL, 0);

      ae_sync_ctrl(AE_SYNC_CTRL_SET_RUN_TIME_INFO, &rt_data_group,
                   sizeof(ae_sync_group), NULL, 0);

      ae_sync_main(&main_in_data_group, sizeof(ae_sync_group),
                   &main_out_data_group, sizeof(ae_sync_group));
    }
  } else if (u4ActiveCam <= 1) {
    AESYNC_LOG_LV1("skip algo because of only %d active cam\n", u4ActiveCam);
  }

  int32_t cur_sensor_idx = -1;
  for (uint32_t j = 0; j < main_out_data_group.count; j++) {
    /*
    update camera
    1. sync mode, update all slave cameras
    2. align mode, update exact this idx camera
    3. avoid update same sensor idx more than once
    */
    ae_sync_unit* cur_unit = (main_out_data_group.group + j);
    if (cur_unit->cam_id != localCtrlInfo.i4MasterSensorIdx &&
        cur_sensor_idx != cur_unit->cam_id) {
      cur_sensor_idx = cur_unit->cam_id;
      ae_algo_main_out_exp* sync_out =
          &(localCamInfo[cur_sensor_idx].rAEParam.ae_algo_out_exp);
      printExpTableLog(cur_sensor_idx, &sync_out->output_setting,
                       &sync_out->output_calc);

      // paste all pipe info from master to slave, except req/mag
      uint32_t pipeInfoIdx2 =
        localCamInfo[cur_sensor_idx].rAEParam.ae_algo_out_pipe.pipe_info[2];
      uint32_t pipeInfoIdx3 =
        localCamInfo[cur_sensor_idx].rAEParam.ae_algo_out_pipe.pipe_info[3];
      AE_memcpy(
        &(localCamInfo[cur_sensor_idx].rAEParam.ae_algo_out_pipe),
        pMasterPipeOut, sizeof(ae_pipe_main_out_info_v2));
      localCamInfo[cur_sensor_idx].rAEParam.ae_algo_out_pipe.pipe_info[2] =
        pipeInfoIdx2;
      localCamInfo[cur_sensor_idx].rAEParam.ae_algo_out_pipe.pipe_info[3] =
        pipeInfoIdx3;
      // update new AE setting to slave cams
      IAeMgr::getInstance().sendAECtrl(
          cur_sensor_idx, EAECtrl_SetDualCamAEParams,
          reinterpret_cast<MINTPTR>(&(localCamInfo[cur_sensor_idx].rAEParam)),
          NULL, NULL, NULL);

      ae_sync_rt_fov_align* cur_rt_fov_align_info =
        &(localCamInfo[cur_sensor_idx].rAEParam.rt_fov_align_info);
      if (cur_sensor_idx != localCtrlInfo.i4MasterSensorIdx &&
          cur_rt_fov_align_info->is_change) {
        IAeMgr::getInstance().sendAECtrl(
          localCtrlInfo.i4MasterSensorIdx, EAECtrl_ClearSttStat,
          cur_sensor_idx, NULL, NULL, NULL);
        IAeMgr::getInstance().sendAECtrl(
          cur_sensor_idx, EAECtrl_ClearSttStat,
          cur_sensor_idx, NULL, NULL, NULL);
      }

      MBOOL bIsMasterCam =
        (cur_unit->cam_id == localCtrlInfo.i4MasterSensorIdx);
      if (localCamInfo[i4SensorIdx].i4SyncTiming % 2 != 0) {
        IAeMgr::getInstance().updateDualCamAESetting(
          cur_sensor_idx, bIsMasterCam,
          DUALCAM_AE_SETTING_UPDATE_TYPE::OFFLINE_SYNC);
      } else {
        IAeMgr::getInstance().updateDualCamAESetting(
          cur_sensor_idx, bIsMasterCam,
          DUALCAM_AE_SETTING_UPDATE_TYPE::ONLINE_SYNC);
      }
    }
  }
  // ---

  // +++ delete dynamic buffer //
  delete[] pf_data_unit;
  delete[] rt_data_unit;
  delete[] main_in_data_unit;
  delete[] main_out_data_unit;
  // ---

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t NS3Av3::AESyncMgr::ctrl(AESYNC_CTRL_TYPE_T id,
                                void* in,
                                uint32_t in_size,
                                void* out,
                                uint32_t out_size) {
  switch (id) {
    case SET_DEVICE_CONFIG_INFO: {
      AESYNC_CAM_CONFIG_PARAM_T* input =
          reinterpret_cast<AESYNC_CAM_CONFIG_PARAM_T*>(in);
      if (input != NULL) {
        // each cam config info
        m_mCamInfo[input->i4SensorIdx].rAEParam.rt_config_info.cam_type =
            input->i4SensorType;
        m_mCamInfo[input->i4SensorIdx].bIsSubsampleMode =
            input->is_subsample_mode;
        AESYNC_LOG(
            AE_LOG_LV_1,
            "[SET_DEVICE_CONFIG_INFO] i4SensorIdx:%d i4SensorType:%d "
            "MapSize:%lu\n",
            input->i4SensorIdx,
            m_mCamInfo[input->i4SensorIdx].rAEParam.rt_config_info.cam_type,
            m_mCamInfo.size());
      } else {
        AESYNC_LOGE("[SET_DEVICE_CONFIG_INFO] error: input addr is NULL\n");
      }
    } break;
    case SET_DEVICE_PERFRAME_INFO: {
      AESYNC_CAM_PERFRAME_PARAM_T* input =
          reinterpret_cast<AESYNC_CAM_PERFRAME_PARAM_T*>(in);
      if (input != NULL) {
        // each cam perframe info
        m_mCamInfo[input->i4SensorIdx].i4Sync2AMode = input->i4Sync2AMode;
        m_mCamInfo[input->i4SensorIdx].bIsWorking = input->bIsWorking;
        m_mCamInfo[input->i4SensorIdx].i4SyncTiming = input->i4SyncTiming;
        m_mCamInfo[input->i4SensorIdx].bIsLowFps = input->bIsLowFps;
        m_mCamInfo[input->i4SensorIdx].rAEParam.pf_ctrl_info.is_exp_align =
            input->bIsFrameSync;
        // check fov align info only for slave
        ae_sync_rt_fov_align *cur_info =
          &(m_mCamInfo[input->i4SensorIdx].rAEParam.rt_fov_align_info);
        ae_sync_fov_win *cur_master_info = &(cur_info->master_fov);
        ae_sync_fov_win *cur_slave_info = &(cur_info->slave_fov);
        cur_info->is_change = false;
        if (input->i4SensorIdx != m_rCtrlInfo.i4MasterSensorIdx) {
          for (int i = 0; i < input->fov_align_info.size(); ++i) {
            mtk::hal3a::fov_align_result *cur_input =
              &(input->fov_align_info[i]);
            uint32_t cur_sensor_idx = cur_input->slave_idx;
            if (input->i4SensorIdx != cur_sensor_idx)
              continue;

            if (cur_master_info->sensor_index != cur_input->master_idx ||
              cur_master_info->mag_num != cur_input->master_mag_num ||
              cur_master_info->mag_num == 0 ||
              cur_master_info->left != cur_input->master_PV_left ||
              cur_master_info->right != cur_input->master_PV_right ||
              cur_master_info->bottom != cur_input->master_PV_bottom ||
              cur_master_info->top != cur_input->master_PV_top ||
              cur_master_info->full_width != cur_input->master_sensor_width ||
              cur_master_info->full_height != cur_input->master_sensor_height ||
              cur_slave_info->mag_num != cur_input->slave_mag_num ||
              cur_slave_info->mag_num == 0 ||
              cur_slave_info->left != cur_input->slave_PV_left ||
              cur_slave_info->right != cur_input->slave_PV_right ||
              cur_slave_info->bottom != cur_input->slave_PV_bottom ||
              cur_slave_info->top != cur_input->slave_PV_top ||
              cur_slave_info->full_width != cur_input->slave_sensor_width ||
              cur_slave_info->full_height != cur_input->slave_sensor_height) {
                cur_master_info->sensor_index = cur_input->master_idx;
                cur_master_info->mag_num = cur_input->master_mag_num;
                cur_master_info->left = cur_input->master_PV_left;
                cur_master_info->right = cur_input->master_PV_right;
                cur_master_info->bottom = cur_input->master_PV_bottom;
                cur_master_info->top = cur_input->master_PV_top;
                cur_master_info->full_width = cur_input->master_sensor_width;
                cur_master_info->full_height = cur_input->master_sensor_height;
                cur_slave_info->sensor_index = cur_input->slave_idx;
                cur_slave_info->mag_num = cur_input->slave_mag_num;
                cur_slave_info->left = cur_input->slave_PV_left;
                cur_slave_info->right = cur_input->slave_PV_right;
                cur_slave_info->bottom = cur_input->slave_PV_bottom;
                cur_slave_info->top = cur_input->slave_PV_top;
                cur_slave_info->full_width = cur_input->slave_sensor_width;
                cur_slave_info->full_height = cur_input->slave_sensor_height;
                cur_info->is_change = true;
            } else {
              cur_info->is_change = false;
            }
            break;
          }
        }
        AESYNC_LOG(
            AE_LOG_LV_2,
            "[SET_DEVICE_PERFRAME_INFO] i4SensorIdx:%d i4Sync2AMode:%d "
            "bIsFrameSync:%d bIsWorking:%d MapSize:%lu timing:%d "
            "bIsLowFps:%d fov_align_change:%d "
            "(idx/mag/left/right/bottom/top/width/height):%d/%d/%d/%d/%d/%d/%d/"
            "%d %d/%d/%d/%d/%d/%d/%d/%d\n",
            input->i4SensorIdx, m_mCamInfo[input->i4SensorIdx].i4Sync2AMode,
            m_mCamInfo[input->i4SensorIdx].rAEParam.pf_ctrl_info.is_exp_align,
            m_mCamInfo[input->i4SensorIdx].bIsWorking, m_mCamInfo.size(),
            m_mCamInfo[input->i4SensorIdx].i4SyncTiming,
            m_mCamInfo[input->i4SensorIdx].bIsLowFps,
            cur_info->is_change, cur_master_info->sensor_index,
            cur_master_info->mag_num, cur_master_info->left,
            cur_master_info->right, cur_master_info->bottom,
            cur_master_info->top, cur_master_info->full_width,
            cur_master_info->full_height, cur_slave_info->sensor_index,
            cur_slave_info->mag_num, cur_slave_info->left,
            cur_slave_info->right, cur_slave_info->bottom,
            cur_slave_info->top, cur_slave_info->full_width,
            cur_slave_info->full_height);
      } else {
        AESYNC_LOGE("[SET_DEVICE_PERFRAME_INFO] error: input addr is NULL\n");
      }
    } break;
    case SET_CTRL_INFO: {
      if (in != NULL) {
        // common perframe info
        memcpy(&m_rCtrlInfo, in, sizeof(AESYNC_CTRL_PARAM_T));
        if (m_rCtrlInfo.i4MasterSensorIdxForAE != -1 &&
            m_rCtrlInfo.i4MasterSensorIdxForAE !=
            m_rCtrlInfo.i4MasterSensorIdx) {
          AESYNC_LOG(AE_LOG_LV_1,
                   "[SET_CTRL_INFO] MasterIdx is modified:%d -> %d\n",
                    m_rCtrlInfo.i4MasterSensorIdx,
                    m_rCtrlInfo.i4MasterSensorIdxForAE);
          m_rCtrlInfo.i4MasterSensorIdx = m_rCtrlInfo.i4MasterSensorIdxForAE;
        }
        AESYNC_LOG(AE_LOG_LV_2,
                   "[SET_CTRL_INFO] i4MasterSensorIdx:%d i4ZoomRatio:%d "
                   "AppType:%d NoSync:%d \n",
                   m_rCtrlInfo.i4MasterSensorIdx, m_rCtrlInfo.i4ZoomRatio,
                   m_rCtrlInfo.AppType, m_rCtrlInfo.bNoSync);
      } else {
        AESYNC_LOGE("[SET_CTRL_INFO] error: input addr is NULL\n");
      }
    } break;
    default:
      AESYNC_LOGW("unsupport AESync ctrl type:%d\n", id);
      break;
  }
  return S_AE_OK;
}
