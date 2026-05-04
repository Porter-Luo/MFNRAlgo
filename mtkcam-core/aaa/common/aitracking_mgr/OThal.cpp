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

/*
**
** Copyright 2008, The Android Open Source Project
**
** Licensed under the Apache License, Version 2.0 (the "License");
** you may not use this file except in compliance with the License.
** You may obtain a copy of the License at
**
**     http://www.apache.org/licenses/LICENSE-2.0
**
** Unless required by applicable law or agreed to in writing, software
** distributed under the License is distributed on an "AS IS" BASIS,
** WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
** See the License for the specific language governing permissions and
** limitations under the License.
*/

#include <include/OThal.h>

#include <stdio.h>
#include <sys/system_properties.h>
#include <utils/Trace.h>
#include <sys/prctl.h>
#include <unistd.h>
#include <chrono>              // std::chrono::seconds
#include <condition_variable>  // std::condition_variable, std::cv_status
#include <memory>
#include <mutex>               // std::mutex, std::unique_lock
#include <set>
#include <vector>
#include <string>

#include <algorithm>

#include "MTKAIOT.h"
#include "MTKAIOD.h"
#include "MTKAIOTErrCode.h"

#define OTHAL_VERSION 22301002
#define TOSTRING_(str) #str
#define TOSTRING(str) TOSTRING_(str)

#if ENABLE_ISP_3A_DATA_POOL == 1
#include <mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h>
#endif

// For IspTuningCustom::GET_CAMERA_DB_PATH()
#if __has_include("isp_tuning/ver1/isp_tuning_custom.h")
#define ENABLE_CUSTOM_CAMERA_DB_PATH 1
#include "isp_tuning/ver1/isp_tuning_custom.h"
#else
#define ENABLE_CUSTOM_CAMERA_DB_PATH 0
#endif

#if __has_include("tuning_mapping/cam_idx_struct_ext.h")
#include "tuning_mapping/cam_idx_struct_ext.h"
#define ENABLE_CAM_IDX_STRUCT_EXT 1
#define EFeatureVSDOFPreviewRangeMin \
  NSIspTuning::EFeature_T::EFeature_Preview_vsdof_bayerbayer
#define EFeatureVSDOFPreviewRangeMax \
  NSIspTuning::EFeature_T::EFeature_Preview_vsdof_eis_bayermono
#define EFeatureVSDOFVideoRangeMin \
  NSIspTuning::EFeature_T::EFeature_Video_vsdof_bayerbayer
#define EFeatureVSDOFVideoRangeMax \
  NSIspTuning::EFeature_T::EFeature_Video_vsdof_eis_bayermono
#define ESensorModeVideo ESensorMode_T::ESensorMode_Video
#else
#define ENABLE_CAM_IDX_STRUCT_EXT 0
#define EFeatureVSDOFPreviewRangeMin 7
#define EFeatureVSDOFPreviewRangeMax 10
#define EFeatureVSDOFVideoRangeMin 18
#define EFeatureVSDOFVideoRangeMax 21
#define ESensorModeVideo 2
#endif

#if ENABLE_DB_SQLITE
#include "parameters/param_handler.h"
#elif !defined(ENABLE_DB_SQLITE)
#define ENABLE_DB_SQLITE 0
#endif  // ENABLE_DB_SQLITE

#if ENABLE_DB_HANDLER
#include "mtkcam-interfaces/feature/featurepolicy/db_handler.h"
#include "mtkcam-interfaces/feature/featurepolicy/featurepolicy_ctrl_if.h"
#elif !defined(ENABLE_DB_HANDLER)
#define ENABLE_DB_HANDLER 0
#endif  // ENABLE_DB_HANDLER


#define LOG_TAG "OTHal"
#include "./ai_trackingaf_log.h"

#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
typedef NSCam::NSPipelinePlugin::TrackingAF::FeatureFlags FeatureFlags;

#include "parameters/param_selector.h"



std::mutex g_tracking_mtx;
std::mutex g_tracking_data_mtx;
std::mutex g_detection_mtx;

std::condition_variable g_cv;
std::condition_variable g_od;

// MINT32 *OThal::pDB_Flow = NULL;
// MINT32 *OThal::pDB_OD = NULL;
// MINT32 *OThal::pDB_OT = NULL;

std::mutex g_mtxApp;
MTKAIOT *OThal::m_pAppAIOT = NULL;
MTKAIOD *OThal::m_pAppAIOD = NULL;
int OThal::m_i4AppRefCount = 0;
#define WAIT_TIME_MS 10

std::mutex OThal::g_mtxcreateinstance;


bool hasEnding(std::string const &fullString, std::string const &ending) {
    if (fullString.length() >= ending.length()) {
        return (0 == fullString.compare (fullString.length() - ending.length(),
          ending.length(), ending));
    } else {
        return false;
    }
}

std::shared_ptr<OThal>
OThal::createInstance(std::string username, uint32_t u4ScenarioFlags,
  uint32_t u4SensorID) {
  unsigned int module_id = 0;
#ifdef CAM_ULOG_MOD
  module_id = CAM_ULOG_MOD;
#endif
  LOGD("OThal::createInstance + username(%s)" \
       " db:[sql:" TOSTRING(ENABLE_DB_SQLITE)
       ",dbh:" TOSTRING(ENABLE_DB_HANDLER)
       ",src:od" TOSTRING(PARAM_OD_HEADER_SRC)
       ",ot" TOSTRING(PARAM_OT_HEADER_SRC)
       ",cusdb:" TOSTRING(ENABLE_CUSTOM_CAMERA_DB_PATH)
       ",dpool:" TOSTRING(ENABLE_ISP_3A_DATA_POOL)
       ",cidx" TOSTRING(ENABLE_CAM_IDX_STRUCT_EXT) "]"
       " ver:" TOSTRING(OTHAL_VERSION)
       " id:0x%X",
       username.c_str(),
       module_id);
  std::lock_guard<std::mutex> lck(g_mtxcreateinstance);

  auto pOThal = std::make_shared<OThal>(username);

  if (!pOThal->updateParams(u4ScenarioFlags, u4SensorID)) {
    LOGW("Use default settings");
  }

  pOThal->mbEnableOThal = true;
  if (pOThal->m_pParamFlow && pOThal->m_pParamFlow->u2DisableAITracking) {
    LOGD("OT is disabled by tuning parameters.");
    pOThal->mbEnableOThal = false;
  } else {
    g_mtxApp.lock();
    if (m_pAppAIOD == NULL) {
      m_pAppAIOD = MTKAIOD::createInstance();
    }
    if (m_pAppAIOT == NULL) {
      m_pAppAIOT = MTKAIOT::createInstance();
    }
    if (m_pAppAIOD == NULL || m_pAppAIOT == NULL) {
      LOGW("OT is not supported. %p %p", m_pAppAIOD, m_pAppAIOT);
      pOThal->mbEnableOThal = false;
      if (m_pAppAIOT != NULL) {
        m_pAppAIOT->destroyInstance(m_pAppAIOT);
        m_pAppAIOT = NULL;
      }
      if (m_pAppAIOD != NULL) {
        m_pAppAIOD->destroyInstance(m_pAppAIOD);
        m_pAppAIOD = NULL;
      }
    } else {
      m_i4AppRefCount++;
      pOThal->mbEnableOThal = true;
    }
    g_mtxApp.unlock();
  }

  LOGD("OThal::createInstance -");
  return pOThal;
}

void
OThal::
destroyInstance(std::shared_ptr<OThal> obj) {
  LOGD("OThal::destroyInstance + %d (%p %p)",
    m_i4AppRefCount, m_pAppAIOT, m_pAppAIOD);
  std::lock_guard<std::mutex> lck(g_mtxcreateinstance);
  for (auto &t : obj->vthreads_) {
    if (t.joinable())
      t.join();
  }

  g_mtxApp.lock();
  m_i4AppRefCount--;
  if (m_i4AppRefCount <= 0) {
    if (m_pAppAIOT != NULL) {
      m_pAppAIOT->destroyInstance(m_pAppAIOT);
      m_pAppAIOT = NULL;
    }
    if (m_pAppAIOD != NULL) {
      m_pAppAIOD->destroyInstance(m_pAppAIOD);
      m_pAppAIOD = NULL;
    }
    m_i4AppRefCount = 0;
  }
  g_mtxApp.unlock();

  if (obj != nullptr) {
    obj->ImageMM_release();
    obj->mbEnableOThal = false;
  }
  LOGD("OThal::destroyInstance - %d (%p %p)",
    m_i4AppRefCount, m_pAppAIOT, m_pAppAIOD);
}

/******************************************************************************
*
*******************************************************************************/
OThal::OThal(std::string username) {
  mbEnableOThal = true;
  prImageMM = nullptr;
  user = username;
  taskdone_[FEATURE_OT] = S_AIOT_DOING;
  taskdone_[FEATURE_OD] = S_AIOD_DOING;

  memset(&sDworking_buffer_.uinput_buffer, 0,
    sizeof(sDworking_buffer_.uinput_buffer));
  sDworking_buffer_.eprocess_id = AIOD_UNKNOWN_PROC;
  sTworking_buffer_.eprocess_id = AIOT_UNKNOWN_PROC;
  sDworking_buffer_.soutput_buffer[0].sTargetBBox.fTrustValue = 0;
  sDworking_buffer_.soutput_buffer[1].sTargetBBox.fTrustValue = 0;
  sDworking_buffer_.fTouchX_pre = 0;
  sDworking_buffer_.fTouchY_pre = 0;
  sDworking_buffer_.ready = 1;
  sDworking_buffer_.usage = 0;

  memset(&sTworking_buffer_.uinput_buffer, 0,
    sizeof(sTworking_buffer_.uinput_buffer));
  sTworking_buffer_.i4ResutUsageIdx = 0;
  sTworking_buffer_.i4ODUsageIdx = 0;
  sTworking_buffer_.soutput_buffer[0].i4AvailableNum = 0;
  sTworking_buffer_.soutput_buffer[1].i4AvailableNum = 0;
  featurerunning_[FEATURE_OT] = false;
  featurerunning_[FEATURE_OD] = false;


  m_pParamFlow = new pipeline_aitracking_Param;
  m_pParamOD = new pipeline_aitrackingod_Param;
  m_pParamOT = new pipeline_aitrackingot_Param;
}

OThal::~OThal() {
  ImageMM_release();
  if (m_pParamFlow) delete m_pParamFlow;
  if (m_pParamOD) delete m_pParamOD;
  if (m_pParamOT) delete m_pParamOT;
}

int32_t OThal::ObjectTrackingInit(TrackingInitIn *in, uint32_t i4sensor_index) {
  std::lock_guard<std::mutex> lck(g_tracking_mtx);
  ATRACE_NAME(__FUNCTION__);
  LOGD("%s::size %d x %d, blocking %d, skipInterval %d, ptr %p",
        __FUNCTION__,
        in->image_info.i4image_width, in->image_info.i4image_height,
        in->bBlockingMode, in->u4SkipInterval, m_pAppAIOT);

  {
    std::lock_guard<std::mutex> guard4app(g_mtxApp);
    if (m_pAppAIOT == nullptr || !mbEnableOThal) {
      featurerunning_[FEATURE_OT] = false;
      LOGD("%s(%x)", __FUNCTION__, E_AIOT_ERR);
      return E_AIOT_ERR;
    }
  }

  if (featurerunning_[FEATURE_OT])
    return 0;

  i4sensor_index_m = i4sensor_index;
  eOTimage_type = in->eimage_type;

  bTBlockingMode = in->bBlockingMode;
  u4TSkipInterval = in->u4SkipInterval;
  u4TCurInterval = u4TSkipInterval;

  g_tracking_data_mtx.lock();
  featurerunning_[FEATURE_OT] = true;

  taskdone_[FEATURE_OT] = S_AIOT_DOING;
  sTworking_buffer_.eprocess_id = AIOT_INIT_PROC;
  sTworking_buffer_.uinput_buffer.InitInData = {
    in->image_info.i4image_width
    , in->image_info.i4image_height
    , in->eimage_type
    , AIOT_MDLA_UNKNOWN
    , (m_pParamOT) ?
      reinterpret_cast<MINT32*>(m_pParamOT) : nullptr
  };
  g_tracking_data_mtx.unlock();

  sem_init(&(sem_[FEATURE_OT]), 0, 0);
  sem_[FEATURE_OT].count = 0;
  vthreads_.push_back(std::thread(&OThal::ObjectTrackingtaskloop, this, this));
  sem_post(&sem_[FEATURE_OT]);

  ImageOTNonB_create(&in->image_info);

  LOGD("%s(%x)", __FUNCTION__, taskdone_[FEATURE_OT]);
  return taskdone_[FEATURE_OT];
}

int32_t OThal::ObjectDetectionInit(DetectionInitIn *in) {
  std::lock_guard<std::mutex> lck(g_detection_mtx);
  ATRACE_NAME(__FUNCTION__);
  LOGD("%s::size %d x %d, ptr %p", __FUNCTION__,
        in->image_info.i4image_width, in->image_info.i4image_height,
        m_pAppAIOD);
  {
    std::lock_guard<std::mutex> guard4app(g_mtxApp);
    if (m_pAppAIOD == nullptr || !mbEnableOThal) {
      featurerunning_[FEATURE_OD] = false;
      LOGD("%s(%x)", __FUNCTION__, E_AIOD_ERR);
      return E_AIOD_ERR;
    }
  }

  if (featurerunning_[FEATURE_OD])
      return 0;

  eODimage_type = in->eimage_type;

  featurerunning_[FEATURE_OD] = true;

  taskdone_[FEATURE_OD] = S_AIOD_DOING;
  sDworking_buffer_.eprocess_id = AIOD_INIT_PROC;
  sDworking_buffer_.uinput_buffer.InitInData = {
    in->image_info.i4image_width
    , in->image_info.i4image_height
    , in->eimage_type
    , (m_pParamOD) ?
       reinterpret_cast<MINT32*>(m_pParamOD) : nullptr
  };

  sem_init(&(sem_[FEATURE_OD]), 0, 0);
  sem_[FEATURE_OD].count = 0;
  vthreads_.push_back(std::thread(&OThal::ObjectDetectiontaskloop, this, this));
  sem_post(&sem_[FEATURE_OD]);

  ImageMM_create(&in->image_info);

  mDebugLog = false;
  bODbyPass = false;
  char value[128];
  if (__system_property_get(
    "vendor.debug.camera.aitrackingaf.hal.debug", value) > 0) {
    mDebugLog = atoi(value) != 0;
    LOGD("set (mDebugLog %d)", mDebugLog);
  }
  if (__system_property_get(
                        "vendor.debug.camera.aiot.hal.od.disable", value) > 0) {
    bODbyPass = atoi(value) != 0;
    LOGD("%s(set bODbyPass %d)", __FUNCTION__, bODbyPass);
  }

  LOGD("%s(%x)", __FUNCTION__, taskdone_[FEATURE_OD]);
  return taskdone_[FEATURE_OD];
}

MRESULT OThal::ObjectTrackingReset(void) {
  std::lock_guard<std::mutex> lck(g_tracking_mtx);
  if (featurerunning_[FEATURE_OT] == false &&
                                        featurerunning_[FEATURE_OD] == false) {
    return true;
  }
  ATRACE_NAME(__FUNCTION__);
  LOGD("%s +", __FUNCTION__);

  g_tracking_data_mtx.lock();
  taskdone_[FEATURE_OT] = S_AIOT_DOING;
  sTworking_buffer_.eprocess_id = AIOT_RESET_PROC;
  g_tracking_data_mtx.unlock();
  sem_post(&sem_[FEATURE_OT]);

  int waitTime = 0;
  int waitCount = 0;
  std::mutex mtx;
  std::unique_lock<std::mutex> lckin(mtx);
  while (g_cv.wait_for(lckin, std::chrono::milliseconds(WAIT_TIME_MS)) ==
                                                      std::cv_status::timeout) {
    waitTime += WAIT_TIME_MS;
    waitCount++;
    if ((waitCount % (1000/WAIT_TIME_MS)) == 0)
      LOGD("%s:: . %d,%d", __FUNCTION__, waitCount, waitTime);
    if (taskdone_[FEATURE_OT] != S_AIOT_DOING)
        break;
  }

  g_tracking_data_mtx.lock();
  featurerunning_[FEATURE_OT] = false;
  g_tracking_data_mtx.unlock();
  sem_post(&sem_[FEATURE_OT]);

  featurerunning_[FEATURE_OD] = false;
  sem_post(&sem_[FEATURE_OD]);
  // sem_destroy(&sem_[FEATURE_OT]);

  ImageOTNonB_release();

  LOGD("%s - waitTime:%d", __FUNCTION__, waitTime);

  return taskdone_[FEATURE_OT];
}

void OThal::ObjectTrackingtaskloop(void *arg) {
  OThal *_this = reinterpret_cast<OThal*>(arg);
  prctl(PR_SET_NAME, "OThal", 0, 0, 0);
  while (_this->featurerunning_[FEATURE_OT]) {
    LOGD_IF(mDebugLog, "%s + taskdone_::%x", __FUNCTION__,
                                                         taskdone_[FEATURE_OT]);
    sem_wait(&_this->sem_[FEATURE_OT]);

    LOGD_IF(mDebugLog, "%s::ProcId %d", __FUNCTION__,
                                                 sTworking_buffer_.eprocess_id);

    ATRACE_NAME(__FUNCTION__);
    {
      std::lock_guard<std::mutex> guard4app(g_mtxApp);
      if (!(_this->featurerunning_[FEATURE_OT])
          || m_pAppAIOT == nullptr
          || !mbEnableOThal) {
        g_tracking_data_mtx.lock();
        _this->taskdone_[FEATURE_OT] = E_AIOT_ERR;
        _this->featurerunning_[FEATURE_OT] = false;
        g_cv.notify_one();
        g_tracking_data_mtx.unlock();
        break;
      }
    }

    g_tracking_data_mtx.lock();
    if (_this->sTworking_buffer_.eprocess_id == AIOT_TEMPLATE_PROC) {
      _this->taskdone_[FEATURE_OT] = m_pAppAIOT->AIOTMain(AIOT_TEMPLATE_PROC,
                         &_this->sTworking_buffer_.uinput_buffer.pParaIn, NULL);
    } else if (_this->sTworking_buffer_.eprocess_id == AIOT_SEARCH_PROC) {
      _this->taskdone_[FEATURE_OT] = m_pAppAIOT->AIOTMain(AIOT_SEARCH_PROC,
            &_this->sTworking_buffer_.uinput_buffer.pParaIn, _this->pParaOut_T);
    } else if (_this->sTworking_buffer_.eprocess_id == AIOT_RESET_PROC) {
      LOGD("%s::Reset +", __FUNCTION__);
      _this->taskdone_[FEATURE_OT] = m_pAppAIOT->AIOTReset();
      LOGD("%s::Reset -", __FUNCTION__);
    } else {
      LOGD("%s::Init +", __FUNCTION__);
      _this->taskdone_[FEATURE_OT] = m_pAppAIOT->AIOTInit(
                            &_this->sTworking_buffer_.uinput_buffer.InitInData);
      LOGD("%s::Init -", __FUNCTION__);
    }

    LOGD_IF(mDebugLog, "%s - taskdone_::%x", __FUNCTION__,
                                                         taskdone_[FEATURE_OT]);

    g_cv.notify_one();

    g_tracking_data_mtx.unlock();
  }
}

void OThal::ObjectDetectiontaskloop(void *arg) {
  OThal *_this = reinterpret_cast<OThal*>(arg);
  prctl(PR_SET_NAME, "ODhal", 0, 0, 0);

  while (_this->featurerunning_[FEATURE_OD]) {
    LOGD_IF(mDebugLog, "%s + taskdone_::%x", __FUNCTION__,
                                                         taskdone_[FEATURE_OD]);
    sem_wait(&_this->sem_[FEATURE_OD]);

    LOGD_IF(mDebugLog, "%s::ProcId %d", __FUNCTION__,
                                                 sDworking_buffer_.eprocess_id);
    ATRACE_NAME(__FUNCTION__);

    {
      std::lock_guard<std::mutex> guard4app(g_mtxApp);
      if (!(_this->featurerunning_[FEATURE_OD])
          || m_pAppAIOD == nullptr
          || !mbEnableOThal) {
        _this->taskdone_[FEATURE_OD] = E_AIOD_ERR;
        _this->featurerunning_[FEATURE_OD] = false;
        break;
      }
    }

    if (_this->sDworking_buffer_.eprocess_id != 0) {
      _this->taskdone_[FEATURE_OD] = m_pAppAIOD->AIODMain(
                               _this->sDworking_buffer_.eprocess_id,
                               &_this->sDworking_buffer_.uinput_buffer.pParaIn,
                               _this->pParaOut_D);
    } else {
      _this->taskdone_[FEATURE_OD] = m_pAppAIOD->AIODInit(
                            &_this->sDworking_buffer_.uinput_buffer.InitInData);
    }

    LOGD_IF(mDebugLog, "%s - taskdone_::%x", __FUNCTION__,
                                                         taskdone_[FEATURE_OD]);
    // g_od.notify_one();
  }
}

int32_t OThal::DoObjectDetection(ObjectDetectionIn *in,
                                  ObjectDetectionOut *out,
                                  AIOD_PROC_ENUM num,
                                  AIOD_CATEGORY_ENUM i4ObjType) {
  std::lock_guard<std::mutex> lck(g_detection_mtx);

  ATRACE_NAME(__FUNCTION__);
  LOGD_IF(mDebugLog, "%s(%x)", __FUNCTION__, taskdone_[FEATURE_OD]);

  int count = 0;

  if (bODbyPass == true) {
    return S_AIOD_DOING;
  }

  if (num == AIOD_TOUCH_PROC) {
    sDworking_buffer_.fTouchX_pre = in->touch_info.ftouch_x;
    sDworking_buffer_.fTouchY_pre = in->touch_info.ftouch_y;
  }

  int &ready = sDworking_buffer_.ready;
  int &usage = sDworking_buffer_.usage;

  // prepare out data
  if (taskdone_[FEATURE_OD] != S_AIOD_DOING) {
    ready = 1 - ready;
    usage = 1 - usage;
  }

  std::set<sObjBox>::iterator begin =
                     sDworking_buffer_.soutput_buffer[ready].sCandiBBox.begin();
  std::set<sObjBox>::iterator end =
                       sDworking_buffer_.soutput_buffer[ready].sCandiBBox.end();

  std::set<sObjBox>::iterator it;

  *out = {
    .i4AvailableNum = sDworking_buffer_.soutput_buffer[ready].i4AvailableNum,
    .sTargetBBox = sDworking_buffer_.soutput_buffer[ready].sTargetBBox,
    .u8image_timestamp = sDworking_buffer_.soutput_buffer[ready].u8FrameMagicNum
  };
  LOGD_IF(mDebugLog, "object(%llu) : %u",
                     sDworking_buffer_.soutput_buffer[ready].u8FrameMagicNum,
                     sDworking_buffer_.soutput_buffer[ready].sCandiBBox.size());

  for (it = begin ; it != end ; it++) {
    out->vCandiBBox.push_back((*it));
    count++;
  }

  // check return
  if (taskdone_[FEATURE_OD] == S_AIOD_DOING) {
    // touch od is finish, detect od apply trigger,
    // new touch od can get preious reuslt
    if (num == AIOD_TOUCH_PROC &&
        sDworking_buffer_.soutput_buffer[ready].sTargetBBox.fTrustValue != 0) {
        sDworking_buffer_.fTouchX_pre = 0;
        sDworking_buffer_.fTouchY_pre = 0;
        sDworking_buffer_.soutput_buffer[ready].sTargetBBox.fTrustValue = 0;

        LOGD_IF(mDebugLog, "%s sTargetBBox(%f, %f, %f, %f)", __FUNCTION__,
                out->sTargetBBox.fcx, out->sTargetBBox.fcy,
                out->sTargetBBox.fwidth, out->sTargetBBox.fheight);

        return 0;
    }

    return taskdone_[FEATURE_OD];
  } else {
    LOGD_IF(mDebugLog, "OThal::AIOD_TOUCH_PROC %f %f %f %f",
                       in->touch_info.ftouch_x,
                       sDworking_buffer_.uinput_buffer.pParaIn.fTouchX,
                       in->touch_info.ftouch_y,
                       sDworking_buffer_.uinput_buffer.pParaIn.fTouchY);

    // touch od is finish,
    // new touch od check previous result is the same touch point
    if ((in->touch_info.ftouch_x ==
                                sDworking_buffer_.uinput_buffer.pParaIn.fTouchX)
        && (in->touch_info.ftouch_y ==
                                sDworking_buffer_.uinput_buffer.pParaIn.fTouchY)
        && ((in->touch_info.ftouch_x != 0) && (in->touch_info.ftouch_y != 0))) {
      sDworking_buffer_.fTouchX_pre = 0;
      sDworking_buffer_.fTouchY_pre = 0;
      sDworking_buffer_.soutput_buffer[ready].sTargetBBox.fTrustValue = 0;

      LOGD_IF(mDebugLog, "%s sTargetBBox(%f, %f, %f, %f)", __FUNCTION__,
                         out->sTargetBBox.fcx, out->sTargetBBox.fcy,
                         out->sTargetBBox.fwidth, out->sTargetBBox.fheight);

      return taskdone_[FEATURE_OD];
    }
  }

  LOGD_IF(mDebugLog, "object count(%d), size(%u)", count,
    out->vCandiBBox.size());


  // trigger
  taskdone_[FEATURE_OD] = S_AIOD_DOING;

  // save processing image
  ImageMM_save(&in->image_info);

  sDworking_buffer_.eprocess_id = num;
  // force touch proc until touch od is finish
  if (sDworking_buffer_.fTouchX_pre != 0 && sDworking_buffer_.fTouchY_pre != 0)
    sDworking_buffer_.eprocess_id = AIOD_TOUCH_PROC;

  AIOD_PROC_IN_STRUCT *pParaIn = &(sDworking_buffer_.uinput_buffer.pParaIn);
  AIOD_IMAGE *prImage = &(pParaIn->rImage);

  pParaIn->fTouchX = sDworking_buffer_.fTouchX_pre;
  pParaIn->fTouchY = sDworking_buffer_.fTouchY_pre;
  prImage->pvBuf[0] = ImageMM_get_save(0);
  prImage->pvBuf[1] = ImageMM_get_save(1);
  prImage->pvBuf[2] = ImageMM_get_save(2);
  prImage->eImgType = eODimage_type;
  prImage->i4Rotate = in->image_info.i4rotate;
  prImage->i4Width = in->image_info.i4image_width;
  prImage->i4Height = in->image_info.i4image_height;
  prImage->u8FrameMagicNum = in->image_info.u8image_timestamp;
  prImage->fZoomRatio = in->image_info.fzoom_ratio;
  prImage->u4CamFeatures = in->image_info.u4camera_features;
  prImage->u4RequestNo = in->image_info.u4request_no;

  pParaOut_D = reinterpret_cast<ObjectDetectionOut*>
                                     (&sDworking_buffer_.soutput_buffer[usage]);
  LOGD_IF(mDebugLog, "%s::ProcId %d", __FUNCTION__,
                                                 sDworking_buffer_.eprocess_id);
  sem_post(&sem_[FEATURE_OD]);

  return taskdone_[FEATURE_OD];
}

int32_t OThal::DoObjectTracking(ObjectTrackingIn *in, ObjectTrackingOut *out) {
  int32_t i4Ret;

  std::lock_guard<std::mutex> lck(g_tracking_mtx);
  ATRACE_NAME(__FUNCTION__);
  LOGD_IF(mDebugLog, "%s(%x)::i4image_width %d, i4image_width %d",
                     __FUNCTION__, taskdone_[FEATURE_OT],
                     in->image_info.i4image_width,
                     in->image_info.i4image_height);

  AIOT_RESULT_INFO_STRUCT *pOut;
  int &i4ResutUsageIdx = sTworking_buffer_.i4ResutUsageIdx;
  int &i4ODUsageIdx = sTworking_buffer_.i4ODUsageIdx;

  u4TCurInterval++;

  if (taskdone_[FEATURE_OT] == S_AIOT_DOING ||
                                             u4TCurInterval < u4TSkipInterval) {
    // get previous result
    pOut = &sTworking_buffer_.soutput_buffer[i4ResutUsageIdx^1];

    out->sOutBBox = pOut->sOutBBox;
    out->sOutSmoothBBox = pOut->sOutSmoothBBox;
    out->fTrustValue = pOut->fTrustValue;
    out->i4AvailableNum = pOut->i4AvailableNum;
    memcpy(out->sOutBBoxList, pOut->sOutBBoxList,
                                            sizeof(sBBox)*pOut->i4AvailableNum);
    memcpy(out->fTrustValueList, pOut->fTrustValueList,
                                           sizeof(MFLOAT)*pOut->i4AvailableNum);
    out->i4ObjType = i4TObjType;
    out->u8image_timestamp = pOut->u8FrameMagicNum;

    LOGD_IF(mDebugLog, "%s:: Interval(%d, %d)", __FUNCTION__, u4TCurInterval,
                                                               u4TSkipInterval);
    return taskdone_[FEATURE_OT];
  }

  u4TCurInterval = 0;

  //
  if (bTBlockingMode == false) {
    i4ResutUsageIdx = i4ResutUsageIdx^1;
    i4Ret = taskdone_[FEATURE_OT];
  }

  g_tracking_data_mtx.lock();
  sTworking_buffer_.eprocess_id = AIOT_SEARCH_PROC;

  AIOT_PROC_IN_STRUCT *prProcIn = &sTworking_buffer_.uinput_buffer.pParaIn;
  AIOT_IMAGE *prImage = &(prProcIn->rImage);
  AIOT_AUXILIARY_INFO *prAuxInfo = &(prProcIn->rAuxInfo);

  // YUYV image type
  ImageOTNonB_copy(&in->image_info);
  prImage->pvBuf[0] = ImageOTNonB_get(0);
  prImage->pvBuf[1] = ImageOTNonB_get(1);
  prImage->pvBuf[2] = ImageOTNonB_get(2);
  prImage->eImgType = eOTimage_type;
  prImage->i4Width = in->image_info.i4image_width;
  prImage->i4Height = in->image_info.i4image_height;
  prImage->u8FrameMagicNum = in->image_info.u8image_timestamp;
  prImage->i4Rotate = in->image_info.i4rotate;
  prImage->fZoomRatio = in->image_info.fzoom_ratio;
  prImage->u4CamFeatures = in->image_info.u4camera_features;
  prImage->u4RequestNo = in->image_info.u4request_no;

  // touch data
  prProcIn->sObjBox = in->sObjBox;
  prProcIn->i4ObjType = in->i4ObjType;
  // od data
  prAuxInfo->u8ODFrameMagicNum =
         sTworking_buffer_.p_od_output_buffer[i4ODUsageIdx^1].u8image_timestamp;
  prAuxInfo->pvODData = (std::vector<AIOT_OD_DATA> *)
             &(sTworking_buffer_.p_od_output_buffer[i4ODUsageIdx^1].vCandiBBox);

  // pParaOut_T = out;
  pParaOut_T = &sTworking_buffer_.soutput_buffer[i4ResutUsageIdx];

  taskdone_[FEATURE_OT] = S_AIOT_DOING;
  g_tracking_data_mtx.unlock();
  sem_post(&sem_[FEATURE_OT]);

  if (bTBlockingMode == true) {
    int waitTime = 0;
    int waitCount = 0;
    std::mutex mtx;
    std::unique_lock<std::mutex> lckin(mtx);
    while (g_cv.wait_for(lckin, std::chrono::milliseconds(WAIT_TIME_MS)) ==
                                                      std::cv_status::timeout) {
      waitTime += WAIT_TIME_MS;
      waitCount++;
      if ((waitCount % (1000/WAIT_TIME_MS)) == 0)
        LOGD_IF(mDebugLog, "%s:: .%d,%d", __FUNCTION__, waitCount, waitTime);
      if (taskdone_[FEATURE_OT] != S_AIOT_DOING)
        break;
    }

    i4ResutUsageIdx = i4ResutUsageIdx^1;
    i4Ret = taskdone_[FEATURE_OT];
  }

  pOut = &sTworking_buffer_.soutput_buffer[i4ResutUsageIdx^1];

  out->sOutBBox = pOut->sOutBBox;
  out->sOutSmoothBBox = pOut->sOutSmoothBBox;
  out->fTrustValue = pOut->fTrustValue;
  out->i4AvailableNum = pOut->i4AvailableNum;

  memcpy(out->sOutBBoxList, pOut->sOutBBoxList,
                                           sizeof(sBBox)*pOut->i4AvailableNum);
  memcpy(out->fTrustValueList, pOut->fTrustValueList,
                                           sizeof(MFLOAT)*pOut->i4AvailableNum);
  out->i4ObjType = i4TObjType;
  out->u8image_timestamp = pOut->u8FrameMagicNum;

  LOGD_IF(mDebugLog,
          "BBOx(%u):fcx:%.2f, fcy:%.2f, width:%.2f, height:%.2f, conf:%.4f\n",
          in->image_info.u4request_no,
          out->sOutBBox.fcx, out->sOutBBox.fcy, out->sOutBBox.fwidth,
          out->sOutBBox.fheight, out->fTrustValue);
  LOGD_IF(mDebugLog, "SmoothBBox:fcx:%.2f, fcy:%.2f, width:%.2f, height:%.2f\n",
          out->sOutSmoothBBox.fcx, out->sOutSmoothBBox.fcy,
          out->sOutSmoothBBox.fwidth, out->sOutSmoothBBox.fheight);

  if (pOut->bNeedReqOD) {
    ObjectDetectionIn tempDinput;
    tempDinput.image_info = in->image_info;
    tempDinput.image_info.i4image_width = in->image_info.i4image_width;
    tempDinput.image_info.i4image_height = in->image_info.i4image_height;
    tempDinput.touch_info.ftouch_x = 0;
    tempDinput.touch_info.ftouch_y = 0;
    LOGD("%s::trigger OD", __FUNCTION__);

    sTworking_buffer_.p_od_output_buffer[i4ODUsageIdx].vCandiBBox.clear();
    DoObjectDetection(&tempDinput, reinterpret_cast<ObjectDetectionOut*>
       (&sTworking_buffer_.p_od_output_buffer[i4ODUsageIdx]), AIOD_DETECT_PROC);

    i4ODUsageIdx = i4ODUsageIdx^1;
  }

  LOGD_IF(mDebugLog, "%s::ProcId %d", __FUNCTION__,
                                                 sTworking_buffer_.eprocess_id);
  return i4Ret;
}

int32_t OThal::SetObjectTrackingTarget(ObjectTrackingIn *in,
                                        uint64_t u8TempImage_timestamp) {
  std::lock_guard<std::mutex> lck(g_tracking_mtx);
  ATRACE_NAME(__FUNCTION__);
  LOGD("%s(%x)", __FUNCTION__, taskdone_[FEATURE_OT]);

  if (taskdone_[FEATURE_OT] == S_AIOT_DOING) {
    return taskdone_[FEATURE_OT];
  }

  ImageMM_replace(&in->image_info, u8TempImage_timestamp);

  // data protection
  g_tracking_data_mtx.lock();
  sTworking_buffer_.eprocess_id = AIOT_TEMPLATE_PROC;

  AIOT_PROC_IN_STRUCT *prProcIn = &sTworking_buffer_.uinput_buffer.pParaIn;
  AIOT_IMAGE *prImage = &(prProcIn->rImage);
  AIOT_AUXILIARY_INFO *prAuxInfo = &(prProcIn->rAuxInfo);

  // YUYV image type
  prImage->pvBuf[0] = ImageMM_get_replace(0);
  prImage->pvBuf[1] = ImageMM_get_replace(1);
  prImage->pvBuf[2] = ImageMM_get_replace(2);
  prImage->eImgType = eOTimage_type;
  prImage->i4Width = in->image_info.i4image_width;
  prImage->i4Height = in->image_info.i4image_height;
  prImage->u8FrameMagicNum = in->image_info.u8image_timestamp;
  prImage->i4Rotate = in->image_info.i4rotate;
  prImage->fZoomRatio = in->image_info.fzoom_ratio;
  prImage->u4CamFeatures = in->image_info.u4camera_features;
  prImage->u4RequestNo = in->image_info.u4request_no;

  // touch data
  prProcIn->sObjBox = in->sObjBox;
  prProcIn->i4ObjType = in->i4ObjType;

  // save type
  i4TObjType = in->i4ObjType;

  bool ret = taskdone_[FEATURE_OT];
  taskdone_[FEATURE_OT] = S_AIOT_DOING;
  g_tracking_data_mtx.unlock();
  sem_post(&sem_[FEATURE_OT]);

  // reset
  sTworking_buffer_.p_od_output_buffer[sTworking_buffer_.i4ODUsageIdx^1].
                                                          u8image_timestamp = 0;
  sTworking_buffer_.p_od_output_buffer[sTworking_buffer_.i4ODUsageIdx^1].
                                                             vCandiBBox.clear();

  int waitTime = 0;
  int waitCount = 0;
  std::mutex mtx;
  std::unique_lock<std::mutex> lckin(mtx);
  while (g_cv.wait_for(lckin, std::chrono::milliseconds(WAIT_TIME_MS)) ==
      std::cv_status::timeout) {
    waitTime += WAIT_TIME_MS;
    waitCount++;
    if ((waitCount % (1000/WAIT_TIME_MS)) == 0)
      LOGD("%s:: . %d,%d", __FUNCTION__, waitCount, waitTime);
    if (taskdone_[FEATURE_OT] != S_AIOT_DOING)
        break;
  }

  LOGD("%s::ProcId %d waitTime:%d", __FUNCTION__,
    sTworking_buffer_.eprocess_id, waitTime);
  return ret;
}

void OThal::ImageMM_create(ImageInfomation *primage_info) {
  // nedd create max size
  if (prImageMM == NULL) {
    prImageMM = new ImageManagement;
    memset(prImageMM, 0, sizeof(ImageManagement));

    prImageMM->i4Idx = 0;
    prImageMM->i4LockIdx = IMG_MM_SIZE;
    for (int32_t i=0; i < IMG_MM_SIZE; i++) {
      if (eODimage_type == AIOD_IMG_TYPE_YUYV) {
        prImageMM->pimage[i][0] =
          new uint8_t[
            primage_info->i4image_width * primage_info->i4image_width * 2
          ];
        prImageMM->pimage[i][1] = NULL;
        prImageMM->pimage[i][2] = NULL;

        LOGD_IF(mDebugLog, "%s:: [%d] new %p", __FUNCTION__, i,
                                                       prImageMM->pimage[i][0]);
      } else if (eODimage_type == AIOD_IMG_TYPE_NV12) {
        prImageMM->pimage[i][0] =
          new uint8_t[
            primage_info->i4image_width * primage_info->i4image_width
          ];
        prImageMM->pimage[i][1] =
          new uint8_t[
            primage_info->i4image_width * primage_info->i4image_width / 2
          ];
        prImageMM->pimage[i][2] = NULL;

        LOGD_IF(mDebugLog, "%s:: [%d] new %p, %p", __FUNCTION__, i,
                              prImageMM->pimage[i][0], prImageMM->pimage[i][1]);
      } else if (eODimage_type == AIOD_IMG_TYPE_RGB) {
        prImageMM->pimage[i][0] =
          new uint8_t[
            primage_info->i4image_width * primage_info->i4image_width
          ];
        prImageMM->pimage[i][1] =
          new uint8_t[
            primage_info->i4image_width * primage_info->i4image_width
          ];
        prImageMM->pimage[i][2] =
          new uint8_t[
            primage_info->i4image_width * primage_info->i4image_width
          ];

        LOGD_IF(mDebugLog, "%s:: [%d] new %p, %p, %p", __FUNCTION__, i,
                           prImageMM->pimage[i][0], prImageMM->pimage[i][1],
                           prImageMM->pimage[i][2]);
      }

      prImageMM->u8image_timestamp[i] = 0;
    }
  }
}

void OThal::ImageMM_release() {
  if (prImageMM != NULL) {
    for (int32_t i=0; i < IMG_MM_SIZE; i++) {
      for (int32_t j=0; j < 3; j++) {
        if (prImageMM->pimage[i][j] != NULL) {
          LOGD_IF(mDebugLog, "%s:: [%d][%d] delete %p", __FUNCTION__, i, j,
                             prImageMM->pimage[i][j]);
          delete []prImageMM->pimage[i][j];
          prImageMM->pimage[i][j] = NULL;
        }
      }
    }
    delete prImageMM;
    prImageMM = NULL;
  }
}

void OThal::ImageMM_save(ImageInfomation *primage_info) {
  if (prImageMM != NULL) {
    do {
      prImageMM->i4Idx++;
      if (prImageMM->i4Idx == IMG_MM_SIZE)
        prImageMM->i4Idx = 0;
    }while(prImageMM->i4LockIdx == prImageMM->i4Idx);
    prImageMM->u8image_timestamp[prImageMM->i4Idx] =
                                                primage_info->u8image_timestamp;

    LOGD_IF(mDebugLog, "%s:: copy to index %d, req_no:%u", __FUNCTION__,
                       prImageMM->i4Idx, primage_info->u4request_no);
    if (eODimage_type == AIOD_IMG_TYPE_YUYV) {
      pvMMSaveImg[0] = prImageMM->pimage[prImageMM->i4Idx][0];
      memcpy(pvMMSaveImg[0], primage_info->pimage_input[0],
        sizeof(uint8_t)*
        primage_info->i4image_width * primage_info->i4image_height * 2);

      pvMMSaveImg[1] = NULL;
      pvMMSaveImg[2] = NULL;
    } else if (eODimage_type == AIOD_IMG_TYPE_NV12) {
      pvMMSaveImg[0] = prImageMM->pimage[prImageMM->i4Idx][0];
      memcpy(pvMMSaveImg[0], primage_info->pimage_input[0],
        sizeof(uint8_t)*
        primage_info->i4image_width * primage_info->i4image_height);
      pvMMSaveImg[1] = prImageMM->pimage[prImageMM->i4Idx][1];
      memcpy(pvMMSaveImg[1], primage_info->pimage_input[1],
        sizeof(uint8_t)*
        primage_info->i4image_width * primage_info->i4image_height / 2);

      pvMMSaveImg[2] = NULL;
    } else if (eODimage_type == AIOD_IMG_TYPE_RGB) {
      pvMMSaveImg[0] = prImageMM->pimage[prImageMM->i4Idx][0];
      memcpy(pvMMSaveImg[0], primage_info->pimage_input[0],
        sizeof(uint8_t)*
        primage_info->i4image_width * primage_info->i4image_height);
      pvMMSaveImg[1] = prImageMM->pimage[prImageMM->i4Idx][1];
      memcpy(pvMMSaveImg[1], primage_info->pimage_input[1],
        sizeof(uint8_t)*
        primage_info->i4image_width * primage_info->i4image_height);
      pvMMSaveImg[2] = prImageMM->pimage[prImageMM->i4Idx][2];
      memcpy(pvMMSaveImg[2], primage_info->pimage_input[2],
        sizeof(uint8_t)*
        primage_info->i4image_width * primage_info->i4image_height);
    }
  }
}

void OThal::ImageMM_replace(ImageInfomation *primage_info,
                            uint64_t u8TempImage_timestamp) {
  pvMMRepImg[0] = primage_info->pimage_input[0];
  pvMMRepImg[1] = primage_info->pimage_input[1];
  pvMMRepImg[2] = primage_info->pimage_input[2];

  if (prImageMM != NULL) {
    for (int32_t i4Idx=0; i4Idx < IMG_MM_SIZE; i4Idx++) {
      if (u8TempImage_timestamp == prImageMM->u8image_timestamp[i4Idx]) {
        prImageMM->i4LockIdx = i4Idx;
        pvMMRepImg[0] = prImageMM->pimage[i4Idx][0];
        pvMMRepImg[1] = prImageMM->pimage[i4Idx][1];
        pvMMRepImg[2] = prImageMM->pimage[i4Idx][2];
        LOGD_IF(mDebugLog, "%s:: replace with index %d(od idx %d)",
                __FUNCTION__, i4Idx, prImageMM->i4Idx);
        break;
      }
    }
  }
}

void * OThal::ImageMM_get_save(int i4Idx) {
  return pvMMSaveImg[i4Idx];
}

void * OThal::ImageMM_get_replace(int i4Idx) {
  return pvMMRepImg[i4Idx];
}


void OThal::ImageOTNonB_create(ImageInfomation *primage_info) {
  // need create max size
  if (bTBlockingMode == false) {
    if (eOTimage_type == AIOT_IMG_TYPE_YUYV) {
      pvOTNonBImg[0] = new uint8_t
        [primage_info->i4image_width * primage_info->i4image_width * 2];
      pvOTNonBImg[1] = NULL;
      pvOTNonBImg[2] = NULL;

      LOGD_IF(mDebugLog, "%s:: new %p", __FUNCTION__, pvOTNonBImg[0]);
    } else if (eOTimage_type == AIOT_IMG_TYPE_NV12) {
      pvOTNonBImg[0] =
          new uint8_t[
            primage_info->i4image_width * primage_info->i4image_width
          ];
      pvOTNonBImg[1] =
        new uint8_t[
            primage_info->i4image_width * primage_info->i4image_width / 2
          ];
      pvOTNonBImg[2] = NULL;

      LOGD_IF(mDebugLog, "%s:: new %p, %p", __FUNCTION__, pvOTNonBImg[0],
                                            pvOTNonBImg[1]);
    }
  }
}

void OThal::ImageOTNonB_release() {
  if (bTBlockingMode == false) {
    for (int32_t i=0; i < 3; i++) {
      if (pvOTNonBImg[i] != NULL) {
        LOGD_IF(mDebugLog, "%s:: [%d]delete %p", __FUNCTION__, i,
                           pvOTNonBImg[i]);
        delete []pvOTNonBImg[i];
        pvOTNonBImg[i] = NULL;
      }
    }
  }
}

void OThal::ImageOTNonB_copy(ImageInfomation *primage_info) {
  if (bTBlockingMode == false) {
    if (eOTimage_type == AIOT_IMG_TYPE_YUYV) {
      memcpy(pvOTNonBImg[0], primage_info->pimage_input[0],
        sizeof(uint8_t)*
        primage_info->i4image_width * primage_info->i4image_height * 2);

      pvOTNonBImg[1] = NULL;
      pvOTNonBImg[2] = NULL;
    } else if (eOTimage_type == AIOT_IMG_TYPE_NV12) {
      memcpy(pvOTNonBImg[0], primage_info->pimage_input[0],
        sizeof(uint8_t)*
        primage_info->i4image_width * primage_info->i4image_height);
      memcpy(pvOTNonBImg[1], primage_info->pimage_input[1],
        sizeof(uint8_t)*
        primage_info->i4image_width * primage_info->i4image_height / 2);

      pvOTNonBImg[2] = NULL;
    }
  } else {
    pvOTNonBImg[0] = reinterpret_cast<uint8_t*>(primage_info->pimage_input[0]);
    pvOTNonBImg[1] = reinterpret_cast<uint8_t*>(primage_info->pimage_input[1]);
    pvOTNonBImg[2] = reinterpret_cast<uint8_t*>(primage_info->pimage_input[2]);
  }
}

void * OThal::ImageOTNonB_get(int i4Idx) {
  return pvOTNonBImg[i4Idx];
}


bool OThal::updateParams(uint32_t u4ScenarioFlags, uint32_t u4SensorID) {
  if (m_pParamFlow == nullptr || m_pParamOD == nullptr ||
      m_pParamOT == nullptr) {
    LOGE("Sturct of parameters are nullptr. %p %p %p",
      m_pParamFlow, m_pParamOD, m_pParamOT);
    return false;
  }

  // Reset to default values.
  *m_pParamFlow = pipeline_aitracking_Param();
  *m_pParamOD = pipeline_aitrackingod_Param();
  *m_pParamOT = pipeline_aitrackingot_Param();

#if ENABLE_DB_SQLITE
  SQLDBParamMapKeys keySQL;
#endif

#if ENABLE_DB_HANDLER
  pipeline_db_ParamMap keyDBHandler;
  memset(&keyDBHandler, 0, sizeof(keyDBHandler));
#endif

#if ENABLE_ISP_3A_DATA_POOL == 1
  CAM_IDX_QRY_COMB_ISP7 db_key = {};

  //*** get db key from datapool
  mtk::hal3a::data_2a data_2a_t = {};
  mtk::hal3a::IISP3ADataPool* pool =
    mtk::hal3a::IISP3ADataPool::GetInstance(u4SensorID);
  if (pool) {
    pool->getLastData(&data_2a_t);
  } else {
    LOGW("Can not get the instance of IISP3ADataPool");
  }
  db_key = data_2a_t.mapping_info;

#if ENABLE_DB_SQLITE
  keySQL.db_Custom = static_cast<int32_t>(db_key.eCustom);
  keySQL.db_Project = static_cast<int32_t>(db_key.eProject);
  keySQL.db_Sensor = static_cast<int32_t>(db_key.eSensor);
  keySQL.db_Action = static_cast<int32_t>(db_key.eAction);
  keySQL.db_SensorMode = static_cast<int32_t>(db_key.eSensorMode);
  keySQL.db_App = static_cast<int32_t>(db_key.eApp);
  keySQL.db_Feature = static_cast<int32_t>(db_key.eFeature);
  keySQL.db_AppSize = static_cast<int32_t>(db_key.eAppSize);
  keySQL.db_FPS = static_cast<int32_t>(db_key.eFPS);
  keySQL.db_Latency = static_cast<int32_t>(db_key.eLatency);
  keySQL.db_CameraModule = static_cast<int32_t>(db_key.eCameraModule);
  keySQL.db_CustomFeature = static_cast<int32_t>(db_key.eCustomFeature);
  if (keySQL.db_Feature >= EFeatureVSDOFPreviewRangeMin &&
      keySQL.db_Feature <= EFeatureVSDOFPreviewRangeMax) {
      keySQL.db_Feature =
        static_cast<int32_t>(EFeatureVSDOFPreviewRangeMin);
  }
  if (keySQL.db_Feature >= EFeatureVSDOFVideoRangeMin &&
      keySQL.db_Feature <= EFeatureVSDOFVideoRangeMax) {
      keySQL.db_Feature =
        static_cast<int32_t>(EFeatureVSDOFVideoRangeMin);
  }
#endif  // ENABLE_DB_SQLITE

#if ENABLE_DB_HANDLER
  keyDBHandler.db_CustomIDPipeline = static_cast<int32_t>(db_key.eCustom);
  keyDBHandler.db_ProjectIDPipeline = static_cast<int32_t>(db_key.eProject);
  keyDBHandler.db_SensorIDPipeline = static_cast<int32_t>(db_key.eSensor);
  keyDBHandler.db_ActionIDPipeline = static_cast<int32_t>(db_key.eAction);
  keyDBHandler.db_SensorModeIDPipeline
    = static_cast<int32_t>(db_key.eSensorMode);
  keyDBHandler.db_AppIDPipeline = static_cast<int32_t>(db_key.eApp);
  keyDBHandler.db_FeatureIDPipeline = static_cast<int32_t>(db_key.eFeature);
  keyDBHandler.db_AppSizeIDPipeline = static_cast<int32_t>(db_key.eAppSize);
  keyDBHandler.db_FPSIDPipeline = static_cast<int32_t>(db_key.eFPS);
  keyDBHandler.db_LatencyIDPipeline = static_cast<int32_t>(db_key.eLatency);
  keyDBHandler.db_CameraModuleIDPipeline
    = static_cast<int32_t>(db_key.eCameraModule);
  if (db_key.eFeature >= EFeatureVSDOFPreviewRangeMin &&
      db_key.eFeature <= EFeatureVSDOFPreviewRangeMax) {
      keyDBHandler.db_FeatureIDPipeline =
        static_cast<int32_t>(EFeatureVSDOFPreviewRangeMin);
  }
  if (db_key.eFeature >= EFeatureVSDOFVideoRangeMin &&
      db_key.eFeature <= EFeatureVSDOFVideoRangeMax) {
      keyDBHandler.db_FeatureIDPipeline =
        static_cast<int32_t>(EFeatureVSDOFVideoRangeMin);
  }
#endif  // ENABLE_DB_HANDLER

#else  // ENABLE_ISP_3A_DATA_POOL == 0

#if ENABLE_DB_SQLITE
  if (u4ScenarioFlags & FeatureFlags::CAM_DEPTH) {
    keySQL.db_Feature =
      static_cast<int32_t>(EFeatureVSDOFPreviewRangeMin);
  }
  if (u4ScenarioFlags & FeatureFlags::CAM_VIDEO_MODE) {
    keySQL.db_SensorMode =
      static_cast<int32_t>(ESensorModeVideo);
  }
#endif  // ENABLE_DB_SQLITE

#if ENABLE_DB_HANDLER
  memset(&keyDBHandler, 0, sizeof(keyDBHandler));
  if (u4ScenarioFlags & FeatureFlags::CAM_DEPTH) {
    keyDBHandler.db_FeatureIDPipeline =
      static_cast<int32_t>(EFeatureVSDOFPreviewRangeMin);
  }
  if (u4ScenarioFlags & FeatureFlags::CAM_VIDEO_MODE) {
    keyDBHandler.db_SensorModeIDPipeline =
      static_cast<int32_t>(ESensorModeVideo);
  }
#endif  // ENABLE_DB_HANDLER
#endif  // ENABLE_ISP_3A_DATA_POOL

  bool handled = false;
#if ENABLE_DB_SQLITE
  if (!handled) {
    do {
      SQLParamHandler sql;
      std::string dbPath;
#if ENABLE_CUSTOM_CAMERA_DB_PATH
      const char* strPath = IspTuningCustom::GET_CAMERA_DB_PATH();
      if (strPath != nullptr) {
        dbPath = strPath;
        if (!hasEnding(dbPath, "/"))
          dbPath += "/";
        dbPath += "DataSet/SQLiteModule/db/pipeline/ParameterDB_pipeline.db";
        if (!SQLParamHandler::checkExists(dbPath.c_str())) {
          LOGW("Custom db not exists [%s]", dbPath.c_str());
          dbPath = SQLParamHandler::getDBPath();
        }
      } else {
        dbPath = SQLParamHandler::getDBPath();
      }
#else
      dbPath = SQLParamHandler::getDBPath();
#endif

      char value[PROP_VALUE_MAX] = {};
      int dbIdx = -1;
      if (__system_property_get(
        "vendor.debug.camera.aitrackingaf.mgr.dbpath", value) > 0) {
        dbPath = value;
        LOGD("got dbpath [%s]", dbPath.c_str());
      }

      if (__system_property_get(
        "vendor.debug.camera.aitrackingaf.mgr.dbidx", value) > 0) {
        dbIdx = atoi(value);
        LOGD("got dbidx [%d]", dbIdx);
      }


      if (!sql.init(dbPath)) {
        LOGW("Can not load db from [%s]", dbPath.c_str());
        break;
      }

      if (!sql.readTable()) {
        LOGE("Failed in readDB %d %s\n", sql.getErrorCode(), sql.getErrorMsg());
        break;
      }


      std::shared_ptr<SQLTrackingParam> param;
      char keyStr[128] = {}, paramStr[128] = {};
      int errorCount = 0;

      if (dbIdx <= 0) {
        snprintf(keyStr, sizeof(keyStr),
          "[%d,%d,%d,%d:%d,%d,%d,%d:%d,%d,%d,%d]",
          keySQL.db_Custom, keySQL.db_Project, keySQL.db_Sensor,
          keySQL.db_Action,
          keySQL.db_SensorMode, keySQL.db_App, keySQL.db_Feature,
          keySQL.db_AppSize,
          keySQL.db_FPS, keySQL.db_Latency, keySQL.db_CameraModule,
          keySQL.db_CustomFeature);

        param = sql.getParamByDBKeys(&keySQL, &errorCount);
        if (param == nullptr) {
          LOGE("Failed in getParamByDBKeys %d %s %s\n",
            sql.getErrorCode(), sql.getErrorMsg(), keyStr);
          break;
        }
        snprintf(paramStr, sizeof(paramStr),
          "[%d,%d,%d,%d:%d,%d,%d,%d:%d,%d,%d,%d]",
          param->pParamFlow->db_Custom,
          param->pParamFlow->db_Project,
          param->pParamFlow->db_Sensor,
          param->pParamFlow->db_Action,
          param->pParamFlow->db_SensorMode,
          param->pParamFlow->db_App,
          param->pParamFlow->db_Feature,
          param->pParamFlow->db_AppSize,
          param->pParamFlow->db_FPS,
          param->pParamFlow->db_Latency,
          param->pParamFlow->db_CameraModule,
          param->pParamFlow->db_CustomFeature);
      } else {
        param = sql.getParamByID(dbIdx);
        if (param == nullptr) {
          LOGE("Failed in getParamByID %d %s %d\n",
            sql.getErrorCode(), sql.getErrorMsg(), dbIdx);
          break;
        }
      }

      LOGD("DB f:0x%X id:%u %s %d ec %d ver[%d,od:%d,ot:%d]. %s=>%s. [%s]",
        u4ScenarioFlags, u4SensorID,
        param->name.c_str(),
        static_cast<int>(param->id),
        errorCount,
        param->pParamFlow->version,
        param->pParamDetection->version,
        param->pParamTracking->version,
        keyStr, paramStr, dbPath.c_str());

      *m_pParamFlow = *param->pParamFlow.get();
      *m_pParamOD = *param->pParamDetection.get();
      *m_pParamOT = *param->pParamTracking.get();
      handled = true;
    } while (0);
  }
#endif

#if ENABLE_DB_HANDLER
  if (!handled) {
    auto pDBHandler = NSCam::FeaturePolicy::DBHandler::create();
    MINT32 *pDB_Flow = reinterpret_cast<MINT32 *>(
        pDBHandler->loadData(keyDBHandler,
                             PIPELINE_DB_QUERY_AITRACKING));
    MINT32 *pDB_OD = reinterpret_cast<MINT32 *>(
        pDBHandler->loadData(keyDBHandler,
                             PIPELINE_DB_QUERY_AITRACKING_OD));
    MINT32 *pDB_OT = reinterpret_cast<MINT32 *>(
        pDBHandler->loadData(keyDBHandler,
                             PIPELINE_DB_QUERY_AITRACKING_OT));
    if (pDB_Flow && pDB_OD && pDB_OT) {
      LOGD("DB flow(%d, %d, %d) OD(%d, %d, %d) OT(%d, %d, %d) "
           "Flags: 0x%X fid:%d smid: %d",
          pDB_Flow[0], pDB_Flow[1], pDB_Flow[2],
          pDB_OD[0], pDB_OD[1], pDB_OD[2],
          pDB_OT[0], pDB_OT[1], pDB_OT[2],
          u4ScenarioFlags,
          keyDBHandler.db_FeatureIDPipeline,
          keyDBHandler.db_SensorModeIDPipeline);
      if (pDB_Flow[0] == GROUPAITRACKING_HEADER && pDB_Flow[1] > 0) {
        // Warning: The size of struct stored in db may be wrong due to
        // mismatched libfeaturepolicy.so
        int size = pDB_Flow[1];  // Size of struct stored in db
        int minSize = std::min(static_cast<int>(sizeof(*m_pParamFlow)), size);
        memcpy(m_pParamFlow, pDB_Flow, minSize);
      }
      if (pDB_OD[0] == GROUPAITRACKING_HEADER && pDB_OD[1] > 0) {
        // Warning: The size of struct stored in db may be wrong due to
        // mismatched libfeaturepolicy.so
        int size = pDB_OD[1];  // Size of struct stored in db
        int minSize = std::min(static_cast<int>(sizeof(*m_pParamOD)), size);
        memcpy(m_pParamOD, pDB_OD, minSize);
      }
      if (pDB_OT[0] == GROUPAITRACKING_HEADER && pDB_OT[1] > 0) {
        // Warning: The size of struct stored in db may be wrong due to
        // mismatched libfeaturepolicy.so
        int size = pDB_OT[1];  // Size of struct stored in db
        int minSize = std::min(static_cast<int>(sizeof(*m_pParamOT)), size);
        memcpy(m_pParamOT, pDB_OT, minSize);
      }
    } else {
      LOGW("DB failed. flow:%p OD:%p OT:%p Flags: 0x%X fid:%d smid: %d",
        pDB_Flow, pDB_OD, pDB_OT, u4ScenarioFlags,
        keyDBHandler.db_FeatureIDPipeline,
        keyDBHandler.db_SensorModeIDPipeline);
    }
  }
#endif
  return handled;
}
