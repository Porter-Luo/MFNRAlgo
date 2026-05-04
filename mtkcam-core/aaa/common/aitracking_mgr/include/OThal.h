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

#ifndef AAA_COMMON_AITRACKING_MGR_INCLUDE_OTHAL_H_
#define AAA_COMMON_AITRACKING_MGR_INCLUDE_OTHAL_H_

#include <semaphore.h>
#include <string>
#include <thread>
#include <vector>
#include <array>
#include <set>
#include <mutex>
#include <memory>
#include "MTKAIOT.h"
#include "MTKAIOD.h"
/*****************************************************************************
  config
******************************************************************************/
#define IMG_MM_SIZE (2)

/////////////////////////////////////////////////////
struct ImageInfomation {
  void        *pimage_input[3] = {nullptr, nullptr, nullptr};
  int32_t     i4rotate = 0;
  int32_t     i4image_width = 0;
  int32_t     i4image_height = 0;
  uint64_t    u8image_timestamp = 0;
  float       fzoom_ratio = 0;
  uint32_t    u4request_no = 0;
  uint32_t    u4camera_features = 0;
};

struct TouchInfomation {
  float       ftouch_x = 0;
  float       ftouch_y = 0;
};

struct trackingBoxInformation {
  sBBox sOutBBox;
  float fTrustValue = 0;
  int32_t i4MaxIdx = 0;
};

struct ImageManagement {
  uint8_t* pimage[IMG_MM_SIZE][3] = {};
  uint64_t u8image_timestamp[IMG_MM_SIZE] = {};
  int32_t i4LockIdx = 0;
  int32_t i4Idx = 0;
};
/////////////////////////////////////////////////////
struct TuningInfoOut {
  int32_t i4Stop_req_ms = 0;
};

struct DetectionInitIn {
  ImageInfomation image_info;
  AIOD_SOURCE_IMG_TYPE eimage_type = AIOD_IMG_TYPE_NUM;  // 0: YUYV, 1:RGB
};

struct TrackingInitIn {
  ImageInfomation image_info;
  AIOT_SOURCE_IMG_TYPE eimage_type = AIOT_IMG_TYPE_NUM;  // 0: YUYV, 1:RGB
  bool bBlockingMode = 0;  // true: blocking false: non-blocking
  uint32_t u4SkipInterval = 0;  // input_fps/ output_fps
};

struct ObjectDetectionIn {
  ImageInfomation image_info;
  TouchInfomation touch_info;
};

struct ObjectDetectionOut {
  int32_t     i4AvailableNum = 0;
  std::vector<sObjBox> vCandiBBox;

  sObjBox     sTargetBBox;
  uint64_t    u8image_timestamp = 0;
  sObjBox     sCandiBBox[10];
};

struct ObjectTrackingIn {
  ImageInfomation image_info;
  sBBox sObjBox;
  int32_t i4ObjType = 0;
  void *pvFd = nullptr;  // fd info
};

struct ObjectTrackingOut {
  sBBox sOutBBox;
  sBBox sOutSmoothBBox;
  MFLOAT fTrustValue = 0;

  MINT32 i4AvailableNum = 0;
  sBBox sOutBBoxList[CANDIDATE_MAX_NUM];
  MFLOAT fTrustValueList[CANDIDATE_MAX_NUM] = {};

  int32_t i4ObjType = 0;
  uint64_t u8image_timestamp = 0;
};

typedef enum FEATURE_NUM {
  FEATURE_OD = 0,
  FEATURE_OT,
  FEATURE_NUM
} eFEATURE_NUM;

/////////////////////////////////////////////////////
struct TInputBuff {
  AIOT_INIT_STRUCT InitInData;
  AIOT_PROC_IN_STRUCT pParaIn;
  TInputBuff(){}
};

struct TWorkingBuffer {
  AIOT_PROC_ENUM              eprocess_id = AIOT_UNKNOWN_PROC;
  TInputBuff               uinput_buffer;
  AIOT_RESULT_INFO_STRUCT soutput_buffer[2];
  ObjectDetectionOut             p_od_output_buffer[2];

  int32_t i4ResutUsageIdx = 0;
  int32_t i4ODUsageIdx = 0;
  TWorkingBuffer(){}
};

struct DInputBuff {
  AIOD_INIT_STRUCT InitInData;
  AIOD_PROC_IN_STRUCT pParaIn;
  DInputBuff(){}
};

struct DWorkingBuffer {
  AIOD_PROC_ENUM              eprocess_id = AIOD_DETECT_PROC;
  DInputBuff               uinput_buffer;
  AIOD_RESULT_INFO_STRUCT soutput_buffer[2];
  MFLOAT fTouchX_pre = 0;
  MFLOAT fTouchY_pre = 0;
  int ready = 1;
  int usage = 0;
  DWorkingBuffer(){}
};

struct pipeline_aitracking_Param;
struct pipeline_aitrackingod_Param;
struct pipeline_aitrackingot_Param;

/*******************************************************************************
*
*******************************************************************************/
class OThal {
 public:
  explicit OThal(std::string username);
  ~OThal();

  // u4ScenarioFlags : defined in
  //     mtkcam-interfaces/include/mtkcam-interfaces/
  //     thirdparty/plugin/PipelinePluginType.h
  //    CAM_DEPTH          = 0x1,
  //    CAM_MDPTZ          = 0x2,
  //    CAM_TRACKING_FOCUS = 0x4,
  //    CAM_VIDEO_MODE     = 0x8
  //
  static std::shared_ptr<OThal> createInstance(std::string username,
                                                 uint32_t u4ScenarioFlags,
                                                 uint32_t u4SensorID);
  static void destroyInstance(std::shared_ptr<OThal> obj);

  int32_t ObjectDetectionInit(DetectionInitIn *in);
  int32_t ObjectTrackingInit(TrackingInitIn *in, uint32_t i4sensor_index);

  int32_t DoObjectTracking(ObjectTrackingIn *in, ObjectTrackingOut *out);
  // gettrckingresult or call back
  int32_t SetObjectTrackingTarget(ObjectTrackingIn *in,
                                   uint64_t u8TempImage_timestamp = -1);
  int32_t DoObjectDetection(ObjectDetectionIn *in, ObjectDetectionOut *out,
                             AIOD_PROC_ENUM num = AIOD_DETECT_PROC,
                             AIOD_CATEGORY_ENUM i4ObjType = ALL);

  int32_t ObjectTrackingReset();

  const pipeline_aitracking_Param* GetTuningInfo() {
    return m_pParamFlow;
  }

 private:
  void ObjectTrackingtaskloop(void *arg);
  void ObjectDetectiontaskloop(void *arg);

  static MTKAIOT *m_pAppAIOT;
  static MTKAIOD *m_pAppAIOD;
  static int m_i4AppRefCount;

  // db
  bool mbEnableOThal = true;
  bool updateParams(uint32_t u4ScenarioFlags, uint32_t u4SensorID);
  pipeline_aitracking_Param* m_pParamFlow = nullptr;
  pipeline_aitrackingod_Param* m_pParamOD = nullptr;
  pipeline_aitrackingot_Param* m_pParamOT = nullptr;


  std::string user;
  uint32_t i4sensor_index_m = 0;
  AIOT_SOURCE_IMG_TYPE eOTimage_type = AIOT_IMG_TYPE_NUM;
  AIOD_SOURCE_IMG_TYPE eODimage_type = AIOD_IMG_TYPE_NUM;

  std::vector<std::thread> vthreads_;
  std::array<volatile int32_t, FEATURE_NUM> taskdone_;
  std::array<sem_t, FEATURE_NUM> sem_;
  std::array<bool, FEATURE_NUM> featurerunning_;

  DWorkingBuffer sDworking_buffer_;
  TWorkingBuffer sTworking_buffer_;

  void* pParaOut_T = nullptr;
  void* pParaOut_D = nullptr;

  static std::mutex g_mtxcreateinstance;

  int32_t i4TObjType = 0;
  bool bTBlockingMode = false;
  uint32_t u4TSkipInterval = 0;
  uint32_t u4TCurInterval = 0;


  ImageManagement *prImageMM = nullptr;
  uint8_t * pvMMSaveImg[3] = {nullptr, nullptr, nullptr};
  void * pvMMRepImg[3] = {nullptr, nullptr, nullptr};

  void ImageMM_create(ImageInfomation *primage_info);
  void ImageMM_release();
  void ImageMM_save(ImageInfomation *primage_info);
  void ImageMM_replace(ImageInfomation *primage_info,
                       uint64_t u8TempImage_timestamp);
  void * ImageMM_get_save(int i4Idx);
  void * ImageMM_get_replace(int i4Idx);

  uint8_t* pvOTNonBImg[3] = {nullptr, nullptr, nullptr};
  void ImageOTNonB_create(ImageInfomation *primage_info);
  void ImageOTNonB_release();
  void ImageOTNonB_copy(ImageInfomation *primage_info);
  void * ImageOTNonB_get(int i4Idx);

  // debug
  bool bODbyPass = false;
  bool mDebugLog = false;
};

#endif  // AAA_COMMON_AITRACKING_MGR_INCLUDE_OTHAL_H_
