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

///////////////////////////////////////////////////////////////////////////////
// No Warranty
// Except as may be otherwise agreed to in writing, no warranties of any
// kind, whether express or implied, are given by MTK with respect to any MTK
// Deliverables or any use thereof, and MTK Deliverables are provided on an
// "AS IS" basis.  MTK hereby expressly disclaims all such warranties,
// including any implied warranties of merchantability, non-infringement and
// fitness for a particular purpose and any warranties arising out of course
// of performance, course of dealing or usage of trade.  Parties further
// acknowledge that Company may, either presently and/or in the future,
// instruct MTK to assist it in the development and the implementation, in
// accordance with Company's designs, of certain softwares relating to
// Company's product(s) (the "Services").  Except as may be otherwise agreed
// to in writing, no warranties of any kind, whether express or implied, are
// given by MTK with respect to the Services provided, and the Services are
// provided on an "AS IS" basis.  Company further acknowledges that the
// Services may contain errors, that testing is important and Company is
// solely responsible for fully testing the Services and/or derivatives
// thereof before they are used, sublicensed or distributed.  Should there be
// any third party action brought against MTK, arising out of or relating to
// the Services, Company agree to fully indemnify and hold MTK harmless.
// If the parties mutually agree to enter into or continue a business
// relationship or other arrangement, the terms and conditions set forth
// hereunder shall remain effective and, unless explicitly stated otherwise,
// shall prevail in the event of a conflict in the terms in any agreements
// entered into between the parties.
////////////////////////////////////////////////////////////////////////////////
// Copyright (c) 2008, MediaTek Inc.
// All rights reserved.
//
// Unauthorized use, practice, perform, copy, distribution, reproduction,
// or disclosure of this information in whole or in part is prohibited.
////////////////////////////////////////////////////////////////////////////////

//! \file  AcdkMhalVC.cpp

#define LOG_TAG "AcdkMhalVC"

#include "AcdkMhalVC.h"

#include <mtkcam-interfaces/def/PriorityDefs.h>

#include <pthread.h>
#include <semaphore.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <unistd.h>
#include <vector>
#include <memory>
#include <utility>
#include "mtkcam-interfaces/utils/debug/Properties.h"

#include <AcdkCommon.h>
#include <AcdkTypes.h>
#include "AcdkCallback.h"
#include "AcdkErrCode.h"
#include "AcdkLog.h"

#define THIS_NAME "AcdkMhalVC"
#define MEDIA_PATH "/data/vendor/"

#define PTHREAD_CTRL_M (1)
#define P1_STATIC_ENQ_CNT (1)
#define _unused(x) ((void)(x))

/*******************************************************************************
 * Global variable
 *******************************************************************************/
static sem_t g_SemMainHigh, g_SemMainHighBack, g_SemMainHighEnd;
static pthread_t g_threadMainHigh;
static NSAcdkMhal::AcdkMhalVC* g_pAcdkMHalVCObj = NULL;
static acdkObserver g_acdkMhalObserver;

static MINT32 g_acdkMhalVCDebug = 0;

/*******************************************************************************
 * AcdkMhalVC
 * brif : Constructor
 *******************************************************************************/
NSAcdkMhal::AcdkMhalVC::AcdkMhalVC() {
  mAcdkMhalState = ACDK_MHAL_NONE;

  pTEST1 = NULL;
  pPipe1 = NULL;
  mEnque_cnt = 0;

  mFocusDone = MFALSE;
  mFocusSucceed = MFALSE;

  mReadyForCap = MFALSE;
  mRawPostProcSupport = MTRUE;

  memset(&mAcdkMhalPrvParam, 0, sizeof(acdkMhalPrvParam_t));

  g_pAcdkMHalVCObj = this;
  mChannelId = -1;
}

inline NSCam::EImageFormat _MapFG(NSCam::EImageFormat bayer_fmt) {
  switch (bayer_fmt) {
    case NSCam::eImgFmt_BAYER8:
      return NSCam::eImgFmt_FG_BAYER8;
    case NSCam::eImgFmt_BAYER10:
      return NSCam::eImgFmt_FG_BAYER10;
    case NSCam::eImgFmt_BAYER12:
      return NSCam::eImgFmt_FG_BAYER12;
    case NSCam::eImgFmt_BAYER14:
      return NSCam::eImgFmt_FG_BAYER14;
    default:
      break;
  }
  return NSCam::eImgFmt_UNKNOWN;
}
/*******************************************************************************
 * acdkMhalGetState
 * brif : get state of acdk mhal
 *******************************************************************************/
MVOID NSAcdkMhal::AcdkMhalVC::acdkMhalSetState(
                                NSAcdkMhal::acdkMhalState_e newState) {
  std::lock_guard<std::mutex> _l(mLock);

  ACDK_LOGD("Now(0x%04x), Next(0x%04x)", mAcdkMhalState, newState);

  if (newState == ACDK_MHAL_ERROR) {
    goto ACDK_MHAL_SET_STATE_EXIT;
  }

  switch (mAcdkMhalState) {
    case ACDK_MHAL_NONE:
      switch (newState) {
        case ACDK_MHAL_INIT:
        case ACDK_MHAL_UNINIT:
          break;
        default:
          // ACDK_ASSERT(0, "State error ACDK_MHAL_NONE");
          ACDK_LOGE("State error ACDK_MHAL_NONE");
          break;
      }
      break;
    case ACDK_MHAL_INIT:
      switch (newState) {
        case ACDK_MHAL_IDLE:
          break;
        default:
          // ACDK_ASSERT(0, "State error MHAL_CAM_INIT");
          ACDK_LOGE("State error ACDK_MHAL_INIT");
          break;
      }
      break;
    case ACDK_MHAL_IDLE:
      switch (newState) {
        case ACDK_MHAL_IDLE:
        case ACDK_MHAL_PREVIEW:
        case ACDK_MHAL_CAPTURE:
        case ACDK_MHAL_UNINIT:
          break;
        default:
          // ACDK_ASSERT(0, "State error MHAL_CAM_IDLE");
          ACDK_LOGE("State error ACDK_MHAL_IDLE");
          break;
      }
      break;
    case ACDK_MHAL_PREVIEW:
      switch (newState) {
        case ACDK_MHAL_IDLE:
        case ACDK_MHAL_PREVIEW:
        case ACDK_MHAL_PRE_CAPTURE:
        case ACDK_MHAL_PREVIEW_STOP:
          break;
        default:
          // ACDK_ASSERT(0, "State error MHAL_CAM_PREVIEW");
          ACDK_LOGE("State error ACDK_MHAL_PREVIEW");
          break;
      }
      break;
    case ACDK_MHAL_PRE_CAPTURE:
      switch (newState) {
        case ACDK_MHAL_PREVIEW_STOP:
          break;
        default:
          // ACDK_ASSERT(0, "State error MHAL_CAM_PRE_CAPTURE");
          ACDK_LOGE("State error ACDK_MHAL_PRE_CAPTURE");
          break;
      }
      break;
    case ACDK_MHAL_PREVIEW_STOP:
      switch (newState) {
        case ACDK_MHAL_IDLE:
          break;
        default:
          // ACDK_ASSERT(0, "State error ACDK_MHAL_PREVIEW_STOP");
          ACDK_LOGE("State error ACDK_MHAL_PREVIEW_STOP");
          break;
      }
      break;
    case ACDK_MHAL_CAPTURE:
      switch (newState) {
        case ACDK_MHAL_IDLE:
          break;
        default:
          // ACDK_ASSERT(0, "State error MHAL_CAM_CAPTURE");
          ACDK_LOGE("State error ACDK_MHAL_CAPTURE");
          break;
      }
      break;
    case ACDK_MHAL_ERROR:
      switch (newState) {
        case ACDK_MHAL_IDLE:
        case ACDK_MHAL_UNINIT:
          break;
        default:
          // ACDK_ASSERT(0, "State error ACDK_MHAL_ERROR");
          ACDK_LOGE("State error ACDK_MHAL_ERROR");
          break;
      }
      break;
    default:
      // ACDK_ASSERT(0, "Unknown state");
      ACDK_LOGE("Unknown state");
      break;
  }

ACDK_MHAL_SET_STATE_EXIT:

  mAcdkMhalState = newState;

  ACDK_LOGD("X, state(0x%04x)", mAcdkMhalState);
}

/*******************************************************************************
 * acdkMhalGetState
 * brif : get state of acdk mhal
 *******************************************************************************/
NSAcdkMhal::acdkMhalState_e NSAcdkMhal::AcdkMhalVC::acdkMhalGetState() {
  std::lock_guard<std::mutex> _l(mLock);
  return mAcdkMhalState;
}

/*******************************************************************************
 * acdkMhalReadyForCap
 * brif : get status of mReadyForCap falg
 *******************************************************************************/
MBOOL NSAcdkMhal::AcdkMhalVC::acdkMhalReadyForCap() {
  return mReadyForCap;
}

/*******************************************************************************
 * acdkMhalProcLoop
 * brif : preview and capture thread executing function
 *******************************************************************************/
static MVOID* acdkMhalProcLoop(MVOID* arg) {
  MINT32 const policy = SCHED_OTHER;
  MINT32 const priority = NICE_CAMERA_PASS1;
  struct sched_param sched_p;
  NSAcdkMhal::acdkMhalState_e eState;
  (void)arg;

  ::prctl(PR_SET_NAME, "acdkMhalProcLoop", 0, 0, 0);

  ::sched_getparam(0, &sched_p);
  sched_p.sched_priority = priority;
  ::sched_setscheduler(0, policy, &sched_p);
  ::sched_getparam(0, &sched_p);

  ACDK_LOGD(
      "policy:(expect, result)=(%d, %d), priority:(expect, result)=(%d, %d), "
      "tid=%d",
      policy, ::sched_getscheduler(0), priority, sched_p.sched_priority,
      ::gettid());

#if (PTHREAD_CTRL_M == 0)
  // detach thread => cannot be join
  ::pthread_detach(::pthread_self());
#endif

  eState = g_pAcdkMHalVCObj->acdkMhalGetState();

  while (eState != NSAcdkMhal::ACDK_MHAL_UNINIT) {
    ACDK_LOGD("Wait semMainHigh");
    ::sem_wait(&g_SemMainHigh);
    // wait here until someone use sem_post() to wake this semaphore up
    ACDK_LOGD("Got semMainHigh");

    eState = g_pAcdkMHalVCObj->acdkMhalGetState();

    switch (eState) {
      case NSAcdkMhal::ACDK_MHAL_PREVIEW:
        g_pAcdkMHalVCObj->acdkMhalPreviewProc();
        ::sem_post(&g_SemMainHighBack);
        break;
      case NSAcdkMhal::ACDK_MHAL_CAPTURE:
        g_pAcdkMHalVCObj->acdkMhalCaptureProc();
        break;
      case NSAcdkMhal::ACDK_MHAL_UNINIT:
        break;
      default:
        ACDK_LOGD("T.B.D");
        break;
    }

    eState = g_pAcdkMHalVCObj->acdkMhalGetState();
  }

  ::sem_post(&g_SemMainHighEnd);

  ACDK_LOGD("-");

  return NULL;
}

/*******************************************************************************
 * destroyInstanc
 * brif : destroy AcdkMhalVC object
 *******************************************************************************/
void NSAcdkMhal::AcdkMhalVC::destroyInstance() {
  g_pAcdkMHalVCObj = NULL;
  delete this;
}

/*******************************************************************************
 * acdkMhalInit
 * brif : initialize camera
 *******************************************************************************/
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalInit() {
  MINT32 err = ACDK_RETURN_NO_ERROR, r = 0;

  ACDK_LOGD("+");

  mAcdkMhalState = ACDK_MHAL_INIT;  // set state to Init state

  g_acdkMhalVCDebug = NSCam::Utils::Properties::property_get_int32(
      "vendor.camera.acdk.debug", 0);

  ACDK_LOGD("g_acdkMhalVCDebug(%d)", g_acdkMhalVCDebug);

  // ====== Init Thread for Preview and Capture ======

  // Init semphore
  ::sem_init(&g_SemMainHigh, 0, 0);
  ::sem_init(&g_SemMainHighBack, 0, 0);
  ::sem_init(&g_SemMainHighEnd, 0, 0);

// Create main thread for preview and capture
#if (PTHREAD_CTRL_M == 0)
  {
    pthread_attr_t const attr = {0,    NULL,        1024 * 1024,
                                 4096, SCHED_OTHER, NICE_CAMERA_PASS1};
    pthread_create(&g_threadMainHigh, &attr, acdkMhalProcLoop, NULL);
  }
#else
  {
    pthread_attr_t attr;
    if ((r = pthread_attr_init(&attr)) != 0) {
      ACDK_LOGE("pthread_attr_init fail: %d", r);
      return MFALSE;
    }
    if ((r = pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED)) !=
        0) {
      ACDK_LOGE("pthread_attr_setdetachstate fail: %d", r);
      return MFALSE;
    }
    if ((r = pthread_create(&g_threadMainHigh, &attr, acdkMhalProcLoop,
                            NULL)) != 0) {
      ACDK_LOGE("pthread_create fail: %d", r);
      return MFALSE;
    }
    if ((r = pthread_attr_destroy(&attr)) != 0) {
      ACDK_LOGE("pthread_attr_destroy fail: %d", r);
      return MFALSE;
    }
  }
#endif

  acdkMhalSetState(ACDK_MHAL_IDLE);

  ACDK_LOGD("-");
  return err;
}

/*******************************************************************************
 * acdkMhalUninit
 * brif : Uninitialize camera
 *******************************************************************************/
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalUninit() {
  ACDK_LOGD("+");

  // ====== Local Variable Declaration ======

  MINT32 err = ACDK_RETURN_NO_ERROR;
  NSAcdkMhal::acdkMhalState_e eState;

  // ====== Uninitialization ======

  // Check it is in the idle mode
  // If it is not, has to wait until idle
  eState = acdkMhalGetState();

  ACDK_LOGD("eState(0x%x)", eState);

  if (eState != ACDK_MHAL_NONE) {
    if ((eState != ACDK_MHAL_IDLE) && (eState != ACDK_MHAL_ERROR)) {
      ACDK_LOGD("Camera is not in the idle state");
      if (eState & ACDK_MHAL_PREVIEW_MASK) {
        err = acdkMhalPreviewStop();

        if (err != ACDK_RETURN_NO_ERROR) {
          ACDK_LOGE("acdkMhalPreviewStop fail(0x%x)", err);
        }
      } else if (eState & ACDK_MHAL_CAPTURE_MASK) {
        err = acdkMhalCaptureStop();

        if (err != ACDK_RETURN_NO_ERROR) {
          ACDK_LOGE("acdkMhalCaptureStop fail(0x%x)", err);
        }
      }

      // Polling until idle
      while (eState != ACDK_MHAL_IDLE) {
        // Wait 10 ms per time
        usleep(10000);
        eState = acdkMhalGetState();
      }
      ACDK_LOGD("Now camera is in the idle state");
    }

    acdkMhalSetState(ACDK_MHAL_UNINIT);

    ACDK_LOGD("post g_SemMainHigh");
    ::sem_post(&g_SemMainHigh);

    ACDK_LOGD("wait for g_SemMainHighEnd");

    ::sem_wait(&g_SemMainHighEnd);

    ACDK_LOGD("got g_SemMainHighEnd");

    mAcdkMhalState = ACDK_MHAL_NONE;
  } else {
    acdkMhalSetState(ACDK_MHAL_NONE);
  }

  ACDK_LOGD("-");
  return err;
}

/*******************************************************************************
 * acdkMhalCBHandle
 * brif : callback handler
 *******************************************************************************/
MVOID NSAcdkMhal::AcdkMhalVC::acdkMhalCBHandle(MUINT32 a_type,
                                   MUINT8* a_addr) {
  ACDK_LOGD_DYN(g_acdkMhalVCDebug, "+");

  if (!g_acdkMhalObserver) {
    ACDK_LOGE("callback is NULL");
  }

  // Callback to upper layer
  g_acdkMhalObserver.notify(a_type, a_addr);
}

/*******************************************************************************
 * acdkMhal3ASetParm
 * brif : set 3A parameter
 *******************************************************************************/
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhal3ASetParam(MINT32 devID,
                                                    MUINT8 IsFactory) {
  (void)IsFactory;

  ACDK_LOGD("devID(%d)", devID);

  return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
 * acdkMhalPreviewStart
 * brif : Start preview
 *******************************************************************************/
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalPreviewStart(MVOID* a_pBuffIn,
  MUINT32 &mGetCheckSumValue, MUINT32 &sizeimage, MUINT32 &stride) {
  MINT32 err = ACDK_RETURN_NO_ERROR;
  vector<NSCam::IHalSensor::ConfigParam> vSensorCfg;

  int capture_num = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.acdk.capnum", 10);
  int default_shutter = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.acdk.shutter", 10000);
  int default_gain = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.acdk.gain", 1147 * 4);
  int default_sensorScen = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.acdk.sensorscen",
    SENSOR_SCENARIO_ID_NORMAL_CAPTURE);
  struct SALVideoNodeInfo imgoInfo;
  std::vector<struct SALVideoNodeInfo> streamInfos;
  struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

  memcpy(&mAcdkMhalPrvParam, a_pBuffIn, sizeof(acdkMhalPrvParam_t));

  pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                           // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;

  switch (mAcdkMhalPrvParam.sensorDev) {
  case NSCam::SENSOR_DEV_MAIN:
    pPipe1 = new PipeDepolymemt(PIPE_SENSOR1);
    pPipe1->sensorInfo.id = MAIN_CAM;
    break;
  case NSCam::SENSOR_DEV_SUB:
    pPipe1 = new PipeDepolymemt(PIPE_SENSOR2);
    pPipe1->sensorInfo.id = SUB_CAM;
    break;
  case NSCam::SENSOR_DEV_MAIN_2:
    pPipe1 = new PipeDepolymemt(PIPE_SENSOR3);
    pPipe1->sensorInfo.id = MAIN2_CAM;
    break;
  case NSCam::SENSOR_DEV_MAIN_3:
    pPipe1 = new PipeDepolymemt(PIPE_SENSOR5);
    pPipe1->sensorInfo.id = MAIN3_CAM;
    break;
  case NSCam::SENSOR_DEV_MAIN_4:
    pPipe1 = new PipeDepolymemt(PIPE_SENSOR7);
    pPipe1->sensorInfo.id = MAIN4_CAM;
    break;
  default:
    ACDK_LOGD("Unknown DevID(%d)", mAcdkMhalPrvParam.sensorDev);
    break;
  }
  ACDK_LOGD("pPipe1 sensorID(0x%x)", pPipe1->sensorInfo.id);

  imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
  imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
  imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
  imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
  imgoInfo.stride = 0;
  imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
  imgoInfo.pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10;
  imgoInfo.request_fd = 0;
  imgoInfo.channelId = CHANNEL_ID_IMG0;
  imgoInfo.subdevId = -1;
  mChannelId = CHANNEL_ID_IMG0;
  streamInfos.push_back(imgoInfo);

  pTEST1->Int(1);  // do one time only
  pTEST1->mSensorMode = NORMAL;
  pTEST1->m_num_buffers = OVERLAY_BUFFER_CNT;
  pTEST1->m_capture_num = capture_num;
  pTEST1->hasdumpbuf = 1;

  pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
  pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
  pPipe1->sensorInfo.sensorMode = NORMAL;
  pPipe1->sensorInfo.sensorScenario = default_sensorScen;

  pTEST1->ConfigPipe(pPipe1, streamInfos);
  pTEST1->ConfigSensor(pPipe1);

  // get sensor test pattern checksum value
  err = mAcdkMhalPrvParam.pHalSensorObj->
          sendCommand(mAcdkMhalPrvParam.sensorDev,
            NSCam::SENSOR_CMD_GET_TEST_PATTERN_CHECKSUM_VALUE,
            (MINTPTR)&mGetCheckSumValue, 0, 0);
  ACDK_LOGD("Checksum value(0x%x)", mGetCheckSumValue);
  if (err != ACDK_RETURN_NO_ERROR) {
      ACDK_LOGE("SENSOR_CMD_GET_TEST_PATTERN_CHECKSUM_VALUE fail(0x%x)", err);
      err = ACDK_RETURN_API_FAIL;
      goto acdkMhalPreviewStart_Exit;
  }

  pTEST1->InitIon();
  pTEST1->ConfigStreamBuffer(pPipe1);
  pTEST1->AllocateStreamBuffers(pPipe1);
  pTEST1->SetupStreamBuffer(pPipe1);
  pTEST1->AllocateRequestFDs();
  pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

  if (pPipe1->m_node_infos.size() != 1) {
    ACDK_LOGE("unexpect node_info num(%lu)", pPipe1->m_node_infos.size());
    sizeimage = 0;
    err = ACDK_RETURN_API_FAIL;
    goto acdkMhalPreviewStart_Exit;
  } else {
    SALVideoNodeInfo queried_imgoinfo = pPipe1->m_node_infos[0];
    stride = queried_imgoinfo.stride;
    sizeimage = stride * queried_imgoinfo.height;
  }

  for (int i = 0; i < MAX_EXPOSURE_NUM; i++)
    exp_table[i] = {};
  exp_table[L_EXPOSURE].shutter = default_shutter;
  exp_table[L_EXPOSURE].gain = default_gain;
  pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                          exp_table, IMMEDIATEMODE);

  pTEST1->StreamOn(pPipe1);

  if (mAcdkMhalPrvParam.testPatternEn) {
    MINT32 u32Enable = 2;
    err = mAcdkMhalPrvParam.pHalSensorObj->sendCommand(
        mAcdkMhalPrvParam.sensorID, NSCam::SENSOR_CMD_SET_TEST_PATTERN_OUTPUT,
        (MUINTPTR)&u32Enable, 0, 0);
    if (err != ACDK_RETURN_NO_ERROR) {
      ACDK_LOGE("Set test pattern output failed(%d)", err);
      goto acdkMhalPreviewStart_Exit;
    }
  }

  for (int i = 0; i < pTEST1->m_num_buffers; i++) {
    for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
      exp_table[j] = {};
    exp_table[L_EXPOSURE].shutter =
      default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
          exp_table[L_EXPOSURE].gain =
      default_gain + (default_gain / pTEST1->m_capture_num) * i;

    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, NORMALMODE);
    pTEST1->QueBuf(pPipe1);
    pTEST1->QueueRequestFD();
  }

  g_acdkMhalObserver = mAcdkMhalPrvParam.acdkMainObserver;

  acdkMhalSetState(ACDK_MHAL_PREVIEW);

  ::sem_post(&g_SemMainHigh);

acdkMhalPreviewStart_Exit:

  ACDK_LOGD("-");
  return err;
}

/*******************************************************************************
 * acdkMhalPreviewStop
 * brif : stop preview
 *******************************************************************************/
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalPreviewStop() {
  ACDK_LOGD("+");

  // ====== Local Variable Declaration ======

  MINT32 err = ACDK_RETURN_NO_ERROR;
  NSAcdkMhal::acdkMhalState_e state = acdkMhalGetState();

  // ====== Check State ======

  // check AcdkMhal state
  ACDK_LOGD("state(%d)", state);
  if (state == ACDK_MHAL_IDLE) {
    ACDK_LOGD("is in IDLE state");
    return err;
  } else if (state != ACDK_MHAL_PREVIEW_STOP) {
    if (state & ACDK_MHAL_PREVIEW_MASK) {
      acdkMhalSetState(ACDK_MHAL_PREVIEW_STOP);
    } else if (state == ACDK_MHAL_PRE_CAPTURE) {
      // In preCapture, has to wait 3A ready flag
      ACDK_LOGD("it is ACDK_MHAL_PRE_CAPTURE state");
      acdkMhalSetState(ACDK_MHAL_PREVIEW_STOP);
    } else if (state == ACDK_MHAL_CAPTURE) {
      // It is in capture flow now, preview has been already stopped
      ACDK_LOGD("it is ACDK_MHAL_CAPTURE state");
      state = acdkMhalGetState();
      while (state == ACDK_MHAL_CAPTURE) {
        usleep(20);
        state = acdkMhalGetState();
      }

      acdkMhalSetState(ACDK_MHAL_IDLE);
    } else {
      // Unknown
      ACDK_LOGE("un know state(%d)", state);
    }
  }

  ACDK_LOGD("Wait g_SemMainHighBack");

  ::sem_wait(&g_SemMainHighBack);

  ACDK_LOGD("Got g_SemMainHighBack");

  pTEST1->StreamOff(pPipe1);

  pTEST1->FreeStreamBuffers(pPipe1);
  pTEST1->CloseRequestFDs();

  pTEST1->CloseMediadev();
  pTEST1->UnInitIon();
  pTEST1->Deint();
  pTEST1->TimerStop();

  delete pPipe1;
  pPipe1 = NULL;
  delete pTEST1;
  pTEST1 = NULL;

  memset(&mAcdkMhalPrvParam, 0, sizeof(acdkMhalPrvParam_t));

  acdkMhalSetState(ACDK_MHAL_IDLE);

  ACDK_LOGD("-");

  return err;
}

/*******************************************************************************
 * acdkMhalPreCapture
 * brif : change ACDK mhal state to preCapture
 *******************************************************************************/
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalPreCapture() {
  ACDK_LOGD("+");

  MINT32 err = ACDK_RETURN_NO_ERROR;

  // ====== Change State ======

  acdkMhalSetState(ACDK_MHAL_PRE_CAPTURE);

  ACDK_LOGD("-");

  return err;
}

/*******************************************************************************
 * acdkMhalCaptureStart
 * brif : init capture
 *******************************************************************************/
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalCaptureStart(MVOID* a_pBuffIn) {
  (void)a_pBuffIn;

  ACDK_LOGD("+");

  mFocusDone = MTRUE;
  mFocusSucceed = MTRUE;

  return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
 * acdkMhalCaptureStop
 * brif : stop capture
 *******************************************************************************/
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalCaptureStop() {
  ACDK_LOGD("+");

  mReadyForCap = MFALSE;
  mFocusDone = MFALSE;

  ACDK_LOGD("-");
  return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
 * acdkMhalPreviewProc
 * brif : handle flow control of preview
 *******************************************************************************/
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalPreviewProc() {
#if 1
  unsigned int* imgo_virAddr[OVERLAY_BUFFER_CNT] = {NULL};
  unsigned int *dispo_virAddr, *dispo_phyAddr, *imgo_virA, *imgo_phyA;
  MUINT32 frameCount = 0;
  MUINT32 dumpEnable = 0, i = 0;
  MBOOL isPreCap = MFALSE;
  int capture_num = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.acdk.capnum", 10);
  int default_shutter = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.acdk.shutter", 10000);
  int default_gain = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.acdk.gain", 1147 * 4);
  int default_sensorScen = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.acdk.sensorscen",
    SENSOR_SCENARIO_ID_NORMAL_CAPTURE);
  struct mtk_cam_uapi_meta_camsv_stats_0 *sv_stats0;
  struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

  dumpEnable = NSCam::Utils::Properties::property_get_int32(
      "vendor.camera.acdkdump.enable", 0);

  ACDK_LOGD("+");

  while ((acdkMhalGetState() & ACDK_MHAL_PREVIEW_MASK) ||
         (ACDK_MHAL_PRE_CAPTURE == acdkMhalGetState())) {
    /* In PreCapture State Or Not
     * 3A need at least 3 frame to change  preview mode to capture mdoe
     */
    ACDK_LOGD("test0");
    if (ACDK_MHAL_PRE_CAPTURE == acdkMhalGetState() && isPreCap == MFALSE &&
        frameCount > 2) {
      ACDK_LOGD("in precapture state");

      isPreCap = MTRUE;
    }

    buf_pair_vec idx_vec;
    idx_vec = pTEST1->DeqBuf(pPipe1);
    if (idx_vec.size() != 0) {
      void* vaddr = NULL;

      ACDK_LOGD("UT:info.channelId(%d)", idx_vec[0].first->channelId);
      ACDK_LOGD("UT:va(%p)", idx_vec[0].first->mapped[0]);
      vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                        mChannelId);
      if (vaddr != NULL)
        LOGD("vaddr:%p\n", vaddr);
      pTEST1->UpdateRequestFDs(idx_vec);

      /* real image size which exclude sv header */
      imgo_virAddr[0] =
          reinterpret_cast<unsigned int*>(vaddr);
      ACDK_LOGD("imgo_virAddr(%p)", (void*)imgo_virAddr[i]);

      imgo_virA = imgo_virAddr[0];

      acdkMhalCBHandle(ACDK_CB_PREVIEW,
                        reinterpret_cast<MUINT8*>(imgo_virA));
    }

    if (dumpEnable == 1 || dumpEnable == 3) {
      char szFileName[256];
      MINT32 i4WriteCnt = 0;
      FILE* pFp = NULL;
      int strCnt = 0;

      ACDK_LOGD("prv VA(%p)", reinterpret_cast<MUINT8*>(imgo_virAddr[0]));

      strCnt = snprintf(szFileName, sizeof(szFileName),
                          "%s/acdkPrv1_%d.raw", MEDIA_PATH, frameCount);
      if (strCnt <= 0) {
        ACDK_LOGE("snprintf error");
        return ACDK_RETURN_NULL_OBJ;
      }
      pFp = fopen(szFileName, "wb");

      if (NULL == pFp) {
        ACDK_LOGE("Can't open file to save image");
      } else {
        MUINT8* pVirBufin =
          reinterpret_cast<MUINT8*>(imgo_virAddr[0]);

        SALVideoNodeInfo queried_imgoinfo = pPipe1->m_node_infos[0];
        MUINT32 sizeimage = queried_imgoinfo.stride * queried_imgoinfo.height;

        i4WriteCnt =
            fwrite(pVirBufin, 1, sizeimage, pFp);
        if (i4WriteCnt <= 0) {
          ACDK_LOGE("[Error] %s: fwrite failed\n", __func__);
        }

        if (fflush(pFp)) {
          ACDK_LOGE("[Error] %s: fflush failed\n", __func__);
        }

        if (0 != fsync(fileno(pFp))) {
          ACDK_LOGE("fync fail");
          if (fclose(pFp)) {
            ACDK_LOGE("[Error] %s: fclose failed\n", __func__);
          }
          return ACDK_RETURN_NULL_OBJ;
        }

        ACDK_LOGD("Save image: %s", szFileName);

        if (fclose(pFp)) {
          ACDK_LOGE("[Error] %s: fclose failed\n", __func__);
        }
      }
    }

    frameCount++;
    ACDK_LOGD("frameCount: %d", frameCount);

    /*
     *  PASS1 enque buffer, could be moved to another enque thread
     */
    do {
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter = default_shutter +
        (default_shutter / pTEST1->m_capture_num) * mEnque_cnt;
      exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * mEnque_cnt;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
      mEnque_cnt++;
      ACDK_LOGD("mEnque_cnt = %d", mEnque_cnt);
    } while (0);

    /*
     *  Ready for Capture Or Not
     */

    if (isPreCap == MTRUE) {
      mReadyForCap = MTRUE;
    }
  }

  ACDK_LOGD("-");
#endif
  return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
 * acdkMhalCaptureProc
 * brif : handle flow control of capture
 *******************************************************************************/
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalCaptureProc() {
  return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
 * doNotifyCb
 *******************************************************************************/
void NSAcdkMhal::AcdkMhalVC::doNotifyCb(int32_t _msgType,
                            int32_t _ext1,
                            int32_t _ext2,
                            int32_t _ext3) {
  (void)_ext2;
  (void)_ext3;
  ACDK_LOGD("_msgType(%d),_ext1(%d)", _msgType, _ext1);
}

/*******************************************************************************
 * doDataCb
 *******************************************************************************/
void NSAcdkMhal::AcdkMhalVC::doDataCb(int32_t _msgType, void* _data,
                                        uint32_t _size) {
  (void)_msgType;
  (void)_data;
  (void)_size;
}
