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
#include "AcdkSurfaceView.h"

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
NSAcdkMhal::AcdkMhalVC::AcdkMhalVC() : mu4SensorDelay(0), mImgoRtbc()
                                        , mWrotoBufCtl() {
  mAcdkMhalState = ACDK_MHAL_NONE;

  m_pipeMgr = NULL;
  m_sensorPipeMgr = NULL;
  m_sensorPipe = NULL;

  mFocusDone = MFALSE;
  mFocusSucceed = MFALSE;

  mReadyForCap = MFALSE;
  mRawPostProcSupport = MTRUE;

  memset(&mAcdkMhalPrvParam, 0, sizeof(acdkMhalPrvParam_t));

  g_pAcdkMHalVCObj = this;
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
                                   MUINT8* a_addr1,
                                   MUINT8* a_addr2,
                                   MUINT32 const a_dataSize) {
  ACDK_LOGD_DYN(g_acdkMhalVCDebug, "+");

  if (!g_acdkMhalObserver) {
    ACDK_LOGE("callback is NULL");
  }

  // Callback to upper layer
  g_acdkMhalObserver.notify(a_type, a_addr1, a_addr2, a_dataSize);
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
MINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalPreviewStart(MVOID* a_pBuffIn) {
  MINT32 err = ACDK_RETURN_NO_ERROR;
  MUINT32 bufStridesInBytes[3] = {0, 0, 0};
  vector<NSCam::IHalSensor::ConfigParam> vSensorCfg;
  MUINT32 mSensorFormatOrder = 0;

  int32_t status =
    (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR;
  NSCam::camsys::pipemgr::isp7::IPipeMgr::PipelineDeployStatus configureStatus;

  m_pipeMgr = NSCam::camsys::pipemgr::isp7::IPipeMgr::getInstance();

  std::shared_ptr<NSCam::camsys::pipemgr::isp7::ICamsysDeployment> camsysDeploy;
  std::shared_ptr<NSCam::camsys::pipemgr::isp7::ICamsysDeployment>
    resultCamsysDeploy;
  std::shared_ptr<NSCam::camsys::pipemgr::isp7::IPipelineDeployment>
    pipelineDeploy;
  std::shared_ptr<NSCam::camsys::pipemgr::isp7::ICamsysDeployment>
    configCamsysDeploy;
  std::shared_ptr<NSCam::camsys::pipemgr::isp7::IPipelineDeployment>
                                                          configPipelineDeploy;

  std::vector<NSCam::camsys::pipemgr::isp7::StreamInfo> streamInfos;
  NSCam::camsys::pipemgr::isp7::StreamInfo imgoInfo;
  NSCam::camsys::pipemgr::isp7::EngineType engineType;

  ACDK_LOGD("+");

  if (acdkMhalGetState() != ACDK_MHAL_IDLE)
    ACDK_LOGE("[acdkMhalPreviewStart] Camera State is not IDLE");

  memcpy(&mAcdkMhalPrvParam, a_pBuffIn, sizeof(acdkMhalPrvParam_t));
  mSensorFormatOrder = mAcdkMhalPrvParam.sensorColorOrder;

  for (int i = 0; i < OVERLAY_BUFFER_CNT; ++i) {
    ACDK_LOGD("imgImemBuf  : virAddr[%d]=0x%zx", i,
              mAcdkMhalPrvParam.imgImemBuf[i].virtAddr);
    ACDK_LOGD("dispImemBuf : virAddr[%d]=0x%zx", i,
              mAcdkMhalPrvParam.dispImemBuf[i].virtAddr);
    struct NSCam::camsys::pipemgr::isp7::DataInfo imgoData = {
        .id = NSCam::camsys::pipemgr::isp7::NODE_ID_SV_MAIN_STREAM,
        .channelId = NSCam::camsys::pipemgr::isp7::CHANNEL_ID_IMG0,
        .fd = mAcdkMhalPrvParam.imgImemBuf[i].memID,
    };
    m_job[i].node_data.push_back(imgoData);
  }

  /* PASS1 */
  mu4SensorDelay = mAcdkMhalPrvParam.mu4SensorDelay;

  std::shared_ptr<NSCam::camsys::pipemgr::isp7::ICamsysDeploymentBuilder>
    camsysDeployBuilder =
      NSCam::camsys::pipemgr::isp7::
          IPipeMgr::getInstance()->getDeploymentBuilder();

  engineType = NSCam::camsys::pipemgr::isp7::CAMSV;

  for (NSCam::camsys::pipemgr::isp7::StreamInfo& info :
                                              mAcdkMhalPrvParam.streamInfos) {
    switch (info.nodeId) {
      case NSCam::camsys::pipemgr::isp7::NODE_ID_SV_MAIN_STREAM:
        ACDK_LOGD("imgoInfo.size.w: %u", info.size.w);
        ACDK_LOGD("imgoInfo.size.h: %u", info.size.h);
        ACDK_LOGD("imgoInfo.imageFormat: %u", info.imageFormat);
        ACDK_LOGD("imgoInfo.rawFormat: %u", info.rawFormat);
        ACDK_LOGD("imgoInfo.stride: %u", info.stride);
        ACDK_LOGD("imgoInfo.sizeImage: %u", info.sizeImage);
        break;
      default:
        break;
    }
  }

  ACDK_LOGD("sensorInfo.size.w: %d", mAcdkMhalPrvParam.sensorInfo.size.w);
  ACDK_LOGD("sensorInfo.size.h: %d", mAcdkMhalPrvParam.sensorInfo.size.h);
  ACDK_LOGD("sensorInfo.sensorMode: %d",
            mAcdkMhalPrvParam.sensorInfo.sensorMode);

  configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
  configPipelineDeploy =
      configCamsysDeploy->getPipeline(mAcdkMhalPrvParam.sensorInfo.id,
                                 NSCam::camsys::pipemgr::isp7::CHANNEL_ID_IMG0);

  configPipelineDeploy->setSensor(mAcdkMhalPrvParam.sensorInfo);
  configPipelineDeploy->setStream(mAcdkMhalPrvParam.streamInfos);
  configPipelineDeploy->setEngine(engineType);  // CAMSV
  configPipelineDeploy->setChannelId(
    NSCam::camsys::pipemgr::isp7::CHANNEL_ID_IMG0);

  // acquire request
  m_license = m_pipeMgr->acquire();
  if (m_license == nullptr) {
    ACDK_LOGE("acquire request license error");
    // PECT_EQ(status, (int32_t)NSCam::camsys::pipemgr::EPipeMgr::NO_ERROR)
    //        << "acquire request license error";
    goto acdkMhalPreviewStart_Exit;
  }

  configureStatus = m_pipeMgr->configure(configCamsysDeploy, m_license);
  status = std::get<2>(configureStatus.begin()->second);
  if (status != (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR) {
    ACDK_LOGE("NpipeMgr->configure fail");
    goto acdkMhalPreviewStart_Exit;
  }

  m_sensorPipeMgr = m_pipeMgr->getSensorPipeProvider();

  // create sensor pipe
  m_sensorPipe =
      m_sensorPipeMgr->createSensorPipe(mAcdkMhalPrvParam.sensorInfo.id);
  if (m_sensorPipe == NULL) {
    ACDK_LOGE("create sensor pipe fail, sensorInfo.id: %d",
              mAcdkMhalPrvParam.sensorInfo.id);
    goto acdkMhalPreviewStart_Exit;
  }

  ACDK_LOGD("sensorCfg %dx%d, sce %d, bypass %d, con %d, hdr %d, fps %d",
            mAcdkMhalPrvParam.sensorConfigParam[0].crop.w,
            mAcdkMhalPrvParam.sensorConfigParam[0].crop.h,
            mAcdkMhalPrvParam.sensorConfigParam[0].scenarioId,
            mAcdkMhalPrvParam.sensorConfigParam[0].isBypassScenario,
            mAcdkMhalPrvParam.sensorConfigParam[0].isContinuous,
            mAcdkMhalPrvParam.sensorConfigParam[0].HDRMode,
            mAcdkMhalPrvParam.sensorConfigParam[0].framerate);

  status = m_sensorPipe->start();
  if (status < (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR) {
    ACDK_LOGE("m_sensorPipe->start fail");
  }

  /* enque PASS1 buffer */
  for (MINT32 i = 0; i < OVERLAY_BUFFER_CNT; ++i) {
    do {  // IMGO
      mImgoRtbc.mvBuffer.push_back(
          (MUINTPTR)mAcdkMhalPrvParam.imgImemBuf[i].virtAddr);

      if (i < P1_STATIC_ENQ_CNT) {
        mImgoRtbc.mEnqCount++;
      }
    } while (0);

    if (i < P1_STATIC_ENQ_CNT) {
      /* Enqueue buffers */
      // enqueue
      // ASSERT_GT(imgoFdPool.size(), 0) <<
      //     "imgo buffer fd pool is empty";
      ACDK_LOGD("mAcdkMhalPrvParam.imgImemBuf[%d].memID = %d", i,
                mAcdkMhalPrvParam.imgImemBuf[i].memID);

      status = m_sensorPipe->enque(m_job[i], std::move(m_license));
      if (status != (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR) {
        ACDK_LOGE("m_sensorPipe->enque fail");
        goto acdkMhalPreviewStart_Exit;
      }
    }
  }

  if (NSCam::eImgFmt_YUY2 == (NSCam::EImageFormat)mAcdkMhalPrvParam
                                                        .frmParam.frmFormat) {
    bufStridesInBytes[0] = mAcdkMhalPrvParam.frmParam.w * 2;
    bufStridesInBytes[1] = 0;  // mAcdkMhalPrvParam.frmParam.stride[1];
    bufStridesInBytes[2] = 0;  // mAcdkMhalPrvParam.frmParam.stride[2];
  } else if ((NSCam::eImgFmt_BGRA8888 ==
              (NSCam::EImageFormat)mAcdkMhalPrvParam.frmParam.frmFormat) ||
             (NSCam::eImgFmt_RGBX8888 ==
              (NSCam::EImageFormat)mAcdkMhalPrvParam.frmParam.frmFormat) ||
             (NSCam::eImgFmt_RGBA8888 ==
              (NSCam::EImageFormat)mAcdkMhalPrvParam.frmParam.frmFormat) ||
             (NSCam::eImgFmt_ARGB8888 ==
              (NSCam::EImageFormat)mAcdkMhalPrvParam.frmParam.frmFormat)) {
    bufStridesInBytes[0] = mAcdkMhalPrvParam.frmParam.w * 4;
    bufStridesInBytes[1] = 0;
    bufStridesInBytes[2] = 0;
  }

  do {
    mWrotoBufCtl.mvBuffer.push_back(
        (MUINTPTR)mAcdkMhalPrvParam.dispImemBuf[0].virtAddr);
  } while (0);

  if (mAcdkMhalPrvParam.testPatternEn) {
    MINT32 u32Enable = 2;
    err = mAcdkMhalPrvParam.pHalSensorObj->sendCommand(
        mAcdkMhalPrvParam.sensorID, NSCam::SENSOR_CMD_SET_TEST_PATTERN_OUTPUT,
        (MUINTPTR)&u32Enable, 0, 0);
  }

  g_acdkMhalObserver = mAcdkMhalPrvParam.acdkMainObserver;

  acdkMhalSetState(ACDK_MHAL_PREVIEW);

  ::sem_post(&g_SemMainHigh);

acdkMhalPreviewStart_Exit:

  if (err != ACDK_RETURN_NO_ERROR) {
    if (m_sensorPipeMgr != NULL) {
      ACDK_LOGE("release m_sensorPipeMgr");
      m_sensorPipeMgr->destroySensorPipe(mAcdkMhalPrvParam.sensorIndex);
      m_sensorPipeMgr = NULL;
    }
  }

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

  if (m_sensorPipe->stop() != ACDK_RETURN_NO_ERROR) {
    err = ACDK_RETURN_API_FAIL;
    ACDK_LOGE("m_sensorPipe->stop()->stop() fail");
  }
  m_sensorPipeMgr->destroySensorPipe(mAcdkMhalPrvParam.sensorIndex);
  m_sensorPipeMgr = NULL;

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
  MUINTPTR imgo_virAddr[OVERLAY_BUFFER_CNT] = {0};
  MUINTPTR imgo_phyAddr[OVERLAY_BUFFER_CNT] = {0};
  MUINTPTR dispo_virAddr, dispo_phyAddr, imgo_virA, imgo_phyA;
  MUINT32 delayframecnt = 0, frameCount = 0;
  MUINT32 dumpEnable = 0, i = 0;
  MBOOL isPreCap = MFALSE;
  int32_t status = (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR;
  struct mtk_cam_uapi_meta_camsv_stats_0 *sv_stats0;

  dumpEnable = NSCam::Utils::Properties::property_get_int32(
      "vendor.camera.acdkdump.enable", 0);

  sv_stats0 = reinterpret_cast<struct mtk_cam_uapi_meta_camsv_stats_0 *>(
    mAcdkMhalPrvParam.imgImemBuf[mImgoRtbc.mDeqCount].virtAddr);

  ACDK_LOGD("+");

  while ((acdkMhalGetState() & ACDK_MHAL_PREVIEW_MASK) ||
         (ACDK_MHAL_PRE_CAPTURE == acdkMhalGetState())) {
    /* In PreCapture State Or Not
     * 3A need at least 3 frame to change  preview mode to capture mdoe
     */
    if (ACDK_MHAL_PRE_CAPTURE == acdkMhalGetState() && isPreCap == MFALSE &&
        frameCount > 2) {
      ACDK_LOGD("in precapture state");

      isPreCap = MTRUE;
    }

    ACDK_LOGD("mAcdkMhalPrvParam.imgImemBuf[%d].memID=%d", mImgoRtbc.mDeqCount,
              mAcdkMhalPrvParam.imgImemBuf[mImgoRtbc.mDeqCount].memID);

    status = m_sensorPipe->deque(m_job[mImgoRtbc.mDeqCount]);
    if (status < (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR) {
      ACDK_LOGE("deque fail");
      continue;
    }

    imgo_virAddr[0] =
        mAcdkMhalPrvParam.imgImemBuf[mImgoRtbc.mDeqCount].virtAddr +
        sv_stats0->pd_stats.pdo_buf.offset;
    imgo_phyAddr[0] =
        mAcdkMhalPrvParam.imgImemBuf[mImgoRtbc.mDeqCount].phyAddr +
        sv_stats0->pd_stats.pdo_buf.offset;

    ACDK_LOGD("imgo_virAddr(%p) imgo_phyAddr(x%zx) offset(%d)",
      (void*)imgo_virAddr[i], imgo_phyAddr[i],
      sv_stats0->pd_stats.pdo_buf.offset);

    mImgoRtbc.mDeqCount = (mImgoRtbc.mDeqCount + 1) % OVERLAY_BUFFER_CNT;
    imgo_virA = imgo_virAddr[0];
    imgo_phyA = imgo_phyAddr[0];

    if (dumpEnable == 1 || dumpEnable == 3) {
      char szFileName[256];
      MINT32 i4WriteCnt = 0;
      FILE* pFp = NULL;
      int strCnt = 0;
      unsigned int offset = sv_stats0->pd_stats.pdo_buf.offset;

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
          reinterpret_cast<MUINT8*>((imgo_virAddr[0] + offset));

        i4WriteCnt =
            fwrite(pVirBufin, 1,
              sv_stats0->pd_stats.stride *
              sv_stats0->pd_stats.stats_src.height, pFp);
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

    dispo_virAddr = mAcdkMhalPrvParam.dispImemBuf[0].virtAddr;
    // pIbuf->getBufVA(0);
    dispo_phyAddr = mAcdkMhalPrvParam.dispImemBuf[0].phyAddr;
    // pIbuf->getBufPA(0);

    memset(reinterpret_cast<MUINT8*>(mAcdkMhalPrvParam.dispImemBuf[0].virtAddr),
            0xFF, mAcdkMhalPrvParam.dispImemBuf[0].size);
    ACDK_LOGD("pass2 bypass, fill 0xFF size %d",
              mAcdkMhalPrvParam.dispImemBuf[0].size);
    ACDK_LOGD("dispo_virAddr(x%zx) dispo_phyAddr(x%zx)", dispo_virAddr,
              dispo_phyAddr);

    ACDK_LOGD_DYN(g_acdkMhalVCDebug, "dispo_virAddr(0x%p),dispo_phyAddr(0x%p)",
                  reinterpret_cast<MUINT8*>(dispo_virAddr),
                  reinterpret_cast<MUINT8*>(dispo_phyAddr));
#if 1
    if (delayframecnt >= mu4SensorDelay) {
      acdkMhalCBHandle(ACDK_CB_PREVIEW,
                        reinterpret_cast<MUINT8*>(dispo_virAddr),
                        reinterpret_cast<MUINT8*>(imgo_virA));
    } else {
      delayframecnt++;
    }
#else
    acdkMhalCBHandle(ACDK_CB_PREVIEW, reinterpret_cast<MUINT8*>(dispo_virAddr),
                     reinterpret_cast<MUINT8*>(imgo_virA));
    mReadyForCap = MTRUE;
    break;
#endif

    ACDK_LOGD("mImgoRtbc.mEnqCount = %d", mImgoRtbc.mEnqCount);
    ACDK_LOGD("mImgoRtbc.mDeqCount = %d", mImgoRtbc.mDeqCount);
    /*
     *  PASS1 enque buffer, could be moved to another enque thread
     */
    do {
      ACDK_LOGD("waitSof");
      /* SOF event waiting */
      // listen to event
      NSCam::camsys::pipemgr::isp7::SofEvent event;
      int64_t msg = 0;
      status = m_sensorPipe->waitSof(msg, event);
      if (status != true) {
        ACDK_LOGE("listen to event fail");
        // return;
      }
      ACDK_LOGD("waitSof success");
      /* Get newly acquired RequestLicense from SOF event */
      m_license = m_pipeMgr->acquire();

      // SensorPipeJob* m_job = new SensorPipeJob(m_round);

      /* Enqueue buffers */
      ACDK_LOGD("mAcdkMhalPrvParam.imgImemBuf[%d].memID=%d",
                mImgoRtbc.mEnqCount,
                mAcdkMhalPrvParam.imgImemBuf[mImgoRtbc.mEnqCount].memID);

      for (auto& data : m_job[mImgoRtbc.mDeqCount].node_data) {
        data.frame_done = NSCam::camsys::pipemgr::isp7::FRAME_UNDONE;
      }
      status = m_sensorPipe->enque(m_job[mImgoRtbc.mEnqCount],
                                   std::move(m_license));
      if (status == (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR) {
        mImgoRtbc.mEnqCount = (mImgoRtbc.mEnqCount + 1) % OVERLAY_BUFFER_CNT;
      } else {
        ACDK_LOGE("enque fail");
      }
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
 *
 *******************************************************************************/
MUINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalGetShutTime() {
  return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
 *
 *******************************************************************************/
MVOID NSAcdkMhal::AcdkMhalVC::acdkMhalSetShutTime(MUINT32 a_time) {
  (void)a_time;
}

/*******************************************************************************
 *
 *******************************************************************************/
MUINT32 NSAcdkMhal::AcdkMhalVC::acdkMhalGetAFInfo() {
  MUINT32 u32AFInfo;

  ACDK_LOGD("acdkMhalGetAFInfo");
  u32AFInfo = g_pAcdkMHalVCObj->mFocusSucceed;

  return u32AFInfo;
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
