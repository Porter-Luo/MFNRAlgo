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
 * MediaTek Inc. (C) 2017. All rights reserved.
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

#define LOG_TAG "MtkCam/HwUtils/PlugProcessingBase"
#define THREAD_PRIORITY_FOREGROUND -2
//
#include "PlugProcessing/PlugProcessingBase.h"

#include <memory>

#include "PlugProcessing/PlugProcessingUtils.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

extern "C";

/******************************************************************************
 *
 ******************************************************************************/
void NSCam::PlugProcessingBase::DlFunc::getFunction(char const* funcName,
                                             MVOID** ppFn) {
  FUNC_BGN;
  *ppFn = NULL;
  if (isValid()) {
    std::unique_lock<std::mutex> _l(mLock);
    void* const pFn = ::dlsym(mLibHandle, funcName);
    if (!pFn) {
      char const* str = ::dlerror();
      MY_LOGI_IF(mLogLevel > 0, "dlsym[%s] : %s @(%p)", funcName,
                 (str ? str : "UNKNOWN"), mLibHandle);
    } else {
      *ppFn = pFn;
      MY_LOGI_IF(mLogLevel > 1, "dlsym[%s]@(%p)", funcName, pFn);
    }
  } else {
    MY_LOGI("dlopen NOT executed");
  }
  FUNC_END;
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
NSCam::PlugProcessingBase::DlFunc::isValid(void) {
  FUNC_BGN;
  std::unique_lock<std::mutex> _l(mLock);
  MBOOL res = (mLibHandle == NULL) ? MFALSE : MTRUE;
  FUNC_END;
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void NSCam::PlugProcessingBase::DlFunc::libOpen(char const* libName) {
  FUNC_BGN;
  std::unique_lock<std::mutex> _l(mLock);
  if (mLibHandle) {
    MY_LOGI("dlopen executed");
  } else {
    mLibHandle = ::dlopen(libName, RTLD_NOW);
    if (!mLibHandle) {
      char const* str = ::dlerror();
      MY_LOGI_IF(mLogLevel > 0, "dlopen[%s] : %s", libName,
                 (str ? str : "UNKNOWN"));
    } else {
      MY_LOGI_IF(mLogLevel > 0, "dlopen[%s]@(%p)", libName, mLibHandle);
    }
  }
  FUNC_END;
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void NSCam::PlugProcessingBase::DlFunc::libClose(void) {
  FUNC_BGN;
  std::unique_lock<std::mutex> _l(mLock);
  MINT res = 0;
  if (mLibHandle) {
    res = ::dlclose(mLibHandle);
    mLibHandle = NULL;
  }
  MY_LOGI_IF(mLogLevel > 1, "dlclose (%d)", res);
  FUNC_END;
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::PlugProcessingBase::InitThread::exit() {
  FUNC_BGN;
  std::unique_lock<std::mutex> _l(mLock_vFut);
  for (auto& fut : mvFuture) {
    int result = fut.get();
    if (result != 0) {
      MY_LOGE("Fail to finish capture");
      mvFuture.clear();
      return -1;
    }
  }
  //
  mvFuture.clear();
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::PlugProcessingBase::InitThread::run() {
  std::unique_lock<std::mutex> _l(mLock_vFut);
  mvFuture.push_back(std::async(
      std::launch::async, &PlugProcessingBase::InitThread::threadLoop, this));
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::PlugProcessingBase::InitThread::threadLoop() {
  FUNC_BGN;
  std::shared_ptr<PlugProcessingBase> spPlugProcessing =
      mwpPlugProcessing.lock();
  if (spPlugProcessing != NULL) {
    {
      std::unique_lock<std::mutex> _ll(spPlugProcessing->mInitLock);
      spPlugProcessing->mInitBegan = MTRUE;
      spPlugProcessing->mInitCond.notify_all();
    }
    //
    CAM_TRACE_FMT_BEGIN("PlugProc_x%X-InitA", mOpenID);
    spPlugProcessing->initImp();
    CAM_TRACE_FMT_END();
  } else {
    MY_LOGI("PlugProcessing NOT exist");
  }
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::PlugProcessingBase::PlugProcessingBase()
    : mOpenID(0xFFFFFFFF),
      mLock(),
      mLogLevel(0),
      mOpMode(IPlugProcessing::OP_MODE_SYNC),
      mReadyLock(),
      mInited(MFALSE),
      mspInitThread(NULL),
      mInitLock(),
      mInitCond(),
      mInitBegan(MFALSE),
      mspDlFunc(NULL) {
  // check log level first
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "debug.camera.log.plugproc", 0);
  FUNC_BGN;
  //
  FUNC_END;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::PlugProcessingBase::~PlugProcessingBase() {
  FUNC_BGN;
  uninit();
  if (mspDlFunc != NULL) {
    mspDlFunc = NULL;
  }
  FUNC_END;
}

/******************************************************************************
 *
 ******************************************************************************/
void NSCam::PlugProcessingBase::waitInitExit(void) {
  FUNC_BGN;
  if (mspInitThread) {
    mspInitThread->exit();
  }
  FUNC_END;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::PlugProcessingBase::waitInitDone(void) {
  FUNC_BGN;
  std::unique_lock<std::mutex> _l(mLock);
  waitInitExit();
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::PlugProcessingBase::init(OP_MODE const opMode) {
  FUNC_BGN;
  MERROR res = 0;
  std::unique_lock<std::mutex> _ll(mReadyLock);
  MY_LOGI_IF(mLogLevel > 1, "mode(%d:%d) init(%d)", opMode, mOpMode, mInited);
  if (!mInited) {
    std::unique_lock<std::mutex> _l(mLock);
    mOpMode = (IPlugProcessing::OP_MODE)opMode;
    if (mOpMode == IPlugProcessing::OP_MODE_ASYNC) {
      waitInitExit();
      mspInitThread = std::make_shared<InitThread>(this, mOpenID, mLogLevel);
      if (mspInitThread == NULL) {
        MY_LOGE("Create InitThread Fail");
        return -ENOMEM;
      }
      {
        std::unique_lock<std::mutex> _ll(mInitLock);
        mInitBegan = MFALSE;
      }
      mspInitThread->run();
      {
        std::unique_lock<std::mutex> _ll(mInitLock);
        if (!mInitBegan) {
          std::unique_lock<std::mutex> _l(mInitLock);
          mInitCond.wait_for(_l, std::chrono::nanoseconds(100000000));
        }
      }
    } else {
      CAM_TRACE_FMT_BEGIN("PlugProc_x%X-InitS", mOpenID);
      res = initImp();
      CAM_TRACE_FMT_END();
    }
    mInited = MTRUE;
  } else {
    MY_LOGI_IF(mLogLevel > 0, "init already mode(%d:%d)", opMode, mOpMode);
    res = -EEXIST;
  }
  FUNC_END;
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::PlugProcessingBase::uninit(void) {
  FUNC_BGN;
  std::unique_lock<std::mutex> _ll(mReadyLock);
  std::unique_lock<std::mutex> _l(mLock);
  MERROR res = 0;
  //
  waitInitExit();
  //
  if (mInited) {
    CAM_TRACE_FMT_BEGIN("PlugProc_x%X-Uninit", mOpenID);
    res = uninitImp();
    CAM_TRACE_FMT_END();
    mInited = MFALSE;
  } else {
    MY_LOGD_IF(mLogLevel > 0, "uninit already mode(%d)", mOpMode);
    res = -EEXIST;
  }
  FUNC_END;
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::PlugProcessingBase::sendCommand(MINT32 const cmd,
                                MINTPTR arg1,
                                MINTPTR arg2,
                                MINTPTR arg3,
                                MINTPTR arg4) {
  FUNC_BGN;
  std::unique_lock<std::mutex> _l(mLock);
  MY_LOGD_IF(mLogLevel > 0,
             "sendCommand[%d]"
             "(%" PRIxPTR ", %" PRIxPTR ", %" PRIxPTR ", %" PRIxPTR ")",
             cmd, arg1, arg2, arg3, arg4);
  //
  CAM_TRACE_FMT_BEGIN("PlugProc_x%X-Cmd[%d]", mOpenID, cmd);
  MERROR res = sendCommandImp(cmd, arg1, arg2, arg3, arg4);
  CAM_TRACE_FMT_END();
  FUNC_END;
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
#if 0
void
PlugStaticInfo::dump() const {
     CAM_ULOGMI("PlugStaticInfo:");
     CAM_ULOGMI("\teep_buf_size:%zu", eep_buf_size);
}

void
PlugInitParam::dump() const {
     CAM_ULOGMI("PlugInitParam:");
     CAM_ULOGMI("\topenId: %d", openId);
     CAM_ULOGMI("\timg_w: %zu", img_w);
     CAM_ULOGMI("\timg_h: %zu", img_h);
     CAM_ULOGMI("\teep_buf_size: %zu eep_buf_addr: %p", eep_buf_size,
                                                                  eep_buf_addr);
}

void
PlugProcessingParam::dump() const {
     CAM_ULOGMI("PlugProcessingParam:");
     CAM_ULOGMI("\tpattern: %d", pattern);
     CAM_ULOGMI("\tbayer_order: %d", bayer_order);
     CAM_ULOGMI("\tsrc_buf_fd: %d", src_buf_fd);
     CAM_ULOGMI("\tdst_buf_fd: %d", dst_buf_fd);
     CAM_ULOGMI("\timg_w: %zu", img_w);
     CAM_ULOGMI("\timg_h: %zu", img_h);
     CAM_ULOGMI("\tsrc_buf_size: %d", src_buf_size);
     CAM_ULOGMI("\tdst_buf_size: %d", dst_buf_size);
}
#endif
