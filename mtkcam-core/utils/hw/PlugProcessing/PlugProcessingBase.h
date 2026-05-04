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

#ifndef UTILS_HW_PLUGPROCESSING_PLUGPROCESSINGBASE_H_
#define UTILS_HW_PLUGPROCESSING_PLUGPROCESSINGBASE_H_
//
#include <dlfcn.h>
#include <sys/prctl.h>
#include <sys/resource.h>

#include <future>
#include <memory>
#include <mutex>
#include <vector>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/hw/IPlugProcessing.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/utils/std/common.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Plug Processing.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class PlugProcessingBase : public virtual IPlugProcessing {
 public:
  PlugProcessingBase();
  virtual ~PlugProcessingBase();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IPlugProcessing Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  MERROR init(OP_MODE const opMode);

  MERROR uninit(void);

  MERROR sendCommand(__attribute__((unused)) MINT32 const cmd,
                     __attribute__((unused)) MINTPTR arg1 = 0,
                     __attribute__((unused)) MINTPTR arg2 = 0,
                     __attribute__((unused)) MINTPTR arg3 = 0,
                     __attribute__((unused)) MINTPTR arg4 = 0);

  MERROR waitInitDone(void);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  non-virtual function.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  void waitInitExit(void);

 protected:
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  class InitThread {
   public:
    InitThread(PlugProcessingBase* pPlugProcessing, MUINT32 id, MINT32 logLevel)
        : mOpenID(id), mLogLevel(logLevel) {
      std::shared_ptr<PlugProcessingBase> spPlugProc(pPlugProcessing);
      mwpPlugProcessing = spPlugProc;
    }

    virtual ~InitThread() {}

    MERROR exit();
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Thread Interface.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    virtual MERROR run();

    virtual MERROR threadLoop();

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   private:
    std::weak_ptr<PlugProcessingBase> mwpPlugProcessing;
    MUINT32 mOpenID;
    MINT32 mLogLevel;
    mutable std::mutex mLock_vFut;
    std::vector<std::future<int>> mvFuture;
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  class DlFunc {
   public:
    DlFunc(char const* libName, MUINT32 id, MINT32 logLevel)
        : mLock(),
          mOpenID(id),
          mLogLevel(logLevel),
          mLibHandle(NULL) {
        libOpen(libName);
    }

    virtual ~DlFunc() { libClose(); }

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Function Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    void getFunction(char const* funcName, MVOID** ppFn);

    MBOOL isValid(void);

   private:
    void libOpen(char const* libName);

    void libClose(void);

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   private:
    mutable std::mutex mLock;
    MUINT32 mOpenID;
    MINT32 mLogLevel;
    MVOID* mLibHandle;
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  data member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  MUINT32 mOpenID;
  mutable std::mutex mLock;
  MINT32 mLogLevel;
  OP_MODE mOpMode;
  mutable std::mutex mReadyLock;
  MBOOL mInited;
  //
  // for InitThread
  std::shared_ptr<InitThread> mspInitThread;
  mutable std::mutex mInitLock;
  std::condition_variable mInitCond;
  MBOOL mInitBegan;
  //
  std::shared_ptr<DlFunc> mspDlFunc;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  virtual function.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  virtual MERROR initImp(void) { return 0; }

  virtual MERROR uninitImp(void) { return 0; }

  virtual MERROR sendCommandImp(__attribute__((unused)) MINT32 const cmd,
                                __attribute__((unused)) MINTPTR arg1 = 0,
                                __attribute__((unused)) MINTPTR arg2 = 0,
                                __attribute__((unused)) MINTPTR arg3 = 0,
                                __attribute__((unused)) MINTPTR arg4 = 0) {
    return 0;
  }
};

};  // namespace NSCam

#endif  //  UTILS_HW_PLUGPROCESSING_PLUGPROCESSINGBASE_H_
