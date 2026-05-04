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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#ifndef THIRDPARTY_MTK_MFNR_MFNRMONITOR_MFNRMONITOR_H_
#define THIRDPARTY_MTK_MFNR_MFNRMONITOR_MFNRMONITOR_H_

//
#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
// MFNR Core library
#include <mtkcam-core/feature/mfnr/IMfllImageBuffer.h>
#include <mtkcam-core/feature/mfnr/MfllProperty.h>
#include <mtkcam-core/feature/mfnr/MfllTypes.h>
//
#include <stdlib.h>
#include <future>
#include <map>
#include <memory>
#include <string>

// using namespace mfll;
using mfll::IMfllImageBuffer;

namespace NSCam {
namespace plugin {

/******************************************************************************
 *
 ******************************************************************************/
class MFNRMonitor {
 public:
  enum ExecutionStatus { ES_NOT_STARTED_YET = 0, ES_RUNNING, ES_READY };

  // Constructor & destructor
  //
 public:
  MFNRMonitor();
  virtual ~MFNRMonitor();

  // Mfll operations
 public:
  // create a thread to monitor MFNR status
  bool start();

  // Cancel the MFNR monitor.
  void stop(bool wait = false);

  // Get the execution status.
  //  @return                 The result of execution.
  ExecutionStatus getExecutionStatus() const;

  //
 protected:
  // wait and blocking until run() is finished
  bool waitExecution();

  // a while loop to execute monitor task
  void run();

  // to Monitor MIB(Mfll Image Buffer) usage
  bool doMIBMonitor(const std::shared_ptr<IMfllImageBuffer>& mib);

  // ----------------------------------------------------------------------------
  // get & set
  // ----------------------------------------------------------------------------
 public:
  // get
  inline int getMonitorTimeStep() const noexcept { return mMonitorTimeStep; }
  inline int getMibMonitorReport() const noexcept { return mMibMonitorReport; }

  // set
  inline void setMonitorTimeStep(const int& d) noexcept {
    mMonitorTimeStep = d;
  }
  inline void setMibMonitorReport(const bool& b) noexcept {
    mMibMonitorReport = b;
  }

 private:
  // run()
  std::atomic_int mMonitorTimeStep;
  std::atomic_bool mMonitorEnable;
  std::atomic_bool mMibMonitorReport;

 protected:
  int m_dbgLevel;
  std::shared_future<void> m_futureExe;
  mutable std::mutex m_futureExeMx;
};  // class MFNRMonitor
}  // namespace plugin
}  // namespace NSCam

#endif  // THIRDPARTY_MTK_MFNR_MFNRMONITOR_MFNRMONITOR_H_
