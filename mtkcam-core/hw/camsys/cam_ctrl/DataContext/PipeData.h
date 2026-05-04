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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef HW_CAMSYS_CAM_CTRL_DATACONTEXT_PIPEDATA_H_
#define HW_CAMSYS_CAM_CTRL_DATACONTEXT_PIPEDATA_H_

#include <map>
#include <memory>
#include <utility>

#include "../HandleModule/HandlePipeDrv.h"
#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

/******************************************************************************
 *
 ******************************************************************************/
class PipeData {
 public:
  explicit PipeData(LogInfo const& rLog)
      : mLog(rLog) {}
  virtual ~PipeData() = default;

 public:
  inline int64_t incPipeQueCnt(void) {
    mQueuedCnt++;
    return mQueuedCnt.load(std::memory_order_acquire);
  }
  inline int64_t getPipeQueCnt(void) {
    return mQueuedCnt.load(std::memory_order_acquire);
  }
  inline void resetPipeQueCnt(void) {
    mQueuedCnt.store(0, std::memory_order_release);
    return;
  }
  //
  inline int32_t getLastSofSn(void) {
    return mLastSofSn.load(std::memory_order_acquire);
  }
  inline int32_t getLastReqFd(void) {
    return mLastReqFd.load(std::memory_order_acquire);
  }
  //
  void updatePipeData(const pipemgr::isp7::SofEvent& event);

 private:
  LogInfo mLog;
  //
  std::atomic<int32_t> mLastSofSn = SOF_IDX_UNDEF;
  //
  std::atomic<int32_t> mLastReqFd = REQ_FD_UNDEF;  // invalid FD number
  //
  std::atomic<int64_t> mQueuedCnt = (0);  // invalid FD number
};

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_DATACONTEXT_PIPEDATA_H_
