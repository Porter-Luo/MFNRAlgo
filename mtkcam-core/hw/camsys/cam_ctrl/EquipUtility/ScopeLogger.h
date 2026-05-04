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

#ifndef HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_SCOPELOGGER_H_
#define HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_SCOPELOGGER_H_

#include <string>

#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class ScopeLog {
 public:
  ScopeLog() = delete;
  ScopeLog(LogInfo const rLog, char const* caller)
      : mDefLv(0), mLog(rLog), mName(caller ? caller : "") {}
  virtual ~ScopeLog() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  int32_t mDefLv = 0;  // active as (mLog.Lv >= mDefLv)
  LogInfo mLog;        // active as (mLog.Lv >= mDefLv)
  std::string mName;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class ScopeLog_MetaSetCnt : public virtual ScopeLog {
 public:
  ScopeLog_MetaSetCnt() = delete;
  ScopeLog_MetaSetCnt(LogInfo const& rLog,
                      char const* caller,
                      mtk_hal3a_metaset* pMetaset);
  virtual ~ScopeLog_MetaSetCnt();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  mtk_hal3a_metaset* mpMetaset = nullptr;
  uint32_t mAppCnt_b = 0;  // before
  uint32_t mHalCnt_b = 0;  // before
  uint32_t mAppCnt_a = 0;  // after
  uint32_t mHalCnt_a = 0;  // after
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class ScopeLog_ExeTime : public virtual ScopeLog {
 public:
  ScopeLog_ExeTime() = delete;
  ScopeLog_ExeTime(LogInfo const& rLog,
                   char const* caller,
                   int64_t info,
                   int32_t defLogLv = LOG_LV2);
  virtual ~ScopeLog_ExeTime();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  const int64_t one_sec_to_us = (1000000LL);
  const int64_t one_ms_to_us = (1000LL);
  //
  int64_t mInfo = -1;
  struct timeval mTv = {0, 0};
};

/******************************************************************************
 *
 ******************************************************************************/
#ifdef TIME_TRACE_BEGIN
#undef TIME_TRACE_BEGIN
#endif  // Time-Trace - Begin
#define TIME_TRACE_BEGIN(lv, caller, info)                                \
  {                                                                       \
    ScopeLog_ExeTime et(mLog, caller, info);                              \
    CAM_ULOGM_DTAG_BEGIN(((lv >= LOG_LV1) && CAM_TRACE_ENABLED()), caller \
                         "|Ix:%" PRIx64 " Id:%" PRId64 " PFX:%d REQ:%d",  \
                         ((int64_t)(info)), ((int64_t)(info)),            \
                         JOB2PFX((int64_t)(info)), JOB2REQ((int64_t)(info)))
#ifdef TIME_TRACE_END
#undef TIME_TRACE_END
#endif  // Time-Trace - End
#define TIME_TRACE_END() \
  CAM_ULOGM_DTAG_END()   \
  }

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_SCOPELOGGER_H_
