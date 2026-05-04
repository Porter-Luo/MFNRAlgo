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

#define LOG_TAG "MtkCam/CamCtrl"

#include "../../../../hw/camsys/cam_ctrl/EquipUtility/ScopeLogger.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ScopeLog_MetaSetCnt
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
ScopeLog_MetaSetCnt::ScopeLog_MetaSetCnt(LogInfo const& rLog,
                                         char const* caller,
                                         mtk_hal3a_metaset* pMetaset)
    : ScopeLog(rLog, caller), mpMetaset(pMetaset) {
  mDefLv = LOG_LV2;  // adjust Default-Level, active as (mLog.Lv >= mDefLv)
  if (mLog.Lv < mDefLv)
    return;
  if (mpMetaset) {
    mAppCnt_b = mpMetaset->appMeta.count();
    mHalCnt_b = mpMetaset->halMeta.count();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
ScopeLog_MetaSetCnt::~ScopeLog_MetaSetCnt() {
  if (mLog.Lv < mDefLv)
    return;
  if (mpMetaset) {
    mAppCnt_a = mpMetaset->appMeta.count();
    mHalCnt_a = mpMetaset->halMeta.count();
  }
  LL2("[MetaSetCnt][%s]  Meta:(%p)  Cnt: APP[%d => %d] HAL[%d => %d]",
      mName.c_str(), (void*)mpMetaset, mAppCnt_b, mAppCnt_a, mHalCnt_b,
      mHalCnt_a);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ScopeLog_ExeTime
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
ScopeLog_ExeTime::ScopeLog_ExeTime(LogInfo const& rLog,
                                   char const* caller,
                                   int64_t info,
                                   int32_t defLogLv)
    : ScopeLog(rLog, caller), mInfo(info) {
  mDefLv = defLogLv;
  if (mLog.Lv < mDefLv)
    return;
  gettimeofday(&(mTv), NULL);
  LL_AS((mLog.Lv >= mDefLv), mLog.Id,
        "[ExeTime][%s] Info" P64_STR "(%d|%d) +++", mName.c_str(),
        P64_NUM(mInfo), JOB2PFX(mInfo), JOB2REQ(mInfo));
}

/******************************************************************************
 *
 ******************************************************************************/
ScopeLog_ExeTime::~ScopeLog_ExeTime() {
  if (mLog.Lv < mDefLv)
    return;
  struct timeval endTv;
  gettimeofday(&(endTv), NULL);
  int64_t endTime = (endTv.tv_sec * one_sec_to_us) + endTv.tv_usec;
  int64_t bgnTime = (mTv.tv_sec * one_sec_to_us) + mTv.tv_usec;
  int64_t diff = endTime - bgnTime;
  int32_t diff_ms = (int32_t)(diff / one_ms_to_us);
  int32_t diff_us = (int32_t)(diff % one_ms_to_us);
  LL_AS((mLog.Lv >= mDefLv), mLog.Id,
        "[ExeTime][%s] Info" P64_STR "(%d|%d) --- Duration==( %d.%03d ms )",
        mName.c_str(), P64_NUM(mInfo), JOB2PFX(mInfo), JOB2REQ(mInfo), diff_ms,
        diff_us);
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
