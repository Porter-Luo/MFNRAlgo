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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include <p2g/p2gMgr/RunInfo.h>

#include <list>
#include <utility>
#include <memory>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "RunInfo"
#define PIPE_TRACE TRACE_P2G_RUN_INFO
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

const bool RunInfo::sDebug =
  !!PPUtil::property_get_int32(KEY_TRACE_RUN_INFO, PIPE_TRACE);

RunInfo::RunInfo() {
}

RunInfo::RunInfo(const FrameSetting& setting,
                 const DumpInfo& dumpInfo)
  : mFrameSetting(setting), mDumpInfo(dumpInfo) {
}

std::shared_ptr<RunInfo> RunInfo::make(
        RunCtrl* runCtrl,
        const FrameSetting& setting,
        const DumpInfo& dumpInfo) {
  auto ptr = std::make_shared<RunInfo>(setting, dumpInfo);
  if (!ptr) {
    MY_LOGF("fail to allocate RunInfo");
  }
  ptr->mRunCtrl = runCtrl;
  return ptr;
}

void RunInfo::push_back(PEU* peu) {
  mSubPath.push_back(peu);
}

void RunInfo::reset() {
  mNeedFill = true;
  mNeedRun = true;
  mNeedBlocking = false;
  mIsLastPack = false;
  mSubPath.clear();
}

size_t RunInfo::size() const {
  return mSubPath.size();
}

bool RunInfo::needDump() const {
  return mDumpInfo.mNeedDump;
}

DumpPath RunInfo::extractDumpPath() const {
  std::list<PEU*> subPath = mSubPath;
  return DumpPath(RefPath(mFrameSetting, subPath), mDumpInfo);
}

void RunInfo::notifyEnque() const {
  for (PEU* peu : mSubPath) {
    peu->mHWOut.mEnqueNotify.notify();
  }
}

RunResult::RunResult() {
}

RunResult::RunResult(bool init)
  : mSuccess(init) {
}

RunResult::operator bool() const {
  return isSuccess();
}

void RunResult::markFail() {
  mSuccess = false;
}

void RunResult::markAsyncCall() {
  mHasAsyncCall = true;
}

bool RunResult::isSuccess() const {
  return mSuccess;
}

bool RunResult::hasAsyncCall() const {
  return mHasAsyncCall;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

