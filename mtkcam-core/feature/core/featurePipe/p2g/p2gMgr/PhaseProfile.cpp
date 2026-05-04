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

#include <p2g/p2gMgr/PhaseProfile.h>

#include <list>
#include <memory>
#include <string>
#include <utility>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "PhaseProfile"
#define PIPE_TRACE TRACE_PHASE_PROFILE
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

PhaseProfile::PhaseProfile() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

PhaseProfile::operator bool() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mID > 0;
}

PhaseProfile::operator int() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mID;
}

int PhaseProfile::id() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mID;
}

const char* PhaseProfile::c_str() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mName.c_str();
}

size_t PhaseProfile::getNumPhase() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mSplits.size();
}

PathTable PhaseProfile::parse(Path&& path) const {
  TRACE_FUNC_ENTER();
  unsigned total = mSplits.size();
  PathTable table;
  table.mPaths.reserve(total);

  auto unitBegin = path.mPEUs.begin(), unitEnd = path.mPEUs.end();
  auto unitIt = unitBegin;
  for (unsigned i = 0; i < total; ++i) {
    PEU::Stage target = mSplits[i];
    std::list<PEU> tmpList;
    while (unitIt != unitEnd) {
      if (unitIt->mStage == target) {
        unitIt++;
        tmpList.splice(tmpList.end(), path.mPEUs, unitBegin, unitIt);
        unitBegin = unitIt;
        break;
      }
      unitIt++;
    }
    table.mPaths.push_back(RefPath(path.mFrameSetting, std::move(tmpList)));
  }

  TRACE_FUNC_EXIT();
  return table;
}

PhaseProfile PhaseProfile::make(int id,
                                const char *name,
                                const Splits& splits ) {
  PhaseProfile profile;
  if (id > 0 && name) {
    profile.mID = id;
    profile.mName = std::string(name);
    profile.mSplits = splits;
  }
  return profile;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

