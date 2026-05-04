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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#include "featurePipe/streaming/HandleDataInfo.h"

#include "DebugControl.h"
#define PIPE_CLASS_TAG "HandleDataInfo"
#define PIPE_TRACE TRACE_STREAMING_FEATURE_TYPE
#include "featurePipe/core/include/PipeLog.h"

#include "mtkcam-interfaces/utils/std/ULog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);


namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

HandleDataInfo::HandleDataInfo() {
}

HandleDataInfo::Entry::Entry() {
}

MVOID HandleDataInfo::Entry::add(const NextIO& nextIO, const BasicImg& basic) {
  // only support one ID to one nextio
  if (mNextIOPairs.size() == 0) {
    mNextIOPairs.emplace_back(std::make_pair(nextIO, basic));
  }
}

MVOID HandleDataInfo::initNextEntry(const DataID& id) {
  mNextEntrys[id] = Entry();
}

MBOOL HandleDataInfo::hasNextEntry(const DataID& id) {
  MBOOL ret = false;
  auto it = mNextEntrys.find(id);
  if (it != mNextEntrys.end()) {
    ret = true;
  }
  return ret;
}

MVOID HandleDataInfo::add(const DataID& id, const NextIO& nextIO,
                          const BasicImg& basic) {
  auto it = mNextEntrys.find(id);
  if (it == mNextEntrys.end()) {
    MY_LOGF("NextEntry is not found with this nextID!");
  }
  // id-->entry
  it->second.add(nextIO, basic);
}

MVOID HandleDataInfo::print() const {
  MY_LOGD("HList/NList:size(%zu/%zu)",
          mHelperNextIDs.size(), mNextEntrys.size());
  for (const auto& id : mHelperNextIDs) {
    MY_LOGD("HelperNextID: (%s)", toName(id));
  }
  for (const auto& pair : mNextEntrys) {
    const auto& entry = pair.second;
    MY_LOGD("NextEntryID: (%s)", toName(pair.first));
    MY_LOGD("EntryPairNum: (%zu)", entry.mNextIOPairs.size());
    if (entry.mNextIOPairs.size()) {
      for (const auto& nextIOPair : entry.mNextIOPairs) {
        MY_LOGD("NextID in NextIO: (%s)", toName(nextIOPair.first.mNextID));
      }
    }
  }
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
