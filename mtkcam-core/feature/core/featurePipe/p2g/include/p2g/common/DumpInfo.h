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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_DUMPINFO_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_DUMPINFO_H_

#include <p2g/pathEngine/PathEngine_type.h>
#include <memory>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

enum class DUMP_SCOPE {
  BASIC = 0,
  DETAIL,
  ALL,
  BYPASS
};

class DumpScope {
 public:
  inline void setDumpLevel(DUMP_SCOPE level);
  inline DUMP_SCOPE getDumpLevel() const;
 private:
  DUMP_SCOPE mDumpLevel = DUMP_SCOPE::ALL;
};

void DumpScope::setDumpLevel(DUMP_SCOPE level) {
  mDumpLevel = level;
}

DUMP_SCOPE DumpScope::getDumpLevel() const {
  return mDumpLevel;
}

class CostPort {
 public:
  bool mUseVeciCostDS = false;
  bool mUseVeciCostZero = false;
  bool mUseVeciTnrCostDS = false;
  bool mUseVeciTnrCostZero = false;
};

class DumpInfo {
 public:
  bool mNeedDump = false;
  bool mIsNdd = false;
  DumpScope mDumpScope;
  std::shared_ptr<CostPort> mpCostPort;
  std::shared_ptr<bool> mpUseICGyroBuf;
};

class SwData {
 public:
  bool mIsResetMode = false;
  MRect mCropUnion = MRect();

 public:
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%s SwData: mIsResetMode(%d), CropUnion:(%dx%d)@(%dx%d)",
              prefix ? prefix : "", mIsResetMode,
              mCropUnion.p.x, mCropUnion.p.y,
              mCropUnion.s.w, mCropUnion.s.h);
  }
};

class DumpPath {
 public:
  RefPath mPath;
  DumpInfo mInfo;

 public:
  DumpPath() {}
  DumpPath(const RefPath& path, const DumpInfo& info)
  : mPath(path), mInfo(info) {}

  void runDump() const;
  void runEnqDump() const;
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_DUMPINFO_H_
