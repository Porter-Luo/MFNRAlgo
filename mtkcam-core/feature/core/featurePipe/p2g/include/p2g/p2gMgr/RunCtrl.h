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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_RUNCTRL_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_RUNCTRL_H_

#include <mtkcam-interfaces/taskmgr/CentralTaskMgr.h>
#include <mtkcam-core/feature/pputil/UserID_type.h>
#include <p2g/pathEngine/PathEngine.h>
#include <p2g/p2gMgr/RunInfo.h>
#include <p2g/p2gMgr/LogLevel.h>
#include <p2g/wrapper/Wrapper.h>

#include <memory>
#include <vector>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

class IP2GMgr;

class RunCtrl {
 public:
  using UserID = PPUtil::UserID;
  /*
  static constexpr unsigned PRINT_IMGSTREAM = (1<<0);
  static constexpr unsigned PRINT_ISPHAL =    (1<<1);
  static constexpr unsigned PRINT_FWMVP =     (1<<2);
  static constexpr unsigned PRINT_WMR =       (1<<3);
  */

 public:
  RunCtrl();
  template <size_t N>
  explicit RunCtrl(const char (&name)[N], const DumpInfo& dumpInfo)
    : RunCtrl(UserID(name), dumpInfo) {
  }
  explicit RunCtrl(const UserID& name, const DumpInfo& dumpInfo);

 public:
  using Func_ImgStream = void(const ImgParamsSP&, const RunInfo&);
  using Func_ISPHal = void(const ISPParams&, const RunInfo&);
  using Func_Gyro = void(const GyroParams&, const RunInfo&);
  using Func_FWMVP = void(const FWMVPParams&, const RunInfo&);
  using Func_WMR = void(const WMRParams&, const RunInfo&);
  using Func_ReqInitRef = void();
  using Func_ReqIncRef = void();
  using Func_ReqDecRef = void();

 public:
  UserID mName;
  LogLevel mLogLevel;
  DumpInfo mDumpInfo;
  std::function<Func_ImgStream> mFunc_ImgStreamAsync;
  std::function<Func_ImgStream> mFunc_ImgStreamBlocking;
  std::function<Func_ISPHal> mFunc_OverrideISPHal;
  std::function<Func_Gyro> mFunc_OverrideGyro;
  std::function<Func_FWMVP> mFunc_OverrideFWMVP;
  std::function<Func_WMR> mFunc_OverrideWMR;

  std::function<Func_ReqInitRef> mFunc_RequestInitRef;
  std::function<Func_ReqIncRef> mFunc_RequestIncRef;
  std::function<Func_ReqDecRef> mFunc_RequestDecRef;

  unsigned mPrintMask = 0;
  std::shared_ptr<UtilResult> mPrevRes;
  std::shared_ptr<Feature::P2Util::P2Res> mP2Res;
  bool mNeedResGpA = false;
  bool mNeedResGpB = false;

  std::vector<std::shared_ptr<RunInfo>> mRunInfos;
  std::shared_ptr<CTM::TaskQueue> mTaskQueue;
};

void run(RefPath& path,
           const std::shared_ptr<IP2GMgr>& mgr,
           RunCtrl& runCtrl);

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_RUNCTRL_H_
