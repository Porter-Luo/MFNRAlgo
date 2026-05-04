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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPPIPETIMER_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPPIPETIMER_H_

#include <memory>
#include <Timer.h>
#include <sstream>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class DepthMapRequest;

// timer for DepthMapPipe
class DepthMapPipeTimer : public Timer {
 public:
  // add all necessary timer
  ADD_TIMER(Overall);
  ADD_TIMER(Root);
  ADD_TIMER(FEFM);
  ADD_TIMER(FEFMDrv);
  ADD_TIMER(N3D);
  ADD_TIMER(N3DWarping);
  ADD_TIMER(N3DLearning);
  ADD_TIMER(ME);
  ADD_TIMER(MEAcquireMap);
  ADD_TIMER(MEPowerSaving);
  ADD_TIMER(MERotateMap);
  ADD_TIMER(MEDrv);
  ADD_TIMER(WPE);
  ADD_TIMER(WPEDrv);
  ADD_TIMER(DVS);
  ADD_TIMER(DVSDrv);
  ADD_TIMER(DVP);
  ADD_TIMER(DVPDrv);
  ADD_TIMER(GF);
  ADD_TIMER(GFALGO);
  ADD_TIMER(GFAF);
  ADD_TIMER(GFAFALGO);
  ADD_TIMER(DVGF);
  ADD_TIMER(DVGFPreProcALGO);
  ADD_TIMER(DVGFDrv);
  ADD_TIMER(DVGFPostProcALGO);
  ADD_TIMER(DLDepth);
  ADD_TIMER(DLDepthAlgo);
  ADD_TIMER(Slant);
  ADD_TIMER(SlantDrv);
  ADD_TIMER(NNRz);

  DepthMapPipeTimer();
  virtual ~DepthMapPipeTimer();

  void setDepthFPSCounter(FPSCounter* counter);
  void markDepthDone();
  void showTotalSummary(const uint32_t& reqNo, const bool& isFEFM);

 private:
  bool mDepthReady;
  timespec mDepthMark;

  FPSCounter* mDepthFPSCounter = NULL;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPPIPETIMER_H_
