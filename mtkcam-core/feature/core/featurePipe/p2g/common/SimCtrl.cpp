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

#include <p2g/common/SimCtrl.h>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "SimCtrl"
#define PIPE_TRACE TRACE_SIM_CTRL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

SimCtrl toSimCtrl(int hint) {
#pragma push_macro("CASE");
#define CASE(id, mask) case id: sim |= (mask); break

  enum SIM {
    SIM_NONE        = (0),
    SIM_PATH_7      = (1<<0),
    SIM_PATH_7_MS   = (1<<1),
    SIM_FILL_7      = (1<<2),
    SIM_RUN_7       = (1<<3),
    SIM_PATH_71     = (1<<4),
    SIM_PATH_71_MS  = (1<<5),
    SIM_FILL_71     = (1<<6),
    SIM_RUN_71      = (1<<7),
    SIM_PATH_7S     = (1<<8),
    SIM_PATH_7S_MS  = (1<<9),
    SIM_FILL_7S     = (1<<10),
    SIM_RUN_7S      = (1<<11),
  };

  SimCtrl ctrl;
  unsigned sim = SIM_NONE;

  switch (hint) {
  CASE(1, SIM_PATH_7 | SIM_FILL_7 | SIM_RUN_7);
  CASE(2, SIM_PATH_7_MS | SIM_FILL_7 | SIM_RUN_7);
  CASE(3, SIM_PATH_71_MS | SIM_FILL_71 | SIM_RUN_71);
  CASE(4, SIM_PATH_7S_MS | SIM_FILL_7S | SIM_RUN_7S);
  default:
    if (IS_ISP7_POOL_READY) sim |= SIM_FILL_7;
    if (IS_ISP7_MS_PATH_READY) sim |= SIM_PATH_7_MS;
    sim |= (SIM_PATH_7|SIM_FILL_7|SIM_RUN_7);
    break;
  }

  ctrl.mPath7 = !!(sim & SIM_PATH_7) || !!(sim & SIM_PATH_7_MS);
  ctrl.mPath7MS = !!(sim & SIM_PATH_7_MS);
  ctrl.mFill7 = !!(sim & SIM_FILL_7);
  ctrl.mRun7 = !!(sim & SIM_RUN_7);
  ctrl.mPath71 = !!(sim & SIM_PATH_71) || !!(sim & SIM_PATH_71_MS);
  ctrl.mPath71MS = !!(sim & SIM_PATH_71_MS);
  ctrl.mFill71 = !!(sim & SIM_FILL_71);
  ctrl.mRun71 = !!(sim & SIM_RUN_71);
  ctrl.mPath7S = !!(sim & SIM_PATH_7S) || !!(sim & SIM_PATH_7S_MS);
  ctrl.mPath7SMS = !!(sim & SIM_PATH_7S_MS);
  ctrl.mFill7S = !!(sim & SIM_FILL_7S);
  ctrl.mRun7S = !!(sim & SIM_RUN_7S);

  return ctrl;
#pragma pop_macro("CASE");
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

