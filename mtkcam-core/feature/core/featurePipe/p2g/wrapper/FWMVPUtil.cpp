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

#include <mtkcam-core/feature/utils/p2/P2Trace.h>
#include <p2g/wrapper/Wrapper.h>

#include <memory>
#include <list>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "FWMVPUtil"
#define PIPE_TRACE TRACE_FWMVP_UTIL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

using NSCam::FWMVP::IFWMVPAdapter;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

void toFWMVPParam(const FrameSetting& setting, const PEU& peu,
                  FWMVPParam& param) {
  TRACE_FUNC_ENTER();
  if (setting.mPassData && peu.mWMPIn.mWMPI) {
    auto& staticPass = setting.mPassData->mStaticPassValue;
    param.mStage = peu.mStage;
    const auto& me0Size = staticPass->mME0Size;
    param.mIO.mIn = peu.mWMPIn.mWMPI.get()->getBufferPtr();
    param.mIO.mDomainSize = me0Size;

    LazyImg outs[] = {
      peu.mWMPOut.mWMP2O.get(),
      peu.mWMPOut.mWMP3O.get(),
      peu.mWMPOut.mWMP4O.get()
    };
    int param_idx = 0;
    for (LazyImg& out : outs) {
      if (out) {
        out->acquire();
        if (!setting.mIsRepeating) {
          param.mIO.mOut.push_back(out->getBufferPtr());
        } else {
          param.mIO.mOut[param_idx++] = out->getBufferPtr();
        }
      }
    }
  }
  TRACE_FUNC_EXIT();
}

void fillFWMVP(const FrameSetting& setting,
               const std::list<PEU*>& fwmvp,
               FWMVPParams& params) {
  TRACE_FUNC_ENTER();

  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "FWMVP:fill");
  params.mParams.resize(fwmvp.size());
  int param_idx = 0;
  for (const PEU* peu : fwmvp) {
    toFWMVPParam(setting, *peu, params.mParams.at(param_idx++));
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  TRACE_FUNC_EXIT();
}

FWMVPParams fillFWMVP(const FrameSetting& setting,
                      const PEU& fwmvp) {
  TRACE_FUNC_ENTER();
  FWMVPParams params;
  params.mParams.emplace_back();
  toFWMVPParam(setting, fwmvp, params.mParams.back());
  TRACE_FUNC_EXIT();
  return params;
}

static bool callFWMVP(const std::shared_ptr<IFWMVPAdapter>& fwmvp,
                      const FWMVPParam& param) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  if (fwmvp) {
    ret = fwmvp->process(param.mIO);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool callFWMVP(const std::shared_ptr<IFWMVPAdapter>& fwmvp,
               const FWMVPParams& params) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  if (fwmvp) {
    IFWMVPAdapter::ProcessParams processParams;
    for (FWMVPParam param : params.mParams) {
      processParams.push_back(param.mIO);
    }
    ret = fwmvp->process(processParams);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

