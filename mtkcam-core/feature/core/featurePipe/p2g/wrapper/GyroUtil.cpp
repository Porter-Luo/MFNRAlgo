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
#include <mtkcam-core/feature/pputil/ImgUtil.h>
#include <mtkcam-interfaces/utils/sys/GyroMVProvider.h>

#include <list>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "GyroUtil"
#define PIPE_TRACE TRACE_GYRO_UTIL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using NSCam::Utils::GyroMVResult;
using NSCam::Utils::GyroMVProvider;

void fillGyro(const FrameSetting& setting,
              const std::list<PEU*>& peus,
              GyroParams& params) {
  TRACE_FUNC_ENTER();

  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "GyroU:fill");
  if (!peus.empty()) {
    // mkInfo: assume all PEUs' stage same
    params.mStage = peus.front()->mStage;
  }
  params.mSensorID = setting.mSensorID;
  params.mParams.reserve(peus.size());
  params.mP1F0Width = setting.mPassData->mP1F0Desc.mTGClipOut.w;
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_P2G_P2GMGR,
                            "Acquire Buffer timeout", 3000, 3000,
                            "GyroUtil");
  int param_idx = 0;
  for (const PEU* peu : peus) {
    const auto& gyro = peu->mSYSOut.mGYRO.get();
    if (gyro) {
      gyro->acquire();
      if (!setting.mIsRepeating) {
        params.mParams.emplace_back(
          gyro->getBufferPtr(), peu->mSYSOut.mGYRO_INFO.get());
      } else {
        params.mParams[param_idx++].mGyro = gyro->getBufferPtr();
      }
    }
  }
  P2_CAM_TRACE_END(TRACE_ADVANCED);

  TRACE_FUNC_EXIT();
}

static bool readGyro(GyroMVProvider* provider,
                     const GyroParam& param,
                     const MINT32 sensorId,
                     const MINT32 rrzWidth,
                     const MUINT64 frameTs) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  mcam::IImageBuffer* const& gyro = param.mGyro;
  if (provider && gyro) {
    GyroMVResult res;
    MUINT8 dummyBuf[100];
    res.mv = reinterpret_cast<MUINT8*>(gyro->getBufVA(0));
    res.valid_gyro_num = dummyBuf;
    if (!(ret = provider->getGyroMV(
          sensorId, frameTs, 0 /* dummy */, res, rrzWidth))) {
      MY_LOGW("GyroMVProvider->getGyroMV failed: "
              "clear Gyro buf & try getLatestGyroMV");
      PPUtil::erase(gyro);
    }
    if (!ret && !(ret = provider->getLatestGyroMV(sensorId, res, rrzWidth))) {
      MY_LOGW("GyroMVProvider->getLatestGyroMV failed: clear Gyro buf");
      PPUtil::erase(gyro);
    }
    if (ret) {
      if (param.mGyroInfo) {
        param.mGyroInfo->mSize = MSize(res.mvWidth, res.mvHeight);
        param.mGyroInfo->mTimestamp = res.frameTs;
        gyro->setExtParam(param.mGyroInfo->mSize);
      }
    }
  } else {
    MY_LOGW("invalid argument: provider(%p) buffer(%p)", provider, gyro);
    ret = false;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

static bool readGyro(GyroMVProvider* provider,
                     const GyroParam& param,
                     const MINT32 sensorId,
                     const MINT32 rrzWidth) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  mcam::IImageBuffer* const& gyro = param.mGyro;
  if (provider && gyro) {
    GyroMVResult res;
    MUINT8 dummyBuf[100];
    res.mv = reinterpret_cast<MUINT8*>(gyro->getBufVA(0));
    res.valid_gyro_num = dummyBuf;
    if (!provider->getLatestGyroMV(sensorId, res, rrzWidth)) {
      MY_LOGW("GyroMVProvider->getLatestGyroMV failed: clear Gyro buf");
      PPUtil::erase(gyro);
    } else {
      if (param.mGyroInfo) {
        param.mGyroInfo->mSize = MSize(res.mvWidth, res.mvHeight);
        param.mGyroInfo->mTimestamp = res.frameTs;
        gyro->setExtParam(param.mGyroInfo->mSize);
      }
    }
  } else {
    MY_LOGW("invalid argument: provider(%p) buffer(%p)", provider, gyro);
    ret = false;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool callGyro(GyroMVProvider* provider,
              const GyroParams& params,
              const MUINT64 frameTs) {
  TRACE_FUNC_ENTER();

  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "GyroU:call");
  bool ret = true;
  if (provider) {
    for (auto& param : params.mParams) {
      readGyro(provider, param,
        params.mSensorID.i32(), params.mP1F0Width, frameTs);
    }
  } else {
    MY_LOGW("missing GyroMVProvider");
    ret = false;
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);

  TRACE_FUNC_EXIT();
  return ret;
}

bool callGyro(GyroMVProvider* provider, const GyroParams& params) {
  TRACE_FUNC_ENTER();

  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "GyroU:call");
  bool ret = true;
  if (provider) {
    for (auto& param : params.mParams) {
      readGyro(provider, param, params.mSensorID.i32(), params.mP1F0Width);
    }
  } else {
    MY_LOGW("missing GyroMVProvider");
    ret = false;
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);

  TRACE_FUNC_EXIT();
  return ret;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

