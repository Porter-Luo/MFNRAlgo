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
 * MediaTek Inc. (C) 2024. All rights reserved.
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

#include <vector>

#include "feature/core/featurePipe/capture/nodes/isp7sp/swltm/SwLtmWrapper.h"
#include "mtkcam-interfaces/isphal/IspTuningMeta.h"
#include "mtkcam-interfaces/utils/ndd/ndd_autogen_def.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-core/feature/featurePipe/CaptureNddProvider.h"
#include "mtkcam-core/aaa/isphal/include/v4/isphal/IspControls.h"
#include "mtkcam-core/aaa/isphal/src/include/isphalimp/v4/ispblocks/IspBlockControls.h"

#define PIPE_CLASS_TAG "P2ANode"
#define PIPE_TRACE TRACE_P2A_NODE
#include "feature/core/featurePipe/core/include/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eModule;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

SwLtmWrapper::SwLtmWrapper(const InitParam &initParam) {
  mHalMeta = initParam.halMeta;
  mAppMeta = initParam.appMeta;
  mSensorId = initParam.sensorId;
  mpRgbInBuf = initParam.pRgbInBuf;
  mpRgbOutBuf = initParam.pRgbOutBuf;
  mCropRegion = initParam.cropRegion;
}

bool SwLtmWrapper::process() {
  if (!modelInit()) {
    MY_LOGE("LTM model init failed.");
    return false;
  }

  if (!modelProcess()) {
    MY_LOGE("LTM model process failed.");
    return false;
  }

  if (!modelUninit()) {
    MY_LOGE("LTM model uninit failed.");
    return false;
  }

  return true;
}

bool SwLtmWrapper::modelInit() {
  return true;
}

bool SwLtmWrapper::modelProcess() {
  return true;
}

bool SwLtmWrapper::modelUninit() {
  return true;
}

void SwLtmWrapper::nddDump(eModule port,
                           mcam::IImageBuffer* mpBuf,
                           void* pParam,
                           size_t size) {
  DumpData dumpData = DumpData(port, EStage_TR_SWLTM, mSensorId);
  if (mpBuf != nullptr) {
    CaptureNddProvider::dump(
      PIPE_CLASS_TAG, *mHalMeta, mpBuf, dumpData);
  } else {
    CaptureNddProvider::dump(
      PIPE_CLASS_TAG, *mHalMeta, pParam, size, dumpData);
  }
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
