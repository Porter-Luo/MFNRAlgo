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
 * MediaTek Inc. (C) 2017. All rights reserved.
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
#include <algorithm>
#include <memory>

#include "P2_StreamingProcessor.h"

#include "P2_DebugControl.h"
#define P2_CLASS_TAG Streaming_FSC
#define P2_TRACE TRACE_STREAMING_FSC
#include "P2_LogHeader.h"
#include "mtkcam-interfaces/feature/fsc/fsc_defs.h"
#include "mtkcam-interfaces/feature/fsc/fsc_ext.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STR_PROC);

namespace P2 {

using NSCam::FSC::EFSC_MODE_MASK_DEBUG_LEVEL;
using NSCam::FSC::EFSC_MODE_MASK_FSC_EN;
using NSCam::FSC::EFSC_MODE_MASK_SUBPIXEL_EN;
using NSCam::FSC::FSC_CROPPING_DATA_STRUCT;
using NSCam::FSC::FSC_WARPING_DATA_STRUCT;
using NSCam::NSCamFeature::NSFeaturePipe::HAS_EIS;
using NSCam::NSCamFeature::NSFeaturePipe::HAS_FSC;
using NSCam::NSCamFeature::NSFeaturePipe::MASK_FSC;

MBOOL StreamingProcessor::prepareFSC(FeaturePipeParam& featureParam,
                                     P2Util::SensorIn& input,
                                     const ILog& log) const {
  TRACE_S_FUNC_ENTER(log);
  if (EFSC_FSC_ENABLED(mPipeUsageHint.mFSCMode)) {
    featureParam.setFeatureMask(MASK_FSC, MTRUE);
  }
  TRACE_S_FUNC_EXIT(log);
  return MTRUE;
}

MBOOL StreamingProcessor::isSubPixelEnabled() const {
  return EFSC_SUBPIXEL_ENABLED(mPipeUsageHint.mFSCMode) ? MTRUE : MFALSE;
}

};  // namespace P2
