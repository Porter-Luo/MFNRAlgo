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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_MDPWRAPPERBASE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_MDPWRAPPERBASE_H_

#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "MtkHeader.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class MDPWrapperBase {
 public:
  using PPIO = PPUtil::PPIO;
  using PortInfo = NSCam::NSImgStream::PortInfo;
  using CropInfo = NSCam::NSImgStream::CropInfo;
  using TuningPQInfo = mtk::isphal::PQInfo;
  struct MDPOutput {
    PortInfo mPortInfo;
    CropInfo mCropInfo;

    MBOOL mDummy = MFALSE;
    MDPOutput() {}
    MDPOutput(PortInfo portInfo, CropInfo cropInfo)
        : mPortInfo(portInfo), mCropInfo(cropInfo) {}
    // MDPOutput(Output output, MCropRect cropRect, DpPqParam
    // pqParam):mOutput(output),mCropRect(cropRect),mPqParam(pqParam){}
  };
  typedef std::vector<MDPOutput> OUTPUT_ARRAY;
  typedef std::vector<PPIO> PPIO_OUTPUT_ARRAY;
  virtual ~MDPWrapperBase() {}
  virtual MUINT32 getNumOutPort() const = 0;
  virtual MBOOL process(MUINT32 scenarioFPS,
                        mcam::IImageBuffer* src,
                        const PPIO_OUTPUT_ARRAY& dst,
                        bool printIO = false,
                        MUINT32 cycleTimeMs = 0,
                        bool tuningEnable = true) = 0;
  virtual MBOOL process(MUINT32 scenarioFPS,
                        mcam::IImageBuffer* src,
                        mcam::IImageBuffer* dst,
                        bool printIO = false,
                        MUINT32 cycleTimeMs = 0) = 0;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_MDPWRAPPERBASE_H_
