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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_READBACKUTIL_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_READBACKUTIL_H_

#include <mtkcam-interfaces/utils/ndd/ndd_autogen_def.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <p2g/common/GSync.h>
#include <p2g/wrapper/StageUtil.h>
#include <p2g/wrapper/Wrapper.h>
#include <p2g/pathEngine/PathEngine_enumerate.h>
#include <memory>
#include <vector>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {
namespace ReadbackUtil {

static bool needReadBack(const PEU_Type& peuType);
static bool needReadBack(const PEU_DATA_TYPE& dataType);
static TuningUtils::eModule
  getModule(const PEU_PORT& port, const PEU_Stage& stage,
            const PEU_Type& type);

class ReadBackData {
 public:
  explicit ReadBackData(const PassData& passData) : mPassData(passData) {}
  void operator()(const LazyImg& img,
                  const PortParams& params);
  void operator()(const IMetadataPtr& meta,
                  const PortParams& params);
  void setDSInfo(const MCNR::DSInfo& dsInfo);

 private:
  MVOID readbackBuf(const char* pUserName,
                    const std::shared_ptr<TuningUtils::IOdtUtils>& odt,
                    const MINT32 frameId,
                    const TuningUtils::eModule& module,
                    const MINT32 stage,
                    const unsigned layer,
                    const MINT32 action,
                    mcam::IImageBuffer* out_pImgBuf);

 private:
  PassData mPassData;
  MCNR::DSInfo mDSInfo;
};

class ReadBackBufferCtrl {
 public:
  explicit ReadBackBufferCtrl(const PassData& passData) : mPassData(passData) {}
  void operator() (LazyImg& in, LazyImg& out,
              LazyImg& loop, const PortParams& params);
  void setDSInfo(const MCNR::DSInfo& dsInfo) {mDSInfo = dsInfo;}
 private:
  PassData mPassData;
  MCNR::DSInfo mDSInfo;
};

class AcquireBuffer {
 public:
  explicit AcquireBuffer(const PassData& passData) : mPassData(passData) {}
  void operator() (const LazyImg& img, const PortParams& params);
 private:
  PassData mPassData;
};

bool tryReadback(const FrameSetting& setting,
                 const PEU& peu);
void refillReadbackBuffer(std::vector<IO>& ios, Path& path);
void acquireBuffer(std::vector<IO>& ios, Path& path);
void readbackBuf(const char* pUserName,
                 const std::shared_ptr<TuningUtils::IOdtUtils>& odt,
                 const MINT32 frameId,
                 const TuningUtils::eModule& module,
                 const MINT32 stage,
                 const unsigned layer,
                 const MINT32 action,
                 mcam::IImageBuffer* out_pImgBuf);
void readbackSwData(IO& io,
                    const std::shared_ptr<TuningUtils::IOdtUtils>& odtUtil);

}  // namespace ReadbackUtil
}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_READBACKUTIL_H_
