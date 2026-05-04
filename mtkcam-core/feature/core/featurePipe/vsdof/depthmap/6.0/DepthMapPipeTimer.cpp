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

#define LOG_TAG "DepthMapPipe/DepthMapPipeTimer"

#include "6.0/DepthMapPipeTimer.h"

#include <algorithm>
#include <memory>

#include "6.0/DepthMapRequest.h"
#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

DepthMapPipeTimer::DepthMapPipeTimer()
    : Timer(), mDepthReady(false), mDepthMark(), mDepthFPSCounter(NULL) {}

DepthMapPipeTimer::~DepthMapPipeTimer() {
  mDepthFPSCounter = NULL;
}

void DepthMapPipeTimer::setDepthFPSCounter(FPSCounter* counter) {
  mDepthFPSCounter = counter;
}

void DepthMapPipeTimer::markDepthDone() {
  if (!mDepthReady) {
    mDepthReady = true;
    mDepthMark = Timer::getTimeSpec();
  }
}

void DepthMapPipeTimer::showTotalSummary(const uint32_t& reqNo,
                                         const bool& isFEFM) {
  uint32_t overall = getElapsedOverall();
  uint32_t root = getElapsedRoot();
  uint32_t fefm = getElapsedFEFM();
  uint32_t fefmDrv = getElapsedFEFMDrv();
  uint32_t n3dWarping = getElapsedN3DWarping();
  uint32_t n3d = n3dWarping;
  uint32_t n3dLearning = getElapsedN3DLearning();
  uint32_t me = getElapsedME();
  uint32_t meAcqureMap = getElapsedMEAcquireMap();
  uint32_t mePowerSaving = getElapsedMEPowerSaving();
  uint32_t meRotateMap = getElapsedMERotateMap();
  uint32_t meDrv = getElapsedMEDrv();
  uint32_t wpe = getElapsedWPE();
  uint32_t wpeDrv = getElapsedWPEDrv();
  uint32_t dvs = getElapsedDVS();
  uint32_t dvsDrv = getElapsedDVSDrv();
  uint32_t dvp = getElapsedDVP();
  uint32_t dvpDrv = getElapsedDVPDrv();
  uint32_t gf = getElapsedGF();
  uint32_t gfAlgo = getElapsedGFALGO();
  uint32_t gfaf = getElapsedGFAF();
  uint32_t gfafAlgo = getElapsedGFAFALGO();
  uint32_t dvgf = getElapsedDVGF();
  uint32_t dvgfPreProcAlgo = getElapsedDVGFPreProcALGO();
  uint32_t dvgfDrv = getElapsedDVGFDrv();
  uint32_t dvgfPostProcAlgo = getElapsedDVGFPostProcALGO();
  uint32_t dldepth = getElapsedDLDepth();
  uint32_t dldepthAlgo = getElapsedDLDepthAlgo();
  uint32_t slant = getElapsedSlant();
  uint32_t slantDrv = getElapsedSlantDrv();
  uint32_t nnRz = getElapsedNNRz();

  (void)overall;

  uint32_t perframe = root +
                      std::max(n3d + wpe + dvs, me) +
                      std::max(dvp + dldepth + slant, gfaf) +
                      gf + nnRz;
  double depthFPS = 0;
  if (mDepthFPSCounter) {
    mDepthFPSCounter->update(mDepthMark);
    depthFPS = mDepthFPSCounter->getFPS();
  }

  VSDOF_LOGD("[REQ#%6u)][isFEFM:%3d][Root(%3u)]"
             "[FEFM(%3u/%3u)]"
             "[N3D(warp:%3u/%3u)/(learn:%3u)]"
             "[ME(acq:%3u/ps:%3u/rot:%3u/drv:%3u/%3u)]"
             "[WPE(%3u/%3u)][DVS(%3u/%3u)][GFAF(%3u/%3u)]"
             "[DVP(%3u/%3u)][DLDEPTH(%3u/%3u)][SLANT(%3u/%3u)]"
             "[GF(%3u/%3u) DVGF(%3u/%3u/%3u/%3u)]"
             "[NNRz(%3u)][Perframe:%3u][FPS:%.2f]",
             reqNo, isFEFM, root,
             fefmDrv, fefm,
             n3dWarping, n3d, n3dLearning,
             meAcqureMap, mePowerSaving, meRotateMap, meDrv, me,
             wpeDrv, wpe, dvsDrv, dvs, gfafAlgo, gfaf,
             dvpDrv, dvp, dldepthAlgo, dldepth, slantDrv, slant,
             gfAlgo, gf, dvgfPreProcAlgo, dvgfDrv, dvgfPostProcAlgo, dvgf,
             nnRz, perframe, depthFPS);
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
