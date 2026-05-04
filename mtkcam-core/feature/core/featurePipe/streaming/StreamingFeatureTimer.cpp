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

#include "featurePipe/streaming/StreamingFeatureTimer.h"

#include <algorithm>

#include "DebugControl.h"
#define PIPE_CLASS_TAG "Timer"
#define PIPE_TRACE TRACE_STREAMING_FEATURE_TIMER
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

StreamingFeatureTimer::StreamingFeatureTimer()
    : Timer(), mDisplayReady(MFALSE), mDisplayMark(), mFrameMark() {}

MVOID StreamingFeatureTimer::markDisplayDone() {
  if (!mDisplayReady) {
    mDisplayReady = MTRUE;
    mDisplayMark = Timer::getTimeSpec();
    mDisplayLatency = diff(mStart, mDisplayMark);
  }
}

MVOID StreamingFeatureTimer::markFrameDone() {
  mFrameMark = Timer::getTimeSpec();
}

timespec StreamingFeatureTimer::getDisplayMark() {
  return mDisplayMark;
}

timespec StreamingFeatureTimer::getFrameMark() {
  return mFrameMark;
}

MVOID StreamingFeatureTimer::print(MUINT32 requestNo,
                                   MUINT32 recordNo,
                                   MUINT32 mwReqNo,
                                   double displayFPS,
                                   double frameFPS,
                                   MUINT32 displayDur,
                                   MUINT32 frameDur,
                                   double p2InFps,
                                   MUINT32 p2InDur,
                                   MINT32 minFps,
                                   MINT32 maxFps,
                                   MBOOL forceTimerLOGI) {
  MUINT32 total = getElapsed();
  MUINT32 disLtc = mDisplayLatency;
  MUINT32 io = getElapsedPrepareIO();
  MUINT32 depth = getElapsedDepth();
  MUINT32 depthEn = getElapsedEnqueDepth();
  MUINT32 bokeh = getElapsedBokeh();
  MUINT32 bokehEn = getElapsedEnqueBokeh();
  MUINT32 p2sm = getElapsedP2SM();
  MUINT32 p2smEn = getElapsedP2SMEnque();
  MUINT32 p2smTun = getElapsedP2SMTuning();
  MUINT32 eis = getElapsedEIS();
  MUINT32 helper = getElapsedHelper();
  MUINT32 helperMDP = getElapsedHelperMDP();
  MUINT32 tpiMeta = getElapsedTPIMeta();
  MUINT32 async = getElapsedAsync();
  MUINT32 asyncEn = getElapsedEnqueAsync();
  MUINT32 disp = getElapsedTPIDisp();
  MUINT32 dispEn = getElapsedEnqueTPIDisp();

  const MUINT TPI_TIMER_COUNT = 3;
  MUINT32 tpi[TPI_TIMER_COUNT] = {0};
  MUINT32 tpiEn[TPI_TIMER_COUNT] = {0};
  MUINT32 tpiCount = std::min<MUINT32>(TPI_TIMER_COUNT, MAX_TPI_COUNT);
  for (unsigned i = 0; i < tpiCount; ++i) {
    tpiEn[i] = getElapsedEnqueTPI(i);
    tpi[i] = getElapsedTPI(i);
  }
  MUINT32 preTpi[TPI_TIMER_COUNT] = {0};
  MUINT32 preTpiEn[TPI_TIMER_COUNT] = {0};
  MUINT32 preTpiCount = std::min<MUINT32>(TPI_TIMER_COUNT, MAX_TPI_COUNT);
  for (unsigned i = 0; i < tpiCount; ++i) {
    preTpiEn[i] = getElapsedEnquePreTPI(i);
    preTpi[i] = getElapsedPreTPI(i);
  }

  MUINT32 p2a[MAX_P2G_COUNT] = {0};
  MUINT32 p2aEn[MAX_P2G_COUNT] = {0};
  MUINT32 p2aTun[MAX_P2G_COUNT] = {0};
  MUINT32 p2aMDP[MAX_P2G_COUNT] = {0};
  MUINT32 me[MAX_P2G_COUNT] = {0};
  MUINT32 meHW[MAX_P2G_COUNT] = {0};
  MUINT32 meSW[MAX_P2G_COUNT] = {0};
  MUINT32 ds[MAX_P2G_COUNT] = {0};
  MUINT32 dsHW[MAX_P2G_COUNT] = {0};
  MUINT32 dsSW[MAX_P2G_COUNT] = {0};
  MUINT32 dip[MAX_P2G_COUNT] = {0};
  MUINT32 dipHW[MAX_P2G_COUNT] = {0};
  MUINT32 dipSW[MAX_P2G_COUNT] = {0};
  MUINT32 dipEarlyCB[MAX_P2G_COUNT] = {0};
  MUINT32 dipF1[MAX_P2G_COUNT] = {0};
  for (unsigned i = 0; i < MAX_P2G_COUNT; ++i) {
    p2a[i] = getElapsedP2A(i);
    p2aEn[i] = getElapsedEnqueP2A(i);
    p2aTun[i] = getElapsedP2ATuning(i);
    p2aMDP[i] = getElapsedP2AMDP(i);
    me[i] = getElapsedME(i);
    meHW[i] = getElapsedME_HW(i);
    meSW[i] = getElapsedME_SW(i);
    ds[i] = getElapsedDS(i);
    dsHW[i] = getElapsedDS_HW(i);
    dsSW[i] = getElapsedDS_SW(i);
    dip[i] = getElapsedDIP(i);
    dipHW[i] = getElapsedDIP_HW(i);
    dipSW[i] = getElapsedDIP_SW(i);
    dipEarlyCB[i] = getElapsedDIP_EarlyCB(i);
    dipF1[i] = getElapsedDIP_F1(i);
  }

  MUINT32 wp[MAX_WARP_NODE_COUNT] = {0};
  MUINT32 wpWait[MAX_WARP_NODE_COUNT] = {0};
  MUINT32 wpEn[MAX_WARP_NODE_COUNT] = {0};
  MUINT32 wpMDP[MAX_WARP_NODE_COUNT] = {0};
  for (unsigned i = 0; i < MAX_WARP_NODE_COUNT; ++i) {
    wp[i] = getElapsedWarp(i);
    wpWait[i] = getElapsedWarpWait(i);
    wpEn[i] = getElapsedEnqueWarp(i);
    wpMDP[i] = getElapsedWarpMDP(i);
  }

  MUINT32 vmdp[MAX_VMDP_NODE_COUNT] = {0};
  for (unsigned i = 0; i < MAX_VMDP_NODE_COUNT; ++i) {
    vmdp[i] = getElapsedVmdp(i);
  }

  MY_LOGIDC_IF(forceTimerLOGI,
    "Frame timer "
    "[#mr%5d#%5d/%4d][fps{in%.2f(%4u)}{out%.2f(%4u)/%.2f(%4u)}{ae%3d/%3d}]"
    "[t%4d/%4d][io%4d][d%3d/%3d][a(A%3d/%3d/%3d)(B%3d/%3d/%3d)]"
    "[me(A%3d/%3d/%3d)(B%3d/%3d/%3d)][ds(A%3d/%3d/%3d)(B%3d/%3d/%3d)]"
    "[dip(A%3d/%3d/%3d/%3d)(B%3d/%3d/%3d/%3d)][dipF1(A%3d)(B%3d)]"
    "[am(A%3d)(B%3d)][b%3d/%3d]"
    "[ptpi(%3d/%3d)/(%3d/%3d)/(%3d/%3d)]"
    "[tpi(%3d/%3d)/(%3d/%3d)/(%3d/%3d)][vmdp(A%3d)(B%3d)]"
    "[h%3d/%3d/%3d][e%3d]"
    "[warp(A%3d/%3d/%3d/%3d)(B%3d/%3d/%3d/%3d)]"
    "[disp%3d/%3d][async%3d/%3d][p2sm%3d/%3d/%3d]",
    mwReqNo, requestNo, recordNo, p2InFps, p2InDur,
    displayFPS, displayDur, frameFPS, frameDur, minFps, maxFps,
    disLtc, total, io, depth, depthEn, p2a[0], p2aTun[0],
    p2aEn[0], p2a[1], p2aTun[1], p2aEn[1],
    me[0], meSW[0], meHW[0], me[1], meSW[1], meHW[1], ds[0], dsSW[0], dsHW[0],
    ds[1], dsSW[1], dsHW[1], dip[0], dipSW[0], dipEarlyCB[0], dipHW[0],
    dip[1], dipSW[1], dipEarlyCB[1], dipHW[1], dipF1[0], dipF1[1],
    p2aMDP[0], p2aMDP[1], bokeh, bokehEn,
    preTpi[0], preTpiEn[0], preTpi[1], preTpiEn[1], preTpi[2], preTpiEn[2],
    tpi[0], tpiEn[0], tpi[1], tpiEn[1], tpi[2], tpiEn[2], vmdp[0], vmdp[1],
    helper, tpiMeta, helperMDP, eis,
    wp[0], wpWait[0], wpEn[0], wpMDP[0], wp[1], wpWait[1], wpEn[1], wpMDP[1],
    disp, dispEn, async, asyncEn, p2sm, p2smTun, p2smEn);

#if defined(DEBUG_TIMER) && (DEBUT_TIMER == 1)
  {
    MUINT32 t1 = getElapsedT1();
    MUINT32 t2 = getElapsedT2();
    MUINT32 t3 = getElapsedT3();
    MUINT32 t4 = getElapsedT4();
    MY_LOGID_IF(forceTimerLOGI, "Frame [t1%5d][t2%5d][t3%5d][t4%5d]",
                requestNo, t1, t2, t3, t4);
  }
#endif
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
