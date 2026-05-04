/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2017. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "MfllCore/Mrp"

#include "MfllFeatureMrp.h"
#include <mtkcam-core/feature/mfnr/MfllLog.h>
#include "MfllCore.h"

#include <vector>

using std::vector;

namespace mfll {

static std::vector<enum EventType> EVENTS_TO_LISTEN_INITIALIZER(void) {
  std::vector<enum EventType> v;
#define LISTEN(x) v.push_back(x)
  LISTEN(EventType_EncodeYuvGolden);
  LISTEN(EventType_Bss);
  LISTEN(EventType_CaptureBfme);
  LISTEN(EventType_CaptureDs);
  LISTEN(EventType_CaptureVb);
  LISTEN(EventType_MotionEstimation);
  LISTEN(EventType_MotionCompensation);
  LISTEN(EventType_Blending);
  LISTEN(EventType_Mixing);
#undef LISTEN
  return v;
}

static vector<enum EventType> g_eventsToListen = EVENTS_TO_LISTEN_INITIALIZER();

MfllFeatureMrp::MfllFeatureMrp(void) {
  m_mrpMode = MrpMode_BestPerformance;
}

MfllFeatureMrp::~MfllFeatureMrp(void) {}

void MfllFeatureMrp::onEvent(enum EventType /* t */,
                             MfllEventStatus_t& /* status */,
                             void* /* mfllCore */,
                             void* /* param1 */,
                             void* /* param2 */
) {}

void MfllFeatureMrp::doneEvent(enum EventType t,
                               MfllEventStatus_t& status,
                               void* mfllCore,
                               void* param1,
                               void* /* param2 */) {
  enum MfllErr err = MfllErr_Ok;

  mfllLogD("Mrp-doneEvent: %s", IMfllCore::getEventTypeName(t));
  mfllLogD("status.ignore = %d", status.ignore);

  switch (t) {
    /* release RAW buffers */
    case EventType_EncodeYuvGolden:
      releaseBaseRawBuffer(reinterpret_cast<IMfllCore*>(mfllCore));
      break;

    case EventType_Bss:
      releaseReferenceRawBuffers(reinterpret_cast<IMfllCore*>(mfllCore));
      break;

    case EventType_CaptureBfme:
      releaseBfmeRelatedBuffers(reinterpret_cast<IMfllCore*>(mfllCore),
                                MFLL_VOID2UINT(param1));
      break;

    case EventType_CaptureDs:
      releaseDsRelatedBuffers(reinterpret_cast<IMfllCore*>(mfllCore),
                              MFLL_VOID2UINT(param1));
      break;

    case EventType_CaptureVb:
      break;

    case EventType_MotionEstimation:
      break;

    case EventType_MotionCompensation:
      releaseMemcRelatedBuffers(reinterpret_cast<IMfllCore*>(mfllCore),
                                MFLL_VOID2UINT(param1));
      break;

    case EventType_Blending:
      releaseStageBlending(reinterpret_cast<IMfllCore*>(mfllCore),
                           MFLL_VOID2UINT(param1));
      break;

    case EventType_Mixing:
      releaseStageMixing(reinterpret_cast<IMfllCore*>(mfllCore));
      break;
    default:
      // do nothing
      break;
  }  // switch(t)
}

vector<enum EventType> MfllFeatureMrp::getListenedEventTypes(void) {
  return g_eventsToListen;
}

void MfllFeatureMrp::releaseReferenceRawBuffers(IMfllCore* pCore) {
  unsigned int frameNum = pCore->getCaptureFrameNum();

  mfllFunctionIn();
  mfllTraceCall();

  for (int i = 1; i < static_cast<int>(frameNum); i++) {
    mfllLogD("%s: release raw buffer %d", __FUNCTION__, i);
    pCore->releaseBuffer(MfllBuffer_Raw, i);
    mfllLogD("%s: release rrzo buffer %d", __FUNCTION__, i);
    pCore->releaseBuffer(MfllBuffer_Rrzo, i);
  }

  mfllFunctionOut();
}

void MfllFeatureMrp::releaseBaseRawBuffer(IMfllCore* pCore) {
  mfllFunctionIn();
  mfllTraceCall();

  mfllLogD("%s: release raw buffer %d", __FUNCTION__, 0);
  pCore->releaseBuffer(MfllBuffer_Raw, 0);
  mfllLogD("%s: release rrzo buffer %d", __FUNCTION__, 0);
  pCore->releaseBuffer(MfllBuffer_Rrzo, 0);

  mfllFunctionOut();
}
void MfllFeatureMrp::releaseBfmeRelatedBuffers(IMfllCore* pCore,
                                               unsigned int index) {
  mfllFunctionIn();
  mfllTraceCall();

  // mfllLogD("%s: release qyuv buffer %d", __FUNCTION__, index);
  // pCore->releaseBuffer(MfllBuffer_QYuv, index);

  mfllFunctionOut();
}
void MfllFeatureMrp::releaseDsRelatedBuffers(IMfllCore* pCore,
                                             unsigned int index) {
  mfllFunctionIn();
  mfllTraceCall();

  // if (index > 0) {
  //   mfllLogD("%s: release warping buffer %d", __FUNCTION__, index);
  //   pCore->releaseBuffer(MfllBuffer_WarpingMap, index - 1);
  // }

  // mfllLogD("%s: release yuv buffer %d", __FUNCTION__, index);
  // pCore->releaseBuffer(MfllBuffer_FullSizeYuv, index);

  mfllFunctionOut();
}

void MfllFeatureMrp::releaseMemcRelatedBuffers(IMfllCore* pCore,
                                               unsigned int index) {
  mfllFunctionIn();
  mfllTraceCall();

  // mfllLogD("%s: release bfme buffer %d", __FUNCTION__, index + 1);
  // pCore->releaseBuffer(MfllBuffer_BfmeYuv, index + 1);

  // memc index is not sync with memc instance index
  // pCore->releaseBuffer(MfllBuffer_AlgorithmWorking, index);

  mfllFunctionOut();
}

void MfllFeatureMrp::releaseStageBlending(IMfllCore* pCore,
                                          unsigned int index) {
  unsigned int frameBlendTimes = pCore->getBlendFrameNum() - 1;

  mfllFunctionIn();
  mfllTraceCall();

  // mfllLogD3("%s: release ds pyramid %d", __FUNCTION__, index);
  // pCore->releaseBuffer(MfllBuffer_DsYuv, index);

  // mfllLogD3("%s: release ds pyramid %d", __FUNCTION__, index + 1);
  // pCore->releaseBuffer(MfllBuffer_DsYuv, index + 1);

  mfllLogD3("%s: release idi %d", __FUNCTION__, index);
  pCore->releaseBuffer(MfllBuffer_DifferenceImage, index);

  mfllLogD3("%s: release conf map %d", __FUNCTION__, index);
  pCore->releaseBuffer(MfllBuffer_ConfidenceMap, index);

  mfllLogD3("%s: release vb %d", __FUNCTION__, index + 1);
  pCore->releaseBuffer(MfllBuffer_ValidBit, index + 1);

  mfllFunctionOut();
}

void MfllFeatureMrp::releaseStageMixing(IMfllCore* pCore) {
  mfllFunctionIn();
  mfllTraceCall();

  pCore->releaseBuffer(MfllBuffer_BaseYuv);
  pCore->releaseBuffer(MfllBuffer_ReferenceYuv);
  pCore->releaseBuffer(MfllBuffer_BlendedYuv);
  pCore->releaseBuffer(MfllBuffer_MixedYuvWorking);
  pCore->releaseBuffer(MfllBuffer_MixedYuvDebug);
  pCore->releaseBuffer(MfllBuffer_WeightingIn);
  pCore->releaseBuffer(MfllBuffer_WeightingOut);
  pCore->releaseBuffer(MfllBuffer_TNCSOWorking);
  pCore->releaseBuffer(MfllBuffer_TnrStaIn);
  pCore->releaseBuffer(MfllBuffer_TnrStaOut);
  pCore->releaseBuffer(MfllBuffer_TnrMotion);

  mfllLogD("%s: release bfme buffer %d", __FUNCTION__, 0);
  pCore->releaseBuffer(MfllBuffer_BfmeYuv, 0);

  for (auto i = 0; i < pCore->getMemcInstanceNum(); i++) {
    pCore->releaseBuffer(MfllBuffer_AlgorithmWorking, i);
  }

  mfllFunctionOut();
}
}  // namespace mfll
