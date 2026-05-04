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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#define LOG_TAG "MfllCore/Strategy"

#include <modules/strategy/2.1/MfllStrategy.h>

// MFNR public headers
#include <mtkcam-core/feature/mfnr/MfllLog.h>
#include <mtkcam-core/feature/mfnr/MfllProperty.h>

// MTKCAM
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>  // NSCam::SENSOR_SCENARIO_ID_NORMAL_CAPTURE
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/hw/HwInfoHelper.h>  // NSCamHw::HwInfoHelper

// STL
#include <chrono>
#include <fstream>
#include <memory>

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;

namespace mfll {

//-----------------------------------------------------------------------------
std::shared_ptr<IMfllStrategy> IMfllStrategy::createInstance() {
  return std::make_shared<MfllStrategy>();
}
//-----------------------------------------------------------------------------
// MfllStrategy implementation
//-----------------------------------------------------------------------------
MfllStrategy::MfllStrategy()
    : m_captureFrameNum(MFLL_CAPTURE_FRAME),
      m_blendFrameNum(MFLL_BLEND_FRAME) {
  mfllTraceCall();
}
//-----------------------------------------------------------------------------
MfllStrategy::~MfllStrategy() {
  // wait future done (timeout 1 second)
  if (MFLL_LIKELY(m_futureWorkingBuffer.valid())) {
    try {
      auto _status = m_futureWorkingBuffer.wait_for(std::chrono::seconds(1));
      if (MFLL_UNLIKELY(_status != std::future_status::ready)) {
        mfllLogE("wait future status is not ready");
      }
    } catch (std::exception&) {
      mfllLogE("m_futureWorkingBuffer::wait_for throws exception");
    }
  }
}
//-----------------------------------------------------------------------------
enum MfllErr MfllStrategy::init(int openId) {
  mfllTraceCall();
  m_openId = openId;
  return MfllErr_Ok;
}
//-----------------------------------------------------------------------------
enum MfllErr MfllStrategy::queryStrategy(const MfllStrategyConfig_t& cfg,
                                         MfllStrategyConfig_t* out) {
  mfllTraceCall();

  std::shared_ptr<CaptureTuningProvider> tuning_provider =
      std::make_shared<CaptureTuningProvider>(m_openId);

  m_mfnrParam = tuning_provider->query<isp_mfnr_Param>(
      NSIspTuning::EFeature_Capture_mfnr, NSIspTuning::EStage_T::EStage_P1,
      cfg.isFlash ? NSIspTuning::EFlash_MainFlash : NSIspTuning::EFlash_No,
      MFALSE, cfg.sensorMode);

  m_captureFrameNum = m_mfnrParam->capture_M;
  m_blendFrameNum = m_mfnrParam->blend_N;
  m_isFullSizeMc = 1;
  CAT_LOGD("[CAT][MFNR] frames_db:%d", m_mfnrParam->capture_M);

  /* default Config */
  MfllStrategyConfig_t finalCfg = cfg;

  finalCfg.frameCapture = m_captureFrameNum;
  finalCfg.frameBlend = m_blendFrameNum;
  finalCfg.isFullSizeMc = m_isFullSizeMc;

  //-------------------------------------------------------------------------
  // query if it's necessary to do MFNR
  //-------------------------------------------------------------------------
  /* checks ISO only */
  {
    std::shared_ptr<CaptureTuningProvider> tuning_provider_ =
        std::make_shared<CaptureTuningProvider>(m_openId);

    m_mfnrThresParam = tuning_provider_->query<isp_mfnrthres_Param>(
        NSIspTuning::EFeature_Capture_mfnr, NSIspTuning::EStage_T::EStage_P1,
      cfg.isFlash ? NSIspTuning::EFlash_MainFlash : NSIspTuning::EFlash_No,
      MFALSE, cfg.sensorMode);
    // MFNR (without changing pline mechanism), on/off by iso threshold
    // no changing Pline, capture iso = preview iso
    if (cfg.iso > m_mfnrThresParam->iso_th)
      finalCfg.enableMfb = 1;
    else
      finalCfg.enableMfb = 0;

    // query downscale tuning setting: iso threshold to trigger downscale yuv
    // and downscale ratio
    // mfllLogW("TODO: Please fix me <enableDownscale>");
    finalCfg.enableDownscale =
        MfllProperty::readProperty(Property_ForceDownscale, 0);
    finalCfg.downscaleRatio = 0;
    finalCfg.downscaleDividend =
        MfllProperty::readProperty(Property_ForceDownscaleDividend, 16);
    finalCfg.downscaleDivisor =
        MfllProperty::readProperty(Property_ForceDownscaleDivisor, 16);
    // finalCfg.postrefine_nr = MfllProperty::readProperty(
    //     Property_PostNrRefine, m_mfnrParam->post_refine_en);
    finalCfg.postrefine_mfb =
        MfllProperty::readProperty(Property_PostMfbRefine, 1);
    finalCfg.postrefine_mfb =
        finalCfg.postrefine_nr ? finalCfg.postrefine_mfb : 0;
    finalCfg.iso_th = m_mfnrThresParam->iso_th;

    mfllLogI("iso:%u, origin_iso:%u, mfll_iso_th:%d, "
             "downscale(enabled:%d, ratio:%d, %d/%d), "
             "finalCfg(enableMfb:%d, frameCapture:%d), "
             "postrefine(nr:%d, mfb:%d), aevc(ae:%d, lcso:%d)",
             cfg.iso, cfg.original_iso, m_mfnrThresParam->iso_th,
             finalCfg.enableDownscale, finalCfg.downscaleRatio,
             finalCfg.downscaleDividend, finalCfg.downscaleDivisor,
             finalCfg.enableMfb, finalCfg.frameCapture,
             finalCfg.postrefine_nr, finalCfg.postrefine_mfb,
             finalCfg.aevc_ae_en, finalCfg.aevc_lcso_en);
  }

  //-------------------------------------------------------------------------
  // always force on MFB
  //-------------------------------------------------------------------------
#if MFLL_MFB_ALWAYS_ON
  finalCfg.enableMfb = 1;
#endif

  //-------------------------------------------------------------------------
  // check properties.
  //-------------------------------------------------------------------------
  {
    int bForceMfb = MfllProperty::isForceMfll();

    if (MFLL_UNLIKELY(bForceMfb == 0)) {
      mfllLogD("Force disable MFNR");
      finalCfg.enableMfb = 0;
    } else if (MFLL_UNLIKELY(bForceMfb > 0)) {
      mfllLogD("Force MFNR (bForceMfb:%d)", bForceMfb);
      finalCfg.enableMfb = 1;
    }

    if (finalCfg.enableMfb) {
      int forceExp = MfllProperty::getExposure();
      int forceIso = MfllProperty::getIso();
      int forceCaptureNum = MfllProperty::getCaptureNum();
      int forceBlendNum = MfllProperty::getBlendNum();
      int forceFullSizeMc = MfllProperty::getFullSizeMc();

      if (MFLL_UNLIKELY(forceExp > 0))
        finalCfg.exp = forceExp * 1000;
      if (MFLL_UNLIKELY(forceIso > 0))
        finalCfg.iso = forceIso;
      if (MFLL_UNLIKELY(forceCaptureNum > 0))
        finalCfg.frameCapture = forceCaptureNum;
      if (MFLL_UNLIKELY(forceBlendNum > 0))
        finalCfg.frameBlend = forceBlendNum;
      if (MFLL_UNLIKELY(forceFullSizeMc >= 0))
        finalCfg.isFullSizeMc = forceFullSizeMc;

      /* calculate either auto iso or auto exposure */
      if (MFLL_LIKELY(forceExp <= 0 && forceIso <= 0)) {
        // general case, do nothing.
      } else if (forceExp > 0 && forceIso > 0) {
        // manual set both exposure and ISO, do nothing.
      } else if (forceExp > 0) {
        /* calculate auto ISO */
        int total = cfg.exp * cfg.iso;
        finalCfg.iso = total / finalCfg.exp;
      } else if (forceIso > 0) {
        int total = cfg.exp * cfg.iso;
        finalCfg.exp = total / finalCfg.iso;
      }
    }
  }

  *out = finalCfg;
  return MfllErr_Ok;
}
}  // namespace mfll
