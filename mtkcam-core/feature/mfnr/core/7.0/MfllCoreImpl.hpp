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

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#ifndef FEATURE_MFNR_CORE_7_0_MFLLCOREIMPL_HPP_
#define FEATURE_MFNR_CORE_7_0_MFLLCOREIMPL_HPP_

using NSCam::TuningUtils::IOdtUtils;
using NSCam::TuningUtils::eModule;

namespace mfll {

#if !defined(MFLL_PYRAMID_SIZE) || MFLL_PYRAMID_SIZE < 2
#error "MFLL_PYRAMID_SIZE is not defined or less then 2."
#elif MFLL_PYRAMID_SIZE > MFLL_MAX_PYRAMID_SIZE
#error "MFLL_PYRAMID_SIZE is larger than MFLL_MAX_PYRAMID_SIZE."
#endif

enum MfllErr MfllCore::do_Init(const MfllConfig_t& cfg) {
  MfllErr err = MfllErr_Ok;
  /* copy configuration */
  /* Update catprue frame number and blend frame number */
  m_iso = cfg.iso;
  m_exposure = cfg.exp;
  m_frameBlend = cfg.blend_num;
  m_frameCapture = cfg.capture_num;
  m_sensorId = cfg.sensor_id;
  m_shotMode = cfg.mfll_mode;
  m_rwbMode = cfg.rwb_mode;
  m_mrpMode = cfg.mrp_mode;
  m_memcMode = cfg.memc_mode;
  m_isFullSizeMc = cfg.full_size_mc != 0 ? 1 : 0;

  /**
   *  Using (number of blending - 1) as MEMC threads num
   *  or the default should be m_memcInstanceNum = MFLL_MEMC_THREADS_NUM;
   */
  m_memcInstanceNum = m_frameBlend - 1;

  /* update debug info */
  m_dbgInfoCore.frameCapture = m_frameCapture;
  m_dbgInfoCore.frameBlend = m_frameBlend;
  m_dbgInfoCore.iso = m_iso;
  m_dbgInfoCore.exp = m_exposure;
  m_dbgInfoCore.ori_iso = cfg.original_iso;
  m_dbgInfoCore.ori_exp = cfg.original_exp;
  if (isMfllMode(m_shotMode))
    m_dbgInfoCore.shot_mode = 1;
  else if (isAisMode(m_shotMode))
    m_dbgInfoCore.shot_mode = 2;
  else
    m_dbgInfoCore.shot_mode = 0;
  m_dbgInfoCore.iso_th = cfg.iso_th;
  m_dbgInfoCore.aevc_ae_en = cfg.aevc_ae_en;
  m_dbgInfoCore.aevc_lcso_en = cfg.aevc_lcso_en;
  /* assign pointers to real buffer */
  m_ptrImgYuvBase = &(m_imgDsYuvs[0]);
  m_ptrImgYuvRef = &(m_imgDsYuvs[1]);
  m_ptrImgYuvBlended = &(m_imgDsYuvs[0]);
  m_ptrImgWeightingIn = &(m_imgWeightings[0]);
  m_ptrImgWeightingOut = &(m_imgWeightings[1]);

  /* create MEMC instance */
  for (size_t i = 0; i < getMemcInstanceNum(); i++) {
    m_spMemc[i] = IMfllMemc::createInstance();
    m_spMemc[i]->setMfllCore(this);
    m_spMemc[i]->setMotionEstimationResolution(m_qwidth, m_qheight);
    if (m_isFullSizeMc)
      m_spMemc[i]->setMotionCompensationResolution(m_width, m_height);
    else
      m_spMemc[i]->setMotionCompensationResolution(m_qwidth, m_qheight);

    /* set thread priority to algorithm threads */
    // {{{
    // Changes the current thread's priority, the algorithm threads will
    // inherits this value.
    int _priority = MfllProperty::readProperty(Property_AlgoThreadsPriority,
                                               MFLL_ALGO_THREADS_PRIORITY);
    int _oripriority = 0;
    // We give higher thread priority at the first MEMC thread because we
    // want the first MEMC finished ASAP.
    int _result = setThreadPriority(_priority - (i == 0 ? 1 : 0), _oripriority);
    if (MFLL_UNLIKELY(_result != 0)) {
      mfllLogW("set algo threads priority failed(err=%d)", _result);
    } else {
      mfllLogD3("set algo threads priority to %d", _priority);
    }
    // }}}

    // init MEMC
    if (MFLL_UNLIKELY(m_spMemc[i]->init() != MfllErr_Ok)) {
      mfllLogE("%s: init MfllMemc failed with code", __FUNCTION__);
    }

    // algorithm threads have been forked,
    // if priority set OK, reset it back to the original one
    if (MFLL_LIKELY(_result == 0)) {
      _result = setThreadPriority(_oripriority, _oripriority);
      if (MFLL_UNLIKELY(_result != 0)) {
        mfllLogE("set priority back failed, weird!");
      }
    }
  }

  if (!IMetadata::getEntry<MINT32>(
      reinterpret_cast<IMetadata*>(cfg.halMetaIn),
      MTK_FEATURE_CAPTURE_COLORSPACE, m_colorSpace)) {
    mfllLogW("Cannot get request color space!!");
  }

  NSCam::CaptureAIColor::ICaptureAIColor::InitParam param;
  param.appMetadata = reinterpret_cast<IMetadata*>(cfg.appMetaIn);
  param.halMetadata = reinterpret_cast<IMetadata*>(cfg.halMetaIn);
  param.sensorID = cfg.sensor_id;
  m_spAiColor = NSCam::CaptureAIColor::ICaptureAIColor::createInstance(param);
  if (MFLL_UNLIKELY(m_spAiColor.get() == NULL)) {
    mfllLogE("%s: create ICaptureAIColor instance failed", __FUNCTION__);
    err = MfllErr_CreateInstanceFailed;
  } else {
    bool res = m_spAiColor->init();
    m_enableAIcolor = m_spAiColor->propose();
    if (m_qwidth > m_enableAIcolor.limit_yuv_width * 24  ||
        m_qheight > m_enableAIcolor.limit_yuv_height * 24 ||
        res == false) {
      mfllLogE("%s: qyuv size(%d, %d) is over limit size(%d,%d),"
        "or init result(%d), disable AI-color/NREE" , __FUNCTION__,
        m_qwidth, m_qheight, m_enableAIcolor.limit_yuv_width * 24,
        m_enableAIcolor.limit_yuv_height * 24, res);
      m_enableAIcolor.enable = false;
      m_enableAIcolor.enable_nr = false;
      m_enableAIcolor.enable_ee = false;
    }
  }

  std::shared_ptr<IOdtUtils> pOdtUtils = IOdtUtils::getInstance(m_sensorId);
  if (pOdtUtils->is_enable()) {
    bool color_odt = pOdtUtils->is_enable(eModule::kCSMCSI,
                                          NSIspTuning::EStage_AFBLD_CSMCS_F1);
    if (m_enableAIcolor.enable != color_odt) {
      mfllLogE("%s: enableAIcolor:%d != color_odt:%d, force set to %d",
        __FUNCTION__, m_enableAIcolor.enable, color_odt, color_odt);
      m_enableAIcolor.enable = color_odt;
    }
  }
  mfllLogD("enableAIcolor:%d, NR:%d, EE:%d",
    m_enableAIcolor.enable, m_enableAIcolor.enable_nr,
    m_enableAIcolor.enable_ee);

  if (MFLL_LIKELY(m_mrpMode == MrpMode_BestPerformance)) {
    tellsFutureAllocateMemory();
  } else {
    tellsFutureAllocateMemoryLite();
  }

lbExit:
  return err;
}

enum MfllErr MfllCore::do_Capture(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;

  {
    /**
     *  N O T I C E
     *
     *  Aquire buffers should be invoked by MfllCapturer
     *  1. IMfllCore::doAllocRawBuffer
     *  2. IMfllCore::doAllocQyuvBuffer
     */
    /* check if IMfllCapturer has been assigned */
    if (MFLL_UNLIKELY(m_spCapturer.get() == NULL)) {
      mfllLogD3("%s: create MfllCapturer", __FUNCTION__);
      m_spCapturer = IMfllCapturer::createInstance();
      if (m_spCapturer.get() == NULL) {
        mfllLogE("%s: create MfllCapturer instance", __FUNCTION__);
        err = MfllErr_CreateInstanceFailed;
        goto lbExit;
      }
    }

    std::vector<std::shared_ptr<IMfllImageBuffer>*> raws;
    std::vector<std::shared_ptr<IMfllImageBuffer>*> rrzos;
    std::vector<MfllMotionVector_t*> gmvs;
    std::vector<int> rStatus;

    /* resize first */
    raws.resize(getCaptureFrameNum());
    rrzos.resize(getCaptureFrameNum());
    gmvs.resize(getCaptureFrameNum());
    rStatus.resize(getCaptureFrameNum());

    /* prepare output buffer */
    for (int i = 0; i < static_cast<int>(getCaptureFrameNum()); i++) {
      raws[i] = &m_imgRaws[i].imgbuf;
      rrzos[i] = &m_imgRrzos[i].imgbuf;
      gmvs[i] = &m_globalMv[i];
      rStatus[i] = 0;
    }

    /* register event dispatcher and set MfllCore instance */
    m_spCapturer->setMfllCore(reinterpret_cast<IMfllCore*>(this));
    err = m_spCapturer->registerEventDispatcher(m_event);

    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: MfllCapture::registerEventDispatcher failed with code %d",
               __FUNCTION__, err);
      goto lbExit;
    }

    /* Catpure frames */
    mfllLogD3("Capture frames!");

    err = m_spCapturer->captureFrames(getCaptureFrameNum(), raws, rrzos, gmvs,
                                      rStatus);
    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: MfllCapture::captureFrames failed with code %d",
               __FUNCTION__, err);
      goto lbExit;
    }
    /* check if force set GMV to zero */
    if (MFLL_UNLIKELY(m_spProperty->getForceGmvZero() > 0)) {
      for (int i = 0; i < MFLL_MAX_FRAMES; i++) {
        m_globalMv[i].x = 0;
        m_globalMv[i].y = 0;
      }
    } else if (m_spProperty->getForceGmv(m_globalMv)) {
      mfllLogI("%s: force set Gmv as manual setting", __FUNCTION__);
      for (int i = 0; i < MFLL_MAX_FRAMES; i++) {
        mfllLogI("%s: m_globalMv[%d](x,y) = (%d, %d)", __FUNCTION__, i,
                 m_globalMv[i].x, m_globalMv[i].y);
      }
    }

    // {{{ checks captured buffers
    /* check result, resort buffers, and update frame capture number and blend
     * number if need */
    {
      std::vector<ImageBufferPack> r;     // raw buffer;
      std::vector<ImageBufferPack> z;     // rrzo buffer;
      std::vector<MfllMotionVector_t> m;  // motion

      r.resize(getCaptureFrameNum());
      z.resize(getCaptureFrameNum());
      m.resize(getCaptureFrameNum());

      size_t okCount = 0;  // counting ok frame numbers

      /* check the status from Capturer, if status is 0 means ok */
      for (size_t i = 0, j = 0; i < (size_t)getCaptureFrameNum(); i++) {
        /* If not failed, save to stack */
        if (rStatus[i] == 0) {
          r[j] = m_imgRaws[i];
          z[j] = m_imgRrzos[i];
          m[j] = m_globalMv[i];
          okCount++;
          j++;
        }
      }

      m_dbgInfoCore.frameCapture = okCount;
      m_dbgInfoCore.frameMaxCapture = getCaptureFrameNum();
      m_dbgInfoCore.frameMaxBlend = getBlendFrameNum();

      mfllLogD3("capture done, ok count=%zu, num of capture = %u", okCount,
                getCaptureFrameNum());

      m_caputredCount = okCount;

      /* if not equals, something wrong */
      if (okCount != (size_t)getCaptureFrameNum()) {
        /* sort available buffers continuously */
        for (size_t i = 0; i < okCount; i++) {
          m_imgRaws[i] = r[i];
          m_imgRrzos[i] = z[i];
          m_globalMv[i] = m[i];
        }

        /* boundary blending frame number */
        if (getBlendFrameNum() > okCount) {
          m_dbgInfoCore.frameBlend = okCount;
          /* by pass un-necessary operation due to no buffer, included the last
           * frame */
          for (size_t i = (okCount <= 0 ? 0 : okCount - 1);
               i < getBlendFrameNum(); i++) {
            m_bypass.bypassMotionEstimation[i] = 1;
            m_bypass.bypassMotionCompensation[i] = 1;
            m_bypass.bypassBlending[i] = 1;
            m_bypass.bypassEncodeQYuv[i] = 1;
            m_bypass.bypassEncodeBfme[i] = 1;
          }
        }

        /* if okCount <= 0, it means no source image can be used, ignore all
         * operations */
        if (MFLL_UNLIKELY(okCount <= 0)) {
          mfllLogE(
              "%s: okCount <= 0, no source image can be used, "
              "ignore all operations.(SF, BASEYUV, MIX)",
              __FUNCTION__);
          m_bypass.bypassEncodeYuvBase = 1;
          m_bypass.bypassEncodeYuvGolden = 1;
          m_bypass.bypassMixing = 1;
        }
      }
    }  // }}}
  }

lbExit:
  return err;
}

enum MfllErr MfllCore::do_CaptureSingle(void* void_index) {
  enum MfllErr err = MfllErr_Ok;

  const unsigned int index = MFLL_VOID2UINT(void_index);

  if (MFLL_LIKELY(index < getCaptureFrameNum())) {
    /**
     *  N O T I C E
     *
     *  Aquire buffers should be invoked by MfllCapturer
     *  1. IMfllCore::doAllocRawBuffer
     *  2. IMfllCore::doAllocQyuvBuffer
     */
    /* check if IMfllCapturer has been assigned */
    if (MFLL_UNLIKELY(m_spCapturer.get() == NULL)) {
      mfllLogD3("%s: create MfllCapturer", __FUNCTION__);
      m_spCapturer = IMfllCapturer::createInstance();
      if (m_spCapturer.get() == NULL) {
        mfllLogE("%s: create MfllCapturer instance", __FUNCTION__);
        err = MfllErr_CreateInstanceFailed;
        goto lbExit;
      }
    }

    if (index == 0) {
      /* check if force set GMV to zero */
      if (MFLL_UNLIKELY(m_spProperty->getForceGmvZero() > 0)) {
        for (int i = 0; i < MFLL_MAX_FRAMES; i++) {
          m_globalMv[i].x = 0;
          m_globalMv[i].y = 0;
        }
        m_byPassGmv = true;
      } else if (m_spProperty->getForceGmv(m_globalMv)) {
        mfllLogI("%s: force set Gmv as manual setting", __FUNCTION__);
        for (int i = 0; i < MFLL_MAX_FRAMES; i++) {
          mfllLogI("%s: m_globalMv[%d](x,y) = (%d, %d)", __FUNCTION__, i,
                   m_globalMv[i].x, m_globalMv[i].y);
        }
        m_byPassGmv = true;
      }
      /* this case is yuv queue, we assume all input frame is Ok. */
      m_dbgInfoCore.frameCapture = m_frameCapture;
      m_dbgInfoCore.frameMaxCapture = getCaptureFrameNum();
      m_dbgInfoCore.frameMaxBlend = getBlendFrameNum();

      /* register event dispatcher and set MfllCore instance */
      m_spCapturer->setMfllCore(reinterpret_cast<IMfllCore*>(this));
      err = m_spCapturer->registerEventDispatcher(m_event);

      if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
        mfllLogE("%s: MfllCapture::registerEventDispatcher failed with code %d",
                 __FUNCTION__, err);
        goto lbExit;
      }
    }

    std::shared_ptr<IMfllImageBuffer>* yuvs;
    std::shared_ptr<IMfllImageBuffer>* qyuvs;
    MfllMotionVector_t* gmvs;
    MfllMotionVector_t gmv_bypass;
    int rStatus;

    /* prepare output buffer */
    {
      yuvs = &m_imgYuvs[index].imgbuf;
      qyuvs = &m_imgQYuvs[index].imgbuf;
      gmvs = (!m_byPassGmv) ? &m_globalMv[index] : &gmv_bypass;
      rStatus = 0;
    }

    /* Catpure frames */
    mfllLogD3("Capture frames!");

    err = m_spCapturer->captureFrames(index, yuvs, qyuvs, gmvs, rStatus);
    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: MfllCapture::captureFrames failed with code %d",
               __FUNCTION__, err);
      goto lbExit;
    }

    /* check the status from Capturer, if status is 0 means ok */
    if (MFLL_UNLIKELY(rStatus != 0)) {
      mfllLogI("%s: MfllCapture::captureFrames failed with status %d",
               __FUNCTION__, rStatus);
    }
  }

lbExit:
  return err;
}

enum MfllErr MfllCore::do_Bss(intptr_t intptrframeCount) {
  enum MfllErr err = MfllErr_Ok;
  int bssFrameCount = intptrframeCount;

  {
    std::shared_ptr<IMfllBss> bss = IMfllBss::createInstance();
    if (MFLL_UNLIKELY(bss.get() == NULL)) {
      mfllLogE("%s: create IMfllBss instance fail", __FUNCTION__);
      m_dbgInfoCore.bss_enable = 0;
      err = MfllErr_UnexpectedError;
      goto lbExit;
    }
    bss->setMfllCore(this);

    err = bss->init();
    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: init BSS failed, ignore BSS", __FUNCTION__);
      err = MfllErr_UnexpectedError;
      m_dbgInfoCore.bss_enable = 0;
      goto lbExit;
    }

    bss->setUniqueKey(m_uniqueKey);

    std::vector<std::shared_ptr<IMfllImageBuffer> > imgs;
    std::vector<std::shared_ptr<IMfllImageBuffer> > rrzos;
    std::vector<MfllMotionVector_t> mvs;
    std::vector<int64_t> tss = m_timestampSync;

    for (int i = 0; i < bssFrameCount; i++) {
      imgs.push_back(m_imgRaws[i].imgbuf);
      rrzos.push_back(m_imgRrzos[i].imgbuf);
      mvs.push_back(m_globalMv[i]);
    }

    tss.resize(imgs.size(), -1);

    mfllLogD3("%s: RAW domain BSS", __FUNCTION__);
    std::vector<int> newIndex = bss->bss(rrzos, mvs, tss);
    if (newIndex.size() <= 0) {
      mfllLogE("%s: do bss failed", __FUNCTION__);
      err = MfllErr_UnexpectedError;
      goto lbExit;
    }

    // sort items
    std::deque<ImageBufferPack> newRaws;
    std::deque<ImageBufferPack> newRrzos;
    for (int i = 0; i < bssFrameCount; i++) {
      int index = newIndex[i];  // new index
      newRaws.push_back(m_imgRaws[index]);
      newRrzos.push_back(m_imgRrzos[index]);
      m_bssIndex[i] = index;
      mfllLogD3("%s: new index (%u)-->(%d)", __FUNCTION__, i, index);
      /**
       *  mvs will be sorted by Bss, we don't need to re-sort it again,
       *  just update it
       */
      m_globalMv[i] = mvs[i];
    }
    for (int i = 0; i < bssFrameCount; i++) {
      m_imgRaws[i] = newRaws[i];
      m_imgRrzos[i] = newRrzos[i];
    }

    // check frame to skip
    size_t frameNumToSkip = bss->getSkipFrameCount();

    // due to adb force drop
    int forceDropNum = MfllProperty::getDropNum();
    if (MFLL_UNLIKELY(forceDropNum > -1)) {
      mfllLogD("%s: force drop frame count = %d, original bss drop frame = %zu",
               __FUNCTION__, forceDropNum, frameNumToSkip);

      frameNumToSkip = static_cast<size_t>(forceDropNum);
    }

    // due to capture M and blend N
    int frameNumToSkipBase = static_cast<int>(getCaptureFrameNum()) -
                             static_cast<int>(getBlendFrameNum());
    if (MFLL_UNLIKELY(frameNumToSkip < frameNumToSkipBase)) {
      mfllLogD("%s: update drop frame count = %d, original drop frame = %zu",
               __FUNCTION__, frameNumToSkipBase, frameNumToSkip);

      frameNumToSkip = static_cast<size_t>(frameNumToSkipBase);
    }

#if 0
        // test skip all frames
        frameNumToSkip = bssFrameCount - 1;
        // test out-of-range
        frameNumToSkip = 100;
#endif

    if (frameNumToSkip > 0) {
      // get the index of image buffers for releasing due to ignored
      int idxForImages = static_cast<int>(getCaptureFrameNum()) -
                         static_cast<int>(frameNumToSkip);

      // get the infex of operations (including MEMC, blending) to ignore
      int idxForOperation = idxForImages - 1;
      if (idxForOperation < 0) {
        mfllLogE(
            "%s: drop frame number(%zu) is more than capture number(%u), "
            "ignore all frames",
            __FUNCTION__, frameNumToSkip, getCaptureFrameNum());
        idxForOperation = 0;
        idxForImages = 0;
      }
      mfllLogD("%s: skip frame count = %zu", __FUNCTION__, frameNumToSkip);

      if (idxForOperation <= 0) {  // ignore all blending
        mfllLogW("%s: BSS drops all frames, using single capture",
                 __FUNCTION__);
        // ignore encoding YUV base due to no need to blend
        m_bypass.bypassEncodeYuvBase = 1;
        m_bypass.bypassMixing = 1;
        m_bAsSingleFrame = 1;
        if (m_bDoDownscale && m_downscaleDivisor > 0) {  // if support downscale
          if (m_bDoDownscale == false) {
            m_width = m_width * m_downscaleDividend / m_downscaleDivisor;
            m_height = m_height * m_downscaleDividend / m_downscaleDivisor;

            /* update debug info */
            m_dbgInfoCore.blend_yuv_width = m_width;
            m_dbgInfoCore.blend_yuv_height = m_height;
          }
          m_bDoDownscale = true;
          mfllLogI(
              "%s: use downscale yuv size(%u, %u) to blend for single capture",
              __FUNCTION__, m_width, m_height);
        }
      }

      for (size_t i = static_cast<size_t>(idxForOperation); i < MFLL_MAX_FRAMES;
           i++) {
        if (i >= static_cast<size_t>(idxForOperation)) {
          mfllLogD("%s: bypass MEMC/BLD (index = %zu)", __FUNCTION__, i);
          m_bypass.bypassMotionEstimation[i] = 1;
          m_bypass.bypassMotionCompensation[i] = 1;
          m_bypass.bypassBlending[i] = 1;
        }
      }

      for (size_t i = static_cast<size_t>(idxForImages); i < MFLL_MAX_FRAMES;
           i++) {
        if (i >= static_cast<size_t>(idxForImages)) {
          mfllLogD("%s: bypass encodeRawToYuv (index = %zu)", __FUNCTION__, i);
          m_bypass.bypassEncodeQYuv[i] = 1;
          m_bypass.bypassEncodeBfme[i] = 1;
        }
      }
    }
  }

lbExit:
  return err;
}

enum MfllErr MfllCore::do_EncodeQYuv(void* void_index) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_EncodeBfme(void* void_index) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_EncodeDs(void* /*void_index*/) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);
  MfllOperationSync::getInstance()->addJob(MfllOperationSync::JOB_DS);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_EncodeVb(void* /*void_index*/) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);
  MfllOperationSync::getInstance()->addJob(MfllOperationSync::JOB_VB);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_MsBlending(void* /*void_index*/) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);
  MfllOperationSync::getInstance()->addJob(MfllOperationSync::JOB_MSBLD);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_AISeg(void* /*void_index*/) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_EncodeYuvBase(JOB_VOID) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_EncodeYuvGoldenDownscale(JOB_VOID) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_EncodeYuvGolden(JOB_VOID) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_MotionEstimation(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  std::string _log = std::string("start ME") + to_char(index);

  {
    mfllAutoLog(_log.c_str());
    unsigned int memcIndex = index % getMemcInstanceNum();
    std::shared_ptr<IMfllMemc> memc = m_spMemc[memcIndex];
    if (MFLL_UNLIKELY(memc.get() == NULL)) {
      mfllLogE("%s: MfllMemc is necessary to be created first (index=%d)",
               __FUNCTION__, index);
      err = MfllErr_NullPointer;
      goto lbExit;
    }

    err = doAllocMemcWorking(MFLL_INT2VOID(memcIndex));
    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: allocate MEMC working buffer(%d) failed", __FUNCTION__,
               memcIndex);
      err = MfllErr_UnexpectedError;
      goto lbExit;
    }
    /* set motion vector */
    memc->setMotionVector(m_globalMv[index + 1].x, m_globalMv[index + 1].y);
    memc->setAlgorithmWorkingBuffer(m_imgMemc[memcIndex].imgbuf);
    memc->setMeBaseImage(m_imgQYuvs[0].imgbuf);
    memc->setMeRefImage(m_imgQYuvs[index + 1].imgbuf);

    err = memc->motionEstimation();
    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      memc->giveupMotionCompensation();
      mfllLogE("%s: IMfllMemc::motionEstimation failed, returns %d",
               __FUNCTION__, static_cast<int>(err));
      goto lbExit;
    }
  }

lbExit:
  return err;
}

enum MfllErr MfllCore::do_MotionCompensation(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;

  /* using full size YUV if is using full size MC */
  ImageBufferPack* pMcRef =
      (m_isFullSizeMc == 0) ? &m_imgQYuvs[index + 1] : &m_imgYuvs[index + 1];

  {
    unsigned int memcIndex = index % getMemcInstanceNum();
    std::shared_ptr<IMfllMemc> memc = m_spMemc[memcIndex];

    if (MFLL_UNLIKELY(memc.get() == NULL)) {
      mfllLogE("%s: MfllMemc is necessary to be created first (index=%d)",
               __FUNCTION__, index);
      err = MfllErr_NullPointer;
      goto lbExit;
    }

    /* check if we need to do MC or not */
    if (memc->isIgnoredMotionCompensation()) {
      mfllLogD3("%s: ignored motion compensation & blending", __FUNCTION__);
      m_bypass.bypassBlending[index] = 1;
      goto lbExit;
    }

    /* allocate YUV MC working buffer if necessary */
    err = doAllocYuvMcWorking(NULL);
    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: allocate YUV MC working buffer failed", __FUNCTION__);
      err = MfllErr_UnexpectedError;
      goto lbExit;
    }

    /* setting up mc */
    memc->setMcRefImage(pMcRef->imgbuf);
    memc->setMcDstImage(m_imgYuvMcWorking.imgbuf);

    err = memc->motionCompensation();
    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: IMfllMemc::motionCompensation failed, returns %d",
               __FUNCTION__, static_cast<int>(err));
      err = MfllErr_UnexpectedError;
      goto lbExit;
    }

    /* exchange buffer from Dst->Src */
    {
      ImageBufferPack::swap(pMcRef, &m_imgYuvMcWorking);
      /* convert image format without alignment for blending or mixing */
      pMcRef->imgbuf->setAligned(16, 16);
      pMcRef->imgbuf->convertImageFormat(MFLL_IMAGE_FORMAT_YUV_MC_WORKING);
    }

    /* sync CPU cache to HW */
    pMcRef->imgbuf->syncCache();  // CPU->HW
  }

lbExit:
  return err;
}

enum MfllErr MfllCore::do_AllocRawBuffer(void* void_index) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_AllocRrzoBuffer(void* void_index) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_AllocQyuvBuffer(void* void_index) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_AllocBfmeBuffer(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;

  {
    std::lock_guard<std::mutex> __l(m_imgBfmeYuvs[index].locker);

    std::shared_ptr<IMfllImageBuffer> pImg = m_imgBfmeYuvs[index].imgbuf;

    if (pImg == NULL) {
      pImg = IMfllImageBuffer::createInstance(BUFFER_NAME("bfme_", index),
                                              Flag_QuarterSize);
      if (pImg == NULL) {
        mfllLogE("%s: create BFME buffer instance failed", __FUNCTION__);
        err = MfllErr_CreateInstanceFailed;
        goto lbExit;
      }
      m_imgBfmeYuvs[index].imgbuf = pImg;
    }

    if (!pImg->isInited()) {
      pImg->setImageFormat(MFLL_IMAGE_FORMAT_YUV_BFME);
      pImg->setResolution(m_qwidth, m_qheight);
      pImg->setAligned(16, 16);
      err = pImg->initBuffer();
      if (err != MfllErr_Ok) {
        mfllLogE("%s: init BFME buffer failed", __FUNCTION__);
        err = MfllErr_UnexpectedError;
        goto lbExit;
      }
    }
    pImg->setResolution(m_qwidth, m_qheight);
    pImg->setAligned(16, 16);
    pImg->convertImageFormat(MFLL_IMAGE_FORMAT_YUV_BFME);
  }

lbExit:
  return err;
}

enum MfllErr MfllCore::do_AllocDsBuffer(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;

  size_t start = (index == 1) ? 0 : 1;
  unsigned int width = 0;
  unsigned int height = 0;

  m_imgDsYuvs[index].setSize(MFLL_PYRAMID_SIZE);

  if (index < MFLL_MAX_DS_NUMBER) {
    for (size_t i = start; i < m_imgDsYuvs[index].getSize(); i++) {
      width = m_pyramidSize[i].w;
      height = m_pyramidSize[i].h;

      std::lock_guard<std::mutex> __l(m_imgDsYuvs[index].images[i].locker);

      /* create IMfllImageBuffer instances */
      std::shared_ptr<IMfllImageBuffer> pImg =
          m_imgDsYuvs[index].images[i].imgbuf;
      if (pImg == NULL) {
        pImg = IMfllImageBuffer::createInstance(PYRAMID_NAME("ds_", index, i));
        if (MFLL_UNLIKELY(pImg == NULL)) {
          mfllLogE("%s: create IMfllImageBuffer(%d.%zu) failed", __FUNCTION__,
                  index, i);
          err = MfllErr_CreateInstanceFailed;
          goto lbExit;
        }
        m_imgDsYuvs[index].images[i].imgbuf = pImg;
      }
      auto imgFormat = i ? MFLL_IMAGE_FORMAT_DS
                         : MFLL_IMAGE_FORMAT_YUV_BASE;  // s0 is 10bits

      /* if not init, init it */
      if (!pImg->isInited()) {
        if (index == 1 && i == start)
          pImg->setImageColorSpace(m_colorSpace);
        pImg->setImageFormat(imgFormat);
        pImg->setResolution(width, height);
        pImg->setAligned(64, 16);  // isp 7.1 imgi/vipi need 16 byte align
        err = pImg->initBuffer();
        if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
          mfllLogE("%s: init DS buffer(%d.%zu) failed", __FUNCTION__, index, i);
          err = MfllErr_UnexpectedError;
          goto lbExit;
        }
        /* convert image size to real width and height */
        pImg->setResolution(width, height);
        pImg->setAligned(64, 16);  // isp 7.1 imgi/vipi need 16 byte align
        pImg->convertImageFormat(imgFormat);
      } else {
        mfllLogD3("%s: DS buffer %d.%zu is inited, ignore here", __FUNCTION__,
                  index, i);
        /* convert image size to real width and height */
        pImg->setResolution(width, height);
        pImg->setAligned(64, 16);  // isp 7.1 imgi/vipi need 16 byte align
        pImg->convertImageFormat(imgFormat);
      }
    }
  } else {
    m_imgDsYuvs[index] = &m_imgDsYuvs[index % MFLL_MAX_DS_NUMBER + 1];
    mfllLogD3("DS YUV[%u] re-use [%u]", index, index % MFLL_MAX_DS_NUMBER + 1);
  }

lbExit:
  return err;
}

enum MfllErr MfllCore::do_AllocMsbldBuffer(void* void_index) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_AllocYuvBase(JOB_VOID) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_AllocYuvGolden(JOB_VOID) {
  mfllLogE("%s: MfllErr_NotImplemented", __FUNCTION__);

  return MfllErr_NotImplemented;
}

enum MfllErr MfllCore::do_AllocYuvWorking(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;
  unsigned int width = 0;
  unsigned int height = 0;

  MINT32 perstage_odt = NSCam::Utils::Properties::property_get_int32(
      "vendor.mfll.perstage.odt", 0);

  for (int index = 0; index < 2; index++) {
    m_imgMsBlended[index].setSize(MFLL_PYRAMID_SIZE);

    for (size_t i = 0; i < m_imgMsBlended[index].getSize() - 1; i++) {
      width = m_pyramidSize[i].w;
      height = m_pyramidSize[i].h;

      // 2nd blended full buffer re-use input full buffer
      if (i == 0 && index == 1)
        continue;
      std::lock_guard<std::mutex> __l(m_imgMsBlended[index].images[i].locker);
      std::shared_ptr<IMfllImageBuffer> pImg =
          m_imgMsBlended[index].images[i].imgbuf;
      if (MFLL_UNLIKELY(pImg == NULL)) {
        pImg = IMfllImageBuffer::createInstance(
            PYRAMID_NAME("yuv_blended_", index, i));
        if (pImg == NULL) {
          mfllLogE("%s: create YUV blended buffer instance failed",
                   __FUNCTION__);
          err = MfllErr_CreateInstanceFailed;
          goto lbExit;
        }
        m_imgMsBlended[index].images[i].imgbuf = pImg;
      }
      auto dsFormat = MFLL_IMAGE_FORMAT_DS;
      auto imgFormat = (i == 0) ? MFLL_IMAGE_FORMAT_AFBLD
                                : MFLL_IMAGE_FORMAT_DS;
      if (!pImg->isInited()) {
        pImg->setImageFormat(imgFormat);
        pImg->setResolution(width, height);
        pImg->setAligned(64, 16);  // isp 7.1 imgi/vipi need 16 byte align
        err = pImg->initBuffer();
        if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
          mfllLogE("%s: init YUV blended buffer failed", __FUNCTION__);
          err = MfllErr_UnexpectedError;
          goto lbExit;
        }
        /* convert image size to real width and height */
        pImg->setResolution(width, height);
        pImg->setAligned(64, 16);  // isp 7.1 imgi/vipi need 16 byte align
        pImg->convertImageFormat(imgFormat);
      } else {
        mfllLogI("%s:YUV blended buffer already inited(%dx%d), VA(%p)",
          __FUNCTION__, pImg->getWidth(), pImg->getHeight(), pImg->getVa());
      }
    }
    // assign golden f6 to working f6
    if (MFLL_LIKELY(err == MfllErr_Ok)) {
      if (m_imgDsYuvs[0].getSize() != m_imgMsBlended[index].getSize()) {
        mfllLogE("%s: ds yuv size is not sync with msbld working(%u)",
                 __FUNCTION__, index);
        err = MfllErr_UnexpectedError;
      } else {
        //
        // lock as critical section
        auto last = m_imgDsYuvs[0].getSize() - 1;
        std::lock_guard<std::mutex> __l0(m_imgDsYuvs[0].images[last].locker);
        std::lock_guard<std::mutex> __l1(
            m_imgMsBlended[index].images[last].locker);

        m_imgMsBlended[index].images[last].imgbuf =
            m_imgDsYuvs[0].images[last].imgbuf;
      }
    }
  }

  if (perstage_odt > 1) {
    // create temp reci buffer for per-stage ODT
    m_imgReci.setSize(MFLL_PYRAMID_SIZE);
    for (size_t i = 0; i < m_imgReci.getSize(); i++) {
      unsigned int width = m_pyramidSize[i].w;
      unsigned int height = m_pyramidSize[i].h;

      if (i == 0)
        continue;

      std::lock_guard<std::mutex> __l(m_imgReci.images[i].locker);
      std::shared_ptr<IMfllImageBuffer> pImg = m_imgReci.images[i].imgbuf;
      if (MFLL_UNLIKELY(pImg == NULL)) {
        pImg = IMfllImageBuffer::createInstance(
            PYRAMID_NAME("yuv_reci_", 0, i));
        if (pImg == NULL) {
          mfllLogE("%s: create temp YUV blended buffer instance failed",
                  __FUNCTION__);
          err = MfllErr_CreateInstanceFailed;
          break;
        }
        m_imgReci.images[i].imgbuf = pImg;
      }
      auto imgFormat = MFLL_IMAGE_FORMAT_DS;
      if (!pImg->isInited()) {
        pImg->setImageFormat(imgFormat);
        pImg->setResolution(width, height);
        pImg->setAligned(64, 16);  // isp 7.1 imgi/vipi need 16 byte align
        err = pImg->initBuffer();
        if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
          mfllLogE("%s: init temp YUV blended buffer failed", __FUNCTION__);
          err = MfllErr_UnexpectedError;
          break;
        }
        /* convert image size to real width and height */
        pImg->setResolution(width, height);
        pImg->setAligned(64, 16);  // isp 7.1 imgi/vipi need 16 byte align
        pImg->convertImageFormat(imgFormat);
      } else {
        mfllLogD3("%s: temp YUV blended buffer re-init(%dx%d)", __FUNCTION__,
                  width, height);
        pImg->setResolution(width, height);
        pImg->setAligned(64, 16);  // isp 7.1 imgi/vipi need 16 byte align
        pImg->convertImageFormat(imgFormat);
      }
    }
  }

  if (m_enableAIcolor.enable) {
    mfllLogD3("allocate AI color working buffer");
    {
      std::lock_guard<std::mutex> __l(m_imgCSMCSO.locker);
      std::shared_ptr<IMfllImageBuffer> pImg = m_imgCSMCSO.imgbuf;
      if (MFLL_UNLIKELY(pImg == NULL)) {
        pImg = IMfllImageBuffer::createInstance("mfll_CSMCSO");
        if (pImg == NULL) {
          mfllLogE("%s: create CSMCSO buffer instance failed", __FUNCTION__);
          err = MfllErr_CreateInstanceFailed;
          goto lbExit;
        }
        m_imgCSMCSO.imgbuf = pImg;
      }
      auto imgFormat = ImageFormat_Sta8;
      size_t aicolor_stat_size = 0;
      if (!pImg->isInited()) {
        if (MFLL_LIKELY(m_spMfb.get() != NULL))
          aicolor_stat_size = m_spMfb->getAIcolorStatSize();
        else
          mfllLogE("%s: m_spMfb is NULL", __FUNCTION__);

        pImg->setImageFormat(imgFormat);
        if (aicolor_stat_size > 0)
          pImg->setResolution(aicolor_stat_size, 1);
        else
          pImg->setResolution(72, 1);
        err = pImg->initBuffer();
        if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
          mfllLogE("%s: init CSMCSO buffer failed", __FUNCTION__);
          err = MfllErr_UnexpectedError;
          goto lbExit;
        }
      }
    }
    {
      std::lock_guard<std::mutex> __l(m_imgCSMCI.locker);
      std::shared_ptr<IMfllImageBuffer> pImg = m_imgCSMCI.imgbuf;
      if (MFLL_UNLIKELY(pImg == NULL)) {
        pImg = IMfllImageBuffer::createInstance("mfll_CSMCI");
        if (pImg == NULL) {
          mfllLogE("%s: create CSMCI buffer instance failed", __FUNCTION__);
          err = MfllErr_CreateInstanceFailed;
          goto lbExit;
        }
        m_imgCSMCI.imgbuf = pImg;
      }
      auto imgFormat = ImageFormat_Sta24;
      if (!pImg->isInited()) {
        pImg->setImageFormat(imgFormat);
        pImg->setResolution(400, 400);
        err = pImg->initBuffer();
        if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
          mfllLogE("%s: init CSMCI buffer failed", __FUNCTION__);
          err = MfllErr_UnexpectedError;
          goto lbExit;
        }
      }
    }
    {
      std::lock_guard<std::mutex> __l(m_imgCSMCSI.locker);
      m_imgCSMCSI.imgbuf =
        IMfllImageBuffer::createInstance("MFNRP-CSMCSI");
    }
  }
  if (m_enableAIcolor.enable_nr || m_enableAIcolor.enable_ee) {
    {
      std::lock_guard<std::mutex> __l(m_imgSNRCSI.locker);
      std::shared_ptr<IMfllImageBuffer> pImg = m_imgSNRCSI.imgbuf;
      if (MFLL_UNLIKELY(pImg == NULL)) {
        pImg = IMfllImageBuffer::createInstance("mfll_SNRCSI");
        if (pImg == NULL) {
          mfllLogE("%s: create SNRCSI buffer instance failed", __FUNCTION__);
          err = MfllErr_CreateInstanceFailed;
          goto lbExit;
        }
        m_imgSNRCSI.imgbuf = pImg;
      }
      auto imgFormat = ImageFormat_Sta8;
      if (!pImg->isInited()) {
        pImg->setImageFormat(imgFormat);
        pImg->setResolution(400, 400);
        err = pImg->initBuffer();
        if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
          mfllLogE("%s: init SNRCSI buffer failed", __FUNCTION__);
          err = MfllErr_UnexpectedError;
          goto lbExit;
        }
      }
    }
    {
      std::lock_guard<std::mutex> __l(m_imgEECSI.locker);
      std::shared_ptr<IMfllImageBuffer> pImg = m_imgEECSI.imgbuf;
      if (MFLL_UNLIKELY(pImg == NULL)) {
        pImg = IMfllImageBuffer::createInstance("mfll_EECSI");
        if (pImg == NULL) {
          mfllLogE("%s: create EECSI buffer instance failed", __FUNCTION__);
          err = MfllErr_CreateInstanceFailed;
          goto lbExit;
        }
        m_imgEECSI.imgbuf = pImg;
      }
      auto imgFormat = ImageFormat_Sta8;
      if (!pImg->isInited()) {
        pImg->setImageFormat(imgFormat);
        pImg->setResolution(400, 400);
        err = pImg->initBuffer();
        if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
          mfllLogE("%s: init EECSI buffer failed", __FUNCTION__);
          err = MfllErr_UnexpectedError;
          goto lbExit;
        }
      }
    }
  }
lbExit:
  return err;
}  // namespace mfll

enum MfllErr MfllCore::do_AllocYuvMcWorking(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;

  {
    std::lock_guard<std::mutex> __l(m_imgYuvMcWorking.locker);

    std::shared_ptr<IMfllImageBuffer> pImg = m_imgYuvMcWorking.imgbuf;

    if (pImg == NULL) {
      pImg = IMfllImageBuffer::createInstance(
          "yuv_mc_working", m_isFullSizeMc ? Flag_FullSize : Flag_QuarterSize);
      if (pImg == NULL) {
        mfllLogE("%s: create YUV MC working buffer instance failed",
                 __FUNCTION__);
        err = MfllErr_CreateInstanceFailed;
        goto lbExit;
      }
      m_imgYuvMcWorking.imgbuf = pImg;
    }

    if (!pImg->isInited()) {
      pImg->setImageFormat(MFLL_IMAGE_FORMAT_YUV_MC_WORKING);
      if (m_isFullSizeMc) {
        pImg->setResolution(m_imgoWidth, m_imgoHeight);
      } else {
        pImg->setResolution(m_qwidth, m_qheight);
      }
      pImg->setAligned(16, 16);
      err = pImg->initBuffer();
      if (err != MfllErr_Ok) {
        mfllLogE("%s: init YUV MC working buffer failed", __FUNCTION__);
        err = MfllErr_UnexpectedError;
        goto lbExit;
      }
      /* convert image buffer to real size */
      pImg->setResolution((m_isFullSizeMc ? m_width : m_qwidth),
                          (m_isFullSizeMc ? m_height : m_qheight));
      pImg->setAligned(16, 16);
      pImg->convertImageFormat(MFLL_IMAGE_FORMAT_YUV_MC_WORKING);
    } else {
      mfllLogD3("%s: YUV MC working buffer re-init(%dx%d)", __FUNCTION__,
                m_width, m_height);
      if (m_isFullSizeMc) {
        pImg->setResolution(m_width, m_height);
      } else {
        pImg->setResolution(m_qwidth, m_qheight);
      }
      pImg->setAligned(16, 16);
      pImg->convertImageFormat(MFLL_IMAGE_FORMAT_YUV_MC_WORKING);
    }
  }

lbExit:
  return err;
}

enum MfllErr MfllCore::do_AllocWeighting(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);

  enum MfllErr err = MfllErr_Ok;

  unsigned int width = 0;
  unsigned int height = 0;

  m_imgWeightings[index].setSize(MFLL_PYRAMID_SIZE - 1);

  for (size_t i = 0; i < m_imgWeightings[index].getSize(); i++) {
    width = m_pyramidSize[i].w;
    height = m_pyramidSize[i].h;

    std::lock_guard<std::mutex> __l(m_imgWeightings[index].images[i].locker);

    std::shared_ptr<IMfllImageBuffer> pImg =
        m_imgWeightings[index].images[i].imgbuf;
    if (MFLL_UNLIKELY(pImg == NULL)) {
      pImg = IMfllImageBuffer::createInstance(
          PYRAMID_NAME("msbld_wt_", index, i) /*, Flag_WeightingTable*/);
      if (pImg == NULL) {
        mfllLogE("%s: create weighting table(%d) buffer instance failed",
                 __FUNCTION__, index);
        err = MfllErr_CreateInstanceFailed;
        goto lbExit;
      }
      m_imgWeightings[index].images[i].imgbuf = pImg;

      if (!pImg->isInited()) {
        pImg->setImageFormat(MFLL_IMAGE_FORMAT_WEIGHTING);
        pImg->setResolution(width, height);
        pImg->setAligned(16, 16);
        err = pImg->initBuffer();
        if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
          mfllLogE("%s: init weighting table(%d) buffer failed", __FUNCTION__,
                   index);
          err = MfllErr_UnexpectedError;
          goto lbExit;
        }
      } else {
        mfllLogD3("%s: YUV weighting table(%d) buffer re-init(%dx%d)",
                  __FUNCTION__, index, width, height);
        pImg->setResolution(width, height);
        pImg->setAligned(16, 16);
        pImg->convertImageFormat(MFLL_IMAGE_FORMAT_WEIGHTING);
      }
    }
  }
lbExit:
  return err;
}

enum MfllErr MfllCore::do_AllocMemcWorking(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;

  {
    int bufferIndex = index % getMemcInstanceNum();

    std::lock_guard<std::mutex> __l(m_imgMemc[bufferIndex].locker);

    std::shared_ptr<IMfllImageBuffer> pImg = m_imgMemc[bufferIndex].imgbuf;

    if (MFLL_UNLIKELY(pImg == NULL)) {
      pImg = IMfllImageBuffer::createInstance(
          BUFFER_NAME("memc_working_", bufferIndex), Flag_Algorithm);
      if (pImg == NULL) {
        mfllLogE("%s: create MEMC working buffer(%d) instance failed",
                 __FUNCTION__, bufferIndex);
        err = MfllErr_CreateInstanceFailed;
        goto lbExit;
      }
      m_imgMemc[bufferIndex].imgbuf = pImg;
    }

    if (!pImg->isInited()) {
      std::shared_ptr<IMfllMemc> memc = m_spMemc[bufferIndex];
      if (MFLL_UNLIKELY(memc.get() == NULL)) {
        mfllLogE("%s: memc instance(index %d) is NULL", __FUNCTION__,
                 bufferIndex);
        err = MfllErr_NullPointer;
        goto lbExit;
      }
      size_t bufferSize = 0;
      err = memc->getAlgorithmWorkBufferSize(&bufferSize);
      if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
        mfllLogE("%s: get algorithm working buffer size fail", __FUNCTION__);
        goto lbExit;
      }

      /* check if 2 bytes alignment */
      if (bufferSize % 2 != 0) {
        mfllLogW(
            "%s: algorithm working buffer size is not 2 bytes alignment, make "
            "it is",
            __FUNCTION__);
        bufferSize += 1;
      }

      pImg->setImageFormat(MFLL_IMAGE_FORMAT_MEMC_WORKING);
      pImg->setAligned(2, 2);  // always using 2 bytes align
      pImg->setResolution(bufferSize / 2, 2);
      err = pImg->initBuffer();
      if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
        mfllLogE("%s: init MEMC working buffer(%d) failed", __FUNCTION__,
                 bufferIndex);
        err = MfllErr_UnexpectedError;
        goto lbExit;
      }
    } else {
      std::shared_ptr<IMfllMemc> memc = m_spMemc[bufferIndex];
      if (MFLL_UNLIKELY(memc.get() == NULL)) {
        mfllLogE("%s: memc instance(index %d) is NULL", __FUNCTION__,
                 bufferIndex);
        err = MfllErr_NullPointer;
        goto lbExit;
      }
      size_t bufferSize = 0;
      err = memc->getAlgorithmWorkBufferSize(&bufferSize);
      if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
        mfllLogE("%s: get algorithm working(%d) buffer size fail", __FUNCTION__,
                 bufferIndex);
        goto lbExit;
      }
      mfllLogD3("%s: MEMC working buffer %d re-init(%zux%d)", __FUNCTION__,
                bufferIndex, bufferSize / 2, 2);
      pImg->setAligned(2, 2);  // always using 2 bytes align
      pImg->setResolution(bufferSize / 2, 2);
      pImg->convertImageFormat(MFLL_IMAGE_FORMAT_MEMC_WORKING);
    }
  }

lbExit:
  return err;
}
};  // namespace mfll

#endif  // FEATURE_MFNR_CORE_7_0_MFLLCOREIMPL_HPP_

