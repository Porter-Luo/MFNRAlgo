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
#define LOG_TAG "MfllCore"

#include <MfllUtilities.h>
#include <core/7.0/MfllCore.h>
#include <mtkcam-core/feature/mfnr/MfllLog.h>
#include "MfllOperationSync.h"

// mtkcam
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>

#include <stdio.h>

// STL
#include <algorithm>  // std::min
#include <deque>      // std::deque
#include <fstream>    // std::ifstream
#include <future>     // std::async, std::launch
#include <iterator>   // std::back_inserter
#include <map>        // std::map
#include <memory>     // std::shared_ptr
#include <regex>      // std::regex, std::sregex_token_iterator
#include <string>     // std::string
#include <utility>    // std::move
#include <vector>     // std::vector

using std::map;
using std::string;
using std::vector;

namespace mfll {

/* if MFLL_LOG is 1, give IMfllImageBuffers with name for debug usage */
#if MFLL_LOG
#define BUFFER_NAME(name, i) (string(name) + to_char(i)).c_str()
#else
#define BUFFER_NAME(name, i)
#endif

#if MFLL_LOG
#define PYRAMID_NAME(name, i, j) \
  (string(name) + to_char(i) + string(".") + to_char(j)).c_str()
#else
#define PYRAMID_NAME(name, i, j)
#endif

constexpr int32_t ver_major = 1;
constexpr int32_t ver_minor = 6;
constexpr int32_t ver_featured = static_cast<int32_t>(IMfllCore::Type::DEFAULT);

//-----------------------------------------------------------------------------

template <class T>
static void swap(T& v1, T& v2) {
  T temp = v1;
  v1 = v2;
  v2 = temp;
}

//-----------------------------------------------------------------------------

inline char to_char(int i) {
  char c = '0';
  return (c + i);
}

static map<enum EventType, const char*> EVENTTYPE_NAME_INITIALIZER(void) {
  static std::map<enum EventType, const char*> m;
#define EVENTTYPE_NAME_ADD_ELEMENT(x) m[x] = #x
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_Init);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_AllocateRawBuffer);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_AllocateRrzoBuffer);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_AllocateQyuvBuffer);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_AllocateBfmeBuffer);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_AllocateYuvGolden);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_AllocateYuvWorking);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_AllocateYuvMixing);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_AllocateWeighting);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_AllocateMemc);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_Capture);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_CaptureRaw);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_CaptureRrzo);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_CaptureYuvQ);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_CaptureBfme);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_CaptureDs);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_CaptureVb);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_CaptureEis);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_Bss);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_EncodeYuvBase);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_EncodeYuvGolden);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_MotionEstimation);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_MotionCompensation);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_Blending);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_Mixing);
  EVENTTYPE_NAME_ADD_ELEMENT(EventType_Destroy);
#undef EVENTTYPE_NAME_ADD_ELEMENT
  return m;
}
static map<enum EventType, const char*> EVENTTYPE_NAME =
    EVENTTYPE_NAME_INITIALIZER();

/******************************************************************************
 * M F L L
 *****************************************************************************/

const char* IMfllCore::getEventTypeName(enum EventType e) {
  unsigned int index = (unsigned int)e;
  if (e >= (unsigned int)EventType_Size)
    return "Unknown_EventType";
  return EVENTTYPE_NAME[e];
}

MSize IMfllCore::calQYuvSize(MSize yuv, bool /* ds */) {
  // ARS define:
  MSize qyuv = ((yuv / 4) / 16) * 16;
  if (MFLL_UNLIKELY(isHighResolution(yuv))) {
    qyuv.w = std::min(qyuv.w, 2496);
    qyuv.h = std::min(qyuv.h, 1896);
  } else {
    qyuv.w = std::min(qyuv.w, 1248);
    qyuv.h = std::min(qyuv.h, 948);
  }

  return qyuv;
}

bool IMfllCore::isHighResolution(MSize yuv) {
  // ARS define: >= 32M (6532x4898)
  return (yuv.w >= 6532 || yuv.h >= 4898);
}

/**
 *  MfllCore
 */
MfllCore::MfllCore(void)
    : m_shotMode((enum MfllMode)0),
      m_memcMode((enum MemcMode)0),
      m_rwbMode((enum RwbMode)0),
      m_mrpMode((enum MrpMode)0),
      m_width(0),
      m_height(0),
      m_imgoWidth(0),
      m_imgoHeight(0),
      m_rrzoWidth(0),
      m_rrzoHeight(0),
      m_qwidth(0),
      m_qheight(0),
      m_middlewareInfo(MfllMiddlewareInfo_t()),
      m_mixYuvBufferType(MixYuvType_Unknow),
      m_internalYuvFmt(InputYuvFmt_YUV_P010),
      m_bDoDownscale(false),
      m_bDoMemcDownScale(false),
      m_downscaleDividend(16),
      m_downscaleDivisor(16) {
  mfllFunctionIn();

  /* modules */
  m_spCapturer = NULL;
  /* plug-in */
  m_spProperty = NULL;
  m_spDump = NULL;
  m_spExifInfo = IMfllExifInfo::createInstance();
  /* event dispatcher */
  m_event = IMfllEvents::createInstance();
  /* attributes */
  m_frameBlend = MFLL_BLEND_FRAME;
  m_frameCapture = MFLL_CAPTURE_FRAME;
  m_memcInstanceNum = 1;
  m_bShooted = false;
  m_bThumbnailDone = false;
  m_sensorId = -1;
  m_iso = -1;
  m_exposure = -1;
  m_mutexShoot = PTHREAD_MUTEX_INITIALIZER;
  m_isFullSizeMc = MFLL_FULL_SIZE_MC;
  m_byPassGmv = false;
  m_uniqueKey = 0;
  m_caputredCount = 0;
  m_blendedCount = 0;
  m_bAsSingleFrame = 0;
  m_ispTuningHint = MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_DEFAULT_NONE;
  m_colorSpace = mcam::Dataspace::UNKNOWN;
  memset(&m_enableAIcolor, 0, sizeof(m_enableAIcolor));

  /* pointers of IMfllImageBuffers */
  m_ptrImgYuvBase = NULL;
  m_ptrImgYuvRef = NULL;
  m_ptrImgYuvBlended = NULL;
  m_ptrImgYuvMixed = NULL;
  m_ptrImgYuvThumbnail = NULL;
  m_ptrImgYuvOutput2 = NULL;
  m_ptrImgSemantic = NULL;
  m_ptrImgYuvMixedWorking = NULL;
  m_ptrImgWeightingIn = NULL;
  m_ptrImgWeightingOut = NULL;
  m_ptrHalMetaOut = NULL;

  /* sync objects, lock as default */
  lockSyncObject(&m_syncCapture);
  lockSyncObject(&m_syncEncodeYuvBase);
  lockSyncObject(&m_syncEncodeYuvGolden);
  lockSyncObject(&m_syncBss);
  lockSyncObject(&m_syncMixing);

  for (unsigned int i = 0; i < MFLL_MAX_FRAMES; i++) {
    m_bssIndex[i] = i;
    /* sync object for operation */
    lockSyncObject(&m_syncCapturedRaw[i]);
    lockSyncObject(&m_syncAllocYuvQ[i]);
    lockSyncObject(&m_syncAllocBfme[i]);
    lockSyncObject(&m_syncAllocDs[i]);
    lockSyncObject(&m_syncAllocMsbld[i]);
    lockSyncObject(&m_syncCapturedYuvQ[i]);
    lockSyncObject(&m_syncBfme[i]);
    lockSyncObject(&m_syncCapturedDs[i]);
    lockSyncObject(&m_syncCapturedVb[i]);
    lockSyncObject(&m_syncQueueYuvCapture[i]);
    lockSyncObject(&m_syncMotionEstimation[i]);
    lockSyncObject(&m_syncMotionCompensation[i]);
    lockSyncObject(&m_syncBlending[i]);
  }

  m_timestampSync.clear();

  /* always uses performance service plug-in */
  m_spPerfService = MfllFeaturePerf::createInstance();
  /* always uses property plug-in */
  m_spProperty = std::make_shared<MfllProperty>();

  mfllFunctionOut();
}

MfllCore::~MfllCore(void) {
  MfllErr err;
  int iResult;
  MfllEventStatus_t status;

  mfllFunctionIn();
  m_event->onEvent(EventType_Destroy, status, reinterpret_cast<void*>(this));

  m_event->doneEvent(EventType_Destroy, status, reinterpret_cast<void*>(this));
  mfllFunctionOut();
}

enum MfllErr MfllCore::init(const MfllConfig_t& cfg) {
  MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  mfllFunctionIn();
  mfllTraceCall();

  pthread_mutex_lock(&m_mutexShoot);
  if (m_bShooted) {
    err = MfllErr_Shooted;
    goto lbExit;
  }

  /* check parameter is valid or not */
  if (MFLL_UNLIKELY(cfg.blend_num > cfg.capture_num)) {
    mfllLogE("frame blend number is greater than capture");
    pthread_mutex_unlock(&m_mutexShoot);
    return MfllErr_BadArgument;
  }

  if (MFLL_UNLIKELY(cfg.capture_num <= 0)) {
    mfllLogE("frame capture number must greater than 0");
    pthread_mutex_unlock(&m_mutexShoot);
    return MfllErr_BadArgument;
  }

  m_event->onEvent(EventType_Init, status, reinterpret_cast<void*>(this));

  err = do_Init(cfg);

lbExit:
  pthread_mutex_unlock(&m_mutexShoot);

  status.err = err;
  m_event->doneEvent(EventType_Init, status, reinterpret_cast<void*>(this));

  if (MFLL_UNLIKELY(err == MfllErr_Shooted))
    mfllLogW("%s: MFLL has shooted, cannot init MFLL anymore", __FUNCTION__);

  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doMfll() {
  MfllErr err = MfllErr_Ok;
  pthread_t pThread;
  pthread_t pThreadPhase1;
  void* ret;
  int registerMrpFeature = 1;

  // registerMrpFeature = (m_mrpMode == MrpMode_BestPerformance ? 0 : 1);

  mfllFunctionIn();

  /* use mutex to protect operating shoot state */
  pthread_mutex_lock(&m_mutexShoot);
  if (MFLL_UNLIKELY(m_bShooted)) {
    pthread_mutex_unlock(&m_mutexShoot);
    mfllLogW("MFLL has been shooted, cancel this shoot");
    err = MfllErr_Shooted;
    goto lbExit;
  } else {
    m_bShooted = true;
    pthread_mutex_unlock(&m_mutexShoot);
  }

  /**
   *  M F L L    S T A R T
   *
   *
   *  R E G I S T E R    E V E N T    L I S T E N E R S
   */

  // always register dump event to enable NDD
  {
    mfllLogD3("Register plug-in Dump");
    MfllFeatureDump::DumpFlag f;
    f.raw = m_spProperty->isDumpRaw() ? 1 : 0;
    f.yuv = m_spProperty->isDumpYuv() ? 1 : 0;
    f.mfb = m_spProperty->isDumpMfb() ? 1 : 0;
    f.mix =
        m_spProperty->isDumpMix() ? 1 : (m_spProperty->isDumpMixOut() ? 2 : 0);
    f.jpeg = m_spProperty->isDumpJpeg() ? 1 : 0;
    f.postview = m_spProperty->isDumpPostview() ? 1 : 0;
    f.exif = m_spProperty->isDumpExif() ? 1 : 0;
    m_spDump = std::make_shared<MfllFeatureDump>();
    m_spDump->setDumpFlag(f);

    /* configure dump base on property */
    registerEventListenerNoLock(m_spDump);
  }

  /* if any feed is enable, install feature feed */
  if (MFLL_UNLIKELY(m_spProperty->isFeed())) {
    mfllLogD3("Register plug-in Feed");
    MfllFeatureFeed::FeedFlag f;
    f.bfbld = m_spProperty->isFeedBfbld() ? 1 : 0;
    f.bss = m_spProperty->isFeedBss() ? 1 : 0;
    f.memc = m_spProperty->isFeedMemc() ? 1 : 0;
    f.mfb = m_spProperty->isFeedMfb() ? 1 : 0;
    f.mix = m_spProperty->isFeedMix() ? 1 : 0;
    f.jpeg = m_spProperty->isFeedJpeg() ? 1 : 0;
    m_spFeed = std::make_shared<MfllFeatureFeed>();
    m_spFeed->setFeedFlag(f);

    /* configure feed base on property */
    registerEventListenerNoLock(m_spFeed);
  }

  /**
   * Register perfservice plug-in at the end of listener stack because it needs
   * to check the ignore status
   */
  registerEventListenerNoLock(m_spPerfService);

  /* register Memory Reduce Plan feature */
  if (registerMrpFeature) {
    mfllLogD3("Register plug-in Mrp");
    registerEventListenerNoLock(
        std::make_shared<MfllFeatureMrp>(),
        0);  // insert the event listener at the first
  }

  /* print out configuration */
  {
    mfllLogD3("=========  M    F    L    L ============");
    mfllLogD3("sensor id         = %d", m_sensorId);
    mfllLogD3("capture num       = %d", m_frameCapture);
    mfllLogD3("blend-frame       = %d", m_frameBlend.load());
    mfllLogD3("blend yuv size    = %dx%d", m_width, m_height);
    mfllLogD3("imgo size         = %dx%d", m_imgoWidth, m_imgoHeight);
    mfllLogD3("rrzo size         = %dx%d", m_rrzoWidth, m_rrzoHeight);
    mfllLogD3("quater size       = %dx%d", m_qwidth, m_qheight);
    mfllLogD3("full size MC      = %d", m_isFullSizeMc);
    mfllLogD3("is zsd shot       = %s", isZsdMode(m_shotMode) ? "Yes" : "No");
    mfllLogD3("iso               = %d", m_iso);
    mfllLogD3("exposure          = %d", m_exposure);
    mfllLogD3("memc mode         = %s",
              m_memcMode == MemcMode_Sequential ? "sequential" : "parallel");
    mfllLogD3("memc threads      = %d", m_memcInstanceNum);
    mfllLogD3("rwb mode          = %d", m_rwbMode);
    mfllLogD3("feature dump      = %s", m_spProperty->isDump() ? "Yes" : "No");
    if (m_spProperty->isDump()) {
      mfllLogD3("feature dump.raw  = %s",
                m_spProperty->isDumpRaw() ? "Yes" : "No");
      mfllLogD3("feature dump.yuv  = %s",
                m_spProperty->isDumpYuv() ? "Yes" : "No");
      mfllLogD3("feature dump.mfb  = %s",
                m_spProperty->isDumpMfb() ? "Yes" : "No");
      mfllLogD3("feature dump.mix  = %s",
                m_spProperty->isDumpMix() ? "Yes" : "No");
      mfllLogD3("feature dump.jpeg = %s",
                m_spProperty->isDumpJpeg() ? "Yes" : "No");
      mfllLogD3("feature dump.pv   = %s",
                m_spProperty->isDumpPostview() ? "Yes" : "No");
      mfllLogD3("feature dump.exif = %s",
                m_spProperty->isDumpExif() ? "Yes" : "No");
    }
    //
    mfllLogD3("feature feed      = %s", m_spProperty->isFeed() ? "Yes" : "No");
    //
    if (MFLL_UNLIKELY(m_spProperty->isFeed())) {
      mfllLogD3("feature feed.bfbld= %s",
                m_spProperty->isFeedBfbld() ? "Yes" : "No");
      mfllLogD3("feature feed.bss  = %s",
                m_spProperty->isFeedBss() ? "Yes" : "No");
      mfllLogD3("feature feed.memc = %s",
                m_spProperty->isFeedMemc() ? "Yes" : "No");
      mfllLogD3("feature feed.sf   = %s",
                m_spProperty->isFeedSf() ? "Yes" : "No");
      mfllLogD3("feature feed.mfb  = %s",
                m_spProperty->isFeedMfb() ? "Yes" : "No");
      mfllLogD3("feature feed.mix  = %s",
                m_spProperty->isFeedMix() ? "Yes" : "No");
      mfllLogD3("feature feed.jpeg = %s",
                m_spProperty->isFeedJpeg() ? "Yes" : "No");
    }
    mfllLogD3("feature mrp       = %d", registerMrpFeature);
    mfllLogD3("========================================");
  }

  /**
   *  M F L L    T H R E A D S
   */

  /* thread for capture image->bss->raw2yuv */
  tellsFuturePhase1();

  /* thread to do ME&MC */
  tellsFutureMemc();

  if (MFLL_LIKELY(m_mrpMode != MrpMode_BadPerformance)) {
    /* thread to do Ds */
    tellsFutureDs();

    /* thread to do Ds */
    tellsFutureVb();

    /* thread for blending->mixing->NR->Postview->JPEG */
    tellsFuturePhase2();

  } else {
    /* thread for ds->blending->mixing->NR->Postview->JPEG */
    tellsFuturePhase2_Ds();
  }

  // full MFNR processing includes phase1 + phase2, hence we need to wait
  // until the MFNR related post-processing threads finished.
  m_futurePhase1.wait();
  m_futurePhase2.wait();
  m_futurePhase2_Ds.wait();
  m_futureMemc.wait();
  m_futureDs.wait();
  m_futureVb.wait();
  m_futureMemory.wait();

lbExit:
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doCancel() {
  m_bypass.bypassMixing = 1;
  for (int i = MFLL_MAX_FRAMES - 1; i >= 0; i--) {
    m_bypass.bypassBlending[i] = 1;
    m_bypass.bypassMotionCompensation[i] = 1;
    m_bypass.bypassMotionEstimation[i] = 1;
  }
  m_bypass.bypassEncodeYuvGolden = 1;
  m_bypass.bypassEncodeYuvBase = 1;
  m_bypass.bypassBss = 1;
  m_bypass.bypassCapture = 1;
  for (int i = MFLL_MAX_FRAMES - 1; i >= 0; i--) {
    m_bypass.bypassAllocMemc[i] = 1;
  }
  m_bypass.bypassAllocWeighting[0] = 1;
  m_bypass.bypassAllocWeighting[1] = 1;
  m_bypass.bypassAllocWeighting[2] = 1;
  m_bypass.bypassAllocYuvMixing = 1;
  m_bypass.bypassAllocYuvMcWorking = 1;
  m_bypass.bypassAllocYuvGolden = 1;
  m_bypass.bypassAllocYuvBase = 1;
  for (int i = MFLL_MAX_FRAMES - 1; i >= 0; i--) {
    m_bypass.bypassAllocQyuvBuffer[i] = 1;
    m_bypass.bypassAllocBfmeBuffer[i] = 1;
    m_bypass.bypassAllocRawBuffer[i] = 1;
    m_bypass.bypassAllocRrzoBuffer[i] = 1;
  }
  return MfllErr_Ok;
}

unsigned int MfllCore::getIndexByNewIndex(const unsigned int& newIndex) {
  return m_bssIndex[newIndex];
}

int MfllCore::getSensorId(void) {
  return m_sensorId;
}

int MfllCore::getCurrentIso(void) const {
  return m_iso;
}

int MfllCore::getCurrentShutter(void) const {
  return m_exposure;
}

unsigned int MfllCore::getVersion(void) {
  return MFLL_MAKE_REVISION(ver_major, ver_minor, ver_featured);
}

std::string MfllCore::getVersionString(void) {
  return mfll::makeRevisionString(ver_major, ver_minor, ver_featured);
}

bool MfllCore::isShooted(void) {
  bool b = false;
  pthread_mutex_lock(&m_mutexShoot);
  b = m_bShooted;
  pthread_mutex_unlock(&m_mutexShoot);
  return b;
}

bool MfllCore::isFullSizeMc(void) {
  bool b = false;
  pthread_mutex_lock(&m_mutexShoot);
  b = m_bShooted;
  pthread_mutex_unlock(&m_mutexShoot);

  return b ? (m_isFullSizeMc == 1) : false;
}

enum MfllErr MfllCore::queueYuvCapture(
    int32_t requestNo,
    std::shared_ptr<IMfllImageBuffer>& sourceImg,
    std::shared_ptr<IMfllImageBuffer>& quarterImg,
    MfllMotionVector mv) {
  if (MFLL_UNLIKELY(requestNo < 0 || requestNo >= getCaptureFrameNum())) {
    mfllLogW("requestNo is out of range.");
    return MfllErr_BadArgument;
  }

  enum MfllErr err = MfllErr_Ok;

  /* display enter function log */
  mfllFunctionInInt(requestNo);
  mfllTraceCall();

  if (m_bypass.bypassEncodeQYuv[requestNo]) {
    std::shared_ptr<IMfllCapturer> pCapturer = getCapturer();

    if (pCapturer.get() == nullptr) {
      err = MfllErr_BadArgument;
      goto lbExit;
    }

    pCapturer->queueSourceImage(sourceImg);
    pCapturer->queueSourceMonoImage(quarterImg);
    pCapturer->queueGmv(mv);

    err = do_CaptureSingle(MFLL_INT2VOID(requestNo));

  } else {
    mfllLogD("%s: Bypass queueYuvCapture operation", __FUNCTION__);
  }

lbExit:
  syncAnnounceDone(&m_syncQueueYuvCapture[requestNo]);
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::queueYuvCapture(
    int32_t requestNo,
    std::shared_ptr<IMfllImageBuffer>& sourceImg,
    std::shared_ptr<IMfllImageBuffer>& quarterImg,
    std::shared_ptr<IMfllImageBuffer>& tncso,
    MfllMotionVector mv) {
  if (MFLL_UNLIKELY(requestNo < 0 || requestNo >= getCaptureFrameNum())) {
    mfllLogW("requestNo is out of range.");
    return MfllErr_BadArgument;
  }

  enum MfllErr err = MfllErr_Ok;

  /* display enter function log */
  mfllFunctionInInt(requestNo);
  mfllTraceCall();

  if (m_bypass.bypassEncodeQYuv[requestNo]) {
    std::shared_ptr<IMfllCapturer> pCapturer = getCapturer();

    if (pCapturer.get() == nullptr) {
      err = MfllErr_BadArgument;
      goto lbExit;
    }

    pCapturer->queueSourceImage(sourceImg);
    pCapturer->queueSourceMonoImage(quarterImg);
    pCapturer->queueSourceTncsoBuf(tncso);
    pCapturer->queueGmv(mv);

    err = do_CaptureSingle(MFLL_INT2VOID(requestNo));

  } else {
    mfllLogD("%s: Bypass queueYuvCapture operation", __FUNCTION__);
  }

lbExit:
  syncAnnounceDone(&m_syncQueueYuvCapture[requestNo]);
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::setQueueYuvFramesCounts(uint32_t nums) {
  mfllFunctionIn();
  enum MfllErr err = MfllErr_Ok;

  /* use mutex to protect operating shoot state */
  pthread_mutex_lock(&m_mutexShoot);
  if (MFLL_UNLIKELY(m_bShooted)) {
    pthread_mutex_unlock(&m_mutexShoot);
    mfllLogW("MFLL has been shooted, catnot set queue frame number");
    err = MfllErr_Shooted;
    goto lbExit;
  } else {
    pthread_mutex_unlock(&m_mutexShoot);
  }

  if (MFLL_UNLIKELY(nums > getCaptureFrameNum())) {
    mfllLogW("Queue frame number(%d) is out of range.", nums);
    err = MfllErr_BadArgument;
    goto lbExit;
  }

  /* boundary blending frame number */
  if (getBlendFrameNum() >= nums) {
    m_dbgInfoCore.frameBlend = nums;
    /* by pass un-necessary operation due to no buffer, included the last frame
     */
    for (size_t i = (nums <= 0 ? 0 : nums - 1); i < MFLL_MAX_FRAMES; i++) {
      m_bypass.bypassBlending[i] = 1;
      m_bypass.bypassAllocMsbldBuffer[i] = 1;
      m_bypass.bypassMotionCompensation[i] = 1;
      m_bypass.bypassMotionEstimation[i] = 1;
      if (i + 1 < MFLL_MAX_FRAMES) {
        m_bypass.bypassEncodeDs[i + 1] = 1;
        m_bypass.bypassEncodeBfme[i + 1] = 1;
        m_bypass.bypassAllocDsBuffer[i + 1] = 1;
        m_bypass.bypassAllocBfmeBuffer[i + 1] = 1;
        syncAnnounceDone(&m_syncQueueYuvCapture[i + 1]);
      }
    }
  }

  m_caputredCount = nums;

lbExit:
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::registerEventListener(
    const std::shared_ptr<IMfllEventListener>& e) {
  bool b = false;

  pthread_mutex_lock(&m_mutexShoot);
  b = m_bShooted;
  pthread_mutex_unlock(&m_mutexShoot);

  if (MFLL_UNLIKELY(b)) {
    mfllLogW("%s: Mfll is shooted, ignored.", __FUNCTION__);
    return MfllErr_Shooted;
  }

  return registerEventListenerNoLock(e);
}

enum MfllErr MfllCore::registerEventListenerNoLock(
    const std::shared_ptr<IMfllEventListener>& e,
    int useInsert /* = 0 */) {
  mfllFunctionIn();
  vector<enum EventType> t = e->getListenedEventTypes();
  for (size_t i = 0; i < t.size(); i++) {
    if (useInsert == 0)
      m_event->registerEventListener(t[i], e);
    else
      m_event->registerEventListenerAsFirst(t[i], e);
  }

  mfllFunctionOut();
  return MfllErr_Ok;
}

enum MfllErr MfllCore::removeEventListener(IMfllEventListener* e) {
  bool b = false;

  pthread_mutex_lock(&m_mutexShoot);
  b = m_bShooted;
  pthread_mutex_unlock(&m_mutexShoot);

  if (MFLL_UNLIKELY(b)) {
    mfllLogW("%s: Mfll is shooted, ignored.", __FUNCTION__);
    return MfllErr_Shooted;
  }

  vector<enum EventType> t = e->getListenedEventTypes();
  for (size_t i = 0; i < t.size(); i++) {
    m_event->removeEventListener(t[i], e);
  }
  return MfllErr_Ok;
}

enum MfllErr MfllCore::setBypassOption(const MfllBypassOption_t& b) {
  bool shooted = false;

  pthread_mutex_lock(&m_mutexShoot);
  shooted = m_bShooted;
  pthread_mutex_unlock(&m_mutexShoot);

  if (MFLL_UNLIKELY(shooted)) {
    mfllLogW("%s: Mfll is shooted, ignored.", __FUNCTION__);
    return MfllErr_Shooted;
  }

  m_bypass = b;

  return MfllErr_Ok;
}

enum MfllErr MfllCore::setBypassOptionAsSingleFrame() {
  mfllAutoLogFunc();

  bool shooted = false;

  pthread_mutex_lock(&m_mutexShoot);
  shooted = m_bShooted;
  pthread_mutex_unlock(&m_mutexShoot);

  if (MFLL_UNLIKELY(shooted)) {
    mfllLogW("%s: Mfll is shooted, ignore.", __FUNCTION__);
    return MfllErr_Shooted;
  }

  m_bAsSingleFrame = 1;
  _updateSingeFrameBypassConfigLocked();

  return MfllErr_Ok;
}

enum MfllErr MfllCore::setCaptureResolution(unsigned int width,
                                            unsigned int height) {
  enum MfllErr err = MfllErr_Ok;
  MSize qyuvSize = IMfllCore::calQYuvSize(MSize(width, height));

  pthread_mutex_lock(&m_mutexShoot);
  if (MFLL_UNLIKELY(m_bShooted)) {
    err = MfllErr_Shooted;
    goto lbExit;
  }

  // Full Size
  m_imgoWidth = width;
  m_imgoHeight = height;
  // YUV Size
  m_width = width;
  m_height = height;
  // QYUV Size
  m_qwidth = qyuvSize.w;
  m_qheight = qyuvSize.h;

  // Pyramid Size
  m_pyramidSize[0].w = width;
  m_pyramidSize[0].h = height;

  for (size_t i = 1; i < MFLL_MAX_PYRAMID_SIZE; i++) {
    // update width and height: S(n+1) = (S(n) + 3)/4*2
    m_pyramidSize[i].w = (m_pyramidSize[i - 1].w + 3) / 4 * 2;
    m_pyramidSize[i].h = (m_pyramidSize[i - 1].h + 3) / 4 * 2;
  }

  /* update debug info too */
  m_dbgInfoCore.width = width;
  m_dbgInfoCore.height = height;
  m_dbgInfoCore.blend_yuv_width = m_width;
  m_dbgInfoCore.blend_yuv_height = m_height;

  mfllLogD3("(m_imgoWidth x m_imgoHeight) = (%d x %d)", m_imgoWidth,
            m_imgoHeight);
  mfllLogD3("(m_width x m_height) = (%d x %d)", m_width, m_height);
  mfllLogD3("(m_qwidth x m_qheight) = (%d x %d)", m_qwidth, m_qheight);
  for (size_t i = 0; i < MFLL_MAX_PYRAMID_SIZE; i++)
    mfllLogD3("pyramid F%zu (w x h) = (%d x %d)", i, m_pyramidSize[i].w,
              m_pyramidSize[i].h);

lbExit:
  pthread_mutex_unlock(&m_mutexShoot);
  if (err == MfllErr_Shooted)
    mfllLogW("MFLL has shooted, cannot set resolution");
  return err;
}

enum MfllErr MfllCore::setRrzoResolution(unsigned int width,
                                         unsigned int height) {
  enum MfllErr err = MfllErr_Ok;

  pthread_mutex_lock(&m_mutexShoot);
  if (MFLL_UNLIKELY(m_bShooted)) {
    err = MfllErr_Shooted;
    goto lbExit;
  }

  m_rrzoWidth = width;
  m_rrzoHeight = height;

  /* update debug info too */
  m_dbgInfoCore.rrzo_width = width;
  m_dbgInfoCore.rrzo_height = height;

lbExit:
  pthread_mutex_unlock(&m_mutexShoot);
  if (err == MfllErr_Shooted)
    mfllLogW("MFLL has shooted, cannot set resolution");
  return err;
}

enum MfllErr MfllCore::setMfb(const std::shared_ptr<IMfllMfb>& mfb) {
  enum MfllErr err = MfllErr_Ok;
  pthread_mutex_lock(&m_mutexShoot);
  if (MFLL_UNLIKELY(m_bShooted)) {
    err = MfllErr_Shooted;
    goto lbExit;
  }

  m_spMfb = mfb;

lbExit:
  pthread_mutex_unlock(&m_mutexShoot);
  if (err == MfllErr_Shooted)
    mfllLogW("MFLL has shooted, cannot set Mfb");
  return err;
}

enum MfllErr MfllCore::setPostviewBuffer(
    const std::shared_ptr<IMfllImageBuffer>& buffer,
    const MfllRect_t& srcCropRgn) {
  m_imgYuvPostview = buffer;
  // m_postviewCropRgn = srcCropRgn;
  return MfllErr_Ok;
}

enum MfllErr MfllCore::setThumbnailBuffer(
    const std::shared_ptr<IMfllImageBuffer>& buffer,
    const MUINT32& transform,
    const MRect& srcCropRgn) {
  m_imgYuvThumbnail = buffer;
  m_ptrImgYuvThumbnail = &(m_imgYuvThumbnail);
  m_thumbnailTransform = transform;
  m_thumbnailCropRgn = srcCropRgn;

  mfllLogD("%s: Thumbnail image transform %d", __FUNCTION__,
           m_thumbnailTransform);
  mfllLogD("%s: Thumbnail image crop region (%d, %d, %d x %d)", __FUNCTION__,
           m_thumbnailCropRgn.p.x, m_thumbnailCropRgn.p.y,
           m_thumbnailCropRgn.s.w, m_thumbnailCropRgn.s.h);
  return MfllErr_Ok;
}

enum MfllErr MfllCore::setMiddlewareInfo(const MfllMiddlewareInfo_t& info) {
  m_middlewareInfo.store(info);
  return MfllErr_Ok;
}

enum MfllErr MfllCore::setMixingBuffer(
    const MixYuvBufferType& type,
    const std::shared_ptr<IMfllImageBuffer>& buffer,
    const MUINT32& transform,
    const MRect& srcCropRgn) {
  std::unique_lock<std::mutex> locker(m_mixYuvBufferTypeMx);
  m_mixYuvBufferType = type;
  if (type == MixYuvType_Base || buffer == nullptr) {
    m_imgYuvMixedWorking.imgbuf = nullptr;
    m_ptrImgYuvMixedWorking = nullptr;
  } else {
    m_imgYuvMixedWorking.imgbuf = buffer;
    m_ptrImgYuvMixedWorking = &(m_imgYuvMixedWorking);
  }
  m_yuvOutputTransform = transform;
  m_yuvOutputCropRgn = srcCropRgn;
  m_mixYuvBufferTypeCond.notify_one();
  mfllLogD("%s: buffer type:%d", __FUNCTION__, type);

  mfllLogD("%s: Full image transform %d", __FUNCTION__, m_yuvOutputTransform);
  mfllLogD("%s: Full image crop region (%d, %d, %d x %d)", __FUNCTION__,
           m_yuvOutputCropRgn.p.x, m_yuvOutputCropRgn.p.y,
           m_yuvOutputCropRgn.s.w, m_yuvOutputCropRgn.s.h);
  return MfllErr_Ok;
}

enum MfllErr MfllCore::setMixingBuffer2(
    const std::shared_ptr<IMfllImageBuffer>& buffer,
    const MUINT32& transform,
    const MRect& srcCropRgn) {
  m_imgYuvOutput2 = buffer;
  m_ptrImgYuvOutput2 = &(m_imgYuvOutput2);
  m_yuvOutput2Transform = transform;
  m_yuvOutput2CropRgn = srcCropRgn;

  mfllLogD("%s: output2 image transform %d", __FUNCTION__,
           m_yuvOutput2Transform);
  mfllLogD("%s: output2 image crop region (%d, %d, %d x %d)", __FUNCTION__,
           m_yuvOutput2CropRgn.p.x, m_yuvOutput2CropRgn.p.y,
           m_yuvOutput2CropRgn.s.w, m_yuvOutput2CropRgn.s.h);
  return MfllErr_Ok;
}

enum MfllErr MfllCore::setSemanticBuffer(
    const std::shared_ptr<IMfllImageBuffer>& buffer,
    const MUINT32& transform,
    const MRect& srcCropRgn) {
  m_imgSemantic = buffer;
  m_ptrImgSemantic = &(m_imgSemantic);
  mfllLogD("%s: get SemanticBuffer %p",
      __FUNCTION__, m_imgSemantic.imgbuf->getVa());
  return MfllErr_Ok;
}

MixYuvBufferType MfllCore::getMixingBufferType() {
  std::unique_lock<std::mutex> locker(m_mixYuvBufferTypeMx);
  if (m_mixYuvBufferType == MixYuvType_Unknow) {
    mfllLogD("%s: wait buffer type update", __FUNCTION__);
    while (m_mixYuvBufferTypeCond.wait_for(locker, std::chrono::seconds(1)) ==
           std::cv_status::timeout) {
      mfllLogW("%s: get mix yuv buffer type timeout, use base yuv buffer",
               __FUNCTION__);
      return MixYuvType_Base;
    }
  }

  if (m_mixYuvBufferType == MixYuvType_Working) {
    if (MFLL_UNLIKELY(m_imgYuvMixedWorking.imgbuf == nullptr)) {
      mfllLogW(
          "%s: working buffer is nullptr, use base yuv buffer instead of "
          "working buffer",
          __FUNCTION__);
      return MixYuvType_Base;
    } else {
      mfllLogD("%s: use working buffer as mixing yuv buffer", __FUNCTION__);
    }
  } else {
    mfllLogD("%s: use base yuv buffer as mixing yuv buffer", __FUNCTION__);
  }

  return m_mixYuvBufferType;
}

enum MfllErr MfllCore::getBlendFrameSize(int& w, int& h) {
  w = m_width;
  h = m_height;

  return MfllErr_Ok;
}

enum MfllErr MfllCore::setSyncPrivateData(const std::deque<void*>& dataset) {
  enum MfllErr err = MfllErr_Ok;

  pthread_mutex_lock(&m_mutexShoot);

  if (MFLL_LIKELY(dataset.size() >= 3)) {
    NSCam::IMetadata* pAppMeta = static_cast<NSCam::IMetadata*>(dataset[0]);
    NSCam::IMetadata* pHalMeta = static_cast<NSCam::IMetadata*>(dataset[1]);
    m_vMetaApp.push_back(pAppMeta);
    m_vMetaHal.push_back(pHalMeta);
    // mcam::IImageBuffer *pLcsoImg =
    // static_cast<mcam::IImageBuffer*>(dataset[2]);

    {
      struct T {
        int64_t val;
        MBOOL result;
        T() : val(-1), result(MFALSE) {}
      } timestamp;

#if MTK_CAM_DISPAY_FRAME_CONTROL_ON
      timestamp.result = NSCam::IMetadata::getEntry<int64_t>(
          pHalMeta, MTK_P1NODE_FRAME_START_TIMESTAMP, timestamp.val);
#else
      timestamp.result = NSCam::IMetadata::getEntry<int64_t>(
          pAppMeta, MTK_SENSOR_TIMESTAMP, timestamp.val);
#endif

      mfllLogD3("%s:=========================", __FUNCTION__);
      mfllLogD3("%s: Get timestamp -> %d, timestamp->: %" PRIi64, __FUNCTION__,
                timestamp.result, timestamp.val);
      mfllLogD3("%s:=========================", __FUNCTION__);

      m_timestampSync.push_back(timestamp.val);
    }

    if (MFLL_UNLIKELY(m_timestampSync.size() == 1)) {
      struct T {
        int val;
        MBOOL result;
        T() : val(-1), result(MFALSE) {}
      } uniqueKey;

      uniqueKey.result = NSCam::IMetadata::getEntry<int>(
          pHalMeta, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, uniqueKey.val);

      mfllLogD3("%s:=========================", __FUNCTION__);
      mfllLogD3("%s: Get uniqueKey -> %d, uniqueKey->: %d", __FUNCTION__,
                uniqueKey.result, uniqueKey.val);
      mfllLogD3("%s:=========================", __FUNCTION__);

      m_uniqueKey = uniqueKey.val;
    }

    if (MFLL_LIKELY(m_spMfb.get())) {
      m_spMfb->setSyncPrivateData(dataset);
    } else {
      err = MfllErr_NotInited;
      goto lbExit;
    }
  } else {
    err = MfllErr_BadArgument;
    goto lbExit;
  }

lbExit:
  pthread_mutex_unlock(&m_mutexShoot);
  if (err == MfllErr_NotInited)
    mfllLogW("%s: setSyncPrivateData fail due to m_spMfb is null",
             __FUNCTION__);
  else if (err == MfllErr_BadArgument)
    mfllLogW("%s: setSyncPrivateData fail due to bad argument", __FUNCTION__);
  return err;
}

enum MfllErr MfllCore::setHalMetaOutput(IMetadata* pMeta) {
  enum MfllErr err = MfllErr_Ok;
  pthread_mutex_lock(&m_mutexShoot);
  std::unique_lock<std::mutex> locker(m_halMetaOutMx);

  if (MFLL_LIKELY(pMeta)) {
    m_ptrHalMetaOut = pMeta;
    mfllLogD3("%s: pMeta = %p", __FUNCTION__, pMeta);
  } else {
    err = MfllErr_BadArgument;
    goto lbExit;
  }

  if (MFLL_LIKELY(m_spMfb.get())) {
    m_spMfb->setHalMetaOutput(static_cast<void*>(m_ptrHalMetaOut));
  } else {
    err = MfllErr_NotInited;
    goto lbExit;
  }

lbExit:
  pthread_mutex_unlock(&m_mutexShoot);
  if (err == MfllErr_NotInited)
    mfllLogW("%s: setHalMetaOutput fail due to m_spMfb is null", __FUNCTION__);
  else if (err == MfllErr_BadArgument)
    mfllLogW("%s: setHalMetaOutput fail due to bad argument", __FUNCTION__);
  return err;
}

enum MfllErr MfllCore::setAppMetaOutput(IMetadata* pMeta) {
  enum MfllErr err = MfllErr_Ok;
  pthread_mutex_lock(&m_mutexShoot);
  std::unique_lock<std::mutex> locker(m_appMetaOutMx);

  if (MFLL_LIKELY(pMeta)) {
    m_ptrAppMetaOut = pMeta;
    mfllLogD3("%s: pMeta = %p", __FUNCTION__, pMeta);
  } else {
    err = MfllErr_BadArgument;
    goto lbExit;
  }

  if (MFLL_LIKELY(m_spMfb.get())) {
    m_spMfb->setAppMetaOutput(static_cast<void*>(m_ptrAppMetaOut));
  } else {
    err = MfllErr_NotInited;
    goto lbExit;
  }

lbExit:
  pthread_mutex_unlock(&m_mutexShoot);
  if (err == MfllErr_NotInited)
    mfllLogW("%s: setAppMetaOutput fail due to m_spMfb is null", __FUNCTION__);
  else if (err == MfllErr_BadArgument)
    mfllLogW("%s: setAppMetaOutput fail due to bad argument", __FUNCTION__);
  return err;
}

bool MfllCore::_isNeedResizedYBuffer(void) {
  /*
   * If downscale denoise enabled, and capture as single frame, we don't need
   * resized Y8 because there no MEMC in need
   */
  if (m_bDoDownscale && m_bAsSingleFrame)
    return false;

  if (getMemcInstanceNum() <= 0)
    return false;

  if (m_qwidth <= 0 || m_qheight <= 0) {
    mfllLogE("%s: quarter size width and height(%dx%d) is werid!!!",
             __FUNCTION__, m_qwidth, m_qheight);
    return false;
  }

  return true;
}

void MfllCore::_updateSingeFrameBypassConfigLocked(void) {
  if (!m_bAsSingleFrame)
    return;

  // bypass all MEMC and blending
  for (int i = 0; i < MFLL_MAX_FRAMES; i++) {
    // no need RAW stage in MfllCore
    m_bypass.bypassAllocRawBuffer[i] = 1;
    m_bypass.bypassAllocRrzoBuffer[i] = 1;

    // no need BFBLD stage, but if Downscale-Denoise enable, need index = 0, see
    // below.
    m_bypass.bypassAllocQyuvBuffer[i] = 1;  // no need allocate QYuv Buffer
    m_bypass.bypassAllocBfmeBuffer[i] = 1;  // no need allocate Bfme Buffer
    m_bypass.bypassEncodeQYuv[i] = 1;
    m_bypass.bypassEncodeBfme[i] = 1;

    // no need MEMC
    m_bypass.bypassAllocMemc[i] = 1;
    m_bypass.bypassMotionCompensation[i] = 1;
    m_bypass.bypassMotionEstimation[i] = 1;

    // no need MFB
    m_bypass.bypassBlending[i] = 1;
  }

  // If Downscale-Denoise enabled, we need the first QYuvBuffer set (do not
  // bypass)
  if (m_bDoDownscale)
    m_bypass.bypassAllocQyuvBuffer[0] = 0;

  // bypass all buffer allocation expect GOLDEN
  m_bypass.bypassAllocWeighting[0] = 1;
  m_bypass.bypassAllocWeighting[1] = 1;
  m_bypass.bypassAllocWeighting[2] = 1;
  m_bypass.bypassAllocYuvMcWorking = 1;
  m_bypass.bypassAllocYuvWorking = 1;

  // bypass BFBLD (base YUV)
  m_bypass.bypassAllocYuvBase = 1;
  m_bypass.bypassEncodeYuvBase = 1;
  m_bypass.bypassBss = 1;

  // no need MIX
  m_bypass.bypassAllocYuvMixing = 1;
  m_bypass.bypassMixing = 1;
}

enum MfllErr MfllCore::setInputYuvFormat(const InputYuvFmt fmt) {
  MfllErr err = MfllErr_Ok;

  pthread_mutex_lock(&m_mutexShoot);
  if (m_bShooted) {
    err = MfllErr_Shooted;
    goto lbExit;
  }

  m_internalYuvFmt.store(fmt);

lbExit:
  pthread_mutex_unlock(&m_mutexShoot);
  return err;
}

InputYuvFmt MfllCore::getInputYuvFormat() const {
  return m_internalYuvFmt.load();
}

std::shared_ptr<IMfllMfb> MfllCore::getMfb(void) {
  std::shared_ptr<IMfllMfb> r;

  pthread_mutex_lock(&m_mutexShoot);
  r = m_spMfb;
  pthread_mutex_unlock(&m_mutexShoot);

  return r;
}

std::shared_ptr<IMfllCapturer> MfllCore::getCapturer(void) {
  return m_spCapturer;
}

enum MfllErr MfllCore::setCapturer(
    const std::shared_ptr<IMfllCapturer>& capturer) {
  enum MfllErr err = MfllErr_Ok;

  pthread_mutex_lock(&m_mutexShoot);
  if (MFLL_UNLIKELY(m_bShooted)) {
    err = MfllErr_Shooted;
    goto lbExit;
  }

  m_spCapturer = capturer;

lbExit:
  pthread_mutex_unlock(&m_mutexShoot);
  if (err == MfllErr_Shooted)
    mfllLogW("MFLL has shooted, cannot set Q resolution");
  return err;
}

enum MfllErr MfllCore::setIspTuningHint(const int ISP_TuningHint) {
  enum MfllErr err = MfllErr_Ok;

  pthread_mutex_lock(&m_mutexShoot);
  if (MFLL_UNLIKELY(m_bShooted)) {
    err = MfllErr_Shooted;
    goto lbExit;
  }

  m_ispTuningHint = ISP_TuningHint;

lbExit:
  pthread_mutex_unlock(&m_mutexShoot);
  if (err == MfllErr_Shooted)
    mfllLogW("MFLL has shooted, cannot set ISP stage");
  return err;
}

std::shared_ptr<IMfllImageBuffer> MfllCore::retrieveBuffer(
    const enum MfllBuffer& s,
    unsigned int index /* = 0 */) {
  return retrievePyramidBuffer(s, index, 0);
}

std::shared_ptr<IMfllImageBuffer> MfllCore::retrievePyramidBuffer(
    const enum MfllBuffer& s,
    unsigned int index,
    int stage) {
  enum MfllErr err = MfllErr_Ok;
  std::shared_ptr<IMfllImageBuffer> p = NULL;

  switch (s) {
    case MfllBuffer_Raw:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE(
            "%s: get raw buffer but index is wrong (index, max) = (%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = m_imgRaws[index].getImgBufLocked();
      break;
    case MfllBuffer_Rrzo:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE(
            "%s: get rrzo buffer but index is wrong (index, max) = (%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = m_imgRrzos[index].getImgBufLocked();
      break;
    case MfllBuffer_DsYuv:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE("%s: get ds buffer but index is wrong (index, max) = (%d, %d)",
                 __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      if (MFLL_UNLIKELY(stage < 0 ||
                        stage >=
                            static_cast<int>(m_imgDsYuvs[index].getSize()))) {
        mfllLogE(
            "%s: get ds buffer but stage is wrong (stage, max) = (%d, %zu)",
            __FUNCTION__, stage, m_imgDsYuvs[index].getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = m_imgDsYuvs[index].images[stage].getImgBufLocked();
      break;
    case MfllBuffer_QYuv:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE(
            "%s: get qyuv buffer but index is wrong (index, max) = (%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = m_imgQYuvs[index].getImgBufLocked();
      break;
    case MfllBuffer_BfmeYuv:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE(
            "%s: get bfme buffer but index is wrong (index, max) = (%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = m_imgBfmeYuvs[index].getImgBufLocked();
      break;
    case MfllBuffer_AlgorithmWorking:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum() - 1))) {
        mfllLogE(
            "%s: get algorithm working buffer but index is wrong (index, max) "
            "= (%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = m_imgMemc[index].getImgBufLocked();
      break;
    case MfllBuffer_FullSizeYuv:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE(
            "%s: get full size YUV buffer but index is wrong (index, max) = "
            "(%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = m_imgYuvs[index].getImgBufLocked();
      break;
    case MfllBuffer_PostviewYuv:
      p = m_imgYuvPostview.getImgBufLocked();
      break;
    case MfllBuffer_ThumbnailYuv:
      p = m_imgYuvThumbnail.getImgBufLocked();
      break;
    case MfllBuffer_BaseYuv:
      if (MFLL_UNLIKELY(
              m_ptrImgYuvBase &&
              (stage < 0 ||
               stage >= static_cast<int>(m_ptrImgYuvBase->getSize())))) {
        mfllLogE(
            "%s: get msbld_base buffer but stage is wrong (stage, max) = (%d, "
            "%zu)",
            __FUNCTION__, stage, m_ptrImgYuvBase->getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = (m_ptrImgYuvBase ? m_ptrImgYuvBase->images[stage].getImgBufLocked()
                           : nullptr);
      break;
    case MfllBuffer_ReferenceYuv:
      if (MFLL_UNLIKELY(
              m_ptrImgYuvRef &&
              (stage < 0 ||
               stage >= static_cast<int>(m_ptrImgYuvRef->getSize())))) {
        mfllLogE(
            "%s: get msbld_ref buffer but stage is wrong (stage, max) = (%d, "
            "%zu)",
            __FUNCTION__, stage, m_ptrImgYuvRef->getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = (m_ptrImgYuvRef ? m_ptrImgYuvRef->images[stage].getImgBufLocked()
                          : nullptr);
      break;
    case MfllBuffer_BlendedYuv:
      if (MFLL_UNLIKELY(
              m_ptrImgYuvBlended &&
              (stage < 0 ||
               stage >= static_cast<int>(m_ptrImgYuvBlended->getSize())))) {
        mfllLogE(
            "%s: get msbld_out buffer but stage is wrong (stage, max) = (%d, "
            "%zu)",
            __FUNCTION__, stage, m_ptrImgYuvBlended->getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = (m_ptrImgYuvBlended
               ? m_ptrImgYuvBlended->images[stage].getImgBufLocked()
               : nullptr);
      break;
    case MfllBuffer_MixedYuv:
      p = (m_ptrImgYuvMixed ? m_ptrImgYuvMixed->getImgBufLocked() : nullptr);
      break;
    case MfllBuffer_MixedYuvWorking:
      p = (m_ptrImgYuvMixedWorking ? m_ptrImgYuvMixedWorking->getImgBufLocked()
                                   : nullptr);
      break;
    case MfllBuffer_WeightingIn:
      if (MFLL_UNLIKELY(
              m_ptrImgWeightingIn &&
              (stage < 0 ||
               stage >= static_cast<int>(m_ptrImgWeightingIn->getSize())))) {
        mfllLogE(
            "%s: get msbld_wt_in buffer but stage is wrong (stage, max) = (%d, "
            "%zu)",
            __FUNCTION__, stage, m_ptrImgWeightingIn->getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = (m_ptrImgWeightingIn
               ? m_ptrImgWeightingIn->images[stage].getImgBufLocked()
               : nullptr);
      break;
    case MfllBuffer_WeightingOut:
      if (MFLL_UNLIKELY(
              m_ptrImgWeightingOut &&
              (stage < 0 ||
               stage >= static_cast<int>(m_ptrImgWeightingOut->getSize())))) {
        mfllLogE(
            "%s: get msbld_wt_out buffer but stage is wrong (stage, max) = "
            "(%d, "
            "%zu)",
            __FUNCTION__, stage, m_ptrImgWeightingOut->getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = (m_ptrImgWeightingOut
               ? m_ptrImgWeightingOut->images[stage].getImgBufLocked()
               : nullptr);
      break;
    case MfllBuffer_RECI:
      if (MFLL_UNLIKELY(stage < 0 ||
                        stage >= static_cast<int>(m_imgReci.getSize()))) {
        mfllLogE(
            "%s: get reci buffer but stage is wrong (stage, max) = (%d, %zu)",
            __FUNCTION__, stage, m_imgReci.getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = m_imgReci.images[stage].getImgBufLocked();
      break;
    default:
      mfllLogE("%s: unsupport buffer %d", __FUNCTION__, static_cast<int>(s));
      err = MfllErr_NotSupported;
      goto lbExit;
  }

lbExit:
  return p;
}

enum MfllErr MfllCore::releaseBuffer(const enum MfllBuffer& s,
                                     unsigned int index) {
  enum MfllErr err = MfllErr_Ok;
  mfllLogD3("%s: (type:%d, index:%d)", __FUNCTION__, s, index);
  switch (s) {
    case MfllBuffer_Raw:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE("%s: raw buffer index is out of range (index, max) = (%d, %d)",
                 __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      m_imgRaws[index] = 0;
      break;
    case MfllBuffer_Rrzo:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE(
            "%s: rrzo buffer index is out of range (index, max) = (%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      m_imgRrzos[index] = 0;
      break;
    case MfllBuffer_DsYuv:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE("%s: ds pyramid index is out of range (index, max) = (%d, %d)",
                 __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      m_imgDsYuvs[index].releaseBufLocked();
      break;
    case MfllBuffer_QYuv:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE(
            "%s: qyuv buffer index is out of range (index, max) = (%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      m_imgQYuvs[index] = 0;
      break;
    case MfllBuffer_BfmeYuv:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE(
            "%s: bfme buffer index is out of range (index, max) = (%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      m_imgBfmeYuvs[index] = 0;
      break;
    case MfllBuffer_AlgorithmWorking:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum() - 1))) {
        mfllLogE(
            "%s: algorithm working buffer but index is wrong (index, max) = "
            "(%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      m_imgMemc[index] = 0;
      break;
    case MfllBuffer_FullSizeYuv:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getCaptureFrameNum()))) {
        mfllLogE(
            "%s: qyuv buffer index is out of range (index, max) = (%d, %d)",
            __FUNCTION__, index, getCaptureFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      m_imgYuvs[index] = 0;
      break;
    case MfllBuffer_PostviewYuv:
      m_imgYuvPostview = 0;
      break;
    case MfllBuffer_ThumbnailYuv:
      m_imgYuvThumbnail = 0;
      break;
    case MfllBuffer_BaseYuv:
      if (m_ptrImgYuvBase)
        (*m_ptrImgYuvBase) = 0;
      break;
    case MfllBuffer_ReferenceYuv:
      if (m_ptrImgYuvRef)
        (*m_ptrImgYuvRef) = 0;
      break;
    case MfllBuffer_BlendedYuv:
      if (m_ptrImgYuvBlended)
        (*m_ptrImgYuvBlended) = 0;
      break;
    case MfllBuffer_MixedYuv:
      if (m_ptrImgYuvMixed)
        (*m_ptrImgYuvMixed) = 0;
      break;
    case MfllBuffer_MixedYuvWorking:
      if (m_ptrImgYuvMixedWorking)
        (*m_ptrImgYuvMixedWorking) = 0;
      break;
    case MfllBuffer_WeightingIn:
      if (m_ptrImgWeightingIn)
        (*m_ptrImgWeightingIn) = 0;
      break;
    case MfllBuffer_WeightingOut:
      if (m_ptrImgWeightingOut)
        (*m_ptrImgWeightingOut) = 0;
      break;
    default:
      mfllLogE("%s: unsupport buffer %d", __FUNCTION__, static_cast<int>(s));
      err = MfllErr_NotSupported;
      goto lbExit;
  }
lbExit:
  return err;
}

enum MfllErr MfllCore::updateExifInfo(unsigned int key, uint32_t value) {
  return m_spExifInfo->updateInfo(key, value);  // this operator is thread-safe
}

const std::shared_ptr<IMfllExifInfo>& MfllCore::getExifContainer() {
  return m_spExifInfo;
}

MfllMiddlewareInfo_t MfllCore::getMiddlewareInfo() const {
  return m_middlewareInfo.load();
}

ImageFormat MfllCore::getInputYuvFmtDs() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_YUV_P012;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

ImageFormat MfllCore::getInputYuvFmtAfbld() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_YUV_P010;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

ImageFormat MfllCore::getInputYuvFmtYuvQ() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_YUV_P010;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

ImageFormat MfllCore::getInputYuvFmtYuvFull() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_YUV_P010;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

ImageFormat MfllCore::getInputYuvFmtYuvBase() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_YUV_P010;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

ImageFormat MfllCore::getInputYuvFmtYuvGolden() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_YUV_P010;
    // case InputYuvFmt_Nv21:       return ImageFormat_Nv12; // we always using
    // NV12 for YUV golen case InputYuvFmt_Nv12:       return ImageFormat_Nv12;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

ImageFormat MfllCore::getInputYuvFmtYuvMcWorking() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_YUV_P010;
    // case InputYuvFmt_Nv21:       return ImageFormat_Nv21;
    // case InputYuvFmt_Nv12:       return ImageFormat_Nv12;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

ImageFormat MfllCore::getInputYuvFmtYuvWorking() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_YUV_P010;
    // case InputYuvFmt_Nv21:       return ImageFormat_Nv21;
    // case InputYuvFmt_Nv12:       return ImageFormat_Nv12;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

ImageFormat MfllCore::getInputYuvFmtYuvBFME() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_Y8;
    // case InputYuvFmt_Nv21:       return ImageFormat_Nv21;
    // case InputYuvFmt_Nv12:       return ImageFormat_Nv12;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

ImageFormat MfllCore::getInputYuvFmtWeightingTable() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_Y8;
    // case InputYuvFmt_Nv21:
    // case InputYuvFmt_Nv12:       return ImageFormat_Sta8;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

ImageFormat MfllCore::getInputYuvFmtMemcWorking() const {
  switch (m_internalYuvFmt.load()) {
    case InputYuvFmt_YUV_P010:
      return ImageFormat_Y8;
    // case InputYuvFmt_Nv21:
    // case InputYuvFmt_Nv12:       return ImageFormat_Sta8;
    default:
      break;
  }
  mfllLogE("%s: m_internalYuvFmt is undefined", __FUNCTION__);
  *(volatile uint32_t*)(0x00000000) = 0xDEADFEED;
  return ImageFormat_Unknown;
}

/**
 *  ---------------------------------------------------------------------------
 *  MFLL OPERATIONS
 *
 *  These functions are operations that MFLL will invoke. Function name template
 *  is do{$action} where {$action} is the meaniful name for the operation
 *  -----------------------------------------------------------------------------
 */

/**
 *  The first operation of MFLL is to capture frames, but it's necessary to wait
 *  RAW buffers and QYUV buffers for capture are ready.
 *
 *  We have to capture getBlendFrameNum() RAW and QYUV frames by IMfllCapturer
 */
enum MfllErr MfllCore::doCapture(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* invokes events */
  m_event->onEvent(EventType_Capture, status, this);
  /* display enter function log */
  mfllFunctionIn();
  mfllTraceCall();

  if (m_bypass.bypassCapture || status.ignore) {
    mfllLogD("%s: Bypass capture operation", __FUNCTION__);
    status.ignore = 1;
  } else {
    err = do_Capture(__arg);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_Capture, status, this);
  syncAnnounceDone(&m_syncCapture);
  mfllFunctionOut();
  return err;
}

/**
 *  Best Shot Selection should takes captured images
 */
enum MfllErr MfllCore::doBss(intptr_t intptrframeCount) {
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  int bssFrameCount = intptrframeCount;

  /* conditions */
  syncWaitDone(&m_syncCapture);
  /* display enter function log */
  mfllFunctionIn();
  mfllTraceCall();
  /* trigger events */
  m_event->onEvent(EventType_Bss, status, this,
                   reinterpret_cast<void*>(&bssFrameCount));

  /* check property if force disable BSS */
  if (MFLL_UNLIKELY(m_spProperty->getBss() <= 0)) {
    mfllLogD("%s: Bypass bss due to force disable by property", __FUNCTION__);
    m_bypass.bypassBss = 1;
  }

  if (m_bypass.bypassBss || status.ignore || (bssFrameCount <= 0)) {
    mfllLogD("%s: Bypass bss", __FUNCTION__);
    status.ignore = 1;
    m_dbgInfoCore.bss_enable = 0;
  } else {
    m_dbgInfoCore.bss_enable = 1;

    /* if frame capture number is smaller that target, assign it */
    if (static_cast<int>(getCaptureFrameNum()) < bssFrameCount)
      bssFrameCount = getCaptureFrameNum();

    /* if real frame captured is smaller that target, assign it */
    if (static_cast<int>(m_caputredCount) < bssFrameCount)
      bssFrameCount = static_cast<int>(m_caputredCount);

    err = do_Bss(bssFrameCount);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_Bss, status, this,
                     reinterpret_cast<void*>(&bssFrameCount));

  syncAnnounceDone(&m_syncBss);

  mfllFunctionOut();

  return err;
}

/**
 *  To encode base RAW buffer to YUV base buffer. This operation must be invoked
 *  after doBss() has done and YUV base buffer is available to use. Hence the
 *  conditions are:
 *
 *  1. Buffer of YUV base is ready
 */
enum MfllErr MfllCore::doEncodeYuvBase(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* display enter function log */
  mfllFunctionIn();
  mfllTraceCall();
  /* invokes events */
  m_event->onEvent(EventType_EncodeYuvBase, status, this);

  if (m_bypass.bypassEncodeYuvBase || status.ignore) {
    mfllLogD("%s: Bypass encoding YUV base", __FUNCTION__);
    status.ignore = 1;
  } else {
    err = do_EncodeYuvBase(__arg);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_EncodeYuvBase, status, this);
  syncAnnounceDone(&m_syncEncodeYuvBase);
  mfllFunctionOut();
  return err;
}

/**
 *  To encode base RAW buffer to YUV golden buffer. This operation must be
 * invoked after doBss() has done and YUV golden buffer is available to use.
 *
 *  1. Buffer of YUV golden is ready
 */
enum MfllErr MfllCore::doEncodeYuvGolden(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* display enter function log */
  mfllFunctionIn();
  mfllTraceCall();
  /* invokes events */
  m_event->onEvent(EventType_EncodeYuvGolden, status, this);  // invokes events

  if (m_bypass.bypassEncodeYuvGolden || status.ignore) {
    mfllLogD("%s: Bypass encoding YUV golden", __FUNCTION__);
    status.ignore = 1;
  } else {
    /* if downscale enabled + single frame, we have to do two pass P2,
     * the same as Single Frame capture.
     */
    if (m_bDoDownscale && m_bAsSingleFrame) {
      err = do_EncodeYuvGoldenDownscale(__arg);
      if (err != MfllErr_Ok) {
        goto lbExit;
      }
    }
    err = do_EncodeYuvGolden(__arg);
    if (err != MfllErr_Ok) {
      goto lbExit;
    }
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_EncodeYuvGolden, status, this);
  syncAnnounceDone(&m_syncEncodeYuvGolden);

  m_imgRrzos[0].releaseBufLocked();
  m_imgRaws[0].releaseBufLocked();

  mfllFunctionOut();
  return err;
}

/**
 *  Encode Raw to QYuv. This operation must be invoked after RAW domain BSS
 *  while these conditions are matched:
 *
 *  1. BSS has been done
 */
enum MfllErr MfllCore::doEncodeQYuv(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  syncWaitDone(&m_syncAllocYuvQ[index]);

  mfllFunctionInInt(index);
  mfllTraceCall();

  /* invokes event */
  m_event->onEvent(EventType_CaptureYuvQ, status, this, MFLL_INT2VOID(index));

  if (m_bypass.bypassEncodeQYuv[index] || status.ignore) {
    mfllLogD("%s: Bypass encode QYuv(%d)", __FUNCTION__, index);
    status.ignore = 1;
    syncWaitDone(&m_syncQueueYuvCapture[index]);
  } else {
    err = do_EncodeQYuv(void_index);
    if (err != MfllErr_Ok) {
      status.ignore = 1;
    }
    syncAnnounceDone(&m_syncQueueYuvCapture[index]);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_CaptureYuvQ, status, this, MFLL_INT2VOID(index));
  syncAnnounceDone(&m_syncCapturedYuvQ[index]);

  // late release, except RAW index 0 (index 0 will be used by encode yuv base)
  if (index != 0) {
    m_imgRrzos[index].releaseBufLocked();
    m_imgRaws[index].releaseBufLocked();
  }

  mfllFunctionOut();
  return err;
}

/**
 *  Encode YUV to Yuv. This operation must be invoked after doEncodeQYuv
 */
enum MfllErr MfllCore::doEncodeBfme(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  syncWaitDone(&m_syncCapturedYuvQ[index]);

  mfllFunctionInInt(index);
  mfllTraceCall();

  /* invokes event */
  m_event->onEvent(EventType_CaptureBfme, status, this, MFLL_INT2VOID(index));

  if (m_bypass.bypassEncodeBfme[index] || status.ignore) {
    mfllLogD("%s: Bypass encode BFME(%d)", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_EncodeBfme(void_index);
    if (err != MfllErr_Ok) {
      status.ignore = 1;
    }
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_CaptureBfme, status, this, MFLL_INT2VOID(index));
  syncAnnounceDone(&m_syncBfme[index]);

  mfllFunctionOut();
  return err;
}

/**
 *  Encode YUV to Pyramid YUVs. This operation must be invoked after QYuv Encode
 *  while these conditions are matched:
 *
 *  1. BSS has been done
 */
enum MfllErr MfllCore::doEncodeDs(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;
  syncWaitDone(&m_syncQueueYuvCapture[index]);
  if (index)
    syncWaitDone(&m_syncMotionCompensation[index - 1]);
  if (index >= MFLL_MAX_DS_NUMBER)
    syncWaitDone(&m_syncBlending[index - MFLL_MAX_DS_NUMBER]);

  mfllFunctionInInt(index);
  mfllTraceCall();

  /* invokes event */
  m_event->onEvent(EventType_CaptureDs, status, this, MFLL_INT2VOID(index));

  if (m_bypass.bypassEncodeDs[index] || status.ignore) {
    mfllLogD("%s: Bypass encode DS(%d)", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    if (index == 0 && (m_enableAIcolor.enable ||
                       m_enableAIcolor.enable_nr ||
                       m_enableAIcolor.enable_ee))
      err = do_AISeg(void_index);

    err = do_EncodeDs(void_index);
    if (err != MfllErr_Ok) {
      status.ignore = 1;
    }
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_CaptureDs, status, this, MFLL_INT2VOID(index));
  syncAnnounceDone(&m_syncCapturedDs[index]);

  mfllFunctionOut();
  return err;
}

/**
 *  Encode Vb1 to VB2~VB5. This operation must be invoked after DS Encode
 *  while these conditions are matched:
 *
 *  1. doEncodeDs(void_index) has been done
 *  2. void_index > 0
 */
enum MfllErr MfllCore::doEncodeVb(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  syncWaitDone(&m_syncCapturedDs[index]);

  mfllFunctionInInt(index);
  mfllTraceCall();

  if (index == 0) {
    mfllLogD("%s: No need encode VB(%d)", __FUNCTION__, index);
    err = MfllErr_Ok;
    goto lbExit;
  }

  /* invokes event */
  m_event->onEvent(EventType_CaptureVb, status, this, MFLL_INT2VOID(index));

  if (m_bypass.bypassEncodeDs[index] || status.ignore) {
    mfllLogD("%s: Bypass encode VB(%d)", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_EncodeVb(void_index);
    if (err != MfllErr_Ok) {
      status.ignore = 1;
    }
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_CaptureVb, status, this, MFLL_INT2VOID(index));
  syncAnnounceDone(&m_syncCapturedVb[index]);

  mfllFunctionOut();
  return err;
}

/**
 *  Multi-Scale Fusion using MTK hardware, furthurmore, operation fusion depends
 * on that the previous fusion output. Therefore, the conditions of this
 * operaion are:
 *
 *  1. Pyramid YUV working buffer for blending is ready.
 *  2. The i-th motion compensation has been done.
 *  3. The (i-1)-th fusion has been done.
 */
enum MfllErr MfllCore::doMsBlending(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;
  bool directlink = false;

  /* conditions */
  syncWaitDone(&m_syncCapturedDs[index]);
  syncWaitDone(&m_syncCapturedDs[index + 1]);
  syncWaitDone(&m_syncCapturedVb[index + 1]);

  mfllFunctionInInt(index);
  mfllTraceCall();

  /* if blended, ping-pong the base YUV <-> blended YUV buffers */
  if (m_blendedCount > 0) {
    /* ping-pong YUV base <--> YUV blended */
    swap<PyramidImages*>(m_ptrImgYuvBase, m_ptrImgYuvBlended);
    swap<PyramidImages*>(m_ptrImgWeightingIn, m_ptrImgWeightingOut);
  } else {
    m_ptrImgYuvBase = &(m_imgDsYuvs[index]);
    m_ptrImgYuvBlended = &(m_imgMsBlended[0]);
    m_ptrImgWeightingIn = &(m_imgWeightings[0]);
    m_ptrImgWeightingOut = &(m_imgWeightings[1]);
  }

  m_ptrImgYuvRef = &(m_imgDsYuvs[index + 1]);

  // last blending
  if (getFrameCapturedNum() == index + 2) {
    if (getMixingBufferType() == MixYuvType_Working) {
      mfllLogD("%s: use working buffer as output", __FUNCTION__);
      m_ptrImgYuvMixed = m_ptrImgYuvMixedWorking;
    } else {
      err = MfllErr_BadArgument;
      goto lbExit;
    }
    //
    if (getMixingBufferType() != MixYuvType_Working) {
      err = MfllErr_BadArgument;
      goto lbExit;
    }
    m_ptrImgYuvBlended->images[0].imgbuf = m_ptrImgYuvMixed->imgbuf;
  }

  /* trigger events */
  m_event->onEvent(EventType_Blending, status, this, MFLL_INT2VOID(index));

  if (m_bypass.bypassBlending[index] || status.ignore) {
    mfllLogD("%s: Bypass blending(%d)", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_MsBlending(void_index);
  }

lbExit:
  status.err = err;

  /* if ignored or something wrong, ping-pong back if blended count > 0 */
  if (status.ignore || err != MfllErr_Ok) {
    /**
     *  if m_blendedCount > 0 which means YUV base and blended buffers have been
     *  exchanged hence we need exchange them back
     */
    if (m_blendedCount > 0) {
      /* ping-pong YUV base <--> YUV blended */
      swap<PyramidImages*>(m_ptrImgYuvBase, m_ptrImgYuvBlended);
      swap<PyramidImages*>(m_ptrImgWeightingIn, m_ptrImgWeightingOut);
    }
  }

  m_event->doneEvent(EventType_Blending, status, this, MFLL_INT2VOID(index));
  syncAnnounceDone(&m_syncBlending[index]);

  if (status.ignore == 0 && err == MfllErr_Ok) {
    mfllLogD("%s: blending (%d) ok", __FUNCTION__, index);
    if (m_blendedCount == 1) {
      mfllLogD("%s: re-use input base buffer for 2nd blend", __FUNCTION__);
      m_imgMsBlended[1].images[0].imgbuf = m_imgYuvs[0].imgbuf;
      /* prevent the best yuv frame (m_imgYuvs[0]) to be over write*/
      mfllLogD3(
          "%s: use blended[1] yuv buffer as ping-pong buffer for next round",
          __FUNCTION__);
      m_ptrImgYuvBase = &(m_imgMsBlended[1]);
    }
  }

  mfllFunctionOut();
  return err;
}

/**
 *  Calculate motion estimation using MfllMemc. This operation must be invoked
 *  while these conditions are matched:
 *
 *  1. BSS has been done
 *  1. QYuv Base and Ref Image has been done
 */
enum MfllErr MfllCore::doMotionEstimation(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* conditions */
  syncWaitDone(&m_syncBss);  // we dont need to wait capture due to BSS does

  /* conditions */
  syncWaitDone(&m_syncBfme[0]);          // Base Image for Me
  syncWaitDone(&m_syncBfme[index + 1]);  // Ref Image for Me

  mfllFunctionInInt(index);
  mfllTraceCall();

  /* invokes event */
  m_event->onEvent(EventType_MotionEstimation, status, this,
                   MFLL_INT2VOID(index));

  if (m_bypass.bypassMotionEstimation[index] || status.ignore) {
    mfllLogD("%s: Bypass motion estimation(%d)", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_MotionEstimation(void_index);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_MotionEstimation, status, this,
                     MFLL_INT2VOID(index));
  syncAnnounceDone(&m_syncMotionEstimation[index]);
  mfllFunctionOut();
  return err;
}

/**
 *  Motion compensation is a pure software algorithm, the i-th motion
 * compensation should be executed if only if:
 *
 *  1. The i-th motion estimation has been done.
 *  2. The (i-1)-th compensation has been done (if i > 1)
 */
enum MfllErr MfllCore::doMotionCompensation(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* conditions */
  syncWaitDone(&m_syncMotionEstimation[index]);
  if (index > 0)
    syncWaitDone(&m_syncMotionCompensation[index - 1]);

  mfllFunctionInInt(index);
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_MotionCompensation, status, this,
                   MFLL_INT2VOID(index));

  if (m_bypass.bypassMotionCompensation[index] || status.ignore) {
    mfllLogD("%s: Bypass motion compensation(%d)", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_MotionCompensation(void_index);
  }

lbExit:
  status.err = err;

  if (status.ignore || err != MfllErr_Ok) {
    m_dbgInfoCore.memc_skip = (1 << index);
  }

  m_event->doneEvent(EventType_MotionCompensation, status, this,
                     MFLL_INT2VOID(index));
  syncAnnounceDone(&m_syncMotionCompensation[index]);
  mfllFunctionOut();
  return err;
}

/**
 *  Blending using MTK hardware, furthurmore, operation blending depends on that
 *  the previous blended output. Therefore, the conditions of this operaion are:
 *
 *  1. YUV working buffer for blending is ready.
 *  2. The i-th motion compensation has been done.
 *  3. The (i-1)-th blending has been done.
 */
enum MfllErr MfllCore::doBlending(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_NotSupported;

  mfllFunctionIn();
  mfllTraceCall();

  mfllLogE("Not support for doBlending(%d)", index);

  mfllFunctionOut();
  return err;
}

/**
 *  Mixing a blended frame and a golden frame. Therefore, we must have a blended
 *  frame which means that this operation must wait until blending done. Hence
 *  the conditions are
 *
 *  1. YUV mixing output frame buffer ready
 *  2. All blending has been done.
 */
enum MfllErr MfllCore::doMixing(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  mfllFunctionIn();
  mfllTraceCall();

  if (m_ptrImgSemantic) {
    m_spMfb->getAIcolorSemanticMap(m_ptrImgSemantic->imgbuf);
  }

  m_event->doneEvent(EventType_Mixing, status, this);

  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doAllocRawBuffer(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocRawBuffer[index]);

  mfllFunctionIn();
  mfllTraceCall();
  /* trigger events */
  m_event->onEvent(EventType_AllocateRawBuffer, status, this,
                   MFLL_INT2VOID(index));

  if (m_bypass.bypassAllocRawBuffer[index] || status.ignore) {
    mfllLogD3("%s: Bypass allocate raw(%d) buffers", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_AllocRawBuffer(void_index);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateRawBuffer, status, this,
                     MFLL_INT2VOID(index));
  mfllFunctionOut();
  m_bypass.bypassAllocRawBuffer[index] = 1;  // ignore the next round
  return err;
}

enum MfllErr MfllCore::doAllocRrzoBuffer(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocRrzoBuffer[index]);

  mfllFunctionIn();
  mfllTraceCall();
  /* trigger events */
  m_event->onEvent(EventType_AllocateRrzoBuffer, status, this,
                   MFLL_INT2VOID(index));

  if (m_bypass.bypassAllocRrzoBuffer[index] || status.ignore) {
    mfllLogD3("%s: Bypass allocate rrzo(%d) buffers", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_AllocRrzoBuffer(void_index);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateRrzoBuffer, status, this,
                     MFLL_INT2VOID(index));
  mfllFunctionOut();
  m_bypass.bypassAllocRrzoBuffer[index] = 1;  // ignore the next round
  return err;
}

enum MfllErr MfllCore::doAllocQyuvBuffer(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocQYuvBuffer[index]);

  mfllFunctionIn();
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_AllocateQyuvBuffer, status, this,
                   MFLL_INT2VOID(index));

  if (m_bypass.bypassAllocQyuvBuffer[index] || status.ignore) {
    mfllLogD3("%s: Bypass allocate QYUV(%d) buffers", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_AllocQyuvBuffer(void_index);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateQyuvBuffer, status, this,
                     MFLL_INT2VOID(index));
  m_bypass.bypassAllocQyuvBuffer[index] = 1;  // ignore the next round
  syncAnnounceDone(&m_syncAllocYuvQ[index]);
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doAllocBfmeBuffer(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocBfmeBuffer[index]);

  mfllFunctionIn();
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_AllocateBfmeBuffer, status, this,
                   MFLL_INT2VOID(index));

  if (m_bypass.bypassAllocBfmeBuffer[index] || status.ignore) {
    mfllLogD3("%s: Bypass allocate BFME(%d) buffer", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_AllocBfmeBuffer(void_index);
    if (err == MfllErr_Ok)
      mfllLogD3("%s: BFME(%d) buffer is allocated", __FUNCTION__, index);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateBfmeBuffer, status, this,
                     MFLL_INT2VOID(index));
  m_bypass.bypassAllocBfmeBuffer[index] = 1;  // ignore the next round
  syncAnnounceDone(&m_syncAllocBfme[index]);
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doAllocDsBuffer(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocDsBuffer[index]);

  mfllFunctionIn();
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_AllocateDsBuffer, status, this,
                   MFLL_INT2VOID(index));

  if (m_bypass.bypassAllocDsBuffer[index] || status.ignore) {
    mfllLogD3("%s: Bypass allocate DS(%d) buffers", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_AllocDsBuffer(void_index);
    if (err == MfllErr_Ok)
      mfllLogD3("%s: DS(%d) buffers is allocated", __FUNCTION__, index);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateDsBuffer, status, this,
                     MFLL_INT2VOID(index));
  m_bypass.bypassAllocDsBuffer[index] = 1;  // ignore the next round
  syncAnnounceDone(&m_syncAllocDs[index]);
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doAllocMsbldBuffer(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocMsbldBuffer[index]);

  mfllFunctionIn();
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_AllocateMsbldBuffer, status, this,
                   MFLL_INT2VOID(index));

  if (m_bypass.bypassAllocMsbldBuffer[index] || status.ignore) {
    mfllLogD3("%s: Bypass allocate MSBLD(%d) buffers", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_AllocMsbldBuffer(void_index);
    if (err == MfllErr_Ok)
      mfllLogD3("%s: MSBLD(%d) buffers is allocated", __FUNCTION__, index);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateMsbldBuffer, status, this,
                     MFLL_INT2VOID(index));
  m_bypass.bypassAllocMsbldBuffer[index] = 1;  // ignore the next round
  syncAnnounceDone(&m_syncAllocMsbld[index]);
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doAllocYuvBase(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocYuvBase);

  mfllFunctionIn();
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_AllocateYuvBase, status, this);

  if (m_bypass.bypassAllocYuvBase || status.ignore) {
    mfllLogD3("%s: Bypass allocate YUV base buffer", __FUNCTION__);
    status.ignore = 1;
  } else {
    err = do_AllocYuvBase(__arg);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateYuvBase, status, this);
  m_bypass.bypassAllocYuvBase = 1;  // ignore the next round
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doAllocYuvGolden(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocYuvGolden);

  mfllFunctionIn();
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_AllocateYuvGolden, status, this);

  if (m_bypass.bypassAllocYuvGolden || status.ignore) {
    mfllLogD3("%s: Bypass allocate YUV golen buffer", __FUNCTION__);
    status.ignore = 1;
  } else {
    err = do_AllocYuvGolden(__arg);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateYuvGolden, status, this);
  m_bypass.bypassAllocYuvGolden = 1;
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doAllocYuvWorking(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocYuvWorking);

  mfllFunctionIn();
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_AllocateYuvWorking, status, this);

  if (m_bypass.bypassAllocYuvWorking || status.ignore) {
    mfllLogD3("%s: Bypass allocate YUV working(mixing) buffer", __FUNCTION__);
    status.ignore = 1;
  } else {
    err = do_AllocYuvWorking(__arg);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateYuvWorking, status, this);
  m_bypass.bypassAllocYuvWorking = 1;
  mfllFunctionOut();
  return err;
}

/**
 *  To allocate a YUV buffer (m_qwidth x m_qheight) for Motion Compensation
 * working
 */
enum MfllErr MfllCore::doAllocYuvMcWorking(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocYuvMcWorking);

  mfllFunctionIn();
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_AllocateYuvMcWorking, status, this);

  if (m_bypass.bypassAllocYuvMcWorking || status.ignore) {
    mfllLogD3("%s: Bypass allocate YUV MC working buffer", __FUNCTION__);
    status.ignore = 1;
  } else {
    err = do_AllocYuvMcWorking(__arg);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateYuvMcWorking, status, this);
  m_bypass.bypassAllocYuvMcWorking = 1;
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doAllocWeighting(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* index should be smaller than 2 or it's the critical condition */
  if (MFLL_UNLIKELY(index >= 2)) {
    mfllLogE("%s: index(%d) of weighting table is >= 2", __FUNCTION__,
             index);
    abort();
  }

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocWeighting[index]);

  mfllFunctionIn();
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_AllocateWeighting, status, this,
                   MFLL_INT2VOID(index));

  if (m_bypass.bypassAllocWeighting[index] || status.ignore) {
    mfllLogD3("%s: Bypass allocate weighting table(%d)", __FUNCTION__, index);
    status.ignore = 1;
  } else {
    err = do_AllocWeighting(void_index);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateWeighting, status, this,
                     MFLL_INT2VOID(index));
  m_bypass.bypassAllocWeighting[index] = 1;
  mfllFunctionOut();
  return err;
}

enum MfllErr MfllCore::doAllocMemcWorking(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  MfllEventStatus_t status;

  /* thread-safe operation lock */
  std::lock_guard<std::mutex> lk(m_opLockDoAllocMemcWorking[index]);

  mfllFunctionIn();
  mfllTraceCall();

  /* trigger events */
  m_event->onEvent(EventType_AllocateMemc, status, this, MFLL_INT2VOID(index));

  if (m_bypass.bypassAllocMemc[index] || status.ignore) {
    mfllLogD3("%s: Bypass allocate MEMC working buffer(%d)", __FUNCTION__,
              index);
    status.ignore = 1;
  } else {
    err = do_AllocMemcWorking(void_index);
  }

lbExit:
  status.err = err;
  m_event->doneEvent(EventType_AllocateMemc, status, this,
                     MFLL_INT2VOID(index));
  m_bypass.bypassAllocMemc[index] = 1;
  mfllFunctionOut();
  return err;
}

void MfllCore::tellsFutureAllocateMemory() {
  std::lock_guard<std::mutex> __l(m_futureMemory.mx);

  if (m_futureMemory.fu.valid())  // has told.
    return;

  m_futureMemory.fu = std::async(std::launch::async, [this]() -> void {
    MFLL_THREAD_NAME("thread_allocate");

    mfllLogD("future allocate memory +");

    int captureNum = static_cast<int>(getCaptureFrameNum());
    int blendNum = static_cast<int>(getBlendFrameNum());
    bool bIsMultiFrame = (blendNum - 1) <= 0 ? false : true;

    for (int i = 0; i < captureNum; i++) {
      /* bypass non-used buffers */
      if (i >= blendNum) {
        m_bypass.bypassAllocQyuvBuffer[i] = 1;
        m_bypass.bypassAllocBfmeBuffer[i] = 1;
        m_bypass.bypassAllocDsBuffer[i] = 1;
      }
      if (i + 1 >= blendNum) {
        m_bypass.bypassAllocMsbldBuffer[i] = 1;
      }

      doAllocRawBuffer(MFLL_INT2VOID(i));
      doAllocRrzoBuffer(MFLL_INT2VOID(i));
      doAllocQyuvBuffer(MFLL_INT2VOID(i));
      doAllocBfmeBuffer(MFLL_INT2VOID(i));

      // memc init at 1st frame input
      if (i == 0 && bIsMultiFrame) {
        for (int j = 0; j < static_cast<int>(getMemcInstanceNum()); j++) {
          doAllocMemcWorking(MFLL_INT2VOID(j));
        }
      }

      doAllocDsBuffer(MFLL_INT2VOID(i));

      // blending start at 2nd frame input
      if (i > 0) {
        doAllocMsbldBuffer(MFLL_INT2VOID(i - 1));
        if (i == 1 && bIsMultiFrame) {
          doAllocYuvWorking(NULL);
          doAllocWeighting(MFLL_INT2VOID(0));
          doAllocWeighting(MFLL_INT2VOID(1));
        }
      }
    }

    mfllLogD("future allocate memory -");
  });
}

void MfllCore::tellsFutureAllocateMemoryLite() {
  std::lock_guard<std::mutex> __l(m_futureMemory.mx);

  if (m_futureMemory.fu.valid())  // has told.
    return;

  m_futureMemory.fu = std::async(std::launch::async, [this]() -> void {
    MFLL_THREAD_NAME("thread_allocate");

    mfllLogD("future allocate memory lite +");

    int captureNum = static_cast<int>(getCaptureFrameNum());
    int blendNum = static_cast<int>(getBlendFrameNum());
    bool bIsMultiFrame = (blendNum - 1) <= 0 ? false : true;

    /* allocate raw buffers frames */
    for (int i = 0; i < captureNum; i++)
      doAllocRawBuffer(MFLL_INT2VOID(i));

    /* allocate raw buffers frames */
    for (int i = 0; i < captureNum; i++)
      doAllocRrzoBuffer(MFLL_INT2VOID(i));

    /* allocate QYUV buffers */
    for (int i = 0; i < blendNum; i++) {
      doAllocQyuvBuffer(MFLL_INT2VOID(i));
      doAllocBfmeBuffer(MFLL_INT2VOID(i));
    }
    for (int i = blendNum; i < captureNum; i++) {
      m_bypass.bypassAllocQyuvBuffer[i] = 1;
      doAllocQyuvBuffer(MFLL_INT2VOID(i));
      m_bypass.bypassAllocBfmeBuffer[i] = 1;
      doAllocBfmeBuffer(MFLL_INT2VOID(i));
    }

    if (bIsMultiFrame) {
      /* YUV working buffer for blending stage */
      doAllocYuvWorking(NULL);
    }

    mfllLogD("future allocate memory lite -");
  });
}

void MfllCore::tellsFuturePhase1() {
  std::lock_guard<std::mutex> __l(m_futurePhase1.mx);

  if (m_futurePhase1.fu.valid())
    return;

  m_futurePhase1.fu = std::async(std::launch::async, [this]() -> void {
    MFLL_THREAD_NAME("thread_phase1");

    mfllLogD("future phase1 +");

    doCapture(NULL);
    doBss(getBlendFrameNum());
    int times = static_cast<int>(getCaptureFrameNum());
    for (int i = 0; i < times; i++) {
      doEncodeQYuv(MFLL_INT2VOID(i));
      doEncodeBfme(MFLL_INT2VOID(i));
    }

    if (m_bAsSingleFrame) {
      // for re-init image buffer size in single frame scenario.
      mfllLogD("wait until golden memory is allocated...");
      m_futureMemory.wait();
    }

    mfllLogD("future phase1 -");
  });
}

void MfllCore::tellsFuturePhase2() {
  std::lock_guard<std::mutex> __l(m_futurePhase2.mx);

  if (m_futurePhase2.fu.valid())
    return;

  m_futurePhase2.fu = std::async(std::launch::async, [this]() -> void {
    MFLL_THREAD_NAME("thread_phase2");

    mfllLogD("future phase2 +");

    int times = static_cast<int>(getBlendFrameNum() - 1);

    for (int i = 0; i < times; i++)
      doMsBlending(MFLL_INT2VOID(i));

    MfllOperationSync::getInstance()->removeJob(MfllOperationSync::JOB_MSBLD);

    {
      mfllLogD("%s: updae jpeg exifinfo.", __FUNCTION__);
      /* update debug info */
      m_dbgInfoCore.frameBlend = m_blendedCount;
      /* no matter how, saves debug info */
      m_spExifInfo->updateInfo(m_dbgInfoCore);
    }
    { // trigger output done events
      MfllEventStatus s;
      m_event->onEvent(
        EventType_OutputDone, s, reinterpret_cast<void*>(this));
      m_event->doneEvent(
        EventType_OutputDone, s, reinterpret_cast<void*>(this));
    }

    doMixing(reinterpret_cast<intptr_t>(nullptr));

    mfllLogD("future phase2 -");
  });
}

void MfllCore::tellsFuturePhase2_Ds() {
  std::lock_guard<std::mutex> __l(m_futurePhase2_Ds.mx);

  if (m_futurePhase2_Ds.fu.valid())
    return;

  m_futurePhase2_Ds.fu = std::async(std::launch::async, [this]() -> void {
    MFLL_THREAD_NAME("thread_phase2_s");

    mfllLogD("future phase2 seq +");

    int times = static_cast<int>(getBlendFrameNum() - 1);

    // do DS(0) first for MSBLD(0)'s Base input
    doEncodeDs(MFLL_INT2VOID(0));
    doEncodeVb(MFLL_INT2VOID(0));

    for (int i = 0; i < times; i++) {
      // do DS(i+1) for MSBLD(i)'s Ref input
      doEncodeDs(MFLL_INT2VOID(i + 1));

      // do VB(i+1) for MSBLD(i)'s VB input
      doEncodeVb(MFLL_INT2VOID(i + 1));

      // do MSBLD(i) for next MSBLD(i+1)'s Base input
      doMsBlending(MFLL_INT2VOID(i));
    }

    MfllOperationSync::getInstance()->removeJob(MfllOperationSync::JOB_DS);
    MfllOperationSync::getInstance()->removeJob(MfllOperationSync::JOB_VB);
    MfllOperationSync::getInstance()->removeJob(MfllOperationSync::JOB_MSBLD);

    doMixing(reinterpret_cast<intptr_t>(nullptr));

    mfllLogD("future phase2 seq -");
  });
}

void MfllCore::tellsFutureMemc() {
  std::lock_guard<std::mutex> __l(m_futureMemc.mx);

  if (m_futureMemc.fu.valid())
    return;

  // create thread
  m_futureMemc.fu = std::async(std::launch::async, [this]() -> void {
    MFLL_THREAD_NAME("thread_memc");

    mfllLogD("future memc +");

    int times = static_cast<int>(getBlendFrameNum() - 1);
    int instanceNum = static_cast<int>(getMemcInstanceNum());
    int threadsNum = (times <= instanceNum ? times : instanceNum);

    mfllLogD3("times to blend(%d), MEMC instanceNum(%d), threadsNum(%d)", times,
              instanceNum, threadsNum);

    // describes a function to do MEMC
    auto funcProcessMemc = [this](int index) -> void {
      MFLL_THREAD_NAME("thread_me");

      mfllLogD("funcProcessMemc(%d) +", index);

      MfllErr err = MfllErr_Ok;

      /* set thread priority to algorithm threads */
      // {{{
      // Changes the current thread's priority, the algorithm threads will
      // inherits this value.
      int _priority = MfllProperty::readProperty(Property_AlgoThreadsPriority,
                                                 MFLL_ALGO_THREADS_PRIORITY);
      int _oripriority = 0;
      // We give higher thread priority at the first MEMC thread because we
      // want the first MEMC finished ASAP.
      int _result =
          setThreadPriority(_priority - (index == 0 ? 1 : 0), _oripriority);
      if (MFLL_UNLIKELY(_result != 0)) {
        mfllLogW("set algo threads priority failed(err=%d)", _result);
      } else {
        mfllLogD3("set algo threads priority to %d", _priority);
      }
      // }}}

      err = doMotionEstimation(MFLL_INT2VOID(index));

      if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
        mfllLogW("ME(%d) failed, ignore MC and blending(%d)", index, index);
        m_bypass.bypassMotionCompensation[index] = 1;
        m_bypass.bypassBlending[index] = 1;
      }

      if (MFLL_UNLIKELY(doMotionCompensation(MFLL_INT2VOID(index)) !=
                        MfllErr_Ok)) {
        mfllLogW("MC(%d) failed, ignore blending(%d)", index, index);
        m_bypass.bypassBlending[index] = 1;  // mark no need blending
      }

      // algorithm threads have been forked,
      // if priority set OK, reset it back to the original one
      if (MFLL_LIKELY(_result == 0)) {
        _result = setThreadPriority(_oripriority, _oripriority);
        if (MFLL_UNLIKELY(_result != 0)) {
          mfllLogE("set priority back failed, weird!");
        }
      }

      mfllLogD("funcProcessMemc(%d) -", index);
    };

    // create job queue for threads
    std::vector<std::deque<int> > jobQueue(threadsNum);

    // dispatch job to threads
    for (int i = 0; i < times; i++) {
      jobQueue[i % threadsNum].push_back(i);
    }

    // start threads
    std::deque<std::future<void> > futureTeller;
    for (int i = 0; i < threadsNum; i++) {
      auto __future = std::async(std::launch::async,
                                 [&jobQueue, funcProcessMemc, i]() -> void {
                                   for (auto index : jobQueue[i]) {
                                     funcProcessMemc(index);
                                   }
                                 });
      futureTeller.push_back(std::move(__future));
    }
  });
}

void MfllCore::tellsFutureDs() {
  std::lock_guard<std::mutex> __l(m_futureDs.mx);

  if (m_futureDs.fu.valid())
    return;

  m_futureDs.fu = std::async(std::launch::async, [this]() -> void {
    MFLL_THREAD_NAME("thread_ds");

    mfllLogD("future ds +");

    int times = static_cast<int>(getBlendFrameNum());

    for (int i = 0; i < times; i++)
      doEncodeDs(MFLL_INT2VOID(i));

    MfllOperationSync::getInstance()->removeJob(MfllOperationSync::JOB_DS);

    mfllLogD("future ds -");
  });
}

void MfllCore::tellsFutureVb() {
  std::lock_guard<std::mutex> __l(m_futureVb.mx);

  if (m_futureVb.fu.valid())
    return;

  m_futureVb.fu = std::async(std::launch::async, [this]() -> void {
    MFLL_THREAD_NAME("thread_vb");

    mfllLogD("future vb +");

    int times = static_cast<int>(getBlendFrameNum());

    for (int i = 0; i < times; i++)
      doEncodeVb(MFLL_INT2VOID(i));

    MfllOperationSync::getInstance()->removeJob(MfllOperationSync::JOB_VB);

    mfllLogD("future vb -");
  });
}

void MfllCore::lockSyncObject(MfllSyncObj_t* pSyncObj) {
  pthread_mutex_lock(&pSyncObj->trigger);
  pthread_mutex_lock(&pSyncObj->done);
}

void MfllCore::unlockSyncObject(MfllSyncObj_t* pSyncObj) {
  pthread_mutex_unlock(&pSyncObj->trigger);
  pthread_mutex_unlock(&pSyncObj->done);
}

void MfllCore::syncWaitTrigger(MfllSyncObj_t* pSyncObj) {
  pthread_mutex_lock(&pSyncObj->trigger);
  pthread_mutex_unlock(&pSyncObj->trigger);
}

void MfllCore::syncAnnounceTrigger(MfllSyncObj_t* pSyncObj) {
  pthread_mutex_unlock(&pSyncObj->trigger);
}

void MfllCore::syncWaitDone(MfllSyncObj_t* pSyncObj) {
  pthread_mutex_lock(&pSyncObj->done);
  pthread_mutex_unlock(&pSyncObj->done);
}

void MfllCore::syncAnnounceDone(MfllSyncObj_t* pSyncObj) {
  pthread_mutex_unlock(&pSyncObj->done);
}
}  // namespace mfll
// include implementations
#include "MfllCoreImpl.hpp"
