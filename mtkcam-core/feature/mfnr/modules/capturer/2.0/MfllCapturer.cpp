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
 * MediaTek Inc. (C) 2015. All rights reserved.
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
#define LOG_TAG "MfllCore/Capturer"

#include <modules/capturer/2.0/MfllCapturer.h>
#include <MfllCore.h>
#include <mtkcam-core/feature/mfnr/IMfllMfb.h>
#include <mtkcam-core/feature/mfnr/MfllLog.h>

#include <memory>
#include <vector>

namespace mfll {

MfllCapturer::MfllCapturer(void)
    : m_frameNum(0),
      m_captureMode(static_cast<MfllMode>(0)),
      m_pCore(NULL),
      m_mutexRaw(PTHREAD_MUTEX_INITIALIZER),
      m_condRaw(PTHREAD_COND_INITIALIZER),
      m_mutexRrzo(PTHREAD_MUTEX_INITIALIZER),
      m_condRrzo(PTHREAD_COND_INITIALIZER),
      m_mutexGmv(PTHREAD_MUTEX_INITIALIZER),
      m_condGmv(PTHREAD_COND_INITIALIZER),
      m_mutexLcso(PTHREAD_MUTEX_INITIALIZER) {}

MfllCapturer::~MfllCapturer(void) {
  mfllLogD3("Delete MfllCapturer");
}

// capture RAW only
enum MfllErr MfllCapturer::captureFrames(
    unsigned int captureFrameNum,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& raws,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& rrzos,
    std::vector<MfllMotionVector_t*>& gmvs,
    std::vector<int>& status) {
  std::vector<std::shared_ptr<IMfllImageBuffer>*> ____NULL;
  return __captureFrames(captureFrameNum,
                         raws,      // raw
                         rrzos,     // rrzo
                         ____NULL,  // yuv
                         ____NULL,  // qyuv
                         gmvs,      // gmv
                         status);
}

// capture RAW and YUV
enum MfllErr MfllCapturer::captureFrames(
    unsigned int captureFrameNum,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& raws,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& rrzos,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& qyuvs,
    std::vector<MfllMotionVector_t*>& gmvs,
    std::vector<int>& status) {
  std::vector<std::shared_ptr<IMfllImageBuffer>*> ____NULL;
  return __captureFrames(captureFrameNum,
                         raws,      // raw
                         rrzos,     // rrzo
                         ____NULL,  // yuv
                         qyuvs,     // qyuv
                         gmvs,
                         status);  // gmv
}

enum MfllErr MfllCapturer::captureFrames(
    unsigned int captureFrameNum,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& raws,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& rrzos,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& yuvs,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& qyuvs,
    std::vector<MfllMotionVector_t*>& gmvs,
    std::vector<int>& status) {
  return __captureFrames(captureFrameNum, raws, rrzos, yuvs, qyuvs, gmvs,
                         status);
}

enum MfllErr MfllCapturer::__captureFrames(
    unsigned int captureFrameNum,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& raws,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& rrzos,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& yuvs,
    std::vector<std::shared_ptr<IMfllImageBuffer>*>& qyuvs,
    std::vector<MfllMotionVector_t*>& gmvs,
    std::vector<int>& status) {
  return MfllErr_NotSupported;
}

unsigned int MfllCapturer::getCapturedFrameNum(void) {
  return m_frameNum;
}

void MfllCapturer::setMfllCore(IMfllCore* c) {
  m_pCore = c;
}

void MfllCapturer::setShotMode(const enum MfllMode& mode) {
  m_captureMode = mode;
}

enum MfllErr MfllCapturer::registerEventDispatcher(
    const std::shared_ptr<IMfllEvents>& e) {
  m_spEventDispatcher = e;
  return MfllErr_Ok;
}

enum MfllErr MfllCapturer::queueSourceImage(
    std::shared_ptr<IMfllImageBuffer>& img) {
  enum MfllErr err = MfllErr_Ok;
  pthread_mutex_t* mx = &m_mutexRaw;
  pthread_cond_t* cond = &m_condRaw;

  pthread_mutex_lock(mx);
  {
    m_vRaws.push_back(img);
    pthread_cond_signal(cond);
    mfllLogD3("imgo is available");
  }
  pthread_mutex_unlock(mx);
  return err;
}

enum MfllErr MfllCapturer::queueSourceMonoImage(
    std::shared_ptr<IMfllImageBuffer>& /* img */) {
  return MfllErr_NotImplemented;
}

std::shared_ptr<IMfllImageBuffer> MfllCapturer::dequeFullSizeRaw(void) {
  std::shared_ptr<IMfllImageBuffer> img;
  pthread_mutex_t* mx = &m_mutexRaw;
  pthread_cond_t* cond = &m_condRaw;

  pthread_mutex_lock(mx);  // wait if necessary
  {
    /* check buffer is available or not */
    if (m_vRaws.size() <= 0) {
      mfllLogD3("imgo is not available, wait until signal");
      pthread_cond_wait(cond, mx);
      mfllLogD3("imgo is available, got signal");
    }
    img = m_vRaws[0];
    m_vRaws.erase(m_vRaws.begin());
  }
  pthread_mutex_unlock(mx);
  return img;
}

enum MfllErr MfllCapturer::queueGmv(const MfllMotionVector_t& mv) {
  enum MfllErr err = MfllErr_Ok;
  pthread_mutex_t* mx = &m_mutexGmv;
  pthread_cond_t* cond = &m_condGmv;

  pthread_mutex_lock(mx);
  {
    m_vGmvs.push_back(mv);
    pthread_cond_signal(cond);
  }
  pthread_mutex_unlock(mx);
  return err;
}

enum MfllErr MfllCapturer::queueSourceLcsoImage(
    std::shared_ptr<IMfllImageBuffer>& img) {
  enum MfllErr err = MfllErr_Ok;
  pthread_mutex_t* mx = &m_mutexLcso;

  pthread_mutex_lock(mx);
  { m_vLcso.push_back(img); }
  pthread_mutex_unlock(mx);
  return err;
}

enum MfllErr MfllCapturer::queueSourceRrzoImage(
    std::shared_ptr<IMfllImageBuffer>& img) {
  enum MfllErr err = MfllErr_Ok;
  pthread_mutex_t* mx = &m_mutexRrzo;
  pthread_cond_t* cond = &m_condRrzo;

  pthread_mutex_lock(mx);
  {
    m_vRrzo.push_back(img);
    pthread_cond_signal(cond);
    mfllLogD3("rrzo is available");
  }
  pthread_mutex_unlock(mx);
  return err;
}

MfllMotionVector_t MfllCapturer::dequeGmv(void) {
  MfllMotionVector_t mv;
  pthread_mutex_t* mx = &m_mutexGmv;
  pthread_cond_t* cond = &m_condGmv;

  pthread_mutex_lock(mx);
  {
    if (m_vGmvs.size() <= 0) {
      pthread_cond_wait(cond, mx);
    }

    mv = m_vGmvs[0];
    m_vGmvs.erase(m_vGmvs.begin());
  }
  pthread_mutex_unlock(mx);
  return mv;
}

std::shared_ptr<IMfllImageBuffer> MfllCapturer::dequeLcsoRaw(void) {
  std::shared_ptr<IMfllImageBuffer> img;
  pthread_mutex_t* mx = &m_mutexLcso;

  pthread_mutex_lock(mx);
  {
    if (m_vLcso.size() <= 0) {
      // do nothing
    } else {
      img = m_vLcso[0];
      m_vLcso.erase(m_vLcso.begin());
    }
  }
  pthread_mutex_unlock(mx);
  return img;
}

std::shared_ptr<IMfllImageBuffer> MfllCapturer::dequeRrzoRaw(void) {
  std::shared_ptr<IMfllImageBuffer> img;
  pthread_mutex_t* mx = &m_mutexRrzo;
  pthread_cond_t* cond = &m_condRrzo;

  pthread_mutex_lock(mx);
  {
    /* check rrzo is available or not */
    if (m_vRrzo.size() <= 0) {
      mfllLogD3("rrzo is not available, wait until signal");
      pthread_cond_wait(cond, mx);
      mfllLogD3("rrzo is available, got signal");
    }
    img = m_vRrzo[0];
    m_vRrzo.erase(m_vRrzo.begin());
  }
  pthread_mutex_unlock(mx);
  return img;
}

void MfllCapturer::dispatchOnEvent(const EventType& t,
                                   MfllEventStatus_t& s,
                                   void* p1,
                                   void* p2) {
  if (m_spEventDispatcher.get()) {
    m_spEventDispatcher->onEvent(t, s, reinterpret_cast<void*>(m_pCore), p1,
                                 p2);
  }
}

void MfllCapturer::dispatchDoneEvent(const EventType& t,
                                     MfllEventStatus_t& s,
                                     void* p1,
                                     void* p2) {
  if (m_spEventDispatcher.get()) {
    m_spEventDispatcher->doneEvent(t, s, reinterpret_cast<void*>(m_pCore), p1,
                                   p2);
  }
}
}  // namespace mfll
