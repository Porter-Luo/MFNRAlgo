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
#define LOG_TAG "MFNRBufferManager_v7_2"

#include <MFNRBufferManager/MFNRBufferManager_v7_2.h>

#include <mtkcam-interfaces/utils/std/Time.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <stdlib.h>

#include <memory>
#include <vector>
#include <string>

using NSCam::MSize;
using NSCam::plugin::MFNRBufferManager_v7_2;
using NSCam::plugin::mfllBufPtr;
using NSCam::plugin::imgBufPtr;

#ifndef MFLL_LOG_KEYWORD
  #define MFLL_LOG_KEYWORD "{Mfll}"  // Original name!
#endif

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_MFNR);

#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD3(...)       \
  do {                      \
    if (m_dbgLevel >= 3)     \
      MY_LOGD(__VA_ARGS__); \
  } while (0)

#define __DEBUG  // enable debug

#ifdef __DEBUG
#include <mtkcam-interfaces/utils/std/Trace.h>
#define FUNCTION_TRACE() CAM_ULOGM_FUNCLIFE()
#define FUNCTION_TRACE_NAME(name) CAM_ULOGM_TAGLIFE(name)
#define FUNCTION_TRACE_BEGIN(name) CAM_ULOGM_TAG_BEGIN(name)
#define FUNCTION_TRACE_END() CAM_ULOGM_TAG_END()
#define FUNCTION_TRACE_ASYNC_BEGIN(name, cookie) \
  CAM_TRACE_ASYNC_BEGIN(name, cookie)
#define FUNCTION_TRACE_ASYNC_END(name, cookie) CAM_TRACE_ASYNC_END(name, cookie)
#else
#define FUNCTION_TRACE()
#define FUNCTION_TRACE_NAME(name)
#define FUNCTION_TRACE_BEGIN(name)
#define FUNCTION_TRACE_END()
#define FUNCTION_TRACE_ASYNC_BEGIN(name, cookie)
#define FUNCTION_TRACE_ASYNC_END(name, cookie)
#endif

#ifdef __DEBUG
#define FUNCTION_SCOPE                                                       \
  auto __scope_logger__ = [](char const* f) -> std::shared_ptr<const char> { \
    CAM_ULOGMD("(%d)[%s] + ", ::gettid(), f);                                \
    return std::shared_ptr<const char>(                                      \
        f, [](char const* p) { CAM_ULOGMD("(%d)[%s] -", ::gettid(), p); });  \
  }(__FUNCTION__)
#else
#define FUNCTION_SCOPE
#endif

MFNRBufferManager_v7_2::MFNRBufferManager_v7_2() :
  m_fullImgSize(MSize(0, 0)),
  m_waitTime(0),
  m_isProcessing(false),
  m_isBufferCleared(true),
  m_abort(false) {
  FUNCTION_SCOPE;

  m_dbgLevel = mfll::MfllProperty::getDebugLevel();
  m_defaultWaitTime = NSCam::Utils::Properties::property_get_int32(
                        "vendor.mfll.release.time", 1000);

  m_thread = std::thread {
    [this]() { clear_loop(); }
  };
}

MFNRBufferManager_v7_2::~MFNRBufferManager_v7_2() {
  FUNCTION_SCOPE;
  {
    MY_LOGD("destructor, trigger clearBuffer finish");
    m_abort = true;
    triggerClearBuffer();
    // wait clear buffer thread finish
    m_thread.join();
  }
}

void MFNRBufferManager_v7_2::process(MSize size) {
  if (m_fullImgSize != MSize(0, 0) && m_fullImgSize != size) {
    MY_LOGI("incommping img size(%d, %d) is changed from(%d, %d), clear buffer",
      size.w, size.h, m_fullImgSize.w, m_fullImgSize.h);
    m_isBufferCleared = false;
    triggerClearBuffer();  // clear buffer immediately since it's begin process
    wait_cleared();
  }
  m_fullImgSize = size;
  MY_LOGD("process full size(%d, %d)", m_fullImgSize.w, m_fullImgSize.h);
  {
    std::lock_guard<decltype(mProcessMx)> lk(mProcessMx);
    m_isProcessing = true;
  }
}

void MFNRBufferManager_v7_2::finish() {
  MY_LOGD("doMfnr is finish, clear buffer after %d ms", m_defaultWaitTime);
  {
    std::lock_guard<decltype(mProcessMx)> lk(mProcessMx);
    m_isProcessing = false;
  }
  triggerClearBuffer(m_defaultWaitTime);
}

mfllBufPtr MFNRBufferManager_v7_2::getMfllBuffer(
                                            MfllBufferParam param,
                                            MfllBufferType buftype,
                                            unsigned int index,
                                            unsigned int scale) {
  std::lock_guard<decltype(mBufferMx)> lk(mBufferMx);
  std::shared_ptr<IMfllImageBuffer> pImg = nullptr;
  if (!getMfllBuffer(pImg, param, buftype, index, scale)) {
    MY_LOGE("getMfllBuffer failed!!");
  }
  return pImg;
}

imgBufPtr MFNRBufferManager_v7_2::getImgBuffer(
                                            MfllBufferParam param,
                                            MfllBufferType buftype,
                                            unsigned int index,
                                            unsigned int scale) {
  std::lock_guard<decltype(mBufferMx)> lk(mBufferMx);
  std::shared_ptr<mcam::IImageBuffer> pImg = nullptr;
  if (!getImgBuffer(pImg, param, buftype, index, scale)) {
    MY_LOGE("getImgBuffer failed!!");
  }
  return pImg;
}

void MFNRBufferManager_v7_2::triggerClearBuffer(int time) {
  FUNCTION_SCOPE;
  {
    std::lock_guard<decltype(mProcessMx)> lk(mProcessMx);
    m_waitTime = time;
    // use another thread to clear buffer, avoid block current thread
    m_conVar.notify_one();
  }
}

bool MFNRBufferManager_v7_2::getMfllBuffer(
                                mfllBufPtr& pImg,
                                MfllBufferParam param,
                                MfllBufferType buftype,
                                unsigned int index,
                                unsigned int scale) {
  pImg = getMemberBuffer(buftype, index, scale);
  std::string name = getBufferName(buftype, index, scale);

  if (pImg == nullptr) {
    pImg = IMfllImageBuffer::createInstance(name.c_str());
    if (pImg == nullptr) {
      MY_LOGE("create %s IMfllImageBuffer instance failed", name.c_str());
      return false;
    }
    setMemberBuffer(buftype, pImg, index, scale);
  }

  if (!pImg->isInited()) {
    pImg->setImageFormat((mfll::ImageFormat)param.format);
    pImg->setResolution(param.width, param.height);
    pImg->setAligned(param.aligned_width, param.aligned_height);
    pImg->setImageColorSpace(param.colorSpace);
    int err = pImg->initBuffer();
    if (err != mfll::MfllErr_Ok) {
      MY_LOGE("init %s buffer failed", name.c_str());
      pImg = nullptr;
      return false;
    } else {
      MY_LOGD("init buffer %s, VA:", name.c_str(), (void*)pImg->getVa());
    }
  } else {
    MY_LOGD("re-use buffer %s, VA:", name.c_str(), (void*)pImg->getVa());
  }
  return true;
}

bool MFNRBufferManager_v7_2::getImgBuffer(
                                imgBufPtr& pImg,
                                MfllBufferParam param,
                                MfllBufferType buftype,
                                unsigned int index,
                                unsigned int scale) {
  pImg = getMemberImgBuffer(buftype, index, scale);
  std::string name = getBufferName(buftype, index, scale);

  if (pImg == nullptr) {
    mcam::IImageBufferAllocator::ImgParam
        imgParam(param.format, MSize(param.width, param.height), 0);
    pImg = mcam::IImageBufferAllocator::alloc(MFLL_LOG_KEYWORD,
                                              name.c_str(), imgParam);
    if (pImg == nullptr) {
      MY_LOGE("create %s IMfllImageBuffer instance failed", name.c_str());
      return false;
    }
    bool lockBuf = pImg->lockBuf(MFLL_LOG_KEYWORD,
                                 mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                                 mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                                 mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    if (!lockBuf) {
      MY_LOGE("lock %s IImageBuffer failed", name.c_str());
      return false;
    }
    MY_LOGD3("create buffer %s, VA:%p", name.c_str(), (void*)pImg->getBufVA(0));
    setMemberBuffer(buftype, pImg, index, scale);
  } else {
    MY_LOGD("re-use buffer %s, VA:%p", name.c_str(), (void*)pImg->getBufVA(0));
  }

  return true;
}

mfllBufPtr MFNRBufferManager_v7_2::getMemberBuffer(MfllBufferType buftype,
                                                   unsigned int index,
                                                   unsigned int scale) {
  switch (buftype) {
    case MfllBuf_BFME:
      return m_imgBfmeYuvs[index];
    case MfllBuf_MeWorking:
      return m_imgMeWorkingBuf[index];
    case MfllBuf_MeConfMap:
      return m_imgMeConfMap[index];
    case MfllBuf_MeMotionVec:
      return m_imgMeMotionVector[index];
    case MfllBuf_MeWarpMap:
      return m_imgMeWarpMap[index];
    case MfllBuf_DownScaled:
      return m_imgDsYuvs[index][scale];
    case MfllBuf_ValidBits:
      return m_ImgValidBits[index][scale];
    case MfllBuf_TnrSta:
      return m_ImgTnrSta[index][scale];
    case MfllBuf_WeightingMap:
      return m_imgWeightings[index][scale];
    case MfllBuf_MotionMap:
      return m_ImgTnrMotion[scale];
    case MfllBuf_DifferenceMap:
      return m_imgBlendDifference[index];
    case MfllBuf_Blended:
      return m_imgMsBlended[index][scale];
    default:
      MY_LOGE("mfll buffer type(%d) is NOT in default type!!", buftype);
      return nullptr;
  }
}

imgBufPtr MFNRBufferManager_v7_2::getMemberImgBuffer(MfllBufferType buftype,
                                                  unsigned int index,
                                                  unsigned int scale) {
  switch (buftype) {
    case MfllTuningBuf_Bfme:
      return m_tuningBufBFME[index];
    case MfllTuningBuf_Ds:
      return m_tuningBufDS[index];
    case MfllTuningBuf_Vb:
      return m_tuningBufVB[index];
    case MfllTuningBuf_Blend:
      return m_tuningBufMSBLD[index][scale];
    default:
      MY_LOGE("img buffer type(%d) is NOT in default type!!", buftype);
      return nullptr;
  }
}

std::string MFNRBufferManager_v7_2::getBufferName(MfllBufferType buftype,
                                                  unsigned int index,
                                                  unsigned int scale) {
  switch (buftype) {
    case MfllBuf_BFME:
      return BUFFER_NAME("bfme_", index);
    case MfllBuf_MeWorking:
      return BUFFER_NAME("me_working_", index);
    case MfllBuf_MeConfMap:
      return BUFFER_NAME("me_confmap_", index);
    case MfllBuf_MeMotionVec:
      return BUFFER_NAME("me_motionvec_", index);
    case MfllBuf_MeWarpMap:
      return BUFFER_NAME("me_warpmap_", index);
    case MfllBuf_DownScaled:
      return PYRAMID_NAME("down_scale_", index, scale);
    case MfllBuf_ValidBits:
      return PYRAMID_NAME("valid_bit_", index, scale);
    case MfllBuf_TnrSta:
      return PYRAMID_NAME("blend_TnrSta_", index, scale);
    case MfllBuf_WeightingMap:
      return PYRAMID_NAME("blend_weighting_", index, scale);
    case MfllBuf_MotionMap:
      return PYRAMID_NAME("blend_motion_", index, scale);
    case MfllBuf_DifferenceMap:
      return BUFFER_NAME("blend_diff_", index);
    case MfllBuf_Blended:
      return PYRAMID_NAME("blended_", index, scale);
    case MfllTuningBuf_Bfme:
      return BUFFER_NAME("bfme_tuning_", index);;
    case MfllTuningBuf_Ds:
      return BUFFER_NAME("ds_tuning_", index);;
    case MfllTuningBuf_Vb:
      return BUFFER_NAME("vb_tuning_", index);;
    case MfllTuningBuf_Blend:
      return PYRAMID_NAME("blend_tuning_", index, scale);;
    default:
      MY_LOGE("mfll buffer type(%d) is NOT in default type!!", buftype);
      return "error_buf_";
  }
}

void MFNRBufferManager_v7_2::setMemberBuffer(
                                MfllBufferType buftype,
                                mfllBufPtr& pImg,
                                unsigned int index,
                                unsigned int scale) {
  switch (buftype) {
    case MfllBuf_BFME:
      m_imgBfmeYuvs[index] = pImg;
      break;
    case MfllBuf_MeWorking:
      m_imgMeWorkingBuf[index] = pImg;
      break;
    case MfllBuf_MeConfMap:
      m_imgMeConfMap[index] = pImg;
      break;
    case MfllBuf_MeMotionVec:
      m_imgMeMotionVector[index] = pImg;
      break;
    case MfllBuf_MeWarpMap:
      m_imgMeWarpMap[index] = pImg;
      break;
    case MfllBuf_DownScaled:
      m_imgDsYuvs[index][scale] = pImg;
      break;
    case MfllBuf_ValidBits:
      m_ImgValidBits[index][scale] = pImg;
      break;
    case MfllBuf_TnrSta:
      m_ImgTnrSta[index][scale] = pImg;
      break;
    case MfllBuf_WeightingMap:
      m_imgWeightings[index][scale] = pImg;
      break;
    case MfllBuf_MotionMap:
      m_ImgTnrMotion[scale] = pImg;
      break;
    case MfllBuf_DifferenceMap:
      m_imgBlendDifference[index] = pImg;
      break;
    case MfllBuf_Blended:
      m_imgMsBlended[index][scale] = pImg;
      break;
    default:
      MY_LOGE("mfll buffer type(%d) is NOT in default type!!", buftype);
      break;
  }
}

void MFNRBufferManager_v7_2::setMemberBuffer(
                                MfllBufferType buftype,
                                imgBufPtr& pImg,
                                unsigned int index,
                                unsigned int scale) {
  switch (buftype) {
    case MfllTuningBuf_Bfme:
      m_tuningBufBFME[index] = pImg;
      break;
    case MfllTuningBuf_Ds:
      m_tuningBufDS[index] = pImg;
      break;
    case MfllTuningBuf_Vb:
      MY_LOGD("pImg(%p), VA:%p", pImg.get(), (void*)pImg->getBufVA(0));
      m_tuningBufVB[index] = pImg;
      MY_LOGD("m_tuningBufVB[index](%p), VA:%p",
        m_tuningBufVB[index].get(), (void*)m_tuningBufVB[index]->getBufVA(0));
      break;
    case MfllTuningBuf_Blend:
      m_tuningBufMSBLD[index][scale] = pImg;
      break;
    default:
      MY_LOGE("img buffer type(%d) is NOT in default type!!", buftype);
      break;
  }
}

void MFNRBufferManager_v7_2::clear_loop() {
  FUNCTION_SCOPE;

wait_trigger:
  {
    std::unique_lock<std::mutex> lk(mProcessMx);
    m_conVar.wait(lk);
    MY_LOGI("trigger clear count down:%d", m_waitTime);

start_countdown:
    auto status = m_conVar.wait_for(lk, std::chrono::milliseconds(m_waitTime));
    if (status == std::cv_status::timeout) {
      MY_LOGI("clear wait time:%d up", m_waitTime);

      if (m_isProcessing == false) {
        reset_buffer();
        m_isBufferCleared = true;
        m_conClear.notify_one();
      } else {
        MY_LOGI("MFNR shot is processing, skip clear buffer");
      }

      // only leave this thread when destuctor
      if (!m_abort)
        goto wait_trigger;
    } else {
      MY_LOGI("clear count down reset, re-count down:%d", m_waitTime);
      goto start_countdown;
    }
  }
}

void MFNRBufferManager_v7_2::reset_buffer() {
  FUNCTION_SCOPE;
  std::lock_guard<decltype(mBufferMx)> lk(mBufferMx);
  for (int i = 0; i < MFLL_MAX_FRAMES; ++i) {
    m_imgBfmeYuvs[i] = nullptr;
    m_imgMeWorkingBuf[i] = nullptr;
    m_imgMeConfMap[i] = nullptr;
    m_imgMeMotionVector[i] = nullptr;
    m_imgMeWarpMap[i] = nullptr;
    m_imgBlendDifference[i] = nullptr;
    if (m_tuningBufBFME[i])
      m_tuningBufBFME[i]->unlockBuf(MFLL_LOG_KEYWORD);
    m_tuningBufBFME[i] = nullptr;
    if (m_tuningBufDS[i])
      m_tuningBufDS[i]->unlockBuf(MFLL_LOG_KEYWORD);
    m_tuningBufDS[i] = nullptr;
    if (m_tuningBufDS[i + MFLL_MAX_FRAMES])
      m_tuningBufDS[i + MFLL_MAX_FRAMES]->unlockBuf(MFLL_LOG_KEYWORD);
    m_tuningBufDS[i + MFLL_MAX_FRAMES] = nullptr;
    if (m_tuningBufVB[i])
      m_tuningBufVB[i]->unlockBuf(MFLL_LOG_KEYWORD);
    m_tuningBufVB[i] = nullptr;
    if (m_tuningBufVB[i + MFLL_MAX_FRAMES])
    m_tuningBufVB[i + MFLL_MAX_FRAMES]->unlockBuf(MFLL_LOG_KEYWORD);
    m_tuningBufVB[i + MFLL_MAX_FRAMES] = nullptr;

    for (int j = 0; j < MFLL_MAX_PYRAMID_SIZE; ++j) {
      m_imgDsYuvs[i][j] = nullptr;
      m_ImgValidBits[i][j] = nullptr;
      if (m_tuningBufMSBLD[i][j])
        m_tuningBufMSBLD[i][j]->unlockBuf(MFLL_LOG_KEYWORD);
      m_tuningBufMSBLD[i][j] = nullptr;
    }
  }
  for (int i = 0; i < MFLL_MAX_PYRAMID_SIZE; ++i) {
    m_ImgTnrSta[0][i] = nullptr;
    m_ImgTnrSta[1][i] = nullptr;
    m_imgWeightings[0][i] = nullptr;
    m_imgWeightings[1][i] = nullptr;
    m_ImgTnrMotion[i] = nullptr;
    m_imgMsBlended[0][i] = nullptr;
    m_imgMsBlended[1][i] = nullptr;
    m_imgMsBlended[2][i] = nullptr;
  }
}

void MFNRBufferManager_v7_2::wait_cleared() {
  FUNCTION_SCOPE;
  {
    std::unique_lock<std::mutex> lk(mProcessMx);
    m_conClear.wait(lk, [this](){ return m_isBufferCleared; });
  }
}
