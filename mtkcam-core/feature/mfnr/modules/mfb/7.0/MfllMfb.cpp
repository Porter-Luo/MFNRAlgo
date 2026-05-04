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
#define LOG_TAG "MfllCore/Mfb"

#include <modules/mfb/7.0/MfllMfb.h>
#include <mtkcam-core/feature/mfnr/MfllLog.h>
#include <mtkcam-core/feature/mfnr/MfllProperty.h>
#include "MfllCore.h"
#include "MfllFeatureDump.h"
#include "MfllIspProfiles.h"
#include "MfllOperationSync.h"

// MTKCAM
#include <mtkcam-core/isphal/IspControlBasic.h>
#include <mtkcam-core/utils/SImager/IImageTransform.h>  // IImageTransform
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>     // MAKE_HalSensorList
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>

#include <mtkcam-interfaces/utils/TuningUtils/CommonRule.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>  // NSCam::Utils::Properties::property_get_int32
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>

// CUSTOM (common)
#include <custom/debug_exif/dbg_exif_param.h>
#if (MFLL_MF_TAG_VERSION > 0)
using __namespace_mf(MFLL_MF_TAG_VERSION)::DEBUG_MF_TAG_T;
#endif

// STL
#include <deque>
#include <fstream>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

/* platform dependent headers, which needs defines in MfllMfb.cpp */
#include "MfllMfb_algo.h"
#include "MfllMfb_platform.h"

// Enque frame timeout
#define MFLL_P2_ENQUE_TIMEOUT_MS 15000

#if (MTKCAM_HAVE_AEE_FEATURE == 1)
#include <mtkcam-interfaces/utils/std/Aee.h>
#define AEE_ASSERT_MFB(error_log)                                             \
  do {                                                                        \
    mfllLogE("%s: %s", __FUNCTION__, error_log);                              \
    NSCam::Utils::Aee::triggerAeeException("\nCRDISPATCH_KEY:" LOG_TAG, NULL, \
                                           error_log);                        \
    int err = raise(SIGKILL);                                                 \
    if (err != 0) {                                                           \
      mfllLogE("raise SIGKILL fail! err:%d(%s)", err, ::strerror(-err));      \
    }                                                                         \
  } while (0)
#else  // MTKCAM_HAVE_AEE_FEATURE != 1
#define AEE_ASSERT_MFB(error_log)                   \
  do {                                              \
    mfllLogE("%s: %s", __FUNCTION__, error_log);    \
    *(volatile uint32_t*)(0x00000000) = 0xdeadbeef; \
  } while (0)
#endif  // MTKCAM_HAVE_AEE_FEATURE

#define PRINT_BUFFER_INFO(buf, buffer_name)                                   \
  do {                                                                        \
    mfllLogD("%s: %s VA:%p, FD:%d, size(%d,%d), stride:%zu, format:%#x",      \
      __FUNCTION__, buffer_name, reinterpret_cast<void*>(buf->getBufVA(0)),   \
      buf->getPlaneFD(0), buf->getImgSize().w, buf->getImgSize().h,           \
      buf->getBufStridesInBytes(0), buf->getImgFormat());                     \
  } while (0)

#define PRINT_BUFFER_INFO_D3(buf, buffer_name)                                \
  do {                                                                        \
    mfllLogD3("%s: %s VA:%p, FD:%d, size(%d,%d), stride:%zu, format:%#x",     \
      __FUNCTION__, buffer_name, reinterpret_cast<void*>(buf->getBufVA(0)),   \
      buf->getPlaneFD(0), buf->getImgSize().w, buf->getImgSize().h,           \
      buf->getBufStridesInBytes(0), buf->getImgFormat());                     \
  } while (0)

#define PRINT_SCALE_BUFFER_INFO_D3(buf, buffer_name, scale)                   \
  do {                                                                        \
    mfllLogD3("%s: %s[%d] VA:%p, FD:%d, size(%d,%d), stride:%zu, format:%#x", \
      __FUNCTION__, buffer_name, scale,                                       \
      reinterpret_cast<void*>(buf->getBufVA(0)),                              \
      buf->getPlaneFD(0), buf->getImgSize().w, buf->getImgSize().h,           \
      buf->getBufStridesInBytes(0), buf->getImgFormat());                     \
  } while (0)

#define PRINT_IMGPARAM_INFO(pImgParams)                                       \
  do {                                                                        \
    mfllLogD3("%s: imgParams frameparam size:%zu", __FUNCTION__,              \
      pImgParams->mvFrameParams.size());                                      \
    for (size_t i = 0; i < pImgParams->mvFrameParams.size(); i++) {           \
      mfllLogD3("%s: frameparam[%zu] input port size:%zu"                     \
        ", output port size:%zu", __FUNCTION__, i,                            \
        pImgParams->mvFrameParams[i].mvIn.size(),                             \
        pImgParams->mvFrameParams[i].mvOut.size());                           \
    }                                                                         \
  } while (0)


#define BUFFER_USAGE                                                       \
  mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN | \
      mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE



using mcam::IImageBuffer;
using NSCam::AEInfo;
using NSCam::EImageFormat;
using NSCam::NSSImager::IImageTransform;

namespace mfll {

#ifndef MFLL_PYRAMID_SIZE
#error "MFLL_PYRAMID_SIZE is not defined."
#elif MFLL_PYRAMID_SIZE > MFLL_MAX_PYRAMID_SIZE
#error "MFLL_PYRAMID_SIZE is larger than MFLL_MAX_PYRAMID_SIZE."
#else
#define MFLL_MSF_STAGE_MAX (MFLL_PYRAMID_SIZE - 1)
#endif

#define MFLL_MSBLD_STAGE_MAX (MFLL_PYRAMID_SIZE - 1)

/* Make sure pass 2 is thread-safe, basically it's not ... (maybe) */
static std::mutex gMutexPass2Lock;

template <class T>
static inline MVOID __P2Cb(T rParams) {
  mfllLogI("mpfnCB [+]");
  std::atomic_thread_fence(std::memory_order_acquire);  // LoadLoad

  using mfll::MfllMfb_Imp::P2Cookie;
  P2Cookie* p = static_cast<P2Cookie*>(rParams->mpCookie);
  if (__builtin_expect(p == nullptr, false)) {
    mfllLogE("%s: P2Cookie is nullptr", __FUNCTION__);
    *(volatile uint32_t*)(0x00000000) = 0xDEADBEEF;
    mfllLogI("mpfnCB [-]");
    return;
  }

  mfllLogI("%s:mpCookie=%p", __FUNCTION__, rParams->mpCookie);

  // check if the P2Cookie is valid or not.
  if (__builtin_expect(!isValidCookie(*p), false)) {
    mfllLogE("%s: P2Cookie is invalid", __FUNCTION__);
    checkSumDump(*p);
    *(volatile uint32_t*)(0x00000000) = 0xDEADBEEF;
    return;
  }

  // P2Cookie is valid, but still may visible side-effect since we cannot
  // synchronize rParams.
  size_t triedCnt = 0;
  do {
    bool locked = p->__mtx.try_lock();
    if (locked == false) {   // lock failed
      if (triedCnt >= 10) {  // try until timeout
        mfllLogE(
            "%s: try to lock P2Cookie's mutex failed, "
            "ignore lock and notify condition_variable",
            __FUNCTION__);
      } else {
        mfllLogW(
            "%s: acquire lock failed, may have performance issue, "
            "try again (cnt=%zu)",
            __FUNCTION__, triedCnt);
        triedCnt++;
        // wait a while and try again (10ms).
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;  // continue loop
      }
    }
    p->__signaled.store(
        1, std::memory_order_seq_cst);  // avoid visible side-effect
    p->__cv.notify_all();
    // unlock mutex if necessary
    if (__builtin_expect(locked, true)) {
      p->__mtx.unlock();
    }
    break;  // break loop
  } while (true);

  mfllLogD3("P2 callback signaled");
  mfllLogI("mpfnCB [-]");
}

template <class T>
static inline MVOID __P2FailCb(T& rParams) {
  using mfll::MfllMfb_Imp::P2Cookie;
  P2Cookie* p = static_cast<P2Cookie*>(rParams->mpCookie);
  if (__builtin_expect(p == nullptr, false)) {
    mfllLogE("%s: P2Cookie is nullptr", __FUNCTION__);
    *(volatile uint32_t*)(0x00000000) = 0xDEADBEEF;
    return;
  }

  // TODO(MTK): dumpQParams
  // dumpQParams(rParams, true);
  AEE_ASSERT_MFB("FATAL: invalid QParams, P2 failed callback is triggered!");
}

//-----------------------------------------------------------------------------
/**
 *  M F L L    M F B
 */
std::shared_ptr<IMfllMfb> IMfllMfb::createInstance(void) {
  return std::make_shared<MfllMfb>();
}
//
//-----------------------------------------------------------------------------
//
MfllMfb::MfllMfb(void)
    : m_sensorId(0),
      m_shotMode((enum MfllMode)0),
      m_syncPrivateData(nullptr),
      m_syncPrivateDataSize(0),
      m_pCore(nullptr),
      m_pMixDebugBuffer(nullptr),
      m_encodeYuvCount(0),
      m_blendCount(0),
      m_bIsInited(false),
      m_bExifDumpped{0},
      m_pMainMetaApp(nullptr),
      m_pMainMetaHal(nullptr),
      m_pOutMetaApp(nullptr),
      m_pOutMetaHal(nullptr),
      m_pBPCI(nullptr),
      m_tuningBuf(),
      m_tuningBufMsf{},
      m_tuningBufMsfTbl{},
      m_tuningBufMsfP2{},
      m_tuningBufMss{},
      m_imgsysMetaSize(0),
      m_imgsysAIcolorStatSize(0),
      m_perstage_odt(0) {
  mfllAutoLogFunc();
  memset(&m_aiColorInfo, 0, sizeof(m_aiColorInfo));
  memset(&m_contentSmartInfo, 0, sizeof(m_contentSmartInfo));
  memset(&m_nrStrengthMapInfo, 0, sizeof(m_nrStrengthMapInfo));
  memset(&m_eeStrengthMapInfo, 0, sizeof(m_eeStrengthMapInfo));
}
//
//-----------------------------------------------------------------------------
//
MfllMfb::~MfllMfb(void) {
  mfllAutoLogFunc();

  if (m_pImgStream != nullptr) {
    m_pImgStream->uninit();
    m_pImgStream = nullptr;
  }

  if (m_pIspHal != nullptr) {
    m_pIspHal = nullptr;
  }
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::init(int sensorId) {
  enum MfllErr err = MfllErr_Ok;
  std::lock_guard<decltype(m_mutex)> _l(m_mutex);

  mfllAutoLogFunc();

  if (m_bIsInited) {  // do not init twice
    return err;
  }

  mfllLogD3("Init MfllMfb with sensor id --> %d", sensorId);
  m_sensorId = sensorId;

  // imgStream
  char userName[8];
  int n = snprintf(userName, sizeof(userName), "MFNRmfb%d", m_sensorId);
  if (n < 0)
    mfllLogE("snprintf result(%d) failed", n);
  m_pImgStream = IImgStream::createInstance(EIGHTCC(userName));

  if (m_pImgStream == nullptr) {
    mfllLogE("create ImgStream for sensorId %d failed", m_sensorId);
    return MfllErr_UnexpectedError;
  }
  NSCam::NSImgStream::ImgInitParam imgsys_param;
  imgsys_param.mMaxNumOfInflightRequests = 4;
  imgsys_param.mIsCapture = MTRUE;
  if (!m_pImgStream->init(imgsys_param)) {
    mfllLogE("init m_pImgStream failed");
    return MfllErr_UnexpectedError;
  }

  // ispHal
  m_pIspHal = IHalISPAdapter::createInstance(m_sensorId, CAPTURE_USER_ID);

  if (m_pIspHal == nullptr) {
    mfllLogE("create IspHal for sensorId %d failed", m_sensorId);
    return MfllErr_UnexpectedError;
  } else {
    mtk_isp_buf_info info;
    int width = 0, height = 0;
    m_pCore->getBlendFrameSize(width, height);
    mtk::isphal::size img_size;
    img_size.width = width;
    img_size.height = height;
    m_pIspHal->queryISPBufferInfo(&info, img_size);
    m_imgsysMetaSize = info.imgsys_capture_meta_size;
    m_imgsysAIcolorStatSize = info.imgsys_ai_color_stat_size;
    mfllLogD3("%s: imgSysMetaSize:(%zu), imgsysAIcolorStatSize(%zu)",
      __FUNCTION__, m_imgsysMetaSize, m_imgsysAIcolorStatSize);
  }

  m_pOdtUtils = IOdtUtils::getInstance(m_sensorId);
  if (m_pOdtUtils == nullptr) {
    mfllLogE("create ODT utils for sensorId %d failed", m_sensorId);
    return MfllErr_UnexpectedError;
  }

  m_bIsInited = true;

  m_perstage_odt = NSCam::Utils::Properties::property_get_int32(
      "vendor.mfll.perstage.odt", 0);

lbExit:
  return err;
}
//
//-----------------------------------------------------------------------------
//
void MfllMfb::setMfllCore(IMfllCore* c) {
  std::lock_guard<decltype(m_mutex)> _l(m_mutex);
  m_pCore = c;
}
//
//-----------------------------------------------------------------------------
//
void MfllMfb::setShotMode(const enum MfllMode& mode) {
  std::lock_guard<decltype(m_mutex)> _l(m_mutex);
  m_shotMode = mode;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::encodeMe(unsigned int index,
                               IMfllImageBuffer* input,
                               IMfllImageBuffer* output,
                               IMfllImageBuffer* tncso) {
  mfllAutoLogFunc();

  if (input == nullptr || output == nullptr) {
    mfllLogE("%s: input(%d) or output(%d) is nullptr", __FUNCTION__,
             input == nullptr, output == nullptr);
    return MfllErr_NullPointer;
  }

  return bfme(index,
              reinterpret_cast<mcam::IImageBuffer*>(input->getImageBuffer()),
              reinterpret_cast<mcam::IImageBuffer*>(output->getImageBuffer()),
              reinterpret_cast<mcam::IImageBuffer*>(tncso->getImageBuffer()));
}
//
//-----------------------------------------------------------------------------
//
inline static enum MfllErr bufferTrans(const vector<IMfllImageBuffer*>& input,
                                       vector<mcam::IImageBuffer*>* output,
                                       const char* name) {
  if (output == nullptr)
    return MfllErr_NullPointer;

  output->resize(input.size());
  for (size_t i = 0; i < input.size(); i++) {
    if (input[i] == NULL) {
      mfllLogE("%s: %s[%zu] is NULL", __FUNCTION__, name, i);
      return MfllErr_NullPointer;
    }
    output->at(i) =
        reinterpret_cast<mcam::IImageBuffer*>(input[i]->getImageBuffer());
  }
  return MfllErr_Ok;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::encodeDownScaling(unsigned int index,
                                        vector<IMfllImageBuffer*>& pyramid,
                                        IMfllImageBuffer* mc,
                                        IMfllImageBuffer* warping,
                                        IMfllImageBuffer* vb1) {
  mfllAutoLogFunc();

  vector<mcam::IImageBuffer*> vecPyramid;

  if (pyramid.empty()) {
    mfllLogE("%s: pyramid is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    vecPyramid.resize(pyramid.size());
    for (size_t i = 0; i < pyramid.size(); i++) {
      if (pyramid[i] == NULL) {
        mfllLogE("%s: pyramid[%zu] is NULL", __FUNCTION__, i);
        return MfllErr_NullPointer;
      }
      vecPyramid[i] =
          reinterpret_cast<mcam::IImageBuffer*>(pyramid[i]->getImageBuffer());
    }
  }

  if ((mc == nullptr || warping == nullptr || vb1 == nullptr) && index > 0) {
    mfllLogE("%s: mc(%d) warping(%d) vb1(%d) is NULL", __FUNCTION__,
             mc == nullptr, warping == nullptr, vb1 == nullptr);
    return MfllErr_NullPointer;
  }

  if (index == 0) {
    enum MfllErr err = ds_first(index, vecPyramid);
    if (err != MfllErr_Ok) {
      mfllLogE("%s:ds_first return error, skip second round", __FUNCTION__);
      return err;
    }

    return ds_second(index, vecPyramid);
  } else {
    enum MfllErr err = mcds_first(
        index, vecPyramid,
        reinterpret_cast<mcam::IImageBuffer*>(mc->getImageBuffer()),
        reinterpret_cast<mcam::IImageBuffer*>(warping->getImageBuffer()),
        reinterpret_cast<mcam::IImageBuffer*>(vb1->getImageBuffer()));

    if (err != MfllErr_Ok) {
      mfllLogE("%s:mcds_first return error, skip second round", __FUNCTION__);
      return err;
    }

    return mcds_second(
        index, vecPyramid,
        reinterpret_cast<mcam::IImageBuffer*>(mc->getImageBuffer()),
        reinterpret_cast<mcam::IImageBuffer*>(warping->getImageBuffer()),
        reinterpret_cast<mcam::IImageBuffer*>(vb1->getImageBuffer()));
  }
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::encodeDownScalingValidBit(unsigned int index,
                                                vector<IMfllImageBuffer*>& vb) {
  mfllAutoLogFunc();

  vector<mcam::IImageBuffer*> vecVb;

  if (vb.empty()) {
    mfllLogE("%s: vb is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    vecVb.resize(vb.size());
    for (size_t i = 0; i < vb.size(); i++) {
      if (vb[i] == NULL) {
        mfllLogE("%s: vb[%zu] is NULL", __FUNCTION__, i);
        return MfllErr_NullPointer;
      }
      vecVb[i] = reinterpret_cast<mcam::IImageBuffer*>(vb[i]->getImageBuffer());
    }
  }

  enum MfllErr err = mcds_vb_first(index, vecVb);

  if (err != MfllErr_Ok) {
    mfllLogE("%s:mcds_vb_first return error, skip second round", __FUNCTION__);
    return err;
  }

  return mcds_vb_second(index, vecVb);
}

//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::encodeMultiScaleBlend(
    unsigned int index,
    vector<IMfllImageBuffer*>& base,
    vector<IMfllImageBuffer*>& ref,
    vector<IMfllImageBuffer*>& out,
    vector<IMfllImageBuffer*>& wt_in,
    vector<IMfllImageBuffer*>& wt_out,
    vector<IMfllImageBuffer*>& vb,
    vector<IMfllImageBuffer*>& tnr_in,
    vector<IMfllImageBuffer*>& tnr_out,
    vector<IMfllImageBuffer*>& motion,
    IMfllImageBuffer* difference,
    IMfllImageBuffer* conf,
    IMfllImageBuffer* tncso,
    IMfllImageBuffer* thumbnail,
    const MRect& output_crop,
    const uint32_t output_transform,
    const MRect& thumbnail_crop,
    const uint32_t thumbnail_transform,
    IMfllImageBuffer* output2,
    const MRect& output2_crop,
    const uint32_t output2_transform) {
  mfllAutoLogFunc();

  vector<mcam::IImageBuffer*> vecBase;
  vector<mcam::IImageBuffer*> vecRef;
  vector<mcam::IImageBuffer*> vecOut;
  vector<mcam::IImageBuffer*> vecWt_in;
  vector<mcam::IImageBuffer*> vecWt_out;
  vector<mcam::IImageBuffer*> vecVb;
  vector<mcam::IImageBuffer*> vecTnr_in;
  vector<mcam::IImageBuffer*> vecTnr_out;
  vector<mcam::IImageBuffer*> vecMotion;

  enum MfllErr err = MfllErr_Ok;

  if (base.empty()) {
    mfllLogE("%s: base is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(base, &vecBase, "base");
    if (err != MfllErr_Ok)
      return err;
  }

  if (ref.empty()) {
    mfllLogE("%s: ref is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(ref, &vecRef, "ref");
    if (err != MfllErr_Ok)
      return err;
  }

  if (out.empty()) {
    mfllLogE("%s: out is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(out, &vecOut, "out");
    if (err != MfllErr_Ok)
      return err;
  }

  if (wt_in.empty()) {
    mfllLogE("%s: wt_in is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(wt_in, &vecWt_in, "wt_in");
    if (err != MfllErr_Ok)
      return err;
  }

  if (wt_out.empty()) {
    mfllLogE("%s: wt_out is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(wt_out, &vecWt_out, "wt_out");
    if (err != MfllErr_Ok)
      return err;
  }

  if (vb.empty()) {
    mfllLogE("%s: vb is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(vb, &vecVb, "vb");
    if (err != MfllErr_Ok)
      return err;
  }

  if (tnr_in.empty()) {
    mfllLogE("%s: tnr_in is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(tnr_in, &vecTnr_in, "tnr_in");
    if (err != MfllErr_Ok)
      return err;
  }

  if (tnr_out.empty()) {
    mfllLogE("%s: tnr_out is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(tnr_out, &vecTnr_out, "tnr_out");
    if (err != MfllErr_Ok)
      return err;
  }

  if (motion.empty()) {
    mfllLogE("%s: motion is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(motion, &vecMotion, "motion");
    if (err != MfllErr_Ok)
      return err;
  }

  if (difference == NULL) {
    mfllLogE("%s: image difference is NULL", __FUNCTION__);
    return MfllErr_NullPointer;
  }

  if (conf == NULL) {
    mfllLogE("%s: confidence map is NULL", __FUNCTION__);
    return MfllErr_NullPointer;
  }

  if (tncso == NULL) {
    mfllLogW("%s: tncso is NULL", __FUNCTION__);
    // return MfllErr_NullPointer;
  }

  if (thumbnail == NULL) {
    mfllLogW("%s: thumbnail is NULL", __FUNCTION__);
    // return MfllErr_NullPointer;
  }

  if (output_crop.s.w <= 0 || output_crop.s.h <= 0) {
    mfllLogW("%s: cropping window is (%d, %d)) (invalid)", __FUNCTION__,
             output_crop.s.w, output_crop.s.h);
    // return MfllErr_BadArgument;
  }

  if (thumbnail && (thumbnail_crop.s.w <= 0 || thumbnail_crop.s.h <= 0)) {
    mfllLogW("%s: thumbnail crop window is (%d, %d) (invalid)", __FUNCTION__,
             thumbnail_crop.s.w, thumbnail_crop.s.h);
    // return MfllErr_BadArgument;
  }

  if (m_blendCount + 2 >= m_pCore->getFrameCapturedNum()) {
    return after(
        index, vecBase, vecRef, vecOut, vecWt_in, vecWt_out, vecVb, vecTnr_in,
        vecTnr_out, vecMotion,
        reinterpret_cast<mcam::IImageBuffer*>(difference->getImageBuffer()),
        reinterpret_cast<mcam::IImageBuffer*>(conf->getImageBuffer()),
        tncso ? reinterpret_cast<mcam::IImageBuffer*>(tncso->getImageBuffer())
              : NULL,
        thumbnail
            ? reinterpret_cast<mcam::IImageBuffer*>(thumbnail->getImageBuffer())
            : NULL,
        output2
            ? reinterpret_cast<mcam::IImageBuffer*>(output2->getImageBuffer())
            : NULL,
        output_crop, output_transform, thumbnail_crop, thumbnail_transform,
        output2_crop, output2_transform);
  }

  return msbld(
      index, vecBase, vecRef, vecOut, vecWt_in, vecWt_out, vecVb, vecTnr_in,
      vecTnr_out, vecMotion,
      reinterpret_cast<mcam::IImageBuffer*>(difference->getImageBuffer()),
      reinterpret_cast<mcam::IImageBuffer*>(conf->getImageBuffer()));
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::encodeMultiScaleBlend_AIColor(
    unsigned int index,
    vector<IMfllImageBuffer*>& base,
    vector<IMfllImageBuffer*>& ref,
    vector<IMfllImageBuffer*>& out,
    vector<IMfllImageBuffer*>& wt_in,
    vector<IMfllImageBuffer*>& wt_out,
    vector<IMfllImageBuffer*>& vb,
    vector<IMfllImageBuffer*>& tnr_in,
    vector<IMfllImageBuffer*>& tnr_out,
    vector<IMfllImageBuffer*>& motion,
    IMfllImageBuffer* difference,
    IMfllImageBuffer* conf,
    IMfllImageBuffer* tncso,
    IMfllImageBuffer* thumbnail,
    const MRect& output_crop,
    const uint32_t output_transform,
    const MRect& thumbnail_crop,
    const uint32_t thumbnail_transform,
    IMfllImageBuffer* output2,
    const MRect& output2_crop,
    const uint32_t output2_transform) {
  mfllAutoLogFunc();

  vector<mcam::IImageBuffer*> vecBase;
  vector<mcam::IImageBuffer*> vecRef;
  vector<mcam::IImageBuffer*> vecOut;
  vector<mcam::IImageBuffer*> vecWt_in;
  vector<mcam::IImageBuffer*> vecWt_out;
  vector<mcam::IImageBuffer*> vecVb;
  vector<mcam::IImageBuffer*> vecTnr_in;
  vector<mcam::IImageBuffer*> vecTnr_out;
  vector<mcam::IImageBuffer*> vecMotion;

  enum MfllErr err = MfllErr_Ok;

  if (base.empty()) {
    mfllLogE("%s: base is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(base, &vecBase, "base");
    if (err != MfllErr_Ok)
      return err;
  }

  if (ref.empty()) {
    mfllLogE("%s: ref is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(ref, &vecRef, "ref");
    if (err != MfllErr_Ok)
      return err;
  }

  if (out.empty()) {
    mfllLogE("%s: out is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(out, &vecOut, "out");
    if (err != MfllErr_Ok)
      return err;
  }

  if (wt_in.empty()) {
    mfllLogE("%s: wt_in is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(wt_in, &vecWt_in, "wt_in");
    if (err != MfllErr_Ok)
      return err;
  }

  if (wt_out.empty()) {
    mfllLogE("%s: wt_out is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(wt_out, &vecWt_out, "wt_out");
    if (err != MfllErr_Ok)
      return err;
  }

  if (vb.empty()) {
    mfllLogE("%s: vb is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(vb, &vecVb, "vb");
    if (err != MfllErr_Ok)
      return err;
  }

  if (tnr_in.empty()) {
    mfllLogE("%s: tnr_in is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(tnr_in, &vecTnr_in, "tnr_in");
    if (err != MfllErr_Ok)
      return err;
  }

  if (tnr_out.empty()) {
    mfllLogE("%s: tnr_out is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(tnr_out, &vecTnr_out, "tnr_out");
    if (err != MfllErr_Ok)
      return err;
  }

  if (motion.empty()) {
    mfllLogE("%s: motion is empty", __FUNCTION__);
    return MfllErr_BadArgument;
  } else {
    err = bufferTrans(motion, &vecMotion, "motion");
    if (err != MfllErr_Ok)
      return err;
  }

  if (difference == NULL) {
    mfllLogE("%s: image difference is NULL", __FUNCTION__);
    return MfllErr_NullPointer;
  }

  if (conf == NULL) {
    mfllLogE("%s: confidence map is NULL", __FUNCTION__);
    return MfllErr_NullPointer;
  }

  if (tncso == NULL) {
    mfllLogW("%s: tncso is NULL", __FUNCTION__);
    // return MfllErr_NullPointer;
  }

  if (thumbnail == NULL) {
    mfllLogW("%s: thumbnail is NULL", __FUNCTION__);
    // return MfllErr_NullPointer;
  }

  if (output_crop.s.w <= 0 || output_crop.s.h <= 0) {
    mfllLogW("%s: cropping window is (%d, %d)) (invalid)", __FUNCTION__,
             output_crop.s.w, output_crop.s.h);
    // return MfllErr_BadArgument;
  }

  if (thumbnail && (thumbnail_crop.s.w <= 0 || thumbnail_crop.s.h <= 0)) {
    mfllLogW("%s: thumbnail crop window is (%d, %d) (invalid)", __FUNCTION__,
             thumbnail_crop.s.w, thumbnail_crop.s.h);
    // return MfllErr_BadArgument;
  }

  if (m_blendCount + 2 >= m_pCore->getFrameCapturedNum()) {
    after_AIcolor1(
        index, vecBase, vecRef, vecOut, vecWt_in, vecWt_out, vecVb, vecTnr_in,
        vecTnr_out, vecMotion,
        reinterpret_cast<mcam::IImageBuffer*>(difference->getImageBuffer()),
        reinterpret_cast<mcam::IImageBuffer*>(conf->getImageBuffer()),
        tncso ? reinterpret_cast<mcam::IImageBuffer*>(tncso->getImageBuffer())
              : NULL,
        thumbnail
            ? reinterpret_cast<mcam::IImageBuffer*>(thumbnail->getImageBuffer())
            : NULL,
        output2
            ? reinterpret_cast<mcam::IImageBuffer*>(output2->getImageBuffer())
            : NULL,
        output_crop, output_transform, thumbnail_crop, thumbnail_transform,
        output2_crop, output2_transform);
    return after_AIcolor2(
        index, vecBase, vecRef, vecOut, vecWt_in, vecWt_out, vecVb, vecTnr_in,
        vecTnr_out, vecMotion,
        reinterpret_cast<mcam::IImageBuffer*>(difference->getImageBuffer()),
        reinterpret_cast<mcam::IImageBuffer*>(conf->getImageBuffer()),
        tncso ? reinterpret_cast<mcam::IImageBuffer*>(tncso->getImageBuffer())
              : NULL,
        thumbnail
            ? reinterpret_cast<mcam::IImageBuffer*>(thumbnail->getImageBuffer())
            : NULL,
        output2
            ? reinterpret_cast<mcam::IImageBuffer*>(output2->getImageBuffer())
            : NULL,
        output_crop, output_transform, thumbnail_crop, thumbnail_transform,
        output2_crop, output2_transform);
  }

  return msbld(
      index, vecBase, vecRef, vecOut, vecWt_in, vecWt_out, vecVb, vecTnr_in,
      vecTnr_out, vecMotion,
      reinterpret_cast<mcam::IImageBuffer*>(difference->getImageBuffer()),
      reinterpret_cast<mcam::IImageBuffer*>(conf->getImageBuffer()));
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::encodeCSCconvertBits(unsigned int index,
                                           IMfllImageBuffer* input,
                                           IMfllImageBuffer* input2,
                                           IMfllImageBuffer* output,
                                           IMfllImageBuffer* output2) {
  mfllAutoLogFunc();

  if (input == nullptr || output == nullptr) {
    mfllLogE("%s: CSC input(%d) or output(%d) is nullptr",
        __FUNCTION__, input == nullptr, output == nullptr);
    return MfllErr_NullPointer;
  }

  mcam::IImageBuffer* csc_input =
      reinterpret_cast<mcam::IImageBuffer*>(input->getImageBuffer());
  mcam::IImageBuffer* csc_input2 =
    input2 ? reinterpret_cast<mcam::IImageBuffer*>(input2->getImageBuffer())
           : nullptr;
  mcam::IImageBuffer* csc_output =
    reinterpret_cast<mcam::IImageBuffer*>(output->getImageBuffer());
  mcam::IImageBuffer* csc_output2 =
    output2 ? reinterpret_cast<mcam::IImageBuffer*>(output2->getImageBuffer())
            : nullptr;

  vector<mcam::IImageBuffer*> v_csc_input;
  v_csc_input.emplace_back(csc_input);

  vector<mcam::IImageBuffer*> v_csc_output;
  v_csc_output.emplace_back(csc_output);

  if (csc_input2 && csc_output2) {
    v_csc_input.emplace_back(csc_input2);
    v_csc_output.emplace_back(csc_output2);
  }

  return csc_convertion(index,
                        v_csc_input,
                        v_csc_output);
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::setSyncPrivateData(const std::deque<void*>& dataset) {
  mfllAutoLogFunc();

  mfllLogD3("dataset size=%zu", dataset.size());
  if (dataset.size() <= 0) {
    mfllLogW("set sync private data receieve NULL, ignored");
    return MfllErr_Ok;
  }

  std::lock_guard<decltype(m_mutex)> _l(m_mutex);

  /**
   *  dataset is supposed to be contained two address, the first one is the
   *  address of App IMetadata, the second one is Hal. Please make sure the
   *  caller also send IMetadata addresses.
   */
  if (dataset.size() < 3) {
    mfllLogE(
        "%s: missed data in dataset, dataset size is %zu, "
        "and it's supposed to be: "
        "[0]: addr of app metadata, "
        "[1]: addr of hal metadata, "
        "[2]: addr of an mcam::IImageBuffer of LCSO",
        __FUNCTION__, dataset.size());
    return MfllErr_BadArgument;
  }
  IMetadata* pAppMeta = static_cast<IMetadata*>(dataset[0]);
  IMetadata* pHalMeta = static_cast<IMetadata*>(dataset[1]);
  mcam::IImageBuffer* pLcsoImg = static_cast<mcam::IImageBuffer*>(dataset[2]);

  m_vMetaApp.push_back(pAppMeta);
  m_vMetaHal.push_back(pHalMeta);
  // m_vImgLcsoRaw.push_back(pLcsoImg);
  mfllLogD3("saves AppMeta:%p , HalMeta = %p",
            reinterpret_cast<void*>(pAppMeta),
            reinterpret_cast<void*>(pHalMeta));

  return MfllErr_Ok;
}

enum MfllErr MfllMfb::setHalMetaOutput(void* pMeta) {
  m_pOutMetaHal = static_cast<IMetadata*>(pMeta);
  mfllLogD("set output HalMeta:%p", reinterpret_cast<void*>(m_pOutMetaHal));
  return MfllErr_Ok;
}

enum MfllErr MfllMfb::setAppMetaOutput(void* pMeta) {
  m_pOutMetaApp = static_cast<IMetadata*>(pMeta);
  mfllLogD("set output AppMeta:%p", reinterpret_cast<void*>(m_pOutMetaApp));
  return MfllErr_Ok;
}

//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::setMixDebug(std::shared_ptr<IMfllImageBuffer> buffer) {
  std::lock_guard<decltype(m_mutex)> _l(m_mutex);

  m_pMixDebugBuffer = buffer;

  return MfllErr_Ok;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::
getAIcolorSemanticMap(std::shared_ptr<IMfllImageBuffer> buffer) {
  if (m_aiColorInfo.isAiSegMapValid) {
    PRINT_BUFFER_INFO(
        reinterpret_cast<mcam::IImageBuffer*>(buffer->getImageBuffer()),
        "semantic_out");
    uint32_t mapSize = m_aiColorInfo.width * m_aiColorInfo.height;
    mfllLogD("copy person label map buffer:%p, size(%d, %d) to output",
        m_aiColorInfo.PersonMapAddress + m_aiColorInfo.PersonLabelMapOffset,
        m_aiColorInfo.width, m_aiColorInfo.height);
    memcpy(buffer->getVa(),
           reinterpret_cast<void*>(m_aiColorInfo.PersonMapAddress
                                 + m_aiColorInfo.PersonLabelMapOffset),
           mapSize);

    mfllLogD("copy person conf map buffer:%p, size(%d, %d) to output",
        m_aiColorInfo.PersonMapAddress + m_aiColorInfo.PersonCVMapOffset,
        m_aiColorInfo.width, m_aiColorInfo.height);
    memcpy(reinterpret_cast<void*>(reinterpret_cast<uint8_t*>(buffer->getVa())
                                 + mapSize),
           reinterpret_cast<void*>(m_aiColorInfo.PersonMapAddress
                                 + m_aiColorInfo.PersonCVMapOffset),
           mapSize);
    return MfllErr_Ok;
  } else {
    mfllLogD("semantic map is not valid, abort copy to output buffer");
    return MfllErr_UnexpectedError;
  }
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::bfme(int index,
                           mcam::IImageBuffer* input,
                           mcam::IImageBuffer* output,
                           mcam::IImageBuffer* tncso) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  {
    if (m_pOdtUtils->is_enable()) {
      if (!loadOdtImage(input, eModule::kIMGI_D1, NSIspTuning::EStage_BFME,
                        index)) {
        mfllLogE("load IMGI_D1 fail, use original content");
      }
    } else {
      mfllLogD3("IOdtUtils is not enable");
    }
  }

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie = reinterpret_cast<MVOID*>(&m_bfmeCookie[index]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  FrameParams fparam;
  {
    IMetadata* pHalMeta = getHalMetaLocked(index);
    NSCam::TuningUtils::NddData data;
    if (pHalMeta != nullptr) {
      NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
      NSCam::TuningUtils::eCategory category;
      ins->query_ndd_info(*(pHalMeta), category, data);
    } else {
      mfllLogE("%s: pHalMeta is null", __FUNCTION__);
    }
    data.stage = NSIspTuning::EStage_BFME;
    data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(m_sensorId);
    fparam.mNddData = data;
    fparam.mCategory = NSCam::TuningUtils::eCategory::kCAPTURE;
  }

  fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;
  {
    ImgExtraParam extraParam;
    extraParam.mID = NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_DIP_MULTISCALE_INFO;
    extraParam.mData.mMutiScaleInfo.mScaleIdx = 1;
    fparam.mvExtraParam.push_back(extraParam);
  }
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMGI;
    inInfo.mBuffer = input->getPtr();
    fparam.mvIn.push_back(inInfo);  // vector<PortInfo>
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMG2O;
    outInfo.mBuffer = output->getPtr();
    outInfo.mSrcCrop.CropX = 0;
    outInfo.mSrcCrop.CropY = 0;
    outInfo.mSrcCrop.CropW = output->getImgSize().w;
    outInfo.mSrcCrop.CropH = output->getImgSize().h;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
  }

  PRINT_BUFFER_INFO_D3(input, "input buffer");
  PRINT_BUFFER_INFO_D3(output, "output buffer");

  mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                    getHalMetaLocked(index));

  IMetadata appMeta, halMeta;  // special setting?
  mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

  MRect tncCropRegion = MRect(MPoint(0, 0), output->getImgSize());
  IMetadata::setEntry<MRect>(imgsysIMetaSet.halMeta, MTK_ISP_P2_TNC_CROP_INFO,
                             tncCropRegion);
  IMetadata::setEntry<MSize>(imgsysIMetaSet.halMeta, MTK_ISP_P2_TNC_TARGET_SIZE,
                             input->getImgSize());

  mtk::isphal::IspTuningControl tuningControl = {
    stage : NSIspTuning::EStage_BFME,
    action : NSIspTuning::EAction_Capture,
    update_mode : mtk::isphal::kIspUpdateModeAuto
  };

  // [in] P2 statistics buffer
  mtk::isphal::IspTuningStatisticsP2 tuningStat;
  tuningStat.imgsys_statistics = ToIspHalBuffer(tncso);

  // [out] P2 meta tuning buffer
  mtk::isphal::IspTuningBufferP2 tuningOut;

  MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
  mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                 imgSysMetaSize, 0);
  std::shared_ptr<mcam::IImageBuffer> bufTuningP2 = NULL;

  bufTuningP2 = mcam::IImageBufferAllocator::alloc(MFLL_LOG_KEYWORD,
                                                   "bfme-tuning", imgParam);
  bufTuningP2->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
  {
    tuningOut.p2_meta_buffer = ToIspHalBuffer(bufTuningP2.get());
    tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(input), 0);
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(output), 0));
  }
  // set cropinfo according to p1 processing
  tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

  mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
  mtk_halisp_metaset* outMetaPtr = &outMetaSet;

  mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
            __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
  mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
            __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
  mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
            outMetaPtr->appMeta, outMetaPtr->halMeta);

  m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet, tuningControl,
                                 tuningStat, tuningOut, outMetaPtr);
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
    inInfo.mBuffer = bufTuningP2;
    fparam.mvIn.push_back(inInfo);
  }
  PRINT_BUFFER_INFO_D3(bufTuningP2, "bufTuningP2");

  pImgParams->mvFrameParams.push_back(fparam);

  PRINT_IMGPARAM_INFO(pImgParams);

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_bfmeCookie[index], "DIP(BFME)");

  CAT_LOGD("[CAT][MFNR] EStage_BFME:1");

#if (MFLL_MF_TAG_VERSION > 0)
  /* update dbg info */
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MFNR_P2_ME_IN_WIDTH,
                          (uint32_t)input->getImgSize().w);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MFNR_P2_ME_IN_HEIGHT,
                          (uint32_t)input->getImgSize().h);
#endif

lbExit:

  bufTuningP2->unlockBuf(MFLL_LOG_KEYWORD);

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return MfllErr_Ok;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::ds_first(int index,
                               vector<mcam::IImageBuffer*>& pyramid) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  {
    if (m_pOdtUtils->is_enable()) {
      if (!loadOdtImage(pyramid[0], eModule::kIMGI_T1, NSIspTuning::EStage_DS,
                        index, 0)) {
        mfllLogE("load IMGI_T1 fail, use original content");
      }
    } else {
      mfllLogD3("IOdtUtils is not enable");
    }
  }

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie = reinterpret_cast<MVOID*>(&m_dsCookie[index]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  FrameParams fparam;
  {
    IMetadata* pHalMeta = getHalMetaLocked(index);
    NSCam::TuningUtils::NddData data;
    if (pHalMeta != nullptr) {
      NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
      NSCam::TuningUtils::eCategory category;
      ins->query_ndd_info(*(pHalMeta), category, data);
    } else {
      mfllLogE("%s: pHalMeta is null", __FUNCTION__);
    }
    data.stage = NSIspTuning::EStage_DS;
    data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(m_sensorId);
    data.layer = 0;
    fparam.mNddData = data;
    fparam.mCategory = NSCam::TuningUtils::eCategory::kCAPTURE;
  }

  fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

  mcam::IImageBuffer* input = pyramid[0];
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTIMGI;
    inInfo.mBuffer = input->getPtr();
    fparam.mvIn.push_back(inInfo);  // vector<PortInfo>
  }
  PRINT_BUFFER_INFO_D3(input, "input buffer");

  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV2O;
    mcam::IImageBuffer* output = pyramid[1];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "DS output F1");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV3O;
    mcam::IImageBuffer* output = pyramid[2];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "DS output F2");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV4O;
    mcam::IImageBuffer* output = pyramid[3];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "DS output F3");
  }

  mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                    getHalMetaLocked(index));

  IMetadata appMeta, halMeta;  // special setting?
  mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

  mtk::isphal::IspTuningControl tuningControl = {
    stage : NSIspTuning::EStage_DS,
    action : NSIspTuning::EAction_Capture,
    update_mode : mtk::isphal::kIspUpdateModeAuto
  };

  // [in] P2 statistics buffer
  mtk::isphal::IspTuningStatisticsP2 tuningStat;

  // [out] P2 meta tuning buffer
  mtk::isphal::IspTuningBufferP2 tuningOut;

  MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
  mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                 imgSysMetaSize, 0);
  std::shared_ptr<mcam::IImageBuffer> bufTuningLTR = NULL;

  bufTuningLTR = mcam::IImageBufferAllocator::alloc(MFLL_LOG_KEYWORD,
                                                    "ds1-tuning", imgParam);
  bufTuningLTR->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
  {
    tuningOut.p2_meta_buffer = ToIspHalBuffer(bufTuningLTR.get());
    tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(input), 0);
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid[1]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid[2]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid[3]), 0));
  }
  // set cropinfo according to p1 processing
  tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

  mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
  mtk_halisp_metaset* outMetaPtr = &outMetaSet;

  mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
            __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
  mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
            __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
  mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
            outMetaPtr->appMeta, outMetaPtr->halMeta);

  m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet, tuningControl,
                                 tuningStat, tuningOut, outMetaPtr);
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
    inInfo.mBuffer = bufTuningLTR;
    fparam.mvIn.push_back(inInfo);
  }
  PRINT_BUFFER_INFO_D3(bufTuningLTR, "bufTuningLTR");

  pImgParams->mvFrameParams.push_back(fparam);

  PRINT_IMGPARAM_INFO(pImgParams);

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_dsCookie[index], "LTR(DS first)");

lbExit:

  bufTuningLTR->unlockBuf(MFLL_LOG_KEYWORD);

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return err;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::ds_second(int index,
                                vector<mcam::IImageBuffer*>& pyramid) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  {
    if (m_pOdtUtils->is_enable()) {
      if (!loadOdtImage(pyramid[3], eModule::kIMGI_T1, NSIspTuning::EStage_DS,
                        index, 1)) {
        mfllLogE("load IMGI_T1 fail, use original content");
      }
    } else {
      mfllLogD3("IOdtUtils is not enable");
    }
  }

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie =
      reinterpret_cast<MVOID*>(&m_dsCookie[MFLL_MAX_FRAMES + index]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  FrameParams fparam;
  {
    IMetadata* pHalMeta = getHalMetaLocked(index);
    NSCam::TuningUtils::NddData data;
    if (pHalMeta != nullptr) {
      NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
      NSCam::TuningUtils::eCategory category;
      ins->query_ndd_info(*(pHalMeta), category, data);
    } else {
      mfllLogE("%s: pHalMeta is null", __FUNCTION__);
    }
    data.stage = NSIspTuning::EStage_DS;
    data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(m_sensorId);
    data.layer = 1;
    fparam.mNddData = data;
    fparam.mCategory = NSCam::TuningUtils::eCategory::kCAPTURE;
  }

  fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

  mcam::IImageBuffer* input = pyramid[3];
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTIMGI;
    inInfo.mBuffer = input->getPtr();
    fparam.mvIn.push_back(inInfo);  // vector<PortInfo>
  }
  PRINT_BUFFER_INFO_D3(input, "input buffer");

  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV2O;
    mcam::IImageBuffer* output = pyramid[4];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "DS output F4");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV3O;
    mcam::IImageBuffer* output = pyramid[5];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "DS output F5");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV4O;
    mcam::IImageBuffer* output = pyramid[6];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "DS output F6");
  }

  mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                    getHalMetaLocked(index));

  IMetadata appMeta, halMeta;  // special setting?
  mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

  mtk::isphal::IspTuningControl tuningControl = {
    stage : NSIspTuning::EStage_DS,
    action : NSIspTuning::EAction_Capture,
    update_mode : mtk::isphal::kIspUpdateModeAuto
  };

  // [in] P2 statistics buffer
  mtk::isphal::IspTuningStatisticsP2 tuningStat;

  // [out] P2 meta tuning buffer
  mtk::isphal::IspTuningBufferP2 tuningOut;

  MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
  mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                 imgSysMetaSize, 0);
  std::shared_ptr<mcam::IImageBuffer> bufTuningLTR_2 = NULL;

  bufTuningLTR_2 = mcam::IImageBufferAllocator::alloc(MFLL_LOG_KEYWORD,
                                                      "ds2-tuning", imgParam);
  bufTuningLTR_2->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
  {
    tuningOut.p2_meta_buffer = ToIspHalBuffer(bufTuningLTR_2.get());
    tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(input), 0);
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid[4]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid[5]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid[6]), 0));
  }
  // set cropinfo according to p1 processing
  tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

  mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
  mtk_halisp_metaset* outMetaPtr = &outMetaSet;

  mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
            __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
  mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
            __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
  mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
            outMetaPtr->appMeta, outMetaPtr->halMeta);

  m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet, tuningControl,
                                 tuningStat, tuningOut, outMetaPtr);
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
    inInfo.mBuffer = bufTuningLTR_2;
    fparam.mvIn.push_back(inInfo);
  }
  PRINT_BUFFER_INFO_D3(bufTuningLTR_2, "bufTuningLTR_2");

  pImgParams->mvFrameParams.push_back(fparam);

  PRINT_IMGPARAM_INFO(pImgParams);

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_dsCookie[MFLL_MAX_FRAMES + index], "LTR(DS second)");

  CAT_LOGD("[CAT][MFNR] EStage_DS:1");

lbExit:

  bufTuningLTR_2->unlockBuf(MFLL_LOG_KEYWORD);

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return err;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::mcds_first(int index,
                                 vector<mcam::IImageBuffer*>& pyramid_mcds,
                                 mcam::IImageBuffer* mc_mcds,
                                 mcam::IImageBuffer* warping_mcds,
                                 mcam::IImageBuffer* vb1_mcds) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  {
    if (m_pOdtUtils->is_enable()) {
      if (!loadOdtImage(warping_mcds, eModule::kWPEC_MAP_X,
                        NSIspTuning::EStage_MCDS_F1, index)) {
        mfllLogW("load WPEC_MAP fail, use original content");
      }
      if (!loadOdtImage(mc_mcds, eModule::kWPECI, NSIspTuning::EStage_MCDS_F1,
                        index)) {
        mfllLogW("load WPECI fail, use original content");
      }
    } else {
      mfllLogD3("IOdtUtils is not enable");
    }
  }

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  MINT32 wpesel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.capture.wpesel", 0);
  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie = reinterpret_cast<MVOID*>(&m_dsCookie[index]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  FrameParams fparam;
  {
    IMetadata* pHalMeta = getHalMetaLocked(index);
    NSCam::TuningUtils::NddData data;
    if (pHalMeta != nullptr) {
      NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
      NSCam::TuningUtils::eCategory category;
      ins->query_ndd_info(*(pHalMeta), category, data);
    } else {
      mfllLogE("%s: pHalMeta is null", __FUNCTION__);
    }
    data.stage = NSIspTuning::EStage_MCDS_F1;
    data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(m_sensorId);
    fparam.mNddData = data;
    fparam.mCategory = NSCam::TuningUtils::eCategory::kCAPTURE;
  }

  fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

  mfllLogI("%s: frameNum(%d) requestNo(%d) uniqueKey(%d)", __FUNCTION__,
           frameNum, requestNo, uniqueKey);

  mcam::IImageBuffer* input = mc_mcds;
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_WPE_WPEI;
    inInfo.mBuffer = input->getPtr();
    fparam.mvIn.push_back(inInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(input, "input buffer");
  }

  mcam::IImageBuffer* warp = warping_mcds;
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_WPE_VECI;
    inInfo.mBuffer = warp->getPtr();
    fparam.mvIn.push_back(inInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(warp, "warp buffer");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_WPE_WPEO;
    mcam::IImageBuffer* output = pyramid_mcds[0];
    outInfo.mBuffer = output->getPtr();
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "MCDS output F0");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV2O;
    mcam::IImageBuffer* output = pyramid_mcds[1];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "MCDS output F1");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV3O;
    mcam::IImageBuffer* output = pyramid_mcds[2];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "MCDS output F2");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV4O;
    mcam::IImageBuffer* output = pyramid_mcds[3];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "MCDS output F3");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV5O;
    mcam::IImageBuffer* output = vb1_mcds;
    outInfo.mBuffer = output->getPtr();
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "MCDS output vb");
  }
  {
    ImgExtraParam extraParam;
    extraParam.mID = NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO;
    // extraParam.mData.mWPEInfo = ?
    extraParam.mData.mWPEInfo.wpe_mode = wpesel == 0
                                             ? NSCam::NSImgStream::EWPE_HW_LITE
                                             : NSCam::NSImgStream::EWPE_HW_EIS;
    extraParam.mData.mWPEInfo.vgen_out.x_start_point = 0;
    extraParam.mData.mWPEInfo.vgen_out.y_start_point = 0;
    extraParam.mData.mWPEInfo.vgen_out.x_end_point =
        pyramid_mcds[0]->getImgSize().w - 1;
    extraParam.mData.mWPEInfo.vgen_out.y_end_point =
        pyramid_mcds[0]->getImgSize().h - 1;

    extraParam.mData.mWPEInfo.tbl_sel_v = NSCam::NSImgStream::PSP_TABLE_DEFAULT;
    extraParam.mData.mWPEInfo.tbl_sel_h = NSCam::NSImgStream::PSP_TABLE_DEFAULT;

    fparam.mvExtraParam.push_back(extraParam);  // vector<ImgExtraParam>
  }

  mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                    getHalMetaLocked(index));

  IMetadata appMeta, halMeta;  // special setting?

#if 0
  IMetadata::Memory data;
  data.resize(sizeof(mtk::isphal::WrappingParam));
  mtk::isphal::WrappingParam* param =
      reinterpret_cast<mtk::isphal::WrappingParam*>(data.editArray());

  param->CRT_EN = 1;
  param->CRT_IN_WD = input->getImgSize().w;
  param->CRT_IN_HT = input->getImgSize().h;
  param->CRT_CROP_WD = input->getImgSize().w;
  param->CRT_CROP_HT = input->getImgSize().h;

  MINT32* xPlane = reinterpret_cast<MINT32*>(warp->getBufVA(0));
  MINT32* yPlane = reinterpret_cast<MINT32*>(warp->getBufVA(1));
  unsigned x0y0Index = 0;
  unsigned x0y1Index = warp->getImgSize().w * (warp->getImgSize().h - 1);
  unsigned x1y0Index = warp->getImgSize().w - 1;
  unsigned x1y1Index = warp->getImgSize().w * warp->getImgSize().h - 1;

  MPoint mX0Y0 = (MPoint(xPlane[x0y0Index] >> 5, yPlane[x0y0Index] >> 5));
  MPoint mX0Y1 = (MPoint(xPlane[x0y1Index] >> 5, yPlane[x0y1Index] >> 5));
  MPoint mX1Y0 = (MPoint(xPlane[x1y0Index] >> 5, yPlane[x1y0Index] >> 5));
  MPoint mX1Y1 = (MPoint(xPlane[x1y1Index] >> 5, yPlane[x1y1Index] >> 5));

  param->CRT_POINT_X0 = (MUINT32)mX0Y0.x;
  param->CRT_POINT_Y0 = (MUINT32)mX0Y0.y;
  param->CRT_POINT_X1 = (MUINT32)mX0Y1.x;
  param->CRT_POINT_Y1 = (MUINT32)mX0Y1.y;
  param->CRT_POINT_X2 = (MUINT32)mX1Y0.x;
  param->CRT_POINT_Y2 = (MUINT32)mX1Y0.y;
  param->CRT_POINT_X3 = (MUINT32)mX1Y1.x;
  param->CRT_POINT_Y3 = (MUINT32)mX1Y1.y;

  mfllLogI("%s: MCDS wpe input size(%d,%d). warp size(%d,%d).",
           __FUNCTION__, input->getImgSize().w, input->getImgSize().h,
           warp->getImgSize().w, warp->getImgSize().h);
  mfllLogI(
      "%s: MCDS wpe x0y0Index:%d, x0y1Index:%d, x1y0Index:%d, x1y1Index:%d",
      __FUNCTION__, x0y0Index, x0y1Index, x1y0Index, x1y1Index);
  mfllLogI(
      "%s: MCDS wpe mX0Y0(%d,%d). mX0Y1(%d,%d). mX1Y0(%d,%d). "
      "mX1Y1(%d,%d).",
      __FUNCTION__, mX0Y0.x, mX0Y0.y, mX0Y1.x, mX0Y1.y, mX1Y0.x, mX1Y0.y,
      mX1Y1.x, mX1Y1.y);

  // IMetadata::setEntry<IMetadata::Memory>(&halMeta,
  // MTK_ISP_P2_WRAPPING_REGION, data);
#endif

  mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

  mtk::isphal::IspTuningControl tuningControl = {
    stage : NSIspTuning::EStage_MCDS_F1,
    action : NSIspTuning::EAction_Capture,
    update_mode : mtk::isphal::kIspUpdateModeAuto
  };

  // [in] P2 statistics buffer
  mtk::isphal::IspTuningStatisticsP2 tuningStat;

  // [out] P2 meta tuning buffer
  mtk::isphal::IspTuningBufferP2 tuningOut;

  MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
  mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                 imgSysMetaSize, 0);
  std::shared_ptr<mcam::IImageBuffer> bufTuningMCDS = NULL;

  bufTuningMCDS = mcam::IImageBufferAllocator::alloc(MFLL_LOG_KEYWORD,
                                                     "mcds1-tuning", imgParam);
  bufTuningMCDS->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
  {
    tuningOut.p2_meta_buffer = ToIspHalBuffer(bufTuningMCDS.get());
    tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(input), 0);
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid_mcds[0]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid_mcds[1]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid_mcds[2]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid_mcds[3]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(vb1_mcds), 0));

    mtk::isphal::WPEInfo wpe_info;
    wpe_info.buf_id =
        wpesel == 0 ? mtk::isphal::kWPE_LITE : mtk::isphal::kWPE_EIS;
    wpe_info.is_motion = false;
    tuningOut.wpe_info.push_back(wpe_info);
  }
  // set cropinfo according to p1 processing
  tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

  mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
  mtk_halisp_metaset* outMetaPtr = &outMetaSet;

  mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
            __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
  mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
            __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
  mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
            outMetaPtr->appMeta, outMetaPtr->halMeta);

  m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet, tuningControl,
                                 tuningStat, tuningOut, outMetaPtr);
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
    inInfo.mBuffer = bufTuningMCDS;
    fparam.mvIn.push_back(inInfo);
  }
  PRINT_BUFFER_INFO_D3(bufTuningMCDS, "bufTuningMCDS");

  pImgParams->mvFrameParams.push_back(fparam);

  PRINT_IMGPARAM_INFO(pImgParams);

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_dsCookie[index], "WPE-LTR(MCDS first)");

lbExit:

  bufTuningMCDS->unlockBuf(MFLL_LOG_KEYWORD);

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return err;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::mcds_second(int index,
                                  vector<mcam::IImageBuffer*>& pyramid,
                                  mcam::IImageBuffer* mc,
                                  mcam::IImageBuffer* warping,
                                  mcam::IImageBuffer* vb1) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  {
    if (m_pOdtUtils->is_enable()) {
      if (!loadOdtImage(pyramid[3], eModule::kIMGI_T1, NSIspTuning::EStage_DS,
                        index)) {
        mfllLogW("load IMGI_T1 fail, use original content");
      }
    } else {
      mfllLogD3("IOdtUtils is not enable");
    }
  }

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie =
      reinterpret_cast<MVOID*>(&m_dsCookie[MFLL_MAX_FRAMES + index]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  FrameParams fparam;
  {
    IMetadata* pHalMeta = getHalMetaLocked(index);
    NSCam::TuningUtils::NddData data;
    if (pHalMeta != nullptr) {
      NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
      NSCam::TuningUtils::eCategory category;
      ins->query_ndd_info(*(pHalMeta), category, data);
    } else {
      mfllLogE("%s: pHalMeta is null", __FUNCTION__);
    }
    data.stage = NSIspTuning::EStage_DS;
    data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(m_sensorId);
    fparam.mNddData = data;
    fparam.mCategory = NSCam::TuningUtils::eCategory::kCAPTURE;
  }

  fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

  mfllLogI("%s: frameNum(%d) requestNo(%d) uniqueKey(%d)", __FUNCTION__,
           frameNum, requestNo, uniqueKey);

  mcam::IImageBuffer* input = pyramid[3];
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTIMGI;
    inInfo.mBuffer = input->getPtr();
    fparam.mvIn.push_back(inInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(input, "input buffer");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV2O;
    mcam::IImageBuffer* output = pyramid[4];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "MCDS output F4");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV3O;
    mcam::IImageBuffer* output = pyramid[5];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "MCDS output F5");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_LTYUV4O;
    mcam::IImageBuffer* output = pyramid[6];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "MCDS output F6");
  }

  mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                    getHalMetaLocked(index));

  IMetadata appMeta, halMeta;  // special setting?
  mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

  mtk::isphal::IspTuningControl tuningControl = {
    stage : NSIspTuning::EStage_DS,
    action : NSIspTuning::EAction_Capture,
    update_mode : mtk::isphal::kIspUpdateModeAuto
  };

  // [in] P2 statistics buffer
  mtk::isphal::IspTuningStatisticsP2 tuningStat;

  // [out] P2 meta tuning buffer
  mtk::isphal::IspTuningBufferP2 tuningOut;

  MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
  mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                 imgSysMetaSize, 0);
  std::shared_ptr<mcam::IImageBuffer> bufTuningMCDS2 = NULL;

  bufTuningMCDS2 = mcam::IImageBufferAllocator::alloc(MFLL_LOG_KEYWORD,
                                                      "mcds2-tuning", imgParam);
  bufTuningMCDS2->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
  {
    tuningOut.p2_meta_buffer = ToIspHalBuffer(bufTuningMCDS2.get());
    tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(pyramid[3]), 0);
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid[4]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid[5]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(pyramid[6]), 0));
  }
  // set cropinfo according to p1 processing
  tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

  mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
  mtk_halisp_metaset* outMetaPtr = &outMetaSet;

  mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
            __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
  mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
            __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
  mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
            outMetaPtr->appMeta, outMetaPtr->halMeta);

  m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet, tuningControl,
                                 tuningStat, tuningOut, outMetaPtr);
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
    inInfo.mBuffer = bufTuningMCDS2;
    fparam.mvIn.push_back(inInfo);
  }
  PRINT_BUFFER_INFO_D3(bufTuningMCDS2, "bufTuningMCDS2");

  pImgParams->mvFrameParams.push_back(fparam);

  PRINT_IMGPARAM_INFO(pImgParams);

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_dsCookie[MFLL_MAX_FRAMES + index], "LTR(MCDS second)");

  CAT_LOGD("[CAT][MFNR] EStage_MCDS_F1:1");

lbExit:

  bufTuningMCDS2->unlockBuf(MFLL_LOG_KEYWORD);

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return err;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::mcds_vb_first(int index,
                                    vector<mcam::IImageBuffer*>& vb) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  {
    if (m_pOdtUtils->is_enable()) {
      if (!loadOdtImage(vb[1], eModule::kIMGI_T1, NSIspTuning::EStage_DS_VBI_V2,
                        index)) {
        mfllLogW("load IMGI_T1 fail, use original content");
      }
    } else {
      mfllLogD3("IOdtUtils is not enable");
    }
  }

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie = reinterpret_cast<MVOID*>(&m_vbCookie[index]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  FrameParams fparam;
  {
    IMetadata* pHalMeta = getHalMetaLocked(index);
    NSCam::TuningUtils::NddData data;
    if (pHalMeta != nullptr) {
      NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
      NSCam::TuningUtils::eCategory category;
      ins->query_ndd_info(*(pHalMeta), category, data);
    } else {
      mfllLogE("%s: pHalMeta is null", __FUNCTION__);
    }
    data.stage = NSIspTuning::EStage_DS_VBI_V2;
    data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(m_sensorId);
    fparam.mNddData = data;
    fparam.mCategory = NSCam::TuningUtils::eCategory::kCAPTURE;
  }

  fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

  mfllLogD3("%s: frameNum(%d) requestNo(%d) uniqueKey(%d)", __FUNCTION__,
            frameNum, requestNo, uniqueKey);

  mcam::IImageBuffer* input = vb[1];
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TIMGI;
    inInfo.mBuffer = input->getPtr();
    fparam.mvIn.push_back(inInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(input, "input buffer");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TYUV2O;
    mcam::IImageBuffer* output = vb[2];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "VB output2");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TYUV3O;
    mcam::IImageBuffer* output = vb[3];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "VB output3");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TYUV4O;
    mcam::IImageBuffer* output = vb[4];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "VB output4");
  }

  mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                    getHalMetaLocked(index));

  IMetadata appMeta, halMeta;  // special setting?
  mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

  mtk::isphal::IspTuningControl tuningControl = {
    stage : NSIspTuning::EStage_DS_VBI_V2,
    action : NSIspTuning::EAction_Capture,
    update_mode : mtk::isphal::kIspUpdateModeAuto
  };

  // [in] P2 statistics buffer
  mtk::isphal::IspTuningStatisticsP2 tuningStat;

  // [out] P2 meta tuning buffer
  mtk::isphal::IspTuningBufferP2 tuningOut;

  MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
  mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                 imgSysMetaSize, 0);
  std::shared_ptr<mcam::IImageBuffer> bufTuningVB = NULL;

  bufTuningVB = mcam::IImageBufferAllocator::alloc(MFLL_LOG_KEYWORD,
                                                   "vb-tuning", imgParam);
  bufTuningVB->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
  {
    tuningOut.p2_meta_buffer = ToIspHalBuffer(bufTuningVB.get());
    tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(vb[1]), 0);
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(vb[2]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(vb[3]), 0));
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(vb[4]), 0));
  }
  // set cropinfo according to p1 processing
  tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

  mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
  mtk_halisp_metaset* outMetaPtr = &outMetaSet;

  mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
            __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
  mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
            __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
  mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
            outMetaPtr->appMeta, outMetaPtr->halMeta);

  m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet, tuningControl,
                                 tuningStat, tuningOut, outMetaPtr);
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
    inInfo.mBuffer = bufTuningVB;
    fparam.mvIn.push_back(inInfo);
  }
  PRINT_BUFFER_INFO_D3(bufTuningVB, "bufTuningVB");

  pImgParams->mvFrameParams.push_back(fparam);

  PRINT_IMGPARAM_INFO(pImgParams);

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_vbCookie[index], "TRAW(validbit first)");

  CAT_LOGD("[CAT][MFNR] EStage_DS_VBI_V2:1");

lbExit:

  bufTuningVB->unlockBuf(MFLL_LOG_KEYWORD);

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return err;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::mcds_vb_second(int index,
                                     vector<mcam::IImageBuffer*>& vb_2) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  {
    if (m_pOdtUtils->is_enable()) {
      if (!loadOdtImage(vb_2[4], eModule::kIMGI_T1,
                        NSIspTuning::EStage_DS_VBI_V5, index)) {
        mfllLogW("load IMGI_T1 fail, use original content");
      }
    } else {
      mfllLogD3("IOdtUtils is not enable");
    }
  }

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie =
      reinterpret_cast<MVOID*>(&m_vbCookie[MFLL_MAX_FRAMES + index]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  FrameParams fparam;
  {
    IMetadata* pHalMeta = getHalMetaLocked(index);
    NSCam::TuningUtils::NddData data;
    if (pHalMeta != nullptr) {
      NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
      NSCam::TuningUtils::eCategory category;
      ins->query_ndd_info(*(pHalMeta), category, data);
    } else {
      mfllLogE("%s: pHalMeta is null", __FUNCTION__);
    }
    data.stage = NSIspTuning::EStage_DS_VBI_V5;
    data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(m_sensorId);
    fparam.mNddData = data;
    fparam.mCategory = NSCam::TuningUtils::eCategory::kCAPTURE;
  }

  fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

  mfllLogD3("%s: frameNum(%d) requestNo(%d) uniqueKey(%d)", __FUNCTION__,
            frameNum, requestNo, uniqueKey);

  mcam::IImageBuffer* input = vb_2[4];
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TIMGI;
    inInfo.mBuffer = input->getPtr();
    fparam.mvIn.push_back(inInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(input, "input buffer");
  }
  {
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TYUV2O;
    mcam::IImageBuffer* output = vb_2[5];
    outInfo.mBuffer = output->getPtr();
    outInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvOut.push_back(outInfo);  // vector<PortInfo>
    PRINT_BUFFER_INFO_D3(output, "VB output5");
  }

  mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                    getHalMetaLocked(index));

  IMetadata appMeta, halMeta;  // special setting?
  mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

  mtk::isphal::IspTuningControl tuningControl = {
    stage : NSIspTuning::EStage_DS_VBI_V5,
    action : NSIspTuning::EAction_Capture,
    update_mode : mtk::isphal::kIspUpdateModeAuto
  };

  // [in] P2 statistics buffer
  mtk::isphal::IspTuningStatisticsP2 tuningStat;

  // [out] P2 meta tuning buffer
  mtk::isphal::IspTuningBufferP2 tuningOut;

  MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
  mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                 imgSysMetaSize, 0);
  std::shared_ptr<mcam::IImageBuffer> bufTuningVB2 = NULL;

  bufTuningVB2 = mcam::IImageBufferAllocator::alloc(MFLL_LOG_KEYWORD,
                                                    "vb2-tuning", imgParam);
  bufTuningVB2->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
  {
    tuningOut.p2_meta_buffer = ToIspHalBuffer(bufTuningVB2.get());
    tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(vb_2[4]), 0);
    tuningOut.out_image.push_back(
        std::make_pair(ToIspHalImageBuffer(vb_2[5]), 0));
  }
  // set cropinfo according to p1 processing
  tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

  mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
  mtk_halisp_metaset* outMetaPtr = &outMetaSet;

  mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
            __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
  mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
            __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
  mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
            outMetaPtr->appMeta, outMetaPtr->halMeta);

  m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet, tuningControl,
                                 tuningStat, tuningOut, outMetaPtr);
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
    inInfo.mBuffer = bufTuningVB2;
    fparam.mvIn.push_back(inInfo);
  }
  PRINT_BUFFER_INFO_D3(bufTuningVB2, "bufTuningVB2");

  pImgParams->mvFrameParams.push_back(fparam);

  PRINT_IMGPARAM_INFO(pImgParams);

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_vbCookie[MFLL_MAX_FRAMES + index], "TRAW(validbit second)");

  CAT_LOGD("[CAT][MFNR] EStage_DS_VBI_V5:1");

lbExit:

  bufTuningVB2->unlockBuf(MFLL_LOG_KEYWORD);

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return err;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::msbld(int index,
                            vector<mcam::IImageBuffer*>& base,
                            vector<mcam::IImageBuffer*>& ref,
                            vector<mcam::IImageBuffer*>& out,
                            vector<mcam::IImageBuffer*>& wt_in,
                            vector<mcam::IImageBuffer*>& wt_out,
                            vector<mcam::IImageBuffer*>& vb,
                            vector<mcam::IImageBuffer*>& tnr_in,
                            vector<mcam::IImageBuffer*>& tnr_out,
                            vector<mcam::IImageBuffer*>& motion,
                            mcam::IImageBuffer* difference,
                            mcam::IImageBuffer* conf) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  if (m_pOdtUtils->is_enable()) {
    loadBlendImage(base, ref, out, wt_in, vb, tnr_in, motion, difference, conf);
  } else {
    mfllLogD3("IOdtUtils is not enable");
  }

  std::shared_ptr<mcam::IImageBuffer> bufTuningBlend[MFLL_PYRAMID_SIZE] = {
      nullptr};

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie = reinterpret_cast<MVOID*>(&m_msbldCookie[index]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  mfllLogD3("%s: frameNum(%d) requestNo(%d) uniqueKey(%d)", __FUNCTION__,
            frameNum, requestNo, uniqueKey);

  for (int scale = MFLL_MSBLD_STAGE_MAX; scale >= 0; scale--) {
    FrameParams fparam;
    {
      IMetadata* pHalMeta = getHalMetaLocked(index);
      NSCam::TuningUtils::NddData data;
      if (pHalMeta != nullptr) {
        NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
        NSCam::TuningUtils::eCategory category;
        ins->query_ndd_info(*(pHalMeta), category, data);
      } else {
        mfllLogE("%s: pHalMeta is null", __FUNCTION__);
      }
      switch (scale) {
        case 0:
          data.stage = NSIspTuning::EStage_MSBLD_F0;
          break;
        case 1:
          data.stage = NSIspTuning::EStage_MSBLD_F1;
          break;
        case 2:
          data.stage = NSIspTuning::EStage_MSBLD_F2;
          break;
        case 3:
          data.stage = NSIspTuning::EStage_MSBLD_F3;
          break;
        case 4:
          data.stage = NSIspTuning::EStage_MSBLD_F4;
          break;
        case 5:
          data.stage = NSIspTuning::EStage_MSBLD_F5;
          break;
        case 6:
          data.stage = NSIspTuning::EStage_MSBLD_F6;
          break;
        default:
          mfllLogE("%s: scale:%d is out of default", __FUNCTION__, scale);
          break;
      }
      data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(m_sensorId);

      fparam.mNddData = data;
      fparam.mCategory = NSCam::TuningUtils::eCategory::kCAPTURE;
    }

    fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

    {
      ImgExtraParam extraParam;
      extraParam.mID =
          NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_DIP_MULTISCALE_INFO;
      extraParam.mData.mMutiScaleInfo.mScaleRatio =
          NSCam::NSImgStream::IMG_MULTI_SCALE_DOWN2;
      extraParam.mData.mMutiScaleInfo.mScaleIdx = scale;
      extraParam.mData.mMutiScaleInfo.mScaleTotal = MFLL_PYRAMID_SIZE;
      fparam.mvExtraParam.push_back(extraParam);
      mfllLogD3("%s: ScaleRatio:%d ScaleIdx:%d, ScaleTotal:%d", __FUNCTION__,
                extraParam.mData.mMutiScaleInfo.mScaleRatio,
                extraParam.mData.mMutiScaleInfo.mScaleIdx,
                extraParam.mData.mMutiScaleInfo.mScaleTotal);
    }
    {
      ImgExtraParam extraParam;
      extraParam.mID = NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_MVFRAME_INFO;
      int width = 0, height = 0;
      m_pCore->getBlendFrameSize(width, height);
      MSize qyuvSize = m_pCore->calQYuvSize(MSize(width, height));

      extraParam.mData.mMVFrameInfo.mF0Width = width;
      extraParam.mData.mMVFrameInfo.mF0Height = height;
      extraParam.mData.mMVFrameInfo.mME0Width = qyuvSize.w;
      extraParam.mData.mMVFrameInfo.mME0Height = qyuvSize.h;
      extraParam.mData.mMVFrameInfo.mConfScaleRatio = 8;

      fparam.mvExtraParam.push_back(extraParam);
      mfllLogD3(
          "%s: F0Width:%d, F0Height:%d, ME0Width:%d, ME0Height:%d, "
          "ConfScaleRatio:%d",
          __FUNCTION__, extraParam.mData.mMVFrameInfo.mF0Width,
          extraParam.mData.mMVFrameInfo.mF0Height,
          extraParam.mData.mMVFrameInfo.mME0Width,
          extraParam.mData.mMVFrameInfo.mME0Height,
          extraParam.mData.mMVFrameInfo.mConfScaleRatio);
    }

    // set input buffer info
    mcam::IImageBuffer* input_base = base[scale];
    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_VIPI;
      inInfo.mBuffer = input_base->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_SCALE_BUFFER_INFO_D3(input_base, "input_base", scale);
    }
    mcam::IImageBuffer* input_ref = ref[scale];
    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMGI;
      inInfo.mBuffer = input_ref->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_SCALE_BUFFER_INFO_D3(input_ref, "input_ref", scale);
    }
    {
      mcam::IImageBuffer* input_tnrsi = nullptr;
      if (MFLL_UNLIKELY(m_perstage_odt > 0)) {
        input_tnrsi = tnr_in[scale];
        mfllLogD3("%s: per-stage ODT, use tnr_in[%d] as tnrsi", __FUNCTION__,
                  scale);
      } else {
        input_tnrsi = scale == MFLL_MSBLD_STAGE_MAX
                          ? tnr_in[MFLL_MSBLD_STAGE_MAX]
                          : tnr_out[MFLL_MSBLD_STAGE_MAX];
      }
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRSI;
      inInfo.mBuffer = input_tnrsi->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_SCALE_BUFFER_INFO_D3(input_tnrsi, "input_tnrsi", scale);
    }

    if (scale < MFLL_MSBLD_STAGE_MAX) {
      {
        mcam::IImageBuffer* input_rec_dsi = nullptr;
        if (MFLL_UNLIKELY(m_perstage_odt > 1)) {
          input_rec_dsi = reinterpret_cast<mcam::IImageBuffer*>(
              m_pCore
                  ->retrievePyramidBuffer(MfllBuffer_RECI, m_blendCount,
                                          scale + 1)
                  .get()
                  ->getImageBuffer());
          mfllLogD3("%s: use reci buf:%p for per-stage ODT", __FUNCTION__,
                    reinterpret_cast<void*>(input_rec_dsi->getBufVA(0)));
        } else {
          input_rec_dsi = scale == (MFLL_MSBLD_STAGE_MAX - 1)
                              ? base[MFLL_MSBLD_STAGE_MAX]
                              : out[scale + 1];
        }

        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_REC_DSI;
        inInfo.mBuffer = input_rec_dsi->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_rec_dsi->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_rec_dsi->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_rec_dsi, "input_rec_dsi", scale);
      }
      {
        mcam::IImageBuffer* input_tnrci = conf;
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRCI;
        inInfo.mBuffer = input_tnrci->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_tnrci->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_tnrci->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrci, "input_tnrci", scale);
      }
      {
        mcam::IImageBuffer* input_tnrwi = wt_in[scale];
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRWI;
        inInfo.mBuffer = input_tnrwi->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_tnrwi->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_tnrwi->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrwi, "input_tnrwi", scale);
      }
      {
        mcam::IImageBuffer* input_tnrvbi = vb[scale];
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRVBI;
        inInfo.mBuffer = input_tnrvbi->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_tnrvbi->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_tnrvbi->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrvbi, "input_tnrvbi", scale);
      }
      {
        mcam::IImageBuffer* input_tnrlfdi = difference;
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRLFDI;
        inInfo.mBuffer = input_tnrlfdi->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_tnrlfdi->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_tnrlfdi->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrlfdi, "input_tnrlfdi", scale);
      }

      if (scale < MFLL_MSBLD_STAGE_MAX - 1) {
        {
          mcam::IImageBuffer* input_tnrmi = motion[scale + 1];
          PortInfo inInfo;
          inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRMI;
          inInfo.mBuffer = input_tnrmi->getPtr();
          inInfo.mSrcCrop.CropX = 0;
          inInfo.mSrcCrop.CropY = 0;
          inInfo.mSrcCrop.CropW = input_tnrmi->getImgSize().w;
          inInfo.mSrcCrop.CropH = input_tnrmi->getImgSize().h;
          inInfo.mResizeInfo.mResizeRatio =
              NSCam::NSImgStream::IMG_RESIZE_DOWN2;
          fparam.mvIn.push_back(inInfo);
          PRINT_SCALE_BUFFER_INFO_D3(input_tnrmi, "input_tnrmi", scale);
        }
      }
    }

    // set output buffer info
    if (scale < MFLL_MSBLD_STAGE_MAX) {
      {
        mcam::IImageBuffer* output_blended = out[scale];
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMG4O;
        outInfo.mBuffer = output_blended->getPtr();
        outInfo.mSrcCrop.CropX = 0;
        outInfo.mSrcCrop.CropY = 0;
        outInfo.mSrcCrop.CropW = output_blended->getImgSize().w;
        outInfo.mSrcCrop.CropH = output_blended->getImgSize().h;
        fparam.mvOut.push_back(outInfo);
        PRINT_SCALE_BUFFER_INFO_D3(output_blended, "output_blended", scale);
      }
      {
        mcam::IImageBuffer* output_tnrwo = wt_out[scale];
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRWO;
        outInfo.mBuffer = output_tnrwo->getPtr();
        outInfo.mSrcCrop.CropX = 0;
        outInfo.mSrcCrop.CropY = 0;
        outInfo.mSrcCrop.CropW = output_tnrwo->getImgSize().w;
        outInfo.mSrcCrop.CropH = output_tnrwo->getImgSize().h;
        outInfo.mResizeInfo.mResizeRatio =
            NSCam::NSImgStream::IMG_RESIZE_ANYRATIO;
        fparam.mvOut.push_back(outInfo);
        PRINT_SCALE_BUFFER_INFO_D3(output_tnrwo, "output_tnrwo", scale);
      }
      if (scale > 0) {
        mcam::IImageBuffer* output_tnrmo = motion[scale];
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRMO;
        outInfo.mBuffer = output_tnrmo->getPtr();
        outInfo.mSrcCrop.CropX = 0;
        outInfo.mSrcCrop.CropY = 0;
        outInfo.mSrcCrop.CropW = output_tnrmo->getImgSize().w;
        outInfo.mSrcCrop.CropH = output_tnrmo->getImgSize().h;
        fparam.mvOut.push_back(outInfo);
        PRINT_SCALE_BUFFER_INFO_D3(output_tnrmo, "output_tnrmo", scale);
      }
    }
    {
      mcam::IImageBuffer* output_tnrso = nullptr;
      if (MFLL_UNLIKELY(m_perstage_odt > 0)) {
        output_tnrso = tnr_in[scale];
        mfllLogD3("%s: per-stage ODT, use tnr_in[%d] as tnrso", __FUNCTION__,
                  scale);
      } else {
        output_tnrso = tnr_out[MFLL_MSBLD_STAGE_MAX];
      }
      PortInfo outInfo;
      outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRSO;
      outInfo.mBuffer = output_tnrso->getPtr();
      fparam.mvOut.push_back(outInfo);
      PRINT_SCALE_BUFFER_INFO_D3(output_tnrso, "output_tnrso", scale);
    }
    if (scale == MFLL_MSBLD_STAGE_MAX) {
      mcam::IImageBuffer* output_idi = difference;
      PortInfo outInfo;
      outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMG4O;
      outInfo.mBuffer = output_idi->getPtr();
      outInfo.mSrcCrop.CropX = 0;
      outInfo.mSrcCrop.CropY = 0;
      outInfo.mSrcCrop.CropW = output_idi->getImgSize().w;
      outInfo.mSrcCrop.CropH = output_idi->getImgSize().h;
      fparam.mvOut.push_back(outInfo);
      PRINT_SCALE_BUFFER_INFO_D3(output_idi, "output_idi", scale);
    }

    mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                      getHalMetaLocked(index));

    IMetadata appMeta, halMeta;  // special setting?
    MINT32 frameIdx = m_blendCount;
    mfllLogD3("%s: blendcount:%d, frameIdx:%d", __FUNCTION__, m_blendCount,
              frameIdx);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_FRAME_INDEX, frameIdx);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_FRAME_TOTAL,
                                m_pCore->getFrameCapturedNum());
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_SCALE_INDEX, scale);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_TOTAL_SCALE,
                                MFLL_PYRAMID_SIZE);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_SW_DS_MODE, 0);
    mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

    mtk::isphal::IspTuningControl tuningControl = {
      stage : NSIspTuning::EStage_Default,
      action : NSIspTuning::EAction_Capture,
      update_mode : mtk::isphal::kIspUpdateModeAuto
    };

    switch (scale) {
      case 0:
        tuningControl.stage = NSIspTuning::EStage_MSBLD_F0;
        break;
      case 1:
        tuningControl.stage = NSIspTuning::EStage_MSBLD_F1;
        break;
      case 2:
        tuningControl.stage = NSIspTuning::EStage_MSBLD_F2;
        break;
      case 3:
        tuningControl.stage = NSIspTuning::EStage_MSBLD_F3;
        break;
      case 4:
        tuningControl.stage = NSIspTuning::EStage_MSBLD_F4;
        break;
      case 5:
        tuningControl.stage = NSIspTuning::EStage_MSBLD_F5;
        break;
      case 6:
        tuningControl.stage = NSIspTuning::EStage_MSBLD_F6;
        break;
      default:
        mfllLogE("%s: scale:%d is out of default", __FUNCTION__, scale);
        break;
    }
    mfllLogD3("%s: scale:%d, tuningControl.stage:%d", __FUNCTION__, scale,
              tuningControl.stage);

    // [in] P2 statistics buffer
    mtk::isphal::IspTuningStatisticsP2 tuningStat;
    // [out] P2 meta tuning buffer
    mtk::isphal::IspTuningBufferP2 tuningOut;
    MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
    mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                   imgSysMetaSize, 0);

    std::string name = "MSBLD_F" + std::to_string(scale) + "_tuning";
    bufTuningBlend[scale] = mcam::IImageBufferAllocator::alloc(
        MFLL_LOG_KEYWORD, name.c_str(), imgParam);
    bufTuningBlend[scale]->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
    {
      tuningOut.p2_meta_buffer = ToIspHalBuffer(bufTuningBlend[scale].get());
      tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(input_ref), 0);
      if (scale == MFLL_MSBLD_STAGE_MAX)
        tuningOut.out_image.push_back(
            std::make_pair(ToIspHalImageBuffer(difference), 0));
      else
        tuningOut.out_image.push_back(
            std::make_pair(ToIspHalImageBuffer(out[scale]), 0));
    }
    // set cropinfo according to p1 processing
    tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

    mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
    mtk_halisp_metaset* outMetaPtr = &outMetaSet;

    mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
              __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
    mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
              __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
    mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
              outMetaPtr->appMeta, outMetaPtr->halMeta);

    m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet,
                                   tuningControl, tuningStat, tuningOut,
                                   outMetaPtr);
    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
      inInfo.mBuffer = bufTuningBlend[scale];
      fparam.mvIn.push_back(inInfo);
    }
    PRINT_SCALE_BUFFER_INFO_D3(bufTuningBlend[scale], "bufTuningBlend", scale);

    pImgParams->mvFrameParams.push_back(fparam);
  }
  PRINT_IMGPARAM_INFO(pImgParams);

  if ((reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable ||
       reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_nr ||
       reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_ee)
      && m_blendCount == 1) {
    getAISegResult();
  }

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_msbldCookie[index], "DIP(MSBLD)");

  CAT_LOGD("[CAT][MFNR] EStage_MSBLD_F0:1");
  CAT_LOGD("[CAT][MFNR] EStage_MSBLD_F1:1");
  CAT_LOGD("[CAT][MFNR] EStage_MSBLD_F2:1");
  CAT_LOGD("[CAT][MFNR] EStage_MSBLD_F3:1");
  CAT_LOGD("[CAT][MFNR] EStage_MSBLD_F4:1");
  CAT_LOGD("[CAT][MFNR] EStage_MSBLD_F5:1");
  CAT_LOGD("[CAT][MFNR] EStage_MSBLD_F6:1");

  for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
    bufTuningBlend[scale]->unlockBuf(MFLL_LOG_KEYWORD);
  }

  m_blendCount++;

lbExit:

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return err;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::after(int index,
                            vector<mcam::IImageBuffer*>& base,
                            vector<mcam::IImageBuffer*>& ref,
                            vector<mcam::IImageBuffer*>& out,
                            vector<mcam::IImageBuffer*>& wt_in,
                            vector<mcam::IImageBuffer*>& wt_out,
                            vector<mcam::IImageBuffer*>& vb,
                            vector<mcam::IImageBuffer*>& tnr_in,
                            vector<mcam::IImageBuffer*>& tnr_out,
                            vector<mcam::IImageBuffer*>& motion,
                            mcam::IImageBuffer* difference,
                            mcam::IImageBuffer* conf,
                            mcam::IImageBuffer* tncso,
                            mcam::IImageBuffer* thumbnail,
                            mcam::IImageBuffer* output2,
                            const MRect& output_crop,
                            const uint32_t output_transform,
                            const MRect& thumbnail_crop,
                            const uint32_t thumbnail_transform,
                            const MRect& output2_crop,
                            const uint32_t output2_transform) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  if (m_pOdtUtils->is_enable()) {
    loadBlendImage(base, ref, out, wt_in, vb, tnr_in, motion, difference, conf);
  } else {
    mfllLogD3("IOdtUtils is not enable");
  }

  std::shared_ptr<mcam::IImageBuffer> bufTuningAfter[MFLL_PYRAMID_SIZE] = {
      nullptr};

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie = reinterpret_cast<MVOID*>(&m_msbldCookie[index]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  mfllLogD3("%s: frameNum(%d) requestNo(%d) uniqueKey(%d)", __FUNCTION__,
            frameNum, requestNo, uniqueKey);

  for (int scale = MFLL_MSBLD_STAGE_MAX; scale >= 0; scale--) {
    FrameParams fparam;

    fillNDDInfo(fparam, index, scale);

    fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

    {
      ImgExtraParam extraParam;
      extraParam.mID =
          NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_DIP_MULTISCALE_INFO;
      extraParam.mData.mMutiScaleInfo.mScaleRatio =
          NSCam::NSImgStream::IMG_MULTI_SCALE_DOWN2;
      extraParam.mData.mMutiScaleInfo.mScaleIdx = scale;
      extraParam.mData.mMutiScaleInfo.mScaleTotal = MFLL_PYRAMID_SIZE;
      fparam.mvExtraParam.push_back(extraParam);
      mfllLogD3("%s: ScaleRatio:%d ScaleIdx:%d, ScaleTotal:%d", __FUNCTION__,
                extraParam.mData.mMutiScaleInfo.mScaleRatio,
                extraParam.mData.mMutiScaleInfo.mScaleIdx,
                extraParam.mData.mMutiScaleInfo.mScaleTotal);
    }
    {
      ImgExtraParam extraParam;
      extraParam.mID = NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_MVFRAME_INFO;
      int width = 0, height = 0;
      m_pCore->getBlendFrameSize(width, height);
      MSize qyuvSize = m_pCore->calQYuvSize(MSize(width, height));

      extraParam.mData.mMVFrameInfo.mF0Width = width;
      extraParam.mData.mMVFrameInfo.mF0Height = height;
      extraParam.mData.mMVFrameInfo.mME0Width = qyuvSize.w;
      extraParam.mData.mMVFrameInfo.mME0Height = qyuvSize.h;
      extraParam.mData.mMVFrameInfo.mConfScaleRatio = 8;

      fparam.mvExtraParam.push_back(extraParam);
      mfllLogD3(
          "%s: F0Width:%d, F0Height:%d, ME0Width:%d, ME0Height:%d, "
          "ConfScaleRatio:%d",
          __FUNCTION__, extraParam.mData.mMVFrameInfo.mF0Width,
          extraParam.mData.mMVFrameInfo.mF0Height,
          extraParam.mData.mMVFrameInfo.mME0Width,
          extraParam.mData.mMVFrameInfo.mME0Height,
          extraParam.mData.mMVFrameInfo.mConfScaleRatio);
    }
    if (scale == 0) {
      ImgExtraParam extraParam;
      extraParam.mID = NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO;
      extraParam.mData.mPQPortInfo.mWdmaoPQIdx =
          static_cast<MUINT32>(MfllMfb_Imp::WDMAO_SID);
      extraParam.mData.mPQPortInfo.mWdmaoUserString = EIGHTCC("After").u64();
      extraParam.mData.mPQPortInfo.mWrotoPQIdx =
          static_cast<MUINT32>(MfllMfb_Imp::WROTO_SID);
      extraParam.mData.mPQPortInfo.mWrotoUserString = EIGHTCC("After").u64();
      fparam.mvExtraParam.push_back(extraParam);
      mfllLogD3("%s: WdmaoPQIdx:%d, WrotoPQIdx:%d", __FUNCTION__,
                extraParam.mData.mPQPortInfo.mWdmaoPQIdx,
                extraParam.mData.mPQPortInfo.mWrotoPQIdx);
    }

    // set input buffer info
    mcam::IImageBuffer* input_base = base[scale];
    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_VIPI;
      inInfo.mBuffer = input_base->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_SCALE_BUFFER_INFO_D3(input_base, "input_base", scale);
    }
    mcam::IImageBuffer* input_ref = ref[scale];
    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMGI;
      inInfo.mBuffer = input_ref->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_SCALE_BUFFER_INFO_D3(input_ref, "input_ref", scale);
    }
    {
      mcam::IImageBuffer* input_tnrsi = nullptr;
      if (MFLL_UNLIKELY(m_perstage_odt > 0)) {
        input_tnrsi = tnr_in[scale];
        mfllLogD3("%s: per-stage ODT, use tnr_in[%d] as tnrsi", __FUNCTION__,
                  scale);
      } else {
        input_tnrsi = scale == MFLL_MSBLD_STAGE_MAX
                          ? tnr_in[MFLL_MSBLD_STAGE_MAX]
                          : tnr_out[MFLL_MSBLD_STAGE_MAX];
      }
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRSI;
      inInfo.mBuffer = input_tnrsi->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_SCALE_BUFFER_INFO_D3(input_tnrsi, "input_tnrsi", scale);
    }

    if (scale < MFLL_MSBLD_STAGE_MAX) {
      {
        mcam::IImageBuffer* input_rec_dsi = nullptr;
        if (MFLL_UNLIKELY(m_perstage_odt > 1)) {
          input_rec_dsi = reinterpret_cast<mcam::IImageBuffer*>(
              m_pCore
                  ->retrievePyramidBuffer(MfllBuffer_RECI, m_blendCount,
                                          scale + 1)
                  .get()
                  ->getImageBuffer());
          mfllLogD3("%s: use reci buf:%p for per-stage ODT", __FUNCTION__,
                    reinterpret_cast<void*>(input_rec_dsi->getBufVA(0)));
        } else {
          input_rec_dsi = scale == (MFLL_MSBLD_STAGE_MAX - 1)
                              ? base[MFLL_MSBLD_STAGE_MAX]
                              : out[scale + 1];
        }

        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_REC_DSI;
        inInfo.mBuffer = input_rec_dsi->getPtr();
        setCropInfo(inInfo, MRect(MPoint(0, 0), input_rec_dsi->getImgSize()));
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_rec_dsi, "input_rec_dsi", scale);
      }
      {
        mcam::IImageBuffer* input_tnrci = conf;
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRCI;
        inInfo.mBuffer = input_tnrci->getPtr();
        setCropInfo(inInfo, MRect(MPoint(0, 0), input_tnrci->getImgSize()));
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrci, "input_tnrci", scale);
      }
      {
        mcam::IImageBuffer* input_tnrwi = wt_in[scale];
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRWI;
        inInfo.mBuffer = input_tnrwi->getPtr();
        setCropInfo(inInfo, MRect(MPoint(0, 0), input_tnrwi->getImgSize()));
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrwi, "input_tnrwi", scale);
      }
      {
        mcam::IImageBuffer* input_tnrvbi = vb[scale];
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRVBI;
        inInfo.mBuffer = input_tnrvbi->getPtr();
        setCropInfo(inInfo, MRect(MPoint(0, 0), input_tnrvbi->getImgSize()));
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrvbi, "input_tnrvbi", scale);
      }
      {
        mcam::IImageBuffer* input_tnrlfdi = difference;
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRLFDI;
        inInfo.mBuffer = input_tnrlfdi->getPtr();
        setCropInfo(inInfo, MRect(MPoint(0, 0), input_tnrlfdi->getImgSize()));
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrlfdi, "input_tnrlfdi", scale);
      }

      if (scale < MFLL_MSBLD_STAGE_MAX - 1) {
        {
          mcam::IImageBuffer* input_tnrmi = motion[scale + 1];
          PortInfo inInfo;
          inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRMI;
          inInfo.mBuffer = input_tnrmi->getPtr();
          setCropInfo(inInfo, MRect(MPoint(0, 0), input_tnrmi->getImgSize()));
          inInfo.mResizeInfo.mResizeRatio =
              NSCam::NSImgStream::IMG_RESIZE_DOWN2;
          fparam.mvIn.push_back(inInfo);
          PRINT_SCALE_BUFFER_INFO_D3(input_tnrmi, "input_tnrmi", scale);
        }
      }
    }

    // set output buffer info
    if (scale < MFLL_MSBLD_STAGE_MAX) {
      {
        mcam::IImageBuffer* output_blended = out[scale];
        PortInfo outInfo;
        outInfo.mPortIdx = scale ? NSCam::NSImgStream::IMG_PORT_IMG3O
                                 : NSCam::NSImgStream::IMG_PORT_WDMAO;
        outInfo.mBuffer = output_blended->getPtr();
        outInfo.mSrcCrop.CropX = scale ? 0 : output_crop.p.x;
        outInfo.mSrcCrop.CropY = scale ? 0 : output_crop.p.y;
        outInfo.mSrcCrop.CropW =
            scale ? output_blended->getImgSize().w : output_crop.s.w;
        outInfo.mSrcCrop.CropH =
            scale ? output_blended->getImgSize().h : output_crop.s.h;
        if (scale == 0)
          outInfo.mTransform = output_transform;

        fparam.mvOut.push_back(outInfo);
        PRINT_SCALE_BUFFER_INFO_D3(output_blended, "output_blended", scale);
      }
      {
        mcam::IImageBuffer* output_tnrwo = wt_out[scale];
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRWO;
        outInfo.mBuffer = output_tnrwo->getPtr();
        setCropInfo(outInfo, MRect(MPoint(0, 0), output_tnrwo->getImgSize()));
        outInfo.mResizeInfo.mResizeRatio =
            NSCam::NSImgStream::IMG_RESIZE_ANYRATIO;
        fparam.mvOut.push_back(outInfo);
        PRINT_SCALE_BUFFER_INFO_D3(output_tnrwo, "output_tnrwo", scale);
      }
      if (scale > 0) {
        mcam::IImageBuffer* output_tnrmo = motion[scale];
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRMO;
        outInfo.mBuffer = output_tnrmo->getPtr();
        setCropInfo(outInfo, MRect(MPoint(0, 0), output_tnrmo->getImgSize()));
        fparam.mvOut.push_back(outInfo);
        PRINT_SCALE_BUFFER_INFO_D3(output_tnrmo, "output_tnrmo", scale);
      }
      if (scale == 0) {
        if (m_pMixDebugBuffer != nullptr) {
          mcam::IImageBuffer* after_debug =
              reinterpret_cast<mcam::IImageBuffer*>(
                  m_pMixDebugBuffer->getImageBuffer());
          PortInfo outInfo;
          outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMG3O;
          outInfo.mBuffer = after_debug->getPtr();
          setCropInfo(outInfo, MRect(MPoint(0, 0), after_debug->getImgSize()));
          fparam.mvOut.push_back(outInfo);
          PRINT_SCALE_BUFFER_INFO_D3(after_debug, "after_debug", scale);
        }
        if (thumbnail != nullptr && output2 == nullptr) {
          PortInfo outInfo;
          outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_WROTO;
          outInfo.mBuffer = thumbnail->getPtr();
          setCropInfo(outInfo, MRect(thumbnail_crop.p, thumbnail_crop.s));
          outInfo.mTransform = thumbnail_transform;
          fparam.mvOut.push_back(outInfo);
          PRINT_BUFFER_INFO_D3(thumbnail, "thumbnail");
        } else if (output2 != nullptr) {
          {
            PortInfo outInfo;
            outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_WROTO;
            outInfo.mBuffer = output2->getPtr();
            setCropInfo(outInfo, MRect(output2_crop.p, output2_crop.s));
            outInfo.mTransform = output2_transform;
            fparam.mvOut.push_back(outInfo);
            PRINT_BUFFER_INFO_D3(output2, "output2");
          }
          if (thumbnail != nullptr) {
            PortInfo outInfo;
            outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMG2O;
            outInfo.mBuffer = thumbnail->getPtr();
            setCropInfo(outInfo, MRect(thumbnail_crop.p, thumbnail_crop.s));
            fparam.mvOut.push_back(outInfo);
            PRINT_BUFFER_INFO_D3(thumbnail, "thumbnail");
          }
        }
      }
    }
    {
      mcam::IImageBuffer* output_tnrso = nullptr;
      if (MFLL_UNLIKELY(m_perstage_odt > 0)) {
        output_tnrso = tnr_in[scale];
        mfllLogD3("%s: per-stage ODT, use tnr_in[%d] as tnrso", __FUNCTION__,
                  scale);
      } else {
        output_tnrso = tnr_out[MFLL_MSBLD_STAGE_MAX];
      }
      PortInfo outInfo;
      outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRSO;
      outInfo.mBuffer = output_tnrso->getPtr();
      fparam.mvOut.push_back(outInfo);
      PRINT_SCALE_BUFFER_INFO_D3(output_tnrso, "output_tnrso", scale);
    }
    if (scale == MFLL_MSBLD_STAGE_MAX) {
      mcam::IImageBuffer* output_idi = difference;
      PortInfo outInfo;
      outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMG4O;
      outInfo.mBuffer = output_idi->getPtr();
      setCropInfo(outInfo, MRect(MPoint(0, 0), output_idi->getImgSize()));
      fparam.mvOut.push_back(outInfo);
      PRINT_SCALE_BUFFER_INFO_D3(output_idi, "output_idi", scale);
    }

    mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                      getHalMetaLocked(index));

    IMetadata appMeta, halMeta;  // special setting?
    MINT32 frameIdx = m_blendCount;
    mfllLogD("%s: blendcount:%d, frameIdx:%d", __FUNCTION__, m_blendCount,
             frameIdx);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_FRAME_INDEX, frameIdx);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_FRAME_TOTAL,
                                m_pCore->getFrameCapturedNum());
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_SCALE_INDEX, scale);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_TOTAL_SCALE,
                                MFLL_PYRAMID_SIZE);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_SW_DS_MODE, 0);
    mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

    if (scale == 0) {
      IMetadata::setEntry<MRect>(imgsysIMetaSet.halMeta,
                                 MTK_ISP_P2_TNC_CROP_INFO, output_crop);
      IMetadata::setEntry<MSize>(imgsysIMetaSet.halMeta,
                                 MTK_ISP_P2_TNC_TARGET_SIZE,
                                 base[scale]->getImgSize());
    }

    mtk::isphal::IspTuningControl tuningControl = {
      stage : NSIspTuning::EStage_Default,
      action : NSIspTuning::EAction_Capture,
      update_mode : mtk::isphal::kIspUpdateModeAuto
    };

    switch (scale) {
      case 0:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F0;
        break;
      case 1:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F1;
        break;
      case 2:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F2;
        break;
      case 3:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F3;
        break;
      case 4:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F4;
        break;
      case 5:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F5;
        break;
      case 6:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F6;
        break;
      default:
        mfllLogE("%s: scale:%d is out of default", __FUNCTION__, scale);
        break;
    }
    mfllLogD3("%s: scale:%d, tuningControl.stage:%d", __FUNCTION__, scale,
              tuningControl.stage);

    // [in] P2 statistics buffer
    mtk::isphal::IspTuningStatisticsP2 tuningStat;
    if (scale == 0) {
      tuningStat.imgsys_statistics = ToIspHalBuffer(tncso);

      if (reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_nr ||
          reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_ee) {
        if (m_blendCount <= 1) {
          mfllLogI("%s: blend count(%d) but enable NR/EE, getAISegResult now",
              __FUNCTION__, m_blendCount);
          getAISegResult();
        }
        mfllLogD3("%s: content-smart NR/EE enable, set buffer to isphal",
          __FUNCTION__);

        tuningStat.reserved[mtk::isphal::kISPExtBif_IN_AI_CAPTURE_INFO] =
          mtk::isphal::Buffer(reinterpret_cast<intptr_t>(&m_contentSmartInfo),
                              0, 0, sizeof(mtk::isphal::AiCaptureInfo));

        m_nrStrengthMapInfo.mapAddress = reinterpret_cast<uint8_t*>(
            m_pCore->retrieveBuffer(MfllBuffer_SNRCSI)->getVa());
        m_nrStrengthMapInfo.mapWidth = static_cast<uint32_t>(400);
        m_nrStrengthMapInfo.mapHeight = static_cast<uint32_t>(400);
        tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_AI_CS_SNR_MAP_INFO] =
          mtk::isphal::Buffer(reinterpret_cast<intptr_t>(&m_nrStrengthMapInfo),
                              0, 0, sizeof(mtk::isphal::AiStrengthMapInfo));

        m_eeStrengthMapInfo.mapAddress = reinterpret_cast<uint8_t*>(
              m_pCore->retrieveBuffer(MfllBuffer_EECSI)->getVa());
        m_eeStrengthMapInfo.mapWidth = static_cast<uint32_t>(400);
        m_eeStrengthMapInfo.mapHeight = static_cast<uint32_t>(400);
        tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_AI_CS_EE_MAP_INFO] =
          mtk::isphal::Buffer(reinterpret_cast<intptr_t>(&m_eeStrengthMapInfo),
                              0, 0, sizeof(mtk::isphal::AiStrengthMapInfo));
      }
    }
    // [out] P2 meta tuning buffer
    mtk::isphal::IspTuningBufferP2 tuningOut;
    MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
    mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                   imgSysMetaSize, 0);

    std::string name = "AFTER_F" + std::to_string(scale) + "_tuning";
    bufTuningAfter[scale] = mcam::IImageBufferAllocator::alloc(
        MFLL_LOG_KEYWORD, name.c_str(), imgParam);
    bufTuningAfter[scale]->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
    {
      tuningOut.p2_meta_buffer = ToIspHalBuffer(bufTuningAfter[scale].get());
      tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(input_ref), 0);
      if (scale == MFLL_MSBLD_STAGE_MAX)
        tuningOut.out_image.push_back(
            std::make_pair(ToIspHalImageBuffer(difference), 0));
      else
        tuningOut.out_image.push_back(
            std::make_pair(ToIspHalImageBuffer(out[scale]), 0));

      // TODO(MTK): need to use real crop info to set
      mtk::isphal::size cropSize = {
          .width = static_cast<uint32_t>(base[0]->getImgSize().w),
          .height = static_cast<uint32_t>(base[0]->getImgSize().h)};
      mtk::isphal::size outSize = {
          .width = static_cast<uint32_t>(out[0]->getImgSize().w),
          .height = static_cast<uint32_t>(out[0]->getImgSize().h)};

      mtk::isphal::PQInfo info = {.CropSize = cropSize,
                                  .OutSize = outSize,
                                  .serial_id = MfllMfb_Imp::WDMAO_SID,
                                  .ctrl = mtk::isphal::kIspPQControlModeAuto};
      tuningOut.pq_info.push_back(info);
      mfllLogD3("set PQInfo id(%d) crop(%dx%d) out(%dx%d)", info.serial_id,
                info.CropSize.width, info.CropSize.height, info.OutSize.width,
                info.OutSize.height);
    }
    // set cropinfo according to p1 processing
    tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

    mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
    mtk_halisp_metaset* outMetaPtr = &outMetaSet;

    mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
              __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
    mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
              __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
    mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
              outMetaPtr->appMeta, outMetaPtr->halMeta);

    m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet,
                                   tuningControl, tuningStat, tuningOut,
                                   outMetaPtr);
    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
      inInfo.mBuffer = bufTuningAfter[scale];
      fparam.mvIn.push_back(inInfo);
    }
    PRINT_SCALE_BUFFER_INFO_D3(bufTuningAfter[scale], "bufTuningAfter", scale);

    if (scale == 0 &&
        (reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_nr ||
         reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_ee)) {
      {
        mcam::IImageBuffer* input_snrcsi =
          reinterpret_cast<mcam::IImageBuffer*>(
            m_pCore->retrieveBuffer(MfllBuffer_SNRCSI)->getImageBuffer());
        input_snrcsi->syncCache();
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_SNRCSI;
        inInfo.mBuffer = input_snrcsi->getPtr();
        fparam.mvIn.push_back(inInfo);
        PRINT_BUFFER_INFO_D3(input_snrcsi, "input_snrcsi");
      }
      {
        mcam::IImageBuffer* input_eecsi = reinterpret_cast<mcam::IImageBuffer*>(
          m_pCore->retrieveBuffer(MfllBuffer_EECSI)->getImageBuffer());
        input_eecsi->syncCache();
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_EECSI;
        inInfo.mBuffer = input_eecsi->getPtr();
        fparam.mvIn.push_back(inInfo);
        PRINT_BUFFER_INFO_D3(input_eecsi, "input_eecsi");
      }
    }

    pImgParams->mvFrameParams.push_back(fparam);
  }
  PRINT_IMGPARAM_INFO(pImgParams);

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_msbldCookie[index], "DIP-PQ(AFTER)");

  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F0:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F1:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F2:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F3:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F4:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F5:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F6:1");

  for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
    bufTuningAfter[scale]->unlockBuf(MFLL_LOG_KEYWORD);
  }
  m_blendCount++;

lbExit:

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return err;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::after_AIcolor1(int index,
                            vector<mcam::IImageBuffer*>& base,
                            vector<mcam::IImageBuffer*>& ref,
                            vector<mcam::IImageBuffer*>& out,
                            vector<mcam::IImageBuffer*>& wt_in,
                            vector<mcam::IImageBuffer*>& wt_out,
                            vector<mcam::IImageBuffer*>& vb,
                            vector<mcam::IImageBuffer*>& tnr_in,
                            vector<mcam::IImageBuffer*>& tnr_out,
                            vector<mcam::IImageBuffer*>& motion,
                            mcam::IImageBuffer* difference,
                            mcam::IImageBuffer* conf,
                            mcam::IImageBuffer* tncso,
                            mcam::IImageBuffer* thumbnail,
                            mcam::IImageBuffer* output2,
                            const MRect& output_crop,
                            const uint32_t output_transform,
                            const MRect& thumbnail_crop,
                            const uint32_t thumbnail_transform,
                            const MRect& output2_crop,
                            const uint32_t output2_transform) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  if (m_pOdtUtils->is_enable()) {
    loadBlendImage(base, ref, out, wt_in, vb, tnr_in, motion, difference, conf);
  } else {
    mfllLogD3("IOdtUtils is not enable");
  }

  std::shared_ptr<mcam::IImageBuffer>
    bufTuningAfterColor1[MFLL_PYRAMID_SIZE] = {nullptr};

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie = reinterpret_cast<MVOID*>(&m_msbldCookie[index]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  mfllLogD3("%s: frameNum(%d) requestNo(%d) uniqueKey(%d)", __FUNCTION__,
            frameNum, requestNo, uniqueKey);

  for (int scale = MFLL_MSBLD_STAGE_MAX; scale >= 1; scale--) {
    FrameParams fparam;

    fillNDDInfo(fparam, index, scale);

    fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

    {
      ImgExtraParam extraParam;
      extraParam.mID =
          NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_DIP_MULTISCALE_INFO;
      extraParam.mData.mMutiScaleInfo.mScaleRatio =
          NSCam::NSImgStream::IMG_MULTI_SCALE_DOWN2;
      extraParam.mData.mMutiScaleInfo.mScaleIdx = scale;
      extraParam.mData.mMutiScaleInfo.mScaleTotal = MFLL_PYRAMID_SIZE;
      fparam.mvExtraParam.push_back(extraParam);
      mfllLogD3("%s: ScaleRatio:%d ScaleIdx:%d, ScaleTotal:%d", __FUNCTION__,
                extraParam.mData.mMutiScaleInfo.mScaleRatio,
                extraParam.mData.mMutiScaleInfo.mScaleIdx,
                extraParam.mData.mMutiScaleInfo.mScaleTotal);
    }
    {
      ImgExtraParam extraParam;
      extraParam.mID = NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_MVFRAME_INFO;
      int width = 0, height = 0;
      m_pCore->getBlendFrameSize(width, height);
      MSize qyuvSize = m_pCore->calQYuvSize(MSize(width, height));

      extraParam.mData.mMVFrameInfo.mF0Width = width;
      extraParam.mData.mMVFrameInfo.mF0Height = height;
      extraParam.mData.mMVFrameInfo.mME0Width = qyuvSize.w;
      extraParam.mData.mMVFrameInfo.mME0Height = qyuvSize.h;
      extraParam.mData.mMVFrameInfo.mConfScaleRatio = 8;

      fparam.mvExtraParam.push_back(extraParam);
      mfllLogD3(
          "%s: F0Width:%d, F0Height:%d, ME0Width:%d, ME0Height:%d, "
          "ConfScaleRatio:%d",
          __FUNCTION__, extraParam.mData.mMVFrameInfo.mF0Width,
          extraParam.mData.mMVFrameInfo.mF0Height,
          extraParam.mData.mMVFrameInfo.mME0Width,
          extraParam.mData.mMVFrameInfo.mME0Height,
          extraParam.mData.mMVFrameInfo.mConfScaleRatio);
    }

    // set input buffer info
    mcam::IImageBuffer* input_base = base[scale];
    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_VIPI;
      inInfo.mBuffer = input_base->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_SCALE_BUFFER_INFO_D3(input_base, "input_base", scale);
    }
    mcam::IImageBuffer* input_ref = ref[scale];
    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMGI;
      inInfo.mBuffer = input_ref->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_SCALE_BUFFER_INFO_D3(input_ref, "input_ref", scale);
    }
    {
      mcam::IImageBuffer* input_tnrsi = nullptr;
      if (MFLL_UNLIKELY(m_perstage_odt > 0)) {
        input_tnrsi = tnr_in[scale];
        mfllLogD3("%s: per-stage ODT, use tnr_in[%d] as tnrsi", __FUNCTION__,
                  scale);
      } else {
        input_tnrsi = scale == MFLL_MSBLD_STAGE_MAX
                          ? tnr_in[MFLL_MSBLD_STAGE_MAX]
                          : tnr_out[MFLL_MSBLD_STAGE_MAX];
      }
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRSI;
      inInfo.mBuffer = input_tnrsi->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_SCALE_BUFFER_INFO_D3(input_tnrsi, "input_tnrsi", scale);
    }

    if (scale < MFLL_MSBLD_STAGE_MAX) {
      {
        mcam::IImageBuffer* input_rec_dsi = nullptr;
        if (MFLL_UNLIKELY(m_perstage_odt > 1)) {
          input_rec_dsi = reinterpret_cast<mcam::IImageBuffer*>(
              m_pCore
                  ->retrievePyramidBuffer(MfllBuffer_RECI, m_blendCount,
                                          scale + 1)
                  .get()
                  ->getImageBuffer());
          mfllLogD3("%s: use reci buf:%p for per-stage ODT", __FUNCTION__,
                    reinterpret_cast<void*>(input_rec_dsi->getBufVA(0)));
        } else {
          input_rec_dsi = scale == (MFLL_MSBLD_STAGE_MAX - 1)
                              ? base[MFLL_MSBLD_STAGE_MAX]
                              : out[scale + 1];
        }

        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_REC_DSI;
        inInfo.mBuffer = input_rec_dsi->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_rec_dsi->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_rec_dsi->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_rec_dsi, "input_rec_dsi", scale);
      }
      {
        mcam::IImageBuffer* input_tnrci = conf;
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRCI;
        inInfo.mBuffer = input_tnrci->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_tnrci->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_tnrci->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrci, "input_tnrci", scale);
      }
      {
        mcam::IImageBuffer* input_tnrwi = wt_in[scale];
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRWI;
        inInfo.mBuffer = input_tnrwi->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_tnrwi->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_tnrwi->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrwi, "input_tnrwi", scale);
      }
      {
        mcam::IImageBuffer* input_tnrvbi = vb[scale];
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRVBI;
        inInfo.mBuffer = input_tnrvbi->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_tnrvbi->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_tnrvbi->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrvbi, "input_tnrvbi", scale);
      }
      {
        mcam::IImageBuffer* input_tnrlfdi = difference;
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRLFDI;
        inInfo.mBuffer = input_tnrlfdi->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_tnrlfdi->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_tnrlfdi->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
        fparam.mvIn.push_back(inInfo);
        PRINT_SCALE_BUFFER_INFO_D3(input_tnrlfdi, "input_tnrlfdi", scale);
      }

      if (scale < MFLL_MSBLD_STAGE_MAX - 1) {
        {
          mcam::IImageBuffer* input_tnrmi = motion[scale + 1];
          PortInfo inInfo;
          inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRMI;
          inInfo.mBuffer = input_tnrmi->getPtr();
          inInfo.mSrcCrop.CropX = 0;
          inInfo.mSrcCrop.CropY = 0;
          inInfo.mSrcCrop.CropW = input_tnrmi->getImgSize().w;
          inInfo.mSrcCrop.CropH = input_tnrmi->getImgSize().h;
          inInfo.mResizeInfo.mResizeRatio =
              NSCam::NSImgStream::IMG_RESIZE_DOWN2;
          fparam.mvIn.push_back(inInfo);
          PRINT_SCALE_BUFFER_INFO_D3(input_tnrmi, "input_tnrmi", scale);
        }
      }
    }

    // set output buffer info
    if (scale < MFLL_MSBLD_STAGE_MAX) {
      {
        mcam::IImageBuffer* output_blended = out[scale];
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMG3O;
        outInfo.mBuffer = output_blended->getPtr();
        outInfo.mSrcCrop.CropX = 0;
        outInfo.mSrcCrop.CropY = 0;
        outInfo.mSrcCrop.CropW = output_blended->getImgSize().w;
        outInfo.mSrcCrop.CropH = output_blended->getImgSize().h;

        fparam.mvOut.push_back(outInfo);
        PRINT_SCALE_BUFFER_INFO_D3(output_blended, "output_blended", scale);
      }
      {
        mcam::IImageBuffer* output_tnrwo = wt_out[scale];
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRWO;
        outInfo.mBuffer = output_tnrwo->getPtr();
        outInfo.mSrcCrop.CropX = 0;
        outInfo.mSrcCrop.CropY = 0;
        outInfo.mSrcCrop.CropW = output_tnrwo->getImgSize().w;
        outInfo.mSrcCrop.CropH = output_tnrwo->getImgSize().h;
        outInfo.mResizeInfo.mResizeRatio =
            NSCam::NSImgStream::IMG_RESIZE_ANYRATIO;
        fparam.mvOut.push_back(outInfo);
        PRINT_SCALE_BUFFER_INFO_D3(output_tnrwo, "output_tnrwo", scale);
      }
      {
        mcam::IImageBuffer* output_tnrmo = motion[scale];
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRMO;
        outInfo.mBuffer = output_tnrmo->getPtr();
        outInfo.mSrcCrop.CropX = 0;
        outInfo.mSrcCrop.CropY = 0;
        outInfo.mSrcCrop.CropW = output_tnrmo->getImgSize().w;
        outInfo.mSrcCrop.CropH = output_tnrmo->getImgSize().h;
        fparam.mvOut.push_back(outInfo);
        PRINT_SCALE_BUFFER_INFO_D3(output_tnrmo, "output_tnrmo", scale);
      }
    }
    {
      mcam::IImageBuffer* output_tnrso = nullptr;
      if (MFLL_UNLIKELY(m_perstage_odt > 0)) {
        output_tnrso = tnr_in[scale];
        mfllLogD3("%s: per-stage ODT, use tnr_in[%d] as tnrso", __FUNCTION__,
                  scale);
      } else {
        output_tnrso = tnr_out[MFLL_MSBLD_STAGE_MAX];
      }
      PortInfo outInfo;
      outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRSO;
      outInfo.mBuffer = output_tnrso->getPtr();
      fparam.mvOut.push_back(outInfo);
      PRINT_SCALE_BUFFER_INFO_D3(output_tnrso, "output_tnrso", scale);
    }
    if (scale == MFLL_MSBLD_STAGE_MAX) {
      mcam::IImageBuffer* output_idi = difference;
      PortInfo outInfo;
      outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMG4O;
      outInfo.mBuffer = output_idi->getPtr();
      outInfo.mSrcCrop.CropX = 0;
      outInfo.mSrcCrop.CropY = 0;
      outInfo.mSrcCrop.CropW = output_idi->getImgSize().w;
      outInfo.mSrcCrop.CropH = output_idi->getImgSize().h;
      fparam.mvOut.push_back(outInfo);
      PRINT_SCALE_BUFFER_INFO_D3(output_idi, "output_idi", scale);
    }

    if (scale == 1) {
      {
        if (m_blendCount <= 1) {
          mfllLogI("%s: blend count(%d) but in aicolor after stage"
            ", getAISegResult now", __FUNCTION__, m_blendCount);
          getAISegResult();
        }
        mcam::IImageBuffer* input_csmcsi =
          reinterpret_cast<mcam::IImageBuffer*>(
            m_pCore->retrieveBuffer(MfllBuffer_CSMCSI)->getImageBuffer());
        PortInfo inInfo;
        inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_CSMCSI;
        inInfo.mBuffer = input_csmcsi->getPtr();
        inInfo.mSrcCrop.CropX = 0;
        inInfo.mSrcCrop.CropY = 0;
        inInfo.mSrcCrop.CropW = input_csmcsi->getImgSize().w;
        inInfo.mSrcCrop.CropH = input_csmcsi->getImgSize().h;
        inInfo.mResizeInfo.mResizeRatio =
            NSCam::NSImgStream::IMG_RESIZE_ANYRATIO;
        fparam.mvIn.push_back(inInfo);
        PRINT_BUFFER_INFO_D3(input_csmcsi, "input_csmcsi");
      }
      {
        mcam::IImageBuffer* output_csmcso =
          reinterpret_cast<mcam::IImageBuffer*>(
            m_pCore->retrieveBuffer(MfllBuffer_CSMCSO)->getImageBuffer());
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_CSMCSO;
        outInfo.mBuffer = output_csmcso->getPtr();
        fparam.mvOut.push_back(outInfo);
        PRINT_BUFFER_INFO_D3(output_csmcso, "output_csmcso");
      }
    }

    mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                      getHalMetaLocked(index));

    IMetadata appMeta, halMeta;  // special setting?
    MINT32 frameIdx = m_blendCount;
    mfllLogD("%s: blendcount:%d, frameIdx:%d", __FUNCTION__, m_blendCount,
             frameIdx);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_FRAME_INDEX, frameIdx);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_FRAME_TOTAL,
                                m_pCore->getFrameCapturedNum());
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_SCALE_INDEX, scale);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_TOTAL_SCALE,
                                MFLL_PYRAMID_SIZE);
    IMetadata::setEntry<MINT32>(&halMeta, MTK_SW_DS_MODE, 0);
    mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

    if (scale == 1) {
      IMetadata::setEntry<MRect>(imgsysIMetaSet.halMeta,
                                 MTK_ISP_P2_TNC_CROP_INFO, output_crop);
      // set F0, F1 target size for aicolor flow
      IMetadata::IEntry entry(MTK_ISP_P2_TNC_TARGET_SIZE);
      entry.push_back(base[0]->getImgSize(), NSCam::Type2Type<MSize>());
      entry.push_back(base[1]->getImgSize(), NSCam::Type2Type<MSize>());
      imgsysIMetaSet.halMeta->update(MTK_ISP_P2_TNC_TARGET_SIZE, entry);
    }

    mtk::isphal::IspTuningControl tuningControl = {
      stage : NSIspTuning::EStage_Default,
      action : NSIspTuning::EAction_Capture,
      update_mode : mtk::isphal::kIspUpdateModeAuto
    };

    switch (scale) {
      case 1:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_CSMCS_F1;
        break;
      case 2:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F2;
        break;
      case 3:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F3;
        break;
      case 4:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F4;
        break;
      case 5:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F5;
        break;
      case 6:
        tuningControl.stage = NSIspTuning::EStage_AFBLD_F6;
        break;
      default:
        mfllLogE("%s: scale:%d is out of default", __FUNCTION__, scale);
        break;
    }
    mfllLogD3("%s: scale:%d, tuningControl.stage:%d", __FUNCTION__, scale,
              tuningControl.stage);

    // [in] P2 statistics buffer
    mtk::isphal::IspTuningStatisticsP2 tuningStat;

    // [out] P2 meta tuning buffer
    if (scale == 1) {
      tuningStat.imgsys_statistics = ToIspHalBuffer(tncso);

      tuningStat.reserved[mtk::isphal::kISPExtBif_IN_AI_CAPTURE_INFO] =
        mtk::isphal::Buffer(
                  reinterpret_cast<intptr_t>(&m_aiColorInfo),
                  0, 0, sizeof(mtk::isphal::AiCaptureInfo));

      tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_CSMCI] =
        ToIspHalBuffer(reinterpret_cast<mcam::IImageBuffer*>(
          m_pCore->retrieveBuffer(MfllBuffer_CSMCI).get()->getImageBuffer()));
    }
    mtk::isphal::IspTuningBufferP2 tuningOut;
    MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
    mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                   imgSysMetaSize, 0);

    std::string name = "AFTER_F" + std::to_string(scale) + "_tuning";
    bufTuningAfterColor1[scale] = mcam::IImageBufferAllocator::alloc(
        MFLL_LOG_KEYWORD, name.c_str(), imgParam);
    bufTuningAfterColor1[scale]->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
    {
      tuningOut.p2_meta_buffer =
        ToIspHalBuffer(bufTuningAfterColor1[scale].get());
      tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(input_ref), 0);
      if (scale == MFLL_MSBLD_STAGE_MAX)
        tuningOut.out_image.push_back(
            std::make_pair(ToIspHalImageBuffer(difference), 0));
      else
        tuningOut.out_image.push_back(
            std::make_pair(ToIspHalImageBuffer(out[scale]), 0));

      // TODO(MTK): need to use real crop info to set
      mtk::isphal::size cropSize = {
          .width = static_cast<uint32_t>(base[0]->getImgSize().w),
          .height = static_cast<uint32_t>(base[0]->getImgSize().h)};
      mtk::isphal::size outSize = {
          .width = static_cast<uint32_t>(out[0]->getImgSize().w),
          .height = static_cast<uint32_t>(out[0]->getImgSize().h)};

      mtk::isphal::PQInfo info = {.CropSize = cropSize,
                                  .OutSize = outSize,
                                  .serial_id = MfllMfb_Imp::WDMAO_SID,
                                  .ctrl = mtk::isphal::kIspPQControlModeAuto};
      tuningOut.pq_info.push_back(info);
      mfllLogD3("set PQInfo id(%d) crop(%dx%d) out(%dx%d)", info.serial_id,
                info.CropSize.width, info.CropSize.height, info.OutSize.width,
                info.OutSize.height);
    }
    // set cropinfo according to p1 processing
    tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

    mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
    mtk_halisp_metaset* outMetaPtr = &outMetaSet;

    mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
              __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
    mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
              __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
    mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
              outMetaPtr->appMeta, outMetaPtr->halMeta);

    m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet,
                                   tuningControl, tuningStat, tuningOut,
                                   outMetaPtr);
    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
      inInfo.mBuffer = bufTuningAfterColor1[scale];
      fparam.mvIn.push_back(inInfo);
    }
    PRINT_SCALE_BUFFER_INFO_D3(bufTuningAfterColor1[scale],
        "bufTuningAfterColor1", scale);

    pImgParams->mvFrameParams.push_back(fparam);
  }
  PRINT_IMGPARAM_INFO(pImgParams);

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_msbldCookie[index], "DIP(AFTER color1)");

  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F1:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F2:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F3:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F4:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F5:1");
  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F6:1");

  for (int scale = 1; scale < MFLL_PYRAMID_SIZE; scale++) {
    bufTuningAfterColor1[scale]->unlockBuf(MFLL_LOG_KEYWORD);
  }

lbExit:

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return err;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::after_AIcolor2(int index,
                            vector<mcam::IImageBuffer*>& base,
                            vector<mcam::IImageBuffer*>& ref,
                            vector<mcam::IImageBuffer*>& out,
                            vector<mcam::IImageBuffer*>& wt_in,
                            vector<mcam::IImageBuffer*>& wt_out,
                            vector<mcam::IImageBuffer*>& vb,
                            vector<mcam::IImageBuffer*>& tnr_in,
                            vector<mcam::IImageBuffer*>& tnr_out,
                            vector<mcam::IImageBuffer*>& motion,
                            mcam::IImageBuffer* difference,
                            mcam::IImageBuffer* conf,
                            mcam::IImageBuffer* tncso,
                            mcam::IImageBuffer* thumbnail,
                            mcam::IImageBuffer* output2,
                            const MRect& output_crop,
                            const uint32_t output_transform,
                            const MRect& thumbnail_crop,
                            const uint32_t thumbnail_transform,
                            const MRect& output2_crop,
                            const uint32_t output2_transform) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  std::shared_ptr<mcam::IImageBuffer> bufTuningAfterColor2 = nullptr;

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie = reinterpret_cast<MVOID*>(&m_msbldCookie[index + 1]);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  mfllLogD3("%s: frameNum(%d) requestNo(%d) uniqueKey(%d)", __FUNCTION__,
            frameNum, requestNo, uniqueKey);

  int scale = 0;
  FrameParams fparam;

  fillNDDInfo(fparam, index, scale);

  fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

  {
    ImgExtraParam extraParam;
    extraParam.mID =
        NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_DIP_MULTISCALE_INFO;
    extraParam.mData.mMutiScaleInfo.mScaleRatio =
        NSCam::NSImgStream::IMG_MULTI_SCALE_DOWN2;
    extraParam.mData.mMutiScaleInfo.mScaleIdx = scale;
    extraParam.mData.mMutiScaleInfo.mScaleTotal = MFLL_PYRAMID_SIZE;
    fparam.mvExtraParam.push_back(extraParam);
    mfllLogD3("%s: ScaleRatio:%d ScaleIdx:%d, ScaleTotal:%d", __FUNCTION__,
              extraParam.mData.mMutiScaleInfo.mScaleRatio,
              extraParam.mData.mMutiScaleInfo.mScaleIdx,
              extraParam.mData.mMutiScaleInfo.mScaleTotal);
  }
  {
    ImgExtraParam extraParam;
    extraParam.mID = NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_MVFRAME_INFO;
    int width = 0, height = 0;
    m_pCore->getBlendFrameSize(width, height);
    MSize qyuvSize = m_pCore->calQYuvSize(MSize(width, height));

    extraParam.mData.mMVFrameInfo.mF0Width = width;
    extraParam.mData.mMVFrameInfo.mF0Height = height;
    extraParam.mData.mMVFrameInfo.mME0Width = qyuvSize.w;
    extraParam.mData.mMVFrameInfo.mME0Height = qyuvSize.h;
    extraParam.mData.mMVFrameInfo.mConfScaleRatio = 8;

    fparam.mvExtraParam.push_back(extraParam);
    mfllLogD3(
        "%s: F0Width:%d, F0Height:%d, ME0Width:%d, ME0Height:%d, "
        "ConfScaleRatio:%d",
        __FUNCTION__, extraParam.mData.mMVFrameInfo.mF0Width,
        extraParam.mData.mMVFrameInfo.mF0Height,
        extraParam.mData.mMVFrameInfo.mME0Width,
        extraParam.mData.mMVFrameInfo.mME0Height,
        extraParam.mData.mMVFrameInfo.mConfScaleRatio);
  }
  {
    ImgExtraParam extraParam;
    extraParam.mID = NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO;
    extraParam.mData.mPQPortInfo.mWdmaoPQIdx =
        static_cast<MUINT32>(MfllMfb_Imp::WDMAO_SID);
    extraParam.mData.mPQPortInfo.mWdmaoUserString = EIGHTCC("After").u64();
    extraParam.mData.mPQPortInfo.mWrotoPQIdx =
        static_cast<MUINT32>(MfllMfb_Imp::WROTO_SID);
    extraParam.mData.mPQPortInfo.mWrotoUserString = EIGHTCC("After").u64();
    fparam.mvExtraParam.push_back(extraParam);
    mfllLogD3("%s: WdmaoPQIdx:%d, WrotoPQIdx:%d", __FUNCTION__,
              extraParam.mData.mPQPortInfo.mWdmaoPQIdx,
              extraParam.mData.mPQPortInfo.mWrotoPQIdx);
  }

  // set input buffer info
  mcam::IImageBuffer* input_base = base[scale];
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_VIPI;
    inInfo.mBuffer = input_base->getPtr();
    fparam.mvIn.push_back(inInfo);
    PRINT_SCALE_BUFFER_INFO_D3(input_base, "input_base", scale);
  }
  mcam::IImageBuffer* input_ref = ref[scale];
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMGI;
    inInfo.mBuffer = input_ref->getPtr();
    fparam.mvIn.push_back(inInfo);
    PRINT_SCALE_BUFFER_INFO_D3(input_ref, "input_ref", scale);
  }
  {
    mcam::IImageBuffer* input_tnrsi = nullptr;
    if (MFLL_UNLIKELY(m_perstage_odt > 0)) {
      input_tnrsi = tnr_in[scale];
      mfllLogD3("%s: per-stage ODT, use tnr_in[%d] as tnrsi", __FUNCTION__,
                scale);
    } else {
      input_tnrsi = tnr_out[MFLL_MSBLD_STAGE_MAX];
    }
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRSI;
    inInfo.mBuffer = input_tnrsi->getPtr();
    fparam.mvIn.push_back(inInfo);
    PRINT_SCALE_BUFFER_INFO_D3(input_tnrsi, "input_tnrsi", scale);
  }
  {
    mcam::IImageBuffer* input_rec_dsi = nullptr;
    if (MFLL_UNLIKELY(m_perstage_odt > 1)) {
      input_rec_dsi = reinterpret_cast<mcam::IImageBuffer*>(
          m_pCore
              ->retrievePyramidBuffer(MfllBuffer_RECI, m_blendCount,
                                      scale + 1)
              .get()
              ->getImageBuffer());
      mfllLogD3("%s: use reci buf:%p for per-stage ODT", __FUNCTION__,
                reinterpret_cast<void*>(input_rec_dsi->getBufVA(0)));
    } else {
      input_rec_dsi = out[scale + 1];
    }

    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_REC_DSI;
    inInfo.mBuffer = input_rec_dsi->getPtr();
    inInfo.mSrcCrop.CropX = 0;
    inInfo.mSrcCrop.CropY = 0;
    inInfo.mSrcCrop.CropW = input_rec_dsi->getImgSize().w;
    inInfo.mSrcCrop.CropH = input_rec_dsi->getImgSize().h;
    inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvIn.push_back(inInfo);
    PRINT_SCALE_BUFFER_INFO_D3(input_rec_dsi, "input_rec_dsi", scale);
  }
  {
    mcam::IImageBuffer* input_tnrci = conf;
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRCI;
    inInfo.mBuffer = input_tnrci->getPtr();
    inInfo.mSrcCrop.CropX = 0;
    inInfo.mSrcCrop.CropY = 0;
    inInfo.mSrcCrop.CropW = input_tnrci->getImgSize().w;
    inInfo.mSrcCrop.CropH = input_tnrci->getImgSize().h;
    inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvIn.push_back(inInfo);
    PRINT_SCALE_BUFFER_INFO_D3(input_tnrci, "input_tnrci", scale);
  }
  {
    mcam::IImageBuffer* input_tnrwi = wt_in[scale];
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRWI;
    inInfo.mBuffer = input_tnrwi->getPtr();
    inInfo.mSrcCrop.CropX = 0;
    inInfo.mSrcCrop.CropY = 0;
    inInfo.mSrcCrop.CropW = input_tnrwi->getImgSize().w;
    inInfo.mSrcCrop.CropH = input_tnrwi->getImgSize().h;
    inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvIn.push_back(inInfo);
    PRINT_SCALE_BUFFER_INFO_D3(input_tnrwi, "input_tnrwi", scale);
  }
  {
    mcam::IImageBuffer* input_tnrvbi = vb[scale];
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRVBI;
    inInfo.mBuffer = input_tnrvbi->getPtr();
    inInfo.mSrcCrop.CropX = 0;
    inInfo.mSrcCrop.CropY = 0;
    inInfo.mSrcCrop.CropW = input_tnrvbi->getImgSize().w;
    inInfo.mSrcCrop.CropH = input_tnrvbi->getImgSize().h;
    inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvIn.push_back(inInfo);
    PRINT_SCALE_BUFFER_INFO_D3(input_tnrvbi, "input_tnrvbi", scale);
  }
  {
    mcam::IImageBuffer* input_tnrlfdi = difference;
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRLFDI;
    inInfo.mBuffer = input_tnrlfdi->getPtr();
    inInfo.mSrcCrop.CropX = 0;
    inInfo.mSrcCrop.CropY = 0;
    inInfo.mSrcCrop.CropW = input_tnrlfdi->getImgSize().w;
    inInfo.mSrcCrop.CropH = input_tnrlfdi->getImgSize().h;
    inInfo.mResizeInfo.mResizeRatio = NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvIn.push_back(inInfo);
    PRINT_SCALE_BUFFER_INFO_D3(input_tnrlfdi, "input_tnrlfdi", scale);
  }
  {
    mcam::IImageBuffer* input_tnrmi = motion[scale + 1];
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRMI;
    inInfo.mBuffer = input_tnrmi->getPtr();
    inInfo.mSrcCrop.CropX = 0;
    inInfo.mSrcCrop.CropY = 0;
    inInfo.mSrcCrop.CropW = input_tnrmi->getImgSize().w;
    inInfo.mSrcCrop.CropH = input_tnrmi->getImgSize().h;
    inInfo.mResizeInfo.mResizeRatio =
        NSCam::NSImgStream::IMG_RESIZE_DOWN2;
    fparam.mvIn.push_back(inInfo);
    PRINT_SCALE_BUFFER_INFO_D3(input_tnrmi, "input_tnrmi", scale);
  }

  // set output buffer info
  {
    mcam::IImageBuffer* output_blended = out[scale];
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_WDMAO;
    outInfo.mBuffer = output_blended->getPtr();
    outInfo.mSrcCrop.CropX = output_crop.p.x;
    outInfo.mSrcCrop.CropY = output_crop.p.y;
    outInfo.mSrcCrop.CropW = output_crop.s.w;
    outInfo.mSrcCrop.CropH = output_crop.s.h;
    outInfo.mTransform = output_transform;

    fparam.mvOut.push_back(outInfo);
    PRINT_SCALE_BUFFER_INFO_D3(output_blended, "output_blended", scale);
  }
  {
    mcam::IImageBuffer* output_tnrwo = wt_out[scale];
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRWO;
    outInfo.mBuffer = output_tnrwo->getPtr();
    outInfo.mSrcCrop.CropX = 0;
    outInfo.mSrcCrop.CropY = 0;
    outInfo.mSrcCrop.CropW = output_tnrwo->getImgSize().w;
    outInfo.mSrcCrop.CropH = output_tnrwo->getImgSize().h;
    outInfo.mResizeInfo.mResizeRatio =
        NSCam::NSImgStream::IMG_RESIZE_ANYRATIO;
    fparam.mvOut.push_back(outInfo);
    PRINT_SCALE_BUFFER_INFO_D3(output_tnrwo, "output_tnrwo", scale);
  }

  {
    if (m_pMixDebugBuffer != nullptr) {
      mcam::IImageBuffer* after_debug =
          reinterpret_cast<mcam::IImageBuffer*>(
              m_pMixDebugBuffer->getImageBuffer());
      PortInfo outInfo;
      outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMG3O;
      outInfo.mBuffer = after_debug->getPtr();
      outInfo.mSrcCrop.CropX = 0;
      outInfo.mSrcCrop.CropY = 0;
      outInfo.mSrcCrop.CropW = after_debug->getImgSize().w;
      outInfo.mSrcCrop.CropH = after_debug->getImgSize().h;
      fparam.mvOut.push_back(outInfo);
      PRINT_SCALE_BUFFER_INFO_D3(after_debug, "after_debug", scale);
    }
    if (thumbnail != nullptr && output2 == nullptr) {
      PortInfo outInfo;
      outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_WROTO;
      outInfo.mBuffer = thumbnail->getPtr();
      outInfo.mSrcCrop.CropX = thumbnail_crop.p.x;
      outInfo.mSrcCrop.CropY = thumbnail_crop.p.y;
      outInfo.mSrcCrop.CropW = thumbnail_crop.s.w;
      outInfo.mSrcCrop.CropH = thumbnail_crop.s.h;
      outInfo.mTransform = thumbnail_transform;
      fparam.mvOut.push_back(outInfo);
      PRINT_BUFFER_INFO_D3(thumbnail, "thumbnail");
    } else if (output2 != nullptr) {
      {
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_WROTO;
        outInfo.mBuffer = output2->getPtr();
        outInfo.mSrcCrop.CropX = output2_crop.p.x;
        outInfo.mSrcCrop.CropY = output2_crop.p.y;
        outInfo.mSrcCrop.CropW = output2_crop.s.w;
        outInfo.mSrcCrop.CropH = output2_crop.s.h;
        outInfo.mTransform = output2_transform;
        fparam.mvOut.push_back(outInfo);
        PRINT_BUFFER_INFO_D3(output2, "output2");
      }
      if (thumbnail != nullptr) {
        PortInfo outInfo;
        outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_IMG2O;
        outInfo.mBuffer = thumbnail->getPtr();
        outInfo.mSrcCrop.CropX = thumbnail_crop.p.x;
        outInfo.mSrcCrop.CropY = thumbnail_crop.p.y;
        outInfo.mSrcCrop.CropW = thumbnail_crop.s.w;
        outInfo.mSrcCrop.CropH = thumbnail_crop.s.h;
        fparam.mvOut.push_back(outInfo);
        PRINT_BUFFER_INFO_D3(thumbnail, "thumbnail");
      }
    }
  }

  {
    mcam::IImageBuffer* output_tnrso = nullptr;
    if (MFLL_UNLIKELY(m_perstage_odt > 0)) {
      output_tnrso = tnr_in[scale];
      mfllLogD3("%s: per-stage ODT, use tnr_in[%d] as tnrso", __FUNCTION__,
                scale);
    } else {
      output_tnrso = tnr_out[MFLL_MSBLD_STAGE_MAX];
    }
    PortInfo outInfo;
    outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TNRSO;
    outInfo.mBuffer = output_tnrso->getPtr();
    fparam.mvOut.push_back(outInfo);
    PRINT_SCALE_BUFFER_INFO_D3(output_tnrso, "output_tnrso", scale);
  }
  {
    mcam::IImageBuffer* input_csmci = reinterpret_cast<mcam::IImageBuffer*>(
      m_pCore->retrieveBuffer(MfllBuffer_CSMCI).get()->getImageBuffer());
    input_csmci->syncCache();
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_CSMCI;
    inInfo.mBuffer = input_csmci->getPtr();
    fparam.mvIn.push_back(inInfo);
    PRINT_BUFFER_INFO_D3(input_csmci, "input_csmci");
  }

  mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                    getHalMetaLocked(index));

  IMetadata appMeta, halMeta;  // special setting?
  MINT32 frameIdx = m_blendCount;
  mfllLogD("%s: blendcount:%d, frameIdx:%d", __FUNCTION__, m_blendCount,
            frameIdx);
  IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_FRAME_INDEX, frameIdx);
  IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_FRAME_TOTAL,
                              m_pCore->getFrameCapturedNum());
  IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_SCALE_INDEX, scale);
  IMetadata::setEntry<MINT32>(&halMeta, MTK_ISP_TNR_TOTAL_SCALE,
                              MFLL_PYRAMID_SIZE);
  IMetadata::setEntry<MINT32>(&halMeta, MTK_SW_DS_MODE, 0);
  mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

  {
    IMetadata::setEntry<MRect>(imgsysIMetaSet.halMeta,
                                MTK_ISP_P2_TNC_CROP_INFO, output_crop);
    // set F0, F1 target size for aicolor flow
    IMetadata::IEntry entry(MTK_ISP_P2_TNC_TARGET_SIZE);
    entry.push_back(base[0]->getImgSize(), NSCam::Type2Type<MSize>());
    entry.push_back(base[1]->getImgSize(), NSCam::Type2Type<MSize>());
    imgsysIMetaSet.halMeta->update(MTK_ISP_P2_TNC_TARGET_SIZE, entry);
  }

  mtk::isphal::IspTuningControl tuningControl = {
    stage : NSIspTuning::EStage_Default,
    action : NSIspTuning::EAction_Capture,
    update_mode : mtk::isphal::kIspUpdateModeAuto
  };

  tuningControl.stage = NSIspTuning::EStage_AFBLD_F0;

  mfllLogD3("%s: scale:%d, tuningControl.stage:%d", __FUNCTION__, scale,
            tuningControl.stage);

  // [in] P2 statistics buffer
  mtk::isphal::IspTuningStatisticsP2 tuningStat;
  {
    tuningStat.imgsys_statistics = ToIspHalBuffer(tncso);

    m_pCore->retrieveBuffer(MfllBuffer_CSMCSO)
           ->syncCache(mcam::eCACHECTRL_INVALID);

    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_CSMCSO] =
      ToIspHalBuffer(reinterpret_cast<mcam::IImageBuffer*>(
        m_pCore->retrieveBuffer(MfllBuffer_CSMCSO).get()->getImageBuffer()));

    if (reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_nr ||
        reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_ee) {
      mfllLogD3("%s: content-smart NR/EE enable, set buffer to isphal",
          __FUNCTION__);
      tuningStat.reserved[mtk::isphal::kISPExtBif_IN_AI_CAPTURE_INFO] =
        mtk::isphal::Buffer(reinterpret_cast<intptr_t>(&m_contentSmartInfo),
                            0, 0, sizeof(mtk::isphal::AiCaptureInfo));

      m_nrStrengthMapInfo.mapAddress = reinterpret_cast<uint8_t*>(
          m_pCore->retrieveBuffer(MfllBuffer_SNRCSI)->getVa());
      m_nrStrengthMapInfo.mapWidth = static_cast<uint32_t>(400);
      m_nrStrengthMapInfo.mapHeight = static_cast<uint32_t>(400);
      tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_AI_CS_SNR_MAP_INFO] =
        mtk::isphal::Buffer(reinterpret_cast<intptr_t>(&m_nrStrengthMapInfo),
                            0, 0, sizeof(mtk::isphal::AiStrengthMapInfo));

      m_eeStrengthMapInfo.mapAddress = reinterpret_cast<uint8_t*>(
          m_pCore->retrieveBuffer(MfllBuffer_EECSI)->getVa());
      m_eeStrengthMapInfo.mapWidth = static_cast<uint32_t>(400);
      m_eeStrengthMapInfo.mapHeight = static_cast<uint32_t>(400);
      tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_AI_CS_EE_MAP_INFO] =
        mtk::isphal::Buffer(reinterpret_cast<intptr_t>(&m_eeStrengthMapInfo),
                            0, 0, sizeof(mtk::isphal::AiStrengthMapInfo));
    }
  }
  // [out] P2 meta tuning buffer
  mtk::isphal::IspTuningBufferP2 tuningOut;
  MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
  mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                  imgSysMetaSize, 0);

  std::string name = "AFTER_F" + std::to_string(scale) + "_tuning";
  bufTuningAfterColor2 = mcam::IImageBufferAllocator::alloc(
      MFLL_LOG_KEYWORD, name.c_str(), imgParam);
  bufTuningAfterColor2->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
  {
    tuningOut.p2_meta_buffer = ToIspHalBuffer(bufTuningAfterColor2.get());
    tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(input_ref), 0);
    tuningOut.out_image.push_back(
          std::make_pair(ToIspHalImageBuffer(out[scale]), 0));

    // TODO(MTK): need to use real crop info to set
    mtk::isphal::size cropSize = {
        .width = static_cast<uint32_t>(base[0]->getImgSize().w),
        .height = static_cast<uint32_t>(base[0]->getImgSize().h)};
    mtk::isphal::size outSize = {
        .width = static_cast<uint32_t>(out[0]->getImgSize().w),
        .height = static_cast<uint32_t>(out[0]->getImgSize().h)};

    mtk::isphal::PQInfo info = {.CropSize = cropSize,
                                .OutSize = outSize,
                                .serial_id = MfllMfb_Imp::WDMAO_SID,
                                .ctrl = mtk::isphal::kIspPQControlModeAuto};
    tuningOut.pq_info.push_back(info);
    mfllLogD3("set PQInfo id(%d) crop(%dx%d) out(%dx%d)", info.serial_id,
              info.CropSize.width, info.CropSize.height, info.OutSize.width,
              info.OutSize.height);
  }
  // set cropinfo according to p1 processing
  tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

  mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
  mtk_halisp_metaset* outMetaPtr = &outMetaSet;

  mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
            __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
  mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
            __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
  mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
            outMetaPtr->appMeta, outMetaPtr->halMeta);

  m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet,
                                  tuningControl, tuningStat, tuningOut,
                                  outMetaPtr);
  {
    PortInfo inInfo;
    inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
    inInfo.mBuffer = bufTuningAfterColor2;
    fparam.mvIn.push_back(inInfo);
    PRINT_BUFFER_INFO_D3(bufTuningAfterColor2, "bufTuningAfterColor2");
  }
  if (reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_nr ||
      reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_ee) {
    {
      mcam::IImageBuffer* input_snrcsi = reinterpret_cast<mcam::IImageBuffer*>(
        m_pCore->retrieveBuffer(MfllBuffer_SNRCSI)->getImageBuffer());
      input_snrcsi->syncCache();
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_SNRCSI;
      inInfo.mBuffer = input_snrcsi->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_BUFFER_INFO_D3(input_snrcsi, "input_snrcsi");
    }
    {
      mcam::IImageBuffer* input_eecsi = reinterpret_cast<mcam::IImageBuffer*>(
        m_pCore->retrieveBuffer(MfllBuffer_EECSI)->getImageBuffer());
      input_eecsi->syncCache();
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_EECSI;
      inInfo.mBuffer = input_eecsi->getPtr();
      fparam.mvIn.push_back(inInfo);
      PRINT_BUFFER_INFO_D3(input_eecsi, "input_eecsi");
    }
  }

  pImgParams->mvFrameParams.push_back(fparam);

  PRINT_IMGPARAM_INFO(pImgParams);

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_msbldCookie[index + 1], "DIP-PQ(AFTER color2)");

  CAT_LOGD("[CAT][MFNR] EStage_AFBLD_F0:1");

  bufTuningAfterColor2->unlockBuf(MFLL_LOG_KEYWORD);
  m_blendCount++;

lbExit:

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return err;
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::csc_convertion(unsigned int index,
                                     vector<mcam::IImageBuffer*> input,
                                     vector<mcam::IImageBuffer*> output) {
  mfllAutoLogFunc();
  mfllAutoTraceFunc();

  enum MfllErr err = checkInit();
  if (err != MfllErr_Ok)
    return MfllErr_UnexpectedError;

  {
    if (m_pOdtUtils->is_enable()) {
      if (!loadOdtImage(input[0], eModule::kIMGI_T1,
                        NSIspTuning::EStage_TR_CSC, index)) {
        mfllLogW("load IMGI_T1 fail, use original content");
      }
    } else {
      mfllLogD3("IOdtUtils is not enable");
    }
  }

  MINT32 requestNo = 0, frameNum = 0, uniqueKey = 0;
  getRequestInfo(requestNo, frameNum, uniqueKey, index);

  std::shared_ptr<ImgParams> pImgParams = std::make_shared<ImgParams>();
  vector<std::shared_ptr<mcam::IImageBuffer>> vbufTuningCSC;
  vbufTuningCSC.resize(input.size());

  pImgParams->mHWSharing = true;
  pImgParams->mFps = 0;
  pImgParams->mpCookie = reinterpret_cast<MVOID*>(&m_cscCookie);
  pImgParams->mRequestNo = requestNo;
  pImgParams->mFrameNo = frameNum;
  pImgParams->mpfnCB = __P2Cb;
  mfllLogI("%s: mpcookie:%p", __FUNCTION__, pImgParams->mpCookie);

  NSCam::TuningUtils::NddData data;
  NSCam::TuningUtils::eModule port = NSCam::TuningUtils::eModule::kIMGO;

  for (int idx = 0; idx < input.size(); idx++) {
    FrameParams fparam;
    {
      IMetadata* pHalMeta = getHalMetaLocked(index);
      // NSCam::TuningUtils::NddData data;
      if (pHalMeta != nullptr) {
        NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
        NSCam::TuningUtils::eCategory category;
        ins->query_ndd_info(*(pHalMeta), category, data);
      } else {
        mfllLogE("%s: pHalMeta is null", __FUNCTION__);
      }
      data.stage = NSIspTuning::EStage_TR_CSC;
      data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(m_sensorId);
      fparam.mNddData = data;
      fparam.mCategory = NSCam::TuningUtils::eCategory::kCAPTURE;
    }

    fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;

    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TIMGI;
      inInfo.mBuffer = input[idx]->getPtr();
      fparam.mvIn.push_back(inInfo);
    }
    {
      PortInfo outInfo;
      outInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_TYUVO;
      outInfo.mBuffer = output[idx]->getPtr();
      outInfo.mSrcCrop.CropX = 0;
      outInfo.mSrcCrop.CropY = 0;
      outInfo.mSrcCrop.CropW = output[idx]->getImgSize().w;
      outInfo.mSrcCrop.CropH = output[idx]->getImgSize().h;
      fparam.mvOut.push_back(outInfo);
    }

    PRINT_SCALE_BUFFER_INFO_D3(input[idx], "input buffer", idx);
    PRINT_SCALE_BUFFER_INFO_D3(output[idx], "output buffer", idx);

    mtk_halisp_metaset camsysIMetaSet(getAppMetaLocked(index),
                                      getHalMetaLocked(index));

    IMetadata appMeta, halMeta;  // special setting?
    mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);

    mtk::isphal::IspTuningControl tuningControl = {
      stage : NSIspTuning::EStage_TR_CSC,
      action : NSIspTuning::EAction_Capture,
      update_mode : mtk::isphal::kIspUpdateModeAuto
    };

    // [in] P2 statistics buffer
    mtk::isphal::IspTuningStatisticsP2 tuningStat;

    // [out] P2 meta tuning buffer
    mtk::isphal::IspTuningBufferP2 tuningOut;

    MSize imgSysMetaSize = MSize(m_imgsysMetaSize, 1);
    mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_ISP_TUNING,
                                                  imgSysMetaSize, 0);
    // std::shared_ptr<mcam::IImageBuffer> bufTuningCSC = NULL;

    std::string name = "csc_tuning" + std::to_string(idx);
    vbufTuningCSC[idx] = mcam::IImageBufferAllocator::alloc(MFLL_LOG_KEYWORD,
                                                      name.c_str(), imgParam);
    vbufTuningCSC[idx]->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
    {
      tuningOut.p2_meta_buffer = ToIspHalBuffer(vbufTuningCSC[idx].get());
      tuningOut.in_image = std::make_pair(ToIspHalImageBuffer(input[idx]), 0);
      tuningOut.out_image.push_back(
          std::make_pair(ToIspHalImageBuffer(output[idx]), 0));
    }
    // set cropinfo according to p1 processing
    tuningOut.p2In_p1Src_CropRzinfo.isFullSize = true;

    mtk_halisp_metaset outMetaSet(m_pOutMetaApp, m_pOutMetaHal);
    mtk_halisp_metaset* outMetaPtr = &outMetaSet;

    mfllLogD3("%s: camsysIMetaSet.appMeta:%p, camsysIMetaSet.halMeta:%p",
              __FUNCTION__, camsysIMetaSet.appMeta, camsysIMetaSet.halMeta);
    mfllLogD3("%s: imgsysIMetaSet.appMeta:%p, imgsysIMetaSet.halMeta:%p",
              __FUNCTION__, imgsysIMetaSet.appMeta, imgsysIMetaSet.halMeta);
    mfllLogD3("%s: outMetaPtr.appMeta:%p, outMetaPtr.halMeta:%p", __FUNCTION__,
              outMetaPtr->appMeta, outMetaPtr->halMeta);

    m_pIspHal->getImgSysMetaTuning(camsysIMetaSet, imgsysIMetaSet,
                    tuningControl, tuningStat, tuningOut, outMetaPtr);
    {
      PortInfo inInfo;
      inInfo.mPortIdx = NSCam::NSImgStream::IMG_PORT_METAI;
      inInfo.mBuffer = vbufTuningCSC[idx];
      fparam.mvIn.push_back(inInfo);
    }
    PRINT_SCALE_BUFFER_INFO_D3(vbufTuningCSC[idx], "bufTuningCSC", idx);

    pImgParams->mvFrameParams.push_back(fparam);

    PRINT_IMGPARAM_INFO(pImgParams);
  }

  if (!m_pImgStream->enque(pImgParams)) {
    mfllLogE("enque imgstream failed");
    err = MfllErr_UnexpectedError;
  }

  // to synchronize qParams
  std::atomic_thread_fence(std::memory_order_release);

  waitDeque(m_cscCookie, "TRAW(CSC)");

  port = NSCam::TuningUtils::eModule::kIMGI_T1;
  NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                   input[0]);

  port = NSCam::TuningUtils::eModule::kYUVO_T1;
  NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                   output[0]);

lbExit:

  for (int i = 0; i < vbufTuningCSC.size(); i++) {
    vbufTuningCSC[i]->unlockBuf(MFLL_LOG_KEYWORD);
  }

  if (err != MfllErr_Ok)
    mfllLogE("%s: error code(%d)", __FUNCTION__, static_cast<int>(err));

  return MfllErr_Ok;
}
//
//-----------------------------------------------------------------------------
//
IMetadata* MfllMfb::getMainAppMetaLocked() const {
  /* always use the best frame metadata */
  size_t index = m_pCore->getIndexByNewIndex(0);
  /* get m_vMetaApp */
  if (__builtin_expect(index >= m_vMetaApp.size(), false)) {
    mfllLogE("%s: index(%zu) is out of size of m_vMetaApp(%zu)", __FUNCTION__,
             index, m_vMetaApp.size());
    return nullptr;
  }
  return m_vMetaApp[index];
}
//
//-----------------------------------------------------------------------------
//
IMetadata* MfllMfb::getMainHalMetaLocked() const {
  /* always use the best frame metadata */
  size_t index = m_pCore->getIndexByNewIndex(0);
  /* get m_vMetaHal */
  if (__builtin_expect(index >= m_vMetaHal.size(), false)) {
    mfllLogE("%s: index(%zu) is out of size of m_vMetaHal(%zu)", __FUNCTION__,
             index, m_vMetaHal.size());
    return nullptr;
  }
  return m_vMetaHal[index];
}
//
//-----------------------------------------------------------------------------
//
IMetadata* MfllMfb::getAppMetaLocked(int index) const {
  /* get m_vMetaApp */
  if (__builtin_expect(index >= m_vMetaApp.size(), false)) {
    mfllLogE("%s: index(%d) is out of size of m_vMetaApp(%zu)", __FUNCTION__,
             index, m_vMetaApp.size());
    return nullptr;
  }
  return m_vMetaApp[index];
}
//
//-----------------------------------------------------------------------------
//
IMetadata* MfllMfb::getHalMetaLocked(int index) const {
  /* get m_vMetaHal */
  if (__builtin_expect(index >= m_vMetaHal.size(), false)) {
    mfllLogE("%s: index(%d) is out of size of m_vMetaHal(%zu)", __FUNCTION__,
             index, m_vMetaHal.size());
    return nullptr;
  }
  return m_vMetaHal[index];
}
//
//-----------------------------------------------------------------------------
//
enum MfllErr MfllMfb::checkInit() {
  if (m_pImgStream == nullptr) {
    mfllLogE("%s: m_pImgStream is null", __FUNCTION__);
    return MfllErr_NullPointer;
  }
  if (m_pIspHal == nullptr) {
    mfllLogE("%s: m_pIspHal is null", __FUNCTION__);
    return MfllErr_NullPointer;
  }
  return MfllErr_Ok;
}
//
//-----------------------------------------------------------------------------
//
size_t MfllMfb::getBitDepth(EImageFormat fmt) {
  switch (fmt) {
    case NSCam::eImgFmt_BAYER10:
      return 10;
    case NSCam::eImgFmt_BAYER12:
      return 12;
    case NSCam::eImgFmt_BAYER14:
      return 14;
    case NSCam::eImgFmt_BAYER10_UNPAK:
      return 10;
    case NSCam::eImgFmt_BAYER12_UNPAK:
      return 12;
    case NSCam::eImgFmt_BAYER14_UNPAK:
      return 14;
    case NSCam::eImgFmt_BAYER15_UNPAK:
      return 15;
    case NSCam::eImgFmt_BAYER16_UNPAK:
      return 16;
    case NSCam::eImgFmt_BAYER22_PAK:
      return 24;
    case NSCam::eImgFmt_FG_BAYER10:
      return 10;
    case NSCam::eImgFmt_FG_BAYER12:
      return 12;
    case NSCam::eImgFmt_FG_BAYER14:
      return 14;
    case NSCam::eImgFmt_YV12:
      return 8;
    case NSCam::eImgFmt_NV21:
      return 8;
    case NSCam::eImgFmt_YUY2:
      return 8;
    case NSCam::eImgFmt_I420:
      return 8;
    case NSCam::eImgFmt_NV12:
      return 8;
    case NSCam::eImgFmt_Y8:
      return 8;
    case NSCam::eImgFmt_MTK_YUYV_Y210:
      return 10;
    case NSCam::eImgFmt_MTK_YVYU_Y210:
      return 10;
    case NSCam::eImgFmt_MTK_UYVY_Y210:
      return 10;
    case NSCam::eImgFmt_MTK_VYUY_Y210:
      return 10;
    case NSCam::eImgFmt_MTK_YUV_P210:
      return 10;
    case NSCam::eImgFmt_MTK_YVU_P210:
      return 10;
    case NSCam::eImgFmt_MTK_YUV_P210_3PLANE:
      return 10;
    case NSCam::eImgFmt_MTK_YUV_P010:
      return 10;
    case NSCam::eImgFmt_MTK_YVU_P010:
      return 10;
    case NSCam::eImgFmt_MTK_YUV_P010_3PLANE:
      return 10;
    case NSCam::eImgFmt_MTK_YUV_P012:
      return 12;
    case NSCam::eImgFmt_MTK_YVU_P012:
      return 12;
    case NSCam::eImgFmt_YUYV_Y210:
      return 16;
    case NSCam::eImgFmt_YVYU_Y210:
      return 16;
    case NSCam::eImgFmt_UYVY_Y210:
      return 16;
    case NSCam::eImgFmt_VYUY_Y210:
      return 16;
    case NSCam::eImgFmt_YUV_P210:
      return 16;
    case NSCam::eImgFmt_YVU_P210:
      return 16;
    case NSCam::eImgFmt_YUV_P210_3PLANE:
      return 16;
    case NSCam::eImgFmt_YUV_P010:
      return 16;
    case NSCam::eImgFmt_YVU_P010:
      return 16;
    case NSCam::eImgFmt_YUV_P010_3PLANE:
      return 16;
    case NSCam::eImgFmt_YUV_P012:
      return 16;
    case NSCam::eImgFmt_YVU_P012:
      return 16;
    default:
      mfllLogF("undefined format: %#x", fmt);
  }
  return 0;
}
//
//-----------------------------------------------------------------------------
//
void MfllMfb::getRequestInfo(MINT32& requestNo,
                             MINT32& frameNum,
                             MINT32& uniqueKey,
                             int index) {
  IMetadata* pHalMeta = getHalMetaLocked(index);

  if (!IMetadata::getEntry<MINT32>(pHalMeta, MTK_PIPELINE_REQUEST_NUMBER,
                                   requestNo)) {
    mfllLogW("get MTK_PIPELINE_REQUEST_NUMBER failed, set to 0");
  }
  if (!IMetadata::getEntry<MINT32>(pHalMeta, MTK_PIPELINE_FRAME_NUMBER,
                                   frameNum)) {
    mfllLogW("get MTK_PIPELINE_FRAME_NUMBER failed, set to 0");
  }
  if (!IMetadata::getEntry<MINT32>(pHalMeta, MTK_PIPELINE_UNIQUE_KEY,
                                   uniqueKey)) {
    mfllLogW("get MTK_PIPELINE_UNIQUE_KEY failed, set to 0");
  }
}
//
//-----------------------------------------------------------------------------
//
void MfllMfb::fillNDDInfo(FrameParams& fparam, int index, int scale) {
  IMetadata* pHalMeta = getHalMetaLocked(index);
  NSCam::TuningUtils::NddData data;
  if (pHalMeta != nullptr) {
    NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
    NSCam::TuningUtils::eCategory category;
    ins->query_ndd_info(*(pHalMeta), category, data);
  } else {
    mfllLogE("%s: pHalMeta is null", __FUNCTION__);
  }
  switch (scale) {
    case 0:
      data.stage = NSIspTuning::EStage_AFBLD_F0;
      break;
    case 1:
      data.stage = reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable
                  ? NSIspTuning::EStage_AFBLD_CSMCS_F1
                  : NSIspTuning::EStage_AFBLD_F1;
      break;
    case 2:
      data.stage = NSIspTuning::EStage_AFBLD_F2;
      break;
    case 3:
      data.stage = NSIspTuning::EStage_AFBLD_F3;
      break;
    case 4:
      data.stage = NSIspTuning::EStage_AFBLD_F4;
      break;
    case 5:
      data.stage = NSIspTuning::EStage_AFBLD_F5;
      break;
    case 6:
      data.stage = NSIspTuning::EStage_AFBLD_F6;
      break;
    default:
      mfllLogE("%s: scale:%d is out of default", __FUNCTION__, scale);
      break;
  }
  data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(m_sensorId);

  fparam.mNddData = data;
  fparam.mCategory = NSCam::TuningUtils::eCategory::kCAPTURE;
}
//
//-----------------------------------------------------------------------------
//
mtk::isphal::Buffer MfllMfb::ToIspHalBuffer(const mcam::IImageBuffer* pImgBuf) {
  return pImgBuf
             ? mtk::isphal::Buffer(
                   pImgBuf->getBufVA(0), pImgBuf->getFD(),
                   pImgBuf->getBufOffsetInBytes(0),
                   pImgBuf->getBufSizeInBytes(0),
                   static_cast<NSCam::EImageFormat>(pImgBuf->getImgFormat()))
             : mtk::isphal::Buffer();
}
//
//-----------------------------------------------------------------------------
//
mtk::isphal::ImageBuffer MfllMfb::ToIspHalImageBuffer(
    const mcam::IImageBuffer* pImgBuf) {

  if (pImgBuf) {
    EImageFormat fmt = static_cast<EImageFormat>(pImgBuf->getImgFormat());
    bool isRaw = isHalRawFormat(fmt);
    mtk::isphal::Buffer buf = ToIspHalBuffer(pImgBuf);
    MSize size = pImgBuf->getImgSize();
    return mtk::isphal::ImageBuffer(size.w, size.h, getBitDepth(fmt),
                                    isRaw ? mtk::isphal::kImageDomainBayer
                                          : mtk::isphal::kImageDomainYUV, buf,
                                    static_cast<mcam::Dataspace>(
                                                     pImgBuf->getColorSpace()));
  } else {
    return mtk::isphal::ImageBuffer();
  }
}
//
//-----------------------------------------------------------------------------
//
bool MfllMfb::loadOdtImage(mcam::IImageBuffer* pOdtBuf,
                           eModule port,
                           NSIspTuning::EStage_T stage,
                           unsigned int index,
                           int layer) {
  bool result = false;
  if (pOdtBuf == nullptr) {
    mfllLogE("ODT buffer is null!!");
    return result;
  }
  NSCam::TuningUtils::mtk_tuning_cfg_info info;
  info = m_pOdtUtils->get_cfg_info(port, stage, index, layer);
  if (info.error == NSCam::TuningUtils::kOK) {
    // Open file with info.file_path
    mfllLogD("%s: Stage:%d Load port %d from (%s)", __FUNCTION__,
             stage, port, info.file_path.c_str());
    mcam::IImageBuffer* buf = pOdtBuf;
    buf->unlockBuf(MFLL_LOG_KEYWORD);
    if (!buf->loadFromFile(info.file_path.c_str())) {
      mfllLogW("Stage:%d Fail to load port %d from (%s)", stage, port,
               info.file_path.c_str());
    } else {
      result = true;
    }
    buf->lockBuf(MFLL_LOG_KEYWORD, BUFFER_USAGE);
    buf->syncCache();
    return result;
  } else {
    mfllLogW("Odt get info failed, stage:%d port:%d, index:%d",
              stage, port, index);
    return result;
  }
  return result;
}
//
//-----------------------------------------------------------------------------
//
void MfllMfb::loadBlendImage(vector<mcam::IImageBuffer*>& base,
                             vector<mcam::IImageBuffer*>& ref,
                             vector<mcam::IImageBuffer*>& out,
                             vector<mcam::IImageBuffer*>& wt_in,
                             vector<mcam::IImageBuffer*>& vb,
                             vector<mcam::IImageBuffer*>& tnr_in,
                             vector<mcam::IImageBuffer*>& motion,
                             mcam::IImageBuffer* difference,
                             mcam::IImageBuffer* conf) {
  for (int scale = MFLL_MSBLD_STAGE_MAX; scale >= 0; scale--) {
    NSIspTuning::EStage_T stage = NSIspTuning::EStage_Default;
    switch (scale) {
      case 0:
        stage = m_blendCount + 2 >= m_pCore->getFrameCapturedNum()
                    ? NSIspTuning::EStage_AFBLD_F0
                    : NSIspTuning::EStage_MSBLD_F0;
        break;
      case 1:
        stage = m_blendCount + 2 >= m_pCore->getFrameCapturedNum()
              ? reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable ?
                  NSIspTuning::EStage_AFBLD_CSMCS_F1
                : NSIspTuning::EStage_AFBLD_F1
              : NSIspTuning::EStage_MSBLD_F1;
        break;
      case 2:
        stage = m_blendCount + 2 >= m_pCore->getFrameCapturedNum()
                    ? NSIspTuning::EStage_AFBLD_F2
                    : NSIspTuning::EStage_MSBLD_F2;
        break;
      case 3:
        stage = m_blendCount + 2 >= m_pCore->getFrameCapturedNum()
                    ? NSIspTuning::EStage_AFBLD_F3
                    : NSIspTuning::EStage_MSBLD_F3;
        break;
      case 4:
        stage = m_blendCount + 2 >= m_pCore->getFrameCapturedNum()
                    ? NSIspTuning::EStage_AFBLD_F4
                    : NSIspTuning::EStage_MSBLD_F4;
        break;
      case 5:
        stage = m_blendCount + 2 >= m_pCore->getFrameCapturedNum()
                    ? NSIspTuning::EStage_AFBLD_F5
                    : NSIspTuning::EStage_MSBLD_F5;
        break;
      case 6:
        stage = m_blendCount + 2 >= m_pCore->getFrameCapturedNum()
                    ? NSIspTuning::EStage_AFBLD_F6
                    : NSIspTuning::EStage_MSBLD_F6;
        break;
      default:
        mfllLogE("%s: scale:%d is out of default", __FUNCTION__, scale);
        break;
    }

    if (!loadOdtImage(base[scale], eModule::kVIPI, stage, m_blendCount)) {
      mfllLogE("load VIPI[%d] fail, use original content", scale);
    }
    if (!loadOdtImage(ref[scale], eModule::kIMGI_D1, stage, m_blendCount)) {
      mfllLogE("load IMGI[%d] fail, use original content", scale);
    }
    if (!loadOdtImage(tnr_in[scale], eModule::kTNRSI, stage, m_blendCount)) {
      mfllLogE("load TNRSI[%d] fail, use original content", scale);
    }
    if (scale < MFLL_MSBLD_STAGE_MAX) {
      if (!loadOdtImage(wt_in[scale], eModule::kTNRWI, stage, m_blendCount)) {
        mfllLogE("load TNRWI[%d] fail, use original content", scale);
      }
      if (!loadOdtImage(m_perstage_odt > 1 ?
                        reinterpret_cast<mcam::IImageBuffer*>(m_pCore
                          ->retrievePyramidBuffer(MfllBuffer_RECI,
                                                  m_blendCount, scale + 1)
                                                 .get()
                                                 ->getImageBuffer())
                      : scale == (MFLL_MSBLD_STAGE_MAX - 1)
                            ? base[MFLL_MSBLD_STAGE_MAX]
                            : out[scale + 1],
                        eModule::kRECI_D1, stage, m_blendCount)) {
        mfllLogE("load RECI[%d] fail, use original content", scale);
      }
      if (!loadOdtImage(conf, eModule::kTNRCI, stage, m_blendCount)) {
        mfllLogE("load TNRCI[%d] fail, use original content", scale);
      }
      if (!loadOdtImage(vb[scale], eModule::kTNRVBI, stage, m_blendCount)) {
        mfllLogE("load TNRVBI[%d] fail, use original content", scale);
      }
      if (!loadOdtImage(difference, eModule::kTNRLI, stage, m_blendCount)) {
        mfllLogE("load TNRLI[%d] fail, use original content", scale);
      }
      if (scale < MFLL_MSBLD_STAGE_MAX - 1) {
        if (!loadOdtImage(motion[scale + 1], eModule::kTNRMI, stage,
                          m_blendCount)) {
          mfllLogE("load TNRMI[%d] fail, use original content", scale);
        }
      }
    }
  }
}
//
//-----------------------------------------------------------------------------
//
void MfllMfb::waitDeque(MfllMfb_Imp::P2Cookie& cookie,
                        const char* name) {
  mfllLogI("%s: wait %s deque [+]", __FUNCTION__, name);
  std::unique_lock<std::mutex> lk(cookie.__mtx);
  if (0 == cookie.__signaled.load(std::memory_order_seq_cst)) {
    /* wait for a second */
    auto status = cookie.__cv.wait_for(
        lk, std::chrono::milliseconds(MFLL_P2_ENQUE_TIMEOUT_MS));
    if (MFLL_UNLIKELY(status == std::cv_status::timeout &&
                      0 == cookie.__signaled.load(
                                std::memory_order_seq_cst))) {
      mfllLogE(
          "%s: %s deque timed out (%d ms), manually "
          "dump QParams:",
          __FUNCTION__, name, MFLL_P2_ENQUE_TIMEOUT_MS);

      std::string _log =
          std::string("FATAL: wait timeout of dequing from ")
          + std::string(name) + std::string(": ") +
          std::to_string(MFLL_P2_ENQUE_TIMEOUT_MS) + std::string("ms");
      AEE_ASSERT_MFB(_log.c_str());
    } else {
      mfllLogD(
          "%s: %s status:%d, signal:%d", __FUNCTION__, name, status,
          cookie.__signaled.load(std::memory_order_seq_cst));
    }
  } else {
    mfllLogD("%s: %s signal:%d", __FUNCTION__, name,
              cookie.__signaled.load(std::memory_order_seq_cst));
  }
  mfllLogI("%s: wait %s deque [-]", __FUNCTION__, name);
}
//
//-----------------------------------------------------------------------------
//
void MfllMfb::getAISegResult() {
  if (reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable) {
    mfllLogD("%s: getting AI-color capture Info", __FUNCTION__);

    std::shared_ptr<mcam::IImageBuffer> csmcsi_sp;
    reinterpret_cast<NSCam::CaptureAIColor::ICaptureAIColor*>
      (m_pCore->getCaptureAIColor())->getResult(csmcsi_sp, m_aiColorInfo);
    if (csmcsi_sp) {
      if (m_pOdtUtils->is_enable() &&
          !loadOdtImage(csmcsi_sp.get(),
                        eModule::kCSMCSI,
                        NSIspTuning::EStage_AFBLD_CSMCS_F1,
                        m_pCore->getFrameCapturedNum() - 2)) {
        mfllLogE("load CSMCSI fail, use original content");
      }
      m_pCore->retrieveBuffer(MfllBuffer_CSMCSI)
          ->setImageBuffer(csmcsi_sp.get());
    } else {
      mfllLogE("%s: csmcsi_sp from CaptureAIColor is nullptr", __FUNCTION__);
    }
  }
  if (reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_nr ||
      reinterpret_cast<MfllCore*>(m_pCore)->m_enableAIcolor.enable_ee) {
    mfllLogD("%s: getting content NR/EE Info", __FUNCTION__);

    std::shared_ptr<mcam::IImageBuffer> csmcsi_sp;
    reinterpret_cast<NSCam::CaptureAIColor::ICaptureAIColor*>
      (m_pCore->getCaptureAIColor())->getResult(csmcsi_sp, m_contentSmartInfo);
  }
}
//
//-----------------------------------------------------------------------------
//
void MfllMfb::setCropInfo(PortInfo& info, const MRect& crop) {
  info.mSrcCrop.CropX = crop.p.x;
  info.mSrcCrop.CropY = crop.p.y;
  info.mSrcCrop.CropW = crop.s.w;
  info.mSrcCrop.CropH = crop.s.h;
}
}  // namespace mfll
