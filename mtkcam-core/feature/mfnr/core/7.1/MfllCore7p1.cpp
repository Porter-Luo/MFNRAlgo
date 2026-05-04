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
#define LOG_TAG "MfllCore7p1"

#include <mtkcam-core/feature/mfnr/MfllLog.h>
// #include <mtkcam/aaa/IHalISP.h>

#include <core/7.1/MfllCore7p1.h>

// MFNR Core
#include <MfllOperationSync.h>
#include <MfllUtilities.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

// STL
#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using std::string;
using std::vector;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;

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

#if !defined(MFLL_PYRAMID_SIZE) || MFLL_PYRAMID_SIZE < 2
#error "MFLL_PYRAMID_SIZE is not defined or less then 2."
#elif MFLL_PYRAMID_SIZE > MFLL_MAX_PYRAMID_SIZE
#error "MFLL_PYRAMID_SIZE is larger than MFLL_MAX_PYRAMID_SIZE."
#endif

constexpr int32_t ver_major = 7;
constexpr int32_t ver_minor = 1;
constexpr int32_t ver_featured = static_cast<int32_t>(IMfllCore::Type::DEFAULT);

//-----------------------------------------------------------------------------

inline char to_char(int i) {
  char c = '0';
  return (c + i);
}

template <class T>
static void swap(T& v1, T& v2) {
  T temp = v1;
  v1 = v2;
  v2 = temp;
}

MfllCore7p1::MfllCore7p1() : MfllCore(),
                         m_ptrImgTnrStaIn(nullptr),
                         m_ptrImgTnrStaOut(nullptr),
                         m_isCSCenable(0) {
  m_aryMemcFrameLevelConf.clear();
  m_aryMemcFrameLevelConf.resize(MFLL_MAX_FRAMES, 0);
}

enum MfllErr MfllCore7p1::releaseBuffer(const enum MfllBuffer& s,
                                      unsigned int index /* = 0 */) {
  MfllErr err = MfllErr_Ok;
  // check if MfllBuffer_ConfidenceMap first.
  if (s == MfllBuffer_ConfidenceMap) {
    if (MFLL_UNLIKELY(index >= static_cast<int>(getBlendFrameNum()))) {
      mfllLogE("index(%u) out of range (max:%u)", index, getBlendFrameNum());
      return MfllErr_BadArgument;
    }
    m_imgConfidenceMaps[index].releaseBufLocked();
  } else if (s == MfllBuffer_DifferenceImage) {
    if (MFLL_UNLIKELY(index >= static_cast<int>(getBlendFrameNum()))) {
      mfllLogE("index(%u) out of range (max:%u)", index, getBlendFrameNum());
      return MfllErr_BadArgument;
    }
    m_imgDifferenceImage[index].releaseBufLocked();
  } else if (s == MfllBuffer_MationCompensationMv) {
    if (MFLL_UNLIKELY(index >= static_cast<int>(getBlendFrameNum()))) {
      mfllLogE("index(%u) out of range (max:%u)", index, getBlendFrameNum());
      return MfllErr_BadArgument;
    }
    m_imgMotionCompensationMvs[index].releaseBufLocked();
  } else if (s == MfllBuffer_WarpingMap) {
    if (MFLL_UNLIKELY(index >= static_cast<int>(getBlendFrameNum()))) {
      mfllLogE("index(%u) out of range (max:%u)", index, getBlendFrameNum());
      return MfllErr_BadArgument;
    }
    m_imgWarpingMap[index].releaseBufLocked();
  } else if (s == MfllBuffer_ValidBit) {
    if (MFLL_UNLIKELY(index >= static_cast<int>(getBlendFrameNum()))) {
      mfllLogE("index(%u) out of range (max:%u)", index, getBlendFrameNum());
      return MfllErr_BadArgument;
    }
    m_ImgValidBit[index].releaseBufLocked();
  } else if (s == MfllBuffer_TnrStaIn) {
    if (m_ptrImgTnrStaIn)
      (*m_ptrImgTnrStaIn) = 0;
  } else if (s == MfllBuffer_TnrStaOut) {
    if (m_ptrImgTnrStaOut)
      (*m_ptrImgTnrStaOut) = 0;
  } else if (s == MfllBuffer_TnrMotion) {
    m_ImgTnrMotion.releaseBufLocked();
  } else if (s == MfllBuffer_TNCSOWorking) {
    m_imgTncsoBuf[0].releaseBufLocked();
  } else if (s == MfllBuffer_MixedYuvDebug) {
    m_imgMixDebug.releaseBufLocked();
  } else {
    err = MfllCore::releaseBuffer(s, index);
  }

  return err;
}

std::shared_ptr<IMfllImageBuffer> MfllCore7p1::retrieveBuffer(
    const enum MfllBuffer& s,
    unsigned int index /* = 0 */) {
  MfllErr err = MfllErr_Ok;
  std::shared_ptr<IMfllImageBuffer> rImg;

  // check if MfllBuffer_ConfidenceMap first.
  if (s == MfllBuffer_ConfidenceMap) {
    if (MFLL_UNLIKELY(index >= static_cast<int>(getBlendFrameNum()))) {
      mfllLogE("index(%u) out of range (max:%u)", index, getBlendFrameNum());
      return rImg;
    }
    rImg = m_imgConfidenceMaps[index].getImgBufLocked();
  } else if (s == MfllBuffer_DifferenceImage) {
    if (MFLL_UNLIKELY(index >= static_cast<int>(getBlendFrameNum()))) {
      mfllLogE("index(%u) out of range (max:%u)", index, getBlendFrameNum());
      return rImg;
    }
    rImg = m_imgDifferenceImage[index].getImgBufLocked();
  } else if (s == MfllBuffer_MationCompensationMv) {
    if (MFLL_UNLIKELY(index >= static_cast<int>(getBlendFrameNum()))) {
      mfllLogE("index(%u) out of range (max:%u)", index, getBlendFrameNum());
      return rImg;
    }
    rImg = m_imgMotionCompensationMvs[index].getImgBufLocked();
  } else if (s == MfllBuffer_WarpingMap) {
    if (MFLL_UNLIKELY(index >= static_cast<int>(getBlendFrameNum()))) {
      mfllLogE("index(%u) out of range (max:%u)", index, getBlendFrameNum());
      return rImg;
    }
    rImg = m_imgWarpingMap[index].getImgBufLocked();
  } else if (s == MfllBuffer_TNCSOWorking) {
    rImg = m_imgTncsoBuf[0].getImgBufLocked();
  } else if (s == MfllBuffer_MixedYuvDebug) {
    rImg = m_imgMixDebug.getImgBufLocked();
  } else if (s == MfllBuffer_CSMCSI) {
    rImg = m_imgCSMCSI.getImgBufLocked();
  } else if (s == MfllBuffer_CSMCSO) {
    rImg = m_imgCSMCSO.getImgBufLocked();
  } else if (s == MfllBuffer_CSMCI) {
    rImg = m_imgCSMCI.getImgBufLocked();
  } else if (s == MfllBuffer_CSCIN) {
    rImg = m_imgCSCInBuf.getImgBufLocked();
  } else if (s == MfllBuffer_CSCIN2) {
    rImg = m_imgCSCInBuf2.getImgBufLocked();
  } else if (s == MfllBuffer_SNRCSI) {
    rImg = m_imgSNRCSI.getImgBufLocked();
  } else if (s == MfllBuffer_EECSI) {
    rImg = m_imgEECSI.getImgBufLocked();
  } else {
    rImg = MfllCore::retrieveBuffer(s, index);
  }

  return rImg;
}

std::shared_ptr<IMfllImageBuffer> MfllCore7p1::retrievePyramidBuffer(
    const enum MfllBuffer& s,
    unsigned int index,
    int stage) {
  enum MfllErr err = MfllErr_Ok;
  std::shared_ptr<IMfllImageBuffer> p = NULL;
  switch (s) {
    case MfllBuffer_ValidBit:
      if (MFLL_UNLIKELY(index >= static_cast<int>(getBlendFrameNum()))) {
        mfllLogE("index(%u) out of range (max:%u)", index, getBlendFrameNum());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      if (MFLL_UNLIKELY(stage < 0 ||
                        stage >=
                            static_cast<int>(m_ImgValidBit[index].getSize()))) {
        mfllLogE(
            "%s: get mcds_validbit buffer but stage is wrong (stage, max) = (%d"
            ", %zu)",
            __FUNCTION__, stage, m_ImgValidBit[index].getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = m_ImgValidBit[index].images[stage].getImgBufLocked();
      break;
    case MfllBuffer_TnrStaIn:
      if (MFLL_UNLIKELY(
              m_ptrImgTnrStaIn &&
              (stage < 0 ||
               stage >= static_cast<int>(m_ptrImgTnrStaIn->getSize())))) {
        mfllLogE(
            "%s: get msbld_tnrs_in buffer but stage is wrong (stage, max) = "
            "(%d, "
            "%zu)",
            __FUNCTION__, stage, m_ptrImgTnrStaIn->getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = (m_ptrImgTnrStaIn ? m_ptrImgTnrStaIn->images[stage].getImgBufLocked()
                            : nullptr);
      break;
    case MfllBuffer_TnrStaOut:
      if (MFLL_UNLIKELY(
              m_ptrImgTnrStaOut &&
              (stage < 0 ||
               stage >= static_cast<int>(m_ptrImgTnrStaOut->getSize())))) {
        mfllLogE(
            "%s: get msbld_tnrs_out buffer but stage is wrong (stage, max) = "
            "(%d, "
            "%zu)",
            __FUNCTION__, stage, m_ptrImgTnrStaOut->getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = (m_ptrImgTnrStaOut
               ? m_ptrImgTnrStaOut->images[stage].getImgBufLocked()
               : nullptr);
      break;
    case MfllBuffer_TnrMotion:
      if (MFLL_UNLIKELY(stage < 0 ||
                        stage >= static_cast<int>(m_ImgTnrMotion.getSize()))) {
        mfllLogE(
            "%s: get msbld_tnr_motion buffer but stage is wrong (stage, max) = "
            "%d, %zu)",
            __FUNCTION__, stage, m_ImgTnrMotion.getSize());
        err = MfllErr_BadArgument;
        goto lbExit;
      }
      p = m_ImgTnrMotion.images[stage].getImgBufLocked();
      break;
    default:
      p = MfllCore::retrievePyramidBuffer(s, index, stage);
      break;
  }
lbExit:
  return p;
}

enum MfllErr MfllCore7p1::do_Init(const MfllConfig_t& cfg) {
  mfllLogD("MfllCore7p1: %s", __FUNCTION__);
  return MfllCore::do_Init(cfg);
}

enum MfllErr MfllCore7p1::do_AllocDsBuffer(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;

  err = MfllCore::do_AllocDsBuffer(void_index);

  const size_t pSize = MFLL_PYRAMID_SIZE;
  unsigned int width = 0;
  unsigned int height = 0;

  m_ImgValidBit[index].setSize(pSize - 1);

  // allocate mcds valid bit image: V5~V1
  if (index > 0 && index <= MFLL_MAX_DS_NUMBER) {
    for (size_t scale = 1; scale < m_ImgValidBit[index].getSize(); scale++) {
      if (MFLL_UNLIKELY(err != MfllErr_Ok))
        break;
      width = m_pyramidSize[scale].w;
      height = m_pyramidSize[scale].h;
      //
      // lock as critical section
      std::lock_guard<std::mutex> __l(
          m_ImgValidBit[index].images[scale].locker);

      std::shared_ptr<IMfllImageBuffer> pImg =
          m_ImgValidBit[index].images[scale].imgbuf;

      // if buffer hasn't been initialized, init it
      if (pImg.get() == nullptr) {
        mfllLogD3("allocate valid bit %u(%zu)", index, scale);
        // create confidence map
        NSCam::plugin::MfllBufferParam param(ImageFormat_Y8,
                          width, height, 16, 2, m_colorSpace);
        pImg = m_bufferManager->getMfllBuffer(
            param, NSCam::plugin::MfllBuf_ValidBits, index, scale);

        // pImg = createMcValidBit
        //     (width, height, PYRAMID_NAME("mcds_vb_", index, scale));
        if (MFLL_UNLIKELY(pImg.get() == nullptr)) {
          mfllLogE("create IMfllImageBuffer failed");
          err = MfllErr_UnexpectedError;
        } else {
          m_ImgValidBit[index].images[scale].imgbuf = pImg;
        }
      } else {
        mfllLogD3("valid bit has been initialized, ignore");
      }
    }
    // assign vb1 to vb0
    if (MFLL_LIKELY(err == MfllErr_Ok)) {
      //
      // lock as critical section
      std::lock_guard<std::mutex> __l0(m_ImgValidBit[index].images[0].locker);
      std::lock_guard<std::mutex> __l1(m_ImgValidBit[index].images[1].locker);

      m_ImgValidBit[index].images[0].imgbuf =
          m_ImgValidBit[index].images[1].imgbuf;
    }
  } else if (index > MFLL_MAX_DS_NUMBER) {
    unsigned int rIdx = index % MFLL_MAX_DS_NUMBER == 0
                              ? MFLL_MAX_DS_NUMBER
                              : index % MFLL_MAX_DS_NUMBER;
    m_ImgValidBit[index] = &m_ImgValidBit[rIdx];
    mfllLogD("valid bit[%u] re-use [%u]", index, rIdx);
  }

lbExit:
  return err;
}

enum MfllErr MfllCore7p1::do_AllocMsbldBuffer(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;

  const size_t pSize = MFLL_PYRAMID_SIZE;
  unsigned int width = 0;
  unsigned int height = 0;

  // allocate difference image: F6
  if (MFLL_LIKELY(err == MfllErr_Ok)) {
    mfllTraceName("alloc_idi");

    width = m_pyramidSize[pSize - 1].w;
    height = m_pyramidSize[pSize - 1].h;
    //
    // lock as critical section
    std::lock_guard<std::mutex> __l(m_imgDifferenceImage[index].locker);

    std::shared_ptr<IMfllImageBuffer> pImg = m_imgDifferenceImage[index].imgbuf;

    // if buffer hasn't been initialized, init it
    if (pImg.get() == nullptr) {
      mfllLogD3("allocate difference image %u", index);

      NSCam::plugin::MfllBufferParam param(ImageFormat_Nv21,
                                           width, height, 2, 2, m_colorSpace);
      pImg = m_bufferManager->getMfllBuffer(
          param, NSCam::plugin::MfllBuf_DifferenceMap, index, pSize - 1);
      // create difference map
      // pImg = createDifferenceImage(width, height,
      //                              PYRAMID_NAME("idi_", index, pSize - 1));
      if (MFLL_UNLIKELY(pImg.get() == nullptr)) {
        mfllLogE("create IMfllImageBuffer failed");
        err = MfllErr_UnexpectedError;
      } else {
        m_imgDifferenceImage[index].imgbuf = pImg;
      }
    } else {
      mfllLogD3("difference image has been initialized, ignore");
    }
  }

  // allocate tnr related buffers: T6~T0
  if (MFLL_LIKELY(err == MfllErr_Ok && index == 0)) {
    // allocate tnr statistics
    for (size_t k = 0; k < 2; k++) {
      m_ImgTnrSta[k].setSize(pSize);
      {
        for (size_t scale = 0; scale < m_ImgTnrSta[k].getSize(); scale++) {
          if (MFLL_UNLIKELY(err != MfllErr_Ok))
            break;
          mfllTraceName("alloc_tnr_sta");
          //
          // lock as critical section
          std::lock_guard<std::mutex> __l(m_ImgTnrSta[k].images[scale].locker);

          std::shared_ptr<IMfllImageBuffer> pImg =
              m_ImgTnrSta[k].images[scale].imgbuf;

          // if buffer hasn't been initialized, init it
          if (pImg.get() == nullptr) {
            mfllLogD3("allocate tnr sta %u(%zu)", index, scale);
            size_t width = 40,  height = 1;
            NSCam::plugin::MfllBufferParam param(ImageFormat_Sta32,
                          width, height, 1, 1, m_colorSpace);
            pImg = m_bufferManager->getMfllBuffer(
                param, NSCam::plugin::MfllBuf_TnrSta, k, scale);
            // create TNR Statistics
            // pImg = createTnrStatistics(
            //    PYRAMID_NAME("msbld_sta_", index, scale));
            if (MFLL_UNLIKELY(pImg.get() == nullptr)) {
              mfllLogE("create IMfllImageBuffer failed");
              err = MfllErr_UnexpectedError;
            } else {
              m_ImgTnrSta[k].images[scale].imgbuf = pImg;
            }
          } else {
            mfllLogD3("tnr sta has been initialized, ignore");
          }
        }
      }
    }
    // allocate tnr motion: M4~M0
    m_ImgTnrMotion.setSize(pSize - 1);
    {
      for (size_t scale = 1; scale < m_ImgTnrMotion.getSize(); scale++) {
        if (MFLL_UNLIKELY(err != MfllErr_Ok))
          break;
        mfllTraceName("alloc_tnr_motion");
        width = m_pyramidSize[scale].w;
        height = m_pyramidSize[scale].h;
        //
        // lock as critical section
        std::lock_guard<std::mutex> __l(m_ImgTnrMotion.images[scale].locker);

        std::shared_ptr<IMfllImageBuffer> pImg =
            m_ImgTnrMotion.images[scale].imgbuf;

        // if buffer hasn't been initialized, init it
        if (pImg.get() == nullptr) {
          mfllLogD3("allocate tnr motion %u(%zu)", index, scale);
          NSCam::plugin::MfllBufferParam param(ImageFormat_Y8,
                        width, height, 16, 16, m_colorSpace);
          pImg = m_bufferManager->getMfllBuffer(
              param, NSCam::plugin::MfllBuf_MotionMap, index, scale);
          // create TNR motion map
          // pImg = createTnrMotion(width, height,
          //        PYRAMID_NAME("msbld_motion_", index, scale));
          if (MFLL_UNLIKELY(pImg.get() == nullptr)) {
            mfllLogE("create IMfllImageBuffer failed");
            err = MfllErr_UnexpectedError;
          } else {
            m_ImgTnrMotion.images[scale].imgbuf = pImg;
          }
        } else {
          mfllLogD3("tnr motion has been initialized, ignore");
        }
      }
      m_ImgTnrMotion.images[0].imgbuf = m_ImgTnrMotion.images[1].imgbuf;
    }
  }

lbExit:
  return err;
}

enum MfllErr MfllCore7p1::do_AllocMemcWorking(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;

  err = MfllCore::do_AllocMemcWorking(void_index);

  // allocate confidence maps
  if (MFLL_LIKELY(err == MfllErr_Ok)) {
    mfllTraceName("alloc_confi_map");
    //
    // lock as critical section
    std::lock_guard<std::mutex> __l(m_imgConfidenceMaps[index].locker);

    std::shared_ptr<IMfllImageBuffer> pImg = m_imgConfidenceMaps[index].imgbuf;

    // if buffer hasn't been initialized, init it
    if (pImg.get() == nullptr) {
      mfllLogD3("allocate confidence map %u", index);
      // create confidence map
      pImg = createConfidenceMap((size_t)m_qwidth, (size_t)m_qheight,
                                 BUFFER_NAME("memc_conf_", index), index);
      if (MFLL_UNLIKELY(pImg.get() == nullptr)) {
        mfllLogE("create IMfllImageBuffer failed");
        err = MfllErr_UnexpectedError;
      } else {
        m_imgConfidenceMaps[index].imgbuf = pImg;
      }
    } else {
      mfllLogD3("confidence map has been initialized, ignore");
    }
  }

#if 1
  // allocate motion compensation mv
  if (MFLL_LIKELY(err == MfllErr_Ok)) {
    mfllTraceName("alloc_mv");
    //
    // lock as critical section
    std::lock_guard<std::mutex> __l(m_imgMotionCompensationMvs[index].locker);

    std::shared_ptr<IMfllImageBuffer> pImg =
        m_imgMotionCompensationMvs[index].imgbuf;

    // if buffer hasn't been initialized, init it
    if (pImg.get() == nullptr) {
      mfllLogD3("allocate MotionCompensationMv %u", index);
      // create motion vector
      pImg = createMcMotionVector((size_t)m_qwidth, (size_t)m_qheight,
                                  BUFFER_NAME("memc_mv_", index), index);
      if (MFLL_UNLIKELY(pImg.get() == nullptr)) {
        mfllLogE("create IMfllImageBuffer failed");
        err = MfllErr_UnexpectedError;
      } else {
        m_imgMotionCompensationMvs[index].imgbuf = pImg;
      }
    } else {
      mfllLogD3("MC MotionCompensationMv has been initialized, ignore");
    }
  }
#endif

  // allocate warping map
  if (MFLL_LIKELY(err == MfllErr_Ok)) {
    mfllTraceName("alloc_warping");
    //
    // lock as critical section
    std::lock_guard<std::mutex> __l(m_imgWarpingMap[index].locker);

    std::shared_ptr<IMfllImageBuffer> pImg = m_imgWarpingMap[index].imgbuf;

    // if buffer hasn't been initialized, init it
    if (pImg.get() == nullptr) {
      mfllLogD3("allocate Warping Map %u", index);
      // create warping map
      pImg = createMcWarpingMap((size_t)m_qwidth, (size_t)m_qheight,
                                BUFFER_NAME("memc_warping_", index), index);
      if (MFLL_UNLIKELY(pImg.get() == nullptr)) {
        mfllLogE("create IMfllImageBuffer failed");
        err = MfllErr_UnexpectedError;
      } else {
        m_imgWarpingMap[index].imgbuf = pImg;
      }
    } else {
      mfllLogD3("MC Warping Map has been initialized, ignore");
    }
  }

lbExit:
  return err;
}

enum MfllErr MfllCore7p1::do_AllocYuvGolden(JOB_VOID) {
  enum MfllErr err = MfllErr_Ok;

  err = MfllCore::do_AllocYuvGolden(__arg);

  return err;
}

enum MfllErr MfllCore7p1::do_MotionEstimation(void* void_index) {
  unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;
  std::string _log = std::string("start ME") + std::to_string(index);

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

    err = doAllocMemcWorking(reinterpret_cast<void*>((int64_t)memcIndex));
    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: allocate MEMC working buffer(%d) failed", __FUNCTION__,
               memcIndex);
      err = MfllErr_UnexpectedError;
      goto lbExit;
    }

    /* set motion vector */
    memc->setMotionVector(m_globalMv[index + 1].x, m_globalMv[index + 1].y);
    memc->setAlgorithmWorkingBuffer(m_imgMemc[memcIndex].imgbuf);
    // memc->setMeBaseImage(m_imgQYuvs[0].imgbuf);
    // memc->setMeRefImage(m_imgQYuvs[index + 1].imgbuf);

    memc->setMeBaseImage(m_imgBfmeYuvs[0].imgbuf);
    memc->setMeRefImage(m_imgBfmeYuvs[index + 1].imgbuf);
    // MEMC v1.1 new APIs
    memc->setConfidenceMapImage(m_imgConfidenceMaps[index].imgbuf);
    // MEMC v1.3 new APIs
    memc->setMotionCompensationMvImage(
        m_imgMotionCompensationMvs[index].imgbuf);
    // MEMC v2.0 new APIs
    memc->setWarpingMapImage(m_imgWarpingMap[index].imgbuf);
    // memc->setMotionVectorImage(m_imgMotionVector[index].imgbuf);
    memc->setCurrentIso(m_iso);
    // for dump
    MfllMiddlewareInfo_t __middlewareInfo = getMiddlewareInfo();
    memc->setMemcDump(__middlewareInfo.uniqueKey, 0, int32_t(index));

    err = memc->motionEstimation();
    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      memc->giveupMotionCompensation();
      mfllLogE("%s: IMfllMemc::motionEstimation failed, returns %d",
               __FUNCTION__, static_cast<int>(err));
      goto lbExit;
    }

    m_aryMemcFrameLevelConf[index] = memc->getMeFrameLevelConfidence();
    mfllLogD3("Update m_aryMemcFrameLevelConf[%u] = %d", index,
              m_aryMemcFrameLevelConf[index]);
  }

lbExit:
  return err;
}

enum MfllErr MfllCore7p1::do_MotionCompensation(void* void_index) {
#if 1
  unsigned int index = MFLL_VOID2UINT(void_index);
  if (m_imgConfidenceMaps[index].imgbuf.get())
    m_imgConfidenceMaps[index].imgbuf->syncCache();
  if (m_imgWarpingMap[index].imgbuf.get())
    m_imgWarpingMap[index].imgbuf->syncCache();
  return MfllErr_Ok;
#else
  unsigned int index = MFLL_VOID2UINT(void_index);
  auto err = MfllCore::do_MotionCompensation(void_index);
  // if compensation is OK and confidence map exists, we need sync it from
  // CPU cache buffer chunk to physical buffer chunk
  if (MFLL_LIKELY(err == MfllErr_Ok &&
                  m_imgConfidenceMaps[index].imgbuf.get())) {
    err = m_imgConfidenceMaps[index].imgbuf->syncCache();
  }
  return err;
#endif
}

enum MfllErr MfllCore7p1::do_EncodeBfme(void* void_index) {
  enum MfllErr err = MfllErr_Ok;

  const unsigned int index = MFLL_VOID2UINT(void_index);

  MfllOperationSync::getInstance()->addJob(MfllOperationSync::JOB_BFME);

  if (MFLL_UNLIKELY(index >= MFLL_MAX_FRAMES)) {
    mfllLogE("index:%d is out of frames index:%d, ignore it", index,
             MFLL_MAX_FRAMES);
    return MfllErr_BadArgument;
  } else {
    /* capture YUV */
    /* no raw or ignored */
    err = doAllocBfmeBuffer(reinterpret_cast<void*>((int64_t)index));

    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: alloc BFME buffer %u failed", __FUNCTION__, index);
      goto lbExit;
    } else {
      if (MFLL_UNLIKELY(m_spMfb.get() == NULL)) {
        mfllLogD3("%s: create IMfllMfb instance", __FUNCTION__);
        m_spMfb = IMfllMfb::createInstance();
        if (m_spMfb.get() == NULL) {
          mfllLogE("%s: m_spMfb is NULL", __FUNCTION__);
          err = MfllErr_CreateInstanceFailed;
          goto lbExit;
        }
      }

      /* tell MfllMfb what shot mode and post NR type is using */
      err = m_spMfb->init(m_sensorId);
      m_spMfb->setShotMode(m_shotMode);

      std::shared_ptr<IMfllImageBuffer> qyuv =
          m_imgQYuvs[index].getImgBufLocked();
      std::shared_ptr<IMfllImageBuffer> bfme =
          m_imgBfmeYuvs[index].getImgBufLocked();
      std::shared_ptr<IMfllImageBuffer> tncso =
          m_imgTncsoBuf[0].getImgBufLocked();

      err = m_spMfb->encodeMe(index, qyuv.get(), bfme.get(), tncso.get());

      if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
        mfllLogE("%s: Encode Bfme fail", __FUNCTION__);
        goto lbExit;
      }
    }
  }

lbExit:
  if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
    mfllLogD("%s: bypass MEMC/BLD (index = %u)", __FUNCTION__, index);
    m_bypass.bypassMotionEstimation[index] = 1;
    m_bypass.bypassMotionCompensation[index] = 1;
    m_bypass.bypassBlending[index] = 1;
  }

  return err;
}

enum MfllErr MfllCore7p1::do_EncodeDs(void* void_index) {
  enum MfllErr err = MfllErr_Ok;

  const unsigned int index = MFLL_VOID2UINT(void_index);

  MfllOperationSync::getInstance()->addJob(MfllOperationSync::JOB_DS);

  if (MFLL_UNLIKELY(index >= MFLL_MAX_FRAMES)) {
    mfllLogE("index:%d is out of frames index:%d, ignore it", index,
             MFLL_MAX_FRAMES);
    return MfllErr_BadArgument;
  } else {
    /* capture YUV */
    /* no raw or ignored */
    err = doAllocDsBuffer(reinterpret_cast<void*>((int64_t)index));

    // check if buffers are ready to use && qyuvs[index] exists
    bool bBuffersReady = [&]() {
      if (err != MfllErr_Ok)
        return false;
      size_t start = (index == 1) ? 0 : 1;
      for (size_t i = start; i < m_imgDsYuvs[index].getSize(); i++)
        if (m_imgDsYuvs[index].images[i].imgbuf.get() == nullptr)
          return false;

      /// otherwise, we need it
      return true;
    }();

    if (MFLL_UNLIKELY(!bBuffersReady)) {
      mfllLogE("%s: alloc DS buffer %u failed", __FUNCTION__, index);
      goto lbExit;
    } else {
      if (MFLL_UNLIKELY(m_spMfb.get() == NULL)) {
        mfllLogD3("%s: create IMfllMfb instance", __FUNCTION__);
        m_spMfb = IMfllMfb::createInstance();
        if (m_spMfb.get() == NULL) {
          mfllLogE("%s: m_spMfb is NULL", __FUNCTION__);
          err = MfllErr_CreateInstanceFailed;
          goto lbExit;
        }
      }

      /* tell MfllMfb what shot mode and post NR type is using */
      err = m_spMfb->init(m_sensorId);
      m_spMfb->setShotMode(m_shotMode);

      // assign full yuv to s0 for golden frame
      if (index == 0)
        m_imgDsYuvs[index].images[0].imgbuf = m_imgYuvs[index].imgbuf;
      // assign input full yuv buffer to s0 to re-use buffer
      if (index > 1)
        m_imgDsYuvs[index].images[0].imgbuf = m_imgYuvs[index-1].imgbuf;

      std::shared_ptr<IMfllImageBuffer> warping =
          (index == 0) ? nullptr : m_imgWarpingMap[index - 1].getImgBufLocked();
      vector<IMfllImageBuffer*> pyramid = m_imgDsYuvs[index].getBuffers();
      std::shared_ptr<IMfllImageBuffer> mc =
          (index == 0) ? nullptr : m_imgYuvs[index].getImgBufLocked();
      std::shared_ptr<IMfllImageBuffer> tncso =
          m_imgTncsoBuf[0].getImgBufLocked();
      std::shared_ptr<IMfllImageBuffer> vb1 =
          (index == 0) ? nullptr
                       : m_ImgValidBit[index].images[1].getImgBufLocked();

      err = m_spMfb->encodeDownScaling(index, pyramid, mc.get(), warping.get(),
                                       vb1.get());

      if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
        mfllLogE("%s: Encode Ds Pyramid fail", __FUNCTION__);
        goto lbExit;
      }
    }
  }

lbExit:
  if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
    mfllLogD("%s: bypass MEMC/BLD (index = %u)", __FUNCTION__, index);
    m_bypass.bypassMotionEstimation[index] = 1;
    m_bypass.bypassMotionCompensation[index] = 1;
    m_bypass.bypassBlending[index] = 1;
  }

  return err;
}

enum MfllErr MfllCore7p1::do_EncodeVb(void* void_index) {
  enum MfllErr err = MfllErr_Ok;

  const unsigned int index = MFLL_VOID2UINT(void_index);

  MfllOperationSync::getInstance()->addJob(MfllOperationSync::JOB_VB);

  if (MFLL_UNLIKELY(index >= MFLL_MAX_FRAMES)) {
    mfllLogE("index:%d is out of frames index:%d, ignore it", index,
             MFLL_MAX_FRAMES);
    return MfllErr_BadArgument;
  } else if (index == 0) {
    mfllLogD3("index:%d is no need to valid bits, bypass it", index);
  } else {
    /* capture YUV */
    /* no raw or ignored */
    err = doAllocDsBuffer(reinterpret_cast<void*>((int64_t)index));

    // check if buffers are ready to use && qyuvs[index] exists
    bool bBuffersReady = [&]() {
      if (err != MfllErr_Ok)
        return false;
      size_t start = 1;
      for (size_t i = start; i < m_ImgValidBit[index].getSize(); i++)
        if (m_ImgValidBit[index].images[i].imgbuf.get() == nullptr)
          return false;

      /// otherwise, we need it
      return true;
    }();

    if (MFLL_UNLIKELY(!bBuffersReady)) {
      mfllLogE("%s: alloc VB buffer %u failed", __FUNCTION__, index);
      goto lbExit;
    } else {
      if (MFLL_UNLIKELY(m_spMfb.get() == NULL)) {
        mfllLogD3("%s: create IMfllMfb instance", __FUNCTION__);
        m_spMfb = IMfllMfb::createInstance();
        if (m_spMfb.get() == NULL) {
          mfllLogE("%s: m_spMfb is NULL", __FUNCTION__);
          err = MfllErr_CreateInstanceFailed;
          goto lbExit;
        }
      }

      /* tell MfllMfb what shot mode and post NR type is using */
      err = m_spMfb->init(m_sensorId);
      m_spMfb->setShotMode(m_shotMode);

      // assign vb1 to vb0 for ars requirement
      m_ImgValidBit[index].images[0].imgbuf =
          m_ImgValidBit[index].images[1].imgbuf;

      vector<IMfllImageBuffer*> vb = m_ImgValidBit[index].getBuffers();

      err = m_spMfb->encodeDownScalingValidBit(index, vb);

      if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
        mfllLogE("%s: Encode VB Pyramid fail", __FUNCTION__);
        goto lbExit;
      }
    }
  }

lbExit:
  if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
    mfllLogD("%s: bypass MEMC/BLD (index = %u)", __FUNCTION__, index);
    m_bypass.bypassMotionEstimation[index] = 1;
    m_bypass.bypassMotionCompensation[index] = 1;
    m_bypass.bypassBlending[index] = 1;
  }

  return err;
}

enum MfllErr MfllCore7p1::do_MsBlending(void* void_index) {
  const unsigned int index = MFLL_VOID2UINT(void_index);
  enum MfllErr err = MfllErr_Ok;

  {
    MfllOperationSync::getInstance()->addJob(MfllOperationSync::JOB_MSBLD);

    err = doAllocMsbldBuffer(void_index);

    err = doAllocYuvWorking(NULL);
    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: allocate YUV working buffer failed", __FUNCTION__);
      goto lbExit;
    }

    err = doAllocWeighting(reinterpret_cast<void*>((int64_t)0));
    err = doAllocWeighting(reinterpret_cast<void*>((int64_t)1));

    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: allocate weighting buffer 0 or 1 failed", __FUNCTION__);
      goto lbExit;
    }

    if (MFLL_UNLIKELY(m_spMfb.get() == NULL)) {
      mfllLogD3("%s: create IMfllMfb instance", __FUNCTION__);
      m_spMfb = IMfllMfb::createInstance();
      if (m_spMfb.get() == NULL) {
        mfllLogE("%s: m_spMfb is NULL", __FUNCTION__);
        err = MfllErr_CreateInstanceFailed;
        goto lbExit;
      }
    }

    err = m_spMfb->init(m_sensorId);
    m_spMfb->setShotMode(m_shotMode);

    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: m_spMfb init failed with code %d", __FUNCTION__,
               static_cast<int>(err));
      goto lbExit;
    }

    if (m_blendedCount > 0) {
      swap<PyramidImages*>(m_ptrImgTnrStaIn, m_ptrImgTnrStaOut);
    } else {
      m_ptrImgTnrStaIn = &(m_ImgTnrSta[0]);
      m_ptrImgTnrStaOut = &(m_ImgTnrSta[1]);
    }

    /* do blending */
    mfllLogD3("%s: do Msbld now", __FUNCTION__);

    if (index + 2 == getFrameCapturedNum()) {
      m_ptrImgYuvBlended->images[0] = *m_ptrImgYuvMixed;
      mfllLogI("%s: last blend, point m_ptrImgYuvBlended[0] to Mixed, VA:%p",
        __FUNCTION__, m_ptrImgYuvBlended->images[0].imgbuf->getVa());
    }

    // to-do: ping-pong buffer
    vector<IMfllImageBuffer*> base = m_ptrImgYuvBase->getBuffers();
    vector<IMfllImageBuffer*> ref = m_ptrImgYuvRef->getBuffers();
    vector<IMfllImageBuffer*> out = m_ptrImgYuvBlended->getBuffers();
    vector<IMfllImageBuffer*> wt_in = m_ptrImgWeightingIn->getBuffers();
    vector<IMfllImageBuffer*> wt_out = m_ptrImgWeightingOut->getBuffers();
    // MSBLD index = DS index-1
    vector<IMfllImageBuffer*> vb = m_ImgValidBit[index + 1].getBuffers();
    vector<IMfllImageBuffer*> tnrs_in = m_ptrImgTnrStaIn->getBuffers();
    vector<IMfllImageBuffer*> tnrs_out = m_ptrImgTnrStaOut->getBuffers();
    vector<IMfllImageBuffer*> motion = m_ImgTnrMotion.getBuffers();

    std::shared_ptr<IMfllImageBuffer> tncso =
        m_imgTncsoBuf[0].getImgBufLocked();

    std::shared_ptr<IMfllImageBuffer> difference =
        m_imgDifferenceImage[index].getImgBufLocked();
    std::shared_ptr<IMfllImageBuffer> confmap =
        m_imgConfidenceMaps[index].getImgBufLocked();
    IMfllImageBuffer* dsFram = base.back() ? base.back() : NULL;

    std::shared_ptr<IMfllImageBuffer> thumbnail =
        m_ptrImgYuvThumbnail ? m_ptrImgYuvThumbnail->getImgBufLocked()
                             : nullptr;

    std::shared_ptr<IMfllImageBuffer> output2 =
        m_ptrImgYuvOutput2 ? m_ptrImgYuvOutput2->getImgBufLocked()
                           : nullptr;

    // allocate debug buffer if needed
    if (index + 2 >= getFrameCapturedNum()) {
      std::shared_ptr<IMfllImageBuffer> in_ref =
          m_ptrImgYuvBase->images[0].getImgBufLocked();
      std::shared_ptr<IMfllImageBuffer> out_ref =
          m_ptrImgYuvBlended->images[0].getImgBufLocked();

      if (in_ref.get() != nullptr && out_ref.get() != nullptr) {
        MINT32 bNdd = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.ndd.thdnum", 0);
        if (MFLL_UNLIKELY(MfllProperty::readProperty(Property_DumpYuv) > 0) ||
            MFLL_UNLIKELY(MfllProperty::readProperty(Property_DumpMfb) > 0) ||
            MFLL_UNLIKELY(MfllProperty::readProperty(Property_DumpMix) > 0) ||
            MFLL_UNLIKELY(MfllProperty::readProperty(Property_DumpMixOut) > 0)
            || bNdd > 0) {
          mfllLogD("%s: create after debug buffer for dump", __FUNCTION__);

          // lock as critical section
          std::lock_guard<std::mutex> __l(m_imgMixDebug.locker);
          std::shared_ptr<IMfllImageBuffer> pImg = m_imgMixDebug.imgbuf;

          mfllLogD3("allocate after debug buffer");
          // create confidence map
          pImg = createMixDebugBuffer(in_ref, out_ref, "MixDebugWorking");
          if (MFLL_UNLIKELY(pImg.get() == nullptr)) {
            mfllLogE("create IMfllImageBuffer failed");
          }
          m_imgMixDebug.imgbuf = pImg;
        } else {
          m_imgMixDebug.releaseBufLocked();
        }

        MINT32 bCSC = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.csc.enable", 0);

        std::shared_ptr<CaptureTuningProvider> tuning_provider =
          std::make_shared<CaptureTuningProvider>(m_sensorId);
        std::shared_ptr<SW_TOP_CONTROL_DATA_CSC> sp =
          tuning_provider->query<SW_TOP_CONTROL_DATA_CSC>(
          m_vMetaHal[0], NSIspTuning::EStage_AFBLD_F0, MFALSE, m_vMetaApp[0]);
        m_isCSCenable = (sp->CSC || bCSC) ? true : false;

        if (m_isCSCenable) {
          mfllLogD("%s: isCSCenable:%d, top ctrl:%d, adb:%d",
                __FUNCTION__, m_isCSCenable, sp->CSC, bCSC);
          {
            std::lock_guard<std::mutex> __l(m_imgCSCInBuf.locker);
            std::shared_ptr<IMfllImageBuffer> pImg = m_imgCSCInBuf.imgbuf;

            pImg = createCSCinputBuffer(out_ref, "CSC_IN");
            if (MFLL_UNLIKELY(pImg.get() == nullptr)) {
              mfllLogE("create IMfllImageBuffer failed");
            }
            m_imgCSCInBuf.imgbuf = pImg;
            mfllLogD("%s: overwrite origin buffer:%p as CSCIN buffer:%p",
                __FUNCTION__, out[0]->getVa(), m_imgCSCInBuf.imgbuf->getVa());
            out[0] = m_imgCSCInBuf.imgbuf.get();
          }
          if (output2) {
            std::lock_guard<std::mutex> __l(m_imgCSCInBuf2.locker);
            std::shared_ptr<IMfllImageBuffer> pImg = m_imgCSCInBuf2.imgbuf;

            pImg = createCSCinputBuffer(output2, "CSC_IN2");
            if (MFLL_UNLIKELY(pImg.get() == nullptr)) {
              mfllLogE("create IMfllImageBuffer failed");
            }
            m_imgCSCInBuf2.imgbuf = pImg;
            mfllLogD("%s: overwrite origin buffer:%p as CSCIN2 buffer:%p",
              __FUNCTION__, output2->getVa(), m_imgCSCInBuf2.imgbuf->getVa());
            output2 = m_imgCSCInBuf2.imgbuf;
          }
        }
        {
          NSCam::TuningUtils::scenariorecorder::ExecResultInput resultParam;
          MINT32 magicNo = 0;
          NSCam::IMetadata::getEntry<MINT32>(
              m_vMetaHal[0], MTK_P1NODE_PROCESSOR_MAGICNUM, magicNo);
          NSCam::TuningUtils::scenariorecorder::UserStaticInfo& staticInfo =
              resultParam.staticInfo;
          staticInfo.sensorId = m_sensorId;
          staticInfo.moduleId = NSCam::Utils::ULog::MOD_P2_CAPTURE_LIB_MFNR;
          resultParam.stageId = NSIspTuning::EStage_TR_CSC;
          resultParam.magicNum = magicNo;
          resultParam.decisionType =
              NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;
          resultParam.writeToHeadline = true;
          resultParam.isCapture = true;
          std::string s = m_isCSCenable ? "CSC: Enable"
                                        : "CSC: Disable";
          WRITE_EXECUTION_LOG_INTO_FILE(m_vMetaHal[0], resultParam, "%s",
                                        s.c_str());
        }
      }
    }
    // debug dump for after
    std::shared_ptr<IMfllImageBuffer> debug = m_imgMixDebug.getImgBufLocked();
    m_spMfb->setMixDebug(debug);

#if 1
    mfllLogD3("%s: syncCache", __FUNCTION__);
    // CPU -> HW
    if (difference.get())
      difference->syncCache();
    if (confmap.get())
      confmap->syncCache();
    if (dsFram)
      dsFram->syncCache();
#endif

    /**
     * while index == 0, which means the first time to blend, the input
     * weighting table should be sent
     */
    if (m_enableAIcolor.enable) {
      err = m_spMfb->encodeMultiScaleBlend_AIColor(
        index, base, ref, out, wt_in, wt_out, vb, tnrs_in, tnrs_out, motion,
        difference.get(), confmap.get(), tncso.get(),
        thumbnail ? thumbnail.get() : nullptr,
        m_yuvOutputCropRgn, m_yuvOutputTransform, m_thumbnailCropRgn,
        m_thumbnailTransform, output2 ? output2.get() : nullptr,
        m_yuvOutput2CropRgn, m_yuvOutput2Transform);
    } else {
      err = m_spMfb->encodeMultiScaleBlend(
        index, base, ref, out, wt_in, wt_out, vb, tnrs_in, tnrs_out, motion,
        difference.get(), confmap.get(), tncso.get(),
        thumbnail ? thumbnail.get() : nullptr,
        m_yuvOutputCropRgn, m_yuvOutputTransform, m_thumbnailCropRgn,
        m_thumbnailTransform, output2 ? output2.get() : nullptr,
        m_yuvOutput2CropRgn, m_yuvOutput2Transform);
    }

    if (m_isCSCenable) {
      IMfllImageBuffer* csc_input = out[0];
      IMfllImageBuffer* csc_input2 =
          output2 ? output2.get() : nullptr;

      IMfllImageBuffer* csc_output =
          m_ptrImgYuvBlended->images[0].getImgBufLocked().get();
      IMfllImageBuffer* csc_output2 =
        m_ptrImgYuvOutput2 ? m_ptrImgYuvOutput2->getImgBufLocked().get()
                           : nullptr;

      err = m_spMfb->encodeCSCconvertBits(
        index,
        csc_input,
        csc_input2,
        csc_output,
        csc_output2);
    }

    if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
      mfllLogE("%s: Mfb failed with code %d", __FUNCTION__,
               static_cast<int>(err));
      err = MfllErr_UnexpectedError;
      if (m_blendedCount > 0) {
        swap<PyramidImages*>(m_ptrImgTnrStaIn, m_ptrImgTnrStaOut);
      }
      goto lbExit;
    } else {
      m_blendedCount++;  // count blended frame
    }
  }

lbExit:
  return err;
}

enum MfllErr MfllCore7p1::do_AISeg(void* void_index) {
  mfllFunctionIn();
  enum MfllErr err = MfllErr_Ok;
  const unsigned int index = MFLL_VOID2UINT(void_index);

  NSCam::CaptureAIColor::ICaptureAIColor::ProcessInParam param;
  if (m_qwidth < m_enableAIcolor.limit_yuv_width ||
      m_qheight < m_enableAIcolor.limit_yuv_height ) {
    param.image = reinterpret_cast<mcam::IImageBuffer*>(
      m_imgYuvs[index].getImgBufLocked()->getImageBuffer());

    mfllLogD("process AI color with full size(%d, %d)",
      param.image->getImgSize().w, param.image->getImgSize().h);
  } else {
    param.image = reinterpret_cast<mcam::IImageBuffer*>(
      m_imgQYuvs[index].getImgBufLocked()->getImageBuffer());

    mfllLogD("process AI color with quarter size(%d, %d)",
      param.image->getImgSize().w, param.image->getImgSize().h);
  }
  m_spAiColor->process(param);

  mfllFunctionOut();
  return err;
}

unsigned int MfllCore7p1::getVersion() {
  return MFLL_MAKE_REVISION(ver_major, ver_minor, ver_featured);
}

std::string MfllCore7p1::getVersionString() {
  return mfll::makeRevisionString(ver_major, ver_minor, ver_featured);
}

vector<int> MfllCore7p1::getMemcFrameLvConfs() {
  return m_aryMemcFrameLevelConf;
}

std::shared_ptr<IMfllImageBuffer> MfllCore7p1::createDifferenceImage(
    size_t width,
    size_t height,
    const char* bufName) {
  mfllLogD3("%s: difference image  size = %zux%zu", __FUNCTION__, width,
            height);
  std::shared_ptr<IMfllImageBuffer> m =
      IMfllImageBuffer::createInstance(bufName);

  if (MFLL_UNLIKELY(m.get() == nullptr)) {
    mfllLogE("create difference image  IMfllImageBuffer failed");
    return nullptr;
  }
  m->setImageFormat(ImageFormat_Nv21);
  m->setResolution(width, height);
  m->setAligned(2, 2);
  auto err = m->initBuffer();
  if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
    mfllLogE("create difference image failed");
    return nullptr;
  }
  return m;
}

std::shared_ptr<IMfllImageBuffer> MfllCore7p1::createConfidenceMap(
    size_t width,
    size_t height,
    const char* bufName,
    unsigned int index) {
  unsigned int memcIndex = index % getMemcInstanceNum();

  MSize size;
  if (m_spMemc[memcIndex]->getAlgorithmConfMapSize(size) == MfllErr_Ok) {
    width = size.w;
    height = size.h;
  } else {
    // define in ARS
    mfllLogW("get memc ConfMap size fail, calculate by ourselves");
    width = width / 8;
    height = height / 8;
  }

  mfllLogD3("%s: Confidence Map size = %zux%zu", __FUNCTION__, width, height);

  NSCam::plugin::MfllBufferParam param(ImageFormat_Y8, width, height,
                                       2, 2, m_colorSpace);
  std::shared_ptr<IMfllImageBuffer> m = m_bufferManager->getMfllBuffer(
      param, NSCam::plugin::MfllBuf_MeConfMap, index);

  // std::shared_ptr<IMfllImageBuffer> m =
  //     IMfllImageBuffer::createInstance(bufName);

  // if (MFLL_UNLIKELY(m.get() == nullptr)) {
  //   mfllLogE("create confidence map IMfllImageBuffer failed");
  //   return nullptr;
  // }
  // m->setImageFormat(ImageFormat_Y8);
  // m->setResolution(width, height);
  // m->setAligned(2, 2);
  // auto err = m->initBuffer();
  // if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
  //   mfllLogE("create confidence map failed");
  //   return nullptr;
  // }
  return m;
}

std::shared_ptr<IMfllImageBuffer> MfllCore7p1::createMcMotionVector(
    size_t width,
    size_t height,
    const char* bufName,
    unsigned int index) {
  unsigned int memcIndex = index % getMemcInstanceNum();
  MSize size;
  if (m_spMemc[memcIndex]->getAlgorithmMotionVecSize(size) == MfllErr_Ok) {
    width = size.w;
    height = size.h;
  } else {
    mfllLogW("get memc motion vector size fail, calculate by ourselves");
  }

  mfllLogD3("%s: Motion Vector size = %zux%zux4", __FUNCTION__, width, height);

  NSCam::plugin::MfllBufferParam param(ImageFormat_Sta32, width, height,
                                       2, 2, m_colorSpace);
  std::shared_ptr<IMfllImageBuffer> m = m_bufferManager->getMfllBuffer(
      param, NSCam::plugin::MfllBuf_MeMotionVec, index);

  // std::shared_ptr<IMfllImageBuffer> m =
  //     IMfllImageBuffer::createInstance(bufName);

  // if (MFLL_UNLIKELY(m.get() == nullptr)) {
  //   mfllLogE("create Motion Vector IMfllImageBuffer failed");
  //   return nullptr;
  // }
  // m->setImageFormat(ImageFormat_Sta32);
  // m->setResolution(width, height);
  // m->setAligned(2, 2);
  // auto err = m->initBuffer();
  // if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
  //   mfllLogE("create Motion Vector failed");
  //   return nullptr;
  // }
  return m;
}

std::shared_ptr<IMfllImageBuffer> MfllCore7p1::createMcWarpingMap(
    size_t width,
    size_t height,
    const char* bufName,
    unsigned int index) {
  unsigned int memcIndex = index % getMemcInstanceNum();
  MSize size;
  if (m_spMemc[memcIndex]->getAlgorithmWarpMapSize(size) == MfllErr_Ok) {
    width = size.w;
    height = size.h;
  } else {
    // define in ARS
    mfllLogW("get memc ConfMap size fail, calculate by ourselves");

    if (MFLL_UNLIKELY(isHighResolution(MSize(m_width, m_height)))) {
      width = width / 4 + 1;
      height = height / 4 + 1;
    } else {
      width = (width / 4) * 2 + 1;
      height = (height / 4) * 2 + 1;
    }
  }

  mfllLogD3("%s: Warping Map size = %zux%zux4", __FUNCTION__, width, height);
  NSCam::plugin::MfllBufferParam param(ImageFormat_Warp_2Plane,
                                 width, height, 4, 1, m_colorSpace);
  std::shared_ptr<IMfllImageBuffer> m = m_bufferManager->getMfllBuffer(
      param, NSCam::plugin::MfllBuf_MeWarpMap, index);

  // std::shared_ptr<IMfllImageBuffer> m =
  //     IMfllImageBuffer::createInstance(bufName);

  // if (MFLL_UNLIKELY(m.get() == nullptr)) {
  //   mfllLogE("create Warping Map IMfllImageBuffer failed");
  //   return nullptr;
  // }
  // m->setImageFormat(ImageFormat_Warp_2Plane);
  // m->setResolution(width, height);
  // m->setAligned(4, 1);  // isp 7sp warping map need 16 byte align
  // auto err = m->initBuffer();
  // if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
  //   mfllLogE("create Warping Map failed");
  //   return nullptr;
  // }
  return m;
}

std::shared_ptr<IMfllImageBuffer> MfllCore7p1::createMixDebugBuffer(
    std::shared_ptr<IMfllImageBuffer> src,
    std::shared_ptr<IMfllImageBuffer> bld,
    const char* bufName) {
  if (MFLL_UNLIKELY(src == nullptr)) {
    mfllLogE("create Mix debug IMfllImageBuffer failed, due to src is null");
    return nullptr;
  }
  if (MFLL_UNLIKELY(bld == nullptr)) {
    mfllLogE("create Mix debug IMfllImageBuffer failed, due to bld is null");
    return nullptr;
  }

  std::shared_ptr<IMfllImageBuffer> m =
      IMfllImageBuffer::createInstance(bufName);
  if (MFLL_UNLIKELY(m.get() == nullptr)) {
    mfllLogE("create Mix debug IMfllImageBuffer failed");
    return nullptr;
  }

  size_t width = src->getWidth();
  size_t height = src->getHeight();
  size_t widthAligned = src->getAlignedWidth();
  size_t heightAligned = src->getAlignedHeight();
  ImageFormat format = MFLL_IMAGE_FORMAT_AFBLD;

  mfllLogD("%s: Mix debug size = %zux%zu, aligned = %zux%zu, mfll_mft = %d",
           __FUNCTION__, width, height, widthAligned, heightAligned, format);

  m->setImageFormat(format);
  m->setResolution(width, height);
  m->setAligned(widthAligned, heightAligned);
  auto err = m->initBuffer();
  if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
    mfllLogE("create Mix debug failed");
    return nullptr;
  }
  return m;
}


std::shared_ptr<IMfllImageBuffer> MfllCore7p1::createCSCinputBuffer(
      std::shared_ptr<IMfllImageBuffer> out,
      const char* bufName) {
  std::shared_ptr<IMfllImageBuffer> m =
      IMfllImageBuffer::createInstance(bufName);
  if (MFLL_UNLIKELY(m.get() == nullptr)) {
    mfllLogE("create Mix debug IMfllImageBuffer failed");
    return nullptr;
  }

  size_t width = out->getWidth();
  size_t height = out->getHeight();
  size_t widthAligned = 64;
  size_t heightAligned = 4;
  ImageFormat format = (width % 4 != 0 || height % 4 != 0) ?
                      ImageFormat_YUV_P010_UP : MFLL_IMAGE_FORMAT_AFBLD;

  mfllLogD("%s: allocate %s size = %zux%zu, aligned = %zux%zu, mfll_mft = %d",
    __FUNCTION__, bufName, width, height, widthAligned, heightAligned, format);
  m->setImageColorSpace(m_colorSpace);
  m->setImageFormat(format);
  m->setResolution(width, height);
  m->setAligned(widthAligned, heightAligned);
  auto err = m->initBuffer();
  if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
    mfllLogE("create %s failed", bufName);
    return nullptr;
  }
  return m;
}

std::shared_ptr<IMfllImageBuffer> MfllCore7p1::createMcValidBit(
  size_t width, size_t height, const char* bufName) {
  mfllLogD3("%s: MC Valid Bit size = %zux%zu", __FUNCTION__, width, height);
  std::shared_ptr<IMfllImageBuffer> m =
      IMfllImageBuffer::createInstance(bufName);

  if (MFLL_UNLIKELY(m.get() == nullptr)) {
    mfllLogE("create MC Valid Bit failed");
    return nullptr;
  }
  m->setImageFormat(ImageFormat_Y8);
  m->setResolution(width, height);
  m->setAligned(16, 2);
  auto err = m->initBuffer();
  if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
    mfllLogE("create MC Valid Bit failed");
    return nullptr;
  }
  return m;
}

std::shared_ptr<IMfllImageBuffer> MfllCore7p1::createTnrStatistics(
    const char* bufName) {
  // define in ARS
  size_t width = 40;
  size_t height = 1;

  mfllLogD3("%s: TNR statistics size = %zux%zux4", __FUNCTION__, width, height);
  std::shared_ptr<IMfllImageBuffer> m =
      IMfllImageBuffer::createInstance(bufName);

  if (MFLL_UNLIKELY(m.get() == nullptr)) {
    mfllLogE("create TNR statistics IMfllImageBuffer failed");
    return nullptr;
  }
  m->setImageFormat(ImageFormat_Sta32);
  m->setResolution(width, height);
  m->setAligned(1, 1);
  auto err = m->initBuffer();
  if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
    mfllLogE("create TNR statistics failed");
    return nullptr;
  }
  return m;
}

std::shared_ptr<IMfllImageBuffer>
MfllCore7p1::createTnrMotion(size_t width, size_t height, const char* bufName) {
  mfllLogD3("%s: TNR Motion size = %zux%zu", __FUNCTION__, width, height);
  std::shared_ptr<IMfllImageBuffer> m =
      IMfllImageBuffer::createInstance(bufName);

  if (MFLL_UNLIKELY(m.get() == nullptr)) {
    mfllLogE("create TNR Motion failed");
    return nullptr;
  }
  m->setImageFormat(ImageFormat_Y8);
  m->setResolution(width, height);
  m->setAligned(16, 16);
  auto err = m->initBuffer();
  if (MFLL_UNLIKELY(err != MfllErr_Ok)) {
    mfllLogE("create TNR Motion failed");
    return nullptr;
  }
  return m;
}
}; /* namespace mfll */
