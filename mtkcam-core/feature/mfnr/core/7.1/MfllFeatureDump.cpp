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
 * MediaTek Inc. (C) 2016. All rights reserved.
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
#define LOG_TAG "MfllCore/Dump"

#include "MfllFeatureDump.h"
#include <mtkcam-core/feature/mfnr/MfllLog.h>
#include "MfllCore.h"

#include <deque>
#include <string>
#include <vector>
#include <memory>

using std::string;
using std::to_string;
using std::vector;
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::eSensorId;
using NSCam::TuningUtils::NddData;
using NSCam::TuningUtils::INdd;
using NSIspTuning::EStage_T;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;

namespace mfll {

#ifndef MFLL_PYRAMID_SIZE
#define MFLL_PYRAMID_SIZE MFLL_MAX_PYRAMID_SIZE
#endif

static const char* __get_ext_name(IMfllImageBuffer* pImg) {
  switch (pImg->getImageFormat()) {
    case ImageFormat_Yuy2:
      return "yuy2";
    case ImageFormat_Raw12:
      return "raw12";
    case ImageFormat_Raw10:
      return "raw";
    case ImageFormat_Raw8:
      return "raw8";
    case ImageFormat_Yv16:
      return "yv16";
    case ImageFormat_I422:
      return "i422";
    case ImageFormat_I420:
      return "i420";
    case ImageFormat_Y8:
      return "y";
    case ImageFormat_Nv21:
      return "nv21";
    case ImageFormat_Nv12:
      return "nv12";
    case ImageFormat_YUV_P010:
      return "packed_word";
    case ImageFormat_YUV_P012:
      return "packed_word";
    case ImageFormat_YUV_P012_UP:
      return "packed_word";
    case ImageFormat_Nv16:
      return "nv16";
    case ImageFormat_Sta32:
      return "sta32";
    default:
      break;
  }
  return "unknown";
}

/* if extName is nullptr, this method looks up the extension name from
 * __get_ext_name */
static MfllErr __dump_image(IMfllImageBuffer* pImg,
                            const char* /*prefix*/,
                            const char* stageName,
                            const char* bufferName,
                            const char* extName,
                            const MfllMiddlewareInfo_t& info,
                            bool commonDump) {
  if (pImg == nullptr) {
    mfllLogE("dump img is null ptr!!");
    return MfllErr_NullPointer;
  }

  // prefix, folder + file pattern
  string _f = MFLL_DUMP_DEFAUL_PATH;
  bool isYUV10 = pImg->getImageFormat() == ImageFormat_YUV_P010;
  bool isYUV12 = (pImg->getImageFormat() == ImageFormat_YUV_P012) ||
                 (pImg->getImageFormat() == ImageFormat_YUV_P012_UP);
  string bayerOrder = (isYUV10 || isYUV12) ? "s0" : to_string(info.bayerOrder);
  int iBits = info.rawBitNum;

  if (isYUV10)
    iBits = 10;
  if (isYUV12)
    iBits = 12;

  if (isYUV10 || isYUV12)
    _f += string(MFLL_DUMP_FILE_NAME_RAW_ALIGNMENT);
  else
    _f += string(MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT);

  auto rp = [&_f](string token, string value) {
    auto pos = _f.find(token);
    if (pos != std::string::npos) {
      _f.replace(pos, token.length(), value);
    }
  };

  char strbuf[256] = {0};

  // width, height
  rp(MFLL_DUMP_PATTERN_WIDTH, to_string(pImg->getWidth()));
  rp(MFLL_DUMP_PATTERN_HEIGHT, to_string(pImg->getHeight()));

  // iso, shutterUs
  rp(MFLL_DUMP_PATTERN_ISO, to_string(info.iso));
  rp(MFLL_DUMP_PATTERN_EXP, to_string(info.shutterUs));

  // uniqueKey
  if (::snprintf(strbuf, sizeof(strbuf) - 1, "%09d", info.uniqueKey) >= 0)
    rp(MFLL_DUMP_PATTERN_UNIQUEKEY, strbuf);

  // frame numbuer
  if (::snprintf(strbuf, sizeof(strbuf) - 1, "%04d", info.frameKey) >= 0)
    rp(MFLL_DUMP_PATTERN_FRAMENUM, strbuf);

  // request number
  if (::snprintf(strbuf, sizeof(strbuf) - 1, "%04d", info.requestKey) >= 0)
    rp(MFLL_DUMP_PATTERN_REQUESTNUM, strbuf);

  // stage name, buffer name, extension name
  rp(MFLL_DUMP_PATTERN_STAGE, stageName);
  rp(MFLL_DUMP_PATTERN_BUFFERNAME, bufferName);
  rp(MFLL_DUMP_PATTERN_EXTENSION,
     extName == nullptr ? __get_ext_name(pImg) : extName);

  // PW-PH-BW
  rp(MFLL_DUMP_PATTERN_ALIGNWIDTH, to_string(pImg->getAlignedWidth()));
  rp(MFLL_DUMP_PATTERN_ALIGNHEIGHT, to_string(pImg->getAlignedHeight()));
  rp(MFLL_DUMP_PATTERN_STRIDE, to_string(pImg->getBufStridesInBytes(0)));

  // bayer order, raw bit num, sensor id
  mfllLogD("bayerOrder=%d, bit=%d", info.bayerOrder, iBits);
  rp(MFLL_DUMP_PATTERN_BAYERORDER, bayerOrder);
  rp(MFLL_DUMP_PATTERN_BITS, to_string(iBits));

  mfllLogD("save image %s, commonDump(%d)", _f.c_str(), commonDump);

  return pImg->saveFile(_f.c_str(), commonDump);
}

static std::vector<enum EventType> EVENTS_TO_LISTEN_INITIALIZER(void) {
  std::vector<enum EventType> v;
#define LISTEN(x) v.push_back(x)
  /* release RAW buffers if necessary */
  LISTEN(EventType_CaptureRaw);
  LISTEN(EventType_CaptureRrzo);
  LISTEN(EventType_CaptureYuvQ);
  LISTEN(EventType_CaptureBfme);
  LISTEN(EventType_CaptureDs);
  LISTEN(EventType_CaptureVb);
  LISTEN(EventType_Blending);

  /* release ME/MC related buffers */
  LISTEN(EventType_MotionCompensation);
#undef LISTEN
  return v;
}

static vector<enum EventType> g_eventsToListen = EVENTS_TO_LISTEN_INITIALIZER();

MfllFeatureDump::MfllFeatureDump(void) : m_filepath(MFLL_DUMP_DEFAUL_PATH) {
  memset(&m_dumpFlag, 0, sizeof(m_dumpFlag));
}

MfllFeatureDump::~MfllFeatureDump(void) {}

void MfllFeatureDump::onEvent(enum EventType /* t */,
                              MfllEventStatus_t& /* status */,
                              void* /* mfllCore */,
                              void* /* param1 */,
                              void* /* param2 */
) {}

void MfllFeatureDump::doneEvent(enum EventType t,
                                MfllEventStatus_t& status,
                                void* mfllCore,
                                void* param1,
                                void* param2) {
  enum MfllErr err = MfllErr_Ok;
  IMfllCore* c = static_cast<IMfllCore*>(mfllCore);
  unsigned int index = MFLL_VOID2UINT(param1);
  MfllMiddlewareInfo_t info = c->getMiddlewareInfo();
  info.frameKey = static_cast<int>(index);

  mfllLogD("doneEvent: %s. index = %u, status.ignore = %d",
    IMfllCore::getEventTypeName(t), index, status.ignore);
  if (status.ignore) {
    mfllLogD("skip dump due to status.ignore = %d", status.ignore);
    return;
  }

  std::deque<IMetadata*> vMetaHal = c->getMetaHal();
  if (index >= vMetaHal.size()) {
    mfllLogE("index:%d is > metasize:%zu", index, vMetaHal.size());
    return;
  } else {
    mfllLogD3("dump use meta:%p", reinterpret_cast<void*>(vMetaHal[index]));
  }

  DumpData dumpData = DumpData(eModule::kDEBUGPORT,
                               EStage_Default,
                               c->getSensorId());
  mcam::IImageBuffer* pImgBuf = nullptr;

  switch (t) {
    case EventType_Capture:
      break;

    case EventType_CaptureBfme:
      // MFNR internal dump
      if (m_dumpFlag.yuv) {
        mfllLogD3("MFNR internal dump BFME");
        __dump_image(c->retrieveBuffer(MfllBuffer_QYuv, index).get(),
                     MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT, "bfme", "input",
                     nullptr, info, true);

        __dump_image(c->retrieveBuffer(MfllBuffer_BfmeYuv, index).get(),
                     MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT, "bfme", "output",
                     nullptr, info, true);
      }

      /* BFME intput Qyuv */
      {
        if (c->retrieveBuffer(MfllBuffer_QYuv, index).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_QYuv, index)->getImageBuffer());
          dumpData.mPort = eModule::kIMGI_D1;
          dumpData.mStage = EStage_T::EStage_BFME;
          CaptureNddProvider::dump(
            "MFNR BFME IMGI", *(vMetaHal[index]), pImgBuf, dumpData);
        }
      }
      /* BFME output yuv */
      {
        if (c->retrieveBuffer(MfllBuffer_BfmeYuv, index).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_BfmeYuv, index)->getImageBuffer());
          dumpData.mPort = eModule::kIMG2O;
          dumpData.mStage = EStage_T::EStage_BFME;
          CaptureNddProvider::dump(
            "MFNR BFME IMG2O", *(vMetaHal[index]), pImgBuf, dumpData);
        }
      }
      break;

    case EventType_CaptureDs:
      mfllLogD("case EventType_CaptureDs");
      dumpDsStage(reinterpret_cast<IMfllCore*>(mfllCore),
                  MFLL_VOID2INT(param1));
      break;

    case EventType_CaptureVb:
      mfllLogD("case EventType_CaptureVb");
      if (index > 0) {
        {
          if (m_dumpFlag.yuv) {
            mfllLogD3("MFNR internal dump valid bits");
            for (int scale = 0; scale < MFLL_PYRAMID_SIZE - 1; scale++) {
              string name = "ps" + to_string(scale);
              __dump_image(
                  c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, scale)
                      .get(),
                  MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT, "validBits",
                  name.c_str(), nullptr, info, true);
            }
          }
        }
        /* valid bits output */
        {
          for (int scale = 0; scale < MFLL_PYRAMID_SIZE - 1; scale++) {
            dumpData.mStage = scale < 5 ? EStage_T::EStage_DS_VBI_V2
                                        : EStage_T::EStage_DS_VBI_V5;
            switch (scale) {
              case 0:
              case 1:
                dumpData.mPort = eModule::kIMGI_T1;
                break;
              case 2:
                dumpData.mPort = eModule::kYUVO_T2;
                break;
              case 3:
                dumpData.mPort = eModule::kYUVO_T3;
                break;
              case 4:
                dumpData.mPort = eModule::kYUVO_T4;
                break;
              case 5:
                dumpData.mPort = eModule::kYUVO_T2;
                break;
              default:
                mfllLogE("index:%u, scale:%d is out of default!!",
                          index, scale);
                break;
            }

            if (c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, scale)
                    .get()) {
              pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
                  c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, scale)
                      ->getImageBuffer());
              CaptureNddProvider::dump(
                "MFNR valid bits", *(vMetaHal[index]), pImgBuf, dumpData);
            }
          }
          /* VBI_V5 input */
          {
            dumpData.mStage = EStage_T::EStage_DS_VBI_V5;
            dumpData.mPort = eModule::kIMGI_T1;

            if (c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, 4).get()) {
              pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
                  c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, 4)
                      ->getImageBuffer());
              CaptureNddProvider::dump(
                "MFNR VBI_V5 IMGI", *(vMetaHal[index]), pImgBuf, dumpData);
            }
          }
        }
      } else {
        mfllLogD3("index:%u don't have valid bits", index);
      }
      break;

    case EventType_Blending:
      mfllLogD("case EventType_Blending");
      dumpMsfStage(reinterpret_cast<IMfllCore*>(mfllCore),
                   MFLL_VOID2INT(param1));

      break;

    case EventType_MotionCompensation:
      mfllLogD("case EventType_MotionCompensation");
      if (index + 1 < vMetaHal.size()) {
        mfllLogD3("MotionEstimation should have index+1");
      }

      // MFNR internal dump
      if (m_dumpFlag.yuv) {
        // dump confidence map if exists
        auto confMap = c->retrieveBuffer(MfllBuffer_ConfidenceMap,
                                         index);  // start from index 0
        if (confMap.get()) {
          __dump_image(confMap.get(), MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT,
                       "memc", "conf", "y", info, false);
        }

        // dump motion compensation warping map if exists
        auto warping = c->retrieveBuffer(MfllBuffer_WarpingMap,
                                         index);  // start from index 0
        if (warping.get()) {
          __dump_image(warping.get(), MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT,
                       "memc", "warping", "sta32", info, true);
        }
      }

      /* SWME Base Image */
      {
        dumpData.mPort = eModule::kSWME_IN_BASE;
        dumpData.mStage = EStage_T::EStage_SWME;

        if (c->retrieveBuffer(MfllBuffer_BfmeYuv, 0).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_BfmeYuv, 0)->getImageBuffer());
          CaptureNddProvider::dump(
            "MFNR SWME base img", *(vMetaHal[index + 1]), pImgBuf, dumpData);
        }
      }
      /* SWME Ref Image */
      {
        dumpData.mPort = eModule::kSWME_IN_REF;
        dumpData.mStage = EStage_T::EStage_SWME;

        if (c->retrieveBuffer(MfllBuffer_BfmeYuv, index + 1).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_BfmeYuv, index + 1)
                  ->getImageBuffer());
          CaptureNddProvider::dump(
            "MFNR SWME ref img", *(vMetaHal[index + 1]), pImgBuf, dumpData);
        }
      }
      /* SWME Confidence Map */
      {
        dumpData.mPort = eModule::kSWME_CONF_MAP;
        dumpData.mStage = EStage_T::EStage_SWME;

        if (c->retrieveBuffer(MfllBuffer_ConfidenceMap, index).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_ConfidenceMap, index)
                  ->getImageBuffer());
          CaptureNddProvider::dump(
            "MFNR SWME Conf map", *(vMetaHal[index + 1]), pImgBuf, dumpData);
        }
      }
      /* SWME Warp Map */
      {
        dumpData.mPort = eModule::kSWME_WPEX_MAP;
        dumpData.mStage = EStage_T::EStage_SWME;

        if (c->retrieveBuffer(MfllBuffer_WarpingMap, index).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_WarpingMap, index)
                  ->getImageBuffer());
          CaptureNddProvider::dump(
            "MFNR SWME Warp map", *(vMetaHal[index + 1]), pImgBuf, dumpData);
        }
      }
      break;
    default:
      mfllLogD("case default");
      // do nothing
      break;
  }  // switch(t)
}

vector<enum EventType> MfllFeatureDump::getListenedEventTypes(void) {
  return g_eventsToListen;
}

void MfllFeatureDump::dump_image(IMfllImageBuffer* /* pImg */,
                                 const DumpStage& /* stage */,
                                 const char* /* name */,
                                 int /* number */) {}

void MfllFeatureDump::dumpCapture(IMfllCore* /* pCore */) {}

void MfllFeatureDump::dumpBaseStage(IMfllCore* /* pCore */) {}

void MfllFeatureDump::dumpMfbStage(IMfllCore* /* pCore */, int /* index */) {}

void MfllFeatureDump::dumpDsStage(IMfllCore* pCore, int index) {
  mfllAutoLogFunc();

  enum MfllErr err = MfllErr_Ok;
  MfllCore* c = reinterpret_cast<MfllCore*>(pCore);
  MfllMiddlewareInfo_t info = pCore->getMiddlewareInfo();
  info.frameKey = index;

  auto dp = [&](IMfllImageBuffer* pBuf, const char* bufferName, bool commonDump,
                const char* extName = nullptr) {
    __dump_image(pBuf, MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT, "ds", bufferName,
                 extName, info, commonDump);
  };

  {  // MFNR Internal dump
    if (m_dumpFlag.mfb) {
      mfllLogD3("MFNR internal dump DS");
      dp(c->retrievePyramidBuffer(MfllBuffer_FullSizeYuv, index).get(),
         "ds-input", true /*, "packed_word"*/);

      for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
        string name = "ps" + to_string(scale);
        dp(c->retrievePyramidBuffer(MfllBuffer_DsYuv, index, scale).get(),
           name.c_str(), true /*, "packed_word"*/);
      }
    }
  }

  {
    std::deque<IMetadata*> vMetaHal = c->getMetaHal();
    if (index >= vMetaHal.size()) {
      mfllLogE("index:%d is > metasize:%zu", index, vMetaHal.size());
    } else {
      mfllLogD3("dump use meta:%p", reinterpret_cast<void*>(vMetaHal[index]));
    }
    DumpData dumpData = DumpData(eModule::kDEBUGPORT,
                                 EStage_Default,
                                 c->getSensorId());
    mcam::IImageBuffer* pImgBuf = nullptr;

    if (index == 0) {
      /* DS input */
      dumpData.mStage = EStage_T::EStage_DS;
      dumpData.mLayer = 0;
      dumpData.mPort = eModule::kIMGI_T1;
      auto fullyuv = c->retrievePyramidBuffer(MfllBuffer_FullSizeYuv, index);
      if (fullyuv.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            fullyuv->getImageBuffer());

        CaptureNddProvider::dump(
          "MFNR DS IMGI", *(vMetaHal[index]), pImgBuf, dumpData);
      }
      /* DS 2run input */
      dumpData.mStage = EStage_T::EStage_DS;
      dumpData.mLayer = 1;
      dumpData.mPort = eModule::kIMGI_T1;
      auto ds2_in = c->retrievePyramidBuffer(MfllBuffer_DsYuv, index, 3);
      if (ds2_in.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            ds2_in->getImageBuffer());

        CaptureNddProvider::dump(
          "MFNR DS2 IMGI", *(vMetaHal[index]), pImgBuf, dumpData);
      }
    } else if (index > 0) {
      /* MCDS input */
      dumpData.mStage = EStage_T::EStage_MCDS_F1;
      dumpData.mPort = eModule::kWPECI;
      auto fullyuv = c->retrievePyramidBuffer(MfllBuffer_FullSizeYuv, index);
      if (fullyuv.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            fullyuv->getImageBuffer());
        CaptureNddProvider::dump(
          "MFNR MCDS WPEI", *(vMetaHal[index]), pImgBuf, dumpData);
      }

      /* MCDS 2nd run input */
      dumpData.mStage = EStage_T::EStage_DS;
      dumpData.mPort = eModule::kIMGI_T1;
      auto mcds2_in = c->retrievePyramidBuffer(MfllBuffer_DsYuv, index, 3);
      if (mcds2_in.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            mcds2_in->getImageBuffer());
        CaptureNddProvider::dump(
          "MFNR MCDS2 IMGI", *(vMetaHal[index]), pImgBuf, dumpData);
      }

      /* MCDS warping map */
      dumpData.mStage = EStage_T::EStage_MCDS_F1;
      dumpData.mPort = eModule::kWPEC_MAP_X;
      if (c->retrieveBuffer(MfllBuffer_WarpingMap, index - 1).get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            c->retrieveBuffer(MfllBuffer_WarpingMap, index - 1)
                ->getImageBuffer());
        CaptureNddProvider::dump(
          "MFNR MCDS warp map", *(vMetaHal[index]), pImgBuf, dumpData);
      } else {
        mfllLogE("%s: warp map[%d] is null, skip dump", __FUNCTION__,
                 index - 1);
      }

      /* MCDS yuvo_T5 vbi */
      dumpData.mStage = EStage_T::EStage_MCDS_F1;
      dumpData.mPort = eModule::kYUVO_T5;
      if (c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, 0).get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, 0)
                ->getImageBuffer());
        CaptureNddProvider::dump(
          "MFNR MCDS vbi out", *(vMetaHal[index]), pImgBuf, dumpData);
      } else {
        mfllLogE("%s: mcds vbi output[%d] is null, skip dump", __FUNCTION__,
                 index - 1);
      }
    }

    /* DS/MCDS downscaled frame */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
      dumpData.mStage = index == 0
                       ? EStage_T::EStage_DS
                       : scale > 3 ? EStage_T::EStage_DS
                                   : EStage_T::EStage_MCDS_F1;

      switch (scale) {
        case 0:
          dumpData.mPort = index == 0 ? eModule::kYUVO_T1
                            : eModule::kWPECO;  // ref frame
          break;
        case 1:
          dumpData.mPort = eModule::kYUVO_T2;
          break;
        case 2:
          dumpData.mPort = eModule::kYUVO_T3;
          break;
        case 3:
          dumpData.mPort = eModule::kYUVO_T4;
          break;
        case 4:
          dumpData.mPort = eModule::kYUVO_T2;
          break;
        case 5:
          dumpData.mPort = eModule::kYUVO_T3;
          break;
        case 6:
          dumpData.mPort = eModule::kYUVO_T4;
          break;
        default:
          mfllLogE("NDD2.0: scale(%d) is out of default", scale);
          break;
      }
      auto ds = c->retrievePyramidBuffer(MfllBuffer_DsYuv, index, scale);
      if (ds.get()) {
        pImgBuf =
            reinterpret_cast<mcam::IImageBuffer*>(ds->getImageBuffer());
        CaptureNddProvider::dump(
          "MFNR DS/MCDS yuvo", *(vMetaHal[index]), pImgBuf, dumpData);
      }
    }  // for
  }
}

void MfllFeatureDump::dumpMsfStage(IMfllCore* pCore, int index) {
  mfllAutoLogFunc();

  enum MfllErr err = MfllErr_Ok;
  MfllCore* c = reinterpret_cast<MfllCore*>(pCore);
  MfllMiddlewareInfo_t info = pCore->getMiddlewareInfo();
  info.frameKey = index;

  auto dp = [&](IMfllImageBuffer* pBuf, const char* bufferName, bool commonDump,
                const char* extName = nullptr) {
    __dump_image(pBuf, MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT, "msf", bufferName,
                 extName, info, commonDump);
  };

  if (m_dumpFlag.mfb) {
    /* base frame */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
      string name = "base-ps" + to_string(scale);
      dp(c->retrievePyramidBuffer(MfllBuffer_BaseYuv, index, scale).get(),
         name.c_str(), true /*, "nv12"*/);
    }

    /* reference frame */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
      string name = "ref-ps" + to_string(scale);
      dp(c->retrievePyramidBuffer(MfllBuffer_ReferenceYuv, index, scale).get(),
         name.c_str(), true /*, "nv12"*/);
    }

    /* weighting input */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE - 1; scale++) {
      string name = "wt_in-ps" + to_string(scale);
      dp(c->retrievePyramidBuffer(MfllBuffer_WeightingIn, index, scale).get(),
         name.c_str(), false, "y");
    }

    /* weighting output */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE - 1; scale++) {
      string name = "wt_out-ps" + to_string(scale);
      dp(c->retrievePyramidBuffer(MfllBuffer_WeightingOut, index, scale).get(),
         name.c_str(), false, "y");
    }

    /* output frame */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
      string name = "blended-ps" + to_string(scale);
      dp(c->retrievePyramidBuffer(MfllBuffer_BlendedYuv, index, scale).get(),
         name.c_str(), true /*, "nv12"*/);
    }

    /* difference frame */
    dp(c->retrieveBuffer(MfllBuffer_DifferenceImage, index).get(), "idi",
       true /*, "nv12"*/);

    /* confidence map */
    auto confMap = c->retrieveBuffer(MfllBuffer_ConfidenceMap,
                                     index);  // start from index 0
    if (confMap.get()) {
      __dump_image(confMap.get(), MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT, "msf",
                   "conf", "y", info, false);
    }

    /* ds frame = base s6 */
    dp(c->retrievePyramidBuffer(MfllBuffer_BaseYuv, index, 6).get(), "ds",
       true /*, "nv12"*/);

    /* TNRSI */
    dp(c->retrieveBuffer(MfllBuffer_TnrStaIn, index).get(), "tnrsi",
       true /*, "nv12"*/);
  }

  if (m_dumpFlag.mfb || m_dumpFlag.mix) {
    /* last msf stage */
    if (index + 2 >= pCore->getFrameCapturedNum())
      dumpMixStage(pCore);
  }

  {
    NSCam::TuningUtils::NddData data;
    NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
    NSCam::TuningUtils::eCategory category;
    std::deque<IMetadata*> vMetaHal = c->getMetaHal();
    if (index >= vMetaHal.size()) {
      mfllLogE("index:%d is > metasize:%zu", index, vMetaHal.size());
    } else {
      mfllLogD3("dump use meta:%p", reinterpret_cast<void*>(vMetaHal[index]));
    }
    ins->query_ndd_info(*(vMetaHal[index]), category, data);
    data.sensorId =
        static_cast<NSCam::TuningUtils::eSensorId>(c->getSensorId());
    NSCam::TuningUtils::eModule port = NSCam::TuningUtils::eModule::kIMGO;
    DumpData dumpData = DumpData(eModule::kDEBUGPORT,
                                 EStage_Default,
                                 c->getSensorId());
    mcam::IImageBuffer* pImgBuf = nullptr;

    /* base frame */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
      dumpData.mPort = eModule::kVIPI;
      auto base = c->retrievePyramidBuffer(MfllBuffer_BaseYuv, index, scale);
      if (base.get()) {
        pImgBuf =
            reinterpret_cast<mcam::IImageBuffer*>(base->getImageBuffer());
        dumpData.mStage = getBlendStage(pCore, scale, index);

        CaptureNddProvider::dump(
          "MFNR MSBLD VIPI(base)", *(vMetaHal[index]), pImgBuf, dumpData);
      }
    }

    /* reference frame */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
      dumpData.mPort = eModule::kIMGI_D1;
      auto ref =
          c->retrievePyramidBuffer(MfllBuffer_ReferenceYuv, index, scale);
      if (ref.get()) {
        pImgBuf =
            reinterpret_cast<mcam::IImageBuffer*>(ref->getImageBuffer());
        dumpData.mStage = getBlendStage(pCore, scale, index);
        CaptureNddProvider::dump(
          "MFNR MSBLD IMGI(ref)", *(vMetaHal[index]), pImgBuf, dumpData);
      }
    }

    /* reci frame */
    MINT32 perstage_odt = NSCam::Utils::Properties::property_get_int32(
        "vendor.mfll.perstage.odt", 0);
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE - 1; scale++) {
      dumpData.mPort = eModule::kRECI_D1;
      auto reci =
          perstage_odt
              ? c->retrievePyramidBuffer(MfllBuffer_RECI, index, scale + 1)
              : scale == (MFLL_PYRAMID_SIZE - 2)
                    ? c->retrievePyramidBuffer(MfllBuffer_BaseYuv, index,
                                               scale + 1)
                    : c->retrievePyramidBuffer(MfllBuffer_BlendedYuv, index,
                                               scale + 1);

      if (reci.get()) {
        pImgBuf =
            reinterpret_cast<mcam::IImageBuffer*>(reci->getImageBuffer());
        dumpData.mStage = getBlendStage(pCore, scale, index);
        CaptureNddProvider::dump(
          "MFNR MSBLD RECI", *(vMetaHal[index]), pImgBuf, dumpData);
      }
    }

    /* output frame */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
      dumpData.mPort = (index + 2) >= pCore->getFrameCapturedNum()
                 ? scale == 0 ? eModule::kWDMAO
                              : eModule::kIMG3O
                 : eModule::kIMG4O;
      auto blended =
          c->retrievePyramidBuffer(MfllBuffer_BlendedYuv, index, scale);
      if (dumpData.mPort == NSCam::TuningUtils::eModule::kWDMAO) {
        auto cscin = c->retrieveBuffer(MfllBuffer_CSCIN);
        if (cscin.get()) {
          blended = cscin;
          mfllLogD("can retrieve CSCIN buffer, should be CSC flow."
            " replace dump WDMAO buf");
        }
      }

      if (blended.get())
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            blended->getImageBuffer());
      else
        continue;

      dumpData.mStage = getBlendStage(pCore, scale, index);

      if (scale == MFLL_PYRAMID_SIZE - 1) {
        dumpData.mPort = eModule::kIMG4O;  // scale 6's output is
                                                     // IDI, always from IMG4O
        if (c->retrieveBuffer(MfllBuffer_DifferenceImage, index).get())
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_DifferenceImage, index)
                  ->getImageBuffer());
        else
          continue;
      }
      CaptureNddProvider::dump(
        "MFNR MSBLD output", *(vMetaHal[index]), pImgBuf, dumpData);
    }

    /* mix debug & thumbnail & CSMCSI & CSMCSO & CSMCI & CSC*/
    if ((index + 2) >= pCore->getFrameCapturedNum()) {
      dumpData.mPort = eModule::kIMG3O;
      auto mixDebug = c->retrieveBuffer(MfllBuffer_MixedYuvDebug);
      if (mixDebug.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            mixDebug->getImageBuffer());

        dumpData.mStage = EStage_T::EStage_AFBLD_F0;
        CaptureNddProvider::dump(
          "MFNR Mix Debug", *(vMetaHal[index]), pImgBuf, dumpData);
      }
      /* Thumbnail Yuv */
      dumpData.mPort = eModule::kWROTO;
      auto thunbnail = c->retrieveBuffer(MfllBuffer_ThumbnailYuv);
      if (thunbnail.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            thunbnail->getImageBuffer());

        dumpData.mStage = EStage_T::EStage_AFBLD_F0;
        CaptureNddProvider::dump(
          "MFNR Thumbnail", *(vMetaHal[index]), pImgBuf, dumpData);
      }
      /* CSMCSI */
      dumpData.mPort = eModule::kCSMCSI;
      auto csmcsi = c->retrieveBuffer(MfllBuffer_CSMCSI);
      if (csmcsi.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            csmcsi->getImageBuffer());

        dumpData.mStage = EStage_T::EStage_AFBLD_CSMCS_F1;
        CaptureNddProvider::dump(
          "MFNR CSMCSI", *(vMetaHal[index]), pImgBuf, dumpData);
      }
      /* CSMCSO */
      // port = NSCam::TuningUtils::eModule::kCSMCSO;
      // auto csmcso = c->retrieveBuffer(MfllBuffer_CSMCSO);
      // if (csmcso.get()) {
      //   pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
      //     csmcso.get()->getImageBuffer());

      //   data.stage = NSIspTuning::EStage_T::EStage_AFBLD_CSMCS_F1;
      //   mfllLogD3(
      //     "%s: NDD2.0 CSMCSO port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
      //     "buf VA(%p)",
      //     __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
      //     data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
      //   NDD_DUMP(category, port, data, pImgBuf);
      // }
      /* CSMCI */
      // port = NSCam::TuningUtils::eModule::kCSMCI;
      // auto csmci = c->retrieveBuffer(MfllBuffer_CSMCI);
      // if (csmci.get()) {
      //   pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
      //       csmci.get()->getImageBuffer());

      //   data.stage = NSIspTuning::EStage_T::EStage_AFBLD_F0;
      //   mfllLogD3(
      //       "%s: NDD2.0 CSMCI port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
      //       "buf VA(%p)",
      //       __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
      //       data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
      //   NDD_DUMP(category, port, data, pImgBuf);
      // }
      /* CSC */
      dumpData.mPort = NSCam::TuningUtils::eModule::kIMGI_T1;
      auto cscin = c->retrieveBuffer(MfllBuffer_CSCIN);
      if (cscin.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            cscin.get()->getImageBuffer());

        dumpData.mStage = NSIspTuning::EStage_T::EStage_TR_CSC;
        CaptureNddProvider::dump(
            "MFNR CSCIN", *(vMetaHal[index]), pImgBuf, dumpData);

        /* CSC OUT */
        dumpData.mPort = NSCam::TuningUtils::eModule::kYUVO_T1;
        auto cscout =
            c->retrievePyramidBuffer(MfllBuffer_BlendedYuv, index, 0);
        if (cscout.get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              cscout.get()->getImageBuffer());

          CaptureNddProvider::dump(
            "MFNR CSCOUT", *(vMetaHal[index]), pImgBuf, dumpData);
        }
      }
    }

    /* TNRSI & TNRSO */
    if (perstage_odt == 0) {
      for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
        auto tnrsi = c->retrievePyramidBuffer(MfllBuffer_TnrStaIn, index,
                                              MFLL_PYRAMID_SIZE - 1);
        if (tnrsi.get()) {
          dumpData.mPort = eModule::kTNRSI;
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              tnrsi->getImageBuffer());
          dumpData.mStage = getBlendStage(pCore, scale, index);
          CaptureNddProvider::dump(
            "MFNR TNRSI", *(vMetaHal[index]), pImgBuf, dumpData);
        }

        auto tnrso = c->retrievePyramidBuffer(MfllBuffer_TnrStaOut, index,
                                              MFLL_PYRAMID_SIZE - 1);
        if (tnrso.get()) {
          dumpData.mPort = eModule::kTNRSO;
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              tnrso->getImageBuffer());
          dumpData.mStage = getBlendStage(pCore, scale, index);
          CaptureNddProvider::dump(
            "MFNR TNRSO", *(vMetaHal[index]), pImgBuf, dumpData);
        }
      }
    } else if (perstage_odt != 0) {
      for (int scale = 0; scale < MFLL_PYRAMID_SIZE; scale++) {
        auto tnrso =
            c->retrievePyramidBuffer(MfllBuffer_TnrStaIn, index, scale);
        if (tnrso.get()) {
          dumpData.mPort = eModule::kTNRSO;
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              tnrso->getImageBuffer());
          dumpData.mStage = getBlendStage(pCore, scale, index);
          CaptureNddProvider::dump(
            "MFNR TNRSO", *(vMetaHal[index]), pImgBuf, dumpData);
        }
      }
    }

    /* weighting input & output */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE - 1; scale++) {
      dumpData.mPort = eModule::kTNRWI;
      auto weight_in =
          c->retrievePyramidBuffer(MfllBuffer_WeightingIn, index, scale);
      if (weight_in.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            weight_in->getImageBuffer());
        dumpData.mStage = getBlendStage(pCore, scale, index);
        CaptureNddProvider::dump(
          "MFNR TNRWI", *(vMetaHal[index]), pImgBuf, dumpData);
      }

      dumpData.mPort = eModule::kTNRWO;
      auto weight_out =
          c->retrievePyramidBuffer(MfllBuffer_WeightingOut, index, scale);
      if (weight_out.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            weight_out->getImageBuffer());
        dumpData.mStage = getBlendStage(pCore, scale, index);
        CaptureNddProvider::dump(
          "MFNR TNRWO", *(vMetaHal[index]), pImgBuf, dumpData);
      }
    }

    /* TNRMI */
    for (int scale = 0; scale < MFLL_PYRAMID_SIZE - 2; scale++) {
      dumpData.mPort = eModule::kTNRMI;
      auto motion =
          c->retrievePyramidBuffer(MfllBuffer_TnrMotion, index, scale + 1);
      if (motion.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            motion->getImageBuffer());
        dumpData.mStage = getBlendStage(pCore, scale, index);
        CaptureNddProvider::dump(
          "MFNR TNRMI", *(vMetaHal[index]), pImgBuf, dumpData);
      }
    }

    /* TNRMO */
    for (int scale = 1; scale < MFLL_PYRAMID_SIZE - 1; scale++) {
      dumpData.mPort = eModule::kTNRMO;
      auto motion =
          c->retrievePyramidBuffer(MfllBuffer_TnrMotion, index, scale);
      if (motion.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            motion->getImageBuffer());
        dumpData.mStage = getBlendStage(pCore, scale, index);
        CaptureNddProvider::dump(
          "MFNR TNRMO", *(vMetaHal[index]), pImgBuf, dumpData);
      }
    }

    /* confidence map */
    auto confMap = c->retrieveBuffer(MfllBuffer_ConfidenceMap,
                                     index);  // start from index 0
    if (confMap.get()) {
      dumpData.mPort = eModule::kTNRCI;
      pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
          confMap->getImageBuffer());

      for (int scale = 0; scale < MFLL_PYRAMID_SIZE - 1; scale++) {
        dumpData.mStage = getBlendStage(pCore, scale, index);
        CaptureNddProvider::dump(
          "MFNR Conf", *(vMetaHal[index]), pImgBuf, dumpData);
      }
    }

    /* difference frame */
    auto IDI = c->retrieveBuffer(MfllBuffer_DifferenceImage,
                                 index);  // start from index 0
    if (IDI.get()) {
      dumpData.mPort = eModule::kTNRLI;
      pImgBuf =
          reinterpret_cast<mcam::IImageBuffer*>(IDI->getImageBuffer());

      for (int scale = 0; scale < MFLL_PYRAMID_SIZE - 1; scale++) {
        dumpData.mStage = getBlendStage(pCore, scale, index);
        CaptureNddProvider::dump(
          "MFNR IDI", *(vMetaHal[index]), pImgBuf, dumpData);
      }
    }

    /* valid bit map */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE - 1; stage++) {
      port = NSCam::TuningUtils::eModule::kTNRVBI;
      data.stage = getBlendStage(pCore, stage, index);

      auto vb = c->retrievePyramidBuffer(MfllBuffer_ValidBit, index + 1, stage);
      if (vb.get()) {
        pImgBuf =
            reinterpret_cast<mcam::IImageBuffer*>(vb.get()->getImageBuffer());
        mfllLogD3(
            "%s: NDD2.0 Valid bit port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
            "buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data, pImgBuf);
      }
    }
  }
}

void MfllFeatureDump::dumpMixStage(IMfllCore* pCore) {
  MfllCore* c = reinterpret_cast<MfllCore*>(pCore);
  MfllMiddlewareInfo_t info = pCore->getMiddlewareInfo();

  if (m_dumpFlag.mix == 0)
    return;

  mfllAutoLogFunc();

  auto dp = [&](IMfllImageBuffer* pBuf, const char* bufferName, bool commonDump,
                const char* extName = nullptr) {
    __dump_image(pBuf, MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT, "afbld", bufferName,
                 extName, info, commonDump);
  };

  /* output frame */
  if (c->getMixingBufferType() == MixYuvType_Working) {
    dp(c->retrieveBuffer(MfllBuffer_MixedYuv).get(), "mixed_working", true);
  } else {
    dp(c->retrieveBuffer(MfllBuffer_MixedYuv).get(), "mixed",
       true /*, "nv12"*/);
  }

  if (m_dumpFlag.mix == 2) {
    mfllLogD("Dump mix out only");
    return;
  }

  /* output debug frame */
  dp(c->retrieveBuffer(MfllBuffer_MixedYuvDebug).get(), "mixed_debug", true);

  /* tncso */
  dp(c->retrieveBuffer(MfllBuffer_TNCSOWorking).get(), "tncso", false, "blob");
}

EStage_T MfllFeatureDump::getBlendStage(IMfllCore* pCore,
                                                     int scale,
                                                     int index) {
  MfllCore* c = reinterpret_cast<MfllCore*>(pCore);
  switch (scale) {
    case 0:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? EStage_T::EStage_AFBLD_F0
                 : EStage_T::EStage_MSBLD_F0;
    case 1:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? c->m_enableAIcolor.enable ?
                      EStage_T::EStage_AFBLD_CSMCS_F1
                    : EStage_T::EStage_AFBLD_F1
                 : EStage_T::EStage_MSBLD_F1;
    case 2:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? EStage_T::EStage_AFBLD_F2
                 : EStage_T::EStage_MSBLD_F2;
    case 3:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? EStage_T::EStage_AFBLD_F3
                 : EStage_T::EStage_MSBLD_F3;
    case 4:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? EStage_T::EStage_AFBLD_F4
                 : EStage_T::EStage_MSBLD_F4;
    case 5:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? EStage_T::EStage_AFBLD_F5
                 : EStage_T::EStage_MSBLD_F5;
    case 6:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? EStage_T::EStage_AFBLD_F6
                 : EStage_T::EStage_MSBLD_F6;
    default:
      mfllLogE("scale: %d is out of default scale", scale);
      return EStage_T::EStage_Default;
  }
}
}  // namespace mfll
