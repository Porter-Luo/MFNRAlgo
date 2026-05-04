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

using std::string;
using std::to_string;
using std::vector;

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
  NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();

  mfllLogD("doneEvent: %s. index = %u, status.ignore = %d, NDD2.0 enable:%d",
    IMfllCore::getEventTypeName(t), index, status.ignore, ins->is_enable_ndd());
  if (status.ignore || ins->is_enable_ndd() == 0) {
    mfllLogD("skip dump due to status.ignore = %d or enanble ndd:%d",
              status.ignore, ins->is_enable_ndd());
    return;
  }

  NSCam::TuningUtils::NddData data;
  NSCam::TuningUtils::eCategory category;
  std::deque<IMetadata*> vMetaHal = c->getMetaHal();
  if (index >= vMetaHal.size()) {
    mfllLogE("index:%d is > metasize:%zu", index, vMetaHal.size());
    return;
  } else {
    mfllLogD3("dump use meta:%p", reinterpret_cast<void*>(vMetaHal[index]));
  }
  ins->query_ndd_info(*(vMetaHal[index]), category, data);
  data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(c->getSensorId());

  NSCam::TuningUtils::eModule port = NSCam::TuningUtils::eModule::kIMGO;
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
        data.stage = NSIspTuning::EStage_T::EStage_BFME;
        port = NSCam::TuningUtils::eModule::kIMGI_D1;
        if (c->retrieveBuffer(MfllBuffer_QYuv, index).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_QYuv, index)
                  .get()
                  ->getImageBuffer());
          mfllLogD3(
              "NDD2.0: BFNE input yuv port(%d) feature(%d) ts(%d) Req(%d) "
              "Frame(%d) stage(%d) buf VA(%p)",
              port, data.feature, data.timestamp, data.requestNo, data.frameNo,
              data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
          NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                   pImgBuf);
        }
      }
      /* BFME output yuv */
      {
        data.stage = NSIspTuning::EStage_T::EStage_BFME;
        port = NSCam::TuningUtils::eModule::kIMG2O;
        if (c->retrieveBuffer(MfllBuffer_BfmeYuv, index).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_BfmeYuv, index)
                  .get()
                  ->getImageBuffer());
          mfllLogD3(
              "NDD2.0: BFME output yuv port(%d) feature(%d) ts(%d) Req(%d) "
              "Frame(%d) stage(%d) buf VA(%p)",
              port, data.feature, data.timestamp, data.requestNo, data.frameNo,
              data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
          NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                   pImgBuf);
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
            for (int stage = 0; stage < MFLL_PYRAMID_SIZE - 1; stage++) {
              string name = "ps" + to_string(stage);
              __dump_image(
                  c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, stage)
                      .get(),
                  MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT, "validBits",
                  name.c_str(), nullptr, info, true);
            }
          }
        }
        /* valid bits output */
        {
          for (int stage = 0; stage < MFLL_PYRAMID_SIZE - 1; stage++) {
            data.stage = stage < 5 ? NSIspTuning::EStage_T::EStage_DS_VBI_V2
                                   : NSIspTuning::EStage_T::EStage_DS_VBI_V5;
            switch (stage) {
              case 0:
              case 1:
                port = NSCam::TuningUtils::eModule::kIMGI_T1;
                break;
              case 2:
                port = NSCam::TuningUtils::eModule::kYUVO_T2;
                break;
              case 3:
                port = NSCam::TuningUtils::eModule::kYUVO_T3;
                break;
              case 4:
                port = NSCam::TuningUtils::eModule::kYUVO_T4;
                break;
              case 5:
                port = NSCam::TuningUtils::eModule::kYUVO_T2;
                break;
              default:
                mfllLogE("%s: index:%u, stage:%d is out of default!!",
                         __FUNCTION__, index, stage);
                break;
            }

            if (c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, stage)
                    .get()) {
              pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
                  c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, stage)
                      .get()
                      ->getImageBuffer());
              mfllLogD3(
                  "NDD2.0: valid bits:port(%d) ts(%d) Req(%d) Frame(%d) "
                  "stage(%d) buf VA(%p)",
                  port, data.timestamp, data.requestNo, data.frameNo,
                  data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
              NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                       pImgBuf);
            }
          }
          /* VBI_V5 input */
          {
            data.stage = NSIspTuning::EStage_T::EStage_DS_VBI_V5;
            port = NSCam::TuningUtils::eModule::kIMGI_T1;

            if (c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, 4).get()) {
              pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
                  c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, 4)
                      .get()
                      ->getImageBuffer());
              mfllLogD3(
                  "NDD2.0: VBI_V5 IMGI:port(%d) ts(%d) Req(%d) Frame(%d) "
                  "stage(%d) buf VA(%p)",
                  port, data.timestamp, data.requestNo, data.frameNo,
                  data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
              NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                       pImgBuf);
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
        ins->query_ndd_info(*(vMetaHal[index + 1]), category, data);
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
        port = NSCam::TuningUtils::eModule::kSWME_IN_BASE;
        data.stage = NSIspTuning::EStage_T::EStage_SWME;

        if (c->retrieveBuffer(MfllBuffer_BfmeYuv, 0).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_BfmeYuv, 0).get()->getImageBuffer());
          mfllLogD3(
              "%s:NDD2.0 SWME base img: port(%d) feature(%d) ts(%d) "
              "Req(%d) Frame(%d) stage(%d) buf VA(%p)",
              __FUNCTION__, port, data.feature, data.timestamp, data.requestNo,
              data.frameNo, data.stage,
              reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
          NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                   pImgBuf);
        }
      }
      /* SWME Ref Image */
      {
        port = NSCam::TuningUtils::eModule::kSWME_IN_REF;
        data.stage = NSIspTuning::EStage_T::EStage_SWME;

        if (c->retrieveBuffer(MfllBuffer_BfmeYuv, index + 1).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_BfmeYuv, index + 1)
                  .get()
                  ->getImageBuffer());
          mfllLogD3(
              "%s:NDD2.0 SWME ref img: port(%d) feature(%d) ts(%d) "
              "Req(%d) Frame(%d) stage(%d) buf VA(%p)",
              __FUNCTION__, port, data.feature, data.timestamp, data.requestNo,
              data.frameNo, data.stage,
              reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
          NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                   pImgBuf);
        }
      }
      /* SWME Confidence Map */
      {
        port = NSCam::TuningUtils::eModule::kSWME_CONF_MAP;
        data.stage = NSIspTuning::EStage_T::EStage_SWME;

        if (c->retrieveBuffer(MfllBuffer_ConfidenceMap, index).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_ConfidenceMap, index)
                  .get()
                  ->getImageBuffer());
          mfllLogD3(
              "%s:NDD2.0 SWME Confidence Map: port(%d) feature(%d) ts(%d) "
              "Req(%d) Frame(%d) stage(%d) buf VA(%p)",
              __FUNCTION__, port, data.feature, data.timestamp, data.requestNo,
              data.frameNo, data.stage,
              reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
          NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                   pImgBuf);
        }
      }
      /* SWME Warp Map */
      {
        port = NSCam::TuningUtils::eModule::kSWME_WPEX_MAP;
        data.stage = NSIspTuning::EStage_T::EStage_SWME;

        if (c->retrieveBuffer(MfllBuffer_WarpingMap, index).get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_WarpingMap, index)
                  .get()
                  ->getImageBuffer());
          mfllLogD3(
              "%s:NDD2.0 SWME Warping Map: port(%d) feature(%d) ts(%d) "
              "Req(%d) Frame(%d) stage(%d) buf VA(%p)",
              __FUNCTION__, port, data.feature, data.timestamp, data.requestNo,
              data.frameNo, data.stage,
              reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
          NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                   pImgBuf);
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

      for (int stage = 0; stage < MFLL_PYRAMID_SIZE; stage++) {
        string name = "ps" + to_string(stage);
        dp(c->retrievePyramidBuffer(MfllBuffer_DsYuv, index, stage).get(),
           name.c_str(), true /*, "packed_word"*/);
      }
    }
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
    mcam::IImageBuffer* pImgBuf = nullptr;

    if (index == 0) {
      /* DS input */
      data.stage = NSIspTuning::EStage_T::EStage_DS;
      data.layer = 0;
      port = NSCam::TuningUtils::eModule::kIMGI_T1;
      auto fullyuv = c->retrievePyramidBuffer(MfllBuffer_FullSizeYuv, index);
      if (fullyuv.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            fullyuv.get()->getImageBuffer());

        mfllLogD3(
            "%s: NDD2.0 DS input img port(%d) ts(%d) Req(%d) Frame(%d) "
            "stage(%d) buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
      /* DS 2run input */
      data.stage = NSIspTuning::EStage_T::EStage_DS;
      data.layer = 1;
      port = NSCam::TuningUtils::eModule::kIMGI_T1;
      auto ds2_in = c->retrievePyramidBuffer(MfllBuffer_DsYuv, index, 3);
      if (ds2_in.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            ds2_in.get()->getImageBuffer());

        mfllLogD3(
            "%s: NDD2.0 DS 2run input img port(%d) ts(%d) Req(%d) Frame(%d) "
            "stage(%d) buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
    } else if (index > 0) {
      /* MCDS input */
      data.stage = NSIspTuning::EStage_T::EStage_MCDS_F1;
      port = NSCam::TuningUtils::eModule::kWPECI;
      auto fullyuv = c->retrievePyramidBuffer(MfllBuffer_FullSizeYuv, index);
      if (fullyuv.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            fullyuv.get()->getImageBuffer());
        mfllLogD3(
            "%s: NDD2.0 MCDS input img port(%d) ts(%d) Req(%d) Frame(%d) "
            "stage(%d) buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }

      /* MCDS 2nd run input */
      data.stage = NSIspTuning::EStage_T::EStage_DS;
      port = NSCam::TuningUtils::eModule::kIMGI_T1;
      auto mcds2_in = c->retrievePyramidBuffer(MfllBuffer_DsYuv, index, 3);
      if (mcds2_in.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            mcds2_in.get()->getImageBuffer());
        mfllLogD3(
            "%s: NDD2.0 MCDS 2run input img port(%d) ts(%d) Req(%d) Frame(%d) "
            "stage(%d) buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }

      /* MCDS warping map */
      data.stage = NSIspTuning::EStage_T::EStage_MCDS_F1;
      port = NSCam::TuningUtils::eModule::kWPEC_MAP_X;
      if (c->retrieveBuffer(MfllBuffer_WarpingMap, index - 1).get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            c->retrieveBuffer(MfllBuffer_WarpingMap, index - 1)
                .get()
                ->getImageBuffer());
        mfllLogD3(
            "%s: NDD2.0: MCDS warp map port(%d) ts(%d) Req(%d) Frame(%d) "
            "stage(%d) buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      } else {
        mfllLogE("%s: warp map[%d] is null, skip dump", __FUNCTION__,
                 index - 1);
      }

      /* MCDS yuvo_T5 vbi */
      data.stage = NSIspTuning::EStage_T::EStage_MCDS_F1;
      port = NSCam::TuningUtils::eModule::kYUVO_T5;
      if (c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, 0).get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            c->retrievePyramidBuffer(MfllBuffer_ValidBit, index, 0)
                .get()
                ->getImageBuffer());
        mfllLogD3(
            "%s: NDD2.0: MCDS vbi output port(%d) ts(%d) Req(%d) Frame(%d) "
            "stage(%d) buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      } else {
        mfllLogE("%s: mcds vbi output[%d] is null, skip dump", __FUNCTION__,
                 index - 1);
      }
    }

    /* DS/MCDS downscaled frame */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE; stage++) {
      data.stage = index == 0
                       ? NSIspTuning::EStage_T::EStage_DS
                       : stage > 3 ? NSIspTuning::EStage_T::EStage_DS
                                   : NSIspTuning::EStage_T::EStage_MCDS_F1;

      switch (stage) {
        case 0:
          port = index == 0 ? NSCam::TuningUtils::eModule::kYUVO_T1
                            : NSCam::TuningUtils::eModule::kWPECO;  // ref frame
          break;
        case 1:
          port = NSCam::TuningUtils::eModule::kYUVO_T2;
          break;
        case 2:
          port = NSCam::TuningUtils::eModule::kYUVO_T3;
          break;
        case 3:
          port = NSCam::TuningUtils::eModule::kYUVO_T4;
          break;
        case 4:
          port = NSCam::TuningUtils::eModule::kYUVO_T2;
          break;
        case 5:
          port = NSCam::TuningUtils::eModule::kYUVO_T3;
          break;
        case 6:
          port = NSCam::TuningUtils::eModule::kYUVO_T4;
          break;
        default:
          mfllLogE("NDD2.0: stage(%d) is out of default", stage);
          break;
      }
      auto ds = c->retrievePyramidBuffer(MfllBuffer_DsYuv, index, stage);
      if (ds.get()) {
        pImgBuf =
            reinterpret_cast<mcam::IImageBuffer*>(ds.get()->getImageBuffer());
        mfllLogD3(
            "%s: NDD2.0: port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) buf "
            "VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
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
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE; stage++) {
      string name = "base-ps" + to_string(stage);
      dp(c->retrievePyramidBuffer(MfllBuffer_BaseYuv, index, stage).get(),
         name.c_str(), true /*, "nv12"*/);
    }

    /* reference frame */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE; stage++) {
      string name = "ref-ps" + to_string(stage);
      dp(c->retrievePyramidBuffer(MfllBuffer_ReferenceYuv, index, stage).get(),
         name.c_str(), true /*, "nv12"*/);
    }

    /* weighting input */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE - 1; stage++) {
      string name = "wt_in-ps" + to_string(stage);
      dp(c->retrievePyramidBuffer(MfllBuffer_WeightingIn, index, stage).get(),
         name.c_str(), false, "y");
    }

    /* weighting output */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE - 1; stage++) {
      string name = "wt_out-ps" + to_string(stage);
      dp(c->retrievePyramidBuffer(MfllBuffer_WeightingOut, index, stage).get(),
         name.c_str(), false, "y");
    }

    /* output frame */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE; stage++) {
      string name = "blended-ps" + to_string(stage);
      dp(c->retrievePyramidBuffer(MfllBuffer_BlendedYuv, index, stage).get(),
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
    mcam::IImageBuffer* pImgBuf = nullptr;

    /* base frame */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE; stage++) {
      port = NSCam::TuningUtils::eModule::kVIPI;
      auto base = c->retrievePyramidBuffer(MfllBuffer_BaseYuv, index, stage);
      if (base.get()) {
        pImgBuf =
            reinterpret_cast<mcam::IImageBuffer*>(base.get()->getImageBuffer());
        data.stage = getBlendStage(pCore, stage, index);

        mfllLogD3(
            "%s: NDD2.0 MSBLD base port(%d) ts(%d) Req(%d) Frame(%d) "
            "stage(%d) buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
    }

    /* reference frame */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE; stage++) {
      port = NSCam::TuningUtils::eModule::kIMGI_D1;
      auto ref =
          c->retrievePyramidBuffer(MfllBuffer_ReferenceYuv, index, stage);
      if (ref.get()) {
        pImgBuf =
            reinterpret_cast<mcam::IImageBuffer*>(ref.get()->getImageBuffer());
        data.stage = getBlendStage(pCore, stage, index);
        mfllLogD3(
            "%s: NDD2.0 MSBLD ref port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
            "buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
    }

    /* reci frame */
    MINT32 perstage_odt = NSCam::Utils::Properties::property_get_int32(
        "vendor.mfll.perstage.odt", 0);
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE - 1; stage++) {
      port = NSCam::TuningUtils::eModule::kRECI_D1;
      auto reci =
          perstage_odt
              ? c->retrievePyramidBuffer(MfllBuffer_RECI, index, stage + 1)
              : stage == (MFLL_PYRAMID_SIZE - 2)
                    ? c->retrievePyramidBuffer(MfllBuffer_BaseYuv, index,
                                               stage + 1)
                    : c->retrievePyramidBuffer(MfllBuffer_BlendedYuv, index,
                                               stage + 1);

      if (reci.get()) {
        pImgBuf =
            reinterpret_cast<mcam::IImageBuffer*>(reci.get()->getImageBuffer());
        data.stage = getBlendStage(pCore, stage, index);
        mfllLogD3(
            "%s: NDD2.0 MSBLD reci port(%d) ts(%d) Req(%d) Frame(%d) "
            "stage(%d) buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
    }

    /* output frame */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE; stage++) {
      port = (index + 2) >= pCore->getFrameCapturedNum()
                 ? stage == 0 ? NSCam::TuningUtils::eModule::kWDMAO
                              : NSCam::TuningUtils::eModule::kIMG3O
                 : NSCam::TuningUtils::eModule::kIMG4O;
      auto blended =
          c->retrievePyramidBuffer(MfllBuffer_BlendedYuv, index, stage);
      if (port == NSCam::TuningUtils::eModule::kWDMAO) {
        auto cscin = c->retrieveBuffer(MfllBuffer_CSCIN);
        if (cscin.get()) {
          blended = cscin;
          mfllLogD("can retrieve CSCIN buffer, should be CSC flow."
            " replace dump WDMAO buf");
        }
      }

      if (blended.get())
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            blended.get()->getImageBuffer());
      else
        continue;

      data.stage = getBlendStage(pCore, stage, index);

      if (stage == MFLL_PYRAMID_SIZE - 1) {
        port = NSCam::TuningUtils::eModule::kIMG4O;  // scale 6's output is
                                                     // IDI, always from IMG4O
        if (c->retrieveBuffer(MfllBuffer_DifferenceImage, index).get())
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              c->retrieveBuffer(MfllBuffer_DifferenceImage, index)
                  .get()
                  ->getImageBuffer());
        else
          continue;
      }

      mfllLogD3(
          "%s: NDD2.0 MSBLD port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) buf "
          "VA(%p)",
          __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
          data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
      NDD_DUMP(category, port, data, pImgBuf);
    }

    /* mix debug & thumbnail & CSMCSI & CSMCSO & CSMCI & CSC*/
    if ((index + 2) >= pCore->getFrameCapturedNum()) {
      port = NSCam::TuningUtils::eModule::kIMG3O;
      auto mixDebug = c->retrieveBuffer(MfllBuffer_MixedYuvDebug);
      if (mixDebug.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            mixDebug.get()->getImageBuffer());

        data.stage = NSIspTuning::EStage_T::EStage_AFBLD_F0;
        mfllLogD3(
            "%s: NDD2.0 Mix Debug port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
            "buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
      /* Thumbnail Yuv */
      port = NSCam::TuningUtils::eModule::kWROTO;
      auto thunbnail = c->retrieveBuffer(MfllBuffer_ThumbnailYuv);
      if (thunbnail.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            thunbnail.get()->getImageBuffer());

        data.stage = NSIspTuning::EStage_T::EStage_AFBLD_F0;
        mfllLogD3(
            "%s: NDD2.0 Thumbnail port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
            "buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
      /* CSMCSI */
      port = NSCam::TuningUtils::eModule::kCSMCSI;
      auto csmcsi = c->retrieveBuffer(MfllBuffer_CSMCSI);
      if (csmcsi.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            csmcsi.get()->getImageBuffer());

        data.stage = NSIspTuning::EStage_T::EStage_AFBLD_CSMCS_F1;
        mfllLogD3(
            "%s: NDD2.0 CSMCSI port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
            "buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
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
      port = NSCam::TuningUtils::eModule::kIMGI_T1;
      auto cscin = c->retrieveBuffer(MfllBuffer_CSCIN);
      if (cscin.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            cscin.get()->getImageBuffer());

        data.stage = NSIspTuning::EStage_T::EStage_TR_CSC;
        mfllLogD3(
            "%s: NDD2.0 CSCIN port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
            "buf VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);

        /* CSC OUT */
        port = NSCam::TuningUtils::eModule::kYUVO_T1;
        auto cscout =
            c->retrievePyramidBuffer(MfllBuffer_BlendedYuv, index, 0);
        if (cscout.get()) {
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              cscout.get()->getImageBuffer());

          mfllLogD3(
              "%s: NDD2.0 CSCOUT port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
              "buf VA(%p)",
              __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
              data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
          NDD_DUMP(category, port, data, pImgBuf);
        }
      }
    }

    /* TNRSI & TNRSO */
    if (perstage_odt == 0) {
      for (int stage = 0; stage < MFLL_PYRAMID_SIZE; stage++) {
        auto tnrsi = c->retrievePyramidBuffer(MfllBuffer_TnrStaIn, index,
                                              MFLL_PYRAMID_SIZE - 1);
        if (tnrsi.get()) {
          port = NSCam::TuningUtils::eModule::kTNRSI;
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              tnrsi.get()->getImageBuffer());
          data.stage = getBlendStage(pCore, stage, index);
          mfllLogD3(
              "%s: NDD2.0 TNRSI port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
              "buf "
              "VA(%p)",
              __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
              data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
          NDD_DUMP(category, port, data, pImgBuf);
        }

        auto tnrso = c->retrievePyramidBuffer(MfllBuffer_TnrStaOut, index,
                                              MFLL_PYRAMID_SIZE - 1);
        if (tnrso.get()) {
          port = NSCam::TuningUtils::eModule::kTNRSO;
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              tnrso.get()->getImageBuffer());
          data.stage = getBlendStage(pCore, stage, index);
          mfllLogD3(
              "%s: NDD2.0 TNRSO port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
              "buf "
              "VA(%p)",
              __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
              data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
          NDD_DUMP(category, port, data, pImgBuf);
        }
      }
    } else if (perstage_odt != 0) {
      for (int stage = 0; stage < MFLL_PYRAMID_SIZE; stage++) {
        auto tnrso =
            c->retrievePyramidBuffer(MfllBuffer_TnrStaIn, index, stage);
        if (tnrso.get()) {
          port = NSCam::TuningUtils::eModule::kTNRSO;
          pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
              tnrso.get()->getImageBuffer());
          data.stage = getBlendStage(pCore, stage, index);

          mfllLogD3(
              "%s: NDD2.0 TNRSO port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) "
              "buf "
              "VA(%p)",
              __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
              data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
          NDD_DUMP(category, port, data, pImgBuf);
        }
      }
    }

    /* weighting input & output */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE - 1; stage++) {
      port = NSCam::TuningUtils::eModule::kTNRWI;
      auto weight_in =
          c->retrievePyramidBuffer(MfllBuffer_WeightingIn, index, stage);
      if (weight_in.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            weight_in.get()->getImageBuffer());
        data.stage = getBlendStage(pCore, stage, index);
        mfllLogD3(
            "%s: NDD2.0 TNRWI port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) buf "
            "VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }

      port = NSCam::TuningUtils::eModule::kTNRWO;
      auto weight_out =
          c->retrievePyramidBuffer(MfllBuffer_WeightingOut, index, stage);
      if (weight_out.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            weight_out.get()->getImageBuffer());
        data.stage = getBlendStage(pCore, stage, index);
        mfllLogD3(
            "%s: NDD2.0 TNRWO port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) buf "
            "VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
    }

    /* TNRMI */
    for (int stage = 0; stage < MFLL_PYRAMID_SIZE - 2; stage++) {
      port = NSCam::TuningUtils::eModule::kTNRMI;
      auto motion =
          c->retrievePyramidBuffer(MfllBuffer_TnrMotion, index, stage + 1);
      if (motion.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            motion.get()->getImageBuffer());
        data.stage = getBlendStage(pCore, stage, index);
        mfllLogD3(
            "%s: NDD2.0 TNRMI port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) buf "
            "VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
    }

    /* TNRMO */
    for (int stage = 1; stage < MFLL_PYRAMID_SIZE - 1; stage++) {
      port = NSCam::TuningUtils::eModule::kTNRMO;
      auto motion =
          c->retrievePyramidBuffer(MfllBuffer_TnrMotion, index, stage);
      if (motion.get()) {
        pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
            motion.get()->getImageBuffer());
        data.stage = getBlendStage(pCore, stage, index);
        mfllLogD3(
            "%s: NDD2.0 TNRMO port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) buf "
            "VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
    }

    /* confidence map */
    auto confMap = c->retrieveBuffer(MfllBuffer_ConfidenceMap,
                                     index);  // start from index 0
    if (confMap.get()) {
      port = NSCam::TuningUtils::eModule::kTNRCI;
      pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
          confMap.get()->getImageBuffer());

      for (int stage = 0; stage < MFLL_PYRAMID_SIZE - 1; stage++) {
        data.stage = getBlendStage(pCore, stage, index);
        mfllLogD3(
            "%s: NDD2.0 Conf port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) buf "
            "VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
      }
    }

    /* difference frame */
    auto IDI = c->retrieveBuffer(MfllBuffer_DifferenceImage,
                                 index);  // start from index 0
    if (IDI.get()) {
      port = NSCam::TuningUtils::eModule::kTNRLI;
      pImgBuf =
          reinterpret_cast<mcam::IImageBuffer*>(IDI.get()->getImageBuffer());

      for (int stage = 0; stage < MFLL_PYRAMID_SIZE - 1; stage++) {
        data.stage = getBlendStage(pCore, stage, index);
        mfllLogD3(
            "%s: NDD2.0 IDI port(%d) ts(%d) Req(%d) Frame(%d) stage(%d) buf "
            "VA(%p)",
            __FUNCTION__, port, data.timestamp, data.requestNo, data.frameNo,
            data.stage, reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
        NDD_DUMP(category, port, data, pImgBuf);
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

NSIspTuning::EStage_T MfllFeatureDump::getBlendStage(IMfllCore* pCore,
                                                     int stage,
                                                     int index) {
  MfllCore* c = reinterpret_cast<MfllCore*>(pCore);
  switch (stage) {
    case 0:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? NSIspTuning::EStage_T::EStage_AFBLD_F0
                 : NSIspTuning::EStage_T::EStage_MSBLD_F0;
    case 1:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? c->m_enableAIcolor.enable ?
                      NSIspTuning::EStage_T::EStage_AFBLD_CSMCS_F1
                    : NSIspTuning::EStage_T::EStage_AFBLD_F1
                 : NSIspTuning::EStage_T::EStage_MSBLD_F1;
    case 2:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? NSIspTuning::EStage_T::EStage_AFBLD_F2
                 : NSIspTuning::EStage_T::EStage_MSBLD_F2;
    case 3:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? NSIspTuning::EStage_T::EStage_AFBLD_F3
                 : NSIspTuning::EStage_T::EStage_MSBLD_F3;
    case 4:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? NSIspTuning::EStage_T::EStage_AFBLD_F4
                 : NSIspTuning::EStage_T::EStage_MSBLD_F4;
    case 5:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? NSIspTuning::EStage_T::EStage_AFBLD_F5
                 : NSIspTuning::EStage_T::EStage_MSBLD_F5;
    case 6:
      return (index + 2) >= c->getFrameCapturedNum()
                 ? NSIspTuning::EStage_T::EStage_AFBLD_F6
                 : NSIspTuning::EStage_T::EStage_MSBLD_F6;
    default:
      mfllLogE("%s: stage: %d is out of default scale", __FUNCTION__, stage);
      return NSIspTuning::EStage_T::EStage_Default;
  }
}
}  // namespace mfll
