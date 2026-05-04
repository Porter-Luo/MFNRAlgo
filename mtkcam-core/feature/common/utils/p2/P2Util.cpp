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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#include <algorithm>
#include <map>
#include <string>
#include <list>
#include <vector>
#include <memory>

#include "mtkcam-core/custom/ExifFactory.h"
#include "mtkcam-core/feature/utils/p2/P2IOClassfier.h"
#include "mtkcam-core/feature/utils/p2/P2Trace.h"
#include "mtkcam-core/feature/utils/p2/P2Util.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/exif/DebugExifUtils.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#define ILOG_MODULE_TAG P2Util
#define ILOG_TRACE 0
#include "mtkcam-core/feature/utils/log/ILogHeader.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

#define USER_NAME "P2Util"

using NSCam::NSImgStream::FEInfo;
using NSCam::NSImgStream::FMInfo;
using NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_FE_INFO;
using NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_FM_INFO;
using NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_SRZ_INFO;
using NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_ME_INFO;
using NSCam::NSImgStream::SRZInfo;
using NSCam::NSImgStream::MEInfo;

namespace NSCam {
namespace Feature {
namespace P2Util {

/*******************************************
Static Internal function
*******************************************/

static MBOOL IS_LE(const MSize& src, const MSize& dst) {
  return (src.w <= dst.w && src.h <= dst.h);
}

/*******************************************
Common function
*******************************************/

MVOID initBuffer(mcam::IImageBuffer* buffer) {
  if (buffer) {
    for (size_t i = 0; i < buffer->getPlaneCount(); i++) {
      size_t size = buffer->getBufSizeInBytes(i);
      void* ret = memset(reinterpret_cast<void*>(buffer->getBufVA(i)), 0, size);
    }
  }
}

MBOOL is4K2K(const MSize& size) {
  const MINT32 UHD_VR_WIDTH = 3840;
  const MINT32 UHD_VR_HEIGHT = 2160;
  return (size.w >= UHD_VR_WIDTH && size.h >= UHD_VR_HEIGHT);
}

CropInfo toCropInfo(const MRectF& rectF, const MUINT32 dmaConstrain) {
#define MAX_MDP_FRACTION_BIT (20)  // MDP use 20bits
  CropInfo cropInfo;
  MRect rect = rectF.toMRect();
  cropInfo.CropX = rect.p.x;
  cropInfo.CropY = rect.p.y;
  cropInfo.CropW = rect.s.w;
  cropInfo.CropH = rect.s.h;
  cropInfo.CropFloatX = (rectF.p.x - rect.p.x) * (1 << MAX_MDP_FRACTION_BIT);
  cropInfo.CropFloatY = (rectF.p.y - rect.p.y) * (1 << MAX_MDP_FRACTION_BIT);
  cropInfo.CropFloatW = (rectF.s.w - rect.s.w) * (1 << MAX_MDP_FRACTION_BIT);
  cropInfo.CropFloatH = (rectF.s.h - rect.s.h) * (1 << MAX_MDP_FRACTION_BIT);

  // apply DMAConstrain
  if ((dmaConstrain & P2Util::DMAConstrain::NOSUBPIXEL) ||
      (dmaConstrain & P2Util::DMAConstrain::ALIGN2BYTE)) {
    cropInfo.CropFloatX = 0;
    cropInfo.CropFloatY = 0;
    cropInfo.CropFloatW = 0;
    cropInfo.CropFloatH = 0;
    if (dmaConstrain & P2Util::DMAConstrain::ALIGN2BYTE) {
      cropInfo.CropFloatX &= (~1);
      cropInfo.CropFloatY &= (~1);
    }
  }
  return cropInfo;
}

auto getDebugExif() {
  static auto const sInst = MAKE_DebugExif();
  return sInst;
}

/*******************************************
P2IO function
*******************************************/

PortInfo toOutput(const P2Util::P2IO& io) {
  PortInfo out;
  out.mBuffer = io.mBuffer->getPtr();
  out.mTransform = io.mTransform;
  return out;
}

PortInfo toOutput(const P2Util::P2IO& io, IMG_PORT portIdx) {
  PortInfo out = toOutput(io);
  out.mPortIdx = portIdx;
  return out;
}

/*******************************************
Tuning function
*******************************************/

std::shared_ptr<mcam::IImageBuffer> allocateRegBuffer(size_t size) {
  MUINT32 const usage =
      (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
       mcam::eBUFFER_USAGE_SW_READ_OFTEN |
       mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);
  mcam::IImageBufferAllocator::ImgParam imgParam =
      mcam::IImageBufferAllocator::ImgParam::getBlobParam(size, usage);
  std::shared_ptr<mcam::IImageBuffer> buffer =
      mcam::IImageBufferAllocator::alloc(USER_NAME, "regBuf", imgParam);
  buffer->lockBuf("regBuf", usage);
  return buffer;
}

MVOID releaseRegBuffer(std::shared_ptr<mcam::IImageBuffer> buffer) {
  buffer->unlockBuf("regBuf");
  buffer = NULL;
}

mtk::isphal::Buffer toIspHalBuffer(const mcam::IImageBuffer* pImgBuf) {
  return pImgBuf ? mtk::isphal::Buffer(pImgBuf->getBufVA(0), pImgBuf->getFD(),
                                       pImgBuf->getBufOffsetInBytes(0),
                                       pImgBuf->getBufSizeInBytes(0),
                                       static_cast<NSCam::EImageFormat>(
                                         pImgBuf->getImgFormat()))
                 : mtk::isphal::Buffer();
}

/*******************************************
Metadata function
*******************************************/

MVOID updateExtraMeta(const P2Util::P2Pack& p2Pack, IMetadata& outHal) {
  P2_CAM_TRACE_CALL(TRACE_ADVANCED);
  TRACE_S_FUNC_ENTER(p2Pack.mLog);
  trySet<MINT32>(outHal, MTK_PIPELINE_FRAME_NUMBER,
                 p2Pack.getFrameData().mMWFrameNo);
  trySet<MINT32>(outHal, MTK_PIPELINE_REQUEST_NUMBER,
                 p2Pack.getFrameData().mMWFrameRequestNo);
  TRACE_S_FUNC_EXIT(p2Pack.mLog);
}

MVOID updateDebugExif(const P2Util::P2Pack& p2Pack,
                      const IMetadata& inHal,
                      IMetadata& outHal) {
  (void)p2Pack;
  P2_CAM_TRACE_CALL(TRACE_ADVANCED);
  TRACE_S_FUNC_ENTER(p2Pack.mLog);
  MUINT8 needExif = 0;
  if (tryGet<MUINT8>(inHal, MTK_HAL_REQUEST_REQUIRE_EXIF, needExif) &&
      needExif) {
    MINT32 vhdrMode = SENSOR_VHDR_MODE_NONE;
    if (tryGet<MINT32>(inHal, MTK_P1NODE_SENSOR_VHDR_MODE, vhdrMode) &&
        vhdrMode != SENSOR_VHDR_MODE_NONE) {
      std::map<MUINT32, MUINT32> debugInfoList;
      debugInfoList[getDebugExif()->getTagId_MF_TAG_IMAGE_HDR()] = 1;

      IMetadata exifMeta;
      tryGet<IMetadata>(outHal, MTK_3A_EXIF_METADATA, exifMeta);
      if (DebugExifUtils::setDebugExif(
              DebugExifUtils::DebugExifType::DEBUG_EXIF_MF,
              static_cast<MUINT32>(MTK_MF_EXIF_DBGINFO_MF_KEY),
              static_cast<MUINT32>(MTK_MF_EXIF_DBGINFO_MF_DATA), debugInfoList,
              &exifMeta) != NULL) {
        trySet<IMetadata>(outHal, MTK_3A_EXIF_METADATA, exifMeta);
      }
    }
  }
  TRACE_S_FUNC_EXIT(p2Pack.mLog);
}

MBOOL updateCropRegion(IMetadata& outHal, const MRect& rect) {
  // TODO(MTK) : set output crop w/ margin setting
  MBOOL ret = MFALSE;
  ret = trySet<MRect>(outHal, MTK_SCALER_CROP_REGION, rect);
  return ret;
}

/*******************************************
ImgParams util function
*******************************************/

const char* toName(IMG_PORT index) {
  switch (index) {
    case NSImgStream::IMG_PORT_IMGI:
      return "imgi";
    case NSImgStream::IMG_PORT_VIPI:
      return "vipi";
    case NSImgStream::IMG_PORT_IMG2O:
      return "img2o";
    case NSImgStream::IMG_PORT_IMG3O:
      return "img3o";
    case NSImgStream::IMG_PORT_WDMAO:
      return "wdmao";
    case NSImgStream::IMG_PORT_WROTO:
      return "wroto";
    case NSImgStream::IMG_PORT_TIMGO:
      return "timgo";
    case NSImgStream::IMG_PORT_CAMSTATI:
      return "p1stti";
    case NSImgStream::IMG_PORT_IMGSTATO:
      return "p2stto";
    case NSImgStream::IMG_PORT_METAI:
      return "tunbufi";
    // case EPortIndex_IMGBI:          return "imgbi";
    // case EPortIndex_IMGCI:          return "imgci";
    // case EPortIndex_DEPI:           return "depi";
    // case EPortIndex_LCEI:           return "lcei";
    // case EPortIndex_DMGI:           return "dmgi";
    // case EPortIndex_BPCI:           return "bpci";
    // case EPortIndex_LSCI:           return "lsci";
    // case VirDIPPortIdx_YNR_FACEI:   return "ynr_facei";
    // case VirDIPPortIdx_YNR_LCEI:    return "ynr_lcei";
    // case EPortIndex_DCESO:          return "dceso";
    case NSImgStream::IMG_PORT_ME_L0_IMG0I: return "me_L0_img0i";
    case NSImgStream::IMG_PORT_ME_L0_IMG1I: return "me_L0_img1i";
    case NSImgStream::IMG_PORT_ME_L1_IMG0I: return "me_L1_img0i";
    case NSImgStream::IMG_PORT_ME_L1_IMG1I: return "me_L1_img1i";
    case NSImgStream::IMG_PORT_ME_IMGSTATI: return "me_L0_stti";
    case NSImgStream::IMG_PORT_ME_MEMILI:   return "me_mili";
    case NSImgStream::IMG_PORT_ME_MMG_MILO: return "me_milo";
    case NSImgStream::IMG_PORT_ME_FMVO:     return "me_fmvo";
    case NSImgStream::IMG_PORT_ME_L0_FMBI:  return "me_fmb_L0i";
    case NSImgStream::IMG_PORT_ME_L1_FMBI:  return "me_fmb_L1i";
    case NSImgStream::IMG_PORT_ME_L0_FMBO:  return "me_fmb_L0o";
    case NSImgStream::IMG_PORT_ME_L1_FMBO:  return "me_fmb_L1o";
    case NSImgStream::IMG_PORT_ME_FSTO:     return "me_fsto";
    case NSImgStream::IMG_PORT_ME_LMIO:     return "me_lmio";
    case NSImgStream::IMG_PORT_ME_L0_RMVI:  return "me_L0_rmvi";
    case NSImgStream::IMG_PORT_ME_L1_RMVI:  return "me_L1_rmvi";
    case NSImgStream::IMG_PORT_ME_L0_WMVO:  return "me_L0_wmvo";
    case NSImgStream::IMG_PORT_ME_L1_WMVO:  return "me_L1_wmvo";
    case NSImgStream::IMG_PORT_ME_CONFO:    return "me_confo";
    case NSImgStream::IMG_PORT_ME_WMAPO:    return "me_wmapo";
    default: return "unknown";
  }
  return NULL;
}

const char* toName(MUINT32 index) {
  return toName((IMG_PORT)index);
}

const char* toName(const PortInfo& portInfo) {
  return toName((IMG_PORT)portInfo.mPortIdx);
}

MBOOL is(const PortInfo& portInfo, IMG_PORT index) {
  return portInfo.mPortIdx == index;
}

MBOOL findInput(const FrameParams& frame, IMG_PORT portID, PortInfo& input) {
  MBOOL ret = MFALSE;
  for (const PortInfo& i : frame.mvIn) {
    if (is(i, portID)) {
      input = i;
      ret = MTRUE;
      break;
    }
  }
  return ret;
}

MBOOL findOutput(const FrameParams& frame, IMG_PORT portID, PortInfo& output) {
  MBOOL ret = MFALSE;
  for (const PortInfo& o : frame.mvOut) {
    if (is(o, portID)) {
      output = o;
      ret = MTRUE;
      break;
    }
  }
  return ret;
}

mcam::IImageBuffer* findInputBuffer(const FrameParams& frame, IMG_PORT portID) {
  mcam::IImageBuffer* buffer = NULL;
  PortInfo input;
  if (findInput(frame, portID, input)) {
    buffer = input.mBuffer.get();
  }

  return buffer;
}

MBOOL isGraphicBuffer(const mcam::IImageBuffer* imageBuffer) {
  mcam::IImageBufferHeap* imageBufferHeap =
      (imageBuffer == NULL) ? NULL : imageBuffer->getImageBufferHeap().get();
  return ((imageBufferHeap != NULL) &&
          (imageBufferHeap->getHWBuffer() != NULL));
}

MVOID printImgParams(const ILog& log, unsigned i, const CropInfo& cropInfo) {
  S_LOGD(log, "[PrintQ]: crop[%d] p(%d,%d) p_f(%d,%d) s(%dx%d) s_f(%dx%d)", i,
         cropInfo.CropX, cropInfo.CropY, cropInfo.CropFloatX,
         cropInfo.CropFloatY, cropInfo.CropW, cropInfo.CropH,
         cropInfo.CropFloatW, cropInfo.CropFloatH);
}

MVOID printImgParams(const ILog& log,
                     unsigned i,
                     const PortInfo& info,
                     MBOOL isInput) {
  unsigned index = info.mPortIdx;
  const char* ioType = isInput ? "mvIn" : "mvOut";
  if (info.mBuffer != NULL) {
    MSize size = info.mBuffer->getImgSize();
    MBOOL isGraphic = isGraphicBuffer(info.mBuffer.get());
    MINT fmt = info.mBuffer->getImgFormat();
    MINT32 transform = info.mTransform;
    MINT32 fd = info.mBuffer->getPlaneFD(0);
    size_t offset = info.mBuffer->getPlaneOffsetInBytes(0);
    MINTPTR va = info.mBuffer->getBufVA(0);
    S_LOGD(log,
           "[PrintQ]: %s[%d] idx=%d(%s) size=(%dx%d) fmt=0x%08x isGraphic=%d "
           "transform=%d fd/offset=%d/%zu va=0x%016" PRIxPTR,
           ioType, i, index, toName(index), size.w, size.h, fmt, isGraphic,
           transform, fd, offset, va);
    // only output has src crop info
    if (!isInput)
      printImgParams(log, i, info.mSrcCrop);
  } else {
    S_LOGD(log, "[PrintQ]: mvIn[%d] idx=%d(%s) buffer is NULL", i, index,
           toName(index));
  }
}

MVOID printSRZInfo(const ILog& log, unsigned i, const SRZInfo& sizeInfo) {
  S_LOGD(log,
         "[PrintQ]: moduleInfo[%d] srzId(%u) in(%dx%d) crop(%ux%u) "
         "crop_start=(%d.%u, %d.%u) out(%dx%d)",
         i, sizeInfo.srzId, sizeInfo.in_w, sizeInfo.in_h, sizeInfo.crop_w,
         sizeInfo.crop_h, sizeInfo.crop_x, sizeInfo.crop_floatX,
         sizeInfo.crop_y, sizeInfo.crop_floatY, sizeInfo.out_w, sizeInfo.out_h);
}

MVOID printFeInfo(const ILog& log, unsigned i, const FEInfo& feInfo) {
  S_LOGD(log,
         "[PrintQ]: extra[%d] FE_CMD DSCR_SBIT=%d TH_C=%d TH_G=%d FLT_EN=%d "
         "PARAM=%d MODE=%d YIDX=%d XIDX=%d START_X=%d START_Y=%d IN_HT=%d "
         "IN_WD=%d",
         i, feInfo.mFEDSCR_SBIT, feInfo.mFETH_C, feInfo.mFETH_G,
         feInfo.mFEFLT_EN, feInfo.mFEPARAM, feInfo.mFEMODE, feInfo.mFEYIDX,
         feInfo.mFEXIDX, feInfo.mFESTART_X, feInfo.mFESTART_Y, feInfo.mFEIN_HT,
         feInfo.mFEIN_WD);
}

MVOID printFmInfo(const ILog& log, unsigned i, const FMInfo& fmInfo) {
  S_LOGD(log,
         "[PrintQ]: extra[%d] FM_CMD HEIGHT=%d WIDTH=%d SR_TYPE=%d OFFSET_X=%d "
         "OFFSET_Y=%d RES_TH=%d SAD_TH=%d MIN_RATIO=%d",
         i, fmInfo.mFMHEIGHT, fmInfo.mFMWIDTH, fmInfo.mFMSR_TYPE,
         fmInfo.mFMOFFSET_X, fmInfo.mFMOFFSET_Y, fmInfo.mFMRES_TH,
         fmInfo.mFMSAD_TH, fmInfo.mFMMIN_RATIO);
}

MVOID printMEInfo(const ILog& log, unsigned i, const MEInfo& meInfo) {
  S_LOGD(log, "[PrintQ]: extra[%d] IMG_EXTRA_PARAM_ID_MEme_mode=%u", i,
         meInfo.me_mode);
}

MVOID printImgParams(const ILog& log, unsigned i, const ImgExtraParam& ext) {
  switch (ext.mID) {
    case IMG_EXTRA_PARAM_ID_SRZ_INFO:
      printSRZInfo(log, i, ext.mData.mSRZInfo);
      break;
    case IMG_EXTRA_PARAM_ID_FE_INFO:
      printFeInfo(log, i, ext.mData.mFEInfo);
      break;
    case IMG_EXTRA_PARAM_ID_FM_INFO:
      printFmInfo(log, i, ext.mData.mFMInfo);
      break;
    case IMG_EXTRA_PARAM_ID_ME_INFO:
      printMEInfo(log, i, ext.mData.mMEInfo);
      break;
    default:
      S_LOGD(log, "[PrintQ]: unknown ext: idx=%d", ext.mID);
      break;
  }
}

MVOID printImgParams(const ILog& log, const ImgParams& params) {
  for (unsigned f = 0, fCount = params.mvFrameParams.size(); f < fCount; ++f) {
    const FrameParams& frame = params.mvFrameParams[f];
    struct timeval curr;
    int ret = gettimeofday(&curr, NULL);
    S_LOGD(log,
           "[PrintQ]: ImgParams frame(%d/%d)"
           "Timestamp=%u ScenPath=%d "
           "SecureFra=%d CurrentTime=%d.%03d",
           f, fCount,
           frame.mTimestamp,
           frame.mScenPath, frame.mSecureFra, (MUINT32)curr.tv_sec % 1000,
           (MUINT32)curr.tv_usec / 1000);

    for (unsigned i = 0, n = frame.mvIn.size(); i < n; ++i) {
      printImgParams(log, i, frame.mvIn[i], MTRUE);
    }
    for (unsigned i = 0, n = frame.mvOut.size(); i < n; ++i) {
      printImgParams(log, i, frame.mvOut[i], MFALSE);
    }
    for (unsigned i = 0, n = frame.mvExtraParam.size(); i < n; ++i) {
      printImgParams(log, i, frame.mvExtraParam[i]);
    }
  }
}

MVOID printSTT(const ILog& log,
               const mcam::IImageBuffer* p1stt,
               const mcam::IImageBuffer* p2stt,
               unsigned index) {
  S_LOGD(log, "[PrintQ]: stt[%d] p1stt=%p p1stt.va=%p  p2stt=%p p2stt.va=%p",
         index, p1stt, p1stt ? (void*)p1stt->getBufVA(0) : NULL, p2stt,
         p2stt ? (void*)p2stt->getBufVA(0) : NULL);
}

MVOID printSTT(const mcam::IImageBuffer* p1stt,
               const mcam::IImageBuffer* p2stt) {
  printSTT(ILog(), p1stt, p2stt);
}

MVOID printIspHalStt(const ILog& log,
                     const mtk::isphal::Buffer& p1stt,
                     const mtk::isphal::Buffer& p2stt,
                     unsigned index) {
  S_LOGD(log, "[PrintQ]: IspHal stt[%d] p1stt.va=%p  p2stt.va=%p", index,
         (void*)p1stt.getVa(), (void*)p2stt.getVa());
}

MVOID printIspHalStt(const mtk::isphal::IspTuningStatisticsP2& ispStt) {
  printIspHalStt(ILog(), ispStt.camsys_statistics, ispStt.imgsys_statistics);
}

MVOID printTuningBuf(const ILog& log,
                     const P2TuningBuf& tunbuf,
                     unsigned index) {
  S_LOGD(log, "[PrintQ]: tunbuf[%d] tunbuf=%p tunP1Stt=%p", index,
         tunbuf.spTunBuf.get(), tunbuf.pP1Stt);
}

MVOID printTuningBuf(const P2TuningBuf& tunbuf) {
  printTuningBuf(ILog(), tunbuf);
}

MVOID push_in(FrameParams& frame, IMG_PORT portIdx,
              mcam::IImageBuffer* buffer) {
  PortInfo input;
  input.mPortIdx = portIdx,
  // input.mColorProfile ISP7 under confirm
      input.mBuffer = buffer->getPtr();
  frame.mvIn.push_back(input);
}

MVOID push_in(FrameParams& frame, IMG_PORT portIdx, const P2Util::P2IO& in) {
  push_in(frame, portIdx, in.mBuffer);
}

MVOID push_out(FrameParams& frame,
               IMG_PORT portIdx,
               mcam::IImageBuffer* buffer,
               P2Util::P2IO::TYPE type,
               MINT32 transform,
               const MRectF& crop,
               const MUINT32 dmaConstrain) {
  PortInfo output;
  output.mPortIdx = portIdx;
  // output.mColorProfile ISP7 under confirm
  output.mTransform = transform;
  output.mBuffer = buffer->getPtr();

  output.mSrcCrop = toCropInfo(crop, dmaConstrain);

  frame.mvOut.push_back(output);
}

MVOID push_out(FrameParams& frame,
               IMG_PORT portIdx,
               mcam::IImageBuffer* buffer,
               const MRectF& crop,
               const MUINT32 dmaConstrain) {
  push_out(frame, portIdx, buffer, P2Util::P2IO::TYPE_UNKNOWN, 0, crop,
           dmaConstrain);
}

MVOID push_out(FrameParams& frame,
               IMG_PORT portIdx,
               const P2Util::P2IO& out,
               const MRectF& crop,
               const MUINT32 dmaConstrain) {
  push_out(frame, portIdx, out.mBuffer, out.mType, out.mTransform, crop,
           dmaConstrain);
}

/*******************************************
ImgParams function
*******************************************/
MVOID updateImgParams(ImgParams& imgParams,
                      const P2Util::P2Pack& p2Pack,
                      const P2Util::P2IOPack& io,
                      const P2TuningBuf& tuning) {
  updateFrameParams(imgParams.mvFrameParams.at(0), p2Pack, io, tuning);
}

ImgParams makeImgParams(const P2Util::P2Pack& p2Pack,
                        IMG_SCENARIO_PATH scen,
                        const P2Util::P2IOPack& io,
                        const P2TuningBuf& tuning) {
  ImgParams imgParams;
  imgParams.mvFrameParams.push_back(makeFrameParams(p2Pack, scen, io, tuning));
  return imgParams;
}

ImgParams makeImgParams(const P2Util::P2Pack& p2Pack,
                        IMG_SCENARIO_PATH scen,
                        const P2Util::P2IOPack& io) {
  ImgParams imgParams;
  imgParams.mvFrameParams.push_back(makeFrameParams(p2Pack, scen, io));
  return imgParams;
}

MVOID updateFrameParams(FrameParams& frame,
                        const P2Util::P2Pack& p2Pack,
                        const P2Util::P2IOPack& io,
                        const P2TuningBuf& tuning) {
  TRACE_S_FUNC_ENTER(p2Pack.mLog);

  MSize inSize = io.mIMGI.getImgSize();
  for (auto& in : frame.mvIn) {
    if (is(in, NSImgStream::IMG_PORT_IMGI) && in.mBuffer) {
      inSize = in.mBuffer->getImgSize();
      break;
    }
  }

  // ImgStream input
  if (tuning.spTunBuf) {
    push_in(frame, NSImgStream::IMG_PORT_METAI, tuning.spTunBuf.get());
  }

  // ImgStream input
  if (tuning.pP1Stt) {
    push_in(frame, NSImgStream::IMG_PORT_CAMSTATI, tuning.pP1Stt);
  }

  // ImgStream output
  if (io.mP2STT.mBuffer) {
    initBuffer(io.mP2STT.mBuffer);
    io.mP2STT.mBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
    push_out(frame, NSImgStream::IMG_PORT_IMGSTATO, io.mP2STT.mBuffer,
             io.mP2STT.mCropRect, io.mP2STT.mDMAConstrain);
  } else {
    MY_LOGW("P2STT enabled but p2stt is NULL !! Need Check!");
  }

  TRACE_S_FUNC_EXIT(p2Pack.mLog);
}

FrameParams makeFrameParams(const P2Util::P2Pack& p2Pack,
                            IMG_SCENARIO_PATH scen,
                            const P2Util::P2IOPack& io,
                            const P2TuningBuf& tuning,
                            MBOOL dumpReg) {
  TRACE_S_FUNC_ENTER(p2Pack.mLog);
  FrameParams fparam;
  fparam.mCategory = NSCam::TuningUtils::eCategory::kSTREAMING;
  if (!p2Pack.isValid()) {
    MY_LOGE("Invalid p2pack");
  } else {
    fparam = makeFrameParams(p2Pack, scen, io, dumpReg);
    updateFrameParams(fparam, p2Pack, io, tuning);
  }
  TRACE_S_FUNC_EXIT(p2Pack.mLog);
  return fparam;
}

FrameParams makeFrameParams(const P2Util::P2Pack& p2Pack,
                            IMG_SCENARIO_PATH scen,
                            const P2Util::P2IOPack& io,
                            MBOOL dumpReg) {
  const ILog& log = p2Pack.mLog;
  TRACE_S_FUNC_ENTER(log);

  // FrameParams frame;
  FrameParams frame;
  if (!p2Pack.isValid()) {
    MY_S_LOGE(log, "Invalid p2pack=%d", p2Pack.isValid());
  } else {
    frame.mScenPath = scen;

    // ISP7 no MSF
    if (io.mIMGI.isValid()) {
      push_in(frame, NSImgStream::IMG_PORT_IMGI, io.mIMGI);
    }

    if (io.mVIPI.isValid()) {
      push_in(frame, NSImgStream::IMG_PORT_VIPI, io.mVIPI);
    }

    if (io.mIMG2O.isValid()) {
      push_out(frame, NSImgStream::IMG_PORT_IMG2O, io.mIMG2O,
               io.mIMG2O.mCropRect, io.mIMG2O.mDMAConstrain);
    }
    if (io.mIMG3O.isValid()) {
      push_out(frame, NSImgStream::IMG_PORT_IMG3O, io.mIMG3O,
               io.mIMG3O.mCropRect, io.mIMG3O.mDMAConstrain);
    }
    if (io.mWDMAO.isValid()) {
      push_out(frame, NSImgStream::IMG_PORT_WDMAO, io.mWDMAO,
               io.mWDMAO.mCropRect, io.mWDMAO.mDMAConstrain);
    }
    if (io.mWROTO.isValid()) {
      push_out(frame, NSImgStream::IMG_PORT_WROTO, io.mWROTO,
               io.mWROTO.mCropRect, io.mWROTO.mDMAConstrain);
    }
    if (io.mTIMGO.isValid()) {
      io.mTIMGO.mBuffer->setExtParam(io.mIMGI.getImgSize());
      push_out(frame, NSImgStream::IMG_PORT_TIMGO, io.mTIMGO,
               io.mTIMGO.mCropRect, io.mTIMGO.mDMAConstrain);
    }
  }
  frame.mCategory = NSCam::TuningUtils::eCategory::kSTREAMING;
  TRACE_S_FUNC_EXIT(log);
  return frame;
}

#define P2RB_DUMP_FILE 0
#define CAMERA_DUMP_ROOT_DIR "/data/vendor/camera_dump"
#define P2RB_TEST_FILE_MAX_LEN 512
void debug_p2rb_saveToFile(const TuningUtils::FILE_DUMP_NAMING_HINT& nddHint,
                           MBOOL needSeparateFiles,
                           const std::string& key,
                           mcam::IImageBuffer* pImgBuf) {
#if P2RB_DUMP_FILE
  if (pImgBuf == nullptr) {
    MY_LOGE("p2rb: !!err: image buffer can't be null");
    return;
  }
  char testFileName[P2RB_TEST_FILE_MAX_LEN];
  char *pTmpUniqueKey = nullptr, *pTmpExtFile = nullptr;
  if (needSeparateFiles) {
    pTmpUniqueKey = "111111111";
    pTmpExtFile = "packed_word";
  } else {
    pTmpUniqueKey = "888888888";
    if (key.find("vipi") != std::string::npos)
      pTmpExtFile = "yv12";
    else
      pTmpExtFile = "unknown";
  }

  MINT imgFmt = pImgBuf->getImgFormat();
  MINT imgW = pImgBuf->getImgSize().w;
  MINT imgH = pImgBuf->getImgSize().h;
  MINT stride = pImgBuf->getBufStridesInBytes(0);
  snprintf(testFileName, sizeof(testFileName) - 1,
           "%s/%s-%.4d-%.4d-main-out-%s-PW%d-PH%d-BW%d__%dx%d_%d_s0.%s",
           CAMERA_DUMP_ROOT_DIR, pTmpUniqueKey, nddHint.FrameNo,
           nddHint.RequestNo, key.c_str(), imgW,
           pImgBuf->getBufSizeInBytes(0) / stride, stride, imgW, imgH,
           pImgBuf->getPlaneBitsPerPixel(0), pTmpExtFile);
  MY_LOGD("p2rb: read_key(%s), write_test_file('%s')", key.c_str(),
          testFileName);
  pImgBuf->saveToFile(testFileName);
#endif  // P2RB_DUMP_FILE
}

static void p2rb_printImgFmtInfo(const MINT imgFmt) {
  MY_LOGD(
      "p2rb: imgFmt(0x%08x), "
      "eImgFmt_MTK_YUV_P210(0x%08x), "
      "eImgFmt_MTK_YVU_P210(0x%08x), "
      "eImgFmt_MTK_YUV_P210_3PLANE(0x%08x), "
      "eImgFmt_MTK_YUV_P010(0x%08x), "
      "eImgFmt_MTK_YVU_P010(0x%08x), "
      "eImgFmt_MTK_YUV_P010_3PLANE(0x%08x), "
      "eImgFmt_MTK_YUV_P012(0x%08x), "
      "eImgFmt_MTK_YVU_P012(0x%08x), ",
      imgFmt, eImgFmt_MTK_YUV_P210, eImgFmt_MTK_YVU_P210,
      eImgFmt_MTK_YUV_P210_3PLANE, eImgFmt_MTK_YUV_P010, eImgFmt_MTK_YVU_P010,
      eImgFmt_MTK_YUV_P010_3PLANE, eImgFmt_MTK_YUV_P012, eImgFmt_MTK_YVU_P012);
}

static MBOOL p2rb_getReprocInfo(
    const char* pUserName,
    const TuningUtils::FILE_DUMP_NAMING_HINT& nddHint,
    const MINT32& magic3A,
    const std::string& key,
    TuningUtils::TUNING_REPROCESS_CFG_T& outCfgInfo) {
  TuningUtils::FileReadRule frr;
  MINT idx = frr.getReprocIndex(magic3A);
  bool infoRet = (idx >= 0) ? frr.getReprocInfo(idx, outCfgInfo) : false;
  MY_LOGD(
      "p2rb: (u%d,f%d,r%d,mn%d): user(%s), key(%s): query Info at idx(%d): %s",
      nddHint.UniqueKey, nddHint.FrameNo, nddHint.RequestNo, magic3A, pUserName,
      key.c_str(), idx, (infoRet ? "OK" : "NG"));
  return infoRet;
}

static MBOOL p2rb_needSeparateFiles(const MINT imgFmt) {
  return imgFmt == eImgFmt_MTK_YUV_P210 || imgFmt == eImgFmt_MTK_YVU_P210 ||
         imgFmt == eImgFmt_MTK_YUV_P210_3PLANE ||
         imgFmt == eImgFmt_MTK_YUV_P010 || imgFmt == eImgFmt_MTK_YVU_P010 ||
         imgFmt == eImgFmt_MTK_YUV_P010_3PLANE ||
         imgFmt == eImgFmt_MTK_YUV_P012 || imgFmt == eImgFmt_MTK_YVU_P012;
}

static MBOOL p2rb_prepareFileNamesToLoad(
    const char* pUserName,
    const TuningUtils::FILE_DUMP_NAMING_HINT& nddHint,
    const MINT32& magic3A,
    const std::string& key,
    const MINT imgFmt,
    const MBOOL needSeparateFiles,
    TuningUtils::TUNING_REPROCESS_CFG_T& cfgInfo,
    std::vector<std::string>& outFiles) {
  // prepare tags for querying files
  MBOOL ret = MTRUE;
  std::vector<std::string> tags;
  if (needSeparateFiles) {
    if (key.find("msf_") != std::string::npos ||
        key.find("raw") != std::string::npos) {
      tags.push_back(key + "_y");
      tags.push_back(key + "_c");
    } else {
      MY_LOGW("p2rb: (u%d,f%d,r%d,mn%d): user(%s), key(%s): unknown fmt(0x%x)",
              nddHint.UniqueKey, nddHint.FrameNo, nddHint.RequestNo, magic3A,
              pUserName, key.c_str(), imgFmt);
      p2rb_printImgFmtInfo(imgFmt);
      ret = MFALSE;
    }
  } else {
    tags.push_back(key);
  }
  // prepare files to load
  std::vector<std::string>::iterator itTag;
  for (itTag = tags.begin(); itTag != tags.end(); itTag++) {
    std::map<std::string, std::string>::iterator itInfo;
    itInfo = cfgInfo.mapFiles.find(*itTag);
    if (itInfo != cfgInfo.mapFiles.end()) {
      outFiles.push_back(itInfo->second);
    } else {
      outFiles.push_back("unknown");
      ret = MFALSE;
    }
    MY_LOGD("p2rb: (u%d,f%d,r%d,mn%d): user(%s): key(%s): file('%s')",
            nddHint.UniqueKey, nddHint.FrameNo, nddHint.RequestNo, magic3A,
            pUserName, key.c_str(),
            (itInfo != cfgInfo.mapFiles.end()) ? itInfo->second.c_str()
                                               : "unknown");
  }
  return ret;
}

static MBOOL p2rb_loadFilesToBuf(
    const char* pUserName,
    const TuningUtils::FILE_DUMP_NAMING_HINT& nddHint,
    const MINT32 bReadbackBuf,
    const MINT32& magic3A,
    const std::string& key,
    const MBOOL needSeparateFiles,
    const std::vector<std::string>& files,
    mcam::IImageBuffer* out_pImgBuf) {
  MBOOL ret = MTRUE;
  if (bReadbackBuf && files.size()) {
    out_pImgBuf->unlockBuf(pUserName);
    if (needSeparateFiles)
      ret = out_pImgBuf->loadFromFiles(files);
    else
      ret = out_pImgBuf->loadFromFile(files[0].c_str());

    if (!ret) {
      MY_LOGW(
          "p2rb: !!warn: (u%d,f%d,r%d,mn%d): user(%s): key(%s): readback buf "
          "fail: %s",
          nddHint.UniqueKey, nddHint.FrameNo, nddHint.RequestNo, magic3A,
          pUserName, key.c_str(), (*files.begin()).c_str());
    }
    const auto __usage =
        (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
         mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
         mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    out_pImgBuf->lockBuf(pUserName, __usage);
    out_pImgBuf->syncCache(mcam::eCACHECTRL_FLUSH);

    if (ret)
      debug_p2rb_saveToFile(nddHint, needSeparateFiles, key, out_pImgBuf);
  }

  return ret;
}

MVOID readbackBuf(const char* pUserName,
                  const TuningUtils::FILE_DUMP_NAMING_HINT& nddHint,
                  const MINT32 bReadbackBuf,
                  const MINT32& magic3A,
                  const std::string& key,
                  mcam::IImageBuffer* out_pImgBuf) {
  // error pre-check
  if (pUserName == NULL || out_pImgBuf == NULL) {
    MY_LOGE("p2rb: (u%d,f%d,r%d,mn%d): invalid user(%p) or imgBuf(%p)",
            nddHint.UniqueKey, nddHint.FrameNo, nddHint.RequestNo, magic3A,
            pUserName, out_pImgBuf);
    return;
  }

  TuningUtils::TUNING_REPROCESS_CFG_T cfgInfo;
  if (p2rb_getReprocInfo(pUserName, nddHint, magic3A, key, cfgInfo) != MTRUE)
    return;

  MINT imgFmt = out_pImgBuf->getImgFormat();
  MBOOL needSeparateFiles = p2rb_needSeparateFiles(imgFmt);

  std::vector<std::string> files;
  MBOOL ret = p2rb_prepareFileNamesToLoad(pUserName, nddHint, magic3A, key,
                                    imgFmt, needSeparateFiles, cfgInfo, files);

  if (ret) {
    ret = p2rb_loadFilesToBuf(pUserName, nddHint, bReadbackBuf, magic3A, key,
                              needSeparateFiles, files, out_pImgBuf);
  }
  // debug log
  MY_LOGD("p2rb: (u%d,f%d,r%d,mn%d): user(%s): key(%s): final_result: %s",
          nddHint.UniqueKey, nddHint.FrameNo, nddHint.RequestNo, magic3A,
          pUserName, key.c_str(), (ret ? "OK" : "NG"));
}

#if 0
mcam::IImageBuffer* getFirst(const std::vector<mcam::IImageBuffer*>& bufs) {
  return !bufs.empty() ? bufs[0]: NULL;
}
#endif

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam
