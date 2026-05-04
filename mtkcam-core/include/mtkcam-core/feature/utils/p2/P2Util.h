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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2UTIL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2UTIL_H_

#include <memory>
#include <string>
#include <vector>

#include "mtkcam-core/feature/utils/log/ILogger.h"
#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-core/feature/utils/p2/P2IO.h"
#include "mtkcam-core/feature/utils/p2/P2Pack.h"
#include "mtkcam-core/feature/utils/p2/P2UtilHeader.h"
#include "mtkcam-core/feature/utils/p2/PQCtrl.h"

using NSCam::NSImgStream::CropInfo;
using NSCam::NSImgStream::ExtraParamStruct;
using NSCam::NSImgStream::FrameParams;
using NSCam::NSImgStream::ImgExtraParam;
using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::PortInfo;

using NSCam::NSImgStream::IMG_EXTRA_PARAM_ID;
using NSCam::NSImgStream::IMG_PORT;
using NSCam::NSImgStream::IMG_SCENARIO_PATH;

namespace NSCam {
namespace Feature {
namespace P2Util {

constexpr const MINT32 INVALID_P2_PROFILE = -1;
constexpr const char* DUMP_CAM_PIPE_PROPERTIES =
    "vendor.debug.camera.dump.campipe";

enum {
  CROP_IMGO = 1,
  CROP_IMG2O = 1,
  CROP_IMG3O = 1,
  CROP_WDMAO = 2,
  CROP_WROTO = 3,
};

class P2TuningBuf {
 public:
  std::shared_ptr<mcam::IImageBuffer> spTunBuf;
  mcam::IImageBuffer *pP1Stt;
};

// === p2 readback define: start ===
#define P2RB_BIT_ENABLE 0x1
#define P2RB_BIT_SIM_P1OUTBUF 0x2
#define P2RB_BIT_READ_P2INBUF 0x4
// append bit from here
#define P2RB_BIT_END 0x80000000  // bit-31
// === p2 readback define: end ===

// Camera common function
MVOID initBuffer(mcam::IImageBuffer* buf);
MBOOL is4K2K(const MSize& size);
template <typename T>
MBOOL tryGet(const IMetadata& meta, MUINT32 tag, T& val) {
  MBOOL ret = MFALSE;
  IMetadata::IEntry entry = meta.entryFor(tag);
  if (!entry.isEmpty()) {
    val = entry.itemAt(0, Type2Type<T>());
    ret = MTRUE;
  }
  return ret;
}
template <typename T>
MBOOL tryGet(const IMetadata* meta, MUINT32 tag, T& val) {
  return (meta != NULL) ? tryGet<T>(*meta, tag, val) : MFALSE;
}
template <typename T>
MBOOL trySet(IMetadata& meta, MUINT32 tag, const T& val) {
  MBOOL ret = MFALSE;
  IMetadata::IEntry entry(tag);
  entry.push_back(val, Type2Type<T>());
  ret = (meta.update(tag, entry) == 0);
  return ret;
}
template <typename T>
MBOOL trySet(IMetadata* meta, MUINT32 tag, const T& val) {
  return (meta != NULL) ? trySet<T>(*meta, tag, val) : MFALSE;
}
template <typename T>
T getMeta(const IMetadata& meta, MUINT32 tag, const T& val) {
  T temp;
  return tryGet(meta, tag, temp) ? temp : val;
}
template <typename T>
T getMeta(const IMetadata* meta, MUINT32 tag, const T& val) {
  T temp;
  return tryGet(meta, tag, temp) ? temp : val;
}

CropInfo toCropInfo(const MRectF& rectF, const MUINT32 dmaConstrain);

// P2IO function
PortInfo toOutput(const P2Util::P2IO& io);
PortInfo toOutput(const P2Util::P2IO& io, IMG_PORT index);

// Tuning function
std::shared_ptr<mcam::IImageBuffer> allocateRegBuffer(size_t size);
MVOID releaseRegBuffer(std::shared_ptr<mcam::IImageBuffer> buffer);
mtk::isphal::Buffer toIspHalBuffer(const mcam::IImageBuffer* p2stt);

// Metadata function
MVOID updateExtraMeta(const P2Util::P2Pack& p2Pack, IMetadata& outHal);
MVOID updateDebugExif(const P2Util::P2Pack& p2Pack,
                      const IMetadata& inHal,
                      IMetadata& outHal);
MBOOL updateCropRegion(IMetadata& outHal, const MRect& rect);

// ImgParams util function
const char* toName(IMG_PORT index);
const char* toName(MUINT32 index);
const char* toName(const PortInfo& portInfo);
MBOOL is(const PortInfo& portInfo, IMG_PORT index);
MBOOL findInput(const FrameParams& frame, IMG_PORT portID, PortInfo& input);
MBOOL findOutput(const FrameParams& frame,
                 IMG_PORT portID,
                 PortInfo& output);
mcam::IImageBuffer* findInputBuffer(const FrameParams& frame, IMG_PORT portID);

MVOID printImgParams(const ILog& log, const ImgParams& params);
MVOID printSTT(const ILog& log,
               const mcam::IImageBuffer* p1stt,
               const mcam::IImageBuffer* p2stt,
               unsigned index = 0);
MVOID printSTT(const mcam::IImageBuffer* p1stt,
               const mcam::IImageBuffer* p2stt);
MVOID printIspHalStt(const ILog& log,
                     const mtk::isphal::Buffer& p1stt,
                     const mtk::isphal::Buffer& p2stt,
                     unsigned index = 0);
MVOID printIspHalStt(const mtk::isphal::IspTuningStatisticsP2& ispStt);
MVOID printTuningBuf(const ILog& log,
                     const P2TuningBuf& tunbuf,
                     unsigned index = 0);
MVOID printTuningBuf(const P2TuningBuf& tunbuf);

MVOID push_in(FrameParams& frame, IMG_PORT portIdx, mcam::IImageBuffer* buffer);
MVOID push_in(FrameParams& frame, IMG_PORT portIdx, const P2Util::P2IO& in);
MVOID push_out(FrameParams& frame,
               IMG_PORT portIdx,
               mcam::IImageBuffer* buffer,
               P2Util::P2IO::TYPE type,
               MINT32 transform,
               const MRectF& crop,
               const MUINT32 dmaConstrain);
MVOID push_out(FrameParams& frame,
               IMG_PORT portIdx,
               mcam::IImageBuffer* buffer,
               const MRectF& crop,
               const MUINT32 dmaConstrain);
MVOID push_out(FrameParams& frame,
               IMG_PORT portIdx,
               const P2Util::P2IO& out,
               const MRectF& crop,
               const MUINT32 dmaConstrain);

// ImgParams function
MVOID updateImgParams(ImgParams& imgParams,
                      const P2Util::P2Pack& p2Pack,
                      const P2Util::P2IOPack& io,
                      const P2TuningBuf& tuning);
ImgParams makeImgParams(const P2Util::P2Pack& p2Pack,
                        IMG_SCENARIO_PATH scen,
                        const P2Util::P2IOPack& io);
ImgParams makeImgParams(const P2Util::P2Pack& p2Pack,
                        IMG_SCENARIO_PATH scen,
                        const P2Util::P2IOPack& io,
                        const P2TuningBuf& tuning);
MVOID updateFrameParams(FrameParams& frame,
                        const P2Util::P2Pack& p2Pack,
                        const P2Util::P2IOPack& io,
                        const P2TuningBuf& tuning);
FrameParams makeFrameParams(const P2Util::P2Pack& p2Pack,
                            IMG_SCENARIO_PATH scen,
                            const P2Util::P2IOPack& io,
                            MBOOL dumpReg = MFALSE);
FrameParams makeFrameParams(const P2Util::P2Pack& p2Pack,
                            IMG_SCENARIO_PATH scen,
                            const P2Util::P2IOPack& io,
                            const P2TuningBuf& tuning,
                            MBOOL dumpReg = MFALSE);

void debug_p2rb_saveToFile(const TuningUtils::FILE_DUMP_NAMING_HINT& nddHint,
                           MBOOL bMultiPlane,
                           const std::string& key,
                           mcam::IImageBuffer* pImgBuf);
MVOID readbackBuf(const char* pUserName,
                  const TuningUtils::FILE_DUMP_NAMING_HINT& nddHint,
                  const MINT32 bReadbackBuf,
                  const MINT32& magic3A,
                  const std::string& key,
                  mcam::IImageBuffer* out_pImgBuf);

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2UTIL_H_
