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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include "pipeline/hwnode/p2/P2_Param.h"

#include <list>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#define DUMP_PATH "/data/vendor/p2_dump"

using NSCam::TuningUtils::FILE_DUMP_NAMING_HINT;
using NSCam::TuningUtils::RAW_PORT_IMGO;
using NSCam::TuningUtils::RAW_PORT_RRZO;
using NSCam::TuningUtils::YUV_PORT_NULL;
using NSCam::TuningUtils::YUV_PORT_UNDEFINED;
using NSCam::TuningUtils::YUV_PORT_WDMAO;
using NSCam::TuningUtils::YUV_PORT_WROTO;

namespace P2 {

#define F_DFT IO_FLAG_DEFAULT
#define F_CP  IO_FLAG_COPY
#define F_LI  IO_FLAG_LATE_INIT
#define F_LI_CP (IO_FLAG_LATE_INIT|IO_FLAG_COPY)


#define MAIN_META_INFO(id, dir, name, flag) \
  { id, META_INFO(id, id, dir, name, flag) }

#define SUB_META_INFO(index, id, dir, name, flag) \
  { id##_##index, META_INFO(id##_##index, id, dir, name "_" #index, flag) }

#define MAIN_IMG_INFO(id, dir, name, flag, sid) \
  { id, IMG_INFO(id, id, dir, name, flag, sid) }

#define SUB_IMG_INFO(index, id, dir, name, flag, sid)                         \
  {                                                                           \
    id##_##index,                                                             \
        IMG_INFO(id##_##index, id, dir, name "_" #index, flag, sid##_##index) \
  }

META_INFO::META_INFO() {}

META_INFO::META_INFO(ID_META sID,
                     ID_META sMirror,
                     IO_DIR sDir,
                     const std::string& sName,
                     MUINT32 sFlag)
    : id(sID), mirror(sMirror), dir(sDir), name(sName), flag(sFlag) {}

IMG_INFO::IMG_INFO() {}

IMG_INFO::IMG_INFO(ID_IMG sID,
                   ID_IMG sMirror,
                   IO_DIR sDir,
                   const std::string& sName,
                   MUINT32 sFlag,
                   ID_STREAM sId)
    : id(sID), mirror(sMirror), dir(sDir), name(sName), flag(sFlag), sID(sId) {}

#define DEF_META_INFO(index)                                               \
  SUB_META_INFO(index, IN_APP_PHY, IO_DIR_IN, "inAppPhy", F_DFT),          \
  SUB_META_INFO(index, IN_P1_APP, IO_DIR_IN, "inP1App",  F_LI_CP),         \
  SUB_META_INFO(index, IN_P1_HAL, IO_DIR_IN, "inP1Hal",  F_LI_CP),         \
  SUB_META_INFO(index, IN_P1_EARLY_HAL, IO_DIR_IN, "inP1EarlyHal", F_DFT), \
  SUB_META_INFO(index, OUT_APP_PHY, IO_DIR_OUT, "outAppPhy", F_DFT),       \
  SUB_META_INFO(index, OUT_HAL_PHY, IO_DIR_OUT, "outHalPhy", F_DFT)

const std::unordered_map<ID_META, META_INFO> P2Meta::InfoMap = {
    MAIN_META_INFO(IN_APP, IO_DIR_IN, "inApp", IO_FLAG_DEFAULT),
    MAIN_META_INFO(OUT_APP, IO_DIR_OUT, "outApp", IO_FLAG_DEFAULT),
    MAIN_META_INFO(OUT_HAL, IO_DIR_OUT, "outHal", IO_FLAG_DEFAULT),

    DEF_ENUM_BY_SENSOR(DEF_META_INFO),
};

#pragma push_macro("IN")
#pragma push_macro("OUT")
#pragma push_macro("F_DFT")
#pragma push_macro("SUB")
#pragma push_macro("MAIN")
#define IN IO_DIR_IN
#define OUT IO_DIR_OUT
#define SUB SUB_IMG_INFO
#define MAIN MAIN_IMG_INFO

#define DEF_IMG_INFO(i)                                                      \
  SUB(i, IN_OPAQUE,     IN, "inOpaque",     F_DFT,  IN_S_OPAQUE),            \
  SUB(i, IN_SEAMLESS_FULL, IN, "inSeamlessFull", F_DFT, IN_S_SEAMLESS_FULL), \
  SUB(i, IN_CAMSV_QBIN_RESIZED, IN,                                          \
      "inCamsvQBinResized", F_DFT, IN_S_CAMSV_QBIN_RESIZED),                 \
  SUB(i, IN_FULL,       IN, "inFull",       F_DFT,  IN_S_FULL),              \
  SUB(i, IN_FULL_ME,    IN, "inFull_me",    F_DFT,  IN_S_FULL_ME),           \
  SUB(i, IN_FULL_SE,    IN, "inFull_se",    F_DFT,  IN_S_FULL_SE),           \
  SUB(i, IN_RESIZED,    IN, "inResized",    F_LI,  IN_S_RESIZED),           \
  SUB(i, IN_RESIZED_R2, IN, "inResized_r2", F_LI,  IN_S_RESIZED_R2),        \
  SUB(i, IN_RESIZED_R3, IN, "inResized_r3", F_LI,  IN_S_RESIZED_R3),        \
  SUB(i, IN_RESIZED_R4, IN, "inResized_r4", F_LI,  IN_S_RESIZED_R4),        \
  SUB(i, IN_RESIZED_R5, IN, "inResized_r5", F_LI,  IN_S_RESIZED_R5),        \
  SUB(i, IN_ME0,        IN, "inME0",        F_LI,  IN_S_ME0),               \
  SUB(i, IN_EXT_ME0,    IN, "inExtME0",     F_LI,  IN_S_EXT_ME0),           \
  SUB(i, IN_SAT_REF,    IN, "inSatRef",     F_LI,  IN_S_SAT_REF),           \
  SUB(i, IN_FE,         IN, "inFE",         F_LI,  IN_S_FE),                \
  SUB(i, IN_DEPTH,      IN, "inDepth",      F_LI,  IN_S_DEPTH),             \
  SUB(i, IN_AI_STREAM,  IN, "inAIStream",   F_LI,  IN_S_AI_STREAM),         \
  SUB(i, IN_VAINRRAW,   IN, "inVainrRaw",   F_LI,  IN_S_VAINRRAW),          \
  SUB(i, IN_P1STT,      IN, "inP1STT",      F_LI,  IN_S_P1STT)


const std::unordered_map<ID_IMG, IMG_INFO> P2Img::InfoMap = {
  MAIN(IN_REPROCESS,     IN,   "inReprocess",   F_DFT,   IN_S_REPROCESS),
  MAIN(IN_REPROCESS2,    IN,   "inReprocess2",  F_DFT,   IN_S_REPROCESS2),
  MAIN(IN_REPROCESS_HAL, IN,  "inReprocessHal", F_DFT,   IN_S_REPROCESS_HAL),
  MAIN(IN_FULL_APP,      IN,   "inFullApp",     F_DFT,   IN_S_FULL_APP),
  MAIN(OUT_FD,           OUT,  "outFD",         F_DFT,   OUT_S_FD),
  MAIN(OUT_FULL,         OUT,  "outFull",       F_DFT,   OUT_S_FULL),
  MAIN(OUT_THN_YUV,      OUT,  "outThumbYUV",   F_DFT,   OUT_S_THN_YUV),
  MAIN(OUT_JPEG_YUV,     OUT,  "outJpegYUV",    F_DFT,   OUT_S_JPEG_YUV),
  MAIN(OUT_JPEG,         OUT,  "outJpeg",       F_DFT,   OUT_S_JPEG),
  MAIN(OUT_AISEG_MAP_YUV, OUT, "outAisegMap",   F_DFT,   OUT_S_AISEG_MAP_YUV),
  MAIN(OUT_YUV,          OUT,  "outYUV",        F_DFT,   OUT_S_YUV),
  MAIN(OUT_POSTVIEW,     OUT,  "outPostView",   F_DFT,   OUT_S_POSTVIEW),
  MAIN(OUT_CLEAN,        OUT,  "outClean",      F_DFT,   OUT_S_CLEAN),
  MAIN(OUT_DEPTH,        OUT,  "outDepth",      F_DFT,   OUT_S_DEPTH),
  MAIN(OUT_BOKEH,        OUT,  "outBokeh",      F_DFT,   OUT_S_BOKEH),
  MAIN(OUT_RAW,          OUT,  "outRaw",        F_DFT,   OUT_S_RAW),
  MAIN(OUT_RAW_ME,       OUT,  "outRaw_me",     F_DFT,   OUT_S_RAW_ME),
  MAIN(OUT_RAW_SE,       OUT,  "outRaw_se",     F_DFT,   OUT_S_RAW_SE),
  MAIN(OUT_APP_DEPTH,    OUT,  "outAppDepth",   F_DFT,   OUT_S_APP_DEPTH),

  DEF_ENUM_BY_SENSOR(DEF_IMG_INFO),
};

#pragma pop_macro("IN")
#pragma pop_macro("OUT")
#pragma pop_macro("F_DFT")
#pragma pop_macro("SUB")
#pragma pop_macro("MAIN")

const std::vector<ID_IMG> P2InIDMap::InputRrzImgIDs = {
    IN_RESIZED,    IN_RESIZED_R2, IN_RESIZED_R3,
    IN_RESIZED_R4, IN_RESIZED_R5, IN_ME0, IN_EXT_ME0, IN_SAT_REF,
};

// ID Mapping Function (Meta)

#define MAKE_META_FUNC(index)                                       \
  static ID_META _getMetaID_##index(ID_META id) {                   \
    switch (id) {                                                   \
      case IN_APP:        return IN_APP;                            \
      case SENSOR_META_START:     return SENSOR_META_START_##index; \
      case IN_P1_APP:     return IN_P1_APP_##index;                 \
      case IN_P1_HAL:     return IN_P1_HAL_##index;                 \
      case IN_P1_EARLY_HAL:     return IN_P1_EARLY_HAL_##index;     \
      case IN_APP_PHY:    return IN_APP_PHY_##index;                \
      case OUT_APP_PHY:   return OUT_APP_PHY_##index;               \
      case OUT_HAL_PHY:   return OUT_HAL_PHY_##index;               \
      case SENSOR_META_END:     return SENSOR_META_END_##index;     \
      default:            return NO_META;                           \
    }                                                               \
  }

#define MAKE_META_FUNC_PTR(index) &_getMetaID_##index

DEF_FUNC_BY_SENSOR(MAKE_META_FUNC)

const std::vector<P2InIDMap::metaFp> P2InIDMap::MetaFs = {
    DEF_ENUM_BY_SENSOR(MAKE_META_FUNC_PTR),
};

// ID Mapping Function (Image)

#define MAKE_IMG_FUNC(index)                                           \
  static ID_IMG _getImgID_##index(ID_IMG id) {                         \
    switch (id) {                                                      \
      case IN_REPROCESS:      return IN_REPROCESS;                     \
      case IN_REPROCESS2:     return IN_REPROCESS2;                    \
      case IN_REPROCESS_HAL:  return IN_REPROCESS_HAL;                 \
      case SENSOR_IMG_START:  return SENSOR_IMG_START_##index;         \
      case IN_OPAQUE:         return IN_OPAQUE_##index;                \
      case IN_SEAMLESS_FULL:  return IN_SEAMLESS_FULL_##index;         \
      case IN_CAMSV_QBIN_RESIZED: return IN_CAMSV_QBIN_RESIZED_##index;\
      case IN_FULL:           return IN_FULL_##index;                  \
      case IN_FULL_ME:        return IN_FULL_ME_##index;               \
      case IN_FULL_SE:        return IN_FULL_SE_##index;               \
      case IN_FULL_APP:       return IN_FULL_APP;                      \
      case IN_RESIZED:        return IN_RESIZED_##index;               \
      case IN_RESIZED_R2:     return IN_RESIZED_R2_##index;            \
      case IN_RESIZED_R3:     return IN_RESIZED_R3_##index;            \
      case IN_RESIZED_R4:     return IN_RESIZED_R4_##index;            \
      case IN_RESIZED_R5:     return IN_RESIZED_R5_##index;            \
      case IN_ME0:            return IN_ME0_##index;                   \
      case IN_EXT_ME0:        return IN_EXT_ME0_##index;               \
      case IN_FE:             return IN_FE_##index;                    \
      case IN_DEPTH:          return IN_DEPTH_##index;                 \
      case IN_AI_STREAM:      return IN_AI_STREAM_##index;             \
      case IN_VAINRRAW:       return IN_VAINRRAW_##index;              \
      case IN_P1STT:          return IN_P1STT_##index;                 \
      case SENSOR_IMG_END:    return SENSOR_IMG_END_##index;           \
      default:                                                         \
        return NO_IMG;                                                 \
    }                                                                  \
  }

#define MAKE_IMG_FUNC_PTR(index) &_getImgID_##index

DEF_FUNC_BY_SENSOR(MAKE_IMG_FUNC)

const std::vector<P2InIDMap::imgFp> P2InIDMap::ImgFs = {
    DEF_ENUM_BY_SENSOR(MAKE_IMG_FUNC_PTR),
};

// ID Mapping Function (ImageStream)

#define MAKE_IMG_STREAM_FUNC(index)                                          \
  static ID_STREAM _getImgStreamID_##index(ID_STREAM id) {                   \
    switch (id) {                                                            \
      case IN_S_REPROCESS:        return IN_S_REPROCESS;                     \
      case IN_S_REPROCESS2:       return IN_S_REPROCESS2;                    \
      case IN_S_REPROCESS_HAL:    return IN_S_REPROCESS_HAL;                 \
      case SENSOR_S_IMG_START:    return SENSOR_S_IMG_START_##index;         \
      case IN_S_OPAQUE:           return IN_S_OPAQUE_##index;                \
      case IN_S_SEAMLESS_FULL:    return IN_S_SEAMLESS_FULL_##index;         \
      case IN_S_CAMSV_QBIN_RESIZED: return IN_S_CAMSV_QBIN_RESIZED_##index;  \
      case IN_S_FULL:             return IN_S_FULL_##index;                  \
      case IN_S_FULL_ME:          return IN_S_FULL_ME_##index;               \
      case IN_S_FULL_SE:          return IN_S_FULL_SE_##index;               \
      case IN_S_FULL_APP:         return IN_S_FULL_APP;                      \
      case IN_S_RESIZED:          return IN_S_RESIZED_##index;               \
      case IN_S_RESIZED_R2:       return IN_S_RESIZED_R2_##index;            \
      case IN_S_RESIZED_R3:       return IN_S_RESIZED_R3_##index;            \
      case IN_S_RESIZED_R4:       return IN_S_RESIZED_R4_##index;            \
      case IN_S_RESIZED_R5:       return IN_S_RESIZED_R5_##index;            \
      case IN_S_ME0:              return IN_S_ME0_##index;                   \
      case IN_S_EXT_ME0:          return IN_S_EXT_ME0_##index;               \
      case IN_S_SAT_REF:          return IN_S_SAT_REF_##index;               \
      case IN_S_FE:               return IN_S_FE_##index;                    \
      case IN_S_DEPTH:            return IN_S_DEPTH_##index;                 \
      case IN_S_AI_STREAM:        return IN_S_AI_STREAM_##index;             \
      case IN_S_VAINRRAW:         return IN_S_VAINRRAW_##index;              \
      case IN_S_P1STT:            return IN_S_P1STT_##index;                 \
      case SENSOR_S_IMG_END:      return SENSOR_S_IMG_END_##index;           \
      default:                    return NO_STREAM;                          \
    }                                                                        \
  }

#define MAKE_IMG_STREAM_FUNC_PTR(index) &_getImgStreamID_##index

DEF_FUNC_BY_SENSOR(MAKE_IMG_STREAM_FUNC)

const std::vector<P2InIDMap::imgStreamFp> P2InIDMap::ImgStreamFs = {
    DEF_ENUM_BY_SENSOR(MAKE_IMG_STREAM_FUNC_PTR),
};

#define DEF_STREAM_IMG_MAP(index)       \
  case IN_S_OPAQUE##_##index:           return {IN_OPAQUE##_##index};       \
  case IN_S_SEAMLESS_FULL##_##index:    return {IN_SEAMLESS_FULL##_##index};\
  case IN_S_CAMSV_QBIN_RESIZED##_##index:                                   \
      return {IN_CAMSV_QBIN_RESIZED##_##index};                             \
  case IN_S_FULL##_##index:             return {IN_FULL##_##index};         \
  case IN_S_FULL_ME##_##index:          return {IN_FULL_ME##_##index};      \
  case IN_S_FULL_SE##_##index:          return {IN_FULL_SE##_##index};      \
  case IN_S_RESIZED##_##index:          return {IN_RESIZED##_##index};      \
  case IN_S_RESIZED_R2##_##index:       return {IN_RESIZED_R2##_##index};   \
  case IN_S_RESIZED_R3##_##index:       return {IN_RESIZED_R3##_##index};   \
  case IN_S_RESIZED_R4##_##index:       return {IN_RESIZED_R4##_##index};   \
  case IN_S_RESIZED_R5##_##index:       return {IN_RESIZED_R5##_##index};   \
  case IN_S_ME0##_##index:              return {IN_ME0##_##index};          \
  case IN_S_EXT_ME0##_##index:          return {IN_EXT_ME0##_##index};      \
  case IN_S_SAT_REF##_##index:          return {IN_SAT_REF##_##index};      \
  case IN_S_FE##_##index:               return {IN_FE##_##index};           \
  case IN_S_DEPTH##_##index:            return {IN_DEPTH##_##index};        \
  case IN_S_AI_STREAM##_##index:        return {IN_AI_STREAM##_##index};    \
  case IN_S_VAINRRAW##_##index:         return {IN_VAINRRAW##_##index};     \
  case IN_S_P1STT##_##index:            return {IN_P1STT##_##index};


std::list<ID_IMG> getImgsFromStream(ID_STREAM id) {
  switch (id) {
    case IN_S_REPROCESS:          return {IN_REPROCESS};
    case IN_S_REPROCESS2:         return {IN_REPROCESS2};
    case IN_S_REPROCESS_HAL:      return {IN_REPROCESS_HAL};
    case IN_S_FULL_APP:           return {IN_FULL_APP};
    case OUT_S_FD:                return {OUT_FD};
    case OUT_S_FULL:              return {OUT_FULL};
    case OUT_S_THN_YUV:           return {OUT_THN_YUV};
    case OUT_S_JPEG_YUV:          return {OUT_JPEG_YUV};
    case OUT_S_JPEG:              return {OUT_JPEG};
    case OUT_S_AISEG_MAP_YUV:     return {OUT_AISEG_MAP_YUV};
    case OUT_S_YUV:               return {OUT_YUV};
    case OUT_S_POSTVIEW:          return {OUT_POSTVIEW};
    case OUT_S_CLEAN:             return {OUT_CLEAN};
    case OUT_S_DEPTH:             return {OUT_DEPTH};
    case OUT_S_BOKEH:             return {OUT_BOKEH};
    case OUT_S_RAW:               return {OUT_RAW};
    case OUT_S_RAW_ME:            return {OUT_RAW_ME};
    case OUT_S_RAW_SE:            return {OUT_RAW_SE};
    case OUT_S_APP_DEPTH:         return {OUT_APP_DEPTH};
      DEF_SWITCH_BY_SENSOR(DEF_STREAM_IMG_MAP);
    default:
      return {};
  }
}

IO_DIR getDirFromStream(ID_STREAM id) {
  std::list<ID_IMG> list = getImgsFromStream(id);
  IO_DIR dir = IO_DIR_UNKNOWN;
  if (!list.empty()) {
    dir = P2Img::getImgInfo(list.front()).dir;
  }
  return dir;
}

}  // namespace P2
#include "P2_DebugControl.h"
#define P2_CLASS_TAG P2InIDMap
#define P2_TRACE TRACE_P2_INIDMAP
#include "P2_LogHeader.h"
namespace P2 {

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

P2InIDMap::P2InIDMap(const MUINT32 mainSensorID,
                     const std::vector<MUINT32>& subSensorIDList)
    : mMainSensorID(mainSensorID)
    , mSubSensorIDList(subSensorIDList) {
  size_t size = subSensorIDList.size();

  mSensor2MetaFp[mainSensorID] = MetaFs[0];
  mSensor2ImgFp[mainSensorID] = ImgFs[0];
  mSensor2ImgStreamFp[mainSensorID] = ImgStreamFs[0];
  mMeta2Sensor.emplace_back(MetaFs[0](SENSOR_META_START),
                            MetaFs[0](SENSOR_META_END), mainSensorID);
  mImg2Sensor.emplace_back(ImgFs[0](SENSOR_IMG_START),
                           ImgFs[0](SENSOR_IMG_END), mainSensorID);
  mStream2Sensor.emplace_back(ImgStreamFs[0](SENSOR_S_IMG_START),
                              ImgStreamFs[0](SENSOR_S_IMG_END), mainSensorID);
  size_t allowSize = size + 1;
  if (allowSize > MetaFs.size() || allowSize > ImgFs.size() ||
      allowSize > ImgStreamFs.size()) {
    MY_LOGF(
        "ERROR sensor ID list(%zu) > metaFs(%zu) or imgFs(%zu) or "
        "imgStreamFs(%zu)",
        size, MetaFs.size(), ImgFs.size(), ImgStreamFs.size());
  } else {
    for (MUINT32 index = 0; index < size; index++) {
      MUINT32 sId = subSensorIDList[index];
      if (sId == mainSensorID) {
        MY_LOGF("ERROR main Sensor ID (%u) in subID List !!", mainSensorID);
      }
      MUINT32 mapInd = index + 1;
      mSensor2MetaFp[sId] = MetaFs[mapInd];
      mSensor2ImgFp[sId] = ImgFs[mapInd];
      mSensor2ImgStreamFp[sId] = ImgStreamFs[mapInd];
      mMeta2Sensor.emplace_back(MetaFs[mapInd](SENSOR_META_START),
                                MetaFs[mapInd](SENSOR_META_END), sId);
      mImg2Sensor.emplace_back(ImgFs[mapInd](SENSOR_IMG_START),
                               ImgFs[mapInd](SENSOR_IMG_END), sId);
      mStream2Sensor.emplace_back(ImgStreamFs[mapInd](SENSOR_S_IMG_START),
                                  ImgStreamFs[mapInd](SENSOR_S_IMG_END), sId);
    }
  }
  check();
}

MVOID P2InIDMap::check() const {
  for (const auto& it : mMeta2Sensor) {
    if (it.mStart == NO_META || it.mEnd == NO_META) {
      MY_LOGF("sensorID(%d) meta start(%d)/end(%d) error!",
        it.mSensorID, it.mStart, it.mEnd);
    }
    TRACE_FUNC("sensorID(%d) meta start(%d)/end(%d)",
        it.mSensorID, it.mStart, it.mEnd);
  }
  for (const auto& it : mImg2Sensor) {
    if (it.mStart == NO_IMG || it.mEnd == NO_IMG) {
      MY_LOGF("sensorID(%d) img start(%d)/end(%d) error!",
        it.mSensorID, it.mStart, it.mEnd);
    }
    TRACE_FUNC("sensorID(%d) img start(%d)/end(%d)",
        it.mSensorID, it.mStart, it.mEnd);
  }
  for (const auto& it : mStream2Sensor) {
    if (it.mStart == NO_STREAM || it.mEnd == NO_STREAM) {
      MY_LOGF("sensorID(%d) stream start(%d)/end(%d) error!",
        it.mSensorID, it.mStart, it.mEnd);
    }
    TRACE_FUNC("sensorID(%d) stream start(%d)/end(%d)",
        it.mSensorID, it.mStart, it.mEnd);
  }
}

MUINT32 P2InIDMap::get1stSubSensor() const {
  return mSubSensorIDList.size() ? mSubSensorIDList[0] : INVALID_SENSOR_ID;
}

ID_META P2InIDMap::getMetaID(const MUINT32 sensorID, const ID_META inID) const {
  auto it = mSensor2MetaFp.find(sensorID);
  return (it != mSensor2MetaFp.end()) ? it->second(inID) : NO_META;
}
ID_IMG P2InIDMap::getImgID(const MUINT32 sensorID, const ID_IMG inID) const {
  auto it = mSensor2ImgFp.find(sensorID);
  return (it != mSensor2ImgFp.end()) ? it->second(inID) : NO_IMG;
}

ID_STREAM P2InIDMap::getImgStreamID(const MUINT32 sensorID,
                                    const ID_STREAM inID) const {
  auto it = mSensor2ImgStreamFp.find(sensorID);
  return (it != mSensor2ImgStreamFp.end()) ? it->second(inID) : NO_STREAM;
}

P2InIDMap::metaFp P2InIDMap::getMetaMap(const MUINT32 sensorID) const {
  auto it = mSensor2MetaFp.find(sensorID);
  return (it != mSensor2MetaFp.end()) ? it->second : NULL;
}

P2InIDMap::imgFp P2InIDMap::getImgMap(const MUINT32 sensorID) const {
  auto it = mSensor2ImgFp.find(sensorID);
  return (it != mSensor2ImgFp.end()) ? it->second : NULL;
}

P2InIDMap::imgStreamFp P2InIDMap::getImgStreamMap(
    const MUINT32 sensorID) const {
  auto it = mSensor2ImgStreamFp.find(sensorID);
  return (it != mSensor2ImgStreamFp.end()) ? it->second : NULL;
}

MUINT32 P2InIDMap::getSensorID(const ID_META inID) const {
  for (const auto& it : mMeta2Sensor) {
    if (inID > it.mStart && inID < it.mEnd) return it.mSensorID;
  }
  return INVALID_SENSOR_ID;
}

MUINT32 P2InIDMap::getSensorID(const ID_IMG inID) const {
  for (const auto& it : mImg2Sensor) {
    if (inID > it.mStart && inID < it.mEnd) return it.mSensorID;
  }
  return INVALID_SENSOR_ID;
}

MUINT32 P2InIDMap::getSensorID(const ID_STREAM inID) const {
  for (const auto& it : mStream2Sensor) {
    if (inID > it.mStart && inID < it.mEnd) return it.mSensorID;
  }
  return INVALID_SENSOR_ID;
}

const META_INFO& P2Meta::getMetaInfo(ID_META id) {
  static const META_INFO sInvalid = {ID_META_INVALID, ID_META_INVALID,
                                     IO_DIR_UNKNOWN, "invalid",
                                     IO_FLAG_INVALID};

  auto it = P2Meta::InfoMap.find(id);
  return (it != P2Meta::InfoMap.end()) ? it->second : sInvalid;
}

std::shared_ptr<P2CBMetaHandler> P2Meta::getCBMetaHandler() const {
  // only for input meta used
  return nullptr;
}

const IMG_INFO& P2Img::getImgInfo(ID_IMG id) {
  static const IMG_INFO sInvalid = {ID_IMG_INVALID,  ID_IMG_INVALID,
                                    IO_DIR_UNKNOWN,  "invalid",
                                    IO_FLAG_INVALID, ID_STREAM_INVALID};

  auto it = P2Img::InfoMap.find(id);
  return (it != P2Img::InfoMap.end()) ? it->second : sInvalid;
}

const char* P2Meta::getName(ID_META id) {
  const char* name = "unknown";
  auto it = P2Meta::InfoMap.find(id);
  if (it != P2Meta::InfoMap.end()) {
    name = it->second.name.c_str();
  }
  return name;
}

const char* P2Img::getName(ID_IMG id) {
  const char* name = "unknown";
  auto it = P2Img::InfoMap.find(id);
  if (it != P2Img::InfoMap.end()) {
    name = it->second.name.c_str();
  }
  return name;
}

P2Meta::P2Meta(const ILog& log, const std::shared_ptr<P2DebugData>& p2Dbg,
               const P2Pack& p2Pack, ID_META id)
    : mLog(log), mP2Pack(p2Pack), mP2Debug(p2Dbg), mMetaID(id) {}

ID_META P2Meta::getID() const {
  return mMetaID;
}

}  // namespace P2
#include "P2_DebugControl.h"
#define P2_CLASS_TAG P2Img
#define P2_TRACE TRACE_P2_IMG
#include "P2_LogHeader.h"
namespace P2 {

P2Img::P2Img(const ILog& log,
             const std::shared_ptr<P2DebugData>& p2Dbg,
             const P2Pack& p2Pack,
             ID_IMG id,
             MUINT32 debugIndex,
             IMG_TYPE type)
    : mLog(log), mP2Debug(p2Dbg),
      mP2Pack(p2Pack), mImgID(id), mDebugIndex(debugIndex), mType(type) {
  IMG_INFO info = getImgInfo(mImgID);
  mImgMirrorID = info.mirror;
}

ID_IMG P2Img::getID() const {
  return mImgID;
}

ID_IMG P2Img::getMirrorID() const {
  return mImgMirrorID;
}

const char* P2Img::getHumanName() const {
  const char* name = getName(mImgID);
  if (mImgID == OUT_FD) {
    name = "fd";
  } else if (mImgID == OUT_YUV) {
    name = isDisplay() ? "display" :
           isRecord() ? "record" :
           isPhysicalStream() ? "physical" :
           "previewCB";
  }
  return name;
}

IMG_TYPE P2Img::getImgType() const {
  return mType;
}

ID_IMG P2Img::getSrcMirrorID() const {
  return NO_IMG;
}

MVOID P2Img::setImgInfo(const MSize& size,
                        const std::vector<MINT64>& timestamp) {
  std::vector<mcam::IImageBuffer*> imgs = this->getIImageBufferPtrs();
  MUINT32 iSize = imgs.size(), tSize = timestamp.size();
  MBOOL setSize = (size.w && size.h);
  MINT64 ts = 0;
  for (MUINT32 i = 0; i < iSize; ++i) {
    if (i < tSize) {
      ts = timestamp[i];
    }
    if (imgs[i]) {
      imgs[i]->setTimestamp(ts);
      if (setSize) {
        imgs[i]->setExtParam(size);
      }
    }
  }
}

MVOID P2Img::setImgSize(const MSize& size) {
  for (mcam::IImageBuffer* img : this->getIImageBufferPtrs()) {
    if (img) {
      img->setExtParam(size);
    }
  }
}

MBOOL P2Img::isDisplay() const {
  return mType == IMG_TYPE_DISPLAY;
}

MBOOL P2Img::isRecord() const {
  return mType == IMG_TYPE_RECORD;
}

MBOOL P2Img::isVss() const {
  return mType == IMG_TYPE_VSS;
}

MBOOL P2Img::isThumbnail() const {
  return mType == IMG_TYPE_THUMBNAIL;
}

MBOOL P2Img::isPhysicalStream() const {
  return mType == IMG_TYPE_PHYSICAL;
}

MBOOL P2Img::isFD() const {
  return mType == IMG_TYPE_FD;
}

MVOID P2Img::setTimestamp(const std::vector<MINT64>& timestamp) {
  std::vector<mcam::IImageBuffer*> imgs = this->getIImageBufferPtrs();
  MUINT32 iSize = imgs.size(), tSize = timestamp.size();
  MINT64 ts = 0;
  for (MUINT32 i = 0; i < iSize; ++i) {
    if (i < tSize) {
      ts = timestamp[i];
    }
    if (imgs[i]) {
      imgs[i]->setTimestamp(ts);
    }
  }
}

NSCam::EImageFormat P2Img::getImgFormat() const {
  NSCam::EImageFormat fmt = NSCam::eImgFmt_UNKNOWN;
  if (isValid()) {
    mcam::IImageBuffer* img = getIImageBufferPtr();
    if (img) {
      fmt = (NSCam::EImageFormat)img->getImgFormat();
    }
  }
  return fmt;
}

MSize P2Img::getImgSize() const {
  MSize size(0, 0);
  if (isValid()) {
    mcam::IImageBuffer* img = getIImageBufferPtr();
    if (img) {
      size = img->getImgSize();
    }
  }
  return size;
}

std::shared_ptr<P2CBHandler> P2Img::getCBHandler() const {
  // only for input buffer used
  return nullptr;
}

std::shared_ptr<P2AppCBHandler> P2Img::getAppCBHandler() const {
  // only for output record buffer used
  return nullptr;
}

MSize P2Img::getTransformSize() const {
  MSize size(0, 0);
  if (isValid()) {
    auto holder = getAppCBHandler();
    mcam::IImageBuffer* img = holder ? NULL : getIImageBufferPtr();
    size = holder ? holder->getImgSize() :
                img ? img->getImgSize() : size;
    if (getTransform() & eTransform_ROT_90) {
      size = MSize(size.h, size.w);
    }
  }
  return size;
}

const char* P2Img::Fmt2Name(MINT fmt) {
  switch (fmt) {
    case NSCam::eImgFmt_RGBA8888:               return "rgba";
    case NSCam::eImgFmt_RGB888:                 return "rgb";
    case NSCam::eImgFmt_RGB565:                 return "rgb565";
    case NSCam::eImgFmt_STA_BYTE:               return "byte";
    case NSCam::eImgFmt_YVYU:                   return "yvyu";
    case NSCam::eImgFmt_UYVY:                   return "uyvy";
    case NSCam::eImgFmt_VYUY:                   return "vyuy";
    case NSCam::eImgFmt_YUY2:                   return "yuy2";
    case NSCam::eImgFmt_YV12:                   return "yv12";
    case NSCam::eImgFmt_YV16:                   return "yv16";
    case NSCam::eImgFmt_NV16:                   return "nv16";
    case NSCam::eImgFmt_NV61:                   return "nv61";
    case NSCam::eImgFmt_NV12:                   return "nv12";
    case NSCam::eImgFmt_NV21:                   return "nv21";
    case NSCam::eImgFmt_I420:                   return "i420";
    case NSCam::eImgFmt_I422:                   return "i422";
    case NSCam::eImgFmt_Y800:                   return "y8";
    case NSCam::eImgFmt_YUV_P210:               return "yuv_p210";
    case NSCam::eImgFmt_YVU_P210:               return "yvu_p210";
    case NSCam::eImgFmt_YUV_P210_3PLANE:        return "yuv_p210_3plane";
    case NSCam::eImgFmt_YVU_P010:               return "yuv_p010";
    case NSCam::eImgFmt_YUV_P010_3PLANE:        return "yuv_p010_3plane";
    case NSCam::eImgFmt_MTK_YUV_P210:           return "mtk_yuv_p210";
    case NSCam::eImgFmt_MTK_YVU_P210:           return "mtk_yvu_p210";
    case NSCam::eImgFmt_MTK_YUV_P210_3PLANE:    return "mtk_yuv_p210_3plane";
    case NSCam::eImgFmt_MTK_YUV_P010:           return "mtk_yuv_p010";
    case NSCam::eImgFmt_MTK_YVU_P010:           return "mtk_yvu_p010";
    case NSCam::eImgFmt_MTK_YUV_P010_3PLANE:    return "mtk_yuv_p010_3plane";
    case NSCam::eImgFmt_YUV_P012:               return "yuv_p012";
    case NSCam::eImgFmt_YVU_P012:               return "yvu_p012";
    case NSCam::eImgFmt_MTK_YUV_P012:           return "mtk_yuv_p012";
    case NSCam::eImgFmt_MTK_YVU_P012:           return "mtk_yvu_p012";
    case NSCam::eImgFmt_BAYER8:                 return "bayer8";
    case NSCam::eImgFmt_BAYER10:                return "bayer10";
    case NSCam::eImgFmt_BAYER12:                return "bayer12";
    case NSCam::eImgFmt_BAYER14:                return "bayer14";
    case NSCam::eImgFmt_BAYER12_UNPAK:          return "bayer12_unpak";
    case NSCam::eImgFmt_FG_BAYER8:              return "fg_bayer8";
    case NSCam::eImgFmt_FG_BAYER10:             return "fg_bayer10";
    case NSCam::eImgFmt_FG_BAYER12:             return "fg_bayer12";
    case NSCam::eImgFmt_FG_BAYER14:             return "fg_bayer14";
    case NSCam::eImgFmt_AFBC_RGBA8888:          return "afbc_rgba";
    case NSCam::eImgFmt_AFBC_NV12:              return "afbc_nv12";
    case NSCam::eImgFmt_AFBC_NV21:              return "afbc_nv21";
    case NSCam::eImgFmt_AFBC_YV12:              return "afbc_yv12";
    case NSCam::eImgFmt_AFBC_YUV_P010:          return "afbc_yuv_p010";
    case NSCam::eImgFmt_UFBC_BAYER10:           return "ufbc_bayer10";
    case NSCam::eImgFmt_UFBC_BAYER12:           return "ufbc_bayer12";
    case NSCam::eImgFmt_UFBC_BAYER14:           return "ufbc_bayer14";
    case NSCam::eImgFmt_UFBC_NV12:              return "ufbc_nv12";
    case NSCam::eImgFmt_UFBC_YUV_P010:          return "ufbc_yuv_p010";
    case NSCam::eImgFmt_UFBC_YUV_P012:          return "ufbc_yuv_p012";
    case NSCam::eImgFmt_FG_BAYER12_PAK_2PLANE:  return "fg2p_12";
    case NSCam::eImgFmt_FG_BAYER12_PAK_3PLANE:  return "fg3p_12";
    case NSCam::eImgFmt_RGB12_PAK_4PLANE:       return "rgb4p_12";
    case NSCam::eImgFmt_SMVR_BATCH02:        return "smvr_batch02";
    case NSCam::eImgFmt_SMVR_BATCH04:        return "smvr_batch04";
    case NSCam::eImgFmt_SMVR_BATCH08:        return "smvr_batch08";
    case NSCam::eImgFmt_SMVR_BATCH16:        return "smvr_batch16";
    case NSCam::eImgFmt_SMVR_BATCH32:        return "smvr_batch32";
    default:                                    return "unknown";
  }
}

MVOID P2Img::dumpBuffer() const {
  MUINT32 index = 0;
  for (mcam::IImageBuffer* buffer : this->getIImageBufferPtrs()) {
    dumpBuffer(buffer, index++);
  }
}

MVOID P2Img::dumpBuffer(mcam::IImageBuffer* buffer, unsigned index) const {
  if (buffer) {
    MUINT32 bufWidth, bufHeight, imgWidth, imgHeight;
    MUINT32 strideB, sizeB, pbpp, ibpp;
    MINT format = buffer->getImgFormat();
    strideB = buffer->getBufStridesInBytes(0);
    sizeB = buffer->getBufSizeInBytes(0);
    pbpp = buffer->getPlaneBitsPerPixel(0);
    ibpp = buffer->getImgBitsPerPixel();
    pbpp = pbpp ? pbpp : 8;
    ibpp = ibpp ? ibpp : 8;
    bufWidth = strideB * 8 / pbpp;
    bufWidth = bufWidth ? bufWidth : 1;
    bufHeight = sizeB / bufWidth;
    if (buffer->getPlaneCount() == 1) {
      bufHeight = bufHeight * 8 / ibpp;
    }
    imgWidth = buffer->getImgSize().w;
    imgHeight = buffer->getImgSize().h;

    char path[256];
    int res =
        snprintf(path, sizeof(path),
                 DUMP_PATH "/%04d_%04dm%02d_%02d_%s_%dx%d-PW%d-PH%d_%d_%d.%s",
                 getMWFrameNo(), mLog.getLogFrameID(), index, mDebugIndex,
                 getHumanName(), imgWidth, imgHeight, bufWidth, bufHeight,
                 strideB, buffer->getColorArrangement(), Fmt2Name(format));
    MY_LOGE_IF((res < 0), "file dump snprintf FAIL!");
    buffer->saveToFile(path);
  }
}

MVOID P2Img::dumpNddBuffer() const {
  MUINT32 index = 0;
  for (mcam::IImageBuffer* buffer : this->getIImageBufferPtrs()) {
    dumpNddBuffer(buffer, index++);
  }
}

MVOID P2Img::dumpNddBuffer(mcam::IImageBuffer* buffer, unsigned index) const {
  if (buffer) {
    if (!mP2Debug) {
      MY_LOGF("No P2S Debug data for dump !!!");
    }
    char filename[256] = {0};
    char indexStr[16] = "";
    if (index) {
      int res = snprintf(indexStr, sizeof(indexStr), "-%u", index);
      MY_LOGE_IF((res < 0), "file NDD dump snprintf FAIL!");
    }

    IMG_INFO info = getImgInfo(mImgID);
    unsigned rn = 0;
    switch (info.mirror) {
      case IN_RESIZED:    rn = 1; break;
      case IN_RESIZED_R2: rn = 2; break;
      case IN_RESIZED_R3: rn = 3; break;
      case IN_RESIZED_R4: rn = 4; break;
      case IN_RESIZED_R5: rn = 5; break;
      default: break;
    }

    FILE_DUMP_NAMING_HINT hint;
    MUINT32 sID = mP2Pack.getSensorData().mSensorID;
    hint = mP2Debug->mP2NddMap[sID].mNDDHint;
    extract(&hint, buffer);

    switch (info.mirror) {
      case IN_FULL:
        genFileName_RAW(filename, sizeof(filename), &hint, RAW_PORT_IMGO,
                        indexStr);
        break;

      case IN_RESIZED:
      case IN_RESIZED_R2:
      case IN_RESIZED_R3:
      case IN_RESIZED_R4:
      case IN_RESIZED_R5: {
        if (NSCam::isHalRawFormat(
                (NSCam::EImageFormat)buffer->getImgFormat())) {
          genFileName_RAW(filename, sizeof(filename), &hint, RAW_PORT_RRZO,
                          indexStr);
        } else {
          char yuvoStr[16] = "yuvo";
          int res = snprintf(yuvoStr, sizeof(yuvoStr), "yuvor%u%s",
                             rn, indexStr);
          MY_LOGE_IF((res < 0), "file NDD dump snprintf FAIL!");
          genFileName_YUV(filename, sizeof(filename), &hint, YUV_PORT_NULL,
                          yuvoStr);
        }
      } break;
      case IN_ME0:
          genFileName_YUV(filename, sizeof(filename), &hint, YUV_PORT_NULL,
                          "meo");
        break;
      case IN_EXT_ME0:
          genFileName_YUV(filename, sizeof(filename), &hint, YUV_PORT_NULL,
                          "extMeo");
        break;
      case IN_P1STT:
        genFileName_LCSO(filename, sizeof(filename), &hint, indexStr);
        break;

      case OUT_YUV: {
        if (this->isDisplay()) {
          genFileName_YUV(filename, sizeof(filename), &hint, YUV_PORT_WDMAO,
                          indexStr);
        } else if (this->isRecord()) {
          genFileName_YUV(filename, sizeof(filename), &hint, YUV_PORT_WROTO,
                          indexStr);
        } else {
          genFileName_YUV(filename, sizeof(filename), &hint, YUV_PORT_UNDEFINED,
                          indexStr);
        }
      } break;
      default:
        break;
    }

    if (filename[0]) {
      MY_S_LOGD(mP2Pack.mLog, "dump to: %s", filename);
      buffer->saveToFile(filename);
    }
  }
}

MINT32 P2Img::getMWFrameNo() const {
  return mP2Pack.getFrameData().mMWFrameNo;
}

const P2SensorData& P2Img::getSensorData() const {
  return mP2Pack.getSensorData();
}

const P2FrameData& P2Img::getFrameData() const {
  return mP2Pack.getFrameData();
}

const std::shared_ptr<P2DebugData>& P2Img::getP2Debug() const {
  return mP2Debug;
}

MBOOL P2ImgPlugin::onPlugin(const std::shared_ptr<P2Img>& img) {
  return onPlugin(img.get());
}

MBOOL isValid(const P2Meta* meta) {
  return (meta != NULL) && meta->isValid();
}

MBOOL isValid(const P2Img* img) {
  return (img != NULL) && img->isValid();
}

MBOOL isValid(const std::shared_ptr<P2Meta>& meta) {
  return (meta != NULL) && meta->isValid();
}

MBOOL isValid(const std::shared_ptr<P2Img>& img) {
  return (img != NULL) && img->isValid();
}

MBOOL isValidID(ID_IMG id) {
  return id != NO_IMG && id < ID_IMG_MAX;
}

IMetadata* toIMetadataPtr(const std::shared_ptr<P2Meta>& meta) {
  return meta != NULL ? meta->getIMetadataPtr() : NULL;
}

}  // namespace P2
