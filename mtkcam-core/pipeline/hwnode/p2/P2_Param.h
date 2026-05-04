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

#ifndef PIPELINE_HWNODE_P2_P2_PARAM_H_
#define PIPELINE_HWNODE_P2_P2_PARAM_H_

#include <list>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>
#include <functional>

#include "mtkcam-core/feature/utils/p2/P2HWNodeID.h"
#include "mtkcam-core/feature/utils/p2/P2CBHandler.h"
#include "P2_Common.h"
#include "P2_Header.h"
#include "P2_Info.h"

namespace P2 {

using NSCam::Feature::P2Util::P2CBHandler;
using NSCam::Feature::P2Util::P2CBMetaHandler;
using NSCam::Feature::P2Util::P2AppCBHandler;
using NSCam::Feature::P2Util::VoidFunc;

enum IO_DIR {
  IO_DIR_UNKNOWN = 0,
  IO_DIR_IN = (1 << 0),
  IO_DIR_OUT = (1 << 1),
};

enum IO_STATUS {
  IO_STATUS_INVALID,
  IO_STATUS_READY,
  IO_STATUS_OK,
  IO_STATUS_ERROR
};
enum IO_FLAG {
  IO_FLAG_DEFAULT = 0,
  IO_FLAG_INVALID = (1 << 0),
  IO_FLAG_COPY = (1 << 1),
  IO_FLAG_LATE_INIT = (1 << 2),
};

static inline const char* ImgType2Name(const IMG_TYPE type) {
  switch (type) {
    case IMG_TYPE_DISPLAY:    return "disp";
    case IMG_TYPE_RECORD:     return "rec";
    case IMG_TYPE_PHYSICAL:   return "physical";
    case IMG_TYPE_FD:         return "fd";
    case IMG_TYPE_FULL:       return "full";
    default:                  return "extra";
  }
}

struct META_INFO {
  ID_META id = NO_META;
  ID_META mirror = NO_META;
  IO_DIR dir = IO_DIR_UNKNOWN;
  std::string name;
  MUINT32 flag = IO_FLAG_DEFAULT;

  META_INFO();
  META_INFO(ID_META sID,
            ID_META sMirror,
            IO_DIR sDir,
            const std::string& sName,
            MUINT32 sFlag);
};

struct IMG_INFO {
  ID_IMG id = NO_IMG;
  ID_IMG mirror = NO_IMG;
  IO_DIR dir = IO_DIR_UNKNOWN;
  std::string name;
  MUINT32 flag = IO_FLAG_DEFAULT;
  ID_STREAM sID = NO_STREAM;

  IMG_INFO();
  IMG_INFO(ID_IMG sID,
           ID_IMG sMirror,
           IO_DIR sDir,
           const std::string& sName,
           MUINT32 sFlag,
           ID_STREAM sId);
};

class P2InIDMap {
 public:
  typedef ID_META (*metaFp)(ID_META);
  typedef ID_IMG (*imgFp)(ID_IMG);
  typedef ID_STREAM (*imgStreamFp)(ID_STREAM);

  static const std::vector<ID_IMG> InputRrzImgIDs;
  static const std::vector<metaFp> MetaFs;
  static const std::vector<imgFp> ImgFs;
  static const std::vector<imgStreamFp> ImgStreamFs;

 public:
  P2InIDMap(const MUINT32 mainSensorID,
            const std::vector<MUINT32>& subSensorIDList);
  virtual ~P2InIDMap() {}

  ID_META getMetaID(const MUINT32 sensorID, const ID_META inID) const;
  ID_IMG getImgID(const MUINT32 sensorID, const ID_IMG inID) const;
  ID_STREAM getImgStreamID(const MUINT32 sensorID, const ID_STREAM inID) const;
  metaFp getMetaMap(const MUINT32 sensorID) const;
  imgFp getImgMap(const MUINT32 sensorID) const;
  imgStreamFp getImgStreamMap(const MUINT32 sensorID) const;
  MUINT32 get1stSubSensor() const;
  MUINT32 getSensorID(const ID_META inID) const;
  MUINT32 getSensorID(const ID_IMG inID) const;
  MUINT32 getSensorID(const ID_STREAM inID) const;

 public:
  const MUINT32 mMainSensorID;

 private:
  struct MetaIDCluster {
    ID_META mStart = NO_META;
    ID_META mEnd = NO_META;
    MUINT32 mSensorID = INVALID_SENSOR_ID;
    MetaIDCluster() {}
    MetaIDCluster(ID_META start, ID_META end, MUINT32 sID)
      : mStart(start), mEnd(end), mSensorID(sID) {}
  };
  struct ImgIDCluster {
    ID_IMG mStart = NO_IMG;
    ID_IMG mEnd = NO_IMG;
    MUINT32 mSensorID = INVALID_SENSOR_ID;
    ImgIDCluster() {}
    ImgIDCluster(ID_IMG start, ID_IMG end, MUINT32 sID)
      : mStart(start), mEnd(end), mSensorID(sID) {}
  };
  struct StreamIDCluster {
    ID_STREAM mStart = NO_STREAM;
    ID_STREAM mEnd = NO_STREAM;
    MUINT32 mSensorID = INVALID_SENSOR_ID;
    StreamIDCluster() {}
    StreamIDCluster(ID_STREAM start, ID_STREAM end, MUINT32 sID)
      : mStart(start), mEnd(end), mSensorID(sID) {}
  };
  std::vector<MUINT32> mSubSensorIDList;
  std::unordered_map<MUINT32, metaFp> mSensor2MetaFp;
  std::unordered_map<MUINT32, imgFp> mSensor2ImgFp;
  std::unordered_map<MUINT32, imgStreamFp> mSensor2ImgStreamFp;
  std::list<MetaIDCluster> mMeta2Sensor;
  std::list<ImgIDCluster> mImg2Sensor;
  std::list<StreamIDCluster> mStream2Sensor;

 private:
  MVOID check() const;
};

class P2Meta {
 public:
  static const std::unordered_map<ID_META, META_INFO> InfoMap;
  static const META_INFO& getMetaInfo(ID_META id);
  static const char* getName(ID_META id);

 public:
  P2Meta(const ILog& log, const std::shared_ptr<P2DebugData>& p2Dbg,
         const P2Pack& p2Pack, ID_META id);
  virtual ~P2Meta() {}
  ID_META getID() const;

 public:
  virtual StreamId_T getStreamID() const = 0;
  virtual MBOOL isValid() const = 0;
  virtual IO_DIR getDir() const = 0;
  virtual MVOID updateResult(MBOOL result) = 0;
  virtual IMetadata* getIMetadataPtr() const = 0;
  virtual std::shared_ptr<IMetadata> getSharedMeta() = 0;
  virtual IMetadata::IEntry getEntry(MUINT32 tag) const = 0;
  virtual MBOOL setEntry(MUINT32 tag, const IMetadata::IEntry& entry) = 0;
  virtual MVOID detach() = 0;
  virtual std::shared_ptr<P2CBMetaHandler> getCBMetaHandler() const;

  template <typename T>
  MBOOL tryGet(MUINT32 tag, T& val);
  template <typename T>
  MBOOL trySet(MUINT32 tag, const T& val);
  template <typename T>
  MVOID getVector(MUINT32 tag, std::vector<T>& v);
  template <typename T>
  MVOID setVector(MUINT32 tag, std::vector<T>& v);

 protected:
  ILog mLog;
  std::shared_ptr<P2DebugData> mP2Debug;
  ID_META mMetaID;

 private:
  P2Pack mP2Pack;
};

class P2ImgPlugin;
class P2Img {
 public:
  static const std::unordered_map<ID_IMG, IMG_INFO> InfoMap;
  static const IMG_INFO& getImgInfo(ID_IMG id);
  static const char* getName(ID_IMG id);
  static const char* Fmt2Name(MINT fmt);

 public:
  P2Img(const ILog& log, const std::shared_ptr<P2DebugData>& p2Dbg,
        const P2Pack& p2Pack,
        ID_IMG id, MUINT32 debugIndex, IMG_TYPE type);
  virtual ~P2Img() {}
  ID_IMG getID() const;
  ID_IMG getMirrorID() const;
  const char* getHumanName() const;

 public:
  virtual MBOOL isValid() const = 0;
  virtual IO_DIR getDir() const = 0;
  virtual MVOID registerPlugin(
      const std::list<std::shared_ptr<P2ImgPlugin>>& plugin) = 0;
  virtual MVOID updateResult(MBOOL result) = 0;
  virtual MVOID updateVRTimestamp(MUINT32 count) = 0;
  virtual mcam::IImageBuffer* getIImageBufferPtr() const = 0;
  virtual std::vector<mcam::IImageBuffer*> getIImageBufferPtrs() const = 0;
  virtual MUINT32 getIImageBufferPtrsCount() const = 0;
  virtual MUINT32 getTransform() const = 0;
  virtual MUINT32 getUsage() const = 0;
  virtual MBOOL isCapture() const = 0;
  virtual MVOID detach() = 0;
  virtual IMG_TYPE getImgType() const;
  virtual ID_IMG getSrcMirrorID() const;
  virtual P2AppStreamInfo getAppStreamInfo() const = 0;
  virtual MVOID setImgInfo(const MSize& size,
                  const std::vector<MINT64>& timestamp);
  virtual NSCam::EImageFormat getImgFormat() const;
  virtual MSize getImgSize() const;
  virtual std::shared_ptr<P2CBHandler> getCBHandler() const;
  virtual std::shared_ptr<P2AppCBHandler> getAppCBHandler() const;
  virtual MVOID setImgSize(const MSize& size);
  MBOOL isDisplay() const;
  MBOOL isRecord() const;
  MBOOL isVss() const;
  MBOOL isThumbnail() const;
  MBOOL isPhysicalStream() const;
  MBOOL isFD() const;
  MVOID setTimestamp(const std::vector<MINT64>& timestamp);
  MSize getTransformSize() const;
  MVOID dumpBuffer() const;
  MVOID dumpNddBuffer() const;
  MINT32 getMWFrameNo() const;
  const P2SensorData& getSensorData() const;
  const P2FrameData& getFrameData() const;
  const std::shared_ptr<P2DebugData>& getP2Debug() const;

 private:
  MVOID dumpBuffer(mcam::IImageBuffer* buffer, unsigned index) const;
  MVOID dumpNddBuffer(mcam::IImageBuffer* buffer, unsigned index) const;

 protected:
  ILog mLog;
  IMG_TYPE mType;

 private:
  std::shared_ptr<P2DebugData> mP2Debug;
  P2Pack mP2Pack;
  ID_IMG mImgID;
  ID_IMG mImgMirrorID;
  MUINT32 mDebugIndex;
};

class P2ImgPlugin {
 public:
  P2ImgPlugin() {}
  virtual ~P2ImgPlugin() {}
  virtual MBOOL onPlugin(const std::shared_ptr<P2Img>& img);
  virtual MBOOL onPlugin(const P2Img* img) = 0;
};

MBOOL isValid(const P2Meta* holder);
MBOOL isValid(const P2Img* holder);
MBOOL isValid(const std::shared_ptr<P2Meta>& holder);
MBOOL isValid(const std::shared_ptr<P2Img>& holder);
MBOOL isValidID(ID_IMG id);

IMetadata* toIMetadataPtr(const std::shared_ptr<P2Meta>& meta);
std::list<ID_IMG> getImgsFromStream(ID_STREAM id);
IO_DIR getDirFromStream(ID_STREAM id);

template <typename T>
MBOOL P2Meta::tryGet(MUINT32 tag, T& val) {
  MBOOL ret = MFALSE;
  ret = ::P2::tryGet<T>(this->getIMetadataPtr(), tag, val);
  return ret;
}

template <typename T>
MVOID P2Meta::getVector(MUINT32 tag, std::vector<T>& v) {
  ::P2::getVector<T>(this->getIMetadataPtr(), tag, v);
}

template <typename T>
MVOID P2Meta::setVector(MUINT32 tag, std::vector<T>& v) {
  ::P2::setVector<T>(this->getIMetadataPtr(), tag, v);
}

template <typename T>
MBOOL P2Meta::trySet(MUINT32 tag, const T& val) {
  MBOOL ret = MFALSE;
  ret = ::P2::trySet<T>(this->getIMetadataPtr(), tag, val);
  return ret;
}

template <typename T>
MBOOL tryGet(const std::shared_ptr<P2Meta>& meta, MUINT32 tag, T& val) {
  MBOOL ret = MFALSE;
  if (meta != NULL) {
    ret = meta->tryGet<T>(tag, val);
  }
  return ret;
}

template <typename T>
T getMeta(const std::shared_ptr<P2Meta>& meta, MUINT32 tag, T val) {
  if (meta != NULL) {
    meta->tryGet<T>(tag, val);
  }
  return val;
}

template <typename T>
std::vector<T> getMetaVector(const std::shared_ptr<P2Meta>& meta, MUINT32 tag) {
  std::vector<T> vector;
  if (meta != NULL) {
    meta->getVector<T>(tag, vector);
  }
  return vector;
}

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_PARAM_H_
