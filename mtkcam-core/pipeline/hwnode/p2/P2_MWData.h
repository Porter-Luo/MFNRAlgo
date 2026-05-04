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

#ifndef PIPELINE_HWNODE_P2_P2_MWDATA_H_
#define PIPELINE_HWNODE_P2_P2_MWDATA_H_

#include <list>
#include <map>
#include <memory>
#include <set>
#include <unordered_map>
#include <vector>

#include "mtkcam-core/feature/utils/p2/P2Data.h"
#include "P2_MWFrame.h"
#include "P2_Param.h"
#include "mtkcam-interfaces/pipeline/hwnode/P2CaptureNode.h"
#include "mtkcam-interfaces/pipeline/hwnode/P2StreamingNode.h"

namespace P2 {

class MWInfo {
 public:
  MWInfo(const NSCam::v3::pipeline::P2StreamingNode::ConfigParams& param,
         const std::shared_ptr<P2InIDMap>& idMap);
  MWInfo(const NSCam::v3::pipeline::P2CaptureNode::ConfigParams& param,
         const std::shared_ptr<P2InIDMap>& idMap);
  virtual ~MWInfo();
  MBOOL isValid(const ILog& log) const;
  std::shared_ptr<IMetaStreamInfo> findMetaInfo(ID_META id) const;
  ID_META toMetaID(StreamId_T sID) const;
  ID_STREAM toStreamID(StreamId_T sID, IO_DIR dir) const;
  std::list<ID_IMG> toImgIDs(StreamId_T sID, IO_DIR dir) const;
  ID_IMG toMirrorImgID(StreamId_T sID, IO_DIR dir) const;
  /* Reprocessing or output img/meta , the related sensor ID maybe undefined*/
  MUINT32 toSensorID(StreamId_T sID, IO_DIR dir,
                     const std::shared_ptr<P2InIDMap>& idMap) const;
  IMG_TYPE getImgType(StreamId_T sID) const;
  ID_IMG getSrcImgID(StreamId_T sID) const;
  MBOOL isCaptureIn(StreamId_T sID) const;
  MBOOL isCpuTouch(StreamId_T sID) const;
  MUINT32 getBurstNum() const;
  MUINT32 getCustomOption() const;
  MVOID queryNDDData(NSCam::TuningUtils::NddData &nddData, IMetadata* pMeta,
                     NSCam::TuningUtils::eCategory category) const;
  std::vector<P2AppStreamInfo> getAppStreamInfo() const;
  P2AppStreamInfo findAppStreamInfo(StreamId_T sID) const;
  std::unordered_map<MUINT32, GroupInID> getGroupInIDs() const;
  MBOOL supportPQ() const;
  MBOOL supportClearZoom() const;
  MBOOL supportDRE() const;
  MBOOL supportHFG() const;
  MVOID print(const ILog& log) const;
  MBOOL isCapture() const;
  StreamId_T getRecStreamId() const;
  MBOOL isDynamicStream() const;
  MBOOL useEarlyHalIn() const;
  MBOOL useAppCBImg() const;
  MBOOL enablePerFrameDrop() const;
  MVOID setDropAppRec(MBOOL enable);

 public:
  std::set<StreamId_T> dropIDStreams;  // simulate drop use
  std::set<ID_META> dropMetaIDs;  // simulate drop use

 private:
  class ID_STREAM_PAIR {
   public:
    MVOID set(IO_DIR dir, ID_STREAM sID);
    ID_STREAM get(IO_DIR dir) const;

   private:
    static MBOOL isValidDir(IO_DIR dir);
    ID_STREAM mIn = ID_STREAM_INVALID;
    ID_STREAM mOut = ID_STREAM_INVALID;
  };
  std::unordered_map<ID_META, std::vector<std::shared_ptr<IMetaStreamInfo>>>
      mMetaInfoMap;
  std::unordered_map<ID_STREAM, std::vector<std::shared_ptr<IImageStreamInfo>>>
      mImgStreamInfoMap;
  std::unordered_map<StreamId_T, ID_META> mMetaIDMap;
  std::unordered_map<StreamId_T, ID_STREAM_PAIR> mImgStreamIDMap;
  std::unordered_map<StreamId_T, P2AppStreamInfo> mAppStreamInfoMap;
  std::unordered_map<StreamId_T, ID_IMG /*Mirror*/> mOutSrcMirrorMap;
  std::unordered_map<MUINT32, GroupInID> mGroupInIDs;
  std::set<StreamId_T> mCpuTouchStreams;
  MUINT32 mBurstNum = 0;
  MUINT32 mCustomOption = 0;
  MUINT32 mDefaultSensorID = INVALID_SENSOR_ID;
  MBOOL mIsCapture = MFALSE;
  MBOOL mUseEarlyHal = MFALSE;
  MBOOL mHasResizedIn = MFALSE;
  StreamId_T mDispStreamId = -1;
  StreamId_T mRecStreamId = -1;
  NSCam::TuningUtils::INdd* mNDD = NULL;
  MBOOL mDynamicStream = MFALSE;
  MUINT32 mForceAppCBImg = -1;
  MUINT32 mDropInId = -1;
  MBOOL mDropAppRec = MFALSE;
  MBOOL mForcePerFrameDrop = MFALSE;

 private:
  MVOID initMetaInfo(ID_META id,
                     const std::shared_ptr<IMetaStreamInfo>& info,
                     MUINT32 sensorID);
  MVOID initMetaInfo(ID_META id,
                     const std::vector<std::shared_ptr<IMetaStreamInfo>>& infos,
                     MUINT32 sensorID);
  MVOID initImgStreamInfo(ID_STREAM id,
                          const std::shared_ptr<IImageStreamInfo>& info,
                          MUINT32 sensorID,
                          MBOOL forceCpuTouch = MFALSE);
  MVOID initImgStreamInfo(
      ID_STREAM id,
      const std::vector<std::shared_ptr<IImageStreamInfo>>& infos,
      MUINT32 sensorID);
  MVOID initResizedImgStreamInfo(
      const P2InIDMap::imgStreamFp toSIDFn,
      const std::map<MUINT32, std::shared_ptr<IImageStreamInfo>>& infos,
      MUINT32 sensorID);
  MVOID initOutSrcMapping(const NSCam::v3::P2Common::UsageHint& usage);
  std::vector<std::shared_ptr<IMetaStreamInfo>> findStreamInfo(
      ID_META id) const;
  std::vector<std::shared_ptr<IImageStreamInfo>> findStreamInfo(
      ID_STREAM id) const;
  MBOOL hasMeta(ID_META id) const;
  MBOOL hasImgStream(ID_STREAM id) const;
};

class MWMeta : virtual public P2Meta {
 public:
  MWMeta(const ILog& log,
         const std::shared_ptr<P2DebugData>& p2Dbg,
         const P2Pack& p2Pack,
         const std::shared_ptr<MWFrame>& frame,
         const StreamId_T& streamID,
         IO_DIR dir,
         const META_INFO& info, MBOOL forceNull);
  virtual ~MWMeta();
  virtual StreamId_T getStreamID() const;
  virtual MBOOL isValid() const;
  virtual IO_DIR getDir() const;
  virtual MVOID updateResult(MBOOL result);
  virtual IMetadata* getIMetadataPtr() const;
  virtual std::shared_ptr<IMetadata> getSharedMeta();
  virtual IMetadata::IEntry getEntry(MUINT32 tag) const;
  virtual MBOOL setEntry(MUINT32 tag, const IMetadata::IEntry& entry);
  virtual MVOID detach();

 private:
  std::shared_ptr<MWFrame> mMWFrame;
  std::shared_ptr<MWFrame::ReleaseToken> mReleaseToken;
  StreamId_T mStreamID;
  IO_DIR mDir;
  IO_STATUS mStatus;
  std::shared_ptr<IMetaStreamBuffer> mStreamBuffer;
  IMetadata* mMetadata;
  IMetadata* mLockedMetadata;
  IMetadata* mMetadataCopy;
  std::shared_ptr<IMetadata> mSharedCopyMeta;
};

class MWCBMeta : virtual public P2Meta {
 public:
  MWCBMeta(const ILog& log,
         const std::shared_ptr<P2DebugData>& p2Dbg,
         const P2Pack& p2Pack,
         const std::shared_ptr<MWFrame>& frame,
         const StreamId_T& streamID,
         IO_DIR dir,
         const META_INFO& info, MBOOL forceNull);
  virtual ~MWCBMeta();
  virtual StreamId_T getStreamID() const;
  virtual MBOOL isValid() const;
  virtual IO_DIR getDir() const;
  virtual MVOID updateResult(MBOOL result);
  virtual IMetadata* getIMetadataPtr() const;
  virtual std::shared_ptr<IMetadata> getSharedMeta();
  virtual IMetadata::IEntry getEntry(MUINT32 tag) const;
  virtual MBOOL setEntry(MUINT32 tag, const IMetadata::IEntry& entry);
  virtual MVOID detach();
  virtual std::shared_ptr<P2CBMetaHandler> getCBMetaHandler() const;

 private:
  std::shared_ptr<MWFrame> mMWFrame;
  std::shared_ptr<MWFrame::ReleaseToken> mReleaseToken;
  StreamId_T mStreamID;
  IO_DIR mDir;
  IO_STATUS mStatus;
  std::shared_ptr<IMetaStreamBuffer> mStreamBuffer;
  std::shared_ptr<P2CBMetaHandler> mCBMetaHolder = nullptr;
  IMetadata* mLockedMetadata;
  std::shared_ptr<IMetadata> mSharedCopyMeta;
};

class MWStream {
 public:
  enum AcquirePolicy {   // get streambuffer & heap time
    IMMEDIATE,
    HEAP_LATER,
    ALL_LATER
  };
  MWStream(const ILog& log,
           const std::shared_ptr<MWFrame>& frame,
           const StreamId_T& streamID,
           IO_DIR dir,
           const std::list<ID_IMG>& imgIDs,
           AcquirePolicy acquirePolicy,
           MBOOL forceNull);
  virtual ~MWStream();
  MVOID realConstruct(const std::list<ID_IMG>& imgIDs,
                      AcquirePolicy acquirePolicy, MBOOL forceNull);
  std::vector<std::shared_ptr<mcam::IImageBuffer>>
  acquireBuffers(ID_IMG id, ID_IMG mirrorID, MBOOL needSWRW);
  StreamId_T getStreamID() const;
  IO_DIR getDir() const;
  MVOID updateResult(MBOOL result);
  MUINT32 getTransform() const;
  MUINT32 getUsage() const;
  MINT32 getPhysicalID() const;
  MBOOL isStatusValid() const;
  std::shared_ptr<IImageStreamInfo> getStreamInfo() const;
  std::shared_ptr<MWFrame::ReleaseToken> getReleaseToken() const;

  MVOID detach();
  VoidFunc getHeapSettingCB() const;
  std::shared_ptr<IImageStreamBuffer> getStreamBuffer() const;
  inline MBOOL isCBValid() const { return (mHeapSetting) ? MTRUE : MFALSE; }

 private:
  ILog mLog;
  std::shared_ptr<MWFrame> mMWFrame;
  std::shared_ptr<MWFrame::ReleaseToken> mReleaseToken;
  StreamId_T mStreamID;
  IO_DIR mDir;
  IO_STATUS mStatus;
  std::shared_ptr<IImageStreamBuffer> mStreamBuffer;
  std::shared_ptr<mcam::IImageBufferHeap> mHeap;
  MBOOL mIsComposedType = MFALSE;
  MUINT32 mTransform = 0;
  MUINT32 mUsage = 0;
  MINT32 mPhysicalID = -1;
  VoidFunc mHeapSetting;
};

class MWImg : virtual public P2Img {
 public:
  MWImg(const ILog& log,
        const std::shared_ptr<P2DebugData>& p2Dbg,
        const P2Pack& p2Pack,
        const std::shared_ptr<MWStream>& stream,
        const std::vector<std::shared_ptr<mcam::IImageBuffer>>& buffers,
        IMG_TYPE type,
        ID_IMG src,
        const IMG_INFO& info,
        MUINT32 debugIndex,
        const P2AppStreamInfo& appStreamInfo);
  virtual ~MWImg();
  virtual MBOOL isValid() const;
  virtual IO_DIR getDir() const;
  MVOID registerPlugin(const std::list<std::shared_ptr<P2ImgPlugin>>& plugin);
  virtual MVOID updateResult(MBOOL result);
  virtual MVOID updateVRTimestamp(MUINT32 count);
  virtual mcam::IImageBuffer* getIImageBufferPtr() const;
  virtual std::vector<mcam::IImageBuffer*> getIImageBufferPtrs() const;
  virtual MUINT32 getIImageBufferPtrsCount() const;
  virtual MUINT32 getTransform() const;
  virtual MUINT32 getUsage() const;
  virtual MBOOL isCapture() const;
  virtual MVOID detach();
  virtual IMG_TYPE getImgType() const;
  virtual ID_IMG getSrcMirrorID() const;
  virtual P2AppStreamInfo getAppStreamInfo() const;

 private:
  MVOID processPlugin() const;

 private:
  std::shared_ptr<MWStream> mMWStream;
  std::vector<std::shared_ptr<mcam::IImageBuffer>> mImageBuffers;
  std::vector<mcam::IImageBuffer*> mImageBufferPtrs;
  std::shared_ptr<mcam::IImageBuffer> mFirstImageBuffer = NULL;
  std::list<std::shared_ptr<P2ImgPlugin>> mPlugin;
  MUINT32 mTransform = 0;
  MUINT32 mUsage = 0;
  IO_DIR mDir = IO_DIR_UNKNOWN;
  ID_IMG mSrcID = NO_IMG;
  P2AppStreamInfo mAppStreamInfo;
};

class MWCBImg : virtual public P2Img {
 public:
  MWCBImg(const ILog& log,
        const std::shared_ptr<P2DebugData>& p2Dbg,
        const P2Pack& p2Pack,
        const std::shared_ptr<MWStream>& stream,
        ID_IMG src,
        const IMG_INFO& info,
        MUINT32 debugIndex,
        const P2AppStreamInfo& appStreamInfo,
        MBOOL needSWRW);
  virtual ~MWCBImg();
  virtual MBOOL isValid() const;
  virtual IO_DIR getDir() const;
  MVOID registerPlugin(const std::list<std::shared_ptr<P2ImgPlugin>>& plugin);
  virtual MVOID updateResult(MBOOL result);
  virtual MVOID updateVRTimestamp(MUINT32 count);
  virtual mcam::IImageBuffer* getIImageBufferPtr() const;
  virtual std::vector<mcam::IImageBuffer*> getIImageBufferPtrs() const;
  virtual MUINT32 getIImageBufferPtrsCount() const;
  virtual MUINT32 getTransform() const;
  virtual MUINT32 getUsage() const;
  virtual MBOOL isCapture() const;
  virtual MVOID detach();
  virtual ID_IMG getSrcMirrorID() const;
  virtual P2AppStreamInfo getAppStreamInfo() const;
  virtual NSCam::EImageFormat getImgFormat() const;
  virtual MSize getImgSize() const;
  MVOID setImgSize(const MSize& size) override;
  virtual std::shared_ptr<P2CBHandler> getCBHandler() const;

 private:
  MVOID processPlugin() const;
  MVOID prepareCBHolder();

 private:
  std::shared_ptr<MWStream> mMWStream;
  std::vector<std::shared_ptr<mcam::IImageBuffer>> mImageBuffers;
  std::shared_ptr<P2CBHandler> mCBHolder = nullptr;
  std::shared_ptr<mcam::IImageBuffer> mFirstImageBuffer = NULL;
  std::list<std::shared_ptr<P2ImgPlugin>> mPlugin;
  MUINT32 mTransform = 0;
  MUINT32 mUsage = 0;
  IO_DIR mDir = IO_DIR_UNKNOWN;
  ID_IMG mSrcID = NO_IMG;
  P2AppStreamInfo mAppStreamInfo;
};

class MWAppCBImg : virtual public P2Img {
 public:
  MWAppCBImg(const ILog& log,
        const std::shared_ptr<P2DebugData>& p2Dbg,
        const P2Pack& p2Pack,
        const std::shared_ptr<MWStream>& stream,
        const StreamId_T& streamID,
        IO_DIR dir,
        const std::list<ID_IMG>& imgIDs,
        MBOOL forceNull,
        IMG_TYPE type,
        ID_IMG src,
        const IMG_INFO& info,
        MUINT32 debugIndex,
        const P2AppStreamInfo& appStreamInfo,
        MBOOL needSWRW);
  virtual ~MWAppCBImg();
  virtual MBOOL isValid() const;
  virtual IO_DIR getDir() const;
  MVOID registerPlugin(const std::list<std::shared_ptr<P2ImgPlugin>>& plugin);
  virtual MVOID updateResult(MBOOL result);
  virtual MVOID updateVRTimestamp(MUINT32 count);
  virtual mcam::IImageBuffer* getIImageBufferPtr() const;
  virtual std::vector<mcam::IImageBuffer*> getIImageBufferPtrs() const;
  virtual MUINT32 getIImageBufferPtrsCount() const;
  virtual MUINT32 getTransform() const;
  virtual MUINT32 getUsage() const;
  virtual MBOOL isCapture() const;
  virtual MVOID detach();
  virtual IMG_TYPE getImgType() const;
  virtual ID_IMG getSrcMirrorID() const;
  virtual P2AppStreamInfo getAppStreamInfo() const;
  virtual NSCam::EImageFormat getImgFormat() const;
  virtual MSize getImgSize() const;
  MVOID setImgSize(const MSize& size) override;
  virtual std::shared_ptr<P2AppCBHandler> getAppCBHandler() const;

 private:
  MVOID processPlugin() const;
  MVOID prepareAppCBHolder(const NSCam::ImageBufferInfo& bufInfo);

 private:
  std::shared_ptr<MWStream> mMWStream;
  std::vector<std::shared_ptr<mcam::IImageBuffer>> mImageBuffers;
  std::shared_ptr<P2AppCBHandler> mAppCBHolder = nullptr;
  std::shared_ptr<mcam::IImageBuffer> mFirstImageBuffer = NULL;
  std::list<std::shared_ptr<P2ImgPlugin>> mPlugin;
  MUINT32 mTransform = 0;
  MUINT32 mUsage = 0;
  IO_DIR mDir = IO_DIR_UNKNOWN;
  ID_IMG mSrcID = NO_IMG;
  P2AppStreamInfo mAppStreamInfo;
};

std::list<std::shared_ptr<P2Img>> createP2Imgs(
      const ILog& log,
      const std::shared_ptr<P2DebugData>& p2Dbg,
      const P2Pack& p2Pack,
      const std::shared_ptr<MWInfo>& mwInfo,
      const std::shared_ptr<MWFrame>& frame,
      const std::shared_ptr<P2InIDMap>& idMap,
      const StreamId_T& streamID,
      IO_DIR dir,
      MUINT32 debugIndex,
      MBOOL needSWRW);
}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_MWDATA_H_
