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
 * MediaTek Inc. (C) 2017. All rights reserved.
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
#ifndef PIPELINE_HWNODE_P2_TEST_TESTP2_MOCKS_H_
#define PIPELINE_HWNODE_P2_TEST_TESTP2_MOCKS_H_

#include <atomic>
#include <algorithm>
#include <list>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "TestP2_Common.h"

namespace P2 {
//********************************************
// MWMetaMock
//********************************************
class MWMetaMock : virtual public P2Meta {
 public:
  MWMetaMock(const ILog& log,
             const P2Pack& p2Pack,
             const StreamId_T& streamID,
             IO_DIR dir,
             const META_INFO& info,
             std::string fileName);
  virtual ~MWMetaMock();
  virtual StreamId_T getStreamID() const;
  virtual MBOOL isValid() const;
  virtual IO_DIR getDir() const;
  virtual MVOID updateResult(MBOOL result);
  virtual IMetadata* getIMetadataPtr() const;
  virtual IMetadata::IEntry getEntry(MUINT32 tag) const;
  virtual MBOOL setEntry(MUINT32 tag, const IMetadata::IEntry& entry);

  // Not Implement
  virtual MVOID detach() {}

 private:
  StreamId_T mStreamID;
  IO_DIR mDir;
  IO_STATUS mStatus;
  IMetadata* mMetadata;
};

//********************************************
// MWImgMock
//********************************************
class MWImgMock : virtual public P2Img {
 public:
  struct Config {
    MSize size = MSize(0, 0);
    MUINT32 format = NSCam::eImgFmt_UNKNOWN;
    MUINT32 transform = 0;
    Config(const MSize& __size, const MUINT32& fmt, const MUINT32& trans)
        : size(__size), format(fmt), transform(trans) {}
  };

  MWImgMock(const ILog& log,
            const P2Pack& p2Pack,
            const StreamId_T& streamID,
            IO_DIR dir,
            const IMG_INFO& info,
            MUINT32 debugIndex,
            IMG_TYPE type,
            ID_IMG src,
            const MWImgMock::Config& config,
            const MUINT32 usage,
            const bool alignPixel);
  virtual ~MWImgMock();
  virtual MBOOL isValid() const;
  virtual IO_DIR getDir() const;
  MVOID registerPlugin(const std::list<std::shared_ptr<P2ImgPlugin>>& plugin);
  virtual MVOID updateResult(MBOOL result);
  virtual mcam::IImageBuffer* getIImageBufferPtr() const;
  virtual MUINT32 getTransform() const;
  virtual MUINT32 getUsage() const;
  virtual MBOOL isDisplay() const;
  virtual MBOOL isRecord() const;
  virtual MBOOL isCapture() const;
  virtual MBOOL isFD() const;

  // not implement
  virtual MVOID updateVRTimestamp(MUINT32 count) {}
  virtual std::vector<mcam::IImageBuffer*> getIImageBufferPtrs() const {
    return mImageBufferPtrs;
  }
  virtual MUINT32 getIImageBufferPtrsCount() const { return 0; }
  virtual MBOOL isPhysicalStream() const { return MFALSE; }
  virtual MVOID detach() {}
  virtual IMG_TYPE getImgType() const { return mType; }
  virtual ID_IMG getSrcMirrorID() const { return mSrcID; }

 private:
  MVOID processPlugin() const;

 private:
  StreamId_T mStreamID;
  IO_DIR mDir;
  IMG_TYPE mType = IMG_TYPE_EXTRA;
  IO_STATUS mStatus;
  MUINT32 mTransform;
  MUINT32 mUsage;
  std::list<std::shared_ptr<P2ImgPlugin>> mPlugin;
  ID_IMG mSrcID = NO_IMG;

  std::shared_ptr<NSCam::NSCamFeature::NSFeaturePipe::ImageBufferPool>
              mpImagePool;
  std::shared_ptr<NSCam::NSCamFeature::NSFeaturePipe::IIBuffer> mSmpBuf;
  std::vector<mcam::IImageBuffer*> mImageBufferPtrs;
};

//********************************************
// MWFrameRequestMock
//********************************************
class MWFrameRequestMock : public P2FrameRequest {
 public:
  MWFrameRequestMock(const ILog& log,
                     const P2Pack& pack,
                     const std::shared_ptr<P2DataObj>& p2Data,
                     const std::shared_ptr<P2InIDMap>& p2IdMap);
  virtual ~MWFrameRequestMock();
  virtual MVOID beginBatchRelease();
  virtual MVOID endBatchRelease();
  virtual MVOID earlyDispatch();
  virtual MVOID notifyNextCapture(int requestCnt, MBOOL bSkipCheck);
  virtual MVOID metaResultAvailable(IMetadata* partialMeta);
  virtual std::vector<std::shared_ptr<P2Request>> extractP2Requests();

 private:
  MVOID fillP2Img(std::shared_ptr<P2Request> request);
  MVOID fillP2Meta(std::shared_ptr<P2Request> request);
  MVOID fillDefaultP2Meta(std::shared_ptr<P2Request> request);
  VOID updateISO(const std::shared_ptr<P2Meta>& inApp,
                 const std::shared_ptr<P2Meta>& p1App,
                 const std::shared_ptr<P2Meta>& p1Hal,
                 P2SensorData& data);
  MVOID createP2MetaMap();
  MVOID createP2ImgMap();
  MVOID configInputBuffer(MUINT32 sensorID,
                          const std::shared_ptr<Cropper>& cropper,
                          const std::vector<MINT64>& timestamp);
  VOID updateP2Metadata(
    MUINT32 sensorID,
    const std::shared_ptr<Cropper>& cropper);
  MVOID updateP2PackMaster(MUINT32 masterId);
  MVOID updateP2FrameData(MUINT32 masterId);
  MVOID updateP2SensorData();

  MUINT32 mStreamCount = 0;
  std::shared_ptr<P2DataObj> mP2Data;
  std::map<ID_IMG, std::shared_ptr<P2Img>> mImgMap;
  std::vector<std::shared_ptr<P2Img>> mImgOutArray;
  std::unordered_map<ID_META, std::shared_ptr<P2Meta>> mMetaMap;
  std::string sAppMetaFilename = "AppMeta_1865.bin";
  std::string sP1AppMetaFilename = "P1AppMeta_2479.bin";
  std::string sHalMetaFilename = "HalMeta_130662.bin";
};

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_TEST_TESTP2_MOCKS_H_
