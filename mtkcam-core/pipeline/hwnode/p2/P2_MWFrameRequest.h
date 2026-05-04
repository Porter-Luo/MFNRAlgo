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

#ifndef PIPELINE_HWNODE_P2_P2_MWFRAMEREQUEST_H_
#define PIPELINE_HWNODE_P2_P2_MWFRAMEREQUEST_H_

#include <map>
#include <memory>
#include <set>
#include <vector>

#include "P2_MWData.h"
#include "P2_Param.h"
#include "P2_Request.h"

namespace P2 {

class MWFrameRequest : public P2FrameRequest {
 public:
  MWFrameRequest(const ILog& log,
                 const P2Pack& pack,
                 const std::shared_ptr<P2DataObj>& p2Data,
                 const std::shared_ptr<MWInfo>& mwInfo,
                 const std::shared_ptr<MWFrame>& frame,
                 const std::shared_ptr<P2InIDMap>& p2IdMap,
                 MBOOL debugEnable,
                 double fps = 0,
                 MUINT32 duration = 0);
  virtual ~MWFrameRequest();

  virtual MVOID beginBatchRelease();
  virtual MVOID endBatchRelease();
  virtual MVOID earlyDispatch();
  virtual MVOID notifyNextCapture(int requestCnt, MBOOL bSkipCheck);
  virtual MVOID metaResultAvailable(IMetadata* partialMeta);
  virtual std::vector<std::shared_ptr<P2Request>> extractP2Requests();

 private:
  typedef std::map<ID_IMG, std::shared_ptr<P2Img>> P2ImgMap;
  typedef std::map<StreamId_T, std::shared_ptr<P2Meta>> P2MetaMap;
  typedef std::map<StreamId_T, std::shared_ptr<P2Img>> P2ImgOutMap;
  typedef std::set<StreamId_T> StreamSet;
  typedef std::set<ID_IMG> ImgSet;

  MBOOL addP2Img(P2ImgMap& imgMap, const StreamId_T& sID, IO_DIR dir);
  P2ImgMap createP2ImgMap(const std::vector<IOMap>& imgSet);
  MBOOL addP2Meta(P2MetaMap& metaMap,
                  const StreamId_T& sID,
                  ID_META id,
                  IO_DIR dir,
                  const META_INFO& info);
  MBOOL addP2Meta(P2MetaMap& metaMap, const StreamId_T& sID, IO_DIR dir);
  MBOOL addP2Meta(P2MetaMap& metaMap, ID_META id, IO_DIR dir);
  MBOOL removeP2Meta(P2MetaMap& metaMap, ID_META id);
  P2MetaMap createP2MetaMap(const std::vector<IOMap>& metaSet);
  MVOID configInputBuffer(MUINT32 sensorID,
                          const std::shared_ptr<Cropper>& cropper);
  std::shared_ptr<P2Meta> findP2Meta(const P2MetaMap& metaMap,
                                     ID_META id) const;
  std::shared_ptr<P2Meta> findP2Meta(ID_META id) const;
  std::shared_ptr<P2Img> findP2InImg(const P2ImgMap& imgMap, ID_IMG id) const;
  std::shared_ptr<P2Img> findP2InImg(ID_IMG id) const;
  MVOID initP2FrameData();
  MVOID updateP2PackMaster(MUINT32 masterId);
  MVOID updateP2FrameData(MUINT32 masterId);
  MVOID updateP2SensorData();
  MVOID updateP2InIDMap();
  MBOOL fillP2Img(const std::shared_ptr<P2Request>& request,
                  const std::shared_ptr<P2Img>& img);
  MVOID fillP2Img(const std::shared_ptr<P2Request>& request,
                  const IOMap& imgInfoMap,
                  const P2ImgMap& p2ImgMap);
  MBOOL fillP2Meta(const std::shared_ptr<P2Request>& request,
                   const std::shared_ptr<P2Meta>& meta);
  MVOID fillP2Meta(const std::shared_ptr<P2Request>& request,
                   const IOMap& metaInfoMap,
                   const P2MetaMap& p2MetaMap);
  MVOID printIOMap(const IPipelineFrame::IOMaps& ioMap);
  std::vector<std::shared_ptr<P2Request>> createRequests(
      IPipelineFrame::IOMaps& ioMap);
  MVOID doRegisterPlugin();
  MUINT32 decideMasterID();

 private:
  std::shared_ptr<P2DataObj> mP2Data;
  std::shared_ptr<MWInfo> mMWInfo;
  std::shared_ptr<MWFrame> mMWFrame;
  ID_META mHalInID;
  MBOOL mExtracted;
  P2MetaMap mMetaMap;
  P2ImgMap mImgMap;
  P2ImgOutMap mImgOutMap;
  StreamSet mStreamSet;
  ImgSet mDropImgSet;
  MUINT32 mDropDirMask = 0;
  MUINT32 mImgStreamCount;
  double mFPS = 0;
  MUINT32 mDuration = 0;
  MBOOL mDebugEnable = MFALSE;
};

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_MWFRAMEREQUEST_H_
