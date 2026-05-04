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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_BOKEHNODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_BOKEHNODE_H_

#define LOG_TAG "BokehNode"

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "ImgStreamBase.h"
#include "MtkHeader.h"
#include "P2Group.h"
#include "ColorizedDepthUtil.h"
#include "StreamingFeatureNode.h"

#include "mtkcam-interfaces/def/BuiltinTypes.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

enum BokehBufferID {
  BID_BOKEH_IN_CLEAN_YUV = 0,
  BID_BOKEH_IN_DMBG,
  BID_BOKEH_OUT_BOKEH_YUV,
  BID_BOKEH_OUT_PREVIEW,
  BID_BOKEH_OUT_RECORD,
  // end with invalid
  BID_INVALID
};

struct BokehDumpData {
  BokehBufferID mBufferID;
  TuningUtils::eModule mModule;
  TuningUtils::eSensorId mSensorId;
  int mStage = -1;
  bool mDumpIn = false;
};

class BokehSWUtil {
 public:
  BokehSWUtil();
  virtual ~BokehSWUtil();

  // add input buffer
  void addInput(NSImgStream::FrameParams& frame,
                const NSImgStream::IMG_PORT portIdx,
                mcam::IImageBuffer* const buffer);
  // add output buffer
  void addOutput(NSImgStream::FrameParams& frame,
                 const NSImgStream::IMG_PORT portIdx,
                 mcam::IImageBuffer* const buffer,
                 const MSize inSize);
  // add output buffer with crop info and rotation angle
  void addOutput(NSImgStream::FrameParams& frame,
                 const NSImgStream::IMG_PORT portIdx,
                 mcam::IImageBuffer* const buffer,
                 const MRectF rectF,
                 const uint32_t transform = 0);
  // add extra parameter
  void addExtraParam(NSImgStream::FrameParams& frame,
                     const NSImgStream::IMG_EXTRA_PARAM_ID id,
                     const ExtraParamStruct param);
  // add simple resize info
  void addSRZInfo(NSImgStream::FrameParams& frame,
                  const NSImgStream::IMG_SRZ_ID id,
                  const MSize inputSize, const MSize outputSize);
  // add pqinfo bypass crop
  void addPQInfo(NSImgStream::FrameParams& frame,
                 const bool useWdmao,
                 const bool useWroto);
};

class BokehEnqueData : public WatchDogData {
 public:
  RequestPtr mRequest;
  // general
  BasicImg mInYuvImg;
  ImgBuffer mDMBG;
  ImgBuffer mTuningImg;
  ImgBuffer mBokYuvIMG3O;
  ImgBuffer mBokYuvIMG4O;
  mcam::IImageBuffer* mDisplayImg = nullptr;
  mcam::IImageBuffer* mRecordImg = nullptr;
  // debug
  ImgBuffer mShowDepthTuningImg;
  ImgBuffer mDebugImg;
  ImgBuffer mRzDebugImg;
  // vss
  ImgBuffer mVssTuningImg;
  std::vector<mcam::IImageBuffer*> mVssImgs;
  // plugin or non-inline EIS
  BasicImg mOutNextFullImg;
  // matching between bufferID and buffer pointer
  std::unordered_map<BokehBufferID, mcam::IImageBuffer*> mMap;
};

class BokehNode : virtual public StreamingFeatureNode,
                  public ImgStreamBase<BokehEnqueData>,
                  public ColorizedDepthUtil,
                  public G_NodeBase {
 public:
  explicit BokehNode(const char* name, GID gid);
  virtual ~BokehNode();

  MVOID setOutputBufferPool(const std::shared_ptr<IBufferPool>& pool,
                            MUINT32 allocate = 0);

 public:
  virtual MBOOL onData(DataID id, const DepthImgData& data);
  virtual MBOOL onData(DataID id, const BasicImgData& data);
  virtual IODemand queryIODemand(const IOReqInfo& reqInfo,
                                 const IODemandHint& hint);
  virtual MBOOL queryHasHWAbility() const;

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onNodeStart();
  virtual MBOOL onNodeStop();
  virtual void processEnque(uint32_t index);
  void _processEnque(uint32_t index);

 protected:
  virtual MVOID onImgStreamBaseCB(
                const std::shared_ptr<const NSImgStream::ImgParams>& params,
                const BokehEnqueData& request);

 private:
  MVOID initImgStream();
  MVOID uninitImgStream();

  MVOID prepareBufferPool();

  bool processBokeh(const DepthImgData& depthData);
  MBOOL setBokehFrameParam(NSImgStream::ImgParams& rImgParam,
                           BokehEnqueData& data);

  MBOOL prepareBokehInput(NSImgStream::FrameParams& frame,
                          BokehEnqueData& bokeh_data);
  MBOOL prepareBokehOutputs(NSImgStream::FrameParams& frame,
                            BokehEnqueData& bokeh_data,
                            IOReq& ioReq);
  MBOOL prepareBokehGeneral(NSImgStream::ImgParams& rImgParam,
                            BokehEnqueData& data,
                            IOReq& ioReq);
  MBOOL prepareBokehVSS(NSImgStream::ImgParams& rImgParam,
                        BokehEnqueData& data,
                        IOReq& ioReq);
  MBOOL prepareBokehDebugInk(NSImgStream::ImgParams& rImgParam,
                             BokehEnqueData& data);

  MBOOL prepareNextFullOut(PPIO& output,
                           const RequestPtr& request,
                           IOReq& ioReq,
                           BokehEnqueData& bokeh_data);
  MVOID handleResultData(const RequestPtr& request,
                         const BokehEnqueData& bokeh_data);
  void enqueFeatureStream(std::shared_ptr<ImgParams>& params,
                          BokehEnqueData& bokeh_data);

  DataQueue<DepthImgData> mDepthDatas;
  DataQueue<BasicImgData> mCleanYuvDatas;

  std::shared_ptr<NSImgStream::IImgStream> mImgStream;

 private:
  MVOID outputDepthMap(mcam::IImageBuffer* depthMap,
                       mcam::IImageBuffer* displayResult);

  MVOID shiftDepthMapValue(mcam::IImageBuffer* depthMap, MUINT8 shiftValue);

  MVOID setDebugProperty();
  MVOID constructNddList();
  void readBackImage(const char* pUsername,
                     const uint32_t reqNo,
                     const TuningUtils::eModule module,
                     const int32_t stage,
                     const int32_t layer,
                     const int32_t action,
                     const uint32_t sensorID,
                     mcam::IImageBuffer* const pBuffer);
  MVOID handleDump(const BokehEnqueData& data,
                   const NSImgStream::ImgParams& rParams);
  MBOOL checkDumpIndex(const MUINT32 reqNo);
  MVOID queryNddInfo(TuningUtils::NddData& data,
                     const IMetadata* const pInHalMeta);
  MVOID dumpNDD(TuningUtils::eModule module,
                TuningUtils::eSensorId sensorId,
                int stage,
                mcam::IImageBuffer* const pImgBuf,
                const IMetadata* const pInHalMeta);
  MVOID dumpFormatData(const MUINT32& reqID,
                       mcam::IImageBuffer* const pImgBuf,
                       const char* format);

  MBOOL isStereoRecord() const;
  uint32_t getTuningStage(const bool isPurePQDIP = false) const;
  uint32_t getTuningAction() const;

  MVOID debugImgParams(const NSImgStream::ImgParams& rInputImgParam);

  MVOID showDepthMap(const BokehEnqueData& req,
                     const NSImgStream::ImgParams& rParams);

  MBOOL createBufferPool(std::shared_ptr<ImageBufferPool>& pPool,
                         MUINT32 width,
                         MUINT32 height,
                         NSCam::EImageFormat format,
                         MUINT32 bufCount,
                         const char* caller,
                         MUINT32 bufUsage = ImageBufferPool::USAGE_HW,
                         MBOOL continuesBuffer = MTRUE);

  // this function must be called after output port is configured
  ImgBuffer queryTuningInfo(NSImgStream::FrameParams& framePa,
                            const RequestPtr& request,
                            const bool isPurePQDIP);

 private:
  NSCam::MSize mDMBGSize = NSCam::MSize(0, 0);

  int mbPipeLogEnable = 0;
  int mbShowDepthMap = 0;

  // dump
  int mbNddDump = 0;
  int mbLocalDump = 0;
  int mbNeedODT = 0;
  int mbDumpIMG3O = 0;
  int mbDumpIMG4O = 0;
  int miDumpBufSize = 0;
  int miDumpStartIdx = 0;
  TuningUtils::eCategory mNddType = TuningUtils::eCategory::kSTREAMING;
  std::vector<BokehDumpData> mDumpList;

  int mbDebugColor = 0;

  StereoHAL::ENUM_STEREO_SCENARIO mScenario =
    StereoHAL::eSTEREO_SCENARIO_PREVIEW;
  uint32_t mReqFPS = 30;
  MSize mStreamingSize = NSCam::MSize(0, 0);
  MSize mVideoSize = NSCam::MSize(0, 0);

  std::shared_ptr<mtk::ispcf::IHalISPAdapter> mISPHal;
  std::shared_ptr<BokehSWUtil> mBokehSWUtil;

  NSCam::TuningUtils::FILE_DUMP_NAMING_HINT mDumpHint;

  std::shared_ptr<ImageBufferPool> mTuningPool = nullptr;
  std::shared_ptr<ImageBufferPool> mDepthMapImgPool = nullptr;
  // For VSS and debug dump
  std::shared_ptr<ImageBufferPool> mBokehYuvImgPool = nullptr;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_BOKEHNODE_H_
