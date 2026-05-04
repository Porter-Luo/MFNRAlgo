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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATURENODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATURENODE_H_

#include <condition_variable>
#include <mutex>
#include <memory>
#include <string>
#include <vector>

#include "featurePipe/core/include/CamCtmNode.h"
#include "featurePipe/core/include/DebugUtil.h"
#include "featurePipe/core/include/IOUtil.h"
#include "featurePipe/core/include/SeqUtil.h"
#include "MtkHeader.h"
#include "StreamingFeatureData.h"
#include "StreamingFeaturePipeUsage.h"
#include "StreamingFeature_Common.h"
#include "SFPDataID.h"
#include "NextIO_ReqInfo.h"

#define DISPATCH_KEY_P2 "Camera_Driver_P2"
#define DISPATCH_KEY_WPE "Camera_Driver_WPE"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

struct DumpFilter {
  MUINT32 index = 0;
  const char* name = NULL;
  MBOOL defaultDump = MFALSE;
  DumpFilter(MUINT32 _index, const char* _name, MBOOL _defaultDump)
      : index(_index), name(_name), defaultDump(_defaultDump) {}
  DumpFilter() {}
};

class NodeSignal {
 public:
  enum Signal {
    SIGNAL_GPU_READY = 0x01 << 0,
  };

  enum Status {
    STATUS_IN_FLUSH = 0x01 << 0,
  };

  NodeSignal();
  virtual ~NodeSignal();
  MVOID setSignal(Signal signal);
  MVOID clearSignal(Signal signal);
  MBOOL getSignal(Signal signal);
  MVOID waitSignal(Signal signal);

  MVOID setStatus(Status status);
  MVOID clearStatus(Status status);
  MBOOL getStatus(Status status);
  MUINT32 getIdleTimeMS();
  MVOID notifyEnque();

 private:
  std::mutex mMutex;
  std::condition_variable mCondition;
  MUINT32 mSignal;
  MUINT32 mStatus;
  timespec mLastEnqueTime;
};

class StreamingFeatureDataHandler : virtual public CamNodeULogHandler {
 public:
  typedef StreamingFeatureDataID DataID;

 public:
  virtual ~StreamingFeatureDataHandler();
  virtual MBOOL onData(DataID, const RequestPtr&) { return MFALSE; }
  virtual MBOOL onData(DataID, const P2GResData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const EISInData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const ImgBufferData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const EisConfigData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const CBMsgData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const HelperData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const BasicImgData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const DepthImgData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const DualBasicImgData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const TPIData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const TPIAPPData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const VMDPReqData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const WarpData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const VecP2GResData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const WarpInCropData&) { return MFALSE; }
  virtual MBOOL onData(DataID, const SatToEisData&) { return MFALSE; }

  static const char* ID2Name(DataID id);

  template <typename T>
  static unsigned getSeq(const T& data) {
    return data.mRequest->mRequestNo;
  }
  static unsigned getSeq(const RequestPtr& data) { return data->mRequestNo; }

  static const bool supportSeq = true;
};

class StreamingFeatureNode : public StreamingFeatureDataHandler,
                             public CamCtmNode<StreamingFeatureDataHandler> {
 public:
  typedef CamGraph<StreamingFeatureNode> Graph_T;
  typedef StreamingFeatureDataHandler Handler_T;

 public:
  explicit StreamingFeatureNode(const char* name);
  virtual ~StreamingFeatureNode();
  MBOOL setName(const char* name);
  MVOID setSensorIndex(MUINT32 sensorIndex);
  MVOID setPipeUsage(const StreamingFeaturePipeUsage& usage);
  MVOID setNodeSignal(const std::shared_ptr<NodeSignal>& nodeSignal);

  virtual IODemand queryIODemand(const IOReqInfo& reqInfo,
                                 const IODemandHint& hint);
  virtual MBOOL queryHasHWAbility() const;
  virtual MVOID setSyncCtrlWait(const std::shared_ptr<ISyncCtrl>& syncCtrl);
  virtual MVOID setSyncCtrlSignal(const std::shared_ptr<ISyncCtrl>& syncCtrl);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit() { return MTRUE;}
  virtual MBOOL onThreadStart() { return MTRUE; }  // TODO(MTK) to be removed
  virtual MBOOL onThreadStop() { return MTRUE; }  // TODO(MTK) to be removed
  virtual MBOOL onThreadLoop() {return MTRUE;}  // TODO(MTK) to be removed
  virtual MBOOL onNodeStart() {return MTRUE;}
  virtual MBOOL onNodeStop() {return MTRUE;}
  virtual void processEnque(uint32_t index) {}  // TODO(MTK) to be pure virtual
  typedef const char* (*MaskFunc)(MUINT32);
  MVOID enableDumpMask(const std::vector<DumpFilter>& vFilter,
                       const char* postFix = NULL);
  MBOOL allowDump(MUINT8 maskIndex) const;

  static MBOOL dumpNddData(const TuningUtils::FILE_DUMP_NAMING_HINT& hint,
                           const BasicImg& img,
                           const TuningUtils::YUV_PORT& portIndex,
                           const char* pUserStr = NULL);
  static MBOOL dumpNddData(const TuningUtils::FILE_DUMP_NAMING_HINT& hint,
                           const ImgBuffer& img,
                           const TuningUtils::YUV_PORT& portIndex,
                           const char* pUserStr = NULL);
  static MBOOL dumpNddData(TuningUtils::FILE_DUMP_NAMING_HINT hint,
                           mcam::IImageBuffer* buffer,
                           const TuningUtils::YUV_PORT& portIndex,
                           const char* pUserStr = NULL);

  MVOID drawScanLine(mcam::IImageBuffer* buffer);

  template <typename... Args>
  static MBOOL dumpData(const RequestPtr& request,
                        const ImgBuffer& buffer,
                        const char* fmt,
                        Args... args) {
    return (buffer != NULL) &&
           dumpNamedData(request, buffer->getBufPtr(),
                         TO_PRINTF_ARGS_FN(fmt, args...));
  }
  template <typename... Args>
  static MBOOL dumpData(const RequestPtr& request,
                        const BasicImg& buffer,
                        const char* fmt,
                        Args... args) {
    return (buffer != NULL) &&
           dumpNamedData(request, buffer.mBuffer->getBufPtr(),
                         TO_PRINTF_ARGS_FN(fmt, args...));
  }
  template <typename... Args>
  static MBOOL dumpData(const RequestPtr& request,
                        mcam::IImageBuffer* buffer,
                        const char* fmt,
                        Args... args) {
    return (buffer != NULL) &&
           dumpNamedData(request, buffer, TO_PRINTF_ARGS_FN(fmt, args...));
  }

  static MBOOL dumpNamedData(const RequestPtr& request,
                             mcam::IImageBuffer* buffer,
                             const PRINTF_ARGS_FN& argsFn);
  static MUINT32 dumpData(const char* buffer,
                          MUINT32 size,
                          const char* filename);
  static MBOOL loadData(mcam::IImageBuffer* buffer, const char* filename);
  static MUINT32 loadData(char* buffer, size_t size, const char* filename);
  MVOID markNodeEnter(const RequestPtr& request) const;
  MVOID markNodeExit(const RequestPtr& request) const;
  Utils::ULog::ULogTimeBombHandle makeWatchDog(const RequestPtr& request,
                                               const char* dispatchKey) const;

  void prepareTccso(PPIO& ppio, NextIOList& list);
  void prepareTccso(PPIO& ppio, NextIO& io);
  void prepareTPIAPPImg(BasicImg& img, const PPIO& ppio);

 protected:
  MUINT32 mSensorIndex;
  MINT32 mNodeDebugLV;
  StreamingFeaturePipeUsage mPipeUsage;
  std::shared_ptr<NodeSignal> mNodeSignal;
  DebugScanLine* mDebugScanLine;
  MUINT32 mDebugDumpMask = 0;
  MBOOL mUsePerFrameSetting = MFALSE;
  std::string mHwAsyncTag;
};

class SFN_TYPE {
 public:
  enum SFN_VALUE {
    UNI,
    DIV,
    TWIN_P,
    TWIN_R,
    BAD,
  };
  SFN_TYPE() {}
  explicit SFN_TYPE(SFN_VALUE type) : mType(type) {}
  MBOOL isValid() const;
  MBOOL isUni() const;
  MBOOL isDiv() const;
  MBOOL isTwinP() const;
  MBOOL isTwinR() const;
  MBOOL isPreview() const;
  MBOOL isRecord() const;
  const char* Type2Name() const;
  const char* getDumpPostfix() const;

 private:
  SFN_VALUE mType = BAD;
};

const char* toName(const StreamingFeatureNode* node);
using SFPNode = StreamingFeatureNode;

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATURENODE_H_
