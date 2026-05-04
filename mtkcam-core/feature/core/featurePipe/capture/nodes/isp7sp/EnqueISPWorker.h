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
#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7SP_ENQUEISPWORKER_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7SP_ENQUEISPWORKER_H_

#include <semaphore.h>
#include <map>
#include <memory>
#include <vector>
#include <list>
//
#include "tuning_mapping/cam_idx_struct_ext.h"
#include "mtkcam-core/feature/lpnr/isp7sp/ILpnr.h"
#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/utils/exif/DebugExifUtils.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileReadRule.h"
#include "mtkcam-interfaces/utils/hw/IFDContainer.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h"
#include "mtkcam-core/feature/AIColor/ICaptureAIColor.h"
//
#include "featurePipe/capture/nodes/isp7sp/P2ANode.h"
#include "featurePipe/capture/nodes/isp7sp/AiSegHelper.h"
#include "featurePipe/capture/nodes/isp7sp/swltm/SwLtmWrapper.h"
//
#include "MTKTsfs.h"

using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::FrameParams;
using NSCam::NSImgStream::PortInfo;
using NSCam::NSImgStream::CropInfo;
using NSCam::NSImgStream::ImgExtraParam;
using NSCam::NSImgStream::ExtraParamStruct;
//
using mtk::ispcf::IHalISPAdapter;
using NSIspTuning::EStage_T;
//
using NSCam::CaptureAIColor::ICaptureAIColor;
using NSCam::CaptureAIColor::ICaptureAIColorContainer;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {
class IEnqueISPWorker {
  friend P2ANode;

 public:
  struct P2Input {
    mcam::IImageBuffer* mpBuf = NULL;
    BufferID_T mBufId = NULL_BUFFER;
    MBOOL mPureRaw = MFALSE;
    MINT32 mRawCell = -1;
  };

  struct P2Output {
    mcam::IImageBuffer* mpBuf = NULL;
    BufferID_T mBufId = NULL_BUFFER;
    TypeID_T mTypeId = NULL_TYPE;
    MBOOL mHasCrop = MFALSE;
    MRect mCropRegion = MRect(0, 0);
    MUINT32 mTrans = 0;
    MUINT32 mScaleRatio = 0;
    MBOOL mEarlyRelease = MFALSE;
    MBOOL mSrcRelatedCrop = MFALSE;
    MBOOL mIsMainImage = MFALSE;
  };

  struct MDPOutput : P2Output {
    MDPOutput() : P2Output() {}

    mcam::IImageBuffer* mpSource = NULL;
    MRect mSourceCrop = MRect(0, 0);
    MUINT32 mSourceTrans = 0;
  };

  enum ScaleType {
    eScale_None,
    eScale_Down,
    eScale_Up,
  };

  struct P2EnqueData {
    NodeID_T mNodeId = NULL_NODE;

    // TRAW group
    P2Input mTIMGI = P2Input();
    P2Input mTIMGWI = P2Input();
    P2Output mTNCSO = P2Output();
    P2Output mTYUVO = P2Output();
    P2Output mTYUV2O = P2Output();
    P2Output mTYUV3O = P2Output();
    P2Output mTYUV4O = P2Output();
    P2Output mTYUV5O = P2Output();
    P2Output mTIMGO = P2Output();
    // DIP group
    P2Input mIMGI = P2Input();
    P2Input mRECDSI = P2Input();
    P2Input mTNCI = P2Input();
    P2Input mCSMCSI = P2Input();
    P2Input mCSMCI = P2Input();
    P2Input mIN_CSMCSO = P2Input();
    P2Input mSNRCSI = P2Input();
    P2Input mEECSI = P2Input();
    P2Output mIMG2O = P2Output();
    P2Output mIMG3O = P2Output();
    P2Output mCSMCSO = P2Output();
    P2Output mOUT_CSMCI = P2Output();

    // PQ-DIP group
    P2Input  mPIMGI = P2Input();
    P2Output mWDMAO = P2Output();
    P2Output mWROTO = P2Output();
    MDPOutput mCopy1 = MDPOutput();
    MDPOutput mCopy2 = MDPOutput();

    IMetadata* mpIMetaApp = NULL;
    IMetadata* mpIMetaHal = NULL;
    IMetadata* mpIMetaDynamic = NULL;
    IMetadata* mpOMetaHal = NULL;
    IMetadata* mpOMetaApp = NULL;

    MINT32 mSensorId = 0;
    MBOOL mResized = MFALSE;
    MBOOL mYuvRep = MFALSE;
    MBOOL mRgbwIn = MFALSE;
    MUINT32 mScaleIndex = UINT_MAX;
    MSize mScaleSize = MSize(0, 0);
    MBOOL mEnableMFB = MFALSE;
    MBOOL mEnableVSDoF = MFALSE;
    MBOOL mEnableZoom = MFALSE;
    MBOOL mDebugLoadIn = MFALSE;
    MBOOL mDebugDump = MFALSE;
    MUINT32 mDebugDumpFilter = 0;
    MBOOL mDebugUnpack = MFALSE;
    MBOOL mDebugDumpMDP = MFALSE;
    MBOOL mTimeSharing = MFALSE;
    MINT32 mUniqueKey = 0;
    MINT32 mRequestNo = 0;
    MINT32 mFrameNo = 0;
    MINT32 mFrameIndex = 0;
    MINT32 mTaskId = TASK_NONE;
    MINT32 mTypeId = -1;
    MINT32 mRound = 1;
    AiSegHelper::LPNR_AISEG_FLOW mAiSegFlow =
        AiSegHelper::LPNR_AISEG_FLOW_NONE;
    AiSegHelper::LPNR_AISEG_FLOW mSubAiSegFlow =
        AiSegHelper::LPNR_AISEG_FLOW_NONE;
    std::list<MUINT32> notifyTokenList;
    std::list<MUINT32> waitTokenList;
    //
    std::shared_ptr<P2ANode::RequestHolder> mpHolder;
    EStage_T mStage = NSIspTuning::EStage_Default;
    //
    MBOOL mbdirectRawBufCopy = MFALSE;
    MBOOL mbMainFrame = MTRUE;
    MBOOL mbNeedOutMeta = MFALSE;
    MBOOL mbIsRec = MFALSE;
    MBOOL mbIsFR = MFALSE;
    MBOOL mbIsAIColor = MFALSE;

    CAPTURE_SW_DUMP_DATA swDumpData;
  };

  class EnquePackage {
   public:
    std::vector<std::shared_ptr<P2EnqueData>> mpEnqueData;
    std::shared_ptr<IIBuffer> mUnpackBuffer;
    P2ANode* mpNode;
    MINT32 miSensorIdx;
    MBOOL mbNeedToDump;
    Timer mTimer;
    std::shared_ptr<sem_t> mWait;

    EnquePackage()
        : mUnpackBuffer(nullptr), mpNode(nullptr), miSensorIdx(-1)
        , mbNeedToDump(MTRUE), mWait(nullptr) {}

    ~EnquePackage();
  };

  class FrameEnquePackage {
   public:
    std::shared_ptr<P2EnqueData> mpEnqueData;
    P2ANode* mpNode;
    MINT32 miSensorIdx;
    MBOOL mbNeedToDump;

    FrameEnquePackage()
        : mpNode(nullptr), miSensorIdx(-1), mbNeedToDump(MTRUE) {}

    ~FrameEnquePackage();
  };

  // Static information
  struct EnqueWorkerInfo {
    RequestPtr mpRequest = nullptr;
    std::shared_ptr<CaptureFeatureNodeRequest> mpNodeRequest = nullptr;
    TypeID_T mInFullRawTypeId = NULL_TYPE;  // Determine enque raw type

    MINT32 mFrameNo = 0;
    MINT32 mRequestNo = 0;
    MINT32 mSensorId = 0;
    MINT32 mSubSensorId = 0;
    MUINT mSensorFmt = -1;
    MUINT mSubSensorFmt = -1;

    IMetadata* mpIMetaDynamic = nullptr;
    IMetadata* mpIMetaApp = nullptr;
    IMetadata* mpIMetaHal = nullptr;
    IMetadata* mpOMetaApp = nullptr;
    IMetadata* mpOMetaHal = nullptr;
    IMetadata* mpIMetaHal2 = nullptr;
    IMetadata* mpIMetaDynamic2 = nullptr;
    //
    std::shared_ptr<P2ANode::RequestHolder> pHolder = nullptr;

    MINT32 mUniqueKey = 0;
    MSize mInMainFullSize = MSize(0, 0);
    MSize mInSubFullSize = MSize(0, 0);

    MBOOL isVsdof = MFALSE;
    MBOOL isZoom = MFALSE;
    MBOOL isCShot = MFALSE;
    MBOOL isPhysical = MFALSE;
    MBOOL isDualMode = MFALSE;
    MBOOL isForceMargin = MFALSE;
    LPNRMODE mLPNRMode = LPNRMODE_OFF;

    MBOOL isYuvRep = MFALSE;
    MBOOL isRgbwIn = MFALSE;
    MBOOL isRgbRep = MFALSE;
    MBOOL isSwLtm = MFALSE;

    MBOOL hasYUVOutput = MFALSE;
    mcam::Dataspace mColorSpace = mcam::Dataspace::UNKNOWN;

    MBOOL isMFB = MFALSE;
    MBOOL isDRE = MFALSE;

    NodeID_T mNodeId = 0;
    P2ANode* mNode = nullptr;

    std::shared_ptr<IIBuffer> offlineAfDgnBuf = nullptr;
    std::shared_ptr<IIBuffer> offlineAfLscBuf = nullptr;

    vector<std::shared_ptr<IIBuffer>> mpRound1;
    vector<std::shared_ptr<IIBuffer>> mpRound1Sub;
    mcam::IImageBuffer* mpTNCSBuf = nullptr;
    mcam::IImageBuffer* mpTNCSBufSub = nullptr;
    mcam::IImageBuffer* mpSwLtmOutBuf = nullptr;

    // AiCaptureInfo
    mtk::isphal::AiCaptureInfo aiCaptureInfo = {};
    mtk::isphal::AiCaptureInfo subAiCaptureInfo = {};

    // AIColor
    bool mAIColorEnable = false;
    bool mSubAIColorEnable = false;
    std::shared_ptr<IImageBuffer> label_map = nullptr;
    std::shared_ptr<IImageBuffer> sub_label_map = nullptr;
    // store the outputs of P2 with stage F1_CSMC
    struct AIColorBufs {
      mcam::IImageBuffer* mpIMG3O = nullptr;  // stage F1 yuv output
      mcam::IImageBuffer* mpSubIMG3O = nullptr;
      mcam::IImageBuffer* mpCSMCSOBuf = nullptr;
      mcam::IImageBuffer* mpCSMCSOBufSub = nullptr;
      mcam::IImageBuffer* mpCSMCIBuf = nullptr;
      mcam::IImageBuffer* mpCSMCIBufSub = nullptr;
    } aIColorBufs;
    std::shared_ptr<ICaptureAIColor> mCaptureAiSeg = nullptr;
    AiSegHelper::LPNR_AISEG_FLOW mAiSegFlow =
        AiSegHelper::LPNR_AISEG_FLOW_NONE;
    std::shared_ptr<ICaptureAIColor> mSubCaptureAiSeg = nullptr;
    AiSegHelper::LPNR_AISEG_FLOW mSubAiSegFlow =
        AiSegHelper::LPNR_AISEG_FLOW_NONE;
    bool mIsCallbackAiSeg = MFALSE;

    // CS NR/EE
    bool mNrEnable = false;
    bool mEeEnable = false;
    bool mSubNrEnable = false;
    bool mSubEeEnable = false;
    mtk::isphal::AiStrengthMapInfo mNrStrengthMapInfo = {};
    mtk::isphal::AiStrengthMapInfo mEeStrengthMapInfo = {};
    mtk::isphal::AiStrengthMapInfo mSubNrStrengthMapInfo = {};
    mtk::isphal::AiStrengthMapInfo mSubEeStrengthMapInfo = {};

    CAPTURE_SW_DUMP_DATA swDumpData {};

    std::shared_ptr<MtkCameraFaceMetadata> mFdInfo = nullptr;
    std::shared_ptr<FRController> mFRCtrler = nullptr;

    MUINT32 mScaleLayer = 4;
    MUINT32 mSubScaleLayer = 4;

    EnqueWorkerInfo(P2ANode* node, NodeID_T nodeId, RequestPtr& pRequest);

    void updateFdInfo();
  };
  EnqueWorkerInfo* mInfo;

 protected:
  MVOID updateSensorCropRegion(RequestPtr& pRequest, MRect cropRegion);
  // acquire tncso buffer
  mcam::IImageBuffer* acquireTNCSOBuffer(bool isMainCam = true);
  // direct buffer copy by using CPU
  MERROR directBufCopy(const mcam::IImageBuffer* pSrcBuf,
                       mcam::IImageBuffer* pDstBuf,
                       std::shared_ptr<ImgParams>& rParams);
  void prepareEnqueData(std::shared_ptr<P2EnqueData>& pEnqueData,
                        bool isMainCam);

 public:
  static MVOID onP2SuccessCallback(
    const std::shared_ptr<const ImgParams> rParams);
  static MVOID onP2FailedCallback(
    const std::shared_ptr<const ImgParams>& rParams);
  static MVOID onP2EarlyCallback(void* cookie);
  static MBOOL copyBuffers(EnquePackage* pkg);
  static MVOID unpackRawBuffer(mcam::IImageBuffer* pPkInBuf,
                               mcam::IImageBuffer* pUpkOutBuf);
  // check if request contains yuv output
  static MBOOL checkHasYUVOutput(
      std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq);
  // The debug buffer size will be allocated according to IMGI
  MVOID addDebugBuffer(std::shared_ptr<P2EnqueData>& pEnqueData);

  // the timing that the next worker should wait until this worker has finished
  // P2 callback, ex: TNC second round should wait until the first round P2
  // callback, then passing through setP2ISP
  enum eWaitTiming { NO_NEED_WAIT, BEFORE_SETP2ISP };
  virtual MBOOL run(const std::shared_ptr<sem_t>& waitForTiming = NULL,
                    eWaitTiming timing = NO_NEED_WAIT) = 0;
  MBOOL enqueISP(std::vector<std::shared_ptr<P2EnqueData>>& pEnqueData,
                 const std::shared_ptr<sem_t>& waitForTiming = NULL,
                 eWaitTiming timing = NO_NEED_WAIT);
  MBOOL addNextTask(IEnqueISPWorker* nextWorker,
                    eWaitTiming timing = NO_NEED_WAIT) {
    mNextWorker = nextWorker;
    mTiming = timing;
    mWaitForTiming = std::make_shared<sem_t>();
    sem_init(mWaitForTiming.get(), 0, 0);
    return MTRUE;
  }

  MBOOL getBuffer(std::shared_ptr<P2EnqueData>& pEnqueData);
  MVOID onDeviceTuning(std::shared_ptr<P2EnqueData>& pEnqueData);
  MBOOL getCropRegion(std::shared_ptr<P2EnqueData>& pEnqueData,
                      std::shared_ptr<CropCalculator::Factor> pFactor);
  MINT32 getHDRType(const P2EnqueData& rEnqueData);
  MINT32 getSensorExp(const P2EnqueData& rEnqueData);
  MBOOL setP2ISP(EnquePackage* pPackage,
                 std::map<int, std::shared_ptr<IIBuffer>>& tuningBufP2,
                 const std::shared_ptr<sem_t>& waitForTiming,
                 eWaitTiming timing);
  MBOOL checkIsDirectRawBufCopy(const P2EnqueData& rEnqueData);
  MBOOL createImgParams(EnquePackage* pPackage,
                        std::map<int, std::shared_ptr<IIBuffer>>& tuningBufP2,
                        std::shared_ptr<ImgParams>& imgParams);
  MBOOL isCovered(P2Output& rSrc, MDPOutput& rDst);
  // Maincam Full size common part for R2Y and Y2Y
  MBOOL fMainFullCommon(std::vector<std::shared_ptr<P2EnqueData>>& pEnqueData,
                        const std::shared_ptr<sem_t>& waitForTiming,
                        eWaitTiming timing);
  // Subcam Full size common part for R2Y
  MBOOL fSubFullCommon(std::vector<std::shared_ptr<P2EnqueData>>& pEnqueData,
                        const std::shared_ptr<sem_t>& waitForTiming,
                        eWaitTiming timing);
  MBOOL getCrop(P2EnqueData& rEnqueData,
                BufferID_T typeId,
                MRect& cropRegion,
                MUINT32& trans,
                MUINT32& scaleRatio,
                MBOOL& needCrop);
  MRect getCropFromEisCache(P2EnqueData& rEnqueData);
  MBOOL checkRatioEqualEisCrop(const MRect& eisCrop, const MSize& dstSize);
  // prepare csc enque data
  MBOOL fPrepareCSCData(std::shared_ptr<P2EnqueData>& pEnqueData,
                        TypeID_T typeId,
                        std::list<MUINT32> waitTokenList,
                        bool isMainCam,
                        bool isCSCTriggered);
  MUINT32 getImgsysMetaSizeByTimgiSize(P2ANode* pNode,
                                       const MSize& timgiSize,
                                       MINT32 sensorId);
  MRect getTncStatCropRegion(const P2ANode* pNode,
      const P2EnqueData& enqueData, const MBOOL& isMainSensor,
      const MBOOL& isImgo);
  MRect getTncCropRegion(const P2ANode* pNode, const P2EnqueData& enqueData,
      const MBOOL& isMainSensor);

  enum TaskID {
    // offset definition
    TASK_SUB_OFFSET = 0x10000000,

    TASK_FULL_RAWOUT = 0,
    TASK_YUV_REPRO,
    TASK_RSZ_MAIN,
    TASK_SW_LTM,
    TASK_OFFLINE_AFDGN,
    TASK_OFFLINE_AFLSC,
    TASK_LPNR_MAIN_1st,  // LPNR Raw to 4 scaled YUV
    TASK_LPNR_MAIN_2nd,  // LPNR 4 scaled YUV to 1 full YUV
    TASK_LPNR_MAIN_AIColor,
    TASK_LPNR_MAIN_FR,   // FR lib + PQ-DIP
    TASK_LPNR_MAIN_PQ,
    TASK_TNC_MAIN,
    TASK_FULL_MAIN,
    TASK_RSZ_SUB      = TASK_SUB_OFFSET | TASK_RSZ_MAIN,
    TASK_LPNR_SUB_1st = TASK_SUB_OFFSET | TASK_LPNR_MAIN_1st,
    TASK_LPNR_SUB_2nd = TASK_SUB_OFFSET | TASK_LPNR_MAIN_2nd,
    TASK_LPNR_SUB_AIColor = TASK_SUB_OFFSET | TASK_LPNR_MAIN_AIColor,
    TASK_LPNR_SUB_FR  = TASK_SUB_OFFSET | TASK_LPNR_MAIN_FR,
    TASK_LPNR_SUB_PQ  = TASK_SUB_OFFSET | TASK_LPNR_MAIN_PQ,
    TASK_TNC_SUB      = TASK_SUB_OFFSET | TASK_TNC_MAIN,
    TASK_FULL_SUB     = TASK_SUB_OFFSET | TASK_FULL_MAIN,
    TASK_NONE
  };
  mtk::isphal::AiCaptureTsfInfo getAinrAiCaptureTsfInfo(
      IMetadata::Memory& tsfsBuffer);
  bool isDoRecalByHdrRawType(const P2EnqueData& enqueData);
  MBOOL isDoSwTsfs(const MINT32 &offLineLsbAwbMode,
                   const EStage_T &stage,
                   const MINT32 &taskId);
  TSFS_OUTPUT_STRUCT doSwTsfs(const P2EnqueData& rEnqueData,
                              const P2ANode* pNode,
                              const MINT32 &offLineLsbAwbMode);
  MBOOL isDoSwAA(const MINT32 &offLineLsbAwbMode,
                 const EStage_T &stage,
                 const MINT32 &taskId);
  MVOID doSwAA(const P2EnqueData& rEnqueData,
               const P2ANode* pNode,
               const MINT32 &offLineLsbAwbMode);
  MBOOL isSetImgsysRegenShadingMeta(const bool &isSwTsfs,
                                    const MINT32 &offLineLsbAwbMode,
                                    const MINT32 &taskId);
  MBOOL fOfflineAfDgnRound(
      const std::shared_ptr<sem_t>& waitForTiming, eWaitTiming timing);
  MBOOL fOfflineAfLscRound(
      const std::shared_ptr<sem_t>& waitForTiming, eWaitTiming timing);

  static inline bool isMainCamTask(const enum TaskID task) {
    return (task & TASK_SUB_OFFSET) == 0;
  }
  static MVOID writeCommonExifData(IMetadata* oMetaHal, int tag, int value);
  static MVOID writeHdrAeExifData(const P2EnqueData& rEnqueData,
                                  const MINT32 hdrType);
  static MBOOL extractTargetExposureSetting(
    IMetadata* iHalMeta, const MINT32 hdrType,
    mtk::hal3a::mtk_ae_exposure_setting& expSetting);
  static inline MINT32 getAsyncTraceCookie(const MINT32& frameNo,
      const MINT32& taskId, const MINT32& hdrTypeId);

 protected:
  std::shared_ptr<sem_t> mWaitForTiming = nullptr;
  IEnqueISPWorker* mNextWorker = nullptr;
  eWaitTiming mTiming = NO_NEED_WAIT;
  TaskID mTaskId = TASK_NONE;
  virtual ~IEnqueISPWorker() {
    if (mWaitForTiming)
      sem_destroy(mWaitForTiming.get());
  }
};

// Raw to Raw process
class EnqueISPWorker_R2R : public IEnqueISPWorker {
 public:
  MBOOL run(const std::shared_ptr<sem_t>& waitForTiming = NULL,
            eWaitTiming timing = NO_NEED_WAIT);
  explicit EnqueISPWorker_R2R(EnqueWorkerInfo* info, TaskID task) {
    mInfo = info;
    mTaskId = task;
  }
  ~EnqueISPWorker_R2R() {}
  MBOOL fR2RRound(const std::shared_ptr<sem_t>& waitForTiming,
      eWaitTiming timing);
};

// Raw to YUV process
class EnqueISPWorker_R2Y : public IEnqueISPWorker {
 public:
  MBOOL run(const std::shared_ptr<sem_t>& waitForTiming = NULL,
            eWaitTiming timing = NO_NEED_WAIT);
  EnqueISPWorker_R2Y(EnqueWorkerInfo* info, TaskID task) {
    mInfo = info;
    mTaskId = task;
  }
  ~EnqueISPWorker_R2Y() {}
  MBOOL fLPNR1stRound(const std::shared_ptr<sem_t>& waitForTiming,
                      eWaitTiming timing);
  MBOOL fLPNR2ndRound(const std::shared_ptr<sem_t>& waitForTiming,
                      eWaitTiming timing);
  MBOOL fLPNRAIColorRound(const std::shared_ptr<sem_t>& waitForTiming,
                      eWaitTiming timing);
  MBOOL fLPNRFrRound(const std::shared_ptr<sem_t>& waitForTiming,
                     eWaitTiming timing);
  MBOOL fTncRound(const std::shared_ptr<sem_t>& waitForTiming,
                 eWaitTiming timing);
  MBOOL fFullMain(const std::shared_ptr<sem_t>& waitForTiming,
                          eWaitTiming timing);
  MBOOL fFullsub(const std::shared_ptr<sem_t>& waitForTiming,
                 eWaitTiming timing);
  MBOOL fSwLtmRound(const std::shared_ptr<sem_t>& waitForTiming,
                    eWaitTiming timing);

 private:
  MBOOL fPrepareWTrawEnqueData(std::shared_ptr<P2EnqueData>& enqueData);
  enum BATCH_BUFFER_TYPE {
    BATCH_BUFFER_TYPE_RGBW_RGB = 0,
    BATCH_BUFFER_TYPE_RGBW_W,
  };
  mcam::IImageBuffer* fGetBufferFromBatch(BufferID_T bufferId,
                                          BATCH_BUFFER_TYPE bufferType);
  MBOOL fPrepareL4TrawEnqueData(std::shared_ptr<P2EnqueData>& enqueData,
                                const std::vector<MSize>& sizeList);
  MBOOL fPrepareAIColorEnqueData(std::shared_ptr<P2EnqueData>& enqueData);
  MVOID fPrepareNrEnqueData(std::shared_ptr<P2EnqueData>& enqueData);
  MVOID fPrepareEeEnqueData(std::shared_ptr<P2EnqueData>& enqueData);
  MVOID fPrepareAiCaptureInfo();
  MVOID fCallbackAiSegMap();
};

// YUV reprocessing
class EnqueISPWorker_Y2Y : public IEnqueISPWorker {
 public:
  MBOOL run(const std::shared_ptr<sem_t>& waitForTiming = NULL,
            eWaitTiming timing = NO_NEED_WAIT);
  explicit EnqueISPWorker_Y2Y(EnqueWorkerInfo* info,
                              TaskID task = TASK_YUV_REPRO) {
    mInfo = info;
    mTaskId = task;
  }
  MBOOL fYuvReprofunction(const std::shared_ptr<sem_t>& waitForTiming,
                          eWaitTiming timing);
  MBOOL fYuvMainPQfunction(const std::shared_ptr<sem_t>& waitForTiming,
                           eWaitTiming timing);
  ~EnqueISPWorker_Y2Y() {}
};

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7SP_ENQUEISPWORKER_H_
