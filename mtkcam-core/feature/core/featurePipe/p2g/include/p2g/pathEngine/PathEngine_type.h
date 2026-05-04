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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_TYPE_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_TYPE_H_

// DO NOT add include header without UT check
#include <list>
#include <memory>
#include <vector>
#include <unordered_map>
#include <queue>
#include <utility>
// DO NOT add include header without UT check

// DO NOT add include header without UT check
#ifdef _LOCAL_HOST_UT_
#include "ut_dep/depend_type.h"
#else  // _LOCAL_HOST_UT_
#include "mtkcam_dep/depend_type.h"
#endif  // _LOCAL_HOST_UT_
// DO NOT add include header without UT check

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using MMapImgArray = MCNR::MMAP_ARRAY<LazyImg>;
using MCNRImgArray = MCNR::MCNR_ARRAY<LazyImg>;
using MCNRPoolArray = MCNR::MCNR_ARRAY<LazyImgPool>;

using MCNR::MCNRSizes;
using MCNR::MCNRRatios;
using MCNR::MMapSizes;
using MCNR::DSRatio;
using MCNR::DSInfo;
using MCNR::DSInfos;
using MCNR::TRInfo;
using MCNR::DSMode;
using NSCam::PPUtil::OutAttr;

struct PoolTable {
  LazyImgPool mFull;
  LazyImgPool mWMP_F1;
  LazyImgPool mWMP_ME;
  LazyImgPool mWMP_AISEG;

  LazyImgPool mP1_F0;
  LazyImgPool mP1_F1;

  LazyImgPool mOdt_P1_F0;
  LazyImgPool mOdt_P1_F1;
  LazyImgPool mOdt_P1_ME;
  LazyImgPool mOdt_P1_ME_PREV;
  LazyImgPool mOdt_AISEGMAP;

  LazyImgPool mOdt_WMP_F0;

  LazyImgPool mOdt_BMP_F0;
  LazyImgPool mOdt_BMP_F1;

  LazyImgPool mFWME_FST;

  LazyImgPool mME_GYRO_FST;

  // ME / MM
  LazyImgPool mIMG2O_PFT;
  LazyImgPool mME_IN;
  LazyImgPool mME_MV0;
  LazyImgPool mME_MV1;
  LazyImgPool mME_FST;
  LazyImgPool mME_CONF;
  LazyImgPool mME_MMAP;
  LazyImgPool mME_MMAP_HACK;
  LazyImgPool mME_MMAP_DIP;
  LazyImgPool mME_FMB0;
  LazyImgPool mME_FMB1;
  LazyImgPool mME_GYRO;
  LazyImgPool mMM_MIL;
  LazyImgPool mMM_FST;

  LazyImgPool mTNR_CONF;
  LazyImgPool mTNR_MMAP;
  LazyImgPool mIDI;
  LazyImgPool mWT0;
  LazyImgPool mWT1;
  LazyImgPool mTNR_SO;
  LazyImgPool mIMG4O_F0;
  LazyImgPool mIMG4O_F1;
  LazyImgPool mIMG2O_INK;
  LazyImgPool mIMG3O_RECI;
  LazyImgPool mCSMCSO;
  LazyImgPool mWPEO;
  LazyImgPool mWPETO;
  LazyImgPool mWPEO_MEL0_F0;
  LazyImgPool mWPEO_MEL0_F1;
  LazyImgPool mWPEO_F1;
  LazyImgPool mWPEO_AISEG;
  LazyImgPool mF0_MASKO;
  MCNRPoolArray mIMG2O_FN;
  MCNRPoolArray mIMG3O_FN;
  MCNRPoolArray mTNRMO_FN;
  MCNRPoolArray mVBI_FN;

  LazyImgPool mTRAW_STT;

  LazyImgPool mDIP_TUN;
  LazyImgPool mPMDP_TUN;
  LazyImgPool mPQDIP_TUN;
  LazyImgPool mME_TUN;
  LazyImgPool mTRAW_TUN;
  LazyImgPool mWPE_TUN;

  LazyImgPool mSW_HIST;

  LazyImgPool mNRX;

  LazyImgPool mBMP_F1;
  LazyImgPool mBMP_F0;
  LazyImgPool mCNRO_F0;
  LazyImgPool mCNRO_F1;
  LazyImgPool mBOKMO_F0;
  LazyImgPool mBOKMO_F1;

  template <typename Log>
  void print(Log& log) const;
};

typedef struct MEInfo {
  LazyImg mME_L1;
  LazyImg mME_A_MV_L1;
  LazyImg mME_B_MV_L0;
  LazyImg mME_CONF;
  LazyImg mME_B_FMB_L0;
  LazyImg mME_MMAP;
  bool mHasHWMEL1 = true;

  bool isValid() { return ((mME_L1 || !mHasHWMEL1) && mME_A_MV_L1 &&
                           mME_B_MV_L0 && mME_CONF &&
                           mME_B_FMB_L0 && mME_MMAP); }
} MEInfo;

typedef struct SttInfo {
  LazyImg mTrawStt;
  bool isValid() { return (mTrawStt != NULL); }
} SttInfo;

#pragma push_macro("MAKE_IMG_OUTPUT_TYPE_TABLE")
#pragma push_macro("PARSE_ENUM")
#pragma push_macro("PARSE_NAME_CASE")
#define PARSE_ENUM(id) id,
#define PARSE_NAME_CASE(id) case IMG_OUTPUT_TYPE::id: return #id;
// begin IMG_OUTPUT_TYPE define
#define MAKE_IMG_OUTPUT_TYPE_TABLE(imgOutType)             \
  imgOutType(ANY)                          \
  imgOutType(F0)                           \
  imgOutType(F1)                           \
  imgOutType(ME)

// end IMG_OUTPUT_TYPE define
enum class IMG_OUTPUT_TYPE : unsigned {
  MAKE_IMG_OUTPUT_TYPE_TABLE(PARSE_ENUM)
};

inline const char* toName(IMG_OUTPUT_TYPE type) {
  switch (type) {
  MAKE_IMG_OUTPUT_TYPE_TABLE(PARSE_NAME_CASE);
  default: return "unknown";
  }
}
#pragma pop_macro("MAKE_IMG_OUTPUT_TYPE_TABLE")
#pragma pop_macro("PARSE_ENUM")
#pragma pop_macro("PARSE_NAME_CASE")
// end IMG_OUTPUT_TYPE declaration

struct Cluster;
struct FrameSetting {
  unsigned mReqNo = 0;
  unsigned mTNRFrameNo = 0;
  uint32_t mRecordNo = 0;
  PPUtil::SENSOR_ID mSensorID;
  bool mResetTNR = false;
  bool mTNROff = false;
  bool mResetTNC = false;
  bool mLowPowerSwitch = false;  // VLPNR / SS
  bool mAllowZoomIMG3O = MFALSE;
  bool mMeBatchEnable = false;
  bool mAISegEnable = false;
  bool mAIColorEnable = false;
  bool mAISegMapValid = false;
  MSize mInSize;
  int32_t mNumBatchRun = 0;
  MUINT32 mTimestampCode = 0;
  GroupSync mGroupSync;
  PassData mPassData;
  std::shared_ptr<MEInfo> mpMEInfo;
  std::shared_ptr<SttInfo> mpSttInfo;
  std::shared_ptr<GSyncMonitor> mpGSyncMonitor = nullptr;
  LazySync mNotifyDipF1_Consume;
  LazySync mNotifyDipF1_Produce;
  LazySync mNotifyDip1_Enque;
  LazySync mNotifyHWME_B_CB;
  LazySync mWaitBokA_Enque = nullptr;
  LazySync mWaitDepthBlurmap = nullptr;
  LazyHwFence mNotifyEarlyWarpEnq_P = nullptr;
  LazyHwFence mNotifyEarlyWarpEnq_R = nullptr;
  LazySync mNotifyDSCur_CB;
  MRect mSensorCrop;
  bool mSkipTncso = false;
  bool mICGyroDisable = false;
  IMG_OUTPUT_TYPE mImg2oType = IMG_OUTPUT_TYPE::ANY;
  // P2 Skip
  Cluster *mCluster = nullptr;
  bool mIsRepeating = false;
  bool mIsCtrlCache = false;  // big p2 skip for drv/tun

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct IO_InData {
  IMetadataPtr mAppInMeta = IMetadataPtr();
  IMetadataPtr mHalInMeta = IMetadataPtr();
  LazyImg mP1_F0;
  LazyImg mP1_F1;
  LazyImg mP1_ME;
  LazyImg mP1_ME_PREV;
  LazyImg mP1_STT;
  LazyImg mWMP_F0;
  LazyImg mBMP_F0;
  LazyImg mBMP_F1;
  LazyImg mME_EIS_MV;

  // Filled by P2G
  LazyImg mSW_HIST;
  LazyImg mAISEGMAP;
  ImgBuffer mIMG4O_F0_R;
  ImgBuffer mIMG4O_F0_W;

// For InMode::ME_L0_L1 only begin
  LazyImg mME_L0;
  LazyImg mME_L1;
  LazyImg mME_L0_PREV;
  LazyImg mME_L1_PREV;

  LazyImg mME_MV0;
  LazyImg mME_MV1;
  LazyImg mME_MV0_PREV;
  LazyImg mME_MV1_PREV;
  LazyImg mME_FMB0;
  LazyImg mME_FMB1;
// For InMode::ME_L0_L1 only end

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct IO_OutData {
  LazyImg mFull;
  LazyImg mIMG2O;
  LazyImg mIMG3O;
  LazyImg mMMAPO;
  LazyImg mCONFO;
  std::vector<LazyImg> mOut;
  IMetadataPtr mAppOutMeta = IMetadataPtr();
  IMetadataPtr mExAppOutMeta = IMetadataPtr();
  IMetadataPtr mHalOutMeta = IMetadataPtr();

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct LoopFenceTable {
  LazyHwFence mME_M1_TO_NEXT_ME_M0;
  LazyHwFence mDIP_F0_TO_NEXT_CUR_DS;
  LazyHwFence mDIP_F0_TO_NEXT_CUR_DS_N2;
  LazyHwFence mDIP_F0_TO_NEXT_CUR_DS_N3;
  LazyHwFence mDIP_F1_TO_NEXT_PRV_DS_F1;
  LazyHwFence mDIP_F1_TO_NEXT_WT_FIRST;
  LazyHwFence mDIP_F1_TO_NEXT_PFT_ME_IN;
  LazyHwFence mDIP_F0_TO_NEXT_WT_F0;
};

enum class AIColorStatus {
  DUMMY,
  VALID
};

struct IO_LoopData {
  unsigned mTNRFrameNo = 0;
  PPUtil::SENSOR_ID mSensorID;
  MSize mInSize;
  MRect mCropUnion;
  AIColorStatus mPrvAIColorStatus = AIColorStatus::DUMMY;

  LazyImg mWMP_F0;
  LazyImg mME_L0;
  LazyImg mME_L0_PFT;
  LazyImg mME_L1;

  MCNRImgArray mTNR_WO_FN;
  LazyImg mTNR_SO_F0;
  LazyImg mIMG4O_F0;
  LazyImg mIMG4O_F1;
  LazyImg mNRX_F1_IN;
  LazyImg mCSMCSO;

  LazyImg mFWME_A_FST;
  LazyImg mMM_FST;  // Common MM_FST (FWMM/HWMM)

  LazyImg mME_A_MV0;
  LazyImg mME_A_MV1;

  LazyImg mME_A_FST;
  LazyImg mME_A_FMB0;
  LazyImg mME_A_FMB1;

  LazyImg mME_A_FST_N2;
  LazyImg mME_A_FMB0_N2;
  LazyImg mME_A_FMB1_N2;

  LazyImg mME_B_MV0;
  LazyImg mME_B_MV1;

  LazyImg mME_B_FST;
  LazyImg mME_B_FMB0;
  LazyImg mME_B_FMB1;

  LazyImg mME_B_FST_N2;
  LazyImg mME_B_FMB0_N2;
  LazyImg mME_B_FMB1_N2;

  LazyImg mTRAW_STT;
  LazyImg mTRAW_STT_N2;

  LazySync mDIP_F1_SYNC;
  LazySync mME_FST_SYNC;
  LazySync mME_FST_SYNC_N2;
  LazySync mMM_FST_SYNC;
  LazySync mAICOLOR_CSMCSO_SYNC;
  LazySync mAICOLOR_CSMCSO_SYNC_N2;
  LazySync mTRAW_STT_SYNC;
  LazySync mTRAW_STT_SYNC_N2;

  LazySync mP2A_ENQ_DONE;
  LazySync mME_ENQ_DONE;
  LazySync mDS_ENQ_DONE;
  LazySync mDIP_ENQ_DONE;

  LazySync mME_W_DIP_ENQ;
  LazySync mME_W_DS_ENQ;

  LoopFenceTable mFence;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct IO_BatchData {
  LazyImg mTuning;
  LazyImg mTuningData;
  LazyImg mP1_F0;
  LazyImg mP1_F1;
  LazyImg mP1_ME;
  LazyImg mP1_STT;
  LazyImg mP1_ME_PREV;

  struct SubBatchData {
    LazyImg mTuning;
    LazyImg mTuningData;
  };

  std::vector<SubBatchData>   mSub;
};

class IO {
 public:
  using FrameSetting = FrameSetting;
  using InData = IO_InData;
  using OutData = IO_OutData;
  using LoopData = std::shared_ptr<IO_LoopData>;
  using LoopData_const = std::shared_ptr<const IO_LoopData>;
  using BatchData = std::shared_ptr<IO_BatchData>;
  using BatchData_const = std::shared_ptr<const IO_BatchData>;

 public:
  IO() {}
  inline void updateBatchIdx(int32_t batchIdx) {
    mBatchIdx = batchIdx;
  }
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;

 public:
  static BatchData makeBatchData() {
      return std::make_shared<IO_BatchData>();
  }

  static LoopData makeLoopData() {
    return std::make_shared<IO_LoopData>();
  }

  static LoopData makeCopyLoopData(LoopData_const& srcLoopData) {
    return std::make_shared<IO_LoopData>(*srcLoopData);
  }

 public:
  FrameSetting mFrameSetting;
  InData mIn;
  OutData mOut;
  LoopData_const mLoopIn;
  LoopData mLoopOut;
  int32_t mBatchIdx = 0;
};

// begin PEU ATTR declaration
#pragma push_macro("MAKE_ATTR_TABLE")
#pragma push_macro("PARSE_ENUM")
#pragma push_macro("PARSE_NAME_CASE")
#define PARSE_ENUM(id, str) id,
#define PARSE_NAME_CASE(id, str) case PEU_Attr::id: return str;
// begin PEU ATTR define
#define MAKE_ATTR_TABLE(attr)                       \
  attr(IS_ISP6,             "isp6")                 \
  attr(IS_ISP7,             "isp7")                 \
  attr(IS_ISP71,            "isp71")                \
  attr(USE_APL,             "apl")                  \
  attr(USE_MV_INFO,         "mvInfo")               \
  attr(USE_F0_TNCS_INFO,    "f0_tncsInfo")          \
  attr(USE_F1_TNCS_INFO,    "f1_tncsInfo")          \
  attr(USE_TNC_INFO,        "tncInfo")              \
  attr(USE_F0_WARP_INFO,    "f0WarpInfo")           \
  attr(WPEI_USE_CROP_VIPI,  "wpei_cropVIPI")        \
  attr(WPETI_USE_CROP_VIPI, "wpeti_cropVIPI")       \
  attr(USE_F0_TG_CLIP,      "f0TGClip")             \
  attr(USE_FD_DATA,         "useFDData")            \
  attr(USE_INK,             "ink")                  \
  attr(USE_PFT,             "usePft")               \
  attr(USE_AICOLOR,         "useAicolor")           \
// end PEU ATTR define
enum class PEU_Attr : unsigned {
  MAKE_ATTR_TABLE(PARSE_ENUM)
};

inline const char* toName(PEU_Attr attr) {
  switch (attr) {
  MAKE_ATTR_TABLE(PARSE_NAME_CASE);
  default: return "unknown";
  }
}
#pragma pop_macro("MAKE_ATTR_TABLE")
#pragma pop_macro("PARSE_ENUM")
#pragma pop_macro("PARSE_NAME_CASE")
// end PEU ATTR declaration

class PEU_AttrSet {
 public:
  using Attr = PEU_Attr;
  void add(Attr attr);
  bool has(Attr attr) const;
  operator bool() const;

template <typename Log>
void print(Log& log, const char* prefix = NULL) const;

 private:
  using ATTR_INT_T = std::underlying_type<Attr>::type;
  uint32_t mAttr = 0;
};

// begin PEU TYPE declaration
#pragma push_macro("MAKE_TYPE_TABLE")
#pragma push_macro("PARSE_ENUM")
#pragma push_macro("PARSE_NAME_CASE")
#define PARSE_ENUM(id) id,
#define PARSE_NAME_CASE(id) case PEU_Type::id: return #id;
// begin TYPE TABLE define
#define MAKE_TYPE_TABLE(type)   \
  type(HW_DS)                   \
  type(HW_DIP)                  \
  type(HW_PQDIP)                \
  type(HW_WPE)                  \
  type(HW_ME)                   \
  type(HW_MM)                   \
  type(SW_DS)                   \
  type(SW_DIP)                  \
  type(SW_PQDIP)                \
  type(SW_WPE)                  \
  type(SW_ME)                   \
  type(SW_ME_GYRO)              \
  type(SW_ME_FWMVP)             \
  type(SW_WMR)                  \
  type(SW_DATA)                 \
  type(CTRL_TYPE)               \
  type(IO_TYPE)                 \
// end TYPE TABLE define
enum class PEU_Type {
  UNKNOWN = 0,
  MAKE_TYPE_TABLE(PARSE_ENUM)
};

inline const char* toName(PEU_Type type) {
  switch (type) {
  MAKE_TYPE_TABLE(PARSE_NAME_CASE);
  default: return "UNKNOWN";
  }
}
#pragma pop_macro("MAKE_TYPE_TABLE")
#pragma pop_macro("PARSE_ENUM")
#pragma pop_macro("PARSE_NAME_CASE")
// end PEU TYPE declaration

// begin PEU STAGE declaration
#pragma push_macro("MAKE_STAGE_TABLE")
#pragma push_macro("PARSE_ENUM")
#pragma push_macro("PARSE_NAME_CASE")
#pragma push_macro("PARSE_TYPE_CASE")
#define PARSE_ENUM(id, type) id,
#define PARSE_NAME_CASE(id, type) case PEU_Stage::id: return #id;
#define PARSE_TYPE_CASE(id, type) case PEU_Stage::id: return PEU_Type::type;
// begin MAKE_STAGE_TABLE define
#define MAKE_STAGE_TABLE(stage)                               \
  stage(HW_DS_3rd,                        HW_DS)              \
  stage(HW_DS_3rd_RAW,                    HW_DS)              \
  stage(HW_DS_F1_IN,                      HW_DS)              \
  stage(HW_WPE_DS_ME_L0,                  HW_DS)              \
  stage(HW_WPE_DS_ME_L0_L1,               HW_DS)              \
  stage(HW_DS_ME_L0,                      HW_DS)              \
  stage(HW_DS_ME_L1,                      HW_DS)              \
  stage(HW_DS_PFT_ME_L1,                  HW_DS)              \
  stage(HW_DS_HWMVP,                      HW_DS)              \
  stage(HW_DS_CUR_F0,                     HW_DS)              \
  stage(HW_WPE_DS_CUR_F1,                 HW_DS)              \
  stage(HW_DS_CUR_F1,                     HW_DS)              \
  stage(HW_DS_CUR_F4,                     HW_DS)              \
  stage(HW_DS_PRE_F1,                     HW_DS)              \
  stage(HW_DS_PRE_F4,                     HW_DS)              \
  stage(HW_DS_PRE_VBI,                    HW_DS)              \
  stage(HW_DS_CONF5,                      HW_DS)              \
  stage(HW_DS_CONF4,                      HW_DS)              \
  stage(HW_DS_CONF3,                      HW_DS)              \
  stage(HW_DS_CONF2,                      HW_DS)              \
  stage(HW_DS_CONF1,                      HW_DS)              \
  stage(HW_DS_CONF0,                      HW_DS)              \
  stage(HW_WPE_ME_L0,                     HW_WPE)             \
  stage(HW_ME_3PASS_MODE_0,               HW_ME)              \
  stage(HW_ME_MM,                         HW_ME)              \
  stage(HW_ME_3PASS_MODE_1,               HW_ME)              \
  stage(HW_ME_1PASS,                      HW_ME)              \
  stage(HW_ME_1PASS_MODE_3,               HW_ME)              \
  stage(HW_ME_BATCH,                      HW_ME)              \
  stage(HW_ME_BATCH_MODE_3,               HW_ME)              \
  stage(HW_WPE_W_F5,                      HW_WPE)             \
  stage(HW_WPE_W_F4,                      HW_WPE)             \
  stage(HW_WPE_W_F3,                      HW_WPE)             \
  stage(HW_WPE_W_F2,                      HW_WPE)             \
  stage(HW_WPE_W_F1,                      HW_WPE)             \
  stage(HW_WPE_W_F0,                      HW_WPE)             \
  stage(HW_WPE_NRX_F1,                    HW_WPE)             \
  stage(HW_WPE_AISEG,                     HW_WPE)             \
  stage(HW_DIP_IDI,                       HW_DIP)             \
  stage(HW_DIP_IDI2,                      HW_DIP)             \
  stage(HW_DIP_F5,                        HW_DIP)             \
  stage(HW_DIP_F4,                        HW_DIP)             \
  stage(HW_DIP_F3,                        HW_DIP)             \
  stage(HW_DIP_F2,                        HW_DIP)             \
  stage(HW_DIP_F1,                        HW_DIP)             \
  stage(HW_DIP_F1_BOK,                    HW_DIP)             \
  stage(HW_DIP_F1_PFT,                    HW_DIP)             \
  stage(HW_DIP_F1_PFT_BOK,                HW_DIP)             \
  stage(HW_DIP_F1_AICOLOR,                HW_DIP)             \
  stage(HW_DIP_F1_AICOLOR_BOK,            HW_DIP)             \
  stage(HW_DIP_F1_PFT_AICOLOR,            HW_DIP)             \
  stage(HW_DIP_F1_PFT_AICOLOR_BOK,        HW_DIP)             \
  stage(HW_DIP_F1_IDI2,                   HW_DIP)             \
  stage(HW_DIP_B1_BOK,                    HW_DIP)             \
  stage(HW_WPE_DIP_F0,                    HW_DIP)             \
  stage(HW_WPE_DIP_F0_BOK,                HW_DIP)             \
  stage(HW_WPE_PQDIP_F0,                  HW_DIP)             \
  stage(HW_WPE_PQDIP_F0_BOK,              HW_DIP)             \
  stage(HW_WPEX2_DIP_F0,                  HW_DIP)             \
  stage(HW_WPEX2_PQDIP_F0,                HW_DIP)             \
  stage(HW_WPE_DIP_SS_F0,                 HW_DIP)             \
  stage(HW_WPE_PQDIP_SS_F0,               HW_DIP)             \
  stage(HW_WPEX2_DIP_SS_F0,               HW_DIP)             \
  stage(HW_WPEX2_PQDIP_SS_F0,             HW_DIP)             \
  stage(HW_DIP_F5_VLPNR,                  HW_DIP)             \
  stage(HW_DIP_F4_VLPNR,                  HW_DIP)             \
  stage(HW_DIP_F3_VLPNR,                  HW_DIP)             \
  stage(HW_DIP_F2_VLPNR,                  HW_DIP)             \
  stage(HW_DIP_F1_VLPNR,                  HW_DIP)             \
  stage(HW_DIP_F1_VLPNR_BOK,              HW_DIP)             \
  stage(HW_DIP_F1_PFT_VLPNR,              HW_DIP)             \
  stage(HW_DIP_F1_AICOLOR_VLPNR,          HW_DIP)             \
  stage(HW_DIP_F1_AICOLOR_VLPNR_BOK,      HW_DIP)             \
  stage(HW_DIP_F1_PFT_AICOLOR_VLPNR,      HW_DIP)             \
  stage(HW_DIP_B1_VLPNR_BOK,              HW_DIP)             \
  stage(HW_DIP_F0_VLPNR,                  HW_DIP)             \
  stage(HW_DIP_F0_VLPNR_BOK,              HW_DIP)             \
  stage(HW_PQDIP_F0_VLPNR,                HW_DIP)             \
  stage(HW_PQDIP_F0_VLPNR_BOK,            HW_DIP)             \
  stage(HW_WPE_DIP_F0_VLPNR,              HW_DIP)             \
  stage(HW_WPE_PQDIP_F0_VLPNR,            HW_DIP)             \
  stage(HW_WPE_PQDIP,                     HW_WPE)             \
  stage(HW_PQDIP,                         HW_PQDIP)           \
  stage(HW_DIP_1_LAYER_DBG,               HW_DIP)             \
  stage(SW_WMR,                           SW_WMR)             \
  stage(SW_DS_3rd,                        SW_DS)              \
  stage(SW_DS_3rd_RAW,                    SW_DS)              \
  stage(SW_DS_F1_IN,                      SW_DS)              \
  stage(SW_WPE_DS_ME_L0,                  SW_DS)              \
  stage(SW_WPE_DS_ME_L0_L1,               SW_DS)              \
  stage(SW_DS_ME_L0,                      SW_DS)              \
  stage(SW_DS_ME_L1,                      SW_DS)              \
  stage(SW_DS_PFT_ME_L1,                  SW_DS)              \
  stage(SW_DS_HWMVP,                      SW_DS)              \
  stage(SW_DS_CUR_F0,                     SW_DS)              \
  stage(SW_WPE_DS_CUR_F1,                 SW_DS)              \
  stage(SW_DS_CUR_F1,                     SW_DS)              \
  stage(SW_DS_CUR_F4,                     SW_DS)              \
  stage(SW_DS_PRE_F1,                     SW_DS)              \
  stage(SW_DS_PRE_F4,                     SW_DS)              \
  stage(SW_DS_PRE_VBI,                    SW_DS)              \
  stage(SW_DS_CONF5,                      SW_DS)              \
  stage(SW_DS_CONF4,                      SW_DS)              \
  stage(SW_DS_CONF3,                      SW_DS)              \
  stage(SW_DS_CONF2,                      SW_DS)              \
  stage(SW_DS_CONF1,                      SW_DS)              \
  stage(SW_DS_CONF0,                      SW_DS)              \
  stage(SW_WPE_ME_L0,                     SW_WPE)             \
  stage(SW_ME_GYRO,                       SW_ME_GYRO)         \
  stage(SW_ME_3PASS_MODE_0,               SW_ME)              \
  stage(SW_ME_MM,                         SW_ME)              \
  stage(SW_ME_1PASS,                      SW_ME)              \
  stage(SW_ME_1PASS_MODE_3,               SW_ME)              \
  stage(SW_ME_BATCH,                      SW_ME)              \
  stage(SW_ME_BATCH_MODE_3,               SW_ME)              \
  stage(SW_ME_FWMVP,                      SW_ME_FWMVP)        \
  stage(SW_WPE_W,                         SW_WPE)             \
  stage(SW_WPE_AISEG,                     SW_WPE)             \
  stage(SW_DIP_IDI,                       SW_DIP)             \
  stage(SW_DIP_IDI2,                      SW_DIP)             \
  stage(SW_DIP_F5,                        SW_DIP)             \
  stage(SW_DIP_F4,                        SW_DIP)             \
  stage(SW_DIP_F3,                        SW_DIP)             \
  stage(SW_DIP_F2,                        SW_DIP)             \
  stage(SW_DIP_F1,                        SW_DIP)             \
  stage(SW_DIP_F1_PFT,                    SW_DIP)             \
  stage(SW_DIP_F1_AICOLOR,                SW_DIP)             \
  stage(SW_DIP_F1_PFT_AICOLOR,            SW_DIP)             \
  stage(SW_DIP_F1_BOK,                    SW_DIP)             \
  stage(SW_DIP_F1_PFT_BOK,                SW_DIP)             \
  stage(SW_DIP_F1_AICOLOR_BOK,            SW_DIP)             \
  stage(SW_DIP_F1_PFT_AICOLOR_BOK,        SW_DIP)             \
  stage(SW_DIP_F1_IDI2,                   SW_DIP)             \
  stage(SW_DIP_B1_BOK,                    SW_DIP)             \
  stage(SW_WPE_DIP_F0,                    SW_DIP)             \
  stage(SW_WPE_PQDIP_F0,                  SW_DIP)             \
  stage(SW_WPE_DIP_F0_BOK,                SW_DIP)             \
  stage(SW_WPE_PQDIP_F0_BOK,              SW_DIP)             \
  stage(SW_WPEX2_DIP_F0,                  SW_DIP)             \
  stage(SW_WPEX2_PQDIP_F0,                SW_DIP)             \
  stage(SW_WPE_DIP_SS_F0,                 SW_DIP)             \
  stage(SW_WPE_PQDIP_SS_F0,               SW_DIP)             \
  stage(SW_WPEX2_DIP_SS_F0,               SW_DIP)             \
  stage(SW_WPEX2_PQDIP_SS_F0,             SW_DIP)             \
  stage(SW_DIP_F5_VLPNR,                  SW_DIP)             \
  stage(SW_DIP_F4_VLPNR,                  SW_DIP)             \
  stage(SW_DIP_F3_VLPNR,                  SW_DIP)             \
  stage(SW_DIP_F2_VLPNR,                  SW_DIP)             \
  stage(SW_DIP_F1_VLPNR,                  SW_DIP)             \
  stage(SW_DIP_F1_PFT_VLPNR,              SW_DIP)             \
  stage(SW_DIP_F1_VLPNR_BOK,              SW_DIP)             \
  stage(SW_DIP_F1_AICOLOR_VLPNR_BOK,      SW_DIP)             \
  stage(SW_DIP_F1_AICOLOR_VLPNR,          SW_DIP)             \
  stage(SW_DIP_F1_PFT_AICOLOR_VLPNR,      SW_DIP)             \
  stage(SW_DIP_B1_VLPNR_BOK,              SW_DIP)             \
  stage(SW_DIP_F0_VLPNR,                  SW_DIP)             \
  stage(SW_PQDIP_F0_VLPNR,                SW_DIP)             \
  stage(SW_WPE_DIP_F0_VLPNR,              SW_DIP)             \
  stage(SW_WPE_PQDIP_F0_VLPNR,            SW_DIP)             \
  stage(SW_DIP_F0_VLPNR_BOK,              SW_DIP)             \
  stage(SW_PQDIP_F0_VLPNR_BOK,            SW_DIP)             \
  stage(SW_WPE_PQDIP,                     SW_WPE)             \
  stage(SW_PQDIP,                         SW_PQDIP)           \
  stage(SW_DIP_1_LAYER_DBG,               SW_DIP)             \
  stage(SW_DATA,                          SW_DATA)            \
  stage(CTRL_BREAK,                       CTRL_TYPE)          \
  stage(CTRL_ENQ_BREAK,                   CTRL_TYPE)          \
  stage(CTRL_NO_RUN,                      CTRL_TYPE)          \
  stage(CTRL_ZERO_IMG,                    CTRL_TYPE)          \
  stage(IO_IN,                            IO_TYPE)            \
  stage(IO_OUT,                           IO_TYPE)            \
  stage(IO_LOOP_IN,                       IO_TYPE)            \
  stage(IO_LOOP_OUT,                      IO_TYPE)            \
  stage(IO_PMDP_IN,                       IO_TYPE)            \
  stage(IO_PMDP_OUT,                      IO_TYPE)            \
// end MAKE_STAGE_TABLE define

// tricky way to get size of enum
enum PEU_Stage {
  UNKNOWN = 0,
  MAKE_STAGE_TABLE(PARSE_ENUM)
};

inline const char* toName(PEU_Stage stage) {
  switch (stage) {
  MAKE_STAGE_TABLE(PARSE_NAME_CASE);
  default:  return "NA";
  }
}

inline PEU_Type toType(PEU_Stage stage) {
  switch (stage) {
  MAKE_STAGE_TABLE(PARSE_TYPE_CASE);
  default:  return PEU_Type::UNKNOWN;
  }
}
#pragma pop_macro("MAKE_STAGE_TABLE")
#pragma pop_macro("PARSE_ENUM")
#pragma pop_macro("PARSE_NAME_CASE")
#pragma pop_macro("PARSE_TYPE_CASE")
// end PEU STAGE declaration

struct GpFenceTable {
  // Cross group sync
  LazyHwFence mDIP_F1_A_TO_DIP_FIRST_B;
  LazyHwFence mDIP_F1_B_TO_DIP_F0_A;
  LazyHwFence mDIP_F0_A_TO_DIP_F0_B;
  LazyHwFence mDIP_F0_B_TO_NEXT_DIP_FIRST_A;
};

struct FenceTable {
  LazyHwFence mTR_TO_ME_IN;  // vnr
  LazyHwFence mTR_TO_mCUR_DS_F1;  // vnr
  LazyHwFence mME_L0_TO_ME_L1;  // vnr
  LazyHwFence mME_L1_TO_ME_M0;  // vnr
  LazyHwFence mME_L1_TO_ME_M2;
  LazyHwFence mME_L1_TO_ME_M3;
  LazyHwFence mPFT_ME_L1_TO_ME_M0;  // PFT flow
  LazyHwFence mPFT_ME_L1_TO_ME_M3;  // PFT flow
  LazyHwFence mME_M0_TO_ME_M1;  // vnr
  LazyHwFence mME_L1_TO_CUR_DS_F1;
  LazyHwFence mCUR_DS_F1_TO_PRV_DS_F1;
  LazyHwFence mCUR_DS_F1_TO_CUR_DS_F4;  // vnr
  LazyHwFence mCUR_DS_LAST_TO_DIP_FIRST;  // vnr
  LazyHwFence mME_M1_TO_PRV_DS_F1;  // vnr
  LazyHwFence mME_M1_TO_HW_MMAP;  // vnr
  LazyHwFence mME_M1_TO_CONF_FIRST;
  LazyHwFence mME_M2_TO_PRV_DS_F1;
  LazyHwFence mME_M2_TO_HW_MMAP;
  LazyHwFence mME_M3_TO_PRV_DS_F1;   // M3 basic flow
  LazyHwFence mME_M3_TO_HW_MMAP;     // M3 basic flow
  LazyHwFence mME_M3_TO_CONF_FIRST;  // M3 basic flow

  LazyHwFence mPRV_DS_F1_TO_PRV_DS_F4;
  LazyHwFence mPRV_DS_F1_TO_PRV_DS_VBI;
  LazyHwFence mPRV_DS_LAST_TO_DIP_FIRST;
  LazyHwFence mPRV_DS_VBI_TO_DIP_FIRST;
  LazyHwFence mHW_MMAP_TO_WT_FIRST;
  LazyHwFence mHW_MMAP_TO_WT_F0;
  LazyHwFence mCONF_LAST_TO_DIP_FIRST;
  LazyHwFence mWT_LAST_TO_DIP_FIRST;
  LazyHwFence mNRX_TO_DIP_F0;
  LazyHwFence mDIP_F1_TO_DIP_F0;
  LazyHwFence mWT_F0_TO_DIP_F0;
  LazyHwFence mDIP_F0_TO_PMDP;
  LazyHwFence mDIP_F0_TO_INK_PQDIP;

  LazyHwFence mME_M1_TO_NEXT_ME_M0_N;
  LazyHwFence mME_M1_TO_NEXT_ME_M0_W;
  LazyHwFence mDIP_F0_TO_NEXT_CUR_DS_N;  // SMVR ring buffer
  LazyHwFence mDIP_F0_TO_NEXT_CUR_DS_W;  // SMVR ring buffer
  LazyHwFence mDIP_F1_TO_NEXT_PRV_DS_F1_N;
  LazyHwFence mDIP_F1_TO_NEXT_PRV_DS_F1_W;
  LazyHwFence mDIP_F1_TO_NEXT_PFT_ME_IN_N;  // PFT flow
  LazyHwFence mDIP_F1_TO_NEXT_PFT_ME_IN_W;  // PFT flow

  LazyHwFence mDIP_F1_TO_NEXT_WT_FIRST_N;
  LazyHwFence mDIP_F1_TO_NEXT_WT_FIRST_W;
  LazyHwFence mDIP_F0_TO_NEXT_WT_F0_N;
  LazyHwFence mDIP_F0_TO_NEXT_WT_F0_W;

  LazyFenceList mvDIP_F1_TO_NEXT_PRV_DS_F1;

  LazyFenceList mDIP_F0_CATCH;

  GpFenceTable mGpNotify;
  GpFenceTable mGpWait;
};

class WPEInfo {
 public:
  enum WPE_HW {
    WPE_EIS = 0,
    WPE_TNR,
    WPE_LITE,
    WPE_INVALID,
  };

  enum WPE_TYPE {
    WPE_WARPMAP = 0,
    WPE_MOTIONMAP,
    WPE_UNKNOWNMAP,
  };

 public:
  WPE_HW mHw = WPE_INVALID;
  WPE_TYPE mType = WPE_UNKNOWNMAP;

  WPEInfo() {}
  explicit WPEInfo(WPE_TYPE wpeType)
    : mType(wpeType)
    {}

 public:
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%s WPEInfo WPE_HW=%u WPE_TYPE=%u",
              prefix ? prefix : "", mHw, mType);
  }
};

using WPEInfos = std::list<WPEInfo>;

class PEU_HwInfo {
 public:
  PEU_HwInfo() {}

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%s HWInfo ",
              prefix ? prefix : "");
    if (mTRInfo.isValid())
      mTRInfo.print(log);
    for (auto& info : mWPEInfos) {
      info.print(log);
    }
  }

 public:
  TRInfo mTRInfo;
  WPEInfos mWPEInfos;
};

class HwSelector {
 public:
  enum class SUB_STAGE {
    SW_WPE_W0,
    SW_WPE_W1,
    UNKNOWN,
  };

  class Config {
   public:
    Config() {}
    template <typename Log>
    void print(Log& log, const char* prefix = NULL) const {
      log.print("%s HwSelector Config: InMode=%s, "
                "ApuDirectCoupleUseLtr=%d, PreProcUseLtr=%d",
                prefix ? prefix : "", toName(mInMode),
                mApuDirectCoupleUseLtr, mPreProcUseLtr);
      mPlatInfo.print(log);
    }
   public:
    MCNR::PlatInfo mPlatInfo;
    MCNR::InMode mInMode = MCNR::InMode::UNKNOWN;
    bool mApuDirectCoupleUseLtr = false;
    bool mPreProcUseLtr = false;
  };

  class WPEParam {
   public:
    WPEParam() {}
    WPEParam(WPEInfo::WPE_TYPE wpeType, SUB_STAGE subStage)
      : mType(wpeType),
        mSubStage(subStage)
        {}
   public:
    WPEInfo::WPE_TYPE mType = WPEInfo::WPE_UNKNOWNMAP;
    SUB_STAGE mSubStage = SUB_STAGE::UNKNOWN;
  };

  class TRAWParam {
   public:
    TRAWParam() {}
    explicit TRAWParam(bool needTncs, bool ufoIn)
      : mNeedTncs(needTncs)
      , mUfoIn(ufoIn)
        {}
   public:
    bool mNeedTncs = false;
    bool mUfoIn = false;
  };

 public:
  HwSelector();
  ~HwSelector();
  void init(const Config& cfg);

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%s HwSelector ",
              prefix ? prefix : "");
    mCfg.print(log);
  }

  using WPE_HW = WPEInfo::WPE_HW;

  WPE_HW getHwTypeWPE(PEU_Stage stage, const WPEParam& param) const;
  WPE_HW getHwTypeWPE_71(PEU_Stage stage, const WPEParam& param) const;
  WPE_HW getHwTypeWPE_7S(PEU_Stage stage, const WPEParam& param) const;
  WPE_HW getHwTypeWPE_7SP(PEU_Stage stage, const WPEParam& param) const;
  WPE_HW getHwTypeWPE_7SP_L(PEU_Stage stage, const WPEParam& param) const;
  MCNR::TRType getHwTypeTRAW(PEU_Stage stage, const TRAWParam& param) const;
  MCNR::TRType getHwTypeTRAW_71(PEU_Stage stage, const TRAWParam& param) const;
  MCNR::TRType getHwTypeTRAW_7S(PEU_Stage stage, const TRAWParam& param) const;
  MCNR::TRType getHwTypeTRAW_7SP(PEU_Stage stage, const TRAWParam& param) const;
  MCNR::TRType getHwTypeTRAW_7SP_L(PEU_Stage stage,
                                   const TRAWParam& param) const;

 private:
  Config mCfg;
};

class PEU;

class PortSelector {
 public:
  struct Config {
    template <typename Log>
    void print(Log& log, const char* prefix = NULL) const {
      log.print("%s PortSelector Config: Isp=%s, InWarp=%u",
        prefix ? prefix : "", MCNR::toName(mIspVer), mInWarp);
    }

    MCNR::ISPVer mIspVer;
    MBOOL mInWarp;
  };
  struct ME_T {
    // input
    BPSrcImg mTuningA;
    BPSrcImg mTuningB;
    BPSrcImg mC0;
    BPSrcImg mC1;
    BPSrcImg mP0;
    BPSrcImg mP1;
    BPSrcImg mMV0PI;
    BPSrcImg mMV1PI;
    BPSrcImg mMM_MILI;
    BPSrcImg mFSTI;
    BPSrcImg mMM_FSTI;
    BPSrcImg mMV0I;
    BPSrcImg mMV1I;
    BPSrcImg mFMB0I;
    BPSrcImg mFMB1I;
    // output
    BPSrcImg mCONFO;
    BPSrcImg mMMAPO;
    BPSrcImg mFSTO;
    BPSrcImg mMV0O;
    BPSrcImg mMV1O;
    BPSrcImg mFMB0O;
    BPSrcImg mFMB1O;
  };

  void init(const Config& cfg);

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%s PortSelector ", prefix ? prefix : "");
    mConfig.print(log);
  }

  void fillME_HW(PEU& peu, const ME_T& me) const;

 private:
  void fillME_HW_7S(PEU& peu, const ME_T& me) const;
  void fillME_HW_7S_M0(PEU& peu, const ME_T& me) const;
  void fillME_HW_7S_M1(PEU& peu, const ME_T& me) const;
  void fillME_HW_7S_M2(PEU& peu, const ME_T& me) const;
  void fillME_HW_7S_M3(PEU& peu, const ME_T& me) const;

 private:
  Config mConfig;
};

struct GyroInfo {
  MSize mSize;
  MUINT64 mTimestamp = 0;
};

struct AIColorStatuses {
  AIColorStatus mPrev = AIColorStatus::DUMMY;
  AIColorStatus mCurr = AIColorStatus::DUMMY;
};

using BPSrcMeta = BPSrcBasic<IMetadataPtr>;
using BPDstMeta = BPDstBasic<IMetadataPtr, BPSrcMeta>;

using BPSrcGyroInfo = BPSrcBasic<std::shared_ptr<GyroInfo>>;
using BPDstGyroInfo = BPDstBasic<std::shared_ptr<GyroInfo>, BPSrcGyroInfo>;

#pragma push_macro("MAKE_SRC")
#pragma push_macro("MAKE_SRC_MCNRARRAY")
#pragma push_macro("MAKE_SRC_SET_MAIN")
#pragma push_macro("MAKE_SRC_SET_MAIN_MCNRARRAY")
#pragma push_macro("MAKE_SRC_CLEAR")
#pragma push_macro("MAKE_SRC_MCNRARRAY_CLEAR")
#pragma push_macro("MAKE_SRC_RESET")
#pragma push_macro("MAKE_SRC_MCNRARRAY_RESET")
#pragma push_macro("PRINTSRCLINKS")
#pragma push_macro("PRINTMETASRCLINKS")
#pragma push_macro("PRINTSRCLINKS_ARRAY")
#pragma push_macro("MAKE_BOARD_META_SRC")
#pragma push_macro("MAKE_BOARD_IMG_SRC")
#pragma push_macro("MAKE_BOARD_SYNC_SRC")
#pragma push_macro("MAKE_BOARD_OTHER_SRC")
#pragma push_macro("MAKE_BOARD_GPFENCE_SRC")
#pragma push_macro("MAKE_BOARD_FENCE_SRC")
#pragma push_macro("MAKE_BOARD_META_OUT_SRC")
#pragma push_macro("MAKE_BOARD_IMG_OUT_SRC")
#pragma push_macro("MAKE_BOARD_SRC_MCNRARRAY")
#define MAKE_SRC(name, type) type name;
#define MAKE_SRC_MCNRARRAY(name, type, mcnr_array) mcnr_array<type> name;
#define MAKE_SRC_SET_MAIN(name, _unused) name.setAsRootSrc();
#define MAKE_SRC_SET_MAIN_MCNRARRAY(name, type, _unused) \
  for (type& item : name) { item.setAsRootSrc(); }
#define MAKE_SRC_CLEAR(name, _unused) name.clearSrcData();
#define MAKE_SRC_MCNRARRAY_CLEAR(name, type, _unused) \
  for (type& item : name) { item.clearSrcData(); }
#define MAKE_SRC_RESET(name, _unused) name.reset();
#define MAKE_SRC_MCNRARRAY_RESET(name, type, _unused) \
  for (type& item : name) { item.reset(); }
#define PRINTSRCLINKS(name, _unused) \
  name.printLinks(log, #name);
#define PRINTMETASRCLINKS(name, _unused) \
  name.printMetaLinks(log, #name);
#define PRINTSRCLINKS_ARRAY(name, type, _unused) \
  for (int i = 0; i < name.size(); i++) {        \
    name[i].printLinks(log, #name, i);           \
  }

#define MAKE_BOARD_META_SRC(MakeSrc)            \
  MakeSrc(mAppInMeta,                BPSrcMeta) \
  MakeSrc(mHalInMeta,                BPSrcMeta) \
  MakeSrc(mAppOutMeta,               BPSrcMeta) \
  MakeSrc(mHalOutMeta,               BPSrcMeta) \

#define MAKE_BOARD_IMG_SRC(MakeSrc)             \
  MakeSrc(mP1_F0,                    BPSrcImg)  \
  MakeSrc(mP1_F1,                    BPSrcImg)  \
  MakeSrc(mP1_ME,                    BPSrcImg)  \
  MakeSrc(mAISEGMAP,                 BPSrcImg)  \
  MakeSrc(mWMP_F0,                   BPSrcImg)  \
  MakeSrc(mWMP_F1,                   BPSrcImg)  \
  MakeSrc(mWMP_ME,                   BPSrcImg)  \
  MakeSrc(mWMP_AISEG,                BPSrcImg)  \
                                                \
  MakeSrc(mLOOP_WMP_F0,              BPSrcImg)  \
  MakeSrc(mLOOP_ME_L0,               BPSrcImg)  \
  MakeSrc(mLOOP_ME_L1,               BPSrcImg)  \
  MakeSrc(mLOOP_TNR_SO,              BPSrcImg)  \
  MakeSrc(mLOOP_IMG4O_F0,            BPSrcImg)  \
  MakeSrc(mLOOP_IMG4O_F1,            BPSrcImg)  \
  MakeSrc(mLOOP_NRX_F1_IN,           BPSrcImg)  \
  MakeSrc(mLOOP_CSMCSO_F1,           BPSrcImg)  \
                                                \
  MakeSrc(mLOOP_FWME_A_FST,          BPSrcImg)  \
  MakeSrc(mLOOP_MM_FST,              BPSrcImg)  \
  MakeSrc(mLOOP_ME_A_MV0,            BPSrcImg)  \
  MakeSrc(mLOOP_ME_A_MV1,            BPSrcImg)  \
                                                \
  MakeSrc(mLOOP_ME_B_MV0,            BPSrcImg)  \
  MakeSrc(mLOOP_ME_B_MV1,            BPSrcImg)  \
                                                \
  MakeSrc(mLOOP_ME_A_FST,            BPSrcImg)  \
  MakeSrc(mLOOP_ME_A_FMB0,           BPSrcImg)  \
  MakeSrc(mLOOP_ME_A_FMB1,           BPSrcImg)  \
                                                \
  MakeSrc(mLOOP_ME_B_FST,            BPSrcImg)  \
  MakeSrc(mLOOP_ME_B_FMB0,           BPSrcImg)  \
  MakeSrc(mLOOP_ME_B_FMB1,           BPSrcImg)  \
                                                \
  MakeSrc(mLOOP_DIP_STT,             BPSrcImg)  \
  MakeSrc(mLOOP_WPE_STT,             BPSrcImg)  \
  MakeSrc(mLOOP_TRAW_STT,            BPSrcImg)  \
                                                \
  MakeSrc(mFWME_A_FST,               BPSrcImg)  \
  MakeSrc(mICGYRO_MIL,               BPSrcImg)  \
  MakeSrc(mICGYRO_MM_FST,            BPSrcImg)  \
  MakeSrc(mICGYRO_FST,               BPSrcImg)  \
                                                \
  MakeSrc(mMM_FST,                   BPSrcImg)  \
  MakeSrc(mMM_MIL,                   BPSrcImg)  \
                                                \
  MakeSrc(mME_GYRO,                  BPSrcImg)  \
  MakeSrc(mME_EIS_MV,                BPSrcImg)  \
  MakeSrc(mME_L0,                    BPSrcImg)  \
  MakeSrc(mME_L1,                    BPSrcImg)  \
  MakeSrc(mME_A_MV0,                 BPSrcImg)  \
  MakeSrc(mME_A_MV1,                 BPSrcImg)  \
                                                \
  MakeSrc(mME_A_FST,                 BPSrcImg)  \
  MakeSrc(mME_A_FMB0,                BPSrcImg)  \
  MakeSrc(mME_A_FMB1,                BPSrcImg)  \
                                                \
  MakeSrc(mME_B_MV0,                 BPSrcImg)  \
  MakeSrc(mME_B_MV1,                 BPSrcImg)  \
                                                \
  MakeSrc(mME_B_FST,                 BPSrcImg)  \
  MakeSrc(mME_B_FMB0,                BPSrcImg)  \
  MakeSrc(mME_B_FMB1,                BPSrcImg)  \
                                                \
  MakeSrc(mDIP_CSMCSI_F1,            BPSrcImg)  \
  MakeSrc(mDIP_CSMCSO_F1,            BPSrcImg)  \
                                                \
  MakeSrc(mME_CONF,                  BPSrcImg)  \
  MakeSrc(mME_CONF_INK,              BPSrcImg)  \
  MakeSrc(mME_MMAP0_HACK,            BPSrcImg)  \
                                                \
  MakeSrc(mDIP_IMG4O_F0,             BPSrcImg)  \
  MakeSrc(mDIP_IMG4O_F1,             BPSrcImg)  \
  MakeSrc(mIDI,                      BPSrcImg)  \
  MakeSrc(mIDI2_RECI,                BPSrcImg)  \
  MakeSrc(mDIP_PFT_IMG2O_F1,         BPSrcImg)  \
  MakeSrc(mDIP_RECI_D2_F0,           BPSrcImg)  \
  MakeSrc(mDIP_RECI_D3_F0,           BPSrcImg)  \
                                                \
  MakeSrc(mP1_STT,                   BPSrcImg)  \
  MakeSrc(mTRAW_STT,                 BPSrcImg)  \
                                                \
  MakeSrc(mTR_ME_TUN,                BPSrcImg)  \
  MakeSrc(mPREPROC_TR_TUN,           BPSrcImg)  \
  MakeSrc(mWPE_ME_L0_TUN,            BPSrcImg)  \
  MakeSrc(mTR_ME_L1_TUN,             BPSrcImg)  \
  MakeSrc(mPFT_ME_L1_TUN,            BPSrcImg)  \
  MakeSrc(mME_A_TUN,                 BPSrcImg)  \
  MakeSrc(mFWMM_TUN,                 BPSrcImg)  \
  MakeSrc(mME_B_TUN,                 BPSrcImg)  \
  MakeSrc(mTR_HWMVP_TUN,             BPSrcImg)  \
  MakeSrc(mLTR_VBI_TUN,              BPSrcImg)  \
  MakeSrc(mWPE_W_TUN,                BPSrcImg)  \
  MakeSrc(mWPE_AISEG_TUN,            BPSrcImg)  \
  MakeSrc(mDIP_B1_TUN,               BPSrcImg)  \
  MakeSrc(mPMDP_TUN,                 BPSrcImg)  \
  MakeSrc(mPQDIP_TUN,                BPSrcImg)  \
                                                \
  MakeSrc(mSW_HIST,                  BPSrcImg)  \
                                                \
  MakeSrc(mBMP_F0,                   BPSrcImg)  \
  MakeSrc(mBMP_F1,                   BPSrcImg)  \
  MakeSrc(mDIP_CNRO_F1,              BPSrcImg)  \
  MakeSrc(mDIP_CNRO_F0,              BPSrcImg)  \
  MakeSrc(mDIP_BOKMO_F1,             BPSrcImg)  \
  MakeSrc(mDIP_BOKMO_F0,             BPSrcImg)  \

#define MAKE_BOARD_SYNC_SRC(MakeSrc)              \
  MakeSrc(mLOOP_DIP_F1_SYNC_NOTIFY,    BPSrcSync) \
                                                  \
  MakeSrc(mDIP_F1_SYNC_NOTIFY,         BPSrcSync) \
  MakeSrc(mME_FST_SYNC_NOTIFY,         BPSrcSync) \
  MakeSrc(mMM_FST_SYNC_NOTIFY,         BPSrcSync) \
  MakeSrc(mTRAW_STT_SYNC_NOTIFY,       BPSrcSync) \
  MakeSrc(mWPE_AISEG_SYNC_NOTIFY,      BPSrcSync) \
  MakeSrc(mAICOLOR_CSMCSO_SYNC_NOTIFY, BPSrcSync) \
                                                  \
  MakeSrc(mFWME_A_FST_SYNC_NOTIFY,     BPSrcSync) \
  MakeSrc(mFWME_A_FMB0_SYNC_NOTIFY,    BPSrcSync) \
  MakeSrc(mFWME_A_FMB1_SYNC_NOTIFY,    BPSrcSync) \
  MakeSrc(mME_M0_SYNC_NOTIFY,          BPSrcSync) \
  MakeSrc(mME_M0_FRAME_DONE_NOTIFY,    BPSrcSync) \
  MakeSrc(mME_MMAP_SYNC_NOTIFY,        BPSrcSync) \
  MakeSrc(mME_MVP_SYNC_NOTIFY,         BPSrcSync) \
  MakeSrc(mDIP_TUN_SYNC_NOTIFY,        BPSrcSync) \
                                                  \
  MakeSrc(mDIP_F1_SYNC_WAIT,           BPSrcSync) \
  MakeSrc(mME_FST_SYNC_WAIT,           BPSrcSync) \
  MakeSrc(mMM_FST_SYNC_WAIT,           BPSrcSync) \
  MakeSrc(mWPE_AISEG_SYNC_WAIT,        BPSrcSync) \
  MakeSrc(mAICOLOR_CSMCSO_SYNC_WAIT,   BPSrcSync) \
  MakeSrc(mTRAW_STT_SYNC_WAIT,         BPSrcSync) \
  MakeSrc(mFWME_A_FST_SYNC_WAIT,       BPSrcSync) \
  MakeSrc(mME_M0_SYNC_WAIT,            BPSrcSync) \
  MakeSrc(mME_M0_FRAME_DONE_WAIT,      BPSrcSync) \
  MakeSrc(mME_MMAP_SYNC_WAIT,          BPSrcSync) \
  MakeSrc(mME_MVP_SYNC_WAIT,           BPSrcSync) \
  MakeSrc(mDIP_TUN_SYNC_WAIT,          BPSrcSync) \
                                                  \
  MakeSrc(mDIP_F1_SYNC_CONSUME,        BPSrcSync) \
  MakeSrc(mDIP_F1_SYNC_PRODUCE,        BPSrcSync) \
  MakeSrc(mDIP_F1_SYNC_ENQUE,          BPSrcSync) \
                                                  \
  MakeSrc(mWMP_F1_SYNC_NOTIFY,         BPSrcSync) \
  MakeSrc(mWMP_ME_SYNC_NOTIFY,         BPSrcSync) \
  MakeSrc(mWMP_F1_SYNC_WAIT,           BPSrcSync) \
  MakeSrc(mWMP_ME_SYNC_WAIT,           BPSrcSync) \
  MakeSrc(mWMP_AISEG_SYNC_NOTIFY,      BPSrcSync) \
  MakeSrc(mWMP_AISEG_SYNC_WAIT,        BPSrcSync) \
                                                  \
  MakeSrc(mHWME_A_SYNC_CB,             BPSrcSync) \
  MakeSrc(mHWME_B_SYNC_CB,             BPSrcSync) \
  MakeSrc(mDSCur_SYNC_CB,              BPSrcSync) \
                                                  \
  MakeSrc(mTRAW_STT_SYNC,              BPSrcSync) \
  MakeSrc(mTRAW_EARLY_CB,              BPSrcSync) \
  MakeSrc(mME_FST_SYNC,                BPSrcSync) \
  MakeSrc(mME_FST_EARLY_CB,            BPSrcSync) \
                                                  \
  MakeSrc(mME_DUMP_NOTIFY,             BPSrcSync) \
  MakeSrc(mME_DUMP_WAIT,               BPSrcSync) \
  MakeSrc(mDS_DUMP_NOTIFY,             BPSrcSync) \
  MakeSrc(mDS_DUMP_WAIT,               BPSrcSync) \
                                                  \
  MakeSrc(mP2A_W_ENQ_DONE,             BPSrcSync) \
  MakeSrc(mME_W_ENQ_DONE,              BPSrcSync) \
  MakeSrc(mDS_W_ENQ_DONE,              BPSrcSync) \
  MakeSrc(mDIP_W_ENQ_DONE,             BPSrcSync) \
  MakeSrc(mP2A_N_ENQ_DONE,             BPSrcSync) \
  MakeSrc(mME_N_ENQ_DONE,              BPSrcSync) \
  MakeSrc(mDS_N_ENQ_DONE,              BPSrcSync) \
  MakeSrc(mDIP_N_ENQ_DONE,             BPSrcSync) \
                                                  \
  MakeSrc(mDS_W_ME_ENQ,                BPSrcSync) \
  MakeSrc(mDIP_W_DS_ENQ,               BPSrcSync) \
  MakeSrc(mME_W_DIP_ENQ,               BPSrcSync) \
  MakeSrc(mME_W_DS_ENQ,                BPSrcSync) \
  MakeSrc(mME_N_DS_ENQ,                BPSrcSync) \
  MakeSrc(mDS_N_DIP_ENQ,               BPSrcSync) \
  MakeSrc(mDIP_N_ME_ENQ,               BPSrcSync) \
  MakeSrc(mDS_N_ME_ENQ,                BPSrcSync) \
                                                  \
  MakeSrc(mDsEnqNotify,                BPSrcSync) \
  MakeSrc(mDsEnqWait,                  BPSrcSync) \
  MakeSrc(mDsEnqWaitPreDIP,            BPSrcSync) \
  MakeSrc(mDIPEnqNotify,               BPSrcSync) \
  MakeSrc(mDIPEnqWaitBlurmap,          BPSrcSync) \
  MakeSrc(mMEEnqWaitDepth,             BPSrcSync) \

#define MAKE_BOARD_OTHER_SRC(MakeSrc)           \
  MakeSrc(mME_GYRO_INFO,  BPSrcGyroInfo)        \

#define MAKE_BOARD_SRC_MCNRARRAY(MakeSrc)                  \
  MakeSrc(mLOOP_TNR_WO_FN, BPSrcImg,     MCNR::MCNR_ARRAY) \
                                                           \
  MakeSrc(mME_MMAPs, BPSrcImg,           MCNR::MMAP_ARRAY) \
                                                           \
  MakeSrc(mDIP_IMGI_FN, BPSrcImg,        MCNR::MCNR_ARRAY) \
  MakeSrc(mDIP_VIPI_FN, BPSrcImg,        MCNR::MCNR_ARRAY) \
  MakeSrc(mDIP_VBI_FN, BPSrcImg,         MCNR::MCNR_ARRAY) \
                                                           \
  MakeSrc(mTNR_CI_FN, BPSrcImg,          MCNR::MCNR_ARRAY) \
  MakeSrc(mTNR_WI_FN, BPSrcImg,          MCNR::MCNR_ARRAY) \
  MakeSrc(mTNR_WO_FN, BPSrcImg,          MCNR::MCNR_ARRAY) \
  MakeSrc(mTNR_MO_FN, BPSrcImg,          MCNR::MCNR_ARRAY) \
  MakeSrc(mTNR_SO_FN, BPSrcImg,          MCNR::MCNR_ARRAY) \
  MakeSrc(mDIP_IMG2O_FN, BPSrcImg,       MCNR::MCNR_ARRAY) \
  MakeSrc(mDIP_IMG3O_FN, BPSrcImg,       MCNR::MCNR_ARRAY) \
                                                           \
  MakeSrc(mTR_DS_CURR_TUN_FN, BPSrcImg,  MCNR::MCNR_ARRAY) \
  MakeSrc(mLTR_DS_PREV_TUN_FN, BPSrcImg, MCNR::MCNR_ARRAY) \
  MakeSrc(mLTR_CONF_TUN_FN, BPSrcImg,    MCNR::MCNR_ARRAY) \
  MakeSrc(mDIP_TUN_FN, BPSrcImg,         MCNR::MCNR_ARRAY) \

#define MAKE_BOARD_GPFENCE_SRC(MakeSrc)              \
  MakeSrc(mDIP_F1_A_TO_DIP_FIRST_B,      BPSrcFence) \
  MakeSrc(mDIP_F1_B_TO_DIP_F0_A,         BPSrcFence) \
  MakeSrc(mDIP_F0_A_TO_DIP_F0_B,         BPSrcFence) \
  MakeSrc(mDIP_F0_B_TO_NEXT_DIP_FIRST_A, BPSrcFence) \

#define MAKE_BOARD_FENCE_SRC(MakeSrc)                  \
  MakeSrc(mvDIP_F1_TO_NEXT_PRV_DS_F1,  BPSrcFenceList) \
  MakeSrc(mDIP_F0_CATCH,               BPSrcFenceList) \
                                                       \
  MakeSrc(mGpNotify,                   GpBPFenceTable) \
  MakeSrc(mGpWait,                     GpBPFenceTable) \
                                                       \
  MakeSrc(mDIPNotifyEarlyWarpEnq_P,        BPSrcFence) \
  MakeSrc(mDIPNotifyEarlyWarpEnq_R,        BPSrcFence) \
                                                       \
  MakeSrc(mTR_TO_ME_IN,                    BPSrcFence) \
  MakeSrc(mTR_TO_mCUR_DS_F1,               BPSrcFence) \
  MakeSrc(mME_L0_TO_ME_L1,                 BPSrcFence) \
  MakeSrc(mME_L1_TO_ME_M0,                 BPSrcFence) \
  MakeSrc(mME_L1_TO_ME_M2,                 BPSrcFence) \
  MakeSrc(mME_L1_TO_ME_M3,                 BPSrcFence) \
  MakeSrc(mPFT_ME_L1_TO_ME_M0,             BPSrcFence) \
  MakeSrc(mPFT_ME_L1_TO_ME_M3,             BPSrcFence) \
  MakeSrc(mME_M0_TO_ME_M1,                 BPSrcFence) \
  MakeSrc(mME_L1_TO_CUR_DS_F1,             BPSrcFence) \
  MakeSrc(mCUR_DS_F1_TO_PRV_DS_F1,         BPSrcFence) \
  MakeSrc(mCUR_DS_F1_TO_CUR_DS_F4,         BPSrcFence) \
  MakeSrc(mCUR_DS_LAST_TO_DIP_FIRST,       BPSrcFence) \
  MakeSrc(mME_M1_TO_PRV_DS_F1,             BPSrcFence) \
  MakeSrc(mME_M1_TO_HW_MMAP,               BPSrcFence) \
  MakeSrc(mME_M1_TO_CONF_FIRST,            BPSrcFence) \
  MakeSrc(mME_M2_TO_PRV_DS_F1,             BPSrcFence) \
  MakeSrc(mME_M2_TO_HW_MMAP,               BPSrcFence) \
  MakeSrc(mME_M3_TO_PRV_DS_F1,             BPSrcFence) \
  MakeSrc(mME_M3_TO_HW_MMAP,               BPSrcFence) \
  MakeSrc(mME_M3_TO_CONF_FIRST,            BPSrcFence) \
                                                       \
  MakeSrc(mPRV_DS_F1_TO_PRV_DS_F4,         BPSrcFence) \
  MakeSrc(mPRV_DS_F1_TO_PRV_DS_VBI,        BPSrcFence) \
  MakeSrc(mPRV_DS_LAST_TO_DIP_FIRST,       BPSrcFence) \
  MakeSrc(mPRV_DS_VBI_TO_DIP_FIRST,        BPSrcFence) \
  MakeSrc(mHW_MMAP_TO_WT_FIRST,            BPSrcFence) \
  MakeSrc(mHW_MMAP_TO_WT_F0,               BPSrcFence) \
  MakeSrc(mCONF_LAST_TO_DIP_FIRST,         BPSrcFence) \
  MakeSrc(mWT_LAST_TO_DIP_FIRST,           BPSrcFence) \
  MakeSrc(mNRX_TO_DIP_F0,                  BPSrcFence) \
  MakeSrc(mDIP_F1_TO_DIP_F0,               BPSrcFence) \
  MakeSrc(mWT_F0_TO_DIP_F0,                BPSrcFence) \
  MakeSrc(mDIP_F0_TO_PMDP,                 BPSrcFence) \
  MakeSrc(mDIP_F0_TO_INK_PQDIP,            BPSrcFence) \
                                                       \
  MakeSrc(mME_M1_TO_NEXT_ME_M0_N,          BPSrcFence) \
  MakeSrc(mME_M1_TO_NEXT_ME_M0_W,          BPSrcFence) \
  MakeSrc(mDIP_F0_TO_NEXT_CUR_DS_N,        BPSrcFence) \
  MakeSrc(mDIP_F0_TO_NEXT_CUR_DS_W,        BPSrcFence) \
  MakeSrc(mDIP_F1_TO_NEXT_PRV_DS_F1_N,     BPSrcFence) \
  MakeSrc(mDIP_F1_TO_NEXT_PRV_DS_F1_W,     BPSrcFence) \
  MakeSrc(mDIP_F1_TO_NEXT_PFT_ME_IN_N,     BPSrcFence) \
  MakeSrc(mDIP_F1_TO_NEXT_PFT_ME_IN_W,     BPSrcFence) \
                                                       \
  MakeSrc(mDIP_F1_TO_NEXT_WT_FIRST_N,      BPSrcFence) \
  MakeSrc(mDIP_F1_TO_NEXT_WT_FIRST_W,      BPSrcFence) \
  MakeSrc(mDIP_F0_TO_NEXT_WT_F0_N,         BPSrcFence) \
  MakeSrc(mDIP_F0_TO_NEXT_WT_F0_W,         BPSrcFence) \

#define MAKE_BOARD_GPSYNC_SRC(MakeSrc)  \
  MakeSrc(mME_WAIT,          BPSrcSync) \
  MakeSrc(mME_ENQ_NOTIFY,    BPSrcSync) \
  MakeSrc(mDIP_WAIT,         BPSrcSync) \
  MakeSrc(mDIP_ENQ_NOTIFY,   BPSrcSync) \
  MakeSrc(mDS_WAIT,          BPSrcSync) \
  MakeSrc(mDS_ENQ_NOTIFY,    BPSrcSync) \
  MakeSrc(mDS_R2_WAIT,       BPSrcSync) \
  MakeSrc(mDS_R2_ENQ_NOTIFY, BPSrcSync) \
  MakeSrc(mDS_T_ME_WAIT,     BPSrcSync) \
  MakeSrc(mDS_T_ME_NOTIFY,   BPSrcSync) \
  MakeSrc(mME_T_DS_WAIT,     BPSrcSync) \
  MakeSrc(mME_T_DS_NOTIFY,   BPSrcSync) \

# define MAKE_BOARD_META_OUT_SRC(MakeSrc) \
  MakeSrc(mAppOut,             BPSrcMeta) \
  MakeSrc(mExAppOut,           BPSrcMeta) \
  MakeSrc(mHalOut,             BPSrcMeta) \

# define MAKE_BOARD_IMG_OUT_SRC(MakeSrc) \
  MakeSrc(mIMG2O,              BPSrcImg) \
  MakeSrc(mIMG3O,              BPSrcImg) \
  MakeSrc(mWDMAO,              BPSrcImg) \
  MakeSrc(mWROTO,              BPSrcImg) \
  MakeSrc(mMMAPO,              BPSrcImg) \
  MakeSrc(mCONFO,              BPSrcImg) \

struct GpBPFenceTable {
  // Cross group sync
  MAKE_BOARD_GPFENCE_SRC(MAKE_SRC);
  void setAsRootSrc() {
    MAKE_BOARD_GPFENCE_SRC(MAKE_SRC_SET_MAIN);
  }
  void clearSrcData() {
    MAKE_BOARD_GPFENCE_SRC(MAKE_SRC_CLEAR);
  }
  void reset() {
    MAKE_BOARD_GPFENCE_SRC(MAKE_SRC_RESET);
  }
  template <typename Log>
  void printLinks(Log& log, [[maybe_unused]] const char* Username = nullptr) {
    MAKE_BOARD_GPFENCE_SRC(PRINTSRCLINKS);
  }
};

struct BPFenceTable {
  struct SkipInfo {
    int numPrvDsRun;
    int numCurDsRun;
    int numConfTR;
    int needVbi;
    int needTNR;
    bool needWt1;
    bool needWt0;
  };

  SkipInfo mSkipInfo;

  MAKE_BOARD_FENCE_SRC(MAKE_SRC);
  void setAsRootSrc() {
    MAKE_BOARD_FENCE_SRC(MAKE_SRC_SET_MAIN);
  }
  void clearSrcData() {
    MAKE_BOARD_FENCE_SRC(MAKE_SRC_CLEAR);
  }
  void reset() {
    MAKE_BOARD_FENCE_SRC(MAKE_SRC_RESET);
  }
  template <typename Log>
  void printLinks(Log& log, [[maybe_unused]] const char* Username = nullptr) {
    MAKE_BOARD_FENCE_SRC(PRINTSRCLINKS);
  }
};

struct GpBPSyncTable {
  MAKE_BOARD_GPSYNC_SRC(MAKE_SRC);
  void setAsRootSrc() {
    MAKE_BOARD_GPSYNC_SRC(MAKE_SRC_SET_MAIN);
  }
  void clearSrcData() {
    MAKE_BOARD_GPSYNC_SRC(MAKE_SRC_CLEAR);
  }
  void reset() {
    MAKE_BOARD_GPSYNC_SRC(MAKE_SRC_RESET);
  }
  template <typename Log>
  void printLinks(Log& log, [[maybe_unused]] const char* Username = nullptr) {
    MAKE_BOARD_GPSYNC_SRC(PRINTSRCLINKS);
  }
};

struct BPOutMap {
  struct META_OUT_T {
    MAKE_BOARD_META_OUT_SRC(MAKE_SRC);
    void setAsRootSrc() {
      MAKE_BOARD_META_OUT_SRC(MAKE_SRC_SET_MAIN);
    }
    void clearSrcData() {
      MAKE_BOARD_META_OUT_SRC(MAKE_SRC_CLEAR);
    }
    void reset() {
      MAKE_BOARD_META_OUT_SRC(MAKE_SRC_RESET);
    }
    template <typename Log>
    void printLinks(Log& log, [[maybe_unused]] const char* Username = nullptr) {
      MAKE_BOARD_META_OUT_SRC(PRINTMETASRCLINKS);
    }
  };
  struct IMG_OUT_T {
    MRect mCropUnion;
    std::vector<BPSrcImg> mPMDPOut;

    MAKE_BOARD_IMG_OUT_SRC(MAKE_SRC);
    void setAsRootSrc() {
      MAKE_BOARD_IMG_OUT_SRC(MAKE_SRC_SET_MAIN);
    }
    void clearSrcData() {
      MAKE_BOARD_IMG_OUT_SRC(MAKE_SRC_CLEAR);
      for (auto& pmdpOut : mPMDPOut) pmdpOut.clearSrcData();
    }
    void reset() {
      MAKE_BOARD_IMG_OUT_SRC(MAKE_SRC_RESET);
      for (auto& pmdpOut : mPMDPOut) pmdpOut.reset();
    }
    template <typename Log>
    void printLinks(Log& log, [[maybe_unused]] const char* Username = nullptr) {
      MAKE_BOARD_IMG_OUT_SRC(PRINTSRCLINKS);
      for (int idx = 0; idx < mPMDPOut.size(); ++idx) {
        mPMDPOut[idx].printLinks(log, "mPMDPOut", idx);
      }
    }
  };

  META_OUT_T mMetaOut;
  IMG_OUT_T mImgOut;

  void setAsRootSrc() {
    mMetaOut.setAsRootSrc();
    mImgOut.setAsRootSrc();
  }

  void clearSrcData() {
    mMetaOut.clearSrcData();
    mImgOut.clearSrcData();
  }
  void reset() {
    mMetaOut.reset();
    mImgOut.reset();
  }
  template <typename Log>
  void printLinks(Log& log, [[maybe_unused]] const char* Username = nullptr) {
    log.print("[printLinks] print BPOutMap +\n");
    mMetaOut.printLinks(log);
    mImgOut.printLinks(log);
    log.print("[printLinks] print BPOutMap -\n");
  }
};

struct PEU_Board {
  bool mResetTNR = false;
  bool mTNROff = false;
  bool mResetTNC = false;
  bool mSS = false;  // Single scale
  bool mAISegEnable = false;
  bool mAIColorEnable = false;
  bool mNeedGenP1F0 = false;
  bool mNeedGenP1F1 = false;
  bool mNeedGenP1ME = false;
  bool mNeedGenF1WMP = false;
  bool mNeedWaitBMP = false;
  bool mNeedGenMEWMP = false;
  bool mNeedGenAISEGWMP = false;
  bool mBypassMEL1 = false;
  bool mNeedPMDP = false;
  bool mNeedPreProc = false;
  bool isBatchFirst = false;
  bool isBatchLast = false;
  bool mSkipTncso = false;
  bool mHasNonUfoOut = false;
  bool mIsRepeating = false;
  Feature::ILog mLog;
  int32_t mBatchIdx = 0;
  AIColorStatuses mAIColorStatus;
  MRect mCropUnion;
  MRect mLoopCropUnion;

  ImgBuffer mDIP_IMG4O_F0_R;
  ImgBuffer mDIP_IMG4O_F0_W;

  MEInfo mMEInfo;
  SttInfo mSttInfo;

  GpBPSyncTable mGpSync;
  BPFenceTable mFence;
  BPOutMap mOUT_T;

  MAKE_BOARD_META_SRC(MAKE_SRC);
  MAKE_BOARD_IMG_SRC(MAKE_SRC);
  MAKE_BOARD_SYNC_SRC(MAKE_SRC);
  MAKE_BOARD_OTHER_SRC(MAKE_SRC);
  MAKE_BOARD_SRC_MCNRARRAY(MAKE_SRC_MCNRARRAY);

  void setAsRootSrc() {
    MAKE_BOARD_META_SRC(MAKE_SRC_SET_MAIN);
    MAKE_BOARD_IMG_SRC(MAKE_SRC_SET_MAIN);
    MAKE_BOARD_SYNC_SRC(MAKE_SRC_SET_MAIN);
    MAKE_BOARD_OTHER_SRC(MAKE_SRC_SET_MAIN);
    MAKE_BOARD_SRC_MCNRARRAY(MAKE_SRC_SET_MAIN_MCNRARRAY);
    mGpSync.setAsRootSrc();
    mFence.setAsRootSrc();
    mOUT_T.setAsRootSrc();
  }

  void clearSrcData() {
    MAKE_BOARD_META_SRC(MAKE_SRC_CLEAR);
    MAKE_BOARD_IMG_SRC(MAKE_SRC_CLEAR);
    MAKE_BOARD_SYNC_SRC(MAKE_SRC_CLEAR);
    MAKE_BOARD_OTHER_SRC(MAKE_SRC_CLEAR);
    MAKE_BOARD_SRC_MCNRARRAY(MAKE_SRC_MCNRARRAY_CLEAR);
    mGpSync.clearSrcData();
    mFence.clearSrcData();
    mOUT_T.clearSrcData();
    mDIP_IMG4O_F0_R = nullptr;
    mDIP_IMG4O_F0_W = nullptr;
  }

  void reset() {
    MAKE_BOARD_META_SRC(MAKE_SRC_RESET);
    MAKE_BOARD_IMG_SRC(MAKE_SRC_RESET);
    MAKE_BOARD_SYNC_SRC(MAKE_SRC_RESET);
    MAKE_BOARD_OTHER_SRC(MAKE_SRC_RESET);
    MAKE_BOARD_SRC_MCNRARRAY(MAKE_SRC_MCNRARRAY_RESET);
    mGpSync.reset();
    mFence.reset();
    mOUT_T.reset();
  }

  template <typename Log>
  void printLinks(Log& log) {
    mOUT_T.printLinks(log);
    log.print("[printLinks] print BPMap +\n");
    mGpSync.printLinks(log);
    mFence.printLinks(log);
    MAKE_BOARD_META_SRC(PRINTMETASRCLINKS);
    MAKE_BOARD_IMG_SRC(PRINTSRCLINKS);
    MAKE_BOARD_SYNC_SRC(PRINTSRCLINKS);
    MAKE_BOARD_OTHER_SRC(PRINTSRCLINKS);
    MAKE_BOARD_SRC_MCNRARRAY(PRINTSRCLINKS_ARRAY);
    log.print("[printLinks] print BPMap -\n");
  }
};

#pragma pop_macro("MAKE_SRC")
#pragma pop_macro("MAKE_SRC_MCNRARRAY")
#pragma pop_macro("MAKE_SRC_SET_MAIN")
#pragma pop_macro("MAKE_SRC_SET_MAIN_MCNRARRAY")
#pragma pop_macro("PRINTSRCLINKS")
#pragma pop_macro("PRINTMETASRCLINKS")
#pragma pop_macro("PRINTSRCLINKS_ARRAY")
#pragma pop_macro("MAKE_SRC_MCNRARRAY_CLEAR")
#pragma pop_macro("MAKE_SRC_CLEAR")
#pragma pop_macro("MAKE_SRC_RESET")
#pragma pop_macro("MAKE_SRC_MCNRARRAY_RESET")
#pragma pop_macro("MAKE_BOARD_META_SRC")
#pragma pop_macro("MAKE_BOARD_IMG_SRC")
#pragma pop_macro("MAKE_BOARD_SYNC_SRC")
#pragma pop_macro("MAKE_BOARD_OTHER_SRC")
#pragma pop_macro("MAKE_BOARD_GPFENCE_SRC")
#pragma pop_macro("MAKE_BOARD_FENCE_SRC")
#pragma pop_macro("MAKE_BOARD_META_OUT_SRC")
#pragma pop_macro("MAKE_BOARD_IMG_OUT_SRC")
#pragma pop_macro("MAKE_BOARD_SRC_MCNRARRAY")

#pragma push_macro("MAKE_DST")
#pragma push_macro("MAKE_DST_LINK_IMG")
#pragma push_macro("MAKE_DST_LINK")
#pragma push_macro("MAKE_BOARD_DST_PEU_HWIN")
#pragma push_macro("MAKE_BOARD_DST_PEU_HWOUT")
#pragma push_macro("MAKE_BOARD_DST_PEU_SWIN")
#pragma push_macro("MAKE_BOARD_DST_PEU_SWOUT")
#pragma push_macro("MAKE_BOARD_DST_PEU_WMPIN")
#pragma push_macro("MAKE_BOARD_DST_PEU_WMPOUT")
#pragma push_macro("MAKE_BOARD_DST_PEU_SYSOUT")
#define MAKE_DST(name, type) type name;
#define MAKE_DST_LINK_IMG(name, type)                   \
  if (name.get()) {                                     \
      name.applyLink(name.get()->isOdtBuffer(), #name); \
      /* register to skip mgr */                        \
      bufRel.emplace_back(&(name.get()));               \
  }
#define MAKE_DST_LINK(name, _unused) \
  name.applyLink();

#define MAKE_BOARD_DST_PEU_HWIN(MakeDst)        \
  MakeDst(mME_GYRO_INFO,        BPDstGyroInfo)  \

#define MAKE_BOARD_DST_PEU_HWIN_IMG(MakeDst)    \
  /*common*/                                    \
  MakeDst(mIMGI,                     BPDstImg)  \
  MakeDst(mTuning,                   BPDstImg)  \
  MakeDst(mP1_STT,                   BPDstImg)  \
  /*WPE*/                                       \
  MakeDst(mWPEI,                     BPDstImg)  \
  MakeDst(mVECI,                     BPDstImg)  \
  MakeDst(mVECI_Cost,                BPDstImg)  \
  MakeDst(mWPEI_TNR,                 BPDstImg)  \
  MakeDst(mVECI_TNR,                 BPDstImg)  \
  MakeDst(mVECI_TNR_Cost,            BPDstImg)  \
  /*ME*/                                        \
  MakeDst(mME_C0,                    BPDstImg)  \
  MakeDst(mME_C1,                    BPDstImg)  \
  MakeDst(mME_P0,                    BPDstImg)  \
  MakeDst(mME_P1,                    BPDstImg)  \
  MakeDst(mME_FST_Cost,              BPDstImg)  \
  MakeDst(mME_A_FST,                 BPDstImg)  \
  MakeDst(mME_A_FMB0,                BPDstImg)  \
  MakeDst(mME_A_FMB1,                BPDstImg)  \
                                                \
  MakeDst(mME_A_MV0,                 BPDstImg)  \
  MakeDst(mME_A_MV1,                 BPDstImg)  \
                                                \
  MakeDst(mME_A_MV0_P,               BPDstImg)  \
  MakeDst(mME_A_MV1_P,               BPDstImg)  \
                                                \
  MakeDst(mME_B_MV0_P,               BPDstImg)  \
  MakeDst(mME_B_MV1_P,               BPDstImg)  \
                                                \
  MakeDst(mME_MIL,                   BPDstImg)  \
  MakeDst(mMM_FST,                   BPDstImg)  \
  MakeDst(mME_GYRO,                  BPDstImg)  \
  MakeDst(mICGYRO_MIL,               BPDstImg)  \
  MakeDst(mICGYRO_MM_FST,            BPDstImg)  \
  MakeDst(mFWME_A_FST,               BPDstImg)  \
  /*DIP*/                                       \
  MakeDst(mVIPI,                     BPDstImg)  \
  MakeDst(mRECI,                     BPDstImg)  \
  MakeDst(mRECI_D2,                  BPDstImg)  \
  MakeDst(mRECI_D3,                  BPDstImg)  \
  MakeDst(mTNR_WI,                   BPDstImg)  \
  MakeDst(mTNR_MI,                   BPDstImg)  \
  MakeDst(mTNR_SI,                   BPDstImg)  \
  MakeDst(mTNR_CI,                   BPDstImg)  \
  MakeDst(mTNR_LI,                   BPDstImg)  \
  MakeDst(mTNR_VBI,                  BPDstImg)  \
  MakeDst(mCSMCSI,                   BPDstImg)  \
  MakeDst(mBOKPI,                    BPDstImg)  \
  MakeDst(mBOKMI,                    BPDstImg)  \

#define MAKE_BOARD_DST_PEU_HWOUT(MakeDst)         \
  MakeDst(mHalOutMeta,                 BPDstMeta) \

#define MAKE_BOARD_DST_PEU_HWOUT_IMG(MakeDst)     \
  /*WPE*/                                         \
  MakeDst(mWPEO,                       BPDstImg)  \
  MakeDst(mWPE_MASKO,                  BPDstImg)  \
  MakeDst(mWPEO_TNR,                   BPDstImg)  \
  MakeDst(mWPE_MASKO_TNR,              BPDstImg)  \
  /*TRAW, LTRAW*/                                 \
  MakeDst(mTR_YUV1O,                   BPDstImg)  \
  MakeDst(mTR_YUV2O,                   BPDstImg)  \
  MakeDst(mTR_YUV3O,                   BPDstImg)  \
  MakeDst(mTR_YUV4O,                   BPDstImg)  \
  MakeDst(mTR_YUV5O,                   BPDstImg)  \
  MakeDst(mTR_TIMGO,                   BPDstImg)  \
  MakeDst(mTR_MEO,                     BPDstImg)  \
                                                  \
  MakeDst(mTR_STT,                     BPDstImg)  \
  /*ME*/                                          \
  MakeDst(mME_MV0O,                    BPDstImg)  \
  MakeDst(mME_MV1O,                    BPDstImg)  \
                                                  \
  MakeDst(mME_CONFO,                   BPDstImg)  \
  MakeDst(mME_MMAPO,                   BPDstImg)  \
                                                  \
  MakeDst(mME_FST,                     BPDstImg)  \
  MakeDst(mME_FMB0,                    BPDstImg)  \
  MakeDst(mME_FMB1,                    BPDstImg)  \
                                                  \
  MakeDst(mMM_MIL,                     BPDstImg)  \
  MakeDst(mMM_FST,                     BPDstImg)  \
  /*DIP*/                                         \
  MakeDst(mIMG2O,                      BPDstImg)  \
  MakeDst(mIMG3O,                      BPDstImg)  \
  MakeDst(mIMG4O,                      BPDstImg)  \
  MakeDst(mTNR_WO,                     BPDstImg)  \
  MakeDst(mTNR_MO,                     BPDstImg)  \
  MakeDst(mTNR_SO,                     BPDstImg)  \
  MakeDst(mCSMCSO,                     BPDstImg)  \
  MakeDst(mCNRO,                       BPDstImg)  \
  MakeDst(mBOKMO,                      BPDstImg)  \
  /*PQ_DIP*/                                      \
  MakeDst(mWDMAO,                      BPDstImg)  \
  MakeDst(mWROTO,                      BPDstImg)  \

#define MAKE_BOARD_DST_PEU_SWIN(MakeDst)          \
  MakeDst(mAppInMeta,                  BPDstMeta) \
  MakeDst(mHalInMeta,                  BPDstMeta) \
  MakeDst(mME_GYRO_INFO,          BPDstGyroInfo)  \

#define MAKE_BOARD_DST_PEU_SWIN_IMG(MakeDst)      \
  MakeDst(mP1_STT,                     BPDstImg)  \
  MakeDst(mDIP_STT,                    BPDstImg)  \
  MakeDst(mTR_STT,                     BPDstImg)  \
  MakeDst(mSW_HIST,                    BPDstImg)  \
  MakeDst(mISP_WPE_MAP,                BPDstImg)  \
  MakeDst(mCSMCSI_FW,                  BPDstImg)  \
  MakeDst(mCSMCSI_FW_DUMMY,            BPDstImg)  \
  MakeDst(mCSMCSO_FW,                  BPDstImg)  \
  /*FWME*/                                        \
  MakeDst(mFWME_A_FST_P,               BPDstImg)  \
  MakeDst(mMM_FST_P,                   BPDstImg)  \
  MakeDst(mME_A_FST_P,                 BPDstImg)  \
  MakeDst(mME_B_FST_P,                 BPDstImg)  \
  MakeDst(mEIS_WPE_MAP,                BPDstImg)  \
  MakeDst(mEIS_WPE_MAP_P,              BPDstImg)  \
  /*FWMM*/                                        \
  MakeDst(mME_GYRO,                    BPDstImg)  \
  MakeDst(mME_EIS_MV,                  BPDstImg)  \
                                                  \
  MakeDst(mFWME_A_FST,                 BPDstImg)  \
                                                  \
  MakeDst(mME_A_TUN,                   BPDstImg)  \
                                                  \
  MakeDst(mME_A_FST,                   BPDstImg)  \
  MakeDst(mME_A_FMB0,                  BPDstImg)  \
                                                  \
  MakeDst(mWMRI,                       BPDstImg)  \
  MakeDst(mWMR_SRC_WIN,                BPDstImg)  \
  MakeDst(mWMR_DST_WIN,                BPDstImg)  \
                                                  \
  MakeDst(mP1_F0,                      BPDstImg)  \

#define MAKE_BOARD_DST_PEU_SWOUT(MakeDst)         \
  MakeDst(mAppOutMeta,                 BPDstMeta) \
  MakeDst(mExAppOutMeta,               BPDstMeta) \
  MakeDst(mHalOutMeta,                 BPDstMeta) \

#define MAKE_BOARD_DST_PEU_SWOUT_IMG(MakeDst)     \
  MakeDst(mTuning,                     BPDstImg)  \
  /*FWME*/                                        \
  MakeDst(mFWME_A_FST,                 BPDstImg)  \
  MakeDst(mICGYRO_MV,                  BPDstImg)  \
  MakeDst(mICGYRO_MIL,                 BPDstImg)  \
  MakeDst(mICGYRO_MM_FST,              BPDstImg)  \
  MakeDst(mICGYRO_FST,                 BPDstImg)  \
  /*FWMM*/                                        \
  MakeDst(mFWMM_FST,                   BPDstImg)  \
  MakeDst(mFWMM_MIL,                   BPDstImg)  \
                                                  \
  MakeDst(mWMRO,                       BPDstImg)  \

#define MAKE_BOARD_DST_PEU_WMPIN_IMG(MakeDst)     \
  MakeDst(mWMPI,                       BPDstImg)  \

#define MAKE_BOARD_DST_PEU_WMPOUT_IMG(MakeDst)    \
  MakeDst(mWMP2O,                      BPDstImg)  \
  MakeDst(mWMP3O,                      BPDstImg)  \
  MakeDst(mWMP4O,                      BPDstImg)  \

#define MAKE_BOARD_DST_PEU_SYSOUT(MakeDst)        \
  MakeDst(mGYRO_INFO,             BPDstGyroInfo)  \

#define MAKE_BOARD_DST_PEU_SYSOUT_IMG(MakeDst)    \
  MakeDst(mZERO,                       BPDstImg)  \
  MakeDst(mGYRO,                       BPDstImg)  \

struct PEU_HWIn {
  BPDstSyncList mWait;
  // WPE
  bool mIS_VECI_MMAP = false;
  bool mIS_VECI_TNR_MMAP = false;
  // DIP
  MRect mVIPICrop;

  MAKE_BOARD_DST_PEU_HWIN_IMG(MAKE_DST);
  MAKE_BOARD_DST_PEU_HWIN(MAKE_DST);

  void applyLink(std::vector<LazyImg*>& bufRel) {
    mWait.applyLink();
    MAKE_BOARD_DST_PEU_HWIN_IMG(MAKE_DST_LINK_IMG);
    MAKE_BOARD_DST_PEU_HWIN(MAKE_DST_LINK);
  }

  template <typename Log>
  void printLinkInfo(Log& log, const char* prefix  = NULL) const;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct PEU_HWOut {
  BPDstSyncList mNotify;
  BPDstSyncList mEnqueNotify;
  // TRAW, LTRAW
  DSRatio mTR_YUV1O_Ratio = DSRatio::ANY;
  DSRatio mTR_YUV2O_Ratio = DSRatio::ANY;
  DSRatio mTR_YUV3O_Ratio = DSRatio::ANY;
  DSRatio mTR_YUV4O_Ratio = DSRatio::ANY;
  DSRatio mTR_YUV5O_Ratio = DSRatio::ANY;

  MAKE_BOARD_DST_PEU_HWOUT_IMG(MAKE_DST);
  MAKE_BOARD_DST_PEU_HWOUT(MAKE_DST);

  void applyLink(std::vector<LazyImg*>& bufRel) {
    mNotify.applyLink();
    mEnqueNotify.applyLink();
    MAKE_BOARD_DST_PEU_HWOUT_IMG(MAKE_DST_LINK_IMG);
    MAKE_BOARD_DST_PEU_HWOUT(MAKE_DST_LINK);
  }

  template <typename Log>
  void printLinkInfo(Log& log, const char* prefix  = NULL) const;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct PEU_SWIn {
  BPDstSyncList mWait;

  MSize mWMR_SRC_WOUT_S;
  MSize mWMR_DST_WOUT_S;

  mcam::Dataspace mColorSpace = mcam::Dataspace::UNKNOWN;

  std::list<OutAttr> mOutAttrArray;

  MAKE_BOARD_DST_PEU_SWIN_IMG(MAKE_DST);
  MAKE_BOARD_DST_PEU_SWIN(MAKE_DST);

  void applyLink(std::vector<LazyImg*>& bufRel) {
    mWait.applyLink();
    MAKE_BOARD_DST_PEU_SWIN_IMG(MAKE_DST_LINK_IMG);
    MAKE_BOARD_DST_PEU_SWIN(MAKE_DST_LINK);
  }

  template <typename Log>
  void printLinkInfo(Log& log, const char* prefix  = NULL) const;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct PEU_SWOut {
  BPDstSyncList mNotify;

  MAKE_BOARD_DST_PEU_SWOUT_IMG(MAKE_DST);
  MAKE_BOARD_DST_PEU_SWOUT(MAKE_DST);

  void applyLink(std::vector<LazyImg*>& bufRel) {
    mNotify.applyLink();
    MAKE_BOARD_DST_PEU_SWOUT_IMG(MAKE_DST_LINK_IMG);
    MAKE_BOARD_DST_PEU_SWOUT(MAKE_DST_LINK);
  }

  template <typename Log>
  void printLinkInfo(Log& log, const char* prefix  = NULL) const;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct PEU_WMPIn {
  MAKE_BOARD_DST_PEU_WMPIN_IMG(MAKE_DST);

  void applyLink(std::vector<LazyImg*>& bufRel) {
    MAKE_BOARD_DST_PEU_WMPIN_IMG(MAKE_DST_LINK_IMG);
  }

  template <typename Log>
  void printLinkInfo(Log& log, const char* prefix  = NULL) const;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct PEU_WMPOut {
  MAKE_BOARD_DST_PEU_WMPOUT_IMG(MAKE_DST);

  void applyLink(std::vector<LazyImg*>& bufRel) {
    MAKE_BOARD_DST_PEU_WMPOUT_IMG(MAKE_DST_LINK_IMG);
  }

  template <typename Log>
  void printLinkInfo(Log& log, const char* prefix  = NULL) const;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct PEU_SYSOut {
  MAKE_BOARD_DST_PEU_SYSOUT_IMG(MAKE_DST);
  MAKE_BOARD_DST_PEU_SYSOUT(MAKE_DST);

  void applyLink(std::vector<LazyImg*>& bufRel) {
    MAKE_BOARD_DST_PEU_SYSOUT_IMG(MAKE_DST_LINK_IMG);
    MAKE_BOARD_DST_PEU_SYSOUT(MAKE_DST_LINK);
  }

  template <typename Log>
  void printLinkInfo(Log& log, const char* prefix  = NULL) const;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

class PEU {
 public:
  using Type = PEU_Type;
  using Stage = PEU_Stage;
  using AttrSet = PEU_AttrSet;
  using Attr = AttrSet::Attr;
  using HWIn = PEU_HWIn;
  using HWOut = PEU_HWOut;
  using SWIn = PEU_SWIn;
  using SWOut = PEU_SWOut;
  using WMPIn = PEU_WMPIn;
  using WMPOut = PEU_WMPOut;
  using SYSOut = PEU_SYSOut;
  using HWInfo = PEU_HwInfo;

 public:
  explicit PEU(int32_t batchIdx = 0);
  explicit PEU(Stage stage, int32_t batchIdx = 0);
  void addAttr(const Attr& attr);
  bool hasAttr(const Attr& attr) const;
  bool isSW() const;
  bool isHW() const;
  bool isWMP() const;
  bool isSYS() const;
  void applyLink(std::vector<LazyImg*>& bufRel);

  void setWPEInfo(const WPEInfo& info, const MCNR::PlatInfo& platInfo);
  void setWPEInfo_WT(const WPEInfo& info, const MCNR::PlatInfo& platInfo);
  void setTRInfo(const MCNR::PlatInfo& platInfo);
  WPEInfo::WPE_HW getWpeHw(const WPEInfo& info,
                           const MCNR::PlatInfo& platInfo) const;
  MCNR::TRType getTRType(const MCNR::PlatInfo& platInfo) const;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;

  // use after applyLink
  template <typename Log>
  void printLinkInfo(Log& log, const char* prefix = NULL) const;

 public:
  Stage mStage = Stage::UNKNOWN;
  Type mType = Type::UNKNOWN;
  AttrSet mAttrSet;
  MSize mRealInSize;
  DSInfo mDSInfo;
  HWInfo mHwInfo;
  int32_t mBatchIdx = 0;
  BPDstFenceList mNotifyFences;
  BPDstFenceList mWaitFences;
  BPDstSyncList mFrameDone;
  BPDstSyncList mFrameDoneWait;
  bool mNeedHack = false;

  HWIn mHWIn;
  HWOut mHWOut;
  SWIn mSWIn;
  SWOut mSWOut;
  WMPIn mWMPIn;
  WMPOut mWMPOut;
  SYSOut mSYSOut;
};

#pragma pop_macro("MAKE_DST")
#pragma pop_macro("MAKE_DST_LINK_IMG")
#pragma pop_macro("MAKE_DST_LINK")
#pragma pop_macro("MAKE_BOARD_DST_PEU_HWIN")
#pragma pop_macro("MAKE_BOARD_DST_PEU_HWOUT")
#pragma pop_macro("MAKE_BOARD_DST_PEU_SWIN")
#pragma pop_macro("MAKE_BOARD_DST_PEU_SWOUT")
#pragma pop_macro("MAKE_BOARD_DST_PEU_WMPIN")
#pragma pop_macro("MAKE_BOARD_DST_PEU_WMPOUT")
#pragma pop_macro("MAKE_BOARD_DST_PEU_SYSOUT")

class Path {
 public:
  FrameSetting mFrameSetting;
  std::list<PEU> mPEUs;

 public:
  void push_back(const PEU& peu) {
    mPEUs.push_back(peu);
  }
  void addAttr(PEU::Attr attr) {
    for (PEU& peu : mPEUs) {
      peu.addAttr(attr);
    }
  }
  void splice(std::list<PEU>& peu) {
    mPEUs.splice(mPEUs.end(), peu);
  }

  bool empty() const {
    return (mPEUs.empty());
  }

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

struct SubPath {
  std::list<PEU> mSW;
  std::list<PEU> mHW;
};

class RefPath {
 public:
  typedef std::list<PEU>::iterator T_PeuIt;
  typedef std::list<PEU>::const_iterator T_PeuConstIt;

 public:
  RefPath();
  RefPath(const FrameSetting& frameSetting, std::list<PEU>&& tmpPEUs);
  RefPath(const FrameSetting& frameSetting, std::list<PEU*>& tmpPEUPtrs);

 public:
  // list APIs
  size_t size() const;
  bool empty() const;
  T_PeuIt begin();
  T_PeuIt end();
  T_PeuConstIt begin() const;
  T_PeuConstIt end() const;
  // data APIs
  FrameSetting getFrameSetting() const;
  PassData getPassData() const;
  PPUtil::SENSOR_ID getSensorID() const;
  unsigned getReqNo() const;
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;

 public:
  std::shared_ptr<Path> mpPath;
};

class PathTable {
 public:
  PathTable();

 public:
  std::vector<RefPath> mPaths;

 public:
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const;
};

bool isBreak(PEU::Type type);
bool isBreak(const PEU& peu);
bool isCtrl(PEU::Type type);
bool isCtrl(const PEU& peu);


}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_TYPE_H_
