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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_ENUMERATE_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_ENUMERATE_H_

#include <set>
#include <vector>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

#pragma push_macro("MAKE_PORT_TABLE")
#pragma push_macro("PARSE_ENUM")
#pragma push_macro("PARSE_PORT_CASE")

#define PARSE_ENUM(id) id,
#define PARSE_PORT_CASE(port) \
  case PEU_PORT::port:        \
    return #port;

// begin MAKE_PORT_TABLE define
#define MAKE_PORT_TABLE(port) \
  port(IOIN_APP_IN)           \
  port(IOIN_HAL_IN)           \
  port(IOIN_P1_F0)            \
  port(IOIN_P1_F1)            \
  port(IOIN_P1_ME)            \
  port(IOIN_P1_ME_PREV)       \
  port(IOIN_P1_STT)           \
  port(IOIN_WMP_F0)           \
  port(IOIN_WMP_F1)           \
  port(IOIN_WMP_ME)           \
  port(IOIN_ME_EIS_MV)        \
  port(IOIN_AISEGMAP)         \
  port(IOOUT_FULL)            \
  port(IOOUT_IMG2O)           \
  port(IOOUT_IMG3O)           \
  port(IOOUT_EXTRA)           \
  port(IOOUT_APP_OUT)         \
  port(IOOUT_EX_APP_OUT)      \
  port(IOOUT_HAL_OUT)         \
  port(LOOPIN_ME0)            \
  port(LOOPIN_ME_L0_PFT)      \
  port(LOOPIN_ME1)            \
  port(LOOPIN_TNR_SO_F0)      \
  port(LOOPIN_IMG4O_F0)       \
  port(LOOPIN_IMG4O_F1)       \
  port(LOOPIN_NRX_F1_IN)      \
  port(LOOPIN_CSMCSO)         \
  port(LOOPIN_DIP_STT)        \
  port(LOOPIN_DIP_STT_N2)     \
  port(LOOPIN_TRAW_STT)       \
  port(LOOPIN_TRAW_STT_N2)    \
  port(LOOPIN_WPE_STT)        \
  port(LOOPIN_WPE_STT_N2)     \
  port(LOOPIN_FWME_A_FST)     \
  port(LOOPIN_MM_FST)         \
  port(LOOPIN_ME_A_MV0)       \
  port(LOOPIN_ME_A_MV1)       \
  port(LOOPIN_ME_A_FST)       \
  port(LOOPIN_ME_A_FST_N2)    \
  port(LOOPIN_ME_B_MV0)       \
  port(LOOPIN_ME_B_MV1)       \
  port(LOOPIN_ME_B_FST)       \
  port(LOOPIN_ME_B_FST_N2)    \
  port(LOOPIN_TNR_WO)         \
  port(LOOPOUT_ME0)           \
  port(LOOPOUT_ME_L0_PFT)     \
  port(LOOPOUT_ME1)           \
  port(LOOPOUT_TNR_SO_F0)     \
  port(LOOPOUT_IMG4O_F0)      \
  port(LOOPOUT_IMG4O_F1)      \
  port(LOOPOUT_NRX_F1)        \
  port(LOOPOUT_CSMCSO)        \
  port(LOOPOUT_DIP_STT)       \
  port(LOOPOUT_DIP_STT_N2)    \
  port(LOOPOUT_TRAW_STT)      \
  port(LOOPOUT_TRAW_STT_N2)   \
  port(LOOPOUT_WPE_STT)       \
  port(LOOPOUT_WPE_STT_N2)    \
  port(LOOPOUT_FWME_A_FST)    \
  port(LOOPOUT_MM_FST)        \
  port(LOOPOUT_ME_A_MV0)      \
  port(LOOPOUT_ME_A_MV1)      \
  port(LOOPOUT_ME_A_FST)      \
  port(LOOPOUT_ME_A_FST_N2)   \
  port(LOOPOUT_ME_B_MV0)      \
  port(LOOPOUT_ME_B_MV1)      \
  port(LOOPOUT_ME_B_FST)      \
  port(LOOPOUT_ME_B_FST_N2)   \
  port(LOOPOUT_TNR_WO)        \
  port(PMDP_IN)               \
  port(PMDP_OUT)              \
  port(SWIN_APP_IN)           \
  port(SWIN_HAL_IN)           \
  port(SWIN_P1_STT)           \
  port(SWIN_DIP_STT)          \
  port(SWIN_TR_STT)           \
  port(SWIN_WPE_STT)          \
  port(SWIN_WMR_IN)           \
  port(SWIN_WMR_SRC)          \
  port(SWIN_WMR_DST)          \
  port(SWIN_ME_GYRO)          \
  port(SWIN_ME_EIS_MV)        \
  port(SWIN_FWME_A_FST_P)     \
  port(SWIN_MM_FST_P)         \
  port(SWIN_ME_A_FST_P)       \
  port(SWIN_ME_B_FST_P)       \
  port(SWIN_FWME_A_FST)       \
  port(SWIN_ME_A_FST)         \
  port(SWIN_CSMCSI_FW)        \
  port(SWIN_CSMCSO_FW)        \
  port(SWOUT_APP_OUT)         \
  port(SWOUT_EX_APP_OUT)      \
  port(SWOUT_HAL_OUT)         \
  port(SWOUT_TUNING)          \
  port(SWOUT_FWME_A_FST)      \
  port(SWOUT_FWMM_FST)        \
  port(SWOUT_FWMM_MIL)        \
  port(SWOUT_WMP)             \
  port(HWIN_IMGI)             \
  port(HWIN_TUNING)           \
  port(HWIN_P1_STT)           \
  port(HWIN_WPEI)             \
  port(HWIN_VECI)             \
  port(HWIN_VECI_CostDS)      \
  port(HWIN_VECI_CostZero)    \
  port(HWIN_WPEI_TNR)         \
  port(HWIN_VECI_TNR)         \
  port(HWIN_VECI_TNR_CostDS)  \
  port(HWIN_VECI_TNR_CostZero) \
  port(HWIN_ME0_CURR)         \
  port(HWIN_ME1_CURR)         \
  port(HWIN_ME0_PREV)         \
  port(HWIN_ME1_PREV)         \
  port(HWIN_ME_A_FST)         \
  port(HWIN_ME_A_FMB1)        \
  port(HWIN_ME_A_MV0)         \
  port(HWIN_ME_A_MV1)         \
  port(HWIN_ME_A_MV0_P)       \
  port(HWIN_ME_A_MV1_P)       \
  port(HWIN_ME_B_MV0_P)       \
  port(HWIN_ME_B_MV1_P)       \
  port(HWIN_ME_A_MV0_P_1P)    \
  port(HWIN_ME_A_MV1_P_1P)    \
  port(HWIN_ME_A_MV0_P_1PM3)  \
  port(HWIN_ME_A_MV1_P_1PM3)  \
  port(HWIN_ME_MIL)           \
  port(HWIN_MM_FST)           \
  port(HWIN_ME_GYRO)          \
  port(HWIN_ICGYRO_MIL)       \
  port(HWIN_ICGYRO_MM_FST)    \
  port(HWIN_FWME_A_FST)       \
  port(HWIN_VIPI)             \
  port(HWIN_RECI)             \
  port(HWIN_RECI_D2)          \
  port(HWIN_RECI_D3)          \
  port(HWIN_TNR_WI)           \
  port(HWIN_TNR_MI)           \
  port(HWIN_TNR_SI)           \
  port(HWIN_TNR_CI)           \
  port(HWIN_TNR_LI)           \
  port(HWIN_TNR_VBI)          \
  port(HWIN_CSMCSI)          \
  port(HWIN_BOKMI)          \
  port(HWIN_BOKPYI)          \
  port(HWOUT_WPEO)            \
  port(HWOUT_WPEO_MASKO)       \
  port(HWOUT_WPEO_TNR)        \
  port(HWOUT_WPEO_TNR_MASKO)   \
  port(HWOUT_WPE_STT)         \
  port(HWOUT_TR_YUV1O)        \
  port(HWOUT_TR_YUV2O)        \
  port(HWOUT_TR_YUV3O)        \
  port(HWOUT_TR_YUV4O)        \
  port(HWOUT_TR_YUV5O)        \
  port(HWOUT_TR_TIMGO)        \
  port(HWOUT_TR_MEO)          \
  port(HWOUT_TR_FDO)          \
  port(HWOUT_TR_STT)          \
  port(HWOUT_ME_MV0O)         \
  port(HWOUT_ME_MV1O)         \
  port(HWOUT_ME_CONFO)        \
  port(HWOUT_ME_MMAPO)        \
  port(HWOUT_ME_FST)          \
  port(HWOUT_ME_FMB0)         \
  port(HWOUT_ME_FMB1)         \
  port(HWOUT_MM_MIL)          \
  port(HWOUT_MM_FST)          \
  port(HWOUT_IMG2O)           \
  port(HWOUT_IMG3O)           \
  port(HWOUT_IMG4O)           \
  port(HWOUT_TNR_WO)          \
  port(HWOUT_TNR_MO)          \
  port(HWOUT_TNR_SO)          \
  port(HWOUT_CSMCSO)          \
  port(HWOUT_DIP_STT)         \
  port(HWOUT_WDMAO)           \
  port(HWOUT_WROTO)           \
  port(HWOUT_TCCSO_A)           \
  port(HWOUT_TCCSO_B)           \
  port(HWOUT_CNRO)           \
  port(HWOUT_BOKMO)           \
  port(WMPI)                  \
  port(WMP2O)                 \
  port(WMP3O)                 \
  port(WMP4O)                 \
  port(SYS_ZERO)              \
  port(SYS_GYRO)              \
// end MAKE_PORT_TABLE define

enum class PEU_PORT {
  UNKNOWN = 0,
  MAKE_PORT_TABLE(PARSE_ENUM)
};

inline const char* toName(PEU_PORT data) {
  switch (data) {
    MAKE_PORT_TABLE(PARSE_PORT_CASE);
    default: return "NA";
  }
}

#pragma pop_macro("MAKE_PORT_TABLE")
#pragma pop_macro("PARSE_ENUM")
#pragma pop_macro("PARSE_PORT_CASE")

enum class PEU_DATA_TYPE {
  UNKNOWN = 0,
  META,
  IMG_IMG,
  IMG_STT,
  IMG_TUN,
  IMG_SYS,
};

enum PORT_ATTR {
  ATTR_NONE    = (0u),
  ATTR_INPLACE = (1u << 0),
  ATTR_SAME_INOUT = (2u << 0),
};

struct PortParams {
  PortParams() {}
  PortParams(PEU_DATA_TYPE type, PEU_PORT port,
             PEU_Stage stage, PEU_Type peuType,
             int32_t batchIdx = 0, PORT_ATTR attr = ATTR_NONE)
      : mType(type), mPort(port), mStage(stage), mPeuType(peuType),
        mBatchIdx(batchIdx), mAttr(attr) {}
  PortParams(PEU_DATA_TYPE type, PEU_PORT port,
             PEU_Stage stage, PEU_Type peuType, const PEU_HwInfo& hwInfo,
             int32_t batchIdx = 0, PORT_ATTR attr = ATTR_NONE)
      : mType(type), mPort(port), mStage(stage), mPeuType(peuType),
        mpHwInfo(&hwInfo),
        mBatchIdx(batchIdx), mAttr(attr) {}
  PEU_DATA_TYPE mType = PEU_DATA_TYPE::UNKNOWN;
  PEU_PORT mPort = PEU_PORT::UNKNOWN;
  PEU_Stage mStage = PEU_Stage::UNKNOWN;
  PEU_Type mPeuType = PEU_Type::UNKNOWN;
  const PEU_HwInfo* mpHwInfo = NULL;
  int32_t mBatchIdx = 0;
  PORT_ATTR mAttr = ATTR_NONE;
};

template <typename T>
void enumerateIOIn(T& fn, const IO::InData& in) {
#define DATA_FN(data, type, port)                           \
  fn(data, PortParams(PEU_DATA_TYPE::type, PEU_PORT::port,  \
                      PEU_Stage::IO_IN, PEU_Type::IO_TYPE))
  DATA_FN(in.mAppInMeta, META, IOIN_APP_IN);
  DATA_FN(in.mHalInMeta, META, IOIN_HAL_IN);
  DATA_FN(in.mP1_F0, IMG_IMG, IOIN_P1_F0);
  DATA_FN(in.mP1_F1, IMG_IMG, IOIN_P1_F1);
  DATA_FN(in.mP1_ME, IMG_IMG, IOIN_P1_ME);
  DATA_FN(in.mP1_ME_PREV, IMG_IMG, IOIN_P1_ME_PREV);
  DATA_FN(in.mP1_STT, IMG_STT, IOIN_P1_STT);
  DATA_FN(in.mWMP_F0, IMG_IMG, IOIN_WMP_F0);
  DATA_FN(in.mME_EIS_MV, IMG_SYS, IOIN_ME_EIS_MV);
  DATA_FN(in.mAISEGMAP, IMG_IMG, IOIN_AISEGMAP);
#undef DATA_FN
}

template <typename T>
void enumerateIOOut(T& fn, const IO::OutData& out) {
#define DATA_FN(data, type, port)                             \
  fn(data, PortParams(PEU_DATA_TYPE::type, PEU_PORT::port,    \
                      PEU_Stage::IO_OUT, PEU_Type::IO_TYPE))
  DATA_FN(out.mFull, IMG_IMG, IOOUT_FULL);
  DATA_FN(out.mIMG2O, IMG_IMG, IOOUT_IMG2O);
  DATA_FN(out.mIMG3O, IMG_IMG, IOOUT_IMG3O);
  for (const LazyImg& extra : out.mOut) {
    DATA_FN(extra, IMG_IMG, IOOUT_EXTRA);
  }
  DATA_FN(out.mAppOutMeta, META, IOOUT_APP_OUT);
  DATA_FN(out.mExAppOutMeta, META, IOOUT_EX_APP_OUT);
  DATA_FN(out.mHalOutMeta, META, IOOUT_HAL_OUT);
#undef DATA_FN
}

template <typename T>
void enumerateLoopIn(T& fn, const IO::LoopData_const& loopIn) {
#define DATA_FN(data, type, port)                               \
  fn(data, PortParams(PEU_DATA_TYPE::type, PEU_PORT::port,      \
                      PEU_Stage::IO_LOOP_IN, PEU_Type::IO_TYPE))
  if (loopIn) {
    DATA_FN(loopIn->mME_L0, IMG_IMG, LOOPIN_ME0);
    DATA_FN(loopIn->mME_L1, IMG_IMG, LOOPIN_ME1);
    DATA_FN(loopIn->mME_L0_PFT, IMG_IMG, LOOPIN_ME_L0_PFT);
    DATA_FN(loopIn->mTNR_SO_F0, IMG_STT, LOOPIN_TNR_SO_F0);
    DATA_FN(loopIn->mIMG4O_F0, IMG_IMG, LOOPIN_IMG4O_F0);
    DATA_FN(loopIn->mIMG4O_F1, IMG_IMG, LOOPIN_IMG4O_F1);
    DATA_FN(loopIn->mNRX_F1_IN, IMG_IMG, LOOPIN_NRX_F1_IN);
    DATA_FN(loopIn->mCSMCSO, IMG_IMG, LOOPIN_CSMCSO);
    DATA_FN(loopIn->mTRAW_STT, IMG_STT, LOOPIN_TRAW_STT);
    DATA_FN(loopIn->mTRAW_STT_N2, IMG_STT, LOOPIN_TRAW_STT_N2);
    DATA_FN(loopIn->mFWME_A_FST, IMG_STT, LOOPIN_FWME_A_FST);
    DATA_FN(loopIn->mMM_FST, IMG_STT, LOOPIN_MM_FST);
    DATA_FN(loopIn->mME_A_MV0, IMG_STT, LOOPIN_ME_A_MV0);
    DATA_FN(loopIn->mME_A_MV1, IMG_STT, LOOPIN_ME_A_MV1);
    DATA_FN(loopIn->mME_A_FST, IMG_STT, LOOPIN_ME_A_FST);
    DATA_FN(loopIn->mME_A_FST_N2, IMG_STT, LOOPIN_ME_A_FST_N2);
    DATA_FN(loopIn->mME_B_MV0, IMG_STT, LOOPIN_ME_B_MV0);
    DATA_FN(loopIn->mME_B_MV1, IMG_STT, LOOPIN_ME_B_MV1);
    DATA_FN(loopIn->mME_B_FST, IMG_STT, LOOPIN_ME_B_FST);
    DATA_FN(loopIn->mME_B_FST_N2, IMG_STT, LOOPIN_ME_B_FST_N2);
    for (const LazyImg& tnrwo : loopIn->mTNR_WO_FN) {
      DATA_FN(tnrwo, IMG_IMG, LOOPIN_TNR_WO);
    }
  }
#undef DATA_FN
}

template <typename T>
void enumerateLoopOut(T& fn, const IO::LoopData& loopOut) {
#define DATA_FN(data, type, port)                                 \
  fn(data, PortParams(PEU_DATA_TYPE::type, PEU_PORT::port,        \
                      PEU_Stage::IO_LOOP_OUT, PEU_Type::IO_TYPE))
  if (loopOut) {
    DATA_FN(loopOut->mME_L0, IMG_IMG, LOOPOUT_ME0);
    DATA_FN(loopOut->mME_L0_PFT, IMG_IMG, LOOPOUT_ME_L0_PFT);
    DATA_FN(loopOut->mME_L1, IMG_IMG, LOOPOUT_ME1);
    DATA_FN(loopOut->mTNR_SO_F0, IMG_STT, LOOPOUT_TNR_SO_F0);
    DATA_FN(loopOut->mIMG4O_F0, IMG_IMG, LOOPOUT_IMG4O_F0);
    DATA_FN(loopOut->mIMG4O_F1, IMG_IMG, LOOPOUT_IMG4O_F1);
    DATA_FN(loopOut->mNRX_F1_IN, IMG_IMG, LOOPOUT_NRX_F1);
    DATA_FN(loopOut->mCSMCSO, IMG_IMG, LOOPOUT_CSMCSO);
    DATA_FN(loopOut->mTRAW_STT, IMG_STT, LOOPOUT_TRAW_STT);
    DATA_FN(loopOut->mTRAW_STT_N2, IMG_STT, LOOPOUT_TRAW_STT_N2);
    DATA_FN(loopOut->mFWME_A_FST, IMG_STT, LOOPOUT_FWME_A_FST);
    DATA_FN(loopOut->mMM_FST, IMG_STT, LOOPOUT_MM_FST);
    DATA_FN(loopOut->mME_A_MV0, IMG_STT, LOOPOUT_ME_A_MV0);
    DATA_FN(loopOut->mME_A_MV1, IMG_STT, LOOPOUT_ME_A_MV1);
    DATA_FN(loopOut->mME_A_FST, IMG_STT, LOOPOUT_ME_A_FST);
    DATA_FN(loopOut->mME_A_FST_N2, IMG_STT, LOOPOUT_ME_A_FST_N2);
    DATA_FN(loopOut->mME_B_MV0, IMG_STT, LOOPOUT_ME_B_MV0);
    DATA_FN(loopOut->mME_B_MV1, IMG_STT, LOOPOUT_ME_B_MV1);
    DATA_FN(loopOut->mME_B_FST, IMG_STT, LOOPOUT_ME_B_FST);
    DATA_FN(loopOut->mME_B_FST_N2, IMG_STT, LOOPOUT_ME_B_FST_N2);
    for (const LazyImg& tnrwo : loopOut->mTNR_WO_FN) {
      DATA_FN(tnrwo, IMG_IMG, LOOPOUT_TNR_WO);
    }
  }
#undef DATA_FN
}

template <typename T>
void enumerateSWIn(T& fn, const PEU::SWIn& swIn,
                   PEU_Stage stage, PEU_Type peuType,
                   const PEU_HwInfo& hwInfo) {
#define DATA_FN(data, type, port) \
  fn(data.get(), PortParams(PEU_DATA_TYPE::type, PEU_PORT::port, \
                            stage, peuType, hwInfo))
  DATA_FN(swIn.mAppInMeta, META, SWIN_APP_IN);
  DATA_FN(swIn.mHalInMeta, META, SWIN_HAL_IN);
  DATA_FN(swIn.mP1_STT, IMG_STT, SWIN_P1_STT);
  DATA_FN(swIn.mTR_STT, IMG_STT, SWIN_TR_STT);

  DATA_FN(swIn.mWMRI, IMG_IMG, SWIN_WMR_IN);
  DATA_FN(swIn.mWMR_SRC_WIN, IMG_IMG, SWIN_WMR_SRC);
  DATA_FN(swIn.mWMR_DST_WIN, IMG_IMG, SWIN_WMR_DST);

  DATA_FN(swIn.mCSMCSI_FW, IMG_IMG, SWIN_CSMCSI_FW);
  DATA_FN(swIn.mCSMCSI_FW_DUMMY, IMG_IMG, SWIN_CSMCSI_FW);
  DATA_FN(swIn.mCSMCSO_FW, IMG_IMG, SWIN_CSMCSO_FW);

  DATA_FN(swIn.mME_GYRO, IMG_SYS, SWIN_ME_GYRO);
  DATA_FN(swIn.mME_EIS_MV, IMG_SYS, SWIN_ME_EIS_MV);
  DATA_FN(swIn.mFWME_A_FST_P, IMG_STT, SWIN_FWME_A_FST_P);
  DATA_FN(swIn.mMM_FST_P, IMG_STT, SWIN_MM_FST_P);
  DATA_FN(swIn.mME_A_FST_P, IMG_STT, SWIN_ME_A_FST_P);
  DATA_FN(swIn.mME_B_FST_P, IMG_STT, SWIN_ME_B_FST_P);
  DATA_FN(swIn.mFWME_A_FST, IMG_STT, SWIN_FWME_A_FST);
  DATA_FN(swIn.mME_A_FST, IMG_STT, SWIN_ME_A_FST);
#undef DATA_FN
}

template <typename T>
void enumerateSWOut(T& fn, const PEU::SWOut& swOut,
                    PEU_Stage stage, PEU_Type peuType,
                    const PEU_HwInfo& hwInfo) {
#define DATA_FN(data, type, port) \
  fn(data.get(), PortParams(PEU_DATA_TYPE::type, PEU_PORT::port, \
                      stage, peuType, hwInfo))
  DATA_FN(swOut.mAppOutMeta, META, SWOUT_APP_OUT);
  DATA_FN(swOut.mExAppOutMeta, META, SWOUT_EX_APP_OUT);
  DATA_FN(swOut.mHalOutMeta, META, SWOUT_HAL_OUT);
  DATA_FN(swOut.mTuning, IMG_TUN, SWOUT_TUNING);
  DATA_FN(swOut.mFWME_A_FST, IMG_STT, SWOUT_FWME_A_FST);
  DATA_FN(swOut.mFWMM_FST, IMG_STT, SWOUT_FWMM_FST);
  DATA_FN(swOut.mFWMM_MIL, IMG_STT, SWOUT_FWMM_MIL);
  DATA_FN(swOut.mWMRO, IMG_IMG, SWOUT_WMP);
#undef DATA_FN
}

template <typename T>
void enumerateHWIn_W(T& fn, PEU& hw, IO::LoopData& loopOut,
                     PEU_Stage stg, PEU_Type peuType,
                     const PEU_HwInfo& hwInfo,
                     int32_t batchIdx,
                     LazyImg mmapDs1Zero) {
#define DATA_FN(in, out, loop, type, port) \
  fn(in.get(), out.get(), loop.get(), \
     PortParams(PEU_DATA_TYPE::type, PEU_PORT::port, stg, \
                peuType, hwInfo, batchIdx))
  PEU::HWIn& hwIn = hw.mHWIn;
  PEU::HWOut& hwOut = hw.mHWOut;
  BPDstImg noImg;

  DATA_FN(hwIn.mIMGI, noImg, noImg, IMG_IMG, HWIN_IMGI);
  DATA_FN(hwIn.mTuning, noImg, noImg, IMG_TUN, HWIN_TUNING);
  DATA_FN(hwIn.mP1_STT, noImg, noImg, IMG_STT, HWIN_P1_STT);
  DATA_FN(hwIn.mWPEI, noImg, noImg, IMG_IMG, HWIN_WPEI);
  DATA_FN(hwIn.mVECI, noImg, noImg, IMG_IMG, HWIN_VECI);
  DATA_FN(hwIn.mVECI_Cost, noImg, noImg, IMG_IMG, HWIN_VECI_CostDS);
  DATA_FN(BPDstImg(mmapDs1Zero), noImg, noImg, IMG_IMG, HWIN_VECI_CostZero);
  DATA_FN(hwIn.mWPEI_TNR, noImg, noImg, IMG_IMG, HWIN_WPEI_TNR);
  DATA_FN(hwIn.mVECI_TNR, noImg, noImg, IMG_IMG, HWIN_VECI_TNR);
  DATA_FN(hwIn.mVECI_TNR_Cost, noImg, noImg,
          IMG_IMG, HWIN_VECI_TNR_CostDS);
  DATA_FN(BPDstImg(mmapDs1Zero), noImg, noImg, IMG_IMG, HWIN_VECI_TNR_CostZero);
  DATA_FN(hwIn.mME_C0, noImg, BPDstImg(loopOut->mME_L0), IMG_IMG,
          HWIN_ME0_CURR);
  DATA_FN(hwIn.mME_C1, noImg, BPDstImg(loopOut->mME_L1), IMG_IMG,
          HWIN_ME1_CURR);
  DATA_FN(hwIn.mME_P0, noImg, noImg, IMG_IMG, HWIN_ME0_PREV);
  DATA_FN(hwIn.mME_P1, noImg, noImg, IMG_IMG, HWIN_ME1_PREV);
  DATA_FN(hwIn.mME_A_FST, noImg, BPDstImg(loopOut->mME_A_FST), IMG_STT,
          HWIN_ME_A_FST);
  DATA_FN(hwIn.mME_A_FMB1, hwOut.mME_FMB1, noImg, IMG_STT,
          HWIN_ME_A_FMB1);
  DATA_FN(hwIn.mME_A_MV0, hwOut.mME_MV0O,
          BPDstImg(loopOut->mME_A_MV0), IMG_STT, HWIN_ME_A_MV0);
  DATA_FN(hwIn.mME_A_MV1, hwOut.mME_MV1O,
          BPDstImg(loopOut->mME_A_MV1), IMG_STT, HWIN_ME_A_MV1);
  // Workaround: loop MEB = MEA share buffer
//  loopOut->mME_B_FST = loopOut->mME_A_FST;
  loopOut->mME_B_MV0 = loopOut->mME_A_MV0;
  loopOut->mME_B_MV1 = loopOut->mME_A_MV1;

  if (stg == HW_ME_1PASS) {
    DATA_FN(hwIn.mME_A_MV0_P, noImg, noImg, IMG_STT, HWIN_ME_A_MV0_P_1P);
    DATA_FN(hwIn.mME_A_MV1_P, noImg, noImg, IMG_STT, HWIN_ME_A_MV1_P_1P);
  } else if (stg == HW_ME_BATCH) {
    DATA_FN(hwIn.mME_A_MV0_P, noImg, noImg, IMG_STT, HWIN_ME_A_MV0_P_1P);
    DATA_FN(hwIn.mME_A_MV1_P, noImg, noImg, IMG_STT, HWIN_ME_A_MV1_P_1P);
  } else if (stg == HW_ME_1PASS_MODE_3 || stg == HW_ME_BATCH_MODE_3) {
    DATA_FN(hwIn.mME_A_MV0_P, noImg, noImg, IMG_STT, HWIN_ME_A_MV0_P_1PM3);
    DATA_FN(hwIn.mME_A_MV1_P, noImg, noImg, IMG_STT, HWIN_ME_A_MV1_P_1PM3);
  } else {
    DATA_FN(hwIn.mME_A_MV0_P, noImg, noImg, IMG_STT, HWIN_ME_A_MV0_P);
    DATA_FN(hwIn.mME_A_MV1_P, noImg, noImg, IMG_STT, HWIN_ME_A_MV1_P);
  }

  DATA_FN(hwIn.mME_B_MV0_P, noImg, noImg, IMG_STT, HWIN_ME_B_MV0_P);
  DATA_FN(hwIn.mME_B_MV1_P, noImg, noImg, IMG_STT, HWIN_ME_B_MV1_P);
  DATA_FN(hwIn.mME_MIL, hwOut.mMM_MIL, noImg, IMG_STT, HWIN_ME_MIL);
  DATA_FN(hwIn.mMM_FST, hwOut.mMM_FST, BPDstImg(loopOut->mMM_FST),
          IMG_STT, HWIN_MM_FST);
  // ME_GYRO is IMG_SYS type, we temperary change to IMG_IMG for readback demand
  DATA_FN(hwIn.mME_GYRO, noImg, noImg, IMG_IMG, HWIN_ME_GYRO);
  DATA_FN(hwIn.mICGYRO_MIL, noImg, noImg, IMG_SYS, HWIN_ICGYRO_MIL);
  DATA_FN(hwIn.mICGYRO_MM_FST, noImg, noImg, IMG_SYS, HWIN_ICGYRO_MM_FST);
  DATA_FN(hwIn.mFWME_A_FST, noImg, noImg, IMG_SYS, HWIN_FWME_A_FST);
  DATA_FN(hwIn.mVIPI, noImg, noImg, IMG_IMG, HWIN_VIPI);
  DATA_FN(hwIn.mRECI, noImg, noImg, IMG_IMG, HWIN_RECI);
  DATA_FN(hwIn.mRECI_D2, noImg, noImg, IMG_IMG, HWIN_RECI_D2);
  DATA_FN(hwIn.mRECI_D3, noImg, noImg, IMG_IMG, HWIN_RECI_D3);
  DATA_FN(hwIn.mTNR_WI, noImg, noImg, IMG_IMG, HWIN_TNR_WI);
  DATA_FN(hwIn.mTNR_MI, noImg, noImg, IMG_IMG, HWIN_TNR_MI);
  DATA_FN(hwIn.mTNR_SI, hwOut.mTNR_SO,
          BPDstImg(loopOut->mTNR_SO_F0), IMG_STT, HWIN_TNR_SI);
  DATA_FN(hwIn.mTNR_CI, noImg, noImg, IMG_IMG, HWIN_TNR_CI);
  DATA_FN(hwIn.mTNR_LI, noImg, noImg, IMG_IMG, HWIN_TNR_LI);
  DATA_FN(hwIn.mTNR_VBI, noImg, noImg, IMG_IMG, HWIN_TNR_VBI);
  DATA_FN(hwIn.mCSMCSI, noImg, noImg, IMG_IMG, HWIN_CSMCSI);
  DATA_FN(hwIn.mBOKPI, noImg, noImg, IMG_IMG, HWIN_BOKPYI);
  DATA_FN(hwIn.mBOKMI, noImg, noImg, IMG_IMG, HWIN_BOKMI);
#undef DATA_FN
#undef DATA_FN_SHARE
}

template <typename T>
void enumerateHWIn(T& fn, const PEU::HWIn& hwIn,
                   PEU_Stage stg, PEU_Type peuType,
                   const PEU_HwInfo& hwInfo,
                   int32_t batchIdx,
                   LazyImg mmapDs1Zero) {
#define DATA_FN(data, type, port, attr) \
  fn(data.get(), PortParams(PEU_DATA_TYPE::type, PEU_PORT::port, \
                      stg, peuType, hwInfo, batchIdx, attr))
  DATA_FN(hwIn.mIMGI, IMG_IMG, HWIN_IMGI, ATTR_NONE);
  DATA_FN(hwIn.mTuning, IMG_TUN, HWIN_TUNING, ATTR_NONE);
  DATA_FN(hwIn.mP1_STT, IMG_STT, HWIN_P1_STT, ATTR_NONE);
  DATA_FN(hwIn.mWPEI, IMG_IMG, HWIN_WPEI, ATTR_NONE);
  DATA_FN(hwIn.mVECI, IMG_IMG, HWIN_VECI, ATTR_NONE);
  DATA_FN(hwIn.mVECI_Cost, IMG_IMG, HWIN_VECI_CostDS, ATTR_NONE);
  DATA_FN(BPDstImg(mmapDs1Zero), IMG_IMG, HWIN_VECI_CostZero, ATTR_NONE);
  DATA_FN(hwIn.mWPEI_TNR, IMG_IMG, HWIN_WPEI_TNR, ATTR_NONE);
  DATA_FN(hwIn.mVECI_TNR, IMG_IMG, HWIN_VECI_TNR, ATTR_NONE);
  DATA_FN(hwIn.mVECI_TNR_Cost, IMG_IMG, HWIN_VECI_TNR_CostDS, ATTR_NONE);
  DATA_FN(BPDstImg(mmapDs1Zero), IMG_IMG, HWIN_VECI_TNR_CostZero, ATTR_NONE);
  DATA_FN(hwIn.mME_C0, IMG_IMG, HWIN_ME0_CURR, ATTR_NONE);
  DATA_FN(hwIn.mME_C1, IMG_IMG, HWIN_ME1_CURR, ATTR_NONE);
  DATA_FN(hwIn.mME_P0, IMG_IMG, HWIN_ME0_PREV, ATTR_NONE);
  DATA_FN(hwIn.mME_P1, IMG_IMG, HWIN_ME1_PREV, ATTR_NONE);
  DATA_FN(hwIn.mME_A_FST, IMG_STT, HWIN_ME_A_FST, ATTR_INPLACE);
  DATA_FN(hwIn.mME_A_FMB1, IMG_STT, HWIN_ME_A_FMB1, ATTR_INPLACE);
  DATA_FN(hwIn.mME_A_MV0, IMG_STT, HWIN_ME_A_MV0, ATTR_INPLACE);
  DATA_FN(hwIn.mME_A_MV1, IMG_STT, HWIN_ME_A_MV1, ATTR_INPLACE);
  if (stg == HW_ME_1PASS) {
    DATA_FN(hwIn.mME_A_MV0_P, IMG_STT, HWIN_ME_A_MV0_P_1P, ATTR_NONE);
    DATA_FN(hwIn.mME_A_MV1_P, IMG_STT, HWIN_ME_A_MV1_P_1P, ATTR_NONE);
  } else if (stg == HW_ME_BATCH) {
    DATA_FN(hwIn.mME_A_MV0_P, IMG_STT, HWIN_ME_A_MV0_P_1P, ATTR_NONE);
    DATA_FN(hwIn.mME_A_MV1_P, IMG_STT, HWIN_ME_A_MV1_P_1P, ATTR_NONE);
  } else if (stg == HW_ME_1PASS_MODE_3 || stg == HW_ME_BATCH_MODE_3) {
    DATA_FN(hwIn.mME_A_MV0_P, IMG_STT, HWIN_ME_A_MV0_P_1PM3, ATTR_NONE);
    DATA_FN(hwIn.mME_A_MV1_P, IMG_STT, HWIN_ME_A_MV1_P_1PM3, ATTR_NONE);
  } else {
    DATA_FN(hwIn.mME_A_MV0_P, IMG_STT, HWIN_ME_A_MV0_P, ATTR_NONE);
    DATA_FN(hwIn.mME_A_MV1_P, IMG_STT, HWIN_ME_A_MV1_P, ATTR_NONE);
  }
  DATA_FN(hwIn.mME_B_MV0_P, IMG_STT, HWIN_ME_B_MV0_P, ATTR_NONE);
  DATA_FN(hwIn.mME_B_MV1_P, IMG_STT, HWIN_ME_B_MV1_P, ATTR_NONE);
  DATA_FN(hwIn.mME_MIL, IMG_STT, HWIN_ME_MIL, ATTR_NONE);
  DATA_FN(hwIn.mMM_FST, IMG_STT, HWIN_MM_FST, ATTR_NONE);
  // ME_GYRO is IMG_SYS type, we temperary change to IMG_IMG for readback demand
  DATA_FN(hwIn.mME_GYRO, IMG_IMG, HWIN_ME_GYRO, ATTR_NONE);
  DATA_FN(hwIn.mICGYRO_MIL, IMG_STT, HWIN_ICGYRO_MIL, ATTR_NONE);
  DATA_FN(hwIn.mICGYRO_MM_FST, IMG_STT, HWIN_ICGYRO_MM_FST, ATTR_NONE);
  DATA_FN(hwIn.mFWME_A_FST, IMG_STT, HWIN_FWME_A_FST, ATTR_NONE);
  DATA_FN(hwIn.mVIPI, IMG_IMG, HWIN_VIPI, ATTR_NONE);
  DATA_FN(hwIn.mRECI, IMG_IMG, HWIN_RECI, ATTR_NONE);
  DATA_FN(hwIn.mRECI_D2, IMG_IMG, HWIN_RECI_D2, ATTR_NONE);
  DATA_FN(hwIn.mRECI_D3, IMG_IMG, HWIN_RECI_D3, ATTR_NONE);
  DATA_FN(hwIn.mTNR_WI, IMG_IMG, HWIN_TNR_WI, ATTR_NONE);
  DATA_FN(hwIn.mTNR_MI, IMG_IMG, HWIN_TNR_MI, ATTR_NONE);
  DATA_FN(hwIn.mTNR_SI, IMG_STT, HWIN_TNR_SI,
         (stg == HW_DIP_IDI) ? ATTR_NONE : ATTR_INPLACE);
  DATA_FN(hwIn.mTNR_CI, IMG_IMG, HWIN_TNR_CI, ATTR_NONE);
  DATA_FN(hwIn.mTNR_LI, IMG_IMG, HWIN_TNR_LI, ATTR_NONE);
  DATA_FN(hwIn.mTNR_VBI, IMG_IMG, HWIN_TNR_VBI, ATTR_NONE);
  DATA_FN(hwIn.mCSMCSI, IMG_IMG, HWIN_CSMCSI, ATTR_NONE);

  DATA_FN(hwIn.mBOKMI, IMG_IMG, HWIN_BOKMI, ATTR_NONE);
  DATA_FN(hwIn.mBOKPI, IMG_IMG, HWIN_BOKPYI, ATTR_NONE);

#undef DATA_FN
#undef DATA_FN_SHARE
}

template <typename T>
void enumerateHWOut(T& fn, const PEU::HWOut& hwOut,
                    PEU_Stage stage, PEU_Type peuType,
                    const PEU_HwInfo& hwInfo,
                    int32_t batchIdx) {
#define DATA_FN(data, type, port) \
  fn(data.get(), PortParams(PEU_DATA_TYPE::type, PEU_PORT::port, \
                            stage, peuType, hwInfo, batchIdx))
  DATA_FN(hwOut.mWPEO, IMG_IMG, HWOUT_WPEO);
  DATA_FN(hwOut.mWPE_MASKO, IMG_IMG, HWOUT_WPEO_MASKO);
  DATA_FN(hwOut.mWPEO_TNR, IMG_IMG, HWOUT_WPEO_TNR);
  DATA_FN(hwOut.mWPE_MASKO_TNR, IMG_IMG, HWOUT_WPEO_TNR_MASKO);
  DATA_FN(hwOut.mTR_YUV1O, IMG_IMG, HWOUT_TR_YUV1O);
  DATA_FN(hwOut.mTR_YUV2O, IMG_IMG, HWOUT_TR_YUV2O);
  DATA_FN(hwOut.mTR_YUV3O, IMG_IMG, HWOUT_TR_YUV3O);
  DATA_FN(hwOut.mTR_YUV4O, IMG_IMG, HWOUT_TR_YUV4O);
  DATA_FN(hwOut.mTR_YUV5O, IMG_IMG, HWOUT_TR_YUV5O);
  DATA_FN(hwOut.mTR_TIMGO, IMG_IMG, HWOUT_TR_TIMGO);
  DATA_FN(hwOut.mTR_MEO, IMG_IMG, HWOUT_TR_MEO);
  DATA_FN(hwOut.mTR_STT, IMG_STT, HWOUT_TR_STT);
  DATA_FN(hwOut.mME_MV0O, IMG_STT, HWOUT_ME_MV0O);
  DATA_FN(hwOut.mME_MV1O, IMG_STT, HWOUT_ME_MV1O);
  DATA_FN(hwOut.mME_CONFO, IMG_IMG, HWOUT_ME_CONFO);
  DATA_FN(hwOut.mME_MMAPO, IMG_IMG, HWOUT_ME_MMAPO);
  DATA_FN(hwOut.mME_FST, IMG_STT, HWOUT_ME_FST);
  DATA_FN(hwOut.mME_FMB0, IMG_STT, HWOUT_ME_FMB0);
  DATA_FN(hwOut.mME_FMB1, IMG_STT, HWOUT_ME_FMB1);
  DATA_FN(hwOut.mMM_MIL, IMG_STT, HWOUT_MM_MIL);
  DATA_FN(hwOut.mMM_FST, IMG_STT, HWOUT_MM_FST);
  DATA_FN(hwOut.mIMG2O, IMG_IMG, HWOUT_IMG2O);
  DATA_FN(hwOut.mIMG3O, IMG_IMG, HWOUT_IMG3O);
  DATA_FN(hwOut.mIMG4O, IMG_IMG, HWOUT_IMG4O);
  DATA_FN(hwOut.mTNR_WO, IMG_IMG, HWOUT_TNR_WO);
  DATA_FN(hwOut.mTNR_MO, IMG_IMG, HWOUT_TNR_MO);
  DATA_FN(hwOut.mTNR_SO, IMG_STT, HWOUT_TNR_SO);
  DATA_FN(hwOut.mCSMCSO, IMG_IMG, HWOUT_CSMCSO);
  DATA_FN(hwOut.mWDMAO, IMG_IMG, HWOUT_WDMAO);
  DATA_FN(hwOut.mWROTO, IMG_IMG, HWOUT_WROTO);
  DATA_FN(hwOut.mCNRO, IMG_IMG, HWOUT_CNRO);
  DATA_FN(hwOut.mBOKMO, IMG_IMG, HWOUT_BOKMO);
  DATA_FN(hwOut.mWDMAO, IMG_STT, HWOUT_TCCSO_A);  // TCCSO_A
  DATA_FN(hwOut.mWROTO, IMG_STT, HWOUT_TCCSO_B);  // TCCSO_B
#undef DATA_FN
}

template <typename T>
void enumerateWMPIn(T& fn, const PEU::WMPIn& wmpIn,
                    PEU_Stage stage, PEU_Type peuType,
                    const PEU_HwInfo& hwInfo) {
#define DATA_FN(data, type, port) \
  fn(data.get(), PortParams(PEU_DATA_TYPE::type, PEU_PORT::port, stage, \
                            peuType, hwInfo))
  DATA_FN(wmpIn.mWMPI, IMG_IMG, WMPI);
#undef DATA_FN
}

template <typename T>
void enumerateWMPOut(T& fn, const PEU::WMPOut& wmpOut,
                     PEU_Stage stage, PEU_Type peuType,
                     const PEU_HwInfo& hwInfo) {
#define DATA_FN(data, type, port) \
  fn(data.get(), PortParams(PEU_DATA_TYPE::type, PEU_PORT::port, stage, \
                            peuType, hwInfo))
  DATA_FN(wmpOut.mWMP2O, IMG_IMG, WMP2O);
  DATA_FN(wmpOut.mWMP3O, IMG_IMG, WMP3O);
  DATA_FN(wmpOut.mWMP4O, IMG_IMG, WMP4O);
#undef DATA_FN
}

template <typename T>
void enumerateSYSOut(T& fn, const PEU::SYSOut& sysOut,
                     PEU_Stage stage, PEU_Type peuType) {
#define DATA_FN(data, type, port) \
  fn(data.get(), PortParams(PEU_DATA_TYPE::type, PEU_PORT::port, \
                            stage, peuType))
  DATA_FN(sysOut.mZERO, IMG_SYS, SYS_ZERO);
  DATA_FN(sysOut.mGYRO, IMG_SYS, SYS_GYRO);
#undef DATA_FN
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_ENUMERATE_H_
