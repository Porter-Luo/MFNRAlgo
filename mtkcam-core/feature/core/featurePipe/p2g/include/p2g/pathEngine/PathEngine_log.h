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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_LOG_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_LOG_H_

#ifdef _LOCAL_HOST_UT_
#include "ut_dep/depend_log.h"
#else
#include "mtkcam_dep/depend_log.h"
#endif  // _LOCAL_HOST_UT_

#include "PathEngine_type.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

#ifndef P2G_TO_STR
#define P2G_TO_STR
inline const char* toStr(const char* str) {
  return str ? str : "";
}
#endif  // P2G_TO_STR

template <typename Log>
void PoolTable::print(Log& log) const {
  mFull.print(log);
  mWMP_F1.print(log);
  mWMP_ME.print(log);
  mWMP_AISEG.print(log);
  mP1_F0.print(log);
  mP1_F1.print(log);

  mME_GYRO_FST.print(log);

  mIMG2O_PFT.print(log);
  mME_IN.print(log);
  mME_MV0.print(log);
  mME_MV1.print(log);
  mME_FST.print(log);
  mME_CONF.print(log);
  mME_MMAP.print(log);
  mME_MMAP_HACK.print(log);
  mME_MMAP_DIP.print(log);
  mME_FMB0.print(log);
  mME_FMB1.print(log);
  mME_GYRO.print(log);
  mMM_MIL.print(log);
  mMM_FST.print(log);

  mFWME_FST.print(log);

  mTNR_CONF.print(log);
  mTNR_MMAP.print(log);
  mIDI.print(log);
  mWT0.print(log);
  mWT1.print(log);
  mTNR_SO.print(log);
  mIMG4O_F0.print(log);
  mIMG4O_F1.print(log);
  mIMG2O_INK.print(log);

  mCSMCSO.print(log);
  mWPEO.print(log);
  mWPETO.print(log);
  mWPEO_F1.print(log);
  mWPEO_AISEG.print(log);
#pragma push_macro("PRINT_POOLS")
#define PRINT_POOLS(name)             \
  for (const auto& pool : name) {     \
    pool.print(log);                  \
  }                                   \

  PRINT_POOLS(mIMG3O_FN);
  PRINT_POOLS(mIMG2O_FN);
  PRINT_POOLS(mTNRMO_FN);
  PRINT_POOLS(mVBI_FN);

#pragma pop_macro("PRINT_POOLS")

  mTRAW_STT.print(log);

  mDIP_TUN.print(log);
  mPMDP_TUN.print(log);
  mPQDIP_TUN.print(log);
  mME_TUN.print(log);
  mTRAW_TUN.print(log);

  mNRX.print(log);
  mBMP_F1.print(log);
  mBMP_F0.print(log);
  mCNRO_F0.print(log);
  mCNRO_F1.print(log);
  mBOKMO_F0.print(log);
  mBOKMO_F1.print(log);
}

template <typename Log>
void FrameSetting::print(Log& log, const char* prefix) const {
  log.print("%sReq(#%d) TNR(#%d/reset=%d/off=%d/zoomIMG3O=%d) LowPower(%d)"
            " sID(%d) inSize=(%dx%d) TNC reset(%d)"
            " mSkipTncso(%d) mImg2oType(%s)",
            toStr(prefix), mReqNo, mTNRFrameNo, mResetTNR, mTNROff,
            mAllowZoomIMG3O, mLowPowerSwitch, mSensorID.u32(),
            mInSize.w, mInSize.h, mResetTNC,
            mSkipTncso, toName(mImg2oType));
  log.print("\nSync:\n");
  P2G::print(log, mPassData, " passData:");
}

template <typename Log>
void IO_InData::print(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printMeta(log, mAppInMeta, "appIn");
  printMeta(log, mHalInMeta, "halIn");
  printImg(log, mP1_F0, "p1_f0", true);
  printImg(log, mP1_F1, "p1_f1", true);
  printImg(log, mP1_ME, "p1_me", true);
  printImg(log, mP1_ME_PREV, "p1_me_prev", true);
  printImg(log, mP1_STT, "p1_stt");
  printImg(log, mWMP_F0, "wmp_f0");
  printImg(log, mME_EIS_MV, "me_eis_mv");
  printImg(log, mAISEGMAP, "aisegmap");
  printImg(log, mBMP_F0, "blurmap_f0");
  printImg(log, mBMP_F1, "blurmap_f1");

  printImg(log, mME_L0, "me_l0");
  printImg(log, mME_L1, "me_l1");
  printImg(log, mME_L0_PREV, "me_l0_p");
  printImg(log, mME_L1_PREV, "me_l1_p");
  printImg(log, mME_MV0, "me_mv0");
  printImg(log, mME_MV1, "me_mv1");
  printImg(log, mME_MV0_PREV, "me_mv0_p");
  printImg(log, mME_MV1_PREV, "me_mv1_p");
  printImg(log, mME_FMB0, "me_fmb0");
  printImg(log, mME_FMB1, "me_fmb1");
}

template <typename Log>
void IO_OutData::print(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printImg(log, mFull, "full");
  printImg(log, mIMG2O, "img2o");
  printImg(log, mIMG3O, "img3o");
  printImg(log, mMMAPO, "me_mmap");
  printImg(log, mCONFO, "me_conf");
  printMeta(log, mAppOutMeta, "appOut");
  printMeta(log, mExAppOutMeta, "exAppOut");
  printMeta(log, mHalOutMeta, "halOut");
  log.print("out(%zu)[", mOut.size());
  for (unsigned i = 0, n = mOut.size(); i < n; ++i) {
    printImg(log, mOut[i], i == n - 1 ? NULL : ",");
  }
  log.print("]\n");
}

template <typename Log>
void IO_LoopData::print(Log& log, const char* prefix) const {
  log.print("%sInSize(%dx%d), cropUnion(%d,%d,%dx%d)",
            toStr(prefix), mInSize.w, mInSize.h,
            mCropUnion.p.x, mCropUnion.p.y, mCropUnion.s.w, mCropUnion.s.h);
  printImg(log, mWMP_F0, "wmp_f0");
  printImg(log, mME_L0, "me0");
  printImg(log, mME_L0_PFT, "me0_pft");
  printImg(log, mME_L1, "me1");
  printImg(log, mFWME_A_FST, "me_fwme_a_fst");
  printImg(log, mMM_FST, "me_mm_fst");
  printImg(log, mME_A_MV0, "me_mv0_a");
  printImg(log, mME_A_MV1, "me_mv1_a");
  printImg(log, mME_B_MV0, "me_mv0_b");
  printImg(log, mME_B_MV1, "me_mv1_b");
  printImg(log, mME_A_FST, "me_a_fst");
  printImg(log, mME_B_FST, "me_b_fst");
  printImg(log, mME_A_FST_N2, "me_a_fst_n2");
  printImg(log, mME_B_FST_N2, "me_b_fst_n2");

  printImg(log, mTNR_SO_F0, "tnrso");
  printImg(log, mIMG4O_F0, "img4o_f0");
  printImg(log, mIMG4O_F1, "img4o_f1");
  printImg(log, mNRX_F1_IN, "nrx_f1_in");
  printImg(log, mCSMCSO, "csmcso");
  for (const LazyImg& img : mTNR_WO_FN) {
    printImg(log, img, "wo");
  }
  printImg(log, mTRAW_STT, "traw_stt");

  printImg(log, mTRAW_STT_N2, "traw_stt_2");

  log.print("Sync:\n");
  printSync(log, mDIP_F1_SYNC, "");
  printSync(log, mME_FST_SYNC, "");
  printSync(log, mME_FST_SYNC_N2, "N2");
  printSync(log, mMM_FST_SYNC, "");
  printSync(log, mAICOLOR_CSMCSO_SYNC, "");
  printSync(log, mAICOLOR_CSMCSO_SYNC_N2, "N2");
  printSync(log, mTRAW_STT_SYNC, "");
  printSync(log, mTRAW_STT_SYNC_N2, "N2");
  printSync(log, mP2A_ENQ_DONE, "");
  printSync(log, mME_ENQ_DONE, "");
  printSync(log, mDS_ENQ_DONE, "");
  printSync(log, mDIP_ENQ_DONE, "");
  printSync(log, mME_W_DIP_ENQ, "");
  printSync(log, mME_W_DS_ENQ, "");
}

template <typename Log>
void IO::print(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  mFrameSetting.print(log, "\n[IO:FRAME] ");
  mIn.print(log, "\n[IO:IN] ");
  mOut.print(log, "\n[IO:OUT] ");
  if (mLoopIn)
    mLoopIn->print(log, "\n[IO:LOOP_IN] ");
  if (mLoopOut)
    mLoopOut->print(log, "\n[IO:LOOP_OUT] ");
}

template <typename Log>
void PEU_AttrSet::print(Log& log, const char* prefix) const {
  bool first = true;
  ATTR_INT_T index = 0;

  log.print("%s[(%d)", toStr(prefix), mAttr);
  for (uint32_t attr = mAttr; attr; attr >>= 1) {
    if (attr & 0x01) {
      log.print("%s%s", first ? "" : "|", toName(static_cast<Attr>(index)));
      first = false;
    }
    ++index;
  }
  log.print("]");
}

template <typename Log>
void PEU_HWIn::print(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  log.print(" VipiCrop(%d,%d,%dx%d)",
            mVIPICrop.p.x, mVIPICrop.p.y, mVIPICrop.s.w, mVIPICrop.s.h);
  printSync(log, mWait, "hw_wait");
  printImg(log, mIMGI, "imgi");
  printImg(log, mTuning, "tun");
  printImg(log, mP1_STT, "p1STT");

  log.print(" is_wpei_mmap=%d ", mIS_VECI_MMAP);
  printImg(log, mWPEI, "wpei");
  printImg(log, mVECI, "veci");
  log.print(" is_wpei_tnr_mmap=%d ", mIS_VECI_TNR_MMAP);
  printImg(log, mWPEI_TNR, "tnr_wpei");
  printImg(log, mVECI_TNR, "tnr_veci");

  printImg(log, mME_C0, "me_c0");
  printImg(log, mME_C1, "me_c1");
  printImg(log, mME_P0, "me_p0");
  printImg(log, mME_P1, "me_p1");
  printImg(log, mME_A_FST, "me_a_fst");
  printImg(log, mME_A_FMB0, "me_a_fmb0");
  printImg(log, mME_A_FMB1, "me_a_fmb1");
  printImg(log, mME_A_MV0, "me_a_mv0");
  printImg(log, mME_A_MV1, "me_a_mv1");
  printImg(log, mME_A_MV0_P, "me_a_mv0_p");
  printImg(log, mME_A_MV1_P, "me_a_mv1_p");
  printImg(log, mME_B_MV0_P, "me_b_mv0_p");
  printImg(log, mME_B_MV1_P, "me_b_mv1_p");
  printImg(log, mME_MIL, "me_mil");
  printImg(log, mME_GYRO, "me_gyro");
  printImg(log, mMM_FST, "mm_fst");
  printImg(log, mICGYRO_MIL, "icgyro_mm_mil");
  printImg(log, mICGYRO_MM_FST, "icgyro_mm_fst");
  printImg(log, mFWME_A_FST, "me_fwme_a_fst");

  printImg(log, mVIPI, "vipi");
  printImg(log, mRECI, "reci");
  printImg(log, mRECI_D2, "reci_d2");
  printImg(log, mRECI_D3, "reci_d3");
  printImg(log, mTNR_WI, "tnr_wi");
  printImg(log, mTNR_MI, "tnr_mi");
  printImg(log, mTNR_SI, "tnr_si");
  printImg(log, mTNR_CI, "tnr_ci");
  printImg(log, mTNR_LI, "tnr_li");
  printImg(log, mTNR_VBI, "tnr_vbi");
  printImg(log, mCSMCSI, "csmcsi");
  printImg(log, mBOKPI, "bok_pi");
  printImg(log, mBOKMI, "bok_mi");
}

template <typename Log>
void PEU_HWIn::printLinkInfo(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printDstLink(log, mWait, "hw_wait");
  printDstLink(log, mIMGI, "imgi");
  printDstLink(log, mTuning, "tun");
  printDstLink(log, mP1_STT, "p1STT");

  printDstLink(log, mWPEI, "wpei");
  printDstLink(log, mVECI, "veci");
  printDstLink(log, mWPEI_TNR, "tnr_wpei");
  printDstLink(log, mVECI_TNR, "tnr_veci");

  printDstLink(log, mME_C0, "me_c0");
  printDstLink(log, mME_C1, "me_c1");
  printDstLink(log, mME_P0, "me_p0");
  printDstLink(log, mME_P1, "me_p1");
  printDstLink(log, mME_A_FST, "me_a_fst");
  printDstLink(log, mME_A_FMB0, "me_a_fmb0");
  printDstLink(log, mME_A_FMB1, "me_a_fmb1");
  printDstLink(log, mME_A_MV0, "me_a_mv0");
  printDstLink(log, mME_A_MV1, "me_a_mv1");
  printDstLink(log, mME_A_MV0_P, "me_a_mv0_p");
  printDstLink(log, mME_A_MV1_P, "me_a_mv1_p");
  printDstLink(log, mME_B_MV0_P, "me_b_mv0_p");
  printDstLink(log, mME_B_MV1_P, "me_b_mv1_p");
  printDstLink(log, mME_MIL, "me_mil");
  printDstLink(log, mME_GYRO, "me_gyro");
  printDstLink(log, mMM_FST, "mm_fst");
  printDstLink(log, mICGYRO_MIL, "icgyro_mm_mil");
  printDstLink(log, mICGYRO_MM_FST, "icgyro_mm_fst");
  printDstLink(log, mFWME_A_FST, "me_fwme_a_fst");

  printDstLink(log, mVIPI, "vipi");
  printDstLink(log, mRECI, "reci");
  printDstLink(log, mRECI_D2, "reci_d2");
  printDstLink(log, mRECI_D3, "reci_d3");
  printDstLink(log, mTNR_WI, "tnr_wi");
  printDstLink(log, mTNR_MI, "tnr_mi");
  printDstLink(log, mTNR_SI, "tnr_si");
  printDstLink(log, mTNR_CI, "tnr_ci");
  printDstLink(log, mTNR_LI, "tnr_li");
  printDstLink(log, mTNR_VBI, "tnr_vbi");
  printDstLink(log, mCSMCSI, "csmcsi");
  printDstLink(log, mBOKPI, "bok_pi");
  printDstLink(log, mBOKMI, "bok_mi");
}

template <typename Log>
void PEU_HWOut::print(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);

  printSync(log, mNotify, "hw_notify");
  printSync(log, mEnqueNotify, "hw_EnqNotify");
  printImg(log, mWPEO, "wpeo");
  printImg(log, mWPEO_TNR, "wpeo_tnr");

  printImg(log, mTR_YUV1O, "yuv1o");
  printImg(log, mTR_YUV2O, "yuv2o");
  printImg(log, mTR_YUV3O, "yuv3o");
  printImg(log, mTR_YUV4O, "yuv4o");
  printImg(log, mTR_YUV5O, "yuv5o");
  printImg(log, mTR_MEO, "meo");
  printImg(log, mTR_STT, "traw_stt");

  printImg(log, mME_MV0O, "me_mv0o");
  printImg(log, mME_MV1O, "me_mv1o");
  printImg(log, mME_CONFO, "me_confo");
  printImg(log, mME_MMAPO, "me_mmapo");
  printImg(log, mME_FST, "me_fst");
  printImg(log, mME_FMB0, "me_fmb0");
  printImg(log, mME_FMB1, "me_fmb1");

  printImg(log, mMM_MIL, "mm_mil");
  printImg(log, mMM_FST, "mm_fst");

  printImg(log, mIMG2O, "img2o");
  printImg(log, mIMG3O, "img3o");
  printImg(log, mIMG4O, "img4o");
  printImg(log, mTNR_WO, "tnr_wo");
  printImg(log, mTNR_MO, "tnr_mo");
  printImg(log, mTNR_SO, "tnr_so");
  printImg(log, mCSMCSO, "csmcso");
  printImg(log, mCNRO, "cnro");
  printImg(log, mBOKMO, "bokmo");

  printImg(log, mWDMAO, "wdmao");
  printImg(log, mWROTO, "wroto");
}

template <typename Log>
void PEU_HWOut::printLinkInfo(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);

  printDstLink(log, mNotify, "hw_notify");
  printDstLink(log, mEnqueNotify, "hw_EnqNotify");
  printDstLink(log, mWPEO, "wpeo");
  printDstLink(log, mWPEO_TNR, "wpeo_tnr");

  printDstLink(log, mTR_YUV1O, "yuv1o");
  printDstLink(log, mTR_YUV2O, "yuv2o");
  printDstLink(log, mTR_YUV3O, "yuv3o");
  printDstLink(log, mTR_YUV4O, "yuv4o");
  printDstLink(log, mTR_YUV5O, "yuv5o");
  printDstLink(log, mTR_MEO, "meo");
  printDstLink(log, mTR_STT, "traw_stt");

  printDstLink(log, mME_MV0O, "me_mv0o");
  printDstLink(log, mME_MV1O, "me_mv1o");
  printDstLink(log, mME_CONFO, "me_confo");
  printDstLink(log, mME_MMAPO, "me_mmapo");
  printDstLink(log, mME_FST, "me_fst");
  printDstLink(log, mME_FMB0, "me_fmb0");
  printDstLink(log, mME_FMB1, "me_fmb1");

  printDstLink(log, mMM_MIL, "mm_mil");
  printDstLink(log, mMM_FST, "mm_fst");

  printDstLink(log, mIMG2O, "img2o");
  printDstLink(log, mIMG3O, "img3o");
  printDstLink(log, mIMG4O, "img4o");
  printDstLink(log, mTNR_WO, "tnr_wo");
  printDstLink(log, mTNR_MO, "tnr_mo");
  printDstLink(log, mTNR_SO, "tnr_so");
  printDstLink(log, mCSMCSO, "csmcso");
  printDstLink(log, mCNRO, "cnro_f1");
  printDstLink(log, mBOKMO, "bokmo");

  printDstLink(log, mWDMAO, "wdmao");
  printDstLink(log, mWROTO, "wroto");
}

template <typename Log>
void PEU_SWIn::print(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printSync(log, mWait, "sw_wait");
  printMeta(log, mAppInMeta, "appIn");
  printMeta(log, mHalInMeta, "halIn");
  printImg(log, mP1_STT, "p1_stt");
  printImg(log, mTR_STT, "traw_stt");
  printImg(log, mSW_HIST, "sw_hist");
  printImg(log, mISP_WPE_MAP, "isp_wmp");
  printImg(log, mEIS_WPE_MAP, "eis_wmp");
  printImg(log, mEIS_WPE_MAP_P, "eis_wmp_p");
  printImg(log, mCSMCSI_FW, "csmcsi_fw");
  printImg(log, mCSMCSI_FW_DUMMY, "csmcsi_fw_dummy");
  printImg(log, mCSMCSO_FW, "csmcso_fw");

  printImg(log, mME_GYRO, "me_gyro");
  printImg(log, mME_EIS_MV, "me_eis_mv");
  printImg(log, mFWME_A_FST_P, "me_fwme_a_fst_p");
  printImg(log, mFWME_A_FST, "me_fwme_a_fst");
  printImg(log, mMM_FST_P, "me_mm_fst_p");
  printImg(log, mME_A_FST_P, "me_a_fst_p");
  printImg(log, mME_B_FST_P, "me_b_fst_p");
  printImg(log, mME_A_FST, "me_a_fst");
  printImg(log, mME_A_FMB0, "me_a_fmb0");
  printImg(log, mME_A_TUN, "me_a_tun");

  printImg(log, mWMRI, "wmri");
  printImg(log, mWMR_SRC_WIN, "wmr_src_win");
  printImg(log, mWMR_DST_WIN, "wmr_dst_win");
  log.print(" wmrSrcWOUT(%dx%d), wmrDstWOUT(%dx%d)",
            mWMR_SRC_WOUT_S.w, mWMR_SRC_WOUT_S.h,
            mWMR_DST_WOUT_S.w, mWMR_DST_WOUT_S.h);
  printImg(log, mP1_F0, "p1_f0");
  if (mColorSpace != mcam::Dataspace::UNKNOWN) {
    log.print("ColorSpace: %s\n",
              mcam::queryDataspaceName(mColorSpace).c_str());
  }
}

template <typename Log>
void PEU_SWIn::printLinkInfo(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printDstLink(log, mWait, "sw_wait");
  printDstLink(log, mAppInMeta, "appIn");
  printDstLink(log, mHalInMeta, "halIn");
  printDstLink(log, mP1_STT, "p1_stt");
  printDstLink(log, mTR_STT, "traw_stt");
  printDstLink(log, mSW_HIST, "sw_hist");
  printDstLink(log, mISP_WPE_MAP, "isp_wmp");
  printDstLink(log, mEIS_WPE_MAP, "eis_wmp");
  printDstLink(log, mEIS_WPE_MAP_P, "eis_wmp_p");
  printDstLink(log, mCSMCSI_FW, "csmcsi_fw");
  printDstLink(log, mCSMCSI_FW_DUMMY, "csmcsi_fw_dummy");
  printDstLink(log, mCSMCSO_FW, "csmcso_fw");

  printDstLink(log, mME_GYRO, "me_gyro");
  printDstLink(log, mME_EIS_MV, "me_eis_mv");
  printDstLink(log, mFWME_A_FST_P, "me_fwme_a_fst_p");
  printDstLink(log, mFWME_A_FST, "me_fwme_a_fst");
  printDstLink(log, mMM_FST_P, "me_mm_fst_p");
  printDstLink(log, mME_A_FST_P, "me_a_fst_p");
  printDstLink(log, mME_B_FST_P, "me_b_fst_p");
  printDstLink(log, mME_A_FST, "me_a_fst");
  printDstLink(log, mME_A_FMB0, "me_a_fmb0");
  printDstLink(log, mME_A_TUN, "me_a_tun");

  printDstLink(log, mWMRI, "wmri");
  printDstLink(log, mWMR_SRC_WIN, "wmr_src_win");
  printDstLink(log, mWMR_DST_WIN, "wmr_dst_win");
}

template <typename Log>
void PEU_SWOut::print(Log& log, const char* prefix) const {
  if (prefix) {
    log.print("%s", prefix);
  }
  printSync(log, mNotify, "hw_notify");
  printMeta(log, mAppOutMeta, "appOut");
  printMeta(log, mExAppOutMeta, "exAppOut");
  printMeta(log, mHalOutMeta, "halOut");
  printImg(log, mTuning, "tun");

  printImg(log, mFWME_A_FST, "me_fwme_a_fst");
  printImg(log, mICGYRO_MV, "icgyro_mv");
  printImg(log, mICGYRO_MIL, "icgyro_mm_mil");
  printImg(log, mICGYRO_MM_FST, "icgyro_mm_fst");
  printImg(log, mICGYRO_FST, "icgyro_fst");

  printImg(log, mFWMM_FST, "me_fwmm_fst");
  printImg(log, mFWMM_MIL, "me_fwmm_mil");

  printImg(log, mWMRO, "wmro");
}

template <typename Log>
void PEU_SWOut::printLinkInfo(Log& log, const char* prefix) const {
  if (prefix) {
    log.print("%s", prefix);
  }
  printDstLink(log, mNotify, "hw_notify");
  printDstLink(log, mAppOutMeta, "appOut");
  printDstLink(log, mExAppOutMeta, "exAppOut");
  printDstLink(log, mHalOutMeta, "halOut");
  printDstLink(log, mTuning, "tun");

  printDstLink(log, mFWME_A_FST, "me_fwme_a_fst");
  printDstLink(log, mICGYRO_MV, "icgyro_mv");
  printDstLink(log, mICGYRO_MIL, "icgyro_mm_mil");
  printDstLink(log, mICGYRO_MM_FST, "icgyro_mm_fst");
  printDstLink(log, mICGYRO_FST, "icgyro_fst");

  printDstLink(log, mFWMM_FST, "me_fwmm_fst");
  printDstLink(log, mFWMM_MIL, "me_fwmm_mil");

  printDstLink(log, mWMRO, "wmro");
}

template <typename Log>
void PEU_WMPIn::print(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printImg(log, mWMPI, "wmpi");
}

template <typename Log>
void PEU_WMPIn::printLinkInfo(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printDstLink(log, mWMPI, "wmpi");
}

template <typename Log>
void PEU_WMPOut::print(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printImg(log, mWMP2O, "wmp2o");
  printImg(log, mWMP3O, "wmp3o");
  printImg(log, mWMP4O, "wmp4o");
}

template <typename Log>
void PEU_WMPOut::printLinkInfo(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printDstLink(log, mWMP2O, "wmp2o");
  printDstLink(log, mWMP3O, "wmp3o");
  printDstLink(log, mWMP4O, "wmp4o");
}

template <typename Log>
void PEU_SYSOut::print(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printImg(log, mZERO, "zero");
  printImg(log, mGYRO, "gyro");
}

template <typename Log>
void PEU_SYSOut::printLinkInfo(Log& log, const char* prefix) const {
  if (prefix)
    log.print("%s", prefix);
  printDstLink(log, mZERO, "zero");
  printDstLink(log, mGYRO, "gyro");
}

template <typename Log>
void PEU::print(Log& log, const char* prefix) const {
  log.print("%sstage(%s) RInSize(%dx%d)", toStr(prefix), toName(mStage),
            mRealInSize.w, mRealInSize.h);
  if (mNotifyFences.size())
    log.print(" [NotifyFences]");
  mNotifyFences.print(log);
  if (mWaitFences.size())
    log.print(" [WaitFences]");
  mWaitFences.print(log);

  if (mDSInfo)
    mDSInfo.print(log, " [DSInfo]");
  mHwInfo.print(log, " [HwInfo]");
  if (mAttrSet)
    mAttrSet.print(log, " [Attr] ");
  if (isSW())
    mSWIn.print(log, " [SWIn]");
  if (isSW())
    mSWOut.print(log, " [SWOut]");
  if (isHW())
    mHWIn.print(log, " [HWIn]");
  if (isHW())
    mHWOut.print(log, " [HWOut]");
  if (isWMP())
    mWMPIn.print(log, " [WMPIn]");
  if (isWMP())
    mWMPOut.print(log, " [WMPOut]");
  if (isSYS())
    mSYSOut.print(log, " [SYSOut]");
}

template <typename Log>
void PEU::printLinkInfo(Log& log, const char* prefix) const {
  log.print("[printDstLink]%sLink info stage(%s)\n",
            toStr(prefix), toName(mStage));
  if (isSW()) {
    mSWIn.printLinkInfo(log, " [SWIn]");
  }
  if (isSW()) {
    mSWOut.printLinkInfo(log, " [SWOut]");
  }
  if (isHW()) {
    mHWIn.printLinkInfo(log, " [HWIn]");
  }
  if (isHW()) {
    mHWOut.printLinkInfo(log, " [HWOut]");
  }
  if (isWMP()) {
    mWMPIn.printLinkInfo(log, " [WMPIn]");
  }
  if (isWMP()) {
    mWMPOut.printLinkInfo(log, " [WMPOut]");
  }
  if (isSYS()) {
    mSYSOut.printLinkInfo(log, " [SYSOut]");
  }
  printDstLink(log, mFrameDone, "mFrameDone");
  printDstLink(log, mNotifyFences, "mNotifyFences");
  printDstLink(log, mWaitFences, "mWaitFences");
}

template <typename Log>
void Path::print(Log& log, const char* prefix) const {
  log.print("%sPEUs(%zu):", toStr(prefix), mPEUs.size());
  unsigned i = 0;
  for (const auto& peu : mPEUs) {
    log.print("\n[%d]:", i);
    peu.print(log);
    ++i;
  }
}

template <typename Log>
void RefPath::print(Log& log, const char* prefix) const {
  mpPath->print(log, prefix);
}

template <typename Log>
void PathTable::print(Log& log, const char* prefix) const {
  log.print("%sPaths(%zu):", toStr(prefix), mPaths.size());
  unsigned i = 0;
  for (const auto& path : mPaths) {
    log.print("\n[%d]:", i);
    path.print(log);
    ++i;
  }
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_PATHENGINE_LOG_H_
