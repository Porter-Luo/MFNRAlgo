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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "msyuv_sw2hw"

#ifndef _MSYUV_UNIT_TEST
// utils
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG
#endif  // _MSYUV_UNIT_TEST

#include <msyuv_sw2hw.h>
#include <fw_msyuv.h>
#include <algorithm>

#define REGTBL_TO_READ_SWREG(SPREFIX, NSTRUCT, GPREFIX, RPREFIX, REG, GROUP, \
                             SWCLS, TYPE, DEF, MIN, MAX) \
  SPREFIX##REG = NSTRUCT.RPREFIX##REG;

#define REGTBL_TO_READ_HWREG(SPREFIX, NSTRUCT, GPREFIX, RPREFIX, REG, GROUP, \
                             SWCLS, TYPE, DEF, MIN, MAX) \
  SPREFIX##REG = NSTRUCT.GPREFIX##GROUP.bits.RPREFIX##REG;

#define REGTBL_TO_WRITE_HWREG(SPREFIX, NSTRUCT, GPREFIX, RPREFIX, REG, GROUP, \
                              SWCLS, TYPE, DEF, MIN, MAX) \
  NSTRUCT.GPREFIX##GROUP.bits.RPREFIX##REG = SPREFIX##REG;

#define REGTBL_TO_LOG_SWREG(SPREFIX, NSTRUCT, GPREFIX, RPREFIX, REG, GROUP, \
                            SWCLS, TYPE, DEF, MIN, MAX) \
  MTKISPHAL_LOGD("[%s] %s = %d \n", __FUNCTION__, #RPREFIX#REG, \
                 SPREFIX##REG);

#ifndef _MSYUV_UNIT_TEST
#define REGTBL_TO_TUNING_SWREG(SPREFIX, NSTRUCT, GPREFIX, RPREFIX, REG, \
                            GROUP, SWCLS, TYPE, DEF, MIN, MAX) \
  { \
    std::string cmd = std::string("vendor.debug.fw_msyuv.") \
                    + std::string(#RPREFIX#REG); \
    std::transform(cmd.begin(), cmd.end(), cmd.begin(), \
    [](unsigned char c){ return std::tolower(c); }); \
    int tmp = SPREFIX##REG; \
    getPropInt(cmd.c_str(), &tmp, tmp); \
    SPREFIX##REG = tmp; \
  }
#else
#define REGTBL_TO_TUNING_SWREG(SPREFIX, NSTRUCT, GPREFIX, RPREFIX, REG, \
                            GROUP, SWCLS, TYPE, DEF, MIN, MAX) \
  { \
    std::string cmd = std::string("vendor.debug.fw_msyuv.") \
                    + std::string(#RPREFIX#REG); \
    std::transform(cmd.begin(), cmd.end(), cmd.begin(), \
    [](unsigned char c){ return std::tolower(c); }); \
    printf("%s\n", cmd.c_str()); \
  }
#endif

MINT32 signed2Unsigned(MINT32 num, MINT32 bitDepth) {
  return (num < 0) ? num + (1 << bitDepth) : num;
}

MINT32 unsigned2Signed(MINT32 num, MINT32 bitDepth) {
  return (num < ((1 << bitDepth) >> 1)) ? num : num - (1 << bitDepth);
}

namespace NSIspTuning {

MVOID MSYUV_SW2HW(MINT32 mode,      // 0: MFNR, 1: MCNR, 2: LPNR
                  MINT32 dsMode,    // 0: DS2, 1: DS4, 2: DS42
                  MINT32 numFrame,  // Number of frames used in MFNR
                  MINT32 scale,     // Scale index (0~5)

                  // Interpolated MSYUV SW registers
                  isp_msyuvmssnr_Param const& rMSYUV_MSSNR,
                  isp_msyuvmssnrs_Param const& rMSYUV_MSSNRS,
                  isp_msyuvmscnr_Param const& rMSYUV_MSCNR,
                  isp_msyuvmsabf_Param const& rMSYUV_MSABF,
                  isp_msyuvmsccr_Param const& rMSYUV_MSCCR,
                  isp_msyuvmsee_Param const& rMSYUV_MSEE,

                  // Interpolated SW_TNR SW registers
                  isp_swtnr_Param const& rSW_TNR,

                  // Interpolated F0 HW registers & converted HW registers
                  mtk_img_uapi_regmap_raw_snr& rSNR,
                  mtk_img_uapi_regmap_raw_snrs& rSNRS,
                  mtk_img_uapi_regmap_raw_cnr& rCNR,
                  mtk_img_uapi_regmap_raw_ee& rEE,

                  // SW tags
                  RegisterMsyuvSwtag* pRegisterMsyuvSwtag) {
#ifndef _MSYUV_UNIT_TEST
  MBOOL bEnagleLog = MFALSE;
  getPropInt("vendor.debug.fw_msyuv.enable", &bEnagleLog, 0);

  if (bEnagleLog) {
    MTKISPHAL_LOGD("[%s] MSYUV_SW2HW In w/"
                   " (mode, dsMode, numFrame, scale) = (%d, %d, %d, %d)",
                   __FUNCTION__,
                   mode,
                   dsMode,
                   numFrame,
                   scale);
  }
#endif

  // Initialization
  rSNR.SNR_TNR_GAIN1.bits.SNR_TNR_GAIN_MIN_RATIO = 255;
  rSNR.SNR_TNR_GAIN1.bits.SNR_TNR_GAIN0 = 16;
  rSNR.SNR_TNR_GAIN1.bits.SNR_TNR_GAIN1 = 16;
  rSNR.SNR_TNR_GAIN1.bits.SNR_TNR_GAIN2 = 16;
  rSNR.SNR_TNR_GAIN2.bits.SNR_TNR_GAIN3 = 16;
  rSNR.SNR_TNR_GAIN2.bits.SNR_TNR_GAIN4 = 16;
  rSNR.SNR_TNR_GAIN2.bits.SNR_TNR_GAIN5 = 16;
  rSNR.SNR_TNR_GAIN2.bits.SNR_TNR_GAIN6 = 16;
  rSNR.SNR_TNR_GAIN3.bits.SNR_TNR_GAIN7 = 16;
  rSNR.SNR_TNR_GAIN3.bits.SNR_TNR_GAIN8 = 16;
  rSNR.SNR_TNR_GAIN3.bits.SNR_TNR_BLD_MIN_RATIO = 255;
  rSNR.SNR_TNR_GAIN3.bits.SNR_TNR_BLD0 = 16;
  rSNR.SNR_TNR_GAIN4.bits.SNR_TNR_BLD1 = 16;
  rSNR.SNR_TNR_GAIN4.bits.SNR_TNR_BLD2 = 16;
  rSNR.SNR_TNR_GAIN4.bits.SNR_TNR_BLD3 = 16;
  rSNR.SNR_TNR_GAIN4.bits.SNR_TNR_BLD4 = 16;
  rSNR.SNR_TNR_GAIN5.bits.SNR_TNR_BLD5 = 16;
  rSNR.SNR_TNR_GAIN5.bits.SNR_TNR_BLD6 = 16;
  rSNR.SNR_TNR_GAIN5.bits.SNR_TNR_BLD7 = 16;
  rSNR.SNR_TNR_GAIN5.bits.SNR_TNR_BLD8 = 16;
  rSNR.SNR_TNR_GAIN6.bits.SNR_TNR_C_GAIN = 16;
  rSNR.SNR_TNR_GAIN6.bits.SNR_TNR_CEN_GAIN = 16;

  // Read registers: MSYUV_TOP
  RegisterMsyuvTop iRegMsyuvTop;
  iRegMsyuvTop.MSYUV_MODE = mode;
  iRegMsyuvTop.MSYUV_DS_MODE = dsMode;
  iRegMsyuvTop.MSYUV_NUM_FRAME = numFrame;

  // Read registers: MSYUV_MSSNR
  RegisterMsyuvMssnr iRegMsyuvMssnr;
  REGTBL_MSYUV_MSSNR_F0(REGTBL_TO_READ_SWREG, iRegMsyuvMssnr.MSYUV_F0_SNR_,
    rMSYUV_MSSNR, , MSYUV_F0_SNR_)
  REGTBL_MSYUV_MSSNR_F1(REGTBL_TO_READ_SWREG, iRegMsyuvMssnr.MSYUV_F1_SNR_,
    rMSYUV_MSSNR, , MSYUV_F1_SNR_)
  REGTBL_MSYUV_MSSNR_F2(REGTBL_TO_READ_SWREG, iRegMsyuvMssnr.MSYUV_F2_SNR_,
    rMSYUV_MSSNR, , MSYUV_F2_SNR_)
  REGTBL_MSYUV_MSSNR_F3(REGTBL_TO_READ_SWREG, iRegMsyuvMssnr.MSYUV_F3_SNR_,
    rMSYUV_MSSNR, , MSYUV_F3_SNR_)
  REGTBL_MSYUV_MSSNR_F4(REGTBL_TO_READ_SWREG, iRegMsyuvMssnr.MSYUV_F4_SNR_,
    rMSYUV_MSSNR, , MSYUV_F4_SNR_)
  REGTBL_MSYUV_MSSNR_F5(REGTBL_TO_READ_SWREG, iRegMsyuvMssnr.MSYUV_F5_SNR_,
    rMSYUV_MSSNR, , MSYUV_F5_SNR_)
  iRegMsyuvMssnr.MSYUV_F1_SNR_Y_SCALE_SP8 =
    unsigned2Signed(iRegMsyuvMssnr.MSYUV_F1_SNR_Y_SCALE_SP8, 5);

  // Read registers: MSYUV_MSSNRS
  RegisterMsyuvMssnrs iRegMsyuvMssnrs;
  REGTBL_MSYUV_MSSNRS_F0(REGTBL_TO_READ_SWREG, iRegMsyuvMssnrs.MSYUV_F0_SNRS_,
    rMSYUV_MSSNRS, , MSYUV_F0_SNRS_)
  REGTBL_MSYUV_MSSNRS_F1(REGTBL_TO_READ_SWREG, iRegMsyuvMssnrs.MSYUV_F1_SNRS_,
    rMSYUV_MSSNRS, , MSYUV_F1_SNRS_)
  REGTBL_MSYUV_MSSNRS_F2(REGTBL_TO_READ_SWREG, iRegMsyuvMssnrs.MSYUV_F2_SNRS_,
    rMSYUV_MSSNRS, , MSYUV_F2_SNRS_)
  REGTBL_MSYUV_MSSNRS_F3(REGTBL_TO_READ_SWREG, iRegMsyuvMssnrs.MSYUV_F3_SNRS_,
    rMSYUV_MSSNRS, , MSYUV_F3_SNRS_)
  REGTBL_MSYUV_MSSNRS_F4(REGTBL_TO_READ_SWREG, iRegMsyuvMssnrs.MSYUV_F4_SNRS_,
    rMSYUV_MSSNRS, , MSYUV_F4_SNRS_)
  REGTBL_MSYUV_MSSNRS_F5(REGTBL_TO_READ_SWREG, iRegMsyuvMssnrs.MSYUV_F5_SNRS_,
    rMSYUV_MSSNRS, , MSYUV_F5_SNRS_)
  iRegMsyuvMssnrs.MSYUV_F1_SNRS_Y_SCALE_SP8 =
    unsigned2Signed(iRegMsyuvMssnrs.MSYUV_F1_SNRS_Y_SCALE_SP8, 5);

  // Read registers: MSYUV_MSCNR
  RegisterMsyuvMscnr iRegMsyuvMscnr;
  REGTBL_MSYUV_MSCNR_F0(REGTBL_TO_READ_SWREG, iRegMsyuvMscnr.MSYUV_F0_CNR_,
    rMSYUV_MSCNR, , MSYUV_F0_CNR_)
  REGTBL_MSYUV_MSCNR_F1(REGTBL_TO_READ_SWREG, iRegMsyuvMscnr.MSYUV_F1_CNR_,
    rMSYUV_MSCNR, , MSYUV_F1_CNR_)
  REGTBL_MSYUV_MSCNR_F2(REGTBL_TO_READ_SWREG, iRegMsyuvMscnr.MSYUV_F2_CNR_,
    rMSYUV_MSCNR, , MSYUV_F2_CNR_)
  REGTBL_MSYUV_MSCNR_F3(REGTBL_TO_READ_SWREG, iRegMsyuvMscnr.MSYUV_F3_CNR_,
    rMSYUV_MSCNR, , MSYUV_F3_CNR_)
  REGTBL_MSYUV_MSCNR_F4(REGTBL_TO_READ_SWREG, iRegMsyuvMscnr.MSYUV_F4_CNR_,
    rMSYUV_MSCNR, , MSYUV_F4_CNR_)
  REGTBL_MSYUV_MSCNR_F5(REGTBL_TO_READ_SWREG, iRegMsyuvMscnr.MSYUV_F5_CNR_,
    rMSYUV_MSCNR, , MSYUV_F5_CNR_)
  iRegMsyuvMscnr.MSYUV_F1_CNR_Y_SCALE_SP3 =
    unsigned2Signed(iRegMsyuvMscnr.MSYUV_F1_CNR_Y_SCALE_SP3, 5);

  // Read registers: MSYUV_MSABF
  RegisterMsyuvMsabf iRegMsyuvMsabf;
  REGTBL_MSYUV_MSABF_F0(REGTBL_TO_READ_SWREG, iRegMsyuvMsabf.MSYUV_F0_ABF_,
    rMSYUV_MSABF, , MSYUV_F0_ABF_)
  REGTBL_MSYUV_MSABF_F1(REGTBL_TO_READ_SWREG, iRegMsyuvMsabf.MSYUV_F1_ABF_,
    rMSYUV_MSABF, , MSYUV_F1_ABF_)
  REGTBL_MSYUV_MSABF_F2(REGTBL_TO_READ_SWREG, iRegMsyuvMsabf.MSYUV_F2_ABF_,
    rMSYUV_MSABF, , MSYUV_F2_ABF_)
  REGTBL_MSYUV_MSABF_F3(REGTBL_TO_READ_SWREG, iRegMsyuvMsabf.MSYUV_F3_ABF_,
    rMSYUV_MSABF, , MSYUV_F3_ABF_)
  REGTBL_MSYUV_MSABF_F4(REGTBL_TO_READ_SWREG, iRegMsyuvMsabf.MSYUV_F4_ABF_,
    rMSYUV_MSABF, , MSYUV_F4_ABF_)
  REGTBL_MSYUV_MSABF_F5(REGTBL_TO_READ_SWREG, iRegMsyuvMsabf.MSYUV_F5_ABF_,
    rMSYUV_MSABF, , MSYUV_F5_ABF_)

  // Read registers: MSYUV_MSCCR
  RegisterMsyuvMsccr iRegMsyuvMsccr;
  REGTBL_MSYUV_MSCCR_F0(REGTBL_TO_READ_SWREG, iRegMsyuvMsccr.MSYUV_F0_CCR_,
    rMSYUV_MSCCR, , MSYUV_F0_CCR_)
  REGTBL_MSYUV_MSCCR_F1(REGTBL_TO_READ_SWREG, iRegMsyuvMsccr.MSYUV_F1_CCR_,
    rMSYUV_MSCCR, , MSYUV_F1_CCR_)
  REGTBL_MSYUV_MSCCR_F2(REGTBL_TO_READ_SWREG, iRegMsyuvMsccr.MSYUV_F2_CCR_,
    rMSYUV_MSCCR, , MSYUV_F2_CCR_)
  REGTBL_MSYUV_MSCCR_F3(REGTBL_TO_READ_SWREG, iRegMsyuvMsccr.MSYUV_F3_CCR_,
    rMSYUV_MSCCR, , MSYUV_F3_CCR_)
  REGTBL_MSYUV_MSCCR_F4(REGTBL_TO_READ_SWREG, iRegMsyuvMsccr.MSYUV_F4_CCR_,
    rMSYUV_MSCCR, , MSYUV_F4_CCR_)
  REGTBL_MSYUV_MSCCR_F5(REGTBL_TO_READ_SWREG, iRegMsyuvMsccr.MSYUV_F5_CCR_,
    rMSYUV_MSCCR, , MSYUV_F5_CCR_)
  iRegMsyuvMsccr.MSYUV_F1_CCR_CEN_U =
    unsigned2Signed(iRegMsyuvMsccr.MSYUV_F1_CCR_CEN_U, 6);
  iRegMsyuvMsccr.MSYUV_F1_CCR_CEN_V =
    unsigned2Signed(iRegMsyuvMsccr.MSYUV_F1_CCR_CEN_V, 6);

  // Read registers: MSYUV_MSEE
  RegisterMsyuvMsee iRegMsyuvMsee;
  REGTBL_MSYUV_MSEE_F0(REGTBL_TO_READ_SWREG, iRegMsyuvMsee.MSYUV_F0_EE_,
    rMSYUV_MSEE, , MSYUV_F0_EE_)
  REGTBL_MSYUV_MSEE_F1(REGTBL_TO_READ_SWREG, iRegMsyuvMsee.MSYUV_F1_EE_,
    rMSYUV_MSEE, , MSYUV_F1_EE_)
  REGTBL_MSYUV_MSEE_F2(REGTBL_TO_READ_SWREG, iRegMsyuvMsee.MSYUV_F2_EE_,
    rMSYUV_MSEE, , MSYUV_F2_EE_)
  REGTBL_MSYUV_MSEE_F3(REGTBL_TO_READ_SWREG, iRegMsyuvMsee.MSYUV_F3_EE_,
    rMSYUV_MSEE, , MSYUV_F3_EE_)
  REGTBL_MSYUV_MSEE_F4(REGTBL_TO_READ_SWREG, iRegMsyuvMsee.MSYUV_F4_EE_,
    rMSYUV_MSEE, , MSYUV_F4_EE_)
  REGTBL_MSYUV_MSEE_F5(REGTBL_TO_READ_SWREG, iRegMsyuvMsee.MSYUV_F5_EE_,
    rMSYUV_MSEE, , MSYUV_F5_EE_)

  // Read registers: SW_TNR
  RegisterSwTnr iRegSwTnr;
  REGTBL_SW_TNR(REGTBL_TO_READ_SWREG, iRegSwTnr.TNR_, rSW_TNR, , TNR_)

#ifndef _MSYUV_UNIT_TEST
  if (pRegisterMsyuvSwtag) {
    pRegisterMsyuvSwtag->iRegMsyuvTop    = iRegMsyuvTop;
    pRegisterMsyuvSwtag->iRegMsyuvMssnr  = iRegMsyuvMssnr;
    pRegisterMsyuvSwtag->iRegMsyuvMssnrs = iRegMsyuvMssnrs;
    pRegisterMsyuvSwtag->iRegMsyuvMscnr  = iRegMsyuvMscnr;
    pRegisterMsyuvSwtag->iRegMsyuvMsabf  = iRegMsyuvMsabf;
    pRegisterMsyuvSwtag->iRegMsyuvMsccr  = iRegMsyuvMsccr;
    pRegisterMsyuvSwtag->iRegMsyuvMsee   = iRegMsyuvMsee;
  }

  MBOOL bEnagleTuning = MFALSE;
  getPropInt("vendor.debug.fw_msyuv.tuning.enable", &bEnagleTuning, 0);
#else
  bool bEnagleTuning = true;
#endif  // _MSYUV_UNIT_TEST

  if (bEnagleTuning) {
    // Dump log: MSYUV_MSSNRS
    REGTBL_MSYUV_MSSNR_F0(REGTBL_TO_TUNING_SWREG, iRegMsyuvMssnr.MSYUV_F0_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F0_SNR_)
    REGTBL_MSYUV_MSSNR_F1(REGTBL_TO_TUNING_SWREG, iRegMsyuvMssnr.MSYUV_F1_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F1_SNR_)
    REGTBL_MSYUV_MSSNR_F2(REGTBL_TO_TUNING_SWREG, iRegMsyuvMssnr.MSYUV_F2_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F2_SNR_)
    REGTBL_MSYUV_MSSNR_F3(REGTBL_TO_TUNING_SWREG, iRegMsyuvMssnr.MSYUV_F3_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F3_SNR_)
    REGTBL_MSYUV_MSSNR_F4(REGTBL_TO_TUNING_SWREG, iRegMsyuvMssnr.MSYUV_F4_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F4_SNR_)
    REGTBL_MSYUV_MSSNR_F5(REGTBL_TO_TUNING_SWREG, iRegMsyuvMssnr.MSYUV_F5_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F5_SNR_)

    // Dump log: MSYUV_MSSNRS
    REGTBL_MSYUV_MSSNRS_F0(REGTBL_TO_TUNING_SWREG, 
                           iRegMsyuvMssnrs.MSYUV_F0_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F0_SNRS_)
    REGTBL_MSYUV_MSSNRS_F1(REGTBL_TO_TUNING_SWREG,
                           iRegMsyuvMssnrs.MSYUV_F1_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F1_SNRS_)
    REGTBL_MSYUV_MSSNRS_F2(REGTBL_TO_TUNING_SWREG,
                           iRegMsyuvMssnrs.MSYUV_F2_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F2_SNRS_)
    REGTBL_MSYUV_MSSNRS_F3(REGTBL_TO_TUNING_SWREG,
                           iRegMsyuvMssnrs.MSYUV_F3_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F3_SNRS_)
    REGTBL_MSYUV_MSSNRS_F4(REGTBL_TO_TUNING_SWREG,
                           iRegMsyuvMssnrs.MSYUV_F4_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F4_SNRS_)
    REGTBL_MSYUV_MSSNRS_F5(REGTBL_TO_TUNING_SWREG,
                           iRegMsyuvMssnrs.MSYUV_F5_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F5_SNRS_)

    // Dump log: MSYUV_MSCNR
    REGTBL_MSYUV_MSCNR_F0(REGTBL_TO_TUNING_SWREG, iRegMsyuvMscnr.MSYUV_F0_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F0_CNR_)
    REGTBL_MSYUV_MSCNR_F1(REGTBL_TO_TUNING_SWREG, iRegMsyuvMscnr.MSYUV_F1_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F1_CNR_)
    REGTBL_MSYUV_MSCNR_F2(REGTBL_TO_TUNING_SWREG, iRegMsyuvMscnr.MSYUV_F2_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F2_CNR_)
    REGTBL_MSYUV_MSCNR_F3(REGTBL_TO_TUNING_SWREG, iRegMsyuvMscnr.MSYUV_F3_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F3_CNR_)
    REGTBL_MSYUV_MSCNR_F4(REGTBL_TO_TUNING_SWREG, iRegMsyuvMscnr.MSYUV_F4_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F4_CNR_)
    REGTBL_MSYUV_MSCNR_F5(REGTBL_TO_TUNING_SWREG, iRegMsyuvMscnr.MSYUV_F5_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F5_CNR_)

    // Dump log: MSYUV_MSABF
    REGTBL_MSYUV_MSABF_F0(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsabf.MSYUV_F0_ABF_,
                          rMSYUV_MSABF, , MSYUV_F0_ABF_)
    REGTBL_MSYUV_MSABF_F1(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsabf.MSYUV_F1_ABF_,
                          rMSYUV_MSABF, , MSYUV_F1_ABF_)
    REGTBL_MSYUV_MSABF_F2(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsabf.MSYUV_F2_ABF_,
                          rMSYUV_MSABF, , MSYUV_F2_ABF_)
    REGTBL_MSYUV_MSABF_F3(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsabf.MSYUV_F3_ABF_,
                          rMSYUV_MSABF, , MSYUV_F3_ABF_)
    REGTBL_MSYUV_MSABF_F4(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsabf.MSYUV_F4_ABF_,
                          rMSYUV_MSABF, , MSYUV_F4_ABF_)
    REGTBL_MSYUV_MSABF_F5(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsabf.MSYUV_F5_ABF_,
                          rMSYUV_MSABF, , MSYUV_F5_ABF_)

    // Dump log: MSYUV_MSCCR
    REGTBL_MSYUV_MSCCR_F0(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsccr.MSYUV_F0_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F0_CCR_)
    REGTBL_MSYUV_MSCCR_F1(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsccr.MSYUV_F1_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F1_CCR_)
    REGTBL_MSYUV_MSCCR_F2(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsccr.MSYUV_F2_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F2_CCR_)
    REGTBL_MSYUV_MSCCR_F3(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsccr.MSYUV_F3_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F3_CCR_)
    REGTBL_MSYUV_MSCCR_F4(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsccr.MSYUV_F4_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F4_CCR_)
    REGTBL_MSYUV_MSCCR_F5(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsccr.MSYUV_F5_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F5_CCR_)

    // Dump log: MSYUV_MSEE
    REGTBL_MSYUV_MSEE_F0(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsee.MSYUV_F0_EE_,
                         rMSYUV_MSEE, , MSYUV_F0_EE_)
    REGTBL_MSYUV_MSEE_F1(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsee.MSYUV_F1_EE_,
                         rMSYUV_MSEE, , MSYUV_F1_EE_)
    REGTBL_MSYUV_MSEE_F2(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsee.MSYUV_F2_EE_,
                         rMSYUV_MSEE, , MSYUV_F2_EE_)
    REGTBL_MSYUV_MSEE_F3(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsee.MSYUV_F3_EE_,
                         rMSYUV_MSEE, , MSYUV_F3_EE_)
    REGTBL_MSYUV_MSEE_F4(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsee.MSYUV_F4_EE_,
                         rMSYUV_MSEE, , MSYUV_F4_EE_)
    REGTBL_MSYUV_MSEE_F5(REGTBL_TO_TUNING_SWREG, iRegMsyuvMsee.MSYUV_F5_EE_,
                         rMSYUV_MSEE, , MSYUV_F5_EE_)
  }

#ifndef _MSYUV_UNIT_TEST
  MBOOL bEnagleSwtagLog = MFALSE;
  getPropInt("vendor.debug.fw_msyuv.swtag.enable", &bEnagleSwtagLog, 0);

  if (bEnagleSwtagLog) {
    // Dump log: MSYUV_MSSNRS
    REGTBL_MSYUV_MSSNR_F0(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnr.MSYUV_F0_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F0_SNR_)
    REGTBL_MSYUV_MSSNR_F1(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnr.MSYUV_F1_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F1_SNR_)
    REGTBL_MSYUV_MSSNR_F2(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnr.MSYUV_F2_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F2_SNR_)
    REGTBL_MSYUV_MSSNR_F3(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnr.MSYUV_F3_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F3_SNR_)
    REGTBL_MSYUV_MSSNR_F4(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnr.MSYUV_F4_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F4_SNR_)
    REGTBL_MSYUV_MSSNR_F5(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnr.MSYUV_F5_SNR_,
                          rMSYUV_MSSNR, , MSYUV_F5_SNR_)

    // Dump log: MSYUV_MSSNRS
    REGTBL_MSYUV_MSSNRS_F0(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnrs.MSYUV_F0_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F0_SNRS_)
    REGTBL_MSYUV_MSSNRS_F1(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnrs.MSYUV_F1_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F1_SNRS_)
    REGTBL_MSYUV_MSSNRS_F2(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnrs.MSYUV_F2_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F2_SNRS_)
    REGTBL_MSYUV_MSSNRS_F3(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnrs.MSYUV_F3_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F3_SNRS_)
    REGTBL_MSYUV_MSSNRS_F4(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnrs.MSYUV_F4_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F4_SNRS_)
    REGTBL_MSYUV_MSSNRS_F5(REGTBL_TO_LOG_SWREG, iRegMsyuvMssnrs.MSYUV_F5_SNRS_,
                           rMSYUV_MSSNRS, , MSYUV_F5_SNRS_)

    // Dump log: MSYUV_MSCNR
    REGTBL_MSYUV_MSCNR_F0(REGTBL_TO_LOG_SWREG, iRegMsyuvMscnr.MSYUV_F0_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F0_CNR_)
    REGTBL_MSYUV_MSCNR_F1(REGTBL_TO_LOG_SWREG, iRegMsyuvMscnr.MSYUV_F1_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F1_CNR_)
    REGTBL_MSYUV_MSCNR_F2(REGTBL_TO_LOG_SWREG, iRegMsyuvMscnr.MSYUV_F2_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F2_CNR_)
    REGTBL_MSYUV_MSCNR_F3(REGTBL_TO_LOG_SWREG, iRegMsyuvMscnr.MSYUV_F3_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F3_CNR_)
    REGTBL_MSYUV_MSCNR_F4(REGTBL_TO_LOG_SWREG, iRegMsyuvMscnr.MSYUV_F4_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F4_CNR_)
    REGTBL_MSYUV_MSCNR_F5(REGTBL_TO_LOG_SWREG, iRegMsyuvMscnr.MSYUV_F5_CNR_,
                          rMSYUV_MSCNR, , MSYUV_F5_CNR_)

    // Dump log: MSYUV_MSABF
    REGTBL_MSYUV_MSABF_F0(REGTBL_TO_LOG_SWREG, iRegMsyuvMsabf.MSYUV_F0_ABF_,
                          rMSYUV_MSABF, , MSYUV_F0_ABF_)
    REGTBL_MSYUV_MSABF_F1(REGTBL_TO_LOG_SWREG, iRegMsyuvMsabf.MSYUV_F1_ABF_,
                          rMSYUV_MSABF, , MSYUV_F1_ABF_)
    REGTBL_MSYUV_MSABF_F2(REGTBL_TO_LOG_SWREG, iRegMsyuvMsabf.MSYUV_F2_ABF_,
                          rMSYUV_MSABF, , MSYUV_F2_ABF_)
    REGTBL_MSYUV_MSABF_F3(REGTBL_TO_LOG_SWREG, iRegMsyuvMsabf.MSYUV_F3_ABF_,
                          rMSYUV_MSABF, , MSYUV_F3_ABF_)
    REGTBL_MSYUV_MSABF_F4(REGTBL_TO_LOG_SWREG, iRegMsyuvMsabf.MSYUV_F4_ABF_,
                          rMSYUV_MSABF, , MSYUV_F4_ABF_)
    REGTBL_MSYUV_MSABF_F5(REGTBL_TO_LOG_SWREG, iRegMsyuvMsabf.MSYUV_F5_ABF_,
                          rMSYUV_MSABF, , MSYUV_F5_ABF_)

    // Dump log: MSYUV_MSCCR
    REGTBL_MSYUV_MSCCR_F0(REGTBL_TO_LOG_SWREG, iRegMsyuvMsccr.MSYUV_F0_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F0_CCR_)
    REGTBL_MSYUV_MSCCR_F1(REGTBL_TO_LOG_SWREG, iRegMsyuvMsccr.MSYUV_F1_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F1_CCR_)
    REGTBL_MSYUV_MSCCR_F2(REGTBL_TO_LOG_SWREG, iRegMsyuvMsccr.MSYUV_F2_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F2_CCR_)
    REGTBL_MSYUV_MSCCR_F3(REGTBL_TO_LOG_SWREG, iRegMsyuvMsccr.MSYUV_F3_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F3_CCR_)
    REGTBL_MSYUV_MSCCR_F4(REGTBL_TO_LOG_SWREG, iRegMsyuvMsccr.MSYUV_F4_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F4_CCR_)
    REGTBL_MSYUV_MSCCR_F5(REGTBL_TO_LOG_SWREG, iRegMsyuvMsccr.MSYUV_F5_CCR_,
                          rMSYUV_MSCCR, , MSYUV_F5_CCR_)

    // Dump log: MSYUV_MSEE
    REGTBL_MSYUV_MSEE_F0(REGTBL_TO_LOG_SWREG, iRegMsyuvMsee.MSYUV_F0_EE_,
                         rMSYUV_MSEE, , MSYUV_F0_EE_)
    REGTBL_MSYUV_MSEE_F1(REGTBL_TO_LOG_SWREG, iRegMsyuvMsee.MSYUV_F1_EE_,
                         rMSYUV_MSEE, , MSYUV_F1_EE_)
    REGTBL_MSYUV_MSEE_F2(REGTBL_TO_LOG_SWREG, iRegMsyuvMsee.MSYUV_F2_EE_,
                         rMSYUV_MSEE, , MSYUV_F2_EE_)
    REGTBL_MSYUV_MSEE_F3(REGTBL_TO_LOG_SWREG, iRegMsyuvMsee.MSYUV_F3_EE_,
                         rMSYUV_MSEE, , MSYUV_F3_EE_)
    REGTBL_MSYUV_MSEE_F4(REGTBL_TO_LOG_SWREG, iRegMsyuvMsee.MSYUV_F4_EE_,
                         rMSYUV_MSEE, , MSYUV_F4_EE_)
    REGTBL_MSYUV_MSEE_F5(REGTBL_TO_LOG_SWREG, iRegMsyuvMsee.MSYUV_F5_EE_,
                         rMSYUV_MSEE, , MSYUV_F5_EE_)
  }
#endif  // _MSYUV_UNIT_TEST

  // Read registers: SNR
  RegisterSnr oRegSnr;
  REGTBL_SNR(REGTBL_TO_READ_HWREG, oRegSnr.SNR_, rSNR, SNR_, SNR_)
  oRegSnr.SNR_ACT_DIF_GAIN = unsigned2Signed(oRegSnr.SNR_ACT_DIF_GAIN, 4);
  oRegSnr.SNR_SLK_SP0 = unsigned2Signed(oRegSnr.SNR_SLK_SP0, 6);
  oRegSnr.SNR_SLK_SP1 = unsigned2Signed(oRegSnr.SNR_SLK_SP1, 6);
  oRegSnr.SNR_SLK_SP2 = unsigned2Signed(oRegSnr.SNR_SLK_SP2, 6);
  oRegSnr.SNR_SLK_SP3 = unsigned2Signed(oRegSnr.SNR_SLK_SP3, 6);
  oRegSnr.SNR_Y_HF_ACT_SP0 = unsigned2Signed(oRegSnr.SNR_Y_HF_ACT_SP0, 6);
  oRegSnr.SNR_Y_HF_ACT_SP1 = unsigned2Signed(oRegSnr.SNR_Y_HF_ACT_SP1, 6);
  oRegSnr.SNR_Y_HF_ACT_SP2 = unsigned2Signed(oRegSnr.SNR_Y_HF_ACT_SP2, 6);
  oRegSnr.SNR_Y_HF_ACT_SP3 = unsigned2Signed(oRegSnr.SNR_Y_HF_ACT_SP3, 6);
  oRegSnr.SNR_Y_HF_ACT_SP4 = unsigned2Signed(oRegSnr.SNR_Y_HF_ACT_SP4, 6);
  oRegSnr.SNR_Y_HF_LUMA_SP0 = unsigned2Signed(oRegSnr.SNR_Y_HF_LUMA_SP0, 6);
  oRegSnr.SNR_Y_HF_LUMA_SP1 = unsigned2Signed(oRegSnr.SNR_Y_HF_LUMA_SP1, 6);
  oRegSnr.SNR_Y_HF_LUMA_SP2 = unsigned2Signed(oRegSnr.SNR_Y_HF_LUMA_SP2, 6);
  oRegSnr.SNR_Y_HF_LUMA_SP3 = unsigned2Signed(oRegSnr.SNR_Y_HF_LUMA_SP3, 6);
  oRegSnr.SNR_Y_HF_LUMA_SP4 = unsigned2Signed(oRegSnr.SNR_Y_HF_LUMA_SP4, 6);
  oRegSnr.SNR_Y_SCALE_SP0 = unsigned2Signed(oRegSnr.SNR_Y_SCALE_SP0, 5);
  oRegSnr.SNR_Y_SCALE_SP1 = unsigned2Signed(oRegSnr.SNR_Y_SCALE_SP1, 5);
  oRegSnr.SNR_Y_SCALE_SP2 = unsigned2Signed(oRegSnr.SNR_Y_SCALE_SP2, 5);
  oRegSnr.SNR_Y_SCALE_SP3 = unsigned2Signed(oRegSnr.SNR_Y_SCALE_SP3, 5);
  oRegSnr.SNR_Y_SCALE_SP4 = unsigned2Signed(oRegSnr.SNR_Y_SCALE_SP4, 5);
  oRegSnr.SNR_Y_SCALE_SP5 = unsigned2Signed(oRegSnr.SNR_Y_SCALE_SP5, 5);
  oRegSnr.SNR_Y_SCALE_SP6 = unsigned2Signed(oRegSnr.SNR_Y_SCALE_SP6, 5);
  oRegSnr.SNR_Y_SCALE_SP7 = unsigned2Signed(oRegSnr.SNR_Y_SCALE_SP7, 5);
  oRegSnr.SNR_Y_SCALE_SP8 = unsigned2Signed(oRegSnr.SNR_Y_SCALE_SP8, 5);

  // Read registers: SNRS
  RegisterSnrs oRegSnrs;
  REGTBL_SNRS(REGTBL_TO_READ_HWREG, oRegSnrs.SNRS_, rSNRS, SNRS_, SNRS_)
  oRegSnrs.SNRS_ACT_DIF_GAIN = unsigned2Signed(oRegSnrs.SNRS_ACT_DIF_GAIN, 4);
  oRegSnrs.SNRS_SLK_SP0 = unsigned2Signed(oRegSnrs.SNRS_SLK_SP0, 6);
  oRegSnrs.SNRS_SLK_SP1 = unsigned2Signed(oRegSnrs.SNRS_SLK_SP1, 6);
  oRegSnrs.SNRS_SLK_SP2 = unsigned2Signed(oRegSnrs.SNRS_SLK_SP2, 6);
  oRegSnrs.SNRS_SLK_SP3 = unsigned2Signed(oRegSnrs.SNRS_SLK_SP3, 6);
  oRegSnrs.SNRS_Y_HF_ACT_SP0 = unsigned2Signed(oRegSnrs.SNRS_Y_HF_ACT_SP0, 6);
  oRegSnrs.SNRS_Y_HF_ACT_SP1 = unsigned2Signed(oRegSnrs.SNRS_Y_HF_ACT_SP1, 6);
  oRegSnrs.SNRS_Y_HF_ACT_SP2 = unsigned2Signed(oRegSnrs.SNRS_Y_HF_ACT_SP2, 6);
  oRegSnrs.SNRS_Y_HF_ACT_SP3 = unsigned2Signed(oRegSnrs.SNRS_Y_HF_ACT_SP3, 6);
  oRegSnrs.SNRS_Y_HF_ACT_SP4 = unsigned2Signed(oRegSnrs.SNRS_Y_HF_ACT_SP4, 6);
  oRegSnrs.SNRS_Y_HF_LUMA_SP0 = unsigned2Signed(oRegSnrs.SNRS_Y_HF_LUMA_SP0, 6);
  oRegSnrs.SNRS_Y_HF_LUMA_SP1 = unsigned2Signed(oRegSnrs.SNRS_Y_HF_LUMA_SP1, 6);
  oRegSnrs.SNRS_Y_HF_LUMA_SP2 = unsigned2Signed(oRegSnrs.SNRS_Y_HF_LUMA_SP2, 6);
  oRegSnrs.SNRS_Y_HF_LUMA_SP3 = unsigned2Signed(oRegSnrs.SNRS_Y_HF_LUMA_SP3, 6);
  oRegSnrs.SNRS_Y_HF_LUMA_SP4 = unsigned2Signed(oRegSnrs.SNRS_Y_HF_LUMA_SP4, 6);
  oRegSnrs.SNRS_Y_SCALE_SP0 = unsigned2Signed(oRegSnrs.SNRS_Y_SCALE_SP0, 5);
  oRegSnrs.SNRS_Y_SCALE_SP1 = unsigned2Signed(oRegSnrs.SNRS_Y_SCALE_SP1, 5);
  oRegSnrs.SNRS_Y_SCALE_SP2 = unsigned2Signed(oRegSnrs.SNRS_Y_SCALE_SP2, 5);
  oRegSnrs.SNRS_Y_SCALE_SP3 = unsigned2Signed(oRegSnrs.SNRS_Y_SCALE_SP3, 5);
  oRegSnrs.SNRS_Y_SCALE_SP4 = unsigned2Signed(oRegSnrs.SNRS_Y_SCALE_SP4, 5);
  oRegSnrs.SNRS_Y_SCALE_SP5 = unsigned2Signed(oRegSnrs.SNRS_Y_SCALE_SP5, 5);
  oRegSnrs.SNRS_Y_SCALE_SP6 = unsigned2Signed(oRegSnrs.SNRS_Y_SCALE_SP6, 5);
  oRegSnrs.SNRS_Y_SCALE_SP7 = unsigned2Signed(oRegSnrs.SNRS_Y_SCALE_SP7, 5);
  oRegSnrs.SNRS_Y_SCALE_SP8 = unsigned2Signed(oRegSnrs.SNRS_Y_SCALE_SP8, 5);

  // Read registers: CNR
  RegisterCnr oRegCnr;
  REGTBL_CNR(REGTBL_TO_READ_HWREG, oRegCnr.CNR_, rCNR, CNR_CNR_, CNR_)
  oRegCnr.CNR_CNR_C_LDT_GAIN_COV_SP =
    unsigned2Signed(oRegCnr.CNR_CNR_C_LDT_GAIN_COV_SP, 8);
  oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_SP =
    unsigned2Signed(oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_SP, 8);
  oRegCnr.CNR_CNR_SLK_SP0 = unsigned2Signed(oRegCnr.CNR_CNR_SLK_SP0, 6);
  oRegCnr.CNR_CNR_SLK_SP1 = unsigned2Signed(oRegCnr.CNR_CNR_SLK_SP1, 6);
  oRegCnr.CNR_CNR_SLK_SP2 = unsigned2Signed(oRegCnr.CNR_CNR_SLK_SP2, 6);
  oRegCnr.CNR_CNR_SLK_SP3 = unsigned2Signed(oRegCnr.CNR_CNR_SLK_SP3, 6);
  oRegCnr.CNR_CNR_Y_SCALE_SP0 = unsigned2Signed(oRegCnr.CNR_CNR_Y_SCALE_SP0, 5);
  oRegCnr.CNR_CNR_Y_SCALE_SP1 = unsigned2Signed(oRegCnr.CNR_CNR_Y_SCALE_SP1, 5);
  oRegCnr.CNR_CNR_Y_SCALE_SP2 = unsigned2Signed(oRegCnr.CNR_CNR_Y_SCALE_SP2, 5);
  oRegCnr.CNR_CNR_Y_SCALE_SP3 = unsigned2Signed(oRegCnr.CNR_CNR_Y_SCALE_SP3, 5);

  // Read registers: ABF
  RegisterAbf oRegAbf;
  REGTBL_ABF(REGTBL_TO_READ_HWREG, oRegAbf.CNR_, rCNR, CNR_ABF_, CNR_)
  oRegAbf.CNR_ABF_CX_SP0 = unsigned2Signed(oRegAbf.CNR_ABF_CX_SP0, 10);
  oRegAbf.CNR_ABF_CX_SP1 = unsigned2Signed(oRegAbf.CNR_ABF_CX_SP1, 10);
  oRegAbf.CNR_ABF_CY_SP0 = unsigned2Signed(oRegAbf.CNR_ABF_CY_SP0, 10);
  oRegAbf.CNR_ABF_CY_SP1 = unsigned2Signed(oRegAbf.CNR_ABF_CY_SP1, 10);
  oRegAbf.CNR_ABF_R1 = unsigned2Signed(oRegAbf.CNR_ABF_R1, 9);
  oRegAbf.CNR_ABF_R2 = unsigned2Signed(oRegAbf.CNR_ABF_R2, 9);
  oRegAbf.CNR_ABF_Y_SP0 = unsigned2Signed(oRegAbf.CNR_ABF_Y_SP0, 10);
  oRegAbf.CNR_ABF_Y_SP1 = unsigned2Signed(oRegAbf.CNR_ABF_Y_SP1, 10);

  // Read registers: CCR
  RegisterCcr oRegCcr;
  REGTBL_CCR(REGTBL_TO_READ_HWREG, oRegCcr.CNR_, rCNR, CNR_CCR_, CNR_)
  oRegCcr.CNR_CCR_CEN_U = unsigned2Signed(oRegCcr.CNR_CCR_CEN_U, 6);
  oRegCcr.CNR_CCR_CEN_V = unsigned2Signed(oRegCcr.CNR_CCR_CEN_V, 6);
  oRegCcr.CNR_CCR_HUE_SP1 = unsigned2Signed(oRegCcr.CNR_CCR_HUE_SP1, 8);
  oRegCcr.CNR_CCR_HUE_SP2 = unsigned2Signed(oRegCcr.CNR_CCR_HUE_SP2, 8);
  oRegCcr.CNR_CCR_SLK_SP0 = unsigned2Signed(oRegCcr.CNR_CCR_SLK_SP0, 6);
  oRegCcr.CNR_CCR_SLK_SP1 = unsigned2Signed(oRegCcr.CNR_CCR_SLK_SP1, 6);
  oRegCcr.CNR_CCR_SLK_SP2 = unsigned2Signed(oRegCcr.CNR_CCR_SLK_SP2, 6);
  oRegCcr.CNR_CCR_SLK_SP3 = unsigned2Signed(oRegCcr.CNR_CCR_SLK_SP3, 6);

  // Read registers: EE
  RegisterEe oRegEe;
  REGTBL_EE(REGTBL_TO_READ_HWREG, oRegEe.EE_, rEE, EE_, EE_)
  oRegEe.EE_CE_SLMOD_Y1 = unsigned2Signed(oRegEe.EE_CE_SLMOD_Y1, 4);
  oRegEe.EE_CE_SLMOD_Y2 = unsigned2Signed(oRegEe.EE_CE_SLMOD_Y2, 4);
  oRegEe.EE_GLUT_S1 = unsigned2Signed(oRegEe.EE_GLUT_S1, 8);
  oRegEe.EE_GLUT_S2 = unsigned2Signed(oRegEe.EE_GLUT_S2, 8);
  oRegEe.EE_GLUT_S3 = unsigned2Signed(oRegEe.EE_GLUT_S3, 8);
  oRegEe.EE_GLUT_S4 = unsigned2Signed(oRegEe.EE_GLUT_S4, 8);
  oRegEe.EE_GLUT_S5 = unsigned2Signed(oRegEe.EE_GLUT_S5, 8);

  // FW MSYUV core function
  fwMsyuvCore(iRegMsyuvTop, iRegMsyuvMssnr, iRegMsyuvMssnrs, iRegMsyuvMscnr,
              iRegMsyuvMsabf, iRegMsyuvMsccr, iRegMsyuvMsee, iRegSwTnr,
              oRegSnr, oRegSnrs, oRegCnr, oRegAbf, oRegCcr, oRegEe, scale);

  // Write registers: SNR
  oRegSnr.SNR_ACT_DIF_GAIN = signed2Unsigned(oRegSnr.SNR_ACT_DIF_GAIN, 4);
  oRegSnr.SNR_SLK_SP0 = signed2Unsigned(oRegSnr.SNR_SLK_SP0, 6);
  oRegSnr.SNR_SLK_SP1 = signed2Unsigned(oRegSnr.SNR_SLK_SP1, 6);
  oRegSnr.SNR_SLK_SP2 = signed2Unsigned(oRegSnr.SNR_SLK_SP2, 6);
  oRegSnr.SNR_SLK_SP3 = signed2Unsigned(oRegSnr.SNR_SLK_SP3, 6);
  oRegSnr.SNR_Y_HF_ACT_SP0 = signed2Unsigned(oRegSnr.SNR_Y_HF_ACT_SP0, 6);
  oRegSnr.SNR_Y_HF_ACT_SP1 = signed2Unsigned(oRegSnr.SNR_Y_HF_ACT_SP1, 6);
  oRegSnr.SNR_Y_HF_ACT_SP2 = signed2Unsigned(oRegSnr.SNR_Y_HF_ACT_SP2, 6);
  oRegSnr.SNR_Y_HF_ACT_SP3 = signed2Unsigned(oRegSnr.SNR_Y_HF_ACT_SP3, 6);
  oRegSnr.SNR_Y_HF_ACT_SP4 = signed2Unsigned(oRegSnr.SNR_Y_HF_ACT_SP4, 6);
  oRegSnr.SNR_Y_HF_LUMA_SP0 = signed2Unsigned(oRegSnr.SNR_Y_HF_LUMA_SP0, 6);
  oRegSnr.SNR_Y_HF_LUMA_SP1 = signed2Unsigned(oRegSnr.SNR_Y_HF_LUMA_SP1, 6);
  oRegSnr.SNR_Y_HF_LUMA_SP2 = signed2Unsigned(oRegSnr.SNR_Y_HF_LUMA_SP2, 6);
  oRegSnr.SNR_Y_HF_LUMA_SP3 = signed2Unsigned(oRegSnr.SNR_Y_HF_LUMA_SP3, 6);
  oRegSnr.SNR_Y_HF_LUMA_SP4 = signed2Unsigned(oRegSnr.SNR_Y_HF_LUMA_SP4, 6);
  oRegSnr.SNR_Y_SCALE_SP0 = signed2Unsigned(oRegSnr.SNR_Y_SCALE_SP0, 5);
  oRegSnr.SNR_Y_SCALE_SP1 = signed2Unsigned(oRegSnr.SNR_Y_SCALE_SP1, 5);
  oRegSnr.SNR_Y_SCALE_SP2 = signed2Unsigned(oRegSnr.SNR_Y_SCALE_SP2, 5);
  oRegSnr.SNR_Y_SCALE_SP3 = signed2Unsigned(oRegSnr.SNR_Y_SCALE_SP3, 5);
  oRegSnr.SNR_Y_SCALE_SP4 = signed2Unsigned(oRegSnr.SNR_Y_SCALE_SP4, 5);
  oRegSnr.SNR_Y_SCALE_SP5 = signed2Unsigned(oRegSnr.SNR_Y_SCALE_SP5, 5);
  oRegSnr.SNR_Y_SCALE_SP6 = signed2Unsigned(oRegSnr.SNR_Y_SCALE_SP6, 5);
  oRegSnr.SNR_Y_SCALE_SP7 = signed2Unsigned(oRegSnr.SNR_Y_SCALE_SP7, 5);
  oRegSnr.SNR_Y_SCALE_SP8 = signed2Unsigned(oRegSnr.SNR_Y_SCALE_SP8, 5);
  REGTBL_SNR(REGTBL_TO_WRITE_HWREG, oRegSnr.SNR_, rSNR, SNR_, SNR_)

  // Write registers: SNRS
  oRegSnrs.SNRS_ACT_DIF_GAIN = signed2Unsigned(oRegSnrs.SNRS_ACT_DIF_GAIN, 4);
  oRegSnrs.SNRS_SLK_SP0 = signed2Unsigned(oRegSnrs.SNRS_SLK_SP0, 6);
  oRegSnrs.SNRS_SLK_SP1 = signed2Unsigned(oRegSnrs.SNRS_SLK_SP1, 6);
  oRegSnrs.SNRS_SLK_SP2 = signed2Unsigned(oRegSnrs.SNRS_SLK_SP2, 6);
  oRegSnrs.SNRS_SLK_SP3 = signed2Unsigned(oRegSnrs.SNRS_SLK_SP3, 6);
  oRegSnrs.SNRS_Y_HF_ACT_SP0 = signed2Unsigned(oRegSnrs.SNRS_Y_HF_ACT_SP0, 6);
  oRegSnrs.SNRS_Y_HF_ACT_SP1 = signed2Unsigned(oRegSnrs.SNRS_Y_HF_ACT_SP1, 6);
  oRegSnrs.SNRS_Y_HF_ACT_SP2 = signed2Unsigned(oRegSnrs.SNRS_Y_HF_ACT_SP2, 6);
  oRegSnrs.SNRS_Y_HF_ACT_SP3 = signed2Unsigned(oRegSnrs.SNRS_Y_HF_ACT_SP3, 6);
  oRegSnrs.SNRS_Y_HF_ACT_SP4 = signed2Unsigned(oRegSnrs.SNRS_Y_HF_ACT_SP4, 6);
  oRegSnrs.SNRS_Y_HF_LUMA_SP0 = signed2Unsigned(oRegSnrs.SNRS_Y_HF_LUMA_SP0, 6);
  oRegSnrs.SNRS_Y_HF_LUMA_SP1 = signed2Unsigned(oRegSnrs.SNRS_Y_HF_LUMA_SP1, 6);
  oRegSnrs.SNRS_Y_HF_LUMA_SP2 = signed2Unsigned(oRegSnrs.SNRS_Y_HF_LUMA_SP2, 6);
  oRegSnrs.SNRS_Y_HF_LUMA_SP3 = signed2Unsigned(oRegSnrs.SNRS_Y_HF_LUMA_SP3, 6);
  oRegSnrs.SNRS_Y_HF_LUMA_SP4 = signed2Unsigned(oRegSnrs.SNRS_Y_HF_LUMA_SP4, 6);
  oRegSnrs.SNRS_Y_SCALE_SP0 = signed2Unsigned(oRegSnrs.SNRS_Y_SCALE_SP0, 5);
  oRegSnrs.SNRS_Y_SCALE_SP1 = signed2Unsigned(oRegSnrs.SNRS_Y_SCALE_SP1, 5);
  oRegSnrs.SNRS_Y_SCALE_SP2 = signed2Unsigned(oRegSnrs.SNRS_Y_SCALE_SP2, 5);
  oRegSnrs.SNRS_Y_SCALE_SP3 = signed2Unsigned(oRegSnrs.SNRS_Y_SCALE_SP3, 5);
  oRegSnrs.SNRS_Y_SCALE_SP4 = signed2Unsigned(oRegSnrs.SNRS_Y_SCALE_SP4, 5);
  oRegSnrs.SNRS_Y_SCALE_SP5 = signed2Unsigned(oRegSnrs.SNRS_Y_SCALE_SP5, 5);
  oRegSnrs.SNRS_Y_SCALE_SP6 = signed2Unsigned(oRegSnrs.SNRS_Y_SCALE_SP6, 5);
  oRegSnrs.SNRS_Y_SCALE_SP7 = signed2Unsigned(oRegSnrs.SNRS_Y_SCALE_SP7, 5);
  oRegSnrs.SNRS_Y_SCALE_SP8 = signed2Unsigned(oRegSnrs.SNRS_Y_SCALE_SP8, 5);
  REGTBL_SNRS(REGTBL_TO_WRITE_HWREG, oRegSnrs.SNRS_, rSNRS, SNRS_, SNRS_)

  // Write registers: CNR
  oRegCnr.CNR_CNR_C_LDT_GAIN_COV_SP =
    signed2Unsigned(oRegCnr.CNR_CNR_C_LDT_GAIN_COV_SP, 8);
  oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_SP =
    signed2Unsigned(oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_SP, 8);
  oRegCnr.CNR_CNR_SLK_SP0 = signed2Unsigned(oRegCnr.CNR_CNR_SLK_SP0, 6);
  oRegCnr.CNR_CNR_SLK_SP1 = signed2Unsigned(oRegCnr.CNR_CNR_SLK_SP1, 6);
  oRegCnr.CNR_CNR_SLK_SP2 = signed2Unsigned(oRegCnr.CNR_CNR_SLK_SP2, 6);
  oRegCnr.CNR_CNR_SLK_SP3 = signed2Unsigned(oRegCnr.CNR_CNR_SLK_SP3, 6);
  oRegCnr.CNR_CNR_Y_SCALE_SP0 = signed2Unsigned(oRegCnr.CNR_CNR_Y_SCALE_SP0, 5);
  oRegCnr.CNR_CNR_Y_SCALE_SP1 = signed2Unsigned(oRegCnr.CNR_CNR_Y_SCALE_SP1, 5);
  oRegCnr.CNR_CNR_Y_SCALE_SP2 = signed2Unsigned(oRegCnr.CNR_CNR_Y_SCALE_SP2, 5);
  oRegCnr.CNR_CNR_Y_SCALE_SP3 = signed2Unsigned(oRegCnr.CNR_CNR_Y_SCALE_SP3, 5);
  REGTBL_CNR(REGTBL_TO_WRITE_HWREG, oRegCnr.CNR_, rCNR, CNR_CNR_, CNR_)

  // Write registers: ABF
  oRegAbf.CNR_ABF_CX_SP0 = signed2Unsigned(oRegAbf.CNR_ABF_CX_SP0, 10);
  oRegAbf.CNR_ABF_CX_SP1 = signed2Unsigned(oRegAbf.CNR_ABF_CX_SP1, 10);
  oRegAbf.CNR_ABF_CY_SP0 = signed2Unsigned(oRegAbf.CNR_ABF_CY_SP0, 10);
  oRegAbf.CNR_ABF_CY_SP1 = signed2Unsigned(oRegAbf.CNR_ABF_CY_SP1, 10);
  oRegAbf.CNR_ABF_R1 = signed2Unsigned(oRegAbf.CNR_ABF_R1, 9);
  oRegAbf.CNR_ABF_R2 = signed2Unsigned(oRegAbf.CNR_ABF_R2, 9);
  oRegAbf.CNR_ABF_Y_SP0 = signed2Unsigned(oRegAbf.CNR_ABF_Y_SP0, 10);
  oRegAbf.CNR_ABF_Y_SP1 = signed2Unsigned(oRegAbf.CNR_ABF_Y_SP1, 10);
  REGTBL_ABF(REGTBL_TO_WRITE_HWREG, oRegAbf.CNR_, rCNR, CNR_ABF_, CNR_)

  // Write registers: CCR
  oRegCcr.CNR_CCR_CEN_U = signed2Unsigned(oRegCcr.CNR_CCR_CEN_U, 6);
  oRegCcr.CNR_CCR_CEN_V = signed2Unsigned(oRegCcr.CNR_CCR_CEN_V, 6);
  oRegCcr.CNR_CCR_HUE_SP1 = signed2Unsigned(oRegCcr.CNR_CCR_HUE_SP1, 8);
  oRegCcr.CNR_CCR_HUE_SP2 = signed2Unsigned(oRegCcr.CNR_CCR_HUE_SP2, 8);
  oRegCcr.CNR_CCR_SLK_SP0 = signed2Unsigned(oRegCcr.CNR_CCR_SLK_SP0, 6);
  oRegCcr.CNR_CCR_SLK_SP1 = signed2Unsigned(oRegCcr.CNR_CCR_SLK_SP1, 6);
  oRegCcr.CNR_CCR_SLK_SP2 = signed2Unsigned(oRegCcr.CNR_CCR_SLK_SP2, 6);
  oRegCcr.CNR_CCR_SLK_SP3 = signed2Unsigned(oRegCcr.CNR_CCR_SLK_SP3, 6);
  REGTBL_CCR(REGTBL_TO_WRITE_HWREG, oRegCcr.CNR_, rCNR, CNR_CCR_, CNR_)

  // Write registers: EE
  oRegEe.EE_CE_SLMOD_Y1 = signed2Unsigned(oRegEe.EE_CE_SLMOD_Y1, 4);
  oRegEe.EE_CE_SLMOD_Y2 = signed2Unsigned(oRegEe.EE_CE_SLMOD_Y2, 4);
  oRegEe.EE_GLUT_S1 = signed2Unsigned(oRegEe.EE_GLUT_S1, 8);
  oRegEe.EE_GLUT_S2 = signed2Unsigned(oRegEe.EE_GLUT_S2, 8);
  oRegEe.EE_GLUT_S3 = signed2Unsigned(oRegEe.EE_GLUT_S3, 8);
  oRegEe.EE_GLUT_S4 = signed2Unsigned(oRegEe.EE_GLUT_S4, 8);
  oRegEe.EE_GLUT_S5 = signed2Unsigned(oRegEe.EE_GLUT_S5, 8);
  REGTBL_EE(REGTBL_TO_WRITE_HWREG, oRegEe.EE_, rEE, EE_, EE_)
}

};  // namespace NSIspTuning
