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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#include <fw_msyuv.h>
#include <util.h>
#include <cmath>  // sqrtf, powf
#include <algorithm>  // min, max
using std::min;
using std::max;

const int msyuvDsFactorLog2[MSYUV_DS_MODE_COUNT][6] = {
  { 1, 1, 1, 1, 1, 1 },  // DS2
  { 2, 2, 2, 2, 2, 2 },  // DS4
  { 2, 1, 1, 1, 1, 1 },  // DS42
};

static int unsigned2Signed(int num, int bitDepth) {
  return (num < ((1 << bitDepth) >> 1)) ? num : num - (1 << bitDepth);
}

int weight2Var(int weight, int wtcMode) {
  // From TNR (W2V_tbl + 128) >> 8
  static int weight2VarLut[256] = {
    256, 236, 218, 202, 188, 175, 164, 153, 144, 135, 128, 120, 114, 108,
    102, 97, 92, 88, 84, 80, 76, 73, 70, 67, 64, 61, 59, 57, 55, 52, 51,
    49, 47, 45, 44, 42, 41, 40, 38, 37, 36, 35, 34, 33, 32, 31, 30, 29,
    28, 28, 27, 26, 26, 25, 24, 24, 23, 22, 22, 21, 21, 20, 20, 19, 19,
    19, 18, 18, 17, 17, 17, 16, 16, 16, 15, 15, 15, 14, 14, 14, 14, 13,
    13, 13, 13, 12, 12, 12, 12, 12, 11, 11, 11, 11, 11, 10, 10, 10, 10,
    10, 10, 9, 9, 9, 9, 9, 9, 9, 8, 8, 8, 8, 8, 8, 8, 8, 8, 7, 7, 7, 7,
    7, 7, 7, 7, 7, 7, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 5, 5, 5, 5,
    5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4,
    4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 3, 3, 3, 3, 3, 3, 3,
    3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
    3, 3, 3, 3, 3, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
    2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2
  };
  return (wtcMode == 1) ? weight2VarLut[weight] : 255 - weight;
}

int calcSlope(int x0, int y0, int x1, int y1, int baseSlp, int minSlp,
              int maxSlp) {
  int slp = 0;
  if (x0 < x1) {
    double dSlp = static_cast<double>(baseSlp) * (y1 - y0) / (x1 - x0);
    slp = (dSlp > 0) ? static_cast<int>(dSlp + 0.5)
                     : static_cast<int>(dSlp - 0.5);
    slp = clip(slp, minSlp, maxSlp);
  }
  return slp;
}

float getTnrAlpha(const RegisterMsyuvTop &iRegMsyuvTop,
                  const RegisterSwTnr    &iRegSwTnr,
                  int                     scale) {
  if (iRegMsyuvTop.MSYUV_DS_MODE == MSYUV_DS4) {
    scale *= 2;
  } else if (iRegMsyuvTop.MSYUV_DS_MODE == MSYUV_DS42) {
    if (scale > 0) {
      scale += 1;
    }
  }
  scale = clip(scale, 0, 5);

  float alphaDsRatio =
    static_cast<float>(iRegSwTnr.TNR_ALPHA_DOWN_RATE_Y) / 255;
  float alphaMax = static_cast<float>(iRegSwTnr.TNR_ALPHA_MAX_Y) / 1024;
  alphaMax = alphaMax * powf(alphaDsRatio, static_cast<float>(5 - scale));

  int alphaRatio = 0;
  if (scale == 0) {
    alphaRatio = iRegSwTnr.TNR_ALPHA_RATE_Y0;
  } else if (scale == 1) {
    alphaRatio = iRegSwTnr.TNR_ALPHA_RATE_Y1;
  } else if (scale == 2) {
    alphaRatio = iRegSwTnr.TNR_ALPHA_RATE_Y2;
  } else if (scale == 3) {
    alphaRatio = iRegSwTnr.TNR_ALPHA_RATE_Y3;
  } else if (scale == 4) {
    alphaRatio = iRegSwTnr.TNR_ALPHA_RATE_Y4;
  } else if (scale == 5) {
    alphaRatio = iRegSwTnr.TNR_ALPHA_RATE_Y5;
  }

  float alpha = clip(alphaMax * alphaRatio / 32, 0.f, 1.f);
  return alpha;
}

void setTnrLink(const RegisterMsyuvTop       &iRegMsyuvTop,
                const RegisterMsyuvMssnr     &iRegMsyuvMssnr,
                const RegisterSwTnr          &iRegSwTnr,
                const ParamMsyuvMssnr::Param &prm,
                RegisterSnr                  &oRegSnr,
                int                           scale) {
  if (iRegMsyuvTop.MSYUV_MODE == MSYUV_MFNR) {
    // TNR_GAINs are related to MFNR total weight
    // - numFrame <= 8: weight step = 32, total weight = numFrame * 32
    // - numFrame >  8: weight step = 256 / numFrame, total weight = 256
    int numFrame = min(iRegMsyuvTop.MSYUV_NUM_FRAME, 8);
    int tnrGain[8] = {};
    int tnrBld[8] = {};
    for (int i = 1; i <= 7; ++i) {
      float noiseRatio = sqrtf(static_cast<float>(numFrame) / i);
      float gain = powf(noiseRatio, static_cast<float>(prm._TNR_GAIN) / 64);
      float bld = powf(noiseRatio, static_cast<float>(prm._TNR_BLD) / 64);
      tnrGain[i] = clip(static_cast<int>(gain * 16 + 0.5f), 16, 255);
      tnrBld[i] = clip(static_cast<int>(bld * 16 + 0.5f), 16, 255);
    }
    oRegSnr.SNR_TNR_MODE              = 1;
    oRegSnr.SNR_TNR_GAIN_MIN_RATIO    = 255;
    oRegSnr.SNR_TNR_GAIN0             = tnrGain[1];
    oRegSnr.SNR_TNR_GAIN1             = tnrGain[1];
    oRegSnr.SNR_TNR_GAIN2             = tnrGain[2];
    oRegSnr.SNR_TNR_GAIN3             = tnrGain[3];
    oRegSnr.SNR_TNR_GAIN4             = tnrGain[4];
    oRegSnr.SNR_TNR_GAIN5             = tnrGain[5];
    oRegSnr.SNR_TNR_GAIN6             = tnrGain[6];
    oRegSnr.SNR_TNR_GAIN7             = tnrGain[7];
    oRegSnr.SNR_TNR_GAIN8             = 16;
    oRegSnr.SNR_TNR_BLD_MIN_RATIO     = 255;
    oRegSnr.SNR_TNR_BLD0              = tnrBld[1];
    oRegSnr.SNR_TNR_BLD1              = tnrBld[1];
    oRegSnr.SNR_TNR_BLD2              = tnrBld[2];
    oRegSnr.SNR_TNR_BLD3              = tnrBld[3];
    oRegSnr.SNR_TNR_BLD4              = tnrBld[4];
    oRegSnr.SNR_TNR_BLD5              = tnrBld[5];
    oRegSnr.SNR_TNR_BLD6              = tnrBld[6];
    oRegSnr.SNR_TNR_BLD7              = tnrBld[7];
    oRegSnr.SNR_TNR_BLD8              = 16;
    oRegSnr.SNR_TNR_CEN_GAIN          = prm._TNR_CEN_GAIN;
    oRegSnr.SNR_TNR_C_GAIN            = prm._TNR_C_GAIN;
    oRegSnr.SNR_TNR_PRE_BLD_MIN_RATIO = 255;
    oRegSnr.SNR_TNR_PRE_BLD0          = 16;
    oRegSnr.SNR_TNR_PRE_BLD1          = 16;
    oRegSnr.SNR_TNR_PRE_BLD2          = 16;
    oRegSnr.SNR_TNR_PRE_BLD3          = 16;
    oRegSnr.SNR_TNR_PRE_BLD4          = 16;
    oRegSnr.SNR_TNR_PRE_BLD5          = 16;
    oRegSnr.SNR_TNR_PRE_BLD6          = 16;
    oRegSnr.SNR_TNR_PRE_BLD7          = 16;
    oRegSnr.SNR_TNR_PRE_BLD8          = 16;
    oRegSnr.SNR_TNR_PRE_BLD_C_GAIN    = 16;
    oRegSnr.SNR_TNR_PRE_Y_BLD         = 64;
    oRegSnr.SNR_TNR_PRE_C_BLD         = 64;
  } else if (iRegMsyuvTop.MSYUV_MODE == MSYUV_MCNR) {
    const float stdDsRatio = 1.8;
    const float stdTarget = 0.5;
    // Use unsigned int for array indexing to avoid Coverity violation
    unsigned int dsMode = iRegMsyuvTop.MSYUV_DS_MODE;
    int scaleRatioLog2 = 0;
    for (int i = 0; i < scale; ++i) {
      scaleRatioLog2 += msyuvDsFactorLog2[dsMode][i];
    }
    float std =
      static_cast<float>(iRegMsyuvMssnr.MSYUV_F0_SNR_TNR_IN_Y_STD) / 4;
    std = std / powf(stdDsRatio, static_cast<float>(scaleRatioLog2));
    std = max(std, stdTarget);
    float alphaTarget = (std * std - stdTarget * stdTarget)
                        / (std * std + stdTarget * stdTarget);
    float alpha = getTnrAlpha(iRegMsyuvTop, iRegSwTnr, scale);
    alpha = min(alpha, alphaTarget);
    int wtcMode = iRegSwTnr.TNR_WTC_MODE;
    if (iRegSwTnr.TNR_RSV_C0 != 0) {
      wtcMode = (iRegSwTnr.TNR_RSV_C0 >> scale) & 1;
    }
    float gainVar = weight2Var(prm._TNR_GAIN_WEI, wtcMode);
    float gainAlphaReal = (256.f - gainVar) / (256.f + gainVar);
    float bldVar = weight2Var(prm._TNR_BLD_WEI, wtcMode);
    float bldAlphaReal = (256.f - bldVar) / (256.f + bldVar);
    float gainAlpha = min(alpha, gainAlphaReal);
    float bldAlpha = min(alpha, bldAlphaReal);
    float gainVarBase = 256.f * (1 - gainAlpha) / (1 + gainAlpha);
    float bldVarBase = 256.f * (1 - bldAlpha) / (1 + bldAlpha);
    int tnrGain[9] = {};
    int tnrBld[9] = {};
    int tnrPreBld[9] = {};
    float ratioTnrGain = static_cast<float>(prm._TNR_GAIN) / 64;
    float ratioTnrBld = static_cast<float>(prm._TNR_BLD) / 64;
    float ratioTnrPreBld = static_cast<float>(prm._TNR_PRE_BLD) / 64;
    for (int i = 0; i < 9; ++i) {
      float gainStdRatio = sqrtf(static_cast<float>(1 << i) / gainVarBase);
      float bldStdRatio = sqrtf(static_cast<float>(1 << i) / bldVarBase);
      float occlGain =  // Occlusion gain
        (i <= 7) ? static_cast<float>(prm._TNR_GAIN_OCCL) / 64 : 1.0f;
      float gain = powf(gainStdRatio, ratioTnrGain * occlGain);
      float bld = powf(bldStdRatio, ratioTnrBld * occlGain);
      float preBld = powf(bldStdRatio, ratioTnrPreBld);
      tnrGain[i] = clip(static_cast<int>(gain * 16 + 0.5f), 16, 255);
      tnrBld[i] = clip(static_cast<int>(bld * 16 + 0.5f), 16, 255);
      tnrPreBld[i] = clip(static_cast<int>(preBld * 16 + 0.5f), 16, 255);
    }
    oRegSnr.SNR_TNR_MODE              = (wtcMode == 0) ? 0 : 2;
    oRegSnr.SNR_TNR_GAIN_MIN_RATIO    = 255;
    oRegSnr.SNR_TNR_GAIN0             = tnrGain[0];
    oRegSnr.SNR_TNR_GAIN1             = tnrGain[1];
    oRegSnr.SNR_TNR_GAIN2             = tnrGain[2];
    oRegSnr.SNR_TNR_GAIN3             = tnrGain[3];
    oRegSnr.SNR_TNR_GAIN4             = tnrGain[4];
    oRegSnr.SNR_TNR_GAIN5             = tnrGain[5];
    oRegSnr.SNR_TNR_GAIN6             = tnrGain[6];
    oRegSnr.SNR_TNR_GAIN7             = tnrGain[7];
    oRegSnr.SNR_TNR_GAIN8             = tnrGain[8];
    oRegSnr.SNR_TNR_BLD_MIN_RATIO     = 255;
    oRegSnr.SNR_TNR_BLD0              = tnrBld[0];
    oRegSnr.SNR_TNR_BLD1              = tnrBld[1];
    oRegSnr.SNR_TNR_BLD2              = tnrBld[2];
    oRegSnr.SNR_TNR_BLD3              = tnrBld[3];
    oRegSnr.SNR_TNR_BLD4              = tnrBld[4];
    oRegSnr.SNR_TNR_BLD5              = tnrBld[5];
    oRegSnr.SNR_TNR_BLD6              = tnrBld[6];
    oRegSnr.SNR_TNR_BLD7              = tnrBld[7];
    oRegSnr.SNR_TNR_BLD8              = tnrBld[8];
    oRegSnr.SNR_TNR_CEN_GAIN          = prm._TNR_CEN_GAIN;
    oRegSnr.SNR_TNR_C_GAIN            = prm._TNR_C_GAIN;
    oRegSnr.SNR_TNR_PRE_BLD_MIN_RATIO = 255;
    oRegSnr.SNR_TNR_PRE_BLD0          = tnrPreBld[0];
    oRegSnr.SNR_TNR_PRE_BLD1          = tnrPreBld[1];
    oRegSnr.SNR_TNR_PRE_BLD2          = tnrPreBld[2];
    oRegSnr.SNR_TNR_PRE_BLD3          = tnrPreBld[3];
    oRegSnr.SNR_TNR_PRE_BLD4          = tnrPreBld[4];
    oRegSnr.SNR_TNR_PRE_BLD5          = tnrPreBld[5];
    oRegSnr.SNR_TNR_PRE_BLD6          = tnrPreBld[6];
    oRegSnr.SNR_TNR_PRE_BLD7          = tnrPreBld[7];
    oRegSnr.SNR_TNR_PRE_BLD8          = tnrPreBld[8];
    oRegSnr.SNR_TNR_PRE_BLD_C_GAIN    = prm._TNR_PRE_BLD_C_GAIN;
    oRegSnr.SNR_TNR_PRE_Y_BLD         = prm._TNR_PRE_Y_BLD;
    oRegSnr.SNR_TNR_PRE_C_BLD         = prm._TNR_PRE_C_BLD;
  } else {
    oRegSnr.SNR_TNR_MODE              = 1;
    oRegSnr.SNR_TNR_GAIN_MIN_RATIO    = 255;
    oRegSnr.SNR_TNR_GAIN0             = 16;
    oRegSnr.SNR_TNR_GAIN1             = 16;
    oRegSnr.SNR_TNR_GAIN2             = 16;
    oRegSnr.SNR_TNR_GAIN3             = 16;
    oRegSnr.SNR_TNR_GAIN4             = 16;
    oRegSnr.SNR_TNR_GAIN5             = 16;
    oRegSnr.SNR_TNR_GAIN6             = 16;
    oRegSnr.SNR_TNR_GAIN7             = 16;
    oRegSnr.SNR_TNR_GAIN8             = 16;
    oRegSnr.SNR_TNR_BLD_MIN_RATIO     = 255;
    oRegSnr.SNR_TNR_BLD0              = 16;
    oRegSnr.SNR_TNR_BLD1              = 16;
    oRegSnr.SNR_TNR_BLD2              = 16;
    oRegSnr.SNR_TNR_BLD3              = 16;
    oRegSnr.SNR_TNR_BLD4              = 16;
    oRegSnr.SNR_TNR_BLD5              = 16;
    oRegSnr.SNR_TNR_BLD6              = 16;
    oRegSnr.SNR_TNR_BLD7              = 16;
    oRegSnr.SNR_TNR_BLD8              = 16;
    oRegSnr.SNR_TNR_CEN_GAIN          = 16;
    oRegSnr.SNR_TNR_C_GAIN            = 16;
    oRegSnr.SNR_TNR_PRE_BLD_MIN_RATIO = 255;
    oRegSnr.SNR_TNR_PRE_BLD0          = 16;
    oRegSnr.SNR_TNR_PRE_BLD1          = 16;
    oRegSnr.SNR_TNR_PRE_BLD2          = 16;
    oRegSnr.SNR_TNR_PRE_BLD3          = 16;
    oRegSnr.SNR_TNR_PRE_BLD4          = 16;
    oRegSnr.SNR_TNR_PRE_BLD5          = 16;
    oRegSnr.SNR_TNR_PRE_BLD6          = 16;
    oRegSnr.SNR_TNR_PRE_BLD7          = 16;
    oRegSnr.SNR_TNR_PRE_BLD8          = 16;
    oRegSnr.SNR_TNR_PRE_BLD_C_GAIN    = 16;
    oRegSnr.SNR_TNR_PRE_Y_BLD         = 64;
    oRegSnr.SNR_TNR_PRE_C_BLD         = 64;
  }
}

void fwMsyuvMssnr(const RegisterMsyuvTop   &iRegMsyuvTop,
                  const RegisterMsyuvMssnr &iRegMsyuvMssnr,
                  const RegisterSwTnr      &iRegSwTnr,
                  RegisterSnr              &oRegSnr,
                  int                       scale) {
  ParamMsyuvMssnr::Param prm;

  if (scale == 0) {
    REGTBL_MSYUV_MSSNR_F0(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMssnr.MSYUV_F0_SNR_, , )
    setTnrLink(iRegMsyuvTop, iRegMsyuvMssnr, iRegSwTnr, prm, oRegSnr, scale);
    return;
  }

  REGTBL_MSYUV_MSSNR_F1(REGTBL_TO_ASSIGN,
    prm._, iRegMsyuvMssnr.MSYUV_F1_SNR_, , )
  if (scale == 2) {
    REGTBL_MSYUV_MSSNR_F2(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMssnr.MSYUV_F2_SNR_, , )
  } else if (scale == 3) {
    REGTBL_MSYUV_MSSNR_F3(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMssnr.MSYUV_F3_SNR_, , )
  } else if (scale == 4) {
    REGTBL_MSYUV_MSSNR_F4(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMssnr.MSYUV_F4_SNR_, , )
  } else if (scale == 5) {
    REGTBL_MSYUV_MSSNR_F5(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMssnr.MSYUV_F5_SNR_, , )
  }

  // Control
  oRegSnr.SNR_ENY      = prm._ENY;
  oRegSnr.SNR_ENC      = prm._ENC;
  oRegSnr.SNR_Y_L3_OFF = prm._Y_L3_OFF;

  // Filter selection
  oRegSnr.SNR_Y_PFLT_IDX = prm._Y_PFLT_IDX;
  oRegSnr.SNR_Y_FLT1_IDX = prm._Y_FLT1_IDX;
  oRegSnr.SNR_Y_FLT2_IDX = prm._Y_FLT2_IDX;
  oRegSnr.SNR_Y_FLT3_IDX = prm._Y_FLT3_IDX;
  oRegSnr.SNR_C_FLT_IDX  = prm._C_FLT_IDX;

  // Smooth-edge
  if (scale == 1) {
    oRegSnr.SNR_Y_SM_EDGE     = prm._Y_SM_EDGE;
    oRegSnr.SNR_Y_SM_EDGE_TH  = prm._Y_SM_EDGE_TH;
    oRegSnr.SNR_Y_SM_EDGE_SL  = prm._Y_SM_EDGE_SL;
    oRegSnr.SNR_Y_SM_EDGE_STR = prm._Y_SM_EDGE_STR;
    oRegSnr.SNR_C_SM_EDGE     = prm._C_SM_EDGE;
    oRegSnr.SNR_C_SM_EDGE_STR = prm._C_SM_EDGE_STR;
  } else {
    oRegSnr.SNR_Y_SM_EDGE     = 0;
    oRegSnr.SNR_Y_SM_EDGE_TH  = 32;
    oRegSnr.SNR_Y_SM_EDGE_SL  = 3;
    oRegSnr.SNR_Y_SM_EDGE_STR = 16;
    oRegSnr.SNR_C_SM_EDGE     = 0;
    oRegSnr.SNR_C_SM_EDGE_STR = 0;
  }

  // NLM
  if (scale == 1) {
    oRegSnr.SNR_Y_NLM_EDGE_TH = prm._Y_NLM_EDGE_TH;
    oRegSnr.SNR_Y_NLM_EDGE_SL = prm._Y_NLM_EDGE_SL;
    oRegSnr.SNR_Y_NLM_ACT_TH  = prm._Y_NLM_ACT_TH;
    oRegSnr.SNR_Y_NLM_ACT_SL  = prm._Y_NLM_ACT_SL;
  } else {
    oRegSnr.SNR_Y_NLM_EDGE_TH = 255;
    oRegSnr.SNR_Y_NLM_EDGE_SL = 8;
    oRegSnr.SNR_Y_NLM_ACT_TH  = 0;
    oRegSnr.SNR_Y_NLM_ACT_SL  = 8;
  }

  // Impulse noise reduction
  if (scale == 1) {
    oRegSnr.SNR_Y_IM_TH      = prm._Y_IM_TH;
    oRegSnr.SNR_Y_IM_ACT_TH  = prm._Y_IM_ACT_TH;
    oRegSnr.SNR_Y_IM_DECT_LV = prm._Y_IM_DECT_LV;
  } else {
    oRegSnr.SNR_Y_IM_TH      = 255;
    oRegSnr.SNR_Y_IM_ACT_TH  = 16;
    oRegSnr.SNR_Y_IM_DECT_LV = 4;
  }

  // Pre-filter
  oRegSnr.SNR_CEN_GAIN_LO_TH     = prm._CEN_GAIN;
  oRegSnr.SNR_CEN_GAIN_HI_TH     = prm._CEN_GAIN;
  oRegSnr.SNR_CEN_GAIN_LO_TH_LPF = prm._CEN_GAIN;
  oRegSnr.SNR_CEN_GAIN_HI_TH_LPF = prm._CEN_GAIN;

  // Linear regression
  oRegSnr.SNR_Y_SLOPE_H_TH = prm._Y_SLOPE_TH;
  oRegSnr.SNR_Y_SLOPE_V_TH = min((prm._Y_SLOPE_TH * 9 + 4) / 8, 255);
  oRegSnr.SNR_C_ALPHA_TH4  = prm._C_ALPHA_TH;
  oRegSnr.SNR_C_ALPHA_TH3  = (prm._C_ALPHA_TH * 4 + 2) / 5;
  oRegSnr.SNR_C_ALPHA_TH2  = (prm._C_ALPHA_TH * 3 + 2) / 5;
  oRegSnr.SNR_C_ALPHA_TH1  = (prm._C_ALPHA_TH * 2 + 2) / 5;

  // Luma gain curve
  oRegSnr.SNR_Y_CPX1       = prm._Y_CPX1;
  oRegSnr.SNR_Y_CPX2       = prm._Y_CPX2;
  oRegSnr.SNR_Y_CPX3       = prm._Y_CPX3;
  oRegSnr.SNR_Y_CPX4       = prm._Y_CPX4;
  oRegSnr.SNR_Y_CPX5       = prm._Y_CPX5;
  oRegSnr.SNR_Y_CPX6       = prm._Y_CPX6;
  oRegSnr.SNR_Y_CPX7       = prm._Y_CPX7;
  oRegSnr.SNR_Y_CPX8       = prm._Y_CPX8;
  oRegSnr.SNR_Y_SCALE_CPY0 = prm._Y_SCALE_CPY0;
  oRegSnr.SNR_Y_SCALE_CPY1 = prm._Y_SCALE_CPY1;
  oRegSnr.SNR_Y_SCALE_CPY2 = prm._Y_SCALE_CPY2;
  oRegSnr.SNR_Y_SCALE_CPY3 = prm._Y_SCALE_CPY3;
  oRegSnr.SNR_Y_SCALE_CPY4 = prm._Y_SCALE_CPY4;
  oRegSnr.SNR_Y_SCALE_CPY5 = prm._Y_SCALE_CPY5;
  oRegSnr.SNR_Y_SCALE_CPY6 = prm._Y_SCALE_CPY6;
  oRegSnr.SNR_Y_SCALE_CPY7 = prm._Y_SCALE_CPY7;
  oRegSnr.SNR_Y_SCALE_CPY8 = prm._Y_SCALE_CPY8;
  oRegSnr.SNR_Y_SCALE_SP0  = calcSlope(0, prm._Y_SCALE_CPY0,
                                       prm._Y_CPX1, prm._Y_SCALE_CPY1,
                                       128, -15, 15);
  oRegSnr.SNR_Y_SCALE_SP1  = calcSlope(prm._Y_CPX1, prm._Y_SCALE_CPY1,
                                       prm._Y_CPX2, prm._Y_SCALE_CPY2,
                                       128, -15, 15);
  oRegSnr.SNR_Y_SCALE_SP2  = calcSlope(prm._Y_CPX2, prm._Y_SCALE_CPY2,
                                       prm._Y_CPX3, prm._Y_SCALE_CPY3,
                                       128, -15, 15);
  oRegSnr.SNR_Y_SCALE_SP3  = calcSlope(prm._Y_CPX3, prm._Y_SCALE_CPY3,
                                       prm._Y_CPX4, prm._Y_SCALE_CPY4,
                                       128, -15, 15);
  oRegSnr.SNR_Y_SCALE_SP4  = calcSlope(prm._Y_CPX4, prm._Y_SCALE_CPY4,
                                       prm._Y_CPX5, prm._Y_SCALE_CPY5,
                                       128, -15, 15);
  oRegSnr.SNR_Y_SCALE_SP5  = calcSlope(prm._Y_CPX5, prm._Y_SCALE_CPY5,
                                       prm._Y_CPX6, prm._Y_SCALE_CPY6,
                                       128, -15, 15);
  oRegSnr.SNR_Y_SCALE_SP6  = calcSlope(prm._Y_CPX6, prm._Y_SCALE_CPY6,
                                       prm._Y_CPX7, prm._Y_SCALE_CPY7,
                                       128, -15, 15);
  oRegSnr.SNR_Y_SCALE_SP7  = calcSlope(prm._Y_CPX7, prm._Y_SCALE_CPY7,
                                       prm._Y_CPX8, prm._Y_SCALE_CPY8,
                                       128, -15, 15);
  oRegSnr.SNR_Y_SCALE_SP8  = prm._Y_SCALE_SP8;

  // SLK gain curve
  oRegSnr.SNR_SLK_GAIN0 =
    16 + ((oRegSnr.SNR_SLK_GAIN0 - 16) * prm._SLK_STR + 8) / 16;
  oRegSnr.SNR_SLK_GAIN1 =
    16 + ((oRegSnr.SNR_SLK_GAIN1 - 16) * prm._SLK_STR + 8) / 16;
  oRegSnr.SNR_SLK_GAIN2 =
    16 + ((oRegSnr.SNR_SLK_GAIN2 - 16) * prm._SLK_STR + 8) / 16;
  oRegSnr.SNR_SLK_GAIN3 =
    16 + ((oRegSnr.SNR_SLK_GAIN3 - 16) * prm._SLK_STR + 8) / 16;
  oRegSnr.SNR_SLK_GAIN0 = clip(oRegSnr.SNR_SLK_GAIN0, 16, 63);
  oRegSnr.SNR_SLK_GAIN1 = clip(oRegSnr.SNR_SLK_GAIN1, 16, 63);
  oRegSnr.SNR_SLK_GAIN2 = clip(oRegSnr.SNR_SLK_GAIN2, 16, 63);
  oRegSnr.SNR_SLK_GAIN3 = clip(oRegSnr.SNR_SLK_GAIN3, 16, 63);
  oRegSnr.SNR_SLK_SP0   = calcSlope(0, oRegSnr.SNR_SLK_GAIN0,
                                    oRegSnr.SNR_SLK_X1, oRegSnr.SNR_SLK_GAIN1,
                                    128, -31, 31);
  oRegSnr.SNR_SLK_SP1   = calcSlope(oRegSnr.SNR_SLK_X1, oRegSnr.SNR_SLK_GAIN1,
                                    oRegSnr.SNR_SLK_X2, oRegSnr.SNR_SLK_GAIN2,
                                    128, -31, 31);
  oRegSnr.SNR_SLK_SP2   = calcSlope(oRegSnr.SNR_SLK_X2, oRegSnr.SNR_SLK_GAIN2,
                                    oRegSnr.SNR_SLK_X3, oRegSnr.SNR_SLK_GAIN3,
                                    128, -31, 31);
  oRegSnr.SNR_SLK_SP3   = (oRegSnr.SNR_SLK_SP3 * prm._SLK_STR + 8) / 16;
  oRegSnr.SNR_SLK_SP3   = clip(oRegSnr.SNR_SLK_SP3, -31, 31);

  // Adaptive NR
  oRegSnr.SNR_STD_ADAPTIVE_L0     = prm._STD_ADAPTIVE;
  oRegSnr.SNR_STD_ADAPTIVE_L1     = prm._STD_ADAPTIVE;
  oRegSnr.SNR_STD_ADAPTIVE_L2     = prm._STD_ADAPTIVE;
  oRegSnr.SNR_STD_ADAPTIVE_L3     = prm._STD_ADAPTIVE;
  oRegSnr.SNR_STD_TO_ACT_RATIO    = 51;
  oRegSnr.SNR_STD_TO_AI_ACT_RATIO = 51;
  oRegSnr.SNR_ACT_TO_STD_RATIO    = 80;

  // Activity-dependent NR
  oRegSnr.SNR_ACT_DIF_LO_TH  = 16;
  oRegSnr.SNR_ACT_DIF_HI_TH  = 16;
  oRegSnr.SNR_ACT_DIF_GAIN   = 0;
  oRegSnr.SNR_Y_ACT_CEN_TH   = 32;
  oRegSnr.SNR_Y_ACT_CEN_OFT  = 32;
  oRegSnr.SNR_Y_ACT_CEN_GAIN = 0;

  // STD
  // Use unsigned int for array indexing to avoid Coverity violation
  unsigned int dsMode = iRegMsyuvTop.MSYUV_DS_MODE;
  unsigned int uScale = scale;
  int dsFactor = 1 << msyuvDsFactorLog2[dsMode][uScale];
  oRegSnr.SNR_Y_L0_STD         = (prm._Y_STD + 1) / 2;
  oRegSnr.SNR_Y_L1_STD         = prm._Y_STD;
  oRegSnr.SNR_Y_L2_STD         = (dsFactor == 4) ? prm._Y_STD
                                                 : (scale == 1)
                                                   ? (prm._Y_STD + 1) / 2
                                                   : 0;
  oRegSnr.SNR_Y_L3_STD         = (dsFactor == 4 && scale == 1)
                                 ? (prm._Y_STD + 1) / 2
                                 : 0;
  oRegSnr.SNR_C_STD            = prm._C_STD;
  oRegSnr.SNR_C_REF_Y_STD      = prm._C_REF_Y_STD;
  oRegSnr.SNR_C_REF_Y_EDGE_STD = (scale == 1) ? prm._C_REF_Y_EDGE_STD : 1980;

  // Multi-level NR
  oRegSnr.SNR_Y_L1_RNG_RAT_TH = prm._Y_L1_RNG_RAT_TH;
  oRegSnr.SNR_Y_L2_RNG_RAT_TH = (dsFactor == 4 || scale == 1)
                                ? prm._Y_L2_RNG_RAT_TH
                                : 15;
  oRegSnr.SNR_Y_L3_RNG_RAT_TH = (dsFactor == 4 && scale == 1)
                                ? prm._Y_L3_RNG_RAT_TH
                                : 15;
  oRegSnr.SNR_Y_L0_HF_W       = prm._Y_L0_HF_W;
  oRegSnr.SNR_Y_L1_HF_W       = prm._Y_L1_HF_W;
  oRegSnr.SNR_Y_L2_HF_W       = prm._Y_L2_HF_W;
  oRegSnr.SNR_Y_L3_HF_W       = prm._Y_L3_HF_W;

  // Coring
  oRegSnr.SNR_Y_HF_CORE_TH = 0;
  oRegSnr.SNR_Y_HF_CORE_SL = 2;
  oRegSnr.SNR_Y_HF_CLIP    = 255;

  // Blending
  oRegSnr.SNR_Y_HF_BAL_STR = 32;
  oRegSnr.SNR_Y_HF_ACT_Y0  = prm._Y_BLD;
  oRegSnr.SNR_Y_HF_ACT_Y1  = prm._Y_BLD;
  oRegSnr.SNR_Y_HF_ACT_Y2  = prm._Y_BLD;
  oRegSnr.SNR_Y_HF_ACT_Y3  = prm._Y_BLD;
  oRegSnr.SNR_Y_HF_ACT_Y4  = prm._Y_BLD;
  oRegSnr.SNR_Y_HF_ACT_SP0 = 0;
  oRegSnr.SNR_Y_HF_ACT_SP1 = 0;
  oRegSnr.SNR_Y_HF_ACT_SP2 = 0;
  oRegSnr.SNR_Y_HF_ACT_SP3 = 0;
  oRegSnr.SNR_Y_HF_ACT_SP4 = 0;
  oRegSnr.SNR_C_HF_BAL_STR = 32;
  oRegSnr.SNR_C_BLD        = prm._C_BLD;

  // Dithering
  oRegSnr.SNR_Y_DITH   = prm._Y_DITH;
  oRegSnr.SNR_C_DITH_U = prm._C_DITH;
  oRegSnr.SNR_C_DITH_V = prm._C_DITH;

  // Activity map selection
  oRegSnr.SNR_Y_ACT_BLD = prm._Y_ACT_BLD;

  // TNR link
  setTnrLink(iRegMsyuvTop, iRegMsyuvMssnr, iRegSwTnr, prm, oRegSnr, scale);
}

void fwMsyuvMssnrs(const RegisterMsyuvMssnrs &iRegMsyuvMssnrs,
                   RegisterSnrs              &oRegSnrs,
                   int                        scale) {
  if (scale == 0) {
    return;
  }

  ParamMsyuvMssnrs::Param prm;
  REGTBL_MSYUV_MSSNRS_F1(REGTBL_TO_ASSIGN,
    prm._, iRegMsyuvMssnrs.MSYUV_F1_SNRS_, , )
  if (scale == 2) {
    REGTBL_MSYUV_MSSNRS_F2(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMssnrs.MSYUV_F2_SNRS_, , )
  } else if (scale == 3) {
    REGTBL_MSYUV_MSSNRS_F3(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMssnrs.MSYUV_F3_SNRS_, , )
  } else if (scale == 4) {
    REGTBL_MSYUV_MSSNRS_F4(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMssnrs.MSYUV_F4_SNRS_, , )
  } else if (scale == 5) {
    REGTBL_MSYUV_MSSNRS_F5(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMssnrs.MSYUV_F5_SNRS_, , )
  }

  // Control
  oRegSnrs.SNRS_ENY = prm._ENY;
  oRegSnrs.SNRS_ENC = prm._ENC;

  // Filter selection
  oRegSnrs.SNRS_Y_FLT_IDX = prm._Y_FLT_IDX;
  oRegSnrs.SNRS_C_FLT_IDX = prm._C_FLT_IDX;

  // Smooth-edge
  if (scale == 1) {
    oRegSnrs.SNRS_Y_SM_EDGE     = prm._Y_SM_EDGE;
    oRegSnrs.SNRS_Y_SM_EDGE_TH  = prm._Y_SM_EDGE_TH;
    oRegSnrs.SNRS_Y_SM_EDGE_SL  = prm._Y_SM_EDGE_SL;
    oRegSnrs.SNRS_Y_SM_EDGE_STR = prm._Y_SM_EDGE_STR;
    oRegSnrs.SNRS_C_SM_EDGE     = prm._C_SM_EDGE;
    oRegSnrs.SNRS_C_SM_EDGE_STR = prm._C_SM_EDGE_STR;
  } else {
    oRegSnrs.SNRS_Y_SM_EDGE     = 0;
    oRegSnrs.SNRS_Y_SM_EDGE_TH  = 32;
    oRegSnrs.SNRS_Y_SM_EDGE_SL  = 3;
    oRegSnrs.SNRS_Y_SM_EDGE_STR = 16;
    oRegSnrs.SNRS_C_SM_EDGE     = 0;
    oRegSnrs.SNRS_C_SM_EDGE_STR = 0;
  }

  // NLM
  if (scale == 1) {
    oRegSnrs.SNRS_Y_NLM_EDGE_TH = prm._Y_NLM_EDGE_TH;
    oRegSnrs.SNRS_Y_NLM_EDGE_SL = prm._Y_NLM_EDGE_SL;
    oRegSnrs.SNRS_Y_NLM_ACT_TH  = prm._Y_NLM_ACT_TH;
    oRegSnrs.SNRS_Y_NLM_ACT_SL  = prm._Y_NLM_ACT_SL;
  } else {
    oRegSnrs.SNRS_Y_NLM_EDGE_TH = 255;
    oRegSnrs.SNRS_Y_NLM_EDGE_SL = 8;
    oRegSnrs.SNRS_Y_NLM_ACT_TH  = 0;
    oRegSnrs.SNRS_Y_NLM_ACT_SL  = 8;
  }

  // Impulse noise reduction
  if (scale == 1) {
    oRegSnrs.SNRS_Y_IM_TH      = prm._Y_IM_TH;
    oRegSnrs.SNRS_Y_IM_ACT_TH  = prm._Y_IM_ACT_TH;
    oRegSnrs.SNRS_Y_IM_DECT_LV = prm._Y_IM_DECT_LV;
  } else {
    oRegSnrs.SNRS_Y_IM_TH      = 255;
    oRegSnrs.SNRS_Y_IM_ACT_TH  = 16;
    oRegSnrs.SNRS_Y_IM_DECT_LV = 4;
  }

  // Pre-filter
  oRegSnrs.SNRS_CEN_GAIN_LO_TH = prm._CEN_GAIN;
  oRegSnrs.SNRS_CEN_GAIN_HI_TH = prm._CEN_GAIN;

  // Linear regression
  oRegSnrs.SNRS_Y_SLOPE_H_TH = prm._Y_SLOPE_TH;
  oRegSnrs.SNRS_Y_SLOPE_V_TH = min((prm._Y_SLOPE_TH * 9 + 4) / 8, 255);

  // Luma gain curve
  oRegSnrs.SNRS_Y_CPX1       = prm._Y_CPX1;
  oRegSnrs.SNRS_Y_CPX2       = prm._Y_CPX2;
  oRegSnrs.SNRS_Y_CPX3       = prm._Y_CPX3;
  oRegSnrs.SNRS_Y_CPX4       = prm._Y_CPX4;
  oRegSnrs.SNRS_Y_CPX5       = prm._Y_CPX5;
  oRegSnrs.SNRS_Y_CPX6       = prm._Y_CPX6;
  oRegSnrs.SNRS_Y_CPX7       = prm._Y_CPX7;
  oRegSnrs.SNRS_Y_CPX8       = prm._Y_CPX8;
  oRegSnrs.SNRS_Y_SCALE_CPY0 = prm._Y_SCALE_CPY0;
  oRegSnrs.SNRS_Y_SCALE_CPY1 = prm._Y_SCALE_CPY1;
  oRegSnrs.SNRS_Y_SCALE_CPY2 = prm._Y_SCALE_CPY2;
  oRegSnrs.SNRS_Y_SCALE_CPY3 = prm._Y_SCALE_CPY3;
  oRegSnrs.SNRS_Y_SCALE_CPY4 = prm._Y_SCALE_CPY4;
  oRegSnrs.SNRS_Y_SCALE_CPY5 = prm._Y_SCALE_CPY5;
  oRegSnrs.SNRS_Y_SCALE_CPY6 = prm._Y_SCALE_CPY6;
  oRegSnrs.SNRS_Y_SCALE_CPY7 = prm._Y_SCALE_CPY7;
  oRegSnrs.SNRS_Y_SCALE_CPY8 = prm._Y_SCALE_CPY8;
  oRegSnrs.SNRS_Y_SCALE_SP0  = calcSlope(0, prm._Y_SCALE_CPY0,
                                         prm._Y_CPX1, prm._Y_SCALE_CPY1,
                                         128, -15, 15);
  oRegSnrs.SNRS_Y_SCALE_SP1  = calcSlope(prm._Y_CPX1, prm._Y_SCALE_CPY1,
                                         prm._Y_CPX2, prm._Y_SCALE_CPY2,
                                         128, -15, 15);
  oRegSnrs.SNRS_Y_SCALE_SP2  = calcSlope(prm._Y_CPX2, prm._Y_SCALE_CPY2,
                                         prm._Y_CPX3, prm._Y_SCALE_CPY3,
                                         128, -15, 15);
  oRegSnrs.SNRS_Y_SCALE_SP3  = calcSlope(prm._Y_CPX3, prm._Y_SCALE_CPY3,
                                         prm._Y_CPX4, prm._Y_SCALE_CPY4,
                                         128, -15, 15);
  oRegSnrs.SNRS_Y_SCALE_SP4  = calcSlope(prm._Y_CPX4, prm._Y_SCALE_CPY4,
                                         prm._Y_CPX5, prm._Y_SCALE_CPY5,
                                         128, -15, 15);
  oRegSnrs.SNRS_Y_SCALE_SP5  = calcSlope(prm._Y_CPX5, prm._Y_SCALE_CPY5,
                                         prm._Y_CPX6, prm._Y_SCALE_CPY6,
                                         128, -15, 15);
  oRegSnrs.SNRS_Y_SCALE_SP6  = calcSlope(prm._Y_CPX6, prm._Y_SCALE_CPY6,
                                         prm._Y_CPX7, prm._Y_SCALE_CPY7,
                                         128, -15, 15);
  oRegSnrs.SNRS_Y_SCALE_SP7  = calcSlope(prm._Y_CPX7, prm._Y_SCALE_CPY7,
                                         prm._Y_CPX8, prm._Y_SCALE_CPY8,
                                         128, -15, 15);
  oRegSnrs.SNRS_Y_SCALE_SP8  = prm._Y_SCALE_SP8;

  // SLK gain curve
  oRegSnrs.SNRS_SLK_GAIN0 =
    16 + ((oRegSnrs.SNRS_SLK_GAIN0 - 16) * prm._SLK_STR + 8) / 16;
  oRegSnrs.SNRS_SLK_GAIN1 =
    16 + ((oRegSnrs.SNRS_SLK_GAIN1 - 16) * prm._SLK_STR + 8) / 16;
  oRegSnrs.SNRS_SLK_GAIN2 =
    16 + ((oRegSnrs.SNRS_SLK_GAIN2 - 16) * prm._SLK_STR + 8) / 16;
  oRegSnrs.SNRS_SLK_GAIN3 =
    16 + ((oRegSnrs.SNRS_SLK_GAIN3 - 16) * prm._SLK_STR + 8) / 16;
  oRegSnrs.SNRS_SLK_GAIN0 = clip(oRegSnrs.SNRS_SLK_GAIN0, 16, 63);
  oRegSnrs.SNRS_SLK_GAIN1 = clip(oRegSnrs.SNRS_SLK_GAIN1, 16, 63);
  oRegSnrs.SNRS_SLK_GAIN2 = clip(oRegSnrs.SNRS_SLK_GAIN2, 16, 63);
  oRegSnrs.SNRS_SLK_GAIN3 = clip(oRegSnrs.SNRS_SLK_GAIN3, 16, 63);
  oRegSnrs.SNRS_SLK_SP0   = calcSlope(0,
                                      oRegSnrs.SNRS_SLK_GAIN0,
                                      oRegSnrs.SNRS_SLK_X1,
                                      oRegSnrs.SNRS_SLK_GAIN1,
                                      128, -31, 31);
  oRegSnrs.SNRS_SLK_SP1   = calcSlope(oRegSnrs.SNRS_SLK_X1,
                                      oRegSnrs.SNRS_SLK_GAIN1,
                                      oRegSnrs.SNRS_SLK_X2,
                                      oRegSnrs.SNRS_SLK_GAIN2,
                                      128, -31, 31);
  oRegSnrs.SNRS_SLK_SP2   = calcSlope(oRegSnrs.SNRS_SLK_X2,
                                      oRegSnrs.SNRS_SLK_GAIN2,
                                      oRegSnrs.SNRS_SLK_X3,
                                      oRegSnrs.SNRS_SLK_GAIN3,
                                      128, -31, 31);
  oRegSnrs.SNRS_SLK_SP3   = (oRegSnrs.SNRS_SLK_SP3 * prm._SLK_STR + 8) / 16;
  oRegSnrs.SNRS_SLK_SP3   = clip(oRegSnrs.SNRS_SLK_SP3, -31, 31);

  // Adaptive NR
  oRegSnrs.SNRS_STD_ADAPTIVE_L0  = prm._STD_ADAPTIVE;
  oRegSnrs.SNRS_STD_ADAPTIVE_L1  = prm._STD_ADAPTIVE;
  oRegSnrs.SNRS_STD_TO_ACT_RATIO = 51;
  oRegSnrs.SNRS_ACT_TO_STD_RATIO = 80;

  // Activity-dependent NR
  oRegSnrs.SNRS_ACT_DIF_LO_TH  = 16;
  oRegSnrs.SNRS_ACT_DIF_HI_TH  = 16;
  oRegSnrs.SNRS_ACT_DIF_GAIN   = 0;
  oRegSnrs.SNRS_Y_ACT_CEN_TH   = 32;
  oRegSnrs.SNRS_Y_ACT_CEN_OFT  = 32;
  oRegSnrs.SNRS_Y_ACT_CEN_GAIN = 0;

  // STD
  oRegSnrs.SNRS_Y_L0_STD         = (prm._Y_STD + 1) / 2;
  oRegSnrs.SNRS_Y_L1_STD         = prm._Y_STD;
  oRegSnrs.SNRS_C_STD            = prm._C_STD;
  oRegSnrs.SNRS_C_REF_Y_STD      = prm._C_REF_Y_STD;
  oRegSnrs.SNRS_C_REF_Y_EDGE_STD = (scale == 1) ? prm._C_REF_Y_EDGE_STD : 1980;

  // Multi-level NR
  oRegSnrs.SNRS_Y_L1_RNG_RAT_TH = prm._Y_L1_RNG_RAT_TH;
  oRegSnrs.SNRS_Y_L0_HF_W       = prm._Y_L0_HF_W;
  oRegSnrs.SNRS_Y_L1_HF_W       = prm._Y_L1_HF_W;

  // Coring
  oRegSnrs.SNRS_Y_HF_CORE_TH = 0;
  oRegSnrs.SNRS_Y_HF_CORE_SL = 2;
  oRegSnrs.SNRS_Y_HF_CLIP    = 255;

  // Blending
  oRegSnrs.SNRS_Y_HF_BAL_STR = 32;
  oRegSnrs.SNRS_Y_HF_ACT_Y0  = prm._Y_BLD;
  oRegSnrs.SNRS_Y_HF_ACT_Y1  = prm._Y_BLD;
  oRegSnrs.SNRS_Y_HF_ACT_Y2  = prm._Y_BLD;
  oRegSnrs.SNRS_Y_HF_ACT_Y3  = prm._Y_BLD;
  oRegSnrs.SNRS_Y_HF_ACT_Y4  = prm._Y_BLD;
  oRegSnrs.SNRS_Y_HF_ACT_SP0 = 0;
  oRegSnrs.SNRS_Y_HF_ACT_SP1 = 0;
  oRegSnrs.SNRS_Y_HF_ACT_SP2 = 0;
  oRegSnrs.SNRS_Y_HF_ACT_SP3 = 0;
  oRegSnrs.SNRS_Y_HF_ACT_SP4 = 0;
  oRegSnrs.SNRS_C_BLD        = prm._C_BLD;
}

void fwMsyuvMscnr(const RegisterMsyuvMscnr &iRegMsyuvMscnr,
                  RegisterCnr              &oRegCnr,
                  int                       scale) {
  if (scale == 0) {
    return;
  }

  ParamMsyuvMscnr::Param prm;
  REGTBL_MSYUV_MSCNR_F1(REGTBL_TO_ASSIGN,
    prm._, iRegMsyuvMscnr.MSYUV_F1_CNR_, , )
  if (scale == 2) {
    REGTBL_MSYUV_MSCNR_F2(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMscnr.MSYUV_F2_CNR_, , )
  } else if (scale == 3) {
    REGTBL_MSYUV_MSCNR_F3(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMscnr.MSYUV_F3_CNR_, , )
  } else if (scale == 4) {
    REGTBL_MSYUV_MSCNR_F4(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMscnr.MSYUV_F4_CNR_, , )
  } else if (scale == 5) {
    REGTBL_MSYUV_MSCNR_F5(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMscnr.MSYUV_F5_CNR_, , )
  }

  // Control
  oRegCnr.CNR_CNR_ENC        = prm._ENC;
  oRegCnr.CNR_SPK_EN         = 0;

  // Luma gain curve
  oRegCnr.CNR_CNR_Y_CPX1       = prm._Y_CPX1;
  oRegCnr.CNR_CNR_Y_CPX2       = prm._Y_CPX2;
  oRegCnr.CNR_CNR_Y_CPX3       = prm._Y_CPX3;
  oRegCnr.CNR_CNR_Y_SCALE_CPY0 = prm._Y_SCALE_CPY0;
  oRegCnr.CNR_CNR_Y_SCALE_CPY1 = prm._Y_SCALE_CPY1;
  oRegCnr.CNR_CNR_Y_SCALE_CPY2 = prm._Y_SCALE_CPY2;
  oRegCnr.CNR_CNR_Y_SCALE_CPY3 = prm._Y_SCALE_CPY3;
  oRegCnr.CNR_CNR_Y_SCALE_SP0  = calcSlope(0, prm._Y_SCALE_CPY0,
                                           prm._Y_CPX1, prm._Y_SCALE_CPY1,
                                           128, -15, 15);
  oRegCnr.CNR_CNR_Y_SCALE_SP1  = calcSlope(prm._Y_CPX1, prm._Y_SCALE_CPY1,
                                           prm._Y_CPX2, prm._Y_SCALE_CPY2,
                                           128, -15, 15);
  oRegCnr.CNR_CNR_Y_SCALE_SP2  = calcSlope(prm._Y_CPX2, prm._Y_SCALE_CPY2,
                                           prm._Y_CPX3, prm._Y_SCALE_CPY3,
                                           128, -15, 15);
  oRegCnr.CNR_CNR_Y_SCALE_SP3  = prm._Y_SCALE_SP3;

  // SLK gain curve
  oRegCnr.CNR_CNR_SLK_GAIN0 =
    16 + ((oRegCnr.CNR_CNR_SLK_GAIN0 - 16) * prm._SLK_STR + 8) / 16;
  oRegCnr.CNR_CNR_SLK_GAIN1 =
    16 + ((oRegCnr.CNR_CNR_SLK_GAIN1 - 16) * prm._SLK_STR + 8) / 16;
  oRegCnr.CNR_CNR_SLK_GAIN2 =
    16 + ((oRegCnr.CNR_CNR_SLK_GAIN2 - 16) * prm._SLK_STR + 8) / 16;
  oRegCnr.CNR_CNR_SLK_GAIN3 =
    16 + ((oRegCnr.CNR_CNR_SLK_GAIN3 - 16) * prm._SLK_STR + 8) / 16;
  oRegCnr.CNR_CNR_SLK_GAIN0 = clip(oRegCnr.CNR_CNR_SLK_GAIN0, 16, 63);
  oRegCnr.CNR_CNR_SLK_GAIN1 = clip(oRegCnr.CNR_CNR_SLK_GAIN1, 16, 63);
  oRegCnr.CNR_CNR_SLK_GAIN2 = clip(oRegCnr.CNR_CNR_SLK_GAIN2, 16, 63);
  oRegCnr.CNR_CNR_SLK_GAIN3 = clip(oRegCnr.CNR_CNR_SLK_GAIN3, 16, 63);
  oRegCnr.CNR_CNR_SLK_SP0   = calcSlope(0,
                                        oRegCnr.CNR_CNR_SLK_GAIN0,
                                        oRegCnr.CNR_CNR_SLK_X1,
                                        oRegCnr.CNR_CNR_SLK_GAIN1,
                                        128, -31, 31);
  oRegCnr.CNR_CNR_SLK_SP1   = calcSlope(oRegCnr.CNR_CNR_SLK_X1,
                                        oRegCnr.CNR_CNR_SLK_GAIN1,
                                        oRegCnr.CNR_CNR_SLK_X2,
                                        oRegCnr.CNR_CNR_SLK_GAIN2,
                                        128, -31, 31);
  oRegCnr.CNR_CNR_SLK_SP2   = calcSlope(oRegCnr.CNR_CNR_SLK_X2,
                                        oRegCnr.CNR_CNR_SLK_GAIN2,
                                        oRegCnr.CNR_CNR_SLK_X3,
                                        oRegCnr.CNR_CNR_SLK_GAIN3,
                                        128, -31, 31);
  oRegCnr.CNR_CNR_SLK_SP3   =
    (oRegCnr.CNR_CNR_SLK_SP3 * prm._SLK_STR + 8) / 16;
  oRegCnr.CNR_CNR_SLK_SP3   = clip(oRegCnr.CNR_CNR_SLK_SP3, -31, 31);

  // STD
  oRegCnr.CNR_CNR_CB_STD           = prm._C_STD;
  oRegCnr.CNR_CNR_CR_STD           = prm._C_STD;
  oRegCnr.CNR_CNR_C_REF_Y_STD      = prm._C_REF_Y_STD;
  oRegCnr.CNR_CNR_C_REF_Y_EDGE_STD = (scale == 1) ? prm._C_REF_Y_EDGE_STD
                                                  : 1980;

  // LDT gain curves
  if (scale == 1) {
    oRegCnr.CNR_CNR_C_LDT_GAIN_COV_X1 = prm._C_LDT_GAIN_COV_X1;
    oRegCnr.CNR_CNR_C_LDT_GAIN_COV_X2 = prm._C_LDT_GAIN_COV_X2;
    oRegCnr.CNR_CNR_C_LDT_GAIN_COV_Y1 = prm._C_LDT_GAIN_COV_Y1;
    oRegCnr.CNR_CNR_C_LDT_GAIN_COV_Y2 = prm._C_LDT_GAIN_COV_Y2;
    oRegCnr.CNR_CNR_C_LDT_GAIN_COV_SP = calcSlope(prm._C_LDT_GAIN_COV_X1,
                                                  prm._C_LDT_GAIN_COV_Y1,
                                                  prm._C_LDT_GAIN_COV_X2,
                                                  prm._C_LDT_GAIN_COV_Y2,
                                                  16, -128, 127);
    oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_X1 = prm._C_LDT_GAIN_VAR_X1;
    oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_X2 = prm._C_LDT_GAIN_VAR_X2;
    oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_Y1 = prm._C_LDT_GAIN_VAR_Y1;
    oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_Y2 = prm._C_LDT_GAIN_VAR_Y2;
    oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_SP = calcSlope(prm._C_LDT_GAIN_VAR_X1,
                                                  prm._C_LDT_GAIN_VAR_Y1,
                                                  prm._C_LDT_GAIN_VAR_X2,
                                                  prm._C_LDT_GAIN_VAR_Y2,
                                                  16, -128, 127);
  } else {
    oRegCnr.CNR_CNR_C_LDT_GAIN_COV_X1 = 0;
    oRegCnr.CNR_CNR_C_LDT_GAIN_COV_X2 = 0;
    oRegCnr.CNR_CNR_C_LDT_GAIN_COV_Y1 = 16;
    oRegCnr.CNR_CNR_C_LDT_GAIN_COV_Y2 = 16;
    oRegCnr.CNR_CNR_C_LDT_GAIN_COV_SP = 0;
    oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_X1 = 0;
    oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_X2 = 0;
    oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_Y1 = 16;
    oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_Y2 = 16;
    oRegCnr.CNR_CNR_C_LDT_GAIN_VAR_SP = 0;
  }

  // Smooth-edge
  if (scale == 1) {
    oRegCnr.CNR_CNR_C_SM_EDGE     = prm._C_SM_EDGE;
    oRegCnr.CNR_CNR_C_SM_EDGE_STR = prm._C_SM_EDGE_STR;
  } else {
    oRegCnr.CNR_CNR_C_SM_EDGE     = 0;
    oRegCnr.CNR_CNR_C_SM_EDGE_STR = 0;
  }

  // Blending
  oRegCnr.CNR_CNR_C_BLD = prm._C_BLD;

  // Dithering
  oRegCnr.CNR_CNR_C_DITH_V = prm._C_DITH;
  oRegCnr.CNR_CNR_C_DITH_U = prm._C_DITH;
}

void fwMsyuvMsabf(const RegisterMsyuvMsabf &iRegMsyuvMsabf,
                  RegisterAbf              &oRegAbf,
                  int                       scale) {
  if (scale == 0) {
    return;
  }
  if (scale >= 4) {
    oRegAbf.CNR_ABF_EN = 0;
    return;
  }

  ParamMsyuvMsabf::Param prm;
  REGTBL_MSYUV_MSABF_F1(REGTBL_TO_ASSIGN,
    prm._, iRegMsyuvMsabf.MSYUV_F1_ABF_, , )
  if (scale == 2) {
    REGTBL_MSYUV_MSABF_F2(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMsabf.MSYUV_F2_ABF_, , )
  } else if (scale == 3) {
    REGTBL_MSYUV_MSABF_F3(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMsabf.MSYUV_F3_ABF_, , )
  }

  oRegAbf.CNR_ABF_EN          = prm._EN;
  oRegAbf.CNR_ABF_NSR_IDX     = prm._NSR_IDX;
  oRegAbf.CNR_ABF_BIL_IDX     = prm._BIL_IDX;
  oRegAbf.CNR_ABF_NSR_R1_GAIN = prm._NSR_R1_GAIN;
  oRegAbf.CNR_ABF_NSR_R2_GAIN = prm._NSR_R2_GAIN;
  oRegAbf.CNR_ABF_BF_U_OFST   = prm._BF_U_OFST;

  int MSYUV_F1_ABF_DET_EN = (iRegMsyuvMsabf.MSYUV_F3_ABF_RSV2 >> 24) & 1;
  if (scale > 0 && MSYUV_F1_ABF_DET_EN == 1) {
    int MSYUV_F1_ABF_Y0  = (iRegMsyuvMsabf.MSYUV_F1_ABF_RSV1 >>  0) & 0xFF;
    int MSYUV_F1_ABF_Y1  = (iRegMsyuvMsabf.MSYUV_F1_ABF_RSV1 >>  8) & 0xFF;
    int MSYUV_F1_ABF_Y2  = (iRegMsyuvMsabf.MSYUV_F1_ABF_RSV1 >> 16) & 0xFF;
    int MSYUV_F1_ABF_Y3  = (iRegMsyuvMsabf.MSYUV_F2_ABF_RSV2 >> 16) & 0xFF;
    int MSYUV_F1_ABF_CX0 = (iRegMsyuvMsabf.MSYUV_F1_ABF_RSV2 >>  0) & 0xFF;
    int MSYUV_F1_ABF_CX1 = (iRegMsyuvMsabf.MSYUV_F1_ABF_RSV2 >>  8) & 0xFF;
    int MSYUV_F1_ABF_CX2 = (iRegMsyuvMsabf.MSYUV_F1_ABF_RSV2 >> 16) & 0xFF;
    int MSYUV_F1_ABF_CX3 = (iRegMsyuvMsabf.MSYUV_F2_ABF_RSV2 >>  8) & 0xFF;
    int MSYUV_F1_ABF_CY0 = (iRegMsyuvMsabf.MSYUV_F2_ABF_RSV1 >>  0) & 0xFF;
    int MSYUV_F1_ABF_CY1 = (iRegMsyuvMsabf.MSYUV_F2_ABF_RSV1 >>  8) & 0xFF;
    int MSYUV_F1_ABF_CY2 = (iRegMsyuvMsabf.MSYUV_F2_ABF_RSV1 >> 16) & 0xFF;
    int MSYUV_F1_ABF_CY3 = (iRegMsyuvMsabf.MSYUV_F2_ABF_RSV2 >>  0) & 0xFF;
    int MSYUV_F1_ABF_R1  = (iRegMsyuvMsabf.MSYUV_F3_ABF_RSV1 >>  0) & 0x1FF;
    int MSYUV_F1_ABF_R2  = (iRegMsyuvMsabf.MSYUV_F3_ABF_RSV1 >> 16) & 0x1FF;
    int MSYUV_F1_ABF_STHRE_R =
      (iRegMsyuvMsabf.MSYUV_F3_ABF_RSV2 >> 0) & 0xFF;
    int MSYUV_F1_ABF_STHRE_G =
      (iRegMsyuvMsabf.MSYUV_F3_ABF_RSV2 >> 8) & 0xFF;
    int MSYUV_F1_ABF_STHRE_B =
      (iRegMsyuvMsabf.MSYUV_F3_ABF_RSV2 >> 16) & 0xFF;

    oRegAbf.CNR_ABF_Y0      = MSYUV_F1_ABF_Y0;
    oRegAbf.CNR_ABF_Y1      = MSYUV_F1_ABF_Y1;
    oRegAbf.CNR_ABF_Y2      = MSYUV_F1_ABF_Y2;
    oRegAbf.CNR_ABF_Y3      = MSYUV_F1_ABF_Y3;
    oRegAbf.CNR_ABF_CX0     = MSYUV_F1_ABF_CX0;
    oRegAbf.CNR_ABF_CX1     = MSYUV_F1_ABF_CX1;
    oRegAbf.CNR_ABF_CX2     = MSYUV_F1_ABF_CX2;
    oRegAbf.CNR_ABF_CX3     = MSYUV_F1_ABF_CX3;
    oRegAbf.CNR_ABF_CY0     = MSYUV_F1_ABF_CY0;
    oRegAbf.CNR_ABF_CY1     = MSYUV_F1_ABF_CY1;
    oRegAbf.CNR_ABF_CY2     = MSYUV_F1_ABF_CY2;
    oRegAbf.CNR_ABF_CY3     = MSYUV_F1_ABF_CY3;
    oRegAbf.CNR_ABF_R1      = unsigned2Signed(MSYUV_F1_ABF_R1, 9);
    oRegAbf.CNR_ABF_R2      = unsigned2Signed(MSYUV_F1_ABF_R2, 9);
    oRegAbf.CNR_ABF_STHRE_R = MSYUV_F1_ABF_STHRE_R;
    oRegAbf.CNR_ABF_STHRE_G = MSYUV_F1_ABF_STHRE_G;
    oRegAbf.CNR_ABF_STHRE_B = MSYUV_F1_ABF_STHRE_B;
    oRegAbf.CNR_ABF_Y_SP0   = calcSlope(MSYUV_F1_ABF_Y0, 0,
                                        MSYUV_F1_ABF_Y1, 16, 32, -512, 511);
    oRegAbf.CNR_ABF_Y_SP1   = calcSlope(MSYUV_F1_ABF_Y2, 16,
                                        MSYUV_F1_ABF_Y3, 0, 32, -512, 511);
    oRegAbf.CNR_ABF_CX_SP0  = calcSlope(MSYUV_F1_ABF_CX0, 0,
                                        MSYUV_F1_ABF_CX1, 16, 32, -512, 511);
    oRegAbf.CNR_ABF_CX_SP1  = calcSlope(MSYUV_F1_ABF_CX2, 16,
                                        MSYUV_F1_ABF_CX3, 0, 32, -512, 511);
    oRegAbf.CNR_ABF_CY_SP0  = calcSlope(MSYUV_F1_ABF_CY0, 0,
                                        MSYUV_F1_ABF_CY1, 16, 32, -512, 511);
    oRegAbf.CNR_ABF_CY_SP1  = calcSlope(MSYUV_F1_ABF_CY2, 16,
                                        MSYUV_F1_ABF_CY3, 0, 32, -512, 511);
  }
}

void fwMsyuvMscnt(const RegisterMsyuvMscnt &iRegMsyuvMscnt,
                  RegisterCnt              &oRegCnt,
                  int                       scale) {
  if (scale == 0) {
    return;
  }
  if (scale >= 2) {
    oRegCnt.SNR_CNT_EN = 0;
    return;
  }

  ParamMsyuvMscnt::Param prm;
  REGTBL_MSYUV_MSCNT_F1(REGTBL_TO_ASSIGN,
    prm._, iRegMsyuvMscnt.MSYUV_F1_CNT_, , )

  // Control
  oRegCnt.SNR_CNT_EN           = prm._EN;
  oRegCnt.SNR_CNT_SLK_LINK     = 0;
  oRegCnt.SNR_CNT_SLK_MODE     = 0;

  // Luma gain
  oRegCnt.SNR_CNT_Y_CPX1 = prm._Y_CPX1;
  oRegCnt.SNR_CNT_Y_CPX2 = prm._Y_CPX2;
  oRegCnt.SNR_CNT_Y_CPX3 = prm._Y_CPX3;
  oRegCnt.SNR_CNT_Y_CPY0 = prm._Y_CPY0;
  oRegCnt.SNR_CNT_Y_CPY1 = prm._Y_CPY1;
  oRegCnt.SNR_CNT_Y_CPY2 = prm._Y_CPY2;
  oRegCnt.SNR_CNT_Y_SP0  = calcSlope(0, prm._Y_CPY0,
                                     prm._Y_CPX1, prm._Y_CPY1,
                                     32, 0, 127);
  oRegCnt.SNR_CNT_Y_SP1  = calcSlope(prm._Y_CPX1, prm._Y_CPY1,
                                     prm._Y_CPX2, prm._Y_CPY2,
                                     32, 0, 127);
  oRegCnt.SNR_CNT_Y_SP2  = prm._Y_SP2;

  // Saturation gain
  oRegCnt.SNR_CNT_CEN_U       = prm._CEN_U;
  oRegCnt.SNR_CNT_CEN_V       = prm._CEN_V;
  oRegCnt.SNR_CNT_UV_X1       = prm._UV_X1;
  oRegCnt.SNR_CNT_UV_X2       = prm._UV_X2;
  oRegCnt.SNR_CNT_UV_X3       = prm._UV_X3;
  oRegCnt.SNR_CNT_UV_GAIN1    = prm._UV_GAIN1;
  oRegCnt.SNR_CNT_UV_GAIN2    = prm._UV_GAIN2;
  oRegCnt.SNR_CNT_UV_GAIN_SP1 = calcSlope(prm._UV_X1, prm._UV_GAIN1,
                                          prm._UV_X2, prm._UV_GAIN2,
                                          32, 0, 1023);
  oRegCnt.SNR_CNT_UV_GAIN_SP2 = prm._UV_GAIN_SP2;

  // Hue gain
  oRegCnt.SNR_CNT_HUE_X1    = prm._HUE_X1;
  oRegCnt.SNR_CNT_HUE_X2    = prm._HUE_X2;
  oRegCnt.SNR_CNT_HUE_X3    = prm._HUE_X3;
  oRegCnt.SNR_CNT_HUE_X4    = prm._HUE_X4;
  oRegCnt.SNR_CNT_HUE_GAIN1 = prm._HUE_GAIN1;
  oRegCnt.SNR_CNT_HUE_GAIN2 = prm._HUE_GAIN2;
  oRegCnt.SNR_CNT_HUE_SP1   = calcSlope(prm._HUE_X1, prm._HUE_GAIN1,
                                        prm._HUE_X2, prm._HUE_GAIN2,
                                        32, -128, 127);
  oRegCnt.SNR_CNT_HUE_SP2   = calcSlope(prm._HUE_X3, prm._HUE_GAIN2,
                                        prm._HUE_X4, prm._HUE_GAIN1,
                                        32, -128, 127);

  // SLK gain
  oRegCnt.SNR_CNT_SLK_X1    = 64;
  oRegCnt.SNR_CNT_SLK_X2    = 128;
  oRegCnt.SNR_CNT_SLK_X3    = 192;
  oRegCnt.SNR_CNT_SLK_GAIN0 = 16;
  oRegCnt.SNR_CNT_SLK_GAIN1 = 16;
  oRegCnt.SNR_CNT_SLK_GAIN2 = 16;
  oRegCnt.SNR_CNT_SLK_GAIN3 = 16;
  oRegCnt.SNR_CNT_SLK_SP0   = 0;
  oRegCnt.SNR_CNT_SLK_SP1   = 0;
  oRegCnt.SNR_CNT_SLK_SP2   = 0;
  oRegCnt.SNR_CNT_SLK_SP3   = 0;
}

void fwMsyuvMsee(const RegisterMsyuvMsee &iRegMsyuvMsee,
                 RegisterEe              &oRegEe,
                 int                      scale) {
  if (scale == 0) {
    return;
  }

  ParamMsyuvMsee::Param prm;
  REGTBL_MSYUV_MSEE_F1(REGTBL_TO_ASSIGN,
    prm._, iRegMsyuvMsee.MSYUV_F1_EE_, , )
  if (scale == 2) {
    REGTBL_MSYUV_MSEE_F2(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMsee.MSYUV_F2_EE_, , )
  } else if (scale == 3) {
    REGTBL_MSYUV_MSEE_F3(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMsee.MSYUV_F3_EE_, , )
  } else if (scale == 4) {
    REGTBL_MSYUV_MSEE_F4(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMsee.MSYUV_F4_EE_, , )
  } else if (scale == 5) {
    REGTBL_MSYUV_MSEE_F5(REGTBL_TO_ASSIGN,
      prm._, iRegMsyuvMsee.MSYUV_F5_EE_, , )
  }

  oRegEe.EE_H1_DI_BLND_OFST = prm._DI_BLND_OFST;
  oRegEe.EE_H2_DI_BLND_OFST = prm._DI_BLND_OFST;
  oRegEe.EE_H3_DI_BLND_OFST = prm._DI_BLND_OFST;
  oRegEe.EE_H1_DI_BLND_SL   = prm._DI_BLND_SL;
  oRegEe.EE_H2_DI_BLND_SL   = prm._DI_BLND_SL;
  oRegEe.EE_H3_DI_BLND_SL   = prm._DI_BLND_SL;
  oRegEe.EE_HX_ISO_BLND_RAT = prm._ISO_BLND_RAT;

  oRegEe.EE_FLT_CORE_TH    = prm._FLT_CORE_TH;
  oRegEe.EE_H1_FLT_CORE_TH = 0;
  oRegEe.EE_H2_FLT_CORE_TH = 0;
  oRegEe.EE_H3_FLT_CORE_TH = 0;

  oRegEe.EE_H1_GN = prm._H1_GN;
  oRegEe.EE_H2_GN = prm._H2_GN;
  oRegEe.EE_H3_GN = prm._H3_GN;

  oRegEe.EE_LUMA_MOD_EN = prm._LUMA_MOD_EN;
  oRegEe.EE_LUMA_MOD_Y0 = prm._LUMA_MOD_Y0;
  oRegEe.EE_LUMA_MOD_Y1 = prm._LUMA_MOD_Y1;
  oRegEe.EE_LUMA_MOD_Y2 = prm._LUMA_MOD_Y2;
  oRegEe.EE_LUMA_MOD_Y3 = prm._LUMA_MOD_Y3;
  oRegEe.EE_LUMA_MOD_Y4 = prm._LUMA_MOD_Y4;
  oRegEe.EE_LUMA_MOD_Y5 = prm._LUMA_MOD_Y5;
  oRegEe.EE_LUMA_MOD_Y6 = prm._LUMA_MOD_Y6;

  oRegEe.EE_GLUT_X1     = prm._GLUT_X1;
  oRegEe.EE_GLUT_X2     = prm._GLUT_X2;
  oRegEe.EE_GLUT_X3     = prm._GLUT_X3;
  oRegEe.EE_GLUT_X4     = prm._GLUT_X4;
  oRegEe.EE_GLUT_Y1     = prm._GLUT_Y1;
  oRegEe.EE_GLUT_Y2     = prm._GLUT_Y2;
  oRegEe.EE_GLUT_Y3     = prm._GLUT_Y3;
  oRegEe.EE_GLUT_Y4     = prm._GLUT_Y4;
  oRegEe.EE_GLUT_S1     = calcSlope(0, 0,
                                    prm._GLUT_X1, prm._GLUT_Y1,
                                    16, -128, 127);
  oRegEe.EE_GLUT_S2     = calcSlope(prm._GLUT_X1, prm._GLUT_Y1,
                                    prm._GLUT_X2, prm._GLUT_Y2,
                                    16, -128, 127);
  oRegEe.EE_GLUT_S3     = calcSlope(prm._GLUT_X2, prm._GLUT_Y2,
                                    prm._GLUT_X3, prm._GLUT_Y3,
                                    16, -128, 127);
  oRegEe.EE_GLUT_S4     = calcSlope(prm._GLUT_X3, prm._GLUT_Y3,
                                    prm._GLUT_X4, prm._GLUT_Y4,
                                    16, -128, 127);
  oRegEe.EE_GLUT_S5     = calcSlope(prm._GLUT_X4, prm._GLUT_Y4,
                                    255, prm._GLUT_Y5,
                                    16, -128, 127);
  oRegEe.EE_GLUT_TH_MIN = 0;
  oRegEe.EE_GLUT_TH_UND = 255;
  oRegEe.EE_GLUT_TH_OVR = 255;

  oRegEe.EE_DOT_TH         = prm._DOT_TH;
  oRegEe.EE_DOT_REDUC_AMNT = prm._DOT_REDUC_AMNT;
  oRegEe.EE_OVRSH_CLIP_STR = prm._OVRSH_CLIP_STR;
  oRegEe.EE_RESP_SMO_STR   = prm._RESP_SMO_STR;

  oRegEe.EE_RESP_CLIP_LUMA_UPB    = prm._RESP_CLIP_LUMA_UPB;
  oRegEe.EE_RESP_CLIP_LUMA_LWB    = prm._RESP_CLIP_LUMA_LWB;
  oRegEe.EE_RESP_CLIP_LUMA_SPC_TH = prm._RESP_CLIP_LUMA_SPC_TH;
  oRegEe.EE_RESP_CLIP             = prm._RESP_CLIP;

  oRegEe.EE_MASTER_GN_POS = prm._MASTER_GN_POS;
  oRegEe.EE_MASTER_GN_NEG = prm._MASTER_GN_NEG;

  oRegEe.EE_ST_LB        = prm._ST_LB;
  oRegEe.EE_ST_UB        = prm._ST_UB;
  oRegEe.EE_ST_OFST_RESP = prm._ST_OFST_RESP;
  oRegEe.EE_ST_SL_RESP   = prm._ST_SL_RESP;

  oRegEe.EE_LUMA_CNTST_LV = 0;
  oRegEe.EE_CHR_CNTST_LV  = 0;
  oRegEe.EE_CE_SLMOD_EN   = 0;

  oRegEe.EE_CBOOST_EN = 0;
  oRegEe.EE_PBC_EN    = 0;
}

void fwMsyuvCore(const RegisterMsyuvTop    &iRegMsyuvTop,
                 const RegisterMsyuvMssnr  &iRegMsyuvMssnr,
                 const RegisterMsyuvMssnrs &iRegMsyuvMssnrs,
                 const RegisterMsyuvMscnr  &iRegMsyuvMscnr,
                 const RegisterMsyuvMsabf  &iRegMsyuvMsabf,
                 const RegisterMsyuvMscnt  &iRegMsyuvMscnt,
                 const RegisterMsyuvMsee   &iRegMsyuvMsee,
                 const RegisterSwTnr       &iRegSwTnr,
                 RegisterSnr               &oRegSnr,
                 RegisterSnrs              &oRegSnrs,
                 RegisterCnr               &oRegCnr,
                 RegisterAbf               &oRegAbf,
                 RegisterCnt               &oRegCnt,
                 RegisterEe                &oRegEe,
                 int                        scale) {
  RegisterMsyuvTop tmpRegMsyuvTop = iRegMsyuvTop;
  if (tmpRegMsyuvTop.MSYUV_MODE == MSYUV_MFNR) {
    tmpRegMsyuvTop.MSYUV_DS_MODE = MSYUV_DS2;
  } else if (tmpRegMsyuvTop.MSYUV_MODE == MSYUV_LPNR) {
    tmpRegMsyuvTop.MSYUV_DS_MODE = MSYUV_DS4;
  }

  fwMsyuvMssnr(tmpRegMsyuvTop, iRegMsyuvMssnr, iRegSwTnr, oRegSnr, scale);
  fwMsyuvMssnrs(iRegMsyuvMssnrs, oRegSnrs, scale);
  fwMsyuvMscnr(iRegMsyuvMscnr, oRegCnr, scale);
  fwMsyuvMsabf(iRegMsyuvMsabf, oRegAbf, scale);
  fwMsyuvMscnt(iRegMsyuvMscnt, oRegCnt, scale);
  fwMsyuvMsee(iRegMsyuvMsee, oRegEe, scale);
}
