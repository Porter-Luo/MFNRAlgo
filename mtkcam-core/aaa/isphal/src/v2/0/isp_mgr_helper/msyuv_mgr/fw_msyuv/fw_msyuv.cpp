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
    oRegSnr.SNR_TNR_MODE           = 1;
    oRegSnr.SNR_TNR_GAIN_MIN_RATIO = 255;
    oRegSnr.SNR_TNR_GAIN0          = tnrGain[1];
    oRegSnr.SNR_TNR_GAIN1          = tnrGain[1];
    oRegSnr.SNR_TNR_GAIN2          = tnrGain[2];
    oRegSnr.SNR_TNR_GAIN3          = tnrGain[3];
    oRegSnr.SNR_TNR_GAIN4          = tnrGain[4];
    oRegSnr.SNR_TNR_GAIN5          = tnrGain[5];
    oRegSnr.SNR_TNR_GAIN6          = tnrGain[6];
    oRegSnr.SNR_TNR_GAIN7          = tnrGain[7];
    oRegSnr.SNR_TNR_GAIN8          = 16;
    oRegSnr.SNR_TNR_BLD_MIN_RATIO  = 255;
    oRegSnr.SNR_TNR_BLD0           = tnrBld[1];
    oRegSnr.SNR_TNR_BLD1           = tnrBld[1];
    oRegSnr.SNR_TNR_BLD2           = tnrBld[2];
    oRegSnr.SNR_TNR_BLD3           = tnrBld[3];
    oRegSnr.SNR_TNR_BLD4           = tnrBld[4];
    oRegSnr.SNR_TNR_BLD5           = tnrBld[5];
    oRegSnr.SNR_TNR_BLD6           = tnrBld[6];
    oRegSnr.SNR_TNR_BLD7           = tnrBld[7];
    oRegSnr.SNR_TNR_BLD8           = 16;
    oRegSnr.SNR_TNR_CEN_GAIN       = prm._TNR_CEN_GAIN;
    oRegSnr.SNR_TNR_C_GAIN         = prm._TNR_C_GAIN;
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
    float convergeWeighting =
      (prm._RSV1 > 1) ? static_cast<float>(prm._RSV1) : 254.f;
    float convergeVar = 255.f - convergeWeighting;
    float alphaApplied = (255.f - convergeVar) / (255.f + convergeVar);
    alpha = min(alpha, alphaApplied);
    float varBase = 256 * (1 - alpha) / (1 + alpha);
    int tnrGain[9] = {};
    int tnrBld[9] = {};
    for (int i = 0; i < 9; ++i) {
      float stdRatio = sqrtf(static_cast<float>(1 << i) / varBase);
      float occlGain =  // Occlusion gain
        (i <= 7 && prm._RSV2 > 0) ? static_cast<float>(prm._RSV2) / 64 : 1.0f;
      float gain =
        powf(stdRatio, static_cast<float>(prm._TNR_GAIN) / 64 * occlGain);
      float bld =
        powf(stdRatio, static_cast<float>(prm._TNR_BLD) / 64 * occlGain);
      tnrGain[i] = clip(static_cast<int>(gain * 16 + 0.5f), 16, 255);
      tnrBld[i] = clip(static_cast<int>(bld * 16 + 0.5f), 16, 255);
    }
    oRegSnr.SNR_TNR_MODE           = 0;
    oRegSnr.SNR_TNR_GAIN_MIN_RATIO = 255;
    oRegSnr.SNR_TNR_GAIN0          = tnrGain[0];
    oRegSnr.SNR_TNR_GAIN1          = tnrGain[1];
    oRegSnr.SNR_TNR_GAIN2          = tnrGain[2];
    oRegSnr.SNR_TNR_GAIN3          = tnrGain[3];
    oRegSnr.SNR_TNR_GAIN4          = tnrGain[4];
    oRegSnr.SNR_TNR_GAIN5          = tnrGain[5];
    oRegSnr.SNR_TNR_GAIN6          = tnrGain[6];
    oRegSnr.SNR_TNR_GAIN7          = tnrGain[7];
    oRegSnr.SNR_TNR_GAIN8          = tnrGain[8];
    oRegSnr.SNR_TNR_BLD_MIN_RATIO  = 255;
    oRegSnr.SNR_TNR_BLD0           = tnrBld[0];
    oRegSnr.SNR_TNR_BLD1           = tnrBld[1];
    oRegSnr.SNR_TNR_BLD2           = tnrBld[2];
    oRegSnr.SNR_TNR_BLD3           = tnrBld[3];
    oRegSnr.SNR_TNR_BLD4           = tnrBld[4];
    oRegSnr.SNR_TNR_BLD5           = tnrBld[5];
    oRegSnr.SNR_TNR_BLD6           = tnrBld[6];
    oRegSnr.SNR_TNR_BLD7           = tnrBld[7];
    oRegSnr.SNR_TNR_BLD8           = tnrBld[8];
    oRegSnr.SNR_TNR_CEN_GAIN       = prm._TNR_CEN_GAIN;
    oRegSnr.SNR_TNR_C_GAIN         = prm._TNR_C_GAIN;
  } else {
    oRegSnr.SNR_TNR_MODE           = 1;
    oRegSnr.SNR_TNR_GAIN_MIN_RATIO = 255;
    oRegSnr.SNR_TNR_GAIN0          = 16;
    oRegSnr.SNR_TNR_GAIN1          = 16;
    oRegSnr.SNR_TNR_GAIN2          = 16;
    oRegSnr.SNR_TNR_GAIN3          = 16;
    oRegSnr.SNR_TNR_GAIN4          = 16;
    oRegSnr.SNR_TNR_GAIN5          = 16;
    oRegSnr.SNR_TNR_GAIN6          = 16;
    oRegSnr.SNR_TNR_GAIN7          = 16;
    oRegSnr.SNR_TNR_GAIN8          = 16;
    oRegSnr.SNR_TNR_BLD_MIN_RATIO  = 255;
    oRegSnr.SNR_TNR_BLD0           = 16;
    oRegSnr.SNR_TNR_BLD1           = 16;
    oRegSnr.SNR_TNR_BLD2           = 16;
    oRegSnr.SNR_TNR_BLD3           = 16;
    oRegSnr.SNR_TNR_BLD4           = 16;
    oRegSnr.SNR_TNR_BLD5           = 16;
    oRegSnr.SNR_TNR_BLD6           = 16;
    oRegSnr.SNR_TNR_BLD7           = 16;
    oRegSnr.SNR_TNR_BLD8           = 16;
    oRegSnr.SNR_TNR_CEN_GAIN       = 16;
    oRegSnr.SNR_TNR_C_GAIN         = 16;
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
  oRegSnr.SNR_STD_ADAPTIVE_L0  = prm._STD_ADAPTIVE_L0;
  oRegSnr.SNR_STD_ADAPTIVE_L1  = prm._STD_ADAPTIVE_L1;
  oRegSnr.SNR_STD_ADAPTIVE_L2  = prm._STD_ADAPTIVE_L2;
  oRegSnr.SNR_STD_ADAPTIVE_L3  = prm._STD_ADAPTIVE_L3;
  oRegSnr.SNR_STD_TO_ACT_RATIO = 51;
  oRegSnr.SNR_ACT_TO_STD_RATIO = 80;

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
  oRegSnr.SNR_C_BLD        = prm._C_BLD;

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
  oRegSnrs.SNRS_STD_ADAPTIVE_L0  = prm._STD_ADAPTIVE_L0;
  oRegSnrs.SNRS_STD_ADAPTIVE_L1  = prm._STD_ADAPTIVE_L1;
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
  oRegCnr.CNR_CNR_SCALE_MODE = 0;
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
}

void fwMsyuvMsccr(const RegisterMsyuvMsccr &iRegMsyuvMsccr,
                  RegisterCcr              &oRegCcr,
                  int                       scale) {
  if (scale == 0) {
    return;
  }
  if (scale >= 2) {
    oRegCcr.CNR_CCR_EN = 0;
    return;
  }

  ParamMsyuvMsccr::Param prm;
  REGTBL_MSYUV_MSCCR_F1(REGTBL_TO_ASSIGN,
    prm._, iRegMsyuvMsccr.MSYUV_F1_CCR_, , )

  // Control
  oRegCcr.CNR_CCR_EN           = prm._EN;
  oRegCcr.CNR_CCR_UV_GAIN_MODE = 0;
  oRegCcr.CNR_CCR_SLK_LINK     = 0;
  oRegCcr.CNR_CCR_SLK_MODE     = 0;
  oRegCcr.CNR_CCR_MODE         = 0;
  oRegCcr.CNR_CCR_OR_MODE      = 0;

  // Luma gain
  oRegCcr.CNR_CCR_Y_CPX1 = prm._Y_CPX1;
  oRegCcr.CNR_CCR_Y_CPX2 = prm._Y_CPX2;
  oRegCcr.CNR_CCR_Y_CPX3 = prm._Y_CPX3;
  oRegCcr.CNR_CCR_Y_CPY0 = prm._Y_CPY0;
  oRegCcr.CNR_CCR_Y_CPY1 = prm._Y_CPY1;
  oRegCcr.CNR_CCR_Y_CPY2 = prm._Y_CPY2;
  oRegCcr.CNR_CCR_Y_SP0  = calcSlope(0, prm._Y_CPY0,
                                     prm._Y_CPX1, prm._Y_CPY1,
                                     32, 0, 127);
  oRegCcr.CNR_CCR_Y_SP1  = calcSlope(prm._Y_CPX1, prm._Y_CPY1,
                                     prm._Y_CPX2, prm._Y_CPY2,
                                     32, 0, 127);
  oRegCcr.CNR_CCR_Y_SP2  = prm._Y_SP2;

  // Saturation gain
  oRegCcr.CNR_CCR_CEN_U       = prm._CEN_U;
  oRegCcr.CNR_CCR_CEN_V       = prm._CEN_V;
  oRegCcr.CNR_CCR_UV_X1       = prm._UV_X1;
  oRegCcr.CNR_CCR_UV_X2       = prm._UV_X2;
  oRegCcr.CNR_CCR_UV_X3       = prm._UV_X3;
  oRegCcr.CNR_CCR_UV_GAIN1    = prm._UV_GAIN1;
  oRegCcr.CNR_CCR_UV_GAIN2    = prm._UV_GAIN2;
  oRegCcr.CNR_CCR_UV_GAIN_SP1 = calcSlope(prm._UV_X1, prm._UV_GAIN2,
                                          prm._UV_X2, prm._UV_GAIN1,
                                          32, 0, 1023);
  oRegCcr.CNR_CCR_UV_GAIN_SP2 = prm._UV_GAIN_SP2;

  // Hue gain
  oRegCcr.CNR_CCR_HUE_X1    = prm._HUE_X1;
  oRegCcr.CNR_CCR_HUE_X2    = prm._HUE_X2;
  oRegCcr.CNR_CCR_HUE_X3    = prm._HUE_X3;
  oRegCcr.CNR_CCR_HUE_X4    = prm._HUE_X4;
  oRegCcr.CNR_CCR_HUE_GAIN1 = prm._HUE_GAIN1;
  oRegCcr.CNR_CCR_HUE_GAIN2 = prm._HUE_GAIN2;
  oRegCcr.CNR_CCR_HUE_SP1   = calcSlope(prm._HUE_X1, prm._HUE_GAIN1,
                                        prm._HUE_X2, prm._HUE_GAIN2,
                                        32, -128, 127);
  oRegCcr.CNR_CCR_HUE_SP2   = calcSlope(prm._HUE_X3, prm._HUE_GAIN2,
                                        prm._HUE_X4, prm._HUE_GAIN1,
                                        32, -128, 127);

  // SLK gain
  oRegCcr.CNR_CCR_SLK_X1    = 64;
  oRegCcr.CNR_CCR_SLK_X2    = 128;
  oRegCcr.CNR_CCR_SLK_X3    = 192;
  oRegCcr.CNR_CCR_SLK_GAIN0 = 16;
  oRegCcr.CNR_CCR_SLK_GAIN1 = 16;
  oRegCcr.CNR_CCR_SLK_GAIN2 = 16;
  oRegCcr.CNR_CCR_SLK_GAIN3 = 16;
  oRegCcr.CNR_CCR_SLK_SP0   = 0;
  oRegCcr.CNR_CCR_SLK_SP1   = 0;
  oRegCcr.CNR_CCR_SLK_SP2   = 0;
  oRegCcr.CNR_CCR_SLK_SP3   = 0;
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
                 const RegisterMsyuvMsccr  &iRegMsyuvMsccr,
                 const RegisterMsyuvMsee   &iRegMsyuvMsee,
                 const RegisterSwTnr       &iRegSwTnr,
                 RegisterSnr               &oRegSnr,
                 RegisterSnrs              &oRegSnrs,
                 RegisterCnr               &oRegCnr,
                 RegisterAbf               &oRegAbf,
                 RegisterCcr               &oRegCcr,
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
  fwMsyuvMsccr(iRegMsyuvMsccr, oRegCcr, scale);
  fwMsyuvMsee(iRegMsyuvMsee, oRegEe, scale);
}
