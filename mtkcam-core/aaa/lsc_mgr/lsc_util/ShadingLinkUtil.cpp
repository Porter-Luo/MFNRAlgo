/********************************************************************************************
 *     Copyright [2020] <MediaTek>
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
 IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
 FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
 ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
 USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
 TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
 SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "LscShadingLinkUtil"

#include <lsc_util/ShadingLinkUtil.h>
#include <LscUtil.h>
#include <LscMgrCommonStruct.h>

SL2_CFG_T calDefaultSl2Param(
  const uint32_t& u4Wd, const uint32_t& u4Ht) {
  SL2_CFG_T sl2Param = {};
  // default setting
  uint32_t u4Rx = 0, u4Ry = 0, u4R = 0;
  u4Rx = u4Wd / 2;
  u4Ry = u4Ht / 2;
  u4R = ((u4Rx + u4Ry) * 1448) >> 11;

  sl2Param.i4CenterX = u4Rx;
  sl2Param.i4CenterY = u4Ry;
  sl2Param.i4R0 = u4R * 3 / 10;
  sl2Param.i4R1 = u4R * 6 / 10;
  sl2Param.i4R2 = u4R * 8 / 10;

  // SLK gain default value
  sl2Param.i4Gain0 = 0;
  sl2Param.i4Gain1 = 64;
  sl2Param.i4Gain2 = 128;
  sl2Param.i4Gain3 = 192;
  sl2Param.i4Gain4 = 255;
  sl2Param.i4SetZero = 0;

  return sl2Param;
}

void callCalcSlkShape(const CALC_SLK_SHAPE_INPUT_T& input,
                      SL2_PARAM_STRUCT& sl2Param) {
  SLK_SHAPE_PARAM slkParam = {};
  SLK_SHAPE_CONFIG slkConfig = {};
  slkConfig.rawWidth = input.raw_wd;
  slkConfig.rawHeight = input.raw_ht;
  slkConfig.numGridPointX = input.in_grid_x;
  slkConfig.numGridPointY = input.in_grid_y;
  slkConfig.baseGain = input.baseGain;
  slkConfig.gridGain = input.gridGain;
  LSC_LOG_IF(input.log_en,
             "rawWidth(%d), rawHeight(%d), numGridPointX(%d), "
             "numGridPointY(%d), baseGain(%d), gridGain(%p)",
             slkConfig.rawWidth, slkConfig.rawHeight, slkConfig.numGridPointX,
             slkConfig.numGridPointY, slkConfig.baseGain, slkConfig.gridGain);
  calcSlkShape(slkConfig, slkParam, sl2Param);
  return;
}

void checkSl2Param(const SL2_PARAM_STRUCT& sl2Param, MBOOL log_en) {
#define LEGALSL2GAIN(GAIN) ((GAIN > 0) && (GAIN <= 255))

  LSC_ASSERT(0 != sl2Param.SL2_CENTR_X && 0 != sl2Param.SL2_CENTR_Y &&
    LEGALSL2GAIN(sl2Param.SL2_GAIN_1) && LEGALSL2GAIN(sl2Param.SL2_GAIN_2) &&
    LEGALSL2GAIN(sl2Param.SL2_GAIN_3) && LEGALSL2GAIN(sl2Param.SL2_GAIN_4),
    "Abnormal slk output from algorithm (%d, %d, %d, %d, %d, %d, %d)",
    sl2Param.SL2_CENTR_X, sl2Param.SL2_CENTR_Y, sl2Param.SL2_GAIN_0,
    sl2Param.SL2_GAIN_1, sl2Param.SL2_GAIN_2, sl2Param.SL2_GAIN_3,
    sl2Param.SL2_GAIN_4);

  LSC_LOG_IF(log_en,
    "SLK from ALG is (Gain0, 1, 2, 3, 4), z, cen(x, y), radius(r1, r2, r3) = "
    "(%d, %d, %d, %d, %d), %d, (%d, %d), (%d, %d, %d)",
    sl2Param.SL2_GAIN_0, sl2Param.SL2_GAIN_1, sl2Param.SL2_GAIN_2,
    sl2Param.SL2_GAIN_3, sl2Param.SL2_GAIN_4, sl2Param.SL2_SET_ZERO,
    sl2Param.SL2_CENTR_X, sl2Param.SL2_CENTR_Y,
    sl2Param.SL2_RR_0, sl2Param.SL2_RR_1, sl2Param.SL2_RR_2);
  return;
}

SL2_CFG_T calSl2Param(const CALC_SLK_SHAPE_INPUT_T& input) {
  SL2_PARAM_STRUCT sl2Param = {};

  callCalcSlkShape(input, sl2Param);
  checkSl2Param(sl2Param, input.log_en);

  SL2_CFG_T sl2Config = {};
  memcpy(&sl2Config, &sl2Param, sizeof(SL2_CFG_T));

  return sl2Config;
}
