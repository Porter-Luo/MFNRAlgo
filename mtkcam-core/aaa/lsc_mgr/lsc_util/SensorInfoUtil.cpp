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
#define LOG_TAG "LscSensorInfoUtil"

#include <lsc_util/SensorInfoUtil.h>
#include <LscMgrCommonStruct.h>
#include <LscUtil.h>
#include <ShadingTblTransform.h>

void getSensorResolution(const GET_SENSOR_RESOLUTION_INPUT_T& in,
                         GET_SENSOR_RESOLUTION_OUTPUT_T& out) {
  int32_t u4NumSensorModes =
      MIN(in.rSensorStaticInfo.SensorModeNum, (int32_t)SENSOR_SCENARIO_ID_MAX);

  LSC_LOG("u4NumSensorModes +++ (%d)", u4NumSensorModes);

  for (int i = 0; i < u4NumSensorModes; i++) {
    LSC_ASSERT(in.rSensorCropInfo[i].full_w != 0,
               "in.rSensorCropInfo[%d].full_w == 0", i);
    SensorCropInfo_T rCrop = {
        .w0 = in.rSensorCropInfo[i].full_w,
        .h0 = in.rSensorCropInfo[i].full_h,
        .x1 = in.rSensorCropInfo[i].x0_offset,
        .y1 = in.rSensorCropInfo[i].y0_offset,
        .w1 = in.rSensorCropInfo[i].w0_size,
        .h1 = in.rSensorCropInfo[i].h0_size,
        .w1r = in.rSensorCropInfo[i].scale_w,
        .h1r = in.rSensorCropInfo[i].scale_h,
        .x2 = static_cast<uint32_t>(in.rSensorCropInfo[i].x1_offset +
                                    in.rSensorCropInfo[i].x2_tg_offset),
        .y2 = static_cast<uint32_t>(in.rSensorCropInfo[i].y1_offset +
                                    in.rSensorCropInfo[i].y2_tg_offset),
        .w2 = in.rSensorCropInfo[i].w2_tg_size,
        .h2 = in.rSensorCropInfo[i].h2_tg_size,
        .u4W = in.rSensorCropInfo[i].w2_tg_size,
        .u4H = in.rSensorCropInfo[i].h2_tg_size};
    LSC_LOG(
        "SensorMode(%d), full_0(%d,%d) crop1(%d,%d,%d,%d) resize(%d,%d) "
        "crop2(%d,%d,%d,%d) final size(%d,%d)",
        i, rCrop.w0, rCrop.h0, rCrop.x1, rCrop.y1, rCrop.w1, rCrop.h1,
        rCrop.w1r, rCrop.h1r, rCrop.x2, rCrop.y2, rCrop.w2, rCrop.h2, rCrop.u4W,
        rCrop.u4H);
    out.rSensorCropWin[i] = rCrop;
    out.eFullSensorMode = ((out.rSensorCropWin[out.eFullSensorMode].u4W <=
                            out.rSensorCropWin[i].u4W) &&
                           (out.rSensorCropWin[out.eFullSensorMode].u4H <=
                            out.rSensorCropWin[i].u4H))
                              ? (SENSOR_SCENARIO_ID_ENUM)i
                              : out.eFullSensorMode;
  }

  LSC_LOG("[%s] Full mode is %d", __FUNCTION__, out.eFullSensorMode);
  if (out.rSensorCropWin[out.eFullSensorMode].w1 !=
          out.rSensorCropWin[out.eFullSensorMode].w1r ||
      out.rSensorCropWin[out.eFullSensorMode].h1 !=
          out.rSensorCropWin[out.eFullSensorMode].h1r) {
    LSC_LOG(
        "Capture sensor mode applied resize, Crop1 (%d, %d) != resize (%d, %d)",
        out.rSensorCropWin[out.eFullSensorMode].w1,
        out.rSensorCropWin[out.eFullSensorMode].h1,
        out.rSensorCropWin[out.eFullSensorMode].w1r,
        out.rSensorCropWin[out.eFullSensorMode].h1r);
  }

  out.numSensorModes = u4NumSensorModes;
  out.rawFmtType = in.rSensorStaticInfo.rawFmtType;

  return;
}

bool checkSensorCropRules(const CHECK_SENSOR_CROP_RULES_INPUT_T& in) {
  if (in.numSensorModes > SENSOR_SCENARIO_ID_MAX) {
    LSC_ERR(
        "in.numSensorModes (%d) > SENSOR_SCENARIO_ID_MAX (%d) (Max size of "
        "m_rSensoCropWin array)",
        in.numSensorModes, ESensorMode_NUM);
    return false;
  }
  bool result = true;
  for (int i = 0; i < in.numSensorModes; ++i) {
    bool skip_full_size_check = (in.hasFullSize_16_9 && IS_16_9_SENSOR_MODE(i));

    if (!skip_full_size_check &&
        (in.rSensorCropWin[i].w0 != in.rSensorCropWin[in.eFullSensorMode].w0 ||
         in.rSensorCropWin[i].h0 != in.rSensorCropWin[in.eFullSensorMode].h0)) {
      LSC_ERR(
          "Rule #1: Sensor mode (%d) full_0 (%d, %d) is not equal to capture "
          "sensor mode full_0 (%d, %d)",
          i, in.rSensorCropWin[i].w0, in.rSensorCropWin[i].h0,
          in.rSensorCropWin[in.eFullSensorMode].w0,
          in.rSensorCropWin[in.eFullSensorMode].h0);
      result = false;
    }
    if (in.rSensorCropWin[i].w2 != in.rSensorCropWin[i].u4W ||
        in.rSensorCropWin[i].h2 != in.rSensorCropWin[i].u4H) {
      LSC_ERR(
          "Rule #2: sensor mode (%d) crop2 size (%d, %d) is not equal to its "
          "final size (%d, %d)",
          i, in.rSensorCropWin[i].w2, in.rSensorCropWin[i].h2,
          in.rSensorCropWin[i].u4W, in.rSensorCropWin[i].u4H);
      result = false;
    }
    if (in.rSensorCropWin[i].w2 % 2 != 0 || in.rSensorCropWin[i].h2 % 2 != 0 ||
        in.rSensorCropWin[i].w1r % 2 != 0 ||
        in.rSensorCropWin[i].h1r % 2 != 0) {
      LSC_ERR(
          "Rule #3: Sensor mode (%d) resize (%d, %d) or final size (%d, %d) is "
          "not even number",
          i, in.rSensorCropWin[i].w2, in.rSensorCropWin[i].h2,
          in.rSensorCropWin[i].w1r, in.rSensorCropWin[i].h1r);
      result = false;
    }
    if (in.rSensorCropWin[i].x1 + in.rSensorCropWin[i].w1 >
            in.rSensorCropWin[i].w0 ||
        in.rSensorCropWin[i].y1 + in.rSensorCropWin[i].h1 >
            in.rSensorCropWin[i].h0) {
      LSC_ERR(
          "Rule #4: Crop1 region of sensor mode (%d) exceed full size, Crop1 "
          "(%d, %d) + offset (%d, %d) > full (%d, %d)",
          i, in.rSensorCropWin[i].x1, in.rSensorCropWin[i].y1,
          in.rSensorCropWin[i].w1, in.rSensorCropWin[i].h1,
          in.rSensorCropWin[i].w0, in.rSensorCropWin[i].h0);
      result = false;
    }
    if (in.rSensorCropWin[i].w1 % in.rSensorCropWin[i].w1r != 0 ||
        in.rSensorCropWin[i].h1 % in.rSensorCropWin[i].h1r != 0) {
      LSC_ERR(
          "Rule #5: Sensor mode (%d) Crop1 (%d, %d) is not divisiable by "
          "resize (%d, %d)",
          i, in.rSensorCropWin[i].w1, in.rSensorCropWin[i].h1,
          in.rSensorCropWin[i].w1r, in.rSensorCropWin[i].h1r);
      result = false;
    }
    if ((in.rSensorCropWin[i].w1r / in.rSensorCropWin[i].u4W) > 2 ||
        (in.rSensorCropWin[i].h1r / in.rSensorCropWin[i].u4H) > 2) {
      LSC_ERR(
          "Rule #6: Sensor mode (%d) Resize (%d, %d) is twice larger than "
          "final size (%d, %d)",
          i, in.rSensorCropWin[i].w1r, in.rSensorCropWin[i].h1r,
          in.rSensorCropWin[i].u4W, in.rSensorCropWin[i].u4H);
      // show error but not assert since it might be false alarm
    }
  }
  return result;
}

bool convertSensorCrop(const SensorCropInfo_T& rFullInfo,
                       const SensorCropInfo_T& rCropInfo,
                       ILscTable::TransformCfg_T& rCropCfg) {
  // calculate crop with respect to capture
  // rw = w1r/w1, rh = h1r/h1,
  // x2'= x1*r+x2
  // x2_cap'' = x2c' * rw_scn / rw_cap
  bool result = true;
  float rwc =
      static_cast<float>(rFullInfo.w1r) / static_cast<float>(rFullInfo.w1);
  float rhc =
      static_cast<float>(rFullInfo.h1r) / static_cast<float>(rFullInfo.h1);
  float x2c_ =
      static_cast<float>(rFullInfo.x1) * rwc + static_cast<float>(rFullInfo.x2);
  float y2c_ =
      static_cast<float>(rFullInfo.y1) * rhc + static_cast<float>(rFullInfo.y2);
  LSC_LOG("rwc(%3.3f), rhc(%3.3f), x2c_(%3.3f), y2c_(%3.3f)", rwc, rhc, x2c_,
          y2c_);

  float rws =
      static_cast<float>(rCropInfo.w1r) / static_cast<float>(rCropInfo.w1);
  float rhs =
      static_cast<float>(rCropInfo.h1r) / static_cast<float>(rCropInfo.h1);
  float x2s_ =
      static_cast<float>(rCropInfo.x1) * rws + static_cast<float>(rCropInfo.x2);
  float y2s_ =
      static_cast<float>(rCropInfo.y1) * rhs + static_cast<float>(rCropInfo.y2);
  LSC_LOG("rws(%3.3f), rhs(%3.3f), x2s_(%3.3f), y2s_(%3.3f)", rws, rhs, x2s_,
          y2s_);

  float x2c__ = x2c_ * rws / rwc;
  float y2c__ = y2c_ * rhs / rhc;

  float x_sc = x2s_ - x2c__;
  float y_sc = y2s_ - y2c__;
  float out_w = static_cast<float>(rFullInfo.w2) * rws / rwc;
  float out_h = static_cast<float>(rFullInfo.h2) * rhs / rhc;
  float w2s = rCropInfo.w2;
  float h2s = rCropInfo.h2;

  LSC_LOG(
      "x2c__(%3.3f), y2c__(%3.3f), x_sc(%3.3f), y_sc(%3.3f), out_w(%3.3f), "
      "out_h(%3.3f)",
      x2c__, y2c__, x_sc, y_sc, out_w, out_h);

  if (x_sc < 0.0f) {
    LSC_LOG("Negative x_sc(%3.3f)", x_sc);
    x_sc = 0.0f;
    result = false;
  }

  if (x_sc + w2s > out_w) {
    LSC_LOG("Exceed right side, x_sc(%3.3f), w2s(%3.3f), out_w(%3.3f)", x_sc,
            w2s, out_w);
    // w2s = out_w - x_sc;
    x_sc = 0.0f;
    w2s = out_w;
    result = false;
  }

  if (y_sc < 0.0f) {
    LSC_LOG("Negative y_sc(%3.3f)", y_sc);
    y_sc = 0.0f;
    result = false;
  }

  if (y_sc + h2s > out_h) {
    LSC_LOG("Exceed bottom side, y_sc(%3.3f), h2s(%3.3f), out_h(%3.3f)", y_sc,
            h2s, out_h);
    // h2s = out_h - y_sc;
    y_sc = 0.0f;
    h2s = out_h;
    result = false;
  }

  rCropCfg.u4ResizeW = ROUND(out_w);
  rCropCfg.u4ResizeH = ROUND(out_h);
  rCropCfg.u4W = ROUND(w2s);
  rCropCfg.u4H = ROUND(h2s);
  rCropCfg.u4X = x_sc;
  rCropCfg.u4Y = y_sc;

  LSC_LOG("Crop CFG for lib ImgWH(%d,%d), outWH(%d,%d), Crop(%d,%d,%d,%d)",
          rFullInfo.w2, rFullInfo.h2, rCropCfg.u4ResizeW, rCropCfg.u4ResizeH,
          rCropCfg.u4X, rCropCfg.u4Y, rCropCfg.u4W, rCropCfg.u4H);
  return result;
}

bool getRawSize(const SENSOR_SCENARIO_ID_ENUM& eSensorMode,
  const SensorCropInfo_T (&rSensorCropWin)[SENSOR_SCENARIO_ID_MAX],
  const uint32_t& numSensorModes, uint32_t& u4OutW, uint32_t& u4OutH) {
  if (eSensorMode >= numSensorModes) {
    LSC_ERR("eScn(%d) >= %d", eSensorMode, numSensorModes);
    u4OutW = rSensorCropWin[ESensorMode_Preview].u4W;
    u4OutH = rSensorCropWin[ESensorMode_Preview].u4H;
    return false;
  }
  u4OutW = rSensorCropWin[static_cast<uint32_t>(eSensorMode)].u4W;
  u4OutH = rSensorCropWin[static_cast<uint32_t>(eSensorMode)].u4H;
  return true;
}
