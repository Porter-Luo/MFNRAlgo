/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#include <string>

#include "internal/gf_hal_imp.h"

namespace StereoHAL {

void GF1_HAL::_logInitInfo() {
  if (!LOG_ENABLED || !_fastLogger) {
    return;
  }

  FAST_LOGD("========= GF Init Info =========");
  // _initInfo
  FAST_LOGD("[GF Mode]      %d", _initInfo.gfMode);
  FAST_LOGD("[Stage]        %d", _initInfo.stage);
  FAST_LOGD("[InputWidth]   %d", _initInfo.inputWidth);
  FAST_LOGD("[InputHeight]  %d", _initInfo.inputHeight);
  //
  FAST_LOGD("[OutputWidth]  %d", _initInfo.outputWidth);
  FAST_LOGD("[OutputHeight] %d", _initInfo.outputHeight);
  //
  FAST_LOGD("[WidthNoRot]   %u", _initInfo.widthNoRot);
  FAST_LOGD("[HeightNoRot]  %u", _initInfo.heightNoRot);
  FAST_LOGD("[Degree]       %d", _initInfo.degree);
  //
  FAST_LOGD("[baseline]     %f", _initInfo.cam.baseline);
  FAST_LOGD("[focalLength]  %f", _initInfo.cam.focalLength);
  FAST_LOGD("[fNumber]      %f", _initInfo.cam.fNumber);
  FAST_LOGD("[sensorWidth]  %f", _initInfo.cam.sensorWidth);
  FAST_LOGD("[pixelArrayW]  %d", _initInfo.cam.pixelArrayW);
  FAST_LOGD("[sensorSizeW]  %d", _initInfo.cam.sensorSizeW);
  FAST_LOGD("[sensorScaleW] %d", _initInfo.cam.sensorScaleW);
  FAST_LOGD("[rrzUsageW]    %d", _initInfo.cam.rrzUsageW);
  FAST_LOGD("[renderWidth]  %d", _initInfo.cam.renderWidth);
  FAST_LOGD("[cOffset]      %d", _initInfo.cOffset);
  FAST_LOGD("[dOffset]      %d", _initInfo.dOffset);
  {
    std::ostringstream oss;
    const size_t nvram_size =
      sizeof(_initInfo.nvram) / sizeof(*(_initInfo.nvram));
    for (size_t i = 0; i < nvram_size; ++i) {
      oss << _initInfo.nvram[i] << " ";
    }
    FAST_LOGD("[nvram] %s", oss.str().c_str());
  }

  //=== Init tuning info ===
  FAST_LOGD("[CoreNumber]   %d", _initInfo.pTuningInfo->coreNumber);

  std::ostringstream oss;
  for (int i = 0; i < _initInfo.pTuningInfo->clrTblSize; ++i) {
    oss << _initInfo.pTuningInfo->clrTbl[i] << " ";
  }
  FAST_LOGD("[Tuning Table] %s", oss.str().c_str());

  oss.clear();
  oss.str("");
  for (int i = 0; i < _initInfo.pTuningInfo->ctrlPointNum; ++i) {
    oss << _initInfo.pTuningInfo->dispCtrlPoints[i] << " ";
  }
  FAST_LOGD("[dispCtrlPoints] %s", oss.str().c_str());

  oss.clear();
  oss.str("");
  for (int i = 0; i < _initInfo.pTuningInfo->ctrlPointNum; ++i) {
    oss << _initInfo.pTuningInfo->blurGainTable[i] << " ";
  }
  FAST_LOGD("[blurGainTable] %s", oss.str().c_str());

#ifdef GF_CUSTOM_PARAM
  FAST_LOGD("[TuningInfo.NumOfParam]    %d", _initInfo.pTuningInfo->NumOfParam);
  for (MUINT32 j = 0; j < _initInfo.pTuningInfo->NumOfParam; ++j) {
    FAST_LOGD("[TuningInfo.params][%d]     %s: %d", j,
              _initInfo.pTuningInfo->params[j].key,
              _initInfo.pTuningInfo->params[j].value);
  }
#endif

  FAST_LOG_PRINT;
}

void GF1_HAL::_logProcInfo(const char* prefix __unused) {
  if (!LOG_ENABLED || !_fastLogger) {
    return;
  }

  FAST_LOGD("========= GF Proc Data =========");
  // _procInfo
  FAST_LOGD("[Frame]           %d", _frameNumber);
  FAST_LOGD("[Request]         %d", _requestNumber);
  FAST_LOGD("[TouchTrigger]    %d", _procInfo.afInfo.touchTrigger);
  FAST_LOGD("[TouchPos]       (%d, %d)", _procInfo.afInfo.touch.x,
            _procInfo.afInfo.touch.y);
  FAST_LOGD("[DoF Level]       %d", _procInfo.dof);
  FAST_LOGD("[Inf Learn]       %d", _procInfo.inf_learn);
  FAST_LOGD("[DAC]             %d (%d-%d)",
            _procInfo.dacInfo.cur,
            _procInfo.dacInfo.min,
            _procInfo.dacInfo.max);
  FAST_LOGD("[zoomRatioP1]     %f", _procInfo.zoomRatioP1);
  FAST_LOGD("[zoomRatioP2]     %f", _procInfo.zoomRatioP2);
  FAST_LOGD("[dvsHist]         %p", _procInfo.dvsHist);
  FAST_LOGD("[dvsHistW]        %p", _procInfo.dvsHistW);
  FAST_LOGD("[dvsValidPixNum]  %u", _procInfo.dvsValidPixNum);
  FAST_LOGD("[FB]              %f", _procInfo.fb);
  std::string focusType;
  switch (_procInfo.afInfo.afType) {
    case GF_AF_NONE:
      focusType = "None";
      break;
    case GF_AF_AP:
      focusType = "AP";
      break;
    case GF_AF_OT:
      focusType = "OT";
      break;
    case GF_AF_FD:
      focusType = "FD";
      break;
    case GF_AF_CENTER:
      focusType = "Center";
      break;
    case GF_AF_DEFAULT:
    default:
      focusType = "Default";
      break;
  }
  FAST_LOGD("[Focus Type]   %d(%s)", _procInfo.afInfo.afType,
            focusType.c_str());
  FAST_LOGD("[Focus ROI]    (%d, %d) (%d, %d)", _procInfo.afInfo.box0.x,
            _procInfo.afInfo.box0.y, _procInfo.afInfo.box1.x,
            _procInfo.afInfo.box1.y);

  // PD
  FAST_LOGD("[PD Coverage]  %d, %d", _procInfo.afInfo.pdCoverage.x,
            _procInfo.afInfo.pdCoverage.y);
  FAST_LOGD("[PD Grid Num]  %d, %d", _procInfo.afInfo.pdGridNum.x,
            _procInfo.afInfo.pdGridNum.y);
  FAST_LOGD("[PD Lable]     %p", _procInfo.afInfo.pdLable);

  // Face
  FAST_LOGD("[faceNum]      %d", _procInfo.faceNum);
  if (_procInfo.faceNum > 0) {
    for (size_t i = 0; i < _procInfo.faceNum; ++i) {
      FAST_LOGD(
          "   [Face][%d] conf %d, rip %d, rop %d, visiblePercent %d\n"
          "              box0   (% 4d, % 4d)\n"
          "              box1   (% 4d, % 4d)\n"
          "              eyeL0  (% 4d, % 4d)\n"
          "              eyeL1  (% 4d, % 4d)\n"
          "              eyeR0  (% 4d, % 4d)\n"
          "              eyeR1  (% 4d, % 4d)\n"
          "              nose   (% 4d, % 4d)\n"
          "              mouth0 (% 4d, % 4d)\n"
          "              mouth1 (% 4d, % 4d)",
          i, _procInfo.face[i].conf, _procInfo.face[i].rip,
          _procInfo.face[i].rop, _procInfo.face[i].visiblePercent,
          _procInfo.face[i].box0.x, _procInfo.face[i].box0.y,
          _procInfo.face[i].box1.x, _procInfo.face[i].box1.y,
          _procInfo.face[i].eyeL0.x, _procInfo.face[i].eyeL0.y,
          _procInfo.face[i].eyeL1.x, _procInfo.face[i].eyeL1.y,
          _procInfo.face[i].eyeR0.x, _procInfo.face[i].eyeR0.y,
          _procInfo.face[i].eyeR1.x, _procInfo.face[i].eyeR1.y,
          _procInfo.face[i].nose.x, _procInfo.face[i].nose.y,
          _procInfo.face[i].mouth0.x, _procInfo.face[i].mouth0.y,
          _procInfo.face[i].mouth1.x, _procInfo.face[i].mouth1.y);
    }
  }

  // Object tracking
  FAST_LOGD("[Object Info] frame(%u, %u) roi(%d, %d, %d, %d) type(%d) conf(%u)",
            _procInfo.object.frame.id, _procInfo.object.frame.sn,
            _procInfo.object.box0.x, _procInfo.object.box0.y,
            _procInfo.object.box1.x, _procInfo.object.box1.y,
            _procInfo.object.type, _procInfo.object.conf);

  // HISTO
  const size_t RAW_SIZE = 16;
  const size_t COLUMN_SIZE = 8;
  auto _pHist = _procInfo.dvsHist;
  for (size_t i = 0; i < RAW_SIZE; ++i) {
    std::stringstream oss;
    for (size_t j = 0; j < COLUMN_SIZE; j++) {
      oss << *_pHist;
      if (j + 1 < COLUMN_SIZE) {
        oss << " ";
      }
      _pHist++;
    }
    FAST_LOGD("[Histogram][dvsHist]     %s", oss.str().c_str());
  }
  for (size_t i = 0; i < RAW_SIZE; ++i) {
    std::stringstream oss;
    for (size_t j = 0; j < COLUMN_SIZE; j++) {
      oss << *_pHist;
      if (j + 1 < COLUMN_SIZE) {
        oss << " ";
      }
      _pHist++;
    }
    FAST_LOGD("[Histogram][dvsHistW]    %s", oss.str().c_str());
  }
  FAST_LOGD("[Histogram][ValidPixNum] %u", *_pHist);
  _pHist = nullptr;

  // Input buffer
  for (size_t i = 0; i < _procInfo.numOfInBuffer; i++) {
    _logBufferInfo(_procInfo.bufferInInfo[i], static_cast<int>(i), "[In]");
  }
  // Output buffer
  for (size_t i = 0; i < _procInfo.numOfOutBuffer; i++) {
    _logBufferInfo(_procInfo.bufferOutInfo[i], static_cast<int>(i), "[Out]");
  }

  FAST_LOG_PRINT;
}

void GF1_HAL::_logResultInfo() {
  if (!LOG_ENABLED || !_fastLogger) {
    return;
  }

  FAST_LOGD("========= GF Result =========");
  // _resultInfo
  FAST_LOGD("[Return code] %d", _resultInfo.RetCode);
  FAST_LOGD("[focusStatus] %d", _resultInfo.focusStatus);

  FAST_LOGD("[converge][value]             %u", _resultInfo.converge.value);
  FAST_LOGD("[converge][value_tar]         %u", _resultInfo.converge.value_tar);
  FAST_LOGD("[converge][value_n3d]         %u", _resultInfo.converge.value_n3d);
  FAST_LOGD("[converge][value_cur]         %f", _resultInfo.converge.value_cur);
  FAST_LOGD("[converge][sr_lower]          %u", _resultInfo.converge.sr_lower);
  FAST_LOGD("[converge][sr_upper]          %u", _resultInfo.converge.sr_upper);
  FAST_LOGD("[converge][hist_total_amount] %u",
            _resultInfo.converge.hist_total_amount);
  FAST_LOGD("[converge][hist_total_var]    %u",
            _resultInfo.converge.hist_total_var);
  FAST_LOGD("[converge][hist_total_shift]  %u",
            _resultInfo.converge.hist_total_shift);
  FAST_LOGD("[converge][found]             %u", _resultInfo.converge.found);
  FAST_LOGD("[converge][amount_score]      %u",
            _resultInfo.converge.amount_score);
  FAST_LOGD("[converge][valid_score]       %u",
            _resultInfo.converge.valid_score);
  FAST_LOGD("[converge][var_score]         %u", _resultInfo.converge.var_score);
  FAST_LOGD("[converge][amount]            %u", _resultInfo.converge.amount);
  FAST_LOGD("[converge][valid]             %u", _resultInfo.converge.valid);
  FAST_LOGD("[converge][var]               %u", _resultInfo.converge.var);
  FAST_LOGD("[converge][lower]             %u", _resultInfo.converge.lower);
  FAST_LOGD("[converge][upper]             %u", _resultInfo.converge.upper);
  FAST_LOGD("[converge][cluster_conf]      %u",
            _resultInfo.converge.cluster_conf);
  FAST_LOGD("[converge][amount_conf_total] %u",
            _resultInfo.converge.amount_conf_total);
  FAST_LOGD("[converge][learning_rate]     %f",
            _resultInfo.converge.learning_rate);
  FAST_LOGD("[converge][found_counter]     %u",
            _resultInfo.converge.found_counter);

  FAST_LOGD("[bokehAf][enable]    %d", _resultInfo.bokehAf.enable);
  FAST_LOGD("[bokehAf][dac]       %u", _resultInfo.bokehAf.dac);
  FAST_LOGD("[bokehAf][conf]      %u", _resultInfo.bokehAf.conf);
  FAST_LOGD("[bokehAf][box0]      (%d, %d)", _resultInfo.bokehAf.box0.x,
            _resultInfo.bokehAf.box0.y);
  FAST_LOGD("[bokehAf][box1]      (%d, %d)", _resultInfo.bokehAf.box1.x,
            _resultInfo.bokehAf.box1.y);
  FAST_LOGD("[bokehAf][focus_ori] %u", _resultInfo.bokehAf.focus_ori);
  FAST_LOGD("[bokehAf][focus]     %u", _resultInfo.bokehAf.focus);
  FAST_LOGD("[bokehAf][th]        %u", _resultInfo.bokehAf.th);
  FAST_LOGD("[bokehAf][var]       %u", _resultInfo.bokehAf.var);

  FAST_LOGD("[gf2params][bm_en]                  %u",
             (*_pDVGFParam).bm_en);
  FAST_LOGD("[gf2params][bm_focus]               %u",
             (*_pDVGFParam).bm_focus);
  FAST_LOGD("[gf2params][bm_single_side]         %u",
             (*_pDVGFParam).bm_single_side);
  FAST_LOGD("[gf2params][dm_en1]                 %u",
             (*_pDVGFParam).dm_en1);
  FAST_LOGD("[gf2params][dm_en2]                 %u",
             (*_pDVGFParam).dm_en2);
  FAST_LOGD("[gf2params][dm_gain_bg]             %u",
             (*_pDVGFParam).dm_gain_bg);
  FAST_LOGD("[gf2params][dm_gain_fg]             %u",
             (*_pDVGFParam).dm_gain_fg);
  FAST_LOGD("[gf2params][dm_clear_range]         %u",
             (*_pDVGFParam).dm_clear_range);
  FAST_LOGD("[gf2params][dm_max_blur_bg]         %u",
             (*_pDVGFParam).dm_max_blur_bg);
  FAST_LOGD("[gf2params][dm_max_blur_fg]         %u",
             (*_pDVGFParam).dm_max_blur_fg);
  FAST_LOGD("[gf2params][sbb_en]                 %u",
             (*_pDVGFParam).sbb_en);
  FAST_LOGD("[gf2params][sbb_tap]                %u",
             (*_pDVGFParam).sbb_tap);
  FAST_LOGD("[gf2params][sbb_min_blur]           %u",
             (*_pDVGFParam).sbb_min_blur);
  FAST_LOGD("[gf2params][iir_en]                 %u",
             (*_pDVGFParam).iir_en);
  FAST_LOGD("[gf2params][iir_reset]              %u",
             (*_pDVGFParam).iir_reset);
  FAST_LOGD("[gf2params][iir_lpf_tap]            %u",
             (*_pDVGFParam).iir_lpf_tap);
  FAST_LOGD("[gf2params][iir_diff_shift]         %u",
             (*_pDVGFParam).iir_diff_shift);
  FAST_LOGD("[gf2params][iir_f2b_th]             %u",
             (*_pDVGFParam).iir_f2b_th);
  FAST_LOGD("[gf2params][iir_chroma_gain]        %u",
             (*_pDVGFParam).iir_chroma_gain);
  FAST_LOGD("[gf2params][conf_edit_en]           %u",
             (*_pDVGFParam).conf_edit_en);
  FAST_LOGD("[gf2params][conf_edit_box_x0]       %u",
             (*_pDVGFParam).conf_edit_box_x0);
  FAST_LOGD("[gf2params][conf_edit_box_y0]       %u",
             (*_pDVGFParam).conf_edit_box_y0);
  FAST_LOGD("[gf2params][conf_edit_box_x1]       %u",
             (*_pDVGFParam).conf_edit_box_x1);
  FAST_LOGD("[gf2params][conf_edit_box_y1]       %u",
             (*_pDVGFParam).conf_edit_box_y1);
  FAST_LOGD("[gf2params][conf_edit_value]        %u",
             (*_pDVGFParam).conf_edit_value);
  FAST_LOGD("[gf2params][jbf_en]                 %u",
             (*_pDVGFParam).jbf_en);
  FAST_LOGD("[gf2params][jbf_tap]                %u",
             (*_pDVGFParam).jbf_tap);
  FAST_LOGD("[gf2params][jbf_chroma_gain]        %u",
             (*_pDVGFParam).jbf_chroma_gain);
  FAST_LOGD("[gf2params][trans_en]               %u",
             (*_pDVGFParam).trans_en);
  FAST_LOGD("[gf2params][trans_gain]             %u",
             (*_pDVGFParam).trans_gain);
  FAST_LOGD("[gf2params][swgf][blur_gain_bg]     %u",
             (*_pDVGFParam).swgf.blur_gain_bg);
  FAST_LOGD("[gf2params][swgf][blur_gain_fg]     %u",
             (*_pDVGFParam).swgf.blur_gain_fg);
  FAST_LOGD("[gf2params][swgf][dof]              %u",
             (*_pDVGFParam).swgf.dof);
  FAST_LOGD("[gf2params][swgf][ds_base]          %u",
             (*_pDVGFParam).swgf.ds_base);
  FAST_LOGD("[gf2params][swgf][bb_tap_aligned]   %u",
             (*_pDVGFParam).swgf.bb_tap_aligned);
  FAST_LOGD("[gf2params][swgf][conf_edit_en]     %u",
             (*_pDVGFParam).swgf.conf_edit_en);
  FAST_LOGD("[gf2params][swgf][iir2_en]          %u",
             (*_pDVGFParam).swgf.iir2_en);
  FAST_LOGD("[gf2params][swgf][dilate_en]        %u",
             (*_pDVGFParam).swgf.dilate_en);
  FAST_LOGD("[gf2params][swgf][dilate_flow]      %u",
             (*_pDVGFParam).swgf.dilate_flow);
  FAST_LOGD("[gf2params][swgf][finalLowPass]     %u",
             (*_pDVGFParam).swgf.finalLowPass);
  {
    std::ostringstream oss;
    for (size_t i = 0; i < DVGF_REG_NUM; i++) {
      oss << "0x" << std::hex << (*_pDVGFParam).hwgf[i] << " ";
    }
    FAST_LOGD("[gf2params][hwgf]                   %s", oss.str().c_str());
  }

  FAST_LOGD("[otTrigger][trigger] %u", _resultInfo.otTrigger.trigger);
  FAST_LOGD("[otTrigger][box0]    (%d, %d)", _resultInfo.otTrigger.box0.x,
             _resultInfo.otTrigger.box0.y);
  FAST_LOGD("[otTrigger][box1]    (%d, %d)", _resultInfo.otTrigger.box1.x,
             _resultInfo.otTrigger.box1.y);

  {
    std::ostringstream oss;
    const size_t nvram_size =
      sizeof(_resultInfo.nvram) / sizeof(*(_resultInfo.nvram));
    for (size_t i = 0; i < nvram_size; ++i) {
      oss << _resultInfo.nvram[i] << " ";
    }
    FAST_LOGD("[nvram] %s", oss.str().c_str());
  }

  // Output buffer
  for (size_t i = 0; i < _procInfo.numOfOutBuffer; i++) {
    _logBufferInfo(_procInfo.bufferOutInfo[i], static_cast<int>(i), "[Out]");
  }

  FAST_LOG_PRINT;
}

};  // namespace StereoHAL
