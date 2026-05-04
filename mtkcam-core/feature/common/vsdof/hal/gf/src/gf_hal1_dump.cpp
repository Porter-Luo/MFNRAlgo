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
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "GF_HAL"

#include "internal/gf_hal_imp.h"

#include <fstream>
#include <sstream>  // For ostringstream
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/json/MtkcamJSONData.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

typedef MtkcamJSONData _JSON_TYPE;

namespace StereoHAL {

void GF1_HAL::_dumpResultInfo() {
  if (!_dumpHint) {
    return;
  }

  _JSON_TYPE jsonObj(VALUE_TYPE_OBJECT);
  jsonObj.reserve(3);

  // Reserve 3 element for 1st level
  // Init info
  if (!jsonObj.hasMember("GFInitInfo")) {
    jsonObj["GFInitInfo"]["gfMode"] = _initInfo.gfMode;
    jsonObj["GFInitInfo"]["stage"] = _initInfo.stage;
    jsonObj["GFInitInfo"]["inputWidth"] = _initInfo.inputWidth;
    jsonObj["GFInitInfo"]["inputHeight"] = _initInfo.inputHeight;
    jsonObj["GFInitInfo"]["outputWidth"] = _initInfo.outputWidth;
    jsonObj["GFInitInfo"]["outputHeight"] = _initInfo.outputHeight;
    jsonObj["GFInitInfo"]["widthNoRot"] =  _initInfo.widthNoRot;
    jsonObj["GFInitInfo"]["heightNoRot"] =  _initInfo.heightNoRot;
    jsonObj["GFInitInfo"]["degree"] =  _initInfo.degree;
    jsonObj["GFInitInfo"]["workingBuffSize"] = _initInfo.workingBuffSize;
    jsonObj["GFInitInfo"]["cam"]["baseline"] = _initInfo.cam.baseline;
    jsonObj["GFInitInfo"]["cam"]["focalLength"] = _initInfo.cam.focalLength;
    jsonObj["GFInitInfo"]["cam"]["fNumber"] = _initInfo.cam.fNumber;
    jsonObj["GFInitInfo"]["cam"]["sensorWidth"] = _initInfo.cam.sensorWidth;
    jsonObj["GFInitInfo"]["cam"]["pixelArrayW"] = _initInfo.cam.pixelArrayW;
    jsonObj["GFInitInfo"]["cam"]["sensorSizeW"] = _initInfo.cam.sensorSizeW;
    jsonObj["GFInitInfo"]["cam"]["sensorScaleW"] = _initInfo.cam.sensorScaleW;
    jsonObj["GFInitInfo"]["cam"]["rrzUsageW"] = _initInfo.cam.rrzUsageW;
    jsonObj["GFInitInfo"]["cam"]["renderWidth"] = _initInfo.cam.renderWidth;
    jsonObj["GFInitInfo"]["cOffset"] = _initInfo.cOffset;
    jsonObj["GFInitInfo"]["dOffset"] = _initInfo.dOffset;
    jsonObj["GFInitInfo"]["nvram"] = _initInfo.nvram;
  }

  // Proc info
  jsonObj["GFProcInfo"]["frame"]["sn"] = _procInfo.frame.sn;
  jsonObj["GFProcInfo"]["frame"]["id"] = _procInfo.frame.id;
  jsonObj["GFProcInfo"]["dof"] = _procInfo.dof;
  jsonObj["GFProcInfo"]["inf_learn"] = _procInfo.inf_learn;
  jsonObj["GFProcInfo"]["fb"] = _procInfo.fb;
  jsonObj["GFProcInfo"]["dacInfo"]["min"] = _procInfo.dacInfo.min;
  jsonObj["GFProcInfo"]["dacInfo"]["max"] = _procInfo.dacInfo.max;
  jsonObj["GFProcInfo"]["dacInfo"]["cur"] = _procInfo.dacInfo.cur;
  jsonObj["GFProcInfo"]["afInfo"]["afType"] = _procInfo.afInfo.afType;
  jsonObj["GFProcInfo"]["afInfo"]["touchTrigger"] =
      _procInfo.afInfo.touchTrigger;
  jsonObj["GFProcInfo"]["afInfo"]["box0"]["x"] = _procInfo.afInfo.box0.x;
  jsonObj["GFProcInfo"]["afInfo"]["box0"]["y"] = _procInfo.afInfo.box0.y;
  jsonObj["GFProcInfo"]["afInfo"]["box1"]["x"] = _procInfo.afInfo.box1.x;
  jsonObj["GFProcInfo"]["afInfo"]["box1"]["y"] = _procInfo.afInfo.box1.y;
  jsonObj["GFProcInfo"]["afInfo"]["touch"]["x"] = _procInfo.afInfo.touch.x;
  jsonObj["GFProcInfo"]["afInfo"]["touch"]["y"] = _procInfo.afInfo.touch.y;
  jsonObj["GFProcInfo"]["afInfo"]["pdCoverage"]["x"] =
      _procInfo.afInfo.pdCoverage.x;
  jsonObj["GFProcInfo"]["afInfo"]["pdCoverage"]["y"] =
      _procInfo.afInfo.pdCoverage.y;
  jsonObj["GFProcInfo"]["afInfo"]["pdGridNum"]["x"] =
      _procInfo.afInfo.pdGridNum.x;
  jsonObj["GFProcInfo"]["afInfo"]["pdGridNum"]["y"] =
      _procInfo.afInfo.pdGridNum.y;
  std::vector<MUINT32> pdMap;
  pdMap = std::move(std::vector<MUINT32>(
        _procInfo.afInfo.pdLable, _procInfo.afInfo.pdLable + __pdLabel_Size));
  jsonObj["GFProcInfo"]["afInfo"]["pdLable"] = pdMap;
  jsonObj["GFProcInfo"]["zoomRatioP1"] = _procInfo.zoomRatioP1;
  jsonObj["GFProcInfo"]["zoomRatioP2"] = _procInfo.zoomRatioP2;
  jsonObj["GFProcInfo"]["faceNum"] = _procInfo.faceNum;

  // Proc info
  jsonObj["GFProcInfo"]["face"] = MtkcamJSONData(VALUE_TYPE_ARRAY);
  jsonObj["GFProcInfo"]["face"].reserve(_procInfo.faceNum);
  auto& faceObjs = jsonObj["GFProcInfo"]["face"].value().array;
  for (size_t i = 0; i < _procInfo.faceNum; ++i) {
    _JSON_TYPE faceJsonObj(VALUE_TYPE_OBJECT);
    faceJsonObj.reserve(22);
    faceJsonObj["conf"] = _procInfo.face[i].conf;
    faceJsonObj["rip"] = _procInfo.face[i].rip;
    faceJsonObj["rop"] = _procInfo.face[i].rop;
    faceJsonObj["visiblePercent"] = _procInfo.face[i].visiblePercent;
    faceJsonObj["box0"]["x"] = _procInfo.face[i].box0.x;
    faceJsonObj["box0"]["y"] = _procInfo.face[i].box0.y;
    faceJsonObj["box1"]["x"] = _procInfo.face[i].box1.x;
    faceJsonObj["box1"]["y"] = _procInfo.face[i].box1.y;
    faceJsonObj["eyeL0"]["x"] = _procInfo.face[i].eyeL0.x;
    faceJsonObj["eyeL0"]["y"] = _procInfo.face[i].eyeL0.y;
    faceJsonObj["eyeL1"]["x"] = _procInfo.face[i].eyeL1.x;
    faceJsonObj["eyeL1"]["y"] = _procInfo.face[i].eyeL1.y;
    faceJsonObj["eyeR0"]["x"] = _procInfo.face[i].eyeR0.x;
    faceJsonObj["eyeR0"]["y"] = _procInfo.face[i].eyeR0.y;
    faceJsonObj["eyeR1"]["x"] = _procInfo.face[i].eyeR1.x;
    faceJsonObj["eyeR1"]["y"] = _procInfo.face[i].eyeR1.y;
    faceJsonObj["nose"]["x"] = _procInfo.face[i].nose.x;
    faceJsonObj["nose"]["y"] = _procInfo.face[i].nose.y;
    faceJsonObj["mouth0"]["x"] = _procInfo.face[i].mouth0.x;
    faceJsonObj["mouth0"]["y"] = _procInfo.face[i].mouth0.y;
    faceJsonObj["mouth1"]["x"] = _procInfo.face[i].mouth1.x;
    faceJsonObj["mouth1"]["y"] = _procInfo.face[i].mouth1.y;
    faceObjs->push_back(faceJsonObj);
  }

  // Proc info
  jsonObj["GFProcInfo"]["object"]["frame"]["id"] = _procInfo.object.frame.id;
  jsonObj["GFProcInfo"]["object"]["frame"]["sn"] = _procInfo.object.frame.sn;
  jsonObj["GFProcInfo"]["object"]["box0"]["x"] = _procInfo.object.box0.x;
  jsonObj["GFProcInfo"]["object"]["box0"]["y"] = _procInfo.object.box0.y;
  jsonObj["GFProcInfo"]["object"]["box1"]["x"] = _procInfo.object.box1.x;
  jsonObj["GFProcInfo"]["object"]["box1"]["y"] = _procInfo.object.box1.y;
  jsonObj["GFProcInfo"]["object"]["type"] = _procInfo.object.type;
  jsonObj["GFProcInfo"]["object"]["conf"] = _procInfo.object.conf;

  // Result info
  jsonObj["GFResultInfo"]["focusStatus"] = _resultInfo.focusStatus;
  jsonObj["GFResultInfo"]["bgStatus"] = _resultInfo.bgStatus;

  // convergence
  jsonObj["GFResultInfo"]["converge"]["value"] = _resultInfo.converge.value;
  jsonObj["GFResultInfo"]["converge"]["value_tar"] =
      _resultInfo.converge.value_tar;
  jsonObj["GFResultInfo"]["converge"]["value_n3d"] =
      _resultInfo.converge.value_n3d;
  jsonObj["GFResultInfo"]["converge"]["value_cur"] =
      _resultInfo.converge.value_cur;
  jsonObj["GFResultInfo"]["converge"]["sr_lower"] =
      _resultInfo.converge.sr_lower;
  jsonObj["GFResultInfo"]["converge"]["sr_upper"] =
      _resultInfo.converge.sr_upper;
  jsonObj["GFResultInfo"]["converge"]["hist_total_amount"] =
      _resultInfo.converge.hist_total_amount;
  jsonObj["GFResultInfo"]["converge"]["hist_total_var"] =
      _resultInfo.converge.hist_total_var;
  jsonObj["GFResultInfo"]["converge"]["hist_total_shift"] =
      _resultInfo.converge.hist_total_shift;
  jsonObj["GFResultInfo"]["converge"]["hist_total"] =
      _resultInfo.converge.hist_total;
  jsonObj["GFResultInfo"]["converge"]["hist_cur"] =
      _resultInfo.converge.hist_cur;
  jsonObj["GFResultInfo"]["converge"]["hist_ori"] =
      _resultInfo.converge.hist_ori;
  jsonObj["GFResultInfo"]["converge"]["found"] = _resultInfo.converge.found;
  jsonObj["GFResultInfo"]["converge"]["amount_score"] =
      _resultInfo.converge.amount_score;
  jsonObj["GFResultInfo"]["converge"]["valid_score"] =
      _resultInfo.converge.valid_score;
  jsonObj["GFResultInfo"]["converge"]["var_score"] =
      _resultInfo.converge.var_score;
  jsonObj["GFResultInfo"]["converge"]["amount"] = _resultInfo.converge.amount;
  jsonObj["GFResultInfo"]["converge"]["valid"] = _resultInfo.converge.valid;
  jsonObj["GFResultInfo"]["converge"]["var"] = _resultInfo.converge.var;
  jsonObj["GFResultInfo"]["converge"]["lower"] = _resultInfo.converge.lower;
  jsonObj["GFResultInfo"]["converge"]["upper"] = _resultInfo.converge.upper;
  jsonObj["GFResultInfo"]["converge"]["cluster_conf"] =
      _resultInfo.converge.cluster_conf;
  jsonObj["GFResultInfo"]["converge"]["amount_conf_total"] =
      _resultInfo.converge.amount_conf_total;
  jsonObj["GFResultInfo"]["converge"]["learning_rate"] =
      _resultInfo.converge.learning_rate;
  jsonObj["GFResultInfo"]["converge"]["found_counter"] =
      _resultInfo.converge.found_counter;

  // bokeh af
  jsonObj["GFResultInfo"]["bokehAf"]["enable"] = _resultInfo.bokehAf.enable;
  jsonObj["GFResultInfo"]["bokehAf"]["dac"] = _resultInfo.bokehAf.dac;
  jsonObj["GFResultInfo"]["bokehAf"]["conf"] = _resultInfo.bokehAf.conf;
  jsonObj["GFResultInfo"]["bokehAf"]["box0"]["x"] = _resultInfo.bokehAf.box0.x;
  jsonObj["GFResultInfo"]["bokehAf"]["box0"]["y"] = _resultInfo.bokehAf.box0.y;
  jsonObj["GFResultInfo"]["bokehAf"]["box1"]["x"] = _resultInfo.bokehAf.box1.x;
  jsonObj["GFResultInfo"]["bokehAf"]["box1"]["y"] = _resultInfo.bokehAf.box1.y;
  jsonObj["GFResultInfo"]["bokehAf"]["focus_ori"] =
      _resultInfo.bokehAf.focus_ori;
  jsonObj["GFResultInfo"]["bokehAf"]["focus"] = _resultInfo.bokehAf.focus;
  jsonObj["GFResultInfo"]["bokehAf"]["th"] = _resultInfo.bokehAf.th;
  jsonObj["GFResultInfo"]["bokehAf"]["var"] = _resultInfo.bokehAf.var;
  jsonObj["GFResultInfo"]["bokehAf"]["hist"] = _resultInfo.bokehAf.hist;

  // gf2params
  jsonObj["GFResultInfo"]["gf2params"]["bm_en"] = (*_pDVGFParam).bm_en;
  jsonObj["GFResultInfo"]["gf2params"]["bm_focus"] = (*_pDVGFParam).bm_focus;
  jsonObj["GFResultInfo"]["gf2params"]["bm_single_side"] =
      (*_pDVGFParam).bm_single_side;
  jsonObj["GFResultInfo"]["gf2params"]["dm_en1"] = (*_pDVGFParam).dm_en1;
  jsonObj["GFResultInfo"]["gf2params"]["dm_en2"] = (*_pDVGFParam).dm_en2;
  jsonObj["GFResultInfo"]["gf2params"]["dm_gain_bg"] =
      (*_pDVGFParam).dm_gain_bg;
  jsonObj["GFResultInfo"]["gf2params"]["dm_gain_fg"] =
      (*_pDVGFParam).dm_gain_fg;
  jsonObj["GFResultInfo"]["gf2params"]["dm_clear_range"] =
      (*_pDVGFParam).dm_clear_range;
  jsonObj["GFResultInfo"]["gf2params"]["dm_max_blur_bg"] =
      (*_pDVGFParam).dm_max_blur_bg;
  jsonObj["GFResultInfo"]["gf2params"]["dm_max_blur_fg"] =
      (*_pDVGFParam).dm_max_blur_fg;
  jsonObj["GFResultInfo"]["gf2params"]["sbb_en"] = (*_pDVGFParam).sbb_en;
  jsonObj["GFResultInfo"]["gf2params"]["sbb_tap"] = (*_pDVGFParam).sbb_tap;
  jsonObj["GFResultInfo"]["gf2params"]["sbb_min_blur"] =
      (*_pDVGFParam).sbb_min_blur;
  jsonObj["GFResultInfo"]["gf2params"]["iir_en"] = (*_pDVGFParam).iir_en;
  jsonObj["GFResultInfo"]["gf2params"]["iir_reset"] =
      (*_pDVGFParam).iir_reset;
  jsonObj["GFResultInfo"]["gf2params"]["iir_lpf_tap"] =
      (*_pDVGFParam).iir_lpf_tap;
  jsonObj["GFResultInfo"]["gf2params"]["iir_diff_shift"] =
      (*_pDVGFParam).iir_diff_shift;
  jsonObj["GFResultInfo"]["gf2params"]["iir_f2b_th"] =
      (*_pDVGFParam).iir_f2b_th;
  jsonObj["GFResultInfo"]["gf2params"]["iir_chroma_gain"] =
      (*_pDVGFParam).iir_chroma_gain;
  jsonObj["GFResultInfo"]["gf2params"]["conf_edit_en"] =
      (*_pDVGFParam).conf_edit_en;
  jsonObj["GFResultInfo"]["gf2params"]["conf_edit_box_x0"] =
      (*_pDVGFParam).conf_edit_box_x0;
  jsonObj["GFResultInfo"]["gf2params"]["conf_edit_box_y0"] =
      (*_pDVGFParam).conf_edit_box_y0;
  jsonObj["GFResultInfo"]["gf2params"]["conf_edit_box_x1"] =
      (*_pDVGFParam).conf_edit_box_x1;
  jsonObj["GFResultInfo"]["gf2params"]["conf_edit_box_y1"] =
      (*_pDVGFParam).conf_edit_box_y1;
  jsonObj["GFResultInfo"]["gf2params"]["conf_edit_value"] =
      (*_pDVGFParam).conf_edit_value;
  jsonObj["GFResultInfo"]["gf2params"]["jbf_en"] =
      (*_pDVGFParam).jbf_en;
  jsonObj["GFResultInfo"]["gf2params"]["jbf_tap"] =
      (*_pDVGFParam).jbf_tap;
  jsonObj["GFResultInfo"]["gf2params"]["jbf_chroma_gain"] =
      (*_pDVGFParam).jbf_chroma_gain;
  jsonObj["GFResultInfo"]["gf2params"]["trans_en"] = (*_pDVGFParam).trans_en;
  jsonObj["GFResultInfo"]["gf2params"]["trans_gain"] =
      (*_pDVGFParam).trans_gain;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["frame"]["sn"] =
      (*_pDVGFParam).swgf.frame.sn;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["frame"]["id"] =
      (*_pDVGFParam).swgf.frame.id;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["frame_count"] =
      (*_pDVGFParam).swgf.frame_count;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["debug_level"] =
      (*_pDVGFParam).swgf.debug_level;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["log_level"] =
      (*_pDVGFParam).swgf.log_level;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["blur_gain_bg"] =
      (*_pDVGFParam).swgf.blur_gain_bg;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["blur_gain_fg"] =
      (*_pDVGFParam).swgf.blur_gain_fg;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["dof"] =
      (*_pDVGFParam).swgf.dof;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["ds_base"] =
      (*_pDVGFParam).swgf.ds_base;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["bb_tap_aligned"] =
      (*_pDVGFParam).swgf.bb_tap_aligned;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["conf_edit_en"] =
      (*_pDVGFParam).swgf.conf_edit_en;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["iir2_en"] =
      (*_pDVGFParam).swgf.iir2_en;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["dilate_en"] =
      (*_pDVGFParam).swgf.dilate_en;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["dilate_flow"] =
      (*_pDVGFParam).swgf.dilate_flow;
  jsonObj["GFResultInfo"]["gf2params"]["swgf"]["finalLowPass"] =
      (*_pDVGFParam).swgf.finalLowPass;
  std::ostringstream oss;
  for (size_t i = 0; i < DVGF_REG_NUM; i++) {
    oss << (*_pDVGFParam).hwgf[i] << " ";
  }
  jsonObj["GFResultInfo"]["gf2params"]["hwgf"] = oss.str().c_str();

  // object tracking
  jsonObj["GFResultInfo"]["otTrigger"]["trigger"] =
      _resultInfo.otTrigger.trigger;
  jsonObj["GFResultInfo"]["otTrigger"]["box0"]["x"] =
      _resultInfo.otTrigger.box0.x;
  jsonObj["GFResultInfo"]["otTrigger"]["box0"]["y"] =
      _resultInfo.otTrigger.box0.y;
  jsonObj["GFResultInfo"]["otTrigger"]["box1"]["x"] =
      _resultInfo.otTrigger.box1.x;
  jsonObj["GFResultInfo"]["otTrigger"]["box1"]["y"] =
      _resultInfo.otTrigger.box1.y;
  jsonObj["GFResultInfo"]["nvram"] = _resultInfo.nvram;

  std::string s = jsonObj.dump(4);  // set indent of space
  if (_DUMP_DUAL_NDD) {
    nddDump(NSCam::TuningUtils::eModule::kGF_RESULT_INFO, s);
  } else {
    char dumpPath[PATH_MAX];
    genFileName_VSDOF_BUFFER(dumpPath, PATH_MAX, _dumpHint,
                             "GF_RESULT_INFO.json");
    FILE* fp = fopen(dumpPath, "w");
    if (NULL == fp) {
      MY_LOGE("Cannot dump GF result info to %s, error: %s", dumpPath,
              strerror(errno));
      return;
    }

    MY_LOGE_IF(fwrite(s.c_str(), 1, s.length(), fp) == 0, "Write failed");
    MY_LOGE_IF(fflush(fp), "Flush failed");
    MY_LOGE_IF(fclose(fp), "Close failed");
  }
}

};  // namespace StereoHAL
