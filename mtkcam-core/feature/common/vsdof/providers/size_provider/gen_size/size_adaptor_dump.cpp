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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
#define LOG_TAG "StereoSizeProvider/GenSizeAdaptor"

#include <GenSize.h>

#include <chrono>
#include <fstream>
#include <sstream>
#include <string>

#include "mtkcam-interfaces/utils/json/MtkcamJSONData.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "internal/stereo_size_provider_imp.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

void StereoSizeProviderImp::__dumpSizeQueryTemplate(
    const int32_t featureMode,
    const StereoHAL::ENUM_STEREO_SCENARIO scenario,
    const float basePreviewCropRatio,
    const STEREO_KERNEL_GEN_SIZE_INIT_IN_STRUCT& in,
    const STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT& out) const {
  if (!__DUMP_ENABLED) {
    return;
  }
  // 5 is 1st level entry count
  MtkcamJSONData json(VALUE_TYPE_OBJECT);
  json.reserve(5);

  /**************************************************************************/
  /* Key                                                                    */
  /**************************************************************************/
  json["FeatureMode"]                       = featureMode;
  json["Scenario"]                          = scenario;
  json["Base Preview Crop Ratio"]           = basePreviewCropRatio;

  /**************************************************************************/
  /* Input                                                                  */
  /**************************************************************************/
  json["Input"]["ai_depth_enable"]          = in.ai_depth_enable;
  json["Input"]["ai_depth_temporal_enable"] = in.ai_depth_temporal_enable;
  json["Input"]["rrz_output_main_w"]        = in.rrz_output_main_w;
  json["Input"]["rrz_output_main_h"]        = in.rrz_output_main_h;
  json["Input"]["p1_fe_main_w"]             = in.p1_fe_main_w;
  json["Input"]["p1_fe_main_h"]             = in.p1_fe_main_h;
  json["Input"]["dpe_w"]                    = in.dpe_w;
  json["Input"]["dpe_h"]                    = in.dpe_h;
  json["Input"]["dpe_w_rot "]               = in.dpe_w_rot;
  json["Input"]["dpe_h_rot "]               = in.dpe_h_rot;
  json["Input"]["ai_tracking_w "]           = in.ai_tracking_w;
  json["Input"]["ai_tracking_h "]           = in.ai_tracking_h;
  json["Input"]["module_layout "]           = in.module_layout;
  json["Input"]["enable_gpu"]               = in.enable_gpu;
  json["Input"]["only_crop_ratio"]          = in.only_crop_ratio;
  json["Input"]["module_angle"]             = in.module_angle;
  json["Input"]["flow_rotate_type"]         = in.flow_rotate_type;
  json["Input"]["module_variation"]         = in.module_variation;
  json["Input"]["focal_length"]             = in.focal_length;
  json["Input"]["baseline"]                 = in.baseline;
  json["Input"]["cell_size"]                = in.cell_size;
  json["Input"]["dpe_cand_num"]             = in.dpe_cand_num;
  json["Input"]["dpe_dv_lsb_sft"]           = in.dpe_dv_lsb_sft;
  /**************************************************************************/
  /* Alignment                                                              */
  /**************************************************************************/
  json["Input"]["align_wpe_in_w"]           = in.align_wpe_in_w;
  json["Input"]["align_wpe_out_w"]          = in.align_wpe_out_w;
  json["Input"]["align_dpe_in_w"]           = in.align_dpe_in_w;
  json["Input"]["align_dpe_out_w"]          = in.align_dpe_out_w;
  json["Input"]["align_ai_depth_in_w"]      = in.align_ai_depth_in_w;
  json["Input"]["align_ai_depth_in_h"]      = in.align_ai_depth_in_h;
  json["Input"]["align_gpu_in_w"]           = in.align_gpu_in_w;
  json["Input"]["align_gpu_in_h"]           = in.align_gpu_in_h;
  json["Input"]["align_fe_in_w"]            = in.align_fe_in_w;
  json["Input"]["align_fe_in_h"]            = in.align_fe_in_h;
  /**************************************************************************/
  /* Sensor Input                                                           */
  /**************************************************************************/
  const auto& s_m = in.sensor_main;
  json["Input"]["sensor_main"]["fov_w"]              = s_m.fov_w;
  json["Input"]["sensor_main"]["fov_h"]              = s_m.fov_h;
  json["Input"]["sensor_main"]["pixel_array_width"]  = s_m.pixel_array_width;
  json["Input"]["sensor_main"]["pixel_array_height"] = s_m.pixel_array_height;
  json["Input"]["sensor_main"]["sensor_offset_x0"]   = s_m.sensor_offset_x0;
  json["Input"]["sensor_main"]["sensor_offset_y0"]   = s_m.sensor_offset_y0;
  json["Input"]["sensor_main"]["sensor_size_w0"]     = s_m.sensor_size_w0;
  json["Input"]["sensor_main"]["sensor_size_h0"]     = s_m.sensor_size_h0;
  json["Input"]["sensor_main"]["sensor_scale_w"]     = s_m.sensor_scale_w;
  json["Input"]["sensor_main"]["sensor_scale_h"]     = s_m.sensor_scale_h;
  json["Input"]["sensor_main"]["sensor_offset_x1"]   = s_m.sensor_offset_x1;
  json["Input"]["sensor_main"]["sensor_offset_y1"]   = s_m.sensor_offset_y1;
  json["Input"]["sensor_main"]["tg_offset_x"]        = s_m.tg_offset_x;
  json["Input"]["sensor_main"]["tg_offset_y"]        = s_m.tg_offset_y;
  json["Input"]["sensor_main"]["mode_2px_en"]        = s_m.mode_2px_en;
  json["Input"]["sensor_main"]["isOISon"]            = s_m.isOISon;
  json["Input"]["sensor_main"]["oisWidth"]           = s_m.oisWidth;
  json["Input"]["sensor_main"]["oisHeight"]          = s_m.oisHeight;
  //
  const auto& s_a = in.sensor_auxi;
  json["Input"]["sensor_auxi"]["fov_w"]              = s_a.fov_w;
  json["Input"]["sensor_auxi"]["fov_h"]              = s_a.fov_h;
  json["Input"]["sensor_auxi"]["pixel_array_width"]  = s_a.pixel_array_width;
  json["Input"]["sensor_auxi"]["pixel_array_height"] = s_a.pixel_array_height;
  json["Input"]["sensor_auxi"]["sensor_offset_x0"]   = s_a.sensor_offset_x0;
  json["Input"]["sensor_auxi"]["sensor_offset_y0"]   = s_a.sensor_offset_y0;
  json["Input"]["sensor_auxi"]["sensor_size_w0"]     = s_a.sensor_size_w0;
  json["Input"]["sensor_auxi"]["sensor_size_h0"]     = s_a.sensor_size_h0;
  json["Input"]["sensor_auxi"]["sensor_scale_w"]     = s_a.sensor_scale_w;
  json["Input"]["sensor_auxi"]["sensor_scale_h"]     = s_a.sensor_scale_h;
  json["Input"]["sensor_auxi"]["sensor_offset_x1"]   = s_a.sensor_offset_x1;
  json["Input"]["sensor_auxi"]["sensor_offset_y1"]   = s_a.sensor_offset_y1;
  json["Input"]["sensor_auxi"]["tg_offset_x"]        = s_a.tg_offset_x;
  json["Input"]["sensor_auxi"]["tg_offset_y"]        = s_a.tg_offset_y;
  json["Input"]["sensor_auxi"]["mode_2px_en"]        = s_a.mode_2px_en;
  json["Input"]["sensor_auxi"]["isOISon"]            = s_a.isOISon;
  json["Input"]["sensor_auxi"]["oisWidth"]           = s_a.oisWidth;
  json["Input"]["sensor_auxi"]["oisHeight"]          = s_a.oisHeight;
  /**************************************************************************/
  /* Output                                                                 */
  /**************************************************************************/
  json["Output"]["zoom_constraint"]          = out.zoom_constraint;
  json["Output"]["slanted_en"]               = out.slanted_en;
  //
  json["Output"]["main"]["zoom_maximum"]     = out.main.zoom_maximum;
  json["Output"]["main"]["rect_in_w"]        = out.main.rect_in_w;
  json["Output"]["main"]["rect_in_h"]        = out.main.rect_in_h;
  //
  json["Output"]["main"]["wpe_grid_w"]       = out.main.wpe_grid_w;
  json["Output"]["main"]["wpe_grid_h"]       = out.main.wpe_grid_h;
  //
  json["Output"]["main"]["rrz"]["in_w"]      = out.main.rrz.in_w;
  json["Output"]["main"]["rrz"]["in_h"]      = out.main.rrz.in_h;
  json["Output"]["main"]["rrz"]["offset_x"]  = out.main.rrz.offset_x;
  json["Output"]["main"]["rrz"]["offset_y"]  = out.main.rrz.offset_y;
  json["Output"]["main"]["rrz"]["usage_w"]   = out.main.rrz.usage_w;
  json["Output"]["main"]["rrz"]["usage_h"]   = out.main.rrz.usage_h;
  json["Output"]["main"]["rrz"]["out_w"]     = out.main.rrz.out_w;
  json["Output"]["main"]["rrz"]["out_h"]     = out.main.rrz.out_h;
  //
  json["Output"]["main"]["p1"]["depth_w"]    = out.main.p1.depth_w;
  json["Output"]["main"]["p1"]["depth_h"]    = out.main.p1.depth_h;
  json["Output"]["main"]["p1"]["fe_w"]       = out.main.p1.fe_w;
  json["Output"]["main"]["p1"]["fe_h"]       = out.main.p1.fe_h;
  //
  json["Output"]["main"]["fe_b"]["grid_w"]   = out.main.fe_b.grid_w;
  json["Output"]["main"]["fe_b"]["grid_h"]   = out.main.fe_b.grid_h;
  json["Output"]["main"]["fe_b"]["in_w"]     = out.main.fe_b.in_w;
  json["Output"]["main"]["fe_b"]["in_h"]     = out.main.fe_b.in_h;
  json["Output"]["main"]["fe_b"]["offset_x"] = out.main.fe_b.offset_x;
  json["Output"]["main"]["fe_b"]["offset_y"] = out.main.fe_b.offset_y;
  json["Output"]["main"]["fe_b"]["usage_w"]  = out.main.fe_b.usage_w;
  json["Output"]["main"]["fe_b"]["usage_h"]  = out.main.fe_b.usage_h;
  json["Output"]["main"]["fe_b"]["rot_w"]    = out.main.fe_b.rot_w;
  json["Output"]["main"]["fe_b"]["rot_h"]    = out.main.fe_b.rot_h;
  //
  json["Output"]["main"]["fe_c"]["in_w"]     = out.main.fe_c.in_w;
  json["Output"]["main"]["fe_c"]["in_h"]     = out.main.fe_c.in_h;
  json["Output"]["main"]["fe_c"]["offset_x"] = out.main.fe_c.offset_x;
  json["Output"]["main"]["fe_c"]["offset_y"] = out.main.fe_c.offset_y;
  json["Output"]["main"]["fe_c"]["usage_w"]  = out.main.fe_c.usage_w;
  json["Output"]["main"]["fe_c"]["usage_h"]  = out.main.fe_c.usage_h;
  json["Output"]["main"]["fe_c"]["rot_w"]    = out.main.fe_c.rot_w;
  json["Output"]["main"]["fe_c"]["rot_h"]    = out.main.fe_c.rot_h;
  //
  json["Output"]["auxi"]["zoom_maximum"]     = out.auxi.zoom_maximum;
  json["Output"]["auxi"]["rect_in_w"]        = out.auxi.rect_in_w;
  json["Output"]["auxi"]["rect_in_h"]        = out.auxi.rect_in_h;
  //
  json["Output"]["auxi"]["wpe_grid_w"]       = out.auxi.wpe_grid_w;
  json["Output"]["auxi"]["wpe_grid_h"]       = out.auxi.wpe_grid_h;
  //
  json["Output"]["auxi"]["rrz"]["in_w"]      = out.auxi.rrz.in_w;
  json["Output"]["auxi"]["rrz"]["in_h"]      = out.auxi.rrz.in_h;
  json["Output"]["auxi"]["rrz"]["offset_x"]  = out.auxi.rrz.offset_x;
  json["Output"]["auxi"]["rrz"]["offset_y"]  = out.auxi.rrz.offset_y;
  json["Output"]["auxi"]["rrz"]["usage_w"]   = out.auxi.rrz.usage_w;
  json["Output"]["auxi"]["rrz"]["usage_h"]   = out.auxi.rrz.usage_h;
  json["Output"]["auxi"]["rrz"]["out_w"]     = out.auxi.rrz.out_w;
  json["Output"]["auxi"]["rrz"]["out_h"]     = out.auxi.rrz.out_h;
  //
  json["Output"]["auxi"]["p1"]["depth_w"]    = out.auxi.p1.depth_w;
  json["Output"]["auxi"]["p1"]["depth_h"]    = out.auxi.p1.depth_h;
  json["Output"]["auxi"]["p1"]["fe_w"]       = out.auxi.p1.fe_w;
  json["Output"]["auxi"]["p1"]["fe_h"]       = out.auxi.p1.fe_h;
  //
  json["Output"]["auxi"]["fe_b"]["grid_w"]   = out.auxi.fe_b.grid_w;
  json["Output"]["auxi"]["fe_b"]["grid_h"]   = out.auxi.fe_b.grid_h;
  json["Output"]["auxi"]["fe_b"]["in_w"]     = out.auxi.fe_b.in_w;
  json["Output"]["auxi"]["fe_b"]["in_h"]     = out.auxi.fe_b.in_h;
  json["Output"]["auxi"]["fe_b"]["offset_x"] = out.auxi.fe_b.offset_x;
  json["Output"]["auxi"]["fe_b"]["offset_y"] = out.auxi.fe_b.offset_y;
  json["Output"]["auxi"]["fe_b"]["usage_w"]  = out.auxi.fe_b.usage_w;
  json["Output"]["auxi"]["fe_b"]["usage_h"]  = out.auxi.fe_b.usage_h;
  json["Output"]["auxi"]["fe_b"]["rot_w"]    = out.auxi.fe_b.rot_w;
  json["Output"]["auxi"]["fe_b"]["rot_h"]    = out.auxi.fe_b.rot_h;
  //
  json["Output"]["auxi"]["fe_c"]["in_w"]     = out.auxi.fe_c.in_w;
  json["Output"]["auxi"]["fe_c"]["in_h"]     = out.auxi.fe_c.in_h;
  json["Output"]["auxi"]["fe_c"]["offset_x"] = out.auxi.fe_c.offset_x;
  json["Output"]["auxi"]["fe_c"]["offset_y"] = out.auxi.fe_c.offset_y;
  json["Output"]["auxi"]["fe_c"]["usage_w"]  = out.auxi.fe_c.usage_w;
  json["Output"]["auxi"]["fe_c"]["usage_h"]  = out.auxi.fe_c.usage_h;
  json["Output"]["auxi"]["fe_c"]["rot_w"]    = out.auxi.fe_c.rot_w;
  json["Output"]["auxi"]["fe_c"]["rot_h"]    = out.auxi.fe_c.rot_h;
  //
  json["Output"]["dpe"]["dpe_frm_w"]         = out.dpe.dpe_frm_w;
  json["Output"]["dpe"]["dpe_frm_h"]         = out.dpe.dpe_frm_h;
  json["Output"]["dpe"]["dpe_noc_w"]         = out.dpe.dpe_noc_w;
  json["Output"]["dpe"]["dpe_noc_h"]         = out.dpe.dpe_noc_h;
  json["Output"]["dpe"]["dpe_noc_w_no_rot"]  = out.dpe.dpe_noc_w_no_rot;
  json["Output"]["dpe"]["dpe_noc_h_no_rot"]  = out.dpe.dpe_noc_h_no_rot;
  json["Output"]["dpe"]["dpe_noc_buf_w"]     = out.dpe.dpe_noc_buf_w;
  json["Output"]["dpe"]["dpe_noc_buf_h"]     = out.dpe.dpe_noc_buf_h;
  json["Output"]["dpe"]["dpe_dv_w"]          = out.dpe.dpe_dv_w;
  json["Output"]["dpe"]["dpe_dv_h"]          = out.dpe.dpe_dv_h;
  json["Output"]["dpe"]["dpe_dv_buf_w"]      = out.dpe.dpe_dv_buf_w;
  json["Output"]["dpe"]["dpe_dv_buf_h"]      = out.dpe.dpe_dv_buf_h;
  json["Output"]["dpe"]["dpe_padding"]       = out.dpe.dpe_padding;

  // dump to file
  std::ostringstream fileName;
  {
    const auto timeStamp =
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::high_resolution_clock::now().time_since_epoch()).count();
    std::string str = json.dump(4);
    char path[1024];
    int res = snprintf(path, sizeof(path),
                       "/data/vendor/camera_dump/"
                       "%llu_%s_GEN_SIZE_INIT-%f(%.2fX)_FEATURE-%d_"
                       "RRZ-%dx%d_DPE-%dx%d.json",
                       static_cast<uint64_t>(timeStamp),
                       toStereoScenarioStr(scenario).c_str(),
                       basePreviewCropRatio,
                       1 / basePreviewCropRatio, featureMode,
                       in.rrz_output_main_w, in.rrz_output_main_h,
                       in.dpe_w, in.dpe_h);
    std::ofstream of(path);
    of << str;
  }
}
