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

/********************************************************************************************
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
#define LOG_TAG "fov_align"

#include "SyncFovAlign.h"
#include <utils/calibration/CalibrationProvider.h>

// Utility
#include <aaa/aaahal/source/Hal3A/utils/property_utils.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#define FOVALIGN_FUNC_REVISION 2021070601

#define ZOOM_RATIO_UNIT 32;

using fov_align_resultT = mtk::hal3a::fov_align_result;

CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT);

#define FOVALIGN_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define FOVALIGN_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)

#define FOVALIGN_LOG(fmt, arg...)                                   \
  do {                                                             \
      CAM_ULOGD(NSCam::Utils::ULog::MOD_PHASED_OUT, fmt, ##arg); \
  } while (0)

int32_t div_round(int32_t const x, int32_t const y) {
    return ((y == 0) ? (0) : (((x < 0) ^ (y < 0)) ?
             ((x - (y / 2)) / y) : ((x + (y / 2)) / y)));
}

int32_t clamp(int32_t const x, int32_t const a, int32_t const b) {
    int32_t max = (a > b) ? (a) : (b);
    int32_t min = (a > b) ? (b) : (a);

    return (((x) > (max)) ? (max) : (((x) < (min)) ? (min) : (x)));
}

int32_t interpolate(int32_t const x, int32_t const x0, int32_t const x1,
                     int32_t const y0, int32_t const y1) {
    int32_t final_y;
    int32_t curr_x = clamp(x, x0, x1);

    if ((x0 == x1) || (y0 == y1) || (curr_x == x0)) {
        final_y = y0;
    } else if (curr_x == x1) {
        final_y = y1;
    } else {
        final_y = y0 + div_round((curr_x - x0) * (y1 - y0), (x1 - x0));
    }
    return final_y;
}
int32_t interpol_roishift(int32_t const x, int32_t const x0, int32_t const x1,
                     int32_t const y0, int32_t const y1) {
  int32_t final_y;
  if (y0 * y1 < 0) {  // y input cannot be neg & postive at the same time.
      final_y = 0;
  } else if ((x0 == x1) || (y0 == y1) || (x == x0)) {
      final_y = y0;
  } else if (x == x1) {
      final_y = y1;
  } else {
      final_y = y0 + div_round((x - x0) * (y1 - y0), (x1 - x0));
      if ((y1 * final_y) < 0) {
          final_y = 0;
      }
  }
  return final_y;
}
void fov_alignment_algo(fov_align_input* input_info,
                             sensor_info* master_sensorinfo,
                             sensor_info* slave_sensorinfo,
                             fov_align_resultT* output_info) {
  // Master Info
  uint32_t master_idx = input_info->masterId;

  uint32_t raw_width_m  = master_sensorinfo->sensor_width;
  uint32_t raw_height_m = master_sensorinfo->sensor_height;
  float opt_fov_m       = master_sensorinfo->sensor_opt_FOV;

  // Slave Info
  uint32_t slave_idx    = slave_sensorinfo->sensor_id;
  uint32_t raw_width_s  = slave_sensorinfo->sensor_width;;
  uint32_t raw_height_s = slave_sensorinfo->sensor_height;
  float opt_fov_s    = slave_sensorinfo->sensor_opt_FOV;

  FOVALIGN_LOG("[%s] MasterID(%d), W/H/FOV=%d/%d/%f", __FUNCTION__,
    master_idx, raw_width_m, raw_height_m, opt_fov_m);
  FOVALIGN_LOG("[%s] SlaveID(%d), W/H/FOV=%d/%d/%f", __FUNCTION__,
    slave_idx, raw_width_s, raw_height_s, opt_fov_s);

  // AF position
  // input distance = 1/distance(Meter)  from af getfocusdistance
  // set to 100distance(meter) domain integer
  uint32_t af_dist = (uint32_t)(input_info->af_distance*100.0);

  // Read FOV Calibration Parameter
  mtk::hal3a::sat_fov_align_param param = {};
  NSCam::getSatFovAlignParam(&param);

  // AF Dist & FOV ratio
  uint32_t af_dist_thr_master_low =
                     param.cali_info[master_idx].dist_thr.thr_l;
  uint32_t af_dist_thr_master_high =
                     param.cali_info[master_idx].dist_thr.thr_h;
  uint32_t fov_ratio_master_low =
                     param.cali_info[master_idx].fov_ratio.thr_l;
  uint32_t fov_ratio_master_high =
                     param.cali_info[master_idx].fov_ratio.thr_h;

  uint32_t af_dist_thr_slave_low =
                     param.cali_info[slave_idx].dist_thr.thr_l;
  uint32_t af_dist_thr_slave_high =
                     param.cali_info[slave_idx].dist_thr.thr_h;
  uint32_t fov_ratio_slave_low =
                     param.cali_info[slave_idx].fov_ratio.thr_l;
  uint32_t fov_ratio_slave_high =
                     param.cali_info[slave_idx].fov_ratio.thr_h;

  uint32_t fov_ratio_master = ZOOM_RATIO_UNIT;
  uint32_t fov_ratio_slave = ZOOM_RATIO_UNIT;

  uint32_t crop_width, crop_height;

  FOVALIGN_LOG("[%s] MasterID(%d), FOV param=%d/%d/%d/%d", __FUNCTION__,
    master_idx, af_dist_thr_master_low, af_dist_thr_master_high,
    fov_ratio_master_low, fov_ratio_master_high);
  FOVALIGN_LOG("[%s] SlaveID(%d), FOV param=%d/%d/%d/%d", __FUNCTION__,
    slave_idx, af_dist_thr_slave_low, af_dist_thr_slave_high,
    fov_ratio_slave_low, fov_ratio_slave_high);

  //******************************************************************************
  //
  //  FOV alignment algo
  //
  //******************************************************************************

  // FOV alignment algo start
  if ( (af_dist_thr_master_low != 0) && (af_dist_thr_master_high != 0) &&
       (fov_ratio_master_low != 0) && (fov_ratio_master_high != 0) &&
       (af_dist_thr_slave_low != 0) && (af_dist_thr_slave_high != 0) &&
       (fov_ratio_slave_low != 0) && (fov_ratio_slave_high != 0) ) {
    // transfer distance param  to 100/distance(meter) domain integer
    af_dist_thr_master_low = 10000 / af_dist_thr_master_low;
    af_dist_thr_master_high = 10000 / af_dist_thr_master_high;
    af_dist_thr_slave_low = 10000 / af_dist_thr_slave_low;
    af_dist_thr_slave_high = 10000 / af_dist_thr_slave_high;

    fov_ratio_master = interpolate(af_dist, af_dist_thr_master_low,
      af_dist_thr_master_high, fov_ratio_master_low, fov_ratio_master_high);
    fov_ratio_slave = interpolate(af_dist, af_dist_thr_slave_low,
      af_dist_thr_slave_high, fov_ratio_slave_low, fov_ratio_slave_high);

    FOVALIGN_LOG("[%s] AF Dist(%d), FOV Ratio M/S(%d/%d)", __FUNCTION__,
      af_dist, fov_ratio_master, fov_ratio_slave);
  } else {
    // print error log //
  }

  // Calculate FOV Alignment coordinate
  if ( fov_ratio_master < fov_ratio_slave ) {
    // e.g. Master=Wide, Slave=Tele
    crop_width  = (raw_width_m * fov_ratio_master / fov_ratio_slave);
    crop_height = (raw_height_m * fov_ratio_master / fov_ratio_slave);

    // Master's window needs cropping
    output_info->master_PV_left = div_round((raw_width_m - crop_width), 2);
    output_info->master_PV_top  = div_round((raw_height_m- crop_height), 2);
    output_info->master_PV_right =
                 output_info->master_PV_left + crop_width - 1;
    output_info->master_PV_bottom =
                 output_info->master_PV_top + crop_height - 1;

    output_info->slave_PV_left = 0;
    output_info->slave_PV_top = 0;
    output_info->slave_PV_right = raw_width_s - 1;
    output_info->slave_PV_bottom = raw_height_s - 1;
  } else if ( fov_ratio_master > fov_ratio_slave ) {
    // e.g. Master=Tele, Slave=Wide
    crop_width  = (raw_width_s * fov_ratio_slave / fov_ratio_master);
    crop_height = (raw_height_s * fov_ratio_slave / fov_ratio_master);

    // Slave's window needs cropping
    output_info->master_PV_left = 0;
    output_info->master_PV_top = 0;
    output_info->master_PV_right = raw_width_m - 1;
    output_info->master_PV_bottom = raw_height_m - 1;

    output_info->slave_PV_left = div_round((raw_width_s - crop_width), 2);
    output_info->slave_PV_top  = div_round((raw_height_s- crop_height), 2);
    output_info->slave_PV_right =
                 output_info->slave_PV_left + crop_width - 1;
    output_info->slave_PV_bottom =
                 output_info->slave_PV_top + crop_height - 1;
  } else {
    output_info->master_PV_left = 0;
    output_info->master_PV_top = 0;
    output_info->master_PV_right = raw_width_m - 1;
    output_info->master_PV_bottom = raw_height_m - 1;

    output_info->slave_PV_left = 0;
    output_info->slave_PV_top = 0;
    output_info->slave_PV_right = raw_width_s - 1;
    output_info->slave_PV_bottom = raw_height_s - 1;
  }

  output_info->master_idx = master_idx;
  output_info->slave_idx = slave_idx;

  output_info->master_sensor_width = raw_width_m;
  output_info->master_sensor_height = raw_height_m;

  output_info->slave_sensor_width = raw_width_s;
  output_info->slave_sensor_height = raw_height_s;

  FOVALIGN_LOG("[%s] Master(%d), FOV align result=%d/%d/%d/%d", __FUNCTION__,
    master_idx, output_info->master_PV_left, output_info->master_PV_top,
    output_info->master_PV_right, output_info->master_PV_bottom);
  FOVALIGN_LOG("[%s] Slave(%d), FOV align result=%d/%d/%d/%d", __FUNCTION__,
    slave_idx, output_info->slave_PV_left, output_info->slave_PV_top,
    output_info->slave_PV_right, output_info->slave_PV_bottom);
  // FOV alignment algo end

//******************************************************************************
//
//  ROI alignment algo
//
//******************************************************************************
  // ROI alignment algo start
  int32_t left_in   = (int32_t)input_info->af_master_ROI_LTx;
  int32_t top_in    = (int32_t)input_info->af_master_ROI_LTy;
  int32_t right_in  = (int32_t)input_info->af_master_ROI_RDx;
  int32_t bottom_in = (int32_t)input_info->af_master_ROI_RDy;
  int32_t fov_in_m  = (int32_t)opt_fov_m;
  int32_t fov_in_s  = (int32_t)opt_fov_s;
  int32_t width_m   = (int32_t)raw_width_m;
  int32_t heigh_m   = (int32_t)raw_height_m;
  int32_t width_s   = (int32_t)raw_width_s;
  int32_t heigh_s   = (int32_t)raw_height_s;

  int32_t para_dist_l =
          param.cali_shift[master_idx][slave_idx].dist_thr.thr_l;
  int32_t para_shx_l  =
          param.cali_shift[master_idx][slave_idx].dispa_shiftx.thr_l;
  int32_t para_shy_l  =
          param.cali_shift[master_idx][slave_idx].dispa_shifty.thr_l;
  int32_t para_zr_l   =
          param.cali_shift[master_idx][slave_idx].dispa_zoomrat.thr_l;
  int32_t para_dist_h =
          param.cali_shift[master_idx][slave_idx].dist_thr.thr_h;
  int32_t para_shx_h  =
          param.cali_shift[master_idx][slave_idx].dispa_shiftx.thr_h;
  int32_t para_shy_h  =
          param.cali_shift[master_idx][slave_idx].dispa_shifty.thr_h;
  int32_t para_zr_h  =
          param.cali_shift[master_idx][slave_idx].dispa_zoomrat.thr_h;
  int32_t shiftx  = interpolate(af_dist, para_dist_l, para_dist_h,
                                    para_shx_l, para_shx_h);
  int32_t shifty  = interpolate(af_dist, para_dist_l, para_dist_h,
                                    para_shy_l, para_shy_h);
  int32_t hw_zrat = interpolate(af_dist, para_dist_l, para_dist_h,
                                    para_zr_l, para_zr_h);

  FOVALIGN_LOG("[%s][AFROIalign]in_rlbt=%d/%d/%d/%d,fov/dev=%d/%d/%d/%d,"
    "para_dxyz l=%d/%d/%d/%d, h=%d/%d/%d/%d,",
    __FUNCTION__,
    right_in, left_in, bottom_in, top_in,
    fov_in_m, fov_in_s, master_idx, slave_idx,
    para_dist_l, para_shx_l, para_shy_l, para_zr_l,
    para_dist_h, para_shx_h, para_shy_h, para_zr_h);

  if ((para_dist_l*para_dist_h*right_in*bottom_in) != 0) {
      // have parameter case
      para_dist_l = 10000 / para_dist_l;
      para_dist_h = 10000 / para_dist_h;
      if (af_dist > 10) {
          shiftx = interpol_roishift(af_dist, para_dist_l,
                                     para_dist_h, para_shx_l, para_shx_h);
          shifty = interpol_roishift(af_dist, para_dist_l,
                                     para_dist_h, para_shy_l, para_shy_h);
      }
      hw_zrat = interpolate(af_dist, para_dist_l, para_dist_h,
                            para_zr_l, para_zr_h);

      if (width_m <16) width_m = 16;
      if (width_s <16) width_s = 16;
      if (heigh_m <16) heigh_m = 16;
      if (heigh_s <16) heigh_s = 16;

      right_in  = clamp(right_in, 16, width_m);
      left_in   = clamp(left_in, 0, right_in);
      bottom_in = clamp(bottom_in, 16, heigh_m);
      top_in    = clamp(top_in, 0, bottom_in);

      shiftx = clamp(shiftx, (-1)*width_s/5, width_s / 5);
      shifty = clamp(shifty, (-1)*heigh_s/5, heigh_s / 5);
      left_in   +=shiftx;
      right_in  +=shiftx;
      top_in    +=shifty;
      bottom_in +=shifty;

      // int32_t hw_zrat    = (fov_in_m * 1000 + fov_in_s/2 )/ fov_in_s;
      int32_t roical_p1w =  width_s  *(1000-hw_zrat);
      int32_t roical_p1h =  heigh_s  *(1000-hw_zrat);
      int32_t roical_p2w = (width_s  *hw_zrat + width_m/2)/width_m;
      int32_t roical_p2h = (heigh_s  *hw_zrat + heigh_m/2)/heigh_m;
      int32_t left_cal   = (roical_p1w/2 + left_in   *roical_p2w)/1000;
      int32_t right_cal  = (roical_p1w/2 + right_in  *roical_p2w)/1000;
      int32_t top_cal    = (roical_p1h/2 + top_in    *roical_p2h)/1000;
      int32_t bottom_cal = (roical_p1h/2 + bottom_in *roical_p2h)/1000;

      right_cal  = clamp(right_cal, 0, width_s);
      left_cal   = clamp(left_cal,  0, right_cal);
      bottom_cal = clamp(bottom_cal, 0, heigh_s);
      top_cal    = clamp(top_cal,   0, bottom_cal);
      output_info->ROI_left   = (uint32_t)left_cal;
      output_info->ROI_right  = (uint32_t)right_cal;
      output_info->ROI_top    = (uint32_t)top_cal;
      output_info->ROI_bottom = (uint32_t)bottom_cal;
  } else {
      // No parameter case
      output_info->ROI_left   = (uint32_t)clamp(left_in,  0, right_in);
      output_info->ROI_right  = (uint32_t)clamp(right_in, 0, width_s);
      output_info->ROI_top    = (uint32_t)clamp(top_in,   0, bottom_in);
      output_info->ROI_bottom = (uint32_t)clamp(bottom_in, 0, heigh_s);
  }
  FOVALIGN_LOG("[%s][AFROIalign]result, rlbt=%d/%d/%d/%d", __FUNCTION__,
    output_info->ROI_right,
    output_info->ROI_left,
    output_info->ROI_bottom,
    output_info->ROI_top);
  // ROI alignment algo end
}

void sync_fov_alignment(fov_align_input* input_data,
                              fov_align_resultT* output_data) {
  fov_align_input* input = input_data;
  fov_align_resultT* output = output_data;

  sensor_info master_sensor_info;
  bool Ret = false;
  bool Ret_slave = false;

  for (uint32_t i = 0; i < input->sensorInfo.size(); i++) {
    sensor_info local_sensor_info = input->sensorInfo[i];
    uint32_t local_sensor_idx = local_sensor_info.sensor_id;
    if (local_sensor_idx == input->masterId) {
      master_sensor_info = local_sensor_info;
      Ret = true;
      break;
    }
  }

  if (Ret != false) {
    for (uint32_t i = 0; i < input->sensorInfo.size(); i++) {
      sensor_info local_sensor_info = input->sensorInfo[i];
      uint32_t local_sensor_idx = local_sensor_info.sensor_id;
      if (local_sensor_idx != input->masterId) {
        fov_alignment_algo(input, &master_sensor_info,
                           &local_sensor_info, output);
        Ret_slave = true;
      }
    }
    if (Ret_slave != true) {
        FOVALIGN_LOGE("[%s] Error! No Slave data", __FUNCTION__);
    }
  } else {
    // Error! can't find master sensor info
    FOVALIGN_LOGE("[%s] Error! No Master data", __FUNCTION__);
  }
}


