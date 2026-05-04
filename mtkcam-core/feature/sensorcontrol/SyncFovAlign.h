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
/* MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef FEATURE_SENSORCONTROL_SYNCFOVALIGN_H_
#define FEATURE_SENSORCONTROL_SYNCFOVALIGN_H_

#include <vector>

#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h"
#include "mtkcam-interfaces/feature/sensorcontrol/ISyncFovMgr.h"

// #define SYNC_FOV_ALIGN_SENSOR_NUM (20)
#define MAX_SLAVE_CAM_NUM (6)
#define REVISION 2021062402

using fov_align_resultT = mtk::hal3a::fov_align_result;

typedef struct {
  uint32_t left;
  uint32_t right;
  uint32_t top;
  uint32_t bottom;
  uint32_t full_width;
  uint32_t full_height;
} fov_align_window;

typedef struct {
  uint32_t sensor_idx;
  int32_t master_mag_num;
  int32_t slave_mag_num;
  fov_align_window master_roi;
  fov_align_window slave_roi;
} fov_align_cust_info;

typedef struct {
  bool en_cust_fov_align;
  uint32_t master_idx;
  uint32_t slave_num;
  fov_align_cust_info cust_info[MAX_SLAVE_CAM_NUM];
} cust_sync_fov_result;

struct sensor_info {
  int32_t sensor_id;
  uint32_t sensor_width;   // sensor width
  uint32_t sensor_height;  // sensor height
  float sensor_opt_FOV;    // sensor optical FOV (degree)
  uint32_t magic_num;      // Magic Number for AAO parsing (request no?)

  // custom ROI region
  // int32_t cus_ROI_x_left;
  // int32_t cus_ROI_x_right;
  // int32_t cus_ROI_y_upper;
  // int32_t cus_ROI_y_lower;
};

struct fov_align_input {
  int32_t masterId;
  bool bUseCusROI;  // Is 3rd Party FOV Alignment
  float zoom_ratio;

  // AF master ROI input
  uint32_t af_master_ROI_LTx;
  uint32_t af_master_ROI_LTy;
  uint32_t af_master_ROI_RDx;
  uint32_t af_master_ROI_RDy;

  // AF information (global)
  float af_distance;  // (1/distance), for disparity shift
                      // (MTK_LENS_FOCUS_DISTANCE)

  std::vector<sensor_info> sensorInfo;

  cust_sync_fov_result cust_fov;
};

#ifdef SYNC_FOV_FUNC
void sync_fov_alignment(fov_align_input* input_data,
                        fov_align_resultT* output_data);
#endif

#endif  // FEATURE_SENSORCONTROL_SYNCFOVALIGN_H_
