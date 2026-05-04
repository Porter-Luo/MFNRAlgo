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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#include <memory>
#include <string>
#include <vector>

#include "fw_gyromv_integrator/fw_gyromv_integrator.h"

void FwTsf::IntegrateGyroMV(const uint32_t* va,
                            const uint32_t mv_w,
                            const uint32_t mv_h,
                            float& sum_x_out,
                            float& sum_y_out) {
  // input buffer
  const uint32_t* gyro_mv_in = va;  // size: (32x18)x32 bits
  // input parameter
  int32_t gyro_mv_wd = mv_w, gyro_mv_ht = mv_h;

  // gyro mv map to global (mvx,mvy) value
  int32_t v_str = gyro_mv_ht/8; int32_t v_ofs = gyro_mv_ht/4;
  int32_t h_str = gyro_mv_wd/8; int32_t h_ofs = gyro_mv_wd/4;
  int32_t mvx_sum = 0;
  int32_t mvy_sum = 0;
  int32_t sum_cnt = 0;

  for (int32_t bky = v_str; bky < gyro_mv_ht; bky+=v_ofs) {
    for (int32_t bkx = h_str; bkx < gyro_mv_wd; bkx+=h_ofs) {
      int32_t gyro_idx = bky * gyro_mv_wd + bkx;
      const unsigned char *mv_ptr;
      mv_ptr = reinterpret_cast<const unsigned char*>(gyro_mv_in + gyro_idx);
      // gyro mvx/mvy: s8.7b, defined at P1 output size
      int32_t mvx = (mv_ptr[0] << 8) + mv_ptr[1];
      int32_t mvy = (mv_ptr[2] << 8) + mv_ptr[3];
      if ((mvx & 0x8000) != 0) { mvx = mvx - 0x10000; }
      if ((mvy & 0x8000) != 0) { mvy = mvy - 0x10000; }
      mvx_sum+=mvx;
      mvy_sum+=mvy;
      sum_cnt++;
    }
  }

  // calc average
  int32_t glb_mvx = 0;
  int32_t glb_mvy = 0;
  if (sum_cnt > 0) {
    if (mvx_sum >= 0) {
      glb_mvx = (mvx_sum+8)/sum_cnt;
    } else {
      glb_mvx = (mvx_sum-8)/sum_cnt;
    }
    if (mvy_sum >= 0) {
      glb_mvy = (mvy_sum+8)/sum_cnt;
    } else {
      glb_mvy = (mvy_sum-8)/sum_cnt;
    }
  }

  sum_x_out += static_cast<float>(glb_mvx);
  sum_y_out += static_cast<float>(glb_mvy);
}

void FwTsf::NormalizeMV(const float mv_sum_x,
                          const float mv_sum_y,
                          const uint32_t img_w,
                          const uint32_t img_h,
                          float& mv_x_out,
                          float& mv_y_out) {
  // compare integrate mvx/mvy to xy offset threshold
  int p1_ref_wd = 1440, p1_ref_ht = 1080;
  float itg_glb_mvx_nml = 0; float itg_glb_mvy_nml = 0;

  // divide by orignal 7 bits fractional part
  itg_glb_mvx_nml = mv_sum_x/(1<<7);
  itg_glb_mvy_nml = mv_sum_y/(1<<7);

  // normalize to 1440x1080 resolution
  itg_glb_mvx_nml = itg_glb_mvx_nml*static_cast<float>(p1_ref_wd)/
      static_cast<float>(img_w);
  itg_glb_mvy_nml = itg_glb_mvy_nml*static_cast<float>(p1_ref_ht)/
      static_cast<float>(img_h);

  mv_x_out = itg_glb_mvx_nml;
  mv_y_out = itg_glb_mvy_nml;
}
