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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_LCENR_LCENR_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_LCENR_LCENR_H_


inline void lcenr_srz_settings(int rrz_in_wd,
                               int rrz_in_ht,
                               int rrz_out_wd,
                               int rrz_out_ht,
                               int rrz_xoff,
                               int rrz_yoff,
                               int rrz_crop_in_wd,
                               int rrz_crop_in_ht,
                               int lce_full_slm_wd,
                               int lce_full_slm_ht,
                               unsigned int& srz_in_wd,
                               unsigned int& srz_in_ht,
                               uint64_t& srz_in_crop_wd,
                               uint64_t& srz_in_crop_ht,
                               unsigned int& srz_out_wd,
                               unsigned int& srz_out_ht,
                               unsigned int& srz_crop_x,
                               unsigned int& srz_crop_y,
                               unsigned int& srz_crop_floatx,
                               unsigned int& srz_crop_floaty) {
  rrz_in_wd = rrz_in_wd ? rrz_in_wd : 1;
  rrz_in_ht = rrz_in_ht ? rrz_in_ht : 1;
  srz_in_wd = lce_full_slm_wd;
  srz_in_ht = lce_full_slm_ht;
  srz_in_crop_wd =
      (lce_full_slm_wd * rrz_crop_in_wd + (rrz_in_wd >> 1)) / rrz_in_wd;
  srz_in_crop_ht =
      (lce_full_slm_ht * rrz_crop_in_ht + (rrz_in_ht >> 1)) / rrz_in_ht;
  srz_out_wd = rrz_out_wd;
  srz_out_ht = rrz_out_ht;
  // Calculate int offset and float offset.
  uint64_t tmp_x = ((uint64_t)rrz_xoff * lce_full_slm_wd);
  uint64_t tmp_y = ((uint64_t)rrz_yoff * lce_full_slm_ht);
  uint64_t tmp_crop_x =
      ((tmp_x << 31) + (rrz_in_wd >> 1)) / rrz_in_wd;
  uint64_t tmp_crop_y =
      ((tmp_y << 31) + (rrz_in_ht >> 1)) / rrz_in_ht;
  srz_crop_x = (unsigned int)(tmp_crop_x >> 31);
  srz_crop_y = (unsigned int)(tmp_crop_y >> 31);
  srz_crop_floatx =
      (unsigned int)(tmp_crop_x & ((uint64_t)(1 << 31) - 1));
  srz_crop_floaty =
      (unsigned int)(tmp_crop_y & ((uint64_t)(1 << 31) - 1));
}

struct LCENR_IN_PARAMS {
  MBOOL resized;
  NSCam::MSize p2_in;
  NSCam::MSize rrz_in;
  NSCam::MRect rrz_crop_in;
  NSCam::MSize rrz_out;
  NSCam::MSize lce_full;
};

struct LCENR_OUT_PARAMS {
  _SRZ_SIZE_INFO_ srz4Param;
};

inline void calculateLCENRConfig(LCENR_IN_PARAMS in, LCENR_OUT_PARAMS& out) {
  if (in.resized) {
    lcenr_srz_settings(in.rrz_in.w, in.rrz_in.h, in.rrz_out.w, in.rrz_out.h,
                       in.rrz_crop_in.p.x, in.rrz_crop_in.p.y,
                       in.rrz_crop_in.s.w, in.rrz_crop_in.s.h, in.lce_full.w,
                       in.lce_full.h, out.srz4Param.in_w, out.srz4Param.in_h,
                       out.srz4Param.crop_w, out.srz4Param.crop_h,
                       out.srz4Param.out_w, out.srz4Param.out_h,
                       out.srz4Param.crop_x, out.srz4Param.crop_y,
                       out.srz4Param.crop_floatX, out.srz4Param.crop_floatY);
  } else {
    out.srz4Param.in_w = in.lce_full.w;
    out.srz4Param.in_h = in.lce_full.h;
    out.srz4Param.crop_floatX = 0;
    out.srz4Param.crop_floatY = 0;
    out.srz4Param.crop_x = 0;
    out.srz4Param.crop_y = 0;
    out.srz4Param.crop_w = in.lce_full.w;
    out.srz4Param.crop_h = in.lce_full.h;
    out.srz4Param.out_w = in.p2_in.w;
    out.srz4Param.out_h = in.p2_in.h;
  }
}

struct FACENR_IN_PARAMS {
  NSCam::MSize p2_in;
  NSCam::MSize face_map;
};

struct FACENR_OUT_PARAMS {
  _SRZ_SIZE_INFO_ srz3Param;
};

inline void calculateFACENRConfig(FACENR_IN_PARAMS in, FACENR_OUT_PARAMS& out) {
  out.srz3Param.in_w = in.face_map.w;
  out.srz3Param.in_h = in.face_map.h;
  out.srz3Param.crop_floatX = 0;
  out.srz3Param.crop_floatY = 0;
  out.srz3Param.crop_x = 0;
  out.srz3Param.crop_y = 0;
  out.srz3Param.crop_w = in.face_map.w;
  out.srz3Param.crop_h = in.face_map.h;
  out.srz3Param.out_w = in.p2_in.w;
  out.srz3Param.out_h = in.p2_in.h;
}

struct MOTIONNR_IN_PARAMS {
  NSCam::MSize p2_in;
  NSCam::MSize motion_map;
};

struct MOTIONNR_OUT_PARAMS {
  _SRZ_SIZE_INFO_ srz4Param;
};

inline void calculateMOTIONNRConfig(MOTIONNR_IN_PARAMS in,
                                    MOTIONNR_OUT_PARAMS& out) {
  out.srz4Param.in_w = in.motion_map.w;
  out.srz4Param.in_h = in.motion_map.h;
  out.srz4Param.crop_floatX = 0;
  out.srz4Param.crop_floatY = 0;
  out.srz4Param.crop_x = 0;
  out.srz4Param.crop_y = 0;
  out.srz4Param.crop_w = in.motion_map.w;
  out.srz4Param.crop_h = in.motion_map.h;
  out.srz4Param.out_w = in.p2_in.w;
  out.srz4Param.out_h = in.p2_in.h;
}

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_LCENR_LCENR_H_
