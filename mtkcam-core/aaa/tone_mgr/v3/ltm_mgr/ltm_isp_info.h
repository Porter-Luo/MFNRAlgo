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
#ifndef AAA_TONE_MGR_V3_LTM_MGR_LTM_ISP_INFO_H_
#define AAA_TONE_MGR_V3_LTM_MGR_LTM_ISP_INFO_H_

struct ltm_isp_info_t{
  enum { COUNT = 27, COUNT_CURVE = 1728, COUNT_CLP = 108, MAX_EXIF = 420 };
  bool ltm_valid;
  // bayer
  uint32_t p1_ltm_data[COUNT];
  uint32_t p1_ltm_curve[COUNT_CURVE];
  uint32_t p1_ltm_clp[COUNT_CLP];
  uint32_t p2_ltm_data[COUNT];
  uint32_t p2_ltm_curve[COUNT_CURVE];
  uint32_t p2_ltm_clp[COUNT_CLP];
  // w
  uint32_t p1_ltm_data_w[COUNT];
  uint32_t p1_ltm_curve_w[COUNT_CURVE];
  uint32_t p1_ltm_clp_w[COUNT_CLP];
  uint32_t p2_ltm_data_w[COUNT];
  uint32_t p2_ltm_curve_w[COUNT_CURVE];
  uint32_t p2_ltm_clp_w[COUNT_CLP];
  // exif
  uint32_t ltm_exif_size;
  int32_t ltm_exif[MAX_EXIF];
  // gyro
  int32_t gyro_acc[3];
  int32_t gyro_rot[3];
  // app manual info
  bool is_APP_manual;
};

struct ltm_meta_info_t {
  uint32_t dummy;
};

#endif  // AAA_TONE_MGR_V3_LTM_MGR_LTM_ISP_INFO_H_
