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

#ifndef HW_IMGSTREAM_SRC_DRV_COMMON_7_1_MT6983_INCLUDE_REGMETA_TUNING_HELPER_H_
#define HW_IMGSTREAM_SRC_DRV_COMMON_7_1_MT6983_INCLUDE_REGMETA_TUNING_HELPER_H_

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <hw_definition.h>
#include <mtk_img_metabuf.h>
#include "hw/ITuningHelper.h"

enum PQDIPEnum {
  ENUMPQDIP_A = 0,  // 0x1
  ENUMPQDIP_B,
  ENUMPQDIP_MAX
};

struct slk_pqdip_ctrl_t {
  uint32_t PQ_CROP_EN;
  uint32_t PQ_CROP_X;
  uint32_t PQ_CROP_Y;
  uint32_t PQ_CROP_WD;
  uint32_t PQ_CROP_HT;
  uint32_t PQ_OUT_WD;
  uint32_t PQ_OUT_HT;
};

struct slk_me_ctrl_t {
  uint32_t IN_WD;
  uint32_t IN_HT;
};

struct MwCtrlParams {
  struct slk_pqdip_ctrl_t
  pqdip_ctrl_slk[ENUMPQDIP_MAX];  // [0] PQ_DIP A, [1] pq_DIP B
  struct slk_me_ctrl_t me_ctrl_slk;
  int me_on;
  int mRequestNo;
  uint64_t frm_owner;
};

/********************************************************************
 *  Tuning Register Helper functions for tuning meta buffer
 *******************************************************************/
class TuningHelper : public NSCam::NSImgStream::LegacyTuningHelper {
 public:
  TuningHelper();
  ~TuningHelper();
  void init();
  void do_helper(struct mtk_img_uapi_meta_raw_stats_cfg* metai,
                 struct dltb_t dl_table[HW_TDR_MAX],
                 struct MwCtrlParams* ctrli);

 private:
  int dbgEnable;
  int moduleLSCEnable;
  int moduleLTMEnable;
  int moduleTNCEnable;
  int moduleMEEnable;
  int moduleDMEnable;
  int moduleSNRSEnable;
  int moduleTNREnable;
  int moduleSNREnable;
  int moduleCNREnable;
  int moduleEEEnable;
  int moduleTDSHAPAEnable;
  int moduleTDSHAPBEnable;
  int moduleRegDump;

  struct timespec dohelper_st;
  struct timespec dohelper_et;
  struct timespec lsc_st;
  struct timespec lsc_et;
  struct timespec ltm_st;
  struct timespec ltm_et;
  struct timespec tnc_st;
  struct timespec tnc_et;
  struct timespec me_st;
  struct timespec me_et;
  struct timespec dm_st;
  struct timespec dm_et;
  struct timespec dipallslk_st;
  struct timespec dipallslk_et;
  struct timespec tdshapa_st;
  struct timespec tdshapa_et;
  struct timespec tdshapb_st;
  struct timespec tdshapb_et;
};

#endif  // HW_IMGSTREAM_SRC_DRV_COMMON_7_1_MT6983_INCLUDE_REGMETA_TUNING_HELPER_H_
