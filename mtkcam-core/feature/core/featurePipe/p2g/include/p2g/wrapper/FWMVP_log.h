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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_FWMVP_LOG_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_FWMVP_LOG_H_

#include <mtkcam-interfaces/def/common.h>

#if MCNR_ALGO_READY
#include <MTKHwme.h>
#endif  // MCNR_ALGO_READY

#if !MCNR_ALGO_READY
namespace NSCam {
typedef int MRESULT;
constexpr int HWME_TYPE_MEMVP = 0;
constexpr int S_HWME_OK = 0;
constexpr int HWME_FEATURE_SET_PROC_INFO = 0;

struct MEMVP_INIT_PARAM_STRUCT {
  int FW_ME_MVP_L0IMGWD = 0;
  int FW_ME_MVP_L0IMGHT = 0;
};

struct MEMVP_SET_PROC_INFO_STRUCT {
  MINT32* mv_x = NULL;
  MINT32* mv_y = NULL;
};

struct MEMVP_PROC_OUT_STRUCT {
  MINT32* dsmap_x0 = NULL;
  MINT32* dsmap_y0 = NULL;
  MINT32* dsmap_x1 = NULL;
  MINT32* dsmap_y1 = NULL;
  MINT32* dsmap_x2 = NULL;
  MINT32* dsmap_y2 = NULL;
};

class MTKHwme {
 public:
  MRESULT HwmeInit(MEMVP_INIT_PARAM_STRUCT*, const char*) {
    return S_HWME_OK;
  }
  MRESULT HwmeFeatureCtrl(int, MEMVP_SET_PROC_INFO_STRUCT*, const char*) {
    return S_HWME_OK;
  }
  MRESULT HwmeMain(const char*, MEMVP_PROC_OUT_STRUCT*) {
    return S_HWME_OK;
  }
  static MTKHwme* createInstance(int) {
    return new MTKHwme();
  }
  void destroyInstance() {
    delete this;
  }
};
}  // namespace NSCam
#endif  // MCNR_ALGO_READY

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_FWMVP_LOG_H_
