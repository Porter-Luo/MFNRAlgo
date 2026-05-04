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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_PROVIDERS_TUNING_PROVIDER_STEREO_TUNING_COMMON_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_PROVIDERS_TUNING_PROVIDER_STEREO_TUNING_COMMON_H_

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/StereoArea.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"

#define PERPERTY_TUNING_PROVIDER_LOG "vendor.STEREO.log.tuning"

namespace StereoHAL {

enum ENUM_STEREO_TUNING {
  E_TUNING_HW_MDPPQ,

  E_TUNING_HW_FE,
  E_TUNING_HW_FM,
  E_TUNING_HW_DPE,
  E_TUNING_HW_BOKEH,

  E_TUNING_HW_DPE_DVS_CTRL,
  E_TUNING_HW_DPE_DVP_CTRL,
  E_TUNING_HW_DPE_DVS_ME,
  E_TUNING_HW_DPE_DVS_OCC,

  E_TUNING_SW_N3D,
  E_TUNING_SW_GF,
  E_TUNING_SW_PS,
  E_TUNING_SW_VIDEO_AIDEPTH,
};

static const char* STEREO_TUNING_NAME[] = {
    "HW_MDPPQ",

    "HW_FE",
    "HW_FM",
    "HW_DPE",
    "HW_BOKEH",

    "HW_DPE_DVS_CTRL",
    "HW_DPE_DVP_CTRL",
    "HW_DPE_DVS_ME",
    "HW_DPE_DVS_OCC",

    "SW_N3D",
    "SW_GF",
    "SW_PS",
    "SW_VIDEO_AIDEPTH",
};

enum ENUM_BOKEH_STRENGTH {
  E_BOKEH_STRENGTH_WEAK,
  E_BOKEH_STRENGTH_NORMAL,
  E_BOKEH_STRENGTH_STRONG,
  TOTAL_BOKEH_STRENGTH
};

enum ENUM_FM_DIRECTION { E_FM_R_TO_L, E_FM_L_TO_R };

enum ENUM_CLEAR_REGION  // for GF
{ E_CLEAR_REGION_SMALL = 0,
  E_CLEAR_REGION_MEDIUM = 1,
  E_CLEAR_REGION_LARGE = 2,
};

typedef std::map<std::string, int> QUERY_INT_T;
typedef std::map<std::string, const char*> QUERY_STR_T;
typedef std::map<std::string, void*> QUERY_BUFFER_T;
typedef std::vector<std::pair<std::string, int>> TUNING_PAIR_LIST_T;
typedef std::vector<int> QUERY_INT_LIST_T;

struct TuningQuery_T {
  QUERY_INT_T intParams;
  QUERY_STR_T strParams;
  QUERY_BUFFER_T results;
};

typedef MUINT32 MARGIN_T;
#define DEFAULT_MARGIN (4)
struct StereoImageMargin {
  MARGIN_T left = DEFAULT_MARGIN;
  MARGIN_T top = DEFAULT_MARGIN;
  MARGIN_T right = DEFAULT_MARGIN;
  MARGIN_T bottom = DEFAULT_MARGIN;

  StereoImageMargin() {}

  StereoImageMargin(const MARGIN_T l,
                    const MARGIN_T t,
                    const MARGIN_T r,
                    const MARGIN_T b) {
    left = l;
    top = t;
    right = r;
    bottom = b;
  }

  explicit StereoImageMargin(const MARGIN_T m) {
    left = top = right = bottom = m;
  }

  explicit StereoImageMargin(const StereoArea& area) {
    left = area.startPt.x + 1;
    top = area.startPt.y + 1;
    right = area.padding.w - left;
    bottom = area.padding.h - top;
  }

  StereoArea toStereoArea(const NSCam::MSize size) const {
    StereoArea area;
    area.size = size;
    area.startPt.x = left;
    area.startPt.y = top;
    area.padding.w = left + right;
    area.padding.h = top + bottom;
    return area;
  }

  void applyToStereoArea(StereoArea& area) const {
    area.startPt.x += left;
    area.startPt.y += top;
    area.padding.w += (left + right);
    area.padding.h += (top + bottom);
  }
};

}  // namespace StereoHAL

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_PROVIDERS_TUNING_PROVIDER_STEREO_TUNING_COMMON_H_
