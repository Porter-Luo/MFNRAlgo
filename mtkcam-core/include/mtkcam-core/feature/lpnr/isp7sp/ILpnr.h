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
 * MediaTek Inc. (C) 2021. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_LPNR_ISP7SP_ILPNR_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_LPNR_ISP7SP_ILPNR_H_

// STD
#include <memory>

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"

using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::MSize;

enum LPNRMODE {
  LPNRMODE_OFF = 0,
  LPNRMODE_LOW_ISO = 1,
  LPNRMODE_HIGH_ISO = 2,
};

struct LPNRModeParam {
  int openId          = 0;
  int subOpenId       = 0;
  int inputType       = 0;
  bool isRgbwIn       = false;
  bool isFR           = false;
  bool isNeedRecorder = false;
  bool isISPHidl      = false;
  IMetadata* pAppMeta = nullptr;
  IMetadata* pHalMeta = nullptr;
  IMetadata* pDynMeta = nullptr;
  IMetadata* pHalMeta2 = nullptr;
  IMetadata* pDynMeta2 = nullptr;
  MSize inImgSize = MSize(0, 0);
  MSize inSubImgSize = MSize(0, 0);;
};

struct LPNRModeResult {
  LPNRMODE lpnrMode = LPNRMODE_OFF;
  MUINT32 scaleLayer = 4;
  MUINT32 subScaleLayer = 4;
  int low_threshold = -1;
  int high_threshold = -1;
};

auto isLPNRenable(enum LPNRMODE mode) -> bool;
auto getLPNRMode(LPNRModeParam param) -> struct LPNRModeResult;
auto getScaledSize(int size) -> int;

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_LPNR_ISP7SP_ILPNR_H_
