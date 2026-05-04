/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VRP_FEATURES_YUVMCNR_V1_SYNCCONTROL_DPTZ_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VRP_FEATURES_YUVMCNR_V1_SYNCCONTROL_DPTZ_H_

#include <memory>  // std::shared_ptr

#include "mtkcam-interfaces/feature/vrp/features/yuvmcnr/v1/synccontrol/SyncControl.h"  // base type

namespace NSCam {
namespace Vrp {
/**
 * SyncControl for DPTZ. There are 3 YUV MCNR VRPs for this application, the
 * highest priority is for preview, the others are for auxiliry and analysis.
 * This SyncControl supports 3 SyncBunks, index 0 for preivew, 1 for auxiliry,
 * and 2 for analysis. Caller has to invoke SyncControlDPTZ::bindToBunk (which
 * inherits from SyncControl) to bind VRP instance and bunk together.
 */
class SyncControlDPTZ : public SyncControlYuvMcnr {
 public:
  static std::shared_ptr<SyncControlDPTZ> createInstance();

 public:
  /** Describe the SyncBunk information. */
  enum {
    BUNK_PREVIEW = 0,
    BUNK_AUXILIRY,
    BUNK_ANALYSIS,
    //
    BUNK_COUNT,  // total 3 SyncBunk of DPTZ application
  };

 public:
  virtual ~SyncControlDPTZ() = default;
};
};  // namespace Vrp
};  // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VRP_FEATURES_YUVMCNR_V1_SYNCCONTROL_DPTZ_H_

