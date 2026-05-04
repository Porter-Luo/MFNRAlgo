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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VRP_FEATURES_YUVMCNR_V1_SYNCCONTROL_SYNCCONTROL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VRP_FEATURES_YUVMCNR_V1_SYNCCONTROL_SYNCCONTROL_H_

#include "mtkcam-interfaces/feature/vrp/utils/SyncControl.h"

namespace NSCam {
namespace Vrp {
class SyncBunkYuvMcnr;
/**
 * SyncControl prototype for YUV MCNR. Basically, Mediatek YUV MCNR can be
 * separated in 2 phases. (description TBD).
 */
class SyncControlYuvMcnr : public SyncControl {
 protected:
 /**
  * This function will be invoked before starting YUV MCNR phase1 post
  * processing.
  *  @param info The SyncInfo.
  *  @return Return 0 indicates keep working post processing.
  */
  virtual int onPhase1Start(SyncInfo* info) = 0;
  virtual int onPhase1Done(SyncInfo* info) = 0;

 protected:
  virtual int onPhase2Start(SyncInfo* info) = 0;
  virtual int onPhase2Done(SyncInfo* info) = 0;

 public:
  virtual ~SyncControlYuvMcnr() = default;
};

/**
 * SyncBunk prototype for YUV MCNR. YUV MCNR VideoReprocPipe will invoke these
 * actions (including actions from SyncBunk) to trigger event callback. Derived
 * applications can not provide any new actions to the existed YUV MCNR VRP,
 * but can customized action logic before invoking any actions from
 * SyncBunkYuvMcnr.
 */
class SyncBunkYuvMcnr : public SyncBunk {
 public:
  enum : uint64_t {
    ACT_YUVMCNR_START         = SyncBunk::ACT_RESERVED_START,

    ACT_YUVMCNR_PHASE1_START  = ACT_YUVMCNR_START << 0,
    ACT_YUVMCNR_PHASE1_DONE   = ACT_YUVMCNR_START << 1,

    ACT_YUVMCNR_PHASE2_START  = ACT_YUVMCNR_START << 2,
    ACT_YUVNCNR_PHASE2_DONE   = ACT_YUVMCNR_START << 3,

    ACT_YUVMCNR_WARP_START    = ACT_YUVMCNR_START << 4,
    ACT_YUVMCNR_WARP_DONE     = ACT_YUVMCNR_START << 5,

    ACT_YUVMCNR_END           = ACT_YUVMCNR_START << 6,
  };

 public:
  /**
   * Action of string YUV MCNR phase1, will invoke
   * SyncControlYuvMcnr::onPhase1Start.
   *  @param info SyncInfo will send to SyncControlYuvMcnr.
   *  @return The value returned from SyncControlYuvMcnr::onPhase1Start.
   *  0: No error, otherwise TBD.
   */
  virtual int actPhase1Start(SyncInfo* info) = 0;
  virtual int actPhase1Done(SyncInfo* info) = 0;
  virtual int actPhase2Start(SyncInfo* info) = 0;
  virtual int actPhase2Done(SyncInfo* info) = 0;

  /**
   * Action of wraping start.
   *  @param info SyncInfo will send to SyncControlYuvMcnr.
   *  @param wrapMap The mcam::IImageBuffer contained the wrap map (same as the input
   *  from caller).
   */
  virtual int actWrapStart(SyncInfo* info, mcam::IImageBuffer* wrapMap) = 0;
  virtual int actWrapDone(SyncInfo* info, mcam::IImageBuffer* wrapMap) = 0;


 protected:
  SyncBunkYuvMcnr() = default;

 public:
  virtual ~SyncBunkYuvMcnr() = default;
};  // class SyncBunkYuvMcnr
};  // namespace Vrp
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VRP_FEATURES_YUVMCNR_V1_SYNCCONTROL_SYNCCONTROL_H_

