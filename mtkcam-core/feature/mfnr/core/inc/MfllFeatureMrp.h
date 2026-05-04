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
 * MediaTek Inc. (C) 2017. All rights reserved.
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
#ifndef FEATURE_MFNR_CORE_INC_MFLLFEATUREMRP_H_
#define FEATURE_MFNR_CORE_INC_MFLLFEATUREMRP_H_

#include <mtkcam-core/feature/mfnr/IMfllCore.h>
#include <mtkcam-core/feature/mfnr/IMfllEventListener.h>

#include <vector>

namespace mfll {

/**
 *  Memory Reduce Plan
 *
 *  This feature will release memory when un-necessary.
 *  MFNR core has already built in the mechanism: allocate image buffer in need.
 *  Therefore, we don't care about the memory allocation but release.
 */
class MfllFeatureMrp : public IMfllEventListener {
 public:
  MfllFeatureMrp(void);
  virtual ~MfllFeatureMrp(void);

  /* implementation */
 public:
  virtual void onEvent(enum EventType t,
                       MfllEventStatus_t& status,
                       void* mfllCore,
                       void* param1 = NULL,
                       void* param2 = NULL);
  virtual void doneEvent(enum EventType t,
                         MfllEventStatus_t& status,
                         void* mfllCore,
                         void* param1 = NULL,
                         void* param2 = NULL);
  virtual vector<enum EventType> getListenedEventTypes(void);

  /* interface */
 public:
  inline void setMemoryReducePlanMode(const enum MrpMode& m) { m_mrpMode = m; }
  inline enum MrpMode getMemoryReducePlanMode(void) { return m_mrpMode; }

 private:
  /* release RAW buffers */
  void releaseReferenceRawBuffers(IMfllCore* pCore);
  void releaseBaseRawBuffer(IMfllCore* pCore);

  /* release BFME related buffers */
  void releaseBfmeRelatedBuffers(IMfllCore* pCore, unsigned int index);

  /* release DS related buffers */
  void releaseDsRelatedBuffers(IMfllCore* pCore, unsigned int index);

  /* release ME/MC related buffers */
  void releaseMemcRelatedBuffers(IMfllCore* pCore, unsigned int index);

  /* release Blending stage related buffers */
  void releaseStageBlending(IMfllCore* pCore, unsigned int index);

  /* release Mixing stage related buffers */
  void releaseStageMixing(IMfllCore* pCore);

 private:
  enum MrpMode m_mrpMode;
};      /* class MfllFeatureMrp */
};      /* namespace mfll */
#endif  // FEATURE_MFNR_CORE_INC_MFLLFEATUREMRP_H_
