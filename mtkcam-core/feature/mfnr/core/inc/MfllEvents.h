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
 * MediaTek Inc. (C) 2016. All rights reserved.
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
#ifndef FEATURE_MFNR_CORE_INC_MFLLEVENTS_H_
#define FEATURE_MFNR_CORE_INC_MFLLEVENTS_H_

#include <mtkcam-core/feature/mfnr/IMfllEvents.h>

#include <shared_mutex>  // std::shared_mutex

#include <memory>  // std::shared_ptr
#include <vector>  // std::vector

namespace mfll {

class MfllEvents : public IMfllEvents {
 public:
  MfllEvents(void);

 private:
  std::vector<std::vector<std::shared_ptr<IMfllEventListener> > >
      m_vvRegisteredListeners;
  mutable std::shared_mutex m_rwlockConfig;

  /* implementations */
 public:
  virtual void registerEventListener(
      const enum EventType& t,
      const std::shared_ptr<IMfllEventListener>& event);
  virtual void registerEventListenerAsFirst(
      const enum EventType& t,
      const std::shared_ptr<IMfllEventListener>& event);
  virtual void removeEventListener(const enum EventType& t,
                                   const IMfllEventListener* event);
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

  virtual ~MfllEvents(void);
}; /* class MfllEvents */

/* EventItr typedef */
typedef std::vector<std::shared_ptr<IMfllEventListener> >::iterator EventItr;
};      /* namespace mfll */
#endif  // FEATURE_MFNR_CORE_INC_MFLLEVENTS_H_
