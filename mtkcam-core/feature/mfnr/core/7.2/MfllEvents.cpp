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
#define LOG_TAG "MfllCore/Events"

#include "MfllEvents.h"
#include <mtkcam-core/feature/mfnr/MfllLog.h>

#include <memory>
#include <vector>

namespace mfll {

std::shared_ptr<IMfllEvents> IMfllEvents::createInstance(void) {
  return std::make_shared<MfllEvents>();
}

MfllEvents::MfllEvents(void) {
  size_t size = (size_t)EventType_Size;
  for (size_t i = 0; i < size; i++) {
    m_vvRegisteredListeners.push_back(
        std::vector<std::shared_ptr<IMfllEventListener> >());
  }
}

MfllEvents::~MfllEvents(void) {}

void MfllEvents::registerEventListener(
    const enum EventType& t,
    const std::shared_ptr<IMfllEventListener>& event) {
  std::unique_lock<decltype(m_rwlockConfig)> _l(
      m_rwlockConfig);  // lock as writing

  if (t == EventType_Size) {
    for (size_t i = 0; i < (size_t)EventType_Size; i++) {
      m_vvRegisteredListeners[i].push_back(event);
    }
  } else {
    m_vvRegisteredListeners[(size_t)t].push_back(event);
  }
}

void MfllEvents::registerEventListenerAsFirst(
    const enum EventType& t,
    const std::shared_ptr<IMfllEventListener>& event) {
  std::unique_lock<decltype(m_rwlockConfig)> _l(
      m_rwlockConfig);  // lock as writing

  if (t == EventType_Size) {
    for (size_t i = 0; i < (size_t)EventType_Size; i++) {
      m_vvRegisteredListeners[i].insert(m_vvRegisteredListeners[i].begin(),
                                        event);
    }
  } else {
    m_vvRegisteredListeners[(size_t)t].insert(
        m_vvRegisteredListeners[(size_t)t].begin(), event);
  }
}

void MfllEvents::removeEventListener(const enum EventType& t,
                                     const IMfllEventListener* event) {
  std::unique_lock<decltype(m_rwlockConfig)> _l(
      m_rwlockConfig);  // lock as writing

  EventItr itr;

  if (t == EventType_Size) {
    for (size_t i = 0; i < (size_t)EventType_Size; i++) {
      for (itr = m_vvRegisteredListeners[i].begin();
           itr != m_vvRegisteredListeners[i].end(); itr++) {
        if ((*itr).get() == event) {
          m_vvRegisteredListeners[i].erase(itr);
        }
      }
    }
  } else {
    size_t i = (size_t)t;
    for (itr = m_vvRegisteredListeners[i].begin();
         itr != m_vvRegisteredListeners[i].end(); itr++) {
      if ((*itr).get() == event) {
        m_vvRegisteredListeners[i].erase(itr);
      }
    }
  }
}

void MfllEvents::onEvent(EventType t,
                         MfllEventStatus_t& status,
                         void* mfllCore,
                         void* param1,
                         void* param2) {
  /* lock as reading won't block reading thread but writing thread only */
  std::shared_lock<decltype(m_rwlockConfig)> _l(
      m_rwlockConfig);  // lock as reading

  std::vector<std::shared_ptr<IMfllEventListener> >* v =
      &m_vvRegisteredListeners[(size_t)t];

  for (EventItr itr = v->begin(); itr != v->end(); itr++) {
    (*itr)->onEvent(t, status, mfllCore, param1, param2);
  }
}

void MfllEvents::doneEvent(EventType t,
                           MfllEventStatus_t& status,
                           void* mfllCore,
                           void* param1,
                           void* param2) {
  /* lock as reading won't block reading thread but writing thread only */
  std::shared_lock<decltype(m_rwlockConfig)> _l(
      m_rwlockConfig);  // lock as reading

  std::vector<std::shared_ptr<IMfllEventListener> >* v =
      &m_vvRegisteredListeners[(size_t)t];

  for (EventItr itr = v->begin(); itr != v->end(); itr++) {
    (*itr)->doneEvent(t, status, mfllCore, param1, param2);
  }
}

}  // namespace mfll
