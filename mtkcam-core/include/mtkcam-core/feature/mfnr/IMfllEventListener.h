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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLEVENTLISTENER_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLEVENTLISTENER_H_

#include "MfllTypes.h"

#include <vector>  // std::vector

using std::vector;

namespace mfll {
/**
 *  THIS IS A PURE VIRTUAL CLASS.
 *
 *  A basic event template, we won't REALLY implement this class because user
 *  may want to implement customized event by inheriting this class
 */
class IMfllEventListener {
 public:
  /**
   *  The event which is invoked while an operaion is just being to be executed.
   *  @param t                - enum EventType
   *  @param status           - A event status pass in, listener can modifiy the
   * value directly and it will be pass to the next listener and operation.
   *  @param *mfllCore        - A pointer to the caller (MfllCore)
   *  @param *param1          - Some events pass this argument. See MfllType.h
   * for more information
   *  @param *param2          - Some events pass this argument. See MfllType.h
   * for more information
   *  @notice                 - This function is called synchronized therefore
   * do not block operation flow.
   */
  virtual void onEvent(enum EventType t,
                       MfllEventStatus_t& status,
                       void* mfllCore,
                       void* param1 = NULL,
                       void* param2 = NULL) = 0;

  /**
   *  The event which is invoked while an operaion has been executed done.
   *  @param t                - enum EventType
   *  @param status           - A event status pass in, listener can modifiy the
   * value directly and it will be pass to the next listener, but operation
   * cannot get the status.
   *  @param *mfllCore        - A pointer to the caller (MfllCore)
   *  @param *param1          - Some events pass this argument. See MfllType.h
   * for more information
   *  @param *param2          - Some events pass this argument. See MfllType.h
   * for more information
   *  @notice                 - This function is called synchronized therefore
   * do not block operation flow.
   */
  virtual void doneEvent(enum EventType t,
                         MfllEventStatus_t& status,
                         void* mfllCore,
                         void* param1 = NULL,
                         void* param2 = NULL) = 0;

  /**
   *  For performance consent, here please returns what events should be
   * listened.
   *
   *  @return                 - A vector contains EventType to listen.
   */
  virtual vector<enum EventType> getListenedEventTypes(void) = 0;

 protected:
  virtual ~IMfllEventListener(void) {}
};
};      // namespace mfll
#endif  // INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLEVENTLISTENER_H_
