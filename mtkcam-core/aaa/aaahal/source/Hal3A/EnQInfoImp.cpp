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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#define LOG_TAG "EnQInfoImp"

#include "mtkcam-core/aaa/aaahal/source/Hal3A/EnQInfoImp.h"
#include <math.h> /* round  */
#include <common/include/3a_hal_log.h>
#include <memory>
#include <algorithm>
#include <vector>
#include <utility>
#include "mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h"
#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

template <class T>
bool IsReadyToEnQ(uint64_t enq_request_id, const Mgr3AParam& /* mgr_param */,
                                           T& out) {
  typename T::Key key = { .enq_id = std::nullopt, .uniq_id = enq_request_id};
  typename T::Value value = {};
  if (out.ReadAndCheckFinal(key, value) != 0) {
    return false;
  }
  return true;
}

template <class T>
bool IsReadyToEnQ(uint64_t enq_request_id, const MgrAFParam& mgr_param,
                       T& out) {
  if (mgr_param.af.af_config.vcm_is_support_af ||
      mgr_param.af.af_config.ozoom_is_support_af) {
    typename T::Key key = { .enq_id = std::nullopt, .uniq_id = enq_request_id};
    typename T::Value value = {};
    if (out.ReadAndCheckFinal(key, value) != 0) {
      return false;
    }
  }
  return true;
}

template <class T>
int32_t GetEnQInfo(uint64_t enq_request_id, bool is_non_sync_enq,
                   const Mgr3AParam& /* mgr_param */, T& out) {
  typename T::Key key = {};
  typename T::Value value = {};
  if (is_non_sync_enq) {
    // EnQ Non-Synchronized
    if (out.ReadLastAndCheckFinal(enq_request_id, key, value) != 0) {
      out.PrintQ();
      CAM_ULOGMW("[%s] %s ReadLastAndCheckFinal with enq_request_id(#%lx) "
          "fail!", __FUNCTION__, typeid(T).name(), enq_request_id);
      if (out.ReadLastAndCheckFinal(std::nullopt, key, value) != 0) {
        out.PrintQ();
        CAM_ULOGM_ASSERT(false, "[%s] %s ReadLastAndCheckFinal fail!",
            __FUNCTION__, typeid(T).name());
      }
    }
    key.enq_id = enq_request_id;
    if (out.WriteDue(key, value) != 0) {
      CAM_ULOGM_ASSERT(false, "[%s] %s Write due request fail!",
          __FUNCTION__, typeid(T).name());
    }
  } else {
    // EnQ Synchronized
    if (out.SetEnQIdToMatched(enq_request_id, key, value) != 0) {
      out.PrintQ();
      CAM_ULOGM_ASSERT(false, "[%s] %s enq_id(%lx), SetEnQIdToMatched fail!",
          __FUNCTION__, typeid(T).name(), enq_request_id);
    }
  }
  //
  if (out.WriteLastEnQ(key, value) != 0) {
    CAM_ULOGM_ASSERT(false, "[%s] %s WriteLastEnQ fail!",
        __FUNCTION__, typeid(T).name());
  }

  return 0;
}

template <>
int32_t GetEnQInfo<ae_output_ctrl>(uint64_t enq_request_id,
                   bool is_non_sync_enq,
                   const Mgr3AParam& /* mgr_param */, ae_output_ctrl& out) {
  ae_output_ctrl::Key key = {};
  ae_output_ctrl::Value value = {};
  if (is_non_sync_enq) {
    // EnQ Non-Synchronized
    if (out.ReadLastAndCheckFinal(enq_request_id, key, value) != 0) {
      out.PrintQ();
      CAM_ULOGMW("[%s] %s ReadLastAndCheckFinal with enq_request_id(#%lx) "
          "fail!", __FUNCTION__, typeid(ae_output_ctrl).name(), enq_request_id);
      if (out.ReadLastAndCheckFinal(std::nullopt, key, value) != 0) {
        out.PrintQ();
        CAM_ULOGM_ASSERT(false, "[%s] %s ReadLastAndCheckFinal fail!",
            __FUNCTION__, typeid(ae_output_ctrl).name());
      }
    }
    key.enq_id = enq_request_id;
    if (out.WriteDue(key, value) != 0) {
      CAM_ULOGM_ASSERT(false, "[%s] %s Write due request fail!",
          __FUNCTION__, typeid(ae_output_ctrl).name());
    }
  } else {
    // EnQ Synchronized
    if (out.SetEnQIdToMatched(enq_request_id, key, value) != 0) {
      out.PrintQ();
      CAM_ULOGM_ASSERT(false, "[%s] %s enq_id(%lx), SetEnQIdToMatched fail!",
          __FUNCTION__, typeid(ae_output_ctrl).name(), enq_request_id);
    }
  }
  //
  if (out.WriteLastEnQ(key, value) != 0) {
    CAM_ULOGM_ASSERT(false, "[%s] %s WriteLastEnQ fail!",
        __FUNCTION__, typeid(ae_output_ctrl).name());
  }

  return 0;
}

template <>
int32_t GetEnQInfo<af_output_ctrl>(uint64_t enq_request_id,
                   bool is_non_sync_enq,
                   const Mgr3AParam& /* mgr_param */, af_output_ctrl& out) {
  af_output_ctrl::Key key = {};
  af_output_ctrl::Value value = {};
  bool is_af_check_non_sync_enq = true;
  if (!is_non_sync_enq) {
    // EnQ Synchronized
    if (out.SetEnQIdToMatched(enq_request_id, key, value) == 0) {
      is_af_check_non_sync_enq = false;
    }
  }
  if (is_af_check_non_sync_enq) {
    // EnQ Non-Synchronized
    if (out.ReadLastAndCheckFinal(enq_request_id, key, value) != 0) {
      out.PrintQ();
      CAM_ULOGMW("[%s] %s ReadLastAndCheckFinal with enq_request_id(#%lx) "
          "fail!", __FUNCTION__, typeid(af_output_ctrl).name(), enq_request_id);
      if (out.ReadLastAndCheckFinal(std::nullopt, key, value) != 0) {
        out.PrintQ();
        CAM_ULOGM_ASSERT(false, "[%s] %s ReadLastAndCheckFinal fail!",
            __FUNCTION__, typeid(af_output_ctrl).name());
      }
    }
    key.enq_id = enq_request_id;
    if (out.WriteDue(key, value) != 0) {
      CAM_ULOGM_ASSERT(false, "[%s] %s Write due request fail!",
          __FUNCTION__, typeid(af_output_ctrl).name());
    }
  }
  //
  if (out.WriteLastEnQ(key, value) != 0) {
    CAM_ULOGM_ASSERT(false, "[%s] %s WriteLastEnQ fail!",
        __FUNCTION__, typeid(af_output_ctrl).name());
  }

  return 0;
}

template bool IsReadyToEnQ<hal3a_output_ctrl>(
                  uint64_t, const Mgr3AParam&, hal3a_output_ctrl&);
template bool IsReadyToEnQ<ae_output_ctrl>(
                  uint64_t, const Mgr3AParam&, ae_output_ctrl&);
template bool IsReadyToEnQ<tone_output_ctrl>(
                  uint64_t, const Mgr3AParam&, tone_output_ctrl&);
template bool IsReadyToEnQ<awb_output_ctrl>(
                  uint64_t, const Mgr3AParam&, awb_output_ctrl&);
template bool IsReadyToEnQ<af_output_ctrl>(
                  uint64_t, const MgrAFParam&, af_output_ctrl&);
template bool IsReadyToEnQ<af_assist_output_ctrl>(
                  uint64_t, const Mgr3AParam&, af_assist_output_ctrl&);
template bool IsReadyToEnQ<flicker_output_ctrl>(
                  uint64_t, const Mgr3AParam&, flicker_output_ctrl&);
template bool IsReadyToEnQ<flash_output_ctrl>(
                  uint64_t, const Mgr3AParam&, flash_output_ctrl&);
template bool IsReadyToEnQ<lsc_output_ctrl>(
                  uint64_t, const Mgr3AParam&, lsc_output_ctrl&);
template bool IsReadyToEnQ<ai3a_output_ctrl>(
                  uint64_t, const Mgr3AParam&, ai3a_output_ctrl&);
template bool IsReadyToEnQ<ir_output_ctrl>(
                  uint64_t, const Mgr3AParam&, ir_output_ctrl&);
template bool IsReadyToEnQ<stt_output_ctrl>(
                  uint64_t, const Mgr3AParam&, stt_output_ctrl&);
template bool IsReadyToEnQ<sensor_output_ctrl>(
                  uint64_t, const Mgr3AParam&, sensor_output_ctrl&);

template int32_t GetEnQInfo<hal3a_output_ctrl>(
                 uint64_t, bool,
                 const Mgr3AParam&, hal3a_output_ctrl&);
template int32_t GetEnQInfo<tone_output_ctrl>(
                  uint64_t, bool,
                  const Mgr3AParam&, tone_output_ctrl&);
template int32_t GetEnQInfo<awb_output_ctrl>(
                  uint64_t, bool,
                  const Mgr3AParam&, awb_output_ctrl&);
template int32_t GetEnQInfo<af_assist_output_ctrl>(
                  uint64_t, bool,
                  const Mgr3AParam&, af_assist_output_ctrl&);
template int32_t GetEnQInfo<flicker_output_ctrl>(
                  uint64_t, bool,
                  const Mgr3AParam&, flicker_output_ctrl&);
template int32_t GetEnQInfo<flash_output_ctrl>(
                  uint64_t, bool,
                  const Mgr3AParam&, flash_output_ctrl&);
template int32_t GetEnQInfo<lsc_output_ctrl>(
                  uint64_t, bool,
                  const Mgr3AParam&, lsc_output_ctrl&);
template int32_t GetEnQInfo<ai3a_output_ctrl>(
                  uint64_t, bool,
                  const Mgr3AParam&, ai3a_output_ctrl&);
template int32_t GetEnQInfo<ir_output_ctrl>(
                  uint64_t, bool,
                  const Mgr3AParam&, ir_output_ctrl&);
template int32_t GetEnQInfo<stt_output_ctrl>(
                  uint64_t, bool,
                  const Mgr3AParam&, stt_output_ctrl&);
template int32_t GetEnQInfo<sensor_output_ctrl>(
                  uint64_t, bool,
                  const Mgr3AParam&, sensor_output_ctrl&);
