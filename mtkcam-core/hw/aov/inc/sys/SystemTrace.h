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

#ifndef HW_AOV_INC_SYS_SYSTEMTRACE_H_
#define HW_AOV_INC_SYS_SYSTEMTRACE_H_

#include <iomanip>
#include <sstream>
#include <string>

#include "mtkcam-interfaces/utils/std/Trace.h"

#define AOV_TRACE_ENABLED()   CAM_TRACE_ENABLED()

#define _AOV_TRACE_STRING_(...)                                               \
  static_cast<const std::ostringstream&>(                                     \
    std::ostringstream() << __VA_ARGS__).str()

#define _AOV_TRACE_CSTRING_IF_ENABLED_(...)                                   \
        (AOV_TRACE_ENABLED() ? _AOV_TRACE_STRING_(__VA_ARGS__).c_str() : "")

#define AOV_TRACE_BEGIN(name)                                                 \
        CAM_TRACE_BEGIN(_AOV_TRACE_CSTRING_IF_ENABLED_(name))

#define AOV_TRACE_END()                                                       \
        CAM_TRACE_END()

#define AOV_TRACE_INT(name, value)                                            \
        CAM_TRACE_INT(_AOV_TRACE_CSTRING_IF_ENABLED_(name), value)

#define AOV_TRACE_CALL()                                                      \
        CAM_TRACE_CALL()

#define AOV_TRACE_NAME(name)                                                  \
        CAM_TRACE_NAME(_AOV_TRACE_CSTRING_IF_ENABLED_(name))

#endif  // HW_AOV_INC_SYS_SYSTEMTRACE_H_
