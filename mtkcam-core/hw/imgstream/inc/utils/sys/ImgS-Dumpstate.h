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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef HW_IMGSTREAM_INC_UTILS_SYS_IMGS_DUMPSTATE_H_
#define HW_IMGSTREAM_INC_UTILS_SYS_IMGS_DUMPSTATE_H_

#include <string>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

namespace NSCam {
namespace NSImgStream {


/**
 * @param logtag A null-terminated string represents a user-specifying LOGTAG.
 *
 * @param title A null-terminated string represents a user-specifying title.
 *
 * @param timeoutMS A timeout in milliseconds.
 *          -1: Synchronously invoke dumping without timeout.
 *         >=0: Asynchronously invoke dumping with a specified timeout.
 *
 * @param where Where to dump.
 *          -1: all (file -> log)
 *          -2: all (log -> file)
 *           0: auto
 *           1: file only.
 *           2: log only.
 *
 * @param backtrace Dump the backtrace or not.
 *        If it's 0, there's no backtrace to dump.
 *        A bit mask of the following values:
 *          0x1: dump backtrace of process to file.
 *          0x2: dump backtrace of process to log.
 */
struct imgs_dumpstate_params {
  const char* logtag = nullptr;
  const char* title = nullptr;
  int         timeoutMS = -1;
  int         where = 0;
  int         backtrace = 0;
};
extern "C" void
imgs_dumpstate(const imgs_dumpstate_params& args);


typedef void (*ImgsDumpstateCallbackT)(IPrinter* printer);
void imgs_dumpstate_set_dumpstate_callback(ImgsDumpstateCallbackT f);


};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_SYS_IMGS_DUMPSTATE_H_
