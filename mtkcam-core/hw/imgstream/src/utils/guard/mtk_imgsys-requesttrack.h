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

#ifndef HW_IMGSTREAM_SRC_UTILS_GUARD_MTK_IMGSYS_REQUESTTRACK_H_
#define HW_IMGSTREAM_SRC_UTILS_GUARD_MTK_IMGSYS_REQUESTTRACK_H_

#ifndef __KERNEL__
#include <stdint.h>
#endif

#include <linux/types.h>

/******************************************************************************

          ---------------------------------------------------------------> Time
USER      (+)                                                      (-)(+)
IMGSTREAM   \(-)....(+)      (-)..(+)                     (-)...(+)/    \(-)
DAEMON                \      /      \(-)....(+)           /
KERNEL                (-)..(+)                \(-)....(+)/

(+)--(-)  main flow
........  sub flow

MSB <------------------------------ 64 bits ------------------------------> LSB
|8 bits |   8 bits  |   8 bits  |    8 bits |   8 bits  |   8 bits  | 16 bits|
| valid | main flow | main flow |  sub flow | sub flow  | sub flow  |reserved|
|   1   |   (FROM)  |    (TO)   |(IMGSTREAM)|  (DAEMON) |  (KERNEL) |        |

@param valid          valid if 1; invalid if 0.
@param mainflow_from  Updated at every (+)
@param mainflow_to    Updated at every (-)

 ******************************************************************************/
union request_track {
  __u64     u64;
  struct {
    __u8    reserved[2];
    __u8    subflow_kernel;
    __u8    subflow_daemon;
    __u8    subflow_imgstream;
    __u8    mainflow_to;
    __u8    mainflow_from;
    __u8    valid;
  };
};

#ifdef __cplusplus
static_assert(sizeof(request_track) == 8);
#endif

enum {
  REQUEST_FROM_USER_TO_IMGSTREAM          = 0,
  REQUEST_FROM_IMGSTREAM_TO_KERNEL        = 1,
  REQUEST_FROM_KERNEL_TO_IMGSTREAM        = 2,
  REQUEST_FROM_IMGSTREAM_TO_DAEMON        = 3,
  REQUEST_FROM_DAEMON_TO_KERNEL           = 4,
  REQUEST_DONE_FROM_KERNEL_TO_IMGSTREAM   = 5,
  REQUEST_DONE_FROM_IMGSTREAM_TO_USER     = 6,
  REQUEST_DONE_FROM_USER_TO_IMGSTREAM     = 7,
};

#endif  // HW_IMGSTREAM_SRC_UTILS_GUARD_MTK_IMGSYS_REQUESTTRACK_H_
