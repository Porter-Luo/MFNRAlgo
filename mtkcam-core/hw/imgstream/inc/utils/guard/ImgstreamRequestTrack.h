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

#ifndef HW_IMGSTREAM_INC_UTILS_GUARD_IMGSTREAMREQUESTTRACK_H_
#define HW_IMGSTREAM_INC_UTILS_GUARD_IMGSTREAMREQUESTTRACK_H_

#include <stdint.h>
#include <time.h>

#include <string>


/******************************************************************************

==> main flow
-->  sub flow

enque request:
  User ==> ImgStream
       --> ImgStreamMgr --> Scene --> MediaDevice ==> Kernel ==> MediaDevice
       --> ImgStreamMgr ==> Daemon ==> Kernel

request done:
  Kernel ==> MediaDevice --> IRequest --> ImgStream ==> User

 ******************************************************************************/
enum ReqTrackSubflow : uint8_t {
  kReqTrack_Subflow_ImgStream         = 0,
  kReqTrack_Subflow_ImgStreamMgr,
  kReqTrack_Subflow_Scene,
  kReqTrack_Subflow_MediaDevice,
  kReqTrack_Subflow_IRequest,
};


namespace reqtrack {

void enqueFromUser(uint64_t* track);
void enqueFromKernelToSubmodule(uint64_t* track, ReqTrackSubflow to);

void enqueToKernel(uint64_t* track);
void enqueToDaemon(uint64_t* track);
void enqueToSubmodule(uint64_t* track, ReqTrackSubflow to);

void doneFromKernelToSubmodule(uint64_t* track, ReqTrackSubflow to);
void doneToSubmodule(uint64_t* track, ReqTrackSubflow to);
void doneToUser(uint64_t* track);
void doneFromUserCallback(uint64_t* track);

}   // namespace reqtrack

#endif  // HW_IMGSTREAM_INC_UTILS_GUARD_IMGSTREAMREQUESTTRACK_H_
