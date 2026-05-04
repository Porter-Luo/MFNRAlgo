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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef FEATURE_COMMON_FWMVP_FWMVP_COMMON_H_
#define FEATURE_COMMON_FWMVP_FWMVP_COMMON_H_

#include <mtkcam-core/feature/fwmvp/IFWMVPAdapter.h>
#include <mtkcam-interfaces/def/UITypes.h>
#include <MTKHwme.h>

#include <memory>
#include <string>
#include <tuple>
#include <vector>



namespace NSCam {
namespace FWMVP {

struct MmapSize {
  int L0_width = 0;
  int L0_height = 0;
  int in_stride = 0;
  int out_stride0 = 0;
  int out_stride1 = 0;
  int out_stride2 = 0;
};

struct MmapAddr {
  MINT32* addr_x = NULL;
  MINT32* addr_y = NULL;
};

extern int LOG_LEVEL;

inline mcam::IImageBuffer* getBuffer(
  const std::vector<mcam::IImageBuffer*>& buffers, size_t index) {
  return index < buffers.size() ? buffers[index] : NULL;
}

inline MINT32* getVA(
  const mcam::IImageBuffer* buffer, size_t plane) {
  return buffer ? reinterpret_cast<MINT32*>(buffer->getBufVA(plane)) : NULL;
}

inline size_t getBufStrideInPixel(mcam::IImageBuffer *buffer, size_t plane) {
  return buffer ? buffer->getBufStridesInPixel(plane) : 0;
}

inline void syncCache(mcam::IImageBuffer *buffer, mcam::CacheCtrl ctrl) {
  if (buffer) buffer->syncCache(ctrl);
}

bool setSize(MTKHwme* fwmvp, const MmapSize& mmapSize);

bool setInput(MTKHwme* fwmvp, const MmapAddr& inAddr);

bool run(MTKHwme* fwmvp,
         const std::vector<MmapAddr>& outAddr);

}  // namespace FWMVP
}  // namespace NSCam

#endif  // FEATURE_COMMON_FWMVP_FWMVP_COMMON_H_
