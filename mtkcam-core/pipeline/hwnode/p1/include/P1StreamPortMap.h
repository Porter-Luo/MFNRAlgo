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
#ifndef PIPELINE_HWNODE_P1_INCLUDE_P1STREAMPORTMAP_H_
#define PIPELINE_HWNODE_P1_INCLUDE_P1STREAMPORTMAP_H_

#include <unordered_map>
#include "P1Common.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

namespace detail {
inline constexpr auto STREAM_IMG_STR_ARR = []() {
  std::array<const char*, static_cast<int>(STREAM_IMG::NUM)> arr{};
  for (auto& x : arr) {
    x = "STREAM_UNDEF";
  }
#define ASSIGN_TO_ARRAY(ENUM)            \
  do {                                   \
    arr[static_cast<int>(ENUM)] = #ENUM; \
  } while (0)
  ASSIGN_TO_ARRAY(STREAM_IMG::IN_YUV);
  ASSIGN_TO_ARRAY(STREAM_IMG::IN_OPAQUE);
  ASSIGN_TO_ARRAY(STREAM_IMG::OUT_OPAQUE);
  ASSIGN_TO_ARRAY(STREAM_IMG::OUT_FULL_RAW);
  ASSIGN_TO_ARRAY(STREAM_IMG::OUT_FULL_SEAMLESS);
  ASSIGN_TO_ARRAY(STREAM_IMG::OUT_CAMSV);
  ASSIGN_TO_ARRAY(STREAM_IMG::OUT_LCS);
  ASSIGN_TO_ARRAY(STREAM_IMG::OUT_ME);
  ASSIGN_TO_ARRAY(STREAM_IMG::OUT_YUV);
  ASSIGN_TO_ARRAY(STREAM_IMG::OUT_CAMSV_QBIN_RAW);
  ASSIGN_TO_ARRAY(STREAM_IMG::OUT_DRZB2N);
#undef ASSIGN_TO_ARRAY
  return arr;
}();
}  // namespace detail

constexpr const char* TO_STREAM_IMG_STR(STREAM_IMG img) {
  if (static_cast<int>(img) >= 0 &&
      static_cast<int>(img) < detail::STREAM_IMG_STR_ARR.size()) {
    return detail::STREAM_IMG_STR_ARR[static_cast<int>(img)];
  } else {
    return "STREAM_UNKNOWN";
  }
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_INCLUDE_P1STREAMPORTMAP_H_
