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

#ifndef HW_IMGSTREAM_INC_UTILS_SYS_IMGS_BITOPS_H_
#define HW_IMGSTREAM_INC_UTILS_SYS_IMGS_BITOPS_H_

#include <limits>

namespace NSCam {
namespace NSImgStream {


static inline int countr_zero_64_binarysearch(uint64_t x) {
  if (x == 0)
    return std::numeric_limits<uint64_t>::digits;
  // binary search
  int v = 0;
  if (0 == (x & 0x00000000FFFFFFFF)) { v += 32; x >>= 32; }
  if (0 == (x & 0x000000000000FFFF)) { v += 16; x >>= 16; }
  if (0 == (x & 0x00000000000000FF)) { v +=  8; x >>=  8; }
  if (0 == (x & 0x000000000000000F)) { v +=  4; x >>=  4; }
  if (0 == (x & 0x0000000000000003)) { v +=  2; x >>=  2; }
  if (0 == (x & 0x0000000000000001)) { v +=  1; }
  return v;
}


#ifdef MTKCAM_SUPPORT_BUILTIN_CTZ
static inline int countr_zero_64(uint64_t x) {
  if (x == 0)
    return std::numeric_limits<uint64_t>::digits;
#if defined(__LP64__)
  return __builtin_ctzl(x);
#else
  return __builtin_ctzll(x);
#endif
}
#else   // MTKCAM_SUPPORT_BUILTIN_CTZ
#define countr_zero_64 countr_zero_64_binarysearch
#endif  // MTKCAM_SUPPORT_BUILTIN_CTZ


};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_SYS_IMGS_BITOPS_H_
