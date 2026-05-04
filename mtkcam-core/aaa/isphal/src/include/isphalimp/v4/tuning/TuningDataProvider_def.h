/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNING_TUNINGDATAPROVIDER_DEF_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNING_TUNINGDATAPROVIDER_DEF_H_

// stl
#include <type_traits>

namespace mtk {
namespace isphal {
namespace v1_0 {

// ISP group based ID, describes all SubGroupId. If derived ISP block is not
// built in all pipeline, do not inherit this base class.
struct IspGroupTypeBase {
  enum SubGroupId {
    SubGroupId_Undefined = 0,
    SubGroupId_R1,
     SubGroupId_R2,
     SubGroupId_R3,
     SubGroupId_R4,
     SubGroupId_R5,
     SubGroupId_R6,
     SubGroupId_R7,
     SubGroupId_R8,
     SubGroupId_R11,
     SubGroupId_R12,
     SubGroupId_O1,
     SubGroupId_O2,
     SubGroupId_O3,
     SubGroupId_O4,
     SubGroupId_O5,
     SubGroupId_O6,
     SubGroupId_T1,
     SubGroupId_T2,
     SubGroupId_T3,
     SubGroupId_T4,
     SubGroupId_T5,
     SubGroupId_T6,
     SubGroupId_T7,
     SubGroupId_T8,
     SubGroupId_T9,
     SubGroupId_D1,
     SubGroupId_D2,
     SubGroupId_D3,
     SubGroupId_P1A,
     SubGroupId_P1B,
     SubGroupId_E1A,
     SubGroupId_E1B,
     SubGroupId_E1C,
     SubGroupId_Mraw,
     SubGroupId_Mfb,
     SubGroupId_Mss,
  };

  constexpr inline static size_t subGroupId2Idx(SubGroupId gid) {
    if (gid == SubGroupId_Undefined)
      return SIZE_MAX;
    return gid - 1;
  }

  constexpr inline static size_t subGroupId2CtrlIdx(SubGroupId gid) {
    switch (gid) {
      case SubGroupId_R1:
        return 0;
      case SubGroupId_R2:
        return 1;
      case SubGroupId_R3:
        return 2;
      case SubGroupId_T1:
        return 3;
      default:
        return 0;
    }
    return 0;
  }
};

};  // namespace v1_0
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNING_TUNINGDATAPROVIDER_DEF_H_
