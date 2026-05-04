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

#ifndef AAA_COMMON_AE_MGR_COMMON_TYPES_H_
#define AAA_COMMON_AE_MGR_COMMON_TYPES_H_

#include <stdint.h>

// +++ basic type
#ifndef MINT8
typedef signed char MINT8;
#endif

#ifndef MUINT8
typedef unsigned char MUINT8;
#endif

#ifndef MINT16
typedef int16_t MINT16;
#endif

#ifndef MUINT16
typedef uint16_t MUINT16;
#endif

#ifndef MINT32
typedef signed int MINT32;
#endif

#ifndef MUINT32
typedef unsigned int MUINT32;
#endif

#ifndef MINT64
typedef int64_t MINT64;
#endif

#ifndef MUINT64
typedef uint64_t MUINT64;
#endif

#ifndef MINT
typedef signed int MINT;
#endif

#ifndef MUINT
typedef unsigned int MUINT;
#endif

#ifndef MINTPTR
typedef intptr_t MINTPTR;
#endif

#ifndef MUINTPTR
typedef uintptr_t MUINTPTR;
#endif

#ifndef MVOID
typedef void MVOID;
#endif

#ifndef MFLOAT
typedef float MFLOAT;
#endif

#ifndef MDOUBLE
typedef double MDOUBLE;
#endif

#ifndef MBOOL
typedef int MBOOL;
#endif

#ifndef MTRUE
#define MTRUE 1
#endif

#ifndef MFALSE
#define MFALSE 0
#endif

#ifndef MNULL
#define MNULL 0
#endif

#ifndef MRESULT
typedef MINT32 MRESULT;
#endif

#ifndef S_AE_OK
#define S_AE_OK 0
#endif

#define PROPERTY_VALUE_MAX 256

// AE log level
typedef enum {
  /* AE LOG LEVEL*/
  AE_LOG_LV_0 = 0,
  AE_LOG_LV_1 = 1,
  AE_LOG_LV_2 = 2,
  AE_LOG_LV_3 = 4,
  AE_LOG_LV_MAX
} AE_LOG_LEVEL_T;

#ifndef ABS
#define ABS(x) (((x) > 0) ? (x) : (-1 * (x)))
#endif

#endif  // AAA_COMMON_AE_MGR_COMMON_TYPES_H_
