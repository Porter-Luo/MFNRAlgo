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

#ifndef HW_IMGSTREAM_SRC_DRV_COMMON_7SP_INCLUDE_CTRLMETA_PQDIP_META_H_
#define HW_IMGSTREAM_SRC_DRV_COMMON_7SP_INCLUDE_CTRLMETA_PQDIP_META_H_

#include <stdio.h>
#include <stdlib.h>

/**
 * @brief HW ID
 */
typedef enum PQDIPHWID {
  PQDIP_HW_A = 0, /*!< Select PQDIP HW A */
  PQDIP_HW_B,     /*!< Select PQDIP HW B */
  PQDIP_HW_MAX
} PQDIP_HW_ID;

/******************************************************************************
 * @struct IMG_PRroFile_Enum
 *
 * @brief Img_ProFile_Enum. copy from
 *"mtkcam\include\mtkcam\hw\imgstream\IImgStreamDef.h"
 ******************************************************************************/
enum IMG_PROFILE_ENUM {
  IMG_PROFILE_DEFAULT,
  IMG_PROFILE_JPEG = IMG_PROFILE_DEFAULT,
  IMG_PROFILE_FULL_BT601 = IMG_PROFILE_JPEG,
  IMG_PROFILE_BT601,  // Limited range
  IMG_PROFILE_BT709,
  IMG_PROFILE_BT2020,       // not support for output
  IMG_PROFILE_P3,           // not support for output
  IMG_PROFILE_FULL_BT709,   // not support for output
  IMG_PROFILE_FULL_BT2020,  // not support for output
  IMG_PROFILE_FULL_P3       // not support for output
};

struct pqportinfo {
  unsigned int mWdmaoPQIdx;
  uint64_t mWdmaoUserString;
  unsigned int mWdmaoBypassCrop;  // 0: refine crop, 1: bypass crop
  unsigned int mWrotoPQIdx;
  uint64_t mWrotoUserString;
  unsigned int mWrotoBypassCrop;  // 0: refine crop, 1: bypass crop
};

struct slk_pqdip_ctrl_t {
  uint32_t PQ_CROP_EN;
  uint32_t PQ_CROP_X;
  uint32_t PQ_CROP_Y;
  uint32_t PQ_CROP_WD;
  uint32_t PQ_CROP_HT;
  uint32_t PQ_OUT_WD;
  uint32_t PQ_OUT_HT;
};

/**
 * @brief ctrl meta usage for pqdip driver
 */
typedef struct pqdip_ctrl {
  PQDIP_HW_ID HWID; /*!< 0:PQDIP_HW_A, 1:PQDIP_HW_B */
  enum IMG_PROFILE_ENUM inProfile;
  // PQDIP_HW_A
  enum IMG_PROFILE_ENUM outProfile_a;
  // PQDIP_HW_B
  enum IMG_PROFILE_ENUM outProfile_b;
  struct slk_pqdip_ctrl_t slk_ctrl[PQDIP_HW_MAX];
  struct pqportinfo pqidxinfo;
} PQDIP_CTRL_META;

#endif  // HW_IMGSTREAM_SRC_DRV_COMMON_7SP_INCLUDE_CTRLMETA_PQDIP_META_H_
