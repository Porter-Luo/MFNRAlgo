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

#ifndef INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_CDEFS_IMGSYS_CONTROL_META_H_
#define INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_CDEFS_IMGSYS_CONTROL_META_H_

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
#include <sstream>
#include <string>
#endif

#include "mtkcam-core/hw/imgstream/cdefs/imgsys_control_meta_common.h"
#include "mtkcam-core/hw/imgstream/cdefs/imgsys_control_meta_wpe.h"


/**
 * @struct imgsys_control_meta
 *
 * @brief The definition of imgsys control meta.
 *
 * @var top     The top control part of this struct. Users can just clear
 *              the top part (instead of clearing the whole struct) like this:
 *                  struct imgsys_control_meta ctrlmeta;
 *                  memset(&ctrlmeta.top, 0, sizeof(ctrlmeta.top));
 *
 * @var common  The common part of control meta.
 * @var wpe     The wpe part of control meta.
 * @var traw    The traw part of control meta.
 */
struct imgsys_control_meta {
  struct {
    struct imgsys_control_meta_common  common;
    struct imgsys_control_meta_top_wpe wpe;
//    union {
//      uint8_t                         enables[7];
//      struct {
//        uint8_t                       enable_wpe[2];
//        uint8_t                       enable_traw[1];
//        uint8_t                       enable_dip[1];
//        uint8_t                       enable_pqdip[1];
//        uint8_t                       enable_me[1];
//        uint8_t                       enable_adl[1];
//      };
//    };
  } top;

//  struct imgsys_control_meta_wpe      wpe[2];
//  struct imgsys_control_meta_traw     traw[1];
//  struct imgsys_control_meta_dip      dip[1];
//  struct imgsys_control_meta_pqdip    pqdip[1];
//  struct imgsys_control_meta_me       me[1];
//  struct imgsys_control_meta_adl      adl[1];
};

#ifdef __cplusplus
static_assert(std::is_standard_layout<imgsys_control_meta>::value);
static_assert(sizeof(imgsys_control_meta::top) ==
              sizeof(imgsys_control_meta_common) +
              sizeof(imgsys_control_meta_top_wpe) + 0);
#endif


#endif  // INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_CDEFS_IMGSYS_CONTROL_META_H_
