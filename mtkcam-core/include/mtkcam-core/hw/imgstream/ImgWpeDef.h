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

#ifndef INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IMGWPEDEF_H_
#define INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IMGWPEDEF_H_

#include <mtkcam-interfaces/def/common.h>

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {

struct WPE_CrpInfo {
  MUINT32 x_start_point;
  MUINT32 x_end_point;
  MUINT32 y_start_point;
  MUINT32 y_end_point;
};

struct WPE_SzInfo {
  MUINT32 wd;
  MUINT32 ht;
};

struct WPE_CrpOfstInfo {
  MUINT32 x_start;  // tile align
  MUINT32 hr_int_ofst;
  MUINT32 hr_sub_ofst;
  MUINT32 y_start;  // tile align
  MUINT32 vt_int_ofst;
  MUINT32 vt_sub_ofst;
  MUINT32 wd;
  MUINT32 ht;
};

enum WPE_MODE {
  EWPE_HW_DEFAULT = 0,
  EWPE_MODE_3rdParty = (1UL << 0),
  EWPE_HW_EIS  = (1UL << 1),
  EWPE_HW_TNR  = (1UL << 2),
  EWPE_HW_LITE  = (1UL << 3),
  // isp7, no use
  EWPE_MODE_WPEO,
  EWPE_MODE_MDP,
  EWPE_MODE_ISP,
};

enum RGB_MODE {
  EWPE_RGB_ODD_LINE = 0,
  EWPE_RGB_EVEN_LINE,
  EWPE_TOTAL_RGB_MODE
};

enum EXTRA_FEATURE_INDEX {
  EWPE_NONE = 0,
  EWPE_PSP_BORDER_COLOR = (1UL << 0),  // user defined psp border / isp7.0 only
  EWPE_MVMAP = (1UL << 1),        // map to WPE is mv map
  EWPE_DEBUG_WPEO = (1UL << 2),   // dl, dump as dl content
  EWPE_IROI = (1UL << 3),         // input ROI
  EWPE_VGENIN_OFST = (1UL << 4),  // vgen_in ofst
  EWPE_TOTAL_INDEX
};

enum PSP_TABLE_SEL {
  PSP_TABLE_DEFAULT = 0,  // default value is TABLE 2 before ISP 7
  //
  PSP_TABLE_ISP_1,  // ISP generation based table1
  PSP_TABLE_ISP_2,  // ISP generation based table2
  PSP_TABLE_ISP_3,  // ISP generation based table3
  //
  PSP_TABLE_USER_DEFINE,  // no use
  PSP_TABLE_0,
  PSP_TABLE_1,
  PSP_TABLE_MAX
};

struct WpePspCoef {
  MUINT32 PSP_COEF0;
  MUINT32 PSP_COEF2;
  MUINT32 PSP_COEF4;
  MUINT32 PSP_COEF6;
  MUINT32 PSP_COEF8;
  MUINT32 PSP_COEF10;
  MUINT32 PSP_COEF12;
  MUINT32 PSP_COEF14;
  MUINT32 PSP_COEF16;
  MUINT32 PSP_COEF18;
  MUINT32 PSP_COEF20;
  MUINT32 PSP_COEF22;
  MUINT32 PSP_COEF24;
  MUINT32 PSP_COEF26;
  MUINT32 PSP_COEF28;
  MUINT32 PSP_COEF30;
  MUINT32 PSP_COEF32;
  MUINT32 PSP_COEF34;
  MUINT32 PSP_COEF36;
  MUINT32 PSP_COEF38;
  MUINT32 PSP_COEF40;
  MUINT32 PSP_COEF42;
  MUINT32 PSP_COEF44;
  MUINT32 PSP_COEF46;
  MUINT32 PSP_COEF48;
  MUINT32 PSP_COEF50;
  MUINT32 PSP_COEF52;
  MUINT32 PSP_COEF54;
  MUINT32 PSP_COEF56;
  MUINT32 PSP_COEF58;
  MUINT32 PSP_COEF60;
  MUINT32 PSP_COEF62;
  MUINT32 PSP_COEF64;
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace NSImgStream
};      // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IMGWPEDEF_H_
