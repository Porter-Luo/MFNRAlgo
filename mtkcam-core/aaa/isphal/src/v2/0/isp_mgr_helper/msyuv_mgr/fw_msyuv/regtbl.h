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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_H_

#include <regtbl_msyuv_top.h>
#include <regtbl_msyuv_mssnr.h>
#include <regtbl_msyuv_mssnrs.h>
#include <regtbl_msyuv_mscnr.h>
#include <regtbl_msyuv_msabf.h>
#include <regtbl_msyuv_msccr.h>
#include <regtbl_msyuv_msee.h>
#include <regtbl_sw_tnr.h>
#include <regtbl_snr.h>
#include <regtbl_snrs.h>
#include <regtbl_cnr.h>
#include <regtbl_abf.h>
#include <regtbl_ccr.h>
#include <regtbl_ee.h>
#include <string>

#define REGTBL_TO_DECLARE_0(REG) int REG;
#define REGTBL_TO_DECLARE_1(REG) std::string REG;
#define REGTBL_TO_DECLARE_2(REG) float REG;
#define REGTBL_TO_DECLARE(PREFIX, b, c, d, REG, GROUP, SWCLS, TYPE, \
                          DEF, MIN, MAX) \
  REGTBL_TO_DECLARE_##TYPE(PREFIX##REG)

#define REGTBL_TO_INIT(PREFIX, b, c, d, REG, GROUP, SWCLS, TYPE, \
                       DEF, MIN, MAX) \
  PREFIX##REG = DEF;

#define REGTBL_TO_ASSIGN(LPREFIX, RPREFIX, c, d, REG, GROUP, SWCLS, TYPE, \
                         DEF, MIN, MAX) \
  LPREFIX##REG = RPREFIX##REG;

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_H_
