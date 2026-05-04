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

#ifndef AAA_COMMON_FLASH_MGR_FLASH_CCT_H_
#define AAA_COMMON_FLASH_MGR_FLASH_CCT_H_

#include <flash_db_interface_control.h>
#include <flash_db_general_type.h>

/***********************************************************
 * Define macros
 **********************************************************/
/* Flash calibration file path & name */
#define FLASH_PATH_CALI_ALL_TXT "/data/vendor/flash/cali_all.txt"
#define FLASH_PATH_CALI_AE_TXT "/data/vendor/flash/cali_ae.txt"
#define FLASH_PATH_ENG_TABLE_TXT "/data/vendor/flash/eng_table.txt"
#define FLASH_PATH_GAIN_TABLE_TXT "/data/vendor/flash/gain_table.txt"
#define FLASH_PATH_FLASH_CALI_RESULT "/data/vendor/flash/flash_cali_result"

/* Flash calibration property name */
#define FLASH_CALI_NUM "vendor.flash_cali_num"
#define FLASH_CALI_DUTY "vendor.flash_cali_duty"
#define FLASH_CALI_DUTYLT "vendor.flash_cali_dutylt"

#define FLASH_CALI_EXP "vendor.flash_cali_exp"
#define FLASH_CALI_AFE "vendor.flash_cali_afe"
#define FLASH_CALI_ISP "vendor.flash_cali_isp"

#define FLASH_CALI_EXP_BASE "vendor.flash_cali_exp_base"
#define FLASH_CALI_AFE_BASE "vendor.flash_cali_afe_base"
#define FLASH_CALI_ISP_BASE "vendor.flash_cali_isp_base"

/* Flash calibration AE */
#define FLASH_CALI_AE_MAX_CYCLE 20
#define FLASH_CALI_AE_CYCLE_FRAME 40
#define FLASH_CALI_AE_POST_FRAME 35
#define FLASH_CALI_RE_AE_MAX_CYCLE 5

#define FLASH_CALI_AFE_MAX_RATIO 8
#define FLASH_CALI_ISP_MAX_RATIO 8

/* Flash calibration state */
#define FLASH_CALI_STATE_INIT 0
#define FLASH_CALI_STATE_AE 1
#define FLASH_CALI_STATE_AE_POST 2
#define FLASH_CALI_STATE_RUN 3
#define FLASH_CALI_STATE_END 4
#define FLASH_CALI_STATE_UNINIT 5

enum {
  e_AeTooDark = -100,
  e_SensorSetFail = -99,
  e_AeIsTooLong = -98,
  e_ObjIsFar = -97,
  e_LightSourceNotConstant = -96,
  e_NvramError = -95,
};
int cmpCaliData(const void* a, const void* b);

#endif  // AAA_COMMON_FLASH_MGR_FLASH_CCT_H_
