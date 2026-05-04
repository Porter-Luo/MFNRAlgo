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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_FW_MSYUV_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_FW_MSYUV_H_

#include <regtbl.h>

enum MsyuvMode {
  MSYUV_MFNR = 0,
  MSYUV_MCNR,
  MSYUV_LPNR,
  MSYUV_MODE_COUNT
};

enum MsyuvDsMode {
  MSYUV_DS2 = 0,
  MSYUV_DS4,
  MSYUV_DS42,
  MSYUV_DS_MODE_COUNT
};

struct RegisterMsyuvTop {
  REGTBL_MSYUV_TOP(REGTBL_TO_DECLARE, MSYUV_, , , )
};

struct RegisterMsyuvMssnr {
  REGTBL_MSYUV_MSSNR_F0(REGTBL_TO_DECLARE, MSYUV_F0_SNR_, , , )
  REGTBL_MSYUV_MSSNR_F1(REGTBL_TO_DECLARE, MSYUV_F1_SNR_, , , )
  REGTBL_MSYUV_MSSNR_F2(REGTBL_TO_DECLARE, MSYUV_F2_SNR_, , , )
  REGTBL_MSYUV_MSSNR_F3(REGTBL_TO_DECLARE, MSYUV_F3_SNR_, , , )
  REGTBL_MSYUV_MSSNR_F4(REGTBL_TO_DECLARE, MSYUV_F4_SNR_, , , )
  REGTBL_MSYUV_MSSNR_F5(REGTBL_TO_DECLARE, MSYUV_F5_SNR_, , , )
};

struct ParamMsyuvMssnr {
  struct Param {
    int _TNR_IN_Y_STD;
    REGTBL_MSYUV_MSSNR_F1(REGTBL_TO_DECLARE, _, , , )
  };
  Param F[6];
};

struct RegisterMsyuvMssnrs {
  REGTBL_MSYUV_MSSNRS_F0(REGTBL_TO_DECLARE, MSYUV_F0_SNRS_, , , )
  REGTBL_MSYUV_MSSNRS_F1(REGTBL_TO_DECLARE, MSYUV_F1_SNRS_, , , )
  REGTBL_MSYUV_MSSNRS_F2(REGTBL_TO_DECLARE, MSYUV_F2_SNRS_, , , )
  REGTBL_MSYUV_MSSNRS_F3(REGTBL_TO_DECLARE, MSYUV_F3_SNRS_, , , )
  REGTBL_MSYUV_MSSNRS_F4(REGTBL_TO_DECLARE, MSYUV_F4_SNRS_, , , )
  REGTBL_MSYUV_MSSNRS_F5(REGTBL_TO_DECLARE, MSYUV_F5_SNRS_, , , )
};

struct ParamMsyuvMssnrs {
  struct Param {
    REGTBL_MSYUV_MSSNRS_F1(REGTBL_TO_DECLARE, _, , , )
  };
  Param F[6];
};

struct RegisterMsyuvMscnr {
  REGTBL_MSYUV_MSCNR_F0(REGTBL_TO_DECLARE, MSYUV_F0_CNR_, , , )
  REGTBL_MSYUV_MSCNR_F1(REGTBL_TO_DECLARE, MSYUV_F1_CNR_, , , )
  REGTBL_MSYUV_MSCNR_F2(REGTBL_TO_DECLARE, MSYUV_F2_CNR_, , , )
  REGTBL_MSYUV_MSCNR_F3(REGTBL_TO_DECLARE, MSYUV_F3_CNR_, , , )
  REGTBL_MSYUV_MSCNR_F4(REGTBL_TO_DECLARE, MSYUV_F4_CNR_, , , )
  REGTBL_MSYUV_MSCNR_F5(REGTBL_TO_DECLARE, MSYUV_F5_CNR_, , , )
};

struct ParamMsyuvMscnr {
  struct Param {
    REGTBL_MSYUV_MSCNR_F1(REGTBL_TO_DECLARE, _, , , )
  };
  Param F[6];
};

struct RegisterMsyuvMsabf {
  REGTBL_MSYUV_MSABF_F0(REGTBL_TO_DECLARE, MSYUV_F0_ABF_, , , )
  REGTBL_MSYUV_MSABF_F1(REGTBL_TO_DECLARE, MSYUV_F1_ABF_, , , )
  REGTBL_MSYUV_MSABF_F2(REGTBL_TO_DECLARE, MSYUV_F2_ABF_, , , )
  REGTBL_MSYUV_MSABF_F3(REGTBL_TO_DECLARE, MSYUV_F3_ABF_, , , )
  REGTBL_MSYUV_MSABF_F4(REGTBL_TO_DECLARE, MSYUV_F4_ABF_, , , )
  REGTBL_MSYUV_MSABF_F5(REGTBL_TO_DECLARE, MSYUV_F5_ABF_, , , )
};

struct ParamMsyuvMsabf {
  struct Param {
    REGTBL_MSYUV_MSABF_F1(REGTBL_TO_DECLARE, _, , , )
  };
  Param F[6];
};

struct RegisterMsyuvMsccr {
  REGTBL_MSYUV_MSCCR_F0(REGTBL_TO_DECLARE, MSYUV_F0_CCR_, , , )
  REGTBL_MSYUV_MSCCR_F1(REGTBL_TO_DECLARE, MSYUV_F1_CCR_, , , )
  REGTBL_MSYUV_MSCCR_F2(REGTBL_TO_DECLARE, MSYUV_F2_CCR_, , , )
  REGTBL_MSYUV_MSCCR_F3(REGTBL_TO_DECLARE, MSYUV_F3_CCR_, , , )
  REGTBL_MSYUV_MSCCR_F4(REGTBL_TO_DECLARE, MSYUV_F4_CCR_, , , )
  REGTBL_MSYUV_MSCCR_F5(REGTBL_TO_DECLARE, MSYUV_F5_CCR_, , , )
};

struct ParamMsyuvMsccr {
  struct Param {
    REGTBL_MSYUV_MSCCR_F1(REGTBL_TO_DECLARE, _, , , )
  };
  Param F[6];
};

struct RegisterMsyuvMsee {
  REGTBL_MSYUV_MSEE_F0(REGTBL_TO_DECLARE, MSYUV_F0_EE_, , , )
  REGTBL_MSYUV_MSEE_F1(REGTBL_TO_DECLARE, MSYUV_F1_EE_, , , )
  REGTBL_MSYUV_MSEE_F2(REGTBL_TO_DECLARE, MSYUV_F2_EE_, , , )
  REGTBL_MSYUV_MSEE_F3(REGTBL_TO_DECLARE, MSYUV_F3_EE_, , , )
  REGTBL_MSYUV_MSEE_F4(REGTBL_TO_DECLARE, MSYUV_F4_EE_, , , )
  REGTBL_MSYUV_MSEE_F5(REGTBL_TO_DECLARE, MSYUV_F5_EE_, , , )
};

struct ParamMsyuvMsee {
  struct Param {
    REGTBL_MSYUV_MSEE_F1(REGTBL_TO_DECLARE, _, , , )
  };
  Param F[6];
};

struct RegisterSwTnr {
  REGTBL_SW_TNR(REGTBL_TO_DECLARE, TNR_, , , )
};

struct RegisterSnr {
  REGTBL_SNR(REGTBL_TO_DECLARE, SNR_, , , )
};

struct RegisterSnrs {
  REGTBL_SNRS(REGTBL_TO_DECLARE, SNRS_, , , )
};

struct RegisterCnr {
  REGTBL_CNR(REGTBL_TO_DECLARE, CNR_, , , )
};

struct RegisterAbf {
  REGTBL_ABF(REGTBL_TO_DECLARE, CNR_, , , )
};

struct RegisterCcr {
  REGTBL_CCR(REGTBL_TO_DECLARE, CNR_, , , )
};

struct RegisterEe {
  REGTBL_EE(REGTBL_TO_DECLARE, EE_, , , )
};

void fwMsyuvCore(const RegisterMsyuvTop    &iRegMsyuvTop,
                 const RegisterMsyuvMssnr  &iRegMsyuvMssnr,
                 const RegisterMsyuvMssnrs &iRegMsyuvMssnrs,
                 const RegisterMsyuvMscnr  &iRegMsyuvMscnr,
                 const RegisterMsyuvMsabf  &iRegMsyuvMsabf,
                 const RegisterMsyuvMsccr  &iRegMsyuvMsccr,
                 const RegisterMsyuvMsee   &iRegMsyuvMsee,
                 const RegisterSwTnr       &iRegSwTnr,
                 RegisterSnr               &oRegSnr,
                 RegisterSnrs              &oRegSnrs,
                 RegisterCnr               &oRegCnr,
                 RegisterAbf               &oRegAbf,
                 RegisterCcr               &oRegCcr,
                 RegisterEe                &oRegEe,
                 int                        scale);

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_FW_MSYUV_H_
