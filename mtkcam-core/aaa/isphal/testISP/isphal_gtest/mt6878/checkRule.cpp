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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
// #include <json/MyTypes.h>
#include <checkRule_note.h>
#include <checkRule_reg.h>
#include <aaa/isphal/testISP/isphal_gtest/mt6878/checkRule.h>

int32_t CheckTuningCamsys(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  if (CheckTuningCamsysCCMReg(meta) == -1) {
    printf("\t\t\tCheck CCM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysDMReg(meta) == -1) {
    printf("\t\t\tCheck DM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysDRZH2NReg(meta) == -1) {
    printf("\t\t\tCheck DRZH2N Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysDRZS4NReg(meta) == -1) {
    printf("\t\t\tCheck DRZS4N Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysLSCReg(meta) == -1) {
    printf("\t\t\tCheck LSC Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysLTMSReg(meta) == -1) {
    printf("\t\t\tCheck LTMS Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysRNRReg(meta) == -1) {
    printf("\t\t\tCheck RNR Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysRNRNote(meta) == -1) {
    printf("\t\t\tCheck RNR Note FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysBPCReg(meta) == -1) {
    printf("\t\t\tCheck BPC Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysFUSReg(meta) == -1) {
    printf("\t\t\tCheck FUS Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysG2CReg(meta) == -1) {
    printf("\t\t\tCheck G2C Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysG2CNote(meta) == -1) {
    printf("\t\t\tCheck G2C Note FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysHLRReg(meta) == -1) {
    printf("\t\t\tCheck HLR Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysLTMReg(meta) == -1) {
    printf("\t\t\tCheck LTM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysOBCReg(meta) == -1) {
    printf("\t\t\tCheck OBC Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysQBPCReg(meta) == -1) {
    printf("\t\t\tCheck QBPC Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysQRMReg(meta) == -1) {
    printf("\t\t\tCheck QRM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysRGBWMReg(meta) == -1) {
    printf("\t\t\tCheck RGBWM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysTCYReg(meta) == -1) {
    printf("\t\t\tCheck TCY Reg FAIL\n");
    ret = -1;
  }
  return ret;
}

int32_t CheckTuningImgsys(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  if (CheckTuningImgsysCCMReg(meta) == -1) {
    printf("\t\t\tCheck CCM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysCNRReg(meta) == -1) {
    printf("\t\t\tCheck CNR Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysDMReg(meta) == -1) {
    printf("\t\t\tCheck DM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysDRZ8TReg(meta) == -1) {
    printf("\t\t\tCheck DRZ8T Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysDRZF2NReg(meta) == -1) {
    printf("\t\t\tCheck DRZF2N Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysDRZH2NReg(meta) == -1) {
    printf("\t\t\tCheck DRZH2N Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysDRZS4NReg(meta) == -1) {
    printf("\t\t\tCheck DRZS4N Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysEEReg(meta) == -1) {
    printf("\t\t\tCheck EE Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysLSCReg(meta) == -1) {
    printf("\t\t\tCheck LSC Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysLTMSReg(meta) == -1) {
    printf("\t\t\tCheck LTMS Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysMEMMReg(meta) == -1) {
    printf("\t\t\tCheck MEMM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysMEReg(meta) == -1) {
    printf("\t\t\tCheck ME Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysMENote(meta) == -1) {
    printf("\t\t\tCheck ME Note FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysRNRReg(meta) == -1) {
    printf("\t\t\tCheck RNR Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysRNRNote(meta) == -1) {
    printf("\t\t\tCheck RNR Note FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysSNRSReg(meta) == -1) {
    printf("\t\t\tCheck SNRS Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysSNRReg(meta) == -1) {
    printf("\t\t\tCheck SNR Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysTDSHPReg(meta) == -1) {
    printf("\t\t\tCheck TDSHP Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysTDSHPNote(meta) == -1) {
    printf("\t\t\tCheck TDSHP Note FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysTNCSReg(meta) == -1) {
    printf("\t\t\tCheck TNCS Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysTNCReg(meta) == -1) {
    printf("\t\t\tCheck TNC Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysTNRReg(meta) == -1) {
    printf("\t\t\tCheck TNR Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysURZ6TReg(meta) == -1) {
    printf("\t\t\tCheck URZ6T Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysURZ6TNote(meta) == -1) {
    printf("\t\t\tCheck URZ6T Note FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysAKSReg(meta) == -1) {
    printf("\t\t\tCheck AKS Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysBPCReg(meta) == -1) {
    printf("\t\t\tCheck BPC Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysCSMCSReg(meta) == -1) {
    printf("\t\t\tCheck CSMCS Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysG2CReg(meta) == -1) {
    printf("\t\t\tCheck G2C Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysG2CNote(meta) == -1) {
    printf("\t\t\tCheck G2C Note FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysHLRReg(meta) == -1) {
    printf("\t\t\tCheck HLR Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysLTMReg(meta) == -1) {
    printf("\t\t\tCheck LTM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysOBCReg(meta) == -1) {
    printf("\t\t\tCheck OBC Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysQBPCReg(meta) == -1) {
    printf("\t\t\tCheck QBPC Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysQRMReg(meta) == -1) {
    printf("\t\t\tCheck QRM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysRECReg(meta) == -1) {
    printf("\t\t\tCheck REC Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysRGBWMReg(meta) == -1) {
    printf("\t\t\tCheck RGBWM Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysTCYReg(meta) == -1) {
    printf("\t\t\tCheck TCY Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysWBReg(meta) == -1) {
    printf("\t\t\tCheck WB Reg FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysWPEReg(meta) == -1) {
    printf("\t\t\tCheck WPE Reg FAIL\n");
    ret = -1;
  }
  return ret;
}
