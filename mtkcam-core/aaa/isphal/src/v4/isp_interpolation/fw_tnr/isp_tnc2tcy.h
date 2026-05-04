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

#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_TNR_ISP_TNC2TCY_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_TNR_ISP_TNC2TCY_H_

// #define LOCAL_CODE

#ifndef LOCAL_CODE
#include <aaa_types.h>
#else
typedef unsigned int uint32_t;
#endif /* #ifndef LOCAL_CODE */

#include <stdlib.h>
#if defined(__ANDROID__) || defined(ANDROID)
#define ENABLE_GGM_TABLE_1024_NEON 1
#endif

class isp_tnc2tcy {
 public:
  isp_tnc2tcy() {
    //  # 0: gamma 1: log 2: linear
    iDomain = 1;
    iNodeNum = 64;
    pSrcTable = nullptr;
    pOutTable = nullptr;
    pGGMTable = nullptr;
    pIGGMTable = nullptr;
    iLceTableSize = 17;
    pLceIn = nullptr;
    pLceOut = nullptr;
    iMaxOutput = 255;
    pTmpBuffer = nullptr;
    ggm_tmp = nullptr;
    iggm_tmp = nullptr;
    enc_buff_tmp = nullptr;
  }

  ~isp_tnc2tcy() {
    if (ggm_tmp)
      free(ggm_tmp);
    if (iggm_tmp)
      free(iggm_tmp);
    if (enc_buff_tmp)
      free(enc_buff_tmp);
    if (pTmpBuffer)
      free(pTmpBuffer);
  }

  void tnc2tcy_interface(int domain,
                         uint32_t* pGgmTable,
                         int iGgmTableSize,
                         uint32_t* pIggmTalbe,
                         int iIggmTableSize,
                         int32_t* pGtmCurve,
                         int* pOutTable);
  void InterpolationTmpBuffer();
  void Core();
  void Ext_to_GGM_TABLE_SIZE_256(
      int* enc_buff);  // For compatiable. Convert gamma table with 192 control
  // points to 256 control points.
  void Ext_to_IGGM_TABLE_SIZE_256(
      int* enc_buff);  // For compatiable. Convert gamma table with 192 control
  // points to 256 control points.
  void Decode_GGM_TABLE_SIZE_1024(int in_out_same_flag, int* input, int* adr1);
  void Decode_IGGM_TABLE_SIZE_64(int in_out_same_flag, int* input, int* adr1);

  void SetGGMTable(int* pTable) { pGGMTable = pTable; }
  void SetIGGMTable(int* pTable) { pIGGMTable = pTable; }
  void SetIO(int* pSrc, int* pOut, int iLength) {
    pSrcTable = pSrc;
    pOutTable = pOut;
    iNodeNum = iLength;
  }
  void SetCurveMappingTable(int* pIn, int* pOut, int iLength) {
    pLceIn = pIn;
    pLceOut = pOut;
    iLceTableSize = iLength;
  }
  void SetMaxOutput(int i) { iMaxOutput = i; }
  void SetDomain(int d) { iDomain = d; }

 private:
  // IO
  int iNodeNum;
  int* pSrcTable;
  int* pOutTable;
  int* pGGMTable;
  int* pIGGMTable;
  int iLceTableSize;
  int* pLceIn;
  int* pLceOut;
  int iMaxOutput;
  //  # 0: gamma 1: log 2: linear
  int iDomain;

  // intermediate
  float* pTmpBuffer;
  int* ggm_tmp;
  int* iggm_tmp;
  int* enc_buff_tmp;
};

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_TNR_ISP_TNC2TCY_H_
