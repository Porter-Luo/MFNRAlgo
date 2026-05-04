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

#ifndef AAA_AAAHAL_INCLUDE_CCT_CCT_IF_H_
#define AAA_AAAHAL_INCLUDE_CCT_CCT_IF_H_

#include <cct_feature.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 *    @CCT_IF.CPP
 *    CCT_IF provides user to do camera calibration or tuning by means of
 *    mixing following commands. Which involoved with
 *    3A, ISP, sensor, NVRAM, Calibration, ACDK releated.
 *
 *    CCT FW working model is based on ACDK framework, so it is required make
 *    sure ACDKBase object is available before CCTIF Open.
 *
 *    CCT FW presents the following APIs:
 *
 *    CCTIF_Open
 *    CCTIF_Close
 *    CCTIF_Init
 *    CCTIF_DeInit
 *    CCTIF_IOControl
 */

MBOOL CCTIF_Open();

MBOOL CCTIF_Close();

MBOOL CCTIF_Init(MINT32 dev = 1);  // default sensor device = Main Cam

MBOOL CCTIF_DeInit();

MBOOL CCTIF_IOControl(MUINT32 a_u4Ioctl,
                      ACDK_FEATURE_INFO_STRUCT* a_prAcdkFeatureInfo);

MBOOL CCTIF_FeatureCtrl(MUINT32 a_u4Ioctl,
                        MUINT8* puParaIn,
                        MUINT32 u4ParaInLen,
                        MUINT8* puParaOut,
                        MUINT32 u4ParaOutLen,
                        MUINT32* pu4RealParaOutLen);

/**
 *@brief Create ACDK Object
 */
MBOOL CctIF_ACDK_Open();

/**
 *@brief Destory ACDK Object
 */
MBOOL CctIF_ACDK_Close();

/**
 *@brief Initialize
 *@note Must call right after CctIF_ACDK_Open() and before CctIF_ACDK_IOControl
 */
MBOOL CctIF_ACDK_Init();

/**
 *@brief Uninitialize
 */
MBOOL CctIF_ACDK_DeInit();

/**
 *@brief Command interface
 */
MBOOL CctIF_ACDK_IOControl(MUINT32 a_u4Ioctl,
                           ACDK_FEATURE_INFO_STRUCT* a_prAcdkFeatureInfo);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // AAA_AAAHAL_INCLUDE_CCT_CCT_IF_H_
