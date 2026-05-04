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

#ifndef HW_IMGSTREAM_SRC_DRV_COMMON_7SP_INCLUDE_CTRLMETA_TRAW_META_H_
#define HW_IMGSTREAM_SRC_DRV_COMMON_7SP_INCLUDE_CTRLMETA_TRAW_META_H_

#include <stdio.h>
#include <stdlib.h>


/************************************************************************
 * Enum Define
 ************************************************************************/
/**
 * @brief YUV420 select
 */
typedef enum TrawScenarioTag {
  TRAW_SCENARIO_NORMAL, /*!< Normal flow */
  TRAW_SCENARIO_FE = 2, /*!< FE flow */
} TRAW_SCENARIO_TAG;

/**
 * @brief HW ID
 */
typedef enum TrawHWID {
  TRAW_HW_TRAW,  /*!< Select TRAW HW */
  TRAW_HW_LTRAW, /*!< Select LTRAW HW */
} TRAW_HW_ID;

/**
 * @brief Crp dump select
 */
typedef enum TrawCrpDumpSelect {
  TRAW_CRP_LTM, /*!< CRP_LTM */
  TRAW_CRP_HLR, /*!< CRP_HLR */
  TRAW_CRP_LSC, /*!< CRP_LSC */
  TRAW_CRP_DGN, /*!< CRP_DGN */
  TRAW_CRP_OBC, /*!< CRP_OBC */
  TRAW_CRP_FG,  /*!< CRP_FG */
  TRAW_CRP_DM,  /*!< CRP_DM */
  TRAW_CRP_PLNWFG   /*!< CRP_PLNWFG */
} TRAW_CRP_DUMP_SELECT;

/**
 * @brief Prc raw type select
 */
typedef enum TrawPrcRawTypeSelect {
  TRAW_PRC_RAW_TYPE_NONE, /*!< None */
  TRAW_PRC_RAW_TYPE_20B,  /*!< DGN input*/
  TRAW_PRC_RAW_TYPE_16B   /*!< LSC input */
} TRAW_PRC_RAW_TYPE_SELECT;

/**
 * @brief Resizer ratio
 */
typedef enum TrawResizeRatio {
    TRAW_RESIZE_ANYRATIO,    /*!< Any ratio */
    TRAW_RESIZE_DOWN4,       /*!< Down4 */
    TRAW_RESIZE_DOWN2,       /*!< Down2 */
    TRAW_RESIZE_DOWN42       /*!< Down42 */
}TRAW_RESIZE_RATIO;

/*************************************************************************
 * Structure Define
 *************************************************************************/
/**
 * @brief FE info
 */
typedef struct TrawFEInfo {
  unsigned int DSCR_SBIT; /*!< DSCR_SBIT */
  unsigned int TH_C;      /*!< TH_C */
  unsigned int TH_G;      /*!< TH_G */
  unsigned int FLT_EN;    /*!< FLT_EN */
  unsigned int PARAM;     /*!< PARAM */
  unsigned int MODE;      /*!< MODE */
  unsigned int YIDX;      /*!< YIDX */
  unsigned int XIDX;      /*!< XIDX */
  unsigned int START_X;   /*!< START_X */
  unsigned int START_Y;   /*!< START_Y */
  unsigned int IN_HT;     /*!< IN_HT */
  unsigned int IN_WD;     /*!< IN_WD */
} TRAW_FE_INFO;

/**
 * @brief Resizer info
 */
typedef struct TrawResizerInfo {
  unsigned char DRZH2NT2_APL_EN; /*!< DRZH2NT2_APL_EN */
} TRAW_RESIZER_INFO;

/**
 * @brief FE srz
 */
typedef struct TrawFESrz {
  unsigned int SrzId;             /*!< Srz id */
  TRAW_RESIZE_RATIO RszRatio;     /*!< Resize ratio */
  unsigned int InWidth;           /*!< In width */
  unsigned int InHeight;          /*!< In height */
  unsigned int OutWidth;          /*!< Out width */
  unsigned int OutHeight;         /*!< Out height */
  unsigned int CropX;             /*!< Crop X */
  unsigned int CropY;             /*!< Crop Y */
  unsigned int CropFloatX;        /*!< Crop floatX */
  unsigned int CropFloatY;        /*!< Crop floatY */
  unsigned int CropWidth;         /*!< Crop width */
  unsigned int CropHeight;        /*!< Crop height */
} TRAW_FE_SRZ;

/**
 * @brief LTM info
 */
typedef struct TrawLTMInfo {
  unsigned int mLtmRoiEnable;     /*!< LtmRoiEnable */
  unsigned int noncrop_w;         /*!< Noncrop width */
  unsigned int noncrop_h;         /*!< Noncrop height */
  unsigned int offset_x;          /*!< Offset x */
  unsigned int offset_y;          /*!< Offset y */
  unsigned int crop_w;            /*!< Crop width */
  unsigned int crop_h;            /*!< Crop height */
} TRAW_LTM_INFO;

/**
 * @brief ADL info
 */
typedef struct LtrawADLInfo {
  unsigned char ADL_DBG_SEL;      /*!< ADL_DBG_SEL */
} LTRAW_ADL_INFO;

/**
 * @brief ctrl meta usage for traw driver
 */
typedef struct traw_ctrl {
  TRAW_SCENARIO_TAG StreamTag;         /*!< Stream tag */
  TRAW_HW_ID HWID;                     /*!< 0:TRAW, 1:LTRAW */
  TRAW_CRP_DUMP_SELECT CrpDumpSel;     /*!< Crp dump select */
  TRAW_PRC_RAW_TYPE_SELECT PrcRawType; /*!< Processed raw type select */
  TRAW_FE_INFO FEInfo;                 /*!< FE info */
  TRAW_RESIZER_INFO ResizerInfo;       /*!< Resizer info */
  TRAW_FE_SRZ FESrz;                   /*!< FE Resizer info */
  TRAW_LTM_INFO LTMInfo;               /*!< LTM info */
  LTRAW_ADL_INFO ADLInfo;              /*!< ADL info */
} TRAW_CTRL_META;

#endif  // HW_IMGSTREAM_SRC_DRV_COMMON_7SP_INCLUDE_CTRLMETA_TRAW_META_H_
