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

#define LOG_TAG "cctsvr_if"

extern "C" {
#include <linux/fb.h>
#include <linux/kd.h>
#include <linux/mtkfb.h>
}

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <AcdkTypes.h>

#include <pthread.h>
#include <cct_server.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
/*
 *    @CCT_IF.CPP
 *    CCT_IF provides user to do camera calibration or tuning by means of
 *    mixing following commands. Which involoved with
 *    3A, ISP, sensor, NVRAM, Calibration, ACDK releated.
 *
 *    CCT FW working model is based on ACDK framework, so it is required make
 *    sure AcdkCctBase object is available before CCTIF Open.
 *
 *    CCT FW presents the following APIs:
 *
 *    CCTIF_Open
 *    CCTIF_Close
 *    CCTIF_Init
 *    CCTIF_DeInit
 *    CCTIF_IOControl
 */

/***************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_CCT_BASIC);
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
/***************************************************************************/

CctServer* gpCctSvrObj = NULL;
MBOOL gbCaptureCallback = MFALSE;

#ifdef __cplusplus
extern "C" {
#endif

MBOOL CctSvrIF_Init(MINT32 sensorID) {
  MY_LOGD("+");

  if (gpCctSvrObj == NULL)
    gpCctSvrObj = new CctServer(sensorID);
  else
    MY_LOGD("CctServer already exist, CaptureCallback flag=%s",
            gbCaptureCallback ? "true" : "false");

  MY_LOGD("-");

  return /*err*/ MTRUE;
}

MBOOL CctSvrIF_DeInit() {
  MY_LOGD("+");

  if (gpCctSvrObj == NULL) {
    return MFALSE;
  } else if (gbCaptureCallback) {
    MY_LOGD("Capture callback, don't delete CctServer");
  } else {
    delete gpCctSvrObj;
    gpCctSvrObj = NULL;
  }

  MY_LOGD("-");
  return MTRUE;
}

MBOOL CctSvrIF_Ctrl(MUINT32 cmd) {
  MY_LOGD("+: cmd = 0x%x", cmd);

  if (gpCctSvrObj == NULL) {
    MY_LOGD("no CctServer object");
    return MFALSE;
  } else if (gbCaptureCallback) {
    MY_LOGD("Capture callback, don't call CctServer thread");
  } else {
    gpCctSvrObj->CCT_ServerCtrl((CCT_SVR_CTL_T)cmd);
  }

  MY_LOGD("-");

  return MTRUE;
}

#ifdef __cplusplus
}  // extern "C"
#endif
