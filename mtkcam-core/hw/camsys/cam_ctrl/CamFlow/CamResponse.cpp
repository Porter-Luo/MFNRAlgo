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

#define LOG_TAG "MtkCam/CamCtrl"

#include "../../../../hw/camsys/cam_ctrl/CamFlow/CamResponse.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamResponse Implementation
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 * CamResponse<CamOperation_Simple, CAM_EVT_SOF, CAM_CASE_DEF>
 ******************************************************************************/
template <>
void CamResponse<CamOperation_Simple, CAM_EVT_SOF, CAM_CASE_DEF>::exe(void) {
  LL3("Simple CAM_EVT_SOF, CAM_CASE_DEF");
  U_if(!mpOpFactory) return;
  CamOperation_Simple camOp(mpOpFactory->get(),
                            JobOperation::Cfg(QueType::Prepare));
  camOp.onFrameStart();
}

/******************************************************************************
 * CamResponse<CamOperation_Trivial, CAM_EVT_SOF, CAM_CASE_DEF>
 ******************************************************************************/
template <>
void CamResponse<CamOperation_Trivial, CAM_EVT_SOF, CAM_CASE_DEF>::exe(void) {
  LL3("Trivial CAM_EVT_SOF, CAM_CASE_DEF");
  U_if(!mpOpFactory) return;
  CamOperation_Trivial camOp(mpOpFactory->get(),
                             JobOperation::Cfg(QueType::Prepare));
  camOp.onFrameStart();
}

/******************************************************************************
 * CamResponse<CamOperation_Normal, CAM_EVT_SOF, CAM_CASE_DEF>
 ******************************************************************************/
template <>
void CamResponse<CamOperation_Normal, CAM_EVT_SOF, CAM_CASE_DEF>::exe(void) {
  LL3("Normal CAM_EVT_SOF, CAM_CASE_DEF");
  U_if(!mpOpFactory) return;
  CamOperation_Normal camOp(mpOpFactory->get(),
                            JobOperation::Cfg(QueType::Prepare));
  camOp.onFrameStart();
}

/******************************************************************************
 * CamResponse<CamOperation_Normal, CAM_EVT_READY, CAM_CASE_DEF>
 ******************************************************************************/
template <>
void CamResponse<CamOperation_Normal, CAM_EVT_READY, CAM_CASE_DEF>::exe(void) {
  LL3("Normal CAM_EVT_READY, CAM_CASE_DEF");
  U_if(!mpOpFactory) return;
  jobid_t jobId = (jobid_t)(mMsg.m0);
  LL2("CAM_EVT_READY: mMsg.m0" P64_STR, P64_NUM(mMsg.m0));
  U_if(JOB2REQ(jobId & REQ_NUM_BIT) == (PAD_NUM_VALUE)) {
    LL2("get Padding JOBID(" JID_STR ") return", JID_NUM(jobId));
    return;
  }
  CamOperation_Normal camOp(mpOpFactory->get(),
                            JobOperation::Cfg(QueType::Prepare, jobId));
  camOp.onSettingReady();
}

/******************************************************************************
 * CamResponse<CamOperation_Normal, CAM_EVT_STTRTN, CAM_CASE_DEF>
 ******************************************************************************/
template <>
void CamResponse<CamOperation_Normal, CAM_EVT_STTRTN, CAM_CASE_DEF>::exe(void) {
  LL3("Normal CAM_EVT_STTRTN, CAM_CASE_DEF");
  U_if(!mpOpFactory) return;
  CamOperation_Normal camOp(mpOpFactory->get());
  camOp.onSttReturn();
}

/******************************************************************************
 * CamResponse<CamOperation_Normal, CAM_EVT_READY, CAM_CASE_PASSIVE>
 ******************************************************************************/
template <>
void CamResponse<CamOperation_Normal, CAM_EVT_READY, CAM_CASE_PASSIVE>::exe(
    void) {
  LL3("Normal CAM_EVT_READY, CAM_CASE_PASSIVE");
  U_if(!mpOpFactory) return;
  jobid_t jobId = (jobid_t)(mMsg.m0);
  LL2("CAM_EVT_READY: mMsg.m0" P64_STR, P64_NUM(mMsg.m0));
  U_if(JOB2REQ(jobId & REQ_NUM_BIT) == (PAD_NUM_VALUE)) {
    LL2("get Padding JOBID(" JID_STR ") return", JID_NUM(jobId));
    return;
  }
  CamOperation_Normal camOp(mpOpFactory->get(),
                            JobOperation::Cfg(QueType::Prepare, jobId));
  camOp.onPassiveReady();
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
