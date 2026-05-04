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
#ifndef AAA_IPC_HALISP_INC_HALISPPARAM_H_
#define AAA_IPC_HALISP_INC_HALISPPARAM_H_

#include <HalIspIPCCommon.h>
#include <HalIspParam_Common.h>
#include <HalIspParam_v2_0.h>
#include <IPCCommon.h>

namespace mtk {
namespace ipc {

// Note: isphal v2_0 still use v1_0 parameters
using HalIspTuningParamP1 = mtk::isphal::v1_0::TuningParamP1;
using HalIspReturnParamP1 = mtk::isphal::v1_0::ReturnParamP1;
using HalIspTuningParamDip = mtk::isphal::v1_0::TuningParamDip;
using HalIspReturnParamDip = mtk::isphal::v1_0::ReturnParamDip;

using HalIspIPCTuningParamP1 = mtk::ipc::isphal::v2_0::TuningParamP1;
using HalIspIPCReturnParamP1 = mtk::ipc::isphal::v2_0::ReturnParamP1;
using HalIspIPCTuningParamDip = mtk::ipc::isphal::v2_0::TuningParamDip;
using HalIspIPCReturnParamDip = mtk::ipc::isphal::v2_0::ReturnParamDip;
using HalIspCtrl = mtk::ipc::isphal::v2_0::IspCtrl;

/*
 * HalISP Shared Memory
 */
struct HalISP_Create : public ShmMemBase {};

struct HalISP_QueryVersion : public ShmMemBase {
  mtk::isphal::Version version;
};

struct HalISP_QueryMajorVersion : public ShmMemBase {
  int majorVersion;
};

struct HalISP_QueryMinorVersion : public ShmMemBase {
  int minorVersion;
};

struct HalISP_QueryPatchVersion : public ShmMemBase {
  int patchVersion;
};

struct HalISP_QueryVersionString : public ShmMemBase {
  char versionString[MAX_STRING_LENGTH];
};

struct HalISP_GetCamSysMetaTuning : public ShmMemBase {
  HalIspIPCTuningParamP1 tuningParam;
  HalIspIPCReturnParamP1 returnParam;
};

struct HalISP_GetImgSysMetaTuning : public ShmMemBase {
  HalIspIPCTuningParamDip tuningParam;
  HalIspIPCReturnParamDip returnParam;
};

struct HalISP_SendIspCtrl : public ShmMemBase {
  HalIspCtrl ctrl;
};

struct HalISP_QueryISPBufferInfo : public ShmMemBase {
  mtk_isp_buf_info bufferInfo;
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_HALISP_INC_HALISPPARAM_H_
