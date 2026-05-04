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
#ifndef AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERIPCCOMMON_H_
#define AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERIPCCOMMON_H_

#include <IIPCCmdDispatcher.h>
#include <IIPCServerAdapterBase.h>
#include <IPCCommon.h>

namespace mtk {
namespace ipc {

#define IPC_TDP_DEBUG_LOG_PROPERTY "vendor.debug.ipc.tdp.log"
#define IPC_TDP_DEBUG_EXETIME_PROPERTY "vendor.debug.ipc.tdp.exetime.log"

using ShmMemInfo = NSCam::ipc::wrapper::ShmMemInfo;
using ShmMemBase = NSCam::ipc::wrapper::ShmMemBase;
using IIPCCmdDispatcher = NSCam::ipc::wrapper::IIPCCmdDispatcher;
using ShmMemCreateInstance = NSCam::ipc::wrapper::ShmMemCreateInstance;
using IIPCServerAdapterBase = NSCam::ipc::wrapper::IIPCServerAdapterBase;
using IIPCCmdDispatcher = NSCam::ipc::wrapper::IIPCCmdDispatcher;
using IPC_USER = NSCam::ipc::wrapper::IPC_USER;
using IPC_PLATFORM_TYPE = NSCam::ipc::wrapper::IPC_PLATFORM_TYPE;
using IPC_SHM_TYPE = NSCam::ipc::wrapper::IPC_SHM_TYPE;
using ShmMemAlloc = NSCam::ipc::wrapper::ShmMemAlloc;

enum TDP_IPC_CMD {
  TDP_IPC_CMD_TDP_CREATE = 1,
  TDP_IPC_CMD_GET_VERSION,
  TDP_IPC_CMD_READ_DATA_FOR_FEATURE_1,
  TDP_IPC_CMD_READ_DATA_FOR_FEATURE_2,
  TDP_IPC_CMD_GET_LATEST_MAPPING_INFO_1,
  TDP_IPC_CMD_GET_LATEST_MAPPING_INFO_2,
};

/*
 * enum IPC_SHM : IPC Shared Memory Type
 */
enum IPC_SHM_TDP_TYPE {
  IPC_SHM_TDP_UNKNOWN = 0,
  IPC_SHM_TDP_CREATE,
  IPC_SHM_TDP_GET_VERSION,
  IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_1,
  IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_BUF_1,
  IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_2,
  IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_BUF_2,
  IPC_SHM_TDP_GET_LATEST_MAPPING_INFO_1,
  IPC_SHM_TDP_GET_LATEST_MAPPING_INFO_2,
};

enum IPC_GROUP_TDP {
  IPC_GROUP_TDP_KNOWN = 0,
  IPC_GROUP_TDP_GROUP_COMMON,
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERIPCCOMMON_H_
