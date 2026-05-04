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
#ifndef AAA_IPC_NVBUF_INC_NVBUFIPCCOMMON_H_
#define AAA_IPC_NVBUF_INC_NVBUFIPCCOMMON_H_

#include <IIPCCmdDispatcher.h>
#include <IIPCServerAdapterBase.h>
#include <IPCCommon.h>
#include <IPCLog.h>

namespace mtk {
namespace ipc {

#define IPC_NVBUF_DEBUG_LOG_PROPERTY "vendor.debug.ipc.nvbuf.log"
#define IPC_NVBUF_DEBUG_EXETIME_PROPERTY "vendor.debug.ipc.nvbuf.exetime.log"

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

enum NVBUF_IPC_CMD {
  NVBUF_IPC_CMD_NVBUF_CREATE = 1,
  NVBUF_IPC_CMD_NVBUF_INIT_SENSOR_INFO,
  NVBUF_IPC_CMD_NVBUF_GET_BUF,
  NVBUF_IPC_CMD_NVBUF_GET_BUF_AND_READ,
  NVBUF_IPC_CMD_NVBUF_WRITE,
  NVBUF_IPC_CMD_NVBUF_READ_DEFAULT,
};

/*
 * enum IPC_SHM : IPC Shared Memory Type
 */
enum IPC_SHM_NVBUF_TYPE {
  IPC_SHM_UNKNOWN = 0,
  IPC_SHM_NVBUF_CREATE,
  IPC_SHM_NVBUF_INIT_SENSOR_INFO,
  IPC_SHM_NVBUF_ISP,
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
  IPC_SHM_NVBUF_3A,
  IPC_SHM_NVBUF_SHADING,
  IPC_SHM_NVBUF_LENS,
  IPC_SHM_NVBUF_AE_PLINE_TABLE,
  IPC_SHM_NVBUF_STROBE,
  IPC_SHM_NVBUF_TSF,
  IPC_SHM_NVBUF_BPCI,
#endif
  IPC_SHM_NVBUF_FOV,
  IPC_SHM_NVBUF_FEATURE,
  IPC_SHM_NVBUF_GEOMETRY,
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
  IPC_SHM_NVBUF_AF,
  IPC_SHM_NVBUF_FLASH,
  IPC_SHM_NVBUF_IDX,
#endif
  IPC_SHM_NVBUF_WRITE,
  IPC_SHM_NVBUF_READ_DEFAULT,
};

enum IPC_GROUP_NVBUF {
  IPC_GROUP_NVBUF_KNOWN = 0,
  IPC_GROUP_NVBUF_GROUP_0,
  IPC_GROUP_NVBUF_GROUP_1,
  IPC_GROUP_NVBUF_GROUP_2,
  IPC_GROUP_NVBUF_GROUP_3,
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_NVBUF_INC_NVBUFIPCCOMMON_H_
