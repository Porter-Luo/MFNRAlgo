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
#ifndef AAA_IPC_NVBUF_INC_NVBUFPARAM_H_
#define AAA_IPC_NVBUF_INC_NVBUFPARAM_H_

#include <NvBufIPCCommon.h>
#include <aaa/include/nvbuf_util.h>
#include <ae_plinetable.h>
#include <camera_custom_isp_nvram.h>
#include <mtkcam-core/nvram/INvBufUtil.h>

namespace mtk {
namespace ipc {

#define MAX_SENSOR_NAME_LEN 128

struct NvBufShmBase : ShmMemBase {
  bool bValid;  // for cache
  int bForceRead;
  CAMERA_DATA_TYPE_ENUM nvRamId;

  NvBufShmBase()
    : bValid(false), bForceRead(0), nvRamId(CAMERA_DATA_TYPE_START) {}
};

/*
 * HalISP Shared Memory
 */

struct nvram_sensor_idx_info {
  uint32_t sensorDev;
  uint32_t sensorId;
  uint32_t facing;
  uint32_t facingNum;
  uint32_t moduleId;
  char sensorName[MAX_SENSOR_NAME_LEN];

  nvram_sensor_idx_info& operator=(NVRAM_SENSOR_IDX_INFO& info);
  void copyTo(NVRAM_SENSOR_IDX_INFO& info);
};

struct NvBuf_Create : public NvBufShmBase {};

struct NvBuf_InitSensorInfo : public ShmMemBase {
  nvram_sensor_idx_info sensorInfo;
};

struct NvBuf_IspParam : public NvBufShmBase {
  NVRAM_CAMERA_ISP_PARAM_STRUCT ispParam;
};

#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
struct NvBuf_3A : public NvBufShmBase {
  NVRAM_CAMERA_3A_STRUCT aaa;
};

struct NvBuf_Shading : public NvBufShmBase {
  NVRAM_CAMERA_SHADING_STRUCT shading;
};

struct NvBuf_Lens : public NvBufShmBase {
  NVRAM_LENS_PARA_STRUCT lens;
};

struct NvBuf_AePlineTable : public NvBufShmBase {
  AE_PLINETABLE_T plineTable;
};

struct NvBuf_Strobe : public NvBufShmBase {
  NVRAM_CAMERA_STROBE_STRUCT strobe;
};

struct NvBuf_Tsf : public NvBufShmBase {
  CAMERA_TSF_TBL_STRUCT tsf;
};

struct NvBuf_BPCI : public NvBufShmBase {
  CAMERA_BPCI_STRUCT bpci;
};
#endif

struct NvBuf_Fov : public NvBufShmBase {
  NVRAM_CAMERA_FOV_STRUCT fov;
};

struct NvBuf_Feature : public NvBufShmBase {
  NVRAM_CAMERA_FEATURE_STRUCT feature;
};

struct NvBuf_Geometry : public NvBufShmBase {
  NVRAM_CAMERA_GEOMETRY_STRUCT geometry;
};

#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
struct NvBuf_Af : public NvBufShmBase {
  NVRAM_AF_PARA_STRUCT af;
};

struct NvBuf_Flash : public NvBufShmBase {
  NVRAM_CAMERA_FLASH_CALIBRATION_STRUCT flash;
};

struct NvBuf_Idx : public NvBufShmBase {
  NVRAM_CAMERA_IDX_STRUCT idx;
};
#endif

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_NVBUF_INC_NVBUFPARAM_H_
