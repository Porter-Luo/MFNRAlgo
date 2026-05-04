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
#ifndef AAA_IPC_HALISP_INC_HALISPPARAM_COMMON_H_
#define AAA_IPC_HALISP_INC_HALISPPARAM_COMMON_H_

#include <HalIspIPCCommon.h>
#include <IPCCommon.h>
#if defined(HAL_ISP_VERSION_V_1_0)
#include <isphal/TuningParam.h>
#include <v1/IHalIsp.h>
#elif defined(HAL_ISP_VERSION_V_2_0)
#include <isphal/TuningParam.h>
#include <v2/IHalIsp.h>
#endif
#include <isp_tuning_cam_info.h>
#include <mtkcam-interfaces/feature/3dnr/3dnr_isp_defs.h>
// #include <mtkcam-interfaces/isphal/IspTuningMeta.h>
#include <algorithm>
#include <unordered_map>
#include <utility>
#include <vector>

namespace mtk {
namespace ipc {
namespace isphal {

#define MAX_P1_OUT_IMAGE_NUM 10
#define MAX_P1_OUT_IMAGE_RZINFO_NUM 10
#define MAX_SHADING_TABLE_SIZE 32820
#define MAX_TUNING_PARAM_DIP_IMGSYS_INFO_NUM 10
#define MAX_TUNING_PARAM_DIP_TUNING_STAT_NUM 10
#define MAX_RETTURN_PARAM_DIP_TUNING_DATA_NUM 10

struct Buffer {
  intptr_t va;
  int fd;
  size_t offset;
  size_t buffersize;
  int32_t handle;

  Buffer& operator=(const mtk::isphal::Buffer& buffer);
  void copyTo(mtk::isphal::Buffer& buffer, bool addrWithOffset = true);
};

struct IspExtBufInfo {
  mtk::isphal::kISPExtBuf bufType;
  Buffer buffer;
};

struct ImageBuffer {
  mtk::ipc::isphal::Buffer m_buffer;  // buffers

  size_t m_width;   // unit: pixel
  size_t m_height;  // unit: pixel
  size_t m_bit_depth;
  mtk::isphal::ImageDomain m_image_domain;

  ImageBuffer& operator=(const mtk::isphal::ImageBuffer& imageBuffer);
  void copyTo(mtk::isphal::ImageBuffer& imageBuffer);
};

struct IspTuningBufferP1 {
  mtk::ipc::isphal::Buffer p1_meta_buffer;

  uint32_t out_image_num = 0;
  std::pair<mtk::ipc::isphal::ImageBuffer, uint32_t>
    out_image[MAX_P1_OUT_IMAGE_NUM];

  IspTuningBufferP1();
  IspTuningBufferP1& operator=(
      const mtk::isphal::IspTuningBufferP1* tuningBuffer);
  void copyTo(mtk::isphal::IspTuningBufferP1* tuningBuffer);
};

struct IspTuningBufferP2 {
  mtk::ipc::isphal::Buffer p2_meta_buffer;

  // image descriptor, kIspInPortInfo
  std::pair<mtk::isphal::ImageBuffer, uint32_t> in_image;

  // image descriptor,
  std::vector<
    std::pair<mtk::isphal::ImageBuffer, uint32_t>> out_image;

  // pq infomation
  std::vector<mtk::isphal::PQInfo> pq_info;

  IspTuningBufferP2& operator=(
      const mtk::isphal::IspTuningBufferP2* tuningBuffer);

  void copyTo(mtk::isphal::IspTuningBufferP2* tuningBuffer);
} MTK_ISPHAL_ALIGN_DEFAULT;

struct IspTuningStatisticsP1 {
  mtk::ipc::isphal::Buffer camsys_statistics;

  std::unordered_map<mtk::isphal::kISPExtBuf, mtk::isphal::Buffer> reserved;

  IspTuningStatisticsP1& operator=(
      const mtk::isphal::IspTuningStatisticsP1& p1);
  void copyTo(mtk::isphal::IspTuningStatisticsP1& p1);
} MTK_ISPHAL_ALIGN_DEFAULT;

struct IspTuningStatisticsP2 {
  mtk::ipc::isphal::Buffer camsys_statistics;
  mtk::ipc::isphal::Buffer imgsys_statistics;
  mtk::ipc::isphal::Buffer imgsys_hist_buffer;
  IspExtBufInfo reserved[mtk::isphal::kISPExtBuf::kISPCtrl_Num];
  uint32_t reserved_size;

  IspTuningStatisticsP2& operator=(
      const mtk::isphal::IspTuningStatisticsP2* tuningStatistics);
  void copyTo(mtk::isphal::IspTuningStatisticsP2* tuningStatistics);
} MTK_ISPHAL_ALIGN_DEFAULT;

}  // namespace isphal
}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_HALISP_INC_HALISPPARAM_COMMON_H_
