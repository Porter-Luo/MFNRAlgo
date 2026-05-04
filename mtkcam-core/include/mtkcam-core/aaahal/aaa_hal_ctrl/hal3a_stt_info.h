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

#ifndef INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_CTRL_HAL3A_STT_INFO_H_
#define INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_CTRL_HAL3A_STT_INFO_H_

#include <camsys/mtk_cam_metabuf.h>

namespace mtk {
namespace hal3a {

namespace Mtk3ASttTypeId {
const uint32_t kAAO = (1 << 0);
const uint32_t kAFO = (1 << 1);
const uint32_t kAi3aO = (1 << 2);
const uint32_t kCamsv = (1 << 3);
const uint32_t kMraw = (1 << 4);
const uint32_t kCustomAAO = (1 << 5);
}  // namespace Mtk3ASttTypeId

namespace v1_0 {
struct mtk_hal3a_stt_info {
  uint64_t sof_timestamp;
  struct active_flag {
    uint64_t request_id;  // The id of control request which was actived on stt
    uint32_t stt_active_items;  // The set of stt typeid which were actived.
  } flag;
  struct aao_buf {
    const mtk_cam_uapi_meta_raw_stats_0* buf;
    int32_t fd;
  } aao;
  struct afo_buf {
    const mtk_cam_uapi_meta_raw_stats_1* buf;
    int32_t fd;
  } afo;
  struct ai3ao_buf {
    void* buf;
    int32_t fd;
    // For ai3ao_t in aaa/common/include/aaa_mgr_public_if.h
    int32_t crop_rect_x;
    int32_t crop_rect_y;
    int32_t crop_rect_width;
    int32_t crop_rect_height;
    //
  } ai3ao;
  struct camsv_buf {
    const mtk_cam_uapi_meta_camsv_stats_0* buf;
    int32_t fd;
    int32_t node_id;
    int32_t channel_id;
    int32_t feature_type;
  };
  camsv_buf multi_camsv[MAX_VC_INFO_CNT];
  struct mraw_buf {
    const mtk_cam_uapi_meta_mraw_stats_0* buf;
    int32_t fd;
    int32_t node_id;
    int32_t channel_id;
    int32_t feature_type;
  };
  mraw_buf multi_mraw[MAX_VC_INFO_CNT];
  bool is_reliable = true;
  struct custom_aao_buf {
    void* buf;
    uint32_t buf_size;
  } custom_aao;
};
}  // namespace v1_0

};      // namespace hal3a
};      // namespace mtk
#endif  // INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_CTRL_HAL3A_STT_INFO_H_
