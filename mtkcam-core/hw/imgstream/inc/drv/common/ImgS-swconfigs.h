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

#ifndef HW_IMGSTREAM_INC_DRV_COMMON_IMGS_SWCONFIGS_H_
#define HW_IMGSTREAM_INC_DRV_COMMON_IMGS_SWCONFIGS_H_

#include <inttypes.h>

#include <array>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <vector>


/******************************************************************************
 *
 ******************************************************************************/
typedef enum {
  // one dma to one video device and support multi frames
  V4L2_MODE_DESC = 0,
  // multiple dma to one video device and support multi frames
  V4L2_MODE_SINGLE_DEVICE = 1,
  // one dma to one video device
  V4L2_MODE_STANDARD = 2,
} V4L2_MODE;


typedef enum {
  MEMORY_MODE_NORMAL = 0,
  MEMORY_MODE_SMVR,
  MEMORY_MODE_MAX,
} MEMORY_MODE;


/******************************************************************************
 *
 ******************************************************************************/
struct SWConfigs {
  std::vector<std::string> scenes;
  std::array<uint32_t, MEMORY_MODE_MAX> FRAME_NUM_PER_REQUEST;
  uint32_t  VN_DESC_NUM;
  uint32_t  VN_SIGDEV_NUM;
  uint32_t  V4L2_BUFFER_SIZE;
  uint32_t  CTRL_META_MAX_FRAME;
  uint32_t  FRAME_SYNC_TOKEN_NUM;
  uint32_t  FRAME_CALLBACK_DATA_NUM;
  uint32_t  V4L2_MODE;
};

static inline std::string toString(const SWConfigs& o) {
  std::ostringstream oss;
  oss << "{";

  oss << " .scenes[" << o.scenes.size() << "]={";
  for (auto const& s : o.scenes)
    oss << ' ' << s;
  oss << " }";

  oss << " .FRAME_NUM_PER_REQUEST[" << o.FRAME_NUM_PER_REQUEST.size() << "]={";
  for (auto const& x : o.FRAME_NUM_PER_REQUEST)
    oss << ' ' << x;
  oss << " }";

  oss << " .VN_DESC_NUM=" << o.VN_DESC_NUM
      << " .VN_SIGDEV_NUM=" << o.VN_SIGDEV_NUM
      << " .V4L2_BUFFER_SIZE=" << o.V4L2_BUFFER_SIZE
      << " .CTRL_META_MAX_FRAME=" << o.CTRL_META_MAX_FRAME
      << " .FRAME_SYNC_TOKEN_NUM=" << o.FRAME_SYNC_TOKEN_NUM
      << " .FRAME_CALLBACK_DATA_NUM=" << o.FRAME_CALLBACK_DATA_NUM
      << " .V4L2_MODE=" << o.V4L2_MODE
      << " }";

  return oss.str();
}

const SWConfigs& getSWConfigs();


/******************************************************************************
 *
 ******************************************************************************/
struct SWConfigsOverrides {
  std::function<std::array<uint32_t, MEMORY_MODE_MAX>()>
                            override_FRAME_NUM_PER_REQUEST;
  std::function<uint32_t()> override_VN_SIGDEV_NUM;
  std::function<uint32_t()> override_V4L2_BUFFER_SIZE;
  std::function<uint32_t()> override_CTRL_META_MAX_FRAME;
  std::function<uint32_t()> override_FRAME_SYNC_TOKEN_NUM;
  std::function<uint32_t()> override_FRAME_CALLBACK_DATA_NUM;
  std::function<uint32_t()> override_V4L2_MODE;
};


/******************************************************************************
 *
 ******************************************************************************/
#define DESC_USER_CNT_FOR_REGISTER_KVA 1
#define CTRLMETA_USER_CNT_FOR_REGISTER_BUFFER 1
#define QUEUE_REQUEST_TO_KERNEL_TIMEOUT_NS 20000000  // NS
#define QUEUE_REQUEST_TO_DAEMON_TIMEOUT_NS 20000000  // NS
#define CALLBACK_FRAME_TO_USER_TIMEOUT_NS   1000000  // NS
#define CALLBACK_REQUEST_TO_USER_OVERTIME_NS_LOGD          3000000  // ns
#define CALLBACK_REQUEST_TO_USER_OVERTIME_NS_LOGW         33000000  // ns
#define VIDIOC_STRAEMON_TIMEOUT_MS          2999  // ms
#define VIDIOC_STRAEMOFF_TIMEOUT_MS         2999  // ms
#define MTKDIP_IOC_ALOC_FREE_BUF_TIMEOUT_MS 2999  // ms
#define MTK_V4L2_MODE_SWITCH_SUPPORT 0  // single video device node


#endif  // HW_IMGSTREAM_INC_DRV_COMMON_IMGS_SWCONFIGS_H_
