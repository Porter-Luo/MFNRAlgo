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

#define LOG_TAG "imgstream"

#include "ImgS-swconfigs.h"

#include <mtk_header_desc.h>
#include <inttypes.h>

#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"

/******************************************************************************
 *
 ******************************************************************************/
const SWConfigsOverrides& getSWConfigsOverrides();
// Use the default value if the override function is nullptr.
// Otherwise use the return value from the override function.
#define __USE_OVERRIDE_OR_DEFAULT__(_field_, _default_...)    \
    (getSWConfigsOverrides().override_##_field_               \
  ?  getSWConfigsOverrides().override_##_field_()             \
  : _default_)

#define _USE_OVERRIDE_OR_DEFAULT_(_field_, _default_...)      \
  ._field_ = __USE_OVERRIDE_OR_DEFAULT__(_field_, _default_)

/******************************************************************************
 *
 ******************************************************************************/
#define _VN_SIGDEV_NUM_ 24

static const SWConfigs gSWConfigs{
  .scenes = {
      "preview",
    },

  _USE_OVERRIDE_OR_DEFAULT_(FRAME_NUM_PER_REQUEST,
      std::array<uint32_t, MEMORY_MODE_MAX>{
          /* MEMORY_MODE_NORMAL */ TMAX,
          /* MEMORY_MODE_SMVR   */ TIME_MAX,
          }),
  .VN_DESC_NUM = 360,
  _USE_OVERRIDE_OR_DEFAULT_(VN_SIGDEV_NUM,        _VN_SIGDEV_NUM_),
  _USE_OVERRIDE_OR_DEFAULT_(V4L2_BUFFER_SIZE,     _VN_SIGDEV_NUM_),
  _USE_OVERRIDE_OR_DEFAULT_(CTRL_META_MAX_FRAME,  _VN_SIGDEV_NUM_),
  _USE_OVERRIDE_OR_DEFAULT_(FRAME_SYNC_TOKEN_NUM, 512),
  _USE_OVERRIDE_OR_DEFAULT_(FRAME_CALLBACK_DATA_NUM, imgs_property_get_int32(
      "persist.vendor.camera.imgstream.FRAME_CALLBACK_DATA_NUM", 64)),
#if MTK_V4L2_MODE_SWITCH_SUPPORT
  _USE_OVERRIDE_OR_DEFAULT_(V4L2_MODE, imgs_property_get_int32(
      "persist.vendor.camera.imgstream.v4l2mode", V4L2_MODE_SINGLE_DEVICE)),
#else
  _USE_OVERRIDE_OR_DEFAULT_(V4L2_MODE, V4L2_MODE_SINGLE_DEVICE),
#endif
};

const SWConfigs& getSWConfigs() { return gSWConfigs; }

/******************************************************************************
 *
 ******************************************************************************/
static bool gShowSWConfigsAtBoottime = []() {
  auto show = imgs_property_get_bool(
      "persist.vendor.camera.imgstream.ShowSWConfigsAtBoottime", 0);
  if (show) {
    IMGS_LOGI("SWConfigs=%s", toString(getSWConfigs()).c_str());
  }
  return true;
}();
