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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#include <mtk_imgsys-vnode_id.h>
#include <stdint.h>

#include <vector>

#include "mtkcam-core/hw/imgstream/ImgPortDef.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "ImgS-common-vnode.h"
#include "Topology.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
static const std::vector<PortDesc> portsSIG = {
    {"sigdev", NSCam::NSImgStream::IMG_PORT_DRV_SINGLEDEVICEI,
     VIDEO_DEVICE_SIGDEV_NAME, true, true, false},
    {"sigdevnorm", NSCam::NSImgStream::IMG_PORT_DRV_SIGDEV_NORMI,
     VIDEO_DEVICE_SIGDEV_NORM_NAME, true, true, false},
};

static const std::vector<LinkDesc> linksSIG = {
    {VIDEO_DEVICE_SIGDEV_NAME, 0, MEDIA_DEVICE_PASS2_NAME,
     MTK_IMGSYS_VIDEO_NODE_ID_SIGDEV_OUT},
    {VIDEO_DEVICE_SIGDEV_NORM_NAME, 0, MEDIA_DEVICE_PASS2_NAME,
     MTK_IMGSYS_VIDEO_NODE_ID_SIGDEV_NORM_OUT},
};

/******************************************************************************
 *
 ******************************************************************************/
void registerPlatformTopology(
    const std::vector<PortDesc>* ports __unused,
    const std::vector<LinkDesc>* links __unused) {
  static int32_t gV4l2DevMode = NSCam::Utils::Properties::property_get_int32(
      "persist.vendor.camera.imgstream.v4l2devmode", 0);

  static auto const gPorts = (gV4l2DevMode == 1) ? &portsSIG : ports;
  static auto const gLinks = (gV4l2DevMode == 1) ? &linksSIG : links;

  static const SceneDesc scenes[] = {{"preview", MEDIA_DEVICE_PASS2_NAME,
      static_cast<int>(gPorts->size()), gPorts->data(),
      static_cast<int>(gLinks->size()), gLinks->data()}};

  static const PipeDesc descriptor = {1, scenes};
  REGISTER_PIPEDESC(Image, &descriptor)
}

};  // namespace NSImgStream
};  // namespace NSCam
