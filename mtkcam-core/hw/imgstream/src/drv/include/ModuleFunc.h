/*
 * Copyright (C) 2022 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_IMGSTREAM_SRC_DRV_INCLUDE_MODULEFUNC_H_
#define HW_IMGSTREAM_SRC_DRV_INCLUDE_MODULEFUNC_H_
//
#include <stdint.h>
#include <mtk_header_desc.h>    // img_resize_ratio
#include <mtk_imgsys-vnode_id.h>

#include "hw/ImgS-ModuleFunc.h"
#include "ModuleCommon.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {


bool IMG_PORT_MAP_HW_VIDEONODE_ID(imgsys_video_nodes_id* pNodeId,
                                  IMG_PORT PortIdx);

img_resize_ratio ResizeRatioMapping(IMG_RESIZE_RATIO RszRatio);


};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_DRV_INCLUDE_MODULEFUNC_H_
