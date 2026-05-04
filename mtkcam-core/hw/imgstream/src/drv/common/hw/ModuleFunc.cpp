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

#define LOG_TAG "imgstream-ModuleFunc"

#include <stdint.h>
#include <mtk_imgsys-vnode_id.h>

#include <string>
#include <vector>

#include "hw/ImgS-ModuleFunc.h"

#include "ModuleFunc.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {


uint32_t mapImgPortToVideoNodeId(IMG_PORT imgport) {
  imgsys_video_nodes_id videoNodeID;
  bool ret = IMG_PORT_MAP_HW_VIDEONODE_ID(&videoNodeID, imgport);
  MY_LOGF_IF(!ret, "No video node id for IMG_PORT=%d", imgport);
  return videoNodeID;
}


uint32_t getVideoNodeIdOfTuningMetaOut() {
  return MTK_IMGSYS_VIDEO_NODE_ID_TUNING_OUT;
}


}   // namespace NSImgStream
}   // namespace NSCam
