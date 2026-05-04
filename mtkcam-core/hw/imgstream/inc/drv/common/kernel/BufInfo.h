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

#ifndef HW_IMGSTREAM_INC_DRV_COMMON_KERNEL_BUFINFO_H_
#define HW_IMGSTREAM_INC_DRV_COMMON_KERNEL_BUFINFO_H_

#include <stdint.h>

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "mtkcam-core/hw/imgstream/IImgStreamDef.h"


namespace NSCam {
namespace NSImgStream {


/**
 * @param bufinfo A virtual address of struct buf_info (i.e. struct buf_info*)
 */
std::string toString_buf_info(const void* bufinfo);


/**
 * @param bufinfo A virtual address of struct buf_info (i.e. struct buf_info*)
 */
bool convertPortInfoToBufInfo(
    const PortInfo& portInfo,
    void* bufinfo,
    bool isOutput,
    std::function<void(const std::string&)> handleError);


/**
 * @param bufinfo A virtual address of struct buf_info (i.e. struct buf_info*)
 */
bool convertPDCInputToBufInfo(
    const std::shared_ptr<mcam::IImageBuffer>& imgbuf,
    void* bufinfo,
    std::function<void(const std::string&)> handleError);


/**
 * @param fd The buffer fd of ctrl_meta.
 * @param bufOffset The buffer offset of ctrl_meta.
 * @param bufSize The buffer size of ctrl_meta.
 * @param bufinfo A virtual address of struct buf_info (i.e. struct buf_info*)
 */
void convertCtrlMetaBufToBufInfo(
    int fd,
    uint32_t bufOffset,
    uint32_t bufSize,
    void* bufinfo);


}   // namespace NSImgStream
}   // namespace NSCam


#endif  // HW_IMGSTREAM_INC_DRV_COMMON_KERNEL_BUFINFO_H_
