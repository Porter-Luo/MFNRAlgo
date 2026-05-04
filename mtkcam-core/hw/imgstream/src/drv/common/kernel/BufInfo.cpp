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
#include <mtk_header_desc.h>

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "imgsys/mtk_imgsys-videodev2.h"  // V4L2_META_FMT_MTISP_PARAMS

#include "kernel/BufInfo.h"

#include "ModuleFunc.h"
#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-MtkTypes.h"
#include "ImgS-MyLogs.h"
#include "ImgS-swconfigs.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
std::string toString_buf_info(const void* bufinfo) {
  return (bufinfo == nullptr)
      ? "" : ::toString(*reinterpret_cast<const struct buf_info*>(bufinfo));
}

/******************************************************************************
 *
 ******************************************************************************/
bool convertPortInfoToBufInfo(
    const PortInfo& portInfo,
    void* bufinfo,
    bool isOutput,
    std::function<void(const std::string&)> handleError) {
  struct buf_info& bufInfo = *reinterpret_cast<struct buf_info*>(bufinfo);
  const auto& imgbuf = portInfo.mBuffer;
  auto& pix_mp = bufInfo.fmt.fmt.pix_mp;

  bufInfo.buf.num_planes = imgbuf->getPlaneCount();
  for (size_t k = 0; k < bufInfo.buf.num_planes; k++) {
    // buf_info::buf::planes
    {
      auto& dma_buf = bufInfo.buf.planes[k].m.dma_buf;
      dma_buf.fd = imgbuf->getPlaneFD(k);
      if (cc_unlikely(dma_buf.fd <= 0)) {
        std::ostringstream oss;
        oss << "fd=" << dma_buf.fd << " <= 0 at plane " << k;
        handleError(oss.str());
        return false;
      }
      dma_buf.offset = imgbuf->getPlaneOffsetInBytes(k);
    }
    // buf_info::fmt::pix_mp::plane_fmt
    {
      auto& plane_fmt = pix_mp.plane_fmt[k];
      plane_fmt.sizeimage = imgbuf->getBufSizeInBytes(k);
      plane_fmt.bytesperline = imgbuf->getBufStridesInBytes(k);
      if (cc_unlikely(plane_fmt.bytesperline == 0)) {
        std::ostringstream oss;
        oss << "stride==0 at plane " << k;
        handleError(oss.str());
        return false;
      }
    }
  }

  auto const& imgsize = imgbuf->getImgSize();
  if (cc_unlikely(imgsize.w == 0 || imgsize.h == 0)) {
    std::ostringstream oss;
    oss << "Bad ImgSize=" << imgsize.w << 'x' << imgsize.h;
    handleError(oss.str());
    return false;
  }
  // fmt.pix_mp
  {
    pix_mp.width  = imgsize.w;
    pix_mp.height = imgsize.h;
    pix_mp.pixelformat =
        ImgBufFmtMappingToV4L2Fmt(
            (NSCam::EImageFormat)imgbuf->getImgFormat(),
            imgbuf->getColorArrangement(),
            imgbuf);
  }
  // crop
  {
    auto& crop = bufInfo.crop;
    auto& c = crop.c;
    const auto& mSrcCrop = portInfo.mSrcCrop;
    c.left                        = mSrcCrop.CropX;
    c.top                         = mSrcCrop.CropY;
    c.width                       = mSrcCrop.CropW;
    c.height                      = mSrcCrop.CropH;
    crop.left_subpix.numerator    = mSrcCrop.CropFloatX;
    crop.top_subpix.numerator     = mSrcCrop.CropFloatY;
    crop.width_subpix.numerator   = mSrcCrop.CropFloatW;
    crop.height_subpix.numerator  = mSrcCrop.CropFloatH;
  }
  // rotation, hflip, vflip
  {
    if (isOutput) {
      imgsysrotation ImgRot = imgsysrotation_0;
      imgsysflip ImgFlip = imgsysflip_off;
      TransformMapping(ImgRot, ImgFlip, portInfo.mTransform);
      bufInfo.rotation = static_cast<uint32_t>(ImgRot);
      bufInfo.hflip = ImgFlip;  // use hflip to flip
      bufInfo.vflip = 0;
    } else {
      bufInfo.rotation = 0;
      bufInfo.hflip = 0;
      bufInfo.vflip = 0;
    }
  }
  bufInfo.resizeratio = ResizeRatioMapping(portInfo.mResizeInfo.mResizeRatio);
  bufInfo.secu = static_cast<uint32_t>(imgbuf->getSecType());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool convertPDCInputToBufInfo(
    const std::shared_ptr<mcam::IImageBuffer>& imgbuf,
    void* bufinfo,
    std::function<void(const std::string&)> handleError) {
  struct buf_info& bufInfo = *reinterpret_cast<struct buf_info*>(bufinfo);
  auto& pix_mp = bufInfo.fmt.fmt.pix_mp;

  bufInfo.buf.num_planes = imgbuf->getPlaneCount();
  for (size_t k = 0; k < bufInfo.buf.num_planes; k++) {
    // buf_info::buf::planes
    {
      auto& dma_buf = bufInfo.buf.planes[k].m.dma_buf;
      dma_buf.fd = imgbuf->getPlaneFD(k);
      if (cc_unlikely(dma_buf.fd <= 0)) {
        std::ostringstream oss;
        oss << "fd=" << dma_buf.fd << " <= 0 at plane " << k;
        handleError(oss.str());
        return false;
      }
      dma_buf.offset = imgbuf->getPlaneOffsetInBytes(k);
    }
    // buf_info::fmt::pix_mp::plane_fmt
    {
      auto& plane_fmt = pix_mp.plane_fmt[k];
      plane_fmt.sizeimage = imgbuf->getBufSizeInBytes(k);
      plane_fmt.bytesperline = imgbuf->getBufStridesInBytes(k);
      if (cc_unlikely(plane_fmt.bytesperline == 0)) {
        std::ostringstream oss;
        oss << "stride==0 at plane " << k;
        handleError(oss.str());
        return false;
      }
    }
  }

  auto const& imgsize = imgbuf->getImgSize();
  if (cc_unlikely(imgsize.w == 0 || imgsize.h == 0)) {
    std::ostringstream oss;
    oss << "Bad ImgSize=" << imgsize.w << 'x' << imgsize.h;
    handleError(oss.str());
    return false;
  }
  // fmt.pix_mp
  {
    pix_mp.width  = imgsize.w;
    pix_mp.height = imgsize.h;
    pix_mp.pixelformat =
        ImgBufFmtMappingToV4L2Fmt(
            (NSCam::EImageFormat)imgbuf->getImgFormat(),
            imgbuf->getColorArrangement(),
            imgbuf);
  }
  // crop
  {
    auto& crop = bufInfo.crop;
    auto& c = crop.c;
    c.left = 0;
    c.top = 0;
    c.width = bufInfo.fmt.fmt.pix_mp.width;
    c.height = bufInfo.fmt.fmt.pix_mp.height;
    crop.left_subpix.numerator = 0;
    crop.top_subpix.numerator = 0;
    crop.width_subpix.numerator = bufInfo.fmt.fmt.pix_mp.width;
    crop.height_subpix.numerator = bufInfo.fmt.fmt.pix_mp.height;
  }
  // rotation, hflip, vflip
  {
    {
      bufInfo.rotation = 0;
      bufInfo.hflip = 0;
      bufInfo.vflip = 0;
    }
  }
  bufInfo.resizeratio = IMG_RESIZE_ANYRATIO;
  bufInfo.secu = static_cast<uint32_t>(imgbuf->getSecType());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void convertCtrlMetaBufToBufInfo(
    int fd,
    uint32_t bufOffset,
    uint32_t bufSize,
    void* bufinfo) {
  struct buf_info& bufInfo = *reinterpret_cast<struct buf_info*>(bufinfo);

  bufInfo.buf.planes[0].m.dma_buf.fd = fd;
  bufInfo.buf.planes[0].m.dma_buf.offset = bufOffset;
  bufInfo.fmt.fmt.pix_mp.plane_fmt[0].bytesperline = bufSize;
  bufInfo.fmt.fmt.pix_mp.plane_fmt[0].sizeimage = bufSize;
  bufInfo.buf.num_planes = 1;
  bufInfo.fmt.fmt.pix_mp.width = bufSize;
  bufInfo.fmt.fmt.pix_mp.height = 1;
  bufInfo.fmt.fmt.pix_mp.pixelformat = V4L2_META_FMT_MTISP_PARAMS;
  bufInfo.rotation = 0;
  bufInfo.hflip = 0;
  bufInfo.vflip = 0;
  // crop setting
  bufInfo.crop.c.left = 0;
  bufInfo.crop.c.top = 0;
  bufInfo.crop.c.width = bufSize;
  bufInfo.crop.c.height = 1;
  bufInfo.crop.left_subpix.numerator = 0;
  bufInfo.crop.top_subpix.numerator = 0;
  bufInfo.crop.width_subpix.numerator = 0;
  bufInfo.crop.height_subpix.numerator = 0;
}


}   // namespace NSImgStream
}   // namespace NSCam
