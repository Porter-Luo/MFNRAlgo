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

#define LOG_TAG "imgstream-ModuleFunc"

#include <stdint.h>
#include <linux/types.h>
#include <ctrl_meta.h>

#include "mtkcam-core/hw/imgstream/ImgPortDef.h"  // IMG_PORT_DRV_CTRLMETAI

#include "hw/CtrlMeta.h"
#include "kernel/BufInfo.h"

#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"

DECLARE_LOG_VARIABLES(imgstream-ModuleFunc);

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 *
 ******************************************************************************/
size_t getCtrlMetaSizeInBytes() {
  return sizeof(struct ctrl_meta_t);
}

void* getCtrlMetaCommonPart(void* ctrlmeta) {
  return &(reinterpret_cast<struct ctrl_meta_t*>(ctrlmeta)->common);
}

void* getCtrlMetaDlTable(void* ctrlmeta) {
  return reinterpret_cast<struct ctrl_meta_t*>(ctrlmeta)->dl_table;
}


/******************************************************************************
 *
 ******************************************************************************/
static void convertVNDescBufToFrameBuffer(
    const VNDescBuf& descbuf,
    FrameBuffer& fb) {
  fb.planeNum = 1;
  fb.planes[0].fd      = descbuf.fd;
  fb.planes[0].offset  = descbuf.offset;
  fb.planes[0].bufsize = descbuf.bufsize;
}

/******************************************************************************
 *
 ******************************************************************************/
bool handleCtrlMetaISP(const HandleCtrlMetaParams& args);

/******************************************************************************
 *
 ******************************************************************************/
bool handleCtrlmeta(const HandleCtrlmetaParams& args) {
  IMGS_TRACE_NAME(V_ENQ, "handleCtrlmeta");
  bool ret = NSCam::NSImgStream::handleCtrlMetaISP(args.params);
  if (cc_unlikely(!ret)) {
    MY_LOGE("HandleCtrlMeta failed. HandleCtrlMetaParams=%s",
            toString(args.params).c_str());
    return false;
  }

  auto pCtrlMeta = reinterpret_cast<struct ctrl_meta_t*>(args.params.pCtrlMeta);
  auto pReqInfo = args.params.pReqInfo;
  const CtrlMetaBuf* pCMBuf = pReqInfo->pCMBuf;
  convertCtrlMetaBufToBufInfo(
      pCMBuf->fd,
      pCMBuf->offset + args.ctrlmetaOffset,
      pCMBuf->bufsize,
      args.pBufInfo);

  if (cc_unlikely(V4L2_MODE_DESC == args.v4l2ModeSel)) {
    pReqInfo->request->addBuffer(IMG_PORT_DRV_CTRLMETAI,
        [&](FrameBuffer& fb) {
          convertVNDescBufToFrameBuffer(*args.pCMDescBuf, fb);
        });
  }

  MY_LOGI3(
      "frameIndex=%u totalFrames=%u "
      "ctrlmetaOffset=%u "
      "CtrlMetaBuf=%s buf_info=%s common=%s "
      "user(%s|%s)",
      args.params.frameIndex,
      args.params.totalFrames,
      args.ctrlmetaOffset,
      ::toString(*pCMBuf).c_str(),
      toString_buf_info(args.pBufInfo).c_str(),
      ::toString(pCtrlMeta->common).c_str(),
      args.params.frameParams.mFrameOwner.c_str(),
      args.params.userid.c_str());
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
bool handleCtrlmetaFromUser(const HandleCtrlmetaFromUserParams& args) {
  if (cc_unlikely(!args.imgbuf)) {
    convertCtrlMetaBufToBufInfo(
        -1,   // fd
        0,
        0,
        args.pBufInfo);
    return true;
  }

  convertCtrlMetaBufToBufInfo(
      args.imgbuf->getPlaneFD(0),
      args.imgbuf->getPlaneOffsetInBytes(0),
      args.imgbuf->getBufSizeInBytes(0),
      args.pBufInfo);

  MY_LOGI3(
      "fd=%d offset=%zu bufsize=%zu",
      args.imgbuf->getPlaneFD(0),
      args.imgbuf->getPlaneOffsetInBytes(0),
      args.imgbuf->getBufSizeInBytes(0));

  return true;
}


}   // namespace NSImgStream
}   // namespace NSCam
