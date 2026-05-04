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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#include "../../../feature/common/fwmvp/FWMVPAdapterImpNormal.h"

#include <tuple>
#include <vector>

#define ILOG_MODULE_TAG FWMVPAdapterImpNormal
#define ILOG_TRACE 0
#include "mtkcam-core/feature/utils/log/ILogHeader.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_FWMVP);
#include "mtkcam-core/feature/utils/p2/P2Trace.h"

#include "FWMVP_Common.h"

namespace NSCam {
namespace FWMVP {

FWMVPAdapterImpNormal::FWMVPAdapterImpNormal(const char* username)
  : FWMVPAdapterImpBase(username) {
}

FWMVPAdapterImpNormal::~FWMVPAdapterImpNormal() {
  if (mFWMVPLib) {
    mFWMVPLib->destroyInstance();
    mFWMVPLib = NULL;
  }
}

void FWMVPAdapterImpNormal::init(const InitParam& param) {
  mFWMVPLib = MTKHwme::createInstance(HWME_TYPE_MEMVP);
}

bool FWMVPAdapterImpNormal::process(const ProcessParam& param) {
  TRACE_FUNC_ENTER();

  MY_LOGD("fwmvp: process +");
  bool ret = false;

  ret = checkParam(param) &&
        setSize(param) &&
        setInput(param) &&
        run(param);

  TRACE_FUNC_EXIT();
  return ret;
}

bool FWMVPAdapterImpNormal::process(const ProcessParams& params) {
  bool ret = false;

  if (mFWMVPLib) {
    ret = true;
    for (const ProcessParam& param : params) {
      ret = process(param) && ret;
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void FWMVPAdapterImpNormal::uninit() {
}

bool FWMVPAdapterImpNormal::checkParam(const ProcessParam& param) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  if (!mFWMVPLib) {
    MY_LOGE("fwmvp: missing library instance");
    ret = false;
  }
  if (!param.mIn) {
    MY_LOGE("fwmvp: missing in map");
    ret = false;
  }
  size_t outSize = param.mOut.size();
  if (outSize <= 0 || outSize > MAX_FWMVP_OUT) {
    MY_LOGE("fwmvp: invalid out count(%zu)", outSize);
    ret = false;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool FWMVPAdapterImpNormal::setSize(const ProcessParam& param) {
  mcam::IImageBuffer *in = param.mIn;
  mcam::IImageBuffer* ds0 = NSCam::FWMVP::getBuffer(param.mOut, 0);
  mcam::IImageBuffer* ds1 = NSCam::FWMVP::getBuffer(param.mOut, 1);
  mcam::IImageBuffer* ds2 = NSCam::FWMVP::getBuffer(param.mOut, 2);

  MmapSize mmapSize;
  mmapSize.L0_width = param.mDomainSize.w;
  mmapSize.L0_height = param.mDomainSize.h;
  mmapSize.in_stride = NSCam::FWMVP::getBufStrideInPixel(in, 0);
  mmapSize.out_stride0 = NSCam::FWMVP::getBufStrideInPixel(ds0, 0);
  mmapSize.out_stride1 = NSCam::FWMVP::getBufStrideInPixel(ds1, 0);
  mmapSize.out_stride2 = NSCam::FWMVP::getBufStrideInPixel(ds2, 0);
  return NSCam::FWMVP::setSize(mFWMVPLib, mmapSize);
}

bool FWMVPAdapterImpNormal::setInput(const ProcessParam& param) {
  bool ret = true;
  auto mv_x = NSCam::FWMVP::getVA(param.mIn, 0);
  auto mv_y = NSCam::FWMVP::getVA(param.mIn, 1);
  syncCache(param.mIn, mcam::eCACHECTRL_INVALID);
  MmapAddr inAddr = {
    .addr_x = mv_x,
    .addr_y = mv_y
  };

  ret = FWMVP::setInput(mFWMVPLib, inAddr);

  return ret;
}

bool FWMVPAdapterImpNormal::run(const ProcessParam& param) {
  bool ret = true;
  mcam::IImageBuffer* ds0 = NSCam::FWMVP::getBuffer(param.mOut, 0);
  mcam::IImageBuffer* ds1 = NSCam::FWMVP::getBuffer(param.mOut, 1);
  mcam::IImageBuffer* ds2 = NSCam::FWMVP::getBuffer(param.mOut, 2);

  auto dsmap_x0 = NSCam::FWMVP::getVA(ds0, 0);
  auto dsmap_y0 = NSCam::FWMVP::getVA(ds0, 1);
  auto dsmap_x1 = NSCam::FWMVP::getVA(ds1, 0);
  auto dsmap_y1 = NSCam::FWMVP::getVA(ds1, 1);
  auto dsmap_x2 = NSCam::FWMVP::getVA(ds2, 0);
  auto dsmap_y2 = NSCam::FWMVP::getVA(ds2, 1);

  std::vector<MmapAddr> outAddr = {
    { .addr_x = dsmap_x0, .addr_y = dsmap_y0},
    { .addr_x = dsmap_x1, .addr_y = dsmap_y1},
    { .addr_x = dsmap_x2, .addr_y = dsmap_y2},
  };

  ret = FWMVP::run(mFWMVPLib, outAddr);

  syncCache(ds0, mcam::eCACHECTRL_FLUSH);
  syncCache(ds1, mcam::eCACHECTRL_FLUSH);
  syncCache(ds2, mcam::eCACHECTRL_FLUSH);
  return ret;
}

bool FWMVPAdapterImpNormal::registerBuffer(const mcam::IImageBuffer* buffer,
                                           size_t totalSize) {
  return true;
}

bool FWMVPAdapterImpNormal::unregisterBuffer(const mcam::IImageBuffer* buffer) {
  return true;
}

bool FWMVPAdapterImpNormal::needRegister() {
  return false;
}

}  // namespace FWMVP
}  // namespace NSCam
