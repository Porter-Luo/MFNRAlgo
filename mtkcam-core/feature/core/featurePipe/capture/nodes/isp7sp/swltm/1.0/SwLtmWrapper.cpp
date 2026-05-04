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
 * MediaTek Inc. (C) 2024. All rights reserved.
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

#include "feature/core/featurePipe/capture/nodes/isp7sp/swltm/SwLtmWrapper.h"

#include <mtk_ltm_interface.h>
#include <vector>

#include "mtkcam-interfaces/isphal/IspTuningMeta.h"
#include "mtkcam-interfaces/utils/ndd/ndd_autogen_def.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-core/feature/featurePipe/CaptureNddProvider.h"
#include "mtkcam-core/aaa/isphal/include/v4/isphal/IspControls.h"
#include "mtkcam-core/aaa/isphal/src/include/isphalimp/v4/ispblocks/IspBlockControls.h"

#define PIPE_CLASS_TAG "P2ANode"
#define PIPE_TRACE TRACE_P2A_NODE
#include "feature/core/featurePipe/core/include/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eModule;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

SwLtmWrapper::SwLtmWrapper(const InitParam &initParam) {
  mHalMeta = initParam.halMeta;
  mAppMeta = initParam.appMeta;
  mSensorId = initParam.sensorId;
  mpRgbInBuf = initParam.pRgbInBuf;
  mpRgbOutBuf = initParam.pRgbOutBuf;
  mCropRegion = initParam.cropRegion;
}

bool SwLtmWrapper::process() {
  if (!modelInit()) {
    MY_LOGE("LTM model init failed.");
    return false;
  }

  if (!modelProcess()) {
    MY_LOGE("LTM model process failed.");
    return false;
  }

  if (!modelUninit()) {
    MY_LOGE("LTM model uninit failed.");
    return false;
  }

  return true;
}

bool SwLtmWrapper::modelInit() {
  mtk_ltm_open_param openParam;
  openParam.mtk_ltm_mode = 1;  // LTM only

  MSize bufSize = mpRgbInBuf->getImgSize();
  if (mCropRegion.s.w != 0) {
    openParam.orig_w =
      bufSize.w * (static_cast<float>(bufSize.w) / mCropRegion.s.w);
    openParam.roi_offset_x =
      mCropRegion.p.x * (static_cast<float>(bufSize.w) / mCropRegion.s.w);
  } else {
    openParam.orig_w = bufSize.w;
    openParam.roi_offset_x = 0;
  }

  if (mCropRegion.s.h != 0) {
    openParam.orig_h =
      bufSize.h * (static_cast<float>(bufSize.h) / mCropRegion.s.h);
    openParam.roi_offset_y =
      mCropRegion.p.y * (static_cast<float>(bufSize.h) / mCropRegion.s.h);
  } else {
    openParam.orig_h = bufSize.h;
    openParam.roi_offset_y = 0;
  }

  MY_LOGD("bufSize: %dx%d, orig_w: %d, orig_h: %d, "
    "roi_offset_x: %d, roi_offset_y: %d",
    bufSize.w, bufSize.h, openParam.orig_w, openParam.orig_h,
    openParam.roi_offset_x, openParam.roi_offset_y);

  IMetadata::Memory p2Param;
  if (!IMetadata::getEntry<IMetadata::Memory>(mHalMeta,
        MTK_ISP_TONE_H_DATA, p2Param)) {
    MY_LOGF("cannot get mtk_ltmp2_param.");
  } else {
    if (p2Param.size() != sizeof(mtk::isphal::v1_0::HLR_INFO)) {
      MY_LOGF("mtk_ltmp2_param size mismatch. input: %lu, expected: %zu",
        p2Param.size(), sizeof(mtk::isphal::v1_0::HLR_INFO));
    } else {
      auto HLR_info =
        reinterpret_cast<mtk::isphal::v1_0::_HLR_INFO*>(p2Param.editArray());
      HLR_info->hlr_efct_on = 0;
      openParam.p2.tuning =
        const_cast<void*>(static_cast<const void*>(p2Param.array()));
      openParam.p2.size = p2Param.size();
    }
  }

  IMetadata::Memory p3Param;
  if (!IMetadata::getEntry<IMetadata::Memory>(mHalMeta,
        MTK_LTM_DATA, p3Param)) {
    MY_LOGF("cannot get mtk_ltmp3_param.");
  } else {
    if (p3Param.size() != sizeof(mtk::isphal::v1_0::ltm_meta_info)) {
      MY_LOGF("mtk_ltmp3_param size mismatch. input: %lu, expected: %zu",
        p3Param.size(), sizeof(mtk::isphal::v1_0::ltm_meta_info));
    } else {
      openParam.p3.tuning =
        const_cast<void*>(static_cast<const void*>(p3Param.array()));
      openParam.p3.size = p3Param.size();
    }
  }

  int ret = ltm_open(&openParam, &mModelInstance);
  if (ret == 0 || mModelInstance == nullptr) {
    MY_LOGE("ltm_open failed.");
    return false;
  }

  nddDump(eModule::kSWLTM_OPEN_PARAM, nullptr,
    reinterpret_cast<void*>(&openParam), sizeof(mtk_ltm_open_param));
  nddDump(eModule::kSWLTM_P2_PARAM, nullptr,
    openParam.p2.tuning, p2Param.size());
  nddDump(eModule::kSWLTM_P3_PARAM, nullptr,
    openParam.p3.tuning, p3Param.size());

  MY_LOGD("ltm_open done.");
  return true;
}

bool SwLtmWrapper::modelProcess() {
  mtk_ltm_process_param processParam;
  processParam.tile_w = mpRgbInBuf->getImgSize().w;
  processParam.tile_h = mpRgbInBuf->getImgSize().h;
  processParam.tile_offset_x = 0;
  processParam.tile_offset_y = 0;
  processParam.tile_padding_t = 0;
  processParam.tile_padding_b = 0;
  processParam.tile_padding_l = 0;
  processParam.tile_padding_r = 0;
  processParam.in2 = reinterpret_cast<void*>(mpRgbInBuf->getBufVA(0));
  processParam.in2_fd = mpRgbInBuf->getFD();
  size_t planeCount = mpRgbInBuf->getPlaneCount();
  for (int idx = 0; idx < planeCount; idx++) {
    processParam.in2_buf_size += mpRgbInBuf->getBufSizeInBytes(idx);
  }
  processParam.out = reinterpret_cast<void*>(mpRgbOutBuf->getBufVA(0));
  processParam.out_fd = mpRgbOutBuf->getFD();
  planeCount = mpRgbOutBuf->getPlaneCount();
  for (int idx = 0; idx < planeCount; idx++) {
    processParam.out_buf_size += mpRgbOutBuf->getBufSizeInBytes(idx);
  }
  processParam.net_bit_depth = 14;  // 32-bit per pixel with 14-bit valid data.
  processParam.lsc_wb_bit_depth = 0;

  processParam.out_format = 1;  // unpacked RGB
  processParam.out_w = mpRgbOutBuf->getImgSize().w;
  processParam.out_h = mpRgbOutBuf->getImgSize().h;
  processParam.out_stride = mpRgbOutBuf->getBufStridesInBytes(0);
  MY_LOGD("in2_buf_size: %d, out_buf_size: %d, out_stride: %d.",
    processParam.in2_buf_size, processParam.out_buf_size,
    processParam.out_stride);
  processParam.out_offset_x = 0;
  processParam.out_offset_y = 0;

  int ret = ltm_process(mModelInstance, &processParam);
  if (ret == 0) {
    MY_LOGE("ltm_close failed.");
    return false;
  }

  nddDump(eModule::kSWLTM_PROCESS_PARAM, nullptr,
    reinterpret_cast<void*>(&processParam), sizeof(mtk_ltm_process_param));
  nddDump(eModule::kSWLTM_IN, mpRgbInBuf);
  mpRgbOutBuf->syncCache(mcam::eCACHECTRL_FLUSH);
  nddDump(eModule::kSWLTM_OUT, mpRgbOutBuf);

  MY_LOGD("ltm_process done.");
  return true;
}

bool SwLtmWrapper::modelUninit() {
  mtk_ltm_close_param closeParam;

  int ret = ltm_close(mModelInstance, &closeParam);
  if (ret == 0) {
    MY_LOGE("ltm_close failed.");
    return false;
  }
  mModelInstance = nullptr;
  MY_LOGD("ltm_close done.");
  return true;
}

void SwLtmWrapper::nddDump(eModule port,
                           mcam::IImageBuffer* mpBuf,
                           void* pParam,
                           size_t size) {
  DumpData dumpData = DumpData(port, EStage_TR_SWLTM, mSensorId);
  if (mpBuf != nullptr) {
    CaptureNddProvider::dump(
      PIPE_CLASS_TAG, *mHalMeta, mpBuf, dumpData);
  } else {
    CaptureNddProvider::dump(
      PIPE_CLASS_TAG, *mHalMeta, pParam, size, dumpData);
  }
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
