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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#define LOG_TAG "DepthMapPipe/SensorDataWrapper"

#include "6.0/sensorData/SensorDataWrapper.h"

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

SensorDataWrapper::SensorDataWrapper(const SENSOR_ID_T sensorID,
                                     const MSize oisVecSize)
    : __SENSOR_ID(sensorID),
      __OISVECTORSIZE(oisVecSize) {
  CAM_ULOGM_TAGLIFE("SensorDataWrapper::ctor");
  __init();
  VSDOF_LOGI("ctor, this:%p {.sensorID=%d .oisVectorSize=%dx%d}",
              this, __SENSOR_ID, __OISVECTORSIZE.w, __OISVECTORSIZE.h);
}

void SensorDataWrapper::getOISGrid(const OISGridQueryParam_T& query) {
  VWMTInput in;
  {
    auto pOIS = query.pInDisplacement->getBufVA(0);
    {
      in.inOisX = reinterpret_cast<double*>(pOIS);
    }
    {
      pOIS += __OISVECTORSIZE.w * __OISVECTORSIZE.h * sizeof(double);
      in.inOisY = reinterpret_cast<double*>(pOIS);
    }
    // hack
    {
      in.vect_w = query.pInDisplacement->getImgSize().w / __OISVECTORSIZE.h;
      in.vect_h = __OISVECTORSIZE.h;
    }
    in.dir = query.direction == DIRECTION_FORWARD ? VWMT_DIRECTION_FORWARD
                                                  : VWMT_DIRECTION_BACKWARD;
    // sensor crop
    in.imgSizeDesc.sensorSize[0]  = query.sensorCrop.full_w;
    in.imgSizeDesc.sensorSize[1]  = query.sensorCrop.full_h;
    in.imgSizeDesc.analogCrop[0]  = query.sensorCrop.x0_offset;
    in.imgSizeDesc.analogCrop[1]  = query.sensorCrop.y0_offset;
    in.imgSizeDesc.analogCrop[2]  = query.sensorCrop.w0_size;
    in.imgSizeDesc.analogCrop[3]  = query.sensorCrop.h0_size;
    in.imgSizeDesc.binningSize[0] = query.sensorCrop.scale_w;
    in.imgSizeDesc.binningSize[1] = query.sensorCrop.scale_h;
    in.imgSizeDesc.digitalCrop[0] = query.sensorCrop.x1_offset;
    in.imgSizeDesc.digitalCrop[1] = query.sensorCrop.y1_offset;
    in.imgSizeDesc.digitalCrop[2] = query.sensorCrop.w1_size;
    in.imgSizeDesc.digitalCrop[3] = query.sensorCrop.h1_size;
    in.imgSizeDesc.tgCrop[0]      = query.sensorCrop.x2_tg_offset;
    in.imgSizeDesc.tgCrop[1]      = query.sensorCrop.y2_tg_offset;
    in.imgSizeDesc.tgCrop[2]      = query.sensorCrop.w2_tg_size;
    in.imgSizeDesc.tgCrop[3]      = query.sensorCrop.h2_tg_size;
    // p1 crop
    in.imgSizeDesc.p1Crop[0]      = query.p1Crop.p.x;
    in.imgSizeDesc.p1Crop[1]      = query.p1Crop.p.y;
    in.imgSizeDesc.p1Crop[2]      = query.p1Crop.s.w;
    in.imgSizeDesc.p1Crop[3]      = query.p1Crop.s.h;
    in.imgSizeDesc.p1Resize[0]    = query.srcImgSize.w;
    in.imgSizeDesc.p1Resize[1]    = query.srcImgSize.h;
    // p2
    in.gridParam.inWidth          = query.srcImgSize.w;
    in.gridParam.inHeight         = query.srcImgSize.h;
    in.gridParam.resizeWidth      = query.rzImgSize.w;
    in.gridParam.resizeHeight     = query.rzImgSize.h;
    in.gridParam.cropX            = query.p2Crop.p.x;
    in.gridParam.cropY            = query.p2Crop.p.y;
    in.gridParam.cropWidth        = query.p2Crop.s.w;
    in.gridParam.cropHeight       = query.p2Crop.s.h;
    in.gridParam.rotWidth         = query.rotImgSize.w;
    in.gridParam.rotHeight        = query.rotImgSize.h;
    in.gridParam.rotDegree        = query.rotAngle;
  }
  VWMTOutput out;
  {
    out.gridOut[0] = reinterpret_cast<int*>(query.pOutWmap->getBufVA(0));
    out.gridOut[1] = reinterpret_cast<int*>(query.pOutWmap->getBufVA(1));
  }
  {
    CAM_ULOGM_TAGLIFE("SensorDataWrapper::getOISGrid");
    std::lock_guard<std::mutex> _l(__instanceLock);
    VSDOF_LOGD("[oisVecToGrid] +, this:%p vect_w/vect_h=%d/%d",
               this, in.vect_w, in.vect_h);
    __vwmtInstance->oisVecToGrid(in, out);
    VSDOF_LOGD("[oisVecToGrid] -, this:%p Query={%s}",
               this, query.toStr().c_str());
  }
}

void SensorDataWrapper::__init() {
  CAM_ULOGM_TAGLIFE("SensorDataWrapper::__init");
  // Create VWMT
  __vwmtInstance.reset(new VectWarpMapTrans(__OISVECTORSIZE.w,
                                            __OISVECTORSIZE.h));
  // Create working buffer
  const size_t workingBufSize = __vwmtInstance->getWorkingBufferSize();
  {
    const uint32_t usage = mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                           mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;
    mcam::IImageBufferAllocator::ImgParam param(eImgFmt_BLOB,
                                                MSize(workingBufSize, 1),
                                                usage);
    const char* bufName = "OIS_WORKING_BUF";
    __oisWorkingBuffer = mcam::IImageBufferAllocator::alloc(
                            "DMP_", bufName, param);
    if (__oisWorkingBuffer) {
      __oisWorkingBuffer->lockBuf(bufName, usage);
      __vwmtInstance->setWorkingBuffer(
          reinterpret_cast<char*>(__oisWorkingBuffer->getBufVA(0)));
    }
  }
  VSDOF_LOGI(".vwmt=%p .workingBuf=%p .workingBufSize=%zu",
              static_cast<void*>(__vwmtInstance.get()),
              static_cast<void*>(__oisWorkingBuffer.get()),
              workingBufSize);
}

void SensorDataWrapper::__unInit() {
  CAM_ULOGM_TAGLIFE("SensorDataWrapper::__unInit");
  if (__oisWorkingBuffer) {
    __oisWorkingBuffer->unlockBuf(LOG_TAG);
  }
}

SensorDataWrapper::~SensorDataWrapper() {
  CAM_ULOGM_TAGLIFE("SensorDataWrapper::dtor");
  __unInit();
  VSDOF_LOGI("dtor, this:%p", this);
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
