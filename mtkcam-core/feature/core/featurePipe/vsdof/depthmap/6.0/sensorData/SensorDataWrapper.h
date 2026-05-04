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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_SENSORDATA_SENSORDATAWRAPPER_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_SENSORDATA_SENSORDATAWRAPPER_H_

#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include "OISWarpMap/VectWarpMapTrans.h"

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

using SENSOR_ID_T = int32_t;

enum eDirection {
  DIRECTION_FORWARD,
  DIRECTION_BACKWARD,
  DIRECTION_INVALID
};
static const std::string toDirectionStr(const eDirection& m) {
  switch (m) {
    case DIRECTION_FORWARD:         return "FORWARD";
    case DIRECTION_BACKWARD:        return "BACKWARD";
    default:                        return "NONE";
  }
}

struct OISGridQueryParam_T {
  // ois displacement
  mcam::IImageBuffer* pInDisplacement     = nullptr;
  // rotated or rotate back
  eDirection direction                    = DIRECTION_INVALID;
  // sensor id
  SENSOR_ID_T sensorID                    = -1;
  bool isMain                             = false;
  // sensor crop info
  SensorCropWinInfo sensorCrop;  // auto-filled
  // tg crop
  MRect p1Crop                            = MRect(MPoint(0, 0), MSize(0, 0));
  // P2 size info
  MSize srcImgSize                        = MSize(0, 0);
  MSize rzImgSize                         = MSize(0, 0);
  MSize rotImgSize                        = MSize(0, 0);
  int32_t rotAngle                        = -1;
  MRect p2Crop                            = MRect(MPoint(0, 0), MSize(0, 0));

  // below are output
  mcam::IImageBuffer* pOutWmap            = nullptr;

  OISGridQueryParam_T(mcam::IImageBuffer* const _pIn,
                      mcam::IImageBuffer* const _pOut,
                      const SENSOR_ID_T _sensorID,
                      const bool _isMain,
                      const eDirection _direction,
                      const MRect _p1Crop,
                      const MSize _srcImgSize,
                      const MSize _rzImgSize,
                      const MSize _rotImgSize,
                      const int32_t _rotAngle,
                      const MRect _p2Crop)
    : pInDisplacement(_pIn),
      pOutWmap(_pOut),
      direction(_direction),
      sensorID(_sensorID),
      isMain(_isMain),
      p1Crop(_p1Crop),
      srcImgSize(_srcImgSize),
      rzImgSize(_rzImgSize),
      rotImgSize(_rotImgSize),
      rotAngle(_rotAngle),
      p2Crop(_p2Crop) {
    auto ret = std::memset(&sensorCrop, 0, sizeof(sensorCrop));
  }

  std::string toStr() const {
    std::ostringstream oss;
    oss << ".pInOis="         << static_cast<void*>(pInDisplacement)     << " "
        << ".direction="      << toDirectionStr(direction)               << " "
        << ".sensorID="       << sensorID                                << " "
        << ".isMain="         << isMain                                  << " "
        << ".sensorCrop={"
        << ".full_w="         << sensorCrop.full_w                       << " "
        << ".full_h="         << sensorCrop.full_h                       << " "
        << ".x0_offset="      << sensorCrop.x0_offset                    << " "
        << ".y0_offset="      << sensorCrop.y0_offset                    << " "
        << ".w0_size="        << sensorCrop.w0_size                      << " "
        << ".h0_size="        << sensorCrop.h0_size                      << " "
        << ".scale_w="        << sensorCrop.scale_w                      << " "
        << ".scale_h="        << sensorCrop.scale_h                      << " "
        << ".x1_offset="      << sensorCrop.x1_offset                    << " "
        << ".y1_offset="      << sensorCrop.y1_offset                    << " "
        << ".w1_size="        << sensorCrop.w1_size                      << " "
        << ".h1_size="        << sensorCrop.h1_size                      << " "
        << ".x2_tg_offset="   << sensorCrop.x2_tg_offset                 << " "
        << ".y2_tg_offset="   << sensorCrop.y2_tg_offset                 << " "
        << ".w2_tg_size="     << sensorCrop.w2_tg_size                   << " "
        << ".h2_tg_size="     << sensorCrop.h2_tg_size
        << "} "
        << ".p1Crop={"        << p1Crop.p.x     << " " << p1Crop.p.y     << " "
                              << p1Crop.s.w     << " " << p1Crop.s.h
        << "} "
        << ".srcImgSize="     << srcImgSize.w   << "x" << srcImgSize.h   << " "
        << ".p2Crop={"        << p2Crop.p.x     << " " << p2Crop.p.y     << " "
                              << p2Crop.s.w     << " " << p2Crop.s.h
        << "} "
        << ".rzImgSize="      << rzImgSize.w    << "x" << rzImgSize.h    << " "
        << ".rotImgSize"      << rotImgSize.w   << "x" << rotImgSize.h   << " "
        << ".rotAngle="       << rotAngle       << " "
        << ".pOutWmap="       << static_cast<void*>(pOutWmap)            << " "
        << ".outWmapSize="    << pOutWmap->getImgSize().w
                              << "x"
                              << pOutWmap->getImgSize().h;
    return oss.str();
  }
};

class SensorDataWrapper final {
 public:
  SensorDataWrapper(const SENSOR_ID_T sensorID,
                    const MSize oisVecSize);
  virtual ~SensorDataWrapper();

 public:
  void getOISGrid(const OISGridQueryParam_T& query);

 private:
  void __init();
  void __unInit();

 private:
  const SENSOR_ID_T __SENSOR_ID;
  const MSize __OISVECTORSIZE;

  std::mutex __instanceLock;
  std::shared_ptr<mcam::IImageBuffer> __oisWorkingBuffer;
  std::unique_ptr<VectWarpMapTrans> __vwmtInstance;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_SENSORDATA_SENSORDATAWRAPPER_H_
