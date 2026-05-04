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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#define LOG_TAG "DepthMapPipe/SensorContext"

#include "feature/core/featurePipe/vsdof/wrapper/SensorContext.h"

#include <memory>
#include <vector>

#include "feature/core/featurePipe/vsdof/wrapper/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

SensorContext::SensorContext(const MUINT32& sensorID) : mSensorID(sensorID) {
  TRACE_FUNC_ENTER();
  this->init();
  TRACE_FUNC_EXIT();
}

SensorContext::~SensorContext() {
  TRACE_FUNC_ENTER();
  this->uninit();
  TRACE_FUNC_EXIT();
}

size_t SensorContext::getISPBufferSize() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mISPHalInfo.imgsys_streaming_meta_size;
}

MVOID SensorContext::init() {
  TRACE_FUNC_ENTER();
  mISPHal = mtk::ispcf::IHalISPAdapter::createInstance(mSensorID,
    VSDOF_USER_ID);
  if (!mISPHal->queryISPBufferInfo(&mISPHalInfo)) {
    CAM_ULOGME("Query ISPBufInfo failed, sensorID:%u", mSensorID);
  } else {
    CAM_ULOGMD("id:%u, imgsys streaming meta size:%zu",
               mSensorID, mISPHalInfo.imgsys_streaming_meta_size);
  }
  TRACE_FUNC_EXIT();
}

MVOID SensorContext::uninit() {
  TRACE_FUNC_ENTER();
  mISPHal = NULL;
  TRACE_FUNC_EXIT();
}

SensorContextMap::SensorContextMap() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

SensorContextMap::~SensorContextMap() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MVOID SensorContextMap::init(const std::vector<MUINT32>& sensorIDs) {
  TRACE_FUNC_ENTER();
  for (const MUINT32& id : sensorIDs) {
    if (id != -1 && mMap[id] == NULL) {
      mMap[id] = std::make_shared<SensorContext>(id);
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID SensorContextMap::uninit() {
  TRACE_FUNC_ENTER();
  mMap.clear();
  TRACE_FUNC_EXIT();
}

SensorContextPtr SensorContextMap::find(const MUINT32& id) const {
  TRACE_FUNC_ENTER();
  SensorContextPtr ptr;
  auto it = mMap.find(id);
  if (it != mMap.end()) {
    ptr = it->second;
  } else {
    ptr = nullptr;
    CAM_ULOGME("Cannot find ISPHal instance with sensorID:%u", id);
  }
  TRACE_FUNC_EXIT();
  return ptr;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

