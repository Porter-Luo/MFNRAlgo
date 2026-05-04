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

#include "p2gMgr/SensorContext.h"
#include <mtkcam-core/feature/pputil/PropUtil.h>
#include <memory>
#include <vector>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "SensorCtx"
#define PIPE_TRACE TRACE_SENSOR_CONTEXT
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using PPUtil::SENSOR_ID;

SensorContext::SensorContext(const PPUtil::UserID& userID,
                             const SENSOR_ID& sensorID,
                             bool provideME, bool provideStt)
  : mUserID(userID)
  , mSensorID(sensorID)
  , mProvideME(provideME)
  , mProvideStt(provideStt) {
  TRACE_FUNC_ENTER();
  init();
  TRACE_FUNC_EXIT();
}

SensorContext::~SensorContext() {
  TRACE_FUNC_ENTER();
  uninit();
  TRACE_FUNC_EXIT();
}

void SensorContext::initMEProd() {
  TRACE_FUNC_ENTER();
  mMEProd = MEProdImp::getInstance(PIPE_CLASS_TAG, mSensorID.u32());
  bool ret = mMEProd ? mMEProd->startME() : false;
  MY_LOGD("meProd: startME %s: MEProdImp(%p)",
    ret ? "ok" : "failed", mMEProd.get());
  TRACE_FUNC_EXIT();
}

void SensorContext::uninitMEProd() {
  TRACE_FUNC_ENTER();
  if (mMEProd) {
    mMEProd->stopME();
    mMEProd = NULL;
  }
  TRACE_FUNC_EXIT();
}

void SensorContext::earlyReleaseMEProd() {
  uninitMEProd();
}

void SensorContext::initSttProd() {
  TRACE_FUNC_ENTER();
  mSttProd = SttProdImp::getInstance(PIPE_CLASS_TAG, mSensorID.u32());
  bool ret = mSttProd ? mSttProd->startStt() : false;
  MY_LOGD("sttProd: startME %s: SttProdImp(%p)",
    ret ? "ok" : "failed", mSttProd.get());
  TRACE_FUNC_EXIT();
}

void SensorContext::uninitSttProd() {
  TRACE_FUNC_ENTER();
  if (mSttProd) {
    mSttProd->stopStt();
    mSttProd = NULL;
  }
  TRACE_FUNC_EXIT();
}

void SensorContext::earlyReleaseSttProd() {
  uninitSttProd();
}



void SensorContext::init() {
  if (mSensorID.isValid()) {
      mISPHal = mtk::ispcf::IHalISPAdapter::createInstance(mSensorID.u32(),
                                                           mUserID.u64());
     if (mProvideME) initMEProd();
     if (mProvideStt) initSttProd();
  }
}

void SensorContext::uninit() {
  TRACE_FUNC_ENTER();
  if (mProvideME) uninitMEProd();
  if (mProvideStt) uninitSttProd();
  mISPHal = NULL;
  TRACE_FUNC_EXIT();
}

SensorContextMap::SensorContextMap() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

SensorContextMap::~SensorContextMap() {
  TRACE_FUNC_ENTER();
  uninit();
  TRACE_FUNC_EXIT();
}

void SensorContextMap::init(const PPUtil::UserID& userID,
                            const std::vector<SENSOR_ID>& sensorIDs,
                            bool provideME, bool provideStt) {
  TRACE_FUNC_ENTER();
  bool useUser = PPUtil::property_get_int32(KEY_INDEPEND_ISPHAL,
                                            VAL_INDEPEND_ISPHAL);
  for (const SENSOR_ID& id : sensorIDs) {
    MUINT32 u32 = id.u32();
    if (id.isValid() && mMap[u32] == NULL) {
      mMap[u32] = std::make_shared<SensorContext>(useUser ? userID : "", id,
                                           provideME, provideStt);
    }
  }
  TRACE_FUNC_EXIT();
}

void SensorContextMap::uninit() {
  TRACE_FUNC_ENTER();
  mMap.clear();
  TRACE_FUNC_EXIT();
}

SensorContextPtr SensorContextMap::find(const SENSOR_ID& sensorID) const {
  TRACE_FUNC_ENTER();
  SensorContextPtr ptr;
  auto it = mMap.find(sensorID.u32());
  ptr = (it != mMap.end()) ? it->second : NULL;
  TRACE_FUNC_EXIT();
  return ptr;
}

void SensorContextMap::earlyReleaseMEProd() {
  TRACE_FUNC_ENTER();
  for (const auto& it : mMap) {
    SensorContextPtr sc = it.second;
    if (sc) sc->earlyReleaseMEProd();
  }
  TRACE_FUNC_EXIT();
}

void SensorContextMap::earlyReleaseSttProd() {
  TRACE_FUNC_ENTER();
  for (const auto& it : mMap) {
    SensorContextPtr sc = it.second;
    if (sc) sc->earlyReleaseSttProd();
  }

  TRACE_FUNC_EXIT();
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

