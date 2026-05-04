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

#define LOG_TAG "MtkCam/TPI_PreprocPredata"

#include <algorithm>
#include <vector>

#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
using NSCam::NSPipelinePlugin::Preproc;
using NSCam::NSPipelinePlugin::PreprocPlugin;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::eSelStage_CFG;
using NSCam::NSPipelinePlugin::eSelStage_P1;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::ePreprocType_PreData;
using NSCam::NSPipelinePlugin::ePreprocType_PostData;
using NSCam::EImageFormat;
using NSCam::eImgFmt_NV12;
using NSCam::eImgFmt_NV21;
using NSCam::eImgFmt_UNKNOWN;
using NSCam::eImgFmt_YV12;
using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::MERROR;
using NSCam::MSize;
#ifdef LOG_TAG
#endif  // LOG_TAG

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define FUNCTION_IN MY_LOGD("%s +", __FUNCTION__)
#define FUNCTION_OUT MY_LOGD("%s -", __FUNCTION__)

CAM_ULOG_DECLARE_MODULE_ID(MOD_CUST_ZONE);

class Preproc_PreData : public PreprocPlugin::IProvider {
 public:
  typedef PreprocPlugin::Property Property;
  typedef PreprocPlugin::Selection Selection;
  typedef PreprocPlugin::Request::Ptr RequestPtr;
  typedef PreprocPlugin::RequestCallback::Ptr RequestCallbackPtr;

 public:
  Preproc_PreData();
  ~Preproc_PreData();
  const Property& property();
  void init();
  void uninit();
  bool negotiate(Selection& sel);
  bool process(RequestPtr pRequest, RequestCallbackPtr pCallback);
  void abort(std::vector<RequestPtr>& pRequests);

 private:
  bool getConfigSetting(Selection& sel);
  bool getP1RunTimeSetting(Selection& sel);
};

Preproc_PreData::Preproc_PreData() {
  MY_LOGI("create PreprocPreData plugin");
}

Preproc_PreData::~Preproc_PreData() {
  MY_LOGI("destroy PreprocPreData plugin");
}
const Preproc_PreData::Property& Preproc_PreData::property() {
  static Property prop;
  static bool inited;

  if (!inited) {
    prop.mName = "MTK Preproc PreData";
    prop.mPluginType = ePreprocType_PreData;
    prop.mAPUDirCouple = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.preproc.predata.mAPUDirCouple", 0);

    MY_LOGD("Preproc_PreData property: mAPUDirCouple: %d", prop.mAPUDirCouple);
  }
  return prop;
}

bool Preproc_PreData::negotiate(Selection& sel) {
  bool ret = true;

  if (sel.mSelStage == eSelStage_CFG) {
    ret = getConfigSetting(sel);
  } else if (sel.mSelStage == eSelStage_P1) {
    ret = getP1RunTimeSetting(sel);
  }

  return ret;
}

bool Preproc_PreData::getConfigSetting(Selection& sel) {
  sel.mCfgRun = NSCam::Utils::Properties::property_get_bool(
                              "vendor.debug.preproc.predata.cfgRun", 0);

  sel.mIMetadataApp.setRequired(MTRUE);
  sel.mLastP1OMetadataHal.setRequired(MTRUE);
  sel.mLastP1OMetadataApp.setRequired(MTRUE);

  // example for using SessionParam in config time negotiate
  IMetadata* meta = sel.mIMetadataApp.getControl().get();
  MY_LOGD("sessionMeta=%p", meta);
  if (meta) {
    IMetadata::IEntry entry = meta->entryFor(MTK_CONTROL_CAPTURE_ZSL_MODE);
    if (!entry.isEmpty()) {
      auto val = entry.itemAt(0, NSCam::Type2Type<MUINT8>());
      MY_LOGD("debug: check  MTK_CONTROL_CAPTURE_ZSL_MODE: %d", val);
    } else {
      MY_LOGE("debug: no  MTK_CONTROL_CAPTURE_ZSL_MODE tag");
    }
  } else {
    MY_LOGE("debug: no in app metadata");
  }

  return true;
}

bool Preproc_PreData::getP1RunTimeSetting(Selection& sel) {
  (void)sel;
  auto prop = property();
  sel.mDoAPUDirCouple = prop.mAPUDirCouple;
  sel.mRun = true;
  // example for using appMeta in runtime negotiate
  IMetadata* meta = sel.mIMetadataApp.getControl().get();
  if (meta) {
    IMetadata::IEntry entry = meta->entryFor(MTK_CONTROL_CAPTURE_INTENT);
    if (!entry.isEmpty()) {
      auto val = entry.itemAt(0, NSCam::Type2Type<MUINT8>());
      MY_LOGD("debug: check capture intent: %d", val);
    } else {
      MY_LOGE("debug: no capture intent tag");
    }
  } else {
    MY_LOGE("debug: no in app metadata");
  }

  // example for using last P1 out appMeta in runtime negotiate
  IMetadata* lastHalmeta = sel.mLastP1OMetadataHal.getControl().get();
  if (lastHalmeta) {
    IMetadata::IEntry entry = lastHalmeta->entryFor(
                                    MTK_P1NODE_FRAME_START_TIMESTAMP);
    if (!entry.isEmpty()) {
      auto val = entry.itemAt(0, NSCam::Type2Type<MINT64>());
      MY_LOGD("debug: check last timestamp: %lld", val);
    } else {
      MY_LOGE("debug: no last timestamp tag");
    }
  } else {
    MY_LOGE("debug: no in last hal metadata");
  }

  return true;
}

void Preproc_PreData::init() {
  MY_LOGI("init Preproc predata plugin");
}

void Preproc_PreData::uninit() {
  MY_LOGI("uninit Preproc predata plugin");
}

void Preproc_PreData::abort(std::vector<RequestPtr>& pRequests) {
  (void)pRequests;
  MY_LOGD("uninit Preproc predata plugin");
}

bool Preproc_PreData::process(RequestPtr pRequest,
                             RequestCallbackPtr pCallback) {
  (void)pCallback;
  bool ret = false;

  // simulate delay 10 ms
  // usleep(10000);
  ret = true;
  MY_LOGD("exit PREPROC_PreData ret=%s", (ret ? "OK" : "FAILED"));
  return ret;
}

REGISTER_PLUGIN_PROVIDER(Preproc, Preproc_PreData);
