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
#include <mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <cutils/properties.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBufferOps.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-core/feature/hdr10/HDR10P.h>
#include <vector>

#define PIPE_MODULE_TAG "MtkCam/TPI_S_APP_DISP"
#define PIPE_CLASS_TAG "TPIAPPNode_DISP"
#define PIPE_TRACE TRACE_TPI_APP_DISP
#include "mtkcam-core/feature/core/featurePipe/core/include/PipeLog.h"

using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::Join;
using NSCam::NSPipelinePlugin::JoinPlugin;
using NSCam::NSPipelinePlugin::MTK_FEATURE_HDR10_PLUS_3RDPARTY;
using NSCam::NSPipelinePlugin::eSelStage_CFG;
using NSCam::NSPipelinePlugin::eSelStage_P1;
using NSCam::NSPipelinePlugin::eSelStage_P2;
using NSCam::NSPipelinePlugin::eJoinEntry_S_APP_DISP;
using NSCam::hdr10::Hdr10MetaHelper;
using NSCam::IMetadata;

#ifdef LOG_TAG
#undef LOG_TAG
#endif  // LOG_TAG
#define LOG_TAG "MtkCam/TPI_S_APP_DISP"

#define MY_LOGI(fmt, arg...)  CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...)  CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...)  CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...)  CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define FUNCTION_IN   MY_LOGD("%s +", __FUNCTION__)
#define FUNCTION_OUT  MY_LOGD("%s -", __FUNCTION__)

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STREAMING_TPI_APP_DISP);

#define PLUGIN_FEATURE_NAME MTK_FEATURE_HDR10_PLUS_3RDPARTY

class S_APP_DISP_Plugin : public JoinPlugin::IProvider {
 public:
  typedef JoinPlugin::Property Property;
  typedef JoinPlugin::Selection Selection;
  typedef JoinPlugin::Request::Ptr RequestPtr;
  typedef JoinPlugin::RequestCallback::Ptr RequestCallbackPtr;

 public:
  S_APP_DISP_Plugin();
  ~S_APP_DISP_Plugin();
  const Property& property();
  void set(MINT32 openID1, MINT32 openID2);
  void init();
  void uninit();
  bool negotiate(Selection& sel);
  bool process(RequestPtr pRequest, RequestCallbackPtr pCallback);
  void abort(std::vector<RequestPtr> &pRequest);

 private:
  bool getConfigSetting(Selection &sel);
  bool getP1Setting(Selection &sel);
  bool getP2Setting(Selection &sel);

 private:
  int mOpenID1 = 0;
  int mOpenID2 = 0;
  Hdr10MetaHelper hdrHelper = Hdr10MetaHelper(true);
};

S_APP_DISP_Plugin::S_APP_DISP_Plugin() {
  MY_LOGI("create S_APP_DISP plugin");
}

S_APP_DISP_Plugin::~S_APP_DISP_Plugin() {
  MY_LOGI("destroy S_APP_DISP plugin");
}

void S_APP_DISP_Plugin::set(MINT32 openID1, MINT32 openID2) {
  MY_LOGD("set openID1:%d openID2:%d", openID1, openID2);
  mOpenID1 = openID1;
  mOpenID2 = openID2;
}

const S_APP_DISP_Plugin::Property& S_APP_DISP_Plugin::property() {
  static Property prop;
  static bool inited;

  if (!inited) {
      prop.mName = "HDR10+ DISP";
      prop.mFeatures = PLUGIN_FEATURE_NAME;
      inited = true;
  }
  return prop;
}

bool S_APP_DISP_Plugin::negotiate(Selection &sel) {
  bool ret = true;

  if ( sel.mSelStage == eSelStage_CFG ) {
      ret = getConfigSetting(sel);
  } else if ( sel.mSelStage == eSelStage_P1 ) {
      ret = getP1Setting(sel);
  } else if ( sel.mSelStage == eSelStage_P2 ) {
      ret = getP2Setting(sel);
  }

  return ret;
}

bool S_APP_DISP_Plugin::getConfigSetting(Selection &sel) {
  sel.mCfgOrder = 1;
  sel.mCfgJoinEntry = eJoinEntry_S_APP_DISP;
  // only support inplace
  sel.mCfgInplace = MTRUE;

  IMetadata* cfgMeta = sel.mIMetadataApp.getControl().get();
  MBOOL run = MFALSE;
  if (sel.mIsHdr10) {
    MY_LOGI("S_APP_DISP_Plugin: HDR10 is enabled.");
    run = MTRUE;
  } else {
      MY_LOGI("S_APP_DISP_Plugin: HDR10 is not enabled!");
  }

  sel.mCfgRun = run;
  // sel.mOBufferDisplay.setRequired(MTRUE);
  MY_LOGD("REPR DISP Plugin run=%d", sel.mCfgRun);
  return true;
}


bool S_APP_DISP_Plugin::getP1Setting(Selection &sel) {
  (void)sel;
  return true;
}

bool S_APP_DISP_Plugin::getP2Setting(Selection &sel) {
  MBOOL run = MFALSE;
  if (sel.mIsHdr10) {
    MY_LOGI("S_APP_DISP_Plugin: HDR10 is enabled.");
    run = MTRUE;
  } else {
      MY_LOGI("S_APP_DISP_Plugin: HDR10 is not enabled!");
  }

  sel.mP2Run = run;
  return true;
}

void S_APP_DISP_Plugin::init() {
  MY_LOGI("init S_APP_DISP plugin");
  hdrHelper.init();
}

void S_APP_DISP_Plugin::uninit() {
  MY_LOGI("uninit S_APP_DISP plugin");
}

void S_APP_DISP_Plugin::abort(std::vector<RequestPtr> &pRequests) {
  (void)pRequests;
  MY_LOGD("abort S_APP_DISP plugin");
}

bool S_APP_DISP_Plugin::process(
  RequestPtr pRequest, RequestCallbackPtr pCallback) {
  bool ret = false;
  (void)pCallback;
  mcam::IImageBuffer *pImgBuf_Disp = pRequest->mOBufferDisplay->acquire();
  mcam::IImageBuffer *pImgBuf_TCCSO1 = pRequest->mIBufferTCCSO1->acquire();
  int64_t dynamicRangeProfile = pRequest->mDynamicRangeProfile;
  IMetadata* appMetaOut = pRequest->mOMetadataApp->acquire();
  ret = hdrHelper.updateHDR10pMetadata(pImgBuf_TCCSO1,
                                       pImgBuf_Disp,
                                       dynamicRangeProfile,
                                       appMetaOut);

  MY_LOGI("vss(%d), vss_src(%d), tccso2(%d), hdrProfile(%" PRId64 ")",
          !!pRequest->mOBufferVSS,
          !!pRequest->mIBufferMain1,
          !!pRequest->mIBufferTCCSO2,
          pRequest->mDynamicRangeProfile);

  if (pRequest->mOBufferVSS && pRequest->mIBufferTCCSO2 &&
      pRequest->mIBufferMain1) {
    mcam::IImageBuffer *pImgBuf_VSS = pRequest->mOBufferVSS->acquire();
    mcam::IImageBuffer *pImgBuf_VSS_src = pRequest->mIBufferMain1->acquire();
    mcam::IImageBuffer *pImgBuf_TCCSO2 = pRequest->mIBufferTCCSO2->acquire();
    ret = hdrHelper.applyHDR10pVSS(pImgBuf_VSS_src,
                                   pImgBuf_VSS,
                                   pImgBuf_TCCSO2,
                                   dynamicRangeProfile);
    pRequest->mOBufferVSS->release();
    pRequest->mIBufferMain1->release();
    pRequest->mIBufferTCCSO2->release();
  }

  if (pRequest->mOBufferThumbnail && pRequest->mIBufferTCCSO3 &&
      pRequest->mIBufferMain2) {
    mcam::IImageBuffer *pImgBuf_Thumbnail =
          pRequest->mOBufferThumbnail->acquire();
    mcam::IImageBuffer *pImgBuf_Thumbnail_src =
          pRequest->mIBufferMain2->acquire();
    mcam::IImageBuffer *pImgBuf_TCCSO3 = pRequest->mIBufferTCCSO3->acquire();

    ret = hdrHelper.applyHDR10pVSS(pImgBuf_Thumbnail_src,
                                   pImgBuf_Thumbnail,
                                   pImgBuf_TCCSO3,
                                   dynamicRangeProfile);
    pRequest->mOBufferThumbnail->release();
    pRequest->mIBufferTCCSO3->release();
    pRequest->mIBufferMain2->release();
  }

  MY_LOGI("S_APP_DISP_Plugin process, display buffer=%p size=%dx%d",
          pImgBuf_Disp, pImgBuf_Disp->getImgSize().w,
          pImgBuf_Disp->getImgSize().h);

  pRequest->mOBufferDisplay->release();
  pRequest->mIBufferTCCSO1->release();
  return ret;
}

REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, S_APP_DISP_Plugin, PLUGIN_FEATURE_NAME);
