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
#define LOG_TAG "FBProvider"
//
#include <stdlib.h>

#include <sstream>
#include <vector>

#include "mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/pipeline/hwnode/NodeId.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Format.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-core/feature/featurePipe/ICaptureFeaturePipe.h"
//
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_FB);
//
namespace MPlugin = NSCam::NSPipelinePlugin;

using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::MRect;
using NSCam::Type2Type;
using NSCam::NSPipelinePlugin::YuvPlugin;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::FDInfoGroup;
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
//
#define ASSERT(cond, msg)          \
  do {                             \
    if (!(cond)) {                 \
      printf("Failed: %s\n", msg); \
      return;                      \
    }                              \
  } while (0)
/******************************************************************************
 *
 ******************************************************************************/
class FBProviderImpl : public YuvPlugin::IProvider {
  typedef YuvPlugin::Property Property;
  typedef YuvPlugin::Selection Selection;
  typedef YuvPlugin::Request::Ptr RequestPtr;
  typedef YuvPlugin::RequestCallback::Ptr RequestCallbackPtr;

 public:
  virtual const Property& property() {
    CAM_ULOGM_APILIFE();
    static Property prop;
    static bool inited;

    if (!inited) {
      prop.mName = "MTK_FB";
      prop.mFeatures = MPlugin::MTK_FEATURE_FB;
      prop.mInPlace = MTRUE;
      prop.mFaceData = MPlugin::eFD_Current;
      prop.mPosition = 0;
      inited = true;
    }
    return prop;
  }

  virtual bool negotiate(Selection& sel) {
    CAM_ULOGM_APILIFE();
    if (0 == mEnable) {
      MY_LOGD("Force off FB plugin");
      return false;
    }
    sel.mIBufferFull.setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_NV21)
        .addAcceptedSize(MPlugin::eImgSize_Full);

    sel.mIMetadataDynamic.setRequired(MTRUE);
    sel.mIMetadataApp.setRequired(MTRUE);
    sel.mIMetadataHal.setRequired(MTRUE);
    sel.mOMetadataApp.setRequired(MTRUE);
    sel.mOMetadataHal.setRequired(MTRUE);

    return true;
  }

  virtual void init() { CAM_ULOGM_APILIFE(); }

  virtual bool process(RequestPtr pRequest,
                       RequestCallbackPtr pCallback = nullptr) {
    CAM_ULOGM_APILIFE();

    mcam::IImageBuffer* pIBufferFull = NULL;
    IMetadata* pIMetataHAL = NULL;

    if (pRequest->mIBufferFull != nullptr) {
      pIBufferFull = pRequest->mIBufferFull->acquire();
      MY_LOGD("[IN] Full image VA: 0x%p", (void*)pIBufferFull->getBufVA(0));
    }

    if (pRequest->mOBufferFull != nullptr) {
      mcam::IImageBuffer* pImgBuffer = pRequest->mOBufferFull->acquire();
      MY_LOGD("[OUT] Full image VA: 0x%p", (void*)pImgBuffer->getBufVA(0));
    }

    if (pRequest->mIMetadataDynamic != nullptr) {
      IMetadata* meta = pRequest->mIMetadataDynamic->acquire();
      if (meta != NULL)
        MY_LOGD("[IN] Dynamic metadata count: %d", meta->count());
      else
        MY_LOGD("[IN] Dynamic metadata empty");
    }

    if (pRequest->mIMetadataHal != nullptr) {
      pIMetataHAL = pRequest->mIMetadataHal->acquire();
      if (pIMetataHAL != NULL)
        MY_LOGD("[IN] HAL metadata count: %d", pIMetataHAL->count());
      else
        MY_LOGD("[IN] HAL metadata empty");
    }

    if (pIBufferFull != NULL && pIMetataHAL != NULL) {
      char* pBufferVa = reinterpret_cast<char*>(pIBufferFull->getBufVA(0));
      MUINT32 stride = pIBufferFull->getBufStridesInBytes(0);

      IMetadata::Memory face_info;
      if (IMetadata::getEntry<IMetadata::Memory>(pIMetataHAL,
            MTK_FEATURE_CAPTURE_FACE_INFO, face_info)) {
        // check size
        if (face_info.size() != sizeof(struct FDInfoGroup)) {
          MY_LOGE("face info mismatch %zu,%zu",
              face_info.size(), sizeof(struct FDInfoGroup));
        } else {
          auto ptr =
             reinterpret_cast<const struct FDInfoGroup*>(face_info.array());
          if (ptr != nullptr) {
            for (auto i = 0; i < ptr->fd_cnt; ++i) {
              auto &faceRect = ptr->fd[i].rect_in_pipe;

              MY_LOGD("Detected Face Rect[%d]: (x,y,w,h) = (%d,%d,%d,%d)",
                i, faceRect.p.x, faceRect.p.y, faceRect.s.w, faceRect.s.h);

              // draw rectangles to output buffer
              auto rb_x = faceRect.p.x + faceRect.s.w;
              auto rb_y = faceRect.p.y + faceRect.s.h;

              // horizontal line
              memset(pBufferVa + stride * faceRect.p.y + faceRect.p.x, 255,
                     faceRect.s.w);
              memset(pBufferVa + stride * rb_y + faceRect.p.x,
                      255, faceRect.s.w);

              // vertical line
              for (size_t j = faceRect.p.y + 1; j < rb_y; j++) {
                *(pBufferVa + stride * j + faceRect.p.x) = 255;
                *(pBufferVa + stride * j + rb_x) = 255;
              }
            }
          }
        }
      }
    }

    if (pCallback != nullptr) {
      MY_LOGD("callback request");
      pCallback->onCompleted(pRequest, true);
    }
    return true;
  }

  virtual void abort(std::vector<RequestPtr>& pRequests) {
    CAM_ULOGM_APILIFE();
  }

  virtual void uninit() { CAM_ULOGM_APILIFE(); }

  FBProviderImpl() {
    CAM_ULOGM_APILIFE();

    mEnable = ::NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.fb.enable", 0);
  }

  virtual ~FBProviderImpl() { CAM_ULOGM_APILIFE(); }

 private:
  int mEnable;
};

namespace NSCam {
namespace NSPipelinePlugin {
REGISTER_PLUGIN_PROVIDER(Yuv, FBProviderImpl);
};  // namespace NSPipelinePlugin
};  // namespace NSCam
