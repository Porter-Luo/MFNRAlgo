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
#ifdef LOG_TAG
#undef LOG_TAG
#endif  // LOG_TAG
#define LOG_TAG "S_TPI_UT"

#include "s_tpi_ut/s_tpi_ut.h"

#include <algorithm>
#include <queue>
#include <string>
#include <vector>
#include <map>
#include <utility>
//
#include "mtkcam-interfaces/utils/std/DebugDrawID.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

//
CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_TPI_PLUGIN);
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define TO_STRING(name) #name

/*****************************************************************************
 *  Unit test base class for provide utility api
 *****************************************************************************/
struct CaseItem{
  int caseId;
  std::vector<std::string> lst;
};

static int caseNo = 0;
const std::vector<CaseItem> caseTable = {
  // FCT testcase list, DO NOT CHANGE caseNo
  {caseNo = 1, {"S_PRETPI_SAT",
                "S_FB_Plugin", "S_GREEN_Plugin", "S_EISQ_Plugin",
                 "S_ASYNC_Plugin", "S_META_Plugin"}},
  {caseNo = 2, {"PRE_SAT_SELECT_WARP",
                "S_FB_Plugin", "S_GREEN_Plugin", "S_EISQ_Plugin",
                 "S_ASYNC_Plugin", "S_META_Plugin"}},
  {caseNo = 3, {"PRE_SATEIS_INONE",
                "S_FB_Plugin", "S_GREEN_Plugin",
                "S_ASYNC_Plugin", "S_META_Plugin"}},
  {caseNo = 4, {"S_FB_Plugin", "S_GREEN_Plugin",
                "S_ASYNC_Plugin", "S_META_Plugin"}},
  {caseNo = 5, {"S_FB_Plugin", "S_GREEN_Plugin", "S_EISQ_Plugin",
                "S_ASYNC_Plugin", "S_META_Plugin"}},
  {caseNo = 6, {"S_MULTI_DISP_Plugin", "S_MULTI_RECQ_Plugin"}},
  {caseNo = 7, {"PRE_SAT_SELECT_WARP",
                "S_MULTI_DISP_Plugin", "S_MULTI_RECQ_Plugin"}},
  {caseNo = 8, {"PRE_SAT_EXT", "PRE_EIS_EXT",
                "S_FB_Plugin", "S_GREEN_Plugin",
                 "S_ASYNC_Plugin", "S_META_Plugin"}},
  {caseNo = 9, {"PRE_SAT_FUSION",
                "S_FB_Plugin", "S_GREEN_Plugin", "S_EISQ_Plugin",
                 "S_ASYNC_Plugin", "S_META_Plugin"}},
  {caseNo = 10, {"PRE_SAT_FUSION",
                "S_FB_Plugin", "S_GREEN_Plugin",
                 "S_ASYNC_Plugin", "S_META_Plugin"}},
  {caseNo = 11, {"PRE_SAT_SELECT_WARP",
                "S_FB_Plugin", "S_GREEN_Plugin",
                 "S_ASYNC_Plugin", "S_META_Plugin"}},
  // Backup FCT testcase list, to verify
  {caseNo = 50, {"S_MULTI_DISP_Plugin", "S_MULTI_RECQ_Plugin",
                 "S_ASYNC_Plugin", "S_META_Plugin"}},
  // Internal testcase list, DO NOT CHANGE caseNo
  {caseNo = 100, {"PRE_SPILT2"}},
  {++caseNo, {"PRE_SAT_FUSION"}},
  {++caseNo, {"PRE_SAT_EXT"}},
  {++caseNo, {"PRE_SAT_EXT", "PRE_EIS_EXT", "S_FB_Plugin",
              "S_ASYNC_Plugin", "S_META_Plugin"}},
  {caseNo = 104, {"PRE_SATEIS_INONE", "S_FB_Plugin", "S_ASYNC_Plugin"}},
  {caseNo = 105, {"S_ASYNC_Plugin"}},
  // RD IT testcase list
  {++caseNo, {"S_AUTO_SWITCH_Plugin"}},
  {++caseNo, {"PRE_SAT_HWME"}},
  {caseNo = 108, {"PRE_SATEIS_INONE"}},
  // need fix
  {caseNo = 9999, {"PRE_SAT_SELECT"}},
};
const  int TPI_UT_NUM_FORCE = 0;
static int TPI_UT_NUM = 0;

/*****************************************************************************
 *  Unit test base class for plugin
 *****************************************************************************/
void TPI_UT_BASE::init() {}
template <class T>
inline bool
tryGetMetadata(IMetadata* pMetadata, MUINT32 tag, T& rVal) {
  if (pMetadata == nullptr) {
    return false;
  }
  IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, NSCam::Type2Type<T>());
    return true;
  } else {
    MY_LOGW("no metadata %s in %s", TO_STRING(tag), TO_STRING(pMetadata));
  }
  return false;
}
void TPI_UT_BASE::sessionConfig(const SessionParam& param) {
  MY_LOGD("mProp.mName %s", mProp.mName);
  if (param.pAppMetadata) {
    mSavedConfigAppMeta = *param.pAppMetadata;

    auto e = mSavedConfigAppMeta.entryFor(
                                      MTK_STREAMING_FEATURE_TPI_REQUEST_KEY);
    if (e.count() > 0) {
      int newNum = e.itemAt(0, NSCam::Type2Type<MINT32>());
      if (newNum != TPI_UT_NUM) {
        TPI_UT_NUM = newNum;
        MY_LOGD("TPI_UT_NUM = %d", TPI_UT_NUM);
      }
      mProp.mInitRun = isRun(mProp.mName, mOrder);
    } else {
      // Reset
      if (TPI_UT_NUM != 0) {
        TPI_UT_NUM = 0;
      }
    }
  }
}

int TPI_UT_BASE::getTestCaseNum() {
  int forceNum = property_get_int32("vendor.debug.tpi.ut", TPI_UT_NUM_FORCE);
  return forceNum > 0?forceNum:TPI_UT_NUM;
}

bool TPI_UT_BASE::isRun(const char *utName, int &order) {
  int caseId = getTestCaseNum();
  order = 0;
  if (utName == nullptr) {
    return false;
  }
  for (auto &it : caseTable)
    if (it.caseId == caseId) {
      for (auto &lst : it.lst) {
        order++;
        if (lst.compare(utName) == 0) {
          return true;
        }
      }
      break;
    }
  return false;
}

int TPI_UT_BASE::getPluginOrder() {
  return mOrder;
}

TPI_UT_BASE::TPI_UT_BASE(const char *utName) {
  mProp.mName = utName;
  mProp.mInitRun = isRun(utName, mOrder);
}

const Property& TPI_UT_BASE::property() {
  return mProp;
}

void TPI_UT_BASE::abort(std::vector<RequestPtr>& pRequests) {
  for (auto req : pRequests) {
    MY_LOGD("%s req %d", mProp.mName, req->mRequestNo);
  }
}

void TPI_UT_BASE::uninit() {
  MY_LOGD("%s", mProp.mName);
}

/*****************************************************************************
 *  Utility: fill rectangle
 *    fx,fy,fw,fh :   0.0~1.0
 *    mask :   0~255
 *****************************************************************************/
void TPI_UT_BASE::fillRect(IImageBuffer* buffer,
                           float fx, float fy, float fw, float fh, char mask) {
  // sample: modify output buffer
  if (buffer) {
    char* ptr = reinterpret_cast<char*>(buffer->getBufVA(0));
    if (ptr) {
      MSize size = buffer->getImgSize();
      int stride = buffer->getBufStridesInBytes(0);
      int y_from = fy * size.h;
      int y_to = (fy + fh) * size.h;
      int x = fx * size.w;
      int width = fw * size.w;

      y_to = std::max(0, std::min(y_to, size.h));
      y_from = std::max(0, std::min(y_from, y_to));
      x = std::max(0, std::min(x, size.w));
      width = std::max(0, std::min(width, size.w));

      for (int y = y_from; y < y_to; ++y) {
        memset(ptr + y * stride + x, mask, width);
      }
    }
  }
}

void TPI_UT_BASE::copyImg(const IImageBuffer* in, IImageBuffer* out) {
  if (!in || !out) {
    return;
  }

  unsigned inPlane = in->getPlaneCount();
  unsigned outPlane = out->getPlaneCount();

  for (unsigned i = 0; i < inPlane && i < outPlane; ++i) {
    char* inPtr = reinterpret_cast<char*>(in->getBufVA(i));
    char* outPtr = reinterpret_cast<char*>(out->getBufVA(i));
    unsigned inStride = in->getBufStridesInBytes(i);
    unsigned outStride = out->getBufStridesInBytes(i);
    unsigned inBytes = in->getBufSizeInBytes(i);
    unsigned outBytes = out->getBufSizeInBytes(i);

    if (!inPtr || !outPtr || !inStride || !outStride) {
      continue;
    }

    if (inStride == outStride) {
      memcpy(outPtr, inPtr, std::min(inBytes, outBytes));
    } else {
      unsigned stride = std::min(inStride, outStride);
      unsigned height = std::min(inBytes / inStride, outBytes / outStride);
      for (unsigned y = 0; y < height; ++y) {
        memcpy(outPtr + y * outStride, inPtr + y * inStride, stride);
      }
    }
  }
}

void TPI_UT_BASE::drawString(int x, int y,
                              std::string text, IImageBuffer* out) {
  auto drawid = DebugDrawID::createInstance();
  drawid->draw(text,
              x, y,
              reinterpret_cast<char*>(out->getBufVA(0)),
              out->getImgSize().w, out->getImgSize().h,
              out->getBufStridesInBytes(0),
              out->getBufSizeInBytes(0), 10);
  drawid->destroyInstance();
}

float TPI_UT_BASE::getAppZoomRatio(RequestPtr pRequest) {
  IMetadata* appControl = pRequest->mIMetadataApp->acquire();
  // get APP crop region from appControl.
  float ApRatio = 1;
  if (!tryGetMetadata<MFLOAT>(appControl,
      MTK_CONTROL_HAL_ZOOM_RATIO, ApRatio)) {
    MY_LOGE("can not get ApRatio from mAppMeta");
  }
  return ApRatio;
}

void TPI_UT_BASE::genWarpMap(const IImageBuffer* warp,
                             const JoinImageInfo& warpInfo) {
  if (!warp) {
    return;
  }
  MSize inSize = {static_cast<int>(warpInfo.mOSrcImageClip.s.w),
                  static_cast<int>(warpInfo.mOSrcImageClip.s.h)};
  MSize outSize = {static_cast<int>(warpInfo.mODstImageClip.s.w),
                   static_cast<int>(warpInfo.mODstImageClip.s.h)};
  auto *GridX = reinterpret_cast<MINT32*>(warp->getBufVA(0));
  auto *GridY = reinterpret_cast<MINT32*>(warp->getBufVA(1));
  MINT32 t, s;
  MINT32 iWidth = inSize.w;
  MINT32 iHeight = inSize.h;
  MINT32 oWidth = outSize.w;
  MINT32 oHeight = outSize.h;
  MINT32 wWidth = warp->getImgSize().w;
  MINT32 wHeight = warp->getImgSize().h;
  MINT32 wStride = warp->getBufStridesInPixel(0);

  if (wStride != warp->getBufStridesInPixel(1)) {
    MY_LOGE("x,y stride should the same");
  }
  MY_LOGD("inSize(%d,%d) outSize(%d,%d) warpSize(%d,%d) stride(%d)",
          inSize.w, inSize.h,
          outSize.w, outSize.h,
          wWidth, wHeight, wStride);

  for (t = 0; t < wHeight; t++) {
    for (s = 0; s < wWidth; s++) {
      float indx_x = static_cast<float>((oWidth - 1) * s / (wWidth - 1)) +
                     (iWidth - oWidth) / 2;
      float indx_y = static_cast<float>((oHeight - 1) * t / (wHeight - 1)) +
                     (iHeight - oHeight) / 2;
      GridX[t * wStride + s] = static_cast<int>(indx_x * 32);
      GridY[t * wStride + s] = static_cast<int>(indx_y * 32);
    }
  }
  MY_LOGD("warpmap (%dx %d): in(%dx%d) out(%dx%d) X0Y0(%d,%d) X1Y1(%d,%d)",
          wWidth, wHeight, inSize.w, inSize.h, outSize.w, outSize.h,
          GridX[0]/32, GridY[0]/32,
          GridX[wHeight*wStride-1]/32,
          GridY[wHeight*wStride-1]/32);
}

void TPI_UT_BASE::genLoseLessCrop(RequestPtr pRequest,
                                  const MSize scaledSize,
                                  const MSize warpedSize,
                                  MRectF& targetCrop,
                                  MRectF& scaleRoi) {
  float ApRatio = getAppZoomRatio(pRequest);
  // ALG part should reference P1Ratio that AP = P1 * P2
  // Sample code only use AppRatio for calc
  // loselessCrop should be bigger than scaledSize
  if (ApRatio <= 1) {
    targetCrop.s.w = scaledSize.w / ApRatio;
    targetCrop.s.h = scaledSize.h / ApRatio;
    targetCrop.p.x = (scaledSize.w - targetCrop.s.w) / 2;
    targetCrop.p.y = (scaledSize.h - targetCrop.s.h) / 2;
  } else {
    targetCrop.s.w = scaledSize.w;
    targetCrop.s.h = scaledSize.h;
  }
  scaleRoi.s.w = warpedSize.w / ApRatio;
  scaleRoi.s.h = warpedSize.h / ApRatio;
  scaleRoi.p.x = (warpedSize.w - scaleRoi.s.w) / 2;
  scaleRoi.p.y = (warpedSize.h - scaleRoi.s.h) / 2;
  MY_LOGD("LoseLessCrop :%fx%f @%f,%f"
          "scaleRoi :%fx%f @%f,%f",
          targetCrop.s.w, targetCrop.s.h,
          targetCrop.p.x, targetCrop.p.y,
          scaleRoi.s.w, scaleRoi.s.h,
          scaleRoi.p.x, scaleRoi.p.y);
}

void TPI_UT_BASE::genMarginOffSize(MSize warpInSize,
                                   int margin,
                                   MSize& warpOutSize) {
  auto marginOffRatio = ((100 + margin) / 100.0);
  warpOutSize.w = warpInSize.w / marginOffRatio;
  warpOutSize.h = warpInSize.h / marginOffRatio;
}

IImageBuffer* TPI_UT_BASE::checkInBuffer(const BufferHandle::Ptr handle,
                                         const JoinImageInfo& info,
                                         const JoinImageID imageID,
                                         std::map<int, JoinImageID>& sIDMap,
                                         MSize& inSize) {
  IImageBuffer *in = nullptr;
  if (handle) {
    in = handle->acquire();
    inSize = in->getImgSize();
    auto& roi = info.mISrcZoomROI;
    auto& roi2 = info.mISrcZoomROI2;
    auto sensorId = info.mISensorID;
    sIDMap.insert(std::pair<int, JoinImageID>(sensorId, imageID));
    MY_LOGD("Sensor(%d) size (%d,%d) roi(%f,%f)@(%f,%f) roi2(%f,%f)@(%f,%f)",
            sensorId, inSize.w, inSize.h, roi.s.w, roi.s.h, roi.p.x, roi.p.y,
            roi2.s.w, roi2.s.h, roi2.p.x, roi2.p.y);
  }
  return in;
}
