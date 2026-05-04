/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#include <limits.h>
#include <stdlib.h>
#include <time.h>
#include <memory>
#include <map>

#define LOG_TAG "MtkCam/ImageTransform"
#include "mtkcam-interfaces/utils/std/ULog.h"
//
CAM_ULOG_DECLARE_MODULE_ID(MOD_SIMAGER);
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
#define FUNCTION_LOG_START MY_LOGD("+");
#define FUNCTION_LOG_END MY_LOGD("-");
//
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/isphal/Buffer.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/isphal/IspTuningMeta.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/std/Format.h"
//
#include "tuning_mapping/cam_idx_struct_ext.h"
//
#include "./inc/ImageTransform.h"
#include "MyUtils.h"
//

#define CHECK_OBJECT(x)              \
  {                                  \
    if (x == NULL) {                 \
      MY_LOGE("Null %s Object", #x); \
      return MFALSE;                 \
    }                                \
  }
#define CHECK_DP_RET(ret, x)    \
  do {                          \
    if (ret && ((x) < 0)) {     \
      MY_LOGE("%s failed", #x); \
      ret = MFALSE;             \
    }                           \
  } while (0)

#ifdef MY_UNLIKELY
#undef MY_UNLIKELY
#endif
#define MY_UNLIKELY(x) __builtin_expect(!!(x), 0)

using NSCam::NSSImager::IImageTransform;
using NSCam::NSSImager::ImageTransform;
using NSCam::NSImgStream::PortInfo;
using NSCam::NSImgStream::CropInfo;
using NSCam::NSImgStream::ExtraParamStruct;
using NSCam::NSImgStream::ImgExtraParam;
using NSCam::NSImgStream::ImgInitParam;

using NSCam::TuningUtils::NddData;
using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::eSensorId;

using NSCam::IMetadata;
using NSCam::Type2Type;

/*******************************************************************************
 *
 ******************************************************************************/

////////////////////////////////////////////////////////////////////////////////
#define DP_PORT_SRC 4
#define DP_PORT_DST0 0
#define DP_PORT_DST1 1
#define DIP_CROP_WMDA 2
#define DIP_CROP_WROT 3
#define USER_NAME "ImageTranform"
#define ALIGN_MASK_64 0x3F

/**
 * Try to set metadata value
 *
 * @param[in]  pMetadata: IMetadata instance
 * @param[in]  tag: the metadata tag to set
 * @param[in]  val: the metadata value to be configured
 *
 *
 * @return
 *  -  true if successful; otherwise false.
 */
template <typename T>
inline MVOID trySetMetadata(IMetadata* pMetadata,
                            MUINT32 const tag,
                            T const& val) {
  if (pMetadata == NULL) {
    MY_LOGW("pMetadata == NULL");
    return;
  }
  //
  IMetadata::IEntry entry(tag);
  entry.push_back(val, Type2Type<T>());
  pMetadata->update(tag, entry);
}

template <typename T>
inline bool tryGetMetadata(IMetadata const* pMetadata, MUINT32 tag, T& rVal) {
  if (pMetadata == nullptr)
    return MFALSE;

  IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, Type2Type<T>());
    return true;
  } else {
#define var(v) #v
#define type(t) #t
    MY_LOGW("no metadata %s in %s", var(tag), type(pMetadata));
#undef type
#undef var
  }
  return false;
}

MUINT32 queryPlanePixel(MUINT32 fmt, MUINT32 i, MUINT32 width, MUINT32 height) {
  MUINT32 pixel;
  pixel = (NSCam::Utils::Format::queryPlaneWidthInPixels(fmt, i, width) *
           NSCam::Utils::Format::queryPlaneBitsPerPixel(fmt, i) / 8) *
          NSCam::Utils::Format::queryPlaneHeightInPixels(fmt, i, height);
  return pixel;
}

MUINT32 queryStrideInPixels(MUINT32 fmt, MUINT32 i, MUINT32 width) {
  MUINT32 pixel;
  pixel = NSCam::Utils::Format::queryPlaneWidthInPixels(fmt, i, width) *
          NSCam::Utils::Format::queryPlaneBitsPerPixel(fmt, i) / 8;
  return pixel;
}
/*******************************************************************************
 *
 ******************************************************************************/
std::atomic<int> ImageTransform::miTaskID;

ImageTransform::ImageTransform(const char* sUserName, MINT32 iSensorIdx)
    : mi4ErrorCode(0),
      mpImgStream(NULL),
      miSensorIndex(iSensorIdx),
      msUserName(sUserName) {
  mpIspHal = nullptr;
  mpImgStream = nullptr;
  // init semaphore
  sem_init(&mSemaphore, 0, 0);
  unsigned int seed = time(NULL);
  miUniqueKey = rand_r(&seed) % INT_MAX;
  mbAddIMG3ODump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.imgtrmdump", 0);
  std::replace(msUserName.begin(), msUserName.end(), '/', '_');
  mbEnableLog = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log.simager", 0);
  MY_LOGD("username:%s uniqueKey=%d mbEnableLog=%d", msUserName.c_str(),
          miUniqueKey, mbEnableLog);
}

/*******************************************************************************
 *
 ******************************************************************************/
ImageTransform::~ImageTransform() {
  if (mpIspHal != nullptr) {
    mpIspHal = nullptr;
  }

  if (mpImgStream != nullptr) {
    mpImgStream->uninit();
    mpImgStream = nullptr;
  }
  //
  sem_destroy(&mSemaphore);
  //
}

/*******************************************************************************
 *
 ******************************************************************************/
MBOOL
ImageTransform::execute(mcam::IImageBuffer const* pSrcBuf,
                        mcam::IImageBuffer const* pDstBuf_0,
                        mcam::IImageBuffer const* pDstBuf_1,
                        MRect const rROI,
                        MUINT32 const u4Transform_0,
                        MUINT32 const u4TimeOutInMs,
                        MBOOL const bLastOut,
                        MBOOL bHWSharing,
                        MUINT32 u4Fps,
                        MBOOL const bNeedDump __unused) {
  MY_LOGD_IF(mbEnableLog, "src %p, dst %p/%p, (%d, %d, %dx%d), trans %d +",
             pSrcBuf, pDstBuf_0, pDstBuf_1, rROI.p.x, rROI.p.y, rROI.s.w,
             rROI.s.h, u4Transform_0);
  MBOOL ret = MTRUE;

  if (!pSrcBuf || (!pDstBuf_0 && !pDstBuf_1)) {
    MY_LOGE("not config enough port, src(%p), dst0(%p), dst1(%p)", pSrcBuf,
            pDstBuf_0, pDstBuf_1);
    return MFALSE;
  }

  if (!lock(u4TimeOutInMs)) {
    MY_LOGE("[execute] lock fail ");
    return MFALSE;
  }

  // (1). Create Instance
  if (mpImgStream == NULL) {
    mpImgStream = IImgStream::createInstance(EIGHTCC(mUserId));
    CHECK_OBJECT(mpImgStream);

    auto& src_size = pSrcBuf->getImgSize();
    ImgInitParam s_ImgInitParam;
    if (u4Fps == 0) {
      s_ImgInitParam.mBatchNum = 1;
      s_ImgInitParam.mMaxFps = 0;
      s_ImgInitParam.mMaxInOutWidth = src_size.w;
      s_ImgInitParam.mMaxInOutHeight = src_size.h;
      s_ImgInitParam.mPriority = NSCam::NSImgStream::IMG_PRIORITY_DEFAULT;
      s_ImgInitParam.mMaxNumOfInflightRequests = 3;
      s_ImgInitParam.mIsCapture = MTRUE;
    } else {
      s_ImgInitParam.mBatchNum = 1;
      s_ImgInitParam.mMaxFps = u4Fps;
      s_ImgInitParam.mMaxInOutWidth = src_size.w;
      s_ImgInitParam.mMaxInOutHeight = src_size.h;
      s_ImgInitParam.mPriority = NSCam::NSImgStream::IMG_PRIORITY_PREVIEW;
      s_ImgInitParam.mMaxNumOfInflightRequests = 3;
      s_ImgInitParam.mIsCapture = MFALSE;
    }
    if (mpImgStream->init(s_ImgInitParam) == false) {
      MY_LOGE("ImgStream Init Fail");
      return MFALSE;
    }
  }

  NSCam::NSImgStream::FrameParams frameParam;
  frameParam.mCategory = eCategory::kCAPTURE;
  PortInfo imgi;
  imgi.mPortIdx = NSImgStream::IMG_PORT_PIMGI;
  imgi.mBuffer = const_cast<mcam::IImageBuffer*>(pSrcBuf)->getPtr();
  frameParam.mvIn.push_back(imgi);

  if (pDstBuf_0 != nullptr) {
    PortInfo wdmao;
    wdmao.mPortIdx = NSImgStream::IMG_PORT_WROTO;
    wdmao.mBuffer = const_cast<mcam::IImageBuffer*>(pDstBuf_0)->getPtr();
    wdmao.mTransform = u4Transform_0;
    // CropInfo
    CropInfo& cropInfo = wdmao.mSrcCrop;
    cropInfo.CropX = rROI.p.x;
    cropInfo.CropY = rROI.p.y;
    cropInfo.CropW = rROI.s.w;
    cropInfo.CropH = rROI.s.h;

    frameParam.mvOut.push_back(wdmao);
    MY_LOGD_IF(mbEnableLog, "add WDMA output");
  }
  if (pDstBuf_1 != nullptr) {
    PortInfo wroto;
    wroto.mPortIdx = NSImgStream::IMG_PORT_WDMAO;
    wroto.mBuffer = const_cast<mcam::IImageBuffer*>(pDstBuf_1)->getPtr();
    wroto.mTransform = u4Transform_0;
    // CropInfo
    CropInfo& cropInfo = wroto.mSrcCrop;
    cropInfo.CropX = rROI.p.x;
    cropInfo.CropY = rROI.p.y;
    cropInfo.CropW = rROI.s.w;
    cropInfo.CropH = rROI.s.h;

    frameParam.mvOut.push_back(wroto);
    MY_LOGD_IF(mbEnableLog, "add WROT output");
  }

  // 3.0 Fill ImgParams
  std::shared_ptr<ImgParams> enqueParam = std::make_shared<ImgParams>();
  enqueParam->mHWSharing = bHWSharing;
  enqueParam->mFps = u4Fps;
  enqueParam->mpfnCB = &onP2Callback;
  // Enque cookie
  EnqueCookie* pCookie = new EnqueCookie(this, nullptr, miTaskID++);
  enqueParam->mpCookie = reinterpret_cast<MVOID*>(pCookie);
  enqueParam->mvFrameParams.push_back(frameParam);
  MY_LOGD_IF(mbEnableLog, "execute: taskID=%d enque start!",
             pCookie->miTaskID);
  if (!mpImgStream->enque(enqueParam)) {
    MY_LOGE("execute: taskID=%d enque failed!", pCookie->miTaskID);
    return MFALSE;
  }
  MY_LOGD_IF(mbEnableLog, "execute wait");
  sem_wait(&mSemaphore);
  MY_LOGD_IF(mbEnableLog, "execute wait done!");
  delete pCookie;
  //
  MY_LOGD_IF(mbEnableLog, "-");
  return ret;
}

/*******************************************************************************
 *
 ******************************************************************************/
MBOOL
ImageTransform::setPQParameter(const IImageTransform::PQParam& p) {
  mvPQParam[p.portIdx] = p;
  return MTRUE;
}

/*******************************************************************************
 *
 ******************************************************************************/
MBOOL
ImageTransform::setSensorIndex(MINT32 iSensorIdx) {
  miSensorIndex = iSensorIdx;
  return MTRUE;
}

/*******************************************************************************
 *
 ******************************************************************************/
const std::map<int,
  IImageTransform::PQParam>& ImageTransform::getPQParameter()
  const {
  return mvPQParam;
}

/*******************************************************************************
 *
 ******************************************************************************/
MBOOL
ImageTransform::execute(mcam::IImageBuffer const* pSrcBuf,
                        mcam::IImageBuffer const* pDstBuf_0,
                        mcam::IImageBuffer const* pDstBuf_1,
                        MRect const rROI_0,
                        MRect const rROI_1,
                        MUINT32 const u4Transform_0,
                        MUINT32 const u4Transform_1,
                        MUINT32 const u4TimeOutInMs,
                        MBOOL bHWSharing,
                        MUINT32 u4Fps,
                        MBOOL const bNeedDump __unused) {
  MY_LOGD_IF(mbEnableLog,
             "src %p, dst1 %p (%d, %d, %dx%d) trans %d, dst2 %p (%d, %d, "
             "%dx%d) trans %d +",
             pSrcBuf, pDstBuf_0, rROI_0.p.x, rROI_0.p.y, rROI_0.s.w, rROI_0.s.h,
             u4Transform_0, pDstBuf_1, rROI_1.p.x, rROI_1.p.y, rROI_1.s.w,
             rROI_1.s.h, u4Transform_1);
  MBOOL ret = MTRUE;

  if (!pSrcBuf || (!pDstBuf_0 && !pDstBuf_1)) {
    MY_LOGE("not config enough port, src(%p), dst0(%p), dst1(%p)", pSrcBuf,
            pDstBuf_0, pDstBuf_1);
    return MFALSE;
  }

  if (!lock(u4TimeOutInMs)) {
    MY_LOGE("[execute] lock fail ");
    return MFALSE;
  }

  // Enque cookie
  EnqueCookie* pCookie = new EnqueCookie(this, nullptr, miTaskID++);

  // (1). Create Instance
  if (mpImgStream == NULL) {
    mpImgStream = IImgStream::createInstance(EIGHTCC(mUserId));
    CHECK_OBJECT(mpImgStream);

    auto& src_size = pSrcBuf->getImgSize();
    ImgInitParam initParam;
    if (u4Fps == 0) {
      initParam.mBatchNum = 1;
      initParam.mMaxFps = 0;
      initParam.mMaxInOutWidth = src_size.w;
      initParam.mMaxInOutHeight = src_size.h;
      initParam.mPriority = NSCam::NSImgStream::IMG_PRIORITY_DEFAULT;
      initParam.mMaxNumOfInflightRequests = 3;
      initParam.mIsCapture = MTRUE;
    } else {
      initParam.mBatchNum = 1;
      initParam.mMaxFps = u4Fps;
      initParam.mMaxInOutWidth = src_size.w;
      initParam.mMaxInOutHeight = src_size.h;
      initParam.mPriority = NSCam::NSImgStream::IMG_PRIORITY_PREVIEW;
      initParam.mMaxNumOfInflightRequests = 3;
      initParam.mIsCapture = MFALSE;
    }
    if (mpImgStream->init(initParam) == false) {
      MY_LOGE("ImgStream Init Fail");
      if (pCookie)
        delete pCookie;
      return MFALSE;
    }
  }

  NSCam::NSImgStream::FrameParams frameParam;
  frameParam.mCategory = eCategory::kCAPTURE;
  PortInfo imgi;
  imgi.mPortIdx = NSImgStream::IMG_PORT_PIMGI;
  imgi.mBuffer = const_cast<mcam::IImageBuffer*>(pSrcBuf)->getPtr();
  frameParam.mvIn.push_back(imgi);

  if (pDstBuf_0 != nullptr) {
    PortInfo wdmao;
    wdmao.mPortIdx = NSImgStream::IMG_PORT_WROTO;
    wdmao.mBuffer = const_cast<mcam::IImageBuffer*>(pDstBuf_0)->getPtr();
    wdmao.mTransform = u4Transform_0;
    // CropInfo
    CropInfo& cropInfo = wdmao.mSrcCrop;
    cropInfo.CropX = rROI_0.p.x;
    cropInfo.CropY = rROI_0.p.y;
    cropInfo.CropW = rROI_0.s.w;
    cropInfo.CropH = rROI_0.s.h;

    frameParam.mvOut.push_back(wdmao);
    MY_LOGD_IF(mbEnableLog, "add WDMA output");
  }
  if (pDstBuf_1 != nullptr) {
    PortInfo wroto;
    wroto.mPortIdx = NSImgStream::IMG_PORT_WDMAO;
    wroto.mBuffer = const_cast<mcam::IImageBuffer*>(pDstBuf_1)->getPtr();
    wroto.mTransform = u4Transform_1;
    // CropInfo
    CropInfo& cropInfo = wroto.mSrcCrop;
    cropInfo.CropX = rROI_1.p.x;
    cropInfo.CropY = rROI_1.p.y;
    cropInfo.CropW = rROI_1.s.w;
    cropInfo.CropH = rROI_1.s.h;

    frameParam.mvOut.push_back(wroto);
    MY_LOGD_IF(mbEnableLog, "add WROT output");
  }
  if (mDumpInfo.FrameNo != -1)
    setInfo(frameParam);

  // 3.0 Fill ImgParams
  std::shared_ptr<ImgParams> enqueParam = std::make_shared<ImgParams>();
  enqueParam->mHWSharing = bHWSharing;
  enqueParam->mFps = u4Fps;
  enqueParam->mpfnCB = &onP2Callback;
  // Enque cookie
  enqueParam->mpCookie = reinterpret_cast<MVOID*>(pCookie);
  enqueParam->mvFrameParams.push_back(frameParam);
  MY_LOGD_IF(mbEnableLog, "execute: taskID=%d enque start!",
             pCookie->miTaskID);
  if (!mpImgStream->enque(enqueParam)) {
    MY_LOGE("execute: taskID=%d enque failed!", pCookie->miTaskID);
    return MFALSE;
  }
  MY_LOGD_IF(mbEnableLog, "execute wait");
  sem_wait(&mSemaphore);
  MY_LOGD_IF(mbEnableLog, "execute wait done!");
  delete pCookie;
  //
  MY_LOGD_IF(mbEnableLog, "-");
  return ret;
}

/*******************************************************************************
 *
 ******************************************************************************/
MBOOL
ImageTransform::lock(MUINT32 const u4TimeOutInMs __attribute__((unused))) {
  return MTRUE;
}

/*******************************************************************************
 *
 ******************************************************************************/
MBOOL
ImageTransform::unlock() {
  return MTRUE;
}

/*******************************************************************************
 *
 ******************************************************************************/
MVOID
ImageTransform::setDumpInfo(const IImageTransform::DumpInfos& info) {
  mDumpInfo = info;
}

MVOID
ImageTransform::setInfo(NSCam::NSImgStream::FrameParams& frameParam) {
  NddData data;

  if (mDumpInfo.HalMeta != nullptr) {
    INdd* ins = INdd::getInstance();
    eCategory category;
    ins->query_ndd_info(*(mDumpInfo.HalMeta), category, data);
  } else {
    data.timestamp = mDumpInfo.Timestamp;
    data.requestNo = mDumpInfo.RequestNo;
    data.frameNo = mDumpInfo.FrameNo;
  }
  data.stage = mDumpInfo.Stage;
  data.sensorId = static_cast<eSensorId>(mDumpInfo.SensorId);

  frameParam.mNddData = data;
  frameParam.mCategory = eCategory::kCAPTURE;
  frameParam.mTimestamp = mDumpInfo.Timestamp;
  frameParam.mStage = mDumpInfo.Stage;

  MY_LOGI("set dump info for ImageTransform");

  return;
}

/*******************************************************************************
 *
 ******************************************************************************/
MBOOL
ImageTransform::executeByPassISP(mcam::IImageBuffer const* pSrcBuf,
                                 mcam::IImageBuffer const* pDstBuf_0,
                                 mcam::IImageBuffer const* pDstBuf_1,
                                 MRect const rROI_0,
                                 MUINT32 const u4Transform_0,
                                 MUINT32 const u4TimeOutInMs,
                                 EStage_T const stage,
                                 MBOOL bHWSharing,
                                 MUINT32 u4Fps,
                                 MBOOL const bNeedDump) {
  return this->executeByPassISP(pSrcBuf, pDstBuf_0, pDstBuf_1, rROI_0, rROI_0,
                                u4Transform_0, u4Transform_0, u4TimeOutInMs,
                                stage, bHWSharing, u4Fps, bNeedDump);
}

/*******************************************************************************
 *
 ******************************************************************************/
MBOOL
ImageTransform::executeByPassISP(mcam::IImageBuffer const* pSrcBuf,
                                 mcam::IImageBuffer const* pDstBuf_0,
                                 mcam::IImageBuffer const* pDstBuf_1,
                                 MRect const rROI_0,
                                 MRect const rROI_1,
                                 MUINT32 const u4Transform_0,
                                 MUINT32 const u4Transform_1,
                                 MUINT32 const u4TimeOutInMs,
                                 EStage_T const stage,
                                 MBOOL bHWSharing,
                                 MUINT32 u4Fps,
                                 MBOOL const bNeedDump) {
  if (miSensorIndex == -1) {
    MY_LOGE("Please configure the correct sensor index before run the API");
    return MFALSE;
  }
  if (mpIspHal == nullptr) {
    mpIspHal = IHalISPAdapter::createInstance(miSensorIndex, CAPTURE_USER_ID);
    if (!mpIspHal) {
      MY_LOGE("cannot make Isp Hal");
      return MFALSE;
    }
  }
  if (mpImgStream == nullptr) {
    mpImgStream = IImgStream::createInstance(EIGHTCC(mUserId));
    ImgInitParam initParam;
    initParam.mMaxNumOfInflightRequests = 3;
    initParam.mIsCapture = (u4Fps == 0);
    mpImgStream->init(initParam);
  }

  std::shared_ptr<mcam::IImageBuffer> pImgBuf_IMG3O = nullptr;
  if (mbAddIMG3ODump) {
    auto format = eImgFmt_MTK_YUYV_Y210;
    int plane = Utils::Format::queryPlaneCount(format);
    mcam::IImageBufferAllocator::ImgParam imgParam(
        format, pSrcBuf->getImgSize(),
        mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
            mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    for (unsigned idx = 0; idx < plane; ++idx) {
      imgParam.strideInByte[idx] =
          queryStrideInPixels(format, idx, pSrcBuf->getImgSize().w);
    }
    pImgBuf_IMG3O = mcam::IImageBufferAllocator::alloc("ImageTranform",
                                                 "ImgTransIMG3O", imgParam);
    pImgBuf_IMG3O->lockBuf("ImgTransIMG3O",
                           mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                               mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                               mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
  }
  // 1. ISP Tuning
  mtk_halisp_metaset inMetaSet;
  IMetadata metaApp;
  IMetadata metaHal;
  inMetaSet.appMeta = &metaApp;
  inMetaSet.halMeta = &metaHal;

  mtk::isphal::IspTuningStatisticsP2 tuningStat;
  mtk::isphal::Buffer camsys_statistics(NULL, 0, 0, 0);
  mtk::isphal::Buffer imgsys_statistics(NULL, 0, 0, 0);
  tuningStat.camsys_statistics = camsys_statistics;
  tuningStat.imgsys_statistics = imgsys_statistics;

  mtk_isp_buf_info buf_info;
  mpIspHal->queryISPBufferInfo(&buf_info);

  mcam::IImageBufferAllocator::ImgParam imgParam(
      eImgFmt_BLOB, MSize(buf_info.imgsys_capture_meta_size, 1),
      mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
          mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);

  std::shared_ptr<mcam::IImageBuffer> pTuningData =
   mcam::IImageBufferAllocator::alloc("ImageTranform", "p2TuningBuf", imgParam);
  pTuningData->lockBuf("p2TuningBuf", mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                                      mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                                      mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
  mtk::isphal::IspTuningBufferP2 tuningBufP2;
  mtk::isphal::Buffer regBufP2(pTuningData->getBufVA(0), pTuningData->getFD(0),
                               0, buf_info.imgsys_capture_meta_size);
  tuningBufP2.p2_meta_buffer = regBufP2;
  tuningBufP2.p2In_p1Src_CropRzinfo.isFullSize = true;

  MY_LOGD_IF(mbEnableLog, "stage: %d, getP2MetaTuning +", stage);
  mtk::isphal::IspTuningControl tuningControl = {
      stage: stage,
      action: NSIspTuning::EAction_Capture,
      update_mode: mtk::isphal::kIspUpdateModeIdentity
  };
  trySetMetadata<MUINT8>(inMetaSet.halMeta, MTK_ISP_P2_TUNING_UPDATE_MODE,
                         8);  // 8: EIdenditySetting
  mpIspHal->getImgSysMetaTuning(inMetaSet, inMetaSet, tuningControl,
                                tuningStat, tuningBufP2, NULL);
  MY_LOGD_IF(mbEnableLog, "stage: %d, getP2MetaTuning -", stage);
  // Enque cookie
  EnqueCookie* pCookie = new EnqueCookie(this, pTuningData.get(), miTaskID++);
  // 2. Fill FrameParams
  NSCam::NSImgStream::FrameParams frameParam;
  frameParam.mCategory = eCategory::kCAPTURE;
  frameParam.mScenPath = NSImgStream::IMG_SCENARIO_NORMAL;
  TuningUtils::FILE_DUMP_NAMING_HINT dumpHint;

  if (mDumpInfo.FrameNo != -1) {
    frameParam.mTimestamp = mDumpInfo.Timestamp;
  }

  dumpHint.UniqueKey = miUniqueKey;

  // 2.1 PortInfo
  PortInfo metai;
  metai.mPortIdx = NSImgStream::IMG_PORT_METAI;
  metai.mBuffer = pTuningData;
  frameParam.mvIn.push_back(metai);

  PortInfo imgi;
  imgi.mPortIdx = NSImgStream::IMG_PORT_IMGI;
  imgi.mBuffer = const_cast<mcam::IImageBuffer*>(pSrcBuf)->getPtr();
  frameParam.mvIn.push_back(imgi);
  // 2.2 Output
  // config extra param
  auto addExtraParam = [&](NSImgStream::IMG_EXTRA_PARAM_ID id,
                           const ExtraParamStruct& param) -> void {
    ImgExtraParam extra;
    extra.mID = id;
    extra.mData = param;
    frameParam.mvExtraParam.push_back(extra);
  };

  if (pDstBuf_0 != nullptr) {
    PortInfo wdmao;
    wdmao.mPortIdx = NSImgStream::IMG_PORT_WROTO;
    wdmao.mBuffer = const_cast<mcam::IImageBuffer*>(pDstBuf_0)->getPtr();
    wdmao.mTransform = u4Transform_0;
    // CropInfo
    CropInfo& cropInfo = wdmao.mSrcCrop;
    cropInfo.CropX = rROI_0.p.x;
    cropInfo.CropY = rROI_0.p.y;
    cropInfo.CropW = rROI_0.s.w;
    cropInfo.CropH = rROI_0.s.h;

    frameParam.mvOut.push_back(wdmao);
    MY_LOGD_IF(mbEnableLog, "add WDMA output");
  }
  if (pDstBuf_1 != nullptr) {
    PortInfo wroto;
    wroto.mPortIdx = NSImgStream::IMG_PORT_WDMAO;
    wroto.mBuffer = const_cast<mcam::IImageBuffer*>(pDstBuf_1)->getPtr();
    wroto.mTransform = u4Transform_1;
    // CropInfo
    CropInfo& cropInfo = wroto.mSrcCrop;
    cropInfo.CropX = rROI_1.p.x;
    cropInfo.CropY = rROI_1.p.y;
    cropInfo.CropW = rROI_1.s.w;
    cropInfo.CropH = rROI_1.s.h;

    frameParam.mvOut.push_back(wroto);
    MY_LOGD_IF(mbEnableLog, "add WROT output");
  }
  // img3o
  if (mbAddIMG3ODump) {
    PortInfo img3o;
    img3o.mPortIdx = NSImgStream::IMG_PORT_IMG3O;
    img3o.mBuffer = pImgBuf_IMG3O;
    frameParam.mvOut.push_back(img3o);
  }

  // 3.0 Fill ImgParams
  std::shared_ptr<ImgParams> enqueParam = std::make_shared<ImgParams>();
  enqueParam->mHWSharing = bHWSharing;
  enqueParam->mFps = u4Fps;
  enqueParam->mpfnCB = &onP2Callback;
  enqueParam->mpCookie = reinterpret_cast<MVOID*>(pCookie);
  enqueParam->mvFrameParams.push_back(frameParam);
  MY_LOGD_IF(mbEnableLog, "executeByPassISP: taskID=%d enque start!",
             pCookie->miTaskID);
  if (!mpImgStream->enque(enqueParam)) {
    MY_LOGE("executeByPassISP: taskID=%d enque failed!", pCookie->miTaskID);
    return MFALSE;
  }
  MY_LOGD_IF(mbEnableLog, "executeByPassISP wait");
  sem_wait(&mSemaphore);
  MY_LOGD_IF(mbEnableLog, "executeByPassISP wait done!");
  // dump img3o
  if (mbAddIMG3ODump && bNeedDump) {
    #if 0
      TuningUtils::FILE_DUMP_NAMING_HINT hint;
      hint.UniqueKey          = miUniqueKey;
      hint.RequestNo          = mDumpInfo.RequestNo;
      hint.FrameNo            = mDumpInfo.FrameNo;
      extract_by_SensorOpenId(&hint, miSensorIndex);
      extract(&hint, pImgBuf_IMG3O.get());

      const int DUMP_FILE_NAME_SIZE = 1024;
      char writepath[DUMP_FILE_NAME_SIZE] = {0};
      char filename[DUMP_FILE_NAME_SIZE] = {0};
      snprintf(filename, DUMP_FILE_NAME_SIZE, "%s_IMG3O", msUserName.c_str());
      extract(&hint, pImgBuf_IMG3O.get());
      genFileName_YUV(writepath, DUMP_FILE_NAME_SIZE, &hint,
                      TuningUtils::YUV_PORT_IMG3O, filename);
      pImgBuf_IMG3O->saveToFile(writepath);
      pImgBuf_IMG3O->unlockBuf("ImgTransIMG3O");
    #else
      NddData data;

      data.timestamp = miUniqueKey;
      data.requestNo = mDumpInfo.RequestNo;
      data.frameNo = mDumpInfo.FrameNo;
      data.stage = stage;

      NDD_DUMP(eCategory::kCAPTURE, eModule::kIMG3O, data, pImgBuf_IMG3O.get());
    #endif
  }
  //
  MBOOL bSuccess = pCookie->isSuccess();

  pTuningData->unlockBuf("p2TuningBuf");

  delete pCookie;

  return bSuccess;
}

MVOID
ImageTransform::onP2Callback(const std::shared_ptr<const ImgParams> rParams) {
  EnqueCookie* pEnqueData = reinterpret_cast<EnqueCookie*>(rParams->mpCookie);
  MY_LOGD_IF(pEnqueData->mpUser->mbEnableLog, "onP2Callback: taskID=%d done!",
             pEnqueData->miTaskID);
  pEnqueData->updateResult(true);
  sem_post(&pEnqueData->mpUser->mSemaphore);
}

/*******************************************************************************
 *
 ******************************************************************************/
MBOOL
ImageTransform::executeWPEDLMDP(mcam::IImageBuffer const* pSrcBuf,
                                mcam::IImageBuffer const* pDstBuf_0,
                                mcam::IImageBuffer const* pDstBuf_1,
                                MRect const rROI_0,
                                MUINT32 const u4Transform_0,
                                MUINT32 const u4TimeOutInMs,
                                MBOOL const bNeedDump,
                                MBOOL const bUseHalfWPEConfigSize) {
  return this->executeWPEDLMDP(pSrcBuf, nullptr, nullptr,
                               pDstBuf_0, pDstBuf_1, rROI_0, rROI_0,
                               u4Transform_0, u4Transform_0, u4TimeOutInMs,
                               bNeedDump, bUseHalfWPEConfigSize);
}

MBOOL
ImageTransform::executeWPEDLMDP(mcam::IImageBuffer const *pSrcBuf,
                                mcam::IImageBuffer const * pDstBuf_0,
                                mcam::IImageBuffer const * pDstBuf_1,
                                MRect const rROI_0,
                                MRect const rROI_1,
                                MUINT32 const u4Transform_0,
                                MUINT32 const u4Transform_1,
                                MUINT32 const u4TimeOutInMs,
                                MBOOL const bNeedDump __unused,
                                MBOOL const bUseHalfWPEConfigSize) {
  return this->executeWPEDLMDP(pSrcBuf, nullptr, nullptr,
                               pDstBuf_0, pDstBuf_1, rROI_0, rROI_1,
                               u4Transform_0, u4Transform_1,
                               bNeedDump, bUseHalfWPEConfigSize);
}

// WPE direct link MDP
MBOOL
ImageTransform::executeWPEDLMDP(mcam::IImageBuffer const* pSrcBuf,
                                mcam::IImageBuffer const* pSrcWarpMapX,
                                mcam::IImageBuffer const* pSrcWarpMapY,
                                mcam::IImageBuffer const* pDstBuf_0,
                                mcam::IImageBuffer const* pDstBuf_1,
                                MRect const rROI_0,
                                MRect const rROI_1,
                                MUINT32 const u4Transform_0,
                                MUINT32 const u4Transform_1,
                                MUINT32 const u4TimeOutInMs,
                                MBOOL const bNeedDump __unused,
                                MBOOL const bUseHalfWPEConfigSize) {
  MY_LOGD_IF(mbEnableLog, "executeWPEDLMDP srcBuf(%dx%d)",
             pSrcBuf->getImgSize().w, pSrcBuf->getImgSize().h);
  if (miSensorIndex == -1) {
    MY_LOGE("Please configure the correct sensor index before run the API");
    return MFALSE;
  }
  // alignment check
  if ((pSrcBuf->getImgSize().w & ALIGN_MASK_64) != 0) {
    MY_LOGE("Source image(%dx%d) width is not 64-pixel align.",
            pSrcBuf->getImgSize().w, pSrcBuf->getImgSize().h);
    return MFALSE;
  }
  if (mpImgStream == nullptr) {
    mpImgStream = IImgStream::createInstance(EIGHTCC(mUserId));
    ImgInitParam initParam;
    initParam.mMaxNumOfInflightRequests = 3;
    initParam.mIsCapture = true;
    mpImgStream->init(initParam);
  }
  // Enque cookie
  EnqueCookie* pCookie = new EnqueCookie(this, nullptr, miTaskID++);

  // 2. Fill FrameParams
  NSCam::NSImgStream::FrameParams frameParam;
  frameParam.mCategory = eCategory::kSTREAMING;
  frameParam.mScenPath = NSImgStream::IMG_SCENARIO_NORMAL;
  TuningUtils::FILE_DUMP_NAMING_HINT dumpHint;
  if (mDumpInfo.FrameNo != -1) {
    dumpHint.FrameNo = mDumpInfo.FrameNo;
    dumpHint.RequestNo = mDumpInfo.RequestNo;
    frameParam.mTimestamp = mDumpInfo.Timestamp;
  } else if (mvPQParam.size() > 0) {
    dumpHint.FrameNo = mvPQParam.begin()->second.frameNo;
    dumpHint.RequestNo = mvPQParam.begin()->second.requestNo;
    frameParam.mTimestamp = mvPQParam.begin()->second.timestamp;
  }
  dumpHint.UniqueKey = miUniqueKey;
  // 2.1 PortInfo
  PortInfo wpei;
  wpei.mPortIdx = NSImgStream::IMG_PORT_WPE_WPEI;
  wpei.mBuffer = const_cast<mcam::IImageBuffer*>(pSrcBuf)->getPtr();
  frameParam.mvIn.push_back(wpei);
  // 2.2 Output + PQ Param
  if (bUseHalfWPEConfigSize) {
    // crop size should be half of input buffer
    MRect& rROI_0_ref = const_cast<MRect&>(rROI_0);
    rROI_0_ref.p = MPoint(rROI_0.p.x / 2, rROI_0.p.y / 2);
    rROI_0_ref.s = MSize(rROI_0.s / 2);
    MRect& rROI_1_ref = const_cast<MRect&>(rROI_1);
    rROI_1_ref.p = MPoint(rROI_1.p.x / 2, rROI_1.p.y / 2);
    rROI_1_ref.s = MSize(rROI_1.s / 2);
  }

  // config extra param
  auto addExtraParam = [&](NSImgStream::IMG_EXTRA_PARAM_ID id,
                           const ExtraParamStruct& param) -> void {
    ImgExtraParam extra;
    extra.mID = id;
    extra.mData = param;
    frameParam.mvExtraParam.push_back(extra);
  };

  if (pDstBuf_0 != nullptr) {
    PortInfo wdmao;
    wdmao.mPortIdx = NSImgStream::IMG_PORT_WROTO;
    wdmao.mBuffer = const_cast<mcam::IImageBuffer*>(pDstBuf_0)->getPtr();
    wdmao.mTransform = u4Transform_0;
    // CropInfo
    CropInfo& cropInfo = wdmao.mSrcCrop;
    cropInfo.CropX = rROI_0.p.x;
    cropInfo.CropY = rROI_0.p.y;
    cropInfo.CropW = rROI_0.s.w;
    cropInfo.CropH = rROI_0.s.h;

    frameParam.mvOut.push_back(wdmao);
    MY_LOGD_IF(mbEnableLog, "add WDMA output");
  }
  if (pDstBuf_1 != nullptr) {
    PortInfo wroto;
    wroto.mPortIdx = NSImgStream::IMG_PORT_WDMAO;
    wroto.mBuffer = const_cast<mcam::IImageBuffer*>(pDstBuf_1)->getPtr();
    wroto.mTransform = u4Transform_1;
    // CropInfo
    CropInfo& cropInfo = wroto.mSrcCrop;
    cropInfo.CropX = rROI_1.p.x;
    cropInfo.CropY = rROI_1.p.y;
    cropInfo.CropW = rROI_1.s.w;
    cropInfo.CropH = rROI_1.s.h;

    frameParam.mvOut.push_back(wroto);
    MY_LOGD_IF(mbEnableLog, "add WROT output");
  }

  // allocate warp map
  // [V4L2]
  // mcam::IImageBuffer* pWarpMapY = nullptr;
  bool bUseDefaultWarpMap = (pSrcWarpMapX == nullptr);
  mcam::IImageBuffer* pTargetWarpMap = nullptr;
  if (bUseDefaultWarpMap) {
    auto format = eImgFmt_WARP_2PLANE;
    int plane = Utils::Format::queryPlaneCount(format);
    MSize WarpMapSize(2, 2);
    // warp map size : 2x2
    mcam::IImageBufferAllocator::ImgParam imgParam(
        format, WarpMapSize,
        mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
            mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    for (unsigned idx = 0; idx < plane; ++idx) {
      imgParam.strideInByte[idx] =
          queryStrideInPixels(format, idx, WarpMapSize.w);
    }
    std::shared_ptr<mcam::IImageBuffer> pWarpMap =
      mcam::IImageBufferAllocator::alloc("ImageTranform", "pWarpMap", imgParam);
    pWarpMap->lockBuf("pWarpMap", mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                                      mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                                      mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    // write identity map: (0,0) (w-1, 0) (0, h-1),  (w-1, h-1)
    int* pBufferVA_0 = reinterpret_cast<int*>(pWarpMap->getBufVA(0));
    pBufferVA_0[0] = 0;
    pBufferVA_0[1] = (pSrcBuf->getImgSize().w - 1) << 5;
    pBufferVA_0[2] = 0;
    pBufferVA_0[3] = (pSrcBuf->getImgSize().w - 1) << 5;
    int* pBufferVA_1 = reinterpret_cast<int*>(pWarpMap->getBufVA(1));
    pBufferVA_1[0] = 0;
    pBufferVA_1[1] = 0;
    pBufferVA_1[2] = (pSrcBuf->getImgSize().h - 1) << 5;
    pBufferVA_1[3] = (pSrcBuf->getImgSize().h - 1) << 5;
    pTargetWarpMap = pWarpMap.get();
  } else {
    pTargetWarpMap = const_cast<mcam::IImageBuffer*>(pSrcWarpMapX);
  }

  // prepare WPEParam
  WPEInfo wpeParam;
  if (!this->prepareWPEParam(wpeParam, pSrcBuf, bUseHalfWPEConfigSize)) {
    MY_LOGE("Failed to prepare WPEParam.");
    if (pCookie)
      delete pCookie;
    return MFALSE;
  }

  PortInfo veci;
  veci.mPortIdx = NSImgStream::IMG_PORT_WPE_VECI;
  veci.mBuffer = pTargetWarpMap->getPtr();
  veci.mSrcCrop.CropW = pTargetWarpMap->getImgSize().w;
  veci.mSrcCrop.CropH = pTargetWarpMap->getImgSize().h;
  frameParam.mvIn.push_back(veci);

  // insert WPE ImgExtraParam
  ImgExtraParam exParams;
  exParams.mID = NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO;
  exParams.mData.mWPEInfo = wpeParam;
  frameParam.mvExtraParam.push_back(exParams);
  // prepare ImgParams enque
  std::shared_ptr<ImgParams> enqueParam = std::make_shared<ImgParams>();
  enqueParam->mvFrameParams.push_back(frameParam);
  // callback
  enqueParam->mpfnCB = &onWPECallback;
  enqueParam->mpCookie = reinterpret_cast<MVOID*>(pCookie);
  MY_LOGD_IF(mbEnableLog, "executeWPEDLMDP enque");
  if (!mpImgStream->enque(enqueParam)) {
    MY_LOGE("executeWPEDLMDP: taskID=%d enque failed!", pCookie->miTaskID);
    return MFALSE;
  }
  MY_LOGD_IF(mbEnableLog, "executeWPEDLMDP wait");
  sem_wait(&mSemaphore);
  MY_LOGD_IF(mbEnableLog, "executeWPEDLMDP wait done!");
  // free warp map
  pTargetWarpMap->unlockBuf("pWarpMap");
  MBOOL bSuccess = pCookie->isSuccess();
  // free memory
  free(pCookie->mpTuningData);
  delete pCookie;
  return bSuccess;
}

MBOOL
ImageTransform::prepareWPEParam(WPEInfo& rWPEParam,
                                mcam::IImageBuffer const* pInputImg,
                                MBOOL const bUseHalfWPEConfigSize) {
  rWPEParam.wpe_mode = NSImgStream::EWPE_MODE_MDP;
  // WPE DLMDP doesn't support 3 plane
  rWPEParam.tbl_sel_v = NSImgStream::PSP_TABLE_DEFAULT;
  rWPEParam.tbl_sel_h = NSImgStream::PSP_TABLE_DEFAULT;

  rWPEParam.vgen_out.x_start_point = 0;
  rWPEParam.vgen_out.y_start_point = 0;
  if (bUseHalfWPEConfigSize) {
    rWPEParam.vgen_out.x_end_point = (pInputImg->getImgSize().w / 2) - 1;
    rWPEParam.vgen_out.y_end_point = (pInputImg->getImgSize().h / 2) - 1;
  } else {
    rWPEParam.vgen_out.x_end_point = pInputImg->getImgSize().w - 1;
    rWPEParam.vgen_out.y_end_point = pInputImg->getImgSize().h - 1;
  }

  return MTRUE;
}

MVOID
ImageTransform::onWPECallback(const std::shared_ptr<const ImgParams> rParams) {
  EnqueCookie* pEnqueData = reinterpret_cast<EnqueCookie*>(rParams->mpCookie);
  MY_LOGD_IF(pEnqueData->mpUser->mbEnableLog,
             "onWPECallback: taskID=%d done!", pEnqueData->miTaskID);
  pEnqueData->updateResult(true);
  sem_post(&pEnqueData->mpUser->mSemaphore);
}
