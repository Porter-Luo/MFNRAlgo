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
 * MediaTek Inc. (C) 2017. All rights reserved.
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
#include <memory>
#include "p2g/sys/MEProdImp.h"

#undef LOG_TAG
#define LOG_TAG "MEProd"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_ME_PROVIDER);

#undef MY_LOGV
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#undef MY_LOGD
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#undef MY_LOGI
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#undef MY_LOGW
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#undef MY_LOGE
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#undef MY_LOGD_IF
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#undef MY_LOGI_IF
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#undef MY_LOGE_IF
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)


#if 1  // mk_todo: restore to 0 if verified ok
#define FUNC_START MY_LOGD("+")
#define FUNC_END MY_LOGD("-")
#else
#define FUNC_START
#define FUNC_END
#endif


using NSCam::NSCamFeature::NSFeaturePipe::P2G::MEProd;
using NSCam::NSCamFeature::NSFeaturePipe::P2G::MEProdImp;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {


static IImageBuffer* getImgBuf(const LazyImg& img) {
  return img ? img->getBufferPtr() : NULL;
}

bool MEResHolder::operator==(const MEResult &res) {
  bool ret = false;
  if (mFrameNo == res.frameNo && mTimestamp == res.timestamp) {
    // If precisely needed, buffers can be checked, too
    ret = true;
  }
  return ret;
}

void MEResHolder::print() {
  MY_LOGD("meProd: MEResHolder(%p) tracking: "
           "frameNo(%u), "
           "reserved_1(%ld:sp_%p/imgp_%p), "
           "reserved_2(%ld:sp_%p/imgp_%p), "
           "reserved_3(%ld:sp_%p/imgp_%p), "
           "reserved_4(%ld:sp_%p/imgp_%p), "
           "reserved_5(%ld:sp_%p/imgp_%p), "
           "me_mmap(%ld:sp_%p/imgp_%p), "
           "me_L0_Size(%ux%u)",
           this,
           mFrameNo,
           mReserved_1.use_count(), mReserved_1.get(), getImgBuf(mReserved_1),
           mReserved_2.use_count(), mReserved_2.get(), getImgBuf(mReserved_2),
           mReserved_3.use_count(), mReserved_3.get(), getImgBuf(mReserved_3),
           mReserved_4.use_count(), mReserved_4.get(), getImgBuf(mReserved_4),
           mReserved_5.use_count(), mReserved_5.get(), getImgBuf(mReserved_5),
           mME_MMAP.use_count(), mME_MMAP.get(), getImgBuf(mME_MMAP),
           mME_L0_Size.w, mME_L0_Size.h);
}


std::shared_ptr<MEProd> MEProd::createInstance(
  const char* user, uint32_t sensorID) {
  return MEProdImp::getInstance(user, sensorID);
}

MEProd::~MEProd() {
  // do nothing
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

