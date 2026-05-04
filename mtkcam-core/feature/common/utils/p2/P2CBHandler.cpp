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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#include <mtkcam-core/feature/utils/p2/P2CBHandler.h>

#define ILOG_MODULE_TAG P2CBHandler
#include <mtkcam-core/feature/utils/log/ILogHeader.h>
#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

namespace NSCam {
namespace Feature {
namespace P2Util {

P2CBHandler::P2CBHandler(/* args */) {
}

P2CBHandler::~P2CBHandler() {
  mImageBufferPtrs.clear();
}

MVOID P2CBHandler::setAcquireCB(BOOLFunc&& func) {
  mAcquireCB = std::move(func);
}

MVOID P2CBHandler::doAcquire() {
  if (isValid() && !isAcquired()) {
    TRACE_FUNC("P2CB Buffer Handler: Start acquiring!!");
    mIsAcquired = MTRUE;
    MBOOL isStreamBufferOk = mAcquireCB();
    // 3. set the size back to imgbuffer
    if (mImageBufferPtrs.size() && isStreamBufferOk) {
      TRACE_FUNC("P2CB Buffer Handler: Has raw pointers!!");
      size_t iSize = mImageBufferPtrs.size();
      MBOOL setSize = (mP2ImgInfo.mSize.w && mP2ImgInfo.mSize.h);
      if (setSize) {
        for (MUINT32 i = 0; i < iSize; ++i) {
          if (mImageBufferPtrs[i]) {
            if (setSize) {
              TRACE_FUNC("P2CB Buffer Handler: Has raw pointers->setSize");
              mImageBufferPtrs[i]->setExtParam(mP2ImgInfo.mSize);
            }
          }
        }
      }
      mState = STATE::SUCCEED;
    } else {
      mState = STATE::FAIL;
      MY_LOGE("DoAcquire Fail BUFFERPTRs, Buffer size(%zu), buffer ok(%d)",
        mImageBufferPtrs.size(), isStreamBufferOk);
    }
  }
}

P2CBMetaHandler::P2CBMetaHandler(/* args */) {
}

P2CBMetaHandler::~P2CBMetaHandler() {
}

MVOID P2CBMetaHandler::setAcquireCB(BOOLFunc&& func) {
  mAcquireCB = std::move(func);
}

MVOID P2CBMetaHandler::doAcquire() {
  if (isValid() && !isAcquired()) {
    TRACE_FUNC("P2CBMetaHandler: Start acquiring!!");
    mIsAcquired = MTRUE;
    MBOOL isMetaBufferOK = mAcquireCB();
    if (mMetadataPtr && isMetaBufferOK) {
      mState = STATE::SUCCEED;
    } else {
      mState = STATE::FAIL;
      MY_LOGE("DoAcquire Fail METADATAPTR, meta(%p), meta ok(%d)",
        mMetadataPtr, isMetaBufferOK);
    }
  }
}

MVOID P2CBMetaHandler::setAcquireCBTimestamp(
      std::function<void(MUINT32, P1TSInfo&)>&& func) {
  mAcquireCBTimestamp = std::move(func);
}

MVOID P2CBMetaHandler::getTimestamp(MUINT32 sensorID, P1TSInfo& p1TSInfo) {
  TRACE_FUNC("P2CBMetaHandler: Get Timestamp!!");
  mAcquireCBTimestamp(sensorID, p1TSInfo);
}

P2AppCBHandler::P2AppCBHandler(/* args */) {
}

P2AppCBHandler::~P2AppCBHandler() {
  mImageBufferPtrs.clear();
}

MVOID P2AppCBHandler::setAcquireCB(BOOLFunc&& func) {
  mAcquireCB = std::move(func);
}

MVOID P2AppCBHandler::doAcquire() {
  if (isValid() && !isAcquired()) {
    TRACE_FUNC("P2APPCB Buffer Handler: Start acquiring!!");
    mIsAcquired = MTRUE;
    MBOOL isStreamBufferOk = mAcquireCB();
    // 3. set the size back to imgbuffer
    if (mImageBufferPtrs.size() && isStreamBufferOk) {
      TRACE_FUNC("P2APPCB Buffer Handler: Has raw pointers!!");
      size_t iSize = mImageBufferPtrs.size();
      mState = STATE::SUCCEED;
    } else {
      mState = STATE::FAIL;
      MY_LOGE("DoAcquire Fail APPBUFFERPTRs, Buffer size(%zu), buffer ok(%d)",
        mImageBufferPtrs.size(), isStreamBufferOk);
    }
  }
}

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam


