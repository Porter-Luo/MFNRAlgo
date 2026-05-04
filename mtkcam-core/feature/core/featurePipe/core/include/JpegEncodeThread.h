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
 * MediaTek Inc. (C) 2010. All rights reserved.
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
#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_JPEGENCODETHREAD_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_JPEGENCODETHREAD_H_

#include <queue>
#include <memory>
#include <string>
#include <thread>

#include "mtkcam-interfaces/utils/exif/IBaseCamExif.h"

#include "ImageBufferPool.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class JpegEncodeThread : public std::enable_shared_from_this<JpegEncodeThread> {
 protected:
  struct ProtectT {};

 public:
  static std::shared_ptr<JpegEncodeThread> getInstance(
      const MSizeF& finalCrop,
      const char* filename = NULL);

  MBOOL compressJpeg(const std::shared_ptr<IIBuffer>& sourceBuffer,
                     bool markFrame = false);
  MBOOL compressJpeg(const mcam::IImageBuffer* srcBuffer,
                     bool markFrame = false, MSize maxSize = MSize(0, 0));
  JpegEncodeThread(const ProtectT& protectT,
                   const MSizeF& finalCrop,
                   const char* filename = NULL);
  virtual ~JpegEncodeThread();

 private:
  class WorkThread {
    friend class JpegEncodeThread;

   public:
    explicit WorkThread(const std::shared_ptr<JpegEncodeThread>& outer)
        : wpEncoder(outer) {}
    virtual ~WorkThread() {}
    void run(const char* name);
    void requestExit();

   private:
    void threadEntry();
    bool readyToRun();
    bool threadLoop();
    void join();

    std::queue<std::shared_ptr<IIBuffer> > mFullImgQueue;
    std::weak_ptr<JpegEncodeThread> wpEncoder;
    std::condition_variable mFullImgCond;
    std::mutex mFullImgLock;
    std::thread mThread;
    std::atomic_bool mContinue = true;
    std::string mThreadName;
  };

  class jpg_encode_params {
   public:
    // buffer
    mcam::IImageBuffer* pSrc = NULL;
    mcam::IImageBuffer* pDst = NULL;

    // settings
    MUINT32 transform = 0;
    MUINT32 isSOI = 0;
    MUINT32 quality = 0;
    MUINT32 codecType = 0;
    size_t bsOffset = 0;
    MRect crop;
  };

  bool init();

  bool prepareBuffers(MUINT32 _width, MUINT32 _height, EImageFormat format);

  bool makeExifHeader(MUINT32 width,
                      MUINT32 height,
                      MUINT8* exifBuf,
                      size_t* exifSize);

  bool encode(const std::shared_ptr<IIBuffer>& srcBuf);

  // static std::mutex sSingletonLock;
  std::weak_ptr<JpegEncodeThread> sEncoder;
  std::string mFilePath;
  std::shared_ptr<mcam::IImageBuffer> mpJpegBuf = NULL;
  std::shared_ptr<WorkThread> mpThread = NULL;
  std::shared_ptr<IBufferPool> mpFullImgPool = NULL;
  mcam::IImageBufferAllocator* mpAllocator = NULL;
  MUINT8 mExifBuf[DBG_EXIF_SIZE] = {0};
  FILE* mpJpegFp = NULL;
  MSizeF mFinalCrop;
  MSize mImageSize;
  MSize mStrideSize;
  MSize mMaxBufSize;
  size_t mExifSize = 0;
  bool mCropInfoSet = false;
  MUINT32 mFrameNum = 0;
};
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_JPEGENCODETHREAD_H_
