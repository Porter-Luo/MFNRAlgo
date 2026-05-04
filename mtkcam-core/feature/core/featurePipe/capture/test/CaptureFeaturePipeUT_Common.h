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

#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_TEST_CAPTUREFEATUREPIPEUT_COMMON_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_TEST_CAPTUREFEATUREPIPEUT_COMMON_H_

// Standard C header file
#include <chrono>
#include <memory>
#include <vector>
// Android system/core header file

// mtkcam custom header file

// mtkcam global header file
#include "mtkcam-core/feature/featurePipe/ICaptureFeaturePipe.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
// Module"header file
#include "featurePipe/core/include/ImageBufferPool.h"
// Local header file
// #include "../CaptureFeature_Common.h" // TODO: remove this head, so mush
// dependence

/*******************************************************************************
 * Namespace start.
 ********************************************************************************/
namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {
namespace UnitTest {

/*******************************************************************************
 * Global Variables.
 *******************************************************************************/
extern MSize fsRawSize;
extern MSize fsRawWSize;
extern MSize rsRawSize;
extern MSize rsYuvSize;
extern MSize rsYuvR3Size;

const MSize yuvSize(4096, 3072);
const MSize yuvPostviewSize(192, 144);
const MSize thumbSize(192, 144);

/*******************************************************************************
 * Class Define
 ********************************************************************************/
class WorkingBufferHandle final : public BufferHandle {
 public:
  explicit WorkingBufferHandle(const char* name,
                                MINT32 format,
                                const MSize& size,
                                const char* path = nullptr);
  virtual MERROR acquire(MINT usage = mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                                      mcam::eBUFFER_USAGE_SW_READ_OFTEN);
  virtual mcam::IImageBuffer* native();
  virtual std::vector<mcam::IImageBuffer*> nativeMulti();
  virtual MBOOL isMulti();
  virtual void release(MBOOL bStatus);
  virtual MUINT32 getTransform();
  virtual void dump(std::ostream& os) const;
  ~WorkingBufferHandle();

 private:
  const char* mName;
  const char* mPath;
  MUINT32 mFormat;
  MSize mSize;

  std::shared_ptr<mcam::IImageBufferHeap> mpImageBufferHeap;
  std::shared_ptr<mcam::IImageBuffer> mpImageBuffer;
};
//
//
class WorkingMetadataHandle final : public MetadataHandle {
 public:
  explicit WorkingMetadataHandle(const char* name = nullptr);
  virtual MERROR acquire();
  virtual IMetadata* native();
  virtual void release(MBOOL bStatus);
  virtual MVOID dump(std::ostream& os) const;

 private:
  IMetadata mMetadata;
};
//
//
class TestCallback final : public RequestCallback {
 public:
  MUINT32 getReceivedEventCount() { return mCompletedCount; }

  MUINT32 waitForDesiredCount(MUINT32 desiredCount,
                              const std::chrono::milliseconds timeout);

 public:
  void onMetaResultAvailable(std::shared_ptr<ICaptureFeatureRequest> requestPtr,
                             IMetadata* partialMeta) override;

  void onContinue(std::shared_ptr<ICaptureFeatureRequest> requestPtr) override;

  void onAborted(std::shared_ptr<ICaptureFeatureRequest> requestPtr) override;

  void onRestored(std::shared_ptr<ICaptureFeatureRequest> requestPtr) override;

  void onCompleted(std::shared_ptr<ICaptureFeatureRequest> requestPtr,
                   MERROR error) override;

  void onNotifyRelease(std::shared_ptr<ICaptureFeatureRequest>) override;

  ~TestCallback();

 private:
  std::atomic<MUINT32> mCompletedCount;
};

template <typename T>
inline MINT32 UPDATE_ENTRY_SINGLE(NSCam::IMetadata& metadata,
                                  MINT32 entry_tag,
                                  T value) {
  NSCam::IMetadata::IEntry entry(entry_tag);
  entry.push_back(value, NSCam::Type2Type<T>());
  return metadata.update(entry_tag, entry);
}

template <typename T>
inline MINT32 UPDATE_MEMORY(NSCam::IMetadata& metadata,
                            MINT32 entry_tag,
                            const T& data) {
  NSCam::IMetadata::Memory rTmp;
  rTmp.resize(sizeof(T));
  ::memcpy(rTmp.editArray(), &data, sizeof(T));
  return UPDATE_ENTRY_SINGLE(metadata, entry_tag, rTmp);
}

template <typename T>
inline MBOOL tryGetMetadata(const IMetadata* pMetadata,
                            MUINT32 const tag,
                            T& rVal) {
  if (pMetadata == NULL) {
    return MFALSE;
  }
  //
  IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

template <typename T>
inline MVOID trySetMetadata(IMetadata* pMetadata,
                            MUINT32 const tag,
                            T const& val) {
  if (pMetadata == NULL) {
    return;
  }
  //
  IMetadata::IEntry entry(tag);
  entry.push_back(val, Type2Type<T>());
  pMetadata->update(tag, entry);
}

}  // namespace UnitTest
}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_TEST_CAPTUREFEATUREPIPEUT_COMMON_H_
