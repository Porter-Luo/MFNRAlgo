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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef COREDEV_ISPSTREAMBUFFERS_H_
#define COREDEV_ISPSTREAMBUFFERS_H_
//
#include <mtkcam-interfaces/pipeline/stream/IStreamBuffer.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
//
#include <memory>
#include <string>
#include <vector>
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {

/******************************************************************************
 *
 ******************************************************************************/
/**
 * An implementation of isp image stream buffer.
 */
class ISPImageStreamBuffer : public IImageStreamBuffer {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Definitions.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                                Definitions.
  using StreamBufferT = ISPImageStreamBuffer;
  using IStreamInfoT = IImageStreamBuffer::IStreamInfoT;

  struct Allocator {
   public:  ////                            Data Members.
    std::shared_ptr<IStreamInfoT> mpStreamInfo;

   public:  ////                            Operations.
    explicit Allocator(std::shared_ptr<IStreamInfoT> const& pStreamInfo);
    virtual ~Allocator() {}

   public:  ////                            Operator.
    virtual std::shared_ptr<StreamBufferT> operator()(
        std::shared_ptr<mcam::IImageBufferHeap> pHeap,
        std::shared_ptr<IStreamInfoT> const& pStreamInfo = nullptr);
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:  ////                                Data Members.
  std::shared_ptr<IImageStreamBuffer> const mStreamBuffer;
  mutable std::timed_mutex mBufMutex;
  std::shared_ptr<mcam::IImageBufferHeap> mImageBufferHeap;

 public:  ////                                Operations.
  ISPImageStreamBuffer(std::shared_ptr<IStreamInfoT> pStreamInfo,
                       std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap);

  ~ISPImageStreamBuffer();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                                Accessors.
  std::shared_ptr<mcam::IImageBufferHeap> getImageBufferHeap() const;
  virtual MINT getAcquireFence() const;
  virtual MVOID setAcquireFence(MINT fence);
  virtual MINT getReleaseFence() const;
  virtual MVOID setReleaseFence(MINT fence);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IImageStreamBuffer Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  // Operations.
  auto getStreamInfo() const
      -> std::shared_ptr<IImageStreamInfo const> override {
    return mStreamBuffer->getStreamInfo();
  }

  auto unlock(char const* szCallName,
              std::shared_ptr<mcam::IImageBufferHeap> const& buf) -> void override {
    mStreamBuffer->unlock(szCallName, buf);
  }

  auto tryReadLock(char const* szCallName, bool async)
      -> std::shared_ptr<mcam::IImageBufferHeap> override {
    return mStreamBuffer->tryReadLock(szCallName, async);
  }

  auto tryWriteLock(char const* szCallName)
      -> std::shared_ptr<mcam::IImageBufferHeap> override {
    return mStreamBuffer->tryWriteLock(szCallName);
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IStreamBuffer Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  // Attributes.
  auto setUsersManager(std::shared_ptr<IUsersManager> arg) -> void override {
    mStreamBuffer->setUsersManager(arg);
  }
  auto getUsersManager() const -> std::shared_ptr<IUsersManager> override {
    return mStreamBuffer->getUsersManager();
  }

 public:  // Attributes.
  auto getName() const -> char const* override {
    return mStreamBuffer->getName();
  }

  auto getStatus() const -> uint32_t override {
    return mStreamBuffer->getStatus();
  }

  auto hasStatus(uint32_t mask) const -> bool override {
    return mStreamBuffer->hasStatus(mask);
  }

  auto markStatus(uint32_t mask) -> void override {
    mStreamBuffer->markStatus(mask);
  }

  auto clearStatus() -> void override { mStreamBuffer->clearStatus(); }

  auto markUserStatus(UserId_T userId, uint32_t const statusMask)
      -> uint32_t override {
    return mStreamBuffer->markUserStatus(userId, statusMask);
  }

  auto queryGroupUsage(UserId_T userId) const -> uint64_t override {
    return mStreamBuffer->queryGroupUsage(userId);
  }

 public:  // Operations.
  auto dumpState(IPrinter* printer, const std::vector<std::string>& options)
      -> void override {
    mStreamBuffer->dumpState(printer, options);
  }

  auto toString() const -> std::string override;
};

/**
 * An implementation of ISP image stream buffer for error return.
 */
class ISPErrorImageStreamBuffer : public ISPImageStreamBuffer {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Definitions.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                                Definitions.
  struct Allocator {
   public:  ////                            Operator.
    virtual ~Allocator() {}
    virtual std::shared_ptr<StreamBufferT> operator()(
        std::shared_ptr<IStreamInfoT> pStreamInfo,
        MINT dupReleaseFence = -1);
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                                Operations.
  ISPErrorImageStreamBuffer(std::shared_ptr<IStreamInfoT> pStreamInfo,
                            MINT dupReleaseFence);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                                Accessors.
  virtual MINT getAcquireFence() const;
  virtual MVOID setAcquireFence(MINT fence);
  virtual MINT getReleaseFence() const;
  virtual MVOID setReleaseFence(MINT fence);
};

/******************************************************************************
 *
 ******************************************************************************/
/**
 * An implementation of ISP metadata stream buffer.
 */
class ISPMetaStreamBuffer : public IMetaStreamBuffer {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Definitions.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                                Definitions.
  using StreamBufferT = ISPMetaStreamBuffer;
  using IStreamInfoT = IMetaStreamBuffer::IStreamInfoT;

  struct Allocator {
   public:  ////                            Data Members.
    std::shared_ptr<IStreamInfoT> mpStreamInfo;

   public:  ////                            Operations.
    explicit Allocator(std::shared_ptr<IStreamInfoT> const& pStreamInfo);
    virtual ~Allocator() {}

   public:  ////                            Operator.
    virtual std::shared_ptr<StreamBufferT> operator()();
    virtual std::shared_ptr<StreamBufferT> operator()(
        NSCam::IMetadata const& metadata);
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  std::shared_ptr<IMetaStreamBuffer> const mStreamBuffer;

 public:  // Operations.
  ISPMetaStreamBuffer(std::shared_ptr<IStreamInfoT> pStreamInfo,
                      NSCam::IMetadata const* metadata);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IMetaStreamBuffer Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  // Operations.
  auto getStreamInfo() const
      -> std::shared_ptr<IMetaStreamInfo const> override {
    return mStreamBuffer->getStreamInfo();
  }

  auto unlock(char const* szCallName, IBufferPtrT const& buf) -> void override {
    mStreamBuffer->unlock(szCallName, buf);
  }

  auto tryReadLock(char const* szCallName, bool async) -> IBufferPtrT override {
    return mStreamBuffer->tryReadLock(szCallName, async);
  }

  auto tryWriteLock(char const* szCallName) -> IBufferPtrT override {
    return mStreamBuffer->tryWriteLock(szCallName);
  }

  auto isRepeating() const -> bool override {
    return mStreamBuffer->isRepeating();
  }

  auto setRepeating(bool const repeating) -> void override {
    mStreamBuffer->setRepeating(repeating);
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IStreamBuffer Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  // Attributes.
  auto setUsersManager(std::shared_ptr<IUsersManager> arg) -> void override {
    mStreamBuffer->setUsersManager(arg);
  }
  auto getUsersManager() const -> std::shared_ptr<IUsersManager> override {
    return mStreamBuffer->getUsersManager();
  }

 public:  // Attributes.
  auto getName() const -> char const* override {
    return mStreamBuffer->getName();
  }

  auto getStatus() const -> uint32_t override {
    return mStreamBuffer->getStatus();
  }

  auto hasStatus(uint32_t mask) const -> bool override {
    return mStreamBuffer->hasStatus(mask);
  }

  auto markStatus(uint32_t mask) -> void override {
    mStreamBuffer->markStatus(mask);
  }

  auto clearStatus() -> void override { mStreamBuffer->clearStatus(); }

  auto markUserStatus(UserId_T userId, uint32_t const statusMask)
      -> uint32_t override {
    return mStreamBuffer->markUserStatus(userId, statusMask);
  }

  auto queryGroupUsage(UserId_T userId) const -> uint64_t override {
    return mStreamBuffer->queryGroupUsage(userId);
  }

 public:  // Operations.
  auto dumpState(IPrinter* printer, const std::vector<std::string>& options)
      -> void override {
    mStreamBuffer->dumpState(printer, options);
  }

  auto toString() const -> std::string override {
    return mStreamBuffer->toString();
  }
};

/******************************************************************************
 *
 ******************************************************************************/
};      //  namespace v3
};      //  namespace NSCam
#endif  //  COREDEV_ISPSTREAMBUFFERS_H_
