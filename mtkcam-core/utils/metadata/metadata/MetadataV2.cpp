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

/******************************************************************************
 *
 ******************************************************************************/
// enable this macro can debug if any user double free metadata instance, but
// may decrease performance.
#define LOG_TAG "Metadata2"
#define META_TRACE 0
//
#include <stdio.h>
#include <stdlib.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include <utility>

#include "mtkcam-interfaces/utils/debug/Backtrace.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/mtk_metadata_types.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/common.h"

#ifndef cc_likely
#define cc_likely(x) __builtin_expect(!!(x), 1)
#endif

#ifndef cc_unlikely
#define cc_unlikely(x) __builtin_expect(!!(x), 0)
#endif

#ifdef MTKCAM_METADATA_V2
namespace NSCam {
/******************************************************************************
 * Global static variable
 ******************************************************************************/
size_t IMetadata::Storage::mStatNum = 0;
size_t IMetadata::Storage::mStatSize = 0;

IMetadata::Tag_t IMetadata::mErrorTypeTag = IMetadata::IEntry::BAD_TAG;

unsigned int IMetadata::mSerialNum = 0;
int IMetadata::mLogLevel =
    NSCam::Utils::Properties::property_get_int32("vendor.debug.camera.metadata",
                                                 0);

/******************************************************************************
 * IMetadata::Storage readonly/writeable
 ******************************************************************************/
inline void IMetadata::Storage::setReadOnly() {
  mReadOnly = MTRUE;
}
inline MBOOL IMetadata::Storage::isReadOnly() const {
  return mReadOnly;
}
/******************************************************************************
 * IMetadata::Storage constructor/destructor
 ******************************************************************************/
IMetadata::Storage::Storage() {
  TRACE_FUNC(
      "Storage cnt:%zu",
      ++IMetadata::Storage::mStatNum);  // only counting when log level enable
  mReadOnly = MFALSE;  // default is writable
}

IMetadata::Storage::~Storage() {
  TRACE_FUNC(
      "Storage cnt:%zu",
      --IMetadata::Storage::mStatNum);  // only counting when log level enable
  mGuardPatternBegin--;  // destory header guard
  mGuardPatternEnd--;    // destory header guard
}
/******************************************************************************
 * IMetadata::Storage::clone
 *      create new Storage for writable
 ******************************************************************************/
inline IMetadata::StorageSP IMetadata::Storage::clone() const {
  META_ASSERTV(mReadOnly, "only read only can be clone");

  auto sp = std::make_shared<Storage>();
  sp->mItems = mItems;
#ifdef MEMORY_DEBUG
  for (int i = 0; i < sp->mItems.size(); ++i) {
    if (sp->mItems[i].contentSP) {
      sp->mItems[i].contentSP =
                    std::make_shared<Content>(*(sp->mItems[i].contentSP));
      sp->mItems[i].contentSP->setReadOnly();
    }
  }
#endif
  return sp;
}

/******************************************************************************
 * IMetadata::Storage flatten/unflatten
 ******************************************************************************/
#define FLATTEN_PATTERN ((MUINT32)0x01245432)
inline ssize_t IMetadata::Storage::unflatten(const void* src,
                                             const size_t srcSize) {
  META_ASSERTV(!mReadOnly, "read only mode can't modify data");

  TRACE_FUNC("src %p, size %d", src, (int)srcSize);

  if (src == nullptr) {
    META_LOGE("flatten nullpointer");
    return -1;
  }

  auto p = reinterpret_cast<const MUINT8*>(src);
  auto srcEnd = p + srcSize;

  // check header pattern
  auto header_pattern = *reinterpret_cast<const MUINT32*>(p);
  p += sizeof(MUINT32);
  if (header_pattern != FLATTEN_PATTERN) {
    META_LOGE("unflatten buffer not correct. pattern %x", header_pattern);
    return -1;
  }

  // read key count
  auto key_count = *reinterpret_cast<const MUINT32*>(p);
  p += sizeof(MUINT32);
  mItems.clear();

  // decode key table, it should already sorted
  for (int16_t i = 0; i < static_cast<int>(key_count); ++i) {
    Tag_t tag = *(reinterpret_cast<const Tag_t*>(p));
    p += sizeof(Tag_t);
    auto size = *(reinterpret_cast<const MUINT32*>(p));
    p += sizeof(MUINT32);

    TRACE_FUNC("decoding keyData[%d]. tag %x, size %d", i, (int)tag,
              (int)size);

    if (size > 0) {
      // create Content object with copy content [p .. p+size]
      MBOOL isError = MFALSE;
      auto sp = std::make_shared<Content>(p, (size_t)size, isError);
      mItems.update(tag, sp);
      p += size;

      if (isError)  // unflatten content fail
        return -1;
    } else {
      mItems.update(tag, nullptr);
    }
  }
  if (p > srcEnd) {
    META_LOGE("unflatten buffer overflow!!!!!! %p %p", p, srcEnd);
    return -1;
  }

  auto used = (ssize_t)(p - reinterpret_cast<const MUINT8*>(src));
  TRACE_FUNC("used %zd bytes", used);
  return used;
}

ssize_t IMetadata::Storage::flatten(void* dest,
                                    const size_t destSize,
                                    const Tag_t* whitelist,
                                    const ssize_t whitelistSize) const {
  META_ASSERTV(mReadOnly, "writable mode can't flatten out");

  TRACE_FUNC("Storage %p, dest %p, destSize %d", this, dest, (int)destSize);

  if (dest == nullptr) {
    META_LOGE("flatten nullpointer");
    return -1;
  }

  auto p = reinterpret_cast<MUINT8*>(dest);
  auto destEnd = p + destSize;

  // write header pattern
  *(reinterpret_cast<MUINT32*>(p)) = FLATTEN_PATTERN;
  p += sizeof(MUINT32);

  // record & reserve key count address
  auto p_key_count = p;
  p += sizeof(MUINT32);
  MUINT32 key_count = 0;

  uint32_t maxIndex = whitelist? whitelistSize : mItems.size();

  for (uint32_t i = 0; i < maxIndex; ++i) {  // check whitelist
    int16_t index = whitelist? mItems.getIndexByTag(whitelist[i]) : i;
    if (index == -1) continue;
    // write tag
    ++key_count;
    *(reinterpret_cast<Tag_t*>(p)) = mItems[index].tag;
    p += sizeof(Tag_t);

    if (mItems[index].contentSP) {
      auto sp = mItems[index].contentSP;

      // keey size address, update later
      auto p_size = reinterpret_cast<MUINT32*>(p);
      p += sizeof(MUINT32);

      // provide remainder space for write data
      auto remainderSpace = (size_t)(destEnd - p);
      auto size = sp->flatten(p, remainderSpace);
      p += size;
      if (size == -1) {
        META_LOGE("encoding tag %x fail , size %d",
                 (int)mItems[index].tag, (int)size);
        return -1;
      }

      // update size
      *p_size = size;

      TRACE_FUNC("encoding tag %x, size %d",
                 (int)mItems[index].tag, (int)size);
    } else {  // nullptr data only need write size = 0
      *(reinterpret_cast<MUINT32*>(p)) = 0;
      p += sizeof(MUINT32);
      TRACE_FUNC("encoding tag %x, data ptr is nullptr",
               (int)mItems[index].tag);
    }
  }

  // write key count
  *(reinterpret_cast<MUINT32*>(p_key_count)) = key_count;

  if (p > destEnd) {
    META_LOGE("flatten buffer overflow!!!!!! %p %p", p, destEnd);
    return -1;
  }

  auto used = (size_t)(p - reinterpret_cast<MUINT8*>(dest));
  TRACE_FUNC("used %zd bytes", used);
  return used;
}
size_t IMetadata::Storage::flattenSize(const Tag_t* whitelist,
                                       const ssize_t whitelistSize) const {
  META_ASSERTV(mReadOnly, "writable mode can't query flatten size");

  // header pattern + key count field
  size_t size = sizeof(MUINT32) + sizeof(MUINT32);
  uint32_t maxIndex = whitelist? whitelistSize : mItems.size();

  for (uint32_t i = 0; i < maxIndex; ++i) {  // check whitelist
    int16_t index = whitelist? mItems.getIndexByTag(whitelist[i]) : i;
    if (index == -1) continue;

    size += sizeof(Tag_t) + sizeof(MUINT32);  // tag , length
    if (mItems[index].contentSP)                       // not nullptr
      size += mItems[index].contentSP->flattenSize();
    TRACE_FUNC("current size %d ,tag %x,  item.contentSP %p", (int)size,
              (int)mItems[index].tag, mItems[index].contentSP.get());
  }
  TRACE_FUNC("Storage %p , flattenSize %zu", this, size);
  return size;
}
/******************************************************************************
 * IMetadata::Storage::update
 *      append tag or update exist tag
 ******************************************************************************/
inline void IMetadata::Storage::update(Tag_t tag, ContentSP contentSP) {
  META_ASSERTV(!mReadOnly, "read only mode can't modify data");
  mItems.update(tag, contentSP);
}
/******************************************************************************
 * IMetadata::Storage::append
 *      merge two Storage data
 *      same tag will be overwrite
 ******************************************************************************/
inline void IMetadata::Storage::update(const IMetadata::StorageSP& sp) {
  if (!sp)
    return;  // no data directly return

  META_ASSERTV(!mReadOnly, "read only mode can't modify data");
  META_ASSERTV(sp->isReadOnly(), "Only can access read only source");

  // merge two data, because can't appear two same tag,
  // we need insert sort one by one
  for (uint32_t index = 0; index < sp->mItems.size(); ++index) {
    mItems.update(sp->mItems[index]);
  }
}

const void* IMetadata::Storage::dataAt(MUINT index, Tag_t& retTag,
                                       MINT32& retType, MUINT& retCount) const {
  IMetadata::ContentSP content;
  if (getContentSPByIndex(index, content, retTag)) {
    // content->setReadOnly(); // already done in burstRead()
    if (nullptr == content) {
      retType = -1;
      retCount = 0;
    } else {
      retType = content->getType();
      retCount = content->getCount();
      if (retType < TYPE_Memory && retType < TYPE_IMetadata) {
        TRACE_FUNC("ContentSP(%p, ref %d), index %d",
                   content.get(), static_cast<int>(content.use_count()), 0);
        return content->getBasicData(0, retType);
      }
    }
  }
  return nullptr;
}

template <typename T>
inline int IMetadata::Storage::readEntry(Tag_t tag, T& val, MUINT index) const {
  IMetadata::ContentSP content;
  if (getContentSP(tag, content)) {
    val = read(index, Type2Type<T>(), content);
    return 0;
  } else {
    return -1;
  }
}

template <typename T>
inline int
IMetadata::Storage::readEntries(Tag_t tag, std::vector<T>& vals) const {
  IMetadata::ContentSP content = nullptr;
  if (getContentSP(tag, content)) {
    // The content might be null but it still has tag, which is also successful.
    if (content) {
      vals.resize(content->getCount());
      for (size_t i = 0; i < content->getCount(); ++i) {
        vals.at(i) = read(i, Type2Type<T>(), content);
      }
    }
    return 0;
  } else {
    return -1;
  }
}


template <typename T>
T IMetadata::Storage::read(MUINT index,
                            Type2Type<T> type,
                            IMetadata::ContentSP& content) const {
  auto p = content->getBasicData(index, Type2TypeEnum<T>::typeEnum);
  if (p) {
    return *(static_cast<const T*>(p));
  } else {
    return T();
  }
}

template<>
IMetadata::Memory IMetadata::Storage::read(MUINT index,
                             Type2Type<IMetadata::Memory> type,
                             IMetadata::ContentSP& content) const {
  auto p =
    content->getMemory(index, Type2TypeEnum<IMetadata::Memory>::typeEnum);
  if (p) {
    return IMetadata::Memory(p);
  } else {
    return IMetadata::Memory();
  }
}

template<>
IMetadata IMetadata::Storage::read(MUINT index,
                                    Type2Type<IMetadata> type,
                                    IMetadata::ContentSP& content) const {
  auto p = content->getMetadata(index, Type2TypeEnum<IMetadata>::typeEnum);
  if (p) {
    return IMetadata(p);
  } else {
    TRACE_FUNC("data is nullptr, index %d", index);
    return IMetadata();
  }
}

template <typename T>
inline void IMetadata::Storage::
writeEntry(Tag_t tag, const T& val, MUINT index) {
  auto content = write(std::forward<const T>(val), Type2Type<T>(), index);
  update(tag, content);
  content->setReadOnly();
}

template <typename T>
inline void IMetadata::Storage::
writeEntries(Tag_t tag, const T* array, size_t size, MUINT index) {
  IMetadata::ContentSP content = nullptr;
  if (size > 0) {
    content = write(array, size, Type2Type<T>(), index);
    content->setReadOnly();
  }
  update(tag, content);
}

template <typename T, typename U>
IMetadata::ContentSP
IMetadata::Storage::write(const T& val, Type2Type<U> type, MUINT index) {
  auto content = std::make_shared<IMetadata::Content>();
  content->update(index, static_cast<const void*>(&val),
                  1, Type2TypeEnum<T>::typeEnum);
  return content;
}

template <typename T, typename U>
IMetadata::ContentSP
IMetadata::Storage::write(const T* array, size_t size,
    Type2Type<U> type, MUINT index) {
  auto content = std::make_shared<IMetadata::Content>();
  content->update(index, static_cast<const void*>(array),
      size, Type2TypeEnum<T>::typeEnum);
  return content;
}

/******************************************************************************
 * IMetadata::Storage::remove
 *      remove tag
 ******************************************************************************/
inline MBOOL IMetadata::Storage::remove(Tag_t tag) {
  META_ASSERTV(!mReadOnly, "read only mode can't modify data");
  if (mItems.remove(tag)) {
    TRACE_FUNC("tag %x removed", tag);
    return MTRUE;
  } else {
    TRACE_FUNC("tag %x Not Found", tag);
    return MFALSE;
  }
}
/******************************************************************************
 * IMetadata::Storage::getContentSP
 *      Query tag and return ContentSP
 *      return MFALSE if not found
 *      Note: retContentSP maybe nullptr if it is empty IEntry with valid tag
 ******************************************************************************/
inline MBOOL IMetadata::Storage::getContentSP(
    Tag_t tag,
    IMetadata::ContentSP& retContentSP,
    MBOOL isTakeAway) const {
  int16_t index = mItems.getIndexByTag(tag);

  if (index != -1) {
    TRACE_FUNC("tag %x Found", tag);
    auto sp = mItems[index].contentSP;

    if (isTakeAway) {
      META_ASSERTV(!mReadOnly, "read only mode can't modify data");
      mItems.remove(tag);
      TRACE_FUNC("tag %x removed", tag);
    }
    retContentSP = sp;
    return MTRUE;
  } else {
    TRACE_FUNC("tag %x Not Found", tag);
    retContentSP = nullptr;
    return MFALSE;
  }
}
inline MBOOL IMetadata::Storage::getContentSPByIndex(
    size_t index,
    IMetadata::ContentSP& retContentSP,
    Tag_t& retTag) const {
  if (index >= (size_t)mItems.size()) {
    META_LOGE("index %zu out of range %d", index, (int)mItems.size());
    retContentSP = nullptr;
    return MFALSE;
  }

  auto&& it = mItems[index];
  retTag = it.tag;
  retContentSP = it.contentSP;
  return MTRUE;
}
MBOOL IMetadata::Storage::getTagByIndex(
    size_t index, Tag_t& retTag) const {
  if (index >= (size_t)mItems.size()) {
    META_LOGE("index %zu out of range %d", index, (int)mItems.size());
    return MFALSE;
  }
  retTag = mItems[index].tag;
  return MTRUE;
}
/******************************************************************************
 * IMetadata internal function
 *      Due to want to write, it will create new Storage
 *      no thread protection
 ******************************************************************************/
inline void IMetadata::_SwitchWritable() const {
  if (!mStorage) {
    TRACE_FUNC("create new Storage");
    mStorage = std::make_shared<IMetadata::Storage>();
  } else if (mStorage->isReadOnly()) {
    // When mStorage is readonly,
    // it is dangerous to allow writable even if use_count() is 1
    // due to use_count() is not thread safe
    TRACE_FUNC("read only, clone new one for writable");
    auto newPtr = mStorage->clone();
    // use thread_fence to avoid destructor executed before clone
    std::atomic_thread_fence(std::memory_order_release);
    mStorage = newPtr;
  }
}
/******************************************************************************
 * IMetadata internal function
 *      change to read-only
 *      no thread protection
 ******************************************************************************/
inline void IMetadata::_SwitchReadOnly() const {
  if (mStorage)
    mStorage->setReadOnly();
}
/******************************************************************************
 * IMetadata Constructor/Destructor
 ******************************************************************************/
IMetadata::IMetadata() {
  mStorage = nullptr;

  mValidNum = mValidNumBackup =
      (++IMetadata::mSerialNum) | 0x80000000;  // always !=0

  TRACE_FUNC("id(%x)", mValidNum);
}

IMetadata::IMetadata(const IMetadata& other) {
  mStorage = other.getStorageSP();
#ifdef MEMORY_DEBUG
  mStorage = mStorage ? mStorage->clone() : nullptr;
#endif

  mValidNum = mValidNumBackup =
      (++IMetadata::mSerialNum) | 0x80000000;  // always !=0
  TRACE_FUNC("(&%x) id(%x)", other.mValidNum, mValidNum);
}
IMetadata::IMetadata(const IMetadata::StorageSP& src) {
  mStorage = src;
#ifdef MEMORY_DEBUG
  mStorage = mStorage ? mStorage->clone() : nullptr;
#endif

  mValidNum = mValidNumBackup =
      (++IMetadata::mSerialNum) | 0x80000000;  // always !=0
  TRACE_FUNC("mStorage %p, id(%x)", src.get(), mValidNum);
}
IMetadata::IMetadata(const void* flattenSrc, size_t size) {
  mStorage = std::make_shared<IMetadata::Storage>();
  if (mStorage->unflatten(flattenSrc, size) == -1) {
    META_LOGE("unflatten error %p, size %zu", flattenSrc, size);
    mStorage = nullptr;
  }

  mValidNum = mValidNumBackup =
      (++IMetadata::mSerialNum) | 0x80000000;  // always !=0
  TRACE_FUNC("flattenSrc %p, size %zu id(%x)", flattenSrc, size, mValidNum);
}
IMetadata::~IMetadata() {
  // Trigger Storage destructor inside mutex protection
  // Try to catch the usage of two thread keep same raw pointer of IMetadata
  // object case 1) during A thread access mStorage,then B thread destruct
  // mStorage
  //         B will wait A finish access, then start destruct
  // case 2 ) during B thread destruct mStorage, then A thread access mStorage
  //         A will be blocked until mStorage be destructed. then A will be
  //         asserted due to mValidNum/GuardPattern changed when access.
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    TRACE_FUNC("this(%p) mStorage %p(cnt:%d) id(%x)", this, mStorage.get(),
              (int)mStorage.use_count(), mValidNum);
    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);
    mStorage = nullptr;
    mValidNum = 0;         // 0 means this obj should invalid
    mGuardPatternBegin--;  // destory header guard
    mGuardPatternEnd--;    // destory header guard
  }                        // LOCK PROTECTION END
}

/******************************************************************************
 * IMetadata::getStorageSP()
 *      storage become read only and allow to share to others
 ******************************************************************************/
IMetadata::StorageSP IMetadata::getStorageSP() const {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);
    _SwitchReadOnly();
    return mStorage;
  }  // LOCK PROTECTION END
}
/******************************************************************************
 * IMetadata::flatten
 *      whitelist: white list array
 *      whitelistSize: white list array size
 ******************************************************************************/
ssize_t IMetadata::flatten(void* buf,
                           size_t buf_size,
                           const Tag_t* whitelist,
                           const ssize_t whitelistSize) const {
  TRACE_FUNC("buf %p, buf_size %d", buf, (int)buf_size);
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);
    if (!mStorage)  // crreate empty for flatten header
      mStorage = std::make_shared<IMetadata::Storage>();

    _SwitchReadOnly();
    return mStorage->flatten(buf, buf_size, whitelist, whitelistSize);
  }  // LOCK PROTECTION END
}
/******************************************************************************
 * IMetadata::flattenSize
 ******************************************************************************/
size_t IMetadata::flattenSize(const Tag_t* whitelist,
                              const ssize_t whitelistSize) const {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);
    if (!mStorage)  // crreate empty for flatten header
      mStorage = std::make_shared<IMetadata::Storage>();

    _SwitchReadOnly();
    return mStorage->flattenSize(whitelist, whitelistSize);
  }  // LOCK PROTECTION END
}

/******************************************************************************
 * IMetadata::unflatten
 ******************************************************************************/
ssize_t IMetadata::unflatten(void* buf, size_t buf_size) {
  TRACE_FUNC("buf %p, buf_size %d", buf, (int)buf_size);
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);
    // create new Storage
    mStorage = std::make_shared<IMetadata::Storage>();

    // unflatten
    return mStorage->unflatten(buf, buf_size);
  }
}

/******************************************************************************
 * IMetadata assignment operation
 ******************************************************************************/
IMetadata& IMetadata::operator=(IMetadata const& other) {
  TRACE_FUNC("IMetadata::IMetadata = ");
  if (this != &other) {
    {  // LOCK PROTECTION BEGIN
      std::lock_guard<std::mutex> lk1(mLock);

      META_ASSERT(
          mValidNum != 0 && other.mValidNum != 0,
          "this(%p) or other(%p) already be free! mValidNum invalid(%x) "
          "mValidNumBackup(%x) other.mValidNum(%x) other.mValidNumBackup(%x)",
          (void*)this, (void*)&other, mValidNum, mValidNumBackup,
          other.mValidNum, other.mValidNumBackup);
      mStorage = other.getStorageSP();
#ifdef MEMORY_DEBUG
      mStorage = mStorage ? mStorage->clone() : nullptr;
#endif
    }  // LOCK PROTECTION END
  }
  return *this;
}

IMetadata& IMetadata::operator+=(IMetadata const& other) {
  TRACE_FUNC("this %p, other %p", (void*)this, (void*)&other);
  if (this != &other) {
    auto srcStorage = other.getStorageSP();  // "other" will become readonly
#ifdef MEMORY_DEBUG
    srcStorage = srcStorage ? srcStorage->clone() : nullptr;
#endif

    if (srcStorage) {  // only need update if source data exists
      // LOCK PROTECTION BEGIN
      std::lock_guard<std::mutex> lk1(mLock);

      META_ASSERT(mValidNum != 0,
                  "this %p object already be free! mValidNum "
                  "invalid(%x) mValidNumBackup(%x)",
                  (void*)this, mValidNum, mValidNumBackup);
      if (!mStorage) {
        mStorage = srcStorage;  // just share it
      } else {
        _SwitchWritable();
        mStorage->update(srcStorage);
      }
      // LOCK PROTECTION END
    }
  }
  return *this;
}
IMetadata IMetadata::operator+(IMetadata const& other) {  // helper function
  return IMetadata(*this) += other;
}

/******************************************************************************
 * IMetadata status query
 ******************************************************************************/
MBOOL IMetadata::isEmpty() const {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);
    _SwitchReadOnly();

    return (!mStorage) || (mStorage->count() == 0);
  }  // LOCK PROTECTION END
}
MUINT IMetadata::count() const {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);

    if (mStorage) {
      _SwitchReadOnly();
      return mStorage->count();
    }
    return 0;
  }  // LOCK PROTECTION END
}
/******************************************************************************
 * IMetadata clear
 ******************************************************************************/
MVOID IMetadata::clear() {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);
    mStorage = nullptr;  // just release it
  }                      // LOCK PROTECTION END
}

/******************************************************************************
 * IMetadata remove one entry via tag
 ******************************************************************************/
MERROR IMetadata::remove(Tag_t tag) {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);
    _SwitchWritable();

    if (mStorage->remove(tag))
      return METADATA_OK;
    return METADATA_FAIL;
  }  // LOCK PROTECTION END
}

/******************************************************************************
 * IMetadata sort  (USELESS function, always keep sorted)
 ******************************************************************************/
MERROR IMetadata::sort() {
  return METADATA_OK;
}

/******************************************************************************
 * IMetadata::update
 ******************************************************************************/
MERROR IMetadata::update(Tag_t tag, IMetadata::IEntry const& entry) {
  auto etag = entry.tag();

  TRACE_FUNC("mStorage %p, tag %x, entry %p(tag %x)", mStorage.get(), (int)tag,
            (void*)&entry, (int)etag);

  if (etag != IMetadata::IEntry::BAD_TAG && etag != tag) {
    META_LOGE_CALLSTACK("tag mismatch update tag=%x but entry.tag=%x", (int)tag,
                        (int)entry.tag());
  }

#if defined(METADATA_ENG)
  // Tracking error type tag for debug
  if (IMetadata::getErrorTypeTag() == tag) {
    META_LOGE_CALLSTACK("ErrTypeTag tracking tag(0x%x) entry.type(%d)",
                        (int)tag, (int)entry.type());
  }
#endif

  // Entry should not include at IMetadata mutex scope
  auto contentSP = entry.getContentSP();
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);
    _SwitchWritable();
    mStorage->update(tag, contentSP);

    return METADATA_OK;
  }  // LOCK PROTECTION END
}
MERROR IMetadata::update(IEntry const& entry) {
  auto tag = entry.tag();
  if (tag == IMetadata::IEntry::BAD_TAG) {
    META_LOGE("entry without valid tag value");
    META_LOGV_CALLSTACK("entry without valid tag value");
    return METADATA_FAIL;
  }

#if defined(METADATA_ENG)
  // Tracking error type tag for debug
  if (IMetadata::getErrorTypeTag() == tag) {
    META_LOGE_CALLSTACK("ErrTypeTag tracking tag(0x%x) entry.type(%d)",
                        (int)tag, (int)entry.type());
  }
#endif

  return update(tag, entry);
}  // use entry's tag value

/******************************************************************************
 * IMetadata::entryFor query entry via tag
 ******************************************************************************/
IMetadata::IEntry IMetadata::entryFor(Tag_t tag, MBOOL isTakeAway) const {
  {  // LOCK PROTECTION BEGIN
    TRACE_FUNC("this(%p) mStorage %p(cnt:%d) id(%x)", this, mStorage.get(),
              (int)mStorage.use_count(), mValidNum);
    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);

    std::lock_guard<std::mutex> lk1(mLock);

    if (mStorage) {
      if (isTakeAway)
        _SwitchWritable();

      ContentSP retContentSP;

      if (mStorage->getContentSP(tag, retContentSP, isTakeAway)) {
        TRACE_FUNC("entryFor(tag %x,isTakeAway %d) found", (int)tag,
                  (int)isTakeAway);
        return IMetadata::IEntry(tag, retContentSP);
      }
    }
    TRACE_FUNC("entryFor(tag %x,isTakeAway %d) not found", (int)tag,
              (int)isTakeAway);
    return IMetadata::IEntry();  // return empty Entry
  }                              // LOCK PROTECTION END
}

/******************************************************************************
 * IMetadata::TakeEntryFor  query and remove entry via tag
 ******************************************************************************/
IMetadata::IEntry IMetadata::takeEntryFor(Tag_t tag) {
  return entryFor(tag, MTRUE);
}

int IMetadata::burstRead(const BurstReader& f) const {
  std::lock_guard<std::mutex> lk(mLock);
  if (mStorage) {
    static_assert(sizeof(BurstEntry) == sizeof(Storage),
        "cannot cast Storage as BurstEntry");
    mStorage->setReadOnly();
    return f(reinterpret_cast<const BurstEntry&>(*mStorage));
  }
  return -1;
}

void IMetadata::burstWrite(const BurstWriter& f) {
  std::lock_guard<std::mutex> lk(mLock);

  _SwitchWritable();

  static_assert(sizeof(BurstEntry) == sizeof(Storage),
      "cannot cast Storage as BurstEntry");
  f(reinterpret_cast<BurstEntry&>(*mStorage));
}

/******************************************************************************
 * IMetadata::entryAt  query via index
 ******************************************************************************/
IMetadata::IEntry IMetadata::entryAt(MUINT index) const {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    META_ASSERT(mValidNum != 0,
                "this %p object already be free! mValidNum "
                "invalid(%x) mValidNumBackup(%x)",
                (void*)this, mValidNum, mValidNumBackup);
    if (mStorage) {
      Tag_t retTag = 0;
      ContentSP retContentSP;

      if (mStorage->getContentSPByIndex((size_t)index, retContentSP, retTag)) {
        TRACE_FUNC("entryAt(index %d) found. tag %x", (int)index, (int)retTag);
        return IMetadata::IEntry(retTag, retContentSP);
      }
    }
    TRACE_FUNC("entryAt(index %d) not found.", (int)index);
    return IMetadata::IEntry();  // return empty Entry
  }                              // LOCK PROTECTION END
}
/******************************************************************************
 * IMetadata::dump
 *  WARNING! this function is not thread safe! only use for DEBUG
 ******************************************************************************/
void IMetadata::dump(int layer, bool forceOutput) {
  if (IMetadata::mLogLevel == 0 && !forceOutput)
    return;

  META_LOGD("layer %d", layer);
  if (!mStorage) {
    META_LOGD("IMetadata::dump mStorage == nullptr");
    return;
  }

  {  // Can't mutex protect due to nest mutex lock
#define DUMP_METADATA_STRING(_layer_, _msg_) \
  META_LOGD("(L%d) %s", _layer_, _msg_);
    META_LOGD("mStorage count %d", (int)mStorage->count());
    for (size_t i = 0; i < mStorage->count(); ++i) {
      IMetadata::IEntry entry = entryAt(i);

      char msg[512];
      char* msgPtr = msg;
      int msgSize = sizeof(msg) - 1;  // for null character
      int n = snprintf(msgPtr, msgSize,
                       "[%s] Map(%zu/%zu) tag(0x%x) type(%d) count(%d) ",
                       __FUNCTION__, i, mStorage->count(), entry.tag(),
                       entry.type(), entry.count());
      if (cc_unlikely(n < 0)) continue;
      msgPtr += n;
      msgSize -= n;
      if (cc_unlikely(msgSize < 0)) {
        META_LOGD("tag(0x%x) entry count too much, stop append string",
                  entry.tag());
        break;
      }
      //
      if (TYPE_IMetadata == entry.type()) {
        for (size_t j = 0; j < entry.count(); ++j) {
          IMetadata meta = entry.itemAt(j, Type2Type<IMetadata>());
          n = snprintf(msgPtr, msgSize, "metadata.. ");
          if (cc_unlikely(n < 0)) continue;
          msgPtr += n;
          msgSize -= n;
          if (cc_unlikely(msgSize < 0)) {
            META_LOGD("tag(0x%x) entry count too much, stop append string",
                      entry.tag());
            break;
          }

          DUMP_METADATA_STRING(layer, msg);
          meta.dump(layer + 1, forceOutput);
        }
      } else {
        switch (entry.type()) {
          case TYPE_MUINT8:
            for (size_t j = 0; j < entry.count(); ++j) {
              n = snprintf(msgPtr, msgSize, "%d ",
                           entry.itemAt(j, Type2Type<MUINT8>()));
              if (cc_unlikely(n < 0)) continue;
              msgPtr += n;
              msgSize -= n;
              if (cc_unlikely(msgSize < 0)) {
                META_LOGD("tag(0x%x) entry count too much, stop append string",
                          entry.tag());
                break;
              }
            }
            break;
          case TYPE_MINT32:
            for (size_t j = 0; j < entry.count(); ++j) {
              n = snprintf(msgPtr, msgSize, "%d ",
                           entry.itemAt(j, Type2Type<MINT32>()));
              if (cc_unlikely(n < 0)) continue;
              msgPtr += n;
              msgSize -= n;
              if (cc_unlikely(msgSize < 0)) {
                META_LOGD("tag(0x%x) entry count too much, stop append string",
                          entry.tag());
                break;
              }
            }
            break;
          case TYPE_MINT64:
            for (size_t j = 0; j < entry.count(); ++j) {
              n = snprintf(msgPtr, msgSize, "%" PRId64 " ",
                           entry.itemAt(j, Type2Type<MINT64>()));
              if (cc_unlikely(n < 0)) continue;
              msgPtr += n;
              msgSize -= n;
              if (cc_unlikely(msgSize < 0)) {
                META_LOGD("tag(0x%x) entry count too much, stop append string",
                          entry.tag());
                break;
              }
            }
            break;
          case TYPE_MFLOAT:
            for (size_t j = 0; j < entry.count(); ++j) {
              n = snprintf(msgPtr, msgSize, "%f ",
                           entry.itemAt(j, Type2Type<MFLOAT>()));
              if (cc_unlikely(n < 0)) continue;
              msgPtr += n;
              msgSize -= n;
              if (cc_unlikely(msgSize < 0)) {
                META_LOGD("tag(0x%x) entry count too much, stop append string",
                          entry.tag());
                break;
              }
            }
            break;
          case TYPE_MDOUBLE:
            for (size_t j = 0; j < entry.count(); ++j) {
              n = snprintf(msgPtr, msgSize, "%lf ",
                           entry.itemAt(j, Type2Type<MDOUBLE>()));
              if (cc_unlikely(n < 0)) continue;
              msgPtr += n;
              msgSize -= n;
              if (cc_unlikely(msgSize < 0)) {
                META_LOGD("tag(0x%x) entry count too much, stop append string",
                          entry.tag());
                break;
              }
            }
            break;
          case TYPE_MSize:
            for (size_t j = 0; j < entry.count(); ++j) {
              MSize src_size = entry.itemAt(j, Type2Type<MSize>());
              n = snprintf(msgPtr, msgSize, "size(%d,%d) ", src_size.w,
                           src_size.h);
              if (cc_unlikely(n < 0)) continue;
              msgPtr += n;
              msgSize -= n;
              if (cc_unlikely(msgSize < 0)) {
                META_LOGD("tag(0x%x) entry count too much, stop append string",
                          entry.tag());
                break;
              }
            }
            break;
          case TYPE_MRect:
            for (size_t j = 0; j < entry.count(); ++j) {
              MRect src_rect = entry.itemAt(j, Type2Type<MRect>());
              n = snprintf(msgPtr, msgSize, "rect(%d,%d,%d,%d) ", src_rect.p.x,
                           src_rect.p.y, src_rect.s.w, src_rect.s.h);
              if (cc_unlikely(n < 0)) continue;
              msgPtr += n;
              msgSize -= n;
              if (cc_unlikely(msgSize < 0)) {
                META_LOGD("tag(0x%x) entry count too much, stop append string",
                          entry.tag());
                break;
              }
            }
            break;
          case TYPE_MPoint:
            for (size_t j = 0; j < entry.count(); ++j) {
              MPoint src_point = entry.itemAt(j, Type2Type<MPoint>());
              n = snprintf(msgPtr, msgSize, "point(%d,%d) ", src_point.x,
                           src_point.y);
              if (cc_unlikely(n < 0)) continue;
              msgPtr += n;
              msgSize -= n;
              if (cc_unlikely(msgSize < 0)) {
                META_LOGD("tag(0x%x) entry count too much, stop append string",
                          entry.tag());
                break;
              }
            }
            break;
          case TYPE_MRational:
            for (size_t j = 0; j < entry.count(); ++j) {
              MRational src_rational = entry.itemAt(j, Type2Type<MRational>());
              n = snprintf(msgPtr, msgSize, "rational(%d,%d) ",
                           src_rational.numerator, src_rational.denominator);
              if (cc_unlikely(n < 0)) continue;
              msgPtr += n;
              msgSize -= n;
              if (cc_unlikely(msgSize < 0)) {
                META_LOGD("tag(0x%x) entry count too much, stop append string",
                          entry.tag());
                break;
              }
            }
            break;
          case TYPE_Memory:
            for (size_t j = 0; j < entry.count(); ++j) {
              IMetadata::Memory mem =
                  entry.itemAt(j, Type2Type<IMetadata::Memory>());
              int s = static_cast<int>(mem.size());
              MUINT8* c = mem.editArray();
              if (!c) continue;
              n = snprintf(msgPtr, msgSize,
                           "memory[%d] size %d:", static_cast<int>(j), s);
              if (cc_unlikely(n < 0)) continue;
              msgPtr += n;
              msgSize -= n;
              if (cc_unlikely(msgSize < 0)) {
                META_LOGD("tag(0x%x) entry count too much, stop append string",
                          entry.tag());
                break;
              }
              for (int i = 0; i < s && i < 64;
                   ++i) {  // Only output first 64 bytes
                n = snprintf(msgPtr, msgSize, "%02X ", static_cast<int>(c[i]));
                if (cc_unlikely(n < 0)) continue;
                msgPtr += n;
                msgSize -= n;
                if (cc_unlikely(msgSize < 0)) {
                  META_LOGD("tag(0x%x)entry count too much, stop append string",
                            entry.tag());
                  break;
                }
              }
            }
            break;
          default:
            n = snprintf(msgPtr, msgSize, "unsupported type(%d)", entry.type());
            if (cc_unlikely(n < 0)) continue;
            msgPtr += n;
            msgSize -= n;
            if (cc_unlikely(msgSize < 0)) {
              META_LOGD("tag(0x%x) entry count too much, stop append string",
                        entry.tag());
              break;
            }
        }
      }
      DUMP_METADATA_STRING(layer, msg);
    }
#undef DUMP_METADATA_STRING
  }  // Can't mutex protect due to nest mutex lock
}
/******************************************************************************
 * [Helper API]
 ******************************************************************************/
template <typename T>
MERROR IMetadata::setEntry(IMetadata* metadata, Tag_t const tag, T const& val) {
  if (nullptr == metadata)
    return METADATA_FAIL;

  IMetadata::IEntry entry(tag);
  entry.push_back(val, Type2Type<T>());
  return metadata->update(tag, entry);
}

template <typename T>
bool IMetadata::getEntry(const IMetadata* metadata,
                         Tag_t const tag, T& val, size_t index) {
  if (nullptr == metadata)
    return false;

  IMetadata::IEntry entry = metadata->entryFor(tag);
  if (entry.count() > index) {
    val = entry.itemAt(index, Type2Type<T>());
    return true;
  }

  return false;
}


#define TEMPLATE_INSTANTIATION(T) \
  template MERROR IMetadata::setEntry(IMetadata* metadata, \
                                   Tag_t const tag, T const& val);\
  template bool IMetadata::getEntry(const IMetadata* metadata, \
                                   Tag_t const tag, T& val, size_t index);\
  template int IMetadata::Storage::readEntry(\
                                    Tag_t tag, T& val, MUINT index) const;\
  template int IMetadata::Storage::readEntries(\
                                    Tag_t tag, std::vector<T>& val) const;\
  template void IMetadata::Storage::writeEntry(\
                                    Tag_t tag, const T& val, MUINT index);\
  template void IMetadata::Storage::writeEntries(\
                      Tag_t tag, const T* array, size_t size, MUINT index);\
  template T IMetadata::Storage::read(MUINT index, \
                            Type2Type<T> type, \
                            IMetadata::ContentSP& content) const;\
  template IMetadata::ContentSP \
  IMetadata::Storage::write(const T& val, Type2Type<T> type, MUINT index);\
  template IMetadata::ContentSP \
  IMetadata::Storage::write(const T* array, \
                            size_t size, Type2Type<T> type, MUINT index); \


TEMPLATE_INSTANTIATION(MUINT8);
TEMPLATE_INSTANTIATION(MINT32);
TEMPLATE_INSTANTIATION(MFLOAT);
TEMPLATE_INSTANTIATION(MINT64);
TEMPLATE_INSTANTIATION(MDOUBLE);
TEMPLATE_INSTANTIATION(MRational);
TEMPLATE_INSTANTIATION(MPoint);
TEMPLATE_INSTANTIATION(MSize);
TEMPLATE_INSTANTIATION(MRect);
TEMPLATE_INSTANTIATION(IMetadata::Memory);
TEMPLATE_INSTANTIATION(IMetadata);

/******************************************************************************
 *
 ******************************************************************************/
}  // namespace NSCam
#endif  // MTKCAM_METADATA_V2
