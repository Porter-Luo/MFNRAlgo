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
#define LOG_TAG "Metadata2/Entry"

//
#include <stdio.h>
#include <stdlib.h>

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <unordered_map>

#include "mtkcam-interfaces/utils/debug/Backtrace.h"
#include "mtkcam-interfaces/utils/metadata/mtk_metadata_types.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#ifdef MTKCAM_METADATA_V2
namespace NSCam {

static MINT32 getTypeEnum(Type2Type<MUINT8>) { return TYPE_MUINT8;}
static MINT32 getTypeEnum(Type2Type<MINT32>) { return TYPE_MINT32;}
static MINT32 getTypeEnum(Type2Type<MFLOAT>) { return TYPE_MFLOAT;}
static MINT32 getTypeEnum(Type2Type<MINT64>) { return TYPE_MINT64;}
static MINT32 getTypeEnum(Type2Type<MDOUBLE>) { return TYPE_MDOUBLE;}
static MINT32 getTypeEnum(Type2Type<MRational>) { return TYPE_MRational;}
static MINT32 getTypeEnum(Type2Type<MPoint>) { return TYPE_MPoint;}
static MINT32 getTypeEnum(Type2Type<MSize>) { return TYPE_MSize;}
static MINT32 getTypeEnum(Type2Type<MRect>) { return TYPE_MRect;}
static MINT32 getTypeEnum(Type2Type<IMetadata::Memory>) { return TYPE_Memory;}
static MINT32 getTypeEnum(Type2Type<IMetadata>) { return TYPE_IMetadata;}

/******************************************************************************
 * IEntry::_ContentNew
 *      create Content object with initialize header
 *      no thread protection
 ******************************************************************************/
inline IMetadata::ContentSP IMetadata::IEntry::_ContentNew() {
  auto sp = std::make_shared<IMetadata::Content>();
  TRACE_FUNC("create Content %p", sp.get());

  return sp;
}
inline IMetadata::ContentSP IMetadata::IEntry::_ContentClone(
    const ContentSP& src) {
  // copy whole vector directly
  auto sp = std::make_shared<IMetadata::Content>(*src);
  TRACE_FUNC("create Content %p clone from (%p, ref %d)", sp.get(), src.get(),
            (int)src.use_count());

  return sp;
}
/******************************************************************************
 * IEntry::_ContentIsReadOnly
 *      check read only or not
 *      no thread protection
 ******************************************************************************/
inline MBOOL IMetadata::IEntry::_ContentIsReadOnly(const ContentSP& sp) const {
  if (!sp)
    return MFALSE;  // nullptr, assume is writable mode, WARNING: caller need
                    // handle this case
  return sp->isReadOnly();
}
/******************************************************************************
 * IEntry::_ContentSetReadOnly
 *      no thread protection
 ******************************************************************************/
inline void IMetadata::IEntry::_ContentSetReadOnly(const ContentSP& sp) const {
  if (!sp)
    return;  // nullptr, assume is writable mode
  sp->setReadOnly();
}
/******************************************************************************
 * IEntry::_ContentType
 *      return type from header
 *      no thread protection
 ******************************************************************************/
inline MINT32 IMetadata::IEntry::_ContentType(const ContentSP& sp) const {
  if (!sp)
    return -1;  // nullptr, type is -1
  return sp->getType();
}
/******************************************************************************
 * IEntry::_ContentCount
 *      return count from header
 *      no thread protection
 ******************************************************************************/
inline MUINT32 IMetadata::IEntry::_ContentCount(const ContentSP& sp) const {
  if (!sp)
    return 0;  // nullptr, count is 0
  return sp->getCount();
}
/******************************************************************************
 * IEntry::_ContentRemove
 ******************************************************************************/
inline MBOOL IMetadata::IEntry::_ContentRemove(ContentSP& sp, MINT index) {
  if (!sp)
    return MFALSE;  // nullptr, can't remove anything

  TRACE_FUNC("ContentSP(%p, ref %d) index %d", sp.get(), (int)sp.use_count(),
            (int)index);

  return sp->remove(index);
}
/******************************************************************************
 * IEntry::_ContentClear
 ******************************************************************************/
inline MBOOL IMetadata::IEntry::_ContentClear(ContentSP& sp) {
  if (!sp)  // nullptr, already clear
    return MTRUE;

  TRACE_FUNC("ContentSP(%p, ref %d)", sp.get(), (int)sp.use_count());

  return sp->clear();
}
/******************************************************************************
 * IEntry::_ContentUpdate
 *      to handle replace / append
 *      index:  for replace begin position, will be ignore if append mode
 *
 *              index value range:
 *                  index == -1 means append to end
 *                  Otherwise, index should 0 ~ count -1
 *
 *              for handle array replacement, items will be updated between
 *                  [index][index+1]....[index + size-1]
 *              will enlarge Content Size if space not enough
 *
 *      size: number of items (type)  NOT BYTES
 ******************************************************************************/
inline MBOOL IMetadata::IEntry::_ContentUpdate(ContentSP& sp,
                                               MINT index,
                                               const void* array,
                                               size_t size,
                                               MINT32 type) {
  META_ASSERT(sp != nullptr, "ContentSP is nullptr");

  TRACE_FUNC("ContentSP(%p, ref %d), index %d, array %p,size %d, type %x",
            sp.get(), (int)sp.use_count(), (int)index, array, (int)size,
            (int)type);

  return sp->update(index, array, size, type);
}
/******************************************************************************
 * IEntry::_ContentGetBasicData
 ******************************************************************************/
inline const void* IMetadata::IEntry::_ContentGetBasicData(ContentSP& sp,
                                                           MINT index,
                                                           MINT32 type) const {
  if (!sp)
    return nullptr;  // nullptr, can't query

  TRACE_FUNC("ContentSP(%p, ref %d), index %d", sp.get(), (int)sp.use_count(),
            (int)index);

  return sp->getBasicData(index, type);
}

/******************************************************************************
 * IEntry::_ContentGetIMetadata
 ******************************************************************************/
inline IMetadata::StorageSP IMetadata::IEntry::_ContentGetIMetadata(
    ContentSP& sp,
    MINT index,
    MINT32 type) const {
  if (!sp)
    return nullptr;  // nullptr, can't query

  TRACE_FUNC("ContentSP(%p, ref %d), index %d", sp.get(), (int)sp.use_count(),
            (int)index);

  return sp->getMetadata(index, type);
}
/******************************************************************************
 * IEntry::_ContentGetMemory
 ******************************************************************************/
inline IMetadata::BasicDataSP IMetadata::IEntry::_ContentGetMemory(
    ContentSP& sp,
    MINT index,
    MINT32 type) const {
  if (!sp)
    return nullptr;  // nullptr, can't query

  TRACE_FUNC("ContentSP(%p, ref %d), index %d", sp.get(), (int)sp.use_count(),
            (int)index);

  return sp->getMemory(index, type);
}

/******************************************************************************
 * IEntry::_SwitchWritable()
 *      no thread protection
 ******************************************************************************/
inline void IMetadata::IEntry::_SwitchWritable() {
  if (!mContentPtr) {  // prepare data for write
    mContentPtr = _ContentNew();
  } else if (_ContentIsReadOnly(mContentPtr)) {  // current is read only
    // When mContent is readonly,
    // it is dangerous to allow writable even if use_count() is 1
    // due to use_count() is not thread safe
    auto newPtr = _ContentClone(mContentPtr);
    // use thread_fence to avoid destructor executed before clone
    std::atomic_thread_fence(std::memory_order_release);
    mContentPtr = newPtr;
  }
}
/******************************************************************************
 * IEntry constructor /destructor
 *
 ******************************************************************************/

IMetadata::IEntry::IEntry(Tag_t tag) {
  TRACE_FUNC("%p created. tag %x", this, (int)tag);
  mTag = tag;
  mContentPtr = nullptr;
}
IMetadata::IEntry::IEntry(Tag_t tag, ContentSP contentSP) {
  TRACE_FUNC("%p created. tag %x, share content(%p, ref:%d)", this, (int)tag,
            contentSP.get(), (int)contentSP.use_count());

  if (contentSP) {
    if (!_ContentIsReadOnly(contentSP)) {
      META_LOGE_CALLSTACK(
          "NOT ReadOnly! %p created. tag %x, share content(%p, ref:%d)", this,
          (int)tag, contentSP.get(), (int)contentSP.use_count());
      // It should assert, here just workaround to switch source to read only
      // mode
      _ContentSetReadOnly(contentSP);
    }
  }

  mTag = tag;
  mContentPtr = contentSP;  // reuse same storage
}
IMetadata::IEntry::IEntry(IMetadata::IEntry const& other) {
  std::lock_guard<std::mutex> lk1(other.mLock);

  // switch source to read only mode
  _ContentSetReadOnly(other.mContentPtr);

  // share other's data
  mTag = other.mTag;
  mContentPtr = other.mContentPtr;

  TRACE_FUNC("%p created. tag %x, share content(%p, ref:%d)", this, (int)mTag,
            mContentPtr.get(), (int)mContentPtr.use_count());
}

IMetadata::IEntry::~IEntry() {
  TRACE_FUNC("%p destructor", this);
}

/******************************************************************************
 * IEntry assign operation
 ******************************************************************************/
IMetadata::IEntry& IMetadata::IEntry::operator=(
    IMetadata::IEntry const& other) {
  if (this != &other) {
    {  // LOCK PROTECTION BEGIN
      std::lock(mLock, other.mLock);
      std::lock_guard<std::mutex> lk1(mLock, std::adopt_lock);
      std::lock_guard<std::mutex> lk2(other.mLock, std::adopt_lock);

      // switch source to read only mode
      _ContentSetReadOnly(other.mContentPtr);

      // share other's data
      mTag = other.mTag;
      mContentPtr = other.mContentPtr;

      TRACE_FUNC("%p created. tag %x, share content(%p, ref:%d)", this,
                (int)mTag, mContentPtr.get(), (int)mContentPtr.use_count());
    }  // LOCK PROTECTION END
  }

  return *this;
}
/******************************************************************************
 * IEntry  tag()
 ******************************************************************************/
IMetadata::Tag_t IMetadata::IEntry::tag() const {
  return mTag;
}

/******************************************************************************
 * IEntry  type()
 ******************************************************************************/
MINT32 IMetadata::IEntry::type() const {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);
    return _ContentType(mContentPtr);
  }  // LOCK PROTECT END
}

/******************************************************************************
 * IEntry   isEmpty()
 ******************************************************************************/
MBOOL IMetadata::IEntry::isEmpty() const {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);
    return _ContentCount(mContentPtr) == 0;
  }  // LOCK PROTECT END
}

/******************************************************************************
 * IEntry   count()
 ******************************************************************************/
MUINT IMetadata::IEntry::count() const {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);
    return _ContentCount(mContentPtr);
  }  // LOCK PROTECT END
}

/******************************************************************************
 * IEntry   clear()
 ******************************************************************************/
MVOID IMetadata::IEntry::clear() {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);
    if (mContentPtr) {  // Only need take care if data exists
      if (_ContentIsReadOnly(mContentPtr))  // read only just release ref
        mContentPtr = nullptr;
      else
        _ContentClear(mContentPtr);  // free content
    }
  }  // LOCK PROTECT END
}
/******************************************************************************
 * IEntry removeAt(MUINT index)
 ******************************************************************************/
MERROR IMetadata::IEntry::removeAt(MUINT index) {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    if (mContentPtr) {
      _SwitchWritable();

      // remove index
      if (_ContentRemove(mContentPtr, index))
        return METADATA_OK;
    }
    return METADATA_FAIL;
  }  // LOCK PROTECT END
}
/******************************************************************************
 * IEntry data()
 *  It will switch to read only mode to share same data to multi users
 *  User should not modify the content via pointer return from this function
 *
 *  !!Dangerous API (should remove due to life cycle only bound at IEntry)
 ******************************************************************************/
const void* IMetadata::IEntry::data() const {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    if (mContentPtr) {
      _ContentSetReadOnly(mContentPtr);  // switch to read only mode
      auto type = _ContentType(mContentPtr);
      if (type < TYPE_Memory && type < TYPE_IMetadata)
        return _ContentGetBasicData(mContentPtr, 0, type);
    }
    return nullptr;
  }  // LOCK PROTECT END
}
/******************************************************************************
 * IEntry::getContentSP()
 ******************************************************************************/
IMetadata::ContentSP IMetadata::IEntry::getContentSP() const {
  {  // LOCK PROTECTION BEGIN
    std::lock_guard<std::mutex> lk1(mLock);

    _ContentSetReadOnly(mContentPtr);  // switch to read only mode
    return mContentPtr;                // it maybe nullptr
  }                                    // LOCK PROTECT END
}

/******************************************************************************
 * IEntry push_back
 ******************************************************************************/
template<typename T, typename U>
MVOID IMetadata::IEntry::push_back(T const& item, Type2Type<U> type) {
  std::lock_guard<std::mutex> lk1(mLock);

  U tmpU;
  auto typeEnum = getTypeEnum(type);
  auto *srcItem = static_cast<const void*>(&item);
  if (typeEnum <= TYPE_MDOUBLE) {  // basic type convertion for different T & U
    tmpU = static_cast<U>(item);
    srcItem = static_cast<const void*>(&tmpU);
  }

  _SwitchWritable();
  if (!_ContentUpdate(mContentPtr, -1, srcItem,
                      1, getTypeEnum(type))) {
    META_LOGE("Update error, tag %x, mContentPtr %p", (int)mTag,
              mContentPtr.get());
    IMetadata::setErrorTypeTag(mTag);
  }
}

template<typename T, typename U>
MVOID IMetadata::IEntry::push_back(T const* array, size_t size,
                                   Type2Type<U> type) {
  std::lock_guard<std::mutex> lk1(mLock);

  if (sizeof(T) != sizeof(U)) {
      META_LOGE("Update error due to array type not match len(%d) type(%d)",
              sizeof(T), getTypeEnum(type));
      return;
  }

  _SwitchWritable();
  if (!_ContentUpdate(mContentPtr, -1, (const void*)array, size,
                      getTypeEnum(type))) {
    META_LOGE("Update error, tag %x, mContentPtr %p", (int)mTag,
              mContentPtr.get());
    IMetadata::setErrorTypeTag(mTag);
  }
}

/******************************************************************************
 * IEntry replaceItemAt
 ******************************************************************************/
template<typename T, typename U>
MVOID IMetadata::IEntry::replaceItemAt(MUINT index, T const& item,
                                       Type2Type<U> type) {
  std::lock_guard<std::mutex> lk1(mLock);

  U tmpU;
  auto typeEnum = getTypeEnum(type);
  auto *srcItem = static_cast<const void*>(&item);
  if (typeEnum <= TYPE_MDOUBLE) {  // basic type convertion for different T & U
    tmpU = static_cast<U>(item);
    srcItem = static_cast<const void*>(&tmpU);
  }

  _SwitchWritable();
  if (!_ContentUpdate(mContentPtr, (MINT)index, srcItem, 1,
                      getTypeEnum(type))) {
    META_LOGE("Update error, tag %x, mContentPtr %p", (int)mTag,
              mContentPtr.get());
    IMetadata::setErrorTypeTag(mTag);
  }
}

template<typename T, typename U>
MVOID IMetadata::IEntry::replaceItemAt(MUINT index, T const* array,
                                       size_t size, Type2Type<U> type) {
  std::lock_guard<std::mutex> lk1(mLock);

  if (sizeof(T) != sizeof(U)) {
      META_LOGE("Update error due to array type not match len(%d) type(%d)",
              sizeof(T), getTypeEnum(type));
      return;
  }

  _SwitchWritable();
  if (!_ContentUpdate(mContentPtr, (MINT)index, (const void*)array, size,
                      getTypeEnum(type))) {
    META_LOGE("Update error, tag %x, mContentPtr %p", (int)mTag,
              mContentPtr.get());
    IMetadata::setErrorTypeTag(mTag);
  }
}

/******************************************************************************
 * IEntry itemAt
 ******************************************************************************/
template<typename T>
T IMetadata::IEntry::itemAt(MUINT index, Type2Type<T> type) const {
  std::lock_guard<std::mutex> lk1(mLock);
  auto p = _ContentGetBasicData(mContentPtr, (MINT)index, getTypeEnum(type));
  if (p) {
    return *static_cast<const T*>(p);
  } else {
    META_LOGE("Get data error , tag %x, mContentPtr %p", (int)mTag,
              mContentPtr.get());
    IMetadata::setErrorTypeTag(mTag);
    return T();
  }
}

template<typename T>
MBOOL IMetadata::IEntry::itemAt(MUINT index, T* array, size_t size,
                                Type2Type<T> type) const {
  std::lock_guard<std::mutex> lk1(mLock);
  auto p = _ContentGetBasicData(mContentPtr, (MINT)index, getTypeEnum(type));
  if (p) {
    auto count = _ContentCount(mContentPtr);
    if (index + size <= count) {
      memcpy(array, p, sizeof(T) * size);
      return MTRUE;
    }
  }
  META_LOGE("Get data error , tag %x, mContentPtr %p", (int)mTag,
            mContentPtr.get());
  IMetadata::setErrorTypeTag(mTag);
  return MFALSE;
}
/******************************************************************************
 * IEntry itemAt (for RawData)
 ******************************************************************************/
template<>
IMetadata::Memory IMetadata::IEntry::itemAt(MUINT index,
                             Type2Type<IMetadata::Memory> type) const {
  std::lock_guard<std::mutex> lk1(mLock);
  auto p = _ContentGetMemory(mContentPtr, (MINT)index, getTypeEnum(type));
  if (p) {
    return IMetadata::Memory(p);
  } else {
    TRACE_FUNC("data is nullptr, tag %x, mContentPtr %p", (int)mTag,
              mContentPtr.get());
    return IMetadata::Memory();
  }
}

template<>
IMetadata IMetadata::IEntry::itemAt(MUINT index,
                                    Type2Type<IMetadata> type) const {
  std::lock_guard<std::mutex> lk1(mLock);
  auto p = _ContentGetIMetadata(mContentPtr, (MINT)index, getTypeEnum(type));
  if (p) {
    return IMetadata(p);
  } else {
    TRACE_FUNC("data is nullptr, tag %x, mContentPtr %p", (int)mTag,
              mContentPtr.get());
    return IMetadata();
  }
}

/******************************************************************************
 * [Helper API]
 * IEntry::indexOf
 * Get index of target value in Entry
 ******************************************************************************/
template <typename T>
int IMetadata::IEntry::indexOf(IEntry& entry, const T& target) {
  auto count = entry.count();
  for (size_t i = 0; i < count; i++) {
    if (entry.itemAt(i, Type2Type<T>()) == target) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

#define TEMPLATE_INSTANTIATION0(T, U) \
  template MVOID IMetadata::IEntry::push_back(T const& item, Type2Type<U>);\


#define TEMPLATE_INSTANTIATION1(T) \
  template MVOID IMetadata::IEntry::push_back(T const& item, Type2Type<T>);\
  template MVOID IMetadata::IEntry::push_back(\
                            T const* array, size_t size, Type2Type<T>);\
  template MVOID IMetadata::IEntry::replaceItemAt(MUINT index, \
                            T const& item, Type2Type<T>);\
  template MVOID IMetadata::IEntry::replaceItemAt(MUINT index, \
                            T const* array, size_t size, Type2Type<T>);\
  template T IMetadata::IEntry::itemAt(MUINT index, Type2Type<T>) const;\
  template MBOOL IMetadata::IEntry::itemAt(MUINT index, \
                            T* array, size_t size, Type2Type<T>) const;\


#define TEMPLATE_INSTANTIATION2(T) \
  template int IMetadata::IEntry::indexOf(IEntry& entry, const T& target);\


// FIXME: those special case should be resolved
TEMPLATE_INSTANTIATION0(char, MUINT8);
TEMPLATE_INSTANTIATION0(bool, MUINT8);
TEMPLATE_INSTANTIATION0(MINT32, MUINT8);
TEMPLATE_INSTANTIATION0(MINT32, MINT64);
TEMPLATE_INSTANTIATION0(MINT32, MFLOAT);
TEMPLATE_INSTANTIATION0(MDOUBLE, MFLOAT);
TEMPLATE_INSTANTIATION0(bool, MINT32);
TEMPLATE_INSTANTIATION0(uint32_t, MINT32);
TEMPLATE_INSTANTIATION0(uint16_t, MINT32);
TEMPLATE_INSTANTIATION0(int64_t, MINT32);
TEMPLATE_INSTANTIATION0(uint64_t, MINT32);
TEMPLATE_INSTANTIATION0(uint64_t, MINT64);
TEMPLATE_INSTANTIATION0(unsigned int, MUINT8);
TEMPLATE_INSTANTIATION0(unsigned int, MINT64);
TEMPLATE_INSTANTIATION0(unsigned int, MFLOAT);
TEMPLATE_INSTANTIATION0(unsigned int, MDOUBLE);


//
TEMPLATE_INSTANTIATION1(MUINT8);
TEMPLATE_INSTANTIATION1(MINT32);
TEMPLATE_INSTANTIATION1(MFLOAT);
TEMPLATE_INSTANTIATION1(MINT64);
TEMPLATE_INSTANTIATION1(MDOUBLE);
TEMPLATE_INSTANTIATION1(MRational);
TEMPLATE_INSTANTIATION1(MPoint);
TEMPLATE_INSTANTIATION1(MSize);
TEMPLATE_INSTANTIATION1(MRect);
TEMPLATE_INSTANTIATION1(IMetadata::Memory);
TEMPLATE_INSTANTIATION1(IMetadata);

//
TEMPLATE_INSTANTIATION2(MUINT8);
TEMPLATE_INSTANTIATION2(MINT32);
TEMPLATE_INSTANTIATION2(MFLOAT);
TEMPLATE_INSTANTIATION2(MINT64);
TEMPLATE_INSTANTIATION2(MDOUBLE);

TEMPLATE_INSTANTIATION2(MPoint);
TEMPLATE_INSTANTIATION2(MSize);
TEMPLATE_INSTANTIATION2(MRect);
TEMPLATE_INSTANTIATION2(IMetadata::Memory);





}  // namespace NSCam
#endif  // MTMCAM_METADATA_V2
