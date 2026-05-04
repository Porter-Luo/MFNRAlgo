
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
/******************************************************************************
 *
 ******************************************************************************/
#define LOG_TAG "Metadata2/ItemTable"
#include <vector>
#include <mutex>
#include <memory>
#include <utility>

#include "mtkcam-interfaces/utils/debug/Backtrace.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/mtk_metadata_types.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-halif/utils/metadata_tag/1.x/mtk_metadata_tag.h"
#include "mtkcam-halif/utils/metadata_tag/1.x/mtk_private_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-custom/metadata_tag/custom_metadata_tag.h"

#ifdef MTKCAM_METADATA_V2
namespace NSCam {
constexpr static int32_t NUMBER_OF_TAG_END_IN_EACH_SET[] = {
            sizeof(MTK_CAMERA_METADATA_TAG_END_SET) / sizeof(uint32_t),
            sizeof(MTK_PRIVATE_CAMERA_METADATA_TAG_END_SET) / sizeof(uint32_t),
            sizeof(MTK_PLATFORM_METADATA_TAG_END_SET) / sizeof(uint32_t),
            sizeof(MTK_CUSTOM_CAMERA_METADATA_TAG_END_SET) / sizeof(uint32_t)};
constexpr static int32_t const* TAGS_END_SET[] = {
                                MTK_CAMERA_METADATA_TAG_END_SET,
                                MTK_PRIVATE_CAMERA_METADATA_TAG_END_SET,
                                MTK_PLATFORM_METADATA_TAG_END_SET,
                                MTK_CUSTOM_CAMERA_METADATA_TAG_END_SET};
constexpr static int32_t NUMBER_OF_SET =
                         sizeof(TAGS_END_SET) / sizeof(int32_t*);
constexpr static int32_t MAXIMUM_TABLE_QUEUE_SIZE = 80;
constexpr static int32_t MINIMUM_MEMSET_SIZE = 130;
constexpr static int32_t RESERVED_SIZE = 150;
/**
 * Structrue Of A Tag
 * For Example:
 * MTK_HDR_FEATURE_SESSION_PARAM_HDR_MODE: 8 0 0 3 0 0 0 4
 *                                         _ _____ _______
 *                                        /     |         \
 *                       tag type(vendor tag)   |          \
 *                               tag subtype (face feature) \
 *                                        tag offset (4-th tag in face feature section)
 *
 * Let T be the set, which contains all defined tag.
 * Let N be number of tag.
 * Let A be an interval [0, N).
 * Purpose of TagMap: construct a function f: T -> A where f is 1-1 and onto.
 *
 *
 * Take MTK_HDR_FEATURE_SESSION_PARAM_HDR_MODE for example:
 *
 * 1. typeArray maps type of a tag to an unique index of subtypeArray.
 *    Purpose of this mapping: Map an arbitrary subtype to an unique index of subtypeArray.
 *           First 4 digit of MTK_HDR_FEATURE_SESSION_PARAM_HDR_MODE is 8 (VENDOR TAG).
 *           16~27 digit of MTK_HDR_FEATURE_SESSION_PARAM_HDR_MODE is 3 (FACE FEATURE).
 *           1.1. typeArray[8] = X represents the start point of VENDOR TAG in subtypeArray is X.
 *           1.2. X + 3 represents the unique index of FACE FEATURE in subtypeArray.
 *
 *
 *                         tag type in typeArray
 *           _______________________/_________________________
 *           |__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|
 *                                  \
 *             ______________________\_____________________________________
 *       ..... |__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__........
 *                                  /|________|\
 *                                 /     3      \
 *     start point of tag type in subtypeArray   \
 *                                        tag subtype in subtypeArray
 *
 * 2. subtypeArray maps subtype of a tag to an unique index of A.
 *    Purpose of this map: Map an arbitrary subtype to an unique index of A.
 *           By typeArray, we can find an index in subtypeArray for the given tag.
 *           Suppose X is the position in subtypeArray;
 *           2.1. subtypeArray[X] = Y represents the start point of the featrue (FACE FEATURE) in A.
 *           2.2. Y + 4 (offset of tag) represents the unique index of given tag in A.
 *
 *                        tag subtype in subtypeArray
 *          __________________________/_____________________________________
 *     .....|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__| ....
 *                                    \
 *            _________________________\_________________________________________
 *       .... |__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|__|_...
 *                                     /|___________|\
 *                                    /       4       \
 *           start point of subtypeArray in A          \
 *                                               Given tag in A
 *
 * 3. By these two step mapping, we can map a tag to an unique index of A.
 * */
template<int32_t N>
class TagMap {
  int32_t subtypeArray[N];
  uint32_t typeArray[16];

 public:
  constexpr TagMap() {
    for (int i = 0; i < N; ++i)
      subtypeArray[i] = -1;
    for (int i = 0; i < 16; ++i)
      typeArray[i] = 0;
    for (int i = 0; i < NUMBER_OF_SET; ++i) {
      for (int j = 0; j < NUMBER_OF_TAG_END_IN_EACH_SET[i]; ++j) {
        uint32_t tag = TAGS_END_SET[i][j];
        uint32_t type = (tag >> 28) & 0xf;
        uint32_t subtype = ((tag >> 16) & 0xfff) + 1;
        if (typeArray[type] < subtype)
          typeArray[type] = subtype;
      }
    }
    for (uint32_t type = 0, accumulation = 0; type < 16; ++type) {
      uint32_t temp = typeArray[type];
      typeArray[type] = accumulation;
      accumulation += temp;
    }
    uint32_t number_of_tag = 0;
    for (int i = 0; i < NUMBER_OF_SET; ++i) {
      for (int j = 0; j < NUMBER_OF_TAG_END_IN_EACH_SET[i]; ++j) {
        uint32_t tag = TAGS_END_SET[i][j];
        uint32_t type = (tag >> 28) & 0xf;
        uint32_t subtype = (tag >> 16) & 0xfff;
        uint32_t offset = tag & 0xffff;
        subtypeArray[typeArray[type] + subtype] = number_of_tag;
        number_of_tag += offset;
      }
    }
  }

  // For debug. If error log appears, please check tags are defined correctly.
  void checkTagSetsIsValid() {
    for (int i = 0; i < NUMBER_OF_SET; ++i) {
      for (int j = 0; j < NUMBER_OF_TAG_END_IN_EACH_SET[i]; ++j) {
        uint32_t tag = TAGS_END_SET[i][j];
        uint32_t subtype = (tag >> 16) & 0xfff;
        uint32_t offset = tag & 0xffff;
        if (subtype > 255 || offset > 255) {
          META_LOGE("Tag(%x) section end is abnormal,"
                    "please check corresponding definition", tag);
        }
      }
    }
  }
  // Given an arbitrary tag, return an unique index corresponding the tag.
  inline int32_t operator[](IMetadata::Tag_t tag) const {
    return subtypeArray[typeArray[tag >> 28] + ((tag >> 16) & 0xfff)]
           + (tag & 0xffff);
  }
};

constexpr uint32_t getNumberOfTag() {
  uint32_t result = 0;
  for (int i = 0; i < NUMBER_OF_SET; ++i)
    for (int j = 0; j < NUMBER_OF_TAG_END_IN_EACH_SET[i]; ++j)
      result += (uint32_t)TAGS_END_SET[i][j] & 0xffff;
  return result;
}

constexpr size_t getNumberOfTagGroup() {
  uint32_t result = 0;
  uint32_t count[16] = {0};
  for (int i = 0; i < 16; ++i)
    count[i] = 0;
  for (int i = 0; i < NUMBER_OF_SET; ++i) {
    for (int j = 0; j < NUMBER_OF_TAG_END_IN_EACH_SET[i]; ++j) {
      uint32_t tag = TAGS_END_SET[i][j];
      uint32_t type = (tag >> 28) & 0xf;
      uint32_t subtype = ((tag >> 16) & 0xfff) +1;
      if (count[type] < subtype) count[type] = subtype;
    }
  }
  for (int i = 0; i < 16; ++i)
    result += count[i];
  return result;
}

// A mapping function, which maps an arbitrary tag to an unique index.
constexpr static TagMap<getNumberOfTagGroup()> tagMap;

// number of defined tag.
constexpr static uint32_t NUMBER_OF_TAGS = getNumberOfTag();

// Given an arbitrary tag, return an unique index corresponding the tag.
inline uint32_t mapTagToIndex(IMetadata::Tag_t tag) {
  return tagMap[tag];
}

inline int16_t*
IMetadata::Storage::ItemTable::TableAllocator::getTable
(std::unique_ptr<std::vector<IMetadata::Storage::Item>>& pItemTable) {
  int16_t* p = nullptr;
  int key = IndexRecordQueues[0].size() > IndexRecordQueues[1].size() ? 0 : 1;

  // query the Locks alternatively until get lock.
  while (Locks[key].exchange(true, std::memory_order_acquire))
    key = (key + 1) & 1;

  if (__builtin_expect(!IndexRecordQueues[key].empty(), 1)) {
    p = IndexRecordQueues[key].back();
    IndexRecordQueues[key].pop_back();
    pItemTable = std::move(ItemTableQueues[key].back());
    ItemTableQueues[key].pop_back();
  }

  // release the lock
  Locks[key].store(false, std::memory_order_release);

  if (__builtin_expect(!p, 0)) {
    p = reinterpret_cast<int16_t*>(malloc(sizeof(int16_t)*NUMBER_OF_TAGS));
    if (__builtin_expect(p != nullptr, 1)) {
      memset(p, 0xff, sizeof(int16_t)*NUMBER_OF_TAGS);
    }
    pItemTable = std::make_unique<std::vector<Item>>();
    pItemTable->reserve(RESERVED_SIZE);
  }
  return p;
}

inline void
IMetadata::Storage::ItemTable::TableAllocator::returnTable(int16_t* p,
std::unique_ptr<std::vector<IMetadata::Storage::Item>>& pItemTable) {
  int key = IndexRecordQueues[0].size() > IndexRecordQueues[1].size() ? 1 : 0;

  // query the Locks alternatively until get lock.
  while (Locks[key].exchange(true, std::memory_order_acquire))
    key = (key + 1) & 1;

  if (__builtin_expect(IndexRecordQueues[key].size() <
                       MAXIMUM_TABLE_QUEUE_SIZE, 1)) {
    IndexRecordQueues[key].emplace_back(p);
    ItemTableQueues[key].emplace_back(std::move(pItemTable));
    p = nullptr;
  }

  // release the lock
  Locks[key].store(false, std::memory_order_release);

  if (p) free(p);
}

IMetadata::Storage::ItemTable::ItemTable() {
  mIndexRecord = sBufferQueue.getTable(pItemTable);
  swap(mItemTable, *pItemTable);
}

/**
 * Set all element in mIndexRecord to default value (-1)
 * and recycle it by tableAllocator.
*/
IMetadata::Storage::ItemTable::~ItemTable() {
  // set mIndexRecord to default value that is -1
  // and return it to TableAllocator.
  if (__builtin_expect(mItemTable.size() <= MINIMUM_MEMSET_SIZE, 1)) {
    for (auto& item : mItemTable)
      mIndexRecord[mapTagToIndex(item.tag)] = -1;
  } else {
    memset(mIndexRecord, 0xff, sizeof(int16_t)*NUMBER_OF_TAGS);
  }
  mItemTable.clear();
  swap(mItemTable, *pItemTable);
  sBufferQueue.returnTable(mIndexRecord, pItemTable);
}

void IMetadata::Storage::ItemTable::operator=(ItemTable& other) {
  mItemTable = other.mItemTable;
  memcpy(mIndexRecord, other.mIndexRecord, NUMBER_OF_TAGS*sizeof(int16_t));
}

// Flush all tag and contentSP in mItemTable.
void IMetadata::Storage::ItemTable::clear() {
  if (__builtin_expect(mItemTable.size() <= MINIMUM_MEMSET_SIZE, 1)) {
    for (auto& item : mItemTable)
      mIndexRecord[mapTagToIndex(item.tag)] = -1;
  } else {
    memset(mIndexRecord, 0xff, sizeof(int16_t)*NUMBER_OF_TAGS);
  }
  mItemTable.clear();
}

bool IMetadata::Storage::ItemTable::remove(Tag_t tag) {
  uint32_t index = mapTagToIndex(tag);
  int16_t real_index = mIndexRecord[index];
  if (real_index == -1) return false;

  if (tag != mItemTable.back().tag) {
    uint32_t last_tag = mItemTable.back().tag;
    std::swap(mItemTable[real_index], mItemTable.back());
    mIndexRecord[mapTagToIndex(last_tag)] = real_index;
  }
  mIndexRecord[index] = -1;
  mItemTable.pop_back();

  return true;
}

// Return the tag position in mItemTable. If not exist, return -1;
int16_t IMetadata::Storage::ItemTable::getIndexByTag(Tag_t tag) {
  return mIndexRecord[mapTagToIndex(tag)];
}

void
IMetadata::Storage::ItemTable::update(Tag_t tag, const ContentSP& contentSP) {
  uint32_t index = mapTagToIndex(tag);
  int16_t realIndex = mIndexRecord[index];
  if (realIndex == -1) {
    mIndexRecord[index] = mItemTable.size();
    mItemTable.push_back({tag, contentSP});
  } else {
    mItemTable[realIndex].contentSP = contentSP;
  }
}

void
IMetadata::Storage::ItemTable::update(const IMetadata::Storage::Item& item) {
    uint32_t index = mapTagToIndex(item.tag);
    int16_t realIndex = mIndexRecord[index];
    if (realIndex == -1) {
        mIndexRecord[index] = mItemTable.size();
        mItemTable.emplace_back(item);
    } else {
        mItemTable[realIndex].contentSP = item.contentSP;
    }
}
}  // namespace NSCam
#endif  // MTMCAM_METADATA_V2
