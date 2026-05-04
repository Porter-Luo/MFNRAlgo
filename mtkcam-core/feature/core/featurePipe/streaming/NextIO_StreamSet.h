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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_STREAMSET_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_STREAMSET_H_

#include <mtkcam-core/feature/pputil/PPIO_type.h>

#include <cstdint>
#include <set>
#include <type_traits>
#include <utility>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

#pragma push_macro("_implicit")
#pragma push_macro("DO_ENUMERATE")
#pragma push_macro("TO_ENUM")
#pragma push_macro("TO_USING")
#pragma push_macro("TO_NAME")

#define _implicit
#define TO_ENUM(id, str) id,
#define TO_USING(id, str) static constexpr const ID id = ID::id;
#define TO_NAME(id, str) case id: return str;
// begin NEXTIO STREAM enum define
#define DO_ENUMERATE(parser)              \
  parser(PREVIEW,       "preview")        \
  parser(PREVIEW_EXT,   "preview_ext")    \
  parser(PREVIEW_2,     "preview_2")      \
  parser(PREVIEW_2_EXT, "preview_2_ext")  \
  parser(RECORD,        "record")         \
  parser(RECORD_EXT,    "record_ext")     \
  parser(RECORD_2,      "record_2")       \
  parser(RECORD_2_EXT,  "record_2_ext")   \
  parser(PHYSICAL,      "phy")            \
  parser(PHYSICAL_2,    "phy_2")          \
  parser(APP_DEPTH,     "app_depth")      \
  parser(ASYNC,         "async")          \
  parser(FD,            "fd")             \
  parser(FD_2,          "fd_2")           \
  parser(EARLY_VSS,     "early_vss")      \
  parser(IMG3O,         "img3o")          \
  parser(IMG3O_2,       "img3o_2")        \
// end NEXTIO STREAM enum define

class NextIO_Stream {
 private:
  enum class ID : uint32_t {
    DO_ENUMERATE(TO_ENUM)
    UNKNOWN,
  };

 private:
  static constexpr bool USE_MASK = true;

 public:
  DO_ENUMERATE(TO_USING);

  NextIO_Stream();
  _implicit NextIO_Stream(ID id);
  bool isValid() const;
  uint32_t u32() const;
  const char* c_str() const;
  operator bool() const;
  bool operator==(const NextIO_Stream& rhs) const;
  bool operator!=(const NextIO_Stream& rhs) const;
  bool operator<(const NextIO_Stream& rhs) const;

  bool isPreview() const;
  bool isRecord() const;
  bool isPhysical() const;
  bool isAsync() const;

 private:
  unsigned toMask() const;

 private:
  static bool isValid(ID id);
  static uint32_t u32(ID id);
  static unsigned toMask(ID id);
  static const char* toName(ID id) {
    switch (id) {
      DO_ENUMERATE(TO_NAME);
      case ID::UNKNOWN: return "unknown";
      default:          return "undefined";
    }
  }

 private:
  ID mID = ID::UNKNOWN;

 private:
  friend class NextIO_StreamSet;
  static constexpr std::initializer_list<ID> mAllIDs = {
    DO_ENUMERATE(TO_ENUM)
  };
};

class NextIO_StreamSet {
 public:
  using Stream_T = NextIO_Stream;

 public:
  NextIO_StreamSet();
  explicit NextIO_StreamSet(const Stream_T& stream);
  template <typename... Args>
  NextIO_StreamSet(const Stream_T& stream, Args&&... args) {
    insert(stream, std::forward<Args>(args)...);
  }

  bool empty() const;
  size_t size() const;
  void insert(const Stream_T& stream);
  template <typename... Args>
  void insert(const Stream_T& stream, Args&&... args) {
    insert(stream);
    insert(std::forward<Args>(args)...);
  }
  size_t count(const Stream_T& stream) const;
  bool has(const NextIO_StreamSet& rhs) const;

 public:
  template <typename Log>
  void print(Log& log) const {
    const char* pre = "";
    log.print("{");
    for (const auto& id : Stream_T::mAllIDs) {
      Stream_T stream(id);
      if (count(stream)) {
        log.print("%s%s", pre, stream.c_str());
        pre = ",";
      }
    }
    log.print("}");
  }

 private:
  size_t doSize() const;
  size_t doSizeO2() const;
  void doInsert(const Stream_T& stream);
  void doInsertO2(const Stream_T& stream);
  size_t doCount(const Stream_T& stream) const;
  size_t doCountO2(const Stream_T& stream) const;
  bool doHas(const NextIO_StreamSet& rhs) const;
  bool doHasO2(const NextIO_StreamSet& rhs) const;

 private:
  static constexpr bool USE_MASK = Stream_T::USE_MASK;
  std::set<Stream_T> mStreamSet;
  unsigned mStreamSetO2 = 0;
};

#pragma pop_macro("TO_NAME")
#pragma pop_macro("TO_USING")
#pragma pop_macro("TO_ENUM")
#pragma pop_macro("DO_ENUMERATE")
#pragma pop_macro("_implicit")

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_STREAMSET_H_
