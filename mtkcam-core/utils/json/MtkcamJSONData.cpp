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
/* MediaTek Inc. (C) 2020. All rights reserved.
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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "MtkcamJSONData"

#if !defined(UT_MODE) || (0 == UT_MODE)
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#define CAM_ULOG_MODULE_ID MOD_PHASED_OUT
CAM_ULOG_DECLARE_MODULE_ID(CAM_ULOG_MODULE_ID);
#endif

#include <limits.h>
#include <assert.h>
#include <mtkcam-interfaces/utils/json/MtkcamJSONData.h>

#include <algorithm>  // For std::copy
#include <cstddef>    // For std::ptrdiff_t
#include <initializer_list>
#include <iomanip>
#include <iterator>  // For std::forward_iterator_tag
#include <sstream>
#include <string>
#include <type_traits>  // For std::is_same
#include <unordered_map>
#include <utility>
#include <vector>

#if defined(__func__)
#undef __func__
#endif
#define __func__ __FUNCTION__

#if !defined(UT_MODE) || (0 == UT_MODE)

#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("[%s](%s:%d)" fmt, __func__, __FILE__, __LINE__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("[%s]%s:%d)" fmt, __func__, __FILE__, __LINE__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)
#define MY_ASSERT(cond, fmt, arg...) \
  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_PHASED_OUT, cond, fmt, ##arg)

#else

#define LOG_ENABLED (true)
#define MY_LOGD(fmt, arg...)                                           \
  do {                                                                 \
    if (LOG_ENABLED)                                                   \
      printf("[D][%s](%s:%d)" fmt "\n", __PRETTY_FUNCTION__, __FILE__, \
             __LINE__, ##arg);                                         \
  } while (0)
#define MY_LOGI(fmt, arg...)                                                 \
  printf("[I][%s](%s:%d)" fmt "\n", __PRETTY_FUNCTION__, __FILE__, __LINE__, \
         ##arg)
#define MY_LOGW(fmt, arg...) \
  printf("[W][%s] WRN(%5d):" fmt "\n", __PRETTY_FUNCTION__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...)                                               \
  printf("[E][%s] %s ERROR(%5d):" fmt "\n", __PRETTY_FUNCTION__, __FILE__, \
         __LINE__, ##arg)

#define MY_ASSERT(cond, fmt, arg...) \
  do {                               \
    if (!(cond)) {                   \
      MY_LOGE(fmt, ##arg);           \
      abort();                       \
    }                                \
  } while (0)
#endif

#define MY_LOGV_IF(cond, arg...) \
  do {                           \
    if (cond) {                  \
      MY_LOGV(arg);              \
    }                            \
  } while (0)

#define MY_LOGD_IF(cond, arg...) \
  do {                           \
    if (cond) {                  \
      MY_LOGD(arg);              \
    }                            \
  } while (0)
#define MY_LOGI_IF(cond, arg...) \
  do {                           \
    if (cond) {                  \
      MY_LOGI(arg);              \
    }                            \
  } while (0)
#define MY_LOGW_IF(cond, arg...) \
  do {                           \
    if (cond) {                  \
      MY_LOGW(arg);              \
    }                            \
  } while (0)
#define MY_LOGE_IF(cond, arg...) \
  do {                           \
    if (cond) {                  \
      MY_LOGE(arg);              \
    }                            \
  } while (0)

const char* VALUE_TYPE_NAMES[] = {
    "Empty", "Object",  "String", "Integer", "Unsigned Integer",
    "Float", "Boolean", "MSize",  "Array",   "Objects"};

// MtkcamJSONData::MtkcamJSONValue
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue() { intVal = nullptr; }

MtkcamJSONData::MtkcamJSONValue::~MtkcamJSONValue() {
  destroy(VALUE_TYPE_INTEGER);
}

MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(VALUE_TYPE type) {
  intVal = nullptr;
  __resetToType(type);
}

MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(const MtkcamJSONData& data) {
  intVal = nullptr;
  *this = data;
}

MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    const MtkcamJSONData& data) {
  switch (data.valueType()) {
    case VALUE_TYPE_OBJECT:
      object = new array_t(data.value().object->size());
      *object = *data.value().object;
      break;
    case VALUE_TYPE_STRING:
      string = new std::string(*data.value().string);
      break;
    case VALUE_TYPE_INTEGER:
      intVal = new int(*data.value().intVal);
      break;
    case VALUE_TYPE_UNSIGNED_INTEGER:
      uintVal = new unsigned int();
      *uintVal = *data.value().uintVal;
      break;
    case VALUE_TYPE_FLOAT:
      floatVal = new float(*data.value().floatVal);
      break;
    case VALUE_TYPE_BOOLEAN:
      boolean = new bool(*data.value().boolean);
      break;
    case VALUE_TYPE_MSIZE:
      msize = new NSCam::MSize(*data.value().msize);
      break;
    case VALUE_TYPE_ARRAY:
      array =
          new array_t(data.value().array->begin(), data.value().array->end());
      break;
    case VALUE_TYPE_EMPTY:
    default:
      break;
  }
  return *this;
}
MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    MtkcamJSONData&& data) {
  intVal = data.value().intVal;
  data.resetAfterMove();
  return *this;
}
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(const char* s) {
  if (s) {
    string = new std::string(s);
  } else {
    string = new std::string("");
  }
}
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(const std::string& s) {
  string = new std::string(s);
}
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(std::string&& s) {
  string = new std::string(std::move(s));
}
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(const int n) {
  intVal = new int(n);
}
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(const unsigned int u) {
  uintVal = new unsigned int();
  *uintVal = u;
}
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(const float f) {
  floatVal = new float(f);
}
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(const double f) {
  floatVal = new float(f);
}
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(const bool b) {
  boolean = new bool(b);
}
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(const NSCam::MSize& s) {
  msize = new NSCam::MSize(s);
}
MtkcamJSONData::MtkcamJSONValue::MtkcamJSONValue(const NSCam::MSize&& s) {
  msize = new NSCam::MSize(std::move(s));
}

MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    const char* s) {
  if (s) {
    string = new std::string(s);
  } else {
    string = new std::string("");
  }

  return *this;
}
MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    const std::string& s) {
  string = new std::string(s);
  return *this;
}
MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    std::string&& s) {
  string = new std::string(std::move(s));
  return *this;
}
MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    const int n) {
  intVal = new int(n);
  return *this;
}
MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    const unsigned int u) {
  uintVal = new unsigned int();
  *uintVal = u;
  return *this;
}
MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    const float f) {
  floatVal = new float(f);
  return *this;
}
MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    const double f) {
  floatVal = new float(f);
  return *this;
}
MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    const bool b) {
  boolean = new bool(b);
  return *this;
}
MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    const NSCam::MSize& s) {
  msize = new NSCam::MSize(s);
  return *this;
}
MtkcamJSONData::MtkcamJSONValue& MtkcamJSONData::MtkcamJSONValue::operator=(
    const NSCam::MSize&& s) {
  msize = new NSCam::MSize(std::move(s));
  return *this;
}

void MtkcamJSONData::MtkcamJSONValue::__resetToType(VALUE_TYPE type) {
  MY_ASSERT(intVal == nullptr, "Need to release memory before calling reset");

  switch (type) {
    case VALUE_TYPE_OBJECT:
      object = new array_t();
      break;
    case VALUE_TYPE_STRING:
      string = new std::string("");
      break;
    case VALUE_TYPE_INTEGER:
      intVal = new int(0);
      break;
    case VALUE_TYPE_UNSIGNED_INTEGER:
      uintVal = new unsigned int();
      break;
    case VALUE_TYPE_FLOAT:
      floatVal = new float(0.0f);
      break;
    case VALUE_TYPE_BOOLEAN:
      boolean = new bool(false);
      break;
    case VALUE_TYPE_MSIZE:
      msize = new NSCam::MSize();
      break;
    case VALUE_TYPE_ARRAY:
      array = new array_t();
      break;
    case VALUE_TYPE_EMPTY:
    default:
      break;
  }
}

void MtkcamJSONData::MtkcamJSONValue::destroy(VALUE_TYPE type) {
  if (intVal == nullptr) {
    return;
  }

  if (VALUE_TYPE_OBJECT == type) {
    object->clear();          // set capacity to 0
    object->shrink_to_fit();  // release memory
    delete object;
  } else if (VALUE_TYPE_STRING == type) {
    delete string;
  } else if (VALUE_TYPE_INTEGER == type) {
    delete intVal;
  } else if (VALUE_TYPE_UNSIGNED_INTEGER == type) {
    delete uintVal;
  } else if (VALUE_TYPE_FLOAT == type) {
    delete floatVal;
  } else if (VALUE_TYPE_BOOLEAN == type) {
    delete boolean;
  } else if (VALUE_TYPE_MSIZE == type) {
    delete msize;
  } else if (VALUE_TYPE_ARRAY == type) {
    array->clear();          // set capacity to 0
    array->shrink_to_fit();  // release memory
    delete array;
  }

  intVal = nullptr;
}
// MtkcamJSONData
MtkcamJSONData::MtkcamJSONData() {}

MtkcamJSONData::~MtkcamJSONData() { __value.destroy(__valueType); }

auto MtkcamJSONData::key() const -> const KEY_T& { return __key; }

auto MtkcamJSONData::value() const -> const MtkcamJSONData::MtkcamJSONValue& {
  return __value;
}

auto MtkcamJSONData::valueType() const -> VALUE_TYPE { return __valueType; }

auto MtkcamJSONData::valueTypeName() const -> const char* {
  return VALUE_TYPE_NAMES[static_cast<size_t>(__valueType)];
}

auto MtkcamJSONData::setKeyAndValue(const std::string& k,
                                    const MtkcamJSONData* data) -> void {
  __key = k;
  if (data) {
    __valueType = data->valueType();
    __value = *data;
    __rebuildObjMap();
  }
}

auto MtkcamJSONData::setKeyAndValue(const std::string& k,
                                    const MtkcamJSONData& data) -> void {
  __key = k;
  __valueType = data.valueType();
  __value = data;
  __rebuildObjMap();
}

auto MtkcamJSONData::setKeyAndValue(const std::string& k, MtkcamJSONData&& data)
    -> void {
  __key = k;
  __valueType = data.valueType();
  __value = std::move(data);
  __rebuildObjMap();
}

auto MtkcamJSONData::resetAfterMove() -> void {
  // it's a enum, just pick one to set to null
  __value.intVal = nullptr;
  // Set to empty, so that destroy won't delete twice
  __valueType = VALUE_TYPE_EMPTY;
  // Clear key map
  __objMap.clear();
}

auto MtkcamJSONData::reserve(size_t size) -> void {
  if (isArray()) {
    if (__value.array->capacity() < size) {
      __value.array->reserve(size);
    }
  } else if (isObject()) {
    if (__value.object->capacity() < size) {
      __value.object->reserve(size);
    }
  } else {
    MY_LOGI("reverve is only for array & object type");
  }
}

auto MtkcamJSONData::resize(size_t size) -> void {
  if (isArray()) {
    if (__value.array->capacity() < size) {
      __value.array->resize(size);
    }
  } else if (isObject()) {
    if (__value.object->capacity() < size) {
      __value.object->resize(size);
    }
  } else {
    MY_LOGI("reverve is only for array & object type");
  }
}

MtkcamJSONData::MtkcamJSONData(const MtkcamJSONData& rhs)
    : __key(rhs.key()), __valueType(rhs.valueType()) {
  if (isObject()) {
    __value = *rhs.value().object;
    __rebuildObjMap();
  } else if (isString()) {
    __value = *rhs.value().string;
  } else if (isInteger()) {
    __value = *rhs.value().intVal;
  } else if (isUnsignedInteger()) {
    __value = *rhs.value().uintVal;
  } else if (isFloat()) {
    __value = *rhs.value().floatVal;
  } else if (isBoolean()) {
    __value = *rhs.value().boolean;
  } else if (isMSize()) {
    __value = *rhs.value().msize;
  } else if (isArray()) {
    __value = *rhs.value().array;
  }
}

MtkcamJSONData::MtkcamJSONData(MtkcamJSONData&& rhs)
    : __key(std::move(rhs.key())), __valueType(rhs.valueType()) {
  // it's a enum, just pick one pointer to assign
  __value.intVal = rhs.value().intVal;
  __objMap = std::move(rhs.__objMap);

  // Reset the value type to prevent release twice
  rhs.resetAfterMove();
}

MtkcamJSONData::MtkcamJSONData(VALUE_TYPE type) {
  __valueType = type;
  __value.__resetToType(type);
}

MtkcamJSONData::MtkcamJSONData(const char* s) {
  __valueType = VALUE_TYPE_STRING;
  __value.string = new std::string((s)?s:"");
}

MtkcamJSONData::MtkcamJSONData(const std::string& s) {
  __valueType = VALUE_TYPE_STRING;
  __value.string = new std::string(s);
}

MtkcamJSONData::MtkcamJSONData(std::string&& s) {
  __valueType = VALUE_TYPE_STRING;
  __value.string = new std::string(std::move(s));
}

MtkcamJSONData::MtkcamJSONData(const int n) {
  __valueType = VALUE_TYPE_INTEGER;
  __value.intVal = new int(n);
}

MtkcamJSONData::MtkcamJSONData(const unsigned int u) {
  __valueType = VALUE_TYPE_UNSIGNED_INTEGER;
  __value.uintVal = new unsigned int();
  *__value.uintVal = u;
}

MtkcamJSONData::MtkcamJSONData(const float f) {
  __valueType = VALUE_TYPE_FLOAT;
  __value.floatVal = new float(f);
}

MtkcamJSONData::MtkcamJSONData(const double f) {
  __valueType = VALUE_TYPE_FLOAT;
  __value.floatVal = new float(static_cast<float>(f));
}

MtkcamJSONData::MtkcamJSONData(const bool b) {
  __value = MtkcamJSONData::MtkcamJSONValue(b);
  __valueType = VALUE_TYPE_BOOLEAN;
}

MtkcamJSONData::MtkcamJSONData(const NSCam::MSize& s) {
  __valueType = VALUE_TYPE_MSIZE;
  __value.msize = new NSCam::MSize(s);
}

MtkcamJSONData::MtkcamJSONData(const NSCam::MSize&& s) {
  __valueType = VALUE_TYPE_MSIZE;
  __value.msize = new NSCam::MSize(std::move(s));
}

void MtkcamJSONData::resetToType(VALUE_TYPE type) {
  if (!isEmpty()) {
    __value.destroy(__valueType);
  }

  if (isObject()) {
    __objMap.clear();
  }

  __valueType = type;
  __value.__resetToType(type);
}

// Construct by {{"Key1", value1}, {"Key2", value2}}
MtkcamJSONData::MtkcamJSONData(std::initializer_list<MtkcamJSONData> objs) {
  if (objs.size() == 0) {
    return;
  }

  bool isObjList = true;
  bool isValArray = true;
  for (auto& v : objs) {
    if (v.key().length() == 0) {
      isObjList = false;
    } else {
      isValArray = false;
    }
  }

  __value.destroy(__valueType);
  __resetObjs();

  if (isValArray) {
    resetToType(VALUE_TYPE_ARRAY);
    __value.array->insert(__value.array->end(), objs.begin(), objs.end());
  } else if (isObjList) {
    resetToType(VALUE_TYPE_OBJECT);

    for (const auto& v : objs) {
      __value.object->push_back(v);
      __objMap.emplace(v.key(), &__value.object->back());
    }
  } else {
    MY_LOGE("The vector is contains part of object and values");
  }
}

MtkcamJSONData& MtkcamJSONData::operator+=(MtkcamJSONData&& rhs) {
  // += can be valid for those sitsuations:
  // 1. Add an object to obj list
  //      e.g. MtkcamJSONData objs("A", 1);
  //           objs += MtkcamJSONData("B", 2);
  //           Result: objs = {"A":1, "B":2}
  // 2. Add an element to array, e.g.
  //      e.g MtkcamJSONData ints(vector<int>{1, 2, 3}); ints += 4;
  //          Result: ints = {1, 2, 3, 4};
  // 3. Add new value to current value
  //      e.g. MtkcamJSONData v(3); v += 4;
  //           Result: v is 7

  KEY_T key = rhs.key();
  if (key.length() > 0) {
    // This means the rhs is an key-valued object,
    // it can only add to a object, an array or an empty value
    MY_ASSERT(isEmpty() || isObject(),
              "Previous value type is %s, if you want to add an object,"
              " please init by: VALUE_TYPE_OBJECT or VALUE_TYPE_EMPTY",
              valueTypeName());

    if (isEmpty()) {
      // Add rhs to object list
      resetToType(VALUE_TYPE_OBJECT);
    }

    auto it = __objMap.find(key);
    if (it == __objMap.end()) {
      __value.object->push_back(std::move(rhs));
      __objMap.emplace(key, &__value.object->back());
    } else {
      *(it->second) = std::move(rhs);
    }
  } else if (isEmpty()) {
    *this = std::move(rhs);
  } else if (isArray()) {
    __value.array->push_back(std::move(rhs));
  } else if (__valueType == rhs.__valueType) {
    MY_ASSERT(!isObject(), "An object must have key: \"%s\"",
              rhs.to_string().c_str());

    if (isString()) {
      *__value.string += *rhs.__value.string;
    } else if (isInteger()) {
      *__value.intVal += *rhs.__value.intVal;
    } else if (isUnsignedInteger()) {
      *__value.uintVal += *rhs.__value.uintVal;
    } else if (isFloat()) {
      *__value.floatVal += *rhs.__value.floatVal;
    } else if (isMSize()) {
      __value.msize->w += rhs.__value.msize->w;
      __value.msize->h += rhs.__value.msize->h;
    } else {
      MY_LOGW("Invalid operation to add %s to %s", rhs.valueTypeName(),
              valueTypeName());
    }
  }

  rhs.resetAfterMove();
  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator+=(const MtkcamJSONData& rhs) {
  // += can be valid for those sitsuations:
  // 1. Add an object to obj list
  //      e.g. MtkcamJSONData objs("A", 1);
  //           objs += MtkcamJSONData("B", 2);
  //           Result: objs = {"A":1, "B":2}
  // 2. Add an element to array, e.g.
  //      e.g MtkcamJSONData ints(vector<int>{1, 2, 3}); ints += 4;
  //          Result: ints = {1, 2, 3, 4};
  // 3. Add new value to current value
  //      e.g. MtkcamJSONData v(3); v += 4;
  //           Result: v is 7

  KEY_T key = rhs.key();
  if (key.length() > 0) {
    MY_ASSERT(isEmpty() || isObject() || isArray(),
              "Previous value type is %s, if you want to add an object,"
              " please init by: MtkcamJSONData(VALUE_TYPE_OBJECT)",
              valueTypeName());

    MY_ASSERT(!isArray(), "Cannot add an object with key to an array");

    if (isEmpty()) {
      // Add rhs to object list
      resetToType(VALUE_TYPE_OBJECT);
    }

    auto it = __objMap.find(key);
    if (it == __objMap.end()) {
      __value.object->push_back(rhs);
      __objMap.emplace(key, &__value.object->back());
    } else {
      *(it->second) = rhs;
    }
  } else if (isEmpty()) {
    *this = rhs;
  } else if (isArray()) {
    __value.array->push_back(rhs);
  } else if (__valueType == rhs.__valueType) {
    MY_ASSERT(!isObject(), "An object must have key");

    if (isString()) {
      *__value.string += *rhs.__value.string;
    } else if (isInteger()) {
      *__value.intVal += *rhs.__value.intVal;
    } else if (isUnsignedInteger()) {
      *__value.uintVal += *rhs.__value.uintVal;
    } else if (isFloat()) {
      *__value.floatVal += *rhs.__value.floatVal;
    } else if (isMSize()) {
      __value.msize->w += rhs.__value.msize->w;
      __value.msize->h += rhs.__value.msize->h;
    } else {
      MY_LOGW("Invalid operation to add %s to %s", rhs.valueTypeName(),
              valueTypeName());
    }
  }
  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator+=(const int n) {
  // += can be valid for those sitsuations:
  // 1. Add an element to array, e.g.
  //      e.g MtkcamJSONData ints(vector<int>{1, 2, 3}); ints += 4;
  //          Result: ints = {1, 2, 3, 4};
  // 2. Add new value to current value
  //      e.g. MtkcamJSONData v(3); v += 4;
  //           Result: v is 7
  if (isEmpty()) {
    *this = n;
  } else if (isArray()) {
    MtkcamJSONData data(n);
    __value.array->push_back(std::move(data));
    data.resetAfterMove();
  } else if (isString()) {
    *__value.string += std::to_string(n);
  } else if (isInteger()) {
    *__value.intVal += n;
  } else if (isUnsignedInteger()) {
    *__value.uintVal += n;
  } else if (isFloat()) {
    *__value.floatVal += n;
  } else if (isMSize()) {
    __value.msize->w += n;
    __value.msize->h += n;
  } else {
    MY_LOGW("Invalid operation to add int to %s", valueTypeName());
  }

  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator+=(const unsigned int n) {
  // += can be valid for those sitsuations:
  // 1. Add an element to array, e.g.
  //      e.g MtkcamJSONData ints(vector<int>{1, 2, 3}); ints += 4;
  //          Result: ints = {1, 2, 3, 4};
  // 2. Add new value to current value
  //      e.g. MtkcamJSONData v(3); v += 4;
  //           Result: v is 7
  if (isEmpty()) {
    *this = n;
  } else if (isArray()) {
    MtkcamJSONData data(n);
    __value.array->push_back(std::move(data));
    data.resetAfterMove();
  } else if (isString()) {
    *__value.string += std::to_string(n);
  } else if (isInteger()) {
    *__value.intVal += n;
  } else if (isUnsignedInteger()) {
    *__value.uintVal += n;
  } else if (isFloat()) {
    *__value.floatVal += n;
  } else if (isMSize()) {
    __value.msize->w += n;
    __value.msize->h += n;
  } else {
    MY_LOGW("Invalid operation to add unsigned int to %s", valueTypeName());
  }

  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator+=(const float f) {
  // += can be valid for those sitsuations:
  // 1. Add an element to array, e.g.
  //      e.g MtkcamJSONData ints(vector<int>{1, 2, 3}); ints += 4;
  //          Result: ints = {1, 2, 3, 4};
  // 2. Add new value to current value
  //      e.g. MtkcamJSONData v(3); v += 4;
  //           Result: v is 7
  if (isEmpty()) {
    *this = f;
  } else if (isArray()) {
    MtkcamJSONData data(f);
    __value.array->push_back(std::move(data));
    data.resetAfterMove();
  } else if (isString()) {
    *__value.string += std::to_string(f);
  } else if (isInteger()) {
    *__value.intVal += static_cast<int>(f);
  } else if (isUnsignedInteger()) {
    *__value.uintVal += static_cast<unsigned int>(f);
  } else if (isFloat()) {
    *__value.floatVal += f;
  } else if (isMSize()) {
    __value.msize->w += static_cast<int>(f);
    __value.msize->h += static_cast<int>(f);
  } else {
    MY_LOGW("Invalid operation to add float to %s", valueTypeName());
  }

  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator+=(const std::string& s) {
  // += can be valid for those sitsuations:
  // 1. Add an element to array, e.g.
  //      e.g MtkcamJSONData ints(vector<int>{1, 2, 3}); ints += 4;
  //          Result: ints = {1, 2, 3, 4};
  // 2. Add new value to current value
  //      e.g. MtkcamJSONData v(3); v += 4;
  //           Result: v is 7
  if (isEmpty()) {
    *this = s;
  } else if (isArray()) {
    MtkcamJSONData data(s);
    __value.array->push_back(std::move(data));
    data.resetAfterMove();
  } else if (isString()) {
    *__value.string += s;
  } else if (isInteger()) {
    *__value.intVal += atoi(s.c_str());
  } else if (isUnsignedInteger()) {
    *__value.uintVal += atoi(s.c_str());
  } else if (isFloat()) {
    *__value.floatVal += atof(s.c_str());
  } else if (isMSize()) {
    auto n = atoi(s.c_str());
    __value.msize->w += n;
    __value.msize->h += n;
  } else {
    MY_LOGW("Invalid operation to add string to %s", valueTypeName());
  }

  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator=(const MtkcamJSONData& rhs) {
  // If this is not an keyed object, replace by rhs
  // Otherwise it should add to current object an child value
  if (__key.length() == 0 ||      // current object has no key
      rhs.key().length() == 0) {  // current object has key, so replace value
    if (__key.length() == 0) {
      __key = rhs.key();
    }
    __value.destroy(__valueType);

    // Reset to other types
    __valueType = rhs.valueType();
    __value = rhs;
    if (isObject()) {
      __rebuildObjMap();
    }
  } else {
    // Add rhs as child, so this must be an object
    if (!isObject()) {
      MY_LOGI("Previous type is %s, will change/reset to %s", valueTypeName(),
              rhs.valueTypeName());
      __value.destroy(__valueType);
      resetToType(VALUE_TYPE_OBJECT);
    }

    __value.object->push_back(rhs);
    __objMap.emplace(rhs.key(), &__value.object->back());
  }

  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator=(MtkcamJSONData&& rhs) {
  // If this is not an keyed object, replace by rhs
  // Otherwise it should add to current object an child value
  if (__key.length() == 0 ||      // current object has no key
      rhs.key().length() == 0) {  // current object has key, so replace value
    if (__key.length() == 0) {
      __key = rhs.key();
    }
    __value.destroy(__valueType);

    // Reset to other types
    __valueType = rhs.valueType();
    __value = std::move(rhs);
    if (isObject()) {
      __rebuildObjMap();
    }
  } else {
    // Add rhs as child, so this must be an object
    if (!isObject()) {
      MY_LOGI("Previous type is %s, will change/reset to %s", valueTypeName(),
              rhs.valueTypeName());
      __value.destroy(__valueType);
      resetToType(VALUE_TYPE_OBJECT);
    }

    __value.object->push_back(std::move(rhs));
    __objMap.emplace(__value.object->back().key(), &__value.object->back());
  }

  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator=(const char* str) {
  if (str) {
    if (__valueType == VALUE_TYPE_STRING) {
      *__value.string = std::string(str);
    } else {
      __value.destroy(__valueType);
      __value.string = new std::string(str);
    }

    __valueType = VALUE_TYPE_STRING;
  }

  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator=(const std::string& s) {
  if (__valueType == VALUE_TYPE_STRING) {
    *__value.string = s;
  } else {
    __value.destroy(__valueType);
    __value.string = new std::string(s);
  }

  __valueType = VALUE_TYPE_STRING;
  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator=(const int& n) {
  if (__valueType == VALUE_TYPE_INTEGER) {
    *__value.intVal = n;
  } else {
    __value.destroy(__valueType);
    __value.intVal = new int(n);
  }

  __valueType = VALUE_TYPE_INTEGER;
  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator=(const unsigned int& u) {
  if (__valueType == VALUE_TYPE_UNSIGNED_INTEGER) {
    *__value.uintVal = u;
  } else {
    __value.destroy(__valueType);
    __value.uintVal = new unsigned int();
    *__value.uintVal = u;
  }

  __valueType = VALUE_TYPE_UNSIGNED_INTEGER;
  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator=(const float& f) {
  if (__valueType == VALUE_TYPE_FLOAT) {
    *__value.floatVal = f;
  } else {
    __value.destroy(__valueType);
    __value.floatVal = new float(f);
  }

  __valueType = VALUE_TYPE_FLOAT;
  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator=(const double& f) {
  *this = static_cast<float>(f);
  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator=(const bool& b) {
  if (__valueType == VALUE_TYPE_FLOAT) {
    *__value.boolean = b;
  } else {
    __value.destroy(__valueType);
    __value.boolean = new bool(b);
  }

  __valueType = VALUE_TYPE_BOOLEAN;
  return *this;
}

MtkcamJSONData& MtkcamJSONData::operator=(const NSCam::MSize& s) {
  if (__valueType == VALUE_TYPE_MSIZE) {
    *__value.msize = s;
  } else {
    __value.destroy(__valueType);
    __value.msize = new NSCam::MSize(s);
  }

  __valueType = VALUE_TYPE_MSIZE;
  return *this;
}

bool MtkcamJSONData::operator==(const MtkcamJSONData& rhs) {
  if (valueType() != rhs.valueType()) {
    return false;
  }

  if (isString()) {
    return *__value.string == *rhs.value().string;
  } else if (isInteger()) {
    return *__value.intVal == *rhs.value().intVal;
  } else if (isUnsignedInteger()) {
    return *__value.uintVal == *rhs.value().uintVal;
  } else if (isFloat()) {
    return *__value.floatVal == *rhs.value().floatVal;
  } else if (isBoolean()) {
    return *__value.boolean == *rhs.value().boolean;
  } else if (isMSize()) {
    return __value.msize->w == rhs.value().msize->w &&
           __value.msize->h == rhs.value().msize->h;
  } else if (isObject()) {
    if (__value.object->size() != rhs.value().object->size()) {
      return false;
    }

    for (auto& val : *__value.object) {
      auto obj = rhs.at(val.key());
      if (obj == nullptr) {
        return false;
      }

      if (!(val == *obj)) {
        return false;
      }
    }
  } else if (isArray()) {
    const size_t arraySize = __value.array->size();
    if (arraySize != rhs.value().array->size()) {
      return false;
    }

    for (int s = arraySize - 1; s >= 0; --s) {
      if (__value.array->at(s) != rhs.value().array->at(s)) {
        return false;
      }
    }
  }

  return true;
}

bool MtkcamJSONData::operator==(const char* str) {
  if (NULL == str) {
    if (isEmpty()) {
      return true;
    }
  }

  if (isString()) {
    return (__value.string->compare(str) == 0);
  }

  return false;
}
bool MtkcamJSONData::operator==(const std::string& s) {
  if (isString()) {
    return (__value.string->compare(s) == 0);
  }

  return false;
}
bool MtkcamJSONData::operator==(const int& n) {
  if (n == 0 && isEmpty()) {
    return true;
  }

  if (isInteger()) {
    return *__value.intVal == n;
  } else if (isUnsignedInteger()) {
    return *__value.uintVal == static_cast<unsigned int>(n);
  } else if (isFloat()) {
    return *__value.floatVal == n;
  } else if (isBoolean()) {
    return *__value.boolean == n;
  } else if (isMSize()) {
    return __value.msize->w * __value.msize->h == n;
  }

  return false;
}
bool MtkcamJSONData::operator==(const unsigned int& u) {
  if (u == 0u && isEmpty()) {
    return true;
  }

  if (isInteger()) {
    return *__value.intVal == static_cast<int>(u);
  } else if (isUnsignedInteger()) {
    return *__value.uintVal == u;
  } else if (isFloat()) {
    return *__value.floatVal == u;
  } else if (isBoolean()) {
    return *__value.boolean == u;
  } else if (isMSize()) {
    return static_cast<unsigned int>(__value.msize->w * __value.msize->h) == u;
  }

  return false;
}
bool MtkcamJSONData::operator==(const float& f) {
  if (f == 0.0f && isEmpty()) {
    return true;
  }

  if (isInteger()) {
    return *__value.intVal == f;
  } else if (isUnsignedInteger()) {
    return *__value.uintVal == f;
  } else if (isFloat()) {
    return *__value.floatVal == f;
  } else if (isBoolean()) {
    return *__value.boolean == f;
  } else if (isMSize()) {
    return __value.msize->w * __value.msize->h == f;
  }

  return false;
}
bool MtkcamJSONData::operator==(const double& f) {
  return *this == static_cast<float>(f);
}
bool MtkcamJSONData::operator==(const bool& b) {
  if (b == false && isEmpty()) {
    return true;
  }

  if (isInteger()) {
    return *__value.intVal == b;
  } else if (isUnsignedInteger()) {
    return *__value.uintVal == b;
  } else if (isFloat()) {
    return *__value.floatVal == b;
  } else if (isBoolean()) {
    return *__value.boolean == b;
  }

  return false;
}
bool MtkcamJSONData::operator==(const NSCam::MSize& s) {
  if (s.w == 0 && s.h == 0 && isEmpty()) {
    return true;
  }

  NSCam::MSize size = get<NSCam::MSize>();
  return s.w == size.w && s.h == size.h;
}

bool MtkcamJSONData::isEmpty() const {
  return (VALUE_TYPE_EMPTY == __valueType);
}

bool MtkcamJSONData::isObject() const {
  return (VALUE_TYPE_OBJECT == __valueType);
}

bool MtkcamJSONData::isString() const {
  return (VALUE_TYPE_STRING == __valueType);
}

bool MtkcamJSONData::isInteger() const {
  return (VALUE_TYPE_INTEGER == __valueType);
}

bool MtkcamJSONData::isUnsignedInteger() const {
  return (VALUE_TYPE_UNSIGNED_INTEGER == __valueType);
}

bool MtkcamJSONData::isFloat() const {
  return (VALUE_TYPE_FLOAT == __valueType);
}

bool MtkcamJSONData::isBoolean() const {
  return (VALUE_TYPE_BOOLEAN == __valueType);
}

bool MtkcamJSONData::isMSize() const {
  return (VALUE_TYPE_MSIZE == __valueType);
}

bool MtkcamJSONData::isArray() const {
  return (VALUE_TYPE_ARRAY == __valueType);
}

std::string MtkcamJSONData::value_string(size_t dumpLevel,
                                         size_t spaceSize) const {
  std::string result;
  std::ostringstream oss;

  if (isString()) {
    oss << "\"" << *__value.string << "\"";
    result = oss.str();
  } else if (isInteger()) {
    result = std::to_string(*__value.intVal);
  } else if (isUnsignedInteger()) {
    result = std::to_string(*__value.uintVal);
  } else if (isFloat()) {
    result = std::to_string(*__value.floatVal);
  } else if (isBoolean()) {
    result = std::to_string(*__value.boolean);
  } else if (isMSize()) {
    oss << __value.msize->w << "x" << __value.msize->h;
    result = oss.str();
  } else if (isObject()) {
    for (auto& val : *__value.object) {
      oss << val.to_string(dumpLevel + 1, spaceSize);
      if (&val != &__value.object->back()) {
        oss << ",";
        if (spaceSize > 0) {
          oss << std::endl;
        }
      }
    }
    result = oss.str();
  } else if (isArray()) {
    for (auto& val : *__value.array) {
      oss << val.to_string(dumpLevel + 1, spaceSize);
      if (&val != &__value.object->back()) {
        oss << ", ";
      }
    }
    result = oss.str();
  }

  return result;
}

std::string MtkcamJSONData::to_string(size_t dumpLevel,
                                      size_t spaceSize) const {
  std::ostringstream oss;

  bool hasKey = (key().length() > 0);
  if (hasKey) {
    oss << std::setfill(' ') << std::setw(dumpLevel * spaceSize + 1) << "\""
        << key() << "\":";
  }

  if (isObject()) {
    oss << "{";
    if (spaceSize > 0) {
      oss << std::endl;
    }
  } else if (isArray()) {
    oss << "[";
  }

  oss << value_string(dumpLevel, spaceSize);

  if (isObject()) {
    if (spaceSize > 0) {
      oss << std::endl;
    }

    oss << std::setfill(' ') << std::setw(dumpLevel * spaceSize + 1) << "}";
  } else if (isArray()) {
    oss << "]";
  }

  return oss.str();
}

std::string MtkcamJSONData::dump(size_t spaceSize) const {
  return to_string(0, spaceSize);
}

MtkcamJSONData::operator std::string() const {
  if (isString()) {
    return *__value.string;
  }

  return value_string();
}

MtkcamJSONData::operator int() const {
  int val = 0;
  if (isInteger()) {
    val = *__value.intVal;
  } else if (isUnsignedInteger()) {
    val = static_cast<int>(*__value.uintVal);
  } else if (isFloat()) {
    val = static_cast<int>(*__value.floatVal);
  } else if (isBoolean()) {
    val = static_cast<int>((*__value.boolean));
  } else if (isMSize()) {
    val = __value.msize->w * __value.msize->h;
  } else if (isString()) {
    val = atoi(__value.string->c_str());
  }

  return val;
}

MtkcamJSONData::operator unsigned int() const {
  unsigned int val = 0;
  if (isUnsignedInteger()) {
    val = *__value.uintVal;
  } else if (isInteger()) {
    val = static_cast<unsigned int>(*__value.intVal);
  } else if (isFloat()) {
    val = static_cast<unsigned int>(*__value.floatVal);
  } else if (isBoolean()) {
    val = static_cast<unsigned int>((*__value.boolean));
  } else if (isMSize()) {
    val = static_cast<unsigned int>(__value.msize->w * __value.msize->h);
  } else if (isString()) {
    val = stoi(*__value.string);
  }

  return val;
}

MtkcamJSONData::operator float() const {
  float result = 0.0f;
  if (isFloat()) {
    result = *__value.floatVal;
  } else if (isInteger()) {
    result = static_cast<float>(*__value.intVal);
  } else if (isUnsignedInteger()) {
    result = static_cast<float>(*__value.uintVal);
  } else if (isBoolean()) {
    result = static_cast<float>((*__value.boolean));
  } else if (isMSize()) {
    result = static_cast<float>(__value.msize->w * __value.msize->h);
  } else if (isString()) {
    result = atof(__value.string->c_str());
  }

  return result;
}

MtkcamJSONData::operator bool() const {
  bool result = false;
  if (isBoolean()) {
    result = *__value.boolean;
  } else if (isInteger()) {
    result = static_cast<bool>(*__value.intVal != 0);
  } else if (isUnsignedInteger()) {
    result = static_cast<bool>(*__value.uintVal != 0u);
  } else if (isFloat()) {
    result = static_cast<bool>(*__value.floatVal != 0.0f);
  }

  return result;
}

MtkcamJSONData::operator unsigned char() const {
  unsigned char val = 0;
  if (isInteger()) {
    val = static_cast<unsigned char>(*__value.intVal);
  } else if (isUnsignedInteger()) {
    val = static_cast<unsigned char>(*__value.uintVal);
  } else if (isFloat()) {
    val = static_cast<unsigned char>(*__value.floatVal);
  } else if (isBoolean()) {
    val = static_cast<unsigned char>((*__value.boolean));
  } else if (isString()) {
    val = static_cast<unsigned char>(__value.string->c_str()[0]);
  }

  return val;
}

MtkcamJSONData::operator NSCam::MSize() const {
  NSCam::MSize size;
  if (isMSize()) {
    size = *__value.msize;
  } else if (isInteger()) {
    size = NSCam::MSize(*__value.intVal, 1);
  } else if (isUnsignedInteger()) {
    size = NSCam::MSize(*__value.uintVal, 1);
  } else if (isFloat()) {
    size = NSCam::MSize(static_cast<int>(*__value.floatVal), 1);
  } else if (isString()) {
    if (sscanf(__value.string->c_str(), "%dx%d", &size.w, &size.h) != 2) {
      size.w = 0;
      size.h = 0;
    }
  }

  return size;
}

MtkcamJSONData::operator std::vector<std::string>() const {
  std::vector<std::string> result;
  if (isArray()) {
    for (auto& v : *__value.array) {
      result.push_back(v);
    }
  }

  return result;
}

MtkcamJSONData::operator std::vector<int>() const {
  std::vector<int> result;
  if (isArray()) {
    for (auto& v : *__value.array) {
      result.push_back(v);
    }
  }

  return result;
}

MtkcamJSONData::operator std::vector<unsigned int>() const {
  std::vector<unsigned int> result;
  if (isArray()) {
    for (auto& v : *__value.array) {
      result.push_back(v);
    }
  }

  return result;
}

MtkcamJSONData::operator std::vector<float>() const {
  std::vector<float> result;
  if (isArray()) {
    for (auto& v : *__value.array) {
      result.push_back(v);
    }
  }

  return result;
}

MtkcamJSONData::operator std::vector<bool>() const {
  std::vector<bool> result;
  if (isArray()) {
    for (auto& v : *__value.array) {
      result.push_back(v);
    }
  }

  return result;
}

MtkcamJSONData::operator std::vector<NSCam::MSize>() const {
  std::vector<NSCam::MSize> result;
  if (isArray()) {
    for (auto& v : *__value.array) {
      result.push_back(v);
    }
  }

  return result;
}

MtkcamJSONData::operator std::vector<unsigned char>() const {
  std::vector<unsigned char> result;
  if (isArray()) {
    for (auto& v : *__value.array) {
      result.push_back(v);
    }
  }

  return result;
}

// begin()
MtkcamJSONData::Iterator MtkcamJSONData::begin() const {
  if (isArray()) {
    return MtkcamJSONData::Iterator(&((*__value.array)[0]));
  } else if (isObject()) {
    return MtkcamJSONData::Iterator(&((*__value.object)[0]));
  }

  MY_ASSERT(false, "begin() only supported by object or array type");
  return MtkcamJSONData::Iterator(nullptr);
}

// Iterator end()   {
MtkcamJSONData::Iterator MtkcamJSONData::end() const {
  if (isArray()) {
    return MtkcamJSONData::Iterator(&((*__value.array)[__value.array->size()]));
  } else if (isObject()) {
    return MtkcamJSONData::Iterator(
        &((*__value.object)[__value.object->size()]));
  }

  MY_ASSERT(false, "begin() only supported by object or array type");
  return MtkcamJSONData::Iterator(nullptr);
}

// less ...should we provide sort ability?

// hasMember
bool MtkcamJSONData::hasMember(const KEY_T& key) const {
  if (!isObject()) {
    return false;
  }

  return __objMap.find(key) != __objMap.end();
}

// at()
MtkcamJSONData* MtkcamJSONData::at(const KEY_T& key) const {
  if (key.length() == 0) {
    MY_LOGE("Key should not be empty");
    return nullptr;
  }

  if (!isObject()) {
    MY_LOGE("Not objects");
    return nullptr;
  }

  auto it = __objMap.find(key);
  if (it != __objMap.end()) {
    return it->second;
  }

  return nullptr;
}

// operator []
MtkcamJSONData& MtkcamJSONData::operator[](const std::string& key) {
  if (isEmpty()) {
    resetToType(VALUE_TYPE_OBJECT);
  }
  MY_ASSERT(isObject(), "Only object type can call this function");
  MY_ASSERT(key.length() > 0, "search key should not be empty");

  MtkcamJSONData* pData = nullptr;
  auto it = __objMap.find(key);
  if (it == __objMap.end()) {
    MtkcamJSONData data(VALUE_TYPE_OBJECT);
    data.setKeyAndValue(key);

    __value.object->push_back(std::move(data));
    pData = &__value.object->back();
    __objMap.emplace(key, pData);
  } else {
    pData = it->second;
  }

  return *pData;
}

MtkcamJSONData& MtkcamJSONData::operator[](const char* key) {
  MY_ASSERT(key != nullptr, "Key should not be null");
  const std::string keyStr(key);
  return (*this)[keyStr];
}

MtkcamJSONData& MtkcamJSONData::operator[](const size_t index) const {
  MY_ASSERT(isArray() || isObject(),
            "Only array or object type can call this function");

  MtkcamJSONData* data = nullptr;
  if (isArray()) {
    // The values under an array can be empty
    if (__value.array->size() <= index) {
      __value.array->resize(index + 1);
    }

    data = &__value.array->at(index);
  } else if (isObject()) {
    // The values under an object must be objects
    while (__value.object->size() <= index) {
      __value.object->push_back(MtkcamJSONData(VALUE_TYPE_OBJECT));
    }

    data = &__value.object->at(index);
  }

  return *data;
}

MtkcamJSONData& MtkcamJSONData::operator[](const int index) const {
  MY_ASSERT(index >= 0, "index must >= 0");
  return (*this)[static_cast<size_t>(index)];
}

// operator []
MtkcamJSONData& MtkcamJSONData::operator[](const std::string& key) const {
  MY_ASSERT(isObject(), "Only object type can call this function");
  MY_ASSERT(key.length() > 0, "search key should not be empty");

  auto it = __objMap.find(key);
  MY_ASSERT(it != __objMap.end(), "\"%s\" not found in data", key.c_str());

  return *(it->second);
}

MtkcamJSONData& MtkcamJSONData::operator[](const char* key) const {
  MY_ASSERT(isObject(), "Only object type can call this function");
  MY_ASSERT(key != nullptr, "Key should not be null");
  const std::string keyStr(key);
  return (*this)[keyStr];
}

void MtkcamJSONData::__resetObjs() {
  // No need to delete pointers inside, value's destroy will do that
  __objMap.clear();
  __valueType = VALUE_TYPE_EMPTY;
}

void MtkcamJSONData::__rebuildObjMap() {
  if (!isObject()) {
    return;
  }

  __objMap.clear();
  for (auto& s : (*__value.object)) {
    MY_ASSERT(s.key().length() > 0, "An object must have key");
    __objMap.emplace(s.key(), &s);
  }
}

void MtkcamJSONData::__cascadeList(array_t* dst, array_t* src) {
  if (nullptr == dst || nullptr == src) {
    return;
  }

  // dst->reserve(dst->size() + src->size());
  dst->insert(dst->end(), src->begin(), src->end());
}

void MtkcamJSONData::__cascadeListByMove(array_t* dst, array_t* src) {
  if (nullptr == dst || nullptr == src) {
    return;
  }

  // dst->reserve(dst->size() + src->size());
  dst->insert(dst->end(), std::make_move_iterator(src->begin()),
              std::make_move_iterator(src->end()));
  // After data is moved, still need to clear zombies
  src->clear();
  src->shrink_to_fit();
}
