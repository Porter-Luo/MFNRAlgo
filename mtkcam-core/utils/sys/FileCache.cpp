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

#define LOG_TAG "file_cache"

#include <mtkcam-interfaces/utils/ndd/INddLimitSpeed.h>
#include <mtkcam-interfaces/utils/std/JobQueue.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/sys/IFileCache.h>

#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#define CAM_ULOGV_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      CAM_ULOGV(__VA_ARGS__);   \
    }                           \
  } while (0)
#define CAM_ULOGD_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      CAM_ULOGD(__VA_ARGS__);   \
    }                           \
  } while (0)
#define CAM_ULOGI_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      CAM_ULOGI(__VA_ARGS__);   \
    }                           \
  } while (0)
#define CAM_ULOGW_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      CAM_ULOGW(__VA_ARGS__);   \
    }                           \
  } while (0)
#define CAM_ULOGE_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      CAM_ULOGE(__VA_ARGS__);   \
    }                           \
  } while (0)
#define CAM_ULOGA_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      CAM_ULOGA(__VA_ARGS__);   \
    }                           \
  } while (0)
#define CAM_ULOGF_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      CAM_ULOGF(__VA_ARGS__);   \
    }                           \
  } while (0)

#define PROPERTY_DUMP_SIZE "vendor.debug.file_cache.dump_size"

static unsigned int g_u4LogEn = 0;
static unsigned int g_u4Neon = 0;
static uint64_t g_storageSize = 1024 * 1024 * 1024;
static uint64_t g_totalSize = 0;
static std::mutex g_mutex;

static NSCam::JobQueue<void()> g_jobQueue("UT");

void writeToFile(char* filename,
                 std::vector<std::pair<void*, unsigned int>>* dataList);
void vmemcpy(void* _dst, const void* _src, uint32_t size);

using NSCam::TuningUtils::INddLimitSpeed;

// Generalization class
class FileCache : public NSCam::IFileCache {
 private:
  char* m_filename;
  std::vector<std::pair<void*, unsigned int>>* m_memoryCacheList;
  std::mutex m_mutex;

 public:
  explicit FileCache(const char* filename);
  virtual ~FileCache();
  virtual void onFirstRef() {}
  virtual unsigned int write(const void* data, unsigned int size);
  // write data to IFileCache, this function will continue write,
  // (not write in the file position 0)
  // return value:
  //   how many data is wrote
};

std::shared_ptr<NSCam::IFileCache> NSCam::IFileCache::open(
    const char* filename) {
  if (filename == NULL) {
    CAM_ULOGE(NSCam::Utils::ULog::_MOD_UTILITY_BASIC, "File name is NULL\n");
    return NULL;
  }
  return std::make_unique<FileCache>(filename);
}

FileCache::FileCache(const char* filename) : m_memoryCacheList(NULL) {
  g_u4LogEn = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.file_cache.log", 0);
  g_storageSize = NSCam::Utils::Properties::property_get_int64(
      "vendor.debug.file_cache.storage_size", 1024 * 1024 * 1024);
  g_u4Neon = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.file_cache.neon", 1);
  CAM_ULOGI_IF(g_u4LogEn, NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
               "Initialize FileCache <%s>", filename);

  m_filename = reinterpret_cast<char*>(calloc(1, 256));
  if (m_filename != NULL) {
    strncpy(m_filename, filename, 255);
    m_memoryCacheList = new std::vector<std::pair<void*, unsigned int>>();
  } else {
    CAM_ULOGE(NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
              "<%s> calloc fail", filename);
  }
}

FileCache::~FileCache() {
  writeToFile(m_filename, m_memoryCacheList);
  CAM_ULOGI_IF(g_u4LogEn, NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
               "<%s> Dealloc of FileCache", m_filename);
}

unsigned int FileCache::write(const void* data, unsigned int size) {
  std::lock_guard<std::mutex> _l(m_mutex);

  g_mutex.lock();
  if ((g_totalSize + size) > g_storageSize) {
    g_mutex.unlock();
    CAM_ULOGE(NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
              "<%s> Storage size exceed %lluMB/%lluMB", m_filename,
              g_totalSize / 1024 / 1024, g_storageSize / 1024 / 1024);

    CAM_TRACE_FMT_BEGIN("direct write");
    FILE* pFile;
    pFile = fopen(m_filename, "wb");
    if (pFile != NULL) {
      int n = fwrite(data, sizeof(char), size, pFile);
      if (n != size) {
        CAM_ULOGE(NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
                  "<%s> write error!!!", m_filename);
      }
      if (fclose(pFile)) {
        CAM_ULOGE(NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
                  "<%s> fclose file error!!!", m_filename);
      }
    } else {
      CAM_ULOGE(NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
                "Fail to open physical file <%s>", m_filename);
    }
    CAM_TRACE_FMT_END();

    return -1;
  }
  g_totalSize += size;
  g_mutex.unlock();

  // allocate the buffer we need
  void* _allocBuf = reinterpret_cast<void*>(malloc(sizeof(char) * size));

  if (_allocBuf == NULL) {
    CAM_ULOGE(NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
              "<%s> Fail to allocate memory", m_filename);
    return -1;
  }

  if (g_u4Neon) {
    CAM_TRACE_FMT_BEGIN("copy_neon");
    vmemcpy(_allocBuf, data, size);
    CAM_TRACE_FMT_END();
  } else {
    // copy data from source
    CAM_TRACE_FMT_BEGIN("copy_std");
    memcpy(_allocBuf, data, size);
    CAM_TRACE_FMT_END();
  }

  CAM_ULOGD_IF(g_u4LogEn, NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
               "<%s> Write %d bytes to memory", m_filename, size);

  // put data into our list
  m_memoryCacheList->push_back(std::make_pair(_allocBuf, size));

  return size;
}

void writeToFile(char* filename,
                 std::vector<std::pair<void*, unsigned int>>* dataList) {
  std::function<void()> pfunc =
      // bind a lambda function with no input parameters and return values
      std::bind([=]() -> void {
        CAM_TRACE_FMT_BEGIN("write");
        FILE* pFile;
        pFile = fopen(filename, "wb");
        if (pFile != NULL) {
          for (int i = 0; i < static_cast<int>(dataList->size()); i++) {
            CAM_ULOGD_IF(g_u4LogEn, NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
                         "<%s> write %d bytes to file (%d/%d)",
                         (unsigned char*)dataList->at(i).first,
                         dataList->at(i).second, i, (int)dataList->size());
            int n = fwrite(dataList->at(i).first, sizeof(char),
                           dataList->at(i).second, pFile);
            if (n != static_cast<int>(dataList->at(i).second)) {
              CAM_ULOGE(NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
                        "<%s> write error!!!", filename);
            }

            if (n > 0)
              INddLimitSpeed::getInstance()->update_write_size(n);
          }
          if (fclose(pFile)) {
            CAM_ULOGE(NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
                      "<%s> fclose file error!!!", filename);
          }
        } else {
          CAM_ULOGE(NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
                    "Fail to open physical file <%s>", filename);
        }
        CAM_TRACE_FMT_END();

        CAM_TRACE_FMT_BEGIN("free");
        // free memory after write finish
        for (int i = 0; i < static_cast<int>(dataList->size()); i++) {
          CAM_ULOGD_IF(g_u4LogEn, NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
                       "<%s> free %d bytes (%d/%d)",
                       (unsigned char*)dataList->at(i).first,
                       dataList->at(i).second, i, (int)dataList->size());
          free(dataList->at(i).first);
          g_mutex.lock();
          g_totalSize -= dataList->at(i).second;
          NSCam::Utils::Properties::property_set(
              PROPERTY_DUMP_SIZE, std::to_string(g_totalSize).c_str());
          g_mutex.unlock();
        }
        CAM_TRACE_FMT_END();

        dataList->clear();
        delete (dataList);
        free(filename);

        CAM_ULOGI_IF(g_u4LogEn, NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
                     "<%s> write done, (remain = %llu KB)", filename,
                     g_totalSize / 1024);
      });

  // unsigned int fgLogEnOuter = (g_u4LogEn & EN_FILE_CACHE_LOG_FILE) ? 1 : 0;
  // CAM_ULOGD_IF(fgLogEnOuter, NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
  //              "Add Job to JobQueue <%s>", filename);

  g_jobQueue.addJob(pfunc);

  // CAM_ULOGD_IF(fgLogEnOuter, NSCam::Utils::ULog::_MOD_UTILITY_BASIC,
  //              "Success to add JobQueue, and leave this function");
}

#define NEON_OPT

#ifdef NEON_OPT
#ifdef ANDROID
#include <arm_neon.h>
#else
#include "neon_template.hpp"
#endif
#endif

static const int32_t g_simd_bit = 4;
static const int32_t g_step = 1 << g_simd_bit;

void vmemcpy(void* _dst, const void* _src, uint32_t size) {
  uint8_t* p_dst = reinterpret_cast<uint8_t*>(_dst);
  const uint8_t* p_src = reinterpret_cast<const uint8_t*>(_src);

#ifdef NEON_OPT
  CAM_TRACE_FMT_BEGIN("neon_opt");
  int32_t i_simd, simd_bit = g_simd_bit, step = g_step, rest_size;
  i_simd = size >> simd_bit;
  rest_size = size - (i_simd << simd_bit);
  while (i_simd-- != 0) {
    uint8x16_t v_data = vld1q_u8(p_src);
    p_src += step;
    vst1q_u8(p_dst, v_data);
    p_dst += step;
  }
  CAM_TRACE_FMT_END();
  if (rest_size != 0)
    memcpy(p_dst, p_src, rest_size);
#else
  memcpy(p_dst, p_src, size);
#endif
}
