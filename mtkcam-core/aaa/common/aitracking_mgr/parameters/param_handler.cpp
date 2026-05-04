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
/* MediaTek Inc. (C) 2022. All rights reserved.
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

#include "parameters/param_handler.h"
#include "parameters/param_selector.h"

#include <inttypes.h>
#include <stdio.h>
#include <sqlite3.h>

#include <memory>
#include <string>

#if defined(__ANDROID__) || defined(ANDROID)
#include <sys/stat.h>
#if __has_include("ai_trackingaf_log.h")
#define LOG_TAG "OTHal"
#include "../ai_trackingaf_log.h"
#else  // __has_include
#define LOGD(...)
#define LOGE(...)
#endif  // __has_include
#else
#define LOGD(...)        \
  do {                   \
    printf(__VA_ARGS__); \
    printf("\n");        \
  } while (0)
#define LOGE(...)        \
  do {                   \
    printf(__VA_ARGS__); \
    printf("\n");        \
  } while (0)
#endif

// #define TIME_PROF 1
// #define TIME_PROF_EXTERN
// #include "TimeProf.h"
#define MY_TIME_PROF_START(...)
#define MY_TIME_PROF_STOP(...)
#define MY_TIME_PROF_PRINT(...)

#ifdef min
#undef min
#endif

#ifdef max
#undef max
#endif
#include <algorithm>

SQLParamHandler::SQLParamHandler() {}

SQLParamHandler::~SQLParamHandler() { release(); }

bool SQLParamHandler::init(const std::string dbPath) {
  release();
  if (!checkExists(dbPath.c_str())) {
    m_errCode = SQLITE_IOERR;
    m_errMsg = std::string("The db file is not existed. ") + dbPath;
    return false;
  }
  MY_TIME_PROF_START("sqlite3_open", 0);
  int rc = sqlite3_open_v2(dbPath.c_str(),
    &m_pSQL, SQLITE_OPEN_READONLY, nullptr);
  MY_TIME_PROF_STOP("sqlite3_open", 0);
  if (rc) {
    m_errCode = rc;
    if (m_pSQL) {
      const char* perror = sqlite3_errmsg(m_pSQL);
      if (perror)
        m_errMsg = perror;
      else
        m_errMsg = "sqlite3_errmsg == nullptr";
    } else {
      m_errMsg = "sqlite3 == nullptr";
    }
  }
  return rc == SQLITE_OK;
}

void SQLParamHandler::release() {
  for (auto &param : m_vParamList) {
    param->pParamFlow = nullptr;
    param->pParamTracking = nullptr;
    param->pParamDetection = nullptr;
  }
  m_vParamList.clear();

  if (m_pSQL) {
    MY_TIME_PROF_START("sqlite3_close", 6);
    sqlite3_close(m_pSQL);
    MY_TIME_PROF_STOP("sqlite3_close", 6);
    m_pSQL = nullptr;
  }
  MY_TIME_PROF_PRINT();
}

// pipeline_groupaitracking_Param table example
// PID |ParamName|Version| Date... | aitracking | aitrackingot | aitrackingod
// 1   | Default | 11312 | 20XX... | blob       | blob         | blob
// 2   | Min     | 11312 | 20XX... | blob       | blob         | blob
// 3   | Max     | 11312 | 20XX... | blob       | blob         | blob
// 4   | VSDof   | 11312 | 20XX... | blob       | blob         | blob

bool SQLParamHandler::readTable(bool isAllowOlderParams,
                                const char *dbTableName) {
  if (m_pSQL == nullptr) return false;
  if (dbTableName)
    m_tableName = dbTableName;
  else
    m_tableName = "pipeline_groupaitracking_Param";

  int err = 0;

  sqlite3_stmt *stmt = nullptr;
  std::string sqlCmd = "SELECT * FROM " + m_tableName;
  MY_TIME_PROF_START("sqlite3_prepare_v2", 2);
  int rc = sqlite3_prepare_v2(m_pSQL, sqlCmd.c_str(), -1, &stmt, nullptr);
  MY_TIME_PROF_STOP("sqlite3_prepare_v2", 2);

  for (auto &param : m_vParamList) {
    param->pParamFlow = nullptr;
    param->pParamTracking = nullptr;
    param->pParamDetection = nullptr;
  }
  m_vParamList.clear();

  bool res = true;
  std::string skipMsg;
  char buffer[128] = {0};

  if (rc == SQLITE_OK) {
    int rc1;
    while ((rc1 = sqlite3_step(stmt)) == SQLITE_ROW) {
      MY_TIME_PROF_START("sqlite3_step_one_row", 4);
      int countMax = sqlite3_data_count(stmt);
      std::shared_ptr<SQLTrackingParam> param =
          std::make_shared<SQLTrackingParam>();
      param->pParamFlow = std::make_shared<pipeline_aitracking_Param>();
      param->pParamTracking = std::make_shared<pipeline_aitrackingot_Param>();
      param->pParamDetection = std::make_shared<pipeline_aitrackingod_Param>();
      int paramCount = 0;
      for (int i = 0; i < countMax; ++i) {
        std::string columnName = sqlite3_column_name(stmt, i);

        int size = sqlite3_column_bytes(stmt, i);
        int type = sqlite3_column_type(stmt, i);

        union {
          const void *pBlob;
          const unsigned char *pText;
          const char *pTextSigned;
          const int *pInt;
        } dataPtr;

        dataPtr.pBlob = nullptr;
        int64_t valInt = 0;
        double valDouble = 0;
        switch (type) {
          case SQLITE_INTEGER:  // 1
            valInt = sqlite3_column_int64(stmt, i);
            break;
          case SQLITE_FLOAT:  // 2
            valDouble = sqlite3_column_double(stmt, i);
            break;
          case SQLITE_BLOB:  // 4
            dataPtr.pBlob = sqlite3_column_blob(stmt, i);
            break;
          case SQLITE_NULL:  // 5
            dataPtr.pBlob = nullptr;
            break;
          case SQLITE_TEXT:  // 3
            dataPtr.pText = sqlite3_column_text(stmt, i);
            break;
          default:
            break;
        }

        if (columnName.find("ParamID") != std::string::npos) {
          if (type == SQLITE_INTEGER) {
            param->id = valInt;
            paramCount++;
          } else {
            LOGE("Error: Unexpected data type of %s. (type:%d, size:%d)",
                 columnName.c_str(), type, size);
            param->id = 0;
          }
        } else if (columnName.find("ParamName") != std::string::npos) {
          if (type == SQLITE_TEXT) {
            param->name = std::string(dataPtr.pTextSigned, size);
            paramCount++;
            // Ignore Min and Max table which is only for paramters editing.
            if (param->name.compare("Min") == 0 ||
                param->name.compare("Max") == 0) {
              paramCount = -1;
              break;
            }
          } else {
            LOGE("Error: Unexpected data type of %s. (type:%d, size:%d)",
                 columnName.c_str(), type, size);
            param->name = "";
          }
        } else if (columnName.compare("Version") == 0) {
          if (type == SQLITE_INTEGER || type == SQLITE_NULL) {
            param->version = valInt;
            paramCount++;
          } else {
            LOGE("Error: Unexpected data type of %s. (type:%d, size:%d)",
                 columnName.c_str(), type, size);
            param->version = 0;
          }
        } else if (columnName.compare("aitrackingot") == 0) {
          if (type == SQLITE_BLOB || type == SQLITE_NULL) {
            int minSize = std::min(
                static_cast<int>(sizeof(*param->pParamTracking.get())), size);

            if (dataPtr.pTextSigned == nullptr) {
              if (snprintf(buffer, sizeof(buffer), "ot:%d,na ",
                  static_cast<int>(param->id)) >= 0)
                skipMsg += std::string(buffer);
            } else if (dataPtr.pInt[0] == GROUPAITRACKING_HEADER &&
                size >= sizeof(int) * 3) {
              // dataPtr.pInt: 0:header 1:size 2:version
              if (!isAllowOlderParams &&
                  param->pParamTracking->version > dataPtr.pInt[2]) {
                buffer[0] = 0;
                if (snprintf(buffer, sizeof(buffer), "ot:%d,%d>%d ",
                             static_cast<int>(param->id),
                             param->pParamTracking->version,
                             dataPtr.pInt[2]) >= 0)
                  skipMsg += std::string(buffer);
              } else {
                memcpy(param->pParamTracking.get(), dataPtr.pTextSigned,
                       minSize);
                param->dbSizeTracking = size;
              }
            } else {
              if (snprintf(buffer, sizeof(buffer), "ot:%d,h%d,s%d ",
                            static_cast<int>(param->id),
                            dataPtr.pInt[0],
                            size) >= 0)
                skipMsg += std::string(buffer);
            }
            param->pParamTracking->size =
                static_cast<uint32_t>(sizeof(*param->pParamTracking.get()));
            paramCount++;
          } else {
            LOGE("Error: Unexpected data type of %s. (type:%d, size:%d)",
                 columnName.c_str(), type, size);
          }
        } else if (columnName.compare("aitrackingod") == 0) {
          if (type == SQLITE_BLOB || type == SQLITE_NULL) {
            int minSize = std::min(
                static_cast<int>(sizeof(*param->pParamDetection.get())), size);

            if (dataPtr.pTextSigned == nullptr) {
              if (snprintf(buffer, sizeof(buffer), "od:%d,na ",
                  static_cast<int>(param->id)) >= 0)
                skipMsg += std::string(buffer);
            } else if (dataPtr.pInt[0] == GROUPAITRACKING_HEADER &&
                size >= sizeof(int) * 3) {
              // dataPtr.pInt: 0:header 1:size 2:version
              if (!isAllowOlderParams &&
                  param->pParamDetection->version > dataPtr.pInt[2]) {
                buffer[0] = 0;
                if (snprintf(buffer, sizeof(buffer), "od:%d,%d>%d ",
                             static_cast<int>(param->id),
                             param->pParamTracking->version,
                             dataPtr.pInt[2]) >= 0)
                  skipMsg += std::string(buffer);
              } else {
                memcpy(param->pParamDetection.get(), dataPtr.pTextSigned,
                       minSize);
                param->dbSizeDetection = size;
              }
            } else {
              if (snprintf(buffer, sizeof(buffer), "od:%d,h%d,s%d ",
                            static_cast<int>(param->id),
                            dataPtr.pInt[0],
                            size) >= 0)
                skipMsg += std::string(buffer);
            }

            param->pParamDetection->size =
                static_cast<uint32_t>(sizeof(*param->pParamDetection.get()));
            paramCount++;
          } else {
            LOGE("Error: Unexpected data type of %s. (type:%d, size:%d)",
                 columnName.c_str(), type, size);
          }
        } else if (columnName.compare("aitracking") == 0) {
          if (type == SQLITE_BLOB || type == SQLITE_NULL) {
            int minSize = std::min(
                static_cast<int>(sizeof(*param->pParamFlow.get())), size);

            if (dataPtr.pTextSigned == nullptr) {
              if (snprintf(buffer, sizeof(buffer), "flow:%d,na ",
                 static_cast<int>(param->id)) >= 0)
                skipMsg += std::string(buffer);
            } else if (
              dataPtr.pInt[0] == GROUPAITRACKING_HEADER &&
              size >= sizeof(int) * 3) {
              // dataPtr.pInt: 0:header 1:size 2:version
              if (!isAllowOlderParams &&
                  param->pParamFlow->version > dataPtr.pInt[2]) {
                if (snprintf(buffer, sizeof(buffer), "flow:%d,%d>%d ",
                            static_cast<int>(param->id),
                            param->pParamTracking->version,
                            dataPtr.pInt[2]) >= 0)
                  skipMsg += std::string(buffer);
              } else {
                memcpy(param->pParamFlow.get(), dataPtr.pTextSigned, minSize);
                param->dbSizeFlow = size;
              }
            } else {
              if (snprintf(buffer, sizeof(buffer), "flow:%d,h%d,s%d ",
                            static_cast<int>(param->id),
                            dataPtr.pInt[0],
                            size) >= 0)
                skipMsg += std::string(buffer);
            }


            param->pParamFlow->size =
                static_cast<uint32_t>(sizeof(*param->pParamFlow.get()));

            paramCount++;
          } else {
            LOGE("Error: Unexpected data type of %s. (type:%d, size:%d)",
                 columnName.c_str(), type, size);
          }
        }

        // printf("%d/%d %s => size %d type %d %p\n", i, countMax,
        // columnName.c_str(), size, type, dataPtr.pBlob); if (type ==
        // SQLITE_TEXT) printf("text => [%s]\n", dataPtr.pTextSigned); if (type
        // == SQLITE_INTEGER) printf("int => [%" PRId64 "]\n", valInt); if (type
        // == SQLITE_BLOB)
        //{
        //     int *pBlobInt = (int*)dataPtr.pBlob;
        //     for (int d = 0; d < size / sizeof(int); d++)
        //     {
        //         printf("   BLOB %d %d\n", d, pBlobInt[d]);
        //     }
        // }
      }
      MY_TIME_PROF_STOP("sqlite3_step_one_row", 4);

      if (paramCount == 6) {
        m_vParamList.emplace_back(param);
      } else {
        // paramCount < 0 is used to skip some paramters
        // (e.g. Min, Max)
        if (paramCount >= 0) res = false;
        param->pParamFlow = nullptr;
        param->pParamTracking = nullptr;
        param->pParamDetection = nullptr;
        param = nullptr;
      }
    }
  } else {
    err = rc;
    m_errCode = rc;
    if (m_pSQL) {
      const char* perror = sqlite3_errmsg(m_pSQL);
      if (perror)
        m_errMsg = perror;
      else
        m_errMsg = "sqlite3_errmsg == nullptr";
    } else {
      m_errMsg = "sqlite3 == nullptr";
    }
    return false;
  }
  if (skipMsg.length() > 0) LOGD("Skip tables: %s", skipMsg.c_str());
  for (auto &p : m_vParamList) {
    auto matchedParam = getParamByID(p->pParamFlow->i4DBParamMap);
    if (matchedParam == nullptr) continue;
    p->pParamDetection = matchedParam->pParamDetection;
    p->pParamTracking = matchedParam->pParamTracking;
  }
  sqlite3_finalize(stmt);
  stmt = nullptr;
  return res;
}

std::shared_ptr<SQLTrackingParam> SQLParamHandler::getParamByDBKeys(
    const SQLDBParamMapKeys *dbkeys, int *pErrorCount) {
  int errorMinCount = 99;
  std::shared_ptr<SQLTrackingParam> minPtr = nullptr;
  for (auto &param : m_vParamList) {
    int errorCount = 0;
    if (param->pParamFlow->db_Custom >= 0 &&
        param->pParamFlow->db_Custom != dbkeys->db_Custom)
      errorCount++;
    if (param->pParamFlow->db_Project >= 0 &&
        param->pParamFlow->db_Project != dbkeys->db_Project)
      errorCount++;
    if (param->pParamFlow->db_Sensor >= 0 &&
        param->pParamFlow->db_Sensor != dbkeys->db_Sensor)
      errorCount++;
    if (param->pParamFlow->db_Action >= 0 &&
        param->pParamFlow->db_Action != dbkeys->db_Action)
      errorCount++;
    if (param->pParamFlow->db_SensorMode >= 0 &&
        param->pParamFlow->db_SensorMode != dbkeys->db_SensorMode)
      errorCount++;
    if (param->pParamFlow->db_App >= 0 &&
        param->pParamFlow->db_App != dbkeys->db_App)
      errorCount++;
    if (param->pParamFlow->db_Feature >= 0 &&
        param->pParamFlow->db_Feature != dbkeys->db_Feature)
      errorCount++;
    if (param->pParamFlow->db_AppSize >= 0 &&
        param->pParamFlow->db_AppSize != dbkeys->db_AppSize)
      errorCount++;
    if (param->pParamFlow->db_FPS >= 0 &&
        param->pParamFlow->db_FPS != dbkeys->db_FPS)
      errorCount++;
    if (param->pParamFlow->db_Latency >= 0 &&
        param->pParamFlow->db_Latency != dbkeys->db_Latency)
      errorCount++;
    if (param->pParamFlow->db_CameraModule >= 0 &&
        param->pParamFlow->db_CameraModule != dbkeys->db_CameraModule)
      errorCount++;
    if (param->pParamFlow->db_CustomFeature >= 0 &&
        param->pParamFlow->db_CustomFeature != dbkeys->db_CustomFeature)
      errorCount++;

    // Keep disable when i4DBEnumMaxDiff == 0 may be the default dummy value.
    if (param->pParamFlow->i4DBEnumMaxDiff > 0 &&
        errorCount >= param->pParamFlow->i4DBEnumMaxDiff)
      continue;

    if (errorMinCount >= errorCount) {
      minPtr = param;
      errorMinCount = errorCount;
    }
  }
  if (pErrorCount) *pErrorCount = errorMinCount;
  return minPtr;
}

std::shared_ptr<SQLTrackingParam> SQLParamHandler::getParamByID(int id) {
  for (auto &param : m_vParamList) {
    if (param->id == id) return param;
  }
  return nullptr;
}

std::shared_ptr<SQLTrackingParam> SQLParamHandler::getParamByName(
    const char *name) {
  if (name == nullptr) {
    return nullptr;
  }
  for (auto &param : m_vParamList) {
    if (param != nullptr && param->name.compare(name) == 0) return param;
  }
  return nullptr;
}

bool SQLParamHandler::checkExists(const char *path) {
  if (path == nullptr) return false;
  struct stat buf = {0};
  return (stat(path, &buf) == 0);
}

const char *SQLParamHandler::getPathInstall() {
  const char *strDefaultPath = "/vendor/bin/crossbuild";
  return strDefaultPath;
}

bool SQLParamHandler::endsWith(const std::string target,
                               const std::string ending) {
  if (target.length() >= ending.length())
    return (0 == target.compare(target.length() - ending.length(),
                                ending.length(), ending));
  return false;
}

std::string SQLParamHandler::getDBPath(const char *strPathInstall) {
  if (strPathInstall == nullptr)
    strPathInstall = SQLParamHandler::getPathInstall();
  if (strPathInstall == nullptr) return "";

  std::string path = std::string(strPathInstall);
  if (!SQLParamHandler::endsWith(path, "/")) path += "/";
  return path + "DataSet/SQLiteModule/db/pipeline/ParameterDB_pipeline.db";
}
