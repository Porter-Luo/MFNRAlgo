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

#ifndef AAA_COMMON_AITRACKING_MGR_PARAMETERS_PARAM_HANDLER_H_
#define AAA_COMMON_AITRACKING_MGR_PARAMETERS_PARAM_HANDLER_H_

#include <memory>
#include <string>
#include <vector>

struct sqlite3;
struct pipeline_aitracking_Param;
struct pipeline_aitrackingot_Param;
struct pipeline_aitrackingod_Param;

struct SQLTrackingParam {
  int64_t id = 0;
  std::string name;
  int64_t version = 0;
  int dbSizeFlow = 0;
  int dbSizeTracking = 0;
  int dbSizeDetection = 0;

  std::shared_ptr<pipeline_aitracking_Param> pParamFlow;
  std::shared_ptr<pipeline_aitrackingot_Param> pParamTracking;
  std::shared_ptr<pipeline_aitrackingod_Param> pParamDetection;
};

struct SQLDBParamMapKeys {
  int32_t db_Custom = 0;
  int32_t db_Project = 0;
  int32_t db_Sensor = 0;
  int32_t db_Action = 0;
  int32_t db_SensorMode = 0;
  int32_t db_App = 0;
  int32_t db_Feature = 0;
  int32_t db_AppSize = 0;
  int32_t db_FPS = 0;
  int32_t db_Latency = 0;
  int32_t db_CameraModule = 0;
  int32_t db_CustomFeature = 0;
};

class SQLParamHandler {
 public:
  SQLParamHandler();
  ~SQLParamHandler();

  bool init(const std::string dbPath);

  void release();
  bool readTable(bool isAllowOlderParams = false,
                 const char *dbTableName = nullptr);

  int getErrorCode() { return m_errCode; }
  const char *getErrorMsg() { return m_errMsg.c_str(); }

  std::shared_ptr<SQLTrackingParam> getParamByDBKeys(
      const SQLDBParamMapKeys *dbkeys, int *pErrorCount);
  std::shared_ptr<SQLTrackingParam> getParamByID(int id);
  std::shared_ptr<SQLTrackingParam> getParamByName(const char *name);

  // Utilities
  static bool endsWith(const std::string target, const std::string ending);
  static bool checkExists(const char *path);
  static const char *getPathInstall();
  static std::string getDBPath(const char *strPathInstall = nullptr);

 private:
  int m_errCode = 0;
  std::string m_errMsg;

  std::string m_tableName;
  sqlite3 *m_pSQL = nullptr;
  std::vector<std::shared_ptr<SQLTrackingParam>> m_vParamList;
};

#endif  // AAA_COMMON_AITRACKING_MGR_PARAMETERS_PARAM_HANDLER_H_
