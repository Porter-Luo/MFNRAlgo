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

#define LOG_TAG "mtkcam-aaa-util"
//
#include <dirent.h>
#include <mtkcam-interfaces/utils/TuningUtils/CommonRule.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileReadRule.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <stdio.h>
#include <cstring>
#include <fstream>
#include <string>
#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#if MTK_DP_VERSION
#include "debug_exif/dbg_isp_param.h"
#endif
#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/sys/IFileCache.h>
#include <vector>
#include <utility>
#include <memory>


/*
 *
 ******************************************************************************/
//
CAM_ULOG_DECLARE_MODULE_ID(MOD_TUNING_UTIL_BASIC);
namespace NSCam {
namespace TuningUtils {

static inline void removeRedundancy(std::string* pStr) {
  std::string::size_type i = 0;
  i = pStr->find_first_of(";", i);
  *pStr = pStr->substr(i + 1, pStr->length());
  i = 0;
  while (i < pStr->length()) {
    i = pStr->find_first_of("\n\r ", i);
    if (i == std::string::npos) {
      break;
    }
    pStr->erase(i);
  }
}
static inline void Extract_Tuning_CFG(std::string* pStr,
                                      TUNING_CFG_T* pTuning_cfg) {
  std::string::size_type i = 0;
  i = pStr->find_first_of(",");
  pTuning_cfg->str_format = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of(",");
  pTuning_cfg->str_reqNum = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of(";");
  pTuning_cfg->str_ispProfile = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of("\n\r");
  pTuning_cfg->str_answer = pStr->substr(0, i);
}

static inline void Extract_readinfo(int reqNum,
                                    const char* ispProfile,
                                    TUNING_CFG_T* pReadInfo,
                                    ETuningFormat_T format) {
  char str_reqNum[50];
  int err = snprintf(str_reqNum, sizeof(str_reqNum), "%04d", reqNum);
  if (err >= 0 && err < 50) {
    pReadInfo->str_reqNum.assign(str_reqNum);
  } else {
    CAM_ULOGMW("Get str_reqNum fail! pReadInfo->str_reqNum is not assigned!");
  }

  if (ispProfile) {
    pReadInfo->str_ispProfile.assign(ispProfile);
  } else {
    CAM_ULOGMW("ispProfile is nullptr! can not convert to string!");
  }

  switch (format) {
    case E_Lsc_Output: {
      pReadInfo->str_format.assign("lsc");
      pReadInfo->str_usage.assign("workaround");
      break;
    }
    case E_Tuning_Output: {
      pReadInfo->str_format.assign("tuning");
      pReadInfo->str_usage.assign("workaround");
      break;
    }
    case E_MFB_Output: {
      pReadInfo->str_format.assign("mfb");
      break;
    }
    case E_MFBTBL_Output: {
      pReadInfo->str_format.assign("mfb_tbl");
      break;
    }
    case E_MSS_Output: {
      pReadInfo->str_format.assign("mss");
      break;
    }
    case E_LTM_CURVE_Output: {
      pReadInfo->str_format.assign("ltm");
      pReadInfo->str_usage.assign("workaround");
      break;
    }
    case E_YNR_MAP_Output: {
      pReadInfo->str_format.assign("ynr_map");
      pReadInfo->str_usage.assign("workaround");
      break;
    }
    case E_FD_DATA_Output: {
      pReadInfo->str_format.assign("face_info");
      break;
    }

    default:
      break;
  }
}

static inline bool Extract_File(int reqNum,
                                const char* ispProfile,
                                char* filename,
                                int filesize,
                                const char* /* pUserStrin */,
                                ETuningFormat_T format) {
  MBOOL ret = MTRUE;
  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");

  std::ifstream infile(_config);
  std::string str("default");
  char* ptr = filename;
  TUNING_CFG_T readInfo;
  Extract_readinfo(reqNum, ispProfile, &readInfo, format);

  while (std::getline(infile, str)) {
    TUNING_CFG_T cfg;
    Extract_Tuning_CFG(&str, &cfg);
    MBOOL bCheckReq =
        ((std::string::npos != cfg.str_ispProfile.find("MFNR")) ||
         (std::string::npos != cfg.str_ispProfile.find("AINR_MainYUV")) ||
         (std::string::npos != cfg.str_ispProfile.find("DSDN_MSF")) ||
         (std::string::npos != cfg.str_ispProfile.find("Preview")));

    if (cfg.str_format.compare(readInfo.str_format) == 0) {  // format
      if (cfg.str_ispProfile.compare(readInfo.str_ispProfile) == 0) {
        if (cfg.str_reqNum.compare(readInfo.str_reqNum) == 0 || !bCheckReq) {
          str = cfg.str_answer;
          break;
        }
      }
    }
  }
  if ((std::string::npos !=
       str.find("default"))) {  // should not be default value
    CAM_ULOGMD("[%s] file path not found in config", __FUNCTION__);
    ret = MFALSE;
  } else {
    std::ifstream file(str.c_str());
    int err = snprintf(ptr, filesize, "%s", str.c_str());
    if (err < 0 || err >= filesize) {
      CAM_ULOGMW("Get filename fail!");
    }
    if (file.good()) {
      CAM_ULOGMD("[%s] file exist(%s)", __FUNCTION__, str.c_str());
      ret = MTRUE;
    } else {
      CAM_ULOGMD("[%s] file not found(%s)", __FUNCTION__, str.c_str());
      ret = MFALSE;
    }
  }
  return ret;
}

static inline void Extract_Tuning_CFG_AINR(std::string* pStr,
                                           TUNING_CFG_T* pTuning_cfg) {
  std::string::size_type i = 0;
  i = pStr->find_first_of(",");
  pTuning_cfg->str_format = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of(",");
  pTuning_cfg->str_reqNum = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of(",");
  pTuning_cfg->str_usage = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of(";");
  pTuning_cfg->str_ispProfile = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of("\n\r");
  pTuning_cfg->str_answer = pStr->substr(0, i);
}

FileReadRule::FileReadRule() {}
bool FileReadRule::getFile_RAW(int reqNum,
                               const char* ispProfile,
                               mcam::IImageBuffer* pbuf,
                               const char* pUserString,
                               int /* SensorID */) {
  MBOOL ret = MTRUE;
  if (!isREADEnable(pUserString)) {
    return MFALSE;
  }

  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pbuf(%p) pUserString(%s)",
             __FUNCTION__, reqNum, ispProfile, pbuf, pUserString);

  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");
  std::ifstream infile(_config);
  std::string str("default");
  std::string str_format("raw");
  std::string str_ispProfile;

  if (ispProfile) {  // add char* nullptr check for Coverity
    str_ispProfile = ispProfile;
  } else {
    CAM_ULOGMW("[%s] ispProfile is nullptr! str_ispProfile is not assigned!",
               __FUNCTION__);
  }

  char str_reqNum[50];
  int err = snprintf(str_reqNum, sizeof(str_reqNum), "%04d", reqNum);
  if (err < 0 || err >= 50) {
    CAM_ULOGMW("Get str_reqNum fail!");
  }

  while (std::getline(infile, str)) {
    std::string::size_type i = 0;
    i = str.find_first_of(",", i);
    if (str.substr(0, i).compare(str_format) == 0) {  // format
      str = str.substr(i + 1, str.length());
      i = str.find_first_of(",", i);
      if ((std::string::npos != str_ispProfile.find("MFNR"))) {
        // mfnr needs check req
        if (str.substr(0, i).compare(str_reqNum) == 0) {
          removeRedundancy(&str);
          break;
        }
      } else {
        removeRedundancy(&str);
        break;
      }
    }
  }

  if ((std::string::npos != str.find("default"))) {
    // should not be default value
    CAM_ULOGMD("[%s] Fail find imgo path in config", __FUNCTION__);
    ret = MFALSE;
  } else {
    CAM_ULOGMD("[%s] Load imgo from (%s)", __FUNCTION__, str.c_str());
    pbuf->unlockBuf(pUserString);
    ret = pbuf->loadFromFile(str.c_str());
    if (!ret)
      CAM_ULOGMD("[%s] Fail to load imgo from (%s)", __FUNCTION__, str.c_str());
    const auto __usage =
        (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
         mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
         mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    pbuf->lockBuf(pUserString, __usage);
    pbuf->syncCache();
  }
  return ret;
}

bool FileReadRule::getFile_WarpingRaw(int reqNum,
                                      const char* ispProfile,
                                      mcam::IImageBuffer* pbuf,
                                      const char* pUserString,
                                      const char* pBufString,
                                      int /* SensorID */) {
  MBOOL ret = MTRUE;
  if (!isREADEnable(pUserString))
    return MFALSE;

  CAM_ULOGMD(
      "[%s] reqNum(%d) ispProfile(%s) pbuf(%p) pUserString(%s), pBufString(%s)",
      __FUNCTION__, reqNum, ispProfile, pbuf, pUserString, pBufString);

  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");
  std::ifstream infile(_config);
  std::string str("default");
  std::string str_format("packed_word");
  std::string str_ispProfile;
  std::string str_usage;

  if (ispProfile) {
    str_ispProfile = ispProfile;
  } else {
    CAM_ULOGMW("[%s] ispProfile is nullptr! str_ispProfile is not assigned!",
               __FUNCTION__);
  }
  if (pUserString) {
    str_usage = pUserString;
  } else {
    CAM_ULOGMW("[%s] pUserString is nullptr! str_usage is not assigned!",
               __FUNCTION__);
  }

  while (std::getline(infile, str)) {
    TUNING_CFG_T cfg;
    Extract_Tuning_CFG_AINR(&str, &cfg);

    // CAM_ULOGMD("cfg str_format(%s), str_req(%s) str_profile(%s)
    // str_usage(%s)",
    //    cfg.str_format.c_str(), cfg.str_reqNum.c_str(),
    //    cfg.str_ispProfile.c_str(), cfg.str_usage.c_str());

    if (cfg.str_format.compare(str_format) == 0) {  // format
      if (cfg.str_usage.compare(str_usage) == 0) {
        str = cfg.str_answer;
        break;
      }
    }
  }

  // should not be default value
  if ((std::string::npos != str.find("default"))) {
    CAM_ULOGMD("[%s] Fail find WarpingRaw path in config", __FUNCTION__);
    ret = MFALSE;
  } else {
    CAM_ULOGMD("[%s] Load WarpingRaw from (%s)", __FUNCTION__, str.c_str());
    pbuf->unlockBuf(pBufString);
    ret = pbuf->loadFromFile(str.c_str());
    if (!ret)
      CAM_ULOGMD("[%s] Fail to load WarpingRaw from (%s)", __FUNCTION__,
                 str.c_str());
    const auto __usage =
        (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
         mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
         mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    pbuf->lockBuf(pBufString, __usage);
    pbuf->syncCache();
  }

  return ret;
}

bool FileReadRule::getFile_LCSO(int reqNum,
                                const char* ispProfile,
                                mcam::IImageBuffer* pbuf,
                                const char* pUserString,
                                int /* SensorID */) {
  MBOOL ret = MTRUE;
  if (!isREADEnable(pUserString))
    return MFALSE;

  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pbuf(%p) pUserString(%s)",
             __FUNCTION__, reqNum, ispProfile, pbuf, pUserString);

  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");
  std::ifstream infile(_config);
  std::string str("default");
  std::string str_format("lcso");
  std::string str_ispProfile;
  if (ispProfile) {
    str_ispProfile = ispProfile;
  } else {
    CAM_ULOGMW("[%s] ispProfile is nullptr! str_ispProfile is not assigned!",
               __FUNCTION__);
  }

  char str_reqNum[50] = {'\0'};
  int err = snprintf(str_reqNum, sizeof(str_reqNum), "%04d", reqNum);
  if (err < 0 || err >= 50) {
    CAM_ULOGMW("Get str_reqNum fail!");
  }

  while (std::getline(infile, str)) {
    std::string::size_type i = 0;
    i = str.find_first_of(",", i);
    if (str.substr(0, i).compare(str_format) == 0) {  // format
      str = str.substr(i + 1, str.length());
      i = str.find_first_of(",", i);
      if ((std::string::npos != str_ispProfile.find("MFNR"))) {
        // mfnr needs check req
        if (str.substr(0, i).compare(str_reqNum) == 0) {
          removeRedundancy(&str);
          break;
        }
      } else {
        removeRedundancy(&str);
        break;
      }
    }
  }

  // should not be default value
  if ((std::string::npos != str.find("default"))) {
    CAM_ULOGMD("[%s] Fail find LCSO path in config", __FUNCTION__);
    ret = MFALSE;
  } else {
    CAM_ULOGMD("[%s] Load LCSO from (%s)", __FUNCTION__, str.c_str());
    pbuf->unlockBuf(pUserString);
    ret = pbuf->loadFromFile(str.c_str());
    if (!ret)
      CAM_ULOGMD("[%s] Fail to load LCSO from (%s)", __FUNCTION__, str.c_str());
    const auto __usage =
        (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
         mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
         mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    pbuf->lockBuf(pUserString, __usage);
    pbuf->syncCache();
  }
  return ret;
}
bool FileReadRule::getFile_LSC(int reqNum,
                               const char* ispProfile,
                               char* filename,
                               int filesize,
                               const char* pUserString) {
  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s)", __FUNCTION__,
             reqNum, ispProfile, pUserString);
  return Extract_File(reqNum, ispProfile, filename, filesize, pUserString,
                      E_Lsc_Output);
}

bool FileReadRule::getFile_FD_DATA(int reqNum,
                                   const char* ispProfile,
                                   char* filename,
                                   int filesize,
                                   const char* pUserString) {
  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s)", __FUNCTION__,
             reqNum, ispProfile, pUserString);
  return Extract_File(reqNum, ispProfile, filename, filesize, pUserString,
                      E_FD_DATA_Output);
}

bool FileReadRule::getFile_RRZO(int reqNum,
                                const char* ispProfile,
                                mcam::IImageBuffer* pbuf,
                                const char* pUserString,
                                int /* SensorID */) {
  MBOOL ret = MTRUE;
  if (!isREADEnable(pUserString))
    return MFALSE;

  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pbuf(%p) pUserString(%s)",
             __FUNCTION__, reqNum, ispProfile, pbuf, pUserString);

  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");
  std::ifstream infile(_config);
  std::string str("default");
  std::string str_format("rrzo");
  std::string str_ispProfile;

  if (ispProfile) {
    str_ispProfile = ispProfile;
  } else {
    CAM_ULOGMW("[%s] ispProfile is nullptr! str_ispProfile is not assigned!",
               __FUNCTION__);
  }

  char str_reqNum[50] = {'\0'};
  int err = snprintf(str_reqNum, sizeof(str_reqNum), "%04d", reqNum);
  if (err < 0 || err >= 50) {
    CAM_ULOGMW("Get str_reqNum fail!");
  }

  while (std::getline(infile, str)) {
    std::string::size_type i = 0;
    i = str.find_first_of(",", i);
    if (str.substr(0, i).compare(str_format) == 0) {  // format
      str = str.substr(i + 1, str.length());
      i = str.find_first_of(",", i);
      if ((std::string::npos != str_ispProfile.find("MFNR"))) {
        // mfnr needs check req
        if (str.substr(0, i).compare(str_reqNum) == 0) {
          removeRedundancy(&str);
          break;
        }
      } else {
        removeRedundancy(&str);
        break;
      }
    }
  }

  // should not be default value
  if ((std::string::npos != str.find("default"))) {
    CAM_ULOGMD("[%s] Fail to find RRZO path in config", __FUNCTION__);
    ret = MFALSE;
  } else {
    CAM_ULOGMD("[%s] Load RRZO from (%s)", __FUNCTION__, str.c_str());
    pbuf->unlockBuf(pUserString);
    ret = pbuf->loadFromFile(str.c_str());
    if (!ret)
      CAM_ULOGMD("[%s] Fail to load RRZO from (%s)", __FUNCTION__, str.c_str());
    const auto __usage =
        (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
         mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
         mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    pbuf->lockBuf(pUserString, __usage);
    pbuf->syncCache();
  }
  return ret;
}

bool FileReadRule::getFile_LPCNR_TUNING(int reqNum,
                                        const char* ispProfile,
                                        char* filename,
                                        int filesize,
                                        const char* pUserString) {
  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s)", __FUNCTION__,
             reqNum, ispProfile, pUserString);

  MBOOL ret = MTRUE;
  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");
  std::ifstream infile(_config);
  std::string str("default");
  std::string str_ispProfile;

  // add char* nullptr check for Coverity
  if (ispProfile) {
    str_ispProfile = ispProfile;
  } else {
    CAM_ULOGMW("[%s] ispProfile is nullptr! str_ispProfile is not assigned!",
               __FUNCTION__);
  }
  std::string str_usage;
  char* ptr = filename;
  char str_reqNum[50];
  int err_str_reqNum = snprintf(str_reqNum, sizeof(str_reqNum), "%04d", reqNum);
  if (err_str_reqNum < 0 || err_str_reqNum >= 50) {
    CAM_ULOGMW("Get str_reqNum fail!");
  }

  while (std::getline(infile, str)) {
    if (pUserString != NULL) {
      TUNING_CFG_T cfg;
      Extract_Tuning_CFG(&str, &cfg);
      str_usage = pUserString;
      if (cfg.str_format.compare(str_usage) == 0) {  // format
        if ((std::string::npos != cfg.str_ispProfile.find("MFNR"))) {
          if (cfg.str_ispProfile.compare(str_ispProfile) == 0) {
            if (cfg.str_reqNum.compare(str_reqNum) == 0) {
              str = cfg.str_answer;
              break;
            }
          }
        } else {
          if (cfg.str_ispProfile.compare(str_ispProfile) == 0) {
            str = cfg.str_answer;
            break;
          }
        }
      }
    }
  }

  // should not be default value
  if ((std::string::npos != str.find("default"))) {
    CAM_ULOGMD("[%s] file path not found in config", __FUNCTION__);
    ret = MFALSE;
  } else {
    std::ifstream file(str.c_str());
    int err = snprintf(ptr, filesize, "%s", str.c_str());
    if (err < 0 || err >= filesize) {
      CAM_ULOGMW("Get filename fail!");
    }
    if (file.good()) {
      CAM_ULOGMD("[%s] file exist(%s)", __FUNCTION__, str.c_str());
      ret = MTRUE;
    } else {
      CAM_ULOGMD("[%s] file not found(%s)", __FUNCTION__, str.c_str());
      ret = MFALSE;
    }
  }
  return ret;
}

bool FileReadRule::getFile_P2TUNING(int reqNum,
                                    const char* ispProfile,
                                    char* filename,
                                    int filesize,
                                    const char* pUserString) {
  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s)", __FUNCTION__,
             reqNum, ispProfile, pUserString);
  return Extract_File(reqNum, ispProfile, filename, filesize, pUserString,
                      E_Tuning_Output);
}

bool FileReadRule::getFile_LTMCURVE(int reqNum,
                                    const char* ispProfile,
                                    char* filename,
                                    int filesize,
                                    const char* pUserString) {
  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s)", __FUNCTION__,
             reqNum, ispProfile, pUserString);
  return Extract_File(reqNum, ispProfile, filename, filesize, pUserString,
                      E_LTM_CURVE_Output);
}

bool FileReadRule::getFile_MFB(int reqNum,
                               const char* ispProfile,
                               char* filename,
                               int filesize,
                               const char* pUserString) {
  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s)", __FUNCTION__,
             reqNum, ispProfile, pUserString);
  return Extract_File(reqNum, ispProfile, filename, filesize, pUserString,
                      E_MFB_Output);
}

bool FileReadRule::getFile_MFB(FILE_DUMP_NAMING_HINT* pHint,
                               char* filename,
                               int filesize,
                               const char* pUserString) {
  const char* strIspProfileName = NULL;
  strIspProfileName =
      getIspProfileName((NSIspTuning::EIspProfile_T)pHint->IspProfile);
  std::string strispProfileName_prefix = "EIspProfile_";
  std::string strispProfileName;
  if (strIspProfileName) {
    strispProfileName = strIspProfileName;
  } else {
    CAM_ULOGMW(
        "strIspProfileName is nullptr! strispProfileName is not assigned!");
  }
  std::string str_ispProfile = strispProfileName_prefix + strispProfileName;

  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s)", __FUNCTION__,
             pHint->RequestNo, str_ispProfile.c_str(), pUserString);
  return Extract_File(pHint->RequestNo, str_ispProfile.c_str(), filename,
                      filesize, pUserString, E_MFB_Output);
}
bool FileReadRule::getFile_MFB_TBL(FILE_DUMP_NAMING_HINT* pHint,
                                   char* filename,
                                   int filesize,
                                   const char* pUserString) {
  const char* strIspProfileName = NULL;
  strIspProfileName =
      getIspProfileName((NSIspTuning::EIspProfile_T)pHint->IspProfile);
  std::string strispProfileName_prefix = "EIspProfile_";
  std::string strispProfileName;
  if (strIspProfileName) {
    strispProfileName = strIspProfileName;
  } else {
    CAM_ULOGMW(
        "strIspProfileName is nullptr! strispProfileName is not assigned!");
  }
  std::string str_ispProfile = strispProfileName_prefix + strispProfileName;

  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s)", __FUNCTION__,
             pHint->RequestNo, str_ispProfile.c_str(), pUserString);
  return Extract_File(pHint->RequestNo, str_ispProfile.c_str(), filename,
                      filesize, pUserString, E_MFBTBL_Output);
}
bool FileReadRule::getFile_MSS(FILE_DUMP_NAMING_HINT* pHint,
                               char* filename,
                               int filesize,
                               const char* pUserString) {
  const char* strIspProfileName = NULL;
  strIspProfileName =
      getIspProfileName((NSIspTuning::EIspProfile_T)pHint->IspProfile);
  std::string strispProfileName_prefix = "EIspProfile_";
  std::string strispProfileName;
  if (strIspProfileName) {
    strispProfileName = strIspProfileName;
  } else {
    CAM_ULOGMW(
        "strIspProfileName is nullptr! strispProfileName is not assigned!");
  }
  std::string str_ispProfile = strispProfileName_prefix + strispProfileName;

  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s)", __FUNCTION__,
             pHint->RequestNo, str_ispProfile.c_str(), pUserString);
  return Extract_File(pHint->RequestNo, str_ispProfile.c_str(), filename,
                      filesize, pUserString, E_MSS_Output);
}
bool FileReadRule::getFile_YUV(int reqNum,
                               const char* ispProfile,
                               mcam::IImageBuffer* pbuf,
                               const char* pUserString,
                               YUV_PORT type,
                               int /* SensorID */) {
  if (!isREADEnable(pUserString))
    return MFALSE;
  else if (type != YUV_PORT_IMG3O)
    return MFALSE;

  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s) yuv_port(%d)",
             __FUNCTION__, reqNum, ispProfile, pUserString, type);

  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");
  std::ifstream infile(_config);
  std::string str("default");
  std::string str_format("img3o");
  std::string str_ispProfile;

  if (ispProfile) {
    str_ispProfile = ispProfile;
  } else {
    CAM_ULOGMW("[%s] ispProfile is nullptr! str_ispProfile is not assigned!",
               __FUNCTION__);
  }

  char str_reqNum[50];
  int err = snprintf(str_reqNum, sizeof(str_reqNum), "%04d", reqNum);
  if (err < 0 || err >= 50) {
    CAM_ULOGMW("Get str_reqNum fail!");
  }

  while (std::getline(infile, str)) {
    std::string::size_type i = 0;
    i = str.find_first_of(",", i);
    if (str.substr(0, i).compare(str_format) == 0) {  // format
      removeRedundancy(&str);
      CAM_ULOGMD("DEBUG load yuv from %s", str.c_str());
      pbuf->saveToFile(str.c_str());
      break;
    }
  }
  return MTRUE;
}
int FileReadRule::getFile_uniqueKey(
    const char* /* pUserString */, int /* SensorID */) {
  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");
  std::ifstream infile(_config);
  std::string str;
  std::string str_format("uniqueKey");

  while (std::getline(infile, str)) {
    if (std::string::npos != str.find(str_format)) {  // format
      removeRedundancy(&str);
      CAM_ULOGMD("[%s] DEBUG uniqueKey from %d", __FUNCTION__,
                 atoi(str.c_str()));
      return atoi(str.c_str());
    }
  }
  return 0;
}
int get_raw_stride(const char* /* pUserString */, int /* SensorID = 0 */) {
  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");
  std::ifstream infile(_config);
  std::string str;
  std::string str_format("raw_stride");

  while (std::getline(infile, str)) {
    if (std::string::npos != str.find(str_format)) {  // format
      removeRedundancy(&str);
      CAM_ULOGMD("get_raw_stride from %d", atoi(str.c_str()));
      return atoi(str.c_str());
    }
  }
  return 0;
}

int FileReadRule::getFile_requestNo(
    const char* /* pUserString */, int /* SensorID */) {
  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");
  std::ifstream infile(_config);
  std::string str;
  std::string str_format("requestNo");

  while (std::getline(infile, str)) {
    if (std::string::npos != str.find(str_format)) {  // format
      removeRedundancy(&str);
      CAM_ULOGMD("DEBUG uniqueKey from %d", atoi(str.c_str()));
      return atoi(str.c_str());
    }
  }
  return 0;
}

bool FileReadRule::isREADEnable(const char* /* pUserString */) {
  int _dump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.dumpin.en", 0);
  if ((_dump & 0x2) == 2)
    return true;
  else
    return false;
}
bool FileReadRule::isDumpEnable(const char* /* pUserString */) {
  int _dump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.dumpin.en", 0);
  if ((_dump & 0x1) == 1)
    return true;
  else
    return false;
}

bool DumpRegForDP(const char* fname, const char* pReg, int fsize) {
  char strDump[512] = {'\0'};
  int err = snprintf(strDump, sizeof(strDump), "%s", fname);
  if (err < 0) {
    CAM_ULOGMW("[%s] Get strDump fail!", __FUNCTION__);
  }

  MUINT32 u4TableSize = (fsize / 4) + 1;
  MUINT32 u4HwVersion = MTK_DP_VERSION;

  std::shared_ptr<IFileCache> fidDump;
  fidDump = IFileCache::open(strDump);

  CAM_ULOGMW("[%s] open file for %s", __FUNCTION__, strDump);

  if (fidDump->write(&u4TableSize, sizeof(u4TableSize)) !=
      sizeof(u4TableSize)) {
    CAM_ULOGMW("[%s] write config error to %s", __FUNCTION__, strDump);
    return false;
  }
  if (fidDump->write(&u4HwVersion, sizeof(u4HwVersion)) !=
      sizeof(u4HwVersion)) {
    CAM_ULOGMW("[%s] write config error to %s", __FUNCTION__, strDump);
    return false;
  }
  if (fidDump->write(pReg, fsize) != fsize) {
    CAM_ULOGMW("[%s] write config error to %s", __FUNCTION__, strDump);
    return false;
  }
  return true;
}

bool FileReadRule::DumpP2ForDP(const char* fname,
                               const char* pP2Reg,
                               int fsize) {
#if MTK_DP_VERSION

  if (pP2Reg == NULL) {
    CAM_ULOGMD("input pointer is NULL");
    return false;
  }

  return DumpRegForDP(fname, pP2Reg, fsize);

#else
  fname;
  pP2Reg;
  fsize;
  return false;
#endif
}

bool FileReadRule::DumpP1ForDP(const char* fname,
                               const char* pP1Reg,
                               int fsize) {
#if MTK_DP_VERSION

  char strDump[512] = {'\0'};
  MINT32 err = snprintf(strDump, sizeof(strDump), "%s_p1.reg", fname);
  if (err < 0)
    CAM_ULOGMW("Fail to get strDump!");

  if (pP1Reg == NULL) {
    CAM_ULOGMD("input pointer is NULL");
    return false;
  }

  return DumpRegForDP(strDump, pP1Reg, fsize);
#else
  fname;
  pP1Reg;
  fsize;
  return false;
#endif
}

bool FileReadRule::DumpMfbForDP(const char* fname,
                                const char* pReg,
                                int fsize) {
#if MTK_DP_VERSION
  if (pReg == NULL) {
    CAM_ULOGMD("MFB input pointer is NULL");
    return false;
  }
  char strDump[512] = {'\0'};
  MINT32 err = snprintf(strDump, sizeof(strDump), "%s_mfb.reg", fname);
  if (err < 0)
    CAM_ULOGMW("Fail to get strDump!");

  return DumpRegForDP(strDump, pReg, fsize);
#else
  fname;
  pReg;
  fsize;
  return false;
#endif
}

bool FileReadRule::DumpMssForDP(const char* fname,
                                const char* pReg,
                                int fsize) {
#if MTK_DP_VERSION
  if (pReg == NULL) {
    CAM_ULOGMD("MSS input pointer is NULL");
    return false;
  }

  char strDump[512] = {'\0'};
  MINT32 err = snprintf(strDump, sizeof(strDump), "%s_mss.reg", fname);
  if (err < 0)
    CAM_ULOGMW("Fail to get strDump!");
  return DumpRegForDP(strDump, pReg, fsize);

#else
  fname;
  pReg;
  fsize;
  return false;
#endif
}

bool FileReadRule::getFile_YNR_MAP(int reqNum,
                                   const char* ispProfile,
                                   mcam::IImageBuffer* pbuf,
                                   const char* pUserString,
                                   int /* SensorID */) {
  MBOOL ret = MTRUE;
  if (!isREADEnable(pUserString))
    return MFALSE;

  std::string str("default");
  char strDump[512] = {'\0'};

  CAM_ULOGMD("[%s] reqNum(%d) ispProfile(%s) pUserString(%s) pbuf(%p)",
             __FUNCTION__, reqNum, ispProfile, pUserString, pbuf);
  Extract_File(reqNum, ispProfile, strDump, sizeof(strDump), pUserString,
               E_YNR_MAP_Output);
  str.assign(strDump);

  if ((std::string::npos != str.find("default"))) {
    CAM_ULOGMD("[%s] Fail find YNR_MAP path in config", __FUNCTION__);
    ret = MFALSE;
  } else {
    CAM_ULOGMD("[%s] Load YNR_MAP from (%s)", __FUNCTION__, str.c_str());
    pbuf->unlockBuf(pUserString);
    ret = pbuf->loadFromFile(str.c_str());
    if (!ret)
      CAM_ULOGMD("[%s] Fail to load YNR_MAP from (%s)", __FUNCTION__,
                 str.c_str());
    const auto __usage =
        (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
         mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
         mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    pbuf->lockBuf(pUserString, __usage);
    pbuf->syncCache();
  }
  return ret;
}

bool FileReadRule::on_device_dump_file_rename(int reqNum,
                                              const char* ispProfile,
                                              FILE_DUMP_NAMING_HINT* pHint,
                                              const char* pUserString) {
  if (!isREADEnable(pUserString))
    return MFALSE;
  char _config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.dumpin.path.config", _config, "");
  std::ifstream infile(_config);
  std::string str;
  std::string str_format("frameNo");
  std::string str_ispProfile;
  if (ispProfile)  // add nullptr check for Coverity
    str_ispProfile = ispProfile;
  else
    CAM_ULOGMW("[%s] ispProfile is nullptr! str_ispProfile is not assigned",
               __FUNCTION__);

  char str_reqNum[50] = {'\0'};
  int err = snprintf(str_reqNum, sizeof(str_reqNum), "%04d", reqNum);
  if (err >= 0 && err < sizeof(str_reqNum)) {
    while (std::getline(infile, str)) {
      TUNING_CFG_T cfg;
      Extract_Tuning_CFG(&str, &cfg);

      if (cfg.str_format.compare(str_format) == 0) {  // format
        if ((std::string::npos != cfg.str_ispProfile.find("MFNR"))) {
          if (cfg.str_reqNum.compare(str_reqNum) == 0) {
            str = cfg.str_answer;
            break;
          }
        } else {
          if (cfg.str_format.compare(str_format) == 0) {
            str = cfg.str_answer;
            break;
          }
        }
      }
    }
  } else {
    CAM_ULOGMW("[%s] Convert reqNum to string fail!", __FUNCTION__);
  }
  pHint->FrameNo = atoi(str.c_str());
  pHint->UniqueKey = getFile_uniqueKey("on_device_dump_file_rename", 0);
  pHint->RequestNo = getFile_requestNo("on_device_dump_file_rename", 0);
  return MTRUE;
}

/*******************************************************
 *   for re-preocess function
 *******************************************************/
static std::vector<TUNING_REPROCESS_CFG_T> m_vRepocInfo;
static std::mutex m_Lock;

#define DUMP_FOLDER "data/vendor/camera_dump/"
static inline void Extract_Reproc_CFG(std::string* pStr,
                                      TUNING_REPROCESS_CFG_T* pReproc_cfg) {
  std::string strFormat;
  std::string strReqNum;
  std::string strIspProfile;
  std::string strFile;

  std::string::size_type i = 0;
  i = pStr->find_first_of(",");
  strFormat = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of(",");
  strReqNum = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of(";");
  strIspProfile = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of("\n\r");
  strFile = pStr->substr(0, i);

  pReproc_cfg->u4CfgReqNum = std::stoi(strReqNum);
  pReproc_cfg->strIspProfile = strIspProfile;

  if (std::string::npos != strFormat.find("nr3d"))
    pReproc_cfg->mapNr3dEnable.insert(
        std::pair<std::string, int>(strFormat, std::stoi(strFile)));
  else if (std::string::npos == strFormat.find("frameNo"))
    pReproc_cfg->mapFiles.insert(
        std::pair<std::string, std::string>(strFormat, strFile));
  CAM_ULOGMD("[%s] Format(%s), ReqNum(%d), IspProfile(%s), File(%s)",
             __FUNCTION__, strFormat.c_str(), pReproc_cfg->u4CfgReqNum,
             pReproc_cfg->strIspProfile.c_str(), strFile.c_str());
}

static inline void Extract_Reproc_CFG(std::string* pStr,
                                      std::string* pStrUniquekey,
                                      unsigned int* pStride) {
  std::string strFormat;
  std::string strValue;

  std::string::size_type i = 0;
  i = pStr->find_first_of(";");
  strFormat = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of("\n\r");
  strValue = pStr->substr(0, i);

  if (std::string::npos != strFormat.find("uniqueKey"))
    *pStrUniquekey = strValue;
  else if (std::string::npos != strFormat.find("raw_stride"))
    *pStride = atoi(strValue.c_str());
  CAM_ULOGMD("[%s] Format(%s), Value(%s)", __FUNCTION__, strFormat.c_str(),
             strValue.c_str());
}

static inline int getdir(std::string strDir, std::vector<std::string>& files) {
  DIR* dp;
  struct dirent* dirp;
  if ((dp = opendir(strDir.c_str())) == NULL) {
    CAM_ULOGMD("[%s]Error(%d) opening : %s", __FUNCTION__, errno,
               strDir.c_str());
    return errno;
  }
  while ((dirp = readdir(dp)) != NULL) {
    files.push_back(std::string(dirp->d_name));
  }
  closedir(dp);
  return 0;
}

bool FileReadRule::initReprocInfo() {
  std::lock_guard<std::mutex> lock(m_Lock);
  char config[1024] = {'\0'};
  ::NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.reprocess.config", config, "");

  std::ifstream infile(config);
  std::string str;

  std::string sBegin = "{";
  std::string sEnd = "}";
  std::string sEndOfFrame = "<END_OF_FRAME>";
  std::string sCommentOut = "//";

  std::string sUniqueKey;
  unsigned int u4Stride = 0;

  bool isParsing = false;
  TUNING_REPROCESS_CFG_T* pReproc_cfg = new TUNING_REPROCESS_CFG_T();
  pReproc_cfg->u4CfgReqNum = 0;  // add initial value for Coverity
  while (std::getline(infile, str)) {
    if (std::string::npos != str.find(sBegin)) {
      isParsing = true;
    } else if (std::string::npos != str.find(sEnd)) {
      isParsing = false;
    } else if (isParsing) {
      if (std::string::npos == str.find(sCommentOut) && str.length() > 3) {
        if (std::string::npos != str.find(sEndOfFrame)) {
          CAM_ULOGMD(
              "[%s] ReqNum(%d), IspProfile(%s), NR3D size(%zu), File size(%zu)",
              __FUNCTION__, pReproc_cfg->u4CfgReqNum,
              pReproc_cfg->strIspProfile.c_str(),
              pReproc_cfg->mapNr3dEnable.size(), pReproc_cfg->mapFiles.size());
          m_vRepocInfo.push_back(*pReproc_cfg);
          delete pReproc_cfg;
          pReproc_cfg = new TUNING_REPROCESS_CFG_T();
        } else {
          Extract_Reproc_CFG(&str, pReproc_cfg);
        }
      }
    } else {
      Extract_Reproc_CFG(&str, &sUniqueKey, &u4Stride);
    }
  }

  if (pReproc_cfg->u4CfgReqNum != 0) {
    CAM_ULOGMD(
        "[%s] ReqNum(%d), IspProfile(%s), NR3D size(%zu), File size(%zu), "
        "UniqueKey(%s), Stride(%d)",
        __FUNCTION__, pReproc_cfg->u4CfgReqNum,
        pReproc_cfg->strIspProfile.c_str(), pReproc_cfg->mapNr3dEnable.size(),
        pReproc_cfg->mapFiles.size(), sUniqueKey.c_str(), u4Stride);
    m_vRepocInfo.push_back(*pReproc_cfg);
  }
  delete pReproc_cfg;

  for (int i = 0; i < m_vRepocInfo.size(); i++) {
    m_vRepocInfo[i].strCfgUniqueKey = sUniqueKey;
    m_vRepocInfo[i].u4CfgStride = u4Stride;
    m_vRepocInfo[i].pP1regBuffer = NULL;

    std::string sP1RegFile = m_vRepocInfo[i].mapFiles["p1reg"];
    std::ifstream infile(sP1RegFile.c_str());
    if (infile) {
      // get length of file:
      infile.seekg(0, infile.end);
      MINT32 i4Length = infile.tellg();
      infile.seekg(0, infile.beg);

      m_vRepocInfo[i].pP1regBuffer = new char[i4Length];

      // read data as a block:
      infile.read(m_vRepocInfo[i].pP1regBuffer, i4Length);

      if (infile)
        CAM_ULOGMD("[%s] pP1regBuffer[%d](0x%p,%d) version(%d)", __FUNCTION__,
                   i, m_vRepocInfo[i].pP1regBuffer, i4Length,
                   *(m_vRepocInfo[i].pP1regBuffer + 4));
      else
        CAM_ULOGMD("[%s] read count(%zd)", __FUNCTION__, infile.gcount());
      infile.close();
    }
  }
  if (m_vRepocInfo.size() == 0)
    return false;
  else
    return true;
}

bool FileReadRule::uninitReprocInfo() {
  std::lock_guard<std::mutex> lock(m_Lock);
  std::vector<std::string> vFiles = std::vector<std::string>();
  getdir(DUMP_FOLDER, vFiles);
  for (int i = 0; i < m_vRepocInfo.size(); i++) {
    char sCfgFileName[50] = {'\0'};
    char sCurFrmFileName[50] = {'\0'};
    int err_sCfgFileName = snprintf(
        sCfgFileName, sizeof(sCfgFileName), "%s-%04d-%04d",
        m_vRepocInfo[i].strCfgUniqueKey.c_str(),
        m_vRepocInfo[i].u4CfgReqNum, m_vRepocInfo[i].u4CfgReqNum);
    if (err_sCfgFileName < 0) {
      CAM_ULOGMW("Get sCfgFileName fail!");
    }
    int err_sCurFrmFileName =
        snprintf(sCurFrmFileName, sizeof(sCurFrmFileName), "%09d-%04d-%04d",
            m_vRepocInfo[i].rCurInfo.u4CurUniqueKey,
            m_vRepocInfo[i].rCurInfo.u4CurFrmNum,
            m_vRepocInfo[i].rCurInfo.u4CurReqNum);
    if (err_sCurFrmFileName < 0) {
      CAM_ULOGMW("Get sCurFrmFileName fail!");
    }
    CAM_ULOGMD("[%s] cfg(%s), curfrm(%s)", __FUNCTION__, sCfgFileName,
               sCurFrmFileName);
    for (int j = 0; j < vFiles.size(); j++) {
      if (std::string::npos != vFiles[j].find(sCurFrmFileName)) {
        std::string oldPath = DUMP_FOLDER + vFiles[j];

        std::string newPath = vFiles[j];
        newPath.replace(0, 19, sCfgFileName);
        newPath = DUMP_FOLDER + newPath;

        int result = rename(oldPath.c_str(), newPath.c_str());
        if (result == 0)
          CAM_ULOGMD("[%s] Renamed, file[%d] = (%s), new = (%s)", __FUNCTION__,
                     j, oldPath.c_str(), newPath.c_str());
        else
          CAM_ULOGMD("[%s] Fail, file[%d] = (%s), new = (%s)", __FUNCTION__, j,
                     oldPath.c_str(), newPath.c_str());
      }
    }
    if (m_vRepocInfo[i].pP1regBuffer != NULL)
      delete m_vRepocInfo[i].pP1regBuffer;
  }
  m_vRepocInfo.clear();
  return true;
}

bool FileReadRule::enableReproc() {
  int enable;
  enable = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.reprocess.enable", 0);
  return enable;
}

int FileReadRule::getReprocInfoSize() {
  std::lock_guard<std::mutex> lock(m_Lock);
  return m_vRepocInfo.size();
}

int FileReadRule::getReprocIndex(unsigned int u4MagicNum) {
  std::lock_guard<std::mutex> lock(m_Lock);
  for (int i = 0; i < m_vRepocInfo.size(); i++) {
    if (m_vRepocInfo.at(i).rCurInfo.u4MagicNum == u4MagicNum)
      return i;
  }
  return -1;
}
bool FileReadRule::getReprocInfo(unsigned int u4Index,
                                 TUNING_REPROCESS_CFG_T& rCfgInfo) {
  std::lock_guard<std::mutex> lock(m_Lock);
  if (u4Index >= m_vRepocInfo.size())
    return false;
  rCfgInfo = m_vRepocInfo.at(u4Index);
  return true;
}

bool FileReadRule::updateReprocInfo(unsigned int u4Index,
                                    const TUNING_CURRENT_INFO_T& rCurInfo) {
  std::lock_guard<std::mutex> lock(m_Lock);
  if (u4Index >= m_vRepocInfo.size())
    return false;
  m_vRepocInfo.at(u4Index).rCurInfo = rCurInfo;
  return true;
}

}  // namespace TuningUtils
}  // namespace NSCam
