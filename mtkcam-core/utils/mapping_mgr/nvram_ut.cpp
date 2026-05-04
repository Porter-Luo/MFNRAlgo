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

#if MTK_CAM_NEW_NVRAM_SUPPORT
#define LOG_TAG "nvram_ut"

#include <EModule_string.h>
#include <mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <camera_custom_nvram.h>

#include <assert.h>
#include <stdio.h>
#include <time.h>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <istream>
#include <mutex>
#include <thread>
#include <vector>
#include <string>
// #include <utils/Mutex.h>

#include "tuning_mapping/cam_idx_struct_ext.h"

#define PROPERTY_VALUE_MAX 92

#define NVRAM_UT_LOGD_IF(cond, ...)                            \
  do {                                                         \
    if ((cond)) {                                              \
      CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, __VA_ARGS__); \
    }                                                          \
  } while (0)

typedef struct {
  std::vector<std::vector<uint16_t>> comb;
  uint16_t index;
} COMB_TYPE;

std::vector<COMB_TYPE> goldenComb[EModule_NUM];

uint64_t ut_ok_cnt = 0;
uint64_t ut_ng_cnt = 0;

uint64_t ut_ok_cnt_curMod[EModule_NUM] = {0};
uint64_t ut_ng_cnt_curMod[EModule_NUM] = {0};
bool find_ambigious(uint16_t val_golden,
                    CAM_IDX_QRY_COMB_ISP7& qry,
                    int _CombIdx,
                    int modIdx) {
  bool bPreviousMatch = true;

  std::vector<COMB_TYPE>::iterator combIt;
  int CombIdx = 0;
  if ((modIdx < 0) || (modIdx >= EModule_NUM)) {
    CAM_ULOGE(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "[%s] Invalid modIdx(%d).", __FUNCTION__, modIdx);
    return false;
  }
  for (combIt = goldenComb[modIdx].begin(); combIt != goldenComb[modIdx].end();
       combIt++) {
    if (val_golden != combIt->index && _CombIdx > CombIdx) {
      bPreviousMatch = true;
      for (int dim = 0; dim < EDim_NUM; dim++) {  // loop through all dim
        uint16_t dim_in_qry = (uint16_t)qry.query[dim];
        for (int i = 0; i < combIt->comb[dim].size(); i++) {
        // check each vector in inComb.comb[dim]
          uint16_t val = combIt->comb[dim][i];
          int dim_size_in_comb = combIt->comb[dim].size();
          if (val == (uint16_t)-1)  // -1 , match all case
            break;
          if (val == dim_in_qry)
            break;
          if (i == (dim_size_in_comb -
                    1))  // last in dim, havn't break, no match, dim match fail
            bPreviousMatch = false;
        }
        if (!bPreviousMatch)  // no match in this dim, try next comb
          break;
      }
      if (bPreviousMatch)  // one comb is enough
        return true;
    }
    CombIdx++;
  }
  return false;
}
void do_DFS_userDefine(int dimIdx,
                       COMB_TYPE& inComb,
                       std::vector<uint16_t>& outComb,
                       IdxMgr* pMgr,
                       uint16_t modIdx,
                       int CombIdx,
                       int SensorDev) {
  if (dimIdx < EDim_NUM) {
    for (int i = 0; i < inComb.comb[dimIdx].size(); i++) {
      uint16_t val = inComb.comb[dimIdx][i];
      if (val == (uint16_t)-1) {
        assert(inComb.comb[dimIdx].size() == 1);
        val = 0;
      }
      outComb.push_back(val);
      do_DFS_userDefine(dimIdx + 1, inComb, outComb, pMgr, modIdx, CombIdx,
                        SensorDev);
      outComb.pop_back();
    }
  } else {
    uint16_t val_query;

    assert(outComb.size() == sizeof(ISP_IDX_QRY_COMB) / sizeof(int));

    CAM_IDX_QRY_COMB_ISP7 qry;
    int* out = reinterpret_cast<int*>(&qry);
    for (int i = 0; i < outComb.size(); i++) {
      out[i] = static_cast<int>(outComb[i]);
    }

    val_query =
        pMgr->query((MUINT32)SensorDev, (EModule_T)modIdx, qry, __FUNCTION__);

    uint16_t val_golden = inComb.index;

    if (val_query != val_golden &&
        (!find_ambigious(val_golden, qry, CombIdx, modIdx))) {
      ut_ng_cnt_curMod[modIdx]++;

      CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, "UT fail @ [");
      for (unsigned int i = 0; i < outComb.size(); i++) {
        CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
                  "%d, ", outComb[i]);
      }
      CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
                " for value (golden: %d, query :%d)\n", val_golden, val_query);
    } else {
      ut_ok_cnt_curMod[modIdx]++;
    }
  }
}

bool readGolden(std::string filename, unsigned int modIdx) {
  char value_log[PROPERTY_VALUE_MAX] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.debug.mapping_mgr.ut_log",
                                         value_log, "0");
  MBOOL log_enable = atoi(value_log);

  FILE* myfile = fopen(filename.c_str(), "rb");
  if (myfile == NULL) {
    CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "Error open golden file: %s\n", filename.c_str());
  } else {
    CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "OK open golden file: %s\n", filename.c_str());
    fclose(myfile);
  }

  std::ifstream goldenBin;
  goldenBin.open(filename, std::ios::in | std::ios::binary);
  if (goldenBin.is_open()) {
    NVRAM_UT_LOGD_IF(log_enable, "readGolden 000");
    unsigned int modNs, modOfst, modSize;
    // modNs
    if (!goldenBin.read(reinterpret_cast<char*>(&modNs),
                        sizeof(unsigned int))) {
      NVRAM_UT_LOGD_IF(log_enable, "readGolden 001");
      goto ERROR_RETURN;
    }

    if (modIdx >= modNs) {
      CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, "readGolden 002");
      CAM_ULOGD(
          NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
          "Request to read modIdx %d, but only %d modules in golden.bin\n",
          modIdx, modNs);
      goldenBin.close();
      return false;
    }

    NVRAM_UT_LOGD_IF(log_enable, "readGolden 003 modIdx %d, modNs %d", modIdx,
                     modNs);

    goldenBin.seekg(4 + modIdx * 8, std::ios_base::beg);
    // modOfst
    if (!goldenBin.read(reinterpret_cast<char*>(&modOfst),
                        sizeof(unsigned int))) {
      CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, "readGolden 004");
      goto ERROR_RETURN;
    }

    NVRAM_UT_LOGD_IF(log_enable, "readGolden 005 modOfst %d", modOfst);

    // modSize
    if (!goldenBin.read(reinterpret_cast<char*>(&modSize),
                        sizeof(unsigned int))) {
      CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, "readGolden 006");
      goto ERROR_RETURN;
      return false;
    }

    NVRAM_UT_LOGD_IF(log_enable, "readGolden 007 modSize %d", modSize);

    goldenBin.seekg(modOfst, std::ios_base::beg);

    uint16_t dimNs, combNs;

    // dimensionNs
    if (!goldenBin.read(reinterpret_cast<char*>(&dimNs),
                        sizeof(uint16_t))) {
      CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, "readGolden 008");
      goto ERROR_RETURN;
    }

    // combinationNs
    if (!goldenBin.read(reinterpret_cast<char*>(&combNs),
                        sizeof(uint16_t))) {
      CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, "readGolden 009");
      goto ERROR_RETURN;
    }

    NVRAM_UT_LOGD_IF(log_enable, "readGolden 010 dimNs %d, combNs %d", dimNs,
                     combNs);

    for (int i = 0; i < combNs; i++) {
      NVRAM_UT_LOGD_IF(log_enable, "readGolden 011 i = %d", i);
      COMB_TYPE tmpComb;

      for (int j = 0; j < dimNs; j++) {
        NVRAM_UT_LOGD_IF(log_enable, "readGolden 012 j = %d", j);
        uint16_t factorNs;
        std::vector<uint16_t> tmpFactor;

        // factorNs
        if (!goldenBin.read(reinterpret_cast<char*>(&factorNs),
                            sizeof(uint16_t))) {
          goto ERROR_RETURN;
        }

        NVRAM_UT_LOGD_IF(log_enable, "readGolden 012 factorNs %d", factorNs);

        for (int k = 0; k < factorNs; k++) {
          uint16_t factor;
          // factor
          if (!goldenBin.read(reinterpret_cast<char*>(&factor),
                              sizeof(uint16_t))) {
            goto ERROR_RETURN;
          }

          tmpFactor.push_back(factor);
        }

        // std::sort(tmpFactor.begin(), tmpFactor.end());
        tmpComb.comb.push_back(tmpFactor);
      }

      NVRAM_UT_LOGD_IF(log_enable, "readGolden 013");
      // index
      uint16_t index;
      if (!goldenBin.read(reinterpret_cast<char*>(&index),
                          sizeof(uint16_t))) {
        CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, "readGolden 014");
        goto ERROR_RETURN;
      }
      tmpComb.index = index;
      NVRAM_UT_LOGD_IF(log_enable, "readGolden 015 index %d", index);
      goldenComb[modIdx].push_back(tmpComb);
    }

    goldenBin.close();
  } else {
    CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "Error open golden file: %s\n", filename.c_str());
    return false;
  }

  return true;

ERROR_RETURN:
  CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
            "golden.bin read fail for modIdx %d\n", modIdx);
  goldenBin.close();
  return false;
}

bool ut_by_module(IdxMgr* pMgr,
                  int modIdx,
                  std::string goldenPath,
                  int SensorDev) {
  int rtn_code = 0;
  clock_t start_t, end_t;
  if ((modIdx < 0) || (modIdx >= EModule_NUM)) {
    CAM_ULOGE(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "[%s] Invalid modIdx(%d).", __FUNCTION__, modIdx);
    return false;
  }

  CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
            "***** Process Module [%s] *****\n", strEModule[modIdx]);
  start_t = clock();
  if (start_t < 0) {
    CAM_ULOGE(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "[%s] clock() return negative value.", __FUNCTION__);
  }

  goldenComb[modIdx].clear();

  if (readGolden(goldenPath + "golden.bin", modIdx) && (pMgr != NULL)) {
    std::vector<uint16_t> factor;

    std::vector<COMB_TYPE>::iterator combIt;
    int CombIdx = 0;
    for (combIt = goldenComb[modIdx].begin();
         combIt != goldenComb[modIdx].end(); combIt++) {
      do_DFS_userDefine(0, *combIt, factor, pMgr, modIdx, CombIdx, SensorDev);
      CombIdx++;
    }
  } else {
    CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "***** [Open golden fail] %s not found! *****\n",
              strEModule[modIdx]);
    return false;
  }
  end_t = clock();
  if (end_t < 0) {
    CAM_ULOGE(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "[%s] clock() return negative value.", __FUNCTION__);
  }
  CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
            "***** Module [%d: %s] costs %f seconds *****\n", modIdx,
            strEModule[modIdx], (double)(end_t - start_t) / CLOCKS_PER_SEC);
  CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
            "***** Module [%d: %s] (OK, NG) = (%llu, %llu) *****\n", modIdx,
            strEModule[modIdx], ut_ok_cnt_curMod[modIdx],
            ut_ng_cnt_curMod[modIdx]);

  return true;
}
int nvram_ut_func(int SensorDev) {
  std::string goldenPath;
  switch (SensorDev) {
    case ESensorDev_Main:
      goldenPath = "/sdcard/camera_dump/ESensorDev_Main_";
      break;
    case ESensorDev_Sub:
      goldenPath = "/sdcard/camera_dump/ESensorDev_Sub_";
      break;
    case ESensorDev_MainSecond:
      goldenPath = "/sdcard/camera_dump/ESensorDev_MainSecond_";
      break;
    case ESensorDev_Main3D:
      goldenPath = "/sdcard/camera_dump/ESensorDev_Main3D_";
      break;
    case ESensorDev_SubSecond:
      goldenPath = "/sdcard/camera_dump/ESensorDev_SubSecond_";
      break;
    default:
      goldenPath = "/sdcard/camera_dump/";
      break;
  }

  // int targetModIdx = -1;

  int rtn_code = 0;
  IdxMgr* pMgr = NULL;

  if (SensorDev & ESensorDev_Main) {
    pMgr = IdxMgr::createInstance(ESensorDev_Main);
  }
  if (SensorDev & ESensorDev_Sub) {
    pMgr = IdxMgr::createInstance(ESensorDev_Sub);
  }
  if (SensorDev & ESensorDev_MainSecond) {
    pMgr = IdxMgr::createInstance(ESensorDev_MainSecond);
  }
  if (SensorDev & ESensorDev_Main3D) {
    pMgr = IdxMgr::createInstance(ESensorDev_Main3D);
  }
  if (SensorDev & ESensorDev_SubSecond) {
    pMgr = IdxMgr::createInstance(ESensorDev_SubSecond);
  }

  std::thread nvram_mod[EModule_NUM];

  for (int i = 0; i < EModule_NUM; i++) {
    CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "create thread begin for %s", strEModule[i]);
    nvram_mod[i] = std::thread(ut_by_module, pMgr, i, goldenPath, SensorDev);
  }

  for (int i = 0; i < EModule_NUM; i++) {
    nvram_mod[i].join();
    CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "create thread end for %s", strEModule[i]);
    ut_ng_cnt += ut_ng_cnt_curMod[i];
    ut_ok_cnt += ut_ok_cnt_curMod[i];
  }

  if (ut_ng_cnt == 0) {
    CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "***** [UT PASS] *****\n");
  } else {
    CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
              "***** [UT Fail] *****\n");
    rtn_code = 1;
  }

  CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
            "***** [OK cnt %llu, NG cnt %llu] *****\n", ut_ok_cnt, ut_ng_cnt);

MY_EXIT:
  return rtn_code;
}

void nvram_ut(int SensorDev) {
  static std::mutex _lock;
  std::lock_guard<std::mutex> _l(_lock);

  static MBOOL create_thd = 0;

  char value[PROPERTY_VALUE_MAX] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.debug.mapping_mgr.ut", value,
                                         "0");

  MBOOL nvram_ut_enable = atoi(value);

  if (nvram_ut_enable && !create_thd) {
    CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, "create thread begin");
    create_thd = 1;
    std::thread nvram_thd = std::thread(nvram_ut_func, SensorDev);
    nvram_thd.join();
    CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC, "create thread end");
  }
}
#endif
