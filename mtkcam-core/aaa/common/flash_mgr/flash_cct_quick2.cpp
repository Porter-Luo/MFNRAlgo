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

#define LOG_TAG "FlashFastCalibration"

/***********************************************************
 * Headers
 **********************************************************/
#include <stdio.h>
#include <stdlib.h>

/* custom headers */
#include <flash_awb_param.h>
#include <flash_error_code.h>
#include <flash_tuning_custom.h>

/* flash algo header */
#include <FlashAlg.h>

/* flash headers */
#include <platform/flash_algo_adapter.h>
#include <flash_cct.h>
#include <platform/flash_custom_adapter.h>
#include <flash_duty.h>
#include <flash_mgr_m.h>
#include <platform/flash_platform_adapter.h>
#include <flash_pline.h>
#include <flash_utils.h>

#include <algorithm>

/***********************************************************
 * Define macros
 **********************************************************/
/* max unit gain variance property name */
#define PROP_FLASH_MAX_R_UNIT_GAIN_VARIANCE "vendor.flash_max_r_gain_variance"
#define PROP_FLASH_MAX_B_UNIT_GAIN_VARIANCE "vendor.flash_max_b_gain_variance"

#define FLASH_CALI_NUM_MAX 7

/* max unit gain variance  */
#define CHECK_GAIN (0)
#define MAX_R_UNIT_GAIN_VARIANCE 100
#define MAX_B_UNIT_GAIN_VARIANCE 100

static dqCaliData g_CaliData;
static dqCaliData g_CaliData1;
static dqCaliData g_CaliData2;
static dqCaliData g_CaliData3;
static vectorInt g_dutyArr;
static vectorInt g_dutyArrLt;
static vectorInt g_expArr;
static vectorInt g_afeArr;
static vectorInt g_ispArr;
static CalData g_algCalData[FLASH_CALI_NUM_MAX];
static int g_quickCalNum = FLASH_CALI_NUM_MAX;

/***********************************************************
 * Misc
 **********************************************************/
int FlashMgrM::dumpCalibrationResult(const char* fname, int calResult) {
  int ret = 0;
  /* verify arguments */
  if (!fname)
    return -1;

  FILE* fp = fopen(fname, "wt");
  if (!fp)
    return -1;

  if (calResult == S_FLASH_OK) {
    ret = fprintf(fp, "@result pass\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else {
    ret = fprintf(fp, "@result fail\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  }
  if (calResult == E_FLASH_CALI_ENVIRONMENT_NOT_DARK_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_CALI_ENVIRONMENT_NOT_DARK_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(
        fp,
        "Environment is not dark. Calibration environment should be dark.\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_CALI_ENVIRONMENT_WRONG_Y_IS_LOW_ERR) {
    ret = fprintf(fp, "@err_detail "
                      "E_FLASH_CALI_ENVIRONMENT_WRONG_Y_IS_LOW_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp, "1. Environment may not correct.\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "2. init exp may not correct. set correct value to "
            "cust_getFlashQuick2CalibrationExp_main()\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_CALI_OVEREXPOSURE_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_CALI_OVEREXPOSURE_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "during calibration, y mean is overexposure. Please modify "
            "exposure setting or environment.\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_DUAL_CALI_PARAM_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_DUAL_CALI_PARAM_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "There is error in calibration flow. Please provide log for "
            "further analyzing\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_DUAL_CALI_IN_Y_RANGE_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_DUAL_CALI_IN_Y_RANGE_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "There is error in calibration flow. Please provide log for "
            "further analyzing\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_DUAL_CALI_IN_Y_VALUE_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_DUAL_CALI_IN_Y_VALUE_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "Perhaps light leaks during calibration, please check the "
            "calibration envrironment.\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_DUAL_CALI_IN_WB_RANGE_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_DUAL_CALI_IN_WB_RANGE_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "There is error in calibration flow. Please provide log for "
            "further analyzing\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_DUAL_CALI_IN_WB_VALUE_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_DUAL_CALI_IN_WB_VALUE_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "The color or energy of flash leds is wrong. please check leds and "
            "driver\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_DUAL_CALI_GOLD_Y_RANGE_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_DUAL_CALI_GOLD_Y_RANGE_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "There is error in calibration flow. Please provide log for "
            "further analyzing\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_DUAL_CALI_GOLD_Y_VALUE_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_DUAL_CALI_GOLD_Y_VALUE_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "The color or energy of flash leds is wrong. please check leds and "
            "driver\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_DUAL_CALI_GOLD_WB_RANGE_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_DUAL_CALI_GOLD_WB_RANGE_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "There is error in calibration flow. Please provide log for "
            "further analyzing\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_DUAL_CALI_GOLD_WB_VALUE_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_DUAL_CALI_GOLD_WB_VALUE_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "The color or energy of flash leds is wrong. please check leds and "
            "driver\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  } else if (calResult == E_FLASH_CALI_UNIT_GAIN_VARIANCE_ERR) {
    ret = fprintf(fp, "@err_detail E_FLASH_CALI_UNIT_GAIN_VARIANCE_ERR\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp, "1. Environment may not correct.\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    ret = fprintf(fp,
            "2. LED module color variance may be too large. Please adjust "
            "MAX_R_UNIT_GAIN_VARIANCE & MAX_B_UNIT_GAIN_VARIANCE\n");
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
  }
  ret = fclose(fp);
  if (ret == EOF) {
    logE("fclose error(%d).", ret);
  }

  return 0;
}

int FlashMgrM::checkGain(int mFacingSensor, int dutyNum, int dutyNumLt,
                         int mSensorIdx,
                         FlashCalibrationData claibrationDataDefault) {
#if CHECK_GAIN
  int err = 0;
  int dutyIndex = 0;

  /* check unit gain variance */
  int iMaxRUintGainVariance;
  int iMaxBUintGainVariance;
  iMaxRUintGainVariance = PROPERTY_GET(PROP_FLASH_MAX_R_UNIT_GAIN_VARIANCE,
             MAX_R_UNIT_GAIN_VARIANCE);
  iMaxBUintGainVariance = PROPERTY_GET(PROP_FLASH_MAX_B_UNIT_GAIN_VARIANCE,
             MAX_B_UNIT_GAIN_VARIANCE);
  if (iMaxRUintGainVariance < 0)
    iMaxRUintGainVariance = 0;
  if (iMaxRUintGainVariance > 100)
    iMaxRUintGainVariance = 100;
  if (iMaxBUintGainVariance < 0)
    iMaxBUintGainVariance = 0;
  if (iMaxBUintGainVariance > 100)
    iMaxBUintGainVariance = 100;

  int isDual = cust_isDualFlashSupport(mFacingSensor);
  if (isDual < 0)
      logE("[%s] cust_isDualFlashSupport return(%d).", __FUNCTION__, isDual);

  for (int i = 1; i < g_quickCalNum; i++) {
    FlashDuty::duty2ind(dutyIndex, g_algCalData[i].duty,
                        g_algCalData[i].dutyLT, dutyNum, dutyNumLt, isDual);
    int iRUnitGain = g_algCalData[i].Rgain;
    int iBUnitGain = g_algCalData[i].Bgain;
    int iRGoldenGain = FlashCustomAdapter::getInstance(mSensorIdx)
                           ->getWBRGainByDutyIndex(dutyIndex);
    int iBGoldenGain = FlashCustomAdapter::getInstance(mSensorIdx)
                           ->getWBBGainByDutyIndex(dutyIndex);

    iRGoldenGain = claibrationDataDefault.flashWBGain[2 * dutyIndex];
    iBGoldenGain = claibrationDataDefault.flashWBGain[2 * dutyIndex + 1]);

    logI(
        "[%s] duty(%d), dutyLT(%d), R unit gain(%d), B "
        "unit gain(%d), R golden gain(%d), B golden gain(%d).",
        __FUNCTION__,
        g_algCalData[i].duty, g_algCalData[i].dutyLT, iRUnitGain, iBUnitGain,
        iRGoldenGain, iBGoldenGain);
    if (iRUnitGain * 100 > iRGoldenGain * (100 + iMaxRUintGainVariance) ||
        iRUnitGain * 100 < iRGoldenGain * (100 - iMaxRUintGainVariance)) {
      logI("[%s] R unit gain variance too large!", __FUNCTION__);
      err = E_FLASH_CALI_UNIT_GAIN_VARIANCE_ERR;
    }
    if (iBUnitGain * 100 > iBGoldenGain * (100 + iMaxBUintGainVariance) ||
        iBUnitGain * 100 < iBGoldenGain * (100 - iMaxBUintGainVariance)) {
      logI("[%s] B gain variance too large!", __FUNCTION__);
      err = E_FLASH_CALI_UNIT_GAIN_VARIANCE_ERR;
    }
    if (err != S_FLASH_OK)
      return err;
  }

  return err;
#else
  return 0;
#endif
}

/***********************************************************
 * Calibration
 **********************************************************/
int FlashMgrM::flashFastCalibration(flash_exe_para* para, flash_exe_rep* rep) {
  static int state = FLASH_CALI_STATE_INIT;
  static int dutyNum;
  static int dutyNumLt;
  static int preStateEndCnt = -1;
  static int dutyIndex = 0;
  static int frameTar = 0;
  static int frameBase = 0;

  static int aeReconvergeCnt = 0;

  static int inCharge = mDriverInfo.inCharge;

  static FlashCalibrationData claibrationDataDefault;
  static FlashCaliDBDataType caliDBDataTypeDefault = FLASHCALI_DB_DATA_DEFAULT;
  static FlashCalibrationData claibrationData;
  static FlashCaliDBDataType caliDBDataType = FLASHCALI_DB_DATA;

  int i, j;
  int err = 0;
  rep->isEnd = 0;

  if (!mPfFrameCount && mPreFlash) {
    /* clear deque */
    g_CaliData.clear();
    g_CaliData1.clear();
    g_CaliData2.clear();

    /* clear vector */
    g_dutyArr.clear();
    g_dutyArrLt.clear();
    g_expArr.clear();
    g_afeArr.clear();
    g_ispArr.clear();

    dutyNum = 0;
    dutyNumLt = 0;

    preStateEndCnt = 0;

    dutyIndex = 0;
    frameTar = 0;
    frameBase = 0;
    state = FLASH_CALI_STATE_INIT;

    mCaliInfo.flash_cali_state = 1;
  }

  mPfFrameCount++;

  if (state == FLASH_CALI_STATE_INIT) {
    logI("[%s] state(INIT).", __FUNCTION__);

    FlashAlgoAdapter::getInstance(mSensorIdx)->getFlashCaliDB(
      &caliDBDataTypeDefault,
      &claibrationDataDefault);

    /* set base exposure level */
    int expBase, afeBase, ispBase;
    expBase = PROPERTY_GET(FLASH_CALI_EXP_BASE, 0);
    afeBase = PROPERTY_GET(FLASH_CALI_AFE_BASE, 0);
    ispBase = PROPERTY_GET(FLASH_CALI_ISP_BASE, 0);

    if (!expBase || !afeBase || !ispBase) {
      expBase = claibrationDataDefault.engTabExp;
      afeBase = claibrationDataDefault.engTabAfeGain;
      ispBase = claibrationDataDefault.engTabIspGain;
    }
    logI("[%s] expBase(%d), afeBase(%d), ispBase(%d).",
         __FUNCTION__,
         expBase, afeBase, ispBase);

    /* get project parameters */
    FLASH_PROJECT_PARA prjPara;
    prjPara = FlashCustomAdapter::getInstance(mSensorIdx)
                  ->getFlashProjectPara(LIB3A_AE_SCENE_AUTO, 0);
    dutyNum = mDutyNum;
    dutyNumLt = 1;
    int isDual = cust_isDualFlashSupport(mFacingSensor);
    if (isDual < 0)
      logE("[%s] cust_isDualFlashSupport return(%d).", __FUNCTION__, isDual);
    if (isDual)
      dutyNumLt = mDutyNumLT;

    /* set fast calibration number */
    if (isDual)
      g_quickCalNum = FLASH_CALI_NUM_MAX;
    else
      g_quickCalNum = 3;
    if (prjPara.quickCalibrationNum)
      g_quickCalNum = prjPara.quickCalibrationNum;
    /* get energy base */
    int dutyIndex = 0;
    FlashDuty::duty2ind(&dutyIndex, dutyNum - 1,
                        -1, dutyNum, dutyNumLt, isDual);

    double engBase = claibrationDataDefault.engTabYTab[dutyIndex];

    /* clear calibration result */
    mCaliInfo.flash_cali_result = S_FLASH_OK;

    /* clear choose duty */
    ChooseResult choose[FLASH_CALI_NUM_MAX];
    for (i = 0; i < FLASH_CALI_NUM_MAX; i++)
      choose[i].dutyLT = -1;

    /* decide choose duty */
    logI("[%s] calibration number(%d), dutyNum(%d), "
         "dutyNumLt(%d), isDual(%d).",
        __FUNCTION__,
        g_quickCalNum, dutyNum, dutyNumLt, isDual);

    FlashAlgoAdapter::getInstance(mSensorIdx)
        ->DecideCalFlashComb(g_quickCalNum, dutyNum, mDutyNumLT,
                             choose, isDual);
    if (err != S_FLASH_OK) {
      logE("[%s] failed to decide choose duty.", __FUNCTION__);
      goto FUNC_END;
    }

    for (i = 0; i < g_quickCalNum; i++) {
      /* create duty array */
      logI("[%s] choose(%d), duty(%d), dutyLt(%d).",
           __FUNCTION__,
           i, choose[i].duty, choose[i].dutyLT);
      g_dutyArr.push_back(choose[i].duty);
      g_dutyArrLt.push_back(choose[i].dutyLT);
      g_algCalData[i].duty = choose[i].duty;
      g_algCalData[i].dutyLT = choose[i].dutyLT;

      /* create exposure level array */
      FlashDuty::duty2ind(&dutyIndex, choose[i].duty, choose[i].dutyLT, dutyNum,
                          dutyNumLt, isDual);
      int eng = claibrationDataDefault.engTabYTab[dutyIndex];

      if (eng == -1)
        eng = engBase;
      int exp2 = expBase, afe2 = afeBase, isp2 = ispBase;
      double m = engBase / eng;
      adjExp(&exp2, &afe2, &isp2, m);

      int calibrationExp = 0;
      int calibrationAfe = 0;
      int calibrationIsp = 0;
      calibrationExp = PROPERTY_GET(FLASH_CALI_EXP, -1);
      calibrationAfe = PROPERTY_GET(FLASH_CALI_AFE, -1);
      calibrationIsp = PROPERTY_GET(FLASH_CALI_ISP, -1);
      if (calibrationExp != -1 && calibrationAfe != -1 &&
          calibrationIsp != -1) {
        exp2 = calibrationExp;
        afe2 = calibrationAfe;
        isp2 = calibrationIsp;
      }

      g_expArr.push_back(exp2);
      g_afeArr.push_back(afe2);
      g_ispArr.push_back(isp2);
    }
    /* init strobe */
    mDriverSetting.setInCharge = 1;

    /* update status */
    state = FLASH_CALI_STATE_RUN;
    preStateEndCnt = mPfFrameCount;
  }

  if (state == FLASH_CALI_STATE_RUN) {
    logI("[%s] state(RUN).", __FUNCTION__);
    if (mPfFrameCount == preStateEndCnt) {
      /* init duty index */
      dutyIndex = 0;

      /* init frame base and target */
      frameBase = mPfFrameCount;
      frameTar = mPfFrameCount + 12;
    }

  NextId:
    if (mPfFrameCount == frameTar) {
      int dataIndex = g_CaliData.size() - 1;

      float gmax = -1;
      for (i = 0; i < FLASH_CALI_FRAME; i++)
        gmax = std::max(gmax, g_CaliData[dataIndex].g[i]);

      if (dataIndex != 0 &&
          (gmax < 30 || gmax > 230) &&
          aeReconvergeCnt < FLASH_CALI_RE_AE_MAX_CYCLE) {
        double m = 100.0 / gmax;
        for (i = dataIndex; i < g_quickCalNum; i++) {
          int expBefore = g_expArr[i];
          int afeBefore = g_afeArr[i];
          int ispBefore = g_ispArr[i];
          adjExp(&g_expArr[i], &g_afeArr[i], &g_ispArr[i], m);
          logI(
              "[%s] re-converge exposure setting, "
              "aeReconvergeCnt(%d) id(%d), exp(%d => %d), afe(%d => %d), "
              "isp(%d => %d).",
              __FUNCTION__,
              aeReconvergeCnt, i, expBefore, g_expArr[i], afeBefore,
              g_afeArr[i], ispBefore, g_ispArr[i]);
        }
        g_CaliData.pop_back();
        aeReconvergeCnt++;
      } else {
        aeReconvergeCnt = 0;
        dutyIndex++;
      }

      if (dutyIndex < static_cast<int>(g_dutyArr.size())) {
        FLASH_PROJECT_PARA prjPara = cust_getFlashProjectPara_V3(
            mFacingSensor);
        int coolingTM = 0;
        for (int i = 0; i < prjPara.coolTimeOutPara.tabNum; i++) {
          if (g_dutyArr[dutyIndex] <= prjPara.coolTimeOutPara.tabId[i]) {
            coolingTM = prjPara.coolTimeOutPara.coolingTM[i];
            break;
          }
        }
        /* update frame base and target */
        frameBase = mPfFrameCount;
        if (coolingTM > 0) {
          frameTar = mPfFrameCount + 13 + 4 * coolingTM;
        } else {
          frameTar = mPfFrameCount + 13;
        }
      }
    }

    int count;
    count = mPfFrameCount - frameBase;
    logI("[%s] id(%d), count(%d)", __FUNCTION__, dutyIndex, count);

    /* end */
    if (dutyIndex >= static_cast<int>(g_dutyArr.size())) {
      /* clear duty array and exposure level array */
      g_dutyArr.clear();
      g_dutyArrLt.clear();
      g_expArr.clear();
      g_afeArr.clear();
      g_ispArr.clear();

      /* get g_CaliData1 */
      g_CaliData1 = g_CaliData;

      /* update status */
      preStateEndCnt = mPfFrameCount;
      state = FLASH_CALI_STATE_END;
      goto FUNC_NEXT;
    }

    if (count == 0) {
      int isValidDutyIndex = 0;
      isValidDutyIndex =
          FlashCustomAdapter::getInstance(mSensorIdx)
              ->isValidDuty(g_dutyArr[dutyIndex], g_dutyArrLt[dutyIndex]);

      if (!isValidDutyIndex) {
        frameTar = mPfFrameCount;
        goto NextId;
      }

      CaliData tmp;
      tmp.duty = g_dutyArr[dutyIndex];
      tmp.dutyLT = g_dutyArrLt[dutyIndex];
      tmp.exp = g_expArr[dutyIndex];
      tmp.afe = g_afeArr[dutyIndex];
      tmp.isp = g_ispArr[dutyIndex];
      g_CaliData.push_back(tmp);

      setExp(mSensorIdx, g_expArr[dutyIndex], g_afeArr[dutyIndex],
             g_ispArr[dutyIndex]);

      /* disable and pre-on strobe */
      mCaliInfo.cali_flash_en = false;
    }

    if (count == 4) {
      /* enable strobe */
      mDriverSetting.duty = g_dutyArr[dutyIndex];
      mDriverSetting.dutyLt = g_dutyArrLt[dutyIndex];
      mDriverSetting.timeout = 300;
      mDriverSetting.timeoutLt = 300;
      mCaliInfo.cali_flash_en = true;
    }

    if (count == 8) {
      /* disable strobe */
      mCaliInfo.cali_flash_en = false;
    }

    if (count >= 0 && count <= 12) {
      int dataIndex = g_CaliData.size() - 1;
      int index = count;

      /* get mean of yrgb */
      double yrgb[4] = {0, 0, 0, 0};
      cal_1_4_yrgb_mean(para->staBuf, para->staX, para->staY, yrgb,
                        mLinearOutputEn);

      /* set yrgbt */
      // g_CaliData[dataIndex].y[index] = yrgb[0];
      g_CaliData[dataIndex].y[index] =
          (5 * yrgb[1] + 9 * yrgb[2] + 2 * yrgb[3]) / 16.0;
      g_CaliData[dataIndex].r[index] = yrgb[1];
      g_CaliData[dataIndex].g[index] = yrgb[2];
      g_CaliData[dataIndex].b[index] = yrgb[3];
      g_CaliData[dataIndex].t[index] = getMs();
      logI(
          "[%s] id(%d), index(%d), "
          "yrgb(%5.3lf,%5.3lf,%5.3lf,%5.3lf).",
          __FUNCTION__,
          dutyIndex, index, g_CaliData[dataIndex].y[index],
          g_CaliData[dataIndex].r[index], g_CaliData[dataIndex].g[index],
          g_CaliData[dataIndex].b[index]);
    }

  } else if (state == FLASH_CALI_STATE_END) {
  FUNC_NEXT:
    logI("[%s] state(END).", __FUNCTION__);

    /* dump calibration data */
    int driverFault = mDriverInfo.driverFault;
    dumpDequeCaliData(FLASH_PATH_CALI_ALL_TXT, g_CaliData1, g_CaliData2,
                      g_CaliData3, driverFault);

    /* check calibration environment */
    float gmax = -1;
    float maxYTest = 0;
    for (j = 0; j < static_cast<int>(g_CaliData1.size()); j++) {
      gmax = -1;

      /* get max g and max y */
      for (i = 0; i < FLASH_CALI_FRAME; i++)
        gmax = std::max(gmax, g_CaliData1[j].g[i]);
      maxYTest = std::max(maxYTest, gmax);

      if (g_CaliData1[j].duty == -1 && g_CaliData1[j].dutyLT == -1) {
        if (gmax > 10) {
          err = E_FLASH_CALI_ENVIRONMENT_NOT_DARK_ERR;
          break;
        }
      }
      if (gmax > 230) {
        err = E_FLASH_CALI_OVEREXPOSURE_ERR;
        break;
      }
    }
    if (maxYTest < 30)
      err = E_FLASH_CALI_ENVIRONMENT_WRONG_Y_IS_LOW_ERR;
    if (err != S_FLASH_OK)
      goto FUNC_END;

    /* convert algo calibration data */
    for (i = 0; i < g_quickCalNum; i++) {
      for (j = 0; j < static_cast<int>(g_CaliData1.size()); j++) {
        if (g_algCalData[i].duty == g_CaliData1[j].duty &&
            g_algCalData[i].dutyLT == g_CaliData1[j].dutyLT) {
          double ymax = -1;
          double Vr = -1;
          double Vg = -1;
          double Vb = -1;

          int k;
          for (k = 0; k < FLASH_CALI_FRAME; k++) {
            if (ymax < g_CaliData1[j].y[k]) {
              ymax = g_CaliData1[j].y[k];
              Vr = g_CaliData1[j].r[k];
              Vg = g_CaliData1[j].g[k];
              Vb = g_CaliData1[j].b[k];
            }
          }

          double fac = static_cast<double>(g_CaliData1[0].exp) *
                       g_CaliData1[0].afe *
                       g_CaliData1[0].isp / g_CaliData1[j].exp /
                       g_CaliData1[j].afe / g_CaliData1[j].isp;
          logI("[%s] fac(%lf) from (%d,%d,%d)/(%d,%d,%d).",
               __FUNCTION__,
               fac, g_CaliData1[0].exp, g_CaliData1[0].afe, g_CaliData1[0].isp,
               g_CaliData1[j].exp, g_CaliData1[j].afe, g_CaliData1[j].isp);
          g_algCalData[i].LumaY = ymax * fac;
          g_algCalData[i].Rgain = Vg * 512 / Vr;
          g_algCalData[i].Ggain = 512;
          g_algCalData[i].Bgain = Vg * 512 / Vb;
          g_algCalData[i].R = Vr * fac;
          g_algCalData[i].G = Vg * fac;
          g_algCalData[i].B = Vb * fac;
        }
      }
    }

    err = checkGain(mFacingSensor, dutyNum, dutyNumLt, mSensorIdx,
                    claibrationDataDefault);
    if (err != S_FLASH_OK)
          goto FUNC_END;

    /* shift current table */
    int16_t iTabHtShift[FLASH_CUSTOM_MAX_DUTY_NUM_HT];
    int16_t iTabLtShift[FLASH_CUSTOM_MAX_DUTY_NUM_LT];
    memset(iTabHtShift, 0, sizeof(iTabHtShift));
    memset(iTabLtShift, 0, sizeof(iTabLtShift));
    iTabHtShift[0] = 0;
    for (i = 0; i < dutyNum; i++)
      iTabHtShift[i + 1] = mDriverCap.ITabHt[i];
    int isDual = cust_isDualFlashSupport(mFacingSensor);
    if (isDual < 0)
      logE("[%s] cust_isDualFlashSupport return(%d).", __FUNCTION__, isDual);
    if (isDual) {
      iTabLtShift[0] = 0;
      for (i = 0; i < dutyNumLt; i++) {
        iTabLtShift[i + 1] = mDriverCap.ITabLt[i];
      }
    }

    /* clear energy table and AWB gain table */
    int16_t* yTab = new int16_t[FLASH_CUSTOM_MAX_DUTY_NUM];
    AWB_GAIN_T* awbTab = new AWB_GAIN_T[FLASH_CUSTOM_MAX_DUTY_NUM];
    for (i = 0; i < FLASH_CUSTOM_MAX_DUTY_NUM; i++) {
      awbTab[i].i4R = 512;
      awbTab[i].i4G = 512;
      awbTab[i].i4B = 512;
    }

    /* show interpolation input data */
    logI("[%s] InterpolateCalData input:", __FUNCTION__);
    logI("isDual = %d", isDual);
    logI("CalNum = %d", g_quickCalNum);
    logI("dutyNum = %d", dutyNum);
    logI("dutyNumLt = %d", dutyNumLt);
    logI("iTabHt:");
    for (i = 0; i < dutyNum + 1; i++)
      logI("[%d]: %d", i, iTabHtShift[i]);
    if (isDual) {
      logI("iTabLt:");
      for (i = 0; i < dutyNumLt + 1; i++)
        logI("[%d]: %d", i, iTabLtShift[i]);
    }
    logI(
        "       duty, dutyLT,     LumaY,          R,          G,          B, "
        "Rgain, Ggain, Bgain");
    for (i = 0; i < g_quickCalNum; i++)  // range check
      logI("[%4d] %4d, %6d, %7.2lf, %7.3lf, %7.3lf, %7.3lf, %5d, %5d, %5d", i,
           g_algCalData[i].duty, g_algCalData[i].dutyLT, g_algCalData[i].LumaY,
           g_algCalData[i].R, g_algCalData[i].G, g_algCalData[i].B,
           g_algCalData[i].Rgain, g_algCalData[i].Ggain, g_algCalData[i].Bgain);
    logI("        eng,r gain,g gain,b gain");
    for (i = 0; i < dutyNum; i++)
/*
      logI(
          "[%4d] %4d %5d %5d %5d", i,
          FlashCustomAdapter::getInstance(mSensorIdx)->getYTabByDutyIndex(i),
          FlashCustomAdapter::getInstance(mSensorIdx)->getWBRGainByDutyIndex(i),
          FlashCustomAdapter::getInstance(mSensorIdx)->getWBGGainByDutyIndex(i),
          FlashCustomAdapter::getInstance(mSensorIdx)
              ->getWBBGainByDutyIndex(i));
*/
      logI("[%4d] %4d %5d 512 %5d", i,
           claibrationDataDefault.engTabYTab[i],
           claibrationDataDefault.flashWBGain[2 * i],
           claibrationDataDefault.flashWBGain[2 * i + 1]);

    /* interpolate energy and AWB gain table */
    if (isDual) {
      err = FlashAlgoAdapter::getInstance(mSensorIdx)
                ->InterpolateCalData(g_quickCalNum, iTabHtShift, iTabLtShift,
                                     g_algCalData, dutyNum, dutyNumLt,
                                     awbTab, yTab, 1);

    } else {
      if (dutyNum != 2) {
        err = FlashAlgoAdapter::getInstance(mSensorIdx)
                  ->InterpolateCalData(g_quickCalNum, iTabHtShift, iTabLtShift,
                                       g_algCalData, dutyNum, dutyNumLt,
                                       awbTab, yTab, 0);

      } else {
        logI("[%s] Single flash with only 2 duty:", __FUNCTION__);
        logI("              r,          g,          b");
        logI("[-1] %7.3lf, %7.3lf, %7.3lf", g_algCalData[0].R,
             g_algCalData[0].G, g_algCalData[0].B);
        logI("[0]  %7.3lf, %7.3lf, %7.3lf", g_algCalData[1].R,
             g_algCalData[1].G, g_algCalData[1].B);
        logI("[1]  %7.3lf, %7.3lf, %7.3lf", g_algCalData[2].R,
             g_algCalData[2].G, g_algCalData[2].B);

        yTab[0] = 9999 / (g_algCalData[2].G - g_algCalData[0].G) *
                  (g_algCalData[1].G - g_algCalData[0].G);
        yTab[1] = 9999 / (g_algCalData[2].G - g_algCalData[0].G) *
                  (g_algCalData[2].G - g_algCalData[0].G);

        double r1 = g_algCalData[1].R - g_algCalData[0].R;
        double g1 = g_algCalData[1].G - g_algCalData[0].G;
        double b1 = g_algCalData[1].B - g_algCalData[0].B;
        double r2 = g_algCalData[2].R - g_algCalData[0].R;
        double g2 = g_algCalData[2].G - g_algCalData[0].G;
        double b2 = g_algCalData[2].B - g_algCalData[0].B;
        awbTab[0].i4R = 512 * g1 / r1;
        awbTab[0].i4G = 512;
        awbTab[0].i4B = 512 * g1 / b1;
        awbTab[1].i4R = 512 * g2 / r2;
        awbTab[1].i4G = 512;
        awbTab[1].i4B = 512 * g2 / b2;
        err = S_FLASH_OK;
      }
    }

    if (err != S_FLASH_OK) {
      logI("[%s] failed interpolate energy table and AWB gain.",
           __FUNCTION__);
      delete[] yTab;
      delete[] awbTab;
      goto FUNC_END;
    }

    FlashAlgoAdapter::getInstance(mSensorIdx)->setMappingInfo(&mMapInfo);
    FlashAlgoAdapter::getInstance(mSensorIdx)->getFlashCaliDB(&caliDBDataType,
                                                              &claibrationData);

    /* write to DB */
    for (j = 0; j < FLASH_CUSTOM_MAX_DUTY_NUM; j++) {
      claibrationData.engTabYTab[j] = yTab[j];
      claibrationData.flashWBGain[2 * j] = awbTab[j].i4R;
      claibrationData.flashWBGain[2 * j + 1] = awbTab[j].i4B;
    }

    FlashAlgoAdapter::getInstance(mSensorIdx)->setFlashCaliDB(&caliDBDataType,
                                                              &claibrationData,
                                                              para->db_path);

    delete[] yTab;
    delete[] awbTab;

    /* dump to file */
    if (isDual) {
      dumpFlashAe(FLASH_PATH_ENG_TABLE_TXT,
                  claibrationData,
                  (dutyNumLt + 1) * (dutyNum + 1), dutyNum + 1);
      dumpFlashAwb(FLASH_PATH_GAIN_TABLE_TXT,
                   claibrationData,
                   FLASH_CUSTOM_MAX_DUTY_NUM * 2, 1, dutyNum, dutyNumLt);
    } else {
      dumpFlashAe(FLASH_PATH_ENG_TABLE_TXT,
                  claibrationData,
                  dutyNum, dutyNum);
      dumpFlashAwb(FLASH_PATH_GAIN_TABLE_TXT,
                   claibrationData,
                   FLASH_CUSTOM_MAX_DUTY_NUM * 2, 0, dutyNum, dutyNumLt);
    }

    /* dump calibration result */
    dumpCalibrationResult(FLASH_PATH_FLASH_CALI_RESULT,
                          mCaliInfo.flash_cali_result);

    /* clear data deque */
    g_CaliData.clear();
    g_CaliData1.clear();
    g_CaliData2.clear();
    g_CaliData3.clear();

    /* clear duty array */
    g_dutyArr.clear();
    g_dutyArrLt.clear();

    /* clear exposure level array */
    g_expArr.clear();
    g_afeArr.clear();
    g_ispArr.clear();

    /* update flash info */
    rep->isEnd = 1;

    /* uninit strobe */
    mDriverSetting.setInCharge = inCharge;

    /* update status */
    state = FLASH_CALI_STATE_UNINIT;

    /* update AE capture info */
    int temp_iso;
    mAeSetting.expTable.cnt = 1;
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].exposure_ns =  1000000;
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].afe_gain
      = FlashPlatformAdapter::getAfeGainBase();
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].isp_gain
      = FlashPlatformAdapter::getIspGainBase();
    gainToIso(mAeSetting.expTable.table[AE_EXP_MODE_NE_T].afe_gain,
              mAeSetting.expTable.table[AE_EXP_MODE_NE_T].isp_gain, &temp_iso);
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].iso = temp_iso;
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].iso_base = mIsoBase;
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].mode = AE_EXP_MODE_NE_T;
    mAeSetting.updateCaptureParams = 1;

    mPfFrameCount = 0;

    mCaliInfo.flash_cali_state = 0;

    mAeSetting.updatePreviewParams = 0;
  }
FUNC_END:
  if (err) {
    logI("[%s] calibration failed(%d).", __FUNCTION__, err);

    /* update flash info */
    rep->isEnd = 1;
    mCaliInfo.flash_cali_result = err;
    mCapRep.isMainFlash = 0;

    /* uninit strobe */
    mDriverSetting.setInCharge = inCharge;

    /* dump calibration result */
    dumpCalibrationResult(FLASH_PATH_FLASH_CALI_RESULT,
                          mCaliInfo.flash_cali_result);

    /* update AE capture info */
    int temp_iso;
    mAeSetting.expTable.cnt = 1;
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].exposure_ns =  1000000;
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].afe_gain
      = FlashPlatformAdapter::getAfeGainBase();
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].isp_gain
      = FlashPlatformAdapter::getIspGainBase();
    gainToIso(mAeSetting.expTable.table[AE_EXP_MODE_NE_T].afe_gain,
              mAeSetting.expTable.table[AE_EXP_MODE_NE_T].isp_gain, &temp_iso);
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].iso = temp_iso;
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].iso_base = mIsoBase;
    mAeSetting.expTable.table[AE_EXP_MODE_NE_T].mode = AE_EXP_MODE_NE_T;
    mAeSetting.updateCaptureParams = 1;

    mPfFrameCount = 0;

    mCaliInfo.flash_cali_state = 0;

    mAeSetting.updatePreviewParams = 0;
  }

  return err;
}
