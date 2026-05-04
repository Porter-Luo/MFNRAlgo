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

#define LOG_TAG "FlashFullCalibration"

/***********************************************************
 * Headers
 **********************************************************/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* custom headers */
#include <flash_awb_param.h>
#include <flash_tuning_custom.h>

/* flash headers */
#include <flash_cct.h>
#include <platform/flash_custom_adapter.h>
#include <flash_duty.h>
#include <flash_mgr_m.h>
#include <platform/flash_platform_adapter.h>
#include <flash_pline.h>
#include <flash_utils.h>
#include <strobe_param.h>
#include <platform/flash_algo_adapter.h>

#include <algorithm>

/***********************************************************
 * Global variables
 **********************************************************/
static CaliData g_CaliDataDark[2];
static dqCaliData g_CaliData;
static dqCaliData g_CaliData1;
static dqCaliData g_CaliData2;
static dqCaliData g_CaliData3;
static vectorInt g_dutyArr;
static vectorInt g_dutyArrLt;

/***********************************************************
 * AE
 **********************************************************/
static int aeCycleCount = 0;

int FlashMgrM::adjExp(int* exp, int* afe, int* isp, double m) {
  int err = 0;
  int ispGainBase = FlashPlatformAdapter::getIspGainBase();
  double expLev = static_cast<double>(*exp) * (*afe) * (*isp)
                      / 1000 / 1024 / ispGainBase * m;

  if (expLev >= 30 * FLASH_CALI_AFE_MAX_RATIO * FLASH_CALI_ISP_MAX_RATIO) {
    *exp = 30000;
    *afe = 1024 * FLASH_CALI_AFE_MAX_RATIO;
    *isp = ispGainBase * FLASH_CALI_ISP_MAX_RATIO;
    err = e_AeTooDark;
  } else if (expLev > 30 * FLASH_CALI_AFE_MAX_RATIO) {
    *exp = 30000;
    *afe = 1024 * FLASH_CALI_AFE_MAX_RATIO;
    *isp = (expLev / 30 / FLASH_CALI_AFE_MAX_RATIO) * ispGainBase;
  } else if (expLev > 30) {
    *exp = 30000;
    *afe = (expLev / 30) * 1024;
    *isp = ispGainBase;
  } else {
    *exp = expLev * 1000;
    *afe = 1024;
    *isp = ispGainBase;
  }

  return err;
}

int FlashMgrM::setExp(int sensorDev, int exp, int afe, int isp) {
  logI("setExp(): sensorDev(%d), exp(%d), afe(%d), isp(%d).", sensorDev, exp,
       afe, isp);

  /* set to sensor */
  setAeExp(exp, afe, isp);

  return 0;
}

void FlashMgrM::doAeInit() {
  aeCycleCount = 0;
}

int FlashMgrM::doAe(AeIn* in, AeOut* out) {
  static int exp;
  static int afe;
  static int isp;

  out->isEnd = 0;

  if (!aeCycleCount) {
    /* the first AE cycle */
    logI("doAe(): init exposure.");
    exp = 30000;
    afe = 1024;
    isp = FlashPlatformAdapter::getIspGainBase();
  } else {
    /* each AE cycle */
    if (in->y > in->tarMin && in->y < in->tarMax) {
      logI("doAe(): target exposure.");
      out->isEnd = 1;
    } else if (in->y > 250) {
      logI("doAe(): over exposure.");
      adjExp(&exp, &afe, &isp, 1 / 3.0);
    } else if (in->y < 8) {
      logI("doAe(): under exposure.");
      adjExp(&exp, &afe, &isp, 20.0);
    } else {
      logI("doAe(): normal exposure.");
      adjExp(&exp, &afe, &isp, in->tar / in->y);
    }
  }
  logI("doAe(): exp(%d), afe(%d), isp(%d), y(%5.3lf).", exp, afe, isp, in->y);

  if (!out->isEnd)
    /* set exposure parameters to image sensor and ISP */
    setExp(in->sensorDev, exp, afe, isp);
  else
    logI("doAe(): done at cycle(%d).", aeCycleCount);

  /* update exposure parameters */
  out->exp = exp;
  out->afe = afe;
  out->isp = isp;

  /* increase cycle count */
  aeCycleCount++;
  if (aeCycleCount > FLASH_CALI_AE_MAX_CYCLE)
    return e_AeIsTooLong;

  return 0;
}

/***********************************************************
 * Misc
 **********************************************************/
int FlashMgrM::dumpExp(const char* fname, int exp, int afe, int isp) {
  int ret = 0;
  /* verify arguments */
  if (!fname)
    return -1;

  FILE* fp;
  fp = fopen(fname, "wt");
  if (!fp)
    return -1;

  ret = fprintf(fp, "exp=%d\n", exp);
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  ret = fprintf(fp, "afe=%d\n", afe);
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  ret = fprintf(fp, "isp=%d\n", isp);
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  ret = fclose(fp);
  if (ret == EOF) {
    logE("fclose error(%d).", ret);
  }

  return 0;
}
int FlashMgrM::dumpFlashAe(const char* fname,
                FlashCalibrationData flashCalibrationData,
                int len,
                int div) {
  int ret = 0;
  /* verify arguments */
  if (!fname)
    return -1;

  FILE* fp = fopen(fname, "wt");
  if (!fp)
    return -1;

  int i;
  ret = fprintf(fp,
          "    static short engTab[] =\n"
          "    {\n");
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  for (i = 0; i < len; i++) {
    if (i % div == 0) {
      ret = fprintf(fp, "        ");
      if (ret < 0) {
        logE("fprintf error(%d).", ret);
      }
    }
    ret = fprintf(fp, "%4d,", flashCalibrationData.engTabYTab[i]);
    if (ret < 0) {
      logE("fprintf error(%d).", ret);
    }
    if (i % div == (div - 1)) {
      ret = fprintf(fp, "\n");
      if (ret < 0) {
        logE("fprintf error(%d).", ret);
      }
    }
  }
  ret = fprintf(fp, "    };\n");
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  ret = fclose(fp);
  if (ret == EOF) {
    logE("fclose error(%d).", ret);
  }

  return 0;
}

int FlashMgrM::dumpFlashAwb(const char* fname,
                 FlashCalibrationData flashCalibrationData,
                 int len,
                 int isDual,
                 int dutyNum,
                 int dutyNumLt) {
  int ret = 0;
  /* verify arguments */
  if (!fname)
    return -1;

  FILE* fp = fopen(fname, "wt");
  if (!fp)
    return -1;

  ret = fprintf(fp, "{{\n");
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }

  int i;
  for (i = 0; i < len; i = i+2) {
    if (isDual) {
      int duty = 0;
      int dutyLt = 0;
      FlashDuty::ind2duty(i, &duty, &dutyLt, dutyNum, dutyNumLt, isDual);
      ret = fprintf(fp, "    {%4d,%4d},  //duty=%d, dutyLt=%d\n",
                    flashCalibrationData.flashWBGain[i],
                    flashCalibrationData.flashWBGain[i + 1],
                    duty, dutyLt);
      if (ret < 0) {
        logE("fprintf error(%d).", ret);
      }
    } else {
      ret = fprintf(fp, "    {%4d,%4d},\n",
                    flashCalibrationData.flashWBGain[i],
                    flashCalibrationData.flashWBGain[i + 1]);
      if (ret < 0) {
        logE("fprintf error(%d).", ret);
      }
    }
  }
  ret = fprintf(fp, "}}\n");
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  ret = fclose(fp);
  if (ret == EOF) {
    logE("fclose error(%d).", ret);
  }

  return 0;
}

int FlashMgrM::dumpDequeCaliData(const char* fname,
                      const dqCaliData& caliData1,
                      const dqCaliData& caliData2,
                      const dqCaliData& caliData3,
                      int driverFault) {
  int ret = 0;
  /* verify arguments */
  if (!fname)
    return -1;

  FILE* fp = fopen(fname, "wt");
  if (!fp)
    return -1;

  int i, j;
  ret = fprintf(fp, "t\texp\tafe\tisp\tduty\tdutyLt\ty\tr\tg\tb\n");
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  for (j = 0; j < static_cast<int>(caliData1.size()); j++)
    for (i = 0; i < FLASH_CALI_FRAME; i++) {
      ret = fprintf(fp, "%d\t%d\t%d\t%d\t%d\t%d\t%5.3f\t%5.3f\t%5.3f\t%5.3f\n",
              caliData1[j].t[i], caliData1[j].exp, caliData1[j].afe,
              caliData1[j].isp, caliData1[j].duty, caliData1[j].dutyLT,
              caliData1[j].y[i], caliData1[j].r[i], caliData1[j].g[i],
              caliData1[j].b[i]);
      if (ret < 0) {
        logE("fprintf error(%d).", ret);
      }
    }
  ret = fprintf(fp, "============\n");
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  for (j = 0; j < static_cast<int>(caliData2.size()); j++)
    for (i = 0; i < FLASH_CALI_FRAME; i++) {
      ret = fprintf(fp, "%d\t%d\t%d\t%d\t%d\t%d\t%5.3f\t%5.3f\t%5.3f\t%5.3f\n",
              caliData2[j].t[i], caliData2[j].exp, caliData2[j].afe,
              caliData2[j].isp, caliData2[j].duty, caliData2[j].dutyLT,
              caliData2[j].y[i], caliData2[j].r[i], caliData2[j].g[i],
              caliData2[j].b[i]);
      if (ret < 0) {
        logE("fprintf error(%d).", ret);
      }
    }
  ret = fprintf(fp, "============\n");
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  for (j = 0; j < static_cast<int>(caliData3.size()); j++)
    for (i = 0; i < FLASH_CALI_FRAME; i++) {
      ret = fprintf(fp, "%d\t%d\t%d\t%d\t%d\t%d\t%5.3f\t%5.3f\t%5.3f\t%5.3f\n",
              caliData3[j].t[i], caliData3[j].exp, caliData3[j].afe,
              caliData3[j].isp, caliData3[j].duty, caliData3[j].dutyLT,
              caliData3[j].y[i], caliData3[j].r[i], caliData3[j].g[i],
              caliData3[j].b[i]);
      if (ret < 0) {
        logE("fprintf error(%d).", ret);
      }
    }
  ret = fprintf(fp, "============\n");
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  ret = fprintf(fp, "Flash Driver Fault:%d\n", driverFault);
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  ret = fprintf(fp, "none zero is error, need to check driver data sheet.\n");
  if (ret < 0) {
    logE("fprintf error(%d).", ret);
  }
  ret = fclose(fp);
  if (ret == EOF) {
    logE("fclose error(%d).", ret);
  }

  return 0;
}

static int verifyDuty(int* duty, const int dutyNum) {
  if (*duty < -1) {
    *duty = -1;
    return -1;
  }

  if (*duty >= dutyNum) {
    *duty = dutyNum - 1;
    return -1;
  }

  return 0;
}

/***********************************************************
 * Calibration
 **********************************************************/
int cmpCaliData(const void* a, const void* b) {
  const CaliData* pa = reinterpret_cast<const CaliData*>(a);
  const CaliData* pb = reinterpret_cast<const CaliData*>(b);
  if (pa->ref > pb->ref)
    return -1;
  else if (pa->ref < pb->ref)
    return 1;
  else
    return 0;
}

int FlashMgrM::flashFullCalibration(flash_exe_para* para, flash_exe_rep* rep) {
  static int state = FLASH_CALI_STATE_INIT;
  static int dutyNum;
  static int dutyNumLt;
  static int preStateEndCnt = -1;
  static int exp;
  static int afe;
  static int isp;
  static int dutyIndex = 0;
  static int frameTar = 0;
  static int frameBase = 0;
  static int ratioRound = 0;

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
    g_CaliData3.clear();

    /* clear vector */
    g_dutyArr.clear();
    g_dutyArrLt.clear();

    dutyNum = 0;
    dutyNumLt = 0;

    preStateEndCnt = 0;

    exp = 0;
    afe = 0;
    isp = 0;

    dutyIndex = 0;
    frameTar = 0;
    frameBase = 0;
    ratioRound = 1;
    state = FLASH_CALI_STATE_INIT;

    mCaliInfo.flash_cali_state = 1;
  }

  mPfFrameCount++;

  if (state == FLASH_CALI_STATE_INIT) {
    logI("[%s] state(INIT).", __FUNCTION__);

    FlashAlgoAdapter::getInstance(mSensorIdx)->getFlashCaliDB(
      &caliDBDataTypeDefault,
      &claibrationDataDefault);
    FlashAlgoAdapter::getInstance(mSensorIdx)->getFlashCaliDB(&caliDBDataType,
      &claibrationData);

    dutyNum = mDutyNum;
    dutyNumLt = 1;

    int isDual = cust_isDualFlashSupport(mFacingSensor);
    if (isDual < 0)
      logE("[%s] cust_isDualFlashSupport return(%d).", __FUNCTION__, isDual);
    if (!isDual) {
      /* create duty array */
      int calibrationNum = 0;
      int calibrationDuty = 0;
      calibrationNum = PROPERTY_GET(FLASH_CALI_NUM, -1);
      calibrationDuty = PROPERTY_GET(FLASH_CALI_DUTY, -1);
      if (calibrationNum != -1) {
        g_dutyArr.push_back(-1);
        g_dutyArrLt.push_back(-1);
        for (i = 0; i < calibrationNum; i++) {
          g_dutyArr.push_back(calibrationDuty);
          g_dutyArrLt.push_back(-1);
        }
        g_dutyArr.push_back(-1);
        g_dutyArrLt.push_back(-1);
      } else {
        g_dutyArr.push_back(-1);
        g_dutyArrLt.push_back(-1);
        for (i = 0; i < mDutyNum; i++) {
          g_dutyArr.push_back(i);
          g_dutyArrLt.push_back(-1);
        }
        g_dutyArr.push_back(-1);
        g_dutyArrLt.push_back(-1);
      }
    } else {
      /* create duty array */
      int calibrationNum = 0;
      int calibrationDuty = 0;
      int calibrationDutyLt = 0;
      calibrationNum = PROPERTY_GET(FLASH_CALI_NUM, -1);
      calibrationDuty = PROPERTY_GET(FLASH_CALI_DUTY, -1);
      calibrationDutyLt = PROPERTY_GET(FLASH_CALI_DUTYLT, -1);
      if (calibrationNum != -1) {
        g_dutyArr.push_back(-1);
        g_dutyArrLt.push_back(-1);
        for (i = 0; i < calibrationNum; i++) {
          g_dutyArr.push_back(calibrationDuty);
          g_dutyArrLt.push_back(calibrationDutyLt);
        }
        g_dutyArr.push_back(-1);
        g_dutyArrLt.push_back(-1);
      } else {
        g_dutyArr.push_back(-1);
        g_dutyArrLt.push_back(-1);
        dutyNumLt = mDutyNumLT;
        for (j = -1; j < mDutyNumLT; j++)
          for (i = -1; i < mDutyNum; i++) {
            g_dutyArr.push_back(i);
            g_dutyArrLt.push_back(j);
          }
        g_dutyArr.push_back(-1);
        g_dutyArrLt.push_back(-1);
      }
    }

    /* init strobe */
    mDriverSetting.setInCharge = 1;

    /* init AE */
    doAeInit();

    /* update status */
    state = FLASH_CALI_STATE_AE;
    preStateEndCnt = mPfFrameCount;
  }

  if (state == FLASH_CALI_STATE_AE) {
    logI("[%s] state(AE).", __FUNCTION__);
    if (mPfFrameCount % FLASH_CALI_AE_CYCLE_FRAME == 0) {
      /* set mas duty */
      int duty = 0;
      int dutyLt = 0;
      int isDual = cust_isDualFlashSupport(mFacingSensor);
      if (isDual < 0)
        logE("[%s] cust_isDualFlashSupport return(%d).", __FUNCTION__, isDual);
      if (isDual) {
        /* get max duty and verify */
        FlashCustomAdapter::getInstance(mSensorIdx)
            ->getFlashMaxIDuty(&duty, &dutyLt);

        verifyDuty(&duty, dutyNum);
        verifyDuty(&dutyLt, dutyNumLt);
        logI("[%s] set max duty(%d/%d,%d/%d)",
             __FUNCTION__,
             duty, dutyNum,
             dutyLt, dutyNumLt);
      } else {
        /* set max duty and verify */
        duty = dutyNum - 1;
        verifyDuty(&duty, dutyNum);
        logI("[%s] set max duty(%d/%d)",
             __FUNCTION__,
             duty, dutyNum);
      }
      /* enable strobe */
      mDriverSetting.duty = duty;
      mDriverSetting.dutyLt = dutyLt;
      mDriverSetting.timeout = 300;
      mDriverSetting.timeoutLt = 300;
      mCaliInfo.cali_flash_en = true;

    } else if (mPfFrameCount % FLASH_CALI_AE_CYCLE_FRAME == 4) {
      /*
       * At each AE cycle plus 3 frames
       * - get mean of yrgb from AAO
       * - turn off flashlight
       * - adjust AE exposure level to target y
       */

      /* get mean of yrgb */
      double yrgb[4] = {0};
      cal_1_4_yrgb_mean(para->staBuf, para->staX, para->staY, yrgb,
                        mLinearOutputEn);
      logI("[%s] yrgb(%5.3lf,%5.3lf,%5.3lf,%5.3lf).",
           __FUNCTION__,
           yrgb[0], yrgb[1], yrgb[2], yrgb[3]);

      /* disable strobe */
      mCaliInfo.cali_flash_en = false;

      /* do AE */
      AeIn in;
      AeOut out;
      in.sensorDev = mSensorIdx;
      in.y = yrgb[2];
      in.tar = 200;
      in.tarMax = 220;
      in.tarMin = 180;
      err = doAe(&in, &out);

      if (out.isEnd) {
        /* get calibration exposure parameters */
        exp = out.exp;
        afe = out.afe;
        isp = out.isp;

        int calibrationExp = 0;
        int calibrationAfe = 0;
        int calibrationIsp = 0;
        calibrationExp = PROPERTY_GET(FLASH_CALI_EXP, -1);
        calibrationAfe = PROPERTY_GET(FLASH_CALI_AFE, -1);
        calibrationIsp = PROPERTY_GET(FLASH_CALI_ISP, -1);
        if (calibrationExp != -1 && calibrationAfe != -1 &&
            calibrationIsp != -1) {
          exp = calibrationExp;
          afe = calibrationAfe;
          isp = calibrationIsp;
          setExp(in.sensorDev, exp, afe, isp);
        }

        /* dump calibration exposure parameters */
        logI("[%s] calibration AE exp(%d), afe(%d), isp(%d)",
             __FUNCTION__,
             exp, afe, isp);

        logI("[%s] dump calibration AE exposure level.", __FUNCTION__);
        dumpExp(FLASH_PATH_CALI_AE_TXT, exp, afe, isp);

        claibrationDataDefault.engTabExp = exp;
        claibrationDataDefault.engTabAfeGain = afe;
        claibrationDataDefault.engTabIspGain = isp;

        claibrationData.engTabExp = exp;
        claibrationData.engTabAfeGain = afe;
        claibrationData.engTabIspGain = isp;

        /* update status */
        state = FLASH_CALI_STATE_AE_POST;
        preStateEndCnt = mPfFrameCount;
      }
    }

  } else if (state == FLASH_CALI_STATE_AE_POST) {
    logI("[%s] state(AE POST).", __FUNCTION__);

    if (mPfFrameCount > preStateEndCnt + FLASH_CALI_AE_POST_FRAME) {
      /* update status */
      state = FLASH_CALI_STATE_RUN;
      preStateEndCnt = mPfFrameCount;
    }

  } else if (state == FLASH_CALI_STATE_RUN) {
    logI("[%s] state(RUN).", __FUNCTION__);

    if (mPfFrameCount == preStateEndCnt + 1) {
      /* init duty index */
      dutyIndex = 0;

      /* init frame base and target */
      frameBase = mPfFrameCount;
      frameTar = mPfFrameCount + 40;
    }

  NextId:
    if (mPfFrameCount == frameTar) {
      if (ratioRound == 2) {
        /* get max y */
        float maxY = 0;
        for (j = 0; j < FLASH_CALI_FRAME; j++)
          maxY = std::max(maxY, g_CaliData[dutyIndex].g[j]);

        if (maxY < 50 && !adjExp(&exp, &afe, &isp)) {
          /* adjust exposure level and do it again
           *
           * Note, the duty is already sort with decrease.
           * This will not lead to over exposure.
           */
          adjExp(&exp, &afe, &isp, 4);
          g_CaliData.pop_back();
        } else {
          dutyIndex++;
        }
      } else {
        dutyIndex++;
      }
      /* update frame base and target */
      frameBase = mPfFrameCount;
      frameTar = mPfFrameCount + 40;
    }

    int count;
    count = mPfFrameCount - frameBase;
    logI("[%s] id(%d), count(%d)",
         __FUNCTION__,
         dutyIndex, count);

    /* end or next round */
    if (dutyIndex >= static_cast<int>(g_dutyArr.size())) {
      if (ratioRound == 1) {
        ratioRound = 2;

        /* clear duty array */
        g_dutyArr.clear();
        g_dutyArrLt.clear();

        /* get calibration data dark */
        int sz;
        sz = g_CaliData.size();
        g_CaliDataDark[0] = g_CaliData[0];
        g_CaliDataDark[1] = g_CaliData[sz - 1];

        /* remove front and back */
        g_CaliData.pop_back();
        g_CaliData.pop_front();

        /* get g_CaliData2 from which max y is under 50 in g_CaliData */
        for (i = 0; i < static_cast<int>(g_CaliData.size()); i++) {
          int j;
          float maxY = 0;
          for (j = 0; j < FLASH_CALI_FRAME; j++)
            maxY = std::max(maxY, g_CaliData[i].g[j]);

          if (maxY < 50) {
            CaliData tmp;
            tmp = g_CaliData[i];
            tmp.ref = maxY;
            g_CaliData2.push_back(tmp);
          }
        }

        /* get g_CaliData1 */
        g_CaliData1 = g_CaliData;

        sz = g_CaliData2.size();
        if (!sz) {
          /* update status */
          preStateEndCnt = mPfFrameCount;
          state = FLASH_CALI_STATE_END;
          goto FUNC_NEXT;

        } else {
          /* sort g_CaliData2 */
          CaliData* tmp;
          tmp = new CaliData[sz];
          for (i = 0; i < sz; i++)
            tmp[i] = g_CaliData2[i];
          qsort(tmp, sz, sizeof(CaliData), cmpCaliData);
          for (i = 0; i < sz; i++)
            g_CaliData2[i] = tmp[i];
          delete[] tmp;

          /* set duty array */
          for (i = 0; i < sz; i++) {
            g_dutyArr.push_back(g_CaliData2[i].duty);
            g_dutyArrLt.push_back(g_CaliData2[i].dutyLT);
          }
          g_CaliData2.clear();
          g_CaliData.clear();
          adjExp(&exp, &afe, &isp, 4);

          /* reset duty index */
          dutyIndex = 0;

          /* reset frame base and target */
          frameBase = mPfFrameCount + 1;
          frameTar = mPfFrameCount + 41;
          goto FUNC_NEXT;
        }
      } else {
        g_CaliData2 = g_CaliData;

        /* update status */
        state = FLASH_CALI_STATE_END;
        preStateEndCnt = mPfFrameCount;

        goto FUNC_NEXT;
      }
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

      /* generate calibration data */
      CaliData tmp;
      tmp.duty = g_dutyArr[dutyIndex];
      tmp.dutyLT = g_dutyArrLt[dutyIndex];
      tmp.exp = exp;
      tmp.afe = afe;
      tmp.isp = isp;
      g_CaliData.push_back(tmp);

      if (ratioRound == 2)
        setExp(mSensorIdx, exp, afe, isp);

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
      double yrgb[4] = {0};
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
      logI("[%s] id(%d), index(%d), "
           "yrgb(%5.3lf,%5.3lf,%5.3lf,%5.3lf).",
           __FUNCTION__,
           dutyIndex, index,
           g_CaliData[dataIndex].y[index],
           g_CaliData[dataIndex].r[index],
           g_CaliData[dataIndex].g[index],
           g_CaliData[dataIndex].b[index]);
    }

  } else if (state == FLASH_CALI_STATE_END) {
    logI("[%s] state(END).", __FUNCTION__);

    /* dump calibration data */
    int driverFault = mDriverInfo.driverFault;
    dumpDequeCaliData(FLASH_PATH_CALI_ALL_TXT, g_CaliData1, g_CaliData2,
                      g_CaliData3, driverFault);

    /* get diff of dark y */
    double ymDark1 = 0;
    double ymDark2 = 0;
    double difY;
    for (i = 0; i < FLASH_CALI_FRAME; i++) {
      ymDark1 += g_CaliDataDark[0].y[i];
      ymDark2 += g_CaliDataDark[1].y[i];
    }
    ymDark1 /= FLASH_CALI_FRAME;
    ymDark2 /= FLASH_CALI_FRAME;
    difY = ymDark1 - ymDark2;
    if (difY < 0)
      difY = -difY;

    /* check light source constancy */
    if (difY > 10) {
      err = e_LightSourceNotConstant;
      goto FUNC_END;
    }

    /* get ob of y */
    float yob = (ymDark1 + ymDark2) / 2;

    /* get max of y */
    float ymax = 0;
    for (i = 0; i < static_cast<int>(g_CaliData1.size()); i++)
      for (j = 0; j < FLASH_CALI_FRAME; j++)
        ymax = std::max(ymax, g_CaliData1[i].y[j]);

    /* check object distance */
    if (ymax < 2 * yob) {
      err = e_ObjIsFar;
      goto FUNC_END;
    }

    /* OB and normalize y to [0-9999] */
    for (i = 0; i < static_cast<int>(g_CaliData1.size()); i++)
      for (j = 0; j < FLASH_CALI_FRAME; j++)
        g_CaliData1[i].y[j] = (g_CaliData1[i].y[j] - yob) / (ymax - yob) * 9999;

    /* get max of y and related rgb */
    int ind;
    int duty;
    int dutyLt;
    int isDual = cust_isDualFlashSupport(mFacingSensor);
    if (isDual < 0)
      logE("[%s] cust_isDualFlashSupport return(%d).", __FUNCTION__, isDual);
    double Vr;
    double Vg;
    double Vb;
    for (i = 0; i < FLASH_CUSTOM_MAX_DUTY_NUM; i++) {
      ymax = -1;
      Vr = -1;
      Vg = -1;
      Vb = -1;

      if (!FlashDuty::ind2duty(i, &duty, &dutyLt, dutyNum, dutyNumLt, isDual)) {
        /* search from calibration data 1 */
        ind = -1;
        for (j = 0; j < static_cast<int>(g_CaliData1.size()); j++) {
          if (g_CaliData1[j].duty == duty &&
              (g_CaliData1[j].dutyLT == dutyLt || !isDual)) {
            ind = j;
            break;
          }
        }

        if (ind != -1) {
          for (j = 0; j < FLASH_CALI_FRAME; j++)
            if (ymax < g_CaliData1[ind].y[j]) {
              ymax = g_CaliData1[ind].y[j];
              Vr = g_CaliData1[ind].r[j];
              Vg = g_CaliData1[ind].g[j];
              Vb = g_CaliData1[ind].b[j];
            }
        }
        /* search from calibration data 2 */
        if (ind != -1 && Vg <= 50) {
          ind = -1;
          for (j = 0; j < static_cast<int>(g_CaliData2.size()); j++) {
            if (g_CaliData2[j].duty == duty &&
                (g_CaliData2[j].dutyLT == dutyLt || !isDual)) {
              ind = j;
              break;
            }
          }
          if (ind != -1) {
            double ymax2 = 0;
            for (j = 0; j < FLASH_CALI_FRAME; j++) {
              if (ymax2 < g_CaliData2[ind].y[j]) {
                ymax2 = g_CaliData2[ind].y[j];
                Vr = g_CaliData2[ind].r[j];
                Vg = g_CaliData2[ind].g[j];
                Vb = g_CaliData2[ind].b[j];
              }
            }
          }
        }
      }

      claibrationDataDefault.engTabYTab[i] = ymax;
      claibrationDataDefault.flashWBGain[2 * i] = Vg * 512 / Vr;
      claibrationDataDefault.flashWBGain[2 * i + 1] = Vg * 512 / Vb;

      claibrationData.engTabYTab[i] = ymax;
      claibrationData.flashWBGain[2 * i] = Vg * 512 / Vr;
      claibrationData.flashWBGain[2 * i + 1] = Vg * 512 / Vb;
    }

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
                   FLASH_CUSTOM_MAX_DUTY_NUM* 2, 0, dutyNum, dutyNumLt);
    }

    FlashAlgoAdapter::getInstance(mSensorIdx)->setFlashCaliDB(
      &caliDBDataTypeDefault,
      &claibrationDataDefault,
      para->db_path);
    FlashAlgoAdapter::getInstance(mSensorIdx)->setFlashCaliDB(&caliDBDataType,
                                                              &claibrationData,
                                                              para->db_path);

    /* clear data deque */
    g_CaliData.clear();
    g_CaliData1.clear();
    g_CaliData2.clear();
    g_CaliData3.clear();

    /* clear duty array */
    g_dutyArr.clear();
    g_dutyArrLt.clear();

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

FUNC_NEXT:
FUNC_END:
  if (err) {
    logI("[%s] calibration failed(%d).", __FUNCTION__, err);

    /* update flash info */
    rep->isEnd = 1;
    mCapRep.isMainFlash = 0;

    /* uninit strobe */
    mDriverSetting.setInCharge = inCharge;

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

void FlashMgrM::setAeExp(int exp, int afe, int isp) {
  mSensorSetting.exp = exp;
  mSensorSetting.afe = afe;
  mSensorSetting.isNeedSetSensor = 1;

  int temp_iso;

  mAeSetting.expTable.cnt = 1;
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].exposure_ns
    = (uint64_t)exp * 1000;
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].afe_gain = afe;
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].isp_gain = isp;
  gainToIso(afe, isp, &temp_iso);
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].iso = temp_iso;
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].iso_base = mIsoBase;
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].mode = AE_EXP_MODE_NE_T;
  mAeSetting.updatePreviewParams = 1;
}
