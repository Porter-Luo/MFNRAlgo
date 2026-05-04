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

#define LOG_TAG "FlashPlineTool"

/* camera common headers */
#include <flash_pline.h>
#include <flash_utils.h>

/* camera headers */
#include <platform/flash_platform_adapter.h>

#include <stdlib.h>
#include <cmath>

#define FLASH_PATH_AE_PLINE "/data/vendor/flash/ae_pline.txt"
#define FLASH_PATH_FLASH_ALGO_PLINE "/data/vendor/flash/flash_algo_pline.txt"

#define PLINE_AFE_GAIN_BASE 1024.0
#define PLINE_ISP_GAIN_BASE 1024.0

#define PROP_FLASH_PLINE_DUMP "vendor.flash_pline_dump"

/***********************************************************
 * FlashPline
 **********************************************************/
FlashPline::FlashPline() {
  pEvSetting = NULL;
  memset(&pline_config_, 0, sizeof(flash_config_info));
  memset(&m_util_list, 0, sizeof(flash_util_ptr));
  flicker_mode_ = 0;
}

FlashPline::FlashPline(const flash_config_info& config,
                       flash_util_ptr utilPtr)
  : pEvSetting(NULL) {
  // setDebug();
  memcpy(&pline_config_, &config, sizeof(flash_config_info));
  m_util_list = utilPtr;
  flicker_mode_ = 0;
  printPLineConfig(pline_config_);
}

FlashPline::~FlashPline() {
  if (pEvSetting) {
    delete[] pEvSetting;
    pEvSetting = NULL;
  }
}

int FlashPline::convertAePlineToPline(PLine* p,
                                      strAETable* pAePline,
                                      int maxExp,
                                      int flickerMode) {
  logI("convertAePlineToPline().");

  int i;
  int len = pAePline->u4TotalIndex;
  int ispGainBase = FlashPlatformAdapter::getIspGainBase();
  int afeGainBase = FlashPlatformAdapter::getAfeGainBase();

  if (len <= 0) {
    logI("len is not valid");
    return -1;
  }

  /* allocate flash algo pline table */
  if (pEvSetting)
    delete[] pEvSetting;
  pEvSetting = new evSetting[len]();

  /* choose AE pline table with flicker mode */
  if (flickerMode == FLASH_FLICKER_AUTO_60HZ)
    pAePline->pCurrentTable = &pAePline->sTable60Hz;
  else
    pAePline->pCurrentTable = &pAePline->sTable50Hz;

  /* check if over the max exposure time */
  double evModify = 0;
  double maxGainLevel = 0;
  int maxAfe = 0;
  int maxIsp = 0;
  if (maxExp) {
    if (static_cast<int>
        (pAePline->pCurrentTable->sPlineTable[len - 1].u4Eposuretime) >
        maxExp) {
      evModify =
          10 * std::log2(
                   pAePline->pCurrentTable->sPlineTable[len - 1].u4Eposuretime /
                   static_cast<double>(maxExp));
      maxAfe = pAePline->pCurrentTable->sPlineTable[len - 1].u4AfeGain;
      maxIsp = pAePline->pCurrentTable->sPlineTable[len - 1].u4IspGain *
               ispGainBase / PLINE_ISP_GAIN_BASE;
      maxGainLevel = static_cast<double>(maxAfe) * maxIsp;
    }
  }

  /* flash algo pline */
  p->i4MaxBV = pAePline->i4MaxBV;
  p->i4MinBV = pAePline->i4MinBV + evModify;
  p->u4TotalIndex = pAePline->u4TotalIndex;
  p->i4StrobeTrigerBV = pAePline->i4StrobeTrigerBV;
  p->pCurrentTable = pEvSetting;
  p->ispGainBase = ispGainBase;
  p->afeGainBase = afeGainBase;

  for (i = 0; i < len; i++) {
    int exp = pAePline->pCurrentTable->sPlineTable[i].u4Eposuretime;
    int afe = pAePline->pCurrentTable->sPlineTable[i].u4AfeGain;
    int isp = pAePline->pCurrentTable->sPlineTable[i].u4IspGain * ispGainBase /
              PLINE_ISP_GAIN_BASE;
    if (!maxExp) {
      p->pCurrentTable[i].u4Eposuretime = exp;
      p->pCurrentTable[i].u4AfeGain = afe;
      p->pCurrentTable[i].u4IspGain = isp;
    } else if (exp <= maxExp) {
      p->pCurrentTable[i].u4Eposuretime = exp;
      p->pCurrentTable[i].u4AfeGain = afe;
      p->pCurrentTable[i].u4IspGain = isp;
    } else if (exp > maxExp) {
      double gainLevel = static_cast<double>(exp) * afe * isp / maxExp;
      p->pCurrentTable[i].u4Eposuretime = maxExp;
      if (gainLevel > maxGainLevel) {
        p->pCurrentTable[i].u4AfeGain = maxAfe;
        p->pCurrentTable[i].u4IspGain = maxIsp;
      } else if ((gainLevel / afeGainBase) > maxAfe && maxAfe > 0) {
        p->pCurrentTable[i].u4AfeGain = maxAfe;
        p->pCurrentTable[i].u4IspGain =
            static_cast<double>(exp) * afe * isp / maxExp / maxAfe;
      } else {
        p->pCurrentTable[i].u4AfeGain = gainLevel / afeGainBase;
        p->pCurrentTable[i].u4IspGain = ispGainBase;
      }
    }
    p->pCurrentTable[i].uIris = pAePline->pCurrentTable->sPlineTable[i].uIris;
    p->pCurrentTable[i].uSensorMode =
        pAePline->pCurrentTable->sPlineTable[i].uSensorMode;
    p->pCurrentTable[i].uFlag = pAePline->pCurrentTable->sPlineTable[i].uFlag;
  }

  return 0;
}

void FlashPline::printPLineConfig(const flash_config_info& config) {
  logD("minGain(%d),maxGain(%d),gainStep(%d),expMin(%d),expUnitNs(%d)"
       "isoBase(%d),miniIso(%d)",
       config.sensorMinGain, config.sensorMaxGain,
       config.sensorGainStepUnit, config.sensorMinTimeNs,
       config.sensorExpUnitNs, config.sensorIsoBase, config.sensorMiniIso);
}


void FlashPline::printPLineContent(PLine* p) {
  logD("MaxBV(%d),MinBV(%d),StrobeBV(%d),AFE_Base(%d),ISP_Base(%d),cnt(%d)",
       p->i4MaxBV, p->i4MinBV, p->i4StrobeTrigerBV, p->afeGainBase,
       p->ispGainBase, p->u4TotalIndex);

  for (int i = 0; i < p->u4TotalIndex; i++)
    logD("index(%03d), exp(%06d/%05d/%05d), xxx(%d/%d/%d)", i,
         p->pCurrentTable[i].u4Eposuretime,
         p->pCurrentTable[i].u4AfeGain,
         p->pCurrentTable[i].u4IspGain,
         static_cast<int>(p->pCurrentTable[i].uIris),
         static_cast<int>(p->pCurrentTable[i].uSensorMode),
         static_cast<int>(p->pCurrentTable[i].uFlag));
}

void FlashPline::printAnchorTableContent(ae_pline_anchor_table* pTable) {
  for (int i = 0; i < pTable->cnt; i++)
    logD("index(%03d), min(%06llu/%05d), max(%06llu/%05d)",
       i,
       pTable->table[i].exp_min_ns/1000,
       pTable->table[i].iso_ratio_min/1000,
       pTable->table[i].exp_max_ns/1000,
       pTable->table[i].iso_ratio_max/1000);
}

int FlashPline::getPLineTableLength(ae_pline_anchor_table* pTable) {
  if (pTable == NULL) {
    logI("input Table NULL");
    return -1;
  }

  logD("min(%06llu/%05d), max(%06llu/%05d)",
       pTable->table[0].exp_min_ns/1000,
       pTable->table[0].iso_ratio_min/1000,
       pTable->table[pTable->cnt-1].exp_max_ns/1000,
       pTable->table[pTable->cnt-1].iso_ratio_max/1000);

  double max_ISO = pTable->table[pTable->cnt-1].iso_ratio_max;
  double max_EXP = pTable->table[pTable->cnt-1].exp_max_ns;
  double min_ISO = pTable->table[0].iso_ratio_min;
  if (pTable->table[0].exp_min_ns < pline_config_.sensorMinTimeNs)
    pTable->table[0].exp_min_ns = pline_config_.sensorMinTimeNs;
  double min_EXP = pTable->table[0].exp_min_ns;

  return static_cast<int>(10*log2((max_ISO/min_ISO)*(max_EXP/min_EXP)));
}

int FlashPline::buildPLine(PLine* p, ae_pline_anchor_table* pTable) {
  if (p == NULL || pTable == NULL) {
    logI("input PLine/Table NULL");
    return -1;
  }

  int len = p->u4TotalIndex;
  uint32_t idx_curr = 0;
  bool isShutterFixed = (pTable->table[idx_curr].exp_min_ns ==
    pTable->table[idx_curr].exp_max_ns);
  double base_ev = (pTable->table[idx_curr].exp_min_ns/1000) *
    (pTable->table[idx_curr].iso_ratio_min/1000); /* temporary us * ratio */
  double next_ev = (pTable->table[idx_curr+1].exp_min_ns/1000) *
    (pTable->table[idx_curr+1].iso_ratio_min/1000); /* TODO us * ratio */
  double curr_ev = 0;
  int target_exp_us = 0;
  double target_iso_ratio = 1;
  int ispGainBase = FlashPlatformAdapter::getIspGainBase();
  int afeGainBase = FlashPlatformAdapter::getAfeGainBase();
  int maxAfeRatio = pline_config_.sensorMaxGain / afeGainBase;

  if (pTable->cnt == 1) {
    next_ev = (pTable->table[idx_curr].exp_max_ns/1000) *
      (pTable->table[idx_curr].iso_ratio_max/1000);

    for (int i = 0; i < len; i++) {
      curr_ev = base_ev * exp2(static_cast<double>(i)/10); /* TODO */
      if (curr_ev > next_ev) {
        break;
      }

      if (isShutterFixed) {
        target_exp_us = pTable->table[idx_curr].exp_min_ns/1000;
        target_iso_ratio = curr_ev / target_exp_us;
      } else {
        target_iso_ratio = pTable->table[idx_curr].iso_ratio_min/1000;
        target_exp_us = curr_ev / target_iso_ratio;
      }
      logD("exp/iso(%d/%f), ev_n/ev_c(%f/%f)", target_exp_us,
        target_iso_ratio, next_ev, curr_ev);

      p->pCurrentTable[i].u4Eposuretime = target_exp_us;
      if (target_iso_ratio <= maxAfeRatio) {
        p->pCurrentTable[i].u4AfeGain = target_iso_ratio * afeGainBase;
        p->pCurrentTable[i].u4IspGain = ispGainBase;
      } else {
        p->pCurrentTable[i].u4AfeGain = maxAfeRatio * afeGainBase;
        p->pCurrentTable[i].u4IspGain =
          target_iso_ratio / maxAfeRatio * ispGainBase;
      }
      switchExpSetting(&p->pCurrentTable[i].u4Eposuretime,
                       &p->pCurrentTable[i].u4AfeGain,
                       &p->pCurrentTable[i].u4IspGain,
                       pline_config_, 0);
    }
  } else {
    for (int i = 0; i < len; i++) {
      curr_ev = base_ev * exp2(static_cast<double>(i)/10); /* TODO */
      if (curr_ev > next_ev) {
        idx_curr++;
        if (idx_curr > pTable->cnt-1) {
          break;
        }
        isShutterFixed = (pTable->table[idx_curr].exp_min_ns ==
          pTable->table[idx_curr].exp_max_ns);
        if (idx_curr == pTable->cnt-1) {
          next_ev = (pTable->table[idx_curr].exp_max_ns/1000) *
            (pTable->table[idx_curr].iso_ratio_max/1000);
        } else {
          next_ev = (pTable->table[idx_curr+1].exp_min_ns/1000) *
            (pTable->table[idx_curr+1].iso_ratio_min/1000);
        }
      }

      if (isShutterFixed) {
        target_exp_us = pTable->table[idx_curr].exp_min_ns/1000;
        target_iso_ratio = curr_ev / target_exp_us;
      } else {
        target_iso_ratio = pTable->table[idx_curr].iso_ratio_min/1000;
        target_exp_us = curr_ev / target_iso_ratio;
      }
      logD("exp/iso(%d/%f), ev_n/ev_c(%f/%f)", target_exp_us,
        target_iso_ratio, next_ev, curr_ev);

      p->pCurrentTable[i].u4Eposuretime = target_exp_us;
      if (target_iso_ratio <= maxAfeRatio) {
        p->pCurrentTable[i].u4AfeGain = target_iso_ratio * afeGainBase;
        p->pCurrentTable[i].u4IspGain = ispGainBase;
      } else {
        p->pCurrentTable[i].u4AfeGain = maxAfeRatio * afeGainBase;
        p->pCurrentTable[i].u4IspGain =
          target_iso_ratio / maxAfeRatio * ispGainBase;
      }
      switchExpSetting(&p->pCurrentTable[i].u4Eposuretime,
                       &p->pCurrentTable[i].u4AfeGain,
                       &p->pCurrentTable[i].u4IspGain,
                       pline_config_, 0);
    }
  }
  return 0;
}

int FlashPline::convertAeAnchorTableToPline(PLine* p,
                                            ae_pline_anchor_table* pTable,
                                            int maxExp,
                                            int flickerMode) {
  logD("convertAeAnchorTableToPline()");

  if (p == NULL || pTable == NULL) {
    logI("input PLine/Table NULL");
    return -1;
  }

  /* unused parameters in PLine */
  p->i4MaxBV = 0;
  p->i4MinBV = 0;
  p->i4StrobeTrigerBV = 0;

  /* Base */
  int ispGainBase = FlashPlatformAdapter::getIspGainBase();
  int afeGainBase = FlashPlatformAdapter::getAfeGainBase();
  p->ispGainBase = ispGainBase;
  p->afeGainBase = afeGainBase;

  /* allocate flash algo pline table */
  int len = getPLineTableLength(pTable);

  if (len < 0) {
    logI("input PLine/Table NULL");
    return -1;
  }

  if (pEvSetting)
    delete[] pEvSetting;
  pEvSetting = new evSetting[len]();

  /* flash algo pline */
  p->u4TotalIndex = len;
  p->pCurrentTable = pEvSetting;

  flicker_mode_ = flickerMode;
  buildPLine(p, pTable);

  int dump = 0;
  dump = PROPERTY_GET(PROP_FLASH_PLINE_DUMP, 0);
  if (dump) {
    printPLineContent(p);
    printAnchorTableContent(pTable);
  }

  logD("convertAeAnchorTableToPline() -");
  return 0;
}

/***********************************************************
 * FlashPlineTool
 **********************************************************/
int FlashPlineTool::searchAePlineIndex(int* index,
                                       strAETable* pAePline,
                                       int exp,
                                       int afe,
                                       int isp) {
  /* verify arguments */
  if (!index || !pAePline)
    return -1;

  /* search index */
  int ispGainBase = FlashPlatformAdapter::getIspGainBase();
  int afeGainBase = FlashPlatformAdapter::getAfeGainBase();
  int i;
  double expLevelTarget = static_cast<double>(exp) * afe * isp
                          / (afeGainBase * ispGainBase);
  double expLevel;
  double diff;
  double minDiff = expLevelTarget;
  for (i = 0; i < static_cast<int>(pAePline->u4TotalIndex); i++) {
    expLevel = static_cast<double>
               (pAePline->pCurrentTable->sPlineTable[i].u4Eposuretime) *
               pAePline->pCurrentTable->sPlineTable[i].u4AfeGain *
               pAePline->pCurrentTable->sPlineTable[i].u4IspGain /
               (PLINE_AFE_GAIN_BASE * PLINE_ISP_GAIN_BASE);
    diff = std::abs(expLevel - expLevelTarget);
    if (minDiff > diff) {
      minDiff = diff;
      *index = i;
    }
  }
  // logI("searchAePlineIndex(): index(%d).", *index);

  return 0;
}

int FlashPlineTool::dumpAePline(const char* fname, strAETable* pAePline) {
  int i;
  FILE* fp;
  int ret = 0;

  /* verify arguments */
  if (!fname || !pAePline)
    return -1;

  fp = fopen(fname, "wt");
  if (!fp)
    return -1;

  for (i = 0; i < static_cast<int>(pAePline->u4TotalIndex); i++) {
    ret = fprintf(fp, "%d\t%d\t%d\n",
            pAePline->pCurrentTable->sPlineTable[i].u4Eposuretime,
            pAePline->pCurrentTable->sPlineTable[i].u4AfeGain,
            pAePline->pCurrentTable->sPlineTable[i].u4IspGain);
    if (ret < 0) {
      // logE("fprintf error(%d).", ret);
      return -1;
    }
  }
  ret = fclose(fp);
  if (ret == EOF) {
    // logE("fclose error(%d).", ret);
    return -1;
  }

  return 0;
}

int FlashPlineTool::dumpPline(const char* fname, PLine* pPline) {
  int i;
  FILE* fp;
  int ret = 0;

  /* verify arguments */
  if (!fname || !pPline)
    return -1;

  fp = fopen(fname, "wt");
  if (!fp)
    return -1;

  for (i = 0; i < static_cast<int>(pPline->u4TotalIndex); i++) {
    ret = fprintf(fp, "%d\t%d\t%d\n", pPline->pCurrentTable[i].u4Eposuretime,
            pPline->pCurrentTable[i].u4AfeGain,
            pPline->pCurrentTable[i].u4IspGain);
    if (ret < 0) {
      // logE("fprintf error(%d).", ret);
      return -1;
    }
  }
  ret = fclose(fp);
  if (ret == EOF) {
    // logE("fclose error(%d).", ret);
     return -1;
  }

  return 0;
}

void FlashPline::switchExpSetting(uint32_t* exp, uint32_t* afe,
  uint32_t* isp, const flash_config_info& config, uint8_t flag) {
  uint32_t temp_exp, temp_afe, temp_isp;
  double temp_ev, temp_gain;
  uint16_t freq = (flicker_mode_ == 2)? 120: 100;
  uint32_t base_shutter = 1e9 / freq;
  uint32_t min_gain = config.sensorMinGain;
  uint32_t max_gain = config.sensorMaxGain;
  uint32_t gain_step = config.sensorGainStepUnit;
  uint32_t min_shutter = config.sensorMinTimeNs;
  uint32_t shutter_step = config.sensorExpUnitNs;
  uint16_t ispGainBase = FlashPlatformAdapter::getIspGainBase();
  uint16_t afeGainBase = FlashPlatformAdapter::getAfeGainBase();
  temp_ev = static_cast<double>(*exp) * (*afe) * (*isp);

  temp_exp = (*exp) * 1e3;
  temp_exp = (temp_exp > base_shutter)?
             (temp_exp / base_shutter) * base_shutter:
             temp_exp;
  temp_exp = (temp_exp > min_shutter)?
             ((temp_exp + shutter_step / 2) / shutter_step) * shutter_step:
             min_shutter;
  temp_exp /= 1e3;
  temp_gain = temp_ev / temp_exp;
  temp_afe = static_cast<uint32_t>((temp_gain / ispGainBase) / gain_step) *
             gain_step;
  temp_afe = (temp_afe > max_gain)? max_gain:
             (temp_afe < min_gain)? min_gain: temp_afe;
  temp_isp = temp_ev / temp_exp / temp_afe;
  logD("(%06d/%05d/%05d)->(%06d/%05d/%05d)",
    *exp, *afe, *isp, temp_exp, temp_afe, temp_isp);
  *exp = temp_exp;
  *afe = temp_afe;
  *isp = temp_isp;
}
