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

#ifndef AAA_COMMON_FLASH_MGR_FLASH_PLINE_H_
#define AAA_COMMON_FLASH_MGR_FLASH_PLINE_H_

#include <FlashAlg.h>
#include <flash_awb_param.h>  // needed by FlashAlg.h
#include <flash_param.h>      // needed by FlashAlg.h
#include <flash_mgr.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_setting.h>

class FlashPline {
 public:
  FlashPline();
  explicit FlashPline(const flash_config_info& config,
                      flash_util_ptr utilPtr);
  ~FlashPline();
  int convertAePlineToPline(PLine* p,
                            strAETable* pAePline,
                            int maxExp,
                            int flickerMode);

  int convertAeAnchorTableToPline(PLine* p,
                                  ae_pline_anchor_table* pTable,
                                  int maxExp,
                                  int flickerMode);

 private:
  evSetting* pEvSetting;
  flash_config_info pline_config_;
  int8_t flicker_mode_;
  void printPLineConfig(const flash_config_info& config);
  void printPLineContent(PLine* p);
  void printAnchorTableContent(ae_pline_anchor_table* pTable);
  int getPLineTableLength(ae_pline_anchor_table* pTable);
  int buildPLine(PLine* p, ae_pline_anchor_table* pTable);
  void switchExpSetting(uint32_t* exp, uint32_t* afe, uint32_t* isp,
    const flash_config_info& config, uint8_t flag);
  flash_util_ptr m_util_list;
};

class FlashPlineTool {
 public:
  static int searchAePlineIndex(int* ind,
                                strAETable* pAePline,
                                int exp,
                                int afe,
                                int isp);
  static int dumpAePline(const char* fname, strAETable* pAePline);
  static int dumpPline(const char* fname, PLine* pPline);
};

class ExposureSettingHelper {
 public:
 private:
  ae_pline_anchor_table m_AnchorTable;
  uint32_t m_SensorMode;
};

#endif  // AAA_COMMON_FLASH_MGR_FLASH_PLINE_H_
