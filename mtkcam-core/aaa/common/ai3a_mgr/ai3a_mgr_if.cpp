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
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "ai3a_mgr_if_v4l2"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <ai3a_mgr/ai3a_mgr.h>
#include <ai3a_mgr/ai3a_mgr_if.h>

#include <vector>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
IAi3aMgr& IAi3aMgr::GetInstance() {
  static IAi3aMgr singleton;
  return singleton;
}

int32_t IAi3aMgr::Init(int32_t idx, const ai3a_init_info_t& ai3a_init_info) {
  Ai3aMgr::getInstance(idx)->Init(ai3a_init_info);
  return 0;
}

int32_t IAi3aMgr::Uninit(int32_t idx,
  const ai3a_uninit_info_t& ai3a_uninit_info) {
  Ai3aMgr::getInstance(idx)->Uninit(ai3a_uninit_info);
  return 0;
}

int32_t IAi3aMgr::Start(int32_t idx,
  const ai3a_start_info_t& ai3a_start_info) {
  Ai3aMgr::getInstance(idx)->Start(ai3a_start_info);
  return 0;
}

int32_t IAi3aMgr::Stop(int32_t idx, const ai3a_stop_info_t& ai3a_stop_info) {
  Ai3aMgr::getInstance(idx)->Stop(ai3a_stop_info);
  return 0;
}

int32_t IAi3aMgr::Config(int32_t idx,
  const ai3a_config_info_t& ai3a_config_info) {
  Ai3aMgr::getInstance(idx)->Config(ai3a_config_info);
  return 0;
}

int32_t IAi3aMgr::LightWeightReConfig(int32_t idx,
  const ai3a_config_info_t& ai3a_config_info) {
  Ai3aMgr::getInstance(idx)->LightWeightReConfig(ai3a_config_info);
  return 0;
}

int32_t IAi3aMgr::SetParam(int32_t idx,
  const ai3a_input_info_t& ai3a_input_info) {
  Ai3aMgr::getInstance(idx)->SetParam(ai3a_input_info);
  return 0;
}

int32_t IAi3aMgr::DoCalculation(int32_t idx,
  const ai3a_calc_info_t& ai3a_calc_info) {
  Ai3aMgr::getInstance(idx)->DoCalculation(ai3a_calc_info);
  return 0;
}

int32_t IAi3aMgr::GetResult(int32_t idx, std::vector<uint8_t>* const output) {
  Ai3aMgr::getInstance(idx)->GetResult(output);
  return 0;
}

int32_t IAi3aMgr::AI3ACtrl(int32_t idx,
  EAI3Actrl_enum cmd, void* p_in, void* p_out) {
  Ai3aMgr::getInstance(idx)->AI3ACtrl(cmd, p_in, p_out);
  return 0;
}

int32_t IAi3aMgr::GetStaticInfo(int32_t idx, ai3a_static_info* static_info) {
  Ai3aMgr::getInstance(idx)->GetStaticInfo(static_info);
  return 0;
}

int32_t IAi3aMgr::ManualSetOrientation(int32_t idx, const int32_t enable,
    const int32_t orientation) {
  Ai3aMgr::getInstance(idx)->ManualSetOrientation(enable,
                                        orientation);
  return 0;
}

int32_t ManualSetAIAWB(int32_t idx, const int32_t manual,
  const int32_t enable) {
  Ai3aMgr::getInstance(idx)->ManualSetAIAWB(manual, enable);
  return 0;
}

int32_t IAi3aMgr::getAi3aIspInfo(int32_t idx,
  ai3a_isp_info_t& ai3a_isp_info) {
  Ai3aMgr::getInstance(idx)->getAi3aIspInfo(ai3a_isp_info);
  return 0;
}

int32_t IAi3aMgr::MEdbInit(int32_t idx,
  const ai3a_init_info_t& ai3a_init_info) {
  Ai3aMgr::getInstance(idx)->MEdbInit(ai3a_init_info);
  return 0;
}

int32_t IAi3aMgr::MEStart(int32_t idx,
  const ai3a_start_info_t& ai3a_start_info) {
  Ai3aMgr::getInstance(idx)->MEStart(ai3a_start_info);
  return 0;
}

int32_t IAi3aMgr::MEInit(int32_t idx, const ai3a_calc_info_t& ai3a_calc_info) {
  Ai3aMgr::getInstance(idx)->MEInit(ai3a_calc_info);
  return 0;
}

int32_t IAi3aMgr::MEStop(int32_t idx,
  const ai3a_stop_info_t& ai3a_stop_info) {
  Ai3aMgr::getInstance(idx)->MEStop(ai3a_stop_info);
  return 0;
}

int32_t IAi3aMgr::MERun(int32_t idx,
  const ai3a_calc_info_t& ai3a_calc_info) {
  Ai3aMgr::getInstance(idx)->MERun(ai3a_calc_info);
  return 0;
}
