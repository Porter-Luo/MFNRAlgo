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
#define LOG_TAG "tone_mgr"

#include <tone_mgr_if.h>
#include <ltm_mgr.h>
#include <me_tcy_mgr.h>

#include <tone_log_util.h>

#include <memory>
#include <unordered_map>

template <typename T>
struct INST_T{
    std::once_flag onceFlag;
    std::unique_ptr<T> instance;
};

#define MY_INST INST_T<ToneMgr>
static std::unordered_map<uint32_t, MY_INST> gMultiton;
static std::mutex g_multiton_lock;

namespace NSIspTuning {
ToneMgr* ToneMgr::getInstance(const uint32_t sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  MY_INST& rSingleton = gMultiton[sensor_idx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<ToneMgr>(sensor_idx);
  });

  return rSingleton.instance.get();
}

ToneMgr::ToneMgr(const uint32_t sensor_idx)
  : m_eSensorIdx(sensor_idx) {
}

ToneMgr::~ToneMgr() {
}

void ToneMgr::DoHeavyLoadStuffs() {
  NSIspTuning::LtmMgr* ltm_mgr = NSIspTuning::LtmMgr::getInstance(m_eSensorIdx);
  if (ltm_mgr)
    ltm_mgr->DoHeavyLoadStuffs();
  NSIspTuning::MeTcyMgr* metcy_mgr =
    NSIspTuning::MeTcyMgr::getInstance(m_eSensorIdx);
  if (metcy_mgr)
    metcy_mgr->DoHeavyLoadStuffs();
}

void ToneMgr::Init(const tone_init_info& init_info) {
  NSIspTuning::LtmMgr* ltm_mgr = NSIspTuning::LtmMgr::getInstance(m_eSensorIdx);
  if (ltm_mgr)
    ltm_mgr->Init(init_info);
  NSIspTuning::MeTcyMgr* metcy_mgr =
    NSIspTuning::MeTcyMgr::getInstance(m_eSensorIdx);
  if (metcy_mgr)
    metcy_mgr->Init(init_info);
}

void ToneMgr::Config(const tone_config_info& config_info) {
  NSIspTuning::LtmMgr* ltm_mgr = NSIspTuning::LtmMgr::getInstance(m_eSensorIdx);
  if (ltm_mgr)
    ltm_mgr->Config(config_info);
  NSIspTuning::MeTcyMgr* metcy_mgr =
    NSIspTuning::MeTcyMgr::getInstance(m_eSensorIdx);
  if (metcy_mgr)
    metcy_mgr->Config(config_info);
}

void ToneMgr::Start(const tone_start_info& start_info) {
  NSIspTuning::LtmMgr* ltm_mgr = NSIspTuning::LtmMgr::getInstance(m_eSensorIdx);
  if (ltm_mgr)
    ltm_mgr->Start(start_info);
  NSIspTuning::MeTcyMgr* metcy_mgr =
    NSIspTuning::MeTcyMgr::getInstance(m_eSensorIdx);
  if (metcy_mgr)
    metcy_mgr->Start(start_info);
}

void ToneMgr::SetParams(const tone_input_info& input_info) {
  NSIspTuning::LtmMgr* ltm_mgr = NSIspTuning::LtmMgr::getInstance(m_eSensorIdx);
  if (ltm_mgr)
    ltm_mgr->SetParams(input_info);
  NSIspTuning::MeTcyMgr* metcy_mgr =
    NSIspTuning::MeTcyMgr::getInstance(m_eSensorIdx);
  if (metcy_mgr)
    metcy_mgr->SetParams(input_info);
}

void ToneMgr::Calculate(const tone_calc_info& calc_info) {
  NSIspTuning::LtmMgr* ltm_mgr = NSIspTuning::LtmMgr::getInstance(m_eSensorIdx);
  if (ltm_mgr)
    ltm_mgr->Calculate(calc_info);
  NSIspTuning::MeTcyMgr* metcy_mgr =
    NSIspTuning::MeTcyMgr::getInstance(m_eSensorIdx);
  if (metcy_mgr)
    metcy_mgr->Calculate(calc_info);
}

void ToneMgr::GetInfo(std::vector<uint8_t>* const output_info,
        const tone_camsys_info& camsys_info) {
  NSIspTuning::LtmMgr* ltm_mgr = NSIspTuning::LtmMgr::getInstance(m_eSensorIdx);
  if (ltm_mgr)
    ltm_mgr->GetInfo(output_info, camsys_info);
  NSIspTuning::MeTcyMgr* metcy_mgr =
    NSIspTuning::MeTcyMgr::getInstance(m_eSensorIdx);
  if (metcy_mgr)
    metcy_mgr->GetInfo(output_info);
}

void ToneMgr::Stop(const tone_stop_info& stop_info) {
  NSIspTuning::LtmMgr* ltm_mgr = NSIspTuning::LtmMgr::getInstance(m_eSensorIdx);
  if (ltm_mgr)
    ltm_mgr->Stop(stop_info);
  NSIspTuning::MeTcyMgr* metcy_mgr =
    NSIspTuning::MeTcyMgr::getInstance(m_eSensorIdx);
  if (metcy_mgr)
    metcy_mgr->Stop(stop_info);
}

void ToneMgr::Uninit(const tone_uninit_info& uninit_info) {
  NSIspTuning::LtmMgr* ltm_mgr = NSIspTuning::LtmMgr::getInstance(m_eSensorIdx);
  if (ltm_mgr)
    ltm_mgr->Uninit(uninit_info);
  NSIspTuning::MeTcyMgr* metcy_mgr =
    NSIspTuning::MeTcyMgr::getInstance(m_eSensorIdx);
  if (metcy_mgr)
    metcy_mgr->Uninit(uninit_info);
}

void ToneMgr::NotifyEventDue(const uint64_t& request_id) {
  NSIspTuning::LtmMgr* ltm_mgr = NSIspTuning::LtmMgr::getInstance(m_eSensorIdx);
  if (ltm_mgr)
    ltm_mgr->NotifyEventDue(request_id);
  NSIspTuning::MeTcyMgr* metcy_mgr =
    NSIspTuning::MeTcyMgr::getInstance(m_eSensorIdx);
  if (metcy_mgr)
    metcy_mgr->NotifyEventDue(request_id);
}

}  // namespace NSIspTuning
