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
 * THAT THE SOFTWAREm_info_list_size/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 * SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 * RECEIVER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 * IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY
 * TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER
 * EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN
 * FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE.
 * MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES
 * MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR
 * OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "Hal3ADump"

// aaa folder
#include <aaa_hal_private.h>
#include <common/include/3a_hal_log.h>
#include <common/include/Property.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <mtkcam-android/utils/metastore/IMetadataProvider.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

// trace
#include <aaa_trace.h>

#include <IHal3AFlowCtrlImp.h>

// std lib
#include <semaphore.h>
#include <functional>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

/******************************************************************************
 *
 ******************************************************************************/
using mtk::hal3a::Hal3ANode;

using NSCam::IMetadata;
using NSCam::IMetadataProvider;

using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::eSensorId;
using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::NddData;

using std::make_shared;
using std::map;
using std::shared_ptr;
using std::string;

namespace mtk {
namespace hal3a {

void Hal3ANode::pushSttQueue(
    uint64_t stt_number,
    const mtk_cam_uapi_meta_raw_stats_0* p_stt_buffer,
    bool is_rgbw_dual) {
  if (p_stt_buffer == NULL)
    return;

  INdd* ndd = INdd::getInstance();

  if (ndd && ndd->is_enable_ndd()) {
    std::lock_guard<std::mutex> autoLock(m_queue_lock);
    char key_buffer[50];
    int ret = 0;
    ret = snprintf(key_buffer, sizeof(key_buffer), "#%#lx", stt_number);
    if (ret < 0)
      HAL_LLSW1("snprintf error(%s)", strerror(errno));

    string key = std::string(key_buffer);
    string key_aao = key + "_aao";
    string key_aao_w = key + "_aao_w";
    string key_aaho = key + "_aaho";
    string key_tsfo_r1 = key + "_tsfo_r1";
    string key_tsfo_r2 = key + "_tsfo_r2";
    string key_ltmso = key + "_ltmso";
    string key_ltmso_w = key + "_ltmso_w";
    string key_ltmsho = key + "_ltmsho";
    string key_ltmsho_w = key + "_ltmsho_w";
    string key_tcyso_r1 = key + "_tcyso_r1";
    string key_tcyso_r1_w = key + "_tcyso_r1_w";

    if (m_stt_queue.size() > MTK_STT_QUEUE_COUNT) {
      int remove_count = m_stt_queue.size() - MTK_STT_QUEUE_COUNT;
      for (int i = 0; i < remove_count; i++) {
        // HAL_LLSD1("remove : %s", m_stt_queue.begin()->first.c_str());
        m_stt_queue.begin()->second.clear();
        m_stt_queue.erase(m_stt_queue.begin());
      }
    }

    uint8_t* buffer = 0;
    int size = 0;
    // address and size of aao
    buffer = reinterpret_cast<uint8_t*>(
                 const_cast<mtk_cam_uapi_meta_raw_stats_0*>(p_stt_buffer)) +
             p_stt_buffer->ae_awb_stats.aao_buf.offset;
    size = p_stt_buffer->ae_awb_stats.aao_buf.size;

    m_stt_queue.push_back({key_aao, vector<unsigned char>()});
    auto it_aao = m_stt_queue.rbegin();
    it_aao->second.resize(size);

    if (!memcpy(it_aao->second.data(), buffer, size))
      HAL_LLSE1("memcpy error");
    // HAL_LLSD1("write queue : %s", it_aao->first.c_str());

    // address and size of aao_w
    uint8_t* buffer_aao_w = 0;
    int size_aao_w = 0;
    buffer_aao_w = reinterpret_cast<uint8_t*>(
                 const_cast<mtk_cam_uapi_meta_raw_stats_0*>(p_stt_buffer)) +
             p_stt_buffer->ae_awb_stats_w.aao_buf.offset;
    size_aao_w = p_stt_buffer->ae_awb_stats_w.aao_buf.size;

    m_stt_queue.push_back({key_aao_w, vector<unsigned char>()});
    auto it_aao_w = m_stt_queue.rbegin();
    it_aao_w->second.resize(size_aao_w);

    if (!memcpy(it_aao_w->second.data(), buffer_aao_w, size_aao_w))
      HAL_LLSE1("memcpy error");
    // HAL_LLSD1("write queue : %s", it_aao_w->first.c_str());

    // address and size of aaho
    MUINT32 temp1 = 0;
    MUINT32 temp2 = 0;
    MUINT32 temp3 = 0;
    m_stt_queue.push_back({key_aaho, vector<unsigned char>()});
    auto it_aaho = m_stt_queue.rbegin();
    it_aaho->second.resize(MTK_CAM_UAPI_AAHO_HIST_SIZE);
    unsigned char* merge_aaho = it_aaho->second.data();
    for (MUINT32 j = 0; j < MTK_CAM_UAPI_AAHO_HIST_SIZE / 3; j++) {
      temp1 = 0;
      temp2 = 0;
      temp3 = 0;
      if (p_stt_buffer->pipeline_config.num_of_core > 0) {
        if (!::memcpy(&temp1,
                      reinterpret_cast<void*>(
                          reinterpret_cast<intptr_t>(p_stt_buffer) +
                          p_stt_buffer->ae_awb_stats.aaho_buf.offset + 3 * j),
                      3))
          HAL_LLSE1("memcpy error");
      }
      if (p_stt_buffer->pipeline_config.num_of_core > 1) {
        ::memcpy(
            &temp2,
            reinterpret_cast<void*>(reinterpret_cast<intptr_t>(p_stt_buffer) +
                                    p_stt_buffer->ae_awb_stats.aaho_buf.offset +
                                    MTK_CAM_UAPI_AAHO_HIST_SIZE + 3 * j),
            3);
      }
      if (p_stt_buffer->pipeline_config.num_of_core > 2) {
        ::memcpy(
            &temp3,
            reinterpret_cast<void*>(reinterpret_cast<intptr_t>(p_stt_buffer) +
                                    p_stt_buffer->ae_awb_stats.aaho_buf.offset +
                                    MTK_CAM_UAPI_AAHO_HIST_SIZE * 2 + 3 * j),
            3);
      }
      merge_aaho[3 * j] = (temp1 + temp2 + temp3) & 0xFF;
      merge_aaho[3 * j + 1] = ((temp1 + temp2 + temp3) >> 8) & 0xFF;
      merge_aaho[3 * j + 2] = ((temp1 + temp2 + temp3) >> 16) & 0xFF;
    }
    // HAL_LLSD1("write queue : %s", it_aaho->first.c_str());

    // address and size of tsfo_r1
    uint8_t* buffer_tsfs_r1 = 0;
    int size_tsfs_r1 = 0;
    buffer_tsfs_r1 =
        reinterpret_cast<uint8_t*>(
            const_cast<mtk_cam_uapi_meta_raw_stats_0*>(p_stt_buffer)) +
        p_stt_buffer->tsf_stats.tsfo_r1_buf.offset;
    size_tsfs_r1 = p_stt_buffer->tsf_stats.tsfo_r1_buf.size;

    m_stt_queue.push_back({key_tsfo_r1, vector<unsigned char>()});
    auto it_tsfo_r1 = m_stt_queue.rbegin();
    it_tsfo_r1->second.resize(size_tsfs_r1);
    if (!memcpy(it_tsfo_r1->second.data(), buffer_tsfs_r1, size_tsfs_r1))
      HAL_LLSE1("memcpy error");
    // MY_LOGD("write queue : %s", it_tsfo_r1->first.c_str());

    // address and size of tsfo_r2
    uint8_t* buffer_tsfs_r2 = 0;
    int size_tsfs_r2 = 0;
    buffer_tsfs_r2 =
        reinterpret_cast<uint8_t*>(
            const_cast<mtk_cam_uapi_meta_raw_stats_0*>(p_stt_buffer)) +
        p_stt_buffer->tsf_stats.tsfo_r1_buf.offset;
    size_tsfs_r2 = p_stt_buffer->tsf_stats.tsfo_r1_buf.size;
    m_stt_queue.push_back({key_tsfo_r2, vector<unsigned char>()});
    auto it_tsfo_r2 = m_stt_queue.rbegin();
    it_tsfo_r2->second.resize(size_tsfs_r2);
    if (!memcpy(it_tsfo_r2->second.data(), buffer_tsfs_r2, size_tsfs_r2))
      HAL_LLSE1("memcpy error");
    // MY_LOGD("write queue : %s", it_tsfo_r2->first.c_str());

    // address and size of ltmso
    uint8_t* buffer_ltms = 0;
    int size_ltms = 0;
    buffer_ltms =
        reinterpret_cast<uint8_t*>(
            const_cast<mtk_cam_uapi_meta_raw_stats_0*>(p_stt_buffer)) +
        p_stt_buffer->ltm_stats.ltmso_buf.offset;
    size_ltms = p_stt_buffer->ltm_stats.ltmso_buf.size;

    m_stt_queue.push_back({key_ltmso, vector<unsigned char>()});
    auto it_ltmso = m_stt_queue.rbegin();
    it_ltmso->second.resize(size_ltms);
    if (!memcpy(it_ltmso->second.data(), buffer_ltms, size_ltms))
      HAL_LLSE1("memcpy error");
    // MY_LOGD("write queue : %s", it_ltmso->first.c_str());

    if (is_rgbw_dual) {
      // address and size of ltmso_w
      uint8_t* buffer_ltms_w = 0;
      int size_ltms_w = 0;
      buffer_ltms_w =
          reinterpret_cast<uint8_t*>(
              const_cast<mtk_cam_uapi_meta_raw_stats_0*>(p_stt_buffer)) +
          p_stt_buffer->ltm_stats_w.ltmso_buf.offset;
      size_ltms_w = p_stt_buffer->ltm_stats_w.ltmso_buf.size;

      m_stt_queue.push_back({key_ltmso_w, vector<unsigned char>()});
      auto it_ltmso_w = m_stt_queue.rbegin();
      it_ltmso_w->second.resize(size_ltms_w);
      if (!memcpy(it_ltmso_w->second.data(), buffer_ltms_w, size_ltms_w))
        HAL_LLSE1("memcpy error");
      // MY_LOGD("write queue : %s", it_ltmso_w->first.c_str());
    }

    // address and size of ltmsho
    uint8_t* buffer_ltmsh = 0;
    int size_ltmsh = 0;
    buffer_ltmsh =
        reinterpret_cast<uint8_t*>(
            const_cast<mtk_cam_uapi_meta_raw_stats_0*>(p_stt_buffer)) +
        p_stt_buffer->ltm_stats.ltmsho_buf.offset;
    size_ltmsh = p_stt_buffer->ltm_stats.ltmsho_buf.size;

    m_stt_queue.push_back({key_ltmsho, vector<unsigned char>()});
    auto it_ltmsho = m_stt_queue.rbegin();
    it_ltmsho->second.resize(size_ltmsh);
    if (!memcpy(it_ltmsho->second.data(), buffer_ltmsh, size_ltmsh))
      HAL_LLSE1("memcpy error");
    // MY_LOGD("write queue : %s", it_ltmsho->first.c_str());

    if (is_rgbw_dual) {
      // address and size of ltmsho_w
      uint8_t* buffer_ltmsh_w = 0;
      int size_ltmsh_w = 0;
      buffer_ltmsh_w =
          reinterpret_cast<uint8_t*>(
              const_cast<mtk_cam_uapi_meta_raw_stats_0*>(p_stt_buffer)) +
          p_stt_buffer->ltm_stats_w.ltmsho_buf.offset;
      size_ltmsh_w = p_stt_buffer->ltm_stats_w.ltmsho_buf.size;

      m_stt_queue.push_back({key_ltmsho_w, vector<unsigned char>()});
      auto it_ltmsho_w = m_stt_queue.rbegin();
      it_ltmsho_w->second.resize(size_ltmsh_w);
      if (!memcpy(it_ltmsho_w->second.data(), buffer_ltmsh_w, size_ltmsh_w))
        HAL_LLSE1("memcpy error");
      // MY_LOGD("write queue : %s", it_ltmsho_w->first.c_str());
    }

    // address and size of tcyso
    uint8_t* buffer_tcys = 0;
    int size_tcys = 0;
    buffer_tcys =
        reinterpret_cast<uint8_t*>(
            const_cast<mtk_cam_uapi_meta_raw_stats_0*>(p_stt_buffer)) +
        p_stt_buffer->tcys_stats.tcyso_buf.offset;
    size_tcys = p_stt_buffer->tcys_stats.tcyso_buf.size;

    m_stt_queue.push_back({key_tcyso_r1, vector<unsigned char>()});
    auto it_tcyso_r1 = m_stt_queue.rbegin();
    it_tcyso_r1->second.resize(size_tcys);
    if (!memcpy(it_tcyso_r1->second.data(), buffer_tcys, size_tcys))
      HAL_LLSE1("memcpy error");
    // MY_LOGD("write queue : %s", it_tcyso_r1->first.c_str());

    if (is_rgbw_dual) {
      // address and size of tcyso_w
      uint8_t* buffer_tcys_w = 0;
      int size_tcys_w = 0;
      buffer_tcys_w =
          reinterpret_cast<uint8_t*>(
              const_cast<mtk_cam_uapi_meta_raw_stats_0*>(p_stt_buffer)) +
          p_stt_buffer->tcys_stats_w.tcyso_buf.offset;
      size_tcys_w = p_stt_buffer->tcys_stats_w.tcyso_buf.size;

      m_stt_queue.push_back({key_tcyso_r1_w, vector<unsigned char>()});
      auto it_tcyso_r1_w = m_stt_queue.rbegin();
      it_tcyso_r1_w->second.resize(size_tcys_w);
      if (!memcpy(it_tcyso_r1_w->second.data(), buffer_tcys_w, size_tcys_w))
        HAL_LLSE1("memcpy error");
      // MY_LOGD("write queue : %s", it_tcyso_r1_w->first.c_str());
    }
  }
}

void Hal3ANode::dumpSttQueue(uint64_t stt_number,
                                    uint64_t result_number,
                                    NSCam::IMetadata& hal_meta,
                                    bool is_rgbw_dual) {
  INdd* ndd = INdd::getInstance();

  if (ndd && ndd->is_enable_ndd()) {
    std::lock_guard<std::mutex> autoLock(m_queue_lock);

    char buffer[50];
    int ret = 0;
    ret = snprintf(buffer, sizeof(buffer), "#%#lx", stt_number);
    if (ret < 0) {
      HAL_LLSW1("snprintf error(%s)", strerror(errno));
    }
    string key = string(buffer);
    string key_aao = key + "_aao";
    string key_aao_w = key + "_aao_w";
    string key_aaho = key + "_aaho";
    string key_tsfo_r1 = key + "_tsfo_r1";
    string key_tsfo_r2 = key + "_tsfo_r2";
    string key_ltmso = key + "_ltmso";
    string key_ltmso_w = key + "_ltmso_w";
    string key_ltmsho = key + "_ltmsho";
    string key_ltmsho_w = key + "_ltmsho_w";
    string key_tcyso_r1 = key + "_tcyso_r1";
    string key_tcyso_r1_w = key + "_tcyso_r1_w";
    bool dump_aao = false;
    bool dump_aao_w = false;
    bool dump_aaho = false;
    bool dump_tsfo_r1 = false;
    bool dump_tsfo_r2 = false;
    bool dump_ltmso = false;
    bool dump_ltmso_w = false;
    bool dump_ltmsho = false;
    bool dump_ltmsho_w = false;
    bool dump_tcyso_r1 = false;
    bool dump_tcyso_r1_w = false;

    NddData ndd_data;
    eCategory category;
    ndd->query_ndd_info(hal_meta, category, ndd_data);
    ndd_data.stage = is_rgbw_dual ? NSIspTuning::EStage_P1_RGBWM :
                                    NSIspTuning::EStage_P1;
    ndd_data.sensorId = static_cast<eSensorId>(m_sensor_index);
    ndd_data.sttId = static_cast<int32_t>(stt_number);

    NddData ndd_data_w;
    eCategory category_w;
    ndd->query_ndd_info(hal_meta, category_w, ndd_data_w);
    ndd_data_w.stage = NSIspTuning::EStage_P1_W;
    ndd_data_w.sensorId = static_cast<eSensorId>(m_sensor_index);
    ndd_data_w.sttId = static_cast<int32_t>(stt_number);

    for (auto it = m_stt_queue.begin(); it != m_stt_queue.end(); it++) {
      if (it->first == key_aao) {
        // MY_LOGD("it_aao(%s) size(%d)", it->first.c_str(), it->second.size());
        // push aao buffer to hal metadata
        ndd->push_buffer(category, eModule::kAAO, ndd_data,
                         reinterpret_cast<void*>(it->second.data()),
                         it->second.size(), hal_meta);
        dump_aao = true;
      } else if (is_rgbw_dual && (it->first == key_aao_w)) {
        // MY_LOGD("it_aao_w(%s) size(%d)",
        // it->first.c_str(), it->second.size());
        // push aao buffer to hal metadata
        ndd->push_buffer(category_w, eModule::kAAO, ndd_data_w,
                         reinterpret_cast<void*>(it->second.data()),
                         it->second.size(), hal_meta);
        dump_aao_w = true;
      } else if (it->first == key_aaho) {
        // MY_LOGD("it_aaho(%s) size(%d)", it->first.c_str(),
        // it->second.size()); push aao buffer to hal metadata
        ndd->push_buffer(category, eModule::kAAHO, ndd_data,
                         reinterpret_cast<void*>(it->second.data()),
                         it->second.size(), hal_meta);
        dump_aaho = true;
      } else if (it->first == key_tsfo_r1) {
        // MY_LOGD("it_tsfo_r1(%s) size(%d)", it->first.c_str(),
        // it->second.size()); push aao buffer to hal metadata
        ndd->submit_request(category, eModule::kTSFSO_R1, ndd_data,
                            reinterpret_cast<void*>(it->second.data()),
                            it->second.size());
        dump_tsfo_r1 = true;
      } else if (it->first == key_tsfo_r2) {
        // MY_LOGD("it_tsfo_r2(%s) size(%d)", it->first.c_str(),
        // it->second.size()); push aao buffer to hal metadata
        ndd->submit_request(category, eModule::kTSFSO_R2, ndd_data,
                            reinterpret_cast<void*>(it->second.data()),
                            it->second.size());
        dump_tsfo_r2 = true;
      } else if (it->first == key_ltmso) {
        // MY_LOGD("it_ltmso(%s) size(%d)", it->first.c_str(),
        // it->second.size()); push aao buffer to hal metadata
        ndd->push_buffer(category, eModule::kLTMSO, ndd_data,
                         reinterpret_cast<void*>(it->second.data()),
                         it->second.size(), hal_meta);
        dump_ltmso = true;
      } else if (is_rgbw_dual && (it->first == key_ltmso_w)) {
        // MY_LOGD("it_ltmso_w(%s) size(%d)", it->first.c_str(),
        // it->second.size()); push aao buffer to hal metadata
        ndd->push_buffer(category_w, eModule::kLTMSO, ndd_data_w,
                         reinterpret_cast<void*>(it->second.data()),
                         it->second.size(), hal_meta);
        dump_ltmso_w = true;
      } else if (it->first == key_ltmsho) {
        // MY_LOGD("it_ltmsho(%s) size(%d)", it->first.c_str(),
        // it->second.size()); push aao buffer to hal metadata
        ndd->push_buffer(category, eModule::kLTMSHO, ndd_data,
                         reinterpret_cast<void*>(it->second.data()),
                         it->second.size(), hal_meta);
        dump_ltmsho = true;
      } else if (is_rgbw_dual && (it->first == key_ltmsho_w)) {
        // MY_LOGD("it_ltmsho_w(%s) size(%d)", it->first.c_str(),
        // it->second.size()); push aao buffer to hal metadata
        ndd->push_buffer(category_w, eModule::kLTMSHO, ndd_data_w,
                         reinterpret_cast<void*>(it->second.data()),
                         it->second.size(), hal_meta);
        dump_ltmsho_w = true;
      }  else if (it->first == key_tcyso_r1) {
        // MY_LOGD("it_tcyso_r1(%s) size(%d)", it->first.c_str(),
        // it->second.size()); set ndd size to gen file name
        ndd_data.width = it->second.size() / sizeof(int32_t);
        ndd_data.height = 1;
        // push aao buffer to hal metadata
        ndd->submit_request(category, eModule::kTCYSO_R1, ndd_data,
                            reinterpret_cast<void*>(it->second.data()),
                            it->second.size());
        dump_tcyso_r1 = true;
      } else if (is_rgbw_dual && (it->first == key_tcyso_r1_w)) {
        // MY_LOGD("it_tcyso_r1_w(%s) size(%d)", it->first.c_str(),
        // it->second.size()); set ndd size to gen file name
        ndd_data_w.width = it->second.size() / sizeof(int32_t);
        ndd_data_w.height = 1;
        // push aao buffer to hal metadata
        ndd->submit_request(category_w, eModule::kTCYSO_R1, ndd_data_w,
                            reinterpret_cast<void*>(it->second.data()),
                            it->second.size());
        dump_tcyso_r1_w = true;
      }
    }

    if (result_number != 0) {
      ret = snprintf(buffer, sizeof(buffer), "#%#lx", result_number);
      if (ret < 0) {
        HAL_LLSW1("snprintf error(%s)", strerror(errno));
      }
      string key2 = string(buffer);
      string key2_aao = key2 + "_aao";
      string key2_aao_w = key2 + "_aao_w";
      string key2_aaho = key2 + "_aaho";
      string key2_tsfo_r1 = key2 + "_tsfo_r1";
      string key2_tsfo_r2 = key2 + "_tsfo_r2";
      string key2_ltmso = key2 + "_ltmso";
      string key2_ltmso_w = key2 + "_ltmso_w";
      string key2_ltmsho = key2 + "_ltmsho";
      string key2_ltmsho_w = key2 + "_ltmsho_w";
      string key2_tcyso_r1 = key2 + "_tcyso_r1";
      string key2_tcyso_r1_w = key2 + "_tcyso_r1_w";
      HAL_LLSD1("key2_aao(%s)", key2_aao.c_str());
      for (auto it = m_stt_queue.begin(); it != m_stt_queue.end(); it++) {
        if (!dump_aao && it->first.find(key2_aao) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_aao.c_str(), it->first.c_str(), it->second.size());
          // push aao buffer to hal metadata
          ndd->push_buffer(category, eModule::kAAO, ndd_data,
                           reinterpret_cast<void*>(it->second.data()),
                           it->second.size(), hal_meta);
          dump_aao = true;
        } else if (is_rgbw_dual && !dump_aao_w &&
                   it->first.find(key2_aao_w) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_aao_w.c_str(), it->first.c_str(), it->second.size());
          // push aao buffer to hal metadata
          ndd->push_buffer(category_w, eModule::kAAO, ndd_data_w,
                           reinterpret_cast<void*>(it->second.data()),
                           it->second.size(), hal_meta);
          dump_aao_w = true;
        } else if (!dump_aaho &&
                   it->first.find(key2_aaho) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_aaho.c_str(), it->first.c_str(), it->second.size());
          // push aao buffer to hal metadata
          ndd->push_buffer(category, eModule::kAAHO, ndd_data,
                           reinterpret_cast<void*>(it->second.data()),
                           it->second.size(), hal_meta);
          dump_aaho = true;
        } else if (!dump_tsfo_r1 &&
                   it->first.find(key2_tsfo_r1) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_tsfo_r1.c_str(), it->first.c_str(), it->second.size());
          // push aao buffer to hal metadata
          ndd->submit_request(category, eModule::kTSFSO_R1, ndd_data,
                              reinterpret_cast<void*>(it->second.data()),
                              it->second.size());
          dump_tsfo_r1 = true;
        } else if (!dump_tsfo_r2 &&
                   it->first.find(key2_tsfo_r2) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_tsfo_r2.c_str(), it->first.c_str(), it->second.size());
          // push aao buffer to hal metadata
          ndd->submit_request(category, eModule::kTSFSO_R2, ndd_data,
                              reinterpret_cast<void*>(it->second.data()),
                              it->second.size());
          dump_tsfo_r2 = true;
        } else if (!dump_ltmso &&
                   it->first.find(key2_ltmso) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_ltmso.c_str(), it->first.c_str(), it->second.size());
          ndd->push_buffer(category, eModule::kLTMSO, ndd_data,
                           reinterpret_cast<void*>(it->second.data()),
                           it->second.size(), hal_meta);
          dump_ltmso = true;
        } else if (is_rgbw_dual && !dump_ltmso_w &&
                   it->first.find(key2_ltmso_w) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_ltmso_w.c_str(), it->first.c_str(), it->second.size());
          ndd->push_buffer(category_w, eModule::kLTMSO, ndd_data_w,
                           reinterpret_cast<void*>(it->second.data()),
                           it->second.size(), hal_meta);
          dump_ltmso_w = true;
        } else if (!dump_ltmsho &&
                   it->first.find(key2_ltmsho) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_ltmsho.c_str(), it->first.c_str(), it->second.size());
          ndd->push_buffer(category, eModule::kLTMSHO, ndd_data,
                           reinterpret_cast<void*>(it->second.data()),
                           it->second.size(), hal_meta);
          dump_ltmsho = true;
        } else if (is_rgbw_dual && !dump_ltmsho_w &&
                   it->first.find(key2_ltmsho_w) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_ltmsho_w.c_str(), it->first.c_str(), it->second.size());
          ndd->push_buffer(category_w, eModule::kLTMSHO, ndd_data_w,
                           reinterpret_cast<void*>(it->second.data()),
                           it->second.size(), hal_meta);
          dump_ltmsho_w = true;
        } else if (!dump_tcyso_r1 &&
                   it->first.find(key2_tcyso_r1) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_tcyso_r1.c_str(), it->first.c_str(),
                    it->second.size());
          // set ndd size to gen file name
          ndd_data.width = it->second.size() / sizeof(int32_t);
          ndd_data.height = 1;
          ndd->submit_request(category, eModule::kTCYSO_R1, ndd_data,
                              reinterpret_cast<void*>(it->second.data()),
                              it->second.size());
          dump_tcyso_r1 = true;
        } else if (is_rgbw_dual && !dump_tcyso_r1_w &&
                   it->first.find(key2_tcyso_r1_w) != std::string::npos) {
          HAL_LLSD1("Not find (%s), so use result (%s) size(%lu)",
                    key_tcyso_r1_w.c_str(), it->first.c_str(),
                    it->second.size());
          // set ndd size to gen file name
          ndd_data.width = it->second.size() / sizeof(int32_t);
          ndd_data.height = 1;
          ndd->submit_request(category_w, eModule::kTCYSO_R1, ndd_data_w,
                              reinterpret_cast<void*>(it->second.data()),
                              it->second.size());
          dump_tcyso_r1_w = true;
        }
      }
    }
  }
}

void Hal3ANode::dumpResult(uint64_t request_id,
                                  NSCam::IMetadata& hal_meta,
                                  const mtk_3a_result& result,
                                  bool is_rgbw_dual) {
  INdd* ndd = INdd::getInstance();

  if (ndd && ndd->is_enable_ndd()) {
    AAA_TRACE_D("dumpResult");

    char buffer[50];
    int ret = snprintf(buffer, sizeof(buffer), "#%#lx", request_id);
    string key = string(buffer);
    string key_aao = key + "_aao";
    string key_aao_w = key + "_aao_w";

    // update input
    NddData ndd_data;
    eCategory category;
    ndd->query_ndd_info(hal_meta, category, ndd_data);
    ndd_data.stage = is_rgbw_dual ? NSIspTuning::EStage_P1_RGBWM :
                                    NSIspTuning::EStage_P1;
    ndd_data.sensorId = static_cast<eSensorId>(m_sensor_index);

    NddData ndd_data_w;
    eCategory category_w;
    ndd->query_ndd_info(hal_meta, category_w, ndd_data_w);
    ndd_data_w.stage = NSIspTuning::EStage_P1_W;
    ndd_data_w.sensorId = static_cast<eSensorId>(m_sensor_index);

    // dump aao applied for capture
    for (auto it = m_stt_queue.begin(); it != m_stt_queue.end(); it++) {
      if (it->first == key_aao) {
        // push aao buffer to hal metadata
        ndd->submit_request(category, eModule::kAAO_APPLIED, ndd_data,
                            reinterpret_cast<void*>(it->second.data()),
                            it->second.size());
      }
    }
    for (auto it = m_stt_queue.begin(); it != m_stt_queue.end(); it++) {
      if (is_rgbw_dual && it->first == key_aao_w) {
        // push aao buffer to hal metadata
        ndd->submit_request(category_w, eModule::kAAO_APPLIED, ndd_data_w,
                            reinterpret_cast<void*>(it->second.data()),
                            it->second.size());
      }
    }

    // dump ltm data
    if (ndd->is_enable_dump(ndd_data, category, eModule::kLTM_OUT)) {
      if (result.tone_result.p_ltm_alg_data != NULL &&
          result.tone_result.ltm_alg_data_size != 0) {
        ndd_data.width = result.tone_result.ltm_alg_data_size;
        ndd_data.height = 1;
        ndd->push_buffer(category, eModule::kLTM_OUT, ndd_data,
                         result.tone_result.p_ltm_alg_data,
                         result.tone_result.ltm_alg_data_size, hal_meta);
      }
    }

    // dump ae data
    if (ndd->is_enable_dump(ndd_data, category, eModule::kAE_OUT)) {
      if (result.ae_result.p_ae_alg_data != NULL &&
          result.ae_result.ae_alg_data_size != 0) {
        ndd_data.width = result.ae_result.ae_alg_data_size;
        ndd_data.height = 1;
        ndd->push_buffer(category, eModule::kAE_OUT, ndd_data,
                         result.ae_result.p_ae_alg_data,
                         result.ae_result.ae_alg_data_size, hal_meta);
      }
    }

    // dump me tcy data
    if (ndd->is_enable_dump(ndd_data, category, eModule::kFW_ME_TCY_P)) {
      if (result.tone_result.p_me_tcy_in_workbuf_data != NULL &&
          result.tone_result.me_tcy_in_workbuf_data_size != 0) {
        ndd_data.width =
            result.tone_result.me_tcy_in_workbuf_data_size / sizeof(int32_t);
        ndd_data.height = 1;
        ndd->submit_request(category, eModule::kFW_ME_TCY_P, ndd_data,
                            result.tone_result.p_me_tcy_in_workbuf_data,
                            result.tone_result.me_tcy_in_workbuf_data_size);
      }
    }
    if (ndd->is_enable_dump(ndd_data, category, eModule::kFW_ME_TCY_O)) {
      if (result.tone_result.p_me_tcy_fst_o_data != NULL &&
          result.tone_result.me_tcy_fst_o_data_size != 0) {
        ndd_data.width =
            result.tone_result.me_tcy_fst_o_data_size / sizeof(int32_t);
        ndd_data.height = 1;
        ndd->submit_request(category, eModule::kFW_ME_TCY_O, ndd_data,
                            result.tone_result.p_me_tcy_fst_o_data,
                            result.tone_result.me_tcy_fst_o_data_size);
      }
    }
    if (ndd->is_enable_dump(ndd_data, category, eModule::kFW_ME_TCY_TCYSO)) {
      if (result.tone_result.p_tcyso != NULL &&
          result.tone_result.tcyso_size != 0) {
        ndd_data.width =
            result.tone_result.tcyso_size / sizeof(int32_t);
        ndd_data.height = 1;
        ndd->submit_request(category, eModule::kFW_ME_TCY_TCYSO, ndd_data,
                            result.tone_result.p_tcyso,
                            result.tone_result.tcyso_size);
      }
    }

    // dump AISA data
    if (ndd->is_enable_dump(ndd_data, category, eModule::kAISA)) {
      if (result.ai3a_result.sa_buf != NULL) {
        ndd->push_buffer(category, eModule::kAISA, ndd_data,
                         result.ai3a_result.sa_buf,
                         result.ai3a_result.sa_dumpsize, hal_meta);
      } else {
        HAL_LLSD1("dump aisa is NULL - sa_buf(%p) sa_dumpsize(%d)",
                  result.ai3a_result.sa_buf, result.ai3a_result.sa_dumpsize);
      }
    }

    // dump AIMA data
    if (ndd->is_enable_dump(ndd_data, category, eModule::kAIMA)) {
      if (result.ai3a_result.ga_buf != NULL) {
        ndd->push_buffer(category, eModule::kAIMA, ndd_data,
                         result.ai3a_result.ga_buf,
                         result.ai3a_result.ga_bufsize, hal_meta);
      } else {
        HAL_LLSD1("dump aima is NULL - ga_buf(%p) bufsize(%d)",
                  result.ai3a_result.ga_buf, result.ai3a_result.ga_bufsize);
      }
    }

    // dump AIFA data
    if (ndd->is_enable_dump(ndd_data, category, eModule::kAIFA)) {
      if (result.ai3a_result.fa_buf != NULL) {
        ndd->push_buffer(category, eModule::kAIFA, ndd_data,
                         result.ai3a_result.fa_buf,
                         result.ai3a_result.fa_dumpsize, hal_meta);
      } else {
        HAL_LLSD1("dump aifa is NULL - fa_buf(%p) fa_dumpsize(%d)",
                  result.ai3a_result.fa_buf, result.ai3a_result.fa_dumpsize);
      }
    }
    AAA_TRACE_END_D;
  }
}

}  // namespace hal3a
}  // namespace mtk
