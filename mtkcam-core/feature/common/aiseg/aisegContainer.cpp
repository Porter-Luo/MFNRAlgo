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
#define LOG_TAG "aiseg_container"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <feature/common/aiseg/aisegContainer.h>

// properties
#include <mtkcam-interfaces/utils/debug/Properties.h>

// ulog
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <memory>
#include <vector>
#include <string>
#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_AISEG_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)

#define AISEG_LOG(fmt, arg...)                                    \
  do {                                                            \
    MY_LOGD(fmt, ##arg);                                          \
  } while (0)

#define AISEG_LOG_IF(cond, ...)                                   \
  do {                                                            \
    if (cond) {                                                   \
      AISEG_LOG(__VA_ARGS__);                                     \
    }                                                             \
  } while (0)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define USAGE (mcam::eBUFFER_USAGE_SW_READ_OFTEN |              \
               mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |             \
               mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE)

#define DEFAULT_MAP_WIDTH 128
#define DEFAULT_MAP_HEIGHT 128

static std::vector<aiseg_container_output_t> output_queue;
static std::vector<aiseg_container_info_t> aiseg_container;
static int32_t queue_max_num = AISEG_MAP_INDEX_NUM * MAX_BUF_DEPTH;
static int32_t free_buf_num[AISEG_MAP_INDEX_NUM] = {0};
static std::vector<std::string> reg_user_list;
static std::mutex m_buffer_mtx;
static std::vector<int32_t> writing_list;

static std::shared_ptr<mcam::IImageBuffer> default_map;

AisegContainer::AisegContainer(char const* user_id)
  :m_sensor_idx(0),
   m_user_id(user_id),
   m_i4log(0),
   m_i4ptr_log(0),
   m_i4check_buf(0),
   m_i4dbg_cat(0),
   m_i4container_user(1),
   m_wlist_num(10) {
  m_i4log = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_log.enable", 0);

  m_i4ptr_log = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_ptr_log.enable", 0);

  m_i4check_buf = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_check_buf.enable", 0);

  m_i4container_log = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_container_log.enable", 0);

  m_i4dbg_cat = NSCam::Utils::Properties::property_get_int32(
    "vendor.autotesttool.enable", 0);

  m_i4container_user = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg.container_user", 1);

  int32_t test_mode = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.enable", 0);

  int32_t p2_r1_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.p2_r1_enable", 1);

  int32_t p2_r3_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.p2_r3_enable", 0);

  m_wlist_num = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.wlist_num", 10);

  m_test_p2_en = (test_mode && (p2_r1_enable || p2_r3_enable)) || (!test_mode);
  MY_LOGD("m_test_p2_en(%d)", m_test_p2_en);
}

std::shared_ptr<IAisegContainer> IAisegContainer::createInstance(
  char const* userId, eAISegContainer_Opt opt) {
  std::shared_ptr<AisegContainer> container_inst = NULL;
  container_inst = std::make_unique<AisegContainer>(userId);
  MY_LOGD("new instance %s (%p)", userId, container_inst.get());

  return container_inst;
}

int32_t  AisegContainer::register_user(char const* user_id) {
  int32_t size = 0;
  std::lock_guard<std::mutex> autoLock(m_buffer_mtx);
  std::vector<std::string>::iterator it_id = std::find(reg_user_list.begin(),
    reg_user_list.end(), user_id);

  if (it_id != reg_user_list.end()) {  // found user
    MY_LOGE("user_id (%s) already registerd", user_id);
  } else {
    reg_user_list.push_back(std::string(user_id));
    MY_LOGD("user_id (%s) (%s)", user_id, m_user_id);
  }

  //*** create default map buffer
  if (default_map == NULL) {
    // default buffer (dummy)
    auto heapParam = mcam::IImageBufferAllocator::ImgParam(
      NSCam::EImageFormat::eImgFmt_Y8_2PLANE,
      NSCam::MSize(DEFAULT_MAP_WIDTH, DEFAULT_MAP_HEIGHT),
      USAGE);

    // early map
    heapParam.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;

    std::shared_ptr<mcam::IImageBufferHeap> buffer_heap = NULL;
    buffer_heap = mcam::IImageBufferHeapFactory::create(
      "AISeg", "m_buffer_heap", heapParam);
    if (buffer_heap == NULL) {
      MY_LOGD("Fail to create ImageBufferHeap");
      return 0;
    }
    default_map = buffer_heap->createImageBuffer();
    if (default_map == nullptr ||
      default_map->lockBuf(LOG_TAG, USAGE) == false) {
      MY_LOGD("Fail to allocate map for AISeg");
      return 0;
    }
    size = default_map->getImgSize().h * default_map->getImgSize().w;

    MY_LOGD("Allocate map: [default_map] mem size(%d) "
      "buf VA(%#" PRIxPTR ") format(0x%x) fd(%d) ",
      size, default_map->getBufVA(0),
      default_map->getImgFormat(), default_map->getPlaneFD(0));
    buffer_heap = NULL;
  }

  return 0;
}

int32_t AisegContainer::unregister_user(char const* user_id) {
  std::lock_guard<std::mutex> autoLock(m_buffer_mtx);
  std::vector<std::string>::iterator it_id = std::find(reg_user_list.begin(),
    reg_user_list.end(), user_id);

  if (it_id != reg_user_list.end()) {  // found user
    MY_LOGD("user_id (%s)", user_id);
    reg_user_list.erase(it_id);
  } else {
    MY_LOGE("Not found! user_id (%s)", user_id);
  }
  if (reg_user_list.size() == 0) {
    // release buffer
    if (default_map != NULL) {
      AISEG_LOG("default_map: ptr_use_cnt(%ld) ",
        default_map.use_count());
      default_map->unlockBuf(LOG_TAG);
      default_map = NULL;
    }

    for (int32_t i = 0; i < output_queue.size(); i++) {
      for (int32_t j = 0; j < AISEG_MAP_INDEX_NUM; j++) {
        output_queue[i].aiseg_out.map_buf[j].semantic_buf = NULL;
      }
    }

    output_queue.erase(output_queue.begin(), output_queue.end());
    output_queue.shrink_to_fit();

    for (int32_t i = 0; i < aiseg_container.size(); i++) {
      if (aiseg_container[i].map_idx >= AISEG_MAP_IMAGEBUF) {
        AISEG_LOG("aiseg_container[%d] ptr_use_cnt(%ld) ",
          i, aiseg_container[i].map_P2.use_count());

        if (m_i4dbg_cat) {
          AISEG_LOG("[CAT][AWB] relese_container_ptr_use_cnt:%ld ",
            aiseg_container[i].map_P2.use_count());
        }

        if (m_i4ptr_log) {
          if (aiseg_container[i].map_P2.use_count() > 1) {
             CAM_ULOGM_ASSERT(false,
             "AISegContainer_unregister: aiseg_container[%d] ptr_use_cnt(%ld)",
             i, aiseg_container[i].map_P2.use_count());
          }
        }

        aiseg_container[i].map_P2->unlockBuf(LOG_TAG);
        aiseg_container[i].map_P2 = NULL;
      } else {
        AISEG_LOG("aiseg_container[%d] ptr_use_cnt(%ld) ",
            i, aiseg_container[i].map_P1.use_count());

        if (m_i4dbg_cat) {
          AISEG_LOG("[CAT][AWB] relese_container_ptr_use_cnt:%ld ",
            aiseg_container[i].map_P1.use_count());
        }

        if (m_i4ptr_log) {
          if (aiseg_container[i].map_P1.use_count() > 1) {
             CAM_ULOGM_ASSERT(false,
             "AISegContainer_unregister: aiseg_container[%d] ptr_use_cnt(%ld)",
             i, aiseg_container[i].map_P1.use_count());
          }
        }
        aiseg_container[i].map_P1 = NULL;
      }
    }
    aiseg_container.erase(aiseg_container.begin(), aiseg_container.end());
    aiseg_container.shrink_to_fit();
    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      free_buf_num[i] = 0;
    }

    // clear writing list
    writing_list.erase(writing_list.begin(), writing_list.end());
    writing_list.shrink_to_fit();

    MY_LOGD("release buffer : [aiseg_container]capacity(%ld) size(%ld)"
      "[output_queue]capacity(%ld) size(%ld)",
      aiseg_container.capacity(), aiseg_container.size(),
      output_queue.capacity(), output_queue.size());
  }

  return 0;
}

int32_t AisegContainer::query_output(
  aiseg_con_query_info_t& query_info, aiseg_con_query_out_t& query_out) {
  std::lock_guard<std::mutex> autoLock(m_buffer_mtx);

  int64_t query_req_id = -1;
  int32_t req_id_diff = 0;
  int32_t query_idx = -1;
  query_out = {0};

  AISEG_LOG_IF(m_i4log, "start_query: sensor_idx(%d) req_id(%" PRId64 ")",
    query_info.sensor_idx, query_info.request_id);

  if (m_i4container_user == 0) {
    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      query_out.aiseg_output.map_buf[i].semantic_buf = default_map;
    }
  } else {
    for (int32_t i = 0; i < output_queue.size(); i++) {
      AISEG_LOG_IF(m_i4log,
        "[%d] searching: sensor_idx(%d) req_id(%" PRId64 ") "
        "query_req_id(%" PRId64 ") req_id_diff(%d)",
        query_info.sensor_idx, output_queue[i].sensor_idx,
        output_queue[i].aiseg_out.request_id, query_req_id, req_id_diff);

      if (output_queue[i].sensor_idx != query_info.sensor_idx)
        continue;

      if (output_queue[i].aiseg_out.request_id == query_info.request_id) {
        query_req_id = query_info.request_id;
        query_idx = i;
        break;
      } else if (query_req_id == -1) {
        query_req_id = output_queue[i].aiseg_out.request_id;
        query_idx = i;
        req_id_diff = abs(output_queue[i].aiseg_out.request_id -
                       query_info.request_id);
      } else if (abs((output_queue[i].aiseg_out.request_id -
                  query_info.request_id)
                  < req_id_diff)) {
        query_req_id = output_queue[i].aiseg_out.request_id;
        req_id_diff = abs(output_queue[i].aiseg_out.request_id -
                      query_info.request_id);
        query_idx = i;
      }
    }

    if (query_req_id <= 0) {
      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        query_out.aiseg_output.map_buf[i].semantic_buf = default_map;
        if (default_map == NULL) {
          MY_LOGE("default map is NULL!");
          if (m_i4ptr_log && m_test_p2_en) {
            CAM_ULOGM_ASSERT(false, "default map is NULL!");
          }
        }
      }

      for (auto &v : output_queue) {
        AISEG_LOG(
          "[output_queue] Query and get default: "
          "sensor_idx(%d) req_id(%" PRId64 ") user_count(%d)",
          v.sensor_idx, v.aiseg_out.request_id, v.user_count);
      }

    } else {
      output_queue[query_idx].user_count++;
      query_out.aiseg_output = output_queue[query_idx].aiseg_out;

      AISEG_LOG_IF(m_i4log,
        "[%d] query_idx(%d) query_req_id(%" PRId64 ") user_count(%d)",
        query_info.sensor_idx, query_idx, query_req_id,
        output_queue[query_idx].user_count);

      for (int32_t i = 0; i < aiseg_container.size(); i++) {
        if ((aiseg_container[i].sensor_idx == query_info.sensor_idx) &&
            (aiseg_container[i].req_id == query_req_id)) {
          aiseg_container[i].state = eQuerying;
        }
      }
    }
  }

  query_out.aiseg_output.map_ptr = NULL;  // need to check
  query_out.default_map = default_map;

  // check query output buffer (buffer is null when aiseg is disabled)
  for (int32_t i = AISEG_MAP_IMAGEBUF; i < AISEG_MAP_INDEX_NUM; i++) {
    if (query_out.aiseg_output.map_buf[i].semantic_buf == NULL) {
      query_out.aiseg_output.map_buf[i].semantic_buf = default_map;
      if (default_map == NULL) {
        MY_LOGE("default map is NULL!");
        if (m_i4ptr_log && m_test_p2_en) {
          CAM_ULOGM_ASSERT(false, "default map is NULL!");
        }
      }
    }
  }

  if (m_i4dbg_cat) {
    for (int32_t i = AISEG_MAP_IMAGEBUF; i < AISEG_MAP_INDEX_NUM; i++) {
      AISEG_LOG("[CAT][AWB] query_out_map_buf:%d ",
        (query_out.aiseg_output.map_buf[i].semantic_buf == NULL) ? 0 : 1);
    }
  }


  MY_LOGD("[%d][query_info] req_id(%" PRId64 ") "
    "[aiseg_out] req_id(%" PRId64 ") en(%d) "
    "is_output_valid(%d) default_map(%#" PRIxPTR ")"
    "[p2_r1_map] map w/h(%d/%d) buf(%#" PRIxPTR ")"
    "[p2_r3_map] map w/h(%d/%d) buf(%#" PRIxPTR ")\n",
    query_info.sensor_idx, query_info.request_id,
    query_out.aiseg_output.request_id, query_out.aiseg_output.is_enabled,
    query_out.aiseg_output.is_output_valid,
    (query_out.default_map == NULL) ? (NULL) :
      query_out.default_map->getBufVA(0),
    query_out.aiseg_output.map_buf[AISEG_MAP_P2_R1].map_width,
    query_out.aiseg_output.map_buf[AISEG_MAP_P2_R1].map_height,
    (query_out.aiseg_output.map_buf[AISEG_MAP_P2_R1].semantic_buf == NULL) ?
    (NULL) :
    query_out.aiseg_output.map_buf[AISEG_MAP_P2_R1].semantic_buf->getBufVA(0),
    query_out.aiseg_output.map_buf[AISEG_MAP_P2_R3].map_width,
     query_out.aiseg_output.map_buf[AISEG_MAP_P2_R3].map_height,
    (query_out.aiseg_output.map_buf[AISEG_MAP_P2_R3].semantic_buf == NULL) ?
    (NULL) :
    query_out.aiseg_output.map_buf[AISEG_MAP_P2_R3].semantic_buf->getBufVA(0));

  for (auto &v : output_queue) {
    AISEG_LOG_IF(m_i4container_log,
    "[output_queue] after query: sensor_idx(%d) req_id(%" PRId64 ") "
    "user_count(%d)",
    v.sensor_idx, v.aiseg_out.request_id, v.user_count);
  }

  for (auto &v : aiseg_container) {
    if (v.map_idx >= AISEG_MAP_IMAGEBUF) {
      AISEG_LOG_IF(m_i4container_log, "[container][%d] state(%d) "
        "req_id(%" PRId64 ") fd(%d) VA(%#" PRIxPTR ")) ",
        v.sensor_idx, v.state,  v.req_id,
        v.map_P2->getPlaneFD(0), v.map_P2->getBufVA(0));
    }
  }

  return 0;
}

int32_t AisegContainer::query_unlock(aiseg_con_query_info_t& query_info) {
  std::lock_guard<std::mutex> autoLock(m_buffer_mtx);
  int32_t query_idx = -1;
  int32_t released = 0;

  AISEG_LOG("sensor_idx(%d) req_id(%" PRId64 ")",
    query_info.sensor_idx, query_info.request_id);

  if (m_i4container_user != 0) {
    for (int32_t i = 0; i< output_queue.size(); i++) {
      if ((output_queue[i].sensor_idx == query_info.sensor_idx) &&
          (output_queue[i].aiseg_out.request_id == query_info.request_id)) {
        query_idx = i;
        output_queue[i].user_count--;
        released = (output_queue[i].user_count == 0) ? (1) : (0);
        break;
      }
    }

    if (released) {
      for (int32_t i = 0; i < aiseg_container.size(); i++) {
        if (aiseg_container[i].state != eQuerying)
        continue;

        if ((aiseg_container[i].sensor_idx == query_info.sensor_idx) &&
            (aiseg_container[i].req_id == query_info.request_id)) {
            aiseg_container[i].state = eValid;
            AISEG_LOG_IF(m_i4log, "change to valid: req_id(%" PRId64 ")",
              aiseg_container[i].req_id);
        }
      }
    }
  }

  for (auto &v : output_queue) {
    AISEG_LOG_IF(m_i4container_log,
      "[output_queue][%d] req_id(%" PRId64 ") user_count(%d)",
      v.sensor_idx, v.aiseg_out.request_id, v.user_count);
  }

  for (auto &v : aiseg_container) {
    if (v.map_idx >= AISEG_MAP_IMAGEBUF) {
      AISEG_LOG_IF(m_i4container_log, "[container][%d] state(%d) "
        "req_id(%" PRId64 ") fd(%d) VA(%#" PRIxPTR ")) ",
        v.sensor_idx, v.state,  v.req_id,
        v.map_P2->getPlaneFD(0), v.map_P2->getBufVA(0));
    }
  }

  return 0;
}

int32_t AisegContainer::allocate_buffer(
  aiseg_buffer_setting_t& buffer_setting) {
  std::lock_guard<std::mutex> autoLock(m_buffer_mtx);
  int32_t size = 0;
  MY_LOGD("[buffer]map_index(%d) size(%d) depth (%d) queue_size(%lu)",
    buffer_setting.map_idx, buffer_setting.buf_size,
    buffer_setting.buf_depth, aiseg_container.size());

  if (m_i4dbg_cat) {
    AISEG_LOG("[CAT][AWB] allocate_size:%lu queue_max_num:%d",
      aiseg_container.size(), queue_max_num);
  }

  if (aiseg_container.size() >= queue_max_num) {
    MY_LOGE("Not allocate new buffer and return: size(%lu) >= max(%d)",
      aiseg_container.size(), queue_max_num);
    if (m_i4ptr_log) {
      CAM_ULOGM_ASSERT(false, "Can not allocate new buffer!");
    }
    return 0;
  }

  int32_t buffer_num = 0;
  for (auto &v : aiseg_container) {
    buffer_num = (v.map_idx == buffer_setting.map_idx) ?
     (buffer_num + 1) : (buffer_num);
  }

  if (buffer_num >= buffer_setting.buf_depth) {
    MY_LOGD("Not allocate new buffer and return: buffer_num(%d) >= "
            "buffer_depth(%d)",
      buffer_num, buffer_setting.buf_depth);
    return 0;
  }

  //*** create container buffer
  for (int32_t i = buffer_num; i < buffer_setting.buf_depth; i++) {
    aiseg_container_info_t container = {};
    switch (buffer_setting.map_idx) {
      case (AISEG_MAP_P1) :
        container.map_P1 = std::make_shared<aiseg_map_t>();
        container.state = eFree;
        container.map_idx = buffer_setting.map_idx;
        aiseg_container.push_back(container);
        free_buf_num[container.map_idx]++;

        MY_LOGD("Allocate map: map_idx[%d] mem size(%d) "
          "semantic_buf(%p) person_buf(%p)",
          container.map_idx, buffer_setting.buf_size,
          container.map_P1->semantic_map, container.map_P1->person_map);
        break;
      case (AISEG_MAP_P2_R1) :
      case (AISEG_MAP_P2_R3) :
        auto heapParam = mcam::IImageBufferAllocator::ImgParam(
        NSCam::EImageFormat::eImgFmt_Y8_2PLANE,
        NSCam::MSize(buffer_setting.buf_width, buffer_setting.buf_height),
        USAGE);

        std::shared_ptr<mcam::IImageBuffer> map = NULL;

        std::shared_ptr<mcam::IImageBufferHeap> buffer_heap = NULL;
        buffer_heap = mcam::IImageBufferHeapFactory::create(
          "AISeg", "m_buffer_heap", heapParam);
        if (buffer_heap == NULL) {
          MY_LOGD("Fail to create ImageBufferHeap");
          return 0;
        }

        map = buffer_heap->createImageBuffer();
        if (map == nullptr ||
          map->lockBuf(LOG_TAG, USAGE) == false) {
          MY_LOGD("Fail to allocate map for AISeg");
          return 0;
        }

        container.map_P2 = std::move(map);

        // container info
        container.state = eFree;
        container.map_idx = buffer_setting.map_idx;
        aiseg_container.push_back(container);
        free_buf_num[container.map_idx]++;
        buffer_heap = NULL;

        size = container.map_P2->getImgSize().h *
               container.map_P2->getImgSize().w;
        MY_LOGD("Allocate map: map_idx[%d] mem size(%d) "
        "buf VA(%#" PRIxPTR ") format(0x%x) fd(%d)",
         container.map_idx, size, container.map_P2->getBufVA(0),
        container.map_P2->getImgFormat(), container.map_P2->getPlaneFD(0));
        break;
    }
  }

  return 0;
}

int32_t AisegContainer::get_buffer(aiseg_buffer_info_t& buffer_info) {
  std::lock_guard<std::mutex> autoLock(m_buffer_mtx);

  int32_t get_free_buffer = 0;
  int32_t buffer_idx = 0;
  int32_t released_idx = -1;
  int64_t release_req_id = -1;

  if (buffer_info.map_idx < 0)
    return 0;

  if (m_i4ptr_log) {
    for (auto &v : output_queue) {
      AISEG_LOG("[output_queue][%d] req_id(%" PRId64 ") user_count(%d) ",
        v.sensor_idx, v.aiseg_out.request_id, v.user_count);
    }
  }

  AISEG_LOG_IF(m_i4log, "[%d] map_idx(%d) free_buf_num(%d)",
    buffer_info.sensor_idx, buffer_info.map_idx,
    free_buf_num[buffer_info.map_idx]);

  if (free_buf_num[buffer_info.map_idx] == 0) {
    for (int32_t i =0; i< output_queue.size(); i++) {
      AISEG_LOG_IF(m_i4container_log, "[%d] output_queue[%d]:user_count(%d) "
        "sensor_idx(%d)",
        buffer_info.sensor_idx, i, output_queue[i].user_count,
        output_queue[i].sensor_idx);

      if (output_queue[i].user_count == 0) {
#if 0
        if (output_queue[i].aiseg_out.map_ptr.use_count() > 4) {
          // check P1 user
          AISEG_LOG("output_queue[%d] cannot release: "
            "release_req_id(%" PRId64 ") map_ptr_use_count(%d)",
            i, release_req_id, output_queue[i].aiseg_out.map_ptr.use_count());
        } else {
          release_req_id = output_queue[i].aiseg_out.request_id;
          released_idx = i;
          break;
        }
#else
        release_req_id = output_queue[i].aiseg_out.request_id;
        released_idx = i;
        break;
#endif
      }
    }

    AISEG_LOG_IF(m_i4log, "release_req_id(%" PRId64 ") released_idx(%d) "
      "used_buf_num(%ld)",
      release_req_id, released_idx,
      (released_idx >= 0) ? output_queue[released_idx].used_buf_idx.size() :
      (-1));

    // release buffer in output_queue[released_idx]
    if ((released_idx >= 0) && (released_idx < output_queue.size())) {
      for (int32_t j = 0;
        j < output_queue[released_idx].used_buf_idx.size(); j++) {
        int32_t used_idx = output_queue[released_idx].used_buf_idx[j];
        aiseg_container[used_idx].sensor_idx = 0;
        aiseg_container[used_idx].req_id = 0;
        aiseg_container[used_idx].state = eFree;
        if (aiseg_container[used_idx].map_idx >= 0) {
          uint32_t idx = aiseg_container[used_idx].map_idx;
          free_buf_num[idx]++;
          AISEG_LOG_IF(m_i4log,
            "aiseg_container[%d] map_idx(%d) free_buf_num(%d)", used_idx,
            idx, free_buf_num[idx]);
        }
      }

      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        if (output_queue[released_idx].aiseg_out.map_buf[i].semantic_buf !=
            NULL) {
          AISEG_LOG_IF(m_i4container_log,
            "after release[%d]: ptr_use_cnt(%ld) ", released_idx,
     output_queue[released_idx].aiseg_out.map_buf[i].semantic_buf.use_count());
          output_queue[released_idx].aiseg_out.map_buf[i].semantic_buf = NULL;
        }
      }

      output_queue.erase(output_queue.begin() + released_idx);
    }
  }

  for (int32_t i = 0; i < aiseg_container.size(); i++) {
    if ((aiseg_container[i].map_idx == buffer_info.map_idx) &&
         (aiseg_container[i].state == eFree)) {
      get_free_buffer = 1;
      buffer_idx = i;
      writing_list.push_back(buffer_idx);
      AISEG_LOG_IF(m_i4log, "push idx(%d) to writing_list(size:%ld)",
        buffer_idx, writing_list.size());
      break;
    }
  }

  if (m_i4dbg_cat) {
    AISEG_LOG("[CAT][AWB] avaliable_buffer:%d", get_free_buffer);
  }

  if (get_free_buffer == 0) {
    buffer_info.buf_P2 = NULL;
    MY_LOGE("No available buffer - map_idx(%d) released_idx(%d) "
      "release_req_id(%" PRId64 ")", buffer_info.map_idx,
      released_idx, release_req_id);
    for (auto &v : output_queue) {
      AISEG_LOG("[output_queue][%d] req_id(%" PRId64 ") user_count(%d)",
        v.sensor_idx, v.aiseg_out.request_id, v.user_count);
    }
    for (auto &v : aiseg_container) {
      AISEG_LOG("[aiseg_container][%d] map_idx(%d) state(%d) "
        "req_id(%" PRId64 ")",
        v.sensor_idx, v.map_idx, v.state, v.req_id);
    }
    if (m_i4check_buf) {
      CAM_ULOGM_ASSERT(false, "No AISegcontainer available buffer");
    }

    return 0;
  }

  buffer_info.buf_idx = buffer_idx;
  if (buffer_info.map_idx < AISEG_MAP_IMAGEBUF) {
    buffer_info.buf_P1 = aiseg_container[buffer_idx].map_P1;
  } else {
    buffer_info.buf_fd =
      aiseg_container[buffer_idx].map_P2->getPlaneFD(0);
    buffer_info.buf_P2 = aiseg_container[buffer_idx].map_P2;
  }

  aiseg_container[buffer_idx].map_idx = buffer_info.map_idx;
  aiseg_container[buffer_idx].sensor_idx = buffer_info.sensor_idx;
  aiseg_container[buffer_idx].state = eWriting;
  free_buf_num[buffer_info.map_idx]--;

  if (buffer_info.map_idx < AISEG_MAP_IMAGEBUF) {
    MY_LOGD("[%d][buffer] map_idx(%d) buffer_idx(%d) "
      "buf_ptr(%p) free_buf_num(%d)"
      "[output_queue] capacity(%ld) size(%ld)",
      buffer_info.sensor_idx, buffer_info.map_idx, buffer_idx,
       buffer_info.buf_P1->semantic_map,
      free_buf_num[buffer_info.map_idx],
      output_queue.capacity(), output_queue.size());
  } else {
    MY_LOGD("[%d][buffer] map_idx(%d) buffer_idx(%d) fd(%d) "
      "buf_ptr(%#" PRIxPTR ") free_buf_num(%d)"
      "[output_queue] capacity(%ld) size(%ld)",
      buffer_info.sensor_idx, buffer_info.map_idx, buffer_idx,
      buffer_info.buf_fd, buffer_info.buf_P2->getBufVA(0),
      free_buf_num[buffer_info.map_idx],
      output_queue.capacity(), output_queue.size());
  }

  return 0;
}

int32_t AisegContainer::update_buffer(aiseg_buffer_info_t& buffer_info) {
  std::lock_guard<std::mutex> autoLock(m_buffer_mtx);
  if (buffer_info.map_idx < 0)
    return 0;

  int32_t previous_free_buf_num = free_buf_num[buffer_info.map_idx];
  int32_t map_idx = buffer_info.map_idx;

  MY_LOGD("[buffer_info] sensor_idx(%d) map_idx(%d)"
    "aiseg_container_size(%ld) free_buf_num(%d) ",
    buffer_info.sensor_idx,  buffer_info.map_idx,
    aiseg_container.size(), free_buf_num[buffer_info.map_idx]);

  int32_t idx = 0;
  for (int32_t i = 0; i < writing_list.size(); i++) {
    idx = writing_list[i];
    AISEG_LOG_IF(m_i4log, "writing_list[%d]: %d ", i, writing_list[i]);

    if (aiseg_container[idx].state != eWriting) {
      continue;
    }

    if ((aiseg_container[idx].map_P2 != NULL) &&
        (aiseg_container[idx].map_P2 == buffer_info.buf_P2)) {
      // free buffer
      aiseg_container[idx].req_id = 0;
      aiseg_container[idx].state = eFree;
      free_buf_num[buffer_info.map_idx]++;
      writing_list.erase(writing_list.begin() + i);
      i--;

      AISEG_LOG_IF(m_i4log,
        "[!!!update for P2 skip!!!][%d] map_idx(%d) idx(%d) state(%d) "
        "req_id(%" PRId64 ") P1_ptr(%p) P2_ptr(%#" PRIxPTR ") "
        "free_buf_num(%d)",
        aiseg_container[idx].sensor_idx, aiseg_container[idx].map_idx,
        idx, aiseg_container[idx].state, aiseg_container[idx].req_id,
        (aiseg_container[idx].map_P1 == NULL) ? (NULL) :
          (aiseg_container[idx].map_P1->semantic_map),
        (aiseg_container[idx].map_P2 == NULL) ? (NULL) :
          (aiseg_container[idx].map_P2->getBufVA(0)),
        free_buf_num[buffer_info.map_idx]);
    } else if ((aiseg_container[idx].map_P1 != NULL) &&
        (aiseg_container[idx].map_P1 == buffer_info.buf_P1)) {
      // free buffer
      aiseg_container[idx].req_id = 0;
      aiseg_container[idx].state = eFree;
      free_buf_num[buffer_info.map_idx]++;
      writing_list.erase(writing_list.begin() + i);
      i--;

      AISEG_LOG_IF(m_i4log,
        "[!!!update for P1 skip!!!][%d] map_idx(%d) idx(%d) state(%d) "
        "req_id(%" PRId64 ") P1_ptr(%p) P2_ptr(%#" PRIxPTR ") "
        "free_buf_num(%d)",
        aiseg_container[idx].sensor_idx, aiseg_container[idx].map_idx,
        idx, aiseg_container[idx].state, aiseg_container[idx].req_id,
        (aiseg_container[idx].map_P1 == NULL) ? (NULL) :
          (aiseg_container[idx].map_P1->semantic_map),
        (aiseg_container[idx].map_P2 == NULL) ? (NULL) :
          (aiseg_container[idx].map_P2->getBufVA(0)),
        free_buf_num[buffer_info.map_idx]);
    }
  }

/*
  if (previous_free_buf_num == free_buf_num[buffer_info.map_idx]) {
    for (auto &v : aiseg_container) {
      AISEG_LOG("[%d] not increase free num : map_idx(%d) state(%d)",
        v.sensor_idx, v.map_idx, v.state);
    }
  }
*/
  if (m_i4container_log) {
    for (int32_t i = 0; i < aiseg_container.size(); i++) {
      AISEG_LOG("aiseg_container[%d] map_idx(%d) ptr_use_cnt(%ld) ",
        i, aiseg_container[i].map_idx,
        (map_idx < AISEG_MAP_IMAGEBUF) ?
          (aiseg_container[i].map_P1.use_count()) :
          (aiseg_container[i].map_P2.use_count()));
    }
  }

  return 0;
}

int32_t AisegContainer::update_output(int32_t sensor_idx,
  aiseg_output_t& aiseg_out) {
  std::lock_guard<std::mutex> autoLock(m_buffer_mtx);

  MY_LOGD("[aiseg_out]req_id(%" PRId64 ") map_ptr(%p)"
    "[p2_r1_map] map w/h(%d/%d) buf(%#" PRIxPTR ")"
    "[p2_r3_map] map w/h(%d/%d) buf(%#" PRIxPTR ")"
    "[output_queue] capacity(%ld) size(%ld)\n",
  aiseg_out.request_id,
  (aiseg_out.map_ptr == NULL) ? (NULL) :
    aiseg_out.map_ptr->semantic_map,
  aiseg_out.map_buf[AISEG_MAP_P2_R1].map_width,
  aiseg_out.map_buf[AISEG_MAP_P2_R1].map_height,
  (aiseg_out.map_buf[AISEG_MAP_P2_R1].semantic_buf == NULL) ? (NULL) :
    aiseg_out.map_buf[AISEG_MAP_P2_R1].semantic_buf->getBufVA(0),
  aiseg_out.map_buf[AISEG_MAP_P2_R3].map_width,
  aiseg_out.map_buf[AISEG_MAP_P2_R3].map_height,
  (aiseg_out.map_buf[AISEG_MAP_P2_R3].semantic_buf == NULL) ? (NULL) :
    aiseg_out.map_buf[AISEG_MAP_P2_R3].semantic_buf->getBufVA(0),
  output_queue.capacity(), output_queue.size());

  aiseg_container_output_t output = {};
  output.sensor_idx = sensor_idx;
  output.aiseg_out = aiseg_out;

  int32_t idx = 0;
  for (int32_t i = 0; i < writing_list.size(); i++) {
    idx = writing_list[i];
    AISEG_LOG_IF(m_i4log, "writing_list[%d]: %d ", i, writing_list[i]);

    if (aiseg_container[idx].state != eWriting) {
      continue;
    }

    if ((aiseg_container[idx].map_P1 != NULL) &&
        (aiseg_container[idx].map_P1 == aiseg_out.map_ptr)) {
      // update output to container
      aiseg_container[idx].sensor_idx = sensor_idx;
      aiseg_container[idx].req_id = aiseg_out.request_id;
      aiseg_container[idx].state = eValid;
      output.used_buf_idx.push_back(idx);
      writing_list.erase(writing_list.begin() + i);
      i--;

      AISEG_LOG_IF(m_i4log,
          "[!!!update for P1 result!!!][%d] map_idx(%d) idx(%d) "
          "state(%d) req_id(%" PRId64 ") P1_ptr(%p)",
          aiseg_container[idx].map_idx,
          aiseg_container[idx].sensor_idx, idx, aiseg_container[idx].state,
          aiseg_container[idx].req_id,
          (aiseg_container[idx].map_P1 == NULL) ? (NULL) :
            (aiseg_container[idx].map_P1->semantic_map));
      continue;
    }

    for (int32_t j = AISEG_MAP_IMAGEBUF; j < AISEG_MAP_INDEX_NUM; j++) {
      if ((aiseg_container[idx].map_P2 != NULL) &&
          (aiseg_container[idx].map_P2 == aiseg_out.map_buf[j].semantic_buf)) {
        // update output to containe
        aiseg_container[idx].sensor_idx = sensor_idx;
        aiseg_container[idx].req_id = aiseg_out.request_id;
        aiseg_container[idx].state = eValid;
        output.used_buf_idx.push_back(idx);
        writing_list.erase(writing_list.begin() + i);
        i--;

        AISEG_LOG_IF(m_i4log,
          "[!!!update for P2 result!!!][%d] map_idx(%d) idx(%d) "
          "state(%d) req_id(%" PRId64 ") P1_ptr(%p) "
          "P2_ptr(%#" PRIxPTR ")",
          aiseg_container[idx].map_idx,
          aiseg_container[idx].sensor_idx, idx, aiseg_container[idx].state,
          aiseg_container[idx].req_id,
          (aiseg_container[idx].map_P1 == NULL) ? (NULL) :
            (aiseg_container[idx].map_P1->semantic_map),
          (aiseg_container[idx].map_P2 == NULL) ? (NULL) :
            (aiseg_container[idx].map_P2->getBufVA(0)));
      }
    }
  }

  output_queue.push_back(output);

  if (m_i4dbg_cat) {
    AISEG_LOG("[CAT][AWB] output_queue_size:%ld queue_max_num:%d",
      output_queue.size(), queue_max_num);
  }

  if (output_queue.size() > queue_max_num) {
    AISEG_LOG("output_queue size > %d: capacity(%ld) size(%ld) ",
    queue_max_num, output_queue.capacity(), output_queue.size());

    int32_t i = 0;
    do {
      if (output_queue[i].user_count == 0) {
        output_queue.erase(output_queue.begin() + i);
        i--;
      }
      i++;
    } while ((output_queue.size() > queue_max_num) &&
             (i < output_queue.size()));
    output_queue.shrink_to_fit();
  }

  for (auto &v : output_queue) {
    AISEG_LOG_IF(m_i4ptr_log,
      "[output_queue][%d] req_id(%" PRId64 ") user_count(%d)",
      v.sensor_idx, v.aiseg_out.request_id, v.user_count);
  }

  if (m_i4container_log) {
    for (int32_t i = 0; i < aiseg_container.size(); i++) {
    AISEG_LOG("aiseg_container[%d] map_idx[%d] state(%d)"
      "ptr_use_cnt(%ld) ",
      i, aiseg_container[i].map_idx, aiseg_container[i].state,
      (aiseg_container[i].map_idx < AISEG_MAP_IMAGEBUF) ?
        (aiseg_container[i].map_P1.use_count()) :
        (aiseg_container[i].map_P2.use_count()));
    }
  }

  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    if (output.aiseg_out.map_buf[i].semantic_buf != NULL) {
      AISEG_LOG_IF(m_i4ptr_log, "after push to output queue: ptr_use_cnt(%ld)",
      output.aiseg_out.map_buf[i].semantic_buf.use_count());
    }
    output.aiseg_out.map_buf[i].semantic_buf = NULL;
  }

  if (m_i4ptr_log) {
    if (writing_list.size() > m_wlist_num)
      CAM_ULOGM_ASSERT(false, "Need to check writing_list: list size > %d",
        m_wlist_num);
  }

  return 0;
}

int32_t AisegContainer::clear_buffer(aiseg_clear_t& info) {
  int64_t w_num = writing_list.size();
  int64_t output_queue_num = output_queue.size();

  if (aiseg_container.size() > 0) {
    for (int32_t i = 0; i < aiseg_container.size(); i++) {
      if ((aiseg_container[i].sensor_idx == info.sensor_idx) &&
          (aiseg_container[i].state == eWriting)) {
        aiseg_container[i].state = eFree;
        std::vector<int32_t>::iterator it = std::find(writing_list.begin(),
          writing_list.end(), i);

        if (it != writing_list.end()) {  // found
          AISEG_LOG_IF(m_i4log, "[%d] clear: %d in writing list",
            info.sensor_idx, i);
          writing_list.erase(it);
          int32_t map_idx = aiseg_container[i].map_idx;
          if (map_idx >= 0) {
            free_buf_num[map_idx]++;
          }
        }
      }
    }

    for (auto &v : aiseg_container) {
      if (v.map_idx >= AISEG_MAP_IMAGEBUF) {
        AISEG_LOG_IF(m_i4log, "[%d] state(%d) req_id(%" PRId64 ")"
          " fd(%d) VA(%#" PRIxPTR ") ",
          v.sensor_idx,
          v.state, v.req_id,
          v.map_P2->getPlaneFD(0), v.map_P2->getBufVA(0));
      }
    }
  }

  MY_LOGD("[%d] writing_list size(%ld)->(%ld) output_queue_size(%ld)->(%ld)",
    info.sensor_idx,
    w_num, writing_list.size(), output_queue_num, output_queue.size());

  return 0;
}


