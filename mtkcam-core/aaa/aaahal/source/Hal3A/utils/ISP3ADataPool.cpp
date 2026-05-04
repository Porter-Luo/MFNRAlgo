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
#define LOG_TAG "ISP3ADataPool"

#include "mtkcam-core/aaa/aaahal/source/Hal3A/utils/ISP3ADataPool.h"

#include <common/include/3a_hal_log.h>
#include <optional>
#include <map>
#include <memory>
//
using mtk::hal3a::IISP3ADataPool;
using mtk::hal3a::ISP3ADataPool;
using std::lock_guard;
using std::mutex;
using std::optional;

#define MY_INST_T std::map<int32_t, std::unique_ptr<ISP3ADataPool>>
static MY_INST_T gMultiton;
static mutex g_multiton_lock = {};

mtk::hal3a::IISP3ADataPool* mtk::hal3a::IISP3ADataPool::GetInstance(
    const uint32_t idx) {
  lock_guard<mutex> lock(g_multiton_lock);
  auto iter = gMultiton.find(idx);
  if (iter != gMultiton.end()) {
    return iter->second.get();
  } else {
    gMultiton[idx] = std::make_unique<ISP3ADataPool>();
    return gMultiton[idx].get();
  }
}

int32_t ISP3ADataPool::clearData(Isp3ADataType type) {
  HAL_LLD1("+ type(%d)", type);
  if (type == kData2A) {
    {
      std::unique_lock<std::shared_mutex> w_lock(pool_2a_.lock);
      pool_2a_.pool.clear();
      pool_2a_.pool.shrink_to_fit();
    }
    {
      std::unique_lock<std::shared_mutex> w_lock(lk_free_data_2a_latest_.lock);
      lk_free_data_2a_latest_.seq = 0;
      lk_free_data_2a_latest_.data = {};
    }
  } else if (type == kDataISP) {
    std::unique_lock<std::shared_mutex> w_lock(pool_isp_.lock);
    pool_isp_.pool.clear();
    pool_isp_.pool.shrink_to_fit();
    data_isp_latest_ = {};
  } else if (type == kDataAF) {
    std::unique_lock<std::shared_mutex> w_lock(pool_af_.lock);
    pool_af_.pool.clear();
    pool_af_.pool.shrink_to_fit();
    data_af_latest_ = {};
  } else if (type == kDataAISEG) {
    {
      std::unique_lock<std::shared_mutex> w_lock(pool_aiseg_.lock);
      auto& pool = pool_aiseg_.pool;
      for (auto &it : pool) {
        it.data.aiseg_output.map_ptr = NULL;
      }
      pool_aiseg_.pool.clear();
      pool_aiseg_.pool.shrink_to_fit();
    }
    {
      std::unique_lock<std::shared_mutex> w_lock(
                                          lk_free_data_aiseg_latest_.lock);
      lk_free_data_aiseg_latest_.data.aiseg_output.map_ptr = NULL;
      lk_free_data_aiseg_latest_.seq = 0;
      lk_free_data_aiseg_latest_.data = {};
    }
  }

  HAL_LLD1("-");

  return 0;
}

int32_t ISP3ADataPool::setData(const uint64_t request_id,
                               const data_2a& data) {
  {
    std::unique_lock<std::shared_mutex> w_lock(pool_2a_.lock);
    auto& pool = pool_2a_.pool;

    for (auto &it : pool) {
      if (it.id == request_id) {
        it.data = data;
        return 0;
      }
    }

    pool.emplace_back(data_2a_node{request_id, data});

    if (pool.size() > kPoolMaxSize) {
      pool.pop_front();
    }
  }

  setLastData(data);

  return 0;
}

int32_t ISP3ADataPool::getData(const uint64_t request_id, data_2a* const data) {
  {
    std::shared_lock<std::shared_mutex> r_lock(pool_2a_.lock);
    auto& pool = pool_2a_.pool;

    for (auto &it : pool) {
      if (it.id == request_id) {
        *data = it.data;
        return 0;
      }
    }
  }

  HAL_LLW1("id(#%" PRIu64 ") not matched, get latest data_2a !", request_id);
  getLastData(data);

  return 1;
}

int32_t ISP3ADataPool::setLastData(const data_2a& data) {
  std::unique_lock<std::shared_mutex> w_lock(lk_free_data_2a_latest_.lock);
  lk_free_data_2a_latest_.seq++;
  lk_free_data_2a_latest_.data = data;
  lk_free_data_2a_latest_.seq++;

  return 0;
}

int32_t ISP3ADataPool::getLastData(data_2a* const data) {
  uint32_t seq = 0;
  do {
    // Wait write thread
    while ((lk_free_data_2a_latest_.seq & 1)) {}
    //
    seq = lk_free_data_2a_latest_.seq.load();
    *data = lk_free_data_2a_latest_.data;
  } while ((seq != lk_free_data_2a_latest_.seq) || (seq & 1));

  return 0;
}

int32_t ISP3ADataPool::setData(const uint64_t request_id,
                               const data_isp& data) {
  std::unique_lock<std::shared_mutex> w_lock(pool_isp_.lock);
  auto& pool = pool_isp_.pool;

  for (auto &it : pool) {
    if (it.id == request_id) {
      it.data = data;
      return 0;
    }
  }

  pool.emplace_back(data_isp_node{request_id, data});

  if (pool.size() > kPoolMaxSize) {
    pool.pop_front();
  }

  data_isp_latest_ = data;

  return 0;
}

int32_t ISP3ADataPool::getData(const uint64_t request_id,
                               data_isp* const data) {
  std::shared_lock<std::shared_mutex> r_lock(pool_isp_.lock);
  auto& pool = pool_isp_.pool;

  for (auto &it : pool) {
    if (it.id == request_id) {
      *data = it.data;
      return 0;
    }
  }

  HAL_LLW1("id(#%" PRIu64 ") not matched, get latest data_isp !", request_id);
  *data = data_isp_latest_;
  return 1;
}

int32_t ISP3ADataPool::setLastData(const data_isp& data) {
  HAL_LLD1("set latest data_isp");
  std::unique_lock<std::shared_mutex> w_lock(pool_isp_.lock);
  data_isp_latest_ = data;

  return 0;
}

int32_t ISP3ADataPool::getLastData(data_isp* const data) {
  std::shared_lock<std::shared_mutex> r_lock(pool_isp_.lock);
  auto& pool = pool_isp_.pool;

  *data = data_isp_latest_;

  return 0;
}

int32_t ISP3ADataPool::setData(const uint64_t request_id, const data_af& data) {
  std::unique_lock<std::shared_mutex> w_lock(pool_af_.lock);
  auto& pool = pool_af_.pool;

  for (auto &it : pool) {
    if (it.id == request_id) {
      it.data = data;
      return 0;
    }
  }

  pool.emplace_back(data_af_node{request_id, data});

  if (pool.size() > kPoolMaxSize) {
    pool.pop_front();
  }

  data_af_latest_ = data;

  return 0;
}

int32_t ISP3ADataPool::getData(const uint64_t request_id, data_af* const data) {
  std::shared_lock<std::shared_mutex> r_lock(pool_af_.lock);
  auto& pool = pool_af_.pool;

  for (auto &it : pool) {
    if (it.id == request_id) {
      *data = it.data;
      return 0;
    }
  }

  HAL_LLW1("id(#%" PRIu64 ") not matched, get latest data_af !", request_id);
  *data = data_af_latest_;
  return 1;
}

int32_t ISP3ADataPool::setLastData(const data_af& data) {
  HAL_LLD1("set latest data_af");
  std::unique_lock<std::shared_mutex> w_lock(pool_af_.lock);
  data_af_latest_ = data;

  return 0;
}

int32_t ISP3ADataPool::getLastData(data_af* const data) {
  std::shared_lock<std::shared_mutex> r_lock(pool_af_.lock);
  *data = data_af_latest_;

  return 0;
}

int32_t ISP3ADataPool::setData(const uint64_t request_id,
                               const data_aiseg& data) {
  {
    std::unique_lock<std::shared_mutex> w_lock(pool_aiseg_.lock);
    auto& pool = pool_aiseg_.pool;

    for (auto &it : pool) {
      if (it.id == request_id) {
        it.data = data;
        return 0;
      }
    }

    pool.emplace_back(data_aiseg_node{request_id, data});

    if (pool.size() > kPoolMaxSize) {
      pool.pop_front();
    }
  }

  setLastData(data);

  return 0;
}

int32_t ISP3ADataPool::getData(const uint64_t request_id,
                               data_aiseg* const data) {
  {
    std::shared_lock<std::shared_mutex> r_lock(pool_aiseg_.lock);
    auto& pool = pool_aiseg_.pool;

    for (auto &it : pool) {
      if (it.id == request_id) {
        *data = it.data;
        return 0;
      }
    }
  }

  HAL_LLW1("id(#%" PRIu64 ") not matched, get latest data_aiseg !", request_id);
  getLastData(data);

  return 1;
}

int32_t ISP3ADataPool::setLastData(const data_aiseg& data) {
  std::unique_lock<std::shared_mutex> w_lock(lk_free_data_aiseg_latest_.lock);
  lk_free_data_aiseg_latest_.seq++;
  lk_free_data_aiseg_latest_.data.aiseg_output.is_output_valid = 0;
  lk_free_data_aiseg_latest_.data.aiseg_output.map_ptr = NULL;
  lk_free_data_aiseg_latest_.data = data;
  lk_free_data_aiseg_latest_.seq++;

  return 0;
}

int32_t ISP3ADataPool::getLastData(data_aiseg* const data) {
  uint32_t seq = 0;
  do {
    // Wait write thread
    while ((lk_free_data_aiseg_latest_.seq & 1)) {}
    //
    seq = lk_free_data_aiseg_latest_.seq.load();
    *data = lk_free_data_aiseg_latest_.data;
  } while ((seq != lk_free_data_aiseg_latest_.seq) || (seq & 1));

  return 0;
}

