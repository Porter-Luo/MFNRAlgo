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
#ifndef AAA_AAAHAL_SOURCE_HAL3A_UTILS_ISP3ADATAPOOL_H_
#define AAA_AAAHAL_SOURCE_HAL3A_UTILS_ISP3ADATAPOOL_H_

#include <deque>
#include <shared_mutex>

#include "mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h"

using std::deque;

namespace mtk {
namespace hal3a {

class ISP3ADataPool : public IISP3ADataPool {
 public:
  ISP3ADataPool() {}
  virtual ~ISP3ADataPool() {}

  virtual int32_t clearData(Isp3ADataType type);
  // 2A
  virtual int32_t setData(const uint64_t request_id,
                          const data_2a& data);
  virtual int32_t getData(const uint64_t request_id, data_2a* const data);
  virtual int32_t setLastData(const data_2a& data);
  virtual int32_t getLastData(data_2a* const data);
  // ISP
  virtual int32_t setData(const uint64_t request_id, const data_isp& data);
  virtual int32_t getData(const uint64_t request_id, data_isp* const data);
  virtual int32_t setLastData(const data_isp& data);
  virtual int32_t getLastData(data_isp* const data);
  // AF
  virtual int32_t setData(const uint64_t request_id, const data_af& data);
  virtual int32_t getData(const uint64_t request_id, data_af* const data);
  virtual int32_t setLastData(const data_af& data);
  virtual int32_t getLastData(data_af* const data);
  // AISeg
  virtual int32_t setData(const uint64_t request_id, const data_aiseg& data);
  virtual int32_t getData(const uint64_t request_id, data_aiseg* const data);
  virtual int32_t setLastData(const data_aiseg& data);
  virtual int32_t getLastData(data_aiseg* const data);

 protected:
  const uint32_t kPoolMaxSize = 16;
  struct data_2a_node {
    uint64_t id;
    data_2a data;
  };
  struct data_isp_node {
    uint64_t id;
    data_isp data;
  };
  struct data_af_node {
    uint64_t id;
    data_af data;
  };
  struct data_aiseg_node {
    uint64_t id;
    data_aiseg data;
  };
  struct pool_2a {
    std::shared_mutex lock;
    deque<data_2a_node> pool;
  };
  struct pool_isp {
    std::shared_mutex lock;
    deque<data_isp_node> pool;
  };
  struct pool_af {
    std::shared_mutex lock;
    deque<data_af_node> pool;
  };
  struct pool_aiseg {
    std::shared_mutex lock;
    deque<data_aiseg_node> pool;
  };
  template<class T>
  struct lock_free_data {
    std::shared_mutex lock;
    std::atomic<uint32_t> seq = 0;
    T data;
  };
  pool_2a pool_2a_;
  pool_isp pool_isp_;
  pool_af pool_af_;
  pool_aiseg pool_aiseg_;
  // The latest data;
  data_isp data_isp_latest_ = {};
  data_af data_af_latest_ = {};
  // Lock free data
  lock_free_data<data_2a> lk_free_data_2a_latest_ = {};
  lock_free_data<data_aiseg> lk_free_data_aiseg_latest_ = {};
};

}  // namespace hal3a
}  // namespace mtk

#endif  // AAA_AAAHAL_SOURCE_HAL3A_UTILS_ISP3ADATAPOOL_H_
