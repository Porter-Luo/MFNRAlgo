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
#define LOG_TAG "MgrOutputCtrl"

#include <mgr_3a_adapter/MgrOutputCtrl.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
// #include <common/include/3a_hal_log.h>
#include <mtkcam-core/aaa/aaahal/include/public/aaa_hal_common.h>

CAM_ULOG_DECLARE_MODULE_ID(MOD_HAL3A_RESULT);

template <class Cond, class Id>
int32_t MgrOutputCtrlBase::FindQ(const Id& id, Pair& pair) const {
  uint8_t try_cnt = 5;
  do {
    try_cnt--;
    auto iter = std::find_if(d_.rbegin(), d_.rend(), Cond(id));
    if (iter != d_.rend()) {
      pair = *iter;
      return 0;
    }
    auto iter_enq = std::find_if(d_enq.rbegin(), d_enq.rend(), Cond(id));
    if (iter_enq != d_enq.rend()) {
      pair = *iter_enq;
      return 0;
    }
    auto iter_due = std::find_if(d_due.rbegin(), d_due.rend(), Cond(id));
    if (iter_due != d_due.rend()) {
      pair = *iter_due;
      return 0;
    }
    _ReLoadInfo();
  } while (try_cnt != 0);

  return -1;
}

int32_t MgrOutputCtrlBase::Write(uint64_t uniq_id,
                                 std::unique_ptr<std::vector<uint8_t>> ptr) {
  Key key = { .uniq_id = uniq_id };
  int32_t ret = Write(key, std::move(ptr));

  return ret;
}

int32_t MgrOutputCtrlBase::Read(uint64_t uniq_id, Value& val_out) const {
  Key key = {};
  int32_t ret = ReadByEnQId(uniq_id, key, val_out);
  if (ret != 0) {
    ret = ReadByUniqId(uniq_id, key, val_out);
  }

  return ret;
}

int32_t MgrOutputCtrlBase::ReadByFrmId(uint32_t frm_id,
                                       Value& val_out) const {
  std::unique_lock<std::mutex> autoLock(m_lock);
  Pair pair = {};
  int32_t ret = FindQ<FindByFrmId, uint32_t>(frm_id, pair);
  if (ret == -1) {
    _PrintQ();
    CAM_ULOGMD("[%s][%s] Cannot find specified id(#%#x) !", __FUNCTION__,
          GetModuleName().c_str(), frm_id);
    return -1;
  }
  val_out = pair.second;

  return 0;
}

int32_t MgrOutputCtrlBase::ReadLast(uint64_t& uniq_id, Value& val_out) const {
  Key key = {};
  int32_t ret = ReadLast(key, val_out);
  uniq_id = key.uniq_id;

  return ret;
}

int32_t MgrOutputCtrlBase::ReadLastNoLock(Key& key,
                                          Value& val_out) const {
  bool is_empty = false;
  int8_t ret = lk_free_d_.TryRead([&](const std::deque<Pair>& src) {
    if (src.empty()) {
      is_empty = true;
    } else {
      const Pair& p = src.back();
      key = p.first;
      val_out = p.second;
    }
  });

  if (ret != 0) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] Fail to read lk_free_d_! ret(%d)",
        __FUNCTION__, GetModuleName().c_str(), ret);
  }

  if (is_empty) {
    CAM_ULOGME("[%s][%s] lk_free_d_ is empty !", __FUNCTION__,
          GetModuleName().c_str());
    return -1;
  }

  return 0;
}

int32_t MgrOutputCtrlBase::Write(Key key,
                            std::unique_ptr<std::vector<uint8_t>> ptr) {
  std::unique_lock<std::mutex> autoLock(m_lock);
  size_t vec_byte_size = sizeof((*ptr)[0]) * ptr->capacity();
  size_t target_szie = GetModuleSize();
  if (vec_byte_size < target_szie) {
    CAM_ULOGME("[%s][%s] Vector size(%zu byte) is less than info"
               " size(%zu byte) !", __FUNCTION__, GetModuleName().c_str(),
               vec_byte_size, target_szie);
    return -1;
  }
  { // If id exists then replace value
    auto iter = std::find_if(d_.begin(), d_.end(), Find(key));
    if (iter != d_.end()) {
      d_.erase(iter);
    }
  }

  if (d_.size() >= GetMaxQueueSize()) {
    d_.pop_front();
  }
  d_.emplace_back(std::make_pair(key, Value(ptr)));

  d_returned.clear();

  lk_free_d_.Write([&](std::deque<Pair>& dst) {
    dst = d_;
  });

  return 0;
}

int32_t MgrOutputCtrlBase::SetEnQIdToMatched(uint64_t enq_id, Key& key_out,
                                               Value& val_out) {
  bool is_not_found = false;
  int8_t ret = lk_free_d_.TryRead([&](const std::deque<Pair>& src) {
    Key key = { .enq_id = std::nullopt, .uniq_id = enq_id };
    auto iter = std::find_if(src.rbegin(), src.rend(), Find(key));
    if (iter == src.rend()) {
      is_not_found = true;
    } else {
      key_out = (*iter).first;
      val_out = (*iter).second;
      //
      key_out.enq_id = enq_id;
    }
  });

  if (ret != 0) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] Fail to read lk_free_d_! ret(%d)",
        __FUNCTION__, GetModuleName().c_str(), ret);
  }

  if (is_not_found) {
    return -1;
  }

  _WriteEnQ(key_out, val_out);

  return 0;
}

int32_t MgrOutputCtrlBase::_WriteEnQ(const Key& key, const Value& val) {
  size_t vec_byte_size = sizeof((*val.sp_vec)[0]) * val.sp_vec->capacity();
  size_t target_szie = GetModuleSize();
  if (vec_byte_size < target_szie) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] Vector size(%zu byte) is less than info"
               " size(%zu byte) !", __FUNCTION__, GetModuleName().c_str(),
               vec_byte_size, target_szie);
  }

  int8_t ret = lk_free_enq_info.TryWrite([&](std::deque<Pair>& dst) {
    dst.emplace_back(std::make_pair(key, val));
  });

  if (ret != 0) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] Fail to write lk_free_enq_info! "
        "ret(%d)", __FUNCTION__, GetModuleName().c_str(), ret);
  }

  return 0;
}

int32_t MgrOutputCtrlBase::SetFinalToLast() {
  std::unique_lock<std::mutex> autoLock(m_lock);
  auto iter = std::find_if(d_.rbegin(), d_.rend(), FindLastFinish());
  if (iter == d_.rend()) {
    return -1;
  }

  (*iter).first.is_final = true;

  lk_free_d_.Write([&](std::deque<Pair>& dst) {
    dst = d_;
  });

  return 0;
}

int32_t MgrOutputCtrlBase::WriteDue(const Key& key, const Value& val) {
  size_t vec_byte_size = sizeof((*val.sp_vec)[0]) * val.sp_vec->capacity();
  size_t target_szie = GetModuleSize();
  if (vec_byte_size < target_szie) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] Vector size(%zu byte) is less than info"
               " size(%zu byte) !", __FUNCTION__, GetModuleName().c_str(),
               vec_byte_size, target_szie);
  }

  int8_t ret = lk_free_due_info.TryWrite([&](std::deque<Pair>& dst) {
    dst.emplace_back(std::make_pair(key, val));
  });

  if (ret != 0) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] Fail to write lk_free_due_info! "
        "ret(%d)", __FUNCTION__, GetModuleName().c_str(), ret);
  }

  return 0;
}

int32_t MgrOutputCtrlBase::ReLoadInfo() const {
  std::unique_lock<std::mutex> autoLock(m_lock);
  return _ReLoadInfo();
}

int32_t MgrOutputCtrlBase::_ReLoadInfo() const {
  size_t max_size = GetMaxQueueSize();
  int8_t read_status = 0;

  read_status = lk_free_due_info.Read([&](std::deque<Pair>& src) {
    for (auto itr = src.begin(); itr != src.end(); itr++) {
      if (d_due.size() >= max_size) {
        d_returned.emplace_back(move(d_due.front()));
        d_due.pop_front();
      }
      d_due.emplace_back(move(*itr));
    }
  });

  // read_status = lk_free_pad_info.Read([&](std::deque<Pair>& src) {
  //   for (auto itr = src.begin(); itr != src.end(); itr++) {
  //     if (d_pad.size() >= max_size) {
  //       d_returned.emplace_back(move(d_pad.front()));
  //       d_pad.pop_front();
  //     }
  //     d_pad.emplace_back(move(*itr));
  //   }
  // });

  read_status = lk_free_enq_info.Read([&](std::deque<Pair>& src) {
    for (auto itr = src.begin(); itr != src.end(); itr++) {
      if (d_enq.size() >= max_size) {
        d_returned.emplace_back(move(d_enq.front()));
        d_enq.pop_front();
      }
      d_enq.emplace_back(move(*itr));
    }
  });

  return 0;
}

int32_t MgrOutputCtrlBase::Read(const Key& key, Value& val_out) const {
  std::unique_lock<std::mutex> autoLock(m_lock);
  Pair pair = {};
  int32_t ret = FindQ<Find, Key>(key, pair);
  if (ret == -1) {
    _PrintQ();
    if (key.enq_id.has_value()) {
      CAM_ULOGMD("[%s][%s] Cannot find specified key(enq_id:%#lx/uniq_id:%#lx)!"
      , __FUNCTION__, GetModuleName().c_str(), key.enq_id.value(), key.uniq_id);
    } else {
      CAM_ULOGMD("[%s][%s] Cannot find specified key(enq_id:null/uniq_id:%#lx)!"
      , __FUNCTION__, GetModuleName().c_str(), key.uniq_id);
    }
    return -1;
  }
  val_out = pair.second;

  return 0;
}

int32_t MgrOutputCtrlBase::ReadLast(Key& key, Value& val_out) const {
  std::unique_lock<std::mutex> autoLock(m_lock);
  if (d_.empty()) {
    CAM_ULOGME("[%s][%s] Data queue is empty !", __FUNCTION__,
          GetModuleName().c_str());
    return -1;
  }
  const Pair& p = d_.back();
  key = p.first;
  val_out = p.second;

  return 0;
}

int32_t MgrOutputCtrlBase::WriteLastEnQ(const Key& key, const Value& val) {
  if (last_enq_check != 0) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] atomic check fail ! must be 0!",
        __FUNCTION__, GetModuleName().c_str());
  }
  last_enq_check = 1;
  //
  size_t vec_byte_size = sizeof((*val.sp_vec)[0]) * val.sp_vec->capacity();
  size_t target_szie = GetModuleSize();
  if (vec_byte_size < target_szie) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] Vector size(%lu byte) is less than info"
               " size(%lu byte) !", __FUNCTION__, GetModuleName().c_str(),
               vec_byte_size, target_szie);
  }
  if (!m_last_enq.empty()) {
    // Check error
    if (m_last_enq.size() != 1) {
      std::string s = "";
      for (auto& p : m_last_enq) {
        char segment[60] = "";
        if (p.first.enq_id.has_value()) {
          int32_t ret = snprintf(segment, sizeof(segment), "(#%lx/#%lx/%d) ",
              p.first.enq_id.value(), p.first.uniq_id, p.first.is_final);
        } else {
          int32_t ret = snprintf(segment, sizeof(segment), "(#null/#%lx/%d) ",
              p.first.uniq_id, p.first.is_final);
        }
        s += std::string(segment);
      }
      CAM_ULOGMI("[%s][%s] %s", __FUNCTION__, GetModuleName().c_str(),
          s.c_str());
      CAM_ULOGM_ASSERT(false, "[%s][%s] size of m_last_enq must be one! "
           "real(%zu)", __FUNCTION__, GetModuleName().c_str(),
           m_last_enq.size());
    }
    //
    m_last_enq.clear();
  }
  m_last_enq.emplace_back(std::make_pair(key, val));

  last_enq_check = 0;

  return 0;
}

int32_t MgrOutputCtrlBase::ReadLastEnQ(Key& key, Value& val_out) const {
  if (last_enq_check != 0) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] atomic check fail ! must be 0!",
        __FUNCTION__, GetModuleName().c_str());
  }
  last_enq_check = 1;

  if (m_last_enq.empty()) {
    CAM_ULOGME("[%s][%s] Cannot find last enqueued buffer!", __FUNCTION__,
          GetModuleName().c_str());
    return -1;
  }
  const Pair& p = m_last_enq.back();
  key = p.first;
  val_out = p.second;

  last_enq_check = 0;

  return 0;
}

int32_t MgrOutputCtrlBase::ReadByUniqId(uint64_t uniq_id,
                                       Key& key, Value& val_out) const {
  std::unique_lock<std::mutex> autoLock(m_lock);
  Pair pair = {};
  int32_t ret = FindQ<FindByUniqId, uint64_t>(uniq_id, pair);
  if (ret == -1) {
    _PrintQ();
    CAM_ULOGMD("[%s][%s] Cannot find specified id(#%#llx) !", __FUNCTION__,
          GetModuleName().c_str(), uniq_id);
    return -1;
  }
  key = pair.first;
  val_out = pair.second;

  return 0;
}

int32_t MgrOutputCtrlBase::ReadByEnQId(uint64_t enq_id,
                                       Key& key, Value& val_out) const {
  std::unique_lock<std::mutex> autoLock(m_lock);
  Pair pair = {};
  int32_t ret = FindQ<FindByEnQId<uint64_t>, uint64_t>(enq_id, pair);
  if (ret == -1) {
    ret = FindQ<FindByEnQId<uint32_t>, uint32_t>(enq_id, pair);
    if (ret == -1) {
      _PrintQ();
      CAM_ULOGMD("[%s][%s] Cannot find enq_id(#%#llx) !", __FUNCTION__,
                 GetModuleName().c_str(), enq_id);
      return -1;
    }
  }
  key = pair.first;
  val_out = pair.second;

  return 0;
}

int32_t MgrOutputCtrlBase::ReadAndCheckFinal(const Key& key,
                                             Value& val_out) const {
  bool is_not_found = false;
  int8_t ret = lk_free_d_.TryRead([&](const std::deque<Pair>& src) {
    auto iter = std::find_if(src.rbegin(), src.rend(),
                             FindAndCheckFinal(key));
    if (iter == src.rend()) {
      is_not_found = true;
    } else {
      val_out = (*iter).second;
    }
  });

  if (ret != 0) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] Fail to read lk_free_d_! ret(%d)",
        __FUNCTION__, GetModuleName().c_str(), ret);
  }

  if (is_not_found) {
    return -1;
  }

  return 0;
}

#if 0
int32_t MgrOutputCtrlBase::ReadAndCheckFinal(uint64_t uniq_id, Key& key,
                                             Value& val_out) const {
  std::unique_lock<std::mutex> autoLock(m_lock);
  auto iter = std::find_if(d_.rbegin(), d_.rend(),
                           FindByUniqIdAndCheckFinal(uniq_id));
  if (iter == d_.rend()) {
    _PrintQ();
    CAM_ULOGME("[%s][%s] Cannot find uniq_id(#%#llx) !", __FUNCTION__,
          GetModuleName().c_str(), uniq_id);
    return -1;
  }
  key = (*iter).first;
  val_out = (*iter).second;

  return 0;
}
#endif

int32_t MgrOutputCtrlBase::ReadLastAndCheckFinal(
        std::optional<uint64_t> excl_uniq_id, Key& key, Value& val_out) const {
  bool is_not_found = false;
  int8_t ret = lk_free_d_.TryRead([&](const std::deque<Pair>& src) {
    auto iter_rbegin = src.rbegin();
      if (excl_uniq_id.has_value()) {
        for (auto i = src.rbegin();
            i != src.rend() &&
           (uint32_t)(i->first.uniq_id) < (uint32_t)(mtk::hal3a::kUseDefaultId);
            i++) {
          if ((uint32_t)(i->first.uniq_id) > (uint32_t)(excl_uniq_id.value())) {
            iter_rbegin = (i + 1 != src.rend()) ? (i + 1) : i;
          }
        }
        if (iter_rbegin + 1 != src.rend()) {
          while ((uint32_t)iter_rbegin->first.uniq_id <
                (uint32_t)(iter_rbegin + 1)->first.uniq_id) {
            CAM_ULOGMD("[%s][%s] excl_uniq_id(#%u), i->first.uniq_id(#%u), "\
                "(i+1)->first.uniq_id (#%u)", __FUNCTION__,
                GetModuleName().c_str(), (uint32_t)(iter_rbegin->first.uniq_id),
                (uint32_t)(excl_uniq_id.value()),
                (uint32_t)((iter_rbegin + 1)->first.uniq_id));
            iter_rbegin = iter_rbegin + 1;
          }
        }
        CAM_ULOGMD("[%s][%s] iter_rbegin->first.uniq_id (#%u)", __FUNCTION__,
              GetModuleName().c_str(), (uint32_t)(iter_rbegin->first.uniq_id));
      }

      auto iter = std::find_if(iter_rbegin, src.rend(),
                                FindLastAndCheckFinal(excl_uniq_id));
    if (iter == src.rend()) {
      is_not_found = true;
    } else {
      key = (*iter).first;
      val_out = (*iter).second;
    }
  });

  if (ret != 0) {
    CAM_ULOGM_ASSERT(false, "[%s][%s] Fail to read lk_free_d_! ret(%d)",
        __FUNCTION__, GetModuleName().c_str(), ret);
  }

  if (is_not_found) {
    if (excl_uniq_id.has_value()) {
      CAM_ULOGMW("[%s][%s] Cannot find last with is_final=true, "
      "excl_uniq_id(#%lx)!" , __FUNCTION__, GetModuleName().c_str(),
      excl_uniq_id.value());
    } else {
      CAM_ULOGMW("[%s][%s] Cannot find last with is_final=true, "
      "excl_uniq_id(#null)!" , __FUNCTION__, GetModuleName().c_str());
    }
    return -1;
  }

  return 0;
}

int32_t MgrOutputCtrlBase::ReadFromTemp(Key& key, Value& val_out) const {
  std::unique_lock<std::mutex> autoLock(m_lock);
  if (d_.empty()) {
    CAM_ULOGME("[%s][%s] Data queue is empty !", __FUNCTION__,
          GetModuleName().c_str());
    return -1;
  }
  const Pair& p = d_.back();
  key = p.first;
  val_out = p.second;

  return 0;
}

int32_t MgrOutputCtrlBase::clearQueue() {
  std::unique_lock<std::mutex> autoLock(m_lock);
  d_.clear();
  d_.shrink_to_fit();
  d_enq.clear();
  d_enq.shrink_to_fit();
  d_due.clear();
  d_due.shrink_to_fit();
  d_returned.clear();
  d_returned.shrink_to_fit();
  m_last_enq.clear();
  m_last_enq.shrink_to_fit();
  lk_free_d_.clear();
  lk_free_pad_info.clear();
  lk_free_due_info.clear();
  lk_free_enq_info.clear();

  return 0;
}

void MgrOutputCtrlBase::PrintQ() const {
  if (!NSCam::Utils::ULog::isULogDetailsEnabled(
    NSCam::Utils::ULog::MOD_HAL3A_RESULT, NSCam::Utils::ULog::DETAILS_DEBUG))
  return;

  std::unique_lock<std::mutex> autoLock(m_lock);
  _PrintQ();
}

void MgrOutputCtrlBase::_PrintQ() const {
  if (!NSCam::Utils::ULog::isULogDetailsEnabled(
    NSCam::Utils::ULog::MOD_HAL3A_RESULT, NSCam::Utils::ULog::DETAILS_DEBUG))
  return;

  std::string s = "";
  if (m_last_enq.empty()) {
    CAM_ULOGMD("[%s][%s] m_last_enq is empty", __FUNCTION__,
        GetModuleName().c_str());
  } else {
    char segment[60] = "";
    const Pair& p = m_last_enq.back();
    if (p.first.enq_id.has_value()) {
      int32_t ret = snprintf(segment, sizeof(segment), "LastEnQ(#%lx/#%lx) ",
          p.first.enq_id.value(), p.first.uniq_id);
    } else {
      CAM_ULOGM_ASSERT(false, "[%s][%s] m_last_enq id cannot be null!",
            __FUNCTION__, GetModuleName().c_str());
    }
    s += std::string(segment);
  }

  s += "(enq_id/uniq_id/final): ";
  for (auto itr = d_.begin(); itr != d_.end(); itr++) {
    char segment[60] = "";
    if (itr->first.enq_id.has_value()) {
      int32_t ret = snprintf(segment, sizeof(segment), "(#%lx/#%lx/%d) ",
          itr->first.enq_id.value(), itr->first.uniq_id, itr->first.is_final);
    } else {
      int32_t ret = snprintf(segment, sizeof(segment), "(#null/#%lx/%d) ",
          itr->first.uniq_id, itr->first.is_final);
    }
    s += std::string(segment);
  }
  s += "Due: ";
  for (auto itr = d_due.begin(); itr != d_due.end(); itr++) {
    char segment[60] = "";
    if (itr->first.enq_id.has_value()) {
      int32_t ret = snprintf(segment, sizeof(segment), "(#%lx/#%lx) ",
          itr->first.enq_id.value(), itr->first.uniq_id);
    } else {
      int32_t ret = snprintf(segment, sizeof(segment), "(#null/#%lx) ",
          itr->first.uniq_id);
    }
    s += std::string(segment);
  }
  s += "EnQ: ";
  for (auto itr = d_enq.begin(); itr != d_enq.end(); itr++) {
    char segment[60] = "";
    if (itr->first.enq_id.has_value()) {
      int32_t ret = snprintf(segment, sizeof(segment), "(#%lx/#%lx) ",
          itr->first.enq_id.value(), itr->first.uniq_id);
    } else {
      int32_t ret = snprintf(segment, sizeof(segment), "(#null/#%lx) ",
          itr->first.uniq_id);
    }
    s += std::string(segment);
  }

  CAM_ULOGMD("[%s][%s] %s", __FUNCTION__, GetModuleName().c_str(), s.c_str());
}
