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
#ifndef AAA_COMMON_MGR_3A_ADAPTER_STTMGROUTPUTCTRL_H_
#define AAA_COMMON_MGR_3A_ADAPTER_STTMGROUTPUTCTRL_H_

#include <algorithm>
#include <deque>
#include <memory>
#include <string>
#include <typeinfo>
#include <utility>
#include <vector>
#include <mutex>

struct SttMgrOutputCtrlBase {
 public:
  SttMgrOutputCtrlBase() {}
  virtual ~SttMgrOutputCtrlBase() {}

 protected:
  void PrintLogE(const char* str) const;
  void PrintLogD(const char* str) const;
  void PrintLogI(const char* str) const;
  virtual std::string GetModuleName() const = 0;
  mutable std::mutex m_lock = {};
  mutable std::mutex m_writerlock = {};
  mutable std::recursive_mutex m_sets_lock = {};
};

// Output Ring Ctrl
template <class T, size_t MaxQequeSize>
struct SttMgrOutputCtrl : public SttMgrOutputCtrlBase {
//--- Log define ----
#define LogE(fmt, arg...)                                    \
  {char str[200];                                            \
  int32_t str_size = snprintf(str, sizeof(str), fmt, ##arg); \
  PrintLogE(str);}
#define LogD(fmt, arg...)                                    \
  {char str[200];                                            \
  int32_t str_size = snprintf(str, sizeof(str), fmt, ##arg); \
  PrintLogD(str);}
#define LogI(fmt, arg...)                                    \
  {char str[200];                                            \
  int32_t str_size = snprintf(str, sizeof(str), fmt, ##arg); \
  PrintLogI(str);}
  //-------------------

 public:
  SttMgrOutputCtrl() {}
  virtual ~SttMgrOutputCtrl() {}

  typedef enum {
    BUF_Q_STATE_NULL = 0,
    BUF_Q_STATE_RELEASE,
    BUF_Q_STATE_IN_USE,
    BUF_Q_STATE_READY,
    BUF_Q_STATE_MAX,
  }BUF_Q_STATE;

  struct Key {
    uint32_t uniq_id_ = 0;
    BUF_Q_STATE stat_ = BUF_Q_STATE_NULL;
    explicit Key(uint32_t uniq_id) : uniq_id_(uniq_id) {}
    explicit Key(uint32_t uniq_id, BUF_Q_STATE stat) : uniq_id_(uniq_id),
                                                      stat_(stat) {}
  };
  struct Value {
    // Value() { buf = reinterpret_cast<void*>(malloc(sizeof(T)));
    //                 size = sizeof(T); wp.reset(); }
    Value(): buf(nullptr), size(0) { wp.reset(); }
    explicit Value(void* ptr, uint32_t buf_size) {buf = ptr; size = buf_size;
      wp.reset();}
    inline const T* info() {
      return reinterpret_cast<const T*>(buf);
    }
    static Value MakeDefault() {
      auto ptr = reinterpret_cast<void*>(malloc(sizeof(T)));
      if (nullptr == ptr) {
        return Value();
      }
      return Value(ptr, sizeof(T));
    }

    void* buf = nullptr;
    uint32_t size = 0;
    std::weak_ptr<const std::vector<uint8_t>> wp;
  };
  typedef std::pair<Key, Value> Pair;

  struct FindByBuf {
    explicit FindByBuf(Value val) : val_(val) {}
    bool operator()(const Pair& p) const {
      return (p.second.buf == val_.buf);
    }

   private:
    Value val_;
  };

  struct FindByUniqId {
    explicit FindByUniqId(uint32_t id) : id_(id) {}
    bool operator()(const Pair& p) const {
      return (p.first.uniq_id_ == id_);
    }

   private:
    uint32_t id_;
  };

  void BufInfo() {
    int32_t i = 0;
    for (auto iter = d_.begin(); iter != d_.end(); ++iter) {
      LogD("[%s] Buffer[%d]: %p, id(%d) stat(%d) use_cnt(%ld)\n", __FUNCTION__,
        i, (*iter).second.buf, (*iter).first.uniq_id_, (*iter).first.stat_,
        (*iter).second.wp.use_count());
      i++;
    }
  }

  int32_t ReleaseWorkingBuf() {
    std::lock_guard<std::recursive_mutex> autoLock(m_sets_lock);
    if (!d_.empty()) {
      // auto is std::deque<Pair>::iterator
      for (auto iter = d_.begin(); iter != d_.end(); /* NOTHING */) {
        if (nullptr != (*iter).second.buf) {
          free((*iter).second.buf);
        }
        (*iter).second.size = 0;
        (*iter).second.wp.reset();
        (*iter).first.stat_ = BUF_Q_STATE_NULL;
        iter = d_.erase(iter);
      }
    }
    writer_latest = 0;
    reader_latest = 0;

    return 0;
  }

  int32_t CreateWorkingBuf() {
    std::lock_guard<std::recursive_mutex> autoLock(m_sets_lock);
    int32_t i = 0;
    ReleaseWorkingBuf();

    for (i = MaxQequeSize; i > 0; i--) {
      d_.push_front(std::make_pair(Key(0, BUF_Q_STATE_RELEASE),
        Value::MakeDefault()));
    }
    writer_latest = 0;
    reader_latest = 0;
    LogD("[%s] MaxQequeSize:%zu\n", __FUNCTION__, MaxQequeSize);

    return 0;
  }

  int32_t GetReleaseBuf(Value* const val_out) {
    std::unique_lock<std::mutex> autoLock(m_writerlock);
    int32_t i = 0;
    int32_t buf_idx = writer_latest;
    val_out->wp.reset();
    val_out->buf = nullptr;
    val_out->size = 0;
    if (d_.empty()) {
      LogE("[%s][%s] Data queue is empty !\n", __FUNCTION__,
           GetModuleName().c_str());
      return -1;
    }

    for (i = 0; i < MaxQequeSize; i++) {
      if (0 == d_[buf_idx].second.wp.use_count()) {
        *val_out = d_[buf_idx].second;
        writer_latest = buf_idx;
        d_[buf_idx].first.stat_ = BUF_Q_STATE_IN_USE;

        // LogD("[%s] Get Release Buffer[%d]: %p stat(%d)\n", __FUNCTION__,
        //   buf_idx, d_[buf_idx].second.buf, d_[buf_idx].first.stat_);

        return 0;
      } else {
        buf_idx++;
        buf_idx = (MaxQequeSize == buf_idx) ? 0: buf_idx;
      }
    }

    LogE("[%s][ERROR] No Valid Free Bufer to use!\n", __FUNCTION__);
    BufInfo();

    return -1;
  }

  int32_t Write(const uint32_t uniq_id, Value* const val_in) {
    std::unique_lock<std::mutex> autoLock(m_writerlock);
    int32_t buf_idx = writer_latest;
    if (d_.empty()) {
      LogE("[%s][%s] Data queue is empty !\n", __FUNCTION__,
           GetModuleName().c_str());
      return -1;
    }

    // LogD("[%s] Buffer[%d]: Target(%p) input(%p) stat(%d)\n", __FUNCTION__,
    //   buf_idx, d_[buf_idx].second.buf, val_in->buf, d_[buf_idx].first.stat_);
    if ((d_[buf_idx].second.buf == val_in->buf) &&
        (BUF_Q_STATE_IN_USE == d_[buf_idx].first.stat_)) {
      d_[buf_idx].first.stat_ = BUF_Q_STATE_READY;
      d_[buf_idx].first.uniq_id_ = uniq_id;
      d_[buf_idx].second.wp = val_in->wp;
      reader_latest = buf_idx;
      writer_latest++;
      writer_latest = (MaxQequeSize == writer_latest) ? 0: writer_latest;
    } else if (nullptr == val_in->buf) {
      d_[buf_idx].first.stat_ = BUF_Q_STATE_READY;  // For Skip mode
    } else {
      LogE("[%s] Write Last Buffer[%d] Fail! Target(%p) input(%p) stat(%d)\n",
           __FUNCTION__, writer_latest, d_[buf_idx].second.buf, val_in->buf,
           d_[buf_idx].first.stat_);
      return -1;
    }

    return 0;
  }

  int32_t ReadLast(uint32_t* const uniq_id, Value* const val_out) {
    std::unique_lock<std::mutex> autoLock(m_lock);
    int32_t buf_idx = reader_latest;

    if (d_.empty()) {
      LogE("[%s][%s] Data queue is empty !\n", __FUNCTION__,
           GetModuleName().c_str());
      return -1;
    } else if (BUF_Q_STATE_READY != d_[buf_idx].first.stat_) {
      LogE("[%s][%s] Read Latest Buffer[%d]: %p key(%d) stat(%d) not ready!\n",
           __FUNCTION__, GetModuleName().c_str(), buf_idx,
           d_[buf_idx].second.buf, d_[buf_idx].first.uniq_id_,
           d_[buf_idx].first.stat_);
      return -1;
    }

    // LogD("[%s][%s] latest(%d) buf(%p) id(%d) use_cnt(%ld)\n", __FUNCTION__,
    //         GetModuleName().c_str(), buf_idx, d_[buf_idx].second.buf,
    //         d_[buf_idx].first.uniq_id_, d_[buf_idx].second.wp.use_count());

    *uniq_id = d_[buf_idx].first.uniq_id_;
    *val_out = d_[buf_idx].second;

    return 0;
  }

  int32_t writer_latest = 0;
  int32_t reader_latest = 0;
  std::deque<Pair> d_;
};

#endif  // AAA_COMMON_MGR_3A_ADAPTER_STTMGROUTPUTCTRL_H_
