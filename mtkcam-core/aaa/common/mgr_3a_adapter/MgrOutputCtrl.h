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
#ifndef AAA_COMMON_MGR_3A_ADAPTER_MGROUTPUTCTRL_H_
#define AAA_COMMON_MGR_3A_ADAPTER_MGROUTPUTCTRL_H_

#include <optional>
#include <algorithm>
#include <deque>
#include <memory>
#include <string>
#include <typeinfo>
#include <utility>
#include <vector>
#include <mutex>
#include <atomic>
#include <functional>

struct PingPongBufferBase {
 public:
  PingPongBufferBase() {}
  virtual ~PingPongBufferBase() {}

  virtual void clear() = 0;

  inline uint8_t IdxRing(uint8_t idx) const {
    return (idx + 1) % 2;
  }
};

template <class T>
struct PingPongBufferWriteDriven : public PingPongBufferBase {
 public:
  PingPongBufferWriteDriven() {}
  ~PingPongBufferWriteDriven() {}

  inline void ClearSrc(T& buf);
  void clear() {
    {
      std::lock_guard<std::mutex> BufLock(buf[0].lk);
      ClearSrc(buf[0].src);
      buf[0].readable = false;
    }
    {
      std::lock_guard<std::mutex> BufLock(buf[1].lk);
      ClearSrc(buf[1].src);
      buf[1].readable = false;
    }
    w_idx = 0;
  }

  struct Buffer {
    mutable std::mutex lk;
    bool readable = false;
    T src;
  };

  int8_t TryRead(std::function<void(const T& src)> func) const {
    uint8_t try_cnt = 5;
    int8_t ret = -1;

    uint8_t _r_idx = w_idx;
    do {
      // Change index to read
      _r_idx = IdxRing(_r_idx);
      // Lock buf
      if (buf[_r_idx].lk.try_lock()) {
        ret = 1;
        // Readable and do function
        if (buf[_r_idx].readable) {
          func(buf[_r_idx].src);
          ret = 0;
        }
        // Unlock buf
        buf[_r_idx].lk.unlock();
      }
    } while (try_cnt-- && ret != 0);

    return ret;
  }

  void Write(std::function<void(T& dst)> func) {
    std::lock_guard<std::mutex> IdxLock(idx_lock);
    uint8_t _w_idx = w_idx;
    {
      // Do function and set readable
      std::lock_guard<std::mutex> BufLock(buf[_w_idx].lk);
      func(buf[_w_idx].src);
      buf[_w_idx].readable = true;
    }
    // Update write index
    w_idx = IdxRing(_w_idx);
  }

 private:
  Buffer buf[2];
  mutable std::mutex idx_lock;
  std::atomic<uint8_t> w_idx = 0;
};

// Only support template type is STL
template <class T>
struct PingPongBufferReadDriven : public PingPongBufferBase {
 public:
  PingPongBufferReadDriven() {}
  ~PingPongBufferReadDriven() {}

  inline void ClearSrc(T& buf);
  void clear() {
    {
      std::lock_guard<std::mutex> BufLock(buf[0].lk);
      ClearSrc(buf[0].src);
      buf[0].readable = false;
    }
    {
      std::lock_guard<std::mutex> BufLock(buf[1].lk);
      ClearSrc(buf[1].src);
      buf[1].readable = false;
    }
    w_idx = 0;
  }

  struct Buffer {
    mutable std::mutex lk;
    bool readable = false;
    T src;
  };

  int8_t TryWrite(std::function<void(T& dst)> func) {
    uint8_t try_cnt = 5;
    int8_t ret = -1;
    uint8_t _w_idx = w_idx;

    do {
      // Lock buf
      if (buf[_w_idx].lk.try_lock()) {
        // Do function and set readable
        func(buf[_w_idx].src);
        buf[_w_idx].readable = true;
        ret = 0;
        // Unlock buf
        buf[_w_idx].lk.unlock();
      } else {
        // Change index to write
        _w_idx = IdxRing(_w_idx);
      }
    } while (try_cnt-- && ret != 0);

    return ret;
  }

  int8_t Read(std::function<void(T& src)> func) {
    std::lock_guard<std::mutex> IdxLock(idx_lock);
    int8_t ret = -1;
    uint8_t _r_idx = w_idx;

    // Update write index
    w_idx = IdxRing(_r_idx);

    // Lock buf
    buf[_r_idx].lk.lock();
    // Readable and do function
    if (buf[_r_idx].readable) {
      T temp_src;
      buf[_r_idx].src.swap(temp_src);
      buf[_r_idx].readable = false;
      // Unlock buf
      buf[_r_idx].lk.unlock();
      func(temp_src);
      ret = 0;
    } else {
      // Unlock buf
      buf[_r_idx].lk.unlock();
    }

    return ret;
  }

 private:
  Buffer buf[2];
  mutable std::mutex idx_lock;
  std::atomic<uint8_t> w_idx = 0;
};

#define STT_OUTPUT_CTRL_SIZE (6)
#define AAA_OUTPUT_CTRL_SIZE (7)

struct MgrOutputCtrlBase {
 public:
  MgrOutputCtrlBase() {}
  virtual ~MgrOutputCtrlBase() {}

 protected:
  virtual std::string GetModuleName() const = 0;
  virtual size_t GetModuleSize() const = 0;
  virtual size_t GetMaxQueueSize() const = 0;

 public:
  struct Key {
    std::optional<uint64_t> enq_id = std::nullopt;
    uint64_t uniq_id = 0;
    bool is_final = true;
  };
  struct Value {
    Value() { sp_vec = std::make_shared<const std::vector<uint8_t>>(); }
    explicit Value(std::unique_ptr<std::vector<uint8_t>>& ptr)
        : sp_vec(std::move(ptr)) {}

    std::shared_ptr<const std::vector<uint8_t>> sp_vec = nullptr;
  };
  typedef std::pair<Key, Value> Pair;

  struct Find {
    explicit Find(Key key) : key_(key) {}
    bool operator()(const Pair& p) const {
      return ((p.first.enq_id == key_.enq_id) &&
              (p.first.uniq_id == key_.uniq_id));
    }

   private:
    Key key_;
  };

  struct FindAndCheckFinal {
    explicit FindAndCheckFinal(const Key& key) : key_(key) {}
    bool operator()(const Pair& p) const {
      return ((p.first.enq_id == key_.enq_id) &&
              (p.first.uniq_id == key_.uniq_id) &&
              (p.first.is_final == true));
    }

   private:
    Key key_;
  };


  struct FindByUniqIdAndCheckFinal {
    explicit FindByUniqIdAndCheckFinal(uint64_t uniq_id) : uniq_id_(uniq_id) {}
    bool operator()(const Pair& p) const {
      return ((p.first.uniq_id == uniq_id_) &&
              (p.first.is_final == true));
    }

   private:
    uint64_t uniq_id_;
  };

  struct FindLastAndCheckFinal {
    explicit FindLastAndCheckFinal(const std::optional<uint64_t>&
                                 excl_uniq_id) : excl_uniq_id_(excl_uniq_id) {}
    bool operator()(const Pair& p) const {
      if (excl_uniq_id_.has_value()) {
        return (((uint32_t)p.first.uniq_id !=
                 (uint32_t)excl_uniq_id_.value()) &&
                (p.first.is_final == true));
      } else {
        return (p.first.is_final == true);
      }
    }

   private:
    std::optional<uint64_t> excl_uniq_id_ = std::nullopt;
  };

  struct FindLastFinish {
    FindLastFinish() {}
    bool operator()(const Pair& p) const {
      return ((p.first.enq_id == std::nullopt) &&
              (p.first.is_final == false));
    }

   private:
    std::optional<uint64_t> excl_uniq_id_ = std::nullopt;
  };

  template <class T>
  struct FindByEnQId {
    explicit FindByEnQId(std::optional<T> id) : id_(id) {}
    bool operator()(const Pair& p) const {
      std::optional<T> enq_id = p.first.enq_id;
      return (enq_id == id_);
    }

   private:
    std::optional<T> id_;
  };

  struct FindByUniqId {
    explicit FindByUniqId(uint64_t id) : id_(id) {}
    bool operator()(const Pair& p) const {
      return (p.first.uniq_id == id_);
    }

   private:
    uint64_t id_;
  };

  struct FindByFrmId {
    explicit FindByFrmId(uint32_t id) : id_(id) {}
    bool operator()(const Pair& p) const {
      return ((uint32_t)p.first.uniq_id == id_);
    }

   private:
    uint32_t id_;
  };

  int32_t Write(uint64_t uniq_id, std::unique_ptr<std::vector<uint8_t>> ptr);
  int32_t Write(Key key, std::unique_ptr<std::vector<uint8_t>> ptr);
  int32_t WriteDue(const Key& key, const Value& val);
  int32_t WriteLastEnQ(const Key& key, const Value& val);
  int32_t SetEnQIdToMatched(uint64_t enq_id, Key& key_out, Value& val);
  int32_t SetFinalToLast();
  //
  int32_t ReLoadInfo() const;
  int32_t Read(uint64_t uniq_id, Value& val_out) const;
  int32_t Read(const Key& key, Value& val_out) const;
  int32_t ReadByFrmId(uint32_t frm_id, Value& val_out) const;
  int32_t ReadByUniqId(uint64_t uniq_id, Key& key, Value& val_out) const;
  int32_t ReadByEnQId(uint64_t enq_id, Key& key, Value& val_out) const;
  int32_t ReadLast(uint64_t& uniq_id, Value& val_out) const;
  int32_t ReadLast(Key& key, Value& val_out) const;
  int32_t ReadLastNoLock(Key& key, Value& val_out) const;
  int32_t ReadLastEnQ(Key& key, Value& val_out) const;
  int32_t ReadAndCheckFinal(const Key& key, Value& val_out) const;
#if 0
  int32_t ReadAndCheckFinal(uint64_t uniq_id, Key& key, Value& val_out) const;
#endif
  int32_t ReadLastAndCheckFinal(std::optional<uint64_t> excl_uniq_id, Key& key,
                                                       Value& val_out) const;
  int32_t ReadFromTemp(Key& key, Value& val_out) const;
  //
  int32_t clearQueue();
  void PrintQ() const;

 private:
  int32_t _WriteEnQ(const Key& key, const Value& val);
  void _PrintQ() const;
  int32_t _ReLoadInfo() const;
  template <class Cond, class Id>
  int32_t FindQ(const Id& id, Pair& pair) const;

 private:
  mutable std::mutex m_lock = {};
  std::deque<Pair> d_;
  mutable std::deque<Pair> d_due;
  mutable std::deque<Pair> d_enq;
  mutable std::deque<Pair> d_returned;
  mutable std::atomic<uint8_t> last_enq_check = 0;
  std::vector<Pair> m_last_enq;

  PingPongBufferWriteDriven<std::deque<Pair>> lk_free_d_;
  mutable PingPongBufferReadDriven<std::deque<Pair>> lk_free_pad_info;
  mutable PingPongBufferReadDriven<std::deque<Pair>> lk_free_due_info;
  mutable PingPongBufferReadDriven<std::deque<Pair>> lk_free_enq_info;
};

// Output Ctrl
template <class T, size_t MaxQueueSize>
struct MgrOutputCtrl : public MgrOutputCtrlBase {
 public:
  MgrOutputCtrl() {}
  virtual ~MgrOutputCtrl() {}

  using type = T;
  virtual size_t GetModuleSize() const { return sizeof(T); }
  virtual size_t GetMaxQueueSize() const { return MaxQueueSize; }
};

template <>
inline void PingPongBufferWriteDriven<std::deque<MgrOutputCtrlBase::Pair>>::
ClearSrc(std::deque<MgrOutputCtrlBase::Pair>& src) {
  src.clear();
  src.shrink_to_fit();
}

template <>
inline void PingPongBufferReadDriven<std::deque<MgrOutputCtrlBase::Pair>>::
ClearSrc(std::deque<MgrOutputCtrlBase::Pair>& src) {
  src.clear();
  src.shrink_to_fit();
}

#endif  // AAA_COMMON_MGR_3A_ADAPTER_MGROUTPUTCTRL_H_
