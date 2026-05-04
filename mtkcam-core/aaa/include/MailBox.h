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

#ifndef AAA_INCLUDE_MAILBOX_H_
#define AAA_INCLUDE_MAILBOX_H_

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <vector>
#include <utility>

namespace mtk {
namespace isphal {

/**
 * MailBox is a container to send and wait mail with a given key and data.
 *  @tparam DataType The type of data to store.
 *  @tparam MaximumSize The maximum size of the mailbox.
 *  @tparam Key The key of data, for look up usage.
 *  @tparam UnaryPredicate The given predicate to compare the key during looking
 *      up keys, default use std::equal_to (aka Key::operator==) to look up the
 *      given key.
 *  @note This class is reentraint, thread-safe and guarantee visibility.
 */
template<
        class DataType,
        size_t MaximumSize = 50,
        class Key = int64_t,
        class UnaryPredicate = std::equal_to<Key>
        >
class MailBox {
 public:
    typedef std::pair<Key, DataType> Pair_T;

 public:
    /**
     * Create a mailbox.
     *  @param reserved_size Reserved space sizeof(DataType) * |reserved_size|
     *      which saves the time to reallocate memory when adding data to
     *      mailbox.
     */
    explicit MailBox(size_t reserved_size = 0) : m_invalidate(false) {
        m_mails.reserve(reserved_size);
    }

 public:
    /**
     * Send a mail which contains a key and data, if the mailbox has been
     * closed, the mail won't be placed into the box.
     *  @param key Key indicates to the unique key of data, if the key was
     *      duplicated, the first element in mailbox which the key would be
     *      found.
     *  @param data The data be sent.
     *  @return true indicates the mailbox was full, the oldest mail has been
     *      removed.
     */
    bool sendMail(Key key, DataType data) {
        std::unique_lock<std::mutex> lk(m_lock);
        if (m_invalidate.load(std::memory_order_acquire)) {
            return (m_mails.size() >= MaximumSize);
        }
        bool b_full = false;
        // remove the oldest mail if the mailbox was full
        if (m_mails.size() >= MaximumSize) {
            m_mails.erase(m_mails.begin());
            b_full = true;
        }
        m_mails.emplace_back(std::make_pair(key, std::move(data)));
        std::atomic_thread_fence(std::memory_order_release);
        lk.unlock();
        m_cond.notify_all();
        return b_full;
    }

    /**
     * Wait the mail with the given key in |timeout_ms| milliseconds. If
     * timed out, this method returns -ETIMEDOUT. If the mailbox has been
     * closed, this method returns -EINVAL immediately.
     *  @param key The Key of the mail to be waited.
     *  @param p_data The output data, if not found until timed out, this
     *      argument won't be updated.
     *  @param timeout_ms Time out time in milliseconds.
     *  @return 0 indicates succeed, -ETIMEDOUT indicates to timed out.
     */
    int waitMail(const Key key,
                 DataType* p_data,
                 uint32_t timeout_ms = 1000) const {
        bool b_invalidated = false;
        auto find_element = [&]() -> bool {
            // check if invalidated
            b_invalidated = m_invalidate.load(std::memory_order_acquire);
            if (b_invalidated) return true;

            // find the element by the given predicate
            auto el = std::find_if(m_mails.rbegin(), m_mails.rend(),
                    [key](const Pair_T& el){
                        constexpr UnaryPredicate p;
                        return p(el.first, key);
                    });

            if (el == m_mails.rend()) return false;
            *p_data = el->second;
            return true;
        };

        std::unique_lock<std::mutex> lk(m_lock);
        auto result = m_cond.wait_for(lk, std::chrono::milliseconds(timeout_ms),
            find_element);
        lk.unlock();
        if (b_invalidated) return -EINVAL;
        return result ? 0 : -ETIMEDOUT;
    }

    /**
     * Clear all mails.
     */
    void clearMails() {
        std::vector<Pair_T> trashes;
        m_lock.lock();
        std::atomic_thread_fence(std::memory_order_acquire);
        trashes = std::move(m_mails);
        m_mails.clear();
        std::atomic_thread_fence(std::memory_order_release);
        m_lock.unlock();
    }

    /**
     * Close the mailbox, all mails can be removed or kept. Default remove all
     * mails.
     *  @param clear_mails Remove mails or not.
     *  @return The status of mailbox before closing, true indicates to opened,
     *      false indicates to closed.
     */
    bool closeMailbox(bool clear_mails = true) {
        std::vector<Pair_T> trashes;
        std::unique_lock<std::mutex> lk(m_lock);
        if (clear_mails) {
            std::atomic_thread_fence(std::memory_order_acquire);
            trashes = std::move(m_mails);
            m_mails.clear();
            std::atomic_thread_fence(std::memory_order_release);
        }
        bool before_stat = m_invalidate.exchange(true,
                std::memory_order_release);
        lk.unlock();
        m_cond.notify_all();
        return !before_stat;
    }

    /**
     * Open the mailbox.
     *  @return The status of mailbox before opening, true indicates to opened,
     *      false indicates to closed.
     */
    bool openMailbox() {
        std::unique_lock<std::mutex> lk(m_lock);
        bool before_stat = m_invalidate.exchange(false,
                std::memory_order_relaxed);
        lk.unlock();
        m_cond.notify_all();
        return !before_stat;
    }

    size_t size() const {
        std::lock_guard<std::mutex> lk(m_lock);
        return m_mails.size();
    }

 public:
    virtual ~MailBox() = default;

 private:
    std::atomic<bool> m_invalidate;
    mutable std::condition_variable m_cond;
    mutable std::mutex m_lock;
    std::vector<Pair_T> m_mails;
};

};  // namespace isphal
};  // namespace mtk
#endif  // AAA_INCLUDE_MAILBOX_H_

