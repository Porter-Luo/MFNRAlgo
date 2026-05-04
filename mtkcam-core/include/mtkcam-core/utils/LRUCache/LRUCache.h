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
 * MediaTek Inc. (C) 2010. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_UTILS_LRUCACHE_LRUCACHE_H_
#define INCLUDE_MTKCAM_CORE_UTILS_LRUCACHE_LRUCACHE_H_

#include <unordered_map>
#include <utility>
#include <memory>

template <typename keyType, typename valType, typename myHash>
class LRU_CACHE {
 public:
  explicit LRU_CACHE(
      int _max_buffer_size,
      int _max_bucket_count = 0):
      max_buffer_size(_max_buffer_size) {
    current_buffer_size = 0;
    cache_head = new Node();
    cache_tail = new Node();

    cache_head->prev = NULL;
    cache_head->next = cache_tail;
    cache_tail->prev = cache_head;
    cache_tail->next = NULL;

    if (_max_bucket_count != 0) {
      table.rehash(_max_bucket_count);
    }
  }

  ~LRU_CACHE() {
    delete cache_head;
    delete cache_tail;
  }

 private:
  struct Node {
    keyType key;
    std::shared_ptr<valType> val;
    Node* prev = nullptr;
    Node* next = nullptr;

    Node() {
      key = keyType();
      val = nullptr;
      prev = nullptr;
      next = nullptr;
    }

    Node(keyType _key, valType _val) {
      key = _key;
      val = std::make_shared<valType>(_val);
    }

    Node(keyType _key, std::shared_ptr<valType> _val) {
      key = _key;
      val = _val;
    }
  };

  std::unordered_map<keyType, Node, myHash> table;
  Node* cache_head;
  Node* cache_tail;
  int max_buffer_size;
  int current_buffer_size;

  void detachNode(Node* node) {
    node->prev->next = node->next;
    node->next->prev = node->prev;
    current_buffer_size -= 1;
  }

  void addToFront(Node* node) {
    node->prev = cache_head;
    node->next = cache_head->next;
    cache_head->next->prev = node;
    cache_head->next = node;
    current_buffer_size += 1;
  }

  void popLRUNode() {
    Node* lru_node = cache_tail->prev;
    detachNode(lru_node);
    table.erase(lru_node->key);
  }

 public:
  bool cacheBufferIsFull() {
    return current_buffer_size == max_buffer_size;
  }

  void resetBufferSize(int buffer_size) {
    while (current_buffer_size > buffer_size) {
      popLRUNode();
    }

    max_buffer_size = buffer_size;
  }

  void resetBucketCount(int bucket_count) {
    table.rehash(bucket_count);
  }

  int getBucketCount() {
    return table.bucket_count();
  }

  int getBucketSize(int bucket_idx) {
    return table.bucket_size(bucket_idx);
  }

  void put(const keyType& key, const valType& val) {
    auto it = table.find(key);

    if (it != table.end()) {
      Node* hit_node = &(it->second);
      hit_node->val = std::make_shared<valType>(val);

      detachNode(hit_node);
      addToFront(hit_node);
    } else {
      // if buffer is full, pop out LRU node
      if (cacheBufferIsFull()) {
        popLRUNode();
      }

      Node new_node(key, val);
      table.insert(std::pair<keyType, Node>(key, new_node));
      addToFront(&table[key]);
    }
    return;
  }

  void put(const keyType& key, const std::shared_ptr<valType>& val) {
    auto it = table.find(key);

    if (it != table.end()) {
      Node* hit_node = &(it->second);
      hit_node->val = val;

      detachNode(hit_node);
      addToFront(hit_node);
    } else {
      // if buffer is full, pop out LRU node
      if (cacheBufferIsFull()) {
        popLRUNode();
      }

      Node new_node(key, val);
      table.insert(std::pair<keyType, Node>(key, new_node));
      addToFront(&table[key]);
    }
    return;
  }

  const std::shared_ptr<valType> get(const keyType& key) {
    auto it = table.find(key);

    if (it != table.end()) {
      Node* hit_node = &(it->second);
      detachNode(hit_node);
      addToFront(hit_node);

      return hit_node->val;
    } else {
      return nullptr;
    }
  }
};

#endif  // INCLUDE_MTKCAM_CORE_UTILS_LRUCACHE_LRUCACHE_H_
