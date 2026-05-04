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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_DATAQUEUE_T_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_DATAQUEUE_T_H_

#include <vector>
#include <queue>
#include <mutex>
#include <memory>
#include <atomic>
#include <deque>

#include "SyncUtil.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

/**
 * DataQueue is a lock free data container based on ring buffer. It should be
 * used with DataQueueHub simultaneously. Before use, user should call
 * "addDataQueue" to set the relationship between DataQueue and DataQueueHub.
 * The size of DataQueue is equal to the size of DataQueueHub which implies all
 * the DataQueueHubs on the same DataQueue share the same size. User "enque"
 * the data with an incremental unique key. The queue mods the unique key with
 * the size of queue and put the data into correct mData slot. Therefore, user
 * should make sure the size of queue is greater than the depth of pipeline and
 * there is no possible that more than two keys mapped to the same mData slot.
 * DataQueue would assert if the case happens. When a new data is enqued, the
 * related DataQueueHub would be notified and check if all the DataQueue is
 * valid. If so, DataQueueHub would call "process" for the corresponding key.
 */
class DataQueueHub;

class IDataQueue {
 public:
  enum DataQueueType {
    kExternalDataQueue,
    kWorkingDataQueue,
  };
 public:
  friend class DataQueueHub;
  virtual void free(uint32_t key) = 0;
  virtual bool ready(uint32_t key) const = 0;
  virtual ~IDataQueue() {}

 protected:
  virtual void init(DataQueueHub* hub, const enum DataQueueType& type) = 0;
};

template <typename Data_T>
class DataQueue : public IDataQueue {
 public:
  /**
   * Enque a data into the queue. It would assert if user try to enque a data
   * into a valid slot.
   * @param key The incremental unique key. Mod the key with the size of 
   * queue and put the data d into the corresponding mData slot.
   * @param data The enqued data
   */
  void enque(const Data_T& data, uint32_t key);

  /**
   * Free the data with key.
   * @param key The incremental unique key. Mod the key with the size of
   * queue and free the corresponding mData.
   */
  void free(uint32_t key);

  /**
   * Check if the data is ready.
   * @param key The incremental unique key. Mod the key with the size of
   * queue and check if the corresponding mData is ready.
   * @return True if data is ready.
   */
  bool ready(uint32_t key) const;

  /**
   * Index access the data.
   * @param key The incremental unique key. Mod the key with the size of
   * queue and return the reference of data.
   * @return data in the queue
   */
  Data_T& operator[](uint32_t key);

 public:
  DataQueue();
  virtual ~DataQueue();

 protected:
  /**
   * Init the DataQueue. (called by DataQueueHub)
   * @param hub Set the DataQueue to the related hub
   */
  void init(DataQueueHub* hub, const enum DataQueueType& type);

 private:
  enum DataQueueType mType = kExternalDataQueue;
  uint32_t mSize = 0xFF;
  DataQueueHub* mQueueHub = nullptr;
  std::vector<Data_T> mData;
  std::deque<std::atomic<bool>> mDataReady;
};


class DataQueueHub {
 public:
  /**
   * Constructor of DataQueueHub.
   * @param name Name of DataQueueHub
   * @param depth The depth of pipeline. Use the value to set the size
   * of DataQueue appended into this DataQueueHub.
   */
  DataQueueHub(const char* name, uint32_t depth);

  /**
   * Reset the depth of dataQueue.
   * This API should only be called before addDataQueue.
   * @param depth The depth of dataqueue. Use the value to reset the default
   * size of DataQueue appended into this DataQueueHub.
   */
  void setDepth(uint32_t depth);

  /**
   * Set a DataQueue into the hub and call the init of DataQueue.
   * @param queue Related DataQueue
   */
  void addDataQueue(IDataQueue* queue,
                    const enum IDataQueue::DataQueueType type =
                    IDataQueue::kExternalDataQueue);

  /**
   * Free the data with key.
   * @param key The incremental unique key. Mod the key with the size of
   * queue and free the corresponding mData.
   */
  void freeDataQueue(uint32_t key);

   /**
   * @return The name of DataQueueHub.
   */
  const char* dataQueueHubName() const {return mName;}

  /**
   * @return The size/depth of DataQueueHub.
   */
  inline uint32_t depth() {return mDepth;}

  /**
   * With this API, DataQueue notify DataQueueHub that data enqued.
   * @param index The index of enqued data slot (key % depth)
   */
  void notifyEnque(uint32_t index);

  virtual ~DataQueueHub();

 protected:
  /**
   * Derived class should implement processEnque. This API would be call
   * automatically if all the index-th data slot is ready.
   * @param index The index of enqued data slot (key % depth)
   */
  virtual void processEnque(uint32_t index) = 0;

  void registerSyncCB(const std::shared_ptr<StatusCB>& cb);
  void checkSyncLocked();

 private:
  char mName[128] = {0};
  uint32_t mDepth = 0xFF;
  uint32_t mExtQueueNum = 0;
  mutable std::mutex mLock;
  std::vector<IDataQueue*> mExtDataQueues;
  std::vector<IDataQueue*> mWorkDataQueues;
  std::vector<uint32_t> mDataReadyCnt;
  std::shared_ptr<StatusCB> mSyncCb;
};

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_DATAQUEUE_T_H_
