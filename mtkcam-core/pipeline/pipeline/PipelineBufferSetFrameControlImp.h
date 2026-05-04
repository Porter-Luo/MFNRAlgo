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

#ifndef PIPELINE_PIPELINE_PIPELINEBUFFERSETFRAMECONTROLIMP_H_
#define PIPELINE_PIPELINE_PIPELINEBUFFERSETFRAMECONTROLIMP_H_
//
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineBufferSetFrameControl.h>

//
#include <errno.h>
//
#include <array>
#include <atomic>
#include <bitset>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>
//
#include "mtkcam-interfaces/pipeline/pipeline/IPipelineContext.h"
#include "mtkcam-interfaces/pipeline/pipeline/Types.h"

using NodeId_T = NSCam::v3::pipeline::NodeId_T;

using AppMetaStreamBufferT  = NSCam::v3::IMetaStreamBuffer;
using AppImageStreamBufferT = NSCam::v3::IImageStreamBuffer;
struct HalMetaStreamBufferT : public NSCam::v3::IMetaStreamBuffer {};
struct HalImageStreamBufferT : public NSCam::v3::IImageStreamBuffer {};
struct HalPrivateMetaStreamBufferT : public NSCam::v3::IMetaStreamBuffer {};

using AppMetaSetT  =
    std::vector<std::shared_ptr<AppMetaStreamBufferT>>;
using AppImageSetT =
    std::vector<std::shared_ptr<NSCam::v3::IImageStreamBuffer>>;
using AppStreamIdSetT = std::vector<NSCam::StreamId_T>;

using HalMetaSetT  =
    std::vector<std::shared_ptr<NSCam::v3::IMetaStreamBuffer>>;
using HalImageSetT = std::list<std::shared_ptr<NSCam::v3::IImageStreamBuffer>>;

using AppMetaMapT  = std::unordered_map<NodeId_T,
                        std::vector<std::shared_ptr<AppMetaStreamBufferT>>>;
using HalMetaMapT  = std::unordered_map<NodeId_T,
                        std::vector<std::shared_ptr<HalMetaStreamBufferT>>>;

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSPipelineBufferSetFrameControlImp {


/******************************************************************************
 *  Forward Declaration
 ******************************************************************************/
class ReleasedCollector;


/******************************************************************************
 *  Buffer Status
 ******************************************************************************/
enum {
    eBUF_STATUS_ACQUIRE         = 0,  // buffer has been acquired.
    eBUF_STATUS_DETACHED,             // buffer is detached by user
    eBUF_STATUS_ATTACHED,             // buffer is attached by user
    eBUF_STATUS_RELEASE,              // all producers/consumers users release
    eBUF_STATUS_PRODUCERS_RELEASE,    // all producers release
    eBUF_STATUS_ACQUIRE_FAILED        // Has try to acquire buffer but failed
};


/******************************************************************************
 *
 ******************************************************************************/
enum : uint32_t {
  INVALID,
  APP_META,
  HAL_META,
  APP_IMAGE,
  HAL_IMAGE,
  HAL_PRIVATE_META,
};


static inline uint32_t
whatStream(
  std::unordered_map<StreamId_T, uint32_t>const& map,
  StreamId_T streamId) {
  auto it = map.find(streamId);
  return (it != map.end()) ? it->second : INVALID;
}


/******************************************************************************
 *  Buffer Map
 ******************************************************************************/
struct IMyMap {
    struct IItem {
        virtual         ~IItem() = default;
        virtual auto    getStreamInfo() const -> IStreamInfo* = 0;
        virtual auto    getUsersManager() const -> IUsersManager* = 0;
        virtual void    handleAllUsersReleased() = 0;
        virtual void    handleProducersReleased() = 0;
        virtual bool    hasBufferStatus(uint32_t mask) = 0;
    };
};


template <
    class _StreamBufferT_,
    class _IStreamBufferT_ = typename _StreamBufferT_::IStreamBufferT
>
class TItemMap
  : public std::enable_shared_from_this<TItemMap<
                _StreamBufferT_, _IStreamBufferT_>> {
 public:                        // Definitions.
    using StreamBufferT     = _StreamBufferT_;
    using IStreamBufferT    = _IStreamBufferT_;
    using IStreamInfoT      = typename StreamBufferT::IStreamInfoT;

    struct Item;
    friend struct Item;
    using ItemT         = Item;
    using MapValueT     = std::shared_ptr<ItemT>;
    using MapT          = std::map<StreamId_T, MapValueT>;

 public:                        // Data Members.
    MapT                        mMap;
    ssize_t                     mNonReleasedNum;        // In + Inout
    ReleasedCollector*          mReleasedCollector;

 public:    // Operations.
    explicit TItemMap(ReleasedCollector* pReleasedCollector);
    void    onProducersReleased(ItemT& item);
    void    onAllUsersReleased(ItemT& item);

    auto    getItemFor(StreamId_T streamId) const
              -> std::shared_ptr<Item> {
              auto it = mMap.find(streamId);
              return (it != mMap.end()) ? it->second : nullptr;
            }

 public:    // Operations
    void    add(
              std::shared_ptr<IStreamBufferT> pStreamBuffer,
              std::shared_ptr<IStreamInfoT> pStreamInfo,
              std::shared_ptr<IUsersManager> pUsersManager);
};


/******************************************************************************
 *
 ******************************************************************************/
template <class _StreamBufferT_, class _IStreamBufferT_>
struct
TItemMap<_StreamBufferT_, _IStreamBufferT_>::
Item : public IMyMap::IItem {
 public:    // Data Members.
    std::weak_ptr<TItemMap>       mItselfMap;
    std::shared_ptr<IStreamBufferT> mBuffer;
    std::shared_ptr<IStreamInfoT>   mStreamInfo;
    std::shared_ptr<IUsersManager>  mUsersManager;
    std::bitset<8>                  mBitStatus;

 public:    // Operations.
            Item(
                std::weak_ptr<TItemMap> pItselfMap,
                std::shared_ptr<IStreamBufferT>const& pStreamBuffer,
                std::shared_ptr<IStreamInfoT>const& pStreamInfo,
                std::shared_ptr<IUsersManager>const& pUsersManager)
                : mItselfMap(pItselfMap)
                , mBuffer(pStreamBuffer)
                , mStreamInfo(pStreamInfo)
                , mUsersManager(pUsersManager)
                , mBitStatus(0) {
                if  ( pStreamBuffer != 0 ) {
                    mBitStatus.set(eBUF_STATUS_ACQUIRE);
                }
            }

    auto    getStreamInfo() const -> IStreamInfo* override {
                return mStreamInfo.get();
            }
    auto    getUsersManager() const -> IUsersManager* override {
                return mUsersManager.get();
            }

    void    handleAllUsersReleased() override {
                if ( !mBitStatus.test(eBUF_STATUS_RELEASE) ) {
                    mBitStatus.set(eBUF_STATUS_RELEASE);
                    std::shared_ptr<TItemMap> pMap = mItselfMap.lock();
                    if  ( pMap != 0 ) {
                        pMap->onAllUsersReleased(*this);
                    }
                }
            }

    void    handleProducersReleased() override {
                if ( !mBitStatus.test(eBUF_STATUS_PRODUCERS_RELEASE) ) {
                    mBitStatus.set(eBUF_STATUS_PRODUCERS_RELEASE);
                    std::shared_ptr<TItemMap> pMap = mItselfMap.lock();
                    if  ( pMap != 0 ) {
                        pMap->onProducersReleased(*this);
                    }
                }
            }

    bool    hasBufferStatus(uint32_t mask) override {
                if  ( mBuffer != 0 ) {
                    return mBuffer->hasStatus(mask);
                }
                return false;
            }
};


typedef TItemMap<AppImageStreamBufferT, IImageStreamBuffer> ItemMap_AppImageT;
typedef TItemMap<AppMetaStreamBufferT,  IMetaStreamBuffer > ItemMap_AppMetaT;
typedef TItemMap<HalImageStreamBufferT, IImageStreamBuffer> ItemMap_HalImageT;
typedef TItemMap<HalMetaStreamBufferT,  IMetaStreamBuffer > ItemMap_HalMetaT;
typedef TItemMap<HalPrivateMetaStreamBufferT,  IMetaStreamBuffer >
    ItemMap_HalPrivateMetaT;


/******************************************************************************
 *  Frame Releaser
 ******************************************************************************/
class ReleasedCollector {
 public:            // Data Members.
    mutable std::mutex          mLock;
    AppImageSetT    mAppImageSet_AllUsersReleased;
    AppStreamIdSetT mAppImageStreamIdSet_AllUsersReleased;  // not acquired
    HalImageSetT    mHalImageSet_AllUsersReleased;
    HalMetaSetT     mHalMetaSet_AllUsersReleased;
    HalMetaSetT     mHalPrivateMetaSet_AllUsersReleased;

    // note: send hal images back to fbm at producers release to reduce waiting
    // time of inflight stream buffers.
    HalImageSetT    mHalImageSetO_ProducersReleased;  // out
    //
    AppMetaSetT     mAppMetaSetO_ProducersReleased;  // out
    ssize_t         mAppMetaNumO_ProducersInFlight;  // out
    // note: use AppMetaSetT, since IMetaStreamBuffer is used in callback
    AppMetaSetT     mHalMetaSetO_ProducersReleased;  // out
    ssize_t         mHalMetaNumO_ProducersInFlight;  // out
    HalMetaSetT     mHalPrivateMetaSetO_ProducersReleased;
    ssize_t         mHalPrivateMetaNumO_ProducersInFlight;  // out

 public:    // Operations.
    void    finishConfiguration(
                ItemMap_AppImageT const&,
                ItemMap_AppMetaT const& rItemMap_AppMeta,
                ItemMap_HalImageT const&,
                ItemMap_HalMetaT const& rItemMap_HalMeta,
                ItemMap_HalPrivateMetaT const& rItemMap_HalPrivateMeta) {
                {
                    mAppMetaNumO_ProducersInFlight = 0;
                    ItemMap_AppMetaT const& rItemMap = rItemMap_AppMeta;
                    for (auto& iter : rItemMap.mMap) {
                        auto const& pItem = iter.second;
                        if (pItem == nullptr || pItem->mUsersManager == nullptr)
                            continue;
                        if (0 < pItem->mUsersManager->getNumberOfProducers()) {
                            mAppMetaNumO_ProducersInFlight++;
                        }
                    }
                }
                {
                    mHalMetaNumO_ProducersInFlight = 0;
                    ItemMap_HalMetaT const& rItemMap = rItemMap_HalMeta;
                    for (auto& iter : rItemMap.mMap) {
                        auto const& pItem = iter.second;
                        if (pItem == nullptr || pItem->mUsersManager == nullptr)
                            continue;
                        if (0 < pItem->mUsersManager->getNumberOfProducers()) {
                            mHalMetaNumO_ProducersInFlight++;
                        }
                    }
                }
                {
                    mHalPrivateMetaNumO_ProducersInFlight = 0;
                    ItemMap_HalPrivateMetaT const& rItemMap =
                    rItemMap_HalPrivateMeta;
                    for (auto& iter : rItemMap.mMap) {
                        auto const& pItem = iter.second;
                        if (pItem == nullptr || pItem->mUsersManager == nullptr)
                            continue;
                        if (0 < pItem->mUsersManager->getNumberOfProducers()) {
                            mHalPrivateMetaNumO_ProducersInFlight++;
                        }
                    }
                }
            }

 public:    // Operations.
    void    onAllUsersReleased(ItemMap_AppImageT::Item& rItem) {
                std::unique_lock<std::mutex> _l(mLock);
                if ( rItem.mBuffer != 0 ) {
                    mAppImageSet_AllUsersReleased.push_back(rItem.mBuffer);
                } else {
                    mAppImageStreamIdSet_AllUsersReleased.push_back(
                      rItem.getStreamInfo()->getStreamId());
                }
            }
    void    onAllUsersReleased(ItemMap_AppMetaT::Item&) {}
    void    onAllUsersReleased(ItemMap_HalImageT::Item& rItem) {
                std::unique_lock<std::mutex> _l(mLock);
                if ( rItem.mBuffer != 0 ) {
                    mHalImageSet_AllUsersReleased.push_back(rItem.mBuffer);
                }
            }
    void    onAllUsersReleased(ItemMap_HalMetaT::Item& rItem) {
                std::unique_lock<std::mutex> _l(mLock);
                if ( rItem.mBuffer != 0 ) {
                    mHalMetaSet_AllUsersReleased.push_back(rItem.mBuffer);
                }
            }

    void    onAllUsersReleased(ItemMap_HalPrivateMetaT::Item& rItem) {
                std::unique_lock<std::mutex> _l(mLock);
                if ( rItem.mBuffer != 0 ) {
                    mHalPrivateMetaSet_AllUsersReleased.push_back(
                        rItem.mBuffer);
                }
            }

 public:    // Operations.
    void    onProducersReleased(ItemMap_HalImageT::Item& rItem) {
                std::unique_lock<std::mutex> _l(mLock);
                auto usersManager = rItem.getUsersManager();
                if (usersManager != nullptr) {
                    if ( 0 < usersManager->getNumberOfProducers() ) {
                        if ( rItem.mBuffer != 0 ) {
                            mHalImageSetO_ProducersReleased.push_back(
                                rItem.mBuffer);
                        }
                    }
                }
            }
    void    onProducersReleased(ItemMap_HalMetaT::Item& rItem) {
                std::unique_lock<std::mutex> _l(mLock);
                auto usersManager = rItem.getUsersManager();
                if (usersManager != nullptr) {
                    if ( 0 < usersManager->getNumberOfProducers() ) {
                        mHalMetaNumO_ProducersInFlight--;
                        if ( rItem.mBuffer != 0 ) {
                            mHalMetaSetO_ProducersReleased.push_back(
                                rItem.mBuffer);
                        }
                    }
                }
            }
    void    onProducersReleased(ItemMap_HalPrivateMetaT::Item& rItem) {
                std::unique_lock<std::mutex> _l(mLock);
                auto usersManager = rItem.getUsersManager();
                if (usersManager != nullptr) {
                    if ( 0 < usersManager->getNumberOfProducers() ) {
                        mHalPrivateMetaNumO_ProducersInFlight--;
                        if ( rItem.mBuffer != 0 ) {
                            mHalPrivateMetaSetO_ProducersReleased.push_back(
                                rItem.mBuffer);
                        }
                    }
                }
            }
    void    onProducersReleased(ItemMap_AppImageT::Item&) {}
    void    onProducersReleased(ItemMap_AppMetaT::Item& rItem) {
                std::unique_lock<std::mutex> _l(mLock);
                auto usersManager = rItem.getUsersManager();
                if (usersManager != nullptr) {
                    if ( 0 < usersManager->getNumberOfProducers() ) {
                        mAppMetaNumO_ProducersInFlight--;
                        if ( rItem.mBuffer != 0 ) {
                            mAppMetaSetO_ProducersReleased.push_back(
                                rItem.mBuffer);
                        }
                    }
                }
            }
};


/******************************************************************************
 *
 ******************************************************************************/
template <class _StreamBufferT_, class _IStreamBufferT_>
TItemMap<_StreamBufferT_, _IStreamBufferT_>::
TItemMap(ReleasedCollector* pReleasedCollector)
    : mMap()
    , mNonReleasedNum(0)
    , mReleasedCollector(pReleasedCollector)
{}


/******************************************************************************
 *
 ******************************************************************************/
template <class _StreamBufferT_, class _IStreamBufferT_>
void
TItemMap<_StreamBufferT_, _IStreamBufferT_>::
onProducersReleased(ItemT& item) {
    if  ( mReleasedCollector != 0 ) {
        mReleasedCollector->onProducersReleased(item);
    }
}


/******************************************************************************
 *
 ******************************************************************************/
template <class _StreamBufferT_, class _IStreamBufferT_>
void
TItemMap<_StreamBufferT_, _IStreamBufferT_>::
onAllUsersReleased(ItemT& item) {
    std::shared_ptr<ItemT>& rpItem = mMap[item.mStreamInfo->getStreamId()];
    if  ( rpItem != 0 ) {
        if  ( mReleasedCollector != 0 ) {
            mReleasedCollector->onAllUsersReleased(item);
        }
        mNonReleasedNum--;
        rpItem = NULL;
    }
}

/******************************************************************************
 *
 ******************************************************************************/
template <class _StreamBufferT_, class _IStreamBufferT_>
void
TItemMap<_StreamBufferT_, _IStreamBufferT_>::
add(
  std::shared_ptr<IStreamBufferT> pStreamBuffer,
  std::shared_ptr<IStreamInfoT> pStreamInfo,
  std::shared_ptr<IUsersManager> pUsersManager) {
  auto const streamId = pStreamInfo->getStreamId();
  //
  mNonReleasedNum++;
  mMap.emplace(
      streamId,
      std::make_shared<ItemT>(this->shared_from_this(),
          pStreamBuffer,  // could be nullptr
          pStreamInfo, pUsersManager));
}


/**
 * An Implementation of Pipeline Buffer Set Frame Control.
 */
class PipelineBufferSetFrameControlImp
    : public IPipelineBufferSetFrameControl {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definitions
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    using ThisT = PipelineBufferSetFrameControlImp;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definitions: Frame Listener
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    struct  MyListener {
        using IListener = IPipelineFrameListener;
        std::weak_ptr<IListener>    mpListener;
        void*                       mpCookie;
                                    //
                                    MyListener(
                                        std::weak_ptr<IListener> listener,
                                        void*const cookie = NULL
                                    )
                                        : mpListener(listener)
                                        , mpCookie(cookie) {}
    };

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definitions: Node Status
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    struct NodeStatus {
        struct IO {
            std::shared_ptr<IMyMap::IItem>
                                    mMapItem;
        };

        struct IOSet
            : public std::list<std::shared_ptr<IO> > {
            bool                    mNotified = false;
        };

        IOSet                       mISetImage;
        IOSet                       mOSetImage;
        IOSet                       mISetMeta;
        IOSet                       mOSetMeta;
    };

    typedef NodeStatus::IOSet IOSet;
    struct NodeStatusMap
        : public std::map<NodeId_T, std::shared_ptr<NodeStatus> > {
        size_t                      mInFlightNodeCount = 0;
        uint32_t                    mBufferStatus = 0;
    };
    auto    updaterRun(NodeId_T const nodeId,
                       NodeStatusMap& rNodeStatusMap,
                       std::bitset<8>& rNodeStatusUpdated,
                       uint32_t& bufferStatus) -> bool;

    auto    updateNodeStatus(NodeId_T const nodeId, IOSet& rIOSet,
                            bool bufStatusCheck,
                            uint32_t& bufferStatus) -> bool;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  ////////////////////////////////////////////////////////////
  //// Set up by external users (unchangable)
 protected:
  std::shared_ptr<void>             mUserData;

 protected:                         // Common.
    uint32_t const                  mFrameNo;
    uint32_t const                  mRequestNo;
    int32_t const                   mRepeatingType;
    RequestSensorIdInfo             mReqSensorIdInfo;
    bool const                      mIsReprocessFrame;
    GroupFrameTypeT const           mGroupFrameType;
    BatchInfoT const                mBatchInfo;
    mutable std::mutex              mCtrlLock;
    mutable std::mutex              mApplyReleaseLock;
    std::weak_ptr<IPipelineCallback>mUserCallback;
    std::list<MyListener>           mListeners;

    struct timespec                 mTimestampFrameCreated;
    struct timespec                 mTimestampFrameDone;

    struct DebugLog {
        struct timespec timestamp;
        std::string     str;
    };
    using DebugLogListT = std::list<DebugLog>;
    DebugLogListT                   mDebugLogList;
    mutable std::mutex              mDebugLogListRWLock;

    std::atomic_bool                mIsAborted{false};
    bool                            mIsUnexpectedToAbort{false};

 protected:                         // Configuration.
    std::weak_ptr<IPipelineFrameStreamBufferProvider>
                                    mStreamBufferProvider;
    std::weak_ptr<IPipelineFrameHalResultProcessor>
                                    mHalResultProcessor;

    std::weak_ptr<IPipelineNodeCallback>
                                    mPipelineNodeCallback;

 protected:                         // Configuration (const information).
    std::weak_ptr<const NodeActorMapT>
                                    mNodeConfig;

    std::shared_ptr<StreamInfoSet>  mStreamInfoSet;
    NodeIOStreamsT                  mNodeIOStreams;
    std::map<NodeId_T, IOMaps>      mNodeIOMaps;

    std::shared_ptr<IPipelineDAG>   mpPipelineDAG;

    std::shared_ptr<TrackFrameResultParamsT const>
                                    mTrackFrameResultParams;

 protected:                         // Request (run-time change)
    /**
     * This records every dispatch of this frame between nodes.
     */
    mutable std::mutex              mDispatchInfoLock;
    std::multimap<NodeId_T/* to */, NodeId_T/* from */>
                                    mDispatchInfo;

    /**
     * true indicates the callback onPipelineFrameStarted() of this frame has
     * been performed; otherwise false.
     */
    std::atomic_bool                mIsFrameStarted{false};

 protected:
    mutable std::timed_mutex        mItemMapLock;
    NodeStatusMap                   mNodeStatusMap;
    std::shared_ptr<ReleasedCollector>  mpReleasedCollector;
    std::shared_ptr<ItemMap_AppImageT>  mpItemMap_AppImage;
    std::shared_ptr<ItemMap_AppMetaT>   mpItemMap_AppMeta;
    std::shared_ptr<ItemMap_HalImageT>  mpItemMap_HalImage;
    std::shared_ptr<ItemMap_HalMetaT>   mpItemMap_HalMeta;
    std::shared_ptr<ItemMap_HalPrivateMetaT>   mpItemMap_HalPrivateMeta;
    std::unordered_map<StreamId_T,
                        uint32_t /*APP|HAL_META|IMAGE|PRIVATE_META*/>
                                    mStreamActors;

 protected:                         // Timestamp
    /**
     * The map contains key-value pairs.
     * key: sensor id
     * value: batch-frame timestamps
     */
    std::map<int32_t, std::vector<Timestamp>>
                                    mTimestamps;
    mutable std::mutex              mTimestampsLock;

    /**
     * Device 3.5: Active physical ID
     *
     * https://developer.android.com/reference/android/hardware/camera2/CaptureResult#LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID
     *
     */
    int32_t                         mActivePhysicalID = -1;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implementations
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    auto    finishConfigurationLocked() -> int;

 protected:
    auto    handleReleasedBuffers(
                UserId_T userId,
                std::shared_ptr<IPipelineCallback> pUserCallback,
                bool isRealTime) -> void;

 protected:
    auto    findSubjectUsersLocked(StreamId_T streamId) const
              -> std::shared_ptr<IUsersManager>;

    auto    getMapItemLocked(StreamId_T streamId) const
              -> std::shared_ptr<IMyMap::IItem>;

    template <class ItemMapT>
    auto    getBufferLockedImp(
                StreamId_T streamId,
                UserId_T userId,
                ItemMapT const& rMap) const
              -> std::shared_ptr<typename ItemMapT::IStreamBufferT>;

    template <class ItemMapT>
    auto    getBufferLocked(
                StreamId_T streamId,
                UserId_T userId,
                ItemMapT const& rMap) const
              -> std::shared_ptr<typename ItemMapT::IStreamBufferT>;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:        // Instantiation
                struct CreationParams {
                    uint32_t    requestNo = 0;
                    uint32_t    frameNo = 0;
                    int32_t     repeatingType = 0;
                    RequestSensorIdInfo sensorIdInfo;
                    std::shared_ptr<void> pUserData;
                    bool        isReprocessFrame = false;
                    GroupFrameTypeT groupFrameType{GroupFrameTypeT::MAIN};
                    BatchInfoT  batchInfo;
                    std::weak_ptr<IPipelineCallback>
                                pPipelineCallback;
                    std::weak_ptr<IPipelineNodeCallback>
                                pNodeCallback;
                    std::weak_ptr<IPipelineFrameStreamBufferProvider>
                                pStreamBufferProvider;
                    std::weak_ptr<IPipelineFrameHalResultProcessor>
                                pHalResultProcessor;
                };
    static auto create(CreationParams const& arg) -> std::shared_ptr<ThisT>;
    explicit    PipelineBufferSetFrameControlImp(CreationParams const& arg);

    auto    onLastStrongRef(const void* id) -> void;

 public:    // Configuration.
    auto    setPipelineNodeConfig(
                std::shared_ptr<const NodeActorMapT> const& arg) -> int;

            struct ConfigureImageBuffer{
                std::shared_ptr<IImageStreamBuffer> pBuffer;
                std::shared_ptr<IImageStreamInfo>   pStreamInfo;
                std::shared_ptr<IUsersManager>      pUsersManager;
            };
    auto    configureBuffer(char who, ConfigureImageBuffer const& arg) -> void;

            struct ConfigureMetaBuffer{
                std::shared_ptr<IMetaStreamBuffer>  pBuffer;
                std::shared_ptr<IMetaStreamInfo>    pStreamInfo;
                std::shared_ptr<IUsersManager>      pUsersManager;
            };
    auto    configureBuffer(char who, ConfigureMetaBuffer const& arg) -> void;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPipelineBufferSetFrameControl Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Configuration.
    auto    startConfiguration() -> int override;
    auto    finishConfiguration() -> int override;

    auto    setPipelineDAG(std::shared_ptr<IPipelineDAG> arg) -> int override;

    auto    setStreamInfoSets(std::shared_ptr<StreamInfoSet>&& arg)
              -> void override;

    auto    setNodeIOStreams(NodeIOStreamsT&& arg) -> void override;
    auto    setNodeIOMaps(std::map<NodeId_T, IOMaps>&& arg) -> void override;

    auto    setTrackFrameResultParams(
                std::shared_ptr<TrackFrameResultParamsT const>const& arg)
              -> void override;

    auto    getTrackFrameResultParams() const
              -> std::shared_ptr<TrackFrameResultParamsT const> override;

    auto    setUnexpectedToAbort(bool enabled) -> void override {
                mIsUnexpectedToAbort = enabled;
            }

 public:    // Request (run-time change)
    auto    updateDispatch(NodeId_T from, NodeId_T to) -> void override;

    auto    getCountOfNodesDispatchedTo(NodeId_T id) const -> size_t override;

    auto    logDebugInfo(std::string&& str) -> void override;

 public:    // Operations.
    auto    abort() -> void override { mIsAborted = true; }

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IStreamBufferSet Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Operations.
    auto    applyPreRelease(UserId_T userId) -> void override;
    auto    applyRelease(UserId_T userId, bool isRealTime) -> void override;

    auto    markUserStatus(
                StreamId_T const streamId,
                UserId_T userId,
                uint32_t eStatus) -> uint32_t override;

 public:    // Operations.
    auto    getMetaBuffer(
                StreamId_T streamId,
                UserId_T userId) const
              -> std::shared_ptr<IMetaStreamBuffer> override;

    auto    getImageBuffer(
                StreamId_T streamId,
                UserId_T userId) const
              -> std::shared_ptr<IImageStreamBuffer> override;

    auto    detachHalStreamBuffer(
                const StreamId_T streamId,
                const UserId_T userId,
                std::shared_ptr<IImageStreamBuffer>* phalBuffer)
              -> int32_t override;

    auto    attachHalStreamBuffer(
                const StreamId_T streamId,
                const UserId_T userId,
                const std::shared_ptr<IImageStreamBuffer> phalBuffer)
              -> int32_t override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPipelineFrame Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Operations.
    auto    getMagicName() const -> char const* override {
                return IPipelineBufferSetFrameControl::magicName();
            }
    auto    getMagicInstance() const -> void* override {
                return const_cast<void*>(static_cast<const void*>(this));
            }
 public:
    auto    getUserData() const -> std::shared_ptr<void> {
              return mUserData;
            }

 public:    // Attributes.
    auto    getFrameNo() const -> uint32_t override { return mFrameNo; }
    auto    getRequestNo() const -> uint32_t override { return mRequestNo; }
    auto    getRepeatingType() const -> int32_t override {
                return mRepeatingType;
            }

    auto    isReprocessFrame() const -> bool override {
                return mIsReprocessFrame;
            }

    auto    getGroupFrameType() const -> GroupFrameTypeT override {
                return mGroupFrameType;
            }

    auto    getBatchInfo() const -> BatchInfoT override { return mBatchInfo; }

    auto    tryGetPipelineNode(NodeId_T nodeId) const
              -> std::shared_ptr<IPipelineNode> override;

    auto    getPipelineDAG() const -> IPipelineDAG const& override;

    auto    getStreamInfoSets() const
              -> std::shared_ptr<const StreamInfoSet> override;

    auto    queryNodeIOMaps(
                NodeId_T nodeId,
                IOMaps* iomaps) const
              -> int override;

    auto    queryNodeIOStreams(
                NodeId_T nodeId,
                StreamIdSets* in,
                StreamIdSets* out) const
              -> int override;

    auto    getStreamBufferSet() const -> IStreamBufferSet& override;

    auto    getPipelineNodeCallback() const
              -> std::shared_ptr<IPipelineNodeCallback> override;

    auto    isAborted() const -> bool override { return mIsAborted.load(); }
    auto    isUnexpectedToAbort() const -> bool override {
                return mIsUnexpectedToAbort;
            }

    auto    setTimestamps(
                std::vector<Timestamp>const& timestamps,
                int32_t sensorId,
                char const* callerName)
              -> int override;
    auto    getTimestamps(int32_t sensorId = -1) const
              -> std::vector<Timestamp> override;

    auto    setActiveSensorID(int32_t sensorId) -> int override;
    auto    getActiveSensorID() const -> int32_t override {
              return mActivePhysicalID;
            }
    auto    getReqSensorIdInfo() const -> RequestSensorIdInfo override {
              return mReqSensorIdInfo;
            }

 public:    // Operations.
    auto    attachListener(
                std::weak_ptr<IPipelineFrameListener>const& pListener,
                void* pCookie)
              -> int override;

    auto    dumpState(
                IPrinter* printer,
                const std::vector<std::string>& options) const
              -> void override;
};


/******************************************************************************
 *
 ******************************************************************************/
};  // namespace NSPipelineBufferSetFrameControlImp
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
#endif  // PIPELINE_PIPELINE_PIPELINEBUFFERSETFRAMECONTROLIMP_H_

