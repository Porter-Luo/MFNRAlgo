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
#ifndef PIPELINE_HWNODE_P1_TEST_P1NODEUT_H_
#define PIPELINE_HWNODE_P1_TEST_P1NODEUT_H_

#include <cerrno>
#include <cinttypes>
#include <cstddef>
#include <cstring>
#include <cctype>
#include <algorithm>
#include <iterator>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>
#include <iostream>

#include "gtest/gtest.h"
#include "P1NodeImp.h"
#include "P1NodesBuilderImp.h"
#include "mtkcam-android/policy/Types.h"
#include "mtkcam-android/utils/LogicalCam/IHalLogicalDeviceList.h"
#include "mtkcam-android/utils/metastore/IMetadataProvider.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/ICamCoordinator.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/pipeline/hwnode/IP1NodesBuilder.h"
#include "mtkcam-interfaces/pipeline/hwnode/P1Node.h"
#include "mtkcam-interfaces/pipeline/hwnode/StreamId.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"
#include "mtkcam-interfaces/pipeline/utils/stream/Factory.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h"
#include "../../../../utils/hw/poweronoffcontroller/Hal3AListener.h"

#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "MtkCam/P1NodeUT"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {
namespace test {

class P1NodeUT : public ::testing::Test {
 protected:
  using IPipelineFrame = pipeline::IPipelineFrame;
  using IPipelineNode = pipeline::IPipelineNode;

 private:
  struct FrameRequestNo {
    std::uint32_t frameNo = 0;
    std::uint32_t requestNo = 0;
  };

  class PipelineFrame : public IPipelineFrame,
      public IStreamBufferSet {
   public:
    explicit PipelineFrame(std::uint32_t frameNo, std::uint32_t requestNo,
        std::uint32_t sensorId, const char* userName, NodeId_T nodeId,
        const IP1NodesBuilder::StreamInfos& infos,
        const std::unordered_map<StreamId_T, MRect>& cropMap)
      : mFrameNo(frameNo), mRequestNo(requestNo), mSensorId(sensorId) {
      // image
      mIOMaps.image.resize(1);
      auto addToImageStreamBufferMap = [this, userName, nodeId](
          const std::shared_ptr<IImageStreamInfo>& info) {
        auto& bufPlanes = info->getBufPlanes();
        constexpr auto defaultUsage = (mcam::eBUFFER_USAGE_HW_CAMERA_READ
            | mcam::eBUFFER_USAGE_SW_READ_OFTEN
            | mcam::eBUFFER_USAGE_HW_CAMERA_WRITE
            | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);
        mcam::IImageBufferAllocator::ImgParam param(info->getImgFormat(),
            info->getImgSize(), info->getUsageForAllocator() | defaultUsage);
        param.secType = info->getSecureInfo().type;
        constexpr auto bufPlanesSize = sizeof(bufPlanes.planes)
          / sizeof(*bufPlanes.planes);
        static_assert(bufPlanesSize
            == sizeof(param.strideInByte) / sizeof(param.strideInByte[0])
            && bufPlanesSize
            == sizeof(param.bufSizeInByte) / sizeof(param.bufSizeInByte[0]));
        for (std::size_t i = 0; i < bufPlanesSize; ++i) {
          param.strideInByte[i] = bufPlanes.planes[i].rowStrideInBytes;
          param.bufSizeInByte[i] = bufPlanes.planes[i].sizeInBytes;
        }
        mIOMaps.image.front().out.insert(info->getStreamId());
        mpStreamInfoSet->image.emplace(info->getStreamId(), info);
        auto pUsersManager = Utils::makeUsersManager({info->getStreamName(),
          info->getStreamId()});
        IUsersManager::User user = {
          .mUserId = nodeId,
          .mUsage = info->getUsageForAllocator(),
          .mCategory = IUsersManager::Category::PRODUCER
        };
        pUsersManager->addUser(user);
        pUsersManager->finishUserSetup();
        return mImageStreamBufferMap.emplace(info->getStreamId(),
            Utils::makeHalImageStreamBuffer({
              .pStreamInfo = info,
              .pImageBufferHeap = mcam::IImageBufferHeapFactory::create(
                  userName, info->getStreamName(), param, true),
              .pUsersManager = std::move(pUsersManager)
            }));
      };
      if (auto& streamInfo = infos.pHalImage_P1_MainYuv) {
        addToImageStreamBufferMap(streamInfo);
      }
      for (auto& [port, streamInfo] : infos.HalImage_P1_Yuv) {
        addToImageStreamBufferMap(streamInfo);
      }
      if (auto& streamInfo = infos.pHalImage_P1_STT) {
        addToImageStreamBufferMap(streamInfo);
      }
      if (auto& streamInfo = infos.pHalImage_P1_ME) {
        addToImageStreamBufferMap(streamInfo);
      }
      if (auto& streamInfo = infos.pHalImage_P1_FD) {
        addToImageStreamBufferMap(streamInfo);
      }
      if (auto& streamInfo = infos.pHalImage_P1_DEPTH) {
        addToImageStreamBufferMap(streamInfo);
      }
      for (auto& streamInfo : infos.pHalImage_P1_FullRaw) {
        addToImageStreamBufferMap(streamInfo);
      }

      // meta
      mIOMaps.meta.resize(1);
      auto addToMetaStreamBufferMap = [this](
          const std::shared_ptr<IMetaStreamInfo>& info) {
        mpStreamInfoSet->meta.emplace(info->getStreamId(), info);
        return mMetaStreamBufferMap.emplace(info->getStreamId(),
            Utils::makeHalMetaStreamBuffer({info}));
      };
      for (auto& streamInfo : infos.pvAppMeta_Control) {
        addToMetaStreamBufferMap(streamInfo);
        mIOMaps.meta.front().in.insert(streamInfo->getStreamId());
      }
      if (auto& streamInfo = infos.pHalMeta_Control) {
        auto& pStreamBuffer =
            addToMetaStreamBufferMap(streamInfo).first->second;
        // update crop region
        IMetadata::IEntry entry(MTK_P1NODE_CONTROL_SENSOR_CROP_REGION);
        auto pMetadata = pStreamBuffer->tryWriteLock(userName);
        if (pMetadata != nullptr) {
          MSize defaultImgoSize = infos.imgoDefaultRequest.imageSize;
          for (auto streamId : mIOMaps.image.front().out) {
            entry.push_back(streamId, Type2Type<MINT64>{});
            if (auto it = cropMap.find(streamId); it != cropMap.end()) {
              auto& rect = it->second;
              pushEntry<MINT64>(entry, rect.p.x, rect.p.y, rect.s.w, rect.s.h);
            } else {
              pushEntry<MINT64>(entry, 0, 0,
                  defaultImgoSize.w, defaultImgoSize.h);
            }
          }
          updateMetadata(*pMetadata, entry);
          //
          IMetadata::IEntry entry1(MTK_P1NODE_SUBMIT_SENSOR_LIST);
          entry1.push_back(mSensorId, Type2Type<MINT32>{});
          updateMetadata(*pMetadata, entry1);
          pStreamBuffer->unlock(userName, pMetadata);
        } else {
          MY_LOGE("pMetadata == nullptr");
        }
        mIOMaps.meta.front().in.insert(streamInfo->getStreamId());
      }
      if (auto& streamInfo = infos.pAppMeta_DynamicP1) {
        addToMetaStreamBufferMap(streamInfo);
        mIOMaps.meta.front().out.insert(streamInfo->getStreamId());
      }
      if (auto& streamInfo = infos.pHalMeta_DynamicP1) {
        addToMetaStreamBufferMap(streamInfo);
        mIOMaps.meta.front().out.insert(streamInfo->getStreamId());
      }
    }

    ~PipelineFrame() {
      if (mFrameNo % 10 == 0)
        std::cout << "\t[TestRequest] F:" << mFrameNo
                  << " R:" << mRequestNo << " ---" << std::endl;
      MY_LOGD("+ F:%" PRIu32 " R:%" PRIu32, mFrameNo, mRequestNo);
      for (auto& [streamId, pStreamBuffer] : mImageStreamBufferMap) {
        MY_LOGD("StreamId:%zu use_count:%ld", static_cast<std::size_t>(streamId)
            , pStreamBuffer.use_count());
        auto pBufferHeap = pStreamBuffer->tryReadLock("P1NodeUT");
        MY_LOGD("ImageBufferHeap use_count:%ld", pBufferHeap.use_count());
        pStreamBuffer->unlock("P1NodeUT", pBufferHeap);
      }
      MY_LOGD("-");
    }

    // IStreamBufferSet interface
    std::uint32_t markUserStatus(StreamId_T, UserId_T, std::uint32_t) override {
      return 0;
    }
    void applyPreRelease(UserId_T) override {
    }
    void applyRelease(UserId_T, bool) override {
    }
    std::shared_ptr<IImageStreamBuffer> getImageBuffer(StreamId_T streamId,
        UserId_T) const override {
      return mImageStreamBufferMap.at(streamId);
    }
    std::shared_ptr<IMetaStreamBuffer> getMetaBuffer(StreamId_T streamId,
        UserId_T) const override {
      return mMetaStreamBufferMap.at(streamId);
    }

    std::int32_t detachHalStreamBuffer(const StreamId_T, const UserId_T,
        std::shared_ptr<IImageStreamBuffer>*) override {
      return 0;
    }

    std::int32_t attachHalStreamBuffer(const StreamId_T, const UserId_T,
        const std::shared_ptr<IImageStreamBuffer>) override {
      return 0;
    }



    // IPipelineFrame interface
    const char* getMagicName() const override {
      return "P1NodeUT::PipelineFrame";
    }
    void* getMagicInstance() const override {
      return nullptr;
    }
    std::shared_ptr<void> getUserData() const {
      return {};
    }
    std::uint32_t getFrameNo() const override {
      return mFrameNo;
    }
    std::uint32_t getRequestNo() const override {
      return mRequestNo;
    }
    bool isReprocessFrame() const override {
      return false;
    }
    RequestSensorIdInfo getReqSensorIdInfo() const override {
      return {};
    }
    GroupFrameTypeT getGroupFrameType() const override {
      return {};
    }
    BatchInfoT getBatchInfo() const override {
      return {};
    }
    std::shared_ptr<IPipelineNode> tryGetPipelineNode(NodeId_T) const
      override {
      return {};
    }
    const IPipelineDAG& getPipelineDAG() const override {
      return *mpDAG;
    }
    std::shared_ptr<const StreamInfoSet> getStreamInfoSets() const override {
      return mpStreamInfoSet;
    }
    int queryNodeIOMaps(NodeId_T, IOMaps* pIOMaps) const override {
      if (pIOMaps == nullptr) {
        return -1;
      }
      *pIOMaps = mIOMaps;
      return 0;
    }
    int queryNodeIOStreams(NodeId_T, StreamIdSets*, StreamIdSets*) const
      override {
      return 0;
    }
    IStreamBufferSet& getStreamBufferSet() const override {
      return const_cast<PipelineFrame&>(*this);
    }
    std::shared_ptr<IPipelineNodeCallback> getPipelineNodeCallback() const
      override {
      return {};
    }
    bool isAborted() const override {
      return false;
    }
    bool isUnexpectedToAbort() const override {
      return false;
    }
    std::vector<Timestamp> getTimestamps(std::int32_t) const override {
      return {};
    }
    int setTimestamps(const std::vector<Timestamp>&, std::int32_t, const char*)
      override {
      return 0;
    }
    std::int32_t getActiveSensorID() const override {
      return 0;
    }
    int setActiveSensorID(std::int32_t) override {
      return 0;
    }
    int attachListener(const std::weak_ptr<IPipelineFrameListener>&, void*)
      override {
      return 0;
    }
    void dumpState(IPrinter*, const std::vector<std::string>&) const override {
    }

   private:
    std::shared_ptr<IPipelineDAG> mpDAG = IPipelineDAG::create();
    std::uint32_t mFrameNo;
    std::uint32_t mRequestNo;
    std::uint32_t mSensorId;
    std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamBuffer>>
        mImageStreamBufferMap;
    std::unordered_map<StreamId_T, std::shared_ptr<IMetaStreamBuffer>>
        mMetaStreamBufferMap;
    IOMaps mIOMaps;
    std::shared_ptr<StreamInfoSet> mpStreamInfoSet =
        std::make_shared<StreamInfoSet>();
  };

  class SensorHandle {
   public:
    SensorHandle() = default;
    SensorHandle(const SensorHandle&) = delete;
    SensorHandle& operator=(const SensorHandle&) = delete;
    ~SensorHandle() {
      closeImpl();
    }
    template <typename T>
    void open(const T& sensorIds) {
      if (isOpen) {
        return;
      }
      setSensorIds(sensorIds);
      isOpen = true;
      openImpl();
    }
    void close() {
      closeImpl();
    }

   private:
    template <typename T>
    std::enable_if_t<
      std::is_constructible_v<
        std::uint32_t,
          decltype(std::begin(std::declval<T&>()),
                   *std::end(std::declval<T&>()))>>
    setSensorIds(const T& sensorIds) {
      mvSensor.reserve(std::size(sensorIds));
      for (auto sensorId : sensorIds) {
        mvSensor.emplace_back(sensorId, nullptr, nullptr);
      }
    }
    void openImpl() {
      auto pHalSensorList = IHalSensorList::get();
      if (pHalSensorList == nullptr) {
        return;
      }
      auto sensor_amount = pHalSensorList->searchSensors();
      ASSERT_GT(sensor_amount, 0);
      if (sensor_amount < mvSensor.size()) {
        return;
      }
      auto pLogicalDeviceList = MAKE_HalLogicalDeviceList();
      pLogicalDeviceList->searchDevices();
      for (auto& [sensorId, pSensor, pListener] : mvSensor) {
        pSensor.reset(
            pHalSensorList->createSensor(P1NodeUT::mUser, 1, &sensorId));
        if (pSensor == nullptr) {
          MY_LOGE("pSensor == nullptr");
          continue;
        }
        pListener = std::make_unique<Hal3AListener>(sensorId, mUser);
        if (pListener == nullptr) {
          MY_LOGE("pListener == nullptr");
          continue;
        }
        pSensor->powerOn(P1NodeUT::mUser, 1, &sensorId);
        pListener->init();
        pListener->notifyPowerOn();
      }
    }
    void closeImpl() {
      for (auto& [sensorId, pSensor, pListener] : mvSensor) {
        if (pListener != nullptr) {
          pListener->notifyPowerOff();
        }
        if (pSensor != nullptr) {
          pSensor->powerOff(P1NodeUT::mUser, 1, &sensorId);
        }
      }
      mvSensor.clear();
      isOpen = false;
    }
    struct SensorDeleter {
      void operator()(IHalSensor* pSensor) const {
        pSensor->destroyInstance(P1NodeUT::mUser);
      }
    };
    std::vector<std::tuple<std::uint32_t,
                           std::unique_ptr<IHalSensor, SensorDeleter>,
                           std::unique_ptr<IPowerOnOffListener>>> mvSensor;
    bool isOpen = false;
  };

 protected:
  void start() {
    // Before use mSensorList, update sensor list.
    constructLogicalDevices();

    MY_LOGD("enableSecure:%d", mSecType != SecType::mem_normal);
    {
      std::sort(mSensorList.begin(), mSensorList.end());
      auto last = std::unique(mSensorList.begin(), mSensorList.end());
      mSensorList.erase(last, mSensorList.end());
    }

    checkSensorValidation();

    if (mbSkipTest == true) {
      return;
    }

    MY_LOGD("openSensor +");
    openSensor(mSensorList);
    MY_LOGD("openSensor -");
    // P1NodesBuilder setGroupSetting
    {
      auto pGroupSetting = std::make_shared<IP1NodesBuilder::GroupSetting>();
      // for createCameraInfoMap
      std::vector<std::int32_t> vSensorId(mSensorList.begin(),
          mSensorList.end());
      MY_LOGD("createCameraInfoMap +");
      pGroupSetting->phyCameraInfos =
        createCameraInfoMap(vSensorId, mDeviceIdMap);
      setupAppMeta(pGroupSetting->appMeta);
      MY_LOGD("createCameraInfoMap -");
      ASSERT_TRUE(!pGroupSetting->phyCameraInfos.empty());
      MY_LOGD("mpP1NodesBuilder->setGroupSetting +");
      mpP1NodesBuilder->setGroupSetting(pGroupSetting);
      MY_LOGD("mpP1NodesBuilder->setGroupSetting -");
    }
    // P1NodesBuilder setSetting
    for (auto sensorId : mSensorList) {
      auto sensorParams = createSensorParams(sensorId);
      auto pPhysicalCamSetting =
        std::make_shared<IP1NodesBuilder::PhysicalCamSetting>();
      pPhysicalCamSetting->sensorParams = sensorParams;
      setupHalMeta(pPhysicalCamSetting->halMeta);
      // secure
      pPhysicalCamSetting->secType = mSecType;
      auto pStreamInfos = std::make_shared<IP1NodesBuilder::StreamInfos>();
      setupStreamInfos(sensorId, sensorParams, *pStreamInfos);
      MY_LOGD("mpP1NodesBuilder->setSetting() +");
      mpP1NodesBuilder->setSetting(sensorId, pPhysicalCamSetting, pStreamInfos);
      MY_LOGD("mpP1NodesBuilder->setSetting() -");
      mStreamInfosMap.emplace(sensorId, std::move(pStreamInfos));
    }
    // P1NodesBuilder build
    MY_LOGD("mpP1NodesBuilder->build() +");
    auto sensorMap = mpP1NodesBuilder->build();
    MY_LOGD("mpP1NodesBuilder->build() -");
    MY_LOGD("sensorMap size:%zu", sensorMap.size());
    // P1Node init and config
    for (auto& [sensorId, pResult] : sensorMap) {
      auto& pP1Node = pResult->pP1Node;
      if (pP1Node == nullptr) {
        MY_LOGE("pP1Node == nullptr");
        continue;
      }
      pP1Node->init(pResult->initParams);
      pP1Node->config(pResult->configParams);
      mP1NodeMap.emplace(sensorId, std::move(pP1Node));
      mFrameNoMap.try_emplace(sensorId);
    }
    setStreamCropMapFromPortCropMap();
  }

  const bool& isSkipTest() {
    return mbSkipTest;
  }

  void checkSensorValidation() {
    mbSkipTest = false;
    if (mSensorList.size() == 0) {
      std::cout << "\t<WARNING> mSensorList size is 0, ";
      std::cout << "please check sensorParams." << std::endl;
      mbSkipTest = true;
    }
    for (auto& sensorId : mSensorList) {
      auto res = mDeviceIdMap.find(sensorId);
      if (res == mDeviceIdMap.end()) {
        std::cout << "\t<WARNING> sensorId #" << sensorId <<
          " can't find matching deviceId, ";
        std::cout << "please check sensor supported." << std::endl;
        mbSkipTest = true;
      }
    }
  }

  void stop() {
    // P1Node flush and uninit
    for (auto& [sensorId, pP1Node] : mP1NodeMap) {
      pP1Node->flush();
      pP1Node->uninit();
    }
  }

  template <typename T>
  void openSensor(const T& sensorIds) {
    mSensor.open(sensorIds);
  }

  void closeSensor() {
    mSensor.close();
  }

  void constructLogicalDevices() {
    auto pLogicalDeviceList = MAKE_HalLogicalDeviceList();
    if (pLogicalDeviceList == nullptr) {
      return;
    }

    NSCam::Utils::Properties::property_set(
        "vendor.debug.camera.logicalcam.enable_map", "0");
    auto deviceNum = pLogicalDeviceList->searchDevices();
    auto pProvider = NSCam::ILogicalCamInfoProvider::getInstance();
    if (pProvider == nullptr) {
      return;
    }
    pProvider->reset();

    for (size_t instanceId = 0; instanceId < deviceNum; ++instanceId) {
      NSCam::LogicalCamInfo_T info;
      info.deviceName = std::to_string(instanceId);

      auto driverName = pLogicalDeviceList->queryDriverName(instanceId);
      if (driverName) {
        info.driverName = driverName;
      }

      auto physicSensorIDs = pLogicalDeviceList->getSensorId(instanceId);
      for (auto phyID : physicSensorIDs) {
        info.subIDNames.push_back(std::to_string(phyID));
      }

      pProvider->addDeviceInfo(instanceId, info);

      // TODO(MTK30495): Filter secure cam.
      if (physicSensorIDs.size()  == 1) {
        mDeviceIdMap.insert(std::make_pair(physicSensorIDs[0], instanceId));
      }
    }
  }

  const auto& getP1NodeMap() const {
    return mP1NodeMap;
  }

  std::shared_ptr<pipeline::IPipelineFrame> createPipelineFrame(
      std::uint32_t sensorId) {
    auto& frameRequestNo = mFrameNoMap.at(sensorId);
    return std::make_shared<PipelineFrame>(
        frameRequestNo.frameNo++,
        frameRequestNo.requestNo++,
        sensorId,
        mUser,
        mP1NodeMap.at(sensorId)->getNodeId(),
        *mStreamInfosMap.at(sensorId),
        mStreamCropMap.at(sensorId));
  }

  void setSensorList(const std::vector<std::uint32_t>& list) {
    mSensorList = list;
  }

  auto getSensorList() {
    return mSensorList;
  }

  void setSecType(SecType secType) {
    mSecType = secType;
  }

  auto getSecType() {
    return mSecType;
  }

  void setScenario(std::uint32_t scenario) {
    mScenario = scenario;
  }

 private:
  template <typename T, std::size_t I = 0>
  static bool tryGetMetadata(const IMetadata& metadata, std::uint32_t tag,
      T& val) {
    auto entry = metadata.entryFor(tag);
    if (I < entry.count()) {
      val = entry.itemAt(I, Type2Type<T>{});
      return true;
    } else {
      return false;
    }
  }

  static void updateMetadata(IMetadata& metadata,
      const IMetadata::IEntry& entry) {
    metadata.update(entry.tag(), entry);
  }

  template <typename T, typename... Args>
  static void pushEntry(IMetadata::IEntry& entry, T val, Args... vals) {
    entry.push_back(val, Type2Type<T>{});
    (..., entry.push_back(vals, Type2Type<T>{}));
  }

  template <typename T, typename... Args>
  static void setMetadata(IMetadata& metadata, std::uint32_t tag, T val,
      Args... vals) {
    IMetadata::IEntry entry(tag);
    pushEntry<T>(entry, val, vals...);
    metadata.update(tag, entry);
  }

  static void setupAppMeta(IMetadata& meta) {
    setMetadata<MINT32>(meta, MTK_CONTROL_AE_TARGET_FPS_RANGE, 5, 30);
    setMetadata<MINT32>(meta, MTK_CONTROL_AWB_MODE, 0);
  }

  static void setupHalMeta(IMetadata& meta) {
    setMetadata<MINT32>(meta, MTK_3A_ISP_FUS_NUM, 0);
    setMetadata<MINT32>(meta, MTK_3A_FEATURE_AE_TARGET_MODE, 0);

    // Add CamsysConfigParams in hal meta
    using NSCam::camsys::camcoordinator::CamsysConfigParams;
    CamsysConfigParams camsysCfg = {
      .featureId = CamsysConfigParams::NORMAL,
      .feature = CamsysConfigParams::Normal()
    };
    IMetadata::Memory cfg;
    cfg.resize(sizeof(CamsysConfigParams));
    memcpy(cfg.editArray(),
      reinterpret_cast<const MUINT8*>(&camsysCfg),
      sizeof(camsysCfg));
    IMetadata::IEntry entry(MTK_P1NODE_CAM_SCEN);
    entry.push_back(cfg, Type2Type<IMetadata::Memory>());
    meta.update(MTK_P1NODE_CAM_SCEN, entry);
  }

  // ref from mtkcam-android/main/standalone_isp/NativeDev/NativeDeviceBase.cpp
  //   #createCameraInfo
  static NSCam::CameraInfoMapT createCameraInfoMap(
      const std::vector<std::int32_t>& SensorIdSet,
      const std::unordered_map<std::size_t, std::uint32_t>& deviceIdMap) {
    NSCam::CameraInfoMapT cameraMap;
    for (auto sensorId : SensorIdSet) {
      auto deviceIdx = deviceIdMap.find(sensorId);
      auto pMetadataProvider =
        IMetadataProvider::create(deviceIdx->second);
      NSMetadataProviderManager::add(deviceIdx->second, pMetadataProvider);
      if (pMetadataProvider == nullptr) {
        MY_LOGE("pMetadataProvider == nullptr");
        continue;
      }
      const IMetadata& rStaticMetadata =
        pMetadataProvider->getMtkStaticCharacteristics();
      NSCam::MRect activeArray;
      NSCam::CameraInfo info;
      float focalLengh;
      MINT32 orientation;

      if (!pCamsysSensorInfoHelper->getSensorRawFmtType(
            sensorId, info.sensorRawType)) {
        info.sensorRawType = NSCam::SENSOR_RAW_FMT_NONE;
      }

      if (tryGetMetadata(rStaticMetadata,
            MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION,
            activeArray)) {
        info.activeArray[0] = activeArray.p.x;
        info.activeArray[1] = activeArray.p.y;
        info.activeArray[2] = activeArray.s.w;
        info.activeArray[3] = activeArray.s.h;
        MY_LOGD("sensor AA : (%d, %d), (%dx%d)", info.activeArray[0],
            info.activeArray[1], info.activeArray[2], info.activeArray[3]);
      } else {
        MY_LOGE(
            "sensor:%d, no static info: MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION",
            sensorId);
        continue;
      }

      if (tryGetMetadata(rStaticMetadata,
            MTK_LENS_INFO_AVAILABLE_FOCAL_LENGTHS,
            focalLengh)) {
        info.focalLength = focalLengh;
      } else {
        MY_LOGE(
            "sensor:%d, no static info: MTK_LENS_INFO_AVAILABLE_FOCAL_LENGTHS",
            sensorId);
        continue;
      }

      if (!tryGetMetadata(rStaticMetadata, MTK_SENSOR_INFO_FACING,
            info.sensorFacing)) {
        MY_LOGE("sensor:%d, no static info: MTK_SENSOR_INFO_FACING",
            sensorId);
        continue;
      }
      MY_LOGD("sensor facing : %d", info.sensorFacing);

      if (tryGetMetadata(rStaticMetadata, MTK_SENSOR_INFO_ORIENTATION,
            orientation)) {
        info.sensorTransform =
          orientation == 90 ? NSCam::eTransform_ROT_90 :
          orientation == 180 ? NSCam::eTransform_ROT_180 :
          orientation == 270 ? NSCam::eTransform_ROT_270 :
          NSCam::eTransform_None;
      } else {
        MY_LOGE("sensor:%d, no static info: MTK_SENSOR_INFO_ORIENTATION",
            sensorId);
        continue;
      }

      // get sensor physical size
      IMetadata::IEntry entry =
        rStaticMetadata.entryFor(MTK_SENSOR_INFO_PHYSICAL_SIZE);
      if (entry.count() == 2) {
        info.sensorPhysicalSize[0] = entry.itemAt(0,
            NSCam::Type2Type<MFLOAT>());
        info.sensorPhysicalSize[1] = entry.itemAt(1,
            NSCam::Type2Type<MFLOAT>());
      } else {
        MY_LOGW("sensor:%d, MTK_SENSOR_INFO_PHYSICAL_SIZE size not eq to 2.",
            sensorId);
      }

      cameraMap.emplace(sensorId, info);
    }
    return cameraMap;
  }

  static constexpr std::int32_t evaluateDeviceRawBitDepth() {
    return 10;
  }

  P1Node::SensorParams createSensorParams(std::uint32_t sensorId) {
    std::uint32_t scenario = mScenario;
    MSize sensorSize;
    if (!pCamsysSensorInfoHelper->getSensorSize(
        sensorId, scenario, sensorSize)) {
      MY_LOGE("getSensorSize fail");
    }
    MY_LOGD("Sensor size:%dx%d", sensorSize.w, sensorSize.h);
    std::int32_t fps;
    if (!pCamsysSensorInfoHelper->getSensorFps(sensorId, scenario, fps)) {
      MY_LOGE("getFps fail");
    }
    MY_LOGD("fps:%zu", static_cast<std::size_t>(fps));
    return P1Node::SensorParams(scenario, sensorSize, fps, 0);
  }

  // ref from mtkcam-android/main/hal/core/device/3.x/policy/
  //   FeatureSettingPolicy_Streaming.cpp#getStreamingBufPlanes
  static BufPlanes createStreamingBufPlanes(const MSize imageSize,
      const std::int32_t imageFormat) {
    constexpr std::size_t STRIDE_PIX_ALIGH = 64;

    auto strideByteAlignByDepth = [](std::size_t bpp, std::size_t align = 64)
      -> std::size_t {
      return ((bpp * align) >> 3);
    };

    BufPlanes bufPlanes;
    std::size_t planeCount = NSCam::Utils::Format::queryPlaneCount(imageFormat);
    bufPlanes.count = planeCount;
    for (std::size_t i = 0; i < planeCount; i++) {
      std::size_t planeWidth =
        NSCam::Utils::Format::queryPlaneWidthInPixels(
            imageFormat, i, imageSize.w);
      std::size_t planeHeight =
        NSCam::Utils::Format::queryPlaneHeightInPixels(
            imageFormat, i, imageSize.h);
      std::size_t planeBpp = NSCam::Utils::Format::queryPlaneBitsPerPixel(
          imageFormat, i);
      auto getImageBpp = [](const std::int32_t format) -> std::size_t {
        /* should be Utils::Format::queryImageBitsPerPixel(imageFormat);
           but currently eImgFmt_MTK_YUV_P010 return 15,
           eImgFmt_MTK_YUV_P012 return 18...
         */
        switch (format) {
          case eImgFmt_MTK_YUV_P010:
            return evaluateDeviceRawBitDepth();
          case eImgFmt_MTK_YUV_P012:
            return 12;
        }
        MY_LOGE("streaming not support format(0x%x|%s) coversion."
            "need check queryImageBitsPerPixel return => %d okay??",
            format, NSCam::Utils::Format::queryImageFormatName(format).c_str(),
            NSCam::Utils::Format::queryImageBitsPerPixel(format));
        return NSCam::Utils::Format::queryImageBitsPerPixel(format);
      };
      std::size_t imgBpp = getImageBpp(imageFormat);
      std::size_t numChannel = planeBpp / imgBpp;
      std::size_t strideWidth = planeWidth * numChannel;
      std::size_t strideAlign = strideByteAlignByDepth(imgBpp,
          STRIDE_PIX_ALIGH);
      std::size_t rowStride = (strideWidth * imgBpp + (8 * strideAlign - 1)) /
        (8 * strideAlign) * strideAlign;
      bufPlanes.planes[i] = {
        .sizeInBytes = planeHeight * rowStride,
        .rowStrideInBytes = rowStride,
      };
      MY_LOGD("image(%dx%d),format(0x%x|%s),plane(%zu)"
          "[%zu](%zux%zu:%zu-bpp){([%zu]%zux%zu:%zu-b)size:%zu stride:%zu}",
          imageSize.w, imageSize.h, imageFormat,
          NSCam::Utils::Format::queryImageFormatName(imageFormat).c_str(),
          bufPlanes.count, i, planeWidth, planeHeight, planeBpp,
          numChannel, strideWidth, planeHeight, imgBpp,
          bufPlanes.planes[i].sizeInBytes,
          bufPlanes.planes[i].rowStrideInBytes);
    }
    return bufPlanes;
  }

  static void setFromProperties(const char* propStr, std::int32_t& imageFormat,
      MSize& imageSize) {
    char buffer[256]{};
    NSCam::Utils::Properties::property_get(propStr, buffer, "");
    buffer[sizeof(buffer) - 1] = '\0';
    if (buffer[0] == '\0') {
      return;
    }
    MY_LOGD("start parsing %s : %s", propStr, buffer);
    static constexpr char argStr[] = "--";
    static constexpr char formatStr[] = "format";
    static constexpr char sizeStr[] = "size";
    auto nextNonWhitespaceStr = [](const char* str) {
      while (*str != '\0' && std::isspace(static_cast<unsigned char>(*str))) {
        ++str;
      }
      return str;
    };
    auto extractNumber = [&](const char* str, auto& value)
                            -> const char* {
      char* endPtr;
      errno = 0;
      auto temp = std::strtoll(nextNonWhitespaceStr(str), &endPtr, 0);
      if (errno != ERANGE && temp <=
          std::numeric_limits<
            std::remove_reference_t<decltype(value)>>::max()) {
        value = temp;
        return endPtr;
      } else {
        MY_LOGE("Range error occurred.");
        return nullptr;
      }
    };
    const char* curr = buffer;
    while (curr = nextNonWhitespaceStr(curr), *curr != '\0') {
      if (std::strncmp(curr, argStr, sizeof(argStr) - 1) == 0) {
        curr += sizeof(argStr) - 1;
        if (std::strncmp(curr, formatStr, sizeof(formatStr) - 1) == 0) {
          curr += sizeof(formatStr) - 1;
          curr = extractNumber(curr, imageFormat);
          if (curr == nullptr) {
            return;
          }
          MY_LOGD("set %s imageFormat:%d(%#X)", propStr, imageFormat,
              imageFormat);
        } else if (std::strncmp(curr, sizeStr, sizeof(sizeStr) - 1) == 0) {
          curr += sizeof(sizeStr) - 1;
          MSize s;
          curr = extractNumber(curr, s.w);
          if (curr == nullptr) {
            return;
          }
          curr = extractNumber(curr, s.h);
          if (curr == nullptr) {
            return;
          }
          imageSize = s;
          MY_LOGD("set %s imageSize:%dx%d", propStr, imageSize.w, imageSize.h);
        } else {
          MY_LOGE("parse properties failed: %s", curr);
          return;
        }
      } else {
        MY_LOGE("parse properties failed: %s", curr);
        return;
      }
    }
  }

  static policy::P1HwSetting createP1DMASetting_Streaming(
      std::uint32_t sensorId) {
    using camsys::p1dma::YUV_R1;
    using camsys::p1dma::YUV_R2;
    using camsys::p1dma::YUV_R3;
    using camsys::p1dma::YUV_R4;
    using camsys::p1dma::ME;
    using policy::P1PortInfo;
    using utility::DmaFormatType;

    policy::P1HwSetting setting;
    // main YUV
    P1PortInfo mainYuvInfo(StreamIdUtils::getP1HalStreamId(sensorId, YUV_R1));
    if (!pCamsysSensorInfoHelper->getDmaPortFormat(
        YUV_R1, evaluateDeviceRawBitDepth(),
        DmaFormatType::YUV, mainYuvInfo.imageFmt)) {
      MY_LOGE("wrong params about yuv_r1");
    }
    // TODO(Dan): how to get main yuv size
    mainYuvInfo.imageSize = MSize(1920, 1424);
    setFromProperties("vendor.debug.p1.ut.yuv_r1",
        mainYuvInfo.imageFmt, mainYuvInfo.imageSize);
    mainYuvInfo.planeInfo = createStreamingBufPlanes(mainYuvInfo.imageSize,
        mainYuvInfo.imageFmt);
    mainYuvInfo.bundledId = mainYuvInfo.streamId;
    setting.mainYuv = mainYuvInfo;

    // sub YUV
    P1PortInfo subYuvInfo(StreamIdUtils::getP1HalStreamId(sensorId, YUV_R2));
    auto getF1Format = []() -> std::int32_t {
      constexpr std::int32_t f1BitDepth = 12;
      switch (f1BitDepth) {
       case 10:
        return eImgFmt_MTK_YUV_P010;
       case 12:
        return eImgFmt_MTK_YUV_P012;
       default:
        MY_LOGE("Bit depth(%d) not supported, force set f1Format=format(0x%x)",
                f1BitDepth, eImgFmt_MTK_YUV_P010);
        return eImgFmt_MTK_YUV_P010;
      }
    };
    subYuvInfo.imageFmt = getF1Format();
    // TODO(Dan): how to get sub yuv size
    subYuvInfo.imageSize = MSize(960, 712);
    setFromProperties("vendor.debug.p1.ut.yuv_r2",
        subYuvInfo.imageFmt, subYuvInfo.imageSize);
    subYuvInfo.planeInfo = createStreamingBufPlanes(subYuvInfo.imageSize,
        subYuvInfo.imageFmt);
    subYuvInfo.bundledId = mainYuvInfo.streamId;
    setting.subYuv.emplace(YUV_R2, subYuvInfo);
    // YUV_R3
    P1PortInfo subYuvR3Info(
     StreamIdUtils::getP1HalStreamId(sensorId, YUV_R3));
    if (!pCamsysSensorInfoHelper->getDmaPortFormat(
        YUV_R3, evaluateDeviceRawBitDepth(),
        DmaFormatType::YUV, subYuvR3Info.imageFmt)) {
      MY_LOGE("wrong params about yuv_r3");
    }
    // TODO(Dan): how to get sub yuv size
    subYuvR3Info.imageSize = MSize(1280, 960);
    subYuvR3Info.planeInfo = createStreamingBufPlanes(subYuvR3Info.imageSize,
        subYuvR3Info.imageFmt);
    subYuvR3Info.bundledId = mainYuvInfo.streamId;
    setting.subYuv.emplace(YUV_R3, subYuvR3Info);
    // YUV_R4
    P1PortInfo subYuvR4Info(
     StreamIdUtils::getP1HalStreamId(sensorId, YUV_R4));
    subYuvR4Info.imageFmt = getF1Format();
    // TODO(Dan): how to get sub yuv size
    subYuvR4Info.imageSize = MSize(320, 240);
    subYuvR4Info.planeInfo = createStreamingBufPlanes(subYuvR4Info.imageSize,
        subYuvR4Info.imageFmt);
    subYuvR4Info.bundledId = mainYuvInfo.streamId;
    setting.subYuv.emplace(YUV_R4, subYuvR4Info);
    // ME
    P1PortInfo drzs4no3Info(StreamIdUtils::getP1HalStreamId(sensorId, ME));
    drzs4no3Info.imageFmt = eImgFmt_Y8;
    // TODO(Dan): how to get ME size
    drzs4no3Info.imageSize = MSize(576, 432);
    drzs4no3Info.bundledId = mainYuvInfo.streamId;
    pCamsysSensorInfoHelper->getDefaultBufPlanes(drzs4no3Info.planeInfo,
        drzs4no3Info.imageFmt, drzs4no3Info.imageSize,
        drzs4no3Info.imageSize.w);
    setting.meInfo = drzs4no3Info;

    return setting;
  }

  static auto createImageStreamInfo(const char* str, std::uint32_t sensorId,
      const policy::P1PortInfo& portInfo, SecType secType) {
    using std::string_literals::operator""s;


    constexpr auto defaultUsage = (mcam::eBUFFER_USAGE_HW_CAMERA_READ
        | mcam::eBUFFER_USAGE_SW_READ_OFTEN
        | mcam::eBUFFER_USAGE_HW_CAMERA_WRITE
        | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);

    auto pBuilder = Utils::makeImageStreamInfoBuilder();
    pBuilder->setStreamName(
        "Hal:Image:"s + str + "_" + std::to_string(sensorId));
    pBuilder->setStreamId(portInfo.streamId);
    pBuilder->setStreamType(eSTREAMTYPE_IMAGE_INOUT);
    pBuilder->setMaxBufNum(9);
    pBuilder->setMinInitBufNum(0);
    pBuilder->setUsageForAllocator(defaultUsage);
    pBuilder->setAllocImgFormat(portInfo.imageFmt);
    pBuilder->setAllocBufPlanes(portInfo.planeInfo);
    pBuilder->setImgFormat(portInfo.imageFmt);
    pBuilder->setBufPlanes(portInfo.planeInfo);
    pBuilder->setImgSize(portInfo.imageSize);
    pBuilder->setBufCount(1);
    pBuilder->setBufStep(0);
    pBuilder->setBufStartOffset(0);
    pBuilder->setTransform(0);
    if (portInfo.bundledId != -1) {
      pBuilder->setBundleId(portInfo.bundledId);
    }
    pBuilder->setSecureInfo({secType});
    return pBuilder->build();
  }

  static auto createImageStreamInfo_Yuv(std::uint32_t sensorId,
      const policy::P1PortInfo& portInfo, SecType secType) {
    using std::string_literals::operator""s;

    constexpr auto defaultUsage = (mcam::eBUFFER_USAGE_HW_CAMERA_READ
        | mcam::eBUFFER_USAGE_SW_READ_OFTEN
        | mcam::eBUFFER_USAGE_HW_CAMERA_WRITE
        | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);

    auto pBuilder = Utils::makeImageStreamInfoBuilder();
    pBuilder->setStreamName(
        "Hal:Image:P1:ResizeYuv"s
        + std::to_string(StreamIdUtils::getP1DMAPort(portInfo.streamId))
        + '_'
        + std::to_string(sensorId));
    pBuilder->setStreamId(portInfo.streamId);
    pBuilder->setStreamType(eSTREAMTYPE_IMAGE_INOUT);
    pBuilder->setMaxBufNum(9);
    pBuilder->setMinInitBufNum(0);
    pBuilder->setUsageForAllocator(defaultUsage);
    pBuilder->setAllocImgFormat(portInfo.imageFmt);
    pBuilder->setAllocBufPlanes(portInfo.planeInfo);
    pBuilder->setImgFormat(portInfo.imageFmt);
    pBuilder->setBufPlanes(portInfo.planeInfo);
    pBuilder->setImgSize(portInfo.imageSize);
    pBuilder->setBufCount(1);
    pBuilder->setBufStep(0);
    pBuilder->setBufStartOffset(0);
    pBuilder->setTransform(0);
    if (portInfo.bundledId != -1) {
      pBuilder->setBundleId(portInfo.bundledId);
    }
    pBuilder->setSecureInfo({secType});
    return pBuilder->build();
  }

  auto createMetaStreamInfo_AppControl() {
    std::call_once(mAppMetaControlFlag, [this] {
      auto pBuilder = Utils::makeMetaStreamInfoBuilder();
      pBuilder->setStreamName("App:Meta:Control");
      pBuilder->setStreamId(eSTREAMID_END_OF_FWK);
      pBuilder->setStreamType(eSTREAMTYPE_META_IN);
      pBuilder->setMaxBufNum(0);
      pBuilder->setMinInitBufNum(0);
      mpAppMetaControl = pBuilder->build();
    });
    return mpAppMetaControl;
  }

  static auto createMetaStreamInfo_HalControl(std::uint32_t sensorId) {
    using std::string_literals::operator""s;

    auto pBuilder = Utils::makeMetaStreamInfoBuilder();
    pBuilder->setStreamName(
        "Hal:Meta:Control_"s + std::to_string(sensorId));
    pBuilder->setStreamId(StreamIdUtils::getP1HalControl(sensorId));
    pBuilder->setStreamType(eSTREAMTYPE_META_IN);
    pBuilder->setMaxBufNum(10);
    pBuilder->setMinInitBufNum(1);
    return pBuilder->build();
  }

  static auto createMetaStreamInfo_AppDynamic(std::uint32_t sensorId) {
    using std::string_literals::operator""s;

    auto pBuilder = Utils::makeMetaStreamInfoBuilder();
    pBuilder->setStreamName(
        "App:Meta:Dynamic_"s + std::to_string(sensorId));
    pBuilder->setStreamId(StreamIdUtils::getP1AppDynamic(sensorId));
    pBuilder->setStreamType(eSTREAMTYPE_META_OUT);
    pBuilder->setMaxBufNum(10);
    pBuilder->setMinInitBufNum(1);
    return pBuilder->build();
  }

  static auto createMetaStreamInfo_HalDynamic(std::uint32_t sensorId) {
    using std::string_literals::operator""s;

    auto pBuilder = Utils::makeMetaStreamInfoBuilder();
    pBuilder->setStreamName(
        "Hal:Meta:Dynamic_"s + std::to_string(sensorId));
    pBuilder->setStreamId(StreamIdUtils::getP1HalDynamic(sensorId));
    pBuilder->setStreamType(eSTREAMTYPE_META_INOUT);
    pBuilder->setMaxBufNum(10);
    pBuilder->setMinInitBufNum(1);
    return pBuilder->build();
  }

  // workaround using SFINAE
  template <typename T, typename U>
  static auto test_enableSecure(T& t, const U& val)
  -> decltype(t.enableSecure, void()) {
    t.enableSecure = val;
  }
  template <typename... Args>
  static void test_enableSecure(Args...) {
    static_assert(sizeof...(Args) == 2);
    // do nothing
  }

  void setupStreamInfos(std::uint32_t sensorId,
      const P1Node::SensorParams& sensorParams,
      IP1NodesBuilder::StreamInfos& streamInfos) {
    using camsys::camcoordinator::SensorInfo;
    using camsys::camcoordinator::DmaSizeInfoInputParams;
    using camsys::camcoordinator::DmaSizeInfoMap;
    using camsys::camcoordinator::DmaSizeInfoOutputParams;
    using camsys::p1dma::FULL_RAW;
    using camsys::p1dma::YUV_R1;
    using camsys::p1dma::FD;
    using policy::P1PortInfo;
    using utility::DmaFormatType;

    // App meta control
    streamInfos.pvAppMeta_Control.push_back(createMetaStreamInfo_AppControl());
    // Hal meta control
    streamInfos.pHalMeta_Control = createMetaStreamInfo_HalControl(sensorId);
    // App meta dynamic
    streamInfos.pAppMeta_DynamicP1 = createMetaStreamInfo_AppDynamic(sensorId);
    // Hal meta dynamic
    streamInfos.pHalMeta_DynamicP1 = createMetaStreamInfo_HalDynamic(sensorId);

    auto sensorSize = sensorParams.size;
    std::int32_t bitdepth = evaluateDeviceRawBitDepth();
    P1PortInfo fullRawInfo(StreamIdUtils::getP1HalStreamId(sensorId, FULL_RAW));
    if (!pCamsysSensorInfoHelper->getDmaPortFormat(FULL_RAW, bitdepth,
          DmaFormatType::BAYER, fullRawInfo.imageFmt)) {
      MY_LOGE("wrong params about imgo");
    }
    fullRawInfo.imageSize = sensorSize;
    setFromProperties("vendor.debug.p1.ut.full_raw",
        fullRawInfo.imageFmt, fullRawInfo.imageSize);

    streamInfos.imgoDefaultRequest.format = fullRawInfo.imageFmt;
    streamInfos.imgoDefaultRequest.imageSize = fullRawInfo.imageSize;

    P1PortInfo mainYuvInfo(StreamIdUtils::getP1HalStreamId(sensorId, YUV_R1));
    if (!pCamsysSensorInfoHelper->getDmaPortFormat(YUV_R1, bitdepth,
          DmaFormatType::YUV, mainYuvInfo.imageFmt)) {
      MY_LOGE("wrong params about yuv_r1");
    }
    // TODO(Dan): how to get yuv size
    mainYuvInfo.imageSize = MSize(1472, 1088);
    setFromProperties("vendor.debug.p1.ut.yuv_r1",
        mainYuvInfo.imageFmt, mainYuvInfo.imageSize);
    //
    DmaSizeInfoMap<DmaSizeInfoInputParams> in;
    DmaSizeInfoMap<DmaSizeInfoOutputParams> out;
    SensorInfo sensorInfo = {
      .sensorId = static_cast<std::int32_t>(sensorId),
      .scenario = static_cast<std::uint32_t>(sensorParams.mode),
      .fps = static_cast<std::uint32_t>(sensorParams.fps),
      .size = MSize(0, 0)
    };

    test_enableSecure(sensorInfo, mSecType != SecType::mem_normal);

    // Dma FULL_RAW
    {
      DmaSizeInfoInputParams inParams = {
        .format = static_cast<std::uint32_t>(fullRawInfo.imageFmt),
        .rawType = ImageDescRawType::eIMAGE_DESC_RAW_TYPE_PURE,
        .size = fullRawInfo.imageSize
      };
      in.emplace(FULL_RAW, inParams);
    }
    // Dma YUV_R1
    {
      DmaSizeInfoInputParams inParams = {
        .format = static_cast<std::uint32_t>(mainYuvInfo.imageFmt),
        .rawType = ImageDescRawType::eIMAGE_DESC_RAW_TYPE_INVALID,
        .size = mainYuvInfo.imageSize
      };
      in.emplace(YUV_R1, inParams);
    }
    //
    auto ret = pCamsysSensorInfoHelper->checkAndQueryDMAInfo(
      sensorInfo, in, out);
    if (ret ==  TryBuildState::TRYBUILD_ERROR) {
      MY_LOGE("checkAndQueryDMAInfo() fail!");
      return;
    }
    // Dma FULL_RAW
    {
      auto& outParams = out.at(FULL_RAW);
      pCamsysSensorInfoHelper->getDefaultBufPlanes(
          fullRawInfo.planeInfo, fullRawInfo.imageFmt,
          fullRawInfo.imageSize, outParams.stride);
    }
    // Dma YUV_R1
    {
      auto& outParams = out.at(YUV_R1);
      pCamsysSensorInfoHelper->getDefaultBufPlanes(
          mainYuvInfo.planeInfo, mainYuvInfo.imageFmt,
          mainYuvInfo.imageSize, outParams.stride);
    }

    // FULL RAW
    streamInfos.pHalImage_P1_FullRaw.push_back(
        createImageStreamInfo("P1:Fullraw", sensorId, fullRawInfo,
          mSecType));

    // Yuv
    auto setting = createP1DMASetting_Streaming(sensorId);
    streamInfos.pHalImage_P1_MainYuv = createImageStreamInfo_Yuv(
        sensorId, setting.mainYuv, mSecType);
    for (auto& [port, info] : setting.subYuv) {
      streamInfos.HalImage_P1_Yuv.emplace(port,
          createImageStreamInfo_Yuv(sensorId, info, mSecType));
    }

    streamInfos.pHalImage_P1_ME = createImageStreamInfo("RSSO", sensorId,
        setting.meInfo, mSecType);

    P1PortInfo fdInfo(StreamIdUtils::getP1HalStreamId(sensorId, FD));
    fdInfo.imageSize = MSize(640,
        (((640 * sensorSize.h) / sensorSize.w) + 1) & ~(1));
    fdInfo.imageFmt = eImgFmt_NV12;
    pCamsysSensorInfoHelper->getDefaultBufPlanes(
      fdInfo.planeInfo, fdInfo.imageFmt, fdInfo.imageSize, fdInfo.imageSize.w);
    streamInfos.pHalImage_P1_FD = createImageStreamInfo("P1FDYuv", sensorId,
        fdInfo, mSecType);
  }

  void setStreamCropMapFromPortCropMap() {
    for (auto sensorId : mSensorList) {
      mStreamCropMap.try_emplace(sensorId);
    }
    for (const auto& [sensorId, cropMap] : mPortCropMap) {
      if (auto it = mStreamCropMap.find(sensorId); it != mStreamCropMap.end()) {
        auto& cropMap_stream = it->second;
        for (const auto& [port, crop] : cropMap) {
          auto streamId = StreamIdUtils::getP1HalStreamId(sensorId, port);
          cropMap_stream.emplace(streamId, crop);
        }
      }
    }
  }

 private:
  static constexpr auto mUser = "P1NodeUT";
  static inline std::shared_ptr<NSCam::utility::ICamsysSensorInfoHelper>
    pCamsysSensorInfoHelper =
      NSCam::utility::ICamsysSensorInfoHelper::getInstance();
  SensorHandle mSensor;
  std::shared_ptr<IP1NodesBuilder> mpP1NodesBuilder =
      IP1NodesBuilder::createInstance();
  std::vector<std::uint32_t> mSensorList{0};
  // App Meta Control
  mutable std::once_flag mAppMetaControlFlag;
  std::shared_ptr<IMetaStreamInfo> mpAppMetaControl;
  // key:sensorId value:pP1Node
  std::unordered_map<std::uint32_t, std::shared_ptr<IPipelineNode>> mP1NodeMap;
  // key:sensorId value:FrameRequestNo
  std::unordered_map<std::uint32_t, FrameRequestNo> mFrameNoMap;
  // key:sensorId value:StreamInfos
  std::unordered_map<std::uint32_t,
      std::shared_ptr<IP1NodesBuilder::StreamInfos>> mStreamInfosMap;
  // key:sensorId value:{key:port value:crop}
  std::unordered_map<std::uint32_t, std::unordered_map<std::uint16_t, MRect>>
      mPortCropMap;
  // key:sensorId value:{key:streamId value:crop}
  std::unordered_map<std::uint32_t, std::unordered_map<StreamId_T, MRect>>
      mStreamCropMap;
  // key:sensorId value:{key:sensorId value:deviceId}
  std::unordered_map<std::size_t, std::uint32_t> mDeviceIdMap;
  SecType mSecType = SecType::mem_normal;
  std::uint32_t mScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
  bool mbSkipTest = false;
};

class P1NodeParamUT : public P1NodeUT,
    public testing::WithParamInterface<std::tuple<
                      std::vector<std::uint32_t>,
                      SecType,
                      std::uint32_t
                      >> {
 public:
  static inline const std::vector<std::uint32_t> sensorListParams[] = {
    {0}, {1}, {2}
  };
  static inline const SecType SecTypeParams[] = {
    SecType::mem_normal
    // SecType::mem_protected
  };
  static inline const std::uint32_t scenarioParams[] = {
    SENSOR_SCENARIO_ID_NORMAL_PREVIEW,
    SENSOR_SCENARIO_ID_NORMAL_CAPTURE
  };

 protected:
  // called after constructor
  void SetUp() override {
    auto&& [sensorList, secType, scenario] = GetParam();
    setSensorList(sensorList);
    setSecType(secType);
    setScenario(scenario);

    // should be last step
    P1NodeUT::SetUp();
  }

  // called before destructor
  void TearDown() override {
    P1NodeUT::TearDown();
  }
};

}  // namespace test
}  // namespace NSP1Node
}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_TEST_P1NODEUT_H_
