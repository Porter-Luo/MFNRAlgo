/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2022. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#ifndef COREDEV_COREDEVICEWPEIMPL_H_
#define COREDEV_COREDEVICEWPEIMPL_H_

#include <optional>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>
#include <string>
#include <array>
#include <atomic>

#include "CoreDeviceBase.h"

#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-core/feature/utils/p2/P2DrawIDMgr.h"
#include "mtkcam-core/feature/utils/p2/P2Data.h"
#include "mtkcam-core/feature/utils/BufferPool.h"
#include "mtkcam-core/feature/hdr10/HDR10P.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"

using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::IImgStream;
using NSCam::Feature::P2Util::P2DrawIDMgr;
using NSCam::Feature::ImageBufferPool;

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

class CoreDeviceWPEImpl
    : public CoreDeviceBase,
      public std::enable_shared_from_this<CoreDeviceWPEImpl> {
 public:
  virtual ~CoreDeviceWPEImpl();
  explicit CoreDeviceWPEImpl(int32_t id);

  int32_t configureCore(
        InternalStreamConfig const& config,
        ConfigResult& result) override;
  int32_t processReqCore(
        int32_t reqNo,
        std::vector<std::shared_ptr<RequestData>> reqs) override;
  int32_t flushCore() override;
  int32_t closeCore() override;
  static void WPEImgStreamCallback(
        const std::shared_ptr<const ImgParams> rParams);

 private:
  class PerFrameWPE;
  int32_t convertReqToImgParams(
        std::shared_ptr<PerFrameWPE> const& pPerFrame,
        std::shared_ptr<RequestData> const& req,
        ImgParams& enqueParams);
  int32_t waitRequestDrain();
  int32_t generateTransform(uint8_t flip = 0, uint8_t rotate = 0);
  std::array<float, 4> generateDefaultCrop(
        std::shared_ptr<PerFrameWPE> const& pPerFrame,
        std::shared_ptr<RequestData> const& req);
  void setPortCropAndTransform(
        NSCam::NSImgStream::PortInfo& portInfo,
        std::array<float, 4> crop,
        int32_t trans);
  void setCtrlMeta(
        std::shared_ptr<mcam::IImageBuffer>& ctrlMetaBuf,
        std::shared_ptr<PerFrameWPE> const& pPerFrame);

 private:
  // if add type, need add gModuleMap
  static const enum BufferType : uint32_t {
    TYPE_WPEI = 0,  // wpe in
    TYPE_WPEO,      // wpe out
    TYPE_IMGI,      // pq-dip in
    TYPE_VECI,      // warp map
    TYPE_WDMAO,     // pq-dip out A
    TYPE_WROTO,     // pq-dip out B
    TYPE_NUM
  };

  static const enum TccsoType : uint32_t {
    TYPE_TCCSO_A = 0,  // tccso for pq-dip out A
    TYPE_TCCSO_B,      // tccso for pq-dip out B
    TYPE_TCCSO_NUM
  };

  static constexpr NSCam::TuningUtils::eModule gModuleMap[TYPE_NUM] = {
    NSCam::TuningUtils::eModule::kWPEI,
    NSCam::TuningUtils::eModule::kWPEO,
    NSCam::TuningUtils::eModule::kPIMGI_P1,
    NSCam::TuningUtils::eModule::kWPE_MAP_X,
    NSCam::TuningUtils::eModule::kWDMAO,
    NSCam::TuningUtils::eModule::kWROTO
  };

  struct EnquePackage {
   public:
    uint32_t requestNo = 0;
    std::weak_ptr<NSCam::v3::CoreDev::model::CoreDeviceWPEImpl> mwpDevice;
    std::array<std::shared_ptr<mcam::IImageBuffer>, TYPE_NUM> mbuf;
    std::shared_ptr<mcam::IImageBuffer> mTuningBuf = nullptr;
    std::shared_ptr<mcam::IImageBuffer> mCtrlMetaBuf = nullptr;
    std::array<std::shared_ptr<mcam::IImageBuffer>, TYPE_TCCSO_NUM> mTccsoBuf;
    StreamId_T mSourceStreamId = -1;
    // draw debug info
    IMetadata mHalMeta = IMetadata();
    IMetadata mAppMeta = IMetadata();
    // ndd dump
    bool mEnableNdd = false;
    NSCam::TuningUtils::eCategory mCategory = {};
    NSCam::TuningUtils::NddData mData = {};
    // HDR10p
    std::array<int64_t, TYPE_TCCSO_NUM> mDynamicRangeProfile = {0, 0};

    EnquePackage() {}
    ~EnquePackage() {}
  };

  struct WarpMapInfo {
    NSCam::MSize warpMapSizeFromTag = NSCam::MSize();
    NSCam::MSize warpMapBufSize = NSCam::MSize();
  };

  struct BufferPools {
    std::shared_ptr<ImageBufferPool> mTuningBufferPool;
    std::shared_ptr<ImageBufferPool> mCtrlMetaBufferPool;
    std::shared_ptr<ImageBufferPool> mTccsoBufferPool;
    std::unordered_map<StreamId_T, std::shared_ptr<ImageBufferPool>>
        mvWarpMapBufferPool;
    std::unordered_map<StreamId_T, std::shared_ptr<ImageBufferPool>>
        mvWpeOutBufferPool;

    void clear() {
      mTuningBufferPool = nullptr;
      mCtrlMetaBufferPool = nullptr;
      mTccsoBufferPool = nullptr;
      mvWarpMapBufferPool.clear();
      mvWpeOutBufferPool.clear();
    }
  };

 private:
  /**
   * This class stores user config setting and do basic validation check.
   * Get validation result by the return value of isValid().
   */
  class ConfigWPE {
   public:
    ConfigWPE(uint32_t const userId,
              InternalStreamConfig const& config,
              ConfigResult& result,
              bool enableLog,
              bool dumpImage);
    ConfigWPE() = delete;
    ~ConfigWPE() = default;
    bool isValid() const;

   protected:
    bool generateUserName();
    bool determineNddSetting();
    bool determineOdtSetting(InternalStreamConfig const& config);
    bool determineDrawDebug();
    bool parseInputStreams(InternalStreamConfig const& config);
    bool determineIspHal();
    bool parseAppMetas(InternalStreamConfig const& config);
    bool parseStreamMetas(InternalStreamConfig const& config);
    bool determineFeatureControl();
    bool determineWarpMapSetting();
    bool checkWarpMapSetting();
    bool determineHdr10pSetting(InternalStreamConfig const& config,
                                ConfigResult& result);
    bool determineWorstBatchNum();
    bool createBufferPools();

   protected:
    void appendDebugMsg(const std::string& msg);
    NSCam::MSize padWarpMapSize(NSCam::MSize warpMapSize);
    bool addWarpMapInfo(StreamId_T id,
                        NSCam::MSize warpMapSize,
                        NSCam::MSize warpMapBufSize);

   public:
    uint32_t const mUserId = 0;
    std::string mUserName = "WpePqxx";
    char mUserNameIn8Digit[8] = "";
    NSCam::TuningUtils::INdd* mpNdd = nullptr;
    std::shared_ptr<TuningUtils::IOdtUtils> mpOdt = nullptr;
    std::shared_ptr<P2DrawIDMgr> mpDraw = nullptr;
    bool mEnableNddAlwaysDump = false;
    BufferPools mPools;
    std::unordered_map<StreamId_T, int32_t /* sensor id */>
          mSourceStream2SensorId;
    std::unordered_map<StreamId_T, std::shared_ptr<IImageStreamInfo>>
          mSourceStreamInfo;
    std::unordered_map<int32_t /* sensor id */,
          std::shared_ptr<mtk::ispcf::IHalISPAdapter>> mSensorId2IspHal;
    NSCam::MSize mSourceWorstSize = NSCam::MSize();
    // input source image stream id -> warp map info set by metadata
    std::unordered_map<StreamId_T, shared_ptr<WarpMapInfo>> mvWarpMapInfo;
    // warp map stream id -> warp map size
    std::unordered_map<StreamId_T, NSCam::MSize> mvWarpMapStreamSize;
    // MTK_POSTPROCDEV_WPEPQ_WARPMAP_SIZE
    bool mEnableWarpMapTag = false;
    NSCam::MSize mShareWarpMapSizeFromTag = NSCam::MSize();
    NSCam::MSize mShareWarpMapBufSize = NSCam::MSize();
    // MTK_POSTPROCDEV_WPEPQ_FEATURE_CONTROL
    uint8_t mFeatureControlUser = MTK_POSTPROCDEV_WPEPQ_FEATURE_DEFAULT;
    uint8_t mFeatureControl = FeatureNotSupport;
    // MTK_POSTPROCDEV_WPEPQ_CONFIG_AUTO_CROP
    uint8_t mAutoCropMode = 0;
    // MTK_SINGLEHW_SETTING_WPEPQ_IS_CAPTURE
    bool mIsCapture = false;
    // hdr10p
    bool mbIsHDR = false;
    bool mbUpdateHDR10pMeta = false;
    bool mEnableHDR10pDebug = false;
    bool mbOutputTccso = false;
    std::vector<StreamId_T> mvTccsoStreamId;
    uint32_t mWorstBatchNum = 1;

   protected:
    bool mIsValid = true;
    std::string mDebugMsg = "";
    bool mEnableLog = false;
    bool mEnableLogDebugLevel = false;
    bool mDumpImage = false;
  };

  /**
   * This class stores user request setting and do basic validation check.
   * Get validation result by the return value of isValid().
   */
  class PerFrameWPE {
   public:
    PerFrameWPE(std::shared_ptr<ConfigWPE> const& pConfig,
                std::shared_ptr<RequestData> const& pReqData,
                bool enableLog);
    PerFrameWPE() = delete;
    ~PerFrameWPE() = default;
    bool isValid() const;
    struct ParsedBufSetting {
      // MTK_POSTPROCDEV_WPEPQ_CROP_INFO/FLOAT
      std::optional<std::array<float, 4>> mUserCrop;
      // MTK_POSTPROCDEV_WPEPQ_FLIP
      std::optional<uint8_t> mFlip;
      // MTK_POSTPROCDEV_WPEPQ_ROTATE
      std::optional<uint8_t> mRotate;
      // MTK_POSTPROCDEV_WPEPQ_PQDIP_OUT_CONTROL
      std::optional<uint8_t> mPQDIPOut;
      // MTK_POSTPROCDEV_WPEPQ_STATISTIC_OUT_CONTROL
      std::optional<uint8_t> mTccsoOut;
    };
    struct PQDIPPortInfo {
      StreamId_T streamId = 0;
      // PQDIP-A: TYPE_WDMAO / PQDIP-B: TYPE_WROTO
      uint32_t bufType = TYPE_WDMAO;
      NSCam::MSize imgSize = NSCam::MSize();
      std::shared_ptr<ParsedBufSetting> pParsedBufSetting;
      StreamId_T tccsoStreamId = -1;
    };

   protected:
    bool checkConfig();
    bool parseInputSource(std::shared_ptr<RequestData> const& pReqData);
    bool checkInputSize(std::shared_ptr<RequestData> const& pReqData);
    bool checkOutputSize(std::shared_ptr<RequestData> const& pReqData);
    bool determineHardware();
    bool parseAppMetas(std::shared_ptr<RequestData> const& pReqData);
    bool parseBufferSettings(std::shared_ptr<RequestData> const& pReqData);
    bool determinePQDIPInfo(std::shared_ptr<RequestData> const& pReqData);
    bool determineTccsoInfo(std::shared_ptr<RequestData> const& pReqData);
    bool checkUserCrop();

   protected:
    void appendDebugMsg(const std::string& msg);

   public:
    const std::shared_ptr<ConfigWPE> mpConfig;
    StreamId_T mSourceStreamId = -1;
    NSCam::MSize mSourceImgSize = NSCam::MSize();
    std::shared_ptr<mtk::ispcf::IHalISPAdapter> mpIspHal;
    std::vector<PQDIPPortInfo> mPQDIPInfos;
    bool mbUsingWPE = false;
    bool mbUsingPQDIP = false;
    // MTK_POSTPROCDEV_WPEPQ_ENABLE_DUMP
    int32_t mEnableNdd = 0;
    // MTK_POSTPROCDEV_WPEPQ_WPE_OUTPUT_SIZE
    std::optional<NSCam::MSize> mWPEOutputSize;
    // MTK_POSTPROCDEV_WPEPQ_CROP_INFO/FLOAT
    std::optional<std::array<float, 4>> mUserCrop;
    // MTK_POSTPROCDEV_WPEPQ_FLIP
    uint8_t mFlip = 0;  // 0 means disable
    // MTK_POSTPROCDEV_WPEPQ_ROTATE
    uint8_t mRotate = MTK_POSTPROCDEV_WPEPQ_ROTATE_NONE;
    // MTK_POSTPROCDEV_WPEPQ_FPS
    std::optional<int32_t> mFps;
    // MTK_POSTPROCDEV_WPEPQ_PQDIP_OUT_CONTROL
    uint8_t mPQDIPOut = MTK_POSTPROCDEV_WPEPQ_PQDIP_OUT_A;

   protected:
    bool mIsValid = true;
    std::string mDebugMsg = "";
    bool mEnableLog = false;
    bool mEnableLogDebugLevel = false;
    std::unordered_map<StreamId_T, std::shared_ptr<ParsedBufSetting>>
          mParsedBufSettings;
  };

 private:
  int initBufferPools();

  // warp map
  std::shared_ptr<ImageBufferPool> getWarpMapBufferPool(
        StreamId_T id /* input source stream id */);
  bool fillWarpMapContentFromMeta(
        std::shared_ptr<mcam::IImageBuffer>& buf,
        IMetadata* appMeta, IMetadata* halMeta, StreamId_T id);

  // wpe output buffer pool
  std::shared_ptr<ImageBufferPool> getWpeOutBufferPool(
        StreamId_T id /* input source stream id */);

  // HDR10+
  auto fillHDR10pMetaToHalMeta(mcam::IImageBuffer* tccsoBuffer,
                               IMetadata* pHalMeta) -> int;

  // feature controls
  enum FeatureControl : uint8_t {
    FeatureNotSupport = 0x0,
    FeatureWPE        = 0x1 << 0,
    FeaturePQDIP      = 0x1 << 1,
    FeatureWPEPQDIP   = FeatureWPE | FeaturePQDIP,
  };

  // dump buffers
  void dumpBuffers(
        std::array<std::shared_ptr<mcam::IImageBuffer>, TYPE_NUM> const& bufs,
        uint32_t const reqNo,
        bool const isResult = false);
  auto static inline toString(uint8_t const arg) -> std::string;

 private:
  static std::atomic<uint32_t> gUserIdCnt;
  uint32_t mUserId = 0;

  auto static inline getUniqueUserId() -> uint32_t;

 private:
  int32_t mTraceLevel = 0;
  int32_t mLogLevel = 0;
  bool mOpenLog = false;
  bool mDumpWarpMapInLog = false;
  bool mDumpImage = false;
  int32_t mId = 0;
  std::shared_ptr<ConfigWPE> mpConfig;
  std::array<int, TYPE_NUM> mBufType2Usage = {-1, -1, -1, -1, -1, -1};

  std::shared_ptr<IImgStream> mpImgStream;
  std::timed_mutex mLock;

  mutable std::mutex mReqLock;
  std::condition_variable mReqCond;
  std::vector<int32_t> mInflightReq;

  // HDR10+
  // mTccsoColumnNum defines the total column numbers of sizeof(int) used for
  // tccso buffers, users should not modify this.
  static constexpr uint32_t mTccsoColumnNum = 108;
  NSCam::hdr10::Hdr10MetaHelper mHdrHelper;

  // odt: retry loadFromFile
  mutable std::mutex mOdtLock;
  std::condition_variable mOdtCond;
};
};      // namespace model
};      // namespace CoreDev
};      // namespace v3
};      // namespace NSCam
#endif  // COREDEV_COREDEVICEWPEIMPL_H_
