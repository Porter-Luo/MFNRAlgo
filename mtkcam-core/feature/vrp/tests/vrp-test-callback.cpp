/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "./yuvwrapper.h"
#include "mtkcam-interfaces/feature/mcnr/MCNRRule.h"
#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/defs/Constants.h"
#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"
#include "mtkcam-core/feature/utils/BufferPool.h"
#include "mtkcam-core/pipeline/utils/streaminfo/ImageStreamInfo.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/std/Format.h"

#define LOGD(fmt, ...) ::printf(fmt "\n", ##__VA_ARGS__);

using mcam::IImageBuffer;
using mcam::IImageBufferAllocator;
using NSCam::MPoint;
using NSCam::MRect;
using NSCam::MSize;
using std::cout;
using std::endl;

using NSCam::MCNR::DSMode;
using NSCam::Vrp::ConfigYuvMcnr;
using NSCam::Vrp::ConfigYuvMcnrLT;

static const int REQ_COUNT = 10;
static const int TIMEOUT = 100000;

static MSize F0_SIZE(1920, 1440);
static const MSize F0_SIZE_HD(1280, 720);
static const MSize F0_SIZE_FHD(1920, 1440);
static const MSize F0_SIZE_4K(3840, 2848);
static int F1_SCALE = 2;
#define F1_SIZE MSize(F0_SIZE.w / F1_SCALE, F0_SIZE.h / F1_SCALE)
static const MSize ME_SIZE(576, 432);
static const MSize WRAP_SIZE(33, 19);

static MSize OUT_SIZE(1920, 1080);
static const MSize OUT_SIZE_HD(1280, 720);
static const MSize OUT_SIZE_FHD(1920, 1080);
static const MSize OUT_SIZE_4K(3840, 2160);

static const int F0_FMT = NSCam::eImgFmt_MTK_YUV_P010;
static const int F1_FMT = NSCam::eImgFmt_MTK_YUV_P012;
static const int ME_FMT = NSCam::eImgFmt_Y8;
static const int WRAP_FMT = NSCam::eImgFmt_WARP_2PLANE;
static const int OUT_FMT = /*NSCam::eImgFmt_MTK_YUV_P010*/ NSCam::eImgFmt_NV21;
static const float DIFF_THRESH = 0.10;
static unsigned int seed = time(NULL);

#define RES_HD 1
#define RES_FHD 2
#define RES_4K 3

static const int INPUT_MODE[3] = {1, 2, 3};  // 1: F0, 2: F0_F1, 3: F0_F1_ME
static const int INPUT_RES[3] = {RES_HD, RES_FHD,
                                 RES_4K};  // 1: HD, 2: FHD, 3: 4K
static const int DS_MODE[3] = {2, 4, 42};
static const int EN_INLINE[2] = {0, 1};
static const int OUTPUT_NUM[2] = {1, 2};
static const int EN_PQ[2] = {1, 0};
static const int FEATURE[2] =
  {NSCam::Vrp::FID_YUV_MCNR, NSCam::Vrp::FID_YUV_MCNR_LOW_LATENCY};

static bool allocBuf(const MSize& size,
                     const int format,
                     std::shared_ptr<mcam::IImageBuffer>& pBuf) {
  using NSCam::Utils::Format::queryPlaneBitsPerPixel;
  using NSCam::Utils::Format::queryPlaneCount;
  using NSCam::Utils::Format::queryPlaneWidthInPixels;
  //
  if (NSCam::Utils::Format::queryPlaneCount(format) <= 0) {
    LOGD("Error Format %d!\n", format);
    return false;
  }
  mcam::IImageBufferAllocator::ImgParam imgParam(
      format, size,
      mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
          mcam::eBUFFER_USAGE_SW_READ_OFTEN |
          mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);
  pBuf = mcam::IImageBufferAllocator::alloc("test", "YuvMem", imgParam);
  LOGD("out buffer0: %p", pBuf.get());
  if (pBuf == nullptr) {
    LOGD("NULL YUV Buffer\n");
    return false;
  }
  return true;
}

[[maybe_unused]]
static void fillImage(std::shared_ptr<mcam::IImageBuffer> buf, int baseVal) {
  int usage =
      mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;

  if (!buf) {
    LOGD("NULL buffer");
    return;
  }

  buf->lockBuf("VRP_TEST", usage);
  auto img = buf.get();
  for (int plane = 0; plane < img->getPlaneCount(); ++plane) {
    uint8_t* p = reinterpret_cast<uint8_t*>(buf->getBufVA(plane));
    if (p) {
      const auto stride = img->getBufStridesInBytes(plane);
      const auto scanlines = img->getBufScanlines(plane);

      for (size_t j = 0; j < scanlines; ++j) {
        for (size_t i = 0; i < stride; ++i) {
          p = reinterpret_cast<uint8_t*>(img->getBufVA(plane));
          p += i + stride * j;
          *p = baseVal + rand_r(&seed) % 11;
        }
      }

      img->syncCache(mcam::eCACHECTRL_INVALID);
      LOGD("fill image done\n");
    }
  }

  buf->unlockBuf("VRP_TEST");
}

static std::shared_ptr<mcam::IImageBuffer> createWrapMap() {
  std::shared_ptr<mcam::IImageBuffer> buf = nullptr;
  allocBuf(WRAP_SIZE, NSCam::eImgFmt_WARP_2PLANE, buf);
  return buf;
}

static void loadImage(std::shared_ptr<mcam::IImageBuffer>& buf, char* path) {
  buf->loadFromFile(path);
}

static void loadImage(std::shared_ptr<mcam::IImageBuffer>& buf,
               const std::vector<std::string> paths) {
  buf->loadFromFiles(paths);
}

static void allocIO(int inputMode,
             int outputNum,
             bool enableInline,
             std::shared_ptr<mcam::IImageBuffer>& f0,
             std::shared_ptr<mcam::IImageBuffer>& f1,
             std::shared_ptr<mcam::IImageBuffer>& me,
             std::shared_ptr<mcam::IImageBuffer>& out,
             std::shared_ptr<mcam::IImageBuffer>& out2,
             std::shared_ptr<mcam::IImageBuffer>& wrap) {
  static int i = 0;

  char pathy[256] = {};
  char pathc[256] = {};

  allocBuf(F0_SIZE, F0_FMT, f0);
  snprintf(
      pathy, sizeof(pathy),
      "/sdcard/vrp_input_real/f0-yplane-PW1920x1440-2400-%02d.MTK_YUV_P010", i);
  snprintf(
      pathc, sizeof(pathc),
      "/sdcard/vrp_input_real/f0-cplane-PW1920x1440-2400-%02d.MTK_YUV_P010", i);
  std::vector<std::string> f0_paths = {std::string(pathy), std::string(pathc)};
  loadImage(f0, f0_paths);

  if (inputMode >= 2) {
    allocBuf(F1_SIZE, F1_FMT, f1);
    snprintf(
        pathy, sizeof(pathy),
        "/sdcard/vrp_input_real/f1-yplane-PW960x720-1440-%02d.MTK_YUV_P012", i);
    snprintf(
        pathc, sizeof(pathc),
        "/sdcard/vrp_input_real/f1-cplane-PW960x720-1440-%02d.MTK_YUV_P012", i);
    std::vector<std::string> f1_paths = {std::string(pathy),
                                         std::string(pathc)};
    loadImage(f1, f1_paths);
  }
  if (inputMode >= 3) {
    allocBuf(ME_SIZE, ME_FMT, me);
    char path[256] = {};
    snprintf(path, sizeof(path),
             "/sdcard/vrp_input_real/me0-576x432-576-%02d.Y8", i);
    loadImage(me, path);
  }

  allocBuf(OUT_SIZE, OUT_FMT, out);
  if (outputNum > 1)
    allocBuf(F0_SIZE, OUT_FMT, out2);

  if (enableInline) {
    wrap = createWrapMap();
  }

  i++;
}

static void setConfig(std::shared_ptr<NSCam::Vrp::ConfigYuvMcnr>& cfg) {
  cfg->sensorIds.push_back(0);
  cfg->masterId = 0;
}

static
void setImgStream(std::shared_ptr<NSCam::v3::IImageStreamInfo>& stream,
                  MSize size,
                  int format) {
  auto builder = NSCam::v3::Utils::ImageStreamInfoBuilder();
  builder.setImgSize(size);
  builder.setImgFormat(format);
  stream = builder.build();
}

static
void readMetaFromFile(std::shared_ptr<NSCam::IMetadata>& meta, char* path) {
  std::vector<MUINT8> buf;

  auto size = 300000;
  buf.resize(size);

  FILE* fptr = NULL;
  fptr = fopen(path, "rb");
  int readCount = fread(buf.data(), 1, size, fptr);
  fclose(fptr);

  meta->unflatten(buf.data(), size);
  LOGD("unflatten meta size: %d\n", readCount);
}

static void calcDiff(std::shared_ptr<mcam::IImageBuffer> in,
              std::shared_ptr<mcam::IImageBuffer> out) {
  int usage =
      mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;

  if (!in || !out) {
    LOGD("NULL buffer");
    return;
  }

  in->lockBuf("VRP_TEST", usage);
  out->lockBuf("VRP_TEST", usage);

  auto inImg = in.get();
  auto outImg = out.get();
  uint8_t* p_in = reinterpret_cast<uint8_t*>(in->getBufVA(0));
  uint8_t* p_out = reinterpret_cast<uint8_t*>(out->getBufVA(0));
  float diff_sum = 0.0;
  float diff_avg = 0.0;
  int sum = 0.0;

  if (p_in && p_out) {
    YuvWrapper::BufferInfo inInfo;
    inInfo.planeCount = inImg->getPlaneCount();
    inInfo.width = inImg->getImgSize().w;
    inInfo.height = inImg->getImgSize().h;
    for (int i = 0; i < inInfo.planeCount; ++i) {
      inInfo.stridesInBytes[i] = inImg->getBufStridesInBytes(i);
      inInfo.scanlines[i] = inImg->getBufScanlines(i);
      inInfo.data[i] = reinterpret_cast<void*>(inImg->getBufVA(i));
      inInfo.dataSize[i] = inImg->getBufSizeInBytes(i);
    }
    YuvWrapper10p inWrapper(inInfo);

    const auto stride = outImg->getBufStridesInBytes(0);
    const auto scanlines = outImg->getImgSize().h;
    const auto width = outImg->getImgSize().w;

    for (size_t j = 0; j < scanlines; ++j) {
      for (size_t i = 0; i < width; ++i) {
        uint8_t* p = reinterpret_cast<uint8_t*>(outImg->getBufVA(0));
        p += i + stride * j;
        diff_sum +=
            (static_cast<float>(abs(*p - inWrapper.valueAt8bits(i, j, 0))) /
             255);
        sum += static_cast<int>(*p);
      }
    }
    diff_avg = diff_sum / (scanlines * width);
    LOGD("\n<< RESULT >>");
    LOGD("[ diff sum: %f ]", diff_sum);
    LOGD("[ diff avg: %f ]\n", diff_avg);
    LOGD("[ sum: %d ]\n", sum);
    ASSERT_TRUE(diff_avg < DIFF_THRESH)
        << "diff( " << diff_avg << " ) exceeds thresh( " << DIFF_THRESH << ")";
  }

  in->unlockBuf("VRP_TEST");
  out->unlockBuf("VRP_TEST");
}

static bool checkResScale(int res, int ds) {
  if (res == RES_4K && ds != 4) {
    return false;
  }
  if (res != RES_4K && ds == 4) {
    return false;
  }

  return true;
}

class BaseVRPTest : public ::testing::Test {
/**
  * Declare a class to realize VideoReprocPipe::ResultCallback.
  * Notice that, VideoReprocPipe::registerResultCallback accpets a shared_ptr
  * of ResultCallback, it means user and VRP will share the same instance, need
  * to make sure the re-implemented methods are thread-safe.
*/
 public:
  struct userInputParam {
    int inputMode = 0;
    int input_res = 0;
    int ds_mode = 0;
    int en_inline = 0;
    int output_num = 0;
    int en_pq = 0;
    int feature = 0;
  };
  class MyCallback : public NSCam::Vrp::VideoReprocPipe::ResultCallback {
   public:
    void onProcessed(std::shared_ptr<NSCam::Vrp::Response>&& resp) override {
      // the corresponding request of the response
      std::lock_guard<std::mutex> lock(mMutex);
      NSCam::Vrp::Request* pReq = resp->req.get();
      auto pf = static_cast<NSCam::Vrp::PerframeYuvMcnr*>(pReq->perframe.get());
      calcDiff(pf->inputMain, pf->outputMain);
      mCount++;
      if (mCount == REQ_COUNT) {
        mCond.notify_all();
      }
      LOGD("response: request ID is = %d", pReq->requestId);
      LOGD("response: status = %d", resp->status);
      LOGD("my name is %s, count = %d", mName.c_str(), mCount);
    }

    void waitFinished(int timeout) {
      std::unique_lock<std::mutex> lock(mMutex);
      if (mCount != REQ_COUNT) {
        auto status = mCond.wait_for(lock, std::chrono::milliseconds(timeout));
        ASSERT_TRUE(status != std::cv_status::timeout)
            << "wait " << timeout
            << "ms for request to finish timeout, count: " << mCount
            << ", expected: " << REQ_COUNT;
      }
    }


   private:
    volatile int mCount = 0;
    std::string mName;
    std::condition_variable mCond;
    std::mutex mMutex;

   public:
    MyCallback() = default;
    explicit MyCallback(const char* n) : mName(n) {}
    ~MyCallback() = default;
  };
  void testBody(userInputParam& param);
  void SetUp() override {
    NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
    pHalSensorList->searchSensors();
  }

  void TearDown() override {
    if (vp) {
      vp->flush();
      vp->stop();
      vp->uninit();  // uninit module
    }
  }

 public:
  std::shared_ptr<NSCam::Vrp::VideoReprocPipe> vp;
};

// VRPTest is parameterized version
// whose parameters are generated by testing::Combine(...)
class VRPTest
    : public BaseVRPTest
    , public testing::WithParamInterface
                      <std::tuple<int, int, int, int, int, int, int>> {
};

void BaseVRPTest::testBody(userInputParam& param) {
  int inputMode = param.inputMode;
  int inputRes = param.input_res;
  int dsMode = param.ds_mode;
  int inlineWarp = param.en_inline;
  int outputNum = param.output_num;
  int enablePQ = param.en_pq;
  int feature = param.feature;

  cout << "Test Param: "
       << "inputMode(" << inputMode << ") "
       << "inputRes(" << inputRes << ") "
       << "dsMode(" << dsMode << ") "
       << "inlineWarp(" << inlineWarp << ") "
       << "outputNum(" << outputNum << ") "
       << "enablePQ(" << enablePQ << ") "
       << "feature" << feature << ") " << endl;

  if (!checkResScale(inputRes, dsMode)) {
    cout << "skip test for inputRes: " << inputRes << ", dsMode: " << dsMode
         << endl;
    GTEST_SKIP();
  }

  /* create VideoReprocPipe for YUV MCNR */
  vp =
    NSCam::Vrp::VideoReprocPipe::create(
                              static_cast<NSCam::Vrp::FeatureId>(feature));

  std::shared_ptr<ConfigYuvMcnr> cfg =
      (feature == NSCam::Vrp::FID_YUV_MCNR_LOW_LATENCY)
          ? std::make_shared<ConfigYuvMcnrLT>()
          : std::make_shared<ConfigYuvMcnr>();
  F0_SIZE = (inputRes == RES_HD)
                ? F0_SIZE_HD
                : (inputRes == RES_FHD) ? F0_SIZE_FHD : F0_SIZE_4K;
  OUT_SIZE = (inputRes == RES_HD)
                 ? OUT_SIZE_HD
                 : (inputRes == RES_FHD) ? OUT_SIZE_FHD : OUT_SIZE_4K;
  F1_SCALE = (dsMode == 2) ? 2 : 4;
  cfg->dsLevel = (dsMode == 2) ? ConfigYuvMcnr::DS_2
                               : (dsMode == 42) ? ConfigYuvMcnr::DS_42
                                                : ConfigYuvMcnr::DS_4;
  cfg->enableInlineWarp = inlineWarp;
  if (inlineWarp) {
    setImgStream(cfg->warpTable, WRAP_SIZE, WRAP_FMT);
  }
  cfg->enablePQ = enablePQ;
  setConfig(cfg);

  setImgStream(cfg->inputMain, F0_SIZE, F0_FMT);
  if (inputMode >= 2) {
    setImgStream(cfg->inputScaled0, F1_SIZE, F1_FMT);
  }
  if (inputMode >= 3) {
    setImgStream(cfg->inputStat0, ME_SIZE, ME_FMT);
  }

  setImgStream(cfg->outputMain, OUT_SIZE, OUT_FMT);

  auto err =
      vp->config(std::move(cfg));  // init VRP with the given configurations
  ASSERT_TRUE(err == 0) << "vrp config fail err: " << err;
  vp->init();

  auto cb = std::make_shared<MyCallback>("EXAMPLE CALLBACK");
  // register callback instance.
  vp->registerResultCallback(cb);

  vp->start();
  std::shared_ptr<mcam::IImageBuffer> pME_prev = nullptr;
  // enque 10 requests
  for (int i = 0; i < REQ_COUNT; ++i) {
    // prepare YUV MCNR per-frame setting
    auto pf = std::make_shared<NSCam::Vrp::PerframeYuvMcnr>();
    // TODO(MTK): fill up per frame control
    std::shared_ptr<mcam::IImageBuffer> pF0 = nullptr;
    std::shared_ptr<mcam::IImageBuffer> pF1 = nullptr;
    std::shared_ptr<mcam::IImageBuffer> pME = nullptr;
    std::shared_ptr<mcam::IImageBuffer> pOut = nullptr;
    std::shared_ptr<mcam::IImageBuffer> pOut2 = nullptr;
    std::shared_ptr<mcam::IImageBuffer> wrap = nullptr;

    allocIO(inputMode, outputNum, inlineWarp, pF0, pF1, pME, pOut, pOut2, wrap);

    LOGD("out buffer: %p", pOut.get());

    auto pInHalMeta = std::make_shared<NSCam::IMetadata>();
    auto pInAppMeta = std::make_shared<NSCam::IMetadata>();
    auto pOutHalMeta = std::make_shared<NSCam::IMetadata>();
    auto pOutAppMeta = std::make_shared<NSCam::IMetadata>();

    char path[256] = {};
    snprintf(path, sizeof(path), "/sdcard/vrp_input_real/hal_meta-%02d.dump",
             i);
    readMetaFromFile(pInHalMeta, path);
    snprintf(path, sizeof(path), "/sdcard/vrp_input_real/app_meta-%02d.dump",
             i);
    readMetaFromFile(pInAppMeta, path);

    // prepare NSCam::Vrp::Request
    pf->sensorId = 0;
    pf->inputMain = pF0;
    pf->inputScaled0 = pF1;
    pf->inputStat0 = pME;
    pf->inputTStat0 = (pME_prev) ? pME_prev : (pME) ? pME->clone() : nullptr;
    pME_prev = (pME) ? pME->clone() : nullptr;
    pf->inputWarpMap = wrap;
    pf->outputMain = pOut;
    pf->outputMain2 = pOut2;
    pf->inputHalMeta = pInHalMeta;
    pf->inputAppMeta = pInAppMeta;
    pf->outputHalMeta = pOutHalMeta;
    pf->outputAppMeta = pOutAppMeta;
    pf->descriptor.outputROI = MRect(MPoint(0, 0), pOut->getImgSize());
    if (pOut2)
      pf->descriptor.outputROI2 = MRect(MPoint(0, 0), pOut2->getImgSize());
    auto req = std::make_shared<NSCam::Vrp::Request>();
    req->perframe = std::move(pf);
    req->requestId = i + 1;  // (optional) compose request ID
    req->priv = reinterpret_cast<void*>(1000 + i);  // private void* field to
                                                    // caller
    // enque to VRP
    vp->enque(req);

    std::this_thread::sleep_for(std::chrono::milliseconds(33));
  }
  cb->waitFinished(TIMEOUT);
}

// VRPTest is parameterized test.
// It need to bed initialized with INSTANTIATE_TEST_SUITE_P
// Command should be
// "test_vrp_callback --gtest_filter=VRPTest/VRPTest.testCallback/371"
TEST_P(VRPTest, testCallback) {
  auto param = GetParam();
  int inputMode = std::get<0>(param);
  int inputRes = std::get<1>(param);
  int dsMode = std::get<2>(param);
  int inlineWarp = std::get<3>(param);
  int outputNum = std::get<4>(param);
  int enablePQ = std::get<5>(param);
  int feature = std::get<6>(param);
  userInputParam inputParam {
    inputMode,
    inputRes,
    dsMode,
    inlineWarp,
    outputNum,
    enablePQ,
    feature
  };
  testBody(inputParam);
}

// BaseVRPTest is non-parameterized test
// It is manual input the parameters by user
// Command should be
// "test_vrp_callback --gtest_filter=BaseVRPTest.testManual"
TEST_F(BaseVRPTest, testManual) {
  userInputParam param;
  std::cout << "Manual mode" << std::endl;
  std::cout << "inputMode (1: F0, 2: F0_F1, 3: F0_F1_ME) : ";
  std::cin >> param.inputMode;
  std::cout << "input_res (1: HD, 2: FHD, 3: 4K) : ";
  std::cin >> param.input_res;
  std::cout << "ds_mode (2: down2, 4:down4, 42:down42) : ";
  std::cin >> param.ds_mode;
  std::cout << "en_inline (0: disable, 1: enable) : ";
  std::cin >> param.en_inline;
  std::cout << "output_num (1, 2) : ";
  std::cin >> param.output_num;
  std::cout << "en_pq (0: disable, 1: enable) : ";
  std::cin >> param.en_pq;
  std::cout << "feature (1: NORMAL MCNR, 2: LOW LATENCY MCNR) : ";
  std::cin >> param.feature;
  testBody(param);
}

INSTANTIATE_TEST_SUITE_P(VRPTest,
                         VRPTest,
                         testing::Combine(testing::ValuesIn(INPUT_MODE),
                                          testing::ValuesIn(INPUT_RES),
                                          testing::ValuesIn(DS_MODE),
                                          testing::ValuesIn(EN_INLINE),
                                          testing::ValuesIn(OUTPUT_NUM),
                                          testing::ValuesIn(EN_PQ),
                                          testing::ValuesIn(FEATURE)));

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
