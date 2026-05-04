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

#include <features/yuvmcnr/v1/VideoReprocPipePureHwme.h>

#include <mtkcam-interfaces/feature/mcnr/MCNRRule.h>

#include <memory>
#include <utility>
#include <vector>

#define LOG_TAG "VRP-YUVMCNR-PURE-HWME"
#include "../../../inc/utils/VrpLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VRP_YUVMCNR_LT);

namespace NSCam {
namespace Vrp {

int VideoReprocPipePureHwme::config(std::shared_ptr<Config>&& cfg) {
  // this mutex would be locked twice
  std::lock_guard<std::recursive_mutex> l(mFuncLock);

  // leverage operations from base class
  auto err = VideoReprocPipeBase::validState_locked(CONFIG);
  if (cc_unlikely(err != E_OK))
      return err;
  if (cfg == nullptr || cfg->fid != FID_PURE_HWME)
    return E_INVALID_FID;

  if (ConfigCheckRulePureHwme check; !check(cfg.get())) {
    // assert and restart the process
    LOGA("config setting is wrong!");
    return E_WRONG_CONFIG;
  }

  mConfig = std::move(cfg);

  VideoReprocPipeBase::transitState_locked(CONFIG);
  return E_OK;
}

void VideoReprocPipePureHwme::processRequest(
  std::shared_ptr<Request>&& request) {
  // start to process
  {
    std::lock_guard<std::mutex> lk(mInProcessLock);
    mInProcessdRequest = std::move(request);
  }

  // check Perframe setting
  {
    PerframeYuvMcnr* pf =
      static_cast<PerframeYuvMcnr*>(mInProcessdRequest->perframe.get());
    ConfigYuvMcnr* config = static_cast<ConfigYuvMcnr*>(mConfig.get());
    if (PerframeCheckRuleHwme check; !check(pf, config)) {
      // return and callback error
      LOGE("request %d setting is wrong, callback error result",
            mInProcessdRequest->requestId);

      finishRequest(mInProcessdRequest, Response::FAILED);

      flushBufferCache();
      mInProcessdRequest = nullptr;
      mPrevRequest = nullptr;

      return;
    }

    pf->initResStatus();
  }
  // int err = process(mInProcessdRequest.get());  // execute
  int err = mP2ANode->runP2(mInProcessdRequest);
}

using RequestPtr = std::shared_ptr<Request>;

void VideoReprocPipePureHwme::finishRequest(std::shared_ptr<Request> request,
                                            Response::Status status, bool) {
  std::vector<std::shared_ptr<mcam::IImageBufferHeap>> completedBufs;

  auto pf = static_cast<PerframeYuvMcnr*>(request->perframe.get());

#define PUSH(name, resId)                                                 \
  if (pf->name) {                                                         \
    completedBufs.push_back(pf->name->getImageBufferHeap());              \
    pf->markResStatus(PerframeYuvMcnr::resId, PerframeYuvMcnr::FINISHED); \
  }

  PUSH(inputStat0, IN_STAT0);
  PUSH(inputStat1, IN_STAT1);
  PUSH(inputTStat0, IN_TSTAT0);
  PUSH(inputTStat1, IN_TSTAT1);
  PUSH(outputMmap, OUT_MMAP);

#undef PUSH

  // compose Response
  auto resp    = std::make_shared<Response>();
  resp->status = status;
  resp->pMetaRet = pf->outputAppMeta;
  resp->pMetaHal = pf->outputHalMeta;
  resp->bCompleted = true;
  resp->bLastMeta = true;
  resp->completedBufs = completedBufs;
  resp->req = std::move(request);

  pf->markResStatus(PerframeYuvMcnr::IN_META_APP, PerframeYuvMcnr::FINISHED);
  pf->markResStatus(PerframeYuvMcnr::IN_META_HAL, PerframeYuvMcnr::FINISHED);
  pf->markResStatus(PerframeYuvMcnr::OUT_META_APP, PerframeYuvMcnr::FINISHED);
  pf->markResStatus(PerframeYuvMcnr::OUT_META_HAL, PerframeYuvMcnr::FINISHED);

  pf->releaseUnusedResource();
  onRequestProcessed(std::move(resp));
}

bool VideoReprocPipePureHwme::ConfigCheckRulePureHwme::
operator()(const Config* cfg) {
  bool ret = true;
  const ConfigPureHwme* const config = static_cast<const ConfigPureHwme*>(cfg);
  ret = checkSensorIds(config) && ret;
  ret = checkMasterId(config) && ret;
  ret = checkInputs(config) && ret;
  ret = checkOutputs(config) && ret;
  ret = checkIOSize(config) && ret;
  return ret;
}

#define CHECK_INPUT(input)                                       \
[this, &cfg]() -> bool {                                         \
  bool ret = false;                                              \
  const auto& pInfo = cfg->mInStreamMap.at(cfg->masterId).input; \
  if (!pInfo) {                                                  \
    os << #input << " is nullptr | ";                            \
    return ret;                                                  \
  } else if (pInfo->getImgFormat() != eImgFmt_Y8) {              \
    os << #input << " must be eImgFmt_Y8 | ";                    \
  } else {                                                       \
    ret = true;                                                  \
  }                                                              \
  const auto& masterSize = pInfo->getImgSize();                  \
  for (const auto [_, streams] : cfg->mInStreamMap) {            \
    bool same = masterSize == streams.input->getImgSize();       \
    ret = same && ret;                                           \
    if (!same) {                                                 \
      os << "all input size must the same as master size | ";    \
      break;                                                     \
    }                                                            \
  }                                                              \
  return ret;                                                    \
}()

bool VideoReprocPipePureHwme::ConfigCheckRulePureHwme::
checkInputs(const ConfigPureHwme* cfg) {
  bool ret = true;
  ret = CHECK_INPUT(inputStat0) && ret;
  ret = CHECK_INPUT(inputTStat0) && ret;
  ret = CHECK_INPUT(inputStat1) && ret;
  ret = CHECK_INPUT(inputTStat1) && ret;
  const auto str = os.str();
  if (!ret) LOGE("%s", str.c_str());
  return ret;
}

#undef CHECK_INPUT

bool VideoReprocPipePureHwme::ConfigCheckRulePureHwme::
checkOutputs(const ConfigPureHwme* cfg) {
  bool ret = false;
  const auto& pInfo = cfg->outputMmap;
  if (!pInfo) {
    os << "outputMmap is nullptr | ";
  } else if (pInfo->getImgFormat() != eImgFmt_WARP_2PLANE) {
    os << "outputMmap must be eImgFmt_WARP_2PLANE | ";
  } else {
    ret = true;
  }
  return ret;
}

#define CHECK_L0(l0)                                                \
[this, &cfg]() -> bool {                                            \
  bool ret = false;                                                 \
  const auto& pInfo = cfg->mInStreamMap.at(cfg->masterId).l0;       \
  const auto& size = pInfo->getImgSize();                           \
  constexpr size_t n = 256;                                         \
  char str[n] = "";                                                 \
  const MSize& maxMESize = MCNR::getMaxMESize();                    \
  if (size.w > maxMESize.w || size.h > maxMESize.h) {               \
    auto _ = std::snprintf(str, n,                                  \
      "%s(%dx%d) must smaller than %dx%d | ",                       \
      #l0, size.w, size.h, maxMESize.w, maxMESize.h);               \
  } else if ((size.w & 0xf) || (size.h & 0xf)) {                    \
    auto _ = std::snprintf(str, n, "%s(%dx%d) must 16-aligned | ",  \
      #l0, size.w, size.h);                                         \
  } else {                                                          \
    ret = true;                                                     \
  }                                                                 \
  os << str;                                                        \
  return ret;                                                       \
}()

#define CHECK_L1(l0, l1)                                                     \
[this, &cfg]() -> bool {                                                     \
  bool ret = false;                                                          \
  const auto& l0Size = cfg->mInStreamMap.at(cfg->masterId).l0->getImgSize(); \
  const auto& l1Size = cfg->mInStreamMap.at(cfg->masterId).l1->getImgSize(); \
  const auto& expected = MCNR::calcMEL1Size(l0Size);                         \
  if (l1Size != expected) {                                                  \
    constexpr size_t n = 256;                                                \
    char str[n] = "";                                                        \
    auto _ = std::snprintf(str, n, "%s(%dx%d), %s(%dx%d) must be %dx%d | ",  \
      #l0, l0Size.w, l0Size.h, #l1, l1Size.w, l1Size.h,                      \
      expected.w, expected.h);                                               \
    os << str;                                                               \
  } else {                                                                   \
    ret = true;                                                              \
  }                                                                          \
  return ret;                                                                \
}()

#define CHECK_EQUAL(curr, prev)                                               \
[this, &cfg]() -> bool {                                                      \
  bool ret = false;                                                           \
  const auto& cSize = cfg->mInStreamMap.at(cfg->masterId).curr->getImgSize(); \
  const auto& pSize = cfg->mInStreamMap.at(cfg->masterId).prev->getImgSize(); \
  if (cSize != pSize) {                                                       \
    constexpr size_t n = 256;                                                 \
    char str[n] = "";                                                         \
    auto _ = std::snprintf(str, n,                                            \
      "%s(%dx%d), %s(%dx%d) must be the same | ",                             \
      #curr, cSize.w, cSize.h, #prev, pSize.w, pSize.h);                      \
    os << str;                                                                \
  } else {                                                                    \
    ret = true;                                                               \
  }                                                                           \
  return ret;                                                                 \
}()

#define CHECK_MMAP(l0)                                                       \
[this, &cfg]() -> bool {                                                     \
  bool ret = false;                                                          \
  const auto& l0Size = cfg->mInStreamMap.at(cfg->masterId).l0->getImgSize(); \
  const auto& mmapSize = cfg->outputMmap->getImgSize();                      \
  const auto& expected = MCNR::calcMEMMAPSize(l0Size);                       \
  if (mmapSize != expected) {                                                \
    constexpr size_t n = 256;                                                \
    char str[n] = "";                                                        \
    auto _ = std::snprintf(str, n,                                           \
      "%s(%dx%d), outputMmap(%dx%d) must be %dx%d | ",                       \
      #l0, l0Size.w, l0Size.h, mmapSize.w, mmapSize.h,                       \
      expected.w, expected.h);                                               \
    os << str;                                                               \
  } else {                                                                   \
    ret = true;                                                              \
  }                                                                          \
  return ret;                                                                \
}()

bool VideoReprocPipePureHwme::ConfigCheckRulePureHwme::
checkIOSize(const ConfigPureHwme* cfg) {
  bool ret = true;
  ret = CHECK_L0(inputStat0) && ret;
  ret = CHECK_L0(inputTStat0) && ret;
  ret = CHECK_L1(inputStat0, inputStat1) && ret;
  ret = CHECK_L1(inputTStat0, inputTStat1) && ret;
  ret = CHECK_EQUAL(inputStat0, inputTStat0) && ret;
  ret = CHECK_EQUAL(inputStat1, inputTStat1) && ret;
  ret = CHECK_MMAP(inputStat0) && ret;
  return ret;
}

#undef CHECK_MMAP
#undef CHECK_EQUAL
#undef CHECK_L1
#undef CHECK_L0

bool VideoReprocPipePureHwme::PerframeCheckRuleHwme::
operator()(const PerframeYuvMcnr* frame, const ConfigYuvMcnr* config) {
  bool ret = true;
  ret = checkIO(frame, config) && ret;
  ret = checkMeta(frame) && ret;
  const auto str = os.str();
  if (!ret) LOGE("%s", str.c_str());
  return ret;
}

bool VideoReprocPipePureHwme::PerframeCheckRuleHwme::
checkIO(const PerframeYuvMcnr* frame, const ConfigYuvMcnr* config) {
  bool ret = true;
  auto VALIDATE_STREAM =
    [this](mcam::IImageBuffer* reqstream,
      IImageStreamInfo* cfgstream, const char* str, bool must) -> bool {
    if (must && reqstream == nullptr) {
      os << str << " should be given | ";
      return false;
    }
    if (cfgstream != nullptr && reqstream != nullptr &&
      reqstream->getImgSize() != cfgstream->getImgSize()) {
      os << str << " request size(" << reqstream->getImgSize().w << "x"
         << reqstream->getImgSize().h << ") must be the same as config("
         << cfgstream->getImgSize().w << "x" << cfgstream->getImgSize().h
         << ") | ";
      return false;
    }
    if (cfgstream != nullptr && reqstream != nullptr &&
      reqstream->getImgFormat() != cfgstream->getImgFormat()) {
      os << str << " request input format(" << reqstream->getImgFormat()
         << ") must be the same as config(" << cfgstream->getImgFormat()
         << ") | ";
      return false;
    }
    if (reqstream != nullptr && reqstream->getBufStridesInBytes(0) & 0xf) {
      os << str << " request input stride("
         << reqstream->getBufStridesInBytes(0) << ") must align 16 bytes | ";
      return false;
    }
    return true;
  };

#define F_VALIDATE_STREAM(stream) {                                        \
  auto& inStreams = config->mInStreamMap.at(frame->sensorId);              \
  auto& stream = inStreams.stream;                                         \
  ret = VALIDATE_STREAM(                                                   \
    frame->stream.get(), stream.get(), #stream, stream != nullptr) && ret; \
}

  F_VALIDATE_STREAM(inputStat0);
  F_VALIDATE_STREAM(inputTStat0);
  F_VALIDATE_STREAM(inputStat1);
  F_VALIDATE_STREAM(inputTStat1);

#undef F_VALIDATE_STREAM

  ret = VALIDATE_STREAM(frame->outputMmap.get(), config->outputMmap.get(),
                        "outputMmap", config->outputMmap != nullptr);

  ret = [this, &frame]() {
    bool ret = true;
    const auto& pBuf = frame->outputMmap;
    const auto& count = pBuf->getPlaneCount();
    if (pBuf->getPlaneCount() != 2) {
      os << "outputMmap request output plane count must be 2, but "
         << count << " | ";
      ret = false;
    }
    const auto& stride = pBuf->getBufStridesInBytes(0);
    const auto& expected = ((pBuf->getImgSize().w) *
                            (pBuf->getPlaneBitsPerPixel(0) >> 3) + 0xf) & ~0xf;
    if (stride != expected) {
      os << "outputMmap request stride must be " << expected
         << ", but " << stride << " | ";
      ret = false;
    }
    return ret;
  }() && ret;

  return ret;
}

};  // namespace Vrp
};  // namespace NSCam
