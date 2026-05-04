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

#include "featurePipe/streaming/StreamingFeatureNode.h"

#include <memory>
#include <string>
#include <vector>

#define PIPE_CLASS_TAG "Node"
#define PIPE_TRACE TRACE_STREAMING_FEATURE_NODE
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

const char* StreamingFeatureDataHandler::ID2Name(DataID id) {
  return toName(id);
}

NodeSignal::NodeSignal() : mSignal(0), mStatus(0) {
  mLastEnqueTime = Timer::getTimeSpec();
}

NodeSignal::~NodeSignal() {}

MVOID NodeSignal::setSignal(Signal signal) {
  std::lock_guard<std::mutex> lock(mMutex);
  mSignal |= signal;
  mCondition.notify_all();
}

MVOID NodeSignal::clearSignal(Signal signal) {
  std::lock_guard<std::mutex> lock(mMutex);
  mSignal &= ~signal;
}

MBOOL NodeSignal::getSignal(Signal signal) {
  std::lock_guard<std::mutex> lock(mMutex);
  return (mSignal & signal);
}

MVOID NodeSignal::waitSignal(Signal signal) {
  std::unique_lock<std::mutex> lock(mMutex);
  while (!(mSignal & signal)) {
    mCondition.wait(lock);
  }
}

MVOID NodeSignal::setStatus(Status status) {
  std::lock_guard<std::mutex> lock(mMutex);
  mStatus |= status;
}

MVOID NodeSignal::clearStatus(Status status) {
  std::lock_guard<std::mutex> lock(mMutex);
  mStatus &= ~status;
}

MBOOL NodeSignal::getStatus(Status status) {
  std::lock_guard<std::mutex> lock(mMutex);
  return (mStatus & status);
}

MUINT32 NodeSignal::getIdleTimeMS() {
  std::lock_guard<std::mutex> lock(mMutex);
  timespec now = Timer::getTimeSpec();
  MUINT32 diffMs = Timer::diff(mLastEnqueTime, now);
  return diffMs;
}

MVOID NodeSignal::notifyEnque() {
  std::lock_guard<std::mutex> lock(mMutex);
  mLastEnqueTime = Timer::getTimeSpec();
  mStatus &= ~NodeSignal::STATUS_IN_FLUSH;
}

StreamingFeatureDataHandler::~StreamingFeatureDataHandler() {}

StreamingFeatureNode::StreamingFeatureNode(const char* name)
    : CamCtmNode(name),
      mSensorIndex(-1),
      mNodeDebugLV(0),
      mPipeUsage(),
      mDebugScanLine(NULL),
      mHwAsyncTag(std::string(name) + " ImgStreamAsync") {}

StreamingFeatureNode::~StreamingFeatureNode() {
  if (mDebugScanLine) {
    mDebugScanLine->destroyInstance();
    mDebugScanLine = NULL;
  }
}

MBOOL StreamingFeatureNode::setName(const char* name) {
  return CamCtmNode<StreamingFeatureDataHandler>::setName(name);
}

MBOOL StreamingFeatureNode::onInit() {
  mNodeDebugLV = getFormattedPropertyValue("debug.%s", this->getName());
  mUsePerFrameSetting = NSP2Util::property_get_int32(KEY_USE_PER_FRAME_SETTING,
                                                     VAL_USE_PER_FRAME_SETTING);
  return MTRUE;
}

MVOID StreamingFeatureNode::setSensorIndex(MUINT32 sensorIndex) {
  mSensorIndex = sensorIndex;
}

MVOID StreamingFeatureNode::setPipeUsage(
    const StreamingFeaturePipeUsage& usage) {
  mPipeUsage = usage;
}

MVOID StreamingFeatureNode::setNodeSignal(
    const std::shared_ptr<NodeSignal>& nodeSignal) {
  mNodeSignal = nodeSignal;
}

MBOOL StreamingFeatureNode::dumpNddData(
    const TuningUtils::FILE_DUMP_NAMING_HINT& hint,
    const BasicImg& img,
    const TuningUtils::YUV_PORT& port,
    const char* str) {
  return img.mBuffer != NULL
             ? dumpNddData(hint, img.mBuffer->getBufPtr(), port, str)
             : MFALSE;
}

MBOOL StreamingFeatureNode::dumpNddData(
    const TuningUtils::FILE_DUMP_NAMING_HINT& hint,
    const ImgBuffer& img,
    const TuningUtils::YUV_PORT& port,
    const char* str) {
  return img != NULL ? dumpNddData(hint, img->getBufPtr(), port, str)
                     : MFALSE;
}

MBOOL StreamingFeatureNode::dumpNddData(TuningUtils::FILE_DUMP_NAMING_HINT hint,
                                        mcam::IImageBuffer* buffer,
                                        const TuningUtils::YUV_PORT& portIndex,
                                        const char* pUserStr) {
  if (buffer) {
    char fileName[256] = {0};
    extract(&hint, buffer);
    genFileName_YUV(fileName, sizeof(fileName), &hint, portIndex, pUserStr);

    MY_LOGD("dump to: %s", fileName);
    buffer->saveToFile(fileName);
  }
  return MTRUE;
}

IODemand StreamingFeatureNode::queryIODemand(const IOReqInfo& reqInfo,
                                             const IODemandHint& hint) {
  (void)reqInfo;
  (void)hint;
  return IODemand();
}

MBOOL StreamingFeatureNode::queryHasHWAbility() const {
  return MFALSE;
}

MVOID StreamingFeatureNode::setSyncCtrlWait(
    const std::shared_ptr<ISyncCtrl>& syncCtrl) {
  TRACE_FUNC_ENTER();
  (void)syncCtrl;
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeatureNode::setSyncCtrlSignal(
    const std::shared_ptr<ISyncCtrl>& syncCtrl) {
  TRACE_FUNC_ENTER();
  (void)syncCtrl;
  TRACE_FUNC_EXIT();
}

MVOID StreamingFeatureNode::drawScanLine(mcam::IImageBuffer* buffer) {
  if (mDebugScanLine == NULL) {
    mDebugScanLine = DebugScanLine::createInstance();
  }

  if (mDebugScanLine) {
    mDebugScanLine->drawScanLine(buffer->getImgSize().w, buffer->getImgSize().h,
                                 reinterpret_cast<void*>(buffer->getBufVA(0)),
                                 buffer->getBufSizeInBytes(0),
                                 buffer->getBufStridesInBytes(0));
  }
}

MVOID StreamingFeatureNode::enableDumpMask(
    const std::vector<DumpFilter>& vFilter,
    const char* postFix) {
  std::string prop = "vendor.debug.mask.";
  const char* name = this->getName();
  const char* post = (postFix != NULL) ? postFix : (name != NULL) ? name : "";
  prop += std::string(post);
  mDebugDumpMask = 0;
  MINT32 tmp = getPropertyValue(prop.c_str(), -1);
  MBOOL print = (tmp != -1);

  for (const DumpFilter& filter : vFilter) {
    mDebugDumpMask |= filter.defaultDump ? (1 << filter.index) : 0;
    if (print)
      MY_LOGI("%s %d=%s", name, (1 << filter.index), filter.name);
  }

  if (tmp != -1) {
    mDebugDumpMask = tmp;
  }
  MY_LOGI("%s current dumpMask(0x%x) prop(%s)", name, mDebugDumpMask,
          prop.c_str());
}

MBOOL StreamingFeatureNode::allowDump(MUINT8 maskIndex) const {
  return (mDebugDumpMask & (1 << maskIndex));
}

MBOOL StreamingFeatureNode::dumpNamedData(const RequestPtr& request,
                                          mcam::IImageBuffer* buffer,
                                          const PRINTF_ARGS_FN& argsFn) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  if (buffer) {
    MUINT32 stride, pbpp, ibpp, width, height, size;
    MINT format = buffer->getImgFormat();
    stride = buffer->getBufStridesInBytes(0);
    pbpp = buffer->getPlaneBitsPerPixel(0);
    ibpp = buffer->getImgBitsPerPixel();
    size = buffer->getBufSizeInBytes(0);
    pbpp = pbpp ? pbpp : 8;
    width = stride * 8 / pbpp;
    width = width ? width : 1;
    ibpp = ibpp ? ibpp : 8;
    height = size / width;
    if (buffer->getPlaneCount() == 1) {
      height = height * 8 / ibpp;
    }

    char path[256];
    char name[256];
    bool valid = (mySnprintf(name, sizeof(name), argsFn) >= 0);
    int res = snprintf(path, sizeof(path),
                       "/data/vendor/dump/%04d_r%04d_%s_-PW%dx%d_%dx%d.%s.bin",
                       request->mRequestNo, request->mRecordNo,
                       valid ? name : "error",
                       buffer->getImgSize().w, buffer->getImgSize().h, width,
                       height, Fmt2Name(format));
    MY_LOGE_IF((res < 0), "dump buf path snprintf FAIL");
    TRACE_FUNC("dump to %s", path);
    buffer->saveToFile(path);
    ret = MTRUE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MUINT32 StreamingFeatureNode::dumpData(const char* buffer,
                                       MUINT32 size,
                                       const char* filename) {
  uint32_t writeCount = 0;
  int fd = ::open(filename, O_RDWR | O_CREAT | O_TRUNC, S_IRWXU);
  if (fd < 0) {
    MY_LOGE("Cannot create file [%s]", filename);
  } else {
    for (int cnt = 0, nw = 0; writeCount < size; ++cnt) {
      nw = ::write(fd, buffer + writeCount, size - writeCount);
      if (nw < 0) {
        MY_LOGE("Cannot write to file [%s]", filename);
        break;
      }
      writeCount += nw;
    }
    ::close(fd);
  }
  return writeCount;
}

MBOOL StreamingFeatureNode::loadData(mcam::IImageBuffer* buffer,
                                     const char* filename) {
  MBOOL ret = MFALSE;
  if (buffer) {
    loadData(reinterpret_cast<char*>(buffer->getBufVA(0)), 0, filename);
    ret = MTRUE;
  }
  return MFALSE;
}

MUINT32 StreamingFeatureNode::loadData(char* buffer,
                                       size_t size,
                                       const char* filename) {
  uint32_t readCount = 0;
  int fd = ::open(filename, O_RDONLY);
  if (fd < 0) {
    MY_LOGE("Cannot open file [%s]", filename);
  } else {
    if (size == 0) {
      off_t readSize = ::lseek(fd, 0, SEEK_END);
      size = (readSize < 0) ? 0 : readSize;
      ::lseek(fd, 0, SEEK_SET);
    }
    for (int cnt = 0, nr = 0; readCount < size; ++cnt) {
      nr = ::read(fd, buffer + readCount, size - readCount);
      if (nr < 0) {
        MY_LOGE("Cannot read from file [%s]", filename);
        break;
      }
      readCount += nr;
    }
    ::close(fd);
  }
  return readCount;
}

MBOOL SFN_TYPE::isValid() const {
  return (mType == SFN_TYPE::UNI || mType == SFN_TYPE::DIV ||
          mType == SFN_TYPE::TWIN_P || mType == SFN_TYPE::TWIN_R);
}

MBOOL SFN_TYPE::isUni() const {
  return (mType == SFN_TYPE::UNI);
}

MBOOL SFN_TYPE::isDiv() const {
  return (mType == SFN_TYPE::DIV);
}

MBOOL SFN_TYPE::isTwinP() const {
  return (mType == SFN_TYPE::TWIN_P);
}

MBOOL SFN_TYPE::isTwinR() const {
  return (mType == SFN_TYPE::TWIN_R);
}

MBOOL SFN_TYPE::isPreview() const {
  return (mType == SFN_TYPE::TWIN_P || mType == SFN_TYPE::UNI);
}

MBOOL SFN_TYPE::isRecord() const {
  return (mType == SFN_TYPE::TWIN_R || mType == SFN_TYPE::UNI);
}

const char* SFN_TYPE::Type2Name() const {
  switch (mType) {
    case SFN_TYPE::UNI:
      return "SFN::UNI";
    case SFN_TYPE::DIV:
      return "SFN::DIV";
    case SFN_TYPE::TWIN_P:
      return "SFN::TWIN_P";
    case SFN_TYPE::TWIN_R:
      return "SFN::TWIN_R";
    case SFN_TYPE::BAD:
    default:
      return "SFN::BAD";
  }
}

const char* SFN_TYPE::getDumpPostfix() const {
  switch (mType) {
    case SFN_TYPE::UNI:
      return "uni";
    case SFN_TYPE::DIV:
      return "div";
    case SFN_TYPE::TWIN_P:
      return "disp";
    case SFN_TYPE::TWIN_R:
      return "rec";
    case SFN_TYPE::BAD:
    default:
      return "bad";
  }
}

MVOID StreamingFeatureNode::markNodeEnter(const RequestPtr& request) const {
  CAM_ULOG_ENTER(this, Utils::ULog::REQ_STR_FPIPE_REQUEST, request->mRequestNo);
}

MVOID StreamingFeatureNode::markNodeExit(const RequestPtr& request) const {
  CAM_ULOG_EXIT(this, Utils::ULog::REQ_STR_FPIPE_REQUEST, request->mRequestNo);
}

Utils::ULog::ULogTimeBombHandle StreamingFeatureNode::makeWatchDog(
    const RequestPtr& request,
    const char* dispatchKey) const {
  const int WARNMS = 1000, ABORTMS = 4000, MAXABORTBOUND = 4000;
  Utils::ULog::ULogTimeBombHandle ret = nullptr;
#if SUPPORT_WATCHDOG
  ret = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
      this, dispatchKey, WARNMS, ABORTMS, MAXABORTBOUND,
      "Frame %d has not dequed from driver", request->mRequestNo);
#endif
  return ret;
}

const char* toName(const StreamingFeatureNode* node) {
  return node ? node->getName() : "null";
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
