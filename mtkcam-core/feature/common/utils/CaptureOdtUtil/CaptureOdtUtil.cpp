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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "CaptureOdtUtil"

#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <memory>
#include <fstream>

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define ODT_USAGE (mcam::eBUFFER_USAGE_SW_READ_OFTEN |      \
                   mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |     \
                   mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE)

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_UTILS);

using NSCam::TuningUtils::IOdtUtils;
using NSCam::TuningUtils::eModule;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

class CaptureOdtUtil::CaptureOdtUtilImpl {
 public:
  explicit CaptureOdtUtilImpl(uint32_t sensor_id) {
    odt_ = IOdtUtils::getInstance(sensor_id);
  }

  bool is_enable() {
    return odt_->is_enable();
  }

  bool readImage(mcam::IImageBuffer *img,
    eModule module, int32_t stage,
    uint32_t index, int32_t layer, int32_t action) {
    // check if ODT
    if (is_enable() == false) {
      return true;
    }

    // find file path
    auto info = odt_->get_cfg_info(module, stage, index, layer, action);
    if (info.error != NSCam::TuningUtils::kOK) {
      MY_LOGE("invalid info:%d", static_cast<int32_t>(info.error));
      return false;
    }

    // check if img valid
    if (img == nullptr) {
      MY_LOGE("img is nullptr");
      return false;
    }

    MY_LOGD("read %s", info.file_path.c_str());

    // read back image buffer
    bool ret = true;
    if (img->unlockBuf(LOG_TAG) == MFALSE) {
      MY_LOGE("fail to unlock buffer");
      return false;
    }

    if (img->loadFromFile(info.file_path.c_str()) == MFALSE) {
      MY_LOGE("cannot loadFromFile:%s", info.file_path.c_str());
      ret = false;
    }

    if (img->lockBuf(LOG_TAG, ODT_USAGE) == MFALSE) {
      MY_LOGE("fail to lock buffer");
      ret = false;
    }

    if (img->syncCache() == MFALSE) {
      MY_LOGE("fail to cache flush");
      ret = false;
    }

    return ret;
  }

  bool readData(void *data, size_t size,
    eModule module, int32_t stage,
    uint32_t index, int32_t layer, int32_t action) {
    // check if ODT
    if (is_enable() == false) {
      return true;
    }

    // find file path
    auto info = odt_->get_cfg_info(module, stage, index, layer, action);
    if (info.error != NSCam::TuningUtils::kOK) {
      MY_LOGE("invalid info:%d", static_cast<int32_t>(info.error));
      return false;
    }

    // check if img valid
    if (data == nullptr) {
      MY_LOGE("data is nullptr");
      return false;
    }

    MY_LOGD("read %s", info.file_path.c_str());

    std::ifstream file(info.file_path.c_str());
    if (!file) {
      MY_LOGE("cannot read file");
      return false;
    }

    // get file size
    file.seekg(0, file.end);
    size_t file_size = file.tellg();
    file.seekg(0, file.beg);

    if (size != file_size) {
      MY_LOGE("%s size mis-match %zu vs %zu",
              info.file_path.c_str(), size, file_size);
      return false;
    }

    // read & close file
    file.read(reinterpret_cast<char*>(data), size);
    file.close();

    return true;
  }

 private:
  std::shared_ptr<IOdtUtils> odt_;
};  // class CaptureOdtUtilImpl


bool CaptureOdtUtil::is_enable() {
  return impl_->is_enable();
}

bool CaptureOdtUtil::readImage(mcam::IImageBuffer *img, eModule module,
        int32_t stage, uint32_t index, int32_t layer, int32_t action) {
  return impl_->readImage(img, module, stage, index, layer, action);
}

bool CaptureOdtUtil::readData(void *data, size_t size, eModule module,
        int32_t stage, uint32_t index, int32_t layer, int32_t action) {
  return impl_->readData(data, size, module, stage, index, layer, action);
}

CaptureOdtUtil::CaptureOdtUtil(uint32_t sensor_id) {
  impl_ = std::make_unique<CaptureOdtUtilImpl>(sensor_id);
}

CaptureOdtUtil::~CaptureOdtUtil() {
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
