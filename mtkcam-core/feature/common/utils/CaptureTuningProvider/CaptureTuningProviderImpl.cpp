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

#define LOG_TAG "CaptureTuningProvider"

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>
#include <mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h>

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <ITuningDataProvider.h>
#include <tuning_mapping/cam_idx_struct_ext.h>
#include <tuning_mapping/cam_idx_struct_sw_top_ctrl.h>

#include <map>
#include <mutex>
#include <memory>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

using mtk::isphal::v1::ITuningDataProvider;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

class CaptureTuningProvider::CaptureTuningProviderImpl {
 public:
  class Data {
   public:
    Data() {}
    virtual ~Data() {}
  };
  template<typename T> class TData : public Data {
   public:
    TData() {data_ = std::make_shared<T>();}
    ~TData() {
        MY_LOGD("~TData, size = %zu", sizeof(T));
    }
    std::shared_ptr<T> get() {return data_;}
   private:
    std::shared_ptr<T> data_;
  };

 public:
  explicit CaptureTuningProviderImpl(MINT32 sensor_id);
  ~CaptureTuningProviderImpl() {}

  template<typename T> std::shared_ptr<T> query(
          const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO &qry, MBOOL force);

  template<typename T> std::shared_ptr<T> get();

  void getLatestMappingInfo(CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO &qry);

 private:
  MINT32 sensor_id_;
  MINT32 sensor_dev_;

  std::shared_ptr<ITuningDataProvider> provider_;

  std::mutex lk_;
  std::map<NSIspTuning::EModuleDB_T, std::shared_ptr<Data>> data_;
  std::map<NSIspTuning::SW_TOP_DB_MODULE, std::shared_ptr<Data>> top_ctrl_;
};  // class CaptureTuningProviderImpl


CaptureTuningProvider::CaptureTuningProviderImpl::
CaptureTuningProviderImpl(MINT32 sensor_id)
  : sensor_id_(sensor_id) {
  // get sensor dev
  auto sensor_list = IHalSensorList::get();
  if (sensor_list == nullptr) {
    MY_LOGF("fail to get hal sensor list");
  }
  sensor_dev_ = sensor_list->querySensorDevIdx(sensor_id_);

  // create ITuningDataProvider
  provider_ = ITuningDataProvider::createInstance(
          sensor_id_, sensor_dev_, 0);
}

void
CaptureTuningProvider::CaptureTuningProviderImpl::
getLatestMappingInfo(CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO &qry) {
  // create Idx Mgr
  auto idx_mgr = IdxMgr::createInstance(sensor_dev_);

  // get latest mapping info
  idx_mgr->getLatestMappingInfo(sensor_dev_, qry);
  return;
}

CaptureTuningProvider::
CaptureTuningProvider(MINT32 sensor_id) {
  provider_ = std::make_unique<CaptureTuningProviderImpl>(sensor_id);
}

CaptureTuningProvider::~CaptureTuningProvider() {
}

template<typename T> std::shared_ptr<T>
CaptureTuningProvider::query(const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO &qry,
        MBOOL force) {
  return provider_->query<T>(qry, force);
}

template<typename T> std::shared_ptr<T>
CaptureTuningProvider::query(NSCam::IMetadata* hal_meta,
        NSIspTuning::EStage_T stage,
        MBOOL force,
        NSCam::IMetadata* app_meta) {
  CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO qry;
  IMetadata::Memory qry_info;
  if (IMetadata::getEntry<IMetadata::Memory>(hal_meta,
       MTK_ISP_ATMS_MAPPING_INFO_WITH_SYSTEM_INFO, qry_info)) {
    memcpy(&qry, qry_info.editArray(),
            sizeof(CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO));
  } else {
    MY_LOGW("cannot parse MTK_ISP_ATMS_MAPPING_INFO_WITH_SYSTEM_INFO, "
            "use latest mapping info instead");
    provider_->getLatestMappingInfo(qry);
  }

  MINT64 feature = 0;
  if (!IMetadata::getEntry<MINT64>(hal_meta,
          MTK_TUNING_FEATURE_CAPTURE_HINT, feature)) {
    MY_LOGF("cannot parse MTK_TUNING_FEATURE_CAPTURE_HINT");
  }

  qry.mapping_info.eFeature = static_cast<NSIspTuning::EFeature_T>(feature);
  qry.mapping_info.eStage = stage;
  qry.mapping_info.eAction = EAction_Capture;

  if (app_meta != nullptr) {
    app_meta->burstRead([&](const IMetadata::BurstEntry &entry) {
      std::vector<int32_t> v_custom_feature;
      int err =
        entry.readEntries<int32_t>(MTK_CONTROL_CAPTURE_HINT_FOR_CUSTOM_TUNING,
                                   v_custom_feature);
      MY_LOGD("v_custom_feature size:%zu", v_custom_feature.size());
      if (v_custom_feature.size() > 0) {
        qry.mapping_info.eCustomFeature =
          static_cast<NSIspTuning::ECustomFeature_T>(v_custom_feature.at(0));
      }
      if (v_custom_feature.size() > 1) {
        qry.mapping_info.eCustomFeature2 =
          static_cast<NSIspTuning::ECustomFeature2_T>(v_custom_feature.at(1));
      }
      return 0;
    });
  }

  MY_LOGD("query tuning with feature:%lld, stage:%lld, flash:%u force:%u"
          "custom feature:%d, custom feature2:%d",
          feature, static_cast<MINT64>(stage), qry.mapping_info.eFlash, force,
          qry.mapping_info.eCustomFeature,
          qry.mapping_info.eCustomFeature2);

  return provider_->query<T>(qry, force);
}

template<typename T> std::shared_ptr<T>
CaptureTuningProvider::query(NSIspTuning::EFeature_T feature,
        NSIspTuning::EStage_T stage,
        NSIspTuning::EFlash_T flash,
        MBOOL force,
        int sensorMode) {
  CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO qry;

  provider_->getLatestMappingInfo(qry);
  qry.mapping_info.eFeature = feature;
  qry.mapping_info.eStage = stage;
  qry.mapping_info.eAction = EAction_Capture;
  qry.mapping_info.eFlash = flash;
  if (sensorMode >= 0)
    qry.mapping_info.eSensorMode =
        static_cast<NSIspTuning::ESensorMode_T>(sensorMode);

  MY_LOGD("query tuning with feature:%u, stage:%u, flash:%u, force:%u, "
          "sensorMode:%d",
          feature, stage, flash, force, qry.mapping_info.eSensorMode);

  return provider_->query<T>(qry, force);
}

template<typename T> std::shared_ptr<T>
CaptureTuningProvider::get() {
  return provider_->get<T>();
}

#define DECLARE_TEMPLATE_FUNC(TYPE, ENUM)                                    \
  template<> std::shared_ptr<TYPE> CaptureTuningProvider::                   \
                   CaptureTuningProviderImpl::                               \
                   query<TYPE>(const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO &qry, \
                               MBOOL force) {                                \
                     std::lock_guard<std::mutex> lk(lk_);                    \
                     auto f = data_.find(ENUM);                              \
                     if (f != data_.end() && force == MFALSE) {              \
                       auto t_data =                                         \
                         reinterpret_cast<TData<TYPE>*>(f->second.get());    \
                       return t_data->get();                                 \
                     }                                                       \
                     auto size = sizeof(TYPE);                               \
                     std::shared_ptr<Data> data =                            \
                       std::make_shared<TData<TYPE>>();                      \
                     auto t_data =                                           \
                         reinterpret_cast<TData<TYPE>*>(data.get());         \
                     provider_->readDataForFeature(                          \
                             static_cast<void*>(t_data->get().get()),        \
                             size, ENUM, qry);                               \
                     if (f == data_.end()) {                                 \
                       MY_LOGD("insert module:%d size:%zu",                   \
                               static_cast<MINT32>(ENUM), size);             \
                       data_.emplace(ENUM, data);                            \
                     } else {                                                \
                       MY_LOGD("replace module:%d size:%zu",                  \
                               static_cast<MINT32>(ENUM), size);             \
                       f->second = data;                                     \
                     }                                                       \
                     return t_data->get();                                   \
                   }                                                         \
  template<> std::shared_ptr<TYPE> CaptureTuningProvider::                   \
                   CaptureTuningProviderImpl::get<TYPE>() {                  \
                     std::lock_guard<std::mutex> lk(lk_);                    \
                     auto f = data_.find(ENUM);                              \
                     if (f != data_.end()) {                                 \
                       auto t_data =                                         \
                         reinterpret_cast<TData<TYPE>*>(f->second.get());    \
                       return t_data->get();                                 \
                     } else {                                                \
                       MY_LOGF("did not query module:%d before get", ENUM);  \
                       return nullptr;                                       \
                     }                                                       \
                   }                                                         \
  template std::shared_ptr<TYPE> CaptureTuningProvider::                     \
                 CaptureTuningProvider::                                     \
                 query(const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO &qry,         \
                       MBOOL force);                                         \
  template std::shared_ptr<TYPE> CaptureTuningProvider::                     \
                 CaptureTuningProvider::                                     \
                 query(NSCam::IMetadata* hal_meta,                           \
                       NSIspTuning::EStage_T stage, MBOOL force,             \
                       NSCam::IMetadata* app_meta);                          \
  template std::shared_ptr<TYPE> CaptureTuningProvider::                     \
                 CaptureTuningProvider::                                     \
                 query(NSIspTuning::EFeature_T feature,                      \
                       NSIspTuning::EStage_T stage,                          \
                       NSIspTuning::EFlash_T flash,                          \
                       MBOOL force,                                          \
                       int sensorMode);                                      \
  template std::shared_ptr<TYPE> CaptureTuningProvider::                     \
                 CaptureTuningProvider::get();


#define DECLARE_TEMPLATE_FUNC_TC(TYPE, ENUM)                                 \
  template<> std::shared_ptr<TYPE> CaptureTuningProvider::                   \
                   CaptureTuningProviderImpl::                               \
                   query<TYPE>(const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO &qry, \
                               MBOOL force) {                                \
                     std::lock_guard<std::mutex> lk(lk_);                    \
                     auto f = top_ctrl_.find(ENUM);                          \
                     if (f != top_ctrl_.end() && force == MFALSE) {          \
                       auto t_data =                                         \
                         reinterpret_cast<TData<TYPE>*>(f->second.get());    \
                       return t_data->get();                                 \
                     }                                                       \
                     auto size = sizeof(TYPE);                               \
                     std::shared_ptr<Data> data =                            \
                       std::make_shared<TData<TYPE>>();                      \
                     auto t_data =                                           \
                         reinterpret_cast<TData<TYPE>*>(data.get());         \
                     provider_->readDataForFeature(                          \
                             static_cast<void*>(t_data->get().get()),        \
                             size, ENUM, qry);                               \
                     if (f == top_ctrl_.end()) {                             \
                       MY_LOGD("insert module:%d size:%zu",                  \
                               static_cast<MINT32>(ENUM), size);             \
                       top_ctrl_.emplace(ENUM, data);                        \
                     } else {                                                \
                       MY_LOGD("replace module:%d size:%zu",                 \
                               static_cast<MINT32>(ENUM), size);             \
                       f->second = data;                                     \
                     }                                                       \
                     return t_data->get();                                   \
                   }                                                         \
  template<> std::shared_ptr<TYPE> CaptureTuningProvider::                   \
                   CaptureTuningProviderImpl::get<TYPE>() {                  \
                     std::lock_guard<std::mutex> lk(lk_);                    \
                     auto f = top_ctrl_.find(ENUM);                          \
                     if (f != top_ctrl_.end()) {                             \
                       auto t_data =                                         \
                         reinterpret_cast<TData<TYPE>*>(f->second.get());    \
                       return t_data->get();                                 \
                     } else {                                                \
                       MY_LOGF("did not query module:%d before get", ENUM);  \
                       return nullptr;                                       \
                     }                                                       \
                   }                                                         \
  template std::shared_ptr<TYPE> CaptureTuningProvider::                     \
                 CaptureTuningProvider::                                     \
                 query(const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO &qry,         \
                       MBOOL force);                                         \
  template std::shared_ptr<TYPE> CaptureTuningProvider::                     \
                 CaptureTuningProvider::                                     \
                 query(NSCam::IMetadata* hal_meta,                           \
                       NSIspTuning::EStage_T stage, MBOOL force,             \
                       NSCam::IMetadata* app_meta);                          \
  template std::shared_ptr<TYPE> CaptureTuningProvider::                     \
                 CaptureTuningProvider::                                     \
                 query(NSIspTuning::EFeature_T feature,                      \
                       NSIspTuning::EStage_T stage,                          \
                       NSIspTuning::EFlash_T flash,                          \
                       MBOOL force,                                          \
                       int sensorMode);                                      \
  template std::shared_ptr<TYPE> CaptureTuningProvider::                     \
                 CaptureTuningProvider::get();

#include "./camera_custom_feature_capture_tuning.h"

};  // namespace NSCapture
};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
