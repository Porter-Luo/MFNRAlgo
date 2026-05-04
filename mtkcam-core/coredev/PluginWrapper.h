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

#ifndef COREDEV_PLUGINWRAPPER_H_
#define COREDEV_PLUGINWRAPPER_H_
//
#ifdef WRAPPER_TAG
#undef WRAPPER_TAG
#endif
#define WRAPPER_TAG NSCam::Utils::ULog::MOD_FEATURE_SETTING_POLICY
//
#include <coredev/PluginWrapper_t.h>
//
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
//
#include <string>
#include <utility>
#include <vector>

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGV(WRAPPER_TAG, "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGD(WRAPPER_TAG, "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGI(WRAPPER_TAG, "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGW(WRAPPER_TAG, "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGE(WRAPPER_TAG, "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) \
  CAM_ULOG_FATAL(WRAPPER_TAG, "[%s] " fmt, __FUNCTION__, ##arg)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {
namespace policy {
namespace featuresetting_isp {
/******************************************************************************
 *
 ******************************************************************************/
template <typename TPlugin>
PluginWrapper<TPlugin>::PluginWrapper(
    const std::string& name,
    MUINT64 uSupportedFeatures,
    MINT32 uniqueKey)
    : mName(name)
    , mSupportedFeatures(uSupportedFeatures)
    , mUniqueKey(uniqueKey) {
  CAM_ULOG_APILIFE(WRAPPER_TAG);
  MY_LOGD("ctor:%p, name:%s, supportedFeatures:%#" PRIx64 ", uniqueKey:%d",
          this, mName.c_str(), mSupportedFeatures, mUniqueKey);
  mInstancePtr = TPlugin::getInstance(mUniqueKey);
  if (mInstancePtr) {
    mInterfacePtr = mInstancePtr->getInterface();
    auto& providers = mInstancePtr->getProviders(/*mSupportedFeatures*/);
    mProviderPtrsSortedByPriorty = providers;
    std::sort(
        mProviderPtrsSortedByPriorty.begin(),
        mProviderPtrsSortedByPriorty.end(),
        [](const ProviderPtr& p1, const ProviderPtr& p2) {
          return p1->property().mPriority > p2->property().mPriority;
        });

    for (auto& provider : mProviderPtrsSortedByPriorty) {
      const Property& property = provider->property();
      MY_LOGD(
          "find provider... name:%s, algo(%#" PRIx64 "), priority(0x%x)",
          property.mName, property.mFeatures, property.mPriority);
    }
  } else {
    MY_LOGW("cannot get instance for %s features strategy", mName.c_str());
  }
}

template <typename TPlugin>
PluginWrapper<TPlugin>::~PluginWrapper() {
  MY_LOGD("dtor:%p name:%s, uniqueKey:%d", this, mName.c_str(), mUniqueKey);
}

template <typename TPlugin>
auto PluginWrapper<TPlugin>::getName() const -> const std::string& {
  return mName;
}

template <typename TPlugin>
auto PluginWrapper<TPlugin>::isKeyFeatureExisting(
    MINT64 combinedKeyFeature,
    MINT64& keyFeature) const -> MBOOL {
  MINT8 keyFeatureIndex = 0;
  return tryGetKeyFeature(combinedKeyFeature, keyFeature, keyFeatureIndex);
}

template <typename TPlugin>
auto PluginWrapper<TPlugin>::tryGetKeyFeature(
    MINT64 combinedKeyFeature,
    MINT64& keyFeature,
    MINT8& keyFeatureIndex) const -> MBOOL {
  for (MUINT8 i = 0; i < mProviderPtrsSortedByPriorty.size(); i++) {
    auto providerPtr = mProviderPtrsSortedByPriorty.at(i);
    keyFeature = providerPtr->property().mFeatures;
    if ((keyFeature & combinedKeyFeature) != 0) {
      keyFeatureIndex = i;
      return MTRUE;
    }
  }

  // if no plugin found, must hint no feature be chose.
  keyFeature = 0;
  keyFeatureIndex = 0;
  return MFALSE;
}

template <typename TPlugin>
auto PluginWrapper<TPlugin>::getProvider(
    MINT64 combinedKeyFeature,
    MINT64& keyFeature) -> ProviderPtr {
  MINT8 keyFeatureIndex = 0;
  return tryGetKeyFeature(
          combinedKeyFeature, keyFeature, keyFeatureIndex)
      ? mProviderPtrsSortedByPriorty[keyFeatureIndex]
      : nullptr;
}

template <typename TPlugin>
auto PluginWrapper<TPlugin>::getProviders() -> ProviderPtrs {
  ProviderPtrs ret;
  ret = mProviderPtrsSortedByPriorty;
  return std::move(ret);
}

template <typename TPlugin>
auto PluginWrapper<TPlugin>::createSelection() const -> SelectionPtr {
  return mInstancePtr->createSelection();
}

template <typename TPlugin>
auto PluginWrapper<TPlugin>::offer(Selection& sel) const -> MVOID {
  mInterfacePtr->offer(sel);
}

template <typename TPlugin>
auto PluginWrapper<TPlugin>::keepSelection(
    const uint32_t requestNo,
    ProviderPtr& providerPtr,
    SelectionPtr& sel) -> MVOID {
  if (mTempSelectionPtrMap.find(providerPtr) != mTempSelectionPtrMap.end()) {
    mTempSelectionPtrMap[providerPtr].push_back(sel);
    MY_LOGD("%s: selection size:%zu, requestNo:%u", getName().c_str(),
            mTempSelectionPtrMap[providerPtr].size(), requestNo);
  } else {
    std::vector<SelectionPtr> vSelection;
    vSelection.push_back(sel);
    mTempSelectionPtrMap[providerPtr] = vSelection;
    MY_LOGD("%s: new selection size:%zu, requestNo:%u", getName().c_str(),
            mTempSelectionPtrMap[providerPtr].size(), requestNo);
  }
}

template <typename TPlugin>
auto PluginWrapper<TPlugin>::pushSelection(
    const uint8_t frameCount) -> MVOID {
  for (auto item : mTempSelectionPtrMap) {
    auto providerPtr = item.first;
    auto vSelection = item.second;
    MY_LOGD("%s: selection size:%zu, frameCount:%d", getName().c_str(),
            vSelection.size(), frameCount);
    if (frameCount > 1 && vSelection.size() == 1) {
      auto sel = vSelection.front();
      for (size_t i = 0; i < frameCount; i++) {
        MY_LOGD("%s: duplicate selection for multiframe(count:%d, index:%zu)",
                getName().c_str(), frameCount, i);
        mInstancePtr->pushSelection(providerPtr, sel);
      }
    } else {
      for (auto sel : vSelection) {
        mInstancePtr->pushSelection(providerPtr, sel);
      }
    }
    vSelection.clear();
  }
  mTempSelectionPtrMap.clear();
}

template <typename TPlugin>
auto PluginWrapper<TPlugin>::cancel() -> MVOID {
  for (auto item : mTempSelectionPtrMap) {
    auto providerPtr = item.first;
    auto vSelection = item.second;
    if (providerPtr.get()) {
      // providerPtr->cancel();
    }
    MY_LOGD("%s: selection size:%zu", getName().c_str(), vSelection.size());
    vSelection.clear();
  }
  mTempSelectionPtrMap.clear();
}

/******************************************************************************
 *
 ******************************************************************************/
#undef MY_LOGV
#undef MY_LOGD
#undef MY_LOGI
#undef MY_LOGW
#undef MY_LOGE
#undef MY_LOGF
#undef WRAPPER_TAG

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace featuresetting_isp
};  // namespace policy
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
#endif  // COREDEV_PLUGINWRAPPER_H_
