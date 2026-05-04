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

#ifndef COREDEV_PLUGINWRAPPER_T_H_
#define COREDEV_PLUGINWRAPPER_T_H_
//
#include <string>
#include <unordered_map>
#include <vector>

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
class PluginWrapper {
 public:
  using PluginPtr = typename TPlugin::Ptr;
  using ProviderPtr = typename TPlugin::IProvider::Ptr;
  using InterfacePtr = typename TPlugin::IInterface::Ptr;
  using SelectionPtr = typename TPlugin::Selection::Ptr;
  using Selection = typename TPlugin::Selection;
  using Property = typename TPlugin::Property;
  using RecommendedParam = typename TPlugin::RecommendedParam;
  using ProviderPtrs = std::vector<ProviderPtr>;

 public:
  PluginWrapper(
      const std::string& name,
      MUINT64 uSupportedFeatures = ~0,
      MINT32 iUniqueKey = -1);
  ~PluginWrapper();

 public:
  auto getName() const -> const std::string&;
  auto isKeyFeatureExisting(
      MINT64 combinedKeyFeature,
      MINT64& keyFeature) const -> MBOOL;
  auto tryGetKeyFeature(
      MINT64 combinedKeyFeature,
      MINT64& keyFeature,
      MINT8& keyFeatureIndex) const -> MBOOL;
  auto getProvider(
      MINT64 combinedKeyFeature,
      MINT64& keyFeature) -> ProviderPtr;
  auto getProviders() -> ProviderPtrs;
  auto createSelection() const -> SelectionPtr;
  auto offer(Selection& sel) const -> MVOID;
  auto keepSelection(
      const uint32_t requestNo,
      ProviderPtr& providerPtr,
      SelectionPtr& sel) -> MVOID;
  auto pushSelection(const uint8_t frameCount) -> MVOID;
  auto cancel() -> MVOID;

 private:
  using ProviderPtrMap = std::unordered_map<MUINT64, ProviderPtr>;
  using SelectionPtrMap =
      std::unordered_map<ProviderPtr, std::vector<SelectionPtr>>;

 private:
  const std::string mName;
  const MINT64 mSupportedFeatures;
  const MINT32 mUniqueKey;
  PluginPtr mInstancePtr;
  ProviderPtrs mProviderPtrsSortedByPriorty;
  SelectionPtrMap mTempSelectionPtrMap;
  InterfacePtr mInterfacePtr;
};

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace featuresetting_isp
};  // namespace policy
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
#endif  // COREDEV_PLUGINWRAPPER_T_H_
