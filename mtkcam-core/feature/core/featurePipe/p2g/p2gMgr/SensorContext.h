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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_P2GMGR_SENSORCONTEXT_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_P2GMGR_SENSORCONTEXT_H_

#include <memory>
#include <unordered_map>
#include <vector>

#include "mtkcam-core/feature/pputil/PPIO_type.h"
#include "mtkcam-core/feature/pputil/UserID_type.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "p2g/sys/MEProdImp.h"
#include "p2g/sys/SttProdImp.h"


namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

class SensorContext;
using SensorContextPtr = std::shared_ptr<SensorContext>;

class SensorContext {
 public:
  explicit SensorContext(const PPUtil::UserID& userID,
                         const PPUtil::SENSOR_ID& sensorID,
                         bool provideME, bool provideStt);
  ~SensorContext();
 public:
  void earlyReleaseMEProd();
  void earlyReleaseSttProd();

 private:
  void init();
  void uninit();
  void initMEProd();
  void uninitMEProd();
  void initSttProd();
  void uninitSttProd();


 public:
  PPUtil::UserID mUserID;
  PPUtil::SENSOR_ID mSensorID;
  // std::shared_ptr<mtk::ispcf::IHalISPAdapter> mISPHal;
  std::shared_ptr<mtk::ispcf::IHalISPAdapter> mISPHal = NULL;
  std::shared_ptr<MEProdImp> mMEProd;
  std::shared_ptr<SttProdImp> mSttProd;

  bool mProvideME = false;
  bool mProvideStt = false;
};

class SensorContextMap {
 public:
  SensorContextMap();
  ~SensorContextMap();
  void init(const PPUtil::UserID& userID,
            const std::vector<PPUtil::SENSOR_ID>& sensorIDs,
            bool provideME, bool provideStt);
  void uninit();
  void earlyReleaseMEProd();
  void earlyReleaseSttProd();
  SensorContextPtr find(const PPUtil::SENSOR_ID& id) const;

 private:
  std::unordered_map<MUINT32, SensorContextPtr> mMap;
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_P2GMGR_SENSORCONTEXT_H_
