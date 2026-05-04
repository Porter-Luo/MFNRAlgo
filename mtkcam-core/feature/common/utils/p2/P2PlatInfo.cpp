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

#include <mtkcam-core/feature/utils/p2/P2PlatInfo.h>

#include <camera_custom_dsdn.h>
#include <camera_custom_nvram.h>
#include <string.h>

#include <algorithm>
#include <map>

#include "mtkcam-core/nvram/INvBufUtil.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"

#include "mtkcam-core/feature/utils/p2/P2UtilHeader.h"

#if MTK_CAM_NEW_NVRAM_SUPPORT
#include <mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h>
#endif  // MTK_CAM_NEW_NVRAM_SUPPORT
#include <isp_tuning/isp_tuning.h>

#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "MtkCam/P2PlatInfo"
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#ifdef MY_LOGD
#undef MY_LOGD
#endif
#ifdef MY_LOGW
#undef MY_LOGW
#endif
#ifdef MY_LOGE
#undef MY_LOGE
#endif

#define MY_LOGD(s, ...) CAM_ULOGMD("[%s]" s, __FUNCTION__, ##__VA_ARGS__)
#define MY_LOGW(s, ...) CAM_ULOGMW("[%s]" s, __FUNCTION__, ##__VA_ARGS__)
#define MY_LOGE(s, ...) CAM_ULOGME("[%s]" s, __FUNCTION__, ##__VA_ARGS__)

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

#define MAX_DSDN_RATIO_VALUE (256)

namespace NSCam {
namespace Feature {
namespace P2Util {

template <typename T>
MBOOL tryGet(const IMetadata& meta, MUINT32 tag, T& val) {
  MBOOL ret = MFALSE;
  IMetadata::IEntry entry = meta.entryFor(tag);
  if (!entry.isEmpty()) {
    val = entry.itemAt(0, Type2Type<T>());
    ret = MTRUE;
  }
  return ret;
}

template <typename T>
MBOOL tryGet(const IMetadata* meta, MUINT32 tag, T& val) {
  return (meta != NULL) ? tryGet<T>(*meta, tag, val) : MFALSE;
}

template <typename T>
MBOOL trySet(IMetadata& meta, MUINT32 tag, const T& val) {
  MBOOL ret = MFALSE;
  IMetadata::IEntry entry(tag);
  entry.push_back(val, Type2Type<T>());
  ret = (meta.update(tag, entry) == 0);
  return ret;
}

template <typename T>
MBOOL trySet(IMetadata* meta, MUINT32 tag, const T& val) {
  return (meta != NULL) ? trySet<T>(*meta, tag, val) : MFALSE;
}

class P2PlatInfoImp : public P2PlatInfo {
 public:
  explicit P2PlatInfoImp(MUINT32 sensorID);
  ~P2PlatInfoImp();

  virtual P2PlatInfo::NVRamDSDN queryDSDN(MINT32 magic3A,
                                          MUINT8 ispProfile) const;
  virtual P2PlatInfo::NVRamData queryNVRamData(FeatureID fID,
                                               MINT32 magic3A,
                                               MUINT8 ispProfile) const;
  virtual MUINT32 getImgoAlignMask() const;

 private:
  MVOID initSensorDev();
  MVOID initNVRam();
  MVOID initIdxMgr();
#if 0
  MVOID queryLowIsoNVRam(MINT32 magic3A,
                         MUINT8 ispProfile,
                         NvramFeatureID nfid,
                         P2PlatInfo::NVRamData& out) const;
  MVOID queryAllNVRam(MINT32 magic3A,
                      MUINT8 ispProfile,
                      NvramFeatureID nfid,
                      P2PlatInfo::NVRamData& out) const;
#endif

 private:
  MUINT32 mSensorID = -1;


  NSCam::IHalSensorList* mHalSensorList = NULL;
  ESensorDev_T mSensorDev;

  NVRAM_CAMERA_FEATURE_STRUCT* mpNVRam = NULL;
  DSDNCustom* mDSDNCustom = NULL;
#if MTK_CAM_NEW_NVRAM_SUPPORT
  IdxMgr* mIdxMgr = NULL;
#endif  // MTK_CAM_NEW_NVRAM_SUPPORT
};

P2PlatInfoImp::P2PlatInfoImp(MUINT32 sensorID) {
  mSensorID = sensorID;
  mDSDNCustom = DSDNCustom::getInstance();

  initSensorDev();
  initNVRam();
  initIdxMgr();
}
P2PlatInfoImp::~P2PlatInfoImp() {}

static MUINT32 filterDSDNRatio(MUINT32 val) {
  return std::max<MUINT32>(1, std::min<MUINT32>(val, MAX_DSDN_RATIO_VALUE));
}

P2PlatInfo::NVRamDSDN P2PlatInfoImp::queryDSDN(MINT32 /*magic3A*/,
                                               MUINT8 /*ispProfile*/) const {
  P2PlatInfo::NVRamDSDN outData;
  // TODO(MTK): Stuff.
  return outData;
}

P2PlatInfo::NVRamData P2PlatInfoImp::queryNVRamData(FeatureID fID,
                                                    MINT32 magic3A,
                                                    MUINT8 ispProfile) const {
  P2PlatInfo::NVRamData outData;
  // TODO(MTK): Stuff.
  return outData;
}

MUINT32 P2PlatInfoImp::getImgoAlignMask() const {
  const MUINT32 ALIGN_32BYTE = ~0x1F;
  return ALIGN_32BYTE;
}

MVOID P2PlatInfoImp::initSensorDev() {
  mHalSensorList = IHalSensorList::get();
  if (mHalSensorList != NULL) {
    mSensorDev = (ESensorDev_T)mHalSensorList->querySensorDevIdx(mSensorID);
  } else {
    MY_LOGE("MAKE_HalSensorList return null");
  }
}

MVOID P2PlatInfoImp::initNVRam() {
}

MVOID P2PlatInfoImp::initIdxMgr() {
#if MTK_CAM_NEW_NVRAM_SUPPORT
  mIdxMgr = IdxMgr::createInstance(mSensorDev);
#endif  // MTK_CAM_NEW_NVRAM_SUPPORT
}

template <unsigned ID>
const P2PlatInfo* getPlatInfo_() {
  static P2PlatInfoImp sPlatInfo(ID);
  return &sPlatInfo;
}

const P2PlatInfo* P2PlatInfo::getInstance(MUINT32 sensorID) {
  switch (sensorID) {
    case 0:
      return getPlatInfo_<0>();
    case 1:
      return getPlatInfo_<1>();
    case 2:
      return getPlatInfo_<2>();
    case 3:
      return getPlatInfo_<3>();
    case 4:
      return getPlatInfo_<4>();
    case 5:
      return getPlatInfo_<5>();
    case 6:
      return getPlatInfo_<6>();
    case 7:
      return getPlatInfo_<7>();
    case 8:
      return getPlatInfo_<8>();
    case 9:
      return getPlatInfo_<9>();
    default:
      MY_LOGE("invalid sensorID=%d", sensorID);
      return NULL;
  }
}

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam
