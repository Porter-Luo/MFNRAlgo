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
/* MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef THIRDPARTY_MTK_ZSDHDR_INCLUDE_ZSDHDRIMPL_H_
#define THIRDPARTY_MTK_ZSDHDR_INCLUDE_ZSDHDRIMPL_H_

#include <vector>
#include <map>
#include <tuple>
#include <memory>

#include "include/ZSDHDRSelector.h"

#include "mtkcam-interfaces/feature/sensormodehelper/types.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"

using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::NSPipelinePlugin::MultiFramePlugin;
using NSCam::ZslPolicy::ISelector;

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSPipelinePlugin {
/******************************************************************************
 *
 ******************************************************************************/
class ZSDHDRPluginProviderImp : public MultiFramePlugin::IProvider {
  typedef MultiFramePlugin::Property Property;
  typedef MultiFramePlugin::Selection Selection;
  typedef MultiFramePlugin::SensorSelection SensorSelection;
  typedef MultiFramePlugin::Request::Ptr RequestPtr;
  typedef MultiFramePlugin::RequestCallback::Ptr RequestCallbackPtr;

 public:
  ZSDHDRPluginProviderImp();

  virtual ~ZSDHDRPluginProviderImp();

  virtual const Property& property();

  virtual bool negotiateSensorScenario(SensorSelection& sel);

  virtual bool negotiate(Selection& sel);

  virtual void init();

  virtual bool process(
      RequestPtr pRequest,
      RequestCallbackPtr pCallback = nullptr);

  virtual void abort(std::vector<RequestPtr>& pRequests);

  virtual void uninit();

 private:
  void initReqTable();

  void initReqTableMultiFD();

  void initReqTableBatch();

  void initZsdBufferMaxNum();

  bool negotiateNormalFrame(Selection& sel);

  bool negotiatePreCollectFrame(Selection& sel);

  bool initReqSetting(const Selection& sel);

  std::shared_ptr<ISelector> getSelector(const Selection& sel);

  void configIO(Selection& sel);

  void updatePreCollectMeta(
      const MUINT8& idx,
      IMetadata* pAppMeta,
      IMetadata* pHalMeta);

  int32_t getBufferIndex(const IMetadata* pMeta);

  void dumpDebugInfo(const IMetadata* pMeta);

  void dumpBuffer(const IMetadata* pHalMeta,
                  const MINT32 sensorId,
                  IImageBuffer* pIImgBuffer,
                  const char* pUserString = "");

  void writeFeatureDecisionLog(
      int32_t sensorId,
      IMetadata* halInMeta,
      const char* log);

 private:
  enum Domain {
    YuvHDR = 0,
    RawHDR
  };

  enum ZSLMode {
    eZSLNonZSL = 0,
    eZSL,
    eNonZSL
  };

  struct ReqSetting {
    Category mCategory;
    MUINT8 mIndex;
    std::vector<Exposure> mvExp;

    ReqSetting(Category category, MUINT8 index, std::vector<Exposure> vExp)
        : mCategory(category)
        , mIndex(index)
        , mvExp(vExp) {}
  };

 private:
  // construct
  MINT32 mEnable;
  MINT32 mZSLMode;
  MINT32 mCHDRMode;
  MINT32 mCamsvQBin;
  MINT32 mType;
  MINT32 mClone;
  MINT32 mDumpBuffer;

  typedef bool MultiFDEn;
  typedef uint32_t PrevSensorScenario;
  typedef uint32_t CapSensorScenario;
  typedef std::tuple<
      MultiFDEn, PrevSensorScenario, ZSLMode, CapSensorScenario> ReqKey;
  typedef std::vector<ReqSetting> ReqValue;
  typedef std::map<ReqKey, ReqValue> ReqTable;
  ReqTable mReqTable;

  MUINT8 mZsdBufferMaxNum;

  // request
  MBOOL mbIsTrigger;
  MUINT32 mCfgCHDRHalMode;
  MUINT32 mCfgCHDRHalModeSub;
  MUINT32 mCHDRHalMode;
  MUINT32 mCHDRHalModeSub;
  uint32_t mPrevSensorScenario;
  uint32_t mCapSensorScenario;

  std::vector<ReqSetting> mvReqSetting;
  std::map<MUINT8, std::vector<MINT32>> mPreCollectExpLevel;
  MUINT8 mPreCollectCount;

  std::shared_ptr<ISelector> mSelector;

  std::vector<RequestPtr> mvpRequest;
  RequestCallbackPtr mpCallback;
};

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace NSPipelinePlugin
};  // namespace NSCam

#endif  // THIRDPARTY_MTK_ZSDHDR_INCLUDE_ZSDHDRIMPL_H_
