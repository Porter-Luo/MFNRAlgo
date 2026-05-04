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


#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_CAPTUREFEATURE_ISPUSAGE_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_CAPTUREFEATURE_ISPUSAGE_H_
//
#include <map>
#include <memory>
#include <list>
//
#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"  // NSCam::Utils::Properties::property_get_int32
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileReadRule.h"
#include "tuning_mapping/cam_idx_struct_ext.h"
//
#include "featurePipe/core/include/MtkHeader.h"

using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::FrameParams;
using NSCam::NSImgStream::CropInfo;
using NSCam::NSImgStream::ExtraParamStruct;
//
using mtk::ispcf::IHalISPAdapter;
using NSIspTuning::EStage_T;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {
enum PQSerialID { WDMAO_SID = 0x01, WROTO_SID = 0x02};

/******************************************************************************
 *  Utility for ISPHal
 ******************************************************************************/
class ISPHalUtility {
 public:
  static mtk::isphal::Buffer toIspHalBuffer(const mcam::IImageBuffer* pImgBuf);
  static mtk::isphal::ImageBuffer
    toIspHalImageBuffer(const mcam::IImageBuffer* pImgBuf);
  static mtk::isphal::size toIspHalSize(const MSize size);

 private:
  struct TuningSize {
    MUINT32 mImgSysStatSize = 0;
    MUINT32 mImgSysMetaSize = 0;
    MUINT32 mAIColorStatSize = 0;
    bool    mIsConfig = false;
  };
  static TuningSize mTuningSize;

 public:
  enum TuningType {
    Imgsys_Stat,
    Imgsys_Meta,
    AIColor_Stat,
  };
  static void configTuningSize(const mtk_isp_buf_info info);
  static bool isTuningSizeConfig();
  static MUINT32 getTuningSize(TuningType type);
};

/******************************************************************************
 *  Utility for ImgStream
 ******************************************************************************/
class ImgPortCapability {
 public:
  enum PortCapability {
    Cap_SrcCrop,
    Cap_Transform,
    Cap_Resizable
  };
  static bool isSupport(NSImgStream::IMG_PORT portIdx, PortCapability cap);

 private:
  static std::map<NSImgStream::IMG_PORT, NSImgStream::PortCaps> mPortCaps;
};
typedef ImgPortCapability PortCap;

class ImgParamsGenerator {
 public:
  struct FrameInfo {
    MUINT32 FrameNo;
    MUINT32 RequestNo;
    MINT32 UniqueKey;
    MINT32 SensorId;
    MINT32 SensorExp = -1;
    EStage_T Stage = NSIspTuning::EStage_Default;
    IMetadata* HalMeta = nullptr;
  };
  explicit ImgParamsGenerator(NSImgStream::IMG_SCENARIO_PATH scenPath);
  MVOID addCrop(const MRect& cropRegion, CropInfo* cropInfo);
  MVOID addInput(NSImgStream::IMG_PORT portId,
                 mcam::IImageBuffer* pImgBuf,
                 bool setResizeRatio = false);
  MVOID addOutput(NSImgStream::IMG_PORT portId,
                  mcam::IImageBuffer* pImgBuf,
                  const MRect& cropRegion = MRect(MPoint(0, 0), MSize(0, 0)),
                  MINT32 transform = 0,
                  bool setResizeRatio = false);
  MVOID addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID id,
                      const ExtraParamStruct& param);
  MVOID setPortSel(MUINT32 port, MUINT32 sel);
  MVOID setInfo(const FrameInfo& frameInfo, MINT8 dumpFlag);
  MVOID setNotifyToken(std::list<MUINT32> tokenList);
  MVOID setWaitToken(std::list<MUINT32> tokenList);
  MBOOL generate(std::shared_ptr<ImgParams>& rImgParam);
  MBOOL checkValid();

 private:
  FrameParams mPass2EnqueFrame;
};

MVOID dumpImgParams(std::shared_ptr<NSImgStream::ImgParams>& rImgParams);

/******************************************************************************
 *  Utility for Legacy Dump
 ******************************************************************************/
class LegacyDump {
 public:
  static MVOID DumpYuvBuffer(IImageBuffer* pImgBuf,
                             TuningUtils::YUV_PORT port,
                             TuningUtils::FILE_DUMP_NAMING_HINT& hint,
                             const char* pStr);
  static MVOID DumpRawBuffer(IImageBuffer* pImgBuf,
                             TuningUtils::RAW_PORT port,
                             TuningUtils::FILE_DUMP_NAMING_HINT& hint,
                             const char* pStr);
};

/******************************************************************************
 *  Utility for UT Dump
 ******************************************************************************/
class UTDump {
 public:
  static MVOID DumpImageBuffer(IImageBuffer* pImgBuf, int sensorId);
  static MVOID DumpMetaBin(IMetadata* meta, const char* name);
};

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_CAPTUREFEATURE_ISPUSAGE_H_
