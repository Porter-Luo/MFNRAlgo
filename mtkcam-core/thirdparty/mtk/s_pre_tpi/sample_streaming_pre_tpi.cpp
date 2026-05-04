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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#ifdef LOG_TAG
#undef LOG_TAG
#endif  // LOG_TAG
#define LOG_TAG "S_PTPI_UT"

#include <algorithm>
#include <queue>
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <condition_variable>
#include <utility>

#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"
#include "mtkcam-interfaces/pipeline/utils/stream/Factory.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

#include "s_tpi_ut/s_tpi_ut.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_TPI_PLUGIN);

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)

#define VR_WIDTH_8K 7680
#define VR_HEIGHT_8K 4320
#define UHD_VR_WIDTH 3840
#define UHD_VR_HEIGHT 2160

using NSCam::MRectF;
using NSCam::NSPipelinePlugin::MTK_FEATURE_UT_EXAMPLE;
using NSCam::NSPipelinePlugin::PRE_TPI;
using NSCam::NSPipelinePlugin::MTK_STREAM_F0;
using NSCam::NSPipelinePlugin::MTK_STREAM_F1;
using NSCam::NSPipelinePlugin::MTK_STREAM_EXTF0;
using NSCam::NSPipelinePlugin::MTK_STREAM_EXTF1;
using NSCam::NSPipelinePlugin::CustomData;

class PRE_TPI_UT_BASE : public TPI_UT_BASE {
 public:
  explicit PRE_TPI_UT_BASE(const char* utName) : TPI_UT_BASE(utName) {
    mProp.mTPIMode = PRE_TPI;
    mProp.mImgFormat = eImgFmt_NV21;
    mProp.mStreamSet = MTK_STREAM_F1;
    int fmtcase = NSCam::Utils::Properties::
                          property_get_int32("vendor.debug.ptpi.fmt", 0);
    switch (fmtcase) {
      case 1:
        mProp.mImgFormat = eImgFmt_NV12;
        break;
      case 2:
        mProp.mImgFormat = eImgFmt_YUV_P010;
        break;
      case 3:
        mProp.mImgFormat = eImgFmt_YVU_P010;
        break;
      default :
        mProp.mImgFormat = eImgFmt_NV21;
        break;
    }
    MY_LOGD("format case(%d)", fmtcase);
  }
};
class QData {
 public:
  MINT32 mRequestNo = 0;
  MSize mInputSize;
  MSize mTargetOutSize;
  MRectF mTargetCrop;

  QData() {}
  QData(const MINT32& requestNo,
        const MSize& inputSize,
        const MSize& targetOutSize,
        const MRectF& targetCrop)
      : mRequestNo(requestNo), mInputSize(inputSize),
        mTargetOutSize(targetOutSize), mTargetCrop(targetCrop) {}
};


/*****************************************************************************
 * PRE_SAT_SELECT
 * [Test Scope]
 * - Get Master sensor id
 * - Copy input buffer into output buffer
 * - Handle Size change when output buffer not master sensor input buffer
 *     mOSrcImageClip, mODstImageClip
 * - Use mODstZoomROI to scale the content
 *****************************************************************************/
class PRE_SAT_SELECT : public PRE_TPI_UT_BASE {
 public:
  PRE_SAT_SELECT() : PRE_TPI_UT_BASE("PRE_SAT_SELECT") {
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    mProp.mIsAccessImg = MTRUE;
  }
  bool negotiate(Selection& sel) {
    if (sel.mSelStage == eSelStage_CFG) {
      sel.mCfgOrder = getPluginOrder();
      sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
      sel.mCfgRun = property().mInitRun;

      sel.mIBufferMain1.setRequired(MTRUE);
      sel.mIBufferMain2.setRequired(MTRUE);
      sel.mOBufferMain1.setRequired(MTRUE);
    }
    return true;
  }
  bool process(RequestPtr pRequest, RequestCallbackPtr) {
    bool ret = true;
    int master = pRequest->mMasterID;
    int stage = (pRequest->mRequestNo / 100) % 2;
    MSize masterSize, in1Size, in2Size;
    IImageBuffer *in, *in1, *in2;

    in = in1 = in2 = nullptr;
    if (pRequest->mIBufferMain1) {
      in1 = pRequest->mIBufferMain1->acquire();
      in1Size = in1->getImgSize();
      auto& roi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
      auto& roi2 = pRequest->mIBufferMain1_Info.mISrcZoomROI2;
      MY_LOGD("IN1 size (%d,%d) roi(%f,%f)@(%f,%f) roi2(%f,%f)@(%f,%f)",
              in1Size.w, in1Size.h, roi.s.w, roi.s.h, roi.p.x, roi.p.y,
              roi2.s.w, roi2.s.h, roi2.p.x, roi2.p.y);
    }
    if (pRequest->mIBufferMain2) {
      in2 = pRequest->mIBufferMain2->acquire();
      in2Size = in2->getImgSize();
      auto& roi = pRequest->mIBufferMain2_Info.mISrcZoomROI;
      auto& roi2 = pRequest->mIBufferMain2_Info.mISrcZoomROI2;
      MY_LOGD("IN2 size (%d,%d) roi(%f,%f)@(%f,%f) roi2(%f,%f)@(%f,%f)",
              in2Size.w, in2Size.h, roi.s.w, roi.s.h, roi.p.x, roi.p.y,
              roi2.s.w, roi2.s.h, roi2.p.x, roi2.p.y);
    }

    // find master sensor & master size
    JoinImageID srcImageID = eJoinImageID_DEFAULT;
    if (in1 && master == pRequest->mIBufferMain1_Info.mISensorID) {
      masterSize = in1->getImgSize();
      srcImageID = eJoinImageID_MAIN1;
      in = in1;
    }
    if (in2 && master == pRequest->mIBufferMain2_Info.mISensorID) {
      masterSize = in2->getImgSize();
      srcImageID = eJoinImageID_MAIN2;
      in = in2;
    }

    /*if  (stage == 1 && in1 && in2) {
      if (srcImageID == eJoinImageID_MAIN1) {
        in = in2;
        srcImageID = eJoinImageID_MAIN2;
        MY_LOGD("switch to IN2");
      } else {
        in = in1;
        srcImageID = eJoinImageID_MAIN1;
        MY_LOGD("switch to IN1");
      }
    }*/

    if (in && pRequest->mOBufferMain1) {
      MY_LOGD("[%s] No:%d", mProp.mName, pRequest->mRequestNo);
      auto* out = pRequest->mOBufferMain1->acquire();

      auto inSize = in->getImgSize();
      MY_LOGD("IN/OUT size (%d,%d)", inSize.w, inSize.h);
      MY_LOGD("Master size (%d,%d)", masterSize.w, masterSize.h);

      copyImg(in, out);
      drawString(100, 0, "T" + std::to_string(getTestCaseNum()), out);
      drawString(100, 100,
                 " No: " + std::to_string(pRequest->mRequestNo) +
                     ", Stage: " + std::to_string(stage) +
                     ", M: " + std::to_string(master) + ", src: " +
                     std::to_string(srcImageID == eJoinImageID_MAIN1 ? 0 : 1),
                 out);
      drawString(100, 200,
                 "IN1 (" + std::to_string(in1Size.w) + "," +
                     std::to_string(in1Size.h) + ")" + "IN2 (" +
                     std::to_string(in2Size.w) + "," +
                     std::to_string(in2Size.h) + ")",
                 out);

      pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = false;
      pRequest->mOBufferMain1_Info.mOSrcImageID = srcImageID;

      // When switch sensor, must specify SrcImgClip/DstImgClip
      // Source is master sensor buffer size
      // Dest must be selected sensor buffer size
      MRect crop;
      crop.s = masterSize;
      pRequest->mOBufferMain1_Info.mOSrcImageClip = crop;
      pRequest->mOBufferMain1_Info.mODstImageClip.s = inSize;

      // Demo to modify DstZoomROI
      int step = (pRequest->mRequestNo % 100);
      step = (stage == 0) ? step : 100 - step;

      float ratio = (step) / 100.0;

      const auto inRoi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
      auto& roi = pRequest->mOBufferMain1_Info.mODstZoomROI;

      roi.p.x = inRoi.p.x + inRoi.s.w / 10.0 * ratio;
      roi.p.y = inRoi.p.y + inRoi.s.h / 10.0 * ratio;
      roi.s.w = inRoi.s.w - 2 * inRoi.s.w / 10.0 * ratio;
      roi.s.h = inRoi.s.h - 2 * inRoi.s.h / 10.0 * ratio;
      // pretpi no need syncCache(mcam::eCACHECTRL_INVALID)
      // p1 buffer is sw buffer
      // sw-->hw read need flush
      out->syncCache(mcam::eCACHECTRL_FLUSH);
    } else {
      MY_LOGD("bypass due to no output buffer");
      ret = false;
    }
    return ret;
  }
};
REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, PRE_SAT_SELECT, MTK_FEATURE_UT_EXAMPLE);

/*****************************************************************************
 *  PRE_SAT_SELECT_WARP
 *****************************************************************************/
class PRE_SAT_SELECT_WARP : public PRE_TPI_UT_BASE {
  bool onlyF1Flag = false;

 public:
  PRE_SAT_SELECT_WARP() : PRE_TPI_UT_BASE("PRE_SAT_SELECT_WARP") {
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    onlyF1Flag = NSCam::Utils::Properties::
                          property_get_int32("vendor.debug.ptpi.s.f1.flag", 1);
    if (onlyF1Flag) {
      mProp.mStreamSet = MTK_STREAM_F1;
    } else {
      mProp.mStreamSet = MTK_STREAM_F0;
    }
    mProp.mIsAccessImg = MTRUE;
    mProp.mIsNeedScale = MTRUE;
    mProp.mIsNeedWarp = MTRUE;
    mProp.mMargin = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.ptpi.s.margin", 0);
  }
  bool negotiate(Selection& sel) {
    if (sel.mSelStage == eSelStage_CFG) {
      sel.mCfgOrder = getPluginOrder();
      sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
      sel.mCfgRun = property().mInitRun;

      sel.mIBufferMain1.setRequired(MTRUE);
      sel.mIBufferScale1.setRequired(MTRUE);
      sel.mIBufferMain2.setRequired(MTRUE);
      sel.mIBufferScale2.setRequired(MTRUE);
      sel.mIBufferMain3.setRequired(MTRUE);
      sel.mIBufferScale3.setRequired(MTRUE);
      sel.mOBufferMain1.setRequired(MTRUE);
      sel.mOBufferWarp1.setRequired(MTRUE);
    }
    return true;
  }
  bool process(RequestPtr pRequest, RequestCallbackPtr) {
    bool ret = true;
    int master = pRequest->mMasterID;
    MSize masterSize, in1Size, in2Size, in3Size;
    IImageBuffer *in, *in1, *in2, *in3, *scaleBuf;
    std::map<int, JoinImageID> sIDMap;

    in = in1 = in2 = in3 = scaleBuf = nullptr;
    // check input buffer valid
    in1 = checkInBuffer(pRequest->mIBufferMain1, pRequest->mIBufferMain1_Info,
                        eJoinImageID_MAIN1, sIDMap, in1Size);
    in2 = checkInBuffer(pRequest->mIBufferMain2, pRequest->mIBufferMain2_Info,
                        eJoinImageID_MAIN2, sIDMap, in2Size);
    in3 = checkInBuffer(pRequest->mIBufferMain3, pRequest->mIBufferMain3_Info,
                        eJoinImageID_MAIN3, sIDMap, in3Size);

    // find master sensor & master size
    JoinImageID srcImageID = eJoinImageID_DEFAULT;
    if (in1 && master == pRequest->mIBufferMain1_Info.mISensorID) {
      masterSize = in1->getImgSize();
      srcImageID = eJoinImageID_MAIN1;
      in = in1;
      scaleBuf = pRequest->mIBufferScale1->acquire();
    }
    if (in2 && master == pRequest->mIBufferMain2_Info.mISensorID) {
      masterSize = in2->getImgSize();
      srcImageID = eJoinImageID_MAIN2;
      in = in2;
      scaleBuf = pRequest->mIBufferScale2->acquire();
    }
    if (in3 && master == pRequest->mIBufferMain3_Info.mISensorID) {
      masterSize = in3->getImgSize();
      srcImageID = eJoinImageID_MAIN3;
      in = in3;
      scaleBuf = pRequest->mIBufferScale3->acquire();
    }
    // For 3 stream example
    float ApRatio = getAppZoomRatio(pRequest);
    bool three_stream = in1 && in2 && in3;
    // (TODO) this mapping can be query from Meta :
    // UW   : sID = 3
    // Wide : sID = 2
    // Tele : sID = 4
    if (three_stream) {
      if (ApRatio < 1) {
        // Select UW
        if (sIDMap.count(3)) srcImageID = sIDMap.at(3);
      } else if (ApRatio > 2) {
        // Select Tele
        if (sIDMap.count(4)) srcImageID = sIDMap.at(4);
      } else {
        // Select Wide
        if (sIDMap.count(2)) srcImageID = sIDMap.at(2);
      }

      switch (srcImageID) {
        case eJoinImageID_MAIN1:
          in = in1;
          scaleBuf = pRequest->mIBufferScale1->acquire();
          master = pRequest->mIBufferMain1_Info.mISensorID;
          break;
        case eJoinImageID_MAIN2:
          in = in2;
          scaleBuf = pRequest->mIBufferScale2->acquire();
          master = pRequest->mIBufferMain2_Info.mISensorID;
          break;
        case eJoinImageID_MAIN3:
          in = in3;
          scaleBuf = pRequest->mIBufferScale3->acquire();
          master = pRequest->mIBufferMain3_Info.mISensorID;
          break;
        default:
          break;
      }
    }

    if (in && pRequest->mOBufferMain1) {
      MY_LOGD("[%s] No:%d", mProp.mName, pRequest->mRequestNo);
      auto warpOutSize = pRequest->mWarpOutSize1[master];
      auto inSize = in->getImgSize();
      MY_LOGD("IN/OUT size (%d,%d)", inSize.w, inSize.h);
      MY_LOGD("Master size (%d,%d)", masterSize.w, masterSize.h);
      MY_LOGD("warpOutSize (%d,%d)", warpOutSize.w, warpOutSize.h);
      if (!onlyF1Flag) {
        drawStringOnBuffer(in, pRequest->mRequestNo, master, in1Size, in2Size);
      } else {
        drawStringOnBuffer(scaleBuf, pRequest->mRequestNo, master,
                           in1Size, in2Size);
      }

      pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = true;
      pRequest->mOBufferMain1_Info.mOSrcImageID = srcImageID;

      // When switch sensor, must specify SrcImgClip/DstImgClip
      // Source is master sensor buffer size
      // Dest must be selected sensor buffer size
      MRect crop;
      crop.s = masterSize;
      pRequest->mOBufferMain1_Info.mOSrcImageClip = crop;
      pRequest->mOBufferMain1_Info.mODstImageClip.s = inSize;

      // create warpmap
      if (pRequest->mOBufferWarp1) {
        auto* warp = pRequest->mOBufferWarp1->acquire();
        auto& warp_info = pRequest->mOBufferWarp1_Info;

        // Demo to modify warpmap
        // int stage = (pRequest->mRequestNo /100) %2;
        // int step = (pRequest->mRequestNo %100);
        // step = (stage == 0)? step : 100-step;
        // float ratio = (step)/100.0;

        warp_info.mOSrcImageClip.s = inSize;
        /*
        warp_info.mODstImageClip.p.x = inSize.w /10.0 * ratio;
        warp_info.mODstImageClip.p.y = inSize.h /10.0 * ratio;
        warp_info.mODstImageClip.s.w = int(inSize.w
                                       - warp_info.mODstImageClip.p.x*2)&(~1);
        warp_info.mODstImageClip.s.h = int(inSize.h
                                       - warp_info.mODstImageClip.p.y*2)&(~1);
        */
        warp_info.mODstImageClip.p.x = 0;
        warp_info.mODstImageClip.p.y = 0;
        warp_info.mODstImageClip.s = inSize;
        warp_info.mOWarpOutSize = warpOutSize;
        genWarpMap(warp, warp_info);

        const auto& inRoi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
        pRequest->mOBufferMain1_Info.mODstZoomROI = inRoi;
      }

      // sw-->hw read need flush
      if (!onlyF1Flag) {
        in->syncCache(mcam::eCACHECTRL_FLUSH);
      } else {
        scaleBuf->syncCache(mcam::eCACHECTRL_FLUSH);
      }
    } else {
      MY_LOGD("bypass due to no output buffer");
      ret = false;
    }
    return ret;
  }
  void drawStringOnBuffer(mcam::IImageBuffer* buf,
                          int requestNo,
                          int masterId,
                          MSize in1Size,
                          MSize in2Size) {
    drawString(100, 0, "T" + std::to_string(getTestCaseNum()), buf);
    drawString(100, 100,
               "No: " + std::to_string(requestNo) +
                   ", M: " + std::to_string(masterId),
               buf);
    drawString(100, 200,
               "IN1 (" + std::to_string(in1Size.w) + "," +
                   std::to_string(in1Size.h) + ")" + "IN2 (" +
                   std::to_string(in2Size.w) + "," +
                   std::to_string(in2Size.h) + ")",
               buf);
  }
};
REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join,
                                 PRE_SAT_SELECT_WARP,
                                 MTK_FEATURE_UT_EXAMPLE);

/*****************************************************************************
 *  PRE_SIMPLE_SAT_WITH_F1
 *****************************************************************************/
class PRE_SIMPLE_SAT_WITH_F1 : public PRE_TPI_UT_BASE {
 public:
  PRE_SIMPLE_SAT_WITH_F1() : PRE_TPI_UT_BASE("PRE_SIMPLE_SAT_WITH_F1") {
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    mProp.mIsAccessImg = MFALSE;
    mProp.mIsNeedScale = MTRUE;
  }
  bool negotiate(Selection& sel) {
    if (sel.mSelStage == eSelStage_CFG) {
      sel.mCfgOrder = getPluginOrder();
      sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
      sel.mCfgRun = property().mInitRun;

      sel.mIBufferMain1.setRequired(MTRUE);
      sel.mIBufferMain2.setRequired(MTRUE);
      sel.mOBufferMain1.setRequired(MTRUE);
    }
    return true;
  }
  bool process(RequestPtr pRequest, RequestCallbackPtr) {
    bool ret = true;
    int master = pRequest->mMasterID;
    MSize masterSize, in1Size, in2Size;
    IImageBuffer *in, *in1, *in2;

    in = in1 = in2 = nullptr;
    if (pRequest->mIBufferMain1) {
      in1 = pRequest->mIBufferMain1->acquire();
      in1Size = in1->getImgSize();
      auto& roi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
      auto& roi2 = pRequest->mIBufferMain1_Info.mISrcZoomROI2;
      MY_LOGD("IN1 size (%d,%d) roi(%f,%f)@(%f,%f) roi2(%f,%f)@(%f,%f)",
              in1Size.w, in1Size.h, roi.s.w, roi.s.h, roi.p.x, roi.p.y,
              roi2.s.w, roi2.s.h, roi2.p.x, roi2.p.y);
    }
    if (pRequest->mIBufferMain2) {
      in2 = pRequest->mIBufferMain2->acquire();
      in2Size = in2->getImgSize();
      auto& roi = pRequest->mIBufferMain2_Info.mISrcZoomROI;
      auto& roi2 = pRequest->mIBufferMain2_Info.mISrcZoomROI2;
      MY_LOGD("IN2 size (%d,%d) roi(%f,%f)@(%f,%f) roi2(%f,%f)@(%f,%f)",
              in2Size.w, in2Size.h, roi.s.w, roi.s.h, roi.p.x, roi.p.y,
              roi2.s.w, roi2.s.h, roi2.p.x, roi2.p.y);
    }

    // find master sensor & master size
    JoinImageID srcImageID = eJoinImageID_DEFAULT;
    if (in1 && master == pRequest->mIBufferMain1_Info.mISensorID) {
      masterSize = in1->getImgSize();
      srcImageID = eJoinImageID_MAIN1;
      in = in1;
    }
    if (in2 && master == pRequest->mIBufferMain2_Info.mISensorID) {
      masterSize = in2->getImgSize();
      srcImageID = eJoinImageID_MAIN2;
      in = in2;
    }

    if (in && pRequest->mOBufferMain1) {
      MY_LOGD("[%s] No:%d", mProp.mName, pRequest->mRequestNo);

      auto inSize = in->getImgSize();
      MY_LOGD("IN/OUT size (%d,%d)", inSize.w, inSize.h);
      MY_LOGD("Master size (%d,%d)", masterSize.w, masterSize.h);

      pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = true;
      pRequest->mOBufferMain1_Info.mOSrcImageID = srcImageID;

      // When switch sensor, must specify SrcImgClip/DstImgClip
      // Source is master sensor buffer size
      // Dest must be selected sensor buffer size
      MRect crop;
      crop.s = masterSize;
      pRequest->mOBufferMain1_Info.mOSrcImageClip = crop;
      pRequest->mOBufferMain1_Info.mODstImageClip.s = inSize;
    } else {
      MY_LOGD("bypass due to no output buffer");
      ret = false;
    }
    return ret;
  }
};
REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join,
                                 PRE_SIMPLE_SAT_WITH_F1,
                                 MTK_FEATURE_UT_EXAMPLE);
/*****************************************************************************
 *  PRE_SAT_FUSION
 *****************************************************************************/
class PRE_SAT_FUSION : public PRE_TPI_UT_BASE {
  bool isInline = false;

 public:
  PRE_SAT_FUSION() : PRE_TPI_UT_BASE("PRE_SAT_FUSION") {
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    mProp.mIsAccessImg = MTRUE;
    mProp.mIsReBuildImg = MTRUE;
    mProp.mIsNeedScale = MFALSE;
    mProp.mStreamSet = MTK_STREAM_F0;
    mProp.mIsNeedWarp = MTRUE;
    mProp.mMargin = NSCam::Utils::Properties::
                          property_get_int32("vendor.debug.ptpi.s.margin", 20);
  }
  void sessionConfig(const SessionParam& param) {
    TPI_UT_BASE::sessionConfig(param);
    // get app target size
    MY_LOGD("recStreamSize.w(%d), recStreamSize.h(%d), reqFps(%d)",
            param.recStreamSize.w, param.recStreamSize.h, param.reqFps);
  }
  bool negotiate(Selection& sel) {
    if (sel.mSelStage == eSelStage_CFG) {
      sel.mCfgOrder = getPluginOrder();
      sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
      sel.mCfgRun = property().mInitRun;

      sel.mIBufferMain1.setRequired(MTRUE);
      sel.mIBufferMain2.setRequired(MTRUE);
      sel.mIBufferMain3.setRequired(MTRUE);
      sel.mOBufferMain1.setRequired(MTRUE);
      sel.mOBufferMain2.setRequired(MTRUE);
      sel.mOBufferWarp1.setRequired(MTRUE);
      sel.mOBufferWarp2.setRequired(MTRUE);
      isInline = (sel.mTPICustomConfig.mPreTPIWarpRule ==
                  NSCam::NSPipelinePlugin::ONP2Node) ||
                  (sel.mIsInlineFlow)
                       ? true
                       : false;
      if (isInline) {
        MY_LOGD("set EXT for 4K");
        sel.mIBufferExt1.setRequired(MTRUE);
        sel.mIBufferExt2.setRequired(MTRUE);
        sel.mIBufferExt3.setRequired(MTRUE);
        sel.mIBufferExtScale1.setRequired(MTRUE);
        sel.mIBufferExtScale2.setRequired(MTRUE);
        sel.mIBufferExtScale3.setRequired(MTRUE);
      }
    }
    return true;
  }
  bool process(RequestPtr pRequest, RequestCallbackPtr) {
    bool ret = true;
    int master = pRequest->mMasterID;
    MSize masterSize, in1Size, in2Size, in3Size;
    IImageBuffer *in, *in1, *in2, *in3, *out;
    std::map<int, JoinImageID> sIDMap;

    // print request
    MY_LOGD(
        "IN_BUF   :(inBufMain1:%p, inBufMain2:%p, inBufMain3:%p)\n"
        "IN_EXTBUF:(inBufExt1:%p, inBufExt2:%p, inBufExt3:%p)\n"
        "IN_META  :(AppMeta:%p, Hal1:%p, Hal2:%p, Hal3:%p,"
                  " P1Dyn1:%p, P1Dyn2:%p, P1Dyn3:%p)\n"
        "OUT_BUF  :(outBufMain1:%p, outBufMain2:%p)\n"
        "OUT_META :(outMetaApp:%p, outMetaHal:%p)",
        pRequest->mIBufferMain1.get(), pRequest->mIBufferMain2.get(),
        pRequest->mIBufferMain3.get(), pRequest->mIBufferExt1.get(),
        pRequest->mIBufferExt2.get(), pRequest->mIBufferExt3.get(),
        pRequest->mIMetadataApp.get(), pRequest->mIMetadataHal1.get(),
        pRequest->mIMetadataHal2.get(), pRequest->mIMetadataHal3.get(),
        pRequest->mIMetadataDynamic1.get(), pRequest->mIMetadataDynamic2.get(),
        pRequest->mIMetadataDynamic3.get(), pRequest->mOBufferMain1.get(),
        pRequest->mOBufferMain2.get(), pRequest->mOMetadataApp.get(),
        pRequest->mOMetadataHal.get());
    // --------------------------------
    MY_LOGD("PreTPI: TPIReqInfo(%p)", pRequest->mTPIReqInfo.get());
    if (pRequest->mTPIReqInfo) {
      pRequest->mTPIReqInfo->mCustomData =
                  std::make_shared<CustomData>(pRequest->mRequestNo);
      MY_LOGD("PreTPI: CustomData(%p/%ld/%d)",
                        pRequest->mTPIReqInfo->mCustomData.get(),
                        pRequest->mTPIReqInfo->mCustomData.use_count(),
                        pRequest->mRequestNo);
    }
    // --------------------------------
    in = in1 = in2 = in3 = out = nullptr;
    // check input buffer valid
    in1 = checkInBuffer(pRequest->mIBufferMain1, pRequest->mIBufferMain1_Info,
                        eJoinImageID_MAIN1, sIDMap, in1Size);
    in2 = checkInBuffer(pRequest->mIBufferMain2, pRequest->mIBufferMain2_Info,
                        eJoinImageID_MAIN2, sIDMap, in2Size);
    in3 = checkInBuffer(pRequest->mIBufferMain3, pRequest->mIBufferMain3_Info,
                        eJoinImageID_MAIN3, sIDMap, in3Size);

    // find master sensor & master size
    JoinImageID srcImageID = eJoinImageID_DEFAULT;
    if (in1 && master == pRequest->mIBufferMain1_Info.mISensorID) {
      masterSize = in1->getImgSize();
      srcImageID = eJoinImageID_MAIN1;
      in = in1;
    }
    if (in2 && master == pRequest->mIBufferMain2_Info.mISensorID) {
      masterSize = in2->getImgSize();
      srcImageID = eJoinImageID_MAIN2;
      in = in2;
    }
    if (in3 && master == pRequest->mIBufferMain3_Info.mISensorID) {
      masterSize = in3->getImgSize();
      srcImageID = eJoinImageID_MAIN3;
      in = in3;
    }
    // For 3 stream example
    float ApRatio = getAppZoomRatio(pRequest);
    bool three_stream = in1 && in2 && in3;
    // (TODO) this mapping can be query from Meta :
    // UW   : sID = 3
    // Wide : sID = 2
    // Tele : sID = 4
    if (three_stream) {
      if (ApRatio < 1) {
        // Select UW
        if (sIDMap.count(3)) srcImageID = sIDMap.at(3);
      } else if (ApRatio > 2) {
        // Select Tele
        if (sIDMap.count(4)) srcImageID = sIDMap.at(4);
      } else {
        // Select Wide
        if (sIDMap.count(2)) srcImageID = sIDMap.at(2);
      }

      switch (srcImageID) {
        case eJoinImageID_MAIN1:
          in = in1;
          master = pRequest->mIBufferMain1_Info.mISensorID;
          break;
        case eJoinImageID_MAIN2:
          in = in2;
          master = pRequest->mIBufferMain2_Info.mISensorID;
          break;
        case eJoinImageID_MAIN3:
          in = in3;
          master = pRequest->mIBufferMain3_Info.mISensorID;
          break;
        default:
          break;
      }
    }

    if (in && pRequest->mOBufferMain1) {
      MY_LOGD("[%s] No:%d", mProp.mName, pRequest->mRequestNo);
      auto warpOutSize = pRequest->mWarpOutSize1[master];
      auto inSize = in->getImgSize();
      MY_LOGD("IN/OUT size (%d,%d)", inSize.w, inSize.h);
      MY_LOGD("Master size (%d,%d)", masterSize.w, masterSize.h);
      MY_LOGD("warpOutSize (%d,%d)", warpOutSize.w, warpOutSize.h);
      drawStringOnBuffer(in, pRequest->mRequestNo,
                     inSize, false);

      pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = true;
      pRequest->mOBufferMain1_Info.mOSrcImageID = srcImageID;
      in->syncCache(mcam::eCACHECTRL_INVALID);
      drawString(400, 300, "XTRAW Cam: " + std::to_string(master) + ")",
                 in);
      // count zoom roi
      auto inRoi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
      MRectF outRoi;
      auto ratio = ((100 + mProp.mMargin) / 100.0);
      outRoi.p.x = inRoi.p.x / ratio;
      outRoi.p.y = inRoi.p.y / ratio;
      outRoi.s.w = inRoi.s.w / ratio;
      outRoi.s.h = inRoi.s.h / ratio;

      if (pRequest->mOBufferWarp1) {
        auto* warp = pRequest->mOBufferWarp1->acquire();
        auto& warp_info = pRequest->mOBufferWarp1_Info;
        demoWarpmap(pRequest, warp, warp_info, outRoi, warpOutSize, inSize);
      }
      // test record and ext buffer
      if (pRequest->mOBufferMain2) {
        if (isInline) {
          warpOutSize = pRequest->mWarpOutSize2[master];
          // update outROI
          inRoi = pRequest->mIBufferMain1_Info.mISrcZoomROI2;
          outRoi.p.x = inRoi.p.x / ratio;
          outRoi.p.y = inRoi.p.y / ratio;
          outRoi.s.w = inRoi.s.w / ratio;
          outRoi.s.h = inRoi.s.h / ratio;
        }
        // select ext buffer
        if (pRequest->mIBufferExt1 && srcImageID == eJoinImageID_MAIN1) {
          in = pRequest->mIBufferExt1->acquire();
          MY_LOGD("choose EXT1!!");
          srcImageID = eJoinImageID_EXT1;
          inSize = in->getImgSize();
        }
        if (pRequest->mIBufferExt2 && srcImageID == eJoinImageID_MAIN2) {
          in = pRequest->mIBufferExt2->acquire();
          MY_LOGD("choose EXT2!!");
          srcImageID = eJoinImageID_EXT2;
          inSize = in->getImgSize();
        }
        if (pRequest->mIBufferExt3 && srcImageID == eJoinImageID_MAIN3) {
          in = pRequest->mIBufferExt3->acquire();
          MY_LOGD("choose EXT3!!");
          srcImageID = eJoinImageID_EXT3;
          inSize = in->getImgSize();
        }
        MY_LOGD("OUT YUV2 exists means recording buffer exists");
        auto warpOutSize = pRequest->mWarpOutSize1[master];
        drawStringOnBuffer(in, pRequest->mRequestNo,
                     inSize, true);
        drawString(1000, 1500, "Rec Cam: " + std::to_string(master),
                  in);
        pRequest->mOBufferMain2_Info.mOUseSrcImageBuffer = true;
        pRequest->mOBufferMain2_Info.mOSrcImageID = srcImageID;

        // create warpmap
        if (pRequest->mOBufferWarp2) {
          auto* warp = pRequest->mOBufferWarp2->acquire();
          auto& warp_info = pRequest->mOBufferWarp2_Info;
          demoWarpmap(pRequest, warp, warp_info, outRoi,
                          warpOutSize, inSize);
        }
      }
      in->syncCache(mcam::eCACHECTRL_FLUSH);
    } else {
      MY_LOGD("bypass due to no output buffer");
      ret = false;
    }
    return ret;
  }
  void demoWarpmap(RequestPtr pRequest,
                   mcam::IImageBuffer* warp,
                   JoinImageInfo& warp_info,
                   MRectF& dstZoomROI,
                   MSize& warpOutSize,
                   MSize& inSize) {
    int stage = (pRequest->mRequestNo / 100) % 2;
    int step = (pRequest->mRequestNo % 100);
    step = (stage == 0) ? step : 100 - step;
    float ratio = (step) / 100.0;

    warp_info.mOSrcImageClip.s = inSize;
    warp_info.mODstImageClip.p.x = 0;
    warp_info.mODstImageClip.p.y = 0;  // center
    warp_info.mODstImageClip.s = inSize;
    warp_info.mODstZoomROI = dstZoomROI;
    warp_info.mOWarpOutSize = warpOutSize;
    genWarpMap(warp, warp_info);
  }
  void drawStringOnBuffer(mcam::IImageBuffer* buf,
                          int requestNo,
                          MSize& inSize,
                          MBOOL isRecord) {
    drawString(100, 0, "T" + std::to_string(getTestCaseNum()), buf);
    drawString(100, 100, "PTRAW: " + std::to_string(requestNo), buf);
    drawString(100, 200,
                 "IN (" + std::to_string(inSize.w) + "," +
                     std::to_string(inSize.h) + ")", buf);
    if (isRecord) {
      drawString(800, 400,
                      "RECORD: " + std::to_string(requestNo), buf);
    }
  }
};
REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, PRE_SAT_FUSION, MTK_FEATURE_UT_EXAMPLE);

/*****************************************************************************
 *  PRE_SIMPLE_SAT
 *****************************************************************************/
class PRE_SIMPLE_SAT : public PRE_TPI_UT_BASE {
 public:
  PRE_SIMPLE_SAT() : PRE_TPI_UT_BASE("PRE_SIMPLE_SAT") {
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    mProp.mIsAccessImg = MFALSE;
    mProp.mIsNeedScale = MFALSE;
  }
  bool negotiate(Selection& sel) {
    if (sel.mSelStage == eSelStage_CFG) {
      sel.mCfgOrder = getPluginOrder();
      sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
      sel.mCfgRun = property().mInitRun;

      sel.mIBufferMain1.setRequired(MTRUE);
      sel.mIBufferMain2.setRequired(MTRUE);
      sel.mOBufferMain1.setRequired(MTRUE);
    }
    return true;
  }
  bool process(RequestPtr pRequest, RequestCallbackPtr) {
    bool ret = true;
    int master = pRequest->mMasterID;
    MSize masterSize, in1Size, in2Size;
    IImageBuffer *in, *in1, *in2;

    in = in1 = in2 = nullptr;
    if (pRequest->mIBufferMain1) {
      in1 = pRequest->mIBufferMain1->acquire();
      in1Size = in1->getImgSize();
      MY_LOGD("IN1 size (%d,%d)", in1Size.w, in1Size.h);
    }
    if (pRequest->mIBufferMain2) {
      in2 = pRequest->mIBufferMain2->acquire();
      in2Size = in2->getImgSize();
      MY_LOGD("IN2 size (%d,%d)", in2Size.w, in2Size.h);
    }

    // find master sensor & master size
    JoinImageID srcImageID = eJoinImageID_DEFAULT;
    if (in1 && master == pRequest->mIBufferMain1_Info.mISensorID) {
      masterSize = in1->getImgSize();
      srcImageID = eJoinImageID_MAIN1;
      in = in1;
    }
    if (in2 && master == pRequest->mIBufferMain2_Info.mISensorID) {
      masterSize = in2->getImgSize();
      srcImageID = eJoinImageID_MAIN2;
      in = in2;
    }

    if (in && pRequest->mOBufferMain1) {
      MY_LOGD("[%s] No:%d", mProp.mName, pRequest->mRequestNo);

      auto inSize = in->getImgSize();
      MY_LOGD("IN/OUT size (%d,%d)", inSize.w, inSize.h);
      MY_LOGD("Master size (%d,%d)", masterSize.w, masterSize.h);

      pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = true;
      pRequest->mOBufferMain1_Info.mOSrcImageID = srcImageID;

      // When switch sensor, must specify SrcImgClip/DstImgClip
      // Source is master sensor buffer size
      // Dest must be selected sensor buffer size
      MRect crop;
      crop.s = masterSize;
      pRequest->mOBufferMain1_Info.mOSrcImageClip = crop;
      pRequest->mOBufferMain1_Info.mODstImageClip.s = inSize;
    } else {
      MY_LOGD("bypass due to no output buffer");
      ret = false;
    }
    return ret;
  }
};
REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, PRE_SIMPLE_SAT, MTK_FEATURE_UT_EXAMPLE);

/*****************************************************************************
 *  PRE_SPILT2
 *****************************************************************************/
class PRE_SPILT2 : public PRE_TPI_UT_BASE {
  std::queue<RequestPtr> Q;

 public:
  PRE_SPILT2() : PRE_TPI_UT_BASE("PRE_SPILT2") {
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    mProp.mIsAccessImg = MTRUE;
    mProp.mIsNeedWarp = MFALSE;
    mProp.mQueueCount = 1;
  }
  bool negotiate(Selection& sel) {
    if (sel.mSelStage == eSelStage_CFG) {
      sel.mCfgOrder = getPluginOrder();
      sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
      sel.mCfgRun = property().mInitRun;

      sel.mIBufferMain1.setRequired(MTRUE);
      sel.mOBufferMain1.setRequired(MTRUE);
      sel.mOBufferMain2.setRequired(MTRUE);
    }
    return true;
  }
  bool process(RequestPtr pRequest, RequestCallbackPtr) {
    // handle sensor 1 => out1
    if (pRequest->mIBufferMain1 && pRequest->mOBufferMain1) {
      auto* in = pRequest->mIBufferMain1->acquire();
      auto* out = pRequest->mOBufferMain1->acquire();
      copyImg(in, out);
      drawString(200, 300, "Preview: " + std::to_string(pRequest->mRequestNo),
                 out);
    }

    if (pRequest->mOBufferMain2) {
      MY_LOGD("OUT YUV2 exists means recording buffer exists");
      // handle sensor 1 => out2 with queue
      if (Q.size() < mProp.mQueueCount) {
        pRequest->mOQueueCmd = eJoinQueueCmd_PUSH;
        MY_LOGD("push only");
      } else {
        auto preRequest = Q.front();
        Q.pop();
        pRequest->mOQueueCmd = eJoinQueueCmd_PUSH_POP;

        MY_LOGD("pop & push, use source 1 as output");
        pRequest->mOBufferMain2_Info.mOUseSrcImageBuffer = false;
        pRequest->mOBufferMain2_Info.mOSrcImageID = eJoinImageID_MAIN1;

        if (preRequest->mIBufferMain1 && pRequest->mOBufferMain2) {
          auto* in = preRequest->mIBufferMain1->acquire();
          auto* out = pRequest->mOBufferMain2->acquire();
          copyImg(in, out);
          drawString(200, 300,
                     "Record Frame: " + std::to_string(preRequest->mRequestNo),
                     out);
          drawString(200, 400, "now: " + std::to_string(pRequest->mRequestNo),
                     out);
        }
      }
      Q.push(pRequest);
      pRequest->mOBufferMain2_Info.mIsQueued = MTRUE;
    } else {
      MY_LOGD("flush all");
      while (Q.size() > 0)
        Q.pop();
    }
    return MTRUE;
  }
};
REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, PRE_SPILT2, MTK_FEATURE_UT_EXAMPLE);

/*****************************************************************************
 *  PRE_SATEIS_INONE
 *****************************************************************************/
class PRE_SATEIS_INONE : public PRE_TPI_UT_BASE {
  std::queue<RequestPtr> Q;
  MSize mScaledDisplaySize;
  bool useScaledDisplay = false;
  bool isInline = false;

 public:
  PRE_SATEIS_INONE() : PRE_TPI_UT_BASE("PRE_SATEIS_INONE") {
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    mProp.mIsAccessImg = MTRUE;
    mProp.mIsNeedScale = MTRUE;
    mProp.mIsNeedWarp = MTRUE;

    mProp.mQueueCount = NSCam::Utils::Properties::
                          property_get_int32("vendor.debug.ptpi.s.qcount", 30);
    mProp.mMargin = NSCam::Utils::Properties::
                          property_get_int32("vendor.debug.ptpi.s.margin", 20);
    mProp.mP1F0AlignWide = NSCam::Utils::Properties::
                          property_get_int32("vendor.debug.ptpi.s.f0.align", 0);
    bool onlyF1Flag = NSCam::Utils::Properties::
                          property_get_int32("vendor.debug.ptpi.s.f1.flag", 1);
    if (onlyF1Flag) {
      mProp.mStreamSet = MTK_STREAM_F1 | MTK_STREAM_EXTF1;
    } else {
      mProp.mStreamSet = MTK_STREAM_F0 | MTK_STREAM_EXTF0;
    }
  }
  void sessionConfig(const SessionParam& param) {
    TPI_UT_BASE::sessionConfig(param);
    // get app target size
    MY_LOGD("recStreamSize.w(%d), recStreamSize.h(%d), reqFps(%d)",
            param.recStreamSize.w, param.recStreamSize.h, param.reqFps);
    if (param.recStreamSize.w >= UHD_VR_WIDTH
        || param.recStreamSize.h >= UHD_VR_HEIGHT) {
      mProp.mQueueCount = 20;
    }
    if (getTestCaseNum() == 104) {
      // Set wide sensor size as P1F0 upperbound for all sensor
      mProp.mP1F0AlignWide = MTRUE;
      MY_LOGD("TPI UT = 104, mP1F0AlignWide set true");
    }
  }
  bool negotiate(Selection& sel) {
    if (sel.mSelStage == eSelStage_CFG) {
      sel.mCfgOrder = getPluginOrder();
      sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
      sel.mCfgRun = property().mInitRun;
      sel.mCfgInplace = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.ptpi.s.inplace", 1);
      sel.mIBufferMain1.setRequired(MTRUE);
      sel.mIBufferMain2.setRequired(MTRUE);
      sel.mIBufferMain3.setRequired(MTRUE);
      sel.mIBufferScale1.setRequired(MTRUE);
      sel.mIBufferScale2.setRequired(MTRUE);
      sel.mIBufferScale3.setRequired(MTRUE);
      sel.mOBufferMain1.setRequired(MTRUE);
      sel.mOBufferMain2.setRequired(MTRUE);
      sel.mOBufferWarp1.setRequired(MTRUE);
      sel.mOBufferWarp2.setRequired(MTRUE);
      isInline = (sel.mTPICustomConfig.mPreTPIWarpRule ==
                  NSCam::NSPipelinePlugin::ONP2Node) ||
                  (sel.mIsInlineFlow)
                       ? true
                       : false;
      if (isInline) {
        MY_LOGD("set EXT for 4K");
        sel.mIBufferExt1.setRequired(MTRUE);
        sel.mIBufferExt2.setRequired(MTRUE);
        sel.mIBufferExt3.setRequired(MTRUE);
        sel.mIBufferExtScale1.setRequired(MTRUE);
        sel.mIBufferExtScale2.setRequired(MTRUE);
        sel.mIBufferExtScale3.setRequired(MTRUE);
      }
      if ((sel.mCfgInfo.mVideoSize.w >= UHD_VR_WIDTH ||
           sel.mCfgInfo.mVideoSize.h >= UHD_VR_HEIGHT) &&
          !isInline) {
        useScaledDisplay = true;
        mScaledDisplaySize = sel.mCfgInfo.mScaledDisplaySize;
      }
      MY_LOGD("useScaledDisplay(%d) mScaledDisplaySize(%dx%d)",
               useScaledDisplay, mScaledDisplaySize.w, mScaledDisplaySize.h);
    }
    return true;
  }
  bool process(RequestPtr pRequest, RequestCallbackPtr) {
    bool ret = true;
    int master = pRequest->mMasterID;
    MSize masterSize, in1Size, in2Size, in3Size;
    IImageBuffer *in, *in1, *in2, *in3, *out;
    std::map<int, JoinImageID> sIDMap;

    // print request
    MY_LOGD(
        "IN_BUF   :(inBufMain1:%p, inBufMain2:%p, inBufMain3:%p, "
                   "inBufScale1:%p, inBufScale2:%p, inBufScale3:%p)\n"
        "IN_EXTBUF:(inBufExt1:%p, inBufExt2:%p, inBufExt3:%p, "
                   "inBufExtScale1:%p, inBufExtScale2:%p, inBufExtScale3:%p)\n"
        "IN_META  :(AppMeta:%p, Hal1:%p, Hal2:%p, Hal3:%p, "
                   "P1Dyn1:%p, P1Dyn2:%p, P1Dyn3:%p)\n"
        "OUT_BUF  :(outBufMain1:%p, outBufMain2:%p)\n"
        "OUT_META :(outMetaApp:%p, outMetaHal:%p)",
        pRequest->mIBufferMain1.get(), pRequest->mIBufferMain2.get(),
        pRequest->mIBufferMain3.get(), pRequest->mIBufferScale1.get(),
        pRequest->mIBufferScale2.get(), pRequest->mIBufferScale3.get(),
        pRequest->mIBufferExt1.get(), pRequest->mIBufferExt2.get(),
        pRequest->mIBufferExt3.get(), pRequest->mIBufferExtScale1.get(),
        pRequest->mIBufferExtScale2.get(), pRequest->mIBufferExtScale3.get(),
        pRequest->mIMetadataApp.get(), pRequest->mIMetadataHal1.get(),
        pRequest->mIMetadataHal2.get(), pRequest->mIMetadataHal3.get(),
        pRequest->mIMetadataDynamic1.get(), pRequest->mIMetadataDynamic2.get(),
        pRequest->mIMetadataDynamic3.get(), pRequest->mOBufferMain1.get(),
        pRequest->mOBufferMain2.get(), pRequest->mOMetadataApp.get(),
        pRequest->mOMetadataHal.get());
    // --------------------------------
    MY_LOGD("PreTPI: TPIReqInfo(%p)", pRequest->mTPIReqInfo.get());
    if (pRequest->mTPIReqInfo) {
      pRequest->mTPIReqInfo->mCustomData =
                  std::make_shared<CustomData>(pRequest->mRequestNo);
      MY_LOGD("PreTPI: CustomData(%p/%ld/%d)",
                        pRequest->mTPIReqInfo->mCustomData.get(),
                        pRequest->mTPIReqInfo->mCustomData.use_count(),
                        pRequest->mRequestNo);
    }
    // --------------------------------
    in = in1 = in2 = in3 = out = nullptr;
    // check input buffer valid
    in1 = checkInBuffer(pRequest->mIBufferMain1, pRequest->mIBufferMain1_Info,
                        eJoinImageID_MAIN1, sIDMap, in1Size);
    in2 = checkInBuffer(pRequest->mIBufferMain2, pRequest->mIBufferMain2_Info,
                        eJoinImageID_MAIN2, sIDMap, in2Size);
    in3 = checkInBuffer(pRequest->mIBufferMain3, pRequest->mIBufferMain3_Info,
                        eJoinImageID_MAIN3, sIDMap, in3Size);

    // find master sensor & master size
    JoinImageID srcImageID = eJoinImageID_DEFAULT;
    if (in1 && master == pRequest->mIBufferMain1_Info.mISensorID) {
      masterSize = in1->getImgSize();
      srcImageID = eJoinImageID_MAIN1;
      in = in1;
      out = pRequest->mIBufferScale1->acquire();  // draw to scale buffer
    }
    if (in2 && master == pRequest->mIBufferMain2_Info.mISensorID) {
      masterSize = in2->getImgSize();
      srcImageID = eJoinImageID_MAIN2;
      in = in2;
      out = pRequest->mIBufferScale2->acquire();  // draw to scale buffer
    }
    if (in3 && master == pRequest->mIBufferMain3_Info.mISensorID) {
      masterSize = in3->getImgSize();
      srcImageID = eJoinImageID_MAIN3;
      in = in3;
      out = pRequest->mIBufferScale3->acquire();  // draw to scale buffer
    }
    // For 3 stream example
    float ApRatio = getAppZoomRatio(pRequest);
    bool three_stream = in1 && in2 && in3;
    // (TODO) this mapping can be query from Meta :
    // UW   : sID = 3
    // Wide : sID = 2
    // Tele : sID = 4
    if (three_stream) {
      if (ApRatio < 1) {
        // Select UW
        if (sIDMap.count(3)) srcImageID = sIDMap.at(3);
      } else if (ApRatio > 2) {
        // Select Tele
        if (sIDMap.count(4)) srcImageID = sIDMap.at(4);
      } else {
        // Select Wide
        if (sIDMap.count(2)) srcImageID = sIDMap.at(2);
      }

      switch (srcImageID) {
        case eJoinImageID_MAIN1:
          in = in1;
          out = pRequest->mIBufferScale1->acquire();
          master = pRequest->mIBufferMain1_Info.mISensorID;
          break;
        case eJoinImageID_MAIN2:
          in = in2;
          out = pRequest->mIBufferScale2->acquire();
          master = pRequest->mIBufferMain2_Info.mISensorID;
          break;
        case eJoinImageID_MAIN3:
          in = in3;
          out = pRequest->mIBufferScale3->acquire();
          master = pRequest->mIBufferMain3_Info.mISensorID;
          break;
        default:
          break;
      }
    }

    if (in && pRequest->mOBufferMain1) {
      MY_LOGD("[%s] No:%d", mProp.mName, pRequest->mRequestNo);
      auto warpOutSize = pRequest->mWarpOutSize1[master];
      auto inSize = in->getImgSize();
      MY_LOGD("IN/OUT size (%d,%d)", inSize.w, inSize.h);
      MY_LOGD("Master size (%d,%d)", masterSize.w, masterSize.h);
      MY_LOGD("warpOutSize (%d,%d)", warpOutSize.w, warpOutSize.h);
      drawStringOnBuffer(out, pRequest->mRequestNo,
                     inSize, false);

      pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = true;
      pRequest->mOBufferMain1_Info.mOSrcImageID = srcImageID;

      // count zoom roi
      auto inRoi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
      MRectF outRoi;
      auto ratio = ((100 + mProp.mMargin) / 100.0);
      outRoi.p.x = inRoi.p.x / ratio;
      outRoi.p.y = inRoi.p.y / ratio;
      outRoi.s.w = inRoi.s.w / ratio;
      outRoi.s.h = inRoi.s.h / ratio;
      if (pRequest->mOBufferWarp1) {
        auto* warp = pRequest->mOBufferWarp1->acquire();
        auto& warp_info = pRequest->mOBufferWarp1_Info;
        if (useScaledDisplay) {
          MSize scaleWarpOutSize = mScaledDisplaySize;
          MRectF loseless_crop, scaled_roi;
          genMarginOffSize(mScaledDisplaySize, mProp.mMargin, scaleWarpOutSize);
          genLoseLessCrop(pRequest, mScaledDisplaySize, scaleWarpOutSize,
                          loseless_crop, scaled_roi);
          demoWarpmap(pRequest, warp, warp_info, scaled_roi,
             scaleWarpOutSize, mScaledDisplaySize);
          // set LoseLessCrop
          pRequest->mLoseLessCrop = loseless_crop;
        } else {
          demoWarpmap(pRequest, warp, warp_info, outRoi, warpOutSize, inSize);
        }
      }
      // test record and ext buffer
      if (pRequest->mOBufferMain2) {
        MY_LOGD("OUT YUV2 exists means recording buffer exists");
        auto warpOutSize = pRequest->mWarpOutSize1[master];
        if (isInline) {
          warpOutSize = pRequest->mWarpOutSize2[master];
          // update outROI
          inRoi = pRequest->mIBufferMain1_Info.mISrcZoomROI2;
          outRoi.p.x = inRoi.p.x / ratio;
          outRoi.p.y = inRoi.p.y / ratio;
          outRoi.s.w = inRoi.s.w / ratio;
          outRoi.s.h = inRoi.s.h / ratio;
        }
        // select ext buffer
        if (pRequest->mIBufferExtScale1 && srcImageID == eJoinImageID_MAIN1) {
          in = pRequest->mIBufferExt1->acquire();
          out = pRequest->mIBufferExtScale1->acquire();
          MY_LOGD("choose EXT1!!");
          srcImageID = eJoinImageID_EXT1;
          inSize = in->getImgSize();
        }
        if (pRequest->mIBufferExtScale2 && srcImageID == eJoinImageID_MAIN2) {
          in = pRequest->mIBufferExt2->acquire();
          out = pRequest->mIBufferExtScale2->acquire();
          MY_LOGD("choose EXT2!!");
          srcImageID = eJoinImageID_EXT2;
          inSize = in->getImgSize();
        }
        if (pRequest->mIBufferExtScale3 && srcImageID == eJoinImageID_MAIN3) {
          in = pRequest->mIBufferExt3->acquire();
          out = pRequest->mIBufferExtScale3->acquire();
          MY_LOGD("choose EXT3!!");
          srcImageID = eJoinImageID_EXT3;
          inSize = in->getImgSize();
        }
        drawStringOnBuffer(out, pRequest->mRequestNo,
                     inSize, true);

        pRequest->mOBufferMain2_Info.mOUseSrcImageBuffer = true;
        pRequest->mOBufferMain2_Info.mOSrcImageID = srcImageID;

        // create warpmap
        if (pRequest->mOBufferWarp2) {
          auto* warp = pRequest->mOBufferWarp2->acquire();
          auto& warp_info = pRequest->mOBufferWarp2_Info;
          demoWarpmap(pRequest, warp, warp_info, outRoi,
                          warpOutSize, inSize);
        }
      }

    } else {
      MY_LOGD("bypass due to no output buffer");
      ret = false;
    }
    return ret;
  }
  void demoWarpmap(RequestPtr pRequest,
                   mcam::IImageBuffer* warp,
                   JoinImageInfo& warp_info,
                   MRectF& dstZoomROI,
                   MSize& warpOutSize,
                   MSize& inSize) {
    int stage = (pRequest->mRequestNo / 100) % 2;
    int step = (pRequest->mRequestNo % 100);
    step = (stage == 0) ? step : 100 - step;
    float ratio = (step) / 100.0;

    warp_info.mOSrcImageClip.s = inSize;
    warp_info.mODstImageClip.p.x = 0;
    warp_info.mODstImageClip.p.y = 0;  // center
    warp_info.mODstImageClip.s = inSize;
    warp_info.mODstZoomROI = dstZoomROI;
    warp_info.mOWarpOutSize = warpOutSize;
    genWarpMap(warp, warp_info);
  }
  void drawStringOnBuffer(mcam::IImageBuffer* buf,
                          int requestNo,
                          MSize& inSize,
                          MBOOL isRecord) {
    drawString(100, 0, "T" + std::to_string(getTestCaseNum()), buf);
    drawString(100, 100, "P: " + std::to_string(requestNo), buf);
    drawString(100, 200,
                 "IN (" + std::to_string(inSize.w) + "," +
                     std::to_string(inSize.h) + ")", buf);
    if (isRecord) {
      drawString(100, 400,
                      "RECORD: " + std::to_string(requestNo), buf);
    }
  }
};
REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, PRE_SATEIS_INONE
                                  , MTK_FEATURE_UT_EXAMPLE);

/*****************************************************************************
 *  PRE_SAT_EXT
 *****************************************************************************/
class PRE_SAT_EXT : public PRE_TPI_UT_BASE {
  bool isInline = false;
  float mWarpRemainRatio = 1.0f;

 public:
  PRE_SAT_EXT() : PRE_TPI_UT_BASE("PRE_SAT_EXT") {
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    mProp.mIsAccessImg = MTRUE;
    mProp.mIsNeedScale = MTRUE;
  }
  bool negotiate(Selection& sel) {
    if (sel.mSelStage == eSelStage_CFG) {
      sel.mCfgOrder = getPluginOrder();
      sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
      sel.mCfgRun = property().mInitRun;
      sel.mCfgInplace = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.ptpi.s.inplace", 1);
      sel.mIBufferMain1.setRequired(MTRUE);
      sel.mIBufferMain2.setRequired(MTRUE);
      sel.mIBufferMain3.setRequired(MTRUE);
      sel.mOBufferMain1.setRequired(MTRUE);
      sel.mOBufferMain2.setRequired(MTRUE);
      isInline = (sel.mTPICustomConfig.mPreTPIWarpRule ==
                  NSCam::NSPipelinePlugin::ONP2Node) ||
                  (sel.mIsInlineFlow)
                       ? true
                       : false;
      if (isInline) {
        MY_LOGD("set EXT for 4K");
        sel.mIBufferExt1.setRequired(MTRUE);
        sel.mIBufferExt2.setRequired(MTRUE);
        sel.mIBufferExt3.setRequired(MTRUE);
        sel.mIBufferExtScale1.setRequired(MTRUE);
        sel.mIBufferExtScale2.setRequired(MTRUE);
        sel.mIBufferExtScale3.setRequired(MTRUE);
      }
      mWarpRemainRatio = sel.mTPICustomConfig.mWarpRemainRatio;
    }
    return true;
  }
  bool process(RequestPtr pRequest, RequestCallbackPtr) {
    bool ret = true;
    int master = pRequest->mMasterID;
    MSize in1Size, in2Size, in3Size, masterSize, masterExtSize;
    IImageBuffer *in, *in1, *in2, *in3, *outRecord;
    std::map<int, JoinImageID> sIDMap;
    // print request
    MY_LOGD(
        "IN_BUF   :(inBufMain1:%p, inBufMain2:%p, inBufMain3:%p, "
                   "inBufScale1:%p, inBufScale2:%p, inBufScale3:%p)\n"
        "IN_EXTBUF:(inBufExt1:%p, inBufExt2:%p, inBufExt3:%p, "
                   "inBufExtScale1:%p, inBufExtScale2:%p, inBufExtScale3:%p)\n"
        "IN_META  :(AppMeta:%p, Hal1:%p, Hal2:%p, Hal3:%p, "
                   "P1Dyn1:%p, P1Dyn2:%p, P1Dyn3:%p)\n"
        "OUT_BUF  :(outBufMain1:%p, outBufMain2:%p)\n"
        "OUT_META :(outMetaApp:%p, outMetaHal:%p)",
        pRequest->mIBufferMain1.get(), pRequest->mIBufferMain2.get(),
        pRequest->mIBufferMain3.get(), pRequest->mIBufferScale1.get(),
        pRequest->mIBufferScale2.get(), pRequest->mIBufferScale3.get(),
        pRequest->mIBufferExt1.get(), pRequest->mIBufferExt2.get(),
        pRequest->mIBufferExt3.get(), pRequest->mIBufferExtScale1.get(),
        pRequest->mIBufferExtScale2.get(), pRequest->mIBufferExtScale3.get(),
        pRequest->mIMetadataApp.get(), pRequest->mIMetadataHal1.get(),
        pRequest->mIMetadataHal2.get(), pRequest->mIMetadataHal3.get(),
        pRequest->mIMetadataDynamic1.get(), pRequest->mIMetadataDynamic2.get(),
        pRequest->mIMetadataDynamic3.get(), pRequest->mOBufferMain1.get(),
        pRequest->mOBufferMain2.get(), pRequest->mOMetadataApp.get(),
        pRequest->mOMetadataHal.get());

    in = in1 = in2 = in3 = outRecord = nullptr;
    // check input buffer valid
    in1 = checkInBuffer(pRequest->mIBufferMain1, pRequest->mIBufferMain1_Info,
                        eJoinImageID_MAIN1, sIDMap, in1Size);
    in2 = checkInBuffer(pRequest->mIBufferMain2, pRequest->mIBufferMain2_Info,
                        eJoinImageID_MAIN2, sIDMap, in2Size);
    in3 = checkInBuffer(pRequest->mIBufferMain3, pRequest->mIBufferMain3_Info,
                        eJoinImageID_MAIN3, sIDMap, in3Size);

    JoinImageID srcImageID = eJoinImageID_DEFAULT;
    if (in1 && master == pRequest->mIBufferMain1_Info.mISensorID) {
      masterSize = in1->getImgSize();
      if (pRequest->mIBufferExt1) {
        masterExtSize = pRequest->mIBufferExt1->acquire()->getImgSize();
      }
      srcImageID = eJoinImageID_MAIN1;
      in = in1;
    }
    if (in2 && master == pRequest->mIBufferMain2_Info.mISensorID) {
      masterSize = in2->getImgSize();
      if (pRequest->mIBufferExt2) {
        masterExtSize = pRequest->mIBufferExt2->acquire()->getImgSize();
      }
      srcImageID = eJoinImageID_MAIN2;
      in = in2;
    }
    if (in3 && master == pRequest->mIBufferMain3_Info.mISensorID) {
      masterSize = in3->getImgSize();
      if (pRequest->mIBufferExt3) {
        masterExtSize = pRequest->mIBufferExt3->acquire()->getImgSize();
      }
      srcImageID = eJoinImageID_MAIN3;
      in = in3;
    }
    // For 3 stream example
    float ApRatio = getAppZoomRatio(pRequest);
    bool three_stream = in1 && in2 && in3;
    // (TODO) this mapping can be query from Meta :
    // UW   : sID = 3
    // Wide : sID = 2
    // Tele : sID = 4
    if (three_stream) {
      if (ApRatio < 1) {
        // Select UW
        if (sIDMap.count(3)) srcImageID = sIDMap.at(3);
      } else if (ApRatio > 2) {
        // Select Tele
        if (sIDMap.count(4)) srcImageID = sIDMap.at(4);
      } else {
        // Select Wide
        if (sIDMap.count(2)) srcImageID = sIDMap.at(2);
      }

      switch (srcImageID) {
        case eJoinImageID_MAIN1:
          in = in1;
          master = pRequest->mIBufferMain1_Info.mISensorID;
          break;
        case eJoinImageID_MAIN2:
          in = in2;
          master = pRequest->mIBufferMain2_Info.mISensorID;
          break;
        case eJoinImageID_MAIN3:
          in = in3;
          master = pRequest->mIBufferMain3_Info.mISensorID;
          break;
        default:
          break;
      }
    }

    if (in && pRequest->mOBufferMain1) {
      MY_LOGD("[%s] No:%d", mProp.mName, pRequest->mRequestNo);
      auto inSize = in->getImgSize();
      MY_LOGD("IN/OUT size (%d,%d)", inSize.w, inSize.h);

      pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = true;
      pRequest->mOBufferMain1_Info.mOSrcImageID = srcImageID;

      // When switch sensor, must specify SrcImgClip/DstImgClip
      // Source is master sensor buffer size
      // Dest must be selected sensor buffer size
      MRect crop;
      crop.s = masterSize;
      pRequest->mOBufferMain1_Info.mOSrcImageClip = crop;
      pRequest->mOBufferMain1_Info.mODstImageClip.s = inSize;
      // pRequest->mOBufferMain1_Info.mODstZoomROI = outRoi1;

      // test record and ext buffer
      if (isInline && pRequest->mOBufferMain2) {
        MY_LOGD("OUT YUV2 exists means sat is4K and Main2Store for EXT");
        // select ext buffer
        if (srcImageID == eJoinImageID_MAIN1) {
          if (pRequest->mIBufferExt1) {
            outRecord = pRequest->mIBufferExt1->acquire();
            srcImageID = eJoinImageID_EXT1;
            inSize = outRecord->getImgSize();
            masterSize = masterExtSize;
            MY_LOGD("EXTIN1 size (%d,%d)", inSize.w, inSize.h);
          }
        } else if (srcImageID == eJoinImageID_MAIN2) {
          if (pRequest->mIBufferExt2) {
            outRecord = pRequest->mIBufferExt2->acquire();
            srcImageID = eJoinImageID_EXT2;
            inSize = outRecord->getImgSize();
            masterSize = masterExtSize;
            MY_LOGD("EXTIN2 size (%d,%d)", inSize.w, inSize.h);
          }
        } else if (srcImageID == eJoinImageID_MAIN3) {
          if (pRequest->mIBufferExt3) {
            outRecord = pRequest->mIBufferExt3->acquire();
            srcImageID = eJoinImageID_EXT3;
            inSize = outRecord->getImgSize();
            masterSize = masterExtSize;
            MY_LOGD("EXTIN3 size (%d,%d)", inSize.w, inSize.h);
          }
        }

        MRect crop;
        crop.s = masterSize;
        pRequest->mOBufferMain2_Info.mOSrcImageClip = crop;
        pRequest->mOBufferMain2_Info.mODstImageClip.s = inSize;
        // pRequest->mOBufferMain2_Info.mODstZoomROI = outRoi2;

        pRequest->mOBufferMain2_Info.mOUseSrcImageBuffer = true;
        pRequest->mOBufferMain2_Info.mOSrcImageID = srcImageID;
      }
    } else {
      MY_LOGD("bypass due to no output buffer");
      ret = false;
    }
    return ret;
  }
};
REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, PRE_SAT_EXT, MTK_FEATURE_UT_EXAMPLE);

/*****************************************************************************
 *  PRE_EIS_EXT
 *****************************************************************************/
class PRE_EIS_EXT : public PRE_TPI_UT_BASE {
  // For 4K queue
  std::queue<RequestPtr> Q;
  // For FHD queue
  std::queue<QData> mReqQueue;
  MSize mScaledDisplaySize;
  bool useScaledDisplay = false;
  bool isInline = false;
  bool onlyF1Flag = false;

 public:
  PRE_EIS_EXT() : PRE_TPI_UT_BASE("PRE_EIS_EXT") {
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    mProp.mIsAccessImg = MTRUE;
    mProp.mIsNeedWarp = MTRUE;
    mProp.mIsNeedScale = MTRUE;
    mProp.mQueueCount = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.ptpi.s.queue", 25);
    onlyF1Flag = NSCam::Utils::Properties::
                          property_get_int32("vendor.debug.ptpi.s.f1.flag", 1);
    if (onlyF1Flag && mProp.mIsNeedScale) {
      mProp.mStreamSet = MTK_STREAM_F1 | MTK_STREAM_EXTF1;
    } else {
      mProp.mStreamSet = MTK_STREAM_F0 | MTK_STREAM_EXTF0;
    }
  }
  void sessionConfig(const SessionParam& param) {
    TPI_UT_BASE::sessionConfig(param);
    // get app target size
    MY_LOGD("recStreamSize.w(%d), recStreamSize.h(%d), reqFps(%d)",
            param.recStreamSize.w, param.recStreamSize.h, param.reqFps);
    if (param.recStreamSize.w >= UHD_VR_WIDTH
        || param.recStreamSize.h >= UHD_VR_HEIGHT) {
      mProp.mQueueCount = 20;
    }
    if (param.recStreamSize.size() == 0) {
      // picture mode
      mProp.mQueueCount = 0;
    }
  }
  bool negotiate(Selection& sel) {
    if (sel.mSelStage == eSelStage_CFG) {
      sel.mCfgOrder = getPluginOrder();
      sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
      sel.mCfgRun = property().mInitRun;
      isInline = (sel.mTPICustomConfig.mPreTPIWarpRule ==
                  NSCam::NSPipelinePlugin::ONP2Node) ||
                  (sel.mIsInlineFlow)
                       ? true
                       : false;
      sel.mIBufferMain1.setRequired(MTRUE);
      sel.mIBufferMain2.setRequired(MTRUE);
      sel.mIBufferScale1.setRequired(MTRUE);
      sel.mIBufferScale2.setRequired(MTRUE);
      sel.mOBufferMain1.setRequired(MTRUE);
      sel.mOBufferMain2.setRequired(MTRUE);
      sel.mOBufferWarp1.setRequired(MTRUE);
      sel.mOBufferWarp2.setRequired(MTRUE);
      if ((sel.mCfgInfo.mVideoSize.w >= UHD_VR_WIDTH ||
           sel.mCfgInfo.mVideoSize.h >= UHD_VR_HEIGHT) &&
          !isInline) {
        useScaledDisplay = true;
        mScaledDisplaySize = sel.mCfgInfo.mScaledDisplaySize;
      }
      MY_LOGD("useScaledDisplay(%d) mScaledDisplaySize(%dx%d)",
               useScaledDisplay, mScaledDisplaySize.w, mScaledDisplaySize.h);
    }
    return true;
  }
  bool process(RequestPtr pRequest, RequestCallbackPtr) {
    // handle sensor 1 => out1
    MY_LOGD("enter PRE_EIS_EXT No=%d, isFlushing=%d", pRequest->mRequestNo,
              pRequest->mIsFlushing);
    if (pRequest->mIBufferMain1 && pRequest->mOBufferMain1) {
      pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = true;
      pRequest->mOBufferMain1_Info.mOSrcImageID = eJoinImageID_MAIN1;

      // Demo to modify warpmap
      auto* in = pRequest->mIBufferMain1->acquire();
      auto* scaleBuf = pRequest->mIBufferScale1->acquire();
      auto inSize = in->getImgSize();
      auto outRoi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
      if (!onlyF1Flag) {
        drawStringOnBuffer(in, pRequest->mRequestNo, false);
      } else {
        drawStringOnBuffer(scaleBuf, pRequest->mRequestNo, false);
      }
      if (pRequest->mOBufferWarp1) {
        auto* warp = pRequest->mOBufferWarp1->acquire();
        auto& warp_info = pRequest->mOBufferWarp1_Info;
        auto warpOutSize =
            pRequest->mWarpOutSize1[pRequest->mIBufferMain1_Info.mISensorID];
        if (useScaledDisplay) {
          MSize scaleWarpOutSize = mScaledDisplaySize;
          MRectF loseless_crop, scaled_roi;
          genMarginOffSize(mScaledDisplaySize, mProp.mMargin, scaleWarpOutSize);
          genLoseLessCrop(pRequest, mScaledDisplaySize, scaleWarpOutSize,
                          loseless_crop, scaled_roi);
          demoWarpmap(pRequest, warp, warp_info, scaled_roi,
             scaleWarpOutSize, mScaledDisplaySize);
          // set LoseLessCrop
          pRequest->mLoseLessCrop = loseless_crop;
        } else {
          demoWarpmap(pRequest, warp, warp_info, outRoi, warpOutSize, inSize);
        }
        MY_LOGD("Prepare Preview OBufferWarp1 Clip(%f,%f) WarpSize(%d,%d) ",
                warp_info.mODstImageClip.s.w, warp_info.mODstImageClip.s.h,
                warpOutSize.w, warpOutSize.h);
      }
      // pRequest->mOBufferMain1_Info.mODstZoomROI = outRoi;
      // to output currect image clip for this example
      // pRequest->mOBufferMain1_Info.mODstImageClip.s = inSize;
      // sw-->hw read need flush
      if (!onlyF1Flag) {
        in->syncCache(mcam::eCACHECTRL_FLUSH);
      } else {
        scaleBuf->syncCache(mcam::eCACHECTRL_FLUSH);
      }
    }
    // Inline
    if (isInline && pRequest->mOBufferMain2 && mProp.mQueueCount > 0) {
      MY_LOGD("OUT YUV2 exists means Inline recording buffer exists");
      // handle sensor 1 => out2 with queue
      JoinImageID srcImageID = eJoinImageID_DEFAULT;
      MSize inSize;
      if (isInline && pRequest->mIBufferMain2) {
        srcImageID = eJoinImageID_MAIN2;
        auto* in = pRequest->mIBufferMain2->acquire();
        inSize = in->getImgSize();
        MY_LOGD("IN2 size (%d,%d)", inSize.w, inSize.h);
        pRequest->mOBufferMain2_Info.mOUseSrcImageBuffer = true;
        pRequest->mOBufferMain2_Info.mOSrcImageID = srcImageID;
      }
      if (pRequest->mIsFlushing) {
        pRequest->mOQueueCmd = eJoinQueueCmd_FLUSH;
        // Produce for inline Record Warp
        if (pRequest->mOBufferWarp2) {
          auto* warp = pRequest->mOBufferWarp2->acquire();
          auto& warp_info = pRequest->mOBufferWarp2_Info;
          auto warpOutSize =
              pRequest->mWarpOutSize2[pRequest->mIBufferMain2_Info
                                          .mISensorID];
          auto outRoi = pRequest->mIBufferMain2_Info.mISrcZoomROI2;
          demoWarpmap(pRequest, warp, warp_info, outRoi, warpOutSize, inSize);
          // pRequest->mOBufferMain2_Info.mODstZoomROI = outRoi;
          // pRequest->mOBufferMain2_Info.mODstImageClip.s = inSize;
        }
      } else {
        if (Q.size() < mProp.mQueueCount) {
          pRequest->mOQueueCmd = eJoinQueueCmd_PUSH;
          MY_LOGD("[Inline]push only into Q(%zu), ", Q.size());
        } else {
          pRequest->mOQueueCmd = eJoinQueueCmd_PUSH_POP;
          MY_LOGD("[Inline]pop & push");
          auto preRequest = Q.front();
          Q.pop();
          if (preRequest->mIBufferMain2) {
            auto* in = preRequest->mIBufferMain2->acquire();
            auto* scaleBuf = preRequest->mIBufferScale2->acquire();
            auto inSize = in->getImgSize();
            MY_LOGD(" use prev imain2(%d,%d) in queue pop", inSize.w,
                    inSize.h);
            if (!onlyF1Flag) {
              drawStringOnBuffer(in, preRequest->mRequestNo, true);
            } else {
              drawStringOnBuffer(scaleBuf, preRequest->mRequestNo, true);
            }
            // Produce for Record Warp
            if (pRequest->mOBufferWarp2) {
              auto* warp = pRequest->mOBufferWarp2->acquire();
              auto& warp_info = pRequest->mOBufferWarp2_Info;
              auto warpOutSize =
                  preRequest->mWarpOutSize2[preRequest->mIBufferMain2_Info
                                              .mISensorID];
              auto outRoi = preRequest->mIBufferMain2_Info.mISrcZoomROI2;
              demoWarpmap(pRequest, warp, warp_info, outRoi,
                          warpOutSize, inSize);
              // pRequest->mOBufferMain2_Info.mODstZoomROI = outRoi;
              // pRequest->mOBufferMain2_Info.mODstImageClip.s = inSize;
            }
            // sw-->hw read need flush
            if (!onlyF1Flag) {
              in->syncCache(mcam::eCACHECTRL_FLUSH);
            } else {
              scaleBuf->syncCache(mcam::eCACHECTRL_FLUSH);
            }
          }
        }
        Q.push(pRequest);
        pRequest->mOBufferMain2_Info.mIsQueued = MTRUE;
      }
    } else if (isInline) {
      MY_LOGD("flush Q all in Inline");
      while (Q.size() > 0) {
        Q.pop();
      }
    }
    // NonInline
    if (!isInline && pRequest->mOBufferMain2 && mProp.mQueueCount > 0) {
      MY_LOGD("OUT YUV2 exists NonInline recording should not send to MCNR");
      JoinImageID srcImageID = eJoinImageID_MAIN1;
      auto* in = pRequest->mIBufferMain1->acquire();
      auto inSize = in->getImgSize();
      MY_LOGD("Record IN (%d,%d)", inSize.w, inSize.h);
      if (pRequest->mIsFlushing) {
        pRequest->mOQueueCmd = eJoinQueueCmd_FLUSH;
      } else {
        if (mReqQueue.size() < mProp.mQueueCount) {
          pRequest->mOQueueCmd = eJoinQueueCmd_PUSH;
          MY_LOGD("[NonInline]push req(%d) only into mReqQueue(%zu), ",
                  pRequest->mRequestNo, mReqQueue.size());
        } else {
          pRequest->mOQueueCmd = eJoinQueueCmd_PUSH_POP;
          MY_LOGD("pop & push, use now for preview QueuePop for Record");
          auto preRequest = mReqQueue.front();
          mReqQueue.pop();
          MY_LOGD(
              "WarpQueue pop Req(%d), mInputSize(%d,%d) mTargetOutSize(%d,%d)"
              "mTargetCrop (%f,%f,%f,%f)",
              preRequest.mRequestNo, preRequest.mInputSize.w,
              preRequest.mInputSize.h, preRequest.mTargetOutSize.w,
              preRequest.mTargetOutSize.h, preRequest.mTargetCrop.s.w,
              preRequest.mTargetCrop.s.h, preRequest.mTargetCrop.p.x,
              preRequest.mTargetCrop.p.y);
          // Produce for Record Warp
          if (pRequest->mOBufferWarp2) {
            MY_LOGD("use pop for Record Warp");
            auto* warp = pRequest->mOBufferWarp2->acquire();
            auto& warp_info = pRequest->mOBufferWarp2_Info;
            auto preInSize = preRequest.mInputSize;
            auto preWarpOutSize = preRequest.mTargetOutSize;
            auto preOutRoi = preRequest.mTargetCrop;
            demoWarpmap(pRequest, warp, warp_info, preOutRoi,
                        preWarpOutSize, preInSize);
            MY_LOGD("Prepare Record OBufferWarp2 Clip(%f,%f) ZoomROI(%f,%f) "
                    "WarpSize(%d,%d) ",
                    warp_info.mODstImageClip.s.w, warp_info.mODstImageClip.s.h,
                    warp_info.mODstZoomROI.s.w, warp_info.mODstZoomROI.s.h,
                    warp_info.mOWarpOutSize.w, warp_info.mOWarpOutSize.h);
          }
        }
        auto warpOutSize = pRequest
                    ->mWarpOutSize1[pRequest->mIBufferMain1_Info.mISensorID];
        auto& outRoi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
        QData newData(pRequest->mRequestNo, inSize, warpOutSize, outRoi);
        MY_LOGD(
            "WarpQueue push Req=%d, insize (%d,%d) "
            "warpOutSize (%d,%d) mISrcZoomROI (%f,%f,%f,%f)",
            pRequest->mRequestNo, inSize.w, inSize.h,
            warpOutSize.w, warpOutSize.h,
            outRoi.s.w, outRoi.s.h, outRoi.p.x, outRoi.p.y);
        mReqQueue.push(newData);
      }
    } else if (!isInline) {
      MY_LOGD("flush mReqQueue all in NonInline");
      if (pRequest->mIsFlushing) {
        pRequest->mOQueueCmd = eJoinQueueCmd_FLUSH;
      }
      while (mReqQueue.size() > 0) {
        mReqQueue.pop();
      }
    }
    MY_LOGD("-");
    return MTRUE;
  }
  void demoWarpmap(RequestPtr pRequest,
                   mcam::IImageBuffer* warp,
                   JoinImageInfo& warp_info,
                   MRectF& dstZoomROI,
                   MSize& warpOutSize,
                   MSize& inSize) {
    int stage = (pRequest->mRequestNo / 100) % 2;
    int step = (pRequest->mRequestNo % 100);
    step = (stage == 0) ? step : 100 - step;
    float ratio = (step) / 100.0;

    warp_info.mOSrcImageClip.s = inSize;
    warp_info.mODstImageClip.p.x = 0;
    warp_info.mODstImageClip.p.y = 0;  // center
    warp_info.mODstImageClip.s = inSize;
    warp_info.mODstZoomROI = dstZoomROI;
    warp_info.mOWarpOutSize = warpOutSize;
    genWarpMap(warp, warp_info);
  }
  void drawStringOnBuffer(mcam::IImageBuffer* buf,
                          int requestNo,
                          MBOOL isRecord) {
    drawString(100, 0, "T" + std::to_string(getTestCaseNum()), buf);
    drawString(100, 100, "P: " + std::to_string(requestNo), buf);
    if (isRecord) {
      drawString(100, 200,
                      "RECORD: " + std::to_string(requestNo), buf);
    }
  }
};
REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, PRE_EIS_EXT, MTK_FEATURE_UT_EXAMPLE);

static void setupVrpPureHWMEConfig(NSCam::Vrp::ConfigYuvMcnr& cfg) {
  cfg.customHint;  // TODO(MTK): wait for tuning enum

  constexpr auto inputFmt = NSCam::EImageFormat::eImgFmt_Y8;
  const MSize l0Size(576, 320);
  const MSize l1Size(144, 80);
  constexpr auto outputFmt = NSCam::EImageFormat::eImgFmt_WARP_2PLANE;
  const MSize mmapSize(289, 161);

  for (const auto& id : cfg.sensorIds) {
    {  // inputStat0
      auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder();
      builder->setStreamName("inputStat0");
      builder->setImgFormat(inputFmt);
      builder->setImgSize(l0Size);
      cfg.mInStreamMap[id].inputStat0 = builder->build();
    }
    {  // inputTStat0
      auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder();
      builder->setStreamName("inputTStat0");
      builder->setImgFormat(inputFmt);
      builder->setImgSize(l0Size);
      cfg.mInStreamMap[id].inputTStat0 = builder->build();
    }
    {  // inputStat1
      auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder();
      builder->setStreamName("inputStat1");
      builder->setImgFormat(inputFmt);
      builder->setImgSize(l1Size);
      cfg.mInStreamMap[id].inputStat1 = builder->build();
    }
    {  // inputTStat1
      auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder();
      builder->setStreamName("inputTStat1");
      builder->setImgFormat(inputFmt);
      builder->setImgSize(l1Size);
      cfg.mInStreamMap[id].inputTStat1 = builder->build();
    }
    {  // outputMmap
      auto builder = NSCam::v3::Utils::makeImageStreamInfoBuilder();
      builder->setStreamName("outputMmap");
      builder->setImgFormat(outputFmt);
      builder->setImgSize(mmapSize);
      cfg.outputMmap = builder->build();
    }
  }
}

/*****************************************************************************
 * PRE_SAT_HWME
 * [Test Scope]
 * - Get Master sensor id
 * - Copy input buffer into output buffer
 * - Handle Size change when output buffer not master sensor input buffer
 *     mOSrcImageClip, mODstImageClip
 * - Use mODstZoomROI to scale the content
 * - Run HWME 2 round with dummy buffer
 *****************************************************************************/
class PRE_SAT_HWME : public PRE_TPI_UT_BASE {
 public:
  PRE_SAT_HWME() : PRE_TPI_UT_BASE("PRE_SAT_HWME") {
    mProp.mFeatures = MTK_FEATURE_UT_EXAMPLE;
    mProp.mIsAccessImg = MTRUE;
  }
  bool negotiate(Selection& sel) {
    if (sel.mSelStage == eSelStage_CFG) {
      sel.mCfgOrder = getPluginOrder();
      sel.mCfgJoinEntry = eJoinEntry_S_PRE_YUV;
      sel.mCfgRun = property().mInitRun;

      sel.mIBufferMain1.setRequired(MTRUE);
      sel.mIBufferMain2.setRequired(MTRUE);
      sel.mOBufferMain1.setRequired(MTRUE);

      mAllSensorIDs = sel.mAllSensorIDs;
    }
    return true;
  }
  void init() {
    PRE_TPI_UT_BASE::init();

    mpVrpCfg = std::make_shared<NSCam::Vrp::ConfigPureHwme>();
    mpVrpCfg->sensorIds.clear();
    mpVrpCfg->sensorIds.insert(mpVrpCfg->sensorIds.end(),
                               mAllSensorIDs.begin(),
                               mAllSensorIDs.end());
    mpVrpCfg->masterId = mAllSensorIDs.front();
    setupVrpPureHWMEConfig(*mpVrpCfg);
    mpVrp = NSCam::Vrp::VideoReprocPipe::create(mpVrpCfg->fid);
    mpVrp->config(mpVrpCfg);
    mpVrpCB = std::make_shared<VrpCallback>();
    mpVrp->registerResultCallback(mpVrpCB);
    mpVrp->init();
    mpVrp->start();
  }
  bool process(RequestPtr pRequest, RequestCallbackPtr) {
    bool ret = true;
    int master = pRequest->mMasterID;
    int stage = (pRequest->mRequestNo / 100) % 2;
    MSize masterSize, in1Size, in2Size;
    IImageBuffer *in, *in1, *in2;

    in = in1 = in2 = nullptr;
    if (pRequest->mIBufferMain1) {
      in1 = pRequest->mIBufferMain1->acquire();
      in1Size = in1->getImgSize();
      auto& roi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
      auto& roi2 = pRequest->mIBufferMain1_Info.mISrcZoomROI2;
      MY_LOGD("IN1 size (%d,%d) roi(%f,%f)@(%f,%f) roi2(%f,%f)@(%f,%f)",
              in1Size.w, in1Size.h, roi.s.w, roi.s.h, roi.p.x, roi.p.y,
              roi2.s.w, roi2.s.h, roi2.p.x, roi2.p.y);
    }
    if (pRequest->mIBufferMain2) {
      in2 = pRequest->mIBufferMain2->acquire();
      in2Size = in2->getImgSize();
      auto& roi = pRequest->mIBufferMain2_Info.mISrcZoomROI;
      auto& roi2 = pRequest->mIBufferMain2_Info.mISrcZoomROI2;
      MY_LOGD("IN2 size (%d,%d) roi(%f,%f)@(%f,%f) roi2(%f,%f)@(%f,%f)",
              in2Size.w, in2Size.h, roi.s.w, roi.s.h, roi.p.x, roi.p.y,
              roi2.s.w, roi2.s.h, roi2.p.x, roi2.p.y);
    }

    // find master sensor & master size
    JoinImageID srcImageID = eJoinImageID_DEFAULT;
    if (in1 && master == pRequest->mIBufferMain1_Info.mISensorID) {
      masterSize = in1->getImgSize();
      srcImageID = eJoinImageID_MAIN1;
      in = in1;
    }
    if (in2 && master == pRequest->mIBufferMain2_Info.mISensorID) {
      masterSize = in2->getImgSize();
      srcImageID = eJoinImageID_MAIN2;
      in = in2;
    }

    if (in && pRequest->mOBufferMain1) {
      MY_LOGD("[%s] No:%d", mProp.mName, pRequest->mRequestNo);
      auto* out = pRequest->mOBufferMain1->acquire();

      auto inSize = in->getImgSize();
      MY_LOGD("IN/OUT size (%d,%d)", inSize.w, inSize.h);
      MY_LOGD("Master size (%d,%d)", masterSize.w, masterSize.h);

      copyImg(in, out);
      drawString(100, 0, "T" + std::to_string(getTestCaseNum()), out);
      drawString(100, 100,
                 " No: " + std::to_string(pRequest->mRequestNo) +
                     ", Stage: " + std::to_string(stage) +
                     ", M: " + std::to_string(master) + ", src: " +
                     std::to_string(srcImageID == eJoinImageID_MAIN1 ? 0 : 1),
                 out);
      drawString(100, 200,
                 "IN1 (" + std::to_string(in1Size.w) + "," +
                     std::to_string(in1Size.h) + ")" + "IN2 (" +
                     std::to_string(in2Size.w) + "," +
                     std::to_string(in2Size.h) + ")",
                 out);

      pRequest->mOBufferMain1_Info.mOUseSrcImageBuffer = false;
      pRequest->mOBufferMain1_Info.mOSrcImageID = srcImageID;

      // When switch sensor, must specify SrcImgClip/DstImgClip
      // Source is master sensor buffer size
      // Dest must be selected sensor buffer size
      MRect crop;
      crop.s = masterSize;
      pRequest->mOBufferMain1_Info.mOSrcImageClip = crop;
      pRequest->mOBufferMain1_Info.mODstImageClip.s = inSize;

      // Demo to modify DstZoomROI
      int step = (pRequest->mRequestNo % 100);
      step = (stage == 0) ? step : 100 - step;

      float ratio = (step) / 100.0;

      const auto inRoi = pRequest->mIBufferMain1_Info.mISrcZoomROI;
      auto& roi = pRequest->mOBufferMain1_Info.mODstZoomROI;

      roi.p.x = inRoi.p.x + inRoi.s.w / 10.0 * ratio;
      roi.p.y = inRoi.p.y + inRoi.s.h / 10.0 * ratio;
      roi.s.w = inRoi.s.w - 2 * inRoi.s.w / 10.0 * ratio;
      roi.s.h = inRoi.s.h - 2 * inRoi.s.h / 10.0 * ratio;
      // pretpi no need syncCache(mcam::eCACHECTRL_INVALID)
      // p1 buffer is sw buffer
      // sw-->hw read need flush
      out->syncCache(mcam::eCACHECTRL_FLUSH);
    } else {
      MY_LOGD("bypass due to no output buffer");
      ret = false;
    }

    // prepare 1st run
    auto pReq = std::make_shared<NSCam::Vrp::Request>();
    auto pFrame = std::make_shared<NSCam::Vrp::PerframePureHwme>();
    const auto& cfg = *mpVrpCfg;

#define PREPARE_INPUT(name, size)                                       \
{                                                                       \
  const auto& info = cfg.mInStreamMap.at(cfg.masterId).name;            \
  const auto& fmt = info->getImgFormat();                               \
  mcam::IImageBufferAllocator::ImgParam param(fmt, size,                \
    mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_SW_MASK);  \
  param.strideAlignInByte = (size.w + 0xf) & ~0xf;                      \
  pFrame->name =                                                        \
    mcam::IImageBufferAllocator::alloc("PreTPIHWME", #name, param);     \
  pFrame->name->setExtParam(info->getImgSize());                        \
}

#define LOAD_INPUT(name, path)                                                 \
{                                                                              \
  static auto name = [&cfg]() {                                                \
    const auto& info = cfg.mInStreamMap.at(cfg.masterId).name;                 \
    const auto& size = info->getImgSize();                                     \
    const auto& fmt = info->getImgFormat();                                    \
    mcam::IImageBufferAllocator::ImgParam param(fmt, size,                     \
      mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_SW_MASK);       \
    param.strideAlignInByte = (size.w + 0xf) & ~0xf;                           \
    auto buf = mcam::IImageBufferAllocator::alloc("PreTPIHWME", #name, param); \
    /* Set img size if buf size not the same */                                \
    buf->setExtParam(info->getImgSize());                                      \
    buf->loadFromFile(path);                                                   \
    /* need sync cache after sw load data into buffer before running hw */     \
    buf->syncCache(mcam::eCACHECTRL_INVALID);                                  \
    return buf;                                                                \
  }();                                                                         \
  pFrame->name = name;                                                         \
}

#define PREPARE_OUTPUT()                                                   \
{  /* outputMmap */                                                        \
  const auto& info = cfg.outputMmap;                                       \
  const auto& size = info->getImgSize();                                   \
  const auto& fmt = info->getImgFormat();                                  \
  mcam::IImageBufferAllocator::ImgParam param(fmt, size,                   \
    mcam::eBUFFER_USAGE_HW_CAMERA_WRITE | mcam::eBUFFER_USAGE_SW_MASK);    \
  param.strideAlignInByte = (size.w * 4 + 0xf) & ~0xf;                     \
  pFrame->outputMmap =                                                     \
    mcam::IImageBufferAllocator::alloc("PreTPIHWME", "outputMmap", param); \
}

#define PREPARE_META(pFrameMeta, pMetaHandle)       \
if (pMetaHandle) {                                  \
  IMetadata* pMeta = pMetaHandle->acquire();        \
  pFrameMeta = std::make_shared<IMetadata>(*pMeta); \
  pMetaHandle->release();                           \
}

    const auto& l0Size =
      cfg.mInStreamMap.at(cfg.masterId).inputStat0->getImgSize();

    PREPARE_INPUT(inputStat0, l0Size);
    PREPARE_INPUT(inputTStat0, l0Size);
    PREPARE_INPUT(inputStat1, l0Size);
    PREPARE_INPUT(inputTStat1, l0Size);

    // LOAD_INPUT(inputStat0,  "/path/of/sensor1/mel0");
    // LOAD_INPUT(inputTStat0, "/path/of/sensor2/mel0");
    // LOAD_INPUT(inputStat1,  "/path/of/sensor1/mel1");
    // LOAD_INPUT(inputTStat1, "/path/of/sensor2/mel1");

    // prepare 1st mmap
    PREPARE_OUTPUT();

    // prepare 1st meta
    PREPARE_META(pFrame->inputAppMeta,  pRequest->mIMetadataApp);
    PREPARE_META(pFrame->inputHalMeta,  pRequest->mIMetadataHal1);
    PREPARE_META(pFrame->outputAppMeta, pRequest->mOMetadataApp);
    PREPARE_META(pFrame->outputHalMeta, pRequest->mOMetadataHal);

    pFrame->sensorId = pRequest->mMasterID;

    /**
     * If has customHint in config and per-frame don't bring customHint
     * (input app metadata MTK_POSTPROCDEV_VSE_CUSTOM_HINT_FOR_TUNING),
     * then per-frame customHint will be filled with config customHint.
     */

    // Use config customHint, further decision will be done in vrpP2ANode.
    pFrame->customHint = cfg.customHint;

    pReq->perframe = pFrame;
    pReq->requestId = pRequest->mRequestNo;

    /**
     * Since vrp will assign nullptr to pFrame members,
     * we should keep buffers/metas we needed and use them after CB
     * (a.k.a. mpVrpCB->mSemaphore.acquire())
     */

    // Keep 1st output
    auto mmap1 = pFrame->outputMmap;
    auto appMeta1 = pFrame->outputAppMeta;
    auto halMeta1 = pFrame->outputHalMeta;

    // 1st run
    mpVrp->enque(pReq);

    // prepare 2nd run
    pReq = std::make_shared<NSCam::Vrp::Request>(*pReq);
    pFrame = std::make_shared<NSCam::Vrp::PerframePureHwme>(*pFrame);
    // TODO(MTK): Replace mAllSensorIDs.back() with true sensor ID
    // pFrame->sensorId = mAllSensorIDs.back();

    // swap input
    std::swap(pFrame->inputStat0, pFrame->inputTStat0);
    std::swap(pFrame->inputStat1, pFrame->inputTStat1);

    // prepare 2nd mmap
    PREPARE_OUTPUT();

    // prepare 2nd meta
    PREPARE_META(pFrame->inputHalMeta,  pRequest->mIMetadataHal2);
    PREPARE_META(pFrame->outputAppMeta, pRequest->mOMetadataApp);
    PREPARE_META(pFrame->outputHalMeta, pRequest->mOMetadataHal);

#undef PREPARE_INPUT
#undef LOAD_INPUT
#undef PREPARE_OUTPUT
#undef PREPARE_META

    pReq->perframe = pFrame;
    pReq->requestId = pRequest->mRequestNo;

    // Keep 2nd output
    auto mmap2 = pFrame->outputMmap;
    auto appMeta2 = pFrame->outputAppMeta;
    auto halMeta2 = pFrame->outputHalMeta;

    // 2nd run
    mpVrp->enque(pReq);

    // Blocking until 2nd run done
    mpVrpCB->mSemaphore.acquire();

    {
      MY_LOGD("mmap1(%p)", mmap1.get());
      if (mmap1) {
        // sync cache before using output mmap
        mmap1->syncCache(mcam::eCACHECTRL_INVALID);
        mmap1->lockBuf("VRP", mcam::eBUFFER_USAGE_SW_MASK);
        // mmap1->saveToFile("/path/to/save/file");
        mmap1->unlockBuf("VRP");
      }
    }

    mpVrpCB->mSemaphore.acquire();

    {
      MY_LOGD("mmap2(%p)", mmap2.get());
      if (mmap2) {
        // sync cache before using output mmap
        mmap2->syncCache(mcam::eCACHECTRL_INVALID);
        mmap2->lockBuf("VRP", mcam::eBUFFER_USAGE_SW_MASK);
        // mmap2->saveToFile("/path/to/save/file");
        mmap2->unlockBuf("VRP");
      }
    }

    return ret;
  }
  void uninit() override {
    PRE_TPI_UT_BASE::uninit();

    mpVrp->flush();
    mpVrp->stop();
    mpVrp->uninit();
    mpVrp = nullptr;
    MY_LOGD("mpVrp uninit");
  }

 private:
  std::vector<MUINT32> mAllSensorIDs;
  std::shared_ptr<NSCam::Vrp::ConfigYuvMcnr> mpVrpCfg;
  std::shared_ptr<NSCam::Vrp::VideoReprocPipe> mpVrp;

  class VrpCallback : public NSCam::Vrp::VideoReprocPipe::ResultCallback {
   public:
    void onProcessed(std::shared_ptr<NSCam::Vrp::Response>&& resp) override {
      MY_LOGD("resp->status=%d", resp->status);
      MY_LOGD("resp->pMetaRet=%p", resp->pMetaRet.get());
      MY_LOGD("resp->pMetaHal=%p", resp->pMetaHal.get());
      MY_LOGD("resp->bCompleted=%d", resp->bCompleted);
      MY_LOGD("resp->bLastMeta=%d", resp->bLastMeta);
      MY_LOGD("resp->completedBufs.size=%lu", resp->completedBufs.size());
      mSemaphore.release();
    }

    class Semaphore {
     public:
      void acquire() {
        std::unique_lock lock(mMutex);
        while (!mCount) mCondition.wait(lock);
        --mCount;
      }

      void release() {
        std::lock_guard lock(mMutex);
        ++mCount;
        mCondition.notify_one();
      }

     private:
      std::mutex mMutex;
      std::condition_variable mCondition;
      uint64_t mCount = 0;
    };

    Semaphore mSemaphore;
  };

  std::shared_ptr<VrpCallback> mpVrpCB;
};
REGISTER_PLUGIN_PROVIDER_DYNAMIC(Join, PRE_SAT_HWME, MTK_FEATURE_UT_EXAMPLE);
