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

#ifndef INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IIMGSTREAMDEF_H_
#define INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IIMGSTREAMDEF_H_

#include <cstdint>
#include <list>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-core/hw/imgstream/cdefs/imgsys_control_meta.h"
#include "mtkcam-core/hw/imgstream/eightcc.h"
#include "mtkcam-core/hw/imgstream/ImgMeDef.h"
#include "mtkcam-core/hw/imgstream/ImgWpeDef.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/hw/imgsys/IImgStream_Interface.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileReadRule.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 * @struct IMG_PRIORITY
 * @brief package usage enum for Img
 * @details
 *
 ******************************************************************************/
enum IMG_PRIORITY {
  IMG_PRIORITY_PREVIEW = -19,  // High Prioirty
  IMG_PRIORITY_RECORD = -18,   // Medium Prioirty
  IMG_PRIORITY_AUX_1 = -17,    // Medium Prioirty
  IMG_PRIORITY_AUX_2 = -16,    // Low Prioirty
  IMG_PRIORITY_DEFAULT = 0,
};

/*******************************************************************************
 * @struct ImgInitParam
 ********************************************************************************/
struct ImgInitParam {
  /***
   * @var The max. number of in-flight requests per-IImgStream instance.
   *
   * This field indicates the maximum number of requests enqued to the same
   * IImgStream instance and being processed. For example, 1 means there's
   * no more enque() allowed between enque() and callback, and users must behave
   * as below.
   *    enque N-th request -> N-th request done (and fire a callback to user) ->
   *    enque N+1 request -> N+1 request done (and fire a callback to user) ->
   *    ...
   *
   * Notes:
   * (1) This field is a hint for imgstream to allocate internal resources.
   * (2) If there's no resource available for some IImgStream instance when
   *     a user calls enque() to it, that enque() call will block until
   *     resources become available. This behavior is the same as before.
   * (3) If a user doesn't specify this field and just leaves 0 behind,
   *     by default ImgStream will take 0 as 1 (that is, the max. number of
   *     in-flight requests is 1).
   */
  MUINT32 mMaxNumOfInflightRequests = 0;
  // Security Feature: Inform driver to allocate security working buffer
  MUINT32 mSecTag = 0;
  // SMVR Feature: Inform driver the frame number intervals
  MUINT32 mBatchNum = 0;
  // Streaming Feature: support frame rate
  MUINT32 mMaxFps = 0;
  // Streaming Feature: this user will use maximum frame width by this instance
  MUINT32 mMaxInOutWidth = 0;
  // Streaming Feature: this user will use maximum frame height by this instance
  MUINT32 mMaxInOutHeight = 0;
  IMG_PRIORITY mPriority = IMG_PRIORITY_DEFAULT;
  MBOOL mLowLatency = MFALSE;
  // Inform driver whether use direct link working buffer.
  MBOOL mInitDLWKBuf = MFALSE;
  // Inform driver whether use streaming or capture memory.
  MBOOL mIsCapture = MFALSE;
};

static inline std::string toString(const ImgInitParam& o) {
  std::ostringstream oss;
  oss << "{"
      << " .mMaxNumOfInflightRequests=" << o.mMaxNumOfInflightRequests
      << " .mSecTag=" << o.mSecTag
      << " .mBatchNum=" << o.mBatchNum
      << " .mMaxFps=" << o.mMaxFps
      << " .mMaxInOutWidth=" << o.mMaxInOutWidth
      << " .mMaxInOutHeight=" << o.mMaxInOutHeight
      << " .mPriority=" << o.mPriority
      << " .mLowLatency=" << o.mLowLatency
      << " .mInitDLWKBuf=" << o.mInitDLWKBuf
      << " .mIsCapture=" << o.mIsCapture
      << " }";
  return oss.str();
}

/*******************************************************************************
 * @struct ImgHWRegParam
 ********************************************************************************/
struct ImgHWRegInfo {
  MUINT32 mWPEBW;     // WPE Bandwidth
  MUINT32 mWPECount;  // WPE Count
  ImgHWRegInfo() : mWPEBW(0), mWPECount(0) {}
};

/******************************************************************************
 * @enum IMG_DIP_HW_VERSION_ENUM
 *
 * @brief IMG_DIP_HW_VERSION_ENUM.
 ******************************************************************************/
enum IMG_DIP_HW_VERSION_ENUM {
  IMG_DIP_HW_VERSION_6S = 0x65,
  IMG_DIP_HW_VERSION_70 = 0x70,
  IMG_DIP_HW_VERSION_71 = 0x71,
  IMG_DIP_HW_VERSION_7S = 0x72,
  IMG_DIP_HW_VERSION_7SP = 0x73,
};

/******************************************************************************
 * @enum IMG_TRAW_HW_SUPPORT_ENUM
 *
 * @brief IMG_TRAW_HW_SUPPORT_ENUM.
 ******************************************************************************/
enum IMG_TRAW_HW_SUPPORT_ENUM {
  IMG_TRAW_HW_XTRAW = 0x1,
  IMG_TRAW_HW_DSMAP = 0x2,
  IMG_TRAW_HW_LTRAW_APUDC = 0x4
};

/******************************************************************************
 * @enum IMG_ME_HW_SUPPORT_ENUM
 *
 * @brief IMG_ME_HW_SUPPORT_ENUM.
 ******************************************************************************/
enum IMG_ME_HW_SUPPORT_ENUM {
  IMG_ME_HW_LOW_QUALITY_MMG = 0x1,
  IMG_ME_HW_HIGH_QUALITY_MMG = 0x2,
  IMG_ME_HW_NO_L1_BUFFER = 0x4
};


/******************************************************************************
 * @enum IMG_FUNCTION_SUPPORT_ENUM
 *
 * @brief IMG_FUNCTION_SUPPORT_ENUM.
 ******************************************************************************/
enum IMG_FUNCTION_SUPPORT_ENUM { IMG_FUNCTION_SECURITY = 0x1 };

/******************************************************************************
 * @enum IMG_KERNEL_FENCE_SUPPORT_ENUM
 *
 * @brief IMG_KERNEL_FENCE_SUPPORT_ENUM.
 ******************************************************************************/
enum IMG_KERNEL_FENCE_SUPPORT_ENUM { IMG_FUNCTION_KERNELFENCE = 0x1 };

/******************************************************************************
 * @enum IMG_SEC_DMA_TYPE
 *
 * @brief IMG_SEC_DMA_TYPE.
 ******************************************************************************/
enum IMG_SEC_DMA_TYPE {
  IMG_SEC_DMA_TYPE_TUNE = 0,     // no, mSecureTag = 0
  IMG_SEC_DMA_TYPE_IMAGE,        // no, keep original mSecureTag
  IMG_SEC_DMA_TYPE_TUNE_SHARED,  // yes, mSecureTag = 1 or 2
  IMG_SEC_DMA_TYPE_MAX
};

/******************************************************************************
 * @enum IMG_SECURE_ENUM
 *
 * @brief IMG_SECURE_ENUM.
 ******************************************************************************/
enum IMG_SECURE_ENUM {
  IMG_SECURE_NONE = 0,  // normal memory
  IMG_SECURE_SECURE,    // secure memory
  IMG_SECURE_PROTECT,   // protect memory
  IMG_SECURE_MAX
};

/******************************************************************************
 * @enum ImgScenarioPath
 *
 * @brief IMGSYS hw have different hw path, you must choose proper scenario
 *dependent your feature flow.
 ******************************************************************************/
enum IMG_SCENARIO_PATH {
  IMG_SCENARIO_NORMAL = 0,
  IMG_SCENARIO_BOKEH,
  IMG_SCENARIO_FE,
  IMG_SCENARIO_FM,
  IMG_SCENARIO_WUV,
  IMG_SCENARIO_VSDOF_FE,
  IMG_SCENARIO_TOTAL
};

/******************************************************************************
 *
 * @struct PortCaps
 *
 * @brief Queuing many frame parameters for ImgStream
 *
 * @param mDipSecDmaType: this dma buffer secure type
 *
 * @param mbSrcCrop: this dma buffer secure type
 *
 ******************************************************************************/
struct PortCaps {
  IMG_SEC_DMA_TYPE
  mSecDmaType;      // MTRUE:  this DMA Port support Source crop MFALSE: this
                    // DMA Port don't support Source crop
  MBOOL mbSrcCrop;  // MTRUE:  this DMA Port support Float Source crop MFALSE:
                    // this DMA Port don't support Float Source crop
  MBOOL mbSrcCropFloat;  // MTRUE:  this DMA Port support Source crop MFALSE:
                         // this DMA Port don't support Source crop
  MBOOL mbTransform;  // MTRUE:  this DMA Port support Rotation and Flip MFALSE:
                      // this DMA Port don't support Rotation and Flip
  MBOOL mbResizable;  // MTRUE:  this DMA Port support Resizer MFALSE: this DMA
                      // Port don't support Resizer
  MUINT32 mMinWidth;  // This DMA Port support Minimux Width Size (unit: Pixel)
  MUINT32 mMaxWidth;  // This DMA Port support Maximum Width Size (unit: Pixel)
  MUINT32 mMinHeight;  // This DMA Port support Minimux Height Size (unit:
                       // Pixel)
  MUINT32 mMaxHeight;  // This DMA Port support Maximum Height Size (unit:
                       // Pixel)
  PortCaps(IMG_SEC_DMA_TYPE SecDmaType,
           MBOOL bSrcCrop,
           MBOOL bSrcCropFloat,
           MBOOL bTransform,
           MBOOL bResizable,
           MUINT32 MinWidth,
           MUINT32 MaxWidth,
           MUINT32 MinHeight,
           MUINT32 MaxHeight)
      : mSecDmaType(SecDmaType),
        mbSrcCrop(bSrcCrop),
        mbSrcCropFloat(bSrcCropFloat),
        mbTransform(bTransform),
        mbResizable(bResizable),
        mMinWidth(MinWidth),
        mMaxWidth(MaxWidth),
        mMinHeight(MinHeight),
        mMaxHeight(MaxHeight) {}

  PortCaps()
      : mSecDmaType(IMG_SEC_DMA_TYPE_TUNE),
        mbSrcCrop(MFALSE),
        mbSrcCropFloat(MFALSE),
        mbTransform(MFALSE),
        mbResizable(MFALSE),
        mMinWidth(0),
        mMaxWidth(0),
        mMinHeight(0),
        mMaxHeight(0) {}
};
/******************************************************************************
 *
 * @struct PortAlignment
 *
 * @brief Queuing Port Alignment Information by port index and format
 *
 * @param mWPixAlign: output width pixel alignment value(unit: pixel)
 *
 * @param mStrideByteAlign: output stride byte alignment value (unit: byte)
 *
 * @param mWPixSize: output align width size (unit: pixel)
 *
 * @param mStrideByteSize: output align Stride byte size (unit: byte)
 *
 ******************************************************************************/
#define PLANE_CNT 8

struct PortAlignment {
  MUINT32 mPlaneCnt;   // Format Plane Count
  MUINT32 mWPixAlign;  // This DMA Port Width(x axis) Pixel Alignment
  MUINT32 mHPixAlign;  // This DMA Port Height(y axis) Pixel Alignment
  MUINT32 mStrideByteAlign[PLANE_CNT];  // This DMA Port Stride Byte Alignment
  MUINT32 mWPixSize;  // This DMA Port Width(x axis) Pixel Size Alignment
  MUINT32 mHPixSize;  // This DMA Port Height(y axis) Pixel Size Alignment
  MUINT32
  mStrideByteSize[PLANE_CNT];  // This DMA Port Stride Byte Size Alignment
  PortAlignment(MUINT32 PlaneCnt,
                MUINT32 WPixAlign,
                MUINT32 HPixAlign,
                MUINT32 StrideByteAlign[PLANE_CNT],
                MUINT32 WPixSize,
                MUINT32 HPixSize,
                MUINT32 StrideByteSize[PLANE_CNT])
      : mPlaneCnt(PlaneCnt),
        mWPixAlign(WPixAlign),
        mHPixAlign(HPixAlign),
        mWPixSize(WPixSize),
        mHPixSize(HPixSize) {
    for (int i = 0; i < PLANE_CNT; i++) {
      mStrideByteAlign[i] = StrideByteAlign[i];
      mStrideByteSize[i] = StrideByteSize[i];
    }
  }

  PortAlignment()
      : mPlaneCnt(0), mWPixAlign(1), mHPixAlign(1), mWPixSize(0), mHPixSize(0) {
    for (int i = 0; i < PLANE_CNT; i++) {
      mStrideByteAlign[i] = 1;
      mStrideByteSize[i] = 0;
    }
  }
};

/******************************************************************************
 * @enum ImgResizeRatio
 *
 * @brief IMGSYS hw have many resizers. IMG_RESIZE_ANYRATIO also supports DOWN2
 * , DOWN4 and DOWN42. In practical, the resize vertical and horiziontal step
 *are not the same when you choose rather IMG_RESIZE_ANYRATIO to do DOWN2 than
 *IMG_RESIZE_DOWN2
 ******************************************************************************/
enum IMG_RESIZE_RATIO {
  IMG_RESIZE_ANYRATIO,
  IMG_RESIZE_DOWN4,
  IMG_RESIZE_DOWN2,
  IMG_RESIZE_DOWN42,
  IMG_RESIZE_DOWN8,
  IMG_RESIZE_DOWN16,
  IMG_RESIZE_MAX
};

/******************************************************************************
 * @struct ResizeInfo
 *
 * @brief Resizer Information
 *
 * @param[in] mResizeRatio:
 *
 * @param[in] mEnableAPL: enable average pixel level functionality
 *
 * @param[in] mF0FRMW:
*
* @param[in] mF0FRMH:
*
* @param[in] mMEL0FRMW:
*
* @param[in] mMEL0FRMH:
*
* @param[in] mFScaleIdx:

******************************************************************************/
struct ResizeInfo {
  IMG_RESIZE_RATIO mResizeRatio;
  ResizeInfo() : mResizeRatio(IMG_RESIZE_ANYRATIO) {}
};

/******************************************************************************
 * @struct CropInfo
 *
 * @brief Cropped Rectangle.
 *
 * @param[in] CropX: X integer start position for cropping
 *
 * @param[in] CropY: Y integer start position for crpping
 *
 * @param[in] CropW: width integer of cropped image
 *
 * @param[in] CropH: height integer of cropped image
 *
 * @param[in] CropFloatX: X float start position for cropping
 *
 * @param[in] CropFloatY: Y float start position for cropping
 *
 * @param[in] CropFloatW: width float of cropped image
 *
 * @param[in] CropFloatH: height float of cropped image
 *
 ******************************************************************************/
struct CropInfo {
  int CropX;       //! X integer start position for cropping
  int CropY;       //! Y integer start position for crpping
  int CropW;       //! width integer of cropped image
  int CropH;       //! height integer of cropped image
  int CropFloatX;  //! X float start position for cropping
  int CropFloatY;  //! Y float start position for cropping
  int CropFloatW;  //! width float of cropped image
  int CropFloatH;  //! height float of cropped image
  CropInfo()
      : CropX(0),
        CropY(0),
        CropW(0),
        CropH(0),
        CropFloatX(0),
        CropFloatY(0),
        CropFloatW(0),
        CropFloatH(0) {}
};

/******************************************************************************
 * @struct PortInfo
 *
 * @brief ImgStream Port parameters.
 *
 * @param[in] mPortIdx: The input port ID of the ImgStream
 *
 * @param[in] mPortUsage: we will choose different BT profile (FULL_BT601 or
 *BT601) according the Buffer Usage
 *
 * @param[in] mBuffer: A pointer to an image buffer.
 *            Callee must lock, unlock, and signal release-fence.
 *
 * @param[in] mSecureTag: represent this dma port is security buffer or not
 *
 * @param[in] mTransform: ROTATION CLOCKWISE is applied AFTER FLIP_{H|V}.
 *
 * @param[in] mSrcCrop: Source Crop applied BEFORE transforming and resizing.
 *
 ******************************************************************************/
struct PortInfo {
  MUINT32 mPortIdx = 0;  // IMG_PORT_IDX
  std::shared_ptr<mcam::IImageBuffer> mBuffer = nullptr;
  IMG_SECURE_ENUM mSecureTag = IMG_SECURE_NONE;
  MINT32 mTransform = 0;
  CropInfo mSrcCrop;
  ResizeInfo mResizeInfo;
};

static inline std::string toString(const PortInfo& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .mPortIdx=" << o.mPortIdx;
  oss << " .mTransform=" << o.mTransform;
  oss << " }";
  return oss.str();
}

/******************************************************************************
 * @struct IMG_OUTPUT_SEL_ENUM
 *
 * @brief IMG_OUTPUT_SEL_ENUM.
 ******************************************************************************/
enum IMG_OUTPUT_SEL_ENUM {
  IMG_OUTPUT_SEL_NONE,
  IMG_OUTPUT_SEL_TIMGO_AFTER_DGN,
  IMG_OUTPUT_SEL_TIMGO_AFTER_LSC,
  IMG_OUTPUT_SEL_TIMGO_AFTER_HLR,
  IMG_OUTPUT_SEL_TIMGO_AFTER_LTM,
  IMG_OUTPUT_SEL_TIMGO_AFTER_CRNR,
  IMG_OUTPUT_SEL_TIMGO_AFTER_CCM,
  IMG_OUTPUT_SEL_TIMGO_AFTER_GGM,
  // 7S
  IMG_OUTPUT_SEL_TIMGO_AFTER_OBC,
  IMG_OUTPUT_SEL_TIMGO_AFTER_FG,
  IMG_OUTPUT_SEL_TIMGO_AFTER_DM,
  // 7SP
  IMG_OUTPUT_SEL_TIMGO_AFTER_PLNWFG,
  IMG_OUTPUT_SEL_MAX,
};

/******************************************************************************
 * @struct IMG_INPUT_SEL_ENUM
 *
 * @brief IMG_INPUT_SEL_ENUM.
 ******************************************************************************/
enum IMG_INPUT_SEL_ENUM {
  IMG_INPUT_SEL_NONE,
  IMG_INPUT_SEL_PRC_RAW_I_1,
  IMG_INPUT_SEL_PRC_RAW_I_2,
  IMG_INPUT_SEL_MAX,
};

/******************************************************************************
 *
 * @struct IMG_SRZ_ID
 * @brief srz enum for Img
 * @details
 *
 ******************************************************************************/
enum IMG_SRZ_ID { IMG_SRZ_ID_NONE, IMG_SRZ_ID_FESRZ, IMG_SRZ_ID_CNRSRZ };

/******************************************************************************
 * @struct ImgExtraParam
 *
 * @brief ImgExtraParam.
 *
 * @param[in] mID: specific command index to correspond mData
 *
 * @param[in] mData: specific structure according to command index
 *
 ******************************************************************************/
enum IMG_EXTRA_PARAM_ID {
  IMG_EXTRA_PARAM_ID_DIP_MULTISCALE_INFO,  // type: structure => MultiScaleInfo
  IMG_EXTRA_PARAM_ID_DIP_MUTLIFRAME_INFO,  // type: structure => MultiFrameInfo
  IMG_EXTRA_PARAM_ID_P_IMG4O_CROP_INFO,    // type: structure => PImg4oCropInfo
  IMG_EXTRA_PARAM_ID_MVFRAME_INFO,         // type: structure => MVFrameInfo
  IMG_EXTRA_PARAM_ID_FE_INFO,              // type: structure => FEInfo
  IMG_EXTRA_PARAM_ID_FM_INFO,              // type: structure => FMInfo
  IMG_EXTRA_PARAM_ID_SRZ_INFO,             // type: structure => SRZInfo
  IMG_EXTRA_PARAM_ID_WPE_INFO,             // type: structure => EIS WPE Info
  IMG_EXTRA_PARAM_ID_WPE_TNR_INFO,         // type: structure => TNR WPE Info
  IMG_EXTRA_PARAM_ID_ME_INFO,              // type: structure => ME Info
  IMG_EXTRA_PARAM_ID_PQ_PORT_INFO,         // type: structure => PQPortInfo
  IMG_EXTRA_PARAM_ID_APL_INFO,             // type: structure => APLInfo
  IMG_EXTRA_PARAM_ID_COST_LEVEL_INFO,      // type: structure => WPECostLevel
  IMG_EXTRA_PARAM_ID_LTM_INFO,             // type: structure => LTMInfo
  IMG_EXTRA_PARAM_ID_ADL_DBG_INFO,         // type: structure => ADLInfo
  IMG_EXTRA_PARAM_ID_DIP_IMG2O_BUF_TYPE,   // type: structure => PImg2oBufType
  IMG_EXTRA_PARAM_ID_TOTAL,
};

struct ADLInfo {
  MUINT32 mAdldbgEnable;
};

struct LTMInfo {
  MUINT32 mLtmRoiEnable;
  MUINT32 noncrop_w;
  MUINT32 noncrop_h;
  MUINT32 offset_x;
  MUINT32 offset_y;
  MUINT32 crop_w;
  MUINT32 crop_h;
};

struct APLInfo {
  MUINT32 mAplEnable;
};

struct FEInfo {
  MUINT32 mFEDSCR_SBIT;
  MUINT32 mFETH_C;
  MUINT32 mFETH_G;
  MUINT32 mFEFLT_EN;
  MUINT32 mFEPARAM;
  MUINT32 mFEMODE;
  MUINT32 mFEYIDX;
  MUINT32 mFEXIDX;
  MUINT32 mFESTART_X;
  MUINT32 mFESTART_Y;
  MUINT32 mFEIN_HT;
  MUINT32 mFEIN_WD;
};

struct FMInfo {
  MUINT32 mFMHEIGHT;
  MUINT32 mFMWIDTH;
  MUINT32 mFMSR_TYPE;
  MUINT32 mFMOFFSET_X;
  MUINT32 mFMOFFSET_Y;
  MUINT32 mFMRES_TH;
  MUINT32 mFMSAD_TH;
  MUINT32 mFMMIN_RATIO;
};

struct SRZInfo {
  MUINT32 srzId;  // please fill the enum ImgSRZId
  IMG_RESIZE_RATIO srzratio;
  MUINT32 in_w;
  MUINT32 in_h;
  MUINT32 out_w;
  MUINT32 out_h;
  MUINT32 crop_x;
  MUINT32 crop_y;
  MUINT32 crop_floatX;
  MUINT32 crop_floatY;
  MUINT32 crop_w;
  MUINT32 crop_h;
};

struct WPEInfo {
  WPE_MODE wpe_mode;
  WPE_CrpInfo vgen_out;  // Vgen out start and end point

  /* PSP, ISP7.0 only */
  PSP_TABLE_SEL tbl_sel_v;  // PSP table
  PSP_TABLE_SEL tbl_sel_h;  // PSP table

  /* Extra feature */
  unsigned int extra_feature_index;  // enum EXTRA_FEATURE_INDEX,default 0: off
  RGB_MODE rgb_mode;                 // 0: odd line fro RG; 1:even line for GB
  WPE_CrpOfstInfo vgen_in;           // EW_VGENIN_OFST

  unsigned int psp_border_color_y;   // border color y
  unsigned int psp_border_color_u;   // border color u
  unsigned int psp_border_color_v;   // border color v
};

enum COST_LEVEL {
    COST_LEVEL_ORI = 0,
    COST_LEVEL_MIN,
    COST_LEVEL_MED,
    COST_LEVEL_MAX
};

struct WPECostLevel {
  COST_LEVEL costlevel;
};

struct MEInfo {
  ME_MODE me_mode;
  bool is_me_extra_wdma_buf_en;
  bool is_me_batch_mode_en;
  int YUVO_WD;
  int YUVO_HT;
  bool mForceDisableAPL;
  bool mRunOpenME;
};

struct PQPortInfo {
  MUINT32 mWdmaoPQIdx;
  MUINT64 mWdmaoUserString;
  MUINT32 mWdmaoBypassCrop;  // 0: refine crop, 1: bypass crop
  MUINT32 mWrotoPQIdx;
  MUINT64 mWrotoUserString;
  MUINT32 mWrotoBypassCrop;  // 0: refine crop, 1: bypass crop
};

/******************************************************************************
 * @enum IMG_FRAME_SCALE_RATIO
 *
 * @brief
 ******************************************************************************/
enum IMG_MULTI_SCALE_RATIO {
  IMG_MULTI_SCALE_DOWN4,
  IMG_MULTI_SCALE_DOWN2,
  IMG_MULTI_SCALE_MAX
};

struct MultiScaleInfo {
  IMG_MULTI_SCALE_RATIO mScaleRatio;
  MUINT32 mScaleIdx;
  MUINT32 mScaleTotal;
};
struct MultiFrameInfo {
  MUINT32 mFrameIdx;
  MUINT32 mFrameTotal;
};

/******************************************************************************
 *
 * @param[in] mConfScaleRatio: Ratio between MEL0_W & Conf_W
 * E,g, MEL0_W =576, Conf_W = 144 => mConfScaleRatio = 4
 ******************************************************************************/
struct MVFrameInfo {
  MUINT32 mF0Width;
  MUINT32 mF0Height;
  MUINT32 mME0Width;
  MUINT32 mME0Height;
  MUINT32 mConfScaleRatio;
};
/******************************************************************************
 *
 * @param[in] tnrwo_scale_ratio: Ratio between IMGI & TNRWO size
 * E,g, IMGI =1920x1080, Ratio = 8,?TNRWO = 1920/8 x 1080/8
 ******************************************************************************/
struct PImg4oCropInfo {
  MUINT32 p_img4o_crop_x;
  MUINT32 p_img4o_crop_y;
  MUINT32 p_img4o_crop_w;
  MUINT32 p_img4o_crop_h;
  MUINT32 tnrwo_scale_ratio;
  MUINT32 dip_f0_src_w;
  MUINT32 dip_f0_src_h;
};
/******************************************************************************
 *
 * @param[in] img2o buf type
 * E,g, IMG2O_BUF_IMG ->default flow, IMG2O_BUF_ME: me flow
 ******************************************************************************/
enum IMG2O_BUF_TYPE {
    IMG2O_BUF_IMG,
    IMG2O_BUF_ME
};

struct PImg2oBufType {
    IMG2O_BUF_TYPE mBufType;
};

union ExtraParamStruct {
  FEInfo mFEInfo;
  FMInfo mFMInfo;
  SRZInfo mSRZInfo;
  WPEInfo mWPEInfo;
  MEInfo mMEInfo;
  MultiScaleInfo mMutiScaleInfo;
  MultiFrameInfo mMultiFrameInfo;
  MVFrameInfo mMVFrameInfo;
  PImg4oCropInfo mPImg4oCropInfo;  // MCNR Zoom flow
  APLInfo mAPLInfo;
  PQPortInfo mPQPortInfo;
  WPECostLevel mCostLevel;
  LTMInfo mLTMInfo;
  ADLInfo mADLInfo;
  PImg2oBufType mImg2oBufType;
};

struct ImgExtraParam {
  IMG_EXTRA_PARAM_ID mID;  // Please IMG_EXTRA_PARAM_ID
  ExtraParamStruct mData;
  ImgExtraParam() : mID(IMG_EXTRA_PARAM_ID_TOTAL), mData() {}
};

struct DirectCoupleInfo {
  int64_t mtoken;
  DirectCoupleInfo() : mtoken(-1) {}
};
/******************************************************************************
 *
 * @struct FrameParams
 *
 * @brief Queuing parameters for the pipe.
 *      input cropping -> resizing ->
 *      output flip_{H|V} -> output rotation
 *
 * @param[in] mNeedDump: User decide this frame whether to save ISP bit true
 *files.
 *
 * @param[in] mDumpHint: isp bit true file save information
 *
 * @param[in] mSecureFra: to decide this frame is secrrity or not
 *
 * @param[in] mScenPath: to decide which hw scenario will be used
 *
 * @param[in] mpreemptable: This frame can be preemptable or not, MFALSE: this
 *frame can't be preemptable, MTRUE:this frame will share the HW when the HW is
 *avaiable
 *
 * @param mCtrlMeta: The control meta buffer, in form of IImageBuffer.
 * Users could cast it to struct imgsys_control_meta* like below:
 * struct imgsys_control_meta* ctrlmeta =
 *    reinterpret_cast<struct imgsys_control_meta*>(mCtrlMeta->getBufVA(0));
 *
 * @param[in] mvIn: a vector of input parameters.
 *
 * @param[in] mvOut: a vector of output parameters.
 *
 * @param[in] mvExtraParam: extra ImgExtraParam information in this frame
 *request.
 *
 * @param[in] mSyncTokenNotifyList: use this token list to inform the waiting
 *frame
 *
 * @param[in] mSyncTokenWaitList: this frame will be notified by this token
 *list.
 *
 * @param[in] mpCookie: frame callback cookie; it shouldn't be modified by the
 *pipe.
 *
 * @param[in] mpfnCallback: optional, when the user fill the parameter, we will
 *call the callback function when the frame is finished.
 *
 ******************************************************************************/
struct FrameParams {
  TuningUtils::NddData mNddData;     // ISP Bit True Request for ISP7.0
  TuningUtils::eCategory mCategory;  // ISP Bit True Request for ISP7.0
  MUINT32 mTimestamp = 0;
  MBOOL mSecureFra = 0;  // to decide this frame is secrrity or not
  MINT32 mScenPath = -1;  // IMG_SCENARIO_PATH
  std::shared_ptr<mcam::IImageBuffer> mCtrlMeta;
  std::vector<PortInfo> mvIn;
  std::vector<PortInfo> mvOut;
  std::vector<ImgExtraParam> mvExtraParam;
  std::list<MUINT32> mSyncTokenNotifyList;
  std::list<MUINT32> mSyncTokenWaitList;
  MVOID* mpCookie = nullptr;
  int mStage = 0;
  DirectCoupleInfo mDCinfo;  // Direct couple APU Infomation
  EIGHTCC mFrameOwner;       // to find this frame is from which owner. MW have
                        // different source enque to the same ImgStream Instance
  std::unordered_map<uint32_t, uint32_t> mPortSel;
  typedef void (*PFN_FRAMECB_T)(void* cookie);  // per frame callback
  PFN_FRAMECB_T mpfnCallback = nullptr;  // deque call back
};

static inline std::string toString(const FrameParams& o) {
  std::ostringstream oss;
  oss << "{";

  if (o.mScenPath) {
    oss << " .mScenPath=" << o.mScenPath;
  }

  if (o.mpfnCallback) {
    oss << " .frameCB=Y";
  }

  if (!o.mCtrlMeta) {
    oss << " No CtrlMeta";
  }
  oss << " .mvIn[" << o.mvIn.size() << "]";
  oss << " .mvOut[" << o.mvOut.size() << "]";

  if (!o.mSyncTokenNotifyList.empty()) {
    oss << " .mSyncTokenNotifyList={";
    for (auto const& x : o.mSyncTokenNotifyList) {
      oss << ' ' << x;
    }
    oss << " }";
  }

  if (!o.mSyncTokenWaitList.empty()) {
    oss << " .mSyncTokenWaitList={";
    for (auto const& x : o.mSyncTokenWaitList) {
      oss << ' ' << x;
    }
    oss << " }";
  }

  if (!o.mPortSel.empty()) {
    oss << " .mPortSel={";
    oss << std::hex;
    for (auto const& x : o.mPortSel) {
      oss << ' ' << x.first << '-' << x.second;
    }
    oss << " }";
  }

  if (o.mFrameOwner) {
    oss << ' ' << o.mFrameOwner.c_str();
  }

  oss << " }";
  return oss.str();
}

/******************************************************************************
 *
 * @struct IMGParams
 *
 * @brief Queuing many frame parameters for ImgStream
 *
 * @param[in] mHWSharing:
 *  MFALSE: this Package can't be preemptable;
 *  MTRUE:this Package will share the HW when the HW is avaiable.
 *
 * @param[in] mFps: This package exptected frame rate.
 *
 * @param[in] mvFrameParams: a vector of frame parameters.
 *
 * @param[in] mpCookie: Package callback cookie; it shouldn't be modified by the
 *pipe.
 *
 * @param[in] mpfnCallback: it can't be NULL. We will call the callback function
 *when the package is finished.
 *
 ******************************************************************************/
struct ImgParams {
  std::vector<FrameParams> mvFrameParams;
  bool          mHWSharing = false;
  uint32_t      mFps = 30;
  int32_t       mSyncID = -1;
  int           mRequestNo = 0;
  int           mFrameNo = 0;
  uint32_t      mNumBatchRun = 0;
  void*         mpCookie = nullptr;
  typedef void (*PFN_IMG_CBF_T)(const std::shared_ptr<const ImgParams>);
  PFN_IMG_CBF_T mpfnCB = nullptr;
  static inline void staticOnImgStreamCB(std::shared_ptr<const ImgParams>);
  PFN_IMG_CBF_T _pfnCB = staticOnImgStreamCB;  // Users needn't set this field.
};

void ImgParams::staticOnImgStreamCB(std::shared_ptr<const ImgParams> p) {
  auto pfnCB = p->mpfnCB;
  pfnCB(std::move(p));
}

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace NSImgStream
};      // namespace NSCam


static inline std::string toString(const NSCam::NSImgStream::ImgParams& o) {
  std::ostringstream oss;
  oss << "{"
      << " .mRequestNo=" << o.mRequestNo
      << " .mFrameNo=" << o.mFrameNo;

  if (o.mHWSharing) {
    oss << " .mHWSharing=" << o.mHWSharing;
  }
  if (o.mFps != 30) {
    oss << " .mFps=" << o.mFps;
  }
  if (o.mSyncID != -1) {
    oss << " .mSyncID=" << o.mSyncID;
  }
  if (o.mNumBatchRun > 1) {
    oss << " .mNumBatchRun=" << o.mNumBatchRun;
  }

  oss << " .mvFrameParams[" << o.mvFrameParams.size() << "]={";
  for (auto const& x : o.mvFrameParams) {
    oss << ' ' << NSCam::NSImgStream::toString(x);
  }
  oss << " }";

  oss << " }";
  return oss.str();
}


#endif  // INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IIMGSTREAMDEF_H_
