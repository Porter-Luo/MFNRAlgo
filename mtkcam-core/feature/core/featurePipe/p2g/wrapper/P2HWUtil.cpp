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

#include <mcnr_cost.h>
#include <mtkcam-core/feature/utils/p2/P2Trace.h>
#include <mtkcam-interfaces/feature/mcnr/MCNRPlatform.h>
#include <mtkcam-core/isphal/FW_ME_FST_struct.h>
#include <p2g/wrapper/Wrapper.h>
#include <p2g/wrapper/StageUtil.h>
#include <p2g/wrapper/ReadbackUtil.h>
#include <p2g/p2gMgr/SkipMgr.h>
#include <p2g/wrapper/ImgStreamCtrlMetaUtil.h>

#include <list>
#include <memory>
#include <vector>
#include <tuple>
#include <utility>

#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "P2HWUtil"
#define PIPE_TRACE TRACE_P2HW_UTIL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

#define ALGO_COST_FUNCTION_READY 1

using NSCam::SecType;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using NSCam::NSImgStream::CropInfo;
using NSCam::NSImgStream::FrameParams;
using NSCam::NSImgStream::IMG_PORT;
using NSCam::NSImgStream::ImgExtraParam;
using NSCam::NSImgStream::PortInfo;

using NSCam::NSImgStream::EME_MODE_0;
using NSCam::NSImgStream::EME_MODE_1;
using NSCam::NSImgStream::EME_MODE_2;
using NSCam::NSImgStream::EWPE_HW_DEFAULT;
using NSCam::NSImgStream::EWPE_HW_EIS;
using NSCam::NSImgStream::EWPE_HW_TNR;
using NSCam::NSImgStream::EWPE_HW_LITE;
using NSCam::NSImgStream::EWPE_MODE_ISP;
using NSCam::NSImgStream::EWPE_MODE_WPEO;
using NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_ME_INFO;
using NSCam::NSImgStream::ME_MODE;
using NSCam::NSImgStream::WPE_MODE;

using NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO;

using NSCam::NSImgStream::IMG_PORT_CAMSTATI;
using NSCam::NSImgStream::IMG_PORT_IMGI;
using NSCam::NSImgStream::IMG_PORT_LTIMGI;
using NSCam::NSImgStream::IMG_PORT_XTIMGI;
using NSCam::NSImgStream::IMG_PORT_METAI;
using NSCam::NSImgStream::IMG_PORT_REC_DSI;
using NSCam::NSImgStream::IMG_PORT_TIMGI;
using NSCam::NSImgStream::IMG_PORT_TNRCI;
using NSCam::NSImgStream::IMG_PORT_TNRLFDI;
using NSCam::NSImgStream::IMG_PORT_TNRMI;
using NSCam::NSImgStream::IMG_PORT_TNRSI;
using NSCam::NSImgStream::IMG_PORT_TNRVBI;
using NSCam::NSImgStream::IMG_PORT_TNRWI;
using NSCam::NSImgStream::IMG_PORT_VIPI;
using NSCam::NSImgStream::IMG_PORT_WPE_TNR_VECI;
using NSCam::NSImgStream::IMG_PORT_WPE_TNR_WPEI;
using NSCam::NSImgStream::IMG_PORT_WPE_VECI;
using NSCam::NSImgStream::IMG_PORT_WPE_WPEI;
using NSCam::NSImgStream::IMG_PORT_BOKMI;
using NSCam::NSImgStream::IMG_PORT_BOKPI;

using NSCam::NSImgStream::IMG_PORT_IMG2O;
using NSCam::NSImgStream::IMG_PORT_IMG3O;
using NSCam::NSImgStream::IMG_PORT_IMG4O;
using NSCam::NSImgStream::IMG_PORT_IMGSTATO;
using NSCam::NSImgStream::IMG_PORT_LIMGSTATO;
using NSCam::NSImgStream::IMG_PORT_LTYUV2O;
using NSCam::NSImgStream::IMG_PORT_LTYUV3O;
using NSCam::NSImgStream::IMG_PORT_LTYUV4O;
using NSCam::NSImgStream::IMG_PORT_LTYUV5O;
using NSCam::NSImgStream::IMG_PORT_TNRMO;
using NSCam::NSImgStream::IMG_PORT_TNRSO;
using NSCam::NSImgStream::IMG_PORT_TNRWO;
using NSCam::NSImgStream::IMG_PORT_TYUVO;
using NSCam::NSImgStream::IMG_PORT_TYUV2O;
using NSCam::NSImgStream::IMG_PORT_TYUV3O;
using NSCam::NSImgStream::IMG_PORT_TYUV4O;
using NSCam::NSImgStream::IMG_PORT_TYUV5O;
using NSCam::NSImgStream::IMG_PORT_TIMGO;
using NSCam::NSImgStream::IMG_PORT_XYUVO;
using NSCam::NSImgStream::IMG_PORT_XTYUV2O;
using NSCam::NSImgStream::IMG_PORT_XTYUV3O;
using NSCam::NSImgStream::IMG_PORT_XTYUV4O;
using NSCam::NSImgStream::IMG_PORT_XTYUV5O;
using NSCam::NSImgStream::IMG_PORT_XTIMGO;
using NSCam::NSImgStream::IMG_PORT_WDMAO;
using NSCam::NSImgStream::IMG_PORT_WPE_TNR_WPEO;
using NSCam::NSImgStream::IMG_PORT_WPE_WPEO;
using NSCam::NSImgStream::IMG_PORT_WROTO;
using NSCam::NSImgStream::IMG_PORT_A_TCCSO;
using NSCam::NSImgStream::IMG_PORT_B_TCCSO;
using NSCam::NSImgStream::IMG_PORT_CNRO;
using NSCam::NSImgStream::IMG_PORT_BOKMO;
using NSCam::NSImgStream::IMG_PORT_UNKNOW;
using NSCam::NSImgStream::IMG_OUTPUT_SEL_TIMGO_AFTER_LTM;
using TokenInfo  = MappingInfo_FP::TokenInfo;
using BufferInfo = MappingInfo_FP::BufferInfo;

struct TRPort {
  MCNR::TRType mType;
  IMG_PORT mIMGI;
  IMG_PORT mYUV1O;
  IMG_PORT mYUV2O;
  IMG_PORT mYUV3O;
  IMG_PORT mYUV4O;
  IMG_PORT mYUV5O;
  IMG_PORT mTIMGO;
  IMG_PORT mSTATO;
} gTrPorts[] = {
    {MCNR::TRType::TR,
     IMG_PORT_TIMGI,
     IMG_PORT_TYUVO,
     IMG_PORT_TYUV2O,
     IMG_PORT_TYUV3O,
     IMG_PORT_TYUV4O,
     IMG_PORT_TYUV5O,
     IMG_PORT_TIMGO,
     IMG_PORT_IMGSTATO},
    {MCNR::TRType::LTR,
     IMG_PORT_LTIMGI,
     IMG_PORT_UNKNOW,
     IMG_PORT_LTYUV2O,
     IMG_PORT_LTYUV3O,
     IMG_PORT_LTYUV4O,
     IMG_PORT_LTYUV5O,
     IMG_PORT_UNKNOW,
     IMG_PORT_LIMGSTATO},
    {MCNR::TRType::XTR,
     IMG_PORT_XTIMGI,
     IMG_PORT_XYUVO,
     IMG_PORT_XTYUV2O,
     IMG_PORT_XTYUV3O,
     IMG_PORT_XTYUV4O,
     IMG_PORT_XTYUV5O,
     IMG_PORT_XTIMGO,
     IMG_PORT_IMGSTATO},
};

struct Cookie {
  constexpr static int MAGIC = 0xAABB5678;
  constexpr static int DEAD = 0xDEADDEAD;
  int mMagic = MAGIC;
  BPDstSyncList mNotify;
  Feature::ILog mLog;
  Cookie(const BPDstSyncList& notify, const Feature::ILog& log)
    : mNotify(notify), mLog(log) {}
  // TODO(P2G)  add counter to check
};

static void ImgStreamEarlyCB(void* cookie) {
  // Cookie convert
  Cookie *pCookie = reinterpret_cast<Cookie*>(cookie);
  if (!pCookie || pCookie->mMagic != Cookie::MAGIC) {
    MY_LOGF("Early CB cookie(%p) or magic(%08X) error!",
            pCookie, pCookie ? pCookie->mMagic : 0);
  }
  if (pCookie && pCookie->mNotify) {
      pCookie->mNotify.notify();
  } else {
    MY_LOGF("FrameParam Early CB ERROR, pCookie = %p", pCookie);
  }

  if (pCookie) {
    pCookie->mMagic = Cookie::DEAD;
    delete pCookie;
  }
}


bool valid(const MSize& size) {
  return size.w && size.h;
}

#define CROP_FLOAT_COEE (1 << 20)
CropInfo toCropInfo(const MRectF& rectF) {
  TRACE_FUNC_ENTER();
  NSImgStream::ImgParams params;
  CropInfo cropInfo;
  MRect rect = rectF.toMRect();
  cropInfo.CropX = rect.p.x;
  cropInfo.CropY = rect.p.y;
  cropInfo.CropW = rect.s.w;
  cropInfo.CropH = rect.s.h;
  cropInfo.CropFloatX = (rectF.p.x - rect.p.x) * CROP_FLOAT_COEE;
  cropInfo.CropFloatY = (rectF.p.y - rect.p.y) * CROP_FLOAT_COEE;
  cropInfo.CropFloatW = (rectF.s.w - rect.s.w) * CROP_FLOAT_COEE;
  cropInfo.CropFloatH = (rectF.s.h - rect.s.h) * CROP_FLOAT_COEE;
  TRACE_FUNC_EXIT();
  return cropInfo;
}

NSImgStream::IMG_RESIZE_RATIO toResizeRatio(MCNR::DSRatio ratio) {
  switch (ratio) {
    case MCNR::DSRatio::ANY:
      return NSImgStream::IMG_RESIZE_ANYRATIO;
    case MCNR::DSRatio::D2:
      return NSImgStream::IMG_RESIZE_DOWN2;
    case MCNR::DSRatio::D4:
      return NSImgStream::IMG_RESIZE_DOWN4;
    case MCNR::DSRatio::D8:
      return NSImgStream::IMG_RESIZE_DOWN8;
    case MCNR::DSRatio::D16:
      return NSImgStream::IMG_RESIZE_DOWN16;
  }
}

MVOID push_MEInfo(const FrameSetting& setting, FrameParams& frame, ME_MODE mode,
                  bool debug = false) {
  TRACE_FUNC_ENTER();
  ImgExtraParam me_setting;
  auto& staticPass = setting.mPassData->mStaticPassValue;

  me_setting.mID = IMG_EXTRA_PARAM_ID_ME_INFO;
  me_setting.mData.mMEInfo.me_mode = mode;
  me_setting.mData.mMEInfo.is_me_extra_wdma_buf_en = debug;
  me_setting.mData.mMEInfo.is_me_batch_mode_en = setting.mMeBatchEnable;
  me_setting.mData.mMEInfo.YUVO_WD = staticPass->mF0DipInSize.w;
  me_setting.mData.mMEInfo.YUVO_HT = staticPass->mF0DipInSize.h;
  me_setting.mData.mMEInfo.mForceDisableAPL = staticPass->mDisableAPL;
  me_setting.mData.mMEInfo.mRunOpenME = staticPass->mIsPureME;

  frame.mvExtraParam.push_back(me_setting);

  TRACE_FUNC_EXIT();
}

void push_mappingInfo_buffer(std::vector<BufferInfo>& mapping_infos,
                             const BPDstImg& src,
                             std::shared_ptr<mcam::IImageBuffer>& dst,
                             const IMG_PORT& portIdx,
                             bool bNeedSyncCache = false) {
  mapping_infos.emplace_back();
  auto& mapping_info = mapping_infos.back();
  mapping_info.mpImg = const_cast<LazyImg*>(&src.get());
  mapping_info.mpFpBuffer = &dst;
  mapping_info.mPortIdx = portIdx;
  mapping_info.mbNeedSyncCache = bNeedSyncCache;
}

void push_mappingInfo_token(std::vector<TokenInfo>& mapping_infos,
                            const BPDstFence& src,
                            MUINT32& dst) {
  mapping_infos.emplace_back();
  auto& mapping_info = mapping_infos.back();
  mapping_info.mpFence = const_cast<LazyHwFence*>(&(src.get()));
  mapping_info.mpFpToken = &dst;
}

bool push_in(FrameParamPack& framePack,
             IMG_PORT portIdx,
             const BPDstImg& bp_img,
             NSImgStream::IMG_RESIZE_RATIO ratio =
                NSImgStream::IMG_RESIZE_ANYRATIO,
             bool bNeedSyncCache = false,
             bool bNeedRecordMappingInfo = true) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  const LazyImg& img = bp_img.get();
  auto& frame = *framePack.mpFrame;
  auto& mapping_infos = (*framePack.mpMappingInfo).mBufferInfos;
  if (img) {
    frame.mvIn.emplace_back();
    MY_LOGV("frame.mvIn.emplace_back %d", (int)portIdx);

    PortInfo& input = frame.mvIn.back();
    mcam::IImageBuffer* buf = NULL;
    img->acquire();
    buf = img->getBufferPtr();
    input.mPortIdx = portIdx;
    input.mBuffer = buf ? buf->getPtr() : NULL;
    input.mResizeInfo.mResizeRatio = ratio;
    if (!frame.mSecureFra && buf && buf->getSecType() != SecType::mem_normal) {
      frame.mSecureFra = MTRUE;
    }
    if (bNeedRecordMappingInfo) {
      push_mappingInfo_buffer(mapping_infos, bp_img, input.mBuffer,
                              portIdx, bNeedSyncCache);
    }
    ret = true;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool update_in(FrameParams& frame,
               IMG_PORT portIdx,
               const BPDstImg& bp_img,
               NSImgStream::IMG_RESIZE_RATIO ratio =
                 NSImgStream::IMG_RESIZE_ANYRATIO) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  bool found = false;
  const LazyImg& img = bp_img.get();
  if (img) {
    for (auto& portInfo : frame.mvIn) {
      if (portInfo.mPortIdx == portIdx) {
        found = true;
        PortInfo& input = portInfo;
        mcam::IImageBuffer* buf = NULL;
        img->acquire();
        buf = img->getBufferPtr();
        input.mBuffer = buf ? buf->getPtr() : NULL;
        input.mResizeInfo.mResizeRatio = ratio;
        break;
      }
    }
    if (!found) {
      MY_LOGF("port (%s) is not found in frameparam's inputs in skip flow",
               toName(portIdx));
    }
    ret = true;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool push_out(FrameParamPack& framePack,
              IMG_PORT portIdx,
              const BPDstImg& bp_img,
              NSImgStream::IMG_RESIZE_RATIO ratio =
                NSImgStream::IMG_RESIZE_ANYRATIO,
              NSImgStream::IMG_OUTPUT_SEL_ENUM sel =
                NSImgStream::IMG_OUTPUT_SEL_TIMGO_AFTER_LTM) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  const LazyImg& img = bp_img.get();
  auto& frame = *framePack.mpFrame;
  auto& mapping_infos = (*framePack.mpMappingInfo).mBufferInfos;
  if (img) {
    PPUtil::PPIO ppio;
    img->acquire();
    ppio = img->toPPIO();
    if (!ppio.mBuffer) {
      MY_LOGE("%s(%p) missing mBuffer", toName(portIdx), img.get());
    } else {
      frame.mvOut.emplace_back();
      MY_LOGV("frame.mvOut.emplace_back %d", (int)portIdx);

      PortInfo& output = frame.mvOut.back();
      output.mPortIdx = portIdx;
      output.mBuffer = ppio.mBuffer->getPtr();
      output.mTransform = ppio.mOutAttr.mTransform;
      if (ppio.mOutAttr.isCropValid()) {
        output.mSrcCrop = toCropInfo(ppio.mOutAttr.mCrop);
      }
      output.mResizeInfo.mResizeRatio = ratio;

      const auto& buf = output.mBuffer;
      if (!frame.mSecureFra &&
           buf && buf->getSecType() != SecType::mem_normal) {
        frame.mSecureFra = MTRUE;
      }

      if (portIdx == IMG_PORT_TIMGO) {
        frame.mPortSel[IMG_PORT_TIMGO] = sel;
      }
      push_mappingInfo_buffer(mapping_infos, bp_img, output.mBuffer,
                              portIdx);
      ret = true;
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool push_pimg4oCrop(FrameParams& frame, const MRect& crop,
                     MCNR::DSRatio f0WTRatio, const MSize& size) {
  TRACE_FUNC_ENTER();
  MY_LOGF_IF(!valid(crop.s), "vipi crop info not valid !!");
  NSImgStream::ImgExtraParam extra;
  extra.mID = NSImgStream::IMG_EXTRA_PARAM_ID_P_IMG4O_CROP_INFO;
  auto& info = extra.mData.mPImg4oCropInfo;
  info.p_img4o_crop_x = crop.p.x;
  info.p_img4o_crop_y = crop.p.y;
  info.p_img4o_crop_w = crop.s.w;
  info.p_img4o_crop_h = crop.s.h;
  info.dip_f0_src_w = size.w;
  info.dip_f0_src_h = size.h;
  info.tnrwo_scale_ratio = static_cast<unsigned>(toVal(f0WTRatio));
  frame.mvExtraParam.push_back(extra);
  TRACE_FUNC_EXIT();
  return true;
}

NSImgStream::IMG_MULTI_SCALE_RATIO toScaleRatio(MCNR::DSRatio ratio) {
  return ratio == MCNR::DSRatio::D4 ? NSImgStream::IMG_MULTI_SCALE_DOWN4
                                    : NSImgStream::IMG_MULTI_SCALE_DOWN2;
}

static void push_dsIndex(FrameParams& frame,
                         PEU::Type type,
                         const MCNR::DSInfo& dsInfo) {
  TRACE_FUNC_ENTER();
  if (type == PEU_Type::HW_DIP && dsInfo.mTotal) {
    NSImgStream::ImgExtraParam extra;
    extra.mID = NSImgStream::IMG_EXTRA_PARAM_ID_DIP_MULTISCALE_INFO;
    extra.mData.mMutiScaleInfo.mScaleRatio = toScaleRatio(dsInfo.mRatio);
    extra.mData.mMutiScaleInfo.mScaleIdx = dsInfo.mIndex;
    extra.mData.mMutiScaleInfo.mScaleTotal = dsInfo.mTotal;
    frame.mvExtraParam.push_back(extra);
  }
  TRACE_FUNC_EXIT();
}

static void push_img2oBufType(FrameParams& frame, const PEU& peu) {
  TRACE_FUNC_ENTER();

  if (peu.hasAttr(PEU::Attr::USE_PFT)) {
    NSImgStream::ImgExtraParam extra;
    extra.mID = NSImgStream::IMG_EXTRA_PARAM_ID_DIP_IMG2O_BUF_TYPE;
    extra.mData.mImg2oBufType.mBufType = NSImgStream::IMG2O_BUF_ME;
    frame.mvExtraParam.push_back(extra);
  }

  TRACE_FUNC_EXIT();
}

static WPE_MODE toWpeMode(NSImgStream::IMG_EXTRA_PARAM_ID extraID,
                          const WPEInfo& wpeInfo) {
  if (extraID == NSImgStream::IMG_EXTRA_PARAM_ID_WPE_TNR_INFO) {
    return EWPE_HW_TNR;
  } else {
    switch (wpeInfo.mHw) {
      case WPEInfo::WPE_EIS:
        return EWPE_HW_EIS;
      case WPEInfo::WPE_TNR:
        return EWPE_HW_TNR;
      case WPEInfo::WPE_LITE:
        return EWPE_HW_LITE;
      default:
        MY_LOGE("invalid WpeInfo HW(%u)", wpeInfo.mHw);
        return EWPE_HW_DEFAULT;
    }
  }
}

static void push_wpeInfo(FrameParams& frame,
                         NSImgStream::IMG_EXTRA_PARAM_ID extraID,
                         const PEU& peu,
                         bool useMMap,
                         bool useCropRoi,
                         const MSize& wpeOutSize) {
  TRACE_FUNC_ENTER();
  MY_LOGF_IF(!valid(wpeOutSize), "wpe out size not valid! peu stage(%s)",
             toName(peu.mStage));
  NSImgStream::ImgExtraParam extra;
  bool isWPEOnly = (peu.mType == PEU_Type::HW_WPE);
  extra.mID = extraID;
  extra.mData.mWPEInfo.wpe_mode = toWpeMode(extraID,
                                            peu.mHwInfo.mWPEInfos.front());
  extra.mData.mWPEInfo.vgen_out.x_start_point = 0;
  extra.mData.mWPEInfo.vgen_out.y_start_point = 0;
  extra.mData.mWPEInfo.vgen_out.x_end_point = wpeOutSize.w - 1;
  extra.mData.mWPEInfo.vgen_out.y_end_point = wpeOutSize.h - 1;
  if (useMMap) {
    extra.mData.mWPEInfo.extra_feature_index |= NSImgStream::EWPE_MVMAP;
    extra.mData.mWPEInfo.tbl_sel_v = NSImgStream::PSP_TABLE_ISP_1;
    extra.mData.mWPEInfo.tbl_sel_h = NSImgStream::PSP_TABLE_ISP_1;
  }
  if (useCropRoi) {
    extra.mData.mWPEInfo.extra_feature_index |= NSImgStream::EWPE_IROI;
  }
  if (peu.mStage == HW_WPE_DS_CUR_F1) {
    extra.mData.mWPEInfo.tbl_sel_v = NSImgStream::PSP_TABLE_ISP_3;
    extra.mData.mWPEInfo.tbl_sel_h = NSImgStream::PSP_TABLE_ISP_3;
  }
  frame.mvExtraParam.push_back(extra);
  TRACE_FUNC_EXIT();
}

static void push_wpeCostInfo(FrameParams& frame,
                             const NSImgStream::COST_LEVEL& costLevel) {
  TRACE_FUNC_ENTER();

  ImgExtraParam extra;
  extra.mID = NSImgStream::IMG_EXTRA_PARAM_ID_COST_LEVEL_INFO;
  extra.mData.mCostLevel.costlevel = costLevel;
  frame.mvExtraParam.push_back(extra);
  TRACE_FUNC_EXIT();
}

static void update_wpeCostInfo(FrameParams& frame,
                               const NSImgStream::COST_LEVEL& costLevel) {
  TRACE_FUNC_ENTER();
  bool found = false;

  for (auto& extra : frame.mvExtraParam) {
    if (extra.mID == NSImgStream::IMG_EXTRA_PARAM_ID_COST_LEVEL_INFO) {
      extra.mData.mCostLevel.costlevel = costLevel;
      found = true;
    }
  }

  if (!found) {
    MY_LOGF("no match extra param of wpeCostInfo found in frameparam"
            " in skip flow");
  }

  TRACE_FUNC_EXIT();
}

static void push_pqPortInfo(FrameParams& frame) {
  TRACE_FUNC_ENTER();

  ImgExtraParam extraParam;
  extraParam.mID = IMG_EXTRA_PARAM_ID_PQ_PORT_INFO;
  extraParam.mData.mPQPortInfo.mWdmaoPQIdx = (MUINT32)1;
  extraParam.mData.mPQPortInfo.mWrotoPQIdx = (MUINT32)2;
  frame.mvExtraParam.push_back(extraParam);
  TRACE_FUNC_EXIT();
}

static void push_tccsoPortInfo(FrameParamPack& framePack,
                               IMG_PORT portIdx,
                               const BPDstImg& bp_img) {
  TRACE_FUNC_ENTER();
  const LazyImg& img = bp_img.get();
  auto& frame = *framePack.mpFrame;
  auto& mapping_infos = (*framePack.mpMappingInfo).mTccsoBufferInfos;
  if (img) {
    PPUtil::PPIO ppio;
    img->acquire();
    ppio = img->toPPIO();
    if (!ppio.mBuffer) {
      MY_LOGE("%s(%p) missing mBuffer", toName(portIdx), img.get());
    } else {
      PortInfo tccsoPort;
      auto tccso = ppio.getTccso();
      if (tccso) {
        tccsoPort.mPortIdx = portIdx == NSImgStream::IMG_PORT_WDMAO?
                                        IMG_PORT_A_TCCSO : IMG_PORT_B_TCCSO;
        auto buf = tccso->getTccsoImgPtr();
        tccsoPort.mBuffer = buf ? buf->getPtr() : NULL;
        frame.mvOut.push_back(tccsoPort);
        push_mappingInfo_buffer(mapping_infos, bp_img,
                                frame.mvOut.back().mBuffer, portIdx);
      }
    }
  }
  TRACE_FUNC_EXIT();
}

static void push_mvInfo(FrameParams& frame, const FrameSetting& setting) {
  TRACE_FUNC_ENTER();
  bool validF0, validME0;
  auto& pass = setting.mPassData;
  auto& staticPass = pass->mStaticPassValue;
  MY_LOGF_IF(!pass, "Frame Setting pass data is NULL!");

  validF0 = valid(staticPass->mF0DipInSize);
  validME0 = valid(staticPass->mME0Size);
  MY_S_LOGF_IF(!validF0 || !validME0, pass->mLog,
               "PassData F0(%dx%d),ME0(%dx%d) not valid!",
               staticPass->mF0DipInSize.w,
               staticPass->mF0DipInSize.h,
               staticPass->mME0Size.w, staticPass->mME0Size.h);
  NSImgStream::ImgExtraParam extra;
  extra.mID = NSImgStream::IMG_EXTRA_PARAM_ID_MVFRAME_INFO;
  extra.mData.mMVFrameInfo.mF0Width = staticPass->mF0DipInSize.w;
  extra.mData.mMVFrameInfo.mF0Height = staticPass->mF0DipInSize.h;
  extra.mData.mMVFrameInfo.mME0Width = staticPass->mME0Size.w;
  extra.mData.mMVFrameInfo.mME0Height = staticPass->mME0Size.h;
  extra.mData.mMVFrameInfo.mConfScaleRatio = staticPass->mConfScaleRatio;
  frame.mvExtraParam.push_back(extra);
  TRACE_FUNC_EXIT();
}

static void push_enableAPLInfo(FrameParams& frame) {
  TRACE_FUNC_ENTER();
  NSImgStream::ImgExtraParam extra;
  extra.mID = NSImgStream::IMG_EXTRA_PARAM_ID_APL_INFO;
  extra.mData.mAPLInfo.mAplEnable = 1;
  frame.mvExtraParam.push_back(extra);
  TRACE_FUNC_EXIT();
}

static MINT64 getTimestamp(const LazyImg& img, const FrameSetting& setting) {
  if (img) {
    return setting.mTimestampCode > 0 ?
           img->getTimestamp() / 1000 * 1000 + setting.mTimestampCode :
           img->getTimestamp();
  }
  return setting.mPassData ? setting.mPassData->mTimestamp : 0;
}

static void updateTimestamp(const LazyImg& img, MINT64 timestamp) {
  if (img)
    img->setTimestamp(timestamp);
}

static void updateBayerOrder(const LazyImg& img, MINT32 order) {
  if (img &&
      (NSCam::isHalUnpackRawFormat(img->getImgFormat()) ||
       NSCam::isHalRawFormat(img->getImgFormat()))) {
    if (img->getBufferPtr()) {
      img->getBufferPtr()->setColorArrangement(order);
    }
  }
}

static MSize toWPESize(const LazyImg& wpeo, const MSize& fnSize) {
  return wpeo ? wpeo->toPPIO().mOutAttr.mScale : fnSize;
}

static void fillFrameParams_ME_3PASS_MODE_0(const FrameSetting& setting,
                                            const PEU& peu,
                                            FrameParamPack& framePack) {
  TRACE_FUNC_ENTER();
  auto& frame = *framePack.mpFrame;

  push_MEInfo(setting, frame, ME_MODE::EME_MODE_0);
  // [HWME0/in]
  push_in(framePack, NSImgStream::IMG_PORT_CAMSTATI, peu.mHWIn.mP1_STT);

  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_IMG0I, peu.mHWIn.mME_P0);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_IMG1I, peu.mHWIn.mME_C0);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_IMG0I, peu.mHWIn.mME_P1);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_IMG1I, peu.mHWIn.mME_C1);

  //    HWME0_MV_L1: in MV_Pack (MV_L0,L1)
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_RMVI, peu.mHWIn.mME_A_MV1_P);
  //    HWME1_MV_L0: in MV_Pack (MV_L0,L1)
  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_RMVI, peu.mHWIn.mME_B_MV0_P);

  // [HWME0/out]
  push_out(framePack, NSImgStream::IMG_PORT_ME_FSTO, peu.mHWOut.mME_FST);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L0_FMBO, peu.mHWOut.mME_FMB0);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L1_FMBO, peu.mHWOut.mME_FMB1);

  push_out(framePack, NSImgStream::IMG_PORT_ME_CONFO, peu.mHWOut.mME_CONFO);
  push_out(framePack, NSImgStream::IMG_PORT_ME_WMAPO, peu.mHWOut.mME_MMAPO);
  //   MV_L0/L1: in MV_Pack
  push_out(framePack, NSImgStream::IMG_PORT_ME_L0_WMVO, peu.mHWOut.mME_MV0O);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L1_WMVO, peu.mHWOut.mME_MV1O);

  // update in/out timestamp

  TRACE_FUNC_EXIT();
}

static void fillFrameParams_ME_MM(const FrameSetting& setting,
                                  const PEU& peu,
                                  FrameParamPack& framePack) {
  TRACE_FUNC_ENTER();
  (void)setting;
  (void)peu;
  (void)framePack;
  // mk_todo: isp7.1: handle ME part

  TRACE_FUNC_EXIT();
}

static void fillFrameParams_ME_3PASS_MODE_1(const FrameSetting& setting,
                                            const PEU& peu,
                                            FrameParamPack& framePack) {
  TRACE_FUNC_ENTER();
  auto& frame = *framePack.mpFrame;
  push_MEInfo(setting, frame, ME_MODE::EME_MODE_1);
  // [HWME1/in]
  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_IMG0I, peu.mHWIn.mME_P0);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_IMG1I, peu.mHWIn.mME_C0);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_IMG0I, peu.mHWIn.mME_P1);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_IMG1I, peu.mHWIn.mME_C1);

  //    HWME0_FMB_L1: in STT_Pack(FST,FMB_L0/L1)
  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_FMBI, peu.mHWIn.mME_A_FMB0);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_FMBI, peu.mHWIn.mME_A_FMB1);

  //    HWME0_MV_L0: in MV_Pack(MV_L0/L1)
  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_RMVI, peu.mHWIn.mME_A_MV0);
  syncCache(peu.mHWIn.mME_MIL.get(), mcam::eCACHECTRL_FLUSH);
  push_in(framePack, NSImgStream::IMG_PORT_ME_MEMILI, peu.mHWIn.mME_MIL,
          NSImgStream::IMG_RESIZE_ANYRATIO, true);

  // [HWME1/in] new in ISP7S
  push_in(framePack, NSImgStream::IMG_PORT_ME_FSTI , peu.mHWIn.mME_A_FST);
  syncCache(peu.mHWIn.mMM_FST.get(), mcam::eCACHECTRL_FLUSH);
  push_in(framePack, NSImgStream::IMG_PORT_ME_MMG_FSTI , peu.mHWIn.mMM_FST,
          NSImgStream::IMG_RESIZE_ANYRATIO, true);

  // [HWME1/out]
  push_out(framePack, NSImgStream::IMG_PORT_ME_CONFO, peu.mHWOut.mME_CONFO);
  //    MMAP_X,Y in: WMAP plane0, plane1
  push_out(framePack, NSImgStream::IMG_PORT_ME_WMAPO, peu.mHWOut.mME_MMAPO);
  //    STT_Pack: FST,FMB_L0/L1
  push_out(framePack, NSImgStream::IMG_PORT_ME_FSTO, peu.mHWOut.mME_FST);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L0_FMBO, peu.mHWOut.mME_FMB0);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L1_FMBO, peu.mHWOut.mME_FMB1);

  //     MV_L0/L1
  push_out(framePack, NSImgStream::IMG_PORT_ME_L0_WMVO, peu.mHWOut.mME_MV0O);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L1_WMVO, peu.mHWOut.mME_MV1O);

  // update in/out timestamp: n/a

  TRACE_FUNC_EXIT();
}

static void fillFrameParams_ME_1PASS(const FrameSetting& setting,
                                     const PEU& peu,
                                     FrameParamPack& framePack) {
  TRACE_FUNC_ENTER();
  (void)setting;

  // [HWME0/in]
  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_IMG0I, peu.mHWIn.mME_P0);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_IMG1I, peu.mHWIn.mME_C0);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_IMG0I, peu.mHWIn.mME_P1);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_IMG1I, peu.mHWIn.mME_C1);

  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_RMVI, peu.mHWIn.mME_A_MV0_P);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_RMVI, peu.mHWIn.mME_A_MV1_P);
  push_in(framePack, NSImgStream::IMG_PORT_ME_MEMILI, peu.mHWIn.mME_MIL);

  // [HWME0/out]
  //    FST,FMB_L0/L1  --> P2_STT
  push_out(framePack, NSImgStream::IMG_PORT_ME_FSTO, peu.mHWOut.mME_FST);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L0_FMBO, peu.mHWOut.mME_FMB0);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L1_FMBO, peu.mHWOut.mME_FMB1);

  push_out(framePack, NSImgStream::IMG_PORT_ME_CONFO, peu.mHWOut.mME_CONFO);
  push_out(framePack, NSImgStream::IMG_PORT_ME_WMAPO, peu.mHWOut.mME_MMAPO);

  push_out(framePack, NSImgStream::IMG_PORT_ME_L0_WMVO, peu.mHWOut.mME_MV0O);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L1_WMVO, peu.mHWOut.mME_MV1O);

  // update in/out timestamp

  TRACE_FUNC_EXIT();
}

static bool readICGyroHMGFEn(const FrameSetting& setting,
                             const PEU& peu) {
  bool ret = false;
  bool gyroMatch = false;
  const LazyImg& FWME_FST = peu.mHWIn.mFWME_A_FST.get();
  mcam::IImageBuffer* buf = nullptr;
  FW_ME_FST* va = nullptr;

  static auto force = PPUtil::property_get_int32(KEY_FORCE_MM_BUF_SWITCH, -1);

  if (force != -1) {
    return force;
  }

  if (FWME_FST &&
      (buf = FWME_FST->getBufferPtr()) &&
      (va = reinterpret_cast<FW_ME_FST*>(buf->getBufVA(0)))) {
    ret = !!(va->ICGYRO_HMGF_EN);
  } else {
    MY_LOGF("FWME_FST(%p) must not be nullptr, buf(%p)/va(%p)",
      FWME_FST.get(), buf, va);
  }

  if (peu.mHWIn.mME_GYRO_INFO) {
    static auto allowLatestGyro = PPUtil::property_get_bool(
      KEY_MM_BUF_SWITCH_ALLOW_LATEST_GYRO, VAL_MM_BUF_SWITCH_ALLOW_LATEST_GYRO);

    const auto& gyroTs = peu.mHWIn.mME_GYRO_INFO.get()->mTimestamp;

    gyroMatch = allowLatestGyro ?
      !!gyroTs : gyroTs == setting.mPassData->mP1FrameStartTS;
  }

  return ret && gyroMatch && peu.mHWIn.mME_GYRO &&
         (peu.mStage != HW_ME_BATCH_MODE_3);
}

static void fillFrameParams_ME_1PASS_MODE_3(const FrameSetting& setting,
                                            const PEU& peu,
                                            FrameParamPack& framePack) {
  TRACE_FUNC_ENTER();

  bool useICGyroBuf = readICGyroHMGFEn(setting, peu);
  const BPDstImg& MM_MIL = useICGyroBuf ? peu.mHWIn.mICGYRO_MIL :
                                          peu.mHWIn.mME_MIL;
  const BPDstImg& MM_FST = useICGyroBuf ? peu.mHWIn.mICGYRO_MM_FST :
                                          peu.mHWIn.mMM_FST;

  // [HWME/in]
  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_IMG0I, peu.mHWIn.mME_P0);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_IMG1I, peu.mHWIn.mME_C0);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_IMG0I, peu.mHWIn.mME_P1);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_IMG1I, peu.mHWIn.mME_C1);

  push_in(framePack, NSImgStream::IMG_PORT_ME_L0_RMVI, peu.mHWIn.mME_A_MV0_P);
  push_in(framePack, NSImgStream::IMG_PORT_ME_L1_RMVI, peu.mHWIn.mME_A_MV1_P);

  if (useICGyroBuf) {
    syncCache(MM_MIL.get(), mcam::eCACHECTRL_FLUSH);
    syncCache(MM_FST.get(), mcam::eCACHECTRL_FLUSH);
  }

  push_in(framePack, NSImgStream::IMG_PORT_ME_MEMILI, MM_MIL,
          NSImgStream::IMG_RESIZE_ANYRATIO, useICGyroBuf, false);
  push_in(framePack, NSImgStream::IMG_PORT_ME_MMG_FSTI, MM_FST,
          NSImgStream::IMG_RESIZE_ANYRATIO, useICGyroBuf, false);

  // [HWMM/in]
  push_in(framePack, NSImgStream::IMG_PORT_MM_GYRO_MVI, peu.mHWIn.mME_GYRO);

  // [HWME/out]
  //    FST,FMB_L0/L1  --> P2_STT
  push_out(framePack, NSImgStream::IMG_PORT_ME_FSTO, peu.mHWOut.mME_FST);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L0_FMBO, peu.mHWOut.mME_FMB0);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L1_FMBO, peu.mHWOut.mME_FMB1);

  push_out(framePack, NSImgStream::IMG_PORT_ME_CONFO, peu.mHWOut.mME_CONFO);
  push_out(framePack, NSImgStream::IMG_PORT_ME_WMAPO, peu.mHWOut.mME_MMAPO);

  push_out(framePack, NSImgStream::IMG_PORT_ME_L0_WMVO, peu.mHWOut.mME_MV0O);
  push_out(framePack, NSImgStream::IMG_PORT_ME_L1_WMVO, peu.mHWOut.mME_MV1O);

  // [HWMM/out]
  push_out(framePack, NSImgStream::IMG_PORT_MM_MILO, peu.mHWOut.mMM_MIL);
  push_out(framePack, NSImgStream::IMG_PORT_MM_MMG_FSTO, peu.mHWOut.mMM_FST);

  // update in/out timestamp

  TRACE_FUNC_EXIT();
}

static void fillFrameParams_ME_BATCH(const FrameSetting& setting,
                                     const PEU& peu,
                                     FrameParamPack& framePack) {
  TRACE_FUNC_ENTER();
  fillFrameParams_ME_1PASS(setting, peu, framePack);
  TRACE_FUNC_EXIT();
}

static void fillFrameParams_ME_BATCH_MODE_3(const FrameSetting& setting,
                                            const PEU& peu,
                                            FrameParamPack& framePack) {
  TRACE_FUNC_ENTER();
  fillFrameParams_ME_1PASS_MODE_3(setting, peu, framePack);
  TRACE_FUNC_EXIT();
}

static void fillFrameParams_ME(const FrameSetting& setting,
                               const PEU& peu,
                               FrameParamPack& framePack) {
  TRACE_FUNC_ENTER();
  auto& frame = *framePack.mpFrame;

  switch (peu.mStage) {
    case HW_ME_3PASS_MODE_0:
      fillFrameParams_ME_3PASS_MODE_0(setting, peu, framePack);
      break;
    case HW_ME_MM:
      fillFrameParams_ME_MM(setting, peu, framePack);
      break;
    case HW_ME_3PASS_MODE_1:
      fillFrameParams_ME_3PASS_MODE_1(setting, peu, framePack);
      break;
    case HW_ME_1PASS:
      push_MEInfo(setting, frame, ME_MODE::EME_MODE_2);
      fillFrameParams_ME_1PASS(setting, peu, framePack);
      break;
    case HW_ME_1PASS_MODE_3:
      push_MEInfo(setting, frame, ME_MODE::EME_MODE_3);
      fillFrameParams_ME_1PASS_MODE_3(setting, peu, framePack);
      break;
    case HW_ME_BATCH:
      push_MEInfo(setting, frame, ME_MODE::EME_MODE_2);
      fillFrameParams_ME_BATCH(setting, peu, framePack);
      break;
    case HW_ME_BATCH_MODE_3:
      push_MEInfo(setting, frame, ME_MODE::EME_MODE_3);
      fillFrameParams_ME_BATCH_MODE_3(setting, peu, framePack);
      break;
    default:
      break;
  }

  TRACE_FUNC_EXIT();
}

int CostFunc(int width, int height, int stride, MINTPTR bufVa, int threshold) {
    int ret = 0;
    int i, j;
    int* ptr = reinterpret_cast<int*>(bufVa);
    int val = 0;
    int index;
    for (j = 0; j < height; j++) {
        index = j * stride + 1;
        for (i = 1; i < width; i++, index++) {
          int diff = abs(ptr[index] - ptr[index-1]) - threshold;
          if (diff > 0)
            val += diff;
        }
    }
    return val;
}

struct CostInterval {
  int mX0 = 0;
  int mX1 = 0;
  int mX2 = 0;
};

NSImgStream::COST_LEVEL getCostLevel(int costValue,
                                     const CostInterval& interval) {
#define RET_COST_LEVEL(cost, min, max, level) \
  do {                                        \
    if (cost >= min && cost < max) {          \
      return NSImgStream::level;              \
    }                                         \
  } while (0)

  RET_COST_LEVEL(costValue,            0, interval.mX0, COST_LEVEL_ORI);
  RET_COST_LEVEL(costValue, interval.mX0, interval.mX1, COST_LEVEL_MIN);
  RET_COST_LEVEL(costValue, interval.mX1, interval.mX2, COST_LEVEL_MED);
  if (costValue >= interval.mX2) return NSImgStream::COST_LEVEL_MAX;

#undef RET_COST_LEVEL
  return NSImgStream::COST_LEVEL_ORI;
}

void runCostFunc(const LazyImg& mmap, const MCNR::CostInfo& costInfo,
                 NSImgStream::COST_LEVEL& costLevel) {
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "CostFunc");

#define GET_COST_INFO(forceInfo, customInfo) (forceInfo >= 0) ? \
        forceInfo : customInfo
#define GET_COST_LEVEL(forceInfo, level) (forceInfo >= 0) ? \
        static_cast<NSImgStream::COST_LEVEL>(forceInfo) : level

  mcam::IImageBuffer* buf = mmap->getBufferPtr();
  if (buf) {
    buf->syncCache(mcam::eCACHECTRL_INVALID);
    size_t index = 1;  // only y plane
    MSize size = buf->getImgSize();
    size_t stride = buf->getBufStridesInPixel(index);
    MINTPTR bufVa = buf->getBufVA(index);
    MCNR::MCNRCostKey costKey = {.is4K = costInfo.mIs4K,
                                 .is8K = costInfo.mIs8K,
                                 .fps = costInfo.mFps};
    MCNR::MCNRCustParam custParam =
      MCNR::MCNRPlatform::getInstance()->getMCNRCustParam(costKey);
    int costThreshold = GET_COST_INFO(costInfo.mForceThreshold,
                                      custParam.mWpeParam.mCostThreshold);
    CostInterval costInterval =
      { .mX0 = GET_COST_INFO(costInfo.mForceInterval0,
                             custParam.mWpeParam.mCostInterval0),
        .mX1 = GET_COST_INFO(costInfo.mForceInterval1,
                             custParam.mWpeParam.mCostInterval1),
        .mX2 = GET_COST_INFO(costInfo.mForceInterval2,
                             custParam.mWpeParam.mCostInterval2), };

#if ALGO_COST_FUNCTION_READY == 1
    int costValue = mcnr_cost(size.w, size.h, stride,
                              costThreshold,
                              reinterpret_cast<int*>(bufVa));
#else
    int costValue = CostFunc(size.w, size.h, stride, bufVa,
                             costThreshold);
#endif
    costLevel = GET_COST_LEVEL(costInfo.mForceLevel,
                               getCostLevel(costValue, costInterval));
  } else {
    MY_LOGF("Get MMAP buffer fail");
  }

#undef GET_COST_LEVEL
#undef GET_COST_INFO
  P2_CAM_TRACE_END(TRACE_DEFAULT);
}

void getMEFstCost(const LazyImg& me_fst, const MCNR::CostInfo& costInfo,
                  NSImgStream::COST_LEVEL& costLevel) {
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "HWCostFunc");

  #define GET_COST_INFO(forceInfo, customInfo) (forceInfo >= 0) ? \
        forceInfo : customInfo
  #define GET_COST_LEVEL(forceInfo, level) (forceInfo >= 0) ? \
        static_cast<NSImgStream::COST_LEVEL>(forceInfo) : level

  mcam::IImageBuffer* buf = me_fst->getBufferPtr();
  if (buf) {
    MCNR::MCNRCostKey costKey = {.is4K = costInfo.mIs4K,
                                 .is8K = costInfo.mIs8K,
                                 .fps = costInfo.mFps};
    MCNR::MCNRCustParam custParam =
      MCNR::MCNRPlatform::getInstance()->getMCNRCustParam(costKey);
    int bwIndex = custParam.mWpeParam.mHWCostBWIndex;
    buf->syncCache(mcam::eCACHECTRL_INVALID);
    int* ptr = reinterpret_cast<int*>(buf->getBufVA(0));
    int costValue = ptr[bwIndex];
    CostInterval costInterval =
      { .mX0 = GET_COST_INFO(costInfo.mForceInterval0,
                             custParam.mWpeParam.mCostInterval0),
        .mX1 = GET_COST_INFO(costInfo.mForceInterval1,
                             custParam.mWpeParam.mCostInterval1),
        .mX2 = GET_COST_INFO(costInfo.mForceInterval2,
                             custParam.mWpeParam.mCostInterval2), };

    costLevel = GET_COST_LEVEL(costInfo.mForceLevel,
                               getCostLevel(costValue, costInterval));
  } else {
    MY_LOGF("Get BW from HWMEFst buffer fail");
  }
#undef GET_COST_LEVEL
#undef GET_COST_INFO
  P2_CAM_TRACE_END(TRACE_DEFAULT);
}

bool needSmallMmap(const NSImgStream::COST_LEVEL& costLevel) {
  switch (costLevel) {
    case NSImgStream::COST_LEVEL_MED:  return true;
    default:                           return false;
  }
}

bool needZeroMmap(const NSImgStream::COST_LEVEL& costLevel) {
  switch (costLevel) {
    case NSImgStream::COST_LEVEL_MAX:  return true;
    default:                           return false;
  }
}
// if using const LazyImg& as return, will build failed
BPDstImg getVECI_TNR(const PEU& peu,
                     const FrameSetting& setting,
                     const NSImgStream::COST_LEVEL& costLevel) {
  auto& staticPass = setting.mPassData->mStaticPassValue;
  return needZeroMmap(costLevel) ? BPDstImg(staticPass->mMmapDs1Zero) :
         needSmallMmap(costLevel) ? peu.mHWIn.mVECI_TNR_Cost :
                                    peu.mHWIn.mVECI_TNR;
}

BPDstImg getVECI_Cost(const PEU& peu,
                      const FrameSetting& setting,
                      const NSImgStream::COST_LEVEL& costLevel) {
  auto& staticPass = setting.mPassData->mStaticPassValue;
  return needZeroMmap(costLevel) ? BPDstImg(staticPass->mMmapDs1Zero) :
         needSmallMmap(costLevel) ? peu.mHWIn.mVECI_Cost :
                                    peu.mHWIn.mVECI;
}

void hackMmapIn(const PEU& peu) {
  if (peu.mNeedHack && peu.mStage == HW_DS_PRE_F1) {
    MY_LOGD("HACK MMAP +");
    MBOOL ret = true;
    if (peu.mHWIn.mVECI) {
      peu.mHWIn.mVECI.get()->acquire();
    }
    mcam::IImageBuffer* buffer = peek(peu.mHWIn.mVECI.get());
    if (buffer) {
      const char* pUserName = "HACK_MMAP";
      const char* pPath =
        "/data/vendor/x_mmap-PW252-PH145-BW1008__249x145.wpe_map";
      buffer->unlockBuf(pUserName);
      ret = buffer->loadFromFile(pPath);
      const auto __usage = (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                            mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                            mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
      buffer->lockBuf(pUserName, __usage);
      buffer->syncCache(mcam::eCACHECTRL_FLUSH);
    }
    MY_LOGD("HACK MMAP - ret(%d), VECI@(%p) buf(%p)",
            ret, peu.mHWIn.mVECI.get().get(), buffer);
  }
}

void setTokenList(std::list<unsigned>& dst,
                  const BPDstFenceList& src,
                  std::vector<TokenInfo>& tokenInfos) {
  for (size_t i = 0 ; i < src.size() ; i++) {
    const LazyHwFence& fence = src[i].get();
    if (fence) {
      dst.push_back(fence->getToken());
      push_mappingInfo_token(tokenInfos, src.mList[i], dst.back());
    }
  }
}

inline static bool needWpeEisCost(const PassValue& pass, PEU_Stage stage) {
  if (pass.mIsInlineWarpCost) {
    switch (stage) {
    case HW_WPEX2_DIP_F0:
    case HW_WPEX2_PQDIP_F0:
    case HW_WPEX2_DIP_SS_F0:
    case HW_WPEX2_PQDIP_SS_F0:
      return true;
    default:
      return false;
    }
  } else {
    return false;
  }
}

void toFrameParams(FrameParams& frame, UtilResult& result,
                   const FrameSetting& setting, const PEU& peu,
                   MappingInfo_FP& mapping_info) {
  TRACE_FUNC_ENTER();
  // NSImgStream::FrameParams frame;
  frame.mvIn.reserve(12);
  frame.mvOut.reserve(12);
  frame.mvExtraParam.reserve(12);
  mapping_info.mParam = &frame;

  auto& hwIn = peu.mHWIn;
  auto& hwOut = peu.mHWOut;
  auto& staticPass = setting.mPassData->mStaticPassValue;

  bool isOdt = ReadbackUtil::tryReadback(setting, peu);
  uint32_t ispStage = StageUtil::toISPStage(peu.mStage, peu.mHwInfo);
  hackMmapIn(peu);
  frame.mTimestamp = setting.mPassData->mTimestamp;
  frame.mNddData = setting.mPassData->mNDDData;
  frame.mNddData.stage = static_cast<int>(ispStage);
  if (peu.mDSInfo.mValid) frame.mNddData.layer = peu.mDSInfo.mIndex;
  frame.mCategory = NSCam::TuningUtils::eCategory::kSTREAMING;
  frame.mScenPath = NSImgStream::IMG_SCENARIO_NORMAL;
  setTokenList(frame.mSyncTokenNotifyList, peu.mNotifyFences,
               mapping_info.mTokenInfos);
  setTokenList(frame.mSyncTokenWaitList, peu.mWaitFences,
               mapping_info.mTokenInfos);
  frame.mStage = static_cast<int>(peu.mStage);
  frame.mCtrlMeta = setting.mPassData->mCtrlMetaUtil ?
      setting.mPassData->mCtrlMetaUtil->getCtrl(
        setting.mIsCtrlCache, StageUtil::isBS(peu.mStage),
        setting.mSensorID.u32(),
        needWpeEisCost(*setting.mPassData, peu.mStage)) :
      nullptr;
  FrameParamPack framePack = {&frame, &mapping_info};

  push_in(framePack, NSImgStream::IMG_PORT_METAI, hwIn.mTuning);
  push_in(framePack, NSImgStream::IMG_PORT_CAMSTATI, hwIn.mP1_STT);

  if (peu.mType == PEU_Type::HW_DIP) {
    auto dsRatio = toResizeRatio(peu.mDSInfo.mRatio);
    auto wtRatio = toResizeRatio(peu.mDSInfo.mWTRatio);
    auto sceneRatio = (staticPass->mDSMode == DSMode::D42) ?
                       NSImgStream::IMG_RESIZE_DOWN42 :
                       dsRatio;
    auto img2oRatio = (setting.mImg2oType == IMG_OUTPUT_TYPE::F1)?
                       dsRatio : NSImgStream::IMG_RESIZE_ANYRATIO;
    push_in(framePack, NSImgStream::IMG_PORT_IMGI, hwIn.mIMGI);
    push_in(framePack, NSImgStream::IMG_PORT_VIPI, hwIn.mVIPI);
    push_in(framePack, NSImgStream::IMG_PORT_REC_DSI, hwIn.mRECI, dsRatio);
    push_in(framePack, NSImgStream::IMG_PORT_REC_DPI, hwIn.mRECI_D2, dsRatio);
    push_in(framePack, NSImgStream::IMG_PORT_REC_PREI, hwIn.mRECI_D3, dsRatio);
    push_in(framePack, NSImgStream::IMG_PORT_TNRWI, hwIn.mTNR_WI, dsRatio);
    push_in(framePack, NSImgStream::IMG_PORT_TNRMI, hwIn.mTNR_MI, dsRatio);
    push_in(framePack, NSImgStream::IMG_PORT_TNRSI, hwIn.mTNR_SI);  // no resize
    push_in(framePack, NSImgStream::IMG_PORT_TNRCI, hwIn.mTNR_CI, sceneRatio);
    push_in(framePack, NSImgStream::IMG_PORT_TNRLFDI, hwIn.mTNR_LI, sceneRatio);
    push_in(framePack, NSImgStream::IMG_PORT_TNRVBI, hwIn.mTNR_VBI, dsRatio);
    push_in(framePack, NSImgStream::IMG_PORT_CSMCSI, hwIn.mCSMCSI);
    push_in(framePack, NSImgStream::IMG_PORT_BOKMI, hwIn.mBOKMI);
    push_in(framePack, NSImgStream::IMG_PORT_BOKPI, hwIn.mBOKPI);
    push_out(framePack, NSImgStream::IMG_PORT_TNRMO, hwOut.mTNR_MO);
    push_out(framePack, NSImgStream::IMG_PORT_TNRWO, hwOut.mTNR_WO, wtRatio);
    push_out(framePack, NSImgStream::IMG_PORT_TNRSO, hwOut.mTNR_SO);
    push_out(framePack, NSImgStream::IMG_PORT_IMG2O, hwOut.mIMG2O, img2oRatio);
    push_out(framePack, NSImgStream::IMG_PORT_IMG3O, hwOut.mIMG3O);
    push_out(framePack, NSImgStream::IMG_PORT_IMG4O, hwOut.mIMG4O);
    push_out(framePack, NSImgStream::IMG_PORT_CSMCSO, hwOut.mCSMCSO);
    push_out(framePack, NSImgStream::IMG_PORT_WDMAO, hwOut.mWDMAO);
    push_out(framePack, NSImgStream::IMG_PORT_WROTO, hwOut.mWROTO);
    push_out(framePack, NSImgStream::IMG_PORT_CNRO, hwOut.mCNRO);
    push_out(framePack, NSImgStream::IMG_PORT_BOKMO, hwOut.mBOKMO);
    push_dsIndex(frame, peu.mType, peu.mDSInfo);
    push_img2oBufType(frame, peu);
    push_pqPortInfo(frame);
    push_tccsoPortInfo(framePack, NSImgStream::IMG_PORT_WDMAO, hwOut.mWDMAO);
    push_tccsoPortInfo(framePack, NSImgStream::IMG_PORT_WROTO, hwOut.mWROTO);
  } else if (peu.mType == PEU_Type::HW_DS) {
    for (const TRPort& t : gTrPorts) {
      if (t.mType == peu.mHwInfo.mTRInfo.mType) {
        push_in(framePack, t.mIMGI, hwIn.mIMGI);
        push_out(framePack, t.mYUV1O, hwOut.mTR_YUV1O,
                 toResizeRatio(hwOut.mTR_YUV1O_Ratio));
        push_out(framePack, t.mYUV2O, hwOut.mTR_YUV2O,
                 toResizeRatio(hwOut.mTR_YUV2O_Ratio));
        push_out(framePack, t.mYUV3O, hwOut.mTR_YUV3O,
                 toResizeRatio(hwOut.mTR_YUV3O_Ratio));
        push_out(framePack, t.mYUV4O, hwOut.mTR_YUV4O,
                 toResizeRatio(hwOut.mTR_YUV4O_Ratio));
        push_out(framePack, t.mYUV5O, hwOut.mTR_YUV5O,
                 toResizeRatio(hwOut.mTR_YUV5O_Ratio));
        push_out(framePack, t.mTIMGO, hwOut.mTR_TIMGO);
        push_out(framePack, t.mSTATO, hwOut.mTR_STT);
        push_out(framePack, NSImgStream::IMG_PORT_IMG3O, hwOut.mIMG3O);
        push_out(framePack, NSImgStream::IMG_PORT_WROTO, hwOut.mWROTO);
      }
    }
    auto meoPort = (peu.mHwInfo.mTRInfo.mType == MCNR::TRType::TR) ?
                    NSImgStream::IMG_PORT_TMEO : NSImgStream::IMG_PORT_LTMEO;
    push_out(framePack, meoPort, hwOut.mTR_MEO);
  } else if (peu.mType == PEU_Type::HW_ME) {
    fillFrameParams_ME(setting, peu, framePack);
    if (peu.mStage == HW_ME_1PASS_MODE_3
        /*|| peu.mStage == HW_ME_BATCH_MODE_3*/) {
      result.mUseICGyroBuf = readICGyroHMGFEn(setting, peu);
    }
  } else if (peu.mType == PEU_Type::HW_PQDIP) {
    push_in(framePack, NSImgStream::IMG_PORT_PIMGI, hwIn.mIMGI);
    push_out(framePack, NSImgStream::IMG_PORT_WDMAO, hwOut.mWDMAO);
    push_out(framePack, NSImgStream::IMG_PORT_WROTO, hwOut.mWROTO);
    push_pqPortInfo(frame);
    push_tccsoPortInfo(framePack, NSImgStream::IMG_PORT_WDMAO, hwOut.mWDMAO);
    push_tccsoPortInfo(framePack, NSImgStream::IMG_PORT_WROTO, hwOut.mWROTO);
  }

  if (hwIn.mWPEI) {
    NSImgStream::COST_LEVEL costLevel = NSImgStream::COST_LEVEL_ORI;
    if (peu.mStage == PEU_Stage::HW_WPE_NRX_F1 &&
        staticPass->mUseNRXCost && hwIn.mVECI_Cost) {
      if (staticPass->mCostInfo.mUseHWCost && hwIn.mME_FST_Cost) {
        getMEFstCost(hwIn.mME_FST_Cost.get(), staticPass->mCostInfo, costLevel);
      } else {
        runCostFunc(peu.mHWIn.mVECI.get(), staticPass->mCostInfo, costLevel);
      }
      result.mCostLevel = costLevel;

      if (staticPass->mCostInfo.mNeedFillMeta) {
        IMetadata::IEntry costInfo(MTK_POSTPROC_MCNR_COST_INFO);
        costInfo.push_back(result.mCostLevel, Type2Type<MINT32>());
        costInfo.push_back(result.mPrevCostLevel, Type2Type<MINT32>());
        costInfo.push_back((result.mCostLevel != result.mPrevCostLevel),
                          Type2Type<MINT32>());
        auto err = hwOut.mHalOutMeta.get()->update(
                                        MTK_POSTPROC_MCNR_COST_INFO, costInfo);
        if (!err)
          MY_LOGI("set MTK_POSTPROC_MCNR_COST_INFO, curr: %d, prev: %d",
                  result.mCostLevel, result.mPrevCostLevel);
      }

      result.mUseVeciCostDS = needSmallMmap(costLevel);
      result.mUseVeciCostZero = needZeroMmap(costLevel);
      result.mPrevCostLevel = costLevel;
    }
    bool useCropROI = peu.hasAttr(PEU::Attr::WPEI_USE_CROP_VIPI);
    push_in(framePack, NSImgStream::IMG_PORT_WPE_WPEI, hwIn.mWPEI);
    push_in(framePack, NSImgStream::IMG_PORT_WPE_VECI,
            getVECI_Cost(peu, setting, costLevel),
            NSImgStream::IMG_RESIZE_ANYRATIO, false, false);
    push_out(framePack, NSImgStream::IMG_PORT_WPE_WPEO, hwOut.mWPEO);
    push_out(framePack, NSImgStream::IMG_PORT_WPE_MSKO, hwOut.mWPE_MASKO);
    push_wpeInfo(frame, NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO, peu,
                 hwIn.mIS_VECI_MMAP, useCropROI,
                 toWPESize(hwOut.mWPEO.get(), peu.mRealInSize));
    push_wpeCostInfo(frame, costLevel);
    if (useCropROI) {
      push_pimg4oCrop(frame, hwIn.mVIPICrop, peu.mDSInfo.mWTRatio,
                      peu.mDSInfo.mFnSize);
    }
  }
  if (hwIn.mWPEI_TNR) {
    NSImgStream::COST_LEVEL costLevel = NSImgStream::COST_LEVEL_ORI;
    if (staticPass->mCostInfo.mNeedCost) {
      if (staticPass->mCostInfo.mUseHWCost && hwIn.mME_FST_Cost) {
        getMEFstCost(hwIn.mME_FST_Cost.get(), staticPass->mCostInfo,
                     costLevel);
      } else {
        runCostFunc(peu.mHWIn.mVECI_TNR.get(), staticPass->mCostInfo,
                    costLevel);
      }
      result.mCostLevel = costLevel;

      if (staticPass->mCostInfo.mNeedFillMeta) {
        MY_LOGI("mNeedFillMeta = 1");
        IMetadata::IEntry costInfo(MTK_POSTPROC_MCNR_COST_INFO);
        costInfo.push_back(result.mCostLevel, Type2Type<MINT32>());
        costInfo.push_back(result.mPrevCostLevel, Type2Type<MINT32>());
        costInfo.push_back((result.mCostLevel != result.mPrevCostLevel),
                          Type2Type<MINT32>());
        auto err = hwOut.mHalOutMeta.get()->update(
                                        MTK_POSTPROC_MCNR_COST_INFO, costInfo);
        if (!err)
          MY_LOGI("set MTK_POSTPROC_MCNR_COST_INFO, curr: %d, prev: %d",
                  result.mCostLevel, result.mPrevCostLevel);
      }

      result.mUseVeciTnrCostDS = needSmallMmap(costLevel);
      result.mUseVeciTnrCostZero = needZeroMmap(costLevel);
      result.mPrevCostLevel = costLevel;
    }
    bool useCropROI = peu.hasAttr(PEU::Attr::WPETI_USE_CROP_VIPI);
    push_in(framePack, NSImgStream::IMG_PORT_WPE_TNR_WPEI, hwIn.mWPEI_TNR);
    push_in(framePack, NSImgStream::IMG_PORT_WPE_TNR_VECI,
            getVECI_TNR(peu, setting, costLevel),
            NSImgStream::IMG_RESIZE_ANYRATIO, false, false);
    push_out(framePack, NSImgStream::IMG_PORT_WPE_TNR_WPEO, hwOut.mWPEO_TNR);
    push_out(framePack, NSImgStream::IMG_PORT_WPE_TNR_MSKO,
             hwOut.mWPE_MASKO_TNR);
    push_wpeInfo(frame, NSImgStream::IMG_EXTRA_PARAM_ID_WPE_TNR_INFO, peu,
                 hwIn.mIS_VECI_TNR_MMAP, useCropROI,
                 toWPESize(hwOut.mWPEO_TNR.get(), peu.mRealInSize));
    push_wpeCostInfo(frame, costLevel);
    if (useCropROI) {
      push_pimg4oCrop(frame, hwIn.mVIPICrop, peu.mDSInfo.mWTRatio,
                      peu.mDSInfo.mFnSize);
    }
  }


  if (peu.hasAttr(PEU::Attr::USE_APL)) {
    push_enableAPLInfo(frame);
  }

  if (peu.hasAttr(PEU::Attr::USE_MV_INFO)) {
    push_mvInfo(frame, setting);
  }

  if (hwOut.mNotify) {
    frame.mpCookie = new Cookie(hwOut.mNotify, setting.mPassData->mLog);
    frame.mpfnCallback = ImgStreamEarlyCB;
  }

  // TODO(P2G) need use imgi to get?
  if (setting.mTimestampCode > 0) {
    MINT64 timestamp = getTimestamp(hwIn.mIMGI.get(), setting);
    updateTimestamp(hwOut.mIMG2O.get(), timestamp);
    updateTimestamp(hwOut.mIMG3O.get(), timestamp);
    updateTimestamp(hwOut.mIMG4O.get(), timestamp);
    updateTimestamp(hwOut.mWDMAO.get(), timestamp);
    updateTimestamp(hwOut.mWROTO.get(), timestamp);
  }

  MINT32 bayerOrder =
      static_cast<MINT32>(staticPass->mSensorFmtOrder);
  updateBayerOrder(hwIn.mIMGI.get(), bayerOrder);
  updateBayerOrder(hwIn.mWPEI.get(), bayerOrder);
  updateBayerOrder(hwOut.mTR_TIMGO.get(), bayerOrder);
  updateBayerOrder(hwOut.mWPEO.get(), bayerOrder);

  TRACE_FUNC_EXIT();
}

static void updateFPCacheToken(std::vector<TokenInfo>& tokenMappingInfos) {
  for (auto& info : tokenMappingInfos) {
    MUINT32& token = *(info.mpFpToken);
    const LazyHwFence& fence = *(info.mpFence);
    token = fence->getToken();
  }
}

static void updateFPCacheBuffer(const PEU& peu,
                                std::vector<BufferInfo>& bufferMappingInfos) {
  for (auto& info : bufferMappingInfos) {
    LazyImg& img = *(info.mpImg);
    std::shared_ptr<mcam::IImageBuffer>& fp_Img = *(info.mpFpBuffer);
    if (info.mbNeedSyncCache) {
      syncCache(img, mcam::eCACHECTRL_FLUSH);
    }
    if (img) {
      mcam::IImageBuffer* buf = NULL;
      img->acquire();
      buf = img->getBufferPtr();
      fp_Img = buf ? buf->getPtr() : NULL;
    } else {
      MY_LOGF("input img must be valid for skip flow"
              "(Stage : %s, port : %s, bp addr : @%p)",
              toName(peu.mStage), toName(info.mPortIdx),
              info.mpImg);
    }
  }
}

static void updateFPTccsoCacheBuffer(const PEU& peu,
                                 std::vector<BufferInfo>& bufferMappingInfos) {
  for (auto& info : bufferMappingInfos) {
    LazyImg& img = *(info.mpImg);
    std::shared_ptr<mcam::IImageBuffer>& fp_Img = *(info.mpFpBuffer);
    if (img) {
    PPUtil::PPIO ppio;
    img->acquire();
    ppio = img->toPPIO();
      if (!ppio.mBuffer) {
        MY_LOGE("(%p) missing mBuffer", img.get());
      } else {
        auto tccso = ppio.getTccso();
        if (tccso) {
          auto buf = tccso->getTccsoImgPtr();
          fp_Img = buf ? buf->getPtr() : NULL;
        }
      }
    } else {
      MY_LOGF("tccso img must be valid for skip flow"
              "(Stage : %s, port : %s, bp addr : @%p)",
              toName(peu.mStage), toName(info.mPortIdx),
              info.mpImg);
    }
  }
}

void updateMEBuf(FrameParams& frame,
                 UtilResult& result,
                 const PEU& peu,
                 const FrameSetting& setting) {
  bool& useICGyroBuf = result.mUseICGyroBuf;
  useICGyroBuf = readICGyroHMGFEn(setting, peu);
  const BPDstImg& MM_MIL = useICGyroBuf ? peu.mHWIn.mICGYRO_MIL :
                                          peu.mHWIn.mME_MIL;
  const BPDstImg& MM_FST = useICGyroBuf ? peu.mHWIn.mICGYRO_MM_FST :
                                          peu.mHWIn.mMM_FST;

  if (useICGyroBuf) {
    syncCache(MM_MIL.get(), mcam::eCACHECTRL_FLUSH);
    syncCache(MM_FST.get(), mcam::eCACHECTRL_FLUSH);
  }

  update_in(frame, NSImgStream::IMG_PORT_ME_MEMILI, MM_MIL);
  update_in(frame, NSImgStream::IMG_PORT_ME_MMG_FSTI, MM_FST);
}

void updateFrameParams(UtilResult& result, const FrameSetting& setting,
                       const PEU& peu, MappingInfo_FP& mapping_info) {
    TRACE_FUNC_ENTER();
    auto& frame = *(mapping_info.mParam);

    auto& hwIn = peu.mHWIn;
    auto& hwOut = peu.mHWOut;
    auto& staticPass = setting.mPassData->mStaticPassValue;

    bool isOdt = ReadbackUtil::tryReadback(setting, peu);
    hackMmapIn(peu);
    frame.mTimestamp = setting.mPassData->mTimestamp;
    frame.mNddData = setting.mPassData->mNDDData;
    frame.mNddData.stage = static_cast<int>(StageUtil::toISPStage(peu.mStage,
                                                                  peu.mHwInfo));
    if (peu.mDSInfo.mValid) frame.mNddData.layer = peu.mDSInfo.mIndex;

    updateFPCacheToken(mapping_info.mTokenInfos);
    updateFPCacheBuffer(peu, mapping_info.mBufferInfos);
    updateFPTccsoCacheBuffer(peu, mapping_info.mTccsoBufferInfos);
    frame.mCtrlMeta = setting.mPassData->mCtrlMetaUtil ?
        setting.mPassData->mCtrlMetaUtil->getCtrl(
          setting.mIsCtrlCache, StageUtil::isBS(peu.mStage),
          setting.mSensorID.u32(),
          needWpeEisCost(*setting.mPassData, peu.mStage)) :
        nullptr;

    if (peu.mType == PEU_Type::HW_ME) {
      if (peu.mStage == HW_ME_1PASS_MODE_3) {
        updateMEBuf(frame, result, peu, setting);
      }
    }

    if (hwIn.mWPEI) {
      NSImgStream::COST_LEVEL costLevel = NSImgStream::COST_LEVEL_ORI;
      if (peu.mStage == PEU_Stage::HW_WPE_NRX_F1 &&
        staticPass->mUseNRXCost && hwIn.mVECI_Cost) {
        if (staticPass->mCostInfo.mUseHWCost && hwIn.mME_FST_Cost) {
          getMEFstCost(hwIn.mME_FST_Cost.get(), staticPass->mCostInfo,
                       costLevel);
        } else {
          runCostFunc(peu.mHWIn.mVECI.get(), staticPass->mCostInfo, costLevel);
        }
        result.mCostLevel = costLevel;

        if (staticPass->mCostInfo.mNeedFillMeta) {
          IMetadata::IEntry costInfo(MTK_POSTPROC_MCNR_COST_INFO);
          costInfo.push_back(result.mCostLevel, Type2Type<MINT32>());
          costInfo.push_back(result.mPrevCostLevel, Type2Type<MINT32>());
          costInfo.push_back((result.mCostLevel != result.mPrevCostLevel),
                            Type2Type<MINT32>());
          auto err = hwOut.mHalOutMeta.get()->update(
                                        MTK_POSTPROC_MCNR_COST_INFO, costInfo);
          if (!err)
            MY_LOGI("set MTK_POSTPROC_MCNR_COST_INFO, curr: %d, prev: %d",
                    result.mCostLevel, result.mPrevCostLevel);
        }

        result.mUseVeciCostDS = needSmallMmap(costLevel);
        result.mUseVeciCostZero = needZeroMmap(costLevel);
        result.mPrevCostLevel = costLevel;
      }
      update_in(frame, NSImgStream::IMG_PORT_WPE_VECI,
                getVECI_Cost(peu, setting, costLevel));
      update_wpeCostInfo(frame, costLevel);
    }

    if (hwIn.mWPEI_TNR) {
      NSImgStream::COST_LEVEL costLevel = NSImgStream::COST_LEVEL_ORI;
      if (staticPass->mCostInfo.mNeedCost) {
        if (staticPass->mCostInfo.mUseHWCost && hwIn.mME_FST_Cost) {
          getMEFstCost(hwIn.mME_FST_Cost.get(), staticPass->mCostInfo,
                      costLevel);
        } else {
          runCostFunc(peu.mHWIn.mVECI_TNR.get(), staticPass->mCostInfo,
                      costLevel);
        }
        result.mCostLevel = costLevel;

        if (staticPass->mCostInfo.mNeedFillMeta) {
          MY_LOGI("mNeedFillMeta = 1");
          IMetadata::IEntry costInfo(MTK_POSTPROC_MCNR_COST_INFO);
          costInfo.push_back(result.mCostLevel, Type2Type<MINT32>());
          costInfo.push_back(result.mPrevCostLevel, Type2Type<MINT32>());
          costInfo.push_back((result.mCostLevel != result.mPrevCostLevel),
                            Type2Type<MINT32>());
          auto err = hwOut.mHalOutMeta.get()->update(
                                        MTK_POSTPROC_MCNR_COST_INFO, costInfo);
          if (!err)
            MY_LOGI("set MTK_POSTPROC_MCNR_COST_INFO, curr: %d, prev: %d",
                    result.mCostLevel, result.mPrevCostLevel);
        }

        result.mUseVeciTnrCostDS = needSmallMmap(costLevel);
        result.mUseVeciTnrCostZero = needZeroMmap(costLevel);
        result.mPrevCostLevel = costLevel;
      }
      update_in(frame, NSImgStream::IMG_PORT_WPE_TNR_VECI,
                getVECI_TNR(peu, setting, costLevel));
      update_wpeCostInfo(frame, costLevel);
    }

    if (hwOut.mNotify) {
      frame.mpCookie = new Cookie(hwOut.mNotify, setting.mPassData->mLog);
    }

    // TODO(P2G) need use imgi to get?
    if (setting.mTimestampCode > 0) {
      MINT64 timestamp = getTimestamp(hwIn.mIMGI.get(), setting);
      updateTimestamp(hwOut.mIMG2O.get(), timestamp);
      updateTimestamp(hwOut.mIMG3O.get(), timestamp);
      updateTimestamp(hwOut.mIMG4O.get(), timestamp);
      updateTimestamp(hwOut.mWDMAO.get(), timestamp);
      updateTimestamp(hwOut.mWROTO.get(), timestamp);
    }

    TRACE_FUNC_EXIT();
}

ImgParamsSP fillP2HW(UtilResult& result,
                     const FrameSetting& setting,
                     const std::list<PEU*>& p2hw) {
  TRACE_FUNC_ENTER();
  // we don't need to use std::shared_ptr to wrap ImgParams if
  // cluster hold the lifetime.
  ImgParamsSP& params = setting.mCluster->acquireImgParamsSP(*p2hw.front());
  MappingInfos_FP& mappingInfos =
    setting.mCluster->acquireMappingInfos_FP(*p2hw.front());
  // auto params = std::make_shared<NSImgStream::ImgParams>();
  params->mFps = setting.mPassData->mFPS;
  params->mRequestNo = setting.mPassData->mLog.getLogMWRequestID();
  params->mFrameNo = setting.mPassData->mLog.getLogMWFrameID();
  params->mSyncID = setting.mPassData->mSyncID;
  params->mNumBatchRun = setting.mNumBatchRun;
  MY_LOGF_IF(!setting.mPassData, "missing frame pass data");
  params->mvFrameParams.reserve(p2hw.size());
  mappingInfos.mvMappingInfos.reserve(p2hw.size());
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_P2G_P2GMGR,
                            "Acquire Buffer timeout", 3000, 3000,
                            "P2HWUtil");
  int idx = 0;
  for (const PEU* peu : p2hw) {
    if (setting.mIsRepeating) {
      updateFrameParams(result, setting, *peu,
                        mappingInfos.mvMappingInfos.at(idx++));
    } else {
      params->mvFrameParams.emplace_back();
      mappingInfos.mvMappingInfos.emplace_back();
      toFrameParams(params->mvFrameParams.back(), result, setting, *peu,
                    mappingInfos.mvMappingInfos.back());
    }
  }
  TRACE_FUNC_EXIT();
  return params;
}

ImgParamsSP fillP2HW(UtilResult& result,
                     const FrameSetting& setting, const PEU& p2hw) {
  TRACE_FUNC_ENTER();
  ImgParamsSP& params = setting.mCluster->acquireImgParamsSP(p2hw);
  MappingInfos_FP& mappingInfos =
    setting.mCluster->acquireMappingInfos_FP(p2hw);
  // auto params = std::make_shared<NSImgStream::ImgParams>();
  params->mSyncID = setting.mPassData->mSyncID;
  MY_LOGF_IF(!setting.mPassData, "missing frame pass data");
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_P2G_P2GMGR,
                            "Acquire Buffer timeout", 3000, 3000,
                            "P2HWUtil");
  params->mvFrameParams.emplace_back();
  mappingInfos.mvMappingInfos.emplace_back();
  toFrameParams(params->mvFrameParams.back(), result, setting, p2hw,
                mappingInfos.mvMappingInfos.back());
  TRACE_FUNC_EXIT();
  return params;
}

LazySync makeNDDFunc(const P2G::DumpPath& dumpPath, const unsigned reqNum) {
  TRACE_FUNC_ENTER();
  std::function<void()> fn_dump =
    [dumpPath]() {
      dumpPath.runDump();
    };

  TRACE_FUNC_EXIT();
  return P2G::GSyncCall::make("NDD", reqNum, fn_dump);
}
}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
