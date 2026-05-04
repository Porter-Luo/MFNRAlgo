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
#define LOG_TAG "imgstream-ModuleFunc"

#include "ModuleFunc.h"
#include <ctrl_meta.h>
#include <mtk_img_metabuf.h>
#include <memory>

#include "ImgS-MyLogs.h"

DECLARE_LOG_VARIABLES(imgstream-ModuleFunc);
#define LOG_VRB(...) MY_LOGI4(__VA_ARGS__)
#define LOG_DBG(...) MY_LOGI3(__VA_ARGS__)
#define LOG_INF(...) IMGS_LOGK(__VA_ARGS__)
#define LOG_WRN(...) IMGS_LOGW(__VA_ARGS__)
#define LOG_ERR(...) IMGS_LOGE(__VA_ARGS__)


namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 * Forward Declaration
 ******************************************************************************/

// TRAW Only
TRAW_SCENARIO_TAG TRAWScenarioMapping(IMG_SCENARIO_PATH ImgScen);
TRAW_HW_ID TRAWHWIDMapping(const FrameParams& FrameParams);

bool TRAWTIMGODumpMapping(const unsigned int OutSel,
                          TRAW_CRP_DUMP_SELECT* CrpDumpSel);

bool TRAWTIMGISelMapping(const unsigned int InSel,
                         TrawPrcRawTypeSelect* PrcRawTypeSel);

// DIP Only
EStreamTag DIPScenarioMapping(IMG_SCENARIO_PATH ImgScen);

// PQ-DIP Only
IMG_PROFILE_ENUM ColorSpaceMapping(mcam::Dataspace ImgColorSpace);

// APU-LTRAW Only
MUINT32 ApuFmtMappingToV4L2Fmt(NSCam::NSApuDcUtil::ImgFmt ApuFmt,
                               NSCam::NSApuDcUtil::BayerOrder ColorArrangement);


bool
handleCtrlMeta_PortSelP(
    struct ctrl_meta_t* pCtrlMeta,
    const FrameParams& pFrmParam) {
  // Handle PortSelP Part
  for (auto const& PortSelP : pFrmParam.mPortSel) {
    switch (PortSelP.first) {
      case IMG_PORT_TIMGO:
        NSCam::NSImgStream::TRAWTIMGODumpMapping(
            PortSelP.second, &pCtrlMeta->traw_mdata.CrpDumpSel);
        break;
      case IMG_PORT_TIMGI:
        NSCam::NSImgStream::TRAWTIMGISelMapping(
            PortSelP.second, &pCtrlMeta->traw_mdata.PrcRawType);
        break;
      default:
        LOG_WRN("No Support Port Id :%d Selection", PortSelP.first);
        break;
    }
    // PortSelP.
  }
  return true;
}

bool
handleCtrlMeta_ExtraParam(
    WPE_MODE& wpemode,
    uint32_t& CostLevel,
    struct ctrl_meta_t* pCtrlMeta,
    const FrameParams& pFrmParam,
    RequestInfo* pReqInfo) {
  const auto& pParams = pReqInfo->pParams;
  // Handle mvExtraParam Part
  for (auto const& ExtP : pFrmParam.mvExtraParam) {
    struct wpe_ctrl* wpeCtl = NULL;
    switch (ExtP.mID) {
      case IMG_EXTRA_PARAM_ID_MVFRAME_INFO:
        memcpy(&pCtrlMeta->common.mvinfo, &ExtP.mData, sizeof(mvframeinfo_t));
        break;

      case IMG_EXTRA_PARAM_ID_ME_INFO:
        memcpy(&pCtrlMeta->me_meta.me_setting, &ExtP.mData,
               sizeof(me_ctrl_setting));
        pCtrlMeta->me_meta.BATCH_NUM = pParams->mNumBatchRun;
        break;
      case IMG_EXTRA_PARAM_ID_WPE_INFO:
        wpemode = ExtP.mData.mWPEInfo.wpe_mode;
        switch (ExtP.mData.mWPEInfo.wpe_mode) {
          case EWPE_HW_TNR:
            wpeCtl = &(pCtrlMeta->wpe_mdata[HW_WPE_TNR]);
            break;
          case EWPE_HW_LITE:
            wpeCtl = &(pCtrlMeta->wpe_mdata[HW_WPE_LITE]);
            break;
          default:
            wpeCtl = &(pCtrlMeta->wpe_mdata[HW_WPE_EIS]);
            break;
        }
        memcpy(wpeCtl, &ExtP.mData, sizeof(WPEInfo));
        break;
      case IMG_EXTRA_PARAM_ID_WPE_TNR_INFO:
        wpeCtl = &(pCtrlMeta->wpe_mdata[HW_WPE_TNR]);
        memcpy(wpeCtl, &ExtP.mData, sizeof(WPEInfo));
        break;
      case IMG_EXTRA_PARAM_ID_COST_LEVEL_INFO:
        CostLevel = ExtP.mData.mCostLevel.costlevel;
        break;
      case IMG_EXTRA_PARAM_ID_FE_INFO:
        memcpy(&pCtrlMeta->traw_mdata.FEInfo, &ExtP.mData, sizeof(FEInfo));
        break;
      case IMG_EXTRA_PARAM_ID_SRZ_INFO:
        if (IMG_SRZ_ID_FESRZ == ExtP.mData.mSRZInfo.srzId) {
          memcpy(&pCtrlMeta->traw_mdata.FESrz, &ExtP.mData, sizeof(SRZInfo));
        } else if (IMG_SRZ_ID_CNRSRZ == ExtP.mData.mSRZInfo.srzId) {
          memcpy(&pCtrlMeta->dip_mdata.bokeh_rz, &ExtP.mData, sizeof(SRZInfo));
        }
        break;
      case IMG_EXTRA_PARAM_ID_APL_INFO:
        pCtrlMeta->traw_mdata.ResizerInfo.DRZH2NT2_APL_EN = 0x1;
        break;
      case IMG_EXTRA_PARAM_ID_FM_INFO:
        memcpy(&pCtrlMeta->dip_mdata.fm_info, &ExtP.mData, sizeof(FMInfo));
        break;
      case IMG_EXTRA_PARAM_ID_DIP_MULTISCALE_INFO:
        memcpy(&pCtrlMeta->dip_mdata.multiscale_info, &ExtP.mData,
               sizeof(MultiScaleInfo));
        break;
      case IMG_EXTRA_PARAM_ID_DIP_MUTLIFRAME_INFO:
        memcpy(&pCtrlMeta->dip_mdata.multiframe_info, &ExtP.mData,
               sizeof(MultiFrameInfo));
        break;
      case IMG_EXTRA_PARAM_ID_P_IMG4O_CROP_INFO:
        pCtrlMeta->dip_mdata.is_p_img4o_crop_info_exist = MTRUE;
        memcpy(&pCtrlMeta->common.img4o_crp, &ExtP.mData,
               sizeof(PImg4oCropInfo));
        break;
      case IMG_EXTRA_PARAM_ID_PQ_PORT_INFO:
        memcpy(&pCtrlMeta->pqdip_mdata.pqidxinfo, &ExtP.mData,
               sizeof(PQPortInfo));
        break;
      case IMG_EXTRA_PARAM_ID_LTM_INFO:
        memcpy(&pCtrlMeta->traw_mdata.LTMInfo, &ExtP.mData,
               sizeof(LTMInfo));
        break;
      case IMG_EXTRA_PARAM_ID_ADL_DBG_INFO:
        pCtrlMeta->traw_mdata.ADLInfo.ADL_DBG_SEL = 0x1;
        break;
      case IMG_EXTRA_PARAM_ID_DIP_IMG2O_BUF_TYPE:
        memcpy(&pCtrlMeta->dip_mdata.img2o_buf_type, &ExtP.mData,
               sizeof(PImg2oBufType));
        break;
      default:
        break;
    }
  }
  return true;
}

bool
handleCtrlMeta_traw(
    struct ctrl_meta_t* pCtrlMeta,
    const FrameParams& pFrmParam) {
  // Handle TRAW Part
  if ((pCtrlMeta->dl_table[HW_TRAW].on) ||
      (pCtrlMeta->dl_table[HW_LTRAW].on) ||
      (pCtrlMeta->dl_table[HW_XTRAW].on)) {
    pCtrlMeta->traw_mdata.StreamTag = NSCam::NSImgStream::TRAWScenarioMapping(
        (NSCam::NSImgStream::IMG_SCENARIO_PATH)pFrmParam.mScenPath);
    pCtrlMeta->traw_mdata.HWID = NSCam::NSImgStream::TRAWHWIDMapping(pFrmParam);
  }
  return true;
}

bool
handleCtrlMeta_dip(
    uint32_t CostLevel,
    struct ctrl_meta_t* pCtrlMeta,
    const FrameParams& pFrmParam) {
  // Handle Dip Part
  if (pCtrlMeta->dl_table[HW_DIP].on) {
    pCtrlMeta->dip_mdata.streamtag = NSCam::NSImgStream::DIPScenarioMapping(
        (NSCam::NSImgStream::IMG_SCENARIO_PATH)pFrmParam.mScenPath);
  }

  if (pCtrlMeta->dl_table[HW_DIP].on &&
      pCtrlMeta->dl_table[HW_WPE_TNR].on) {
    pCtrlMeta->dip_mdata.costlevel =
        (CostLevel < COST_LEVEL_MAX) ? CostLevel : COST_LEVEL_MAX;
  } else {
    pCtrlMeta->dip_mdata.costlevel = COST_LEVEL_ORI;
  }
  return true;
}

bool
handleCtrlMeta_pqdip(
    struct ctrl_meta_t* pCtrlMeta,
    const FrameParams& pFrmParam) {
  IMG_PORT PortIdx;
  // Handle PQ-DIP
  if ((pCtrlMeta->dl_table[HW_PQDIP_A].on) ||
      (pCtrlMeta->dl_table[HW_PQDIP_B].on)) {
    if (pCtrlMeta->dl_table[HW_WPE_EIS].on) {
      for (auto const& in : pFrmParam.mvIn) {
        PortIdx = (IMG_PORT)in.mPortIdx;
        switch (PortIdx) {
          case NSCam::NSImgStream::IMG_PORT_WPE_WPEI:
            pCtrlMeta->pqdip_mdata.inProfile =
                NSCam::NSImgStream::ColorSpaceMapping(
                    (mcam::Dataspace)in.mBuffer->getColorSpace());
            break;
          default:
            break;
        }
      }
    } else if (pCtrlMeta->dl_table[HW_WPE_TNR].on) {
      for (auto const& in : pFrmParam.mvIn) {
        PortIdx = (IMG_PORT)in.mPortIdx;
        switch (PortIdx) {
          case NSCam::NSImgStream::IMG_PORT_WPE_TNR_WPEI:
            pCtrlMeta->pqdip_mdata.inProfile =
                NSCam::NSImgStream::ColorSpaceMapping(
                    (mcam::Dataspace)in.mBuffer->getColorSpace());
            break;
          default:
            break;
        }
      }
    } else if (pCtrlMeta->dl_table[HW_TRAW].on) {
      for (auto const& in : pFrmParam.mvIn) {
        PortIdx = (IMG_PORT)in.mPortIdx;
        switch (PortIdx) {
          case NSCam::NSImgStream::IMG_PORT_TIMGI:
            pCtrlMeta->pqdip_mdata.inProfile =
                NSCam::NSImgStream::ColorSpaceMapping(
                    (mcam::Dataspace)in.mBuffer->getColorSpace());
            break;
          default:
            break;
        }
      }
    } else if (pCtrlMeta->dl_table[HW_DIP].on) {
      for (auto const& in : pFrmParam.mvIn) {
        PortIdx = (IMG_PORT)in.mPortIdx;
        switch (PortIdx) {
          case NSCam::NSImgStream::IMG_PORT_IMGI:
            pCtrlMeta->pqdip_mdata.inProfile =
                NSCam::NSImgStream::ColorSpaceMapping(
                    (mcam::Dataspace)in.mBuffer->getColorSpace());
            break;
          default:
            break;
        }
      }
    } else {
      for (auto const& in : pFrmParam.mvIn) {
        PortIdx = (IMG_PORT)in.mPortIdx;
        switch (PortIdx) {
          case NSCam::NSImgStream::IMG_PORT_PIMGI:
            pCtrlMeta->pqdip_mdata.inProfile =
                NSCam::NSImgStream::ColorSpaceMapping(
                    (mcam::Dataspace)in.mBuffer->getColorSpace());
            break;
          default:
            break;
        }
      }
    }

    for (auto const& out : pFrmParam.mvOut) {
      PortIdx = (IMG_PORT)out.mPortIdx;
      switch (PortIdx) {
        case NSCam::NSImgStream::IMG_PORT_WDMAO:
          pCtrlMeta->pqdip_mdata.outProfile_a =
              NSCam::NSImgStream::ColorSpaceMapping(
                  (mcam::Dataspace)out.mBuffer->getColorSpace());
          break;
        case NSCam::NSImgStream::IMG_PORT_WROTO:
          pCtrlMeta->pqdip_mdata.outProfile_b =
              NSCam::NSImgStream::ColorSpaceMapping(
                  (mcam::Dataspace)out.mBuffer->getColorSpace());
          break;
        default:
          break;
      }
    }
  }
  return true;
}

bool
handleCtrlMeta_apu(
    struct ctrl_meta_t* pCtrlMeta,
    NSCam::NSApuDcUtil::AlgoInfo* pApuAlgoInf) {
  // Handle APU-LTRAW Info
  if (pApuAlgoInf != NULL) {
    pCtrlMeta->adl_meta.apu_tile_wdith = pApuAlgoInf->tile_width;
    pCtrlMeta->adl_meta.dram_base = pApuAlgoInf->dram_addr;
    pCtrlMeta->adl_meta.slb_channel[0].slb_ping_offset =
        pApuAlgoInf->share_buffer_offset[0];
    pCtrlMeta->adl_meta.slb_channel[0].slb_pong_offset =
        pApuAlgoInf->share_buffer_offset[1];
    pCtrlMeta->adl_meta.slb_channel[0].slb_stride = pApuAlgoInf->tile_stride;
    pCtrlMeta->adl_meta.slb_channel[0].slb_line_count =
        pApuAlgoInf->tile_height;
  }
  return true;
}

bool HandleCtrlMeta(const HandleCtrlMetaParams& args) {
  auto pCtrlMeta = reinterpret_cast<struct ctrl_meta_t*>(args.pCtrlMeta);
  auto pReqInfo = args.pReqInfo;
  WPE_MODE wpemode = EWPE_HW_DEFAULT;
  uint32_t CostLevel = COST_LEVEL_ORI;

  bool ret = true;
  ret = ret && handleCtrlMeta_PortSelP(pCtrlMeta, args.frameParams);
  ret = ret && handleCtrlMeta_ExtraParam(
                  wpemode, CostLevel,
                  pCtrlMeta, args.frameParams, pReqInfo);
  ret = ret && handleCtrlMeta_traw(pCtrlMeta, args.frameParams);
  ret = ret && handleCtrlMeta_dip(CostLevel, pCtrlMeta, args.frameParams);
  ret = ret && handleCtrlMeta_pqdip(pCtrlMeta, args.frameParams);
  ret = ret && handleCtrlMeta_apu(pCtrlMeta, args.pApuAlgoInf);

  LOG_DBG("wpemode=%d", wpemode);
  return ret;
}

bool DirectLinkTableUpdate(const UpdateDirectLinkTableParams& args) {
  dltb_t* pdlTable = reinterpret_cast<struct dltb_t*>(args.dl_table);
  const FrameParams& frmParams = args.frameParams;
  NSCam::NSApuDcUtil::AlgoInfo* pApuAlgoInf = args.pApuAlgoInfo;
  int i, j;
  IMG_PORT PortIdx, OutputIdx;
  unsigned int dl_head_fmt = 0x0, dl_head_wd = 0x0, dl_head_ht = 0x0;
  bool traw_tuning_enable = false, dip_tuning_enable = false,
       pq_dip_tuning_enable = false;
  bool tdshp_p1a_enable = false, tdshp_p1b_enable = false;

  MBOOL bFoundHead = MFALSE, bUserDefined = MFALSE;
  MBOOL bWPEOExist = MFALSE, bWPEmode = MFALSE;
  MBOOL bMEExist = MFALSE;
  NSCam::EImageFormat eXTimgiImgFmt = eImgFmt_UNKNOWN;
  if (pdlTable == NULL) {
    LOG_ERR("pdlTable can't be NULL!!\n");
    return false;
  }
  for (auto const& mIn : frmParams.mvIn) {
    PortIdx = (IMG_PORT)mIn.mPortIdx;
    if (mIn.mBuffer == NULL) {
      LOG_ERR("ImageBuffer is NULL in PortIdx(%d) in Input!!\n", PortIdx);
      return false;
    }
    switch (PortIdx) {
      case IMG_PORT_IMGI: {
        if (bFoundHead == MTRUE) {
          LOG_ERR("This frame have two hw input at the same time!!\n");
          return false;
        }
        bFoundHead = MTRUE;
        dl_head_wd = mIn.mBuffer->getImgSize().w;
        dl_head_ht = mIn.mBuffer->getImgSize().h;
        dl_head_fmt = NSCam::NSImgStream::ImgBufFmtMappingToV4L2Fmt(
            (NSCam::EImageFormat)mIn.mBuffer->getImgFormat(),
            mIn.mBuffer->getColorArrangement(), mIn.mBuffer);
        break;
      }
      case IMG_PORT_TIMGI: {
        if (bFoundHead == MTRUE) {
          LOG_ERR("This frame have two hw input at the same time!!\n");
          return false;
        }
        bFoundHead = MTRUE;
        dl_head_wd = mIn.mBuffer->getImgSize().w;
        dl_head_ht = mIn.mBuffer->getImgSize().h;
        dl_head_fmt = NSCam::NSImgStream::ImgBufFmtMappingToV4L2Fmt(
            (NSCam::EImageFormat)mIn.mBuffer->getImgFormat(),
            mIn.mBuffer->getColorArrangement(), mIn.mBuffer);
        break;
      }
      case IMG_PORT_LTIMGI: {
        if (bFoundHead == MTRUE) {
          LOG_ERR("This frame have two hw input at the same time!!\n");
          return false;
        }
        bFoundHead = MTRUE;
        dl_head_wd = mIn.mBuffer->getImgSize().w;
        dl_head_ht = mIn.mBuffer->getImgSize().h;
        dl_head_fmt = NSCam::NSImgStream::ImgBufFmtMappingToV4L2Fmt(
            (NSCam::EImageFormat)mIn.mBuffer->getImgFormat(),
            mIn.mBuffer->getColorArrangement(), mIn.mBuffer);
        break;
      }
      case IMG_PORT_XTIMGI: {
        if (bFoundHead == MTRUE) {
          LOG_ERR("This frame have two hw input at the same time!!\n");
          return false;
        }
        bFoundHead = MTRUE;
        dl_head_wd = mIn.mBuffer->getImgSize().w;
        dl_head_ht = mIn.mBuffer->getImgSize().h;
        eXTimgiImgFmt = (NSCam::EImageFormat)mIn.mBuffer->getImgFormat();
        dl_head_fmt = NSCam::NSImgStream::ImgBufFmtMappingToV4L2Fmt(
            eXTimgiImgFmt, mIn.mBuffer->getColorArrangement(), mIn.mBuffer);
        break;
      }
      case IMG_PORT_PIMGI: {
        if (bFoundHead == MTRUE) {
          LOG_ERR("This frame have two hw input at the same time!!\n");
          return false;
        }
        bFoundHead = MTRUE;
        dl_head_wd = mIn.mBuffer->getImgSize().w;
        dl_head_ht = mIn.mBuffer->getImgSize().h;
        dl_head_fmt = NSCam::NSImgStream::ImgBufFmtMappingToV4L2Fmt(
            (NSCam::EImageFormat)mIn.mBuffer->getImgFormat(),
            mIn.mBuffer->getColorArrangement(), mIn.mBuffer);
        break;
      }
      case IMG_PORT_WPE_WPEI: {
        if (bFoundHead == MTRUE) {
          LOG_ERR("This frame have two hw input at the same time!!\n");
          return false;
        }
        bFoundHead = MTRUE;
        // Check
        for (auto const& mEP : frmParams.mvExtraParam) {
          if (mEP.mID == IMG_EXTRA_PARAM_ID_WPE_INFO) {
            if (!((mEP.mData.mWPEInfo.vgen_out.x_start_point == 0) &&
                  (mEP.mData.mWPEInfo.vgen_out.x_end_point == 0) &&
                  (mEP.mData.mWPEInfo.vgen_out.y_start_point == 0) &&
                  (mEP.mData.mWPEInfo.vgen_out.y_end_point == 0))) {
              dl_head_wd = mEP.mData.mWPEInfo.vgen_out.x_end_point -
                           mEP.mData.mWPEInfo.vgen_out.x_start_point + 1;
              dl_head_ht = mEP.mData.mWPEInfo.vgen_out.y_end_point -
                           mEP.mData.mWPEInfo.vgen_out.y_start_point + 1;
              bUserDefined = MTRUE;
            }
            switch (mEP.mData.mWPEInfo.wpe_mode) {
              case EWPE_HW_TNR:
                pdlTable[HW_WPE_TNR].on = 1;
                break;
              case EWPE_HW_LITE:
                pdlTable[HW_WPE_LITE].on = 1;
                break;
              default:
                pdlTable[HW_WPE_EIS].on = 1;
                break;
            }
            bWPEmode = MTRUE;
            break;
          }
        }
        if (bUserDefined == MFALSE) {
          // Checkout WPEO exist or not ?

          for (auto const& mOut : frmParams.mvOut) {
            OutputIdx = (IMG_PORT)mOut.mPortIdx;
            if (OutputIdx == IMG_PORT_WPE_WPEO) {
              bWPEOExist = MTRUE;
              dl_head_wd = mOut.mBuffer->getImgSize().w;
              dl_head_ht = mOut.mBuffer->getImgSize().h;
              break;
            }
          }
          if (bWPEOExist == MFALSE) {
            dl_head_wd = mIn.mBuffer->getImgSize().w;
            dl_head_ht = mIn.mBuffer->getImgSize().h;
          }
        }
        dl_head_fmt = NSCam::NSImgStream::ImgBufFmtMappingToV4L2Fmt(
            (NSCam::EImageFormat)mIn.mBuffer->getImgFormat(),
            mIn.mBuffer->getColorArrangement(), mIn.mBuffer);
        break;
      }
      case IMG_PORT_ME_L0_IMG0I:
      case IMG_PORT_ME_L0_IMG1I:
      case IMG_PORT_ME_L1_IMG0I:
      case IMG_PORT_ME_L1_IMG1I:
      case IMG_PORT_ME_IMGSTATI:
      case IMG_PORT_ME_L0_RMVI:
      case IMG_PORT_ME_L1_RMVI: {
        bMEExist = MTRUE;
        break;
      }
      default: {
        break;
      }
    }

    switch (PortIdx) {
      case IMG_PORT_TIMGI:
        pdlTable[HW_TRAW].on = 1;
        break;

      case IMG_PORT_IMGSTATO:
        pdlTable[HW_TRAW].on = 1;
        break;

      case IMG_PORT_LIMGSTATO:
        pdlTable[HW_LTRAW].on = 1;
        break;

      case IMG_PORT_LTIMGI:
        pdlTable[HW_LTRAW].on = 1;
        break;

      case IMG_PORT_XTIMGI:
        LOG_ERR("NOT SUPPORT XTRAW\n");
        break;

      case IMG_PORT_IMGI:
      case IMG_PORT_VIPI:
      case IMG_PORT_REC_DSI:
      case IMG_PORT_REC_DPI:
      case IMG_PORT_TNRSI:
      case IMG_PORT_TNRWI:
      case IMG_PORT_TNRMI:
      case IMG_PORT_TNRCI:
      case IMG_PORT_TNRLFDI:
      case IMG_PORT_TNRVBI:
      case IMG_PORT_CNR_BLURMAPI:
      case IMG_PORT_LFEOI:
      case IMG_PORT_RFEOI:
      case IMG_PORT_BOKMI:
      case IMG_PORT_BOKPI:
        pdlTable[HW_DIP].on = 1;
        break;

      case IMG_PORT_WPE_WPEI:
      case IMG_PORT_WPE_VECI:
      case IMG_PORT_WPE_PSP_COEFFI:
        if (!bWPEmode)
          pdlTable[HW_WPE_EIS].on = 1;
        break;

      case IMG_PORT_WPE_TNR_WPEI:
        if (pdlTable[HW_WPE_TNR].on) {
          LOG_ERR("WPE_TNR already on by port WPEI+EWPE_HW_TNR\n");
          return false;
        } else {
          pdlTable[HW_WPE_TNR].on = 1;
        }
        break;
      case IMG_PORT_WPE_TNR_VECI:
      case IMG_PORT_WPE_TNR_PSP_COEFFI:
        pdlTable[HW_WPE_TNR].on = 1;
        break;

      default:
        break;
    }
  }

  if (bFoundHead == MFALSE) {
    if (frmParams.mScenPath == IMG_SCENARIO_FM) {
      for (auto const& mIn : frmParams.mvIn) {
        PortIdx = (IMG_PORT)mIn.mPortIdx;
        switch (PortIdx) {
          case IMG_PORT_LFEOI: {
            bFoundHead = MTRUE;
            dl_head_wd = mIn.mBuffer->getImgSize().w;
            dl_head_ht = mIn.mBuffer->getImgSize().h;
            dl_head_fmt = NSCam::NSImgStream::ImgBufFmtMappingToV4L2Fmt(
                (NSCam::EImageFormat)mIn.mBuffer->getImgFormat(),
                mIn.mBuffer->getColorArrangement(), mIn.mBuffer);
            break;
          }
          default:
            break;
        }
      }
    } else if (bMEExist == MTRUE) {
      //  ME only Case
      return true;
    } else if (pApuAlgoInf != NULL) {
      bFoundHead = MTRUE;
      dl_head_wd = pApuAlgoInf->img_info.img_width;
      dl_head_ht = pApuAlgoInf->img_info.img_height;
      switch (pApuAlgoInf->img_info.img_fmt) {
        case NSCam::NSApuDcUtil::ImgFmt_BAYER10:
          pdlTable[HW_ADL_A].on = 1;
          dl_head_fmt = NSCam::NSImgStream::ApuFmtMappingToV4L2Fmt(
              pApuAlgoInf->img_info.img_fmt, pApuAlgoInf->img_info.img_order);
          break;
        case NSCam::NSApuDcUtil::ImgFmt_BAYER12:
          pdlTable[HW_ADL_A].on = 1;
          dl_head_fmt = NSCam::NSImgStream::ApuFmtMappingToV4L2Fmt(
              pApuAlgoInf->img_info.img_fmt, pApuAlgoInf->img_info.img_order);
          break;
        case NSCam::NSApuDcUtil::ImgFmt_MTK_YUV_P010:
          pdlTable[HW_ADL_A].on = 1;
          pdlTable[HW_ADL_B].on = 1;
          dl_head_fmt = NSCam::NSImgStream::ApuFmtMappingToV4L2Fmt(
              pApuAlgoInf->img_info.img_fmt, pApuAlgoInf->img_info.img_order);
          break;
        default:
          break;
      }

    } else {
      for (auto const& mIn : frmParams.mvIn) {
        PortIdx = (IMG_PORT)mIn.mPortIdx;
        switch (PortIdx) {
          case IMG_PORT_WPE_TNR_WPEI: {
            bFoundHead = MTRUE;
            bUserDefined = MFALSE;
            for (auto const& mEP : frmParams.mvExtraParam) {
              if (mEP.mID == IMG_EXTRA_PARAM_ID_WPE_TNR_INFO) {
                if (!((mEP.mData.mWPEInfo.vgen_out.x_start_point == 0) &&
                      (mEP.mData.mWPEInfo.vgen_out.x_end_point == 0) &&
                      (mEP.mData.mWPEInfo.vgen_out.y_start_point == 0) &&
                      (mEP.mData.mWPEInfo.vgen_out.y_end_point == 0))) {
                  dl_head_wd = mEP.mData.mWPEInfo.vgen_out.x_end_point -
                               mEP.mData.mWPEInfo.vgen_out.x_start_point + 1;
                  dl_head_ht = mEP.mData.mWPEInfo.vgen_out.y_end_point -
                               mEP.mData.mWPEInfo.vgen_out.y_start_point + 1;
                  bUserDefined = MTRUE;
                }
                break;
              }
            }

            if (bUserDefined == MFALSE) {
              // Checkout WPEO exist or not ?
              for (auto const& mOut : frmParams.mvOut) {
                OutputIdx = (IMG_PORT)mOut.mPortIdx;
                if (OutputIdx == IMG_PORT_WPE_TNR_WPEO) {
                  bWPEOExist = MTRUE;
                  dl_head_wd = mOut.mBuffer->getImgSize().w;
                  dl_head_ht = mOut.mBuffer->getImgSize().h;
                  break;
                }
              }
              if (bWPEOExist == MFALSE) {
                dl_head_wd = mIn.mBuffer->getImgSize().w;
                dl_head_ht = mIn.mBuffer->getImgSize().h;
              }
            }
            dl_head_fmt = NSCam::NSImgStream::ImgBufFmtMappingToV4L2Fmt(
                (NSCam::EImageFormat)mIn.mBuffer->getImgFormat(),
                mIn.mBuffer->getColorArrangement(), mIn.mBuffer);

            break;
          }
          default: {
            continue;
          }
        }
      }
    }
  }

  if (bFoundHead == MFALSE) {
    LOG_ERR("This frame(%u) doesn't have any dma input!! \n", args.frameIndex);

    for (auto const& mIn : frmParams.mvIn) {
     PortIdx = (IMG_PORT)mIn.mPortIdx;
     if (mIn.mBuffer == NULL) {
       LOG_ERR("ImageBuffer is NULL in PortIdx(%d) in Input!!\n", PortIdx);
       return false;
     }
     LOG_ERR("frm:%u ImageBuf In width:%d, height:%d, fmt:%d\n",
         args.frameIndex,
         mIn.mBuffer->getImgSize().w, mIn.mBuffer->getImgSize().h,
         NSCam::NSImgStream::ImgBufFmtMappingToV4L2Fmt(
             (NSCam::EImageFormat)mIn.mBuffer->getImgFormat(),
             mIn.mBuffer->getColorArrangement(), mIn.mBuffer));
    }

    for (auto const& mOut : frmParams.mvOut) {
     PortIdx = (IMG_PORT)mOut.mPortIdx;
     if (mOut.mBuffer == NULL) {
       LOG_ERR("ImageBuffer is NULL in PortIdx(%d) in Output!!\n", PortIdx);
       return false;
     }
     LOG_ERR("frm:%u ImageBuf Output width:%d, height:%d, fmt:%d\n",
         args.frameIndex,
         mOut.mBuffer->getImgSize().w, mOut.mBuffer->getImgSize().h,
         NSCam::NSImgStream::ImgBufFmtMappingToV4L2Fmt(
             (NSCam::EImageFormat)mOut.mBuffer->getImgFormat(),
             mOut.mBuffer->getColorArrangement(), mOut.mBuffer));
    }

    return false;
  }

  if ((dl_head_wd == 0) || (dl_head_ht == 0) || (dl_head_fmt == 0)) {
    LOG_ERR(
        "The DL Head frame settings are wrong!! dl_head_wd:%d, dl_head_ht:%d , "
        "dl_head_fmt:%d\n",
        dl_head_wd, dl_head_ht, dl_head_fmt);
    return false;
  }

  if ((pdlTable[HW_LTRAW].on == 1) && (pApuAlgoInf == NULL)) {
    if ((eXTimgiImgFmt == eImgFmt_BAYER10) ||
        (eXTimgiImgFmt == eImgFmt_BAYER12) ||
        (eXTimgiImgFmt == eImgFmt_BAYER10_UNPAK) ||
        (eXTimgiImgFmt == eImgFmt_BAYER12_UNPAK) ) {
        LOG_ERR("NOT SUPPORT ADL BAYER IN\n");
    }
  }
  for (auto const& mOut : frmParams.mvOut) {
    PortIdx = (IMG_PORT)mOut.mPortIdx;
    if (mOut.mBuffer == NULL) {
      LOG_ERR("ImageBuffer is NULL in PortIdx(%d) in Output!!\n", PortIdx);
      return false;
    }

    switch (PortIdx) {
      case IMG_PORT_TYUVO:
      case IMG_PORT_TYUV2O:
      case IMG_PORT_TYUV3O:
      case IMG_PORT_TYUV4O:
      case IMG_PORT_TYUV5O:
      case IMG_PORT_TIMGO:
      case IMG_PORT_FEO:
      case IMG_PORT_TMEO:
        pdlTable[HW_TRAW].on = 1;
        break;

      case IMG_PORT_LTYUVO:
      case IMG_PORT_LTYUV2O:
      case IMG_PORT_LTYUV3O:
      case IMG_PORT_LTYUV4O:
      case IMG_PORT_LTYUV5O:
      case IMG_PORT_LTMEO:
        pdlTable[HW_LTRAW].on = 1;
        break;

      case IMG_PORT_XYUVO:
      case IMG_PORT_XTYUV2O:
      case IMG_PORT_XTYUV3O:
      case IMG_PORT_XTYUV4O:
      case IMG_PORT_XTYUV5O:
      case IMG_PORT_XTIMGO:
      case IMG_PORT_XTMEO:
      case IMG_PORT_XTFDO:
      case IMG_PORT_XTADLDBGO:
        LOG_ERR("NOT SUPPORT XTRAW\n");
        break;
      case IMG_PORT_TNRSO:
      case IMG_PORT_TNRWO:
      case IMG_PORT_TNRMO:
      case IMG_PORT_IMG2O:
      case IMG_PORT_IMG3O:
      case IMG_PORT_IMG4O:
      case IMG_PORT_FMO:
      case IMG_PORT_BOKMO:
      case IMG_PORT_CNRO:
        pdlTable[HW_DIP].on = 1;
        break;

      case IMG_PORT_WDMAO:
        pdlTable[HW_PQDIP_A].on = 1;
        break;

      case IMG_PORT_WROTO:
        pdlTable[HW_PQDIP_B].on = 1;
        break;

      case IMG_PORT_WPE_WPEO:
      case IMG_PORT_WPE_MSKO:
        if (!pdlTable[HW_WPE_EIS].on && !pdlTable[HW_WPE_TNR].on &&
            !pdlTable[HW_WPE_LITE].on) {
          pdlTable[HW_WPE_EIS].on = 1;
        }
        break;

      case IMG_PORT_WPE_TNR_WPEO:
      case IMG_PORT_WPE_TNR_MSKO:
        pdlTable[HW_WPE_TNR].on = 1;
        break;

      default:
        break;
    }
  }

  // Handle Metai
  for (auto const& mIn : frmParams.mvIn) {
    PortIdx = (IMG_PORT)mIn.mPortIdx;
    switch (PortIdx) {
      case IMG_PORT_METAI: {
        mtk_img_uapi_meta_raw_stats_cfg* pMetaCfg =
            reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                mIn.mBuffer->getBufVA(0));
        if (pMetaCfg != NULL) {
          if (pMetaCfg->prot.traw_tuning_enable == MTRUE) {
            traw_tuning_enable = true;
            if ((pdlTable[HW_TRAW].on == 0) && (pdlTable[HW_LTRAW].on == 0) &&
                (pdlTable[HW_XTRAW].on == 0)) {
              pdlTable[HW_TRAW].on = 1;
            }
          }
          if (pMetaCfg->prot.dip_tuning_enable == MTRUE) {
            pdlTable[HW_DIP].on = 1;
            dip_tuning_enable = true;
          }
          pq_dip_tuning_enable = pMetaCfg->prot.pq_dip_tuning_enable;
          if ((pMetaCfg->prot.tdshp_p1a_enable == MTRUE) &&
              (pMetaCfg->prot.tdshp_p1b_enable == MTRUE)) {
            tdshp_p1a_enable = true;
            tdshp_p1b_enable = true;
          }
          if ((pMetaCfg->prot.tdshp_p1a_enable == MTRUE) &&
              (pMetaCfg->prot.tdshp_p1b_enable == MFALSE)) {
            tdshp_p1a_enable = true;
          }
          if ((pMetaCfg->prot.tdshp_p1a_enable == MFALSE) &&
              (pMetaCfg->prot.tdshp_p1b_enable == MTRUE)) {
            tdshp_p1b_enable = true;
          }
        }
        break;
      }
      default:
        break;
    }
  }

  for (i = 0; i < HW_TDR_MAX; i++) {
    if (pdlTable[i].on) {
      pdlTable[i].src_fmt = dl_head_fmt;
      pdlTable[i].src_wd = dl_head_wd;
      pdlTable[i].src_ht = dl_head_ht;
    }
  }
  if (pdlTable[HW_ADL_B].on) {
    pdlTable[HW_ADL_B].src_fmt = dl_head_fmt;
    pdlTable[HW_ADL_B].src_wd = dl_head_wd >> 1;
    pdlTable[HW_ADL_B].src_ht = dl_head_ht >> 1;
  }

  LOG_DBG(
      "tuing meta traw_tuning_enable:%d dip_tuning_enable:%d\n"
      "tuing meta pq_dip_tuning_enable:%d, tdshp_p1a_enable:%d, "
      "tdshp_p1b_enable:%d\n",
      traw_tuning_enable, dip_tuning_enable, pq_dip_tuning_enable,
      tdshp_p1a_enable, tdshp_p1b_enable);

  return true;
}

MUINT32 ApuFmtMappingToV4L2Fmt(
    NSCam::NSApuDcUtil::ImgFmt ApuFmt,
    NSCam::NSApuDcUtil::BayerOrder ColorArrangement) {
  switch (ApuFmt) {
    // YUV Format
    case NSCam::NSApuDcUtil::ImgFmt::ImgFmt_MTK_YUV_P010:
      return V4L2_PIX_FMT_YUV_2P010P;
    // RAW Format
    case NSCam::NSApuDcUtil::ImgFmt::ImgFmt_BAYER10:
      switch (ColorArrangement) {
        case NSCam::NSApuDcUtil::BayerOrder::BAYER_ORDER_RAW_B:
          return V4L2_PIX_FMT_MTISP_SBGGR10;
        case NSCam::NSApuDcUtil::BayerOrder::BAYER_ORDER_RAW_Gb:
          return V4L2_PIX_FMT_MTISP_SGBRG10;
        case NSCam::NSApuDcUtil::BayerOrder::BAYER_ORDER_RAW_Gr:
          return V4L2_PIX_FMT_MTISP_SGRBG10;
        case NSCam::NSApuDcUtil::BayerOrder::BAYER_ORDER_RAW_R:
          return V4L2_PIX_FMT_MTISP_SRGGB10;
        default:
          LOG_WRN(
              "Error!! don't support ApuFmt format(%x), ColorArrangement(%d) "
              "convert to v4l2 format\n",
              ApuFmt, ColorArrangement);
          return V4L2_PIX_FMT_MTISP_SBGGR10;
      }
      break;

    case NSCam::NSApuDcUtil::ImgFmt::ImgFmt_BAYER12:
      switch (ColorArrangement) {
        case NSCam::NSApuDcUtil::BayerOrder::BAYER_ORDER_RAW_B:
          return V4L2_PIX_FMT_MTISP_SBGGR12;
        case NSCam::NSApuDcUtil::BayerOrder::BAYER_ORDER_RAW_Gb:
          return V4L2_PIX_FMT_MTISP_SGBRG12;
        case NSCam::NSApuDcUtil::BayerOrder::BAYER_ORDER_RAW_Gr:
          return V4L2_PIX_FMT_MTISP_SGRBG12;
        case NSCam::NSApuDcUtil::BayerOrder::BAYER_ORDER_RAW_R:
          return V4L2_PIX_FMT_MTISP_SRGGB12;
        default:
          LOG_WRN(
              "Error!! don't support ApuFmt format(%x), ColorArrangement(%d) "
              "convert to v4l2 format\n",
              ApuFmt, ColorArrangement);
          return V4L2_PIX_FMT_MTISP_SBGGR12;
      }
      break;
    default:
      LOG_ERR(
          "Error!! don't support ApuFmt format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          ApuFmt, ColorArrangement);
      break;
  }

  return 0;
}

img_resize_ratio ResizeRatioMapping(IMG_RESIZE_RATIO RszRatio) {
  switch (RszRatio) {
    case IMG_RESIZE_ANYRATIO:
      return img_resize_anyratio;
    case IMG_RESIZE_DOWN4:
      return img_resize_down4;
    case IMG_RESIZE_DOWN2:
      return img_resize_down2;
    case IMG_RESIZE_DOWN42:
      return img_resize_down42;
    case IMG_RESIZE_DOWN8:
      return img_resize_down8;
    case IMG_RESIZE_DOWN16:
      return img_resize_down16;
    default:
      LOG_ERR(
          "Error!! We don't support this resize ratio selection, Please check "
          "enque setting!!\n");
      return img_resize_anyratio;
  }
}

IMG_PORT ImgPortMapVideoNode(IMG_PORT PortIdx) {
  switch (PortIdx) {
    case IMG_PORT_TYUV5O:
    case IMG_PORT_FEO:
    case IMG_PORT_LTYUV5O:
    case IMG_PORT_XTYUV5O:
      return IMG_PORT_TYUV5O;
    case IMG_PORT_TIMGI:
    case IMG_PORT_LTIMGI:
    case IMG_PORT_XTIMGI:
      return IMG_PORT_TIMGI;
    case IMG_PORT_TYUVO:
    case IMG_PORT_XYUVO:
      return IMG_PORT_TYUVO;
    case IMG_PORT_TYUV2O:
    case IMG_PORT_LTYUV2O:
    case IMG_PORT_XTYUV2O:
      return IMG_PORT_TYUV2O;
    case IMG_PORT_TYUV3O:
    case IMG_PORT_LTYUV3O:
    case IMG_PORT_XTYUV3O:
      return IMG_PORT_TYUV3O;
    case IMG_PORT_TYUV4O:
    case IMG_PORT_LTYUV4O:
    case IMG_PORT_XTYUV4O:
      return IMG_PORT_TYUV4O;
    case IMG_PORT_TIMGO:
    case IMG_PORT_XTIMGO:
      return IMG_PORT_TIMGO;
    default:
      return PortIdx;
  }
}

bool IMG_PORT_MAP_HW_VIDEONODE_ID(imgsys_video_nodes_id* pNodeId,
                                  IMG_PORT PortIdx) {
  switch (PortIdx) {
      // TRAW
    case IMG_PORT_TIMGI:
    case IMG_PORT_LTIMGI:
    case IMG_PORT_XTIMGI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TIMGI_OUT;
      break;
    case IMG_PORT_TUFDI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TUFDI_OUT;
      break;
    case IMG_PORT_DRV_PDCBUFI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_PDC_OUT;
      break;
    case IMG_PORT_TYUVO:
    case IMG_PORT_LTYUVO:
    case IMG_PORT_XYUVO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TYUVO_CAPTURE;
      break;
    case IMG_PORT_TYUV2O:
    case IMG_PORT_LTYUV2O:
    case IMG_PORT_XTYUV2O:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TYUV2O_CAPTURE;
      break;
    case IMG_PORT_TYUV3O:
    case IMG_PORT_LTYUV3O:
    case IMG_PORT_XTYUV3O:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TYUV3O_CAPTURE;
      break;
    case IMG_PORT_TYUV4O:
    case IMG_PORT_LTYUV4O:
    case IMG_PORT_XTYUV4O:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TYUV4O_CAPTURE;
      break;
    case IMG_PORT_TYUV5O:
    case IMG_PORT_LTYUV5O:
    case IMG_PORT_XTYUV5O:
    case IMG_PORT_FEO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TYUV5O_CAPTURE;
      break;
    case IMG_PORT_TIMGO:
    case IMG_PORT_XTIMGO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TIMGO_CAPTURE;
      break;
    case IMG_PORT_TMEO:
    case IMG_PORT_LTMEO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TMEO_CAPTURE;
      break;
    case IMG_PORT_XTMEO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_XTMEO_CAPTURE;
      break;
    case IMG_PORT_XTFDO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_XTFDO_CAPTURE;
      break;
    case IMG_PORT_XTADLDBGO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_XTADLDBGO_CAPTURE;
      break;
      // DIP
    case IMG_PORT_IMGI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_IMGI_OUT;
      break;
    case IMG_PORT_VIPI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_VIPI_OUT;
      break;
    case IMG_PORT_REC_DSI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_REC_DSI_OUT;
      break;
    case IMG_PORT_REC_DPI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_REC_DPI_OUT;
      break;
    case IMG_PORT_CNR_BLURMAPI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_CNR_BLURMAPI_OUT;
      break;
    case IMG_PORT_LFEOI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_LFEI_OUT;
      break;
    case IMG_PORT_RFEOI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_RFEI_OUT;
      break;
    case IMG_PORT_TNRSI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TNRSI_OUT;
      break;
    case IMG_PORT_TNRWI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TNRWI_OUT;
      break;
    case IMG_PORT_TNRMI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TNRMI_OUT;
      break;
    case IMG_PORT_TNRCI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TNRCI_OUT;
      break;
    case IMG_PORT_TNRLFDI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TNRLI_OUT;
      break;
    case IMG_PORT_TNRVBI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TNRVBI_OUT;
      break;
    case IMG_PORT_REC_PREI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_REC_PREI_OUT;
      break;
    case IMG_PORT_TNRAIMI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TNRAIMI_OUT;
      break;
    case IMG_PORT_EECSI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_EECSI_OUT;
      break;
    case IMG_PORT_SNRCSI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_SNRCSI_OUT;
      break;
    case IMG_PORT_SNRAIMI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_SNRAIMI_OUT;
      break;
    case IMG_PORT_CSMCSI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_CSMCSI_D1_OUT;
      break;
    case IMG_PORT_CSMCI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_CSMCI_D1_OUT;
      break;
    case IMG_PORT_BOKMI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_BOKMI_OUT;
      break;
    case IMG_PORT_BOKPI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_BOKPI_OUT;
      break;
    case IMG_PORT_IMG2O:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_IMG2O_CAPTURE;
      break;
    case IMG_PORT_IMG3O:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_IMG3O_CAPTURE;
      break;
    case IMG_PORT_IMG4O:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_IMG4O_CAPTURE;
      break;
    case IMG_PORT_FMO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_FMO_CAPTURE;
      break;
    case IMG_PORT_TNRSO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TNRSO_CAPTURE;
      break;
    case IMG_PORT_TNRWO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TNRWO_CAPTURE;
      break;
    case IMG_PORT_TNRMO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TNRMO_CAPTURE;
      break;
    case IMG_PORT_CSMCSO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_CSMCSO_CAPTURE;
      break;
    case IMG_PORT_BOKMO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_BOKMO_CAPTURE;
      break;
    case IMG_PORT_CNRO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_CNRO_CAPTURE;
      break;
      // PQ-DIP
    case IMG_PORT_PIMGI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_PIMGI_OUT;
      break;
    case IMG_PORT_WDMAO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WROT_A_CAPTURE;
      break;
    case IMG_PORT_WROTO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WROT_B_CAPTURE;
      break;
    case IMG_PORT_A_TCCSO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TCCSO_A_CAPTURE;
      break;
    case IMG_PORT_B_TCCSO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TCCSO_B_CAPTURE;
      break;
      // WPE
    case IMG_PORT_WPE_WPEI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WWPEI_OUT;
      break;
    case IMG_PORT_WPE_VECI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WVECI_OUT;
      break;
    case IMG_PORT_WPE_PSP_COEFFI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WPSP_COEFI_OUT;
      break;
    case IMG_PORT_WPE_WPEO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WWPEO_CAPTURE;
      break;
    case IMG_PORT_WPE_MSKO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WMSKO_CAPTURE;
      break;
    case IMG_PORT_WPE_TNR_WPEI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WTWPEI_OUT;
      break;
    case IMG_PORT_WPE_TNR_VECI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WTVECI_OUT;
      break;
    case IMG_PORT_WPE_TNR_PSP_COEFFI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WTPSP_COEFI_OUT;
      break;
    case IMG_PORT_WPE_TNR_WPEO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WTWPEO_CAPTURE;
      break;
    case IMG_PORT_WPE_TNR_MSKO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_WTMSKO_CAPTURE;
      break;
      // ME
    case IMG_PORT_ME_L0_IMG0I:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL0IMG0_OUT;
      break;
    case IMG_PORT_ME_L0_IMG1I:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL0IMG1_OUT;
      break;
    case IMG_PORT_ME_L1_IMG0I:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL1IMG0_OUT;
      break;
    case IMG_PORT_ME_L1_IMG1I:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL1IMG1_OUT;
      break;
    case IMG_PORT_ME_FSTI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEFST_OUT;
      break;
    case IMG_PORT_ME_MEMILI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEMIL_OUT;
      break;
    case IMG_PORT_ME_L0_RMVI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL0RMV_OUT;
      break;
    case IMG_PORT_ME_L1_RMVI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL1RMV_OUT;
      break;
    case IMG_PORT_ME_L0_WMVO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL0WMV_CAPTURE;
      break;
    case IMG_PORT_ME_L1_WMVO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL1WMV_CAPTURE;
      break;
    case IMG_PORT_ME_CONFO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MECONF_CAPTURE;
      break;
    case IMG_PORT_ME_WMAPO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEWMAP_CAPTURE;
      break;
    case IMG_PORT_ME_FMVO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEFMV_CAPTURE;
      break;
    case IMG_PORT_ME_L1_FMBI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL1FMB_OUT;
      break;
    case IMG_PORT_ME_L0_FMBO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL0WFMB_CAPTURE;
      break;
    case IMG_PORT_ME_L1_FMBO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEL1WFMB_CAPTURE;
      break;
    case IMG_PORT_ME_FSTO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEFST_CAPTURE;
      break;
    case IMG_PORT_ME_ME1_WMVO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_ME1WMV_CAPTURE;
      break;
    case IMG_PORT_ME_ME1_FMBO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_ME1FMB_CAPTURE;
      break;
    case IMG_PORT_ME_MMG_FSTI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEMMGFST_OUT;
      break;
    case IMG_PORT_MM_GYRO_MVI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MMGYROMV_OUT;
      break;
    case IMG_PORT_MM_FMBI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MMFMB_OUT;
      break;
    case IMG_PORT_MM_FSTI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MMFST_OUT;
      break;
    case IMG_PORT_MM_MILO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MMMIL_CAPTURE;
      break;
    case IMG_PORT_MM_MMG_FSTO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MMMMGFST_CAPTURE;
      break;
      // Common Part
    case IMG_PORT_IMGSTATO:
    case IMG_PORT_LIMGSTATO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_IMGSTATO_CAPTURE;
      break;
    default:
      LOG_ERR(
          "I can't find responding video node hw id by using PortIdx(%d)!!\n",
          PortIdx);
      return false;
  }
  return true;
}

TRAW_SCENARIO_TAG TRAWScenarioMapping(IMG_SCENARIO_PATH ImgScen) {
  switch (ImgScen) {
    case IMG_SCENARIO_NORMAL:
      return TRAW_SCENARIO_NORMAL;
    case IMG_SCENARIO_FE:
      return TRAW_SCENARIO_FE;
    default:
      LOG_ERR("Error!! don't support ImgScen Scen(%d) Setting to TRAW HW\n",
              ImgScen);
      return TRAW_SCENARIO_NORMAL;
  }
}

TRAW_HW_ID TRAWHWIDMapping(const FrameParams& FrameParams) {
  int i;
  for (i = 0; i < FrameParams.mvIn.size(); i++) {
    switch (FrameParams.mvIn.at(i).mPortIdx) {
      case IMG_PORT_TIMGI:
        return TRAW_HW_TRAW;
      case IMG_PORT_LTIMGI:
        return TRAW_HW_LTRAW;
    }
  }
  for (i = 0; i < FrameParams.mvOut.size(); i++) {
    switch (FrameParams.mvOut.at(i).mPortIdx) {
      case IMG_PORT_FEO:
      case IMG_PORT_TIMGO:
      case IMG_PORT_TYUVO:
      case IMG_PORT_TYUV2O:
      case IMG_PORT_TYUV3O:
      case IMG_PORT_TYUV4O:
      case IMG_PORT_TYUV5O:
      case IMG_PORT_TMEO:
      case IMG_PORT_IMGSTATO:
        return TRAW_HW_TRAW;
      case IMG_PORT_LTYUVO:
      case IMG_PORT_LTYUV2O:
      case IMG_PORT_LTYUV3O:
      case IMG_PORT_LTYUV4O:
      case IMG_PORT_LTYUV5O:
      case IMG_PORT_LTMEO:
      case IMG_PORT_LIMGSTATO:
        return TRAW_HW_LTRAW;
    }
  }
  LOG_ERR("Error!! No Support HW TRAW ID\n");
  return TRAW_HW_TRAW;
}

bool TRAWTIMGISelMapping(const unsigned int InSel,
                         TrawPrcRawTypeSelect* PrcRawTypeSel) {
  switch (InSel) {
    case IMG_INPUT_SEL_PRC_RAW_I_1:
      (*PrcRawTypeSel) = TRAW_PRC_RAW_TYPE_20B;
      break;
    case IMG_INPUT_SEL_PRC_RAW_I_2:
      (*PrcRawTypeSel) = TRAW_PRC_RAW_TYPE_16B;
      break;
    default:
      (*PrcRawTypeSel) = TRAW_PRC_RAW_TYPE_NONE;
      LOG_ERR("Error!! No Support IMGI In Selection:%d\n", InSel);
      return false;
  }
  return true;
}

bool TRAWTIMGODumpMapping(const unsigned int OutSel,
                          TRAW_CRP_DUMP_SELECT* CrpDumpSel) {
  switch (OutSel) {
    case IMG_OUTPUT_SEL_TIMGO_AFTER_OBC:
      (*CrpDumpSel) = TRAW_CRP_OBC;
      break;
    case IMG_OUTPUT_SEL_TIMGO_AFTER_DGN:
      (*CrpDumpSel) = TRAW_CRP_DGN;
      break;
    case IMG_OUTPUT_SEL_TIMGO_AFTER_LSC:
      (*CrpDumpSel) = TRAW_CRP_LSC;
      break;
    case IMG_OUTPUT_SEL_TIMGO_AFTER_HLR:
      (*CrpDumpSel) = TRAW_CRP_HLR;
      break;
    case IMG_OUTPUT_SEL_TIMGO_AFTER_LTM:
      (*CrpDumpSel) = TRAW_CRP_LTM;
      break;
    case IMG_OUTPUT_SEL_TIMGO_AFTER_FG:
      (*CrpDumpSel) = TRAW_CRP_FG;
      break;
    case IMG_OUTPUT_SEL_TIMGO_AFTER_DM:
      (*CrpDumpSel) = TRAW_CRP_DM;
      break;
    case IMG_OUTPUT_SEL_TIMGO_AFTER_PLNWFG:
      (*CrpDumpSel) = TRAW_CRP_PLNWFG;
      break;
    default:
      LOG_ERR("Error!! No Support TIMGO Dump Selection:%d\n", OutSel);
      return false;
  }
  return true;
}

EStreamTag DIPScenarioMapping(IMG_SCENARIO_PATH ImgScen) {
  switch (ImgScen) {
    case IMG_SCENARIO_NORMAL:
      return EStreamTag_Normal;
    case IMG_SCENARIO_BOKEH:
      return EStreamTag_Bokeh;
    case IMG_SCENARIO_FM:
      return EStreamTag_FM;
    default:
      LOG_ERR("Error!! don't support ImgScen Scen(%d) Setting to DIP HW\n",
              ImgScen);
      return EStreamTag_Normal;
  }
}

// For PQ-DIP
IMG_PROFILE_ENUM ColorSpaceMapping(mcam::Dataspace dataspace) {
  if (isBT601(dataspace) && isFull(dataspace)) {
    return IMG_PROFILE_JPEG;
  } else if (isBT601(dataspace) && isLimited(dataspace)) {
    return IMG_PROFILE_BT601;
  } else if (isBT709(dataspace) && isFull(dataspace)) {
    return IMG_PROFILE_FULL_BT709;
  } else if (isBT709(dataspace) && isLimited(dataspace)) {
    return IMG_PROFILE_BT709;
  } else if (isBT2020(dataspace) && isFull(dataspace)) {
    return IMG_PROFILE_FULL_BT2020;
  } else if (isBT2020(dataspace) && isLimited(dataspace)) {
    return IMG_PROFILE_BT2020;
  } else if (isP3(dataspace) && isFull(dataspace)) {
    return IMG_PROFILE_FULL_P3;
  } else if (isP3(dataspace) && isLimited(dataspace)) {
    return IMG_PROFILE_P3;
  } else {
    LOG_VRB("Error!! don't support Color Space(%d) Mapping to PQ-DIP HW\n",
            dataspace);
    return IMG_PROFILE_FULL_BT601;
  }
}
};  // namespace NSImgStream
};  // namespace NSCam
