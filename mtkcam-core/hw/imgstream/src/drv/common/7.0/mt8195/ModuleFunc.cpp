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

// DIP Only
EStreamTag DIPScenarioMapping(IMG_SCENARIO_PATH ImgScen);

// PQ-DIP Only
IMG_PROFILE_ENUM ColorSpaceMapping(mcam::Dataspace ImgColorSpace);


bool IsNddDump(struct ctrl_meta_t* pCtrlMeta,
               NSCam::TuningUtils::INdd* ndd,
               const TuningUtils::eCategory& Category,
               const TuningUtils::NddData& NddData) {
  int nddret = MFALSE;

  auto& rNddData = *const_cast<TuningUtils::NddData*>(&NddData);

  nddret =
      ndd->query_file_path(Category, NSCam::TuningUtils::eModule::kREG_TRAW,
                           rNddData, pCtrlMeta->common.nddfp);
  if (!nddret)
    pCtrlMeta->common.needDump = MTRUE;

  nddret =
      ndd->query_file_path(Category, NSCam::TuningUtils::eModule::kREG_LTRAW,
                           rNddData, pCtrlMeta->common.nddfp);
  if (!nddret)
    pCtrlMeta->common.needDump = MTRUE;

  nddret = ndd->query_file_path(Category, NSCam::TuningUtils::eModule::kREG_DIP,
                                rNddData, pCtrlMeta->common.nddfp);
  if (!nddret)
    pCtrlMeta->common.needDump = MTRUE;

  nddret =
      ndd->query_file_path(Category, NSCam::TuningUtils::eModule::kREG_PQDIP_A,
                           rNddData, pCtrlMeta->common.nddfp);
  if (!nddret)
    pCtrlMeta->common.needDump = MTRUE;

  nddret =
      ndd->query_file_path(Category, NSCam::TuningUtils::eModule::kREG_PQDIP_B,
                           rNddData, pCtrlMeta->common.nddfp);
  if (!nddret)
    pCtrlMeta->common.needDump = MTRUE;

  nddret = ndd->query_file_path(Category, NSCam::TuningUtils::eModule::kREG_WPE,
                                rNddData, pCtrlMeta->common.nddfp);
  if (!nddret)
    pCtrlMeta->common.needDump = MTRUE;

  nddret =
      ndd->query_file_path(Category, NSCam::TuningUtils::eModule::kREG_WPET,
                           rNddData, pCtrlMeta->common.nddfp);
  if (!nddret)
    pCtrlMeta->common.needDump = MTRUE;

  nddret =
      ndd->query_file_path(Category, NSCam::TuningUtils::eModule::kREG_WPEC,
                           rNddData, pCtrlMeta->common.nddfp);
  if (!nddret)
    pCtrlMeta->common.needDump = MTRUE;

  nddret = ndd->query_file_path(Category, NSCam::TuningUtils::eModule::kREG_ME,
                                rNddData, pCtrlMeta->common.nddfp);
  if (!nddret)
    pCtrlMeta->common.needDump = MTRUE;

  return !nddret;
}

bool HandleCtrlMeta(const HandleCtrlMetaParams& args) {
  auto pCtrlMeta = reinterpret_cast<struct ctrl_meta_t*>(args.pCtrlMeta);
  const auto& pFrmParam = args.frameParams;
  auto pReqInfo = args.pReqInfo;
  auto pUserParam = args.pUserParam;
  const auto& userid = args.userid;
  auto pApuAlgoInf = args.pApuAlgoInf;
  std::shared_ptr<const NSCam::NSImgStream::ImgParams> pParams =
      pReqInfo->pParams;
  // NSCam::NSImgStream::ImgParams& imgParam = pReqInfo->mImgParams;
  IMG_PORT PortIdx;
  unsigned int notifytoken_size = 0;
  unsigned int waittoken_size = 0;
  unsigned int tokenidx = 0;

  // Handle Common Part
  if (pReqInfo->pParams->mHWSharing == MTRUE) {
    pCtrlMeta->common.is_timeshared = 1; /* 0: normal, 1: vss */
  } else {
    pCtrlMeta->common.is_timeshared = 0;
  }
  // pCtrlMeta->common.needDump = pFrmParam.mNeedDump;
  pCtrlMeta->common.timestamp = pFrmParam.mTimestamp;
  pCtrlMeta->common.frame_no = pParams->mFrameNo;
  pCtrlMeta->common.unique_key = pParams->mRequestNo;
  pCtrlMeta->common.stage = pFrmParam.mStage;
  pCtrlMeta->common.request_fd = pReqInfo->request->getRequestFD();
  pCtrlMeta->common.is_secureFrm = pFrmParam.mSecureFra;
  if (pFrmParam.mFrameOwner.isValid()) {
    pCtrlMeta->common.frm_owner = pFrmParam.mFrameOwner.u64();
  } else {
    pCtrlMeta->common.frm_owner = userid.u64();
  }

  if (pFrmParam.mpfnCallback != NULL) {
    pCtrlMeta->common.is_early_cb = MTRUE;
  } else {
    pCtrlMeta->common.is_early_cb = MFALSE;
  }
  pCtrlMeta->common.enquetime = pReqInfo->enque_time;
  pCtrlMeta->common.is_capture = pUserParam->mIsCapture;
  if (pUserParam->mMaxFps == 0) {
    pCtrlMeta->common.fps = pUserParam->mMaxFps;
  } else {
    if (pReqInfo->pParams->mFps > pUserParam->mMaxFps) {
      LOG_ERR("mImgParams.mFps:%d is bigger than pUserParam.mMaxFps(%d)!!",
              pReqInfo->pParams->mFps, pUserParam->mMaxFps);
    }
    pCtrlMeta->common.fps = pReqInfo->pParams->mFps;
  }
  pCtrlMeta->common.syncid = pParams->mSyncID;
  notifytoken_size = pFrmParam.mSyncTokenNotifyList.size();
  waittoken_size = pFrmParam.mSyncTokenWaitList.size();

  if ((notifytoken_size > 0) || (waittoken_size > 0)) {
    pCtrlMeta->common.stoken_en = true;
    pCtrlMeta->common.stoken_num = notifytoken_size + waittoken_size;
    if (pCtrlMeta->common.stoken_num > STOKEN_LISTLEN) {
      LOG_ERR(
          "%s stoken_num(%d) is bigger than STOKEN_LISTLEN, please check the "
          "setting!! notifytoken_size:%d, waittoken_size:%d\n",
          __func__, pCtrlMeta->common.stoken_num, notifytoken_size,
          waittoken_size);

      return false;
    }
    for (auto const& Notify : pFrmParam.mSyncTokenNotifyList) {
      pCtrlMeta->common.stoken[tokenidx].type = token_set;
      pCtrlMeta->common.stoken[tokenidx].token_key = Notify;
      tokenidx++;
    }
    for (auto const& Wait : pFrmParam.mSyncTokenWaitList) {
      pCtrlMeta->common.stoken[tokenidx].type = token_wait;
      pCtrlMeta->common.stoken[tokenidx].token_key = Wait;
      tokenidx++;
    }
    MY_LOGI3(
        "frm:%u RequestFD:%d request_no:%d, frame_no:%d, username(%s), "
        "userid(%llx), "
        "notifytoken_size:%d waittoken_size:%d "
        "pCtrlMeta->common.stoken_num:%d\n"
        "type:%d token_key:%d type:%d token_key:%d type:%d token_key:%d "
        "type:%d token_key:%d\n"
        "type:%d token_key:%d type:%d token_key:%d type:%d token_key:%d "
        "type:%d token_key:%d\n"
        "type:%d token_key:%d type:%d token_key:%d type:%d token_key:%d "
        "type:%d token_key:%d\n"
        "type:%d token_key:%d type:%d token_key:%d type:%d token_key:%d "
        "type:%d token_key:%d\n",
        args.frameIndex,
        pReqInfo->request->getRequestFD(), pParams->mRequestNo,
        pParams->mFrameNo, userid.c_str(), userid.u64(),
        notifytoken_size, waittoken_size,
        pCtrlMeta->common.stoken_num, pCtrlMeta->common.stoken[0].type,
        pCtrlMeta->common.stoken[0].token_key, pCtrlMeta->common.stoken[1].type,
        pCtrlMeta->common.stoken[1].token_key, pCtrlMeta->common.stoken[2].type,
        pCtrlMeta->common.stoken[2].token_key, pCtrlMeta->common.stoken[3].type,
        pCtrlMeta->common.stoken[3].token_key, pCtrlMeta->common.stoken[4].type,
        pCtrlMeta->common.stoken[4].token_key, pCtrlMeta->common.stoken[5].type,
        pCtrlMeta->common.stoken[5].token_key, pCtrlMeta->common.stoken[6].type,
        pCtrlMeta->common.stoken[6].token_key, pCtrlMeta->common.stoken[7].type,
        pCtrlMeta->common.stoken[7].token_key, pCtrlMeta->common.stoken[8].type,
        pCtrlMeta->common.stoken[8].token_key, pCtrlMeta->common.stoken[9].type,
        pCtrlMeta->common.stoken[9].token_key,
        pCtrlMeta->common.stoken[10].type,
        pCtrlMeta->common.stoken[10].token_key,
        pCtrlMeta->common.stoken[11].type,
        pCtrlMeta->common.stoken[11].token_key,
        pCtrlMeta->common.stoken[12].type,
        pCtrlMeta->common.stoken[12].token_key,
        pCtrlMeta->common.stoken[13].type,
        pCtrlMeta->common.stoken[13].token_key,
        pCtrlMeta->common.stoken[14].type,
        pCtrlMeta->common.stoken[14].token_key,
        pCtrlMeta->common.stoken[15].type,
        pCtrlMeta->common.stoken[15].token_key);
  } else {
    pCtrlMeta->common.stoken_en = false;
    pCtrlMeta->common.stoken_num = 0;
  }

  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
  int nddret = MFALSE;
  pCtrlMeta->common.needDump = MFALSE;
  if (ndd && ndd->is_enable_ndd()) {
    nddret = IsNddDump(pCtrlMeta, ndd, pFrmParam.mCategory, pFrmParam.mNddData);

    LOG_INF(
        "nddret:%d, pCtrlMeta->common.nddfn(%s) needDump%d, feature(%d), "
        "catregory(%d), sensorId(%d)!!",
        nddret, pCtrlMeta->common.nddfp, pCtrlMeta->common.needDump,
        pFrmParam.mNddData.feature, pFrmParam.mCategory,
        pFrmParam.mNddData.sensorId);
  }

  pCtrlMeta->common.priority = TaskPriorityMapping(pUserParam->mPriority);
  pCtrlMeta->common.is_lowlatency = pUserParam->mLowLatency;

  // Handle mvExtraParam Part
  // for (j = 0; j < pFrmParam.mvExtraParam.size(); j++) {
  for (auto const& ExtP : pFrmParam.mvExtraParam) {
    struct wpe_ctrl* wpeCtl = NULL;
    switch (ExtP.mID) {
      case IMG_EXTRA_PARAM_ID_MVFRAME_INFO:
        memcpy(&pCtrlMeta->common.mvinfo, &ExtP.mData, sizeof(mvframeinfo_t));
        break;

      case IMG_EXTRA_PARAM_ID_ME_INFO:
        memcpy(&pCtrlMeta->me_meta.me_setting, &ExtP.mData,
               sizeof(me_ctrl_setting));
        pCtrlMeta->me_meta.BATCH_NUM = pUserParam->mBatchNum;
        break;
      case IMG_EXTRA_PARAM_ID_WPE_INFO:
        wpeCtl = &(pCtrlMeta->wpe_mdata[HW_WPE_EIS]);
        memcpy(wpeCtl, &ExtP.mData, sizeof(WPEInfo));
        break;
      case IMG_EXTRA_PARAM_ID_WPE_TNR_INFO:
        wpeCtl = &(pCtrlMeta->wpe_mdata[HW_WPE_TNR]);
        memcpy(wpeCtl, &ExtP.mData, sizeof(WPEInfo));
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
        memcpy(&pCtrlMeta->dip_mdata.p_img4o_crop_info, &ExtP.mData,
               sizeof(PImg4oCropInfo));
        break;
      case IMG_EXTRA_PARAM_ID_PQ_PORT_INFO:
        memcpy(&pCtrlMeta->pqdip_mdata.pqidxinfo, &ExtP.mData,
               sizeof(PQPortInfo));
        break;
      default:
        break;
    }
  }

  // Handle ME Part

  // Handle WPE Part

  // Handle TRAW Part
  if ((pCtrlMeta->dl_table[HW_TRAW].on) ||
      (pCtrlMeta->dl_table[HW_LTRAW].on)) {
    pCtrlMeta->traw_mdata.StreamTag = NSCam::NSImgStream::TRAWScenarioMapping(
        (NSCam::NSImgStream::IMG_SCENARIO_PATH)pFrmParam.mScenPath);
    pCtrlMeta->traw_mdata.HWID = NSCam::NSImgStream::TRAWHWIDMapping(pFrmParam);
  }

  // Handle Dip Part
  if (pCtrlMeta->dl_table[HW_DIP].on) {
    pCtrlMeta->dip_mdata.streamtag = NSCam::NSImgStream::DIPScenarioMapping(
        (NSCam::NSImgStream::IMG_SCENARIO_PATH)pFrmParam.mScenPath);
  }

  // Hnadle PQ-DIP
  if ((pCtrlMeta->dl_table[HW_PQDIP_A].on) ||
      (pCtrlMeta->dl_table[HW_PQDIP_B].on)) {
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

  LOG_DBG("Ctrl Meta End!!\n");
  return true;
}

bool DirectLinkTableUpdate(const UpdateDirectLinkTableParams& args) {
  dltb_t* pdlTable = reinterpret_cast<struct dltb_t*>(args.dl_table);
  const FrameParams& frmParams = args.frameParams;
  NSCam::NSApuDcUtil::AlgoInfo* pApuAlgoInf = args.pApuAlgoInfo;
  int i, j;
  IMG_PORT PortIdx, OutputIdx;
  unsigned int dl_head_fmt = 0x0;
  unsigned int dl_head_wd = 0x0;
  unsigned int dl_head_ht = 0x0;
  bool traw_tuning_enable = false;
  bool dip_tuning_enable = false;
  bool pq_dip_tuning_enable = false;
  bool tdshp_p1a_enable = false;
  bool tdshp_p1b_enable = false;

  MBOOL bFoundHead = MFALSE;
  MBOOL bUserDefined = MFALSE;
  MBOOL bWPEOExist = MFALSE;
  MBOOL bMEExist = MFALSE;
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

      case IMG_PORT_LTIMGI:
        pdlTable[HW_LTRAW].on = 1;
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
        pdlTable[HW_DIP].on = 1;
        break;

      case IMG_PORT_WPE_WPEI:
      case IMG_PORT_WPE_VECI:
      case IMG_PORT_WPE_PSP_COEFFI:
        pdlTable[HW_WPE_EIS].on = 1;
        break;

      case IMG_PORT_WPE_TNR_WPEI:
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
        }
      }
    } else if (bMEExist == MTRUE) {
      //  ME only Case
      return true;
    }
  }

  if (bFoundHead == MFALSE) {
    LOG_ERR("This frm(%u) doesn't have any dma input!! \n", args.frameIndex);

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
        pdlTable[HW_TRAW].on = 1;
        break;

      case IMG_PORT_LTYUV2O:
      case IMG_PORT_LTYUV3O:
      case IMG_PORT_LTYUV4O:
      case IMG_PORT_LTYUV5O:
        pdlTable[HW_LTRAW].on = 1;
        break;

      case IMG_PORT_TNRSO:
      case IMG_PORT_TNRWO:
      case IMG_PORT_TNRMO:
      case IMG_PORT_IMG2O:
      case IMG_PORT_IMG3O:
      case IMG_PORT_IMG4O:
      case IMG_PORT_FMO:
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
        pdlTable[HW_WPE_EIS].on = 1;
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
            if ((pdlTable[HW_TRAW].on == 0) && (pdlTable[HW_LTRAW].on == 0)) {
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
    }
  }

  for (i = 0; i < HW_TDR_MAX; i++) {
    if (pdlTable[i].on) {
      pdlTable[i].src_fmt = dl_head_fmt;
      pdlTable[i].src_wd = dl_head_wd;
      pdlTable[i].src_ht = dl_head_ht;
    }
  }

  LOG_DBG(
      "tuing meta traw_tuning_enable:%d dip_tuning_enable:%d\n"
      "tuing meta pq_dip_tuning_enable:%d, tdshp_p1a_enable:%d, "
      "tdshp_p1b_enable:%d\n",
      traw_tuning_enable, dip_tuning_enable,
      pq_dip_tuning_enable, tdshp_p1a_enable, tdshp_p1b_enable);

  return true;
}

IMG_PORT ImgPortMapVideoNode(IMG_PORT PortIdx) {
  switch (PortIdx) {
    case IMG_PORT_TYUV5O:
    case IMG_PORT_FEO:
    case IMG_PORT_LTYUV5O:
      return IMG_PORT_TYUV5O;
    case IMG_PORT_TIMGI:
    case IMG_PORT_LTIMGI:
      return IMG_PORT_TIMGI;
    case IMG_PORT_TYUV2O:
    case IMG_PORT_LTYUV2O:
      return IMG_PORT_TYUV2O;
    case IMG_PORT_TYUV3O:
    case IMG_PORT_LTYUV3O:
      return IMG_PORT_TYUV3O;
    case IMG_PORT_TYUV4O:
    case IMG_PORT_LTYUV4O:
      return IMG_PORT_TYUV4O;
    default:
      return PortIdx;
  }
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
    default:
      LOG_ERR(
          "Error!! We don't support this resize ratio selection, Please check "
          "enque setting!!\n");
      return img_resize_anyratio;
  }
}

bool IMG_PORT_MAP_HW_VIDEONODE_ID(imgsys_video_nodes_id* pNodeId,
                                  IMG_PORT PortIdx) {
  switch (PortIdx) {
      // TRAW
    case IMG_PORT_TIMGI:
    case IMG_PORT_LTIMGI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TIMGI_OUT;
      break;
    case IMG_PORT_DRV_PDCBUFI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_PDC_OUT;
      break;
    case IMG_PORT_TYUVO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TYUVO_CAPTURE;
      break;
    case IMG_PORT_TYUV2O:
    case IMG_PORT_LTYUV2O:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TYUV2O_CAPTURE;
      break;
    case IMG_PORT_TYUV3O:
    case IMG_PORT_LTYUV3O:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TYUV3O_CAPTURE;
      break;
    case IMG_PORT_TYUV4O:
    case IMG_PORT_LTYUV4O:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TYUV4O_CAPTURE;
      break;
    case IMG_PORT_TYUV5O:
    case IMG_PORT_LTYUV5O:
    case IMG_PORT_FEO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TYUV5O_CAPTURE;
      break;
    case IMG_PORT_TIMGO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_TIMGO_CAPTURE;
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
    case IMG_PORT_ME_IMGSTATI:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEIMGSTATS_OUT;
      break;
    case IMG_PORT_ME_MMG_MILO:
      (*pNodeId) = MTK_IMGSYS_VIDEO_NODE_ID_MEMMGMIL_CAPTURE;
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
      // Common Part
    case IMG_PORT_IMGSTATO:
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
      case IMG_PORT_TYUVO:
      case IMG_PORT_TYUV2O:
      case IMG_PORT_TYUV3O:
      case IMG_PORT_TYUV4O:
      case IMG_PORT_TYUV5O:
        return TRAW_HW_TRAW;
      case IMG_PORT_LTIMGI:
      case IMG_PORT_LTYUV2O:
      case IMG_PORT_LTYUV3O:
      case IMG_PORT_LTYUV4O:
      case IMG_PORT_LTYUV5O:
        return TRAW_HW_LTRAW;
    }
  }
  LOG_ERR("Error!! No Support HW TRAW ID\n");
  return TRAW_HW_TRAW;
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
    return IMG_PROFILE_FULL_BT601;
  } else if (isBT601(dataspace) && isLimited(dataspace)) {
    return IMG_PROFILE_BT601;
  } else {
    LOG_VRB("Error!! don't support Color Space(%d) Mapping to PQ-DIP HW\n",
            dataspace);
    return IMG_PROFILE_FULL_BT601;
  }
}
};  // namespace NSImgStream
};  // namespace NSCam
