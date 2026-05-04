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

#define LOG_TAG "TuningHelper"

#include <memory>

#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"
#include "ModuleCommon.h"
#include "Tuning_Helper.h"
#include "mtkcam-core/hw/imgstream/IImgStreamDef.h"
#include "mtkcam-core/hw/imgstream/ImgPortDef.h"

/******************************************************************************
 *
 ******************************************************************************/
DECLARE_LOG_VARIABLES(TuningHelper);

#define LOG_DBG(...) MY_LOGI3(__VA_ARGS__)
#define LOG_ERR(...) IMGS_LOGE(__VA_ARGS__)

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ITuningHelper> makeTuningHelper() {
  return std::make_shared<TuningHelper>();
}

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {
void LegacyTuningHelper::doHelper(const DoHelperParams& args) {
  IMGS_TRACE_CALL(V_ENQ);
  LOG_DBG("do_helper+");

  MY_LOGF_IF(!args.frameParams, "Bad args.frameParams");
  auto const& frmParams =
          *reinterpret_cast<const FrameParams*>(args.frameParams);
  auto pTuningMeta =
          reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(args.metai);
  auto pdlTable = reinterpret_cast<struct dltb_t*>(args.dl_table);

  IMG_PORT OutPortIdx;
  MwCtrlParams MwCParams;
  auto pMwCParams = &MwCParams;
  pMwCParams->mRequestNo = args.requestNo;
  pMwCParams->frm_owner = args.frmOwner;

  {
    LOG_DBG("ME SLK on(%d)\n", pTuningMeta->prot.me_e1.ME_TOP.bits.ME_SLK_EN);
    if (pTuningMeta->prot.me_e1.ME_TOP.bits.ME_SLK_EN) {
      for (auto const& in : frmParams.mvIn) {
        OutPortIdx = (IMG_PORT)in.mPortIdx;
        switch (OutPortIdx) {
          case IMG_PORT_ME_L1_IMG0I:
            MwCParams.me_ctrl_slk.IN_WD = in.mBuffer->getImgSize().w;
            MwCParams.me_ctrl_slk.IN_HT = in.mBuffer->getImgSize().h;
            MwCParams.me_on = true;
            break;
          default:
            continue;
        }
      }
    }
    for (auto const& out : frmParams.mvOut) {
      OutPortIdx = (IMG_PORT)out.mPortIdx;

      imgsysrotation ImgRot;
      imgsysflip ImgFlip;

      switch (OutPortIdx) {
        case IMG_PORT_WDMAO:
          if (pdlTable[HW_PQDIP_A].on) {
            auto& slk = MwCParams.pqdip_ctrl_slk[ENUMPQDIP_A];
            slk.PQ_CROP_EN = 0x1;
            slk.PQ_CROP_X = out.mSrcCrop.CropX;
            slk.PQ_CROP_Y = out.mSrcCrop.CropY;
            slk.PQ_CROP_WD = out.mSrcCrop.CropW;
            slk.PQ_CROP_HT = out.mSrcCrop.CropH;

            if (!NSCam::NSImgStream::TransformMapping(ImgRot, ImgFlip,
                                                      out.mTransform)) {
              LOG_ERR(
                  "We can't find thie Transform setting in Output Port(%d) "
                  "MW Must check it!!",
                  out.mTransform);
              return;
            }

            if (ImgRot == imgsysrotation_0 || ImgRot == imgsysrotation_180) {
              slk.PQ_OUT_WD = out.mBuffer->getImgSize().w;
              slk.PQ_OUT_HT = out.mBuffer->getImgSize().h;
            } else {
              slk.PQ_OUT_WD = out.mBuffer->getImgSize().h;
              slk.PQ_OUT_HT = out.mBuffer->getImgSize().w;
            }
          }
          break;
        case IMG_PORT_WROTO:
          if (pdlTable[HW_PQDIP_B].on) {
            auto& slk = MwCParams.pqdip_ctrl_slk[ENUMPQDIP_B];
            slk.PQ_CROP_EN = 0x1;
            slk.PQ_CROP_X = out.mSrcCrop.CropX;
            slk.PQ_CROP_Y = out.mSrcCrop.CropY;
            slk.PQ_CROP_WD = out.mSrcCrop.CropW;
            slk.PQ_CROP_HT = out.mSrcCrop.CropH;

            if (!NSCam::NSImgStream::TransformMapping(ImgRot, ImgFlip,
                                                      out.mTransform)) {
              LOG_ERR(
                  "We can't find thie Transform setting in Output Port(%d) "
                  "MW Must check it!!",
                  out.mTransform);
              return;
            }

            if (ImgRot == imgsysrotation_0 || ImgRot == imgsysrotation_180) {
              slk.PQ_OUT_WD = out.mBuffer->getImgSize().w;
              slk.PQ_OUT_HT = out.mBuffer->getImgSize().h;
            } else {
              slk.PQ_OUT_WD = out.mBuffer->getImgSize().h;
              slk.PQ_OUT_HT = out.mBuffer->getImgSize().w;
            }
          }
          break;
        default:
          continue;
      }
    }
  }

  {
    IMGS_TRACE_NAME(V_ENQ, "TuningHelper::do_helper");
    static_cast<TuningHelper*>(this)->do_helper(
        pTuningMeta, pdlTable, pMwCParams);
  }

  {
    // Check TNCS Out Size
    LOG_DBG("Check TNCS Out Size");
    // Find "IMGSTATO"
    for (auto const& out : frmParams.mvOut) {
      OutPortIdx = (IMG_PORT)out.mPortIdx;

      // Found "IMGSTATO"
      if (OutPortIdx == IMG_PORT_IMGSTATO) {
        struct mtk_img_uapi_regmap_raw_tncs* tncs_t1 =
            &(pTuningMeta->prot.tncs_t1);
        unsigned int TWd = 0, THt = 0;

        // Check "TNCS_GTMS_DRZS1N_OUT"
        TWd = tncs_t1->TNCS_GTMS_DRZS1N_OUT.bits.TNCS_GTMS_DRZS1N_OUT_WD;
        THt = tncs_t1->TNCS_GTMS_DRZS1N_OUT.bits.TNCS_GTMS_DRZS1N_OUT_HT;
        if (TWd == 0 || THt == 0) {
          LOG_ERR("GTMS_DRZS1N_OUT Err(%d,%d)", TWd, THt);
          // AEE_ASSERT(HWMODULE_CONFIG_ERR, "GTMS_DRZS1N_OUT Err");
          break;
        }

        // Check "TNCS_GTMS_SLM_DRZS1N_OUT"
        auto SlmOut = tncs_t1->TNCS_GTMS_SLM_DRZS1N_OUT;
        TWd = SlmOut.bits.TNCS_GTMS_SLM_DRZS1N_OUT_WD;
        THt = SlmOut.bits.TNCS_GTMS_SLM_DRZS1N_OUT_HT;
        if (TWd == 0 || THt == 0) {
          LOG_ERR("GTMS_SLM_DRZS1N_OUT Err(%d,%d)", TWd, THt);
          // AEE_ASSERT(HWMODULE_CONFIG_ERR, "GTMS_SLM_DRZS1N_OUT Err");
          break;
        }

        // Check "TNCS_BCES_DRZS1N_OUT"
        TWd = tncs_t1->TNCS_BCES_DRZS1N_OUT.bits.TNCS_BCES_DRZS1N_OUT_WD;
        THt = tncs_t1->TNCS_BCES_DRZS1N_OUT.bits.TNCS_BCES_DRZS1N_OUT_HT;
        if (TWd == 0 || THt == 0) {
          LOG_ERR("TNCS_BCES_DRZS1N_OUT Err(%d,%d)", TWd, THt);
          // AEE_ASSERT(HWMODULE_CONFIG_ERR, "TNCS_BCES_DRZS1N_OUT Err");
          break;
        }

        break;
      }  // if Found "IMGSTATO"
    }    // for Find "IMGSTATO"
  }

  LOG_DBG("do_helper-");
}
};  // namespace NSImgStream
};  // namespace NSCam
