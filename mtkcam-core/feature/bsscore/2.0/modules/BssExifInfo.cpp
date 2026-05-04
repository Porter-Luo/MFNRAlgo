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
#include <mtkcam-core/feature/bsscore/2.0/modules/BssExifInfo.h>

#define LOG_TAG "BssCore/ExifInfo"

#include <MTKBss.h>
#include <custom/debug_exif/dbg_exif_param.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <BasicModule/auto/isp/isp_db_Type.h>

#include <vector>
#include <map>
#include <memory>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_BSS);
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)

#define __DEBUG  // enable debug
#ifdef __DEBUG
#define FUNCTION_SCOPE                                                       \
  auto __scope_logger__ = [](char const* f) -> std::shared_ptr<const char> { \
    MY_LOGD("(%d)[%s] + ", ::gettid(), f);                                   \
    return std::shared_ptr<const char>(                                      \
        f, [](char const* p) { MY_LOGD("(%d)[%s] -", ::gettid(), p); });     \
  }(__FUNCTION__)
#else
#define FUNCTION_SCOPE
#endif  // __DEBUG

std::shared_ptr<BSScore::IBssExifInfo> BSScore::IBssExifInfo::createInstance() {
  return std::make_shared<BSScore::BssExifInfo>();
}

MVOID BSScore::BssExifInfo::collectPreBssExifData(
    const std::vector<RequestPtr>& rvReadyRequests,
    const IBSS_PARAM_STRUCT& p,
    const IBSS_INPUT_DATA_G& in,
    std::map<MINT32, MINT32>& exifData) {
  FUNCTION_SCOPE;

  MINT32 reqId = rvReadyRequests[0]->requestNo;
  /* update debug info */
#if (MFLL_MF_TAG_VERSION > 0)
  isp_bss_Param* pBssDB = reinterpret_cast<isp_bss_Param*>(p.pBSSNvram);

#define SET_EXIF_BSS(tag, value)                                 \
  do {                                                           \
    exifData[(MINT32)__namespace_mf(MFLL_MF_TAG_VERSION)::tag] = \
        (MINT32)value;                                           \
  } while (0)

  SET_EXIF_BSS(MFNR_BSS_ON, p.BSS_ON);
  SET_EXIF_BSS(MFNR_BSS_ROI_WIDTH, p.BSS_ROI_WIDTH);
  SET_EXIF_BSS(MFNR_BSS_ROI_HEIGHT, p.BSS_ROI_HEIGHT);
  SET_EXIF_BSS(MFNR_BSS_ROI_X0, p.BSS_ROI_X0);
  SET_EXIF_BSS(MFNR_BSS_ROI_Y0, p.BSS_ROI_Y0);
  SET_EXIF_BSS(MFNR_BSS_VER, pBssDB->bss_ver);
  SET_EXIF_BSS(MFNR_BSS_SCALE_FACTOR, pBssDB->scale_factor);
  SET_EXIF_BSS(MFNR_BSS_CLIP_TH0, pBssDB->clip_th0);
  SET_EXIF_BSS(MFNR_BSS_CLIP_TH1, pBssDB->clip_th1);
  SET_EXIF_BSS(MFNR_BSS_CLIP_TH2, pBssDB->clip_th2);
  SET_EXIF_BSS(MFNR_BSS_CLIP_TH3, pBssDB->clip_th3);
  SET_EXIF_BSS(MFNR_BSS_ZERO, pBssDB->zero_gmv);
  SET_EXIF_BSS(MFNR_BSS_ADF_TH, pBssDB->adf_th);
  SET_EXIF_BSS(MFNR_BSS_SDF_TH, pBssDB->sdf_th);
  SET_EXIF_BSS(MFNR_BSS_YPF_EN, pBssDB->ypf_en);
  SET_EXIF_BSS(MFNR_BSS_YPF_FAC, pBssDB->ypf_fac);
  SET_EXIF_BSS(MFNR_BSS_YPF_ADJTH, pBssDB->ypf_adj_th);
  SET_EXIF_BSS(MFNR_BSS_YPF_DFMED0, pBssDB->ypf_dfmed0);
  SET_EXIF_BSS(MFNR_BSS_YPF_DFMED1, pBssDB->ypf_dfmed1);
  SET_EXIF_BSS(MFNR_BSS_YPF_TH0, pBssDB->ypf_th0);
  SET_EXIF_BSS(MFNR_BSS_YPF_TH1, pBssDB->ypf_th1);
  SET_EXIF_BSS(MFNR_BSS_YPF_TH2, pBssDB->ypf_th2);
  SET_EXIF_BSS(MFNR_BSS_YPF_TH3, pBssDB->ypf_th3);
  SET_EXIF_BSS(MFNR_BSS_YPF_TH4, pBssDB->ypf_th4);
  SET_EXIF_BSS(MFNR_BSS_YPF_TH5, pBssDB->ypf_th5);
  SET_EXIF_BSS(MFNR_BSS_YPF_TH6, pBssDB->ypf_th6);
  SET_EXIF_BSS(MFNR_BSS_YPF_TH7, pBssDB->ypf_th7);
  SET_EXIF_BSS(MFNR_BSS_YPF_TH8, pBssDB->ypf_th8);
  SET_EXIF_BSS(MFNR_BSS_YPF_TH9, pBssDB->ypf_th9);
  SET_EXIF_BSS(MFNR_BSS_FD_EN, pBssDB->fd_en);
  SET_EXIF_BSS(MFNR_BSS_FD_FAC, pBssDB->fd_fac);
  SET_EXIF_BSS(MFNR_BSS_FD_FNUM, pBssDB->fd_fnum);
  SET_EXIF_BSS(MFNR_BSS_EYE_EN, pBssDB->eye_en);
  SET_EXIF_BSS(MFNR_BSS_EYE_CFTH, pBssDB->eye_cfth);
  SET_EXIF_BSS(MFNR_BSS_EYE_RATIO0, pBssDB->eye_ratio0);
  SET_EXIF_BSS(MFNR_BSS_EYE_RATIO1, pBssDB->eye_ratio1);
  SET_EXIF_BSS(MFNR_BSS_EYE_FAC, pBssDB->eye_fac);
  SET_EXIF_BSS(MFNR_BSS_FACECVTH, pBssDB->FaceCVTh);
  SET_EXIF_BSS(MFNR_BSS_GRADTHL, pBssDB->GradThL);
  SET_EXIF_BSS(MFNR_BSS_GRADTHH, pBssDB->GradThH);
  SET_EXIF_BSS(MFNR_BSS_FACEAREATHL0, pBssDB->FaceAreaThL0);
  SET_EXIF_BSS(MFNR_BSS_FACEAREATHL1, pBssDB->FaceAreaThL1);
  SET_EXIF_BSS(MFNR_BSS_FACEAREATHH0, pBssDB->FaceAreaThH0);
  SET_EXIF_BSS(MFNR_BSS_FACEAREATHH1, pBssDB->FaceAreaThH1);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH0, pBssDB->APLDeltaTh0);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH1, pBssDB->APLDeltaTh1);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH2, pBssDB->APLDeltaTh2);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH3, pBssDB->APLDeltaTh3);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH4, pBssDB->APLDeltaTh4);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH5, pBssDB->APLDeltaTh5);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH6, pBssDB->APLDeltaTh6);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH7, pBssDB->APLDeltaTh7);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH8, pBssDB->APLDeltaTh8);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH9, pBssDB->APLDeltaTh9);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH10, pBssDB->APLDeltaTh10);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH11, pBssDB->APLDeltaTh11);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH12, pBssDB->APLDeltaTh12);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH13, pBssDB->APLDeltaTh13);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH14, pBssDB->APLDeltaTh14);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH15, pBssDB->APLDeltaTh15);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH16, pBssDB->APLDeltaTh16);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH17, pBssDB->APLDeltaTh17);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH18, pBssDB->APLDeltaTh18);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH19, pBssDB->APLDeltaTh19);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH20, pBssDB->APLDeltaTh20);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH21, pBssDB->APLDeltaTh21);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH22, pBssDB->APLDeltaTh22);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH23, pBssDB->APLDeltaTh23);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH24, pBssDB->APLDeltaTh24);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH25, pBssDB->APLDeltaTh25);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH26, pBssDB->APLDeltaTh26);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH27, pBssDB->APLDeltaTh27);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH28, pBssDB->APLDeltaTh28);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH29, pBssDB->APLDeltaTh29);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH30, pBssDB->APLDeltaTh30);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH31, pBssDB->APLDeltaTh31);
  SET_EXIF_BSS(MFNR_BSS_APLDELTATH32, pBssDB->APLDeltaTh32);
  SET_EXIF_BSS(MFNR_BSS_GRADRATIOTH0, pBssDB->GradRatioTh0);
  SET_EXIF_BSS(MFNR_BSS_GRADRATIOTH1, pBssDB->GradRatioTh1);
  SET_EXIF_BSS(MFNR_BSS_GRADRATIOTH2, pBssDB->GradRatioTh2);
  SET_EXIF_BSS(MFNR_BSS_GRADRATIOTH3, pBssDB->GradRatioTh3);
  SET_EXIF_BSS(MFNR_BSS_GRADRATIOTH4, pBssDB->GradRatioTh4);
  SET_EXIF_BSS(MFNR_BSS_GRADRATIOTH5, pBssDB->GradRatioTh5);
  SET_EXIF_BSS(MFNR_BSS_GRADRATIOTH6, pBssDB->GradRatioTh6);
  SET_EXIF_BSS(MFNR_BSS_GRADRATIOTH7, pBssDB->GradRatioTh7);
  SET_EXIF_BSS(MFNR_BSS_EYEDISTTHL, pBssDB->EyeDistThL);
  SET_EXIF_BSS(MFNR_BSS_EYEDISTTHH, pBssDB->EyeDistThH);
  SET_EXIF_BSS(MFNR_BSS_EYEMINWEIGHT, pBssDB->EyeMinWeight);
  SET_EXIF_BSS(MFNR_BSS_ACTS_CLIP_TH0, pBssDB->MF_BSS_ACTS_CLIP_TH0);
  SET_EXIF_BSS(MFNR_BSS_ACTS_CLIP_TH1, pBssDB->MF_BSS_ACTS_CLIP_TH1);
  SET_EXIF_BSS(MFNR_BSS_ISO_THH, pBssDB->MF_BSS_BLEND_ISO_ThH);
  SET_EXIF_BSS(MFNR_BSS_ISO_THL, pBssDB->MF_BSS_BLEND_ISO_ThL);
  SET_EXIF_BSS(MFNR_BSS_SHARP_MIN_WEIGHT, pBssDB->MF_BSS_Sharp_min_weight);
  SET_EXIF_BSS(MFNR_BSS_AI_SHUTTER_MODE_EN, pBssDB->AI_SHUTTER_MODE);
  SET_EXIF_BSS(MFNR_BSS_SCORE_WEIGHT0, pBssDB->SCORE_WEIGHT0);
  SET_EXIF_BSS(MFNR_BSS_SCORE_WEIGHT1, pBssDB->SCORE_WEIGHT1);
  SET_EXIF_BSS(MFNR_BSS_SCORE_WEIGHT2, pBssDB->SCORE_WEIGHT2);
  SET_EXIF_BSS(MFNR_BSS_SCORE_WEIGHT3, pBssDB->SCORE_WEIGHT3);
  SET_EXIF_BSS(MFNR_BSS_SCORE_WEIGHT4, pBssDB->SCORE_WEIGHT4);
  SET_EXIF_BSS(MFNR_BSS_SCORE_WEIGHT5, pBssDB->SCORE_WEIGHT5);
  SET_EXIF_BSS(MFNR_BSS_SCORE_WEIGHT6, pBssDB->SCORE_WEIGHT6);
  SET_EXIF_BSS(MFNR_BSS_SCORE_WEIGHT7, pBssDB->SCORE_WEIGHT7);
  SET_EXIF_BSS(MFNR_BSS_SCORE_WEIGHT8, pBssDB->SCORE_WEIGHT8);
  SET_EXIF_BSS(MFNR_BSS_SCORE_WEIGHT9, pBssDB->SCORE_WEIGHT9);
  SET_EXIF_BSS(MFNR_BSS_FRAME_NUM, p.BSS_FRAME_NUM);
  SET_EXIF_BSS(MFNR_BSS_GAIN_TH0, p.BSS_GAIN_TH0);
  SET_EXIF_BSS(MFNR_BSS_GAIN_TH1, p.BSS_GAIN_TH1);
  SET_EXIF_BSS(MFNR_BSS_MIN_ISP_GAIN, p.BSS_MIN_ISP_GAIN);
  SET_EXIF_BSS(MFNR_BSS_LCSO_SIZE, p.BSS_LCSO_SIZE);
  SET_EXIF_BSS(MFNR_BSS_FD_TH0, p.BSS_FD_TH0);
  SET_EXIF_BSS(MFNR_BSS_FD_TH1, p.BSS_FD_TH1);
  SET_EXIF_BSS(MFNR_BSS_AEVC_EN, p.BSS_AEVC_EN);
  SET_EXIF_BSS(MFNR_BSS_AEVC_DCNT, p.BSS_AEVC_DCNT);
  SET_EXIF_BSS(MFNR_PROC_TYPE, BSS_TYPE_PACK_Y10);
  SET_EXIF_BSS(MFNR_BSS_ZSL_MODE_EN, pBssDB->ZSL_MODE);
  SET_EXIF_BSS(MFNR_BSS_ZSL_SCORE_WEIGHT0, pBssDB->ZSL_SCORE_WEIGHT0);
  SET_EXIF_BSS(MFNR_BSS_ZSL_SCORE_WEIGHT1, pBssDB->ZSL_SCORE_WEIGHT1);
  SET_EXIF_BSS(MFNR_BSS_ZSL_SCORE_WEIGHT2, pBssDB->ZSL_SCORE_WEIGHT2);
  SET_EXIF_BSS(MFNR_BSS_ZSL_SCORE_WEIGHT3, pBssDB->ZSL_SCORE_WEIGHT3);
  SET_EXIF_BSS(MFNR_BSS_ZSL_SCORE_WEIGHT4, pBssDB->ZSL_SCORE_WEIGHT4);
  SET_EXIF_BSS(MFNR_BSS_ZSL_SCORE_WEIGHT5, pBssDB->ZSL_SCORE_WEIGHT5);
  SET_EXIF_BSS(MFNR_BSS_ZSL_SCORE_WEIGHT6, pBssDB->ZSL_SCORE_WEIGHT6);
  SET_EXIF_BSS(MFNR_BSS_ZSL_SCORE_WEIGHT7, pBssDB->ZSL_SCORE_WEIGHT7);
  SET_EXIF_BSS(MFNR_BSS_ZSL_SCORE_WEIGHT8, pBssDB->ZSL_SCORE_WEIGHT8);
  SET_EXIF_BSS(MFNR_BSS_ZSL_SCORE_WEIGHT9, pBssDB->ZSL_SCORE_WEIGHT9);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_ZSL, in.zslTimestamp);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_0, in.timestamp[0]);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_1, in.timestamp[1]);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_2, in.timestamp[2]);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_3, in.timestamp[3]);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_4, in.timestamp[4]);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_5, in.timestamp[5]);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_6, in.timestamp[6]);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_7, in.timestamp[7]);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_8, in.timestamp[8]);
  SET_EXIF_BSS(MFNR_BSS_TIMESTAMP_9, in.timestamp[9]);

  CAT_LOGD("[CAT][MFNR] MF_BSS_ON:%d", p.BSS_ON);
  CAT_LOGD("[CAT][MFNR] MF_BSS_VER:%d", pBssDB->bss_ver);
  CAT_LOGD("[CAT][MFNR] MF_BSS_SCALE_FACTOR:%d", pBssDB->scale_factor);
  CAT_LOGD("[CAT][MFNR] MF_BSS_FD_FNUM:%d", pBssDB->fd_fnum);
  CAT_LOGD("[CAT][MFNR] MF_BSS_FRAME_NUM:%d", p.BSS_FRAME_NUM);
#endif
  MY_LOGD("Exif data size: %zu after collect PreBss", exifData.size());
  // // set all sub requests belong to main request
  // set<MINT32> mappingSet;
  // for (auto &e : rvReadyRequests) {
  //     mappingSet.insert(e->requestNo);
  // }
  //     writer.addReqMapping(reqId, mappingSet);
}

MVOID BSScore::BssExifInfo::collectPostBssExifData(
    const std::vector<MINT32>& vNewIndex,
    std::map<MINT32, MINT32>& exifData) {
  FUNCTION_SCOPE;

#if (MFLL_MF_TAG_VERSION > 0)
  // bss order
  {
    // encoding for bss order
    /** MF_TAG_BSS_ORDER_GROUP_1
     *  BSS order for fist 8 frames
     *  |  4  |  4  |  4  |  4  |  4  |  4  |  4  |  4  |
     *  | [7] | [6] | [5] | [4] | [3] | [2] | [1] | [0] |
     *
     * MF_TAG_BSS_ORDER_GROUP_2
     *  BSS order for last 8 frames
     *  |  4   |  4   |  4   |  4   |  4   |  4   |  4  |  4  |
     *  | [15] | [14] | [13] | [12] | [11] | [10] | [9] | [8] |
     */
    uint32_t bssOrder_group1 = 0, bssOrder_group2 = 0;
    size_t i = 0;

    for (; i < vNewIndex.size() && i < 8; i++)
      bssOrder_group1 = bssOrder_group1 | (vNewIndex[i] << (i * 4));

    for (i = 8; i < vNewIndex.size() && i < 16; i++)
      bssOrder_group2 = bssOrder_group2 | (vNewIndex[i] << ((i - 8) * 4));

    exifData[(MINT32)__namespace_mf(
        MFLL_MF_TAG_VERSION)::MFNR_BSS_ORDER_GROUP_1] = bssOrder_group1;
    exifData[(MINT32)__namespace_mf(
        MFLL_MF_TAG_VERSION)::MFNR_BSS_ORDER_GROUP_2] = bssOrder_group2;
  }
  // exifData[(MINT32)__namespace_mf(MFLL_MF_TAG_VERSION)::MFNR_BSS_BEST_IDX]
  // =
  //     (MINT32)vNewIndex[0];
#endif
  MY_LOGD("Exif data size: %zu after PostBss", exifData.size());
}
