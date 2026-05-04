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

#define LOG_TAG "ISPHAL_GTEST"

#include <gtest.h>
#include <checkRule.h>
#include <getDefault.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <gtest/gtest.h>

// meta buffer
#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>

#include <EFeature_string.h>
#include <EStage_string.h>

// HalIsp
#include <TuningCacheMgr.h>
#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <isphal/TuningParam.h>

// dynamic algo
#include <cpu_ltm_algo_ctrl.h>

// metadata helper
#include <metadata_helper/MetadataHelper.h>

// 3a data pool
#include <IISP3ADataPool.h>

// MW
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>

// exif
#include <dbg_aaa_param.h>
#include <debug_exif/dbg_isp_param.h>

// C std
#include <stdio.h>
#include <stdlib.h>

// C++ std
#include <iostream>
#include <string>
#include <memory>
#include <tuple>
#include <vector>
#include <deque>

#define DUMP_FOLDER "/data/vendor/camera_dump/"

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALISP_BASIC);

#define ISPHAL_GTEST_LOGD(FMT, ARG...)       \
  do {                                       \
    CAM_ULOGMD(FMT "\n", ##ARG);             \
  } while (0)

#define ISPHAL_GTEST_LOGW(FMT, ARG...)       \
  do {                                       \
    CAM_ULOGMW("warning:" FMT "\n", ##ARG);  \
  } while (0)

#define ISPHAL_GTEST_LOGE(FMT, ARG...)       \
  do {                                       \
    CAM_ULOGME("error: " FMT "\n", ##ARG);   \
  } while (0)

#define ISPHAL_GTEST_LOGD_IF(EN, FMT, ARG...)\
  do {                                       \
    if (EN) {                                \
      CAM_ULOGMD(FMT "\n", ##ARG);           \
    }                                        \
  } while (0)

// ADD TEST FEATURE HERE (START)

TEST_F(IsphalTest, LPNR) {
  EXPECT_EQ(RunTest(TestLPNR), 0);
}

TEST_F(IsphalTest, MCNR) {
  EXPECT_EQ(RunTest(TestMCNR), 0);
}

// ADD TEST FEATURE HERE (END)

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

void getCropDefaultSetting(uint32_t i4TgWidth,
                           uint32_t i4TgHeight,
                           mtk_img_uapi_meta_raw_stats_cfg& meta_tuning_p2) {
#if 0
  auto& drzs8t_crop_param = meta_tuning_p2.prot.sw_crop_param;

  drzs8t_crop_param.crop_output_width = i4TgWidth;
  drzs8t_crop_param.crop_output_height = i4TgHeight;
  drzs8t_crop_param.crop_start_ofst_x = 0;
  drzs8t_crop_param.crop_start_ofst_x = 0;

  ISPHAL_GTEST_LOGD(
      "[%s] drzs8t: input_width(%d), input_height(%d), output_width(%d), "
      "output_height(%d), start_ofst_x(%d), start_ofst_y(%d)\n",
      __FUNCTION__, drzs8t_crop_param.input_width,
      drzs8t_crop_param.input_height, drzs8t_crop_param.output_width,
      drzs8t_crop_param.output_height, drzs8t_crop_param.start_ofst_x,
      drzs8t_crop_param.start_ofst_y);

#endif
  return;
}

#define LPNR_FEATURE EFeature_Capture_lpnr

NSIspTuning::EStage_T LPNR_IMGSYS_STAGE[5] = {
  EStage_TR_R2Y,        // TRAW
  EStage_P2_MS_F3L,      // DIP
  EStage_P2_MS_F2,      // DIP
  EStage_P2_MS_F1,      // DIP
  EStage_P2_PQ_DIP_MS_F0  // DIP+PQ (DL)
};

#define MCNR_FEATURE EFeature_Preview

NSIspTuning::EStage_T MCNR_IMGSYS_STAGE[18] = {
  EStage_TR_LTR_Y2Y_F4_C,          // TRAW
  //
  EStage_TR_LTR_ME_L1,          // TRAW+ME (DL)
  EStage_ME_3PASS_MODE0,     // ME
  EStage_ME_3PASS_FWMM,        // ME
  EStage_ME_3PASS_MODE1,     // ME
  EStage_TR_LTR_DSMAP,           // DSMAP
  EStage_TR_Y2Y_F1_C,

  //
  EStage_WPE_TR_LTR_Y2Y_F1_P,     // WPE+TRAW (DL)
  EStage_TR_LTR_Y2Y_F4_P,         // TRAW
  EStage_TR_LTR_VBI_P,            // TRAW
  EStage_P2_IDI,             // DIP
  EStage_P2_MS_F_SMALL,      // DIP
  EStage_P2_MS_F4,           // DIP
  EStage_P2_MS_F3,           // DIP
  EStage_P2_MS_F2,           // DIP
  EStage_P2_MS_F1,           // DIP
  EStage_WPE_P2_PQDIP_MS_F0,  // WPE+DIP+PQ (DL)
  EStage_WPE_WghtMap
};

int32_t RunTest(FeatureTestEnum TestCase) {
  std::string scenario;
  if (TestCase == TestMCNR) {
    scenario = "MCNR";
  } else if (TestCase == TestLPNR) {
    scenario = "LPNR";
  }

  struct mtk_cam_uapi_meta_raw_stats_cfg meta_p1;

  getFake3AMeta(&meta_p1);

  ISPHAL_GTEST_LOGD("size of cam meta is %d\n",
      sizeof(mtk_cam_uapi_meta_raw_stats_cfg));


  // sensor index and dev
  uint32_t sensorIdx = 0;
  uint32_t sensorDev = 1;
  int64_t  userID = 0;

  uint32_t i4TgWidth = 4000, i4TgHeight = 3000;
  uint32_t i4ISPRawWidth = 4000, i4ISPRawHeight = 3000;
  //--------- use fake tg size ------------
  ISPHAL_GTEST_LOGD("[%s] TG size(%d,%d)\n", __FUNCTION__,
      i4TgWidth, i4TgHeight);
  // Get Bin info
  ISPHAL_GTEST_LOGD("[%s] BIN size(%d,%d)\n", __FUNCTION__,
      i4ISPRawWidth, i4ISPRawHeight);

  // instance dev=1, idx=0
  auto halisp =
      mtk::ispcf::IHalISPAdapter::createInstance(sensorIdx, userID);

  // fill data pool
  mtk::hal3a::IISP3ADataPool* res_pool =
      mtk::hal3a::IISP3ADataPool::GetInstance(sensorIdx);
  mtk::hal3a::data_2a frame_data;

  // should use binary file in codebase - start
  {
    FILE* pFile1;
    char* outName = "/data/vendor/camera_dump/fake_data_pool.bin";
    size_t dump_size = 0;
    pFile1 = fopen(outName, "rb");
    if (pFile1 != NULL) {
      if (fread(&dump_size, sizeof(size_t), 1, pFile1) != 1) {
        ISPHAL_GTEST_LOGE("[ERROR] fread size of data_2a fail. "
          "(addr:%p, size:%lu)", &dump_size, sizeof(size_t));
      }
      if (dump_size != sizeof(mtk::hal3a::data_2a)) {
        ISPHAL_GTEST_LOGE("[ERROR] fake 3a data size mismatch. "
                       "(dump_size:%lu, code_base_size:%lu)",
                       dump_size, sizeof(mtk::hal3a::data_2a));
      }
      if (fread(&frame_data, sizeof(mtk::hal3a::data_2a), 1, pFile1) != 1) {
        ISPHAL_GTEST_LOGE("[ERROR] fread for data_2a fail. (addr:%p, size:%lu)",
                        &frame_data, sizeof(mtk::hal3a::data_2a));
      }

      fclose(pFile1);
    } else {
      ISPHAL_GTEST_LOGE("can not fopen for data_2a");
    }
  }
  // should use binary file in codebase - end

  if (res_pool) {
    auto ret_3a = res_pool->setData(0, 0, frame_data);
  }

  if (halisp) {
    uint32_t magicNum = 0;
    // meta buffer for preview
    NSIspTuning::EFeature_T feature_id = EFeature_Preview;
    NSIspTuning::EStage_T stage_id = EStage_Default;

    int ret = 0;

    // set feature & stage for camsys
    feature_id = (scenario == "LPNR") ? LPNR_FEATURE : MCNR_FEATURE;
    stage_id = EStage_P1;
    std::string camsys_feature_str(strEFeature[feature_id]);
    std::string camsys_stage_str(strEStage[stage_id]);
    ISPHAL_GTEST_LOGD("Camsys: feature %s, stage: %s\n",
            camsys_feature_str.c_str(), camsys_stage_str.c_str());

    // set sensor mode preview
    halisp->setSensorMode(0);

    // set config info for isp
    mtk_isp_config configInfo;
    configInfo.tg_width = i4TgWidth;
    configInfo.tg_height = i4TgHeight;
    configInfo.sub_sample_count = 1;
    ret = halisp->config4Camsys(configInfo);

    // set mock mode
    ret = halisp->init4CamSys("ISP_GTEST_UT", true);

    // allocate p1 reg buffer
    void* pCamsysMeta = &meta_p1;
    uint32_t tuningSizeP1 = sizeof(struct mtk_cam_uapi_meta_raw_stats_cfg);

    // setup p1 tuning buffer
    mtk::isphal::IspTuningBufferP1 tuningbufP1;
    mtk::isphal::Buffer regBuf1((intptr_t)pCamsysMeta, 0, 0, tuningSizeP1);
    tuningbufP1.p1_meta_buffer = regBuf1;

    ISPHAL_GTEST_LOGD("[%s] register buffer address %lld, %p\n", __FUNCTION__,
           (int64_t)(intptr_t)pCamsysMeta, pCamsysMeta);

    // set metadata tag
    std::vector<mtk_hal3a_metaset*> requestQ;
    mtk_hal3a_metaset myReq;
    mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT32>(&myReq.halMeta,
                                   MTK_P1NODE_PROCESSOR_MAGICNUM, magicNum);
    mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT64>(&myReq.halMeta,
                                   MTK_TUNING_FEATURE_STREAMING_HINT,
                                   feature_id);
    mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT64>(&myReq.halMeta,
                                   MTK_TUNING_FEATURE_CAPTURE_HINT,
                                   feature_id);

    requestQ.push_back(&myReq);

    printf("\tStart run camsys stage %s.\n", camsys_stage_str.c_str());

    mtk::isphal::IspTuningCamsysControl tuning_control = {};

    // get tuning buffer for one frame
    ret = halisp->getCamSysMetaTuning(magicNum, magicNum, requestQ,
                                      tuning_control, tuningbufP1);
    ISPHAL_GTEST_LOGD("[%s] ret of getCamSysMetaTuning %d\n",
        __FUNCTION__, ret);
    if (ret != 1) {
      return -1;  // GTEST FAIL
    }

    // ret = CheckEnableCamsys(meta_p1);
    // ISPHAL_GTEST_LOGD(
    //    "[%s] ret of CheckEnableCamsys %d\n", __FUNCTION__, ret);
    // if (ret != 0) {
    //   return -1;  // GTEST FAIL
    // } else {
    //   printf("\t\tCheck camsys enable bit pass.\n");
    // }

    // ret = CheckTuningCamsys(meta_p1);
    // ISPHAL_GTEST_LOGD(
    //    "[%s] ret of CheckTuningCamsys %d\n", __FUNCTION__, ret);
    // if (ret != 0) {
    //   return -1;  // GTEST FAIL
    // } else {
    //   printf("\t\tCheck camsys tuning pass.\n");
    // }

    // dump meta for camsys
    FILE* pFileCamsys;
    char filePath[512] = {'\0'};
    char fileName[256] = {'\0'};
    // // char* fileName = DUMP_FOLDER + "tuning_P1.meta";
    if (snprintf(fileName, sizeof(fileName), "%s_%s_P1.meta",
                 camsys_feature_str.c_str(), camsys_stage_str.c_str()) < 0) {
      ISPHAL_GTEST_LOGD("[ERROR] camsys meta snprintf fail.\n");
    }
    snprintf(filePath, sizeof(filePath), "%s%s", DUMP_FOLDER, fileName);
    pFileCamsys = fopen(filePath, "wb");
    if (pFileCamsys != NULL) {
      if (fwrite(pCamsysMeta, sizeof(struct mtk_cam_uapi_meta_raw_stats_cfg),
                 1, pFileCamsys) != 1) {
        ISPHAL_GTEST_LOGD("[ERROR] fwrite for camsys meta fail."
            " (addr:%p, size:%d)\n",
            pCamsysMeta, sizeof(struct mtk_cam_uapi_meta_raw_stats_cfg));
      }

      fclose(pFileCamsys);
    } else {
      ISPHAL_GTEST_LOGD("can not fopen for camsys meta\n");
    }

    mtk_hal3a_metaset result3A;
    mtk_hal3a_metaset result3A_imgsys;
    mtk_frame_info frame_info = {};

    // get the result meta for this magnum =1
    ret = halisp->getResultByFrameID(magicNum, frame_info, &result3A);
    ISPHAL_GTEST_LOGD("[%s] ret of get %d\n", __FUNCTION__, ret);

    int dgnEn = meta_p1.dgn_enable;
    int dgnGain = meta_p1.dgn_param.gain;

    int wbEn = meta_p1.wb_enable;
    int wbGain = meta_p1.wb_param.gain_g;

    int obc_r1_en = meta_p1.prot.obc_r1_enable;
    int obcOffset = meta_p1.prot.obc_r1.OBC_OFFSET_GB.val;

    ISPHAL_GTEST_LOGD("UT: DGN en %d, gain %d\n", dgnEn, dgnGain);
    ISPHAL_GTEST_LOGD("UT: WB  en %d, gain %d\n", wbEn, wbGain);
    ISPHAL_GTEST_LOGD("UT: OBC en %d, OBC offset %d\n", obc_r1_en, obcOffset);

    ISPHAL_GTEST_LOGD("DM status: %d, DM_INTP_CRS        (0x%08x)\n",
           meta_p1.prot.dm_tuning_enable, meta_p1.prot.dm_r1.DM_INTP_CRS.val);

    ISPHAL_GTEST_LOGD("GGM status: %d, GGM_LUT           (0x%08x)\n",
           meta_p1.prot.ggm_r1_tuning_enable, meta_p1.prot.ggm_r1.GGM_LUT[0]);

    ISPHAL_GTEST_LOGD("G2C status: %d, G2C_CONV_0A       (0x%08x)\n",
           meta_p1.prot.g2c_r1_enable, meta_p1.prot.g2c_r1.G2C_CONV_0A.val);

    // setup metadata for TNR input
    NSCam::IMetadata::IEntry entryTNR1(MTK_ISP_TNR_FRAME_INDEX);
    entryTNR1.push_back(0, NSCam::Type2Type<MINT32>());
    result3A_imgsys.halMeta.update(MTK_ISP_TNR_FRAME_INDEX, entryTNR1);

    NSCam::IMetadata::IEntry entryTNR2(MTK_ISP_TNR_SCALE_INDEX);
    entryTNR2.push_back(1, NSCam::Type2Type<MINT32>());
    result3A_imgsys.halMeta.update(MTK_ISP_TNR_SCALE_INDEX, entryTNR2);

    NSCam::IMetadata::IEntry entryTNR3(MTK_ISP_TNR_TOTAL_SCALE);
    entryTNR3.push_back(2, NSCam::Type2Type<MINT32>());
    result3A_imgsys.halMeta.update(MTK_ISP_TNR_TOTAL_SCALE, entryTNR3);
    // end of setup TNR metadata input

    // setup metadata for p2 input
    NSCam::IMetadata::IEntry entry1(MTK_ISPHAL_IMGO);
    entry1.push_back(1, NSCam::Type2Type<MUINT8>());  // RPG enable
    result3A_imgsys.halMeta.update(MTK_ISPHAL_IMGO, entry1);

    // setup metadata for p2 input
    NSCam::IMetadata::IEntry entry12(MTK_ISPHAL_IMGO_TYPE);
    entry12.push_back(1, NSCam::Type2Type<MINT32>());  // RAW TYPE
    result3A.halMeta.update(MTK_ISPHAL_IMGO_TYPE, entry12);

    // setup metadata for p2 input
    NSCam::IMetadata::IEntry entry13(MTK_ISP_P2_TUNING_UPDATE_MODE);
    entry13.push_back(
        0, NSCam::Type2Type<MUINT8>());  // MTK_ISP_P2_TUNING_UPDATE_MODE
    result3A_imgsys.halMeta.update(MTK_ISP_P2_TUNING_UPDATE_MODE, entry13);

    // setup metadata for p2 input
    NSCam::IMetadata::IEntry entry14(MTK_ISP_P2_PROCESSED_RAW);
    entry14.push_back(0, NSCam::Type2Type<MINT32>());  // RAW TYPE
    result3A_imgsys.halMeta.update(MTK_ISP_P2_PROCESSED_RAW, entry14);

    // setup metadata for p2 input
    NSCam::IMetadata::IEntry entry15(MTK_ISP_P2_IN_IMG_FMT);
    entry15.push_back(
        0, NSCam::Type2Type<MUINT8>());  // MTK_ISP_P2_TUNING_UPDATE_MODE
    result3A_imgsys.halMeta.update(MTK_ISP_P2_IN_IMG_FMT, entry15);

    NSCam::IMetadata::IEntry entry2(MTK_CONTROL_CAPTURE_INTENT);
    entry2.push_back(
      static_cast<MINT32>(MTK_CONTROL_CAPTURE_INTENT_PREVIEW),
                     NSCam::Type2Type<MINT32>());
    result3A.appMeta.update(MTK_CONTROL_CAPTURE_INTENT, entry2);

    NSCam::IMetadata::IEntry entry21(MTK_TONEMAP_MODE);
    entry21.push_back(static_cast<MUINT8>(MTK_TONEMAP_MODE_FAST),
                      NSCam::Type2Type<MUINT8>());
    result3A.appMeta.update(MTK_TONEMAP_MODE, entry21);

    NSCam::IMetadata::IEntry entry3(MTK_P1NODE_BIN_SIZE);
    NSCam::MSize rpRzInSize;
    rpRzInSize.w = i4ISPRawWidth;
    rpRzInSize.h = i4ISPRawHeight;
    entry3.push_back(rpRzInSize, NSCam::Type2Type<NSCam::MSize>());
    result3A.halMeta.update(MTK_P1NODE_BIN_SIZE, entry3);

    NSCam::IMetadata::IEntry entry4(MTK_P1NODE_BIN_CROP_REGION);
    NSCam::MRect rpP1Crop;
    rpP1Crop.p.x = 0;
    rpP1Crop.p.y = 0;
    rpP1Crop.s.w = i4ISPRawWidth;
    rpP1Crop.s.h = i4ISPRawHeight;
    entry4.push_back(rpP1Crop, NSCam::Type2Type<NSCam::MRect>());
    result3A.halMeta.update(MTK_P1NODE_BIN_CROP_REGION, entry4);

    // setup metadata for me fwmm input
    NSCam::IMetadata::IEntry entry_me(MTK_ME_L0_SIZE);
    NSCam::MSize me_l0_size;
    me_l0_size.w = 576;
    me_l0_size.h = 432;
    entry_me.push_back(me_l0_size, NSCam::Type2Type<NSCam::MSize>());
    result3A_imgsys.halMeta.update(MTK_ME_L0_SIZE, entry_me);

    mtk_img_uapi_meta_raw_stats_cfg temp_meta_tuning_p2[50];
    memset(&temp_meta_tuning_p2, 0,
           sizeof(mtk_img_uapi_meta_raw_stats_cfg) * 50);

    // matadata
    mtk_halisp_metaset meta_from_camsys;
    meta_from_camsys.appMeta = &result3A.appMeta;
    meta_from_camsys.halMeta = &result3A.halMeta;
    mtk_halisp_metaset imgsys_meta;
    NSCam::IMetadata local_hal_meta_imgsys = {};
    NSCam::IMetadata local_app_meta_imgsys = {};
    imgsys_meta.appMeta = &local_hal_meta_imgsys;
    imgsys_meta.halMeta = &local_app_meta_imgsys;

    ISPHAL_GTEST_LOGD("size of dip meta is %d\n",
        sizeof(mtk_img_uapi_meta_raw_stats_cfg));

    // allocate p2 meta buffer
    mtk_img_uapi_meta_raw_stats_cfg meta_tuning_p2;
    void* pTuningP2 = &meta_tuning_p2;
    uint32_t tuningSizeP2 = sizeof(mtk_img_uapi_meta_raw_stats_cfg);

    // setup tuningControl
    mtk::isphal::IspTuningControl tuningCtrl;
    tuningCtrl.update_mode = mtk::isphal::kIspUpdateModeAuto;
    tuningCtrl.mock = true;

    /************************************/
    /***** Setup p2 output buffer *******/
    /************************************/
    mtk::isphal::IspTuningBufferP2 tuningbufP2;

    mtk::isphal::PQInfo info;
    info.CropSize.width = 1000;
    info.CropSize.height = 800;
    info.OutSize.width = 1200;
    info.OutSize.height = 960;
    info.serial_id = 0;
    info.ctrl = mtk::isphal::kIspPQControlModeAuto;
    tuningbufP2.pq_info.push_back(info);

    mtk::isphal::WPEInfo wpe_info_m, wpe_info_t;

    wpe_info_m.buf_id = mtk::isphal::kWPE_EIS;
    wpe_info_m.is_motion = true;
    tuningbufP2.wpe_info.push_back(wpe_info_m);

    wpe_info_t.buf_id = mtk::isphal::kWPE_TNR;
    wpe_info_t.is_motion = false;
    tuningbufP2.wpe_info.push_back(wpe_info_t);

    /********************************************/
    /***** Setup ME output buffer (mode0) *******/
    /********************************************/
    mtk_isp_buf_info bufferInfo;
    ret = halisp->queryISPBufferInfo(&bufferInfo);
    std::vector<uint8_t> camsys_stat, imgsys_stat, imgsys_hist,
                         IN_HWME_STAT_0, IN_HWME_STAT_1,
                         IN_HWME_MODE_0_TUN_BUF,
                         IN_FWME_FST, IN_FWMM_MMG_FBFST,
                         IN_FWMM_MMG_RST, IN_GYRO_MV,
                         OUT_FWME_FST, OUT_FWMM_MMG_FBFST,
                         OUT_FWMM_MMG_RST, OUT_FWMM_MIL;

    /************************************/
    /***** Setup p2 input buffer  *******/
    /************************************/
    mtk::isphal::IspTuningStatisticsP2 tuningStat;

    // camsys_statistics
    camsys_stat.resize(bufferInfo.camsys_stat_size);
    mtk::isphal::Buffer camsys_stat_buf((intptr_t)camsys_stat.data(),
        0, 0, bufferInfo.camsys_stat_size);
    tuningStat.camsys_statistics = camsys_stat_buf;
    // imgsys_statistics
    imgsys_stat.resize(738624);
    mtk::isphal::Buffer imgsys_stat_buf((intptr_t)imgsys_stat.data(),
        0, 0, 738624);
    tuningStat.imgsys_statistics = imgsys_stat_buf;
    // imgsys_hist_buffer
    imgsys_hist.resize(bufferInfo.imgsys_hist_buf_size);
    mtk::isphal::Buffer imgsys_hist_buf((intptr_t)imgsys_hist.data(),
        0, 0, bufferInfo.imgsys_hist_buf_size);
    tuningStat.imgsys_hist_buffer = imgsys_hist_buf;
    // kISPExtBif_IN_HWME_STAT_0
    IN_HWME_STAT_0.resize(738624);
    mtk::isphal::Buffer IN_HWME_STAT_0_buf((intptr_t)IN_HWME_STAT_0.data(),
        0, 0, 738624);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_HWME_STAT_0] =
        IN_HWME_STAT_0_buf;
    // kISPExtBif_IN_HWME_STAT_1
    IN_HWME_STAT_1.resize(738624);
    mtk::isphal::Buffer IN_HWME_STAT_1_buf((intptr_t)IN_HWME_STAT_1.data(),
        0, 0, 738624);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_HWME_STAT_1] =
        IN_HWME_STAT_1_buf;
    // kISPExtBif_IN_HWME_MODE_0_TUN_BUF
    IN_HWME_MODE_0_TUN_BUF.resize(222168);
    mtk::isphal::Buffer IN_HWME_MODE_0_TUN_BUF_buf(
        (intptr_t)IN_HWME_MODE_0_TUN_BUF.data(), 0, 0, 222168);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_HWME_MODE_0_TUN_BUF] =
        IN_HWME_MODE_0_TUN_BUF_buf;
    // kISPExtBif_IN_FWME_FST
    IN_FWME_FST.resize(bufferInfo.fwme_fst_meta_size);
    mtk::isphal::Buffer IN_FWME_FST_buf((intptr_t)IN_FWME_FST.data(),
        0, 0, bufferInfo.fwme_fst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_FWME_FST] = IN_FWME_FST_buf;
    // kISPExtBif_IN_FWMM_MMG_FBFST
    IN_FWMM_MMG_FBFST.resize(bufferInfo.fwmm_mmg_fbfst_meta_size);
    mtk::isphal::Buffer IN_FWMM_MMG_FBFST_buf(
        (intptr_t)IN_FWMM_MMG_FBFST.data(), 0, 0,
        bufferInfo.fwmm_mmg_fbfst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_FWMM_MMG_FBFST] =
        IN_FWMM_MMG_FBFST_buf;
    // kISPExtBif_IN_FWMM_MMG_RST
    IN_FWMM_MMG_RST.resize(bufferInfo.fwmm_mmg_rst_meta_size);
    mtk::isphal::Buffer IN_FWMM_MMG_RST_buf((intptr_t)IN_FWMM_MMG_RST.data(),
        0, 0, bufferInfo.fwmm_mmg_rst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_FWMM_MMG_RST] =
        IN_FWMM_MMG_RST_buf;
    // kISPExtBif_IN_GYRO_MV
    IN_GYRO_MV.resize(3072);
    mtk::isphal::Buffer IN_GYRO_MV_buf((intptr_t)IN_GYRO_MV.data(),
        0, 0, 3072);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_GYRO_MV] = IN_GYRO_MV_buf;
    // kISPExtBif_OUT_FWME_FST
    OUT_FWME_FST.resize(bufferInfo.fwme_fst_meta_size);
    mtk::isphal::Buffer OUT_FWME_FST_buf((intptr_t)OUT_FWME_FST.data(),
        0, 0, bufferInfo.fwme_fst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_FWME_FST] =
        OUT_FWME_FST_buf;
    // kISPExtBif_OUT_FWMM_MMG_FBFST
    OUT_FWMM_MMG_FBFST.resize(bufferInfo.fwmm_mmg_fbfst_meta_size);
    mtk::isphal::Buffer OUT_FWMM_MMG_FBFST_buf(
        (intptr_t)OUT_FWMM_MMG_FBFST.data(), 0, 0,
        bufferInfo.fwmm_mmg_fbfst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_FWMM_MMG_FBFST] =
        OUT_FWMM_MMG_FBFST_buf;
    // kISPExtBif_IN_FWMM_MMG_RST
    OUT_FWMM_MMG_RST.resize(bufferInfo.fwmm_mmg_rst_meta_size);
    mtk::isphal::Buffer OUT_FWMM_MMG_RST_buf((intptr_t)OUT_FWMM_MMG_RST.data(),
        0, 0, bufferInfo.fwmm_mmg_rst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_FWMM_MMG_RST] =
        OUT_FWMM_MMG_RST_buf;
    // kISPExtBif_OUT_FWMM_MIL
    OUT_FWMM_MIL.resize(15552);
    mtk::isphal::Buffer OUT_FWMM_MIL_buf((intptr_t)OUT_FWMM_MIL.data(),
         0, 0, 15552);
    tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_FWMM_MIL] =
        OUT_FWMM_MIL_buf;

    // should use binary file in codebase - start
    uint8_t fake_lsc_data[32820] = {0};
    {
      FILE* pFile1;
      char* outName = "/data/vendor/camera_dump/fake_lsc_data.bin";
      size_t dump_size = 0;
      pFile1 = fopen(outName, "rb");
      if (pFile1 != NULL) {
        if (fread(&fake_lsc_data, sizeof(fake_lsc_data), 1, pFile1) != 1) {
          ISPHAL_GTEST_LOGE("[ERROR] fread for fake_lsc_data fail."
              " (addr:%p, size:%lu)", &fake_lsc_data, sizeof(fake_lsc_data));
        }

        fclose(pFile1);
      } else {
        ISPHAL_GTEST_LOGE("can not fopen for data_2a");
      }
    }
    // should use binary file in codebase - end
    // fake lsc_t1 data
    IMetadata::Memory r_lsc_data;
    r_lsc_data.resize(sizeof(fake_lsc_data));
    ::memcpy(static_cast<MVOID*>(r_lsc_data.editArray()),
             fake_lsc_data, sizeof(fake_lsc_data));
    mtk::hal3a::UPDATE_ENTRY_SINGLE(meta_from_camsys.halMeta,
                                   MTK_LSC_TBL_DATA,
                                   r_lsc_data);

    // Update metadata_tag
    mtk::hal3a::UPDATE_ENTRY_SINGLE(meta_from_camsys.halMeta,
                                   MTK_HAL_REQUEST_REQUIRE_EXIF, 0);
    mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT64>(meta_from_camsys.halMeta,
                                   MTK_TUNING_FEATURE_STREAMING_HINT,
                                   feature_id);
    mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT64>(meta_from_camsys.halMeta,
                                   MTK_TUNING_FEATURE_CAPTURE_HINT,
                                   feature_id);

    mtk::isphal::Buffer regBuf2((intptr_t)pTuningP2, 0, 0, tuningSizeP2,
                                NSCam::EImageFormat::eImgFmt_ISP_TUNING);
    tuningbufP2.p2_meta_buffer = regBuf2;

    tuningCtrl.action = (feature_id == LPNR_FEATURE) ? EAction_Capture :
                                                       EAction_Preview;
    NSIspTuning::EStage_T* imgsys_stage = (feature_id == LPNR_FEATURE) ?
        LPNR_IMGSYS_STAGE : MCNR_IMGSYS_STAGE;
    int64_t imgsys_stage_num = (feature_id == LPNR_FEATURE) ?
        (sizeof(LPNR_IMGSYS_STAGE)/sizeof(NSIspTuning::EStage_T)) :
        (sizeof(MCNR_IMGSYS_STAGE)/sizeof(NSIspTuning::EStage_T));
    for (int stage_idx = 0; stage_idx < imgsys_stage_num; stage_idx++) {
      memset(&meta_tuning_p2, 0, sizeof(mtk_img_uapi_meta_raw_stats_cfg));
      getCropDefaultSetting(i4TgWidth, i4TgHeight, meta_tuning_p2);
      // set stage for imgsys
      tuningCtrl.stage = imgsys_stage[stage_idx];
      stage_id = imgsys_stage[stage_idx];
      std::string imgsys_feature_str(strEFeature[feature_id]);
      std::string imgsys_stage_str(strEStage[stage_id]);
      ISPHAL_GTEST_LOGD("Imgsys[%d of %d]: feature %s, stage: %s\n",
             stage_idx, imgsys_stage_num-1,
             imgsys_feature_str.c_str(), imgsys_stage_str.c_str());
      printf("\tStart run imgsys stage %s.\n", imgsys_stage_str.c_str());

      // set tuning statistics p2
      // if ((feature_id == LPNR_FEATURE) &&
      //     (stage_id == Comm_EStage_P2_Y2Y_PQ_DIP)) {
      //   ISPHAL_GTEST_LOGD("bufferInfo.imgsys_stat_size:%d\n",
      //           bufferInfo.imgsys_stat_size);
      //   intptr_t buff_ptr = read_tuning_statistics(feature_id, stage_id,
      //                           bufferInfo.imgsys_stat_size, tuningStat);
      //   mtk::isphal::Buffer img_stat_buf(buff_ptr, 0, 0,
      //                                    bufferInfo.imgsys_stat_size);
      //   tuningStat.imgsys_statistics = img_stat_buf;
      // }

      ret = halisp->getImgSysMetaTuning(
          meta_from_camsys, imgsys_meta, tuningCtrl, tuningStat, tuningbufP2,
          NULL);  // note: dont care result, so output NULL.
      ISPHAL_GTEST_LOGD("[%s] ret of getImgSysMetaTuning %d\n",
          __FUNCTION__, ret);
      if (ret != 1) {
        return -1;  // GTEST FAIL
      }

      // FAKE LSC Data
      if (stage_idx == 0) {
        ISPHAL_GTEST_LOGD("TR_R2YY");
        meta_tuning_p2.prot.lsc_t1_enable = 1;
        meta_tuning_p2.prot.lsc_param.x_blk_num = 16;
        meta_tuning_p2.prot.lsc_param.y_blk_num = 16;
        meta_tuning_p2.prot.lsc_param.x_size = 2048;
        meta_tuning_p2.prot.lsc_param.y_size = 16;
        meta_tuning_p2.prot.lsc_param.stride = 2048;
        getFakeLSCP2(&meta_tuning_p2);
        meta_tuning_p2.prot.lsc_t1.LSC_RATIO.bits.LSC_RA00 = 32;
      }

      meta_tuning_p2.prot.slk_param.center_x = 320;
      meta_tuning_p2.prot.slk_param.center_y = 240;
      uint32_t u4R = ((320 + 240) * 1448) >> 11;
      meta_tuning_p2.prot.slk_param.radius_0 = u4R * 3 / 10;
      meta_tuning_p2.prot.slk_param.radius_1 = u4R * 6 / 10;
      meta_tuning_p2.prot.slk_param.radius_2 = u4R * 8 / 10;
      meta_tuning_p2.prot.slk_param.gain0 = 0;
      meta_tuning_p2.prot.slk_param.gain1 = 64;
      meta_tuning_p2.prot.slk_param.gain2 = 128;
      meta_tuning_p2.prot.slk_param.gain3 = 192;
      meta_tuning_p2.prot.slk_param.gain4 = 255;

#if 0
      ret = CheckEnableImgsys(meta_tuning_p2, stage_id);
      ISPHAL_GTEST_LOGD("[%s] ret of CheckEnableImgsys %d\n",
          __FUNCTION__, ret);
      if (ret != 0) {
        return -1;  // GTEST FAIL
      } else {
        printf("\t\tCheck imgsys enable bit pass.\n");
      }

      ret = CheckTuningImgsys(meta_tuning_p2);
      ISPHAL_GTEST_LOGD("[%s] ret of CheckTuningImgsys %d\n",
          __FUNCTION__, ret);
      if (ret != 0) {
        return -1;  // GTEST FAIL
      } else {
        printf("\t\tCheck imgsys tuning pass.\n");
      }
#endif
      // dump meta for camsys
      FILE* pFileImgsys;
      filePath[512] = {'\0'};
      fileName[256] = {'\0'};
      if (snprintf(fileName, sizeof(fileName), "%s_%s_P2.meta",
          imgsys_feature_str.c_str(), imgsys_stage_str.c_str()) < 0) {
        ISPHAL_GTEST_LOGD("[ERROR] imgsys meta snprintf fail.\n");
      }
      snprintf(filePath, sizeof(filePath), "%s%s", DUMP_FOLDER, fileName);
      pFileImgsys = fopen(filePath, "wb");
      if (pFileImgsys != NULL) {
        if (fwrite(pTuningP2, sizeof(struct mtk_img_uapi_meta_raw_stats_cfg),
            1, pFileImgsys) != 1) {
          ISPHAL_GTEST_LOGD("[ERROR] fwrite for imgsys meta fail."
              " (addr:%p, size:%d)\n",
              pTuningP2, sizeof(struct mtk_img_uapi_meta_raw_stats_cfg));
        }

        fclose(pFileImgsys);
      } else {
        ISPHAL_GTEST_LOGD("can not fopen for imgsys meta\n");
      }
    }
  }
  ISPHAL_GTEST_LOGD("destroy instance !!\n");

  ISPHAL_GTEST_LOGD("GOOOOOOOOOOOOOOOOOOOOOOOOOD JOB !!\n");
  return 0;
}
