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
/* MediaTek Inc. (C) 2019. All rights reserved.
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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#include <gtest/gtest.h>
#include <limits.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_common.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h>
#include <string.h>

#include <memory>

#include "mtkcam-core/feature/vsdof/hal/gf_hal.h"
#include "internal/common/stereo_dp_util.h"

#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "GF_UT"

#define MY_LOGD(fmt, arg...) printf("[D][%s]" fmt "\n", __func__, ##arg)
#define MY_LOGI(fmt, arg...) printf("[I][%s]" fmt "\n", __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  printf("[W][%s] WRN(%5d):" fmt "\n", __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  printf("[E][%s] %s ERROR(%5d):" fmt "\n", __func__, __FILE__, __LINE__, ##arg)

#define GF_UT_CASE_PATH "/data/nativetest/VSDoF_HAL_Test/GF_UT/"
#define GF_UT_CASE_IN_PATH GF_UT_CASE_PATH "in"
#define GF_UT_CASE_OUT_PATH GF_UT_CASE_PATH "out"
#define GF_UT_CASE_HAL_OUT_PATH GF_UT_CASE_OUT_PATH "/hal"

#include <mtkcam-interfaces/utils/std/ULog.h>

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

//=============================================================================
//  Test
//=============================================================================
TEST(HAL_TEST, GFHAL_TEST) {
  FILE* fp = NULL;
  const NSCam::MSize IMAGE_SIZE =
      IStereoSizeProvider::getInstance()->getBufferSize(E_MY_S);
  const NSCam::MSize DEPTHMAP_SIZE =
      IStereoSizeProvider::getInstance()->getBufferSize(E_DEPTH_MAP);
  const NSCam::MSize DMBG_SIZE =
      IStereoSizeProvider::getInstance()->getBufferSize(E_DMBG);
  int index = 0;
  char fileName[256];
  struct stat st;
  ::memset(&st, 0, sizeof(struct stat));
  size_t readSize;
  size_t expectSize;

  GF_HAL* gf = GF_HAL::createInstance();
  GF_HAL_IN_DATA gfHalInput;

  gfHalInput.isAFTriggered = true;
  gfHalInput.ptAF = MPoint(132, 76);
  gfHalInput.dofLevel = 16;

  std::shared_ptr<mcam::IImageBuffer> downScaledImg =
      StereoDpUtil::allocImageBuffer(LOG_TAG, "downscale_image", eImgFmt_YV12,
                                     IMAGE_SIZE);
  if (!downScaledImg.get()) {
    MY_LOGE("Cannot alloc downScaledImg");
    return;
  }
  gfHalInput.downScaledImg = downScaledImg.get();
  gfHalInput.depthMap = new MUINT8[DEPTHMAP_SIZE.w * DEPTHMAP_SIZE.h];

  GF_HAL_OUT_DATA gfHalOutput;
  gfHalOutput.dmbg = new MUINT8[DMBG_SIZE.w * DMBG_SIZE.h];

  MUINT8* goldenDMBG = new MUINT8[DMBG_SIZE.w * DMBG_SIZE.h];

  do {
    // Read DBuf_xxxxx.raw
    snprintf(fileName, sizeof(fileName), "%s/DBuf_%05d.raw", GF_UT_CASE_IN_PATH,
             index);
    MY_LOGD("Read %s...", fileName);
    if (stat(fileName, &st) == -1) {
      MY_LOGD("No more test cases, end test");
      break;
    }
    fp = fopen(fileName, "rb");
    if (NULL == fp) {
      MY_LOGE("Cannot open %s(err: %s)", fileName, ::strerror(errno));
      break;
    }
    expectSize = sizeof(MUINT8) * IMAGE_SIZE.w * IMAGE_SIZE.h;
    readSize = fread(gfHalInput.depthMap, 1, expectSize, fp);
    fclose(fp);
    if (readSize != expectSize) {
      if (errno) {
        MY_LOGE("error: %s", ::strerror(errno));
      } else {
        MY_LOGE("File size does not match(%zd expected, %zd read)", expectSize,
                readSize);
      }

      break;
    }

    // Read m_pDown_xxxxx.yv12
    snprintf(fileName, sizeof(fileName), "%s/m_pDown_%05d.yv12",
             GF_UT_CASE_IN_PATH, index);
    MY_LOGD("Read %s...", fileName);
    if (stat(fileName, &st) == -1) {
      MY_LOGE("error: %s", ::strerror(errno));
      break;
    }
    fp = fopen(fileName, "rb");
    if (NULL == fp) {
      MY_LOGE("Cannot open %s(err: %s)", fileName, ::strerror(errno));
      break;
    }

    expectSize = sizeof(MUINT8) * IMAGE_SIZE.w * IMAGE_SIZE.h;
    readSize =
        fread(reinterpret_cast<void*>(gfHalInput.downScaledImg->getBufVA(0)), 1,
              expectSize, fp);
    readSize +=
        fread(reinterpret_cast<void*>(gfHalInput.downScaledImg->getBufVA(1)), 1,
              expectSize >> 2, fp);
    readSize +=
        fread(reinterpret_cast<void*>(gfHalInput.downScaledImg->getBufVA(2)), 1,
              expectSize >> 2, fp);
    fclose(fp);
    if (readSize != expectSize * 1.5f) {
      if (errno) {
        MY_LOGE("error: %s", ::strerror(errno));
      } else {
        MY_LOGE("File size does not match(%zd expected, %zd read)", expectSize,
                readSize);
      }

      break;
    }

    // Read golden
    // Read Bmap_GF_xxxxx.raw
    snprintf(fileName, sizeof(fileName), "%s/Bmap_GF_%05d.raw",
             GF_UT_CASE_OUT_PATH, index);
    MY_LOGD("Read %s...", fileName);
    if (stat(fileName, &st) == -1) {
      MY_LOGE("error: %s", ::strerror(errno));
      break;
    }
    fp = fopen(fileName, "rb");
    if (NULL == fp) {
      MY_LOGE("Cannot open %s(err: %s)", fileName, ::strerror(errno));
      break;
    }
    expectSize = sizeof(MUINT8) * DMBG_SIZE.w * DMBG_SIZE.h;
    readSize = fread(goldenDMBG, 1, expectSize, fp);
    fclose(fp);
    if (readSize != expectSize) {
      if (errno) {
        MY_LOGE("error: %s", ::strerror(errno));
      } else {
        MY_LOGE("File size does not match(%zd expected, %zd read)", expectSize,
                readSize);
      }

      break;
    }
    //
    gf->GFHALRun(gfHalInput, gfHalOutput);
    // Write result to buffer
    if (stat(GF_UT_CASE_HAL_OUT_PATH, &st) == -1) {
      mkdir(GF_UT_CASE_HAL_OUT_PATH, 0755);
    }
    snprintf(fileName, sizeof(fileName), "%s/Bmap_GF_HAL_%05d.raw",
             GF_UT_CASE_HAL_OUT_PATH, index);
    MY_LOGD("Write %s...", fileName);
    fp = fopen(fileName, "wb");
    if (NULL == fp) {
      MY_LOGE("Cannot open %s(err: %s)", fileName, ::strerror(errno));
    } else {
      fwrite(gfHalOutput.dmbg, 1, sizeof(MUINT8) * DMBG_SIZE.w * DMBG_SIZE.h,
             fp);
      fflush(fp);
      fclose(fp);
    }

    EXPECT_EQ(memcmp(gfHalOutput.dmbg, goldenDMBG,
                     sizeof(MUINT8) * DMBG_SIZE.w * DMBG_SIZE.h),
              0);

    index++;
  } while (1);
}
