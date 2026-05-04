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

#include <mtkcam-core/aaa/common/flicker/flicker_mgr_if.h>
#include <cstdint>
#include <cstdio>

int main() {
  int32_t idx = 1;
  NS3Av3::IFlickerMgr::GetInstance(idx)->Init(idx);
  printf("Init done.\n");
  NS3Av3::IFlickerMgr::GetInstance(idx)->Config();
  printf("Config done.\n");
  NS3Av3::flicker_output_ctrl out;
  NS3Av3::IFlickerMgr::GetInstance(idx)->GetResult(&(out.info));
  auto flk_out =
      reinterpret_cast<NS3Av3::flicker_output_info*>(out.info.data());
  printf(
      "GetResult done. bitsel(%d) ofst(%d/%d) crop(%d/%d) num(%d/%d) noise(%d) "
      "satur(%d)\n",
      flk_out->flk_stat_config.input_bit_sel, flk_out->flk_stat_config.offset_x,
      flk_out->flk_stat_config.offset_y, flk_out->flk_stat_config.crop_x,
      flk_out->flk_stat_config.crop_y, flk_out->flk_stat_config.num_x,
      flk_out->flk_stat_config.num_y, flk_out->flk_stat_config.noise_thr,
      flk_out->flk_stat_config.saturate_thr);
  printf(
      "GetResult done. sgg(%d/%d/%d/%d/%d/%d/%d/%d)",
      flk_out->flk_stat_config.sgg_val[0], flk_out->flk_stat_config.sgg_val[1],
      flk_out->flk_stat_config.sgg_val[2], flk_out->flk_stat_config.sgg_val[3],
      flk_out->flk_stat_config.sgg_val[4], flk_out->flk_stat_config.sgg_val[5],
      flk_out->flk_stat_config.sgg_val[6], flk_out->flk_stat_config.sgg_val[7]);
  NS3Av3::flicker_start_info start_out;

  start_out.sensorMode = 1;
  start_out.width = 4000;
  start_out.height = 3000;
  start_out.TGwidth = 4000;
  start_out.TGHeight = 3000;
  start_out.SensorPixelClkFreq = 752000000;
  start_out.PixelsInLine = 7872;
  start_out.prio = NS3Av3::FLK_ATTACH_PRIO_HIGH;

  NS3Av3::IFlickerMgr::GetInstance(idx)->Start(start_out);
  printf("Start done.\n");

  char* buffer1;
  char* buffer2;
  char* dummy;
  int32_t cnt = 18;
  for (int32_t ind = 0; ind < 100; ind++) {
    printf("index:%d", ind);
    NS3Av3::flicker_input_info input_out;

    input_out.sensorType = FLK_SENSOR_TYPE_NORMAL;
    input_out.flickerMode = 3;  // MTK_CONTROL_AE_ANTIBANDING_MODE_AUTO;

    NS3Av3::IFlickerMgr::GetInstance(idx)->SetParam(input_out);
    printf("SetParam done.\n");
    char s[64];

    NS3Av3::flicker_calc_info calc_out;
    calc_out.input = NULL;
    calc_out.aeExpTime = 19997;
    calc_out.rawType = 1;
    calc_out.windowNumX = 6;
    calc_out.windowNumY = 3;
    calc_out.doFlkDetection = 0;
    calc_out.doAEFlkDetection = 0;
    FILE* fp;
    int64_t lsize = 0;

    size_t result;
    if (ind % 10 == 8) {
      snprintf(s, sizeof(s), "/data/vendor/flicker/flko/%03d/flk_pure.raw",
               cnt);
      fp = fopen(s, "rb");
      if (fp != NULL) {
        fseek(fp, 0, SEEK_END);
        lsize = ftell(fp);
        printf("size:%ld\n", lsize);
        rewind(fp);

        buffer1 = reinterpret_cast<char*>(malloc(sizeof(char) * lsize * 3 / 8));
        buffer2 = reinterpret_cast<char*>(malloc(sizeof(char) * lsize * 3 / 8));
        dummy = reinterpret_cast<char*>(malloc(sizeof(char) * 1));
        if (buffer1 != NULL && buffer2 != NULL) {
          for (int j = 0; j < lsize / 2; j += 4) {
            result = fread(buffer1 + (j * 3 / 4), 1, 3, fp);
            result = fread(dummy, 1, 1, fp);
          }
          for (int j = 0; j < lsize / 2; j += 4) {
            result = fread(buffer2 + (j * 3 / 4), 1, 3, fp);
            result = fread(dummy, 1, 1, fp);
          }
        }
        fclose(fp);
      }
      calc_out.input = reinterpret_cast<void*>(buffer1);
      calc_out.doFlkDetection = 1;
      /*for (int i = 0; i < 100; i++) {
          printf("%d ", reinterpret_cast<int32_t*>(buffer1)[i]);
      }*/
    } else if (ind % 10 == 9) {
      calc_out.input = reinterpret_cast<void*>(buffer2);
      calc_out.doFlkDetection = 1;
      cnt++;
    }

    NS3Av3::IFlickerMgr::GetInstance(idx)->DoCalculation(calc_out);
    if (ind % 9 == 10) {
      free(buffer1);
      free(buffer2);
      free(dummy);
    }

    NS3Av3::IFlickerMgr::GetInstance(idx)->GetResult(&(out.info));
    auto flk_out =
        reinterpret_cast<NS3Av3::flicker_output_info*>(out.info.data());
    printf(
        "GetResult done. bitsel(%d) ofst(%d/%d) crop(%d/%d) num(%d/%d) "
        "noise(%d) satur(%d)\n",
        flk_out->flk_stat_config.input_bit_sel,
        flk_out->flk_stat_config.offset_x, flk_out->flk_stat_config.offset_y,
        flk_out->flk_stat_config.crop_x, flk_out->flk_stat_config.crop_y,
        flk_out->flk_stat_config.num_x, flk_out->flk_stat_config.num_y,
        flk_out->flk_stat_config.noise_thr,
        flk_out->flk_stat_config.saturate_thr);
  }

  return 0;
}
