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
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "N3D_HAL_KERNEL"

#include "internal/n3d_hal_kernel.h"

#include <string>

#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

#define FAST_LOGD(fmt, arg...) \
  __fastLogger.FastLogD("[%s]" fmt, __FUNCTION__, ##arg)

#define FAST_LOG_PRINT __fastLogger.print()

namespace StereoHAL {

void N3D_HAL_KERNEL::__logInitInfo(
    const char* prefix,
    const STEREO_KERNEL_SET_ENV_INFO_STRUCT& initInfo) {
  if (!__LOG_ENABLED) {
    return;
  }

  FAST_LOGD("========= N3D Init Info =========");
  FAST_LOGD("%s[n3d_mode]         %d", prefix, initInfo.n3d_mode);

  // RECTIN M/S INPUT/OUTPUT SIZE
  FAST_LOGD("%s[iio_main.inp_w]   %d", prefix, initInfo.iio_main.inp_w);
  FAST_LOGD("%s[iio_main.inp_h]   %d", prefix, initInfo.iio_main.inp_h);
  FAST_LOGD("%s[iio_main.src_w]   %d", prefix, initInfo.iio_main.src_w);
  FAST_LOGD("%s[iio_main.src_h]   %d", prefix, initInfo.iio_main.src_h);
  FAST_LOGD("%s[iio_main.out_w]   %d", prefix, initInfo.iio_main.out_w);
  FAST_LOGD("%s[iio_main.out_h]   %d", prefix, initInfo.iio_main.out_h);
  FAST_LOGD("%s[iio_main.wpe_w]   %d", prefix, initInfo.iio_main.wpe_w);
  FAST_LOGD("%s[iio_main.wpe_h]   %d", prefix, initInfo.iio_main.wpe_h);

  FAST_LOGD("%s[iio_auxi.inp_w]   %d", prefix, initInfo.iio_auxi.inp_w);
  FAST_LOGD("%s[iio_auxi.inp_h]   %d", prefix, initInfo.iio_auxi.inp_h);
  FAST_LOGD("%s[iio_auxi.src_w]   %d", prefix, initInfo.iio_auxi.src_w);
  FAST_LOGD("%s[iio_auxi.src_h]   %d", prefix, initInfo.iio_auxi.src_h);
  FAST_LOGD("%s[iio_auxi.out_w]   %d", prefix, initInfo.iio_auxi.out_w);
  FAST_LOGD("%s[iio_auxi.out_h]   %d", prefix, initInfo.iio_auxi.out_h);
  FAST_LOGD("%s[iio_auxi.wpe_w]   %d", prefix, initInfo.iio_auxi.wpe_w);
  FAST_LOGD("%s[iio_auxi.wpe_h]   %d", prefix, initInfo.iio_auxi.wpe_h);

  __logAFInitInfo("[af_init_main]", initInfo.af_init_main);
  __logAFInitInfo("[af_init_auxi]", initInfo.af_init_auxi);

  // HWFE INPUT - the actual size for HWFE (after SRZ)
  FAST_LOGD("[geo_info]  %d", initInfo.geo_info);

  const size_t PREFIX_SIZE = 32;
  char logPrefix[PREFIX_SIZE];
  size_t i = 0;
  for (i = 0; i < MAX_GEO_LEVEL; i++) {
    if (initInfo.geo_img[i].size <= 0) {
      continue;
    }

    FAST_LOGD("[geo_img][%zu][size] %d", i, initInfo.geo_img[i].size);

    if (snprintf(logPrefix, PREFIX_SIZE, "[geo_img][%zu][main]", i) > 0) {
      __logImgInfo(logPrefix, initInfo.geo_img[i].img_main);
    }

    if (snprintf(logPrefix, PREFIX_SIZE, "[geo_img][%zu][auxi]", i) > 0) {
      __logImgInfo(logPrefix, initInfo.geo_img[i].img_auxi);
    }
  }

  // Learning
  FAST_LOGD("[fov_main]         h: %.1f v: %.1f", initInfo.fov_main[0],
            initInfo.fov_main[1]);
  FAST_LOGD("[fov_auxi]         h: %.1f v: %.1f", initInfo.fov_auxi[0],
            initInfo.fov_auxi[1]);
  FAST_LOGD("[baseline]         %.2f", initInfo.baseline);
  std::string s = std::bitset<32>(initInfo.system_cfg).to_string();
  FAST_LOGD("[system_cfg]       %s", s.c_str());
  FAST_LOGD("[module_angle]     %d", initInfo.module_angle);
  FAST_LOGD("[dpe_convergence_offset] %d", initInfo.dpe_convergence_offset);
  FAST_LOGD("[warpMapAuxiBufCount]    %u", initInfo.warpMapAuxiBufCount);

  // Learning Coordinates RE-MAPPING
  __logRemapInfo("[flow_main]", initInfo.flow_main);
  __logRemapInfo("[flow_auxi]", initInfo.flow_auxi);

  // OUTPUT after Initialization
  FAST_LOGD("[working_buffer_size]  %d", initInfo.working_buffer_size);

  FAST_LOG_PRINT;
}

void N3D_HAL_KERNEL::__logImgInfo(
    const char* prefix,
    const STEREO_KERNEL_IMG_INFO_STRUCT& imgInfo) {
  FAST_LOGD("%s[width]      %d", prefix, imgInfo.width);
  FAST_LOGD("%s[height]     %d", prefix, imgInfo.height);
  FAST_LOGD("%s[depth]      %d", prefix, imgInfo.depth);
  FAST_LOGD("%s[stride]     %d", prefix, imgInfo.stride);
  FAST_LOGD("%s[format]     %d", prefix, imgInfo.format);
  FAST_LOGD("%s[act_width]  %d", prefix, imgInfo.act_width);
  FAST_LOGD("%s[act_height] %d", prefix, imgInfo.act_height);
  FAST_LOGD("%s[offset_x]   %d", prefix, imgInfo.offset_x);
  FAST_LOGD("%s[offset_y]   %d", prefix, imgInfo.offset_y);
  FAST_LOGD("%s[rot_width]  %d", prefix, imgInfo.rot_width);
  FAST_LOGD("%s[rot_height] %d", prefix, imgInfo.rot_height);
}

void N3D_HAL_KERNEL::__logRemapInfo(
    const char* prefix,
    const STEREO_KERNEL_FLOW_INFO_STRUCT& remapInfo) {
  FAST_LOGD("%s[pixel_array_width]    %d", prefix, remapInfo.pixel_array_width);
  FAST_LOGD("%s[pixel_array_height]   %d", prefix,
            remapInfo.pixel_array_height);
  FAST_LOGD("%s[sensor_offset_x0]     %d", prefix, remapInfo.sensor_offset_x0);
  FAST_LOGD("%s[sensor_offset_y0]     %d", prefix, remapInfo.sensor_offset_y0);
  FAST_LOGD("%s[sensor_size_w0]       %d", prefix, remapInfo.sensor_size_w0);
  FAST_LOGD("%s[sensor_size_h0]       %d", prefix, remapInfo.sensor_size_h0);
  FAST_LOGD("%s[sensor_scale_w]       %d", prefix, remapInfo.sensor_scale_w);
  FAST_LOGD("%s[sensor_scale_h]       %d", prefix, remapInfo.sensor_scale_h);
  FAST_LOGD("%s[sensor_offset_x1]     %d", prefix, remapInfo.sensor_offset_x1);
  FAST_LOGD("%s[sensor_offset_y1]     %d", prefix, remapInfo.sensor_offset_y1);
  FAST_LOGD("%s[tg_offset_x]          %d", prefix, remapInfo.tg_offset_x);
  FAST_LOGD("%s[tg_offset_y]          %d", prefix, remapInfo.tg_offset_y);
  FAST_LOGD("%s[sensor_size_w1]       %d", prefix, remapInfo.sensor_size_w1);
  FAST_LOGD("%s[sensor_size_h1]       %d", prefix, remapInfo.sensor_size_h1);
  FAST_LOGD("%s[tg_size_w]            %d", prefix, remapInfo.tg_size_w);
  FAST_LOGD("%s[tg_size_h]            %d", prefix, remapInfo.tg_size_h);
  FAST_LOGD("%s[rrz_offset_x]         %d", prefix, remapInfo.rrz_offset_x);
  FAST_LOGD("%s[rrz_offset_y]         %d", prefix, remapInfo.rrz_offset_y);
  FAST_LOGD("%s[rrz_usage_width]      %d", prefix, remapInfo.rrz_usage_width);
  FAST_LOGD("%s[rrz_usage_height]     %d", prefix, remapInfo.rrz_usage_height);
  FAST_LOGD("%s[rrz_out_width]        %d", prefix, remapInfo.rrz_out_width);
  FAST_LOGD("%s[rrz_out_height]       %d", prefix, remapInfo.rrz_out_height);
}

void N3D_HAL_KERNEL::__logAFInitInfo(
    const char* prefix,
    const STEREO_KERNEL_AF_INIT_STRUCT& afInitInfo) {
  FAST_LOGD("%s[dac_mcr]    %d", prefix, afInitInfo.dac_mcr);
  FAST_LOGD("%s[dac_inf]    %d", prefix, afInitInfo.dac_inf);
  FAST_LOGD("%s[dac_str]    %d", prefix, afInitInfo.dac_str);
  FAST_LOGD("%s[dist_mcr]   %d", prefix, afInitInfo.dist_mcr);
  FAST_LOGD("%s[dist_inf]   %d", prefix, afInitInfo.dist_inf);
}

void N3D_HAL_KERNEL::__logTuningInfo(
    const char* prefix,
    const STEREO_KERNEL_TUNING_PARA_STRUCT& tuningInfo) {
  if (!__LOG_ENABLED) {
    return;
  }

  std::string s = std::bitset<32>(tuningInfo.p_tune).to_string();
  FAST_LOGD("%s[p_tune]   %s", prefix, s.c_str());
  s = std::bitset<32>(tuningInfo.l_tune).to_string();
  FAST_LOGD("%s[l_tune]   %s", prefix, s.c_str());

  FAST_LOG_PRINT;
}

void N3D_HAL_KERNEL::__logSetProcInfo(
    const char* prefix,
    const STEREO_KERNEL_SET_PROC_INFO_STRUCT& setprocInfo) {
  if (!__LOG_ENABLED) {
    return;
  }

  // frame serials
  FAST_LOGD("%s[frame_number]       %d", prefix, setprocInfo.frame_number);
  FAST_LOGD("%s[request_number]     %d", prefix, setprocInfo.request_number);

  std::string s = std::bitset<10>(setprocInfo.runtime_cfg).to_string();
  FAST_LOGD("%s[runtime_cfg]        %s", prefix, s.c_str());

  FAST_LOGD("%s[rrz_proc_main][rrz_offset_x]     %d", prefix,
            setprocInfo.rrz_proc_main.rrz_offset_x);
  FAST_LOGD("%s[rrz_proc_main][rrz_offset_y]     %d", prefix,
            setprocInfo.rrz_proc_main.rrz_offset_y);
  FAST_LOGD("%s[rrz_proc_main][rrz_usage_width]  %d", prefix,
            setprocInfo.rrz_proc_main.rrz_usage_width);
  FAST_LOGD("%s[rrz_proc_main][rrz_usage_height] %d", prefix,
            setprocInfo.rrz_proc_main.rrz_usage_height);
  FAST_LOGD("%s[rrz_proc_main][rrz_out_width]    %d", prefix,
            setprocInfo.rrz_proc_main.rrz_out_width);
  FAST_LOGD("%s[rrz_proc_main][rrz_out_height]   %d", prefix,
            setprocInfo.rrz_proc_main.rrz_out_height);

  FAST_LOGD("%s[rrz_proc_auxi][rrz_offset_x]     %d", prefix,
            setprocInfo.rrz_proc_auxi.rrz_offset_x);
  FAST_LOGD("%s[rrz_proc_auxi][rrz_offset_y]     %d", prefix,
            setprocInfo.rrz_proc_auxi.rrz_offset_y);
  FAST_LOGD("%s[rrz_proc_auxi][rrz_usage_width]  %d", prefix,
            setprocInfo.rrz_proc_auxi.rrz_usage_width);
  FAST_LOGD("%s[rrz_proc_auxi][rrz_usage_height] %d", prefix,
            setprocInfo.rrz_proc_auxi.rrz_usage_height);
  FAST_LOGD("%s[rrz_proc_auxi][rrz_out_width]    %d", prefix,
            setprocInfo.rrz_proc_auxi.rrz_out_width);
  FAST_LOGD("%s[rrz_proc_auxi][rrz_out_height]   %d", prefix,
            setprocInfo.rrz_proc_auxi.rrz_out_height);

  // learning
  FAST_LOGD("%s[addr_me]            %p %p %p", prefix, setprocInfo.addr_me[0],
            setprocInfo.addr_me[1], setprocInfo.addr_me[2]);
  FAST_LOGD("%s[addr_ae]            %p %p %p", prefix, setprocInfo.addr_ae[0],
            setprocInfo.addr_ae[1], setprocInfo.addr_ae[2]);
  FAST_LOGD("%s[addr_rl]            %p %p %p", prefix, setprocInfo.addr_rl[0],
            setprocInfo.addr_rl[1], setprocInfo.addr_rl[2]);
  FAST_LOGD("%s[addr_lr]            %p %p %p", prefix, setprocInfo.addr_lr[0],
            setprocInfo.addr_lr[1], setprocInfo.addr_lr[2]);

  FAST_LOGD("%s[addr_mp]            %p", prefix, setprocInfo.addr_mp);
  FAST_LOGD("%s[addr_ap]            %p", prefix, setprocInfo.addr_ap);

  FAST_LOGD("%s[dac_i   #0]         %d", prefix, setprocInfo.af_main.dac_i);
  FAST_LOGD("%s[dac_v   #0]         %d", prefix, setprocInfo.af_main.dac_v);
  FAST_LOGD("%s[dac_inf #0]         %d", prefix, setprocInfo.af_main.dac_inf);
  FAST_LOGD("%s[dac_mcr #0]         %d", prefix, setprocInfo.af_main.dac_mcr);

  FAST_LOGD("%s[dac_i   #1]         %d", prefix, setprocInfo.af_auxi.dac_i);
  FAST_LOGD("%s[dac_v   #1]         %d", prefix, setprocInfo.af_auxi.dac_v);
  FAST_LOGD("%s[dac_inf #1]         %d", prefix, setprocInfo.af_auxi.dac_inf);
  FAST_LOGD("%s[dac_mcr #1]         %d", prefix, setprocInfo.af_auxi.dac_mcr);

  // ois grid
  FAST_LOGD("%s[ois_info_main][plane_num]   %u", prefix,
             setprocInfo.ois_info_main.plane_num);
  FAST_LOGD("%s[ois_info_main][ois_en]      %u", prefix,
             setprocInfo.ois_info_main.ois_en);
  FAST_LOGD("%s[ois_info_main][grid_w]      %u", prefix,
             setprocInfo.ois_info_main.grid_w);
  FAST_LOGD("%s[ois_info_main][grid_h]      %u", prefix,
             setprocInfo.ois_info_main.grid_h);
  for (size_t i = 0; i < setprocInfo.ois_info_main.plane_num; i++) {
    FAST_LOGD("%s[ois_info_main][va][%zu]     %p", prefix, i,
               setprocInfo.ois_info_main.gridIn[i]);
  }

  FAST_LOGD("%s[ois_info_auxi][plane_num]   %u", prefix,
             setprocInfo.ois_info_auxi.plane_num);
  FAST_LOGD("%s[ois_info_auxi][ois_en]      %u", prefix,
             setprocInfo.ois_info_auxi.ois_en);
  FAST_LOGD("%s[ois_info_auxi][grid_w]      %u", prefix,
             setprocInfo.ois_info_auxi.grid_w);
  FAST_LOGD("%s[ois_info_auxi][grid_h]      %u", prefix,
             setprocInfo.ois_info_auxi.grid_h);
  for (size_t i = 0; i < setprocInfo.ois_info_auxi.plane_num; i++) {
    FAST_LOGD("%s[ois_info_auxi][va][%zu]     %p", prefix, i,
               setprocInfo.ois_info_auxi.gridIn[i]);
  }

  // warping grid
  FAST_LOGD("%s[n3dWMap_auxi][plane_num]   %u", prefix,
             setprocInfo.n3dWMap_auxi.plane_num);
  for (size_t i = 0; i < setprocInfo.n3dWMap_auxi.plane_num; i++) {
    FAST_LOGD("%s[n3dWMap_auxi][va][%zu]       %p", prefix, i,
               setprocInfo.n3dWMap_auxi.va[i]);
    FAST_LOGD("%s[n3dWMap_auxi][fd][%zu]       %d", prefix, i,
               setprocInfo.n3dWMap_auxi.fd[i]);
    FAST_LOGD("%s[n3dWMap_auxi][offset][%zu]   %u", prefix, i,
               setprocInfo.n3dWMap_auxi.offset[i]);
    FAST_LOGD("%s[n3dWMap_auxi][stride][%zu]   %u", prefix, i,
               setprocInfo.n3dWMap_auxi.stride[i]);
    FAST_LOGD("%s[n3dWMap_auxi][sz][%zu]       %u", prefix, i,
               setprocInfo.n3dWMap_auxi.sz[i]);
  }

  FAST_LOG_PRINT;
}

void N3D_HAL_KERNEL::__logResultInfo(
    const char* prefix,
    const STEREO_KERNEL_RESULT_STRUCT& result) {
  if (!__LOG_ENABLED) {
    return;
  }

  FAST_LOGD("%s[out_n]       %d %d %d %d %d %d", prefix,
            result.out_n[0], result.out_n[1], result.out_n[2],
            result.out_n[3], result.out_n[4], result.out_n[5]);
  FAST_LOGD("%s[out_p]       %p %p %p %p %p %p", prefix,
            result.out_p[0], result.out_p[1], result.out_p[2],
            result.out_p[3], result.out_p[4], result.out_p[5]);
  FAST_LOGD("%s[inf_learn]   %u", prefix, result.infinity_learning_done);

  // learning result
  const auto& toSat = result.n3dToSat_dataParams;
  FAST_LOGD("%s[n3dToSat][validity]                           %d", prefix,
            toSat.validity);
  FAST_LOGD("%s[n3dToSat][sensorID_Source]                    %d", prefix,
            toSat.sensorID_Source);
  FAST_LOGD("%s[n3dToSat][sensorID_Target]                    %d", prefix,
            toSat.sensorID_Target);
  FAST_LOGD("%s[n3dToSat][is_learning_completed]              %d", prefix,
            toSat.is_learning_completed);
  FAST_LOGD("%s[n3dToSat][image_alignment][frame_number]      %d", prefix,
            toSat.image_alignment_params.frame_number);
  FAST_LOGD("%s[n3dToSat][image_alignment][request_number]    %d", prefix,
            toSat.image_alignment_params.request_number);
  FAST_LOGD("%s[n3dToSat][image_alignment][homography_type]   %d", prefix,
            toSat.image_alignment_params.homography_type);
  {
    std::ostringstream oss;
    const auto& toSatImage = toSat.image_alignment_params;
    for (size_t i = 0; i < 9; ++i) {
      oss << toSatImage.homography_ForRowMajorVectors[i] << " ";
    }
    FAST_LOGD("%s[n3dToSat][image_alignment]"
                "[homography_ForRowMajorVectors]   %s", prefix,
              oss.str().c_str());
  }
  {
    std::ostringstream oss;
    const auto& toSatImage = toSat.image_alignment_params;
    for (size_t i = 0; i < 2; ++i) {
      oss << toSatImage.disparity_direction_XY[i] << " ";
    }
    FAST_LOGD("%s[n3dToSat][image_alignment]"
                "[disparity_direction_XY]   %s", prefix,
              oss.str().c_str());
  }
  {
    const auto& toSatImage = toSat.image_alignment_params;
    FAST_LOGD("%s[n3dToSat][image_alignment]"
                "[num_disparity_samples]   %d", prefix,
              toSatImage.num_disparity_samples);
    //
    for (size_t i = 0; i < toSatImage.num_disparity_samples; ++i) {
      if (i >= N3D_TO_SAT_MAX_NUM_DISPARITY_SAMPLES) {
        break;
      }
      std::ostringstream oss;
      oss << toSatImage.disparity_samples[i].x                   << " "
          << toSatImage.disparity_samples[i].y                   << " "
          << toSatImage.disparity_samples[i].disparity_magnitude;
      FAST_LOGD("%s[n3dToSat][image_alignment]"
                "[disparity_samples][%zu]   %s", prefix, i, oss.str().c_str());
    }
  }

  FAST_LOG_PRINT;
}

};  // namespace StereoHAL
