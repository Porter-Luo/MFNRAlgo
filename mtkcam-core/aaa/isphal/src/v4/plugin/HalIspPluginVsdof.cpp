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
#define LOG_TAG "HalIspPluginVsdof"

// For Metadata
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h>

// metadata helper
#include <public/aaa_hal_common.h>

// For systrace
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <aaa_trace.h>

// v4l2 header
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <Log_util.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <HalIspPluginVsdof.h>
#include <private/aaa_utils.h>

// feature stage
#include <tuning_mapping/cam_idx_struct_ext.h>
#include <BasicModule/auto/isp/isp_db_Type.h>

// std c++
#include <algorithm>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#define GAMMA_BIT               (14)
#define GAMMA_BASE              (1 << GAMMA_BIT)
#define GAMMA_MAX               (GAMMA_BASE - 1)
#define LUT_PRECISION           (8)
#define GAMMA_Y_Q_BIT           (GAMMA_BIT + LUT_PRECISION)
#define LEN_LUT_GAMMA           (9)     // 256 / (1 << BIT_INTERV_LUT_GAMMA) + 1
#define BIT_INTERV_LUT_GAMMA    (5)

#define BIT_MAX_IMG_SIZE    (13)  // 4k
#define BIT_ONE_NORM_BASE   (9)   // 4k

typedef struct DVSParams {
  uint32_t lut_norm_x[BIT_MAX_IMG_SIZE + 1] = {0};
  uint32_t lut_norm_y[BIT_MAX_IMG_SIZE + 1] = {0};
  uint32_t center_x                         = 0;
  uint32_t center_y                         = 0;

  std::string toStr() const {
    std::ostringstream oss;
    oss << "center(" << center_x << " " << center_y << ")";
    oss << " " << "lut_norm_x[";
    for (size_t i = 0; i < BIT_MAX_IMG_SIZE + 1; ++i) {
      oss << lut_norm_x[i];
      if (i < BIT_MAX_IMG_SIZE) {
        oss << " ";
      }
    }
    oss << "]";
    oss << "lut_norm_y[";
    for (size_t i = 0; i < BIT_MAX_IMG_SIZE + 1; ++i) {
      oss << lut_norm_y[i];
      if (i < BIT_MAX_IMG_SIZE) {
        oss << " ";
      }
    }
    oss << "]";
    return oss.str();
  }
} DVSParams;

typedef struct bok_csr {
  int32_t lut_gamma_inv[LEN_LUT_GAMMA]      = {0};
  int32_t lut_gamma_quo[LEN_LUT_GAMMA - 1]  = {0};

  std::string toStr() const {
    std::ostringstream oss;
    oss << ".lut_gamma_inv{";
    for (size_t i = 0; i < LEN_LUT_GAMMA; ++i) {
      oss << lut_gamma_inv[i];
      if (i + 1 < LEN_LUT_GAMMA) {
        oss << " ";
      }
    }
    oss << "}" << " ";
    oss << ".lut_gamma_quo{";
    for (size_t i = 0; i < LEN_LUT_GAMMA - 1; ++i) {
      oss << lut_gamma_quo[i];
      if (i + 2 < LEN_LUT_GAMMA) {
        oss << " ";
      }
    }
    oss << "}";
    return oss.str();
  }
} bok_csr;

struct BOKParams {
  // from fw
  bok_csr bok_csr;
  // from db
  std::vector<int32_t> bok_kernel;
  std::vector<int32_t> bok_rankWei;

  BOKParams() {
    bok_kernel.resize(MTK_IMG_UAPI_BOK_KERNEL);  // 675
    bok_rankWei.resize(MTK_IMG_UAPI_BOK_RANK_WEI);  // 23
  }

  BOKParams(const BOKParams& rhs) = delete;
  BOKParams& operator=(const BOKParams& rhs) = delete;

  size_t toBokTableIdxSafe(const int32_t USER_KEY) const {
    const size_t _dbKernelSize  = sizeof(isp_bokkernel_Param);  // 675*N
    const size_t _dbRankWeiSize = sizeof(isp_bokrankwei_Param);  // 23*N
    const size_t _realKernelSize  = MTK_IMG_UAPI_BOK_KERNEL * 4;
    const size_t _realRankWeiSize = MTK_IMG_UAPI_BOK_RANK_WEI * 4;

    const size_t _kernelIdx  = _dbKernelSize / _realKernelSize;
    const size_t _rankWeiIdx = _dbRankWeiSize / _realRankWeiSize;

    size_t _retIndex = 0;
    if (USER_KEY <= 0) {
      // Case1: invalid user selection, return default table
      _retIndex = 0;
    } else if (_kernelIdx <= 1) {
      // Case2: db has only one tables, return default table
      _retIndex = 0;
    } else if (USER_KEY > _kernelIdx) {
      // Case3: db has multiple tables, but user selection is out of boundary
      _retIndex = 0;
    } else {
      _retIndex = USER_KEY - 1;
    }

    return _retIndex;
  }

  std::string toStr() const {
    std::ostringstream oss;
    oss << ".bok_kernel{";
    for (size_t i = 0; i < bok_kernel.size(); i++) {
      oss << bok_kernel[i];
      if (i + 1 < bok_kernel.size()) {
        oss << " ";
      }
    }
    oss << "}" << " ";
    oss << ".bok_rankWei{";
    for (size_t i = 0; i < bok_rankWei.size(); i++) {
      oss << bok_rankWei[i];
      if (i + 1 < bok_rankWei.size()) {
        oss << " ";
      }
    }
    oss << "}";
    return bok_csr.toStr() + " " + oss.str();
  }
};

template <typename T>
T clip_bit(const T p, const int32_t bit) {
  if (p >= (1 << bit)) {
    return static_cast<T>((1 << bit) - 1);
  } else if (p < 0) {
    return static_cast<T>(0);
  } else {
    return p;
  }
}

inline void fw_dvs(const int32_t width, const int32_t height, DVSParams& dvs) {
  // Fixed as 2
  const int32_t c_dvs_occ_hist_norm_shift = 2;

  dvs.center_x = clip_bit(width >> 1, BIT_MAX_IMG_SIZE);
  dvs.center_y = clip_bit(height >> 1, BIT_MAX_IMG_SIZE);

  // build table for norm
  float one_norm_idx_max = (1 << BIT_ONE_NORM_BASE) - 1;

  // 1-norm: [-index_max, index_max]
  for (int i = 0; i < BIT_MAX_IMG_SIZE + 1; i++) {
    dvs.lut_norm_x[i] = clip_bit(
      static_cast<uint32_t>(round(
                              pow(static_cast<float>(((1 << i) - 1)) /
                                  static_cast<float>((width / 3)), 2)
                              * one_norm_idx_max)),
                            BIT_ONE_NORM_BASE + c_dvs_occ_hist_norm_shift);
  }

  for (int i = 0; i < BIT_MAX_IMG_SIZE + 1; i++) {
    dvs.lut_norm_y[i] = clip_bit(
      static_cast<uint32_t>(round(
                              pow(static_cast<float>(((1 << i) - 1)) /
                                  static_cast<float>((height / 3)), 2)
                              * one_norm_idx_max)),
                            BIT_ONE_NORM_BASE + c_dvs_occ_hist_norm_shift);
  }
}

inline void fw_bok(const double gamma, bok_csr& bok) {
  const int32_t in_bit = 8;
  const int32_t out_bit = GAMMA_BIT;
  const int32_t tbl_entry = (1 << in_bit);
  const int32_t boost_th1 = 0;
  const int32_t boost_shift = 0;
  const int32_t boost_max = GAMMA_MAX;
  const int32_t gamma_max1 = boost_max;
  const int32_t boost_base = boost_max;

  std::vector<int32_t> gamma_table1(tbl_entry + 1);
  for (int i = 0; i <= tbl_entry; i++) {
    gamma_table1[i] = i;
  }

  if (gamma > 10) {
    for (int i = boost_th1; i < tbl_entry; i++) {
      gamma_table1[i] = i +
        pow((i - boost_th1),
            static_cast<float>(gamma / 10.0f)) * gamma_max1 /
            pow(static_cast<float>(tbl_entry - boost_th1),
                static_cast<float>(gamma / 10.0f));
    }
    for (int i = 0; i <= tbl_entry; i++) {
      gamma_table1[i] = std::min(boost_max, gamma_table1[i]);
    }
    // shift boost table
    for (int i = 1; i < tbl_entry - boost_shift; i++) {
      gamma_table1[i] = gamma_table1[i + boost_shift];
    }
    gamma_table1[tbl_entry] = boost_max;
  } else {
    for (int i = 0; i <= tbl_entry; i++) {
      gamma_table1[i] = i * boost_max / 256;
    }
  }

  for (int i = 0; i < LEN_LUT_GAMMA; i++) {
    bok.lut_gamma_inv[i] = gamma_table1[i * (1 << BIT_INTERV_LUT_GAMMA)];
    if (i) {
      int q = (bok.lut_gamma_inv[i] - bok.lut_gamma_inv[i - 1]);
      if (q) {
        bok.lut_gamma_quo[i - 1] = static_cast<int32_t>((1 << GAMMA_Y_Q_BIT) +
                                                        (round(q / 2))) / q;
      } else {
        bok.lut_gamma_quo[i - 1] = 0;
      }
    }
  }

  // clip results
  for (int i = 0; i < LEN_LUT_GAMMA; i++) {
    bok.lut_gamma_inv[i] = clip_bit(bok.lut_gamma_inv[i], GAMMA_BIT);
    if (i) {
      bok.lut_gamma_quo[i - 1] = clip_bit(bok.lut_gamma_quo[i - 1],
                                          GAMMA_Y_Q_BIT);
    }
  }
}

inline void fill_dvs(const DVSParams& dvs, mtk_img_uapi_regmap_raw_dvs& _dvs) {
#define FILL(reg, field, value) \
  _dvs.reg.bits.field = value

  FILL(DVS_DVS_OCC_HIST0, DVS_c_dvs_occ_center_x, dvs.center_x);
  FILL(DVS_DVS_OCC_HIST0, DVS_c_dvs_occ_center_y, dvs.center_y);

  FILL(DVS_DVS_OCC_HIST4, DVS_c_dvs_occ_lut_norm_x00, dvs.lut_norm_x[0]);
  FILL(DVS_DVS_OCC_HIST4, DVS_c_dvs_occ_lut_norm_x01, dvs.lut_norm_x[1]);
  FILL(DVS_DVS_OCC_HIST5, DVS_c_dvs_occ_lut_norm_x02, dvs.lut_norm_x[2]);
  FILL(DVS_DVS_OCC_HIST5, DVS_c_dvs_occ_lut_norm_x03, dvs.lut_norm_x[3]);
  FILL(DVS_DVS_OCC_HIST6, DVS_c_dvs_occ_lut_norm_x04, dvs.lut_norm_x[4]);
  FILL(DVS_DVS_OCC_HIST6, DVS_c_dvs_occ_lut_norm_x05, dvs.lut_norm_x[5]);
  FILL(DVS_DVS_OCC_HIST7, DVS_c_dvs_occ_lut_norm_x06, dvs.lut_norm_x[6]);
  FILL(DVS_DVS_OCC_HIST7, DVS_c_dvs_occ_lut_norm_x07, dvs.lut_norm_x[7]);
  FILL(DVS_DVS_OCC_HIST8, DVS_c_dvs_occ_lut_norm_x08, dvs.lut_norm_x[8]);
  FILL(DVS_DVS_OCC_HIST8, DVS_c_dvs_occ_lut_norm_x09, dvs.lut_norm_x[9]);
  FILL(DVS_DVS_OCC_HIST9, DVS_c_dvs_occ_lut_norm_x10, dvs.lut_norm_x[10]);
  FILL(DVS_DVS_OCC_HIST9, DVS_c_dvs_occ_lut_norm_x11, dvs.lut_norm_x[11]);
  FILL(DVS_DVS_OCC_HIST10, DVS_c_dvs_occ_lut_norm_x12, dvs.lut_norm_x[12]);
  FILL(DVS_DVS_OCC_HIST10, DVS_c_dvs_occ_lut_norm_x13, dvs.lut_norm_x[13]);

  FILL(DVS_DVS_OCC_HIST11, DVS_c_dvs_occ_lut_norm_y00, dvs.lut_norm_y[0]);
  FILL(DVS_DVS_OCC_HIST11, DVS_c_dvs_occ_lut_norm_y01, dvs.lut_norm_y[1]);
  FILL(DVS_DVS_OCC_HIST12, DVS_c_dvs_occ_lut_norm_y02, dvs.lut_norm_y[2]);
  FILL(DVS_DVS_OCC_HIST12, DVS_c_dvs_occ_lut_norm_y03, dvs.lut_norm_y[3]);
  FILL(DVS_DVS_OCC_HIST13, DVS_c_dvs_occ_lut_norm_y04, dvs.lut_norm_y[4]);
  FILL(DVS_DVS_OCC_HIST13, DVS_c_dvs_occ_lut_norm_y05, dvs.lut_norm_y[5]);
  FILL(DVS_DVS_OCC_HIST14, DVS_c_dvs_occ_lut_norm_y06, dvs.lut_norm_y[6]);
  FILL(DVS_DVS_OCC_HIST14, DVS_c_dvs_occ_lut_norm_y07, dvs.lut_norm_y[7]);
  FILL(DVS_DVS_OCC_HIST15, DVS_c_dvs_occ_lut_norm_y08, dvs.lut_norm_y[8]);
  FILL(DVS_DVS_OCC_HIST15, DVS_c_dvs_occ_lut_norm_y09, dvs.lut_norm_y[9]);
  FILL(DVS_DVS_OCC_HIST16, DVS_c_dvs_occ_lut_norm_y10, dvs.lut_norm_y[10]);
  FILL(DVS_DVS_OCC_HIST16, DVS_c_dvs_occ_lut_norm_y11, dvs.lut_norm_y[11]);
  FILL(DVS_DVS_OCC_HIST17, DVS_c_dvs_occ_lut_norm_y12, dvs.lut_norm_y[12]);
  FILL(DVS_DVS_OCC_HIST17, DVS_c_dvs_occ_lut_norm_y13, dvs.lut_norm_y[13]);

#undef FILL
}

inline void fill_bok(const bool LOG_ENABLED,
                     const BOKParams& bok, mtk_img_uapi_regmap_raw_bok& _bok) {
#define FILL(reg, field, value)                      \
  {                                                  \
    _bok.reg.bits.field = value;                     \
    if (LOG_ENABLED) {                               \
      std::stringstream oss;                         \
      oss << "."#field"=" << _bok.reg.bits.field;    \
      HAL_LLI1("%s", oss.str().c_str());             \
    }                                                \
  }

#define FILL_ARRAY(reg, field, values)                                   \
  {                                                                      \
    memcpy(&_bok.reg[0], &values[0], sizeof(_bok.reg));                  \
    if (LOG_ENABLED) {                                                   \
      const size_t TABLE_LENGTH = sizeof(_bok.reg)/sizeof(_bok.reg[0]);  \
      for (size_t i = 0; i < TABLE_LENGTH; ++i) {                        \
        std::stringstream oss;                                           \
        oss << "."#reg"[" << i << "]" << "=" << _bok.reg[i].bits.field;  \
        if (i + 1 < TABLE_LENGTH) {                                      \
          oss << " ";                                                    \
        }                                                                \
        HAL_LLI1("%s", oss.str().c_str());                               \
      }                                                                  \
    }                                                                    \
  }

  FILL(BOK_GAMMA_INV0, BOK_GAMMA_INV00, bok.bok_csr.lut_gamma_inv[0]);
  FILL(BOK_GAMMA_INV0, BOK_GAMMA_INV01, bok.bok_csr.lut_gamma_inv[1]);
  FILL(BOK_GAMMA_INV1, BOK_GAMMA_INV02, bok.bok_csr.lut_gamma_inv[2]);
  FILL(BOK_GAMMA_INV1, BOK_GAMMA_INV03, bok.bok_csr.lut_gamma_inv[3]);
  FILL(BOK_GAMMA_INV2, BOK_GAMMA_INV04, bok.bok_csr.lut_gamma_inv[4]);
  FILL(BOK_GAMMA_INV2, BOK_GAMMA_INV05, bok.bok_csr.lut_gamma_inv[5]);
  FILL(BOK_GAMMA_INV3, BOK_GAMMA_INV06, bok.bok_csr.lut_gamma_inv[6]);
  FILL(BOK_GAMMA_INV3, BOK_GAMMA_INV07, bok.bok_csr.lut_gamma_inv[7]);
  FILL(BOK_GAMMA_INV4, BOK_GAMMA_INV08, bok.bok_csr.lut_gamma_inv[8]);

  FILL(BOK_GAMMA_QUO0, BOK_GAMMA_QUO00, bok.bok_csr.lut_gamma_quo[0]);
  FILL(BOK_GAMMA_QUO1, BOK_GAMMA_QUO01, bok.bok_csr.lut_gamma_quo[1]);
  FILL(BOK_GAMMA_QUO2, BOK_GAMMA_QUO02, bok.bok_csr.lut_gamma_quo[2]);
  FILL(BOK_GAMMA_QUO3, BOK_GAMMA_QUO03, bok.bok_csr.lut_gamma_quo[3]);
  FILL(BOK_GAMMA_QUO4, BOK_GAMMA_QUO04, bok.bok_csr.lut_gamma_quo[4]);
  FILL(BOK_GAMMA_QUO5, BOK_GAMMA_QUO05, bok.bok_csr.lut_gamma_quo[5]);
  FILL(BOK_GAMMA_QUO6, BOK_GAMMA_QUO06, bok.bok_csr.lut_gamma_quo[6]);
  FILL(BOK_GAMMA_QUO7, BOK_GAMMA_QUO07, bok.bok_csr.lut_gamma_quo[7]);

  FILL_ARRAY(BOK_KERNEL,   BOK_KERNEL0,   bok.bok_kernel);
  FILL_ARRAY(BOK_RANK_WEI, BOK_RANK_WEI0, bok.bok_rankWei);

#undef FILL_ARRAY
#undef FILL
}

static mtk::ispcf::HalIspPluginVsdofFactory pluginFactory;

static std::set<mtk::ispcf::Tup> g_select_method = {
#define MAKE_STAGE(name) \
  std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_bayerbayer, name),     \
  std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_eis_bayerbayer, name), \
  std::make_tuple(NSIspTuning::EFeature_Video_vsdof_bayerbayer, name),       \
  std::make_tuple(NSIspTuning::EFeature_Video_vsdof_eis_bayerbayer, name),   \

  MAKE_STAGE(NSIspTuning::EStage_TR_FE1_M)
  MAKE_STAGE(NSIspTuning::EStage_TR_FE1_S)
  MAKE_STAGE(NSIspTuning::EStage_TR_FE2_M)
  MAKE_STAGE(NSIspTuning::EStage_TR_FE2_S)
  MAKE_STAGE(NSIspTuning::EStage_WPE_DPEI_M)
  MAKE_STAGE(NSIspTuning::EStage_WPE_DPEI_S)
  MAKE_STAGE(NSIspTuning::EStage_DVS)
  MAKE_STAGE(NSIspTuning::EStage_DVP)
  MAKE_STAGE(NSIspTuning::EStage_DVGF)
  MAKE_STAGE(NSIspTuning::EStage_P2_MS_F1_BOK)
  MAKE_STAGE(NSIspTuning::EStage_P2_MS_F1_PFT_BOK)
  MAKE_STAGE(NSIspTuning::EStage_P2_MS_F1_CSMCS_BOK)
  MAKE_STAGE(NSIspTuning::EStage_P2_MS_F1_PFT_CSMCS_BOK)
  MAKE_STAGE(NSIspTuning::EStage_P2_MS_F1_VLPNR_BOK)
  MAKE_STAGE(NSIspTuning::EStage_P2_MS_B1_BOK)
  MAKE_STAGE(NSIspTuning::EStage_P2_MS_F1_VLPNR_CSMCS_BOK)
  MAKE_STAGE(NSIspTuning::EStage_P2_MS_B1_VLPNR_BOK)
  MAKE_STAGE(NSIspTuning::EStage_WPE_P2_MS_F0_BOK)
  MAKE_STAGE(NSIspTuning::EStage_WPE_P2_PQDIP_MS_F0_BOK)
  MAKE_STAGE(NSIspTuning::EStage_P2_MS_F0_VLPNR_BOK)
  MAKE_STAGE(NSIspTuning::EStage_P2_PQDIP_MS_F0_VLPNR_BOK)

#undef MAKE_STAGE
};

mtk::ispcf::HalIspPluginVsdof::HalIspPluginVsdof(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method, LOG_TAG),
    m_had_hist(false),
    m_had_bfme(false),
    m_had_db(false) {
  m_logEn = mtk::isphal::GET_PROP("vendor.debug.pluginvsdof.log", 0);
  m_bok_f1_gamma = mtk::isphal::GET_PROP(
                     "vendor.debug.pluginvsdof.bokeh.f1.gamma", m_bok_f1_gamma);
  m_bok_f0_gamma = mtk::isphal::GET_PROP(
                     "vendor.debug.pluginvsdof.bokeh.f0.gamma", m_bok_f0_gamma);
  m_bok_kernel_shape = mtk::isphal::GET_PROP(
                         "vendor.debug.pluginvsdof.bokeh.kernel.shape",
                          m_bok_kernel_shape);

  HAL_LLI1("ctor, this:%p {.f1_gamma=%.2f .f0_gamma=%.2f .shape=%d}",
            this, m_bok_f1_gamma, m_bok_f0_gamma, m_bok_kernel_shape);
}

mtk::ispcf::HalIspPluginVsdof::~HalIspPluginVsdof() {
  HAL_LLI1("dtor:%p", this);
}

std::shared_ptr<mtk::ispcf::IHalIspPlugin>
mtk::ispcf::HalIspPluginVsdofFactory::createPlugin(int32_t sensor_idx) {
  return std::make_shared<mtk::ispcf::HalIspPluginVsdof>(sensor_idx);
}

bool mtk::ispcf::HalIspPluginVsdof::doImgSysPreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys __unused,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics __unused,
  const mtk::isphal::IspTuningBufferP2& tuning_data __unused,
  std::pair<std::string,
            std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>*
    result __unused) {
  int64_t _feature = -1;
  NSCam::IMetadata* halMeta =
    const_cast<NSCam::IMetadata*>(control_from_camsys.halMeta);
  {
    int resultHalMeta =
    halMeta->burstRead([&](const NSCam::IMetadata::BurstEntry& entry) {
      int err = 0;

      err |= entry.readEntry<int64_t>(MTK_TUNING_FEATURE_STREAMING_HINT,
                                      _feature);
      return err;
    });
  }
  // First frame must be streaming. Cache hint
  if (m_first_frame_feature_hint == -1) {
    // This should not be happenned. Error handling
    if (_feature == -1) {
      _feature = (tuning_control.action == NSIspTuning::EAction_Preview)
                  ? NSIspTuning::EFeature_Preview_vsdof_bayerbayer  // 7
                  : NSIspTuning::EFeature_Video_vsdof_bayerbayer;   // 18
    }
    m_first_frame_feature_hint = _feature;
    HAL_LLD1("init feature hint %ld", _feature);
  }
  // Override feature hint when capture and streaming at the same time
  if (_feature == -1) {
    halMeta->burstWrite([&](NSCam::IMetadata::BurstEntry& entry) {
      entry.writeEntry<int64_t>(MTK_TUNING_FEATURE_STREAMING_HINT,
                                m_first_frame_feature_hint);
    });
    HAL_LLD1("override feature hint %ld", m_first_frame_feature_hint);
  }
  return true;
}

bool mtk::ispcf::HalIspPluginVsdof::doImgSysPostProc(
  const mtk_halisp_metaset& control_from_camsys __unused,
  const mtk_halisp_metaset& control_imgsys __unused,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics __unused,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& exif __unused,
  const mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  auto reg = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
    tuning_data.p2_meta_buffer.getVa());

  // doFePostProc(tuning_control.stage,
  //              reg->prot.dfe_t1);
  doWpePostProc(tuning_control.stage,
                reg->prot.wpe_e1a, reg->prot.wpe_e1b, reg->prot.wpe_e1c);
  doDvsPostProc(tuning_control.stage, tuning_control.action,
                reg->prot.dvs_e1);
  doDvpPostProc(tuning_control.stage, tuning_control.action,
                reg->prot.dvp_e1);
  doDvgfPostProc(tuning_control.stage, tuning_control.action,
                 reg->prot.dvgf_e1);
  doBokF1PostProc(tuning_control.stage,
                  imgsys_info,
                  reg->prot.bok_d1);
  doBokF0PostProc(tuning_control.stage,
                  imgsys_info,
                  reg->prot.bok_d1);

  HAL_LLD2_IF(m_logEn, "stage:%u", tuning_control.stage);
  return true;
}

bool mtk::ispcf::HalIspPluginVsdof::doFePostProc(
    const uint32_t stage,
    mtk_img_uapi_regmap_raw_dfe& fe) {
  // TODO(MTK): hardcode to avoid hw hang
  if (stage == NSIspTuning::EStage_TR_FE1_M ||
      stage == NSIspTuning::EStage_TR_FE1_S) {
    fe.DFE_FE_CTRL1.bits.DFE_MODE = 1;
  } else if (stage == NSIspTuning::EStage_TR_FE2_M ||
             stage == NSIspTuning::EStage_TR_FE2_S) {
    fe.DFE_FE_CTRL1.bits.DFE_MODE = 2;
  }
  return true;
}

bool mtk::ispcf::HalIspPluginVsdof::doWpePostProc(
    const uint32_t stage,
    mtk_img_uapi_regmap_raw_wpe& _wpe_a,
    mtk_img_uapi_regmap_raw_wpe& _wpe_b,
    mtk_img_uapi_regmap_raw_wpe& _wpe_c) {
  if (stage == NSIspTuning::EStage_TR_FE1_M ||
      stage == NSIspTuning::EStage_TR_FE1_S ||
      stage == NSIspTuning::EStage_WPE_DPEI_M ||
      stage == NSIspTuning::EStage_WPE_DPEI_S) {
#define FILL(reg, field, value) \
  _wpe_a.reg.bits.field = value; \
  _wpe_b.reg.bits.field = value; \
  _wpe_c.reg.bits.field = value

    FILL(WPE_TOP_CTL_FMT_SEL, WPE_TOP_MSK_INV_EN, 1);

    if (stage == NSIspTuning::EStage_TR_FE1_M ||
        stage == NSIspTuning::EStage_TR_FE1_S) {
      FILL(WPE_PSP_BORDER, WPE_PSP_PAD_VAL_Y, 1);
      FILL(WPE_PSP_BORDER, WPE_PSP_PAD_EN, 0);
      FILL(WPE_PSP_BORDER2, WPE_PSP_PAD_VAL_U, 0);
      FILL(WPE_PSP_BORDER2, WPE_PSP_PAD_VAL_V, 0);
      FILL(WPE_PSP_BORDER_MAP, WPE_PSP_PAD_MAP_Y, 0);
      FILL(WPE_PSP_BORDER_MAP, WPE_PSP_PAD_MAP_U, 0);
      FILL(WPE_PSP_BORDER_MAP2, WPE_PSP_PAD_MAP_V, 0);
    }
  }
#undef FILL

  return true;
}

bool mtk::ispcf::HalIspPluginVsdof::doDvsPostProc(
    const uint32_t stage, const uint32_t action,
    mtk_img_uapi_regmap_raw_dvs& _dvs) {
  if (stage == NSIspTuning::EStage_DVS) {
#define FILL(reg, field, value) \
  _dvs.reg.bits.field = value

    const auto pSize = IStereoSizeProvider::getInstance();
    const auto scenario = (action == NSIspTuning::EAction_Preview)
                            ? StereoHAL::eSTEREO_SCENARIO_PREVIEW
                            : StereoHAL::eSTEREO_SCENARIO_RECORD;
    StereoHAL::StereoArea area = pSize->getBufferSize(E_MV_Y, scenario);
    NSCam::MSize contentSize = area.contentSize();

    StereoHAL::StereoArea nocArea = pSize->getBufferSize(E_NOC, scenario);
    NSCam::MSize nocContentSize = nocArea.contentSize();

    FILL(DVS_DVS_SRC_01, DVS_c_frm_width,   area.size.w);
    FILL(DVS_DVS_SRC_01, DVS_c_frm_height,  area.size.h);
    FILL(DVS_DVS_SRC_02, DVS_c_eng_width,   area.size.w - area.startPt.x);
    FILL(DVS_DVS_SRC_02, DVS_c_eng_height,  contentSize.h);
    FILL(DVS_DVS_SRC_03, DVS_c_eng_start_y, area.startPt.y);
    FILL(DVS_DVS_SRC_03, DVS_c_l_eng_start_x, area.startPt.x);
    FILL(DVS_DVS_SRC_03, DVS_c_r_eng_start_x, 0);
    FILL(DVS_DVS_SRC_04, DVS_c_occ_width, contentSize.w);
    FILL(DVS_DVS_SRC_04, DVS_c_occ_start_x, area.startPt.x);
    FILL(DVS_DVS_SRC_28, DVS_c_out_adj_width, nocContentSize.w);
    FILL(DVS_DVS_SRC_28, DVS_c_out_adj_height, nocContentSize.h);
    FILL(DVS_DVS_DRAM_PITCH, DVS_c_dram_out_pitch, nocArea.size.w);
    FILL(DVS_DVS_DRAM_PITCH, DVS_c_dram_pxl_pitch, area.size.w);

#undef FILL

    // histogram center point
    DVSParams dvs;
    fw_dvs(contentSize.w, contentSize.h, dvs);
    fill_dvs(dvs, _dvs);

    HAL_LLD2_IF(m_logEn, "stage:%u %s", stage, dvs.toStr().c_str());
  }
  return true;
}

bool mtk::ispcf::HalIspPluginVsdof::doDvpPostProc(
    const uint32_t stage, const uint32_t action,
    mtk_img_uapi_regmap_raw_dvp& _dvp) {
  if (stage == NSIspTuning::EStage_DVP) {
#define FILL(reg, field, value) \
  _dvp.reg.bits.field = value

    const auto pSize = IStereoSizeProvider::getInstance();
    const auto scenario = (action == NSIspTuning::EAction_Preview)
                            ? StereoHAL::eSTEREO_SCENARIO_PREVIEW
                            : StereoHAL::eSTEREO_SCENARIO_RECORD;
    StereoHAL::StereoArea area = pSize->getBufferSize(E_NOC, scenario, false);
    NSCam::MSize contentSize = area.contentSize();

    FILL(DVP_DVP_SRC_00, DVP_c_eng_width,   contentSize.w);
    FILL(DVP_DVP_SRC_00, DVP_c_eng_height,  contentSize.h);
    FILL(DVP_DVP_SRC_01, DVP_c_frm_width,   contentSize.w);
    FILL(DVP_DVP_SRC_01, DVP_c_frm_height,  contentSize.h);
    FILL(DVP_DVP_SRC_02, DVP_c_eng_start_x, area.startPt.x);
    FILL(DVP_DVP_SRC_02, DVP_c_eng_start_y, area.startPt.y);

#undef FILL
  }
  return true;
}

bool mtk::ispcf::HalIspPluginVsdof::doDvgfPostProc(
    const uint32_t stage, const uint32_t action,
    mtk_img_uapi_regmap_raw_dvgf& _dvgf) {
  if (stage == NSIspTuning::EStage_DVGF) {
#define FILL(reg, field, value) \
  _dvgf.reg.bits.field = value

    const auto pSize = IStereoSizeProvider::getInstance();
    const auto scenario = (action == NSIspTuning::EAction_Preview)
                            ? StereoHAL::eSTEREO_SCENARIO_PREVIEW
                            : StereoHAL::eSTEREO_SCENARIO_RECORD;
    StereoHAL::StereoArea area = pSize->getBufferSize(E_DMBG, scenario, false);
    NSCam::MSize contentSize = area.contentSize();

    FILL(DVGF_DVGF_SRC_00, DVGF_c_eng_width,   contentSize.w);
    FILL(DVGF_DVGF_SRC_00, DVGF_c_eng_height,  contentSize.h);
    FILL(DVGF_DVGF_SRC_01, DVGF_c_frm_width,   contentSize.w);
    FILL(DVGF_DVGF_SRC_01, DVGF_c_frm_height,  contentSize.h);
    FILL(DVGF_DVGF_SRC_02, DVGF_c_eng_start_x, area.startPt.x);
    FILL(DVGF_DVGF_SRC_02, DVGF_c_eng_start_y, area.startPt.y);

#undef FILL
  }
  return true;
}

bool mtk::ispcf::HalIspPluginVsdof::doBokF0PostProc(
    const uint32_t stage,
    const mtk::isphal::v1_0::IspImgSysControl& imgsys_info,
    mtk_img_uapi_regmap_raw_bok& _bok) {
  if (stage == NSIspTuning::EStage_WPE_P2_MS_F0_BOK ||
      stage == NSIspTuning::EStage_WPE_P2_PQDIP_MS_F0_BOK ||
      stage == NSIspTuning::EStage_P2_MS_F0_VLPNR_BOK ||
      stage == NSIspTuning::EStage_P2_PQDIP_MS_F0_VLPNR_BOK) {
    BOKParams bok;
    {
      getBokKernel(imgsys_info.rMapping_Info_with_sys_info,
                   bok.bok_kernel, bok.toBokTableIdxSafe(m_bok_kernel_shape));
      getBokRankWei(imgsys_info.rMapping_Info_with_sys_info,
                   bok.bok_rankWei, bok.toBokTableIdxSafe(m_bok_kernel_shape));
      fw_bok(m_bok_f0_gamma, bok.bok_csr);
    }
    {
      fill_bok(m_logEn, bok, _bok);
    }

    HAL_LLD2_IF(m_logEn, "stage:%u %s", stage, bok.toStr().c_str());
  }
  return true;
}

bool mtk::ispcf::HalIspPluginVsdof::doBokF1PostProc(
    const uint32_t stage,
    const mtk::isphal::v1_0::IspImgSysControl& imgsys_info,
    mtk_img_uapi_regmap_raw_bok& _bok) {
  if (stage == NSIspTuning::EStage_P2_MS_F1_BOK ||
      stage == NSIspTuning::EStage_P2_MS_F1_PFT_BOK ||
      stage == NSIspTuning::EStage_P2_MS_F1_CSMCS_BOK ||
      stage == NSIspTuning::EStage_P2_MS_F1_PFT_CSMCS_BOK ||
      stage == NSIspTuning::EStage_P2_MS_F1_VLPNR_BOK ||
      stage == NSIspTuning::EStage_P2_MS_F1_VLPNR_CSMCS_BOK ||
      stage == NSIspTuning::EStage_P2_MS_B1_BOK ||
      stage == NSIspTuning::EStage_P2_MS_B1_VLPNR_BOK) {
    // TODO(MTK): workaround to prevent hw hang
    _bok.BOK_BOK_CTRL4.bits.BOK_BLEND_UP_EN = 0;

    BOKParams bok;
    {
      getBokKernel(imgsys_info.rMapping_Info_with_sys_info,
                   bok.bok_kernel, bok.toBokTableIdxSafe(m_bok_kernel_shape));
      getBokRankWei(imgsys_info.rMapping_Info_with_sys_info,
                    bok.bok_rankWei, bok.toBokTableIdxSafe(m_bok_kernel_shape));
      fw_bok(m_bok_f1_gamma, bok.bok_csr);
    }
    {
      fill_bok(m_logEn, bok, _bok);
    }

    HAL_LLD2_IF(m_logEn, "stage:%u %s", stage, bok.toStr().c_str());
  }
  return true;
}

void mtk::ispcf::HalIspPluginVsdof::getBokKernel(
    const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& query,
    std::vector<int32_t>& params,
    const size_t tableIndex) {
  isp_bokkernel_Param paramTable;

  retrieveDbParams(query,
                   EModuleDB_bok_kernel,
                   sizeof(isp_bokkernel_Param),
                   static_cast<void*>(&paramTable));

  size_t offset = MTK_IMG_UAPI_BOK_KERNEL * tableIndex;  // 675*N
  if (offset > (sizeof(paramTable.BOK_KERNEL0) /
                sizeof(paramTable.BOK_KERNEL0[0]) - 1)) {
    offset = 0;
  }

  auto _p = std::memcpy(&params[0],
                        &paramTable.BOK_KERNEL0[offset],
                         params.size() * sizeof(params[0]));

  return;
}

void mtk::ispcf::HalIspPluginVsdof::getBokRankWei(
    const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& query,
    std::vector<int32_t>& params,
    const size_t tableIndex) {
  isp_bokrankwei_Param paramTable;

  retrieveDbParams(query,
                   EModuleDB_bok_rank_wei,
                   sizeof(isp_bokrankwei_Param),
                   static_cast<void*>(&paramTable));

  size_t offset = MTK_IMG_UAPI_BOK_RANK_WEI * tableIndex;  // 23*N
  if (offset > (sizeof(paramTable.BOK_RANK_WEI0) /
                sizeof(paramTable.BOK_RANK_WEI0[0]) - 1)) {
    offset = 0;
  }

  auto _p = std::memcpy(&params[0],
                        &paramTable.BOK_RANK_WEI0[offset],
                         params.size() * sizeof(params[0]));

  return;
}

void mtk::ispcf::HalIspPluginVsdof::retrieveDbParams(
      const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& query,
      const NSIspTuning::EModuleDB_T dbKey,
      const size_t dbSize,
      void* dbParams) {
  MINT32 m_sensor_dev = NS3Av3::mapSensorIdxToDev(m_sensor_idx);
  if (m_sensor_dev < 0) {
    HAL_LLE1("get sensor dev id from mapSensorIdxToDev() using idx(%d) failed",
             m_sensor_idx);
  }
  auto m_tuning_provider =
        mtk::isphal::v1::ITuningDataProvider::createInstance(
                        m_sensor_idx, m_sensor_dev, 0);

  m_tuning_provider->readDataForFeature(dbParams, dbSize, dbKey, query);
  return;
}
