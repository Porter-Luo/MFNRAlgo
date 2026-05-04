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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_P2GMGR_POOLENUM_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_P2GMGR_POOLENUM_H_

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

#pragma push_macro("MAKE_POOL_TABLE")
#pragma push_macro("PARSE_ENUM")
#pragma push_macro("PARSE_NAME_CASE")
#define PARSE_ENUM(id, name) id,
#define PARSE_NAME_CASE(id, name) case PoolEnum::id: return name;

// begin MAKE_POOL_TABLE define
// MUST align w/ struct PoolTable
#define MAKE_POOL_TABLE(pool)                 \
  pool(Full,            "full")               \
  pool(WMP_F1,          "f1wmp")              \
  pool(WMP_ME,          "mewmp")              \
  pool(WMP_AISEG,       "aisegwmp")           \
  pool(P1_F0,           "p1f0")               \
  pool(P1_F1,           "p1f1")               \
  pool(Odt_P1_F0,       "p1f0odt")            \
  pool(Odt_P1_F1,       "p1f1odt")            \
  pool(Odt_P1_ME,       "p1meodt")            \
  pool(Odt_AISEGMAP,    "aimapodt")           \
  pool(Odt_P1_ME_PREV,  "p1mel0prevodt")      \
  pool(Odt_WMP_F0,      "wmpf0odt")           \
  pool(Odt_WMP_F1,      "wmpf1odt")           \
  pool(Odt_WMP_ME,      "wmpmeodt")           \
  pool(Odt_BMP_F0,      "bmpf0odt")           \
  pool(Odt_BMP_F1,      "bmpf1odt")           \
  pool(Odt_WMP_AISEG,   "wmpaiodt")           \
  pool(FWME_FST,        "fstfwme")            \
  pool(MM_FST,          "mm_fst")             \
  pool(MM_MIL,          "mm_mil")             \
  pool(ME_GYRO,         "me_gyro")            \
  pool(ME_GYRO_FST,     "me_gyro_fst")        \
  pool(ME_IN,           "me_in")              \
  pool(ME_MV0,          "me_mv0")             \
  pool(ME_MV1,          "me_mv1")             \
  pool(ME_CONF,         "me_conf")            \
  pool(ME_MMAP,         "me_mmap")            \
  pool(ME_MMAP_HACK,    "me_hmmap")           \
  pool(ME_MMAP_DIP,     "me_dmmap")           \
  pool(ME_FST,          "me_fst")             \
  pool(ME_FMB0,         "me_fmb0")            \
  pool(ME_FMB1,         "me_fmb1")            \
  pool(TNR_CONF,        "tnr_conf")           \
  pool(TNR_MMAP,        "tnr_mmap")           \
  pool(IDI,             "idi")                \
  pool(WT0,             "wt0")                \
  pool(WT1,             "wt1")                \
  pool(TNR_SO,          "tnrso")              \
  pool(F0DS_WPEO,       "f0dswpeo")           \
  pool(IMG4O_F0,        "g4of0")              \
  pool(IMG4O_F1,        "g4of1")              \
  pool(IMG2O_INK,       "g2oink")             \
  pool(IMG2O_PFT,       "g2opft")             \
  pool(IMG3O_RECI,      "g3oreci")            \
  pool(CSMCSO,          "csmcso")             \
  pool(WPEO,            "wpeo")               \
  pool(WPETO,           "wpeto")              \
  pool(WPEO_F1,         "wpeof1")             \
  pool(WPEO_AISEG,      "wpeoaiseg")          \
  pool(WPEO_MEL0_F0,    "wpeomel0_f0")        \
  pool(WPEO_MEL0_F1,    "wpeomel0_f1")        \
  pool(F0_MASKO,        "f0masko")            \
  pool(IMG2O_FN,        "g2o")                \
  pool(IMG3O_FN,        "g3o")                \
  pool(TNRMO_FN,        "tnrmo")              \
  pool(VBI_FN,          "vbi")                \
  pool(DIP_STT,         "dip_stt")            \
  pool(TRAW_STT,        "traw_stt")           \
  pool(WPE_STT,         "wpe_stt")            \
  pool(DIP_TUN,         "dip_tun")            \
  pool(PMDP_TUN,        "pmdp_tun")           \
  pool(PQDIP_TUN,       "pqdip_tun")          \
  pool(ME_TUN,          "me_tun")             \
  pool(TRAW_TUN,        "traw_tun")           \
  pool(WPE_TUN,         "wpe_tun")            \
  pool(SW_HIST,         "swhist")             \
  pool(NRX,             "nrx")                \
  pool(CNRO_F0,         "cnrof0")             \
  pool(CNRO_F1,         "cnrof1")             \
  pool(BOKMO_F0,        "bokmof0")            \
  pool(BOKMO_F1,        "bokmof1")            \

// end MAKE_POOL_TABLE define

enum class PoolEnum : int {
  MAKE_POOL_TABLE(PARSE_ENUM)
};

inline const char* toName(const PoolEnum& pool) {
  switch (pool) {
  MAKE_POOL_TABLE(PARSE_NAME_CASE);
  default:  return "NA";
  }
}

#pragma pop_macro("MAKE_POOL_TABLE")
#pragma pop_macro("PARSE_ENUM")
#pragma pop_macro("PARSE_NAME_CASE")
// end Pool Enum declaration

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

using NSCam::NSCamFeature::NSFeaturePipe::P2G::PoolEnum;
namespace std {

template<>
struct hash<PoolEnum> {
  std::size_t operator() (const PoolEnum& poolEnum) const {
    using ENUM_TYPE = std::underlying_type<PoolEnum>::type;
    return static_cast<ENUM_TYPE>(poolEnum);
  }
};
}  // namespace std
#endif  // FEATURE_CORE_FEATUREPIPE_P2G_P2GMGR_POOLENUM_H_
