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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_SFPDATAID_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_SFPDATAID_H_

#include <cstdint>
#include <utility>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

#pragma push_macro("DO_ENUMERATE")
#pragma push_macro("TO_ENUM")
#pragma push_macro("TO_NAME")

#define TO_ENUM(id, str) id,
#define TO_USING(id, str) static constexpr const ID id = ID::id;
#define TO_NAME(id, str) case id: return str;
// BEGIN enum define
#define DO_ENUMERATE(parser)                            \
  parser(ID_INVALID, "invalid")                         \
  parser(ID_ROOT_ENQUE, "root_enque")                   \
  parser(ID_ROOT_TO_PRETPI, "root_to_pretpi")           \
  parser(ID_PRETPI_TO_WARP_P, "pretpi_to_warp_p")       \
  parser(ID_PRETPI_TO_WARP_R, "pretpi_to_warp_r")       \
  parser(ID_PRETPI_TO_WARP, "pretpi_to_warp")           \
  parser(ID_PRETPI_TO_EIS, "pretpi_to_eis")             \
  parser(ID_PRETPI_TO_HELPER, "pretpi_to_helper")       \
  parser(ID_ROOT_TO_P2G, "root_to_p2g")                 \
  parser(ID_ROOT_TO_P2G_A, "root_to_p2g_a")             \
  parser(ID_ROOT_TO_P2G_B, "root_to_p2g_b")             \
  parser(ID_ROOT_TO_DEPTH, "root_to_depth")             \
  parser(ID_ROOT_TO_TOF, "root_to_tof")                 \
  parser(ID_ROOT_TO_EIS, "root_to_eis")                 \
  parser(ID_P2A_TO_EIS, "p2a_to_eis")                   \
  parser(ID_P2G_TO_WARP_P, "p2g_to_warp_p")             \
  parser(ID_P2G_TO_WARP_R, "p2g_to_warp_r")             \
  parser(ID_P2G_TO_EIS_P2DONE, "p2g_to_eis")            \
  parser(ID_P2G_TO_PMDP, "p2g_to_pmdp")                 \
  parser(ID_P2G_TO_HELPER, "p2g_to_helper")             \
  parser(ID_P2G_TO_BOKEH, "p2g_to_bokeh")               \
  parser(ID_P2G_TO_ME, "p2g_to_me")                     \
  parser(ID_P2G_TO_DS, "p2g_to_ds")                     \
  parser(ID_P2G_TO_DIP, "p2g_to_dip")                   \
  parser(ID_ME_TO_DS, "me_to_ds")                       \
  parser(ID_DS_TO_DIP, "ds_to_dip")                     \
  parser(ID_DEPTH_TO_HELPER, "depth_to_helper")         \
  parser(ID_BOKEH_TO_HELPER, "bokeh_to_helper")         \
  parser(ID_WARP_TO_HELPER, "warp_to_helper")           \
  parser(ID_ASYNC_TO_HELPER, "async_to_helper")         \
  parser(ID_DISP_TO_HELPER, "disp_to_helper")           \
  parser(ID_APP_TO_HELPER, "app_to_helper")             \
  parser(ID_HELPER_TO_ASYNC, "helper_to_async")         \
  parser(ID_EIS_TO_P2G, "eis_to_p2g")                   \
  parser(ID_EIS_TO_P2G_P, "eis_to_p2g_p")               \
  parser(ID_EIS_TO_P2G_R, "eis_to_p2g_r")               \
  parser(ID_EIS_TO_WARP, "eis_to_warp")                 \
  parser(ID_EIS_TO_WARP_P, "eis_to_warp_p")             \
  parser(ID_EIS_TO_WARP_R, "eis_to_warp_r")             \
  parser(ID_EIS_TO_DEPTHPOST_A, "eis_to_depth_post_a")  \
  parser(ID_EIS_TO_DEPTHPOST_B, "eis_to_depth_post_b")  \
  parser(ID_P2G_TO_VENDOR_FULLIMG, "p2g_to_tpi")        \
  parser(ID_BOKEH_TO_VENDOR_FULLIMG, "bokeh_to_tpi")    \
  parser(ID_BOKEH_TO_WARP_P_FULLIMG, "bokeh_to_warp_p") \
  parser(ID_BOKEH_TO_WARP_R_FULLIMG, "bokeh_to_warp_r") \
  parser(ID_TPI_TO_NEXT, "tpi_to_next")                 \
  parser(ID_TPI_TO_NEXT_P, "tpi_to_next_p")             \
  parser(ID_TPI_TO_NEXT_R, "tpi_to_next_r")             \
  parser(ID_VMDP_TO_NEXT, "vmdp_to_next")               \
  parser(ID_VMDP_TO_NEXT_P, "vmdp_to_next_p")           \
  parser(ID_VMDP_TO_NEXT_R, "vmdp_to_next_r")           \
  parser(ID_VMDP_TO_HELPER, "vmdp_to_helper")           \
  parser(ID_DEPTH_TO_P2G, "depth_to_p2g")               \
  parser(ID_DEPTH_TO_P2G_A, "depth_to_p2g_a")           \
  parser(ID_DEPTH_TO_P2G_B, "depth_to_p2g_b")           \
  parser(ID_DEPTH_TO_BOKEH, "depth_to_bokeh")           \
  parser(ID_DEPTH_P2_TO_BOKEH, "depth_p2_to_bokeh")     \
  parser(ID_DEPTH_TO_VENDOR, "depth_to_tpi")            \
  parser(ID_DEPTH_P2_TO_VENDOR, "depth_p2_to_tpi")      \
  parser(ID_DEPTH_TO_DEPTHPOST, "depth_to_depth_post")  \
  parser(ID_DEPTHPOST_TO_BOKEH, "depth_post_to_bokeh")  \
  parser(ID_DEPTHPOST_TO_VENDOR, "depth_post_to_vendor")\
  parser(ID_TOF_TO_NEXT, "tof_to_next")                 \
  parser(ID_TO_NEXT_FULL, "to_next_full")               \
  parser(ID_TO_NEXT_SLAVE, "to_next_slave")             \
  parser(ID_TO_NEXT_PREVIEW, "to_next_preview")         \
  parser(ID_TO_NEXT_RECORD, "to_next_record")           \
  parser(ID_TO_HELPER, "to_helper")                     \
// END enum define

enum StreamingFeatureDataID {
  DO_ENUMERATE(TO_ENUM)
};

inline const char* toName(StreamingFeatureDataID id) {
  switch (id) {
    DO_ENUMERATE(TO_NAME);
    default:  return "undefined";
  }
}

using DataID = StreamingFeatureDataID;
using DataIDs = std::pair<DataID, DataID>;

inline DataIDs toPair(DataID id) { return DataIDs(id, id); }
inline DataIDs toPair(DataID from, DataID to) { return DataIDs(from, to); }

#pragma pop_macro("TO_NAME")
#pragma pop_macro("TO_ENUM")
#pragma pop_macro("DO_ENUMERATE")

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_SFPDATAID_H_
