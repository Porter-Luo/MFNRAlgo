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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_MFNR_MFLLPROPERTY_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_MFNR_MFLLPROPERTY_H_

#include "MfllTypes.h"

// STL
#include <mutex>
#include <vector>

#define MFLL_PROPERTY_ON 1
#define MFLL_PROPERTY_OFF 0
#define MFLL_PROPERTY_DEFAULT -1

namespace mfll {
typedef enum tagProperty {
  Property_ForceMfll = 0,
  Property_CaptureNum,
  Property_BlendNum,
  Property_DropNum,
  Property_Iso,
  Property_Exposure,
  Property_Mrp,
  Property_Rwb,
  Property_FullSizeMc,
  Property_MvBadRange,
  Property_MbBadTh,
  Property_PerfServ,
  Property_Bss,
  Property_BssOn,
  Property_BssRoiWidth,
  Property_BssRoiHeight,
  Property_BssRoiX0,
  Property_BssRoiY0,
  Property_BssScaleFactor,
  Property_BssClipTh0,
  Property_BssClipTh1,
  Property_BssZero,
  Property_BssAdfTh,
  Property_BssSdfTh,
  Property_BssFdDump,
  Property_ForceBssOrder,
  Property_Gyro,
  Property_ForceGmv,
  Property_ForceGmvZero,
  Property_ForceMmdvfsOff,
  Property_ForceDownscale,
  Property_ForceDownscaleDividend,
  Property_ForceDownscaleDivisor,
  Property_PostNrRefine,
  Property_PostMfbRefine,
  Property_AlgoThreadsPriority,
  Property_MfbP2DirectLink,
  Property_LoadMeParam,

  // Feed
  Property_FeedBfbld,
  Property_FeedBss,
  Property_FeedMemc,
  Property_FeedSf,
  Property_FeedMfb,
  Property_FeedMix,
  Property_FeedJpeg,

  // Log
  Property_LogLevel,

  // Dump
  Property_DumpAll,
  Property_DumpRaw,
  Property_DumpYuv,
  Property_DumpMfb,
  Property_DumpMix,
  Property_DumpMixOut,
  Property_DumpJpeg,
  Property_DumpPostview,
  Property_DumpExif,
  Property_DumpGyro,  // since MFNR v2.0
  Property_DumpSim,   // Dump for simulation

  Property_Size
} Property_t;

const char* const PropertyString[Property_Size] = {
    "vendor.mfll.force",                     // Property_ForceMfll
    "vendor.mfll.capture_num",               // Property_CaptureNum
    "vendor.mfll.blend_num",                 // Property_BlendNum
    "vendor.mfll.drop_num",                  // Property_DropNum
    "vendor.mfll.iso",                       // Property_Iso
    "vendor.mfll.exp",                       // Property_Exposure
    "vendor.mfll.mrp",                       // Property_Mrp
    "vendor.mfll.rwb",                       // Property_Rwb
    "vendor.mfll.full_size_mc",              // Property_FullSizeMc
    "vendor.mfll.mv_bad_range",              // Property_MvBadRange
    "vendor.mfll.mb_bad_th",                 // Property_MbBadTh
    "vendor.mfll.perfserv",                  // Property_PerfServ
    "vendor.mfll.bss",                       // Property_Bss
    "vendor.mfll.bss_on",                    // Property_BssOn
    "vendor.mfll.bss_roi_width",             // Property_BssRoiWidth
    "vendor.mfll.bss_roi_height",            // Property_BssRoiHeight
    "vendor.mfll.bss_roi_x0",                // Property_BssRoiX0
    "vendor.mfll.bss_roi_y0",                // Property_BssRoiY0
    "vendor.mfll.bss_scaler_factor",         // Property_BssScaleFactor
    "vendor.mfll.bss_clip_th0",              // Property_BssClipTh0
    "vendor.mfll.bss_clip_th1",              // Property_BssClipTh1
    "vendor.mfll.bss_zero",                  // Property_BssZero
    "vendor.mfll.bss_adf_th",                // Property_BssAdfTh
    "vendor.mfll.bss_sdf_th",                // Property_BssSdfTh
    "vendor.mfll.bss_fd_dump",               // Property_BssFdDump
    "vendor.mfll.force_bss_order",           // Property_ForceBssOrder
    "vendor.mfll.gyro",                      // Property_Gyro
    "vendor.mfll.force_gmv",                 // Property_ForceGmv
    "vendor.mfll.force_gmv_zero",            // Property_ForceGmvZero
    "vendor.mfll.force_mmdvfs_off",          // Property_ForceMmdvfsOff
    "vendor.mfll.force_downscale",           // Property_ForceDownscale
    "vendor.mfll.force_downscale_dividend",  // Property_ForceDownscaleDividend
    "vendor.mfll.force_downscale_divisor",   // Property_ForceDownscaleDivisor
    "vendor.mfll.post_nr_refine",            // Property_PostNrRefine
    "vendor.mfll.post_mfb_refine",           // Property_PostMfbRefine
    "vendor.mfll.algo_priority",             //  Property_AlgoThreadsPriority
    "vendor.mfll.mfb_p2.directlink",         // Property_MfbP2DirectLink
    "vendor.mfll.load.me_param",             // Property_LoadMeParam
                                  // Related load param property looks ike:
                                  // vendor.mfll.load.me_param.Proc1_noise_level

    "vendor.mfll.feed.bfbld",  // Property_FeedBfbld
    "vendor.mfll.feed.bss",    // Property_FeedBss
    "vendor.mfll.feed.memc",   // Property_FeedMemc
    "vendor.mfll.feed.sf",     // Property_FeedSf
    "vendor.mfll.feed.mfb",    // Property_FeedMfb
    "vendor.mfll.feed.mix",    // Property_FeedMix
    "vendor.mfll.feed.jpeg",   // Property_FeedJpeg

    "vendor.mfll.log_level",  // Property_LogLevel

    "vendor.mfll.dump.all",        // Property_DumpAll
    "vendor.mfll.dump.raw",        // Property_DumpRaw
    "vendor.mfll.dump.yuv",        // Property_DumpYuv
    "vendor.mfll.dump.mfb",        // Property_DumpMfb
    "vendor.mfll.dump.mixer",      // Property_DumpMix
    "vendor.mfll.dump.mixer.out",  // Property_DumpMixOut
    "vendor.mfll.dump.jpeg",       // Property_DumpJpeg
    "vendor.mfll.dump.postview",   // Property_DumpPostview
    "vendor.mfll.dump.exif",       // Property_DumpExif
    "vendor.mfll.dump.gyro",       // Property_DumpGyro
    "vendor.mfll.dump.sim"};       // Property_DumpSim

/**
 *  Property Read/Write/Wait
 *
 *  This interface provides a mechanism to read property and with these
 * properties, some features might be for enabled or not.
 *
 *  All property will be read while creating, and after created, all property
 *  is retrieved from memory. If caller want the property from device realtime,
 *  invoke IMfllProperty::readProperty to get it.
 *
 *  @note This is a thread-safe class
 */
class MfllProperty {
 public:
  MfllProperty(void);
  virtual ~MfllProperty(void);

  /* interface */
 public:
  /* To read property from device directly*/
  static int readProperty(const Property_t& t);

  /* To read property from device directly with a default value */
  static int readProperty(const Property_t& t, int defaultVal);

  /* To check if force on MFNR */
  static int isForceMfll(void);

  /* Check if force full size MC, -1 is not to set, use default */
  static int getFullSizeMc(void);

  /* To get frame capture number */
  static int getCaptureNum(void);

  /* To get frame blend number */
  static int getBlendNum(void);

  /* To get frame drop number */
  static int getDropNum(void);

  /* To get force exposure */
  static int getExposure(void);

  /* To get force iso */
  static int getIso(void);

  /* To get if disable BSS (returns 0 for disable) */
  static int getBss(void);

  /* To get if force BSS order */
  static bool getForceBssOrder(std::vector<int>& bssOrder);

  /* To get if force GMV to zero */
  static int getForceGmvZero(void);

  /* To force GMV as manual setting */
  static bool getForceGmv(MfllMotionVector_t (&globalMv)[MFLL_MAX_FRAMES]);

  /* To get if force MMDVFS to be off */
  static int getForceMmdvfsOff(void);

  /* To get MfllCore debug log level */
  static int getDebugLevel(void);

  /* To get MfllCore mfb p2 directlink support or not*/
  static int getMfbP2DirectLink(void);

  /**
   *  Dump information will be available after MFNR core has been inited
   */
 public:
  inline bool isDumpRaw(void) {
    return m_propValue[Property_DumpRaw] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isDumpYuv(void) {
    return m_propValue[Property_DumpYuv] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isDumpMfb(void) {
    return m_propValue[Property_DumpMfb] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isDumpMix(void) {
    return m_propValue[Property_DumpMix] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isDumpMixOut(void) {
    return m_propValue[Property_DumpMixOut] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isDumpJpeg(void) {
    return m_propValue[Property_DumpJpeg] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isDumpPostview(void) {
    return m_propValue[Property_DumpPostview] == MFLL_PROPERTY_ON ? true
                                                                  : false;
  }

  inline bool isDumpExif(void) {
    return m_propValue[Property_DumpExif] == MFLL_PROPERTY_ON ? true : false;
  }

  /**
   *  Feed information will be available after MFNR core has been inited
   */
 public:
  inline bool isFeedBfbld(void) {
    return m_propValue[Property_FeedBfbld] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isFeedBss(void) {
    return m_propValue[Property_FeedBss] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isFeedMemc(void) {
    return m_propValue[Property_FeedMemc] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isFeedSf(void) {
    return m_propValue[Property_FeedSf] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isFeedMfb(void) {
    return m_propValue[Property_FeedMfb] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isFeedMix(void) {
    return m_propValue[Property_FeedMix] == MFLL_PROPERTY_ON ? true : false;
  }

  inline bool isFeedJpeg(void) {
    return m_propValue[Property_FeedJpeg] == MFLL_PROPERTY_ON ? true : false;
  }

 public:
  /**
   *  To check if any dump property is specified
   *  @return             Ture for yes.
   */
  bool isDump(void);

  /**
   *  To check if any feed property is specified
   *  @return             True for yes.
   */
  bool isFeed(void);

  /**
   *  Get the cached value of the specified property
   *  @param t            Propery to get
   */
  int getProperty(const Property_t& t);

  /**
   *  Set the value to the specified property to device and cached memory
   *  @param t            Propery to set
   *  @param v            Value to set
   */
  void setProperty(const Property_t& t, const int& v);

 private:
  std::mutex m_mutex;              // for operation thread-safe
  int m_propValue[Property_Size];  // saves status of this property
};                                 /* class MfllProperty */
};                                 /* namespace mfll */
#endif  // INCLUDE_MTKCAM_CORE_FEATURE_MFNR_MFLLPROPERTY_H_
