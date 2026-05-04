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

#ifndef AAA_COMMON_FLASH_MGR_FLASH_UTILS_H_
#define AAA_COMMON_FLASH_MGR_FLASH_UTILS_H_

#include <flash_mgr.h>

#include <stdlib.h>
#include <mutex>
#include <memory>

/* camera headers */
// #include "mtkcam-interfaces/utils/std/ULog.h"

// #include "mtkcam-interfaces/utils/debug/Properties.h"

/***********************************************************
 * Log
 **********************************************************/
#if 1
#define logD(fmt, arg...)                                \
  {char str[4096];                                       \
  if (m_util_list.level != 0) {                          \
    int log_len = snprintf(str, sizeof(str), fmt, ##arg);\
    if (m_util_list.LogOut != nullptr && log_len >= 0) { \
      m_util_list.LogOut(0, LOG_TAG, str);               \
  }}}
#define logI(fmt, arg...)                                \
  {char str[4096];                                       \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg);  \
  if (m_util_list.LogOut != nullptr && log_len >= 0) {   \
    m_util_list.LogOut(1, LOG_TAG, str);                 \
  }}
#define logW(fmt, arg...)                                \
  {char str[4096];                                       \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg);  \
  if (m_util_list.LogOut != nullptr && log_len >= 0) {   \
    m_util_list.LogOut(2, LOG_TAG, str);                 \
  }}
#define logE(fmt, arg...)                                \
  {char str[4096];                                       \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg);  \
  if (m_util_list.LogOut != nullptr && log_len >= 0) {   \
    m_util_list.LogOut(3, LOG_TAG, str);                 \
  }}

#define PROPERTY_GET(STR, VAL) \
  ((m_util_list.PropertyGet != nullptr) ? m_util_list.PropertyGet(STR, VAL) : 0)
#define PROPERTY_SET(STR, VAL) \
  ((m_util_list.PropertySet != nullptr) ? m_util_list.PropertySet(STR, VAL) : 0)

#endif
#if 0
/* android property */
#define PROP_FLASH_IS_DEBUG "vendor.flash_is_debug"

static int isDebug = 0;
CAM_ULOG_DECLARE_MODULE_ID(MOD_3A_FRAMEWORK);
#define logD(fmt, arg...) do {if (isDebug) CAM_ULOGMI(fmt, ##arg);} while (0)
#define logI(fmt, arg...) do {CAM_ULOGMI(fmt, ##arg);} while (0)
#define logE(fmt, arg...) do {CAM_ULOGME(fmt, ##arg);} while (0)

#define PROPERTY_VALUE_MAX 256

static inline void setDebug() {
    char value[PROPERTY_VALUE_MAX] = {'\0'};
    NSCam::Utils::Properties::property_get(PROP_FLASH_IS_DEBUG, value, "0");
    isDebug = atoi(value);
}
#endif
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define FLASH_SENSOR_IDX_MAX 8

/***********************************************************
 * Sort
 **********************************************************/
template <class T>
void flash_sortxy_xinc(int n, T* x, T* y);


/***********************************************************
 * BMP export
 **********************************************************/
template <class T>
int arrayToBmp(const char *fname, T *r, T *g, T *b,
        int w, int h, double maxVal = 255);
template <class T>
int arrayToBmp(const char *fname, T *r, T *g, T *b,
        int w, int h, int *convertedFacePos, double maxVal = 255);



/***********************************************************
 * Window operations
 **********************************************************/
int resizeLine(int l, double rZoom, int *lStart, int *lResize,
        int *lBin, int lResizeMin, int lResizeMax);

int resizeWindow(double rZoom, int16_t *data, int w, int h,
        int wResizeNoZoom, int hResizeNoZoom, int16_t *rzData,
        int *rzW, int *rzH);


/***********************************************************
 * AA statistic
 **********************************************************/
int convertAaSttToYrgbBmp(const void *buf, int w, int h,
        const char *yFile,
        const char *rgbFile, int linearOutputEn = 0,
        int isSE = 0);

int convertAaSttToYBmp(const void *buf, int w, int h,
        const char *yFacePosFile, int *convertedFacePos,
        int isSE = 0);

void get_1_4_range(int v, int *down, int *up);

template <class T>
double cal_1_4_mean(T *v, int w, int h);

int cal_1_4_yrgb_mean(const void *buf, int w, int h,
        double *yrgb_mean, int linearOutputEn = 0,
        int isSE = 0);

/***********************************************************
 * File utils
 **********************************************************/
int isInt(const char *str);

void _get_canonical_filepath(const char *path, char *buf, size_t bufsiz);
int getFileCount(const char *fname, int *fcnt, int defValue);
int setFileCount(const char *fname, int fcnt);
int createDir(const char *dir);
int dumpBufToFile(char* fileName, char* folderName, void* buf, int size);

int64_t getMs();

template <class TX, class TY>
TY interpLine(TX x1, TY y1, TX x2, TY y2, TX x);

template <class TX, class TY>
TY interpTable(int n, TX *xNode, TY *yNode, TX x);

void setUtilPtr(flash_util_ptr utilPtr);

#endif  // AAA_COMMON_FLASH_MGR_FLASH_UTILS_H_
