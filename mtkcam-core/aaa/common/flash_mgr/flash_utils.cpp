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

#define LOG_TAG "FlashUtils"

/* camera headers */
#include <platform/flash_platform_adapter.h>
#include <flash_utils.h>

#include <sys/stat.h>
#include <unistd.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <cmath>

/***********************************************************
 * Define macros
 **********************************************************/

#define PROP_FLASH_AAO_RATIO "vendor.flash_aao_ratio"

static flash_util_ptr m_util_list;

void setUtilPtr(flash_util_ptr utilPtr) {
  m_util_list = utilPtr;
}

/***********************************************************
 * Sort
 **********************************************************/
template <class T>
void flash_sortxy_xinc(int n, T* x, T* y) {
  int i;
  int j;
  for (i = 0; i < n; i++)
    for (j = i + 1; j < n; j++) {
      if (x[i] > x[j]) {
        T tmp;
        tmp = x[i];
        x[i] = x[j];
        x[j] = tmp;
        tmp = y[i];
        y[i] = y[j];
        y[j] = tmp;
      }
    }
}
template void flash_sortxy_xinc<int>(int, int*, int*);

/***********************************************************
 * BMP export
 **********************************************************/
template <class T>
int arrayToBmp(const char* fname,
               T* r,
               T* g,
               T* b,
               int w,
               int h,
               double maxVal) {
  char header[54];
  int* pInt;
  int16_t* pShort;
  int ret = 0;

  /* verify arguments */
  if (w <= 0 || h <= 0) {
    logE("arrayToBmp(): error width/height(%d/%d).", w, h);
    return -1;
  }

  /* BMP file header */
  /* type (magic number) */
  header[0] = 'B';
  header[1] = 'M';
  /* size */
  pInt = reinterpret_cast<int*>(header + 2);
  *pInt = 3 * w * h + 54;
  /* reserved 1 and reserved 2 */
  pInt = reinterpret_cast<int*>(header + 6);
  *pInt = 0;
  /* offset */
  pInt = reinterpret_cast<int*>(header + 0xA);
  *pInt = 54;

  /* BMP info header */
  /* size */
  pInt = reinterpret_cast<int*>(header + 0xE);
  *pInt = 40;
  /* width */
  pInt = reinterpret_cast<int*>(header + 0x12);
  *pInt = w;
  /* height */
  pInt = reinterpret_cast<int*>(header + 0x16);
  *pInt = h;
  /* planes */
  pShort = reinterpret_cast<int16_t*>(header + 0x1A);
  *pShort = 1;
  /* bits */
  pShort = reinterpret_cast<int16_t*>(header + 0x1C);
  *pShort = 24;
  /* compression */
  pInt = reinterpret_cast<int*>(header + 0x1E);
  *pInt = 0;
  /* image size */
  pInt = reinterpret_cast<int*>(header + 0x22);
  *pInt = 0;
  /* x resolution */
  pInt = reinterpret_cast<int*>(header + 0x26);
  *pInt = 2834;  // 72 dpi
  /* y resolution */
  pInt = reinterpret_cast<int*>(header + 0x2A);
  *pInt = 2834;  // 72 dpi
  /* number of colors */
  pInt = reinterpret_cast<int*>(header + 0x2E);
  *pInt = 0;
  /* important colors */
  pInt = reinterpret_cast<int*>(header + 0x32);
  *pInt = 0;

  /* raw data */
  int i, j;
  int pos, index = 0;
  int lineBytes;
  unsigned char* data;
  unsigned char* pixeldata;

  lineBytes = ((w * 3 + 3) / 4) * 4;
  data = new unsigned char[lineBytes * h];
  if (!data)
    return -1;

  for (j = 0; j < h; j++) {
    pixeldata = data + (h - 1 - j) * lineBytes;
    pos = 0;
    for (i = 0; i < w; i++) {
      pixeldata[pos] = (unsigned char)(b[index] * 255 / maxVal);
      pos++;
      pixeldata[pos] = (unsigned char)(g[index] * 255 / maxVal);
      pos++;
      pixeldata[pos] = (unsigned char)(r[index] * 255 / maxVal);
      pos++;
      index++;
    }
  }

  /* export to file */
  FILE* fp;
  fp = fopen(fname, "wb");
  if (!fp) {
    delete[] data;
    return -1;
  }
  if (fwrite(header, 1, 54, fp) < 54) {
    logE("fwrite error.");
  }
  if (fwrite(data, 1, lineBytes * h, fp) < (lineBytes * h)) {
    logE("fwrite error.");
  }
  ret = fclose(fp);
  if (ret == EOF) {
    logE("fclose error(%d).", ret);
  }

  delete[] data;

  return 0;
}

template <class T>
int arrayToBmp(const char* fname,
               T* r,
               T* g,
               T* b,
               int w,
               int h,
               int* convertedFacePos,
               double maxVal) {
  char header[54];
  int* pInt;
  int16_t* pShort;
  int ret = 0;

  /* BMP file header */
  /* type (magic number) */
  header[0] = 'B';
  header[1] = 'M';
  /* size */
  pInt = reinterpret_cast<int*>(header + 2);
  *pInt = 3 * w * h + 54;
  /* reserved 1 and reserved 2 */
  pInt = reinterpret_cast<int*>(header + 6);
  *pInt = 0;
  /* offset */
  pInt = reinterpret_cast<int*>(header + 0xA);
  *pInt = 54;

  /* BMP info header */
  /* size */
  pInt = reinterpret_cast<int*>(header + 0xE);
  *pInt = 40;
  /* width */
  pInt = reinterpret_cast<int*>(header + 0x12);
  *pInt = w;
  /* height */
  pInt = reinterpret_cast<int*>(header + 0x16);
  *pInt = h;
  /* planes */
  pShort = reinterpret_cast<int16_t*>(header + 0x1A);
  *pShort = 1;
  /* bits */
  pShort = reinterpret_cast<int16_t*>(header + 0x1C);
  *pShort = 24;
  /* compression */
  pInt = reinterpret_cast<int*>(header + 0x1E);
  *pInt = 0;
  /* image size */
  pInt = reinterpret_cast<int*>(header + 0x22);
  *pInt = 0;
  /* x resolution */
  pInt = reinterpret_cast<int*>(header + 0x26);
  *pInt = 2834;  // 72 dpi
  /* y resolution */
  pInt = reinterpret_cast<int*>(header + 0x2A);
  *pInt = 2834;  // 72 dpi
  /* number of colors */
  pInt = reinterpret_cast<int*>(header + 0x2E);
  *pInt = 0;
  /* important colors */
  pInt = reinterpret_cast<int*>(header + 0x32);
  *pInt = 0;

  /* raw data */
  int i, j, k;
  int pos, index = 0;
  int lineBytes;
  unsigned char* data;
  unsigned char* pixeldata;

  lineBytes = ((w * 3 + 3) / 4) * 4;
  data = new unsigned char[lineBytes * h];
  if (!data)
    return -1;

  for (j = 0; j < h; j++) {
    pixeldata = data + (h - 1 - j) * lineBytes;
    pos = 0;
    for (i = 0; i < w; i++) {
      pixeldata[pos] = (unsigned char)(b[index] * 255 / maxVal);
      pos++;
      pixeldata[pos] = (unsigned char)(g[index] * 255 / maxVal);
      pos++;
      pixeldata[pos] = (unsigned char)(r[index] * 255 / maxVal);
      pos++;
      index++;
    }
  }

  /*Convert face region to white block*/
  for (k = 0; k < convertedFacePos[0]; k++) {
    for (j = 0; j < h; j++) {
      for (i = 0; i < w; i++) {
        if (i >= convertedFacePos[4 * k + 1] &&
            i <= convertedFacePos[4 * k + 3] &&
            j <= (h - convertedFacePos[4 * k + 2]) &&
            j >= (h - convertedFacePos[4 * k + 4])) {
          data[j * lineBytes + 3 * i] = 255;
          data[j * lineBytes + 3 * i + 1] = 255;
          data[j * lineBytes + 3 * i + 2] = 255;
        }
      }
    }
  }

  /* export to file */
  FILE* fp;
  fp = fopen(fname, "wb");
  if (!fp) {
    delete[] data;
    return -1;
  }
  if (fwrite(header, 1, 54, fp) < 54) {
    logE("fwrite error.");
  }
  if (fwrite(data, 1, lineBytes * h, fp) < 1) {
    logE("fwrite error.");
  }
  ret = fclose(fp);
  if (ret == EOF) {
    logE("fclose error(%d).", ret);
  }

  delete[] data;

  return 0;
}

/***********************************************************
 * Window operations
 **********************************************************/
int resizeLine(int l,
               double rZoom,
               int* lStart,
               int* lResize,
               int* lBin,
               int lResizeMin,
               int lResizeMax) {
  /* verify arguments */
  if (!lStart || !lResize || !lBin) {
    logE("resizeLine(): error arguments.");
    return -1;
  }
  if (lResizeMax < lResizeMin) {
    logE("resizeLine(): error crop size.");
    return -1;
  }

  /* init crop size and bin */
  float lTar = l / rZoom;
  int lResizeRet = (static_cast<int>(lTar)) / 2 * 2;
  int lBinRet = 1;
  lResizeMin = (lResizeMin + 1) & 0xffe;
  lResizeMax = lResizeMax & 0xffe;

  /* get crop size and bin */
  if (static_cast<int>(lTar) > lResizeMax) {
    int i;
    int lResizeNew;
    float err;
    float minErr = 10000;
    for (i = 0; i <= lTar / 2; i++) {
      lResizeNew = lResizeMax - 2 * i;

      /* break if down to crop minimum */
      if (lResizeNew < lResizeMin)
        break;

      /* if target lengtn is multiple with crop size */
      err = lTar - (lTar / lResizeNew) * lResizeNew;
      if (!err) {
        lResizeRet = lResizeNew;
        lBinRet = lTar / lResizeNew;
        break;
      }

      /* get the less error part */
      if (err < minErr) {
        minErr = err;
        lResizeRet = lResizeNew;
        lBinRet = lTar / lResizeNew;
      }
    }
  }
  *lResize = lResizeRet;
  *lBin = lBinRet;
  *lStart = (l - lResizeRet * lBinRet) / 2;

  return 0;
}

int resizeWindow(double rZoom,
                 int16_t* data,
                 int w,
                 int h,
                 int wResizeNoZoom,
                 int hResizeNoZoom,
                 int16_t* rzData,
                 int* rzW,
                 int* rzH) {
  /* verify arguments */
  if (!data || !rzData || !rzW || !rzH) {
    logE("resizeWindow(): error arguments.");
    return -1;
  }
  if (w < wResizeNoZoom || h < hResizeNoZoom) {
    logE("resizeWindow(): error crop size.");
    return -1;
  }

  /* get resize data */
  int wResize = wResizeNoZoom;
  int hResize = hResizeNoZoom;
  int wBin = w / wResize;
  int hBin = h / hResize;
  int wStart = (w - wBin * wResize) / 2;
  int hStart = (h - hBin * hResize) / 2;

  if (rZoom >= 1.05) {
    resizeLine(w, rZoom, &wStart, &wResize, &wBin, 20, wResizeNoZoom);
    resizeLine(h, rZoom, &hStart, &hResize, &hBin, 15, hResizeNoZoom);
    double wErrRate;
    double hErrRate;
    wErrRate =
        std::abs(static_cast<double>(w / rZoom - wResize * wBin) / (w / rZoom));
    hErrRate =
        std::abs(static_cast<double>(h / rZoom - hResize * hBin) / (h / rZoom));
    if (wErrRate > 0.1) {
      resizeLine(w, rZoom, &wStart, &wResize, &wBin, 10, wResizeNoZoom);
    }
    if (hErrRate > 0.1) {
      resizeLine(h, rZoom, &hStart, &hResize, &hBin, 10, hResizeNoZoom);
    }
  }

  /* clear resize data */
  memset(rzData, 0, wResize * hResize * sizeof(int16_t));

  /* get resize data with average quad-binning */
  int i;
  int j;
  int iRz;
  int jRz;
  for (j = hStart; j < hStart + hBin * hResize; j++)
    for (i = wStart; i < wStart + wBin * wResize; i++) {
      iRz = (i - wStart) / wBin;
      jRz = (j - hStart) / hBin;
      rzData[iRz + wResize * jRz] += data[i + j * w];
    }
  for (i = 0; i < wResize * hResize; i++)
    rzData[i] = rzData[i] / (wBin * hBin);
  *rzW = wResize;
  *rzH = hResize;

  return 0;
}

/***********************************************************
 * AA statistic
 **********************************************************/
int convertAaSttToYrgbBmp(const void* buf,
                          int w,
                          int h,
                          const char* yFile,
                          const char* rgbFile,
                          int linearOutputEn,
                          int isSE) {
  /* verify arguments */
  if (w <= 0 || h <= 0) {
    logE("convertAaSttToYrgbBmp(): error width/height(%d/%d).", w, h);
    return -1;
  }

  int16_t* y = new int16_t[w * h]();
  int16_t* r = new int16_t[w * h]();
  int16_t* g = new int16_t[w * h]();
  int16_t* b = new int16_t[w * h]();
  convertAaSttToYrgb(buf, w, h, y, r, g, b, linearOutputEn, isSE);
  arrayToBmp(yFile, y, y, y, w, h);
  arrayToBmp(rgbFile, r, g, b, w, h);
  delete[] y;
  delete[] r;
  delete[] g;
  delete[] b;

  return 0;
}

int convertAaSttToYBmp(const void* buf,
                       int w,
                       int h,
                       const char* yFacePosFile,
                       int* convertedFacePos,
                       int isSE) {
  int16_t* y;
  y = new int16_t[w * h];

  convertAaSttToY(buf, w, h, y, 1, isSE);
  arrayToBmp(yFacePosFile, y, y, y, w, h, convertedFacePos);

  delete[] y;
  return 0;
}

void get_1_4_range(int v, int* down, int* up) {
  // char value[PROPERTY_VALUE_MAX] = {'\0'};
  // NSCam::Utils::Properties::property_get(PROP_FLASH_AAO_RATIO, value, "4.0");
  // double aaoRatio = atof(value);
  double aaoRatio = 4.0;

  int v_even;
  double v_1_4;  // v/4
  int nv_1_4_2;  // half of v/4

  v_even = v;
  if (v % 2 == 1)
    v_even--;
  v_1_4 = v_even / aaoRatio;
  nv_1_4_2 = static_cast<double>(v_1_4 / 2.0 + 0.5);
  *down = v_even / 2 - nv_1_4_2;
  *up = v_even / 2 + (nv_1_4_2 - 1);
  if (v % 2 == 1)
    (*up)++;
}

template <class T>
double cal_1_4_mean(T* v, int w, int h) {
  int i, j;
  int wst, wed;
  int hst, hed;
  int index;
  int count = 0;
  double sum = 0;

  get_1_4_range(w, &wst, &wed);
  get_1_4_range(h, &hst, &hed);

  if (wed < 0 || hed < 0)
    return sum;

  for (i = wst; i <= wed; i++) {
    for (j = hst; j <= hed; j++) {
      index = j * w + i;
      if (v[index] > 0) {
        sum += v[index];
        count++;
      }
    }
  }

  if (count > 0)
    sum /= count;

  return sum;
}

int cal_1_4_yrgb_mean(const void* buf,
                      int w,
                      int h,
                      double* yrgb_mean,
                      int linearOutputEn,
                      int isSE) {
  /* verify arguments */
  if (w <= 0 || h <= 0) {
    logE("cal_1_4_yrgb_mean(): error width/height(%d/%d).", w, h);
    return -1;
  }

  double* y = new double[w * h]();
  double* r = new double[w * h]();
  double* g = new double[w * h]();
  double* b = new double[w * h]();
  convertAaSttToYrgb(buf, w, h, y, r, g, b, linearOutputEn, isSE);
  /* Warning: yrgb size must >= 4 */
  yrgb_mean[0] = cal_1_4_mean(y, w, h);
  yrgb_mean[1] = cal_1_4_mean(r, w, h);
  yrgb_mean[2] = cal_1_4_mean(g, w, h);
  yrgb_mean[3] = cal_1_4_mean(b, w, h);
  delete[] y;
  delete[] r;
  delete[] g;
  delete[] b;
  return 0;
}

/***********************************************************
 * File utils
 **********************************************************/
int isInt(const char* str) {
  int len;
  int i;

  /* verify argument */
  if (!str)
    return 0;

  /* check string */
  len = strlen(str);
  for (i = 0; i < len; i++)
    if (!isdigit(str[i]) && str[i] != '-')
      return 0;

  return 1;
}

#define CANONICAL_FAIL_LENGTH 500
void _get_canonical_filepath(const char* path, char* buf, size_t bufsiz) {
  if (NULL == path || NULL == buf || 0 >= bufsiz) {
    if (buf) {
      buf[0] = 0;
    }
    return;
  }
  if ((-1) == readlink(path, buf, bufsiz)) {
    if (NULL == strncpy(buf, path, bufsiz)) {
      buf[0] = 0;
      return;
    }
  }
}

int getFileCount(const char* fname, int* fcnt, int defValue) {
  FILE* fp;
  char s[16];
  int ret;

  /* verify arguments */
  if (!fname || !fcnt)
    return -1;

  *fcnt = defValue;
  char in_filename[CANONICAL_FAIL_LENGTH];
  _get_canonical_filepath(fname, in_filename, CANONICAL_FAIL_LENGTH);
  /* file operations */

  fp = fopen(in_filename, "rb");
  if (!fp)
    return -1;

  ret = fscanf(fp, "%15s", s);
  /* verify value, should be positive value */
  if (ret != 1 || (strlen(s) < 1) || !isInt(s)) {
    logE("fscanf error(%d).", ret);
  }

  ret = fclose(fp);
  if (ret == EOF) {
    logE("fclose error(%d).", ret);
  }

  ret = atoi(s);
  /* verify value, should be less than INT_MAX */
  if (ret < 0)
    return -1;
  *fcnt = ret;

  return 0;
}

int setFileCount(const char* fname, int fcnt) {
  FILE* fp;
  char in_filename[CANONICAL_FAIL_LENGTH];
  int ret = 0;

  /* verify arguments */
  if (!fname)
    return -1;

  _get_canonical_filepath(fname, in_filename, CANONICAL_FAIL_LENGTH);

  /* file operations */
  fp = fopen(in_filename, "wt");
  if (!fp)
    return -1;
  ret = fprintf(fp, "%d", fcnt);
  if (ret < 0) {
    logE("fclose error(%d).", ret);
  }
  ret = fclose(fp);
  if (ret == EOF) {
    logE("fclose error(%d).", ret);
  }

  return 0;
}

int createDir(const char* dir) {
  /* verify arguments */
  if (!dir)
    return -1;

  return mkdir(dir, S_IRWXU | S_IRWXG);
}

int dumpBufToFile(char* fileName, char* folderName, void* buf, int size) {
  FILE* fp = fopen(fileName, "w");
  int ret = 0;

  if (NULL == fp) {
    int err = mkdir(folderName, S_IRWXU | S_IRWXG);
    if (err == -1)  // add mkdir error handling for Coverity
      return -2;
    return -1;
  } else {
    if (fwrite(buf, 1, size, fp) < size) {
      logE("fwrite error.");
    }
    ret = fclose(fp);
    if (ret == EOF) {
      logE("fclose error(%d).", ret);
    }
    return 0;
  }
}

int64_t getMs() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/***********************************************************
 * Interp utils
 **********************************************************/
template <class TX, class TY>
TY interpLine(TX x1, TY y1, TX x2, TY y2, TX x) {
  return y1 + (y2 - y1) / (x2 - x1) * (x - x1);
}
template int interpLine<int, int>(int x1, int y1, int x2, int y2, int x);
template float interpLine<int, float>(int x1,
                                      float y1,
                                      int x2,
                                      float y2,
                                      int x);
template float interpLine<float, float>(float x1,
                                        float y1,
                                        float x2,
                                        float y2,
                                        float x);

template <class TX, class TY>
TY interpTable(int n, TX* xNode, TY* yNode, TX x) {
  int i;
  TY y = yNode[0];
  TX xStart = xNode[0];
  TX xEnd;
  TY yStart = yNode[0];
  TY yEnd;

  if (x <= xNode[0]) {
    /* less than xMin */
    x = xNode[0];
    y = yNode[0];
  } else if (x >= xNode[n - 1]) {
    /* larger than xMax */
    x = xNode[n - 1];
    y = yNode[n - 1];
  } else {
    /* in the middle of the table */
    for (i = 1; i < n; i++) {
      xEnd = xNode[i];
      yEnd = yNode[i];
      if (x <= xEnd) {
        y = interpLine(xStart, yStart, xEnd, yEnd, x);
        break;
      }
      xStart = xEnd;
      yStart = yEnd;
    }
  }

  return y;
}
template int interpTable<int, int>(int n, int* xNode, int* yNode, int x);
template float interpTable<int, float>(int n, int* xNode, float* yNode, int x);
template float interpTable<float, float>(int n,
                                         float* xNode,
                                         float* yNode,
                                         float x);
