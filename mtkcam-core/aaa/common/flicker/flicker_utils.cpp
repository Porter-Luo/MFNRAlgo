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

#define LOG_TAG "FlickerMgr"
/* camera headers */
#include <flicker_utils.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <ctype.h>

/***********************************************************
 * File utils
 **********************************************************/
#define CANONICAL_FAIL_LENGTH 500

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
  int32_t ret;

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
    // logE("fscanf error(%d).", ret);
    ret = fclose(fp);
    if (ret == EOF) {
      // logE("fclose error(%d).", ret);
    }
    return -1;
  }
  ret = fclose(fp);
  if (ret == EOF) {
      // logE("fclose error(%d).", ret);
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
  int32_t ret;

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
    // logE("fprintf error(%d).", ret);
  }
  ret = fclose(fp);
  if (ret == EOF) {
    // logE("fclose error(%d).", ret);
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
  if (NULL == fp) {
    int err = mkdir(folderName, S_IRWXU | S_IRWXG);
    if (err == -1)  // add mkdir error handling for Coverity
      return -2;
    return -1;
  } else {
    size_t ret_size = fwrite(buf, 1, size, fp);
    if (ret_size != size) {
      // logE("fwrite error(%zu).", ret_size);
    }
    int32_t ret = fclose(fp);
    if (ret == EOF) {
      // logE("fclose error(%d).", ret);
    }
    return 0;
  }
}

int64_t getMs() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000 + ts.tv_nsec / 1000000;
}
