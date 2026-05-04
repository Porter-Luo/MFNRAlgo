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

#define LOG_TAG "imgstream-Printer"

#include <memory>
#include <string>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
namespace {
struct MyFilePrinter : public NSCam::IPrinter {
 private:
  enum { MAX_FORMAT_STRING = 20, };
  FILE* mFp = nullptr;
  unsigned int mIndent;
  const char* mPrefix;
  char mFormatString[MAX_FORMAT_STRING];

 public:
  explicit MyFilePrinter(FILE* fp, unsigned int indent = 0,
                       const char* prefix = nullptr)
      : mFp(fp), mIndent(indent), mPrefix(prefix ?: "") {
    if (fp == nullptr) {
        MY_LOGF("Bad FILE");
    }
    // <indent><prefix><line> -- e.g. '%-4s%s\n' for indent=4
    int n = snprintf(mFormatString, sizeof(mFormatString),
                    "%%-%us%%s\n", mIndent);
    MY_LOGW_IF(n <= 0, "%d returned from snprintf", n);
  }

  void printLine(const char* string) {
    if (string == nullptr) {
      MY_LOGW("NULL string passed in");
      return;
    }
    int n = fprintf(mFp, mFormatString, mPrefix, string);
    MY_LOGW_IF(n < 0, "%d returned from fprintf", n);
  }

  void printFormatLine(const char* format, ...) {
    va_list arglist;
    va_start(arglist, format);
    char* formattedString;
    if (vasprintf(&formattedString, format, arglist) < 0) {
      MY_LOGE("Failed to format string");
      va_end(arglist);
      return;
    }
    va_end(arglist);
    printLine(formattedString);
    free(formattedString);
  }
};
};  // namespace

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<NSCam::IPrinter>
makeFilePrinter(FILE* fp, unsigned int indent, const char* prefix) {
  return std::make_shared<MyFilePrinter>(fp, indent, prefix);
}


};  // namespace NSImgStream
};  // namespace NSCam
