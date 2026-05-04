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

#define LOG_TAG "imgstream-File"

#include <dirent.h>
#include <errno.h>
#include <grp.h>
#include <sys/stat.h>
#include <sys/statvfs.h>

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/std/common.h"

#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<FILE> openNewFile(const char* filepath) {
  if (!filepath)
    return nullptr;

  std::shared_ptr<FILE> filep(fopen(filepath, "w"), fclose);
  if (!filep.get()) {
    MY_LOGW("Failed: fopen(%s), err:%d(%s)", filepath, errno, strerror(errno));
    return nullptr;
  }

  // change file permission and owners
  int ret = chmod(filepath, 0664);
  MY_LOGW_IF(ret < 0, "chmod returns %d err:%d(%s)",
            ret, errno, strerror(errno));
  {
    const char* group_name = "system";
    struct group grp, *result = nullptr;
    const auto bufsize = sysconf(_SC_GETGR_R_SIZE_MAX);
    std::vector<char> buf(bufsize > 0 ? bufsize : 1024);
    if (0 == getgrnam_r(group_name, &grp, buf.data(), buf.size(), &result)
        && result) {
      chown(filepath, -1, grp.gr_gid);
    }
  }

  return filep;
}

/******************************************************************************
 *
 ******************************************************************************/
static bool tryMakePath(const char* path) {
  return NSCam::Utils::makePath(path, 0770);
}

static std::string getAndMakeFolderPath() {
  auto tryMkdir = [](const char* candidatePath) {
    if (!tryMakePath(candidatePath))
      return false;
    MY_LOGK("Success: tryMakePath(%s)", candidatePath);
    return true;
  };

  static const char* const FOLDERPATH_PROP_NAME =
      "persist.vendor.camera.imgstream.dumpfile.folder";
  char folderPath[92] = {0};
  int len = NSCam::Utils::Properties::property_get(
                FOLDERPATH_PROP_NAME,
                folderPath, "");
  if (len > 0 && tryMkdir(folderPath)) {
    return folderPath;
  }

  static const std::vector<std::string> folders = {
//    "/data/vendor/imgsys_dump/imgstream",
    "/data/vendor/imgsys_dump",
  };
  for (auto const& path : folders) {
    if (tryMkdir(path.c_str())) {
      return path;
    }
  }
  return "";
}

/******************************************************************************
 *
 ******************************************************************************/
static std::string getFilePath(const std::string& folderPath) {
  // file path = <folder path>/imgstream_<pid>_<2020_0101_023254_123456>
  struct timespec ts;
  if (0 != clock_gettime(CLOCK_REALTIME, &ts))
    return "";

  struct tm tmBuf;
  if (localtime_r(&ts.tv_sec, &tmBuf) == nullptr)
    return "";

  char timeBuf[32] = {"2020_0101_023254_123456"};
  if (0 == strftime(timeBuf, sizeof(timeBuf), "%Y_%m%d_%H%M%S", &tmBuf))
    return "";

  if (0 >= snprintf(&timeBuf[16], sizeof(timeBuf) - 16,
                    "_%06lu", ts.tv_nsec / 1000))
    return "";

  return folderPath + "/imgstream_"
      + std::to_string(getpid()) + '_' + timeBuf + ".txt";
}

/******************************************************************************
 *
 ******************************************************************************/
static void reserveSpace(
    const std::string& folderPath,
    const struct statvfs& stStorage) {
  /*
    100: keep all old files; drop the latest files.
     75: keep at least the latest 75% files; delete the oldest 25% files.
     50: keep at least the latest 50% files; delete the oldest 50% files.
     25: keep at least the latest 25% files; delete the oldest 75% files.
      0: allowed to delete at most the oldest 100% files.
  */
  static int32_t policy = NSCam::Utils::Properties::property_get_int32(
      "persist.vendor.camera.imgstream.dumpfile.freepolicy", 75);
  if (policy >= 100)
    return;

  static int64_t MIN_FREESPACE = NSCam::Utils::Properties::property_get_int64(
      "persist.vendor.camera.imgstream.dumpfile.freespace", 100 * 1024 * 1024);
  int64_t freespace = static_cast<int64_t>(stStorage.f_bsize) *
                      static_cast<int64_t>(stStorage.f_bfree);
  if (freespace > MIN_FREESPACE)
    return;

  MY_LOGK("freespace(%" PRId64 ") <= %" PRId64 "", freespace, MIN_FREESPACE);

  struct FileInfo {
    std::string filepath;
    off_t       st_size;
    time_t      tv_sec;
    FileInfo(std::string&& file, off_t size, time_t sec)
        : filepath(file), st_size(size), tv_sec(sec) {}
  };
  const std::string folderpath = folderPath + '/';
  std::vector<std::unique_ptr<FileInfo>> files;
  {
    std::shared_ptr<DIR> dirp(opendir(folderpath.c_str()), closedir);
    if (!dirp) {
      return;
    }
    struct stat st;
    while (struct dirent* direntp = readdir(dirp.get())) {
      std::string filepath = folderpath + direntp->d_name;
      if (0 == stat(filepath.c_str(), &st)) {
        if (S_ISREG(st.st_mode)) {
          auto file = std::make_unique<FileInfo>(
              std::move(filepath), st.st_size, st.st_mtim.tv_sec);
          files.emplace_back(std::move(file));
        }
      }
    }
  }

  std::sort(files.begin(), files.end(),
            [](auto& l, auto& r) {
              return (l->tv_sec < r->tv_sec);
            });
  size_t maxFileNumToDelete = std::min((files.size() * (100 - policy) / 100),
                                        files.size());
  for (size_t i = 0; i < maxFileNumToDelete; i++) {
    const auto& f = files[i];
    if (0 == unlink(f->filepath.c_str())) {
      MY_LOGK("Unlinked(%s): %s Bytes",
              f->filepath.c_str(),
              std::to_string(f->st_size).c_str());
      freespace += static_cast<decltype(freespace)>(f->st_size);
      if (freespace > MIN_FREESPACE)
        break;
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
std::string
getDumpFilepathAndReserveSpace() {
  // (1) Folder path
  // Folder path. Just get/make the path once until restarting camerahalserver.
  static std::string folderPath = getAndMakeFolderPath();
  if (folderPath.empty()) {
    return "";
  }
  struct statvfs st;
  if (0 != ::statvfs(folderPath.c_str(), &st)) {
    //  Directory does not exist. Users may delete it after copying?
    if (!tryMakePath(folderPath.c_str()) ||
      0 != ::statvfs(folderPath.c_str(), &st))
      return "";
    MY_LOGK("Success: tryMakePath(%s)", folderPath.c_str());
  }

  // (2) File path
  const std::string filePath = getFilePath(folderPath);
  MY_LOGK("Try to dump file(%s). freespace=%s*%s(%s)",
          filePath.c_str(),
          std::to_string(st.f_bsize).c_str(),
          std::to_string(st.f_bfree).c_str(),
          std::to_string(st.f_bsize * st.f_bfree).c_str());

  // (3) Reserve space by deleting oldest files if needed.
  reserveSpace(folderPath, st);

  return filePath;
}


};  // namespace NSImgStream
};  // namespace NSCam
