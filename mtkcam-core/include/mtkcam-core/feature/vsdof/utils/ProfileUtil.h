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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_UTILS_PROFILEUTIL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_UTILS_PROFILEUTIL_H_

#include <mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <chrono>
#include <sstream>  // For ostringstream
#include <string>

/**
 * \brief Profile utility to analyze performance by log
 * \details Usage:
 *          1. Create a ProfileUtil instance with TAG and MESSAGE
 *          2. Call beginProfile() to start profiling
 *          3. Call endProfile() to end profiling and print log.
 *             The log will be in format: [Duration]<TAG>::<MESSAGE>: ooo.xxx
 * sec
 *          4. Enable/Disable log: setprop debug.STEREO.log.Profile [1|0],
 * default is 0
 *
 *          Sample code:
 *          ProfileUtil profile(MOD_XXXX, LOG_TAG, "xxx");
 *          profile.beginProfile();
 *          profile.endProfile();
 */
class ProfileUtil {
 public:
  typedef std::chrono::time_point<std::chrono::high_resolution_clock> Timing;
  typedef std::chrono::duration<double, std::micro> DuationTime;
  /**
   * \brief Constructor, this won't begin profile until beginProfile()
   * \details Derived classes should implement the same interface
   *
   * \param TAG The tag in prefix, usally use LOG_TAG
   * \param MESSAGE The message in prefix
   */
  ProfileUtil(NSCam::Utils::ULog::ModuleId moduleId,
              const char* TAG,
              const char* MESSAGE)
      : PROFILE_ENABLED(StereoSettingProvider::isLogEnabled()),
        __moduleID(moduleId) {
    __Tag = std::string((TAG) ? TAG : "Profile(Unknown)");
    setMessage(MESSAGE);
  }

  /**
   * \brief Destructor
   */
  virtual ~ProfileUtil() {}

  /**
   * \brief Begin profile, this includes log and ftrace
   */
  void beginProfile() {
    if (!PROFILE_ENABLED) {
      return;
    }

    mStart = std::chrono::high_resolution_clock::now();
    CAM_TRACE_BEGIN(_getFullLogTag().c_str());
  }

  /**
   * \brief End profile and print log
   * \details If the property debug.STEREO.log.Profile is set to 1,
   *          we will print the duration
   */
  void endProfile(MBOOL isPrintLog = true) {
    if (!PROFILE_ENABLED) {
      return;
    }

    mEnd = std::chrono::high_resolution_clock::now();
    mDuration = mEnd - mStart;

    CAM_TRACE_END();

    if (isPrintLog) {
      CAM_ULOGD_TAG(__moduleID, getTag().c_str(), "[Duration] %s: %.2f ms",
                    getMessage().c_str(), getDurationInMillisecond());
    }
  }

  /**
   * \brief Set message
   * \details If called after beginProfile(), this won't change ftrace title
   *          Howerver the log will be affected, e.g. you can change message
   * accroding to the result
   *
   * \param MESSAGE The message of the profile
   */
  void setMessage(const char* MESSAGE) {
    __Message = std::string((MESSAGE) ? MESSAGE : "");
  }

  /**
   * \brief Append message text
   * \details If called after beginProfile(), this won't change ftrace title.
   *          Howerver the log will be affected, e.g. you can append output of a
   * function to the log
   *
   * \param MESSAGE The message to append
   */
  void appendMessage(const char* MESSAGE) {
    if (NULL != MESSAGE && strlen(MESSAGE) > 0) {
      __Message += std::string(MESSAGE);
    }
  }

  std::string getTag() const { return __Tag; }
  std::string getMessage() const { return __Message; }

  Timing getStart() const { return mStart; }
  Timing getEnd() const { return mEnd; }
  float getDurationInMillisecond() const { return mDuration.count() / 1000.0f; }

 protected:
  std::string _getFullLogTag() {
    std::string prefix;
    if (__Tag.length() > 0) {
      if (__Message.length() > 0) {
        std::ostringstream stringStream;
        stringStream << __Tag << "::" << __Message;
        prefix = stringStream.str();
      } else {
        return __Tag;
      }
    } else if (__Message.length() > 0) {
      return __Message;
    }

    return prefix;
  }

 private:
  const bool PROFILE_ENABLED;
  NSCam::Utils::ULog::ModuleId __moduleID;
  std::string __Tag;
  std::string __Message;

  Timing mStart;
  Timing mEnd;
  DuationTime mDuration = DuationTime::zero();
};

/**
 * \brief Automatically profile performance with variable life cycle
 * \details Usage & sample code:
 *          AutoProfileUtil profile(LOG_TAG, "xxxx");
 *          or
 *          AutoProfileUtil profile(LOG_TAG, __func__);
 *
 *          The log will be in format: [Duration]<TAG>::<MESSAGE>: ooo.xxx sec
 *          To enable/disable log: setprop debug.STEREO.log.Profile [1|0],
 * default is 0 \see ProfileUtil
 */
class AutoProfileUtil : public ProfileUtil {
 public:
  /**
   * \brief Constructor, begin profile immediately
   *
   * \param TAG The tag in prefix, usally use LOG_TAG
   * \param MESSAGE The message in prefix
   */
  AutoProfileUtil(NSCam::Utils::ULog::ModuleId moduleId,
                  const char* TAG,
                  const char* MESSAGE)
      : ProfileUtil(moduleId, TAG, MESSAGE) {
    beginProfile();
  }

  /**
   * \brief Destructor, end profile
   */
  ~AutoProfileUtil() { endProfile(); }
};

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_UTILS_PROFILEUTIL_H_
