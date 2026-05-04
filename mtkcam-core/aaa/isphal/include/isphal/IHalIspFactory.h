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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef AAA_ISPHAL_INCLUDE_ISPHAL_IHALISPFACTORY_H_
#define AAA_ISPHAL_INCLUDE_ISPHAL_IHALISPFACTORY_H_

#include <isphal/utils/VersionInfo.h>  // mtk::isphal::Version

#include <string>  // std::string

namespace mtk {
namespace isphal {

/**
 * IHalIspFactory is a factory which provides static methods to query version
 * info, and declare some virtual functions that derived classes must implement
 * them.
 */
class IHalIspFactory {
 public:
    /**
     * Query supported version count.
     */
    static size_t querySupportedVersionCount();

    /**
     * Checks the given version was supported or not.
     *  @return True for supported, otherwise not supported.
     */
    static bool isSupported(mtk::isphal::Version ver);

 public:
    /**
     * Query the current ISP hal version, derived classes have to implement
     * this method.
     */
    virtual mtk::isphal::Version queryVersion() const = 0;

    /**
     * Query the major version number.
     *  @return Major version.
     */
    virtual int queryMajorVersion() const = 0;

    /**
     * Query the minor version number.
     *  @return Minor version.
     */
    virtual int queryMinorVersion() const = 0;

    /**
     * Query the patch version number.
     *  @return Patch version.
     */
    virtual int queryPatchVersion() const = 0;

    /**
     * Query the version information. The return version string would be
     * "MAJOR.MINOR.PATCH, for example: 1.10.5
     *  @return Ascii standard string contains version info.
     */
    virtual std::string queryVersionString() const = 0;

 public:
    virtual ~IHalIspFactory() = default;
};  // class IHalIspFactory

};  // namespace isphal
};  // namespace mtk
#endif  // AAA_ISPHAL_INCLUDE_ISPHAL_IHALISPFACTORY_H_

