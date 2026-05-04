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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_WRAPPER_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_WRAPPER_H_

#include <p2g/pathEngine/PathEngine.h>
#include <p2g/wrapper/Wrapper_type.h>
#include <p2g/common/DumpInfo.h>
#include <mtkcam-interfaces/utils/sys/GyroMVProvider.h>

#include <memory>
#include <list>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using ImgParamsSP = std::shared_ptr<NSImgStream::ImgParams>;
using const_ImgParamsSP = std::shared_ptr<const NSImgStream::ImgParams>;

ImgParamsSP fillP2HW(UtilResult& result, const FrameSetting& setting,
                     const std::list<PEU*>& p2hw);
ImgParamsSP fillP2HW(UtilResult& result, const FrameSetting& setting,
                     const PEU& p2hw);
void fillP2SW(const FrameSetting& setting,
              const std::list<PEU*>& p2sw,
              ISPParams& params,
              MappingInfos_ISP& mapping_infos);
void fillP2SW(const FrameSetting& setting,
              const PEU& p2sw,
              ISPParams& params,
              MappingInfos_ISP& mapping_infos);
bool callISPHal(const std::shared_ptr<mtk::ispcf::IHalISPAdapter>& isphal,
                const ISPParam& params);
bool callISPHal(const std::shared_ptr<mtk::ispcf::IHalISPAdapter>& isphal,
                const ISPParams& params);
bool callISPHalBatch(const std::shared_ptr<mtk::ispcf::IHalISPAdapter>& isphal,
                     const ISPParams& params);

void fillFWMVP(const FrameSetting& setting,
               const std::list<PEU*>& fwmvp,
               FWMVPParams& params);
FWMVPParams fillFWMVP(const FrameSetting& setting,
                      const PEU& fwmvp);
bool callFWMVP(const std::shared_ptr<FWMVP::IFWMVPAdapter>& fwmvp,
               const FWMVPParams& params);

WMRParams fillWMR(const FrameSetting& setting,
                  const std::list<PEU*>& fwmvp);
void fillWMR(const FrameSetting& setting,
             const PEU* fwmvp,
             WMRParams& params);
bool callWMR(const WMRParams& params);

void fillGyro(const FrameSetting& setting,
              const std::list<PEU*>& gyro,
              GyroParams& params);
bool callGyro(NSCam::Utils::GyroMVProvider* provider,
              const GyroParams& params);
bool callGyro(NSCam::Utils::GyroMVProvider* provider,
              const GyroParams& params,
              const MUINT64 frameTs);

void dumpDataPath(const RefPath& path, bool isNDD, const DumpScope& dumpScope,
                  const CostPort& costPort, const bool& useICGyroBuf);

void dumpEnqDataPath(const RefPath& path, bool isNDD,
                     const DumpScope& dumpScope, const CostPort& costPort,
                     const bool& useICGyroBuf);

void dumpSwData(const IO& io);

LazySync makeNDDFunc(const P2G::DumpPath& dumpPath, const unsigned reqNum);

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_WRAPPER_H_
