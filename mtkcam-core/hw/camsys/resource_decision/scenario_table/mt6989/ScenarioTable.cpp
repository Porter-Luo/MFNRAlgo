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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

//
#include "hw/camsys/resource_decision/scenario_table/ScenarioTable.h"
//
#include <string>
#include <unordered_map>
#include <vector>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"

namespace NSCam {
namespace camsys {
namespace camcoordinator {

const std::unordered_map<std::string, ScenarioList> SCENARIO_TABLE = {
  {
    "4K60_VR",   // ScenarioName
    {
      // sensors
      {
        // sensor modes (all seamless modes for a sensor)
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX989_MIPI_RAW",
          .groupId = 0,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .appYuvResolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = (RAW_A|RAW_B),
          .hwMode = HARDWARE_MODE_DCIF,
          .slbSize = 6291456,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX598_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .appYuvResolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX758_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .appYuvResolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_OV64B_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .appYuvResolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
    }
  },
  {
    "FHD60_VR",   // ScenarioName
    {
      // sensors
      {
        // sensor modes (all seamless modes for a sensor)
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX989_MIPI_RAW",
          .groupId = 0,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = (RAW_A|RAW_B),
          .hwMode = HARDWARE_MODE_DCIF,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX598_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX758_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_OV64B_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
    }
  },
  {
    "4K60_VR_3cam",   // ScenarioName
    {
      // sensors
      {
        // sensor modes (all seamless modes for a sensor)
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX989_MIPI_RAW",
          .groupId = 0,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .appYuvResolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = (RAW_A|RAW_B),
          .hwMode = HARDWARE_MODE_DCIF,
          .slbSize = 6291456,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX598_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .appYuvResolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_OV64B_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .appYuvResolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
    }
  },
  {
    "FHD60_VR_3cam",   // ScenarioName
    {
      // sensors
      {
        // sensor modes (all seamless modes for a sensor)
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX989_MIPI_RAW",
          .groupId = 0,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = (RAW_A|RAW_B),
          .hwMode = HARDWARE_MODE_DCIF,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX598_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_OV64B_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
    }
  },
  {
    "FHD60_DCG_VR_3cam",   // ScenarioName
    {
      // sensors
      {
        // sensor modes (all seamless modes for a sensor)
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX989_MIPI_RAW",
          .groupId = 0,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_FHD,
          .feature = SensorFeature::HDR_DCG_2EXP,
          .raws = (RAW_A|RAW_B),
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX598_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX758_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = true,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
    }
  },
  {
    "4K60_Capture",   // ScenarioName
    {
      // sensors
      {
        // sensor modes (all seamless modes for a sensor)
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX989_MIPI_RAW",
          .groupId = 0,
          .fps = 60,
          .hasVideoConsumer = false,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = (RAW_A|RAW_B),
          .hwMode = HARDWARE_MODE_DCIF,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX598_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = false,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX758_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = false,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_OV64B_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = false,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
    }
  },
  {
    "4K60_Capture_3cam",   // ScenarioName
    {
      // sensors
      {
        // sensor modes (all seamless modes for a sensor)
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX989_MIPI_RAW",
          .groupId = 0,
          .fps = 60,
          .hasVideoConsumer = false,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = (RAW_A|RAW_B),
          .hwMode = HARDWARE_MODE_DCIF,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_IMX598_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = false,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
      {
        {
          .sensorDrvName = "SENSOR_DRVNAME_OV64B_MIPI_RAW",
          .groupId = 1,
          .fps = 60,
          .hasVideoConsumer = false,
          .resolution = RESOLUTION_4K,
          .feature = SensorFeature::NORMAL,
          .raws = RAW_C,
          .hwMode = HARDWARE_MODE_DEFAULT,
          .slbSize = 0,
        },
      },
    }
  },
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
