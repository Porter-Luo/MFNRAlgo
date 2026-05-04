#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
DUMP_BASE="/data/vendor/camera_dump"

adb shell mkdir -p "${DUMP_BASE}"
adb shell mkdir -p "${DUMP_BASE}/mfnralgo/yuv"
adb shell mkdir -p "${DUMP_BASE}/mfnralgo/rawconditioner"
adb shell mkdir -p "${DUMP_BASE}/mfnralgo/mfnralgoLite"

RAWCONF_LOCAL="${SCRIPT_DIR}/RawConditioner/rawconditioner_tuning.conf"
if [ -f "${RAWCONF_LOCAL}" ]; then
  adb push "${RAWCONF_LOCAL}" "${DUMP_BASE}/rawconditioner_tuning.conf"
  adb shell chmod 644 "${DUMP_BASE}/rawconditioner_tuning.conf"
  RAWCONF_PUSHED=1
else
  RAWCONF_PUSHED=0
fi

MFNRCONF_LOCAL="${SCRIPT_DIR}/MFNRAlgo-lite/mfnr_lite_tuning.conf"
if [ -f "${MFNRCONF_LOCAL}" ]; then
  adb push "${MFNRCONF_LOCAL}" "${DUMP_BASE}/mfnr_lite_tuning.conf"
  adb shell chmod 644 "${DUMP_BASE}/mfnr_lite_tuning.conf"
  MFNRCONF_PUSHED=1
else
  MFNRCONF_PUSHED=0
fi

YUVCONF_LOCAL="${SCRIPT_DIR}/YuvPostAlgo/yuv_post_tuning.conf"
if [ -f "${YUVCONF_LOCAL}" ]; then
  adb push "${YUVCONF_LOCAL}" "${DUMP_BASE}/yuv_post_tuning.conf"
  adb shell chmod 644 "${DUMP_BASE}/yuv_post_tuning.conf"
  YUVCONF_PUSHED=1
else
  YUVCONF_PUSHED=0
fi

# Runtime enable is now controlled by OdmCamera request vendor tag:
# com.mediatek.control.capture.hintForCustomTuning[2].
adb shell setprop vendor.debug.rawcond.tuning_enable 1
adb shell setprop vendor.debug.mfnralgo.tuning_enable 1
adb shell setprop vendor.debug.rawcond.tuning_log 1
adb shell setprop vendor.debug.mfnralgo.tuning_log 1
adb shell setprop vendor.debug.mfnralgo.dump 1
adb shell setprop log.tag.MFNRCoupledSelector I
adb shell sync

echo "✅ 已开启 MFNR/RawConditioner 调试并 push 最新 conf"
if [ "${RAWCONF_PUSHED}" -eq 1 ]; then
  echo "   rawconditioner: ${DUMP_BASE}/rawconditioner_tuning.conf (updated)"
else
  echo "   rawconditioner: not found in workspace, keep device file"
fi
if [ "${MFNRCONF_PUSHED}" -eq 1 ]; then
  echo "   mfnr-lite:      ${DUMP_BASE}/mfnr_lite_tuning.conf (updated)"
else
  echo "   mfnr-lite:      not found in workspace, keep device file"
fi
if [ "${YUVCONF_PUSHED}" -eq 1 ]; then
  echo "   yuv-post:       ${DUMP_BASE}/yuv_post_tuning.conf (updated)"
else
  echo "   yuv-post:       not found in workspace, keep device file"
fi
read -n 1 -s -r -p "按任意键关闭窗口"
