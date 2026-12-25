/*
Copyright (c) 2017-2021, The Linux Foundation. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are
met:
    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above
      copyright notice, this list of conditions and the following
      disclaimer in the documentation and/or other materials provided
      with the distribution.
    * Neither the name of The Linux Foundation nor the names of its
      contributors may be used to endorse or promote products derived
      from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED "AS IS" AND ANY EXPRESS OR IMPLIED
WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT
ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS
BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

/*
* ​Changes from Qualcomm Innovation Center, Inc. are provided under the following license:
*
* Copyright (c) 2022-2025 Qualcomm Innovation Center, Inc. All rights reserved.
* SPDX-License-Identifier: BSD-3-Clause-Clear
*/

#include <fcntl.h>
#include <display/drm/sde_drm.h>
#include <utils/debug.h>
#include <utils/sys.h>
#include <utils/rect.h>
#include <vector>
#include <string>
#include <cstring>
#include <cstdlib>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <algorithm>
#include <time.h>

#include "hw_peripheral_drm.h"
#include "../../../sde-drm/drm_property.h"

#define __CLASS__ "HWPeripheralDRM"

using sde_drm::DRMDisplayType;
using sde_drm::DRMOps;
using sde_drm::DRMPowerMode;
using sde_drm::DppsFeaturePayload;
using sde_drm::DRMDppsFeatureInfo;
using sde_drm::DRMPanelFeatureID;
using sde_drm::DRMPanelFeatureInfo;
using sde_drm::DRMSecureMode;

namespace sdm {

namespace {

uint64_t GetMonotonicTimeMs() {
  struct timespec time = {};
  clock_gettime(CLOCK_MONOTONIC, &time);
  return (UINT64(time.tv_sec) * 1000) + (UINT64(time.tv_nsec) / 1000000);
}

}  // namespace

uint64_t HWPeripheralDRM::NowMs() const {
  return GetMonotonicTimeMs();
}

HWPeripheralDRM::HWPeripheralDRM(int32_t display_id, BufferAllocator *buffer_allocator,
                                 HWInfoInterface *hw_info_intf)
  : HWDeviceDRM(buffer_allocator, hw_info_intf) {
  disp_type_ = DRMDisplayType::PERIPHERAL;
  device_name_ = "Peripheral";
  display_id_ = display_id;
  core_id_ = hw_info_intf->GetCoreId();
}

DisplayError HWPeripheralDRM::Init() {
  DisplayError ret = HWDeviceDRM::Init();
  if (ret != kErrorNone) {
    DLOGE("Init failed for %s", device_name_);
    return ret;
  }

  qsync_min_fps_available_ = drm_mgr_intf_->IsPropertyAvailable(
      token_.conn_id, sde_drm::DRMProperty::QSYNC_MIN_FPS);
  // Sample the OFP HBM/LHBM state once at init.
  SampleOplusHbmState(0);

  UpdateLoopBackConnector();
  InitDestScaler();
#ifndef TARGET_INCLUDES_NEO
  InitAIScaler();
#endif

  PopulateBitClkRates();
  CreatePanelFeaturePropertyMap();

  return kErrorNone;
}

void HWPeripheralDRM::InitDestScaler() {
  if (hw_resource_.hw_dest_scalar_info.count) {
    // Do all destination scaler block resource allocations here.
    dest_scaler_blocks_used_ = 1;
    if (kQuadSplit == mixer_attributes_.split_type) {
      dest_scaler_blocks_used_ = 4;
    } else if (kDualSplit == mixer_attributes_.split_type) {
      dest_scaler_blocks_used_ = 2;
    }
    if (hw_resource_.hw_dest_scalar_info.count >=
        (hw_dest_scaler_blocks_used_[core_id_] + dest_scaler_blocks_used_)) {
      // Enough destination scaler blocks available so update the static counter.
      hw_dest_scaler_blocks_used_[core_id_] += dest_scaler_blocks_used_;
    } else {
      dest_scaler_blocks_used_ = 0;
    }
    scalar_data_.resize(dest_scaler_blocks_used_);
    dest_scalar_cache_.resize(dest_scaler_blocks_used_);
    // Update crtc (layer-mixer) configuration info.
    mixer_attributes_.dest_scaler_blocks_used = dest_scaler_blocks_used_;
  }

  topology_control_ = UINT32(sde_drm::DRMTopologyControl::DSPP);
  if (dest_scaler_blocks_used_) {
    topology_control_ |= UINT32(sde_drm::DRMTopologyControl::DEST_SCALER);
  }
}

#ifndef TARGET_INCLUDES_NEO
void HWPeripheralDRM::InitAIScaler() {
  if (hw_resource_.hw_ai_scaler_count) {
    // Do all ai scaler block resource allocations here.
    // ai_scaler_blocks_used_ will be only one irrespective of single or dual DSI.
    if (kQuadSplit == mixer_attributes_.split_type) {
      ai_scaler_blocks_used_ = 0;  // Not Supported
      return;
    }

    ai_scaler_blocks_used_ = 1;
    if (hw_resource_.hw_ai_scaler_count >= (hw_ai_scaler_blocks_used_ + ai_scaler_blocks_used_)) {
      // Enough ai scaler blocks available so update the static counter.
      hw_ai_scaler_blocks_used_ += ai_scaler_blocks_used_;
    } else {
      ai_scaler_blocks_used_ = 0;
    }
    ai_scaler_cache_.resize(ai_scaler_blocks_used_);
    // Update crtc (layer-mixer) configuration info.
    mixer_attributes_.ai_scaler_blocks_used = ai_scaler_blocks_used_;
  }
}
#endif

void HWPeripheralDRM::PopulateBitClkRates() {
  if (!hw_panel_info_.dyn_bitclk_support) {
    return;
  }

  // Group all bit_clk_rates corresponding to DRM_PREFERRED mode.
  uint32_t width = connector_info_.modes[current_mode_index_].mode.hdisplay;
  uint32_t height = connector_info_.modes[current_mode_index_].mode.vdisplay;

  for (auto &mode_info : connector_info_.modes) {
    auto &mode = mode_info.mode;
    if (mode.hdisplay == width && mode.vdisplay == height) {
      for (auto &sub_mode_info : mode_info.sub_modes) {
        for (uint32_t index = 0; index < sub_mode_info.dyn_bitclk_list.size(); index++) {
          if (std::find(bitclk_rates_.begin(), bitclk_rates_.end(),
                sub_mode_info.dyn_bitclk_list[index]) == bitclk_rates_.end()) {
            bitclk_rates_.push_back(sub_mode_info.dyn_bitclk_list[index]);
            DLOGI("Possible bit_clk_rates %" PRIu64, sub_mode_info.dyn_bitclk_list[index]);
          }
        }
      }
    }
  }

  hw_panel_info_.bitclk_rates = bitclk_rates_;
  DLOGI("bit_clk_rates Size %zu", bitclk_rates_.size());
}

DisplayError HWPeripheralDRM::SetJitterConfig(uint32_t jitter_type, float value, uint32_t time) {
  return HWDeviceDRM::SetJitterConfig(jitter_type, value, time);
}

DisplayError HWPeripheralDRM::SetDynamicDSIClock(uint64_t bit_clk_rate) {
  if (last_power_mode_ == DRMPowerMode::DOZE_SUSPEND || last_power_mode_ == DRMPowerMode::OFF) {
    return kErrorNotSupported;
  }

  if (doze_poms_switch_done_ || pending_poms_switch_) {
    return kErrorNotSupported;
  }

  if (vrefresh_ || update_mode_) {
    // vrefresh and/or mode change pending.
    // Defer bit rate clock change.
    return kErrorNotSupported;
  }

  if (GetSupportedBitClkRate(current_mode_index_, bit_clk_rate) ==
      connector_info_.modes[current_mode_index_].curr_bit_clk_rate) {
    return kErrorNone;
  }

  bit_clk_rate_ = bit_clk_rate;
  return kErrorNone;
}

DisplayError HWPeripheralDRM::GetDynamicDSIClock(uint64_t *bit_clk_rate) {
  // Update bit_rate corresponding to current refresh rate.
  *bit_clk_rate = (uint32_t)connector_info_.modes[current_mode_index_].curr_bit_clk_rate;
  return kErrorNone;
}


DisplayError HWPeripheralDRM::SetRefreshRate(uint32_t refresh_rate) {
  if (doze_poms_switch_done_ || pending_poms_switch_) {
    // poms switch in progress
    // Defer any refresh rate setting.
    return kErrorNotSupported;
  }

  DisplayError error = HWDeviceDRM::SetRefreshRate(refresh_rate);
  if (error != kErrorNone) {
    return error;
  }

  return kErrorNone;
}

DisplayError HWPeripheralDRM::SetDisplayMode(const HWDisplayMode hw_display_mode) {
  if (doze_poms_switch_done_ || pending_poms_switch_) {
    return kErrorNotSupported;
  }

  DisplayError error = HWDeviceDRM::SetDisplayMode(hw_display_mode);
  if (error != kErrorNone) {
    return error;
  }

  // update bit clk rates.
  hw_panel_info_.bitclk_rates = bitclk_rates_;

  return kErrorNone;
}

DisplayError HWPeripheralDRM::SetBppMode(uint32_t bpp) {

  if (bpp != static_cast<uint32_t>(kBppMode24) && bpp != static_cast<uint32_t>(kBppMode30)) {
    DLOGE("Invalid bpp mode parameter");
    return kErrorParameters;
  }

  if (bpp == connector_info_.modes[current_mode_index_].curr_bpp_mode) {
    DLOGE("Same as current bpp mode");
    return kErrorParameters;
  }

  //Check whether the sub_modes in current mode support the bpp mode
  sde_drm::DRMModeInfo current_mode = connector_info_.modes[current_mode_index_];
  for (uint32_t submode_idx = 0; submode_idx < current_mode.sub_modes.size(); submode_idx++) {
    if (bpp == current_mode.sub_modes[submode_idx].bpp_mode) {
      bpp_mode_changed_ = bpp;
      return kErrorNone;
    }
  }

  DLOGW("current display mode dont't support switch to bpp: %d", bpp);
  return kErrorNotSupported;
}

DisplayError HWPeripheralDRM::UpdateTransferTime(uint32_t transfer_time) {
  DisplayError error = HWDeviceDRM::UpdateTransferTime(transfer_time);

  return error;
}

DisplayError HWPeripheralDRM::Validate(HWLayersInfo *hw_layers_info) {
  SetDestScalarData(*hw_layers_info);
  SetIdlePCState();
  SetSelfRefreshState();
  SetVMReqState();

  return HWDeviceDRM::Validate(hw_layers_info);
}

bool HWPeripheralDRM::IsCACEnabled(const HWLayersInfo *hw_layers_info) {
  if (hw_layers_info->hw_layers.size() == 0) {
    return false;
  }

  for (uint32_t i = 0; i < hw_layers_info->hw_layers.size(); i++) {
    // if any layer has tunnel pipes then CAC is enabled
    if (hw_layers_info->config[i].tunnel_pipes.size() > 0) {
      return true;
    }
  }

  return false;
}

DisplayError HWPeripheralDRM::UpdateLoopBackConnector() {
  if (hw_resource_.cac_version != kCacVersionLoopback) {
    return kErrorNone;
  }

  // Fake register to get the loopback connector
  sde_drm::DRMDisplayToken token = {};
  int ret = drm_mgr_intf_->RegisterDisplay(sde_drm::DRMDisplayType::VIRTUAL, &token,
                                           true /* loopback connector */);
  if (ret) {
    if (ret != -ENODEV) {
      DLOGE("Failed registering display %d. Error: %d.", sde_drm::DRMDisplayType::VIRTUAL, ret);
    }
    return kErrorResources;
  }

  loopback_conn_id_ = token.conn_id;
  drm_mgr_intf_->UnregisterDisplay(&token);

  return kErrorNone;
}

DisplayError HWPeripheralDRM::ConfigureLoopbackCAC(bool cac_enabled) {
  if (hw_resource_.cac_version != kCacVersionLoopback) {
    return kErrorNone;
  }

  if (loopback_conn_id_ == -1) {
    DLOGE("Invalid virtual connector Id!!");
    return kErrorParameters;
  }

  if (!cac_enabled && !loopback_cac_configured_) {
    return kErrorNone;
  }

  bool register_loopback = cac_enabled && !loopback_cac_configured_;
  if (register_loopback) {
    int ret = drm_mgr_intf_->RegisterDisplay(loopback_conn_id_, &loopback_token_);
    if (ret) {
      if (ret != -ENODEV) {
        DLOGE("Failed registering display %d. Error: %d.", sde_drm::DRMDisplayType::VIRTUAL, ret);
      }
      return kErrorResources;
    }
    loopback_cac_configured_ = true;
  }

  if (loopback_cac_configured_) {
    if (cac_enabled) {
      DLOGV_IF(kTagDriverConfig, "Configuring CAC loopback");
      drm_atomic_intf_->Perform(DRMOps::CONNECTOR_SET_CRTC, loopback_token_.conn_id,
                                token_.crtc_id);
    } else {
      DLOGV_IF(kTagDriverConfig, "Teardown CAC loopback");
      drm_atomic_intf_->Perform(DRMOps::CONNECTOR_SET_CRTC, loopback_token_.conn_id, 0);
      drm_mgr_intf_->UnregisterDisplay(&loopback_token_);
      loopback_token_ = {};
      loopback_cac_configured_ = false;
    }
  }

  return kErrorNone;
}

// ---------------------------------------------------------------------------
// ADFR / SA bridge.
//
// The panel's SA min-fps request is a hint about the deepest refresh the
// DDIC is allowed to self-refresh to once frames stop arriving. It is not a
// render-rate decision: SurfaceFlinger still picks every frame's rate. This
// bridge therefore applies three rules:
//   * any condition that needs a higher floor raises it on that very commit,
//     never behind a confirm or hold timer;
//   * a deeper floor is only ever requested after it has been justified by
//     the current snapshot (brightness or idle) -- a long commit gap is a
//     recovery trigger, not evidence that deep idle is allowed;
//   * nothing is considered submitted until the atomic commit that carried it
//     actually succeeded with the same epoch.
// ---------------------------------------------------------------------------

namespace {

// Oplus ADFR SA payload, decoded by oplus_adfr_property_update() in the
// kernel: SA magic | auto mode magic | OPLUS_ADFR_AUTO_ON/OFF | min fps magic |
// min fps. Keep in sync with oplus/SM8750/oplus_adfr.c.
constexpr uint32_t kAdfrSaMagic = 0x00800000u;
constexpr uint32_t kAdfrAutoModeMagic = 0x00400000u;
constexpr uint32_t kAdfrAutoModeShift = 16;
constexpr uint32_t kAdfrAutoModeMask = 0x3Fu;
constexpr uint32_t kAdfrSaMinFpsMagic = 0x00000080u;
constexpr uint32_t kAdfrSaMinFpsMask = 0x7Fu;
constexpr uint32_t kAdfrAutoOff = 0u;  // OPLUS_ADFR_AUTO_OFF
constexpr uint32_t kAdfrAutoOn = 1u;   // OPLUS_ADFR_AUTO_ON

uint32_t MakeAdfrPayload(uint32_t auto_mode, uint32_t min_fps) {
  return kAdfrSaMagic | kAdfrAutoModeMagic |
         ((auto_mode & kAdfrAutoModeMask) << kAdfrAutoModeShift) | kAdfrSaMinFpsMagic |
         (min_fps & kAdfrSaMinFpsMask);
}

// The AA569 standard timings' adfr-min-fps-mapping-table, in Hz, highest
// first. The last entry is the deepest refresh the timing supports. The
// OPLUS/oa timing (h_skew 2) has no table the kernel acts on; its
// avr_step_fps is 0 and it must not receive SA payloads.
constexpr uint32_t kBuckets120[] = {120, 60, 30, 20, 10, 5, 1};
constexpr uint32_t kBuckets90[] = {90, 45, 30, 15, 10, 5, 1};
constexpr uint32_t kBuckets60[] = {60, 30, 20, 10, 5, 1};

// Thresholds (ms unless noted).
constexpr uint32_t kDeepenConfirmMs = 80;
// The idle render floor of the product: the SF idle cadence and the
// baseline "no deeper than the idle floor" value.
constexpr uint32_t kDeepFloorFps = 10;
constexpr uint32_t kRecoveryGapMs = 500;
constexpr int kResendBudget = 2;
constexpr uint32_t kMaxFailRetry = 3;
constexpr uint64_t kFailLogMinIntervalMs = 1000;

// Protection floors (Hz). These are project-chosen protection values, NOT a
// proven stock policy: the stock DTSI value oplus,adfr-idle-off-min-fps = 20
// only acts when the kernel idle-mode path is enabled and AUTO_OFF/IDLE_OFF
// is active (and the stock AA569 adfr-config 0x1041 has no idle bit); the
// current bridge always uses AUTO_ON. 20 Hz is kept here as a conservative
// transition floor while a protective state is active (unknown brightness,
// backlight off, HBM/PWM brightness range, atomic-failure recovery), to be
// validated on device. The brightness table only opens 1/10/30 Hz in the
// normal stable state. FOD press/unlock recovery and HDR/PWM content use an
// explicit higher window floor.
constexpr uint32_t kProtectionFloorFps = 20;
constexpr uint32_t kFodActiveFloorFps = 60;
constexpr uint32_t kFodReleaseFloorFps = 60;
constexpr uint32_t kFodReleaseHoldMs = 500;
constexpr uint32_t kHdrPresentFloorFps = 60;
constexpr uint32_t kHbmActiveFloorFps = 60;
// The Oplus OFP HBM/LHBM state node: a read-only kernel sysfs attribute
// exposing the actual hbm_state (set when the hbm on/off command takes
// effect), not the "hbm" node's hbm_mode (manual command mode, where 0 does
// not prove HBM/LHBM is really off). Sampled only on protection-relevant
// transitions, never per frame; a missing/unreadable node leaves the state
// unknown (conservative).
constexpr const char *kOplusOfpHbmPath = "/sys/kernel/oplus_display/hbm_state";
// Bounded re-sample interval for the OFP/HBM state (ms). The state can change
// without a FOD/HDR/brightness transition; reading at most once per second is
// not a per-frame sysfs read.
constexpr uint64_t kOfpHbmResampleMs = 1000;
constexpr uint32_t kOfpHbmConfirmCommits = 2;

// Verified AA569 screenBrightnessMap boundaries. The map lives in
// device/oneplus/dodge/configs/display/displayconfig.xml (installed as
// vendor/etc/displayconfig/display_id_4630946756802996883.xml). These are the
// normalized backlight values where the nits curve crosses 20, 50 and 70 nit,
// interpolated linearly between the two neighbouring points of the map
// (0.185039..0.200787 -> 19.49..23.33 nit, 0.279527..0.295275 -> 48.31..54.50
// nit, 0.326771..0.342519 -> 68.11..75.54 nit). Keep in sync with that file.
constexpr float kBrightnessThresholdNits20 = 0.187115f;
constexpr float kBrightnessThresholdNits50 = 0.283820f;
constexpr float kBrightnessThresholdNits70 = 0.330759f;
// Brightening de-bounce: the floor may only deepen once the brighter
// brightness has held for this long and crossed the next boundary by this
// many nits. Darkening takes effect immediately with no de-bounce.
constexpr uint32_t kBrightenHoldMs = 300;
constexpr float kBrightenStabilityNits = 2.0f;
// Normal-brightness ceiling (HBM/PWM transition) in the same normalized space.
// AA569 DTSI sets oplus,dsi-bl-normal-max-level = 3515 against
// qcom,mdss-brightness-max-level = 4094; above it the panel switches HBM/PWM
// mode, which is not a verified SA floor condition, so it is treated
// conservatively.
constexpr float kHbmBoundaryNormalized = 3515.0f / 4094.0f;

// Verified AA569 screenBrightnessMap (65 points, normalized backlight -> nits),
// copied verbatim from device/oneplus/dodge/configs/display/displayconfig.xml.
// The DAL cannot read that XML at runtime (it is parsed by the framework, and
// opening it per brightness update is forbidden), so the curve is embedded
// here. Keep it in sync with the displayconfig file.
struct BrightnessMapPoint {
  float value;
  float nits;
};
constexpr BrightnessMapPoint kScreenBrightnessMap[] = {
    {0.000000000f, 1.976413f},   {0.011811024f, 2.270819f},   {0.027559055f, 2.754591f},
    {0.043307087f, 3.341429f},   {0.059055118f, 4.053285f},   {0.074803150f, 4.916794f},
    {0.090551181f, 5.964265f},   {0.106299213f, 7.234887f},   {0.122047244f, 8.776206f},
    {0.137795276f, 10.645879f},  {0.153543307f, 12.931048f},  {0.169291339f, 16.029573f},
    {0.185039370f, 19.494262f},  {0.200787402f, 23.331661f},  {0.216535433f, 27.547955f},
    {0.232283465f, 32.148870f},  {0.248031496f, 37.139890f},  {0.263779528f, 42.526130f},
    {0.279527559f, 48.312523f},  {0.295275591f, 54.503712f},  {0.311023622f, 61.104180f},
    {0.326771654f, 68.118190f},  {0.342519685f, 75.549861f},  {0.358267717f, 83.403139f},
    {0.374015748f, 91.681827f},  {0.389763780f, 100.389601f}, {0.405511811f, 109.530026f},
    {0.421259843f, 119.106543f}, {0.437007874f, 129.122472f}, {0.452755906f, 139.581078f},
    {0.468503937f, 150.485482f}, {0.480314961f, 158.958193f}, {0.496062992f, 170.650077f},
    {0.511811024f, 182.795992f}, {0.527559055f, 195.398770f}, {0.543307087f, 208.461231f},
    {0.559055118f, 221.986027f}, {0.574803150f, 235.975854f}, {0.590551181f, 250.433289f},
    {0.606299213f, 265.360859f}, {0.622047244f, 280.761056f}, {0.637795276f, 296.636305f},
    {0.653543307f, 312.988993f}, {0.669291339f, 329.821453f}, {0.685039370f, 347.135992f},
    {0.700787402f, 364.934774f}, {0.716535433f, 383.220151f}, {0.732283465f, 401.994130f},
    {0.748031496f, 421.258998f}, {0.763779528f, 441.016710f}, {0.779527559f, 461.269449f},
    {0.795275591f, 482.019126f}, {0.811023622f, 503.267812f}, {0.826771654f, 525.017432f},
    {0.842519685f, 547.269920f}, {0.858267717f, 570.027190f}, {0.874015748f, 593.291062f},
    {0.889763780f, 617.063472f}, {0.905511811f, 641.346149f}, {0.921259843f, 666.141003f},
    {0.937007874f, 691.449665f}, {0.952755906f, 717.273960f}, {0.964566929f, 736.981586f},
    {0.984251969f, 770.476315f}, {1.000000000f, 797.857666f},
};

// Piecewise-linear interpolation of the embedded map. Returns false when the
// normalized value is outside the map's domain (cannot happen for a valid
// level, but is treated as "unknown brightness" if it does).
bool InterpolateNits(float normalized, float *nits) {
  constexpr size_t count = sizeof(kScreenBrightnessMap) / sizeof(kScreenBrightnessMap[0]);
  if (!nits || !(normalized >= 0.0f) || !(normalized <= 1.0f)) {
    return false;
  }
  for (size_t i = 0; i + 1 < count; i++) {
    const BrightnessMapPoint &a = kScreenBrightnessMap[i];
    const BrightnessMapPoint &b = kScreenBrightnessMap[i + 1];
    if (normalized <= a.value) {
      *nits = a.nits;
      return true;
    }
    if (normalized <= b.value) {
      const float span = b.value - a.value;
      const float t = span > 0.0f ? (normalized - a.value) / span : 0.0f;
      *nits = a.nits + t * (b.nits - a.nits);
      return true;
    }
  }
  *nits = kScreenBrightnessMap[count - 1].nits;
  return true;
}

// True when any layer in the stack carries the client's game flag.
bool HasGameLayer(const HWLayersInfo &hw_layers_info) {
  for (const Layer &layer : hw_layers_info.hw_layers) {
    if (layer.flags.is_game) {
      return true;
    }
  }
  return false;
}

// In-display fingerprint layer names. Same strings as
// frameworks/native/services/surfaceflinger/CompositionEngine/include/compositionengine/
// UdfpsExtension.h (UDFPS_DIM_LAYER_NAME / UDFPS_LAYER_NAME) and the Oplus
// fingerprint mask names in hw_device_drm.cpp (UDFPS_TOUCHED_LAYER_NAME).
// A layer is FOD-active when its name carries one of these.
constexpr const char *kFodLayerNameTokens[] = {
    "UdfpsControllerOverlay",
    "Dim Layer for UDFPS",
};

bool HasFodLayerName(const HWLayersInfo &hw_layers_info) {
  for (const Layer &layer : hw_layers_info.hw_layers) {
    for (const char *token : kFodLayerNameTokens) {
      if (layer.layer_name.find(token) != std::string::npos) {
        return true;
      }
    }
  }
  return false;
}

// True when the stack carries HDR content (unverified HDR transition must not
// open the deepest floor).
bool HasHdrContent(const HWLayersInfo &hw_layers_info) {
  return hw_layers_info.flags.hdr_present;
}

bool GetBuckets(uint32_t nominal_fps, const uint32_t **buckets, size_t *count) {
  switch (nominal_fps) {
    case 120:
      *buckets = kBuckets120;
      *count = sizeof(kBuckets120) / sizeof(kBuckets120[0]);
      return true;
    case 90:
      *buckets = kBuckets90;
      *count = sizeof(kBuckets90) / sizeof(kBuckets90[0]);
      return true;
    case 60:
      *buckets = kBuckets60;
      *count = sizeof(kBuckets60) / sizeof(kBuckets60[0]);
      return true;
    default:
      return false;
  }
}

// Snaps a requested floor to the timing's legal bucket: the smallest bucket
// that is >= the request (never above the nominal rate, never below the
// timing's deepest bucket). The kernel clamps out-of-table values up to the
// highest entry, so the bridge must only ever send table values.
bool SnapToBucket(uint32_t nominal_fps, uint32_t requested, uint32_t *bucket) {
  const uint32_t *buckets = nullptr;
  size_t count = 0;
  if (!bucket || !GetBuckets(nominal_fps, &buckets, &count)) {
    return false;
  }
  uint32_t chosen = buckets[0];
  for (size_t i = count; i > 0; i--) {
    if (buckets[i - 1] >= requested) {
      chosen = buckets[i - 1];
      break;
    }
  }
  *bucket = chosen;
  return true;
}

}  // namespace

// Brightness floor classification for the AA569 standard timings.
//
// Oplus' brightness table (20/50/70 nit boundaries) re-expressed in the
// normalized backlight space of the verified displayconfig map:
//   <=20 nit  -> nominal rate (no lowering);
//   (20,50]   -> 30 Hz floor;
//   (50,70]   -> 10 Hz floor;
//   >70       -> 1 Hz, allowed on the verified standard 120 timing only.
// Unknown brightness (level 0 / backlight off, out of range, HBM/PWM, abnormal
// min/max or missing map) stays conservative: no lowering permission, so the
// content-cadence bucket stays in force and 1 Hz is never reached.
//
// Runtime min/max come from hw_panel_info_.panel_min_brightness and
// panel_max_brightness. The latter is read from max_brightness by
// GetHWPanelMaxBrightness; panel_min_brightness has no sysfs source on this
// platform, its 1.0f default is the DTSI fixed hardware lower bound
// (qcom,mdss-dsi-bl-min-level = <1>), not a dynamic read.
//
// Lowest fps the brightness band allows the panel floor to reach, for a given
// nominal timing: <=20 nit keeps the timing's own highest floor (nominal for
// the 120 column), 20..50 -> 30, 50..70 -> 10, >70 -> 1. kUnknown returns 0,
// which the caller treats as "brightness gives no lowering permission".
uint32_t HWPeripheralDRM::BrightnessFloorFps(BrightnessBand band,
                                             uint32_t nominal_fps) const {
  uint32_t allowed = 0;  // 0 = no lowering permission
  switch (band) {
    case BrightnessBand::kBright:
      allowed = 1;
      break;
    case BrightnessBand::kMid:
      allowed = 10;
      break;
    case BrightnessBand::kLow:
      allowed = 30;
      break;
    case BrightnessBand::kDim:
      allowed = nominal_fps;
      break;
    case BrightnessBand::kUnknown:
    default:
      allowed = 0;
      break;
  }
  if (allowed > nominal_fps) {
    allowed = nominal_fps;
  }
  return allowed;
}

// Classify a brightness level with the runtime min/max into a snapshot.
// A snapshot with valid == false means "brightness unknown": out of range,
// backlight off (level 0), abnormal min/max, or the HBM/PWM range; the
// caller must stay conservative for it. Never mutates member state.
HWPeripheralDRM::BrightnessSnapshot HWPeripheralDRM::ClassifyBrightnessLevel(int level) const {
  BrightnessSnapshot snapshot;
  snapshot.level = level;
  snapshot.ts_ms = NowMs();

  const float min = hw_panel_info_.panel_min_brightness;
  const float max = hw_panel_info_.panel_max_brightness;
  // panel_max_brightness_valid_: the runtime max came from a real sysfs read.
  // GetHWPanelMaxBrightness() pre-sets 255.0f, which must not be treated as a
  // valid runtime range (a 4094-level would then be mis-normalized).
  const bool range_ok = panel_max_brightness_valid_ && std::isfinite(min) &&
                        std::isfinite(max) && min > 0.0f && max > min;
  if (!range_ok) {
    return snapshot;
  }
  if (level == 0) {
    // Backlight off path, separate from the valid minimum level.
    snapshot.backlight_off = true;
    return snapshot;
  }
  if (level < static_cast<int>(min) || level > static_cast<int>(max)) {
    return snapshot;
  }

  const float normalized = (static_cast<float>(level) - min) / (max - min);
  float nits = 0.0f;
  if (!InterpolateNits(normalized, &nits)) {
    return snapshot;
  }
  snapshot.valid = true;
  snapshot.normalized = normalized;
  snapshot.nits = nits;
  // Above the panel's normal-max level the backlight switches HBM/PWM mode;
  // that transition is not a verified SA floor condition, so it stays
  // conservative.
  snapshot.hbm_suspected = normalized > kHbmBoundaryNormalized;
  // Classify by the verified curve's normalized boundaries (20/50/70 nit):
  // the nits value comes from the same piecewise-linear map, the normalized
  // comparator keeps the thresholds the single source of truth.
  if (snapshot.hbm_suspected || normalized <= kBrightnessThresholdNits20) {
    snapshot.band = BrightnessBand::kDim;
  } else if (normalized <= kBrightnessThresholdNits50) {
    snapshot.band = BrightnessBand::kLow;
  } else if (normalized <= kBrightnessThresholdNits70) {
    snapshot.band = BrightnessBand::kMid;
  } else {
    snapshot.band = BrightnessBand::kBright;
  }
  return snapshot;
}

void HWPeripheralDRM::UpdateBrightnessSnapshot(int level) {
  const BrightnessBand prev_band = brightness_snapshot_.band;
  const bool prev_valid = brightness_snapshot_.valid;

  brightness_snapshot_ = ClassifyBrightnessLevel(level);
  if (!brightness_snapshot_.valid) {
    // Unknown brightness: drop the applied band and de-bounce state so the
    // next valid snapshot is evaluated from scratch.
    brightness_floor_band_ = BrightnessBand::kUnknown;
    brightness_candidate_band_ = BrightnessBand::kUnknown;
    brightness_candidate_ts_ms_ = 0;
  }
  if (brightness_snapshot_.band != prev_band || brightness_snapshot_.valid != prev_valid) {
    RecordAdfrObs(AdfrObsKind::kBrightness, brightness_snapshot_.ts_ms, qsync_min_fps_epoch_, 0,
                  0, "brightness_band");
  }
}

// Band of the brightness level queued for the next atomic commit (DRM
// property path). The property path only caches the level in
// SetPanelBrightness(); the level takes effect in the atomic commit that
// carries it. So that a darkening is honored by the same commit (and does not
// wait for the next frame), this band is evaluated into the floor decision:
// it can only tighten the floor (darken), never loosen it.
HWPeripheralDRM::BrightnessBand HWPeripheralDRM::PendingBrightnessBand() const {
  if (!pending_brightness_queued_ || pending_brightness_level_ < 0) {
    return BrightnessBand::kUnknown;
  }
  const BrightnessSnapshot pending = ClassifyBrightnessLevel(pending_brightness_level_);
  if (!pending.valid || pending.hbm_suspected) {
    return BrightnessBand::kUnknown;
  }
  return pending.band;
}

// Rank by the effective 120 Hz timing floor, including the separate unknown
// protection: bright 1 < mid 10 < unknown 20 < low 30 < dim 120.
int HWPeripheralDRM::BrightnessBandRank(BrightnessBand band) {
  switch (band) {
    case BrightnessBand::kBright: return 0;
    case BrightnessBand::kMid: return 1;
    case BrightnessBand::kLow: return 3;
    case BrightnessBand::kDim: return 4;
    case BrightnessBand::kUnknown:
    default:
      return 2;
  }
}

// Applies the darkening/brightening asymmetry: a darker (higher) band takes
// effect on the same update, a brighter (lower) band is only honored once it
// has persisted for kBrightenHoldMs and lies at least kBrightenStabilityNits
// past the boundary.
HWPeripheralDRM::BrightnessBand HWPeripheralDRM::ResolveBrightnessFloorBand(
    uint64_t now_ms) {
  const BrightnessBand current = brightness_snapshot_.band;
  if (!brightness_snapshot_.valid || brightness_snapshot_.backlight_off ||
      brightness_snapshot_.hbm_suspected) {
    brightness_floor_band_ = BrightnessBand::kUnknown;
    brightness_candidate_band_ = BrightnessBand::kUnknown;
    brightness_candidate_ts_ms_ = 0;
    return BrightnessBand::kUnknown;
  }
  if (BrightnessBandRank(current) >= BrightnessBandRank(brightness_floor_band_)) {
    // Darkening (or no deeper than what is already applied): apply
    // immediately. A first dim/low snapshot tightens the unknown 20 Hz floor;
    // a first mid/bright snapshot still needs the brightening hold below.
    brightness_floor_band_ = current;
    brightness_candidate_band_ = BrightnessBand::kUnknown;
    brightness_candidate_ts_ms_ = 0;
    return brightness_floor_band_;
  }
  // Brightening: require stability (the band itself plus the margin past the
  // boundary that separates it from the applied band).
  if (brightness_candidate_band_ != current) {
    brightness_candidate_band_ = current;
    brightness_candidate_ts_ms_ = now_ms;
    return brightness_floor_band_;
  }
  if (now_ms - brightness_candidate_ts_ms_ < kBrightenHoldMs) {
    return brightness_floor_band_;
  }
  // Margin check: the new band's nits must exceed the boundary it crosses by
  // at least kBrightenStabilityNits.
  const float boundary_nits =
      (current == BrightnessBand::kBright)
          ? 70.0f
          : (current == BrightnessBand::kMid
                 ? 50.0f
                 : (current == BrightnessBand::kLow ? 20.0f : 0.0f));
  if (brightness_snapshot_.nits < boundary_nits + kBrightenStabilityNits) {
    return brightness_floor_band_;
  }
  brightness_floor_band_ = current;
  brightness_candidate_band_ = BrightnessBand::kUnknown;
  brightness_candidate_ts_ms_ = 0;
  return brightness_floor_band_;
}

void HWPeripheralDRM::OnBrightnessCommitAttempt(bool committed_ok, int carried_level) {
  if (!pending_brightness_queued_) {
    // No request the derived class is tracking: nothing to advance.
    return;
  }
  if (!committed_ok || carried_level < 0) {
    // The commit that would have carried the new level failed, or it did not
    // carry the brightness at all: nothing was applied. Keep the desired
    // level (the next eligible commit retries it, HWDeviceDRM's queue stays
    // armed) and do not update the snapshot from a failed write. The floor
    // decision keeps treating the desired level as pending (conservative).
    brightness_commit_failed_ = true;
    return;
  }
  // Advance with the level this very commit carried, never with a later
  // changed desired level.
  brightness_commit_failed_ = false;
  applied_brightness_level_ = carried_level;
  pending_brightness_level_ = -1;
  pending_brightness_queued_ = false;
  UpdateBrightnessSnapshot(carried_level);
  ResolveBrightnessFloorBand(NowMs());
  adfr_recompute_after_commit_ = true;
  // A brightness change may go with an HBM/LHBM state change; sample the
  // OFP state here (transition-timed, not per frame) using the decision
  // clock.
  SampleOplusHbmState(NowMs());
}

void HWPeripheralDRM::ResetBrightnessAdfrState() {
  brightness_floor_band_ = BrightnessBand::kUnknown;
  brightness_candidate_band_ = BrightnessBand::kUnknown;
  brightness_candidate_ts_ms_ = 0;
}

// The AA569 panel is the only panel the bucket tables, the brightness map and
// the 3515/4094 normal-max calibration were verified against. panel_name is
// the DTSI qcom,mdss-dsi-panel-name ("AA569 P 3 A0019 dsc cmd mode panel").
bool HWPeripheralDRM::IsAa569Panel() const {
  return std::strncmp(hw_panel_info_.panel_name, "AA569 ", 6) == 0;
}

// Reads the read-only kernel oplus_display sysfs "hbm_state" attribute (the
// actual hbm_state: 0 = off, 1 = HBM/LHBM active; not the "hbm" node's
// hbm_mode which is a manual command mode). Returns false when the node is
// missing or unreadable.
bool HWPeripheralDRM::ReadOfpHbmState(bool *active) const {
  if (!active) {
    return false;
  }
  char value[kMaxStringLength] = {0};
  int fd = Sys::open_(kOplusOfpHbmPath, O_RDONLY);
  if (fd < 0) {
    return false;
  }
  const ssize_t n = Sys::pread_(fd, value, sizeof(value) - 1, 0);
  Sys::close_(fd);
  if (n <= 0 || n == static_cast<ssize_t>(sizeof(value) - 1)) {
    return false;
  }
  char *end = nullptr;
  errno = 0;
  const long v = std::strtol(value, &end, 10);
  if (errno != 0 || end == value || (v != 0 && v != 1)) {
    return false;
  }
  while (*end && std::isspace(static_cast<unsigned char>(*end))) {
    ++end;
  }
  if (*end != '\0') {
    return false;
  }
  *active = (v != 0);
  return true;
}

// Refresh the cached OFP HBM/LHBM state snapshot at decision clock now_ms.
// Called at init, on protection-relevant transitions and at a bounded
// low-frequency re-sample (never per frame). A read failure leaves the state
// unknown (conservative); an unknown state never opens 1 Hz.
void HWPeripheralDRM::SampleOplusHbmState(uint64_t now_ms) {
  bool active = false;
  const bool readable = ReadOfpHbmState(&active);
  ofp_hbm_state_known_ = ofp_hbm_monitor_available_ && readable;
  ofp_hbm_active_ = ofp_hbm_state_known_ && active;
  ofp_hbm_sample_ts_ms_ = now_ms;
}

bool HWPeripheralDRM::IsOfpHbmCommitComplete() const {
  // GetStatus deliberately treats every error except timeout as signaled.
  // An error fence cannot establish a completed HBM transition.
  if (!ofp_hbm_commit_fence_) {
    return false;
  }
  Fence::ScopedRef scoped_ref;
  if (scoped_ref.Get(ofp_hbm_commit_fence_) < 0) {
    return false;
  }
  return Fence::Wait(ofp_hbm_commit_fence_, 0) == 0;
}

void HWPeripheralDRM::OnOfpHbmEvent(bool monitor_available) {
  ofp_hbm_monitor_available_ = monitor_available;
  ofp_hbm_confirm_commits_ = kOfpHbmConfirmCommits;
  ofp_hbm_confirm_attempts_ = 4;
  ofp_hbm_commit_fence_.reset();
  // Notification follows the kernel setter, so an active state can protect
  // immediately. A sampled off state still needs completed-commit confirmation.
  SampleOplusHbmState(NowMs());
}

// Same-frame in-display fingerprint (FOD) state. The layer stack carries the
// pressed flag when the platform builds with UDFPS support; the UDFPS layer
// names are matched unconditionally so the protection also works on builds
// where the flag is not compiled in (this product).
bool HWPeripheralDRM::HasFodActive(const HWLayersInfo &hw_layers_info) {
  if (hw_layers_info.flags.fod_pressed_present) {
    return true;
  }
#ifdef UDFPS_ZPOS
  for (const Layer &layer : hw_layers_info.hw_layers) {
    if (layer.flags.fod_pressed) {
      return true;
    }
  }
#endif
  return HasFodLayerName(hw_layers_info);
}

bool HWPeripheralDRM::ResolveQsyncTiming(uint32_t *nominal_fps,
                                         uint32_t *min_supported_fps) const {
  if (!nominal_fps || !min_supported_fps ||
      current_mode_index_ >= connector_info_.modes.size()) {
    return false;
  }
  // The bucket tables and the brightness map are AA569 specific; never
  // assume another panel shares them just because it has an AVR step.
  if (!IsAa569Panel()) {
    return false;
  }
  const sde_drm::DRMModeInfo &mode = connector_info_.modes[current_mode_index_];
  const uint32_t nominal = mode.mode.vrefresh;
  // Only the verified standard timings are eligible: AA569 has two 120 Hz
  // entries, only the one carrying an AVR step is the SA timing. Modes
  // without an AVR step (including the OPLUS/oa timing) are skipped.
  if (mode.avr_step_fps == 0) {
    return false;
  }
  const uint32_t *buckets = nullptr;
  size_t count = 0;
  if (!GetBuckets(nominal, &buckets, &count)) {
    return false;
  }
  *nominal_fps = nominal;
  *min_supported_fps = buckets[count - 1];
  return true;
}

HWPeripheralDRM::QsyncDecision HWPeripheralDRM::DecideQsyncMinFps(
    const HWLayersInfo &hw_layers_info, uint64_t now_ms, uint64_t epoch) {
  QsyncDecision decision;
  decision.epoch = epoch;
  decision.reason = "skip:ineligible";
  adfr_refresh_eligible_ = false;
  adfr_recompute_after_commit_ = false;
  const bool settle_refresh = adfr_refresh_.ConsumeRefresh(epoch, now_ms);
  const bool rechecking_idle = idle_entry_recheck_ && settle_refresh;
  idle_entry_recheck_ = false;

  uint32_t nominal_fps = 0;
  uint32_t min_supported_fps = 0;
  if (!qsync_min_fps_available_ || !ResolveQsyncTiming(&nominal_fps, &min_supported_fps)) {
    return decision;
  }
  if (!hw_panel_info_.is_primary_panel ||
      !(connector_info_.modes[current_mode_index_].cur_panel_mode &
        DRM_MODE_FLAG_CMD_MODE_PANEL)) {
    decision.reason = "skip:not_target";
    return decision;
  }
  // "Cannot write this frame" is kept separate from "this frame has no
  // predicted interval": the latter must never block a mandatory raise.
  const bool power_ok = (last_power_mode_ == sde_drm::DRMPowerMode::ON || first_cycle_);
  if (!power_ok || IsSeamlessTransition() || update_mode_ || pending_poms_switch_ ||
      idle_pc_state_ != sde_drm::DRMIdlePCState::NONE || default_mode_ ||
      !hw_layers_info.common_info || hw_layers_info.hw_layers.empty()) {
    decision.reason = "skip:not_settled";
    return decision;
  }

  // Scene/protection state maintenance runs before any cadence/recovery early
  // return. At 120 Hz SF cadence the nominal path returns every frame, so a
  // FOD press must be recorded here: otherwise releasing the finger later at
  // the 10 Hz idle cadence would look like "never pressed" and the release
  // protection window would be skipped entirely. Inputs are only taken from a
  // settled frame (above); an invalid frame must not fake a release.
  const bool fod_active = HasFodActive(hw_layers_info);
  const bool hdr_present = HasHdrContent(hw_layers_info);
  // The OFP/HBM state is sampled on a protection-relevant transition and at
  // a bounded low-frequency re-sample (< 1/s), never per frame: the HBM state
  // can also change independently of the FOD/HDR/brightness inputs.
  const bool hbm_sample_due =
      ofp_hbm_sample_ts_ms_ == 0 ||
      (now_ms >= ofp_hbm_sample_ts_ms_ && now_ms - ofp_hbm_sample_ts_ms_ >= kOfpHbmResampleMs);
  const bool scene_changed = fod_active != fod_active_last_ || hdr_present != hdr_present_last_;
  if (scene_changed) {
    ofp_hbm_confirm_commits_ = kOfpHbmConfirmCommits;
    ofp_hbm_confirm_attempts_ = 4;
    ofp_hbm_commit_fence_.reset();
  }
  if (hbm_sample_due || scene_changed) {
    SampleOplusHbmState(now_ms);
    if (fod_active && !fod_active_last_) {
      // Press: an active press supersedes any earlier release window.
      fod_release_until_ms_ = 0;
    } else if (!fod_active && fod_active_last_) {
      // Release: the protection window is counted from this release edge, not
      // from the last frame that saw the press.
      fod_release_until_ms_ = now_ms + kFodReleaseHoldMs;
    }
    fod_active_last_ = fod_active;
    hdr_present_last_ = hdr_present;
  }
  if (fod_release_until_ms_ && now_ms >= fod_release_until_ms_) {
    fod_release_until_ms_ = 0;
  }
  const bool fod_protected =
      fod_active || (fod_release_until_ms_ != 0 && now_ms < fod_release_until_ms_);

  const uint64_t frame_interval = hw_layers_info.common_info->frame_interval;
  const bool was_fast = last_frame_interval_ns_ &&
                        last_frame_interval_ns_ < 1000000000ULL / (kDeepFloorFps + 1);
  // Remembered for the observation ring (filled in RecordAdfrObs()).
  last_frame_interval_ns_ = frame_interval;
  const uint32_t requested_fps =
      frame_interval > 0
          ? static_cast<uint32_t>((1000000000ULL + frame_interval / 2) / frame_interval)
          : 0;
  const auto reset_deepen_candidate = [this] {
    qsync_min_fps_candidate_bucket_ = 0;
    qsync_min_fps_candidate_ts_ms_ = 0;
  };

  // Recovery protection: a gap above the original 500 ms threshold is a
  // recovery trigger, never evidence for a deep floor. The first frame after
  // the gap keeps the nominal rate even if its interval still carries the
  // old low value. A high-to-idle switch may get one unchanged redraw to
  // confirm idle after the nominal recovery frame has actually committed.
  const uint64_t gap_ms = last_successful_commit_ts_ms_ != 0
                              ? now_ms - last_successful_commit_ts_ms_
                              : 0;
  if (qsync_min_fps_armed_ && gap_ms > kRecoveryGapMs && !settle_refresh) {
    idle_entry_recheck_ = !qsync_min_fps_protected_ && was_fast &&
                          requested_fps == kDeepFloorFps && !fod_protected && !hdr_present &&
                          !hw_layers_info.flags.only_video_updating && !HasGameLayer(hw_layers_info);
    adfr_refresh_eligible_ = idle_entry_recheck_;
    qsync_min_fps_protected_ = true;
  }
  if (qsync_min_fps_protected_) {
    reset_deepen_candidate();
    if (requested_fps > kDeepFloorFps || (rechecking_idle && requested_fps == kDeepFloorFps)) {
      qsync_min_fps_protected_ = false;
    } else {
      decision.action = QsyncDecision::Action::kSet;
      decision.bucket = nominal_fps;
      decision.auto_on = kAdfrAutoOn;
      decision.reason = "set:recovery";
      return decision;
    }
  }

  // No predicted interval: conservative nominal, do not treat a cached value
  // as a low-frame cadence.
  if (frame_interval == 0) {
    reset_deepen_candidate();
    if (qsync_min_fps_armed_ && qsync_min_fps_payload_ == MakeAdfrPayload(kAdfrAutoOn, nominal_fps)) {
      decision.action = QsyncDecision::Action::kKeep;
      decision.bucket = nominal_fps;
      decision.auto_on = kAdfrAutoOn;
      decision.reason = "keep:no_interval";
      return decision;
    }
    decision.action = QsyncDecision::Action::kSet;
    decision.bucket = nominal_fps;
    decision.auto_on = kAdfrAutoOn;
    decision.reason = "set:no_interval";
    return decision;
  }

  if (requested_fps >= nominal_fps) {
    reset_deepen_candidate();
    if (qsync_min_fps_bucket_ == nominal_fps && qsync_min_fps_armed_) {
      decision.action = QsyncDecision::Action::kKeep;
      decision.bucket = nominal_fps;
      decision.auto_on = kAdfrAutoOn;
      decision.reason = "keep:nominal";
      return decision;
    }
    decision.action = QsyncDecision::Action::kSet;
    decision.bucket = nominal_fps;
    decision.auto_on = kAdfrAutoOn;
    decision.reason = "set:nominal";
    return decision;
  }

  uint32_t bucket = 0;
  if (!SnapToBucket(nominal_fps, requested_fps, &bucket)) {
    decision.reason = "skip:snap_failed";
    return decision;
  }

  // ------------------------------------------------------------------
  // Floor composition: final_floor = max(content_floor, brightness_floor,
  // protection_floor), then snapped to a legal bucket.
  //   - content floor: the predicted cadence bucket, only while content is
  //     actively protecting its cadence (video-only, game, or a cadence above
  //     the idle floor);
  //   - brightness floor: the verified AA569 brightness table (<=20 nit
  //     nominal, 20..50 -> 30, 50..70 -> 10, >70 -> 1), 120 timing only for
  //     now. Unknown brightness grants no lowering;
  //   - protection floor: FOD press (60), FOD release hold window (60),
  //     HDR/PWM content (60), OFP HBM/LHBM active (60), and the project-chosen
  //     conservative transition floor 20 Hz for unknown brightness, backlight
  //     off, HBM/PWM brightness range, unknown HBM/OFP state and
  //     brightness-commit failure recovery.
  // Fixed refresh rate and boot animation are protected through the content
  // path: SF pins/requests a rate above the idle floor, so requested_fps
  // stays > kDeepFloorFps and the content floor keeps the floor.
  // ------------------------------------------------------------------
  // Content floor.
  const bool content_protection =
      hw_layers_info.flags.only_video_updating || HasGameLayer(hw_layers_info) ||
      requested_fps > kDeepFloorFps;
  adfr_refresh_eligible_ = !content_protection;
  uint32_t content_floor = content_protection ? bucket : 0;

  // Brightness floor. The brightness level queued for this same atomic commit
  // (DRM property path) takes part in the decision: a darker or unknown
  // pending level tightens the floor in this very commit instead of the next
  // one, so a sudden darkening is protected even if no further frame is
  // presented.
  BrightnessBand band = ResolveBrightnessFloorBand(now_ms);
  bool pending_brightness_unknown = false;
  if (pending_brightness_queued_) {
    const BrightnessSnapshot pending = ClassifyBrightnessLevel(pending_brightness_level_);
    if (!pending.valid || pending.hbm_suspected) {
      // Unknown pending input adds its own 20 Hz protection. Preserve an
      // already stricter dim/low floor instead of replacing it with unknown.
      pending_brightness_unknown = true;
    } else if (BrightnessBandRank(pending.band) > BrightnessBandRank(band)) {
      band = pending.band;
    }
  }
  uint32_t brightness_floor = 0;
  if (nominal_fps == 120) {
    brightness_floor = BrightnessFloorFps(band, nominal_fps);
  }
  const bool brightness_unknown =
      (band == BrightnessBand::kUnknown) || pending_brightness_unknown;

  // Protection floor.
  uint32_t protection_floor = 0;
  if (fod_active) {
    protection_floor = std::max(protection_floor, kFodActiveFloorFps);
  } else if (fod_protected) {
    protection_floor = std::max(protection_floor, kFodReleaseFloorFps);
  }
  if (hdr_present) {
    protection_floor = std::max(protection_floor, kHdrPresentFloorFps);
  }
  if (ofp_hbm_state_known_) {
    if (ofp_hbm_active_) {
      protection_floor = std::max(protection_floor, kHbmActiveFloorFps);
    }
  } else {
    // HBM/OFP state unknown: stay conservative (no 1 Hz).
    protection_floor = std::max(protection_floor, kProtectionFloorFps);
  }
  if (ofp_hbm_confirm_commits_ > 0) {
    protection_floor = std::max(protection_floor, kProtectionFloorFps);
  }
  if (brightness_unknown || brightness_commit_failed_) {
    protection_floor = std::max(protection_floor, kProtectionFloorFps);
  }

  uint32_t final_floor = std::max(content_floor, brightness_floor);
  final_floor = std::max(final_floor, protection_floor);
  // 1 Hz is only opened on the verified standard 120 timing; the 90/60
  // timings keep the 10 Hz idle floor until they are validated separately.
  if (nominal_fps != 120) {
    final_floor = std::max(final_floor, kDeepFloorFps);
  }
  uint32_t final_bucket = 0;
  if (!SnapToBucket(nominal_fps, final_floor, &final_bucket)) {
    decision.reason = "skip:snap_failed";
    return decision;
  }
  bucket = final_bucket;
  if (!qsync_min_fps_armed_ || bucket >= qsync_min_fps_bucket_) {
    // A higher/equal target interrupts continuity even if the already-armed
    // payload needs no write. A later lower target starts a fresh 80ms hold.
    reset_deepen_candidate();
  }
  // Raising the floor is immediate; only lowering it is de-bounced.
  if (!qsync_min_fps_armed_ || bucket > qsync_min_fps_bucket_) {
    decision.action = QsyncDecision::Action::kSet;
    decision.bucket = bucket;
    decision.auto_on = kAdfrAutoOn;
    decision.reason = "set:raise";
    return decision;
  }
  if (bucket == qsync_min_fps_bucket_) {
    decision.action = QsyncDecision::Action::kKeep;
    decision.bucket = bucket;
    decision.auto_on = kAdfrAutoOn;
    decision.reason = "keep:same";
    return decision;
  }
  // Deepening: require the requested bucket to persist for a short window
  // before it is written.
  if (qsync_min_fps_candidate_bucket_ != bucket) {
    qsync_min_fps_candidate_bucket_ = bucket;
    qsync_min_fps_candidate_ts_ms_ = now_ms;
    decision.reason = "skip:candidate";
    return decision;
  }
  if (now_ms - qsync_min_fps_candidate_ts_ms_ < kDeepenConfirmMs) {
    decision.reason = "skip:confirm";
    return decision;
  }
  decision.action = QsyncDecision::Action::kSet;
  decision.bucket = bucket;
  decision.auto_on = kAdfrAutoOn;
  decision.reason = "set:deepen";
  return decision;
}

// P0 observation: a bounded ring of state changes / first hits / failures.
// Entries are also logged once (one compact line per recorded event, never per
// frame); the ring exists for a later dump.
void HWPeripheralDRM::RecordAdfrObs(AdfrObsKind kind, uint64_t ts_ms, uint32_t epoch,
                                    uint32_t bucket, uint32_t payload, const char *reason) {
  AdfrObsEntry entry;
  entry.seq = ++adfr_obs_seq_;
  entry.ts_ms = ts_ms;
  entry.kind = kind;
  entry.epoch = epoch;
  entry.bucket = bucket;
  entry.payload = payload;
  entry.power_mode = static_cast<uint32_t>(last_power_mode_);
  entry.mode_index = current_mode_index_;
  if (current_mode_index_ < connector_info_.modes.size()) {
    entry.h_skew = connector_info_.modes[current_mode_index_].mode.hskew;
  }
  entry.frame_interval_ns = last_frame_interval_ns_;
  entry.bright_level = brightness_snapshot_.level;
  entry.bright_nits_x10 =
      brightness_snapshot_.valid ? static_cast<int32_t>(brightness_snapshot_.nits * 10.0f) : -1;
  if (brightness_snapshot_.valid) entry.flags |= 1u << 1;
  if (brightness_snapshot_.hbm_suspected) entry.flags |= 1u << 2;
  if (bucket == 1) entry.flags |= 1u << 0;
  entry.reason = reason;
  adfr_obs_ring_[adfr_obs_next_ % kAdfrObsRingSize] = entry;
  adfr_obs_next_++;
  DLOGI("ADFR obs seq %" PRIu64 " ts %" PRIu64 " kind %u epoch %u bucket %u payload 0x%x "
        "power %u mode %u hskew %u frame_interval_ns %" PRIu64
        " bright %d nits10 %d flags 0x%x reason %s",
        entry.seq, entry.ts_ms, static_cast<uint32_t>(kind), epoch, bucket, payload,
        entry.power_mode, entry.mode_index, entry.h_skew, entry.frame_interval_ns,
        entry.bright_level, entry.bright_nits_x10, entry.flags, reason ? reason : "-");

  // On-demand dump of the ring, triggered by a debug property. The property
  // is only read when an event is recorded (state changes / failures), never
  // per frame.
  int dump = 0;
  if (Debug::GetProperty("vendor.display.adfr_obs_dump", &dump) == 0 && dump != 0) {
    DumpAdfrObs();
  }

  // Deep-floor entry/exit only: record once when the deepest verified floor is
  // submitted and once when it leaves that state.
  if (kind == AdfrObsKind::kCommitArmed) {
    if (bucket == 1 && !adfr_obs_one_hz_seen_) {
      adfr_obs_one_hz_seen_ = true;
      DLOGI("ADFR obs first 1Hz submitted seq %" PRIu64 " ts %" PRIu64, entry.seq, entry.ts_ms);
    } else if (bucket != 1 && adfr_obs_one_hz_seen_) {
      adfr_obs_one_hz_seen_ = false;
      DLOGI("ADFR obs left 1Hz seq %" PRIu64 " ts %" PRIu64 " bucket %u", entry.seq, entry.ts_ms,
            bucket);
    }
  }
}

void HWPeripheralDRM::DumpAdfrObs() {
  const size_t count = adfr_obs_next_ < kAdfrObsRingSize ? adfr_obs_next_ : kAdfrObsRingSize;
  for (size_t i = 0; i < count; i++) {
    const AdfrObsEntry &e = adfr_obs_ring_[(adfr_obs_next_ - count + i) % kAdfrObsRingSize];
    DLOGI("ADFR dump seq %" PRIu64 " ts %" PRIu64 " kind %u epoch %u bucket %u payload 0x%x "
          "power %u mode %u frame_interval_ns %" PRIu64
          " bright %d nits10 %d flags 0x%x reason %s",
          e.seq, e.ts_ms, static_cast<uint32_t>(e.kind), e.epoch, e.bucket, e.payload,
          e.power_mode, e.mode_index, e.frame_interval_ns, e.bright_level, e.bright_nits_x10,
          e.flags, e.reason ? e.reason : "-");
  }
}

void HWPeripheralDRM::InvalidateAdfr(const char *reason) {
  qsync_min_fps_epoch_++;
  adfr_refresh_.Reset(qsync_min_fps_epoch_);
  idle_entry_recheck_ = false;
  last_frame_interval_ns_ = 0;
  adfr_refresh_eligible_ = false;
  qsync_min_fps_armed_ = false;
  qsync_min_fps_bucket_ = 0;
  qsync_min_fps_candidate_bucket_ = 0;
  qsync_min_fps_candidate_ts_ms_ = 0;
  qsync_min_fps_bucket_ts_ms_ = 0;
  last_successful_commit_ts_ms_ = 0;
  qsync_min_fps_queued_this_frame_ = false;
  qsync_min_fps_pending_epoch_ = 0;
  qsync_min_fps_pending_payload_ = 0;
  qsync_min_fps_pending_bucket_ = 0;
  qsync_min_fps_payload_ = 0;
  qsync_min_fps_resend_pending_ = kResendBudget;
  qsync_min_fps_protected_ = false;
  qsync_min_fps_add_fail_count_ = 0;
  qsync_min_fps_commit_fail_count_ = 0;
  // Power/mode change: the brightness floor also has to be re-evaluated from
  // the next stable commit.
  ResetBrightnessAdfrState();
  // Drop stale scene history: the edges seen before the change (FOD press /
  // release, HDR) and the OFP/HBM state must be re-read from valid input of
  // the new epoch; an old known-off HBM must not open 1 Hz after a power
  // cycle.
  fod_active_last_ = false;
  hdr_present_last_ = false;
  fod_release_until_ms_ = 0;
  ofp_hbm_state_known_ = false;
  ofp_hbm_active_ = false;
  ofp_hbm_sample_ts_ms_ = 0;
  ofp_hbm_confirm_commits_ = kOfpHbmConfirmCommits;
  ofp_hbm_confirm_attempts_ = 4;
  ofp_hbm_commit_fence_.reset();
  DLOGI("ADFR invalidated display %d reason %s epoch %" PRIu64, display_id_,
        reason ? reason : "unknown", qsync_min_fps_epoch_);
  RecordAdfrObs(AdfrObsKind::kInvalidated, NowMs(), qsync_min_fps_epoch_, 0, 0,
                reason);
}

void HWPeripheralDRM::SetQsyncMinFps(const HWLayersInfo &hw_layers_info) {
  adfr_refresh_.Arm(0);
  adfr_refresh_eligible_ = false;
  adfr_recompute_after_commit_ = false;
  qsync_min_fps_queued_this_frame_ = false;
  if (default_mode_) {
    return;
  }
  const uint64_t now_ms = NowMs();
  const uint64_t epoch = qsync_min_fps_epoch_;
  const QsyncDecision decision = DecideQsyncMinFps(hw_layers_info, now_ms, epoch);
  if (decision.action == QsyncDecision::Action::kSkip) {
    if (decision.reason) {
      DLOGV_IF(kTagDriverConfig, "ADFR skip display %d reason %s epoch %" PRIu64,
               display_id_, decision.reason, epoch);
    }
    return;
  }
  // A kKeep decision means the floor is unchanged, but the kernel may have
  // silently dropped the AUTO_ON packet (e.g. right after a reset it filters
  // auto-on commands until RD_PTR), leaving the driver in AUTO_OFF while the
  // atomic commit still succeeded. While the resend budget granted by
  // InvalidateAdfr() is not used up, re-add the current payload on a keep;
  // only a successful commit spends the budget (see OnQsyncCommitResult).
  bool resend_on_keep = false;
  if (decision.action == QsyncDecision::Action::kKeep) {
    if (!qsync_min_fps_armed_ || qsync_min_fps_resend_pending_ <= 0) {
      return;
    }
    resend_on_keep = true;
  }
  const uint32_t payload = MakeAdfrPayload(decision.auto_on, decision.bucket);
  if (!resend_on_keep && qsync_min_fps_armed_ && qsync_min_fps_payload_ == payload &&
      qsync_min_fps_resend_pending_ == 0) {
    return;
  }
  const int ret = drm_atomic_intf_->AddConnectorProperty(sde_drm::DRMProperty::QSYNC_MIN_FPS,
                                                          payload);
  if (ret < 0) {
    qsync_min_fps_add_fail_count_++;
    adfr_refresh_eligible_ = false;
    if (qsync_min_fps_last_fail_log_ts_ms_ == 0 ||
        (now_ms - qsync_min_fps_last_fail_log_ts_ms_) >= kFailLogMinIntervalMs) {
      qsync_min_fps_last_fail_log_ts_ms_ = now_ms;
      DLOGW("ADFR add property failed display %d ret %d count %u epoch %" PRIu64,
            display_id_, ret, qsync_min_fps_add_fail_count_, epoch);
    }
    RecordAdfrObs(AdfrObsKind::kAddPropFailed, now_ms, epoch, decision.bucket, payload,
                  decision.reason);
    return;
  }
  qsync_min_fps_queued_this_frame_ = true;
  qsync_min_fps_pending_epoch_ = epoch;
  qsync_min_fps_pending_payload_ = payload;
  qsync_min_fps_pending_bucket_ = decision.bucket;
  RecordAdfrObs(AdfrObsKind::kRequestQueued, now_ms, epoch, decision.bucket, payload,
                decision.reason);
}

void HWPeripheralDRM::UpdateAdfrRefreshDeadline(uint64_t now_ms) {
  adfr_refresh_.Arm(0);
  if (idle_entry_recheck_ && adfr_refresh_eligible_ && qsync_min_fps_armed_) {
    adfr_refresh_.Arm(now_ms + kDeepenConfirmMs);
    return;
  }
  if (!adfr_refresh_eligible_ || !qsync_min_fps_armed_ || qsync_min_fps_protected_) {
    return;
  }
  uint64_t deadline_ms = 0;
  const auto consider = [&](uint64_t candidate_ms) {
    if (candidate_ms) {
      // A commit can return after a hold expired. The pending transition
      // still needs one normal redraw instead of silently losing its timer.
      const uint64_t next_ms = candidate_ms > now_ms ? candidate_ms : now_ms + 1;
      if (!deadline_ms || next_ms < deadline_ms) {
        deadline_ms = next_ms;
      }
    }
  };
  if (brightness_candidate_band_ != BrightnessBand::kUnknown) {
    const float boundary = brightness_candidate_band_ == BrightnessBand::kBright ? 70.0f
        : brightness_candidate_band_ == BrightnessBand::kMid ? 50.0f : 20.0f;
    if (brightness_snapshot_.nits >= boundary + kBrightenStabilityNits) {
      consider(brightness_candidate_ts_ms_ + kBrightenHoldMs);
    }
  }
  if (qsync_min_fps_candidate_bucket_ &&
      qsync_min_fps_candidate_bucket_ < qsync_min_fps_bucket_) {
    consider(qsync_min_fps_candidate_ts_ms_ + kDeepenConfirmMs);
  }
  consider(fod_release_until_ms_);
  if ((ofp_hbm_confirm_commits_ && ofp_hbm_confirm_attempts_) ||
      qsync_min_fps_resend_pending_ > 0 ||
      adfr_recompute_after_commit_) {
    consider(now_ms + kDeepenConfirmMs);
  }
  adfr_refresh_.Arm(deadline_ms);
}

void HWPeripheralDRM::OnQsyncCommitResult(bool committed_ok, bool queued_this_commit,
                                          uint64_t commit_epoch) {
  const uint32_t payload = qsync_min_fps_pending_payload_;
  const uint32_t bucket = qsync_min_fps_pending_bucket_;
  const uint64_t epoch = qsync_min_fps_pending_epoch_;
  qsync_min_fps_queued_this_frame_ = false;
  qsync_min_fps_pending_epoch_ = 0;
  qsync_min_fps_pending_payload_ = 0;
  qsync_min_fps_pending_bucket_ = 0;
  const uint64_t now_ms = NowMs();
  if (commit_epoch != qsync_min_fps_epoch_) {
    // A result from a previous epoch cannot confirm the new epoch's HBM
    // sample, refresh its commit clock, or change its failure accounting.
    qsync_min_fps_resend_pending_ = kResendBudget;
    return;
  }
  if (!committed_ok) {
    adfr_refresh_.Cancel();
    // Frame commit itself failed: nothing about it can be trusted. Keep the
    // pending request so the next eligible commit re-sends it; log the
    // whole-frame failure separately from the ADFR property failure.
    qsync_min_fps_commit_fail_count_++;
    if (qsync_min_fps_last_fail_log_ts_ms_ == 0 ||
        (now_ms - qsync_min_fps_last_fail_log_ts_ms_) >= kFailLogMinIntervalMs) {
      qsync_min_fps_last_fail_log_ts_ms_ = now_ms;
      DLOGW("ADFR commit failed display %d queued %d count %u epoch %" PRIu64, display_id_,
            queued_this_commit, qsync_min_fps_commit_fail_count_, commit_epoch);
    }
    if (qsync_min_fps_commit_fail_count_ >= kMaxFailRetry) {
      qsync_min_fps_protected_ = true;
    }
    RecordAdfrObs(AdfrObsKind::kCommitFailed, now_ms, commit_epoch, bucket, payload,
                  "commit_failed");
    return;
  }
  // A healthy frame breaks the consecutive atomic-failure sequence even
  // when no QSYNC property was needed (or its add failed in this frame).
  // Property-add failures have separate accounting and are not consumed here.
  qsync_min_fps_commit_fail_count_ = 0;
  if (ofp_hbm_confirm_commits_ > 0) {
    // Atomic return alone cannot confirm asynchronous HBM commands. Keep the
    // first fence belonging to this transition until it signals. Four finite
    // redraw attempts are enough to avoid an unbounded empty-commit loop; an
    // unavailable/late fence leaves the protective floor in place.
    if (ofp_hbm_confirm_attempts_) {
      --ofp_hbm_confirm_attempts_;
    }
    if (IsOfpHbmCommitComplete()) {
      SampleOplusHbmState(now_ms);
      --ofp_hbm_confirm_commits_;
      adfr_recompute_after_commit_ = true;
    }
  }
  if (!queued_this_commit) {
    // A healthy frame with no new request still confirms the current floor.
    last_successful_commit_ts_ms_ = now_ms;
    UpdateAdfrRefreshDeadline(now_ms);
    return;
  }
  qsync_min_fps_armed_ = true;
  qsync_min_fps_payload_ = payload;
  qsync_min_fps_bucket_ = bucket;
  qsync_min_fps_bucket_ts_ms_ = now_ms;
  qsync_min_fps_candidate_bucket_ = bucket;
  qsync_min_fps_candidate_ts_ms_ = now_ms;
  last_successful_commit_ts_ms_ = now_ms;
  qsync_min_fps_add_fail_count_ = 0;
  if (qsync_min_fps_resend_pending_ > 0) {
    qsync_min_fps_resend_pending_--;
  }
  RecordAdfrObs(AdfrObsKind::kCommitArmed, now_ms, epoch, bucket, payload, "armed");
  UpdateAdfrRefreshDeadline(now_ms);
}

DisplayError HWPeripheralDRM::Commit(HWLayersInfo *hw_layers_info) {
  SetDestScalarData(*hw_layers_info);

  int64_t cwb_fence_fd = -1;
  bool has_fence = SetupConcurrentWriteback(*hw_layers_info, false, &cwb_fence_fd);
  bool cac_enabled = IsCACEnabled(hw_layers_info);
  auto error = ConfigureLoopbackCAC(cac_enabled);
  if (error != kErrorNone) {
    DLOGE("Failed to configure CacLoopback!");
    return error;
  }

  SetIdlePCState();
  SetQsyncMinFps(*hw_layers_info);
  SetSelfRefreshState();
  SetVMReqState();

  if (first_cycle_) {
    SetDisplayMode(
        static_cast<HWDisplayMode>(connector_info_.modes[current_mode_index_].cur_panel_mode));
  }

  drm_atomic_intf_->Perform(DRMOps::CONNECTOR_SET_EPT, token_.conn_id,
                            hw_layers_info->common_info->expected_present_time);

  drm_atomic_intf_->Perform(DRMOps::CONNECTOR_SET_FRAME_INTERVAL, token_.conn_id,
                            hw_layers_info->common_info->frame_interval);

  drm_atomic_intf_->Perform(DRMOps::CONNECTOR_SET_USECASE_IDX, token_.conn_id,
                            hw_layers_info->flags.only_video_updating);
  const bool qsync_queued = qsync_min_fps_queued_this_frame_;
  const uint64_t commit_epoch = qsync_min_fps_epoch_;
  // The DRM brightness property accounting is done by HWDeviceDRM: the commit
  // paths (atomic commit and the power NullCommit paths) report the exact
  // committed level through OnBrightnessCommitAttempt().
  error = HWDeviceDRM::Commit(hw_layers_info);
  if (error == kErrorNone && !default_mode_ && commit_epoch == qsync_min_fps_epoch_ &&
      ofp_hbm_confirm_commits_ && !ofp_hbm_commit_fence_) {
    ofp_hbm_commit_fence_ = hw_layers_info->retire_fence;
  }
  shared_ptr<Fence> cwb_fence = Fence::Create(INT(cwb_fence_fd), "cwb_fence");
  // DefaultCommit bypasses the atomic request entirely, so a queued property
  // was never submitted there.
  const bool qsync_failed_queued = qsync_queued && default_mode_;
  OnQsyncCommitResult(error == kErrorNone && !qsync_failed_queued, qsync_queued,
                      commit_epoch);
  if (error != kErrorNone) {
    return error;
  }

  if (has_fence) {
    hw_layers_info->output_buffer->release_fence = cwb_fence;
  }

  CacheDestScalarData();
  PostCommitConcurrentWriteback(hw_layers_info->output_buffer);

  // Initialize to default after successful commit
  synchronous_commit_ = false;
  active_ = true;

  if (pending_poms_switch_) {
    HWDeviceDRM::SetDisplayMode(kModeCommand);
    hw_panel_info_.bitclk_rates = bitclk_rates_;
    doze_poms_switch_done_ = true;
    pending_poms_switch_ = false;
  }

  idle_pc_state_ = sde_drm::DRMIdlePCState::NONE;
  // After commit, update the Self Refresh state
  if (self_refresh_state_ != kSelfRefreshNone) {
    if (self_refresh_state_ == kSelfRefreshReadAlloc) {
      self_refresh_state_ = kSelfRefreshDisableReadAlloc;
    } else if (self_refresh_state_ == kSelfRefreshDisableReadAlloc ||
               self_refresh_state_ == kSelfRefreshWriteAlloc) {
      self_refresh_state_ = kSelfRefreshNone;
    }
  }
  return error;
}

void HWPeripheralDRM::ResetDestScalarCache() {
  if (dest_scaler_blocks_used_ > 0) {
    for (uint32_t j = 0; j < scalar_data_.size(); j++) {
      dest_scalar_cache_[j] = {};
    }
  }
#ifndef TARGET_INCLUDES_NEO
  if (ai_scaler_blocks_used_ > 0) {
    for (uint32_t j = 0; j < ai_scaler_cache_.size(); j++) {
      ai_scaler_cache_[j] = {};
    }
  }
#endif
}

void HWPeripheralDRM::SetDestScalarData(const HWLayersInfo &hw_layer_info) {
  if (dest_scaler_blocks_used_ > 0) {
    SetDestScalarData(hw_layer_info.dest_scale_info_map);
  }
#ifndef TARGET_INCLUDES_NEO
  if (ai_scaler_blocks_used_ > 0) {
    SetAIScalerData(hw_layer_info.ai_scale_info_map);
  }
#endif
}

void HWPeripheralDRM::SetDestScalarData(const DestScaleInfoMap dest_scale_info_map) {
  if (!hw_scale_ || !dest_scaler_blocks_used_) {
    return;
  }

  for (uint32_t i = 0; i < dest_scaler_blocks_used_; i++) {
    auto it = dest_scale_info_map.find(i);

    if (it == dest_scale_info_map.end()) {
      continue;
    }

    HWDestScaleInfo *dest_scale_info = it->second;
    SDEScaler *scale = &scalar_data_[i];
    hw_scale_->SetScaler(dest_scale_info->scale_data, scale);

    sde_drm_dest_scaler_cfg *dest_scalar_data = &sde_dest_scalar_data_.ds_cfg[i];
    dest_scalar_data->flags = 0;
    if (scale->scaler_v2.enable) {
      dest_scalar_data->flags |= SDE_DRM_DESTSCALER_ENABLE;
    }
    if (scale->scaler_v2.de.enable) {
      dest_scalar_data->flags |= SDE_DRM_DESTSCALER_ENHANCER_UPDATE;
    }
    if (dest_scale_info->scale_update) {
      dest_scalar_data->flags |= SDE_DRM_DESTSCALER_SCALE_UPDATE;
    }
    if (hw_panel_info_.partial_update) {
      dest_scalar_data->flags |= SDE_DRM_DESTSCALER_PU_ENABLE;
    }
    dest_scalar_data->index = i;
    dest_scalar_data->lm_width = dest_scale_info->mixer_width;
    dest_scalar_data->lm_height = dest_scale_info->mixer_height;
    dest_scalar_data->scaler_cfg = reinterpret_cast<uint64_t>(&scale->scaler_v2);
#ifndef TARGET_INCLUDES_NEO
    switch (dest_scale_info->mixer_merge_mode) {
      case kDestScalerSinglePipe:
        dest_scalar_data->merge_mode = DEST_SCALER_SINGLE_PIPE;
        break;
      case kDestScalerDualPipe:
        dest_scalar_data->merge_mode = DEST_SCALER_DUAL_PIPE;
        break;
      case kDestScalerQuadPipe:
        dest_scalar_data->merge_mode = DEST_SCALER_QUAD_PIPE;
        break;
      default:
        DLOGI("Invalid destination scaler merge mode");
        break;
    }
#endif

    if (std::memcmp(&dest_scalar_cache_[i].scalar_data, scale, sizeof(SDEScaler)) ||
        dest_scalar_cache_[i].flags != dest_scalar_data->flags) {
      needs_ds_update_ = true;
    }
  }

  if (needs_ds_update_) {
    sde_dest_scalar_data_.num_dest_scaler = UINT32(dest_scale_info_map.size());
    drm_atomic_intf_->Perform(DRMOps::CRTC_SET_DEST_SCALER_CONFIG, token_.crtc_id,
                              reinterpret_cast<uint64_t>(&sde_dest_scalar_data_));
  }
}

#ifndef TARGET_INCLUDES_NEO
void HWPeripheralDRM::SetAIScalerData(const AIScalerInfoMap ai_scale_info_map) {
  if (!ai_scaler_blocks_used_) {
    return;
  }

  for (uint32_t i = 0; i < ai_scaler_blocks_used_; i++) {
    auto it = ai_scale_info_map.find(i);

    if (it == ai_scale_info_map.end()) {
      return;
    }

    HWAIScalerInfo *ai_scale_info = it->second;
    struct drm_msm_ai_scaler *ai_scaler_cfg = &sde_ai_scaler_cfg_;

    // Update UAPI structure for AI Scaler config
    ai_scaler_cfg->config = ai_scale_info->ai_scale_data.config;
    ai_scaler_cfg->src_w = ai_scale_info->ai_scale_data.src_w;
    ai_scaler_cfg->src_h = ai_scale_info->ai_scale_data.src_h;
    ai_scaler_cfg->dst_w = ai_scale_info->ai_scale_data.dst_w;
    ai_scaler_cfg->dst_h = ai_scale_info->ai_scale_data.dst_h;
    if (ai_scale_info->ai_scale_data.is_param_valid) {
      memcpy(ai_scaler_cfg->param, ai_scale_info->ai_scale_data.param,
             AIQE_AI_SCALER_PARAM_LEN * sizeof(ai_scaler_cfg->param[0]));
    }

    if (ai_scaler_cache_[i].scaler_data.config != sde_ai_scaler_cfg_.config) {
      needs_ai_scaler_update_ = true;
    }
  }

  // Set Panel Feature for AI Scaler Config
  if (needs_ai_scaler_update_) {
    PanelFeaturePropertyInfo payload{};
    int rc;
    payload.prop_id = kPanelFeatureAIScalerCfg;

    if (sde_ai_scaler_cfg_.config) {
      payload.prop_ptr = reinterpret_cast<uint64_t>(&sde_ai_scaler_cfg_);
    } else {
      // Disable AI Scaler case
      payload.prop_ptr = reinterpret_cast<uint64_t>(nullptr);
    }
    payload.prop_size = sizeof(sde_ai_scaler_cfg_);
    payload.version = 1;

    rc = SetPanelFeature(payload);
    if (rc) {
      DLOGE("failed to set kPanelFeatureAIScalerCfg rc %d", rc);
    }
  }
}
#endif

void HWPeripheralDRM::CacheDestScalarData() {
  if ((dest_scaler_blocks_used_ > 0) && needs_ds_update_) {
    // Cache the destination scalar data during commit
    for (uint32_t i = 0; i < sde_dest_scalar_data_.num_dest_scaler; i++) {
      dest_scalar_cache_[i].flags = sde_dest_scalar_data_.ds_cfg[i].flags;
      dest_scalar_cache_[i].scalar_data = scalar_data_[i];
    }
    needs_ds_update_ = false;
  }
#ifndef TARGET_INCLUDES_NEO
  if ((ai_scaler_blocks_used_ > 0) && needs_ai_scaler_update_) {
    // Cache the AI Scaler data during commit
    for (uint32_t i = 0; i < ai_scaler_cache_.size(); i++) {
      ai_scaler_cache_[i].scaler_data = sde_ai_scaler_cfg_;
    }
    needs_ai_scaler_update_ = false;
  }
#endif
}

void HWPeripheralDRM::SetSelfRefreshState() {
  if (self_refresh_state_ != kSelfRefreshNone) {
    if (self_refresh_state_ == kSelfRefreshReadAlloc) {
      drm_atomic_intf_->Perform(sde_drm::DRMOps::CRTC_SET_CACHE_STATE, token_.crtc_id,
                                sde_drm::DRMCacheState::ENABLED);
    } else if (self_refresh_state_ == kSelfRefreshWriteAlloc) {
      drm_atomic_intf_->Perform(sde_drm::DRMOps::CONNECTOR_SET_CACHE_STATE,
                                cwb_config_[core_id_].token.conn_id, sde_drm::DRMCacheWBState::ENABLED);
    } else if (self_refresh_state_ == kSelfRefreshDisableReadAlloc) {
      drm_atomic_intf_->Perform(sde_drm::DRMOps::CRTC_SET_CACHE_STATE, token_.crtc_id,
                                sde_drm::DRMCacheState::DISABLED);
    }
  }
}

DisplayError HWPeripheralDRM::Flush(HWLayersInfo *hw_layers_info) {
  DisplayError err = HWDeviceDRM::Flush(hw_layers_info);
  if (err != kErrorNone) {
    return err;
  }

  ResetDestScalarCache();
  return kErrorNone;
}

DisplayError HWPeripheralDRM::SetDppsFeature(void *payload, size_t size) {
  uint32_t obj_id = 0, object_type = 0, feature_id = 0;
  uint64_t value = 0;

  if (size != sizeof(DppsFeaturePayload)) {
    DLOGE("invalid payload size %zu, expected %zu", size, sizeof(DppsFeaturePayload));
    return kErrorParameters;
  }

  DppsFeaturePayload *feature_payload = reinterpret_cast<DppsFeaturePayload *>(payload);
  object_type = feature_payload->object_type;
  feature_id = feature_payload->feature_id;
  value = feature_payload->value;

  if (feature_id == sde_drm::kFeatureAd4Roi) {
    if (feature_payload->value) {
      DisplayDppsAd4RoiCfg *params = reinterpret_cast<DisplayDppsAd4RoiCfg *>
                                                      (feature_payload->value);
      if (!params) {
        DLOGE("invalid playload value %" PRIu64, feature_payload->value);
        return kErrorNotSupported;
      }

      ad4_roi_cfg_.h_x = params->h_start;
      ad4_roi_cfg_.h_y = params->h_end;
      ad4_roi_cfg_.v_x = params->v_start;
      ad4_roi_cfg_.v_y = params->v_end;
      ad4_roi_cfg_.factor_in = params->factor_in;
      ad4_roi_cfg_.factor_out = params->factor_out;

      value = (uint64_t)&ad4_roi_cfg_;
    }
  }

  if (feature_id == sde_drm::kFeatureLtmHistCtrl)
    ltm_hist_en_ = value;

  if (feature_id == sde_drm::kFeatureAbaHistCtrl)
    aba_hist_en_ = value;

  if (object_type == DRM_MODE_OBJECT_CRTC) {
    obj_id = token_.crtc_id;
  } else if (object_type == DRM_MODE_OBJECT_CONNECTOR) {
    obj_id = token_.conn_id;
  } else {
    DLOGE("invalid object type 0x%x", object_type);
    return kErrorUndefined;
  }

  drm_atomic_intf_->Perform(DRMOps::DPPS_CACHE_FEATURE, obj_id, feature_id, value);
  return kErrorNone;
}

DisplayError HWPeripheralDRM::GetDppsFeatureInfo(void *payload, size_t size) {
  if (size != sizeof(DRMDppsFeatureInfo)) {
    DLOGE("invalid payload size %zu, expected %zu", size, sizeof(DRMDppsFeatureInfo));
    return kErrorParameters;
  }
  DRMDppsFeatureInfo *feature_info = reinterpret_cast<DRMDppsFeatureInfo *>(payload);
  feature_info->obj_id = token_.crtc_id;
  drm_mgr_intf_->GetDppsFeatureInfo(feature_info);
  return kErrorNone;
}

DisplayError HWPeripheralDRM::HandleSecureEvent(SecureEvent secure_event,
                                                const HWQosData &qos_data) {
  switch (secure_event) {
    case kTUITransitionPrepare:
    case kTUITransitionUnPrepare:
      if (tui_state_ == kTUIStateNone) {
        tui_state_ = kTUIStateInProgress;
      }
      break;
    case kTUITransitionStart: {
      if (tui_state_ == kTUIStateNone) {
        tui_state_ = kTUIStateStart;
      }
      InvalidateAdfr("tui_start");
      ControlIdlePowerCollapse(false /* enable */, false /* synchronous */);
      if (hw_panel_info_.mode != kModeCommand && !hw_panel_info_.vhm_support) {
        SetQOSData(qos_data);
        SetVMReqState();
        SetIdlePCState();
        DisplayError err = Flush(NULL);
        if (err != kErrorNone) {
          return err;
        }
        SetTUIState();
      }
    }
    break;

    case kTUITransitionEnd: {
      if (tui_state_ == kTUIStateInProgress) {
        tui_state_ = kTUIStateEnd;
      } else {
        tui_state_ = kTUIStateNone;
      }
      InvalidateAdfr("tui_end");
      ResetPropertyCache();
      ControlIdlePowerCollapse(true /* enable */, false /* synchronous */);
      if ((hw_panel_info_.mode != kModeCommand && !hw_panel_info_.vhm_support) ||
          pending_power_state_ == kPowerStateOff) {
        SetQOSData(qos_data);
        SetVMReqState();
        SetIdlePCState();
        DisplayError err = Flush(NULL);
        if (err != kErrorNone) {
          return err;
        }
        SetTUIState();
      }
    }
    break;

    case kSecureDisplayStart: {
      secure_display_active_ = true;
      if (hw_panel_info_.mode != kModeCommand) {
        DisplayError err = Flush(NULL);
        if (err != kErrorNone) {
          return err;
        }
      }
    }
    break;

    case kSecureDisplayEnd: {
      if (hw_panel_info_.mode != kModeCommand) {
        DisplayError err = Flush(NULL);
        if (err != kErrorNone) {
          return err;
        }
      }
      secure_display_active_ = false;
      synchronous_commit_ = true;
    }
    break;

    default:
      DLOGE("Invalid secure event %d", secure_event);
      return kErrorNotSupported;
  }

  return kErrorNone;
}

DisplayError HWPeripheralDRM::ControlIdlePowerCollapse(bool enable, bool synchronous) {
  if (enable == idle_pc_enabled_) {
    return kErrorNone;
  }
  idle_pc_state_ = enable ? sde_drm::DRMIdlePCState::ENABLE : sde_drm::DRMIdlePCState::DISABLE;
  idle_pc_enabled_ = enable;
  return kErrorNone;
}

DisplayError HWPeripheralDRM::PowerOn(const HWQosData &qos_data, SyncPoints *sync_points) {
  DTRACE_SCOPED();
  if (tui_state_ != kTUIStateNone || pending_cwb_teardown_) {
    DLOGI("Request deferred TUI state %d pending cwb teardown %d", tui_state_,
          pending_cwb_teardown_);
    pending_power_state_ = kPowerStateOn;
    return kErrorDeferred;
  }

  if (!drm_atomic_intf_) {
    DLOGE("DRM Atomic Interface is null!");
    return kErrorUndefined;
  }

  if (first_cycle_ || tui_state_ != kTUIStateNone) {
    DLOGI("Request deferred TUI state %d", tui_state_);
    pending_power_state_ = kPowerStateOn;
    return kErrorDeferred;
  }
  SetVMReqState();

  if (switch_mode_valid_ && doze_poms_switch_done_ && (current_mode_index_ == cmd_mode_index_)) {
    HWDeviceDRM::SetDisplayMode(kModeVideo);
    hw_panel_info_.bitclk_rates = bitclk_rates_;
    doze_poms_switch_done_ = false;
  }

  if (!idle_pc_enabled_) {
    drm_atomic_intf_->Perform(sde_drm::DRMOps::CRTC_SET_IDLE_PC_STATE, token_.crtc_id,
                              sde_drm::DRMIdlePCState::ENABLE);
  }

  if (sde_dest_scalar_data_.num_dest_scaler) {
    for (uint32_t i = 0; i < dest_scaler_blocks_used_; i++) {
      sde_drm_dest_scaler_cfg *dest_scalar_data = &sde_dest_scalar_data_.ds_cfg[i];
      if (dest_scalar_data->flags & SDE_DRM_DESTSCALER_ENABLE) {
        dest_scalar_data->flags |= SDE_DRM_DESTSCALER_SCALE_UPDATE;
      }
    }
    drm_atomic_intf_->Perform(DRMOps::CRTC_SET_DEST_SCALER_CONFIG, token_.crtc_id,
                              reinterpret_cast<uint64_t>(&sde_dest_scalar_data_));
    needs_ds_update_ = true;
  }
#ifndef TARGET_INCLUDES_NEO
  if (ai_scaler_blocks_used_ && sde_ai_scaler_cfg_.config) {
    PanelFeaturePropertyInfo payload{};
    int rc;
    payload.prop_id = kPanelFeatureAIScalerCfg;
    payload.prop_ptr = reinterpret_cast<uint64_t>(&sde_ai_scaler_cfg_);
    payload.prop_size = sizeof(sde_ai_scaler_cfg_);

    rc = SetPanelFeature(payload);
    if (rc) {
      DLOGE("failed to set kPanelFeatureAIScalerCfg rc %d", rc);
    }
    needs_ai_scaler_update_ = true;
  }
#endif

  DisplayError err = HWDeviceDRM::PowerOn(qos_data, sync_points);
  if (err != kErrorNone) {
    return err;
  }
  idle_pc_state_ = sde_drm::DRMIdlePCState::NONE;
  idle_pc_enabled_ = true;
  pending_poms_switch_ = false;
  active_ = true;
  SetTUIState();

  CacheDestScalarData();

  return kErrorNone;
}

DisplayError HWPeripheralDRM::PowerOff(bool teardown, SyncPoints *sync_points) {
  DTRACE_SCOPED();
  if ((tui_state_ != kTUIStateNone && tui_state_ != kTUIStateEnd) || pending_cwb_teardown_) {
    DLOGI("Request deferred TUI state %d pending cwb teardown %d", tui_state_,
          pending_cwb_teardown_);
    pending_power_state_ = kPowerStateOff;
    return kErrorDeferred;
  }
  if (!first_cycle_) {
    drm_mgr_intf_->MarkPanelFeatureForNullCommit(token_,
                                           panel_feature_property_map_[kPanelFeatureDemuraInitCfg]);
    drm_mgr_intf_->MarkPanelFeatureForNullCommit(token_,
                                                 panel_feature_property_map_[kPanelFeatureABCCfg]);
  }
  SetVMReqState();
  DisplayError err = kErrorNone;
  if (secure_display_active_) {
    err = Flush(NULL);
    if (err != kErrorNone) {
      return err;
    }
  }

  // QSync mode needs to be reset on device suspend and re-enabled on resume.
  drm_atomic_intf_->Perform(DRMOps::CONNECTOR_SET_QSYNC_MODE, token_.conn_id,
                            sde_drm::DRMQsyncMode::NONE);
  ConfigureLoopbackCAC(false /* cac enabled */);

  err = HWDeviceDRM::PowerOff(teardown, sync_points);
  if (err != kErrorNone) {
    return err;
  }

  pending_poms_switch_ = false;
  active_ = false;
  SetTUIState();

  return kErrorNone;
}

DisplayError HWPeripheralDRM::Doze(const HWQosData &qos_data, SyncPoints *sync_points) {
  DTRACE_SCOPED();
  SetVMReqState();

  if (!first_cycle_ && switch_mode_valid_ && !doze_poms_switch_done_ &&
    (current_mode_index_ == video_mode_index_)) {
    if (active_) {
      HWDeviceDRM::SetDisplayMode(kModeCommand);
      hw_panel_info_.bitclk_rates = bitclk_rates_;
      doze_poms_switch_done_ = true;
    } else {
      pending_poms_switch_ = true;
    }
  }
  DisplayError err = HWDeviceDRM::Doze(qos_data, sync_points);
  if (err != kErrorNone) {
    return err;
  }

  active_ = true;

  SetTUIState();
  return kErrorNone;
}

DisplayError HWPeripheralDRM::DozeSuspend(const HWQosData &qos_data, SyncPoints *sync_points) {
  SetVMReqState();

  if (switch_mode_valid_ && !doze_poms_switch_done_ &&
    (current_mode_index_ == video_mode_index_)) {
    HWDeviceDRM::SetDisplayMode(kModeCommand);
    hw_panel_info_.bitclk_rates = bitclk_rates_;
    doze_poms_switch_done_ = true;
  }

  DisplayError err = HWDeviceDRM::DozeSuspend(qos_data, sync_points);
  if (err != kErrorNone) {
    return err;
  }

  pending_poms_switch_ = false;
  active_ = true;

  SetTUIState();
  return kErrorNone;
}

DisplayError HWPeripheralDRM::SetDisplayAttributes(uint32_t index) {
  if (doze_poms_switch_done_ || pending_poms_switch_ || bit_clk_rate_) {
    DLOGW("Bailing. Pending operations: doze_poms_switch_done_=%d, pending_poms_switch_=%d,"
     "bit_clk_rate_=%lu", doze_poms_switch_done_, pending_poms_switch_, bit_clk_rate_);
    return kErrorDeferred;
  }

  HWDeviceDRM::SetDisplayAttributes(index);
  // update bit clk rates.
  hw_panel_info_.bitclk_rates = bitclk_rates_;

  return kErrorNone;
}

DisplayError HWPeripheralDRM::SetDisplayDppsAdROI(void *payload) {
  DisplayError err = kErrorNone;
  struct sde_drm::DppsFeaturePayload feature_payload = {};

  if (!payload) {
    DLOGE("Invalid payload parameter");
    return kErrorParameters;
  }

  feature_payload.object_type = DRM_MODE_OBJECT_CRTC;
  feature_payload.feature_id = sde_drm::kFeatureAd4Roi;
  feature_payload.value = (uint64_t)(payload);

  err = SetDppsFeature(&feature_payload, sizeof(feature_payload));
  if (err != kErrorNone) {
    DLOGE("Faid to SetDppsFeature feature_id = %d, err = %d",
           sde_drm::kFeatureAd4Roi, err);
  }

  return err;
}

DisplayError HWPeripheralDRM::SetFrameTrigger(FrameTriggerMode mode) {
  sde_drm::DRMFrameTriggerMode drm_mode = sde_drm::DRMFrameTriggerMode::FRAME_DONE_WAIT_DEFAULT;
  switch (mode) {
  case kFrameTriggerDefault:
    drm_mode = sde_drm::DRMFrameTriggerMode::FRAME_DONE_WAIT_DEFAULT;
    break;
  case kFrameTriggerSerialize:
    drm_mode = sde_drm::DRMFrameTriggerMode::FRAME_DONE_WAIT_SERIALIZE;
    break;
  case kFrameTriggerPostedStart:
    drm_mode = sde_drm::DRMFrameTriggerMode::FRAME_DONE_WAIT_POSTED_START;
    break;
  default:
    DLOGE("Invalid frame trigger mode %d", (int32_t)mode);
    return kErrorParameters;
  }

  int ret = drm_atomic_intf_->Perform(DRMOps::CONNECTOR_SET_FRAME_TRIGGER,
                                      token_.conn_id, drm_mode);
  if (ret) {
    DLOGE("Failed to perform CONNECTOR_SET_FRAME_TRIGGER, drm_mode %d, ret %d", drm_mode, ret);
    return kErrorUndefined;
  }
  return kErrorNone;
}

DisplayError HWPeripheralDRM::SetPanelBrightness(int level) {
  DTRACE_SCOPED();
  if (pending_power_state_ != kPowerStateNone) {
    DLOGI("Power state %d pending!! Skip for now", pending_power_state_);
    return kErrorDeferred;
  }

#ifdef TRUSTED_VM
  if (first_cycle_) {
    DLOGI("First cycle is not done yet!! Skip for now");
    return kErrorDeferred;
  }
#endif

  if (!active_) {
    return kErrorNone;
  }

  if (enable_brightness_drm_prop_) {
    // set brightness through drm property
    cached_brightness_level_ = level;
    // The DRM property only caches the level here; the brightness takes
    // effect in the atomic commit that carries it, so the brightness
    // snapshot is updated from OnBrightnessCommitResult() on a successful
    // commit, never from this cache write.
    desired_brightness_level_ = level;
    pending_brightness_level_ = level;
    pending_brightness_queued_ = true;
    return kErrorNone;
  }

  // set brightness through sysfs node
  char buffer[kMaxSysfsCommandLength] = {0};

  if (brightness_base_path_.empty()) {
    return kErrorHardware;
  }

  std::string brightness_node(brightness_base_path_ + "brightness");
  int fd = Sys::open_(brightness_node.c_str(), O_RDWR);
  if (fd < 0) {
    if (connector_info_.backlight_type != "dcs") {
      DLOGW("Failed to open node = %s, error = %s ", brightness_node.c_str(),
          strerror(errno));
      return kErrorFileDescriptor;
    } else {
    DLOGE("Failed to open node = %s, error = %s ", brightness_node.c_str(),
          strerror(errno));
    return kErrorFileDescriptor;
    }
  }

  int32_t bytes = snprintf(buffer, kMaxSysfsCommandLength, "%d\n", level);
  ssize_t ret = Sys::pwrite_(fd, buffer, static_cast<size_t>(bytes), 0);
  if (ret <= 0) {
    DLOGE("Failed to write to node = %s, error = %s ", brightness_node.c_str(),
          strerror(errno));
    Sys::close_(fd);
    return kErrorHardware;
  }

  Sys::close_(fd);

  // sysfs: pwrite success is the point the level actually takes effect.
  desired_brightness_level_ = level;
  applied_brightness_level_ = level;
  brightness_commit_failed_ = false;
  UpdateBrightnessSnapshot(level);
  SampleOplusHbmState(NowMs());
  return kErrorNone;
}

DisplayError HWPeripheralDRM::GetPanelBrightness(int *level) {
  DTRACE_SCOPED();
  char value[kMaxStringLength] = {0};

  if (!level) {
    DLOGE("Invalid input, null pointer.");
    return kErrorParameters;
  }

  if (enable_brightness_drm_prop_) {
    *level = current_brightness_;
    return kErrorNone;
  }

  if (brightness_base_path_.empty()) {
    return kErrorHardware;
  }

  std::string brightness_node(brightness_base_path_ + "brightness");
  int fd = Sys::open_(brightness_node.c_str(), O_RDWR);
  if (fd < 0) {
    if (connector_info_.backlight_type != "dcs") {
      DLOGW("Failed to open brightness node = %s, error = %s", brightness_node.c_str(),
             strerror(errno));
      return kErrorFileDescriptor;
    } else {
    DLOGE("Failed to open brightness node = %s, error = %s", brightness_node.c_str(),
           strerror(errno));
    return kErrorFileDescriptor;
    }
  }

  if (Sys::pread_(fd, value, sizeof(value), 0) > 0) {
    *level = atoi(value);
  } else {
    DLOGE("Failed to read panel brightness");
    Sys::close_(fd);
    return kErrorHardware;
  }

  Sys::close_(fd);

  return kErrorNone;
}

void HWPeripheralDRM::GetHWPanelMaxBrightness() {
  DTRACE_SCOPED();
  char value[kMaxStringLength] = {0};
  hw_panel_info_.panel_max_brightness = 255.0f;
  // The 255.0f above is only a legacy default for the other consumers. P3
  // must not normalize with it: it is valid only after a successful sysfs
  // read of a sane value.
  panel_max_brightness_valid_ = false;

  // Panel nodes, driver connector creation, and DSI probing all occur in sync, for each DSI. This
  // means that the connector_type_id - 1 will reflect the same # as the panel # for panel node.
  char s[kMaxStringLength] = {};
  snprintf(s, sizeof(s), "/sys/class/backlight/panel%d-backlight/",
           static_cast<int>(connector_info_.type_id - 1));
  brightness_base_path_.assign(s);

  std::string brightness_node(brightness_base_path_ + "max_brightness");
  int fd = Sys::open_(brightness_node.c_str(), O_RDONLY);
  if (fd < 0) {
    if (connector_info_.backlight_type != "dcs") {
    DLOGW("Failed to open max brightness node = %s, error = %s", brightness_node.c_str(),
          strerror(errno));
    return;
  } else {
    DLOGE("Failed to open max brightness node = %s, error = %s", brightness_node.c_str(),
          strerror(errno));
    return;
    }
  }

  if (Sys::pread_(fd, value, sizeof(value), 0) > 0) {
    const float max = static_cast<float>(atof(value));
    hw_panel_info_.panel_max_brightness = max;
    panel_max_brightness_valid_ = std::isfinite(max) && max > 0.0f;
    DLOGI_IF(kTagDriverConfig, "Max brightness = %f (valid=%d)", hw_panel_info_.panel_max_brightness,
             panel_max_brightness_valid_);
  } else {
    DLOGE("Failed to read max brightness. error = %s", strerror(errno));
  }

  Sys::close_(fd);
  return;
}

DisplayError HWPeripheralDRM::SetBLScale(uint32_t level) {
  int ret = drm_atomic_intf_->Perform(DRMOps::DPPS_CACHE_FEATURE,
              token_.conn_id, sde_drm::kFeatureSvBlScale, level);
  if (ret) {
    DLOGE("Failed to set backlight scale level %d, ret %d", level, ret);
    return kErrorUndefined;
  }
  return kErrorNone;
}

DisplayError HWPeripheralDRM::GetPanelBrightnessBasePath(std::string *base_path) const {
  if (!base_path) {
    DLOGE("Invalid base_path is null pointer");
    return kErrorParameters;
  }

  if (brightness_base_path_.empty()) {
    DLOGE("brightness_base_path_ is empty");
    return kErrorHardware;
  }

  *base_path = brightness_base_path_;
  return kErrorNone;
}

DisplayError HWPeripheralDRM::EnableSelfRefresh(SelfRefreshState self_refresh_state) {
  if (self_refresh_state != kSelfRefreshNone) {
    self_refresh_state_ = self_refresh_state;
  }
  return kErrorNone;
}

void HWPeripheralDRM::ResetPropertyCache() {
  drm_atomic_intf_->Perform(sde_drm::DRMOps::PLANES_RESET_CACHE, token_.crtc_id);
  drm_atomic_intf_->Perform(sde_drm::DRMOps::CRTC_RESET_CACHE, token_.crtc_id);
}

void HWPeripheralDRM::CreatePanelFeaturePropertyMap() {
  panel_feature_property_map_.clear();
  panel_feature_property_map_[kPanelFeatureSPRInitCfg] = sde_drm::kDRMPanelFeatureSPRInit;
  panel_feature_property_map_[kPanelFeatureSPRPackType] = sde_drm::kDRMPanelFeatureSPRPackType;
  panel_feature_property_map_[kPanelFeatureSPRPackTypeMode] =
      sde_drm::kDRMPanelFeatureSPRPackTypeMode;
  panel_feature_property_map_[kPanelFeatureDemuraInitCfg] = sde_drm::kDRMPanelFeatureDemuraInit;
  panel_feature_property_map_[kPanelFeatureDsppIndex] = sde_drm::kDRMPanelFeatureDsppIndex;
  panel_feature_property_map_[kPanelFeatureDsppSPRInfo] = sde_drm::kDRMPanelFeatureDsppSPRInfo;
  panel_feature_property_map_[kPanelFeatureDsppRCInfo] = sde_drm::kDRMPanelFeatureDsppRCInfo;
  panel_feature_property_map_[kPanelFeatureDsppDemuraInfo] =
    sde_drm::kDRMPanelFeatureDsppDemuraInfo;
  panel_feature_property_map_[kPanelFeatureRCInitCfg] = sde_drm::kDRMPanelFeatureRCInit;
  panel_feature_property_map_[kPanelFeatureDemuraPanelId] = sde_drm::kDRMPanelFeaturePanelId;
  panel_feature_property_map_[kPanelFeatureSPRUDCCfg] = sde_drm::kDRMPanelFeatureSPRUDC;
  panel_feature_property_map_[kPanelFeatureDemuraCfg0Param2] =
      sde_drm::kDRMPanelFeatureDemuraCfg0Param2;
  panel_feature_property_map_[kPanelFeatureAiqeSsrcConfig] =
      sde_drm::kDRMPanelFeatureAiqeSSRCConfig;
  panel_feature_property_map_[kPanelFeatureAiqeSsrcData] = sde_drm::kDRMPanelFeatureAiqeSSRCData;
  panel_feature_property_map_[kPanelFeatureAIScalerCfg] = sde_drm::kDRMPanelFeatureAIScalerCfg;
  panel_feature_property_map_[kPanelFeatureAiqeMdnie] = sde_drm::kDRMPanelFeatureAiqeMdnie;
  panel_feature_property_map_[kPanelFeatureAiqeMdnieArt] = sde_drm::kDRMPanelFeatureAiqeMdnieArt;
  panel_feature_property_map_[kPanelFeatureAiqeMdnieIPC] = sde_drm::kDRMPanelFeatureAiqeMdnieIPC;
  panel_feature_property_map_[kPanelFeatureAiqeCopr] = sde_drm::kDRMPanelFeatureAiqeCopr;
  panel_feature_property_map_[kPanelFeatureABCCfg] = sde_drm::kDRMPanelFeatureABC;
  panel_feature_property_map_[kPanelFeatureDemuraBacklight] =
      sde_drm::kDRMPanelFeatureDemuraBacklight;
}

int HWPeripheralDRM::GetPanelFeature(PanelFeaturePropertyInfo *feature_info) {
  int ret = 0;
  DRMPanelFeatureInfo drm_feature = {};

  if (!feature_info) {
    DLOGE("Invalid object pointer of PanelFeaturePropertyInfo");
    return -EINVAL;
  }

  auto it = panel_feature_property_map_.find(feature_info->prop_id);
  if (it ==  panel_feature_property_map_.end()) {
    DLOGE("Failed to find prop-map entry for id %d", feature_info->prop_id);
    return -EINVAL;
  }

  drm_feature.prop_id = panel_feature_property_map_[feature_info->prop_id];
  drm_feature.prop_ptr = feature_info->prop_ptr;
  drm_feature.prop_size = feature_info->prop_size;

  switch (feature_info->prop_id) {
    case kPanelFeatureSPRInitCfg:
    case kPanelFeatureDemuraInitCfg:
    case kPanelFeatureDsppIndex:
    case kPanelFeatureDsppSPRInfo:
    case kPanelFeatureDsppDemuraInfo:
    case kPanelFeatureDsppRCInfo:
    case kPanelFeatureRCInitCfg:
    case kPanelFeatureSPRUDCCfg:
    case kPanelFeatureDemuraCfg0Param2:
    case kPanelFeatureAiqeSsrcConfig:
    case kPanelFeatureAiqeSsrcData:
    case kPanelFeatureAiqeMdnie:
    case kPanelFeatureAiqeMdnieArt:
    case kPanelFeatureAiqeMdnieIPC:
    case kPanelFeatureAiqeCopr:
    case kPanelFeatureABCCfg:
    case kPanelFeatureDemuraBacklight:
      drm_feature.obj_type = DRM_MODE_OBJECT_CRTC;
      drm_feature.obj_id = token_.crtc_id;
      break;
    case kPanelFeatureSPRPackType:
    case kPanelFeatureSPRPackTypeMode:
    case kPanelFeatureDemuraPanelId:
      drm_feature.obj_type = DRM_MODE_OBJECT_CONNECTOR;
      drm_feature.obj_id =  token_.conn_id;
      break;
    default:
      DLOGE("obj id population for property %d not implemented", feature_info->prop_id);
      return -EINVAL;
  }

  drm_mgr_intf_->GetPanelFeature(&drm_feature);

  feature_info->version = drm_feature.version;
  feature_info->prop_size = drm_feature.prop_size;

  return ret;
}

int HWPeripheralDRM::SetPanelFeature(const PanelFeaturePropertyInfo &feature_info) {
  int ret = 0;
  DRMPanelFeatureInfo drm_feature = {};
  drm_feature.prop_id = panel_feature_property_map_[feature_info.prop_id];
  drm_feature.prop_ptr = feature_info.prop_ptr;
  drm_feature.version = feature_info.version;
  drm_feature.prop_size = feature_info.prop_size;

  switch (feature_info.prop_id) {
    case kPanelFeatureSPRInitCfg:
    case kPanelFeatureRCInitCfg:
    case kPanelFeatureDemuraInitCfg:
    case kPanelFeatureSPRUDCCfg:
    case kPanelFeatureDemuraCfg0Param2:
    case kPanelFeatureAiqeSsrcConfig:
    case kPanelFeatureAiqeSsrcData:
    case kPanelFeatureAIScalerCfg:
    case kPanelFeatureAiqeMdnie:
    case kPanelFeatureAiqeMdnieArt:
    case kPanelFeatureAiqeMdnieIPC:
    case kPanelFeatureAiqeCopr:
    case kPanelFeatureABCCfg:
    case kPanelFeatureDemuraBacklight:
      drm_feature.obj_type = DRM_MODE_OBJECT_CRTC;
      drm_feature.obj_id = token_.crtc_id;
      break;
    case kPanelFeatureSPRPackType:
    case kPanelFeatureSPRPackTypeMode:
      drm_feature.obj_type = DRM_MODE_OBJECT_CONNECTOR;
      drm_feature.obj_id =  token_.conn_id;
      break;
    default:
      DLOGE("Set Panel feature property %d not implemented", feature_info.prop_id);
      return -EINVAL;
  }

  DLOGI("Set Panel feature property %d", feature_info.prop_id);
  drm_mgr_intf_->SetPanelFeature(drm_feature);

  return ret;
}

void HWPeripheralDRM::SetVMReqState() {
  if (tui_state_ == kTUIStateStart) {
    drm_atomic_intf_->Perform(sde_drm::DRMOps::CRTC_SET_VM_REQ_STATE, token_.crtc_id,
                              sde_drm::DRMVMRequestState::RELEASE);
    DLOGI("Release resources to SVM");
    if (ltm_hist_en_)
      drm_atomic_intf_->Perform(sde_drm::DRMOps::DPPS_CACHE_FEATURE, token_.crtc_id,
                                sde_drm::kFeatureLtmHistCtrl, 0);
    if (aba_hist_en_)
      drm_atomic_intf_->Perform(sde_drm::DRMOps::DPPS_CACHE_FEATURE, token_.crtc_id,
                                sde_drm::kFeatureAbaHistCtrl, 0);
  } else if (tui_state_ == kTUIStateEnd) {
    drm_atomic_intf_->Perform(sde_drm::DRMOps::CRTC_SET_VM_REQ_STATE, token_.crtc_id,
                              sde_drm::DRMVMRequestState::ACQUIRE);
    DLOGI("Acquire resources from SVM");
    if (ltm_hist_en_)
      drm_atomic_intf_->Perform(sde_drm::DRMOps::DPPS_CACHE_FEATURE, token_.crtc_id,
                                sde_drm::kFeatureLtmHistCtrl, 1);
    if (aba_hist_en_)
      drm_atomic_intf_->Perform(sde_drm::DRMOps::DPPS_CACHE_FEATURE, token_.crtc_id,
                                sde_drm::kFeatureAbaHistCtrl, 1);
  } else if (tui_state_ == kTUIStateNone) {
    drm_atomic_intf_->Perform(sde_drm::DRMOps::CRTC_SET_VM_REQ_STATE, token_.crtc_id,
                              sde_drm::DRMVMRequestState::NONE);
  }
}

DisplayError HWPeripheralDRM::SetAlternateDisplayConfig(uint32_t *alt_config) {
  uint32_t curr_mode_flag = 0;
  sde_drm::DRMModeInfo current_mode = connector_info_.modes[current_mode_index_];
  sde_drm::DRMSubModeInfo sub_mode = current_mode.sub_modes[current_mode.curr_submode_index];
  uint32_t curr_compression = current_mode.curr_compression_mode;

  if (current_mode.cur_panel_mode & DRM_MODE_FLAG_CMD_MODE_PANEL) {
    curr_mode_flag = DRM_MODE_FLAG_CMD_MODE_PANEL;
  } else if (current_mode.cur_panel_mode & DRM_MODE_FLAG_VID_MODE_PANEL) {
    curr_mode_flag = DRM_MODE_FLAG_VID_MODE_PANEL;
  }

  // First try to perform compression mode switch within same mode
  for (uint32_t submode_idx = 0; submode_idx < current_mode.sub_modes.size(); submode_idx++) {
    if ((curr_compression != current_mode.sub_modes[submode_idx].panel_compression_mode)) {
      connector_info_.modes[current_mode_index_].curr_submode_index = submode_idx;
      connector_info_.modes[current_mode_index_].curr_compression_mode =
              current_mode.sub_modes[submode_idx].panel_compression_mode;
      SetTopology(connector_info_.modes[current_mode_index_].sub_modes[submode_idx].topology,
                  &display_attributes_[current_mode_index_].topology);
      SetDisplaySwitchMode(current_mode_index_);
      panel_compression_changed_ = current_mode.sub_modes[submode_idx].panel_compression_mode;
      *alt_config = current_mode_index_;
      return kErrorNone;
    }
  }

  // If there is no compression switch possible within current mode, try with other modes
  for (uint32_t mode_index = 0; mode_index < connector_info_.modes.size(); mode_index++) {
    if ((current_mode.mode.vrefresh == connector_info_.modes[mode_index].mode.vrefresh) &&
        (curr_mode_flag & connector_info_.modes[mode_index].cur_panel_mode)) {
      for (uint32_t submode_idx = 0; submode_idx <
           connector_info_.modes[mode_index].sub_modes.size(); submode_idx++) {
        if ((curr_compression !=
             connector_info_.modes[mode_index].sub_modes[submode_idx].panel_compression_mode)) {
          connector_info_.modes[mode_index].curr_submode_index = submode_idx;
          SetTopology(connector_info_.modes[mode_index].sub_modes[submode_idx].topology,
                      &display_attributes_[mode_index].topology);
          connector_info_.modes[mode_index].curr_compression_mode =
                connector_info_.modes[mode_index].sub_modes[submode_idx].panel_compression_mode;
          SetDisplayAttributes(mode_index);
          panel_compression_changed_ = connector_info_.modes[mode_index].curr_compression_mode;
          *alt_config = mode_index;
          return kErrorNone;
        }
      }
    }
  }

  return kErrorNotSupported;
}

DisplayError HWPeripheralDRM::GetQsyncFps(uint32_t *qsync_fps) {
  uint32_t qsync_min_fps = connector_info_.modes[current_mode_index_].qsync_min_fps;
  if (qsync_min_fps > 0) {
    *qsync_fps = qsync_min_fps;
    return kErrorNone;
  }

  return kErrorNotSupported;
}

uint32_t HWPeripheralDRM::GetAVRStep(uint32_t config_index) {
  return connector_info_.modes[config_index].avr_step_fps;
}

bool HWPeripheralDRM::IsVRRSupported() {
  for (uint32_t i = 0; i < connector_info_.modes.size(); i++) {
    if (connector_info_.modes[i].avr_step_fps > 0) {
      return true;
    }
  }

  return false;
}

}  // namespace sdm
