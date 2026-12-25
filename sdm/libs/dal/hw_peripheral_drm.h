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
* Changes from Qualcomm Innovation Center are provided under the following license:
*
* Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted (subject to the limitations in the
* disclaimer below) provided that the following conditions are met:
*
*    * Redistributions of source code must retain the above copyright
*      notice, this list of conditions and the following disclaimer.
*
*    * Redistributions in binary form must reproduce the above
*      copyright notice, this list of conditions and the following
*      disclaimer in the documentation and/or other materials provided
*      with the distribution.
*
*    * Neither the name of Qualcomm Innovation Center, Inc. nor the names of its
*      contributors may be used to endorse or promote products derived
*      from this software without specific prior written permission.
*
* NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE
* GRANTED BY THIS LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT
* HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED
* WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
* MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
* IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
* ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
* DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
* GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
* INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
* IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
* OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
* IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#ifndef __HW_PERIPHERAL_DRM_H__
#define __HW_PERIPHERAL_DRM_H__

#include <map>
#include <vector>
#include <string>
#include "hw_device_drm.h"

namespace sdm {

class HWPeripheralDRM : public HWDeviceDRM, public PanelFeaturePropertyIntf {
 public:
  explicit HWPeripheralDRM(int32_t display_id, BufferAllocator *buffer_allocator,
                           HWInfoInterface *hw_info_intf);
  virtual ~HWPeripheralDRM() {}
  virtual PanelFeaturePropertyIntf *GetPanelFeaturePropertyIntf() { return this; }
  virtual int GetPanelFeature(PanelFeaturePropertyInfo *feature_info);
  virtual int SetPanelFeature(const PanelFeaturePropertyInfo &feature_info);
  virtual DisplayError GetPanelBrightnessBasePath(std::string *base_path) const;
  virtual DisplayError GetQsyncFps(uint32_t *qsync_fps);
  // Unit-test access to the ADFR floor decision state (see adfr_bridge_test).
  friend class AdfrBridgeTest;

 protected:
  virtual DisplayError Init();
  virtual DisplayError Validate(HWLayersInfo *hw_layers_info);
  virtual DisplayError Commit(HWLayersInfo *hw_layers_info);
  virtual DisplayError Flush(HWLayersInfo *hw_layers_info);
  virtual DisplayError SetDppsFeature(void *payload, size_t size);
  virtual DisplayError GetDppsFeatureInfo(void *payload, size_t size);
  virtual DisplayError HandleSecureEvent(SecureEvent secure_event, const HWQosData &qos_data);
  virtual DisplayError ControlIdlePowerCollapse(bool enable, bool synchronous);
  virtual DisplayError PowerOn(const HWQosData &qos_data, SyncPoints *sync_points);
  virtual DisplayError PowerOff(bool teardown, SyncPoints *sync_points);
  virtual DisplayError Doze(const HWQosData &qos_data, SyncPoints *sync_points);
  virtual DisplayError DozeSuspend(const HWQosData &qos_data, SyncPoints *sync_points);
  virtual DisplayError SetDisplayDppsAdROI(void *payload);
  virtual DisplayError SetJitterConfig(uint32_t jitter_type, float value, uint32_t time);
  virtual DisplayError SetDynamicDSIClock(uint64_t bit_clk_rate);
  virtual DisplayError GetDynamicDSIClock(uint64_t *bit_clk_rate);
  virtual DisplayError SetDisplayAttributes(uint32_t index);
  virtual DisplayError SetDisplayMode(const HWDisplayMode hw_display_mode);
  virtual DisplayError SetBppMode(uint32_t bpp);
  virtual DisplayError SetRefreshRate(uint32_t refresh_rate);
  virtual DisplayError SetFrameTrigger(FrameTriggerMode mode);
  virtual DisplayError SetPanelBrightness(int level);
  virtual DisplayError GetPanelBrightness(int *level);
  virtual void GetHWPanelMaxBrightness();
  virtual DisplayError SetBLScale(uint32_t level);
  virtual DisplayError EnableSelfRefresh(SelfRefreshState self_refresh_state);
  virtual DisplayError SetAlternateDisplayConfig(uint32_t *alt_config);
  virtual DisplayError UpdateTransferTime(uint32_t transfer_time);
  void SetDestScalarData(const HWLayersInfo &hw_layer_info);
  virtual uint32_t GetAVRStep(uint32_t config_index);
  virtual bool IsVRRSupported();
  AdfrRefreshState *GetAdfrRefreshState() override {
    return qsync_min_fps_available_ && hw_panel_info_.is_primary_panel && IsAa569Panel()
               ? &adfr_refresh_ : nullptr;
  }
  void OnOfpHbmEvent(bool monitor_available) override;

 private:
  void InitDestScaler();
  void SetDestScalarData(const DestScaleInfoMap dest_scale_info_map);
  void SetAIScalerData(const AIScalerInfoMap ai_scale_info_map);
  void ResetDestScalarCache();
  void CreatePanelFeaturePropertyMap();
  void SetIdlePCState() {
    drm_atomic_intf_->Perform(sde_drm::DRMOps::CRTC_SET_IDLE_PC_STATE, token_.crtc_id,
                              idle_pc_state_);
  }
  void CacheDestScalarData();
  void SetSelfRefreshState();
  void SetVMReqState();
  void ResetPropertyCache();
  void InitAIScaler();
  void SetQsyncMinFps(const HWLayersInfo &hw_layers_info);
  void OnDisplaySwitchMode() override { InvalidateAdfr("display_switch_mode"); }
  void OnPanelPowerOn() override { InvalidateAdfr("panel_power_on"); }
  void OnPanelPowerOff() override { InvalidateAdfr("panel_power_off"); }
  void InvalidateAdfr(const char *reason);
  void OnQsyncCommitResult(bool committed_ok, bool queued_this_commit, uint64_t commit_epoch);
  void UpdateAdfrRefreshDeadline(uint64_t now_ms);
  AdfrRefreshState adfr_refresh_;
  bool adfr_refresh_eligible_ = false;
  bool adfr_recompute_after_commit_ = false;
  bool idle_entry_recheck_ = false;
  struct QsyncDecision {
    enum class Action { kSkip, kKeep, kSet };
    Action action = Action::kSkip;
    uint32_t bucket = 0;
    uint32_t auto_on = 0;
    const char *reason = "";
    uint64_t epoch = 0;
  };
  QsyncDecision DecideQsyncMinFps(const HWLayersInfo &hw_layers_info, uint64_t now_ms,
                                  uint64_t epoch);
  bool ResolveQsyncTiming(uint32_t *nominal_fps, uint32_t *min_supported_fps) const;
  bool IsCACEnabled(const HWLayersInfo *hw_layers_info);
  DisplayError UpdateLoopBackConnector();
  DisplayError ConfigureLoopbackCAC(const bool cac_enabled);

  // Brightness snapshot, used as the panel SA floor source. The AA569
  // screenBrightnessMap thresholds are derived from the verified displayconfig
  // file; the runtime min/max used to normalize the level never come from a
  // hard-coded table.
  enum class BrightnessBand { kUnknown, kDim, kLow, kMid, kBright };
  struct BrightnessSnapshot {
    bool valid = false;          // level is known and inside the runtime range
    int level = 0;               // last brightness level actually applied
    float normalized = 0.0f;     // (level - min) / (max - min), 0..1
    float nits = 0.0f;           // interpolated from the verified map
    BrightnessBand band = BrightnessBand::kUnknown;
    bool hbm_suspected = false;  // level above the normal-max (HBM/PWM) range
    bool backlight_off = false;  // level == 0 (backlight off path)
    uint64_t ts_ms = 0;          // when this snapshot was accepted
  };
  BrightnessSnapshot brightness_snapshot_ = {};
  // Band currently honored for the SA floor (darkening applies immediately, a
  // brighter band only after kBrightenHoldMs of stability and at least
  // kBrightenStabilityNits past the boundary).
  BrightnessBand brightness_floor_band_ = BrightnessBand::kUnknown;
  BrightnessBand brightness_candidate_band_ = BrightnessBand::kUnknown;
  uint64_t brightness_candidate_ts_ms_ = 0;
  void UpdateBrightnessSnapshot(int level);
  // HWDeviceDRM brightness commit accounting hook: called from every commit
  // path that may carry the DRM brightness property (normal atomic commit and
  // the power NullCommit paths). carried_level is the exact level added to
  // that commit (-1 when no brightness was carried).
  void OnBrightnessCommitAttempt(bool committed_ok, int carried_level) override;
  BrightnessBand ResolveBrightnessFloorBand(uint64_t now_ms);
  uint32_t BrightnessFloorFps(BrightnessBand band, uint32_t nominal_fps) const;
  static int BrightnessBandRank(BrightnessBand band);
  void ResetBrightnessAdfrState();
  // Classify an (already validated) level with the runtime min/max into a
  // snapshot; returned snapshot.valid == false means the brightness is
  // unknown (out of range, HBM/PWM, abnormal range).
  BrightnessSnapshot ClassifyBrightnessLevel(int level) const;
  // Band of the brightness level queued for the next atomic commit (DRM
  // property path), if any; invalid otherwise.
  BrightnessBand PendingBrightnessBand() const;
  // True when the frame carries a fingerprint-pressed (in-display FOD)
  // state: the per-frame fod_pressed_present flag and the UDFPS layer names.
  static bool HasFodActive(const HWLayersInfo &hw_layers_info);
  // True only for the verified AA569 panel (the brightness table and the
  // 3515/4094 normal-max calibration are AA569 specific).
  bool IsAa569Panel() const;
  // Reads the Oplus OFP HBM/LHBM actual state node. Returns false when the
  // node is missing/unreadable (state unknown). Virtual so unit tests can
  // mock the actual state read separately from the pure decision.
  virtual bool ReadOfpHbmState(bool *active) const;
  virtual bool IsOfpHbmCommitComplete() const;
  // Decision clock (ms, monotonic). Virtual so a unit test can drive a
  // deterministic timeline instead of the real CLOCK_MONOTONIC.
  virtual uint64_t NowMs() const;
  // Refresh the cached OFP HBM state snapshot (now_ms is the decision clock).
  // Called at init, on protection-relevant transitions and at a bounded
  // low-frequency re-sample (never per frame). Read failure => unknown.
  void SampleOplusHbmState(uint64_t now_ms);
  // Protection state for the floor composition (all sampled per frame from
  // the HWLayersInfo, plus the transition-timed HBM/OFP state).
  bool fod_active_last_ = false;
  bool hdr_present_last_ = false;
  // End of the FOD release protection window (ms, monotonic). Set on the
  // press->release edge to now_ms + kFodReleaseHoldMs; cleared on a new press
  // or an epoch invalidation.
  uint64_t fod_release_until_ms_ = 0;
  bool ofp_hbm_state_known_ = false;
  bool ofp_hbm_active_ = false;
  // Last sample timestamp (decision clock); 0 = never sampled.
  uint64_t ofp_hbm_sample_ts_ms_ = 0;
  // Re-sample after a bounded number of successful commits in a new epoch or
  // after a scene edge. A pre-commit known-off sample cannot release the deep
  // floor while this confirmation is pending. No extra commits are generated.
  uint32_t ofp_hbm_confirm_commits_ = 0;
  uint32_t ofp_hbm_confirm_attempts_ = 0;
  shared_ptr<Fence> ofp_hbm_commit_fence_;
  bool ofp_hbm_monitor_available_ = false;
  // True when the last brightness commit attempt failed; the brightness
  // protection floor stays at the conservative protection floor until a
  // commit succeeds.
  bool brightness_commit_failed_ = false;
  // Last frame_interval seen (ns), used by the observation ring.
  uint64_t last_frame_interval_ns_ = 0;
  // DRM prop path brightness state:
  //   desired_brightness_level_ = the level asked for by SetPanelBrightness();
  //                               it survives a failed atomic commit and is
  //                               resent on the next eligible commit.
  //   applied_brightness_level_ = the level of the last successful commit
  //                               (drives the brightness snapshot / floor).
  //   pending_brightness_level_ = the level queued into the next atomic
  //                               commit (equals desired while a resend is
  //                               outstanding), pending_brightness_queued_
  //                               says whether a queued request is still to be
  //                               confirmed by the next commit result.
  int desired_brightness_level_ = -1;
  int applied_brightness_level_ = -1;
  int pending_brightness_level_ = -1;
  bool pending_brightness_queued_ = false;
  // P3: whether the runtime panel_max_brightness came from an actual sysfs
  // read (not the 255.0f default that GetHWPanelMaxBrightness sets before
  // reading). A failed/invalid read must be treated as unknown brightness.
  bool panel_max_brightness_valid_ = false;

  // P0: low-overhead ADFR/SA observation record. Only state changes, first
  // hits and failures are recorded (never per frame); each record carries a
  // monotonic timestamp, a sequence number, the power mode and mode index so
  // that the SF selection, this HWC/DAL request and the driver/panel can be
  // put on the same timeline. A small ring is kept for dump.
  enum class AdfrObsKind : uint32_t {
    kRequestQueued = 1,  // a new desired floor was queued for this commit
    kAddPropFailed = 2,   // the qsync_min_fps property add failed
    kCommitArmed = 3,     // the atomic commit carrying the request succeeded
    kCommitFailed = 4,    // the atomic commit failed
    kInvalidated = 5,     // state invalidated (power/mode/TUI)
    kBrightness = 6,     // brightness snapshot/band changed
    kFirstHit = 7,       // first time the deepest floor was actually submitted
  };
  struct AdfrObsEntry {
    uint64_t seq = 0;
    uint64_t ts_ms = 0;
    AdfrObsKind kind = AdfrObsKind::kRequestQueued;
    uint32_t epoch = 0;
    uint32_t bucket = 0;
    uint32_t payload = 0;
    uint32_t power_mode = 0;
    uint32_t mode_index = 0;
    uint32_t h_skew = 0;
    uint64_t frame_interval_ns = 0;
    int32_t bright_level = -1;
    int32_t bright_nits_x10 = -1;
    uint32_t flags = 0;  // bit0: 1Hz seen, bit1: brightness known, bit2: HBM suspected
    const char *reason = nullptr;
  };
  static constexpr size_t kAdfrObsRingSize = 32;
  AdfrObsEntry adfr_obs_ring_[kAdfrObsRingSize] = {};
  size_t adfr_obs_next_ = 0;
  uint64_t adfr_obs_seq_ = 0;
  bool adfr_obs_one_hz_seen_ = false;
  void RecordAdfrObs(AdfrObsKind kind, uint64_t ts_ms, uint32_t epoch, uint32_t bucket,
                     uint32_t payload, const char *reason);
  void DumpAdfrObs();

  struct DestScalarCache {
    SDEScaler scalar_data = {};
    uint32_t flags = {};
  };

#ifndef TARGET_INCLUDES_NEO
  struct AIScalerCache {
    struct drm_msm_ai_scaler scaler_data = {};
  };
  struct drm_msm_ai_scaler sde_ai_scaler_cfg_ = {};
  std::vector<AIScalerCache> ai_scaler_cache_ = {};
#endif

  sde_drm_dest_scaler_data sde_dest_scalar_data_ = {};
  std::vector<SDEScaler> scalar_data_ = {};
  sde_drm::DRMIdlePCState idle_pc_state_ = sde_drm::DRMIdlePCState::NONE;
  bool idle_pc_enabled_ = true;
  std::vector<DestScalarCache> dest_scalar_cache_ = {};
  drm_msm_ad4_roi_cfg ad4_roi_cfg_ = {};
  bool needs_ds_update_ = false;
  bool needs_ai_scaler_update_ = false;
  void PopulateBitClkRates();
  std::vector<uint64_t> bitclk_rates_;
  std::string brightness_base_path_ = "";
  SelfRefreshState self_refresh_state_ = kSelfRefreshNone;
  bool ltm_hist_en_ = false;
  bool aba_hist_en_ = false;
  bool qsync_min_fps_available_ = false;
  // ADFR/SA bridge state. Epochs are bumped by InvalidateAdfr() and a request
  // only counts as submitted when the matching atomic commit succeeded.
  uint64_t qsync_min_fps_epoch_ = 0;
  bool qsync_min_fps_armed_ = false;
  uint32_t qsync_min_fps_payload_ = 0;
  uint32_t qsync_min_fps_bucket_ = 0;
  uint32_t qsync_min_fps_candidate_bucket_ = 0;
  uint64_t qsync_min_fps_candidate_ts_ms_ = 0;
  uint64_t qsync_min_fps_bucket_ts_ms_ = 0;
  uint64_t last_successful_commit_ts_ms_ = 0;
  // Pending request waiting for the atomic commit result of this frame.
  bool qsync_min_fps_queued_this_frame_ = false;
  uint64_t qsync_min_fps_pending_epoch_ = 0;
  uint32_t qsync_min_fps_pending_payload_ = 0;
  uint32_t qsync_min_fps_pending_bucket_ = 0;
  int qsync_min_fps_resend_pending_ = 0;
  bool qsync_min_fps_protected_ = false;
  // Property-add failures survive healthy frames that did not carry a QSYNC
  // property; only a successful queued request or a new epoch clears them.
  uint32_t qsync_min_fps_add_fail_count_ = 0;
  // Consecutive whole-frame failures, cleared by any healthy same-epoch frame.
  uint32_t qsync_min_fps_commit_fail_count_ = 0;
  uint64_t qsync_min_fps_last_fail_log_ts_ms_ = 0;
  std::map<PanelFeaturePropertyID, sde_drm::DRMPanelFeatureID> panel_feature_property_map_ {};
};

}  // namespace sdm

#endif  // __HW_PERIPHERAL_DRM_H__
