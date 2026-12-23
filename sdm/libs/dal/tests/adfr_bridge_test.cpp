/*
 * Unit tests for the Oplus ADFR/SA min-fps bridge decision in HWPeripheralDRM.
 *
 * These drive DecideQsyncMinFps()/OnQsyncCommitResult() with a fake monotonic
 * clock (the now_ms argument) and fake commit results, without any display
 * hardware. They cover the AA569 standard 120 timing: recovery after a commit
 * gap (499/500/501 ms), sustained 20 fps, missing interval, nominal requests,
 * the brightness bands and their 20/50/70 nit boundaries, unknown / abnormal
 * brightness, failed commits and the epoch switch.
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hw_peripheral_drm.h"
#include "../../../../sde-drm/drm_property.h"

namespace {

// Mirrors the SA payload encoding in hw_peripheral_drm.cpp:
//   SA magic | auto mode magic | (auto << 16) | min fps magic | min fps
uint32_t MakePayload(uint32_t auto_mode, uint32_t min_fps) {
  return 0x00800000u | 0x00400000u | ((auto_mode & 0x3Fu) << 16) | 0x00000080u |
         (min_fps & 0x7Fu);
}

using sdm::DisplayError;
using sdm::HWInfoInterface;
using sdm::HWPeripheralDRM;
using sdm::HWResourceInfo;
using sdm::HWLayersInfo;
using sdm::HWDisplayInterfaceInfo;
using sdm::HWDisplaysInfo;
using sdm::SDMDisplayType;

// DRM_MODE_FLAG_CMD_MODE_PANEL value from display/drm/sde_drm.h.
constexpr uint32_t kCmdModeFlag = 0x02;

class FakeHWInfo : public HWInfoInterface {
 public:
  DisplayError Init() override { return sdm::kErrorNone; }
  DisplayError GetHWResourceInfo(HWResourceInfo *) override { return sdm::kErrorNone; }
  DisplayError GetFirstDisplayInterfaceType(HWDisplayInterfaceInfo *) override {
    return sdm::kErrorNone;
  }
  DisplayError GetDisplaysStatus(HWDisplaysInfo *) override { return sdm::kErrorNone; }
  DisplayError GetMaxDisplaysSupported(SDMDisplayType, int32_t *) override {
    return sdm::kErrorNone;
  }
  DisplayError GetRequiredDemuraFetchResourceCount(
      std::map<uint32_t, uint8_t> *) override {
    return sdm::kErrorNone;
  }
  DisplayError GetPanelBootParamString(std::string *) override { return sdm::kErrorNone; }
  uint32_t GetMaxMixerCount() override { return 1; }
  uint32_t GetCoreId() override { return 0; }
};

}  // namespace

namespace sdm {

// Fake DRM atomic request that records the brightness properties added to
// each request and lets the test control Validate()/Commit() results.
class FakeAtomicReq : public sde_drm::DRMAtomicReqInterface {
 public:
  int Perform(sde_drm::DRMOps, uint32_t, ...) override {
    ++perform_count;
    return 0;
  }
  int Commit(bool, bool) override {
    ++commit_count;
    // A commit resets the properties (like the real req after commit).
    committed_brightness = request_brightness;
    request_brightness = -1;
    return commit_result;
  }
  int Validate() override {
    ++validate_count;
    validated_brightness = request_brightness;
    // The real DRMAtomicReq::Validate() resets the atomic request cursor:
    // the request is gone after Validate, a following Commit has to add the
    // properties again.
    request_brightness = -1;
    return validate_result;
  }
  int AddConnectorProperty(sde_drm::DRMProperty prop, uint64_t value) override {
    if (prop == sde_drm::DRMProperty::BRIGHTNESS) {
      if (add_property_result != 0) {
        return add_property_result;
      }
      request_brightness = static_cast<int>(value);
      ++brightness_add_count;
    } else if (prop == sde_drm::DRMProperty::QSYNC_MIN_FPS) {
      if (qsync_add_property_result != 0) {
        return qsync_add_property_result;
      }
      ++qsync_add_count;
      qsync_last_payload = value;
      qsync_added_payloads.push_back(value);
    }
    return 0;
  }

  int request_brightness = -1;    // brightness in the current request
  int validated_brightness = -1;  // brightness seen by the last Validate()
  int committed_brightness = -1;  // brightness seen by the last Commit()
  int add_property_result = 0;
  int validate_result = 0;
  int commit_result = 0;
  int perform_count = 0;
  int commit_count = 0;
  int validate_count = 0;
  int brightness_add_count = 0;
  int qsync_add_property_result = 0;
  int qsync_add_count = 0;
  uint64_t qsync_last_payload = 0;
  std::vector<uint64_t> qsync_added_payloads;
};

constexpr int kActionSkip = 0;
constexpr int kActionKeep = 1;
constexpr int kActionSet = 2;

// The fixture is a friend of HWDeviceDRM/HWPeripheralDRM, so the private
// bridge state can be set up and read here; the TEST_F bodies only use these
// helpers (friendship is not inherited by the generated test subclasses).
// Test subclass: lets the test control the OFP/HBM actual state reader
// separately from the pure decision (no real sysfs node in a unit test).
class TestableHWPeripheralDRM : public HWPeripheralDRM {
 public:
  TestableHWPeripheralDRM(int32_t display_id, BufferAllocator *allocator, HWInfoInterface *info)
      : HWPeripheralDRM(display_id, allocator, info) {}

  bool ReadOfpHbmState(bool *active) const override {
    ++hbm_read_count;
    if (!hbm_reader_known) {
      return false;
    }
    *active = hbm_reader_active;
    return true;
  }

  // Deterministic decision clock (the test sets now_ms).
  uint64_t NowMs() const override { return now_ms; }
  bool IsOfpHbmCommitComplete() const override { return hbm_commit_complete; }

  mutable int hbm_read_count = 0;
  bool hbm_reader_known = false;
  bool hbm_reader_active = false;
  uint64_t now_ms = 0;
  bool hbm_commit_complete = true;
};

class AdfrBridgeTest : public testing::Test {
 protected:
  void SetUp() override {
    hw_ = std::make_unique<TestableHWPeripheralDRM>(0, nullptr, &info_);
    hw_->hbm_reader_known = true;
    hw_->hbm_reader_active = false;
    hw_->ofp_hbm_monitor_available_ = true;

    // Primary command-mode panel with the standard 120 Hz SA timing (120 has
    // two entries; the one carrying an AVR step is the standard SA timing).
    HWPanelInfo &panel = hw_->hw_panel_info_;
    panel.is_primary_panel = true;
    panel.panel_min_brightness = 1.0f;
    panel.panel_max_brightness = 4094.0f;
    panel.mode = kModeCommand;
    // The brightness table / bucket tables are AA569 specific.
    snprintf(panel.panel_name, sizeof(panel.panel_name), "%s",
             "AA569 P 3 A0019 dsc cmd mode panel");
    // As if GetHWPanelMaxBrightness() had read max_brightness successfully.
    hw_->panel_max_brightness_valid_ = true;
    // As if SampleOplusHbmState() had read 0 (no HBM/LHBM active).
    hw_->ofp_hbm_state_known_ = true;
    hw_->ofp_hbm_active_ = false;

    sde_drm::DRMModeInfo mode = {};
    mode.mode.vrefresh = 120;
    mode.avr_step_fps = 1;
    mode.cur_panel_mode = kCmdModeFlag;
    hw_->connector_info_.modes = {mode};
    hw_->current_mode_index_ = 0;

    SetQsyncAvailable(true);
    hw_->last_power_mode_ = sde_drm::DRMPowerMode::ON;
    hw_->first_cycle_ = false;
    hw_->default_mode_ = false;
    hw_->update_mode_ = false;
    hw_->pending_poms_switch_ = false;
    hw_->idle_pc_state_ = sde_drm::DRMIdlePCState::NONE;
    hw_->vrefresh_ = 0;
    hw_->seamless_mode_switch_ = false;
    hw_->panel_mode_changed_ = 0;
    hw_->bit_clk_rate_ = 0;

    layers_.common_info = &common_;
    layers_.hw_layers.resize(1);
    common_.frame_interval = 8333333;  // 120 Hz
  }

  // -- bridge state accessors ------------------------------------------------
  void SetArmed(uint32_t payload, uint32_t bucket, uint64_t last_commit_ms) {
    hw_->qsync_min_fps_armed_ = true;
    hw_->qsync_min_fps_payload_ = payload;
    hw_->qsync_min_fps_bucket_ = bucket;
    hw_->last_successful_commit_ts_ms_ = last_commit_ms;
  }
  void SetNotArmed() { hw_->qsync_min_fps_armed_ = false; }
  bool Armed() const { return hw_->qsync_min_fps_armed_; }
  void SetLastCommit(uint64_t ts_ms) { hw_->last_successful_commit_ts_ms_ = ts_ms; }
  void SetNominal(uint32_t nominal_fps, uint32_t avr_step_fps = 1) {
    hw_->connector_info_.modes[0].mode.vrefresh = nominal_fps;
    hw_->connector_info_.modes[0].avr_step_fps = avr_step_fps;
  }
  void SetFrameInterval(uint64_t interval_ns) { common_.frame_interval = interval_ns; }

  // -- decision wrappers -----------------------------------------------------
  // Action: 0 = skip, 1 = keep, 2 = set (QsyncDecision::Action order).
  struct Result {
    int action = 0;
    uint32_t bucket = 0;
    std::string reason;
  };

  Result Decide(uint64_t now_ms) {
    hw_->now_ms = now_ms;
    const HWPeripheralDRM::QsyncDecision d =
        hw_->DecideQsyncMinFps(layers_, now_ms, hw_->qsync_min_fps_epoch_);
    Result r;
    r.action = static_cast<int>(d.action);
    r.bucket = d.bucket;
    r.reason = d.reason ? d.reason : "";
    pending_auto_on_ = d.auto_on;
    pending_epoch_ = d.epoch;
    pending_bucket_ = d.bucket;
    return r;
  }

  // One successful present, including frames with no new QSYNC property.
  // A keep/candidate frame still advances the real commit clock and can
  // confirm a pending HBM transition.
  Result Frame(uint64_t now_ms) {
    const Result r = Decide(now_ms);
    if (r.action == kActionSet) {
      CommitResult(true);
    } else {
      hw_->OnQsyncCommitResult(true, false, hw_->qsync_min_fps_epoch_);
    }
    return r;
  }

  uint32_t ArmedBucket() const { return hw_->qsync_min_fps_bucket_; }
  uint32_t QsyncAddFailureCount() const { return hw_->qsync_min_fps_add_fail_count_; }
  uint32_t QsyncCommitFailureCount() const { return hw_->qsync_min_fps_commit_fail_count_; }
  bool QsyncProtected() const { return hw_->qsync_min_fps_protected_; }
  int QsyncResendBudget() const { return hw_->qsync_min_fps_resend_pending_; }
  void SetDrmAtomicReq(FakeAtomicReq *fake) { hw_->drm_atomic_intf_ = fake; }
  void SetQsyncAvailable(bool available) { hw_->qsync_min_fps_available_ = available; }
  bool QsyncArmed() const { return hw_->qsync_min_fps_armed_; }
  void SetQsyncArmedOnly(bool armed) { hw_->qsync_min_fps_armed_ = armed; }

  // One present through SetQsyncMinFps() (the real path) with a controllable
  // clock, followed by the commit result of this frame.
  void QsyncFrame(uint64_t now_ms, bool commit_ok = true) {
    hw_->now_ms = now_ms;
    hw_->SetQsyncMinFps(layers_);
    const bool queued = hw_->qsync_min_fps_queued_this_frame_;
    const uint64_t epoch = hw_->qsync_min_fps_epoch_;
    hw_->OnQsyncCommitResult(commit_ok, queued, epoch);
  }

  // Drive the real request/result path into a stable 1 Hz bucket, spending
  // both post-invalidation resend attempts before a failure scenario starts.
  void ArmStableQsyncOneHz(FakeAtomicReq *fake) {
    SetDrmAtomicReq(fake);
    SetFrameInterval(100000000);
    Invalidate("failure_test_setup");
    SetBrightness(3000, 600);
    SetQsyncAvailable(false);
    QsyncFrame(700);
    QsyncFrame(800);
    SetQsyncAvailable(true);
    QsyncFrame(900);
    QsyncFrame(1000);
    ASSERT_TRUE(QsyncArmed());
    ASSERT_EQ(1u, ArmedBucket());
    ASSERT_EQ(0, QsyncResendBudget());
    ASSERT_EQ(2, fake->qsync_add_count);
  }

  void CommitStaleEpoch(uint64_t epoch, uint32_t bucket) {
    hw_->qsync_min_fps_pending_epoch_ = epoch;
    hw_->qsync_min_fps_pending_payload_ = MakePayload(pending_auto_on_, bucket);
    hw_->qsync_min_fps_pending_bucket_ = bucket;
    hw_->OnQsyncCommitResult(true, true, epoch);
  }

  void CommitResult(bool ok) {
    hw_->qsync_min_fps_pending_epoch_ = pending_epoch_;
    hw_->qsync_min_fps_pending_payload_ = MakePayload(pending_auto_on_, pending_bucket_);
    hw_->qsync_min_fps_pending_bucket_ = pending_bucket_;
    hw_->OnQsyncCommitResult(ok, true, pending_epoch_);
  }

  void SetBrightness(int level, uint64_t now_ms) {
    // Establish a brightness input that has already been stable for 300ms
    // by now_ms. Keep the injected clock in sync with every production call;
    // do not resolve in the future and then present at an earlier timestamp.
    const uint64_t start_ms = now_ms >= 300 ? now_ms - 300 : 0;
    hw_->now_ms = start_ms;
    hw_->UpdateBrightnessSnapshot(level);
    hw_->ResolveBrightnessFloorBand(start_ms);
    hw_->now_ms = now_ms;
    hw_->ResolveBrightnessFloorBand(now_ms);
  }
  void SetBrightnessNoResolve(int level) { hw_->UpdateBrightnessSnapshot(level); }
  void SetBrightnessRange(float min, float max) {
    hw_->hw_panel_info_.panel_min_brightness = min;
    hw_->hw_panel_info_.panel_max_brightness = max;
  }
  void Invalidate(const char *reason) { hw_->InvalidateAdfr(reason); }
  // DRM property path: the level is only cached until the atomic commit
  // carrying it succeeds (same as SetPanelBrightness()).
  void QueueBrightnessProperty(int level) {
    hw_->pending_brightness_level_ = level;
    hw_->pending_brightness_queued_ = true;
  }
  void ClearQueuedBrightness() {
    hw_->pending_brightness_level_ = -1;
    hw_->pending_brightness_queued_ = false;
  }
  void SetMaxBrightnessValid(bool valid) { hw_->panel_max_brightness_valid_ = valid; }
  // Controls the mocked OFP/HBM actual-state reader (what the next sample
  // will read). known=false means the node is missing/unreadable.
  void SetOfpHbmReader(bool known, bool active) {
    hw_->hbm_reader_known = known;
    hw_->hbm_reader_active = active;
  }
  // Sets the cached HBM state and marks it as just sampled (so the next
  // decision does not immediately re-read the mocked node).
  void SetOfpHbmState(bool known, bool active, uint64_t sampled_ms) {
    hw_->ofp_hbm_state_known_ = known;
    hw_->ofp_hbm_active_ = active;
    hw_->ofp_hbm_sample_ts_ms_ = sampled_ms;
    hw_->hbm_reader_known = known;
    hw_->hbm_reader_active = active;
  }
  int HbmReadCount() const { return hw_->hbm_read_count; }
  uint64_t HbmSampleTime() const { return hw_->ofp_hbm_sample_ts_ms_; }
  uint32_t HbmConfirmCommits() const { return hw_->ofp_hbm_confirm_commits_; }
  bool HbmStateKnown() const { return hw_->ofp_hbm_state_known_; }
  bool HbmActive() const { return hw_->ofp_hbm_active_; }
  void SetHbmCommitComplete(bool complete) { hw_->hbm_commit_complete = complete; }
  void HbmEvent(bool available) { hw_->OnOfpHbmEvent(available); }
  uint64_t RefreshDeadline() const { return hw_->adfr_refresh_.DeadlineMs(); }
  bool RequestSettle(uint64_t now_ms) {
    const bool requested = hw_->adfr_refresh_.RequestRefresh(now_ms);
    if (requested) {
      hw_->adfr_refresh_.OnContent(false);
      hw_->adfr_refresh_.OnFrameReady();
    }
    return requested;
  }
  void ArmRefresh(uint64_t deadline_ms) { hw_->adfr_refresh_.Arm(deadline_ms); }
  void QsyncFrameReturningAt(uint64_t decide_ms, uint64_t return_ms) {
    hw_->now_ms = decide_ms;
    hw_->SetQsyncMinFps(layers_);
    const bool queued = hw_->qsync_min_fps_queued_this_frame_;
    const uint64_t epoch = hw_->qsync_min_fps_epoch_;
    hw_->now_ms = return_ms;
    hw_->OnQsyncCommitResult(true, queued, epoch);
  }
  void QsyncBrightnessFrame(uint64_t now_ms, int level) {
    hw_->now_ms = now_ms;
    QueueBrightnessProperty(level);
    hw_->SetQsyncMinFps(layers_);
    const bool queued = hw_->qsync_min_fps_queued_this_frame_;
    const uint64_t epoch = hw_->qsync_min_fps_epoch_;
    hw_->OnBrightnessCommitAttempt(true, level);
    hw_->OnQsyncCommitResult(true, queued, epoch);
  }
  void NewContent() { hw_->adfr_refresh_.OnContent(true); }
  void CompleteFrame(bool ok, uint64_t epoch) {
    hw_->OnQsyncCommitResult(ok, false, epoch);
  }
  uint64_t Epoch() const { return hw_->qsync_min_fps_epoch_; }
  void SetFodPressedPresent(bool present) { layers_.flags.fod_pressed_present = present; }
  void SetLayerName(int index, const std::string &name) {
    layers_.hw_layers[index].layer_name = name;
  }
  void SetHdrPresent(bool present) { layers_.flags.hdr_present = present; }
  void SetPanelName(const char *name) {
    snprintf(hw_->hw_panel_info_.panel_name, sizeof(hw_->hw_panel_info_.panel_name), "%s", name);
  }
  // -- brightness state accessors ----------------------------------------
  void SetPendingBrightness(int level) {
    hw_->pending_brightness_level_ = level;
    hw_->pending_brightness_queued_ = true;
  }
  // A pending brightness request was submitted with a commit whose result is
  // ok (carried = hw_->pending_brightness_level_).
  void BrightnessCommitResult(bool ok) {
    const int carried = ok ? hw_->pending_brightness_level_ : -1;
    hw_->OnBrightnessCommitAttempt(ok, carried);
  }
  bool BrightnessCommitFailed() const { return hw_->brightness_commit_failed_; }
  int AppliedBrightness() const { return hw_->applied_brightness_level_; }
  int PendingBrightness() const { return hw_->pending_brightness_level_; }
  bool PendingBrightnessQueued() const { return hw_->pending_brightness_queued_; }
  int CachedBrightness() const { return hw_->cached_brightness_level_; }
  int CurrentBrightness() const { return hw_->current_brightness_; }
  void SetDesiredBrightness(int level) { hw_->desired_brightness_level_ = level; }
  int GetPanelBrightnessLevel() {
    int level = -1;
    hw_->GetPanelBrightness(&level);
    return level;
  }

  // -- DRM brightness property path -----------------------------------------
  void EnableBrightnessDrmProp(FakeAtomicReq *fake) {
    fake_ = fake;
    hw_->drm_atomic_intf_ = fake;
    hw_->enable_brightness_drm_prop_ = true;
    hw_->active_ = true;
    hw_->first_cycle_ = false;
    hw_->default_mode_ = false;
    hw_->hw_panel_info_.partial_update = false;
    hw_->display_attributes_.resize(1);
    hw_->token_.conn_id = 1;
    hw_->token_.crtc_id = 1;
    // A display mode with a panel mode; the setup only needs a valid entry.
    hw_->connector_info_.modes[0].mode.vdisplay = 1080;
    hw_->connector_info_.modes[0].mode.hdisplay = 2400;
    hw_->connector_info_.modes[0].cur_panel_mode = kCmdModeFlag;
    hw_->connector_info_.modes[0].mode.vrefresh = 120;
    hw_->connector_info_.modes[0].mode.vtotal = 2000;
    hw_->connector_info_.modes[0].mode.vsync_start = 1080;
    hw_->connector_info_.modes[0].mode.vsync_end = 1100;
  }
  DisplayError DoSetPanelBrightness(int level) { return hw_->SetPanelBrightness(level); }
  DisplayError DoValidate() { return hw_->Validate(&layers_); }
  DisplayError DoCommit() { return hw_->Commit(&layers_); }
  // Power NullCommit paths (they also carry the queued brightness). Call the
  // HWDeviceDRM base implementation directly: the HWPeripheralDRM overrides
  // need a DRMManagerInterface, while the brightness commit accounting under
  // test lives in HWDeviceDRM.
  DisplayError DoPowerOn() { return hw_->HWDeviceDRM::PowerOn(qos_, &sync_points_); }
  DisplayError DoPowerOff() { return hw_->HWDeviceDRM::PowerOff(true, &sync_points_); }
  DisplayError DoDoze() { return hw_->HWDeviceDRM::Doze(qos_, &sync_points_); }
  DisplayError DoDozeSuspend() { return hw_->HWDeviceDRM::DozeSuspend(qos_, &sync_points_); }
  HWQosData qos_ = {};
  SyncPoints sync_points_ = {};

  FakeAtomicReq *fake_ = nullptr;

  FakeHWInfo info_;
  std::unique_ptr<TestableHWPeripheralDRM> hw_;
  CommonStackInfo common_ = {};
  HWLayersInfo layers_ = {};
  uint32_t pending_auto_on_ = 0;
  uint32_t pending_bucket_ = 0;
  uint64_t pending_epoch_ = 0;
};


// A 600 ms gap after an armed request is a recovery trigger: the first frame
// must keep the nominal floor even if its interval still carries the old low
// value. 499 ms does not trigger the 500 ms threshold.
TEST_F(AdfrBridgeTest, recoveryAfterCommitGap) {
  SetArmed(MakePayload(1, 10), 10, 1000);
  SetFrameInterval(100000000);  // 10 Hz

  // 499 ms: no recovery trigger yet; an idle 10 Hz cadence with unknown
  // brightness keeps the content bucket (no write to nominal).
  const Result before = Decide(1499);
  EXPECT_NE(120u, before.bucket);

  // 501 ms: recovery protection kicks in on the next frame.
  SetArmed(MakePayload(1, 10), 10, 1000);
  const Result d = Decide(1501);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(120u, d.bucket);
  EXPECT_EQ("set:recovery", d.reason);
}

// A 600 ms commit gap then a 120 Hz request: the second frame must stay at
// the nominal 120 floor, not fall to 1 Hz.
TEST_F(AdfrBridgeTest, recoveryThenNominal) {
  SetArmed(MakePayload(1, 120), 120, 1000);
  SetFrameInterval(8333333);  // 120 Hz
  const Result d = Decide(1600);
  // Already armed at the nominal 120 floor: no 1 Hz write; the floor stays 120.
  EXPECT_EQ(120u, d.bucket);
  EXPECT_TRUE(d.action == kActionKeep || d.action == kActionSet);
}

// With a committed 1 Hz floor, a 120 Hz interval 16 ms later must raise the
// floor on that very commit, without any confirm/hold delay.
TEST_F(AdfrBridgeTest, raiseFrom1HzImmediately) {
  SetArmed(MakePayload(1, 1), 1, 1000);
  SetFrameInterval(8333333);  // 120 Hz
  const Result d = Decide(1016);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(120u, d.bucket);
  EXPECT_EQ("set:nominal", d.reason);
}

// frame_interval == 0 means "no prediction": conservative nominal, never a
// low-frame cadence.
TEST_F(AdfrBridgeTest, missingIntervalIsNominal) {
  SetArmed(MakePayload(1, 10), 10, 1000);
  SetFrameInterval(0);
  const Result d = Decide(1016);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(120u, d.bucket);
  EXPECT_EQ("set:no_interval", d.reason);
}

// Sustained 20 fps is not evidence for the deepest floor: content protection
// keeps the 20 Hz bucket.
TEST_F(AdfrBridgeTest, sustained20fpsKeepsBucket) {
  SetArmed(MakePayload(1, 10), 10, 1000);
  SetFrameInterval(50000000);  // 20 Hz
  const Result d = Decide(1016);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(20u, d.bucket);
  EXPECT_EQ("set:raise", d.reason);
}

// 1 Hz is only opened on the verified standard 120 timing: a 90 Hz standard
// timing clamps the 1 Hz bucket to its 10 Hz floor.
TEST_F(AdfrBridgeTest, non120TimingNeverGets1Hz) {
  SetNominal(90, 1);
  SetArmed(MakePayload(1, 10), 10, 1000);
  SetFrameInterval(1000000000);  // 1 Hz request -> 1 Hz bucket on the 90 table
  SetBrightness(3000, 1000);     // >70 nit normal range, but 90 is not opened

  SetLastCommit(1900);
  const Result d = Decide(2000);
  EXPECT_EQ(10u, d.bucket);
}

// A mode without an AVR step (the OPLUS/oa timing) must not receive SA
// payloads at all.
TEST_F(AdfrBridgeTest, modeWithoutAvrStepSkips) {
  SetNominal(120, 0);
  SetFrameInterval(8333333);
  const Result d = Decide(1016);
  EXPECT_EQ(kActionSkip, d.action);
}

// Brightness bands on the verified AA569 map (min 1, max 4094; the 20/50/70
// nit boundaries are 0.187115/0.283820/0.330759 normalized):
//   <=20 nit -> nominal, 20..50 -> 30, 50..70 -> 10, >70 -> 1.
TEST_F(AdfrBridgeTest, brightnessBandsOnIdleCadence) {
  SetFrameInterval(100000000);  // 10 Hz idle cadence (SF idle floor)

  // >70 nit (normalized ~0.73): the brightness band opens 1 Hz.
  SetBrightness(3000, 5000);
  SetArmed(MakePayload(1, 10), 10, 5900);

  // Deepening needs the candidate to persist for 80 ms first.
  Result d = Decide(6000);
  EXPECT_EQ(kActionSkip, d.action);
  EXPECT_EQ("skip:candidate", d.reason);
  EXPECT_EQ(0u, d.bucket);
  d = Decide(6080);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ("set:deepen", d.reason);
  EXPECT_EQ(1u, d.bucket);
  CommitResult(true);
  EXPECT_EQ(1u, ArmedBucket());

  // 50..70 nit (normalized ~0.317): floor is 10 Hz again (darkening is
  // immediate, no de-bounce).
  SetBrightnessNoResolve(1300);
  d = Frame(6500);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ("set:raise", d.reason);
  EXPECT_EQ(10u, d.bucket);

  // 20..50 nit (normalized ~0.276): floor 30.
  SetBrightnessNoResolve(1130);
  d = Frame(7000);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(30u, d.bucket);

  // <=20 nit (normalized ~0.171): nominal 120.
  SetBrightnessNoResolve(700);
  d = Frame(7500);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(120u, d.bucket);
}

// Unknown / abnormal brightness stays conservative: never 1 Hz.
TEST_F(AdfrBridgeTest, abnormalBrightnessIsConservative) {
  SetFrameInterval(100000000);

  // level 0 = backlight off path -> 20 Hz protection floor.
  SetBrightnessNoResolve(0);
  SetArmed(MakePayload(1, 10), 10, 5900);
  Result d = Decide(6000);
  EXPECT_EQ(20u, d.bucket);

  // Out of range level.
  SetBrightnessNoResolve(5000);
  SetLastCommit(6400);
  d = Decide(6500);
  EXPECT_EQ(20u, d.bucket);

  // Abnormal runtime range (max <= min).
  SetBrightnessRange(1.0f, 1.0f);
  SetBrightnessNoResolve(100);
  SetLastCommit(6900);
  d = Decide(7000);
  EXPECT_EQ(20u, d.bucket);
}

// Failed atomic commits do not arm the floor; the retry budget eventually
// falls back to the recovery protection.
TEST_F(AdfrBridgeTest, failedCommitDoesNotArm) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);  // >70 nit: floor band applied (1 Hz allowed)
  SetNotArmed();
  SetLastCommit(5900);
  const Result d = Decide(6000);
  EXPECT_EQ(1u, d.bucket);

  pending_bucket_ = d.bucket;
  CommitResult(false);
  CommitResult(false);
  CommitResult(false);
  EXPECT_FALSE(Armed());
}

// InvalidateAdfr bumps the epoch, so a commit result carrying the old epoch
// cannot arm the new epoch's state.
TEST_F(AdfrBridgeTest, staleEpochCommitIgnored) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetNotArmed();
  SetLastCommit(5900);
  const Result d = Decide(6000);
  const uint64_t old_epoch = pending_epoch_;

  Invalidate("test");
  // A commit result that still carries the old epoch arrives late.
  CommitStaleEpoch(old_epoch, d.bucket);
  EXPECT_FALSE(Armed());
}

// Unknown brightness never reaches 1 Hz even when the predicted interval
// itself asks for 1 Hz (backlight off / out-of-range / abnormal range).
TEST_F(AdfrBridgeTest, unknownBrightnessClampsToIdleFloor) {
  SetFrameInterval(1000000000);  // 1 Hz request -> 1 Hz bucket
  SetArmed(MakePayload(1, 10), 10, 5900);

  // level 0 = backlight off path -> 20 Hz protection floor.
  SetBrightnessNoResolve(0);
  Result d = Decide(6000);
  EXPECT_EQ(20u, d.bucket);

  // Out of range level.
  SetBrightnessNoResolve(5000);
  SetLastCommit(6400);
  d = Decide(6500);
  EXPECT_EQ(20u, d.bucket);

  // Abnormal runtime range (max <= min).
  SetBrightnessRange(1.0f, 1.0f);
  SetBrightnessNoResolve(100);
  SetLastCommit(6900);
  d = Decide(7000);
  EXPECT_EQ(20u, d.bucket);
}

// A max_brightness read failure must make the brightness unknown: the 255.0f
// default must not be used for normalization (a 4094-scale level would look
// like >70 nit and open 1 Hz).
TEST_F(AdfrBridgeTest, maxBrightnessReadFailureIsUnknown) {
  SetFrameInterval(100000000);  // idle 10 Hz cadence

  // With a valid max the >70 nit band would open 1 Hz (control). Deepening
  // needs the candidate to persist for 80 ms first.
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 10), 10, 5900);
  Result d = Decide(6000);
  EXPECT_EQ(kActionSkip, d.action);
  EXPECT_EQ("skip:candidate", d.reason);
  d = Decide(6080);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(1u, d.bucket);
  CommitResult(true);

  // max read failed: the legacy 255.0f default is still in the struct but
  // must be treated as unknown brightness -> no 1 Hz, stays at >= 10 Hz.
  SetMaxBrightnessValid(false);
  SetBrightnessNoResolve(3000);
  d = Frame(6500);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(20u, d.bucket);
}

// The brightness level queued in this same atomic commit (DRM property path)
// takes part in the decision: a sudden darkening must raise the floor in
// that same commit even if no further frame is presented afterwards.
TEST_F(AdfrBridgeTest, pendingDarkeningRaisesFloorInSameCommit) {
  SetFrameInterval(100000000);  // idle 10 Hz cadence
  SetBrightness(3000, 1000);    // >70 nit: 1 Hz allowed
  SetArmed(MakePayload(1, 1), 1, 5900);
  SetLastCommit(5900);

  // The next SetPanelBrightness(1300) only caches the level for the atomic
  // commit; the decision runs before the commit.
  QueueBrightnessProperty(1300);  // 50..70 nit -> floor 10 Hz
  const Result d = Decide(6000);
  EXPECT_EQ(10u, d.bucket);
}

// A pending brightness that makes the brightness unknown (backlight off or
// out of range) also protects in the same commit.
TEST_F(AdfrBridgeTest, pendingUnknownBrightnessRaisesFloorInSameCommit) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 1), 1, 5900);
  SetLastCommit(5900);

  QueueBrightnessProperty(0);  // backlight off path -> 20 Hz protection floor
  const Result d = Decide(6000);
  EXPECT_EQ(20u, d.bucket);
}

// A pending brighter level must not loosen the floor before the actual write
// succeeds: the old (darker) band stays in force for this commit.
TEST_F(AdfrBridgeTest, pendingBrighteningDoesNotLoosenBeforeCommit) {
  SetFrameInterval(100000000);
  SetBrightness(1300, 1000);  // 50..70 nit -> floor 10 Hz
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  QueueBrightnessProperty(3000);  // >70 nit queued, not committed yet
  const Result d = Decide(6000);
  EXPECT_EQ(10u, d.bucket);
}

// Start from the real initial unknown band; do not use SetBrightness(), which
// intentionally pre-stabilizes its input and would hide a delayed first raise.
TEST_F(AdfrBridgeTest, firstDimBrightnessRaisesUnknownFloorImmediately) {
  SetFrameInterval(100000000);
  SetArmed(MakePayload(1, 20), 20, 900);
  SetBrightnessNoResolve(100);  // <=20 nit -> 120 Hz, not unknown's 20 Hz
  const Result d = Frame(1000);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(120u, d.bucket);
}

TEST_F(AdfrBridgeTest, firstLowBrightnessRaisesUnknownFloorImmediately) {
  SetFrameInterval(100000000);
  SetArmed(MakePayload(1, 20), 20, 900);
  SetBrightnessNoResolve(1100);  // 20..50 nit -> 30 Hz
  const Result d = Frame(1000);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(30u, d.bucket);
}

TEST_F(AdfrBridgeTest, pendingDimBrightnessRaisesUnknownFloorInSameCommit) {
  SetFrameInterval(100000000);
  SetArmed(MakePayload(1, 20), 20, 900);
  QueueBrightnessProperty(100);
  const Result d = Decide(1000);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(120u, d.bucket);
}

TEST_F(AdfrBridgeTest, pendingLowBrightnessRaisesUnknownFloorInSameCommit) {
  SetFrameInterval(100000000);
  SetArmed(MakePayload(1, 20), 20, 900);
  QueueBrightnessProperty(1100);
  const Result d = Decide(1000);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(30u, d.bucket);
}

TEST_F(AdfrBridgeTest, firstMidBrightnessRequiresFullBrighteningAndDeepenHolds) {
  SetFrameInterval(100000000);
  SetArmed(MakePayload(1, 20), 20, 900);
  SetBrightnessNoResolve(1300);  // 50..70 nit -> 10 Hz
  EXPECT_EQ(20u, Frame(1000).bucket);
  EXPECT_EQ(20u, Frame(1299).bucket);
  EXPECT_EQ("skip:candidate", Frame(1300).reason);
  EXPECT_EQ(20u, ArmedBucket());
  EXPECT_EQ("skip:confirm", Frame(1379).reason);
  const Result d = Frame(1380);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(10u, d.bucket);
}

TEST_F(AdfrBridgeTest, firstBrightBrightnessRequiresFullBrighteningAndDeepenHolds) {
  SetFrameInterval(100000000);
  SetArmed(MakePayload(1, 20), 20, 900);
  SetBrightnessNoResolve(3000);  // >70 nit -> 1 Hz
  EXPECT_EQ(20u, Frame(1000).bucket);
  EXPECT_EQ(20u, Frame(1299).bucket);
  EXPECT_EQ("skip:candidate", Frame(1300).reason);
  EXPECT_EQ(20u, ArmedBucket());
  EXPECT_EQ("skip:confirm", Frame(1379).reason);
  const Result d = Frame(1380);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(1u, d.bucket);
}

TEST_F(AdfrBridgeTest, nominalFrameInterruptsDeepenCandidateContinuity) {
  SetBrightness(3000, 900);
  SetArmed(MakePayload(1, 120), 120, 900);
  SetFrameInterval(100000000);
  EXPECT_EQ("skip:candidate", Frame(1000).reason);

  // No property needs writing for this keep, but the low target stopped.
  SetFrameInterval(8333333);
  EXPECT_EQ("keep:nominal", Frame(1020).reason);
  SetFrameInterval(100000000);
  EXPECT_EQ("skip:candidate", Frame(1100).reason);
  EXPECT_EQ("skip:confirm", Frame(1179).reason);
  const Result d = Frame(1180);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(1u, d.bucket);
}

TEST_F(AdfrBridgeTest, missingIntervalInterruptsDeepenCandidateContinuity) {
  SetBrightness(3000, 900);
  SetArmed(MakePayload(1, 120), 120, 900);
  SetFrameInterval(100000000);
  EXPECT_EQ("skip:candidate", Frame(1000).reason);

  SetFrameInterval(0);
  EXPECT_EQ("keep:no_interval", Frame(1020).reason);
  SetFrameInterval(100000000);
  EXPECT_EQ("skip:candidate", Frame(1100).reason);
  EXPECT_EQ("skip:confirm", Frame(1179).reason);
  const Result d = Frame(1180);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(1u, d.bucket);
}

TEST_F(AdfrBridgeTest, pendingUnknownBrightnessPreservesStricterDimFloor) {
  SetFrameInterval(100000000);
  SetBrightnessNoResolve(100);
  SetArmed(MakePayload(1, 120), 120, 900);
  QueueBrightnessProperty(0);
  const Result d = Decide(1000);
  EXPECT_EQ(kActionKeep, d.action);
  EXPECT_EQ(120u, d.bucket);
}

TEST_F(AdfrBridgeTest, pendingUnknownBrightnessPreservesStricterLowFloor) {
  SetFrameInterval(100000000);
  SetBrightnessNoResolve(1100);
  SetArmed(MakePayload(1, 30), 30, 900);
  QueueBrightnessProperty(5000);  // invalid range must not replace 30 with 20
  const Result d = Decide(1000);
  EXPECT_EQ(kActionKeep, d.action);
  EXPECT_EQ(30u, d.bucket);
}

// In-display fingerprint (FOD) active on a 10 Hz idle cadence must not open
// 1 Hz. The release protection window is counted from the release edge.
TEST_F(AdfrBridgeTest, fodActiveBlocksOneHzOnIdleCadence) {
  SetFrameInterval(100000000);  // SF idle 10 Hz
  SetBrightness(3000, 1000);    // >70 nit would allow 1 Hz
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  SetFodPressedPresent(true);
  // FOD press uses the explicit 60 Hz protection window.
  Result d = Frame(6000);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(60u, d.bucket);

  // Release: the 60 Hz floor holds for 500 ms after the release edge.
  SetFodPressedPresent(false);
  d = Frame(6500);  // release edge at 6500 -> protected until 7000
  EXPECT_EQ(60u, d.bucket);

  d = Frame(6900);
  EXPECT_EQ(60u, d.bucket);

  // After the release window the brightness floor applies again (1 Hz),
  // but the deepening still needs the 80 ms confirmation.
  d = Decide(7000);
  EXPECT_EQ(kActionSkip, d.action);
  EXPECT_EQ("skip:candidate", d.reason);
  EXPECT_EQ(0u, d.bucket);
  d = Decide(7080);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ("set:deepen", d.reason);
  EXPECT_EQ(1u, d.bucket);
}

// FOD pressed at 120 Hz SF cadence (where every decision early-returns at the
// nominal path) and released after the cadence dropped to 10 Hz: the press
// must still be recorded so the release window is honoured.
TEST_F(AdfrBridgeTest, fodPressedAt120HzThenReleasedAtIdle) {
  SetBrightness(3000, 1000);

  // 120 Hz cadence: the nominal early return. The FOD press is recorded here.
  SetFrameInterval(8333333);
  SetFodPressedPresent(true);
  Result d = Frame(5000);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(120u, d.bucket);
  EXPECT_EQ("set:nominal", d.reason);

  // Healthy high cadence frames prevent this scenario from accidentally
  // testing the independent >500ms recovery-gap protection.
  Frame(5400);
  // Finger still pressed, SF drops to idle 10 Hz: lowering 120->60 must
  // still satisfy the same 80ms confirmation as any other deepening.
  SetFrameInterval(100000000);
  d = Frame(5600);
  EXPECT_EQ("skip:candidate", d.reason);
  d = Frame(5680);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(60u, d.bucket);

  // Release at 6000 -> protected until 6500.
  SetFodPressedPresent(false);
  d = Frame(6000);
  EXPECT_EQ(60u, d.bucket);
  d = Frame(6400);
  EXPECT_EQ(60u, d.bucket);

  // After the window: candidate + 80 ms confirm then 1 Hz is allowed.
  d = Frame(6500);
  EXPECT_EQ("skip:candidate", d.reason);
  d = Frame(6580);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(1u, d.bucket);
}

// A long press with no new frame does not shorten the release window: the
// window is counted from the release edge, not from the last press frame.
TEST_F(AdfrBridgeTest, fodReleaseWindowCountsFromReleaseEdge) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 60), 60, 5900);
  SetLastCommit(5900);

  SetFodPressedPresent(true);
  Result d = Frame(6000);
  EXPECT_EQ(60u, d.bucket);

  // No frame for a long time while the finger stays pressed.
  d = Frame(12000);
  EXPECT_EQ("set:recovery", d.reason);
  EXPECT_EQ(120u, d.bucket);
  // Only a fresh high-rate interval clears recovery. Resume healthy frames,
  // then confirm the lower FOD-active floor before releasing the finger.
  SetFrameInterval(8333333);
  Frame(12016);
  SetFrameInterval(100000000);
  EXPECT_EQ("skip:candidate", Frame(12100).reason);
  d = Frame(12180);
  EXPECT_EQ(60u, d.bucket);

  // Release at 12200: the window ends at 12700, regardless of the earlier
  // press timestamp or the long-gap recovery.
  SetFodPressedPresent(false);
  d = Frame(12200);
  EXPECT_EQ(60u, d.bucket);
  d = Frame(12400);
  EXPECT_EQ(60u, d.bucket);
  d = Frame(12600);
  EXPECT_EQ(60u, d.bucket);
  d = Frame(12699);
  EXPECT_EQ(60u, d.bucket);
  d = Frame(12700);
  EXPECT_EQ(kActionSkip, d.action);
  EXPECT_EQ("skip:candidate", d.reason);
  d = Frame(12780);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(1u, d.bucket);
}

// The UDFPS layer-name signal (used on builds without the fod_pressed flag)
// also blocks 1 Hz and uses the same release window.
TEST_F(AdfrBridgeTest, fodLayerNameBlocksOneHz) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  SetLayerName(0, "SurfaceView[UdfpsControllerOverlay](BLAST)#0");
  Result d = Frame(6000);
  EXPECT_EQ(60u, d.bucket);

  SetLayerName(0, "StatusBar");
  d = Frame(6500);  // release edge at 6500 -> protected until 7000
  EXPECT_EQ(60u, d.bucket);
  EXPECT_EQ(60u, Frame(6900).bucket);

  d = Frame(7000);
  EXPECT_EQ("skip:candidate", d.reason);
  d = Frame(7080);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(1u, d.bucket);
}

// HDR content present must not open 1 Hz.
TEST_F(AdfrBridgeTest, hdrPresentBlocksOneHz) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  SetHdrPresent(true);
  Result d = Frame(6000);
  EXPECT_EQ(60u, d.bucket);

  SetHdrPresent(false);
  d = Frame(6500);
  EXPECT_EQ(kActionSkip, d.action);
  EXPECT_EQ("skip:candidate", d.reason);
  // The release has no FOD hold, but HBM is confirmed after two successful
  // frames and the resulting lower bucket still needs 80ms to persist.
  Frame(6520);
  d = Frame(6540);
  EXPECT_EQ("skip:candidate", d.reason);
  d = Frame(6620);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ("set:deepen", d.reason);
  EXPECT_EQ(1u, d.bucket);
}

// FOD must not lower a stricter brightness floor: the final floor is the max
// of content, brightness and protection floors, never one replacing another.
// <=20 nit keeps nominal 120 Hz even while the fingerprint is pressed.
TEST_F(AdfrBridgeTest, fodDoesNotLoseStrictBrightnessFloor) {
  SetFrameInterval(100000000);  // idle 10 Hz
  SetBrightness(100, 1000);     // <=20 nit -> nominal floor
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  SetFodPressedPresent(true);
  const Result d = Frame(6000);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(120u, d.bucket);
}

// 20..50 nit must stay at >= 30 Hz while FOD is pressed (not drop to 10 Hz).
TEST_F(AdfrBridgeTest, fodKeepsBrightnessFloorAtLeast30Hz) {
  SetFrameInterval(100000000);
  SetBrightness(1100, 1000);  // 20..50 nit -> 30 Hz floor
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  SetFodPressedPresent(true);
  const Result d = Frame(6000);
  EXPECT_EQ(60u, d.bucket);
}

// OFP HBM/LHBM actual state active (read through the mocked hbm_state reader):
// explicit protection floor (60 Hz), then restored to the brightness floor
// after HBM turns off (with the 80 ms deepening confirmation).
TEST_F(AdfrBridgeTest, ofpHbmActiveProtectsAndRecovers) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);  // >70 nit would allow 1 Hz
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  SetOfpHbmState(true, true, 0);  // HBM active, sampled
  Result d = Frame(6000);
  EXPECT_EQ(60u, d.bucket);

  SetOfpHbmState(true, false, 0);  // HBM off, sampled
  d = Frame(6500);
  EXPECT_EQ(kActionSkip, d.action);
  EXPECT_EQ("skip:candidate", d.reason);
  d = Frame(6580);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(1u, d.bucket);
}

// HBM state that changes without a brightness request is picked up by the
// bounded low-frequency re-sample (the mocked reader returns it on the next
// sample).
TEST_F(AdfrBridgeTest, ofpHbmStateChangeWithoutBrightnessRequest) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);
  SetOfpHbmState(true, false, 5000);

  // The reader now reports HBM active; no brightness change happens.
  SetOfpHbmReader(true, true);
  Result d = Frame(6000);  // resample due (1000 ms since 5000)
  EXPECT_EQ(60u, d.bucket);
  EXPECT_EQ(60u, Frame(6500).bucket);
  EXPECT_EQ(60u, Frame(6900).bucket);

  // The reader now reports HBM off.
  SetOfpHbmReader(true, false);
  d = Frame(7000);  // resample due, with no gap in successful presents
  EXPECT_EQ(kActionSkip, d.action);
  EXPECT_EQ("skip:candidate", d.reason);
  d = Frame(7080);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(1u, d.bucket);
}

// Unknown OFP/HBM state (node missing/unreadable) must stay conservative.
TEST_F(AdfrBridgeTest, unknownOfpHbmStateIsConservative) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  SetOfpHbmReader(false, false);  // node missing
  const Result d = Frame(6000);
  EXPECT_EQ(20u, d.bucket);
}

// The manual hbm_mode node (hbm) is not the actual state: a "0" there must
// not be treated as known-off. Only the hbm_state reader decides.
TEST_F(AdfrBridgeTest, manualHbmModeZeroDoesNotMeanOff) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  // hbm_state reader says active (LHBM active while hbm_mode would read 0).
  SetOfpHbmState(true, true, 0);
  const Result d = Frame(6000);
  EXPECT_EQ(60u, d.bucket);
}

// Power/epoch invalidation drops the stale HBM state: after an OFF/DOZE->ON
// cycle the old known-off must not directly open 1 Hz (the HBM/OFP state is
// unknown until re-sampled).
TEST_F(AdfrBridgeTest, epochInvalidationDropsHbmState) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);
  SetOfpHbmState(true, false, 5900);

  const int reads_before = HbmReadCount();
  Invalidate("panel_power_off");
  EXPECT_EQ(0u, HbmSampleTime());
  EXPECT_FALSE(HbmStateKnown());
  // The reader is unavailable after the power cycle (node not readable yet).
  SetOfpHbmReader(false, false);
  SetLastCommit(5900);
  const Result d = Frame(6000);
  EXPECT_EQ(20u, d.bucket);
  // Both the first new-epoch decision and its successful commit sample the
  // reader; the old timestamp must not suppress the first read.
  EXPECT_EQ(reads_before + 2, HbmReadCount());
  EXPECT_FALSE(HbmStateKnown());
}

// A FOD/HDR edge can be visible to the decision before the actual kernel HBM
// state changes. Sample again on successful commits, even if no QSYNC
// property was needed, and protect while that finite confirmation is pending.
TEST_F(AdfrBridgeTest, hbmTransitionIsResampledAfterSuccessfulCommit) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 60), 60, 5900);
  SetOfpHbmState(true, false, 5900);
  SetHdrPresent(true);
  const int reads_before = HbmReadCount();
  const Result d = Decide(6000);
  EXPECT_EQ(kActionKeep, d.action);
  EXPECT_EQ(60u, d.bucket);
  EXPECT_EQ(reads_before + 1, HbmReadCount());
  EXPECT_EQ(2u, HbmConfirmCommits());

  // The actual state changes after the pre-commit sample. A failed commit
  // must neither confirm it nor spend the bounded successful-commit budget.
  SetOfpHbmReader(true, true);
  CompleteFrame(false, Epoch());
  EXPECT_EQ(reads_before + 1, HbmReadCount());
  EXPECT_EQ(2u, HbmConfirmCommits());
  CompleteFrame(true, Epoch());
  EXPECT_EQ(reads_before + 2, HbmReadCount());
  EXPECT_TRUE(HbmActive());
  EXPECT_EQ(1u, HbmConfirmCommits());
  Frame(6016);
  EXPECT_EQ(reads_before + 3, HbmReadCount());
  EXPECT_EQ(0u, HbmConfirmCommits());
  Frame(6032);
  EXPECT_EQ(reads_before + 3, HbmReadCount());
}

TEST_F(AdfrBridgeTest, staleCommitCannotConfirmNewEpochHbm) {
  SetOfpHbmState(true, false, 5900);
  const uint64_t old_epoch = Epoch();
  Invalidate("test_epoch");
  const int reads_before = HbmReadCount();
  CompleteFrame(true, old_epoch);
  EXPECT_EQ(reads_before, HbmReadCount());
  EXPECT_FALSE(HbmStateKnown());
  EXPECT_EQ(2u, HbmConfirmCommits());
}

TEST_F(AdfrBridgeTest, knownOffBeforeCommitCannotBypassEpochConfirmation) {
  FakeAtomicReq fake;
  SetDrmAtomicReq(&fake);
  SetFrameInterval(100000000);
  Invalidate("test_epoch");
  SetBrightness(3000, 600);  // brightness already permits 1 Hz
  SetOfpHbmState(true, false, 600);  // only a pre-commit known-off sample

  QsyncFrame(700);
  EXPECT_EQ(20u, ArmedBucket());
  EXPECT_EQ(MakePayload(1, 20), fake.qsync_last_payload);
  EXPECT_EQ(1u, HbmConfirmCommits());
  QsyncFrame(800);
  EXPECT_EQ(20u, ArmedBucket());
  EXPECT_EQ(0u, HbmConfirmCommits());

  QsyncFrame(900);  // confirmation is complete; start 1 Hz candidate
  EXPECT_EQ(20u, ArmedBucket());
  QsyncFrame(980);
  EXPECT_EQ(1u, ArmedBucket());
  EXPECT_EQ(MakePayload(1, 1), fake.qsync_last_payload);
}

// Brightness commit failure: the floor stays at the conservative protection
// floor (20 Hz) until a commit succeeds.
TEST_F(AdfrBridgeTest, brightnessCommitFailureKeepsConservativeFloor) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);  // >70 nit
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  SetPendingBrightness(100);  // pending <=20 nit -> nominal
  BrightnessCommitResult(false);  // commit failed
  EXPECT_TRUE(BrightnessCommitFailed());
  const Result d = Decide(6000);
  EXPECT_GE(d.bucket, 20u);

  SetPendingBrightness(100);
  BrightnessCommitResult(true);  // retry succeeded
  EXPECT_FALSE(BrightnessCommitFailed());
  EXPECT_EQ(100, AppliedBrightness());
  EXPECT_EQ(-1, PendingBrightness());
  EXPECT_FALSE(PendingBrightnessQueued());
}

// Brightness commit failure keeps the desired level pending for the next
// commit (applied snapshot not updated).
TEST_F(AdfrBridgeTest, brightnessCommitFailureKeepsDesiredPending) {
  SetPendingBrightness(1500);
  SetDesiredBrightness(1500);
  BrightnessCommitResult(false);
  EXPECT_EQ(1500, PendingBrightness());
  EXPECT_TRUE(PendingBrightnessQueued());
  EXPECT_EQ(-1, AppliedBrightness());
}

// A FOD layer that is not the last layer in the stack must still protect: the
// stack flag is OR-accumulated while building the layer stack and the layer
// name scan covers every layer, never only the last one.
TEST_F(AdfrBridgeTest, fodLayerNotLastStillProtects) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);

  layers_.hw_layers.resize(2);
  common_.frame_interval = 100000000;
  SetLayerName(0, "SurfaceView[UdfpsControllerOverlay](BLAST)#0");
  SetLayerName(1, "StatusBar");
  const Result d = Frame(6000);
  EXPECT_EQ(kActionSet, d.action);
  EXPECT_EQ(60u, d.bucket);

  // The flag path (fod_pressed_present) is stack-wide as well.
  SetLayerName(0, "SurfaceView");
  SetFodPressedPresent(true);
  const Result d2 = Decide(6500);
  EXPECT_EQ(60u, d2.bucket);
}

// The resend budget granted by InvalidateAdfr(): after invalidation the same
// nominal floor is written again on the next eligible frames — the first
// (kSet) and the second (kKeep resend) — and the third frame is a plain keep.
// Only a successful commit spends the budget. This exercises SetQsyncMinFps()
// (the kKeep early return used to make the budget unreachable).
TEST_F(AdfrBridgeTest, qsyncResendBudgetAfterInvalidate) {
  FakeAtomicReq fake;
  SetDrmAtomicReq(&fake);
  SetFrameInterval(100000000);  // idle 10 Hz
  SetBrightness(3000, 1000);    // >70 nit
  Invalidate("test");
  SetQsyncAvailable(true);

  // Frame 1: kSet (raise to the brightness floor), commit succeeds.
  QsyncFrame(1000);
  EXPECT_EQ(1, fake.qsync_add_count);
  EXPECT_TRUE(QsyncArmed());

  // Frame 2: kKeep but the resend budget is still positive -> written again.
  QsyncFrame(1100);
  EXPECT_EQ(2, fake.qsync_add_count);

  // Frame 3: budget exhausted -> no write.
  QsyncFrame(1200);
  EXPECT_EQ(2, fake.qsync_add_count);
}

// Same budget with no predicted interval (the keep:no_interval path).
TEST_F(AdfrBridgeTest, qsyncResendBudgetNoInterval) {
  FakeAtomicReq fake;
  SetDrmAtomicReq(&fake);
  SetFrameInterval(0);  // no interval -> nominal
  Invalidate("test");
  SetQsyncAvailable(true);

  QsyncFrame(1000);  // kSet nominal
  EXPECT_EQ(1, fake.qsync_add_count);
  QsyncFrame(1100);  // keep:no_interval -> resend
  EXPECT_EQ(2, fake.qsync_add_count);
  QsyncFrame(1200);  // budget spent -> no write
  EXPECT_EQ(2, fake.qsync_add_count);
}

// The same finite resend budget also works on a stable low bucket (1 Hz).
// Prepare brightness/HBM while the connector property is unavailable, then
// verify the exact payload when the bridge becomes eligible.
TEST_F(AdfrBridgeTest, qsyncResendBudgetStableLowBucket) {
  FakeAtomicReq fake;
  SetDrmAtomicReq(&fake);
  SetFrameInterval(100000000);  // idle 10 Hz
  Invalidate("test");
  SetBrightness(3000, 600);    // stable after invalidation, not before it
  SetQsyncAvailable(false);
  QsyncFrame(700);
  QsyncFrame(800);
  EXPECT_EQ(0, fake.qsync_add_count);
  EXPECT_EQ(0u, HbmConfirmCommits());
  EXPECT_FALSE(QsyncArmed());
  SetQsyncAvailable(true);

  QsyncFrame(900);  // first eligible request arms 1 Hz
  EXPECT_EQ(1, fake.qsync_add_count);
  EXPECT_EQ(MakePayload(1, 1), fake.qsync_last_payload);
  EXPECT_EQ(1u, ArmedBucket());
  QsyncFrame(1000);  // keep:same -> resend (budget 1 -> 0)
  EXPECT_EQ(2, fake.qsync_add_count);
  EXPECT_EQ(MakePayload(1, 1), fake.qsync_last_payload);
  QsyncFrame(1100);  // keep:same -> budget spent, no write
  EXPECT_EQ(2, fake.qsync_add_count);
  EXPECT_EQ(1u, ArmedBucket());
}

// A failed property add or a failed commit must not spend the resend budget.
TEST_F(AdfrBridgeTest, qsyncResendBudgetFailureDoesNotSpend) {
  FakeAtomicReq fake;
  SetDrmAtomicReq(&fake);
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  Invalidate("test");
  SetQsyncAvailable(true);

  // Frame 1: add fails -> nothing queued, budget untouched (still 2).
  fake.qsync_add_property_result = -EINVAL;
  QsyncFrame(1000);
  EXPECT_EQ(0, fake.qsync_add_count);
  EXPECT_FALSE(QsyncArmed());
  fake.qsync_add_property_result = 0;

  // Frame 2: add succeeds but the commit fails -> armed stays false, budget
  // untouched.
  QsyncFrame(1080, /*commit_ok=*/false);
  EXPECT_FALSE(QsyncArmed());

  // Frame 3: add succeeds, commit succeeds -> armed, budget 2 -> 1.
  QsyncFrame(1160);
  EXPECT_TRUE(QsyncArmed());
  // Frame 4: keep -> resend using the remaining budget (1 -> 0).
  QsyncFrame(1240);
  EXPECT_EQ(3, fake.qsync_add_count);
}

TEST_F(AdfrBridgeTest, isolatedCommitFailuresDoNotAccumulateAcrossHealthyUnqueuedFrames) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);

  for (uint64_t failed_ms : {1100u, 1300u, 1500u}) {
    QsyncFrame(failed_ms, /*commit_ok=*/false);
    EXPECT_EQ(1u, QsyncCommitFailureCount());
    EXPECT_FALSE(QsyncProtected());
    QsyncFrame(failed_ms + 100);
    EXPECT_EQ(0u, QsyncCommitFailureCount());
    EXPECT_FALSE(QsyncProtected());
    EXPECT_EQ(1u, ArmedBucket());
  }
  // These keeps never needed a property, so success was handled by the
  // no-queued branch instead of re-arming/resetting through a new request.
  EXPECT_EQ(2, fake.qsync_add_count);
}

TEST_F(AdfrBridgeTest, consecutiveCommitFailuresStillTriggerRecovery) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);

  QsyncFrame(1100, /*commit_ok=*/false);
  QsyncFrame(1200, /*commit_ok=*/false);
  EXPECT_EQ(2u, QsyncCommitFailureCount());
  EXPECT_FALSE(QsyncProtected());
  QsyncFrame(1300, /*commit_ok=*/false);
  EXPECT_EQ(3u, QsyncCommitFailureCount());
  EXPECT_TRUE(QsyncProtected());
  EXPECT_EQ(1u, ArmedBucket());

  // The total gap is only 400ms: this nominal request comes from the
  // unchanged three-failure threshold, not the independent 500ms gap rule.
  QsyncFrame(1400);
  EXPECT_EQ(120u, ArmedBucket());
  EXPECT_EQ(MakePayload(1, 120), fake.qsync_last_payload);
  EXPECT_EQ(3, fake.qsync_add_count);
  EXPECT_EQ(0u, QsyncCommitFailureCount());
}

TEST_F(AdfrBridgeTest, addFailuresSurviveHealthyUnqueuedFramesUntilQueuedSuccess) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);
  SetBrightnessNoResolve(1300);  // raise 1 -> 10 Hz on this frame
  fake.qsync_add_property_result = -EINVAL;

  for (uint32_t attempt = 1; attempt <= 3; ++attempt) {
    QsyncFrame(1000 + attempt * 100);
    EXPECT_EQ(attempt, QsyncAddFailureCount());
    EXPECT_EQ(0u, QsyncCommitFailureCount());
    EXPECT_FALSE(QsyncProtected());  // add failure alone adds no new policy
    EXPECT_EQ(1u, ArmedBucket());
  }
  EXPECT_EQ(2, fake.qsync_add_count);

  fake.qsync_add_property_result = 0;
  QsyncFrame(1400);
  EXPECT_EQ(10u, ArmedBucket());
  EXPECT_EQ(MakePayload(1, 10), fake.qsync_last_payload);
  EXPECT_EQ(3, fake.qsync_add_count);
  EXPECT_EQ(0u, QsyncAddFailureCount());
  EXPECT_EQ(0u, QsyncCommitFailureCount());
}

// The AA569 bucket tables / brightness map are panel specific: another panel
// name (or an empty one) is not eligible.
TEST_F(AdfrBridgeTest, nonAa569PanelSkips) {
  SetFrameInterval(100000000);
  SetBrightness(3000, 1000);
  SetArmed(MakePayload(1, 10), 10, 5900);
  SetLastCommit(5900);
  SetPanelName("AE010 some other panel");
  const Result d = Decide(6000);
  EXPECT_EQ(kActionSkip, d.action);
  EXPECT_EQ("skip:ineligible", d.reason);
}

// SetPanelBrightness -> Validate -> Commit -> GetPanelBrightness on the DRM
// brightness property path: Validate (TEST_ONLY) checks the property but must
// not consume the request nor update the applied level; only the successful
// commit applies it.
TEST_F(AdfrBridgeTest, drmBrightnessValidateThenCommit) {
  FakeAtomicReq fake;
  EnableBrightnessDrmProp(&fake);

  ASSERT_EQ(sdm::kErrorNone, DoSetPanelBrightness(1500));
  EXPECT_EQ(1500, CachedBrightness());
  EXPECT_EQ(-1, GetPanelBrightnessLevel());  // not applied yet

  // Validate sees the property in its TEST_ONLY request, then resets the DRM
  // request cursor. The desired brightness remains queued for the real commit.
  EXPECT_EQ(sdm::kErrorNone, DoValidate());
  EXPECT_EQ(1500, fake.validated_brightness);
  EXPECT_EQ(-1, fake.request_brightness);
  EXPECT_EQ(1, fake.validate_count);
  EXPECT_EQ(1, fake.brightness_add_count);
  EXPECT_EQ(1500, CachedBrightness());
  EXPECT_EQ(-1, CurrentBrightness());
  EXPECT_EQ(-1, GetPanelBrightnessLevel());

  // A second Validate (or an atomic Commit whose SetupAtomic re-adds the
  // property) must still carry the brightness: it was not consumed.
  EXPECT_EQ(sdm::kErrorNone, DoValidate());
  EXPECT_EQ(1500, fake.validated_brightness);
  EXPECT_EQ(-1, fake.request_brightness);
  EXPECT_EQ(2, fake.brightness_add_count);

  // Commit carries the property and applies it on success.
  EXPECT_EQ(sdm::kErrorNone, DoCommit());
  EXPECT_EQ(1500, fake.committed_brightness);
  EXPECT_EQ(3, fake.brightness_add_count);
  EXPECT_EQ(1500, CurrentBrightness());
  EXPECT_EQ(-1, CachedBrightness());
  EXPECT_EQ(1500, GetPanelBrightnessLevel());
}

// A failed atomic commit carries the property but does not apply it: the
// queued level stays for the next commit and GetPanelBrightness still reports
// the previous applied level.
TEST_F(AdfrBridgeTest, drmBrightnessCommitFailureKeepsPending) {
  FakeAtomicReq fake;
  EnableBrightnessDrmProp(&fake);

  ASSERT_EQ(sdm::kErrorNone, DoSetPanelBrightness(1000));
  fake.commit_result = -1;
  EXPECT_NE(sdm::kErrorNone, DoCommit());
  EXPECT_EQ(1000, fake.committed_brightness);
  EXPECT_EQ(-1, CurrentBrightness());
  EXPECT_EQ(1000, CachedBrightness());

  // Next commit re-sends the queued level and applies it.
  fake.commit_result = 0;
  EXPECT_EQ(sdm::kErrorNone, DoCommit());
  EXPECT_EQ(1000, fake.committed_brightness);
  EXPECT_EQ(1000, CurrentBrightness());
  EXPECT_EQ(-1, CachedBrightness());
}

// A brightness property that cannot be added (negative errno) must not be
// reported as applied; the queued level is retried on the next commit.
TEST_F(AdfrBridgeTest, drmBrightnessAddPropertyFailureRetries) {
  FakeAtomicReq fake;
  EnableBrightnessDrmProp(&fake);

  ASSERT_EQ(sdm::kErrorNone, DoSetPanelBrightness(1200));
  fake.add_property_result = -EINVAL;
  EXPECT_EQ(sdm::kErrorNone, DoCommit());
  EXPECT_EQ(-1, CurrentBrightness());
  EXPECT_EQ(1200, CachedBrightness());

  fake.add_property_result = 0;
  EXPECT_EQ(sdm::kErrorNone, DoCommit());
  EXPECT_EQ(1200, CurrentBrightness());
  EXPECT_EQ(-1, CachedBrightness());
}

// The power NullCommit paths (PowerOn/PowerOff/Doze/DozeSuspend) may carry
// the queued brightness property too. On success the applied level and the
// derived snapshot/pending advance exactly like the normal atomic commit, and
// the next normal commit does not mis-report a failure.
TEST_F(AdfrBridgeTest, powerNullCommitBrightnessSuccess) {
  FakeAtomicReq fake;
  EnableBrightnessDrmProp(&fake);

  ASSERT_EQ(sdm::kErrorNone, DoSetPanelBrightness(1500));
  EXPECT_EQ(1500, CachedBrightness());

  ASSERT_EQ(sdm::kErrorNone, DoPowerOn());
  EXPECT_EQ(1500, CurrentBrightness());
  EXPECT_EQ(-1, CachedBrightness());
  EXPECT_EQ(1500, AppliedBrightness());
  EXPECT_EQ(-1, PendingBrightness());
  EXPECT_FALSE(PendingBrightnessQueued());

  // A following normal commit (no brightness queued) must not mark a failure.
  EXPECT_EQ(sdm::kErrorNone, DoCommit());
  EXPECT_FALSE(BrightnessCommitFailed());

  // PowerOff path with a new brightness.
  ASSERT_EQ(sdm::kErrorNone, DoSetPanelBrightness(800));
  ASSERT_EQ(sdm::kErrorNone, DoPowerOff());
  EXPECT_EQ(800, CurrentBrightness());
  EXPECT_EQ(800, AppliedBrightness());
  EXPECT_FALSE(PendingBrightnessQueued());

  // Doze path with a new brightness (requires the OFF power mode, set above).
  ASSERT_EQ(sdm::kErrorNone, DoSetPanelBrightness(900));
  ASSERT_EQ(sdm::kErrorNone, DoDoze());
  EXPECT_EQ(900, CurrentBrightness());
  EXPECT_EQ(900, AppliedBrightness());
  EXPECT_FALSE(PendingBrightnessQueued());

  // DozeSuspend path with a new brightness.
  ASSERT_EQ(sdm::kErrorNone, DoSetPanelBrightness(700));
  ASSERT_EQ(sdm::kErrorNone, DoDozeSuspend());
  EXPECT_EQ(700, CurrentBrightness());
  EXPECT_EQ(700, AppliedBrightness());
  EXPECT_FALSE(PendingBrightnessQueued());
}

// A failed power NullCommit must not advance the applied level/snapshot; the
// queued level stays pending and is retried by the next commit.
TEST_F(AdfrBridgeTest, powerNullCommitBrightnessFailure) {
  FakeAtomicReq fake;
  EnableBrightnessDrmProp(&fake);
  ASSERT_EQ(sdm::kErrorNone, DoSetPanelBrightness(1500));

  fake.commit_result = -1;
  EXPECT_NE(sdm::kErrorNone, DoPowerOn());
  EXPECT_EQ(-1, CurrentBrightness());
  EXPECT_EQ(1500, CachedBrightness());
  EXPECT_EQ(-1, AppliedBrightness());
  EXPECT_TRUE(PendingBrightnessQueued());

  // The next normal commit re-sends and applies it.
  fake.commit_result = 0;
  EXPECT_EQ(sdm::kErrorNone, DoCommit());
  EXPECT_EQ(1500, CurrentBrightness());
  EXPECT_EQ(1500, AppliedBrightness());
  EXPECT_FALSE(PendingBrightnessQueued());
  EXPECT_FALSE(BrightnessCommitFailed());
}

// A brightness property that cannot be added on a power NullCommit path is
// not reported as applied; it is retried on the next commit.
TEST_F(AdfrBridgeTest, powerNullCommitBrightnessAddFailureRetries) {
  FakeAtomicReq fake;
  EnableBrightnessDrmProp(&fake);
  ASSERT_EQ(sdm::kErrorNone, DoSetPanelBrightness(1200));

  fake.add_property_result = -EINVAL;
  ASSERT_EQ(sdm::kErrorNone, DoPowerOn());
  EXPECT_EQ(-1, CurrentBrightness());
  EXPECT_EQ(1200, CachedBrightness());
  EXPECT_EQ(-1, AppliedBrightness());
  EXPECT_TRUE(PendingBrightnessQueued());

  fake.add_property_result = 0;
  EXPECT_EQ(sdm::kErrorNone, DoCommit());
  EXPECT_EQ(1200, CurrentBrightness());
  EXPECT_EQ(1200, AppliedBrightness());
  EXPECT_FALSE(PendingBrightnessQueued());
}

TEST_F(AdfrBridgeTest, idleSwitchAfterLongGapRetainsNominalThenSettles) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);
  SetFrameInterval(8333333);
  QsyncFrame(1100);
  SetFrameInterval(100000000);
  QsyncFrame(1700);
  ASSERT_TRUE(QsyncProtected());
  ASSERT_EQ(120u, ArmedBucket());
  ASSERT_EQ(1780u, RefreshDeadline());
  ASSERT_TRUE(RequestSettle(1780));
  QsyncFrame(1780);
  EXPECT_FALSE(QsyncProtected());
  EXPECT_EQ(120u, ArmedBucket());
  ASSERT_TRUE(RequestSettle(1860));
  QsyncFrame(1860);
  EXPECT_EQ(1u, ArmedBucket());
  EXPECT_EQ(0u, RefreshDeadline());
}

TEST_F(AdfrBridgeTest, newContentCancelsIdleEntryRecheck) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);
  SetFrameInterval(16666667);
  QsyncFrame(1100);
  SetFrameInterval(100000000);
  QsyncFrame(1700);
  ASSERT_TRUE(RequestSettle(1780));
  NewContent();
  QsyncFrame(1780);
  EXPECT_TRUE(QsyncProtected());
  EXPECT_EQ(120u, ArmedBucket());
  EXPECT_EQ(0u, RefreshDeadline());
}

TEST_F(AdfrBridgeTest, staticLastFrameFinishesDeepenWithoutIntermediateFrames) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);
  SetFrameInterval(16666667);
  QsyncFrame(1100);
  ASSERT_EQ(60u, ArmedBucket());
  SetFrameInterval(100000000);
  QsyncFrame(1200);
  ASSERT_EQ(1280u, RefreshDeadline());
  ASSERT_TRUE(RequestSettle(1280));
  QsyncFrame(1280);
  EXPECT_EQ(1u, ArmedBucket());
  EXPECT_EQ(0u, RefreshDeadline());
}

TEST_F(AdfrBridgeTest, holdExpiringDuringCommitStillSchedulesOneRedraw) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);
  SetFrameInterval(16666667);
  QsyncFrame(1100);
  SetFrameInterval(100000000);
  QsyncFrameReturningAt(1200, 1300);
  EXPECT_EQ(60u, ArmedBucket());
  ASSERT_EQ(1301u, RefreshDeadline());
  ASSERT_TRUE(RequestSettle(1301));
  QsyncFrame(1301);
  EXPECT_EQ(1u, ArmedBucket());
  EXPECT_EQ(0u, RefreshDeadline());
}

TEST_F(AdfrBridgeTest, staticFodReleaseCompletesAfter500MsWithoutRecovery) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);
  SetFodPressedPresent(true);
  QsyncFrame(1100);
  ASSERT_EQ(60u, ArmedBucket());
  SetFodPressedPresent(false);
  QsyncFrame(1200);
  // Two completed-fence confirmations and their final recompute are finite.
  for (int i = 0; i < 8 && RefreshDeadline() && RefreshDeadline() < 1700; ++i) {
    const uint64_t deadline = RefreshDeadline();
    ASSERT_TRUE(RequestSettle(deadline));
    QsyncFrame(deadline);
  }
  ASSERT_EQ(1700u, RefreshDeadline());
  ASSERT_TRUE(RequestSettle(1701));
  QsyncFrame(1701);
  EXPECT_FALSE(QsyncProtected());
  ASSERT_EQ(1781u, RefreshDeadline());
  ASSERT_TRUE(RequestSettle(1781));
  QsyncFrame(1781);
  EXPECT_EQ(1u, ArmedBucket());
}

TEST_F(AdfrBridgeTest, newContentCannotInheritLongGapSettleException) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);
  SetFodPressedPresent(true);
  QsyncFrame(1100);
  SetFodPressedPresent(false);
  QsyncFrame(1200);
  // Deliver a valid callback, then simulate fresh damage before its present.
  ArmRefresh(1700);
  ASSERT_TRUE(RequestSettle(1701));
  NewContent();
  QsyncFrame(1701);
  EXPECT_TRUE(QsyncProtected());
  EXPECT_EQ(120u, ArmedBucket());
}

TEST_F(AdfrBridgeTest, delayedStaticRedrawCanFinishAcrossRecoveryGap) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);
  SetFrameInterval(16666667);
  QsyncFrame(1100);
  SetFrameInterval(100000000);
  QsyncFrame(1200);
  ASSERT_EQ(1280u, RefreshDeadline());
  // The worker was delayed, but the ensuing normal redraw is timely and has
  // no new content. Only this one token can cross the long inactivity gap.
  ASSERT_TRUE(RequestSettle(1801));
  QsyncFrame(1801);
  EXPECT_FALSE(QsyncProtected());
  EXPECT_EQ(1u, ArmedBucket());
}

TEST_F(AdfrBridgeTest, staticBrightnessHoldFinishesWithFiniteRedraws) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);
  SetBrightness(100, 1000);
  QsyncFrame(1100);
  ASSERT_EQ(120u, ArmedBucket());
  QsyncBrightnessFrame(1200, 3000);
  int redraws = 0;
  while (RefreshDeadline() && redraws < 8) {
    const uint64_t deadline = RefreshDeadline();
    ASSERT_TRUE(RequestSettle(deadline));
    QsyncFrame(deadline);
    ++redraws;
  }
  EXPECT_LT(redraws, 8);
  EXPECT_EQ(0u, RefreshDeadline());
  EXPECT_EQ(1u, ArmedBucket());
}

TEST_F(AdfrBridgeTest, atomicReturnWithoutRetireDoesNotConfirmHbm) {
  FakeAtomicReq fake;
  SetDrmAtomicReq(&fake);
  SetFrameInterval(100000000);
  Invalidate("async_hbm");
  SetBrightness(3000, 600);
  SetOfpHbmState(true, false, 600);
  SetHbmCommitComplete(false);
  QsyncFrame(700);
  QsyncFrame(780);
  EXPECT_EQ(2u, HbmConfirmCommits());
  EXPECT_EQ(20u, ArmedBucket());
  SetHbmCommitComplete(true);
  QsyncFrame(860);
  QsyncFrame(940);
  EXPECT_EQ(0u, HbmConfirmCommits());
  QsyncFrame(1020);
  QsyncFrame(1100);
  EXPECT_EQ(1u, ArmedBucket());
}

TEST_F(AdfrBridgeTest, lostHbmMonitorCannotUseKnownOffSample) {
  FakeAtomicReq fake;
  ArmStableQsyncOneHz(&fake);
  HbmEvent(false);
  EXPECT_FALSE(HbmStateKnown());
  QsyncFrame(1100);
  EXPECT_EQ(20u, ArmedBucket());
  // Fresh readable zero alone does not establish a working monitor.
  QsyncFrame(2100);
  EXPECT_FALSE(HbmStateKnown());
  EXPECT_NE(1u, ArmedBucket());
}

TEST_F(AdfrBridgeTest, uncompletedHbmStopsAutomaticRefreshAttempts) {
  FakeAtomicReq fake;
  SetDrmAtomicReq(&fake);
  SetFrameInterval(100000000);
  Invalidate("late_fence");
  SetBrightness(3000, 600);
  SetHbmCommitComplete(false);
  QsyncFrame(700);
  int redraws = 0;
  while (RefreshDeadline() && redraws < 10) {
    const uint64_t deadline = RefreshDeadline();
    ASSERT_TRUE(RequestSettle(deadline));
    QsyncFrame(deadline);
    ++redraws;
  }
  EXPECT_LT(redraws, 10);
  EXPECT_EQ(0u, RefreshDeadline());
  EXPECT_EQ(2u, HbmConfirmCommits());
  EXPECT_EQ(20u, ArmedBucket());
}

}  // namespace sdm

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
