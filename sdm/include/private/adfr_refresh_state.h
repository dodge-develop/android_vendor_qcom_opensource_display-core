/* SPDX-License-Identifier: BSD-3-Clause-Clear */
#ifndef __ADFR_REFRESH_STATE_H__
#define __ADFR_REFRESH_STATE_H__

#include <cstdint>

namespace sdm {

// Accessed only while DisplayBase's worker mutex is held. A timer requests a
// normal composition; it never owns layers or submits a DRM request.
class AdfrRefreshState {
 public:
  void Cancel() {
    deadline_ms_ = 0;
    requested_ = false;
    redraw_ready_ = false;
  }

  void Reset(uint64_t epoch) {
    Cancel();
    epoch_ = epoch;
  }

  // New content invalidates both an armed deadline and an already delivered
  // refresh. Empty-damage redraws retain the content serial.
  void OnContent(bool changed) {
    if (changed) {
      ++content_serial_;
      Cancel();
    }
  }

  void OnFrameReady() { redraw_ready_ = requested_; }

  void Arm(uint64_t deadline_ms) {
    deadline_ms_ = deadline_ms;
    armed_serial_ = content_serial_;
  }

  uint64_t DeadlineMs() const { return requested_ ? 0 : deadline_ms_; }
  bool RefreshPending() const { return requested_; }

  bool RequestRefresh(uint64_t now_ms) {
    if (requested_ || deadline_ms_ == 0 || now_ms < deadline_ms_) {
      return false;
    }
    deadline_ms_ = 0;
    requested_ = true;
    redraw_ready_ = false;
    requested_ms_ = now_ms;
    return true;
  }

  // A single timely redraw with unchanged content can finish a hold across
  // the 500ms inactivity boundary. All normal policy guards still run. Late
  // callbacks and real content retain the usual recovery protection.
  bool ConsumeRefresh(uint64_t epoch, uint64_t now_ms) {
    if (requested_ && !redraw_ready_) {
      return false;  // A cached HAL commit is not the requested SF redraw.
    }
    const bool valid = requested_ && redraw_ready_ && epoch == epoch_ &&
                       armed_serial_ == content_serial_ &&
                       now_ms >= requested_ms_ && now_ms - requested_ms_ <= 250;
    requested_ = false;
    redraw_ready_ = false;
    return valid;
  }

 private:
  uint64_t epoch_ = 0;
  uint64_t content_serial_ = 0;
  uint64_t armed_serial_ = 0;
  uint64_t deadline_ms_ = 0;
  uint64_t requested_ms_ = 0;
  bool requested_ = false;
  bool redraw_ready_ = false;
};

}  // namespace sdm
#endif  // __ADFR_REFRESH_STATE_H__
