/* SPDX-License-Identifier: BSD-3-Clause-Clear */

#include "../../../include/private/adfr_refresh_state.h"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

namespace sdm {
namespace {

// These tests execute on the build host. They cover the deadline/token
// contract shared by the core worker and DAL, without simulating a successful
// DRM commit or claiming to validate the panel's physical refresh rate.
class AdfrRefreshStateTest : public testing::Test {
 protected:
  void SetUp() override { state_.Reset(kEpoch); }

  void RequestAt(uint64_t deadline_ms) {
    state_.Arm(deadline_ms);
    EXPECT_EQ(deadline_ms, state_.DeadlineMs());
    EXPECT_FALSE(state_.RequestRefresh(deadline_ms - 1));
    ASSERT_TRUE(state_.RequestRefresh(deadline_ms));
    EXPECT_EQ(0u, state_.DeadlineMs());
    EXPECT_TRUE(state_.RefreshPending());
  }

  void FinishRedraw(uint64_t now_ms) {
    state_.OnContent(false);
    state_.OnFrameReady();
    ASSERT_TRUE(state_.ConsumeRefresh(kEpoch, now_ms));
    EXPECT_FALSE(state_.RefreshPending());
    EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, now_ms));
  }

  static constexpr uint64_t kEpoch = 7;
  AdfrRefreshState state_;
};

TEST_F(AdfrRefreshStateTest, policyHoldDeadlinesFireAt80_300_500Ms) {
  for (const uint64_t hold_ms : std::array<uint64_t, 3>{80, 300, 500}) {
    SCOPED_TRACE(hold_ms);
    state_.Reset(kEpoch);
    RequestAt(1000 + hold_ms);
    FinishRedraw(1000 + hold_ms);
  }
}

TEST_F(AdfrRefreshStateTest, brightnessHoldThenDeepenUsesFiniteCallbacks) {
  // DAL supplies the hold deadlines. The worker does not need continuous
  // Frame()/Decide() calls between the last content frame and these callbacks.
  RequestAt(1300);
  FinishRedraw(1300);
  RequestAt(1380);
  FinishRedraw(1380);
  EXPECT_EQ(0u, state_.DeadlineMs());
  EXPECT_FALSE(state_.RequestRefresh(1000000));
}

TEST_F(AdfrRefreshStateTest, fodReleaseThenDeepenCrossesInactivityBoundary) {
  RequestAt(1500);
  FinishRedraw(1501);
  RequestAt(1581);
  FinishRedraw(1581);
  EXPECT_FALSE(state_.RequestRefresh(1000000));
}

TEST_F(AdfrRefreshStateTest, callbackIsRequestedOnlyOnceWithoutPollingCommits) {
  RequestAt(1080);
  for (const uint64_t now_ms : std::array<uint64_t, 4>{1080, 1081, 1200, 2000}) {
    EXPECT_FALSE(state_.RequestRefresh(now_ms));
  }
  EXPECT_TRUE(state_.RefreshPending());
  EXPECT_EQ(0u, state_.DeadlineMs());
}

TEST_F(AdfrRefreshStateTest, newContentBeforeDeadlineCancelsOldWork) {
  state_.Arm(1300);
  state_.OnContent(true);
  EXPECT_EQ(0u, state_.DeadlineMs());
  EXPECT_FALSE(state_.RequestRefresh(1300));
  EXPECT_FALSE(state_.RefreshPending());
  state_.OnFrameReady();
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1300));
}

TEST_F(AdfrRefreshStateTest, newContentAfterCallbackCancelsOldWork) {
  RequestAt(1300);
  state_.OnContent(true);
  state_.OnFrameReady();
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1301));
  EXPECT_FALSE(state_.RefreshPending());
  EXPECT_EQ(0u, state_.DeadlineMs());
}

TEST_F(AdfrRefreshStateTest, newDamageCancelsEvenWhenBufferIdentityIsUnchanged) {
  RequestAt(1300);
  // Core reports actual damage as changed even for the same buffer handle.
  // The helper deliberately grants no exception based on handle identity.
  state_.OnContent(true);
  state_.OnFrameReady();
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1301));
}

TEST_F(AdfrRefreshStateTest, emptyDamageRetainsDeadlineAndAllowsReadyRedraw) {
  state_.Arm(1300);
  state_.OnContent(false);
  EXPECT_EQ(1300u, state_.DeadlineMs());
  ASSERT_TRUE(state_.RequestRefresh(1300));
  FinishRedraw(1301);
}

TEST_F(AdfrRefreshStateTest, noSuccessfulSetupCannotConsumeCallbackToken) {
  RequestAt(1300);
  state_.OnContent(false);
  // Content classification alone is not acknowledgement of successful setup.
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1301));
  EXPECT_TRUE(state_.RefreshPending());
  state_.OnFrameReady();
  EXPECT_TRUE(state_.ConsumeRefresh(kEpoch, 1302));
}

TEST_F(AdfrRefreshStateTest, cachedHalSelfRefreshCannotConsumeNormalRedrawToken) {
  RequestAt(1300);
  // A cached HAL commit has no new SetUpCommit/OnFrameReady acknowledgement.
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1301));
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1302));
  EXPECT_TRUE(state_.RefreshPending());
  FinishRedraw(1303);
}

TEST_F(AdfrRefreshStateTest, frameReadyBeforeRequestDoesNotAuthorizeLaterCallback) {
  state_.OnFrameReady();
  RequestAt(1300);
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1301));
  EXPECT_TRUE(state_.RefreshPending());
}

TEST_F(AdfrRefreshStateTest, callbackExpiresAfter250Ms) {
  RequestAt(1300);
  state_.OnContent(false);
  state_.OnFrameReady();
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1551));
  EXPECT_FALSE(state_.RefreshPending());
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1551));
  EXPECT_FALSE(state_.RequestRefresh(2000));
}

TEST_F(AdfrRefreshStateTest, callbackAt250MsBoundaryIsAcceptedOnce) {
  RequestAt(1300);
  FinishRedraw(1550);
}

TEST_F(AdfrRefreshStateTest, timeBeforeCallbackCannotAuthorizeRedraw) {
  RequestAt(1300);
  state_.OnContent(false);
  state_.OnFrameReady();
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1299));
  EXPECT_FALSE(state_.RefreshPending());
}

TEST_F(AdfrRefreshStateTest, resetBeforeDeadlineCancelsOldEpochWork) {
  state_.Arm(1300);
  state_.Reset(kEpoch + 1);
  EXPECT_EQ(0u, state_.DeadlineMs());
  EXPECT_FALSE(state_.RequestRefresh(1300));
}

TEST_F(AdfrRefreshStateTest, resetAfterCallbackRejectsLateOldEpochCompletion) {
  RequestAt(1300);
  state_.Reset(kEpoch + 1);
  state_.OnFrameReady();
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1301));
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch + 1, 1301));
  EXPECT_FALSE(state_.RefreshPending());
}

TEST_F(AdfrRefreshStateTest, mismatchedEpochCannotReceiveInactivityException) {
  RequestAt(1300);
  state_.OnFrameReady();
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch + 1, 1301));
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1301));
}

TEST_F(AdfrRefreshStateTest, cancelledFailedSetupDoesNotInstallRetry) {
  RequestAt(1300);
  state_.OnContent(false);
  state_.Cancel();  // Failed setup/commit must wait for a fresh policy decision.
  state_.OnFrameReady();
  EXPECT_FALSE(state_.ConsumeRefresh(kEpoch, 1301));
  EXPECT_EQ(0u, state_.DeadlineMs());
  EXPECT_FALSE(state_.RefreshPending());
  EXPECT_FALSE(state_.RequestRefresh(1000000));
}

TEST_F(AdfrRefreshStateTest, newPolicyMayArmAfterCancellation) {
  state_.Arm(1300);
  state_.OnContent(true);
  RequestAt(2300);
  FinishRedraw(2301);
}

}  // namespace
}  // namespace sdm
