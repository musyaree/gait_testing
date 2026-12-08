// Copyright (c) 2026 Ichiro ITS
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "hokou/process/walk_state.hpp"

namespace hokou
{

Transition next_transition(WalkState state, const WalkEvents & events)
{
  if (events.is_action_running) {
    const auto action = state == WalkState::Suspended ? GaitAction::None : GaitAction::Suspend;
    return {WalkState::Suspended, action};
  }

  const bool wants_walking = events.is_run_requested && !events.is_command_zero;

  switch (state) {
    case WalkState::Suspended:
      return {WalkState::Initializing, GaitAction::Seed};

    case WalkState::Initializing:
      if (events.is_stand_reached) {
        return {WalkState::Standing, GaitAction::None};
      }
      break;

    case WalkState::Standing:
      if (wants_walking) {
        return {WalkState::Walking, GaitAction::Start};
      }
      break;

    case WalkState::Walking:
      if (events.has_failed) {
        return {WalkState::Initializing, GaitAction::Seed};
      }
      // Replanning stopped, so the plan ran out and closed on its end support
      if (events.is_trajectory_finished) {
        return {WalkState::Standing, GaitAction::None};
      }
      if (!wants_walking) {
        return {WalkState::Stopping, GaitAction::Stop};
      }
      if (events.is_command_changed) {
        return {WalkState::Walking, GaitAction::Request};
      }
      break;

    case WalkState::Stopping:
      if (events.has_failed) {
        return {WalkState::Initializing, GaitAction::Seed};
      }
      // A finished plan cannot be replanned, so walking restarts from Standing
      if (events.is_trajectory_finished) {
        return {WalkState::Standing, GaitAction::None};
      }
      if (wants_walking) {
        return {WalkState::Walking, GaitAction::Request};
      }
      break;
  }

  return {state, GaitAction::None};
}

}  // namespace hokou
