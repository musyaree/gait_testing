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

  switch (state) {
    case WalkState::Suspended:
      return {WalkState::Settling, GaitAction::Restart};

    case WalkState::Settling:
      if (events.is_stand_reached) {
        return {WalkState::Standing, GaitAction::None};
      }
      break;

    case WalkState::Standing:
      // a zero command steps in place
      if (events.is_run_requested) {
        return {WalkState::Walking, GaitAction::Start};
      }
      break;

    case WalkState::Walking:
      if (events.has_failed) {
        return {WalkState::Settling, GaitAction::Restart};
      }
      // replanning stopped, so the plan ran out
      if (events.is_trajectory_finished) {
        return {WalkState::Standing, GaitAction::None};
      }
      if (!events.is_run_requested) {
        return {WalkState::Stopping, GaitAction::Stop};
      }
      // a new command waits for the next landing
      break;

    case WalkState::Stopping:
      if (events.has_failed) {
        return {WalkState::Settling, GaitAction::Restart};
      }
      // a finished plan cannot be replanned, so walking restarts from standing
      if (events.is_trajectory_finished) {
        return {WalkState::Standing, GaitAction::None};
      }
      if (events.is_run_requested) {
        return {WalkState::Walking, GaitAction::Resume};
      }
      break;
  }

  return {state, GaitAction::None};
}

bool is_stepping(WalkState state)
{
  return state == WalkState::Walking || state == WalkState::Stopping;
}

}  // namespace hokou
