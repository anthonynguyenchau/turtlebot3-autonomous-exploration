# Day 1 Baseline Metrics

## Nav2 command topic

Topic measured: `/cmd_vel_nav`

Normal active navigation:

- Average rate: approximately 10 Hz
- Minimum interval: 0.054 s
- Maximum normal interval: 0.133 s
- Standard deviation: approximately 0.016–0.021 s

Long gaps of 2.520 s and 17.068 s occurred after the goal completed or while the controller was idle, so they are excluded from active-motion watchdog calculations.

## Current conclusion

The normal active command gap is at most 0.133 s in this test. The watchdog timeout is not finalized until replanning and recovery tests are completed.

## Manual navigation
- Manual Goal 1: PASS
- Manual Goal 2: PASS
- TF tree: PASS
- Replanning command rate: approximately 10 Hz
- Maximum observed replanning gap: 2.589 s
