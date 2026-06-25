# Thruster Link Test Summary

CSV: `thruster_test_20260601_225756.csv`

| Motor | Role | Positive direction | Records | Suggestion |
| --- | --- | --- | ---: | --- |
| m1 thruster_l1 | horizontal | +X | 5 | suspected reversed motor/ESC/PWM direction |
| m2 thruster_l2 | horizontal | +X | 0 | insufficient data |
| m3 thruster_s1 | vertical | +Z | 0 | insufficient data |
| m4 thruster_s3 | vertical | +Z | 0 | insufficient data |
| m5 thruster_s2 | vertical | +Z | 0 | insufficient data |
| m6 thruster_s4 | vertical | +Z | 0 | insufficient data |

Notes:
- This tool only suggests likely direction issues; it does not modify the main control chain.
- Re-test any motor with insufficient, none, unknown, conflicting, or off-axis observations.
