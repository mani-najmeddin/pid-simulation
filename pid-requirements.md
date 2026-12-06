# Requirements: PID simulation

Each requirement is linked to the tests that check it.

| ID | Topic | Requirement | Tests |
| --- | --- | --- | --- |
| R01 | Proportional action | With only Kp set, the output is Kp times the error. | `test_proportional_only` |
| R02 | Integral action | The integral part accumulates the error over time. | `test_integral_accumulates` |
| R03 | Output limits | The output never leaves the configured limits. | `test_output_is_clamped` |
| R04 | Anti-windup | The integral part does not grow while the output is saturated, and the controller recovers quickly after saturation. | `test_anti_windup_limits_integral`<br>`test_anti_windup_recovers_faster` |
| R05 | Derivative on measurement | A setpoint change causes no spike in the derivative part, and the derivative reacts to the measurement. | `test_no_derivative_kick_on_setpoint_change`<br>`test_derivative_reacts_to_measurement` |
| R06 | Reset | Reset clears the integral, the derivative and the stored measurement. | `test_reset_clears_state` |
| R07 | Plant model | The plant has the specified steady state gain, time constant and dead time. | `test_steady_state_matches_gain`<br>`test_time_constant`<br>`test_delay_holds_output` |
| R08 | Metrics | Overshoot, rise time and settling time are computed correctly, including the case that the signal never settles. | `test_overshoot_and_settling`<br>`test_no_overshoot`<br>`test_never_settles_is_nan` |
| R09 | Tuning rules | The Ziegler-Nichols and SIMC rules give the expected gains. | `test_ziegler_nichols_values`<br>`test_simc_values` |
| R10 | Optimizer | The pattern search finds a known minimum and respects its bounds. | `test_pattern_search_finds_minimum`<br>`test_pattern_search_respects_bounds` |
| R11 | Closed loop | Both tuned controllers reach the setpoint, keep the heater within 0 to 100 percent, hold the expected steady heater power and reject a disturbance. | `test_simc_reaches_setpoint`<br>`test_zn_reaches_setpoint`<br>`test_output_stays_within_limits`<br>`test_steady_heater_value`<br>`test_disturbance_is_rejected` |

## Other properties

- Only numpy and matplotlib are used, no control library.
