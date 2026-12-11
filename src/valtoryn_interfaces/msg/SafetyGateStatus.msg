# Motion verdict from the safety gate (issue #88).
# The Bool on /safety_gate can only say allowed/not allowed, so a consumer
# cannot tell ALLOW from ALLOW_DEGRADED. This message keeps the verdict and
# its reasons. It is a read-only view of the gate; it is not a safety-rated
# signal and it must never command the safety domain.
# Status: implemented (published by valtoryn_safety/safety_monitor_node).

uint8 ALLOW=0
uint8 ALLOW_DEGRADED=1
uint8 DENY=2

builtin_interfaces/Time stamp
uint8 verdict                  # one of the constants above
string verdict_name            # "allow", "allow_degraded" or "deny"
string[] reasons               # why the gate chose this verdict
bool motion_allowed            # true for ALLOW and ALLOW_DEGRADED
