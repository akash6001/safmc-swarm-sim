# <strategy name>

One paragraph: what the strategy is for and what it is compared against.

Roles
- <role>: how many, what it does.

States (per drone)
- STATE_A: what the drone does in this state.
- STATE_B: ...

Transitions
- STATE_A -> STATE_B when <condition> (timeouts in seconds).
- What happens when messages are lost, a teammate stops beaconing, or the fix is lost.

Parameters (with defaults)
- name (value): meaning.

Configuration this strategy needs (optional)
- e.g. loc.method = nanoslam, map.share = false
