# AMR V2.0 engineering rules

- Support simulation and physical hardware using shared ROS 2 interfaces.
- Follow ROS REP-103 for units and coordinate conventions and REP-105 for mobile robot coordinate frames.
- Separate configuration from source code.
- Never modify legacy source code.
- Do not hardcode unverified hardware parameters.
- Never bypass safety mechanisms.
- Never command physical hardware without explicit approval.
- Do not tune PID without measured data.
- Implement only the assigned task.
- Run available tests and report their actual results.
- Never claim unexecuted tests passed.
- Report changed files, assumptions, and limitations.
