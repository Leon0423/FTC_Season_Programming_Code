---
name: execute
description: Implements one backlog item, verifies it and commits in the worktree.
schedule: "When an open backlog item is ready for implementation"
---

# Execute

The worktree root is the whole repository. This project lives in `Swerve_TEST_FILE/Simple_Swerve_Structure/`: `cd` there first and change nothing outside it.

1. Read that folder's `CLAUDE.md` and follow it. `teamcode/arch/` must not be changed.
2. Read the task from the prompt and make only the changes it needs.
3. If Swerve code changed, check it with the simulator in `tools/DesktopSim`.
4. Commit as `<type>(<scope>): <description>`. Do not merge or push; the user approves merges.
