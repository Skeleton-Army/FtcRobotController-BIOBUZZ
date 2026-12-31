# CLAUDE.md

FTC robot code for Skeleton Army (team 23644), BIOBUZZ 2026-2027 season. Java, built on the FTC SDK.

## Always be honest

Always be as honest as possible. The code is not great, so:

- Comment when the team does something wrong. Say it plainly, even if nobody asked.
- Comment when you do something wrong, too.

## Working with this team

- About six people work on this code. They share computers and one Claude account, so don't assume who is asking or that they know what was done in an earlier chat.
- The team has clones on more than one computer. Uncommitted or unpushed work exists only on the computer it was made on, so say when you leave work in that state.
- Run `git status` before editing. Changes that are already there may belong to someone else: leave them alone.

## Git

- Work on the branch that is currently checked out. Don't switch branches unless asked.
- Branches merge into `dev` for a release-candidate period, then into `master`.
- Merging into `dev` or `master` is done with pull requests, reviewed by team members and CodeRabbit. Don't push or merge into either one directly.
- Commit messages must include the scope: `type(scope): description`, for example `fix(turret): correct encoder direction`. Common types are `feat`, `fix`, `refactor` and `chore`. Many older commits have no scope; don't copy them.
- Never push unless asked to.
- **Open, not decided by the team:** whether Claude may commit without asking. Until then, ask first.

## Done means

All of these pass (run from the repo root, `.\gradlew.bat` in PowerShell):

```
./gradlew assembleDebug
./gradlew spotlessCheck
./gradlew testDebugUnitTest
```

- `./gradlew spotlessApply` fixes formatting, but it reformats every file with a violation, not only yours.
- There are no tests yet, so the test command passes without checking anything. Don't report that as "tests pass".
- A build does not show that the robot behaves correctly. Say when a change still needs a try on the robot.

## Don't change without asking

- Hardware names (the strings passed to `hardwareMap`, mostly `*_NAME` in `config/`). They must match the configuration on the Robot Controller.
- Pedro Pathing constants (`pedro/Constants.java`).
- PIDF constants: tuned PID and feedforward gains, mostly in `config/`.

## Code layout

Team code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. `FtcRobotController/` is the FTC SDK.

The code details in this file were checked on `Competition01` on 2026-12-31. `dev` was behind it then: it had no `calculators/` or `commands/`, and its turret code was older, so the turret notes below did not apply there. Check the branch you are on.

- `opmodes/`: `TeleOpApp`, `AutonomousApp`, tuners; `opmodes/utils/` has calibration and test OpModes
- `subsystems/`, `commands/`: SolversLib command-based code
- `config/`: hardware names, gains and limits. Interfaces in `config/shooter/interfaces/`, with one Pollen and one Nectar implementation of each
- `calculators/`: distance to flywheel RPM and hood angle
- `pedro/`: Pedro Pathing constants; `pedro/procedures/` holds tuners and is excluded from Spotless

Main libraries: SolversLib, Pedro Pathing 3, Marrow (the team's own library), Sloth (fast code loading), FTC Dashboard, PsiKit (logging). Versions are in `TeamCode/build.gradle`. Look up the docs for the version in use instead of guessing an API.

Public static fields in `@Config` classes can be changed live from FTC Dashboard, so the robot may be running different values from the ones in the code.

## Code style

- Spotless (Palantir Java Format) decides formatting.
- Avoid deep nesting: 3 to 4 levels at most.
- Add Javadoc where it is missing in the code you work on, within reason. Document what the name doesn't tell you: what a class or method is for, units, side effects. Simple getters and other self-explanatory methods don't need it.
- Prefer three-letter unit abbreviations in names: `sec` instead of `s`, `rad` instead of `r`, for example `timeoutSec` and `targetAngleRad`.

## Robot and hardware

Pollen and Nectar are game elements, not robots. One robot is meant to handle both. The Nectar side was partly set aside because of hardware and software limits but is still being worked on, and most `Nectar*Config` values are placeholders.

**Hardware changes a lot during the season. The source of truth is the Onshape document called "mainbot" or "compbot".** Check there, or ask, before relying on a measurement. Values as of 2026-12-31:

- Pollen turret: 4 inches behind the robot center.
- Nectar turret: not on the robot yet. Planned about 4 inches in front of the center, fixed facing the robot's front. `NectarTurretConfig` does not reflect this yet.

Conventions in the code:

- Turret offsets are in inches from the robot center: X is forward, Y is left. Turret angles are in radians.
- Poses are in inches and radians, but the shooter calculator's polynomials take meters.

Some names are misleading:

- Turret `GEAR_RATIO` is encoder to ring, **not** servo to ring. `Turret` uses it only to convert encoder ticks to an angle.
- Turret `ENCODER_NAME` is `"intake"` (Pollen) or `"transfer"` (Nectar): the same names as those motors, because the encoder is read through that motor's port.
