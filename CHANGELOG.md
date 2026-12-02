<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Change Log

All notable changes to this project will be documented in this file.
See [Conventional Commits](Https://conventionalcommits.org) for commit guidelines.

<!-- changelog -->

## [v0.4.0](https://github.com/beam-bots/bb_pid_controller/compare/v0.3.3...v0.4.0) (2026-12-02)



### Bug Fixes:

* fix: require `bb` 0.35 so the installer's robot compiles (#151) by James Harton
* fix: give the controller tests' `assert_receive` a CI-safe bound (#151) by James Harton
* fix: stamp the controller's output with the robot's arm epoch (#151) by James Harton
* fix: bound the installer's PID gains at zero (#151) by James Harton

## [v0.3.3](https://github.com/beam-bots/bb_pid_controller/compare/v0.3.2...v0.3.3) (2026-09-23)




### Improvements:

* accept `nx` 1.0 alongside 0.12 (#106) by James Harton

## [v0.3.2](https://github.com/beam-bots/bb_pid_controller/compare/v0.3.1...v0.3.2) (2026-08-27)




### Improvements:

* give `BB.PID.Kernel` a scalar path for the single-loop case (#90) by James Harton

## [v0.3.1](https://github.com/beam-bots/bb_pid_controller/compare/v0.3.0...v0.3.1) (2026-08-27)




### Improvements:

* give `BB.PID.Kernel` a scalar path for the single-loop case (#90) by James Harton

## [v0.3.0](https://github.com/beam-bots/bb_pid_controller/compare/v0.2.2...v0.3.0) (2026-08-03)
### Breaking Changes:

* fix loop timing and own the control law as an Nx kernel (#75) by James Harton



### Bug Fixes:

* test: expect paren-less DSL from the installer (#73) by James Harton

## [v0.2.2](https://github.com/beam-bots/bb_pid_controller/compare/v0.2.1...v0.2.2) (2026-05-17)




## [v0.2.1](https://github.com/beam-bots/bb_pid_controller/compare/v0.2.0...v0.2.1) (2026-05-13)




### Improvements:

* add `bb_pid_controller.install` igniter task (#20) by James Harton

## [v0.2.0](https://github.com/beam-bots/bb_pid_controller/compare/v0.1.0...v0.2.0) (2026-01-17)




### Features:

* implement PID controller using `pid_control` package by James Harton

