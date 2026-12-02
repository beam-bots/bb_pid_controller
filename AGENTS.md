<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# AGENTS.md

This file provides guidance to AI coding agents when working with code in this repository.

## Project Overview

BB PID Controller provides a general-purpose PID controller implementation for Beam Bots robots. It implements the `BB.Controller` behaviour, and owns the control algorithm outright: `BB.PID.Kernel` writes the control law twice — once over BEAM floats for a single loop, once as an `Nx.Defn` kernel written elementwise over tensors for a batch — and picks between them by what it is handed. `BB.PID.Controller` is the single-loop case wired into the DSL.

## Architecture

```
Setpoint Topic ─────────────────────────┐
(configurable message/field)            │
                                        ▼
                               ┌─────────────────┐
Measurement Topic ────────────►│ BB.PID.Controller│
(configurable message/field)   │                  │
                               │  BB.PID.Kernel   │
                               │  (scalar / defn) │
                               └────────┬─────────┘
                                        │
                                        ▼
                               Output Topic
                               (configurable message/field)
```

One controller instance = one PID loop. Instantiate multiple controllers for multiple control loops.

## Key Components

| File | Purpose |
|------|---------|
| `lib/bb/pid/kernel.ex` | The control law, as scalar floats and as a batch-shaped `Nx.Defn` kernel |
| `lib/bb/pid/controller.ex` | `BB.Controller` wiring: topics, options, and the tick loop |
| `test/bb/pid/kernel_test.exs` | Control-law tests (terms, anti-windup, batching) |
| `test/bb/pid/controller_test.exs` | Controller wiring and message-plumbing tests |

## Configuration Options

### PID Gains
- `kp` (required) - Proportional gain
- `ki` (default: 0.0) - Integral gain
- `kd` (default: 0.0) - Derivative gain
- `tau` (default: 1.0) - Derivative low-pass filter (0-1, 1=no filter)
- `output_min` (default: -1.0) - Output clamp minimum
- `output_max` (default: 1.0) - Output clamp maximum

### Setpoint Subscription
- `setpoint_topic` - Topic path to subscribe to (e.g., `[:actuator, :base_link, :joint1, :pid]`)
- `setpoint_message` - Message module to filter for (e.g., `BB.Message.Actuator.Command.Position`)
- `setpoint_path` - Path to value in payload (e.g., `[:position]` or `[:positions, 0]`)

### Measurement Subscription
- `measurement_topic` - Topic path to subscribe to
- `measurement_message` - Message module to filter for
- `measurement_path` - Path to value in payload

### Output Publication
- `output_topic` - Topic path to publish output to
- `output_message` - Message module to construct (e.g., `BB.Message.Actuator.Command.Velocity`)
- `output_field` - Field name for output value (e.g., `:velocity`)
- `output_frame_id` - frame_id for constructed messages

### Control Loop
- `rate` (default: 100) - Control loop frequency in Hz

## Path Extraction

The `*_path` options support atoms (field names) and integers (list indices):

```elixir
[:position]                  # payload.position
[:positions, 0]              # payload.positions |> Enum.at(0)
[:data, :readings, 0, :value] # payload.data.readings[0].value
```

## Example Usage

`mix igniter.install bb_pid_controller --name shoulder_pid` generates the controller and its `[:config, :shoulder_pid]` parameter group, with `:TODO` topics. Filled in for a `shoulder` joint:

```elixir
defmodule MyRobot.Robot do
  use BB

  controllers do
    controller :shoulder_pid,
               {BB.PID.Controller,
                kp: param([:config, :shoulder_pid, :kp]),
                ki: param([:config, :shoulder_pid, :ki]),
                kd: param([:config, :shoulder_pid, :kd]),
                output_min: -1.0,
                output_max: 1.0,
                setpoint_topic: [:actuator, :base_link, :shoulder, :pid],
                setpoint_message: BB.Message.Actuator.Command.Position,
                setpoint_path: [:position],
                measurement_topic: [:sensor, :base_link, :shoulder, :encoder],
                measurement_message: BB.Message.Sensor.JointState,
                measurement_path: [:positions, 0],
                output_topic: [:actuator, :base_link, :shoulder, :motor],
                output_message: BB.Message.Actuator.Command.Velocity,
                output_field: :velocity,
                output_frame_id: :shoulder,
                rate: 100}
  end

  parameters do
    group :config do
      group :shoulder_pid do
        param :kp, type: :float, default: 2.0, min: 0.0, doc: "Proportional gain"
        param :ki, type: :float, default: 0.1, min: 0.0, doc: "Integral gain"
        param :kd, type: :float, default: 0.05, min: 0.0, doc: "Derivative gain"
      end
    end
  end

  topology do
    link :base_link do
      joint :shoulder do
        type :revolute

        limit lower: ~u(-90 degree),
              upper: ~u(90 degree),
              velocity: ~u(90 degree_per_second),
              effort: ~u(2 newton_meter)

        actuator :motor, MyMotorDriver
        sensor :encoder, MyEncoder

        link :upper_arm do
        end
      end
    end
  end
end
```

## Validation

The controller validates configuration at init time:

1. **Unique sources**: `{setpoint_topic, setpoint_message}` must differ from `{measurement_topic, measurement_message}`
2. **Non-empty paths**: `setpoint_path` and `measurement_path` cannot be empty
3. **Valid output field**: `output_field` must exist in `output_message` schema and be numeric

## Common Commands

```bash
mix check --no-retry    # Run all checks
mix test                # Run tests
mix format              # Format code
```

## Dependencies

- `bb` - Beam Bots core framework
- `nx` - tensors and `defn` for the batched path of `BB.PID.Kernel`


## Licensing headers

Every source file must carry an SPDX header — a `#`-style comment for code, an
HTML comment for Markdown, or a `<file>.license` sidecar for files that can't
hold comments (binaries, JSON, lockfiles). `mix check` runs `reuse lint` and
fails the build if one is missing.

When you create a new file, its `SPDX-FileCopyrightText` line must credit **the
user you are working for** — not you (the agent), and not this repo's original
author. Take their name from `git config user.name` (add their `user.email` if
you include one) and use the current year. Match the neighbouring files'
`SPDX-License-Identifier` (usually `Apache-2.0`):

```
SPDX-FileCopyrightText: <current year> <your user's name>

SPDX-License-Identifier: Apache-2.0
```

Never copy an existing file's copyright line onto a new file — that credits the
wrong person. When you only edit an existing file, leave its headers unchanged.
