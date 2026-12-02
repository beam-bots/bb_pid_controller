<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Getting Started with PID Control

In this tutorial you'll add closed-loop PID control to a Beam Bots robot. You'll build a position controller that reads encoder feedback and sends velocity commands to a motor, then tune its gains on the running robot.

## Prerequisites

- A Beam Bots project, created with `mix igniter.new my_robot --install bb` (see the [BB tutorials](https://hexdocs.pm/bb))
- Familiarity with the BB DSL and with [parameters](https://hexdocs.pm/bb/07-parameters.html)
- A sensor that publishes the joint's position (e.g. an encoder)
- An actuator that accepts velocity commands (e.g. a motor driver)

The examples use a robot module called `MyRobot.Robot`. `MyMotorDriver` and `MyEncoder` stand in for your own actuator and sensor modules.

## What is PID Control?

PID (Proportional-Integral-Derivative) control is a feedback algorithm. It measures the error between where you want something to be (the setpoint) and where it is (the measurement), and corrects for it with three terms:

```
error = setpoint - measurement

output = Kp * error           # Proportional: react to current error
       + Ki * ∫error dt       # Integral: eliminate steady-state error
       + Kd * d(error)/dt     # Derivative: dampen oscillations
```

## Installation

From your project's root, run the installer and name the controller:

```sh
mix igniter.install bb_pid_controller --name shoulder_pid
```

The installer:

1. adds `bb_pid_controller` to your dependencies and to `import_deps` in `.formatter.exs`;
2. adds a `:shoulder_pid` controller to `MyRobot.Robot`;
3. adds a `[:config, :shoulder_pid]` parameter group holding the controller's gains.

It also prints a notice reminding you to fill in the controller's topics. Use `--robot` if your robot module isn't `MyRobot.Robot`.

Without `--name`, the controller and its parameter group are both called `:pid`.

## What the Installer Generated

Open `lib/my_robot/robot.ex`. The installer added two sections:

```elixir
controllers do
  controller :shoulder_pid,
             {BB.PID.Controller,
              kp: param([:config, :shoulder_pid, :kp]),
              ki: param([:config, :shoulder_pid, :ki]),
              kd: param([:config, :shoulder_pid, :kd]),
              output_min: -1.0,
              output_max: 1.0,
              setpoint_topic: [:TODO],
              setpoint_message: BB.Message.Actuator.Command.Position,
              setpoint_path: [:position],
              measurement_topic: [:TODO],
              measurement_message: BB.Message.Sensor.JointState,
              measurement_path: [:positions, 0],
              output_topic: [:TODO],
              output_message: BB.Message.Actuator.Command.Velocity,
              output_field: :velocity,
              output_frame_id: :TODO,
              rate: 100}
end

parameters do
  group :config do
    group :shoulder_pid do
      param :kp, type: :float, default: 1.0, min: 0.0, doc: "Proportional gain"
      param :ki, type: :float, default: 0.0, min: 0.0, doc: "Integral gain"
      param :kd, type: :float, default: 0.0, min: 0.0, doc: "Derivative gain"
    end
  end
end
```

The gains are not written into the controller. Each one is a `param/1` reference to a robot parameter, so you can change them while the robot runs. `min: 0.0` means a negative gain is refused. The topics are `:TODO` placeholders, because the installer doesn't know which joint you want to control.

The robot compiles as it is, but the controller listens to and publishes on the topic `[:TODO]`, so it does nothing useful yet.

## Adding the Joint

The controller drives a joint, so the robot needs one. Add a `shoulder` joint with a motor and an encoder to the topology:

```elixir
topology do
  link :base_link do
    joint :shoulder do
      type :revolute

      limit lower: ~u(-90 degree),
            upper: ~u(90 degree),
            velocity: ~u(90 degree_per_second),
            effort: ~u(2 newton_meter)

      # The motor receives velocity commands from the PID controller
      actuator :motor, MyMotorDriver

      # The encoder provides position feedback
      sensor :encoder, MyEncoder

      link :upper_arm do
      end
    end
  end
end
```

The encoder publishes on `[:sensor, :base_link, :shoulder, :encoder]`. The motor receives commands on `[:actuator, :base_link, :shoulder, :motor]`.

## Filling in the Topics

Replace the four `:TODO`s in the controller with the joint's topics:

```elixir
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
```

The controller now:

1. subscribes to position setpoints (where you want the joint to be);
2. subscribes to encoder feedback (where the joint is);
3. computes the PID output 100 times a second;
4. publishes velocity commands to the motor.

## Understanding the Configuration

### Gains

`kp`, `ki` and `kd` come from the `[:config, :shoulder_pid]` parameter group. To change the starting gains, edit the `default:` values there:

```elixir
parameters do
  group :config do
    group :shoulder_pid do
      param :kp, type: :float, default: 2.0, min: 0.0, doc: "Proportional gain"
      param :ki, type: :float, default: 0.1, min: 0.0, doc: "Integral gain"
      param :kd, type: :float, default: 0.05, min: 0.0, doc: "Derivative gain"
    end
  end
end
```

[Tuning PID Gains](#tuning-pid-gains) below changes them on the running robot.

### Output Limits

```elixir
output_min: -1.0,
output_max: 1.0,
```

The output is clamped to this range. Its unit is whatever the output message's field uses: here, a velocity in rad/s.

### Setpoint

The setpoint is the target value. Here the controller listens for position commands:

```elixir
setpoint_topic: [:actuator, :base_link, :shoulder, :pid],
setpoint_message: BB.Message.Actuator.Command.Position,
setpoint_path: [:position],
```

- `setpoint_topic` - the PubSub topic to listen on
- `setpoint_message` - only process messages of this type
- `setpoint_path` - extract the value from `payload.position`

Nothing else publishes on `[:actuator, :base_link, :shoulder, :pid]`. It is the controller's own input.

### Measurement

The measurement is the current value from the sensor:

```elixir
measurement_topic: [:sensor, :base_link, :shoulder, :encoder],
measurement_message: BB.Message.Sensor.JointState,
measurement_path: [:positions, 0],
```

The path `[:positions, 0]` takes the first element of the `positions` list in the `JointState` message.

### Output

The output is where the controller sends its control signal:

```elixir
output_topic: [:actuator, :base_link, :shoulder, :motor],
output_message: BB.Message.Actuator.Command.Velocity,
output_field: :velocity,
output_frame_id: :shoulder,
```

The controller builds a `Velocity` message with the PID output in its `velocity` field, and publishes it to the motor's topic.

### Rate

`rate: 100` runs the loop at 100 Hz. The loop only publishes once it has received both a setpoint and a measurement.

## Running the Controller

Start the application:

```sh
iex -S mix
```

The application starts the robot, and the robot starts the controller.

> #### Simulation {: .info}
>
> Controllers are omitted in simulation by default, so with `SIMULATE=1 iex -S mix` the `:shoulder_pid` controller doesn't start. To run it in simulation, add `simulation: :start` to the controller. See the [simulation tutorial](https://hexdocs.pm/bb/10-simulation.html).

Actuators refuse commands until the robot is armed, so arm it first:

```elixir
{:ok, cmd} = MyRobot.Robot.arm()
{:ok, :armed, _opts} = BB.Command.await(cmd)
```

To move the joint, publish a position command on the controller's setpoint topic:

```elixir
# 1.0 radian ≈ 57 degrees
{:ok, msg} =
  BB.Message.new(
    BB.Message.Actuator.Command.Position,
    :shoulder,
    position: 1.0
  )

BB.publish(MyRobot.Robot, [:actuator, :base_link, :shoulder, :pid], msg)
```

The controller now repeatedly:

1. reads the current position from the encoder;
2. calculates the error (setpoint - measurement);
3. computes the PID output;
4. publishes a velocity command to the motor.

## Monitoring the Control Loop

Subscribe to the output topic to see what the controller publishes:

```elixir
BB.subscribe(MyRobot.Robot, [:actuator, :base_link, :shoulder, :motor])

flush()
# {:bb, [:actuator, :base_link, :shoulder, :motor],
#  %BB.Message{
#    frame_id: :shoulder,
#    payload: %BB.Message.Actuator.Command.Velocity{velocity: 0.5, ...},
#    ...
#  }}
```

## Tuning PID Gains

Finding good gains takes experiment. Because the gains are parameters, you can change them on the running robot and watch the result, without recompiling.

Read the current gains:

```elixir
BB.Parameter.list(MyRobot.Robot, prefix: [:config, :shoulder_pid])
```

Change one:

```elixir
BB.Parameter.set(MyRobot.Robot, [:config, :shoulder_pid, :kp], 1.5)
```

The controller picks up the new value on its next tick. A simple procedure:

### 1. Start with P only

Set `ki` and `kd` to zero. Increase `kp` until the joint responds quickly but oscillates:

```elixir
BB.Parameter.set_many(MyRobot.Robot, [
  {[:config, :shoulder_pid, :kp], 1.0},
  {[:config, :shoulder_pid, :ki], 0.0},
  {[:config, :shoulder_pid, :kd], 0.0}
])
```

### 2. Add D to reduce oscillation

Increase `kd` to damp the oscillation:

```elixir
BB.Parameter.set(MyRobot.Robot, [:config, :shoulder_pid, :kd], 0.1)
```

### 3. Add I to eliminate steady-state error

If the joint settles slightly off target, add some integral gain:

```elixir
BB.Parameter.set(MyRobot.Robot, [:config, :shoulder_pid, :ki], 0.05)
```

Once you're happy, copy the values into the `default:`s in the parameter group so the robot starts with them.

### Common Issues

| Symptom | Cause | Solution |
|---------|-------|----------|
| Slow response | `kp` too low | Increase `kp` |
| Oscillation | `kp` too high or `kd` too low | Decrease `kp` or increase `kd` |
| Overshoot | `kd` too low | Increase `kd` |
| Never reaches target | `ki` too low | Increase `ki` |
| Windup/instability | `ki` too high | Decrease `ki` or reduce output limits |

[Understanding PID](../topics/understanding-pid.md) goes into tuning in more depth.

## Path Extraction Examples

The `*_path` options take a list of field names (atoms) and list indices (integers).

### Simple Field Access

```elixir
# payload.position
setpoint_path: [:position]
```

### List Index

```elixir
# payload.positions[0]
measurement_path: [:positions, 0]

# payload.velocities[2]
measurement_path: [:velocities, 2]
```

### Nested Access

```elixir
# payload.data.sensors[0].value
measurement_path: [:data, :sensors, 0, :value]
```

## Multiple PID Controllers

Each controller runs one control loop. For another joint, run the installer again with a different name:

```sh
mix igniter.install bb_pid_controller --name elbow_pid
```

This adds an `:elbow_pid` controller with its own `:TODO` topics, and an `:elbow_pid` group next to `:shoulder_pid` in the `:config` parameter group:

```elixir
parameters do
  group :config do
    group :shoulder_pid do
      param :kp, type: :float, default: 2.0, min: 0.0, doc: "Proportional gain"
      param :ki, type: :float, default: 0.1, min: 0.0, doc: "Integral gain"
      param :kd, type: :float, default: 0.05, min: 0.0, doc: "Derivative gain"
    end

    group :elbow_pid do
      param :kp, type: :float, default: 1.0, min: 0.0, doc: "Proportional gain"
      param :ki, type: :float, default: 0.0, min: 0.0, doc: "Integral gain"
      param :kd, type: :float, default: 0.0, min: 0.0, doc: "Derivative gain"
    end
  end
end
```

Fill in its topics for the elbow joint, as you did for the shoulder. Each controller has its own gains and runs independently.

## Cascaded Control

You can chain controllers, so that one loop's output is the next loop's setpoint. For example, an outer position loop feeding an inner velocity loop.

Install two controllers:

```sh
mix igniter.install bb_pid_controller --name position_pid
mix igniter.install bb_pid_controller --name velocity_pid
```

Then fill them in. The outer loop publishes velocity setpoints for the inner loop, and the inner loop sends effort commands to the motor:

```elixir
controllers do
  # Outer loop: position -> velocity setpoint
  controller :position_pid,
             {BB.PID.Controller,
              kp: param([:config, :position_pid, :kp]),
              ki: param([:config, :position_pid, :ki]),
              kd: param([:config, :position_pid, :kd]),
              output_min: -1.0,
              output_max: 1.0,
              setpoint_topic: [:actuator, :base_link, :shoulder, :pid],
              setpoint_message: BB.Message.Actuator.Command.Position,
              setpoint_path: [:position],
              measurement_topic: [:sensor, :base_link, :shoulder, :encoder],
              measurement_message: BB.Message.Sensor.JointState,
              measurement_path: [:positions, 0],
              output_topic: [:actuator, :base_link, :shoulder, :velocity_pid],
              output_message: BB.Message.Actuator.Command.Velocity,
              output_field: :velocity,
              output_frame_id: :shoulder,
              rate: 50}

  # Inner loop: velocity -> effort
  controller :velocity_pid,
             {BB.PID.Controller,
              kp: param([:config, :velocity_pid, :kp]),
              ki: param([:config, :velocity_pid, :ki]),
              kd: param([:config, :velocity_pid, :kd]),
              output_min: -1.0,
              output_max: 1.0,
              setpoint_topic: [:actuator, :base_link, :shoulder, :velocity_pid],
              setpoint_message: BB.Message.Actuator.Command.Velocity,
              setpoint_path: [:velocity],
              measurement_topic: [:sensor, :base_link, :shoulder, :encoder],
              measurement_message: BB.Message.Sensor.JointState,
              measurement_path: [:velocities, 0],
              output_topic: [:actuator, :base_link, :shoulder, :motor],
              output_message: BB.Message.Actuator.Command.Effort,
              output_field: :effort,
              output_frame_id: :shoulder,
              rate: 200}
end
```

The installer sets `rate: 100` on both. Here the outer loop drops to 50 Hz and the inner loop rises to 200 Hz, because an inner loop should run faster than the loop feeding it. The motor now has to accept effort commands rather than velocity.

## What's Next?

You now know how to:

- add a PID controller to your robot with its installer
- configure the setpoint, measurement and output topics
- tune the gains on a running robot through parameters
- use path extraction for nested values
- set up multiple and cascaded controllers

For more details, see the [API documentation](BB.PID.Controller.html).
