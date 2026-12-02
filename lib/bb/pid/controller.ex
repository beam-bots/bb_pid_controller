# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.PID.Controller do
  @moduledoc """
  General-purpose PID controller for BB robots.

  Subscribes to configurable topics for setpoint and measurement values,
  runs a periodic PID loop, and publishes output to a configurable topic.

  ## Architecture

  ```
  Setpoint Topic ─────────────────────────┐
  (configurable message/field)            │
                                          ▼
                                 ┌─────────────────┐
  Measurement Topic ────────────►│ BB.PID.Controller│
  (configurable message/field)   │                  │
                                 │  BB.PID.Kernel   │
                                 │  (Nx defn)       │
                                 └────────┬─────────┘
                                          │
                                          ▼
                                 Output Topic
                                 (configurable message/field)
  ```

  One controller instance = one PID loop. Instantiate multiple controllers
  for multiple control loops.

  ## Example Usage

  `mix igniter.install bb_pid_controller --name shoulder_pid` adds the controller
  and its parameter group; you fill in the topics for your joint:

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

  ## Path Extraction

  The `*_path` options are lists of atoms (field names) and integers (list indices):

      setpoint_path: [:position]          # extracts payload.position
      measurement_path: [:positions, 0]   # extracts payload.positions |> Enum.at(0)
      path: [:data, :readings, 0, :value] # extracts payload.data.readings[0].value
  """

  alias BB.PID.Kernel

  use BB.Controller,
    options_schema: [
      kp: [type: :float, required: true, doc: "Proportional gain"],
      ki: [type: :float, default: 0.0, doc: "Integral gain"],
      kd: [type: :float, default: 0.0, doc: "Derivative gain"],
      tau: [type: :float, default: 1.0, doc: "Derivative low-pass filter (0-1, 1=no filter)"],
      output_min: [type: :float, default: -1.0, doc: "Output clamp minimum"],
      output_max: [type: :float, default: 1.0, doc: "Output clamp maximum"],
      setpoint_topic: [
        type: {:list, :atom},
        required: true,
        doc: "Topic path to subscribe to for setpoint"
      ],
      setpoint_message: [
        type: {:behaviour, BB.Message},
        required: true,
        doc: "Message module to filter for (e.g., BB.Message.Actuator.Command.Position)"
      ],
      setpoint_path: [
        type: {:list, {:or, [:atom, :non_neg_integer]}},
        required: true,
        doc: "Path to value in message payload (e.g., [:position] or [:positions, 0])"
      ],
      measurement_topic: [
        type: {:list, :atom},
        required: true,
        doc: "Topic path to subscribe to for measurement"
      ],
      measurement_message: [
        type: {:behaviour, BB.Message},
        required: true,
        doc: "Message module to filter for (e.g., BB.Message.Sensor.JointState)"
      ],
      measurement_path: [
        type: {:list, {:or, [:atom, :non_neg_integer]}},
        required: true,
        doc: "Path to value in message payload (e.g., [:positions, 0])"
      ],
      output_topic: [
        type: {:list, :atom},
        required: true,
        doc: "Topic path to publish output to"
      ],
      output_message: [
        type: {:behaviour, BB.Message},
        required: true,
        doc: "Message module to construct (e.g., BB.Message.Actuator.Command.Velocity)"
      ],
      output_field: [
        type: :atom,
        required: true,
        doc: "Field name in output message for PID output value (e.g., :velocity)"
      ],
      output_frame_id: [type: :atom, required: true, doc: "frame_id for constructed messages"],
      rate: [type: :pos_integer, default: 100, doc: "Control loop frequency (Hz)"]
    ]

  @impl BB.Controller
  def init(opts) do
    with :ok <- validate_unique_sources(opts),
         :ok <- validate_paths(opts),
         :ok <- validate_output_field(opts) do
      bb = Keyword.fetch!(opts, :bb)

      state = %{
        bb: bb,
        pid: Kernel.new(gains(opts)),
        setpoint: nil,
        measurement: nil,
        setpoint_topic: opts[:setpoint_topic],
        setpoint_message: opts[:setpoint_message],
        setpoint_path: opts[:setpoint_path],
        measurement_topic: opts[:measurement_topic],
        measurement_message: opts[:measurement_message],
        measurement_path: opts[:measurement_path],
        output_topic: opts[:output_topic],
        output_message: opts[:output_message],
        output_field: opts[:output_field],
        output_frame_id: opts[:output_frame_id],
        loop: BB.Loop.new(bb, clock: {:rate, opts[:rate]})
      }

      BB.PubSub.subscribe(bb.robot, state.setpoint_topic)
      BB.PubSub.subscribe(bb.robot, state.measurement_topic)

      {:ok, %{state | loop: BB.Loop.arm(state.loop)}}
    end
  end

  @impl BB.Controller
  def handle_info({:bb, topic, %BB.Message{payload: %type{} = payload}}, state) do
    cond do
      topic == state.setpoint_topic and type == state.setpoint_message ->
        value = extract_value(payload, state.setpoint_path)
        {:noreply, %{state | setpoint: value}}

      topic == state.measurement_topic and type == state.measurement_message ->
        value = extract_value(payload, state.measurement_path)
        {:noreply, %{state | measurement: value}}

      true ->
        {:noreply, state}
    end
  end

  def handle_info(:tick, state) do
    {dt, _skipped, loop} = BB.Loop.tick(state.loop)
    state = %{state | loop: loop}

    {:noreply, step(state, dt) || state}
  end

  def handle_info(_msg, state) do
    {:noreply, state}
  end

  @impl BB.Controller
  def handle_options(new_opts, state) do
    {:ok, %{state | pid: Kernel.put_gains(state.pid, gains(new_opts))}}
  end

  @impl BB.Controller
  def terminate(_reason, state) do
    BB.Loop.cancel(state.loop)
    :ok
  end

  defp gains(opts) do
    Keyword.take(opts, [:kp, :ki, :kd, :tau, :output_min, :output_max])
  end

  defp step(_state, nil), do: nil
  defp step(%{setpoint: nil}, _dt), do: nil
  defp step(%{measurement: nil}, _dt), do: nil

  defp step(state, dt) do
    pid = Kernel.step(state.pid, state.setpoint, state.measurement, dt)

    BB.PubSub.publish(
      state.bb.robot,
      state.output_topic,
      build_output_message(Kernel.output(pid), state)
    )

    %{state | pid: pid}
  end

  defp validate_unique_sources(opts) do
    setpoint_source = {opts[:setpoint_topic], opts[:setpoint_message]}
    measurement_source = {opts[:measurement_topic], opts[:measurement_message]}

    if setpoint_source == measurement_source do
      {:stop,
       {:invalid_config,
        "setpoint and measurement must have different topic/message combinations"}}
    else
      :ok
    end
  end

  defp validate_paths(opts) do
    cond do
      opts[:setpoint_path] == [] ->
        {:stop, {:invalid_config, "setpoint_path cannot be empty"}}

      opts[:measurement_path] == [] ->
        {:stop, {:invalid_config, "measurement_path cannot be empty"}}

      true ->
        :ok
    end
  end

  defp validate_output_field(opts) do
    output_message = opts[:output_message]
    output_field = opts[:output_field]
    schema = output_message.schema()

    case Keyword.fetch(schema.schema, output_field) do
      {:ok, field_opts} ->
        field_type = Keyword.get(field_opts, :type)

        if numeric_type?(field_type) do
          :ok
        else
          {:stop,
           {:invalid_config,
            "output_field #{inspect(output_field)} must be a numeric type, got #{inspect(field_type)}"}}
        end

      :error ->
        {:stop,
         {:invalid_config,
          "output_field #{inspect(output_field)} not found in #{inspect(output_message)}"}}
    end
  end

  defp numeric_type?(:float), do: true
  defp numeric_type?(:integer), do: true
  defp numeric_type?(:pos_integer), do: true
  defp numeric_type?(:neg_integer), do: true
  defp numeric_type?(:non_neg_integer), do: true
  defp numeric_type?({:or, types}), do: Enum.any?(types, &numeric_type?/1)
  defp numeric_type?(_), do: false

  defp extract_value(payload, path) do
    get_in(payload, build_accessors(path))
  end

  defp build_accessors(path) do
    Enum.map(path, fn
      key when is_atom(key) -> Access.key!(key)
      index when is_integer(index) -> Access.at!(index)
    end)
  end

  # Actuators refuse a command without the current arm epoch. `BB.Actuator`'s
  # send functions would stamp it, but they're tied to one message type and an
  # actuator's address, while the output here is any message on any topic. An
  # unarmed robot has no epoch, and the actuator refuses the command either way.
  defp build_output_message(output_value, state) do
    message =
      BB.Message.new!(state.output_message, state.output_frame_id, [
        {state.output_field, output_value}
      ])

    case BB.Safety.epoch(state.bb.robot) do
      {:ok, epoch} -> %{message | arm_epoch: epoch}
      :error -> message
    end
  end
end
