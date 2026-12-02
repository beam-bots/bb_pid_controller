# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.PID.ControllerTest do
  use ExUnit.Case, async: true

  alias BB.PID.Controller
  alias BB.PID.Kernel
  alias BB.Process, as: BBProcess

  defmodule TestRobot do
    @moduledoc false
    use BB

    controllers do
      controller(
        :test_pid,
        {BB.PID.Controller,
         kp: 1.0,
         ki: 0.1,
         kd: 0.01,
         output_min: -10.0,
         output_max: 10.0,
         setpoint_topic: [:actuator, :base_link, :joint1, :pid],
         setpoint_message: BB.Message.Actuator.Command.Position,
         setpoint_path: [:position],
         measurement_topic: [:sensor, :base_link, :joint1, :encoder],
         measurement_message: BB.Message.Sensor.JointState,
         measurement_path: [:positions, 0],
         output_topic: [:actuator, :base_link, :joint1, :servo],
         output_message: BB.Message.Actuator.Command.Velocity,
         output_field: :velocity,
         output_frame_id: :joint1,
         rate: 100}
      )
    end

    topology do
      link :base_link do
      end
    end
  end

  defp controller_opts(extra \\ []) do
    Keyword.merge(
      [
        bb: %{robot: TestRobot, path: [:test_pid]},
        kp: 1.0,
        ki: 0.1,
        kd: 0.01,
        tau: 1.0,
        output_min: -10.0,
        output_max: 10.0,
        setpoint_topic: [:actuator, :base_link, :joint1, :pid],
        setpoint_message: BB.Message.Actuator.Command.Position,
        setpoint_path: [:position],
        measurement_topic: [:sensor, :base_link, :joint1, :encoder],
        measurement_message: BB.Message.Sensor.JointState,
        measurement_path: [:positions, 0],
        output_topic: [:actuator, :base_link, :joint1, :servo],
        output_message: BB.Message.Actuator.Command.Velocity,
        output_field: :velocity,
        output_frame_id: :joint1,
        rate: 100
      ],
      extra
    )
  end

  # The loop's telemetry fires inside the controller just before `step/2`, and
  # only on ticks with a `dt` - the ones that step. Syncing with the controller
  # first means the event comes from a tick that saw the published inputs, and
  # syncing again afterwards means that tick's step has finished.
  defp refute_output_after_a_step do
    controller = BBProcess.whereis(TestRobot, :test_pid)
    :sys.get_state(controller)

    handler_id = "pid-controller-test-#{System.unique_integer([:positive])}"
    test_pid = self()

    :telemetry.attach(
      handler_id,
      [:bb, :loop, :tick],
      fn
        _event, _measurements, %{robot: TestRobot, path: [:test_pid]}, _config ->
          send(test_pid, :controller_ticked)

        _event, _measurements, _metadata, _config ->
          :ok
      end,
      nil
    )

    on_exit(fn -> :telemetry.detach(handler_id) end)

    assert_receive :controller_ticked
    :sys.get_state(controller)

    refute_received {:bb, [:actuator, :base_link, :joint1, :servo], _}
  end

  describe "controller starts and subscribes" do
    test "controller is started and registered" do
      start_supervised!(TestRobot)

      pid = BBProcess.whereis(TestRobot, :test_pid)
      assert is_pid(pid)
      assert Process.alive?(pid)
    end
  end

  describe "loop timing" do
    setup do
      # init/1 subscribes, so the robot's registry has to be up.
      start_supervised!(TestRobot)
      :ok
    end

    test "the loop runs at the configured rate" do
      assert {:ok, state} = Controller.init(controller_opts())

      assert state.loop.clock == {:rate, 100.0}
      assert state.loop.period_ns == 10_000_000
    end

    test "a retune applies the new gains without discarding the integrator" do
      assert {:ok, state} = Controller.init(controller_opts())

      wound = %{state | pid: Kernel.step(state.pid, 1.0, 0.0, 0.5)}
      assert Nx.to_number(wound.pid.integral) > 0.0

      assert {:ok, retuned} = Controller.handle_options(controller_opts(kp: 5.0), wound)

      assert Nx.to_number(retuned.pid.kp) == 5.0
      assert Nx.to_number(retuned.pid.integral) == Nx.to_number(wound.pid.integral)
    end
  end

  describe "message processing" do
    test "controller publishes output when both setpoint and measurement are received" do
      start_supervised!(TestRobot)

      BB.PubSub.subscribe(TestRobot, [:actuator, :base_link, :joint1, :servo])

      {:ok, setpoint_msg} =
        BB.Message.new(
          BB.Message.Actuator.Command.Position,
          :joint1,
          position: 1.0
        )

      BB.PubSub.publish(TestRobot, [:actuator, :base_link, :joint1, :pid], setpoint_msg)

      {:ok, measurement_msg} =
        BB.Message.new(
          BB.Message.Sensor.JointState,
          :joint1,
          names: [:joint1],
          positions: [0.0]
        )

      BB.PubSub.publish(TestRobot, [:sensor, :base_link, :joint1, :encoder], measurement_msg)

      assert_receive {:bb, [:actuator, :base_link, :joint1, :servo],
                      %BB.Message{payload: payload}}

      assert %BB.Message.Actuator.Command.Velocity{velocity: velocity} = payload
      assert is_float(velocity)
      assert velocity > 0.0
    end

    test "output carries the robot's arm epoch so an actuator accepts it" do
      start_supervised!(TestRobot)
      :ok = BB.Safety.arm(TestRobot)
      {:ok, epoch} = BB.Safety.epoch(TestRobot)

      BB.PubSub.subscribe(TestRobot, [:actuator, :base_link, :joint1, :servo])

      {:ok, setpoint_msg} =
        BB.Message.new(
          BB.Message.Actuator.Command.Position,
          :joint1,
          position: 1.0
        )

      BB.PubSub.publish(TestRobot, [:actuator, :base_link, :joint1, :pid], setpoint_msg)

      {:ok, measurement_msg} =
        BB.Message.new(
          BB.Message.Sensor.JointState,
          :joint1,
          names: [:joint1],
          positions: [0.0]
        )

      BB.PubSub.publish(TestRobot, [:sensor, :base_link, :joint1, :encoder], measurement_msg)

      assert_receive {:bb, [:actuator, :base_link, :joint1, :servo],
                      %BB.Message{arm_epoch: ^epoch}}
    end

    test "controller filters messages by type" do
      start_supervised!(TestRobot)

      BB.PubSub.subscribe(TestRobot, [:actuator, :base_link, :joint1, :servo])

      {:ok, wrong_type_msg} =
        BB.Message.new(
          BB.Message.Actuator.Command.Velocity,
          :joint1,
          velocity: 1.0
        )

      BB.PubSub.publish(TestRobot, [:actuator, :base_link, :joint1, :pid], wrong_type_msg)

      {:ok, measurement_msg} =
        BB.Message.new(
          BB.Message.Sensor.JointState,
          :joint1,
          names: [:joint1],
          positions: [0.0]
        )

      BB.PubSub.publish(TestRobot, [:sensor, :base_link, :joint1, :encoder], measurement_msg)

      refute_output_after_a_step()
    end

    test "controller does not publish when only setpoint is received" do
      start_supervised!(TestRobot)

      BB.PubSub.subscribe(TestRobot, [:actuator, :base_link, :joint1, :servo])

      {:ok, setpoint_msg} =
        BB.Message.new(
          BB.Message.Actuator.Command.Position,
          :joint1,
          position: 1.0
        )

      BB.PubSub.publish(TestRobot, [:actuator, :base_link, :joint1, :pid], setpoint_msg)

      refute_output_after_a_step()
    end

    test "controller does not publish when only measurement is received" do
      start_supervised!(TestRobot)

      BB.PubSub.subscribe(TestRobot, [:actuator, :base_link, :joint1, :servo])

      {:ok, measurement_msg} =
        BB.Message.new(
          BB.Message.Sensor.JointState,
          :joint1,
          names: [:joint1],
          positions: [0.0]
        )

      BB.PubSub.publish(TestRobot, [:sensor, :base_link, :joint1, :encoder], measurement_msg)

      refute_output_after_a_step()
    end
  end

  describe "PID calculation" do
    test "proportional response to error" do
      start_supervised!(TestRobot)

      BB.PubSub.subscribe(TestRobot, [:actuator, :base_link, :joint1, :servo])

      {:ok, setpoint_msg} =
        BB.Message.new(
          BB.Message.Actuator.Command.Position,
          :joint1,
          position: 1.0
        )

      BB.PubSub.publish(TestRobot, [:actuator, :base_link, :joint1, :pid], setpoint_msg)

      {:ok, measurement_msg} =
        BB.Message.new(
          BB.Message.Sensor.JointState,
          :joint1,
          names: [:joint1],
          positions: [0.5]
        )

      BB.PubSub.publish(TestRobot, [:sensor, :base_link, :joint1, :encoder], measurement_msg)

      assert_receive {:bb, _, %BB.Message{payload: %{velocity: velocity}}}
      assert velocity > 0, "velocity should be positive when measurement < setpoint"
    end

    test "output is clamped to limits" do
      start_supervised!(TestRobot)

      BB.PubSub.subscribe(TestRobot, [:actuator, :base_link, :joint1, :servo])

      {:ok, setpoint_msg} =
        BB.Message.new(
          BB.Message.Actuator.Command.Position,
          :joint1,
          position: 1000.0
        )

      BB.PubSub.publish(TestRobot, [:actuator, :base_link, :joint1, :pid], setpoint_msg)

      {:ok, measurement_msg} =
        BB.Message.new(
          BB.Message.Sensor.JointState,
          :joint1,
          names: [:joint1],
          positions: [0.0]
        )

      BB.PubSub.publish(TestRobot, [:sensor, :base_link, :joint1, :encoder], measurement_msg)

      assert_receive {:bb, _, %BB.Message{payload: %{velocity: velocity}}}
      assert velocity <= 10.0, "velocity should be clamped to output_max"
    end
  end

  describe "validation" do
    defmodule DuplicateSourceRobot do
      @moduledoc false
      use BB

      controllers do
        controller(
          :bad_pid,
          {BB.PID.Controller,
           kp: 1.0,
           setpoint_topic: [:sensor, :joint1],
           setpoint_message: BB.Message.Sensor.JointState,
           setpoint_path: [:positions, 0],
           measurement_topic: [:sensor, :joint1],
           measurement_message: BB.Message.Sensor.JointState,
           measurement_path: [:positions, 1],
           output_topic: [:actuator, :joint1],
           output_message: BB.Message.Actuator.Command.Velocity,
           output_field: :velocity,
           output_frame_id: :joint1}
        )
      end

      topology do
        link :base_link do
        end
      end
    end

    test "rejects duplicate setpoint and measurement sources at runtime" do
      Process.flag(:trap_exit, true)

      assert {:error,
              {:shutdown,
               {:failed_to_start_child, BB.TopologySupervisor,
                {:shutdown,
                 {:failed_to_start_child, BB.ControllerSupervisor,
                  {:shutdown, {:failed_to_start_child, :bad_pid, {:invalid_config, msg}}}}}}}} =
               DuplicateSourceRobot.start_link([])

      assert msg =~ "setpoint and measurement must have different"
    end

    defmodule EmptySetpointPathRobot do
      @moduledoc false
      use BB

      controllers do
        controller(
          :bad_pid,
          {BB.PID.Controller,
           kp: 1.0,
           setpoint_topic: [:actuator, :joint1],
           setpoint_message: BB.Message.Actuator.Command.Position,
           setpoint_path: [],
           measurement_topic: [:sensor, :joint1],
           measurement_message: BB.Message.Sensor.JointState,
           measurement_path: [:positions, 0],
           output_topic: [:actuator, :joint1, :out],
           output_message: BB.Message.Actuator.Command.Velocity,
           output_field: :velocity,
           output_frame_id: :joint1}
        )
      end

      topology do
        link :base_link do
        end
      end
    end

    test "rejects empty setpoint_path at runtime" do
      Process.flag(:trap_exit, true)

      assert {:error,
              {:shutdown,
               {:failed_to_start_child, BB.TopologySupervisor,
                {:shutdown,
                 {:failed_to_start_child, BB.ControllerSupervisor,
                  {:shutdown, {:failed_to_start_child, :bad_pid, {:invalid_config, msg}}}}}}}} =
               EmptySetpointPathRobot.start_link([])

      assert msg =~ "setpoint_path cannot be empty"
    end

    defmodule EmptyMeasurementPathRobot do
      @moduledoc false
      use BB

      controllers do
        controller(
          :bad_pid,
          {BB.PID.Controller,
           kp: 1.0,
           setpoint_topic: [:actuator, :joint1],
           setpoint_message: BB.Message.Actuator.Command.Position,
           setpoint_path: [:position],
           measurement_topic: [:sensor, :joint1],
           measurement_message: BB.Message.Sensor.JointState,
           measurement_path: [],
           output_topic: [:actuator, :joint1, :out],
           output_message: BB.Message.Actuator.Command.Velocity,
           output_field: :velocity,
           output_frame_id: :joint1}
        )
      end

      topology do
        link :base_link do
        end
      end
    end

    test "rejects empty measurement_path at runtime" do
      Process.flag(:trap_exit, true)

      assert {:error,
              {:shutdown,
               {:failed_to_start_child, BB.TopologySupervisor,
                {:shutdown,
                 {:failed_to_start_child, BB.ControllerSupervisor,
                  {:shutdown, {:failed_to_start_child, :bad_pid, {:invalid_config, msg}}}}}}}} =
               EmptyMeasurementPathRobot.start_link([])

      assert msg =~ "measurement_path cannot be empty"
    end

    defmodule BadOutputFieldRobot do
      @moduledoc false
      use BB

      controllers do
        controller(
          :bad_pid,
          {BB.PID.Controller,
           kp: 1.0,
           setpoint_topic: [:actuator, :joint1],
           setpoint_message: BB.Message.Actuator.Command.Position,
           setpoint_path: [:position],
           measurement_topic: [:sensor, :joint1],
           measurement_message: BB.Message.Sensor.JointState,
           measurement_path: [:positions, 0],
           output_topic: [:actuator, :joint1, :out],
           output_message: BB.Message.Actuator.Command.Velocity,
           output_field: :nonexistent,
           output_frame_id: :joint1}
        )
      end

      topology do
        link :base_link do
        end
      end
    end

    test "rejects non-existent output_field at runtime" do
      Process.flag(:trap_exit, true)

      assert {:error,
              {:shutdown,
               {:failed_to_start_child, BB.TopologySupervisor,
                {:shutdown,
                 {:failed_to_start_child, BB.ControllerSupervisor,
                  {:shutdown, {:failed_to_start_child, :bad_pid, {:invalid_config, msg}}}}}}}} =
               BadOutputFieldRobot.start_link([])

      assert msg =~ "output_field :nonexistent not found"
    end
  end

  describe "path extraction with indexed access" do
    defmodule IndexedPathRobot do
      @moduledoc false
      use BB

      controllers do
        controller(
          :indexed_pid,
          {BB.PID.Controller,
           kp: 1.0,
           output_min: -10.0,
           output_max: 10.0,
           setpoint_topic: [:sensor, :setpoint],
           setpoint_message: BB.Message.Sensor.JointState,
           setpoint_path: [:positions, 1],
           measurement_topic: [:sensor, :measurement],
           measurement_message: BB.Message.Sensor.JointState,
           measurement_path: [:positions, 2],
           output_topic: [:actuator, :output],
           output_message: BB.Message.Actuator.Command.Velocity,
           output_field: :velocity,
           output_frame_id: :joint,
           rate: 100}
        )
      end

      topology do
        link :base_link do
        end
      end
    end

    test "extracts values at correct indices" do
      start_supervised!(IndexedPathRobot)

      BB.PubSub.subscribe(IndexedPathRobot, [:actuator, :output])

      {:ok, setpoint_msg} =
        BB.Message.new(
          BB.Message.Sensor.JointState,
          :arm,
          names: [:j0, :j1, :j2],
          positions: [0.0, 1.5, 0.0]
        )

      BB.PubSub.publish(IndexedPathRobot, [:sensor, :setpoint], setpoint_msg)

      {:ok, measurement_msg} =
        BB.Message.new(
          BB.Message.Sensor.JointState,
          :arm,
          names: [:j0, :j1, :j2],
          positions: [0.0, 0.0, 1.0]
        )

      BB.PubSub.publish(IndexedPathRobot, [:sensor, :measurement], measurement_msg)

      assert_receive {:bb, _, %BB.Message{payload: %{velocity: velocity}}}
      assert velocity > 0.0, "error = 1.5 - 1.0 = 0.5, so velocity should be positive"
    end
  end
end
