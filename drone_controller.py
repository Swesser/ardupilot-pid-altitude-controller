import time
from pymavlink import mavutil
from pid_controller import PIDController


class DroneController:
    DEFAULT_KP = 0.10
    DEFAULT_KI = 0.05
    DEFAULT_KD = 0.08
    LANDING_THRESHOLD = 0.3

    def __init__(self, connection_string='udp:127.0.0.1:14550', logger=None, plotter=None):
        self.master = self._connect(connection_string)
        self.pid = PIDController(
            kp=self.DEFAULT_KP,
            ki=self.DEFAULT_KI,
            kd=self.DEFAULT_KD,
            output_limits=(0.0, 1.0)
        )
        self._current_altitude = 0.0
        self._is_armed = False
        self.logger = logger
        self.plotter = plotter

    def _connect(self, connection_string):
        print(f"🔌 Підключення до дрону: {connection_string}")
        master = mavutil.mavlink_connection(connection_string)
        print("⏳ Очікування HEARTBEAT від дрону...")
        master.wait_heartbeat()
        print(f"✅ З'єднання встановлено! System ID: {master.target_system}")
        return master

    def arm(self):
        print("🔧 Армування дрону...")
        self._send_arm_command(1)
        return self._wait_for_arm()

    def disarm(self):
        print("🔧 Disarm дрону...")
        self._send_arm_command(0)
        self._is_armed = False
        print("✅ Дрон disarm")

    def _send_arm_command(self, arm_value):
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, arm_value, 0, 0, 0, 0, 0, 0
        )

    def _wait_for_arm(self, timeout=30):
        print("⏳ Очікування arm...")
        start_time = time.time()

        while time.time() - start_time < timeout:
            msg = self.master.recv_match(type='HEARTBEAT', blocking=False)
            if msg and msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                self._is_armed = True
                print("✅ Дрон армований!")
                return True
            time.sleep(0.1)

        print("❌ Timeout: дрон не армувався")
        return False

    def set_mode(self, mode_name):
        print(f"🔄 Зміна режиму на {mode_name}...")
        if mode_name not in self.master.mode_mapping():
            print(f"❌ Невідомий режим: {mode_name}")
            return False

        mode_id = self.master.mode_mapping()[mode_name]
        self.master.mav.set_mode_send(
            self.master.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id
        )
        time.sleep(1)
        print(f"✅ Режим змінено на {mode_name}")
        return True

    def get_altitude(self):
        msg = self.master.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=5)
        if msg:
            self._current_altitude = msg.relative_alt / 1000.0
            return self._current_altitude

        print("⚠️ Не вдалося отримати висоту")
        return self._current_altitude

    def send_attitude_target(self, thrust):
        time_boot_ms = int((time.time() * 1000) % (2**32))
        type_mask = 0b00000111
        quaternion = [1, 0, 0, 0]

        self.master.mav.set_attitude_target_send(
            time_boot_ms,
            self.master.target_system,
            self.master.target_component,
            type_mask,
            quaternion,
            0, 0, 0,
            thrust
        )

    def hold_altitude(self, target_altitude, duration, control_rate=20, time_offset=0.0, reset_pid=True):
        print(f"🎯 Утримання висоти {target_altitude}м протягом {duration}с")

        if reset_pid:
            self.pid.reset()

        history = {'time': [], 'setpoint': [], 'altitude': [], 'thrust': []}
        start_time = time.time()
        dt = 1.0 / control_rate
        loop_count = 0

        while time.time() - start_time < duration:
            loop_start = time.time()

            current_altitude = self.get_altitude()
            thrust = self.pid.compute(target_altitude, current_altitude)
            self.send_attitude_target(thrust)

            elapsed = time.time() - start_time
            self._update_history(history, elapsed, target_altitude, current_altitude, thrust)
            self._print_status(elapsed, current_altitude, target_altitude, thrust)
            self._update_plotter(elapsed, time_offset, current_altitude, target_altitude)

            self._maintain_control_rate(loop_start, dt)
            loop_count += 1

        self._print_summary(target_altitude, loop_count, time.time() - start_time)
        return history

    def _update_history(self, history, elapsed, target_altitude, current_altitude, thrust):
        history['time'].append(elapsed)
        history['setpoint'].append(target_altitude)
        history['altitude'].append(current_altitude)
        history['thrust'].append(thrust)

    def _print_status(self, elapsed, current_altitude, target_altitude, thrust):
        error = target_altitude - current_altitude
        print(f"⏱ {elapsed:5.1f}с | "
              f"Висота: {current_altitude:5.2f}м | "
              f"Ціль: {target_altitude:5.2f}м | "
              f"Error: {error:+5.2f}м | "
              f"Thrust: {thrust:.3f}")

    def _update_plotter(self, elapsed, time_offset, current_altitude, target_altitude):
        if self.plotter:
            self.plotter.update(elapsed + time_offset, current_altitude, target_altitude)

    def _maintain_control_rate(self, loop_start, dt):
        loop_time = time.time() - loop_start
        sleep_time = max(0, dt - loop_time)
        time.sleep(sleep_time)

    def _print_summary(self, target_altitude, loop_count, total_time):
        actual_rate = loop_count / total_time if total_time > 0 else 0
        print(f"✅ Утримання висоти {target_altitude}м завершено")
        print(f"📊 Реальна частота PID циклу: {actual_rate:.1f} Hz ({loop_count} ітерацій за {total_time:.1f}с)")

    def land(self):
        print("🛬 Приземлення...")
        self.set_mode('LAND')

        while True:
            altitude = self.get_altitude()
            print(f"   Висота: {altitude:.2f}м")
            if altitude < self.LANDING_THRESHOLD:
                print("✅ Дрон приземлився")
                break
            time.sleep(1)

    def close(self):
        print("🔌 Закриття з'єднання...")
        self.master.close()
