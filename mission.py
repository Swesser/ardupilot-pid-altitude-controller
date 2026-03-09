import sys
import time
from pymavlink import mavutil
from drone_controller import DroneController
from realtime_plotter import RealtimePlotter


class MissionConfig:
    TARGET_ALTITUDE_1 = 10.0
    TARGET_ALTITUDE_2 = 5.0
    DURATION_1 = 20
    DURATION_2 = 15
    GPS_TIMEOUT = 30
    GPS_FIX_REQUIRED = 3


def print_header():
    print("=" * 60)
    print("🚁 МІСІЯ: Altitude Control з PID")
    print("=" * 60)
    print()


def connect_to_drone(plotter):
    print("📡 Крок 1: Підключення до ArduPilot SITL")
    print("-" * 60)
    try:
        return DroneController('udp:127.0.0.1:14550', logger=None, plotter=plotter)
    except Exception as e:
        print(f"❌ Помилка підключення: {e}")
        print("\n💡 Перевірте:")
        print("   1. Запущений Gazebo: gz sim -v4 -r iris_simple.sdf")
        print("   2. Запущений SITL: sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console")
        print("   3. GUID_OPTIONS=8 встановлений в параметрах")
        sys.exit(1)


def wait_for_gps_fix(drone):
    print("\n⏳ Крок 2: Очікування GPS fix")
    print("-" * 60)
    start_time = time.time()

    while time.time() - start_time < MissionConfig.GPS_TIMEOUT:
        msg = drone.master.recv_match(type='GPS_RAW_INT', blocking=True, timeout=2)
        if msg:
            print(f"GPS fix type: {msg.fix_type} (потрібно ≥{MissionConfig.GPS_FIX_REQUIRED} для 3D fix)")
            if msg.fix_type >= MissionConfig.GPS_FIX_REQUIRED:
                print("✅ GPS 3D fix отримано!")
                return
        else:
            print("⏳ Очікування GPS даних...")
        time.sleep(1)

    print("❌ GPS fix не отримано за 30 секунд")
    print("💡 Перевірте чи Gazebo передає дані (немає 'No JSON sensor message')")
    sys.exit(1)


def set_param(drone, param_name, value, param_type):
    drone.master.mav.param_set_send(
        drone.master.target_system,
        drone.master.target_component,
        param_name.encode() if isinstance(param_name, str) else param_name,
        value,
        param_type
    )


def wait_param_confirmation(drone, expected_param_name):
    msg = drone.master.recv_match(type='PARAM_VALUE', blocking=True, timeout=3)
    if msg:
        param_id = msg.param_id.decode('utf-8').rstrip('\x00') if isinstance(msg.param_id, bytes) else msg.param_id
        if param_id == expected_param_name:
            print(f"✅ {param_id} підтверджено: {msg.param_value}")
        else:
            print(f"✅ {param_id} встановлено: {msg.param_value}")
    else:
        print(f"⚠️ Не вдалося підтвердити {expected_param_name} (timeout)")


def configure_parameters(drone):
    print("\n⚙️  Крок 3: Налаштування параметрів")
    print("-" * 60)

    print("Встановлення ARMING_CHECK=0...")
    set_param(drone, 'ARMING_CHECK', 0, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    wait_param_confirmation(drone, 'ARMING_CHECK')

    print("Встановлення GUID_OPTIONS=8...")
    set_param(drone, 'GUID_OPTIONS', 8, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    wait_param_confirmation(drone, 'GUID_OPTIONS')

    print("Встановлення GPS position hold параметрів...")
    set_param(drone, 'PSC_POSXY_P', 1.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(0.5)
    set_param(drone, 'PSC_VELXY_P', 2.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(0.5)

    print("✅ Параметри встановлено")


def prepare_drone(drone):
    print("\n🔄 Крок 4: Зміна режиму на STABILIZE")
    print("-" * 60)
    if not drone.set_mode('STABILIZE'):
        print("❌ Не вдалося змінити режим")
        sys.exit(1)

    print("\n🔧 Крок 5: Армування дрону")
    print("-" * 60)
    if not drone.arm():
        print("❌ Не вдалося армувати дрон")
        print("💡 Перевірте чи немає помилок в MAVProxy консолі")
        sys.exit(1)

    print("\n🎮 Крок 6: Зміна режиму на GUIDED")
    print("-" * 60)
    if not drone.set_mode('GUIDED'):
        print("❌ Не вдалося змінити режим")
        sys.exit(1)

    print("\n⏳ Крок 7: Пауза перед взльотом")
    print("-" * 60)
    print("Очікування 2 секунди для стабілізації...")
    time.sleep(2)
    print("✅ Готовий до взльоту")


def execute_altitude_phase(drone, altitude, duration, time_offset=0.0, reset_pid=True, phase_name=""):
    print(f"\n{phase_name}")
    print("-" * 60)
    print(f"Ціль: {altitude}м")
    print(f"Тривалість: {duration} секунд")
    print()

    try:
        return drone.hold_altitude(
            target_altitude=altitude,
            duration=duration,
            control_rate=40,
            time_offset=time_offset,
            reset_pid=reset_pid
        )
    except KeyboardInterrupt:
        print("\n⚠️ Місія перервана користувачем")
        print("🛬 Екстрене приземлення...")
        drone.land()
        drone.close()
        sys.exit(0)
    except Exception as e:
        print(f"\n❌ Помилка під час місії: {e}")
        drone.land()
        drone.close()
        sys.exit(1)


def shutdown_drone(drone):
    print("\n🛬 Крок 10: Приземлення")
    print("-" * 60)
    try:
        drone.land()
    except Exception as e:
        print(f"⚠️ Помилка під час приземлення: {e}")

    print("\n🔓 Крок 11: Disarm дрону")
    print("-" * 60)
    try:
        drone.disarm()
        print("✅ Дрон disarm'нуто")
    except Exception as e:
        print(f"⚠️ Помилка під час disarm: {e}")

    print("\n🔌 Крок 12: Закриття з'єднання")
    print("-" * 60)
    drone.close()


def save_mission_data(plotter, history_1, history_2):
    print("\n📊 Збереження графіка...")
    plotter.save('altitude_realtime.png')
    print("✅ Графік збережено: altitude_realtime.png")
    print("💡 Вікно графіка залишається відкритим - можете його переглянути")
    print("   Закрийте вікно коли закінчите")

    # Не закриваємо вікно, залишаємо його відкритим

    print("\n📊 Статистика:")
    print(f"   Місія 1: {len(history_1['time'])} точок даних")
    print(f"   Місія 2: {len(history_2['time'])} точок даних")
    print(f"   Загальний час: {history_1['time'][-1] + history_2['time'][-1]:.1f} секунд")

    print("\n💾 Збереження даних для графіків...")
    try:
        import pickle
        with open('mission_history.pkl', 'wb') as f:
            pickle.dump({'mission_1': history_1, 'mission_2': history_2}, f)
        print("✅ Дані збережено в mission_history.pkl")
        print("💡 Використовуйте plotter.py для візуалізації")
    except Exception as e:
        print(f"⚠️ Не вдалося зберегти дані: {e}")


def main():
    print_header()

    plotter = RealtimePlotter(max_points=500)
    drone = connect_to_drone(plotter)

    wait_for_gps_fix(drone)
    configure_parameters(drone)
    prepare_drone(drone)

    history_1 = execute_altitude_phase(
        drone,
        MissionConfig.TARGET_ALTITUDE_1,
        MissionConfig.DURATION_1,
        time_offset=0.0,
        phase_name="🚀 Крок 8: Підйом на 10 метрів з PID"
    )

    history_2 = execute_altitude_phase(
        drone,
        MissionConfig.TARGET_ALTITUDE_2,
        MissionConfig.DURATION_2,
        time_offset=MissionConfig.DURATION_1,
        reset_pid=False,
        phase_name="⬇️ Крок 9: Спуск на 5 метрів"
    )

    shutdown_drone(drone)
    save_mission_data(plotter, history_1, history_2)

    print("\n" + "=" * 60)
    print("✅ МІСІЯ ЗАВЕРШЕНА УСПІШНО!")
    print("=" * 60)
    print()
    print("💡 Вікно графіка залишається відкритим для перегляду")
    input("   Натисніть Enter щоб закрити графік і завершити програму...")

    plotter.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n⚠️ Програма зупинена користувачем")
        sys.exit(0)
