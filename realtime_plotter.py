import matplotlib
matplotlib.use('TkAgg')  # Використовуємо TkAgg backend для стабільності
import matplotlib.pyplot as plt
from collections import deque


class RealtimePlotter:
    """Real-time графік висоти дрона"""

    def __init__(self, max_points=200):
        self.max_points = max_points

        # Дані
        self.times = deque(maxlen=max_points)
        self.altitudes = deque(maxlen=max_points)
        self.setpoints = deque(maxlen=max_points)

        # Створення графіка
        plt.ion()  # Interactive mode
        self.fig, self.ax = plt.subplots(figsize=(6, 4))  # Компактне вікно

        self.line_altitude, = self.ax.plot([], [], 'b-', label='Висота', linewidth=2)
        self.line_setpoint, = self.ax.plot([], [], 'r--', label='Setpoint', linewidth=2)

        self.ax.set_xlabel('Час (с)', fontsize=12)
        self.ax.set_ylabel('Висота (м)', fontsize=12)
        self.ax.set_title('Real-time висота дрона', fontsize=14, fontweight='bold')
        self.ax.legend(loc='upper right')
        self.ax.grid(True, alpha=0.3)

        plt.tight_layout()
        plt.show(block=False)

    def update(self, time_sec, altitude, setpoint):
        """Оновлює графік новими даними"""
        if not plt.fignum_exists(self.fig.number):
            return

        self.times.append(time_sec)
        self.altitudes.append(altitude)
        self.setpoints.append(setpoint)

        # Оновлення ліній
        self.line_altitude.set_data(list(self.times), list(self.altitudes))
        self.line_setpoint.set_data(list(self.times), list(self.setpoints))

        # Автомасштабування
        if len(self.times) > 0:
            self.ax.set_xlim(min(self.times), max(self.times) + 1)

            all_values = list(self.altitudes) + list(self.setpoints)
            if all_values:
                y_min = min(all_values) - 1
                y_max = max(all_values) + 1
                self.ax.set_ylim(y_min, y_max)

        # Оновлення відображення
        try:
            self.fig.canvas.draw()
            self.fig.canvas.flush_events()
            plt.pause(0.001)
        except Exception:
            pass

    def close(self):
        """Закриває графік"""
        plt.close(self.fig)

    def save(self, filename='altitude_plot.png'):
        """Зберігає графік"""
        self.fig.savefig(filename, dpi=150, bbox_inches='tight')
        print(f"📊 Графік збережено: {filename}")
