#!/bin/bash

echo "=========================================="
echo "🚀 Запуск системи для тестового завдання"
echo "=========================================="
echo ""

# Перевірка чи запущені інші екземпляри
echo "🔍 Перевірка запущених процесів..."
if pgrep -x "gz" > /dev/null; then
    echo "⚠️  Gazebo вже запущений!"
    read -p "Зупинити попередній екземпляр? (y/n): " -n 1 -r
    echo
    if [[ $REPLY =~ ^[Yy]$ ]]; then
        killall gz
        sleep 2
    fi
fi

if pgrep -f "sim_vehicle.py" > /dev/null; then
    echo "⚠️  ArduPilot SITL вже запущений!"
    read -p "Зупинити попередній екземпляр? (y/n): " -n 1 -r
    echo
    if [[ $REPLY =~ ^[Yy]$ ]]; then
        pkill -f "sim_vehicle.py"
        sleep 2
    fi
fi

echo ""
echo "=========================================="
echo "📦 Крок 1/3: Запуск Gazebo"
echo "=========================================="
gnome-terminal --title="Gazebo Simulator" -- bash -c "
    echo '🌍 Запуск Gazebo з моделлю Iris...';
    cd /home/ivan/ardupilot/ardupilot_gazebo;
    gz sim -v4 -r iris_runway.sdf;
    echo '';
    echo '❌ Gazebo зупинено';
    read -p 'Натисніть Enter для закриття...'
"

echo "⏳ Очікування запуску Gazebo (5 сек)..."
sleep 5

echo ""
echo "=========================================="
echo "🚁 Крок 2/3: Запуск ArduPilot SITL"
echo "=========================================="
gnome-terminal --title="ArduPilot SITL" -- bash -c "
    echo '🛩️  Запуск ArduPilot SITL з Gazebo...';
    cd /home/ivan/ardupilot;
    sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console;
    echo '';
    echo '❌ ArduPilot SITL зупинено';
    read -p 'Натисніть Enter для закриття...'
"

echo "⏳ Очікування ініціалізації ArduPilot (10 сек)..."
sleep 10

echo ""
echo "⏳ Очікування ініціалізації (5 сек)..."
echo "💡 Параметри ARMING_CHECK та GUID_OPTIONS будуть встановлені в місії"
sleep 5

echo ""
echo "=========================================="
echo "🎯 Крок 3/3: Запуск місії"
echo "=========================================="
echo "📋 Місія: arm → 10м → 5м → land"
echo ""
read -p "▶️  Натисніть Enter для запуску місії..."

cd /home/ivan/code/testove
python mission.py

echo ""
echo "=========================================="
echo "✅ Скрипт завершено!"
echo "=========================================="
echo ""
echo "💡 Gazebo та ArduPilot SITL все ще працюють в окремих вікнах"
echo "   Закрийте їх вручну або використайте: killall gz && pkill -f sim_vehicle.py"
echo ""
