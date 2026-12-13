# Mobile Robot Project — V6

Полная исходная папка проекта ROS 2 Jazzy / Gazebo Sim. Восстановлена из исходного архива `robot_debug.tar.gz` и последовательных обновлений до V6. Управляющий алгоритм, мир, модель и скрипт запуска V6 сохранены без изменений.

## Содержимое

- `ros_project_scene/worlds/simple.world` — используемая трасса, ограждения, старт/финиш и сцена Gazebo.
- `ros_project_scene/worlds/empty.world` — дополнительный мир.
- `ros_project_scene/models/` — исходные модели, COLLADA-модель трассы и текстуры.
- `ros_project_scene/urdf/` — модель робота, датчики и плагины.
- `ros_project_scene/config/` — настройки контроллеров, моста ROS–Gazebo и RViz.
- `ros_project_scene/launch/bringup.launch.py` — файл запуска.
- `ros_project_scene/ros_project_scene/` — исходный код управления и обработки датчиков.
- `ros_project_scene/checks/` — расчётные проверки (в том числе предыдущих версий).
- `start_robot_v6.sh` — запуск рабочей версии V6. Старые скрипты V3–V5 сохранены только как часть истории; не используйте их для запуска V6.

## Первый запуск на другом компьютере

Необходимы Ubuntu 24.04, ROS 2 Jazzy и совместимый Gazebo Harmonic. ROS 2 и системные зависимости не входят в архив. Установите их заранее, если они отсутствуют.

После распаковки откройте терминал в папке `mobile_robot_project`. Если ROS 2 Jazzy и rosdep уже установлены и настроены, зависимости пакета можно установить так:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install python3-venv python3-colcon-common-extensions python3-numpy python3-opencv
rosdep update
rosdep install --from-paths ros_project_scene --ignore-src --rosdistro jazzy -r -y
```

Создайте локальное Python-окружение (один раз):

```bash
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -c 'import rclpy, numpy, cv2, cv_bridge'
```

Затем запустите:

```bash
bash start_robot_v6.sh
```

Скрипт собирает пакет и запускает Gazebo, RViz, контроллеры и автономное движение. Второй терминал не требуется. Для остановки нажмите Ctrl+C в терминале запуска. V6 не останавливается автоматически после круга.

В архиве отсутствуют сгенерированные каталоги сборки, логи и машинозависимое окружение `.venv`: они создаются локально. Файлы текущего проекта на компьютере пользователя, которые не входили в исходный архив или обновления, в эту реконструкцию не входят.
