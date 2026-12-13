# Автономный мобильный робот на ROS 2

Учебный проект по управлению мобильным роботом в Gazebo. Робот проходит замкнутую трассу, объезжает ограждения и останавливается после пересечения финиша.

## Принцип работы

Лидар определяет положение стен и свободное пространство. Алгоритм корректирует направление и скорость, проверяя возможные столкновения. Камера распознаёт зелёную панель над трассой. Для завершения проезда под панелью используется относительное вращение колёс. Глобальные координаты не используются.

## Структура

- `ros_project_scene/ros_project_scene/drive.py` — нода управления, подписки и команды приводам.
- `ros_project_scene/ros_project_scene/policy.py` — навигация, проверка столкновений и финиш.
- `ros_project_scene/urdf/` — модель робота.
- `ros_project_scene/worlds/` — трасса.
- `ros_project_scene/config/` — настройки контроллеров, моста и RViz.
- `ros_project_scene/launch/` — запуск симуляции.
- `ros_project_scene/checks/` — тесты и расчётные заезды.

## Запуск

Требуются Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, NumPy и OpenCV. На Arch Linux запуск выполняется внутри контейнера Ubuntu с ROS 2.

```bash
bash start_robot.sh
```

Скрипт собирает пакет и запускает Gazebo, контроллеры, RViz2 и ноду управления. Для завершения нажмите Ctrl+C.

## Проверка алгоритма

```bash
cd ros_project_scene
PYTHONPATH=. python3 -m unittest discover -s checks
PYTHONPATH=. python3 checks/bench_track.py
PYTHONPATH=. python3 checks/bench_slip.py
```

Расчётные заезды проверяют навигацию отдельно от физического движка Gazebo.
