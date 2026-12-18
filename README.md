# Курсовий проєкт: автономний політ БПЛА в лабіринті

Дисципліна «Програмно-апаратне забезпечення систем рухомих об'єктів», варіант 14.
Павлюк Андрій Сергійович, ІР-33, НУ «Львівська політехніка».

Gazebo Harmonic + ArduPilot SITL + ROS 2 Humble + Cartographer (2D SLAM) + Python.
Дрон злітає, проходить маршрут R14 у лабіринті `maze.sdf`, будуючи карту за LiDAR і
плануючи шлях алгоритмом Dijkstra, обходить статичні й динамічні перешкоди та сідає.

## Варіант 14

| Параметр | Значення |
|---|---|
| Маршрут | R14: Δ = (5,2; −0,4) → (7,8; 1,4) → (8,2; 0,2) → (5,8; −1,1) → (4,0; 0,5) |
| Цілі | формули (3), (4): x = x0 − Δx, y = y0 − Δy |
| Алгоритм | D — Dijkstra, 8 сусідів, діагональ √2, без перетину кута перешкоди |
| Безпечний відступ | 0,5 м (досліджується: 0,4 / 0,5 / 0,6 м) |
| Гранична швидкість | 0,6 м/с |
| Допустима помилка точки | 0,20 м |
| Згладжування | до припинення змін |

### Зміщена точка

| Точка | Δx; Δy за методичкою, м | Ціль, м | Причина | Δx; Δy після зміщення, м | Відстань до стіни, м |
|---|---|---|---|---|---|
| P5 | 4,0; 0,5 | (−4,0; −0,5) | на стіні x = −4 | 4,7; 0,5 | 0,6 |

Точки P1–P4 розташовані не ближче 0,7 м до стін і не змінювались. Похибка рахується відносно
зміщених точок.

## Вимоги

- Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic, `ros-humble-cartographer-ros`
- робочий простір ArduPilot `~/ardu_ws` з `ardupilot_gz` (у `iris_maze.launch.py` додано
  `--render-engine-gui ogre` і `--render-engine-server ogre`)
- `python3-pytest-cov` для тестів

## Структура

| Шлях | Призначення |
|---|---|
| `src/fpv_course/fpv_course/flight_state.py`, `flight_test_node.py`, `handlers/` | автомат станів польоту (основа — приклад викладача з лаб. 2) |
| `src/fpv_course/fpv_course/handlers/climbing.py`, `planning.py`, `following_path.py`, `point_reached.py` | стани місії |
| `src/fpv_course/fpv_course/mission_node.py` | вузол місії: карта, LiDAR, TF, планування, безпека, журнали |
| `src/fpv_course/fpv_course/grid_map.py` | карта: метри ↔ клітини, безпечний відступ |
| `src/fpv_course/fpv_course/planner.py` | Dijkstra / A* / Weighted A* (таблиця 10 методички) |
| `src/fpv_course/fpv_course/path_tools.py` | згладжування, довжина, переходи, повороти |
| `src/fpv_course/fpv_course/route.py` | контрольні точки, похибка, рух уздовж шляху |
| `src/fpv_course/fpv_course/safety.py` | аналіз LiDAR |
| `src/fpv_course/fpv_course/metrics.py` | показники експерименту, CSV |
| `src/fpv_course/fpv_course/obstacle_node.py` | перешкода-стовп у Gazebo (статична або динамічна) |
| `src/fpv_course/config/mission.yaml` | усі параметри місії |
| `src/fpv_course/config/cartographer.lua` | налаштування SLAM |
| `src/fpv_course/config/mission.rviz` | вигляд RViz (карта, шлях, дрон) |
| `src/fpv_course/test/` | модульні тести |
| `scripts/` | запуск, зупинка, перевірка, перешкоди, експерименти, рисунки |
| `results/` | результати польотів (T2, перешкоди, T5) |

Стани місії: `WAITING_FOR_SYSTEM → PREARM_CHECK → SETTING_GUIDED → ARMING → TAKING_OFF →
HOVERING (набір висоти) → PLANNING ⇄ FOLLOWING_PATH → POINT_REACHED → … → LANDING →
WAITING_FOR_LANDING → FINISHED`. Втрата даних, тайм-аут або відсутність шляху → `LANDING`.

## Збірка і тести

```bash
cd fpv_course
source /opt/ros/humble/setup.bash && source ~/ardu_ws/install/setup.bash
colcon build --symlink-install
scripts/run_tests.sh            # модульні тести + покриття
```

## Запуск і сценарії методички

```bash
scripts/start_sim.sh            # Gazebo + ArduPilot + SLAM + RViz; чекає готовності
scripts/stop_sim.sh             # зупинка всього
```

| Сценарій | Команди |
|---|---|
| T1 базовий запуск | `scripts/start_sim.sh && scripts/check_system.sh` |
| T2 маршрут без перешкод | `scripts/run_mission.sh` |
| T3 статична перешкода | `scripts/spawn_obstacle.sh 0.8 2.0` до зльоту, потім `scripts/run_mission.sh run_label:=obstacles` |
| T4 динамічна перешкода | під час польоту в іншому терміналі: `scripts/spawn_obstacle.sh` |
| T5 досліджуваний параметр | `scripts/run_experiments.sh` (3 польоти: відступ 0,4 / 0,5 / 0,6 м) |

Будь-який параметр з `mission.yaml` можна перевизначити: `scripts/run_mission.sh safety_margin:=0.4`.
Динамічна перешкода ставиться у випадковій точці поточного шляху на 1,5–3 м попереду дрона,
не ближче 0,6 м до стін і 1 м до цілі, і лише там, де прохід до цілі залишається.

## Результати і журнали

- `logs/results.csv` — рядок показників на кожен політ; `logs/telemetry_<run>.csv` — траєкторія;
  `logs/paths_<run>.csv` — усі побудовані шляхи; `logs/map_<run>.npz` — карта; `logs/mission_*.log`.
- `python3 scripts/plot_run.py <run>` — рисунок: карта, шляхи, траєкторія, точки.
- `results/T5/experiments.csv`, `experiments_table.md`, `experiments.png` — таблиця і графіки T5.

## Особливості середовища і проєктні рішення

- VMware: сервер Gazebo рендериться на CPU (`LIBGL_ALWAYS_SOFTWARE=1`), бо GPU-лідар на
  віртуальному відеоадаптері повертав хибні відстані; вікно Gazebo — OGRE1.
- 2D-лідар (`lidar_dim:=2`), бо Cartographer налаштований на 2D SLAM. Роздільність карти 0,1 м.
- Cartographer: `published_frame = odom` (odom → base_link публікує Gazebo); висока довіра до
  одометрії (у довгих коридорах зіставлення сканів «ковзало»); IMU не використано — у моделі iris
  він перевернутий на 180° відносно `imu_link`; `hit_probability = 0.7`.
- Клітинка зайнята, якщо значення > 50: рівно 50 Cartographer ставить на межі оглянутої області.
- Пам'ять перешкод: клітинка, яку SLAM хоч раз показав зайнятою, лишається перешкодою до кінця місії.
- Точки LiDAR ближче 3 м додаються в карту планування — реакція на перешкоду до оновлення SLAM.
- Невідомі клітини прохідні з вартістю ×1,5; виконання такого шляху контролюється LiDAR.
- Висота — з `/odometry` (2D SLAM обнуляє z у системі `map`). Курс дрона не змінюється:
  керування вектором швидкості, LiDAR 360°.
- ArduPilot ~3 с тримає останню команду швидкості, тому для зупинки завжди надсилається нуль.

## Використані джерела

- Код станів польоту (`flight_state.py`, `flight_test_node.py`, `main.py`, `handlers/` крім
  climbing, planning, following_path, point_reached) — приклад із методичних вказівок до лаб. роботи №2.
- `config/cartographer.lua` — на основі ArduPilot/ardupilot_ros (GPLv3+).
- ArduPilot ROS 2 / Gazebo: https://ardupilot.org/dev/docs/ros2-gazebo.html
