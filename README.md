# Курсовий проєкт: автономна місія БПЛА в Gazebo + ArduPilot SITL + ROS 2

Розроблення та дослідження системи автономного керування БПЛА у симуляційному
середовищі. **Варіант 7.**

| Параметр | Значення |
|---|---|
| Базовий маршрут | R07: (4,6; −0,4) → (7,0; −1,1) → (8,2; 0,2) → (6,4; 1,4) → (4,6; 0,5) |
| Алгоритм планування | D: алгоритм Дейкстри, 8 сусідів, h = 0, вага 0 |
| Базовий безпечний відступ | 0,8 м |
| Базова гранична швидкість | 0,6 м/с |
| Допуск досягнення точки | 0,20 м |
| Згладжування | повторювати, доки є зміни |
| Досліджуваний параметр | безпечний відступ: 0,7 / 0,8 / 0,9 м |

Ціль кожної точки обчислюється від фактичного старту (x0, y0) за формулами
методички: `x_target = x0 − Δx`, `y_target = y0 − Δy`. Похибка точки:
`e = √((x_actual − x_target)² + (y_actual − y_target)²)`.

## Що робить система

1. Чекає готовності ArduPilot, сервісів, одометрії, LiDAR, карти SLAM і TF (FR-1).
2. Проходить pre-arm check, вмикає GUIDED, озброює двигуни, злітає на 2 м (FR-2).
3. Будує карту зайнятості через `slam_toolbox` з 2D LiDAR (FR-3, FR-4).
4. Для кожної точки R07 планує шлях алгоритмом Дейкстри з 8 сусідами по карті,
   розширеній на безпечний відступ, без зрізання кутів, і згладжує його (FR-5, FR-6).
5. Летить уздовж шляху командами швидкості `/ap/v1/cmd_vel` з обмеженням 0,6 м/с
   (FR-7) і фіксує похибку кожної точки (FR-8).
6. Коли на шляху з'являється нова перешкода (карта SLAM + свіжі точки LiDAR),
   зупиняється, отримує новий шлях і продовжує місію (FR-9, FR-10).
7. Після останньої точки вмикає LAND (FR-11). Якщо дані застаріли, шляху немає,
   перешкода ближча за 0,3 м або вийшов час, виконує аварійну посадку (FR-12).
8. Записує журнали, телеметрію, плани, знімки карти й підсумкові показники (FR-13).

## Вимоги

* Windows 10/11, macOS або Linux з Docker Desktop / Docker Engine і Compose v2.
* ≈ 16 ГБ вільного місця для базового образу, 8 ГБ ОЗП.
* Базовий образ `fpv-coursework:ardupilot` з лабораторної роботи 2 (ROS 2 Humble,
  Gazebo Harmonic, ArduPilot SITL, `ardupilot_gz`, `slam_toolbox`, noVNC).
  Збирається один раз з `docker/base/Dockerfile` (див. «Збирання та запуск»).
* Для аналізу на хост-машині (необов'язково): Python ≥ 3.10, `numpy`, `matplotlib`.

## Структура репозиторію

```
coursework/
├── docker/                    Dockerfile курсової, старт симулятора, вигляд GUI; base/ – базовий образ
├── docker-compose.yaml        контейнер fpv-kp, порт 6080 (noVNC)
├── scripts/                   запуск експериментів, тестів, T1, перешкод
├── src/fpv_coursework/        ROS 2 пакет (ament_python)
│   ├── config/                variant_7.yaml, routes.yaml, slam_toolbox.yaml, scenarios/
│   ├── launch/                sim.launch.py, mission.launch.py
│   ├── fpv_coursework/core/   алгоритми без залежності від ROS (тестуються юніт-тестами)
│   │   ├── planning/          пошук на графі, евристики, сусідства, таблиця алгоритмів A–D
│   │   ├── grid_map.py        карта, розширення перешкод на відступ
│   │   ├── path_processing.py скорочення та згладжування шляху
│   │   ├── route_planner.py   планування однієї ділянки, перевірка блокування
│   │   ├── path_follower.py   команди швидкості вздовж шляху
│   │   ├── mission_manager.py точки маршруту, формули цілей і похибки
│   │   ├── safety_monitor.py  тайм-аути, відстані LiDAR
│   │   └── metrics.py         показники таблиці 7
│   ├── fpv_coursework/ros/    вузли ROS 2: planner_node, mission (стан-машина), obstacle_spawner_node
│   └── test/                  автоматизовані тести (pytest)
├── analysis/                  таблиці й графіки з результатів, схема лабіринту, порівняння A–D
├── results/                   t1_system_check.txt, tables/, figures/, tests/, runs/<run_id>/
└── docs/                      пояснювальна записка
```

## Збирання та запуск

Усі команди виконуються з каталогу `coursework`.

```powershell
docker build -t fpv-coursework:ardupilot docker/base
docker compose build
```

Перша команда збирає базовий образ (ArduPilot і Gazebo з вихідного коду), це
довго, але потрібно лише раз. Якщо образ `fpv-coursework:ardupilot` уже є з
лабораторної роботи 2, її можна пропустити.

Запуск симулятора (Gazebo, ArduPilot SITL, DDS-агент, міст ROS–Gazebo). Під час
старту контейнер сам виконує `colcon build` пакета:

```powershell
docker compose up -d
```

Вікно Gazebo відкривається в браузері: <http://localhost:6080/vnc.html>.

### Сценарії за номером (рекомендовано)

Кожен сценарій таблиці 5 методички запускається окремо за номером; кілька
номерів виконуються почергово, кожен політ — на щойно перезапущеному симуляторі:

| Номер | Сценарій | Польотів |
|---|---|---|
| `1` | T1 — перевірка системи (світ, теми, сервіси, TF, pre-arm) | 0 |
| `2` | T2 — маршрут R07 без додаткової перешкоди | 1 |
| `3` | T3 — статична перешкода, створена до зльоту | 1 |
| `4` | T4 — статична перешкода до зльоту і динамічна, що з'являється в польоті; обидві на траєкторії | 1 |
| `5` | T5 — T3 і T4 з відступом 0,7 / 0,8 / 0,9 м | 6 |
| `5.1` / `5.2` / `5.3` | T5 лише з відступом 0,7 / 0,8 / 0,9 м (T3 + T4) | 2 |

```powershell
.\scripts\scenario.ps1 1
.\scripts\scenario.ps1 4 -Rviz
.\scripts\scenario.ps1 2,3,4
.\scripts\scenario.ps1 5
```

`-Rviz` відкриває RViz2, `-DryRun` лише показує план запусків. Результати —
`results/runs/scen<N>_<час>/`, після кожного польоту виводяться показники, а в
кінці — зведена таблиця. Запуски, з яких зроблено пояснювальну записку
(`t2_run1`, `t3_run1`, …), не перезаписуються.

Одна місія на щойно перезапущеному симуляторі (скрипт чекає готовності EKF,
запускає SLAM і вузли, після посадки виводить показники):

```powershell
.\scripts\run_experiment.ps1 -Scenario t2_no_obstacle -RunId t2_run1
```

Інші сценарії та параметри:

```powershell
.\scripts\run_experiment.ps1 -Scenario t4_dynamic -RunId t4_run1 -SafetyMargin 0.9
```

Те саме з RViz2 (відкривається праворуч від Gazebo в тому самому вікні noVNC):

```powershell
.\scripts\run_experiment.ps1 -Scenario t4_dynamic -RunId video_t4 -Rviz
```

RViz2 показує карту SLAM `/map`, конфігураційний простір (перешкоди, розширені
на безпечний відступ) `/coursework/inflated_map`, скан `/scan`, запланований
шлях `/planned_path`, фактичну траєкторію `/executed_path` і позу
`/drone_pose_rviz`; конфігурація — `config/mission.rviz`. Теми візуалізації
мають QoS Transient Local, усі вузли працюють з `use_sim_time`. Перетворення
NED↔ENU не потрібне: інтерфейс ArduPilot DDS і одометрія Gazebo вже в ENU.
Список відображень відкривається в RViz2 через меню Panels → Displays.
Щоб вивести на передній план інше вікно, клацни по ньому в нижній панелі noVNC.

Кожен запуск дописує рядок у спільну таблицю `results/experiments.csv`
(сценарій, відступ, результат, довжина, час планування і перепланування,
повороти, перебудови, час місії, мінімальна відстань, похибка точок).

Усі експерименти (T1–T5) поспіль:

```powershell
.\scripts\run_all_experiments.ps1
```

Обробка результатів (таблиці `results/tables`, графіки `results/figures`):

```powershell
python analysis/analyze.py
```

Запуск усередині контейнера без PowerShell:

```bash
docker exec -it fpv-kp bash
bash scripts/run_mission.sh scenario:=t3_static run_id:=t3 safety_margin:=0.8
```

Аргументи `mission.launch.py`: `scenario`, `run_id`, `results_dir`, `algorithm`
(A–D), `safety_margin`, `smoothing_mode` (none | single | until_converged),
`max_speed`, `waypoint_tolerance`, `rviz` (true | false). Решта параметрів у
`config/variant_7.yaml`.

### Демонстрація на захисті

```powershell
.\scripts\run_demo.ps1
```

Демо відкриває Gazebo і RViz2 (без RViz2: `.\scripts\run_demo.ps1 -NoRviz`).
Під час польоту перешкоду в позиції, яку назве керівник, додає команда
(координати у системі світу, старт дрона в точці (8,4; 1,6)):

```powershell
.\scripts\spawn_obstacle.ps1 -X 5.8 -Y 1.4
```

## Зупинка

Місія завершується сама після посадки; launch зупиняє всі вузли. Примусова
зупинка: `Ctrl+C` у вікні запуску (вузол місії записує підсумок). Під час
зупинки `obstacle_spawner_node` у блоці `finally` видаляє всі перешкоди
сценарію і перешкоди `demo_box_*`, додані через `spawn_obstacle`. Симулятор:

```powershell
docker compose down
```

## Перевірка

Автоматизовані тести з покриттям, однією командою (у контейнері, де є ROS 2):

```powershell
.\scripts\run_tests.ps1
```

Звіти: `results/tests/pytest.txt`, `coverage_core.txt`, `coverage_all.txt`,
`junit.xml`. Тести алгоритмів, що не залежать від ROS, можна запустити й на хості:
`cd src/fpv_coursework; python -m pytest test`. Тести шару ROS там пропускаються.

Перевірка готовності системи (T1), коли симулятор запущено:

```powershell
docker exec fpv-kp bash /workspace/coursework/scripts/check_system.sh
```

## Тестові сценарії

| Код | Сценарій | Файл |
|---|---|---|
| T1 | Перевірка запуску системи | `scripts/check_system.sh` → `results/t1_system_check.txt` |
| T2 | Маршрут без додаткової перешкоди | `config/scenarios/t2_no_obstacle.yaml` |
| T3 | Статична перешкода 0,4×0,4×3 м у (2,6; 2,35), створена до зльоту, на ділянці P1→P2 | `t3_static.yaml` |
| T4 | Дві перешкоди 0,4×0,4×3 м на траєкторії: статична у (2,6; 2,35) на ділянці P1→P2, створена до зльоту, і динамічна у (5,82; 1,40) на ділянці старт→P1, з'являється після 1 м польоту | `t4_dynamic.yaml` |
| T5 | T3 і T4 з відступом 0,7 / 0,8 / 0,9 м | `run_all_experiments.ps1` |

## Отримані результати

З базовим відступом 0,8 м усі місії завершилися досягненням п’яти точок і
штатною посадкою (`python analysis/analyze.py` → `results/tables`, `results/figures`).

| Запуск | Відступ, м | Довжина плану, м | Час місії, с | Перебудов | Сер. похибка, м | Мін. LiDAR, м |
|---|---|---|---|---|---|---|
| T2 | 0,8 | 13,37 | 46,0 | 2 | 0,071 | 0,85 |
| T3 | 0,7 / 0,8 / 0,9 | 14,01 / 14,21 / 14,45 | 46,9 / 48,4 / 49,7 | 1 / 3 / 3 | 0,075 / 0,077 / 0,078 | 0,63 / 0,72 / 0,82 |
| T4 | 0,7 / 0,8 | 14,02 / 14,24 | 56,2 / 57,0 | 2 / 2 | 0,074 / 0,073 | 0,65 / 0,71 |

T4 з відступом 0,9 м: завершено 1 з 3 запусків. P1 і P2 лежать за 1,01 м від статичної
перешкоди, а
карта SLAM зсувається на 0,1–0,2 м, тому точка може потрапити в заборонену
зону. Тоді місія завершується безпечною посадкою через 20 с без шляху.

Тести: 92 пройдено; покриття коду без обгорток ROS – 99 %, усього власного коду – 63 %.

Пояснювальна записка: `docs/Пояснювальна_записка_КП_варіант_7.docx` (і `.pdf`),
генерується командою `python docs/build_note.py`; зміст і PDF оновлює
`docs/export_pdf.ps1` (потрібен Microsoft Word).

Порівняння алгоритмів A–D на картах, записаних у польоті (15 задач):
`python analysis/compare_algorithms.py` → `results/tables/algorithms.csv`.

Презентація: `docs/Презентація_КП_варіант_7.pptx`, генерується командою `node docs/presentation/build_deck.js`.

## Світ і старт дрона

Використовується стандартний світ ArduPilot `maze.sdf` (пакет
`ardupilot_gz_gazebo`, без змін), той самий, що в лабораторній роботі 2.

Зі старту (9; 9) з лабораторної роботи 2 маршрут R07 виконати не можна: P2
потрапляє у стіну y = 10, а P1 і P4 лежать за 0,5 м від стін, ближче за відступ
0,8 м. Тому змінено лише початкове положення дрона: **(8,4; 1,6)**. Від нього
точки R07 мають координати P1(3,8; 2,0), P2(1,4; 2,7), P3(0,2; 1,4),
P4(2,0; 0,2), P5(3,8; 1,1), і кожна віддалена від стін щонайменше на 1,1 м.
Схему будує `python analysis/maze_plan.py` (`results/figures/maze_plan.png`).
Інший старт: `ros2 launch fpv_coursework sim.launch.py x:=… y:=…`.

## Основні теми та сервіси

| Тема / сервіс | Тип | Хто публікує → хто читає |
|---|---|---|
| `/scan` | LaserScan | міст Gazebo → slam_toolbox, planner_node, mission_node |
| `/odometry` | Odometry | міст Gazebo → planner_node, mission_node |
| `/map` | OccupancyGrid | slam_toolbox → planner_node |
| `/tf` (map→odom, odom→base_link) | TF | slam_toolbox, міст → planner_node |
| `/ap/v1/status`, `/ap/v1/cmd_vel` | Status, TwistStamped | ArduPilot DDS ↔ mission_node |
| `/ap/v1/prearm_check`, `mode_switch`, `arm_motors`, `experimental/takeoff` | сервіси | mission_node → ArduPilot |
| `/coursework/goal`, `/coursework/replan_request` | String (JSON) | mission_node → planner_node |
| `/planned_path` | Path (transient local) | planner_node → RViz2 |
| `/coursework/inflated_map` | OccupancyGrid (C-space) | planner_node → RViz2 |
| `/executed_path`, `/drone_pose_rviz` | Path, PoseStamped (transient local) | mission_node → RViz2 |
| `/coursework/planner_event`, `/coursework/planner_status` | String (JSON) | planner_node → mission_node |
| `/coursework/mission_status` | String (JSON) | mission_node → obstacle_spawner_node |
| `/coursework/obstacle_event` | String (JSON) | obstacle_spawner_node → mission_node |

## Використані джерела та запозичення

* Методичні вказівки до курсового проєкту з дисципліни; лабораторні роботи 2 і 7.
* Шаблон стан-машини з обробниками станів (`FlightState` + `StateHandler`) і
  виклики сервісів ArduPilot взято з прикладу лабораторної роботи 2 й розширено.
* `ardupilot_gz_bringup/launch/robots/iris_lidar.launch.py` (ArduPilot, GPL-3.0)
  і світ `ardupilot_gz_gazebo/worlds/maze.sdf` використовуються без змін.
* Конфігурація `slam_toolbox.yaml` побудована на `online_async.yaml` з пакета
  slam_toolbox (S. Macenski, LGPL-2.1) зі зміненими параметрами.
* E. W. Dijkstra, *A note on two problems in connexion with graphs*, 1959.
* Документація: ArduPilot ROS 2 / DDS, Gazebo Harmonic, ROS 2 Humble.
