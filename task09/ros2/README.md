# Один ROS 2 узел в MuJoCo и Gazebo

В обоих симуляторах приводите локоть из −0,45 к −0,60 рад. Сначала подайте одну абсолютную команду и измерьте отклик. Затем подключите сеть из [стенда MuJoCo](../mujoco/) к обратной связи. Команда и измерение проходят через ROS 2 Jazzy. Для самопроверки доступны [измеренные прогоны](evidence/README.md).

Чтобы изучить отклик без установки, откройте [запись движения в браузере](replay.html) из локальной копии репозитория и нажмите **Пуск**. Чтобы получить собственную запись, выполните [опыт в Docker](#опыт-в-docker-на-пять-минут).

## Быстрый старт в Docker

На Linux с Docker Engine или на Mac с Apple Silicon и Docker Desktop понадобятся Compose v2 и соседний каталог `../mujoco`. Откройте терминал в каталоге `ros2`, где лежат этот файл и `compose.yaml`. Выполните первую сборку заранее. Она скачивает публичный базовый образ ROS 2 Jazzy / Ubuntu 24.04 и пакеты обоих симуляторов, затем собирает `elbow_lab`. В контекст сборки входят соседние каталоги `ros2` и `mujoco`. В образ копируются исходники ROS-пакета, модель и политика.

```bash
export LOCAL_UID="$(id -u)" LOCAL_GID="$(id -g)"
mkdir -p runs
docker compose build bench
docker compose up -d bench
```

Откройте **два терминала** в том же каталоге. В каждом войдите в один и тот же контейнер и подключите окружение пакета.

```bash
docker compose exec bench bash
source /opt/elbow_ws/install/setup.bash
```

Оба терминала окажутся в `/work`. В первом запустите `ros2 launch elbow_lab bench.launch.py backend:=mujoco`. Во втором, после активации контроллера, проверьте его состояние и снимите ступенчатый отклик.

```bash
ros2 control list_controllers
ros2 run elbow_lab probe --mode step --output runs/mujoco-step.csv
```

В каталоге `runs/` на компьютере появятся CSV движений и JSON с метриками. Дальше переходите к разделу «Ступень и политика». Для смены движка остановите launch через Ctrl+C и запустите `backend:=gazebo` в первом терминале. YAML профиля для исправления внутри контейнера удобно скопировать через `cp "$(ros2 pkg prefix --share elbow_lab)"/config/mujoco_transfer.yaml runs/repair.yaml` и редактировать файл на компьютере.

Симулятор и клиент обмениваются сообщениями внутри одного контейнера. После всех опытов нажмите Ctrl+C в терминале с `ros2 launch`, выйдите из контейнера командой `exit` в обоих терминалах и на компьютере выполните `docker compose down`. Собранный образ и файлы в `runs/` останутся для следующего занятия.

Сборка из публичного базового образа и работа двух терминалов проверены в Docker Desktop на Apple Silicon с Linux arm64. Оба движка записали трассы на хост, построение общего графика прошло в контейнере.

## Опыт в Docker на пять минут

Слева в браузере звено поворачивается к пунктирной линии. Справа виден угол из `/joint_states`. Проигрыватель читает запись ROS 2 с диска и изображает вид сверху. Для знакомства с окном самого симулятора откройте [демонстрацию штатного viewer MuJoCo](../mujoco/VIEWER.md).

1. **Откройте запись.** Из каталога `ros2` выполните `open replay.html` на macOS или `xdg-open replay.html` на Linux. Файл также открывается двойным щелчком. Даже без Docker и интернета на странице доступна [ступень, измеренная в MuJoCo через ROS 2](evidence/projector-step.csv). Нажмите **Пуск**, затем **Пауза** и переместите ползунок. На паузе сравните измеренный угол с заданием. Объясните, почему звено ещё движется после получения команды.
2. **Проследите путь команды.** Поднимите контейнер, подключите окружение в двух терминалах и запустите `backend:=mujoco` в первом, как в [быстром старте](#быстрый-старт-в-docker). Во втором выполните следующие команды.

   ```bash
   ros2 control list_controllers
   ros2 topic info /elbow_controller/joint_trajectory --verbose
   ros2 topic echo /joint_states --once
   ```

   Найдите `elbow_controller` в состоянии `active`, подписчика на `trajectory_msgs/msg/JointTrajectory` и угол сустава `left_elbow_pitch`. Пока проба не запущена, у топика команд может быть ноль издателей.
3. **Снимите движение.** Подайте ступень величиной 0,80 рад — от −1,05 до −0,25 рад. Из того же второго терминала выполните команду.

   ```bash
   ros2 run elbow_lab probe --mode step --start -1.05 --goal -0.25 --output runs/projector.csv
   ```

   Проба подготовит старт, отправит одну команду и запишет четыре секунды модельного времени. В браузере нажмите **Открыть свой CSV**, выберите на **компьютере** появившийся `runs/projector.csv` и нажмите **Пуск**. Перемотайте к двум секундам. В контрольном прогоне локоть впервые вошёл в допуск ±0,05 рад через 2,072 с, конечная ошибка составила 0,0011 рад. Сравните с `first_entry_s` и `final_error_rad` своего прогона.
4. **Перейдите к политике.** Откройте в том же проигрывателе [запись профиля переноса](evidence/mujoco-transfer.csv). Теперь само задание меняется ступенями. Найдите на графике следующий скачок задания и сравните его с измеренным углом в тот же момент.

Встроенный пример показывает каждый 25-й отсчёт и последний кадр. При выборе CSV проигрыватель читает все строки. Для остановки стенда нажмите Ctrl+C в терминале с `ros2 launch`, выйдите из контейнера в обоих терминалах и выполните `docker compose down` на компьютере.

## Подготовка на Ubuntu без Docker

На Ubuntu 24.04 с настроенным репозиторием ROS 2 установите зависимости. Начните в каталоге `ros2`, где находится это руководство. Рядом должен быть каталог `../mujoco` со сценой, кодом политики и весами — сборка устанавливает их в пакет `elbow_lab`.

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-matplotlib \
  ros-jazzy-ros-base ros-jazzy-ros2controlcli ros-jazzy-joint-state-broadcaster \
  ros-jazzy-joint-trajectory-controller ros-jazzy-robot-state-publisher ros-jazzy-xacro \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-mujoco-ros2-control
export ELBOW_PACKAGE="$PWD"
mkdir -p ~/elbow_ws
cd ~/elbow_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths "$ELBOW_PACKAGE"
source install/setup.bash
mkdir -p runs
```

В каждом следующем терминале выполните `cd ~/elbow_ws` и `source install/setup.bash`. Если используете `ROS_DOMAIN_ID` и `GZ_PARTITION`, задайте одинаковые значения в обоих терминалах. Сначала работайте с одним симулятором. Для сравнения остановите его и запустите второй.

## Запуск и проверка измерений

В первом терминале запустите MuJoCo. Оба движка работают без окна. Дождитесь сообщения об активации `elbow_controller`.

```bash
ros2 launch elbow_lab bench.launch.py backend:=mujoco
```

Во втором терминале проверьте, что оба контроллера активны, позиционный интерфейс занят, модельное время растёт и наблюдение содержит имя, угол и скорость.

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /clock --once
ros2 topic echo /joint_states --once
ros2 topic info /elbow_controller/joint_trajectory --verbose
```

`robot_state_publisher` публикует URDF из [общего описания](description/elbow.urdf.xacro). В одном варианте `mujoco_ros2_control/ros2_control_node` загружает MJCF и связывает именованный позиционный привод с интерфейсом сустава. В другом Gazebo загружает модель через `ros_gz_sim create`, системный плагин создаёт controller manager, а `ros_gz_bridge` передаёт `/clock`. Проверьте, где меняется реализация привода, а где используются одни [настройки контроллеров](config/controllers.yaml). [Плагин MuJoCo для Jazzy](https://control.ros.org/jazzy/doc/mujoco_ros2_control/mujoco_ros2_control/docs/hardware_interface.html) · [Интеграция Gazebo Harmonic](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html).

## Ступень и политика

Во втором терминале задайте имя запущенного движка. Проба сама приводит сустав к заданному старту, ждёт малой скорости и записывает фактическое исходное состояние. После этого она наблюдает 4 с времени симулятора.

```bash
engine=mujoco
ros2 run elbow_lab probe --mode step --output "runs/$engine-step.csv"
ros2 launch elbow_lab episode.launch.py backend:="$engine" profile:=reference \
  mode:=policy output:="$PWD/runs/$engine-policy.csv"
```

Режим `step` один раз отправляет абсолютную позицию в `/elbow_controller/joint_trajectory`. Режим `policy` выбирает сустав по имени в `/joint_states`, на новом наблюдении вызывает `Policy.target(q, dq, q_goal)` и публикует одноточечную траекторию. Поле `time_from_start` в каждом сообщении равно 20 мс. Период появления **следующего сообщения** задаётся параметром узла `decision_period_ms`.

Завершите первый launch через Ctrl+C. Повторите запуск с `backend:=gazebo` в первом терминале и обе команды выше с `engine=gazebo` во втором. Постройте сравнение ступеней.

```bash
ros2 run elbow_lab plot_runs runs/gazebo-step.csv runs/mujoco-step.csv --output runs/steps.png
```

В CSV поле `t` отсчитывает время от начала прогона. Каждый отсчёт сохраняет `stamp_ns`, `q` и `dq`. Поля `target` и `issued_ns` заполнены при выдаче команды. JSON рядом с CSV содержит число команд, медиану интервала между выдачами, конечную ошибку, время первого входа в допуск и результат удержания. Для удержания все отсчёты последних 0,3 с должны укладываться в ±0,05 рад при максимальном разрыве между измерениями 60 мс.

## Инцидент при переносе

После замены симулятора интегратор заметил другой отклик той же сети. В команде ниже используйте `engine` запущенного стенда и по очереди снимите прогоны профиля `transfer` в обоих симуляторах.

```bash
ros2 launch elbow_lab episode.launch.py backend:="$engine" profile:=transfer \
  output:="$PWD/runs/$engine-transfer.csv"
```

1. Вычислите интервал между соседними заполненными `issued_ns`, проверьте число команд за эпизод. По отдельности сравните частоту измерений и выдач. Сверьте SHA-256 весов и время точки траектории.
2. Найдите в [выборе профиля](launch/episode.launch.py) файл ROS-параметров проблемного стенда. Скопируйте его в `runs/repair.yaml`, отредактируйте настройку по результату измерений и повторите тот же запуск с дополнительным аргументом `config_file:="$PWD/runs/repair.yaml"` и новым `output`. Сравните с [номинальным профилем](config/reference.yaml).
3. Зафиксируйте, восстановился ли период. Отдельно укажите, вошёл ли угол в допуск и удержала ли его политика. Для сравнения трёх стартов передавайте `start:=-0.90`, `start:=-0.45`, `start:=-0.20` и новый файл результата в каждом запуске. Где отличаются отклики двух симуляторов при одинаковой частоте?
