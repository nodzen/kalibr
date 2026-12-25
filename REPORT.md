# Kalibr slim: CLI и report.json v1

В `slim` только две команды: `kalibr_calibrate_cameras` и `kalibr_calibrate_imu_camera`. Графики строит портал. Здесь нет генерации PDF даже при запуске без новых флагов: `--no-pdf` и `--dont-show-report` оставлены для совместимости команд. Для PDF и GUI используйте [полную версию](https://github.com/nodzen/kalibr/tree/795765d3cea611dd9ea8d16867617f2446aff3c8) с matplotlib и wx.

## Сборка и запуск

```sh
# Из корня репозитория. Полная компиляция нативных библиотек по умолчанию.
docker build --platform linux/amd64 -f Dockerfile.worker --build-arg ARTIFACT_STAGE=source -t kalibr-worker:json .
# Если уже есть kalibr:latest с тем же нативным кодом: проверяем совпадение и переиспользуем .so.
# Python и CLI в обоих вариантах берутся из текущего дерева.
docker build --platform linux/amd64 -f Dockerfile.worker --build-arg ARTIFACT_STAGE=source --build-arg NATIVE_STAGE=cached -t kalibr-worker:json .

# Перейдите в каталог с данными; не подставляйте параметры шума другой IMU.
docker run --rm --platform linux/amd64 -v "$PWD:/data" kalibr-worker:json \
  kalibr_calibrate_cameras --bag /data/smoke.bag --topics /cam0/image_raw \
  --models pinhole-radtan --target /data/checkerboard.yaml --no-pdf --report-json /data/report.json

docker run --rm --platform linux/amd64 -v "$PWD:/data" kalibr-worker:json \
  kalibr_calibrate_imu_camera --bag /data/sync.bag --cams /data/smoke-camchain.yaml \
  --imu /data/imu.yaml --target /data/checkerboard.yaml --no-pdf --report-json /data/imucam.json
```

Проверка без ROS (нужен NumPy): `python3 aslam_offline_calibration/kalibr/test/test_quality_report.py`. Реализация: [quality_report.py](aslam_offline_calibration/kalibr/python/kalibr_common/quality_report.py). [Портал и проверки](https://github.com/nodzen/uav-calibration-server/tree/slim).

## Контракт

- `schema_version: 1`, `mode: camera | imucam`, `warnings: string[]`. Числа конечны, записаны без округления для экрана. Нет наблюдений — пустой массив, статистика `null` с причиной в `warnings`. При сбое решателя массив `cameras` может быть пуст.
- `solver`: `status` (`unknown`, `failed`, `converged`), `reason`, `iterations` (целое либо `null`). Для инкрементального режима известны итерации **последнего пакета**, но не общий признак сходимости. Для IMU берутся результаты Optimizer2. Это не оценка пригодности.
- `cameras[]`: `id`, `model`, `resolution: [ширина, высота]` в px, `processed_frames` (изображения после фильтров чтения), `used_frames` (с валидными точками), `valid_points`, `points: [[dx_px,dy_px,frame_index],…]`. Ошибка = измерение минус прогноз, оси в системе изображения. Индекс с нуля в последовательности финальных наблюдений, не номер сообщения bag. Для камеры пакеты отсортированы по времени после отбраковки.
- `raw`, `normalized` на каждой камере и каждом датчике IMU: `{mean, median, std}` для **длин** векторов, стандартное отклонение по совокупности. `raw` — `norm(error())` в px, рад/с или м/с²; `normalized` — `sqrt(evaluateError())` с весами Kalibr, безразмерно.
- Для новых отчётов `imucam` поле `cameras[].corner_sigma_px` — стандартное отклонение локализации угла из модели Kalibr (`--reprojection-sigma`), в пикселях. Портал может показать окружность радиуса `3 × corner_sigma_px`. Это не эмпирическое σ длин ошибок и не критерий брака. В старых отчётах поле может отсутствовать.
- Только `imucam`: у камеры есть `T_ci` (IMU0 → камера), `T_ic` (обратно), однородные матрицы 4×4 по строкам, перенос в метрах. `shift_s`: `t_imu = t_cam + shift_s`, `null` при отключённой оценке. `period_s` — медиана разностей исходных `header.stamp` камеры до прореживания в секундах. Без двух меток, при повторах, обратном ходе или коррекции часов период не используется. Сигнал синхронизации — строго `abs(shift_s) > period_s` при наличии обоих значений.
- `imus[]`: `id`, `gyro`, `accel`; у каждого помимо статистик есть `bias: [[t_s,x,y,z],…]` — оценка сплайна в системе датчика на его метках внутри области определения, время от первого отсчёта. Единицы соответственно рад/с и м/с², это **не невязки**.
- `gravity: {target: [x,y,z], norm, fixed}` в координатах мишени в м/с². При `fixed: true` модуль задан моделью и не является независимой проверкой.
