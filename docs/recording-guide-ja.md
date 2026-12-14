# よい bag の録り方

地図の出来は記録の出来で決まります。このページは、[ブラウザ版アプリ](index.html)
（または `lidarslam-map`）できれいな地図にできる bag を録るためのチェックリストです。
アプリの診断で足りないものがあると、ここに案内します。
[English](recording-guide.md)

## 出かける前に {#before}

- **保存容量。** LiDAR は 1 秒に数 MB を記録します（Livox MID-360 を PointCloud2 で約
  4〜6 MB/秒、Velodyne のパケットはもっと小さい）。3〜5 分で約 1 GB を見込み、速いディスク
  （NVMe/SSD）に記録してください。遅いディスクや空き不足ではメッセージが落ち、地図の欠けになります。
- **まず短く試す。** 30 秒録ってアプリに入れ、診断に合格するのを確かめてから本番を録ります。

## 何を記録するか {#topics}

**LiDAR** とその **IMU** は必ず。地図を地球上に置きたいときは **GNSS** も。

| センサー | ドライバ | 記録するトピック |
|---|---|---|
| Livox MID-360 | `livox_ros_driver2` | `/livox/lidar` と `/livox/imu`。`xfer_format` は 0（PointCloud2）でも 1（CustomMsg）でも可。 |
| Ouster | `ouster-ros` | `/ouster/points`、`/ouster/imu` **と `/ouster/metadata`**。metadata はセンサー自身のキャリブレーションで、アプリが LiDAR と IMU の取り付け位置に使います。 |
| Velodyne | `velodyne_driver` | `/velodyne_packets`（小さい）か `/velodyne_points`、それと一緒に使う IMU。 |
| 共通 | GNSS 受信機 | `sensor_msgs/NavSatFix` のトピック（任意）。 |

```bash
ros2 bag record /livox/lidar /livox/imu                       # Livox MID-360
ros2 bag record /ouster/points /ouster/imu /ouster/metadata   # Ouster
rosbag record /velodyne_packets /imu/data                     # ROS 1・Velodyne
```

ROS 1 の bag（`rosbag record`、`--lz4` や `--bz2` 付きも可）も ROS 2 の bag（`.db3` / `.mcap`）
も使えます。ROS 2 の bag はフォルダごと zip にすると 1 ファイルで渡せます。

## 点ごとの時刻が必要 {#per-point-time}

LiDAR の 1 スキャンには約 0.1 秒かかり、その間もセンサーは動いています。点ごとに時刻があれば、
その動きを取り除けます。代表的なドライバは標準で出しています。
- Livox：`offset_time` か `timestamp`
- Ouster：`t`
- Velodyne：`time`

アプリが「点に時刻がない」と言ったら、ドライバで点ごとの時刻を有効にして録り直してください。

## IMU {#imu}

IMU は **100 Hz 以上**で記録してください。50 Hz を下回ると、スキャン間・スキャン中の動きがよく
わかりません。IMU 内蔵の LiDAR（Livox MID-360、Ouster）は別トピックで出しているので、それを記録します。

## LiDAR と IMU の取り付け位置 {#extrinsics}

オドメトリは、LiDAR と IMU が互いにどう付いているかを知る必要があります。
- 同じ筐体で同じフレーム（Livox MID-360）なら設定は不要です。
- **Ouster** は `/ouster/metadata` があれば、センサーのキャリブレーションから自動で設定されます。
- **別体の IMU** では、2 つのずれ（`extrinsic_lidar2base_quat_xyzw_xyz` /
  `extrinsic_imu2base_quat_xyzw_xyz`）をアプリの「詳細設定」に入れてください。
  数 cm・数度の精度の目測でも、何もないよりずっとよくなります。

## 時計 {#clocks}

LiDAR と IMU は同じ時計で記録する必要があります。診断で「最初の時刻が数秒ずれている」
「時刻が戻っている」と出たら、機器の時刻同期（PTP、ドライバの時刻同期機能）を設定して録り直してください。

## 動き方 {#moving}

- **最初の 2〜3 秒は静止。** センサーが止まっている間に、重力の向きと IMU のずれを測ります。
- **なめらかに動く。** 歩く程度・ゆっくり走る程度の速さで、急な回転や強い揺れは避けます。
  手持ちならセンサーを振り回さず、安定させて持ちます。
- **周りに物が見えるように。** 長い廊下・トンネル・開けた場所では、どれだけ進んだかをスキャンから
  判断できず、その区間の地図が実際より短くなります。ゆっくり進み、壁・ドア・物が視界に入るようにし、
  特徴のある場所で区間を抜けてください。
- **一度通った場所に戻る。** できれば出発点に。ループ閉じ込みが再訪を認識し、たまったずれを取り除きます。

## GNSS {#gnss}

地図を地球上に置く（OpenStreetMap に重ねる）には、`NavSatFix` のトピックを記録し、受信機が
測位できてから（status ≥ 0）出発してください。アプリは経路を GNSS に合わせるので、空の開けた
場所で数 m 以上は移動してください。

## 確認する {#check}

bag を[ブラウザ版アプリ](index.html)に入れてください。地図を作る前に診断が合格・要修正を示し、
作ったあとは「地図づくりの振り返り」が確認すべき場所を示します。
