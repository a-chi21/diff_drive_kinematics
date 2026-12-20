# diff_drive_kinematics

![test](https://github.com/a-chi21/diff_drive_kinematics/actions/workflows/test.yml/badge.svg)

差動二輪ロボットのための ROS 2 パッケージです。
速度指令（`cmd_vel`）を左右の車輪の角速度に変換し、車輪の回転角からロボットの位置と姿勢（オドメトリ）を計算します。
モータドライバやマイコンとの間に入れることで、車輪半径やトレッド幅をパラメータで変えるだけで、さまざまな差動二輪ロボットに使えます。

![キーボード操作で RViz 上のロボットを動かすデモ](docs/demo.gif)


## ノード

### diff_drive_kinematics

次の 2 つの処理を行います。

- 順方向: `cmd_vel` を受け取り、左右の車輪の角速度 [rad/s] に変換して `wheel_cmd` に出力します。
- 逆方向: `joint_states` の車輪の回転角から位置と姿勢を積分し、`odom` に出力します。

#### サブスクライブするトピック

| 名前 | 型 | 内容 |
|---|---|---|
| `cmd_vel` | `geometry_msgs/msg/Twist` | 速度指令。`linear.x` [m/s] と `angular.z` [rad/s] だけを使います。 |
| `joint_states` | `sensor_msgs/msg/JointState` | 車輪の回転角 [rad]（累積値）。`name` がパラメータ `left_joint`, `right_joint` と一致する要素の `position` を使います。 |

#### パブリッシュするトピック

| 名前 | 型 | 内容 |
|---|---|---|
| `wheel_cmd` | `std_msgs/msg/Float64MultiArray` | `[左, 右]` の車輪の角速度 [rad/s]。`cmd_vel` を受け取るたびに出力します。 |
| `odom` | `nav_msgs/msg/Odometry` | 位置・姿勢と速度。`publish_rate` [Hz] の周期で出力します。 |

#### サービス

| 名前 | 型 | 内容 |
|---|---|---|
| `reset_odom` | `std_srvs/srv/Trigger` | 位置と姿勢を原点に戻します。 |

#### パラメータ

<img src="docs/diff_drive.svg" width="600" alt="差動二輪ロボットの模式図">

| 名前 | 既定値 | 内容 |
|---|---|---|
| `wheel_radius` | `0.05` | 車輪の半径 [m]（正の値） |
| `wheel_separation` | `0.3` | 左右の車輪の間隔 [m]（正の値） |
| `max_wheel_speed` | `0.0` | 車輪の角速度の上限 [rad/s]。超えた場合は左右の比を保ったまま縮めるので、旋回半径は変わりません。`0` 以下で制限なし。 |
| `left_joint` | `left_wheel_joint` | 左車輪のジョイント名 |
| `right_joint` | `right_wheel_joint` | 右車輪のジョイント名 |
| `frame_id` | `odom` | `odom` の `header.frame_id` |
| `child_frame_id` | `base_link` | `odom` の `child_frame_id` |
| `publish_rate` | `20.0` | `odom` の出力周期 [Hz]（正の値） |

パラメータは起動時に指定できるほか、実行中に `ros2 param set` で変更できます。
`wheel_radius`, `wheel_separation`, `publish_rate` に 0 以下の値、数値のパラメータに文字列や NaN を与えた場合は変更を拒否し、前の値のまま動作します。
起動時に不正な値を与えた場合は、エラーを表示して終了します。
`left_joint`, `right_joint` を変更すると、次に受け取った `joint_states` を回転角の基準として取り直します。

#### 実行中に車輪の半径を調整する例

```
$ ros2 param set /diff_drive_kinematics wheel_radius 0.2
Set parameter successful
$ ros2 param set /diff_drive_kinematics wheel_radius -1.0
Setting parameter failed: wheel_radius must be positive
```

#### 動作の補足

- 差動二輪の運動学として、次の式で変換しています（`r`: 車輪の半径, `d`: 車輪の間隔）。
  - 左車輪 = (v - ω d / 2) / r, 右車輪 = (v + ω d / 2) / r
- `joint_states` は、最初に受け取った値を基準にして、その後の回転角の変化から位置を計算します。
- NaN や inf を含むメッセージは無視します。
- `left_joint`, `right_joint` を含まない `joint_states` は無視します。
- `joint_states` が 0.5 秒届かないと、`odom` の速度を 0 にします。位置はそのまま保持します。
- TF は配信しません。`odom` の共分散は 0 のままです。

### wheel_sim

実機がなくても動作を確認できるようにするための、疑似的な車輪のノードです。
`wheel_cmd` の角速度を時間で積分して回転角を求め、`joint_states` に 50 Hz で出力します。
`wheel_cmd` が 0.5 秒届かないと車輪を止めます。

| 種類 | 名前 | 型 |
|---|---|---|
| サブスクライブ | `wheel_cmd` | `std_msgs/msg/Float64MultiArray` |
| パブリッシュ | `joint_states` | `sensor_msgs/msg/JointState` |

| パラメータ | 既定値 | 内容 |
|---|---|---|
| `left_joint` | `left_wheel_joint` | 左車輪のジョイント名 |
| `right_joint` | `right_wheel_joint` | 右車輪のジョイント名 |


## インストール

```
$ source /opt/ros/jazzy/setup.bash
$ mkdir -p ~/ros2_ws/src
$ cd ~/ros2_ws/src
$ git clone https://github.com/a-chi21/diff_drive_kinematics.git
$ cd ~/ros2_ws
$ rosdep install -i --from-paths src -y
$ colcon build --packages-select diff_drive_kinematics
$ source install/setup.bash
```

## 使い方

車輪の半径 0.1 m, 車輪の間隔 0.4 m のロボットとして起動します。

```
$ ros2 run diff_drive_kinematics diff_drive_kinematics --ros-args -p wheel_radius:=0.1 -p wheel_separation:=0.4
```

### 速度指令を車輪の角速度に変換する

別のターミナルで、並進 0.2 m/s, 回転 1.0 rad/s の指令を送ります。

```
$ ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 1.0}}"
```

さらに別のターミナルで `wheel_cmd` を表示します。

```
$ ros2 topic echo /wheel_cmd std_msgs/msg/Float64MultiArray
layout:
  dim: []
  data_offset: 0
data:
- 0.0
- 4.0
---
```

左の車輪が 0.0 rad/s, 右の車輪が 4.0 rad/s となり、左の車輪を中心に左へ旋回する指令になります。

### 車輪の回転角からオドメトリを計算する

位置を原点に戻してから、両輪の回転角を 0 rad から 10 rad に変えて送ります。

```
$ ros2 service call /reset_odom std_srvs/srv/Trigger
$ ros2 topic pub -t 3 /joint_states sensor_msgs/msg/JointState "{name: [left_wheel_joint, right_wheel_joint], position: [0.0, 0.0]}"
$ ros2 topic pub -t 3 /joint_states sensor_msgs/msg/JointState "{name: [left_wheel_joint, right_wheel_joint], position: [10.0, 10.0]}"
$ ros2 topic echo --once /odom nav_msgs/msg/Odometry --field pose.pose.position.x
1.0
---
```

半径 0.1 m の車輪が両方とも 10 rad 回ったので、ロボットは 1.0 m 前進したことになります。

### 疑似車輪と組み合わせて動かす

`wheel_sim` を一緒に起動すると、`cmd_vel` を送るだけでオドメトリが変化します。

```
$ ros2 run diff_drive_kinematics diff_drive_kinematics --ros-args -p wheel_radius:=0.1 -p wheel_separation:=0.4 &
$ ros2 run diff_drive_kinematics wheel_sim
```

別のターミナルで前進の指令を送り、さらに別のターミナルで位置を表示します。

```
$ ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

```
$ ros2 topic echo /odom nav_msgs/msg/Odometry --field pose.pose.position.x
```

`x` が 1 秒に約 0.2 m ずつ増えていきます。

### 実機で使う場合

- `wheel_cmd` をモータドライバ（マイコンなど）に送るノードを別に用意してください。
- 車輪の回転角は、エンコーダの値を [rad] に変換して `joint_states` に出力してください。ジョイント名が異なる場合は `left_joint`, `right_joint` で指定できます。

## テスト

```
$ source /opt/ros/jazzy/setup.bash
$ cd ~/ros2_ws
$ colcon build --packages-select diff_drive_kinematics
$ source install/setup.bash
$ colcon test --packages-select diff_drive_kinematics
$ colcon test-result --verbose
$ bash src/diff_drive_kinematics/test/test.bash
```

`colcon test-result` で `0 errors, 0 failures`、`test.bash` で `OK` と表示されれば成功です。
`test.bash` は、失敗した箇所を `NG at line 行番号: 内容` の形で表示します。

| ファイル | 種類 | 確認している内容 |
|---|---|---|
| `test/test_kinematics.py` | 単体テスト | 直進・その場旋回での車輪の角速度、逆変換で元の速度に戻ること、上限を超えたときに左右の比を保って縮めること、円を 1 周すると原点に戻ること、角度の正規化 |
| `test/test_param_check.py` | 単体テスト | パラメータの型・正負・NaN・空文字の検証 |
| `test/test.bash` | ノードを起動した結合テスト | 起動時に不正なパラメータを与えると終了すること、`wheel_cmd` の値、前進・旋回したときの `odom`、0.5 秒後に速度が 0 になること、`reset_odom`、実行中のパラメータ変更と不正な値の拒否、`max_wheel_speed` による制限、不正な入力でノードが止まらないこと |
| `test/test_copyright.py`, `test/test_flake8.py`, `test/test_pep257.py` | 静的チェック | 著作権表記、コードスタイル（flake8）、docstring の書き方（pep257） |


## 動作環境

- Ubuntu 24.04 LTS
- ROS 2 Jazzy

GitHub Actions の `ros:jazzy` コンテナでテストしています。

## 生成AIの利用

本リポジトリの作成にあたり、以下の用途で生成AI（Claude）を利用しました。

- Gitコマンド,ROS2のコマンド,エラー対処方法の学習・相談
- READMEの構成と文章表現の添削
- 実行コマンドとtest.bashのコード骨格の相談・デバッグ

生成AIの出力をそのまま貼り付けた箇所はなく、内容を理解した上で自分の責任で取捨選択・修正を行っています。

## ライセンス

- `docs/demo.gif` と `rviz/sim.rviz` は Kaifuchi Mao が作成したものです。
- このソフトウェアパッケージは、3条項 BSD ライセンスの下、再頒布および使用が許可されます。
- `test/test_copyright.py`, `test/test_flake8.py`, `test/test_pep257.py` は `ros2 pkg create` で生成されたファイルで、Open Source Robotics Foundation, Inc. の著作物です（Apache License 2.0）。
- `docs/diff_drive.svg` は Google Gemini で作成した図を Kaifuchi Mao が修正したものです。
- © 2026 Kaifuchi Mao
