# gng_astar_controller

階層型GNGグラフを用いたA*経路計画と速度制御を実装するためのROSノードです。
速度制御モードは
`src/gng_astar_controller/src/gng_astar_controller_node.cpp`冒頭の
`kVelocityControlMode`で切り替えます。

- `PID_tracker`: 水色の補間・平滑化経路上の先行点をPIDで連続追従します。
- `rotate_and_go`（既定）: 計画メソ層ノード列を始点から順に巡り、各区間の開始前にその場で
  次ノード方向へ旋回し、yaw誤差30°未満で旋回・前進を併用するBLENDへ移ります。BLEND中は
  yaw誤差に応じて前進速度を0/0.05/0.15/0.3 m/s、旋回速度を0.1/0.05/0 rad/sへ
  段階的に切り替えます。yaw誤差35°超または追従エッジから1.0 m超の逸脱でその場旋回へ
  戻るヒステリシスを持ちます。PIDは使用しません。上昇・下降は最大0.3 m/sで、前進との
  合成並進速度が0.3 m/sを超えないよう正規化します。

値を`"PID_tracker"`または`"rotate_and_go"`に変更した後、パッケージを
再ビルドしてください。このモードはROSパラメータではありません。

`rotate_and_go`では始点メソ層ノードも最初の到達対象です。各メソ層ノードは三次元位置誤差
`waypoint_tolerance=0.75 m`以内で到達と判定します。到達後、次ノード方向までその場
旋回してから次区間を直進します。メソ層ノードは目標姿勢を持たないため、最終ノードでも
yaw誤差を到達条件にせず、位置条件だけで到達通知を行います。
このモードの水色Markerは、実際に巡回するメソ層ノード列を直線で結んで表示します。
機体正面±`meso_start_forward_half_angle`にあり、かつ現在yaw方向への前方投影距離が
`meso_start_min_forward_distance`以上のメソ層ノードだけを候補とします。その中で
現在位置に三次元距離で最も近いノードを選び、そのメソ層ノードから
探索目標のメソ層ノードまで、選択したメソ層経路計画モードで探索します。最初の移動経路は、`現在位置 →
最近傍メソ層ノード → メソ層A*のノード列 → 目標メソ層ノード`です。この区間では
マイクロ層ノードおよびマイクロ層エッジを経路計画に使用しません。

始点候補は既定で正面±45度、かつ1.0 m以上前方です。この条件を満たすメソ層ノードが
存在しない場合は、近距離または後方ノードを代用せず経路計画を失敗として停止し、
次の再計画周期で再試行します。

メソ層経路計画方式は同じソース冒頭の`kMesoPathPlanningMode`で切り替えます。

- `astar`: メソ層エッジの三次元距離をコストとする従来の最短経路A*
- `gentle_turn`: 現在のカメラ位置を始点とし、現在のカメラ正面yawに接する単一円弧で
  目標メソ層ノードまでを結びます。その円弧からの最大偏差が最小になるメソ層エッジ列を
  探索します。円弧半径は始点位置・始点yaw・終点位置から一意に計算し、
  `gentle_turn_radius_=0.6 m`未満になる場合は経路生成失敗とします。目標が正面一直線
  上なら、無限大半径の退化円弧として直線を使用します。現在位置から目標までの
  三次元距離が`gentle_turn_min_goal_distance_=2.0 m`以下なら通常A*を使用します。
  また、基準円弧の開始接線と実際の最初の移動区間を揃えるため、gentle_turn時の
  始点メソ層ノードは現在yawの±15°以内かつ1.0 m以上前方から選択します。
- `local_step`: 現在位置から0.3 m以上1.5 m未満離れ、カメラ正面±30°以内にあるメソ層ノード
  のうち、Mapperが指定した最終目標に最も近いノードを局所サブゴールにします。
  サブゴールへ接続する前方エッジから、現在位置―サブゴール線分との三次元偏差が
  最小のものを選んで1区間だけ追従し、区間到達後に最新の位置・姿勢から同じ選択を
  繰り返します。最終目標が候補になった区間では、目標位置へ到達後にMapper指定yaw
  までその場旋回して到達通知します。候補または適切な前方エッジが存在しない間は、
  最終目標位置の方向へ最大0.1 rad/sで旋回します。

値には`"astar"`、`"gentle_turn"`または`"local_step"`を指定します。

`local_step`で局所経路を追従中は、現在のカメラ位置に最も近いmesoノードを
監視します。そのIDが局所経路の計画時から変化した場合、最終目標は維持したまま、
最新の自己位置・姿勢からサブゴール選択と経路計画をやり直します。

`rotate_and_go`の最終姿勢フェーズでは、位置誤差が到達許容値を再び超えた場合、
低速の固定値で目標位置・高度を再補正します。位置許容内へ戻った後に最終yawを
合わせるため、姿勢だけ合って位置が外れた状態で停止し続けません。

```cpp
namespace controller_mode_config {
constexpr const char kMesoPathPlanningMode[] = "local_step";
constexpr const char kVelocityControlMode[] = "PID_tracker";
constexpr bool kAltitudeSway = true;
}
```

変更後は`catkin build gng_astar_controller`を実行し、ノードを再起動します。

`kAltitudeSway=true`では、既存処理が決定した速度指令を変更せずに保持したまま、
Publish直前の`linear.z`へ3秒ごとに`+0.1 m/s`と`-0.1 m/s`を交互に加算します。
加算後の値がコンソール表示と`/cmd_vel`の実出力になります。無効化する場合は
`kAltitudeSway=false`へ変更して再ビルドします。切替時間と加算速度は同じ設定欄の
`kAltitudeSwaySwitchPeriodSec`と`kAltitudeSwaySpeed`で変更できます。
`kAltitudeSway=true`の間は、起動待機、経路待機、経路追従、入力タイムアウトを含む
すべての状態で、ノード起動時を周期の基準として加算します。

基準軌跡は途中で直線へ切り替えず、現在位置から目標位置まで同じ円の円弧だけで
構成します。高さは円弧の進行率に応じて現在高度から目標高度へ補間します。
メソ層グラフ探索では各エッジの端点と中点から基準円弧までの三次元偏差を評価し、
経路全体の最大偏差が最小となるエッジ列を選びます。エッジ間yaw変化率とPublish済み
距離コストは使用しません。選択後にエッジ列の三次元総延長を基準経路長と比較し、
`gentle_turn_max_length_ratio_=2.0`倍以上なら候補を破棄します。経路が見つからない場合や
長さ条件を満たさない場合は、5 Hzの計画タイマーで同じ方法を再試行します。

目標メソ層ノード到達後のマイクロ層撮影姿勢巡回は現在コメントアウトされています。
到達通知を受けたMapperが次のメソ層目標を選択すると、その目標へのメソ層経路を生成します。

## 入力

- `/run_subscribe_msckf/odomimu`
- `/gng_mapper/current_camera_pose`
- `/gng_mapper/meso_graph`
- `/gng_mapper/micro_graph`
- `/gng_mapper/most_unexplored_meso_node`

Controller内のドローン現在位置・姿勢は、Mapperが`odomimu`へ`loop_extrinsic`を
合成して生成した`current_camera_pose`へ統一しています。メソ層始点選択、`gentle_turn`初期姿勢、
平滑化経路の開始姿勢、PID速度指令、到達判定、進捗・予定外停止判定、360度旋回量
計測で使用します。正面方向は通常のQuaternion yawではなく、RVizのキーフレーム
三角形と同じカメラ光学座標`+Z`軸をXY平面へ投影した方向です。`odomimu`は入力鮮度の
安全確認には残しますが、現在位置姿勢の直接参照には使用しません。

## 出力

- `/cmd_vel`
- `/gng_astar_controller/planned_path_marker`（水色の計画経路）
- `/gng_astar_controller/reference_path_marker`（橙色のgentle_turn基準円弧、latched）
- `/gng_astar_controller/reached_meso_goal`（到達したメソ層ノードID）
- `/gng_astar_controller/request_new_meso_goal`（10秒間経路なしの場合の目標再選択要求）
- `/gng_astar_controller/planned_meso_path_ids`（固定対象となるメソ層経路ノードID、latched）

RVizのFixed Frameを`global`に設定し、上記トピックをMarkerとして追加すると、
現在位置からメソ層A*で計画し、補間・平滑化した経路を水色の線で表示できます。
Markerは再計画時に更新され、経路破棄時には削除されます。
`reference_path_marker`は、現在位置・現在yawから目標メソ層ノードまで生成した単一円弧の
基準軌跡です。目標が2.0 m以内で通常A*を使う場合は削除されます。

生成速度は並進速度ノルム0.3 m/s以下、yaw角速度0.5 rad/s以下に制限されます。
離散A*経路を0.10 m間隔で補間して移動平均で平滑化し、補間されたウェイポイントを
順番にPID制御で追従します。機体横方向の`linear.y`と後退速度は出力せず、前進、
高度、yawをそれぞれPIDで制御します。加速度・ジャーク制限は適用しません。
`/cmd_vel`はグラフのPublish周期とは独立した`cmd_vel_publish_rate`でPublishします。
PIDによる指令値の再計算は`cmd_vel_update_rate`で行い、再計算の間は最後に計算した
指令値を繰り返しPublishします。既定値では20 HzでPublishし、5 Hzで値を更新します。
追従中は現在位置を水色経路のXY線分へ投影して水平横偏差を求め、最寄り投影点から
`path_tracking_lookahead_distance`だけ経路前方の点を追従します。横偏差と許容範囲内かは
ROS INFOへ周期表示します。符号付き偏差は経路進行方向の左側が正、右側が負です。
ウェイポイントおよび最終目標の位置到達許容範囲は
`waypoint_tolerance=0.75 m`です。

| Source variable (`gng_astar_controller_node.cpp`) | 既定値 | 内容 |
|---|---:|---|
| `path_interpolation_resolution` | 0.10 m | A*経路の補間間隔 |
| `path_smoothing_iterations` | 2 | 移動平均による平滑化回数 |
| `path_smoothing_weight` | 0.25 | 前後点へ割り当てる平滑化重み |
| `path_tracking_lookahead_distance` | 0.5 m | 最寄り経路点から前方に取る追従点距離 |
| `path_lateral_error_tolerance` | 0.3 m | 横偏差が許容範囲内かを判定する閾値 |
| `path_lateral_error_log_period` | 0.2 s | 横偏差ROS INFOの表示周期 |
| `gentle_turn_radius_` | 0.6 m | 基準円弧の最小曲率半径 |
| `gentle_turn_min_goal_distance_` | 2.0 m | この距離以内ではgentle_turnに代えて通常A*を使う |
| `gentle_turn_max_length_ratio` | 2.0 | 基準経路に対して許容するエッジ列長の倍率上限 |
| `meso_start_forward_half_angle` | 0.785 rad (45 deg) | 経路始点候補とする機体正面の半角 |
| `meso_start_min_forward_distance` | 1.0 m | 始点候補に必要な現在yaw方向への最小投影距離 |
| `gentle_turn_reference_resolution` | 0.1 m | 円弧基準軌跡のサンプリング間隔 |
| `gentle_turn_smoothing_iterations_` | 2 | `gentle_turn`経路の平滑化回数 |
| `linear_pid_kp/ki/kd` | 0.5 / 0.0 / 0.2 | 前進PIDゲイン |
| `vertical_pid_kp/ki/kd` | 0.5 / 0.0 / 0.2 | 高度PIDゲイン |
| `yaw_pid_kp/ki/kd` | 0.5 / 0.0 / 0.0 | yaw PIDゲイン |
| `pid_integral_limit` | 1.0 | 各PID積分項の絶対値上限 |
| `linear_command_filter_alpha` | 0.25 | 前進PID指令へ適用する一次遅れ係数 |
| `meso_min_forward_heading_scale` | 0.15 | 大きなyaw誤差時の最低前進誤差倍率 |
| `yaw_command_deadband` | 0.1 rad | この値未満のyaw誤差では旋回指令を0にする不感帯 |
| `cmd_vel_publish_rate` | 20.0 Hz | `/cmd_vel`のPublish周期 |
| `cmd_vel_update_rate` | 5.0 Hz | PIDによる速度指令値の再計算周期 |
| `cmd_vel_log_period` | 0.2 s | `/cmd_vel`のコンソール表示間隔（約5 Hz） |

旋回方向を状態として保持するロック・ヒステリシスや強制右旋回は使用しません。
正規化yaw誤差の符号に従って、常に短い方向へ旋回します。

`/cmd_vel`のyaw符号はROS標準に従い、正が左旋回、負が右旋回です。メソ層目標への移動中は
yaw誤差の大きさにかかわらず、最低倍率`meso_min_forward_heading_scale`で前進要求を生成します。
マイクロ層撮影姿勢を使用する場合の最終yaw到達許容値は`goal_yaw_tolerance=0.3 rad`です。
`rotate_and_go`の最終目標到達は三次元位置誤差0.75 m以内かつyaw誤差10°以内で判定し、
速度指令値が停止済みであることは要求しません。

前進指令は`filtered = alpha * PID要求 + (1-alpha) * 前回指令`で平滑化します。
既定の`alpha=0.25`では、PID要求が急に0になっても前進指令は前回値の75%へ段階的に
低下します。最終位置への到達時および安全停止時だけはフィルタを通さず0にします。

## 再計画と停止

起動後`exploration_start_delay_=30秒`は経路計画と速度制御を開始しません。この間は
`linear.x=0`、`linear.y=0`、`angular.z=0`とし、`linear.z`だけを
`startup_vertical_switch_period=3秒`ごとに正負反転します。既定の絶対速度は
`startup_vertical_speed=0.05 m/s`です。30秒経過後、通常の階層経路計画を開始します。

メソ層経路はイベント駆動で生成します。目標メソ層ノードが決まった時点で一度だけ、
最新自己位置から条件を満たす始点メソ層ノードを選び、目標までの経路を生成します。
同じ目標へ移動している間は経路を固定し、グラフやOdometryが更新されても経路全体を
再生成しません。Mapperから受信する目標メソ層ノードIDが変わった場合は、その時点で
古い経路を破棄して新しい目標への経路を生成します。
メソ層ノードへ到達すると、そのIDを`/gng_astar_controller/reached_meso_goal`でMapperへ
通知します。到達後はマイクロ層撮影姿勢を巡回せず、異なるメソ層目標IDの受信を待ちます。
次のIDを受信すると、そのメソ層ノードへの経路を生成してRViz経路Markerを更新します。
入力が正常で経路が存在しない待機中は、`waiting_yaw_rate_=0.1 rad/s`でその場旋回します。
この待機旋回は2秒間旋回・3秒間静止の5秒周期で繰り返します。
この状態が`path_planning_timeout_=10秒`続くと、現在の目標IDを
`/gng_astar_controller/request_new_meso_goal`へPublishし、Mapperへ目標変更を要求します。
待機旋回中も`altitude_sway`による`linear.z=±0.1 m/s`の加算は継続します。
入力不足またはOdometryタイムアウト時には待機旋回しませんが、`altitude_sway`は
引き続き適用されます。

`/gng_mapper/connectivity_recovery_direction`が非ゼロの場合は通常の経路計画を停止し、
指定された安全レイ方向へ向きを合わせます。その後、同方向に0.1 m/sで前進・後退を
3秒ごとに切り替え、6秒で1往復します。方向がゼロへ戻ると通常の`local_step`経路計画を
再開します。安全レイへ向きを合わせる旋回も、2秒間旋回・3秒間静止で繰り返します。

ソース冒頭の`kKinematicModelCompare`を`true`にすると、最終的にPublishした
`/cmd_vel`を1秒ごとに積分した理想並進距離・理想yaw変化量と、同区間の
`current_camera_pose`の実変化を比較します。有意な指令に対する実変化が理想値の25%以下に
10秒連続でなった場合、並進を止めて`angular.z=+0.3 rad/s`のその場旋回を行います。
この復旧旋回も2秒間旋回・3秒間静止で繰り返します。旋回指令が出ている比較区間で
実yaw変化が理想値の25%を上回ると通常航法へ戻ります。既定値は`false`です。

Odometry、カメラ姿勢、メソ層グラフ、探索目標を一度以上受信したことは確認しますが、
受信後の経過時間による鮮度判定とタイムアウト時の経路破棄・強制停止は現在
コメントアウトされています。受信が途絶えた場合も最後に保存した値を使用し続けます。
マイクロ層グラフも停止条件には使用しません。

| パラメータ | 既定値 | 内容 |
|---|---:|---|
| `odometry_timeout` | 1.0 s | 現在コメントアウト中のOdometryタイムアウト |
| `camera_pose_timeout` | 1.0 s | 現在コメントアウト中のカメラ姿勢タイムアウト |
| `meso_graph_timeout` | 5.0 s | 現在コメントアウト中のメソ層グラフタイムアウト |
| `exploration_goal_timeout` | 5.0 s | 現在コメントアウト中の探索目標タイムアウト |
| `replan_rate` | 5.0 Hz | 経路計画状態・目標更新イベントを確認する周期 |
| `navigation_time_limit` | 120.0 s | 一つの目標へ移動を試みる制限時間 |
| `replan_stop_duration` | 1.0 s | 制限時間超過後の再計画前停止時間 |
| `capture_stop_duration` | 1.0 s | 目標到達後の撮影停止時間 |
位置・yawの進捗量に基づく予定外停止判定と、その後の360度旋回処理は使用しません。
通常飛行中はグラフ更新だけを理由に経路を作り直しませんが、目標メソ層ノードIDが
更新された場合は直ちに再計画します。
| `cmd_vel_log_period` | 0.5 s | `/cmd_vel`のコンソール表示間隔。0なら毎回表示 |

Publishした`/cmd_vel`の`linear.x/y/z`と`angular.x/y/z`は、上記の間隔で
ROSコンソールにも表示されます。

## 実行

```bash
roslaunch gng_astar_controller gng_astar_controller.launch
```
