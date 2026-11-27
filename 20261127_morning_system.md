# gng_mapper・gng_astar_controller システム実装整理（2026-11-27）

## 1. 対象と前提

この文書は、`20261126_morning_system.md`の構成を参考に、現時点のソースコードを読み直してまとめたものである。過去の会話中の設定値ではなく、ソース中の初期値を記載する。Open-VINSが正常に動作し、座標系、外部パラメータ、時刻同期、カメラ光軸と機体前方の対応が正しいことを前提とする。実機の安全性や、設定した周期で処理できることを検証した報告ではない。

主な参照先は `src/gng_mapper/src/main.cpp`、`src/gng_mapper/src/GrowingNeuralGas.cpp`、`src/gng_mapper/include/gng_mapper/GrowingNeuralGas.hpp`、`src/gng_mapper/include/gng_mapper/capture_mode.hpp`、`src/gng_astar_controller/src/gng_astar_controller_node.cpp`、同ディレクトリの `capture_route_planner.hpp`、`saved_topological_map.hpp`、および `src/gng_mapper/msg` の各定義である。

両ノードは非同期のROSコールバックとタイマーで動く。以下のフローは処理依存関係を説明するものであり、異なるトピックのデータが同じ時刻に発生・到着することを意味しない。ソースを書き換えた場合は対象パッケージのリビルドが必要である。

## 2. システム全体とモード

```text
画像 ────────────────→ キーフレーム・撮影方向
odomimu + loop_extrinsic → カメラの位置・姿勢 ───────────────┐
loop_feats ──────────→ 特徴点の追跡・自由空間レイ          │
points_slam ─────────→ 障害物点・距離検査                  │
                               ↓                           │
                         meso GNG                          │
                               ↓                           │
                       macro領域・micro視点                │
                               ↓                           │
                      mesoグラフと目標を同期配信           │
                               ↓                           ↓
                         local_step経路計画 → rotate_and_go → /cmd_vel
```

共通設定 `gng_capture_mode::kSecondCaptureFlight=false` で通常探索が選択されている。Controllerの既定は経路計画 `local_step`、速度決定 `rotate_and_go` である。両者は別々の選択肢で、経路計画には `astar`・`gentle_turn` も、速度決定には `PID_tracker` もある。

Controllerの他の既定値は `kUpAndDownForSim=true`、`kAltitudeSway=false`、`kKinematicModelCompare=false`、`kGoHomeWhenStopped=true`、`kNavigationTimeLimitEnabled=false`、`kLogDecision=true`。Mapperの `save_map_=true`。これらはソース内の値でありROSパラメータではない。

**重要：現在はシミュレーション用初期上下動が有効である。** 通常探索では有効な最初の目標を受信するまで、3秒ごとに `linear.z=+0.1/-0.1 m/s` を配信する。特に最初のカメラ姿勢を受け取る前は `no_odomimu=true` であっても上下動が配信され得る。姿勢を一度受信した後のVIO途絶時は停止する。実機で起動する前に必ず設定を確認する。

## 3. ROSトピックの入出力

### 3.1 Mapperが購読するもの

| トピック | 型 | 用途 |
|---|---|---|
| `/run_subscribe_msckf/odomimu` | `nav_msgs/Odometry` | IMU位置・姿勢の履歴。現在カメラ姿勢の計算と途絶監視。 |
| `/run_subscribe_msckf/loop_extrinsic` | `nav_msgs/Odometry` | IMUとカメラ間の外部変換。 |
| `/run_subscribe_msckf/loop_pose` | `nav_msgs/Odometry` | 受信するが、現在姿勢計算には使用しない。 |
| `/run_subscribe_msckf/loop_feats` | `sensor_msgs/PointCloud` | ID付き三次元特徴点の連続追跡と自由空間レイ。 |
| `/run_subscribe_msckf/points_slam` | `sensor_msgs/PointCloud2` | 障害物候補の三次元点群。 |
| `/camera/color/image_raw` | `sensor_msgs/Image` | キーフレーム判定。 |
| `/gng_astar_controller/reached_meso_goal` | `std_msgs/Int64` | 目標到達通知。 |
| `/gng_astar_controller/request_new_meso_goal` | `std_msgs/Int64` | 目標再検討の要求。 |
| `/gng_astar_controller/planned_meso_path_ids` | `std_msgs/Int64MultiArray` | 現在経路のmeso ID。位置の学習等から保護する対象。 |
| `/gng_astar_controller/unreachable_meso_goal` | `std_msgs/Int64` | 到達不能と判定した現在目標ノードの削除要求。 |

### 3.2 Mapperが配信するもの

| トピック | 型 | 内容 |
|---|---|---|
| `/gng_mapper/current_camera_pose` | `geometry_msgs/PoseStamped` | `odomimu`受信時に外部変換を合成したカメラ姿勢。 |
| `/gng_mapper/no_odomimu` | `std_msgs/Bool` | odomimu途絶状態。起動時true、姿勢が得られればfalse。latched。 |
| `/gng_mapper/keyframe_tracking_ratio` | `std_msgs/Float32` | 前回キーフレームに対する有効追跡点の割合。算出できた画像ごと。 |
| `/gng_mapper/meso_graph` | `gng_mapper/TopologicalGraph` | mesoノードとエッジ。latched。 |
| `/gng_mapper/macro_graph` | 同上 | macroノードと撮影状況。現在macroエッジは生成しない。 |
| `/gng_mapper/micro_graph` | 同上 | micro撮影視点。 |
| `/gng_mapper/most_unexplored_meso_node` | `gng_mapper/ExplorationGoal` | 単独の探索目標。目標なしはID=-1。 |
| `/gng_mapper/hierarchical_map_state` | `gng_mapper/HierarchicalMapState` | 同一スナップショットのmesoグラフと目標。latched。 |
| `/gng_mapper/connectivity_recovery_direction` | `geometry_msgs/Vector3Stamped` | 低連結復旧用の自由空間レイ方向。 |
| `/gng_mapper/meso_graph_nodes_marker`, `/gng_mapper/meso_graph_edges_marker` | `visualization_msgs/Marker` | RViz用mesoノード・エッジ。 |
| `/gng_mapper/macro_graph_nodes_marker`, `/gng_mapper/macro_graph_edges_marker` | `visualization_msgs/Marker` | macroノードと旧エッジ表示の削除。 |
| `/gng_mapper/macro_keyframe_count_markers` | `visualization_msgs/MarkerArray` | 撮影済み区画数 `n/6`。 |
| `/gng_mapper/micro_graph_nodes_marker` | `visualization_msgs/MarkerArray` | micro姿勢の矢印。 |
| `/gng_mapper/meso_goal_marker` | `visualization_msgs/Marker` | 目標位置と方向。 |
| `/gng_mapper/keyframe_pose_markers` | `visualization_msgs/Marker` | キーフレーム姿勢の三角形。 |

通常モードのグラフ配信タイマーは30 Hz、Markerは2 Hz、ノード数・追跡率のコンソール表示はWall Timerで1 Hz。キーフレーム等のイベント時にも配信される。これは設定周期であり、処理負荷やROS時刻により実レートは変わる。

### 3.3 Controllerの入出力

通常モードでは `/gng_mapper/hierarchical_map_state`、`/gng_mapper/current_camera_pose`、`/gng_mapper/no_odomimu`、`/gng_mapper/connectivity_recovery_direction`、`/gng_mapper/keyframe_tracking_ratio` を購読する。`odomimu`を直接購読しない。2回目撮影モードでは統合地図トピックを購読せず保存地図を読む。

配信は `/cmd_vel`（`geometry_msgs/Twist`）、`/gng_astar_controller/planned_path_marker`、`/gng_astar_controller/reference_path_marker`（いずれも `visualization_msgs/Marker`）、`/gng_astar_controller/reached_meso_goal`、`/gng_astar_controller/request_new_meso_goal`、`/gng_astar_controller/unreachable_meso_goal`（いずれも `std_msgs/Int64`）、`/gng_astar_controller/planned_meso_path_ids`（`std_msgs/Int64MultiArray`）、`/gng_astar_controller/capture_turn_angles`（`std_msgs/String`）である。

`TopologicalGraph` はヘッダ・層名・GraphNode配列・GraphEdge配列、`HierarchicalMapState` はrevision・mesoグラフ・目標の有無と内容を持つ。GraphNodeにはID、親ID、Pose、観測回数、所属数、方向区画カウントなどがあるが、各層で全項目が有効とは限らない。GraphEdgeには両端ID・距離・yaw差・コストがある。mesoエッジのコストは距離である。

## 4. 時刻・姿勢・起動時待機

`odomimu`の位置姿勢を時刻付きで最大1000件保持する。`cameraPoseAt(stamp)` は最も近い時刻のIMU姿勢と外部変換から次を計算する。補間や最大時刻差の検査はない。

```text
p_GC = p_GI + R_GI p_IC
R_GC = R_GI R_IC
```

カメラ光学座標の+Zをglobal座標へ回し、そのXY成分の `atan2(y,x)` をカメラの水平前方yawとして扱う。`linear.x>0` は機体前方、`linear.z>0` は上方、`angular.z>0` は左旋回というインターフェースを想定する。画像上の光軸と実機の前進方向が一致しない構成では、別途変換を検証する必要がある。

通常探索では、購読しているOpen-VINSの各出力のうち最初に受信した時刻から `mapping_start_delay_=20.0` 秒をROS時刻で待ち、それまではグラフ更新・通常モードのキーフレーム登録とグラフ配信を開始しない。姿勢受信と `current_camera_pose` 配信、特徴点の追跡情報・障害物点の取得は進む。既存地図の読込自体は起動時に行う。`2nd_capture_flight` はこの待機の対象外。

その後、学習によって最初の新規mesoノードが作られてから、さらに `initial_goal_selection_delay_=10.0` 秒後に初回目標選択が有効になる。これはマップ構築開始待機とは別であり、初期2ノードだけではこのタイマーは始まらない。初回目標は機体前方±45°の候補を対象とする。遅延の計測にはROS時刻を用いるため、シミュレーション時刻が停止すると待機も進まない。

## 5. 障害物点と自由空間レイ

`points_slam` はxyz有限かを検査した後、カメラ座標の深度が正で `0.10～15.0 m` の点をglobal座標の障害物として保持し、非空ならKdTreeを構築する。点の追跡IDや観測回数はこのトピックでは検査しない。

`loop_feats` は、有限xyzと必要なchannel情報を持つ点からIDを取得し、深度 `0.10～15.0 m`、同一IDの直前位置との差 `0.5 m以下`、連続追跡 `30回以上` を満たした点をレイ終端に使う。追跡数はメッセージ上の連続観測回数であり、秒数ではない。条件不適合や消失時には履歴をリセットする。

カメラ位置を `c`、特徴点を `f`、`L=||f-c||`、単位方向を `u=(f-c)/L` とする。特徴点の手前0.8 mを除き、global高さ `0.5～2.5 m` を満たすレイ区間を求める。サンプルのプールは作らず、1つの `loop_feats` 処理中、最大150回それぞれレイをランダム選択し、その有効区間上の距離を一様乱数で選ぶ。

```text
s = c + d u
0 <= d <= L - 0.8 m、かつ 0.5 <= s.z <= 2.5 m
```

有効な障害物KdTreeがあるとき、候補から最近傍 `points_slam` までの距離が0.5 m未満ならその試行は棄却し、再抽選して埋め合わせはしない。障害物点群が未受信または空の場合、最近傍検査は省略される。`loop_feats` を代わりの障害物点群には使用しない。`points_slam` の時刻鮮度に対する上限はここでは検査されない。特徴点へのレイは実環境の空き領域を保証しない。

## 6. meso層GNG

新規GNGには初期ノード2個があり、x・yは各[-1,1] m、zは[0.5,1.0] mの乱数位置に置かれる。保存地図が正常に読めれば内部状態を復元する。初期上限は300ノード、使用率が95%を超えると上限を50ずつ引き上げる。

受理された各自由空間点に対し、最近傍既存ノードから0.60 m以上であれば、その点に新規ノードを作り最近傍と接続する。それ以外は第一・第二勝者を求め、第一勝者の累積誤差・観測回数、勝者と隣接ノードの位置、勝者間エッジを更新する。基本学習率は第一勝者0.005、隣接0.0005。観測20回以上では0.5倍、100回以上では0.05倍とする。

標準挿入周期はサンプルの学習試行20回。累積誤差最大ノードと、その隣接ノード中で誤差最大のものが `2 × meso_min_node_distance_ = 0.80 m` 以上離れていれば中点に挿入し、元のエッジを2本に置換する。必要条件を満たさなければ挿入しない。年齢によるエッジ削除は使わない。

学習後の整理は、近接ノードの統合、障害物近傍の検査、孤立ノードと小規模連結成分の処理、macro更新などからなる。近接統合は0.35 m以内が10回継続した組のうち最近接の1組を対象とし、固定ノードは対象から除外する。孤立ノードは10回の確認後に削除する。小規模連結成分は全ノード数の5%未満を対象とし、固定ノードを含む成分は保護される。

Controllerが配信した経路IDと目標IDは学習時の移動・通常の統合等から固定される。一方、障害物点から0.5 m未満のmesoノードは固定中でも削除される。mesoエッジも、点と線分の距離が `new_edge_obstacle_clearance_=0.5 m` 以下なら、経路上であっても現在は1回の検出で削除される。障害物KdTreeによる候補抽出後に厳密な点―線分距離を計算し、端点位置・障害物点群が変わっていない場合等は再検査を省略する。障害物を受信したときにも検査を行う。経路に使っていたノードやエッジがなくなると、Controllerは次の同期グラフ受信時に現在経路を破棄し停止・再計画する。

## 7. キーフレームとmacro・micro

### 7.1 キーフレーム

マップ構築待機の完了後、姿勢と外部変換が揃い、odomimuがタイムアウトしていないときの最初の画像を登録する。MONO8画像に `goodFeaturesToTrack` を適用し、最大400特徴点を保持する。以後、前回キーフレーム画像から現在画像にPyrLK optical flowを求め、成功・画像内・追跡誤差15以下の点数を前回特徴点数で割る。追跡率が0.90未満なら新規登録する。前回の特徴点が空の場合も登録する。移動距離・回転角・経過時間による別の登録条件はない。

各キーフレームには画像時刻に近い `cameraPoseAt()` の位置・姿勢を保存する。追跡率は新たなキーフレーム登録時には一旦未確定となる。可視化は黄色い三角形である。

### 7.2 macro

最初のmacroは初期mesoの一つをアンカーとする。新規mesoが既存macroから8.0 m以上離れると、そのmesoをアンカーとするmacroの追加を試みる。15.0 m以上の場合は最近傍macroとの中点に最も近いmesoにも中継macroの追加を試みる。重複アンカーは作らない。macro同士が7.0 m以下に近づくと最近接ペアを統合し、中点を置いた後、最近傍mesoを新アンカーとして次回以降追従する。

アンカーmesoが削除された場合、残ったmesoのうちmacro位置に最も近いものを新たなアンカーとする。各mesoは最近傍macroに属する。各キーフレームは最近傍mesoを介してmacroに属し、総数と光軸yawを60°ごとに区切った6区画の枚数を数える。区画に2枚以上あれば撮影済みである。macroノード間エッジは生成しない。

### 7.3 micro

キーフレームの所属macro・yaw区画にmicroが未登録で、キーフレームから最近傍mesoが0.5 m以内、画像時刻から0.5秒以内の有効追跡特徴点数が30以上なら、その位置と姿勢をmicroとして保存する。同一macro・同一区画につき最大1個、すなわち原則macroごと最大6個。macro統合時に同一区画で重複したmicroは古いIDだけ残す。

microは位置・姿勢、所属macroと区画、追跡点数、撮影方向±30°の水平角内にあるmesoノード数を保持する。このカウントには距離上限も遮蔽検査もなく、実際の画像への投影や可視性を保証しない。micro間エッジはない。

## 8. 目標選択

現在カメラ位置に最近いmesoからmesoエッジをたどり、到達可能な連結成分を求める。到達可能数が全体の10%未満なら、条件を満たすレイがある場合に低連結復旧方向を通知する。

macro選択は撮影未完了の継続エリアや現在エリアを考慮し、撮影済み区画数が少ないこと、総キーフレーム数が少ないことなどを使う。候補macro内に到達可能な未選択mesoがない場合、近い別macroも試す。対象macroで枚数最少の区画を選び、その中心角を最終目標yawとする。選択macroに属し、現在位置側から到達可能で、過去に最終目標として選択済みでないmesoを候補とし、区画中心方向との角度差などで選択する。初回は前方±45°の制約がある。目標候補がない場合は目標なし状態を配信する。

Controllerが現在目標への到達を通知すると、Mapperは目標を空にした状態を配信し、その後に次を選ぶ。明示的な再選択要求も受け付ける。目標や経路IDは固定対象になるが、前章の障害物削除は例外である。詳細なタイブレークは実装の `publishHierarchicalGraphs()` を参照。

## 9. Controllerの経路計画

統合メッセージのmesoグラフと目標を使用し、カメラ姿勢と組み合わせる。監視タイマーは5 Hz。受信グラフは無向エッジとして隣接関係を構成し、A*ではエッジコストと三次元直線距離ヒューリスティックを使う。

現在の `local_step` では、まず最終目標が現在位置から3 m以内かつ前方±45°であれば、最近傍mesoを始点とし最終目標までのA*を試す。それ以外では現在の最近傍mesoを始点に連結成分を探索し、以下を満たすmesoを局所サブゴール候補にする。

- 現在位置から5 m以内、前方±45°以内。
- 始点自身ではなく、始点からエッジをたどって到達可能。
- 同じ最終目標について到達済みサブゴールではない（最終目標は例外）。

候補のうち最終目標までの三次元距離が最小のものを選び、始点からその候補まで実際のmesoエッジ列に沿うA*を行う。局所サブゴールは到達時に履歴へ記録する。候補がない場合は探索旋回に移る。局所経路追従中、最近傍mesoが変われば再計画する一方、最終目標までの直接A*が有効な間は最近傍の変更だけでは再計画しない。

経路の最初のノードは探索上の始点であり、その位置へ戻ることを避け、現在位置から最初のエッジへの投影点に合流して後続ノードへ進むよう追従経路を作る。水色の `/gng_astar_controller/planned_path_marker` はこの追従経路を描く。実際の制御軌跡が完全に一致する保証はない。

別モードの `astar` はグラフの距離コスト経路を探索する。`gentle_turn` は近距離ではA*、それ以外は機体方向に接する半径0.6 m以上の基準円弧とグラフ経路を比較する方式である。基準とエッジ列の長さ比較などの制約があり、条件に合う経路が必ず存在するとは限らない。基準軌跡のMarkerは `/gng_astar_controller/reference_path_marker`。

## 10. rotate_and_goと速度指令

制御再計算は5 Hz、保持指令の `/cmd_vel` 配信は20 Hz、コンソール表示は0.2秒ごとが設定値である。イベントによる即時ゼロ配信もある。設定値と実測レートは別である。

上限は `max_linear_speed_=0.2 m/s`、`max_yaw_rate_=0.2 rad/s`、通常の横方向上限は0.01 m/s。P型の速度関数は位置・yaw誤差に0.5を掛け、非ゼロの移動・旋回についてそれぞれ下限0.05、上記上限に制限する。各軸要求を合成した並進ノルムも上限に収める。

`rotate_and_go` は次のノードに向けて旋回し、方向が30°未満になれば前進する。前進中にyaw誤差が30°を超えると旋回へ戻る。旋回停止の判定値は20°、進行中の高度不感帯は0.2 m。正面から160°以上のyaw誤差では左方向を選ぶ処理がある。その場旋回は共通処理で2秒旋回・3秒停止の周期となる。

途中ノードの許容距離は0.3 m、局所サブゴールは0.4 m、最終目標は0.5 m。現行の `positionReachedAfterConvergence()` は名前に反して収束履歴を使用せず、距離が許容値以下であれば到達とする。最終位置に一度到達した後は最終yawを優先し、位置が外れた場合は前後・左右の補正をそれぞれ最大0.05 m/sで加える。最終yaw誤差が20°以内で、位置条件も満たした時に到達通知する。

## 11. 停止、復旧、目標除外

- Mapperは `odomimu` が5秒途絶すると `no_odomimu=true` を配信し、グラフ更新やキーフレーム処理を停止する。原点の偽姿勢は配信しない。再受信後、外部変換と姿勢が揃えば復帰する。
- Controllerは `no_odomimu`、姿勢タイムアウト、必要入力不足などではゼロを出す。経路計画待ちには直前の有効経路に沿った後退と旋回、またはその場旋回を行う場合がある。障害物により無効化された直前経路は後退に使わない。
- 低連結復旧方向が有効な場合、安全レイ方向へ旋回した後、0.1 m/sを上限に3秒ごと前進・後退を切り替える。安全レイは疎な特徴点に基づくため、衝突しない保証はない。
- 通常探索の `kinematic_model_compare` 復旧旋回モード自体はfalseだが、目標追従中の到達不能目標検出には指令と実際の変化の比較を使う。理想変化が十分ある区間で実変化が25%以下の状態が10秒連続すると対象目標の削除を要求する。加えて、追跡率が0.90以上の状態が条件を満たして10秒続いた場合にも削除を要求する。追跡率の鮮度上限は0.5秒である。これらは壁の存在を直接証明する判定ではない。
- `go_home_when_stopped=true` では、必要入力が揃っているなどの条件下で全指令ゼロが10秒続くとglobal原点への帰還を開始する。帰還可能性と原点の物理的な安全は保証されない。
- 目標への120秒制限はソースにあるが、現在 `kNavigationTimeLimitEnabled=false` で無効。経路未生成が10秒続くと、条件によって目標再選択を要求する。

## 12. 時刻tを中心とする処理例

1. 時刻t前後に `odomimu` が到着すると姿勢履歴を更新し、外部変換を合成した現在カメラ姿勢を配信する。
2. `points_slam` が到着すると、その時刻に近い姿勢で深度を検査し、障害物KdTreeを更新する。マップ構築が有効ならノード・エッジの障害物検査を実施する。
3. `loop_feats` 到着時、追跡された点をレイ終端として選別する。20秒待機後なら最大150回、毎回ランダムなレイと位置から自由空間候補を抽出し、受理点でGNGを更新する。
4. 画像到着時、待機・姿勢条件を満たせば光学フローから追跡率を求め、必要に応じてキーフレームとmicro候補を登録する。
5. Mapperの30 Hzタイマーは、到達可能なグラフと探索目標を同じ `HierarchicalMapState` にまとめる。Controllerはその受信時に既存経路のノード・エッジが残っているかも検査する。
6. Controllerは5 Hzの経路監視で必要に応じて計画し、別の5 Hzタイマーで最新の姿勢・目標から速度を計算する。20 Hzタイマーは最新の速度値を繰り返し配信する。

これらは別々の到着・タイマーイベントであり、「時刻tの一つのVIO出力から同時刻tの速度が必ず決まる」同期処理ではない。

## 13. 保存、意思決定ログ、2回目撮影

`save_map_=true` の通常探索では指定された `graph_archive/gng_topological_map_state.txt` の読込・保存を試みる。mesoの位置・接続・学習状態、macro、microの位置・姿勢などを再利用可能な形式で保存する。キーフレーム枚数・区画カウントは再利用時に引き継ぐ探索実績とはしない。正常終了や探索完了時に保存を試みるが、強制終了、通信やファイル権限の問題では保証されない。

意思決定ログは `gng_log` 以下に各ノードが保存し、起動時に各自のログを上書きしてから追記する。速度指令コンソール出力とは別である。

共通の `kSecondCaptureFlight=true` で両パッケージをリビルドすると、Mapperは保存地図を読み、グラフの学習・更新を行わず、カメラ姿勢とmeso・micro・キーフレームの可視化を行う。Controllerも地図を起動時に読み込み、各microに最近傍mesoを対応付ける。入退エッジの水平旋回角を計算し、距離と旋回コストを使って全体巡回経路を求め、計画中はゼロを配信する。各視点に対応する姿勢を実施した後、原点へ帰還する。読込や経路計画に失敗すればゼロを保持する。大域計画は対象数が増えると計算量が増大し得る。

## 14. 実験前に特に確認すること

1. `kUpAndDownForSim=true` が現状のため、実機では意図しない上下動の危険がないか確認する。
2. VIOのスケール・カメラ外部変換・軸・時刻同期、`/cmd_vel` の機体側の解釈を検証する。
3. `points_slam` が空でも自由空間学習が進み得ること、疎な特徴点では壁や透明物を完全に検出できないことを理解する。
4. 障害物近傍ノード・エッジは経路選択中でも消える。ノイズが多いと経路再計画が頻発し得る。
5. 現在のソースと実行バイナリ、保存地図の座標系・読み込み先、トピック実測レートを確認し、制御・衝突回避を実機投入前に段階的に検証する。
