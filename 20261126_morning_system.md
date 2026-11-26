# gng_mapper・gng_astar_controller システム仕様（2026-11-26時点）

## 1. 対象と読み方

この文書は、ワークスペースのソースコードを基準にした実装整理である。Open-VINSは正常に動作し、画像・IMUの同期、キャリブレーション、座標変換が適切であることを前提とする。ただし、正常なVIOや疎な特徴点があることは、自由空間・経路の安全性を保証しない。実機での到達精度、配信周波数、衝突回避性能を測定した報告ではない。

主な参照先：

- `src/gng_mapper/src/main.cpp`：Mapperの入出力、画像、特徴点、階層化、目標、可視化、保存。
- `src/gng_mapper/src/GrowingNeuralGas.cpp` と `include/gng_mapper/GrowingNeuralGas.hpp`：meso GNG。
- `src/gng_astar_controller/src/gng_astar_controller_node.cpp`：経路計画、状態遷移、速度指令。
- `src/gng_astar_controller/src/capture_route_planner.hpp`：2回目飛行の旋回コスト付き探索。
- `src/gng_astar_controller/src/saved_topological_map.hpp`：Controllerの保存地図読込。
- `src/gng_mapper/msg/*.msg`：独自ROSメッセージ。

以下の数値は調査時点のソース内既定値であり、以前の会話・設定値ではない。ソース変更後はリビルドが必要である。既に実行中のバイナリがこのソースからビルドされたかは別途確認する。

## 2. 構成と現在のモード

```text
camera image ───────────────────────────────┐
Open-VINS: odomimu, loop_extrinsic ───────┐ │
           loop_feats, points_slam ─────┐ │ │
                                        ↓ ↓ ↓
                                  gng_mapper
                    自由空間レイ → meso GNG → macro/micro
                    キーフレーム → 撮影状況 → 目標meso
                                        │
                     同期済みmesoグラフ・目標、カメラ姿勢
                                        ↓
                             gng_astar_controller
                          local_step + rotate_and_go
                                        ↓
                                     /cmd_vel
```

`src/gng_mapper/include/gng_mapper/capture_mode.hpp` の `kSecondCaptureFlight` は現在 `false`。通常探索が有効。Controllerのソース内既定は経路計画 `local_step`、速度制御 `rotate_and_go`。`altitude_sway=false`、`kinematic_model_compare=false`、`go_home_when_stopped=true`。通常探索の120秒制限は `kNavigationTimeLimitEnabled=false`。Mapperの `save_map_=true`、両ノードの意思決定ログは有効である。

`kSecondCaptureFlight=true` にして両パッケージをリビルドした場合は、保存済み地図を固定して巡回する別動作になる（第14章）。この設定はROSパラメータではない。

## 3. ROSトピック一覧

### 3.1 Mapperの購読

| トピック | 型 | 用途 |
|---|---|---|
| `/run_subscribe_msckf/odomimu` | `nav_msgs/Odometry` | IMU位置・姿勢と時刻履歴。外部変換と合成しカメラ姿勢を計算。 |
| `/run_subscribe_msckf/loop_extrinsic` | `nav_msgs/Odometry` | IMUからカメラへの外部変換。 |
| `/run_subscribe_msckf/loop_pose` | `nav_msgs/Odometry` | 購読して履歴を保持。ただし現在のカメラ姿勢計算は `odomimu` と外部変換を使用。 |
| `/run_subscribe_msckf/loop_feats` | `sensor_msgs/PointCloud` | ID付き特徴点を連続追跡し、自由空間レイを生成。 |
| `/run_subscribe_msckf/points_slam` | `sensor_msgs/PointCloud2` | 障害物点群とKdTree。自由空間点・エッジの障害物距離検査。 |
| `/camera/color/image_raw` | `sensor_msgs/Image` | キーフレーム判定。内部でMONO8へ変換。 |
| `/gng_astar_controller/reached_meso_goal` | `std_msgs/Int64` | 現在目標への到達・目標不在の通知。 |
| `/gng_astar_controller/request_new_meso_goal` | `std_msgs/Int64` | 目標の再検討要求。 |
| `/gng_astar_controller/planned_meso_path_ids` | `std_msgs/Int64MultiArray` | 追従経路上のmeso ID。学習・統合・削除等からの保護に使用。 |

### 3.2 Mapperの配信

| トピック | 型 | 内容・タイミング |
|---|---|---|
| `/gng_mapper/current_camera_pose` | `geometry_msgs/PoseStamped` | 外部変換受信後、`odomimu` 受信ごと。frameは`global`。 |
| `/gng_mapper/no_odomimu` | `std_msgs/Bool` | 起動時true、正常姿勢配信時false、タイムアウト時true。latched。 |
| `/gng_mapper/meso_graph` | `gng_mapper/TopologicalGraph` | 通常モードのmesoグラフ。タイマー既定30 Hz、latched。 |
| `/gng_mapper/macro_graph` | `gng_mapper/TopologicalGraph` | macroノードと所属・撮影枚数。現在macroエッジは生成しない。 |
| `/gng_mapper/micro_graph` | `gng_mapper/TopologicalGraph` | 保存したmicro撮影位置・姿勢。 |
| `/gng_mapper/most_unexplored_meso_node` | `gng_mapper/ExplorationGoal` | 単独目標。目標なしは`meso_node_id=-1`。 |
| `/gng_mapper/hierarchical_map_state` | `gng_mapper/HierarchicalMapState` | mesoと目標の同期スナップショット。通常モードControllerの入力。latched。 |
| `/gng_mapper/connectivity_recovery_direction` | `geometry_msgs/Vector3Stamped` | 低連結時に使う安全レイ方向。ゼロベクトルは非有効。latched。 |
| `/gng_mapper/meso_graph_nodes_marker` | `visualization_msgs/Marker` | RViz mesoノード。 |
| `/gng_mapper/meso_graph_edges_marker` | `visualization_msgs/Marker` | RViz mesoエッジ。 |
| `/gng_mapper/macro_graph_nodes_marker` | `visualization_msgs/Marker` | RViz macroノード。 |
| `/gng_mapper/macro_graph_edges_marker` | `visualization_msgs/Marker` | 旧macroエッジ表示の削除用。macroエッジ自体は作らない。 |
| `/gng_mapper/macro_keyframe_count_markers` | `visualization_msgs/MarkerArray` | 各macroの撮影済み方向数`n/6`。 |
| `/gng_mapper/micro_graph_nodes_marker` | `visualization_msgs/MarkerArray` | micro撮影姿勢の矢印。latched。 |
| `/gng_mapper/meso_goal_marker` | `visualization_msgs/Marker` | 目標mesoの赤い球と方向矢印。 |
| `/gng_mapper/keyframe_pose_markers` | `visualization_msgs/Marker` | キーフレームの黄色い三角形。latched。 |

グラフ配信はタイマー30 Hz、RVizマーカーはタイマー2 Hzが設定値。キーフレームやmicro表示等はイベント時にも配信される。処理負荷・入力停止・ROS時刻等により実際の受信周波数が設定値になる保証はない。2回目撮影モードの制限は第14章を参照。

### 3.3 Controllerの購読・配信

| 方向 | トピック | 型・内容 |
|---|---|---|
| 購読 | `/gng_mapper/hierarchical_map_state` | 通常探索時のみ、同期mesoグラフ・目標。 |
| 購読 | `/gng_mapper/current_camera_pose` | `geometry_msgs/PoseStamped`、現在カメラ姿勢。 |
| 購読 | `/gng_mapper/no_odomimu` | `std_msgs/Bool`、VIO停止通知。 |
| 購読 | `/gng_mapper/connectivity_recovery_direction` | 低連結復旧方向。2回目飛行ではコールバックで無視。 |
| 配信 | `/cmd_vel` | `geometry_msgs/Twist`、速度指令。既定20 Hzの配信タイマー。 |
| 配信 | `/gng_astar_controller/planned_path_marker` | `visualization_msgs/Marker`、水色経路。 |
| 配信 | `/gng_astar_controller/reference_path_marker` | `visualization_msgs/Marker`、gentle_turn基準軌跡。 |
| 配信 | `/gng_astar_controller/reached_meso_goal` | `std_msgs/Int64`、到達等の通知。 |
| 配信 | `/gng_astar_controller/request_new_meso_goal` | `std_msgs/Int64`、目標再選択要求。 |
| 配信 | `/gng_astar_controller/planned_meso_path_ids` | `std_msgs/Int64MultiArray`、追従経路ID。latched。 |
| 配信 | `/gng_astar_controller/capture_turn_angles` | `std_msgs/String`、2回目飛行の入退エッジ別旋回角表。latched。 |

Controllerは`odomimu`を直接購読しない。2回目飛行では統合グラフを購読せず保存地図を読み込む。

### 3.4 独自メッセージの意味

`TopologicalGraph`はheader、layer、`GraphNode[]`、`GraphEdge[]`。GraphNodeはid、parent_id、pose、observation_count、assigned_meso_count、assigned_keyframe_count、12要素のkeyframe_yaw_bin_counts、visible_meso_node_countを持つ。ただしすべての層で全フィールドに意味のある値が入るわけではない。macroの方向管理には6区画が使われる。GraphEdgeはfrom_id、to_id、distance、yaw_difference、cost。mesoでは距離をcostとして使用。

`ExplorationGoal`はmeso ID、目標pose、中間yawの有無と値。`HierarchicalMapState`はrevision、同じスナップショットのmeso_graph、`has_exploration_goal`とexploration_goalを含む。Controllerは統合トピックを優先して扱う。

## 4. 自己位置と座標

Mapperは`odomimu`の位置・姿勢を時刻付きで最大1000件保持し、`cameraPoseAt(stamp)`では最も時刻の近いIMU姿勢を使う。補間や時刻差の上限は設定されていない。`loop_extrinsic`の位置・姿勢を合成し、概念的に

```text
p_global_camera = p_global_imu + R_global_imu * p_imu_camera
R_global_camera = R_global_imu * R_imu_camera
```

を得る。`odomimu`を受信した時点で外部変換があれば`current_camera_pose`と`no_odomimu=false`を配信する。画像・点群処理でもメッセージ時刻近傍の同じ関数を使う。`loop_pose`をそのまま現在姿勢として使わない。

カメラの水平向きは、カメラ光学座標の+Z軸をglobalへ回転し、そのXY投影に`atan2(y,x)`を適用する。これはカメラの視線方向が機体の正面方向と一致することを必要とする。経路目標のyawはglobal XY上の方向角である。

Controllerの指令は、意図として`linear.x>0`が機体前進、`linear.z>0`が上昇、`angular.z>0`が左旋回。実機インターフェースがこの約束に従うこと、姿勢軸・符号・外部変換が実機に一致することは別途検証が必要。

## 5. 入力特徴点と自由空間サンプリング

### 5.1 障害物点：points_slam

`points_slam`を受けると、xyzが有限かを確認し、受信時刻に対応するカメラ座標系へ変換する。カメラ光学軸方向の深度`z_camera`が正かつ0.10～15.0 mの点をglobal座標のまま障害物として保持し、非空ならPCL KdTreeを作る。IDや追跡回数はこの点群から検査しない。

### 5.2 レイ終端：loop_feats

各特徴点について有限xyz、必要なchannel情報、IDを確認し、カメラ深度が正かつ0.10～15.0 mであること、同一IDの直前三次元位置との差が0.5 m以下であることを調べる。条件を満たして連続30回以上観測された特徴点のみをレイ終端に使う。IDが消えたり深度条件・位置変化に失敗したりすると連続追跡数がリセットされる。これは時間ではなく受信した特徴点メッセージ上の観測回数である。

### 5.3 サンプル位置

カメラ位置を`c`、特徴点を`f`、距離を`L=||f-c||`、単位方向を`u=(f-c)/L`とする。`d=0, 0.2, 0.4, ...` mについて、`d <= L-0.8 m`の間、`s=c+d*u`を生成する。globalの`s.z`が0.5～2.5 mのものだけを残す。

有効な`points_slam` KdTreeがあり点群が非空なら、各候補の最近傍障害物までの距離が0.5 m以上の場合だけ残す。KdTreeが無効または障害物が空の場合、現実装ではこの最近傍距離検査を省略し、候補をそのまま使う。`loop_feats`を代替障害物点群にはしない。`points_slam`の鮮度上限は実装されていない。

この自由空間は「特徴点までの観測レイから推定した空間」であり、未知の壁・ガラス・疎な特徴点の間を占有していないことを証明するものではない。

## 6. meso GNGの構築

### 6.1 初期状態・容量

新規地図では2ノードを乱数で生成する。global座標でx,yは各[-1,1] m、zは[0.5,1.0] m。初期macroは最初のmesoに対応する。保存地図を正常に復元した場合はその内部状態を使う。

meso上限は初期300。現在ノード数が上限の90%を超えると100ずつ拡張する。自由空間サンプルが非空の`loop_feats`処理で、GNG学習後、近接統合、障害物エッジ判定、孤立ノード処理、連結成分キャッシュ構築、小規模成分処理、macro更新を行う。

### 6.2 1メッセージ内の学習

残ったサンプル集合から復元抽出でランダムに1点ずつ選び、既定150回繰り返す。同じサンプルが複数回選ばれる場合がある。各選択で次を行う。

1. 最近傍mesoとの距離が0.60 m以上で、ノード上限等の条件を満たせば、そのサンプル位置に新しいノードを挿入し、最近傍ノードに接続する。この回は通常勝者更新を行わない。
2. 挿入しなかった場合、第一・第二勝者を探し、第一勝者の誤差と観測回数を更新する。第一勝者と第二勝者を接続し、第一勝者と隣接ノードをサンプル側へ移動する。
3. サンプル選択20回ごとに累積誤差ベースの挿入を試みる。誤差最大の接続済み非固定ノードと、その非固定隣接ノード中で誤差最大のものを選ぶ。両者が`2 × 0.40 = 0.80 m`以上離れていれば中点に挿入し、元の辺を二辺に置き換えて誤差を更新する。

第一勝者の基本学習率は0.005、隣接は0.0005。各ノードの観測回数が20以上なら倍率0.5、100以上なら0.05。固定対象のノードは重み・誤差・観測回数が更新されない。ソースは第一勝者誤差に距離を加算し、通常更新時に誤差を減衰させる。エッジ年齢による削除は現在無効。

### 6.3 統合・削除・保護

- 近接統合：0.35 m以内の非固定ノード対をKdTreeで探し、10回の連続確認後、対象中の最も近い一組を重心へ統合。外側への接続を引き継ぐ。
- 障害物エッジ：`points_slam`の候補をエッジ中点周辺のKdTreeで検索し、線分までの距離が0.5 m以下なら1回の検出でエッジを削除。新規・端点移動0.02 m以上・障害物点群更新等で再検査する。
- 孤立ノード：非固定の孤立ノードは10回連続確認後に削除。
- 小規模連結成分：全meso数の5%未満の成分を削除する条件がある。固定対象等の保護を考慮する。
- Controllerの経路IDと選択目標を固定ノードとする。追従経路に該当するエッジは障害物による削除判定をスキップする。

したがって、障害物が新たに検出されても追従中エッジの安全が保証されるわけではない。またGNGでエッジが再生成されることもある。

## 7. キーフレーム、macro、micro

### 7.1 キーフレーム

画像が届いても、`odomimu`、外部変換未受信またはタイムアウト中は登録しない。条件が揃ってからの最初の画像を登録する。画像はMONO8化し、`goodFeaturesToTrack`で最大400点を検出する。以降、登録画像から現在画像へPyrLK optical flowを計算し、追跡成功・誤差15以下・画像内の点数を共通点数とする。

```text
追跡率 = 有効な共通特徴点数 / 前回キーフレームの特徴点数
追跡率 < 0.90 → 新キーフレーム
```

前回キーフレームの特徴点が空の場合も新規登録する。位置移動量・旋回量・経過時間による追加条件は現在使わない。キーフレームには画像時刻に近い`cameraPoseAt()`の位置・姿勢を保存し、黄色い三角形で表示する。

### 7.2 macro

各macroはアンカーmesoの位置を追従する。アンカーが削除された場合、残存mesoからmacro位置に最も近いものを新アンカーとする。新規mesoについて既存macroから8 m以上なら同じ位置にmacroを作る。15 m以上なら、最近傍macroとの中点に近いmesoにも中継macroを作ることを試みる。アンカーの重複は避ける。

macro同士が7 m以下なら近い組を統合し、中点に新macroを置き、近いmesoを新アンカーとする。その後の更新では新アンカーに追従する。各mesoは三次元距離が最小のmacroに割り当て、macroごとのmeso数を数える。現在macro同士を結ぶエッジは構築しない。

各キーフレームは最近傍mesoを介してmacroに割り当て、macroのキーフレーム総数と、カメラ光軸yawを6等分した60°区画ごとの枚数を再計算する。区画に2枚以上あれば撮影済み扱い。これは撮影姿勢の数であり、画像品質や実際の表面カバレッジの保証ではない。

### 7.3 micro

キーフレームの位置・姿勢を撮影候補として記録する。macroとyaw区画が同じ既存microから3 m以上、最近傍mesoまで0.5 m以内、画像時刻と0.5秒以内に得た有効追跡特徴点数が30以上の場合に生成する。同じ区画でも3 m以上離れれば複数生成される。

microはID、所属macro、位置・姿勢、区画、追跡特徴点数、視野内meso数を保持。視野内meso数は水平yaw方向±30°に入るmesoノードの数で、距離上限や実際の遮蔽判定はない。各micro間のエッジは構築しない。

## 8. 通常探索の目標選択

Mapperは現在カメラ位置の最近傍mesoを求め、そのmesoからエッジで到達可能な連結成分を候補制限に使う。macro選択では、未完了の継続macroを優先し、次に現在位置のmacroを優先する。以後は撮影済み6区画数が少ないmacro、同数なら総キーフレーム数が少ないmacro等を選ぶ。

選択macroの中でキーフレーム枚数が最少の60°区画を選び、その中心角を目標yawとする。同じmacroに所属し、現在位置側の連結成分に属し、過去に最終目標として選択されていないmesoから、macro中心から見た区画方向との角度差が小さいものを優先する。区画内で同じ角度誤差ならmacroからの水平距離が大きい候補を優先。区画内が空なら最も方向の近い候補を使う。対象macroに到達可能候補がない場合は近い別macroを順に試す。

Mapperは別途、目標mesoから見た6方向の画角内meso数を調べ、最少方向を中間yawとして目標メッセージに含める。ただし現在の`rotate_and_go`最終姿勢処理は最終yawを使い、中間yaw経由を実行しない。

Controllerから現在目標IDの到達通知が来たらMapperは目標IDを解除し、目標なし状態を先に配信する。次の更新以降に候補を選び、候補がなければ`has_exploration_goal=false`、単独目標ID=-1を配信する。別の古いIDの到達通知は無視する。Controllerから再選択要求を受けた場合も目標を再検討する。

## 9. 通常探索：局所経路計画

Controllerは統合メッセージからmesoと目標を同時に受け取り、現在カメラ姿勢と併用する。再計画監視は既定5 Hz。グラフは無向辺として扱い、A*の辺コストはMapperが配信する距離コスト、ヒューリスティックは三次元距離である。

現在の`local_step`：

1. 最終目標が現在位置から3 m以内で、水平前方±45°内（水平距離がほぼ0なら前方扱い）なら、現在最近傍mesoから最終目標mesoまで直接A*を試す。
2. それ以外は現在位置の最近傍mesoを始点とし、エッジをたどって到達可能な成分を求める。
3. 候補は現在から5 m以内、前方±45°、始点自身ではない、同じ最終目標で到達済みサブゴールではない、かつ始点から到達可能なmeso。直接隣接に限らない。
4. 候補中、最終目標までの三次元距離が最小のmesoをサブゴールとし、実エッジ上のA*経路を求める。到達済みサブゴールは履歴に加える。
5. 候補・経路がなければ探索旋回状態へ移る。追従中の局所経路は、計画時から現在最近傍ノードが変わると再計画する。直接最終A*経路はこの最近傍変化では再計画しない。

経路開始時、最初の辺ABに対して現在位置Pからの最近傍投影Qを求め、追従用の先頭位置をQに置き換える。開始点のIDは保持する。P→Q自体はグラフエッジではなく、その安全性はエッジの障害物検査だけでは保証されない。水色マーカーは現在位置と採用経路を可視化する。

`astar`と`gentle_turn`もソース設定として存在するが、現在の既定では選択されない。gentle_turnは条件を満たすと円弧基準とグラフ経路の偏差等を評価する。設定変更だけで現行の`local_step`と同じ動作になるわけではない。

## 10. rotate_and_goと速度指令

### 10.1 指令速度の生成

制御再計算5 Hz、保持指令の`/cmd_vel`配信20 Hz。実際の周期は負荷等に左右される。経路追従は状態機械で、対象への方向合わせ、前進、次ノード方向合わせ、最終yaw合わせを行う。

位置誤差`e`、yaw誤差`e_yaw=wrap(target-current)`に対する非ゼロのP要求は概念的に次のとおり。

```text
v = sign(e)     × clamp(0.5 × |e|,     0.1, 0.3) m/s
w = sign(e_yaw) × clamp(0.5 × |e_yaw|, 0.1, 0.3) rad/s
```

誤差がほぼゼロなら0。並進は前進・上下の合成ノルムが0.3 m/sを超えないよう縮小。yaw角速度上限は0.3 rad/s。rotate_and_goでは横速度を使わない。

- 対象ノード方向へのyaw誤差が30°未満になると前進フェーズへ移行する。前進中に30°超になれば方向合わせへ戻る。
- 前進中は水平距離に応じて前進P要求を出す。高度差の絶対値が0.1 m以上なら上昇・下降P要求も出す。yaw誤差が20°を超える場合、前進しながらyawも補正する。
- 中間ノード位置の許容は0.3 m、local_stepサブゴールは0.4 m、最終位置は0.5 m。最終yawは20°以内で旋回完了とする。
- 最終yaw調整中に位置が許容外へ出た場合、目標位置方向と高度も補正する。
- 並進ゼロかつ旋回非ゼロの要求には5秒旋回・2秒停止を適用する。前進しながらの旋回にはこの周期を適用しない。

`PID_tracker`をソース設定で選ぶこともできるが、既定は上記の`rotate_and_go`。設定に残るPIDゲインや一次遅れの説明を、rotate_and_goのすべての指令にそのまま当てはめてはならない。

### 10.2 到達と次目標

最終目標では位置と最終yawの処理後に到達通知を送り、現在経路とマーカーを消去する。Mapperは目標なしを配信してから次の目標を選ぶ。次の有効目標が届けば、Controllerが改めて経路を作る。

## 11. 復旧・待機・停止

- Mapperはodomimu受信が5秒途絶えると`no_odomimu=true`、キーフレームとグラフ更新を一時停止。原点の偽姿勢は配信しない。受信復帰と外部変換によりカメラ姿勢が得られればfalseへ戻る。
- Controllerは`no_odomimu=true`またはカメラ姿勢の5秒タイムアウトで経路を破棄してゼロ指令にする。グラフ・目標の受信後の鮮度タイムアウトは現在有効ではない。
- 正常入力があり経路待ちの場合、直前経路に沿って後退を試み、使えないときは旋回待機する処理がある。目標自体が未受信の場合は必須入力不足としてゼロになる。
- 到達可能mesoが全体の10%未満で安全レイが有効な場合、Mapperが復旧方向を配信。Controllerはレイ方向へ向いた後、0.1 m/sで3秒ごとに前進・後退を切り替える。レイがない場合に同じ復旧が必ず行われるわけではない。
- `go_home_when_stopped=true`：所定条件下で最終出力が全ゼロのまま10秒続くとglobal原点方向への帰還を開始する。すべてのゼロ状態が直ちに帰還に繋がるわけではなく、入力状態等の条件がある。
- 120秒の通常探索目標制限は既定オフ。有効化すると、目標受信後120秒で停止しMapperへ再選択要求。2回目撮影飛行にはこの通常探索制限を適用しない。
- `kinematic_model_compare=false`、`altitude_sway=false`が既定。

## 12. 時刻tを中心とした非同期処理の例

ROSは複数トピック・タイマーを非同期に扱う。以下は概念上の順序であり、「同一tの入力一式から必ずこの順で1回だけ出力する」同期パイプラインではない。

1. 時刻`t_odom`の`odomimu`を受け、IMU履歴を更新。外部変換受信済みならカメラ姿勢と`no_odomimu=false`を配信。
2. 時刻`t_slam`の`points_slam`を受け、近傍時刻のカメラ姿勢で深度選別し障害物KdTreeを更新。
3. 時刻`t_feats`の`loop_feats`を受け、近傍姿勢・30回連続追跡等を確認しレイを生成。高さ・障害物距離条件を適用し、GNGを150回更新して統合・削除・macro割当を実行。
4. 別の画像コールバックが追跡率からキーフレームを判定し、位置姿勢とmicro・macro撮影状況を更新。
5. Mapperのグラフタイマーがmesoと目標を同一の統合メッセージで配信。Controllerが最新の統合状態と別途受けたカメラ姿勢を保持。
6. Controllerの5 Hz計画監視が必要時にA*等を実行。別の5 Hz制御タイマーが最新姿勢から指令を再計算。
7. 20 Hz配信タイマーが直近の指令を配信。再計算間は同じ指令を繰り返す。停止条件時はゼロへ切り替える。

各ノードは通常`ros::spin()`の単一コールバック処理なので、重い処理は同じノード内の他コールバックを遅延させ得る。タイムスタンプ近傍選択は厳密同期ではない。

## 13. 地図保存・ログ

Mapperの保存先はソース内の`/home/kazuki/kalibr_ws/graph_archive/gng_topological_map_state.txt`。`save_map_=true`で通常起動時に読み込みを試み、探索完了時や正常終了処理で保存する。mesoノード・エッジ・誤差・観測回数等、macro、microの位置・姿勢等を保存し、復元後もmeso学習が可能な構造になっている。キーフレーム枚数・方向区画は再飛行に引き継がず、読み込み時に初期化する。保存・復元の成否、プロセスの終了方法、ファイル権限・空き容量は実行環境で確認する。異常終了や強制終了では保存を保証できない。

両ノードの意思決定ログは`gng_log`配下。それぞれのノード起動時に自分のログを初期化し、今回の実行内のイベントを追記する。前回ログは上書きされる。ログはROS時刻と意思決定メッセージで、全センサ情報や全速度指令の完全な記録ではない。

## 14. 2nd_capture_flightモード

共通ヘッダを`true`にして両パッケージをリビルドする。Mapperは保存地図を読み込み、特徴点による地図更新や目標選択を行わない。カメラ姿勢、no_odomimu、mesoノード・エッジ、現在実行中に取得したキーフレーム三角形、保存micro矢印を出す。地図保存・上書きもしない。地図が読めなければエラーとなる。

Controllerは同じパスの地図を起動時に読み込み、Mapperの統合グラフは購読しない。microそれぞれに最近傍mesoを対応させる。mesoノードでの全入退エッジ組について水平旋回角を計算し、`capture_turn_angles`に一覧を配信する。入射・出射の角度差は[-π,π]に正規化した絶対値。

各区間は状態を「前ノード・現在ノード」とするA*で、`辺長 + 3.0 × 絶対旋回角`を累積する。撮影地点では目標micro yawへの旋回費用も考慮。全micro姿勢の訪問順序は部分集合動的計画法で最適化し、原点に最も近い到達可能mesoから原点への直線を加えて帰還する。同じmesoに複数microが対応しても、それぞれのyawを訪問対象とする。巡回順は指定コストと選択された帰還接続点に対する最適であり、実機の最短時間・障害物安全性の保証ではない。

全体計算中は`calculating 2nd flight path ...`を表示し、専用スレッドがゼロ速度を配信。計算後は`rotate_and_go`で各mesoへ向かい、対応microのyawを取って次へ進む。原点まで0.1 m以内で完了・停止。未到達点がある、地図不正等で計画できない場合は停止する。

注意：部分集合最適化はmicro数に対して指数的に重くなり、計算中は通常のROSコールバックが進まない。最終mesoから原点までの直線はグラフエッジではなく距離制限もない。今回の障害物による再検証、床面回避、保存時と今回のVIO地図の位置合わせは保証されない。

## 15. 安全上の前提と確認事項

1. 特徴点・レイは疎であり、壁、ガラス、動的障害物や特徴のない物体を漏らし得る。空点群時の障害物距離検査省略にも注意する。
2. エッジ保護は地図・経路安定化の仕組みであり、衝突防止機能ではない。
3. Mapper・Controller間のグラフと目標は統合されるが、センサの時間同期、VIO座標の正しさ、障害物点の鮮度は保証しない。
4. 速度指令の機体座標系・旋回符号、ドローン側の速度制限、VIO軸、外部変換、フェイルセーフを実機側で確認する。
5. 飛行前に保存地図・RViz経路・原点帰還区間、停止時の挙動、`/cmd_vel`、目標および各トピックの実測レートをシミュレーションや安全な環境で検証する。
