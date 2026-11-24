# gng_mapper

自由空間を学習するメソ層GNGだけを構築します。以前存在したマイクロ層GNG、マイクロ層撮影姿勢、
マイクロ層エッジ、マイクロ層NBV状態およびそれらのPublish処理は削除済みです。
キーフレームの既観測方位は、通常のEuler yawではなく、カメラ光学座標系の
ローカル`+Z`視線軸を`global`座標系のXY平面へ投影して計算します。これにより、
Controllerが使用するカメラ前方yawおよびRVizのキーフレーム三角形と方向定義を
統一します。視線がほぼ鉛直で水平投影を定義できないキーフレームは、方位ビンの
更新には使用しません。
キーフレーム登録時に撮影yawを保存し、メソ層ノード位置の360度情報利得を計算します。
起動後`exploration_start_delay_=30秒`はグラフ学習とグラフPublishを継続しますが、
探索目標メソ層ノードの確定と`most_unexplored_meso_node`のPublishを保留します。

`/gng_mapper/current_camera_pose`には、キーフレーム姿勢と同じ`cameraPoseAt()`を使用し、
`odomimu`のIMU姿勢へ`loop_extrinsic`を合成した最新カメラ姿勢をPublishします。
`loop_pose`は購読を維持しますが、機体・カメラの位置姿勢計算には使用しません。

## 3D feature filters

Open-VINS特徴点は障害物点群と自由空間レイ生成へ渡す前に、カメラ光学座標系の
前方深度が`minimum_feature_depth=0.30 m`以上、
`maximum_feature_depth_=30.0 m`以下であることを確認します。

カメラから各特徴点へ伸びるレイは、特徴点までの残り距離が
`free_space_feature_endpoint_clearance_=0.8 m`以上ある範囲だけをサンプリングします。
従来のレイ長に対する80%という割合指定は使用しません。
この範囲は`free_space_sampling_step_=0.3 m`の等間隔でサンプリングし、特徴点までの
残距離に応じた可変ステップは使用しません。

レイ上で生成した自由空間候補のうち、ワールド座標系の高さが
`minimum_free_space_world_z_=0.9 m`以上、`max_free_space_world_z_=10.0 m`以下の
点だけをGNG学習へ渡します。両方の境界値を範囲に含みます。

さらに、現在フレームの有効な障害物特徴点をKdTreeで最近傍探索し、最近傍距離が
`free_space_obstacle_clearance_=0.5 m`以上の候補だけを自由空間サンプルとして
メソ層GNGの学習へ渡します。
採用された自由空間点に安全距離による重みの差は付けず、すべて同じ確率でメソ層GNGの
ランダム学習対象にします。

自由空間レイの終端には`/run_subscribe_msckf/loop_feats`の追跡特徴点を使用します。
特徴点ID別に30フレーム以上の連続追跡と、前回位置から0.5 m以下の位置変化を確認して
からレイを生成します。`/run_subscribe_msckf/points_slam`のSLAM特徴点はレイ終端には
使用せず、深度判定後に障害物KdTreeとエッジ障害物判定へ使用します。
障害物点には`points_slam`だけを使用し、未受信または空の場合も`loop_feats`点で
代用しません。この場合、障害物距離フィルタと障害物によるエッジ削除は実行しません。

## Meso GNG size and goal selection

- メソ層GNGの最大ノード数: 300

目標選択では、撮影yawを6個の60度撮影区画として保存・評価します。初回は
キーフレームが2枚以上登録された撮影区画数が最小のマクロ層
ノードを優先します。同数の場合は管轄キーフレーム総数が少ないものを選び、さらに同数
ならIDが小さいものを選びます。ただし新規に探索macroを決める際、現在位置の最近傍mesoが
所属するmacroの6区画が未完了なら、その現在エリアを最優先します。一度選んだマクロ層は、
6区画すべてが各2枚以上になるまで保持し、そのマクロ層内で目標メソ層ノードを更新します。
6区画すべてが満たされた時点でのみ別のマクロ層を選び直します。選択マクロ内では6区画から
キーフレーム枚数が最小の区画を選び、
現在のカメラ位置に最も近いメソ層ノードからエッジをたどって到達可能なノードだけを
候補にします。その中から、同じマクロ層に属して選択区画方向にあるメソ層ノードを
目標にします。保持中の目標がエッジ切断により到達不能になった場合も再選択します。
最初に選択したマクロ層内に到達可能なメソ層ノードがなければ、そのマクロ層から
三次元距離が最も近い未確認マクロ層へ切り替え、同じ選択処理を繰り返します。
目標mesoノードの位置を決定した後、その位置から60度刻みの6方向について水平±30度の
画角内に入る全mesoノード数を距離制限なしで数え、最も少ない方向の区画中心角を
目標姿勢にします。最少数の方向が複数ある場合は、macro側で選ばれた撮影不足yawに
最も近い方向を優先します。

## Macro graph

起動時の最初のメソ層ノードをアンカーとして、最初のマクロ層ノードを生成します。
その後、新規メソ層ノードと最近傍マクロ層ノードの距離が8.0 m未満なら追加せず、
8.0 m以上15 m未満なら新規メソ層ノードの位置へマクロ層ノードを追加します。
15 m以上ならその位置へ追加したうえで、両者の中点に最も近いメソ層ノードの位置にも
中継マクロ層ノードを追加します。同じメソ層ノードをアンカーとするマクロ層ノードは
重複して生成しません。
マクロ層ノードは対応メソ層ノードの移動に追従し、対応ノードが削除された場合は
残存メソ層ノードのうち最近傍のものへ再対応付けされます。マクロ層ノード同士が
7.0 m以下まで近づいた場合は両方を削除し、中点に新しい永続IDのマクロ層ノードを
生成します。新規ノードは中点に最も近いメソ層ノードへ対応付けられ、次回以降は
そのアンカーの位置へ直接追従します。各メソ層ノードの`parent_id`は
最近傍マクロ層ノードIDを表し、
マクロ層ノードの`assigned_meso_count`は所属メソ層ノード数を表します。
各キーフレームは撮影時の三次元カメラ位置に最も近いメソ層ノードを介して
マクロ層へ割り当てられ、`assigned_keyframe_count`はそのマクロ層ノードが
管轄するキーフレーム枚数を表します。カメラ光軸をグローバルXY平面へ投影した
撮影yawを60度刻みの6区画へ分け、`keyframe_yaw_bin_counts`の先頭6要素に区画別の枚数を
格納します。ROSメッセージ配列は互換性のため12要素のままとし、後半6要素は0です。
使用区画は`[-180,-120)`から60度刻みで並び、最後の区画は`[120,180]`度です。

## Micro graph

各macro層ノードの6撮影区画について、まだmicroノードがなく、最近傍mesoノードまで
0.5 m以内で、Open-VINSの有効追跡特徴点が30点以上あるキーフレームの三次元位置と
撮影姿勢をmicro層ノードとして1個だけ記録します。条件を満たさないキーフレームが
登録されてもmicro区画は未登録のままとし、後続キーフレームを引き続き評価します。
`parent_id`は所属macro層ノードIDです。

記録時には撮影方向の水平±30度の画角内に存在する全mesoノード数を距離に関係なく計算し、
`visible_meso_node_count`へ格納します。Open-VINS有効追跡特徴点数は
`observation_count`へ格納します。これらの条件と計数範囲は`main.cpp`冒頭の
`micro_*`変数で調整できます。`/gng_mapper/micro_graph`からlatched配信します。
現時点のmicro層は撮影済み視点の記録であり、microノード間のエッジは生成しません。
記録した位置・姿勢は`/gng_mapper/micro_graph_nodes_marker`から、カメラ光軸方向を
示すピンク色の小さな矢印としてlatched配信します。

`/gng_mapper/macro_graph`はmacro層ノードとエッジを配信します。mesoグラフのエッジを
直接・間接にたどって到達可能な同一連結成分内に所属mesoノードを持つmacro同士は、
全組み合わせを相互にエッジ接続します。macro間距離だけに基づく接続は行いません。

## Map persistence between flights

`gng_mapper`は、全macroノードの6撮影区画がそれぞれ必要枚数を満たした時点と、
Ctrl+Cなどでノードが正常終了する時点に、再学習可能な地図状態を次へ保存します。

`/home/kazuki/kalibr_ws/gng_topological_map_state.txt`

一時ファイルへ完全に書き込んでから置換するため、保存途中のファイルを次回起動で
読み込む危険を抑えています。次回起動時はファイルが存在すれば自動的に復元し、保存済み
meso/macroグラフをlatched topicとして配信した後、新しい自由空間入力で学習を継続します。
保存対象はmesoノードの永続ID・位置・誤差・観測回数・エッジ、エッジ障害物状態、
macroノードのID・位置・mesoアンカー・エッジ・meso所属関係、およびmicroノードの
ID・親macro ID・撮影区画・位置姿勢です。

キーフレーム姿勢、macroごとのキーフレーム枚数、6撮影区画の枚数、現在目標、計画経路は
保存しません。ロード時はこれらを空または0に初期化し、二回目の飛行を新しい探索観測として
開始します。自動ロード・終了時保存・完了時保存と保存先は`main.cpp`冒頭の
`load_map_on_startup_`、`save_map_on_shutdown_`、`save_map_on_completion_`、
`map_state_file_`で変更できます。

### Meso GNG parameters

| Parameter | Default |
|---|---:|
| Maximum nodes | `meso_max_nodes=300` |
| Node insertion period | `meso_node_insertion_period=10` |
| Training iterations/frame | `meso_training_iterations_per_frame=300` |
| Winner learning rate | `meso_winner_learning_rate=0.005` |
| Neighbour learning rate | `meso_neighbour_learning_rate=0.0005` |
| Minimum node distance | `meso_min_node_distance=0.40 m` |

`meso_max_nodes_`の初期値は300です。有効mesoノード数が現在上限の90%を超えると、
GNGのノード格納領域とエッジ行列を保持内容ごと動的に拡張し、現在上限へ100を加えます。
閾値と増分は`meso_node_limit_expansion_ratio_=0.90`、
`meso_node_limit_increment_=100`で変更できます。

### メソ層ノードの安定化と即時追加

メソ層ノードは勝者になった回数を`observation_count`として保持し、
`GraphNode.observation_count`にも出力します。既定では20回未満を初期ノード、
20回以上を安定ノード、100回以上を十分観測済みノードとして扱います。

| パラメータ | 既定値 | 内容 |
|---|---:|---|
| `meso_stable_observation_count` | 20 | 安定ノードへ移行する観測回数 |
| `meso_fixed_observation_count` | 100 | ほぼ固定へ移行する観測回数 |
| `meso_stable_learning_scale` | 0.5 | 安定後の学習率倍率 |
| `meso_fixed_learning_scale` | 0.05 | 十分観測後の学習率倍率 |
| `exploration_goal_update_timeout` | 120 s | 到達しない場合に目標メソ層ノードを更新する時間 |
自由空間点のランダム選択回数が20回に達すると、累積誤差が最大のノードと、その隣接ノードのうち
累積誤差が最大のノードを選び、必要距離以上離れていれば中点へ新規ノードを
挿入します。元のエッジは、新規ノードを経由する2本のエッジへ置き換えます。

各`loop_feats`では、安全確認済み自由空間点の集合から復元抽出で200回ランダムに
1点ずつ選びます。選択点が最近傍ノードから
`meso_distant_sample_insert_distance=0.60 m`以上離れていれば、その位置へノードを
即時追加して最近傍ノードと接続し、その反復では標準GNG更新を行いません。距離が
0.60 m未満、または最大ノード数に達して即時追加できない場合だけ、同じ選択点で
第一・第二勝者を使う標準GNG更新を行います。即時挿入か標準更新かにかかわらず、
自由空間点を1回選ぶたびに標準追加周期のカウントを進めます。

メソ層GNGの学習後、ノード間の三次元距離が
`meso_node_merge_distance=0.3 m`以内になったノード対は、距離が近い組み合わせ
から順に統合します。2ノードの重心に新しい永続IDのメソ層ノードを生成し、
統合前ノードを削除します。
統合前ノードが外部ノードへ持っていた接続は新規ノードへ付け替え、誤差は平均、
観測回数は合計して引き継ぎます。

探索目標として選択されているメソ層ノードは、到達または目標更新まで学習率を0として
位置を固定します。第一勝者・近傍ノードのどちらになっても重みを更新せず、近接統合と
孤立ノード削除の対象からも除外します。次の目標IDが選ばれると凍結対象を切り替えます。
`/gng_astar_controller/request_new_meso_goal`で現在の目標IDを受信した場合も、
次のグラフ更新時に現在目標以外のメソ層ノードを選び直します。

すべてのメソ層エッジについて、各`loop_feats`処理時に、最新の`points_slam`から深度
検査に合格したSLAM三次元特徴点と線分との最近傍距離を評価します。
`new_edge_obstacle_clearance=0.5 m`以内で障害物を1回検出したエッジを
GNG内部から直ちに削除します。
一度削除したエッジの状態は保持し、GNGが同じエッジを再生成しても、連続して
`meso_edge_clear_confirmation_limit=5`回安全と確認されるまでは再接続を許可しません。
これにより、一時的な特徴点ノイズによる切断と再接続の点滅を抑えます。

0.3 m以内への近接は10回連続で確認してから統合します。加えて、各連結成分を
グラフ更新ごとに調べ、構成ノード数が現在の全有効mesoノード数の5%未満である
小規模クラスタを削除します。5%ちょうどのクラスタは削除しません。
ただし、Controllerが`planned_meso_path_ids`で通知している現在の経路ノードを
含むクラスタは削除しません。また、同ID列で連続するノード間の経路エッジは、
経路が更新または解除されるまで障害物判定による削除対象から除外します。

メソ層GNG内部エッジをそのままPublishします。内部ノード添字はPublish時に
永続IDへ変換します。

現在位置の最近傍mesoノードからエッジで到達できるノード数が、全mesoノード数の
10%未満になった場合、通常の目標追従を一時停止するため、
`/gng_mapper/connectivity_recovery_direction`をPublishします。方向には、自由空間学習と
同じ0.5 m障害物クリアランスを通過したレイのうち、カメラ正面との角度が最小のものを
使用します。条件が解消した場合はゼロベクトルをPublishします。

各キーフレームは撮影位置に最も近いメソ層ノードを介して、そのメソ層ノードが属する
マクロ層ノードへ1対1で割り当てます。

### RViz visualization

- `/gng_mapper/meso_graph_nodes_marker`: メソ層ノード（青色の球）
- `/gng_mapper/meso_graph_edges_marker`: メソ層エッジ（緑色の線）
- `/gng_mapper/micro_graph_nodes_marker`: micro層撮影候補（ピンク色の矢印）
- `/gng_mapper/macro_graph_nodes_marker`: マクロ層ノード（オレンジ色の球）
- `/gng_mapper/macro_graph_edges_marker`: マクロ層エッジ（白色の線）
- `/gng_mapper/macro_keyframe_count_markers`: マクロ層ごとの撮影済み60度区画数（`撮影済み数/6`、オレンジ色の文字）
- `/gng_mapper/meso_goal_marker`: 選択された目標メソ層ノード（赤色の球）
- `/gng_mapper/keyframe_pose_markers`: キーフレーム位置姿勢（黄色の三角形）
- `/gng_mapper/camera_edge_image`: Cannyエッジ画像（エッジ白・背景黒、`mono8`）

```bash
rosrun gng_mapper gng_mapper_node
```

RVizのFixed Frameを`global`に設定し、各トピックをMarker表示として追加します。
グラフ更新中は、micro（未実装のため常に0）、meso、macroの各ノード数を
`graph_node_count_log_period_=1.0秒`ごとにROS INFOとしてコンソール表示します。
キーフレーム三角形はカメラ光学座標系のローカルXZ平面に配置され、先端が
視線方向であるローカルZ正方向を示します。そのため水平なカメラ姿勢では、
上方から三角形として確認できます。大きさは
`keyframe_marker_length=0.5 m`と`keyframe_marker_width=0.35 m`で調整できます。

最初のキーフレームは、Open-VINSの`odomimu`と`loop_extrinsic`を受信した後、
最初に到着したカメラ画像です。両入力が揃う前の
画像は保留・遡及登録せず破棄します。

2枚目以降のキーフレーム判定では、Lucas-Kanadeオプティカルフローが追跡成功と
した点のうち、画像内にあり、かつ追跡誤差が
`keyframe_max_tracking_error`以下の点だけを共通特徴点として数えます。次の条件を
満たすと新しいキーフレームを保存します。

- 追跡率が`keyframe_tracking_ratio_threshold_=0.90`未満

`keyframe_max_tracking_error_`の既定値は`15.0`です。小さくすると追跡成功判定が
厳しくなります。並進距離、回転量、経過時間による登録条件は使用しません。
