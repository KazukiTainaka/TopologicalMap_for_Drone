#include <ros/ros.h>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <gng_mapper/ExplorationGoal.h>
#include <gng_mapper/HierarchicalMapState.h>
#include <gng_mapper/TopologicalGraph.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Int64.h>
#include <std_msgs/Int64MultiArray.h>
#include <tf2/utils.h>
#include <visualization_msgs/Marker.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cerrno>
#include <fstream>
#include <iomanip>
#include <limits>
#include <queue>
#include <string>
#include <sys/stat.h>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// Mode selection is intentionally kept as a source-code setting instead of a
// ROS parameter. Edit these two values and rebuild this package to switch
// modes.
namespace controller_mode_config {
constexpr const char kMesoPathPlanningMode[] = "local_step";  // メソ層経路計画方式（astar / gentle_turn / local_step）
constexpr const char kVelocityControlMode[] = "rotate_and_go";  // 速度制御方式（PID_tracker / rotate_and_go）
constexpr bool kAltitudeSway = false;  // 高度揺動を有効化するか
constexpr double kAltitudeSwaySwitchPeriodSec = 3.0;  // 上下切替周期[s]
constexpr double kAltitudeSwaySpeed = 0.1;  // linear.zへ加える上下速度[m/s]
constexpr bool kKinematicModelCompare = false;  // 指令値と実運動の比較による停滞復旧を有効化するか
constexpr bool kGoHomeWhenStopped = true;  // 全ゼロ指令継続時にglobal原点へ帰還するか
constexpr double kGoHomeStoppedDurationSec = 10.0;  // 帰還を開始する全ゼロ継続時間[s]
constexpr bool kLogDecision = true;  // 意思決定をgng_logへ保存するか
}

class GngAStarController {
public:
  GngAStarController() {
    max_linear_speed_ = std::max(0.0, std::min(max_linear_speed_, 0.5));
    max_yaw_rate_ = std::max(0.0, std::min(max_yaw_rate_, 0.5));
    max_lateral_speed_ = std::max(0.0, std::min(max_lateral_speed_, 0.01));
    if(meso_path_planning_mode_!="astar" &&
       meso_path_planning_mode_!="gentle_turn" &&
       meso_path_planning_mode_!="local_step"){
      ROS_WARN_STREAM("meso_path_planning_mode must be 'astar', "
                      "'gentle_turn', or 'local_step'; using 'astar'");
      meso_path_planning_mode_="astar";
    }
    if(velocity_control_mode_!="PID_tracker" &&
       velocity_control_mode_!="rotate_and_go"){
      ROS_WARN_STREAM("velocity_control_mode must be 'PID_tracker' or "
                      "'rotate_and_go'; using 'rotate_and_go'");
      velocity_control_mode_="rotate_and_go";
    }
    node_started_at_=ros::Time::now();
    logDecision(std::string("startup: path_mode=")+meso_path_planning_mode_+
        ", velocity_mode="+velocity_control_mode_+
        ", altitude_sway="+(controller_mode_config::kAltitudeSway?"true":"false")+
        ", kinematic_model_compare="+
        (controller_mode_config::kKinematicModelCompare?"true":"false")+
        ", go_home_when_stopped="+
        (controller_mode_config::kGoHomeWhenStopped?"true":"false"));

    map_state_sub_ = nh_.subscribe("/gng_mapper/hierarchical_map_state", 1,
        &GngAStarController::mapStateCallback, this);
    micro_sub_ = nh_.subscribe("/gng_mapper/micro_graph", 1,
        &GngAStarController::microCallback, this);
    odom_sub_ = nh_.subscribe("/run_subscribe_msckf/odomimu", 10,
        &GngAStarController::odomCallback, this);
    camera_pose_sub_ = nh_.subscribe("/gng_mapper/current_camera_pose", 10,
        &GngAStarController::cameraPoseCallback, this);
    connectivity_recovery_direction_sub_ = nh_.subscribe(
        "/gng_mapper/connectivity_recovery_direction", 1,
        &GngAStarController::connectivityRecoveryDirectionCallback, this);
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
    path_marker_pub_ = nh_.advertise<visualization_msgs::Marker>(
        "/gng_astar_controller/planned_path_marker", 1, true);
    reference_path_marker_pub_ = nh_.advertise<visualization_msgs::Marker>(
        "/gng_astar_controller/reference_path_marker", 1, true);
    meso_goal_reached_pub_ = nh_.advertise<std_msgs::Int64>(
        "/gng_astar_controller/reached_meso_goal", 1);
    new_meso_goal_request_pub_ = nh_.advertise<std_msgs::Int64>(
        "/gng_astar_controller/request_new_meso_goal", 1);
    meso_path_ids_pub_ = nh_.advertise<std_msgs::Int64MultiArray>(
        "/gng_astar_controller/planned_meso_path_ids", 1, true);
    meso_path_ids_pub_.publish(std_msgs::Int64MultiArray());

    replan_timer_ = nh_.createTimer(
        ros::Duration(1.0 / std::max(replan_rate_, 0.1)),
        &GngAStarController::replan, this);
    command_update_timer_ = nh_.createTimer(
        ros::Duration(1.0 / std::max(cmd_vel_update_rate_, 1.0)),
        &GngAStarController::control, this);
    cmd_vel_publish_timer_ = nh_.createTimer(
        ros::Duration(1.0 / std::max(cmd_vel_publish_rate_, 1.0)),
        &GngAStarController::publishStoredCommand, this);
    kinematic_compare_timer_ = nh_.createTimer(
        ros::Duration(1.0),
        &GngAStarController::compareKinematicModel, this);
  }

  ~GngAStarController() {
    meso_path_ids_pub_.publish(std_msgs::Int64MultiArray());
    publishCommand(geometry_msgs::Twist(),true);
  }

private:
  void logDecision(const std::string& message) const {
    if(!controller_mode_config::kLogDecision) return;
    const std::string directory="/home/kazuki/kalibr_ws/gng_log";
    if(::mkdir(directory.c_str(),0755)!=0 && errno!=EEXIST) return;
    std::ofstream output(decision_log_file_.c_str(),std::ios::app);
    if(!output) return;
    output << std::fixed << std::setprecision(6)
           << ros::Time::now().toSec()
           << " [gng_astar_controller] " << message << '\n';
  }

  struct QueueEntry {
    double estimate;  // A*の推定総コスト
    int64_t id;  // 対象ノードID
    bool operator<(const QueueEntry& other) const { return estimate > other.estimate; }
  };

  ros::NodeHandle nh_;  // ROS通信ハンドル
  ros::Subscriber map_state_sub_;  // メソ層グラフ・探索目標の同期状態購読
  ros::Subscriber micro_sub_;  // マイクロ層グラフの購読
  ros::Subscriber odom_sub_;  // Open-VINS odometryの購読
  ros::Subscriber camera_pose_sub_;  // 現在カメラ姿勢の購読
  ros::Subscriber connectivity_recovery_direction_sub_;  // 低連結時の安全レイ方向購読
  ros::Publisher cmd_vel_pub_;  // 飛行速度指令の配信
  ros::Publisher path_marker_pub_;  // RViz用計画経路の配信
  ros::Publisher reference_path_marker_pub_;  // RViz用gentle_turn基準経路の配信
  ros::Publisher meso_goal_reached_pub_;  // メソ層目標到達通知の配信
  ros::Publisher new_meso_goal_request_pub_;  // メソ層目標再選択要求の配信
  ros::Publisher meso_path_ids_pub_;  // 採用したメソ層経路ID列の配信
  ros::Timer replan_timer_;  // 経路計画監視タイマー
  ros::Timer command_update_timer_;  // 速度指令再計算タイマー
  ros::Timer cmd_vel_publish_timer_;  // 速度指令配信タイマー
  ros::Timer kinematic_compare_timer_;  // 指令値と実運動の1秒比較タイマー
  gng_mapper::TopologicalGraph meso_graph_;  // 最新のメソ層グラフ
  gng_mapper::TopologicalGraph micro_graph_;  // 最新のマイクロ層グラフ
  gng_mapper::ExplorationGoal goal_;  // 最新の探索目標
  uint64_t latest_map_state_revision_ = 0;  // 最新同期状態の更新番号
  geometry_msgs::PoseStamped camera_pose_;  // 制御に使う現在カメラ姿勢
  bool have_meso_ = false;  // メソ層グラフを受信済みか
  bool have_goal_ = false;  // 探索目標を受信済みか
  bool have_odom_ = false;  // odometryを受信済みか
  bool have_camera_pose_ = false;  // 現在カメラ姿勢を受信済みか
  bool odometry_timed_out_ = false;  // odometry途絶中か
  bool connectivity_recovery_active_ = false;  // 低連結時の前後往復動作中か
  geometry_msgs::Vector3 connectivity_recovery_direction_;  // 世界座標系の安全レイ単位方向
  ros::Time connectivity_recovery_started_at_;  // 現在の往復動作開始時刻
  ros::Time waiting_rotation_started_at_;  // 経路待機の間欠旋回開始時刻
  ros::Time kinematic_recovery_started_at_;  // 停滞復旧の間欠旋回開始時刻
  ros::Time in_place_rotation_started_at_;  // 共通その場旋回周期の開始時刻
  ros::Time meso_received_at_;  // メソ層グラフの最終受信時刻
  ros::Time goal_received_at_;  // 探索目標の最終受信時刻
  ros::Time odom_received_at_;  // odometryの最終受信時刻
  ros::Time camera_pose_received_at_;  // カメラ姿勢の最終受信時刻
  ros::Time path_planning_wait_started_at_;  // 経路未生成状態の開始時刻
  geometry_msgs::Twist kinematic_last_output_command_;  // 理想運動積分中の最終出力指令
  ros::Time kinematic_last_command_time_;  // 理想運動を最後に積分した時刻
  double kinematic_ideal_translation_=0.0;  // 現比較区間の理想並進距離[m]
  double kinematic_ideal_yaw_change_=0.0;  // 現比較区間の理想yaw変化量[rad]
  geometry_msgs::Pose kinematic_previous_pose_;  // 1秒前の実カメラ姿勢
  bool kinematic_previous_pose_valid_=false;  // 比較開始姿勢を保持済みか
  int kinematic_underperformance_count_=0;  // 25%以下が連続した秒数
  bool kinematic_recovery_active_=false;  // 停滞検出後のその場旋回中か
  ros::Time zero_command_started_at_;  // 全成分ゼロ指令が始まった時刻
  std::string decision_log_file_ =
      "/home/kazuki/kalibr_ws/gng_log/gng_astar_controller_decisions.txt";  // 意思決定ログ
  std::string last_zero_decision_reason_;  // 連続する同一ゼロ指令理由の重複防止
  bool go_home_active_=false;  // global原点への帰還中か
  bool go_home_completed_=false;  // global原点への帰還を完了したか
  struct ApproachProgress {
    geometry_msgs::Point target;  // 誤差を監視している位置目標
    double previous_error=0.0;  // 直前制御時刻の三次元位置誤差[m]
    bool valid=false;  // 直前誤差を保持しているか
  };
  ApproachProgress rotate_waypoint_progress_;  // rotate_and_goのウェイポイント接近状態
  ApproachProgress pid_waypoint_progress_;  // PIDの中間ウェイポイント接近状態
  ApproachProgress final_goal_progress_;  // 最終・局所目標への接近状態
  std::vector<gng_mapper::GraphNode> path_;  // 採用したグラフノード列
  std::vector<geometry_msgs::Pose> smoothed_path_;  // 補間・平滑化後の追従経路
  std::vector<geometry_msgs::Pose> previous_smoothed_path_;  // 直前に追従していた退避用経路
  std::vector<geometry_msgs::Point> reference_path_;  // gentle_turnの単一円弧基準経路
  std::vector<int64_t> target_micro_sequence_;  // 巡回予定のマイクロ層ノードID列
  std::size_t target_micro_index_ = 0;  // 現在のマイクロ層巡回番号
  int64_t mission_meso_goal_id_ = -1;  // 現在飛行中のメソ層目標ID
  bool travelling_to_meso_goal_ = false;  // メソ層目標へ移動中か
  bool local_step_final_subgoal_ = false;  // local_stepの現在区間が最終目標へ到達するか
  bool local_step_direct_final_path_active_ = false;  // 最終目標までのA*経路を固定追従中か
  bool local_step_search_rotation_ = false;  // local_step候補探索のため目標方向へ旋回中か
  bool intermediate_goal_yaw_completed_ = false;  // 最終位置で画角内ノード最少方向を経由済みか
  int64_t local_step_planning_start_id_ = -1;  // 現在のlocal_step経路を計画した最近傍メソ層ノードID
  std::unordered_set<int64_t> selected_local_subgoal_ids_;  // 現最終目標で選択済みの局所サブゴールID
  int64_t last_notified_meso_goal_id_ = -1;  // 最後に到達通知したメソ層ID
  int64_t unavailable_goal_notification_id_ = -1;  // 消失通知済みのメソ層目標ID
  std::size_t waypoint_ = 0;  // 現在追従中の平滑化ウェイポイント番号
  enum class RotateAndGoPhase {
    ROTATE_TO_TARGET, GO_TO_TARGET, ROTATE_TO_NEXT,
    ROTATE_TO_INTERMEDIATE_YAW, ROTATE_TO_FINAL_YAW
  };
  RotateAndGoPhase rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;  // rotate_and_goの現在フェーズ
  std::size_t rotate_and_go_target_index_=0;  // rotate_and_goの現在目標番号
  double rotate_and_go_travel_yaw_=0.0;  // rotate_and_go区間の進行yaw
  enum class NavigationState {
    WAITING_FOR_PLAN, FOLLOWING, REPLAN_STOP, CAPTURE_STOP
  };
  NavigationState navigation_state_ = NavigationState::WAITING_FOR_PLAN;  // 現在の航法状態
  ros::Time state_started_at_;  // 現在状態へ遷移した時刻
  // Direct source-code settings (not ROS parameters).
  double max_linear_speed_ = 0.3;  // 並進速度上限[m/s]
  double max_yaw_rate_ = 0.1;  // yaw角速度上限[rad/s]
  double max_lateral_speed_ = 0.01;  // 機体横方向速度上限[m/s]
  double linear_pid_kp_=0.5;  // 前進PIDのPゲイン
  double linear_pid_ki_=0.0;  // 前進PIDのIゲイン
  double linear_pid_kd_=0.2;  // 前進PIDのDゲイン
  double vertical_pid_kp_=0.5;  // 高度PIDのPゲイン
  double vertical_pid_ki_=0.0;  // 高度PIDのIゲイン
  double vertical_pid_kd_=0.2;  // 高度PIDのDゲイン
  double yaw_pid_kp_=0.5;  // yaw PIDのPゲイン
  double yaw_pid_ki_=0.0;  // yaw PIDのIゲイン
  double yaw_pid_kd_=0.0;  // yaw PIDのDゲイン
  double pid_integral_limit_=1.0;  // PID積分項の絶対値上限
  double yaw_cost_weight_=0.5;  // マイクロ層経路yaw差コスト係数
  double linear_command_filter_alpha_=0.25;  // 前進指令一次遅れ係数
  double filtered_linear_x_=0.0;  // 前回の平滑化済み前進指令
  bool filtered_linear_x_initialized_=false;  // 前進フィルタ初期化済みか
  double meso_min_forward_heading_scale_=0.15;  // 大yaw誤差時の最低前進倍率
  double yaw_command_deadband_ = 0.1;  // yaw指令の不感帯[rad]
  std::string velocity_control_mode_ = controller_mode_config::kVelocityControlMode;  // 速度制御モード
  double rotate_and_go_forward_speed_ = 0.3;  // rotate_and_go固定前進速度[m/s]
  double rotate_and_go_vertical_speed_ = 0.3;  // rotate_and_go固定昇降速度[m/s]
  double rotate_and_go_yaw_rate_ = 0.1;  // rotate_and_go固定旋回速度[rad/s]
  double rotate_and_go_slow_forward_speed_ = 0.05;  // yaw誤差15～30度時の前進速度[m/s]
  double rotate_and_go_medium_forward_speed_ = 0.15;  // yaw誤差5～15度時の前進速度[m/s]
  double rotate_and_go_medium_yaw_rate_ = 0.05;  // yaw誤差10～30度時の旋回速度[rad/s]
  double rotate_and_go_fine_yaw_rate_ = 0.02;  // yaw誤差3～10度時の旋回速度[rad/s]
  double rotate_and_go_final_position_speed_ = 0.05;  // 最終姿勢フェーズの位置微調整速度[m/s]
  double rotate_and_go_final_vertical_speed_ = 0.05;  // 最終姿勢フェーズの高度微調整速度[m/s]
  double rotate_and_go_forward_stop_yaw_ = 0.523598775598;  // 前進を止めるyaw誤差30度[rad]
  double rotate_and_go_slow_forward_yaw_ = 0.261799387799;  // 低速前進境界15度[rad]
  double rotate_and_go_full_forward_yaw_ = 0.087266462600;  // 最大前進境界5度[rad]
  double rotate_and_go_full_yaw_rate_error_ = 0.523598775598;  // 最大旋回境界30度[rad]
  double rotate_and_go_medium_yaw_rate_error_ = 0.174532925199;  // 中旋回境界10度[rad]
  double rotate_and_go_yaw_stop_error_ = 0.3490658503988659;  // 旋回停止・最終yaw許容20度[rad]
  double rotate_and_go_blend_start_yaw_ = 0.523598775598;  // BLEND開始境界30度[rad]
  double rotate_and_go_rotate_return_yaw_ = 0.523598775598;  // ROTATE復帰境界30度[rad]
  double path_interpolation_resolution_ = 0.10;  // 経路補間間隔[m]
  int path_smoothing_iterations_ = 2;  // 経路平滑化反復回数
  double path_smoothing_weight_ = 0.25;  // 経路平滑化重み
  double path_tracking_lookahead_distance_ = 0.5;  // PID追従先読み距離[m]
  double path_lateral_error_tolerance_ = 0.3;  // 許容経路横偏差[m]
  double path_lateral_error_log_period_ = 0.2;  // 横偏差ログ周期[s]
  std::string meso_path_planning_mode_ = controller_mode_config::kMesoPathPlanningMode;  // メソ層経路計画モード
  double gentle_turn_radius_ = 0.6;  // gentle_turn基準円弧の最小半径[m]
  double gentle_turn_min_goal_distance_ = 2.0;  // gentle_turn適用開始距離[m]
  double gentle_turn_max_length_ratio_ = 2.0;  // 基準経路に対するメソ層エッジ列の最大長さ倍率
  double gentle_turn_reference_resolution_ = 0.1;  // 基準円弧の生成間隔[m]
  int gentle_turn_smoothing_iterations_ = 2;  // gentle_turn経路平滑化回数
  double local_step_forward_half_angle_ = 0.7853981633974483;  // local_step候補の前方半角45度[rad]
  double local_step_max_node_distance_ = 3.0;  // local_step候補の最大距離（以下）[m]
  double local_step_direct_goal_distance_ = 3.0;  // 最終目標へ直接A*を行う距離閾値[m]
  double local_step_direct_goal_half_angle_ = 1.570796326795;  // 直接A*を許可する前方半角[rad]
  double local_step_search_yaw_rate_ = 0.1;  // 候補なし時の目標方向旋回速度[rad/s]
  double waypoint_tolerance_ = 0.75;  // メソ層・中間ノードの位置到達許容値[m]
  double waypoint_tolerance_sub_ = 0.4;  // local_stepサブゴールの位置到達許容値[m]
  double goal_yaw_tolerance_ = 0.3;  // マイクロ層撮影姿勢のyaw到達許容値[rad]
  double replan_rate_=5.0;  // 経路計画状態の監視周波数[Hz]
  double cmd_vel_publish_rate_=20.0;  // 速度指令の配信周波数[Hz]
  double cmd_vel_update_rate_=5.0;  // 速度指令再計算周波数[Hz]
  double odometry_timeout_ = 5.0;  // odometry途絶判定時間[s]
  double meso_graph_timeout_ = 5.0;  // メソ層グラフ鮮度判定時間[s]
  double camera_pose_timeout_ = 1.0;  // カメラ姿勢timeout[s]
  double exploration_goal_timeout_ = 5.0;  // 探索目標timeout[s]
  double navigation_time_limit_ = 120.0;  // 一目標への航法制限時間[s]
  double replan_stop_duration_ = 1.0;  // 再計画前の停止時間[s]
  double capture_stop_duration_ = 1.0;  // 撮影静止時間[s]
  double path_planning_timeout_=10.0;  // 経路未生成時の目標再選択要求時間[s]
  double waiting_yaw_rate_=0.1;  // 経路待機中の旋回角速度[rad/s]
  double waiting_backtrack_speed_=0.1;  // 経路待機中に直前経路を戻る速度[m/s]
  double waiting_backtrack_lookback_=0.5;  // 直前経路上の後退目標距離[m]
  double waiting_backtrack_yaw_tolerance_=0.7853981633974483;  // 後退を許可する姿勢誤差45度[rad]
  double connectivity_recovery_speed_=0.1;  // 低連結時の前後速度[m/s]
  double connectivity_recovery_switch_period_=3.0;  // 前進・後退の切替周期（往復6秒）[s]
  double connectivity_recovery_yaw_tolerance_=0.261799387799;  // 安全レイへ並進開始するyaw誤差[rad]
  double connectivity_recovery_yaw_rate_=0.1;  // 安全レイへ向く旋回速度[rad/s]
  double kinematic_compare_actual_ratio_=0.25;  // 停滞とみなす実変化/理想変化比
  int kinematic_compare_required_seconds_=10;  // 復旧旋回までの連続停滞秒数
  double kinematic_compare_min_translation_=0.02;  // 比較対象とする最低理想並進距離[m]
  double kinematic_compare_min_yaw_change_=0.02;  // 比較対象とする最低理想yaw変化量[rad]
  double kinematic_recovery_yaw_rate_=0.3;  // 停滞復旧時のその場旋回速度[rad/s]
  double intermittent_rotation_on_duration_=2.0;  // 復旧・待機時に旋回する時間[s]
  double intermittent_rotation_stop_duration_=3.0;  // 復旧・待機時に静止する時間[s]
  double cmd_vel_log_period_ = 0.2;  // 速度指令ログ間隔[s]
  double exploration_start_delay_=30.0;  // 探索開始までの待機時間[s]
  double startup_vertical_switch_period_=3.0;  // 起動待機中の上下切替周期[s]
  double startup_vertical_speed_=0.1;  // 起動待機中の上下速度[m/s]
  ros::Time node_started_at_;  // Controller起動時刻
  struct PIDState {
    double integral=0.0;  // PID積分値
    double previous_error=0.0;  // PID前回偏差
    bool initialized=false;  // PID前回値が有効か
  };
  PIDState linear_pid_;  // 前進PID状態
  PIDState vertical_pid_;  // 高度PID状態
  PIDState yaw_pid_;  // yaw PID状態
  ros::Time last_control_time_;  // 最終速度再計算時刻
  geometry_msgs::Twist latest_command_;  // 20Hz再配信する最新速度指令

  static double distance3D(const geometry_msgs::Point& a, const geometry_msgs::Point& b) {
    return std::sqrt((a.x-b.x)*(a.x-b.x)+(a.y-b.y)*(a.y-b.y)+(a.z-b.z)*(a.z-b.z));
  }

  struct PathTrackingResult {
    geometry_msgs::Pose lookahead_pose;  // 経路上の先読み姿勢
    double signed_lateral_error = 0.0;  // 符号付き横偏差[m]
    double lateral_error = 0.0;  // 横偏差絶対値[m]
    std::size_t next_waypoint = 0;  // 次の経路点番号
  };

  bool pathTrackingResult(const geometry_msgs::Point& current,
                          PathTrackingResult& result) const {
    if(smoothed_path_.size()<2) return false;
    const std::size_t first_segment=waypoint_>0?waypoint_-1:0;
    if(first_segment+1>=smoothed_path_.size()) return false;

    double best_squared=std::numeric_limits<double>::infinity();
    std::size_t best_segment=first_segment;
    geometry_msgs::Point closest;
    for(std::size_t i=first_segment;i+1<smoothed_path_.size();++i){
      const auto& a=smoothed_path_[i].position;
      const auto& b=smoothed_path_[i+1].position;
      const double dx=b.x-a.x;
      const double dy=b.y-a.y;
      const double length_squared=dx*dx+dy*dy;
      if(length_squared<1.0e-12) continue;
      const double t=std::max(0.0,std::min(1.0,
          ((current.x-a.x)*dx+(current.y-a.y)*dy)/length_squared));
      geometry_msgs::Point projected;
      projected.x=a.x+t*dx;
      projected.y=a.y+t*dy;
      projected.z=a.z+t*(b.z-a.z);
      const double ex=current.x-projected.x;
      const double ey=current.y-projected.y;
      const double squared=ex*ex+ey*ey;
      if(squared<best_squared){
        best_squared=squared;
        best_segment=i;
        closest=projected;
      }
    }
    if(!std::isfinite(best_squared)) return false;

    const auto& segment_start=smoothed_path_[best_segment].position;
    const auto& segment_end=smoothed_path_[best_segment+1].position;
    const double segment_dx=segment_end.x-segment_start.x;
    const double segment_dy=segment_end.y-segment_start.y;
    const double segment_length=std::hypot(segment_dx,segment_dy);
    result.lateral_error=std::sqrt(best_squared);
    result.signed_lateral_error=segment_length>1.0e-9
        ?(segment_dx*(current.y-closest.y)-
          segment_dy*(current.x-closest.x))/segment_length:0.0;
    result.next_waypoint=best_segment+1;

    double remaining=std::max(0.0,path_tracking_lookahead_distance_);
    geometry_msgs::Point from=closest;
    for(std::size_t i=best_segment;i+1<smoothed_path_.size();++i){
      const auto& to=smoothed_path_[i+1].position;
      const double length=distance3D(from,to);
      if(length>=remaining && length>1.0e-9){
        const double t=remaining/length;
        result.lookahead_pose.position.x=from.x+t*(to.x-from.x);
        result.lookahead_pose.position.y=from.y+t*(to.y-from.y);
        result.lookahead_pose.position.z=from.z+t*(to.z-from.z);
        const double dx=to.x-from.x;
        const double dy=to.y-from.y;
        result.lookahead_pose.orientation=std::hypot(dx,dy)>1.0e-9
            ?quaternionFromYaw(std::atan2(dy,dx))
            :smoothed_path_[i+1].orientation;
        return true;
      }
      remaining-=length;
      from=to;
    }
    result.lookahead_pose=smoothed_path_.back();
    return true;
  }
  static double yawOf(const geometry_msgs::Quaternion& q) { return tf2::getYaw(q); }
  static double normalizeAngle(double a) {
    constexpr double pi=3.14159265358979323846;
    while(a>pi) a-=2*pi;
    while(a<-pi) a+=2*pi;
    return a;
  }
  static double yawDifference(double a,double b){ return std::abs(normalizeAngle(a-b)); }
  static double cameraForwardYaw(const geometry_msgs::Quaternion& q){
    // Camera optical coordinates use local +Z as the viewing direction.
    const double forward_x=2.0*(q.x*q.z+q.w*q.y);
    const double forward_y=2.0*(q.y*q.z-q.w*q.x);
    return std::atan2(forward_y,forward_x);
  }
  static geometry_msgs::Quaternion quaternionFromYaw(double yaw){
    geometry_msgs::Quaternion q;
    q.z=std::sin(0.5*yaw);
    q.w=std::cos(0.5*yaw);
    return q;
  }

  void microCallback(const gng_mapper::TopologicalGraph::ConstPtr& msg){
    micro_graph_=*msg;
  }
  void notifyUnavailableMesoGoal(int64_t goal_id){
    if(goal_id<0 || unavailable_goal_notification_id_==goal_id) return;
    std_msgs::Int64 notification;
    notification.data=goal_id;
    meso_goal_reached_pub_.publish(notification);
    unavailable_goal_notification_id_=goal_id;
    ROS_WARN_STREAM("target meso node " << goal_id
        << " is absent from the synchronized meso graph; publishing the "
           "existing reached_meso_goal notification to request a replacement");
    logDecision("goal rejected: meso_id="+std::to_string(goal_id)+
        "; reason=target absent from synchronized meso graph; "
        "published reached_meso_goal as replacement request");
  }
  void mapStateCallback(
      const gng_mapper::HierarchicalMapState::ConstPtr& msg){
    const ros::Time received_at=ros::Time::now();
    meso_graph_=msg->meso_graph;
    have_meso_=true;
    meso_received_at_=received_at;
    latest_map_state_revision_=msg->revision;

    if(!msg->has_exploration_goal){
      if(have_goal_) logDecision("goal cleared: synchronized state has no goal");
      have_goal_=false;
      goal_received_at_=received_at;
      return;
    }

    const auto& synchronized_goal=msg->exploration_goal;
    const bool changed=!have_goal_ ||
        synchronized_goal.meso_node_id!=goal_.meso_node_id ||
        synchronized_goal.has_intermediate_yaw!=goal_.has_intermediate_yaw ||
        (synchronized_goal.has_intermediate_yaw &&
         std::abs(normalizeAngle(synchronized_goal.intermediate_yaw-
             goal_.intermediate_yaw))>1.0e-6);
    if(changed){
      path_planning_wait_started_at_=ros::Time();
      intermediate_goal_yaw_completed_=false;
      unavailable_goal_notification_id_=-1;
      logDecision("goal updated: meso_id="+
          std::to_string(synchronized_goal.meso_node_id));
    }
    goal_=synchronized_goal;
    have_goal_=true;
    goal_received_at_=received_at;

    const bool goal_exists=std::any_of(
        meso_graph_.nodes.begin(),meso_graph_.nodes.end(),
        [&](const gng_mapper::GraphNode& node){
          return node.id==goal_.meso_node_id;
        });
    if(!goal_exists) notifyUnavailableMesoGoal(goal_.meso_node_id);
  }
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg){
    (void)msg;
    if(odometry_timed_out_){
      odometry_timed_out_=false;
      // Wait for the mapper to publish a camera pose composed from this newly
      // recovered odometry before planning or controlling again.
      have_camera_pose_=false;
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      state_started_at_=ros::Time::now();
      ROS_WARN("odomimu reception recovered; waiting for a fresh camera pose "
               "and resuming path planning");
      logDecision("mode transition: ODOMETRY_TIMEOUT -> WAITING_FOR_PLAN; "
                  "reason=odomimu reception recovered");
    }
    have_odom_=true;
    odom_received_at_=ros::Time::now();
  }
  void cameraPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    camera_pose_=*msg;
    have_camera_pose_=true;
    camera_pose_received_at_=ros::Time::now();
  }
  void connectivityRecoveryDirectionCallback(
      const geometry_msgs::Vector3Stamped::ConstPtr& msg){
    const double norm=std::sqrt(
        msg->vector.x*msg->vector.x+
        msg->vector.y*msg->vector.y+
        msg->vector.z*msg->vector.z);
    const bool active=std::isfinite(norm) && norm>1.0e-6;
    if(active){
      connectivity_recovery_direction_.x=msg->vector.x/norm;
      connectivity_recovery_direction_.y=msg->vector.y/norm;
      connectivity_recovery_direction_.z=msg->vector.z/norm;
      if(!connectivity_recovery_active_){
        connectivity_recovery_started_at_=ros::Time::now();
        stopAndClearPath("entering connectivity recovery");
        navigation_state_=NavigationState::WAITING_FOR_PLAN;
        travelling_to_meso_goal_=false;
        logDecision("mode transition: connectivity_recovery started");
      }
    }else if(connectivity_recovery_active_){
      connectivity_recovery_direction_=geometry_msgs::Vector3();
      connectivity_recovery_started_at_=ros::Time();
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      path_planning_wait_started_at_=ros::Time();
      logDecision("mode transition: connectivity_recovery completed; "
                  "waiting for a new plan");
    }
    connectivity_recovery_active_=active;
  }

  bool inputsFresh(const ros::Time& now) const {
    if(!have_meso_||!have_goal_||!have_odom_||!have_camera_pose_) return false;
    // Only odomimu loss is currently a forced-stop condition. Graph, goal and
    // camera-pose elapsed-time checks intentionally remain disabled.
    if(odometry_timeout_>0.0 &&
       (now-odom_received_at_).toSec()>odometry_timeout_){
      return false;
    }
#if 0
    // Previous timeout monitoring. Restore this block to stop and clear the
    // path when odometry, camera pose, meso graph, or goal becomes stale.
    const auto fresh=[&now](const ros::Time& received,double timeout){
      return timeout<=0.0||(now-received).toSec()<=timeout;
    };
    return fresh(odom_received_at_,odometry_timeout_)&&
        fresh(camera_pose_received_at_,camera_pose_timeout_)&&
        fresh(meso_received_at_,meso_graph_timeout_)&&
        fresh(goal_received_at_,exploration_goal_timeout_);
#endif
    (void)now;
    return true;
  }

  bool odometryTimedOut(const ros::Time& now) const {
    if(odometry_timeout_<=0.0) return false;
    const ros::Time reference=have_odom_?odom_received_at_:node_started_at_;
    return !reference.isZero() &&
        (now-reference).toSec()>odometry_timeout_;
  }

  bool startupActive(const ros::Time& now) const {
    return exploration_start_delay_>0.0 &&
        (now-node_started_at_).toSec()<exploration_start_delay_;
  }

  bool positionReachedAfterConvergence(
      const geometry_msgs::Point& target,double error,
      ApproachProgress& progress,double tolerance){
    const bool same_target=progress.valid &&
        distance3D(progress.target,target)<=1.0e-6;
    if(!same_target){
      progress.target=target;
      progress.previous_error=error;
      progress.valid=true;
      // A newly assigned target has no previous-time error for comparison.
      // Observe it for one control period before declaring arrival.
      return false;
    }
    const bool decreasing=error+1.0e-4<progress.previous_error;
    progress.previous_error=error;
    return error<=std::max(0.0,tolerance) && !decreasing;
  }

  geometry_msgs::Twist applyIntermittentInPlaceRotation(
      const geometry_msgs::Twist& requested,const ros::Time& now){
    geometry_msgs::Twist output=requested;
    const bool translation_zero=
        std::abs(output.linear.x)<1.0e-9 &&
        std::abs(output.linear.y)<1.0e-9 &&
        std::abs(output.linear.z)<1.0e-9;
    const bool rotation_nonzero=
        std::abs(output.angular.x)>=1.0e-9 ||
        std::abs(output.angular.y)>=1.0e-9 ||
        std::abs(output.angular.z)>=1.0e-9;
    if(!translation_zero || !rotation_nonzero){
      if(!in_place_rotation_started_at_.isZero())
        logDecision("in-place rotation loop ended");
      in_place_rotation_started_at_=ros::Time();
      return output;
    }
    if(in_place_rotation_started_at_.isZero()){
      in_place_rotation_started_at_=now;
      logDecision("in-place rotation loop started: 2 s rotation / 3 s stop; "
          "angular_z="+std::to_string(output.angular.z));
    }
    const double rotate_duration=
        std::max(0.0,intermittent_rotation_on_duration_);
    const double stop_duration=
        std::max(0.0,intermittent_rotation_stop_duration_);
    const double period=rotate_duration+stop_duration;
    const double elapsed=std::max(
        0.0,(now-in_place_rotation_started_at_).toSec());
    if(period<=1.0e-9 ||
       std::fmod(elapsed,period)>=rotate_duration){
      output.angular.x=0.0;
      output.angular.y=0.0;
      output.angular.z=0.0;
    }
    return output;
  }

  void preserveCurrentPathAsPrevious(){
    if(smoothed_path_.size()>=2) previous_smoothed_path_=smoothed_path_;
  }

  bool waitingBacktrackCommand(geometry_msgs::Twist& command) const {
    if(previous_smoothed_path_.size()<2 ||
       !have_camera_pose_ || waiting_rotation_started_at_.isZero())
      return false;

    const geometry_msgs::Point& current=camera_pose_.pose.position;
    double closest_distance=std::numeric_limits<double>::infinity();
    double closest_arclength=0.0;
    double accumulated=0.0;
    for(std::size_t i=0;i+1<previous_smoothed_path_.size();++i){
      const geometry_msgs::Point& a=previous_smoothed_path_[i].position;
      const geometry_msgs::Point& b=previous_smoothed_path_[i+1].position;
      const double vx=b.x-a.x;
      const double vy=b.y-a.y;
      const double vz=b.z-a.z;
      const double squared=vx*vx+vy*vy+vz*vz;
      const double length=std::sqrt(squared);
      if(length<=1.0e-9) continue;
      const double t=std::max(0.0,std::min(1.0,
          ((current.x-a.x)*vx+(current.y-a.y)*vy+
           (current.z-a.z)*vz)/squared));
      geometry_msgs::Point projected;
      projected.x=a.x+t*vx;
      projected.y=a.y+t*vy;
      projected.z=a.z+t*vz;
      const double distance=distance3D(current,projected);
      if(distance<closest_distance){
        closest_distance=distance;
        closest_arclength=accumulated+t*length;
      }
      accumulated+=length;
    }

    const double target_arclength=std::max(
        0.0,closest_arclength-std::max(0.0,waiting_backtrack_lookback_));
    if(closest_arclength<=1.0e-3) return false;

    geometry_msgs::Point target=previous_smoothed_path_.front().position;
    accumulated=0.0;
    for(std::size_t i=0;i+1<previous_smoothed_path_.size();++i){
      const geometry_msgs::Point& a=previous_smoothed_path_[i].position;
      const geometry_msgs::Point& b=previous_smoothed_path_[i+1].position;
      const double length=distance3D(a,b);
      if(length<=1.0e-9) continue;
      if(accumulated+length+1.0e-9>=target_arclength){
        const double t=std::max(0.0,std::min(
            1.0,(target_arclength-accumulated)/length));
        target.x=a.x+t*(b.x-a.x);
        target.y=a.y+t*(b.y-a.y);
        target.z=a.z+t*(b.z-a.z);
        break;
      }
      accumulated+=length;
    }

    // Face along the old path's forward tangent and use negative linear.x so
    // the vehicle retraces that path backwards. Pure in-place rotation is
    // gated centrally by applyIntermittentInPlaceRotation().
    const double dx=target.x-current.x;
    const double dy=target.y-current.y;
    const double dz=target.z-current.z;
    const double horizontal=std::hypot(dx,dy);
    const double distance=std::sqrt(horizontal*horizontal+dz*dz);
    if(distance<=1.0e-3) return false;

    double yaw_error=0.0;
    if(horizontal>1.0e-6){
      const double forward_yaw=std::atan2(-dy,-dx);
      yaw_error=normalizeAngle(forward_yaw-
          cameraForwardYaw(camera_pose_.pose.orientation));
      const double yaw_rate=std::min(max_yaw_rate_,
          std::max(0.0,waiting_yaw_rate_));
      if(std::abs(yaw_error)>=std::max(0.0,yaw_command_deadband_))
        command.angular.z=yaw_error>0.0?yaw_rate:-yaw_rate;
    }
    if(horizontal<=1.0e-6 ||
       std::abs(yaw_error)<=std::max(0.0,waiting_backtrack_yaw_tolerance_)){
      const double speed=std::min(max_linear_speed_,
          std::max(0.0,waiting_backtrack_speed_));
      command.linear.x=-speed*horizontal/distance;
      command.linear.z=speed*dz/distance;
    }
    return true;
  }

  void resetPid(){
    linear_pid_=PIDState();
    vertical_pid_=PIDState();
    yaw_pid_=PIDState();
    last_control_time_=ros::Time();
  }

  double filterLinearCommand(double requested){
    const double alpha=std::max(0.0,std::min(1.0,
        linear_command_filter_alpha_));
    if(!filtered_linear_x_initialized_){
      filtered_linear_x_=requested;
      filtered_linear_x_initialized_=true;
    }else{
      filtered_linear_x_=alpha*requested+(1.0-alpha)*filtered_linear_x_;
    }
    return filtered_linear_x_;
  }

  double pidCommand(double error,PIDState& state,double kp,double ki,double kd,
                    double dt){
    const double derivative=state.initialized
        ?(error-state.previous_error)/std::max(dt,0.001):0.0;
    state.integral=std::max(-std::max(pid_integral_limit_,0.0),
        std::min(std::max(pid_integral_limit_,0.0),state.integral+error*dt));
    state.previous_error=error;
    state.initialized=true;
    return kp*error+ki*state.integral+kd*derivative;
  }

  void accumulateKinematicIdeal(const ros::Time& now){
    if(!controller_mode_config::kKinematicModelCompare) return;
    if(!kinematic_last_command_time_.isZero()){
      const double dt=std::max(0.0,
          (now-kinematic_last_command_time_).toSec());
      const double linear_speed=std::sqrt(
          kinematic_last_output_command_.linear.x*
              kinematic_last_output_command_.linear.x+
          kinematic_last_output_command_.linear.y*
              kinematic_last_output_command_.linear.y+
          kinematic_last_output_command_.linear.z*
              kinematic_last_output_command_.linear.z);
      kinematic_ideal_translation_+=linear_speed*dt;
      kinematic_ideal_yaw_change_+=
          std::abs(kinematic_last_output_command_.angular.z)*dt;
    }
    kinematic_last_command_time_=now;
  }

  void resetKinematicComparison(const ros::Time& now){
    kinematic_ideal_translation_=0.0;
    kinematic_ideal_yaw_change_=0.0;
    kinematic_last_command_time_=now;
    kinematic_underperformance_count_=0;
    kinematic_recovery_active_=false;
    kinematic_recovery_started_at_=ros::Time();
    if(have_camera_pose_){
      kinematic_previous_pose_=camera_pose_.pose;
      kinematic_previous_pose_valid_=true;
    }else{
      kinematic_previous_pose_valid_=false;
    }
  }

  void compareKinematicModel(const ros::TimerEvent&){
    if(!controller_mode_config::kKinematicModelCompare) return;
    const ros::Time now=ros::Time::now();
    accumulateKinematicIdeal(now);
    if(startupActive(now) || odometryTimedOut(now) ||
       !have_odom_ || !have_camera_pose_){
      resetKinematicComparison(now);
      return;
    }
    if(!kinematic_previous_pose_valid_){
      resetKinematicComparison(now);
      return;
    }

    const double actual_translation=distance3D(
        kinematic_previous_pose_.position,camera_pose_.pose.position);
    const double previous_yaw=cameraForwardYaw(
        kinematic_previous_pose_.orientation);
    const double current_yaw=cameraForwardYaw(camera_pose_.pose.orientation);
    const double actual_yaw_change=std::abs(normalizeAngle(
        current_yaw-previous_yaw));
    const double ratio=std::max(0.0,kinematic_compare_actual_ratio_);
    const bool translation_stalled=
        kinematic_ideal_translation_>=
            std::max(0.0,kinematic_compare_min_translation_) &&
        actual_translation<=ratio*kinematic_ideal_translation_;
    const bool yaw_stalled=
        kinematic_ideal_yaw_change_>=
            std::max(0.0,kinematic_compare_min_yaw_change_) &&
        actual_yaw_change<=ratio*kinematic_ideal_yaw_change_;
    const bool has_meaningful_command=
        kinematic_ideal_translation_>=
            std::max(0.0,kinematic_compare_min_translation_) ||
        kinematic_ideal_yaw_change_>=
            std::max(0.0,kinematic_compare_min_yaw_change_);
    const bool underperforming=translation_stalled || yaw_stalled;

    ROS_INFO_STREAM("kinematic_model_compare ideal_translation="
        << kinematic_ideal_translation_ << " m actual_translation="
        << actual_translation << " m ideal_yaw="
        << kinematic_ideal_yaw_change_ << " rad actual_yaw="
        << actual_yaw_change << " rad below_25_percent="
        << (underperforming?"true":"false"));

    if(kinematic_recovery_active_){
      if(has_meaningful_command && !underperforming){
        kinematic_recovery_active_=false;
        kinematic_recovery_started_at_=ros::Time();
        kinematic_underperformance_count_=0;
        ROS_INFO("kinematic recovery rotation completed; resuming navigation");
      }
    }else if(underperforming){
      ++kinematic_underperformance_count_;
      if(kinematic_underperformance_count_>=
         std::max(1,kinematic_compare_required_seconds_)){
        kinematic_recovery_active_=true;
        kinematic_recovery_started_at_=now;
        ROS_WARN("kinematic change remained below 25 percent for 10 seconds; "
                 "starting 0.3 rad/s in-place rotation");
      }
    }else{
      kinematic_underperformance_count_=0;
    }

    kinematic_previous_pose_=camera_pose_.pose;
    kinematic_ideal_translation_=0.0;
    kinematic_ideal_yaw_change_=0.0;
    kinematic_last_command_time_=now;
  }

  void publishActualCommand(const geometry_msgs::Twist& command){
    geometry_msgs::Twist output=command;
    const ros::Time now=ros::Time::now();
    if(controller_mode_config::kAltitudeSway){
      const double switch_period=std::max(
          controller_mode_config::kAltitudeSwaySwitchPeriodSec,0.01);
      const double elapsed=std::max(0.0,(now-node_started_at_).toSec());
      const int phase=static_cast<int>(std::floor(elapsed/switch_period));
      const double sway=(phase%2==0)
          ?controller_mode_config::kAltitudeSwaySpeed
          :-controller_mode_config::kAltitudeSwaySpeed;
      output.linear.z+=sway;
    }
    if(controller_mode_config::kKinematicModelCompare){
      accumulateKinematicIdeal(now);
      kinematic_last_output_command_=output;
    }
    const bool all_zero=
        std::abs(output.linear.x)<1.0e-9 &&
        std::abs(output.linear.y)<1.0e-9 &&
        std::abs(output.linear.z)<1.0e-9 &&
        std::abs(output.angular.x)<1.0e-9 &&
        std::abs(output.angular.y)<1.0e-9 &&
        std::abs(output.angular.z)<1.0e-9;
    if(!all_zero){
      zero_command_started_at_=ros::Time();
    }else if(zero_command_started_at_.isZero()){
      zero_command_started_at_=now;
    }else if(controller_mode_config::kGoHomeWhenStopped &&
             !go_home_active_ && !go_home_completed_ && ros::ok() &&
             !startupActive(now) && inputsFresh(now) &&
             (now-zero_command_started_at_).toSec()>=
                 controller_mode_config::kGoHomeStoppedDurationSec){
      go_home_active_=true;
      intermediate_goal_yaw_completed_=true;
      zero_command_started_at_=ros::Time();
      stopAndClearPath("go_home_when_stopped activation");
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      logDecision("mode transition: go_home_when_stopped started; "
          "reason=/cmd_vel remained all-zero for 10 seconds; target=[0,0,0]");
      ROS_WARN_STREAM("/cmd_vel remained zero for "
          << controller_mode_config::kGoHomeStoppedDurationSec
          << " seconds; overriding the exploration target with global "
             "origin and starting go_home_when_stopped");
      planHomePath();
    }
    ROS_INFO_STREAM_THROTTLE(std::max(0.0,cmd_vel_log_period_),
        "/cmd_vel linear=[" << output.linear.x << ", "
        << output.linear.y << ", " << output.linear.z
        << "] angular=[" << output.angular.x << ", "
        << output.angular.y << ", " << output.angular.z << "]");
    cmd_vel_pub_.publish(output);
  }

  void publishCommand(const geometry_msgs::Twist& command,bool immediate=false){
    const bool requested_nonzero=
        std::abs(command.linear.x)>1e-9 ||
        std::abs(command.linear.y)>1e-9 ||
        std::abs(command.linear.z)>1e-9 ||
        std::abs(command.angular.x)>1e-9 ||
        std::abs(command.angular.y)>1e-9 ||
        std::abs(command.angular.z)>1e-9;
    if(requested_nonzero) last_zero_decision_reason_.clear();
    latest_command_=applyIntermittentInPlaceRotation(
        command,ros::Time::now());
    if(immediate && std::abs(command.linear.x)<1e-9){
      filtered_linear_x_=0.0;
      filtered_linear_x_initialized_=false;
    }
    if(immediate) publishActualCommand(latest_command_);
  }

  void publishStoredCommand(const ros::TimerEvent&){
    const ros::Time now=ros::Time::now();
    if(!startupActive(now) && odometryTimedOut(now)){
      recordZeroDecision("odomimu timeout while publishing stored command");
      latest_command_=geometry_msgs::Twist();
    }else if(!startupActive(now) && !connectivity_recovery_active_ &&
             !kinematic_recovery_active_){
      if(!inputsFresh(now)){
        recordZeroDecision(
            "required mapper/controller input is unavailable");
        latest_command_=geometry_msgs::Twist();
      }
    }
    publishActualCommand(latest_command_);
  }

  void publishPathMarker(bool remove=false){
    visualization_msgs::Marker marker;
    marker.header.stamp=ros::Time::now();
    marker.header.frame_id="global";
    marker.ns="gng_planned_path";
    marker.id=0;
    marker.type=visualization_msgs::Marker::LINE_STRIP;
    marker.action=remove?visualization_msgs::Marker::DELETE:
        visualization_msgs::Marker::ADD;
    marker.pose.orientation.w=1.0;
    marker.scale.x=0.08;
    marker.color.r=0.0;
    marker.color.g=1.0;
    marker.color.b=1.0;
    marker.color.a=1.0;
    if(!remove){
      marker.points.push_back(camera_pose_.pose.position);
      if(velocity_control_mode_=="rotate_and_go"){
        for(const auto& node:path_) marker.points.push_back(node.pose.position);
      }else{
        for(const auto& pose:smoothed_path_) marker.points.push_back(pose.position);
      }
    }
    path_marker_pub_.publish(marker);
  }

  void publishReferencePathMarker(bool remove=false){
    visualization_msgs::Marker marker;
    marker.header.stamp=ros::Time::now();
    marker.header.frame_id="global";
    marker.ns="gng_reference_path";
    marker.id=0;
    marker.type=visualization_msgs::Marker::LINE_STRIP;
    marker.action=(remove||reference_path_.empty())
        ?visualization_msgs::Marker::DELETE
        :visualization_msgs::Marker::ADD;
    marker.pose.orientation.w=1.0;
    marker.scale.x=0.05;
    marker.color.r=1.0;
    marker.color.g=0.5;
    marker.color.b=0.0;
    marker.color.a=1.0;
    if(marker.action==visualization_msgs::Marker::ADD)
      marker.points=reference_path_;
    reference_path_marker_pub_.publish(marker);
  }

  void publishMesoPathIds(){
    std_msgs::Int64MultiArray message;
    std::unordered_set<int64_t> published;
    for(const auto& node:path_){
      if(node.id>=0 && published.insert(node.id).second)
        message.data.push_back(node.id);
    }
    meso_path_ids_pub_.publish(message);
  }

  void recordZeroDecision(const std::string& reason){
    if(last_zero_decision_reason_!=reason){
      logDecision("publish all-zero /cmd_vel: reason="+reason);
      last_zero_decision_reason_=reason;
    }
  }

  void stopAndClearPath(const std::string& reason="unspecified"){
    recordZeroDecision(reason);
    preserveCurrentPathAsPrevious();
    path_.clear();
    smoothed_path_.clear();
    reference_path_.clear();
    waypoint_=0;
    rotate_and_go_target_index_=0;
    rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;
    local_step_final_subgoal_=false;
    local_step_direct_final_path_active_=false;
    local_step_search_rotation_=false;
    local_step_planning_start_id_=-1;
    resetPid();
    publishMesoPathIds();
    publishPathMarker(true);
    publishReferencePathMarker(true);
    publishCommand(geometry_msgs::Twist(),true);
  }

  void monitorPathPlanningWait(const ros::Time& now){
    if(meso_path_planning_mode_=="local_step" &&
       local_step_search_rotation_){
      // This is an intentional search action, not a path-planning failure.
      // Keep rotating and reevaluating candidates at the replan rate.
      path_planning_wait_started_at_=ros::Time();
      return;
    }
    if(!path_.empty()){
      path_planning_wait_started_at_=ros::Time();
      return;
    }
    if(path_planning_wait_started_at_.isZero()){
      path_planning_wait_started_at_=now;
      return;
    }
    if(path_planning_timeout_<=0.0 || !have_goal_ ||
       (now-path_planning_wait_started_at_).toSec()<path_planning_timeout_)
      return;

    std_msgs::Int64 request;
    request.data=goal_.meso_node_id;
    new_meso_goal_request_pub_.publish(request);
    path_planning_wait_started_at_=now;
    ROS_WARN_STREAM("no path has been available for "
        << path_planning_timeout_ << " seconds; requesting a new meso goal");
  }

  void enterOdometryTimeout(){
    if(!odometry_timed_out_){
      odometry_timed_out_=true;
      stopAndClearPath("odomimu timeout");
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      travelling_to_meso_goal_=false;
      ROS_ERROR_STREAM("odomimu has been unavailable for "
          << odometry_timeout_ << " seconds; clearing the path and fixing "
          << "/cmd_vel at zero until odometry recovers");
    }
    path_planning_wait_started_at_=ros::Time();
    latest_command_=geometry_msgs::Twist();
  }

  int64_t nearest(const std::unordered_map<int64_t,gng_mapper::GraphNode>& nodes,
              const geometry_msgs::Point& point) const {
    int64_t result=-1; double best=std::numeric_limits<double>::infinity();
    for(const auto& item:nodes){ double d=distance3D(item.second.pose.position,point); if(d<best){best=d;result=item.first;} }
    return result;
  }

  using Adjacency = std::unordered_map<int64_t,
      std::vector<std::pair<int64_t,double>>>;

  struct ReferenceQueueEntry {
    double maximum_deviation=0.0;  // 経路上で生じた基準円弧からの最大偏差
    int64_t id=-1;  // メソ層ノードID
    bool operator<(const ReferenceQueueEntry& other) const {
      return maximum_deviation>other.maximum_deviation;
    }
  };

  struct GentleTurnReference {
    std::vector<geometry_msgs::Point> points;
    double circle_radius = 0.0;
    bool valid = false;
  };

  GentleTurnReference buildSingleArcReference(
      const geometry_msgs::Point& start, double start_yaw,
      const geometry_msgs::Point& goal) const {
    constexpr double pi=3.14159265358979323846;
    const double minimum_radius=std::max(0.6,gentle_turn_radius_);
    const double resolution=std::max(0.02,gentle_turn_reference_resolution_);
    GentleTurnReference result;
    const double dx=goal.x-start.x;
    const double dy=goal.y-start.y;
    const double forward= std::cos(start_yaw)*dx+std::sin(start_yaw)*dy;
    const double lateral=-std::sin(start_yaw)*dx+std::cos(start_yaw)*dy;

    // A forward collinear goal is a circle of infinite radius. Represent this
    // degenerate single-arc case by a finely sampled straight reference.
    if(std::abs(lateral)<1.0e-6){
      if(forward<=0.0) return result;
      const double length=distance3D(start,goal);
      const int steps=std::max(1,static_cast<int>(std::ceil(length/resolution)));
      result.points.reserve(static_cast<std::size_t>(steps)+1U);
      for(int step=0;step<=steps;++step){
        const double ratio=static_cast<double>(step)/steps;
        geometry_msgs::Point point;
        point.x=start.x+ratio*dx;
        point.y=start.y+ratio*dy;
        point.z=start.z+ratio*(goal.z-start.z);
        result.points.push_back(point);
      }
      result.circle_radius=std::numeric_limits<double>::infinity();
      result.valid=true;
      return result;
    }

    // The signed radius is uniquely determined by the start tangent and the
    // endpoint. Positive is a left arc and negative is a right arc.
    const double signed_radius=(forward*forward+lateral*lateral)/(2.0*lateral);
    const double radius=std::abs(signed_radius);
    if(!std::isfinite(radius) || radius+1.0e-9<minimum_radius) return result;

    geometry_msgs::Point center;
    center.x=start.x-signed_radius*std::sin(start_yaw);
    center.y=start.y+signed_radius*std::cos(start_yaw);
    center.z=start.z;
    const double start_angle=std::atan2(start.y-center.y,start.x-center.x);
    const double goal_angle=std::atan2(goal.y-center.y,goal.x-center.x);
    double sweep=normalizeAngle(goal_angle-start_angle);
    if(signed_radius>0.0 && sweep<0.0) sweep+=2.0*pi;
    if(signed_radius<0.0 && sweep>0.0) sweep-=2.0*pi;
    const double arc_length=radius*std::abs(sweep);
    const int steps=std::max(1,static_cast<int>(std::ceil(arc_length/resolution)));
    result.points.reserve(static_cast<std::size_t>(steps)+1U);
    for(int step=0;step<=steps;++step){
      const double ratio=static_cast<double>(step)/steps;
      const double angle=start_angle+ratio*sweep;
      geometry_msgs::Point point;
      point.x=center.x+radius*std::cos(angle);
      point.y=center.y+radius*std::sin(angle);
      point.z=start.z+ratio*(goal.z-start.z);
      result.points.push_back(point);
    }
    result.points.front()=start;
    result.points.back()=goal;
    result.circle_radius=radius;
    result.valid=true;
    return result;
  }

  double distanceToReference(const geometry_msgs::Point& point,
      const std::vector<geometry_msgs::Point>& reference) const {
    double best=std::numeric_limits<double>::infinity();
    for(std::size_t i=1;i<reference.size();++i){
      const auto& a=reference[i-1];
      const auto& b=reference[i];
      const double vx=b.x-a.x, vy=b.y-a.y, vz=b.z-a.z;
      const double squared=vx*vx+vy*vy+vz*vz;
      const double projection=squared>1e-12?std::max(0.0,std::min(1.0,
          ((point.x-a.x)*vx+(point.y-a.y)*vy+(point.z-a.z)*vz)/squared)):0.0;
      geometry_msgs::Point closest;
      closest.x=a.x+projection*vx;
      closest.y=a.y+projection*vy;
      closest.z=a.z+projection*vz;
      best=std::min(best,distance3D(point,closest));
    }
    return best;
  }

  static double polylineLength(
      const std::vector<geometry_msgs::Point>& points) {
    double length=0.0;
    for(std::size_t i=1;i<points.size();++i)
      length+=distance3D(points[i-1],points[i]);
    return length;
  }

  static double mesoPathEdgeLength(
      const std::vector<int64_t>& path,
      const std::unordered_map<int64_t,gng_mapper::GraphNode>& nodes) {
    double length=0.0;
    for(std::size_t i=1;i<path.size();++i){
      const auto previous=nodes.find(path[i-1]);
      const auto current=nodes.find(path[i]);
      if(previous==nodes.end()||current==nodes.end())
        return std::numeric_limits<double>::infinity();
      length+=distance3D(previous->second.pose.position,
                         current->second.pose.position);
    }
    return length;
  }

  std::vector<int64_t> findMesoPath(int64_t start, int64_t target,
      const std::unordered_map<int64_t,gng_mapper::GraphNode>& nodes,
      const Adjacency& adjacency) const {
    const double inf=std::numeric_limits<double>::infinity();
    std::unordered_map<int64_t,double> cost;
    std::unordered_map<int64_t,int64_t> parent;
    for(const auto& item:nodes) cost[item.first]=inf;
    std::priority_queue<QueueEntry> open;
    cost[start]=0.0;
    open.push({distance3D(nodes.at(start).pose.position,
                          nodes.at(target).pose.position),start});
    std::unordered_set<int64_t> closed;
    while(!open.empty()){
      const int64_t current_id=open.top().id; open.pop();
      if(closed.count(current_id)) continue;
      if(current_id==target) break;
      closed.insert(current_id);
      const auto neighbours=adjacency.find(current_id);
      if(neighbours==adjacency.end()) continue;
      for(const auto& next:neighbours->second){
        const double candidate=cost[current_id]+next.second;
        if(!cost.count(next.first)||candidate>=cost[next.first]) continue;
        cost[next.first]=candidate;
        parent[next.first]=current_id;
        const double h=distance3D(nodes.at(next.first).pose.position,
                                  nodes.at(target).pose.position);
        open.push({candidate+h,next.first});
      }
    }
    if(start!=target&&!parent.count(target)) return {};
    std::vector<int64_t> reverse;
    for(int64_t id=target;;id=parent.at(id)){
      reverse.push_back(id);
      if(id==start) break;
    }
    return std::vector<int64_t>(reverse.rbegin(),reverse.rend());
  }

  bool planHomePath(){
    if(!go_home_active_ || go_home_completed_ ||
       !have_meso_ || !have_camera_pose_) return false;

    std::unordered_map<int64_t,gng_mapper::GraphNode> nodes;
    for(const auto& node : meso_graph_.nodes) nodes.emplace(node.id,node);
    if(nodes.empty()) return false;

    geometry_msgs::Point origin;
    const geometry_msgs::Point& current=camera_pose_.pose.position;
    const double current_yaw=cameraForwardYaw(
        camera_pose_.pose.orientation);
    const int64_t start=nearest(nodes,current);
    if(start<0) return false;

    const double origin_distance=distance3D(current,origin);
    const double origin_dx=origin.x-current.x;
    const double origin_dy=origin.y-current.y;
    const double origin_planar_distance=std::hypot(origin_dx,origin_dy);
    const bool origin_in_front=origin_planar_distance<=1.0e-9 ||
        std::abs(normalizeAngle(
            std::atan2(origin_dy,origin_dx)-current_yaw))<=
            std::max(0.0,std::min(
                3.14159265358979323846,
                local_step_direct_goal_half_angle_));
    const bool direct_home=
        origin_distance<=std::max(0.0,local_step_direct_goal_distance_) &&
        origin_in_front;

    gng_mapper::GraphNode target;
    if(direct_home){
      target.id=-1;
      target.parent_id=-1;
      target.pose.position=origin;
    }else{
      const double half_angle=std::max(0.0,std::min(
          3.14159265358979323846,local_step_forward_half_angle_));
      const double maximum_distance=std::max(
          0.0,local_step_max_node_distance_);
      const gng_mapper::GraphNode* subgoal=nullptr;
      double best_origin_distance=std::numeric_limits<double>::infinity();
      for(const auto& item : nodes){
        const auto& node=item.second;
        if(node.id==start) continue;
        const double distance=distance3D(current,node.pose.position);
        if(distance<=1.0e-6 || distance>maximum_distance+1.0e-9)
          continue;
        const double dx=node.pose.position.x-current.x;
        const double dy=node.pose.position.y-current.y;
        if(std::hypot(dx,dy)<=1.0e-9) continue;
        if(std::abs(normalizeAngle(std::atan2(dy,dx)-current_yaw))>
           half_angle) continue;
        const double candidate_origin_distance=
            distance3D(node.pose.position,origin);
        if(candidate_origin_distance>=origin_distance-1.0e-6) continue;
        if(subgoal==nullptr ||
           candidate_origin_distance<best_origin_distance-1.0e-9 ||
           (std::abs(candidate_origin_distance-best_origin_distance)<=1.0e-9 &&
            node.id<subgoal->id)){
          subgoal=&node;
          best_origin_distance=candidate_origin_distance;
        }
      }
      if(subgoal==nullptr){
        enterLocalStepSearchRotation();
        logDecision("go_home decision: no forward subgoal closer to origin; "
                    "continue search rotation");
        ROS_WARN_THROTTLE(2.0,
            "go_home_when_stopped: no forward local-step meso subgoal; "
            "continuing search rotation");
        return false;
      }
      target=*subgoal;
    }

    preserveCurrentPathAsPrevious();
    path_.clear();
    gng_mapper::GraphNode entry=nodes.at(start);
    const double edge_yaw=std::atan2(
        target.pose.position.y-entry.pose.position.y,
        target.pose.position.x-entry.pose.position.x);
    entry.pose.orientation=quaternionFromYaw(edge_yaw);
    target.pose.orientation=direct_home
        ?quaternionFromYaw(current_yaw):quaternionFromYaw(edge_yaw);
    path_.push_back(entry);
    path_.push_back(target);

    mission_meso_goal_id_=direct_home?start:target.id;
    travelling_to_meso_goal_=true;
    local_step_final_subgoal_=direct_home;
    local_step_search_rotation_=false;
    local_step_planning_start_id_=start;
    target_micro_sequence_.clear();
    target_micro_index_=0;
    waypoint_=0;
    buildSmoothedPath(false,false,0,true);
    waypoint_=smoothed_path_.size()>1?1:0;
    rotate_and_go_target_index_=0;
    rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;
    rotate_and_go_travel_yaw_=current_yaw;
    resetPid();
    path_planning_wait_started_at_=ros::Time();
    navigation_state_=NavigationState::FOLLOWING;
    state_started_at_=ros::Time::now();
    publishMesoPathIds();
    publishPathMarker();
    publishReferencePathMarker(true);
    if(direct_home)
      ROS_WARN("go_home_when_stopped: planned the final local step to "
               "global origin [0, 0, 0]");
    else
      ROS_WARN_STREAM("go_home_when_stopped: planned local meso subgoal "
          << target.id << " toward global origin");
    logDecision(direct_home
        ?"go_home path selected: final local step to origin"
        :"go_home subgoal selected: meso_id="+std::to_string(target.id));
    return true;
  }

  std::vector<int64_t> findGentleTurnMesoPath(
      int64_t start, int64_t target, double initial_yaw,
      const geometry_msgs::Point& current_position,
      const std::unordered_map<int64_t,gng_mapper::GraphNode>& nodes,
      const Adjacency& adjacency) const {
    if(start==target) return {start};
    const GentleTurnReference reference=buildSingleArcReference(
        current_position,initial_yaw,
        nodes.at(target).pose.position);
    if(!reference.valid || reference.points.size()<2) return {};
    std::priority_queue<ReferenceQueueEntry> open;
    std::unordered_map<int64_t,double> best_deviation;
    std::unordered_map<int64_t,int64_t> parent;
    best_deviation[start]=distanceToReference(
        nodes.at(start).pose.position,reference.points);
    open.push({best_deviation[start],start});
    while(!open.empty()){
      const ReferenceQueueEntry entry=open.top();
      open.pop();
      const auto known=best_deviation.find(entry.id);
      if(known==best_deviation.end() ||
         entry.maximum_deviation>known->second+1e-9) continue;
      if(entry.id==target) break;
      const auto neighbours=adjacency.find(entry.id);
      if(neighbours==adjacency.end()) continue;
      const auto& current_node=nodes.at(entry.id).pose.position;
      for(const auto& neighbour:neighbours->second){
        if(!nodes.count(neighbour.first)) continue;
        const auto& next_node=nodes.at(neighbour.first).pose.position;
        geometry_msgs::Point midpoint;
        midpoint.x=0.5*(current_node.x+next_node.x);
        midpoint.y=0.5*(current_node.y+next_node.y);
        midpoint.z=0.5*(current_node.z+next_node.z);
        const double edge_deviation=std::max(
            distanceToReference(current_node,reference.points),
            std::max(distanceToReference(midpoint,reference.points),
                     distanceToReference(next_node,reference.points)));
        const double candidate=std::max(entry.maximum_deviation,edge_deviation);
        const auto next_known=best_deviation.find(neighbour.first);
        if(next_known!=best_deviation.end() &&
           candidate>=next_known->second-1e-9) continue;
        best_deviation[neighbour.first]=candidate;
        parent[neighbour.first]=entry.id;
        open.push({candidate,neighbour.first});
      }
    }
    if(!best_deviation.count(target)) return {};
    std::vector<int64_t> reverse;
    for(int64_t id=target;;id=parent.at(id)){
      reverse.push_back(id);
      if(id==start) break;
    }
    return std::vector<int64_t>(reverse.rbegin(),reverse.rend());
  }

  std::vector<int64_t> orderedTargetMicroNodes(
      const std::unordered_map<int64_t,gng_mapper::GraphNode>& nodes,
      int64_t parent_id,
      const geometry_msgs::Point& meso_position) const {
    std::vector<int64_t> remaining;
    for(const auto& item:nodes)
      if(item.second.parent_id==parent_id) remaining.push_back(item.first);
    std::vector<int64_t> ordered;
    geometry_msgs::Point reference=meso_position;
    double reference_yaw=0.0;
    while(!remaining.empty()){
      auto best=remaining.begin();
      double best_cost=std::numeric_limits<double>::infinity();
      for(auto it=remaining.begin();it!=remaining.end();++it){
        const auto& pose=nodes.at(*it).pose;
        const double candidate=distance3D(reference,pose.position)+
            (ordered.empty()?0.0:yaw_cost_weight_*
             yawDifference(reference_yaw,yawOf(pose.orientation)));
        if(candidate<best_cost||(candidate==best_cost&&*it<*best)){
          best=it;
          best_cost=candidate;
        }
      }
      const int64_t id=*best;
      ordered.push_back(id);
      reference=nodes.at(id).pose.position;
      reference_yaw=yawOf(nodes.at(id).pose.orientation);
      remaining.erase(best);
    }
    return ordered;
  }

  void buildSmoothedPath(bool include_first_path_node=false,
                         bool gentle_turn_path=false,
                         int smoothing_override=-1,
                         bool join_first_edge=false){
    smoothed_path_.clear();
    geometry_msgs::Pose start=camera_pose_.pose;
    start.orientation=quaternionFromYaw(
        cameraForwardYaw(camera_pose_.pose.orientation));
    smoothed_path_.push_back(start);
    const double resolution=std::max(0.01,path_interpolation_resolution_);
    geometry_msgs::Pose previous=start;
    const auto append_target=[&](const geometry_msgs::Pose& next){
      const double distance=distance3D(previous.position,next.position);
      if(distance<1e-6){
        smoothed_path_.back().orientation=next.orientation;
        previous=next;
        return;
      }
      const int divisions=std::max(
          1,static_cast<int>(std::ceil(distance/resolution)));
      const double previous_yaw=yawOf(previous.orientation);
      const double yaw_delta=normalizeAngle(
          yawOf(next.orientation)-previous_yaw);
      for(int step=1;step<=divisions;++step){
        const double t=static_cast<double>(step)/divisions;
        geometry_msgs::Pose pose;
        pose.position.x=previous.position.x+
            t*(next.position.x-previous.position.x);
        pose.position.y=previous.position.y+
            t*(next.position.y-previous.position.y);
        pose.position.z=previous.position.z+
            t*(next.position.z-previous.position.z);
        pose.orientation=quaternionFromYaw(previous_yaw+t*yaw_delta);
        smoothed_path_.push_back(pose);
      }
      previous=next;
    };

    // The first path node A is the graph-search start and the second node B
    // is connected to it by the first selected edge. Join that edge at Q,
    // the closest 3-D projection of the current position P onto segment AB,
    // then continue Q -> B instead of navigating back to A.
    if(join_first_edge && !include_first_path_node && path_.size()>1){
      const auto& a=path_[0].pose.position;
      const auto& b=path_[1].pose.position;
      const double vx=b.x-a.x;
      const double vy=b.y-a.y;
      const double vz=b.z-a.z;
      const double squared=vx*vx+vy*vy+vz*vz;
      const double projection=squared>1.0e-12
          ?std::max(0.0,std::min(1.0,
              ((start.position.x-a.x)*vx+
               (start.position.y-a.y)*vy+
               (start.position.z-a.z)*vz)/squared))
          :0.0;
      geometry_msgs::Pose join_pose;
      join_pose.position.x=a.x+projection*vx;
      join_pose.position.y=a.y+projection*vy;
      join_pose.position.z=a.z+projection*vz;
      join_pose.orientation=std::hypot(vx,vy)>1.0e-9
          ?quaternionFromYaw(std::atan2(vy,vx))
          :path_[1].pose.orientation;
      append_target(join_pose);
    }

    const std::size_t first_target=include_first_path_node
        ? 0 : (path_.size()>1?1:0);
    for(std::size_t node_index=first_target;node_index<path_.size();++node_index){
      const auto& node=path_[node_index];
      const geometry_msgs::Pose& next=node.pose;
      append_target(next);
    }
    if(smoothed_path_.size()<3){
      smoothed_path_.back().orientation=path_.back().pose.orientation;
      return;
    }
    const double weight=std::max(0.0,std::min(path_smoothing_weight_,0.49));
    const int smoothing_iterations = smoothing_override>=0
        ?smoothing_override
        :(gentle_turn_path
            ?gentle_turn_smoothing_iterations_:path_smoothing_iterations_);
    for(int iteration=0;iteration<std::max(smoothing_iterations,0);++iteration){
      std::vector<geometry_msgs::Pose> next=smoothed_path_;
      for(std::size_t i=1;i+1<smoothed_path_.size();++i){
        next[i].position.x=weight*smoothed_path_[i-1].position.x+
            (1.0-2.0*weight)*smoothed_path_[i].position.x+
            weight*smoothed_path_[i+1].position.x;
        next[i].position.y=weight*smoothed_path_[i-1].position.y+
            (1.0-2.0*weight)*smoothed_path_[i].position.y+
            weight*smoothed_path_[i+1].position.y;
        next[i].position.z=weight*smoothed_path_[i-1].position.z+
            (1.0-2.0*weight)*smoothed_path_[i].position.z+
            weight*smoothed_path_[i+1].position.z;
      }
      smoothed_path_.swap(next);
    }
    for(std::size_t i=0;i+1<smoothed_path_.size();++i){
      const double dx=smoothed_path_[i+1].position.x-smoothed_path_[i].position.x;
      const double dy=smoothed_path_[i+1].position.y-smoothed_path_[i].position.y;
      if(std::hypot(dx,dy)>1e-6)
        smoothed_path_[i].orientation=quaternionFromYaw(std::atan2(dy,dx));
    }
    smoothed_path_.back().orientation=path_.back().pose.orientation;
  }

  void enterLocalStepSearchRotation(){
    if(!local_step_search_rotation_){
      logDecision("mode transition: local_step_search_rotation started; "
                  "reason=no valid local-step subgoal");
      preserveCurrentPathAsPrevious();
      path_.clear();
      smoothed_path_.clear();
      reference_path_.clear();
      waypoint_=0;
      resetPid();
      publishMesoPathIds();
      publishPathMarker(true);
      publishReferencePathMarker(true);
      publishCommand(geometry_msgs::Twist(),true);
    }
    local_step_search_rotation_=true;
    local_step_final_subgoal_=false;
    local_step_direct_final_path_active_=false;
    local_step_planning_start_id_=-1;
    travelling_to_meso_goal_=true;
    navigation_state_=NavigationState::WAITING_FOR_PLAN;
  }

  bool planLocalStep(
      const std::unordered_map<int64_t,gng_mapper::GraphNode>& meso_nodes,
      double current_yaw,bool continuing_meso_mission){
    const geometry_msgs::Point current=camera_pose_.pose.position;
    const auto goal_it=meso_nodes.find(mission_meso_goal_id_);
    if(goal_it==meso_nodes.end()) return false;
    const geometry_msgs::Point& final_goal=goal_it->second.pose.position;

    // Close to the final target, stop chaining local subgoals. If the target
    // lies within the forward +/-90-degree field, run A* directly from the
    // meso node nearest to the current pose to the final target node.
    const double final_goal_distance=distance3D(current,final_goal);
    const double final_dx=final_goal.x-current.x;
    const double final_dy=final_goal.y-current.y;
    const double final_planar_distance=std::hypot(final_dx,final_dy);
    const double direct_half_angle=std::max(0.0,std::min(
        3.14159265358979323846,local_step_direct_goal_half_angle_));
    const bool final_goal_in_front=final_planar_distance<=1.0e-9 ||
        std::abs(normalizeAngle(std::atan2(final_dy,final_dx)-current_yaw))<=
            direct_half_angle;
    if(final_goal_distance<=std::max(0.0,local_step_direct_goal_distance_) &&
       final_goal_in_front){
      Adjacency adjacency;
      for(const auto& edge : meso_graph_.edges){
        if(!meso_nodes.count(edge.from_id) ||
           !meso_nodes.count(edge.to_id)) continue;
        adjacency[edge.from_id].push_back({edge.to_id,edge.cost});
        adjacency[edge.to_id].push_back({edge.from_id,edge.cost});
      }
      const int64_t start=nearest(meso_nodes,current);
      const std::vector<int64_t> direct_path=start>=0
          ?findMesoPath(start,mission_meso_goal_id_,meso_nodes,adjacency)
          :std::vector<int64_t>();
      if(direct_path.empty()){
        enterLocalStepSearchRotation();
        return false;
      }

      preserveCurrentPathAsPrevious();
      path_.clear();
      for(const int64_t id : direct_path) path_.push_back(meso_nodes.at(id));
      waypoint_=0;
      // Keep the first node as the graph-search start ID, but do not command
      // the vehicle back to its position. Start tracking toward the next node.
      buildSmoothedPath(false,false,0,true);
      waypoint_=smoothed_path_.size()>1?1:0;
      resetPid();
      local_step_search_rotation_=false;
      local_step_final_subgoal_=true;
      local_step_direct_final_path_active_=true;
      local_step_planning_start_id_=start;
      travelling_to_meso_goal_=true;
      path_planning_wait_started_at_=ros::Time();
      navigation_state_=NavigationState::FOLLOWING;
      if(!continuing_meso_mission) state_started_at_=ros::Time::now();
      publishMesoPathIds();
      publishPathMarker();
      publishReferencePathMarker(true);
      logDecision("path selected: local_step direct A* to final meso_id="+
          std::to_string(mission_meso_goal_id_));
      return true;
    }

    const double half_angle=std::max(0.0,
        std::min(3.14159265358979323846,local_step_forward_half_angle_));
    const double maximum_distance=std::max(0.0,local_step_max_node_distance_);

    // The local-step start is the meso node nearest to the current pose.
    // Subgoal candidates are selected geometrically from all meso nodes;
    // direct graph-edge connectivity to the start node is not required.
    const int64_t local_start_id=nearest(meso_nodes,current);
    if(local_start_id<0){
      enterLocalStepSearchRotation();
      return false;
    }

    const gng_mapper::GraphNode* subgoal=nullptr;
    double best_goal_distance=std::numeric_limits<double>::infinity();
    for(const auto& item : meso_nodes){
      const auto& node=item.second;
      if(node.id==local_start_id) continue;
      if(node.id!=mission_meso_goal_id_ &&
         selected_local_subgoal_ids_.count(node.id)!=0) continue;
      const double distance=distance3D(current,node.pose.position);
      if(distance<=1.0e-6 || distance>maximum_distance+1.0e-9) continue;
      const double dx=node.pose.position.x-current.x;
      const double dy=node.pose.position.y-current.y;
      if(std::hypot(dx,dy)<=1.0e-9) continue;
      const double bearing=std::atan2(dy,dx);
      if(std::abs(normalizeAngle(bearing-current_yaw))>half_angle) continue;
      const double goal_distance=distance3D(node.pose.position,final_goal);
      if(subgoal==nullptr || goal_distance<best_goal_distance-1.0e-9 ||
         (std::abs(goal_distance-best_goal_distance)<=1.0e-9 &&
          node.id<subgoal->id)){
        subgoal=&node;
        best_goal_distance=goal_distance;
      }
    }
    if(subgoal==nullptr){
      enterLocalStepSearchRotation();
      return false;
    }

    const gng_mapper::GraphNode* edge_entry=&meso_nodes.at(local_start_id);

    local_step_search_rotation_=false;
    local_step_final_subgoal_=subgoal->id==mission_meso_goal_id_;
    local_step_direct_final_path_active_=false;
    local_step_planning_start_id_=local_start_id;
    if(!local_step_final_subgoal_)
      selected_local_subgoal_ids_.insert(subgoal->id);
    preserveCurrentPathAsPrevious();
    path_.clear();
    gng_mapper::GraphNode entry=*edge_entry;
    gng_mapper::GraphNode target=*subgoal;
    const double edge_yaw=std::atan2(
        target.pose.position.y-entry.pose.position.y,
        target.pose.position.x-entry.pose.position.x);
    entry.pose.orientation=quaternionFromYaw(edge_yaw);
    target.pose.orientation=local_step_final_subgoal_
        ?goal_.pose.orientation:quaternionFromYaw(edge_yaw);
    path_.push_back(entry);
    path_.push_back(target);
    waypoint_=0;
    // Preserve the selected meso edge instead of bending it with smoothing.
    // The nearest node is only the graph-search start. Navigate immediately
    // along its outgoing edge toward the selected subgoal.
    buildSmoothedPath(false,false,0,true);
    waypoint_=smoothed_path_.size()>1?1:0;
    resetPid();
    travelling_to_meso_goal_=true;
    path_planning_wait_started_at_=ros::Time();
    navigation_state_=NavigationState::FOLLOWING;
    if(!continuing_meso_mission) state_started_at_=ros::Time::now();
    publishMesoPathIds();
    publishPathMarker();
    publishReferencePathMarker(true);
    logDecision("subgoal selected: local_step meso_id="+
        std::to_string(target.id)+", final_goal_id="+
        std::to_string(mission_meso_goal_id_));
    return true;
  }

  bool planPath(bool start_new_mission=true){

    std::unordered_map<int64_t,gng_mapper::GraphNode> meso_nodes;
    for(const auto& node:meso_graph_.nodes) meso_nodes.emplace(node.id,node);
    const bool continuing_meso_mission = start_new_mission &&
        travelling_to_meso_goal_ &&
        navigation_state_==NavigationState::FOLLOWING &&
        mission_meso_goal_id_==goal_.meso_node_id;
    if(start_new_mission){
      if(mission_meso_goal_id_!=goal_.meso_node_id)
        selected_local_subgoal_ids_.clear();
      mission_meso_goal_id_=goal_.meso_node_id;
      target_micro_sequence_.clear();
      target_micro_index_=0;
    }
    if(!meso_nodes.count(mission_meso_goal_id_)){
      notifyUnavailableMesoGoal(mission_meso_goal_id_);
      stopAndClearPath("target meso node absent from synchronized graph");
      return false;
    }
    // The meso graph stores positions only. Apply the target attitude carried
    // by ExplorationGoal to the final graph node used by the tracker.
    meso_nodes.at(mission_meso_goal_id_).pose.orientation=
        goal_.pose.orientation;
    Adjacency meso_adjacency;
    for(const auto& edge:meso_graph_.edges){
      if(!meso_nodes.count(edge.from_id)||!meso_nodes.count(edge.to_id)) continue;
      meso_adjacency[edge.from_id].push_back({edge.to_id,edge.cost});
      meso_adjacency[edge.to_id].push_back({edge.from_id,edge.cost});
    }
    const geometry_msgs::Point current=camera_pose_.pose.position;
    std::unordered_map<int64_t,gng_mapper::GraphNode> all_micro_nodes;
    for(const auto& node:micro_graph_.nodes) all_micro_nodes.emplace(node.id,node);

    if(start_new_mission){
      const geometry_msgs::Point planning_position=camera_pose_.pose.position;
      const double current_yaw=cameraForwardYaw(camera_pose_.pose.orientation);
      const double goal_distance=distance3D(
          planning_position,
          meso_nodes.at(mission_meso_goal_id_).pose.position);
      if(meso_path_planning_mode_=="local_step"){
        return planLocalStep(
            meso_nodes,current_yaw,continuing_meso_mission);
      }
      const bool use_gentle_curve=
          meso_path_planning_mode_=="gentle_turn" &&
          goal_distance>std::max(0.0,gentle_turn_min_goal_distance_);
      reference_path_.clear();
      if(use_gentle_curve){
        const GentleTurnReference reference=buildSingleArcReference(
            planning_position,current_yaw,
            meso_nodes.at(mission_meso_goal_id_).pose.position);
        if(reference.valid) reference_path_=reference.points;
      }
      const int64_t current_meso=nearest(meso_nodes,planning_position);
      if(current_meso<0){
        stopAndClearPath("current-nearest meso node not found");
        return false;
      }
      std::vector<int64_t> meso_path;
      if(use_gentle_curve){
        meso_path=findGentleTurnMesoPath(
            current_meso,mission_meso_goal_id_,current_yaw,
            planning_position,
            meso_nodes,meso_adjacency);
        if(!meso_path.empty()){
          const double reference_length=polylineLength(reference_path_);
          const double selected_edge_length=mesoPathEdgeLength(
              meso_path,meso_nodes);
          const double maximum_length=
              std::max(0.0,gentle_turn_max_length_ratio_)*reference_length;
          if(reference_length<=1.0e-9 ||
             selected_edge_length+1.0e-9>=maximum_length){
            meso_path.clear();
          }
        }
      }else{
        meso_path=findMesoPath(
            current_meso,mission_meso_goal_id_,meso_nodes,meso_adjacency);
      }
      if(meso_path.empty()){
        stopAndClearPath("meso path planning failed");
        return false;
      }
      target_micro_sequence_=orderedTargetMicroNodes(
          all_micro_nodes,mission_meso_goal_id_,
          meso_nodes.at(mission_meso_goal_id_).pose.position);
      preserveCurrentPathAsPrevious();
      path_.clear();
      path_.push_back(meso_nodes.at(current_meso));
      for(std::size_t i=1;i<meso_path.size();++i)
        path_.push_back(meso_nodes.at(meso_path[i]));
      waypoint_=0;
      // Skip navigation to the graph-search start node and begin with the
      // following edge/waypoint from the current vehicle pose.
      buildSmoothedPath(false,use_gentle_curve,-1,true);
      waypoint_=smoothed_path_.size()>1?1:0;
      rotate_and_go_target_index_=0;
      rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;
      rotate_and_go_travel_yaw_=current_yaw;
      resetPid();
      travelling_to_meso_goal_=true;
      path_planning_wait_started_at_=ros::Time();
      navigation_state_=NavigationState::FOLLOWING;
      if(!continuing_meso_mission){
        state_started_at_=ros::Time::now();
      }
      publishMesoPathIds();
      publishPathMarker();
      publishReferencePathMarker(!use_gentle_curve);
      return true;
    }

    std::unordered_map<int64_t,gng_mapper::GraphNode> nodes;
    for(const auto& node:micro_graph_.nodes)
      if(node.parent_id==mission_meso_goal_id_) nodes.emplace(node.id,node);
    if(nodes.empty()){ stopAndClearPath(); return false; }

    Adjacency adjacency;
    for(const auto& edge:micro_graph_.edges)
      if(nodes.count(edge.from_id)&&nodes.count(edge.to_id)){
        adjacency[edge.from_id].push_back({edge.to_id,edge.cost});
        adjacency[edge.to_id].push_back({edge.from_id,edge.cost});
      }
    const int64_t start=nearest(nodes,current);
    if(target_micro_index_>=target_micro_sequence_.size()){
      stopAndClearPath(); return false;
    }
    const int64_t target=target_micro_sequence_[target_micro_index_];
    if(!nodes.count(target)){
      stopAndClearPath(); return false;
    }
    if(start<0||target<0){stopAndClearPath();return false;}

    const double inf=std::numeric_limits<double>::infinity();
    std::unordered_map<int64_t,double> cost;
    std::unordered_map<int64_t,int64_t> parent;
    for(const auto& item:nodes) cost[item.first]=inf;
    std::priority_queue<QueueEntry> open; cost[start]=0; open.push({0,start});
    std::unordered_set<int64_t> closed;
    while(!open.empty()){
      int64_t current_id=open.top().id; open.pop(); if(closed.count(current_id)) continue;
      if(current_id==target) break;
      closed.insert(current_id);
      for(const auto& next:adjacency[current_id]){
        double candidate=cost[current_id]+next.second; if(candidate>=cost[next.first]) continue;
        cost[next.first]=candidate; parent[next.first]=current_id;
        const auto& a=nodes[next.first].pose; const auto& b=nodes[target].pose;
        double h=distance3D(a.position,b.position)+yaw_cost_weight_*yawDifference(yawOf(a.orientation),yawOf(b.orientation));
        open.push({candidate+h,next.first});
      }
    }
    if(start!=target&&!parent.count(target)){stopAndClearPath();return false;}
    std::vector<int64_t> reverse;
    for(int64_t id=target;;id=parent[id]){reverse.push_back(id);if(id==start)break;}
    preserveCurrentPathAsPrevious();
    path_.clear(); for(auto it=reverse.rbegin();it!=reverse.rend();++it) path_.push_back(nodes[*it]);
    waypoint_=path_.size()>1?1:0;
    buildSmoothedPath();
    waypoint_=smoothed_path_.size()>1?1:0;
    resetPid();
    travelling_to_meso_goal_=false;
    path_planning_wait_started_at_=ros::Time();
    navigation_state_=NavigationState::FOLLOWING;
    state_started_at_=ros::Time::now();
    publishPathMarker();
    return true;
  }

  void replan(const ros::TimerEvent&){
    const ros::Time now=ros::Time::now();
    if(startupActive(now)) return;
    if(odometryTimedOut(now)){
      enterOdometryTimeout();
      return;
    }
    if(go_home_completed_){
      waiting_rotation_started_at_=ros::Time();
      publishCommand(geometry_msgs::Twist(),true);
      return;
    }
    if(connectivity_recovery_active_ || kinematic_recovery_active_) return;
    if(!inputsFresh(now)){
      path_planning_wait_started_at_=ros::Time();
      stopAndClearPath("required mapper/controller input is unavailable");
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      return;
    }
    if(go_home_completed_) return;
    if(go_home_active_){
      if(navigation_state_!=NavigationState::FOLLOWING)
        planHomePath();
      return;
    }
    monitorPathPlanningWait(now);
    if(navigation_state_==NavigationState::FOLLOWING){
      if(travelling_to_meso_goal_){
        // Event-driven meso planning: keep the accepted path until arrival,
        // and rebuild it only when the mapper selects another meso goal.
        if(goal_.meso_node_id!=mission_meso_goal_id_){
          if(!planPath(true))
            navigation_state_=NavigationState::WAITING_FOR_PLAN;
          return;
        }

        // local_stepでは、自己位置に最も近いmesoノードが計画時から
        // 変わった時点で、同じ最終目標に対する局所経路を作り直す。
        if(meso_path_planning_mode_=="local_step" &&
           !local_step_direct_final_path_active_ &&
           local_step_planning_start_id_>=0){
          std::unordered_map<int64_t,gng_mapper::GraphNode> meso_nodes;
          for(const auto& node : meso_graph_.nodes)
            meso_nodes.emplace(node.id,node);
          const int64_t current_nearest=nearest(
              meso_nodes,camera_pose_.pose.position);
          if(current_nearest>=0 &&
             current_nearest!=local_step_planning_start_id_){
            if(!planPath(true))
              navigation_state_=NavigationState::WAITING_FOR_PLAN;
          }
        }

        // Previous 5 Hz continuous replanning implementation. Uncomment this
        // block (and remove the event-driven block above) to restore it:
        // if(!planPath(true))
        //   navigation_state_=NavigationState::WAITING_FOR_PLAN;
        return;
      }
      if(navigation_time_limit_>0.0&&
          (now-state_started_at_).toSec()>=navigation_time_limit_){
        stopAndClearPath("navigation time limit exceeded");
        navigation_state_=NavigationState::REPLAN_STOP;
        state_started_at_=now;
      }
      return;
    }
    if(navigation_state_==NavigationState::REPLAN_STOP&&
        (now-state_started_at_).toSec()<std::max(0.0,replan_stop_duration_)) return;
    if(navigation_state_==NavigationState::CAPTURE_STOP){
      // Micro-node viewpoint traversal is temporarily disabled. Wait for the
      // mapper to select another meso goal, then plan its meso path.
      if(goal_.meso_node_id==mission_meso_goal_id_) return;
      target_micro_sequence_.clear();
      target_micro_index_=0;
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      state_started_at_=now;
      if(!planPath(true)){
        mission_meso_goal_id_=-1;
        travelling_to_meso_goal_=false;
      }
      return;

#if 0
      // Previous behavior: visit all micro-node camera poses after reaching
      // their parent meso node. Remove this #if 0 block to restore it.
      if(travelling_to_meso_goal_){
        navigation_state_=NavigationState::WAITING_FOR_PLAN;
        state_started_at_=now;
        travelling_to_meso_goal_=false;
        if(!planPath(false)){
          target_micro_sequence_.clear();
          target_micro_index_=0;
          mission_meso_goal_id_=-1;
        }
        return;
      }
      if((now-state_started_at_).toSec()<std::max(0.0,capture_stop_duration_)) return;
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      state_started_at_=now;
      ++target_micro_index_;
      if(target_micro_index_<target_micro_sequence_.size()){
        if(!planPath(false)){
          target_micro_sequence_.clear();
          target_micro_index_=0;
          mission_meso_goal_id_=-1;
        }
      }else{
        target_micro_sequence_.clear();
        target_micro_index_=0;
        mission_meso_goal_id_=-1;
        planPath(true);
      }
      return;
#endif
    }
    navigation_state_=NavigationState::WAITING_FOR_PLAN;
    planPath();
  }

  void finishMesoGoal(const ros::Time& now,
                       geometry_msgs::Twist& command){
    if(!go_home_active_ && travelling_to_meso_goal_ &&
       mission_meso_goal_id_>=0 &&
       mission_meso_goal_id_!=last_notified_meso_goal_id_){
      std_msgs::Int64 reached;
      reached.data=mission_meso_goal_id_;
      meso_goal_reached_pub_.publish(reached);
      last_notified_meso_goal_id_=mission_meso_goal_id_;
      logDecision("goal reached: meso_id="+
          std::to_string(mission_meso_goal_id_)+
          "; published reached_meso_goal and zero command");
    }
    command=geometry_msgs::Twist();
    preserveCurrentPathAsPrevious();
    path_.clear();
    smoothed_path_.clear();
    reference_path_.clear();
    publishMesoPathIds();
    waypoint_=0;
    rotate_and_go_target_index_=0;
    rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;
    publishPathMarker(true);
    publishReferencePathMarker(true);
    navigation_state_=NavigationState::CAPTURE_STOP;
    state_started_at_=now;
    if(go_home_active_){
      go_home_active_=false;
      go_home_completed_=true;
      zero_command_started_at_=ros::Time();
      ROS_WARN("go_home_when_stopped: global origin reached; holding zero "
               "velocity command");
      logDecision("go_home completed: global origin reached; hold zero command");
    }
  }

  void finishLocalStep(geometry_msgs::Twist& command){
    logDecision("subgoal reached: clear local path, publish zero command, "
                "and wait for the next local_step plan");
    command=geometry_msgs::Twist();
    preserveCurrentPathAsPrevious();
    path_.clear();
    smoothed_path_.clear();
    reference_path_.clear();
    waypoint_=0;
    rotate_and_go_target_index_=0;
    rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;
    local_step_final_subgoal_=false;
    local_step_direct_final_path_active_=false;
    local_step_search_rotation_=false;
    local_step_planning_start_id_=-1;
    resetPid();
    publishMesoPathIds();
    publishPathMarker(true);
    publishReferencePathMarker(true);
    navigation_state_=NavigationState::WAITING_FOR_PLAN;
  }

  void controlRotateAndGo(const ros::Time& now,
                          const geometry_msgs::Point& current,
                          double current_yaw){
    geometry_msgs::Twist command;
    if(path_.empty() || rotate_and_go_target_index_>=path_.size()){
      publishCommand(command);
      return;
    }

    const std::size_t target_index=rotate_and_go_target_index_;
    const bool final_target=target_index+1>=path_.size();
    const geometry_msgs::Pose& target=path_[target_index].pose;
    const double position_error=distance3D(current,target.position);
    const double active_position_tolerance=
        meso_path_planning_mode_=="local_step" &&
        !local_step_final_subgoal_
        ?waypoint_tolerance_sub_:waypoint_tolerance_;
    const bool position_reached=positionReachedAfterConvergence(
        target.position,position_error,rotate_waypoint_progress_,
        active_position_tolerance);
    const auto finalYawPhase=[&](){
      return goal_.has_intermediate_yaw &&
             !intermediate_goal_yaw_completed_
          ?RotateAndGoPhase::ROTATE_TO_INTERMEDIATE_YAW
          :RotateAndGoPhase::ROTATE_TO_FINAL_YAW;
    };

    const auto stagedYawRate=[&](double absolute_yaw_error){
      if(absolute_yaw_error>
         std::max(0.0,rotate_and_go_full_yaw_rate_error_))
        return std::min(max_yaw_rate_,
            std::max(0.0,rotate_and_go_yaw_rate_));
      if(absolute_yaw_error>
         std::max(0.0,rotate_and_go_medium_yaw_rate_error_))
        return std::min(max_yaw_rate_,
            std::max(0.0,rotate_and_go_medium_yaw_rate_));
      if(absolute_yaw_error>
         std::max(0.0,rotate_and_go_yaw_stop_error_))
        return std::min(max_yaw_rate_,
            std::max(0.0,rotate_and_go_fine_yaw_rate_));
      return 0.0;
    };

    const auto rotationCommand=[&](double desired_yaw){
      const double yaw_error=normalizeAngle(desired_yaw-current_yaw);
      const double yaw_rate=stagedYawRate(std::abs(yaw_error));
      command.angular.z=yaw_error>=0.0?yaw_rate:-yaw_rate;
      command.linear.x=0.0;
      command.linear.y=0.0;
      command.linear.z=0.0;
      filtered_linear_x_=0.0;
      filtered_linear_x_initialized_=false;
      return yaw_error;
    };

    // If the selected start node already contains the vehicle, regard it as
    // reached and perform the required turn toward the following node.
    if(rotate_and_go_phase_==RotateAndGoPhase::ROTATE_TO_TARGET &&
       position_reached){
      rotate_and_go_phase_=final_target
        ?finalYawPhase()
          :RotateAndGoPhase::ROTATE_TO_NEXT;
      resetPid();
    }

    if(rotate_and_go_phase_==RotateAndGoPhase::ROTATE_TO_TARGET){
      const double dx=target.position.x-current.x;
      const double dy=target.position.y-current.y;
      const double desired_yaw=std::hypot(dx,dy)>1.0e-6
          ?std::atan2(dy,dx):current_yaw;
      const double yaw_error=rotationCommand(desired_yaw);
      if(std::abs(yaw_error)<
         std::max(0.0,rotate_and_go_blend_start_yaw_)){
        rotate_and_go_travel_yaw_=desired_yaw;
        rotate_and_go_phase_=RotateAndGoPhase::GO_TO_TARGET;
        resetPid();
      }
      publishCommand(command);
      return;
    }

    if(rotate_and_go_phase_==RotateAndGoPhase::GO_TO_TARGET){
      if(position_reached){
        rotate_and_go_phase_=final_target
            ?finalYawPhase()
            :RotateAndGoPhase::ROTATE_TO_NEXT;
        resetPid();
      }else{
        const double dx=target.position.x-current.x;
        const double dy=target.position.y-current.y;
        const double planar_distance=std::hypot(dx,dy);
        const double desired_yaw=planar_distance>1.0e-6
            ?std::atan2(dy,dx):current_yaw;
        const double yaw_error=normalizeAngle(desired_yaw-current_yaw);

        // Return to pure rotation when the waypoint direction leaves the
        // forward 30-degree range. Path-line deviation is not used here.
        if(std::abs(yaw_error)>
               std::max(0.0,rotate_and_go_rotate_return_yaw_)){
          rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;
          resetPid();
          rotationCommand(desired_yaw);
          publishCommand(command);
          return;
        }

        const double z_error=target.position.z-current.z;
        const double absolute_yaw_error=std::abs(yaw_error);
        double staged_forward_speed=0.0;
        if(absolute_yaw_error<
           std::max(0.0,rotate_and_go_full_forward_yaw_))
          staged_forward_speed=rotate_and_go_forward_speed_;
        else if(absolute_yaw_error<
                std::max(0.0,rotate_and_go_slow_forward_yaw_))
          staged_forward_speed=rotate_and_go_medium_forward_speed_;
        else if(absolute_yaw_error<=
                std::max(0.0,rotate_and_go_forward_stop_yaw_))
          staged_forward_speed=rotate_and_go_slow_forward_speed_;
        command.linear.x=planar_distance>1.0e-6
            ?std::min(max_linear_speed_,
                std::max(0.0,staged_forward_speed)):0.0;
        command.linear.y=0.0;
        const double fixed_vertical_speed=std::min(max_linear_speed_,
            std::max(0.0,rotate_and_go_vertical_speed_));
        command.linear.z=absolute_yaw_error<=
                std::max(0.0,rotate_and_go_forward_stop_yaw_) &&
            std::abs(z_error)>1.0e-6
            ?(z_error>0.0?fixed_vertical_speed:-fixed_vertical_speed)
            :0.0;
        const double yaw_rate=stagedYawRate(absolute_yaw_error);
        command.angular.z=yaw_error>=0.0?yaw_rate:-yaw_rate;
        const double linear_norm=std::hypot(command.linear.x,command.linear.z);
        if(linear_norm>max_linear_speed_ && linear_norm>1.0e-9){
          const double scale=max_linear_speed_/linear_norm;
          command.linear.x*=scale;
          command.linear.z*=scale;
        }
        publishCommand(command);
        return;
      }
    }

    if(rotate_and_go_phase_==RotateAndGoPhase::ROTATE_TO_NEXT){
      const auto& next=path_[target_index+1].pose.position;
      const double desired_yaw=std::atan2(
          next.y-target.position.y,next.x-target.position.x);
      const double yaw_error=rotationCommand(desired_yaw);
      if(std::abs(yaw_error)<
         std::max(0.0,rotate_and_go_blend_start_yaw_)){
        ++rotate_and_go_target_index_;
        rotate_and_go_travel_yaw_=desired_yaw;
        rotate_and_go_phase_=RotateAndGoPhase::GO_TO_TARGET;
        resetPid();
      }
      publishCommand(command);
      return;
    }

    if(rotate_and_go_phase_==RotateAndGoPhase::ROTATE_TO_INTERMEDIATE_YAW){
      const double yaw_error=rotationCommand(goal_.intermediate_yaw);
      if(std::abs(yaw_error)<=
         std::max(0.0,rotate_and_go_yaw_stop_error_)){
        intermediate_goal_yaw_completed_=true;
        rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_FINAL_YAW;
        resetPid();
      }
      publishCommand(command);
      return;
    }

    // The vehicle may drift outside the position tolerance after entering
    // ROTATE_TO_FINAL_YAW. Correct the final position first instead of
    // remaining stopped with an already-small final-yaw error.
    if(!position_reached){
      const double dx=target.position.x-current.x;
      const double dy=target.position.y-current.y;
      const double planar_distance=std::hypot(dx,dy);
      const double position_yaw=planar_distance>1.0e-6
          ?std::atan2(dy,dx):current_yaw;
      const double yaw_error=normalizeAngle(position_yaw-current_yaw);
      const double absolute_yaw_error=std::abs(yaw_error);
      const double yaw_rate=stagedYawRate(absolute_yaw_error);
      command.angular.z=yaw_error>=0.0?yaw_rate:-yaw_rate;
      command.linear.x=
          planar_distance>1.0e-6 &&
          absolute_yaw_error<=
              std::max(0.0,rotate_and_go_forward_stop_yaw_)
          ?std::min(max_linear_speed_,
              std::max(0.0,rotate_and_go_final_position_speed_))
          :0.0;
      const double z_error=target.position.z-current.z;
      command.linear.z=
          std::abs(z_error)>1.0e-6 &&
          absolute_yaw_error<=
              std::max(0.0,rotate_and_go_forward_stop_yaw_)
          ?(z_error>0.0?1.0:-1.0)*std::min(max_linear_speed_,
              std::max(0.0,rotate_and_go_final_vertical_speed_))
          :0.0;
      const double linear_norm=std::hypot(command.linear.x,command.linear.z);
      if(linear_norm>max_linear_speed_ && linear_norm>1.0e-9){
        const double scale=max_linear_speed_/linear_norm;
        command.linear.x*=scale;
        command.linear.z*=scale;
      }
      publishCommand(command);
      return;
    }

    const double final_yaw=yawOf(target.orientation);
    const double yaw_error=rotationCommand(final_yaw);
    if(std::abs(yaw_error)<=
       std::max(0.0,rotate_and_go_yaw_stop_error_))
      finishMesoGoal(now,command);
    publishCommand(command);
  }

  void control(const ros::TimerEvent&){
    const ros::Time now=ros::Time::now();
    if(startupActive(now)){
      waiting_rotation_started_at_=ros::Time();
      geometry_msgs::Twist command;
      const double switch_period=std::max(startup_vertical_switch_period_,0.01);
      const int phase=static_cast<int>(
          std::floor((now-node_started_at_).toSec()/switch_period));
      const double vertical_speed=std::min(max_linear_speed_,
          std::max(0.0,startup_vertical_speed_));
      command.linear.z=(phase%2==0)?vertical_speed:-vertical_speed;
      publishCommand(command);
      return;
    }
    if(odometryTimedOut(now)){
      waiting_rotation_started_at_=ros::Time();
      enterOdometryTimeout();
      publishCommand(geometry_msgs::Twist(),true);
      return;
    }
    if(kinematic_recovery_active_){
      waiting_rotation_started_at_=ros::Time();
      geometry_msgs::Twist command;
      command.angular.z=std::max(0.0,kinematic_recovery_yaw_rate_);
      publishCommand(command);
      return;
    }
    if(connectivity_recovery_active_){
      waiting_rotation_started_at_=ros::Time();
      if(!have_odom_ || !have_camera_pose_){
        publishCommand(geometry_msgs::Twist(),true);
        return;
      }
      geometry_msgs::Twist command;
      const double horizontal=std::hypot(
          connectivity_recovery_direction_.x,
          connectivity_recovery_direction_.y);
      double yaw_error=0.0;
      if(horizontal>1.0e-6){
        const double desired_yaw=std::atan2(
            connectivity_recovery_direction_.y,
            connectivity_recovery_direction_.x);
        yaw_error=normalizeAngle(desired_yaw-
            cameraForwardYaw(camera_pose_.pose.orientation));
        if(std::abs(yaw_error)>=std::max(0.0,yaw_command_deadband_)){
          const double yaw_rate=std::min(max_yaw_rate_,
              std::max(0.0,connectivity_recovery_yaw_rate_));
          command.angular.z=yaw_error>0.0?yaw_rate:-yaw_rate;
        }
      }
      if(horizontal<=1.0e-6 ||
         std::abs(yaw_error)<=
             std::max(0.0,connectivity_recovery_yaw_tolerance_)){
        const double switch_period=std::max(
            0.01,connectivity_recovery_switch_period_);
        const double elapsed=connectivity_recovery_started_at_.isZero()
            ?0.0:(now-connectivity_recovery_started_at_).toSec();
        const double direction_sign=
            static_cast<int>(std::floor(std::max(0.0,elapsed)/
                                        switch_period))%2==0?1.0:-1.0;
        const double speed=std::min(max_linear_speed_,
            std::max(0.0,connectivity_recovery_speed_));
        command.linear.x=direction_sign*speed*horizontal;
        command.linear.z=direction_sign*speed*
            connectivity_recovery_direction_.z;
      }
      publishCommand(command);
      return;
    }
    if(!inputsFresh(now)){
      waiting_rotation_started_at_=ros::Time();
      recordZeroDecision("required mapper/controller input is unavailable");
      publishCommand(geometry_msgs::Twist(),true);return;
    }
    const geometry_msgs::Point current=camera_pose_.pose.position;
    const double current_yaw=cameraForwardYaw(camera_pose_.pose.orientation);
    if(local_step_search_rotation_){
      geometry_msgs::Twist command;
      // A missing local-step candidate means that another viewing direction
      // must be searched. Rotate continuously in a fixed direction instead
      // of stopping at, or steering toward, the final-goal bearing.
      command.angular.z=std::min(max_yaw_rate_,
          std::max(0.0,local_step_search_yaw_rate_));
      publishCommand(command);
      return;
    }
    if(navigation_state_!=NavigationState::FOLLOWING||
       path_.empty()||smoothed_path_.empty()){
      if(waiting_rotation_started_at_.isZero())
        waiting_rotation_started_at_=now;
      geometry_msgs::Twist waiting_command;
      if(waitingBacktrackCommand(waiting_command)){
        publishCommand(waiting_command);
        return;
      }
      waiting_command.angular.z=std::max(-max_yaw_rate_,std::min(
          max_yaw_rate_,waiting_yaw_rate_));
      publishCommand(waiting_command);return;
    }
    waiting_rotation_started_at_=ros::Time();
    const geometry_msgs::Pose& goal_pose=smoothed_path_.back();
    const double goal_position_error=distance3D(current,goal_pose.position);
    const double active_goal_tolerance=
        meso_path_planning_mode_=="local_step" &&
        !local_step_final_subgoal_
        ?waypoint_tolerance_sub_:waypoint_tolerance_;
    const bool goal_position_reached=positionReachedAfterConvergence(
        goal_pose.position,goal_position_error,final_goal_progress_,
        active_goal_tolerance);
    if(go_home_active_ && goal_position_reached){
      geometry_msgs::Twist command;
      finishMesoGoal(now,command);
      publishCommand(command,true);
      return;
    }
    double dt=1.0/std::max(cmd_vel_update_rate_,1.0);
    if(!last_control_time_.isZero())
      dt=std::max(0.001,std::min((now-last_control_time_).toSec(),0.20));
    last_control_time_=now;
    if(meso_path_planning_mode_=="local_step" &&
       !local_step_final_subgoal_ &&
       goal_position_reached){
      geometry_msgs::Twist command;
      finishLocalStep(command);
      publishCommand(command);
      return;
    }
    if(velocity_control_mode_=="rotate_and_go"){
      controlRotateAndGo(now,current,current_yaw);
      return;
    }
    while(waypoint_+1<smoothed_path_.size() &&
          positionReachedAfterConvergence(
              smoothed_path_[waypoint_].position,
              distance3D(current,smoothed_path_[waypoint_].position),
              pid_waypoint_progress_,active_goal_tolerance)){
      ++waypoint_;
      resetPid();
      last_control_time_=now;
    }
    geometry_msgs::Pose target_pose=smoothed_path_[waypoint_];
    PathTrackingResult tracking;
    if(pathTrackingResult(current,tracking)){
      target_pose=tracking.lookahead_pose;
      waypoint_=std::max(waypoint_,tracking.next_waypoint);
      const double tolerance=std::max(0.0,path_lateral_error_tolerance_);
      ROS_DEBUG_STREAM_THROTTLE(
          std::max(0.0,path_lateral_error_log_period_),
          "path_tracking lateral_error=" << tracking.lateral_error
          << " m signed_error=" << tracking.signed_lateral_error
          << " m tolerance=" << tolerance
          << " m within_tolerance="
          << (tracking.lateral_error<=tolerance?"true":"false"));
    }
    const bool final_waypoint=waypoint_+1>=smoothed_path_.size();
    geometry_msgs::Twist command;
    double yaw_error=0.0;
    if(!final_waypoint||!goal_position_reached){
      const double dx=target_pose.position.x-current.x;
      const double dy=target_pose.position.y-current.y;
      const double body_x=std::cos(current_yaw)*dx+std::sin(current_yaw)*dy;
      const double planar_distance=std::hypot(dx,dy);
      const double desired_yaw=planar_distance>1e-6
          ?std::atan2(dy,dx):current_yaw;
      yaw_error=normalizeAngle(desired_yaw-current_yaw);
      double forward_error=body_x;
      if(travelling_to_meso_goal_){
        const double heading_scale=std::max(
            std::max(0.0,std::min(1.0,meso_min_forward_heading_scale_)),
            std::cos(yaw_error));
        forward_error=planar_distance*heading_scale;
      }
      command.linear.x=pidCommand(forward_error,linear_pid_,linear_pid_kp_,
          linear_pid_ki_,linear_pid_kd_,dt);
      command.linear.y=0.0;
      command.linear.z=pidCommand(target_pose.position.z-current.z,
          vertical_pid_,vertical_pid_kp_,vertical_pid_ki_,vertical_pid_kd_,dt);
      command.angular.z=pidCommand(yaw_error,yaw_pid_,yaw_pid_kp_,
          yaw_pid_ki_,yaw_pid_kd_,dt);
      command.linear.x=std::max(0.0,std::min(max_linear_speed_,command.linear.x));
      command.linear.x=filterLinearCommand(command.linear.x);
      const double linear_norm=std::hypot(command.linear.x,command.linear.z);
      if(linear_norm>max_linear_speed_&&linear_norm>1e-9){
        const double scale=max_linear_speed_/linear_norm;
        command.linear.x*=scale;
        command.linear.z*=scale;
      }
    }else{
      command.linear.x=0.0;
      filtered_linear_x_=0.0;
      filtered_linear_x_initialized_=false;
      const double desired_yaw=goal_.has_intermediate_yaw &&
          !intermediate_goal_yaw_completed_
          ?goal_.intermediate_yaw:yawOf(goal_pose.orientation);
      yaw_error=normalizeAngle(desired_yaw-current_yaw);
      command.angular.z=pidCommand(yaw_error,yaw_pid_,yaw_pid_kp_,
          yaw_pid_ki_,yaw_pid_kd_,dt);
      if(goal_.has_intermediate_yaw &&
         !intermediate_goal_yaw_completed_ &&
         std::abs(yaw_error)<=goal_yaw_tolerance_){
        intermediate_goal_yaw_completed_=true;
        resetPid();
      }
    }
    command.angular.z=std::abs(yaw_error)<std::max(0.0,yaw_command_deadband_)
        ?0.0:std::max(-max_yaw_rate_,std::min(max_yaw_rate_,command.angular.z));
    const bool goal_attitude_reached =
        (!goal_.has_intermediate_yaw || intermediate_goal_yaw_completed_) &&
        yawDifference(current_yaw,yawOf(goal_pose.orientation))<=
        goal_yaw_tolerance_;
    if(goal_position_reached&&goal_attitude_reached){
      finishMesoGoal(now,command);
    }
    publishCommand(command);
  }
};

int main(int argc,char** argv){ros::init(argc,argv,"gng_astar_controller");GngAStarController node;ros::spin();return 0;}
