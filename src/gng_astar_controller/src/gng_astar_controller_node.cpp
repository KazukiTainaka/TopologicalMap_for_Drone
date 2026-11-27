#include <ros/ros.h>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <gng_mapper/ExplorationGoal.h>
#include <gng_mapper/HierarchicalMapState.h>
#include <gng_mapper/TopologicalGraph.h>
#include <std_msgs/Int64.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/String.h>
#include <std_msgs/Int64MultiArray.h>
#include <tf2/utils.h>
#include <visualization_msgs/Marker.h>
#include "saved_topological_map.hpp"
#include "capture_route_planner.hpp"
#include <functional>
#include <map>
#include <atomic>
#include <thread>
#include <gng_mapper/capture_mode.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cerrno>
#include <fstream>
#include <iomanip>
#include <limits>
#include <queue>
#include <sstream>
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
constexpr bool kUpAndDownForSim = true;  // シミュレーション初期化時のみ上下運動する
constexpr double kSimVerticalSwitchPeriod = 3.0;  // 上昇・下降の切替時間[s]
constexpr double kSimVerticalSpeed = 0.1;  // 初期化時の上下速度[m/s]
constexpr double kAltitudeSwaySwitchPeriodSec = 3.0;  // 上下切替周期[s]
constexpr double kAltitudeSwaySpeed = 0.1;  // linear.zへ加える上下速度[m/s]
constexpr bool kKinematicModelCompare = false;  // 指令値と実運動の比較による停滞復旧を有効化するか
constexpr bool kGoHomeWhenStopped = true;  // 全ゼロ指令継続時にglobal原点へ帰還するか
constexpr double kGoHomeStoppedDurationSec = 10.0;  // 帰還を開始する全ゼロ継続時間[s]
constexpr bool kLogDecision = true;  // 意思決定をgng_logへ保存するか
constexpr bool kNavigationTimeLimitEnabled = false;  // 通常探索の目標に制限時間を設けるか
constexpr bool kSecondCaptureFlight = gng_capture_mode::kSecondCaptureFlight;
constexpr const char kSavedMapPath[] =
    "/home/kazuki/kalibr_ws/graph_archive/gng_topological_map_state.txt";  // Mapperの地図保存先と合わせる
}

class GngAStarController {
public:
  // 初期化：モードと速度上限を検証し、Mapperの同期グラフ・目標、
  // カメラ姿勢、Odometryを購読する。経路監視・指令再計算・指令配信は
  // それぞれ独立したタイマーで実行される。
  GngAStarController() {
    initializeDecisionLog();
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
    if(controller_mode_config::kSecondCaptureFlight)
      velocity_control_mode_="rotate_and_go";
    node_started_at_=ros::Time::now();
    logDecision(std::string("startup: path_mode=")+meso_path_planning_mode_+
        ", velocity_mode="+velocity_control_mode_+
        ", altitude_sway="+(controller_mode_config::kAltitudeSway?"true":"false")+
        ", kinematic_model_compare="+
        (controller_mode_config::kKinematicModelCompare?"true":"false")+
        ", go_home_when_stopped="+
        (controller_mode_config::kGoHomeWhenStopped?"true":"false"));

    if(controller_mode_config::kSecondCaptureFlight){
      std::string error;
      saved_map_loaded_=loadSavedTopologicalMap(
          controller_mode_config::kSavedMapPath,saved_map_,error);
      if(saved_map_loaded_){
        meso_graph_=saved_map_.meso;
        have_meso_=true;
        ROS_INFO_STREAM("2nd_capture_flight: loaded saved topological map: "
            << controller_mode_config::kSavedMapPath << " meso="
            << saved_map_.meso.nodes.size() << " macro="
            << saved_map_.macro.nodes.size() << " micro="
            << saved_map_.micro.nodes.size());
        logDecision("2nd_capture_flight: saved map loaded; waiting for pose");
      }else{
        ROS_ERROR_STREAM("2nd_capture_flight: " << error
            << "; keeping zero velocity");
        logDecision("2nd_capture_flight: map load failed: "+error);
      }
    }else{
      map_state_sub_ = nh_.subscribe("/gng_mapper/hierarchical_map_state", 1,
          &GngAStarController::mapStateCallback, this);
    }
    camera_pose_sub_ = nh_.subscribe("/gng_mapper/current_camera_pose", 10,
        &GngAStarController::cameraPoseCallback, this);
    no_odomimu_sub_ = nh_.subscribe("/gng_mapper/no_odomimu", 1,
        &GngAStarController::noOdomimuCallback, this);
    connectivity_recovery_direction_sub_ = nh_.subscribe(
        "/gng_mapper/connectivity_recovery_direction", 1,
        &GngAStarController::connectivityRecoveryDirectionCallback, this);
    tracking_ratio_sub_=nh_.subscribe("/gng_mapper/keyframe_tracking_ratio",1,
        &GngAStarController::trackingRatioCallback,this);
    unreachable_goal_pub_=nh_.advertise<std_msgs::Int64>(
        "/gng_astar_controller/unreachable_meso_goal",1);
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
    capture_turn_angles_pub_=nh_.advertise<std_msgs::String>(
        "/gng_astar_controller/capture_turn_angles",1,true);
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

  // ~GngAStarController：
  // 終了時、Mapperへ空の経路IDを送り、ゼロ速度を即時配信する。ROS終了時の通信配送は保証されない。
  ~GngAStarController() {
    meso_path_ids_pub_.publish(std_msgs::Int64MultiArray());
    publishCommand(geometry_msgs::Twist(),true);
  }

private:
  // 起動ごとに前回の記録を消し、今回の実行内のイベントだけを残す。
  void initializeDecisionLog() const {
    if(!controller_mode_config::kLogDecision) return;
    const std::string directory="/home/kazuki/kalibr_ws/gng_log";
    if(::mkdir(directory.c_str(),0755)!=0 && errno!=EEXIST){
      ROS_WARN_STREAM("Cannot create decision log directory: " << directory);
      return;
    }
    std::ofstream output(decision_log_file_.c_str(),std::ios::out|std::ios::trunc);
    if(!output) ROS_WARN_STREAM("Cannot initialize decision log: " << decision_log_file_);
  }

  // logDecision：
  // 意思決定ログが有効ならROS時刻と内容をファイル末尾に追記する。ディレクトリ作成・書込み失敗時は制御を止めず記録を省略する。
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
    // priority_queueの先頭が推定総コスト最小になるよう大小関係を反転する。
    bool operator<(const QueueEntry& other) const { return estimate > other.estimate; }
  };

  ros::NodeHandle nh_;  // ROS通信ハンドル
  ros::Subscriber map_state_sub_;  // メソ層グラフ・探索目標の同期状態購読
  ros::Subscriber camera_pose_sub_;  // 現在カメラ姿勢の購読
  ros::Subscriber no_odomimu_sub_;  // MapperからのOdometry途絶通知
  bool no_odomimu_ = true;  // Mapperから正常通知を受けるまで停止
  ros::Subscriber connectivity_recovery_direction_sub_;  // 低連結時の安全レイ方向購読
  ros::Subscriber tracking_ratio_sub_;  // Mapperのキーフレーム追跡率
  ros::Publisher unreachable_goal_pub_;  // 到達困難な最終目標の削除要求
  ros::Time high_tracking_ratio_since_, tracking_ratio_received_at_;
  int64_t tracking_ratio_goal_id_=-1, pending_unreachable_goal_id_=-1;
  double unreachable_tracking_ratio_threshold_=0.90;
  double unreachable_tracking_duration_=10.0;
  double tracking_ratio_timeout_=0.5;
  ros::Publisher cmd_vel_pub_;  // 飛行速度指令の配信
  ros::Publisher path_marker_pub_;  // RViz用計画経路の配信
  ros::Publisher reference_path_marker_pub_;  // RViz用gentle_turn基準経路の配信
  ros::Publisher meso_goal_reached_pub_;  // メソ層目標到達通知の配信
  ros::Publisher new_meso_goal_request_pub_;  // メソ層目標再選択要求の配信
  ros::Publisher meso_path_ids_pub_;  // 採用したメソ層経路ID列の配信
  ros::Publisher capture_turn_angles_pub_;  // 入退エッジ別の水平旋回角リスト
  ros::Timer replan_timer_;  // 経路計画監視タイマー
  ros::Timer command_update_timer_;  // 速度指令再計算タイマー
  ros::Timer cmd_vel_publish_timer_;  // 速度指令配信タイマー
  ros::Timer kinematic_compare_timer_;  // 指令値と実運動の1秒比較タイマー
  gng_mapper::TopologicalGraph meso_graph_;  // 最新のメソ層グラフ
  SavedTopologicalMap saved_map_;  // 読み込んだmicro・meso・macroの静的地図
  bool saved_map_loaded_ = false;  // 保存地図の検証・読込に成功したか
  CaptureRoutePlanner capture_planner_;
  struct CaptureLeg {
    std::vector<int64_t> ids;
    int64_t micro_id=-1;
    double yaw=0.0;
    bool home=false;
  };
  std::vector<CaptureLeg> capture_legs_;
  std::size_t capture_leg_index_=0;
  std::unordered_set<int64_t> capture_completed_micro_ids_;
  bool capture_planned_=false;
  bool capture_completed_=false;
  bool capture_plan_failed_=false;
  double capture_turn_cost_weight_=3.0;  // [m/rad] 旋回の重み
  double capture_origin_tolerance_=0.5;  // [m] 原点帰還の位置許容誤差
  gng_mapper::ExplorationGoal goal_;  // 最新の探索目標
  uint64_t latest_map_state_revision_ = 0;  // 最新同期状態の更新番号
  geometry_msgs::PoseStamped camera_pose_;  // 制御に使う現在カメラ姿勢
  bool have_meso_ = false;  // メソ層グラフを受信済みか
  bool have_goal_ = false;  // 探索目標を受信済みか
  bool have_camera_pose_ = false;  // 現在カメラ姿勢を受信済みか
  bool ever_received_camera_pose_ = false;  // Mapperから有効な姿勢を受信したか
  bool sim_initialization_completed_ = false;  // 上下動の初期化期間を完了したか
  bool odometry_timed_out_ = false;  // odometry途絶中か
  bool connectivity_recovery_active_ = false;  // 低連結時の前後往復動作中か
  geometry_msgs::Vector3 connectivity_recovery_direction_;  // 世界座標系の安全レイ単位方向
  ros::Time connectivity_recovery_started_at_;  // 現在の往復動作開始時刻
  ros::Time waiting_rotation_started_at_;  // 経路待機の間欠旋回開始時刻
  ros::Time kinematic_recovery_started_at_;  // 停滞復旧の間欠旋回開始時刻
  ros::Time in_place_rotation_started_at_;  // 共通その場旋回周期の開始時刻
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
  int64_t mission_meso_goal_id_ = -1;  // 現在飛行中のメソ層目標ID
  bool travelling_to_meso_goal_ = false;  // メソ層目標へ移動中か
  bool local_step_final_subgoal_ = false;  // local_stepの現在区間が最終目標へ到達するか
  bool local_step_direct_final_path_active_ = false;  // 最終目標までのA*経路を固定追従中か
  bool local_step_search_rotation_ = false;  // local_step候補探索のため目標方向へ旋回中か
  bool intermediate_goal_yaw_completed_ = false;  // 最終位置で画角内ノード最少方向を経由済みか
  int64_t local_step_planning_start_id_ = -1;  // 現在のlocal_step経路を計画した最近傍メソ層ノードID
  std::unordered_set<int64_t> selected_local_subgoal_ids_;  // 現最終目標で選択済みの局所サブゴールID
  int64_t active_local_subgoal_id_ = -1;  // 到達時に履歴へ追加するサブゴール
  int64_t last_notified_meso_goal_id_ = -1;  // 最後に到達通知したメソ層ID
  int64_t unavailable_goal_notification_id_ = -1;  // 消失通知済みのメソ層目標ID
  std::size_t waypoint_ = 0;  // 現在追従中の平滑化ウェイポイント番号
  enum class RotateAndGoPhase {
    ROTATE_TO_TARGET, GO_TO_TARGET, ROTATE_TO_NEXT,
    ROTATE_TO_FINAL_YAW
  };
  RotateAndGoPhase rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;  // rotate_and_goの現在フェーズ
  std::size_t rotate_and_go_target_index_=0;  // rotate_and_goの現在目標番号
  double rotate_and_go_travel_yaw_=0.0;  // rotate_and_go区間の進行yaw
  bool final_position_reached_once_=false;  // 最終位置に一度到達したか
  enum class NavigationState {
    WAITING_FOR_PLAN, FOLLOWING, CAPTURE_STOP
  };
  NavigationState navigation_state_ = NavigationState::WAITING_FOR_PLAN;  // 現在の航法状態
  ros::Time state_started_at_;  // 現在状態へ遷移した時刻
  // Direct source-code settings (not ROS parameters).
  double max_linear_speed_ = 0.2;  // 並進速度上限[m/s]
  double max_yaw_rate_ = 0.2;  // yaw角速度上限[rad/s]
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
  double linear_command_filter_alpha_=0.25;  // 前進指令一次遅れ係数
  double filtered_linear_x_=0.0;  // 前回の平滑化済み前進指令
  bool filtered_linear_x_initialized_=false;  // 前進フィルタ初期化済みか
  double meso_min_forward_heading_scale_=0.15;  // 大yaw誤差時の最低前進倍率
  double yaw_command_deadband_ = 0.05;  // yaw指令の不感帯[rad]
  std::string velocity_control_mode_ = controller_mode_config::kVelocityControlMode;  // 速度制御モード
  double vel_pcontrol_linear_gain_ = 0.5;  // 位置誤差に対するPゲイン[1/s]
  double vel_pcontrol_angular_gain_ = 0.5;  // yaw誤差に対するPゲイン[1/s]
  double vel_pcontrol_min_linear_ = 0.05;  // 移動指令の最小速度[m/s]
  double vel_pcontrol_min_angular_ = 0.05;  // 旋回指令の最小角速度[rad/s]
  double force_left_yaw_threshold_ = 2.792526803190927;  // 正面から160度以上なら左旋回[rad]
  double rotate_and_go_forward_stop_yaw_ = 0.523598775598;  // 前進を止めるyaw誤差30度[rad]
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
  double local_step_max_node_distance_ = 5.0;  // local_step候補の最大距離（以下）[m]
  double local_step_direct_goal_distance_ = 3.0;  // 最終目標へ直接A*を行う距離閾値[m]
  double local_step_direct_goal_half_angle_ = 0.7853981633974483;  // 直接A*を許可する前方半角[rad]
  double waypoint_tolerance_ = 0.3;  // メソ層・中間ノードの位置到達許容値[m]
  double waypoint_tolerance_sub_ = 0.4;  // local_stepサブゴールの位置到達許容値[m]
  double goal_position_tolerance_ = 0.5;  // 最終目標の位置到達許容値[m]
  double final_position_correction_max_speed_=0.05;  // 最終姿勢中の前後・左右速度上限[m/s]
  double vertical_error_deadband_ = 0.2;  // 高度誤差不感帯[m]
  double goal_yaw_tolerance_ = 0.3;  // マイクロ層撮影姿勢のyaw到達許容値[rad]
  double replan_rate_=5.0;  // 経路計画状態の監視周波数[Hz]
  double cmd_vel_publish_rate_=20.0;  // 速度指令の配信周波数[Hz]
  double cmd_vel_update_rate_=5.0;  // 速度指令再計算周波数[Hz]
  double odometry_timeout_ = 5.0;  // odometry途絶判定時間[s]
  double navigation_time_limit_ = 120.0;  // 一目標への航法制限時間[s]
  double path_planning_timeout_=10.0;  // 経路未生成時の目標再選択要求時間[s]
  double waiting_backtrack_speed_=0.1;  // 経路待機中に直前経路を戻る速度[m/s]
  double waiting_backtrack_lookback_=0.5;  // 直前経路上の後退目標距離[m]
  double waiting_backtrack_yaw_tolerance_=0.7853981633974483;  // 後退を許可する姿勢誤差45度[rad]
  double connectivity_recovery_speed_=0.1;  // 低連結時の前後速度[m/s]
  double connectivity_recovery_switch_period_=3.0;  // 前進・後退の切替周期（往復6秒）[s]
  double connectivity_recovery_yaw_tolerance_=0.261799387799;  // 安全レイへ並進開始するyaw誤差[rad]
  double kinematic_compare_actual_ratio_=0.25;  // 停滞とみなす実変化/理想変化比
  int kinematic_compare_required_seconds_=10;  // 復旧旋回までの連続停滞秒数
  double kinematic_compare_min_translation_=0.02;  // 比較対象とする最低理想並進距離[m]
  double kinematic_compare_min_yaw_change_=0.02;  // 比較対象とする最低理想yaw変化量[rad]
  double intermittent_rotation_on_duration_=2.0;  // その場旋回する時間[s]
  double intermittent_rotation_stop_duration_=3.0;  // その場旋回後の停止時間[s]
  double cmd_vel_log_period_ = 0.2;  // 速度指令ログ間隔[s]
  ros::Time node_started_at_;  // Controller起動時刻
  ros::Time mission_started_at_;  // 現在の最終目標の受信時刻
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

  // distance3D：
  // 同一座標系にある二点のXYZ差から三次元ユークリッド距離を返す。副作用はない。
  static double distance3D(const geometry_msgs::Point& a, const geometry_msgs::Point& b) {
    return std::sqrt((a.x-b.x)*(a.x-b.x)+(a.y-b.y)*(a.y-b.y)+(a.z-b.z)*(a.z-b.z));
  }

  struct PathTrackingResult {
    geometry_msgs::Pose lookahead_pose;  // 経路上の先読み姿勢
    double signed_lateral_error = 0.0;  // 符号付き横偏差[m]
    double lateral_error = 0.0;  // 横偏差絶対値[m]
    std::size_t next_waypoint = 0;  // 次の経路点番号
  };

  // pathTrackingResult：
  // 現在位置から追従中以降の経路線分へXY平面で投影し、横偏差と符号を計算する。投影点から経路に沿って先読みした姿勢を返し、経路不足・有効線分なしならfalseを返す。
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
  // yawOf：
  // 姿勢メッセージから通常のyaw角を取り出す。光軸方向を使うcameraForwardYawとは意味が異なる。
  static double yawOf(const geometry_msgs::Quaternion& q) { return tf2::getYaw(q); }
  // normalizeAngle：
  // 入力角を2πずつ加減して[-π, π]へ正規化し、境界をまたぐ角度誤差の計算に使用する。
  static double normalizeAngle(double a) {
    constexpr double pi=3.14159265358979323846;
    while(a>pi) a-=2*pi;
    while(a<-pi) a+=2*pi;
    return a;
  }
  // 非ゼロ誤差をP制御し、速度の絶対値を指定範囲に制限する。
  // 到達判定や不感帯は呼出元で処理し、誤差ゼロの場合はゼロを返す。
  double vel_Pcontrol_linear(double target, double current) const {
    const double error=target-current;
    if(!std::isfinite(error) || std::abs(error)<1.0e-9) return 0.0;
    const double upper=std::max(0.0,max_linear_speed_);
    const double lower=std::min(upper,std::max(0.0,vel_pcontrol_min_linear_));
    const double speed=std::min(upper,std::max(lower,
        std::max(0.0,vel_pcontrol_linear_gain_)*std::abs(error)));
    return std::copysign(speed,error);
  }
  // yaw差を[-π,π]に正規化し、後方160度以上では左旋回を優先する。
  double vel_Pcontrol_angular(double target, double current) const {
    if(!std::isfinite(target) || !std::isfinite(current)) return 0.0;
    const double error=normalizeAngle(target-current);
    if(std::abs(error)<1.0e-9) return 0.0;
    const double upper=std::max(0.0,max_yaw_rate_);
    const double lower=std::min(upper,std::max(0.0,vel_pcontrol_min_angular_));
    const double speed=std::min(upper,std::max(lower,
        std::max(0.0,vel_pcontrol_angular_gain_)*std::abs(error)));
    if(std::abs(error)>=std::max(0.0,force_left_yaw_threshold_)) return speed;
    return std::copysign(speed,error);
  }
  // yawDifference：
  // 二つのyaw差を正規化し絶対値を返す。旋回方向を含まない最短角距離である。
  static double yawDifference(double a,double b){ return std::abs(normalizeAngle(a-b)); }
  // cameraForwardYaw：
  // カメラ光学座標の+Z軸を世界座標へ回転し、そのXY成分のatan2で視線方向yawを返す。入力はMapper配信のカメラ姿勢である。
  static double cameraForwardYaw(const geometry_msgs::Quaternion& q){
    // Camera optical coordinates use local +Z as the viewing direction.
    const double forward_x=2.0*(q.x*q.z+q.w*q.y);
    const double forward_y=2.0*(q.y*q.z-q.w*q.x);
    return std::atan2(forward_y,forward_x);
  }
  // quaternionFromYaw：
  // 指定yawからroll・pitchがゼロのROS姿勢を作る。経路方向や目標姿勢の表現に使用する。
  static geometry_msgs::Quaternion quaternionFromYaw(double yaw){
    geometry_msgs::Quaternion q;
    q.z=std::sin(0.5*yaw);
    q.w=std::cos(0.5*yaw);
    return q;
  }

  // notifyUnavailableMesoGoal：
  // 目標IDが同期mesoグラフにない場合、同じIDへの通知重複を抑えて到達通知トピックにIDを送り、Mapperに再選択を促す。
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
  // mapStateCallback：
  // 同期されたmesoグラフ・目標・revisionと受信時刻を更新する。目標がない場合は受信済みフラグを解除し、存在しない目標IDはMapperに通知する。
  void mapStateCallback(
      const gng_mapper::HierarchicalMapState::ConstPtr& msg){
    const ros::Time received_at=ros::Time::now();
    meso_graph_=msg->meso_graph;
    have_meso_=true;
    latest_map_state_revision_=msg->revision;

    // 経路ノードの位置は固定されても、障害物検出では削除され得る。
    // 欠損した経路上を飛行し続けないよう、グラフ受信時に即停止する。
    if(!path_.empty()){
      std::unordered_set<int64_t> active_nodes;
      for(const auto& node:meso_graph_.nodes) active_nodes.insert(node.id);
      bool valid=true;
      for(const auto& node:path_)
        if(node.id>=0 && active_nodes.count(node.id)==0){ valid=false; break; }
      for(std::size_t i=1;valid && i<path_.size();++i){
        const int64_t a=path_[i-1].id, b=path_[i].id;
        if(a<0 || b<0 || a==b) continue;
        const bool exists=std::any_of(meso_graph_.edges.begin(),meso_graph_.edges.end(),
          [a,b](const gng_mapper::GraphEdge& edge){
            return (edge.from_id==a && edge.to_id==b) ||
                   (edge.from_id==b && edge.to_id==a);
          });
        if(!exists) valid=false;
      }
      if(!valid){
        stopAndClearPath("planned meso node or edge removed; replan required");
        // 障害物で無効になった経路は待機中の後退にも再利用しない。
        previous_smoothed_path_.clear();
        navigation_state_=NavigationState::WAITING_FOR_PLAN;
        travelling_to_meso_goal_=false;
        logDecision("planned graph path invalidated; requesting replanning");
      }
    }

    if(!msg->has_exploration_goal){
      pending_unreachable_goal_id_=-1;
      high_tracking_ratio_since_=ros::Time(); tracking_ratio_goal_id_=-1;
      if(have_goal_) logDecision("goal cleared: synchronized state has no goal");
      have_goal_=false;
      return;
    }

    const auto& synchronized_goal=msg->exploration_goal;
    const bool goal_exists=std::any_of(
        meso_graph_.nodes.begin(),meso_graph_.nodes.end(),
        [&](const gng_mapper::GraphNode& node){
          return synchronized_goal.meso_node_id>=0 &&
              node.id==synchronized_goal.meso_node_id;
        });
    if(controller_mode_config::kUpAndDownForSim &&
       !controller_mode_config::kSecondCaptureFlight &&
       !sim_initialization_completed_ && goal_exists){
      sim_initialization_completed_=true;
      latest_command_=geometry_msgs::Twist();
      cmd_vel_pub_.publish(latest_command_);
      logDecision("up_and_down_for_sim completed: first valid meso goal received");
    }
    if(pending_unreachable_goal_id_>=0 &&
       synchronized_goal.meso_node_id!=pending_unreachable_goal_id_)
      pending_unreachable_goal_id_=-1;
    if(!have_goal_ || synchronized_goal.meso_node_id!=goal_.meso_node_id)
      mission_started_at_=received_at;
    const bool changed=!have_goal_ ||
        synchronized_goal.meso_node_id!=goal_.meso_node_id ||
        synchronized_goal.has_intermediate_yaw!=goal_.has_intermediate_yaw ||
        (synchronized_goal.has_intermediate_yaw &&
         std::abs(normalizeAngle(synchronized_goal.intermediate_yaw-
             goal_.intermediate_yaw))>1.0e-6);
    if(changed){
      high_tracking_ratio_since_=ros::Time(); tracking_ratio_goal_id_=-1;
      kinematic_underperformance_count_=0;
      path_planning_wait_started_at_=ros::Time();
      intermediate_goal_yaw_completed_=false;
      unavailable_goal_notification_id_=-1;
      logDecision("goal updated: meso_id="+
          std::to_string(synchronized_goal.meso_node_id));
    }
    goal_=synchronized_goal;
    have_goal_=true;

    if(!goal_exists) notifyUnavailableMesoGoal(goal_.meso_node_id);
  }
  void trackingRatioCallback(const std_msgs::Float32::ConstPtr& msg){
    const ros::Time now=ros::Time::now();
    const bool active=!controller_mode_config::kSecondCaptureFlight &&
        !no_odomimu_ && have_goal_ && travelling_to_meso_goal_ &&
        navigation_state_==NavigationState::FOLLOWING &&
        !final_position_reached_once_ && pending_unreachable_goal_id_<0;
    if(!active || !std::isfinite(msg->data) || msg->data<unreachable_tracking_ratio_threshold_ ||
       (!tracking_ratio_received_at_.isZero() &&
        (now-tracking_ratio_received_at_).toSec()>tracking_ratio_timeout_) ||
       (tracking_ratio_goal_id_>=0 && tracking_ratio_goal_id_!=goal_.meso_node_id))
      high_tracking_ratio_since_=ros::Time();
    tracking_ratio_received_at_=now;
    if(active && std::isfinite(msg->data) && msg->data>=unreachable_tracking_ratio_threshold_){
      if(high_tracking_ratio_since_.isZero()) high_tracking_ratio_since_=now;
      tracking_ratio_goal_id_=goal_.meso_node_id;
    }else tracking_ratio_goal_id_=-1;
  }

  void rejectUnreachableGoal(const char* reason){
    if(pending_unreachable_goal_id_>=0 || !have_goal_ || goal_.meso_node_id<0) return;
    pending_unreachable_goal_id_=goal_.meso_node_id;
    std_msgs::Int64 request; request.data=pending_unreachable_goal_id_;
    unreachable_goal_pub_.publish(request);
    logDecision("unreachable goal removal requested: meso_id="+
        std::to_string(request.data)+"; reason="+reason);
    ROS_WARN_STREAM("Unreachable goal " << request.data << ": " << reason << "; stopping and requesting removal");
    stopAndClearPath("unreachable goal detected");
    travelling_to_meso_goal_=false;
    navigation_state_=NavigationState::WAITING_FOR_PLAN;
    high_tracking_ratio_since_=ros::Time(); tracking_ratio_goal_id_=-1;
    kinematic_underperformance_count_=0;
  }
  void noOdomimuCallback(const std_msgs::Bool::ConstPtr& msg){
    const bool changed=no_odomimu_!=msg->data;
    no_odomimu_=msg->data;
    if(changed) logDecision(std::string("no_odomimu=")+
        (no_odomimu_?"true; stop and clear path":"false; resume after pose reception"));
    if(no_odomimu_){
      if(controller_mode_config::kSecondCaptureFlight){
        capture_planned_=false;
        capture_plan_failed_=false;
        capture_legs_.clear();
        capture_leg_index_=0;
      }
      have_camera_pose_=false;
      stopAndClearPath("no_odomimu=true");
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      travelling_to_meso_goal_=false;
    }
  }

  // cameraPoseCallback：
  // Mapperのcurrent_camera_poseを保存し、受信時刻と有効フラグを更新する。計画・制御で参照する現在位置および光軸方向の元となる。
  void cameraPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    if(!ever_received_camera_pose_){
      const auto& p=msg->pose.position;
      const auto& q=msg->pose.orientation;
      const double norm2=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
      if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
         !std::isfinite(norm2) || norm2<1e-12) return;
      ever_received_camera_pose_=true;
      if(controller_mode_config::kUpAndDownForSim){
        logDecision("up_and_down_for_sim: first camera pose received; waiting for a valid meso goal");
      }
    }
    // 途絶中にキューに残った姿勢を復帰後の姿勢として使わない。
    if(no_odomimu_) return;
    if(odometry_timed_out_){
      odometry_timed_out_=false;
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      logDecision("camera pose reception recovered; resuming planning");
    }
    camera_pose_=*msg;
    have_camera_pose_=true;
    camera_pose_received_at_=ros::Time::now();
  }
  // connectivityRecoveryDirectionCallback：
  // 受信ベクトルの大きさを調べ、非ゼロなら正規化して低連結復旧へ移る。開始時は経路を破棄し、ゼロベクトル受信時は復旧を終了して計画待ちへ戻す。
  void connectivityRecoveryDirectionCallback(
      const geometry_msgs::Vector3Stamped::ConstPtr& msg){
    if(controller_mode_config::kSecondCaptureFlight) return;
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

  // inputsFresh：
  // meso・目標・カメラ姿勢の受信とカメラ姿勢の鮮度を確認する。
  bool inputsFresh(const ros::Time& now) const {
    if(no_odomimu_||!have_meso_||!have_goal_||!have_camera_pose_) return false;
    // カメラ姿勢の受信が途切れた場合は停止する。
    if(odometry_timeout_>0.0 &&
       (now-camera_pose_received_at_).toSec()>odometry_timeout_){
      return false;
    }
    return true;
  }

  // odometryTimedOut：
  // 最後のOdometry受信時刻、未受信なら起動時刻からの経過が設定秒数を超えたか判定する。設定値が非正の場合はタイムアウトしない。
  bool odometryTimedOut(const ros::Time& now) const {
    if(odometry_timeout_<=0.0) return false;
    const ros::Time reference=have_camera_pose_?camera_pose_received_at_:node_started_at_;
    return !reference.isZero() &&
        (now-reference).toSec()>odometry_timeout_;
  }

  // 目標との三次元距離が許容値以内か判定する。
  bool positionReachedAfterConvergence(
      const geometry_msgs::Point& target,double error,
      ApproachProgress& progress,double tolerance){
    (void)target;
    (void)progress;
    return error<=std::max(0.0,tolerance);
  }

  // applyIntermittentInPlaceRotation：
  // 並進ゼロの旋回要求に設定された旋回・停止周期を適用する。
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
      logDecision("in-place rotation loop started: "+
          std::to_string(intermittent_rotation_on_duration_)+" s rotation / "+
          std::to_string(intermittent_rotation_stop_duration_)+" s stop; angular_z="+
          std::to_string(output.angular.z));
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

  // preserveCurrentPathAsPrevious：
  // 二点以上ある現在の平滑化経路を直前経路として保存する。経路不足なら既存の履歴を変更しない。
  void preserveCurrentPathAsPrevious(){
    if(smoothed_path_.size()>=2) previous_smoothed_path_=smoothed_path_;
  }

  // waitingBacktrackCommand：
  // 現在位置を直前経路へ三次元投影し、経路上の後方点を設定する。進行時の向きを保って後退する速度とyaw指令を生成し、履歴・姿勢不足や後退距離不足ならfalseを返す。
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
      if(std::abs(yaw_error)>=std::max(0.0,yaw_command_deadband_))
        command.angular.z=vel_Pcontrol_angular(forward_yaw,
            cameraForwardYaw(camera_pose_.pose.orientation));
    }
    if(horizontal<=1.0e-6 ||
       std::abs(yaw_error)<=std::max(0.0,waiting_backtrack_yaw_tolerance_)){
      const double speed=std::min(max_linear_speed_,
          std::max(0.0,waiting_backtrack_speed_));
      command.linear.x=-speed*horizontal/distance;
      command.linear.z=std::abs(dz)<std::max(0.0,vertical_error_deadband_)
          ?0.0:speed*dz/distance;
    }
    return true;
  }

  // resetPid：
  // 前進・高度・yaw PIDの積分・前回誤差等の内部状態を初期化する。目標や制御段階が変わる際の古い誤差の持越しを防ぐ。
  void resetPid(){
    linear_pid_=PIDState();
    vertical_pid_=PIDState();
    yaw_pid_=PIDState();
    last_control_time_=ros::Time();
  }

  // filterLinearCommand：
  // 要求前進速度に一次遅れを適用し、内部の前回指令を更新して返す。初回は前回値を初期化してから処理する。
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

  // pidCommand：
  // 誤差・PID状態・ゲイン・時間差からP、制限付きI、D成分を計算する。呼出元から渡された状態の積分値と前回誤差を更新する。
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

  // accumulateKinematicIdeal：
  // 最後に出力した速度と経過時間から理想並進量および理想yaw変化量を積算する。実姿勢との差を比較するためのモデルである。
  void accumulateKinematicIdeal(const ros::Time& now){
    if(!controller_mode_config::kKinematicModelCompare &&
       controller_mode_config::kSecondCaptureFlight) return;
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

  // resetKinematicComparison：
  // 理想運動の積分値、連続停滞カウント、復旧状態をリセットし、現在姿勢があれば次回比較の基準に保存する。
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

  // compareKinematicModel：
  // 有効時に1秒ごとに速度指令の理想変化と実際のカメラ姿勢変化を比較する。一定時間小さい変化が続けば復旧旋回を開始し、改善時は終了する。
  void compareKinematicModel(const ros::TimerEvent&){
    const ros::Time now=ros::Time::now();
    if(pending_unreachable_goal_id_>=0){
      std_msgs::Int64 request; request.data=pending_unreachable_goal_id_;
      unreachable_goal_pub_.publish(request);
      return;
    }
    const bool detect_goal_stall=!controller_mode_config::kSecondCaptureFlight &&
        !no_odomimu_ && have_goal_ && travelling_to_meso_goal_ &&
        navigation_state_==NavigationState::FOLLOWING && !final_position_reached_once_;
    if(detect_goal_stall && !high_tracking_ratio_since_.isZero() &&
       tracking_ratio_goal_id_==goal_.meso_node_id &&
       !tracking_ratio_received_at_.isZero() &&
       (now-tracking_ratio_received_at_).toSec()<=tracking_ratio_timeout_ &&
       (now-high_tracking_ratio_since_).toSec()>=unreachable_tracking_duration_){
      rejectUnreachableGoal("keyframe tracking ratio >= 0.90 for 10 seconds");
      return;
    }
    if(!detect_goal_stall && !controller_mode_config::kKinematicModelCompare){
      high_tracking_ratio_since_=ros::Time(); tracking_ratio_goal_id_=-1;
      resetKinematicComparison(now);
      return;
    }
    accumulateKinematicIdeal(now);
    if(odometryTimedOut(now) || !have_camera_pose_){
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

    ROS_DEBUG_STREAM("kinematic_model_compare ideal_translation="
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
         std::max(1,kinematic_compare_required_seconds_) && detect_goal_stall){
        rejectUnreachableGoal("kinematic response <= 25 percent for 10 seconds");
        resetKinematicComparison(now);
        return;
      }else if(kinematic_underperformance_count_>=
         std::max(1,kinematic_compare_required_seconds_) && controller_mode_config::kKinematicModelCompare){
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

  // publishActualCommand：
  // 保持された指令に必要なら高度揺動を加え、運動比較用状態とゼロ指令継続時間を更新して/cmd_velへ送る。条件を満たす全ゼロが続くと帰還モードを開始する。
  void publishActualCommand(const geometry_msgs::Twist& command){
    geometry_msgs::Twist output=command;
    const ros::Time now=ros::Time::now();
    if(no_odomimu_ || (controller_mode_config::kSecondCaptureFlight &&
        (!saved_map_loaded_ || capture_plan_failed_ || capture_completed_))){
      cmd_vel_pub_.publish(geometry_msgs::Twist());
      return;
    }
    if(controller_mode_config::kAltitudeSway &&
       !controller_mode_config::kSecondCaptureFlight){
      const double switch_period=std::max(
          controller_mode_config::kAltitudeSwaySwitchPeriodSec,0.01);
      const double elapsed=std::max(0.0,(now-node_started_at_).toSec());
      const int phase=static_cast<int>(std::floor(elapsed/switch_period));
      const double sway=(phase%2==0)
          ?controller_mode_config::kAltitudeSwaySpeed
          :-controller_mode_config::kAltitudeSwaySpeed;
      output.linear.z+=sway;
    }
    if(controller_mode_config::kKinematicModelCompare ||
       !controller_mode_config::kSecondCaptureFlight){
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
             !controller_mode_config::kSecondCaptureFlight &&
             !go_home_active_ && !go_home_completed_ && ros::ok() &&
             inputsFresh(now) &&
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

  // publishCommand：
  // 要求指令に間欠その場旋回の処理を適用し、配信タイマー用の最新値として保存する。immediateがtrueの場合はその場で配信する。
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

  // publishStoredCommand：
  // 配信タイマーごとに保持済み指令を送る。起動待機後のOdometry途絶や必須入力不足があればゼロへ上書きし、安全側で配信する。
  void publishStoredCommand(const ros::TimerEvent&){
    const ros::Time now=ros::Time::now();
    if(controller_mode_config::kUpAndDownForSim && !controller_mode_config::kSecondCaptureFlight && !sim_initialization_completed_){
      const double elapsed=std::max(0.0,(now-node_started_at_).toSec());
        geometry_msgs::Twist command;
        // 初回姿勢の受信後にVIOが途絶した場合、上下動より安全停止を優先する。
        if(!ever_received_camera_pose_ || (!no_odomimu_ && have_camera_pose_ && !odometryTimedOut(now))){
          const double period=std::max(0.01,controller_mode_config::kSimVerticalSwitchPeriod);
          command.linear.z=(static_cast<int>(std::floor(elapsed/period))%2==0?1.0:-1.0)*
              controller_mode_config::kSimVerticalSpeed;
        }
        cmd_vel_pub_.publish(command);
        return;
    }
    if(no_odomimu_){
      latest_command_=geometry_msgs::Twist();
      publishActualCommand(latest_command_);
      return;
    }
    if(odometryTimedOut(now)){
      recordZeroDecision("camera pose timeout while publishing stored command");
      latest_command_=geometry_msgs::Twist();
    }else if(!connectivity_recovery_active_ &&
             !kinematic_recovery_active_){
      if(!inputsFresh(now)){
        recordZeroDecision(
            "required mapper/controller input is unavailable");
        latest_command_=geometry_msgs::Twist();
      }
    }
    publishActualCommand(latest_command_);
  }

  // publishPathMarker：
  // 採用した追従経路をRVizのLINE_STRIPとして配信する。削除指定なら既存Markerを削除し、制御モードに応じて表示点列を選ぶ。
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
        if(controller_mode_config::kSecondCaptureFlight){
          for(std::size_t i=capture_leg_index_+1;i<capture_legs_.size();++i){
            for(const auto id:capture_legs_[i].ids){
              const auto it=capture_planner_.nodes.find(id);
              if(it!=capture_planner_.nodes.end()) marker.points.push_back(it->second.pose.position);
            }
            if(capture_legs_[i].home) marker.points.push_back(geometry_msgs::Point());
          }
        }
      }else{
        for(const auto& pose:smoothed_path_) marker.points.push_back(pose.position);
      }
    }
    path_marker_pub_.publish(marker);
  }

  // publishReferencePathMarker：
  // gentle_turnの基準軌跡をRVizへ表示する。点列が空か削除指定の場合は従来の基準Markerを削除する。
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

  // publishMesoPathIds：
  // 現在の経路ノードから有効なmeso IDを重複なく抽出しMapperへ配信する。Mapperは受信した経路のノードやエッジ保護に利用する。
  void publishMesoPathIds(){
    std_msgs::Int64MultiArray message;
    std::unordered_set<int64_t> published;
    for(const auto& node:path_){
      if(node.id>=0 && published.insert(node.id).second)
        message.data.push_back(node.id);
    }
    meso_path_ids_pub_.publish(message);
  }

  // recordZeroDecision：
  // 全ゼロ指令の理由が前回記録と異なる場合だけ意思決定ログに記録する。非ゼロ指令が要求されると重複抑制状態は解除される。
  void recordZeroDecision(const std::string& reason){
    if(last_zero_decision_reason_!=reason){
      logDecision("publish all-zero /cmd_vel: reason="+reason);
      last_zero_decision_reason_=reason;
    }
  }

  // stopAndClearPath：
  // 停止理由を記録し、現在経路を退避して経路・追従状態・PIDを初期化する。空の経路IDとMarker削除を送り、ゼロ速度を即時配信する。
  void stopAndClearPath(const std::string& reason="unspecified"){
    recordZeroDecision(reason);
    preserveCurrentPathAsPrevious();
    path_.clear();
    smoothed_path_.clear();
    reference_path_.clear();
    waypoint_=0;
    rotate_and_go_target_index_=0;
    rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;
    final_position_reached_once_=false;
    local_step_final_subgoal_=false;
    local_step_direct_final_path_active_=false;
    local_step_search_rotation_=false;
    local_step_planning_start_id_=-1;
    active_local_subgoal_id_=-1;
    resetPid();
    publishMesoPathIds();
    publishPathMarker(true);
    publishReferencePathMarker(true);
    publishCommand(geometry_msgs::Twist(),true);
  }

  // monitorPathPlanningWait：
  // 経路がない時間を計測し、設定時間を超えれば現在目標IDの再選択をMapperへ要求する。local_step探索旋回中は意図的な探索とみなして計測しない。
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

  // enterOdometryTimeout：
  // Odometry途絶を初回検出した際に経路を破棄してゼロ速度を出し、計画待機へ移す。受信復帰はodomCallbackが処理する。
  void enterOdometryTimeout(){
    if(!odometry_timed_out_){
      odometry_timed_out_=true;
      stopAndClearPath("camera pose timeout");
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      travelling_to_meso_goal_=false;
      ROS_ERROR_STREAM("current_camera_pose has been unavailable for "
          << odometry_timeout_ << " seconds; clearing the path and fixing "
          << "/cmd_vel at zero until camera pose recovers");
    }
    path_planning_wait_started_at_=ros::Time();
    latest_command_=geometry_msgs::Twist();
  }

  // nearest：
  // 指定位置から三次元距離が最小のグラフノードIDを返す。エッジ接続や前方方向は考慮せず、空集合なら無効IDを返す。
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
    // 最大基準偏差が最小の候補をpriority_queueから先に取り出す。
    bool operator<(const ReferenceQueueEntry& other) const {
      return maximum_deviation>other.maximum_deviation;
    }
  };

  struct GentleTurnReference {
    std::vector<geometry_msgs::Point> points;
    double circle_radius = 0.0;
    bool valid = false;
  };

  // buildSingleArcReference：
  // 現在位置・yawに接し目標を通る水平円弧を生成する。前方距離fと横距離lから符号付き半径(f²+l²)/(2l)を求め、高度は線形補間する。半径不足等では無効結果を返す。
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

  // distanceToReference：
  // 指定三次元点から基準経路の各線分への最近傍距離を返す。グラフエッジが円弧基準にどれだけ離れているかの評価に使用する。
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

  // polylineLength：
  // 経路点列の隣接点間三次元距離を合計する。基準軌跡とグラフ経路の長さの比較に使う。
  static double polylineLength(
      const std::vector<geometry_msgs::Point>& points) {
    double length=0.0;
    for(std::size_t i=1;i<points.size();++i)
      length+=distance3D(points[i-1],points[i]);
    return length;
  }

  // mesoPathEdgeLength：
  // meso ID列の連続ノード間の三次元距離を合計する。対応ノードが欠落している場合は正常な経路長として扱わない。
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

  // findMesoPath：
  // 開始・目標IDと重み付き隣接リストからA*を実施する。累積エッジコストgと三次元直線距離hを用い、親を逆追跡したID列を返す。到達不能なら空列となる。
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

  // planHomePath：
  // 帰還モードでglobal原点を目指す。近距離かつ前方なら原点へ直接向かい、それ以外は前方にある原点へ近づくmesoノードを局所目標とする。候補がなければ探索旋回へ移る。
  bool planHomePath(){
    if(!go_home_active_ || go_home_completed_ ||
       !have_meso_ || !have_camera_pose_) return false;
    active_local_subgoal_id_=-1;

    std::unordered_map<int64_t,gng_mapper::GraphNode> nodes;
    for(const auto& node : meso_graph_.nodes) nodes.emplace(node.id,node);
    if(nodes.empty()) return false;

    geometry_msgs::Point origin;
    const geometry_msgs::Point& current=camera_pose_.pose.position;
    const double current_yaw=cameraForwardYaw(
        camera_pose_.pose.orientation);
    const int64_t start=nearest(nodes,current);
    if(start<0) return false;
    Adjacency adjacency;
    for(const auto& edge:meso_graph_.edges){
      if(!nodes.count(edge.from_id)||!nodes.count(edge.to_id)) continue;
      adjacency[edge.from_id].push_back({edge.to_id,edge.cost});
      adjacency[edge.to_id].push_back({edge.from_id,edge.cost});
    }
    std::unordered_set<int64_t> reachable{start};
    std::queue<int64_t> pending;
    pending.push(start);
    while(!pending.empty()){
      const int64_t id=pending.front(); pending.pop();
      for(const auto& next:adjacency[id])
        if(reachable.insert(next.first).second) pending.push(next.first);
    }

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
      double best=std::numeric_limits<double>::infinity();
      for(const int64_t id:reachable){
        const double distance=distance3D(nodes.at(id).pose.position,origin);
        if(distance<best){ best=distance; target=nodes.at(id); }
      }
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
        if(!reachable.count(node.id)) continue;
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

    const std::vector<int64_t> home_path=
        findMesoPath(start,target.id,nodes,adjacency);
    if(home_path.empty()){
      enterLocalStepSearchRotation();
      return false;
    }
    preserveCurrentPathAsPrevious();
    path_.clear();
    for(const int64_t id:home_path) path_.push_back(nodes.at(id));
    path_.back().pose.orientation=quaternionFromYaw(current_yaw);
    preparePathTracking(current_yaw);

    mission_meso_goal_id_=target.id;
    travelling_to_meso_goal_=true;
    local_step_final_subgoal_=direct_home;
    local_step_search_rotation_=false;
    local_step_planning_start_id_=start;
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
      ROS_WARN("go_home_when_stopped: planned a graph path to the "
               "reachable meso node nearest the global origin");
    else
      ROS_WARN_STREAM("go_home_when_stopped: planned local meso subgoal "
          << target.id << " toward global origin");
    logDecision(direct_home
        ?"go_home path selected: final local step to origin"
        :"go_home subgoal selected: meso_id="+std::to_string(target.id));
    return true;
  }

  // findGentleTurnMesoPath：
  // 接線付き単一円弧を基準に、各エッジの端点と中点の基準からの距離を評価する。経路上の最大偏差が最小のグラフ経路を探索し、基準が無効または到達不能なら空列を返す。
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


  // buildSmoothedPath：
  // 再計画後の開始点を最初の実エッジ上の投影点に置き換える。
  // IDは維持するため、Mapperへ送る固定対象は元のエッジの両端である。
  void preparePathTracking(double current_yaw){
    if(path_.size()>1){
      const auto a=path_[0].pose.position;
      const auto b=path_[1].pose.position;
      const auto p=camera_pose_.pose.position;
      const double dx=b.x-a.x,dy=b.y-a.y,dz=b.z-a.z;
      const double len2=dx*dx+dy*dy+dz*dz;
      const double t=len2>1e-12?std::max(0.0,std::min(1.0,
          ((p.x-a.x)*dx+(p.y-a.y)*dy+(p.z-a.z)*dz)/len2)):0.0;
      path_[0].pose.position.x=a.x+t*dx;
      path_[0].pose.position.y=a.y+t*dy;
      path_[0].pose.position.z=a.z+t*dz;
      path_[0].pose.orientation=quaternionFromYaw(current_yaw);
    }
    waypoint_=0;
    rotate_and_go_target_index_=0;
    rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;
    final_position_reached_once_=false;
    rotate_and_go_travel_yaw_=current_yaw;
    rotate_waypoint_progress_=ApproachProgress();
    pid_waypoint_progress_=ApproachProgress();
    final_goal_progress_=ApproachProgress();
    resetPid();
  }

  // 現在カメラ位置から経路ノードまでを補間し、指定時は最初の線分に三次元投影した合流点を通す。必要回数だけ平滑化し、各区間方向と終点姿勢を経路姿勢に設定する。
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

  // enterLocalStepSearchRotation：
  // 局所候補や直接A*が見つからないとき経路を退避・消去し、探索旋回状態へ入る。経路IDとRViz表示を消し、一時ゼロを出して次の候補探索を待つ。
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

  // 局所サブゴール方式：最終目標が距離・前方条件を満たせば直接A*を試み、
  // それ以外は前方・距離・選択履歴の条件を満たすmesoノードから選択する。
  // 候補間の実エッジ接続は必須ではない。候補がなければ探索旋回へ移る。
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
      active_local_subgoal_id_=-1;
      preparePathTracking(current_yaw);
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

    Adjacency reachable_adjacency;
    for(const auto& edge:meso_graph_.edges){
      if(!meso_nodes.count(edge.from_id)||!meso_nodes.count(edge.to_id)) continue;
      reachable_adjacency[edge.from_id].push_back({edge.to_id,edge.cost});
      reachable_adjacency[edge.to_id].push_back({edge.from_id,edge.cost});
    }
    std::unordered_set<int64_t> reachable{local_start_id};
    std::queue<int64_t> pending;
    pending.push(local_start_id);
    while(!pending.empty()){
      const int64_t id=pending.front(); pending.pop();
      for(const auto& next:reachable_adjacency[id])
        if(reachable.insert(next.first).second) pending.push(next.first);
    }

    const gng_mapper::GraphNode* subgoal=nullptr;
    double best_goal_distance=std::numeric_limits<double>::infinity();
    for(const auto& item : meso_nodes){
      const auto& node=item.second;
      if(node.id==local_start_id) continue;
      if(!reachable.count(node.id)) continue;
      if(node.id!=mission_meso_goal_id_ &&
         selected_local_subgoal_ids_.count(node.id)!=0) continue;
      const double distance=distance3D(current,node.pose.position);
      if(distance>maximum_distance+1.0e-9) continue;
      const double dx=node.pose.position.x-current.x;
      const double dy=node.pose.position.y-current.y;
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

    const std::vector<int64_t> subgoal_path=findMesoPath(
        local_start_id,subgoal->id,meso_nodes,reachable_adjacency);
    if(subgoal_path.empty()){
      enterLocalStepSearchRotation();
      return false;
    }

    local_step_search_rotation_=false;
    local_step_final_subgoal_=subgoal->id==mission_meso_goal_id_;
    local_step_direct_final_path_active_=false;
    local_step_planning_start_id_=local_start_id;
    active_local_subgoal_id_=local_step_final_subgoal_?-1:subgoal->id;
    preserveCurrentPathAsPrevious();
    path_.clear();
    gng_mapper::GraphNode target=*subgoal;
    for(const int64_t id:subgoal_path) path_.push_back(meso_nodes.at(id));
    if(path_.size()>1){
      const auto& a=path_[path_.size()-2].pose.position;
      const auto& b=path_.back().pose.position;
      path_.back().pose.orientation=local_step_final_subgoal_
          ?goal_.pose.orientation:quaternionFromYaw(std::atan2(b.y-a.y,b.x-a.x));
    }
    preparePathTracking(current_yaw);
    waypoint_=0;
    // 補間時の平滑化を無効にして、実際のmesoエッジ列を維持する。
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

  // planPath：
  // 同期mesoグラフと現在目標から隣接関係を構成し、local_step・A*・gentle_turnを選択する。成功時は経路、制御状態、固定対象ID、RVizを更新し、失敗時は停止または探索待ちに移る。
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
      preserveCurrentPathAsPrevious();
      path_.clear();
      path_.push_back(meso_nodes.at(current_meso));
      for(std::size_t i=1;i<meso_path.size();++i)
        path_.push_back(meso_nodes.at(meso_path[i]));
      active_local_subgoal_id_=-1;
      preparePathTracking(current_yaw);
      waypoint_=0;
      // Skip navigation to the graph-search start node and begin with the
      // following edge/waypoint from the current vehicle pose.
      buildSmoothedPath(false,use_gentle_curve,0,true);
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


    return false;
  }

  // 旋回を含む区間最小費用を求め、全撮影姿勢の訪問順を集合DPで厳密最適化する。
  bool buildCaptureItinerary(){
    if(!saved_map_loaded_ || !have_camera_pose_) return false;
    capture_planner_.turn_weight=capture_turn_cost_weight_;
    if(!capture_planner_.initialize(saved_map_.meso)){
      ROS_ERROR("2nd_capture_flight: invalid or empty meso graph");
      return false;
    }
    std_msgs::String angles;
    std::ostringstream list;
    list << "node incoming outgoing turn_rad\n";
    for(const auto& item:capture_planner_.turn_angles)
      list << std::get<0>(item.first) << ' ' << std::get<1>(item.first)
           << ' ' << std::get<2>(item.first) << ' ' << item.second << '\n';
    angles.data=list.str(); capture_turn_angles_pub_.publish(angles);

    struct View { int64_t micro,meso; double yaw; };
    std::vector<View> remaining;
    for(const auto& micro:saved_map_.micro.nodes){
      if(capture_completed_micro_ids_.count(micro.id)) continue;
      const auto& q=micro.pose.orientation;
      const double x=2.0*(q.x*q.z+q.w*q.y);
      const double y=2.0*(q.y*q.z-q.w*q.x);
      if(!std::isfinite(x) || !std::isfinite(y) || std::hypot(x,y)<1e-6){
        ROS_ERROR_STREAM("2nd_capture_flight: micro " << micro.id << " has undefined horizontal viewing direction");
        return false;
      }
      const int64_t id=nearest(capture_planner_.nodes,micro.pose.position);
      if(id<0) return false;
      remaining.push_back({micro.id,id,std::atan2(y,x)});
    }
    const int64_t start=nearest(capture_planner_.nodes,camera_pose_.pose.position);
    if(start<0) return false;
    const double initial_yaw=cameraForwardYaw(camera_pose_.pose.orientation);
    // 原点に最も近い、開始点から到達可能なmesoを帰還時の終点とする。
    geometry_msgs::Point origin; double best_gap=std::numeric_limits<double>::infinity();
    int64_t home_id=-1;
    for(const auto& item:capture_planner_.nodes){
      const double gap=distance3D(item.second.pose.position,origin);
      if(gap>best_gap+1e-9) continue;
      auto candidate=capture_planner_.search(start,item.first,initial_yaw);
      if(candidate.ids.empty()) continue;
      if(gap<best_gap-1e-9 || home_id<0 || item.first<home_id){
        best_gap=gap; home_id=item.first;
      }
    }
    if(home_id<0) return false;
    const auto& hp=capture_planner_.nodes.at(home_id).pose.position;
    const double home_yaw=std::hypot(hp.x,hp.y)>1e-9
        ?std::atan2(-hp.y,-hp.x):std::numeric_limits<double>::quiet_NaN();
    const std::size_t n=remaining.size(), initial=n;
    std::vector<std::vector<CaptureRoutePlanner::Result>> segments(
        n+1,std::vector<CaptureRoutePlanner::Result>(n));
    std::vector<CaptureRoutePlanner::Result> home_paths(n+1);
    for(std::size_t i=0;i<=n;++i){
      const int64_t from=i==initial?start:remaining[i].meso;
      const double from_yaw=i==initial?initial_yaw:remaining[i].yaw;
      for(std::size_t j=0;j<n;++j){
        if(i==j) continue;
        segments[i][j]=capture_planner_.search(from,remaining[j].meso,from_yaw,remaining[j].yaw);
      }
      home_paths[i]=capture_planner_.search(from,home_id,from_yaw,home_yaw);
    }
    struct Choice { double cost; std::size_t next; };
    std::map<std::vector<uint64_t>,Choice> memo;
    std::vector<uint64_t> visited((n+63)/64,0);
    const double inf=std::numeric_limits<double>::infinity();
    std::function<double(std::size_t,std::size_t)> solve=
      [&](std::size_t last,std::size_t count)->double{
        if(count==n) return home_paths[last].ids.empty()?inf:home_paths[last].cost+best_gap;
        auto key=visited; key.push_back(static_cast<uint64_t>(last));
        const auto cached=memo.find(key); if(cached!=memo.end()) return cached->second.cost;
        double best=inf; std::size_t next=n;
        for(std::size_t j=0;j<n;++j){
          const uint64_t bit=uint64_t(1)<<(j%64);
          if((visited[j/64]&bit) || segments[last][j].ids.empty()) continue;
          visited[j/64]|=bit;
          const double value=segments[last][j].cost+solve(j,count+1);
          visited[j/64]&=~bit;
          if(value<best){best=value;next=j;}
        }
        memo.emplace(std::move(key),Choice{best,next}); return best;
      };
    const double optimum=solve(initial,0);
    if(!std::isfinite(optimum)){
      ROS_ERROR("2nd_capture_flight: viewpoints or return path are unreachable; no flight");
      return false;
    }
    std::vector<CaptureLeg> planned;
    std::size_t last=initial;
    for(std::size_t count=0;count<n;++count){
      auto key=visited; key.push_back(static_cast<uint64_t>(last));
      const std::size_t next=memo.at(key).next;
      CaptureLeg leg; leg.ids=segments[last][next].ids;
      leg.micro_id=remaining[next].micro; leg.yaw=remaining[next].yaw;
      planned.push_back(std::move(leg));
      visited[next/64]|=uint64_t(1)<<(next%64); last=next;
    }
    CaptureLeg home; home.ids=home_paths[last].ids; home.home=true;
    home.yaw=last==initial?initial_yaw:remaining[last].yaw;
    planned.push_back(std::move(home));
    capture_legs_=std::move(planned); capture_leg_index_=0;
    ROS_INFO_STREAM("2nd_capture_flight: planned " << capture_legs_.size()-1
        << " micro poses and return; turn entries=" << capture_planner_.turn_angles.size());
    logDecision("2nd_capture_flight itinerary planned: viewpoints="+
        std::to_string(capture_legs_.size()-1)+", turn_entries="+
        std::to_string(capture_planner_.turn_angles.size()));
    return true;
  }

  bool startCaptureLeg(){
    if(capture_leg_index_>=capture_legs_.size()) return false;
    const auto& leg=capture_legs_[capture_leg_index_];
    if(leg.ids.empty()) return false;
    path_.clear();
    for(const int64_t id:leg.ids){
      const auto found=capture_planner_.nodes.find(id);
      if(found==capture_planner_.nodes.end()) return false;
      path_.push_back(found->second);
    }
    if(leg.home){
      gng_mapper::GraphNode origin;
      origin.id=-1; origin.parent_id=-1;
      origin.pose.orientation=quaternionFromYaw(cameraForwardYaw(camera_pose_.pose.orientation));
      path_.push_back(origin);
    }else path_.back().pose.orientation=quaternionFromYaw(leg.yaw);
    preparePathTracking(cameraForwardYaw(camera_pose_.pose.orientation));
    buildSmoothedPath(false,false,0,true);
    waypoint_=smoothed_path_.size()>1?1:0;
    goal_.pose=path_.back().pose;
    goal_.has_intermediate_yaw=false;
    have_goal_=true; travelling_to_meso_goal_=true;
    local_step_final_subgoal_=true;
    navigation_state_=NavigationState::FOLLOWING;
    publishMesoPathIds(); publishPathMarker(); publishReferencePathMarker(true);
    logDecision(std::string("2nd_capture_flight leg started: ")+
        (leg.home?"return to origin":"micro="+std::to_string(leg.micro_id)));
    return true;
  }

  // 定期的に入力・復旧状態・目標変更を確認し必要な場合に経路を再計画する。
  // local_stepでは直接最終A*以外は最近傍mesoの変更でも再計画する。
  void replan(const ros::TimerEvent&){
    const ros::Time now=ros::Time::now();
    if(pending_unreachable_goal_id_>=0) return;
    if(controller_mode_config::kUpAndDownForSim && !controller_mode_config::kSecondCaptureFlight && !sim_initialization_completed_) return;
    if(controller_mode_config::kSecondCaptureFlight){
      if(no_odomimu_ || !have_camera_pose_ || odometryTimedOut(now) ||
         !saved_map_loaded_ || capture_completed_ || capture_plan_failed_) return;
      if(!capture_planned_){
        // 全体最適化は単一のROSコールバック内で長時間実行されるため、
        // 通常の配信タイマーはその間動かない。専用スレッドからゼロだけを
        // 配信し、計算終了後に必ず終了してから通常制御へ戻す。
        publishCommand(geometry_msgs::Twist(),true);
        ROS_INFO("calculating 2nd flight path ...");
        std::atomic<bool> calculating(true);
        std::thread zero_publisher([this,&calculating](){
          ros::WallRate rate(std::max(1.0,cmd_vel_publish_rate_));
          while(calculating.load() && ros::ok()){
            cmd_vel_pub_.publish(geometry_msgs::Twist());
            rate.sleep();
          }
        });
        try {
          capture_planned_=buildCaptureItinerary();
        } catch(const std::exception& e) {
          ROS_ERROR_STREAM("2nd_capture_flight path calculation failed: " << e.what());
          capture_planned_=false;
        } catch(...) {
          ROS_ERROR("2nd_capture_flight path calculation failed with an unknown exception");
          capture_planned_=false;
        }
        calculating.store(false);
        zero_publisher.join();
        if(!capture_planned_){ capture_plan_failed_=true; stopAndClearPath("capture itinerary unavailable"); return; }
      }
      if(navigation_state_!=NavigationState::FOLLOWING && !startCaptureLeg()){
        capture_plan_failed_=true; stopAndClearPath("capture leg unavailable");
      }
      return;
    }
    if(no_odomimu_) return;
    if(odometryTimedOut(now)){
      enterOdometryTimeout();
      return;
    }
    if(go_home_completed_){
      waiting_rotation_started_at_=ros::Time();
      publishCommand(geometry_msgs::Twist(),true);
      return;
    }
    if(controller_mode_config::kNavigationTimeLimitEnabled &&
       !go_home_active_ && have_goal_ && !mission_started_at_.isZero() && navigation_time_limit_>0.0 &&
       (now-mission_started_at_).toSec()>=navigation_time_limit_){
      std_msgs::Int64 request;
      request.data=goal_.meso_node_id;
      new_meso_goal_request_pub_.publish(request);
      stopAndClearPath("navigation time limit exceeded; requesting new goal");
      travelling_to_meso_goal_=false;
      have_goal_=false;
      mission_started_at_=ros::Time();
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      logDecision("navigation time limit exceeded; requested replacement goal");
      return;
    }
    if(connectivity_recovery_active_ || kinematic_recovery_active_) return;
    if(!inputsFresh(now)){
      path_planning_wait_started_at_=ros::Time();
      stopAndClearPath("required mapper/controller input is unavailable");
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      return;
    }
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

        return;
      }
      return;
    }
    if(navigation_state_==NavigationState::CAPTURE_STOP){
      // Micro-node viewpoint traversal is temporarily disabled. Wait for the
      // mapper to select another meso goal, then plan its meso path.
      if(goal_.meso_node_id==mission_meso_goal_id_) return;
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      state_started_at_=now;
      if(!planPath(true)){
        mission_meso_goal_id_=-1;
        travelling_to_meso_goal_=false;
      }
      return;

    }
    navigation_state_=NavigationState::WAITING_FOR_PLAN;
    planPath();
  }

  // finishMesoGoal：
  // 位置・姿勢の完了後にMapperへ目標IDを通知し、経路とMarkerを消して待機状態へ移行する。帰還中は原点到達として帰還完了・ゼロ保持に切り替える。
  void finishMesoGoal(const ros::Time& now,
                       geometry_msgs::Twist& command){
    if(controller_mode_config::kSecondCaptureFlight){
      command=geometry_msgs::Twist();
      if(capture_leg_index_<capture_legs_.size()){
        const auto& leg=capture_legs_[capture_leg_index_];
        if(leg.home){
          capture_completed_=true;
          logDecision("2nd_capture_flight: origin reached; stopping");
          ROS_INFO("2nd_capture_flight: completed all viewpoints and return");
        }else{
          capture_completed_micro_ids_.insert(leg.micro_id);
          logDecision("2nd_capture_flight: completed micro="+std::to_string(leg.micro_id));
        }
        ++capture_leg_index_;
      }
      path_.clear(); smoothed_path_.clear(); reference_path_.clear();
      waypoint_=0; rotate_and_go_target_index_=0;
      rotate_and_go_phase_=RotateAndGoPhase::ROTATE_TO_TARGET;
      resetPid(); publishMesoPathIds(); publishPathMarker(true);
      navigation_state_=NavigationState::WAITING_FOR_PLAN;
      return;
    }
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

  // finishLocalStep：
  // 中間サブゴールの到達時に経路を退避・消去し、ゼロ指令と空の経路IDを出して次の局所経路を待つ。最終目標到達通知は送らない。
  void finishLocalStep(geometry_msgs::Twist& command){
    if(!go_home_active_ && active_local_subgoal_id_>=0)
      selected_local_subgoal_ids_.insert(active_local_subgoal_id_);
    active_local_subgoal_id_=-1;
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

  // rotate_and_goの状態機械。目標方向への旋回、段階的な前進・昇降、
  // 中間yawおよび最終yawを順次処理し、到達時にMapperへ通知する。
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
    const bool final_mission_target=final_target &&
        (meso_path_planning_mode_!="local_step" || local_step_final_subgoal_);
    const bool capture_home=controller_mode_config::kSecondCaptureFlight &&
        capture_leg_index_<capture_legs_.size() &&
        capture_legs_[capture_leg_index_].home;
    const double active_position_tolerance=capture_home
        ?capture_origin_tolerance_:final_mission_target
        ?goal_position_tolerance_
        :(final_target && meso_path_planning_mode_=="local_step"
          ?waypoint_tolerance_sub_:waypoint_tolerance_);
    const bool position_reached=positionReachedAfterConvergence(
        target.position,position_error,rotate_waypoint_progress_,
        active_position_tolerance);
    if(final_mission_target && !capture_home && position_reached &&
       !final_position_reached_once_){
      final_position_reached_once_=true;
      logDecision("final position reached: prioritize target yaw; use bounded body-frame translation for position correction");
    }
    const auto finalYawPhase=[&](){ return RotateAndGoPhase::ROTATE_TO_FINAL_YAW; };

    const auto rotationCommand=[&](double desired_yaw){
      const double yaw_error=normalizeAngle(desired_yaw-current_yaw);
      command.angular.z=std::abs(yaw_error)>
          std::max(0.0,rotate_and_go_yaw_stop_error_)
          ?vel_Pcontrol_angular(desired_yaw,current_yaw):0.0;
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
        command.linear.x=planar_distance>1.0e-6
            ?vel_Pcontrol_linear(planar_distance,0.0):0.0;
        command.linear.y=0.0;
        command.linear.z=absolute_yaw_error<=
                std::max(0.0,rotate_and_go_forward_stop_yaw_) &&
            std::abs(z_error)>=std::max(0.0,vertical_error_deadband_)
            ?vel_Pcontrol_linear(target.position.z,current.z)
            :0.0;
        command.angular.z=absolute_yaw_error>
            std::max(0.0,rotate_and_go_yaw_stop_error_)
            ?vel_Pcontrol_angular(desired_yaw,current_yaw):0.0;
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


    // 最終位置に一度到達した後は、位置誤差の方向へ旋回せず、
    // 最終yawを維持しつつ機体座標系の前後・左右で位置を補正する。
    if(final_mission_target && final_position_reached_once_){
      const double final_yaw=yawOf(target.orientation);
      const double yaw_error=rotationCommand(final_yaw);
      if(!position_reached){
        const double dx=target.position.x-current.x;
        const double dy=target.position.y-current.y;
        const double c=std::cos(current_yaw),s=std::sin(current_yaw);
        const double forward_error=c*dx+s*dy;
        const double lateral_error=-s*dx+c*dy;
        const double limit=std::max(0.0,final_position_correction_max_speed_);
        const double gain=std::max(0.0,vel_pcontrol_linear_gain_);
        command.linear.x=std::max(-limit,std::min(limit,gain*forward_error));
        command.linear.y=std::max(-limit,std::min(limit,gain*lateral_error));
        const double z_error=target.position.z-current.z;
        if(std::abs(z_error)>=std::max(0.0,vertical_error_deadband_))
          command.linear.z=vel_Pcontrol_linear(target.position.z,current.z);
        const double linear_norm=std::sqrt(command.linear.x*command.linear.x+
            command.linear.y*command.linear.y+command.linear.z*command.linear.z);
        if(linear_norm>max_linear_speed_ && linear_norm>1e-9){
          const double scale=max_linear_speed_/linear_norm;
          command.linear.x*=scale; command.linear.y*=scale; command.linear.z*=scale;
        }
      }
      if(position_reached && std::abs(yaw_error)<=
          std::max(0.0,rotate_and_go_yaw_stop_error_))
        finishMesoGoal(now,command);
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
      command.angular.z=absolute_yaw_error>
          std::max(0.0,rotate_and_go_yaw_stop_error_)
          ?vel_Pcontrol_angular(position_yaw,current_yaw):0.0;
      command.linear.x=
          planar_distance>1.0e-6 &&
          absolute_yaw_error<=
              std::max(0.0,rotate_and_go_forward_stop_yaw_)
          ?vel_Pcontrol_linear(planar_distance,0.0)
          :0.0;
      const double z_error=target.position.z-current.z;
      command.linear.z=
          std::abs(z_error)>=std::max(0.0,vertical_error_deadband_) &&
          absolute_yaw_error<=
              std::max(0.0,rotate_and_go_forward_stop_yaw_)
          ?vel_Pcontrol_linear(target.position.z,current.z)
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

  // 指令再計算の本体。起動待機、Odometry途絶、復旧、入力不足、探索待ちを
  // 通常追従より優先する。追従時はサブゴール到達と速度制御モードを評価する。
  void control(const ros::TimerEvent&){
    const ros::Time now=ros::Time::now();
    if(pending_unreachable_goal_id_>=0){
      publishCommand(geometry_msgs::Twist(),true);
      return;
    }
    if(controller_mode_config::kUpAndDownForSim && !controller_mode_config::kSecondCaptureFlight && !sim_initialization_completed_) return;
    if(no_odomimu_){
      publishCommand(geometry_msgs::Twist(),true);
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
      // 復旧旋回に固定目標角はないため、常に左90度を仮想目標とする。
      command.angular.z=vel_Pcontrol_angular(1.5707963267948966,0.0);
      publishCommand(command);
      return;
    }
    if(connectivity_recovery_active_){
      waiting_rotation_started_at_=ros::Time();
      if(!have_camera_pose_){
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
          command.angular.z=vel_Pcontrol_angular(desired_yaw,
              cameraForwardYaw(camera_pose_.pose.orientation));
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
    if(controller_mode_config::kSecondCaptureFlight &&
       (!saved_map_loaded_ || capture_plan_failed_ || capture_completed_ || !capture_planned_)){
      publishCommand(geometry_msgs::Twist(),true);
      return;
    }
    if(controller_mode_config::kSecondCaptureFlight &&
       (navigation_state_!=NavigationState::FOLLOWING || path_.empty() || smoothed_path_.empty())){
      publishCommand(geometry_msgs::Twist(),true);
      return;
    }
    if(local_step_search_rotation_){
      geometry_msgs::Twist command;
      // A missing local-step candidate means that another viewing direction
      // must be searched. Rotate continuously in a fixed direction instead
      // of stopping at, or steering toward, the final-goal bearing.
      // 候補探索中は目標角がないため、左90度を仮想目標として旋回を継続する。
      command.angular.z=vel_Pcontrol_angular(1.5707963267948966,0.0);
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
      // 待機旋回も停止しない仮想目標を使用する。
      waiting_command.angular.z=vel_Pcontrol_angular(1.5707963267948966,0.0);
      publishCommand(waiting_command);return;
    }
    waiting_rotation_started_at_=ros::Time();
    const geometry_msgs::Pose& goal_pose=smoothed_path_.back();
    const double goal_position_error=distance3D(current,goal_pose.position);
    const bool capture_home=controller_mode_config::kSecondCaptureFlight &&
        capture_leg_index_<capture_legs_.size() &&
        capture_legs_[capture_leg_index_].home;
    const double active_goal_tolerance=capture_home?capture_origin_tolerance_:
        meso_path_planning_mode_=="local_step" &&
        !local_step_final_subgoal_
        ?waypoint_tolerance_sub_:goal_position_tolerance_;
    const bool goal_position_reached=positionReachedAfterConvergence(
        goal_pose.position,goal_position_error,final_goal_progress_,
        active_goal_tolerance);
    if(controller_mode_config::kSecondCaptureFlight &&
       capture_leg_index_<capture_legs_.size() &&
       capture_legs_[capture_leg_index_].home && goal_position_reached){
      geometry_msgs::Twist command;
      finishMesoGoal(now,command); publishCommand(command,true); return;
    }
    if(go_home_active_ && local_step_final_subgoal_ && goal_position_reached){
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
              pid_waypoint_progress_,waypoint_tolerance_)){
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
      const double z_error=target_pose.position.z-current.z;
      command.linear.z=std::abs(z_error)<std::max(0.0,vertical_error_deadband_)
          ?0.0:pidCommand(z_error,vertical_pid_,vertical_pid_kp_,
                          vertical_pid_ki_,vertical_pid_kd_,dt);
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
        ?0.0:vel_Pcontrol_angular(yaw_error,0.0);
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

// ROSノードを初期化してControllerを生成し、終了までコールバックを処理する。
// ros::spin()終了後はデストラクタが経路解除と停止指令を実行する。
int main(int argc,char** argv){ros::init(argc,argv,"gng_astar_controller");GngAStarController node;ros::spin();return 0;}
