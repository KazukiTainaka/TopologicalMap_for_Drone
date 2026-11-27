#include <ros/ros.h>
#include "gng_mapper/GrowingNeuralGas.hpp"
#include "gng_mapper/capture_mode.hpp"
#include <gng_mapper/TopologicalGraph.h>
#include <gng_mapper/ExplorationGoal.h>
#include <gng_mapper/HierarchicalMapState.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <Eigen/Dense>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/Int64.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Int64MultiArray.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <unordered_map>
#include <unordered_set>
#include <map>
#include <set>
#include <array>
#include <algorithm>
#include <cstdint>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <random>
#include <sstream>
#include <iostream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>

class GNGMapper
{
public:

    GNGMapper(ros::NodeHandle& nh)
        : gng_(3)
    {
        initializeDecisionLog();
        gng_.configure(
            meso_max_nodes_, meso_node_insertion_period_,
            meso_training_iterations_per_frame_, meso_winner_learning_rate_,
            meso_neighbour_learning_rate_, meso_min_node_distance_);
        gng_.configureAdaptiveLearning(
            static_cast<uint32_t>(std::max(meso_stable_observation_count_, 0)),
            static_cast<uint32_t>(std::max(meso_fixed_observation_count_, 0)),
            meso_stable_learning_scale_, meso_fixed_learning_scale_);
        if(gng_capture_mode::kSecondCaptureFlight){
            if(!loadMapState())
                ROS_ERROR_STREAM("2nd_capture_flight: saved map load failed: " << map_state_file_);
            else updateBoundaryViewCandidates();
        }else if(save_map_) loadMapState();
        odom_sub_ =
            nh.subscribe(
                "/run_subscribe_msckf/odomimu",
                10,
                &GNGMapper::odomCallback,
                this
            );

        points_slam_sub_ =
            nh.subscribe(
                "/run_subscribe_msckf/points_slam",
                1,
                &GNGMapper::pointsSlamCallback,
                this
            );

        loopF_sub_ = nh.subscribe(
            "/run_subscribe_msckf/loop_feats", 1,
            &GNGMapper::loopFCallback, this);

        loop_pose_sub_ = nh.subscribe(
            "/run_subscribe_msckf/loop_pose", 10,
            &GNGMapper::loopPoseCallback, this);

        loop_extrinsic_sub_ = nh.subscribe(
            "/run_subscribe_msckf/loop_extrinsic", 10,
            &GNGMapper::loopExtrinsicCallback, this);

        image_sub_ = nh.subscribe(
            "/camera/color/image_raw", 1,
            &GNGMapper::imageCallback, this);

        reached_meso_goal_sub_ = nh.subscribe(
            "/gng_astar_controller/reached_meso_goal", 10,
            &GNGMapper::reachedMesoGoalCallback, this);
        new_meso_goal_request_sub_ = nh.subscribe(
            "/gng_astar_controller/request_new_meso_goal", 10,
            &GNGMapper::newMesoGoalRequestCallback, this);
        planned_meso_path_sub_ = nh.subscribe(
            "/gng_astar_controller/planned_meso_path_ids", 1,
            &GNGMapper::plannedMesoPathCallback, this);
        unreachable_goal_sub_ = nh.subscribe(
            "/gng_astar_controller/unreachable_meso_goal", 1,
            &GNGMapper::unreachableMesoGoalCallback, this);
        tracking_ratio_pub_=nh.advertise<std_msgs::Float32>(
            "/gng_mapper/keyframe_tracking_ratio",1);

        meso_graph_pub_ = nh.advertise<gng_mapper::TopologicalGraph>(
            "/gng_mapper/meso_graph", 1, true);
        macro_graph_pub_ = nh.advertise<gng_mapper::TopologicalGraph>(
            "/gng_mapper/macro_graph", 1, true);
        micro_graph_pub_ = nh.advertise<gng_mapper::TopologicalGraph>(
            "/gng_mapper/micro_graph", 1, true);
        micro_nodes_marker_pub_ =
            nh.advertise<visualization_msgs::MarkerArray>(
                "/gng_mapper/micro_graph_nodes_marker", 1, true);
        exploration_goal_pub_ = nh.advertise<gng_mapper::ExplorationGoal>(
            "/gng_mapper/most_unexplored_meso_node", 1);
        hierarchical_map_state_pub_ =
            nh.advertise<gng_mapper::HierarchicalMapState>(
                "/gng_mapper/hierarchical_map_state", 1, true);
        meso_nodes_marker_pub_ = nh.advertise<visualization_msgs::Marker>(
            "/gng_mapper/meso_graph_nodes_marker", 1);
        meso_edges_marker_pub_ = nh.advertise<visualization_msgs::Marker>(
            "/gng_mapper/meso_graph_edges_marker", 1);
        macro_nodes_marker_pub_ = nh.advertise<visualization_msgs::Marker>(
            "/gng_mapper/macro_graph_nodes_marker", 1);
        macro_edges_marker_pub_ = nh.advertise<visualization_msgs::Marker>(
            "/gng_mapper/macro_graph_edges_marker", 1);
        macro_keyframe_count_marker_pub_ =
            nh.advertise<visualization_msgs::MarkerArray>(
                "/gng_mapper/macro_keyframe_count_markers", 1);
        exploration_goal_marker_pub_ = nh.advertise<visualization_msgs::Marker>(
            "/gng_mapper/meso_goal_marker", 2);
        keyframe_marker_pub_ = nh.advertise<visualization_msgs::Marker>(
            "/gng_mapper/keyframe_pose_markers", 1, true);
        current_camera_pose_pub_ = nh.advertise<geometry_msgs::PoseStamped>(
            "/gng_mapper/current_camera_pose", 1);
        connectivity_recovery_direction_pub_ =
            nh.advertise<geometry_msgs::Vector3Stamped>(
                "/gng_mapper/connectivity_recovery_direction", 1, true);
        no_odomimu_pub_ = nh.advertise<std_msgs::Bool>(
            "/gng_mapper/no_odomimu", 1, true);
        std_msgs::Bool initial_no_odom;
        initial_no_odom.data=true;
        no_odomimu_pub_.publish(initial_no_odom);
        odometry_watchdog_timer_ = nh.createTimer(
            ros::Duration(1.0 / std::max(odometry_watchdog_rate_, 1.0)),
            &GNGMapper::odometryWatchdogCallback, this);
        graph_publish_timer_ = nh.createTimer(
            ros::Duration(1.0 / std::max(graph_publish_rate_, 0.1)),
            &GNGMapper::graphPublishTimerCallback, this);
        marker_publish_timer_ = nh.createTimer(
            ros::Duration(1.0 / std::max(marker_publish_rate_, 0.1)),
            &GNGMapper::markerPublishTimerCallback, this);
        boundary_view_timer_ = nh.createTimer(
            ros::Duration(1.0), &GNGMapper::boundaryViewTimerCallback, this);
        graph_node_count_log_timer_ = nh.createWallTimer(
            ros::WallDuration(1.0 / std::max(graph_node_count_log_rate_, 0.1)),
            &GNGMapper::graphNodeCountLogCallback, this);
        node_started_at_ = ros::Time::now();
        latest_graph_stamp_=ros::Time::now();
        rebuildMesoComponentCache();
        logDecision(std::string("startup: log_decision=true, save_map=")+
            (save_map_?"true":"false")+
            ", graph_publish_rate="+std::to_string(graph_publish_rate_)+
            " Hz, marker_publish_rate="+
            std::to_string(marker_publish_rate_)+" Hz");
        logDecision("no_odomimu=true; waiting for odometry and camera extrinsic");

    }

    ~GNGMapper(){
        // Fallback for shutdown paths where the ROS shutdown callback was not
        // invoked before this object was destroyed.
        saveMapOnShutdown();
    }

    void saveOnShutdown(){
        saveMapOnShutdown();
    }

private:

    // 起動時に一度だけ前回のログを消し、以降の記録は同じ実行内で追記する。
    void initializeDecisionLog() const {
        if(!log_decision_) return;
        const std::string directory="/home/kazuki/kalibr_ws/gng_log";
        if(!ensureDirectoryExists(directory)){
            ROS_WARN_STREAM("Cannot create decision log directory: " << directory);
            return;
        }
        std::ofstream output(decision_log_file_.c_str(),std::ios::out|std::ios::trunc);
        if(!output) ROS_WARN_STREAM("Cannot initialize decision log: " << decision_log_file_);
    }

    void logDecision(const std::string& message) const {
        if(!log_decision_) return;
        const std::string directory="/home/kazuki/kalibr_ws/gng_log";
        if(!ensureDirectoryExists(directory)) return;
        std::ofstream output(decision_log_file_.c_str(),std::ios::app);
        if(!output) return;
        output << std::fixed << std::setprecision(6)
               << ros::Time::now().toSec()
               << " [gng_mapper] " << message << '\n';
    }

    ros::Subscriber odom_sub_;  // Open-VINSのIMU odometry購読
    ros::Subscriber points_slam_sub_;  // Open-VINS SLAM三次元特徴点の購読
    ros::Subscriber loopF_sub_;  // 自由空間レイ終端用の追跡特徴点購読
    ros::Subscriber loop_pose_sub_;  // Open-VINSループ姿勢の購読
    ros::Subscriber loop_extrinsic_sub_;  // IMU・カメラ外部変換の購読
    ros::Subscriber image_sub_;  // キーフレーム判定用RGB画像の購読
    ros::Subscriber reached_meso_goal_sub_;  // メソ層目標到達通知の購読
    ros::Subscriber unreachable_goal_sub_;  // 到達困難な目標の削除要求
    ros::Publisher tracking_ratio_pub_;  // キーフレームに対する画像追跡率
    ros::Subscriber new_meso_goal_request_sub_;  // 目標再選択要求の購読
    ros::Subscriber planned_meso_path_sub_;  // 固定対象となる計画経路IDの購読
    ros::Publisher meso_graph_pub_;  // メソ層グラフの配信
    ros::Publisher macro_graph_pub_;  // マクロ層グラフの配信
    ros::Publisher micro_graph_pub_;  // 初回撮影姿勢micro層の配信
    ros::Publisher micro_nodes_marker_pub_;  // micro撮影位置姿勢の矢印Marker配信
    ros::Publisher exploration_goal_pub_;  // 未探索メソ層目標の配信
    ros::Publisher hierarchical_map_state_pub_;  // メソ層グラフ・目標の同期状態配信
    ros::Publisher meso_nodes_marker_pub_;  // メソ層ノードMarkerの配信
    ros::Publisher meso_edges_marker_pub_;  // メソ層エッジMarkerの配信
    ros::Publisher macro_nodes_marker_pub_;  // マクロ層ノードMarkerの配信
    ros::Publisher macro_edges_marker_pub_;  // マクロ層エッジMarkerの配信
    ros::Publisher macro_keyframe_count_marker_pub_;  // マクロ層キーフレーム枚数文字の配信
    ros::Publisher exploration_goal_marker_pub_;  // 選択目標Markerの配信
    ros::Publisher keyframe_marker_pub_;  // キーフレーム姿勢Markerの配信
    ros::Publisher current_camera_pose_pub_;  // 現在カメラ姿勢の配信
    ros::Publisher connectivity_recovery_direction_pub_;  // 低連結時の往復移動方向
    ros::Publisher no_odomimu_pub_;  // Odometry途絶状態（true: 停止）
    ros::Timer odometry_watchdog_timer_;  // odometry途絶監視タイマー
    ros::Timer graph_publish_timer_;  // グラフメッセージ配信タイマー
    ros::Timer marker_publish_timer_;  // RViz Marker配信タイマー
    ros::Timer boundary_view_timer_;  // 境界撮影候補の1 Hz更新
    ros::WallTimer graph_node_count_log_timer_;  // ノード数と追跡率のログタイマー

    Eigen::Vector3f current_camera_pos_;  // 現在のカメラ位置
    Eigen::Quaternionf current_imu_orientation_ = Eigen::Quaternionf::Identity();  // 現在のIMU姿勢

    struct PoseObservation {
        Eigen::Vector3f position = Eigen::Vector3f::Zero();  // 観測位置
        Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity();  // 観測姿勢
    };

    struct KeyframePose {
        ros::Time stamp;  // キーフレーム撮影時刻
        PoseObservation pose;  // キーフレーム撮影姿勢
        uint32_t tracked_feature_count = 0;  // Open-VINS有効追跡特徴点数
    };

    std::map<ros::Time, PoseObservation> odom_imu_poses_;  // 時刻別IMU姿勢履歴
    std::vector<KeyframePose> keyframe_poses_;  // 登録済みキーフレーム姿勢
    pcl::PointCloud<pcl::PointXYZ>::Ptr latest_slam_obstacles_{
        new pcl::PointCloud<pcl::PointXYZ>()};  // 最新SLAM障害物点群
    pcl::KdTreeFLANN<pcl::PointXYZ> latest_slam_obstacle_tree_;  // 障害物近傍検索KdTree
    bool latest_slam_obstacle_tree_valid_ = false;  // 障害物KdTreeが検索可能か
    bool points_slam_received_ = false;  // SLAM障害物点群を受信済みか
    uint64_t points_slam_revision_ = 0;  // 障害物点群の更新世代
    Eigen::Vector3f latest_free_space_ray_direction_=
        Eigen::Vector3f::Zero();  // 正面に最も近い安全な自由空間レイ方向
    bool latest_free_space_ray_valid_=false;  // 復旧移動に使える安全レイがあるか
    std::unordered_map<int, int> ray_feature_lifetime_;  // レイ用特徴点ID別連続追跡数
    std::unordered_map<int, Eigen::Vector3f> ray_feature_previous_positions_;  // レイ用特徴点ID別前回位置
    ros::Time latest_tracked_feature_count_stamp_;  // 最新追跡特徴点数の時刻
    uint32_t latest_tracked_feature_count_ = 0;  // 最新Open-VINS有効追跡特徴点数
    float latest_image_tracking_ratio_ = 0.0f;  // 直近画像のキーフレーム特徴点追跡率
    ros::Time latest_image_tracking_ratio_received_at_;  // 追跡率の計算時刻
    cv::Mat keyframe_image_;  // 直前キーフレーム画像
    std::vector<cv::Point2f> keyframe_features_;  // 直前キーフレームの追跡点
    PoseObservation imu_to_camera_;  // IMUからカメラへの外部変換
    bool extrinsic_received_ = false;  // 外部変換を受信済みか
    bool pose_received_ = false;  // 有効な自己姿勢を受信済みか
    bool odometry_timed_out_ = false;  // odometry途絶中か
    ros::Time last_odometry_received_at_;  // 最終odometry受信時刻
    double odometry_timeout_ = 5.0;  // odometry途絶判定秒数
    double odometry_watchdog_rate_ = 10.0;  // odometry監視周波数

    GNG::GrowingNeuralGas<Eigen::Vector3f> gng_;  // メソ層GNG本体
    struct MacroNode {
        int64_t id = -1;  // 再利用しないマクロ層ノードID
        uint64_t anchor_meso_id = 0;  // 位置追従対象のメソ層永続ID
        Eigen::Vector3f position = Eigen::Vector3f::Zero();  // 代表位置
        uint32_t assigned_meso_count = 0;  // 所属メソ層ノード数
        uint32_t assigned_keyframe_count = 0;  // 管轄キーフレーム枚数
        std::array<uint32_t,6> keyframe_yaw_bin_counts{};  // 60度別撮影枚数
    };
    struct MicroNode {
        int64_t id = -1;  // 再利用しないmicro層ノードID
        int64_t parent_macro_id = -1;  // 撮影区画を管理するmacro層ID
        std::size_t yaw_bin = 0;  // macro内の60度撮影区画
        PoseObservation pose;  // 区画を初めて観測したキーフレーム姿勢
        uint32_t tracked_feature_count = 0;  // 記録時の有効追跡特徴点数
        uint32_t visible_meso_node_count = 0;  // 撮影方向の視野内meso数
    };
    std::vector<MacroNode> macro_nodes_;  // マクロ層ノード列
    std::vector<MicroNode> micro_nodes_;  // 撮影位置・姿勢候補列
    struct BoundaryViewCandidate {
        int64_t macro_id=-1;
        uint64_t meso_id=0;
        Eigen::Vector3f position=Eigen::Vector3f::Zero();
        float yaw=0.0f;
        uint32_t visible_boundary_count=0;
    };
    std::map<int64_t,std::vector<BoundaryViewCandidate>> boundary_view_candidates_;
    std::unordered_set<uint64_t> boundary_meso_ids_;  // 直近評価で境界と判定されたmeso ID
    std::unordered_map<uint64_t,int64_t> meso_to_macro_;  // メソ・マクロ所属対応
    std::vector<int64_t> keyframe_to_macro_;  // キーフレーム・マクロ所属対応
    std::unordered_set<uint64_t> macro_checked_meso_ids_;  // 追加判定済みメソID
    int64_t next_macro_node_id_ = 1;  // 次に割り当てるマクロ層ID
    int64_t next_micro_node_id_ = 1;  // 次に割り当てるmicro層ID
    std::string map_state_file_ =
        "/home/kazuki/kalibr_ws/graph_archive/gng_topological_map_state.txt";  // 地図保存先
        // "/home/dev/Indoor_drone_slam/ubuntu/slam/third_party/tainaka_gng/gng_mapper/gng_topological_map_state.txt";  // 渡邉先生の環境でのパス
    bool save_map_ = true;  // 保存地図の読込・終了時保存・探索完了時保存モード
    bool log_decision_ = true;  // 意思決定をgng_logへ保存するモード
    std::string decision_log_file_ =
        "/home/kazuki/kalibr_ws/gng_log/gng_mapper_decisions.txt";  // 意思決定ログ保存先
        // "/home/dev/Indoor_drone_slam/ubuntu/slam/third_party/tainaka_gng/gng_log/gng_mapper_decisions.txt"; // 渡邉先生の環境でのパス
    bool map_loaded_ = false;  // 保存地図を正常に復元済みか
    bool completion_map_saved_ = false;  // 現在の完了状態を保存済みか
    bool shutdown_map_save_attempted_ = false;  // 終了時保存を実行済みか
    // Direct source-code settings (not ROS parameters).
    int minimum_ray_feature_track_frames_ = 30;  // レイ生成に使う最低連続追跡フレーム数
    float maximum_ray_feature_position_jump_ = 0.5f;  // レイ用特徴点の最大位置変化[m]
    float minimum_feature_depth_ = 0.10f;  // 使用特徴点の最小奥行き[m]
    float maximum_feature_depth_ = 15.0f;  // 使用特徴点の最大奥行き[m]
    float free_space_feature_endpoint_clearance_ = 0.8f;  // 特徴点手前の非サンプリング距離[m]
    std::mt19937 free_space_random_generator_{std::random_device{}()};  // レイ・位置の乱数生成器
    float free_space_obstacle_clearance_ = 0.7f;  // 自由空間点の最小障害物距離[m]
    float micro_max_nearest_meso_distance_ = 0.5f;  // micro候補と最近傍mesoの最大距離[m]
    uint32_t minimum_micro_tracked_features_ = 30;  // micro記録に必要な追跡特徴点数
    double micro_tracked_feature_max_age_ = 0.5;  // 画像と特徴点数の最大時刻差[s]
    float micro_meso_view_half_angle_ = 0.523598776f;  // meso計数視野の半角[rad]
    int boundary_view_max_per_macro_ = 3;  // 保存時に追加する各macroの候補数
    float boundary_view_duplicate_distance_ = 1.0f;  // 既存microと追加候補の重複位置許容[m]
    float boundary_view_duplicate_yaw_ = 0.523598776f;  // 既存microと追加候補の重複yaw許容[rad]
    float boundary_view_vertical_half_angle_ = 0.436332313f;  // 候補視野の垂直半画角[rad]
    float boundary_cluster_radius_ = 3.0f;  // 境界ノードの局所的な集まりを判定する半径[m]
    int boundary_cluster_min_nodes_ = 2;  // 集まりを構成する境界ノードの最小数
    float boundary_view_min_inset_ = 0.5f;  // 境界の内側へ離す最小距離[m]
    float boundary_view_max_inset_ = 4.0f;  // 境界の内側へ離す最大距離[m]
    float micro_marker_length_ = 0.35f;  // micro撮影方向矢印の長さ[m]
    float micro_marker_shaft_diameter_ = 0.05f;  // micro矢印軸の直径[m]
    float micro_marker_head_diameter_ = 0.10f;  // micro矢印先端の直径[m]

    // Free-space samples above or below this height in the global frame are
    // discarded before they can be used by either GNG layer.
    float minimum_free_space_world_z_ = 1.0f;  // 自由空間点の最低世界座標高度[m]
    float max_free_space_world_z_ = 2.0f;  // 自由空間点の最高世界座標高度[m]
    double keyframe_tracking_ratio_threshold_ = 0.90;  // キーフレーム化する追跡率閾値
    float keyframe_max_tracking_error_ = 15.0f;  // Optical Flow最大許容誤差[pixel]
    int keyframe_max_features_ = 400;  // 画像から検出する特徴点数上限
    float keyframe_marker_length_ = 0.5f;  // キーフレーム三角形の長さ[m]
    float keyframe_marker_width_ = 0.35f;  // キーフレーム三角形の幅[m]
    int meso_max_nodes_ = 300;  // メソ層GNGノード数上限
    double meso_node_limit_expansion_ratio_ = 0.95;  // 上限を拡張する使用率
    int meso_node_limit_increment_ = 50;  // 1回の上限拡張ノード数
    int meso_node_insertion_period_ = 20;  // 標準GNGメソ層ノード追加周期
    int meso_training_iterations_per_frame_ = 150;  // 1特徴点メッセージ当たりのメソ層学習回数
    float meso_winner_learning_rate_ = 0.005f;  // メソ層第一勝者の学習率
    float meso_neighbour_learning_rate_ = 0.0005f;  // メソ層隣接ノードの学習率
    float meso_min_node_distance_ = 0.50f;  // 標準追加時のメソ層最小間隔[m]
    float meso_node_merge_distance_ = 0.40f;  // メソ層ノード統合距離[m]
    float meso_distant_sample_insert_distance_ = 0.70f;  // 遠隔サンプル即時追加距離[m]
    float new_edge_obstacle_clearance_ = 0.5f;  // エッジ障害物判定距離[m]
    float meso_edge_recheck_position_change_ = 0.02f;  // エッジ再検査を行う端点移動量[m]
    int meso_edge_obstacle_detection_limit_ = 1;  // メソ層エッジ削除までの障害物検出回数
    int meso_isolated_node_removal_confirmation_ = 10;  // 孤立ノード削除までの連続確認回数
    double meso_small_component_ratio_ = 0.05;  // 削除対象とする連結成分の全メソ層ノード数比率
    int meso_node_merge_confirmation_ = 10;  // 近接メソ層ノード統合までの連続確認回数
    int meso_stable_observation_count_ = 20;  // メソ層ノード安定化開始観測数
    int meso_fixed_observation_count_ = 100;  // メソ層ノードほぼ固定化観測数
    float meso_stable_learning_scale_ = 0.5f;  // 安定メソ層ノードの学習率倍率
    float meso_fixed_learning_scale_ = 0.05f;  // 十分観測済みメソ層ノードの学習率倍率
    float macro_node_insertion_distance_ = 10.0f;  // マクロ層ノード追加間隔[m]
    float macro_far_node_distance_ = 18.0f;  // 中点側にもマクロ層ノードを追加する距離[m]
    float macro_node_merge_distance_ = 7.0f;  // マクロ層ノード統合距離（以下）[m]
    uint32_t macro_covered_yaw_min_keyframes_ = 2;  // 撮影済みyaw区画とみなす最低枚数
    double graph_node_count_log_rate_ = 1.0;  // ノード数・追跡率のINFO出力周波数[Hz]（通常は1.0）
    double graph_publish_rate_ = 30.0;  // 階層グラフ配信周波数[Hz]
    double marker_publish_rate_ = 2.0;  // RViz Marker配信周波数[Hz]
    double mapping_start_delay_ = 30.0;  // Open-VINSの最初の出力受信からマップ構築開始までの待機時間[s]
    bool open_vins_received_ = false;  // Open-VINS出力を受信したか
    ros::Time first_open_vins_received_at_;  // 最初のOpen-VINS出力を受信したROS時刻
    bool mapping_started_ = false;  // 待機を終えてマップ構築を開始したか
    double initial_goal_selection_delay_ = 15.0;  // 最初の学習によるmeso生成から目標選択までの待機[s]
    bool initial_goal_delay_complete_ = false;  // 初回目標の待機期間を終えたか
    bool initial_meso_goal_selected_ = false;  // 起動後に初回目標を確定したか
    float initial_goal_forward_half_angle_ = 0.7853981633974483f;  // 初回目標の前方半角[rad]
    bool first_learned_meso_generated_ = false;  // 起動後に学習で最初のノードが生成されたか
    ros::Time first_learned_meso_generated_at_;  // その生成時刻（ROS時刻）
    double connectivity_recovery_min_reachable_ratio_ = 0.10;  // 通常探索に必要な到達可能メソ層ノード比率
    ros::Time node_started_at_;  // Mapper起動時刻
    int64_t selected_meso_goal_id_ = -1;  // 現在選択中のメソ層目標ID
    std::unordered_set<int64_t> previously_selected_meso_goal_ids_;  // 過去に最終目標として選択済みのメソ層ID
    int64_t selected_macro_goal_id_ = -1;  // 現在継続探索中のマクロ層ID
    float selected_meso_goal_yaw_ = 0.0f;  // 現在目標の撮影yaw[rad]
    ros::Time selected_meso_goal_since_;  // 現在目標を選択した時刻
    bool publish_empty_goal_once_ = false;  // 到達直後に目標なし状態を先に配信する
    bool force_goal_reselection_ = false;  // Controllerからの最優先目標再検討要求
    bool connectivity_recovery_logged_active_ = false;  // 低連結復旧モードのログ済み状態
    uint64_t hierarchical_map_state_revision_ = 0;  // 同期状態の単調増加更新番号
    std::vector<int64_t> planned_meso_path_ids_;  // Controllerが採用中のメソ層経路ID列

    void recordOpenVinsReception(){
        if(open_vins_received_) return;
        open_vins_received_=true;
        first_open_vins_received_at_=ros::Time::now();
        logDecision("first Open-VINS output received; mapping start delay="+
            std::to_string(mapping_start_delay_)+" s");
    }

    bool mappingReady(){
        if(gng_capture_mode::kSecondCaptureFlight) return true;
        if(mapping_started_) return true;
        if(!open_vins_received_ || !ros::Time::isValid() ||
           (ros::Time::now()-first_open_vins_received_at_).toSec()<
               std::max(0.0,mapping_start_delay_)) return false;
        mapping_started_=true;
        updateMacroLayer();
        logDecision("Open-VINS mapping start delay completed; map construction enabled");
        return true;
    }

    void reachedMesoGoalCallback(const std_msgs::Int64::ConstPtr& msg){
        if(gng_capture_mode::kSecondCaptureFlight) return;
        if(selected_meso_goal_id_<0 || msg->data!=selected_meso_goal_id_){
            logDecision("ignored stale goal arrival notification: meso_id="+
                std::to_string(msg->data));
            return;
        }
        selected_meso_goal_id_=-1;
        selected_meso_goal_yaw_=0.0f;
        publish_empty_goal_once_=true;
        logDecision("goal arrival notification received: meso_id="+
            std::to_string(msg->data)+
            "; clear goal immediately and publish goal-less state before reselection");
        if(pose_received_ && extrinsic_received_ && !odometry_timed_out_)
            publishHierarchicalGraphs(ros::Time::now());
    }

    void unreachableMesoGoalCallback(const std_msgs::Int64::ConstPtr& msg){
        if(gng_capture_mode::kSecondCaptureFlight || msg->data<0 ||
           msg->data!=selected_meso_goal_id_) return;
        int index=-1;
        for(const auto& node:gng_.nodes)
            if(node.id>=0 && node.persistent_id==static_cast<uint64_t>(msg->data)){
                index=node.id; break;
            }
        if(index<0) return;
        // 目標だけ固定解除し、他の経路ノードの固定は維持する。
        std::vector<int64_t> frozen;
        for(const auto id:planned_meso_path_ids_)
            if(id!=msg->data) frozen.push_back(id);
        gng_.setFrozenPersistentNodes(frozen);
        if(!gng_.removeNode(index)) return;
        planned_meso_path_ids_=std::move(frozen);
        selected_meso_goal_id_=-1;
        selected_meso_goal_yaw_=0.0f;
        publish_empty_goal_once_=true;
        rebuildMesoComponentCache();
        updateMacroLayer();
        logDecision("removed unreachable meso goal: id="+std::to_string(msg->data));
        ROS_WARN_STREAM("removed unreachable meso goal " << msg->data << "; selecting a replacement");
        if(pose_received_ && extrinsic_received_ && !odometry_timed_out_)
            publishHierarchicalGraphs(ros::Time::now());
    }

    std::size_t activeMesoNodeCount() const {
        return static_cast<std::size_t>(std::count_if(
            gng_.nodes.begin(),gng_.nodes.end(),
            [](const GNG::NeuronNode<Eigen::Vector3f>& node){
                return node.id>=0;
            }));
    }

    void expandMesoNodeLimitIfNeeded(){
        const std::size_t active_count=activeMesoNodeCount();
        const int current_limit=std::max(
            START_NODE_NUM,gng_.maximumNodeCount());
        const double threshold=std::max(0.0,
            std::min(1.0,meso_node_limit_expansion_ratio_));
        if(static_cast<double>(active_count)<=
           threshold*static_cast<double>(current_limit)) return;
        const int increment=std::max(1,meso_node_limit_increment_);
        const int new_limit=current_limit+increment;
        gng_.setMaximumNodeCount(new_limit);
        meso_max_nodes_=new_limit;
        ROS_INFO_STREAM("expanded meso node limit: " << current_limit
            << " -> " << new_limit << " (active=" << active_count << ")");
    }

    void newMesoGoalRequestCallback(const std_msgs::Int64::ConstPtr& msg){
        if(gng_capture_mode::kSecondCaptureFlight) return;
        force_goal_reselection_=true;
        logDecision("goal replacement request accepted: requested_id="+
            std::to_string(msg->data)+"; priority reselection pending");
        if(pose_received_ && extrinsic_received_ && !odometry_timed_out_)
            publishHierarchicalGraphs(ros::Time::now());
    }

    void plannedMesoPathCallback(
        const std_msgs::Int64MultiArray::ConstPtr& msg){
        if(gng_capture_mode::kSecondCaptureFlight) return;
        planned_meso_path_ids_ = msg->data;
        std::vector<int64_t> frozen = planned_meso_path_ids_;
        if(selected_meso_goal_id_ >= 0 &&
           std::find(frozen.begin(), frozen.end(), selected_meso_goal_id_) ==
               frozen.end()){
            frozen.push_back(selected_meso_goal_id_);
        }
        gng_.setFrozenPersistentNodes(frozen);
    }

    bool isPlannedMesoPathEdge(uint64_t first,uint64_t second) const{
        for(std::size_t i=1;i<planned_meso_path_ids_.size();++i){
            const uint64_t previous=static_cast<uint64_t>(
                planned_meso_path_ids_[i-1]);
            const uint64_t current=static_cast<uint64_t>(
                planned_meso_path_ids_[i]);
            if((previous==first && current==second) ||
               (previous==second && current==first)) return true;
        }
        return false;
    }

    void initializeMacroLayer(){
        const GNG::NeuronNode<Eigen::Vector3f>* first_meso=nullptr;
        for(const auto& node : gng_.nodes){
            if(node.id<0) continue;
            macro_checked_meso_ids_.insert(node.persistent_id);
            if(first_meso==nullptr || node.id<first_meso->id)
                first_meso=&node;
        }
        if(first_meso==nullptr) return;
        MacroNode first_macro;
        first_macro.id=next_macro_node_id_++;
        first_macro.anchor_meso_id=first_meso->persistent_id;
        first_macro.position=first_meso->weight;
        macro_nodes_.push_back(first_macro);
    }

    // 同一macro・方向区画に複数ある場合は最も古いIDだけを保持する。
    void retainOneMicroPerMacroBin(){
        std::sort(micro_nodes_.begin(),micro_nodes_.end(),
            [](const MicroNode& a,const MicroNode& b){return a.id<b.id;});
        std::set<std::pair<int64_t,std::size_t>> seen;
        micro_nodes_.erase(std::remove_if(micro_nodes_.begin(),micro_nodes_.end(),
            [&](const MicroNode& micro){
                if(micro.tracked_feature_count==0) return false; // 推定候補は区画上限の対象外
                return !seen.emplace(micro.parent_macro_id,micro.yaw_bin).second;
            }),micro_nodes_.end());
    }

    void updateMacroLayer(){
        std::vector<const GNG::NeuronNode<Eigen::Vector3f>*> active_meso;
        std::unordered_map<uint64_t,
            const GNG::NeuronNode<Eigen::Vector3f>*> meso_by_persistent_id;
        for(const auto& node : gng_.nodes){
            if(node.id<0) continue;
            active_meso.push_back(&node);
            meso_by_persistent_id.emplace(node.persistent_id,&node);
        }
        if(active_meso.empty()){
            meso_to_macro_.clear();
            keyframe_to_macro_.assign(keyframe_poses_.size(),-1);
            for(auto& macro : macro_nodes_){
                macro.assigned_meso_count=0;
                macro.assigned_keyframe_count=0;
                macro.keyframe_yaw_bin_counts.fill(0);
            }
            return;
        }
        if(macro_nodes_.empty()) initializeMacroLayer();

        // Follow the corresponding meso node. If it was deleted, attach the
        // persistent macro node to the nearest remaining meso node instead.
        for(auto& macro : macro_nodes_){
            auto anchor=meso_by_persistent_id.find(macro.anchor_meso_id);
            if(anchor==meso_by_persistent_id.end()){
                const GNG::NeuronNode<Eigen::Vector3f>* nearest=nullptr;
                float nearest_squared=std::numeric_limits<float>::infinity();
                for(const auto* meso : active_meso){
                    const float squared=
                        (meso->weight-macro.position).squaredNorm();
                    if(squared<nearest_squared){
                        nearest_squared=squared;
                        nearest=meso;
                    }
                }
                macro.anchor_meso_id=nearest->persistent_id;
                anchor=meso_by_persistent_id.find(macro.anchor_meso_id);
            }
            macro.position=anchor->second->weight;
        }

        // Only newly created meso nodes trigger macro insertion. A meso node
        // at least 4 m from every macro creates a macro at its own position.
        // At 8 m or farther, also create a relay macro at the meso node
        // nearest the midpoint to the previously nearest macro.
        const float insertion_distance=
            std::max(macro_node_insertion_distance_,0.0f);
        const float far_distance=std::max(
            macro_far_node_distance_,insertion_distance);
        const auto has_macro_anchor=[&](uint64_t meso_id){
            return std::any_of(
                macro_nodes_.begin(),macro_nodes_.end(),
                [meso_id](const MacroNode& macro){
                    return macro.anchor_meso_id==meso_id;
                });
        };
        const auto add_macro=[&](
            const GNG::NeuronNode<Eigen::Vector3f>* meso){
            if(meso==nullptr || has_macro_anchor(meso->persistent_id))
                return false;
            MacroNode macro;
            macro.id=next_macro_node_id_++;
            macro.anchor_meso_id=meso->persistent_id;
            macro.position=meso->weight;
            macro_nodes_.push_back(macro);
            macro_checked_meso_ids_.insert(meso->persistent_id);
            return true;
        };
        for(const auto* meso : active_meso){
            if(macro_checked_meso_ids_.count(meso->persistent_id)!=0) continue;
            float nearest_distance=std::numeric_limits<float>::infinity();
            const MacroNode* nearest_macro=nullptr;
            for(const auto& macro : macro_nodes_){
                const float distance=(meso->weight-macro.position).norm();
                if(distance<nearest_distance){
                    nearest_distance=distance;
                    nearest_macro=&macro;
                }
            }
            if(nearest_distance<insertion_distance){
                macro_checked_meso_ids_.insert(meso->persistent_id);
                continue;
            }

            // Save the midpoint before push_back potentially invalidates the
            // pointer into macro_nodes_.
            const Eigen::Vector3f midpoint=nearest_macro==nullptr
                ? meso->weight
                : 0.5f*(meso->weight+nearest_macro->position);
            const bool needs_relay=nearest_distance>=far_distance;
            add_macro(meso);

            if(needs_relay){
                const GNG::NeuronNode<Eigen::Vector3f>* midpoint_meso=nullptr;
                float midpoint_distance_squared=
                    std::numeric_limits<float>::infinity();
                for(const auto* candidate : active_meso){
                    const float squared=
                        (candidate->weight-midpoint).squaredNorm();
                    if(squared<midpoint_distance_squared){
                        midpoint_distance_squared=squared;
                        midpoint_meso=candidate;
                    }
                }
                // Do not create two macros anchored to the same meso node.
                add_macro(midpoint_meso);
            }
        }

        // Merge the closest macro pair repeatedly while its separation is at
        // most the configured threshold. The replacement receives a new
        // persistent macro ID and is placed at the exact pair midpoint. It is
        // then anchored to the nearest active meso node and directly follows
        // that meso node from the next macro-layer update onward.
        const float macro_merge_distance=
            std::max(macro_node_merge_distance_,0.0f);
        if(macro_merge_distance>0.0f){
            while(macro_nodes_.size()>=2){
                std::size_t first=macro_nodes_.size();
                std::size_t second=macro_nodes_.size();
                float closest=std::numeric_limits<float>::infinity();
                for(std::size_t i=0;i<macro_nodes_.size();++i){
                    for(std::size_t j=i+1;j<macro_nodes_.size();++j){
                        const float distance=(macro_nodes_[i].position-
                            macro_nodes_[j].position).norm();
                        if(distance<=macro_merge_distance && distance<closest){
                            closest=distance;
                            first=i;
                            second=j;
                        }
                    }
                }
                if(first>=macro_nodes_.size()) break;

                const int64_t old_first_id=macro_nodes_[first].id;
                const int64_t old_second_id=macro_nodes_[second].id;
                const Eigen::Vector3f midpoint=0.5f*(
                    macro_nodes_[first].position+
                    macro_nodes_[second].position);
                const GNG::NeuronNode<Eigen::Vector3f>* nearest_meso=nullptr;
                float nearest_squared=std::numeric_limits<float>::infinity();
                for(const auto* meso : active_meso){
                    const float squared=(meso->weight-midpoint).squaredNorm();
                    if(squared<nearest_squared){
                        nearest_squared=squared;
                        nearest_meso=meso;
                    }
                }

                MacroNode merged;
                merged.id=next_macro_node_id_++;
                merged.anchor_meso_id=nearest_meso->persistent_id;
                merged.position=midpoint;

                macro_nodes_.erase(macro_nodes_.begin()+second);
                macro_nodes_.erase(macro_nodes_.begin()+first);
                macro_nodes_.push_back(merged);
                for(auto& micro : micro_nodes_){
                    if(micro.parent_macro_id==old_first_id ||
                       micro.parent_macro_id==old_second_id)
                        micro.parent_macro_id=merged.id;
                }
                retainOneMicroPerMacroBin();
                if(selected_macro_goal_id_==old_first_id ||
                   selected_macro_goal_id_==old_second_id)
                    selected_macro_goal_id_=merged.id;
            }
        }

        // Assign every meso node to its nearest macro node and count members.
        meso_to_macro_.clear();
        for(auto& macro : macro_nodes_) macro.assigned_meso_count=0;
        for(const auto* meso : active_meso){
            MacroNode* nearest=nullptr;
            float nearest_squared=std::numeric_limits<float>::infinity();
            for(auto& macro : macro_nodes_){
                const float squared=
                    (meso->weight-macro.position).squaredNorm();
                if(squared<nearest_squared){
                    nearest_squared=squared;
                    nearest=&macro;
                }
            }
            meso_to_macro_[meso->persistent_id]=nearest->id;
            if(nearest->assigned_meso_count<
               std::numeric_limits<uint32_t>::max())
                ++nearest->assigned_meso_count;
        }

        updateMacroKeyframeAssignments();

        saveMapIfExplorationComplete();
    }

    void updateMacroKeyframeAssignments(){
        keyframe_to_macro_.assign(keyframe_poses_.size(),-1);
        for(auto& macro : macro_nodes_){
            macro.assigned_keyframe_count=0;
            macro.keyframe_yaw_bin_counts.fill(0);
        }
        if(macro_nodes_.empty()) return;

        std::vector<const GNG::NeuronNode<Eigen::Vector3f>*> active_meso;
        for(const auto& node : gng_.nodes)
            if(node.id>=0) active_meso.push_back(&node);
        if(active_meso.empty()) return;

        for(std::size_t index=0;index<keyframe_poses_.size();++index){
            const auto& keyframe=keyframe_poses_[index];
            const GNG::NeuronNode<Eigen::Vector3f>* nearest_meso=nullptr;
            float nearest_squared=std::numeric_limits<float>::infinity();
            for(const auto* meso : active_meso){
                const float squared=
                    (meso->weight-keyframe.pose.position).squaredNorm();
                if(squared<nearest_squared){
                    nearest_squared=squared;
                    nearest_meso=meso;
                }
            }
            const auto parent=meso_to_macro_.find(
                nearest_meso->persistent_id);
            if(parent==meso_to_macro_.end()) continue;
            const float nearest_meso_distance=std::sqrt(nearest_squared);
            keyframe_to_macro_[index]=parent->second;
            for(auto& macro : macro_nodes_){
                if(macro.id!=parent->second) continue;
                if(macro.assigned_keyframe_count<
                   std::numeric_limits<uint32_t>::max())
                    ++macro.assigned_keyframe_count;
                float viewing_yaw=0.0f;
                if(cameraForwardYaw(keyframe.pose.orientation,viewing_yaw)){
                    const float pi=3.14159265358979323846f;
                    const float bin_width=pi/3.0f;
                    int bin=static_cast<int>(std::floor(
                        (viewing_yaw+pi)/bin_width));
                    bin=std::max(0,std::min(5,bin));
                    uint32_t& count=macro.keyframe_yaw_bin_counts[
                        static_cast<std::size_t>(bin)];
                    const bool already_registered=std::any_of(
                        micro_nodes_.begin(),micro_nodes_.end(),
                        [&](const MicroNode& existing){
                            return existing.tracked_feature_count>0 &&
                                existing.parent_macro_id==macro.id &&
                                existing.yaw_bin==static_cast<std::size_t>(bin);
                        });
                    if(!already_registered &&
                       nearest_meso_distance<=
                           micro_max_nearest_meso_distance_ &&
                       keyframe.tracked_feature_count>=
                           minimum_micro_tracked_features_){
                        MicroNode micro;
                        micro.id=next_micro_node_id_++;
                        micro.parent_macro_id=macro.id;
                        micro.yaw_bin=static_cast<std::size_t>(bin);
                        micro.pose=keyframe.pose;
                        micro.tracked_feature_count=
                            keyframe.tracked_feature_count;
                        micro.visible_meso_node_count=
                            countVisibleMesoNodes(
                                keyframe.pose.position,viewing_yaw,
                                active_meso);
                        micro_nodes_.push_back(micro);
                    }
                    if(count<std::numeric_limits<uint32_t>::max()) ++count;
                }
                break;
            }
        }
    }

    static bool cameraForwardYaw(const Eigen::Quaternionf& orientation,
                                 float& yaw){
        // The camera optical axis is local +Z. Its global XY projection gives
        // the horizontal shooting direction used by the six yaw bins.
        const Eigen::Vector3f forward=
            orientation*Eigen::Vector3f::UnitZ();
        if(std::hypot(forward.x(),forward.y())<1.0e-4f) return false;
        yaw=std::atan2(forward.y(),forward.x());
        return true;
    }

    uint32_t countVisibleMesoNodes(
        const Eigen::Vector3f& position,float viewing_yaw,
        const std::vector<const GNG::NeuronNode<Eigen::Vector3f>*>& nodes)
        const {
        uint32_t count=0;
        for(const auto* node : nodes){
            const Eigen::Vector3f offset=node->weight-position;
            const float horizontal_distance=std::hypot(
                offset.x(),offset.y());
            if(horizontal_distance<1.0e-4f) continue;
            const float node_yaw=std::atan2(offset.y(),offset.x());
            const float yaw_error=std::atan2(
                std::sin(node_yaw-viewing_yaw),
                std::cos(node_yaw-viewing_yaw));
            if(std::fabs(yaw_error)>micro_meso_view_half_angle_) continue;
            if(count<std::numeric_limits<uint32_t>::max()) ++count;
        }
        return count;
    }

    using PersistentEdge = std::pair<uint64_t, uint64_t>;
    struct MesoEdgeObstacleState {
        uint32_t consecutive_detections = 0;
        bool checked = false;
        uint64_t obstacle_revision = 0;
        Eigen::Vector3f last_start = Eigen::Vector3f::Zero();
        Eigen::Vector3f last_end = Eigen::Vector3f::Zero();
    };
    std::map<PersistentEdge, MesoEdgeObstacleState> meso_edge_obstacle_states_;
    std::unordered_map<uint64_t, uint32_t> meso_isolated_node_counts_;
    std::map<PersistentEdge, uint32_t> meso_node_merge_counts_;
    std::unordered_map<uint64_t,int> meso_component_id_;  // 永続meso ID別連結成分
    std::unordered_map<int,std::vector<int>> meso_component_nodes_;  // 成分別内部ノードID
    gng_mapper::TopologicalGraph latest_meso_graph_;  // Marker用最新mesoグラフ
    gng_mapper::TopologicalGraph latest_macro_graph_;  // Marker用最新macroグラフ
    bool graph_cache_valid_ = false;  // Marker用グラフを生成済みか
    ros::Time latest_graph_stamp_;  // 最新学習結果の時刻

    std::set<PersistentEdge> mesoPersistentEdges() const {
        std::set<PersistentEdge> result;
        for(const auto& item : gng_.edges_per_node){
            const int from=item.first;
            if(from<0 || from>=static_cast<int>(gng_.nodes.size()) ||
               gng_.nodes[from].id<0) continue;
            for(const int to : item.second){
                if(to<0 || to>=static_cast<int>(gng_.nodes.size()) ||
                   gng_.nodes[to].id<0) continue;
                const uint64_t first=std::min(
                    gng_.nodes[from].persistent_id,gng_.nodes[to].persistent_id);
                const uint64_t second=std::max(
                    gng_.nodes[from].persistent_id,gng_.nodes[to].persistent_id);
                result.emplace(first,second);
            }
        }
        return result;
    }

    static bool ensureDirectoryExists(const std::string& directory){
        if(directory.empty() || directory=="/") return true;
        struct stat status;
        if(::stat(directory.c_str(),&status)==0)
            return S_ISDIR(status.st_mode);
        if(errno!=ENOENT) return false;

        const std::size_t separator=directory.find_last_of('/');
        if(separator!=std::string::npos && separator>0 &&
           !ensureDirectoryExists(directory.substr(0,separator)))
            return false;
        if(::mkdir(directory.c_str(),0755)==0 || errno==EEXIST) return true;
        return false;
    }

    bool ensureMapStateDirectory() const {
        const std::size_t separator=map_state_file_.find_last_of('/');
        if(separator==std::string::npos) return true;
        const std::string directory=separator==0
            ?std::string("/"):map_state_file_.substr(0,separator);
        if(ensureDirectoryExists(directory)) return true;
        ROS_ERROR_STREAM("failed to create map state directory: "
            << directory << " (" << std::strerror(errno) << ")");
        return false;
    }

    // 実観測済み自由空間の境界らしさをグラフ接続から近似する。
    // 未観測空間や遮蔽を直接検出するものではない。
    void updateBoundaryViewCandidates(){
        constexpr float pi=3.14159265358979323846f;
        using Node = GNG::NeuronNode<Eigen::Vector3f>;
        struct BoundaryDirection { const Node* node; float outward_yaw; float gap; };
        std::vector<const Node*> nodes;
        std::vector<BoundaryDirection> boundary;
        for(const auto& node:gng_.nodes) if(node.id>=0) nodes.push_back(&node);
        for(const auto* node:nodes){
            const auto found=gng_.edges_per_node.find(node->id);
            if(found==gng_.edges_per_node.end() || found->second.empty()) continue;
            std::vector<float> bearings;
            for(const int id:found->second){
                if(id<0 || id>=static_cast<int>(gng_.nodes.size()) || gng_.nodes[id].id<0) continue;
                const Eigen::Vector3f delta=gng_.nodes[id].weight-node->weight;
                if(std::hypot(delta.x(),delta.y())>1e-4f)
                    bearings.push_back(std::atan2(delta.y(),delta.x()));
            }
            // 水平エッジがなければ外向き方向は決定できない。
            if(bearings.empty()) continue;
            std::sort(bearings.begin(),bearings.end());
            float gap_start=bearings.back();
            float largest_gap=bearings.front()+2.0f*pi-bearings.back();
            for(std::size_t i=1;i<bearings.size();++i){
                const float gap=bearings[i]-bearings[i-1];
                if(gap>largest_gap){ largest_gap=gap; gap_start=bearings[i-1]; }
            }
            if(found->second.size()<=2 || largest_gap>=pi){
                const float center=gap_start+0.5f*largest_gap;
                boundary.push_back({node,std::atan2(std::sin(center),std::cos(center)),largest_gap});
            }
        }
        std::unordered_set<uint64_t> boundary_ids;
        for(const auto& item:boundary) boundary_ids.insert(item.node->persistent_id);
        boundary_meso_ids_=boundary_ids;
        std::map<int64_t,std::vector<BoundaryViewCandidate>> candidates;
        const float cluster_radius=std::max(0.0f,boundary_cluster_radius_);
        for(const auto& seed:boundary){
            const auto parent=meso_to_macro_.find(seed.node->persistent_id);
            if(parent==meso_to_macro_.end()) continue;
            std::vector<const BoundaryDirection*> cluster;
            Eigen::Vector3f centroid=Eigen::Vector3f::Zero();
            Eigen::Vector2f outward=Eigen::Vector2f::Zero();
            for(const auto& item:boundary){
                const auto item_parent=meso_to_macro_.find(item.node->persistent_id);
                if(item_parent==meso_to_macro_.end() || item_parent->second!=parent->second ||
                   (item.node->weight-seed.node->weight).norm()>cluster_radius) continue;
                cluster.push_back(&item);
                centroid+=item.node->weight;
                outward+=Eigen::Vector2f(std::cos(item.outward_yaw),std::sin(item.outward_yaw));
            }
            if(cluster.size()<static_cast<std::size_t>(std::max(1,boundary_cluster_min_nodes_)) ||
               outward.norm()<1e-4f) continue;
            centroid/=static_cast<float>(cluster.size());
            outward.normalize();
            const float yaw=std::atan2(outward.y(),outward.x());
            for(const auto* node:nodes){
                const auto node_parent=meso_to_macro_.find(node->persistent_id);
                if(node_parent==meso_to_macro_.end() || node_parent->second!=parent->second ||
                   boundary_ids.count(node->persistent_id)) continue;
                const auto edges=gng_.edges_per_node.find(node->id);
                if(edges==gng_.edges_per_node.end() || edges->second.empty()) continue;
                const Eigen::Vector2f toward(centroid.x()-node->weight.x(),centroid.y()-node->weight.y());
                const float inset=toward.dot(outward);
                if(inset<std::max(0.0f,boundary_view_min_inset_) ||
                   inset>std::max(boundary_view_min_inset_,boundary_view_max_inset_)) continue;
                uint32_t visible=0;
                for(const auto* target:cluster){
                    const Eigen::Vector3f delta=target->node->weight-node->weight;
                    const float horizontal=std::hypot(delta.x(),delta.y());
                    if(horizontal<1e-4f) continue;
                    const float difference=std::atan2(std::sin(std::atan2(delta.y(),delta.x())-yaw),
                                                      std::cos(std::atan2(delta.y(),delta.x())-yaw));
                    if(std::abs(difference)<=micro_meso_view_half_angle_ &&
                       std::abs(std::atan2(delta.z(),horizontal))<=boundary_view_vertical_half_angle_)
                        ++visible;
                }
                if(visible<static_cast<uint32_t>(std::max(1,boundary_cluster_min_nodes_))) continue;
                BoundaryViewCandidate candidate;
                candidate.macro_id=parent->second;
                candidate.meso_id=node->persistent_id;
                candidate.position=node->weight;
                candidate.yaw=yaw;
                candidate.visible_boundary_count=visible;
                candidates[parent->second].push_back(candidate);
            }
        }
        for(auto& entry:candidates){
            auto& values=entry.second;
            std::sort(values.begin(),values.end(),[](const BoundaryViewCandidate& a,const BoundaryViewCandidate& b){
                if(a.visible_boundary_count!=b.visible_boundary_count)
                    return a.visible_boundary_count>b.visible_boundary_count;
                if(a.meso_id!=b.meso_id) return a.meso_id<b.meso_id;
                return a.yaw<b.yaw;
            });
        }
        boundary_view_candidates_.swap(candidates);
    }

    void boundaryViewTimerCallback(const ros::TimerEvent&){
        if(gng_capture_mode::kSecondCaptureFlight || !mapping_started_ || odometry_timed_out_) return;
        updateBoundaryViewCandidates();
    }

    std::vector<MicroNode> microNodesForSave(int64_t& next_id){
        constexpr float pi=3.14159265358979323846f;
        updateBoundaryViewCandidates(); // 保存直前のグラフで最終再評価する。
        std::vector<MicroNode> result;
        // 推定候補は保存ごとに置き換える。実撮影由来のmicroは残す。
        for(const auto& node:micro_nodes_)
            if(node.tracked_feature_count>0) result.push_back(node);
        next_id=next_micro_node_id_;
        for(const auto& entry:boundary_view_candidates_){
            int added=0;
            std::vector<BoundaryViewCandidate> chosen;
            for(const auto& candidate:entry.second){
                if(added>=std::max(0,boundary_view_max_per_macro_)) break;
                bool duplicate=false;
                for(const auto& existing:result){
                    if(existing.parent_macro_id!=candidate.macro_id) continue;
                    float existing_yaw=0.0f;
                    if(!cameraForwardYaw(existing.pose.orientation,existing_yaw)) continue;
                    const float delta=std::atan2(std::sin(candidate.yaw-existing_yaw),
                                                 std::cos(candidate.yaw-existing_yaw));
                    if((candidate.position-existing.pose.position).norm()<boundary_view_duplicate_distance_ &&
                       std::abs(delta)<boundary_view_duplicate_yaw_){ duplicate=true; break; }
                }
                if(duplicate) continue;
                for(const auto& previous:chosen){
                    const float delta=std::atan2(std::sin(candidate.yaw-previous.yaw),
                                                 std::cos(candidate.yaw-previous.yaw));
                    if((candidate.position-previous.position).norm()<boundary_view_duplicate_distance_ &&
                       std::abs(delta)<boundary_view_duplicate_yaw_){ duplicate=true; break; }
                }
                if(duplicate) continue;
                MicroNode micro;
                micro.id=next_id++;
                micro.parent_macro_id=candidate.macro_id;
                micro.yaw_bin=static_cast<std::size_t>(std::max(0,std::min(5,
                    static_cast<int>(std::floor((candidate.yaw+pi)/(pi/3.0f))))));
                micro.pose.position=candidate.position;
                // 光学座標の+Zが指定yaw、-Yが鉛直上を向く姿勢。
                const float c=std::cos(candidate.yaw),s=std::sin(candidate.yaw);
                Eigen::Matrix3f rotation;
                rotation.col(0)=Eigen::Vector3f(s,-c,0.0f);
                rotation.col(1)=Eigen::Vector3f(0.0f,0.0f,-1.0f);
                rotation.col(2)=Eigen::Vector3f(c,s,0.0f);
                micro.pose.orientation=Eigen::Quaternionf(rotation).normalized();
                micro.tracked_feature_count=0; // 推定候補。実撮影の追跡点数ではない。
                micro.visible_meso_node_count=candidate.visible_boundary_count;
                result.push_back(micro);
                chosen.push_back(candidate);
                ++added;
            }
        }
        return result;
    }

    void saveMapOnShutdown(){
        if(shutdown_map_save_attempted_ || !save_map_ ||
           gng_capture_mode::kSecondCaptureFlight) return;
        shutdown_map_save_attempted_=true;
        std::cerr << "[gng_mapper] shutdown detected; saving topological map to "
                  << map_state_file_ << std::endl;
        if(!saveMapState("node shutdown")){
            std::cerr << "[gng_mapper] ERROR: topological map was not saved: "
                      << map_state_file_ << std::endl;
            ROS_ERROR_STREAM("topological map was not saved during shutdown: "
                << map_state_file_);
        }else{
            std::cerr << "[gng_mapper] saved reusable topological map "
                      << "(node shutdown) to " << map_state_file_ << std::endl;
        }
    }

    bool saveMapState(const std::string& reason){
        if(!save_map_ || gng_capture_mode::kSecondCaptureFlight) return false;
        std::vector<const GNG::NeuronNode<Eigen::Vector3f>*> active_nodes;
        for(const auto& node : gng_.nodes)
            if(node.id>=0) active_nodes.push_back(&node);
        if(active_nodes.empty()){
            ROS_WARN_STREAM("topological map save skipped because no active "
                "meso nodes exist: " << map_state_file_);
            return false;
        }
        if(!ensureMapStateDirectory()) return false;

        int64_t next_saved_micro_id=next_micro_node_id_;
        const std::vector<MicroNode> saved_micros=microNodesForSave(next_saved_micro_id);

        const std::string temporary=map_state_file_+".tmp";
        std::ofstream output(temporary.c_str(),std::ios::trunc);
        if(!output){
            ROS_ERROR_STREAM("failed to open map state file for writing: "
                << temporary);
            return false;
        }
        output << std::setprecision(17);
        output << "GNG_MAPPER_MAP_V3\n";
        output << "MESO_LIMIT " << gng_.maximumNodeCount() << "\n";
        output << "MESO_LEARNING " << gng_.n_learning << "\n";
        output << "MESO_NODES " << active_nodes.size() << "\n";
        for(const auto* node : active_nodes){
            output << node->persistent_id << ' '
                << node->weight.x() << ' ' << node->weight.y() << ' '
                << node->weight.z() << ' ' << node->error << ' '
                << node->observation_count << "\n";
        }
        const auto meso_edges=mesoPersistentEdges();
        output << "MESO_EDGES " << meso_edges.size() << "\n";
        for(const auto& edge : meso_edges)
            output << edge.first << ' ' << edge.second << "\n";

        output << "MACRO_NODES " << macro_nodes_.size() << "\n";
        for(const auto& macro : macro_nodes_)
            output << macro.id << ' ' << macro.anchor_meso_id << ' '
                << macro.position.x() << ' ' << macro.position.y() << ' '
                << macro.position.z() << "\n";
        output << "NEXT_MACRO_ID " << next_macro_node_id_ << "\n";
        // 既存V3フォーマットとの互換性のため空のエッジ欄を残す。
        output << "MACRO_EDGES 0\n";
        output << "MACRO_CHECKED_MESO " << macro_checked_meso_ids_.size()
               << "\n";
        for(const uint64_t id : macro_checked_meso_ids_) output << id << "\n";
        output << "MESO_TO_MACRO " << meso_to_macro_.size() << "\n";
        for(const auto& item : meso_to_macro_)
            output << item.first << ' ' << item.second << "\n";

        output << "EDGE_STATES " << meso_edge_obstacle_states_.size()
               << "\n";
        for(const auto& item : meso_edge_obstacle_states_)
            output << item.first.first << ' ' << item.first.second << ' '
                << item.second.consecutive_detections << ' '
                << 0 << ' ' << 0 << "\n";
        output << "ISOLATED_COUNTS " << meso_isolated_node_counts_.size()
               << "\n";
        for(const auto& item : meso_isolated_node_counts_)
            output << item.first << ' ' << item.second << "\n";
        output << "MERGE_COUNTS " << meso_node_merge_counts_.size() << "\n";
        for(const auto& item : meso_node_merge_counts_)
            output << item.first.first << ' ' << item.first.second << ' '
                << item.second << "\n";

        output << "MICRO_NODES " << saved_micros.size() << "\n";
        for(const auto& micro : saved_micros)
            output << micro.id << ' ' << micro.parent_macro_id << ' '
                << micro.yaw_bin << ' '
                << micro.pose.position.x() << ' '
                << micro.pose.position.y() << ' '
                << micro.pose.position.z() << ' '
                << micro.pose.orientation.x() << ' '
                << micro.pose.orientation.y() << ' '
                << micro.pose.orientation.z() << ' '
                << micro.pose.orientation.w() << ' '
                << micro.tracked_feature_count << ' '
                << micro.visible_meso_node_count << "\n";
        output << "NEXT_MICRO_ID " << next_saved_micro_id << "\n";
        output << "MICRO_EDGES 0\nEND\n";
        output.flush();
        if(!output){
            ROS_ERROR_STREAM("failed while writing map state file: "
                << temporary);
            return false;
        }
        output.close();
        if(std::rename(temporary.c_str(),map_state_file_.c_str())!=0){
            ROS_ERROR_STREAM("failed to replace map state file: "
                << map_state_file_ << " (" << std::strerror(errno) << ")");
            return false;
        }
        ROS_INFO_STREAM("saved reusable topological map (" << reason << ") to "
            << map_state_file_ << ": meso=" << active_nodes.size()
            << ", macro=" << macro_nodes_.size()
            << ", micro=" << saved_micros.size()
            << ", keyframe counts intentionally reset on reload");
        return true;
    }

    bool loadMapState(){
        if(!save_map_ && !gng_capture_mode::kSecondCaptureFlight) return false;
        std::ifstream input(map_state_file_.c_str());
        if(!input) return false;
        ROS_INFO_STREAM("topological map file found; validating and loading: "
            << map_state_file_);
        const auto expect=[&](const char* expected){
            std::string token;
            return static_cast<bool>(input>>token) && token==expected;
        };
        std::string header;
        if(!(input>>header) ||
           (header!="GNG_MAPPER_MAP_V1" && header!="GNG_MAPPER_MAP_V2" &&
            header!="GNG_MAPPER_MAP_V3")){
            ROS_ERROR_STREAM("unsupported map state format: "
                << map_state_file_);
            return false;
        }

        int restored_limit=0;
        int restored_learning=0;
        std::size_t count=0;
        if(!expect("MESO_LIMIT") || !(input>>restored_limit) ||
           !expect("MESO_LEARNING") || !(input>>restored_learning) ||
           !expect("MESO_NODES") || !(input>>count)) return false;
        std::vector<GNG::NeuronNode<Eigen::Vector3f>> restored_nodes;
        restored_nodes.reserve(count);
        for(std::size_t i=0;i<count;++i){
            GNG::NeuronNode<Eigen::Vector3f> node;
            float x=0.0f,y=0.0f,z=0.0f;
            if(!(input>>node.persistent_id>>x>>y>>z>>node.error
                 >>node.observation_count)) return false;
            node.weight=Eigen::Vector3f(x,y,z);
            restored_nodes.push_back(node);
        }
        if(!expect("MESO_EDGES") || !(input>>count)) return false;
        std::vector<PersistentEdge> restored_meso_edges(count);
        for(auto& edge : restored_meso_edges)
            if(!(input>>edge.first>>edge.second)) return false;

        if(!expect("MACRO_NODES") || !(input>>count)) return false;
        std::vector<MacroNode> restored_macros;
        restored_macros.reserve(count);
        for(std::size_t i=0;i<count;++i){
            MacroNode macro;
            float x=0.0f,y=0.0f,z=0.0f;
            if(!(input>>macro.id>>macro.anchor_meso_id>>x>>y>>z)) return false;
            macro.position=Eigen::Vector3f(x,y,z);
            macro.assigned_meso_count=0;
            macro.assigned_keyframe_count=0;
            macro.keyframe_yaw_bin_counts.fill(0);
            restored_macros.push_back(macro);
        }
        int64_t restored_next_macro_id=1;
        if(!expect("NEXT_MACRO_ID") || !(input>>restored_next_macro_id) ||
           !expect("MACRO_EDGES") || !(input>>count)) return false;
        for(std::size_t i=0;i<count;++i){
            std::pair<int64_t,int64_t> edge;
            if(!(input>>edge.first>>edge.second)) return false;
        }
        if(!expect("MACRO_CHECKED_MESO") || !(input>>count)) return false;
        std::unordered_set<uint64_t> restored_checked;
        for(std::size_t i=0;i<count;++i){
            uint64_t id=0;
            if(!(input>>id)) return false;
            restored_checked.insert(id);
        }
        if(!expect("MESO_TO_MACRO") || !(input>>count)) return false;
        std::unordered_map<uint64_t,int64_t> restored_parents;
        for(std::size_t i=0;i<count;++i){
            uint64_t meso_id=0;
            int64_t macro_id=-1;
            if(!(input>>meso_id>>macro_id)) return false;
            restored_parents[meso_id]=macro_id;
        }

        if(!expect("EDGE_STATES") || !(input>>count)) return false;
        std::map<PersistentEdge,MesoEdgeObstacleState> restored_edge_states;
        for(std::size_t i=0;i<count;++i){
            PersistentEdge edge;
            MesoEdgeObstacleState state;
            uint32_t ignored_clear=0;
            int ignored_blocked=0;
            if(!(input>>edge.first>>edge.second>>state.consecutive_detections
                 >>ignored_clear>>ignored_blocked)) return false;
            restored_edge_states[edge]=state;
        }
        if(!expect("ISOLATED_COUNTS") || !(input>>count)) return false;
        std::unordered_map<uint64_t,uint32_t> restored_isolated;
        for(std::size_t i=0;i<count;++i){
            uint64_t id=0;
            uint32_t value=0;
            if(!(input>>id>>value)) return false;
            restored_isolated[id]=value;
        }
        if(!expect("MERGE_COUNTS") || !(input>>count)) return false;
        std::map<PersistentEdge,uint32_t> restored_merge;
        for(std::size_t i=0;i<count;++i){
            PersistentEdge edge;
            uint32_t value=0;
            if(!(input>>edge.first>>edge.second>>value)) return false;
            restored_merge[edge]=value;
        }
        std::size_t micro_count=0,micro_edges=0;
        if(!expect("MICRO_NODES") || !(input>>micro_count)) return false;
        std::vector<MicroNode> restored_micros;
        restored_micros.reserve(micro_count);
        for(std::size_t i=0;i<micro_count;++i){
            MicroNode micro;
            float px=0.0f,py=0.0f,pz=0.0f;
            float qx=0.0f,qy=0.0f,qz=0.0f,qw=1.0f;
            if(!(input>>micro.id>>micro.parent_macro_id>>micro.yaw_bin
                 >>px>>py>>pz>>qx>>qy>>qz>>qw)) return false;
            if(header=="GNG_MAPPER_MAP_V3" &&
               !(input>>micro.tracked_feature_count
                      >>micro.visible_meso_node_count)) return false;
            // V2以前には追跡点数欄がない。既存の実撮影ノードとして保持する。
            if(header!="GNG_MAPPER_MAP_V3") micro.tracked_feature_count=1;
            if(micro.yaw_bin>=6) return false;
            micro.pose.position=Eigen::Vector3f(px,py,pz);
            micro.pose.orientation=Eigen::Quaternionf(qw,qx,qy,qz);
            if(micro.pose.orientation.norm()<1.0e-6f)
                micro.pose.orientation=Eigen::Quaternionf::Identity();
            else micro.pose.orientation.normalize();
            restored_micros.push_back(micro);
        }
        int64_t restored_next_micro_id=1;
        if(header=="GNG_MAPPER_MAP_V2" ||
           header=="GNG_MAPPER_MAP_V3"){
            if(!expect("NEXT_MICRO_ID") ||
               !(input>>restored_next_micro_id)) return false;
        }else if(micro_count!=0){
            return false;
        }
        if(!expect("MICRO_EDGES") || !(input>>micro_edges) || micro_edges!=0 ||
           !expect("END")) return false;

        meso_max_nodes_=std::max(START_NODE_NUM,restored_limit);
        gng_.setMaximumNodeCount(meso_max_nodes_);
        if(!gng_.restoreState(
               restored_nodes,restored_meso_edges,restored_learning)) return false;
        macro_nodes_.swap(restored_macros);
        macro_checked_meso_ids_.swap(restored_checked);
        meso_to_macro_.swap(restored_parents);
        meso_edge_obstacle_states_.swap(restored_edge_states);
        meso_isolated_node_counts_.swap(restored_isolated);
        meso_node_merge_counts_.swap(restored_merge);
        next_macro_node_id_=std::max<int64_t>(1,restored_next_macro_id);
        micro_nodes_.swap(restored_micros);
        retainOneMicroPerMacroBin();
        next_micro_node_id_=std::max<int64_t>(1,restored_next_micro_id);

        for(auto& macro : macro_nodes_) macro.assigned_meso_count=0;
        for(const auto& parent : meso_to_macro_){
            for(auto& macro : macro_nodes_){
                if(macro.id!=parent.second) continue;
                if(macro.assigned_meso_count<
                   std::numeric_limits<uint32_t>::max())
                    ++macro.assigned_meso_count;
                break;
            }
        }

        // Exploration observations belong to the new flight and are always
        // reset even though the learned topology and GNG state are reused.
        keyframe_poses_.clear();
        keyframe_to_macro_.clear();
        keyframe_image_.release();
        keyframe_features_.clear();
        for(auto& macro : macro_nodes_){
            macro.assigned_keyframe_count=0;
            macro.keyframe_yaw_bin_counts.fill(0);
        }
        selected_meso_goal_id_=-1;
        selected_macro_goal_id_=-1;
        selected_meso_goal_yaw_=0.0f;
        planned_meso_path_ids_.clear();
        gng_.setFrozenPersistentNodes({});
        map_loaded_=true;
        ROS_INFO_STREAM("loaded reusable topological map from "
            << map_state_file_ << ": meso=" << restored_nodes.size()
            << ", macro=" << macro_nodes_.size()
            << ", micro=" << micro_nodes_.size()
            << ", keyframe counts reset to zero");
        return true;
    }

    void saveMapIfExplorationComplete(){
        if(!save_map_ || macro_nodes_.empty()) return;
        bool complete=true;
        for(const auto& macro : macro_nodes_){
            for(const uint32_t count : macro.keyframe_yaw_bin_counts){
                if(count<macro_covered_yaw_min_keyframes_){
                    complete=false;
                    break;
                }
            }
            if(!complete) break;
        }
        if(!complete){
            completion_map_saved_=false;
            return;
        }
        if(!completion_map_saved_){
            completion_map_saved_=saveMapState("exploration complete");
        }
    }

    void updateMesoEdgeObstacleDetections(
        const pcl::PointCloud<pcl::PointXYZ>& obstacles){
        const float clearance=std::max(new_edge_obstacle_clearance_,0.0f);
        const float clearance_squared=clearance*clearance;
        const uint32_t detection_limit=static_cast<uint32_t>(
            std::max(meso_edge_obstacle_detection_limit_,1));
        std::vector<std::pair<int,int>> edges_to_remove;
        std::vector<int> obstacle_candidate_indices;
        std::vector<float> obstacle_candidate_squared_distances;
        for(const auto& item : gng_.edges_per_node){
            const int from=item.first;
            if(from<0 || from>=static_cast<int>(gng_.nodes.size()) ||
               gng_.nodes[from].id<0) continue;
            for(const int to : item.second){
                if(to<=from || to<0 ||
                   to>=static_cast<int>(gng_.nodes.size()) ||
                   gng_.nodes[to].id<0) continue;
                const PersistentEdge persistent(
                    std::min(gng_.nodes[from].persistent_id,
                             gng_.nodes[to].persistent_id),
                    std::max(gng_.nodes[from].persistent_id,
                             gng_.nodes[to].persistent_id));

                const bool from_is_first=
                    gng_.nodes[from].persistent_id==persistent.first;
                const Eigen::Vector3f start=from_is_first
                    ?gng_.nodes[from].weight:gng_.nodes[to].weight;
                const Eigen::Vector3f end=from_is_first
                    ?gng_.nodes[to].weight:gng_.nodes[from].weight;
                MesoEdgeObstacleState& state=
                    meso_edge_obstacle_states_[persistent];
                const float movement_threshold=std::max(
                    0.0f,meso_edge_recheck_position_change_);
                const bool endpoints_changed=!state.checked ||
                    (start-state.last_start).norm()>=movement_threshold ||
                    (end-state.last_end).norm()>=movement_threshold;
                const bool obstacles_changed=
                    state.obstacle_revision!=points_slam_revision_;
                const bool previously_unsafe=state.consecutive_detections>0;
                if(!endpoints_changed && !obstacles_changed &&
                   !previously_unsafe) continue;

                const Eigen::Vector3f segment=end-start;
                const float length_squared=segment.squaredNorm();
                bool unsafe=false;
                obstacle_candidate_indices.clear();
                obstacle_candidate_squared_distances.clear();
                const Eigen::Vector3f midpoint=0.5f*(start+end);
                const float candidate_radius=
                    0.5f*std::sqrt(std::max(0.0f,length_squared))+clearance;
                if(latest_slam_obstacle_tree_valid_){
                    const pcl::PointXYZ midpoint_query(
                        midpoint.x(),midpoint.y(),midpoint.z());
                    latest_slam_obstacle_tree_.radiusSearch(
                        midpoint_query,candidate_radius,
                        obstacle_candidate_indices,
                        obstacle_candidate_squared_distances);
                }
                for(const int obstacle_index : obstacle_candidate_indices){
                    if(obstacle_index<0 ||
                       obstacle_index>=static_cast<int>(obstacles.points.size()))
                        continue;
                    const auto& obstacle=obstacles.points[obstacle_index];
                    const Eigen::Vector3f point(
                        obstacle.x,obstacle.y,obstacle.z);
                    float ratio=0.0f;
                    if(length_squared>1e-12f){
                        ratio=(point-start).dot(segment)/length_squared;
                        ratio=std::max(0.0f,std::min(1.0f,ratio));
                    }
                    const Eigen::Vector3f closest=start+ratio*segment;
                    if((point-closest).squaredNorm()<=clearance_squared){
                        unsafe=true;
                        break;
                    }
                }
                state.checked=true;
                state.obstacle_revision=points_slam_revision_;
                state.last_start=start;
                state.last_end=end;
                if(unsafe){
                    if(state.consecutive_detections<detection_limit)
                        ++state.consecutive_detections;
                }else{
                    state.consecutive_detections=0;
                }
                if(unsafe && state.consecutive_detections>=detection_limit)
                    edges_to_remove.emplace_back(from,to);
            }
        }
        for(const auto& edge : edges_to_remove)
            gng_.removeEdge(edge.first,edge.second);

        std::unordered_set<uint64_t> active_node_ids;
        for(const auto& node : gng_.nodes)
            if(node.id>=0) active_node_ids.insert(node.persistent_id);
        // 再生成されたエッジは直近の障害物で再検査し、安全なら直ちに維持する。
        for(auto it=meso_edge_obstacle_states_.begin();
            it!=meso_edge_obstacle_states_.end();){
            if(active_node_ids.count(it->first.first)==0 ||
               active_node_ids.count(it->first.second)==0)
                it=meso_edge_obstacle_states_.erase(it);
            else ++it;
        }
    }

    void removeMesoNodesNearObstacles(){
        if(!latest_slam_obstacle_tree_valid_) return;
        const float clearance=std::max(free_space_obstacle_clearance_,0.0f);
        if(clearance<=0.0f) return;
        std::vector<int> unsafe_nodes;
        std::vector<int> indices(1);
        std::vector<float> distances(1);
        for(const auto& node:gng_.nodes){
            if(node.id<0) continue;
            const pcl::PointXYZ point(node.weight.x(),node.weight.y(),node.weight.z());
            if(latest_slam_obstacle_tree_.nearestKSearch(point,1,indices,distances)>0 &&
               distances.front()<clearance*clearance)
                unsafe_nodes.push_back(node.id);
        }
        for(const int id:unsafe_nodes) gng_.removeNode(id,true);
    }

    int removePersistentlyIsolatedMesoNodes(){
        const uint32_t confirmation=static_cast<uint32_t>(
            std::max(meso_isolated_node_removal_confirmation_,1));
        std::vector<int> nodes_to_remove;
        std::unordered_set<uint64_t> active_ids;
        for(const auto& node : gng_.nodes){
            if(node.id<0) continue;
            active_ids.insert(node.persistent_id);
            const auto neighbours=gng_.edges_per_node.find(node.id);
            const bool isolated=neighbours==gng_.edges_per_node.end() ||
                neighbours->second.empty();
            if(!isolated || gng_.isFrozenNode(node.id)){
                meso_isolated_node_counts_.erase(node.persistent_id);
                continue;
            }
            uint32_t& count=meso_isolated_node_counts_[node.persistent_id];
            if(count<confirmation) ++count;
            if(count>=confirmation) nodes_to_remove.push_back(node.id);
        }
        for(const int node_id : nodes_to_remove) gng_.removeNode(node_id);
        for(auto it=meso_isolated_node_counts_.begin();
            it!=meso_isolated_node_counts_.end();){
            if(active_ids.count(it->first)==0)
                it=meso_isolated_node_counts_.erase(it);
            else ++it;
        }
        return static_cast<int>(nodes_to_remove.size());
    }

    void rebuildMesoComponentCache(){
        meso_component_id_.clear();
        meso_component_nodes_.clear();
        std::unordered_set<int> visited;
        int component_id=0;
        for(const auto& seed : gng_.nodes){
            if(seed.id<0 || visited.count(seed.id)!=0) continue;
            std::vector<int> pending(1,seed.id);
            visited.insert(seed.id);
            auto& component=meso_component_nodes_[component_id];
            while(!pending.empty()){
                const int node_id=pending.back();
                pending.pop_back();
                component.push_back(node_id);
                meso_component_id_[gng_.nodes[node_id].persistent_id]=
                    component_id;
                const auto neighbours=gng_.edges_per_node.find(node_id);
                if(neighbours==gng_.edges_per_node.end()) continue;
                for(const int neighbour_id : neighbours->second){
                    if(neighbour_id<0 ||
                       neighbour_id>=static_cast<int>(gng_.nodes.size()) ||
                       gng_.nodes[neighbour_id].id<0) continue;
                    if(visited.insert(neighbour_id).second)
                        pending.push_back(neighbour_id);
                }
            }
            ++component_id;
        }
    }

    int removeSmallMesoConnectedComponents(){
        std::size_t active_node_count=0;
        for(const auto& node : gng_.nodes)
            if(node.id>=0) ++active_node_count;
        const double component_size_threshold=
            static_cast<double>(active_node_count)*
            std::max(0.0,meso_small_component_ratio_);
        if(component_size_threshold<=0.0) return 0;

        std::vector<int> nodes_to_remove;
        for(const auto& component_item : meso_component_nodes_){
            const auto& component=component_item.second;
            bool contains_frozen_node=false;
            for(const int node_id : component){
                if(gng_.isFrozenNode(node_id)){
                    contains_frozen_node=true;
                    break;
                }
            }
            if(!contains_frozen_node &&
               static_cast<double>(component.size())<component_size_threshold)
                nodes_to_remove.insert(
                    nodes_to_remove.end(),component.begin(),component.end());
        }
        for(const int node_id : nodes_to_remove) gng_.removeNode(node_id);
        if(!nodes_to_remove.empty()) rebuildMesoComponentCache();

        std::unordered_set<uint64_t> active_persistent_ids;
        for(const auto& node : gng_.nodes)
            if(node.id>=0)
                active_persistent_ids.insert(node.persistent_id);
        for(auto it=meso_isolated_node_counts_.begin();
            it!=meso_isolated_node_counts_.end();){
            if(active_persistent_ids.count(it->first)==0)
                it=meso_isolated_node_counts_.erase(it);
            else ++it;
        }
        for(auto it=meso_edge_obstacle_states_.begin();
            it!=meso_edge_obstacle_states_.end();){
            if(active_persistent_ids.count(it->first.first)==0 ||
               active_persistent_ids.count(it->first.second)==0)
                it=meso_edge_obstacle_states_.erase(it);
            else ++it;
        }
        for(auto it=meso_node_merge_counts_.begin();
            it!=meso_node_merge_counts_.end();){
            if(active_persistent_ids.count(it->first.first)==0 ||
               active_persistent_ids.count(it->first.second)==0)
                it=meso_node_merge_counts_.erase(it);
            else ++it;
        }
        return static_cast<int>(nodes_to_remove.size());
    }

    int mergeCloseMesoNodes() {
        const float threshold = std::max(meso_node_merge_distance_, 0.0f);
        if (threshold <= 0.0f) return 0;
        const uint32_t confirmation=static_cast<uint32_t>(
            std::max(meso_node_merge_confirmation_,1));
        std::vector<int> active_ids;
        pcl::PointCloud<pcl::PointXYZ>::Ptr node_cloud(
            new pcl::PointCloud<pcl::PointXYZ>());
        for(const auto& node : gng_.nodes){
            if(node.id<0) continue;
            active_ids.push_back(node.id);
            node_cloud->push_back(pcl::PointXYZ(
                node.weight.x(),node.weight.y(),node.weight.z()));
        }
        if(active_ids.size()<2) return 0;
        pcl::KdTreeFLANN<pcl::PointXYZ> node_tree;
        node_tree.setInputCloud(node_cloud);
        std::set<PersistentEdge> close_pairs;
        int closest_first=-1;
        int closest_second=-1;
        float closest_distance=std::numeric_limits<float>::infinity();
        std::vector<int> neighbour_indices;
        std::vector<float> neighbour_squared_distances;
        for(std::size_t i=0;i<active_ids.size();++i){
            neighbour_indices.clear();
            neighbour_squared_distances.clear();
            if(node_tree.radiusSearch(node_cloud->points[i],threshold,
                   neighbour_indices,neighbour_squared_distances)<=0)
                continue;
            for(std::size_t result=0;
                result<neighbour_indices.size();++result){
                const int neighbour_index=neighbour_indices[result];
                if(neighbour_index<=static_cast<int>(i) ||
                   neighbour_index>=static_cast<int>(active_ids.size()))
                    continue;
                const int first_id=active_ids[i];
                const int second_id=active_ids[neighbour_index];
                if(gng_.isFrozenNode(first_id) ||
                   gng_.isFrozenNode(second_id)) continue;
                const float distance=std::sqrt(std::max(
                    0.0f,neighbour_squared_distances[result]));
                const PersistentEdge pair(
                    std::min(gng_.nodes[first_id].persistent_id,
                             gng_.nodes[second_id].persistent_id),
                    std::max(gng_.nodes[first_id].persistent_id,
                             gng_.nodes[second_id].persistent_id));
                close_pairs.insert(pair);
                uint32_t& count=meso_node_merge_counts_[pair];
                if(count<confirmation) ++count;
                if(count>=confirmation && distance<closest_distance){
                    closest_distance=distance;
                    closest_first=first_id;
                    closest_second=second_id;
                }
            }
        }
        for(auto it=meso_node_merge_counts_.begin();
            it!=meso_node_merge_counts_.end();){
            if(close_pairs.count(it->first)==0)
                it=meso_node_merge_counts_.erase(it);
            else ++it;
        }
        if(closest_first<0 || closest_second<0) return 0;
        if(!gng_.mergeNodes({closest_first,closest_second})) return 0;
        return 1;
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg){

        recordOpenVinsReception();

        last_odometry_received_at_ = ros::Time::now();
        if(odometry_timed_out_){
            odometry_timed_out_ = false;
            ROS_WARN("odomimu reception recovered; resuming mapper updates");
            logDecision("mode transition: odomimu recovered; resume pose, "
                "keyframe, graph update, and goal selection; "
                "no_odomimu=false after camera pose is available");
        }

        current_camera_pos_ <<
        msg->pose.pose.position.x,
        msg->pose.pose.position.y,
        msg->pose.pose.position.z;

        current_imu_orientation_ = Eigen::Quaternionf(
            msg->pose.pose.orientation.w,
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z).normalized();

        PoseObservation pose;
        pose.position = current_camera_pos_;
        pose.orientation = current_imu_orientation_;
        odom_imu_poses_[msg->header.stamp] = pose;
        while(odom_imu_poses_.size() > 1000){
            odom_imu_poses_.erase(odom_imu_poses_.begin());
        }

        pose_received_ = true;

        if(!extrinsic_received_){
            return;
        }
        const PoseObservation camera_pose=cameraPoseAt(msg->header.stamp);
        geometry_msgs::PoseStamped camera_pose_msg;
        camera_pose_msg.header=msg->header;
        camera_pose_msg.header.frame_id="global";
        camera_pose_msg.pose.position.x=camera_pose.position.x();
        camera_pose_msg.pose.position.y=camera_pose.position.y();
        camera_pose_msg.pose.position.z=camera_pose.position.z();
        camera_pose_msg.pose.orientation.x=camera_pose.orientation.x();
        camera_pose_msg.pose.orientation.y=camera_pose.orientation.y();
        camera_pose_msg.pose.orientation.z=camera_pose.orientation.z();
        camera_pose_msg.pose.orientation.w=camera_pose.orientation.w();
        current_camera_pose_pub_.publish(camera_pose_msg);
        std_msgs::Bool no_odom;
        no_odom.data=false;
        no_odomimu_pub_.publish(no_odom);

    }

    void odometryWatchdogCallback(const ros::TimerEvent&){
        if(odometry_timeout_ <= 0.0){
            return;
        }
        const ros::Time now = ros::Time::now();
        const ros::Time reference = last_odometry_received_at_.isZero()
            ? node_started_at_ : last_odometry_received_at_;
        if(reference.isZero() ||
           (now-reference).toSec() <= odometry_timeout_){
            return;
        }

        if(!odometry_timed_out_){
            odometry_timed_out_ = true;
            odom_imu_poses_.clear();
            ray_feature_lifetime_.clear();
            ray_feature_previous_positions_.clear();
            latest_slam_obstacles_->clear();
            points_slam_received_=false;
            latest_slam_obstacle_tree_valid_=false;
            std_msgs::Bool no_odom;
            no_odom.data=true;
            no_odomimu_pub_.publish(no_odom);
            geometry_msgs::Vector3Stamped recovery;
            recovery.header.stamp=now;
            recovery.header.frame_id="global";
            connectivity_recovery_direction_pub_.publish(recovery);
            ROS_WARN_STREAM("odomimu has been unavailable for "
                << odometry_timeout_ << " seconds; pausing keyframes and graph "
                << "updates and publishing no_odomimu=true");
            logDecision("mode transition: odomimu timeout after "+
                std::to_string(odometry_timeout_)+
                " s; pause keyframes and graph updates; no_odomimu=true");
        }

    }

    void loopPoseCallback(const nav_msgs::Odometry::ConstPtr& msg){
        recordOpenVinsReception();
        // loop_pose remains subscribed as an Open-VINS input, but it is not a
        // vehicle/camera pose source. All pose references use cameraPoseAt().
        (void)msg;
    }

    void loopExtrinsicCallback(const nav_msgs::Odometry::ConstPtr& msg){
        recordOpenVinsReception();
        imu_to_camera_.position << msg->pose.pose.position.x,
                                   msg->pose.pose.position.y,
                                   msg->pose.pose.position.z;
        imu_to_camera_.orientation = Eigen::Quaternionf(
            msg->pose.pose.orientation.w,
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z).normalized();
        extrinsic_received_ = true;
    }

    PoseObservation cameraPoseAt(const ros::Time& stamp) const {
        PoseObservation imu_pose;
        if(!odom_imu_poses_.empty()){
            auto nearest = odom_imu_poses_.lower_bound(stamp);
            if(nearest == odom_imu_poses_.end()){
                nearest = std::prev(odom_imu_poses_.end());
            }
            else if(nearest != odom_imu_poses_.begin()){
                const auto previous = std::prev(nearest);
                if((stamp - previous->first).toSec() <
                   (nearest->first - stamp).toSec()){
                    nearest = previous;
                }
            }
            imu_pose = nearest->second;
        }
        else{
            imu_pose.position = current_camera_pos_;
            imu_pose.orientation = current_imu_orientation_;
        }

        if(!extrinsic_received_){
            return imu_pose;
        }

        PoseObservation camera_pose;
        camera_pose.position = imu_pose.position
            + imu_pose.orientation * imu_to_camera_.position;
        camera_pose.orientation =
            (imu_pose.orientation * imu_to_camera_.orientation).normalized();
        return camera_pose;
    }

    void detectKeyframeFeatures(const cv::Mat& gray){
        keyframe_features_.clear();
        cv::goodFeaturesToTrack(
            gray, keyframe_features_, std::max(keyframe_max_features_, 1),
            0.01, 10.0);
    }

    void storeKeyframe(const cv::Mat& gray, const ros::Time& stamp){
        latest_image_tracking_ratio_received_at_=ros::Time();
        keyframe_image_ = gray.clone();
        detectKeyframeFeatures(keyframe_image_);

        KeyframePose keyframe;
        keyframe.stamp = stamp;
        keyframe.pose = cameraPoseAt(stamp);
        if(!latest_tracked_feature_count_stamp_.isZero() &&
           std::fabs((stamp-latest_tracked_feature_count_stamp_).toSec())<=
               micro_tracked_feature_max_age_)
            keyframe.tracked_feature_count=latest_tracked_feature_count_;
        keyframe_poses_.push_back(keyframe);
        if(!gng_capture_mode::kSecondCaptureFlight){
            updateMacroKeyframeAssignments();
            saveMapIfExplorationComplete();
        }
        publishKeyframeMarkers(stamp);
        if(!gng_capture_mode::kSecondCaptureFlight) publishMicroGraph(stamp);

    }

    void publishKeyframeMarkers(const ros::Time& stamp){
        visualization_msgs::Marker marker;
        marker.header.stamp = stamp;
        marker.header.frame_id = "global";
        marker.ns = "gng_keyframe_poses";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::TRIANGLE_LIST;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 1.0;
        marker.scale.y = 1.0;
        marker.scale.z = 1.0;
        marker.color.r = 1.0;
        marker.color.g = 0.8;
        marker.color.b = 0.0;
        marker.color.a = 1.0;

        const float length = std::max(keyframe_marker_length_, 0.01f);
        const float half_width = std::max(keyframe_marker_width_, 0.01f) * 0.5f;
        const Eigen::Vector3f local_vertices[3] = {
            // Camera optical coordinates: +Z is the viewing direction and
            // +X is horizontal.  Place the triangle in the local XZ plane so
            // it is visible as a triangle from a global top-down view.
            Eigen::Vector3f(0.0f, 0.0f, length),
            Eigen::Vector3f(-half_width, 0.0f, -0.4f * length),
            Eigen::Vector3f(half_width, 0.0f, -0.4f * length)
        };
        marker.points.reserve(keyframe_poses_.size() * 3);
        for(const auto& keyframe : keyframe_poses_){
            for(const auto& local : local_vertices){
                const Eigen::Vector3f world = keyframe.pose.position +
                    keyframe.pose.orientation * local;
                geometry_msgs::Point point;
                point.x = world.x();
                point.y = world.y();
                point.z = world.z();
                marker.points.push_back(point);
            }
        }
        keyframe_marker_pub_.publish(marker);
    }

    void imageCallback(const sensor_msgs::Image::ConstPtr& msg){
        if(!mappingReady()) return;
        cv_bridge::CvImageConstPtr image;
        try{
            image = cv_bridge::toCvShare(
                msg, sensor_msgs::image_encodings::MONO8);
        }
        catch(const cv_bridge::Exception& exception){
            ROS_ERROR_STREAM_THROTTLE(
                2.0, "Failed to convert keyframe image: " << exception.what());
            return;
        }

        if(!pose_received_ || !extrinsic_received_ || odometry_timed_out_){
            // Open-VINSの位置姿勢出力より前に届いた画像は採用しない。
            // 出力受信後に到着した最初の画像を第0キーフレームとする。
            return;
        }

        // Open-VINS起動後、このノードが最初に受信した画像を必ず採用する。
        if(keyframe_image_.empty()){
            storeKeyframe(image->image, msg->header.stamp);
            return;
        }

        if(keyframe_features_.empty()){
            ROS_WARN_THROTTLE(2.0,
                "No features in the current keyframe; replacing it");
            storeKeyframe(image->image, msg->header.stamp);
            return;
        }

        std::vector<cv::Point2f> current_points;
        std::vector<unsigned char> tracking_status;
        std::vector<float> tracking_error;
        cv::calcOpticalFlowPyrLK(
            keyframe_image_, image->image, keyframe_features_, current_points,
            tracking_status, tracking_error);

        std::size_t common_count = 0;
        for(std::size_t index = 0; index < tracking_status.size(); ++index){
            if(!tracking_status[index]) continue;
            if(index >= tracking_error.size() ||
               !std::isfinite(tracking_error[index]) ||
               tracking_error[index] > keyframe_max_tracking_error_){
                continue;
            }
            const cv::Point2f& point = current_points[index];
            if(point.x >= 0.0f && point.y >= 0.0f &&
               point.x < image->image.cols && point.y < image->image.rows){
                ++common_count;
            }
        }

        const float tracking_ratio = static_cast<float>(common_count) /
            static_cast<float>(keyframe_features_.size());
        latest_image_tracking_ratio_=tracking_ratio;
        latest_image_tracking_ratio_received_at_=ros::Time::now();
        std_msgs::Float32 ratio_message;
        ratio_message.data=tracking_ratio;
        tracking_ratio_pub_.publish(ratio_message);

        if(tracking_ratio < keyframe_tracking_ratio_threshold_){
            storeKeyframe(image->image, msg->header.stamp);
        }
    }

    void pointsSlamCallback(const sensor_msgs::PointCloud2::ConstPtr& msg){
        recordOpenVinsReception();
        if(gng_capture_mode::kSecondCaptureFlight) return;

        if(!pose_received_ || !extrinsic_received_ || odometry_timed_out_){
            return;
        }

        pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle_cloud(
            new pcl::PointCloud<pcl::PointXYZ>());

        const PoseObservation camera_pose = cameraPoseAt(msg->header.stamp);

        bool has_x=false;
        bool has_y=false;
        bool has_z=false;
        for(const auto& field : msg->fields){
            if(field.name=="x") has_x=true;
            else if(field.name=="y") has_y=true;
            else if(field.name=="z") has_z=true;
        }
        if(!has_x || !has_y || !has_z){
            ROS_WARN_THROTTLE(5.0,
                "points_slam has no complete xyz fields; mapper update skipped");
            return;
        }

        sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg,"x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg,"y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg,"z");
        for(;iter_x!=iter_x.end();++iter_x,++iter_y,++iter_z){
            Eigen::Vector3f feature(*iter_x,*iter_y,*iter_z);
            if(!feature.allFinite()) continue;

            const Eigen::Vector3f feature_in_camera =
                camera_pose.orientation.conjugate() *
                (feature - camera_pose.position);
            const float depth = feature_in_camera.z();
            if(depth <= 0.0f || depth < minimum_feature_depth_ ||
               depth > maximum_feature_depth_){
                continue;
            }

            // points_slam contains landmarks already retained in the
            // Open-VINS SLAM state. The ROS message exposes xyz only, so
            // feature-ID-based lifetime and jump tests are not applicable.
            obstacle_cloud->push_back(
                pcl::PointXYZ(feature.x(), feature.y(), feature.z()));
        }

        latest_slam_obstacles_=obstacle_cloud;
        points_slam_received_=true;
        latest_slam_obstacle_tree_valid_=!obstacle_cloud->empty();
        if(latest_slam_obstacle_tree_valid_)
            latest_slam_obstacle_tree_.setInputCloud(obstacle_cloud);
        ++points_slam_revision_;
        if(latest_slam_obstacle_tree_valid_ && mappingReady()){
            removeMesoNodesNearObstacles();
            updateMesoEdgeObstacleDetections(*obstacle_cloud);
            rebuildMesoComponentCache();
            updateMacroLayer();
            latest_graph_stamp_=msg->header.stamp;
        }
    }

    void loopFCallback(const sensor_msgs::PointCloud::ConstPtr& msg){
        recordOpenVinsReception();
        if(gng_capture_mode::kSecondCaptureFlight) return;
        if(!pose_received_ || !extrinsic_received_ || odometry_timed_out_){
            return;
        }

        const PoseObservation camera_pose=cameraPoseAt(msg->header.stamp);
        latest_free_space_ray_direction_.setZero();
        latest_free_space_ray_valid_=false;
        std::vector<Eigen::Vector3f> ray_features;
        std::unordered_set<int> visible_feature_ids;
        std::unordered_set<int> observed_feature_ids;
        uint32_t valid_tracked_feature_count=0;

        for(std::size_t i=0;i<msg->points.size();++i){
            const auto& point=msg->points[i];
            const Eigen::Vector3f feature(point.x,point.y,point.z);
            if(!feature.allFinite() || i>=msg->channels.size() ||
               msg->channels[i].values.size()<5) continue;

            const int feature_id=static_cast<int>(
                msg->channels[i].values[4]);
            observed_feature_ids.insert(feature_id);
            const Eigen::Vector3f feature_in_camera=
                camera_pose.orientation.conjugate()*
                (feature-camera_pose.position);
            const float depth=feature_in_camera.z();
            if(depth<=0.0f || depth<minimum_feature_depth_ ||
               depth>maximum_feature_depth_){
                ray_feature_lifetime_.erase(feature_id);
                continue;
            }

            const auto previous=
                ray_feature_previous_positions_.find(feature_id);
            if(previous!=ray_feature_previous_positions_.end() &&
               (feature-previous->second).norm()>
                   maximum_ray_feature_position_jump_){
                previous->second=feature;
                ray_feature_lifetime_.erase(feature_id);
                continue;
            }
            ray_feature_previous_positions_[feature_id]=feature;
            visible_feature_ids.insert(feature_id);
            ++ray_feature_lifetime_[feature_id];
            if(ray_feature_lifetime_[feature_id]<
               minimum_ray_feature_track_frames_) continue;

            if(valid_tracked_feature_count<
               std::numeric_limits<uint32_t>::max())
                ++valid_tracked_feature_count;

            ray_features.push_back(feature);
        }

        for(auto it=ray_feature_lifetime_.begin();
            it!=ray_feature_lifetime_.end();){
            if(visible_feature_ids.count(it->first)==0)
                it=ray_feature_lifetime_.erase(it);
            else ++it;
        }
        for(auto it=ray_feature_previous_positions_.begin();
            it!=ray_feature_previous_positions_.end();){
            if(observed_feature_ids.count(it->first)==0)
                it=ray_feature_previous_positions_.erase(it);
            else ++it;
        }
        latest_tracked_feature_count_=valid_tracked_feature_count;
        latest_tracked_feature_count_stamp_=msg->header.stamp;
        if(!mappingReady()) return;
        const auto segments=makeFreeSpaceRaySegments(camera_pose.position,ray_features);
        const auto obstacle_cloud=latest_slam_obstacles_;
        if(!segments.empty()){
            expandMesoNodeLimitIfNeeded();
            std::uniform_int_distribution<std::size_t> choose_ray(0,segments.size()-1);
            const float clearance=std::max(free_space_obstacle_clearance_,0.0f);
            std::vector<int> nearest_index(1);
            std::vector<float> nearest_squared_distance(1);
            const Eigen::Vector3f camera_forward=
                camera_pose.orientation*Eigen::Vector3f::UnitZ();
            float best_alignment=-std::numeric_limits<float>::infinity();
            int accepted=0;
            for(int attempt=0;attempt<std::max(0,meso_training_iterations_per_frame_);++attempt){
                const auto& ray=segments[choose_ray(free_space_random_generator_)];
                std::uniform_real_distribution<float> choose_distance(ray.first,ray.last);
                const Eigen::Vector3f sample=camera_pose.position+
                    ray.direction*choose_distance(free_space_random_generator_);
                if(latest_slam_obstacle_tree_valid_ && !obstacle_cloud->empty()){
                    const pcl::PointXYZ query(sample.x(),sample.y(),sample.z());
                    if(latest_slam_obstacle_tree_.nearestKSearch(
                           query,1,nearest_index,nearest_squared_distance)<=0 ||
                       nearest_squared_distance.front()<clearance*clearance) continue;
                }
                ++accepted;
                const uint64_t next_id_before=gng_.nextPersistentId();
                gng_.trainOneWithDistantInsertion(sample,meso_distant_sample_insert_distance_);
                if(!first_learned_meso_generated_ &&
                   gng_.nextPersistentId()!=next_id_before){
                    first_learned_meso_generated_=true;
                    first_learned_meso_generated_at_=ros::Time::now();
                    logDecision("first meso node generated by learning; starting initial goal delay");
                }
                if(!obstacle_cloud->empty()){
                    const float alignment=ray.direction.dot(camera_forward);
                    if(!latest_free_space_ray_valid_ || alignment>best_alignment){
                        best_alignment=alignment;
                        latest_free_space_ray_direction_=ray.direction;
                        latest_free_space_ray_valid_=true;
                    }
                }
            }
            if(points_slam_received_ && !obstacle_cloud->empty()){
                removeMesoNodesNearObstacles();
                updateMesoEdgeObstacleDetections(*obstacle_cloud);
            }
            if(accepted==0){
                rebuildMesoComponentCache();
                updateMacroLayer();
                latest_graph_stamp_=msg->header.stamp;
                return;
            }
            mergeCloseMesoNodes();
            removePersistentlyIsolatedMesoNodes();
            rebuildMesoComponentCache();
            removeSmallMesoConnectedComponents();
            expandMesoNodeLimitIfNeeded();
            updateMacroLayer();
            latest_graph_stamp_=msg->header.stamp;
        }
    }

    void graphPublishTimerCallback(const ros::TimerEvent&){
        if(gng_capture_mode::kSecondCaptureFlight) return;
        if(!pose_received_ || !extrinsic_received_ || odometry_timed_out_)
            return;
        if(!mappingReady()) return;
        const ros::Time stamp=latest_graph_stamp_.isZero()
            ?ros::Time::now():latest_graph_stamp_;
        publishHierarchicalGraphs(stamp);
    }

    void markerPublishTimerCallback(const ros::TimerEvent&){
        if(gng_capture_mode::kSecondCaptureFlight){
            if(!map_loaded_) return;
            gng_mapper::TopologicalGraph meso;
            meso.header.stamp=ros::Time::now();
            meso.header.frame_id="global";
            for(const auto& node:gng_.nodes){
                if(node.id<0) continue;
                gng_mapper::GraphNode out;
                out.id=static_cast<int64_t>(node.persistent_id);
                out.pose.position.x=node.weight.x();
                out.pose.position.y=node.weight.y();
                out.pose.position.z=node.weight.z();
                out.pose.orientation.w=1.0;
                meso.nodes.push_back(out);
            }
            for(const auto& edge:mesoPersistentEdges()){
                gng_mapper::GraphEdge out;
                out.from_id=static_cast<int64_t>(edge.first);
                out.to_id=static_cast<int64_t>(edge.second);
                meso.edges.push_back(out);
            }
            publishMesoGraphMarkers(meso,-1,0.0f,false);
            publishMicroGraphMarkers(meso.header.stamp);
            publishKeyframeMarkers(meso.header.stamp);
            return;
        }
        if(!graph_cache_valid_) return;
        const ros::Time stamp=ros::Time::now();
        latest_meso_graph_.header.stamp=stamp;
        latest_macro_graph_.header.stamp=stamp;
        publishMesoGraphMarkers(
            latest_meso_graph_,selected_meso_goal_id_,selected_meso_goal_yaw_);
        publishMacroGraphMarkers(latest_macro_graph_);
        publishMicroGraphMarkers(stamp);
        publishKeyframeMarkers(stamp);
    }

    void publishHierarchicalGraphs(const ros::Time& stamp){
        if(!mappingReady()) return;
        gng_mapper::TopologicalGraph meso;
        meso.header.stamp = stamp; meso.header.frame_id = "global"; meso.layer = "meso";
        const ros::Time now = ros::Time::now();
        if(!initial_goal_delay_complete_ && first_learned_meso_generated_ &&
           ros::Time::isValid() &&
           (now-first_learned_meso_generated_at_).toSec()>=std::max(0.0,initial_goal_selection_delay_)){
            initial_goal_delay_complete_=true;
            logDecision("initial goal selection delay completed");
        }
        const bool goal_selection_enabled = initial_goal_delay_complete_;
        int64_t least_id = -1;
        for(const auto& node : gng_.nodes){
            if(node.id<0) continue;
            gng_mapper::GraphNode out;
            out.id = static_cast<int64_t>(node.persistent_id);
            const auto parent=meso_to_macro_.find(node.persistent_id);
            out.parent_id=parent==meso_to_macro_.end()?-1:parent->second;
            out.pose.position.x=node.weight.x();
            out.pose.position.y=node.weight.y();
            out.pose.position.z=node.weight.z();
            // Meso nodes represent positions only. GraphNode uses Pose so an
            // identity quaternion is published as a neutral placeholder; it
            // is not an meso-node target attitude.
            out.pose.orientation.w=1.0;
            out.observation_count = node.observation_count;
            out.assigned_meso_count = 0;
            out.assigned_keyframe_count = 0;
            for(std::size_t bin=0;bin<12;++bin)
                out.keyframe_yaw_bin_counts[bin]=0;
            meso.nodes.push_back(out);
        }

        // Determine the meso connected component that is reachable from the
        // node nearest to the current camera position. Goal-area (macro)
        // selection remains unchanged; this set filters only the final meso
        // goal candidates inside the selected macro area.
        const Eigen::Vector3f goal_selection_position=
            cameraPoseAt(stamp).position;
        int64_t nearest_current_meso_id=-1;
        float nearest_current_meso_squared=
            std::numeric_limits<float>::infinity();
        for(const auto& node : meso.nodes){
            const Eigen::Vector3f position(
                static_cast<float>(node.pose.position.x),
                static_cast<float>(node.pose.position.y),
                static_cast<float>(node.pose.position.z));
            const float squared=
                (position-goal_selection_position).squaredNorm();
            if(squared<nearest_current_meso_squared){
                nearest_current_meso_squared=squared;
                nearest_current_meso_id=node.id;
            }
        }
        std::unordered_set<int64_t> reachable_meso_ids;
        if(nearest_current_meso_id>=0){
            const auto component=meso_component_id_.find(
                static_cast<uint64_t>(nearest_current_meso_id));
            if(component!=meso_component_id_.end()){
                const auto nodes=meso_component_nodes_.find(component->second);
                if(nodes!=meso_component_nodes_.end())
                    for(const int node_index : nodes->second)
                        if(node_index>=0 &&
                           node_index<static_cast<int>(gng_.nodes.size()) &&
                           gng_.nodes[node_index].id>=0)
                            reachable_meso_ids.insert(static_cast<int64_t>(
                                gng_.nodes[node_index].persistent_id));
            }
        }
        const double reachable_ratio=meso.nodes.empty()?0.0:
            static_cast<double>(reachable_meso_ids.size())/
            static_cast<double>(meso.nodes.size());
        const bool connectivity_recovery_active=
            !meso.nodes.empty() && latest_free_space_ray_valid_ &&
            reachable_ratio<
                std::max(0.0,connectivity_recovery_min_reachable_ratio_);
        if(connectivity_recovery_active!=connectivity_recovery_logged_active_){
            logDecision(std::string("mode transition: connectivity_recovery ")+
                (connectivity_recovery_active?"started":"completed")+
                "; reachable_meso_ratio="+
                std::to_string(reachable_ratio)+", threshold="+
                std::to_string(connectivity_recovery_min_reachable_ratio_));
            connectivity_recovery_logged_active_=connectivity_recovery_active;
        }
        geometry_msgs::Vector3Stamped recovery_direction;
        recovery_direction.header=meso.header;
        if(connectivity_recovery_active){
            recovery_direction.vector.x=latest_free_space_ray_direction_.x();
            recovery_direction.vector.y=latest_free_space_ray_direction_.y();
            recovery_direction.vector.z=latest_free_space_ray_direction_.z();
        }
        connectivity_recovery_direction_pub_.publish(recovery_direction);
        int64_t current_macro_id=-1;
        for(const auto& node : meso.nodes)
            if(node.id==nearest_current_meso_id){
                current_macro_id=node.parent_id;
                break;
            }

        struct GoalCandidate {
            const gng_mapper::GraphNode* node=nullptr;
            float yaw=0.0f;
            int64_t macro_id=-1;
        };
        const auto normalize_yaw=[](float yaw){
            return std::atan2(std::sin(yaw),std::cos(yaw));
        };
        const auto six_sector_count=[](
            const MacroNode& macro,std::size_t sector){
            return static_cast<uint64_t>(
                macro.keyframe_yaw_bin_counts[sector]);
        };
        const auto covered_six_sectors=[&](const MacroNode& macro){
            std::size_t covered=0;
            for(std::size_t sector=0;sector<6;++sector)
                if(six_sector_count(macro,sector)>=
                   macro_covered_yaw_min_keyframes_) ++covered;
            return covered;
        };
        const auto six_sectors_complete=[&](const MacroNode& macro){
            return covered_six_sectors(macro)==6;
        };
        const auto select_goal=[&](int64_t excluded_id){
            GoalCandidate result;
            if(macro_nodes_.empty()) return result;

            const MacroNode* selected_macro=nullptr;
            std::size_t selected_covered_yaw_bins=
                std::numeric_limits<std::size_t>::max();
            const auto has_meso_candidate=[&](const MacroNode& macro){
                for(const auto& node : meso.nodes)
                    if(node.parent_id==macro.id && node.id!=excluded_id &&
                       previously_selected_meso_goal_ids_.count(node.id)==0)
                        return true;
                return false;
            };

            // Once a macro area is selected, keep choosing meso goals inside
            // it until all six 60-degree sectors contain at least the required
            // number of keyframes.
            for(const auto& macro : macro_nodes_)
                if(macro.id==selected_macro_goal_id_ &&
                   !six_sectors_complete(macro) &&
                   has_meso_candidate(macro)){
                    selected_macro=&macro;
                    selected_covered_yaw_bins=covered_six_sectors(macro);
                    break;
                }

            // When no unfinished macro mission is already locked, finish the
            // six shooting sectors of the area containing the vehicle before
            // selecting an area elsewhere in the map.
            if(selected_macro==nullptr && current_macro_id>=0){
                for(const auto& macro : macro_nodes_)
                    if(macro.id==current_macro_id &&
                       !six_sectors_complete(macro) &&
                       has_meso_candidate(macro)){
                        selected_macro=&macro;
                        selected_covered_yaw_bins=
                            covered_six_sectors(macro);
                        break;
                    }
            }

            const bool completed_previous_macro=std::any_of(
                macro_nodes_.begin(),macro_nodes_.end(),
                [&](const MacroNode& macro){
                    return macro.id==selected_macro_goal_id_ &&
                        six_sectors_complete(macro);
                });
            for(int pass=0;selected_macro==nullptr && pass<2;++pass){
              for(const auto& macro : macro_nodes_){
                if(completed_previous_macro && pass==0 &&
                   macro.id==selected_macro_goal_id_) continue;
                if(!has_meso_candidate(macro)) continue;
                const std::size_t covered_yaw_bins=
                    covered_six_sectors(macro);
                if(selected_macro==nullptr ||
                   covered_yaw_bins<selected_covered_yaw_bins ||
                   (covered_yaw_bins==selected_covered_yaw_bins &&
                    (macro.assigned_keyframe_count<
                         selected_macro->assigned_keyframe_count ||
                     (macro.assigned_keyframe_count==
                          selected_macro->assigned_keyframe_count &&
                      macro.id<selected_macro->id)))){
                    selected_macro=&macro;
                    selected_covered_yaw_bins=covered_yaw_bins;
                }
              }
            }
            if(selected_macro==nullptr) return result;

            const float pi=3.14159265358979323846f;
            const float bin_width=pi/3.0f;
            const auto goal_from_macro=[&](const MacroNode& macro){
                GoalCandidate candidate;
                candidate.macro_id=macro.id;
                std::size_t least_bin=0;
                for(std::size_t bin=1;bin<6;++bin)
                    if(six_sector_count(macro,bin)<
                       six_sector_count(macro,least_bin))
                        least_bin=bin;
                candidate.yaw=-pi+
                    (static_cast<float>(least_bin)+0.5f)*bin_width;

                const gng_mapper::GraphNode* fallback=nullptr;
                float best_sector_error=
                    std::numeric_limits<float>::infinity();
                float best_sector_distance=-1.0f;
                float fallback_error=
                    std::numeric_limits<float>::infinity();
                for(const auto& node : meso.nodes){
                    if(node.parent_id!=macro.id ||
                       node.id==excluded_id ||
                       previously_selected_meso_goal_ids_.count(node.id)!=0 ||
                       reachable_meso_ids.count(node.id)==0) continue;
                    const float dx=static_cast<float>(node.pose.position.x)-
                        macro.position.x();
                    const float dy=static_cast<float>(node.pose.position.y)-
                        macro.position.y();
                    const float planar_distance=std::hypot(dx,dy);
                    if(planar_distance<=1.0e-4f){
                        if(fallback==nullptr) fallback=&node;
                        continue;
                    }
                    const float bearing=std::atan2(dy,dx);
                    const float error=std::abs(normalize_yaw(
                        bearing-candidate.yaw));
                    if(error<fallback_error){
                        fallback_error=error;
                        fallback=&node;
                    }
                    if(error>0.5f*bin_width) continue;
                    if(candidate.node==nullptr || error<best_sector_error ||
                       (error==best_sector_error &&
                        planar_distance>best_sector_distance)){
                        candidate.node=&node;
                        best_sector_error=error;
                        best_sector_distance=planar_distance;
                    }
                }
                if(candidate.node==nullptr) candidate.node=fallback;
                return candidate;
            };

            // If the initially selected macro has no meso node reachable from
            // the vehicle-side component, retry the same selection procedure
            // in the nearest untried macro. Continue until a candidate is
            // found or all macros containing meso nodes have been checked.
            std::unordered_set<int64_t> tried_macro_ids;
            const MacroNode* candidate_macro=selected_macro;
            while(candidate_macro!=nullptr){
                const GoalCandidate candidate=goal_from_macro(*candidate_macro);
                if(candidate.node!=nullptr) return candidate;
                tried_macro_ids.insert(candidate_macro->id);

                const MacroNode* nearest_untried=nullptr;
                float nearest_squared=std::numeric_limits<float>::infinity();
                for(const auto& macro : macro_nodes_){
                    if(tried_macro_ids.count(macro.id)!=0) continue;
                    bool has_meso=false;
                    for(const auto& node : meso.nodes){
                        if(node.parent_id==macro.id &&
                           node.id!=excluded_id &&
                           previously_selected_meso_goal_ids_.count(node.id)==0){
                            has_meso=true;
                            break;
                        }
                    }
                    if(!has_meso) continue;
                    const float squared=(macro.position-
                        candidate_macro->position).squaredNorm();
                    if(nearest_untried==nullptr ||
                       squared<nearest_squared ||
                       (squared==nearest_squared &&
                        macro.id<nearest_untried->id)){
                        nearest_untried=&macro;
                        nearest_squared=squared;
                    }
                }
                candidate_macro=nearest_untried;
            }
            return result;
        };
        // 初回専用：現在のmacroに属し、前方±45度かつ到達可能な
        // mesoのうち現在位置から最も遠いノードを選ぶ。
        const auto select_initial_goal=[&](){
            GoalCandidate result;
            const PoseObservation pose=cameraPoseAt(now);
            float current_yaw=0.0f;
            if(!cameraForwardYaw(pose.orientation,current_yaw)) return result;
            if(current_macro_id<0) return result;
            float best_distance=-1.0f;
            const MacroNode* parent=nullptr;
            for(const auto& node:meso.nodes){
                if(node.parent_id!=current_macro_id || !reachable_meso_ids.count(node.id) ||
                   previously_selected_meso_goal_ids_.count(node.id)) continue;
                const float dx=static_cast<float>(node.pose.position.x)-pose.position.x();
                const float dy=static_cast<float>(node.pose.position.y)-pose.position.y();
                const float dz=static_cast<float>(node.pose.position.z)-pose.position.z();
                if(std::hypot(dx,dy)<=1e-4f ||
                   std::abs(normalize_yaw(std::atan2(dy,dx)-current_yaw))>
                       std::max(0.0f,initial_goal_forward_half_angle_)) continue;
                const auto macro=std::find_if(macro_nodes_.begin(),macro_nodes_.end(),
                    [&](const MacroNode& candidate){return candidate.id==node.parent_id;});
                if(macro==macro_nodes_.end()) continue;
                const float distance=dx*dx+dy*dy+dz*dz;
                if(!result.node || distance>best_distance ||
                   (distance==best_distance && node.id<result.node->id)){
                    best_distance=distance; result.node=&node; parent=&*macro;
                }
            }
            if(!result.node || !parent) return result;
            result.macro_id=parent->id;
            std::size_t least_bin=0;
            for(std::size_t bin=1;bin<6;++bin)
                if(six_sector_count(*parent,bin)<six_sector_count(*parent,least_bin)) least_bin=bin;
            constexpr float pi=3.14159265358979323846f;
            const float bin_width=pi/3.0f;
            result.yaw=-pi+(static_cast<float>(least_bin)+0.5f)*bin_width;
            return result;
        };
        // Keep the selected target without reevaluating all candidates at the
        // graph publication rate. Candidate selection runs only for the first
        // target, after an actual arrival, or if the selected node disappeared.
        auto find_meso = [&meso](int64_t id) -> const gng_mapper::GraphNode* {
            for(const auto& node : meso.nodes) if(node.id==id) return &node;
            return nullptr;
        };
        const gng_mapper::GraphNode* selected=nullptr;
        if(!goal_selection_enabled){
            if(selected_meso_goal_id_>=0)
                logDecision("goal cleared: goal selection disabled during "
                    "startup delay or odometry pause; previous meso_id="+
                    std::to_string(selected_meso_goal_id_));
            selected_meso_goal_id_=-1;
            selected_macro_goal_id_=-1;
            selected_meso_goal_yaw_=0.0f;
            selected_meso_goal_since_=now;
        }else if(publish_empty_goal_once_){
          // 到達通知直後は目標なしを配信し、次回以降に再選択する。
          publish_empty_goal_once_=false;
        }else{
          selected=find_meso(selected_meso_goal_id_);
          if(selected==nullptr || force_goal_reselection_){
            const int64_t previous_goal_id=selected_meso_goal_id_;
            const bool previous_goal_disappeared=
                previous_goal_id>=0 && selected==nullptr;
            const int64_t excluded_id=force_goal_reselection_
                ?selected_meso_goal_id_:-1;
            const bool requested=force_goal_reselection_;
            const bool selecting_initial=!initial_meso_goal_selected_;
            const GoalCandidate candidate=selecting_initial
                ?select_initial_goal():select_goal(excluded_id);
            if(candidate.node!=nullptr){
              initial_meso_goal_selected_=true;
              selected_meso_goal_id_=candidate.node->id;
              selected_macro_goal_id_=candidate.macro_id;
              selected_meso_goal_yaw_=candidate.yaw;
              selected=candidate.node;
              previously_selected_meso_goal_ids_.insert(
                  selected_meso_goal_id_);
              logDecision("goal selected: meso_id="+
                  std::to_string(selected_meso_goal_id_)+", macro_id="+
                  std::to_string(selected_macro_goal_id_)+", target_yaw="+
                  std::to_string(selected_meso_goal_yaw_)+
                  "; reason="+(selecting_initial?"initial forward goal":requested?"controller requested reselection":
                    (previous_goal_disappeared?"previous goal disappeared":
                     "initial goal selection")));
            }else{
              selected_meso_goal_id_=-1;
              selected_macro_goal_id_=-1;
              selected_meso_goal_yaw_=0.0f;
              selected=nullptr;
              if(previous_goal_id>=0)
                  logDecision("goal unavailable: no reachable meso candidate "
                      "could be selected after goal update");
            }
            selected_meso_goal_since_=now;
            force_goal_reselection_=false;
          }
        }
        least_id=selected_meso_goal_id_;
        // Freeze every node in the controller's accepted meso path, plus the
        // selected goal while the replacement path is being planned.
        std::vector<int64_t> frozen=planned_meso_path_ids_;
        if(selected_meso_goal_id_>=0 &&
           std::find(frozen.begin(),frozen.end(),selected_meso_goal_id_)==
               frozen.end()) frozen.push_back(selected_meso_goal_id_);
        gng_.setFrozenPersistentNodes(frozen);
        selected=find_meso(least_id);
        // Publish the GNG's learned topology directly. Internal node indices
        // may be reused, so convert both endpoints to persistent global IDs.
        for(const auto& item : gng_.edges_per_node){
            const int from_index=item.first;
            if(from_index<0 ||
               from_index>=static_cast<int>(gng_.nodes.size()) ||
               gng_.nodes[from_index].id<0) continue;
            for(const int to_index : item.second){
                if(to_index<=from_index || to_index<0 ||
                   to_index>=static_cast<int>(gng_.nodes.size()) ||
                   gng_.nodes[to_index].id<0) continue;
                gng_mapper::GraphEdge edge;
                edge.from_id=static_cast<int64_t>(
                    gng_.nodes[from_index].persistent_id);
                edge.to_id=static_cast<int64_t>(
                    gng_.nodes[to_index].persistent_id);
                edge.distance=(gng_.nodes[from_index].weight-
                               gng_.nodes[to_index].weight).norm();
                edge.cost=edge.distance;
                meso.edges.push_back(edge);
            }
        }
        latest_meso_graph_=meso;
        meso_graph_pub_.publish(meso);
        publishMacroGraph(stamp);
        publishMicroGraph(stamp);
        gng_mapper::HierarchicalMapState synchronized_state;
        synchronized_state.header=meso.header;
        synchronized_state.revision=++hierarchical_map_state_revision_;
        synchronized_state.meso_graph=meso;
        synchronized_state.has_exploration_goal=false;
        if(least_id>=0){ gng_mapper::ExplorationGoal goal; goal.header=meso.header; goal.meso_node_id=least_id;
            for(const auto& n:meso.nodes) if(n.id==least_id){goal.pose=n.pose;break;}
            goal.pose.orientation.x=0.0; goal.pose.orientation.y=0.0;
            goal.pose.orientation.z=std::sin(0.5f*selected_meso_goal_yaw_);
            goal.pose.orientation.w=std::cos(0.5f*selected_meso_goal_yaw_);
            // 旧メッセージとの互換性のため、中間yawは未使用として配信する。
            goal.has_intermediate_yaw=false;
            goal.intermediate_yaw=0.0;
            exploration_goal_pub_.publish(goal);
            synchronized_state.has_exploration_goal=true;
            synchronized_state.exploration_goal=goal;
        }else{
            // 単独の旧トピックでも前回目標が残らないよう、無効IDを明示する。
            gng_mapper::ExplorationGoal empty_goal;
            empty_goal.header=meso.header;
            empty_goal.meso_node_id=-1;
            empty_goal.pose.orientation.w=1.0;
            exploration_goal_pub_.publish(empty_goal);
        }
        hierarchical_map_state_pub_.publish(synchronized_state);
        graph_cache_valid_=true;
    }

    void graphNodeCountLogCallback(const ros::WallTimerEvent&){
        std::ostringstream tracking_status;
        const double tracking_age=latest_image_tracking_ratio_received_at_.isZero()
            ?std::numeric_limits<double>::infinity()
            :(ros::Time::now()-latest_image_tracking_ratio_received_at_).toSec();
        if(pose_received_ && extrinsic_received_ && !odometry_timed_out_ &&
           tracking_age>=0.0 && tracking_age<=1.0)
            tracking_status << std::fixed << std::setprecision(1)
                            << 100.0f*latest_image_tracking_ratio_ << "%";
        else tracking_status << "unavailable";
        ROS_INFO_STREAM("graph node counts: micro=" << micro_nodes_.size()
            << ", meso=" << activeMesoNodeCount()
            << ", macro=" << macro_nodes_.size()
            << ". tracked features: " << tracking_status.str());
    }

    void publishMicroGraph(const ros::Time& stamp){
        gng_mapper::TopologicalGraph graph;
        graph.header.stamp=stamp;
        graph.header.frame_id="global";
        graph.layer="micro";
        for(const auto& micro : micro_nodes_){
            gng_mapper::GraphNode node;
            node.id=micro.id;
            node.parent_id=micro.parent_macro_id;
            node.pose.position.x=micro.pose.position.x();
            node.pose.position.y=micro.pose.position.y();
            node.pose.position.z=micro.pose.position.z();
            node.pose.orientation.x=micro.pose.orientation.x();
            node.pose.orientation.y=micro.pose.orientation.y();
            node.pose.orientation.z=micro.pose.orientation.z();
            node.pose.orientation.w=micro.pose.orientation.w();
            node.observation_count=micro.tracked_feature_count;
            node.assigned_meso_count=0;
            node.assigned_keyframe_count=1;
            for(std::size_t bin=0;bin<12;++bin)
                node.keyframe_yaw_bin_counts[bin]=
                    bin==micro.yaw_bin?1:0;
            node.visible_meso_node_count=micro.visible_meso_node_count;
            graph.nodes.push_back(node);
        }
        micro_graph_pub_.publish(graph);
    }

    void publishMicroGraphMarkers(const ros::Time& stamp){
        visualization_msgs::MarkerArray markers;
        visualization_msgs::Marker clear;
        clear.header.stamp=stamp;
        clear.header.frame_id="global";
        clear.ns="gng_micro_viewpoints";
        clear.action=visualization_msgs::Marker::DELETEALL;
        markers.markers.push_back(clear);

        constexpr float pi=3.14159265358979323846f;
        const Eigen::Quaternionf arrow_x_to_camera_z(
            Eigen::AngleAxisf(-0.5f*pi,Eigen::Vector3f::UnitY()));
        int marker_id=0;
        for(const auto& micro : micro_nodes_){
            visualization_msgs::Marker marker;
            marker.header.stamp=stamp;
            marker.header.frame_id="global";
            marker.ns="gng_micro_viewpoints";
            marker.id=marker_id++;
            marker.type=visualization_msgs::Marker::ARROW;
            marker.action=visualization_msgs::Marker::ADD;
            marker.pose.position.x=micro.pose.position.x();
            marker.pose.position.y=micro.pose.position.y();
            marker.pose.position.z=micro.pose.position.z();
            const Eigen::Quaternionf orientation=
                (micro.pose.orientation*arrow_x_to_camera_z).normalized();
            marker.pose.orientation.x=orientation.x();
            marker.pose.orientation.y=orientation.y();
            marker.pose.orientation.z=orientation.z();
            marker.pose.orientation.w=orientation.w();
            marker.scale.x=std::max(micro_marker_length_,0.01f);
            marker.scale.y=std::max(micro_marker_shaft_diameter_,0.01f);
            marker.scale.z=std::max(micro_marker_head_diameter_,0.01f);
            marker.color.r=1.0f;
            marker.color.g=0.20f;
            marker.color.b=0.70f;
            marker.color.a=1.0f;
            markers.markers.push_back(marker);
        }
        micro_nodes_marker_pub_.publish(markers);
    }

    void publishMacroGraph(const ros::Time& stamp){
        gng_mapper::TopologicalGraph macro_graph;
        macro_graph.header.stamp=stamp;
        macro_graph.header.frame_id="global";
        macro_graph.layer="macro";
        for(const auto& macro : macro_nodes_){
            gng_mapper::GraphNode out;
            out.id=macro.id;
            out.parent_id=-1;
            out.pose.position.x=macro.position.x();
            out.pose.position.y=macro.position.y();
            out.pose.position.z=macro.position.z();
            out.pose.orientation.w=1.0;
            out.observation_count=0;
            out.assigned_meso_count=macro.assigned_meso_count;
            out.assigned_keyframe_count=macro.assigned_keyframe_count;
            for(std::size_t bin=0;bin<12;++bin)
                out.keyframe_yaw_bin_counts[bin]=bin<6
                    ?macro.keyframe_yaw_bin_counts[bin]:0;
            macro_graph.nodes.push_back(out);
        }
        latest_macro_graph_=macro_graph;
        macro_graph_pub_.publish(macro_graph);
    }

    void publishMacroGraphMarkers(
        const gng_mapper::TopologicalGraph& macro_graph) {
        visualization_msgs::Marker nodes;
        nodes.header = macro_graph.header;
        nodes.ns = "gng_macro_nodes";
        nodes.id = 0;
        nodes.type = visualization_msgs::Marker::SPHERE_LIST;
        nodes.action = visualization_msgs::Marker::ADD;
        nodes.pose.orientation.w = 1.0;
        nodes.scale.x = 0.60;
        nodes.scale.y = 0.60;
        nodes.scale.z = 0.60;
        nodes.color.r = 1.0;
        nodes.color.g = 0.55;
        nodes.color.b = 0.0;
        nodes.color.a = 1.0;

        for (const auto& node : macro_graph.nodes) {
            nodes.points.push_back(node.pose.position);
        }

        visualization_msgs::Marker edges;
        edges.header = macro_graph.header;
        edges.ns = "gng_macro_edges";
        edges.id = 0;
        edges.type = visualization_msgs::Marker::LINE_LIST;
        // 起動前にRVizへ残っている旧macroエッジを消去する。
        edges.action = visualization_msgs::Marker::DELETE;
        edges.pose.orientation.w = 1.0;
        edges.scale.x = 0.14;
        edges.color.r = 1.0;
        edges.color.g = 1.0;
        edges.color.b = 1.0;
        edges.color.a = 1.0;

        macro_nodes_marker_pub_.publish(nodes);
        macro_edges_marker_pub_.publish(edges);

        visualization_msgs::MarkerArray labels;
        visualization_msgs::Marker clear_labels;
        clear_labels.header = macro_graph.header;
        clear_labels.ns = "gng_macro_keyframe_counts";
        clear_labels.action = visualization_msgs::Marker::DELETEALL;
        labels.markers.push_back(clear_labels);
        int label_id = 0;
        for (const auto& node : macro_graph.nodes) {
            visualization_msgs::Marker label;
            label.header = macro_graph.header;
            label.ns = "gng_macro_keyframe_counts";
            label.id = label_id++;
            label.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
            label.action = visualization_msgs::Marker::ADD;
            label.pose.position = node.pose.position;
            label.pose.position.x += 0.40;
            label.pose.position.y += 0.40;
            label.pose.position.z += 0.45;
            label.pose.orientation.w = 1.0;
            label.scale.z = 0.45;
            label.color.r = 1.0;
            label.color.g = 0.55;
            label.color.b = 0.0;
            label.color.a = 1.0;
            std::size_t covered_directions=0;
            for(std::size_t direction=0;direction<6;++direction){
                const uint64_t keyframes=static_cast<uint64_t>(
                    node.keyframe_yaw_bin_counts[direction]);
                if(keyframes>=macro_covered_yaw_min_keyframes_)
                    ++covered_directions;
            }
            label.text=std::to_string(covered_directions)+"/6";
            labels.markers.push_back(label);
        }
        macro_keyframe_count_marker_pub_.publish(labels);
    }

    void publishMesoGraphMarkers(
        const gng_mapper::TopologicalGraph& meso,
        int64_t goal_id,float goal_yaw,bool publish_goal=true) {
        visualization_msgs::Marker nodes;
        nodes.header = meso.header;
        nodes.ns = "gng_meso_nodes";
        nodes.id = 0;
        nodes.type = visualization_msgs::Marker::SPHERE_LIST;
        nodes.action = visualization_msgs::Marker::ADD;
        nodes.pose.orientation.w = 1.0;
        nodes.scale.x = 0.30;
        nodes.scale.y = 0.30;
        nodes.scale.z = 0.30;
        nodes.color.r = 0.0;
        nodes.color.g = 0.0;
        nodes.color.b = 1.0;
        nodes.color.a = 1.0;
        for (const auto& node : meso.nodes) {
            nodes.points.push_back(node.pose.position);
            std_msgs::ColorRGBA color;
            const bool is_boundary=node.id>=0 &&
                boundary_meso_ids_.count(static_cast<uint64_t>(node.id))!=0;
            color.r=is_boundary?0.65f:0.0f;
            color.g=0.0f;
            color.b=1.0f;
            color.a=1.0f;
            nodes.colors.push_back(color);
        }

        visualization_msgs::Marker edges;
        edges.header = meso.header;
        edges.ns = "gng_meso_edges";
        edges.id = 0;
        edges.type = visualization_msgs::Marker::LINE_LIST;
        edges.action = visualization_msgs::Marker::ADD;
        edges.pose.orientation.w = 1.0;
        edges.scale.x = 0.08;
        edges.color.r = 0.0;
        edges.color.g = 1.0;
        edges.color.b = 0.0;
        edges.color.a = 1.0;
        std::unordered_map<int64_t, geometry_msgs::Point> positions;
        for (const auto& node : meso.nodes) positions.emplace(node.id, node.pose.position);
        for (const auto& edge : meso.edges) {
            const auto from = positions.find(edge.from_id);
            const auto to = positions.find(edge.to_id);
            if (from == positions.end() || to == positions.end()) continue;
            edges.points.push_back(from->second);
            edges.points.push_back(to->second);
        }

        visualization_msgs::Marker goal;
        goal.header = meso.header;
        goal.ns = "gng_meso_goal";
        goal.id = 0;
        goal.type = visualization_msgs::Marker::SPHERE;
        goal.pose.orientation.w = 1.0;
        goal.scale.x = 0.50;
        goal.scale.y = 0.50;
        goal.scale.z = 0.50;
        goal.color.r = 1.0;
        goal.color.g = 0.0;
        goal.color.b = 0.0;
        goal.color.a = 1.0;
        goal.action = visualization_msgs::Marker::DELETE;
        for (const auto& node : meso.nodes) {
            if (node.id != goal_id) continue;
            goal.pose.position = node.pose.position;
            goal.action = visualization_msgs::Marker::ADD;
            break;
        }

        visualization_msgs::Marker goal_yaw_arrow=goal;
        goal_yaw_arrow.ns="gng_meso_goal_yaw";
        goal_yaw_arrow.id=1;
        goal_yaw_arrow.type=visualization_msgs::Marker::ARROW;
        goal_yaw_arrow.pose.orientation.x=0.0;
        goal_yaw_arrow.pose.orientation.y=0.0;
        goal_yaw_arrow.pose.orientation.z=std::sin(0.5f*goal_yaw);
        goal_yaw_arrow.pose.orientation.w=std::cos(0.5f*goal_yaw);
        goal_yaw_arrow.scale.x=0.90;
        goal_yaw_arrow.scale.y=0.22;
        goal_yaw_arrow.scale.z=0.22;

        meso_nodes_marker_pub_.publish(nodes);
        meso_edges_marker_pub_.publish(edges);
        if(publish_goal){
            exploration_goal_marker_pub_.publish(goal);
            exploration_goal_marker_pub_.publish(goal_yaw_arrow);
        }
    }

    struct FreeSpaceRaySegment { Eigen::Vector3f direction; float first; float last; };
    std::vector<FreeSpaceRaySegment> makeFreeSpaceRaySegments(
        const Eigen::Vector3f& camera,
        const std::vector<Eigen::Vector3f>& features){
        std::vector<FreeSpaceRaySegment> segments;
        const float clearance=std::max(0.0f,free_space_feature_endpoint_clearance_);
        if(minimum_free_space_world_z_>max_free_space_world_z_) return {};
        for(const auto& feature:features){
            const Eigen::Vector3f offset=feature-camera;
            const float length=offset.norm();
            if(!std::isfinite(length) || length<0.1f || length<=clearance) continue;
            const Eigen::Vector3f direction=offset/length;
            float first=0.0f, last=length-clearance;
            if(std::abs(direction.z())<1e-8f){
                if(camera.z()<minimum_free_space_world_z_ ||
                   camera.z()>max_free_space_world_z_) continue;
            }else{
                const float a=(minimum_free_space_world_z_-camera.z())/direction.z();
                const float b=(max_free_space_world_z_-camera.z())/direction.z();
                first=std::max(first,std::min(a,b));
                last=std::min(last,std::max(a,b));
            }
            if(last>first) segments.push_back({direction,first,last});
        }
        return segments;
    }

};



int main(int argc, char** argv)
{
    ros::init(argc, argv, "gng_mapper");

    ros::NodeHandle nh;

    GNGMapper mapper(nh);

    ROS_INFO("GNG Mapper Started");

    ros::spin();

    mapper.saveOnShutdown();

    return 0;
}
