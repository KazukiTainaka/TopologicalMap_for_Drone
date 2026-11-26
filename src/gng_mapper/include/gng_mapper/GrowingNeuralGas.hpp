//
//  GrowingNeuralGas.hpp
//
//  Created by watanabe on 2024/05/16.
//

#ifndef GrowingNeuralGas_hpp
#define GrowingNeuralGas_hpp

#include <iostream>
#include <stdio.h>
#include <vector>
#include <queue>
#include <unordered_set>
#include <unordered_map>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#define EIGEN_NO_DEBUG // コード内のassertを無効化
#include <Eigen/Core>
#include <Eigen/Eigen>

#define START_NODE_NUM      2       // 初期ノード数
#define BETA                0.005   // 減衰率
#define ALFA                0.5     // 減衰率

#define MAX_EDGE_AGE        100     // 最大エッジ年齢

namespace GNG {

/* ノードクラス */
template <typename PointT>
class NeuronNode {
public:
    
    int id = -1;        //!< ID
    uint64_t persistent_id = 0;  //!< 削除後も再利用されないID
    float error = 1.0;  //!< 積算誤差
    uint32_t observation_count = 0;  //!< 勝者ノードとして観測された回数
    
    /* ベクトル */
    PointT weight;
    
    NeuronNode(){};
    NeuronNode(int id, uint64_t persistent_id, PointT weight)
        : id(id), persistent_id(persistent_id), weight(weight) {};
    ~NeuronNode(){};
};

template <typename PointT>
class GrowingNeuralGas {
    /* データ構造 */
public:
    std::vector<NeuronNode<PointT>> nodes;                              //!< 動的ノードリスト
    std::unordered_map<int, std::unordered_set<int>> edges_per_node;    //!< 隣接ノードの集合 key: node id, value: neighbours
    Eigen::MatrixXi edges;                                              //!< エッジの集合(エッジ年齢) 0:非接続, ≥1:接続
    int n_learning = 0; //!< 学習回数カウント
    
private:
    std::queue<int> addable_node_indicies;  //!< 追加可能なノードID
    int n_trial = 0;  //!< 試行回数
    int weight_demention = 2;
    uint64_t next_persistent_id = 1;
    int maximum_node_count = 300;
    int insertion_period = 100;
    int runtime_per_frame = 100;
    float winner_learning_rate = 0.08f;
    float neighbour_learning_rate = 0.008f;
    float minimum_node_distance = 0.0f;
    bool adaptive_learning_enabled = false;
    uint32_t stable_observation_count = 10;
    uint32_t fixed_observation_count = 50;
    float stable_learning_scale = 0.25f;
    float fixed_learning_scale = 0.025f;
    std::unordered_set<uint64_t> frozen_persistent_ids;
    
    /* 関数 */
public:
    GrowingNeuralGas(int weight_demention);
    ~GrowingNeuralGas();

    void configure(int maximum_nodes,
                   int node_insertion_period,
                   int training_iterations_per_frame,
                   float winner_rate,
                   float neighbour_rate,
                   float minimum_distance);
    void configureAdaptiveLearning(uint32_t stable_count,
                                   uint32_t fixed_count,
                                   float stable_scale,
                                   float fixed_scale);
    void setMaximumNodeCount(int maximum_nodes);
    int maximumNodeCount() const { return maximum_node_count; }
    uint64_t nextPersistentId() const { return next_persistent_id; }
    void setFrozenPersistentNode(int64_t persistent_id) {
        frozen_persistent_ids.clear();
        if (persistent_id >= 0)
            frozen_persistent_ids.insert(static_cast<uint64_t>(persistent_id));
    }
    void setFrozenPersistentNodes(const std::vector<int64_t>& persistent_ids) {
        frozen_persistent_ids.clear();
        for (const int64_t id : persistent_ids)
            if (id >= 0)
                frozen_persistent_ids.insert(static_cast<uint64_t>(id));
    }
    bool isFrozenNode(int node_id) const {
        return node_id >= 0 &&
            node_id < static_cast<int>(nodes.size()) &&
            nodes[node_id].id >= 0 &&
            frozen_persistent_ids.count(nodes[node_id].persistent_id) != 0;
    }
    bool insertNodeAtDistantSample(const PointT& sample,
                                   float insertion_distance);
    bool mergeNodes(const std::vector<int>& node_ids,
                    uint64_t* new_persistent_id = nullptr);
    bool removeNode(int node_id, bool force = false);
    void removeEdge(int node_1, int node_2) { remove_edge(node_1, node_2); }
    void replaceEdges(const std::vector<std::pair<int, int>>& new_edges);
    bool restoreState(
        const std::vector<NeuronNode<PointT>>& restored_nodes,
        const std::vector<std::pair<uint64_t, uint64_t>>& restored_edges,
        int restored_learning_count);
    
    /* GNG 実行関数 */
    void gngTrain(const std::vector<PointT>& sample_data);
    void gngTrainWithDistantInsertion(
        const std::vector<PointT>& sample_data,
        float distant_insertion_distance);
    void trainOneWithDistantInsertion(const PointT& sample,
                                      float distant_insertion_distance);

    /* 接続エッジを持たない有効ノードを削除 */
    int removeIsolatedNodes();

private:
    /* neuron 操作関数 */
    void update_node_weight(int node_id, PointT weight, float step);    // ノードの重みの更新
    int add_node(PointT weight);                                        // ノードの追加
    void remove_node(int node_id);                                          // ノードの削除
    void add_edge(int node_1, int node_2);                                  // エッジの追加
    void remove_edge(int node_1, int node_2);                               // エッジの削除
    float calc_squaredNorm(PointT weight_1, PointT weight_2);       // 距離(二乗誤差)計算
    
    /* 学習関数 */
    void one_train_update(PointT sample);
    void insert_node_by_accumulated_error();
    
};

}

#endif /* GrowingNeuralGas_hpp */
