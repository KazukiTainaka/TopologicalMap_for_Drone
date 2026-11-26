#include "gng_mapper/GrowingNeuralGas.hpp"

using namespace GNG;
using namespace std;

template <typename PointT>
GrowingNeuralGas<PointT>::GrowingNeuralGas(int weight_demention) : weight_demention(weight_demention)
{
    nodes.resize(static_cast<std::size_t>(maximum_node_count));
    edges = Eigen::MatrixXi::Zero(maximum_node_count, maximum_node_count);
    // キューに追加可能ノード登録
    for (int i = 0; i < maximum_node_count; i++) {
        addable_node_indicies.push(i);
    }
    // 初期ノード数に応じて、原点周辺の指定範囲へランダムにノードを生成
    PointT random_weight;
    for (int i = 0; i < START_NODE_NUM; i++) {
        for (int j = 0; j < weight_demention; j++) {
            const float unit_random = static_cast<float>(rand()) / RAND_MAX;
            if (j == 0 || j == 1) {
                // Global x/y: [-1.0, 1.0] m.
                random_weight(j) = -1.0f + 2.0f * unit_random;
            } else if (j == 2) {
                // Global z: [0.5, 1.0] m.
                random_weight(j) = 0.5f + 0.5f * unit_random;
            } else {
                random_weight(j) = unit_random;
            }
        }
        add_node(random_weight);
    }
}

template <typename PointT>
GrowingNeuralGas<PointT>::~GrowingNeuralGas()
{
}

template <typename PointT>
void GrowingNeuralGas<PointT>::configure(
    int maximum_nodes,
    int node_insertion_period,
    int training_iterations_per_frame,
    float winner_rate,
    float neighbour_rate,
    float minimum_distance)
{
    setMaximumNodeCount(maximum_nodes);
    insertion_period = std::max(1, node_insertion_period);
    runtime_per_frame = std::max(1, training_iterations_per_frame);
    winner_learning_rate = std::max(0.0f, winner_rate);
    neighbour_learning_rate = std::max(0.0f, neighbour_rate);
    minimum_node_distance = std::max(0.0f, minimum_distance);
}

template <typename PointT>
void GrowingNeuralGas<PointT>::setMaximumNodeCount(int maximum_nodes)
{
    const int requested = std::max(START_NODE_NUM, maximum_nodes);
    if (requested > static_cast<int>(nodes.size())) {
        const int previous_size = static_cast<int>(nodes.size());
        nodes.resize(static_cast<std::size_t>(requested));
        Eigen::MatrixXi expanded = Eigen::MatrixXi::Zero(requested, requested);
        if (previous_size > 0 && edges.rows() == previous_size &&
            edges.cols() == previous_size) {
            expanded.topLeftCorner(previous_size, previous_size) = edges;
        }
        edges.swap(expanded);
        for (int index = previous_size; index < requested; ++index)
            addable_node_indicies.push(index);
    }
    maximum_node_count = requested;
}

template <typename PointT>
void GrowingNeuralGas<PointT>::configureAdaptiveLearning(
    uint32_t stable_count, uint32_t fixed_count,
    float stable_scale, float fixed_scale)
{
    adaptive_learning_enabled = true;
    stable_observation_count = stable_count;
    fixed_observation_count = std::max(stable_count, fixed_count);
    stable_learning_scale = std::max(0.0f, stable_scale);
    fixed_learning_scale = std::max(0.0f, fixed_scale);
}

template <typename PointT>
bool GrowingNeuralGas<PointT>::insertNodeAtDistantSample(
    const PointT& sample, float insertion_distance)
{
    int nearest_id = -1;
    float nearest_distance = std::numeric_limits<float>::infinity();
    int valid_node_count = 0;
    for (const auto& node : nodes) {
        if (node.id < 0) continue;
        ++valid_node_count;
        const float distance = (sample - node.weight).norm();
        if (distance < nearest_distance) {
            nearest_distance = distance;
            nearest_id = node.id;
        }
    }
    if (nearest_id < 0 || valid_node_count >= maximum_node_count ||
        addable_node_indicies.empty() ||
        nearest_distance < std::max(insertion_distance, 0.0f)) {
        return false;
    }

    const int new_node_id = add_node(sample);
    add_edge(nearest_id, new_node_id);
    nodes[new_node_id].error = nodes[nearest_id].error;
    return true;
}

template <typename PointT>
bool GrowingNeuralGas<PointT>::mergeNodes(
    const std::vector<int>& node_ids, uint64_t* new_persistent_id)
{
    std::unordered_set<int> merged_ids;
    PointT centroid = PointT::Zero();
    float accumulated_error = 0.0f;
    uint64_t accumulated_observations = 0;
    for (const int node_id : node_ids) {
        if (node_id < 0 || node_id >= static_cast<int>(nodes.size()) ||
            nodes[node_id].id < 0 || !merged_ids.insert(node_id).second) {
            continue;
        }
        if (isFrozenNode(node_id)) return false;
        centroid += nodes[node_id].weight;
        accumulated_error += nodes[node_id].error;
        accumulated_observations += nodes[node_id].observation_count;
    }
    if (merged_ids.size() < 2) return false;
    centroid /= static_cast<float>(merged_ids.size());

    std::unordered_set<int> external_neighbours;
    for (const int node_id : merged_ids) {
        const auto found = edges_per_node.find(node_id);
        if (found == edges_per_node.end()) continue;
        for (const int neighbour : found->second) {
            if (merged_ids.count(neighbour) == 0 && neighbour >= 0 &&
                neighbour < static_cast<int>(nodes.size()) &&
                nodes[neighbour].id >= 0) {
                external_neighbours.insert(neighbour);
            }
        }
    }

    for (const int node_id : merged_ids) {
        std::vector<int> neighbours;
        const auto found = edges_per_node.find(node_id);
        if (found != edges_per_node.end())
            neighbours.assign(found->second.begin(), found->second.end());
        for (const int neighbour : neighbours) remove_edge(node_id, neighbour);
    }
    for (const int node_id : merged_ids) remove_node(node_id);

    if (addable_node_indicies.empty()) return false;
    const int new_node_id = add_node(centroid);
    nodes[new_node_id].error = accumulated_error /
        static_cast<float>(merged_ids.size());
    nodes[new_node_id].observation_count = static_cast<uint32_t>(
        std::min<uint64_t>(accumulated_observations,
            std::numeric_limits<uint32_t>::max()));
    for (const int neighbour : external_neighbours) add_edge(new_node_id, neighbour);
    if (new_persistent_id != nullptr)
        *new_persistent_id = nodes[new_node_id].persistent_id;
    return true;
}

template <typename PointT>
bool GrowingNeuralGas<PointT>::removeNode(int node_id, bool force)
{
    if (node_id < 0 || node_id >= static_cast<int>(nodes.size()) ||
        nodes[node_id].id < 0 || (!force && isFrozenNode(node_id)))
        return false;
    std::vector<int> neighbours;
    const auto found = edges_per_node.find(node_id);
    if (found != edges_per_node.end())
        neighbours.assign(found->second.begin(), found->second.end());
    for (const int neighbour : neighbours) remove_edge(node_id, neighbour);
    remove_node(node_id);
    return true;
}

template <typename PointT>
bool GrowingNeuralGas<PointT>::restoreState(
    const std::vector<NeuronNode<PointT>>& restored_nodes,
    const std::vector<std::pair<uint64_t, uint64_t>>& restored_edges,
    int restored_learning_count)
{
    if (restored_nodes.empty()) return false;
    setMaximumNodeCount(std::max(
        maximum_node_count, static_cast<int>(restored_nodes.size())));

    nodes.assign(static_cast<std::size_t>(maximum_node_count),
                 NeuronNode<PointT>());
    edges_per_node.clear();
    edges = Eigen::MatrixXi::Zero(maximum_node_count, maximum_node_count);
    std::queue<int> empty_indices;
    addable_node_indicies.swap(empty_indices);
    frozen_persistent_ids.clear();

    std::unordered_map<uint64_t, int> id_by_persistent;
    uint64_t maximum_persistent_id = 0;
    for (std::size_t index = 0; index < restored_nodes.size(); ++index) {
        NeuronNode<PointT> node = restored_nodes[index];
        node.id = static_cast<int>(index);
        nodes[index] = node;
        edges_per_node[node.id] = std::unordered_set<int>();
        id_by_persistent[node.persistent_id] = node.id;
        maximum_persistent_id = std::max(
            maximum_persistent_id, node.persistent_id);
    }
    for (int index = static_cast<int>(restored_nodes.size());
         index < maximum_node_count; ++index) {
        addable_node_indicies.push(index);
    }
    for (const auto& edge : restored_edges) {
        const auto first = id_by_persistent.find(edge.first);
        const auto second = id_by_persistent.find(edge.second);
        if (first == id_by_persistent.end() ||
            second == id_by_persistent.end() ||
            first->second == second->second) continue;
        add_edge(first->second, second->second);
    }
    next_persistent_id = maximum_persistent_id + 1;
    n_learning = std::max(0, restored_learning_count);
    n_trial = 0;
    return true;
}

template <typename PointT>
void GrowingNeuralGas<PointT>::replaceEdges(
    const std::vector<std::pair<int, int>>& new_edges)
{
    std::vector<std::pair<int, int>> old_edges;
    for (const auto& item : edges_per_node) {
        for (const int neighbour : item.second) {
            if (item.first < neighbour) old_edges.emplace_back(item.first, neighbour);
        }
    }
    for (const auto& edge : old_edges) remove_edge(edge.first, edge.second);
    for (const auto& edge : new_edges) {
        if (edge.first < 0 ||
            edge.first >= static_cast<int>(nodes.size()) ||
            edge.second < 0 ||
            edge.second >= static_cast<int>(nodes.size()) ||
            edge.first == edge.second || nodes[edge.first].id < 0 ||
            nodes[edge.second].id < 0) continue;
        add_edge(edge.first, edge.second);
    }
}

/* ノード・エッジ処理関数 */
// ノードの重みの更新
template <typename PointT>
void GrowingNeuralGas<PointT>::update_node_weight(int node_id, PointT weight, float step)
{
    if (isFrozenNode(node_id)) return;
    nodes[node_id].weight += step * (weight - nodes[node_id].weight);
}

// ノードの追加
template <typename PointT>
int GrowingNeuralGas<PointT>::add_node(PointT weight)
{
    int node_id = addable_node_indicies.front();    // 空きノードのID取得
    addable_node_indicies.pop();
    nodes[node_id] = NeuronNode<PointT>(
        node_id, next_persistent_id++, weight);
    edges_per_node[node_id] = unordered_set<int>();
    return node_id;
}

// ノードの削除
template <typename PointT>
void GrowingNeuralGas<PointT>::remove_node(int node)
{
    if (!edges_per_node[node].empty()) return;
    edges_per_node.erase(node);
    nodes[node].id = -1;
    addable_node_indicies.push(node); // 削除したノードIDを追加可能ノードとして登録
}

// エッジの追加
template <typename PointT>
void GrowingNeuralGas<PointT>::add_edge(int node_1, int node_2)
{
    // すでにエッジが存在する場合、エッジ年齢をリセット
    if (edges(node_1, node_2) > 0) {
        edges(node_1, node_2) = 1;
        edges(node_2, node_1) = 1;
    }
    // エッジがまだない場合、接続
    else {
        edges_per_node[node_1].insert(node_2);
        edges_per_node[node_2].insert(node_1);
        edges(node_1, node_2) = 1;
        edges(node_2, node_1) = 1;
    }
}

// エッジの削除
template <typename PointT>
void GrowingNeuralGas<PointT>::remove_edge(int node_1, int node_2)
{
    edges_per_node[node_1].erase(node_2);
    edges_per_node[node_2].erase(node_1);
    edges(node_1, node_2) = 0;
    edges(node_2, node_1) = 0;
}

// 距離(二乗誤差)計算
template <typename PointT>
float GrowingNeuralGas<PointT>::calc_squaredNorm(PointT weight_1, PointT weight_2)
{
    return (weight_1 - weight_2).squaredNorm();
}

/* GNG 実行関数 */
template <typename PointT>
void GrowingNeuralGas<PointT>::gngTrain(const vector<PointT>& sample_data)
{
    if (sample_data.empty()) return;

    int valid_node_count = 0;
    for (const auto& node : nodes) {
        if (node.id >= 0) ++valid_node_count;
    }
    int sample_index = 0;
    while (valid_node_count < START_NODE_NUM &&
           !addable_node_indicies.empty()) {
        add_node(sample_data[sample_index % sample_data.size()]);
        ++valid_node_count;
        ++sample_index;
    }
    if (valid_node_count < START_NODE_NUM) return;

    int num_of_data = (int)sample_data.size();
    int ramdam_index;
    
    for (int k = 0; k < runtime_per_frame; k++)
    {
        while ((ramdam_index = (int)((double)num_of_data * rand()/RAND_MAX)) == num_of_data);
        one_train_update(sample_data[ramdam_index]);
        ++n_trial;
        if (n_trial >= insertion_period) {
            n_trial = 0;
            insert_node_by_accumulated_error();
        }
    }
}

template <typename PointT>
void GrowingNeuralGas<PointT>::gngTrainWithDistantInsertion(
    const vector<PointT>& sample_data, float distant_insertion_distance)
{
    if (sample_data.empty()) return;

    int valid_node_count = 0;
    for (const auto& node : nodes) {
        if (node.id >= 0) ++valid_node_count;
    }
    int sample_index = 0;
    while (valid_node_count < START_NODE_NUM &&
           !addable_node_indicies.empty()) {
        add_node(sample_data[sample_index % sample_data.size()]);
        ++valid_node_count;
        ++sample_index;
    }
    if (valid_node_count < START_NODE_NUM) return;

    const int num_of_data = static_cast<int>(sample_data.size());
    for (int k = 0; k < runtime_per_frame; ++k) {
        int random_index;
        while ((random_index = static_cast<int>(
                    static_cast<double>(num_of_data) * rand() / RAND_MAX)) ==
               num_of_data) {}
        const PointT& sample = sample_data[random_index];

        // Distant insertion and the standard GNG update are mutually
        // exclusive, but every sampled free-space point advances the common
        // accumulated-error insertion period.
        if (!insertNodeAtDistantSample(sample, distant_insertion_distance))
            one_train_update(sample);
        ++n_trial;
        if (n_trial >= insertion_period) {
            n_trial = 0;
            insert_node_by_accumulated_error();
        }
    }
}

template <typename PointT>
void GrowingNeuralGas<PointT>::trainOneWithDistantInsertion(
    const PointT& sample, float distant_insertion_distance)
{
    int valid_node_count=0;
    for(const auto& node:nodes) if(node.id>=0) ++valid_node_count;
    if(valid_node_count<START_NODE_NUM){
        if(!addable_node_indicies.empty()) add_node(sample);
        return;
    }
    if(!insertNodeAtDistantSample(sample,distant_insertion_distance))
        one_train_update(sample);
    ++n_trial;
    if(n_trial>=insertion_period){
        n_trial=0;
        insert_node_by_accumulated_error();
    }
}

template <typename PointT>
int GrowingNeuralGas<PointT>::removeIsolatedNodes()
{
    vector<int> isolated_node_ids;
    for (const auto& node : nodes) {
        if (node.id < 0) continue;
        if (isFrozenNode(node.id)) continue;
        const auto neighbours = edges_per_node.find(node.id);
        if (neighbours == edges_per_node.end() || neighbours->second.empty()) {
            isolated_node_ids.push_back(node.id);
        }
    }

    for (const int node_id : isolated_node_ids) {
        remove_node(node_id);
    }
    return static_cast<int>(isolated_node_ids.size());
}

/* 累積誤差に基づく標準GNGノード挿入 */
template <typename PointT>
void GrowingNeuralGas<PointT>::insert_node_by_accumulated_error()
{
    int valid_node_count = 0;
    for (const auto& node : nodes)
        if (node.id >= 0) ++valid_node_count;
    if (valid_node_count >= maximum_node_count ||
        addable_node_indicies.empty()) return;

    float max_err_q = 0.0f, max_err_f = 0.0f;
    int max_err_q_id = -1, max_err_f_id = -1;
    for (const auto& node : nodes) {
        if (node.id == -1 || isFrozenNode(node.id)) continue;
        const auto neighbours = edges_per_node.find(node.id);
        if (neighbours == edges_per_node.end() ||
            neighbours->second.empty()) continue;
        if (max_err_q < node.error) {
            max_err_q = node.error;
            max_err_q_id = node.id;
        }
    }
    if (max_err_q_id >= 0) {
        const auto neighbours = edges_per_node.find(max_err_q_id);
        if (neighbours != edges_per_node.end()) {
            for (const int neighbour_id : neighbours->second) {
                if (neighbour_id < 0 ||
                    neighbour_id >= static_cast<int>(nodes.size()) ||
                    nodes[neighbour_id].id == -1 ||
                    isFrozenNode(neighbour_id)) continue;
                if (max_err_f_id < 0 ||
                    max_err_f < nodes[neighbour_id].error) {
                    max_err_f = nodes[neighbour_id].error;
                    max_err_f_id = neighbour_id;
                }
            }
        }
    }
    if (max_err_q_id < 0 || max_err_f_id < 0 ||
        (nodes[max_err_q_id].weight-nodes[max_err_f_id].weight).norm() <
            2.0f*minimum_node_distance) return;

    const int new_node_id = add_node(PointT(
        (nodes[max_err_q_id].weight+nodes[max_err_f_id].weight)*0.5f));
    remove_edge(max_err_q_id,max_err_f_id);
    add_edge(max_err_q_id,new_node_id);
    add_edge(max_err_f_id,new_node_id);
    nodes[max_err_q_id].error -= ALFA*nodes[max_err_q_id].error;
    nodes[max_err_f_id].error -= ALFA*nodes[max_err_f_id].error;
    nodes[new_node_id].error =
        (nodes[max_err_q_id].error+nodes[max_err_f_id].error)*0.5f;
}

/* 学習関数 */
template <typename PointT>
void GrowingNeuralGas<PointT>::one_train_update(PointT sample)
{
    /* 第一、第二勝者ノード探索 */
    float min_dis1 = 1e9, min_dis2 = 1e9;  // 距離の仮保存
    int s1_id = -1, s2_id = -1;            // 第一勝者ノード, 第二勝者ノード
    static float dis;
    for (auto& node : nodes)
    {
        if (node.id == -1) continue;
        // 経路追従中の固定ノードは誤差・観測回数を含めて学習しない。
        if (!isFrozenNode(node.id)) node.error -= BETA * node.error;
        // 距離計算
        dis = calc_squaredNorm(sample, node.weight);
        if (dis < min_dis1) {
            min_dis2 = min_dis1; s2_id = s1_id;
            min_dis1 = dis; s1_id = node.id;
        }
        else if (dis < min_dis2) {
            min_dis2 = dis; s2_id = node.id;
        }
    }
    // 障害物によるエッジ削除後も通常は2ノード以上残るが、破損した状態で
    // 不正な配列アクセスを行わないよう勝者IDを検証する。
    if (s1_id < 0 || s2_id < 0) return;
    min_dis1 = sqrt(min_dis1);
    if (!isFrozenNode(s1_id)) ++nodes[s1_id].observation_count;

    const auto learning_scale = [this](uint32_t observations) {
        if (!adaptive_learning_enabled) return 1.0f;
        if (observations >= fixed_observation_count) return fixed_learning_scale;
        if (observations >= stable_observation_count) return stable_learning_scale;
        return 1.0f;
    };
    
    /* ニューロン更新 */
    //- 第一勝者ノードの更新
    if (!isFrozenNode(s1_id)) nodes[s1_id].error += min_dis1;
    update_node_weight(s1_id, sample,
        winner_learning_rate * learning_scale(nodes[s1_id].observation_count));
    //- s1,s2の接続
    add_edge(s1_id, s2_id);
    //- 第一勝者ノードの隣接ノードの更新 OR 古いエッジの削除、孤立ノードの削除
    // Temporarily disabled: edge aging and deletion by MAX_EDGE_AGE.
    // std::vector<int> delete_edges;
    for (auto &neighbour_node_id : edges_per_node[s1_id])
    {
        /*
        if (edges(s1_id, neighbour_node_id) > MAX_EDGE_AGE) {
            delete_edges.push_back(neighbour_node_id);
            continue;
        }
        */
        update_node_weight(neighbour_node_id, sample,
            neighbour_learning_rate *
            learning_scale(nodes[neighbour_node_id].observation_count));
        // Edge-age increments are paused together with age-based deletion.
        // edges(s1_id, neighbour_node_id)++;
        // edges(neighbour_node_id, s1_id)++;
    }
    /*
    for (auto to_node_id : delete_edges) {
        remove_edge(s1_id, to_node_id);
        if (edges_per_node[to_node_id].empty()) { // 孤立ノードの削除
            remove_node(to_node_id);
        }
    }
    */
    
    n_learning++;
    
}

template class GNG::GrowingNeuralGas<Eigen::Vector3f>;
