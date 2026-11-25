#pragma once
#include <gng_mapper/TopologicalGraph.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <queue>
#include <tuple>
#include <unordered_map>
#include <vector>

// 状態は「前ノード→現在ノード」。各分岐で入射・出射のyaw差を評価する。
class CaptureRoutePlanner {
public:
  using Key=std::tuple<int64_t,int64_t,int64_t>; // 現在、進入元、退出先
  std::unordered_map<int64_t,gng_mapper::GraphNode> nodes;
  std::unordered_map<int64_t,std::vector<int64_t>> neighbours;
  std::map<Key,double> turn_angles;
  double turn_weight=3.0; // 1 radの旋回を3 mの移動に相当させる
  struct Result { std::vector<int64_t> ids; double cost=0.0; double final_yaw=0.0; };

  bool initialize(const gng_mapper::TopologicalGraph& graph){
    nodes.clear(); neighbours.clear(); turn_angles.clear();
    for(const auto& node:graph.nodes) nodes.emplace(node.id,node);
    for(const auto& edge:graph.edges){
      if(edge.from_id==edge.to_id || !nodes.count(edge.from_id) || !nodes.count(edge.to_id)) return false;
      neighbours[edge.from_id].push_back(edge.to_id);
      neighbours[edge.to_id].push_back(edge.from_id);
    }
    for(auto& item:neighbours){
      auto& n=item.second; std::sort(n.begin(),n.end());
      n.erase(std::unique(n.begin(),n.end()),n.end());
      for(const int64_t from:n) for(const int64_t to:n){
        const double incoming=bearing(from,item.first);
        const double outgoing=bearing(item.first,to);
        turn_angles[Key(item.first,from,to)]=angleDistance(incoming,outgoing);
      }
    }
    return !nodes.empty();
  }
  static double angleDistance(double a,double b){ return std::abs(std::atan2(std::sin(a-b),std::cos(a-b))); }
  double bearing(int64_t a,int64_t b) const {
    const auto& p=nodes.at(a).pose.position; const auto& q=nodes.at(b).pose.position;
    return std::atan2(q.y-p.y,q.x-p.x);
  }
  double distance(int64_t a,int64_t b) const {
    const auto& p=nodes.at(a).pose.position; const auto& q=nodes.at(b).pose.position;
    return std::sqrt((p.x-q.x)*(p.x-q.x)+(p.y-q.y)*(p.y-q.y)+(p.z-q.z)*(p.z-q.z));
  }
  Result search(int64_t start,int64_t goal,double start_yaw,
                double goal_yaw=std::numeric_limits<double>::quiet_NaN()) const {
    Result result; result.final_yaw=start_yaw;
    if(!nodes.count(start)||!nodes.count(goal)) return result;
    if(start==goal){ result.ids.push_back(start); if(std::isfinite(goal_yaw)) result.cost=std::max(0.0,turn_weight)*angleDistance(start_yaw,goal_yaw); return result; }
    using State=std::pair<int64_t,int64_t>; // previous, current; -1 means start yaw
    struct Entry { double f,g; State state; bool operator<(const Entry& x)const{return f>x.f;} };
    std::priority_queue<Entry> open; std::map<State,double> best; std::map<State,State> parent;
    const State initial(-1,start); best[initial]=0; open.push({distance(start,goal),0,initial});
    State end; bool found=false; double best_goal=std::numeric_limits<double>::infinity();
    while(!open.empty()){
      const Entry entry=open.top(); open.pop();
      if(entry.g>best[entry.state]+1e-9) continue;
      const int64_t prev=entry.state.first,current=entry.state.second;
      if(entry.f>=best_goal-1e-9) break;
      if(current==goal){
        const double total=entry.g+(std::isfinite(goal_yaw)?std::max(0.0,turn_weight)*angleDistance(bearing(prev,current),goal_yaw):0.0);
        if(total<best_goal){best_goal=total;end=entry.state;found=true;}
        continue;
      }
      const auto adjacent=neighbours.find(current);
      if(adjacent==neighbours.end()) continue;
      for(const int64_t next:adjacent->second){
        const double outgoing=bearing(current,next);
        const double turn=prev<0?angleDistance(start_yaw,outgoing)
            :turn_angles.at(Key(current,prev,next));
        const double g=entry.g+distance(current,next)+std::max(0.0,turn_weight)*turn;
        const State state(current,next); const auto old=best.find(state);
        if(old!=best.end() && g>=old->second-1e-9) continue;
        best[state]=g; parent[state]=entry.state;
        open.push({g+distance(next,goal),g,state});
      }
    }
    if(!found) return result;
    result.cost=best_goal; result.final_yaw=bearing(end.first,end.second);
    for(State state=end;;state=parent.at(state)){
      result.ids.push_back(state.second);
      if(state==initial) break;
    }
    std::reverse(result.ids.begin(),result.ids.end()); return result;
  }
};
