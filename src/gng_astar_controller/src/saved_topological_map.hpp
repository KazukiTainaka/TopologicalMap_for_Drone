#pragma once

#include <gng_mapper/TopologicalGraph.h>
#include <cmath>
#include <algorithm>
#include <set>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// Mapperの保存形式を読み取るだけの地図。探索状態や目標を作成しない。
struct SavedTopologicalMap {
  gng_mapper::TopologicalGraph meso, macro, micro;
};

inline bool loadSavedTopologicalMap(const std::string& path,
                                    SavedTopologicalMap& output,
                                    std::string& error) {
  std::ifstream input(path.c_str());
  if(!input){ error="cannot open map file: "+path; return false; }
  const auto fail=[&](const std::string& section){
    error="invalid or incomplete map section: "+section; return false;
  };
  const auto expect=[&](const char* name){
    std::string token; return static_cast<bool>(input>>token) && token==name;
  };
  // 破損ファイルの不正な個数による過大確保を避ける。
  const std::size_t max_records=10000000;
  const auto countSection=[&](const char* name,std::size_t& count){
    return expect(name) && static_cast<bool>(input>>count) && count<=max_records;
  };
  SavedTopologicalMap map;
  map.meso.layer="meso"; map.macro.layer="macro"; map.micro.layer="micro";
  map.meso.header.frame_id=map.macro.header.frame_id=map.micro.header.frame_id="global";
  std::string version;
  if(!(input>>version) || (version!="GNG_MAPPER_MAP_V1" &&
      version!="GNG_MAPPER_MAP_V2" && version!="GNG_MAPPER_MAP_V3"))
    return fail("header");
  int limit=0,learning=0;
  if(!expect("MESO_LIMIT") || !(input>>limit) || !expect("MESO_LEARNING") ||
     !(input>>learning)) return fail("MESO_LIMIT/MESO_LEARNING");
  std::size_t count=0;
  if(!countSection("MESO_NODES",count)) return fail("MESO_NODES");
  std::unordered_map<int64_t,std::size_t> meso_index;
  for(std::size_t i=0;i<count;++i){
    gng_mapper::GraphNode node; double ignored_error=0;
    if(!(input>>node.id>>node.pose.position.x>>node.pose.position.y>>
         node.pose.position.z>>ignored_error>>node.observation_count) ||
       node.id<0 || !std::isfinite(node.pose.position.x) ||
       !std::isfinite(node.pose.position.y) || !std::isfinite(node.pose.position.z) ||
       !std::isfinite(ignored_error) || !meso_index.emplace(node.id,i).second)
      return fail("MESO_NODES");
    node.parent_id=-1; node.pose.orientation.w=1.0;
    map.meso.nodes.push_back(node);
  }
  const auto readEdges=[&](const char* name,gng_mapper::TopologicalGraph& graph,
                           const std::unordered_map<int64_t,std::size_t>& index){
    std::size_t n=0; if(!countSection(name,n)) return false;
    for(std::size_t i=0;i<n;++i){
      gng_mapper::GraphEdge edge;
      if(!(input>>edge.from_id>>edge.to_id) || edge.from_id==edge.to_id ||
         !index.count(edge.from_id) || !index.count(edge.to_id)) return false;
      const auto& a=graph.nodes[index.at(edge.from_id)].pose.position;
      const auto& b=graph.nodes[index.at(edge.to_id)].pose.position;
      edge.distance=std::sqrt((a.x-b.x)*(a.x-b.x)+(a.y-b.y)*(a.y-b.y)+
                              (a.z-b.z)*(a.z-b.z));
      edge.cost=edge.distance; graph.edges.push_back(edge);
    }
    return true;
  };
  if(!readEdges("MESO_EDGES",map.meso,meso_index)) return fail("MESO_EDGES");
  if(!countSection("MACRO_NODES",count)) return fail("MACRO_NODES");
  std::unordered_map<int64_t,std::size_t> macro_index;
  for(std::size_t i=0;i<count;++i){
    gng_mapper::GraphNode node; uint64_t anchor=0;
    if(!(input>>node.id>>anchor>>node.pose.position.x>>node.pose.position.y>>
         node.pose.position.z) || node.id<0 || !std::isfinite(node.pose.position.x) ||
       !std::isfinite(node.pose.position.y) || !std::isfinite(node.pose.position.z) ||
       !macro_index.emplace(node.id,i).second) return fail("MACRO_NODES");
    node.parent_id=-1; node.pose.orientation.w=1.0; map.macro.nodes.push_back(node);
  }
  int64_t next_id=0;
  if(!expect("NEXT_MACRO_ID") || !(input>>next_id)) return fail("NEXT_MACRO_ID");
  if(!readEdges("MACRO_EDGES",map.macro,macro_index)) return fail("MACRO_EDGES");
  // 古い地図に含まれるmacroエッジは互換読込のみ行い、復元しない。
  map.macro.edges.clear();
  if(!countSection("MACRO_CHECKED_MESO",count)) return fail("MACRO_CHECKED_MESO");
  for(std::size_t i=0;i<count;++i){ uint64_t id; if(!(input>>id)) return fail("MACRO_CHECKED_MESO"); }
  if(!countSection("MESO_TO_MACRO",count)) return fail("MESO_TO_MACRO");
  for(std::size_t i=0;i<count;++i){
    int64_t meso_id,macro_id;
    if(!(input>>meso_id>>macro_id) || !meso_index.count(meso_id) || !macro_index.count(macro_id))
      return fail("MESO_TO_MACRO");
    auto& node=map.meso.nodes[meso_index.at(meso_id)];
    if(node.parent_id!=-1) return fail("duplicate MESO_TO_MACRO");
    node.parent_id=macro_id;
    ++map.macro.nodes[macro_index.at(macro_id)].assigned_meso_count;
  }
  if(!countSection("EDGE_STATES",count)) return fail("EDGE_STATES");
  for(std::size_t i=0;i<count;++i){
    uint64_t a,b; uint32_t detections,clear; int blocked;
    if(!(input>>a>>b>>detections>>clear>>blocked)) return fail("EDGE_STATES");
  }
  if(!countSection("ISOLATED_COUNTS",count)) return fail("ISOLATED_COUNTS");
  for(std::size_t i=0;i<count;++i){ uint64_t id; uint32_t n; if(!(input>>id>>n)) return fail("ISOLATED_COUNTS"); }
  if(!countSection("MERGE_COUNTS",count)) return fail("MERGE_COUNTS");
  for(std::size_t i=0;i<count;++i){ uint64_t a,b; uint32_t n; if(!(input>>a>>b>>n)) return fail("MERGE_COUNTS"); }
  if(!countSection("MICRO_NODES",count)) return fail("MICRO_NODES");
  std::unordered_set<int64_t> micro_ids;
  for(std::size_t i=0;i<count;++i){
    gng_mapper::GraphNode node; std::size_t bin=0;
    auto& p=node.pose.position; auto& q=node.pose.orientation;
    if(!(input>>node.id>>node.parent_id>>bin>>p.x>>p.y>>p.z>>q.x>>q.y>>q.z>>q.w) ||
       node.id<0 || bin>=6 || !micro_ids.insert(node.id).second ||
       !macro_index.count(node.parent_id) || !std::isfinite(p.x) || !std::isfinite(p.y) ||
       !std::isfinite(p.z) || !std::isfinite(q.x) || !std::isfinite(q.y) ||
       !std::isfinite(q.z) || !std::isfinite(q.w)) return fail("MICRO_NODES");
    if(version=="GNG_MAPPER_MAP_V3" &&
       !(input>>node.observation_count>>node.visible_meso_node_count)) return fail("MICRO_NODES metadata");
    const double norm=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
    if(!std::isfinite(norm) || norm<1e-6) return fail("MICRO_NODES orientation");
    q.x/=norm; q.y/=norm; q.z/=norm; q.w/=norm;
    node.assigned_keyframe_count=1; node.keyframe_yaw_bin_counts[bin]=1;
    map.micro.nodes.push_back(node);
  }
  if(version=="GNG_MAPPER_MAP_V2" || version=="GNG_MAPPER_MAP_V3"){
    if(!expect("NEXT_MICRO_ID") || !(input>>next_id)) return fail("NEXT_MICRO_ID");
  }else if(count!=0) return fail("V1 MICRO_NODES");
  std::size_t micro_edges=0;
  if(!countSection("MICRO_EDGES",micro_edges) || micro_edges!=0 || !expect("END"))
    return fail("MICRO_EDGES/END");
  // 古い保存地図でも、同じmacro・yaw区画にある最小IDのmicroのみを使用。
  std::sort(map.micro.nodes.begin(),map.micro.nodes.end(),
      [](const gng_mapper::GraphNode& a,const gng_mapper::GraphNode& b){return a.id<b.id;});
  std::set<std::pair<int64_t,std::size_t>> seen_bins;
  map.micro.nodes.erase(std::remove_if(map.micro.nodes.begin(),map.micro.nodes.end(),
      [&](const gng_mapper::GraphNode& node){
        std::size_t bin=0;
        while(bin<6 && node.keyframe_yaw_bin_counts[bin]==0) ++bin;
        return !seen_bins.emplace(node.parent_id,bin).second;
      }),map.micro.nodes.end());
  if(map.meso.nodes.empty()) return fail("empty MESO_NODES");
  output=std::move(map); error.clear(); return true;
}
