#pragma once
#include "el/scenario_plan.hpp"
#include <algorithm>
#include <cstring>
#include <deque>
#include <fstream>
#include <nlohmann/json.hpp>
#include <type_traits>

namespace el::scenario::capture {
// Captures are local to the evaluation build. The structs contain no pointers.
// pack 함수는 KN_Yeon 담당 (Git 이력 기준)
template<class T> nlohmann::json pack(const T& value){
  static_assert(std::is_trivially_copyable_v<T>);
  const auto* p=reinterpret_cast<const std::uint8_t*>(&value);
  return nlohmann::json::binary(std::vector<std::uint8_t>(p,p+sizeof(T)));
}
// unpack 함수는 KN_Yeon 담당 (Git 이력 기준)
template<class T> T unpack(const nlohmann::json& blob){
  static_assert(std::is_trivially_copyable_v<T>);
  const auto& data=blob.get_binary();
  if(data.size()!=sizeof(T))throw std::runtime_error("incompatible path capture ABI");
  T value{};std::memcpy(&value,data.data(),sizeof(T));return value;
}
// save 함수는 KN_Yeon 담당 (Git 이력 기준)
inline void save(const std::string& prefix,const Request& req,const std::vector<Path>& cache,
                 const std::deque<std::pair<uint64_t,Frame>>& sources,int selected,
                 bool applied,const std::array<double,48>& checked,double decision,float max_age){
  auto candidates=nlohmann::json::array();
  for(size_t i=0;i<cache.size();++i){
    const auto& prior=cache[cache.size()-1-i];
    auto f=std::find_if(sources.rbegin(),sources.rend(),[&](const auto& s){return s.first==prior.generation;});
    if(f==sources.rend())continue;
    double age=(checked[i]>0?checked[i]:decision)-prior.created;
    candidates.push_back({{"rank",i},{"age",age},{"frame",pack(f->second)},{"path",pack(prior)}});
  }
  nlohmann::json record={{"version",1},{"generation",req.generation},{"epoch",req.epoch},{"stamp",req.timestamp},
    {"selected",selected},{"applied",applied},{"max_age",max_age},{"frame",pack(req.frame)},
    {"width",req.map.width},{"height",req.map.height},{"resolution",req.map.resolution},{"x0",req.map.x0},
    {"y0",req.map.y0},{"cells",nlohmann::json::binary(req.cells)},{"returns",req.returns},{"candidates",candidates}};
  std::ofstream out(prefix+"-"+std::to_string(req.generation)+".cbor",std::ios::binary);
  out.exceptions(std::ios::failbit|std::ios::badbit);
  nlohmann::json::to_cbor(record,out);
  out.close();
}
}
