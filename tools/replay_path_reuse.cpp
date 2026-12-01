#include "el/path_residual.hpp"
#include "el/path_reuse_capture.hpp"
#include <iostream>

using namespace el::scenario;
using json=nlohmann::json;

int main(int argc,char** argv){
  if(argc<2)throw std::invalid_argument("expected checkpoint and capture files");
  PathResidual model(argv[1]);
  for(int arg=2;arg<argc;++arg){
    std::ifstream in(argv[arg],std::ios::binary);auto row=json::from_cbor(in);
    if(row.at("version")!=1)throw std::runtime_error("unsupported capture version");
    Request req;req.frame=capture::unpack<Frame>(row.at("frame"));
    req.cells=row.at("cells").get_binary();req.returns=row.at("returns").get<decltype(req.returns)>();
    req.map={nullptr,row.at("width"),row.at("height"),row.at("resolution"),row.at("x0"),row.at("y0")};
    if(req.map.width<=0||req.map.height<=0||req.cells.size()!=size_t(req.map.width)*req.map.height)
      throw std::runtime_error("invalid capture map");
    int attempts=0,first_on=-1,first_zero=-1;
    const int selected=row.at("selected");
    bool verified=false,selected_zero=false;
    std::array<float,4> selected_delta{};
    uint64_t source_generation=0;int prior_id=-1;
    // Freeze the capture clock for both repairs. The recorded age still expires
    // candidates; the live scheduling budget is measured in closed-loop trials.
    std::deque<Frame> frames;
    std::deque<Path> priors;
    std::vector<ReuseCandidate> candidates;
    for(const auto& candidate:row.at("candidates")){
      frames.push_back(capture::unpack<Frame>(candidate.at("frame")));
      priors.push_back(capture::unpack<Path>(candidate.at("path")));
      candidates.push_back({&frames.back(),&priors.back(),candidate.at("rank"),
                            row.at("max_age").get<double>()-candidate.at("age").get<double>()});
    }
    const auto frozen=[](){return 0.;};
    const auto hybrid=original_first(req,candidates,model,Repair::network,1.,frozen);
    const auto geometric=original_first(req,candidates,model,Repair::geometry,1.,frozen);
    for(const auto& candidate:row.at("candidates")){
      if(attempts>=4)break;
      const auto frame=capture::unpack<Frame>(candidate.at("frame"));
      const auto path=capture::unpack<Path>(candidate.at("path"));
      PathFeatures features;Hypothesis observed;std::array<int,2> sides{};
      if(!path_inputs(frame,req,path,features,observed,sides))continue;
      ++attempts;
      bool changed=false;std::array<float,4> delta{};
      if(!model.predict(features,delta,changed)||candidate.at("age").get<double>()>row.at("max_age").get<double>())continue;
      Path result;int rank=candidate.at("rank");
      const bool zero_ok=validate_correction(frame,req,path,observed,sides,{},result);
      const bool on_ok=validate_correction(frame,req,path,observed,sides,delta,result);
      if(rank==selected){
        verified=changed&&std::any_of(delta.begin(),delta.end(),[](float x){return x!=0;});
        selected_zero=zero_ok;selected_delta=delta;source_generation=path.generation;prior_id=path.candidate;
      }
      if(zero_ok&&first_zero<0)first_zero=rank;
      if(on_ok&&first_on<0)first_on=rank;
    }
    if(!verified||(row.at("applied").get<bool>()?first_on:first_zero)!=selected)
      throw std::runtime_error("decision mismatch in "+std::string(argv[arg]));
    std::cout<<json{{"generation",row.at("generation")},{"stamp",row.at("stamp")},{"selected",selected},
      {"selected_original_pass",selected_zero},{"first_zero",first_zero},{"first_corrected",first_on},
      {"original_first_rank",hybrid.rank},{"original_first_repaired",hybrid.repaired},
      {"original_first_inferences",hybrid.inferences},{"geometry_rank",geometric.rank},{"geometry_repaired",geometric.repaired},
      {"checked",attempts},{"applied",row.at("applied")},{"delta_m",selected_delta},
      {"prior_generation",source_generation},{"prior_id",prior_id}}.dump()<<'\n';
  }
}
