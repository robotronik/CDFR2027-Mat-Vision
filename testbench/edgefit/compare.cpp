#include "pose_helpers.hpp"
#include "edge_fit.hpp"
using namespace matvision;
struct Detection {std::vector<int> ids;std::vector<Marker> corners;double ms=0;};
Detection detect(ArucoDetector& detector,const cv::Mat& gray){Detection d;auto t=Clock::now();detector.detect(gray,d.ids,d.corners);d.ms=milliseconds(t);return d;}
struct Baseline {Detection detection;TableLocalization table;double table_ms=0;};
json points(const Marker& p){json j=json::array();for(auto v:p)j.push_back({v.x,v.y});return j;}
json diagnostics(const edgefit::Result& fit){
 json edges=json::array();for(auto& e:fit.edges)edges.push_back({{"profiles",e.profiles},{"crossings",e.raw_crossings.size()},{"inliers",e.inliers},{"line_rms_virtual_px",e.rms},{"encoded_contrast_mean",e.contrast_mean},{"crossings_raw_px",points(e.raw_crossings)}});
 return {{"accepted",fit.ok},{"error",fit.error},{"maximum_corner_shift_px",fit.maximum_shift_px},{"edges",edges}};
}
json pose(const Marker& image,double size,double inward,const Intrinsics& intr,const TableLocalization& table,bool bare){
 auto stamp=Clock::now();Pose p;try{auto q=solve_tag_pose(image,size,intr);if(q){p.r=q->first;p.t=q->second;p.ok=true;}else p.error="Current square solver returned no pose";}catch(std::exception& e){p.error=e.what();}p.ms=milliseconds(stamp);auto j=describe(p,image,size,inward,intr,table);
 if(j.value("success",false)&&!j["positive_corner_depths"].get<bool>()){j["success"]=false;j["error"]="marker_behind_camera";}
 if(bare)j["block_center"]=nullptr;return j;
}
int match(const Detection& d,const cv::Point2d& anchor){int selected=-1;for(size_t i=0;i<d.ids.size();i++)if(d.ids[i]==13&&cv::norm(cv::Point2d(marker_center(d.corners[i]))-anchor)<8){if(selected>=0)return -2;selected=static_cast<int>(i);}return selected;}
int run(const fs::path& root,const fs::path& label_file,const fs::path& out){
 if(fs::exists(out))throw std::runtime_error("Choose a NEW output folder");auto cfg=read_json(root/"config.json"),ij=read_json(root/"intrinsics.json"),labels=read_json(label_file);
 if(read_json(root/"session.json")["dataset_id"]!=labels["dataset_id"])throw std::runtime_error("Labels belong to another dataset");
 Intrinsics intr;intr.camera_matrix=cv::Mat(3,3,CV_64F);for(int y=0;y<3;y++)for(int x=0;x<3;x++)intr.camera_matrix.at<double>(y,x)=ij["camera_matrix"][y][x].get<double>();intr.dist_coeffs=cv::Mat(1,ij["dist_coeffs"].size(),CV_64F);for(int x=0;x<intr.dist_coeffs.cols;x++)intr.dist_coeffs.at<double>(0,x)=ij["dist_coeffs"][x].get<double>();
 double size=0,inward=0;for(auto& obj:cfg["objects"])if(obj["id"]==13){size=obj["size"];inward=obj["box"]["width_mm"].get<double>()/2;}
 inward*=cfg.value("block_stream",json::object()).value("marker_normal_sign",1);if(size<=0||std::abs(inward)<=0)throw std::runtime_error("Invalid ID13 geometry");
 auto table=cfg["table"].get<TableConfig>();auto params=cfg["aruco"]["params"];ArucoDetector current(cfg["aruco"]["dictionary"],params);
 std::map<std::pair<std::string,std::string>,Baseline> frozen;
 for(auto& scene:labels["scenes"].items()){
  auto meta=read_json(root/scene.key()/"case.json");if(meta["status"]!="complete")throw std::runtime_error("Incomplete scene");
  for(auto& image:meta["images"]){std::string file=image["file"];auto im=cv::imread((root/scene.key()/file).string());if(im.empty())throw std::runtime_error("Image decoding failed");if(im.cols!=ij["image_size"][0]||im.rows!=ij["image_size"][1])throw std::runtime_error("Image size mismatch");cv::Mat gray;cv::cvtColor(im,gray,cv::COLOR_BGR2GRAY);Baseline b;b.detection=detect(current,gray);MarkerMap refs;
   for(size_t i=0;i<b.detection.ids.size();i++)for(auto& tag:table.markers)if(b.detection.ids[i]==tag.id)refs[tag.id]=b.detection.corners[i];auto t=Clock::now();b.table=localize_table(refs,table,&intr);b.table_ms=milliseconds(t);frozen[{scene.key(),file}]=b;
  }
 }
 auto coarse_params=params;coarse_params["cornerRefinementMethod"]="CORNER_REFINE_NONE";ArucoDetector coarse_detector(cfg["aruco"]["dictionary"],coarse_params);edgefit::Parameters ep;
 fs::create_directories(out);std::ofstream stream(out/"results.jsonl");int frames=0,table_failures=0;
 std::vector<std::string> methods={"A_current","B_edge_encoded","C_edge_linear","D_coarse_control"};
 for(auto& scene:labels["scenes"].items()){
  std::string scene_name=scene.key();auto meta=read_json(root/scene_name/"case.json");
  for(auto& input:meta["images"]){std::string file=input["file"];auto frame=cv::imread((root/scene_name/file).string());if(frame.empty())throw std::runtime_error("Image decoding failed");cv::Mat gray;cv::cvtColor(frame,gray,cv::COLOR_BGR2GRAY);auto baseline=frozen.at({scene_name,file});auto coarse=detect(coarse_detector,gray);edgefit::Sampler encoded(frame,false),linear(frame,true);
   std::map<std::string,std::vector<edgefit::Result>> refinements;std::map<std::string,double> refine_ms;
   for(auto method:{std::string("B_edge_encoded"),std::string("C_edge_linear")}){
    auto t=Clock::now();auto& vector=refinements[method];vector.resize(coarse.ids.size());for(size_t i=0;i<coarse.ids.size();i++)if(coarse.ids[i]==13)vector[i]=edgefit::refine(method=="B_edge_encoded"?encoded:linear,encoded,coarse.corners[i],intr.camera_matrix,intr.dist_coeffs,ep);refine_ms[method]=milliseconds(t);
   }
   for(auto method:methods){
    const auto& d=method=="A_current"?baseline.detection:coarse;json row={{"scene",scene_name},{"kind",meta["kind"]},{"file",file},{"method",method},{"table",baseline.table.to_json()},{"targets",json::object()},{"timing",{{"baseline_detect_ms",baseline.detection.ms},{"coarse_detect_ms",coarse.ms},{"refinement_ms",refine_ms[method]},{"table_ms",baseline.table_ms},{"raw_id13_count",std::count(coarse.ids.begin(),coarse.ids.end(),13)}}}};
    if(!baseline.table.ok)row["error"]="baseline_table_unavailable:"+baseline.table.reason;
    for(auto& face:scene.value().items()){
     if(face.value()["face_type"]=="ignore")continue;cv::Point2d anchor(face.value()["image_centre_px"][0],face.value()["image_centre_px"][1]);int index=match(d,anchor);json result;
     if(index<0)result={{"detected",index==-2},{"success",false},{"error",index==-2?"ambiguous_image_association":"not_detected"}};
     else{
      auto corners=d.corners[index];result["detected"]=true;result["seed_corners_px"]=points(corners);
      if(method=="B_edge_encoded"||method=="C_edge_linear"){
       const auto& fit=refinements[method][index];result["edge_fit"]=diagnostics(fit);
       if(!fit.ok){result["success"]=false;result["error"]="refinement_rejected:"+fit.error;row["targets"][face.key()]=result;continue;}corners=fit.corners;
      }
      if(baseline.table.ok){auto solved=pose(corners,size,inward,intr,baseline.table,meta["kind"]=="marker");for(auto& field:solved.items())result[field.key()]=field.value();}
      else{result["success"]=false;result["error"]="baseline_table_unavailable";}
      result["corners_px"]=points(corners);
     }
     row["targets"][face.key()]=result;
    }
    stream<<row.dump()<<'\n';
   }
   frames++;if(!baseline.table.ok)table_failures++;
  }
  std::cout<<scene_name<<" finished\n"<<std::flush;
 }
 json manifest={{"opencv_version",CV_VERSION},{"dataset_id",labels["dataset_id"]},{"dataset",fs::absolute(root).string()},{"labels_file",fs::absolute(label_file).string()},{"config",cfg},{"intrinsics",ij},{"methods",methods},{"frames",frames},{"baseline_table_failures",table_failures},
 {"processing","No image resize/undistortion/re-encoding. Same saved calibration and current pose solver; baseline table pose reused between methods within each frame, not frozen across frames. No model-dependent ROI; fixed image anchors associate faces. No pose filtering/height snapping/fusion. Failed refinements never fall back."},
 {"brightness","Encoded versus inverse-sRGB per BGR channel, using identical luminance weights and original-image bilinear samples. Actual camera transfer function is unverified."},
 {"line_geometry","Sample along lens-distorted seed edges in original pixels; undistort crossing coordinates, robustly fit straight ideal-image lines, intersect, project corners back. Pixels are never remapped."},
 {"parameters",{{"edge_trim",ep.edge_trim},{"sample_step_px",ep.sample_step_px},{"minimum_encoded_contrast",ep.minimum_encoded_contrast},{"minimum_half_span_px",ep.minimum_half_span_px},{"maximum_half_span_px",ep.maximum_half_span_px},{"half_span_modules",ep.half_span_modules},{"modules_per_side",ep.modules_per_side},{"minimum_profiles",ep.minimum_profiles},{"maximum_profiles",ep.maximum_profiles},{"minimum_crossings",ep.minimum_crossings},{"minimum_crossing_fraction",ep.minimum_crossing_fraction},{"maximum_line_rms_virtual_px",ep.maximum_line_rms_px},{"maximum_angle_deg",ep.maximum_angle_deg},{"maximum_corner_shift_fraction",ep.maximum_corner_shift_fraction},{"minimum_corner_shift_limit_px",ep.minimum_corner_shift_limit_px}}},
 {"timing_note","Offline VM costs, not live FPS. A detector includes native refinement of all marker IDs. Edge timings cover coarse detection plus extra ID13 refinement only; fixed reference preparation is separate. PNG decoding/JSON output excluded."}};
 std::ofstream mf(out/"manifest.json");mf<<manifest.dump(2)<<'\n';std::cout<<"Replayed "<<frames<<" frames; baseline table failures "<<table_failures<<"; OpenCV "<<CV_VERSION<<'\n';return frames?0:1;
}
int main(int argc,char** argv){try{cv::setNumThreads(1);if(argc!=4)throw std::runtime_error("Usage: edgefit-compare DATASET LABELS_JSON NEW_OUTPUT");return run(argv[1],argv[2],argv[3]);}catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
