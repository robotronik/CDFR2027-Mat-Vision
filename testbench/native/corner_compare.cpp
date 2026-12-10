#include "pose_helpers.hpp"
using namespace matvision;
struct Detections {std::vector<int> ids;std::vector<Marker> corners;std::vector<std::string> errors;double ms=0;};
Detections detect(ArucoDetector& detector,const cv::Mat& image){Detections d;auto t=Clock::now();detector.detect(image,d.ids,d.corners);d.ms=milliseconds(t);d.errors.resize(d.ids.size());return d;}
Detections refine(const Detections& raw,const cv::Mat& gray,int radius,const json& params){
 Detections result=raw;auto t=Clock::now();
 for(size_t i=0;i<result.ids.size();i++)if(result.ids[i]==13){
  try{cv::cornerSubPix(gray,result.corners[i],cv::Size(radius,radius),cv::Size(-1,-1),cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,params.value("cornerRefinementMaxIterations",30),params.value("cornerRefinementMinAccuracy",.1)));}
  catch(const std::exception& e){result.errors[i]=e.what();}
 }
 result.ms=raw.ms+milliseconds(t);return result;
}
Pose solve_current(const Marker& corners,double size,const Intrinsics& intr){
 auto stamp=Clock::now();Pose p;try{auto q=solve_tag_pose(corners,size,intr);if(q){p.r=q->first;p.t=q->second;p.ok=true;}else p.error="Current solver returned no pose";}catch(const std::exception& e){p.error=e.what();}p.ms=milliseconds(stamp);return p;
}
int nearest_face(const cv::Point2f& point,const std::vector<cv::Point2f>& anchors){int index=-1;double best=8;for(size_t i=0;i<anchors.size();i++){double d=cv::norm(point-anchors[i]);if(d<best){best=d;index=static_cast<int>(i);}}return index;}
int self_test(){
 std::vector<cv::Point2f> a{{100,100},{100,130}};
 if(nearest_face({100,101},a)!=0||nearest_face({101,131},a)!=1||nearest_face({200,200},a)!=-1)throw std::runtime_error("Image face association test failed");
 cv::Mat image(300,300,CV_8UC3,cv::Scalar(255,255,255)),marker;
 cv::aruco::generateImageMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50),13,100,marker);
 cv::Mat colour;cv::cvtColor(marker,colour,cv::COLOR_GRAY2BGR);colour.copyTo(image(cv::Rect(100,100,100,100)));
 json p={{"cornerRefinementMethod","CORNER_REFINE_NONE"},{"useAruco3Detection",false}};
 ArucoDetector raw_detector("DICT_4X4_50",p);auto raw=detect(raw_detector,image);
 if(raw.ids.size()!=1||raw.ids[0]!=13)throw std::runtime_error("Synthetic marker missing");
 auto original=raw.corners;cv::Mat gray;cv::cvtColor(image,gray,cv::COLOR_BGR2GRAY);
 for(int radius:{2,3}){auto d=refine(raw,gray,radius,p);if(!d.errors[0].empty()||d.corners.size()!=1)throw std::runtime_error("Subpixel refinement test failed");}
 if(raw.corners!=original)throw std::runtime_error("Refinement modified shared input");
 p["cornerRefinementMethod"]="CORNER_REFINE_APRILTAG";ArucoDetector april("DICT_4X4_50",p);auto q=detect(april,image);
 if(q.ids.size()!=1||q.ids[0]!=13)throw std::runtime_error("AprilTag-style detection test failed");
 std::cout<<"PASS synthetic marker detection, independent 2/3 px refinements, AprilTag-style detection and image association. OpenCV "<<CV_VERSION<<"\n";return 0;
}
int run(const fs::path& root,const fs::path& label_path,const fs::path& output){
 if(fs::exists(output))throw std::runtime_error("Output exists: choose a new directory");
 auto config=read_json(root/"config.json"),ij=read_json(root/"intrinsics.json"),labels=read_json(label_path);
 if(read_json(root/"session.json")["dataset_id"]!=labels["dataset_id"])throw std::runtime_error("Face labels belong to a different dataset");
 Intrinsics intr;intr.camera_matrix=cv::Mat(3,3,CV_64F);for(int r=0;r<3;r++)for(int c=0;c<3;c++)intr.camera_matrix.at<double>(r,c)=ij["camera_matrix"][r][c];
 intr.dist_coeffs=cv::Mat(1,ij["dist_coeffs"].size(),CV_64F);for(int i=0;i<intr.dist_coeffs.cols;i++)intr.dist_coeffs.at<double>(i)=ij["dist_coeffs"][i];
 auto table=config["table"].get<TableConfig>();double size=0,inward=0;
 for(auto& o:config["objects"])if(o["id"]==13){size=o["size"];inward=o["box"]["width_mm"].get<double>()/2;}
 inward*=config.value("block_stream",json::object()).value("marker_normal_sign",1);
 if(size<=0||std::abs(inward)<=0)throw std::runtime_error("Invalid ID13 geometry");
 auto params=config["aruco"]["params"],raw_params=params,april_params=params;
 raw_params["cornerRefinementMethod"]="CORNER_REFINE_NONE";
 april_params["cornerRefinementMethod"]="CORNER_REFINE_APRILTAG";april_params["useAruco3Detection"]=false;
 auto dictionary=config["aruco"]["dictionary"].get<std::string>();
 ArucoDetector current(dictionary,params);
 // Freeze the complete baseline pass before constructing or running alternatives.
 // This prevents alternative detection processing from influencing reference selection.
 std::map<std::pair<std::string,std::string>,std::pair<Detections,TableLocalization>> baseline;
 for(auto scene:labels["scenes"].items()){
  auto meta=read_json(root/scene.key()/"case.json");
  for(auto& image:meta["images"]){
   auto frame=cv::imread((root/scene.key()/image["file"].get<std::string>()).string());
   if(frame.empty())throw std::runtime_error("Baseline image decoding failed");
   auto d=detect(current,frame);MarkerMap refs;
   for(size_t i=0;i<d.ids.size();i++)for(auto& tag:table.markers)if(d.ids[i]==tag.id)refs[tag.id]=d.corners[i];
   baseline[{scene.key(),image["file"].get<std::string>()}]={d,localize_table(refs,table,&intr)};
  }
 }
 ArucoDetector raw_detector(dictionary,raw_params),april(dictionary,april_params);
 fs::create_directories(output);
 {std::ofstream f(output/"manifest.json");f<<json{{"opencv_version",CV_VERSION},{"dataset_id",labels["dataset_id"]},{"config",config},{"intrinsics",ij},{"processing","Fixed current pose solver; table pose and ROI computed once per image from A and reused."},{"variants",{{"A_current",params},{"B_subpix2","Unrefined ArUco corners then cornerSubPix radius 2 (5x5 window)"},{"C_subpix3","Unrefined ArUco corners then cornerSubPix radius 3 (7x7 window)"},{"D_apriltag",april_params}}},{"timing","B/C each include the shared raw detection cost; offline timing is not live FPS."}}.dump(2);}
 std::ofstream out(output/"results.jsonl");int good=0,bad=0;
 for(auto scene:labels["scenes"].items()){
  const std::string scene_name=scene.key();auto meta=read_json(root/scene_name/"case.json");
  if(meta.value("status",std::string())!="complete")throw std::runtime_error("Scene incomplete: "+scene_name);
  std::vector<std::string> keys;std::vector<cv::Point2f> anchors;
  for(auto face:scene.value()["faces"].items()){keys.push_back(face.key());anchors.emplace_back(face.value()["image_centre_px"][0],face.value()["image_centre_px"][1]);}
  {std::ofstream f(output/(scene_name+"-labels.json"));f<<scene.value().dump(2);}
  for(auto& f:meta["images"]){
   json row={{"scene",scene_name},{"kind",meta["kind"]},{"file",f["file"]},{"objects",json::array()},{"variants",json::object()}};
   try{
    auto frame=cv::imread((root/scene_name/f["file"].get<std::string>()).string());
    if(frame.empty())throw std::runtime_error("Image decoding failed");
    if(frame.cols!=ij["image_size"][0]||frame.rows!=ij["image_size"][1])throw std::runtime_error("Image/calibration size mismatch");
    auto frozen=baseline.at({scene_name,f["file"].get<std::string>()});auto a=frozen.first;MarkerMap refs;
    row["reference_detections"]=json::array();
    for(size_t j=0;j<a.ids.size();j++)if(a.ids[j]>=20&&a.ids[j]<=23){json item={{"id",a.ids[j]},{"corners",json::array()}};for(auto q:a.corners[j])item["corners"].push_back({q.x,q.y});row["reference_detections"].push_back(item);}
    for(size_t i=0;i<a.ids.size();i++)for(auto& tag:table.markers)if(a.ids[i]==tag.id)refs[tag.id]=a.corners[i];
    auto loc=frozen.second;row["table"]=loc.to_json();if(!loc.ok)throw std::runtime_error("Table unavailable: "+loc.reason);
    std::vector<std::vector<cv::Point2f>> groups;for(auto& p:refs)groups.push_back(p.second);if(table.roi_mode=="table"){auto q=table_polygon_image(loc,table,intr);if(!q.empty())groups.push_back(q);}auto roi=build_roi_polygon(groups);
    auto raw=detect(raw_detector,frame);cv::Mat gray;cv::cvtColor(frame,gray,cv::COLOR_BGR2GRAY);
    std::map<std::string,Detections> variants;
    variants["A_current"]=a;variants["B_subpix2"]=refine(raw,gray,2,params);variants["C_subpix3"]=refine(raw,gray,3,params);variants["D_apriltag"]=detect(april,frame);
    for(auto& key:keys)row["objects"].push_back({{"marker_id",13},{"face_key",key},{"methods",json::object()}});
    for(auto& variant:variants){
     auto& d=variant.second;auto method=variant.first;std::vector<std::vector<size_t>> matched(keys.size());
     json detections=json::array();int unmatched=0;
     for(size_t i=0;i<d.ids.size();i++)if(d.ids[i]==13){
      auto middle=marker_center(d.corners[i]);bool inside=point_in_roi(roi,middle,table.roi_margin_px);
      int face=inside?nearest_face(middle,anchors):-1;
      if(face>=0)matched[face].push_back(i);else if(inside)unmatched++;
      json detection={{"inside_roi",inside},{"face_key",face>=0?json(keys[face]):json(nullptr)},{"image_centre_px",{middle.x,middle.y}},{"corners_px",json::array()}};
      for(auto p:d.corners[i])detection["corners_px"].push_back({p.x,p.y});detections.push_back(detection);
     }
     row["variants"][method]={{"detection_and_refinement_ms",d.ms},{"detections",detections},{"unmatched_in_roi",unmatched}};
     for(size_t k=0;k<keys.size();k++){
      json result;
      if(matched[k].size()!=1){result={{"detected",!matched[k].empty()},{"success",false},{"error",matched[k].empty()?"not_detected":"ambiguous_image_association"}};}
      else{
       size_t i=matched[k][0];
       if(!d.errors[i].empty())result={{"detected",true},{"success",false},{"error",d.errors[i]}};
       else result=describe(solve_current(d.corners[i],size,intr),d.corners[i],size,inward,intr,loc);
       auto middle=marker_center(d.corners[i]);result["detected"]=true;result["image_centre_px"]={middle.x,middle.y};result["corners_px"]=json::array();for(auto p:d.corners[i])result["corners_px"].push_back({p.x,p.y});
      }
      row["objects"][k]["methods"][method]=result;
     }
    }
    good++;
   }catch(const std::exception& e){row["error"]=e.what();bad++;}
   out<<row.dump()<<'\n';out.flush();
  }
  std::cout<<scene_name<<" finished\n"<<std::flush;
 }
 std::cout<<"OpenCV "<<CV_VERSION<<"; frames processed "<<good<<"; frame errors "<<bad<<"\n";return good?0:1;
}
int main(int argc,char**argv){try{cv::setNumThreads(1);if(argc==2&&std::string(argv[1])=="--self-test")return self_test();if(argc!=4){std::cerr<<"Usage: corner-compare DATASET LABELS NEW_OUTPUT | --self-test\n";return 2;}return run(argv[1],argv[2],argv[3]);}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
