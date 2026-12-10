#include "pose_helpers.hpp"
std::map<std::string,Pose> solve_all(const matvision::Marker& image,double size,const matvision::Intrinsics& intr){
 std::map<std::string,Pose> out;
 auto stamp=Clock::now();Pose a;
 try{auto p=matvision::solve_tag_pose(image,size,intr);if(p){a.r=p->first;a.t=p->second;a.ok=true;}else a.error="current solver returned no pose";}catch(const std::exception& e){a.error=e.what();}
 a.ms=milliseconds(stamp);out["A_current"]=a;
 stamp=Clock::now();Pose b;
 if(a.ok){try{b.r=a.r.clone();b.t=a.t.clone();cv::solvePnPRefineLM(square(size),image,intr.camera_matrix,intr.dist_coeffs,b.r,b.t);b.ok=true;}catch(const std::exception& e){b.error=e.what();}}else b.error="no initial pose";
 // Include the initial solve in B's total cost.
 b.ms=a.ms+milliseconds(stamp);out["B_IPPE_LM"]=b;
 stamp=Clock::now();Pose c;
 try{c.ok=cv::solvePnP(square(size),image,intr.camera_matrix,intr.dist_coeffs,c.r,c.t,false,cv::SOLVEPNP_ITERATIVE);if(!c.ok)c.error="no pose";}catch(const std::exception& e){c.error=e.what();}
 c.ms=milliseconds(stamp);out["C_iterative"]=c;
 stamp=Clock::now();std::vector<cv::Mat> rr,tt;
 try{cv::solvePnPGeneric(square(size),image,intr.camera_matrix,intr.dist_coeffs,rr,tt,false,cv::SOLVEPNP_IPPE_SQUARE);}catch(const std::exception& e){out["IPPE_candidates_error"].error=e.what();}
 double ms=milliseconds(stamp);
 for(size_t i=0;i<rr.size();i++){Pose p;p.r=rr[i];p.t=tt[i];p.ok=true;p.ms=ms;out["candidate_"+std::to_string(i)]=p;}
 return out;
}
int self_test(){
 using namespace matvision;
 Intrinsics intr;intr.camera_matrix=(cv::Mat_<double>(3,3)<<607,0,960,0,604,600,0,0,1);intr.dist_coeffs=cv::Mat::zeros(1,5,CV_64F);
 cv::Vec3d eye(-1020,0,1135),forward=-eye;forward/=cv::norm(forward);auto right=forward.cross(cv::Vec3d(0,0,1));right/=cv::norm(right);auto down=forward.cross(right);
 cv::Matx33d cr(right[0],right[1],right[2],down[0],down[1],down[2],forward[0],forward[1],forward[2]);
 TableLocalization table;table.rotation_t=cv::Mat(cr.t()).clone();table.translation=-(cr*eye);
 int checks=0;double worst=0;
 for(double yaw:{-.4,0.,.4})for(double z:{55.,165.,275.})for(auto local:{cv::Matx33d::eye(),cv::Matx33d(0,0,-1,1,0,0,0,-1,0)}){
  cv::Matx33d rz(std::cos(yaw),-std::sin(yaw),0,std::sin(yaw),std::cos(yaw),0,0,0,1);auto rotation=rz*local;
  cv::Vec3d expected(80,30,z),n(rotation(0,2),rotation(1,2),rotation(2,2)),marker=expected+n*55;
  cv::Mat rv;cv::Rodrigues(cv::Mat(cr*rotation),rv);auto translation=cr*marker+table.translation;
  std::vector<cv::Point2d> projected;cv::projectPoints(square(80),rv,translation,intr.camera_matrix,intr.dist_coeffs,projected);
  Marker image;for(auto q:projected)image.emplace_back(q.x,q.y);
  Pose exact;exact.ok=true;exact.r=rv.clone();exact.t=cv::Mat(translation).clone();
  auto exact_json=describe(exact,image,80,55,intr,table);
  auto exact_c=exact_json["block_center"];
  if(cv::norm(cv::Vec3d(exact_c["x"],exact_c["y"],exact_c["z"])-expected)>1e-8)throw std::runtime_error("Exact pose coordinate conversion failed");
  checks++;
  auto results=solve_all(image,80,intr);
  for(auto name:{"A_current","B_IPPE_LM","C_iterative"}){
   auto j=describe(results[name],image,80,55,intr,table);
   if(!j.value("success",false)||!j.value("positive_corner_depths",false))throw std::runtime_error(std::string(name)+" synthetic solve failed");
   auto c=j["block_center"];double e=cv::norm(cv::Vec3d(c["x"],c["y"],c["z"])-expected);
   if(e>1.)throw std::runtime_error(std::string(name)+" synthetic centre error "+std::to_string(e)+" yaw="+std::to_string(yaw)+" z="+std::to_string(z)+" result="+j.dump());
   worst=std::max(worst,e);checks++;
  }
  if(!results.count("candidate_1"))throw std::runtime_error("second IPPE candidate missing");
  if(cv::norm(results["A_current"].t-results["candidate_0"].t)>1e-8)throw std::runtime_error("baseline does not match candidate zero");
 }
 std::cout<<"PASS "<<checks<<" synthetic checks (exact transforms and <1 mm solver recovery); max centre error "<<worst<<" mm; candidate ordering checked. OpenCV "<<CV_VERSION<<"\n";return 0;
}
int run(const fs::path& root,const fs::path& output){
 using namespace matvision;
 if(fs::exists(output))throw std::runtime_error("Output exists: choose a new directory");
 auto config=read_json(root/"config.json"),ij=read_json(root/"intrinsics.json");
 Intrinsics intr;intr.camera_matrix=cv::Mat(3,3,CV_64F);
 for(int r=0;r<3;r++)for(int col=0;col<3;col++)intr.camera_matrix.at<double>(r,col)=ij["camera_matrix"][r][col];
 intr.dist_coeffs=cv::Mat(1,ij["dist_coeffs"].size(),CV_64F);for(int i=0;i<intr.dist_coeffs.cols;i++)intr.dist_coeffs.at<double>(i)=ij["dist_coeffs"][i];
 auto table=config["table"].get<TableConfig>();
 double size=0,inward=0;int normal_sign=config.value("block_stream",json::object()).value("marker_normal_sign",1);
 for(auto& o:config["objects"])if(o["id"]==13){size=o["size"];inward=o["box"]["width_mm"].get<double>()/2;}
 if(size<=0||inward<=0||std::abs(normal_sign)!=1)throw std::runtime_error("Invalid ID13 geometry");
 ArucoDetector detector(config["aruco"]["dictionary"],config["aruco"]["params"]);
 std::vector<fs::path> cases;for(auto& e:fs::directory_iterator(root))if(e.is_directory()&&fs::exists(e.path()/"case.json"))cases.push_back(e.path());std::sort(cases.begin(),cases.end());
 if(cases.empty())throw std::runtime_error("No scenes found");
 fs::create_directories(output);
 {std::ofstream f(output/"manifest.json");f<<json{{"opencv_version",CV_VERSION},{"dataset",fs::absolute(root).string()},{"config",config},{"intrinsics",ij},{"processing","One detection and one table pose per image; identical corners for every solver"},{"identity","Face anchors use image coordinates, never solver XYZ. They apply only within a stationary scene."},{"solver_timing","B includes initial A solve; other times are individual solves. Offline timing is not live FPS."}}.dump(2);}
 std::ofstream out(output/"results.jsonl");int good=0,bad=0;
 for(auto& folder:cases){
  auto meta=read_json(folder/"case.json");
  if(meta.value("status",std::string())!="complete"){std::cout<<"Skipping incomplete scene "<<folder<<"\n";continue;}
  std::vector<cv::Point2f> anchors;bool anchored=false;
  json labels={{"scene",meta["id"]},{"kind",meta["kind"]},{"faces",json::object()}};
  for(auto& f:meta["images"]){
   fs::path file=folder/f["file"].get<std::string>();json row={{"scene",meta["id"]},{"kind",meta["kind"]},{"file",f["file"]},{"objects",json::array()}};
   try{
    auto frame=cv::imread(file.string());if(frame.empty())throw std::runtime_error("Image decode failed");
    if(frame.cols!=ij["image_size"][0]||frame.rows!=ij["image_size"][1])throw std::runtime_error("Image/calibration size mismatch");
    std::vector<int> ids;std::vector<Marker> corners;auto stamp=Clock::now();detector.detect(frame,ids,corners);row["detect_ms"]=milliseconds(stamp);
    MarkerMap refs;for(size_t i=0;i<ids.size();i++)for(auto& tag:table.markers)if(ids[i]==tag.id)refs[tag.id]=corners[i];
    stamp=Clock::now();auto loc=localize_table(refs,table,&intr);row["table_ms"]=milliseconds(stamp);row["table"]=loc.to_json();
    if(!loc.ok)throw std::runtime_error("Table pose unavailable: "+loc.reason);
    std::vector<std::vector<cv::Point2f>> groups;for(auto& p:refs)groups.push_back(p.second);if(table.roi_mode=="table"){auto q=table_polygon_image(loc,table,intr);if(!q.empty())groups.push_back(q);}auto roi=build_roi_polygon(groups);
    std::vector<size_t> seen;for(size_t i=0;i<ids.size();i++)if(ids[i]==13&&point_in_roi(roi,marker_center(corners[i]),table.roi_margin_px))seen.push_back(i);
    if(!anchored&&!seen.empty()){
     for(auto i:seen)anchors.push_back(marker_center(corners[i]));std::sort(anchors.begin(),anchors.end(),[](auto a,auto b){return a.y==b.y?a.x<b.x:a.y<b.y;});anchored=true;
     auto reference=frame.clone();
     for(size_t k=0;k<anchors.size();k++){
      std::string key="face_"+std::to_string(k+1);auto a=anchors[k];
      labels["faces"][key]={{"image_centre_px",{a.x,a.y}},{"expected_marker_z_mm",meta["kind"]=="marker"&&anchors.size()==1?json(0.):json(nullptr)},{"face_type","unlabelled"}};
      cv::circle(reference,a,8,cv::Scalar(0,255,255),2);cv::putText(reference,key,a+cv::Point2f(8,-10),cv::FONT_HERSHEY_SIMPLEX,.7,cv::Scalar(0,0,255),2);
     }
     labels["reference_file"]=f["file"];if(!cv::imwrite((output/(meta["id"].get<std::string>()+"-faces.png")).string(),reference))throw std::runtime_error("Cannot save face reference image");
    }
    for(auto i:seen){
     auto middle=marker_center(corners[i]);int index=-1;double best=8.;
     for(size_t k=0;k<anchors.size();k++){double d=cv::norm(middle-anchors[k]);if(d<best){best=d;index=k;}}
     // Accept only mutual unique nearest neighbours, within eight image pixels.
     if(index>=0){double other=1e30;for(auto q:seen)if(q!=i)other=std::min(other,cv::norm(marker_center(corners[q])-anchors[index]));if(other<=best)index=-1;}
     json obj={{"marker_id",13},{"face_key",index<0?json(nullptr):json("face_"+std::to_string(index+1))},{"image_centre_px",{middle.x,middle.y}},{"corners_px",json::array()},{"methods",json::object()}};
     for(auto q:corners[i])obj["corners_px"].push_back({q.x,q.y});
     auto poses=solve_all(corners[i],size,intr);
     for(auto& p:poses)obj["methods"][p.first]=describe(p.second,corners[i],size,inward*normal_sign,intr,loc);
     row["objects"].push_back(obj);
    }
    good++;
   }catch(const std::exception& e){row["error"]=e.what();bad++;}
   out<<row.dump()<<'\n';out.flush();
  }
  std::ofstream lf(output/(meta["id"].get<std::string>()+"-labels.json"));lf<<labels.dump(2);
  std::cout<<meta["id"]<<" finished\n"<<std::flush;
 }
 std::cout<<"OpenCV "<<CV_VERSION<<"; readable/localized frames "<<good<<"; errors "<<bad<<". Results: "<<output<<"\n";
 return good?0:1;
}
int main(int argc,char**argv){try{cv::setNumThreads(1);if(argc==2&&std::string(argv[1])=="--self-test")return self_test();if(argc!=3){std::cerr<<"Usage: pose-compare DATASET NEW_OUTPUT_DIRECTORY | --self-test\n";return 2;}return run(argv[1],argv[2]);}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
